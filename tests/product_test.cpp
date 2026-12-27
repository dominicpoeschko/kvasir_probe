// The probe as a product (src/kvasir_probe/core/Product.hpp, Updater.hpp, and their part of Service.hpp and Probe.hpp):
// its settings - written and read back, every refusal, a store that fails or is damaged, when each takes effect -, its
// restart as two clients see it, and the update of its own firmware: the state machine against a scripted slot (every
// refusal, every point it can be cut at, a check value wrong by one bit, a second updater), then the same through bytes
// on the simulated platform, across the restart into the new image, with its trial (core/Probe.hpp's table, line by
// line: what keeps an image, what does not, what becomes of one that is not kept, and of a kept one that crashes at every
// start); a client's flashing ended before either restart. The client's
// side is uc_log's test client (tests/support/ProbeTestClient.hpp, a PC's containers: HostWire) and
// uc_log/probe/Update.hpp's frames, as the printer and probe_update write them. Time is the platform's counter.
#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <kvasir_probe/core/CrashTest.hpp>
#include <kvasir_probe/core/Probe.hpp>
#include <kvasir_probe/core/Product.hpp>
#include <kvasir_probe/core/Updater.hpp>
#include <kvasir_probe/sim/SimFlashHost.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <memory>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <support/ProbeTestClient.hpp>
#include <test_harness.hpp>
#include <uc_log/host_rtt/Rings.hpp>
#include <uc_log/probe/HostWire.hpp>
#include <uc_log/probe/Session.hpp>
#include <uc_log/probe/Update.hpp>
#include <unistd.h>
#include <variant>
#include <vector>

namespace {

using namespace KvasirProbe;
using Kvasir::Test::test;
using H      = uc_log::probe::HostWire;
using Client = uc_log_test_probe::TestClient<H>;
using Bytes  = std::vector<std::byte>;
using uc_log::probe::Greeting;
namespace si       = mp_units::si;
namespace Up       = uc_log::probe::update;
namespace RttBlock = uc_log::host_rtt::Block;

KiloHertz kHz(std::uint32_t n) { return n * si::kilo<si::hertz>; }

H::ProbeSettings fixedSettings() {
    return H::ProbeSettings{.hostname     = "bench-probe-2",
                            .mode         = AddressMode::fixed,
                            .address      = Ipv4{{192, 0, 2, 7}},
                            .prefix       = 24,
                            .gateway      = Ipv4{{192, 0, 2, 1}},
                            .swdClockMost = kHz(12'000),
                            .leaveStuck   = true};
}

// The core's settings from the host's: what a SettingsWrite carries, as the probe decodes it.
W::ProbeSettings onProbe(H::ProbeSettings const& h) {
    W::ProbeSettings s{};
    s.hostname     = std::string_view{h.hostname};
    s.mode         = h.mode;
    s.address      = h.address;
    s.prefix       = h.prefix;
    s.gateway      = h.gateway;
    s.swdClockMost = h.swdClockMost;
    s.leaveStuck   = h.leaveStuck;
    return s;
}

bool same(H::ProbeSettings const& h,
          H::ProbeSettings const& other) {
    return h == other;
}

// ---- a probe through bytes, restarted in place as SimServer restarts it
struct Bench {
    SimPlatform                         platform{};
    std::unique_ptr<Probe<SimPlatform>> probe{std::make_unique<Probe<SimPlatform>>(platform)};
    Client                              wire{};

    /// The probe asked for a restart: a new core on the same platform, every connection gone.
    void restart() {
        CHECK(platform.restartDue());
        probe.reset();
        platform.start();
        probe = std::make_unique<Probe<SimPlatform>>(platform);
    }

    Bytes controlOut(std::size_t c) {
        auto const pending = probe->controlPending(c);
        Bytes      out(pending.begin(), pending.end());
        probe->controlSent(c, out.size());
        return out;
    }

    Bytes streamOut(std::size_t s) {
        auto const pending = probe->streamPending(s);
        Bytes      out(pending.begin(), pending.end());
        probe->streamSent(s, out.size());
        return out;
    }

    void connect(std::size_t c) {
        CHECK(probe->controlOpened(c));
        CHECK(Client::greeting(controlOut(c)) == Greeting::same);
        auto const mine = Client::preamble();
        CHECK_EQ(probe->controlReceived(c, mine), mine.size());
    }

    template<typename Request>
    Bytes framed(Request const& request) {
        auto bytes = wire.request(request);
        CHECK(!bytes.empty());
        return bytes;
    }

    template<typename Request>
    std::optional<H::Answer> ask(std::size_t    c,
                                 Request const& request) {
        auto const bytes = framed(request);
        CHECK_EQ(probe->controlReceived(c, bytes), bytes.size());
        return Client::answer(controlOut(c));
    }

    template<typename Reply,
             typename Request>
    std::optional<Reply> reply(std::size_t    c,
                               Request const& request) {
        auto const a = ask(c, request);
        if(!a || !a->result || !std::holds_alternative<Reply>(*a->result)) { return std::nullopt; }
        return std::get<Reply>(*a->result);
    }

    template<typename Request>
    std::optional<Refusal> refusal(std::size_t    c,
                                   Request const& request) {
        auto const a = ask(c, request);
        if(!a || a->result) { return std::nullopt; }
        return a->result.error();
    }

    /// Connected and said hello: the session's id.
    std::uint16_t client(std::size_t c) {
        connect(c);
        auto const welcome = reply<H::Welcome>(c, H::Hello{.client = "t"});
        CHECK(welcome.has_value());
        return welcome ? welcome->session : std::uint16_t{};
    }

    /// The client on control slot `c` attached to core 0.
    bool attach(std::size_t c) {
        return reply<H::Attached>(
                 c,
                 H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = kHz(25'000)})
          .has_value();
    }

    void openStream(std::size_t   s,
                    std::uint16_t session) {
        probe->streamOpened(s);
        CHECK(Client::greeting(streamOut(s)) == Greeting::same);
        auto const bytes = wire.openStream(session);
        CHECK_EQ(probe->streamReceived(s, bytes), bytes.size());
        auto const first = blocks(s);
        CHECK(first.size() == 1 && std::holds_alternative<H::StreamOpened>(first[0].body));
    }

    std::vector<H::Block> blocks(std::size_t s) {
        auto out = Client::blocks(streamOut(s));
        CHECK(out.has_value());
        return out.value_or(std::vector<H::Block>{});
    }

    /// The probe's update Hello on control slot `c`, after the opening.
    std::optional<Up::Hello> updateHello(std::size_t c) {
        CHECK(probe->controlOpened(c));
        CHECK(Client::greeting(controlOut(c)) == Greeting::same);
        CHECK_EQ(probe->controlReceived(c, Up::Opening::bytes), Up::Opening::size);
        auto const hello = Client::frames<Up::Hello, Up::Frame>(controlOut(c));
        if(!hello || hello->size() != 1) { return std::nullopt; }
        return hello->front();
    }

    /// Update messages in, in pieces of `piece` bytes: the replies that came.
    std::vector<Up::Reply> send(std::size_t  c,
                                Bytes const& bytes,
                                std::size_t  piece = 0) {
        Bytes out;
        for(std::size_t at = 0; at < bytes.size();) {
            auto const n     = piece == 0 ? bytes.size() - at : std::min(piece, bytes.size() - at);
            auto const taken = probe->controlReceived(c, std::span{bytes}.subspan(at, n));
            auto const more
              = controlOut(c);   // the rest is offered again once the replies went out
            out.insert(out.end(), more.begin(), more.end());
            if(taken == 0 && more.empty()) { break; }   // closed
            at += taken;
        }
        auto replies = Client::frames<Up::Reply, Up::Frame>(out);
        CHECK(replies.has_value());
        return replies.value_or(std::vector<Up::Reply>{});
    }

    /// The probe's steps until it left (asked its platform for a restart), at most `steps`.
    bool workUntilLeft(unsigned steps = 64) {
        for(unsigned i = 0; i != steps && !probe->left(); ++i) {
            probe->work();
            platform.pass(std::chrono::milliseconds{10});
        }
        return probe->left();
    }
};

// The bytes of each part, one behind the other.
template<typename... Parts>
Bytes join(Parts const&... parts) {
    Bytes out;
    (out.insert(out.end(), std::ranges::begin(parts), std::ranges::end(parts)), ...);
    return out;
}

// One message of the update as the client frames it.
Bytes framedUpdate(Up::Message const& message) {
    Bytes out;
    CHECK(Up::Frame::append(out, message));
    return out;
}

Bytes begin(std::uint32_t size) { return framedUpdate(Up::Begin{.size = size}); }

Bytes data(std::uint32_t              offset,
           std::span<std::byte const> bytes) {
    return framedUpdate(Up::Data::of(offset, bytes));
}

Bytes commit(std::uint32_t crc) { return framedUpdate(Up::Commit{.crc = crc}); }

// A Begin's frame: the length, the message's index, the size.
constexpr std::size_t beginBytes{Up::Frame::headerSize + 1 + 4};
// A Data's frame in front of its bytes: the length, the index, the offset, the CRC, the count.
constexpr std::size_t dataHeaderBytes{Up::Frame::headerSize + 1 + 4 + 4 + 4};
// Where in a Data's frame its CRC is.
constexpr std::size_t dataCrcAt{Up::Frame::headerSize + 1 + 4};

// An image as the update carries it: Begin, Data of `chunk` bytes, Commit with `crc` (the image's own if nullopt).
Bytes updateOf(Bytes const&                 image,
               std::size_t                  chunk = Up::chunkMost,
               std::optional<std::uint32_t> crc   = std::nullopt) {
    auto bytes = begin(static_cast<std::uint32_t>(image.size()));
    for(std::size_t at = 0; at != image.size();) {
        auto const n     = std::min(chunk, image.size() - at);
        auto const piece = data(static_cast<std::uint32_t>(at), std::span{image}.subspan(at, n));
        bytes.insert(bytes.end(), piece.begin(), piece.end());
        at += n;
    }
    auto const last = commit(crc ? *crc : Up::Crc32::of(image));
    bytes.insert(bytes.end(), last.begin(), last.end());
    return bytes;
}

// Where each of the frames in `update` ends.
std::vector<std::size_t> messageEnds(Bytes const& update) {
    std::vector<std::size_t> ends;
    for(std::size_t at = 0; at < update.size();) {
        at += Up::Frame::wanted(std::span{update}.subspan(at));
        ends.push_back(at);
    }
    CHECK(!ends.empty() && ends.back() == update.size());
    return ends;
}

bool allOk(std::vector<Up::Reply> const& replies,
           std::size_t                   count) {
    return replies.size() == count && std::ranges::all_of(replies, [](Up::Reply const& r) {
               return r.status == Up::Status::ok;
           });
}

// ---- settings
void settingsRoundTrip() {
    test("the defaults when nothing is stored: stored and running alike");
    Bench b;
    b.client(0);
    auto const first = b.reply<H::SettingsState>(0, H::Settings{});
    CHECK(first && first->stored == first->running
          && first->stored.hostname == "kvasir-probe-51000001"
          && first->stored.mode == AddressMode::dhcp && first->stored.swdClockMost == kHz(50'000));

    test("a write: stored at once; the SWD clock's bound runs at once, the rest after a restart");
    auto const written
      = b.reply<H::SettingsState>(0, H::SettingsWrite{.settings = fixedSettings()});
    CHECK(written && same(written->stored, fixedSettings()));
    CHECK(written && written->running.hostname == "kvasir-probe-51000001"
          && written->running.mode == AddressMode::dhcp
          && written->running.swdClockMost == kHz(12'000));
    CHECK(b.reply<H::SettingsState>(0, H::Settings{}) == written);
    CHECK_EQ(b.platform.memory.size(), SimProduct::storedBytes);

    test(
      "after a restart: read from the store, every one running (the simulated probe applies all)");
    CHECK(b.reply<H::Done>(0, H::Reboot{}).has_value());
    CHECK(b.workUntilLeft());
    b.restart();
    b.client(0);
    auto const after = b.reply<H::SettingsState>(0, H::Settings{});
    CHECK(after && same(after->stored, fixedSettings()) && same(after->running, fixedSettings()));

    test("a dhcp setting keeps the address fields it is given, unchecked");
    auto dhcp    = fixedSettings();
    dhcp.mode    = AddressMode::dhcp;
    dhcp.address = Ipv4{
      {0, 0, 0, 0}
    };
    dhcp.prefix     = 0;
    auto const kept = b.reply<H::SettingsState>(0, H::SettingsWrite{.settings = dhcp});
    CHECK(kept && same(kept->stored, dhcp));

    test("the stored form: 48 bytes, every field there and back");
    auto const s = onProbe(fixedSettings());
    CHECK(settingsOf(storedOf(s)) == s);
}

void settingsRefused() {
    Bench b;
    b.client(0);
    auto const refusedAt = [&](H::ProbeSettings const& s, SettingField field) {
        auto const r = b.refusal(0, H::SettingsWrite{.settings = s});
        return r && r->why == Failure::badSetting && r->at == static_cast<std::uint8_t>(field);
    };
    auto const with = [](auto change) {
        auto s = fixedSettings();
        change(s);
        return s;
    };
    using F = SettingField;

    test("the name: a DNS label");
    for(std::string_view const name : {"", "-probe", "probe-", "pro_be", "pro be", "probé"}) {
        CHECK(refusedAt(with([&](H::ProbeSettings& s) { s.hostname = name; }), F::hostname));
    }
    CHECK(b.reply<H::SettingsState>(0, H::SettingsWrite{.settings = with([](H::ProbeSettings& s) {
                                                            s.hostname
                                                              = std::string(Limit::name, 'a');
                                                        })})
            .has_value());

    test("the address mode: one of the two (no client's wire carries another; a store may)");
    auto unknown = onProbe(fixedSettings());
    unknown.mode = std::bit_cast<AddressMode>(std::uint8_t{7});   // the byte as a store may hold it
    CHECK(refusedField(unknown) == F::addressMode);

    test("a fixed address: a host's, of a network of two hosts at least");
    CHECK(refusedAt(with([](H::ProbeSettings& s) { s.prefix = 0; }), F::prefix));
    CHECK(refusedAt(with([](H::ProbeSettings& s) { s.prefix = 31; }), F::prefix));
    for(auto const a : {Ipv4{{0, 1, 2, 3}},
                        Ipv4{{127, 0, 0, 1}},
                        Ipv4{{224, 0, 0, 251}},
                        Ipv4{{255, 255, 255, 255}},
                        Ipv4{{192, 0, 2, 0}},
                        Ipv4{{192, 0, 2, 255}}})
    {
        CHECK(refusedAt(with([&](H::ProbeSettings& s) { s.address = a; }), F::address));
    }
    test("the prefix's limits taken: a /30 of two hosts, and a /1");
    auto const takes = [&](H::ProbeSettings const& s) {
        return b.reply<H::SettingsState>(0, H::SettingsWrite{.settings = s}).has_value();
    };
    CHECK(takes(with([](H::ProbeSettings& s) {
        s.prefix  = 30;
        s.address = Ipv4{
          {192, 0, 2, 5}
        };
        s.gateway = Ipv4{
          {192, 0, 2, 6}
        };
    })));
    CHECK(takes(with([](H::ProbeSettings& s) { s.prefix = 1; })));

    test("the gateway: none, or another host of the network");
    CHECK(refusedAt(with([](H::ProbeSettings& s) {
                        s.gateway = Ipv4{
                          {198, 51, 100, 1}
                        };
                    }),
                    F::gateway));
    CHECK(refusedAt(with([](H::ProbeSettings& s) {
                        s.gateway = Ipv4{
                          {192, 0, 2, 7}
                        };
                    }),
                    F::gateway));
    CHECK(refusedAt(with([](H::ProbeSettings& s) {
                        s.gateway = Ipv4{
                          {192, 0, 2, 255}
                        };
                    }),
                    F::gateway));
    CHECK(refusedAt(with([](H::ProbeSettings& s) {
                        s.gateway = Ipv4{
                          {192, 0, 2, 0}
                        };
                    }),
                    F::gateway));   // the network's own address
    auto none    = fixedSettings();
    none.gateway = Ipv4{};
    CHECK(b.reply<H::SettingsState>(0, H::SettingsWrite{.settings = none}).has_value());

    test("the SWD clock's bound: not 0");
    CHECK(refusedAt(with([](H::ProbeSettings& s) { s.swdClockMost = kHz(0); }), F::swdClockMost));

    test("a refusal stores nothing, and a store that fails changes nothing");
    auto const before = b.reply<H::SettingsState>(0, H::Settings{});
    CHECK(before && same(before->stored, none));
    b.platform.failStore = true;
    auto const r         = b.refusal(0, H::SettingsWrite{.settings = fixedSettings()});
    CHECK(r && r->why == Failure::store);
    CHECK(b.reply<H::SettingsState>(0, H::Settings{}) == before);
}

// A rename from the probe's page (Service::rename): no session asks for it.
void renamed() {
    test("a rename: the name alone is stored, and runs with the next start");
    Bench b;
    b.client(0);
    CHECK(b.reply<H::SettingsState>(0, H::SettingsWrite{.settings = fixedSettings()}).has_value());
    auto const was = b.probe->service().settings();
    CHECK(b.probe->service().rename("bench-a") == Renamed::stored);
    auto wanted            = was;
    wanted.stored.hostname = decltype(wanted.stored.hostname){std::string_view{"bench-a"}};
    CHECK(b.probe->service().settings() == wanted);

    test("a rename refused changes nothing: a bad name, a store that fails, a probe that restarts");
    CHECK(b.probe->service().rename("-a") == Renamed::badName);
    CHECK(b.probe->service().rename(std::string(33, 'a')) == Renamed::badName);
    b.platform.failStore = true;
    CHECK(b.probe->service().rename("bench-b") == Renamed::notStored);
    b.platform.failStore = false;
    CHECK(b.probe->service().settings() == wanted);
    b.probe->service().leave(Restart::asked);
    CHECK(b.probe->service().rename("bench-b") == Renamed::busy);
    CHECK(b.probe->service().settings() == wanted);
}

void damagedStore() {
    auto const startsWith = [](auto prepare) {
        SimPlatform platform{};
        prepare(platform);
        Service<SimPlatform> const service{platform};
        return service.settings();
    };
    auto const defaults = onProbe(H::ProbeSettings{.hostname     = "kvasir-probe-51000001",
                                                   .mode         = AddressMode::dhcp,
                                                   .address      = {},
                                                   .prefix       = 24,
                                                   .gateway      = {},
                                                   .swdClockMost = kHz(50'000),
                                                   .leaveStuck   = false});
    auto const good
      = [](SimPlatform& p) { CHECK(p.storeSettings(storedOf(onProbe(fixedSettings())))); };

    test("a good record: its settings");
    CHECK(startsWith(good).stored == onProbe(fixedSettings()));

    test("every byte of the record flipped in turn: the defaults, never a damaged setting");
    for(std::size_t i = 0; i != SimProduct::storedBytes; ++i) {
        CHECK(startsWith([&](SimPlatform& p) {
                  good(p);
                  p.memory[i] ^= std::byte{0x01};
              }).stored
              == defaults);
    }

    test("a record cut short, or too long: the defaults");
    CHECK(startsWith([&](SimPlatform& p) {
              good(p);
              p.memory.pop_back();
          }).stored
          == defaults);
    CHECK(startsWith([&](SimPlatform& p) {
              good(p);
              p.memory.push_back(std::byte{});
          }).stored
          == defaults);

    test("a record whose check value holds and whose settings do not: the defaults");
    CHECK(startsWith([](SimPlatform& p) {
              auto stored        = storedOf(onProbe(fixedSettings()));
              stored.hostname[0] = static_cast<std::uint8_t>('-');
              CHECK(p.storeSettings(stored));
          }).stored
          == defaults);
    CHECK(startsWith([](SimPlatform& p) {
              auto stored       = storedOf(onProbe(fixedSettings()));
              stored.leaveStuck = 2;
              CHECK(p.storeSettings(stored));
          }).stored
          == defaults);

    test("a file store: written whole, read at the next start");
    auto const file = std::filesystem::temp_directory_path()
                    / ("kvasir_probe_settings_" + std::to_string(::getpid()) + ".bin");
    std::filesystem::remove(file);
    CHECK(startsWith([&](SimPlatform& p) { p.settingsFile = file; }).stored == defaults);
    CHECK(startsWith([&](SimPlatform& p) {
              p.settingsFile = file;
              good(p);
          }).stored
          == onProbe(fixedSettings()));
    CHECK(startsWith([&](SimPlatform& p) { p.settingsFile = file; }).stored
          == onProbe(fixedSettings()));
    std::filesystem::resize_file(file, SimProduct::storedBytes - 1);
    CHECK(startsWith([&](SimPlatform& p) { p.settingsFile = file; }).stored == defaults);
    std::filesystem::remove(file);
}

void swdClockAtOnce() {
    test("the SWD clock's bound: every Attach, and the clock that runs, at once");
    Bench b;
    b.client(0);
    auto const attached
      = b.reply<H::Attached>(0,
                             H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = kHz(25'000)});
    CHECK(attached && attached->speed == kHz(25'000));
    auto slow         = fixedSettings();
    slow.swdClockMost = kHz(1'000);
    CHECK(b.reply<H::SettingsState>(0, H::SettingsWrite{.settings = slow}).has_value());
    CHECK(b.platform.speed() == kHz(1'000));
    auto const again
      = b.reply<H::Attached>(0,
                             H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = kHz(25'000)});
    CHECK(again && again->speed == kHz(1'000));
    auto fast         = slow;
    fast.swdClockMost = kHz(40'000);
    CHECK(b.reply<H::SettingsState>(0, H::SettingsWrite{.settings = fast}).has_value());
    CHECK(b.platform.speed() == kHz(25'000));   // the Attach's own cap holds
}

// ---- the restart
void rebootSeenByTwo() {
    test("a Reboot: answered, both streams told, then the target let go and the restart");
    Bench      b;
    auto const first  = b.client(0);
    auto const second = b.client(1);
    b.openStream(0, first);
    b.openStream(1, second);
    CHECK(
      b.reply<H::Attached>(0, H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = kHz(25'000)})
        .has_value());
    CHECK(
      b.reply<H::Attached>(1, H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = kHz(25'000)})
        .has_value());
    b.blocks(0);
    b.blocks(1);
    auto const releases = b.platform.releases;
    CHECK(b.reply<H::Done>(1, H::Reboot{}).has_value());
    CHECK_EQ(b.platform.releases, releases);   // a client may still look at the target
    CHECK(!b.platform.restartDue());           // not before the streams were told

    test("a request behind it that would begin something is not taken");
    auto const late = b.framed(H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = kHz(25'000)});
    CHECK_EQ(b.probe->controlReceived(0, late), late.size());
    CHECK(b.controlOut(0).empty());

    b.probe->work();
    for(std::size_t s : {0U, 1U}) {
        auto const told = b.blocks(s);
        auto const restart
          = !told.empty() ? std::get_if<H::ProbeRestart>(&told.back().body) : nullptr;
        CHECK(restart != nullptr && restart->why == Restart::asked && restart->session == second);
    }
    CHECK(b.workUntilLeft());
    CHECK(b.platform.restartDue());
    CHECK_EQ(b.platform.releases, releases + 1);
    CHECK(b.controlOut(0).empty());

    test("the new start: its time from 0, the build as it was, the target untouched");
    auto const resets = b.platform.core0.resets;
    b.restart();
    b.client(0);
    auto const status = b.reply<H::ProbeStatus>(0, H::Status{});
    CHECK(status && status->build == SimProduct::firstBuild && status->uptime < ProbeTime{1000}
          && status->sessions == 1 && !status->attached);
    CHECK_EQ(b.platform.core0.resets, resets);
    CHECK_EQ(b.platform.starts, 1U);

    test("a stream that takes nothing holds the restart up for leaveFlushMost, no longer");
    auto const id = b.client(1);
    b.openStream(0, id);
    CHECK(b.reply<H::Done>(1, H::Reboot{}).has_value());
    for(unsigned i = 0; i != 8; ++i) { b.probe->work(); }
    CHECK(!b.probe->left());   // its blocks are not taken
    b.platform.pass(
      std::chrono::duration_cast<std::chrono::microseconds>(Probe<SimPlatform>::leaveFlushMost));
    CHECK(b.workUntilLeft(2));
}

// ---- the updater against a scripted slot
struct ScriptSlot {
    std::uint32_t                cap{64};
    std::vector<std::byte>       bytes{};
    std::optional<std::uint32_t> failWriteAt{};
    std::optional<std::uint32_t> flipOnReadAt{};
    bool                         failBegin{};
    bool                         failFinish{};
    bool                         ours{true};
    bool                         failSeal{};
    bool                         sealed{};
    unsigned                     begins{};
    unsigned                     drops{};

    [[nodiscard]] std::uint32_t capacity() const { return cap; }

    bool begin(std::uint32_t) {
        ++begins;
        bytes.clear();
        return !failBegin;
    }

    bool write(std::uint32_t              at,
               std::span<std::byte const> in) {
        if(at != bytes.size()
           || (failWriteAt && *failWriteAt >= at && *failWriteAt - at < in.size()))
        {
            return false;
        }
        bytes.insert(bytes.end(), in.begin(), in.end());
        return true;
    }

    [[nodiscard]] bool finish() const { return !failFinish; }

    [[nodiscard]] bool read(std::uint32_t        at,
                            std::span<std::byte> out) const {
        if(at + out.size() > bytes.size()) { return false; }
        for(std::size_t i = 0; i != out.size(); ++i) {
            out[i] = bytes[at + i];
            if(flipOnReadAt == at + i) { out[i] ^= std::byte{0x80}; }
        }
        return true;
    }

    [[nodiscard]] bool forThisProbe(std::uint32_t) const { return ours; }

    bool seal(std::uint32_t) {
        sealed = !failSeal;
        return sealed;
    }

    void drop() {
        ++drops;
        bytes.clear();
    }
};

static_assert(UpdateSlot<ScriptSlot>);

std::vector<std::byte> pattern(std::size_t n) {
    std::vector<std::byte> out(n);
    for(std::size_t i = 0; i != n; ++i) { out[i] = static_cast<std::byte>((i * 7U) + 3U); }
    return out;
}

// Every message of `update` to `u`, each while its frame is still there (a Data's bytes are a view into it): the
// replies.
std::vector<Up::Reply> feed(Updater<ScriptSlot>& u,
                            Bytes const&         update) {
    Up::Frame::Inbox<Bytes> in{};
    in.append(update);
    std::vector<Up::Reply> replies;
    while(!in.pending().empty()) {
        Up::Message message{};
        auto const  taken = in.take(message);
        CHECK(taken.has_value());
        if(!taken) { break; }
        replies.push_back(u.take(message));
        in.release();   // (the frame stays until the next take: pending() would still hold it)
        if(replies.back().status != Up::Status::ok) { break; }
    }
    return replies;
}

void updaterRefusals() {
    using S          = Up::Status;
    auto const image = pattern(40);
    auto const last  = [](std::vector<Up::Reply> const& r) -> std::optional<S> {
        if(r.empty()) { return std::nullopt; }   // no reply: equal to no status
        return r.back().status;
    };

    test("a whole update: every reply ok, the next offset in each, sealed");
    {
        ScriptSlot          slot{};
        Updater<ScriptSlot> u{slot};
        CHECK(u.open(1) == S::ok);
        auto const r = feed(u, updateOf(image, 16));
        CHECK(allOk(r, 5) && r[1].value == 16 && r[2].value == 32 && r[3].value == 40
              && r[4].value == 40);
        CHECK(u.committed() && slot.sealed && slot.bytes == image);
        u.close(1);
        CHECK_EQ(slot.drops, 0U);   // a committed update is kept
    }

    auto const refused = [&](auto prepare, std::vector<std::byte> const& update) {
        ScriptSlot slot{};
        prepare(slot);
        Updater<ScriptSlot> u{slot};
        CHECK(u.open(1) == S::ok);
        auto const r = feed(u, update);
        auto const s = last(r);
        u.close(1);
        CHECK(!u.committed() && !slot.sealed && !u.busy());
        CHECK_EQ(slot.drops, slot.begins);   // whatever was begun, dropped
        return s;
    };
    auto const nothing = [](ScriptSlot&) {};

    test("the size: 0 or past the capacity");
    CHECK(refused(nothing, begin(0)) == S::tooLarge);
    CHECK(refused(nothing, begin(65)) == S::tooLarge);
    {
        ScriptSlot          slot{};
        Updater<ScriptSlot> u{slot};
        CHECK(u.open(1) == S::ok && allOk(feed(u, updateOf(pattern(64))), 3)
              && u.committed());   // the capacity
    }

    test("a slot that cannot be had");
    CHECK(refused([](ScriptSlot& s) { s.failBegin = true; }, updateOf(image)) == S::storeFailed);

    test("messages in the wrong place");
    CHECK(refused(nothing, data(0, std::span{image}.first(4)))
          == S::protocol);                               // a Data before the Begin
    CHECK(refused(nothing, commit(0)) == S::protocol);   // a Commit before the Begin
    CHECK(refused(nothing, join(begin(40), begin(40))) == S::protocol);   // a second Begin
    CHECK(refused(nothing,
                  join(begin(40),
                       data(0, std::span{image}.first(39)),
                       commit(Up::Crc32::of(std::span{image}.first(39)))))
          == S::protocol);   // a Commit before the last Data

    test("an empty Data: no message of the protocol (a Data carries 1 to chunkMost bytes)");
    CHECK(refused(nothing, join(begin(40), data(0, {}))) == S::protocol);
    CHECK(refused(nothing, join(begin(40), data(0, std::span{image}.first(10)), data(10, {})))
          == S::protocol);

    test("a Data out of order: behind, ahead, again");
    for(std::uint32_t const offset : {0U, 9U, 11U}) {
        CHECK(refused(nothing,
                      join(begin(40),
                           data(0, std::span{image}.first(10)),
                           data(offset, std::span{image}.subspan(10, 10))))
              == S::outOfOrder);
    }

    test("a Data past the size, or with a check value that does not hold");
    auto const tooMuch = pattern(41);
    CHECK(refused(nothing, join(begin(40), data(0, tooMuch))) == S::badChunk);
    for(std::size_t bit = 0; bit != 32; ++bit) {
        auto bytes = join(begin(40), data(0, image));
        bytes[beginBytes + dataCrcAt + (bit / 8)]
          ^= static_cast<std::byte>(1U << (bit % 8));   // its CRC
        CHECK(refused(nothing, bytes) == S::badChunk);
    }
    auto bytes = updateOf(image);
    bytes[beginBytes + dataHeaderBytes + 5] ^= std::byte{0x10};   // a byte of the data
    CHECK(refused(nothing, bytes) == S::badChunk);

    test("the Commit's check value wrong by any one bit: badImage");
    for(unsigned bit = 0; bit != 32; ++bit) {
        CHECK(refused(nothing, updateOf(image, 16, Up::Crc32::of(image) ^ (1U << bit)))
              == S::badImage);
    }

    test("a slot that does not take it, or gives back what it did not take");
    CHECK(refused([](ScriptSlot& s) { s.failWriteAt = 20; }, updateOf(image, 16))
          == S::storeFailed);
    CHECK(refused([](ScriptSlot& s) { s.failFinish = true; }, updateOf(image)) == S::storeFailed);
    CHECK(refused([](ScriptSlot& s) { s.flipOnReadAt = 39; }, updateOf(image)) == S::storeFailed);
    CHECK(refused([](ScriptSlot& s) { s.failSeal = true; }, updateOf(image)) == S::storeFailed);

    test("a whole image that is not this probe's");
    CHECK(refused([](ScriptSlot& s) { s.ours = false; }, updateOf(image)) == S::notForThisProbe);

    test("one update at a time; the next after the first ended");
    ScriptSlot          slot{};
    Updater<ScriptSlot> u{slot};
    CHECK(u.open(1) == S::ok && u.open(2) == S::busy && u.busy());
    u.close(2);   // not its update: nothing happens to it
    CHECK(u.busy());
    u.close(1);
    CHECK(!u.busy() && u.open(2) == S::ok);
}

void updaterCuts() {
    test("an update cut after any message: dropped, and the next one from 0 goes through");
    auto const image  = pattern(50);
    auto const update = updateOf(image, 8);
    auto const ends   = messageEnds(update);
    for(std::size_t cut = 0; cut != ends.size();
        ++cut) {   // the last message, the Commit, is not cut
        ScriptSlot          slot{};
        Updater<ScriptSlot> u{slot};
        CHECK(u.open(1) == Up::Status::ok);
        auto const begun = std::vector<std::byte>(
          update.begin(),
          update.begin() + static_cast<std::ptrdiff_t>(cut == 0 ? 0 : ends[cut - 1]));
        CHECK(allOk(feed(u, begun), cut));
        u.close(1);
        CHECK(!slot.sealed && slot.drops == (cut == 0 ? 0U : 1U) && slot.bytes.empty());
        CHECK(u.open(2) == Up::Status::ok);
        CHECK(allOk(feed(u, update), ends.size()));
        CHECK(slot.sealed && slot.bytes == image);
    }
}

// ---- the same through bytes, across the restart
constexpr std::string_view newBuild{"simulated probe 2"};

void updateThroughBytes() {
    test("the Hello: the image that runs, its place, what the other takes");
    Bench      b;
    auto const watcher = b.client(0);
    b.openStream(0, watcher);
    auto const hello = b.updateHello(1);
    CHECK(hello && hello->status == Up::Status::ok && !hello->onTrial && hello->slot == 0
          && hello->capacity == SimSlot::capacityBytes
          && hello->build.view() == SimProduct::firstBuild);

    test("a second updater is told busy and closed");
    auto const second = b.updateHello(2);
    CHECK(second && second->status == Up::Status::busy && b.probe->controlShouldClose(2));
    b.probe->controlClosed(2);

    test("the image in pieces of every size, the log path served meanwhile");
    auto const image  = SimSlot::makeImage(newBuild, 10'000);
    auto const update = updateOf(image, 3000);
    auto const head   = std::vector<std::byte>(update.begin(), update.begin() + 3000);
    CHECK(allOk(b.send(1, head, 1), 1));   // the Begin byte by byte, and the first Data not whole
    CHECK(b.reply<H::ProbeStatus>(0, H::Status{}).has_value());
    auto const rest    = std::vector<std::byte>(update.begin() + 3000, update.end());
    auto const replies = b.send(1, rest, 777);
    CHECK(allOk(replies, 5) && replies.back().value == image.size());
    CHECK(b.platform.slot(1).sealed);

    test("committed: the watcher's stream told, then the restart into the new image, on trial");
    b.probe->work();
    auto const        told = b.blocks(0);
    auto const* const restart
      = !told.empty() ? std::get_if<H::ProbeRestart>(&told.back().body) : nullptr;
    CHECK(restart != nullptr && restart->why == Restart::update);
    CHECK(b.workUntilLeft());
    b.restart();
    CHECK(b.platform.onTrial() && b.platform.runningSlot() == 1 && b.platform.build() == newBuild);

    test("a client reaches it and its target answers: kept");
    b.client(0);
    CHECK(b.attach(0));
    b.probe->work();
    CHECK(!b.platform.onTrial() && b.platform.buys == 1);
    auto const status = b.reply<H::ProbeStatus>(0, H::Status{});
    CHECK(status && status->build == newBuild);

    test("kept: a Reboot starts it again, not the one before");
    CHECK(b.reply<H::Done>(0, H::Reboot{}).has_value());
    CHECK(b.workUntilLeft());
    b.restart();
    CHECK(b.platform.runningSlot() == 1 && b.platform.build() == newBuild
          && b.platform.fallBacks == 0);

    test("no place for a second image: unsupported, closed, the probe serves on");
    b.client(0);
    b.platform.slot(0).none = true;
    auto const none         = b.updateHello(1);
    CHECK(none && none->status == Up::Status::unsupported && none->capacity == 0
          && b.probe->controlShouldClose(1));
    b.probe->controlClosed(1);
    CHECK(b.reply<H::ProbeStatus>(0, H::Status{}).has_value());
}

// A log ring in the simulated target's RAM, as probe_test's: bytes 0, 1, 2, ... in turn.
struct LogRing {
    static constexpr std::uint32_t block  = SimPlatform::ramBase + 0x1000;
    static constexpr std::uint32_t buffer = SimPlatform::ramBase + 0x2000;
    static constexpr std::uint32_t size   = 4096;

    explicit LogRing(SwdSim::Ram& memory) : ram_{memory} {
        for(std::uint32_t i = 0; i != 16; ++i) {
            ram_.writeByte(
              block + i,
              static_cast<std::uint8_t>(i < RttBlock::id.size() ? RttBlock::id[i] : '\0'));
        }
        ram_.setWord(block + RttBlock::upCountAt, 1);
        ram_.setWord(block + RttBlock::downCountAt, 0);
        ram_.setWord(descriptor + RttBlock::nameField, 0);
        ram_.setWord(descriptor + RttBlock::bufferField, buffer);
        ram_.setWord(descriptor + RttBlock::sizeField, size);
        ram_.setWord(descriptor + RttBlock::writeOffsetField, 0);
        ram_.setWord(descriptor + RttBlock::readOffsetField, 0);
        ram_.setWord(descriptor + RttBlock::flagsField, 0);
    }

    /// `count` more bytes: all or nothing.
    bool log(std::uint32_t count) {
        auto const wr = ram_.word(descriptor + RttBlock::writeOffsetField);
        auto const rd = ram_.word(descriptor + RttBlock::readOffsetField);
        if(RttBlock::space(size, wr, rd) < count) { return false; }
        for(std::uint32_t i = 0; i != count; ++i) {
            ram_.writeByte(buffer + ((wr + i) % size), static_cast<std::uint8_t>(logged + i));
        }
        ram_.setWord(descriptor + RttBlock::writeOffsetField, (wr + count) % size);
        logged += count;
        return true;
    }

    std::uint32_t logged{};

    /// The bytes logged that nobody has read from the ring yet (its read offset is behind them).
    [[nodiscard]] std::uint32_t unread() const {
        auto const wr = ram_.word(descriptor + RttBlock::writeOffsetField);
        auto const rd = ram_.word(descriptor + RttBlock::readOffsetField);
        return (wr + size - rd) % size;
    }

private:
    static constexpr std::uint32_t descriptor = block + RttBlock::descriptorAt(0);

    SwdSim::Ram& ram_;
};

// The log's bytes in `blocks` continue at `next`: true if every one does.
bool logFollows(std::vector<H::Block> const& blocks,
                std::uint32_t&               next) {
    for(auto const& block : blocks) {
        auto const* const data = std::get_if<H::RttData>(&block.body);
        if(data == nullptr) { continue; }
        for(auto const byte : data->data) {
            if(byte != static_cast<std::byte>(static_cast<std::uint8_t>(next))) { return false; }
            ++next;
        }
    }
    return true;
}

void logThroughUpdate() {
    test("the target's log runs on through an update, up to its Commit; then it ends");
    Bench      b;
    LogRing    ring{b.platform.ram};
    auto const a = b.client(0);
    CHECK(
      b.reply<H::Attached>(0, H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = kHz(25'000)})
        .has_value());
    b.openStream(0, a);
    CHECK(b.reply<H::RttOpened>(0,
                                H::RttOpen{.block    = LogRing::block,
                                           .buffers  = 1,
                                           .epoch    = 0,
                                           .lossless = true,
                                           .resume   = {}})
            .has_value());
    CHECK(b.updateHello(1).has_value());
    auto const    image  = SimSlot::makeImage(newBuild, 3 * Up::chunkMost);
    auto const    update = updateOf(image);
    auto const    ends   = messageEnds(update);
    std::uint32_t next{};
    std::size_t   from{};
    for(std::size_t m = 0; m + 1 != ends.size(); ++m) {   // every message but the Commit
        CHECK(ring.log(100));
        auto const replies
          = b.send(1,
                   std::vector<std::byte>(update.begin() + static_cast<std::ptrdiff_t>(from),
                                          update.begin() + static_cast<std::ptrdiff_t>(ends[m])));
        CHECK(allOk(replies, 1));
        from = ends[m];
        while(b.probe->work()) {}
        CHECK(logFollows(b.blocks(0), next) && next == ring.logged);
    }
    CHECK(allOk(b.send(1,
                       std::vector<std::byte>(update.begin() + static_cast<std::ptrdiff_t>(from),
                                              update.end())),
                1));
    CHECK(ring.log(100));
    b.probe->work();   // the restart: the stream told
    auto const last = b.blocks(0);
    CHECK(logFollows(last, next)
          && next == ring.logged - 100);   // nothing of what came after the Commit
    CHECK(!last.empty() && std::holds_alternative<H::ProbeRestart>(last.back().body));
    CHECK(b.workUntilLeft());
}

// An update through bytes up to the restart into it.
// O9 (2026-12-07): what the pump had read when a Reboot came - taken from the target's ring, held in the stream ring
// for a client whose stream was full - goes out before the ProbeRestart. Before, a restart ended the log where it
// began: those blocks were gone, and the target's ring had moved its read offset past them (a 229 run lost 123 lines,
// said and not counted). What the client gets runs on without a hole up to the target's read offset; what the ring
// still holds is the next run's.
void readLogHandedBeforeRestart() {
    test("a Reboot: every block the pump read goes out in front of the ProbeRestart");
    Bench      b;
    LogRing    ring{b.platform.ram};
    auto const a = b.client(0);
    CHECK(
      b.reply<H::Attached>(0, H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = kHz(25'000)})
        .has_value());
    b.openStream(0, a);
    CHECK(b.reply<H::RttOpened>(0,
                                H::RttOpen{.block    = LogRing::block,
                                           .buffers  = 1,
                                           .epoch    = 0,
                                           .lossless = true,
                                           .resume   = {}})
            .has_value());
    std::vector<H::Block> got = b.blocks(0);
    // the client reads nothing for a while: its stream out fills, the stream ring holds what the pump read on
    for(int i = 0; i != 24; ++i) {
        static_cast<void>(
          ring.log(1000U - (static_cast<std::uint32_t>(i) * 37U % 900U)));   // blocks of many sizes
        for(int w = 0; w != 8; ++w) { b.probe->work(); }
    }
    CHECK(!b.probe->streamPending(0).empty());
    CHECK(b.reply<H::Done>(0, H::Reboot{}).has_value());
    for(unsigned i = 0; i != 256 && !b.probe->left(); ++i) {
        b.probe->work();
        b.platform.pass(std::chrono::milliseconds{2});
        auto more = b.blocks(0);
        got.insert(got.end(), more.begin(), more.end());
    }
    CHECK(b.probe->left());
    auto more = b.blocks(0);
    got.insert(got.end(), more.begin(), more.end());
    std::uint32_t next{};
    CHECK(logFollows(got, next));
    // every byte the target's ring was read past is with the client
    CHECK_EQ(next, ring.logged - ring.unread());
    CHECK(next > 4096U);   // more than the target's ring holds
    CHECK(!got.empty() && std::holds_alternative<H::ProbeRestart>(got.back().body));
}

// The printer looks at its target between two passes over its stream. A restart that answered none of these looks kept
// it waiting for its answer, its stream unread, until the probe was gone: what the stream still held was lost.
void readerServedBeforeRestart() {
    test("a Reboot: a reader's looks at its target are answered until its stream is handed out");
    Bench      b;
    LogRing    ring{b.platform.ram};
    auto const a = b.client(0);
    CHECK(b.attach(0));
    b.openStream(0, a);
    CHECK(b.reply<H::RttOpened>(0,
                                H::RttOpen{.block    = LogRing::block,
                                           .buffers  = 1,
                                           .epoch    = 0,
                                           .lossless = true,
                                           .resume   = {}})
            .has_value());
    std::vector<H::Block> got = b.blocks(0);
    for(int i = 0; i != 24; ++i) {
        static_cast<void>(ring.log(900));
        for(int w = 0; w != 8; ++w) { b.probe->work(); }
    }
    CHECK(!b.probe->streamPending(0).empty());
    b.client(1);
    CHECK(b.reply<H::Done>(1, H::Reboot{}).has_value());
    unsigned   looks{};
    auto const toldLast = [](std::vector<H::Block> const& blocks) {
        return !blocks.empty() && std::holds_alternative<H::ProbeRestart>(blocks.back().body);
    };
    while(looks != 256 && !toldLast(got)) {
        CHECK(b.reply<CoreState>(0, H::CoreStatus{}).has_value());
        H::Access access{};
        access.ops.push_back(
          AccessOp{.kind = AccessKind::read, .address = SimPlatform::ramBase, .size = 4});
        CHECK(b.reply<H::Accessed>(0, access).has_value());
        ++looks;
        auto more = b.blocks(0);
        got.insert(got.end(), more.begin(), more.end());
        b.probe->work();
    }
    CHECK(looks > 1 && toldLast(got) && !b.probe->left());
    std::uint32_t next{};
    CHECK(logFollows(got, next));
    CHECK_EQ(next, ring.logged - ring.unread());

    test("  and for readersTime behind its stream's last bytes: it may not have taken them yet");
    b.probe->work();
    b.platform.pass(Probe<SimPlatform>::readersTime - std::chrono::milliseconds{1});
    b.probe->work();
    CHECK(!b.probe->left() && b.reply<CoreState>(0, H::CoreStatus{}).has_value());
    b.platform.pass(std::chrono::milliseconds{1});
    CHECK(b.workUntilLeft(2));

    test("  no longer than its reader stays");
    {
        Bench      c;
        auto const reader = c.client(0);
        c.openStream(0, reader);
        c.client(1);
        CHECK(c.reply<H::Done>(1, H::Reboot{}).has_value());
        for(unsigned i = 0; i != 8; ++i) {
            c.probe->work();
            c.blocks(0);
        }
        CHECK(!c.probe->left());
        c.probe->controlClosed(0);
        c.probe->streamClosed(0);
        c.probe->work();
        CHECK(c.probe->left());
    }

    test("  and a request that would begin something is not: its client waits for the end");
    {
        Bench      c;
        auto const reader = c.client(0);
        c.openStream(0, reader);   // unread from here on: the restart waits for it
        c.client(1);
        CHECK(c.reply<H::Done>(1, H::Reboot{}).has_value());
        CHECK(!c.attach(0));
        CHECK(c.controlOut(0).empty());
        CHECK_EQ(c.platform.target.wakeUps, 0U);
        for(unsigned i = 0; i != 8; ++i) { c.probe->work(); }
        CHECK(!c.probe->left() && c.controlOut(0).empty());
        // nor what it sent behind it, a look that would be answered alone: answers come in the requests' order
        CHECK(!c.ask(0, H::CoreStatus{}).has_value());
        c.platform.pass(std::chrono::duration_cast<std::chrono::microseconds>(
          Probe<SimPlatform>::leaveFlushMost));
        CHECK(c.workUntilLeft(2));
    }

    test("  what else a printer asks between two passes: answered too, up to its Detach");
    {
        Bench      c;
        auto const reader = c.client(0);
        CHECK(c.attach(0));
        c.openStream(0, reader);
        c.client(1);
        CHECK(c.reply<H::Done>(1, H::Reboot{}).has_value());
        CHECK(c.reply<H::ProbeStatus>(0, H::Status{}).has_value());
        // (no RTT is open here: refused, which is an answer)
        CHECK(c.ask(0, H::RttWrite{.ring = 0, .data = Bytes(1, std::byte{1})}).has_value());
        CHECK(c.reply<H::Done>(0, H::Detach{}).has_value());
        CHECK(!c.probe->left());
    }
}

// The printer's own wait goes to the probe in slices of 10 ms, one behind the other, its stream read between two. One
// left unanswered by the restart kept the printer from its stream until the probe was gone, as an unanswered look did.
void waitsServedBeforeRestart() {
    test(
      "a Reboot while a printer waits for a value: the slice under way answered, and the ones "
      "behind it, until its stream is handed out");
    auto const slice = [](std::chrono::milliseconds time) {
        return H::Wait{.address = SimPlatform::ramBase + 0x40,
                       .size    = 4,
                       .mask    = ~std::uint64_t{},
                       .what    = WaitFor::changed,
                       .value   = 0,
                       .timeout = time};
    };
    Bench      b;
    LogRing    ring{b.platform.ram};
    auto const a = b.client(0);
    CHECK(b.attach(0));
    b.openStream(0, a);
    CHECK(b.reply<H::RttOpened>(0,
                                H::RttOpen{.block    = LogRing::block,
                                           .buffers  = 1,
                                           .epoch    = 0,
                                           .lossless = true,
                                           .resume   = {}})
            .has_value());
    std::vector<H::Block> got = b.blocks(0);
    for(int i = 0; i != 24; ++i) {
        static_cast<void>(ring.log(900));
        for(int w = 0; w != 8; ++w) { b.probe->work(); }
    }
    CHECK(!b.probe->streamPending(0).empty());
    b.client(1);
    auto const bytes = b.framed(slice(std::chrono::milliseconds{10}));
    CHECK_EQ(b.probe->controlReceived(0, bytes), bytes.size());
    CHECK(b.controlOut(0).empty());   // it goes on
    CHECK(b.reply<H::Done>(1, H::Reboot{}).has_value());
    auto const toldLast = [](std::vector<H::Block> const& blocks) {
        return !blocks.empty() && std::holds_alternative<H::ProbeRestart>(blocks.back().body);
    };
    unsigned answered{};
    for(unsigned step = 0; step != 2000 && !toldLast(got) && !b.probe->left(); ++step) {
        b.probe->work();
        b.platform.pass(std::chrono::milliseconds{1});
        auto const out = b.controlOut(0);
        if(out.empty()) { continue; }   // no look at the stream while the answer is out
        auto const answer = Client::answer(out);
        CHECK(answer && answer->result && std::holds_alternative<H::Waited>(*answer->result));
        ++answered;
        auto more = b.blocks(0);
        got.insert(got.end(), more.begin(), more.end());
        CHECK_EQ(b.probe->controlReceived(0, bytes), bytes.size());
    }
    CHECK(answered > 1 && toldLast(got) && !b.probe->left());
    std::uint32_t next{};
    CHECK(logFollows(got, next));
    CHECK_EQ(next, ring.logged - ring.unread());

    test("  one longer than the probe stays holds no restart up: it ends with the connection");
    {
        Bench      c;
        auto const reader = c.client(0);
        CHECK(c.attach(0));
        c.openStream(0, reader);
        c.client(1);
        auto const from = c.platform.now();
        auto const hour = c.framed(slice(std::chrono::hours{1}));
        CHECK_EQ(c.probe->controlReceived(0, hour), hour.size());
        CHECK(c.reply<H::Done>(1, H::Reboot{}).has_value());
        c.probe->work();
        CHECK(!c.blocks(0).empty());
        CHECK(c.workUntilLeft());
        CHECK(c.controlOut(0).empty());
        CHECK(c.platform.now() - from < Probe<SimPlatform>::leaveFlushMost);
    }
}

void updated(Bench& b) {
    auto const hello = b.updateHello(1);
    CHECK(hello && hello->status == Up::Status::ok);
    CHECK(allOk(b.send(1, updateOf(SimSlot::makeImage(newBuild, 100))), 3));
    CHECK(b.workUntilLeft());
    b.restart();
    CHECK(b.platform.onTrial() && b.platform.build() == newBuild);
}

// ---- the trial: core/Probe.hpp's table, line by line
void trialWithoutClient() {
    test("no client within the trial time: the image before runs again");
    {
        Bench b;
        b.platform.trial = std::chrono::milliseconds{500};
        updated(b);
        CHECK(!b.probe->work() || !b.probe->left());
        b.platform.pass(std::chrono::milliseconds{500});
        CHECK(b.workUntilLeft(2));
        b.restart();
        CHECK(!b.platform.onTrial() && b.platform.runningSlot() == 0
              && b.platform.build() == SimProduct::firstBuild && b.platform.fallBacks == 1);
    }

    test("a crash of an image on trial: the image before");
    {
        Bench b;
        updated(b);
        b.platform.crash();
        b.restart();
        CHECK(!b.platform.onTrial() && b.platform.build() == SimProduct::firstBuild);
    }
}

void trialWithClient() {
    test("a client's Hello alone does not keep it: a crash behind it brings the image before");
    {
        Bench b;
        updated(b);
        b.client(0);
        CHECK(b.reply<H::ProbeStatus>(0, H::Status{}).has_value());
        for(int i = 0; i != 8; ++i) { b.probe->work(); }
        CHECK(b.platform.onTrial() && b.platform.buys == 0);
        b.platform.crash();
        b.restart();
        CHECK(b.platform.build() == SimProduct::firstBuild && b.platform.fallBacks == 1);
    }

    test("a client and a target that answers: kept at the next step");
    {
        Bench b;
        updated(b);
        b.client(0);
        CHECK(b.attach(0));
        b.probe->work();
        CHECK(!b.platform.onTrial() && b.platform.buys == 1);
        b.platform.crash();
        b.restart();
        CHECK(b.platform.build() == newBuild);   // its own from now on
    }

    test("a client and no target: kept once it ran half the trial's time");
    {
        Bench b;
        updated(b);
        b.client(0);
        b.platform.pass((b.platform.trial / 2) - std::chrono::seconds{1});
        b.probe->work();
        CHECK(b.platform.onTrial());
        b.platform.pass(std::chrono::seconds{1});
        b.probe->work();
        CHECK(!b.platform.onTrial() && b.platform.buys == 1 && !b.probe->left());
    }

    test("a client whose target does not answer: its Attach is no proof");
    {
        Bench b;
        updated(b);
        b.platform.target.absent = true;
        b.client(0);
        CHECK(!b.attach(0));
        b.probe->work();
        CHECK(b.platform.onTrial());
        b.platform.target.absent = false;
        CHECK(b.attach(0));
        b.probe->work();
        CHECK(!b.platform.onTrial());
    }

    test("  nor one refused behind the port's power-up: every access to the core fails");
    {
        Bench b;
        updated(b);
        b.platform.busFaults = true;
        b.client(0);
        CHECK(!b.attach(0));
        b.probe->work();
        CHECK(b.platform.onTrial() && b.platform.buys == 0);
        b.platform.busFaults = false;
        CHECK(b.attach(0));
        b.probe->work();
        CHECK(!b.platform.onTrial() && b.platform.buys == 1);
    }

    test("a client that comes after that time: kept at the next step");
    {
        Bench b;
        updated(b);
        b.platform.pass(b.platform.trial - std::chrono::seconds{1});
        b.probe->work();
        CHECK(b.platform.onTrial() && !b.probe->left());
        b.client(0);
        b.probe->work();
        CHECK(!b.platform.onTrial());
    }
}

// What counts as a client: whatever reached the probe over a channel, in any schema.
void trialWhoIsAClient() {
    auto const keptAtHalf = [](auto reach) {
        Bench b;
        updated(b);
        reach(b);
        CHECK(b.platform.onTrial());
        b.platform.pass(b.platform.trial / 2);
        b.probe->work();
        CHECK(!b.platform.onTrial() && b.platform.buys == 1);
    };
    test("a client of another schema");
    keptAtHalf([](Bench& b) {
        CHECK(b.probe->controlOpened(0));
        b.controlOut(0);
        auto const other = Client::preamble(schemaHash ^ 1U);
        CHECK_EQ(b.probe->controlReceived(0, other), other.size());
        CHECK(b.probe->controlShouldClose(0));
        b.probe->controlClosed(0);
    });
    test("a stream channel's preamble, of this schema and of another");
    for(auto const schema : {schemaHash, schemaHash ^ 1U}) {
        keptAtHalf([schema](Bench& b) {
            b.probe->streamOpened(0);
            b.streamOut(0);
            auto const mine = Client::preamble(schema);
            CHECK_EQ(b.probe->streamReceived(0, mine), mine.size());
        });
    }
    test("the update's opening");
    keptAtHalf([](Bench& b) {
        CHECK(b.updateHello(0).has_value());
        b.probe->controlClosed(0);
    });
    test("what is none of the probe's: no client, the image before runs again");
    {
        Bench b;
        updated(b);
        CHECK(b.probe->controlOpened(0));
        b.controlOut(0);
        Bytes const foreign(64, std::byte{0x47});
        static_cast<void>(b.probe->controlReceived(0, foreign));
        b.platform.pass(b.platform.trial);
        CHECK(b.workUntilLeft(2));
        b.restart();
        CHECK(b.platform.build() == SimProduct::firstBuild);
    }
}

void trialAsked() {
    test("a Reboot of an image on trial: the same image, on trial from the start again");
    {
        Bench b;
        updated(b);
        b.client(0);
        b.platform.pass(std::chrono::seconds{10});
        CHECK(b.reply<H::Done>(0, H::Reboot{}).has_value());
        CHECK(b.workUntilLeft());
        b.restart();
        CHECK(b.platform.onTrial() && b.platform.build() == newBuild && b.platform.fallBacks == 0);
        // the client of the run before counts no more
        b.platform.pass(b.platform.trial);
        CHECK(b.workUntilLeft(2));
        b.restart();
        CHECK(b.platform.build() == SimProduct::firstBuild);
    }

    test("another update meanwhile: busy, and the image to fall back to is whole; taken once kept");
    {
        Bench b;
        updated(b);
        auto const hello = b.updateHello(1);
        CHECK(hello && hello->status == Up::Status::busy && hello->onTrial
              && b.probe->controlShouldClose(1));
        b.probe->controlClosed(1);
        CHECK(b.platform.slot(0).sealed && b.platform.slot(0).stamp() == SimProduct::firstBuild);
        b.platform.pass(b.platform.trial / 2);
        b.probe->work();
        auto const again = b.updateHello(1);
        CHECK(again && again->status == Up::Status::ok && !again->onTrial);
    }

    test("a buy that fails: on trial still, asked again at the next client, given up at the end");
    {
        Bench b;
        updated(b);
        b.platform.failBuy = true;
        b.client(0);
        CHECK(b.attach(0));
        b.probe->work();
        CHECK(b.platform.onTrial());
        b.platform.failBuy = false;
        b.probe->work();
        CHECK(b.platform.onTrial());   // not at every step: a buy writes the flash
        b.client(1);
        b.probe->work();
        CHECK(!b.platform.onTrial() && b.platform.buys == 1);
    }
}

// The probe's core on `b`'s platform crashes, and the next start is made: the guard's count runs.
void crashed(Bench& b,
             bool   healthy = false) {
    b.platform.crash(healthy);
    b.restart();
}

void crashLoop() {
    // an image kept, the one it replaced in the other place
    auto const kept = [](Bench& b) {
        updated(b);
        b.client(0);
        CHECK(b.attach(0));
        b.probe->work();
        CHECK(!b.platform.onTrial());
    };
    test("a kept image that crashes at every start: at the limit the image before it runs again");
    {
        Bench b;
        kept(b);
        for(unsigned i = 1; i != SimProduct::crashLimit; ++i) {
            crashed(b);
            CHECK(b.platform.build() == newBuild && b.platform.wentBack == 0);
        }
        crashed(b);
        CHECK(b.platform.build() == SimProduct::firstBuild && b.platform.wentBack == 1
              && !b.platform.onTrial());

        test("  and that one crashes as well: it runs on, and takes an update");
        for(unsigned i = 0; i != 2 * SimProduct::crashLimit; ++i) { crashed(b); }
        CHECK(b.platform.build() == SimProduct::firstBuild && b.platform.wentBack == 1);
        auto const hello = b.updateHello(1);
        CHECK(hello && hello->status == Up::Status::ok);
    }

    test("a run that lasted between the crashes: counted from the start again");
    {
        Bench b;
        kept(b);
        for(unsigned i = 0; i != 3 * SimProduct::crashLimit; ++i) { crashed(b, i % 2 == 0); }
        CHECK(b.platform.build() == newBuild && b.platform.wentBack == 0);
    }

    test("an image that failed its trial is nothing to go back to");
    {
        Bench b;
        updated(b);
        crashed(b);
        CHECK(b.platform.build() == SimProduct::firstBuild && b.platform.slot(1).sealed);
        for(unsigned i = 0; i != 3 * SimProduct::crashLimit; ++i) { crashed(b); }
        CHECK(b.platform.build() == SimProduct::firstBuild && b.platform.wentBack == 0);
    }

    test("the decision: a failure, a kept image that runs, a kept one beside it");
    CHECK((CrashLoop{.failed = true, .onTrial = false, .otherKept = true}.goesBack()));
    CHECK(!(CrashLoop{.failed = false, .onTrial = false, .otherKept = true}.goesBack()));
    CHECK(!(CrashLoop{.failed = true, .onTrial = true, .otherKept = true}.goesBack()));
    CHECK(!(CrashLoop{.failed = true, .onTrial = false, .otherKept = false}.goesBack()));
}

// The image that crashes on purpose (core/CrashTest.hpp): kept first, then at the guard's limit, and never for good.
void crashTestImage() {
    using KvasirProbe::CrashKind;
    using KvasirProbe::CrashTest;
    using namespace std::chrono_literals;
    test("the crash test image: when it crashes");
    constexpr CrashTest loop{.kind = CrashKind::panic, .loop = true};
    CHECK(!loop.due(4999ms) && loop.due(5s));
    CHECK(!(CrashTest{.kind = CrashKind::panic, .loop = true, .onTrial = true}.due(1h)));
    // past the limit at which the probe leaves such an image, and then no more: it can take an update
    static_assert(CrashTest::loopEnds > SimProduct::crashLimit);
    CHECK((CrashTest{.kind = CrashKind::hang, .loop = true, .failedBefore = 5}.due(5s)));
    CHECK(!(CrashTest{.kind = CrashKind::hang, .loop = true, .failedBefore = 6}.due(1h)));

    constexpr CrashTest once{.kind = CrashKind::fault};
    CHECK(!once.due(59s) && once.due(60s));
    CHECK(!(CrashTest{.kind = CrashKind::fault, .failedBefore = 1}.due(1h)));
    CHECK(!(CrashTest{.kind = CrashKind::fault, .onTrial = true}.due(1h)));
    CHECK(!CrashTest{}.due(1h) && !(CrashTest{.loop = true}.due(1h)));
}

// A client on control slot `c` attached to core 0 that began a flashing and programmed a sector (an image of one,
// not verified yet): the target's core halted at the flash routines' stub.
void flashingClient(Bench&                    b,
                    SwdSim::Rp2350Chip const& chip,
                    std::size_t               c) {
    b.client(c);
    CHECK(
      b.reply<H::Attached>(c, H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = kHz(25'000)})
        .has_value());
    CHECK(b.reply<H::FlashBegun>(c, H::FlashBegin{}).has_value());
    std::array<std::byte, 4096> sector{};
    sector.fill(std::byte{0x5A});
    auto const crc = KvasirProbe::SimFlash::crcOf(sector);
    CHECK(
      b.reply<H::FlashPlanned>(c, H::FlashPlan{.address = 0x1000'0000, .present = 1, .crcs = {crc}})
        .has_value());
    H::FlashData const data{.address = 0x1000'0000,
                            .crc     = crc,
                            .data    = std::vector<std::byte>(4096, std::byte{0x5A})};
    CHECK(b.reply<H::FlashStored>(c, data).has_value());
    // the first sector's erase, then its program (an image of one sector: nothing to verify in front of it)
    for(unsigned i = 0; i != 1000; ++i) {
        auto const synced = b.reply<H::FlashSynced>(c, H::FlashSync{});
        if(!synced || synced->pending == 0) { break; }
    }
    CHECK(chip.flash[0] == 0x5A);
    CHECK(chip.coreHalted() && !chip.runsFirmware());
}

void restartWhileFlashing() {
    test(
      "an update committed while another client flashes: the flashing ended and the target's image "
      "booted before the restart");
    {
        Bench b;
        auto& chip = b.platform.useFlashChip();
        flashingClient(b, chip, 0);
        auto const releases = b.platform.releases;
        auto const hello    = b.updateHello(1);
        CHECK(hello && hello->status == Up::Status::ok);
        CHECK(allOk(b.send(1, updateOf(SimSlot::makeImage(newBuild, 100))), 3));
        CHECK(chip.runsFirmware() && !chip.coreHalted());
        CHECK(chip.flash[0] == 0x5A);   // what was programmed stays
        CHECK(b.workUntilLeft());
        CHECK_EQ(b.platform.releases, releases + 1);
        b.restart();
        CHECK(b.platform.build() == newBuild);
    }

    test(
      "an image on trial given up while a client that reached it flashes: the flashing ended "
      "first");
    {
        Bench b;
        updated(b);
        auto& chip         = b.platform.useFlashChip();
        b.platform.failBuy = true;   // the client reaches it, the image cannot be kept
        flashingClient(b, chip, 0);
        CHECK(b.platform.onTrial());
        b.platform.pass(b.platform.trial);
        CHECK(b.workUntilLeft(2));
        CHECK(chip.runsFirmware() && !chip.coreHalted());
        b.restart();
        CHECK(b.platform.build() == SimProduct::firstBuild && b.platform.fallBacks == 1);
    }
}

// A rename from the page cuts nothing of the clients' short: it is refused, and its restart waits.
void renameBesideWork() {
    auto const name = [](Bench& b) {
        return std::string{std::string_view{b.probe->service().settings().stored.hostname}};
    };
    test(
      "a rename while a client flashes the target: refused, nothing stored, the flashing goes on");
    {
        Bench      b;
        auto&      chip = b.platform.useFlashChip();
        auto const was  = name(b);
        flashingClient(b, chip, 0);
        CHECK(b.probe->rename("bench-a") == Renamed::busy);
        CHECK(name(b) == was);
        CHECK(!b.probe->service().leaving() && b.probe->service().flashing());

        test("... taken behind it; a flashing begun before the restart holds the restart back");
        CHECK(b.reply<H::FlashEnded>(0, H::FlashEnd{}).has_value());
        CHECK(b.probe->rename("bench-a") == Renamed::stored);
        CHECK(name(b) == "bench-a");
        CHECK(b.reply<H::FlashBegun>(0, H::FlashBegin{}).has_value());
        CHECK(!b.probe->restartRenamed());
        CHECK(!b.probe->service().leaving() && b.probe->service().flashing());
        CHECK(b.reply<H::FlashEnded>(0, H::FlashEnd{}).has_value());
        CHECK(b.probe->restartRenamed());
        CHECK(b.workUntilLeft());
        b.restart();
        CHECK(b.probe->service().settings().running.hostname == "bench-a");
    }

    test("a rename while the probe takes an update of its own: refused; taken once it is over");
    {
        Bench      b;
        auto const hello = b.updateHello(1);
        CHECK(hello && hello->status == Up::Status::ok);
        CHECK(b.probe->rename("bench-a") == Renamed::busy);
        CHECK(!b.probe->restartRenamed());
        CHECK(!b.probe->service().leaving());
        b.probe->controlClosed(1);
        CHECK(b.probe->rename("bench-a") == Renamed::stored);
    }
}

void updateWaitsForRoom() {
    test(
      "replies nobody takes: the update waits in the input while the output has no room for the "
      "next reply, and goes on once they are taken");
    Bench b;
    CHECK(b.updateHello(1).has_value());
    auto const  image  = SimSlot::makeImage(newBuild, 2000);
    auto const  update = updateOf(image, 1);   // a Data a byte: more replies than the output holds
    std::size_t at{};
    while(at != update.size()) {
        auto const taken = b.probe->controlReceived(1, std::span{update}.subspan(at));
        if(taken == 0) { break; }
        at += taken;
    }
    CHECK(at < update.size());   // held back: neither taken nor dropped
    CHECK(b.probe->controlPending(1).size()
            + Up::Frame::maxPackedSize<Up::Reply> > Probe<SimPlatform>::controlOutBytes);
    auto       replies = Client::frames<Up::Reply, Up::Frame>(b.controlOut(1));
    auto const rest
      = b.send(1, Bytes(update.begin() + static_cast<std::ptrdiff_t>(at), update.end()));
    CHECK(replies.has_value());
    if(replies) { replies->insert(replies->end(), rest.begin(), rest.end()); }
    CHECK(replies && allOk(*replies, image.size() + 2) && b.platform.slot(1).sealed);
}

void updateCut() {
    test(
      "a connection that ends at any message: the image that runs is untouched, the next update "
      "from 0");
    auto const image  = SimSlot::makeImage(newBuild, 9000);
    auto const update = updateOf(image, Up::chunkMost);
    for(std::size_t cut :
        {std::size_t{0}, std::size_t{3}, beginBytes, beginBytes + 5000, update.size() - 1})
    {
        Bench b;
        CHECK(b.updateHello(1).has_value());
        b.send(1,
               std::vector<std::byte>(update.begin(),
                                      update.begin() + static_cast<std::ptrdiff_t>(cut)));
        b.probe->controlClosed(1);
        CHECK(!b.platform.slot(1).sealed && b.platform.slot(0).stamp() == SimProduct::firstBuild);
        CHECK(!b.probe->work() || !b.probe->left());
        CHECK(b.updateHello(2).has_value());
        CHECK(allOk(b.send(2, update), 5));
    }

    test("what is no message of the protocol: refused, the connection ends");
    Bench b;
    {
        // a frame of one byte: a message index the protocol has not (Begin, Data, Commit are 0 to 2)
        CHECK(b.updateHello(1).has_value());
        auto const r
          = b.send(1, Bytes{std::byte{1}, std::byte{0}, std::byte{0}, std::byte{0}, std::byte{3}});
        CHECK(r.size() == 1 && r[0].status == Up::Status::protocol
              && b.probe->controlShouldClose(1));
        b.probe->controlClosed(1);
    }
    {
        // a frame longer than any message: refused as soon as its length is in
        CHECK(b.updateHello(1).has_value());
        auto const r
          = b.send(1, Bytes{std::byte{0xFF}, std::byte{0xFF}, std::byte{0}, std::byte{0}});
        CHECK(r.size() == 1 && r[0].status == Up::Status::protocol
              && b.probe->controlShouldClose(1));
        b.probe->controlClosed(1);
    }
    {
        // longer than any update Message but shorter than the input holds (the wire's frames are longer): the
        // update's own limit refuses it at its header too, nothing of its body waited for
        static_assert(5000 > Up::Frame::bodyMost && 4 + 5000 < Probe<SimPlatform>::controlInBytes);
        CHECK(b.updateHello(1).has_value());
        auto const r
          = b.send(1,
                   Bytes{std::byte{0x88}, std::byte{0x13}, std::byte{0}, std::byte{0}});   // 5000
        CHECK(r.size() == 1 && r[0].status == Up::Status::protocol
              && b.probe->controlShouldClose(1));
        b.probe->controlClosed(1);
    }
    CHECK(b.updateHello(2).has_value() && !b.probe->controlShouldClose(2));

    test("an image that is not the probe's: refused, nothing changes");
    auto other         = SimSlot::makeImage(newBuild, 10);
    other[0]           = std::byte{'k'};
    auto const refused = b.send(2, updateOf(other));
    CHECK(refused.size() == 3 && refused.back().status == Up::Status::notForThisProbe);
    CHECK(!b.platform.restartDue() && b.platform.build() == SimProduct::firstBuild);
}

}   // namespace

int main() {
    settingsRoundTrip();
    settingsRefused();
    renamed();
    damagedStore();
    swdClockAtOnce();
    rebootSeenByTwo();
    updaterRefusals();
    updaterCuts();
    updateThroughBytes();
    logThroughUpdate();
    readLogHandedBeforeRestart();
    readerServedBeforeRestart();
    waitsServedBeforeRestart();
    trialWithoutClient();
    trialWithClient();
    trialWhoIsAClient();
    trialAsked();
    crashLoop();
    crashTestImage();
    restartWhileFlashing();
    renameBesideWork();
    updateWaitsForRoom();
    updateCut();
    return Kvasir::Test::report();
}
