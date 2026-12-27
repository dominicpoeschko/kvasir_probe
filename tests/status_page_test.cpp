// What the probe says of itself outside its wire protocol (src/kvasir_probe/core/StatusPage.hpp): the diagnostics
// page's status lines, bounded and cut where a buffer ends; the host name and the hardware address, and which
// name a probe goes by; the answer to a search, and no answer to what is no question; the names slook announces; the
// status handed from the Service's core to the network's, with what it did with the target's halting debug.
#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Net/Address.hpp>
#include <kvasir/Swd/Phy.hpp>
#include <kvasir_probe/core/Service.hpp>
#include <kvasir_probe/core/StatusPage.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <test_harness.hpp>
#include <uc_log/probe/Discovery.hpp>
#include <vector>

namespace {

using namespace KvasirProbe;
namespace si = mp_units::si;
using Kvasir::Test::test;

static_assert(hostNameOf(0x5100'00AFU).view() == "kvasir-probe-510000af");
// 3 cycles a bit at 50 MHz: 6.67 ns a cycle; at a clock nobody has set, no time
static_assert(sampleTime(1,
                         3,
                         50'000 * si::kilo<si::hertz>)
              == SamplePicoseconds{6'666});
static_assert(sampleTime(-1,
                         3,
                         50'000 * si::kilo<si::hertz>)
              == SamplePicoseconds{-6'666});
static_assert(sampleTime(127,
                         1,
                         1 * si::kilo<si::hertz>)
              == std::chrono::milliseconds{127});
static_assert(sampleTime(5,
                         3,
                         0 * si::kilo<si::hertz>)
              == SamplePicoseconds{});

static_assert(hostNameOf(0).view() == "kvasir-probe-00000000");

// The hardware address has the serial number's digits, as the host name does. Of the least and the largest serial number
// and four neighbours, each one octet away from the first: another address for each, of one station (bit 0 of the first
// octet clear, IEEE 802) and locally administered (bit 1 set).
static_assert(macAddressOf(0x5100'00AFU) == Kvasir::Net::MacAddress{"02:4b:51:00:00:af"});
constexpr std::array<std::uint32_t, 6> serials{0U,
                                               0x5100'00AFU,
                                               0x5100'00B0U,
                                               0x5101'00AFU,
                                               0x5200'00AFU,
                                               0xFFFF'FFFFU};
static_assert(std::ranges::all_of(serials,
                                  [](std::uint32_t serial) {
                                      auto const first = macAddressOf(serial).octets[0];
                                      return (first & std::byte{0x01}) == std::byte{0}
                                          && (first & std::byte{0x02}) != std::byte{0};
                                  }));
static_assert([] {
    for(std::size_t i = 0; i != serials.size(); ++i) {
        for(std::size_t j = i + 1; j != serials.size(); ++j) {
            if(macAddressOf(serials[i]) == macAddressOf(serials[j])) { return false; }
        }
    }
    return true;
}());

// One probe on a network: its serial number and the name its settings hold, as the firmware's Startup reads them.
template<int Probe>
struct Serial {
    static inline std::uint32_t number{};

    static std::uint32_t value() { return number; }
};

template<int Probe>
struct Stored {
    static inline std::optional<std::string_view> name{};

    static std::optional<std::string_view> hostname() { return name; }
};

template<int Probe>
using OnNetwork = NetworkIdentity<Serial<Probe>, Stored<Probe>>;

void identity() {
    test("identity: two probes of one image are two hosts, by address and by name");
    Serial<1>::number = 0x5100'00AFU;
    Serial<2>::number = 0x5100'00B0U;
    OnNetwork<1>::runtimeInit();
    OnNetwork<2>::runtimeInit();
    CHECK(OnNetwork<1>::mac() == Kvasir::Net::MacAddress{"02:4b:51:00:00:af"});
    CHECK(OnNetwork<2>::mac() == Kvasir::Net::MacAddress{"02:4b:51:00:00:b0"});
    CHECK(OnNetwork<1>::hostname() == "kvasir-probe-510000af");
    CHECK(OnNetwork<2>::hostname() == "kvasir-probe-510000b0");
    CHECK(OnNetwork<1>::serial() == 0x5100'00AFU);

    test(
      "identity: a stored name is the probe's name; its address and the name made of the number "
      "stay");
    Stored<1>::name = "bench-left";
    CHECK(OnNetwork<1>::hostname() == "bench-left");
    CHECK(OnNetwork<1>::madeName() == "kvasir-probe-510000af");
    CHECK(OnNetwork<1>::mac() == Kvasir::Net::MacAddress{"02:4b:51:00:00:af"});
    CHECK(OnNetwork<2>::hostname() == "kvasir-probe-510000b0");
}

// every field at its widest: the bound statusBytes holds
PageStatus widest() {
    PageStatus page{};
    page.debug = DebugState{.held       = true,
                            .found      = true,
                            .sets       = ~0U,
                            .clears     = ~0U,
                            .keptHalted = ~0U,
                            .releasedAt = ProbeTime{~std::uint64_t{}}};
    auto& s    = page.status;
    s.serial   = 0xFFFF'FFFFU;
    for(std::size_t i = 0; i != Limit::build; ++i) { s.build.push_back('b'); }
    s.uptime   = ProbeTime{~std::uint64_t{}};
    s.sessions = 0xFF;
    s.attached = true;
    s.dpidr    = 0xFFFF'FFFFU;
    s.speed    = ~std::uint32_t{} * si::kilo<si::hertz>;
    s.counters = Counters{.requests     = ~0U,
                          .waits        = ~0U,
                          .accessFaults = ~0U,
                          .parityErrors = ~0U,
                          .noAnswers    = ~0U,
                          .attaches     = ~0U,
                          .slowerSteps  = ~0U};
    s.freed = Freeing{.number = ~0U, .step = FreeStep::notFreed, .at = ProbeTime{~std::uint64_t{}}};
    page.speed      = SpeedCounts{.turns          = ~0U,
                                  .passes         = ~0U,
                                  .cappedPasses   = ~0U,
                                  .bytes          = ~std::uint64_t{},
                                  .passesByTime   = ~0U,
                                  .lists          = ~0U,
                                  .listsEnded     = ~0U,
                                  .clockRaises    = ~0U,
                                  .lateFetches    = ~0U,
                                  .resetsSeen     = ~0U,
                                  .heldBack       = ~0U,
                                  .streamHeld     = ~0U,
                                  .blocksLost     = ~0U,
                                  .eventsLost     = ~0U,
                                  .orphaned       = ~std::uint64_t{},
                                  .stalledClients = ~0U};
    auto const most = FlashState::Hertz::max();
    page.flash      = FlashState{
      .raised         = true,
      .measured       = true,
      .foundLeast     = most,
      .found          = most,
      .bound          = most,
      .divisor        = 0xFF,
      .windowsChecked = true,
      .sram1          = true,
      .lowered        = 0xFF,
      .barred         = true,
      .part           = std::array<std::uint8_t, 3>{0xFF, 0xFF, 0xFF},
      .copies         = ~0U,
      .copyFallBacks  = ~0U
    };
    page.sample = Kvasir::Swd::SampleWindow{.delay = -128, .width = 0xFF, .cyclesPerBit = 0xFF};
    return page;
}

void page() {
    test("page: every line, as a script reads it");
    PageStatus page{};
    auto&      status = page.status;
    status.serial     = 0x5100'0001;
    for(char const c : std::string_view{"v1.2-3"}) { status.build.push_back(c); }
    status.uptime                      = ProbeTime{1'234'567};
    status.sessions                    = 2;
    status.attached                    = true;
    status.dpidr                       = 0x4C01'3477;
    status.speed                       = 25'000 * si::kilo<si::hertz>;
    status.counters.attaches           = 3;
    status.counters.waits              = 17;
    page.speed                         = SpeedCounts{.turns          = 9000,
                                                     .passes         = 8000,
                                                     .cappedPasses   = 70,
                                                     .bytes          = 5'000'000'000,
                                                     .passesByTime   = 60,
                                                     .lists          = 7000,
                                                     .listsEnded     = 50,
                                                     .clockRaises    = 4,
                                                     .lateFetches    = 5,
                                                     .resetsSeen     = 6,
                                                     .heldBack       = 31,
                                                     .streamHeld     = 64'251,
                                                     .blocksLost     = 2,
                                                     .eventsLost     = 3,
                                                     .orphaned       = 6'000'000'000,
                                                     .stalledClients = 3};
    auto const                    name = hostNameOf(status.serial);
    std::array<char, statusBytes> buffer{};
    PageWriter                    out{buffer};
    statusLines(out,
                page,
                Identity{.name = name.view(), .controlPort = 15373, .streamPort = 15374});
    CHECK(!out.full());
    std::array<char, 16> hash{};
    auto const           hashEnd = std::to_chars(hash.begin(), hash.end(), schemaHash, 16).ptr;
    CHECK(
      out.view().starts_with(std::string{"probe.name kvasir-probe-51000001\n"
                                         "probe.serial 0x51000001\n"
                                         "probe.build v1.2-3\n"
                                         "probe.schema 0x"}
                               .append(hash.begin(), hashEnd)
                               .append("\n")));
    CHECK(
      out.view().ends_with("probe.control_port 15373\n"
                           "probe.stream_port 15374\n"
                           "probe.uptime_us 1234567\n"
                           "probe.sessions 2\n"
                           "target.attached 1\n"
                           "target.dpidr 0x4C013477\n"
                           "target.swclk_khz 25000\n"
                           "swd.requests 0\n"
                           "swd.waits 17\n"
                           "swd.access_faults 0\n"
                           "swd.parity_errors 0\n"
                           "swd.no_answers 0\n"
                           "swd.attaches 3\n"
                           "swd.slower_steps 0\n"
                           "swd.sample_margin none\n"
                           "swd.sample_delay_cycles 0\n"
                           "swd.sample_delay_ps 0\n"
                           "swd.sample_window_cycles 0\n"
                           "swd.sample_window_ps 0\n"
                           "swd.cycles_per_bit 0\n"
                           "loop.turns 9000\n"
                           "rtt.passes 8000\n"
                           "rtt.capped_passes 70\n"
                           "rtt.bytes 5000000000\n"
                           "rtt.passes_by_time 60\n"
                           "rtt.lists 7000\n"
                           "rtt.lists_ended 50\n"
                           "swd.clock_raises 4\n"
                           "swd.late_fetches 5\n"
                           "target.resets_seen 6\n"
                           "rtt.held_back 31\n"
                           "stream.held_bytes 64251\n"
                           "stream.blocks_lost 2\n"
                           "stream.events_lost 3\n"
                           "stream.orphaned_bytes 6000000000\n"
                           "stream.stalled_clients 3\n"
                           "stuck.freeings 0\n"
                           "stuck.last_step none\n"
                           "stuck.last_at_us 0\n"
                           "target.debug_held 0\n"
                           "target.debug_found none\n"
                           "target.debug_sets 0\n"
                           "target.debug_clears 0\n"
                           "target.debug_kept_halted 0\n"
                           "target.debug_given_at_us 0\n"
                           "flash.raised 0\n"
                           "flash.measured 0\n"
                           "flash.found_least_hz 0\n"
                           "flash.found_hz 0\n"
                           "flash.bound_hz 0\n"
                           "flash.divisor 0\n"
                           "flash.windows_checked 0\n"
                           "flash.sram1 0\n"
                           "flash.lowered 0\n"
                           "flash.barred 0\n"
                           "flash.part_id none\n"
                           "flash.copies 0\n"
                           "flash.copy_fallbacks 0\n"));

    test("page: where the debug wire is sampled, and whether the window that worked is narrow");
    auto const sampled = [&](Kvasir::Swd::SampleWindow window) {
        page.sample = window;
        std::string text(statusBytes, '-');
        PageWriter  lines{text};
        statusLines(lines, page, Identity{.name = name.view()});
        text.resize(lines.size());
        return text;
    };
    CHECK(sampled({.delay = 4, .width = 3, .cyclesPerBit = 3})
            .contains("swd.sample_margin ok\n"
                      "swd.sample_delay_cycles 4\n"
                      "swd.sample_delay_ps 53333\n"
                      "swd.sample_window_cycles 3\n"
                      "swd.sample_window_ps 40000\n"
                      "swd.cycles_per_bit 3\n"));
    // two cycles: the one in front of the point reads wrong
    CHECK(sampled({.delay = -1, .width = 2, .cyclesPerBit = 3})
            .contains("swd.sample_margin narrow\n"
                      "swd.sample_delay_cycles -1\n"
                      "swd.sample_delay_ps -13333\n"
                      "swd.sample_window_cycles 2\n"
                      "swd.sample_window_ps 26666\n"));
    CHECK(
      sampled({.delay = 2, .width = 1, .cyclesPerBit = 6}).contains("swd.sample_margin narrow\n"));
    page.sample.reset();

    test("log: the sample point is said once, and again with another window or another clock");
    {
        SampleNews                      news{};
        constexpr KiloHertz             full = 50'000 * si::kilo<si::hertz>;
        constexpr KiloHertz             half = 25'000 * si::kilo<si::hertz>;
        Kvasir::Swd::SampleWindow const found{.delay = 4, .width = 3, .cyclesPerBit = 3};
        CHECK(!news(std::nullopt, full));
        CHECK(news(found, full));
        CHECK(!news(found, full));
        CHECK(!news(std::nullopt, half));   // the clock stepped down, no search yet
        CHECK(news(found, half));           // the same cycles, twice the time
        CHECK(!news(found, half));
        CHECK(news(Kvasir::Swd::SampleWindow{.delay = 4, .width = 2, .cyclesPerBit = 3}, half));
        CHECK(news(found, half));
    }

    test("page: the flash writer's clocks and part as its last flashing left them");
    page.flash = FlashState{
      .raised         = true,
      .measured       = true,
      .foundLeast     = 10'900'000 * si::hertz,
      .found          = 10'950'000 * si::hertz,
      .bound          = 96'400'000 * si::hertz,
      .divisor        = 3,
      .windowsChecked = true,
      .sram1          = true,
      .lowered        = 1,
      .barred         = false,
      .part           = std::array<std::uint8_t, 3>{0xEF, 0x40, 0x16},
      .copies         = 204,
      .copyFallBacks  = 2
    };
    std::array<char, statusBytes> flashBuffer{};
    PageWriter                    flashOut{flashBuffer};
    statusLines(flashOut, page, Identity{.name = name.view()});
    CHECK(
      flashOut.view().ends_with("flash.raised 1\n"
                                "flash.measured 1\n"
                                "flash.found_least_hz 10900000\n"
                                "flash.found_hz 10950000\n"
                                "flash.bound_hz 96400000\n"
                                "flash.divisor 3\n"
                                "flash.windows_checked 1\n"
                                "flash.sram1 1\n"
                                "flash.lowered 1\n"
                                "flash.barred 0\n"
                                "flash.part_id 0x00EF4016\n"
                                "flash.copies 204\n"
                                "flash.copy_fallbacks 2\n"));
    page.flash = FlashState{};

    test("page: the probe's last freeing of a stuck target");
    status.freed = Freeing{.number = 3, .step = FreeStep::resetLine, .at = ProbeTime{987'654}};
    std::array<char, statusBytes> freedBuffer{};
    PageWriter                    freedOut{freedBuffer};
    statusLines(freedOut, page, Identity{.name = name.view()});
    CHECK(
      freedOut.view().contains("stuck.freeings 3\n"
                               "stuck.last_step reset_line\n"
                               "stuck.last_at_us 987654\n"));
    status.freed.reset();

    test("page: halting debug - held, found set and cleared, the last given back");
    page.debug = DebugState{.held       = false,
                            .found      = true,
                            .sets       = 4,
                            .clears     = 3,
                            .keptHalted = 1,
                            .releasedAt = ProbeTime{55'000}};
    std::array<char, statusBytes> debugBuffer{};
    PageWriter                    debugOut{debugBuffer};
    statusLines(debugOut, page, Identity{.name = name.view()});
    CHECK(
      debugOut.view().contains("target.debug_held 0\n"
                               "target.debug_found 1\n"
                               "target.debug_sets 4\n"
                               "target.debug_clears 3\n"
                               "target.debug_kept_halted 1\n"
                               "target.debug_given_at_us 55000\n"
                               "flash.raised 0\n"));
    page.debug.found = false;
    page.debug.held  = true;
    debugOut         = PageWriter{debugBuffer};
    statusLines(debugOut, page, Identity{.name = name.view()});
    CHECK(debugOut.view().contains("target.debug_held 1\ntarget.debug_found 0\n"));
    page.debug = DebugState{};

    test("page: the widest status fits statusBytes");
    std::array<char, statusBytes> wide{};
    PageWriter                    all{wide};
    auto const                    longest = std::string_view{"0123456789abcdef0123456789abcdef"};
    statusLines(all,
                widest(),
                Identity{.name = longest, .controlPort = 0xFFFF, .streamPort = 0xFFFF});
    CHECK(!all.full() && all.size() <= statusBytes);
    // what the bound has over the widest page: the 21 lines counted at the longest key with the longest value each.
    // And 27 for the sample window: its two times are "-128000000000" and "255000000000" at the slowest clock and "0"
    // at this one, the widest; "narrow" is longer than the "ok" of its widest window.
    // Pinned, so that a line added without its part of the bound (or a part without its line) shows here.
    CHECK_EQ(statusBytes - all.size(), std::size_t{337 + 27});

    test("page: a buffer too small - cut at its end, and said so");
    std::array<char, 40> small{};
    PageWriter           cut{small};
    statusLines(cut, page, Identity{.name = name.view()});
    CHECK(cut.full() && cut.size() == small.size());
    CHECK(cut.view() == std::string_view{"probe.name kvasir-probe-51000001\nprobe.s"});

    // The page sent in pieces (the firmware's diagnostics page writes it again for each piece the connection takes):
    // the pieces of any size, put together, are the page written whole, and every one counts the whole page.
    test("page: written in windows of any size - put together, the page written whole");
    std::array<char, statusBytes> wholeOut{};
    PageWriter                    whole{wholeOut};
    Identity const who{.name = name.view(), .controlPort = 15373, .streamPort = 15374};
    statusLines(whole, widest(), who);
    CHECK(!whole.full());
    for(std::size_t const piece :
        {std::size_t{1}, std::size_t{7}, std::size_t{512}, whole.size() - 1, whole.size()})
    {
        std::string       joined;
        std::vector<char> pieceOut(piece);
        unsigned          windows  = 0;
        bool              cutRight = true;
        for(std::size_t from = 0; from < whole.size(); from += piece) {
            PageWriter window{pieceOut, from};
            statusLines(window, widest(), who);
            joined += window.view();
            ++windows;
            // full where the page goes on behind the window, and only there
            cutRight = cutRight && window.full() == (from + piece < whole.size());
        }
        CHECK(joined == whole.view());
        CHECK_EQ(windows, (whole.size() + piece - 1) / piece);
        CHECK(cutRight);
    }
    auto counting = PageWriter::counter();
    statusLines(counting, widest(), who);
    CHECK(counting.written() == whole.size() && counting.size() == 0 && !counting.full());
    std::array<char, 1> none{};
    PageWriter          past{std::span{none}, whole.size() + 5};
    statusLines(past, widest(), who);
    CHECK(past.size() == 0 && past.view().empty() && !past.full());

    test(
      "page: a window filled to its last byte is not cut, one byte more is - and nothing written "
      "past it");
    std::array<char, 6> edge{'-', '-', '-', '-', '-', '#'};
    PageWriter          exact{std::span{edge}.first(5)};
    exact.text("ab").number(123);
    CHECK(!exact.full() && exact.view() == "ab123");
    exact.text("");
    CHECK(!exact.full());
    exact.text("x");
    CHECK(exact.full() && exact.view() == "ab123" && edge[5] == '#');
    PageWriter shifted{std::span{edge}.first(3), 2};
    shifted.text("ab").number(123);
    CHECK(!shifted.full() && shifted.view() == "123");
    shifted.number(4);
    CHECK(shifted.full() && shifted.view() == "123" && edge[5] == '#');
}

void search() {
    test("search: the status's serial, build and sessions, the identity's ports, this wire's hash");
    W::ProbeStatus status{};
    status.serial   = 0x5100'0001;
    status.sessions = 1;
    for(char const c : std::string_view{"build 7"}) { status.build.push_back(c); }
    auto const     name = hostNameOf(status.serial);
    Identity const identity{.name        = name.view(),
                            .controlPort = 15373,
                            .streamPort  = 15374,
                            .pagePort    = 80};
    CHECK(probeInfo(status, identity)
          == uc_log::probe::discovery::ProbeInfo{
            .schemaHash = schemaHash,
            .serial     = 0x5100'0001,
            .streamPort = 15374,
            .pagePort   = 80,
            .sessions   = 1,
            .build = uc_log::probe::Text<uc_log::probe::discovery::buildBytes>::of("build 7")});
}

// The name slook announces, cut where the room ends. Mutation: the prefix dropped, the cut writing past the room.
static_assert([] {
    std::array<char, 40> room{};
    return serviceName(room, "kvasir-probe-510000af") == "kvasir-probe.kvasir-probe-510000af";
}());
static_assert([] {
    std::array<char, 15> room{};
    return serviceName(room, "bench") == "kvasir-probe.be";
}());

void mailbox() {
    test("mailbox: nothing before it is asked and filled, the Service's status after, once");
    SimPlatform          platform{};
    Service<SimPlatform> service{platform};
    StatusMailbox        box{};
    unsigned             fills{};
    auto const           fill = [&](PageStatus& s) {
        ++fills;
        pageStatusOf(service, s);
    };
    box.serve(fill);
    CHECK(fills == 0U && !box.take());
    box.ask();
    CHECK(!box.take());   // asked, not filled
    box.serve(fill);
    box.serve(fill);   // filled once: the second look finds it filled
    CHECK_EQ(fills, 1U);
    auto const taken = box.take();
    CHECK(taken && taken->status.serial == SimPlatform::serial()
          && std::string_view{taken->status.build} == platform.build()
          && !taken->debug.found.has_value());
    CHECK(!box.take());

    test("page status: the Service's own speed - its turns counted, no pass without a session");
    PageStatus page{};
    pageStatusOf(service, page);
    CHECK(page.speed == SpeedCounts{});
    for(unsigned i = 0; i != 5; ++i) { static_cast<void>(service.work()); }
    pageStatusOf(service, page);
    CHECK(page.speed == SpeedCounts{.turns = 5});

    test("page status: the Phy's sample window, and none where it found none");
    CHECK(!page.sample);
    platform.target.window = Kvasir::Swd::SampleWindow{.delay = 5, .width = 3, .cyclesPerBit = 3};
    pageStatusOf(service, page);
    CHECK(page.sample == platform.target.window);
    platform.target.window.reset();
    pageStatusOf(service, page);
    CHECK(!page.sample);

    test(
      "page status: each count from its own source, the status and the halting debug beside them");

    // what pageStatusOf asks a Service for, each answer a number of its own
    struct Told {
        struct Passes {
            std::uint32_t passes{22};
            std::uint32_t capped{3};
            std::uint64_t bytes{4444};
            std::uint32_t byTime{5};
        };

        Passes     passes{};
        DebugState debug{.sets = 6};

        void statusInto(W::ProbeStatus& status) const { status.sessions = 2; }

        [[nodiscard]] DebugState const& debugState() const { return debug; }

        [[nodiscard]] std::uint32_t turns() const { return 11; }

        [[nodiscard]] Passes const& pumpCounts() const { return passes; }

        [[nodiscard]] std::uint32_t listsCarried() const { return 66; }

        [[nodiscard]] std::uint32_t listsEnded() const { return 7; }

        [[nodiscard]] std::uint32_t clockRaises() const { return 8; }

        [[nodiscard]] std::uint32_t lateFetches() const { return 15; }

        [[nodiscard]] std::uint32_t resetsSeen() const { return 16; }

        [[nodiscard]] std::uint32_t heldBack() const { return 9; }

        [[nodiscard]] std::uint32_t streamHeld() const { return 10; }

        [[nodiscard]] std::uint32_t rttBlocksLost() const { return 12; }

        [[nodiscard]] std::uint32_t eventsLost() const { return 13; }

        [[nodiscard]] std::uint64_t orphaned() const { return 14; }

        [[nodiscard]] std::uint32_t stalledClients() const { return 15; }

        struct Clock {
            Kvasir::Swd::Rp2350::ClockRung rung{Kvasir::Swd::Rp2350::ClockRung::rosc};
            bool                           measured{true};
            FlashState::Hertz              found{15 * si::hertz};
            FlashState::Hertz              foundLeast{16 * si::hertz};
            FlashState::Hertz              bound{17 * si::hertz};
            std::uint8_t                   divisor{18};
            bool                           windowsChecked{true};
            bool                           sram1{false};
            std::uint8_t                   lowered{19};
            bool                           barred{true};
        };

        struct Copies {
            std::uint32_t copies{20};
            std::uint32_t failed{21};
            std::uint32_t late{22};
        };

        Clock                                      clock{};
        std::optional<std::array<std::uint8_t, 3>> part{
          std::array<std::uint8_t, 3>{1, 2, 3}
        };
        Copies copies{};

        [[nodiscard]] Clock const& flashClock() const { return clock; }

        [[nodiscard]] std::optional<std::array<std::uint8_t,
                                               3>> const&
        flashPart() const {
            return part;
        }

        [[nodiscard]] Copies const& flashCopies() const { return copies; }

        [[nodiscard]] static std::optional<Kvasir::Swd::SampleWindow> sampleWindow() {
            return Kvasir::Swd::SampleWindow{.delay = 23, .width = 24, .cyclesPerBit = 25};
        }
    };

    Told const told{};
    PageStatus from{};
    pageStatusOf(told, from);
    CHECK(from.speed
          == SpeedCounts{.turns          = 11,
                         .passes         = 22,
                         .cappedPasses   = 3,
                         .bytes          = 4444,
                         .passesByTime   = 5,
                         .lists          = 66,
                         .listsEnded     = 7,
                         .clockRaises    = 8,
                         .lateFetches    = 15,
                         .resetsSeen     = 16,
                         .heldBack       = 9,
                         .streamHeld     = 10,
                         .blocksLost     = 12,
                         .eventsLost     = 13,
                         .orphaned       = 14,
                         .stalledClients = 15});
    CHECK(from.status.sessions == 2 && from.debug.sets == 6U);
    CHECK(from.sample == Kvasir::Swd::SampleWindow{.delay = 23, .width = 24, .cyclesPerBit = 25});
    CHECK(from.flash
          == FlashState{
            .raised         = true,
            .measured       = true,
            .foundLeast     = 16 * si::hertz,
            .found          = 15 * si::hertz,
            .bound          = 17 * si::hertz,
            .divisor        = 18,
            .windowsChecked = true,
            .sram1          = false,
            .lowered        = 19,
            .barred         = true,
            .part           = std::array<std::uint8_t, 3>{1, 2, 3},
            .copies         = 20,
            .copyFallBacks  = 21 + 22
    });

    test("page status: no flashing yet - the clocks not raised, no part read");
    PageStatus fresh{};
    pageStatusOf(service, fresh);
    CHECK(fresh.flash == FlashState{});
}

}   // namespace

int main() {
    identity();
    page();
    search();
    mailbox();
    return Kvasir::Test::report();
}
