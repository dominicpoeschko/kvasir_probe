// The whole way: the printer's transport and client (uc_log/probe/ProbeTransport.hpp, Client.hpp) over TCP to the
// simulated probe (host/kvasir_probe/sim/SimServer.hpp) - the firmware's core, Kvasir::Swd under it, a simulated
// RP2350 at the end. What the printer's reader asks of a probe, asked the way it asks; two clients at once; the stream
// channel; the firmware's log read by the probe's pump and taken by the printer's RTT source (uc_log/probe/ProbeRtt.hpp),
// by one printer and by two; a probe that stops; what the probe does by itself for the printer - a wait, a profile; a
// flashing of the simulated chip (probe_sim --flash) and the simulated firmware's log behind it.
//
// The connections are real ones on 127.0.0.1 and no check depends on how fast an answer comes: what a case waits for is a
// state of the probe or of its client, without a deadline, and the ctest TIMEOUT is the guard against a hang.
#include "support/Check.hpp"

#include <algorithm>
#include <array>
#include <boost/asio/connect.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/ip/udp.hpp>
#include <boost/asio/read.hpp>
#include <boost/asio/write.hpp>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <kvasir_probe/sim/SimFirmware.hpp>
#include <kvasir_probe/sim/SimServer.hpp>
#include <kvasir_probe/sim/SimSide.hpp>
#include <memory>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <sys/socket.h>
#include <thread>
#include <uc_log/host_rtt/Rings.hpp>
#include <uc_log/printer/Clock.hpp>
#include <uc_log/printer/CortexM.hpp>
#include <uc_log/printer/HexImage.hpp>
#include <uc_log/printer/Profile.hpp>
#include <uc_log/printer/RttSource.hpp>
#include <uc_log/printer/TargetOp.hpp>
#include <uc_log/probe/Client.hpp>
#include <uc_log/probe/ProbeFlash.hpp>
#include <uc_log/probe/ProbeTransport.hpp>
#include <unistd.h>
#include <variant>
#include <vector>

namespace {

using namespace uc_log::probe;
using namespace std::chrono_literals;
using KvasirProbe::SimServer;
using uc_log::printer::Clock;
using W         = HostWire;
namespace si    = mp_units::si;
namespace Block = uc_log::host_rtt::Block;
using Source    = uc_log::printer::RttSource<ProbeTransport>;

constexpr std::uint32_t ram = 0x2000'0000;
// a deadline for calls that take one, where only ctest's TIMEOUT is to end a wait
constexpr auto never = 24h;
using uc_log::printer::cortex_m::dhcsr;
using uc_log::printer::cortex_m::dhcsrResetSt;

template<typename Exception,
         typename F>
bool throws(F&& f) {
    try {
        std::forward<F>(f)();
    } catch(Exception const&) { return true; } catch(...) {
        return false;   // another exception than the one expected
    }
    return false;
}

// A simulated probe serving on two free ports of 127.0.0.1 for as long as this lives; with `flash`, core 0's access
// port on the simulated RP2350 with its boot ROM and flash (SimServer::useFlashChip, before it serves).
struct Sim {
    SimServer    server{0, 0};
    bool         flash{};
    std::jthread thread{[this] { server.run(); }};

    Sim() = default;

    explicit Sim(bool withFlash)
      : flash{flashChip(server,
                        withFlash)} {}

    static bool flashChip(SimServer& s,
                          bool       on) {
        if(on) { s.useFlashChip(); }
        return on;
    }

    Sim(Sim const&)            = delete;
    Sim& operator=(Sim const&) = delete;

    ~Sim() { server.stop(); }

    [[nodiscard]] ProbeTransport::Connection connection() const {
        return ProbeTransport::Connection{.host       = "127.0.0.1",
                                          .port       = server.controlPort(),
                                          .streamPort = server.streamPort()};
    }

    ProbeTransport transport(std::vector<std::string>& said,
                             std::string const&        device = "RP2350_M33_0") const {
        return ProbeTransport{device,
                              25'000,
                              connection(),
                              [&said](std::string_view m) { said.emplace_back(m); },
                              [](std::string_view) {}};
    }

    /// The same on the heap: a connection a case makes and ends when it wants.
    [[nodiscard]] std::unique_ptr<ProbeTransport> connect(std::vector<std::string>& said) const {
        return std::make_unique<ProbeTransport>(
          "RP2350_M33_0",
          25'000U,
          connection(),
          [&said](std::string_view m) { said.emplace_back(m); },
          [](std::string_view) {});
    }

    [[nodiscard]] std::unique_ptr<Channel> control() const {
        return std::make_unique<TcpChannel>("127.0.0.1", server.controlPort(), 3000ms);
    }

    [[nodiscard]] std::unique_ptr<Channel> stream() const {
        return std::make_unique<TcpChannel>("127.0.0.1", server.streamPort(), 3000ms);
    }
};

template<typename Transport>
std::uint32_t wordOf(Transport&    t,
                     std::uint32_t address) {
    std::array<std::byte, 4> raw{};
    t.readMemory(address, raw);
    std::uint32_t v{};
    for(std::size_t i = 0; i != 4; ++i) { v |= std::to_integer<std::uint32_t>(raw[i]) << (8U * i); }
    return v;
}

void theReadersCalls() {
    Sim                      sim;
    std::vector<std::string> said;
    auto                     t = sim.transport(said);
    CHECK(said.size() == 1
            && said[0]
                 == "Kvasir probe 51000001 (simulated probe): DPIDR 0x4c013477, CPUID 0x411fd210, "
                    "SWCLK 25000 kHz",
          "connected, attached: the probe and the target named");
    CHECK(sim.server.wakeUps() == 1, "the target's dormant debug port was woken");
    t.checkConnected();

    // memory
    for(std::uint32_t i = 0; i != 12'000; i += 4) { sim.server.setWord(ram + i, 0xD000'0000U + i); }
    std::vector<std::byte> block(10'001);
    t.readMemory(ram + 3, block);
    bool same = true;
    for(std::size_t i = 0; i != block.size(); ++i) {
        std::uint32_t const offset = 3U + static_cast<std::uint32_t>(i);
        std::uint32_t const word   = 0xD000'0000U + (offset & ~3U);
        same = same && block[i] == static_cast<std::byte>((word >> (8U * (offset & 3U))) & 0xFFU);
    }
    CHECK(same, "10001 bytes read from an odd address: every byte in its place");
    std::vector<std::byte> data(9000);
    for(std::size_t i = 0; i != data.size(); ++i) { data[i] = static_cast<std::byte>(i * 13U); }
    t.writeMemory(ram + 0x4001, data);
    std::vector<std::byte> back(data.size());
    t.readMemory(ram + 0x4001, back);
    CHECK(back == data, "9000 bytes written to an odd address and read back");
    t.writeWord(ram + 0x100, 0xFEED'C0DE);
    CHECK(sim.server.word(ram + 0x100) == 0xFEED'C0DE, "a word written");
    CHECK(throws<Refused>([&] { static_cast<void>(wordOf(t, 0x9000'0000)); }),
          "an address nothing answers at: refused");
    CHECK(wordOf(t, ram + 0x100) == 0xFEED'C0DE, "and the next read works");

    // the core
    CHECK(!t.isHalted(), "running");
    CHECK(
      throws<Refused>([&] { static_cast<void>(t.readRegister(ProbeTransport::CoreRegister::pc)); }),
      "its registers are refused while it runs");
    t.halt();
    CHECK(t.isHalted() && sim.server.coreHalted(), "halted");
    t.writeRegister(ProbeTransport::CoreRegister::pc, 0x1000'0400);
    CHECK(t.readRegister(ProbeTransport::CoreRegister::pc) == 0x1000'0400,
          "a register written and read");
    t.clearAllBreakpoints();
    t.go();
    CHECK(!t.isHalted() && !sim.server.coreHalted(), "go");

    // resets
    CHECK((wordOf(t, dhcsr) & dhcsrResetSt) == 0, "no reset seen so far");
    t.setPreResetCommands({
      JLink::MemoryWrite{.address = ram + 0x200, .value = 0x8000'0000}
    });
    t.resetTarget();
    CHECK(sim.server.coreResets() == 1 && !sim.server.coreHalted(),
          "resetTarget: one reset, the core runs");
    CHECK(sim.server.word(ram + 0x200) == 0x8000'0000, "its pre-reset write landed");
    CHECK((wordOf(t, dhcsr) & dhcsrResetSt) != 0, "DHCSR shows the reset");
    CHECK((wordOf(t, dhcsr) & dhcsrResetSt) == 0, "once");
    sim.server.resetCore();
    CHECK(!t.isHalted(), "(the core's state asked in between)");
    CHECK((wordOf(t, dhcsr) & dhcsrResetSt) != 0, "a reset from outside shows too");
    t.pulseResetPin();
    CHECK(sim.server.linePulses() == 1 && sim.server.wakeUps() == 2,
          "pulseResetPin: the line pulsed, the debug port woken again");
    CHECK(wordOf(t, ram + 0x100) == 0xFEED'C0DE, "and memory reads again");
}

void twoClients() {
    Sim                      sim;
    std::vector<std::string> said;
    auto                     first  = sim.transport(said);
    auto                     second = sim.transport(said, "RP2350_M33_1");
    CHECK(sim.server.wakeUps() == 1,
          "the second client takes the debug port as the first brought it up");
    first.writeWord(ram + 0x40, 0x1111'2222);
    CHECK(wordOf(second, ram + 0x40) == 0x1111'2222, "what one writes the other reads");
    second.halt();
    CHECK(second.isHalted() && !first.isHalted(), "each has its own core");
    first.resetTarget();
    // SYSRESETREQ "resets only the core on which SYSRESETREQ is asserted" (RP2350 datasheet, AIRCR): S_RESET_ST is
    // core 0's, a session on core 1 is not told of it
    CHECK((wordOf(first, dhcsr) & dhcsrResetSt) != 0,
          "one's reset: the one that made it sees it in DHCSR");
    CHECK((wordOf(second, dhcsr) & dhcsrResetSt) == 0, "the other core's session does not");
    CHECK(first.client().call(W::Status{}).sessions == 2, "the probe counts two sessions");
}

void theStream() {
    Sim    sim;
    Client watcher{sim.control(), "watcher"};
    watcher.call(
      W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 1000 * si::kilo<si::hertz>});
    watcher.openStream(
      sim.stream());   // returns when the probe has said the stream is the watcher's
    std::vector<std::string> said;
    {
        auto other = sim.transport(said);
        other.resetTarget();
    }
    std::vector<W::Block> blocks;
    while(auto block = watcher.nextBlock(Clock::now() + never)) {
        blocks.push_back(std::move(*block));
        if(auto const* const e = std::get_if<W::SessionEvent>(&blocks.back().body);
           e != nullptr && e->what == SessionChange::left)
        {
            break;
        }
    }
    bool joined{};
    bool reset{};
    bool seen{};
    bool left{};
    for(auto const& b : blocks) {
        if(auto const* const e = std::get_if<W::SessionEvent>(&b.body)) {
            joined = joined || (e->what == SessionChange::joined && e->client == "uc_log_printer");
            reset  = reset || e->what == SessionChange::resetBegin;
            left   = left || e->what == SessionChange::left;
        } else if(auto const* const te = std::get_if<W::TargetEvent>(&b.body)) {
            seen = seen || te->what == TargetChange::resetSeen;
        }
    }
    CHECK(joined, "the stream told: a printer joined");
    CHECK(reset && seen, "it reset the target, and the core was reset");
    CHECK(left, "and it left");
    CHECK(watcher.call(W::Status{}).sessions == 1, "the control channel works beside the stream");
}

// The firmware's log in the simulated target: a control block with one up ring, the image's RTT epoch beside it. Byte
// i of the log is i modulo 256.
struct Firmware {
    static constexpr std::uint32_t block      = ram + 0x1000;
    static constexpr std::uint32_t epoch      = ram + 0x0100;
    static constexpr std::uint32_t buffer     = ram + 0x2000;
    static constexpr std::uint32_t size       = 4096;
    static constexpr std::uint32_t descriptor = block + Block::descriptorAt(0);

    explicit Firmware(SimServer& s) : server{s} { start(); }

    // the block as a boot's .data copy leaves it
    void start() {
        std::array<std::byte, 16> id{};
        for(std::size_t i = 0; i != Block::id.size(); ++i) {
            id[i] = static_cast<std::byte>(Block::id[i]);
        }
        server.setBytes(block, id);
        server.setWord(block + Block::upCountAt, 1);
        server.setWord(block + Block::downCountAt, 0);
        server.setWord(descriptor + Block::nameField, 0);
        server.setWord(descriptor + Block::bufferField, buffer);
        server.setWord(descriptor + Block::sizeField, size);
        server.setWord(descriptor + Block::writeOffsetField, 0);
        server.setWord(descriptor + Block::readOffsetField, 0);
        server.setWord(descriptor + Block::flagsField, 0);
    }

    // a boot nobody announced: the epoch odd, the block re-initialised, the epoch even
    void boot() {
        auto const odd = server.word(epoch) | 1U;
        server.setWord(epoch, odd);
        start();
        server.setWord(epoch, odd + 1U);
    }

    /// `count` more bytes of the log: all or nothing; the bytes first, then the write offset.
    bool log(std::uint32_t count) {
        auto const wr = server.word(descriptor + Block::writeOffsetField);
        auto const rd = server.word(descriptor + Block::readOffsetField);
        if(Block::space(size, wr, rd) < count) { return false; }
        std::vector<std::byte> bytes(count);
        for(std::uint32_t i = 0; i != count; ++i) {
            bytes[i] = static_cast<std::byte>(static_cast<std::uint8_t>(logged + i));
        }
        auto const first = std::min(count, size - wr);
        server.setBytes(buffer + wr, std::span{bytes}.first(first));
        if(first != count) { server.setBytes(buffer, std::span{bytes}.subspan(first)); }
        server.setWord(descriptor + Block::writeOffsetField, (wr + count) % size);
        logged += count;
        return true;
    }

    /// Whether the probe has read all of it out of the ring.
    [[nodiscard]] bool read() const {
        return server.word(descriptor + Block::readOffsetField)
            == server.word(descriptor + Block::writeOffsetField);
    }

    SimServer&    server;
    std::uint32_t logged{};
};

// What a printer takes of the log: every byte must be the log's next one.
struct Taker {
    std::uint32_t               next{};
    bool                        inOrder{true};
    std::array<std::byte, 8192> out{};

    [[nodiscard]] std::array<std::span<std::byte>,
                             1>
    outs() {
        return {out};
    }

    void take(std::span<std::byte const> bytes) {
        for(auto const b : bytes) {
            inOrder = inOrder && b == static_cast<std::byte>(static_cast<std::uint8_t>(next));
            ++next;
        }
    }

    void pass(Source& source) { take(source.readPass(outs())[0]); }

    /// Passes until `reached()`. False: what came is not the log.
    template<typename Until>
    bool untilTrue(Source&      source,
                   Until const& reached) {
        while(!reached() && inOrder) {
            pass(source);
            if(!reached()) { std::this_thread::sleep_for(1ms); }
        }
        return inOrder;
    }

    /// Passes until `total` bytes of the log have come.
    bool until(Source&       source,
               std::uint32_t total) {
        return untilTrue(source, [&] { return next >= total; }) && next == total;
    }
};

// A printer as the reader is one: a new connection for every source, and its place in the probe's stream kept across
// them.
struct Printer {
    Sim const&                      sim;
    std::vector<std::string>        said{};
    std::vector<std::string>        errors{};
    PumpResume                      resume{};
    std::unique_ptr<ProbeTransport> transport{};
    std::unique_ptr<Source>         source{};
    Taker                           taker{};

    explicit Printer(Sim const& s) : sim{s} {}

    /// The connection ends, and its source with it.
    void close() {
        source.reset();
        transport.reset();
    }

    /// A new connection, and the source on it; false: the probe finds no block.
    bool open() {
        close();
        transport = sim.connect(said);
        source    = transport->openPump(
          Firmware::block,
          1,
          Firmware::epoch,
          std::nullopt,
          [this](std::uint32_t address, std::span<std::byte> bytes) {
              transport->readMemory(address, bytes);
              return true;
          },
          [this](std::string_view m) { said.emplace_back(m); },
          [this](std::string_view m) { errors.emplace_back(m); },
          resume);
        return source != nullptr;
    }

    /// One pass; on a dead connection a new one instead. False: the probe could not be reached again.
    bool passOrReconnect() {
        try {
            taker.pass(*source);
            return true;
        } catch(LinkError const&) { return open(); }
    }

    /// Passes, over as many connections as it takes, until every byte the firmware has logged is here.
    bool untilAll(Firmware const& firmware) {
        while(taker.next < firmware.logged && taker.inOrder) {
            if(!passOrReconnect()) { return false; }
            if(taker.next < firmware.logged) { std::this_thread::sleep_for(1ms); }
        }
        return taker.next == firmware.logged && taker.inOrder;
    }
};

// `count` blocks of 1000 bytes logged as fast as the ring takes them, while `pass` reads
template<typename Pass>
void flood(Firmware&   firmware,
           unsigned    count,
           Pass const& pass) {
    unsigned done{};
    while(done != count) {
        if(firmware.log(1000)) { ++done; }
        pass();
    }
}

void theLog() {
    Sim      sim;
    Firmware firmware{sim.server};
    Printer  printer{sim};
    auto&    taker = printer.taker;
    CHECK(printer.open(), "RTT opened on the probe");
    if(!printer.source) { return; }
    CHECK(printer.source->sessionEpoch() == std::optional<std::uint32_t>{0}
            && printer.source->upSize(0) == 4096,
          "the ring as the block describes it, the session fenced by the image's epoch");
    CHECK(firmware.log(300), "the firmware logs");
    CHECK(taker.until(*printer.source, 300), "and the bytes come over the stream, in order");

    flood(firmware, 300, [&] { taker.pass(*printer.source); });
    CHECK(taker.until(*printer.source, firmware.logged),
          "300 KB through a 4 KiB ring: every byte once, in order");
    {
        // the probe's own speed on its page: the pump's passes and the bytes they read, the turns of its loop
        std::array<char, 4096> text{};
        auto const             lines  = std::string_view{text.data(), sim.server.statusPage(text)};
        auto const             number = [&](std::string_view key) -> std::uint64_t {
            auto const at = lines.find(key);
            if(at == std::string_view::npos) { return 0; }
            return std::strtoull(lines.data() + at + key.size(), nullptr, 10);
        };
        CHECK(number("\nrtt.bytes ") >= firmware.logged, "the page counts the bytes the pump read");
        CHECK(number("\nrtt.passes ") != 0, "its passes");
        CHECK(number("\nrtt.capped_passes ") < number("\nrtt.passes "),
              "of them those a ring's cap ended: not the ones that caught up");
        // (a turn has as many passes as carried log, Service::pumpSteps(): no order between the two counts)
        CHECK(number("\nloop.turns ") != 0, "and its turns");
    }

    CHECK(firmware.log(700), "logged right before the session's end");
    taker.take(printer.source->drain(taker.outs())[0]);
    printer.source->stop();
    taker.take(printer.source->drain(taker.outs())[0]);
    CHECK(taker.next == firmware.logged && taker.inOrder,
          "a drain, a stop, a drain: everything logged until then");
    CHECK(firmware.log(50), "logged while no printer reads");
    CHECK(printer.open(), "the next session, on its own connection");
    if(!printer.source) { return; }
    CHECK(taker.until(*printer.source, firmware.logged),
          "reads it: it waited in the target's ring");

    firmware.boot();
    CHECK(firmware.log(20), "a boot nobody announced, and the new boot logs");
    auto const before = taker.next;
    CHECK(taker.untilTrue(*printer.source, [&] { return printer.source->reinitSeen(); }),
          "the probe's reader sees the boot");
    CHECK(taker.next == before, "and nothing was read across it");
    CHECK(printer.open() && printer.source->sessionEpoch() == std::optional<std::uint32_t>{2},
          "a session for the new boot, under its epoch");
    if(!printer.source) { return; }
    CHECK(taker.until(*printer.source, firmware.logged), "from its first byte");
    for(auto const& e : printer.errors) { std::printf("    said: %s\n", e.c_str()); }
    CHECK(printer.errors.empty(), "nothing was lost on the way");
}

void twoPrinters() {
    Sim      sim;
    Firmware firmware{sim.server};
    Printer  first{sim};
    CHECK(first.open(), "the first printer opens RTT");
    if(!first.source) { return; }
    CHECK(firmware.log(400), "the firmware logs");
    CHECK(first.taker.until(*first.source, 400), "and it reads the log");
    Printer second{sim};
    CHECK(second.open(), "a second printer joins the probe's pump");
    if(!second.source) { return; }
    second.taker.next = firmware.logged;   // from where the log stood when it joined
    flood(firmware, 100, [&] {
        first.taker.pass(*first.source);
        second.taker.pass(*second.source);
    });
    CHECK(first.taker.until(*first.source, firmware.logged),
          "100 KB logged while both read: the first has every byte, in order");
    CHECK(second.taker.until(*second.source, firmware.logged), "and so has the second");

    // the second ends its session and comes back on a new connection: what the probe read for the first meanwhile
    // stood in its place
    second.source->stop();
    second.taker.take(second.source->drain(second.taker.outs())[0]);
    second.close();
    flood(firmware, 20, [&] { first.taker.pass(*first.source); });
    CHECK(first.taker.until(*first.source, firmware.logged),
          "20 KB logged while the second is away: the first reads on");
    CHECK(second.open(), "the second is back");
    if(!second.source) { return; }
    CHECK(second.taker.until(*second.source, firmware.logged),
          "and has every byte of them too, in order");
    second.close();
    CHECK(firmware.log(100), "the second gone, the firmware logs on");
    CHECK(first.taker.until(*first.source, firmware.logged), "and the first reads on");
    for(auto const& e : second.errors) { std::printf("    said: %s\n", e.c_str()); }
    CHECK(first.errors.empty() && second.errors.empty(), "nothing was lost on the way");
}

void connectionsCut() {
    Sim      sim;
    Firmware firmware{sim.server};
    Printer  printer{sim};
    CHECK(printer.open(), "RTT opened on the probe");
    if(!printer.source) { return; }

    // a flood, and the network fails twelve times in it: every connection that dies takes what was on its way with it
    unsigned done{};
    unsigned cuts{};
    bool     back{true};
    while(done != 300 && back) {
        if(firmware.log(1000)) {
            ++done;
            if(done % 25 == 0) {
                sim.server.dropClients();
                ++cuts;
            }
        }
        back = printer.passOrReconnect();
    }
    CHECK(done == 300 && cuts == 12 && back, "300 KB logged across twelve cut connections");
    CHECK(printer.untilAll(firmware),
          "the printer comes back to its place every time: every byte once, in order");

    // the printer's own end of a connection closes without a word, with bytes not read yet
    CHECK(firmware.log(3000), "3000 bytes logged");
    while(!firmware.read()) {
        std::this_thread::yield();
    }   // the probe has them, they are on their way
    printer.close();
    CHECK(firmware.log(500), "and 500 more while the printer is away");
    CHECK(printer.open(), "a new connection");
    CHECK(printer.untilAll(firmware), "every byte of both, once, in order");
    for(auto const& e : printer.errors) { std::printf("    said: %s\n", e.c_str()); }
    CHECK(printer.errors.empty(), "and nothing is reported lost");
}

void theProbeStops() {
    std::unique_ptr<Sim>     sim = std::make_unique<Sim>();
    std::vector<std::string> said;
    auto                     t = sim->transport(said);
    t.checkConnected();
    auto const port = sim->server.controlPort();
    sim.reset();
    CHECK(throws<LinkError>([&] { t.checkConnected(); }), "the probe is gone: LinkError");
    CHECK(throws<LinkError>([&] { t.checkConnected(); }), "and again, at once");
    CHECK(throws<LinkError>([&] { TcpChannel const c{"127.0.0.1", port, 500ms}; }),
          "nothing listens there any more: no connection");
}

void wrongPortWrongCore() {
    Sim sim;
    // the stream port speaks the same preamble but takes no request: a hello there is no StreamOpen, and what is
    // not this channel's protocol ends the connection
    CHECK(throws<LinkError>([&] { Client const c{sim.stream(), "wrong port"}; }),
          "a hello on the stream port: the probe closes the connection, a LinkError");
    CHECK(
      throws<Refused>([&] {
          std::vector<std::string> said;
          auto                     t = sim.transport(said);
          static_cast<void>(t.client().call(
            W::Attach{.chip = Chip::rp2350, .core = 7, .speedCap = 1000 * si::kilo<si::hertz>}));
      }),
      "a core the chip does not have: refused by the probe");
}

// A profile of `t` polled until it is over, as the printer's control answer polls it.
uc_log::printer::Profile polledToItsEnd(ProbeTransport& t) {
    using uc_log::printer::Profile;
    auto profile = t.profilePoll();
    while(profile.state == Profile::State::running) {
        std::this_thread::yield();
        profile = t.profilePoll();
    }
    return profile;
}

// What the probe does by itself, asked the way the printer's reader asks it: a wait for a value, a profile. The
// probe's time is a counter here: a wait's time and a profile's duration are over when it has counted that far.
void waitsAndProfiles() {
    namespace op = uc_log::printer::target_op;
    using uc_log::printer::Profile;
    Sim                      sim;
    std::vector<std::string> said;
    auto                     t  = sim.transport(said);
    constexpr std::uint32_t  at = ram + 0x300;
    auto const wait = [&](op::WaitFor what, std::uint64_t value, std::chrono::milliseconds most) {
        return t.wait(op::Wait{.address = at,
                               .size    = 4,
                               .mask    = 0xFF,
                               .what    = what,
                               .value   = value,
                               .most    = most});
    };
    sim.server.setWord(at, 0x1207);
    auto const there = wait(op::WaitFor::equal, 7, 0ms);
    CHECK(there.met && there.first == 7 && there.last == 7,
          "a value that is there: the answer with the first look, under the mask");
    auto const never = wait(op::WaitFor::above, 7, 5ms);
    CHECK(!never.met && never.first == 7 && never.last == 7,
          "a value that does not come: the answer when the wait's time is over");
    {
        // written while the probe waits, or right before it does: either way the wait ends on it
        std::jthread const firmware{[&] { sim.server.setWord(at, 0x1209); }};
        auto const         came = wait(op::WaitFor::equal, 9, 600'000ms);
        CHECK(came.met && came.last == 9, "a value the firmware writes: the wait ends with it");
    }
    CHECK(wordOf(t, at) == 0x1209, "and the transport reads on after its waits");

    // (the simulated core gives a new address with every sample, and the probe's time is counted in its looks at
    // the clock - a longer profile is only more addresses to keep)
    t.profileStart(0, 2ms);
    auto const one = polledToItsEnd(t);
    CHECK(one.state == Profile::State::ended && one.byItself && one.lasted >= 2ms
            && one.cores.size() == 1,
          "a profile of the core the transport is attached to: over when its time is");
    if(one.cores.size() == 1) {
        auto const& core = one.cores[0];
        CHECK(core.core == 0 && core.samples != 0 && core.failed == 0
                && core.samples == core.none + core.uncounted + core.counted(),
              "every sample is in a count, without an address, or one the table had no room for");
        // the simulated core's sampled program counter is two further with every read
        CHECK(core.counted() == core.counts.size() && core.counted() != 0,
              "each address the core gave is counted once");
    }
    CHECK(t.profilePoll().state == Profile::State::none, "handed out once");

    t.profileStart(0b11, 600'000ms);
    CHECK(t.profilePoll().state == Profile::State::running,
          "both cores, for longer than this test runs");
    t.profileStop();
    auto const two = polledToItsEnd(t);
    CHECK(two.state == Profile::State::ended && two.lasted < 600'000ms && two.cores.size() == 2
            && two.cores[0].core == 0 && two.cores[1].core == 1,
          "stopped: what both cores had until then, the lowest first");
    CHECK(wordOf(t, at) == 0x1209, "the transport reads on after its profiles");

    // a client that goes with its profile running: the probe ends the profile, the next client's start is taken
    auto first = sim.connect(said);
    first->profileStart(1, 600'000ms);
    first.reset();
    auto second = sim.connect(said);
    bool taken{};
    while(!taken) {
        try {
            second->profileStart(1, 1ms);
            taken = true;
        } catch(Refused const& e) {
            // until the probe has noticed that its client is gone
            if(e.why != Failure::busy) { throw; }
            std::this_thread::yield();
        }
    }
    CHECK(taken && polledToItsEnd(*second).state == Profile::State::ended,
          "a profile whose client is gone does not keep the next one out");
}

// A flashing over TCP, as probe_sim --flash serves it: a two-sector image planned, its second sector arriving corrupt
// in its stage once (SimServer::failStage) and sent again, synced, verified, the first sector last, the end, the Reset
// that boots the image; the simulated firmware, whose control block the flashing wrote over, logs nothing until its
// boot makes it new.
void flashing() {
    Sim                      sim{true};
    KvasirProbe::SimFirmware firmware{sim.server};
    sim.server.failStage();
    CHECK(sim.server.firmwareRuns() && firmware.log(), "the image runs and logs");
    std::vector<std::string> said;
    auto                     t     = sim.transport(said);
    auto const               begun = t.client().call(W::FlashBegin{});
    CHECK(begun.base == 0x1000'0000 && begun.sector == 4096 && begun.slots >= 3,
          "begun: the flash's base, a sector, the stages");
    CHECK(!sim.server.firmwareRuns() && !firmware.log(), "the core halted at the writer's stub");
    CHECK(!firmware.bootBehindReset(), "the writer's reset of the chip: no boot of the image");
    std::array<std::vector<std::byte>, 2> const sectors{
      std::vector<std::byte>(4096, std::byte{0x5A}),
      std::vector<std::byte>(4096, std::byte{0xA5})};
    std::array<std::uint32_t, 2> const crcs{uc_log::printer::crc32(sectors[0]),
                                            uc_log::printer::crc32(sectors[1])};
    auto const                         planned = t.client().call(W::FlashPlan{
      .address = 0x1000'0000,
      .present = 0b11,
      .crcs    = {crcs[0], crcs[1]}
    });
    CHECK(planned.wanted == 0b11, "planned: both sectors wanted");
    W::FlashData second{.address = 0x1000'1000, .crc = crcs[1], .data = sectors[1]};
    CHECK(
      [&] {
          try {
              static_cast<void>(t.client().call(second));
          } catch(Refused const& e) { return e.why == Failure::corrupt; }
          return false;
      }(),
      "the stage that arrives corrupt: refused, Failure::corrupt");
    static_cast<void>(t.client().call(second));
    auto const sync = [&t] {
        for(unsigned i = 0; i != 1000; ++i) {
            if(t.client().call(W::FlashSync{}).pending == 0) { return true; }
        }
        return false;
    };
    CHECK(sync(), "synced: the unit erased and programmed");
    CHECK(sim.server.flashBytes(0x1000, 1) == std::vector<std::uint8_t>{0xA5},
          "the second sector programmed");
    CHECK(sim.server.flashBytes(0, 1) == std::vector<std::uint8_t>{0xFF},
          "the first one erased, not programmed");
    static_cast<void>(t.client().call(
      W::FlashVerify{.address = 0x1000'0000, .present = 0b10, .sha256 = sha256Of(sectors[1])}));
    static_cast<void>(
      t.client().call(W::FlashData{.address = 0x1000'0000, .crc = crcs[0], .data = sectors[0]}));
    CHECK(sync(), "synced: the first sector programmed");
    static_cast<void>(t.client().call(
      W::FlashVerify{.address = 0x1000'0000, .present = 0b01, .sha256 = sha256Of(sectors[0])}));
    auto const bytes = sim.server.flashBytes(0, 4096);
    CHECK(bytes.size() == 4096
            && std::ranges::all_of(bytes, [](std::uint8_t b) { return b == 0x5A; }),
          "the chip's flash holds it");
    CHECK(sim.server.flashBytes(0x20'0000 - 2, 4096).size() == 2, "the flash ends at 2 MiB");
    auto const ended = t.client().call(W::FlashEnd{.halt = true});
    CHECK(ended.sectors == 2 && ended.programmed == 2 && !ended.fault,
          "ended: two sectors programmed, verified");
    CHECK(!sim.server.firmwareRuns() && !firmware.bootBehindReset(),
          "still halted: a Reset comes next");
    static_cast<void>(t.client().call(
      W::Reset{.kind = ResetKind::system, .haltAtVector = false, .low = Millis{0}, .before = {}}));
    CHECK(sim.server.firmwareRuns(), "the Reset boots the image");
    // the look a printer takes behind its own reset: the reset bit is that reset's
    CHECK((wordOf(t, dhcsr) & dhcsrResetSt) != 0, "DHCSR shows the client's Reset");
    CHECK(!firmware.log(), "a control block the flashing wrote over: nothing logged");
    auto const resets = sim.server.coreResets();
    CHECK(firmware.bootBehindReset(), "the image runs behind a reset: the firmware boots");
    // mutation: a boot behind a client's reset that resets the core once more (it did: a printer whose session had
    // begun in that boot took the second S_RESET_ST for a reset from outside and waited for another boot for good)
    CHECK(sim.server.coreResets() == resets && (wordOf(t, dhcsr) & dhcsrResetSt) == 0,
          "the boot behind it is no reset: no second S_RESET_ST");
    CHECK(firmware.log(), "the boot makes it new: logged");
    CHECK(!firmware.bootBehindReset(), "once");
}

// ---- what the probe serves beside the wire protocol: the search, the page; a chip locked by a debug key

// A search that asks the simulated probe's discovery port on 127.0.0.1 - twice, as a search that asks the group and an
// address reaches one probe twice - instead of the probes' group.
struct LoopbackSearch : TcpConnector {
    static inline std::uint16_t port{};

    static std::unique_ptr<DatagramPort> datagrams() { return std::make_unique<UdpDatagrams>(); }

    static std::vector<AskAt> searchAt() {
        return {
          AskAt{.address = "127.0.0.1", .port = port},
          AskAt{.address = "127.0.0.1", .port = port}
        };
    }

    // nothing on USB: a probe plugged into the machine the test runs on is not the test's (it made the list two)
    static decltype(TcpConnector::usbProbes()) usbProbes() { return {}; }
};

using SearchingTransport = BasicProbeTransport<LoopbackSearch>;

void foundOnTheNetwork() {
    Sim                        sim;
    KvasirProbe::SimSide const side{sim.server, 0, std::nullopt};
    LoopbackSearch::port = side.discoveryPort();
    auto const listed    = SearchingTransport::listProbes();
    CHECK(listed.size() == 1, "one probe, though it answered twice");
    if(listed.size() == 1) {
        CHECK(listed[0].serialNumber == 0x5100'0001U
                && listed[0].nickName == "kvasir-probe-51000001" && !listed[0].onUsb
                && listed[0].product == "Kvasir probe at 127.0.0.1",
              "its serial number, name and address, of this protocol");
    }
    // without a host: the probe that the search finds, by its name, its serial number, or as the only one
    for(std::string const name : {"kvasir-probe-51000001", "1358954497", "51000001", ""}) {
        std::vector<std::string> said;
        SearchingTransport       t{"RP2350_M33_0",
                                   25'000,
                                   SearchingTransport::Connection{.probe = name},
                                   [&said](std::string_view m) { said.emplace_back(m); },
                                   [](std::string_view) {}};
        CHECK(wordOf(t, ram) == sim.server.word(ram), "connected by the search");
    }
    CHECK(throws<LinkError>([] {
              SearchingTransport t{"RP2350_M33_0",
                                   25'000,
                                   SearchingTransport::Connection{.probe = "other-probe"},
                                   [](std::string_view) {},
                                   [](std::string_view) {}};
          }),
          "a name nobody answers to");
    LoopbackSearch::port = 0;
}

std::string fetch(std::uint16_t    port,
                  std::string_view request) {
    boost::asio::io_context      io;
    boost::asio::ip::tcp::socket socket{io};
    socket.connect({boost::asio::ip::make_address("127.0.0.1"), port});
    boost::asio::write(socket, boost::asio::buffer(request.data(), request.size()));
    std::string               out;
    boost::system::error_code ec;
    boost::asio::read(socket, boost::asio::dynamic_buffer(out), ec);   // until the probe closes it
    return out;
}

void thePage() {
    Sim                        sim;
    KvasirProbe::SimSide const side{sim.server, std::nullopt, 0};
    {
        std::vector<std::string> said;
        auto const               t = sim.connect(said);   // a session attached: the page says so
        auto const page = fetch(side.pagePort(), "GET /status HTTP/1.1\r\nHost: probe\r\n\r\n");
        CHECK(page.starts_with("HTTP/1.1 200 OK\r\n"), "served");
        for(std::string_view const line : {"\nprobe.name kvasir-probe-51000001\n",
                                           "\nprobe.serial 0x51000001\n",
                                           "\nprobe.build simulated probe\n",
                                           "\nprobe.sessions 1\n",
                                           "\ntarget.attached 1\n",
                                           "\ntarget.dpidr 0x4C013477\n",
                                           "\nswd.attaches 1\n"})
        {
            CHECK(page.contains(line), "a line the page has");
        }
    }
    CHECK(fetch(side.pagePort(), "GET /nothing HTTP/1.1\r\n\r\n").starts_with("HTTP/1.1 404"),
          "another path");
    CHECK(fetch(side.pagePort(), "POST / HTTP/1.1\r\n\r\n").starts_with("HTTP/1.1 405"),
          "another method");
    CHECK(fetch(side.pagePort(), "GET / HTTP/1.1\r\n\r\n").contains("<!DOCTYPE html>"),
          "the page a browser shows");
    // a rename: refused, then stored - and the probe comes back with it
    CHECK(fetch(side.pagePort(), "PUT /name/a_b HTTP/1.1\r\n\r\n").starts_with("HTTP/1.1 400"),
          "a name no probe takes");
    auto const before = sim.server.restarts();
    CHECK(fetch(side.pagePort(), "PUT /name/bench-a HTTP/1.1\r\n\r\n").starts_with("HTTP/1.1 200"),
          "a rename stored");
    // each look at the page is a round trip to the simulator, which restarts between two of them
    bool renamed = false;
    for(unsigned i = 0; i != 100'000 && !renamed; ++i) {
        renamed
          = fetch(side.pagePort(), "GET /status HTTP/1.1\r\n\r\n").contains("probe.name bench-a\n");
    }
    CHECK(renamed, "it runs with its new name");
    CHECK(sim.server.restarts() == before + 1, "after one restart");
}

// Connections to the page that send nothing (a browser opens some to have them ready): the page and the search are
// served beside them, and one of them too once it asks. More than the probe keeps: the oldest are ended.
void idlePages() {
    Sim                                  sim;
    KvasirProbe::SimSide const           side{sim.server, 0, 0};
    boost::asio::io_context              io;
    boost::asio::ip::tcp::endpoint const page{boost::asio::ip::make_address("127.0.0.1"),
                                              side.pagePort()};
    std::string_view const               request = "GET / HTTP/1.1\r\n\r\n";
    boost::asio::ip::tcp::socket         idle{io};
    idle.connect(page);
    CHECK(fetch(side.pagePort(), request).starts_with("HTTP/1.1 200 OK\r\n"),
          "the page beside a connection that sends nothing");
    LoopbackSearch::port = side.discoveryPort();
    auto const found     = SearchingTransport::search();
    LoopbackSearch::port = 0;
    auto const info      = found.size() == 1 ? found[0].info : std::nullopt;
    CHECK(info && info->pagePort == side.pagePort(),
          "the search beside it, which names the page's port");
    boost::asio::write(idle, boost::asio::buffer(request));
    std::string               late;
    boost::system::error_code ec;
    boost::asio::read(idle, boost::asio::dynamic_buffer(late), ec);
    CHECK(late.starts_with("HTTP/1.1 200 OK\r\n"), "it asks after all: served");

    // (the first of them is ended for the last one, and the page's own connection ends the second)
    std::vector<boost::asio::ip::tcp::socket> many;
    for(std::size_t i = 0; i != KvasirProbe::SimSide::pagesMost + 1; ++i) {
        many.emplace_back(io).connect(page);
    }
    CHECK(fetch(side.pagePort(), request).starts_with("HTTP/1.1 200 OK\r\n"),
          "the page with every place taken by one that sends nothing");
    for(std::size_t const i : {0U, 1U}) {
        std::string rest;
        boost::asio::read(many[i], boost::asio::dynamic_buffer(rest), ec);
        CHECK(rest.empty() && ec == boost::asio::error::eof, "the oldest was ended");
    }
    boost::asio::write(many[2], boost::asio::buffer(request));
    std::string third;
    boost::asio::read(many[2], boost::asio::dynamic_buffer(third), ec);
    CHECK(third.starts_with("HTTP/1.1 200 OK\r\n"), "the next one is still there");
}

void aNamedProbe() {
    Sim sim;
    {
        // a host name written and the probe restarted: it runs with it (the simulated probe applies every setting at
        // its start), as a board does
        Client c{sim.control(), "namer"};
        auto   settings    = c.call(W::Settings{}).stored;
        settings.hostname  = "bench-a";
        auto const written = c.call(W::SettingsWrite{.settings = settings});
        CHECK(written.stored.hostname == "bench-a", "stored");
        c.call(W::Reboot{});
        // no request is taken any more: the connection ends with the restart, behind which the new core serves
        CHECK(throws<LinkError>([&] { c.call(W::Status{}); }), "the probe restarted");
    }
    std::array<char, 4096> page{};
    auto const             lines = std::string_view{page.data(), sim.server.statusPage(page)};
    CHECK(lines.starts_with("probe.name bench-a\n"), "the page names it by its setting");
    KvasirProbe::SimSide const side{sim.server, 0, std::nullopt};
    LoopbackSearch::port = side.discoveryPort();
    auto const found     = SearchingTransport::search();
    LoopbackSearch::port = 0;
    CHECK(found.size() == 1 && found[0].name == "bench-a", "a search finds it by its setting");
}

void aLockedChip() {
    constexpr std::array<std::uint16_t, 8>
        key{0x0F0E, 0x0D0C, 0x0B0A, 0x0908, 0x0706, 0x0504, 0x0302, 0x0100};
    Sim sim;
    sim.server.lock(key);
    auto const file    = std::filesystem::temp_directory_path()
                       / ("kvasir_probe_tcp_test_" + std::to_string(::getpid()) + ".key");
    auto const connect = [&](std::string keyFile) {
        auto connection         = sim.connection();
        connection.debugKeyFile = std::move(keyFile);
        return ProbeTransport{"RP2350_M33_0",
                              25'000,
                              connection,
                              [](std::string_view) {},
                              [](std::string_view) {}};
    };
    auto const failure = [&](std::string keyFile) -> std::optional<Failure> {
        try {
            connect(std::move(keyFile));
        } catch(Refused const& e) { return e.why; }
        return std::nullopt;
    };
    CHECK(failure("") == Failure::locked, "no key: the chip's debug is locked");
    std::ofstream{file} << "0x0100030205040706 0908 0B0A 0D0C 0F0F\n";   // the last digit differs
    CHECK(failure(file.string()) == Failure::locked, "not its key: locked");
    std::ofstream{file} << "0x0100030205040706 0908 0B0A 0D0C 0F0E\n";
    {
        auto t = connect(file.string());
        CHECK(wordOf(t, ram) == sim.server.word(ram), "its key: the core's memory");
    }
    std::filesystem::remove(file);
}

// CMSIS-DAP over TCP as OpenOCD master's cmsis_dap_tcp.c frames it (core/CmsisDap.hpp Cmsis::Tcp): an 8-byte header,
// u32 LE 0x00504144 "DAP\0", u16 LE payload length, u8 type (1 request, 2 response), u8 0, in front of every packet.
struct DapSim {
    SimServer    server{0, 0};
    bool         listening{listen(server)};
    std::jthread thread{[this] { server.run(); }};

    static bool listen(SimServer& s) {
        s.listenDap(0);
        return s.dapPort() != 0;
    }

    DapSim()                         = default;
    DapSim(DapSim const&)            = delete;
    DapSim& operator=(DapSim const&) = delete;

    ~DapSim() { server.stop(); }
};

using DapBytes = std::vector<std::uint8_t>;

DapBytes dapFrame(DapBytes const& payload,
                  std::uint8_t    type = 1) {
    DapBytes b{0x44,
               0x41,
               0x50,
               0x00,
               static_cast<std::uint8_t>(payload.size() & 0xFFU),
               static_cast<std::uint8_t>(payload.size() >> 8U),
               type,
               0x00};
    b.insert(b.end(), payload.begin(), payload.end());
    return b;
}

struct DapConnection {
    boost::asio::io_context      io;
    boost::asio::ip::tcp::socket socket{io};

    explicit DapConnection(std::uint16_t port) {
        socket.connect({boost::asio::ip::make_address("127.0.0.1"), port});
    }

    void send(DapBytes const& bytes) { boost::asio::write(socket, boost::asio::buffer(bytes)); }

    /// The next response's payload, its header checked as OpenOCD checks it; nullopt when the probe closed.
    std::optional<DapBytes> response() {
        std::array<std::uint8_t, 8> header{};
        boost::system::error_code   ec;
        boost::asio::read(socket, boost::asio::buffer(header), ec);
        if(ec) { return std::nullopt; }
        CHECK(header[0] == 0x44 && header[1] == 0x41 && header[2] == 0x50 && header[3] == 0x00
                && header[6] == 2 && header[7] == 0,
              "a response's header: the signature, type 2, 0");
        DapBytes payload(static_cast<std::size_t>(header[4] | (header[5] << 8U)));
        boost::asio::read(socket, boost::asio::buffer(payload), ec);
        if(ec) { return std::nullopt; }
        return payload;
    }

    /// True when the probe ends the connection (what it sends before that does not count).
    bool closedByProbe() {
        std::vector<std::uint8_t> rest;
        boost::system::error_code ec;
        boost::asio::read(socket, boost::asio::dynamic_buffer(rest), ec);
        return ec == boost::asio::error::eof || ec == boost::asio::error::connection_reset;
    }
};

void cmsisDapOverTcp() {
    DapSim sim;
    CHECK(sim.listening, "probe_sim listens for CMSIS-DAP");
    DapConnection dap{sim.server.dapPort()};
    dap.send(dapFrame({0x00, 0xFF}));
    CHECK((dap.response() == DapBytes{0x00, 0x02, 0x00, 0x04}), "Info packet size: 1024 over TCP");
    // four in one write, as OpenOCD's queue sends them, and a request split over writes
    DapBytes four = dapFrame({0x00, 0xFE});
    for(auto const& p :
        {
          DapBytes{0x02, 0x01},
          DapBytes{0x00, 0xF0},
          DapBytes{0x04, 0x00, 0x40, 0x00, 0x00, 0x00}
    })
    {
        auto const f = dapFrame(p);
        four.insert(four.end(), f.begin(), f.end());
    }
    dap.send(four);
    CHECK((dap.response() == DapBytes{0x00, 0x01, 0x04}), "Info packet count 4");
    CHECK((dap.response() == DapBytes{0x02, 0x01}), "Connect SWD");
    auto const caps = dap.response();
    CHECK(caps && caps->size() >= 3 && (caps->at(2) & 1U) != 0, "capabilities: SWD");
    CHECK((dap.response() == DapBytes{0x04, 0x00}), "TransferConfigure");
    auto const split = dapFrame({0x00, 0xFF});
    dap.send(DapBytes{split.begin(), split.begin() + 3});
    dap.send(DapBytes{split.begin() + 3, split.end()});
    CHECK((dap.response() == DapBytes{0x00, 0x02, 0x00, 0x04}), "a header in two pieces");
    // the printer's session beside it
    std::vector<std::string> said;
    ProbeTransport           printer{
      "RP2350_M33_0",
      25'000U,
      ProbeTransport::Connection{.host       = "127.0.0.1",
                                 .port       = sim.server.controlPort(),
                                 .streamPort = sim.server.streamPort()},
      [&said](std::string_view m) { said.emplace_back(m); },
      [](std::string_view) {}
    };
    printer.writeWord(ram + 0x80, 0x5A5A'0001);
    CHECK(wordOf(printer, ram + 0x80) == 0x5A5A'0001, "a printer's session beside the debugger");
    dap.send(dapFrame({0x00, 0xFE}));
    CHECK((dap.response() == DapBytes{0x00, 0x01, 0x04}), "the debugger still answered");
    // one debugger at a time: a second is ended, the first goes on
    {
        DapConnection second{sim.server.dapPort()};
        second.send(dapFrame({0x00, 0xFF}));
        CHECK(second.closedByProbe(), "a second debugger is ended");
    }
    dap.send(dapFrame({0x00, 0xFF}));
    CHECK((dap.response() == DapBytes{0x00, 0x02, 0x00, 0x04}), "the first is not");
    // what is no CMSIS-DAP over TCP ends the connection: a wrong type, a payload longer than 1024
    dap.send(dapFrame({0x00, 0xFF}, 2));
    CHECK(dap.closedByProbe(), "a response sent to the probe ends it");
    DapConnection longer{sim.server.dapPort()};
    longer.send(dapFrame(DapBytes(1025, 0x00)));
    CHECK(longer.closedByProbe(), "a payload over 1024 bytes ends it");
    DapConnection http{sim.server.dapPort()};
    http.send(DapBytes{'G', 'E', 'T', ' ', '/', ' ', 'H', 'T', 'T', 'P'});
    CHECK(http.closedByProbe(), "no header ends it");
    DapConnection again{sim.server.dapPort()};
    again.send(dapFrame({0x00, 0xFF}));
    CHECK((again.response() == DapBytes{0x00, 0x02, 0x00, 0x04}),
          "a debugger after them is served");
}

// Acknowledgements that come faster than the stream's input takes them (more in one piece than it holds): every one is
// read in order, none dropped - one dropped would put the rest out of step, and the stream would close.
void acksInOnePiece() {
    Sim                          sim;
    Client                       watcher{sim.control(), "watcher"};
    boost::asio::io_context      io;
    boost::asio::ip::tcp::socket stream{io};
    stream.connect({boost::asio::ip::make_address("127.0.0.1"), sim.server.streamPort()});
    std::array<std::byte, Preamble::size> theirs{};
    boost::asio::read(stream, boost::asio::buffer(theirs));
    CHECK(Preamble::check(theirs, schemaHash) == Preamble::Check::same, "the probe's preamble");
    std::vector<std::byte> out;
    std::uint64_t          sent{};
    auto const             write = [&] {
        boost::asio::write(stream, boost::asio::buffer(out));
        sent += out.size();
        out.clear();
    };
    auto const own = Preamble::bytes(schemaHash);
    out.insert(out.end(), own.begin(), own.end());
    CHECK(Frame::append(out, W::StreamOpen{.session = watcher.welcome().session}),
          "the StreamOpen");
    write();

    // the probe's frames on the stream, one at a time: nullopt once it closed it
    auto const next = [&]() -> std::optional<W::Block> {
        std::vector<std::byte>    frame(Frame::headerSize);
        boost::system::error_code ec;
        boost::asio::read(stream, boost::asio::buffer(frame), ec);
        if(ec) { return std::nullopt; }
        frame.resize(Frame::wanted(frame));
        boost::asio::read(stream,
                          boost::asio::buffer(std::span{frame}.subspan(Frame::headerSize)),
                          ec);
        W::Block block{};
        if(ec || !Frame::take(frame, block)) { return std::nullopt; }
        return block;
    };
    auto const opened = next();
    CHECK(opened && std::holds_alternative<W::StreamOpened>(opened->body),
          "the stream is the watcher's");

    for(int i = 0; i != 20; ++i) {
        CHECK(Frame::append(out, W::StreamAck{.position = 0}), "an ack");
    }
    // one write of 240 B: several times what the stream's input holds (Probe::streamInBytes, 58 B)
    write();
    CHECK(Frame::append(out, W::StreamAck{.position = 0}), "one more");
    write();
    // the acks taken before anything else happens - or the stream ended over them, which is the fault looked for
    auto const closed = [&] {
        std::byte  one{};
        auto const n = ::recv(stream.native_handle(), &one, 1, MSG_PEEK | MSG_DONTWAIT);
        return n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR);
    };
    while(sim.server.streamTaken() != sent && !closed()) { std::this_thread::yield(); }

    // still open: another client's arrival is told on it
    std::vector<std::string> said;
    {
        auto other = sim.transport(said);
        other.resetTarget();
    }
    bool told{};
    while(auto const block = next()) {
        if(auto const* const e = std::get_if<W::SessionEvent>(&block->body);
           e != nullptr && e->what == SessionChange::joined)
        {
            told = true;
            break;
        }
    }
    CHECK(told,
          "the stream is still open after 21 acks, 20 of them in one piece: another client's "
          "arrival told");
}

}   // namespace

int main(int    argc,
         char** argv) {
    return uc_log::test::run(argc,
                             argv,
                             {
                               {   "theReadersCalls",    theReadersCalls},
                               {        "twoClients",         twoClients},
                               {         "theStream",          theStream},
                               {            "theLog",             theLog},
                               {       "twoPrinters",        twoPrinters},
                               {    "connectionsCut",     connectionsCut},
                               {     "theProbeStops",      theProbeStops},
                               {"wrongPortWrongCore", wrongPortWrongCore},
                               {  "waitsAndProfiles",   waitsAndProfiles},
                               {          "flashing",           flashing},
                               { "foundOnTheNetwork",  foundOnTheNetwork},
                               {           "thePage",            thePage},
                               {         "idlePages",          idlePages},
                               {       "aNamedProbe",        aNamedProbe},
                               {       "aLockedChip",        aLockedChip},
                               {   "cmsisDapOverTcp",    cmsisDapOverTcp},
                               {    "acksInOnePiece",     acksInOnePiece},
    });
}
