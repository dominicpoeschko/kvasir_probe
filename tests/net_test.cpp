// The probe behind its own network stack, as the firmware's second core runs it (rp2350/main.cpp): the real Probe and
// its pump, the Bridges, TcpChannels as services of a Kvasir::Net node with the firmware's own sizing
// (rp2350/ApplicationConfig.hpp ProbeNetTraits, taken from there by CMakeLists.txt) - and clients on the other end of
// a simulated Ethernet, on the same stack sized as a PC's. The tests of the probe's bytes (probe_test, bridge_test) and
// those over a PC's sockets (tcp_test) have no window, no send ring that stays full, no lost link; here is what comes
// of those: a flood two printers read, one that does not read (it holds the log for all if it asked for every byte), a
// cable pulled, uploads beside small requests, a debugger's port beside the printers'.
//
// One thread, one clock that only moves when the test says so (kvasir_devices test/net: SimNet.hpp, the link chip's
// bus and rings of DeviceTime.hpp with a W5500's numbers). The probe's two cores are one loop: a pass of the network
// node when the chip's bus is free, and as many turns of the probe's core as its own simulated time has room for. The
// same run on every machine; no time here is the real clock's.
#include "LogClient.hpp"
#include "LogRing.hpp"
#include "MemoryFrames.hpp"
#include "ProbeNetTraits.hpp"
#include "SimChips.hpp"
#include "SimNet.hpp"

//
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Net/ServiceGroup.hpp>
#include <kvasir/Net/TcpClient.hpp>
#include <kvasir_probe/core/Bridge.hpp>
#include <kvasir_probe/core/CmsisDap.hpp>
#include <kvasir_probe/core/Probe.hpp>
#include <kvasir_probe/core/TcpChannels.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <memory>
#include <optional>
#include <print>
#include <span>
#include <string_view>
#include <test_harness.hpp>
#include <utility>
#include <vector>

namespace {

using namespace KvasirProbe;
using namespace std::chrono_literals;
using Kvasir::Net::operator""_gateway;
using Kvasir::Net::operator""_ip;
using Kvasir::Net::operator""_mac;
using Kvasir::Net::operator""_subnet_mask;
using Kvasir::Test::test;
using KvasirProbeTest::LogClient;
using KvasirProbeTest::LogRing;
using H     = uc_log::probe::HostWire;
using Bytes = std::vector<std::byte>;

/// The one clock.
struct Clock {
    using duration   = std::chrono::microseconds;
    using time_point = std::chrono::time_point<Clock, duration>;

    static inline time_point current{};

    static time_point now() { return current; }
};

// ---- the two ends ---------------------------------------------------------------------------------------------------
struct ProbeConfig {
    using Traits = Kvasir::Net::ResolvedTraits<ProbeNetTraits>;

    static constexpr Kvasir::Net::MacAddress     mac      = "02:00:00:00:00:0b"_mac;
    static constexpr std::string_view            hostname = "probe";
    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.20"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

/// A PC's stack beside a probe's: room for every client of these tests, and rings that never bound the probe's.
struct PcSizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections = 20,
                                                    .listeners   = 2,
                                                    .rxBytes     = 65536,
                                                    .txBytes     = 65536,
                                                    .oooBlocks   = 64};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 256, .largeSlots = 4};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 64};
    static constexpr Kvasir::Net::TcpFeatures   features{.lossProbe = true};
};

struct PcConfig {
    using Traits = Kvasir::Net::ResolvedTraits<PcSizing>;

    static constexpr Kvasir::Net::MacAddress     mac      = "02:00:00:00:00:0a"_mac;
    static constexpr std::string_view            hostname = "pc";
    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.10"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

using ChipIo       = NetSim::DeviceIo<Clock, NetSim::MemoryIo>;
using Ethernet     = NetSim::Wire<Clock, NetSim::MemoryIo>;
using ProbeStation = NetSim::Station<ProbeConfig, NetSim::MemoryIo, Clock, ChipIo>;
using PcStation    = NetSim::Station<PcConfig, NetSim::MemoryIo, Clock>;
using Tick         = Kvasir::Net::Tick<Clock>;
using Connection   = PcStation::Node::Client;

// the firmware's (rp2350/Platform.hpp Bridges)
using ControlBridge = Bridge<Limit::sessions, 2048, 2048>;
using StreamBridge  = Bridge<Limit::sessions, 256, 6144>;
constexpr std::uint16_t controlPort{15373};
constexpr std::uint16_t streamPort{15374};

/// A client's connection to one port of the probe: opened again when it ended, a while later.
class Link {
public:
    Link(PcStation::Node& node,
         std::uint16_t    port)
      : connection_{node.tcpClient({.connectTimeout = 1s})}
      , port_{port} {}

    void open() {
        static_cast<void>(
          connection_.connect(Kvasir::Net::IpAddr{ProbeConfig::ipConfig.ownIp}, port_));
    }

    void service(Tick const& tick) { connection_.service(tick); }

    /// In order, as a program that ends closes it; or cut, as one that is killed with bytes unread.
    void close() { connection_.close(); }

    void cut() {
        connection_.stream().abort();
        connection_.reset();
    }

    [[nodiscard]] bool up() const { return static_cast<bool>(connection_); }

    [[nodiscard]] bool idle() const { return connection_.state() == Connection::State::idle; }

    [[nodiscard]] bool over() const {
        return connection_.state() == Connection::State::closed
            || connection_.state() == Connection::State::failed;
    }

    void send(Bytes& from) {
        if(!up() || from.empty()) { return; }
        auto const n = connection_.stream().send(std::span<std::byte const>{from});
        from.erase(from.begin(), from.begin() + static_cast<std::ptrdiff_t>(n));
    }

    template<typename To>
    void receive(To const& to) {
        std::array<std::byte, 4096> buffer{};
        while(connection_.stream()) {
            auto const got = connection_.stream().receive(std::span<std::byte>{buffer});
            if(got.empty()) { return; }
            to(std::span<std::byte const>{got});
        }
    }

private:
    Connection    connection_;
    std::uint16_t port_;
};

/// A printer: the log client on two connections of the PC's, both opened again when one ended.
class Printer {
public:
    Printer(PcStation::Node&    node,
            LogClient::Settings settings)
      : client{std::move(settings)}
      , control_{node,
                 controlPort}
      , stream_{node,
                streamPort} {}

    void service(Tick const& tick) {
        control_.service(tick);
        stream_.service(tick);
        if(gone_ || hangs) { return; }
        if(control_.over() || stream_.over()) { lost(tick.now); }
        if(control_.idle()) {
            if(tick.now < againAt_) { return; }
            control_.open();
            greeted_ = false;
            return;
        }
        if(!control_.up()) { return; }
        if(!greeted_) {
            greeted_ = true;
            ++connections;
            client.connected();
        }
        if(client.wantsStream() && stream_.idle()) { stream_.open(); }
        control_.receive([&](std::span<std::byte const> bytes) { client.control(bytes); });
        if(readsStream) {
            stream_.receive([&](std::span<std::byte const> bytes) { client.stream(bytes); });
        }
        ask(tick.now);
        control_.send(client.controlOut);
        stream_.send(client.streamOut);
    }

    /// The program ends in order, and comes back at once.
    void restart(Clock::time_point now) {
        control_.cut();
        stream_.cut();
        client.disconnected();
        againAt_ = now;
        asked_.reset();
    }

    void leave() {
        control_.close();
        stream_.close();
        client.disconnected();
        gone_ = true;
    }

    LogClient client;
    bool      readsStream{true};
    /// The program is stopped: nothing of it runs, its host keeps the connections.
    bool          hangs{};
    std::uint32_t connections{};
    /// A request each time this has passed since the last answer; zero: none.
    std::chrono::microseconds askEvery{};
    /// Memory written with each (Access): 0: a CoreStatus, which is a few bytes.
    std::size_t               writes{};
    std::chrono::microseconds longestAnswer{};
    /// From the end of its connections until it opens them again.
    std::chrono::microseconds againAfter{100ms};

private:
    void lost(Clock::time_point now) {
        control_.cut();
        stream_.cut();
        client.disconnected();
        againAt_ = now + againAfter;
        asked_.reset();
    }

    void ask(Clock::time_point now) {
        if(asked_ && client.answers == client.asked) {
            longestAnswer = std::max(longestAnswer, now - *asked_);
            answeredAt_   = now;
            asked_.reset();
        }
        if(askEvery == 0us || asked_ || now < answeredAt_ + askEvery) { return; }
        if(!client.mayAsk()) { return; }
        if(writes == 0) {
            client.request(H::CoreStatus{});
        } else {
            H::Access access{};
            access.ops.push_back({.kind    = AccessKind::write,
                                  .address = SimPlatform::ramBase + 0x1'0000,
                                  .size    = static_cast<std::uint32_t>(writes),
                                  .value   = 0});
            access.data.assign(writes, std::byte{0x5A});
            client.request(access);
        }
        asked_ = now;
    }

    Link                             control_;
    Link                             stream_;
    bool                             greeted_{};
    bool                             gone_{};
    Clock::time_point                againAt_{};
    Clock::time_point                answeredAt_{};
    std::optional<Clock::time_point> asked_{};
};

// ---- the bench ------------------------------------------------------------------------------------------------------
class Bench {
public:
    explicit Bench(std::uint64_t seed = 1)
      : wire_{fromTheStart(seed)}
      , pc_{std::make_unique<PcStation>(wire_,
                                        seed * 2 + 1)}
      , probe_{std::make_unique<ProbeStation>(wire_,
                                              seed * 2 + 2)}
      , chipEnd_{wire_.stationEnd(probe_->port)} {
        ChipIo::attach(chipEnd_, bus_);
        cable(true);
    }

    Bench(Bench const&)            = delete;
    Bench& operator=(Bench const&) = delete;

    ~Bench() { ChipIo::detach(chipEnd_); }

    Printer& printer(LogClient::Settings settings) {
        return *printers_.emplace_back(std::make_unique<Printer>(pc_->node, std::move(settings)));
    }

    [[nodiscard]] Link debugger() { return Link{pc_->node, Cmsis::Tcp::port}; }

    /// `done()` within `most` of simulated time; what it took. A test's bound is a hang's, not a speed's, where it
    /// does not say so.
    template<typename Done>
    std::optional<std::chrono::microseconds> until(Done const&               done,
                                                   std::chrono::microseconds most = 20s) {
        auto const begun = Clock::now();
        while(!done()) {
            if(Clock::now() - begun >= most) { return std::nullopt; }
            pass();
        }
        return Clock::now() - begun;
    }

    void passFor(std::chrono::microseconds time) {
        static_cast<void>(until([] { return false; }, time));
    }

    /// The firmware logs from now on, as much as its ring takes, up to byte `total` of the log.
    void logUpTo(std::uint32_t total) { logTo_ = total; }

    [[nodiscard]] std::uint32_t logged() const { return ring_.logged; }

    /// The cable between the switch and the probe out - the probe's chip sees its link go, the PC sees nothing -, or
    /// in again.
    void plugged(bool in) {
        cable(in);
        if(in) {
            probe_->eth().attach(chipEnd_);
        } else {
            static_cast<void>(probe_->eth().detach());
        }
    }

    /// Every frame lost, and no link says so: a switch in between without power.
    void cable(bool carries) {
        auto const loss = carries ? NetSim::Chance::never() : NetSim::Chance::always();
        wire_.impair(pc_->port, {.loss = loss, .byteTime = 80ns, .queueFrames = 128});
        wire_.impair(probe_->port, {.loss = loss});
    }

    // what no run may show: a frame no host may send, a check of the client's
    void judge() {
        for(auto const& finding : {probe_->wireFinding(), pc_->wireFinding()}) {
            if(finding) { Kvasir::Test::fail(*finding); }
        }
        for(auto const& one : printers_) {
            if(!one->client.fault.empty()) { Kvasir::Test::fail(one->client.fault); }
        }
        CHECK_EQ(bus_.ringDrops(), 0U);
    }

    SimPlatform        platform{};
    Probe<SimPlatform> probe{platform};
    ControlBridge      controlBridge{};
    StreamBridge       streamBridge{};

private:
    using Port = decltype(std::declval<ProbeStation::Node&>().tcp(0));

    // the channels are served without a link too, as the firmware's (main.cpp)
    template<typename BridgeT>
    struct Channels : TcpChannels<Port, BridgeT, Clock> {
        using TcpChannels<Port, BridgeT, Clock>::TcpChannels;
        static constexpr auto pump = Kvasir::Net::Pump::always;
    };

    // in front of everything that takes the time as it is made
    static std::uint64_t fromTheStart(std::uint64_t seed) {
        Clock::current = Clock::time_point{5s};
        return seed;
    }

    void pass() {
        auto const tick = pcGroup_.poll();
        for(auto& one : printers_) { one->service(tick); }
        ChipIo::flush(chipEnd_);
        if(bus_.begin(Clock::now())) {
            ChipIo::sendFirst(chipEnd_, probe_->eth(), Kvasir::Linux::Direction::out);
            static_cast<void>(probeGroup_.poll());
            bus_.passed(Clock::now());
        }
        // the other core: its own time is behind the clock until a request or a look at the target spent it
        while(platform.timeNow() < Clock::now() - begun_) {
            static_cast<void>(controlBridge.serve(ControlOf{probe}));
            static_cast<void>(streamBridge.serve(StreamOf{probe}));
            static_cast<void>(probe.work());
            if(ring_.logged < logTo_) {
                static_cast<void>(ring_.log(std::min(200U, logTo_ - ring_.logged)));
            }
            platform.pass(5us);
        }
        wire_.pass(Clock::now());
        Clock::current += 25us;
    }

    Ethernet                              wire_;
    std::unique_ptr<PcStation>            pc_;
    std::unique_ptr<ProbeStation>         probe_;
    int                                   chipEnd_;
    NetSim::Device<Clock>                 bus_{NetSim::w5500.bus};
    Clock::time_point                     begun_{Clock::now()};
    LogRing                               ring_{platform.ram};
    std::uint32_t                         logTo_{};
    std::vector<std::unique_ptr<Printer>> printers_{};

public:
    Channels<ControlBridge> control{probe_->node.tcp(controlPort, Kvasir::Net::PortClass::bulk),
                                    controlBridge};
    Channels<StreamBridge>  stream{probe_->node.tcp(streamPort, Kvasir::Net::PortClass::bulk),
                                   streamBridge};
    Channels<ControlBridge> dap{probe_->node.tcp(Cmsis::Tcp::port, Kvasir::Net::PortClass::bulk),
                                controlBridge,
                                Cmsis::routeBytes<Cmsis::tcpRoute>};

private:
    Kvasir::Net::ServiceGroup<ProbeStation::Node,
                              Channels<ControlBridge>,
                              Channels<StreamBridge>,
                              Channels<ControlBridge>>
                                               probeGroup_{probe_->node, control, stream, dap};
    Kvasir::Net::ServiceGroup<PcStation::Node> pcGroup_{pc_->node};
};

std::chrono::milliseconds inMilliseconds(std::chrono::microseconds time) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(time);
}

// ---- the cases ------------------------------------------------------------------------------------------------------
void oneClient() {
    test(
      "one printer: greeted, attached, its stream and its RTT open; each of its requests answered");
    Bench bench;
    auto& printer    = bench.printer({.name = "one"});
    printer.askEvery = 1ms;
    bench.logUpTo(1'000);
    auto const reads = bench.until([&] { return printer.client.next() == 1'000; });
    CHECK(reads.has_value());
    CHECK(bench.until([&] { return printer.client.answers >= 100; }).has_value());
    CHECK_EQ(printer.connections, 1U);
    CHECK_EQ(bench.control.counts().opened, 1U);
    CHECK_EQ(bench.stream.counts().opened, 1U);
    printer.leave();
    CHECK(bench.until([&] { return bench.control.open() == 0 && bench.stream.open() == 0; })
            .has_value());
    CHECK_EQ(bench.control.counts().endedByPeer, 1U);
    CHECK(bench.until([&] { return bench.controlBridge.free(0) && bench.streamBridge.free(0); })
            .has_value());
    bench.judge();
    std::print("one printer: reads after {}, its longest answer {}\n",
               inMilliseconds(reads.value_or(0us)),
               printer.longestAnswer);
}

constexpr std::uint32_t flood{1'000'000};

void twoPrintersInAFlood() {
    test("a flood two printers read: every byte once and in order for both, requests beside it");
    Bench bench;
    auto& a    = bench.printer({.name = "a"});
    auto& b    = bench.printer({.name = "b"});
    a.askEvery = b.askEvery = 10ms;
    CHECK(bench.until([&] { return a.client.reads() && b.client.reads(); }).has_value());
    bench.logUpTo(flood);
    auto const took
      = bench.until([&] { return a.client.next() == flood && b.client.next() == flood; });
    CHECK(took.has_value());
    CHECK_EQ(a.client.taken, flood);
    CHECK_EQ(b.client.taken, flood);
    CHECK_EQ(a.client.missed + b.client.missed, 0U);
    CHECK_EQ(a.connections + b.connections, 2U);
    CHECK_EQ(bench.probe.blocksLost(), 0U);
    // a request does not wait for the log in front of it: no answer takes as long as a retransmission would
    CHECK(a.longestAnswer < 100ms && b.longestAnswer < 100ms);
    bench.judge();
    std::print("{} bytes to two printers in {}, the longest answers {} and {}\n",
               flood,
               inMilliseconds(took.value_or(0us)),
               a.longestAnswer,
               b.longestAnswer);
}

void cablePulled(std::chrono::microseconds laterA,
                 std::chrono::microseconds laterB) {
    test(
      "the cable out in a flood and in again: the probe lets go of both, both come back to their "
      "place, whichever is the first and however far behind it the other");
    Bench bench;
    auto& a    = bench.printer({.name = "a"});
    auto& b    = bench.printer({.name = "b"});
    a.askEvery = b.askEvery = 10ms;
    a.againAfter += laterA;
    b.againAfter += laterB;
    CHECK(bench.until([&] { return a.client.reads() && b.client.reads(); }).has_value());
    bench.logUpTo(flood);
    CHECK(bench.until([&] { return a.client.next() > flood / 4 && b.client.next() > flood / 4; })
            .has_value());
    bench.plugged(false);
    // the stack ends every connection as the link goes, and the Bridges hear of it with no link to serve them
    CHECK(bench.until([&] { return bench.control.open() == 0 && bench.stream.open() == 0; }, 10ms)
            .has_value());
    auto const lostAt = bench.logged();
    bench.passFor(3s);
    CHECK(lostAt < flood && bench.logged() < flood);   // the target is held back, not run past
    bench.plugged(true);
    auto const back = bench.until([&] {
        return a.client.reads() && b.client.reads() && a.connections == 2 && b.connections == 2;
    });
    CHECK(back.has_value());
    CHECK(bench.until([&] { return a.client.next() == flood && b.client.next() == flood; })
            .has_value());
    CHECK_EQ(a.client.taken, flood);
    CHECK_EQ(b.client.taken, flood);
    CHECK_EQ(a.client.resumed, 1U);
    CHECK_EQ(b.client.resumed, 1U);
    CHECK_EQ(a.connections + b.connections, 4U);
    bench.judge();
    std::print("the cable in again: both printers read after {} (a waited {} longer, b {})\n",
               inMilliseconds(back.value_or(0us)),
               inMilliseconds(laterA),
               inMilliseconds(laterB));
}

void wireSilent() {
    test("a switch without power for a second: the same connections go on, and nothing is missing");
    Bench bench;
    auto& a    = bench.printer({.name = "a"});
    a.askEvery = 10ms;
    bench.logUpTo(flood / 2);
    CHECK(bench.until([&] { return a.client.next() > flood / 4; }).has_value());
    bench.cable(false);
    bench.passFor(1s);
    bench.cable(true);
    CHECK(bench.until([&] { return a.client.next() == flood / 2; }).has_value());
    CHECK_EQ(a.connections, 1U);
    CHECK_EQ(a.client.taken, flood / 2);
    bench.judge();
}

void clientThatLetsBytesGo() {
    test(
      "a client that stops reading its stream, and did not ask for every byte (no uc_log_printer: "
      "those do): the other misses nothing and is not slowed, the one that stands still gets its "
      "answers, and the newest bytes when it reads again");
    std::optional<std::chrono::microseconds> alone{};
    {
        Bench bench;
        auto& a = bench.printer({.name = "alone"});
        CHECK(bench.until([&] { return a.client.reads(); }).has_value());
        bench.logUpTo(flood);
        alone = bench.until([&] { return a.client.next() == flood; });
        CHECK(alone.has_value());
        bench.judge();
    }
    Bench bench;
    auto& a        = bench.printer({.name = "reads"});
    auto& still    = bench.printer({.name = "stands still", .lossless = false});
    still.askEvery = 10ms;
    CHECK(bench.until([&] { return a.client.reads() && still.client.reads(); }).has_value());
    still.readsStream = false;
    bench.logUpTo(flood);
    auto const beside = bench.until([&] { return a.client.next() == flood; });
    CHECK(beside.has_value());
    CHECK_EQ(a.client.taken, flood);
    // no slower than with one more connection that takes its share once: far from a wait for the one that stands still
    CHECK(alone && beside && *beside < *alone + *alone / 2);
    auto const answered = still.client.answers;
    CHECK(answered > 0 && still.longestAnswer < 100ms);
    still.readsStream = true;
    CHECK(bench.until([&] { return still.client.next() == flood; }).has_value());
    // (what went by is counted in the blocks' bytes, their frames included)
    CHECK(still.client.taken < flood && still.client.taken + still.client.missed >= flood);
    CHECK_EQ(still.connections, 1U);
    bench.judge();
    std::print(
      "{} bytes to one printer in {}, beside a client that does not read and lets them go in {} "
      "({} bytes went by it)\n",
      flood,
      inMilliseconds(alone.value_or(0us)),
      inMilliseconds(beside.value_or(0us)),
      still.client.missed);
}

void printerThatStandsStill() {
    test(
      "a printer that stops reading its stream and asked for every byte, as uc_log_printer does: "
      "the target's log waits for it, and with it the other printer, for a moment; both have their "
      "answers meanwhile, and not a byte is lost once it reads again");
    Bench bench;
    auto& a     = bench.printer({.name = "reads"});
    auto& still = bench.printer({.name = "stands still"});
    a.askEvery = still.askEvery = 10ms;
    CHECK(bench.until([&] { return a.client.reads() && still.client.reads(); }).has_value());
    still.readsStream = false;
    bench.logUpTo(flood);
    // until everything between the target and the one that stands still is full
    std::uint32_t logged{};
    do {
        logged = bench.logged();
        bench.passFor(1s);
    } while(bench.logged() != logged);
    CHECK(logged < flood);
    auto const other = a.client.next();
    CHECK(other > 0 && other <= logged);
    auto const answers = std::pair{a.client.answers, still.client.answers};
    // longer than the probe keeps the place of a client that is away against one that is there (resumeGrace): this
    // one is there, and for less than stalledLimit it may take nothing (what it takes no more: printerThatHangs)
    bench.passFor(
      std::chrono::ceil<std::chrono::microseconds>(Service<SimPlatform>::resumeGrace + 1s));
    CHECK_EQ(bench.logged(), logged);
    CHECK_EQ(a.client.next(), other);
    CHECK(a.client.answers > answers.first && still.client.answers > answers.second);
    CHECK(a.longestAnswer < 100ms && still.longestAnswer < 100ms);
    still.readsStream = true;
    auto const took
      = bench.until([&] { return a.client.next() == flood && still.client.next() == flood; });
    CHECK(took.has_value());
    CHECK_EQ(a.client.taken, flood);
    CHECK_EQ(still.client.taken, flood);
    CHECK_EQ(a.client.missed + still.client.missed, 0U);
    CHECK_EQ(a.connections + still.connections, 2U);
    bench.judge();
    std::print(
      "a printer that stands still: the target stops after {} bytes, the other printer has {} of "
      "them; the rest comes in {} once it reads\n",
      logged,
      other,
      inMilliseconds(took.value_or(0us)));
}

void printerThatHangs() {
    test(
      "a printer whose program is stopped while its host keeps the connections: after "
      "Service::stalledLimit the probe goes on without it, the other printer has every byte; "
      "going on it comes back by itself, knows how much it missed and has every byte from there");
    Bench bench;
    auto& a    = bench.printer({.name = "reads"});
    auto& hung = bench.printer({.name = "hangs", .mayMiss = true});
    a.askEvery = 10ms;
    CHECK(bench.until([&] { return a.client.reads() && hung.client.reads(); }).has_value());
    hung.hangs = true;
    bench.logUpTo(flood);
    auto const without = bench.until([&] { return a.client.next() == flood; }, 60s);
    CHECK(without.has_value());
    CHECK(without && *without >= Service<SimPlatform>::stalledLimit);
    CHECK(without && *without < Service<SimPlatform>::stalledLimit + 10s);
    CHECK_EQ(a.client.taken, flood);
    CHECK_EQ(a.client.missed, 0U);
    CHECK_EQ(a.connections, 1U);
    CHECK(a.longestAnswer < 100ms);
    auto const had = hung.client.next();
    CHECK(had < flood);
    // its stream's slot is free again although it never answered the close
    CHECK(bench.until([&] { return bench.stream.open() == 1U; }, 10s).has_value());

    hung.hangs = false;
    CHECK(bench.until([&] { return hung.connections == 2U && hung.client.reads(); }).has_value());
    bench.logUpTo(flood + 10'000U);
    CHECK(bench
            .until([&] {
                return a.client.next() == flood + 10'000U && hung.client.next() == flood + 10'000U;
            })
            .has_value());
    CHECK_EQ(hung.client.placesLost, 1U);
    CHECK(hung.client.missed > 0U);
    CHECK_EQ(hung.client.taken + hung.client.missed, flood + 10'000U);
    CHECK_EQ(a.client.taken, flood + 10'000U);
    CHECK_EQ(a.connections, 1U);
    bench.judge();
    std::print(
      "a printer that hangs: the other one has the flood {} later; the hung one had {} bytes of it "
      "and missed {}\n",
      inMilliseconds(without.value_or(0us)),
      had,
      hung.client.missed);
}

void printerThatHangsAlone() {
    test("the only printer hangs, for minutes: the target's log waits for it, not a byte is lost");
    Bench bench;
    auto& only = bench.printer({.name = "hangs"});
    CHECK(bench.until([&] { return only.client.reads(); }).has_value());
    only.hangs = true;
    bench.logUpTo(flood);
    bench.passFor(
      std::chrono::ceil<std::chrono::microseconds>(6 * Service<SimPlatform>::stalledLimit));
    CHECK(bench.logged() < flood);
    only.hangs = false;
    CHECK(bench.until([&] { return only.client.next() == flood; }).has_value());
    CHECK_EQ(only.client.taken, flood);
    CHECK_EQ(only.client.missed, 0U);
    CHECK_EQ(only.connections, 1U);
    bench.judge();
}

void uploadsBesideSmallRequests() {
    test(
      "a client that writes 1 KiB with every request beside one with small ones and a log: both go "
      "on");
    Bench bench;
    auto& writer    = bench.printer({.name = "writes", .readsLog = false});
    auto& asker     = bench.printer({.name = "asks", .readsLog = false});
    auto& reader    = bench.printer({.name = "reads"});
    writer.writes   = Limit::accessBytes;
    writer.askEvery = asker.askEvery = 1us;
    bench.logUpTo(flood);
    CHECK(bench.until([&] { return reader.client.next() == flood; }).has_value());
    CHECK(writer.client.answers > 100 && asker.client.answers > 100);
    CHECK(writer.longestAnswer < 200ms && asker.longestAnswer < 100ms);
    CHECK_EQ(writer.connections + asker.connections + reader.connections, 3U);
    bench.judge();
    std::print(
      "beside a flood: {} writes of {} bytes, the longest {}; {} small requests, the longest {}\n",
      writer.client.answers,
      writer.writes,
      writer.longestAnswer,
      asker.client.answers,
      asker.longestAnswer);
}

void printerBackAtOnce() {
    test(
      "a printer killed and started again, ten times in a flood: its place is kept, no byte "
      "missing");
    Bench bench;
    auto& a = bench.printer({.name = "a"});
    auto& b = bench.printer({.name = "b"});
    bench.logUpTo(flood);
    for(std::uint32_t i = 1; i != 11; ++i) {
        CHECK(bench.until([&] { return a.client.reads() && a.client.next() > i * (flood / 12); })
                .has_value());
        a.restart(Clock::now());
    }
    CHECK(bench.until([&] { return a.client.next() == flood && b.client.next() == flood; })
            .has_value());
    CHECK_EQ(a.client.taken, flood);
    CHECK_EQ(a.client.resumed, 10U);
    CHECK_EQ(a.connections, 11U);
    CHECK_EQ(b.connections, 1U);
    bench.judge();
}

void debuggers() {
    test(
      "a debugger on the CMSIS-DAP port beside a printer; a second one's connection ends at once");
    Bench bench;
    auto& printer = bench.printer({.name = "beside"});
    bench.logUpTo(flood / 4);
    auto  first  = bench.debugger();
    auto  second = bench.debugger();
    Bytes answer{};
    Bytes request(Cmsis::Tcp::headerBytes);
    Cmsis::Tcp::write(std::span<std::byte, Cmsis::Tcp::headerBytes>{request},
                      2,
                      Cmsis::Tcp::request);
    request.push_back(std::byte{0x00});   // DAP_Info
    request.push_back(std::byte{0xFE});   // the packet count
    auto const serve = [&] {
        Tick const tick{Clock::now()};
        first.service(tick);
        second.service(tick);
        first.send(request);
        first.receive([&](std::span<std::byte const> bytes) {
            answer.insert(answer.end(), bytes.begin(), bytes.end());
        });
        second.receive([](std::span<std::byte const>) {});
    };
    first.open();
    CHECK(bench
            .until([&] {
                serve();
                return answer.size() >= Cmsis::Tcp::headerBytes + 3;
            })
            .has_value());
    auto const header = Cmsis::Tcp::header(answer);
    CHECK(header && header->type == Cmsis::Tcp::response && header->length == 3
          && answer.size() == Cmsis::Tcp::headerBytes + 3 && answer.back() == std::byte{4});
    second.open();
    CHECK(bench
            .until(
              [&] {
                  serve();
                  return second.over();
              },
              1s)
            .has_value());
    CHECK(first.up());
    CHECK(bench
            .until([&] {
                serve();
                return printer.client.next() == flood / 4;
            })
            .has_value());
    // the first one gone, a new one is served
    first.close();
    CHECK(bench
            .until([&] {
                serve();
                return bench.dap.open() == 0;
            })
            .has_value());
    bench.judge();
}

}   // namespace

int main() {
    oneClient();
    twoPrintersInAFlood();
    cablePulled(0ms, 0ms);
    cablePulled(0ms, 5ms);
    cablePulled(500ms, 0ms);
    cablePulled(0ms, 500ms);
    wireSilent();
    clientThatLetsBytesGo();
    printerThatStandsStill();
    printerThatHangs();
    printerThatHangsAlone();
    uploadsBesideSmallRequests();
    printerBackAtOnce();
    debuggers();
    return Kvasir::Test::report();
}
