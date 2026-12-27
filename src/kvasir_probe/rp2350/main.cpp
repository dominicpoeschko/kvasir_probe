// kvasir_probe on its board: an RP2350 with a W5500 (HWConfig.hpp has the pins, ApplicationConfig.hpp what runs on
// which core).
//
//   core 1: Kvasir::Net and the probe's two TCP ports and the CMSIS-DAP port, and its USB device. Every connection - a USB client's two
//           channels as well - is one slot of a Bridge; the loop moves bytes between the stack, the USB device and the
//           Bridges and never waits for the target. Beside them the answer to a search for probes and the diagnostics
//           page (SelfServices.hpp), from the status core 0 hands over (Bridges::status), and slook's announcement of
//           both ports under the probe's name.
//   core 0: the Probe. It takes the clients' bytes out of the Bridges, carries their requests out on the debug wire,
//           reads the target's RTT rings in between and puts what it has for the clients back.
#include "ApplicationConfig.hpp"
#include "Platform.hpp"
#include "SelfServices.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Net/Node.hpp>
#include <kvasir/Net/ServiceGroup.hpp>
#include <kvasir/Runtime/StackUsage.hpp>
#include <kvasir/Util/attributes.hpp>
#include <kvasir_probe/core/Bridge.hpp>
#ifdef KVASIR_PROBE_CRASH
    #include <kvasir/Runtime/FaultInject.hpp>
    #include <kvasir/Runtime/Panic.hpp>
    #include <kvasir_probe/core/CrashTest.hpp>
#endif
#include <kvasir_probe/core/Probe.hpp>
#include <kvasir_probe/core/StatusPage.hpp>
#include <kvasir_probe/core/TcpChannels.hpp>
#include <kvasir_probe/core/UsbChannels.hpp>
#include <slook/kvasir_net.hpp>
#include <string_view>
#include <uc_log/uc_log.hpp>

namespace {

using NetNode = Kvasir::Net::Node<Eth>;

// A port's channels as a service of the stack - served while the link is down as well: that is when the stack has
// ended every connection, and the Probe's side has to hear of it then. A client that is gone and not known to be holds
// its session, and with it the log of every other client, until the link is back.
template<typename BridgeT>
struct Channels : KvasirProbe::TcpChannels<NetNode::TcpPort, BridgeT, Clock> {
    using KvasirProbe::TcpChannels<NetNode::TcpPort, BridgeT, Clock>::TcpChannels;
    static constexpr auto pump = Kvasir::Net::Pump::always;
};

// A line when a client came or went, with what the port has counted since the start.
template<typename ChannelsT>
void logChange(std::string_view               what,
               ChannelsT const&               channels,
               KvasirProbe::TcpChannelCounts& said) {
    auto const& counts = channels.counts();
    if(counts == said) { return; }
    said = counts;
    UC_LOG_I(
      "net: {} connections: {} open ({} came, {} ended by the peer, {} by the probe, {} reset)",
      what,
      channels.open(),
      counts.opened,
      counts.endedByPeer,
      counts.endedByProbe,
      counts.resets);
}

using Diagnostics = SelfServices::Diagnostics<NetNode, Clock>;

// slook's datagram is its own frame ("slook", its shape hash, the message): a UDP datagram is checked, whole.
// One service announced; none asked for, though the server keeps room for one question (its table takes no fewer).
using SlookServer = slook::KvasirNetServer<Eth::Stack, Clock, 1, 1>;
using Slook       = SelfServices::Slook<NetNode, Clock, SlookServer>;

// slook's service, beside its UDP socket (ProbeNetTraits::udp)
static_assert(sizeof(Slook) <= 4 * 1024,
              "slook outgrew its 4 KiB: fewer services, or a larger budget here");

// A line when slook announced, or no longer does (a link lost, the address gone).
void logChange(Slook const& slookService,
               bool&        said) {
    if(slookService.announced() == said) { return; }
    said = slookService.announced();
    UC_LOG_I("slook: {} {} ({} received, {} sent, {} failed)",
             slookService.serviceName(),
             said ? std::string_view{"announced"} : std::string_view{"no longer announced"},
             slookService.received(),
             slookService.sent(),
             slookService.sendFailures());
}

// What the diagnostics page costs of RAM, beside the stack's own buffers (whose one more
// connection, listener and UDP socket ProbeNetTraits::ramBudget holds): the page's request, what its body is made of
// (the status and every counter's value as the request found them) and a piece of its text (Diagnostics: the body is
// written again for each piece the connection takes), the status core 1 keeps, the mailbox's.
inline constexpr std::size_t selfServicesRam
  = sizeof(Diagnostics) + sizeof(SelfServices::StatusCache<Clock>)
  + sizeof(KvasirProbe::StatusMailbox) + sizeof(KvasirProbe::RenameMailbox);
// 11.75 KiB until 2026-12-12 while the page kept the text of all of its body (11808 B, of it the body's 7821 B and the
// status text's 1860 B); 3.75 KiB since the page is written in pieces: a counter more costs its four bytes
// here, its line's text nothing, and the page a browser shows nothing (a constant in the flash).
static_assert(selfServicesRam <= std::size_t{3840},
              "the diagnostics page outgrew its 3.75 KiB: a smaller page, or a larger budget here");

// The USB client's channels, served while the link is down as well: USB has nothing to do with it.
struct UsbClient : KvasirProbe::UsbChannels<UsbDevice, Bridges::Control, Bridges::Stream, Clock> {
    using KvasirProbe::UsbChannels<UsbDevice, Bridges::Control, Bridges::Stream, Clock>::
      UsbChannels;
    static constexpr auto pump = Kvasir::Net::Pump::always;
};

void logChange(UsbClient const&               usb,
               KvasirProbe::UsbChannelCounts& said) {
    auto const& counts = usb.counts();
    if(counts == said) { return; }
    said = counts;
    UC_LOG_I(
      "usb: a client open={} ({} came, {} ended by the host, {} by the probe, {} refused, "
      "{} silent, {} unheard, {} with answers unread; control {} B in, {} B out); CMSIS-DAP "
      "open={} "
      "({} came, {} ended)",
      usb.open(),
      counts.opened,
      counts.endedByHost,
      counts.endedByProbe,
      counts.refused,
      counts.silent,
      counts.unheard,
      counts.unread,
      counts.controlIn,
      counts.controlOut,
      usb.dapOpen(),
      counts.dapOpened,
      counts.dapEnded);
}

#ifdef KVASIR_PROBE_CRASH
// The test image that crashes on purpose (core/CrashTest.hpp). Each loop asks for its own kinds, every turn.
KvasirProbe::CrashTest crashTest() {
    return {.kind         = KvasirProbe::CrashKind::KVASIR_PROBE_CRASH,
            .loop         = KVASIR_PROBE_CRASH_LOOP != 0,
            .onTrial      = Kvasir::Bootrom::bootInfo().trialBoot(),
            .failedBefore = Runtime::Guard::report().state.consecutive};
}

void crashIfDue(KvasirProbe::CrashTest const& test,
                Clock::time_point             started) {
    if(!test.due(Clock::now() - started)) { return; }
    UC_LOG_W("crash test: {}", KvasirProbe::describe(test.kind));
    Clock::delay(BoardProduct::sayTime);
    if(test.kind == KvasirProbe::CrashKind::panic) { KVASIR_PANIC("crash test"); }
    if(test.kind == KvasirProbe::CrashKind::fault) { Kvasir::Fault::Inject::busFaultLoad(); }
    while(true) { asm volatile("nop"); }
}
#endif

}   // namespace

// Core 1. Its Startup list (the W5500's bus, its DMA line, its fault handler) has run; core 0 is still inside its
// own, in the entry that started this core.
void core1Main() {
    UC_LOG_I("core 1 up: the network, stack {} B", Core1::stackSize());
    std::string_view const               hostName = NetCfg::hostname();
    [[KVASIR_NO_DESTROY]] static NetNode node{{.hostname = hostName}, harvestEntropy()};
    // After a restart of its own (an update, a rename, a Reboot) the W5500 and its link are kept, so the host does not
    // see the link go and its DHCP server answers the first DISCOVER; after anything else the chip is reset. The boot
    // guard's verdict is in: Runtime is in front of Core1 in the Startup list.
    if(Runtime::Guard::report().verdict == Kvasir::BootGuard::Verdict::planned) {
        node.eth().startWarm();
    }

    // Both ports are of the stack's class `bulk`, though the control port answers requests: that is the class whose
    // connections keep a block of the ring arena for themselves (a `service` connection takes what is free), and an
    // answer must not wait for a block behind a log that fills the arena (ProbeNetTraits, arenaReservingConnections).
    Channels<Bridges::Control> control{node.tcp(Bridges::controlPort, Kvasir::Net::PortClass::bulk),
                                       Bridges::control};
    Channels<Bridges::Stream>  stream{node.tcp(Bridges::streamPort, Kvasir::Net::PortClass::bulk),
                                      Bridges::stream};
    // CMSIS-DAP for a debugger on the network (OpenOCD's `cmsis-dap backend tcp`): through a control slot, routed to
    // the Probe's TCP processor (core/CmsisDap.hpp, core/Probe.hpp), which serves one debugger at a time and ends a
    // second at once. Of class `bulk` for the control port's reason: its responses do not wait behind a log.
    Channels<Bridges::Control> dap{node.tcp(Bridges::dapPort, Kvasir::Net::PortClass::bulk),
                                   Bridges::control,
                                   KvasirProbe::Cmsis::routeBytes<KvasirProbe::Cmsis::tcpRoute>};

    // static: the page's buffers are kilobytes, more than core 1's stack is for (SelfServicesRam below)
    [[KVASIR_NO_DESTROY]] static KvasirProbe::Identity const identity{
      .name        = hostName,
      .controlPort = Bridges::controlPort,
      .streamPort  = Bridges::streamPort,
      .pagePort    = Diagnostics::port};
    [[KVASIR_NO_DESTROY]] static SelfServices::StatusCache<Clock> statusCache{
      Bridges::status,
      ProbeIdentity::serial(),
      BoardPlatform::build()};
    [[KVASIR_NO_DESTROY]] static Diagnostics diagnostics{node,
                                                         statusCache,
                                                         identity,
                                                         Bridges::rename};
    [[KVASIR_NO_DESTROY]] static Slook       slookService{node, statusCache, identity};

    UsbClient usb{Bridges::control, Bridges::stream};

    Kvasir::Net::ServiceGroup group{node, control, stream, dap, diagnostics, slookService, usb};
    UC_LOG_I("net: {}.local, the page on TCP {}, CMSIS-DAP on TCP {}, found through slook as {}",
             hostName,
             Diagnostics::port,
             Bridges::dapPort,
             slookService.serviceName());

    KvasirProbe::TcpChannelCounts controlSaid{};
    KvasirProbe::TcpChannelCounts streamSaid{};
    KvasirProbe::TcpChannelCounts dapSaid{};
    KvasirProbe::UsbChannelCounts usbSaid{};
    bool                          slookSaid{};
    std::uint32_t                 turns{};
#ifdef KVASIR_PROBE_CRASH
    auto const crash   = crashTest();
    auto const started = Clock::now();
#endif
    while(true) {
#ifdef KVASIR_PROBE_CRASH
        if(crash.kind == KvasirProbe::CrashKind::netHang) { crashIfDue(crash, started); }
#endif
        Bridges::netTurns.store(++turns, std::memory_order_relaxed);
        auto const tick = group.poll();
        statusCache.refresh(tick.now);
        Kvasir::Health::checkIn<NetLoopHealth>();
        // a silent network restarts the probe, but not under a client that USB serves (core/UsbChannels.hpp)
        if(tick.live || usb.serving(tick.now)) { Kvasir::Health::checkIn<NetLinkHealth>(); }
        Spi::
          turn();   // the queued master's timeouts: a lost completion becomes a request the driver repeats
        logChange("control", control, controlSaid);
        logChange("stream", stream, streamSaid);
        logChange("cmsis-dap", dap, dapSaid);
        logChange(usb, usbSaid);
        logChange(slookService, slookSaid);
    }
}

// Core 0.
int main() {
    // A watchdog reset leaves the RP2350's watchdog running: stopped until the supervisor's first turn arms it.
    Health::holdOff();
    // the boot line (version, reset cause, what the run before ended in) came from Boot::Report before main
    Health::logReport();   // a check the run before starved, by name

    [[KVASIR_NO_DESTROY]] static BoardPlatform                     platform{};
    [[KVASIR_NO_DESTROY]] static KvasirProbe::Probe<BoardPlatform> probe{platform};

    UC_LOG_I("probe {:#010x}: SWCLK up to {}, ports {} and {}, core 1 running={}",
             platform.serial(),
             BoardPlatform::Phy::fastestClock,
             Bridges::controlPort,
             Bridges::streamPort,
             Core1::running());

    constexpr auto alivePeriod = std::chrono::seconds{10};
    auto           lastAlive   = Clock::now();
    std::uint32_t  lastTurns   = Bridges::netTurns.load(std::memory_order_relaxed);
    std::uint32_t  lastFaults{};
    std::uint32_t  lastCopyEvents{};

    KvasirProbe::SampleNews sampleNews{};

#ifdef KVASIR_PROBE_CRASH
    auto const crash   = crashTest();
    auto const started = Clock::now();
    UC_LOG_W("CRASH TEST IMAGE: {} in {} ({} failed runs before, 0 s: not in this run)",
             KvasirProbe::describe(crash.kind),
             crash.crashesAfter(),
             crash.failedBefore);
#endif

    while(true) {
#ifdef KVASIR_PROBE_CRASH
        if(crash.kind != KvasirProbe::CrashKind::netHang) { crashIfDue(crash, started); }
#endif
        // the clients' bytes in, their requests carried out, what there is for them out; then a step of what the
        // probe does unasked (the RTT pump)
        static_cast<void>(Bridges::control.serve(KvasirProbe::ControlOf{probe}));
        static_cast<void>(Bridges::stream.serve(KvasirProbe::StreamOf{probe}));
        static_cast<void>(probe.work());
        Bridges::status.serve(
          [](KvasirProbe::PageStatus& s) { KvasirProbe::pageStatusOf(probe.service(), s); });
        Bridges::rename.serve(probe);

        Runtime::StackProtector::turn();
        Runtime::Guard::turn();   // the boot guard: a run this long is healthy
        Startup::runChipEntries<Kvasir::Hook::MainLoop>();   // RP: the degraded boot's switch-up
        Health::service();   // the watchdog, fed while core 1's checks beat

        auto const now = Clock::now();
        if(now - lastAlive >= alivePeriod) {
            lastAlive         = now;
            auto const turns  = Bridges::netTurns.load(std::memory_order_acquire);
            auto const faults = BoardPlatform::Phy::timeouts() + BoardPlatform::Phy::samplesLost()
                              + BoardPlatform::Phy::channelsStuck();
            // the wire's own faults are worth a line of their own: every one was a burst the Probe repeated
            if(faults != lastFaults) {
                UC_LOG_W(
                  "swd: {} bursts timed out ({} with a DMA channel that would not stop), {} lost "
                  "samples "
                  "since the start",
                  BoardPlatform::Phy::timeouts(),
                  BoardPlatform::Phy::channelsStuck(),
                  BoardPlatform::Phy::samplesLost());
                lastFaults = faults;
            }
            // where the debug wire is sampled, when that or the clock changed: a probe without a network has no page
            // that says it. The release image holds no log lines: there it takes release_log or sanitize to see this
            auto const swclk = BoardPlatform::speed();
            if(auto const sample = probe.service().sampleWindow();
               sampleNews(sample, swclk) && sample)
            {
                UC_LOG_I(
                  "swd: sampled {} cycles behind the target's edge, {} of them in a row read right "
                  "({} a bit at SWCLK {}); narrow={}",
                  int{sample->delay},
                  unsigned{sample->width},
                  unsigned{sample->cyclesPerBit},
                  swclk,
                  sample->narrow());
            }
            // a flashing's sector copies (Rp2350Flash.hpp): one that fell back read the slow XIP window instead
            auto const& copies     = probe.service().flashCopies();
            auto const  copyEvents = copies.copies + copies.failed + copies.late;
            if(copyEvents != lastCopyEvents) {
                UC_LOG_I(
                  "flash: {} sector copies by the DMA (longest {}, {} ended inside a poll); fell "
                  "back: {} failed, {} late; the last fall-back's channel {::#010x}",
                  copies.copies,
                  copies.longest,
                  copies.torn,
                  copies.failed,
                  copies.late,
                  copies.lastFallBack);
                lastCopyEvents = copyEvents;
            }
            UC_LOG_D(
              "alive: core 1 {} turns in {}, its stack {} of {} B, core 0's {} of {} B; SWCLK {}",
              turns - lastTurns,
              alivePeriod,
              Core1::stackHighWater(),
              Core1::stackSize(),
              Kvasir::StackUsage::size() - Kvasir::StackUsage::free(),
              Kvasir::StackUsage::size(),
              BoardPlatform::Phy::clock());
            lastTurns = turns;
        }
    }
}

template struct Kvasir::Startup::Start<Startup>;
