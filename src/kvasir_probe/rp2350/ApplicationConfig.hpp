#pragma once
// What the probe's firmware is made of, and which core has what.
//
//   core 0: the Probe (src/kvasir_probe/core) and the debug wire - PIO1's two SWD machines, DMA channels 2 and 3. It
//           waits for the wire while it carries out a request and reads the target's RTT rings between requests.
//   core 1: the network - the W5500 on PIO0, DMA channels 0 and 1 and their interrupt line, Kvasir::Net and the two
//           TCP ports - and the USB device, its interrupt and its client. Its loop never waits for the target.
//
// Between them lie the two Bridges below and nothing else (core/Bridge.hpp). Each core has its own DMA instance: the
// controller is shared, its interrupt lines are not, and a channel's completion runs on the core that started it.
#include "BoardProduct.hpp"
#include "HWConfig.hpp"
#include "RunRecord.hpp"

#include <array>
#include <atomic>
#include <bit>
#include <chip/rp_common/DMA.hpp>
#include <chip/rp_common/PioSpiQueued.hpp>
#include <chip/rp_common/SPIQueued.hpp>
#include <chip/rp_common/SerialNumber.hpp>
#include <chip/rp_common/Trng.hpp>
#include <chip/rp_common/pio/PioSwd.hpp>
#include <chip/rp_common/usb/backend.hpp>
#include <chip/rp_common/watchdog.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Health/Health.hpp>
#include <kvasir/Mpl/brigand.hpp>
#include <kvasir/Net/EntropyPool.hpp>
#include <kvasir/Net/NetTraits.hpp>
#include <kvasir/Net/drivers/W5500Registers.hpp>
#include <kvasir/Net/drivers/W5500_raw.hpp>
#include <kvasir/Runtime/AnnouncedReset.hpp>
#include <kvasir/Runtime/StackUsage.hpp>
#include <kvasir/Runtime/Standard.hpp>
#include <kvasir/StartUp/SecondaryCore.hpp>
#include <kvasir/StartUp/StartUp.hpp>
#include <kvasir_probe/core/Bridge.hpp>
#include <kvasir_probe/core/PageRequest.hpp>
#include <kvasir_probe/core/Probe.hpp>
#include <kvasir_probe/core/StatusPage.hpp>
#include <kvasir_probe/core/UsbDevice.hpp>
#include <string_view>
#include <uc_log/probe/Discovery.hpp>
#include <uc_log/probe/Usb.hpp>

using Clock = HW::TimerClock;

// Core 0's fault handler on a stack of its own: below a reserve it would need the upper half of core 0's stack to hold
// every live frame (FaultHandler.hpp: the reserve never goes below the stack's middle), and core 0's static bound
// (stack_bound: ~10 KiB, a request carried out on the loop's stack) is more than half of what the image's RAM leaves
// the stack once the loops' hot code is in RAM (CMakeLists.txt, HOT_FUNCS). The handler's own path is 1000 B in the
// sanitize image (528 B in release) and an exception frame of 36 B (stack_bound's fault line, checked against this
// size at every link).
struct RuntimeOptions {
    using FaultHandler = Kvasir::Fault::HandlerFor<Kvasir::Fault::Options{.stackBytes = 1536}>;
};

using Runtime = Kvasir::Runtime::Standard<Clock, RuntimeOptions>;
using Trng    = Kvasir::Trng::Trng<>;

using Kvasir::Net::operator""_mac;

// ---- DMA ------------------------------------------------------------------------------------------------------------
struct Dma0Config {
    static constexpr auto channels
      = Kvasir::DMA::Channels<Kvasir::DMA::DMAChannel::ch2, Kvasir::DMA::DMAChannel::ch3>{};
    static constexpr auto interruptInstance    = 0;
    static constexpr auto callbackFunctionSize = 4;
};

struct Dma1Config {
    static constexpr auto channels
      = Kvasir::DMA::Channels<Kvasir::DMA::DMAChannel::ch0, Kvasir::DMA::DMAChannel::ch1>{};
    static constexpr auto interruptInstance    = 1;
    static constexpr auto callbackFunctionSize = 4;
};

using Dma0 = Kvasir::DMA::DmaBase<Dma0Config>;   // core 0: the debug wire
using Dma1 = Kvasir::DMA::DmaBase<Dma1Config>;   // core 1: the W5500's bus

// ---- the debug wire (core 0) ----------------------------------------------------------------------------------------
struct SwdDmaChannels {
    static constexpr auto txChannel = Dma0::Channel::ch2;   // records into the driver
    static constexpr auto rxChannel = Dma0::Channel::ch3;   // samples out of the sampler
    static constexpr auto priority  = Dma0::Priority::high;
};

using SwdPhy = Kvasir::Swd::PioSwd<HW::SwdConfig, Clock, Dma0, SwdDmaChannels>;

// ---- the network (core 1) -------------------------------------------------------------------------------------------
struct SpiEthDmaChannels {
    static constexpr auto channelA = Dma1::Channel::ch0;   // TX
    static constexpr auto channelB = Dma1::Channel::ch1;   // RX
    static constexpr auto priority = Dma1::Priority::high;
};

// The queued master: one request in flight, an 8-byte callback (the driver's pointer and generation); core 1's loop
// calls Spi::turn() for its timeouts.
using Spi = Kvasir::SPI::PioSpiQueued<HW::EthPioSpiConfig,
                                      Clock,
                                      Dma1,
                                      Kvasir::SPI::QueuedDma<Dma1,
                                                             SpiEthDmaChannels::channelA,
                                                             SpiEthDmaChannels::channelB,
                                                             SpiEthDmaChannels::priority>,
                                      2,
                                      8>;

// The stack's sizing. A probe has four clients at most, each with a control and a stream connection, and two
// connections more for one that comes back while its last ones are still being closed, one for the diagnostics
// page (SelfServices.hpp) and one for a debugger on the CMSIS-DAP port (main.cpp; it takes a control slot, but its
// connection is the stack's on its own port). The rings are a client's requests (a frame is 6 KiB at most) one way and the target's log
// the other. Listeners: the control, stream and CMSIS-DAP ports and the page. UDP: the host services' seven at their peak (DHCP,
// DHCPv6, mDNS, two of PTP, DNS, SNTP) and slook's, each a service port of at most four datagrams waiting - a question,
// an answer at a time; and the two bulk sockets the stack's own check asks for (NetTraits: two at least, for the DHCP
// clients). Sixteen datagrams a port, as before the split, were 6.9 KiB
// of slots.
struct ProbeNetTraits : Kvasir::Net::BaseNetTraits {
    // footprint<ProbeNetTraits>().total is 130 424 B: the ceiling keeps the margin it had before the reassembly went
    // (160 KiB against 153 144 B)
    static constexpr std::size_t ramBudget = 138 * 1024;

    static constexpr Kvasir::Net::TcpFeatures features{.lossProbe = true};
    static constexpr bool                     neighborReachability = true;

    static constexpr std::size_t fullFrameInRing
      = 1514 + Kvasir::Wiznet::macRawLengthBytes;         // Ethernet header + 1500 B of IP
    static constexpr std::size_t segmentPayload = 1448;   // MSS 1460 less the timestamp option

    static constexpr Kvasir::Net::TcpSizing tcp{
      .connections       = (2 * KvasirProbe::Limit::sessions) + 2 + 1 + 1,
      .listeners         = 4,
      .rxBytes           = Kvasir::Wiznet::socket0BufferBytes / fullFrameInRing * segmentPayload,
      .txBytes           = 16384,
      .rxKeepPacketBytes = 512,
      .rxChunks          = 5,
      .oooBlocks         = 8,
      .arenaBlocks       = 32,
      .arenaBlockBytes   = 2048,
      .arenaReservedBlocksPerConn = 1,
      // every client's two connections keep a block for each ring: an answer never waits for a block behind a log;
      // so does the debugger's
      .arenaReservingConnections = (2 * KvasirProbe::Limit::sessions) + 1,
      .arenaFloorBlocks          = 4,
      // The W5500's socket-0 ring is one for all connections, as on wiznet_playground's wired board: shared, the
      // windows' parts add up to it, in whole segments (kvasir_devices TcpSizing::linkRxBytes). W5500Raw asserts that
      // the window fits the ring (NetTraits.hpp tcpWindowFrames): 10 x 1448 unshared is 11 IPv6 frames against 10.
      .linkRxBytes = Kvasir::Wiznet::socket0BufferBytes / fullFrameInRing * segmentPayload};

    // No datagram the probe serves or takes is longer than a frame (TCP at its MSS, DHCP, mDNS, slook):
    // one reassembly context per family of a frame's size, and no large slot to deliver a longer one in. A ping or a
    // UDP datagram cut in fragments longer than that is dropped and counted (fragments_dropped). The defaults were
    // four contexts of 2560 B per family and two large slots: 22 720 B of the footprint.
    static constexpr Kvasir::Net::PacketSizing packets{.count              = 32,
                                                       .largeSlots         = 0,
                                                       .reassemblyBytes    = 1536,
                                                       .reassemblyContexts = 1};
    // The resolver is asked for one name, the stack's own question for a time server (HostServices): one lookup and
    // one remembered answer. The defaults (two lookups, four answers of a 256-byte name each) were 1.2 KiB more. The
    // second try over TCP, for a reply that came cut, stays: without it (dnsOverTcp) the image is 0.1 KiB smaller, and
    // the decoder of a reply, then with one caller, is inlined into core1Main - 0.5 KiB more under every path of core
    // 1, out of what its fault handler's reserve has left (Core1FaultHandler, below).
    static constexpr Kvasir::Net::ServiceSizing services{.dnsQueries      = 1,
                                                         .dnsCacheEntries = 1,
                                                         .txStagingFrames = 24};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets          = 2,
                                                    .rxDatagrams      = 8,
                                                    .serviceSockets   = 8,
                                                    .serviceDatagrams = 4};
};

// ---- who this probe is ----------------------------------------------------------------------------------------------
// Its serial number: what the Welcome says (Platform.hpp), the USB device's serial number string (core/UsbDevice.hpp
// SerialNumber) and a search's answer - a printer finds the probe by the same number on every transport. A Startup
// entry in front of Core1's: read once, while core 0 is the only core there is (Kvasir::serialNumber() asks the boot ROM
// and keeps its answer in a function-local static, which two cores must not race for), so the USB interrupt on core 1
// only reads the text.
using ProbeSerial = KvasirProbe::Usb::SerialNumber<&Kvasir::serialNumber>;

// Its hardware address and its name on the network (core/StatusPage.hpp). A Startup entry behind ProbeSerial's.
using ProbeIdentity = KvasirProbe::NetworkIdentity<ProbeSerial, BoardProduct::Settings>;

// ---- the network's configuration -------------------------------------------------------------------------------------
// mac() and hostname() are ProbeIdentity's, asked when core 1 brings the W5500 up and when a DHCP request goes out
// (option 12): its Startup entry and the settings' are in front of Core1's. The mDNS responder answers for
// "<hostname>.local", and a search's answer and the page name it (main.cpp).
struct NetCfg : ProbeIdentity {
    using Traits = ProbeNetTraits;

    // The W5500's own SPI ceiling (datasheet 1.1.0, 5.5.4: 80 MHz); the PIO master runs its one rate, clk_sys / 4.
    static constexpr auto spiCeiling = Kvasir::Units::hertz(80'000'000);

    static constexpr Kvasir::Net::DhcpIpConfig ipConfig{};   // DHCPv4
    static constexpr bool                      enableDhcpv6 = true;
};

using Eth = W5500Raw<Clock, Spi, HW::Pin::eth_cs, HW::Pin::eth_rst, NetCfg>;

// The stack's key: twelve words of the chip's random number generator, which core 0's Startup has running before
// core 1 starts. Core 1's, and from here on the generator is core 1's alone: Trng::next32() keeps its fill in plain
// statics, so two cores drawing at once would hand out a word twice or one of a fill half read. What core 0 needs of
// it is drawn before core 1 exists (BootNonce).
[[nodiscard]] inline Kvasir::Net::SecretKey harvestEntropy() {
    Kvasir::Net::EntropyPool pool{};
    for(int word = 0; word < 12; ++word) { pool.stir(Trng::next64()); }
    return pool.key();
}

// ---- this run's number ----------------------------------------------------------------------------------------------
// What tells this run of the probe from the one before, in the tokens its sessions come back with
// (core/Service.hpp). A Startup entry behind the generator's and in front of Core1's: drawn while core 0 is the only
// core there is.
struct BootNonce {
    static void runtimeInit() { value_ = Trng::next32(); }

    [[nodiscard]] static std::uint32_t value() { return value_; }

private:
    static inline std::uint32_t value_{};
};

// ---- USB (core 1) ---------------------------------------------------------------------------------------------------
// The probe's USB device (core/UsbDevice.hpp): a client on USB is one more session beside the network's
// (core/UsbChannels.hpp). Its interrupt runs on core 1, which runs its Startup entry.
// The interfaces' sizes, the product string and the DAP interface's: KvasirProbe::Usb::InterfaceConfig.
struct UsbConfig : KvasirProbe::Usb::InterfaceConfig {
    static constexpr auto manufacturerString = "Kvasir";
    static constexpr auto serialNumberString = [] { return ProbeSerial::text(); };
    static constexpr auto vendorId           = uc_log::probe::usb::vendorId;
    static constexpr auto productId          = uc_log::probe::usb::productId;
    // the probe's own: Windows names the interfaces' device by it (WinUSB)
    static constexpr std::string_view winUsbDeviceInterfaceGuid{
      "{E262132D-B43C-4133-91EE-3D6B00EC6437}"};
    // RP2350-E12: the backend checks clk_sys against clk_usb (chip_rp_common usb/backend.hpp)
    static constexpr std::uint64_t sysClockHz = HW::clockSpeedValue;
};

using UsbDevice = KvasirProbe::Usb::Device<Kvasir::USB::Rp::Backend, Clock, UsbConfig>;

// What USB costs in RAM, as the stack sizes it: the three functions' rings and packet staging (ramBytes) and the
// device's buffer for a string made at run time (the serial number). The controller's own 4 KiB (RP2350 datasheet
// 12.7.1.1.3, its DPSRAM) is not RAM of the image. Counters and flags beside these are a few dozen bytes. The budget
// was 4 KiB for control and stream; the DAP function (2026-12-03: its ring of two responses, its queue of four
// commands, their packets) is what the 5 KiB add room for.
namespace UsbRam {
inline constexpr std::size_t bytes
  = UsbDevice::Function<KvasirProbe::Usb::controlFunction>::ramBytes
  + UsbDevice::Function<KvasirProbe::Usb::streamFunction>::ramBytes
  + UsbDevice::Function<KvasirProbe::Usb::dapFunction>::ramBytes + UsbDevice::runtimeStringBytes;

static_assert(bytes <= 5 * 1024,
              "USB's RAM grew past its budget of 5 KiB");
}   // namespace UsbRam

// ---- between the cores ----------------------------------------------------------------------------------------------
namespace Bridges {
// The probe's ports, a printer's defaults (uc_log ProbeTransport): the stream port is the control port's neighbour.
inline constexpr std::uint16_t controlPort{15373};
inline constexpr std::uint16_t streamPort{15374};
// CMSIS-DAP: OpenOCD's TCP backend's default port (cmsis_dap_tcp.c), through a control slot (core/Probe.hpp)
inline constexpr std::uint16_t dapPort{KvasirProbe::Cmsis::Tcp::port};

// A client's requests come a frame at a time and are taken at once (the Probe has the frame's buffer); its answers
// leave as fast as the stack takes them.
using Control = KvasirProbe::Bridge<KvasirProbe::Limit::sessions, 2048, 2048>;
// Up a stream come acknowledgements only. Down goes the target's log: 6 KiB hold what one pass of the pump tells (4 KiB
// of ring bytes in four frames, RttPump::passBytes) and half of the next, and core 1's loop empties the pipe every
// pass of its own (a millisecond at most). It was 8 KiB; the 2 KiB a client less are the hot code's (CMakeLists.txt).
using Stream = KvasirProbe::Bridge<KvasirProbe::Limit::sessions, 256, 6144>;

inline Control control{};
inline Stream  stream{};

// Bumped by core 1 once a pass of its loop, for the line core 0 logs.
inline std::atomic<std::uint32_t> netTurns{0};

// The Service's status for what core 1 serves about the probe (SelfServices.hpp): core 1 asks, core 0's loop fills.
inline KvasirProbe::StatusMailbox status{};
// A name asked for on the page, the other way: core 1 asks, core 0's loop stores it and restarts the probe.
inline KvasirProbe::RenameMailbox rename{};
}   // namespace Bridges

// ---- health ---------------------------------------------------------------------------------------------------------
// The watchdog is fed by core 0's loop, through the supervisor, while every check beats, and between two requests
// the loop carries out in one turn (BoardPlatform::keepAlive: a turn may carry out several). Core 0's own loop needs
// no check: a loop that stands still feeds nothing. The longest it goes without a feed by design is one request - a
// reset by the line: a second low, then the port brought up and the core read, each bounded by time
// (core/Service.hpp, lineLowMax, lineAttachTime, lineCoreTime) and by what one more try costs at the debug wire's
// slowest clock; or a flash request (core/Flasher.hpp). Platform.hpp asserts both below the watchdog's time.
struct NetLinkHealth {
    static constexpr std::string_view name        = "net.link";
    static constexpr auto             maxInterval = std::chrono::minutes{5};
};

struct NetLoopHealth {
    static constexpr std::string_view name           = "net.loop";
    static constexpr auto             maxInterval    = std::chrono::seconds{2};
    static constexpr auto             graceAfterBoot = std::chrono::seconds{10};
};

struct ProbeHealthChecks {
    using Extends
      = brigand::list<Kvasir::Health::Check<NetLinkHealth>, Kvasir::Health::Check<NetLoopHealth>>;
};

struct WatchdogConfig {
    static constexpr auto clockSpeed  = HW::crystalSpeed;
    static constexpr auto overrunTime = std::chrono::seconds{10};
    static constexpr bool gatedFeed   = true;
};

using Watchdog = Kvasir::Watchdog<WatchdogConfig>;

template<>
struct Kvasir::AnnouncedReset::WatchdogFor<Kvasir::Tag::User> {
    using type = ::Watchdog;
};

// ---- the two Startup lists ------------------------------------------------------------------------------------------
[[noreturn]] void core1Main();   // main.cpp

// Core 1's fault handler runs on core 1's stack; its reserve fits inside CORE1_STACK_SIZE (CMakeLists.txt). The reserve
// is the top of that stack the handler leaves alone, so it must cover core 1's deepest live path in every variant; it
// costs no RAM (the handler runs below it, in the same stack). 8 KiB did not: the sanitize image measured 9496 B on
// the board (the `alive` line, 2026-12-05) and stack_bound gives it 10.3 KB (release_log 6.7 KB) - the sanitize core
// 1 entry's frame alone is 4992 B (release_log 1512 B: the checks' inlining). The handler's own path below the
// reserve is 1000 B at most (stack_bound's fault line); 8 KiB are left there (CORE1_STACK_SIZE 24 KiB).
using Core1FaultHandler = Kvasir::Fault::HandlerFor<Kvasir::Fault::Options{.reserveBytes = 16384},
                                                    Kvasir::Startup::Core1StackTop>;

// What the network and USB need and nothing else; LaunchTimeout bounds core 0's wait for this list.
using Core1 = Kvasir::Startup::SecondaryCore<&core1Main,
                                             Kvasir::Startup::LaunchTimeout<Clock, 3000>,
                                             Core1FaultHandler,
                                             Dma1,
                                             Spi,
                                             Eth,   // for its pin claims: CS and RST
                                             UsbDevice>;

// Core1 is last: its runtimeInit launches core 1 once everything above it has run - the random number generator it
// draws the stack's key from among it, and BootNonce, core 0's one draw from the same generator.
using Startup = Kvasir::Startup::Startup<
  HW::ClockSettings,
  Clock,
  HW::ComBackend,
  RunRecord,   // what the run before left behind, read before Runtime's report takes it
  Runtime,
  Kvasir::StackUsage,   // core 0's stack painted: how much of it is used
  HW::PinConfig,
  Trng,
  BootNonce,
  ProbeSerial,              // its serial number, for the Welcome and USB
  ProbeIdentity,            // its own name, made of the serial number
  BoardProduct::Settings,   // read before core 1 names itself with them
  BoardProduct::Sha,        // the SHA-256 block: an update's seal and its walk
  Dma0,
  SwdPhy::Entries,
  ProbeHealthChecks,
  Core1>;

using Health = Kvasir::Health::Supervisor<Startup, Watchdog, Clock>;
