#pragma once
// The probe's USB device (uc_log/probe/Usb.hpp has what the host knows of it): kvasir_devices' USB device with the
// probe's two vendor interfaces, the WinUSB descriptors, and the requests that begin and end a session. No register
// here: the controller is the backend the firmware names (chip_rp_common usb/backend.hpp; a host test's fake).
//
//   Session   no interface or endpoint of its own: Request::open, Request::alive and Request::close to interface 0,
//             and the end of a session by what resets the device's state - counted, for UsbChannels.hpp to read
//   Control   interface 0, endpoints 0x01 / 0x81: the control channel, a byte stream both ways
//   Stream    interface 1, endpoints 0x02 / 0x82: the stream channel
//   Dap       interface 2, endpoints 0x03 / 0x83: CMSIS-DAP v2 (CmsisDap.hpp) - class 0xFF/0/0, OUT before IN, its
//             string from the config's interfaceString(2), each response one packet (shortMessages: no zero-length
//             packet behind a full one). The debuggers claim it and nothing more (no SET_INTERFACE, no halt clear:
//             OpenOCD's cmsis_dap_usb_bulk.c, pyOCD, probe-rs), so the probe never halts it, and only the host's
//             SET_CONFIGURATION and a bus reset restart it.
//   WinUsb    the MS OS 2.0 descriptors: Windows binds WinUSB to all three interfaces without an INF
//
// The interrupt and UsbChannels run on one core (the network's): the counters are read there, never on the other.
#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <kvasir/Devices/USB/Descriptors.hpp>
#include <kvasir/Devices/USB/Device.hpp>
#include <kvasir/Devices/USB/Mixins.hpp>
#include <kvasir/Devices/USB/SimpleBulk.hpp>
#include <kvasir/Devices/USB/WinUsb.hpp>
#include <string_view>
#include <uc_log/probe/Usb.hpp>
#include <utility>

namespace KvasirProbe::Usb {

namespace Ids = uc_log::probe::usb;

/// Where the device's mixins stand in its list: Device::Function<I>.
inline constexpr std::size_t sessionFunction{0};
inline constexpr std::size_t controlFunction{1};
inline constexpr std::size_t streamFunction{2};
inline constexpr std::size_t dapFunction{3};

/// What the probe's interfaces ask of a device's config (BulkEndpoints.hpp, Config.hpp), for the firmware's config and
/// a host test's to derive from: the product string, the rings per interface, the DAP interface's string and its short
/// messages.
///   - The product string holds "CMSIS-DAP": OpenOCD's udev rule matches it (contrib/60-openocd.rules:
///     ATTRS{product}=="*CMSIS-DAP*"), and its interface choice reads it (cmsis_dap_usb_bulk.c); the interface's own
///     string is the one the hosts take to tell the DAP interface from the probe's two (dominic, 2026-12-03).
///   - Control: a request is one frame at a time, its answers come back as fast as the host reads; 512 bytes each way
///     keep a pass of core 1's loop busy (the Bridge has 2 KiB behind them). Stream: up come acknowledgements only,
///     down the target's log - 2 KiB is 2 ms of a full-speed bus's best (uc_log/probe/Usb.hpp).
///   - Dap: a response is one packet of 64 bytes at most (DAP_Info's packet size), two of them in the ring; the host
///     has up to four commands in flight (OpenOCD: MAX_PENDING_REQUESTS 4), each of 63 bytes at most - 256 take them.
struct InterfaceConfig {
    static constexpr auto productString = "Kvasir probe CMSIS-DAP";
    // 2.00 since the DAP interface came (2026-12-03): Windows keeps the descriptors of a device it has seen under its
    // vendor, product and this version (WinUsb.hpp) - another set of interfaces needs another version
    static constexpr auto productVersionBcd = 0x0200;

    static constexpr std::size_t sendBufferSize(std::size_t interfaceNumber) {
        return interfaceNumber == Ids::controlInterface ? 512
             : interfaceNumber == Ids::dapInterface     ? Ids::packetSize
                                                        : 2048;
    }

    static constexpr std::size_t recvBufferSize(std::size_t interfaceNumber) {
        return interfaceNumber == Ids::controlInterface ? 512
             : interfaceNumber == Ids::dapInterface     ? 4 * Ids::packetSize
                                                        : 128;
    }

    static constexpr std::string_view interfaceString(std::size_t interfaceNumber) {
        return interfaceNumber == Ids::dapInterface ? std::string_view{"Kvasir probe CMSIS-DAP"}
                                                    : std::string_view{};
    }

    static constexpr bool shortMessages(std::size_t interfaceNumber) {
        return interfaceNumber == Ids::dapInterface;
    }
};

/// The probe's serial number: the chip's 64-bit id (`ChipId()`, eight bytes) in the 32 bits the wire has for it - what
/// the Welcome says - and, as text, the USB device's serial number string (Usb.hpp serialText): a printer finds the
/// probe by the same number on either transport. A Startup entry: read once, before the USB interrupt reads the text.
template<auto ChipId>
struct SerialNumber {
    static void runtimeInit() {
        auto const words = std::bit_cast<std::array<std::uint32_t, 2>>(ChipId());
        value_           = words[0] ^ words[1];
        text_            = Ids::serialText(value_);
    }

    [[nodiscard]] static std::uint32_t value() { return value_; }

    [[nodiscard]] static std::string_view text() {
        return std::string_view{text_.data(), text_.size()};
    }

private:
    static inline std::uint32_t       value_{};
    static inline std::array<char, 8> text_{};
};

/// A session's beginning and end as the host says them (uc_log/probe/Usb.hpp). `begun()` counts the opens; `ended()`
/// is the count of the open the session ended for - equal to `begun()` once the last one is over; `heard()` counts the
/// host's Request::alive. All three are written in the interrupt only.
template<typename Clock,
         typename Config,
         typename Derived,
         std::size_t FirstInterfaceNumber,
         std::size_t FirstEndpointNumber>
struct Session {
private:
    friend Derived;
    friend struct Kvasir::USB::MixinTraits;

    using SetupPacket = Kvasir::USB::SetupPacket;

    static constexpr std::size_t              interfaceCount = 0;
    static constexpr std::size_t              endpointCount  = 0;
    static constexpr std::array<std::byte, 0> interfaceDescriptor{};

    static inline std::atomic<std::uint32_t> begun_{};
    static inline std::atomic<std::uint32_t> ended_{};
    static inline std::atomic<std::uint32_t> heard_{};
    static inline std::atomic<std::uint32_t> restarts_{};

    static void end() {
        ended_.store(begun_.load(std::memory_order_relaxed), std::memory_order_release);
    }

    // The device's state taken away: the probe's session over, and every interface restarted - the DAP one too.
    static void restarted() {
        end();
        restarts_.store(restarts_.load(std::memory_order_relaxed) + 1, std::memory_order_release);
    }

    // Only the two requests, exactly as Usb.hpp has them: any other vendor request to the interface is not this
    // mixin's (and is stalled by the device if nobody else takes it).
    static bool setupPacketRequestCallback(SetupPacket const& pkt) {
        if(pkt.bmRequestType != Ids::requestType || pkt.wIndex != Ids::controlInterface
           || pkt.wValue != 0 || pkt.wLength != 0)
        {
            return false;
        }
        auto const request = std::to_underlying(pkt.bRequest);
        if(request == std::to_underlying(Ids::Request::open)) {
            // the session before ends here, and nothing it left goes on: both interfaces begin anew in this very
            // interrupt, before UsbChannels can see the new count and write for the next session. Not restart(): the
            // host restarted both interfaces itself (UsbLink: SET_INTERFACE), and it writes the moment this request
            // is acknowledged - the OUT endpoints stay armed, with the toggle the host has (SimpleBulk newSession).
            Derived::template Function<controlFunction>::newSession();
            Derived::template Function<streamFunction>::newSession();
            begun_.store(begun_.load(std::memory_order_relaxed) + 1, std::memory_order_release);
        } else if(request == std::to_underlying(Ids::Request::close)) {
            end();
        } else if(request == std::to_underlying(Ids::Request::alive)) {
            heard_.store(heard_.load(std::memory_order_relaxed) + 1, std::memory_order_release);
        } else {
            return false;
        }
        Derived::acknowledgeSetupRequest();
        return true;
    }

    // What takes the device's state away ends the session with it.
    static void resetCallback() { restarted(); }

    static void configuredCallback(std::uint8_t) { restarted(); }

    static void suspendCallback(bool suspended) {
        if(suspended) { restarted(); }
    }

public:
    [[nodiscard]] static std::uint32_t begun() { return begun_.load(std::memory_order_acquire); }

    [[nodiscard]] static std::uint32_t ended() { return ended_.load(std::memory_order_acquire); }

    [[nodiscard]] static std::uint32_t heard() { return heard_.load(std::memory_order_acquire); }

    /// Bus resets, SET_CONFIGURATIONs and suspends: what ends a host's use of the DAP interface (it has no requests
    /// of its own that begin or end one).
    [[nodiscard]] static std::uint32_t restarts() {
        return restarts_.load(std::memory_order_acquire);
    }
};

template<typename Clock, typename Config, typename Derived, std::size_t I, std::size_t E>
using Control
  = Kvasir::USB::SimpleBulk::Mixin<Clock, Config, Derived, I, E, false, true, Ids::controlProtocol>;

template<typename Clock, typename Config, typename Derived, std::size_t I, std::size_t E>
using Stream
  = Kvasir::USB::SimpleBulk::Mixin<Clock, Config, Derived, I, E, false, true, Ids::streamProtocol>;

/// The probe's device on the backend `BackendT`. `Config`: what Device.hpp reads (strings, ids) and the ring sizes per
/// interface (sendBufferSize(interface), recvBufferSize(interface): BulkEndpoints.hpp), the WinUSB interface GUID.
template<typename Clock, typename Config, typename Derived, std::size_t I, std::size_t E>
using Dap = Kvasir::USB::SimpleBulk::Mixin<Clock, Config, Derived, I, E, true, true, 0>;

template<template<typename, typename> class BackendT, typename Clock, typename Config>
using Device = Kvasir::USB::Device<BackendT,
                                   Clock,
                                   Config,
                                   Kvasir::USB::DeviceClass::miscellaneous,
                                   Kvasir::USB::DeviceClass::commonClass,
                                   Ids::controlInterface,
                                   Ids::controlEndpoint,
                                   Session,
                                   Control,
                                   Stream,
                                   Dap,
                                   Kvasir::USB::WinUsb::Mixin>;
static_assert(
  Ids::dapInterface == 2 && Ids::dapEndpoint == 3,
  "Dap is the device's third interface and endpoint pair (Mixins.hpp: in the order of the list)");

}   // namespace KvasirProbe::Usb
