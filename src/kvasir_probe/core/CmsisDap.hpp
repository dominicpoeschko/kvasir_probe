#pragma once
// CMSIS-DAP v2 on the probe: the commands of a debugger on a PC (OpenOCD, probe-rs, pyOCD) carried out on the debug
// wire, without the transport (a packet in, its response out) and without the hardware: a guest of the Service
// (Service.hpp), on core 0 like every other client. The command set by the CMSIS-DAP specification 2.1.2
// (~/datasheeds/other/CMSIS-DAP.md, sections cited as "spec 6, DAP_Transfer" and so on), where the text is silent the
// way Arm's reference firmware does it (section 5 there, "reference firmware").
//
// What it implements: SWD only (no JTAG, SWO, UART, timestamps). DAP_Info, DAP_HostStatus, DAP_Connect/Disconnect,
// DAP_TransferConfigure, DAP_Transfer with value match and match mask, DAP_TransferBlock, DAP_TransferAbort,
// DAP_WriteABORT, DAP_Delay, DAP_ResetTarget (no device sequence: Execute 0), DAP_SWJ_Pins (nRESET only), DAP_SWJ_Clock,
// DAP_SWJ_Sequence, DAP_SWD_Configure (one turnaround cycle), DAP_SWD_Sequence (output pieces, and the multidrop
// TARGETSEL write: out 8, in 5, out 33), DAP_ExecuteCommands, DAP_QueueCommands. Anything else: the single byte 0xFF
// ("Commands that are not implemented reply with 0xFF", spec 6, DAP_Commands_gr).
//
// The transfers:
//   - each on its own call of the Phy: with the data phase after an OK only (Kvasir::Swd::DataPhase::afterOk, what a
//     host with ORUNDETECT clear wants) nothing sticky stops the transfers behind a WAIT or FAULT of one call (Phy.hpp)
//     - they would be carried out, and the one that waited carried out again behind them;
//   - WAIT is tried again `WAIT Retry` times (spec 6, DAP_TransferConfigure), with no flag cleared: the host's;
//   - AP reads are posted and their values fetched by the next AP read or a RDBUFF read, with a RDBUFF read at the end
//     of a command - the host gets every AP read's own value (reference firmware, DAP_SWD_Transfer); a write as the
//     last transfer is checked by a RDBUFF read the same way;
//   - the Transfer Count of a response counts the transfers that succeeded, the Transfer Response holds the last ACK
//     (bit 3: a read's parity wrong; bit 4: a value match that never matched), the rest of the command is skipped;
//   - a read of a core's DHCSR gets DHCSR.S_RESET_ST as the probe's other sessions share it (Service::guestDhcsr), so
//     the pump's look at the core does not hide a reset from the host, nor the host's from the printers.
//
// Bounded for the watchdog: a packet (and every packet of a queue) ends within `packetTime` on the platform's clock -
// a WAIT tried again, a value matched, a DAP_Delay stop there and answer what they have: WAIT, a mismatch, the time
// left. Behind its deadline no transfer is begun; the one under way and its idle cycles end
// (`transfersPastDeadline`). A board asserts the sum against its watchdog (rp2350/Platform.hpp).
//
// The packets: a transport that delivers bytes, not packets (the Bridge's pipe), finds where a command ends with
// Cmsis::measure() - a command of exactly the packet size ends without a short packet behind it on USB. serve() takes
// the host's bytes either so (Input::stream, USB) or as OpenOCD's TCP backend frames them (Input::framed: an 8-byte
// header in front of every packet, Cmsis::Tcp), and writes every response with that header in front - on USB the
// transport takes the headers off again and sends each response as one packet. The processor keeps no packet of its
// own: the commands wait in the caller's input until they are carried out, DAP_QueueCommands' packets too (they are
// looked ahead of, and taken with the packet that ends the queue), and the responses are written into the caller's
// output - a channel's buffers (Probe.hpp), not a second copy of them.
#include "kvasir_probe/core/Service.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Swd/Phy.hpp>
#include <kvasir/Swd/Protocol.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string_view>
#include <uc_log/probe/Usb.hpp>
#include <utility>

namespace KvasirProbe {

namespace Cmsis {
    /// Command IDs (spec 3, from Firmware/Include/DAP.h).
    enum class Command : std::uint8_t {
        info              = 0x00,
        hostStatus        = 0x01,
        connect           = 0x02,
        disconnect        = 0x03,
        transferConfigure = 0x04,
        transfer          = 0x05,
        transferBlock     = 0x06,
        transferAbort     = 0x07,
        writeAbort        = 0x08,
        delay             = 0x09,
        resetTarget       = 0x0A,
        swjPins           = 0x10,
        swjClock          = 0x11,
        swjSequence       = 0x12,
        swdConfigure      = 0x13,
        swdSequence       = 0x1D,
        queueCommands     = 0x7E,
        executeCommands   = 0x7F,
    };

    /// "Commands that are not implemented reply with 0xFF instead of repeating the command byte" (spec 6).
    inline constexpr std::byte notImplemented{0xFF};

    /// Response Status (spec 6, DAP_Response_Status).
    inline constexpr std::uint8_t ok    = 0x00;
    inline constexpr std::uint8_t error = 0xFF;

    /// Transfer Request bits (spec 6, DAP_Transfer).
    namespace Request {
        inline constexpr std::uint8_t apNdp      = 1U << 0U;
        inline constexpr std::uint8_t read       = 1U << 1U;
        inline constexpr std::uint8_t a2         = 1U << 2U;
        inline constexpr std::uint8_t a3         = 1U << 3U;
        inline constexpr std::uint8_t matchValue = 1U << 4U;
        inline constexpr std::uint8_t matchMask  = 1U << 5U;
    }   // namespace Request

    /// Transfer Response (spec 6, DAP_Transfer): the ACK in bits 2..0, and two flags.
    namespace Response {
        inline constexpr std::uint8_t ackOk         = 1;
        inline constexpr std::uint8_t ackWait       = 2;
        inline constexpr std::uint8_t ackFault      = 4;
        inline constexpr std::uint8_t noAck         = 7;
        inline constexpr std::uint8_t protocolError = 1U << 3U;
        inline constexpr std::uint8_t mismatch      = 1U << 4U;
    }   // namespace Response

    /// DAP_Info IDs (spec 6, DAP_Info).
    namespace Info {
        inline constexpr std::uint8_t vendor          = 0x01;
        inline constexpr std::uint8_t product         = 0x02;
        inline constexpr std::uint8_t serial          = 0x03;
        inline constexpr std::uint8_t protocolVersion = 0x04;
        inline constexpr std::uint8_t firmwareVersion = 0x09;
        inline constexpr std::uint8_t capabilities    = 0xF0;
        inline constexpr std::uint8_t packetCount     = 0xFE;
        inline constexpr std::uint8_t packetSize      = 0xFF;

        /// Info0: bit 0 SWD, bit 4 the atomic commands (DAP_ExecuteCommands, DAP_QueueCommands).
        inline constexpr std::uint8_t swd    = 1U << 0U;
        inline constexpr std::uint8_t atomic = 1U << 4U;
    }   // namespace Info

    /// DAP_SWJ_Pins bits (spec 6, DAP_SWJ_Pins).
    namespace Pin { inline constexpr std::uint8_t nReset = 1U << 7U; }

    /// DAP_SWD_Sequence Info: bits 5..0 cycles (0 = 64), bit 7 input (spec 6, DAP_SWD_Sequence).
    namespace Sequence {
        inline constexpr std::uint8_t cycles = 0x3F;
        inline constexpr std::uint8_t input  = 1U << 7U;
    }   // namespace Sequence

    /// "The value of CMSIS-DAP Protocol Version must be one of the versions from the CMSIS-DAP revision history"
    /// (spec 6, DAP_Info): the specification this follows.
    inline constexpr std::string_view protocolVersion = "2.1.2";
    /// What the host tools look for: "CMSIS-DAP" in the product string (spec 2), the name dominic chose.
    inline constexpr std::string_view product = "Kvasir probe CMSIS-DAP";
    inline constexpr std::string_view vendor  = "Kvasir";
    /// The name its session has among the probe's (SessionEvent).
    inline constexpr std::string_view sessionName = "cmsis-dap";

    /// The longest a packet's commands take, on the platform's clock (the header).
    inline constexpr std::chrono::milliseconds packetTime{500};
    /// Transfers' time on the wire behind the deadline: the one under way, and its idle cycles behind it (at most 255
    /// periods, under six transfers of 46).
    inline constexpr std::size_t transfersPastDeadline{7};
    /// The output bits of one DAP_SWD_Sequence the processor drives (in one Phy call: one more call would put idle
    /// cycles in between): what a 64-byte packet can hold, 62 bytes of them. A longer sequence, possible only in a
    /// larger packet, is DAP_ERROR. The hosts send sequences of a few dozen bits (OpenOCD: TARGETSEL, 46).
    inline constexpr std::size_t sequenceBits{std::size_t{62} * 8U};

    /// Where the command at the front of some bytes ends.
    struct Length {
        enum class State : std::uint8_t {
            complete,   // `bytes` long
            partial,    // more bytes are needed to tell
            unknown,   // not a command this knows, or one in a place it may not be: its length cannot be told
            tooLong   // longer than `limit`
        };

        State       state{};
        std::size_t bytes{};

        friend constexpr bool operator==(Length const&,
                                         Length const&) = default;
    };

    /// The length of the command at the front of `bytes`, at most `limit` (the packet size): from its fields alone,
    /// never from where the bytes end (spec 3 for the layouts). `nested`: inside DAP_ExecuteCommands, where the atomic
    /// commands are not.
    constexpr Length measure(std::span<std::byte const> bytes,
                             std::size_t                limit,
                             bool                       nested = false) {
        using enum Length::State;
        auto const at = [&](std::size_t i) { return std::to_integer<std::uint8_t>(bytes[i]); };
        // a command of `n` bytes: complete when they are here
        auto const fixed = [&](std::size_t n) -> Length {
            if(n > limit) { return {tooLong, n}; }
            return bytes.size() >= n ? Length{complete, n} : Length{partial, n};
        };
        if(bytes.empty()) { return {partial, 1}; }
        switch(static_cast<Command>(at(0))) {
        case Command::info:
        case Command::connect:
        case Command::swdConfigure:      return fixed(2);
        case Command::hostStatus:
        case Command::delay:             return fixed(3);
        case Command::disconnect:
        case Command::transferAbort:
        case Command::resetTarget:       return fixed(1);
        case Command::transferConfigure:
        case Command::writeAbort:        return fixed(6);
        case Command::swjPins:           return fixed(7);
        case Command::swjClock:          return fixed(5);
        case Command::swjSequence:
            {
                if(bytes.size() < 2) { return {partial, 2}; }
                std::size_t const bits = at(1) == 0 ? 256U : at(1);
                return fixed(2 + ((bits + 7U) / 8U));
            }
        case Command::transfer:
            {
                if(bytes.size() < 3) { return {partial, 3}; }
                std::size_t pos = 3;
                for(unsigned i = 0; i != at(2); ++i) {
                    if(pos + 1 > limit) { return {tooLong, pos + 1}; }
                    if(bytes.size() < pos + 1) { return {partial, pos + 1}; }
                    auto const request = at(pos);
                    ++pos;
                    // a write's data, a match mask, a match value (the time stamp bit adds nothing to the command)
                    if((request & Request::read) == 0 || (request & Request::matchValue) != 0) {
                        pos += 4;
                    }
                }
                return fixed(pos);
            }
        case Command::transferBlock:
            {
                if(bytes.size() < 5) { return fixed(5); }
                std::size_t const count = at(2) | (std::size_t{at(3)} << 8U);
                return fixed(5 + ((at(4) & Request::read) != 0 ? 0U : 4U * count));
            }
        case Command::swdSequence:
            {
                if(bytes.size() < 2) { return {partial, 2}; }
                std::size_t pos = 2;
                for(unsigned i = 0; i != at(1); ++i) {
                    if(pos + 1 > limit) { return {tooLong, pos + 1}; }
                    if(bytes.size() < pos + 1) { return {partial, pos + 1}; }
                    auto const info = at(pos);
                    ++pos;
                    std::size_t const cycles
                      = (info & Sequence::cycles) == 0 ? 64U : (info & Sequence::cycles);
                    if((info & Sequence::input) == 0) { pos += (cycles + 7U) / 8U; }
                }
                return fixed(pos);
            }
        case Command::executeCommands:
        case Command::queueCommands:
            {
                if(nested) { return {unknown, 1}; }
                if(bytes.size() < 2) { return {partial, 2}; }
                std::size_t pos = 2;
                for(unsigned i = 0; i != at(1); ++i) {
                    if(pos >= limit) { return {tooLong, pos + 1}; }
                    auto const inner
                      = measure(bytes.subspan(std::min(pos, bytes.size())), limit - pos, true);
                    if(inner.state != complete) {
                        return inner.state == partial ? Length{partial, pos + inner.bytes} : inner;
                    }
                    pos += inner.bytes;
                }
                return fixed(pos);
            }
        }
        return {unknown, 1};
    }

    /// How serve() finds the host's packets in its bytes.
    enum class Input : std::uint8_t {
        stream,   // commands back to back, each as long as measure() says (USB: the endpoint's byte queue)
        framed   // each packet behind a Tcp header that says how long it is (OpenOCD's TCP backend)
    };

    /// OpenOCD's TCP backend (master d8e9ca8, src/jtag/drivers/cmsis_dap_tcp.c, "cmsis-dap backend tcp"): every packet
    /// both ways behind 8 bytes, little endian - u32 signature 0x00504144 ("DAP"), u16 the payload's length (the
    /// header not counted), u8 its type (1 a request, 2 a response), u8 0. Its default port is 4441; a payload is at
    /// most the packet size DAP_Info says (the backend allocates that much after asking).
    namespace Tcp {
        inline constexpr std::uint32_t signature{0x0050'4144};
        inline constexpr std::size_t   headerBytes{8};
        inline constexpr std::uint8_t  request{1};
        inline constexpr std::uint8_t  response{2};
        inline constexpr std::uint16_t port{4441};

        struct Header {
            std::uint16_t length{};
            std::uint8_t  type{};
        };

        /// The header at the front of `bytes`; nullopt: fewer than headerBytes, or not one (another signature).
        constexpr std::optional<Header> header(std::span<std::byte const> bytes) {
            if(bytes.size() < headerBytes) { return std::nullopt; }
            auto const at = [&](std::size_t i) { return std::to_integer<std::uint32_t>(bytes[i]); };
            if((at(0) | (at(1) << 8U) | (at(2) << 16U) | (at(3) << 24U)) != signature) {
                return std::nullopt;
            }
            return Header{.length = static_cast<std::uint16_t>(at(4) | (at(5) << 8U)),
                          .type   = static_cast<std::uint8_t>(at(6))};
        }

        constexpr void write(std::span<std::byte,
                                       headerBytes> to,
                             std::uint16_t          length,
                             std::uint8_t           type) {
            for(unsigned i = 0; i != 4; ++i) {
                to[i] = static_cast<std::byte>((signature >> (8U * i)) & 0xFFU);
            }
            to[4] = static_cast<std::byte>(length & 0xFFU);
            to[5] = static_cast<std::byte>(length >> 8U);
            to[6] = static_cast<std::byte>(type);
            to[7] = std::byte{};
        }
    }   // namespace Tcp

    /// What CmsisDap::serve() did: the bytes of its input it took; `broken`: the input is no CMSIS-DAP (a framed packet whose
    /// header is not one, or longer than the packet size) - the connection is to end.
    struct Served {
        std::size_t taken{};
        bool        broken{};
    };

    /// A packet at the front of CmsisDap::serve()'s input: where its command is, and how many bytes it takes there.
    struct Found {
        enum class State : std::uint8_t {
            whole,     // `packet` is the command, `bytes` taken with it
            partial,   // more bytes are needed
            refused,   // a command not measured whole (a stream: all of it dropped; framed: its `bytes`): 0xFF
            broken   // framed input that is no packet
        };

        State                      state{};
        std::span<std::byte const> packet{};
        std::size_t                bytes{};
    };

    /// What a transport's channel sends in front of the host's bytes when it hands a CMSIS-DAP connection to the
    /// Probe through a control slot (Probe.hpp): where a client's preamble or the update's magic would be, 8 bytes
    /// neither begins with. Which of the two: how the host's bytes come (Input).
    inline constexpr std::array<char, 8> usbRoute{'K', 'v', 'D', 'a', 'p', 'U', 's', 'b'};
    inline constexpr std::array<char, 8> tcpRoute{'K', 'v', 'D', 'a', 'p', 'T', 'c', 'p'};

    template<std::array<char, 8> const& Route>
    inline constexpr std::array<std::byte, 8> routeBytes = [] {
        std::array<std::byte, 8> out{};
        for(std::size_t i = 0; i != out.size(); ++i) { out[i] = static_cast<std::byte>(Route[i]); }
        return out;
    }();

    /// Which route `in` begins with; Length::State::partial while the bytes there agree with one and are fewer.
    struct RouteSeen {
        Length::State        state{};
        std::optional<Input> input{};
    };

    constexpr RouteSeen routeOf(std::span<std::byte const> in) {
        for(auto const& [route, input] :
            {
              std::pair{routeBytes<usbRoute>, Input::stream},
              std::pair{routeBytes<tcpRoute>, Input::framed}
        })
        {
            std::size_t const n = std::min(in.size(), route.size());
            if(!std::ranges::equal(in.first(n), std::span{route}.first(n))) { continue; }
            if(n < route.size()) { return {Length::State::partial, std::nullopt}; }
            return {Length::State::complete, input};
        }
        return {Length::State::unknown, std::nullopt};
    }
}   // namespace Cmsis

/// The CMSIS-DAP command processor of one host connection. `PacketSize`: what DAP_Info says of it (64 on full-speed
/// USB, so that no response needs a zero-length packet; 1024 on TCP); `PacketCount`: the commands the transport holds
/// for it, DAP_Info's "maximum Packet Count", and how many DAP_QueueCommands packets are kept.
template<Platform Pf, std::size_t PacketSize, std::uint8_t PacketCount = 1>
class CmsisDap {
public:
    using Guest = Service<Pf>;
    using Phy   = typename Pf::Phy;

    static constexpr std::size_t  packetSize  = PacketSize;
    static constexpr std::uint8_t packetCount = PacketCount;
    static_assert(PacketSize >= 64 && PacketSize <= 0xFFFF,
                  "DAP_Info's Packet Size is a SHORT; a DAP_Info string needs room");
    static_assert(PacketCount >= 1,
                  "the packet a command arrives in at least");

    CmsisDap(Guest& service,
             Pf&    platform)
      : service_{service}
      , platform_{platform} {}

    CmsisDap(CmsisDap const&)            = delete;
    CmsisDap& operator=(CmsisDap const&) = delete;

    /// The most a response takes of serve()'s output: its header and a packet.
    static constexpr std::size_t responseBytes{Cmsis::Tcp::headerBytes + PacketSize};
    /// The most input serve() may have to hold before it can carry anything out: a queue as long as the host may
    /// have in flight, and the packet that ends it, each with its header.
    static constexpr std::size_t inputMost{(PacketCount + 1U)
                                           * (Cmsis::Tcp::headerBytes + PacketSize)};

    /// One packet as the host sent it, whole (Cmsis::measure() says how long), carried out: its response written to
    /// the front of `response` (PacketSize bytes are room for any), its length returned - 0: none, which only
    /// DAP_TransferAbort has (nothing is under way between two packets: one is carried out at a time). A
    /// DAP_QueueCommands packet is carried out at once and answered as DAP_ExecuteCommands: when, is serve()'s.
    std::size_t packet(std::span<std::byte const> bytes,
                       std::span<std::byte>       response) {
        if(bytes.empty()) { return 0; }
        if(static_cast<Cmsis::Command>(std::to_integer<std::uint8_t>(bytes[0]))
           == Cmsis::Command::transferAbort)
        {
            return 0;
        }
        platform_.keepAlive();   // a packet is bounded on its own
        service_.guestHeard();
        deadline_ = platform_.now() + packetTime();
        Writer out{response.first(std::min(response.size(), PacketSize))};
        if(!command(bytes, out)) {
            out.cut(0);
            out.byte(std::to_integer<std::uint8_t>(Cmsis::notImplemented));
        }
        return out.size();
    }

    using Served = Cmsis::Served;

    /// The host's bytes `in`, found as `input` says: every packet at their front carried out as far as `out` has
    /// room, its response written there behind a Cmsis::Tcp header. What is not taken waits for more bytes, or for
    /// room. DAP_QueueCommands packets wait in `in` until the packet that ends the queue is there too, or PacketCount
    /// of them are (spec 6, DAP_QueueCommands_gr: executed "when a packet that is not DAP_QueueCommands" comes; the
    /// host may not have more in flight), and are then carried out one behind the other, each answered.
    /// In a stream a command this does not know cannot be measured: it is answered 0xFF and every byte given taken -
    /// what the host sent with it is lost (a transport that keeps packets apart loses nothing more).
    /// `out`: `room()` - bytes it can still take; `reserve(n)` - n of them to write (n <= room()); `commit(m)` - the
    /// first m of what reserve() gave are written.
    template<typename Out>
    Served serve(std::span<std::byte const> in,
                 Cmsis::Input               input,
                 Out&                       out) {
        Served served{};
        while(served.taken != in.size()) {
            // the queue's packets at the front, and the one behind them
            std::array<Found, PacketCount + 1U> run{};
            std::size_t                         n{};
            std::size_t                         at = served.taken;
            bool                                whole{};
            bool                                brokenBehind{};
            while(n != run.size()) {
                auto const found = find(in.subspan(at), input);
                if(found.state == Found::State::partial) { break; }
                if(found.state == Found::State::broken) {
                    if(n == 0) {
                        served.broken = true;
                        return served;
                    }
                    brokenBehind
                      = true;   // the queue in front is carried out first, then the connection ends
                    whole = true;
                    break;
                }
                run[n++] = found;
                at += found.bytes;
                if(found.state == Found::State::refused || !queues(found)) {
                    whole = true;
                    break;
                }
            }
            if(!whole && n != run.size()) { return served; }   // the queue's end is still to come
            if(out.room() < n * responseBytes) { return served; }
            for(std::size_t i = 0; i != n; ++i) {
                respond(run[i], out);
                served.taken += run[i].bytes;
            }
            if(brokenBehind) {
                served.broken = true;
                return served;
            }
            // a stream cannot tell where an unmeasurable command ends: everything given is dropped; a framed packet
            // says its own length, and only it is taken
            if(run[n - 1].state == Found::State::refused && input == Cmsis::Input::stream) {
                served.taken = in.size();
                return served;
            }
        }
        return served;
    }

    /// The host is gone (its connection, the USB configuration): a session it had ends as by a DAP_Disconnect, the
    /// configuration back to the defaults of a new connection.
    void close() {
        disconnect();
        config_ = Config{};
    }

    /// It holds a session of the Service (DAP_Connect to DAP_Disconnect).
    [[nodiscard]] bool connected() const { return slot_.has_value(); }

private:
    using Request = Kvasir::Swd::Transfer;
    using Command = Cmsis::Command;

    // What DAP_TransferConfigure, DAP_SWD_Configure and DAP_SWJ_Clock set; the defaults as the reference firmware's
    // (spec 5: idle cycles 0, WAIT retry 100, match retry 0, match mask 0, one turnaround, no data phase).
    struct Config {
        std::uint8_t           idleCycles{};
        std::uint16_t          waitRetry{100};
        std::uint16_t          matchRetry{};
        std::uint32_t          matchMask{};
        Kvasir::Swd::DataPhase phase{Guest::guestDataPhase ? Kvasir::Swd::DataPhase::afterOk
                                                           : Kvasir::Swd::DataPhase::always};
        // the clock asked for and not set yet (no session, or a flashing holds the target)
        std::optional<KiloHertz> clock{};
    };

    // A response being written. Each command checks first that its longest response fits.
    class Writer {
    public:
        explicit constexpr Writer(std::span<std::byte> to) : to_{to} {}

        [[nodiscard]] constexpr std::size_t room() const { return to_.size() - size_; }

        [[nodiscard]] constexpr std::size_t size() const { return size_; }

        constexpr void byte(std::uint8_t value) { to_[size_++] = std::byte{value}; }

        constexpr void word(std::uint32_t value) {
            for(unsigned i = 0; i != 4; ++i) { byte(static_cast<std::uint8_t>(value >> (8U * i))); }
        }

        constexpr void put(std::size_t  at,
                           std::uint8_t value) {
            to_[at] = std::byte{value};
        }

        constexpr void cut(std::size_t size) { size_ = size; }

    private:
        std::span<std::byte> to_;
        std::size_t          size_{};
    };

    // A command's bytes, read little endian (spec 6, "SHORT", "WORD").
    struct Reader {
        std::span<std::byte const> bytes;

        [[nodiscard]] constexpr std::uint8_t u8(std::size_t at) const {
            return std::to_integer<std::uint8_t>(bytes[at]);
        }

        [[nodiscard]] constexpr std::uint16_t u16(std::size_t at) const {
            return static_cast<std::uint16_t>(u8(at) | (unsigned{u8(at + 1)} << 8U));
        }

        [[nodiscard]] constexpr std::uint32_t u32(std::size_t at) const {
            return u16(at) | (std::uint32_t{u16(at + 2)} << 16U);
        }
    };

    // What one transfer got: the Transfer Response's value, and what it read.
    struct Got {
        std::uint8_t  value{};
        std::uint32_t data{};
        std::optional<std::uint8_t>
          dhcsr{};   // the core whose DHCSR this access read (posted: the value comes later)
    };

    static constexpr std::uint8_t rdbuff
      = Kvasir::Swd::request(Kvasir::Swd::Port::debug, true, Kvasir::Swd::Dp::rdbuff);

    // ---- packets
    using Found = Cmsis::Found;

    static Found find(std::span<std::byte const> in,
                      Cmsis::Input               input) {
        using enum Found::State;
        if(input == Cmsis::Input::stream) {
            auto const length = Cmsis::measure(in, PacketSize);
            switch(length.state) {
            case Cmsis::Length::State::partial: return {partial, {}, 0};
            case Cmsis::Length::State::complete:
                return {whole, in.first(length.bytes), length.bytes};
            case Cmsis::Length::State::unknown:
            case Cmsis::Length::State::tooLong: return {refused, {}, 0};
            }
            return {refused, {}, 0};
        }
        if(in.size() < Cmsis::Tcp::headerBytes) {
            // a signature that cannot be one already is broken now: a stranger's bytes are not waited for
            for(std::size_t i = 0; i != std::min<std::size_t>(in.size(), 4); ++i) {
                if(std::to_integer<std::uint32_t>(in[i])
                   != ((Cmsis::Tcp::signature >> (8U * i)) & 0xFFU))
                {
                    return {broken, {}, 0};
                }
            }
            return {partial, {}, 0};
        }
        auto const header = Cmsis::Tcp::header(in);
        if(!header || header->type != Cmsis::Tcp::request || header->length > PacketSize) {
            return {broken, {}, 0};
        }
        std::size_t const bytes = Cmsis::Tcp::headerBytes + header->length;
        if(in.size() < bytes) { return {partial, {}, 0}; }
        auto const payload = in.subspan(Cmsis::Tcp::headerBytes, header->length);
        // the header's length is the host's word, the command's fields too: a command its payload does not hold
        // whole (an empty payload, a count past the bytes sent) is answered 0xFF, never read past its end
        if(Cmsis::measure(payload, PacketSize).state != Cmsis::Length::State::complete) {
            return {refused, {}, bytes};
        }
        return {whole, payload, bytes};
    }

    // A DAP_QueueCommands packet: waits for the one that ends the queue.
    static bool queues(Found const& found) {
        return found.state == Found::State::whole && !found.packet.empty()
            && static_cast<Cmsis::Command>(std::to_integer<std::uint8_t>(found.packet[0]))
                 == Cmsis::Command::queueCommands;
    }

    // One packet's response into `out`, behind its header; a refused one's 0xFF.
    template<typename Out>
    void respond(Found const& found,
                 Out&         out) {
        auto const  room = out.reserve(responseBytes);
        auto const  body = room.subspan(Cmsis::Tcp::headerBytes);
        std::size_t n{};
        if(found.state == Found::State::refused) {
            body[0] = Cmsis::notImplemented;
            n       = 1;
        } else {
            n = packet(found.packet, body);
        }
        if(n == 0) {
            out.commit(0);
            return;
        }
        Cmsis::Tcp::write(room.template first<Cmsis::Tcp::headerBytes>(),
                          static_cast<std::uint16_t>(n),
                          Cmsis::Tcp::response);
        out.commit(Cmsis::Tcp::headerBytes + n);
    }

    static constexpr ProbeTime packetTime() {
        return std::chrono::duration_cast<ProbeTime>(Cmsis::packetTime);
    }

    [[nodiscard]] bool late() { return platform_.now() >= deadline_; }

    // One command into `out`. False: not carried out - not known, or its response does not fit.
    bool command(std::span<std::byte const> bytes,
                 Writer&                    out) {
        Reader const in{bytes};
        switch(static_cast<Command>(in.u8(0))) {
        case Command::info:              return info(in, out);
        case Command::hostStatus:        return fits(out, 2) && hostStatus(in, out);
        case Command::connect:           return fits(out, 2) && connect(in, out);
        case Command::disconnect:        return fits(out, 2) && disconnected(out);
        case Command::transferConfigure: return fits(out, 2) && transferConfigure(in, out);
        case Command::transfer:          return transfer(in, out);
        case Command::transferBlock:     return transferBlock(in, out);
        case Command::transferAbort:   return true;   // nothing under way, and no response (spec 6)
        case Command::writeAbort:      return fits(out, 2) && writeAbort(in, out);
        case Command::delay:           return fits(out, 2) && delay(in, out);
        case Command::resetTarget:     return fits(out, 3) && resetTarget(out);
        case Command::swjPins:         return fits(out, 2) && swjPins(in, out);
        case Command::swjClock:        return fits(out, 2) && swjClock(in, out);
        case Command::swjSequence:     return fits(out, 2) && swjSequence(in, out);
        case Command::swdConfigure:    return fits(out, 2) && swdConfigure(in, out);
        case Command::swdSequence:     return swdSequence(in, out);
        case Command::queueCommands:
        case Command::executeCommands: return execute(in, out);
        }
        return false;
    }

    static constexpr bool fits(Writer const& out,
                               std::size_t   bytes) {
        return out.room() >= bytes;
    }

    // DAP_ExecuteCommands, and a queued DAP_QueueCommands packet: 0x7F, the commands carried out, their responses
    // (spec 6, DAP_ExecuteCommands_gr). Up to the first that is not carried out.
    bool execute(Reader const& in,
                 Writer&       out) {
        if(!fits(out, 2)) { return false; }
        out.byte(static_cast<std::uint8_t>(Command::executeCommands));
        auto const countAt = out.size();
        out.byte(0);
        std::size_t  pos = 2;
        std::uint8_t done{};
        for(unsigned i = 0; i != in.u8(1); ++i) {
            auto const inner = Cmsis::measure(in.bytes.subspan(pos), PacketSize, true);
            if(inner.state != Cmsis::Length::State::complete) { break; }
            auto const before = out.size();
            if(!command(in.bytes.subspan(pos, inner.bytes), out)) {
                out.cut(before);
                break;
            }
            ++done;
            pos += inner.bytes;
        }
        out.put(countAt, done);
        return true;
    }

    // ---- the general commands
    bool info(Reader const& in,
              Writer&       out) {
        if(!fits(out, 4)) { return false; }
        out.byte(static_cast<std::uint8_t>(Command::info));
        auto const string = [&](std::string_view text) {
            // Len counts the terminator (spec 6, DAP_Info); what does not fit the packet is cut - one byte short of
            // it: a host asks DAP_Info before it knows the packet size and reads more (pyOCD 0.46: 512 bytes,
            // pyusb_v2_backend.py), and on USB only a short packet ends that read (no ZLP behind a full one)
            auto const most = std::min<std::size_t>(out.room() - 3, 254);
            text            = text.substr(0, most);
            out.byte(static_cast<std::uint8_t>(text.size() + 1));
            for(char const c : text) { out.byte(static_cast<std::uint8_t>(c)); }
            out.byte(0);
        };
        switch(in.u8(1)) {
        case Cmsis::Info::vendor:  string(Cmsis::vendor); break;
        case Cmsis::Info::product: string(Cmsis::product); break;
        case Cmsis::Info::serial:
            {
                auto const text = uc_log::probe::usb::serialText(platform_.serial());
                string(std::string_view{text.data(), text.size()});
            }
            break;
        case Cmsis::Info::protocolVersion: string(Cmsis::protocolVersion); break;
        case Cmsis::Info::firmwareVersion: string(std::string_view{platform_.build()}); break;
        case Cmsis::Info::capabilities:
            out.byte(1);
            out.byte(Cmsis::Info::swd | Cmsis::Info::atomic);
            break;
        case Cmsis::Info::packetCount:
            out.byte(1);
            out.byte(PacketCount);
            break;
        case Cmsis::Info::packetSize:
            out.byte(2);
            out.byte(static_cast<std::uint8_t>(PacketSize & 0xFFU));
            out.byte(static_cast<std::uint8_t>(PacketSize >> 8U));
            break;
        default: out.byte(0);   // "An unrecognized ID returns no value"
        }
        return true;
    }

    bool hostStatus(Reader const& in,
                    Writer&       out) {
        out.byte(static_cast<std::uint8_t>(Command::hostStatus));
        // no LED to show it on; a Type other than Connect and Running is refused (reference firmware)
        out.byte(in.u8(1) <= 1 ? Cmsis::ok : Cmsis::error);
        return true;
    }

    bool connect(Reader const& in,
                 Writer&       out) {
        out.byte(static_cast<std::uint8_t>(Command::connect));
        // 0 = the default port, which is SWD; JTAG (2) is not there (spec 6, DAP_Connect: 0 = failed)
        auto const port = in.u8(1);
        if(port > 1) {
            out.byte(0);
            return true;
        }
        if(!slot_) {
            slot_ = service_.connectGuest(Cmsis::sessionName, config_.phase);
            if(slot_) { applyClock(); }
        }
        out.byte(slot_ ? 1 : 0);
        return true;
    }

    void disconnect() {
        if(resetHeld_) {
            // nRESET let go with the pins (reference firmware: PORT_OFF), held with a session or before one
            service_.guestHoldReset(false, Cmsis::sessionName);
            resetHeld_ = false;
        }
        if(!slot_) { return; }
        service_.disconnectGuest();
        slot_.reset();
    }

    bool disconnected(Writer& out) {
        disconnect();
        out.byte(static_cast<std::uint8_t>(Command::disconnect));
        out.byte(Cmsis::ok);
        return true;
    }

    bool transferConfigure(Reader const& in,
                           Writer&       out) {
        config_.idleCycles = in.u8(1);
        config_.waitRetry  = in.u16(2);
        config_.matchRetry = in.u16(4);
        out.byte(static_cast<std::uint8_t>(Command::transferConfigure));
        out.byte(Cmsis::ok);
        return true;
    }

    bool delay(Reader const& in,
               Writer&       out) {
        // the time asked for, as far as the packet's deadline leaves it
        std::chrono::microseconds const asked{in.u16(1)};
        auto const                      now = platform_.now();
        auto const left = now < deadline_
                          ? std::chrono::duration_cast<std::chrono::microseconds>(deadline_ - now)
                          : std::chrono::microseconds{};
        platform_.wait(std::min(asked, left));
        out.byte(static_cast<std::uint8_t>(Command::delay));
        out.byte(Cmsis::ok);
        return true;
    }

    static bool resetTarget(Writer& out) {
        out.byte(static_cast<std::uint8_t>(Command::resetTarget));
        out.byte(Cmsis::ok);
        out.byte(0);   // no device specific reset sequence
        return true;
    }

    // ---- the pins and the clock
    // Bit 7 drives the target's reset line (the platform's holdReset: low, or not driven), with a session or before
    // DAP_Connect (reference firmware DAP_SWJ_Pins: whatever the port's state - a connect under reset asserts it
    // first). A flashing that holds the target ends when the line is taken (Service::endFlashingForLine): the line is
    // the lever on a target nothing else gets through to, a printer's flashing included - and where the pulse does not
    // reach the chip, the probe makes the flashing's own reset of it (Service::guestHoldReset). SWCLK and
    // SWDIO are the Phy's, not driven from here. What is read back is what is driven: the platform reads none of the
    // pins, so a Pin Wait has nothing to wait for and none is waited.
    bool swjPins(Reader const& in,
                 Writer&       out) {
        auto const output = in.u8(1);
        auto const select = in.u8(2);
        if((select & Cmsis::Pin::nReset) != 0) {
            bool const held = (output & Cmsis::Pin::nReset) == 0;
            if(held != resetHeld_) {
                if(held) { service_.endFlashingForLine(); }
                service_.guestHoldReset(held, Cmsis::sessionName);
                resetHeld_ = held;
            }
        }
        out.byte(static_cast<std::uint8_t>(Command::swjPins));
        out.byte(resetHeld_ ? 0U : Cmsis::Pin::nReset);
        return true;
    }

    bool swjClock(Reader const& in,
                  Writer&       out) {
        namespace si     = mp_units::si;
        auto const hertz = in.u32(1);
        out.byte(static_cast<std::uint8_t>(Command::swjClock));
        if(hertz == 0) {   // reference firmware: DAP_ERROR
            out.byte(Cmsis::error);
            return true;
        }
        // "maximum SWD/JTAG Clock" (spec 6): never above it, the platform's slowest at the least
        config_.clock = std::max<std::uint32_t>(hertz / 1000U, 1U) * si::kilo<si::hertz>;
        applyClock();
        out.byte(Cmsis::ok);
        return true;
    }

    // The clock asked for, once there is a session and no flashing holds the target (it is shared: Service.hpp).
    void applyClock() {
        if(!slot_ || !config_.clock || service_.flashing()) { return; }
        static_cast<void>(service_.guestClock(*config_.clock));
        config_.clock.reset();
    }

    // ---- the wire
    // The wire for one command: nullptr without a session, or while a flashing holds the target.
    Phy* wire() {
        if(!slot_) { return nullptr; }
        auto* const phy = service_.guestTurn();
        if(phy != nullptr) { applyClock(); }
        return phy;
    }

    // One transfer, tried again on WAIT (spec 6, DAP_TransferConfigure "WAIT Retry"), the idle cycles behind each try
    // ("extra idle cycles after each transfer"). Behind the packet's deadline nothing is begun: WAIT.
    Got exchange(Phy&           phy,
                 Request const& t) {
        namespace Swd = Kvasir::Swd;
        static constexpr std::array<std::uint32_t, 8> low{};
        Got                                           got{.value = Cmsis::Response::ackWait};
        for(unsigned attempt = 0; attempt <= config_.waitRetry; ++attempt) {
            if(late()) { return got; }
            Swd::Answer a{};
            if(!phy.transfer(std::span{&t, 1}, std::span{&a, 1})) {
                got.value = Cmsis::Response::
                  noAck;   // the Phy lost the line's answer: as if nobody answered
                return got;
            }
            if(config_.idleCycles != 0) { static_cast<void>(phy.drive(low, config_.idleCycles)); }
            if(a.ok()) {
                if(t.isRead() && !a.parityOk) {
                    got.value
                      = Cmsis::Response::protocolError;   // reference firmware: parity, bit 3 alone
                    return got;
                }
                got.value = Cmsis::Response::ackOk;
                got.data  = service_.guestWire().shown(t, a.data);
                got.dhcsr = service_.guestWire().took(t);
                return got;
            }
            if(a.is(Swd::Ack::fault)) { service_.guestWire().faulted = true; }
            got.value = static_cast<std::uint8_t>(a.ack & 0x7U);
            if(!a.is(Swd::Ack::wait)) { return got; }
        }
        return got;
    }

    // A value fetched for a read that read DHCSR: its reset bit as the sessions share it. `seen`: the host gets it (a
    // value match compares it only - the bit stays for the host's next read unless its mask looks at the bit).
    std::uint32_t delivered(Got const&                  got,
                            std::optional<std::uint8_t> dhcsr,
                            bool                        seen = true) {
        return dhcsr ? service_.guestDhcsr(*dhcsr, got.data, seen) : got.data;
    }

    static constexpr Request requestOf(std::uint8_t dap) {
        return Request{.request = Kvasir::Swd::request((dap & Cmsis::Request::apNdp) != 0
                                                         ? Kvasir::Swd::Port::access
                                                         : Kvasir::Swd::Port::debug,
                                                       (dap & Cmsis::Request::read) != 0,
                                                       static_cast<std::uint8_t>(dap & 0xCU)),
                       .data    = 0};
    }

    // DAP_Transfer (spec 6; how posted reads, a match and a failure go: reference firmware DAP_SWD_Transfer).
    bool transfer(Reader const& in,
                  Writer&       out) {
        auto const count = in.u8(2);
        // the longest response: a word for every read without a match
        std::size_t reads{};
        for(std::size_t pos = 3, i = 0; i != count; ++i) {
            auto const r    = in.u8(pos++);
            bool const read = (r & Cmsis::Request::read) != 0;
            if(read && (r & Cmsis::Request::matchValue) == 0) { ++reads; }
            if(!read || (r & Cmsis::Request::matchValue) != 0) { pos += 4; }
        }
        if(!fits(out, 3 + (4 * reads))) { return false; }
        out.byte(static_cast<std::uint8_t>(Command::transfer));
        out.byte(0);
        out.byte(0);
        Phy* const phy = wire();
        if(phy == nullptr) {
            // no port (reference firmware: count 0, response 0); a flashing's target: busy, WAIT
            out.put(2, slot_ ? Cmsis::Response::ackWait : 0U);
            return true;
        }
        std::uint8_t                value{Cmsis::Response::ackOk};
        std::uint8_t                done{};
        bool                        posted{};        // an AP read's value is still in the port
        std::optional<std::uint8_t> postedDhcsr{};   // ... of a core's DHCSR: which
        bool                        checkWrite{};
        std::size_t                 pos = 3;
        for(unsigned i = 0; i != count; ++i) {
            auto const dap  = in.u8(pos++);
            Request    t    = requestOf(dap);
            bool const ap   = (dap & Cmsis::Request::apNdp) != 0;
            bool const read = (dap & Cmsis::Request::read) != 0;
            if(read) {
                bool const match = (dap & Cmsis::Request::matchValue) != 0;
                if(posted) {
                    // the value in the port: with the next AP read, which posts that one, or by RDBUFF
                    bool const chain = ap && !match;
                    auto const got
                      = exchange(*phy, chain ? t : Request{.request = rdbuff, .data = 0});
                    value = got.value;
                    if(value != Cmsis::Response::ackOk) { break; }
                    out.word(delivered(got, postedDhcsr));
                    posted      = chain;
                    postedDhcsr = chain ? got.dhcsr : std::nullopt;
                }
                if(match) {
                    auto const wanted = in.u32(pos);
                    pos += 4;
                    std::optional<std::uint8_t> dhcsr{};
                    if(ap) {
                        auto const got
                          = exchange(*phy, t);   // posted: its value with the first read below
                        value = got.value;
                        if(value != Cmsis::Response::ackOk) { break; }
                        dhcsr = got.dhcsr;
                    }
                    // "the Register is read again until its value matches or the Match Retry count exceeds" (spec 6,
                    // DAP_TransferConfigure); an AP's reads each fetch the one before and post one more
                    std::uint32_t seen{};
                    for(unsigned retry = 0;; ++retry) {
                        auto const got = exchange(*phy, t);
                        value          = got.value;
                        if(value != Cmsis::Response::ackOk) { break; }
                        seen
                          = delivered(got,
                                      ap ? dhcsr : got.dhcsr,
                                      (config_.matchMask & Kvasir::Swd::Scs::Dhcsr::sResetSt) != 0);
                        dhcsr = got.dhcsr;
                        if((seen & config_.matchMask) == wanted || retry >= config_.matchRetry) {
                            break;
                        }
                    }
                    if(ap && dhcsr && value == Cmsis::Response::ackOk) {
                        // the read posted last is of DHCSR and cleared its reset bit: what it showed is kept for the
                        // host's next read of it, and told to the other sessions
                        auto const got = exchange(*phy, Request{.request = rdbuff, .data = 0});
                        if(got.value == Cmsis::Response::ackOk) {
                            static_cast<void>(service_.guestDhcsr(*dhcsr, got.data, false));
                        }
                    }
                    if(value == Cmsis::Response::ackOk && (seen & config_.matchMask) != wanted) {
                        value |= Cmsis::Response::mismatch;
                    }
                    if(value != Cmsis::Response::ackOk) { break; }
                } else if(ap) {
                    if(!posted) {
                        auto const got = exchange(*phy, t);
                        value          = got.value;
                        if(value != Cmsis::Response::ackOk) { break; }
                        posted      = true;
                        postedDhcsr = got.dhcsr;
                    }
                } else {
                    auto const got = exchange(*phy, t);
                    value          = got.value;
                    if(value != Cmsis::Response::ackOk) { break; }
                    out.word(got.data);
                }
                checkWrite = false;
            } else {
                if(posted) {
                    auto const got = exchange(*phy, Request{.request = rdbuff, .data = 0});
                    value          = got.value;
                    if(value != Cmsis::Response::ackOk) { break; }
                    out.word(delivered(got, postedDhcsr));
                    posted = false;
                }
                auto const data = in.u32(pos);
                pos += 4;
                if((dap & Cmsis::Request::matchMask) != 0) {
                    config_.matchMask
                      = data;   // no transfer (spec 6: "Write Match Mask (instead of Register)")
                } else {
                    t.data         = data;
                    auto const got = exchange(*phy, t);
                    value          = got.value;
                    if(value != Cmsis::Response::ackOk) { break; }
                    checkWrite = true;
                }
            }
            ++done;
        }
        if(value == Cmsis::Response::ackOk) {
            if(posted) {
                auto const got = exchange(*phy, Request{.request = rdbuff, .data = 0});
                value          = got.value;
                if(value == Cmsis::Response::ackOk) { out.word(delivered(got, postedDhcsr)); }
            } else if(checkWrite) {
                value = exchange(*phy, Request{.request = rdbuff, .data = 0}).value;
            }
        }
        out.put(1, done);
        out.put(2, value);
        return true;
    }

    // DAP_TransferBlock (spec 6; reference firmware DAP_SWD_TransferBlock): one register, its reads posted.
    bool transferBlock(Reader const& in,
                       Writer&       out) {
        auto const count = in.u16(2);
        auto const dap   = in.u8(4);
        bool const read  = (dap & Cmsis::Request::read) != 0;
        if(!fits(out, 4 + (read ? 4U * count : 0U))) { return false; }
        out.byte(static_cast<std::uint8_t>(Command::transferBlock));
        out.byte(0);
        out.byte(0);
        out.byte(0);
        Phy* const phy = wire();
        if(phy == nullptr) {
            out.put(3, slot_ ? Cmsis::Response::ackWait : 0U);
            return true;
        }
        if(count == 0) { return true; }   // reference firmware: count 0, response 0
        Request const t     = requestOf(dap);
        bool const    ap    = (dap & Cmsis::Request::apNdp) != 0;
        std::uint8_t  value = Cmsis::Response::ackOk;
        std::uint16_t done{};
        if(read) {
            std::optional<std::uint8_t> dhcsr{};
            if(ap) {
                auto const got = exchange(*phy, t);
                value          = got.value;
                dhcsr          = got.dhcsr;
            }
            for(unsigned i = 0; i != count && value == Cmsis::Response::ackOk; ++i) {
                bool const last = i + 1 == count;
                auto const got
                  = exchange(*phy, last && ap ? Request{.request = rdbuff, .data = 0} : t);
                value = got.value;
                if(value != Cmsis::Response::ackOk) { break; }
                out.word(delivered(got, ap ? dhcsr : got.dhcsr));
                dhcsr = got.dhcsr;
                ++done;
            }
        } else {
            for(unsigned i = 0; i != count; ++i) {
                Request w{t};
                w.data         = in.u32(5 + (4 * std::size_t{i}));
                auto const got = exchange(*phy, w);
                value          = got.value;
                if(value != Cmsis::Response::ackOk) { break; }
                ++done;
            }
            if(value == Cmsis::Response::ackOk) {
                value = exchange(*phy, Request{.request = rdbuff, .data = 0})
                          .value;   // the last write checked
            }
        }
        out.put(1, static_cast<std::uint8_t>(done & 0xFFU));
        out.put(2, static_cast<std::uint8_t>(done >> 8U));
        out.put(3, value);
        return true;
    }

    // DAP_WriteABORT: DP ABORT, the DAP index ignored (SWD). Not acknowledged OK: DAP_ERROR.
    bool writeAbort(Reader const& in,
                    Writer&       out) {
        out.byte(static_cast<std::uint8_t>(Command::writeAbort));
        Phy* const phy = wire();
        if(phy == nullptr) {
            out.byte(Cmsis::error);
            return true;
        }
        Request const t{
          .request = Kvasir::Swd::request(Kvasir::Swd::Port::debug, false, Kvasir::Swd::Dp::abort),
          .data    = in.u32(2)};
        out.byte(exchange(*phy, t).value == Cmsis::Response::ackOk ? Cmsis::ok : Cmsis::error);
        return true;
    }

    // Bits as words, bit 0 of the first word first (Phy::drive).
    template<std::size_t Words>
    struct Bits {
        std::array<std::uint32_t, Words> words{};
        std::size_t                      count{};
        unsigned                         ones{};   // the run of ones at the end
        bool                             lineReset{};

        constexpr void add(bool level) {
            if(level) { words[count / 32U] |= 1U << (count % 32U); }
            ++count;
            // 50 cycles high: a line reset once idle cycles follow (B4.3.3) - the Phy's own padding is low
            ones      = level ? ones + 1U : 0U;
            lineReset = lineReset || ones >= Kvasir::Swd::Sequence::lineResetOnes - 1U;
        }
    };

    // DAP_SWJ_Sequence: 1..256 bits (0 = 256) on SWDIO, bit 0 first (spec 6). The Phy may let idle cycles follow, which
    // every sequence of a connection ends with or allows (line reset, JTAG-to-SWD, dormant ones: B4.3.3, B5.3).
    bool swjSequence(Reader const& in,
                     Writer&       out) {
        out.byte(static_cast<std::uint8_t>(Command::swjSequence));
        Phy* const phy = wire();
        if(phy == nullptr) {
            out.byte(Cmsis::error);
            return true;
        }
        std::size_t const n = in.u8(1) == 0 ? 256U : in.u8(1);
        Bits<8>           bits{};
        for(std::size_t i = 0; i != n; ++i) {
            bits.add(((in.u8(2 + (i / 8U)) >> (i % 8U)) & 1U) != 0);
        }
        bool const driven
          = phy->drive(std::span<std::uint32_t const>{bits.words}, bits.count).has_value();
        if(bits.lineReset) { service_.guestWire().lineReset(); }
        out.byte(driven ? Cmsis::ok : Cmsis::error);
        return true;
    }

    // DAP_SWD_Configure: one turnaround cycle (the Phy's); the data phase on WAIT/FAULT as the Phy can (spec 6: bit 2
    // set = "Always generate Data Phase", clear = not on WAIT/FAULT). Anything else: DAP_ERROR, nothing changed.
    bool swdConfigure(Reader const& in,
                      Writer&       out) {
        auto const configuration = in.u8(1);
        out.byte(static_cast<std::uint8_t>(Command::swdConfigure));
        bool const always = (configuration & 0x04U) != 0;
        if((configuration & 0x03U) != 0 || (configuration & ~0x07U) != 0
           || (!always && !Guest::guestDataPhase))
        {
            out.byte(Cmsis::error);
            return true;
        }
        config_.phase = always ? Kvasir::Swd::DataPhase::always : Kvasir::Swd::DataPhase::afterOk;
        if(slot_) { service_.guestWire().phase = config_.phase; }
        out.byte(Cmsis::ok);
        return true;
    }

    // DAP_SWD_Sequence: output pieces are driven; an input piece only as the middle of a TARGETSEL write - out 8 (the
    // request), in 5 (turnaround, ACK, turnaround), out 33 (data, parity) - which is a write transfer to DP 0xC with
    // its data phase clocked whatever the line said (B4.3.4: the target does not drive the response of TARGETSEL, and
    // "the target response must be ignored"). The data's parity is the Phy's. What is captured of the 5 cycles: the
    // ACK as it came, and the turnaround cycles as the line's pull-up holds them (B4.3.2). Any other input: DAP_ERROR.
    struct Piece {
        std::size_t data{};   // where its output bits are
        std::size_t next{};   // where the piece behind it begins
        unsigned    cycles{};
        bool        input{};
    };

    static constexpr Piece pieceAt(Reader const& in,
                                   std::size_t   pos) {
        auto const     info = in.u8(pos);
        unsigned const cycles
          = (info & Cmsis::Sequence::cycles) == 0 ? 64U : (info & Cmsis::Sequence::cycles);
        bool const input = (info & Cmsis::Sequence::input) != 0;
        return Piece{.data   = pos + 1,
                     .next   = pos + 1 + (input ? 0U : (cycles + 7U) / 8U),
                     .cycles = cycles,
                     .input  = input};
    }

    bool swdSequence(Reader const& in,
                     Writer&       out) {
        auto const  count = in.u8(1);
        std::size_t inputBytes{};
        std::size_t outputBits{};
        for(std::size_t pos = 2, i = 0; i != count; ++i) {
            auto const p = pieceAt(in, pos);
            if(p.input) {
                inputBytes += (p.cycles + 7U) / 8U;
            } else {
                outputBits += p.cycles;
            }
            pos = p.next;
        }
        if(!fits(out, 2 + inputBytes)) { return false; }
        out.byte(static_cast<std::uint8_t>(Command::swdSequence));
        out.byte(Cmsis::ok);
        Phy* const phy = outputBits <= Cmsis::sequenceBits ? wire() : nullptr;
        if(phy == nullptr) {
            out.put(1, Cmsis::error);
            return true;
        }
        bits_            = {};
        auto const flush = [&] {
            bool const driven
              = bits_.count == 0
             || phy->drive(std::span<std::uint32_t const>{bits_.words}, bits_.count).has_value();
            if(bits_.lineReset) { service_.guestWire().lineReset(); }
            bits_ = {};
            return driven;
        };
        bool        ok  = true;
        std::size_t pos = 2;
        for(std::size_t i = 0; i != count && ok; ++i) {
            auto const p = pieceAt(in, pos);
            if(i + 2 < count && !p.input && p.cycles == 8) {
                auto const turn = pieceAt(in, p.next);
                auto const data = pieceAt(in, turn.next);
                if(turn.input && turn.cycles == 5 && !data.input && data.cycles == 33) {
                    ok  = flush() && targetSelect(*phy, in.u8(p.data), in.u32(data.data), out);
                    pos = data.next;
                    i += 2;
                    continue;
                }
            }
            if(p.input) {
                ok = false;
                break;
            }
            for(std::size_t b = 0; b != p.cycles; ++b) {
                bits_.add(((in.u8(p.data + (b / 8U)) >> (b % 8U)) & 1U) != 0);
            }
            pos = p.next;
        }
        ok = ok && flush();
        if(!ok) {
            out.cut(1);
            out.byte(Cmsis::error);
        }
        return true;
    }

    // The TARGETSEL write of a multidrop selection, its 5 captured cycles into `out`.
    bool targetSelect(Phy&          phy,
                      std::uint8_t  request,
                      std::uint32_t data,
                      Writer&       out) {
        namespace Swd = Kvasir::Swd;
        Swd::Transfer const t{.request = request, .data = data};
        Swd::Answer         a{};
        bool                done{};
        if constexpr(Swd::DataPhasePhy<Phy>) {
            // the data phase whatever the ACK: as with overrun detection on
            auto const phase = phy.dataPhase();
            static_cast<void>(phy.dataPhase(Swd::DataPhase::always));
            done = phy.transfer(std::span{&t, 1}, std::span{&a, 1}).has_value();
            static_cast<void>(phy.dataPhase(phase));
        } else {
            done = phy.transfer(std::span{&t, 1}, std::span{&a, 1}).has_value();
        }
        if(!done) { return false; }
        out.byte(static_cast<std::uint8_t>(1U | ((a.ack & 0x7U) << 1U) | (1U << 4U)));
        return true;
    }

    Guest&                      service_;
    Pf&                         platform_;
    std::optional<std::uint8_t> slot_{};
    Config                      config_{};
    bool                        resetHeld_{};
    ProbeTime                   deadline_{};
    // a DAP_SWD_Sequence's output, driven in one call (a Phy may let idle cycles follow each): every bit a 64-byte
    // packet holds, whatever the packet size - a longer one is DAP_ERROR (Cmsis::sequenceBits)
    Bits<(Cmsis::sequenceBits + 31U) / 32U> bits_{};
};

}   // namespace KvasirProbe
