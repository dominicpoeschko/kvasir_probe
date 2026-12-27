#pragma once
// A probe's client on USB: the transport's side of both Bridges (Bridge.hpp) for the one session the probe's USB
// device (UsbDevice.hpp) carries, as a service of the network core's loop (Kvasir::Net::ServiceGroup: `service(tick)`
// once a pass), beside the TCP ports' TcpChannels. uc_log/probe/Usb.hpp has the session as the host sees it.
//
// A USB session is a client like a network one: it takes a slot of the control Bridge and a slot of the stream Bridge
// - the first free ones from the top, where TcpChannels takes from the bottom - and the Probe gives it a session of
// its Limit::sessions as it gives one to a connection. The slots are shared: Bridge::free() says who has one, and
// a USB client and the network ones together are never more than the Bridges have.
//
// Its life:
//   - The host's Request::open begins it: both interfaces began anew in the interrupt (UsbDevice.hpp), and here
//     both slots are taken as soon as both are free - within `openWait`, or the session is refused: both interfaces
//     halted, the host's transfers end with a STALL.
//   - The host ends it (Request::close, a bus reset, a new configuration, a suspend - the cable out, a new open):
//     both slots closed at once, what is left for it thrown away.
//   - The probe ends it (Bridge::shouldClose on either channel: a preamble of another schema, a frame that is none):
//     both slots closed, and the interfaces halted once what was written for the host has gone out, or after
//     `closeGrace` - a host that does not read does not keep the endpoints.
//   - A host that stops reading answers: nothing of the control channel's IN side leaves for `silence` while bytes
//     wait there - the session ends as one the probe ended. A zero-length packet alone with the controller is no
//     answer: it ends a transfer the host may have taken whole without it. A stream that is not read is the host's to
//     choose (it acknowledges what it read), and is not looked at.
//   - A host that is gone without a word (its program killed, the cable still in): no Request::alive for
//     Usb::aliveLost - the session ends the same way.
// None of it blocks: a pass moves what the rings and pipes take and returns; the network's clients and the probe's
// core never wait for the bus.
//
// A frame's bytes move as the endpoints give them, any number to a pass: Bridge's pipes are byte streams, and the
// Probe frames them (Wire.hpp), so a frame across many packets, or a transfer that ends inside one, is the Probe's
// as it is from TCP. What is written to the host ends its transfer (SimpleBulk flush: a short packet, a zero-length
// one after a full one) whenever the Bridge has nothing more for it, so the host's reads return with what there is.
//
// The DAP interface (UsbDevice.hpp Dap) is a client of its own, beside the session: a debugger on the PC that claims
// it and says nothing else (no open, no alive, no close, no SET_INTERFACE). Its channel takes a control slot - the
// first free from the top, like the session's - when the host's first bytes are there, the route Cmsis::usbRoute in
// front of them (CmsisDap.hpp, Probe.hpp), and keeps it until the device's state is taken away (a bus reset, a
// SET_CONFIGURATION, a suspend: Session::restarts()) - a debugger that sits at a breakpoint for an hour still has its
// processor's state behind it, and one that was killed holds the probe's recovery of a stuck target no longer than
// Service::guestIdle. The probe never halts the interface and never restarts its toggles; what the Probe
// writes for it are responses behind a TCP header each, sent here as one packet each, no zero-length packet behind a
// full one (shortMessages): the host reads one packet per response. A slot the Probe refuses (no free one there) is
// given back, and the host's next bytes try again - what it sent with the refused one is lost.
//
// Whether a client is served over USB (serving()) is a question of the probe's health: a network that is silent for
// minutes restarts the probe, the last resort for a stack or a chip that hears nothing any more, but not under a client
// that needs no network. A session says so by itself (it ends when its host is not heard). An open DAP channel does
// not: a killed debugger leaves it as one that waits at a breakpoint does, so a debugger counts for `dapServed` behind
// its last bytes. Servers that poll their target (OpenOCD does several times a second) are always heard.
//
// Every look at a ring is made with the device's interrupt masked and the session's number checked in the same
// breath: a Request::open between two passes restarts the rings, and nothing of the session before reaches it.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Util/attributes.hpp>
#include <kvasir_probe/core/CmsisDap.hpp>
#include <kvasir_probe/core/UsbDevice.hpp>
#include <optional>
#include <span>
#include <type_traits>

namespace KvasirProbe {

/// What a UsbChannels counts, for the probe's own log.
struct UsbChannelCounts {
    std::uint32_t opened{};
    std::uint32_t endedByHost{};
    std::uint32_t endedByProbe{};
    std::uint32_t refused{};   // no slot within openWait
    std::uint32_t silent{};    // the host did not read its answers for `silence`
    std::uint32_t unheard{};   // no Request::alive from the host for Usb::aliveLost
    std::uint32_t unread{};    // the probe's close: halted before what was written had gone out
    // the DAP interface's channel: slots taken, given back (the device restarted, or the Probe refused it)
    std::uint32_t dapOpened{};
    std::uint32_t dapEnded{};
    // bytes of the control channel, every session together: from the host to the probe, and back
    std::uint64_t controlIn{};
    std::uint64_t controlOut{};

    /// The sessions' events only: the bytes move with every request, a change of them alone is nothing to tell.
    constexpr bool operator==(UsbChannelCounts const& other) const {
        return opened == other.opened && endedByHost == other.endedByHost
            && endedByProbe == other.endedByProbe && refused == other.refused
            && silent == other.silent && unheard == other.unheard && unread == other.unread
            && dapOpened == other.dapOpened && dapEnded == other.dapEnded;
    }
};

/// `UsbDevice`: the probe's device (Usb::Device). `ControlBridge`, `StreamBridge`: the Bridges of the two kinds of
/// channel. `Clock`: the stack's clock (the tick's `now` is its time_point).
template<typename UsbDevice, typename ControlBridge, typename StreamBridge, typename Clock>
class UsbChannels {
public:
    /// How long a session that began may wait for a slot of each kind.
    static constexpr std::chrono::seconds openWait{1};
    /// How long what the probe wrote before its close may take to leave.
    static constexpr std::chrono::seconds closeGrace{2};
    /// How long the control channel's answers may wait unread before the session ends.
    static constexpr std::chrono::seconds silence{10};
    /// How long the host may say nothing (Request::alive) before the session ends.
    static constexpr std::chrono::seconds unheardFor{Usb::Ids::aliveLost};
    /// How long behind its last bytes a debugger on the DAP interface counts as served: somebody at a breakpoint.
    static constexpr std::chrono::hours dapServed{1};

    UsbChannels(ControlBridge& control,
                StreamBridge&  stream)
      : control_{control}
      , stream_{stream}
      , session_{Session::begun()} {}

    UsbChannels(UsbChannels const&)            = delete;
    UsbChannels& operator=(UsbChannels const&) = delete;

    template<typename TickT>
    void service(TickT const& tick) {
        serve(tick.now);
    }

    /// Whether a USB session holds slots now.
    [[nodiscard]] bool open() const { return phase_ == Phase::open; }

    /// Whether the DAP interface's channel holds a control slot now.
    [[nodiscard]] bool dapOpen() const { return dap_.open; }

    /// Whether a client is served over USB at `now`, the time of the last pass (the header comment).
    [[nodiscard]] bool serving(typename Clock::time_point now) const {
        return open() || (dap_.open && now - dap_.heardAt < dapServed);
    }

    [[nodiscard]] UsbChannelCounts const& counts() const { return counts_; }

private:
    using TimePoint = typename Clock::time_point;
    using Session   = typename UsbDevice::template Function<Usb::sessionFunction>;
    using Control   = typename UsbDevice::template Function<Usb::controlFunction>;
    using Stream    = typename UsbDevice::template Function<Usb::streamFunction>;
    using Dap       = typename UsbDevice::template Function<Usb::dapFunction>;

    // What waits for the host on an IN endpoint: in the ring, taken out of it, the bytes with the controller, and
    // whether a packet is with it at all. Any change is the host reading (or more written); none for `silence` while
    // bytes wait is a host that does not read. A host that reads one of two armed packets and then stops changes
    // nothing here - libusb reads whole transfers, so a reading host takes both. A zero-length packet alone with the
    // controller is no byte waiting: a host whose transfer ended full has all of it (USB 2.0 5.8.3: a transfer is
    // complete when it moved what the host asked for) and need not come back for the end.
    struct Waiting {
        std::uint32_t queued{};
        std::uint32_t held{};
        std::uint32_t armedBytes{};
        bool          armed{};

        template<typename Diagnostics>
        static constexpr Waiting of(Diagnostics const& d) {
            return Waiting{.queued     = d.queuedBytes,
                           .held       = d.heldBytes,
                           .armedBytes = d.armedBytes,
                           .armed      = d.armed};
        }

        [[nodiscard]] constexpr bool none() const {
            return queued == 0 && held == 0 && armedBytes == 0;
        }

        constexpr bool operator==(Waiting const&) const = default;
    };

    enum class Phase : std::uint8_t {
        idle,   // no session, or one that was refused or ended by the probe: its endpoints halted
        waiting,   // begun, waiting for slots
        open,      // both slots held
        ending,    // the probe ended it: waiting for what was written to leave, then halted
    };

    // The session's channels, then the DAP interface's: a pass of each.
    // (KVASIR_HOT_FUNC, and never inlined into the loop that calls it: from flash, how fast a flashing's bytes come in
    // depended on where the linker had put this path, kvasir/Devices/USB/Hot.hpp; what a session does once stays out of
    // line)
    [[KVASIR_HOT_FUNC,
      gnu::noinline]] void
    serve(TimePoint now) {
        serveSession(now);
        serveDap(now);
    }

    [[KVASIR_HOT_FUNC]] void serveSession(TimePoint now) {
        // Every turn, without a session too: a stop's flush and the re-arm of an OUT endpoint paused on a full queue
        // happen on the reading side (BulkOutEndpoint::service). Done here, the OUT a session before left full is
        // armed again right behind the host's SET_INTERFACE, frames before its open and its first write - an arm
        // that met that write would lose it (kvasir-chip-rp/usb.md).
        static_cast<void>(Control::getRecvBuffer().size());
        static_cast<void>(Stream::getRecvBuffer().size());
        auto const begun = Session::begun();
        if(begun != session_) {
            // a new open: the session before (if any) ended with it
            if(phase_ == Phase::open) {
                ++counts_.endedByHost;
                closeSlots();
            }
            session_ = begun;
            phase_   = Phase::waiting;
            until_   = now + openWait;
        } else if(phase_ != Phase::idle && Session::ended() == session_) {
            if(phase_ == Phase::open) {
                ++counts_.endedByHost;
                closeSlots();
            }
            phase_ = Phase::idle;
            return;
        }
        switch(phase_) {
        case Phase::idle:    return;
        case Phase::waiting: take(now); return;
        case Phase::open:    move(now); return;
        case Phase::ending:  finish(now); return;
        }
    }

    [[gnu::cold,
      gnu::noinline]] void
    take(TimePoint now) {
        auto const c = freeSlot(control_);
        auto const s = freeSlot(stream_);
        if(c && s) {
            controlSlot_ = *c;
            streamSlot_  = *s;
            control_.opened(controlSlot_);
            stream_.opened(streamSlot_);
            phase_       = Phase::open;
            lastWaiting_ = {};
            quietSince_  = now;
            heard_       = Session::heard();
            heardAt_     = now;
            ++counts_.opened;
            return;
        }
        if(now < until_) { return; }
        ++counts_.refused;
        halt();
        phase_ = Phase::idle;
    }

    template<typename BridgeT>
    static std::optional<std::size_t> freeSlot(BridgeT& bridge) {
        for(std::size_t i = BridgeT::slots; i != 0; --i) {
            if(bridge.free(i - 1)) { return i - 1; }
        }
        return std::nullopt;
    }

    // Whatever each side takes, both ways, on both channels; the probe's close or the host's silence after it.
    [[KVASIR_HOT_FUNC]] void move(TimePoint now) {
        if(!pass<Control>(control_, controlSlot_) || !pass<Stream>(stream_, streamSlot_)) {
            return;   // a new open came between: the next pass begins it
        }
        if(control_.shouldClose(controlSlot_) || stream_.shouldClose(streamSlot_)
           || unsent_.over(control_.wantsClose(controlSlot_) || stream_.wantsClose(streamSlot_),
                           now,
                           closeGrace))
        {
            ++counts_.endedByProbe;
            closeSlots();
            phase_ = Phase::ending;
            until_ = now + closeGrace;
            finish(now);
            return;
        }
        if(auto const heard = Session::heard(); heard != heard_) {
            heard_   = heard;
            heardAt_ = now;
        } else if(now - heardAt_ >= unheardFor) {
            ++counts_.unheard;
            endSilently();
            return;
        }
        auto const waiting
          = Waiting::of(UsbDevice::withIsrMasked([] { return Control::sendDiagnostics(); }));
        if(waiting.none() || waiting != lastWaiting_) {
            lastWaiting_ = waiting;
            quietSince_  = now;
            return;
        }
        if(now - quietSince_ < silence) { return; }
        ++counts_.silent;
        endSilently();
    }

    // The host is not there for the session any more: its slots given back, its endpoints halted at once - nothing
    // that waits for it would leave.
    [[gnu::cold,
      gnu::noinline]] void
    endSilently() {
        closeSlots();
        halt();
        phase_ = Phase::idle;
    }

    // One channel's bytes; false: the session is not the one this pass began with.
    template<typename Endpoint,
             typename BridgeT>
    [[KVASIR_HOT_FUNC]] bool pass(BridgeT&    bridge,
                                  std::size_t slot) {
        constexpr bool control = std::is_same_v<Endpoint, Control>;
        return UsbDevice::withIsrMasked([&] {
            if(Session::begun() != session_) { return false; }
            auto& received = Endpoint::getRecvBuffer();
            for(auto into = bridge.receiveInto(slot); !into.empty();
                into      = bridge.receiveInto(slot))
            {
                auto const n = std::min(into.size(), received.size());
                if(n == 0) { break; }
                auto piece = into.first(n);
                if(!received.popInto(piece)) { break; }
                bridge.received(slot, n);
                if constexpr(control) { counts_.controlIn += n; }
            }
            bool wrote{};
            for(auto pending = bridge.pending(slot); !pending.empty();
                pending      = bridge.pending(slot))
            {
                auto const n = Endpoint::write(pending);
                if(n == 0) { break; }
                auto const now = Waiting::of(Endpoint::sendDiagnostics());
                bridge.sent(slot, n, now.queued + now.held + now.armedBytes);
                if constexpr(control) { counts_.controlOut += n; }
                wrote = true;
            }
            // all of it is in the ring: the host's transfer ends behind it (more follows a ring that is full)
            if(wrote && bridge.pending(slot).empty()) { Endpoint::flush(); }
            // what the host has not read yet: in the ring, taken out of it, with the controller
            auto const waiting = Waiting::of(Endpoint::sendDiagnostics());
            bridge.holding(slot, waiting.queued + waiting.held + waiting.armedBytes);
            return true;
        });
    }

    // The probe ended the session: the endpoints halted once the host has read what was written for it.
    [[gnu::cold,
      gnu::noinline]] void
    finish(TimePoint now) {
        // a zero-length packet alone is no byte left: see Waiting
        auto const left = [] {
            return !Waiting::of(Control::sendDiagnostics()).none()
                || !Waiting::of(Stream::sendDiagnostics()).none();
        };
        bool const pending = UsbDevice::withIsrMasked(left);
        if(pending && now < until_) { return; }
        if(pending) { ++counts_.unread; }
        halt();
        phase_ = Phase::idle;
    }

    void closeSlots() {
        control_.closed(controlSlot_);
        stream_.closed(streamSlot_);
    }

    // Only for the session this pass serves: a halt of the one after it would end it before it began.
    void halt() const {
        UsbDevice::withIsrMasked([this] {
            if(Session::begun() != session_ || Session::ended() == session_) { return; }
            Control::halt();
            Stream::halt();
        });
    }

    // ---- the DAP interface's channel
    // The response being taken out of the pipe: its header, then its bytes - sent as one packet once all are here.
    struct DapChannel {
        bool                                           open{};
        std::size_t                                    slot{};
        std::uint32_t                                  restarts{};
        TimePoint                                      heardAt{};   // the host's last bytes
        std::array<std::byte, Cmsis::Tcp::headerBytes> header{};
        std::size_t                                    headerHave{};
        std::array<std::byte, Usb::Ids::packetSize>    response{};
        std::size_t                                    want{};
        std::size_t                                    have{};
    };

    [[KVASIR_HOT_FUNC]] void serveDap(TimePoint now) {
        // the OUT side's flush and re-arm (as for the others); the reading side's look, unmasked as theirs
        bool const nothing  = Dap::getRecvBuffer().empty();
        auto const restarts = Session::restarts();
        if(dap_.open && (restarts != dap_.restarts || control_.shouldClose(dap_.slot))) {
            control_.closed(dap_.slot);
            ++counts_.dapEnded;
            dap_ = DapChannel{};
        }
        if(!dap_.open) {
            if(nothing) { return; }
            auto const slot = freeSlot(control_);
            if(!slot) { return; }   // the host's bytes wait in the endpoint, NAKed, for a slot
            // the route before the slot is opened: the Probe sees the slot's first byte with its beginning
            auto const& route = Cmsis::routeBytes<Cmsis::usbRoute>;
            auto const  into  = control_.receiveInto(*slot);
            if(into.size() < route.size()) { return; }   // cannot be: the slot's pipe is empty
            std::ranges::copy(route, into.begin());
            control_.received(*slot, route.size());
            control_.opened(*slot, true);
            dap_.open     = true;
            dap_.slot     = *slot;
            dap_.restarts = restarts;
            dap_.heardAt  = now;
            ++counts_.dapOpened;
        }
        UsbDevice::withIsrMasked([this, now] {
            auto& received = Dap::getRecvBuffer();
            for(auto into = control_.receiveInto(dap_.slot); !into.empty();
                into      = control_.receiveInto(dap_.slot))
            {
                auto const n = std::min(into.size(), received.size());
                if(n == 0) { break; }
                auto piece = into.first(n);
                if(!received.popInto(piece)) { break; }
                control_.received(dap_.slot, n);
                dap_.heardAt = now;
            }
            while(takeResponse()) {
                if(!Dap::send(std::span<std::byte const>{dap_.response}.first(dap_.want))) {
                    break;
                }
                dap_.headerHave = 0;
                dap_.have       = 0;
                dap_.want       = 0;
            }
            control_.holding(dap_.slot, dapHeld());
        });
    }

    // What of the responses the channel holds: being taken out of the pipe, and with the endpoint.
    [[nodiscard]] std::uint32_t dapHeld() const {
        auto const waiting = Waiting::of(Dap::sendDiagnostics());
        return static_cast<std::uint32_t>(dap_.headerHave + dap_.have) + waiting.queued
             + waiting.held + waiting.armedBytes;
    }

    // As much of the next response out of the pipe as is there: true once all of it is.
    bool takeResponse() {
        while(true) {
            bool const headed = dap_.headerHave == dap_.header.size();
            if(headed && dap_.have == dap_.want) { return true; }
            auto const pending = control_.pending(dap_.slot);
            if(pending.empty()) { return false; }
            std::size_t n{};
            if(!headed) {
                n = std::min(pending.size(), dap_.header.size() - dap_.headerHave);
                std::ranges::copy(pending.first(n),
                                  dap_.header.begin()
                                    + static_cast<std::ptrdiff_t>(dap_.headerHave));
                dap_.headerHave += n;
                if(dap_.headerHave == dap_.header.size()) {
                    // the Probe's own header: a response of the 64-byte processor, never longer
                    auto const header = Cmsis::Tcp::header(dap_.header);
                    dap_.want
                      = header ? std::min<std::size_t>(header->length, dap_.response.size()) : 0;
                }
            } else {
                n = std::min(pending.size(), dap_.want - dap_.have);
                std::ranges::copy(pending.first(n),
                                  dap_.response.begin() + static_cast<std::ptrdiff_t>(dap_.have));
                dap_.have += n;
            }
            control_.sent(dap_.slot, n, dapHeld());
        }
    }

    ControlBridge&        control_;
    StreamBridge&         stream_;
    Phase                 phase_{Phase::idle};
    std::uint32_t         session_{};
    std::size_t           controlSlot_{};
    std::size_t           streamSlot_{};
    TimePoint             until_{};
    UnsentWait<TimePoint> unsent_{};
    TimePoint             quietSince_{};
    Waiting               lastWaiting_{};
    std::uint32_t         heard_{};
    TimePoint             heardAt_{};
    UsbChannelCounts      counts_{};
    DapChannel            dap_{};
};

}   // namespace KvasirProbe
