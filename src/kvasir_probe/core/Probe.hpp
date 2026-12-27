#pragma once
// The probe between its transports and its Service: bytes of a client's channels in, bytes for them out. A transport
// (a TCP connection of the network stack, a pair of USB endpoints, a host test's socket) has a fixed number of control
// slots and stream slots and tells this class what happens on each - opened, bytes received, bytes sent, closed - and
// asks what there is to send and whether to close.
//
// A control channel: the preambles, then one Request after the other, each carried out and answered before the next
// is looked at. A request waits in the input while the output has no room for the longest answer: a client that does
// not read its answers is not served, and holds up nobody else. What is not this protocol - another schema, a frame
// too long, a body that does not parse - ends the connection, after what was already answered has gone out.
//
// A stream channel: the preambles, the client's StreamOpen naming its session, a StreamOpened back, then the Service's
// events as Blocks, but for the ones that are that session's own doing. A stream that does not take its blocks loses them (counted).
//
// A CMSIS-DAP debugger (OpenOCD, probe-rs, pyOCD) comes over a control slot too, without a Bridge of its own: the
// transport that has one - the USB device's DAP interface, the TCP port Cmsis::Tcp::port - takes a control slot for it
// and sends a route (Cmsis::usbRoute, Cmsis::tcpRoute) in front of the host's bytes, where a client's preamble would
// be. Such a channel gets no preamble and holds no session of its own: its CmsisDap processor - one per transport,
// one host at a time on each - takes the Service's guest session at DAP_Connect. The slot's buffers hold its commands
// and responses, framed as on TCP (CmsisDap.hpp); the USB transport takes the frames apart into packets.
//
// The probe's own firmware comes over a control channel too: a client that sends the update's magic where its preamble
// would be (uc_log/probe/Update.hpp) speaks that protocol on it, whatever schema either side has, and Updater.hpp
// writes the image. Before the probe restarts - a Reboot, an update committed - every stream that is bound is told
// (ProbeRestart) and the answers are let out, for leaveFlushMost at most.
//
// The trial of a new image. A client that reached it - a preamble of the probe's protocol, any schema, the update's
// magic, a debugger's route, on any channel - shows that the image starts and has its network or its USB, not that it
// works: one whose debug wire is dead, or that panics ten seconds later, answers a Hello as well. So a client is
// needed, and beside it a proof:
//
//   what happens to an image on trial        | what becomes of it
//   -----------------------------------------+------------------------------------------------------------------------
//   a client whose Attach was carried out: a | kept at the next step
//   core answered through its access port    |
//   a client, no such answer (no target, one | kept once it ran half the platform's trialTime (30 s on the board, what
//   that refuses every access or is locked,  | the boot guard calls a healthy run)
//   none asked for; a debugger's own         |
//   accesses are not looked at)              |
//   no client within trialTime               | given up: the image before it. A probe nobody reaches takes no update
//   a panic, a hang, a power cut             | the image before it: any start nobody asked for leaves an image on
//                                            | trial (the boot ROM's, RP2350 datasheet 5.1.17)
//   a client's Reboot                        | the same image again, its trial from the start
//   another update                           | refused `busy`, with onTrial: it would go over the image to fall back
//                                            | to. Its opening counts as a client; taken once this image is kept
//   the buy fails (the flash)                | on trial still, bought again at the next client; given up at trialTime
//
//   and to a kept one                        |
//   -----------------------------------------+------------------------------------------------------------------------
//   it fails at every start, as often in a   | the image in the other place, if that is one that was kept once
//   row as the boot guard allows             | (Product.hpp CrashLoop); it says so
//   the same, and nothing to go back to: the | it runs on: every run of it takes an update as far as it gets, a power
//   other place empty, half written, never   | cycle does no harm
//   kept, or left by this very rule          |
#include "kvasir_probe/core/CmsisDap.hpp"
#include "kvasir_probe/core/Service.hpp"
#include "kvasir_probe/core/Updater.hpp"
#include "kvasir_probe/core/Wire.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Util/StaticVector.hpp>
#include <kvasir/Util/attributes.hpp>
#include <optional>
#include <span>
#include <uc_log/probe/Session.hpp>
#include <uc_log/probe/Text.hpp>
#include <uc_log/probe/Update.hpp>
#include <uc_log/probe/Usb.hpp>
#include <variant>

namespace KvasirProbe {

template<Platform Pf>
class Probe {
public:
    /// What a channel reads and writes of the wire (uc_log/probe/Session.hpp): the preambles, the frames, the gate.
    using Session = uc_log::probe::ServerSession<W>;

    /// CMSIS-DAP on USB: DAP_Info's packet size is the endpoint's (64: a response fills one packet at most, and none
    /// needs a zero-length one behind it), four commands in flight (what OpenOCD keeps at most, MAX_PENDING_REQUESTS).
    using UsbDap = CmsisDap<Pf, uc_log::probe::usb::packetSize, 4>;
    /// On TCP: OpenOCD's TCP backend's own packet size, 1024 (cmsis_dap_tcp.c CMSIS_DAP_PACKET_SIZE), four in flight.
    using TcpDap = CmsisDap<Pf, 1024, 4>;

    /// What a control channel's input holds, the longest of: a whole request and, in front of the first, the
    /// preamble; the update's opening and a whole message of it (a Data of chunkMost bytes); a debugger's queue of
    /// commands.
    static constexpr std::size_t controlInBytes{
      std::max({Preamble::size + Frame::maxPackedSize<W::Request>,
                uc_log::probe::update::Opening::size
                  + uc_log::probe::update::Frame::maxPackedSize<uc_log::probe::update::Message>,
                UsbDap::inputMost,
                TcpDap::inputMost})};
    /// What its output holds, the longest of: two answers - the next request is carried out while the answer before
    /// it is still on its way; the preamble, the update's Hello and a Reply; the responses to a debugger's queue.
    static constexpr std::size_t controlOutBytes{std::max(
      {2 * Session::answerMost,
       Preamble::size + uc_log::probe::update::Frame::maxPackedSize<uc_log::probe::update::Hello>
         + uc_log::probe::update::Frame::maxPackedSize<uc_log::probe::update::Reply>,
       (UsbDap::packetCount + 1U) * UsbDap::responseBytes,
       (TcpDap::packetCount + 1U) * TcpDap::responseBytes})};
    /// A stream's input: the preamble and the StreamOpen, then a few acknowledgements.
    static constexpr std::size_t streamInBytes{Preamble::size + Frame::maxPackedSize<W::StreamOpen>
                                               + 3 * Frame::maxPackedSize<W::StreamAck>};
    /// Two of the longest blocks: the next is copied in while the one before it is on its way.
    static constexpr std::size_t streamOutBytes{2 * streamFrameBytes};
    /// Room a stream's output keeps for the block that tells a client what went by it.
    static constexpr std::size_t gapReserve{64};
    static constexpr std::size_t slots{Limit::sessions};
    /// The longest a restart waits for the answers and the streams' last blocks to go out.
    static constexpr std::chrono::milliseconds leaveFlushMost{1000};
    /// Within it: how long the probe stays for the readers of its streams once each has its last bytes. A printer takes
    /// them between two looks at its target; one whose control channel ends under such a look reads its stream no more.
    static constexpr std::chrono::milliseconds readersTime{250};

    explicit constexpr Probe(Pf& platform)
      : platform_{platform}
      , service_{platform}
      , updater_{platform.updateSlot()}
      , usbDap_{service_,
                platform}
      , tcpDap_{service_,
                platform} {}

    // ---- control channels
    /// A client connected on control slot `c`. False: no session is free, close it. `routed`: its transport wrote a
    /// route in front of its bytes (Cmsis::routeOf) - on any other slot the client's own bytes are never taken for one.
    constexpr bool controlOpened(std::size_t c,
                                 bool        routed = false) {
        auto& ch           = control_[c];
        ch                 = Control{};
        auto const session = service_.open();
        if(!session) { return false; }
        ch.open    = true;
        ch.routed  = routed;
        ch.session = *session;
        append(ch.out, Session::Control::preamble());
        return true;
    }

    constexpr void controlClosed(std::size_t c) {
        auto& ch = control_[c];
        if(!ch.open) { return; }
        if(ch.dap) {
            // the host is gone: a session it connected ends with it - only the owner's (a second host refused by
            // openDap() leaves the first's alone)
            auto& owner = *ch.dap == Cmsis::Input::stream ? usbDapSlot_ : tcpDapSlot_;
            if(owner == c) {
                if(*ch.dap == Cmsis::Input::stream) {
                    usbDap_.close();
                } else {
                    tcpDap_.close();
                }
                owner.reset();
            }
            ch.dap.reset();
            ch.open = false;
            pump();
            return;
        }
        if(ch.wire.heard() == uc_log::probe::Greeting::update) {
            updater_.close(c);
        }   // (another's update is left alone)
        auto const id = service_.idOf(ch.session);
        service_.close(ch.session);
        ch.open = false;
        // its stream has nobody to tell any more
        for(auto& st : stream_) {
            if(st.open && st.bound && st.session == id) { st.closing = true; }
        }
        pump();
    }

    /// Bytes the client sent: how many were taken. The rest is offered again once output has gone out.
    std::size_t controlReceived(std::size_t                c,
                                std::span<std::byte const> bytes) {
        auto& ch = control_[c];
        if(!ch.open || ch.closing) {
            return bytes.size();
        }   // what follows a broken stream is nothing
        auto const taken = ch.in.append(bytes);
        serve(ch);
        pump();
        return taken;
    }

    [[nodiscard]] constexpr std::span<std::byte const> controlPending(std::size_t c) const {
        return std::span{control_[c].out};
    }

    /// `n` bytes of controlPending(c) went out.
    void controlSent(std::size_t c,
                     std::size_t n) {
        auto& ch = control_[c];
        ch.out.erase(ch.out.begin(), ch.out.begin() + static_cast<std::ptrdiff_t>(n));
        serve(ch);
        pump();
    }

    /// The connection is to be closed by the probe (nothing is pending on it any more).
    [[nodiscard]] constexpr bool controlShouldClose(std::size_t c) const {
        return control_[c].open && control_[c].closing && control_[c].out.empty();
    }

    // ---- stream channels
    constexpr void streamOpened(std::size_t s) {
        auto& st = stream_[s];
        st       = Stream{};
        st.open  = true;
        append(st.out, Session::Stream::preamble());
    }

    constexpr void streamClosed(std::size_t s) {
        auto& st = stream_[s];
        if(st.open && st.bound) {
            if(auto const slot = service_.slotOf(st.session)) { service_.setStream(*slot, false); }
        }
        st.open = false;
    }

    constexpr std::size_t streamReceived(std::size_t                s,
                                         std::span<std::byte const> bytes) {
        auto& st = stream_[s];
        if(!st.open || st.closing) { return bytes.size(); }
        auto const taken = st.in.append(bytes);
        if(st.bound) {
            acknowledged(st);
            return taken;
        }
        using uc_log::probe::Greeting;
        if(st.wire.heard() == Greeting::waiting) {
            auto const heard = st.wire.sniff(st.in, schemaHash);
            if(heard == Greeting::waiting) { return taken; }
            if(heard != Greeting::foreign) { hostSpoke(); }   // a client of any schema
            if(heard != Greeting::same) {
                st.closing = true;
                return taken;
            }
        }
        auto const opening = st.wire.opening(st.in);
        if(opening) {
            if(auto const slot = service_.slotOf(*opening)) {
                st.session = *opening;
                st.bound   = true;
                service_.setStream(*slot, true);
                // told first: the client knows from where on nothing is missed
                service_.frameInto(st.out, W::StreamOpened{*opening}, service_.now());
                acknowledged(st);   // (what came in the same piece)
            } else {
                st.closing = true;   // no such session
            }
        } else if(opening.error().fault != uc_log::probe::SessionFault::needMore) {
            st.closing = true;   // no StreamOpen, or one longer than the input holds
        }
        return taken;
    }

    [[nodiscard]] constexpr std::span<std::byte const> streamPending(std::size_t s) const {
        return std::span{stream_[s].out};
    }

    constexpr void streamSent(std::size_t s,
                              std::size_t n) {
        auto& st = stream_[s];
        st.out.erase(st.out.begin(), st.out.begin() + static_cast<std::ptrdiff_t>(n));
        pump();
    }

    // ---- unasked
    /// A step of what the probe does by itself (the RTT pump, a profile, the looks of the waits that go on), and what
    /// it left for the clients. Whoever drives the probe calls this between its channels' events: true - there may
    /// be more at once; false - nothing now.
    [[KVASIR_HOT_FUNC,
      gnu::noinline]] bool
    work() {
        if(left_) { return false; }
        if(auto const& leaving = service_.leaving()) { return leaveStep(*leaving); }
        if(platform_.onTrial() && trialStep()) { return false; }
        bool did = service_.work();
        if(service_.takeStreamsCut()) { endCutStreams(); }
        did = lookForWaits() || did;
        if(kept_ && !service_.guestKeepsChip()) { serveKept(); }
        pump();
        return did;
    }

    [[nodiscard]] constexpr bool streamShouldClose(std::size_t s) const {
        return stream_[s].open && stream_[s].closing && stream_[s].out.empty();
    }

    /// Blocks no stream had room for since the probe started.
    [[nodiscard]] constexpr std::uint32_t blocksLost() const { return blocksLost_; }

    [[nodiscard]] constexpr Service<Pf>& service() { return service_; }

    /// A rename asked for on the probe's page (PageRequest.hpp RenameMailbox): stored, and restartRenamed() makes it
    /// run. The page is no client that knows what the others do, so nothing of theirs is cut short for it: refused
    /// while a target is flashed or a debugger works on it or holds it in reset, and while the probe takes an update.
    [[nodiscard]] Renamed rename(std::string_view name) {
        return canRestart() ? service_.rename(name) : Renamed::busy;
    }

    /// The restart behind a rename. False: not now, something of the above began meanwhile.
    [[nodiscard]] bool restartRenamed() {
        if(!canRestart()) { return false; }
        service_.leave(Restart::asked);
        return true;
    }

    /// The probe asked its platform to restart, or to give up the image on trial: it does nothing any more.
    [[nodiscard]] constexpr bool left() const { return left_; }

private:
    struct Control {
        bool open{};
        bool closing{};
        bool routed{};   // its transport writes a route in front of the client's bytes
        // its transport sent a CMSIS-DAP route instead: a debugger's, its bytes found as this says
        std::optional<Cmsis::Input> dap{};
        // its last request is a wait that goes on: the answer comes from work(), and no request is taken before it
        bool waiting{};
        // a request that came while the probe leaves and is not carried out any more: the connection's last
        bool         held{};
        std::uint8_t session{};
        // what the client's first bytes were (its preamble, or the update's opening: it speaks
        // uc_log/probe/Update.hpp), and the gate for its requests
        typename Session::Control                                     wire{};
        Frame::Inbox<Kvasir::StaticVector<std::byte, controlInBytes>> in{};
        Kvasir::StaticVector<std::byte, controlOutBytes>              out{};
    };

    struct Stream {
        bool                     open{};
        bool                     bound{};
        bool                     closing{};
        bool                     toldLeaving{};   // its ProbeRestart is out
        std::uint16_t            session{};
        typename Session::Stream wire{};
        Frame::Inbox<Kvasir::StaticVector<std::byte, streamInBytes>> in{};
        Kvasir::StaticVector<std::byte, streamOutBytes>              out{};
    };

    template<typename Buffer,
             typename Bytes>
    static constexpr void append(Buffer&      buffer,
                                 Bytes const& bytes) {
        buffer.insert(buffer.end(), bytes.begin(), bytes.end());
    }

    template<typename Buffer>
    [[nodiscard]] static constexpr std::size_t roomOf(Buffer const& buffer) {
        return buffer.capacity() - buffer.size();
    }

    // Every whole request in `ch.in` that the output has room to answer. Out of line: a request's whole dispatch is
    // not what a turn without one runs (Bridge::serve is placed with the loop's hot code).
    // (KVASIR_HOT_FUNC: a request's way through the probe - its decoding, its dispatch, its answer's encoding - is
    // what every client turn runs; from flash it was ~145 us of a request's CPU time, most of it fetches. The
    // CMSIS-DAP and the update's ways stay out of line, in flash: gnu::noinline on each)
    [[KVASIR_HOT_FUNC,
      gnu::noinline]] void
    serve(Control& ch) {
        using uc_log::probe::Greeting;
        if(!ch.open) { return; }
        if(service_.leaving() && ch.wire.heard() != Greeting::same) {
            return;   // a restart takes no new client, no update and nothing of a debugger's any more
        }
        if(ch.routed && ch.wire.heard() == Greeting::waiting && !ch.dap) {
            auto const route = Cmsis::routeOf(ch.in.pending());
            if(route.state == Cmsis::Length::State::partial) { return; }
            if(route.input) {
                ch.in.consume(Cmsis::usbRoute.size());
                openDap(ch, *route.input);
            }
        }
        if(ch.dap) {
            if(!ch.closing) { serveDap(ch); }
            return;
        }
        if(ch.closing) { return; }
        if(ch.wire.heard() == Greeting::waiting) {
            switch(ch.wire.sniff(ch.in, schemaHash)) {
            case Greeting::waiting: return;   // as far as it came, it may be either
            case Greeting::update:
                hostSpoke();
                openUpdate(ch);
                break;
            case Greeting::same:        hostSpoke(); break;
            case Greeting::otherSchema: hostSpoke(); [[fallthrough]];
            case Greeting::foreign:
                // our preamble is on its way: it tells the client why nothing follows
                ch.closing = true;
                return;
            }
        }
        if(ch.wire.heard() == Greeting::update) {
            serveUpdate(ch);
            return;
        }
        // a debugger holds the chip in reset: the requests wait in the input until it lets go (serveKept)
        if(service_.guestKeepsChip()) {
            kept_ = true;
            return;
        }
        while(!ch.closing && !ch.waiting && !left_ && !ch.held) {
            // a request waits in the input while the output has no room for the longest answer
            auto const next = ch.wire.next(ch.in, roomOf(ch.out), request_);
            if(!next) {
                if(next.error().fault == uc_log::probe::SessionFault::notProtocol) {
                    ch.closing = true;
                }
                return;
            }
            if(service_.leaving() && !service_.servedLeaving(request_)) {
                ch.held
                  = true;   // unanswered, and nothing behind it either: the connection ends with the restart
                return;
            }
            service_.handle(ch.session, request_, answer_);
            if(service_.waiting(ch.session)) {
                ch.waiting = true;   // no answer yet
                return;
            }
            if(!Session::Control::answer(ch.out, answer_)) {
                ch.closing = true;
            }   // cannot be: W::fits and the room above
        }
    }

    // The requests that came while a debugger held the chip in reset.
    [[gnu::noinline]] void serveKept() {
        kept_ = false;
        for(auto& ch : control_) {
            if(ch.open && !ch.dap) { serve(ch); }
        }
    }

    // The waits that go on: a look each, and the answer of one that is over. True: there is one, the next look is due
    // with the next step.
    [[KVASIR_HOT_FUNC]] bool lookForWaits() {
        bool any = false;
        for(auto& ch : control_) {
            if(!ch.open || !ch.waiting) { continue; }
            any = true;
            if(!service_.waited(ch.session, answer_)) { continue; }
            ch.waiting = false;
            if(!Session::Control::answer(ch.out, answer_)) {
                ch.closing = true;
            }   // cannot be: the room was there when the wait began, and nothing else writes here
            serve(ch);   // what the client asked behind it
        }
        return any;
    }

    // ---- CMSIS-DAP
    // A control slot's channel output as CmsisDap::serve() writes it.
    struct ChannelOut {
        Kvasir::StaticVector<std::byte, controlOutBytes>& out;
        std::size_t                                       at{};

        [[nodiscard]] std::size_t room() const { return out.capacity() - out.size(); }

        std::span<std::byte> reserve(std::size_t n) {
            at = out.size();
            out.resize(at + n);
            return std::span{out}.subspan(at, n);
        }

        void commit(std::size_t n) { out.resize(at + n); }
    };

    // The transport routed a debugger to `ch`: no preamble goes out (the one controlOpened() wrote is not sent yet -
    // the route came in front of the host's first byte), no session of the probe's own is held, and the transport's
    // processor is the channel's while it is the only one on it.
    [[gnu::noinline]] void openDap(Control&     ch,
                                   Cmsis::Input input) {
        ch.out.clear();
        service_.close(ch.session);   // never introduced: nobody hears of it
        ch.dap = input;
        hostSpoke();
        auto& owner = input == Cmsis::Input::stream ? usbDapSlot_ : tcpDapSlot_;
        if(owner) {
            ch.closing = true;   // one host at a time: the second's connection ends at once
            return;
        }
        owner = slotOf(ch);
    }

    [[gnu::noinline]] void serveDap(Control& ch) {
        auto const input = ch.dap.value_or(Cmsis::Input::stream);
        if(slotOf(ch) != (input == Cmsis::Input::stream ? usbDapSlot_ : tcpDapSlot_)) { return; }
        ChannelOut out{ch.out};
        auto const served = input == Cmsis::Input::stream
                            ? usbDap_.serve(ch.in.pending(), input, out)
                            : tcpDap_.serve(ch.in.pending(), input, out);
        ch.in.consume(served.taken);
        if(served.broken) { ch.closing = true; }
    }

    // ---- the product
    // Which control slot `ch` is: an update's owner is named by its slot, as controlClosed() names it.
    [[nodiscard]] constexpr std::size_t slotOf(Control const& ch) const {
        return static_cast<std::size_t>(&ch - control_.data());
    }

    [[nodiscard]] constexpr ProbeTime trialTime() const {
        return std::chrono::duration_cast<ProbeTime>(platform_.trialTime());
    }

    // A client reached this image (the table at the top): trialStep() asks for the proof beside it.
    [[KVASIR_HOT_FUNC]] constexpr void hostSpoke() { heard_ = true; }

    // A step of an image on trial (the table at the top). true: it is given up, the probe left.
    [[gnu::noinline]] bool trialStep() {
        auto const now = service_.now();
        if(heard_ && (service_.reachedTarget() || now >= trialTime() / 2)) {
            // a buy that fails is asked for again at the next client, not at every step: it writes the flash
            heard_ = false;
            if(platform_.buy()) { return false; }
        }
        if(now < trialTime()) { return false; }
        // the image before it again; a client's flashing that goes on ended first, the target's image booted
        service_.endFlashing();
        left_ = true;
        platform_.fallBack();
        return true;
    }

    // The update's Hello on control channel `ch`, which sent the opening: the update is its own, or it is told why
    // not and closed.
    [[gnu::noinline]] constexpr void openUpdate(Control& ch) {
        namespace Up = uc_log::probe::update;
        // an image on trial takes no other: the other place holds the one to fall back to; and a probe without a place
        // for a second image (a board without its partition table) takes none at all
        auto const      status = platform_.onTrial()                    ? Up::Status::busy
                               : platform_.updateSlot().capacity() == 0 ? Up::Status::unsupported
                                                                        : updater_.open(slotOf(ch));
        Up::Hello const hello{.status   = status,
                              .onTrial  = platform_.onTrial(),
                              .slot     = platform_.runningSlot(),
                              .capacity = platform_.updateSlot().capacity(),
                              .build = uc_log::probe::Text<Up::buildBytes>::of(platform_.build())};
        // (controlOutBytes holds the preamble, the Hello and a Reply)
        if(!Up::Frame::append(ch.out, hello) || status != Up::Status::ok) { ch.closing = true; }
    }

    // The update's messages of control channel `ch`, as far as the output has room for their replies. A reply that is
    // not `ok` ends the update and the connection; a Commit answered `ok` restarts the probe into the image.
    [[gnu::noinline]] void serveUpdate(Control& ch) {
        namespace Up = uc_log::probe::update;
        while(!ch.closing && !updater_.committed()
              && roomOf(ch.out) >= Up::Frame::maxPackedSize<Up::Reply>)
        {
            // taken with the update's own frame limit (the inbox's is the wire's, longer): a header announcing more
            // than any Message is refused at once, not waited for and buffered
            Up::Message message{};
            auto const  taken = Up::Frame::take(ch.in.pending(), message);
            if(!taken && taken.error().kind == aglio::TakeErrorKind::needMore) { return; }
            // a Data's bytes are a view into the input: carried out before its frame is dropped
            auto const reply = taken ? updater_.take(message) : updater_.malformed();
            if(taken) { ch.in.consume(*taken); }
            if(!Up::Frame::append(ch.out, reply) || reply.status != Up::Status::ok) {
                ch.closing = true;
                updater_.close(slotOf(ch));
            }
        }
        if(updater_.committed()) { service_.leave(Restart::update); }
    }

    // A step of a restart: every bound stream handed the pump's blocks it was read for, then told; the answers and
    // the blocks let out; the platform restarts once they are and no stream has a reader any more or readersTime is
    // over, or after leaveFlushMost. A printer reads its stream between its looks at the target and its waits, so those
    // are answered until then (Service::servedLeaving), a wait that had begun before too.
    //
    // The pump reads no more (the log ends where the restart began, the rest stays in the target's rings for the next
    // run), but what it HAD read goes out first: it was taken from the target's rings, and the restart would lose it
    // uncounted (a 229 run lost 123 lines over an update and a Reboot, 2026-12-06). A client that takes the
    // ProbeRestart has every block read for its place in front of it (uc_log ProbeRtt: "it had handed everything it
    // read").
    bool leaveStep(W::ProbeRestart const& leaving) {
        auto const now   = service_.now();
        auto const since = leaveSince_.value_or(now);
        leaveSince_      = since;
        static_cast<void>(lookForWaits());
        pump();   // the events only: the pump's blocks go out below, each stream's before its ProbeRestart
        bool flushed = true;
        bool readers = false;
        for(auto& st : stream_) {
            if(!st.open || !st.bound || st.closing) { continue; }
            readers = true;
            if(!st.toldLeaving && handRtt(st) && st.out.capacity() - st.out.size() >= gapReserve) {
                st.toldLeaving = service_.frameInto(st.out, leaving, now);
            }
            flushed = flushed && st.toldLeaving && st.out.empty();
        }
        for(auto const& ch : control_) { flushed = flushed && (!ch.open || ch.out.empty()); }
        if(flushed && !flushedAt_) { flushedAt_ = now; }
        bool const read = flushed && (!readers || now - *flushedAt_ >= readersTime);
        if(read || now - since >= std::chrono::duration_cast<ProbeTime>(leaveFlushMost)) {
            left_ = true;
            service_.letGo();
            platform_.restart(leaving.why);
            return false;
        }
        return true;
    }

    // The streams of clients that stood still for too long (Service::cutStalled): ended without what still waits to go
    // out on them - nobody takes it.
    [[gnu::noinline]] constexpr void endCutStreams() {
        for(auto& st : stream_) {
            if(!st.open || !st.bound || st.closing || !service_.streamCut(st.session)) { continue; }
            st.out.clear();
            st.closing = true;
        }
    }

    // What a client says on its stream channel after the StreamOpen: which of the pump's blocks it has.
    [[KVASIR_HOT_FUNC]] constexpr void acknowledged(Stream& st) {
        while(!st.closing) {
            auto const position = st.wire.nextAck(st.in);
            if(!position) {
                if(position.error().fault != uc_log::probe::SessionFault::needMore) {
                    st.closing = true;
                }
                return;
            }
            if(auto const slot = service_.slotOf(st.session)) {
                service_.acknowledge(*slot, *position);
            }
        }
    }

    // What the Service has for the streams: its events to the streams of the other sessions, and the RTT pump's
    // blocks to the streams of the sessions that take them, as far as each has room.
    [[KVASIR_HOT_FUNC]] constexpr void pump() {
        service_.drainEvents([this](typename Service<Pf>::Event const& event) {
            for(auto& st : stream_) {
                if(!st.open || !st.bound || st.closing || st.session == event.from) { continue; }
                bool const framed = std::visit(
                  [&](auto const& body) { return service_.frameInto(st.out, body, event.at); },
                  event.body);
                if(!framed) { ++blocksLost_; }
            }
        });
        // a restart hands the pump's blocks out stream by stream, each before its ProbeRestart (leaveStep)
        if(service_.leaving()) { return; }
        for(auto& st : stream_) {
            if(!st.open || !st.bound || st.closing) { continue; }
            static_cast<void>(handRtt(st));
        }
        // behind the log: what a profile has for the client that started it
        if(service_.profiling()) {
            for(auto& st : stream_) {
                if(st.open && st.bound && !st.closing) { service_.profileInto(st.session, st.out); }
            }
        }
    }

    // The pump's blocks held for this stream's place, into its out as far as it has room. true: none is held for it
    // any more (it has every one the pump read for it, or it reads no RTT).
    [[KVASIR_HOT_FUNC]] constexpr bool handRtt(Stream& st) {
        auto&      ring = service_.rttStream();
        auto const slot = service_.ringOf(st.session);
        if(!slot || !ring.subscribed(*slot)) { return true; }
        if(st.out.capacity() - st.out.size() < gapReserve) { return false; }
        // what went by this client first: the blocks behind it do not follow the ones it has
        if(auto const gap = ring.takeGap(*slot); gap != 0) {
            service_.frameInto(st.out,
                               W::RttEvent{.what = RttChange::gap, .ring = 0, .bytes = gap},
                               service_.now());
        }
        auto size = ring.nextSize(*slot);
        for(; size != 0 && size <= st.out.capacity() - st.out.size(); size = ring.nextSize(*slot)) {
            // into the room behind what `out` holds: nothing filled first
            st.out.resize_and_overwrite(
              st.out.size() + size,
              [&, before = st.out.size()](std::byte* to, std::size_t count) {
                  ring.take(*slot, std::span{to, count}.subspan(before));
                  return count;
              });
        }
        return size == 0;
    }

    Pf&         platform_;
    Service<Pf> service_;

    [[nodiscard]] bool canRestart() {
        return !updater_.busy() && !service_.targetWorkedOn() && !service_.guestKeepsChip();
    }

    Updater<typename Pf::Slot> updater_;
    std::array<Control, slots> control_{};
    std::array<Stream, slots>  stream_{};
    // one request is carried out at a time: its message and its answer live here, not on a stack
    W::Request request_{};
    W::Answer  answer_{};
    // the debuggers' processors, and the control slot each serves
    UsbDap                     usbDap_;
    TcpDap                     tcpDap_;
    std::optional<std::size_t> usbDapSlot_{};
    std::optional<std::size_t> tcpDapSlot_{};
    std::uint32_t              blocksLost_{};
    bool heard_{};   // a client reached this image (on trial: and its buy did not fail since)
    // a restart: since when it waits for the answers to go out, when all were out first, and whether the platform was
    // asked already
    std::optional<ProbeTime> leaveSince_{};
    std::optional<ProbeTime> flushedAt_{};
    bool                     left_{};
    bool kept_{};   // requests wait for a debugger that holds the chip in reset (serveKept)
};

}   // namespace KvasirProbe
