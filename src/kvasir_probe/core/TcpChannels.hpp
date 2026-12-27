#pragma once
// A probe's channels of one kind on a TCP port of Kvasir::Net: the transport's side of a Bridge (Bridge.hpp), as a
// service of the network core's loop (Kvasir::Net::ServiceGroup: `service(tick)` once a pass).
//
// Every slot holds one connection of its own, taken from the port when the Bridge has the slot free. A connection too
// many is not taken: it waits in the stack's accept queue for a slot (a client that comes back while the slot of its
// connection before is still being let go gets it a pass later), and the stack's own timeouts bound that wait.
//
// What ends a connection: its peer (a FIN with nothing left to read, a reset, a timeout of the stack - the link gone),
// or the probe (Bridge::shouldClose: a preamble of another schema, a frame that is none). The Bridge is told at once;
// the connection itself is closed in order, what was handed to the stack still goes out, and a peer that does not
// answer the close within `closeGrace` is reset, so no peer holds a slot. Nor does one that stopped reading: what the
// probe wrote before it wanted the connection ended is waited for `closeGrace` long, then the close begins without it.
// A peer's FIN ends the connection both ways: a client that stops sending and waits for one more answer gets none -
// a probe's client keeps its connection for as long as it wants answers.
//
// When a close is answered depends on who closed first. After the peer's FIN the probe's own is the last word, and
// the stack says closed once it is acknowledged. A close the probe began is answered when the peer's FIN comes: the
// stack then keeps the connection for as long as a FIN sent again must be answered (TIME-WAIT, seconds), and that is
// the stack's to wait for, not the slot's - the handle given back leaves it there.
//
// On a stack that serves its services only while it has a link, a user says so that this one is served without one
// too (Kvasir::Net: `pump = Pump::always` in a type derived from this): the stack ends every connection when the
// link goes, and the Bridge has to hear of it then - a client that is gone and not known to be holds a session.
//
// A port of another protocol that the Probe serves through this kind of slot (CMSIS-DAP: Probe.hpp) gives a `route`:
// the bytes the Probe finds that protocol by, put into the slot's pipe in front of the connection's first byte, before
// the slot is opened. Its connections take free slots like any other's: the Probe ends one it takes no second of (one
// debugger at a time) at once - a connection held back in the accept queue would wait unanswered instead, and be
// served, stale, once the first left (2026-12-04).
//
// Nothing here names the stack: a port is what `take()`s a stream, a stream what Kvasir::Net::TcpStream is.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

namespace KvasirProbe {

/// What a TcpChannels counts, for the probe's own log.
struct TcpChannelCounts {
    std::uint32_t opened{};
    std::uint32_t endedByPeer{};
    std::uint32_t endedByProbe{};
    std::uint32_t resets{};   // closes the peer did not answer in time

    constexpr bool operator==(TcpChannelCounts const&) const = default;
};

/// `Port`: a Kvasir::Net TCP port (Node::tcp()). `BridgeT`: the Bridge of this kind of channel. `Clock`: the stack's
/// clock (the tick's `now` is its time_point).
template<typename Port, typename BridgeT, typename Clock>
class TcpChannels {
public:
    using Stream = decltype(std::declval<Port&>().take());

    /// How long a close may take before the connection is reset.
    static constexpr std::chrono::seconds closeGrace{2};

    TcpChannels(Port                       port,
                BridgeT&                   bridge,
                std::span<std::byte const> route = {})
      : port_{std::move(port)}
      , bridge_{bridge}
      , route_{route} {}

    template<typename TickT>
    void service(TickT const& tick) {
        for(std::size_t i = 0; i != BridgeT::slots; ++i) { serve(i, tick.now); }
    }

    /// Connections the Bridge knows of now.
    [[nodiscard]] std::size_t open() const {
        std::size_t n{};
        for(auto const& slot : slots_) {
            if(slot.stream && !slot.ending) { ++n; }
        }
        return n;
    }

    [[nodiscard]] TcpChannelCounts const& counts() const { return counts_; }

private:
    using TimePoint = typename Clock::time_point;

    struct Slot {
        Stream    stream{};
        bool      ending{};        // closed towards the Bridge; the connection's own close runs
        bool      closedFirst{};   // ... and the probe's FIN went before the peer's
        TimePoint giveUp{};
        UnsentWait<TimePoint> unsent{};
    };

    void serve(std::size_t i,
               TimePoint   now) {
        auto& slot = slots_[i];
        if(slot.ending) {
            bool const answered
              = slot.stream.closed() || (slot.closedFirst && slot.stream.peerClosed());
            if(!answered) {
                if(now < slot.giveUp) { return; }
                slot.stream.abort();
                ++counts_.resets;
            }
            slot.stream.reset();
            slot.ending = false;
        }
        if(!slot.stream) {
            if(!bridge_.free(i)) { return; }
            // the route fits the pipe of a free slot, which is empty
            if(bridge_.receiveInto(i).size() < route_.size()) { return; }
            slot.stream = port_.take();
            if(!slot.stream) { return; }
            slot.stream.setNodelay(true);   // answers and stream blocks go when they are there
            if(!route_.empty()) {
                std::ranges::copy(route_, bridge_.receiveInto(i).begin());
                bridge_.received(i, route_.size());
            }
            bridge_.opened(i, !route_.empty());
            ++counts_.opened;
        }
        auto& stream = slot.stream;
        for(auto into = bridge_.receiveInto(i); !into.empty(); into = bridge_.receiveInto(i)) {
            auto const got = stream.receive(into);
            if(got.empty()) { break; }
            bridge_.received(i, got.size());
        }
        for(auto pending = bridge_.pending(i); !pending.empty(); pending = bridge_.pending(i)) {
            auto const sent = stream.send(pending);
            if(sent == 0) { break; }
            bridge_.sent(i, sent, stream.sendDebug().queued);
        }
        // sent is not yet received: TCP's ring keeps the bytes until the peer acknowledged them
        bridge_.holding(i, stream.sendDebug().queued);
        bool const byProbe
          = bridge_.shouldClose(i) || slot.unsent.over(bridge_.wantsClose(i), now, closeGrace);
        // the peer's end counts once what it sent has been taken; a full pipe holds that back, not for ever: the
        // probe's side takes what it gets, or ends the connection
        bool const byPeer = stream.closed() || (stream.peerClosed() && stream.available() == 0);
        if(!byProbe && !byPeer) { return; }
        ++(byPeer ? counts_.endedByPeer : counts_.endedByProbe);
        bridge_.closed(i);
        if(stream.closed()) {
            stream.reset();
            return;
        }
        slot.closedFirst = !stream.peerClosed();
        stream.close();
        slot.ending = true;
        slot.giveUp = now + closeGrace;
    }

    Port                             port_;
    BridgeT&                         bridge_;
    std::span<std::byte const>       route_;
    std::array<Slot, BridgeT::slots> slots_{};
    TcpChannelCounts                 counts_{};
};

}   // namespace KvasirProbe
