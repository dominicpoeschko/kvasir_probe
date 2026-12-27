#pragma once
// A probe on two cores. The Probe (Probe.hpp) carries out a request where it takes its bytes, and waits for the debug
// wire while it does: a transport that fed it directly would stand still for that long - the network stack with it,
// every other client's connection, the stream that should be going out. So the transports run on one core and the
// Probe on the other, and between them, for every slot of one kind of channel, lie two byte pipes and four counters.
// Nothing else is shared and nothing is locked: each pipe has one writer and one reader, each counter one writer.
//
//   the transport's side (the core with the network stack, USB): free(), opened(), receiveInto() / received(),
//     pending() / sent(), holding(), shouldClose(), closed() - what it would otherwise say to the Probe itself;
//   the probe's side: serve(), with the Probe's functions for this kind of channel (ControlOf, StreamOf below), and
//     carriedOut() before a restart.
//
// A restart's last bytes. The Probe lets a restart go once its own output is empty (Probe.hpp leaveStep), which is
// once the bytes are in a down pipe - not on the wire: the transport still takes them out of the pipe, and its own
// buffer (TCP's send ring, an IN endpoint) holds them until the peer has them. A reboot then loses them - the answer
// to an update's Commit was lost so on the board, every time, and probe_update waited out its 30 s for it. So the
// transport says what it still holds of a slot's bytes (holding()), and the platform waits for carriedOut() before it
// reboots, for a bounded time.
//
// A connection's life. The transport counts the connections that began on a slot and those that ended; the probe's
// side answers the ending with what it has dealt with (`released`) and names the beginning it wants ended (`shut`).
//   - A slot takes its next connection only when the probe's side has released the one before: by then it has read
//     the old connection's bytes away, and writes nothing more for it, so the transport can throw away what is left
//     for it. No byte of one connection reaches another.
//   - The transport publishes a beginning before the connection's first byte, and the probe's side reads the counters
//     before the pipe, the endings first: it never sees an ending without its beginning, nor a byte of a connection it
//     has not opened.
//   - A connection that ended is told what it had sent first, once, as far as the Probe takes it: a request sent
//     right before the end is still carried out. One that began and ended between two looks is opened, given its
//     bytes and closed in that order.
//   - Every ending the probe's side can see is told before a beginning: a connection that takes the place of one on
//     another slot (USB's debugger after a bus reset, a debugger connecting again on a lower slot) finds the one
//     before it gone - the Probe takes one debugger at a time and would refuse it otherwise. Before it tells a
//     beginning it looks at the endings again: the transport published them first, so it sees them now.
//
// On one core the transport talks to the Probe directly (host/kvasir_probe/sim/SimServer.cpp does).
#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <kvasir/Atomic/BipBuffer.hpp>
#include <kvasir/Util/attributes.hpp>
#include <optional>
#include <span>

namespace KvasirProbe {

/// `Slots` channels of one kind. `UpBytes`: a pipe towards the probe; `DownBytes`: one towards the transport. The
/// pipes are ordered for two cores whatever the image's default is (Kvasir::Atomic::SyncThread): a Bridge has no
/// other use.
template<std::size_t Slots, std::size_t UpBytes, std::size_t DownBytes>
class Bridge {
public:
    static constexpr std::size_t slots{Slots};

    Bridge()                         = default;
    Bridge(Bridge const&)            = delete;
    Bridge& operator=(Bridge const&) = delete;

    // ---- the transport's side -----------------------------------------------------------------------------------
    /// Whether slot `i` can take a connection now.
    [[nodiscard]] bool free(std::size_t i) {
        auto& pipe = pipes_[i];
        auto& mine = transport_[i];
        if(mine.open || pipe.released.load(std::memory_order_acquire) != mine.closed) {
            return false;
        }
        // what was written for the connection before: nothing more comes for it
        discard(pipe.down);
        return true;
    }

    /// A connection began on slot `i`, which was free(). `routed`: the transport wrote a route in front of its bytes
    /// (a port of another protocol, TcpChannels.hpp, UsbChannels.hpp) - the peer's own bytes are never taken for one.
    void opened(std::size_t i,
                bool        routed = false) {
        auto& mine = transport_[i];
        mine.open  = true;
        ++mine.opened;
        pipes_[i].routed.store(routed, std::memory_order_relaxed);   // published with the beginning
        pipes_[i].opened.store(mine.opened, std::memory_order_release);
    }

    /// Where the connection's next bytes go: as many as fit there in one piece now.
    [[nodiscard]] std::span<std::byte> receiveInto(std::size_t i) {
        return pipes_[i].up.writeReserveMax();
    }

    /// The first `n` bytes of receiveInto(i) are the connection's.
    void received(std::size_t i,
                  std::size_t n) {
        pipes_[i].up.writeCommit(n);
    }

    /// What there is for the connection, in one piece.
    [[nodiscard]] std::span<std::byte const> pending(std::size_t i) {
        return pipes_[i].down.readReserve();
    }

    /// The first `n` bytes of pending(i) went out, and the transport holds `stillHeld` bytes of what it took (them
    /// included). Held first, the pipe emptied after: carriedOut() on the other core reads the pipe first, so it never
    /// sees the bytes in neither place (an answer once restarted away in between, 2026-12-03).
    void sent(std::size_t   i,
              std::size_t   n,
              std::uint32_t stillHeld) {
        pipes_[i].held.store(stillHeld, std::memory_order_release);
        pipes_[i].down.readCommit(n);
    }

    /// Of what went out of slot `i`'s pipe, `bytes` are still the transport's (not acknowledged by the peer, not read
    /// by the host): carriedOut() waits for them.
    void holding(std::size_t   i,
                 std::uint32_t bytes) {
        pipes_[i].held.store(bytes, std::memory_order_release);
    }

    /// The probe wants the connection ended, and nothing is left to send on it.
    [[nodiscard]] bool shouldClose(std::size_t i) const {
        auto const& pipe = pipes_[i];
        auto const& mine = transport_[i];
        return mine.open && pipe.shut.load(std::memory_order_acquire) == mine.opened
            && pipe.down.empty();
    }

    /// The probe wants the connection ended, whatever is still left to send on it: a peer that takes nothing more
    /// never lets shouldClose() come, so the transport waits for that for a bounded time only.
    [[nodiscard]] bool wantsClose(std::size_t i) const {
        auto const& mine = transport_[i];
        return mine.open && pipes_[i].shut.load(std::memory_order_acquire) == mine.opened;
    }

    /// The connection on slot `i` is over, whoever ended it.
    void closed(std::size_t i) {
        auto& mine = transport_[i];
        pipes_[i].held.store(
          0,
          std::memory_order_release);   // an ended connection's bytes go nowhere any more
        if(!mine.open) { return; }
        mine.open = false;
        ++mine.closed;
        pipes_[i].closed.store(mine.closed, std::memory_order_release);
    }

    // ---- the probe's side ---------------------------------------------------------------------------------------
    /// A look at every slot: beginnings and endings told, bytes moved both ways as far as both ends take them.
    /// `channel`: ControlOf or StreamOf of the Probe (or what a test puts there). True: something happened.
    template<typename Channel>
    [[KVASIR_HOT_FUNC,
      gnu::noinline]] bool
    serve(Channel&& channel) {
        bool any = endings(channel);
        for(std::size_t i = 0; i != Slots; ++i) { any = serveSlot(i, channel) || any; }
        return any;
    }

    /// Every byte the probe's side wrote is with its peer: no pipe towards the transport holds one, and the transport
    /// holds none it took (holding()). An ended connection's bytes count as carried.
    [[nodiscard]] bool carriedOut() const {
        return std::ranges::all_of(pipes_, [](Pipe const& pipe) {
            return pipe.down.empty() && pipe.held.load(std::memory_order_acquire) == 0;
        });
    }

private:
    struct Pipe {
        Kvasir::Atomic::BipBuffer<std::byte, UpBytes, Kvasir::Atomic::SyncThread>   up{};
        Kvasir::Atomic::BipBuffer<std::byte, DownBytes, Kvasir::Atomic::SyncThread> down{};
        // the transport writes: connections that began on this slot, and that ended
        std::atomic<std::uint32_t> opened{};
        std::atomic<std::uint32_t> closed{};
        std::atomic<bool>          routed{};   // the last beginning's: its route is the transport's
        std::atomic<std::uint32_t>
          held{};   // what the transport took out of `down` and its peer does not have yet
        // the probe's side writes: the ending it has dealt with, the beginning it wants ended
        std::atomic<std::uint32_t> released{};
        std::atomic<std::uint32_t> shut{};
    };

    struct TransportSide {
        std::uint32_t opened{};
        std::uint32_t closed{};
        bool          open{};
    };

    struct ProbeSide {
        std::uint32_t taken{};      // the beginning it has told the Probe
        std::uint32_t released{};   // the ending it has
        std::uint32_t shut{};       // the beginning it asked to be ended
        bool          open{};
    };

    template<typename Buffer>
    static void discard(Buffer& buffer) {
        for(auto run = buffer.readReserve(); !run.empty(); run = buffer.readReserve()) {
            buffer.readCommit(run.size());
        }
    }

    // The endings of the connections already told: their slots released.
    template<typename Channel>
    [[KVASIR_HOT_FUNC]] bool endings(Channel& channel) {
        bool any = false;
        for(std::size_t i = 0; i != Slots; ++i) {
            auto& pipe = pipes_[i];
            auto& mine = probe_[i];
            // the ending first: the beginning of every ending counted here is counted below
            auto const closed = pipe.closed.load(std::memory_order_acquire);
            auto const opened = pipe.opened.load(std::memory_order_acquire);
            if(closed != mine.released && opened == mine.taken) {
                release(i, pipe, mine, closed, channel);
                any = true;
            }
        }
        return any;
    }

    template<typename Channel>
    [[KVASIR_HOT_FUNC]] void release(std::size_t   i,
                                     Pipe&         pipe,
                                     ProbeSide&    mine,
                                     std::uint32_t closed,
                                     Channel&      channel) {
        if(mine.open) {
            takeUp(i, pipe, channel);   // what it sent before it ended
            channel.closed(i);
        }
        mine.open = false;
        // what was not taken: the connection's transport writes no more
        discard(pipe.up);
        mine.released = closed;
        pipe.released.store(closed, std::memory_order_release);
    }

    template<typename Channel>
    [[KVASIR_HOT_FUNC]] bool serveSlot(std::size_t i,
                                       Channel&    channel) {
        auto& pipe = pipes_[i];
        auto& mine = probe_[i];
        bool  any  = false;
        // the endings first: the beginning of every ending counted here is counted below
        auto const closed = pipe.closed.load(std::memory_order_acquire);
        auto const opened = pipe.opened.load(std::memory_order_acquire);
        if(opened != mine.taken) {
            static_cast<void>(endings(channel));   // those published before this beginning
            mine.taken = opened;
            mine.open  = channel.opened(i, pipe.routed.load(std::memory_order_relaxed));
            any        = true;
            if(!mine.open) {
                askToEnd(pipe, mine);
            }   // nobody takes it: ended at once, and never told again
        }
        if(closed != mine.released) {
            release(i, pipe, mine, closed, channel);
            return true;
        }
        if(!mine.open) { return any; }
        any = takeUp(i, pipe, channel) || any;
        for(auto pending = channel.pending(i); !pending.empty(); pending = channel.pending(i)) {
            auto const written = pipe.down.write(pending);
            if(written == 0) { break; }
            channel.sent(i, written);
            any = true;
        }
        if(mine.shut != mine.taken && channel.shouldClose(i)) {
            askToEnd(pipe, mine);
            any = true;
        }
        return any;
    }

    /// The connection's bytes into the channel, as far as it takes them now.
    template<typename Channel>
    [[KVASIR_HOT_FUNC]] static bool takeUp(std::size_t i,
                                           Pipe&       pipe,
                                           Channel&    channel) {
        bool any = false;
        for(auto bytes = pipe.up.readReserve(); !bytes.empty(); bytes = pipe.up.readReserve()) {
            auto const taken = std::min(channel.received(i, bytes), bytes.size());
            pipe.up.readCommit(taken);
            any = any || taken != 0;
            if(taken != bytes.size()) { break; }
        }
        return any;
    }

    static void askToEnd(Pipe&      pipe,
                         ProbeSide& mine) {
        mine.shut = mine.taken;
        pipe.shut.store(mine.taken, std::memory_order_release);
    }

    std::array<Pipe, Slots>          pipes_{};
    std::array<TransportSide, Slots> transport_{};
    std::array<ProbeSide, Slots>     probe_{};
};

/// A transport's wait for the last bytes of a connection the probe wants ended (Bridge::wantsClose()): bounded, as a
/// peer that stopped reading takes none of them ever.
template<typename TimePoint>
class UnsentWait {
public:
    /// Whether they were waited for long enough: `wanted` for `grace`.
    template<typename Duration>
    constexpr bool over(bool      wanted,
                        TimePoint now,
                        Duration  grace) {
        if(!wanted) {
            until_.reset();
            return false;
        }
        if(!until_) { until_ = now + grace; }
        return now >= *until_;
    }

private:
    std::optional<TimePoint> until_{};
};

/// A Probe's control channels, as Bridge::serve() takes them.
template<typename ProbeT>
struct ControlOf {
    ProbeT& probe;

    bool opened(std::size_t i,
                bool        routed) {
        return probe.controlOpened(i, routed);
    }

    void closed(std::size_t i) { probe.controlClosed(i); }

    std::size_t received(std::size_t                i,
                         std::span<std::byte const> bytes) {
        return probe.controlReceived(i, bytes);
    }

    [[nodiscard]] std::span<std::byte const> pending(std::size_t i) const {
        return probe.controlPending(i);
    }

    void sent(std::size_t i,
              std::size_t n) {
        probe.controlSent(i, n);
    }

    [[nodiscard]] bool shouldClose(std::size_t i) const { return probe.controlShouldClose(i); }
};

template<typename ProbeT>
ControlOf(ProbeT&) -> ControlOf<ProbeT>;

/// A Probe's stream channels.
template<typename ProbeT>
struct StreamOf {
    ProbeT& probe;

    bool opened(std::size_t i,
                bool /*routed*/) {
        probe.streamOpened(i);
        return true;
    }

    void closed(std::size_t i) { probe.streamClosed(i); }

    std::size_t received(std::size_t                i,
                         std::span<std::byte const> bytes) {
        return probe.streamReceived(i, bytes);
    }

    [[nodiscard]] std::span<std::byte const> pending(std::size_t i) const {
        return probe.streamPending(i);
    }

    void sent(std::size_t i,
              std::size_t n) {
        probe.streamSent(i, n);
    }

    [[nodiscard]] bool shouldClose(std::size_t i) const { return probe.streamShouldClose(i); }
};

template<typename ProbeT>
StreamOf(ProbeT&) -> StreamOf<ProbeT>;

}   // namespace KvasirProbe
