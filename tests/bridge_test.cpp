// The probe on two cores: the hand-over between the core its transports run on and the core the Probe runs on
// (src/kvasir_probe/core/Bridge.hpp), and the transports' side of it on a TCP port (TcpChannels.hpp).
//
// The Bridge: what a connection sends reaches the Probe and what the Probe has for it reaches the connection, in
// order and under back-pressure both ways; a connection's end and the Probe's wish to end it cross over; a slot is
// free again only when the Probe's side has let its connection go, and nothing of that connection reaches the next
// one. Then the same with one thread on each side, connections that end at any byte, and the real Probe behind it.
//
// TcpChannels on a port and streams of the test's own: one connection a slot, the others wait; ends by the peer, by
// the probe and by the stack; a close the peer never answers.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <kvasir_probe/core/Bridge.hpp>
#include <kvasir_probe/core/Probe.hpp>
#include <kvasir_probe/core/TcpChannels.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <limits>
#include <span>
#include <string>
#include <test_harness.hpp>
#include <thread>
#include <utility>
#include <vector>

namespace {

using namespace KvasirProbe;
using Kvasir::Test::test;
using Bytes = std::vector<std::byte>;

Bytes counting(std::size_t  length,
               std::uint8_t first) {
    Bytes bytes;
    for(std::size_t i = 0; i != length; ++i) {
        bytes.push_back(static_cast<std::byte>(static_cast<std::uint8_t>(first + i)));
    }
    return bytes;
}

void append(Bytes&                     to,
            std::span<std::byte const> bytes) {
    to.insert(to.end(), bytes.begin(), bytes.end());
}

// ---- the probe's side: what a Probe is to a Bridge, scripted -------------------------------------------------------
template<std::size_t Slots>
struct Channel {
    struct Slot {
        bool  open{};
        bool  closing{};
        Bytes in{};
        Bytes out{};
    };

    std::array<Slot, Slots>  slot{};
    std::vector<std::string> log{};
    bool                     refuse{};
    std::size_t              takeAtMost{std::numeric_limits<std::size_t>::max()};

    bool opened(std::size_t i,
                bool /*routed*/) {
        log.push_back("opened " + std::to_string(i));
        if(refuse) { return false; }
        slot[i]      = Slot{};
        slot[i].open = true;
        return true;
    }

    void closed(std::size_t i) {
        log.push_back("closed " + std::to_string(i));
        slot[i].open = false;
    }

    std::size_t received(std::size_t                i,
                         std::span<std::byte const> bytes) {
        auto const taken = std::min(bytes.size(), takeAtMost);
        if(taken != 0) {
            log.push_back("received " + std::to_string(i) + " " + std::to_string(taken));
        }
        append(slot[i].in, bytes.first(taken));
        return taken;
    }

    [[nodiscard]] std::span<std::byte const> pending(std::size_t i) const { return slot[i].out; }

    void sent(std::size_t i,
              std::size_t n) {
        auto& out = slot[i].out;
        out.erase(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n));
    }

    // as the Probe: only once nothing is pending
    [[nodiscard]] bool shouldClose(std::size_t i) const {
        return slot[i].closing && slot[i].out.empty();
    }
};

// ---- the transport's side, by hand ---------------------------------------------------------------------------------
/// As much of `bytes` as slot `i` takes now: how many.
template<typename BridgeT>
std::size_t push(BridgeT&                   bridge,
                 std::size_t                i,
                 std::span<std::byte const> bytes) {
    std::size_t done{};
    while(done != bytes.size()) {
        auto const into = bridge.receiveInto(i);
        auto const n    = std::min(into.size(), bytes.size() - done);
        if(n == 0) { break; }
        std::copy_n(bytes.begin() + static_cast<std::ptrdiff_t>(done), n, into.begin());
        bridge.received(i, n);
        done += n;
    }
    return done;
}

/// Everything slot `i` has for its connection now, taken.
template<typename BridgeT>
Bytes pull(BridgeT&    bridge,
           std::size_t i) {
    Bytes out;
    for(auto pending = bridge.pending(i); !pending.empty(); pending = bridge.pending(i)) {
        append(out, pending);
        bridge.sent(i, pending.size(), 0);
    }
    return out;
}

using Small = Bridge<2, 16, 16>;

void carries() {
    test("bytes cross both ways, slot by slot; a slot is free again once the probe's side let go");
    Small      bridge;
    Channel<2> channel;
    CHECK(bridge.free(0) && bridge.free(1));
    CHECK(!bridge.serve(channel));
    bridge.opened(1);
    CHECK(bridge.free(0) && !bridge.free(1));
    auto const request = counting(5, 10);
    CHECK_EQ(push(bridge, 1, request), 5U);
    CHECK(bridge.serve(channel));
    CHECK(channel.log == std::vector<std::string>({"opened 1", "received 1 5"}));
    CHECK(channel.slot[1].in == request && channel.slot[0].in.empty());
    CHECK(!bridge.serve(channel));   // nothing new: nothing happened
    channel.slot[1].out = counting(7, 60);
    CHECK(bridge.serve(channel));
    CHECK(channel.slot[1].out.empty());
    CHECK(pull(bridge, 0).empty());
    CHECK(pull(bridge, 1) == counting(7, 60));
    CHECK(!bridge.shouldClose(1));
    // the other slot meanwhile
    bridge.opened(0);
    CHECK_EQ(push(bridge, 0, counting(3, 200)), 3U);
    CHECK(bridge.serve(channel));
    CHECK(channel.slot[0].in == counting(3, 200) && channel.slot[1].in == request);
    // the end
    bridge.closed(1);
    CHECK(!bridge.free(1));   // the probe's side has not seen it
    CHECK(bridge.serve(channel));
    CHECK(channel.log.back() == "closed 1" && !channel.slot[1].open && channel.slot[0].open);
    CHECK(bridge.free(1));
    bridge.closed(1);   // a second time: nothing
    CHECK(!bridge.serve(channel) && bridge.free(1));
}

void lastBytes() {
    test(
      "a connection that began, sent and ended between two looks: opened, given its bytes, closed");
    Small      bridge;
    Channel<2> channel;
    bridge.opened(0);
    CHECK_EQ(push(bridge, 0, counting(4, 1)), 4U);
    bridge.closed(0);
    CHECK(!bridge.free(0));
    CHECK(bridge.serve(channel));
    CHECK(channel.log == std::vector<std::string>({"opened 0", "received 0 4", "closed 0"}));
    CHECK(bridge.free(0));
    // and one that sent nothing
    bridge.opened(0);
    bridge.closed(0);
    CHECK(bridge.serve(channel));
    CHECK_EQ(channel.log.size(), 5U);
    CHECK(channel.log[3] == "opened 0" && channel.log[4] == "closed 0");
    CHECK(bridge.free(0));
}

void refused() {
    test("a connection nobody takes is ended at once, given nothing and never told closed");
    Small      bridge;
    Channel<2> channel;
    channel.refuse = true;
    bridge.opened(0);
    CHECK_EQ(push(bridge, 0, counting(4, 1)), 4U);
    CHECK(!bridge.shouldClose(0));
    CHECK(bridge.serve(channel));
    CHECK(bridge.shouldClose(0));
    CHECK(channel.log == std::vector<std::string>({"opened 0"}));
    bridge.closed(0);
    CHECK(!bridge.shouldClose(0));
    CHECK(bridge.serve(channel));
    CHECK(channel.log == std::vector<std::string>({"opened 0"}));
    CHECK(bridge.free(0));
    // the next one is taken, and gets none of those bytes
    channel.refuse = false;
    bridge.opened(0);
    CHECK(bridge.serve(channel));
    CHECK(channel.slot[0].open && channel.slot[0].in.empty());
    CHECK(!bridge.shouldClose(0));
}

void nothingOfTheOneBefore() {
    test("what a connection left in either pipe never reaches the next one on its slot");
    Small      bridge;
    Channel<2> channel;
    bridge.opened(0);
    CHECK(bridge.serve(channel));
    channel.slot[0].out = counting(12, 100);   // an answer the connection never takes
    channel.takeAtMost  = 0;                   // and a request the probe never gets to
    CHECK_EQ(push(bridge, 0, counting(9, 30)), 9U);
    CHECK(bridge.serve(channel));
    bridge.closed(0);
    CHECK(bridge.serve(channel));
    CHECK(channel.log.back() == "closed 0");
    channel.takeAtMost = std::numeric_limits<std::size_t>::max();
    CHECK(bridge.free(0));
    bridge.opened(0);
    CHECK(pull(bridge, 0).empty());
    CHECK_EQ(push(bridge, 0, counting(2, 77)), 2U);
    CHECK(bridge.serve(channel));
    CHECK(channel.slot[0].in == counting(2, 77));
    CHECK(pull(bridge, 0).empty());
}

void backPressure() {
    test(
      "more than a pipe holds, and a probe that takes a little at a time: all of it, in order, "
      "both ways");
    Small      bridge;
    Channel<2> channel;
    bridge.opened(0);
    auto const  up = counting(100, 3);
    std::size_t pushed{};
    channel.takeAtMost = 5;
    CHECK_EQ(push(bridge, 0, up), 16U);   // the pipe is full
    pushed = 16;
    CHECK(bridge.receiveInto(0).empty());
    for(unsigned round = 0; round != 200 && channel.slot[0].in.size() != up.size(); ++round) {
        static_cast<void>(bridge.serve(channel));
        pushed += push(bridge, 0, std::span{up}.subspan(pushed));
    }
    CHECK(channel.slot[0].in == up);
    // down: an answer of 100 bytes through a pipe of 16, taken seven at a time
    auto const down     = counting(100, 150);
    channel.slot[0].out = down;
    Bytes got;
    for(unsigned round = 0; round != 200 && got.size() != down.size(); ++round) {
        static_cast<void>(bridge.serve(channel));
        auto const pending = bridge.pending(0);
        auto const n       = std::min<std::size_t>(pending.size(), 7);
        append(got, pending.first(n));
        bridge.sent(0, n, 0);
    }
    CHECK(got == down);
    CHECK(channel.slot[0].out.empty());
}

void endsWhenSent() {
    test("the probe ends a connection: its transport hears of it once everything for it went out");
    Small      bridge;
    Channel<2> channel;
    bridge.opened(0);
    CHECK(bridge.serve(channel));
    channel.slot[0].out     = counting(30, 9);   // what it still says: why it ends
    channel.slot[0].closing = true;
    CHECK(bridge.serve(channel));
    CHECK(!bridge.shouldClose(0));
    Bytes got = pull(bridge, 0);
    CHECK(!bridge.shouldClose(0));   // the probe still holds some of it
    CHECK(bridge.serve(channel));
    CHECK(channel.slot[0].out.empty());
    CHECK(!bridge.shouldClose(0));   // in the pipe, not out
    append(got, pull(bridge, 0));
    CHECK(got == counting(30, 9));
    CHECK(bridge.shouldClose(0));
    CHECK(!bridge.shouldClose(1));
    bridge.closed(0);
    CHECK(bridge.serve(channel));
    CHECK(channel.log.back() == "closed 0");
    // the next connection is not ended by what ended that one
    CHECK(bridge.free(0));
    bridge.opened(0);
    CHECK(bridge.serve(channel));
    CHECK(!bridge.shouldClose(0));
}

// ---- the real Probe behind it --------------------------------------------------------------------------------------
void realProbe() {
    test(
      "the Probe behind a Bridge: preambles on both kinds of channel, a session given back at a "
      "close");
    using Core = Probe<SimPlatform>;
    SimPlatform                   platform{};
    Core                          probe{platform};
    Bridge<Core::slots, 256, 256> control;
    Bridge<Core::slots, 64, 256>  stream;
    auto const                    preamble = Preamble::bytes(schemaHash);
    auto const                    expected = Bytes(preamble.begin(), preamble.end());
    for(std::size_t i = 0; i != Core::slots; ++i) {
        control.opened(i);
        CHECK(control.serve(ControlOf{probe}));
        CHECK(pull(control, i) == expected);
        CHECK_EQ(push(control, i, preamble), preamble.size());
        CHECK(control.serve(ControlOf{probe}));
        CHECK(!control.shouldClose(i));
    }
    stream.opened(2);
    CHECK(stream.serve(StreamOf{probe}));
    CHECK(pull(stream, 2) == expected);
    // a preamble of another schema ends the connection
    auto const other = Preamble::bytes(schemaHash ^ 1U);
    stream.opened(0);
    CHECK_EQ(push(stream, 0, other), other.size());
    CHECK(stream.serve(StreamOf{probe}));
    static_cast<void>(pull(stream, 0));
    CHECK(stream.shouldClose(0));
    CHECK(!stream.shouldClose(2));
    stream.closed(0);
    CHECK(stream.serve(StreamOf{probe}));
    // every session is taken: a control slot that ends gives its session back to the one that comes next
    control.closed(1);
    CHECK(control.serve(ControlOf{probe}));
    CHECK(control.free(1));
    control.opened(1);
    CHECK(control.serve(ControlOf{probe}));
    CHECK(pull(control, 1) == expected);
    CHECK(!control.shouldClose(1));
}

void endingsFirst() {
    test(
      "an ending is told before a beginning on any slot: a debugger that takes the place of one on "
      "a higher slot "
      "finds it gone");
    Small      bridge;
    Channel<2> channel;
    bridge.opened(1);
    CHECK(bridge.serve(channel));
    // between two looks: slot 1's connection ends, a new one begins on slot 0 (the transport's free slot)
    bridge.closed(1);
    bridge.opened(0);
    CHECK(bridge.serve(channel));
    CHECK(channel.log == std::vector<std::string>({"opened 1", "closed 1", "opened 0"}));
    // one that began and ended unseen is still opened, given its bytes and closed in that order
    CHECK(bridge.free(1));
    bridge.opened(1);
    CHECK_EQ(push(bridge, 1, counting(3, 9)), 3U);
    bridge.closed(1);
    CHECK(bridge.serve(channel));
    CHECK(channel.log
          == std::vector<std::string>(
            {"opened 1", "closed 1", "opened 0", "opened 1", "received 1 3", "closed 1"}));
}

void dapTakesPlace() {
    test(
      "the Probe behind a Bridge: a USB debugger after a bus reset, on a lower slot than the one "
      "before, is "
      "answered");
    using Core = Probe<SimPlatform>;
    SimPlatform                   platform{};
    Core                          probe{platform};
    Bridge<Core::slots, 256, 256> control;
    auto const&                   route = Cmsis::routeBytes<Cmsis::usbRoute>;
    Bytes      info{std::byte{0x00}, std::byte{0xFE}};   // DAP_Info: the packet count
    auto const first = Core::slots - 1;
    control.opened(first, true);
    CHECK_EQ(push(control, first, route), route.size());
    CHECK_EQ(push(control, first, info), info.size());
    CHECK(control.serve(ControlOf{probe}));
    auto const answer = pull(control, first);
    // every response behind its header (UsbChannels takes it off)
    CHECK(answer.size() == Cmsis::Tcp::headerBytes + 3
          && Bytes(answer.end() - 3, answer.end())
               == (Bytes{std::byte{0x00}, std::byte{0x01}, std::byte{0x04}}));
    // the bus reset ends it; the host's first packet behind it is on the next free slot already
    control.closed(first);
    control.opened(first - 1, true);
    CHECK_EQ(push(control, first - 1, route), route.size());
    CHECK_EQ(push(control, first - 1, info), info.size());
    CHECK(control.serve(ControlOf{probe}));
    CHECK(pull(control, first - 1) == answer);
    CHECK(!control.shouldClose(first - 1));
}

void routeOnlyFromTransport() {
    test(
      "a client of the probe's own port that sends a route itself is not a debugger: the USB "
      "debugger after it is "
      "answered");
    using Core = Probe<SimPlatform>;
    SimPlatform                   platform{};
    Core                          probe{platform};
    Bridge<Core::slots, 256, 256> control;
    auto const&                   route = Cmsis::routeBytes<Cmsis::usbRoute>;
    Bytes                         info{std::byte{0x00}, std::byte{0xFE}};
    control.opened(0);   // the control port: no route of the transport's
    CHECK_EQ(push(control, 0, route), route.size());
    CHECK_EQ(push(control, 0, info), info.size());
    CHECK(control.serve(ControlOf{probe}));
    auto const preamble = Preamble::bytes(schemaHash);
    // a client of the probe's: its preamble, no DAP response
    CHECK(pull(control, 0) == Bytes(preamble.begin(), preamble.end()));
    control.opened(1, true);
    CHECK_EQ(push(control, 1, route), route.size());
    CHECK_EQ(push(control, 1, info), info.size());
    CHECK(control.serve(ControlOf{probe}));
    auto const answer = pull(control, 1);
    CHECK(answer.size() == Cmsis::Tcp::headerBytes + 3
          && Bytes(answer.end() - 3, answer.end())
               == (Bytes{std::byte{0x00}, std::byte{0x01}, std::byte{0x04}}));
    CHECK(!control.shouldClose(1));
}

// ---- one thread on each side ---------------------------------------------------------------------------------------
// The probe's side echoes; the transport's side runs connection after connection on every slot, each sending bytes
// only it sends and ending after a number of echoed bytes (none too) - ended by the peer, or by the probe. Every byte
// a connection gets must be the echo of its own byte at that place.
constexpr std::size_t threadSlots{2};

/// What the two sides leave each other in plain memory, each word in front of the step of the Bridge that hands it
/// over. The Bridge's counters are atomics, and ThreadSanitizer reports no order missing between atomics alone: with
/// one of them in a weaker order it is these words that are read without one (bridge_test_tsan) - and a real Probe
/// has plain memory in their place, the connection's state on either side.
struct Beside {
    struct Slot {
        // the transport's, in front of opened(): which connection begins, and behind how many echoed bytes the probe
        // ends it; in front of closed(): the bytes it sent
        std::uint32_t begins{};
        std::size_t   echoes{};
        std::size_t   sent{};
        // the probe's side's: the connection it wants ended, in front of saying so; the one it is done with, in
        // front of releasing the slot
        std::uint32_t wantsEnded{};
        std::uint32_t letGo{};
    };

    std::array<Slot, threadSlots> slot{};
};

struct Echo {
    struct Slot {
        Bytes         out{};
        std::uint32_t connection{};
        std::size_t   taken{};
        std::size_t   left{};   // what it still echoes; none left: it wants the connection ended
    };

    explicit Echo(Beside& words) : beside{words} {}

    Beside&                       beside;
    std::array<Slot, threadSlots> slot{};
    std::size_t odd{};   // words of the transport's that are not this connection's

    // a connection of an odd number has its route from the transport
    bool opened(std::size_t i,
                bool        routed) {
        auto const& told = beside.slot[i];
        if(told.begins != slot[i].connection + 1U || routed != ((told.begins & 1U) != 0)) { ++odd; }
        slot[i] = Slot{.out = {}, .connection = told.begins, .taken = 0, .left = told.echoes};
        return true;
    }

    void closed(std::size_t i) {
        auto& told = beside.slot[i];
        if(slot[i].taken > told.sent) { ++odd; }
        told.letGo = slot[i].connection;
        slot[i].out.clear();
    }

    std::size_t received(std::size_t                i,
                         std::span<std::byte const> bytes) {
        // a probe with room for 40 bytes of answers
        auto&      mine  = slot[i];
        auto const taken = std::min({bytes.size(), 40 - mine.out.size(), mine.left});
        append(mine.out, bytes.first(taken));
        mine.taken += taken;
        mine.left -= taken;
        return taken;
    }

    [[nodiscard]] std::span<std::byte const> pending(std::size_t i) const { return slot[i].out; }

    void sent(std::size_t i,
              std::size_t n) {
        auto& out = slot[i].out;
        out.erase(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n));
    }

    // (the Bridge asks no more once it was told yes)
    [[nodiscard]] bool shouldClose(std::size_t i) {
        if(slot[i].left != 0 || !slot[i].out.empty()) { return false; }
        beside.slot[i].wantsEnded = slot[i].connection;
        return true;
    }
};

constexpr std::byte byteOf(std::size_t   slot,
                           std::uint32_t connection,
                           std::size_t   at) {
    return static_cast<std::byte>(
      static_cast<std::uint8_t>((std::size_t{connection} * 31U) + (at * 7U) + (slot * 101U) + 1U));
}

struct Peer {
    std::uint32_t connection{};
    bool          open{};
    bool byProbe{};   // the probe ends it, behind `endAfter` echoed bytes; false: the peer does
    std::size_t toSend{};
    std::size_t endAfter{};
    std::size_t sent{};
    std::size_t got{};
};

void twoThreads() {
    test(
      "one thread on each side, 3000 connections a slot that end at any byte, by the peer or by "
      "the probe: each gets its own echo only, and all of it if the probe ends it");
    constexpr std::uint32_t       connections{3000};
    Bridge<threadSlots, 64, 48>   bridge;
    Beside                        beside;
    Echo                          echo{beside};
    std::atomic<bool>             done{};
    std::array<Peer, threadSlots> peers{};
    std::size_t                   wrong{};
    std::size_t   odd{};   // words of the probe's side that are not this connection's
    std::size_t   echoed{};
    std::uint32_t seed{0x1234'5678};
    auto const    draw = [&seed] {
        seed = (seed * 1'664'525U) + 1'013'904'223U;
        return seed >> 8U;
    };
    {
        std::jthread const probeSide{[&] {
            while(!done.load(std::memory_order_acquire)) {
                if(!bridge.serve(echo)) { std::this_thread::yield(); }
            }
        }};
        bool               running = true;
        while(running) {
            running       = false;
            bool progress = false;
            for(std::size_t i = 0; i != threadSlots; ++i) {
                auto& peer = peers[i];
                if(!peer.open) {
                    if(peer.connection == connections) { continue; }
                    running = true;
                    if(!bridge.free(i)) { continue; }
                    if(beside.slot[i].letGo != peer.connection) { ++odd; }
                    ++peer.connection;
                    peer.open             = true;
                    peer.byProbe          = draw() % 2 == 0;
                    peer.toSend           = draw() % 300;
                    peer.endAfter         = peer.toSend == 0 ? 0 : draw() % (peer.toSend + 1);
                    peer.sent             = 0;
                    peer.got              = 0;
                    progress              = true;
                    beside.slot[i].begins = peer.connection;
                    beside.slot[i].echoes
                      = peer.byProbe ? peer.endAfter : std::numeric_limits<std::size_t>::max();
                    bridge.opened(i, (peer.connection & 1U) != 0);
                }
                running = true;
                while(peer.sent != peer.toSend) {
                    auto const into = bridge.receiveInto(i);
                    auto const n    = std::min(into.size(), peer.toSend - peer.sent);
                    if(n == 0) { break; }
                    for(std::size_t k = 0; k != n; ++k) {
                        into[k] = byteOf(i, peer.connection, peer.sent + k);
                    }
                    bridge.received(i, n);
                    peer.sent += n;
                    progress = true;
                }
                for(auto pending = bridge.pending(i); !pending.empty(); pending = bridge.pending(i))
                {
                    for(auto const echoedByte : pending) {
                        if(echoedByte != byteOf(i, peer.connection, peer.got)) { ++wrong; }
                        ++peer.got;
                    }
                    echoed += pending.size();
                    bridge.sent(i, pending.size(), 0);
                    progress = true;
                }
                bool over = !peer.byProbe && peer.got >= peer.endAfter;
                if(peer.byProbe && bridge.shouldClose(i)) {
                    over = true;
                    if(beside.slot[i].wantsEnded != peer.connection || peer.got != peer.endAfter) {
                        ++odd;
                    }
                }
                if(over) {
                    beside.slot[i].sent = peer.sent;
                    bridge.closed(i);
                    peer.open = false;
                    progress  = true;
                }
            }
            if(!progress) { std::this_thread::yield(); }
        }
        done.store(true, std::memory_order_release);
    }
    CHECK_EQ(wrong, 0U);
    CHECK_EQ(odd, 0U);
    CHECK_EQ(echo.odd, 0U);
    CHECK(echoed > connections);   // (most connections wait for bytes of theirs)
    CHECK_EQ(peers[0].connection, connections);
    CHECK_EQ(peers[1].connection, connections);
    static_cast<void>(bridge.serve(echo));
    CHECK(bridge.free(0) && bridge.free(1));
}

// ---- TcpChannels: a port and streams of the test's own -------------------------------------------------------------
struct Wire {
    std::deque<std::byte> fromPeer{};   // what the peer sent and the stack holds
    Bytes                 toPeer{};     // what was handed to the stack
    std::size_t           sendRoom{std::numeric_limits<std::size_t>::max()};
    std::uint32_t         unacknowledged{};   // of toPeer, what the peer has not acknowledged yet
    bool                  peerClosed{};
    bool                  closed{};
    bool                  closeAsked{};
    bool                  aborted{};
    bool                  nodelay{};
    bool                  released{};
};

// what a Kvasir::Net::TcpStream is to TcpChannels
class FakeStream {
public:
    FakeStream() = default;

    explicit FakeStream(Wire& wire) : wire_{&wire} {}

    FakeStream(FakeStream&&) = delete;   // a slot's stream is assigned, never built from another

    FakeStream& operator=(FakeStream&& other) noexcept {
        if(this != &other) {
            reset();
            wire_ = std::exchange(other.wire_, nullptr);
        }
        return *this;
    }

    FakeStream(FakeStream const&)            = delete;
    FakeStream& operator=(FakeStream const&) = delete;

    ~FakeStream() { reset(); }

    void reset() {
        if(wire_ != nullptr) { wire_->released = true; }
        wire_ = nullptr;
    }

    [[nodiscard]] explicit operator bool() const { return wire_ != nullptr; }

    [[nodiscard]] std::span<std::byte> receive(std::span<std::byte> into) {
        auto const n = std::min(into.size(), wire_->fromPeer.size());
        std::copy_n(wire_->fromPeer.begin(), n, into.begin());
        wire_->fromPeer.erase(wire_->fromPeer.begin(),
                              wire_->fromPeer.begin() + static_cast<std::ptrdiff_t>(n));
        return into.first(n);
    }

    std::size_t send(std::span<std::byte const> data) {
        auto const n = std::min(data.size(), wire_->sendRoom);
        append(wire_->toPeer, data.first(n));
        if(wire_->sendRoom != std::numeric_limits<std::size_t>::max()) { wire_->sendRoom -= n; }
        wire_->unacknowledged += static_cast<std::uint32_t>(n);
        return n;
    }

    struct SendDebug {
        std::uint32_t queued{};
    };

    [[nodiscard]] SendDebug sendDebug() const {
        return {.queued = wire_ != nullptr ? wire_->unacknowledged : 0U};
    }

    void close() { wire_->closeAsked = true; }

    void abort() {
        wire_->aborted = true;
        wire_->closed  = true;
    }

    void setNodelay(bool on) { wire_->nodelay = on; }

    [[nodiscard]] bool closed() const { return wire_ == nullptr || wire_->closed; }

    [[nodiscard]] bool peerClosed() const { return wire_ != nullptr && wire_->peerClosed; }

    [[nodiscard]] std::size_t available() const {
        return wire_ != nullptr ? wire_->fromPeer.size() : 0;
    }

private:
    Wire* wire_{};
};

// the stack's accept queue of one port
struct FakePort {
    std::deque<Wire*>* waiting;

    [[nodiscard]] FakeStream take() const {
        if(waiting->empty()) { return FakeStream{}; }
        auto& wire = *waiting->front();
        waiting->pop_front();
        return FakeStream{wire};
    }
};

struct FakeClock {
    using duration   = std::chrono::milliseconds;
    using time_point = std::chrono::time_point<FakeClock, duration>;
};

struct Tick {
    FakeClock::time_point now{};
};

struct TcpBench {
    using Channels = TcpChannels<FakePort, Small, FakeClock>;

    Small             bridge{};
    Channel<2>        channel{};
    std::deque<Wire*> waiting{};
    Channels          channels{FakePort{&waiting}, bridge};
    Tick              tick{};

    /// A pass of the network core's loop, then a look of the probe's side, then a pass again.
    void pass() {
        channels.service(tick);
        static_cast<void>(bridge.serve(channel));
        channels.service(tick);
    }
};

void feed(Wire&        wire,
          Bytes const& bytes) {
    wire.fromPeer.insert(wire.fromPeer.end(), bytes.begin(), bytes.end());
}

void tcpCarries() {
    test("TcpChannels: one connection a slot, bytes both ways, the others wait for a slot");
    std::array<Wire, 4> wires{};   // in front of the bench: its streams let go of them at the end
    TcpBench            bench;
    for(auto& wire : wires) { bench.waiting.push_back(&wire); }
    feed(wires[0], counting(6, 1));
    feed(wires[1], counting(4, 50));
    bench.pass();
    CHECK_EQ(bench.waiting.size(), 2U);   // two slots: two wait
    CHECK_EQ(bench.channels.open(), 2U);
    CHECK(wires[0].nodelay && wires[1].nodelay && !wires[2].nodelay);
    CHECK(bench.channel.slot[0].in == counting(6, 1)
          && bench.channel.slot[1].in == counting(4, 50));
    bench.channel.slot[1].out = counting(40, 90);   // more than the pipe holds
    wires[1].sendRoom         = 25;                 // and than the stack takes at once
    for(unsigned round = 0; round != 8; ++round) { bench.pass(); }
    CHECK(wires[1].toPeer == counting(25, 90));
    wires[1].sendRoom = 100;
    for(unsigned round = 0; round != 8; ++round) { bench.pass(); }
    CHECK(wires[1].toPeer == counting(40, 90) && wires[0].toPeer.empty());
    CHECK_EQ(bench.channels.counts().opened, 2U);
    // the peer of slot 0 ends, with bytes still to read: they are the probe's first
    feed(wires[0], counting(3, 7));
    wires[0].peerClosed = true;
    bench.pass();
    CHECK_EQ(bench.channel.slot[0].in.size(), 9U);
    CHECK(!bench.channel.slot[0].open && wires[0].closeAsked && !wires[0].released);
    CHECK_EQ(bench.channels.counts().endedByPeer, 1U);
    CHECK_EQ(bench.channels.open(), 1U);
    // its close runs: the slot takes nobody yet
    bench.pass();
    CHECK_EQ(bench.waiting.size(), 2U);
    wires[0].closed = true;
    bench.pass();
    CHECK(wires[0].released && !wires[0].aborted);
    CHECK_EQ(bench.waiting.size(), 1U);
    CHECK(wires[2].nodelay && bench.channel.slot[0].open && bench.channel.slot[0].in.empty());
    CHECK_EQ(bench.channels.open(), 2U);
    // a peer that ends with more to read than the pipe holds: no end before the last byte is the probe's
    feed(wires[2], counting(40, 1));
    wires[2].peerClosed = true;
    bench.channels.service(bench.tick);   // the pipe is full, the probe's side has not looked
    bench.channels.service(bench.tick);
    CHECK(!wires[2].fromPeer.empty() && !wires[2].closeAsked);
    CHECK_EQ(bench.channels.counts().endedByPeer, 1U);
    for(unsigned round = 0; round != 8; ++round) { bench.pass(); }
    CHECK(bench.channel.slot[0].in == counting(40, 1) && wires[2].closeAsked);
    CHECK_EQ(bench.channels.counts().endedByPeer, 2U);
}

void tcpClosedFirst() {
    test(
      "TcpChannels: a close the probe began is answered by the peer's FIN, whatever the stack "
      "still waits for");
    std::array<Wire, 3> wires{};   // in front of the bench: its streams let go of them at the end
    TcpBench            bench;
    for(auto& wire : wires) { bench.waiting.push_back(&wire); }
    bench.pass();
    bench.channel.slot[0].out     = counting(10, 5);
    bench.channel.slot[0].closing = true;
    for(unsigned round = 0; round != 4; ++round) { bench.pass(); }
    CHECK(wires[0].toPeer == counting(10, 5) && wires[0].closeAsked && !wires[0].released);
    CHECK_EQ(bench.channels.counts().endedByProbe, 1U);
    // the peer's FIN: the stack does not say closed for seconds yet (it would answer a FIN sent again); the slot
    // does not wait for that, and nothing is reset
    wires[0].peerClosed = true;
    bench.pass();
    CHECK(wires[0].released && !wires[0].aborted && !wires[0].closed);
    CHECK_EQ(bench.channels.counts().resets, 0U);
    CHECK(wires[2].nodelay && bench.channel.slot[0].open);
    bench.tick.now += std::chrono::seconds{60};
    bench.pass();
    CHECK_EQ(bench.channels.counts().resets, 0U);

    test(
      "TcpChannels: the probe and the peer end at once - the peer's FIN was there first, the "
      "stack's word counts");
    // slot 1: the probe's side has said it ends the connection, and the peer's FIN is there before the transport
    // looks - the close is the peer's
    bench.channel.slot[1].closing = true;
    static_cast<void>(bench.bridge.serve(bench.channel));
    wires[1].peerClosed = true;
    bench.pass();
    CHECK(wires[1].closeAsked && !wires[1].released);
    CHECK_EQ(bench.channels.counts().endedByPeer, 1U);
    bench.pass();
    CHECK(!wires[1].released);   // the probe's FIN is not acknowledged yet
    wires[1].closed = true;
    bench.pass();
    CHECK(wires[1].released && !wires[1].aborted);
    CHECK_EQ(bench.channels.counts().resets, 0U);
}

void tcpEnds() {
    test(
      "TcpChannels: ended by the probe after its last bytes, by the stack at once, and a close "
      "never answered");
    std::array<Wire, 4> wires{};   // in front of the bench: its streams let go of them at the end
    TcpBench            bench;
    for(auto& wire : wires) { bench.waiting.push_back(&wire); }
    bench.pass();
    // the probe ends slot 0, with something to say first
    bench.channel.slot[0].out     = counting(20, 5);
    bench.channel.slot[0].closing = true;
    wires[0].sendRoom             = 12;
    for(unsigned round = 0; round != 4; ++round) { bench.pass(); }
    CHECK(wires[0].toPeer == counting(12, 5) && !wires[0].closeAsked);
    wires[0].sendRoom = 100;
    for(unsigned round = 0; round != 4; ++round) { bench.pass(); }
    CHECK(wires[0].toPeer == counting(20, 5) && wires[0].closeAsked);
    CHECK_EQ(bench.channels.counts().endedByProbe, 1U);
    CHECK(!bench.channel.slot[0].open);
    // the peer never answers the close: reset once the grace is over, and the slot is the next one's in that pass
    bench.tick.now += std::chrono::milliseconds{1999};
    bench.pass();
    CHECK(!wires[0].aborted && !wires[2].nodelay);
    bench.tick.now += std::chrono::milliseconds{1};
    bench.pass();
    CHECK(wires[0].aborted && wires[0].released);
    CHECK_EQ(bench.channels.counts().resets, 1U);
    CHECK(wires[2].nodelay && bench.channel.slot[0].open);
    // the stack ends slot 1 (a reset, a timeout): told at once, nothing to wait for - and the slot is the next
    // connection's only once the probe's side has heard of the ending: until then the pipes are the old one's
    wires[1].closed = true;
    bench.channels.service(bench.tick);
    bench.channels.service(bench.tick);
    CHECK(wires[1].released && !wires[3].nodelay);
    CHECK_EQ(bench.waiting.size(), 1U);
    bench.pass();
    CHECK(wires[1].released && !wires[1].closeAsked && !wires[1].aborted);
    CHECK_EQ(bench.channels.counts().endedByPeer, 1U);
    CHECK(!bench.channel.slot[1].open);
    bench.pass();   // (the probe's side hears of the next one at its next look)
    CHECK(wires[3].nodelay && bench.channel.slot[1].open);
    CHECK_EQ(bench.channels.counts().opened, 4U);
    CHECK_EQ(bench.channels.counts().resets, 1U);
}

void tcpEndsUnread() {
    test(
      "TcpChannels: ended by the probe while its peer takes nothing more: the last bytes are "
      "waited "
      "for closeGrace long, the close as long, then the slot is the next one's");
    std::array<Wire, 3> wires{};   // in front of the bench: its streams let go of them at the end
    TcpBench            bench;
    using Channels = TcpBench::Channels;
    for(auto& wire : wires) { bench.waiting.push_back(&wire); }
    bench.pass();
    auto const wait = [&](std::chrono::milliseconds time) {
        bench.tick.now += time;
        bench.pass();
    };
    constexpr std::chrono::milliseconds one{1};
    // a peer that takes nothing for a long time and is wanted keeps its slot
    wires[0].sendRoom         = 0;
    bench.channel.slot[0].out = counting(8, 5);
    wait(std::chrono::minutes{10});
    CHECK(!wires[0].closeAsked);
    bench.channel.slot[0].closing = true;
    wait(one);
    wait(Channels::closeGrace - one);
    CHECK(!wires[0].closeAsked);
    wait(one);
    CHECK(wires[0].closeAsked && !wires[0].aborted && wires[0].toPeer.empty());
    CHECK_EQ(bench.channels.counts().endedByProbe, 1U);
    CHECK(!bench.channel.slot[0].open);
    wait(Channels::closeGrace - one);
    CHECK(!wires[0].aborted && !wires[2].nodelay);
    wait(one);
    CHECK(wires[0].aborted && wires[0].released);
    CHECK(wires[2].nodelay && bench.channel.slot[0].open);
    // the next one on the slot starts its own wait
    wires[2].sendRoom             = 0;
    bench.channel.slot[0].out     = counting(8, 6);
    bench.channel.slot[0].closing = true;
    wait(one);
    wait(Channels::closeGrace - one);
    CHECK(!wires[2].closeAsked);
    wait(one);
    CHECK(wires[2].closeAsked);
}

void tcpSecondDebugger() {
    test(
      "TcpChannels on the debugger port, the real Probe behind: a second debugger is taken and "
      "ended at once, the "
      "first goes on");
    using Core = Probe<SimPlatform>;
    using Wide = Bridge<Core::slots, 256, 256>;
    SimPlatform                            platform{};
    Core                                   probe{platform};
    Wide                                   bridge{};
    std::array<Wire, 2>                    wires{};
    std::deque<Wire*>                      waiting{};
    TcpChannels<FakePort, Wide, FakeClock> dap{FakePort{&waiting},
                                               bridge,
                                               Cmsis::routeBytes<Cmsis::tcpRoute>};
    Tick                                   tick{};
    auto const                             pass = [&] {
        for(unsigned round = 0; round != 4; ++round) {
            dap.service(tick);
            static_cast<void>(bridge.serve(ControlOf{probe}));
        }
    };
    // DAP_Info packet count, behind its header (OpenOCD's cmsis_dap_tcp.c)
    Bytes ask{std::byte{0x44},
              std::byte{0x41},
              std::byte{0x50},
              std::byte{0x00},
              std::byte{0x02},
              std::byte{0x00},
              std::byte{0x01},
              std::byte{0x00},
              std::byte{0x00},
              std::byte{0xFE}};
    for(auto& wire : wires) {
        waiting.push_back(&wire);
        feed(wire, ask);
    }
    pass();
    CHECK(waiting.empty());   // both taken: none waits unanswered in the accept queue
    CHECK(wires[0].toPeer.size() == Cmsis::Tcp::headerBytes + 3 && !wires[0].closeAsked);
    CHECK(wires[1].toPeer.empty() && wires[1].closeAsked);
    wires[0].toPeer.clear();
    feed(wires[0], ask);
    pass();
    CHECK(wires[0].toPeer.size() == Cmsis::Tcp::headerBytes + 3 && !wires[0].closeAsked);
}

void tcpCarriedOut() {
    test(
      "TcpChannels + Bridge::carriedOut: not while bytes wait in the pipe or are unacknowledged, "
      "at "
      "once when the peer has them or the connection ended");
    std::array<Wire, 2> wires{};
    TcpBench            bench;
    for(auto& wire : wires) { bench.waiting.push_back(&wire); }
    bench.pass();
    CHECK(bench.bridge.carriedOut());   // nothing written: nothing to wait for
    // a reply the stack takes only in part: the rest waits in the pipe
    bench.channel.slot[0].out = counting(30, 1);
    wires[0].sendRoom         = 10;
    bench.pass();
    CHECK(wires[0].toPeer == counting(10, 1));
    CHECK(!bench.bridge.carriedOut());
    // all of it with the stack, none acknowledged
    wires[0].sendRoom = 100;
    bench.pass();
    CHECK(wires[0].toPeer == counting(30, 1));
    CHECK(!bench.bridge.carriedOut());
    // acknowledged in part, then whole
    wires[0].unacknowledged = 4;
    bench.pass();
    CHECK(!bench.bridge.carriedOut());
    wires[0].unacknowledged = 0;
    bench.pass();
    CHECK(bench.bridge.carriedOut());
    // bytes on a connection the stack ended: nobody will have them, nothing to wait for
    bench.channel.slot[1].out = counting(8, 9);
    bench.pass();
    CHECK(!bench.bridge.carriedOut());
    wires[1].closed = true;
    bench.pass();
    CHECK(bench.bridge.carriedOut());
}

void sentHoldsFirst() {
    test(
      "Bridge::sent: the pipe emptied with the bytes the transport still holds stored, never "
      "neither");
    Small      bridge;
    Channel<2> channel;
    bridge.opened(0);
    CHECK_EQ(push(bridge, 0, counting(4, 1)), 4U);   // a request; its answer follows
    CHECK(bridge.serve(channel));
    channel.slot[0].out = counting(12, 3);
    CHECK(bridge.serve(channel));
    auto const pending = bridge.pending(0);
    CHECK_EQ(pending.size(), 12U);
    CHECK(!bridge.carriedOut());
    bridge.sent(0, pending.size(), 12);   // all taken by the transport, none with the peer yet
    CHECK(bridge.pending(0).empty());
    CHECK(!bridge.carriedOut());
    bridge.holding(0, 0);   // the peer has them
    CHECK(bridge.carriedOut());
}

}   // namespace

int main() {
    carries();
    lastBytes();
    refused();
    nothingOfTheOneBefore();
    backPressure();
    endsWhenSent();
    realProbe();
    endingsFirst();
    dapTakesPlace();
    routeOnlyFromTransport();
    twoThreads();
    tcpCarries();
    tcpClosedFirst();
    tcpEnds();
    tcpEndsUnread();
    tcpSecondDebugger();
    tcpCarriedOut();
    sentHoldsFirst();
    return Kvasir::Test::report();
}
