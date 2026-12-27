// The ring the clients' streams are fed from (src/kvasir_probe/core/StreamRing.hpp): frames in, each subscriber its
// own cursor; a subscriber that wants every frame holds the producer back until it has acknowledged them and can be
// handed again what it had not, any other skips what it was too slow for, counted; one that ends gets what it had not
// taken, and nothing behind it.
#include <array>
#include <cstddef>
#include <cstdint>
#include <kvasir_probe/core/StreamRing.hpp>
#include <span>
#include <test_harness.hpp>
#include <vector>

namespace {

using Kvasir::Test::test;
using Ring = KvasirProbe::StreamRing<256, 3>;

// a frame as the wire's Frame::append writes it: the body's length in four bytes, low byte first, then `length` bytes
// that count on from `first`
std::vector<std::byte> frame(std::size_t  length,
                             std::uint8_t first) {
    std::vector<std::byte> bytes;
    for(std::size_t i = 0; i != Ring::lengthBytes; ++i) {
        bytes.push_back(static_cast<std::byte>((length >> (8U * i)) & 0xFFU));
    }
    for(std::size_t i = 0; i != length; ++i) {
        bytes.push_back(static_cast<std::byte>(static_cast<std::uint8_t>(first + i)));
    }
    return bytes;
}

// the next frame of `slot`, taken; empty: none
template<typename R = Ring>
std::vector<std::byte> take(R&          ring,
                            std::size_t slot) {
    std::array<std::byte, 256> out{};
    auto const                 n = ring.take(slot, out);
    return {out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n)};
}

// the next frame of `slot`, taken and acknowledged as a client that has it does; empty: none
template<typename R = Ring>
std::vector<std::byte> have(R&          ring,
                            std::size_t slot) {
    auto const position = ring.nextPosition(slot);
    auto       frame    = take(ring, slot);
    if(!frame.empty()) { static_cast<void>(ring.acknowledge(slot, position)); }
    return frame;
}

void inOrder() {
    test("frames come out as they went in, for every subscriber, across the ring's end");
    Ring ring;
    CHECK(!ring.anyOpen());
    ring.subscribe(0, true);
    ring.subscribe(2, true);
    CHECK(ring.subscribed(0) && !ring.subscribed(1) && ring.subscribed(2) && ring.anyOpen());
    CHECK_EQ(ring.nextSize(0), 0U);
    std::uint8_t next{};
    for(unsigned round = 0; round != 200; ++round) {
        std::size_t const length = round % 37;   // an empty body too
        auto const        in     = frame(length, next);
        CHECK(ring.append(in));
        next = static_cast<std::uint8_t>(next + length);
        CHECK_EQ(ring.nextSize(0), in.size());
        CHECK(have(ring, 0) == in);
        // the other subscriber takes every second round, two frames then
        if(round % 2 == 1) {
            auto const before
              = frame((round - 1) % 37,
                      static_cast<std::uint8_t>(next - length - ((round - 1) % 37)));
            CHECK(have(ring, 2) == before);
            CHECK(have(ring, 2) == in);
            CHECK(have(ring, 2).empty());
        }
    }
    CHECK_EQ(ring.takeGap(0), 0U);
    CHECK_EQ(ring.takeGap(2), 0U);
    CHECK(ring.held()
          <= 256U);   // frames stay until their place is needed, never more than the ring
}

void heldBack() {
    test("a subscriber that wants every frame: the room shrinks while it does not take them");
    Ring ring;
    ring.subscribe(0, true);
    CHECK_EQ(ring.room(), 256U);
    auto const big = frame(96, 0);   // 100 bytes
    CHECK(ring.append(big));
    CHECK(ring.append(big));
    CHECK_EQ(ring.room(), 56U);
    CHECK(!ring.append(big));
    CHECK_EQ(ring.held(), 200U);   // nothing changed
    CHECK(ring.append(frame(52, 7)));
    CHECK_EQ(ring.room(), 0U);
    auto const first = ring.nextPosition(0);
    CHECK(take(ring, 0) == big);
    CHECK_EQ(ring.room(), 0U);   // taken is handed to a connection, not had: its place is kept
    CHECK(ring.acknowledge(0, first));
    CHECK_EQ(ring.room(), 100U);
    CHECK(ring.append(big));
    CHECK(have(ring, 0) == big);
    CHECK(have(ring, 0) == frame(52, 7));
    CHECK(have(ring, 0) == big);
    CHECK_EQ(ring.takeGap(0), 0U);

    test("a frame longer than the ring, and one an out is too short for");
    CHECK_EQ(ring.room(), 256U);
    CHECK(!ring.append(frame(253, 0)));
    CHECK(ring.append(big));
    std::array<std::byte, 50> small{};
    CHECK_EQ(ring.take(0, small), 0U);
    CHECK_EQ(ring.nextSize(0), 100U);   // still there
}

void goesBy() {
    test("a subscriber that did not ask for every frame: the oldest go, counted");
    Ring ring;
    ring.subscribe(0, false);
    ring.subscribe(1, true);
    auto const a = frame(96, 1);
    auto const b = frame(96, 2);
    auto const c = frame(96, 3);
    CHECK(ring.append(a) && ring.append(b));
    CHECK(have(ring, 1) == a);
    CHECK(have(ring, 1) == b);
    // the one that holds the producer back has both: room for all of the ring, though the other has taken none
    CHECK_EQ(ring.room(), 256U);
    CHECK(ring.append(c));
    CHECK_EQ(ring.takeGap(0), 100U);   // `a` went by
    CHECK_EQ(ring.takeGap(0), 0U);     // said once
    CHECK(take(ring, 0) == b);
    CHECK(take(ring, 0) == c);
    CHECK(have(ring, 1) == c);
    CHECK(
      !ring.acknowledge(0, 0));   // one that did not ask for every frame has nothing to acknowledge

    test("nobody that holds it back: frames go by everybody that is slow");
    ring.unsubscribe(1);
    for(unsigned i = 0; i != 10; ++i) {
        CHECK(ring.append(frame(96, static_cast<std::uint8_t>(i))));
    }
    CHECK_EQ(ring.takeGap(0), 800U);
    CHECK(take(ring, 0) == frame(96, 8));
    CHECK(take(ring, 0) == frame(96, 9));
    CHECK(take(ring, 0).empty());

    test("a new subscriber gets what comes from now on");
    ring.subscribe(2, true);
    CHECK_EQ(ring.nextSize(2), 0U);
    CHECK(ring.append(a));
    CHECK(have(ring, 2) == a);
}

void acknowledged() {
    test("frames are acknowledged by where they start; one acknowledges all in front of it");
    Ring       ring;
    auto const a = frame(20, 1);   // 24 bytes each
    auto const b = frame(20, 2);
    auto const c = frame(20, 3);
    ring.subscribe(0, true);
    CHECK_EQ(ring.head(), 0U);
    CHECK(ring.append(a) && ring.append(b) && ring.append(c));
    CHECK_EQ(ring.head(), 72U);
    CHECK_EQ(ring.owed(0), 72U);
    CHECK(!ring.acknowledge(0, 0));   // not handed out yet
    CHECK_EQ(ring.nextPosition(0), 0U);
    CHECK(take(ring, 0) == a);
    CHECK(take(ring, 0) == b);
    CHECK_EQ(ring.owed(0), 72U);   // handed out is not had
    CHECK_EQ(ring.nextPosition(0), 48U);
    CHECK(!ring.acknowledge(0, 48));   // `c` is not handed out
    CHECK(!ring.acknowledge(0, 10));   // inside `a`
    CHECK_EQ(ring.room(), 256U - 72U);
    CHECK(ring.acknowledge(0, 24));   // `b`, and `a` with it
    CHECK_EQ(ring.room(), 256U - 24U);
    CHECK_EQ(ring.owed(0), 24U);
    CHECK(!ring.acknowledge(0, 24));   // once
    CHECK(!ring.acknowledge(0, 0));
    CHECK_EQ(ring.room(), 256U - 24U);   // an old acknowledgement gives nothing back
    CHECK_EQ(ring.owed(0), 24U);

    test("what was handed out and not acknowledged is handed out again");
    CHECK(take(ring, 0) == c);
    CHECK(take(ring, 0).empty());
    ring.rewind(0);
    CHECK(take(ring, 0) == c);   // `a` and `b` are had: they do not come again
    ring.rewind(0);
    CHECK(ring.append(a));
    CHECK(take(ring, 0) == c);
    CHECK(take(ring, 0) == a);
    CHECK(ring.acknowledge(0, 72));   // the second `a`, and `c` in front of it
    CHECK_EQ(ring.owed(0), 0U);
    ring.rewind(0);
    CHECK(take(ring, 0).empty());

    test("one that ended and asked for every frame is gone when it has acknowledged its last");
    CHECK(ring.append(b));
    ring.end(0);
    CHECK(ring.append(c));   // behind its end
    CHECK(take(ring, 0) == b);
    CHECK(take(ring, 0).empty());
    CHECK(ring.subscribed(0));   // handed out, not had: its connection may die with it
    ring.rewind(0);
    CHECK(take(ring, 0) == b);
    CHECK(ring.acknowledge(0, 96));
    CHECK(!ring.subscribed(0));
    CHECK_EQ(ring.room(), 256U);
}

void paused() {
    test(
      "a paused subscriber is handed what was there; what comes meanwhile keeps its place for it");
    Ring       ring;
    auto const a = frame(20, 1);   // 24 bytes each
    auto const b = frame(20, 2);
    auto const c = frame(20, 3);
    ring.subscribe(0, true);
    CHECK(ring.append(a));
    ring.pause(0);
    CHECK(ring.append(b));
    CHECK(have(ring, 0) == a);
    CHECK(take(ring, 0).empty());   // `b` came behind the pause
    CHECK(ring.subscribed(0) && ring.anyOpen());
    CHECK_EQ(ring.owed(0), 24U);
    CHECK_EQ(ring.room(), 256U - 24U);
    ring.pause(0);   // paused already: it stays where it was
    CHECK(ring.append(c));
    CHECK(take(ring, 0).empty());
    ring.unpause(0);
    CHECK(have(ring, 0) == b);
    CHECK(have(ring, 0) == c);
    CHECK_EQ(ring.room(), 256U);

    test("one that ended is not paused: it stays ended where it ended");
    ring.subscribe(1, true);
    CHECK(ring.append(a));
    ring.end(1);
    CHECK(ring.append(b));
    ring.pause(1);
    static_cast<void>(have(ring, 0));
    static_cast<void>(have(ring, 0));
    CHECK(have(ring, 1) == a);
    CHECK(!ring.subscribed(1));

    test("one that did not ask for every frame is done with a frame when it took it");
    Ring lossy;
    lossy.subscribe(0, false);
    CHECK(lossy.append(a) && lossy.append(b));
    CHECK(!lossy.acknowledge(0, 0));
    CHECK(take(lossy, 0) == a);
    CHECK(!lossy.acknowledge(0, 0));   // nothing to acknowledge, taken or not
    CHECK_EQ(lossy.owed(0), 24U);
    lossy.end(0);
    CHECK(take(lossy, 0) == b);
    CHECK(!lossy.subscribed(0));   // gone with the last it took
}

void ends() {
    test(
      "a subscriber that ends: what it had not taken is still its, nothing behind it, then it is "
      "gone");
    Ring ring;
    ring.subscribe(0, true);
    ring.subscribe(1, true);
    auto const a = frame(20, 1);
    auto const b = frame(20, 2);
    auto const c = frame(20, 3);
    CHECK(ring.append(a) && ring.append(b));
    ring.end(0);
    CHECK(ring.subscribed(0) && ring.anyOpen());   // the other one takes on
    CHECK(ring.append(c));
    CHECK(have(ring, 0) == a);
    CHECK(ring.subscribed(0));
    CHECK(have(ring, 0) == b);
    CHECK(!ring.subscribed(0));
    CHECK(take(ring, 0).empty());   // `c` came behind its end
    CHECK(have(ring, 1) == a);
    CHECK(have(ring, 1) == b);
    CHECK(have(ring, 1) == c);

    test("one that ends with nothing left to take is gone at once");
    ring.end(1);
    CHECK(!ring.subscribed(1) && !ring.anyOpen());
    ring.end(2);   // never a subscriber: nothing happens
    CHECK(!ring.subscribed(2));

    test("one that asked for every frame and ended: the room is held for what it has not taken");
    Ring       held;
    auto const big = frame(96, 0);   // 100 bytes
    held.subscribe(0, true);
    CHECK(held.append(big) && held.append(big));
    held.end(0);
    CHECK(!held.anyOpen());
    CHECK_EQ(held.room(), 56U);
    CHECK(!held.append(big));
    CHECK(have(held, 0) == big);
    CHECK(have(held, 0) == big);
    CHECK(!held.subscribed(0));
    CHECK_EQ(held.room(), 256U);

    test("one that did not and ended: its frames go by it, and it is gone with the last of them");
    Ring lossy;
    lossy.subscribe(0, false);
    CHECK(lossy.append(big) && lossy.append(big));
    lossy.end(0);
    CHECK(lossy.subscribed(0));
    CHECK(lossy.append(big));   // 300 bytes: the oldest goes
    CHECK(lossy.subscribed(0));
    CHECK(lossy.append(big));   // and the second: nothing is left for it
    CHECK(!lossy.subscribed(0));
    CHECK(take(lossy, 0).empty());
}

// A ring of any size, not only a power of two (the probe's takes the RAM its image has left): every frame and every
// header across the storage's end, at every byte of it, comes out whole, acknowledged as it went.
void anySize() {
    test(
      "a ring whose size is no power of two: frames and their headers across its end at every "
      "byte");
    KvasirProbe::StreamRing<253, 2> ring;
    ring.subscribe(0, true);
    std::uint8_t next{};
    bool         whole{true};
    for(unsigned round = 0; round != 2000; ++round) {
        std::size_t const length = (round * 7U) % 41;
        auto const        in     = frame(length, next);
        next                     = static_cast<std::uint8_t>(next + length);
        whole                    = whole && ring.append(in) && have(ring, 0) == in;
    }
    CHECK(whole);
    CHECK_EQ(ring.takeGap(0), 0U);
    test(
      "and a lossless subscriber holds the producer back at the ring's own size, not at a power of "
      "two");
    KvasirProbe::StreamRing<253, 2> held;
    held.subscribe(0, true);
    std::size_t appended{};
    while(held.append(frame(7, 0))) { appended += 7 + Ring::lengthBytes; }
    CHECK(appended <= 253U && appended + 7 + Ring::lengthBytes > 253U);
    CHECK_EQ(held.room(), 253U - appended);
    test(
      "and one that did not ask for every frame and lags: what it gets is whole frames, oldest "
      "gone first");
    KvasirProbe::StreamRing<253, 2> lagging;
    lagging.subscribe(1, false);
    bool         intact{true};
    std::uint8_t first{};
    for(unsigned round = 0; round != 500; ++round) {
        std::size_t const length = (round * 5U) % 23;
        CHECK(lagging.append(frame(length, first)));
        first = static_cast<std::uint8_t>(first + length);
        if(round % 7 == 0) {
            // every frame it takes is one that went in: its length bytes and a body that counts on
            auto const got = take(lagging, 1);
            if(got.size() < Ring::lengthBytes) { continue; }
            std::size_t body{};
            for(std::size_t i = 0; i != Ring::lengthBytes; ++i) {
                body |= std::to_integer<std::size_t>(got[i]) << (8U * i);
            }
            intact = intact && body == got.size() - Ring::lengthBytes;
            for(std::size_t i = Ring::lengthBytes + 1; i < got.size(); ++i) {
                intact = intact
                      && got[i]
                           == static_cast<std::byte>(
                             static_cast<std::uint8_t>(std::to_integer<unsigned>(got[i - 1]) + 1U));
            }
        }
    }
    CHECK(intact);
    CHECK(lagging.takeGap(1) != 0U);
}

}   // namespace

int main() {
    inOrder();
    anySize();
    heldBack();
    goesBy();
    acknowledged();
    paused();
    ends();
    return Kvasir::Test::report();
}
