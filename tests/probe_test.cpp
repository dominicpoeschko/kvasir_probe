// The probe between its transports and its Service (src/kvasir_probe/core/Probe.hpp), byte for byte, on the simulated
// platform. The client's side of every exchange is uc_log's test client (tests/support/ProbeTestClient.hpp: its
// ClientSession with a PC's containers, HostWire), as the printer encodes it: the preambles, requests that arrive in pieces, answers that wait for room, what ends a
// connection, and the stream channels with the events of the other sessions and the RTT pump's blocks; a wait whose
// answer comes later, and a profile's blocks.
#include "LogRing.hpp"
//
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir_probe/core/Probe.hpp>
#include <kvasir_probe/sim/SimFlashHost.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <ranges>
#include <span>
#include <support/ProbeTestClient.hpp>
#include <test_harness.hpp>
#include <uc_log/probe/HostWire.hpp>
#include <uc_log/probe/Session.hpp>
#include <variant>
#include <vector>

namespace {

using namespace KvasirProbe;
using Kvasir::Test::test;
using H      = uc_log::probe::HostWire;
using Client = uc_log_test_probe::TestClient<H>;
using KvasirProbeTest::LogRing;
using uc_log::probe::Greeting;
namespace si = mp_units::si;

constexpr std::uint32_t ram = SimPlatform::ramBase;

struct Bench {
    SimPlatform        platform{};
    Probe<SimPlatform> probe{platform};
    Client             wire{};   // every slot's requests: one run of tags

    /// Everything pending on control slot `c`, taken.
    std::vector<std::byte> controlOut(std::size_t c) {
        auto const             pending = probe.controlPending(c);
        std::vector<std::byte> out(pending.begin(), pending.end());
        probe.controlSent(c, out.size());
        return out;
    }

    std::vector<std::byte> streamOut(std::size_t s) {
        auto const             pending = probe.streamPending(s);
        std::vector<std::byte> out(pending.begin(), pending.end());
        probe.streamSent(s, out.size());
        return out;
    }

    template<typename Request>
    std::vector<std::byte> framed(Request const& request) {
        auto bytes = wire.request(request);
        CHECK(!bytes.empty());
        return bytes;
    }

    /// The tag of the last request framed.
    [[nodiscard]] std::uint32_t tag() const { return wire.tag(); }

    /// Opens control slot `c` and exchanges the preambles.
    void connect(std::size_t c) {
        CHECK(probe.controlOpened(c));
        CHECK(Client::greeting(controlOut(c)) == Greeting::same);
        auto const mine = Client::preamble();
        CHECK_EQ(probe.controlReceived(c, mine), mine.size());
    }

    /// One request on slot `c`, its answer taken.
    template<typename Request>
    std::optional<H::Answer> ask(std::size_t    c,
                                 Request const& request) {
        auto const bytes = framed(request);
        CHECK_EQ(probe.controlReceived(c, bytes), bytes.size());
        return answer(controlOut(c));
    }

    /// The one answer in `bytes`.
    static std::optional<H::Answer> answer(std::vector<std::byte> const& bytes) {
        return Client::answer(bytes);
    }

    /// Connected, said hello, attached: the session's id.
    std::uint16_t client(std::size_t c,
                         char const* name) {
        connect(c);
        auto const welcome = ask(c, H::Hello{.client = name});
        CHECK(welcome && welcome->result && std::holds_alternative<H::Welcome>(*welcome->result));
        auto const attached = ask(
          c,
          H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>});
        CHECK(attached && attached->result
              && std::holds_alternative<H::Attached>(*attached->result));
        return welcome && welcome->result ? std::get<H::Welcome>(*welcome->result).session
                                          : std::uint16_t{};
    }

    /// Opens stream slot `s` for `session`; what the probe sent first is taken.
    void openStream(std::size_t   s,
                    std::uint16_t session) {
        probe.streamOpened(s);
        CHECK(Client::greeting(streamOut(s)) == Greeting::same);
        auto const bytes = wire.openStream(session);
        CHECK_EQ(probe.streamReceived(s, bytes), bytes.size());
        if(probe.streamShouldClose(s)) { return; }
        auto const first = blocks(s);
        CHECK(first.size() == 1 && std::holds_alternative<H::StreamOpened>(first[0].body)
              && std::get<H::StreamOpened>(first[0].body).session == session);
    }

    /// Every block pending on stream slot `s`, taken off the wire - and not acknowledged.
    std::vector<H::Block> received(std::size_t s) {
        auto out = Client::blocks(streamOut(s));
        CHECK(out.has_value());
        return out.value_or(std::vector<H::Block>{});
    }

    /// The client of stream slot `s` has the pump's block at `position` and all in front of it.
    void acknowledge(std::size_t   s,
                     std::uint64_t position) {
        auto const bytes = Client::ack(position);
        CHECK_EQ(probe.streamReceived(s, bytes), bytes.size());
    }

    /// Every block pending on stream slot `s`, as a client that has them: the last of the pump's is acknowledged.
    std::vector<H::Block> blocks(std::size_t s) {
        auto out = received(s);
        for(auto const& block : out | std::views::reverse) {
            if(auto const position = block.position) {
                acknowledge(s, *position);
                break;
            }
        }
        return out;
    }
};

// The ring bytes in `blocks` are the log's from byte `next` on, block behind block; `next` is moved behind them.
// `sessionAt`: the byte of the log the pump's session began with (its blocks count from there) - moved where a
// session begins in `blocks`.
bool follows(std::vector<H::Block> const& blocks,
             std::uint32_t&               next,
             std::uint32_t&               sessionAt) {
    for(auto const& block : blocks) {
        if(std::holds_alternative<H::RttSession>(block.body)) { sessionAt = next; }
        auto const* const data = std::get_if<H::RttData>(&block.body);
        if(data == nullptr) { continue; }
        if(data->ring != 0 || data->offset != next - sessionAt) { return false; }
        for(auto const byte : data->data) {
            if(byte != static_cast<std::byte>(static_cast<std::uint8_t>(next))) { return false; }
            ++next;
        }
    }
    return true;
}

// The same in a session that began with the log's first byte.
bool follows(std::vector<H::Block> const& blocks,
             std::uint32_t&               next) {
    std::uint32_t sessionAt{};
    return follows(blocks, next, sessionAt);
}

H::Access readOf(std::uint32_t address,
                 std::uint32_t size) {
    H::Access access{};
    access.ops.push_back(AccessOp{.kind = AccessKind::read, .address = address, .size = size});
    return access;
}

void hello() {
    test("a client: the preambles, then a request in pieces, and its answer");
    Bench b;
    b.connect(0);
    auto const bytes = b.framed(H::Hello{.client = "printer"});
    for(auto const byte : bytes) {
        CHECK(b.probe.controlPending(0).empty());
        CHECK_EQ(b.probe.controlReceived(0, std::span{&byte, 1}), 1U);
    }
    auto const answer = Bench::answer(b.controlOut(0));
    CHECK(answer && answer->tag == b.tag() && answer->result
          && std::holds_alternative<H::Welcome>(*answer->result));
    if(answer && answer->result) {
        auto const& welcome = std::get<H::Welcome>(*answer->result);
        CHECK(welcome.serial == SimPlatform::serial() && welcome.build == SimPlatform::firstBuild
              && welcome.session != 0);
    }
    CHECK(!b.probe.controlShouldClose(0));

    test("the preamble and the first request in one piece");
    CHECK(b.probe.controlOpened(1));
    b.controlOut(1);
    auto       both    = Client::preamble();
    auto const request = b.framed(H::Hello{.client = "second"});
    both.insert(both.end(), request.begin(), request.end());
    CHECK_EQ(b.probe.controlReceived(1, both), both.size());
    CHECK(Bench::answer(b.controlOut(1)).has_value());
}

void notThisProtocol() {
    test("another schema: the probe's preamble, and nothing more");
    {
        Bench b;
        CHECK(b.probe.controlOpened(0));
        auto const other = Client::preamble(schemaHash ^ 1U);
        CHECK_EQ(b.probe.controlReceived(0, other), other.size());
        CHECK(!b.probe.controlShouldClose(0));   // its own preamble has not gone out yet
        CHECK(Client::greeting(b.controlOut(0)) == Greeting::same);
        CHECK(b.probe.controlShouldClose(0));
        auto const request = b.framed(H::Hello{.client = "x"});
        b.probe.controlReceived(0, request);
        CHECK(b.probe.controlPending(0).empty());
        b.probe.controlClosed(0);
        CHECK(!b.probe.controlShouldClose(0));
    }
    test("a frame longer than a frame may be");
    {
        Bench b;
        b.connect(0);
        std::array<std::byte, 4> const length{std::byte{0x01},
                                              std::byte{0x18},
                                              std::byte{0},
                                              std::byte{0}};
        b.probe.controlReceived(0, length);
        CHECK(b.probe.controlShouldClose(0));
    }
    test("a body that is no request: closed after the answers before it have gone out");
    {
        Bench b;
        b.connect(0);
        auto bytes = b.framed(H::Hello{.client = "x"});
        auto bad   = b.framed(H::Status{});
        bad[8]     = std::byte{0xEE};   // the request's kind
        bytes.insert(bytes.end(), bad.begin(), bad.end());
        auto const after = b.framed(H::Status{});
        bytes.insert(bytes.end(), after.begin(), after.end());
        b.probe.controlReceived(0, bytes);
        CHECK(!b.probe.controlShouldClose(0));
        auto const out    = b.controlOut(0);
        auto const answer = Bench::answer(out);
        CHECK(answer && answer->result && std::holds_alternative<H::Welcome>(*answer->result));
        CHECK(b.probe.controlShouldClose(0));
    }
}

void waitsForRoom() {
    test("answers nobody takes: the third long read waits until there is room for its answer");
    Bench b;
    b.client(0, "a");
    for(std::uint32_t i = 0; i != 3U * Limit::accessBytes; i += 4) {
        b.platform.ram.setWord(ram + i, i);
    }
    constexpr auto               chunk = static_cast<std::uint32_t>(Limit::accessBytes);
    std::vector<std::byte>       bytes;
    std::array<std::uint32_t, 3> tags{};
    for(std::uint32_t i = 0; i != 3; ++i) {
        auto const r = b.framed(readOf(ram + i * chunk, chunk));
        tags[i]      = b.tag();
        bytes.insert(bytes.end(), r.begin(), r.end());
    }
    auto const memoryReadsBefore = b.platform.port0.memoryReads;
    CHECK_EQ(b.probe.controlReceived(0, bytes), bytes.size());
    auto const twoReads = b.platform.port0.memoryReads - memoryReadsBefore;
    // two answers are pending, and the third request has not been carried out
    auto const two = Client::answers(b.probe.controlPending(0)).value_or(std::vector<H::Answer>{});
    CHECK(two.size() == 2 && two[0].tag == tags[0] && two[1].tag == tags[1]);
    // the first answer goes out: room for the third
    b.probe.controlSent(0, two.empty() ? 0 : Frame::packedSize(two[0]));
    CHECK(b.platform.port0.memoryReads - memoryReadsBefore > twoReads);
    auto const rest = Client::answers(b.probe.controlPending(0)).value_or(std::vector<H::Answer>{});
    CHECK(rest.size() == 2 && rest[0].tag == tags[1]);
    auto const third = rest.size() == 2 ? rest[1] : H::Answer{};
    CHECK(third.tag == tags[2] && third.result
          && std::holds_alternative<H::Accessed>(*third.result));
    if(third.result) {
        auto const& data = std::get<H::Accessed>(*third.result).data;
        CHECK(data.size() == Limit::accessBytes && data[0] == std::byte{0}
              && data[1] == static_cast<std::byte>((2U * Limit::accessBytes) >> 8U));
    }
}

void manyClients() {
    test(
      "as many clients as there are slots, each its own session; a slot is free again when its "
      "client is gone");
    Bench                                      b;
    std::array<std::uint16_t, Limit::sessions> ids{};
    for(std::size_t c = 0; c != ids.size(); ++c) { ids[c] = b.client(c, "c"); }
    for(std::size_t c = 1; c != ids.size(); ++c) { CHECK(ids[c] != ids[0]); }
    auto const status = b.ask(3, H::Status{});
    CHECK(status && status->result
          && std::get<H::ProbeStatus>(*status->result).sessions == Limit::sessions);
    CHECK_EQ(b.platform.target.wakeUps, 1U);
    b.probe.controlClosed(2);
    auto const again = b.client(2, "new");
    CHECK(again != ids[2]);
}

void streams() {
    test("a stream: what the other sessions do, not its own session's doing");
    Bench      b;
    auto const a = b.client(0, "first");
    b.openStream(0, a);
    auto const other = b.client(1, "second");
    b.openStream(1, other);
    {
        auto const told = b.blocks(0);
        // the second client joined and attached
        CHECK(told.size() == 2);
        if(told.size() == 2) {
            auto const* const joined   = std::get_if<H::SessionEvent>(&told[0].body);
            auto const* const attached = std::get_if<H::SessionEvent>(&told[1].body);
            CHECK(joined != nullptr && joined->what == SessionChange::joined
                  && joined->session == other && joined->client == "second");
            CHECK(attached != nullptr && attached->what == SessionChange::attached);
            CHECK(told[0].at < told[1].at);
        }
        CHECK(b.blocks(1).empty());
    }

    test("a reset by one client: its begin and end for the others, the core's word for all");
    auto const reset = b.ask(
      1,
      H::Reset{.kind = ResetKind::system, .haltAtVector = false, .low = Millis{0}, .before = {}});
    CHECK(reset && reset->result.has_value());
    {
        auto const first = b.blocks(0);
        CHECK(first.size() == 3);
        if(first.size() == 3) {
            CHECK(std::holds_alternative<H::SessionEvent>(first[0].body)
                  && std::get<H::SessionEvent>(first[0].body).what == SessionChange::resetBegin);
            CHECK(std::holds_alternative<H::SessionEvent>(first[1].body)
                  && std::get<H::SessionEvent>(first[1].body).what == SessionChange::resetEnd);
            CHECK(std::holds_alternative<H::TargetEvent>(first[2].body)
                  && std::get<H::TargetEvent>(first[2].body).what == TargetChange::resetSeen);
        }
        auto const second = b.blocks(1);
        CHECK(second.size() == 1 && std::holds_alternative<H::TargetEvent>(second[0].body));
    }

    test("a client that goes: told to the others, and its stream is closed");
    b.probe.controlClosed(1);
    CHECK(b.probe.streamShouldClose(1));
    {
        auto const told = b.blocks(0);
        CHECK(told.size() == 1 && std::holds_alternative<H::SessionEvent>(told[0].body)
              && std::get<H::SessionEvent>(told[0].body).what == SessionChange::left);
    }

    test("a stream for a session nobody has, and one of another schema");
    b.openStream(2, 0x7777);
    CHECK(b.probe.streamShouldClose(2));
    b.probe.streamOpened(3);
    b.streamOut(3);
    auto const otherSchema = Client::preamble(schemaHash + 1);
    b.probe.streamReceived(3, otherSchema);
    CHECK(b.probe.streamShouldClose(3));

    test("a stream nobody reads: what does not fit is counted, and the probe goes on");
    for(unsigned i = 0; i != 200; ++i) {
        b.platform.core0.reset();
        CHECK(b.ask(0, H::CoreStatus{}).has_value());
        CHECK(b.ask(0, H::Detach{}).has_value());   // nothing to tell its own stream
    }
    Bench      full;
    auto const x = full.client(0, "x");
    full.openStream(0, x);
    auto const y = full.client(1, "y");
    static_cast<void>(y);
    full.blocks(0);
    for(unsigned i = 0; i != 100; ++i) {
        CHECK(full.ask(1, H::Detach{}).has_value());
        CHECK(
          full
            .ask(
              1,
              H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
            .has_value());
    }
    CHECK(full.probe.blocksLost() != 0);
    CHECK(full.probe.streamPending(0).size() <= Probe<SimPlatform>::streamOutBytes);
    CHECK(!full.blocks(0).empty());
}

void rtt() {
    test("RTT: the pump's blocks on the stream channel of the client that opened it");
    Bench      b;
    LogRing    ring{b.platform.ram};
    auto const a = b.client(0, "a");
    b.openStream(0, a);
    auto const opened = b.ask(0,
                              H::RttOpen{.block    = LogRing::block,
                                         .buffers  = 1,
                                         .epoch    = 0,
                                         .lossless = true,
                                         .resume   = {}});
    CHECK(opened && opened->result && std::holds_alternative<H::RttOpened>(*opened->result));
    CHECK(ring.log(300));
    while(b.probe.work()) {}
    std::uint32_t next{};
    {
        auto const told = b.blocks(0);
        CHECK(told.size() == 1 && std::holds_alternative<H::RttData>(told[0].body));
        CHECK(follows(told, next) && next == 300);
    }

    test("it reads nothing for a while: the pump waits for it, and no byte is missing afterwards");
    for(unsigned i = 0; i != 500 && ring.log(1000); ++i) {
        while(b.probe.work()) {}
    }
    // what stands between the firmware and a client that does not read: the target's ring, the probe's stream ring
    // and the channel's own buffer
    CHECK(ring.logged > 60'000 && ring.logged < 80'000);
    CHECK(b.probe.streamPending(0).size() <= Probe<SimPlatform>::streamOutBytes);
    for(unsigned rounds = 0; rounds != 1000; ++rounds) {
        auto const told = b.blocks(0);
        if(told.empty()) { break; }
        CHECK(follows(told, next));
        while(b.probe.work()) {}
    }
    CHECK_EQ(next, ring.logged);

    test(
      "a second client that did not ask for every byte and reads nothing: blocks go by it, and it "
      "is "
      "told so in front of the next block it gets");
    auto const second = b.client(1, "b");
    b.openStream(1, second);
    auto const joined = b.ask(1,
                              H::RttOpen{.block    = LogRing::block,
                                         .buffers  = 1,
                                         .epoch    = 0,
                                         .lossless = false,
                                         .resume   = {}});
    CHECK(joined && joined->result && std::holds_alternative<H::RttOpened>(*joined->result));
    std::uint32_t slow = ring.logged;
    if(joined && joined->result) {
        auto const& told = std::get<H::RttOpened>(*joined->result).told;
        CHECK(told.size() == 1 && told[0] == ring.logged);
    }
    for(unsigned i = 0; i != 200; ++i) {
        CHECK(ring.log(1000));
        while(b.probe.work()) {}
        for(unsigned rounds = 0; rounds != 1000; ++rounds) {
            auto const told = b.blocks(0);   // (with what the second client did, as session events)
            if(told.empty()) { break; }
            CHECK(follows(told, next));
            while(b.probe.work()) {}
        }
    }
    CHECK_EQ(next, ring.logged);   // the one that reads misses nothing by the other
    // what its channel had room for is still there: the oldest blocks
    auto const oldest = b.blocks(1);
    CHECK(!oldest.empty() && follows(oldest, slow) && slow < ring.logged - 100'000);
    // then how much went by, and the newest blocks behind that
    auto const newest = b.blocks(1);
    CHECK(newest.size() >= 2);
    if(newest.size() >= 2) {
        auto const* const gap  = std::get_if<H::RttEvent>(&newest[0].body);
        auto const* const data = std::get_if<H::RttData>(&newest[1].body);
        CHECK(gap != nullptr && gap->what == RttChange::gap && gap->bytes > 100'000);
        CHECK(data != nullptr && data->offset > slow + 100'000);
        if(data != nullptr) { slow = data->offset; }
        CHECK(follows(newest, slow));
    }
    for(unsigned rounds = 0; rounds != 1000; ++rounds) {
        auto const told = b.blocks(1);
        if(told.empty()) { break; }
        for(auto const& block : told) {
            CHECK(!std::holds_alternative<H::RttEvent>(block.body));   // said once
        }
        CHECK(follows(told, slow));
    }
    CHECK_EQ(slow, ring.logged);

    test(
      "blocks carry where they stand in the pump's stream; what a session tells besides does not");
    {
        CHECK(ring.log(10));
        while(b.probe.work()) {}
        auto const mine = b.blocks(0);
        CHECK(!mine.empty() && mine.back().position.has_value() && follows(mine, next));
        auto const theirs = b.blocks(1);
        CHECK(follows(theirs, slow));
        auto const third = b.client(2, "c");   // its joining is told to the others' streams
        static_cast<void>(third);
        auto const told = b.blocks(0);
        CHECK(told.size() == 2 && !told[0].position.has_value() && !told[1].position.has_value());
        static_cast<void>(b.blocks(1));
        b.probe.controlClosed(2);
        static_cast<void>(b.blocks(0));
        static_cast<void>(b.blocks(1));
    }

    test("the client that opened RTT goes: its stream is closed, the other reads on");
    b.probe.controlClosed(0);
    CHECK(b.probe.streamShouldClose(0));
    CHECK(ring.log(100));
    while(b.probe.work()) {}
    {
        auto const told = b.blocks(1);
        CHECK(follows(told, slow) && slow == ring.logged);
    }
}

void rttAcrossConnections() {
    test(
      "a connection dies with blocks on their way: the next one names the token and goes on behind "
      "the last block its client had");
    Bench      b;
    LogRing    ring{b.platform.ram};
    auto const a = b.client(0, "a");
    b.openStream(0, a);
    auto const opened = b.ask(0,
                              H::RttOpen{.block    = LogRing::block,
                                         .buffers  = 1,
                                         .epoch    = 0,
                                         .lossless = true,
                                         .resume   = {}});
    CHECK(opened && opened->result && std::holds_alternative<H::RttOpened>(*opened->result));
    if(!opened || !opened->result) { return; }
    auto const token = std::get<H::RttOpened>(*opened->result).token;
    CHECK(token != 0);
    CHECK(ring.log(300));
    while(b.probe.work()) {}
    std::uint32_t next{};
    std::uint32_t sessionAt{};
    auto const    had
      = b.received(0);   // the client has this block, its acknowledgement never arrives
    CHECK(had.size() == 1 && had[0].position.has_value() && follows(had, next, sessionAt)
          && next == 300);
    CHECK(ring.log(500));
    while(b.probe.work()) {}   // this one is in the channel when the connection dies
    b.probe.controlClosed(0);
    b.probe.streamClosed(0);
    CHECK(ring.log(200));
    // its connection went with RTT open: the probe reads on into its place while it is away
    CHECK(b.probe.work());
    while(b.probe.work()) {}
    if(had.size() != 1) { return; }

    auto const again = b.client(1, "a");
    b.openStream(1, again);
    auto const back = b.ask(1,
                            H::RttOpen{
                              .block    = LogRing::block,
                              .buffers  = 1,
                              .epoch    = 0,
                              .lossless = true,
                              .resume   = RttResume{.token = token, .last = had[0].position}
    });
    CHECK(back && back->result && std::holds_alternative<H::RttOpened>(*back->result)
          && std::get<H::RttOpened>(*back->result).resumed
          && std::get<H::RttOpened>(*back->result).session == 1);
    while(b.probe.work()) {}
    unsigned sessions{};
    for(unsigned rounds = 0; rounds != 100; ++rounds) {
        auto const told = b.blocks(1);
        if(told.empty()) { break; }
        for(auto const& block : told) {
            if(std::holds_alternative<H::RttSession>(block.body)) { ++sessions; }
        }
        CHECK(follows(told, next, sessionAt));
        while(b.probe.work()) {}
    }
    CHECK_EQ(next, ring.logged);   // every byte, none twice
    // the block that was on its way came again, then what the pump read while it was away - in the same session
    CHECK(sessions == 0 && sessionAt == 0);

    test(
      "acknowledged blocks free the pump's ring: a client that has what it is sent never holds it "
      "back");
    for(unsigned i = 0; i != 300; ++i) {
        CHECK(ring.log(1000));
        while(b.probe.work()) {}
        for(unsigned rounds = 0; rounds != 100; ++rounds) {
            auto const told = b.blocks(1);
            if(told.empty()) { break; }
            CHECK(follows(told, next, sessionAt));
            while(b.probe.work()) {}
        }
    }
    CHECK_EQ(next, ring.logged);

    test("what is no acknowledgement on a stream channel ends that connection");
    {
        std::vector<std::byte> junk;
        CHECK(Frame::append(
          junk,
          H::StreamOpen{.session = again}));   // (two bytes: no StreamAck is that short)
        CHECK_EQ(b.probe.streamReceived(1, junk), junk.size());
        CHECK(b.probe.streamShouldClose(1) || !b.probe.streamPending(1).empty());
        static_cast<void>(b.streamOut(1));
        CHECK(b.probe.streamShouldClose(1));
    }

    test("one that takes them and acknowledges none does: its blocks keep their place");
    Bench      held;
    LogRing    heldRing{held.platform.ram};
    auto const h = held.client(0, "h");
    held.openStream(0, h);
    CHECK(held
            .ask(0,
                 H::RttOpen{.block    = LogRing::block,
                            .buffers  = 1,
                            .epoch    = 0,
                            .lossless = true,
                            .resume   = {}})
            .has_value());
    for(unsigned i = 0; i != 500 && heldRing.log(1000); ++i) {
        while(held.probe.work()) {}
        static_cast<void>(held.received(0));   // taken off the wire, never acknowledged
    }
    CHECK(heldRing.logged > 60'000 && heldRing.logged < 80'000);
}

// A client whose host takes nothing any more, its connections still there: what waits to go out on its stream is
// dropped with it, or the channel would never be asked to end.
void rttStoodStill() {
    test(
      "a stream nobody takes a byte of while another client reads: ended after "
      "Service::stalledLimit, the other one has every byte");
    constexpr H::RttOpen open{.block    = LogRing::block,
                              .buffers  = 1,
                              .epoch    = 0,
                              .lossless = true,
                              .resume   = {}};
    Bench                b;
    LogRing              ring{b.platform.ram};
    b.openStream(0, b.client(0, "hangs"));
    b.openStream(1, b.client(1, "reads"));
    CHECK(b.ask(0, open).has_value() && b.ask(1, open).has_value());
    std::uint32_t next{};
    auto const    reads = [&] {
        for(unsigned round = 0; round != 200; ++round) {
            while(b.probe.work()) {}
            auto const told = b.blocks(1);
            if(told.empty()) { return; }
            CHECK(follows(told, next));
        }
    };
    for(unsigned i = 0; i != 500 && ring.log(1000); ++i) { reads(); }
    CHECK(next < ring.logged);   // the target waits
    CHECK(!b.probe.streamPending(0).empty());
    CHECK(!b.probe.streamShouldClose(0));
    b.platform.wait(Service<SimPlatform>::stalledLimit + std::chrono::seconds{1});
    reads();
    CHECK(b.probe.streamShouldClose(0) && !b.probe.streamShouldClose(1));
    CHECK_EQ(next, ring.logged);
}

// The answers in `bytes`, one behind the other.
std::vector<H::Answer> answers(std::vector<std::byte> const& bytes) {
    auto out = Client::answers(bytes);
    CHECK(out.has_value());
    return out.value_or(std::vector<H::Answer>{});
}

H::Wait changed(std::uint32_t address,
                Millis        timeout) {
    return H::Wait{.address = address,
                   .size    = 4,
                   .mask    = ~std::uint64_t{},
                   .what    = WaitFor::changed,
                   .value   = 0,
                   .timeout = timeout};
}

void waits() {
    test("a wait that goes on: no answer yet, and what the client asks next waits behind it");
    Bench b;
    static_cast<void>(b.client(0, "a"));
    static_cast<void>(b.client(1, "b"));
    b.platform.ram.setWord(ram + 0x40, 7);
    CHECK(!b.probe.work());
    auto const wait    = b.framed(changed(ram + 0x40, Millis{1000}));
    auto const waitTag = b.tag();
    CHECK_EQ(b.probe.controlReceived(0, wait), wait.size());
    CHECK(b.controlOut(0).empty());
    auto const next = b.framed(H::Status{});
    CHECK_EQ(b.probe.controlReceived(0, next), next.size());
    CHECK(b.controlOut(0).empty());
    for(int i = 0; i != 3; ++i) {
        CHECK(b.probe.work());   // a look, and the next is due
        CHECK(b.controlOut(0).empty());
    }

    test("a wait that goes on: the other client is served meanwhile");
    auto const other = b.ask(1, H::Status{});
    CHECK(other && other->result && std::holds_alternative<H::ProbeStatus>(*other->result));
    CHECK(b.controlOut(0).empty());

    test(
      "a wait that goes on: answered by the look that sees the value, the next request's answer "
      "behind it");
    b.platform.ram.setWord(ram + 0x40, 8);
    CHECK(b.probe.work());
    auto const both = answers(b.controlOut(0));
    CHECK_EQ(both.size(), 2U);
    if(both.size() == 2) {
        CHECK_EQ(both[0].tag, waitTag);
        auto const* const waited
          = both[0].result ? std::get_if<H::Waited>(&*both[0].result) : nullptr;
        CHECK(waited != nullptr && waited->met && waited->first == 7 && waited->last == 8);
        CHECK_EQ(both[1].tag, waitTag + 1U);
        CHECK(both[1].result && std::holds_alternative<H::ProbeStatus>(*both[1].result));
    }
    CHECK(!b.probe.work());   // nobody waits any more

    test("a wait answered at once is an answer like any other");
    H::Wait same      = changed(ram + 0x40, Millis{1000});
    same.what         = WaitFor::equal;
    same.value        = 8;
    auto const atOnce = b.ask(0, same);
    CHECK(atOnce && atOnce->result && std::holds_alternative<H::Waited>(*atOnce->result)
          && std::get<H::Waited>(*atOnce->result).met);

    test("a wait whose time runs out");
    auto const brief = b.framed(changed(ram + 0x40, Millis{10}));
    CHECK_EQ(b.probe.controlReceived(0, brief), brief.size());
    CHECK(b.probe.work());
    CHECK(b.controlOut(0).empty());
    b.platform.wait(std::chrono::milliseconds{10});
    CHECK(b.probe.work());
    auto const late = answers(b.controlOut(0));
    CHECK(late.size() == 1 && late[0].tag == b.tag() && late[0].result
          && std::holds_alternative<H::Waited>(*late[0].result)
          && !std::get<H::Waited>(*late[0].result).met);

    test(
      "a connection that ends while its client waits: the wait is gone, and the slot's next client "
      "is served");
    auto const forever = b.framed(changed(ram + 0x40, Millis{60'000}));
    CHECK_EQ(b.probe.controlReceived(0, forever), forever.size());
    CHECK(b.probe.work());
    b.probe.controlClosed(0);
    CHECK(!b.probe.work());
    static_cast<void>(b.client(0, "again"));   // hello and attach are answered
    b.platform.ram.setWord(ram + 0x40, 9);
    CHECK(!b.probe.work());
    CHECK(b.controlOut(0).empty());   // no answer of the wait that is gone
}

void profile() {
    test("a profile: its blocks on the stream of the client that started it, and on no other");
    Bench      b;
    auto const a     = b.client(0, "a");
    auto const other = b.client(1, "b");
    b.openStream(0, a);
    b.openStream(1, other);
    static_cast<void>(b.received(0));   // what the two said of each other
    static_cast<void>(b.received(1));
    auto const started
      = b.ask(0,
              H::ProfileStart{.cores = 0b01, .mode = ProfileMode::counts, .duration = Millis{0}});
    CHECK(started && started->result && std::holds_alternative<H::ProfileStarted>(*started->result)
          && std::get<H::ProfileStarted>(*started->result).run == 1);
    for(int i = 0; i != 3; ++i) { CHECK(b.probe.work()); }
    CHECK(b.received(0).empty());   // the counts are not 100 ms old
    b.platform.wait(std::chrono::milliseconds{100});
    CHECK(b.probe.work());

    std::uint64_t                  counted{};
    std::optional<H::ProfileEnded> ended{};
    auto const                     read = [&] {
        // (every piece taken off the wire makes room for the next blocks)
        for(auto blocks = b.received(0); !blocks.empty(); blocks = b.received(0)) {
            for(auto const& block : blocks) {
                CHECK(!block.position.has_value());
                CHECK(!ended.has_value());   // nothing comes behind the end
                if(auto const* const counts = std::get_if<H::ProfileCounts>(&block.body)) {
                    CHECK(counts->run == 1 && counts->core == 0);
                    for(auto const& entry : counts->counts) { counted += entry.count; }
                } else if(auto const* const end = std::get_if<H::ProfileEnded>(&block.body)) {
                    ended = *end;
                } else {
                    CHECK(false);
                }
            }
        }
    };
    read();
    CHECK_EQ(counted, 3U * Limit::profileSamples);
    CHECK(b.received(1).empty());

    test("a profile: stopped - the rest of the counts, then the end with the totals");
    auto const stopped = b.ask(0, H::ProfileStop{});
    CHECK(stopped && stopped->result && std::holds_alternative<H::ProfileStopped>(*stopped->result)
          && std::get<H::ProfileStopped>(*stopped->result).run == 1);
    CHECK(!b.probe.work());
    read();
    CHECK(ended.has_value());
    if(ended) {
        CHECK((ended->run == 1 && ended->why == ProfileEnd::stopped && ended->cores.size() == 1));
        CHECK((ended->cores.size() == 1 && ended->cores[0].samples == 4U * Limit::profileSamples
               && ended->cores[0].samples == counted && ended->cores[0].none == 0
               && ended->cores[0].uncounted == 0));
    }
    CHECK(b.received(1).empty());

    test("a profile: the stream that ends takes it along");
    auto const again
      = b.ask(0,
              H::ProfileStart{.cores = 0b01, .mode = ProfileMode::samples, .duration = Millis{0}});
    CHECK(again && again->result && std::holds_alternative<H::ProfileStarted>(*again->result));
    CHECK(b.probe.work());
    b.probe.streamClosed(0);
    CHECK(!b.probe.work());
    auto const refused
      = b.ask(0,
              H::ProfileStart{.cores = 0b01, .mode = ProfileMode::samples, .duration = Millis{0}});
    CHECK(refused && !refused->result && refused->result.error().why == Failure::badRequest);
    auto const theirs
      = b.ask(1,
              H::ProfileStart{.cores = 0b01, .mode = ProfileMode::samples, .duration = Millis{0}});
    CHECK(theirs && theirs->result && std::holds_alternative<H::ProfileStarted>(*theirs->result)
          && std::get<H::ProfileStarted>(*theirs->result).run == 3);
}

// A one-sector image through bytes, as a host sends it (uc_log ProbeFlash.hpp): plan, data, sync until nothing is
// pending, the first sector's verify, the end.
template<typename B>
bool flashOne(B&                            b,
              std::size_t                   c,
              std::uint32_t                 address,
              std::vector<std::byte> const& bytes) {
    std::array<std::byte, 4096> sector{};
    std::ranges::copy(bytes, sector.begin());
    auto const crc = KvasirProbe::SimFlash::crcOf(sector);
    auto const planned
      = b.ask(c,
              H::FlashPlan{.address = address & ~0xFFFFU,
                           .present = static_cast<std::uint16_t>(1U << ((address >> 12U) & 0xFU)),
                           .crcs    = {crc}});
    if(!planned || !planned->result) { return false; }
    auto const stored = b.ask(c, H::FlashData{.address = address, .crc = crc, .data = bytes});
    if(!stored || !stored->result) { return false; }
    for(unsigned i = 0; i != 1000; ++i) {
        auto const synced = b.ask(c, H::FlashSync{});
        if(!synced || !synced->result) { return false; }
        if(std::get<H::FlashSynced>(*synced->result).pending == 0) { break; }
    }
    std::vector<std::uint8_t> raw;
    raw.reserve(bytes.size());
    for(auto const x : bytes) { raw.push_back(std::to_integer<std::uint8_t>(x)); }
    auto const verified
      = b.ask(c,
              H::FlashVerify{.address = address & ~0xFFFFU,
                             .present = static_cast<std::uint16_t>(1U << ((address >> 12U) & 0xFU)),
                             .sha256  = KvasirProbe::SimFlash::sumOf(raw)});
    return verified && verified->result;
}

void flashing() {
    test(
      "flashing through bytes: begun, a sector planned, sent, synced, verified, ended; the other's "
      "stream sees "
      "its begin and end, its own does not");
    Bench      b;
    auto&      chip = b.platform.useFlashChip();
    auto const a    = b.client(0, "flasher");
    b.openStream(0, a);
    auto const other = b.client(1, "other");
    b.openStream(1, other);
    b.blocks(0);
    b.blocks(1);
    auto const begun = b.ask(0, H::FlashBegin{});
    CHECK(begun && begun->result && std::holds_alternative<H::FlashBegun>(*begun->result)
          && std::get<H::FlashBegun>(*begun->result).base == 0x1000'0000
          && std::get<H::FlashBegun>(*begun->result).sector == 4096);
    auto const refused = b.ask(1, readOf(ram, 4));
    CHECK(refused && !refused->result && refused->result.error().why == Failure::busy);
    CHECK(flashOne(b, 0, 0x1000'0000, std::vector<std::byte>(4096, std::byte{0x5A})));
    auto const ended = b.ask(0, H::FlashEnd{});
    CHECK(ended && ended->result && std::holds_alternative<H::FlashEnded>(*ended->result)
          && std::get<H::FlashEnded>(*ended->result).sectors == 1
          && std::get<H::FlashEnded>(*ended->result).programmed == 1
          && !std::get<H::FlashEnded>(*ended->result).fault);
    CHECK(chip.flash[0] == 0x5A && chip.flash[4095] == 0x5A);
    auto const changes = [](std::vector<H::Block> const& blocks) {
        std::vector<SessionChange> out;
        for(auto const& block : blocks) {
            if(auto const* const e = std::get_if<H::SessionEvent>(&block.body)) {
                out.push_back(e->what);
            }
        }
        return out;
    };
    CHECK(
      (changes(b.blocks(1)) == std::vector{SessionChange::flashBegin, SessionChange::flashEnd}));
    CHECK(changes(b.blocks(0)).empty());

    test(
      "flashing through bytes: the flashing client's connection ends in the middle - ended, the "
      "target reset; nothing written: flashEnd");
    CHECK(b.ask(0, H::FlashBegin{}).has_value());
    b.blocks(1);
    b.probe.controlClosed(0);
    CHECK((changes(b.blocks(1)) == std::vector{SessionChange::left, SessionChange::flashEnd}));
    CHECK(chip.runsFirmware());
    auto const after = b.ask(1, readOf(0x1000'0000, 4));
    CHECK(after && after->result.has_value());
}

void fedBetween() {
    using Flash = Service<SimPlatform>::Flash;
    // the longest of them: the closing reset of a chip that does not reset - waited for once, catchTime, within
    // closeTime
    constexpr auto reset = std::chrono::microseconds{Flash::Writer::catchTime};
    constexpr auto one   = std::chrono::microseconds{Flash::closeTime};
    constexpr auto slack = std::chrono::milliseconds{200};
    static_assert(reset <= one);

    test(
      "two requests in one turn - a FlashBegin, the FlashEnd behind it that cannot reset the chip: "
      "the watchdog is "
      "fed between them");
    Bench b;
    auto& first = b.platform.useFlashChip();
    b.client(0, "flasher");
    first.onChipReset = [&first, then = first.onChipReset] {
        if(then) { then(); }
        first.triggerIgnored = true;   // the open()'s reset was the last one
    };
    auto       bytes = b.framed(H::FlashBegin{});
    auto const end   = b.framed(H::FlashEnd{});
    bytes.insert(bytes.end(), end.begin(), end.end());
    b.platform.keepAlive();   // the loop's feed in front of the turn
    auto const start = b.platform.now();
    CHECK_EQ(b.probe.controlReceived(0, bytes), bytes.size());
    auto const both = answers(b.controlOut(0));   // both carried out in that one call
    CHECK(both.size() == 2 && both[0].result && !both[1].result);
    CHECK(b.platform.now() - start >= reset);
    CHECK(b.platform.now() - start < reset + one + slack);   // once: no second trigger
    b.platform.keepAlive();
    CHECK(b.platform.longestUnfed() < one + slack);
    CHECK(first.coreHalted());   // never let go on the flashing's clocks: no reset was seen

    test(
      "an erase that never returns and its client's leaving: the loop's turns end the flashing at "
      "the call's "
      "bound, the watchdog fed between them");
    Bench c;
    auto& second = c.platform.useFlashChip();
    c.client(0, "flasher");
    CHECK(c.ask(0, H::FlashBegin{}).has_value());
    second.neverReturns = SwdSim::Rp2350Chip::Routine::rangeErase;
    std::array<std::byte, 4096> sector{};
    sector.fill(std::byte{0x5A});
    auto const crc = KvasirProbe::SimFlash::crcOf(sector);
    CHECK(c.ask(0, H::FlashPlan{.address = 0x1000'0000, .present = 1, .crcs = {crc}}).has_value());
    CHECK(c.ask(0,
                H::FlashData{.address = 0x1000'0000,
                             .crc     = crc,
                             .data    = std::vector<std::byte>(4096, std::byte{0x5A})})
            .has_value());
    CHECK(second.routineRunning());
    c.platform.keepAlive();
    auto const from       = c.platform.now();
    second.triggerIgnored = true;   // the closing reset does not come: its whole time
    c.probe.controlClosed(0);
    for(unsigned i = 0; i != 1'000'000 && c.probe.service().flashing(); ++i) {
        c.platform.keepAlive();
        static_cast<void>(c.probe.work());
    }
    CHECK(!c.probe.service().flashing());
    CHECK(c.platform.now() - from >= reset);
    CHECK(c.platform.longestUnfed() < one + slack);
}

void besideRescue() {
    test(
      "a debugger holds the chip in the rescue reset: a client's request waits, answered once it "
      "is over");
    Bench b;
    b.client(0, "printer");
    auto& service = b.probe.service();
    service.guestHeard();
    service.guestWire().keepsChip = true;
    auto const status             = b.framed(H::CoreStatus{});
    CHECK_EQ(b.probe.controlReceived(0, status), status.size());
    for(unsigned i = 0; i != 4; ++i) { static_cast<void>(b.probe.work()); }
    CHECK(b.controlOut(0).empty());
    service.guestWire().keepsChip = false;
    static_cast<void>(b.probe.work());
    CHECK(b.controlOut(0).empty());   // the chip comes out of it
    b.platform.pass(std::chrono::milliseconds{10});
    // mutation: without serveKept() the request is found only with the client's next bytes
    static_cast<void>(b.probe.work());
    auto const answer = Bench::answer(b.controlOut(0));
    CHECK(answer && answer->tag == b.tag() && answer->result);
}

}   // namespace

int main() {
    hello();
    notThisProtocol();
    waitsForRoom();
    manyClients();
    streams();
    rtt();
    rttAcrossConnections();
    rttStoodStill();
    waits();
    profile();
    flashing();
    fedBetween();
    besideRescue();
    return Kvasir::Test::report();
}
