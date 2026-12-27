// The diagnostics page (core/DiagnosticsPage.hpp) on a scripted connection: the head's Content-Length is the body sent,
// the body is the status lines and every counter as the request found them, written in pieces of what the send ring
// takes - none while it takes nothing (a client that does not read costs no writing), none it does not take whole -
// a refusal's body is its line, and a client that never reads is let go at the deadline. The page a browser shows goes
// out as it is in the image; a rename is answered with what the Service's core said, and the probe restarts behind
// that answer, not before; a connection that says nothing makes way for one that waits.
#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Net/CounterFields.hpp>
#include <kvasir_probe/core/DiagnosticsPage.hpp>
#include <kvasir_probe/core/PageRequest.hpp>
#include <kvasir_probe/core/StatusPage.hpp>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <test_harness.hpp>
#include <utility>
#include <vector>

namespace {

using Kvasir::Test::test;

// What the page's handles do, scripted: the request the client sent, the room of the send ring at each turn.
struct Wire {
    std::string request;
    std::string got;           // what the page sent
    std::size_t room{};        // what the send ring takes now
    bool        closing{};     // the page closed it
    unsigned    bodySends{};   // sends behind the head ...
    unsigned    bodyShort{};   // ... that the ring did not take whole (a piece written for nothing)

    [[nodiscard]] bool headSent() const { return got.contains("\r\n\r\n"); }
};

struct WireStream {
    Wire* wire{};

    explicit operator bool() const { return wire != nullptr; }

    [[nodiscard]] bool open() const { return wire != nullptr && !wire->closing; }

    [[nodiscard]] bool closed() const { return wire == nullptr || wire->closing; }

    void close() const { wire->closing = true; }

    [[nodiscard]] std::span<std::byte> receive(std::span<std::byte> into) const {
        auto const n = std::min(into.size(), wire->request.size());
        std::ranges::copy(std::as_bytes(std::span{wire->request}.first(n)), into.begin());
        wire->request.erase(0, n);
        return into.first(n);
    }

    [[nodiscard]] std::size_t sendSpace() const { return open() ? wire->room : 0; }

    [[nodiscard]] std::size_t send(std::string_view text) const {
        auto const n    = std::min(text.size(), sendSpace());
        bool const body = wire->headSent();
        wire->got.append(text.substr(0, n));
        wire->room -= n;
        if(body) {
            ++wire->bodySends;
            if(n < text.size()) { ++wire->bodyShort; }
        }
        return n;
    }
};

struct NetStats {
    std::uint32_t frames{};
    std::uint32_t drops{};

    static constexpr auto fields() {
        return std::array{
          Kvasir::Net::CounterField<NetStats>{"frames", &NetStats::frames},
          Kvasir::Net::CounterField<NetStats>{ "drops",  &NetStats::drops}
        };
    }
};

struct Health {
    std::uint32_t resets{};

    static constexpr auto fields() {
        return std::array{
          Kvasir::Net::CounterField<Health>{"resets", &Health::resets}
        };
    }
};

struct Node {
    struct Port {
        using Stream = WireStream;
        Node* node{};

        [[nodiscard]] WireStream take() const {
            auto* const wire = node->pending;
            node->pending    = nullptr;
            return WireStream{wire};
        }
    };

    // The stack's two pools as the page asks them (Kvasir::Net::PacketPool, Tcp::arenaUsage).
    struct Pool {
        struct Peak {
            std::uint16_t tiny{};
            std::uint16_t small{};
            std::uint16_t large{};
        };

        static constexpr std::size_t tinySlots  = 0;
        static constexpr std::size_t smallSlots = 32;
        static constexpr std::size_t largeSlots = 2;

        Peak peak{};

        [[nodiscard]] Peak peakInUse() const { return peak; }
    };

    struct Tcp {
        struct ArenaUsage {
            std::size_t blocks{};
            std::size_t free{};
            std::size_t peak{};
        };

        ArenaUsage usage{};

        [[nodiscard]] ArenaUsage arenaUsage() const { return usage; }
    };

    struct Eth {
        struct {
            struct {
                NetStats stats;
            } host;

            Pool pool;
            Tcp  tcp;
        } stack;

        Health health_;

        [[nodiscard]] Health const& health() const { return health_; }
    };

    Eth   eth_{};
    Wire* pending{};

    [[nodiscard]] Eth& eth() { return eth_; }

    Port tcp(std::uint16_t,
             Kvasir::Net::PortClass = Kvasir::Net::PortClass::bulk) {
        return Port{this};
    }
};

struct Clock {
    using duration   = std::chrono::milliseconds;
    using time_point = std::chrono::time_point<Clock, duration>;
};

struct Tick {
    Clock::time_point now;
};

struct Bench {
    KvasirProbe::StatusMailbox             box{};
    SelfServices::StatusCache<Clock>       cache{box, 0x5100'0001U, "build-1"};
    KvasirProbe::Identity                  who{.name        = "kvasir-probe-51000001",
                                               .controlPort = 15373,
                                               .streamPort  = 15374};
    Node                                   node{};
    KvasirProbe::RenameMailbox             names{};
    SelfServices::Diagnostics<Node, Clock> page{node, cache, who, names};
    Clock::time_point                      now{};

    Bench() {
        node.eth_.stack.host.stats = NetStats{.frames = 4'000'000'000U, .drops = 7};
        node.eth_.health_          = Health{.resets = 12};
        node.eth_.stack.pool.peak  = {.tiny = 0, .small = 17, .large = 1};
        node.eth_.stack.tcp.usage  = {.blocks = 32, .free = 30, .peak = 21};
    }

    /// One turn of core 1's loop, the ring taking `room` bytes at it.
    void turn(std::size_t room,
              Wire&       wire) {
        wire.room = room;
        page.service(Tick{now});
        now += std::chrono::milliseconds{1};
    }

    /// The body the page should send: the status lines and every counter.
    [[nodiscard]] std::string expected() const {
        std::array<char, KvasirProbe::statusBytes> out{};
        KvasirProbe::PageWriter                    lines{out};
        KvasirProbe::statusLines(lines, cache.status(), who);
        std::string body{lines.view()};
        body += "net.frames 4000000000\nnet.drops 7\ndrv.resets 12\n";
        // no line for a class of packets the stack has none of (tiny)
        body += "pool.packets 32\npool.packets_peak 17\npool.large_packets 2\n";
        body += "pool.large_packets_peak 1\npool.arena_blocks 32\npool.arena_blocks_peak 21\n";
        return body;
    }
};

// The head's Content-Length and the body behind the head.
struct Answer {
    std::string_view status;
    std::size_t      length{};
    std::string_view body;
};

std::optional<Answer> parse(std::string const& got) {
    auto const end = got.find("\r\n\r\n");
    if(end == std::string::npos) { return std::nullopt; }
    std::string_view const     head{got.data(), end};
    constexpr std::string_view key{"Content-Length: "};
    auto const                 at = head.find(key);
    if(at == std::string_view::npos) { return std::nullopt; }
    Answer      answer{};
    auto const* first = head.data() + at + key.size();
    if(std::from_chars(first, head.data() + head.size(), answer.length).ec != std::errc{}) {
        return std::nullopt;
    }
    answer.status = head.substr(0, head.find("\r\n"));
    answer.body   = std::string_view{got}.substr(end + 4);
    return answer;
}

void pieces() {
    test(
      "page: sent in pieces of what the ring takes - the body whole, its length in the head, "
      "nothing written twice");
    for(std::size_t const step :
        {std::size_t{1}, std::size_t{97}, std::size_t{512}, std::size_t{700}})
    {
        Bench b;
        Wire  wire{};
        wire.request   = "GET /status HTTP/1.1\r\nHost: probe\r\n\r\n";
        b.node.pending = &wire;
        // the ring takes `step` bytes a turn, and between them nothing for three turns: a client that reads slowly
        unsigned turns = 0;
        while(!wire.closing && turns < 100'000) {
            b.turn(turns % 4 == 0 ? step : 0, wire);
            ++turns;
        }
        auto const answer = parse(wire.got);
        CHECK(wire.closing);
        CHECK(answer.has_value());
        if(!answer) { continue; }
        CHECK(answer->status == "HTTP/1.1 200 OK");
        CHECK_EQ(answer->length, answer->body.size());
        CHECK(answer->body == b.expected());
        CHECK_EQ(wire.bodyShort,
                 0U);   // every piece written was taken whole: none at all while the ring was full
        CHECK(wire.bodySends >= (answer->body.size() + std::min<std::size_t>(step, 512) - 1)
                                  / std::min<std::size_t>(step, 512));
    }
}

void asTheRequestFoundThem() {
    test(
      "page: a pool that fills while the page is sent changes nothing of it: its length is the "
      "head's");
    Bench b;
    Wire  wire{};
    wire.request           = "GET /status HTTP/1.1\r\n\r\n";
    b.node.pending         = &wire;
    std::string const page = b.expected();
    for(unsigned i = 0; i != 20'000 && !wire.closing; ++i) {
        b.turn(50, wire);
        if(wire.headSent()) {
            b.node.eth_.stack.pool.peak = {.tiny = 0, .small = 4, .large = 2};
            b.node.eth_.stack.tcp.usage = {.blocks = 32, .free = 0, .peak = 9};
        }
    }
    auto const answer = parse(wire.got);
    CHECK(wire.closing && answer.has_value());
    if(!answer) { return; }
    CHECK_EQ(answer->length, answer->body.size());
    CHECK(answer->body == page);
}

void notRead() {
    test(
      "page: a client that does not read - nothing written while the ring takes nothing, let go at "
      "the deadline");
    Bench b;
    Wire  wire{};
    wire.request   = "GET /status HTTP/1.1\r\n\r\n";
    b.node.pending = &wire;
    b.turn(600, wire);   // the request read and answered
    b.turn(600, wire);   // the head and some of the body sent
    CHECK(wire.headSent());
    auto const sends = wire.bodySends;
    unsigned   turns = 0;
    while(!wire.closing && turns < 20'000) {
        b.turn(0, wire);
        ++turns;
    }
    CHECK(wire.closing);
    CHECK_EQ(wire.bodySends, sends);            // no piece offered to a full ring
    CHECK(turns >= 9'000 && turns <= 10'001);   // ten seconds of 1 ms turns
}

void refusals() {
    test("page: a refusal's body is its line, its length in the head");
    for(auto const& [request, status] :
        std::array<std::pair<std::string_view, std::string_view>, 3>{
          {{"POST / HTTP/1.1\r\n\r\n", "405 Method Not Allowed"},
           {"GET /nothing HTTP/1.1\r\n\r\n", "404 Not Found"},
           {"nonsense\r\n\r\n", "400 Bad Request"}}
    })
    {
        Bench b;
        Wire  wire{};
        wire.request   = std::string{request};
        b.node.pending = &wire;
        for(unsigned i = 0; i != 1000 && !wire.closing; ++i) { b.turn(5, wire); }
        auto const answer = parse(wire.got);
        CHECK(wire.closing && answer.has_value());
        if(!answer) { continue; }
        CHECK(answer->status == std::string{"HTTP/1.1 "} + std::string{status});
        CHECK(answer->body == std::string{status} + "\n");
        CHECK_EQ(answer->length, answer->body.size());
        CHECK_EQ(wire.bodyShort, 0U);
    }
}

void nextConnection() {
    test("page: the connection after a refused one gets the page, not the refusal again");
    Bench b;
    Wire  refused{};
    refused.request = "GET /nothing HTTP/1.1\r\n\r\n";
    b.node.pending  = &refused;
    for(unsigned i = 0; i != 1000 && !refused.closing; ++i) { b.turn(512, refused); }
    auto const first = parse(refused.got);
    CHECK(refused.closing && first.has_value() && first->body == "404 Not Found\n");
    Wire asked{};
    asked.request  = "GET /status HTTP/1.1\r\n\r\n";
    b.node.pending = &asked;
    for(unsigned i = 0; i != 1000 && !asked.closing; ++i) { b.turn(512, asked); }
    auto const second = parse(asked.got);
    CHECK(asked.closing && second.has_value());
    if(!second) { return; }
    CHECK(second->status == "HTTP/1.1 200 OK");
    CHECK(second->body == b.expected());
    CHECK_EQ(second->length, second->body.size());
}

// What the Service's core does for a rename, scripted.
struct Core {
    KvasirProbe::Renamed says{};
    std::string          asked{};
    unsigned             restarts{};
    bool                 flashes{};

    KvasirProbe::Renamed rename(std::string_view name) {
        asked = name;
        return says;
    }

    bool restartRenamed() {
        if(flashes) { return false; }
        ++restarts;
        return true;
    }
};

void theBrowsersPage() {
    test("page: GET / is the page of the image, as HTML, in pieces of what the ring takes");
    for(std::size_t const step : {std::size_t{1}, std::size_t{700}, std::size_t{100'000}}) {
        Bench b;
        Wire  wire{};
        wire.request   = "GET / HTTP/1.1\r\nHost: probe\r\n\r\n";
        b.node.pending = &wire;
        // slower than a millisecond a turn would end at the deadline: the time stands still here
        for(unsigned i = 0; i != 100'000 && !wire.closing; ++i) {
            wire.room = i % 2 == 0 ? step : 0;
            b.page.service(Tick{b.now});
        }
        auto const answer = parse(wire.got);
        CHECK(wire.closing && answer.has_value());
        if(!answer) { continue; }
        CHECK(answer->status == "HTTP/1.1 200 OK");
        CHECK(wire.got.contains("Content-Type: text/html; charset=utf-8\r\n"));
        CHECK_EQ(answer->length, answer->body.size());
        CHECK(answer->body == KvasirProbe::indexHtml);
        CHECK(answer->body.starts_with("<!DOCTYPE html>"));
        CHECK_EQ(wire.bodyShort, 0U);
    }
}

void renames() {
    using KvasirProbe::Renamed;
    test("page: a rename is answered with what came of it; only a stored one restarts the probe");
    for(auto const& [says, status] :
        std::array<std::pair<Renamed, std::string_view>, 4>{
          {{Renamed::stored, "HTTP/1.1 200 OK"},
           {Renamed::badName, "HTTP/1.1 400 Bad Request"},
           {Renamed::busy, "HTTP/1.1 409 Conflict"},
           {Renamed::notStored, "HTTP/1.1 500 Internal Server Error"}}
    })
    {
        Bench b;
        Core  core{.says = says};
        Wire  wire{};
        wire.request   = "PUT /name/bench-a HTTP/1.1\r\nContent-Length: 0\r\n\r\n";
        b.node.pending = &wire;
        for(unsigned i = 0; i != 20; ++i) { b.turn(600, wire); }
        CHECK(wire.got.empty());   // the other core has not said anything yet
        b.names.serve(core);
        CHECK(core.asked == "bench-a");
        for(unsigned i = 0; i != 20 && !wire.closing; ++i) {
            b.turn(600, wire);
            b.names.serve(core);
        }
        auto const answer = parse(wire.got);
        CHECK(wire.closing && answer.has_value() && answer->status == status);
        CHECK_EQ(core.restarts, 0U);   // the answer is on its way
        for(unsigned i = 0; i != 250; ++i) {
            b.turn(0, wire);
            b.names.serve(core);
        }
        CHECK_EQ(core.restarts, 0U);
        for(unsigned i = 0; i != 100; ++i) {
            b.turn(0, wire);
            b.names.serve(core);
        }
        CHECK_EQ(core.restarts, says == Renamed::stored ? 1U : 0U);
    }
}

void renameWithoutItsClient() {
    test("page: a name stored for a client that is gone restarts the probe too, behind a flashing");
    Bench b;
    Core  core{.says = KvasirProbe::Renamed::stored, .flashes = true};
    Wire  wire{};
    wire.request   = "PUT /name/bench-a HTTP/1.1\r\n\r\n";
    b.node.pending = &wire;
    b.turn(600, wire);
    wire.closing = true;
    for(unsigned i = 0; i != 11'000; ++i) { b.turn(600, wire); }   // past the deadline as well
    b.names.serve(core);
    for(unsigned i = 0; i != 400; ++i) {
        b.turn(600, wire);
        b.names.serve(core);
    }
    CHECK(wire.got.empty());
    CHECK_EQ(core.restarts, 0U);
    core.flashes = false;
    b.names.serve(core);
    b.names.serve(core);
    CHECK_EQ(core.restarts, 1U);
}

void refusedRenames() {
    test("page: a name no probe takes never reaches the other core; a rename is a PUT");
    for(auto const& [request, status] :
        std::array<std::pair<std::string_view, std::string_view>, 8>{
          {{"PUT /name/bench-a HTTP/1.1\r\nHost: example.com\r\n\r\n", "HTTP/1.1 403 Forbidden"},
           {"PUT /name/bench-a HTTP/1.1\r\nAccept: */*\r\nhost:  example.com:80 \r\n\r\n",
            "HTTP/1.1 403 Forbidden"},
           {"PUT /name/ HTTP/1.1\r\n\r\n", "HTTP/1.1 400 Bad Request"},
           {"PUT /name/-a HTTP/1.1\r\n\r\n", "HTTP/1.1 400 Bad Request"},
           {"PUT /name/a%20b HTTP/1.1\r\n\r\n", "HTTP/1.1 400 Bad Request"},
           {"PUT /name/a23456789012345678901234567890123 HTTP/1.1\r\n\r\n",
            "HTTP/1.1 400 Bad Request"},
           {"GET /name/bench-a HTTP/1.1\r\n\r\n", "HTTP/1.1 405 Method Not Allowed"},
           {"POST /name/bench-a HTTP/1.1\r\n\r\n", "HTTP/1.1 405 Method Not Allowed"}}
    })
    {
        Bench b;
        Core  core{.says = KvasirProbe::Renamed::stored};
        Wire  wire{};
        wire.request   = std::string{request};
        b.node.pending = &wire;
        for(unsigned i = 0; i != 400; ++i) {
            b.turn(600, wire);
            b.names.serve(core);
        }
        auto const answer = parse(wire.got);
        CHECK(wire.closing && answer.has_value() && answer->status == status);
        CHECK(core.asked.empty());
        CHECK_EQ(core.restarts, 0U);
    }
}

void theHost() {
    test("page: a rename is taken under the probe's own name or an address, no other");
    using What                = KvasirProbe::PageRequest::What;
    constexpr auto askedUnder = [](std::string_view host) {
        std::string const request = "PUT /name/bench-a HTTP/1.1\r\nAccept: */*\r\nHost: "
                                  + std::string{host} + "\r\nOrigin: http://example.com\r\n\r\n";
        return KvasirProbe::pageRequestOf(request, "Bench-7").what;
    };
    for(std::string_view const host : {"192.0.2.7",
                                       "192.0.2.7:8080",
                                       "[2001:db8::7]",
                                       "[2001:db8::7]:80",
                                       "bench-7.local",
                                       "BENCH-7.local:80",
                                       "bench-7",
                                       "localhost:8080"})
    {
        CHECK(askedUnder(host) == What::rename);
    }
    for(std::string_view const host : {"",
                                       "example.com",
                                       "bench-7.example.com",
                                       "bench-7.local.example.com",
                                       "bench-8.local",
                                       ".local",
                                       "192.0.2.7.example.com",
                                       "localhost.example.com"})
    {
        CHECK(askedUnder(host) == What::otherHost);
    }
    // reading needs no name
    // (a std::string: gcc 16 folds the parse of a literal wrongly at compile time)
    std::string const reading{"GET /status HTTP/1.1\r\nHost: example.com\r\n\r\n"};
    CHECK(KvasirProbe::pageRequestOf(reading, "a").what == What::status);
}

void twoRenames() {
    test("page: a second rename before the restart of the first is refused, and loses nothing");
    std::array<Wire, 3> wires{};   // longer there than the page that has them
    Bench               b;
    Core                core{.says = KvasirProbe::Renamed::stored, .flashes = true};
    auto const          ask = [&](Wire& wire, std::string_view name) {
        wire.request   = "PUT /name/" + std::string{name} + " HTTP/1.1\r\n\r\n";
        b.node.pending = &wire;
        for(unsigned i = 0; i != 50 && !wire.closing; ++i) {
            b.turn(600, wire);
            b.names.serve(core);
        }
        CHECK(wire.closing);
        return wire.got.substr(0, wire.got.find("\r\n"));
    };
    CHECK(ask(wires[0], "bench-a") == "HTTP/1.1 200 OK");
    CHECK(ask(wires[1], "bench-b") == "HTTP/1.1 409 Conflict");   // the restart is due
    Wire none{};
    for(unsigned i = 0; i != 400; ++i) {
        b.turn(0, none);
        b.names.serve(core);
    }
    CHECK(ask(wires[2], "bench-c")
          == "HTTP/1.1 409 Conflict");   // asked for, and held back by a flashing
    CHECK(core.asked == "bench-a");
    core.flashes = false;
    b.names.serve(core);
    CHECK_EQ(core.restarts, 1U);
}

void silentConnection() {
    test("page: a connection that says nothing makes way for one that waits, and only then");
    Bench b;
    Wire  silent{};
    b.node.pending = &silent;
    for(unsigned i = 0; i != 1000; ++i) { b.turn(600, silent); }
    CHECK(!silent.closing);   // nobody waits
    Wire asks{};
    asks.request   = "GET /status HTTP/1.1\r\n\r\n";
    b.node.pending = &asks;
    for(unsigned i = 0; i != 1000 && !asks.closing; ++i) { b.turn(600, asks); }
    CHECK(silent.closing && silent.got.empty());
    CHECK(asks.closing && asks.got.starts_with("HTTP/1.1 200 OK\r\n"));

    // one that has just come has its time to ask
    Wire fresh{};
    b.node.pending = &fresh;
    b.turn(600, fresh);
    Wire second{};
    second.request = "GET /status HTTP/1.1\r\n\r\n";
    b.node.pending = &second;
    for(unsigned i = 0; i != 200; ++i) { b.turn(600, fresh); }
    CHECK(!fresh.closing);
    fresh.request = "GET /status HTTP/1.1\r\n\r\n";
    for(unsigned i = 0; i != 1000 && !fresh.closing; ++i) { b.turn(600, fresh); }
    CHECK(fresh.got.starts_with("HTTP/1.1 200 OK\r\n"));
    for(unsigned i = 0; i != 1000 && !second.closing; ++i) { b.turn(600, second); }
    CHECK(second.got.starts_with("HTTP/1.1 200 OK\r\n"));

    // its request comes with the very turn its time is over in, another waiting: it is read first
    Wire late{};
    b.node.pending = &late;
    for(unsigned i = 0; i != 300; ++i) { b.turn(600, late); }
    late.request = "GET /status HTTP/1.1\r\n\r\n";
    Wire next{};
    b.node.pending = &next;
    for(unsigned i = 0; i != 1000 && !late.closing; ++i) { b.turn(600, late); }
    CHECK(late.got.starts_with("HTTP/1.1 200 OK\r\n"));
}

}   // namespace

int main() {
    pieces();
    asTheRequestFoundThem();
    notRead();
    refusals();
    nextConnection();
    theBrowsersPage();
    renames();
    renameWithoutItsClient();
    refusedRenames();
    theHost();
    twoRenames();
    silentConnection();
    return Kvasir::Test::report();
}
