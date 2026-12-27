// The probe as it runs: the real Probe and its pump on one thread, the transports' side with four clients on another,
// and between them all that the firmware's two cores share - the two Bridges and the StatusMailbox (rp2350/main.cpp:
// core 0's loop is Zero::turn(), core 1's One::turn()). Two clients read a log that never stops until it is written
// and lose their connections at any byte; one reads it in one go; one only asks. Every byte of the log comes to each
// reader once and in order, no request is left without its answer, and the last answer before a restart is with its
// client when the probe's core sees everything carried out.
//
// What the threads do between their hand-overs is the machine's: another order in every run. Nothing here depends on
// it - no thread reads the real clock, and core 0 waits when core 1 has not run for a while (its simulated time would
// run ahead of a client that has no processor). A run that hangs is ended by ctest's TIMEOUT. The same source is built
// with ASan and UBSan, and once more with ThreadSanitizer (CMakeLists.txt): what is handed over without order shows
// there in whichever order this run took.
#include "LogClient.hpp"
#include "LogRing.hpp"

//
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir_probe/core/Bridge.hpp>
#include <kvasir_probe/core/Probe.hpp>
#include <kvasir_probe/core/StatusPage.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <optional>
#include <ranges>
#include <span>
#include <test_harness.hpp>
#include <thread>
#include <utility>
#include <vector>

namespace {

using namespace KvasirProbe;
using namespace std::chrono_literals;
using Kvasir::Test::test;
using KvasirProbeTest::LogClient;
using KvasirProbeTest::LogRing;
using H     = uc_log::probe::HostWire;
using Bytes = std::vector<std::byte>;

/// A run of numbers of its own for each thread: what each does is the same in every run, only their order is not.
class Draws {
public:
    explicit constexpr Draws(std::uint32_t seed) : state_{seed} {}

    /// 0 ... below - 1.
    constexpr std::uint32_t below(std::uint32_t limit) {
        state_ = (state_ * 1'664'525U) + 1'013'904'223U;
        return (state_ >> 8U) % limit;
    }

private:
    std::uint32_t state_;
};

// the firmware's (rp2350/Platform.hpp Bridges)
using ControlBridge = Bridge<Limit::sessions, 2048, 2048>;
using StreamBridge  = Bridge<Limit::sessions, 256, 6144>;

/// What the two threads share, all of it.
struct Shared {
    ControlBridge              control{};
    StreamBridge               stream{};
    StatusMailbox              status{};
    std::atomic<std::uint32_t> oneTurns{};    // core 1's loop, for core 0 not to run ahead of it
    std::atomic<std::uint32_t> read{};        // bytes of the log that every reader has
    std::atomic<bool>          stop{};        // core 1 is through, or a check failed
    std::atomic<bool>          restarted{};   // core 0 restarted: everything was carried out
    // Core 1's, in plain memory: the bytes that arrived with its clients. Core 0 reads it once it sees everything
    // carried out, from when on none arrives - which only Bridge::holding() and carriedOut() order: one of them in a
    // weaker order is a race that ThreadSanitizer reports here (bridge_test has such words for the other counters).
    std::size_t arrived{};
};

constexpr std::uint32_t logBytes{600'000};
/// What the firmware logs ahead of the reader that is behind most: the probe's stream ring then has room at any time,
/// and gives up no place of a client that is away for one that is there (Service::expire()).
constexpr std::uint32_t logAhead{SimPlatform::streamBytes / 2};
/// Core 1's turns that core 0 may be ahead of it by its own.
constexpr std::uint32_t aheadMost{256};

// ---- core 0 ---------------------------------------------------------------------------------------------------------
class Zero {
public:
    explicit Zero(Shared& shared) : shared_{shared} {}

    void run() {
        for(std::uint32_t turns = 0; !shared_.stop.load(std::memory_order_acquire); ++turns) {
            while(turns - shared_.oneTurns.load(std::memory_order_relaxed) > aheadMost
                  && turns > shared_.oneTurns.load(std::memory_order_relaxed)
                  && !shared_.stop.load(std::memory_order_acquire))
            {
                std::this_thread::yield();
            }
            turn();
            if(!platform.restartDue()) { continue; }
            // the platform's restart: nothing served any more, only waited for (rp2350/Platform.hpp)
            while(!(shared_.control.carriedOut() && shared_.stream.carriedOut())
                  && !shared_.stop.load(std::memory_order_acquire))
            {
                std::this_thread::yield();
            }
            arrivedAtRestart = shared_.arrived;
            shared_.restarted.store(true, std::memory_order_release);
            return;
        }
    }

    SimPlatform        platform{};
    Probe<SimPlatform> probe{platform};
    LogRing            ring{platform.ram};
    std::size_t        arrivedAtRestart{};

private:
    void turn() {
        platform.pass(20us);
        // in front of the look at the pipes: what the readers wrote to acknowledge these bytes is in them
        auto const read = shared_.read.load(std::memory_order_acquire);
        static_cast<void>(shared_.control.serve(ControlOf{probe}));
        static_cast<void>(shared_.stream.serve(StreamOf{probe}));
        static_cast<void>(probe.work());
        shared_.status.serve([this](PageStatus& page) { pageStatusOf(probe.service(), page); });
        // the target's firmware logs, as much as its ring has room for
        if(ring.logged != logBytes && ring.logged - read < logAhead) {
            static_cast<void>(ring.log(std::min(1U + draws_.below(700), logBytes - ring.logged)));
        }
    }

    Shared& shared_;
    Draws   draws_{0x0000'C0DE};
};

// ---- core 1 ---------------------------------------------------------------------------------------------------------
/// One connection on a slot of a Bridge, as a transport carries it: what it took out of the pipe is on its way for a
/// while, and the Bridge knows that (holding()).
template<typename BridgeT>
class Link {
public:
    /// `arrived`: counts the bytes that come out of it (Shared::arrived).
    Link(BridgeT&     bridge,
         std::size_t& arrived)
      : bridge_{bridge}
      , arrived_{arrived} {}

    [[nodiscard]] bool open() const { return slot_.has_value(); }

    /// A connection on the first slot that is free; false: none is.
    bool connect() {
        for(std::size_t i = 0; i != BridgeT::slots; ++i) {
            if(!bridge_.free(i)) { continue; }
            slot_ = i;
            bridge_.opened(i);
            onTheWay_.clear();
            return true;
        }
        return false;
    }

    void close() {
        if(!slot_) { return; }
        bridge_.closed(*slot_);
        slot_.reset();
    }

    /// The probe wants it ended.
    [[nodiscard]] bool ended() const { return slot_ && bridge_.shouldClose(*slot_); }

    /// As much of `from` as the pipe takes now, gone out of it.
    void send(Bytes& from) {
        if(!slot_) { return; }
        std::span<std::byte const> rest{from};
        while(!rest.empty()) {
            auto const into = bridge_.receiveInto(*slot_);
            auto const n    = std::min(into.size(), rest.size());
            if(n == 0) { break; }
            std::ranges::copy(rest.first(n), into.begin());
            bridge_.received(*slot_, n);
            rest = rest.subspan(n);
        }
        auto const gone = from.size() - rest.size();
        from.erase(from.begin(), from.begin() + static_cast<std::ptrdiff_t>(gone));
    }

    /// What was on its way arrives with `to`; then up to `most` bytes more are taken out of the pipe. The count that
    /// arrived.
    template<typename To>
    std::size_t deliver(std::size_t most,
                        To const&   to) {
        if(!slot_) { return 0; }
        auto const arrived = onTheWay_.size();
        if(arrived != 0) {
            to(std::span<std::byte const>{onTheWay_});
            arrived_ += arrived;
            onTheWay_.clear();
            bridge_.holding(*slot_, 0);
        }
        auto const pending = bridge_.pending(*slot_);
        auto const n       = std::min(pending.size(), most);
        if(n != 0) {
            onTheWay_.assign(pending.begin(), pending.begin() + static_cast<std::ptrdiff_t>(n));
            bridge_.sent(*slot_, n, static_cast<std::uint32_t>(n));
        }
        return arrived;
    }

private:
    BridgeT&                   bridge_;
    std::size_t&               arrived_;
    std::optional<std::size_t> slot_{};
    Bytes                      onTheWay_{};
};

struct Peer {
    LogClient           client;
    Link<ControlBridge> control;
    Link<StreamBridge>  stream;
    std::uint32_t       cuts{};        // connections it still loses
    std::uint32_t       cutBehind{};   // bytes of the stream until the next one is lost
    std::uint32_t       connections{};
    std::uint32_t       refused{};   // connections the probe ended

    Peer(Shared&             shared,
         LogClient::Settings settings,
         std::uint32_t       loses)
      : client{std::move(settings)}
      , control{shared.control,
                shared.arrived}
      , stream{shared.stream,
               shared.arrived}
      , cuts{loses} {}
};

constexpr std::uint32_t cutsEach{100};
constexpr std::uint32_t requests{1'000};

class One {
public:
    explicit One(Shared& shared)
      : shared_{
          shared
    }
      , peers_{Peer{shared,
                    {.name = "loses its connections"},
                    cutsEach},
               Peer{shared,
                    {.name = "loses them too"},
                    cutsEach},
               Peer{shared,
                    {.name = "reads in one go"},
                    0},
               Peer{shared,
                    {.name     = "asks",
                     .readsLog = false},
                    0}} {}

    void run() {
        while(!through() && !failed()) {
            if(!turn()) { std::this_thread::yield(); }
            shared_.oneTurns.fetch_add(1, std::memory_order_relaxed);
        }
        shared_.stop.store(true, std::memory_order_release);
    }

    [[nodiscard]] std::array<Peer,
                             4> const&
    peers() const {
        return peers_;
    }

    std::uint32_t statuses{};   // the mailbox's
    bool          statusOdd{};
    bool          answeredAtRestart{};

private:
    // It has the whole log, on a connection it does not lose any more.
    static bool hasAll(Peer const& peer) {
        return peer.client.next() == logBytes && peer.client.reads() && peer.cuts == 0;
    }

    [[nodiscard]] bool failed() const {
        return std::ranges::any_of(peers_,
                                   [](Peer const& peer) { return !peer.client.fault.empty(); });
    }

    // Core 0 says it restarted: what it waited for has to be here now.
    bool through() {
        if(!shared_.restarted.load(std::memory_order_acquire)) { return false; }
        answeredAtRestart = peers_[3].client.answers == peers_[3].client.asked;
        return true;
    }

    // True: something arrived.
    bool turn() {
        bool any = false;
        for(auto& peer : peers_) { any = serve(peer) || any; }
        // as a transport looks at the slots it has no connection on: what an ended one did not take any more is
        // dropped, and a restart waits for none of it
        for(std::size_t i = 0; i != Limit::sessions; ++i) {
            static_cast<void>(shared_.control.free(i));
            static_cast<void>(shared_.stream.free(i));
        }
        auto const readers = peers_ | std::views::take(3);
        shared_.read.store(std::ranges::min(readers | std::views::transform([](Peer const& peer) {
                                                return peer.client.next();
                                            })),
                           std::memory_order_release);
        auto& asker = peers_[3];
        if(asker.client.mayAsk() && asker.client.answers == asker.client.asked && !rebooting_) {
            if(asker.client.asked < requests) {
                asker.client.request(H::CoreStatus{});
            } else if(std::ranges::all_of(readers, &One::hasAll)) {
                rebooting_ = true;
                asker.client.request(H::Reboot{});
            }
        }
        if(auto const page = shared_.status.take()) {
            ++statuses;
            statusOdd = statusOdd || page->status.uptime < uptime_
                     || page->status.sessions > Limit::sessions;
            uptime_   = page->status.uptime;
        }
        shared_.status.ask();
        return any;
    }

    bool serve(Peer& peer) {
        if(!peer.control.open()) {
            if(!peer.control.connect()) { return false; }
            ++peer.connections;
            peer.cutBehind = 1U + draws_.below(6'000);
            peer.client.connected();
        }
        if(peer.client.wantsStream() && !peer.stream.open()) {
            static_cast<void>(peer.stream.connect());
        }
        peer.control.send(peer.client.controlOut);
        peer.stream.send(peer.client.streamOut);
        auto const answered
          = peer.control.deliver(1U + draws_.below(2'000), [&](std::span<std::byte const> bytes) {
                peer.client.control(bytes);
            });
        auto const got = static_cast<std::uint32_t>(
          peer.stream.deliver(1U + draws_.below(3'000), [&](std::span<std::byte const> bytes) {
              peer.client.stream(bytes);
          }));
        bool const ended = peer.control.ended() || peer.stream.ended();
        if(ended) { ++peer.refused; }
        // somewhere in what it reads once it has a place; behind the log's end at once
        bool const cut = peer.cuts != 0 && peer.client.hasPlace()
                      && (got >= peer.cutBehind || peer.client.next() == logBytes);
        peer.cutBehind -= std::min(peer.cutBehind, got);
        if(cut) { --peer.cuts; }
        if(!ended && !cut) { return answered != 0 || got != 0; }
        // both connections go, in either order
        if(draws_.below(2) == 0) {
            peer.control.close();
            peer.stream.close();
        } else {
            peer.stream.close();
            peer.control.close();
        }
        peer.client.disconnected();
        return true;
    }

    Shared&             shared_;
    std::array<Peer, 4> peers_;
    Draws               draws_{0x0000'BEEF};
    bool                rebooting_{};
    ProbeTime           uptime_{};
};

void fourClients() {
    test(
      "the Probe on one thread, four clients on another, connections cut at any byte, a restart");
    Shared shared{};
    Zero   zero{shared};
    One    one{shared};
    {
        std::jthread const probeCore{[&zero] { zero.run(); }};
        one.run();
    }
    for(auto const& peer : one.peers()) {
        if(!peer.client.fault.empty()) { Kvasir::Test::fail(peer.client.fault); }
        CHECK_EQ(peer.refused, 0U);
    }
    for(auto const& peer : one.peers() | std::views::take(3)) {
        CHECK_EQ(peer.client.next(), logBytes);
        CHECK_EQ(peer.client.missed, 0U);
        CHECK(peer.client.left);   // told of the restart, behind the last byte
    }
    // each that was cut came back to its place every time it had one
    CHECK_EQ(one.peers()[0].cuts, 0U);
    CHECK_EQ(one.peers()[0].connections, cutsEach + 1U);
    CHECK_EQ(one.peers()[1].connections, cutsEach + 1U);
    CHECK_EQ(one.peers()[2].connections, 1U);
    CHECK(one.peers()[0].client.resumed != 0);
    CHECK(one.peers()[1].client.resumed != 0);
    CHECK_EQ(one.peers()[3].client.asked, requests + 1U);
    CHECK(one.answeredAtRestart);
    CHECK_EQ(zero.arrivedAtRestart, shared.arrived);
    CHECK(one.statuses != 0 && !one.statusOdd);
    CHECK_EQ(zero.ring.logged, logBytes);
}

}   // namespace

int main() {
    fourClients();
    return Kvasir::Test::report();
}
