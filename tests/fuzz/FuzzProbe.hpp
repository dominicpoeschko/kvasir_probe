#pragma once
// What the probe's fuzzers share (README.md): the input read as a small program, a Probe on the simulated platform, and
// a connection on one of its control slots - what a client sends offered in pieces as a transport delivers it, what
// the probe answers taken in pieces, and what has to hold of every connection whatever it carries: the probe takes no
// more than it is offered, holds no more than its buffers, and never stands still with bytes on both sides waiting.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <kvasir_probe/core/Probe.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <span>
#include <uc_log/probe/HostWire.hpp>
#include <uc_log/probe/Session.hpp>
#include <vector>

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size);

namespace KvasirProbeFuzz {

using Bytes = std::vector<std::byte>;
using Core  = KvasirProbe::Probe<KvasirProbe::SimPlatform>;

[[noreturn]] inline void fail(char const* what) {
    std::fprintf(stderr, "PROPERTY VIOLATED: %s\n", what);
    std::abort();
}

inline void hold(bool        property,
                 char const* what) {
    if(!property) { fail(what); }
}

/// The fuzzer's bytes, front to back; behind their end everything is 0 and done() says so.
class Input {
public:
    explicit Input(std::span<std::uint8_t const> bytes) : bytes_{bytes} {}

    [[nodiscard]] bool done() const { return bytes_.empty(); }

    std::uint8_t byte() {
        if(bytes_.empty()) { return 0; }
        auto const value = bytes_.front();
        bytes_           = bytes_.subspan(1);
        return value;
    }

    std::uint32_t number() {
        auto const low = byte();
        return low | (std::uint32_t{byte()} << 8U);
    }

    /// The next `n` bytes, or as many as there are.
    Bytes bytes(std::size_t n) {
        auto const part = bytes_.first(std::min(n, bytes_.size()));
        bytes_          = bytes_.subspan(part.size());
        auto const raw  = std::as_bytes(part);
        return {raw.begin(), raw.end()};
    }

private:
    std::span<std::uint8_t const> bytes_;
};

/// The sizes of the pieces, from one byte of the input.
class Pieces {
public:
    explicit Pieces(std::uint8_t seed)
      : state_{0x9E37U + seed}
      , whole_{seed == 0} {}

    /// Of `n` bytes, how many go at once: 1 ... n, often few; seed 0: always all.
    std::size_t of(std::size_t n) {
        if(n == 0 || whole_) { return n; }
        state_            = (state_ * 1'664'525U) + 1'013'904'223U;
        auto const drawn  = state_ >> 8U;
        auto const within = (drawn & 3U) == 0 ? std::size_t{8} : n;
        return 1U + ((drawn >> 2U) % std::min(within, n));
    }

private:
    std::uint32_t state_;
    bool          whole_;
};

inline void append(Bytes&                     to,
                   std::span<std::byte const> bytes) {
    to.insert(to.end(), bytes.begin(), bytes.end());
}

/// A client's connection on control slot `slot`.
class Line {
public:
    Line(Core&       probe,
         std::size_t slot)
      : probe_{probe}
      , slot_{slot} {}

    /// `route`: what the transport writes in front of the client's bytes (Cmsis::routeOf), whole and before it tells
    /// of the connection, as TcpChannels and UsbChannels do: it is the first the probe sees of it.
    void open(std::span<std::byte const> route = {}) {
        waiting_.clear();
        got.clear();
        open_ = probe_.controlOpened(slot_, !route.empty());
        hold(open_, "a control slot that is free takes no connection");
        endedByProbe = false;
        hold(route.empty() || probe_.controlReceived(slot_, route) == route.size(),
             "the probe does not take its transport's route");
    }

    /// The client goes.
    void close() {
        if(!open_) { return; }
        open_ = false;
        probe_.controlClosed(slot_);
    }

    [[nodiscard]] bool isOpen() const { return open_; }

    void send(std::span<std::byte const> bytes) {
        if(open_) { append(waiting_, bytes); }
    }

    /// A piece of what is to be sent offered, a piece of what there is taken. False: neither was there.
    bool turn(Pieces& pieces) {
        if(!open_) { return false; }
        bool any = false;
        if(!waiting_.empty()) {
            auto const offered = pieces.of(waiting_.size());
            auto const taken
              = probe_.controlReceived(slot_, std::span<std::byte const>{waiting_}.first(offered));
            hold(taken <= offered, "the probe took more than it was offered");
            waiting_.erase(waiting_.begin(), waiting_.begin() + static_cast<std::ptrdiff_t>(taken));
            any = taken != 0;
        }
        auto const pending = probe_.controlPending(slot_);
        hold(pending.size() <= Core::controlOutBytes,
             "more is pending than a channel's output holds");
        if(!pending.empty()) {
            auto const n = pieces.of(pending.size());
            append(got, pending.first(n));
            probe_.controlSent(slot_, n);
            any = true;
        }
        if(probe_.controlShouldClose(slot_)) {
            endedByProbe = true;
            close();
            return true;
        }
        return any;
    }

    /// Turns until everything is sent and everything there is was taken. (A probe that restarts takes nothing more.)
    void settle(Pieces& pieces) {
        while(turn(pieces)) {}
        hold(!open_ || waiting_.empty() || probe_.service().leaving().has_value(),
             "the probe takes no byte more, has nothing to say and does not end the connection");
    }

    Bytes got{};   // everything the probe sent on this connection
    bool  endedByProbe{};

private:
    Core&       probe_;
    std::size_t slot_;
    Bytes       waiting_{};
    bool        open_{};
};

/// A client of the probe's own protocol on control slot `slot`: it is greeted and gets its Welcome.
inline void isServed(Core&       probe,
                     std::size_t slot) {
    using H       = uc_log::probe::HostWire;
    using Session = uc_log::probe::ClientSession<H>;
    Line    line{probe, slot};
    Pieces  whole{0};
    Session session{};
    line.open();
    auto const own = Session::preamble();
    Bytes      request{own.begin(), own.end()};
    auto const tag = session.request(request, H::Hello{.client = "after"});
    line.send(request);
    line.settle(whole);
    uc_log::probe::Frame::Inbox<Bytes> in{};
    in.append(line.got);
    hold(tag && Session::greet(in) == uc_log::probe::Greeting::same
           && session.answer<H::Hello>(in, *tag).has_value(),
         "a client that comes afterwards gets no Welcome");
    line.close();
}

}   // namespace KvasirProbeFuzz
