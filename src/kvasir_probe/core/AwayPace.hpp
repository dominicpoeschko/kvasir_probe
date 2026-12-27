#pragma once
// How often the RTT pump reads while it reads for clients that are away only (plans/kvasir_probe/RTT_WHILE_AWAY.md,
// "Fewer passes while away"). At the pace of a client that is there every pass finds a line or two, and each pass's
// bytes cost a frame of their own in the stream ring: a 12-byte line about 28 bytes. While nobody reads the stream
// that cost only shortens how long the ring holds the log, so the pump waits between passes until a ring holds a share
// (shareOf: half a frame, Limit::rttData / 2, at most half the ring - the rest is the margin for a faster target).
//
// The wait comes from what was measured, not from a number: a window runs from one pass that read every ring up to
// its write offset to the next such pass behind which some ring told at least its share - between two such passes the
// bytes told are the bytes the target logged, so bytes / time is the target's rate, over enough bytes that a line
// more or less does not change it much. The next wait is
//   min over the rings of: share / the window's rate, and half the ring / the fastest rate seen in this reading,
// so at a steady rate a ring holds a share when it is read, and a target that slowed down and logs at its fastest
// again fills at most half of it in a wait. Until a window closed the pump keeps the pace of a client that is there.
// No wait is longer than longestWait: a rate is an average over a share, never a peak, so a target that idles (a
// heartbeat a second: a wait of half a minute) and then bursts - a state dump, an error cascade, the boot report
// behind a reset nobody announced - would overflow its ring inside one such wait. Behind the bound a ring overflows
// only when it takes more than its size in longestWait, or more than half of it faster than twice the fastest rate
// seen - counted by the target as any overflow (LossPolicy::Counted). A reset nobody announced loses what waited in
// the ring then: a share, or what longestWait's log is, whichever is less.
//
// The pace is the Service's for as long as only clients away are read for; a client that is there resets it (reset()):
// its passes come at once again. A new session resets it too (its bytes count from 0 again).
#include "kvasir_probe/core/Wire.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <uc_log/host_rtt/Rings.hpp>

namespace KvasirProbe {

class AwayPace {
public:
    using Ring = uc_log::host_rtt::Ring;

    /// The bytes of a ring a pass waits for: half a frame (Limit::rttData) - a pass that comes late, or a rate a little
    /// faster than measured, still fits one frame -, at most half the ring.
    [[nodiscard]] static constexpr std::uint32_t shareOf(std::uint32_t ringSize) {
        return std::min(static_cast<std::uint32_t>(Limit::rttData / 2), ringSize / 2U);
    }

    /// The longest wait between two passes, whatever the rate measured (see above). At it a pass of a slow target
    /// carries a few lines - the gain of waiting is in the fast ones, whose share comes much sooner.
    static constexpr ProbeTime longestWait{std::chrono::milliseconds{100}};

    /// The pace of a client that is there again: a pass at every turn, nothing measured.
    constexpr void reset() { *this = AwayPace{}; }

    /// Whether a pass is due at `now`.
    [[nodiscard]] constexpr bool due(ProbeTime now) const { return !due_ || now >= *due_; }

    /// The wait between two passes, once a window closed; nullopt: none yet (a pass at every turn).
    [[nodiscard]] constexpr std::optional<ProbeTime> interval() const { return interval_; }

    /// A pass of session `session` ended at `now`, its rings `rings` told `told` bytes since the session opened;
    /// `caughtUp`: it read every ring up to the write offset it saw.
    constexpr void passed(std::uint32_t                  session,
                          std::span<Ring const>          rings,
                          std::span<std::uint32_t const> told,
                          bool                           caughtUp,
                          ProbeTime                      now) {
        if(session != session_ || told.size() != rings.size()) {
            reset();
            session_ = session;
        }
        // a pass that left bytes in a ring: the next one at once (the window goes on)
        if(!caughtUp) { return; }
        if(!from_) {
            open(told, now);
            return;
        }
        bool closes{};
        for(std::size_t i = 0; i != rings.size(); ++i) {
            if(told[i] - toldAt_[i] >= shareOf(rings[i].size)) { closes = true; }
        }
        if(closes) {
            auto const over = now - *from_;
            interval_.reset();
            for(std::size_t i = 0; i != rings.size(); ++i) {
                auto const               bytes = told[i] - toldAt_[i];
                std::optional<ProbeTime> wait{};
                if(bytes != 0) {
                    wait            = scaled(over, shareOf(rings[i].size), bytes);
                    auto const half = scaled(over, rings[i].size / 2U, bytes);
                    halfFill_[i]    = shorter(halfFill_[i], half);
                }
                // (a ring that logged nothing in this window: bound by its fastest rate before)
                wait      = shorter(wait, halfFill_[i]);
                interval_ = shorter(interval_, wait);
            }
            interval_ = shorter(interval_, longestWait);
            open(told, now);
        }
        if(interval_) { due_ = now + *interval_; }
    }

private:
    // a new window from this pass on
    constexpr void open(std::span<std::uint32_t const> told,
                        ProbeTime                      now) {
        from_ = now;
        std::ranges::copy(told, toldAt_.begin());
    }

    // the shorter of two times, where there are two
    [[nodiscard]] static constexpr std::optional<ProbeTime> shorter(std::optional<ProbeTime> a,
                                                                    std::optional<ProbeTime> b) {
        if(!a) { return b; }
        if(!b) { return a; }
        return std::min(*a, *b);
    }

    // `over` * num / den, without the product's overflow (num is at most half a ring, den at least a share)
    [[nodiscard]] static constexpr ProbeTime scaled(ProbeTime     over,
                                                    std::uint32_t num,
                                                    std::uint32_t den) {
        auto const ticks = over.count();
        return ProbeTime{((ticks / den) * num) + (((ticks % den) * num) / den)};
    }

    std::uint32_t                              session_{};
    std::optional<ProbeTime>                   from_{};   // the window's beginning
    std::array<std::uint32_t, Limit::rttRings> toldAt_{};
    // per ring: the shortest time to half the ring at any window's rate in this reading
    std::array<std::optional<ProbeTime>, Limit::rttRings> halfFill_{};
    std::optional<ProbeTime>                              interval_{};
    std::optional<ProbeTime>                              due_{};
};

}   // namespace KvasirProbe
