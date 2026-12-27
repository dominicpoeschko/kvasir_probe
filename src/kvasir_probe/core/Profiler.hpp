#pragma once
// A profile: the target's program counter sampled in bursts between the probe's other work, and told to the client
// that started it. No hardware and no clock here: whoever drives it hands in a function that samples (Service.hpp:
// DWT_PCSR through the core's access port) and one that reads the time.
//
// `counts` mode. Two tables (ProfileTable.hpp). One is filled; when it is tellEvery old, or has no room for a whole
// burst - of new addresses, or of samples at all - the tables change places: the full one is told block by block as the
// client's stream has room, then cleared, while the other is filled. When the one that is filled is due and the other
// is not told yet, sampling waits - the stream is slower than the profile, and the profile gives way. Every sample
// taken is in a count told sooner or later: samples = none + uncounted + what the counts add up to, and uncounted is 0
// (step() says why it is there all the same).
//
// `samples` mode. A burst is one block, in the order sampled, and the next is taken when that block is on its way.
//
// A burst the target does not answer (a reset, a core held in reset) is counted and tried again retryAfter later.
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir_probe/core/ProfileTable.hpp>
#include <kvasir_probe/core/Wire.hpp>
#include <optional>
#include <span>

namespace KvasirProbe {

/// `SamplesMax`: ProfileTable's - the most samples a table counts, unless a test wants to get there.
template<std::size_t Slots, std::uint16_t SamplesMax = 0x7FFF>
class Profiler {
public:
    using Table = ProfileTable<Slots, SamplesMax>;

    /// Samples of one burst: one ProfileSamples block, and what a table must have room for before it is sampled into.
    static constexpr std::size_t burst{Limit::profileSamples};
    /// A table's counts are told when the oldest of them is this old.
    static constexpr std::chrono::milliseconds tellEvery{100};
    /// After a burst the target did not answer.
    static constexpr std::chrono::milliseconds retryAfter{10};
    /// What DWT_PCSR reads when it has no address to give: the core in Debug state, no recently executed instruction
    /// (asleep), sampling not allowed, DEMCR.TRCENA 0 (DDI0553B.y B14.2.10, rule RYPHZ).
    static constexpr std::uint32_t noAddress{0xFFFF'FFFFU};

    static_assert(Table::capacity >= burst && Table::samplesMax >= burst,
                  "a cleared table has room for a burst of new addresses");

    /// A profile runs, or one that ended still has something to tell.
    [[nodiscard]] constexpr bool busy() const { return state_ != State::idle; }

    /// Bursts are still taken.
    [[nodiscard]] constexpr bool sampling() const { return state_ == State::running; }

    /// The session whose profile it is, while busy().
    [[nodiscard]] constexpr std::uint16_t owner() const { return owner_; }

    [[nodiscard]] constexpr std::uint32_t run() const { return run_; }

    /// A profile of `cores` (bit n: core n; at least one, none above Limit::cores) for `owner`: its number. Not while
    /// busy().
    constexpr std::uint32_t start(std::uint16_t owner,
                                  std::uint8_t  cores,
                                  ProfileMode   mode,
                                  Millis        duration,
                                  ProbeTime     now) {
        clear();
        ++run_;
        if(run_ == 0) { ++run_; }   // 0 is "none" on the wire
        state_ = State::running;
        owner_ = owner;
        cores_ = cores;
        mode_  = mode;
        began_ = now;
        until_.reset();
        if(duration != Millis{}) { until_ = now + duration; }
        filledSince_ = now;
        retryAt_     = now;
        // the first burst is of the lowest core asked for
        core_ = static_cast<std::uint8_t>(Limit::cores - 1U);
        for(std::size_t i = 0; i != totals_.size(); ++i) {
            totals_[i] = ProfileTotals{.core      = static_cast<std::uint8_t>(i),
                                       .samples   = 0,
                                       .none      = 0,
                                       .uncounted = 0,
                                       .failed    = 0};
        }
        return run_;
    }

    /// No more bursts; what was sampled is still told, and the end behind it. The profile's number.
    constexpr std::uint32_t stop(ProbeTime now) {
        end(ProfileEnd::stopped, now);
        return run_;
    }

    /// The client is gone: nothing more is sampled or told.
    constexpr void drop() {
        clear();
        state_ = State::idle;
    }

    /// A step of the profile: one burst, when one is due. `sample(core, pcs)` fills `pcs` with samples of `core` and
    /// says whether the target answered; `clock()` is the time. True: a burst was taken or tried - there is more to
    /// do at once.
    template<typename Sample,
             typename Clock>
    constexpr bool step(Sample&& sample,
                        Clock&&  clock) {
        if(state_ != State::running) { return false; }
        ProbeTime const now = clock();
        if(until_ && now >= *until_) {
            end(ProfileEnd::timeUp, *until_);
            return true;
        }
        if(now < retryAt_) { return false; }
        if(mode_ == ProfileMode::counts) {
            auto const& filled = tables_[filling_];
            bool const  due    = filled.room() < burst || filled.samplesRoom() < burst
                              || (!filled.empty() && now - filledSince_ >= tellEvery);
            if(due) {
                if(telling_) { return false; }   // the table before is not told yet
                change(now);
            }
        } else if(pending_) {
            return false;   // the burst before is not on its way yet
        }

        core_ = nextCore();
        samples_.pcs.resize(burst);
        std::span<std::uint32_t> const pcs{samples_.pcs};
        if(!sample(core_, pcs)) {
            ++totals_[core_].failed;
            retryAt_ = now + retryAfter;
            return true;
        }
        auto& totals = totals_[core_];
        totals.samples += pcs.size();
        if(mode_ == ProfileMode::counts) {
            auto& filled = tables_[filling_];
            if(filled.empty()) { filledSince_ = now; }
            for(auto const pc : pcs) {
                if(pc == noAddress) {
                    ++totals.none;
                } else if(!filled.add(core_, pc)) {
                    // Not reached: a table without room for a whole burst was changed above for a cleared one. Kept
                    // for the day that rule has a gap: the samples are then told as uncounted, not lost.
                    ++totals.uncounted;
                }
            }
        } else {
            for(auto const pc : pcs) {
                if(pc == noAddress) { ++totals.none; }
            }
            pending_     = true;
            pendingCore_ = core_;
            pendingAt_   = now;
            pendingTook_ = std::chrono::duration_cast<Micros>(clock() - now);
        }
        return true;
    }

    /// What there is to tell, as far as the client's stream takes it: `frame(block, at)` puts one block there and
    /// says whether it had room. True: something was told.
    template<typename Frame>
    constexpr bool tell(Frame&&   frame,
                        ProbeTime now) {
        if(state_ == State::idle) { return false; }
        bool told{};
        if(mode_ == ProfileMode::samples) {
            if(pending_) {
                samples_.run  = run_;
                samples_.core = pendingCore_;
                samples_.took = pendingTook_;
                if(!frame(samples_, pendingAt_)) { return told; }
                pending_ = false;
                told     = true;
            }
        } else {
            while(true) {
                if(!telling_) {
                    // at the end the table that was filled is told too
                    if(state_ != State::ending || tables_[filling_].empty()) { break; }
                    change(now);
                }
                if(!tellTable(frame, now, told)) { return told; }
            }
        }
        if(state_ == State::ending) {
            ended_.run    = run_;
            ended_.why    = why_;
            ended_.lasted = endedAt_ - began_;
            ended_.cores.clear();
            for(std::size_t i = 0; i != totals_.size(); ++i) {
                if((cores_ & (1U << i)) != 0) { ended_.cores.push_back(totals_[i]); }
            }
            if(!frame(ended_, endedAt_)) { return told; }
            state_ = State::idle;
            told   = true;
        }
        return told;
    }

private:
    enum class State : std::uint8_t {
        idle,
        running,
        ending   // no more bursts: what was sampled is told, then the end
    };

    constexpr void clear() {
        for(auto& table : tables_) { table.clear(); }
        counts_.counts.clear();
        filling_ = 0;
        telling_ = false;
        pending_ = false;
    }

    constexpr void end(ProfileEnd why,
                       ProbeTime  at) {
        if(state_ != State::running) { return; }
        state_   = State::ending;
        why_     = why;
        endedAt_ = at;
    }

    // The tables change places: the one that was filled is told from its first slot, the other (cleared) is filled.
    constexpr void change(ProbeTime now) {
        tables_[filling_].rewind();
        tellCore_    = 0;
        telling_     = true;
        filling_     = static_cast<std::uint8_t>(1U - filling_);
        filledSince_ = now;
    }

    // The table that is told, block by block, one core after the other. False: the stream has no room now.
    template<typename Frame>
    constexpr bool tellTable(Frame&&   frame,
                             ProbeTime now,
                             bool&     told) {
        auto& table = tables_[1U - filling_];
        while(true) {
            if(counts_.counts.empty()) {
                counts_.run  = run_;
                counts_.core = tellCore_;
                table.take(tellCore_, counts_.counts);
                if(counts_.counts.empty()) {
                    // nothing more of this core
                    if(tellCore_ + 1U != Limit::cores) {
                        ++tellCore_;
                        table.rewind();
                        continue;
                    }
                    table.clear();
                    telling_ = false;
                    return true;
                }
            }
            if(!frame(counts_, now)) { return false; }   // the block waits here for the next call
            counts_.counts.clear();
            told = true;
        }
    }

    // The next core asked for behind the one sampled last.
    [[nodiscard]] constexpr std::uint8_t nextCore() const {
        auto core = core_;
        do {
            core = static_cast<std::uint8_t>((core + 1U) % Limit::cores);
        } while((cores_ & (1U << core)) == 0);
        return core;
    }

    State                    state_{State::idle};
    std::uint16_t            owner_{};
    std::uint32_t            run_{};
    std::uint8_t             cores_{};
    ProfileMode              mode_{};
    ProfileEnd               why_{};
    ProbeTime                began_{};
    ProbeTime                endedAt_{};
    std::optional<ProbeTime> until_{};
    ProbeTime                retryAt_{};
    std::uint8_t             core_{};   // sampled last

    std::array<ProfileTotals, Limit::cores> totals_{};

    // counts
    std::array<Table, 2> tables_{};
    std::uint8_t         filling_{};
    bool                 telling_{};    // tables_[1 - filling_] is being told
    std::uint8_t         tellCore_{};   // whose addresses the walk takes now
    ProbeTime            filledSince_{};

    // samples: the burst in samples_ that is not on its way yet
    bool         pending_{};
    std::uint8_t pendingCore_{};
    ProbeTime    pendingAt_{};
    Micros       pendingTook_{};

    // the blocks are a kilobyte each: built here, not on a stack. Every burst is sampled into samples_, in `counts`
    // mode to be counted from there: that mode has no block of samples to tell.
    W::ProfileCounts  counts_{};
    W::ProfileSamples samples_{};
    W::ProfileEnded   ended_{};
};

}   // namespace KvasirProbe
