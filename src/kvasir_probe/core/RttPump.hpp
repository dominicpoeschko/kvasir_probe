#pragma once
// RTT on the probe: the target's up rings read by the probe itself - the reader the printer has for a J-Link
// (uc_log/host_rtt/Rings.hpp), run where the wires are - and their bytes put into the stream ring as RttData blocks
// for every client that opened RTT.
//
// One session at a time (a probe has one target); its beginning is told in the stream (RttSession): the rings' bytes
// are counted from 0 behind it. A pass takes what the rings hold (Rings::readInto: its accesses as lists, a burst of
// the debug wire each), as far as its buffer (passBytes), its time (passReadTime) and the stream ring's room go
// (passBudget()), and tells each ring's bytes in blocks of at most Limit::rttData: a ring's read offset moves only
// past bytes the probe holds, so when a client that asked for every byte is slow the target's rings fill and the
// target counts what it cannot log - loss is decided, and counted, where it is with any other reader. That it was the
// probe's side which was behind, and not the firmware that logged too much, is told in the stream (RttHeld,
// tellHeld()).
//
// What ends a session: a boot that re-initialised the block (told: RttChange::reinit, with RttLanded where a read
// offset landed in the new block), a reset the firmware announced and the probe answered or one the probe made
// itself under a session nobody reads (endForReset(), told the same way), offsets outside a ring - the clients stay
// subscribed to the stream, the next RttOpen starts the next session - and its last client closing (stop();
// stoppedForReset() where that close was for an announced reset).
//
// Where a client that joins begins (joinPoint()): a pass that takes less of a ring than it holds (its buffer, its
// time, the stream's room, or half of a ring that shares the pass with another: Cap::halfWhenShared) ends inside a
// record - the next block of that ring begins with its tail (RttData::more says so). So a new place does not begin at the stream's head but at the last point where every ring
// stood at a record boundary: the session's beginning, or behind the last pass that read every ring up to its write
// offset (the firmware moves a write offset behind a whole record - as far as it publishes its records whole, see
// PlaceStart). The stream ring keeps the blocks behind that point for as long as it has room; the joiner is handed
// them too. A session's beginning is such a point only where the read offsets are known to stand at one: this probe's
// last pass caught up (or a boot put them to 0), an odd epoch had every unread byte skipped, or - nothing read since
// the probe started - every ring's read offset stood at 0 or at its write offset (Rings::openedUnread). Else it is
// told as PlaceStart::readBefore: a reader before (this probe's last session, one it does not know of) may have left
// a ring inside a record.
#include "kvasir_probe/core/StreamRing.hpp"
#include "kvasir_probe/core/Wire.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <kvasir/Util/StaticVector.hpp>
#include <kvasir/Util/attributes.hpp>
#include <optional>
#include <span>
#include <uc_log/host_rtt/Rings.hpp>
#include <utility>
#include <variant>

namespace KvasirProbe {

/// The longest frame of the stream: a Block with a full RttData.
inline constexpr std::size_t streamFrameBytes{Frame::maxPackedSize<W::Block>};

template<std::size_t StreamBytes, std::size_t Subscribers = Limit::sessions>
class RttPump {
public:
    using Reader = uc_log::host_rtt::Rings<Limit::rttRings>;
    using Stream = StreamRing<StreamBytes, Subscribers>;
    using Cap    = uc_log::host_rtt::Cap;

    /// What the passes did since the probe started, across sessions: for the probe's report of its own speed.
    struct PassCounts {
        std::uint32_t passes{};   // passes that read the block (whatever they found)
        std::uint32_t capped{};   // of them: ended with a ring holding more than the pass took
        std::uint32_t byTime{};   // of them: stopped reading at passReadTime
        std::uint64_t bytes{};    // the bytes they read, every ring
        bool          operator==(PassCounts const&) const = default;
    };

    /// Which block of which core a session reads.
    struct Opening {
        std::uint32_t block{};
        std::uint8_t  buffers{};
        std::uint32_t epoch{};   // 0: the image has none
        std::uint8_t  core{};
        bool          operator==(Opening const&) const = default;
    };

    /// Room the stream ring must have for a pass: a frame for every ring, and for what a pass can tell besides.
    static constexpr std::size_t eventReserve{256};

    /// Where a client that joins the session can begin: a position of the stream ring, and the bytes of each up ring
    /// told in front of it.
    struct JoinPoint {
        std::uint64_t                              position{};
        std::array<std::uint32_t, Limit::rttRings> told{};
        /// Every ring stands at a record boundary there. False only for a session's beginning on read offsets not
        /// known to stand at one, and no pass has caught up since.
        bool whole{};
    };

    [[nodiscard]] constexpr bool running() const { return running_; }

    [[nodiscard]] constexpr Opening const& opening() const { return opening_; }

    [[nodiscard]] constexpr Stream& stream() { return stream_; }

    /// A session on `opening`'s block, its beginning told in the stream - in place of the one that runs, if one does.
    /// False, and nothing changed (a session that runs goes on): no control block with these buffers is there (or it
    /// cannot be read).
    template<uc_log::host_rtt::Environment E>
    constexpr bool start(E&             environment,
                         Opening const& opening,
                         ProbeTime      now) {
        auto opened
          = Reader::open(environment,
                         opening.block,
                         opening.buffers,
                         opening.epoch == 0 ? std::nullopt : std::optional{opening.epoch});
        if(!opened) { return false; }
        // (what the session before left unsettled on this same boot: a read offset the target never took)
        if(reader_) { opened->goOnFrom(*reader_); }
        reader_      = std::move(opened);
        auto& reader = *reader_;
        running_     = true;
        hidden_.reset();
        heldSince_.reset();
        held_     = {};
        opening_  = opening;
        rebooted_ = false;
        told_.fill(0);
        blockThere_ = true;
        block_.body.template emplace<W::RttData>();
        ++session_;
        boots_ = reader.epochKnown() ? bootWords(environment, opening.epoch, reader) : std::nullopt;
        // told now, or - the stream ring full of what its clients have not acknowledged - as soon as it has room, in
        // front of everything else of the session (tellSession())
        sessionDue_   = W::RttSession{.number = session_,
                                      .epoch  = reader.sessionEpoch(),
                                      .fenced = reader.epochKnown(),
                                      .boots  = boots_};
        sessionDueAt_ = now;
        static_cast<void>(tellSession());
        // an odd epoch at the open: every unread byte was skipped, the read offsets stand at the write offsets; else
        // where this probe's last pass left them or, nothing read since it started, where a boot or a reader put them
        boundary_  = reader.staleSkipped() || boundary_.value_or(reader.openedUnread());
        join_      = JoinPoint{.position = stream_.head(), .told = told_, .whole = *boundary_};
        beginning_ = join_;
        return true;
    }

    /// Where a client that joins now begins; nullopt: no session runs, or the stream ring no longer holds the
    /// blocks behind the last point every ring stood at a record boundary (the target logs faster than a pass
    /// catches up, and the oldest blocks made room for new ones).
    [[nodiscard]] constexpr std::optional<JoinPoint> joinPoint() const {
        if(!running_ || !join_ || !stream_.holds(join_->position)) { return std::nullopt; }
        return join_;
    }

    /// Where the session that runs (or ran last) began - behind its RttSession block -, as long as the stream ring
    /// still holds that point; nullopt: none began yet, or the oldest blocks of it made room for new ones. A record
    /// boundary only where the session began on one (JoinPoint::whole).
    [[nodiscard]] constexpr std::optional<JoinPoint> beginning() const {
        if(!beginning_ || !stream_.holds(beginning_->position)) { return std::nullopt; }
        return beginning_;
    }

    /// Whether the last pass read every ring up to the write offset it saw (not a pass that failed, or met the core in
    /// its reset: it saw none) - where the target's last whole record
    /// ends (the firmware moves a write offset behind a record, not into it).
    [[nodiscard]] constexpr bool caughtUp() const { return sawRings_ && boundary_.value_or(false); }

    /// The number of the session that runs, or ran last; 0: none yet.
    [[nodiscard]] constexpr std::uint32_t session() const { return session_; }

    /// The session ended by its clients (nobody is left to tell): nothing is read from the target any more. Where
    /// the rings' read offsets stand is kept: whether the next session begins at a record boundary, and which of them
    /// the target may not have taken (Rings::goOnFrom).
    constexpr void stop() {
        running_ = false;
        join_.reset();
        sessionDue_.reset();
    }

    /// The last session was ended by a boot (RttChange::reinit) and none runs since: the next one can begin on the
    /// same opening once the boot has set its block up again.
    [[nodiscard]] constexpr bool endedByBoot() const { return !running_ && rebooted_; }

    /// The session ends because the target resets now (a reset it announced, answered; the probe's own reset or
    /// flashing of it where no pass would see the boot): told as a boot's end (RttChange::reinit) - the boot's init
    /// puts every read offset to 0 -, and the next session can begin on the same opening once that boot has set its
    /// block up.
    constexpr void endForReset(ProbeTime now) {
        if(!running_) { return; }
        running_ = false;
        join_.reset();
        // (a session whose beginning the stream never had room for: nothing of it is there, so not its end either -
        // a place that reads the stream would take that end for a second one of the session before)
        if(tellSession()) {
            tell(W::RttEvent{.what = RttChange::reinit, .ring = 0, .bytes = 0}, now);
        }
        sessionDue_.reset();
        boundary_ = true;
        rebooted_ = true;
    }

    /// The session its clients stopped (stop()) was stopped for a reset the firmware announced: the next one can
    /// begin on the same opening once the boot has set its block up, as behind endForReset() - nothing is told, the
    /// clients' close marks ended the session for them (and the close's drain left the offsets where it caught up, or
    /// did not: as for any stop). No-op while a session runs: its passes see the boot, or it ends otherwise.
    constexpr void stoppedForReset() {
        if(running_) { return; }
        rebooted_ = true;
    }

    /// The stream ring's bytes that no client which wants every one has acknowledged yet.
    [[nodiscard]] constexpr std::size_t streamHeld() const { return StreamBytes - stream_.room(); }

    /// The beginning of the session that runs, where start() found no room for it in the stream ring: told now if
    /// there is room. True: told, or none waits. Everything the pump tells asks this first, so a session's
    /// beginning stands in front of its blocks, marks and end whenever it gets into the stream. (An open is not
    /// refused for this room: the client that comes back to its place makes the room - by taking what the place
    /// holds - and takes that only with RTT open.)
    constexpr bool tellSession() {
        if(!sessionDue_) { return true; }
        note_.at       = sessionDueAt_;
        note_.position = stream_.head();
        note_.body.template emplace<W::RttSession>(*sessionDue_);
        frame_.clear();
        if(!Frame::append(frame_, note_)) {
            ++blocksLost_;
            sessionDue_.reset();
            return true;
        }
        if(!stream_.append(std::span<std::byte const>{frame_})) { return false; }
        sessionDue_.reset();
        // a client that joins the session begins behind its beginning, as where start() told it at once (nothing of
        // the session stands in front of it: the join point is where start() left it)
        if(join_) { join_->position = stream_.head(); }
        if(beginning_) { beginning_->position = stream_.head(); }
        return true;
    }

    /// Whether the stream ring has room for something told besides a pass (a mark).
    [[nodiscard]] constexpr bool hasRoomToTell() const { return stream_.room() >= eventReserve; }

    /// The last pass met the core in a reset, or zeros where its block was: whether a boot ended the session a later
    /// one finds out.
    [[nodiscard]] constexpr bool hidden() const { return hidden_.has_value(); }

    /// What a client that opens or joins is told about the session.
    constexpr void describe(W::RttOpened& opened) const {
        if(!running_ || !reader_) { return; }
        auto const& reader  = *reader_;
        opened.session      = session_;
        opened.epoch        = reader.sessionEpoch();
        opened.fenced       = reader.epochKnown();
        opened.boots        = boots_;
        opened.staleSkipped = reader.staleSkipped();
        for(auto const& ring : reader.up()) {
            opened.up.push_back(
              RttRing{.size = ring.size, .namePointer = ring.namePointer, .flags = ring.flags});
        }
        for(auto const& ring : reader.down()) {
            opened.down.push_back(
              RttRing{.size = ring.size, .namePointer = ring.namePointer, .flags = ring.flags});
        }
        for(std::size_t i = 0; i != reader.up().size(); ++i) { opened.told.push_back(told_[i]); }
    }

    /// Bytes of each up ring told since the session opened.
    [[nodiscard]] constexpr std::span<std::uint32_t const> told() const {
        return std::span{told_}.first(running_ && reader_ ? reader_->up().size() : 0);
    }

    /// The up rings of the session that runs, as its control block described them; none without one.
    [[nodiscard]] constexpr std::span<uc_log::host_rtt::Ring const> upRings() const {
        return running_ && reader_ ? reader_->up() : std::span<uc_log::host_rtt::Ring const>{};
    }

    [[nodiscard]] constexpr PassCounts const& passCounts() const { return counts_; }

    /// Bytes a pass takes of all rings together, at most: its buffer.
    static constexpr std::size_t passBytes{4096};
    /// How long a pass reads ring bytes (uc_log::host_rtt::PassBounds::readTime; one step of a KiB more at most): a
    /// client's request waits behind one pass, so this bounds its answer. The same in every image - a slow probe
    /// (a sanitize build) takes less a pass, not longer.
    static constexpr std::chrono::microseconds passReadTime{4000};
    /// How long the passes of a session meet the core in a reset, or zeros where its block was, before the clients are
    /// told: a reset of the target's own is over within milliseconds, a person asks after a second where the log is.
    static constexpr std::chrono::seconds hiddenTold{1};
    /// Two such passes this far apart at most: the time between them was the reset's too (a turn or a few between them,
    /// some of whose accesses failed). Further apart - another client's flashing, a target that did not answer, a full
    /// stream ring - nothing is known of the time between them: it does not count, the second can be another reset's.
    static constexpr std::chrono::milliseconds hiddenGap{100};
    /// What a frame of the stream takes beside its ring bytes, at most.
    static constexpr std::size_t frameOverhead{streamFrameBytes - Limit::rttData};

    /// Whether the stream ring has room for a pass: for a block and what is kept for events.
    [[nodiscard,
      KVASIR_HOT_FUNC]] constexpr bool
    hasRoom() const {
        return running_ && stream_.room() >= streamFrameBytes + eventReserve;
    }

    /// A pass is due and there is no room for it (hasRoom()): a client that asked for every byte is behind. What that
    /// cost the target the next pass finds out (tellHeld()).
    constexpr void holdBack(ProbeTime now) {
        if(!heldSince_) { heldSince_ = now; }
    }

    /// Between two RttHeld blocks at least: what comes in between is added to the next one, so that a client that is
    /// behind gets no more to read for it.
    static constexpr std::chrono::seconds heldTold{1};

    /// The ring bytes a pass may take with the stream ring as it is: every block they are told in has room, and
    /// eventReserve stays free. A ring's bytes go in blocks of Limit::rttData and a last one of what is left, so
    /// n bytes of r rings are at most n / Limit::rttData + r blocks.
    [[nodiscard,
      KVASIR_HOT_FUNC]] constexpr std::size_t
    passBudget() const {
        if(!running_ || !reader_ || !hasRoom()) { return 0; }
        std::size_t const room  = stream_.room() - eventReserve;
        std::size_t const fixed = reader_->up().size() * frameOverhead;
        if(room <= fixed) { return 0; }
        return std::min(passBytes,
                        ((room - fixed) * Limit::rttData) / (Limit::rttData + frameOverhead));
    }

    /// One pass over the rings, if a session runs and the stream ring has room for a block. True: bytes were read or
    /// the session's state changed (there may be more at once); false: nothing to do now.
    /// An environment that looks at the core with the pass's accesses (uc_log::host_rtt::ResetWitness) does so before
    /// anything of the pass is told: what it tells stands in front of the pass's blocks.
    template<uc_log::host_rtt::Environment E>
    [[KVASIR_HOT_FUNC]] constexpr bool pass(E&        environment,
                                            Cap       cap,
                                            ProbeTime now) {
        if(!running_ || !reader_ || !hasRoom()) { return false; }
        auto& reader = *reader_;
        static_cast<void>(tellSession());
        auto const                                          rings = reader.up().size();
        std::array<uc_log::host_rtt::Part, Limit::rttRings> parts{};
        auto const                                          result = reader.readInto(
          environment,
          std::span{pass_},
          std::span{parts}.first(rings),
          cap,
          uc_log::host_rtt::PassBounds{.most = passBudget(), .readTime = passReadTime});
        ++counts_.passes;
        if(result.end == uc_log::host_rtt::PassEnd::done && !reader.caughtUp()) {
            ++counts_.capped;
        }
        if(result.byTime) { ++counts_.byTime; }
        if(heldSince_ || held_.times != 0) {
            tellHeld(reader, std::span{parts}.first(rings), result.end, now);
        }
        bool  did{};
        auto& data = std::get<W::RttData>(block_.body);
        for(std::size_t i = 0; i != rings; ++i) {
            if(parts[i].bytes == 0) { continue; }
            auto bytes = std::span<std::byte const>{pass_}.subspan(parts[i].at, parts[i].bytes);
            bool const left = reader.left()[i] != 0;
            while(!bytes.empty()) {
                auto const n = std::min<std::size_t>(bytes.size(), Limit::rttData);
                block_.at    = now;
                data.ring    = static_cast<std::uint8_t>(i);
                data.epoch   = reader.sessionEpoch();
                data.offset  = told_[i];
                // as one block: nothing filled first, no element at a time
                data.data.resize_and_overwrite(n, [&](std::byte* to, std::size_t count) {
                    std::ranges::copy(bytes.first(count), to);
                    return count;
                });
                // the ring's next block of this pass, or bytes the pass left in the target's ring
                data.more = n != bytes.size() || left;
                append(block_);
                told_[i] += static_cast<std::uint32_t>(n);
                counts_.bytes += n;
                bytes = bytes.subspan(n);
            }
            did = true;
        }
        using uc_log::host_rtt::PassEnd;
        // what the pass read ends on a record boundary only where it read every ring up to its write offset; a pass
        // that failed in between moved some read offsets and not others (one that failed before it moved any leaves
        // them where they were)
        sawRings_ = result.end != PassEnd::failed && result.end != PassEnd::reset;
        if(sawRings_ || result.unsaved != 0) {
            boundary_ = result.end == PassEnd::done && reader.caughtUp();
        }
        if(boundary_.value_or(false)) {
            join_ = JoinPoint{.position = stream_.head(), .told = told_, .whole = true};
        }
        if(result.end == PassEnd::reset) {
            did = tellHidden(reader.state().there, now) || did;
        } else if(result.end != PassEnd::failed && hidden_) {
            if(hidden_->told) {
                tell(W::RttEvent{.what = RttChange::resetOver, .ring = 0, .bytes = 0}, now);
                did = true;
            }
            hidden_.reset();
        }
        switch(result.end) {
        case PassEnd::done:
            if(reader.state().there != blockThere_) {
                blockThere_ = reader.state().there;
                tell(W::RttEvent{.what  = blockThere_ ? RttChange::blockBack : RttChange::blockGone,
                                 .ring  = 0,
                                 .bytes = 0},
                     now);
                did = true;
            }
            break;
        case PassEnd::reinit:
            // every read offset the pass wrote between its two looks at the epoch can have landed in the new block
            for(auto const& landed : reader.landedAll()) {
                tell(W::RttLanded{.ring        = static_cast<std::uint8_t>(landed.ring),
                                  .staleOffset = landed.staleOffset,
                                  .writeOffset = landed.writeOffset,
                                  .size        = landed.size,
                                  .window = std::chrono::duration_cast<ProbeTime>(landed.window)},
                     now);
            }
            running_ = false;
            join_.reset();
            tell(W::RttEvent{.what = RttChange::reinit, .ring = 0, .bytes = 0}, now);
            // the boot's init put every read offset to 0 (and a stale one that landed back to 0)
            boundary_ = true;
            rebooted_ = true;
            did       = true;
            break;
        case PassEnd::offsetsOutOfRange:
            running_ = false;
            join_.reset();
            tell(W::RttEvent{.what  = RttChange::offsetsOutOfRange,
                             .ring  = static_cast<std::uint8_t>(result.ring),
                             .bytes = 0},
                 now);
            did = true;
            break;
        case PassEnd::failed:
            if(result.unsaved != 0) {
                tell(W::RttEvent{.what = RttChange::lost, .ring = 0, .bytes = result.unsaved}, now);
                did = true;
            }
            break;
        // failedAfterData: what was read is told, the access that failed is tried again. reset: nothing was read;
        // whether it was a boot, a later pass finds out (tellHidden() above)
        case PassEnd::failedAfterData:
        case PassEnd::reset:           break;
        }
        return did;
    }

    /// Into down ring `ring`, as much as fits: the bytes taken; nullopt: no session, or a memory access failed.
    template<uc_log::host_rtt::Environment E>
    constexpr std::optional<std::size_t> write(E&                         environment,
                                               std::size_t                ring,
                                               std::span<std::byte const> data) {
        if(!running_ || !reader_) { return std::nullopt; }
        return reader_->write(environment, ring, data);
    }

    /// `event` as a block of the stream, for every subscriber, with its position in it. A block the ring has no room
    /// for is counted.
    template<typename Event>
    constexpr void tell(Event const& event,
                        ProbeTime    now) {
        static_cast<void>(tellSession());
        note_.at = now;
        note_.body.template emplace<Event>(event);
        append(note_);
    }

    /// `event` as a frame at the end of `out` (one subscriber's own channel, not the ring). False: no room.
    template<typename Event,
             typename Buffer>
    constexpr bool frameInto(Buffer&      out,
                             Event const& event,
                             ProbeTime    now) {
        note_.at = now;
        note_.position.reset();   // not one of the ring's
        note_.body.template emplace<Event>(event);
        return Frame::append(out, note_);
    }

    /// Blocks the stream ring had no room for since the probe started (only what a pass tells besides its data can
    /// meet a full ring: a pass does not run without room for its data).
    [[nodiscard]] constexpr std::uint32_t blocksLost() const { return blocksLost_; }

private:
    // Behind a pass that saw the rings after a stretch held back (holdBack()): one of them with less than a quarter of
    // its size free had no room for some of what the target logged meanwhile, or soon would not have - told in front of
    // what the pass read (RttHeld), at most once in heldTold. A stretch that left every ring more room cost nothing and
    // is not told. (`waiting` is what the pass took and left: a target that logs on while its one ring is read counts
    // too.) Out of line, in flash: a pass that was not held back does not come here.
    [[gnu::noinline]] constexpr void tellHeld(Reader const&                           reader,
                                              std::span<uc_log::host_rtt::Part const> parts,
                                              uc_log::host_rtt::PassEnd               end,
                                              ProbeTime                               now) {
        using uc_log::host_rtt::PassEnd;
        bool const over = end == PassEnd::reinit || end == PassEnd::offsetsOutOfRange;
        if(over) {
            heldSince_.reset();   // the rings that filled meanwhile are not there any more
        } else if(heldSince_ && (end == PassEnd::done || end == PassEnd::failedAfterData)) {
            auto const stretch = now - *heldSince_;
            heldSince_.reset();
            bool full{};
            for(std::size_t i = 0; i != parts.size(); ++i) {
                std::uint32_t const size = reader.up()[i].size;
                std::uint32_t const waiting
                  = std::min(size, static_cast<std::uint32_t>(parts[i].bytes) + reader.left()[i]);
                if((size - waiting) >= size / 4U) { continue; }
                full = true;
                // the fullest of them, by the share of its size
                if(held_.size == 0
                   || std::uint64_t{waiting} * held_.size > std::uint64_t{held_.waiting} * size)
                {
                    held_.ring    = static_cast<std::uint8_t>(i);
                    held_.waiting = waiting;
                    held_.size    = size;
                }
            }
            if(full) {
                held_.length += stretch;
                ++held_.times;
            }
        }
        if(held_.times == 0 || (now < heldAgainAt_ && !over)) { return; }
        tell(held_, now);
        held_        = {};
        heldAgainAt_ = now + heldTold;
    }

    // A pass ended by the core's reset, or by zeros in place of the block (PassEnd::reset): the passes look on for as long
    // as it takes, and once they found nothing else for hiddenTold the clients are told why no log comes - a reset
    // that was seen and does not end, or only a block that is gone. True: told.
    // `there`: the last pass found the block.
    constexpr bool tellHidden(bool      there,
                              ProbeTime now) {
        if(!hidden_) { hidden_ = Hidden{.last = now}; }
        auto const gone = now - std::exchange(hidden_->last, now);
        if(gone <= hiddenGap) { hidden_->length += gone; }
        hidden_->byReset = hidden_->byReset || there;   // (zeros alone say nothing of a reset)
        if(hidden_->length < hiddenTold) { return false; }
        bool did{};
        if(hidden_->byReset && !std::exchange(hidden_->told, true)) {
            tell(W::RttEvent{.what = RttChange::heldInReset, .ring = 0, .bytes = 0}, now);
            did = true;
        }
        if(!there && std::exchange(blockThere_, false)) {
            tell(W::RttEvent{.what = RttChange::blockGone, .ring = 0, .bytes = 0}, now);
            did = true;
        }
        return did;
    }

    // The words behind the epoch at `epoch` (uc_log::probe::BootWords), read between two reads of it that both say the
    // session's: nullopt where they cannot be read or the epoch is not the session's any more (a boot since the open:
    // they would be its). Read again where the core was in a reset meanwhile (Rings.hpp: words read then are not the
    // target's), for bootWordsWithin.
    static constexpr std::chrono::milliseconds bootWordsWithin{10};

    template<uc_log::host_rtt::Environment E>
    static constexpr std::optional<uc_log::probe::BootWords> bootWords(E&            environment,
                                                                       std::uint32_t epoch,
                                                                       Reader&       reader) {
        std::array<std::byte, uc_log::probe::bootWordCount * sizeof(std::uint32_t)> raw{};
        auto const deadline = environment.now() + bootWordsWithin;
        while(true) {
            std::array<std::byte, sizeof(std::uint32_t)> behind{};
            std::array<uc_log::host_rtt::Access, 3>      list{
              uc_log::host_rtt::Access{.address = epoch,    .out = raw, .value = 0},
              uc_log::host_rtt::Access{.address = epoch, .out = behind, .value = 0}
            };
            auto const looked = Reader::carryOutLooked(environment, std::span{list}, 2);
            if(looked.reset) { reader.resetShown(environment.now()); }
            if(looked.done != 2) { return std::nullopt; }
            auto const first = uc_log::host_rtt::Block::word(raw, 0);
            auto const last  = uc_log::host_rtt::Block::word(behind, 0);
            if(!looked.reset && first == reader.sessionEpoch() && last == first) { break; }
            // (zeros: a reset's whose look somebody took, else a boot's word)
            bool const zeros = first == 0 || last == 0;
            if((!looked.reset && !zeros) || environment.now() >= deadline) { return std::nullopt; }
            environment.wait(Reader::epochPoll);
        }
        std::array<std::uint32_t, uc_log::probe::bootWordCount> words{};
        for(std::size_t i = 0; i != raw.size(); ++i) {
            words[i / sizeof(std::uint32_t)] |= std::to_integer<std::uint32_t>(raw[i])
                                             << (8U * (i % sizeof(std::uint32_t)));
        }
        static_assert(uc_log::probe::bootWordsOffset == sizeof(std::uint32_t));
        return uc_log::probe::bootWordsOf(words);
    }

    // `block` into the ring, known to its clients by where it starts there
    [[KVASIR_HOT_FUNC]] constexpr void append(W::Block& block) {
        block.position = stream_.head();
        frame_.clear();
        if(!Frame::append(frame_, block) || !stream_.append(std::span<std::byte const>{frame_})) {
            ++blocksLost_;
        }
    }

    // what the passes meet since they were hidden the rings (tellHidden()): the last such pass, and for how long together
    struct Hidden {
        ProbeTime last{};
        ProbeTime length{};
        bool      byReset{};
        bool      told{};
    };

    std::optional<Reader>                      reader_{};   // the session that runs, or ran last
    bool                                       running_{};
    std::optional<Hidden>                      hidden_{};
    Opening                                    opening_{};
    std::array<std::uint32_t, Limit::rttRings> told_{};
    bool                                       blockThere_{true};
    bool                                       rebooted_{};   // the last session ended by a boot
    // whether the rings' read offsets stand at record boundaries: the last pass read every ring up to its write
    // offset, or a boot put them to 0; nullopt: nothing read since the probe started (start() looks at the rings)
    std::optional<bool>      boundary_{};
    bool                     sawRings_{true};   // the last pass saw the rings (caughtUp())
    std::optional<JoinPoint> join_{};
    std::optional<JoinPoint> beginning_{};   // where the session that runs began (beginning())
    std::uint32_t            session_{};
    // the beginning of the session that runs, not told yet: the stream ring had no room for it (tellSession())
    std::optional<W::RttSession> sessionDue_{};
    ProbeTime                    sessionDueAt_{};
    // the words behind the epoch as the session began (RttSession::boots)
    std::optional<uc_log::probe::BootWords> boots_{};
    std::uint32_t                           blocksLost_{};
    // passes held back (holdBack()): since when, and what is not told of it yet (tellHeld()), told next when
    std::optional<ProbeTime> heldSince_{};
    W::RttHeld               held_{};
    ProbeTime                heldAgainAt_{};
    PassCounts               counts_{};
    Stream                   stream_{};
    // what a pass read, every ring's bytes behind those of the ring before it; and the block they are told in
    std::array<std::byte, passBytes>                  pass_{};
    W::Block                                          block_{};
    W::Block                                          note_{};
    Kvasir::StaticVector<std::byte, streamFrameBytes> frame_{};
};

}   // namespace KvasirProbe
