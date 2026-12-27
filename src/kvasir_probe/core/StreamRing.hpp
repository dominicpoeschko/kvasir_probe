#pragma once
// What the probe has read for its clients' streams and not handed to all of them yet: one ring of whole frames (each
// as the wire's Frame::append writes it: its body's length in four bytes, then the body) and a cursor for every subscriber. The
// bytes are stored once, however many clients take them.
//
// A subscriber either asked for every frame (lossless) - then a frame keeps its place until that subscriber has
// acknowledged it (acknowledge(): taking a frame only hands it to a connection, which can die with it), and room()
// shrinks while it lags: the producer holds back. What was handed out and not acknowledged can be handed out again
// (rewind(): the subscriber's next connection begins there). Or it did not ask: then the oldest frames make room for
// new ones, and a subscriber that had not taken them yet skips them, counted (takeGap()).
//
// A subscriber that ends (end()) gets nothing appended from then on, and is gone with the last frame it had - taken,
// and for one that asked for every frame also acknowledged. One that is paused (pause()) is handed nothing appended
// from then on either, but stays: the frames keep their place for it until it is unpaused.
#include "kvasir_probe/core/Wire.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <kvasir/Util/attributes.hpp>
#include <span>
#include <utility>

namespace KvasirProbe {

template<std::size_t Bytes, std::size_t Subscribers>
class StreamRing {
public:
    /// The bytes in front of a frame's body that hold the body's length.
    static constexpr std::size_t lengthBytes{Frame::headerSize};

    /// The longest frame that can be appended now without taking a frame from a subscriber that asked for every one
    /// and has not acknowledged it.
    [[nodiscard,
      KVASIR_HOT_FUNC]] constexpr std::size_t
    room() const {
        std::uint64_t held{head_};
        for(auto const& s : subscribers_) {
            if(s.used && s.lossless) { held = std::min(held, s.acknowledged); }
        }
        return Bytes - static_cast<std::size_t>(head_ - held);
    }

    /// Whether `slot` is one of the subscribers room() is bounded by: it asked for every frame, has not acknowledged
    /// one that is still held, and no other that asked for every frame has acknowledged fewer.
    [[nodiscard]] constexpr bool holdsTheRoom(std::size_t slot) const {
        auto const& s = subscribers_[slot];
        if(!s.used || !s.lossless || s.acknowledged == head_) { return false; }
        return std::ranges::none_of(subscribers_, [&](Subscriber const& other) {
            return other.used && other.lossless && other.acknowledged < s.acknowledged;
        });
    }

    /// The position the next frame appended gets: positions count every byte ever appended, a frame is known by
    /// the position it starts at.
    [[nodiscard]] constexpr std::uint64_t head() const { return head_; }

    /// `frame` (one whole frame) appended; the oldest frames go for it where the ring is full. False, and nothing
    /// changed: it is longer than room().
    [[KVASIR_HOT_FUNC]] constexpr bool append(std::span<std::byte const> frame) {
        if(frame.size() > room()) { return false; }
        while(Bytes - static_cast<std::size_t>(head_ - tail_) < frame.size()) { dropOldest(); }
        put(head_, frame);
        head_ += frame.size();
        headAt_ += frame.size();
        if(headAt_ >= Bytes) { headAt_ -= Bytes; }
        return true;
    }

    /// `slot` gets every frame appended from now on.
    constexpr void subscribe(std::size_t slot,
                             bool        lossless) {
        subscribeAt(slot, lossless, head_);
    }

    /// `slot` gets every frame from the one that starts at `position` on (a frame the ring holds, or the head).
    constexpr void subscribeAt(std::size_t   slot,
                               bool          lossless,
                               std::uint64_t position) {
        subscribers_[slot] = Subscriber{.used         = true,
                                        .lossless     = lossless,
                                        .ended        = false,
                                        .paused       = false,
                                        .cursor       = position,
                                        .acknowledged = position,
                                        .until        = 0,
                                        .gap          = 0};
    }

    /// Whether the frames from `position` on are all still held: a subscriber can begin there.
    [[nodiscard]] constexpr bool holds(std::uint64_t position) const {
        return position >= tail_ && position <= head_;
    }

    /// `slot` has the frame that starts at `position`, and every frame in front of it: their place is free again.
    /// False, and nothing changed: no frame it was handed and has not acknowledged starts there (or it did not ask
    /// for every frame: such a subscriber has nothing to acknowledge).
    constexpr bool acknowledge(std::size_t   slot,
                               std::uint64_t position) {
        auto& s = subscribers_[slot];
        if(!s.used || position >= s.cursor) { return false; }
        // from the first frame that is not acknowledged, frame by frame: a position in front of it, or inside a
        // frame, is never met (and one that did not ask for every frame has no frame between the two)
        auto start = s.acknowledged;
        while(start < position) { start += frameSizeAt(start); }
        if(start != position) { return false; }
        s.acknowledged = position + frameSizeAt(position);
        goneWithItsLast(s);
        return true;
    }

    /// What `slot` was handed and has not acknowledged is handed to it again: its next connection begins there.
    constexpr void rewind(std::size_t slot) {
        auto& s = subscribers_[slot];
        if(s.used) { s.cursor = s.acknowledged; }
    }

    /// Bytes of frames `slot` has still to get or to acknowledge.
    [[nodiscard,
      KVASIR_HOT_FUNC]] constexpr std::size_t
    owed(std::size_t slot) const {
        auto const& s = subscribers_[slot];
        if(!s.used) { return 0; }
        return static_cast<std::size_t>((s.ended ? s.until : head_) - s.acknowledged);
    }

    /// `slot` at once, with what it had not taken.
    constexpr void unsubscribe(std::size_t slot) { subscribers_[slot] = Subscriber{}; }

    /// `slot` gets nothing that is appended from now on; what it has not taken (and, having asked for every frame,
    /// not acknowledged) yet is still its, and with the last of that it is no subscriber any more.
    constexpr void end(std::size_t slot) {
        auto& s = subscribers_[slot];
        if(!s.used) { return; }
        s.ended = true;
        s.until = head_;
        goneWithItsLast(s);
    }

    /// `slot` is handed the frames in front of this moment and none behind it, until unpause(): what is appended
    /// meanwhile keeps its place for it (its client is away and comes back).
    constexpr void pause(std::size_t slot) {
        auto& s = subscribers_[slot];
        if(!s.used || s.ended || s.paused) { return; }
        s.paused = true;
        s.until  = head_;
    }

    constexpr void unpause(std::size_t slot) { subscribers_[slot].paused = false; }

    /// Whether `slot` is a subscriber, or one that ended and is still owed frames.
    [[nodiscard]] constexpr bool subscribed(std::size_t slot) const {
        return subscribers_[slot].used;
    }

    /// Whether anybody takes what is appended from now on.
    [[nodiscard]] constexpr bool anyOpen() const {
        return std::ranges::any_of(subscribers_,
                                   [](Subscriber const& s) { return s.used && !s.ended; });
    }

    /// The position of the frame `slot` gets next (what it acknowledges that frame by).
    [[nodiscard]] constexpr std::uint64_t nextPosition(std::size_t slot) const {
        return subscribers_[slot].cursor;
    }

    /// The size of the frame `slot` gets next; 0: it has them all.
    [[nodiscard,
      KVASIR_HOT_FUNC]] constexpr std::size_t
    nextSize(std::size_t slot) const {
        auto const& s = subscribers_[slot];
        if(!s.used || s.cursor >= (s.ended || s.paused ? s.until : head_)) { return 0; }
        return frameSizeAt(s.cursor);
    }

    /// The next frame of `slot` into the front of `out` and taken: its size. 0, and nothing taken: there is none, or
    /// `out` is shorter than it.
    [[KVASIR_HOT_FUNC]] constexpr std::size_t take(std::size_t          slot,
                                                   std::span<std::byte> out) {
        auto const size = nextSize(slot);
        if(size == 0 || size > out.size()) { return 0; }
        auto& s = subscribers_[slot];
        get(s.cursor, out.first(size));
        s.cursor += size;
        if(!s.lossless) { s.acknowledged = s.cursor; }
        goneWithItsLast(s);
        return size;
    }

    /// Bytes of frames that went by `slot` untaken since this was asked last.
    [[nodiscard]] constexpr std::uint32_t takeGap(std::size_t slot) {
        return std::exchange(subscribers_[slot].gap, 0U);
    }

    /// Bytes of frames held (for whoever has taken the fewest).
    [[nodiscard]] constexpr std::size_t held() const {
        return static_cast<std::size_t>(head_ - tail_);
    }

private:
    struct Subscriber {
        bool          used{};
        bool          lossless{};
        bool          ended{};    // it gets the frames in front of `until` only
        bool          paused{};   // it is handed the frames in front of `until` only, for now
        std::uint64_t cursor{};   // the position of the frame it gets next
        // every frame in front of this is done with: for one that asked for every frame what it acknowledged, for
        // any other what it took or what went by it
        std::uint64_t acknowledged{};
        std::uint64_t until{};
        std::uint32_t gap{};
    };

    static constexpr void goneWithItsLast(Subscriber& s) {
        if(s.ended && s.acknowledged == s.until) { s = Subscriber{}; }
    }

    // positions count every byte ever appended; a byte's place in the ring is its position modulo the ring's size -
    // found from the head's place, which append() keeps: every position asked for is the start of a frame the ring
    // holds, or the head (at most the ring's size behind the head), and a ring of any size takes no 64-bit division
    // here (a library call on the probe's core, on every frame)
    [[nodiscard]] constexpr std::size_t at(std::uint64_t position) const {
        std::size_t const behind = static_cast<std::size_t>(head_ - position);
        return headAt_ >= behind ? headAt_ - behind : headAt_ + Bytes - behind;
    }

    // `bytes` from `position` on, and back: the part up to the storage's end and the part from its start, each as
    // one block (a frame is a kilobyte; a byte at a time through at() was a third of what a block of log cost)
    [[KVASIR_HOT_FUNC]] constexpr void put(std::uint64_t              position,
                                           std::span<std::byte const> bytes) {
        std::size_t const from  = at(position);
        std::size_t const first = std::min(bytes.size(), Bytes - from);
        std::ranges::copy(bytes.first(first), std::span{data_}.subspan(from, first).begin());
        std::ranges::copy(bytes.subspan(first), data_.begin());
    }

    [[KVASIR_HOT_FUNC]] constexpr void get(std::uint64_t        position,
                                           std::span<std::byte> out) const {
        std::size_t const from  = at(position);
        std::size_t const first = std::min(out.size(), Bytes - from);
        std::ranges::copy(std::span{data_}.subspan(from, first), out.begin());
        std::ranges::copy(std::span{data_}.first(out.size() - first), out.subspan(first).begin());
    }

    // the frame's header may wrap round the end of the ring: copied out first
    [[nodiscard,
      KVASIR_HOT_FUNC]] constexpr std::size_t
    frameSizeAt(std::uint64_t position) const {
        std::array<std::byte, lengthBytes> header{};
        std::size_t                        place = at(position);
        for(auto& b : header) {
            b     = data_[place];
            place = place + 1 == Bytes ? 0 : place + 1;
        }
        return Frame::wanted(header);
    }

    // The oldest frame gone; a subscriber that was to get it next gets the one after it, and has a gap.
    constexpr void dropOldest() {
        auto const size = frameSizeAt(tail_);
        for(auto& s : subscribers_) {
            // (only one that did not ask for every frame can still stand here: room() kept the others' frames)
            if(s.used && s.cursor == tail_) {
                s.cursor += size;
                s.acknowledged = s.cursor;
                s.gap += static_cast<std::uint32_t>(size);
                goneWithItsLast(s);
            }
        }
        tail_ += size;
    }

    std::array<std::byte, Bytes>        data_{};
    std::array<Subscriber, Subscribers> subscribers_{};
    std::uint64_t                       head_{};     // where the next frame goes
    std::size_t                         headAt_{};   // its place in data_: head_ % Bytes
    std::uint64_t                       tail_{};     // the oldest frame held
};

}   // namespace KvasirProbe
