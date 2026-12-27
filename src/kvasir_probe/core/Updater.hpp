#pragma once
// The update of the probe's own firmware, as uc_log/probe/Update.hpp describes it, without the board and without the
// bytes of the connection: the messages of one client in, their replies out, the image written through an UpdateSlot
// into the place for an image that does not run.
//
// One update at a time: the client that has it owns it until its connection ends or it is refused something. An update
// that ends before its Commit was answered `ok` - at any byte, for any reason - is dropped: the slot is the one that
// does not run, so the image that runs is untouched, and the next update begins at 0. A Commit is answered `ok` only
// once the image was read back whole with the check value the client gave and the slot says it is an image of this
// probe for its chip; the slot then marks it to be tried, and the probe restarts into it (Probe.hpp).
#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <uc_log/probe/Update.hpp>
#include <variant>

namespace KvasirProbe {

/// The place for the next image of the probe's own firmware.
template<typename T>
concept UpdateSlot = requires(T&                         s,
                              T const&                   cs,
                              std::uint32_t              at,
                              std::span<std::byte const> in,
                              std::span<std::byte>       out) {
    /// Bytes an image may have.
    { cs.capacity() } -> std::same_as<std::uint32_t>;
    /// An image of `at` bytes comes now; what the slot held is given up. False: the slot cannot be had.
    { s.begin(at) } -> std::same_as<bool>;
    /// The image's bytes from `at` on, in order. False: not written.
    { s.write(at, in) } -> std::same_as<bool>;
    /// What write() keeps back (a sector's buffer), written. False: not written.
    { s.finish() } -> std::same_as<bool>;
    /// The slot's bytes from `at` on, as they are written. False: not read.
    { s.read(at, out) } -> std::same_as<bool>;
    /// Whether the image of `at` bytes in the slot is one of this probe's firmware, for its chip.
    { s.forThisProbe(at) } -> std::same_as<bool>;
    /// The image of `at` bytes is to be tried at the next start. False: it could not be marked.
    { s.seal(at) } -> std::same_as<bool>;
    /// An update that did not end with its Commit: whatever was written is no image to start.
    { s.drop() } -> std::same_as<void>;
};

template<UpdateSlot Slot>
class Updater {
public:
    using Status = uc_log::probe::update::Status;
    using Reply  = uc_log::probe::update::Reply;

    /// Bytes read back from the slot at a time, for the check value of a Commit.
    static constexpr std::size_t readPiece{256};

    explicit constexpr Updater(Slot& slot) : slot_{slot} {}

    /// A client asked to update (its connection `owner`): ok, or busy while another one has the update.
    constexpr Status open(std::size_t owner) {
        if(owner_) { return Status::busy; }
        owner_ = owner;
        state_ = State{};
        return Status::ok;
    }

    /// The connection `owner` ended, or the probe ends it (a reply that is not `ok`): an update it has that is not
    /// committed is dropped.
    constexpr void close(std::size_t owner) {
        if(owner_ != owner) { return; }
        if(state_.begun && !state_.committed) {
            slot_.drop();
        }   // a slot no Begin asked for is left as it is
        owner_.reset();
        state_ = State{};
    }

    [[nodiscard]] constexpr bool busy() const { return owner_.has_value(); }

    /// An update was committed: the probe is to start the image now.
    [[nodiscard]] constexpr bool committed() const { return state_.committed; }

    /// A message of the client that has the update, and its reply. A reply that is not `ok` ends the update (the
    /// caller ends the connection and calls close()).
    Reply take(uc_log::probe::update::Message const& message) {
        return std::visit([this](auto const& m) { return this->on(m); }, message);
    }

    /// The reply to a message that is none of the protocol's.
    [[nodiscard]] constexpr Reply malformed() const { return reply(Status::protocol); }

private:
    struct State {
        std::optional<std::uint32_t> size{};    // the Begin's
        std::uint32_t                next{};    // bytes taken
        bool                         begun{};   // the slot was asked for
        uc_log::probe::update::Crc32 crc{};     // of the bytes taken
        bool                         committed{};
    };

    [[nodiscard]] constexpr Reply reply(Status status) const {
        return Reply{.status = status, .value = state_.next};
    }

    Reply on(uc_log::probe::update::Begin const& begin) {
        if(state_.size || state_.committed) { return reply(Status::protocol); }
        if(begin.size == 0 || begin.size > slot_.capacity()) { return reply(Status::tooLarge); }
        state_.begun = true;
        if(!slot_.begin(begin.size)) { return reply(Status::storeFailed); }
        state_.size = begin.size;
        return reply(Status::ok);
    }

    Reply on(uc_log::probe::update::Data const& data) {
        auto const bytes = data.bytes.bytes;
        // a Data carries 1 to chunkMost bytes: an empty one is no message of the protocol (its frame says 0 bytes)
        if(!state_.size || state_.committed || bytes.empty()) { return reply(Status::protocol); }
        if(data.offset != state_.next) { return reply(Status::outOfOrder); }
        if(bytes.size() > *state_.size - state_.next
           || uc_log::probe::update::Crc32::of(bytes) != data.crc)
        {
            return reply(Status::badChunk);
        }
        if(!slot_.write(state_.next, bytes)) { return reply(Status::storeFailed); }
        state_.crc.add(bytes);
        state_.next += static_cast<std::uint32_t>(bytes.size());
        return reply(Status::ok);
    }

    Reply on(uc_log::probe::update::Commit const& commit) {
        if(!state_.size || state_.committed || state_.next != *state_.size) {
            return reply(Status::protocol);
        }
        if(commit.crc != state_.crc.value()) { return reply(Status::badImage); }
        if(!slot_.finish() || !readBack(*state_.size, commit.crc)) {
            return reply(Status::storeFailed);
        }
        if(!slot_.forThisProbe(*state_.size)) { return reply(Status::notForThisProbe); }
        if(!slot_.seal(*state_.size)) { return reply(Status::storeFailed); }
        state_.committed = true;
        return reply(Status::ok);
    }

    // Whether the slot holds what was taken: its check value read back.
    bool readBack(std::uint32_t size,
                  std::uint32_t crc) {
        std::array<std::byte, readPiece> piece{};
        uc_log::probe::update::Crc32     back{};
        for(std::uint32_t at = 0; at != size;) {
            auto const n    = std::min<std::size_t>(piece.size(), size - at);
            auto const part = std::span{piece}.first(n);
            if(!slot_.read(at, part)) { return false; }
            back.add(part);
            at += static_cast<std::uint32_t>(n);
        }
        return back.value() == crc;
    }

    Slot&                      slot_;
    std::optional<std::size_t> owner_{};
    State                      state_{};
};

}   // namespace KvasirProbe
