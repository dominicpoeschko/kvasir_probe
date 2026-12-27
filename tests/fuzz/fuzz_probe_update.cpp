// libFuzzer: the update of the probe's own firmware (uc_log/probe/Update.hpp) through a control channel of the real
// Probe on the simulated platform - what a probe takes from the network outside its sessions, whatever schema the
// client has, and what ends in a new firmware. The input is a program of client steps (README.md): Begins, Datas and
// Commits, right ones and wrong ones, frames that are none, connections that end anywhere, a second updater, a
// printer beside it - and raw bytes.
//
// Held: a right message is answered ok and a wrong one is refused and ends the connection, in order, one reply each;
// the image that runs is never touched; a slot is marked to start only behind a Commit answered ok, and then holds the
// bytes that were sent, which are an image of this probe; an update that ended without one leaves no image, and the
// next one is taken.
#include "FuzzProbe.hpp"

//
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <uc_log/probe/Update.hpp>
#include <uc_log/probe/Wire.hpp>
#include <utility>
#include <vector>

namespace {

namespace Up = uc_log::probe::update;
using namespace KvasirProbeFuzz;
using KvasirProbe::SimPlatform;
using KvasirProbe::SimSlot;
using Up::Status;

constexpr std::size_t updateSlotAt{0};
constexpr std::size_t secondSlotAt{1};
constexpr std::size_t printerSlotAt{2};

struct Rig {
    SimPlatform platform{};
    Core        probe{platform};
    Pieces      pieces;
    Bytes       running{slotBytes(platform.slot(platform.runningSlot()))};

    explicit Rig(std::uint8_t seed) : pieces{seed} {}

    static Bytes slotBytes(SimSlot const& slot) {
        Bytes out(SimSlot::headerBytes);
        hold(slot.read(0, out), "the slot has no image");
        return out;
    }

    /// The probe's own steps, as its loop takes them.
    void work() {
        platform.pass(std::chrono::microseconds{100});
        for(unsigned i = 0; i != 4; ++i) { static_cast<void>(probe.work()); }
    }
};

/// The updating client, and what its messages have to be answered. Once it sent raw bytes nothing is foretold.
class Updating {
public:
    explicit Updating(Rig& rig)
      : rig_{rig}
      , line_{rig.probe,
              updateSlotAt} {}

    void step(std::uint8_t op,
              Input&       in) {
        switch(op % 8U) {
        case 0: open(in.byte()); break;
        case 1: begin(in.byte(), in.number()); break;
        case 2: right(1U + in.number()); break;
        case 3: wrong(in.byte(), in.number()); break;
        case 4: commit(in.byte()); break;
        case 5: raw(in); break;
        case 6: close(); break;
        case 7:
            for(unsigned n = in.byte() % 8U; n != 0; --n) {
                static_cast<void>(line_.turn(rig_.pieces));
            }
            break;
        default: break;
        }
    }

    /// Everything answered: the replies against what was foretold.
    void settle() {
        line_.settle(rig_.pieces);
        judge();
    }

    void close() {
        settle();
        line_.close();
        opened_ = false;
        // however far it came, and whoever ended it
        auto const&              slot = rig_.platform.updateSlot();
        std::array<std::byte, 1> first{};
        hold(slot.sealed || !slot.read(0, first),
             "an update that ended without a Commit left its image");
    }

    [[nodiscard]] bool owns() const {
        return line_.isOpen() && opened_ && !foretoldEnd_ && !unknown_;
    }

    /// The Commit that was answered ok.
    [[nodiscard]] bool committed() const { return committed_; }

    /// What the Data messages the probe took carried, in one piece.
    [[nodiscard]] Bytes sent() const { return piece(0, next_); }

    [[nodiscard]] bool unknown() const { return unknown_; }

private:
    void open(std::uint8_t what) {
        if(line_.isOpen()) { return; }
        judge();   // the connection before, which the probe ended
        line_.open();
        judged_      = 0;
        opened_      = true;
        foretoldEnd_ = false;
        unknown_     = false;
        committing_  = false;
        size_.reset();
        next_ = 0;
        expected_.clear();
        // the image it will send: one of the probe's with some bytes behind its header, or one that is not
        ours_  = (what & 1U) == 0;
        image_ = SimSlot::makeImage("fuzzed", std::size_t{what} * 40U);
        if(!ours_) { image_[0] ^= std::byte{1}; }
        line_.send(Up::Opening::bytes);
    }

    void message(Up::Message const& message,
                 Status             status) {
        if(!line_.isOpen()) { return; }
        Bytes frame;
        hold(Up::Frame::append(frame, message), "a message of the update does not fit its frame");
        line_.send(frame);
        foretell(status);
    }

    void foretell(Status status) {
        if(foretoldEnd_ || unknown_) { return; }
        expected_.push_back(status);
        // a refusal ends the connection; behind a Commit answered ok nothing is taken any more
        foretoldEnd_ = status != Status::ok || committing_;
    }

    void begin(std::uint8_t  what,
               std::uint32_t number) {
        std::uint32_t size = static_cast<std::uint32_t>(image_.size());
        switch(what % 8U) {
        case 0:  size = 0; break;
        case 1:  size = SimSlot::capacityBytes + 1U + number; break;
        case 2:  size = 1U + number; break;   // another length than the image's
        default: break;
        }
        bool const twice = size_.has_value();
        bool const fits  = size != 0 && size <= SimSlot::capacityBytes;
        message(Up::Begin{.size = size},
                twice  ? Status::protocol
                : fits ? Status::ok
                       : Status::tooLarge);
        if(!twice && fits) { size_ = size; }
    }

    // What the image has from `at` on, at most `most` bytes; behind its end zeros.
    [[nodiscard]] Bytes piece(std::size_t at,
                              std::size_t most) const {
        Bytes out(most);
        for(std::size_t i = 0; i != most; ++i) {
            if(at + i < image_.size()) { out[i] = image_[at + i]; }
        }
        return out;
    }

    void right(std::size_t most) {
        std::size_t const left = size_.value_or(std::uint32_t{Up::chunkMost}) - next_;
        std::size_t const n    = std::min({most, Up::chunkMost, left});
        auto const        data = piece(next_, n);
        if(n == 0) { return; }
        message(Up::Data::of(next_, data), size_ ? Status::ok : Status::protocol);
        if(size_ && !foretoldEnd_) { next_ += static_cast<std::uint32_t>(n); }
    }

    void wrong(std::uint8_t  what,
               std::uint32_t number) {
        auto const        data = piece(next_, 1U + (number % 64U));
        auto              sent = Up::Data::of(next_, data);
        std::size_t const left = size_.value_or(0) - next_;
        Status            status{};
        switch(what % 5U) {
        case 0:   // not where the one before ended
            sent.offset += 1U + number;
            status = Status::outOfOrder;
            break;
        case 1:   // damaged on its way
            sent.crc ^= std::uint32_t{1} << (number % 32U);
            status = Status::badChunk;
            break;
        case 2:   // no bytes
            sent   = Up::Data::of(next_, {});
            status = Status::protocol;
            break;
        case 3:   // past the Begin's size, if that is so near
            if(data.size() <= left) { return; }
            status = Status::badChunk;
            break;
        case 4:   // a header longer than any message
            {
                std::array<std::byte, 4> header{};
                auto const               length = Up::bodyMost + 1U + number;
                for(std::size_t i = 0; i != header.size(); ++i) {
                    header[i] = static_cast<std::byte>((length >> (8U * i)) & 0xFFU);
                }
                line_.send(header);
                return foretell(Status::protocol);
            }
        default: return;
        }
        message(sent, size_ ? status : Status::protocol);
    }

    void commit(std::uint8_t what) {
        auto const    all = piece(0, next_);
        std::uint32_t crc = Up::Crc32::of(all);
        if((what & 7U) == 7U) { crc ^= 1U << (what >> 3U); }
        bool const whole = size_ && next_ == *size_;
        bool const holds = crc == Up::Crc32::of(all);
        bool const image = ours_ && next_ >= SimSlot::headerBytes;
        // (behind a message that ended the update it is not taken any more)
        committing_ = committing_ || (whole && holds && image && !foretoldEnd_);
        message(Up::Commit{.crc = crc},
                !whole   ? Status::protocol
                : !holds ? Status::badImage
                : !image ? Status::notForThisProbe
                         : Status::ok);
    }

    void raw(Input& in) {
        auto const bytes = in.bytes(1U + in.byte());
        if(bytes.empty() || !line_.isOpen()) { return; }
        line_.send(bytes);
        unknown_ = true;
    }

    // The probe's side of this connection as far as it came: its preamble, the Hello, a reply for each message.
    void judge() {
        if(!opened_ || judged_ == line_.got.size()) { return; }
        judged_ = line_.got.size();
        std::span<std::byte const> bytes{line_.got};
        hold(bytes.size() >= uc_log::probe::Preamble::size, "no preamble of the probe");
        bytes = bytes.subspan(uc_log::probe::Preamble::size);
        Up::Hello  hello{};
        auto const taken = Up::Frame::take(bytes, hello);
        hold(taken.has_value(), "no Hello behind the update's opening");
        hold(hello.status == Status::ok, "an update was refused though none runs");
        bytes = bytes.subspan(*taken);
        std::size_t n{};
        while(!bytes.empty()) {
            Up::Reply  reply{};
            auto const one = Up::Frame::take(bytes, reply);
            hold(one.has_value(), "bytes behind the replies that are none");
            bytes = bytes.subspan(*one);
            if(n < expected_.size()) {
                hold(reply.status == expected_[n], "a message was answered with another status");
            } else {
                hold(unknown_, "a reply to no message");
            }
            ++n;
        }
        hold(unknown_ || n == expected_.size() || (n < expected_.size() && !line_.isOpen()),
             "a message without its reply");
        hold(unknown_ || !foretoldEnd_ || committing_ || line_.endedByProbe,
             "a refused update's connection goes on");
        committed_ = !unknown_ && committing_ && n == expected_.size();
    }

    Rig&                         rig_;
    Line                         line_;
    Bytes                        image_{};
    std::vector<Status>          expected_{};
    std::optional<std::uint32_t> size_{};
    std::uint32_t                next_{};
    std::size_t                  judged_{};
    bool                         ours_{true};
    bool                         opened_{};
    bool                         foretoldEnd_{};   // the last message foretold ends the update
    bool                         unknown_{};       // raw bytes were sent
    bool                         committing_{};
    bool                         committed_{};
};

// A second client that asks to update: busy while the first one does, and its asking harms nobody.
void second(Rig&            rig,
            Updating const& first) {
    Line line{rig.probe, secondSlotAt};
    line.open();
    line.send(Up::Opening::bytes);
    line.settle(rig.pieces);
    Up::Hello hello{};
    hold(line.got.size() > uc_log::probe::Preamble::size
           && Up::Frame::take(
                std::span<std::byte const>{line.got}.subspan(uc_log::probe::Preamble::size),
                hello)
                .has_value(),
         "a second updater gets no Hello");
    if(first.owns()) {
        hold(hello.status == Status::busy && line.endedByProbe, "two updates at a time");
    }
    line.close();
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    Input in{
      std::span{data, size}
    };
    auto const rig = std::make_unique<Rig>(in.byte());
    Updating   updating{*rig};
    // (a restart takes no request any more: the probe that made it is over)
    while(!in.done() && !rig->platform.restartDue()) {
        auto const op = in.byte();
        if((op >> 5U) < 6U) {
            updating.step(op, in);
        } else {
            updating.settle();
            // (that may have been the Commit)
            if(rig->probe.service().leaving()) { break; }
            if((op & 32U) == 0) {
                second(*rig, updating);
            } else {
                isServed(rig->probe, printerSlotAt);
            }
        }
        rig->work();
        if(rig->probe.service().leaving()) { break; }
    }
    updating.settle();
    for(unsigned i = 0; i != 100 && rig->probe.service().leaving() && !rig->probe.left(); ++i) {
        rig->work();
        updating.settle();
    }
    auto& platform = rig->platform;
    hold(Rig::slotBytes(platform.slot(platform.runningSlot())) == rig->running,
         "the image that runs was changed");
    if(platform.restartDue()) {
        auto const& slot = platform.updateSlot();
        hold(slot.sealed, "the probe restarts, and the new image is not marked to start");
        if(!updating.unknown()) {
            Bytes const sent = updating.sent();
            Bytes       held(sent.size());
            hold(updating.committed() && slot.read(0, held) && held == sent,
                 "the slot does not hold the image that was sent");
        }
        return 0;
    }
    hold(!updating.committed(), "a Commit was answered ok and the probe does not restart");
    updating.close();
    hold(!platform.updateSlot().sealed, "an image is marked to start without a Commit");
    isServed(rig->probe, printerSlotAt);
    Updating next{*rig};
    next.step(0, in);
    next.settle();
    next.close();
    return 0;
}
