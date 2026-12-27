#pragma once
// A probe's client that reads a log, for the tests that put a transport between it and the probe (another thread, a
// network stack): its two connections as bytes. The transport says that they are there, brings what arrives on them
// and takes what the client writes; the client does the rest in the order the printer does it - the preambles, Hello,
// Attach, the stream opened for the session, RttOpen, every block acknowledged -, and on a connection after the first
// it names its place, so that no byte is missing and none comes twice (RttResume). It is uc_log's own ClientSession
// (uc_log/probe/Session.hpp) with a PC's containers; no I/O, no clock, no thread.
//
// The log is LogRing.hpp's: byte n of it is n modulo 256. What a client must not see is its `fault`, the first one.
#include "LogRing.hpp"

//
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <format>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <uc_log/probe/HostWire.hpp>
#include <uc_log/probe/Session.hpp>
#include <utility>
#include <variant>
#include <vector>

namespace KvasirProbeTest {

class LogClient {
public:
    using W       = uc_log::probe::HostWire;
    using Session = uc_log::probe::ClientSession<W>;
    using Bytes   = std::vector<std::byte>;

    struct Settings {
        std::string name{"client"};
        bool        lossless{true};   // RttOpen::lossless
        bool        readsLog{true};   // false: it attaches, and opens neither stream nor RTT
        bool        mayMiss{};   // its place may be gone when it comes back: counted, not a fault
    };

    explicit LogClient(Settings settings) : settings_{std::move(settings)} {}

    // ---- what the transport does
    /// The control connection is there: a new session, its first bytes in controlOut.
    void connected() {
        controlIn_.clear();
        streamIn_.clear();
        streamOut.clear();
        auto const own = Session::preamble();
        controlOut.assign(own.begin(), own.end());
        controlGreeted_ = false;
        streamGreeted_  = false;
        streamOpen_     = false;
        phase_          = Phase::hello;
        ask(W::Hello{.client = settings_.name});
    }

    /// The connections are gone, whoever ended them.
    void disconnected() {
        phase_ = Phase::off;
        asked  = answers;   // what was under way has no answer any more
        controlOut.clear();
        streamOut.clear();
    }

    /// The stream connection is wanted now (streamOut holds its first bytes).
    [[nodiscard]] bool wantsStream() const { return settings_.readsLog && phase_ >= Phase::attach; }

    Bytes controlOut{};   // what it writes: the transport takes it from the front
    Bytes streamOut{};

    void control(std::span<std::byte const> bytes) {
        controlIn_.append(bytes);
        if(!greeted(controlIn_, controlGreeted_, "control")) { return; }
        while(!controlIn_.pending().empty() && fault.empty()) {
            if(!answered()) { return; }
        }
    }

    void stream(std::span<std::byte const> bytes) {
        streamIn_.append(bytes);
        if(!greeted(streamIn_, streamGreeted_, "stream")) { return; }
        if(!streamOpen_) {
            auto const opened = session_.streamOpened(streamIn_);
            if(!opened) {
                if(opened.error().fault != Fault::needMore) { failed("no StreamOpened"); }
                return;
            }
            streamOpen_ = true;
            openRtt();
        }
        blocks();
    }

    // ---- what a test asks of it
    /// `request` as the next one, where mayAsk(): its answer is taken for good or bad (answers).
    template<typename Request>
    void request(Request const& body) {
        ask(body);
        ++asked;
    }

    [[nodiscard]] bool reads() const { return phase_ == Phase::reading; }

    /// It has said all it says by itself on this connection: a request() of the test's can go.
    [[nodiscard]] bool mayAsk() const {
        return reads() || (phase_ == Phase::attached && !settings_.readsLog);
    }

    /// It has a place in the log that the probe keeps for it: from now on it may lose its connections at any byte.
    [[nodiscard]] bool hasPlace() const { return token_ != 0; }

    /// Bytes of the log in front of the next one it gets, those that went by it included.
    [[nodiscard]] std::uint32_t next() const { return next_; }

    std::string   fault{};        // the first thing no client may see; empty: none
    std::uint32_t taken{};        // bytes of the log it got
    std::uint32_t missed{};       // told as gone by (RttChange::gap: in bytes of blocks)
    std::uint32_t resumed{};      // connections that came back to their place
    std::uint32_t asked{};        // request()s, but for those a lost connection took
    std::uint32_t answers{};      // and their answers
    std::uint32_t placesLost{};   // came back, and its place was gone (Settings::mayMiss)
    bool          left{};         // the probe said that it restarts (ProbeRestart)

private:
    using Fault = uc_log::probe::SessionFault;
    using Inbox = uc_log::probe::Frame::Inbox<Bytes>;

    enum class Phase : std::uint8_t { off, hello, attach, attached, rtt, reading };

    void failed(std::string_view what) {
        if(fault.empty()) { fault = std::format("{}: {}", settings_.name, what); }
    }

    bool greeted(Inbox&           in,
                 bool&            done,
                 std::string_view channel) {
        if(done) { return true; }
        switch(Session::greet(in)) {
        case uc_log::probe::Greeting::waiting:     return false;
        case uc_log::probe::Greeting::same:        done = true; return true;
        case uc_log::probe::Greeting::otherSchema:
        case uc_log::probe::Greeting::foreign:
        case uc_log::probe::Greeting::update:      break;
        }
        failed(std::format("no preamble of a probe on the {} connection", channel));
        return false;
    }

    template<typename Request>
    void ask(Request const& body) {
        auto const tag = session_.request(controlOut, body);
        if(!tag) { return failed("a request that is longer than a frame"); }
        tag_ = *tag;
    }

    // The next answer, if it is whole: what follows it in the order of a printer.
    bool answered() {
        switch(phase_) {
        case Phase::off: return false;
        case Phase::hello:
            {
                auto const* const welcome = replyOf<W::Hello>();
                if(welcome == nullptr) { return false; }
                phase_ = Phase::attach;
                if(settings_.readsLog) {
                    auto const own = Session::preamble();
                    streamOut.assign(own.begin(), own.end());
                    static_cast<void>(session_.openStream(streamOut, welcome->session));
                }
                ask(W::Attach{.chip     = uc_log::probe::Chip::rp2350,
                              .core     = 0,
                              .speedCap = 25'000 * mp_units::si::kilo<mp_units::si::hertz>});
                return true;
            }
        case Phase::attach:
            if(replyOf<W::Attach>() == nullptr) { return false; }
            phase_ = Phase::attached;
            openRtt();
            return true;
        case Phase::rtt:
            {
                auto const* const opened = replyOf<W::RttOpen>();
                if(opened == nullptr) { return false; }
                if(opened->resumed) {
                    ++resumed;
                } else if(token_ != 0 && !settings_.mayMiss) {
                    failed("came back, and its place was not kept");
                } else if(token_ != 0) {
                    // the new place says where the log stands: what this one had no block of went by it
                    ++placesLost;
                    auto const from
                      = opened->told.empty() ? next_ : sessionAt_ + opened->told.front();
                    missed += from - next_;
                    next_ = from;
                } else {
                    // a new place: behind what was told before it, which begins the log as the pump's first session does
                    next_ = opened->told.empty() ? 0U : opened->told.front();
                }
                token_ = opened->token;
                phase_ = Phase::reading;
                blocks();
                return true;
            }
        case Phase::attached:
        case Phase::reading:
            {
                // a request of the test's: any answer of its tag
                W::Answer  answer{};
                auto const got = controlIn_.take(answer);
                if(!got) {
                    if(got.error().kind != aglio::TakeErrorKind::needMore) {
                        failed("an answer that is none");
                    }
                    return false;
                }
                controlIn_.release();
                ++answers;
                return true;
            }
        }
        return false;
    }

    // The reply to a Request that is whole and is one; nullptr: not yet, or a fault.
    template<typename Request>
    uc_log::probe::ReplyOf<Request> const* replyOf() {
        auto const got = session_.answer<Request>(controlIn_, tag_);
        if(got) { return &session_.reply<Request>(); }
        if(got.error().fault != Fault::needMore) {
            failed(std::format("request {} refused or answered wrongly ({})",
                               tag_,
                               static_cast<unsigned>(got.error().fault)));
        }
        return nullptr;
    }

    // Attached and the stream open: the log, from its place if it had one.
    void openRtt() {
        if(phase_ != Phase::attached || !streamOpen_ || !settings_.readsLog) { return; }
        phase_ = Phase::rtt;
        ask(W::RttOpen{.block     = LogRing::block,
                       .buffers   = 1,
                       .epoch     = 0,
                       .announced = 0,
                       .lossless  = settings_.lossless,
                       .resume
                       = token_ == 0
                         ? std::nullopt
                         : std::optional{uc_log::probe::RttResume{.token = token_, .last = last_}},
                       .fromBeginning = false});
    }

    // The blocks that are whole. Not before the RttOpened, which comes on the other connection and can be behind
    // them: it says where in the log they are.
    void blocks() {
        std::optional<std::uint64_t> newest{};
        while(phase_ == Phase::reading && !streamIn_.pending().empty() && fault.empty()) {
            auto const next = session_.nextBlock(streamIn_);
            if(!next) {
                if(next.error().fault != Fault::needMore) { failed("a block that is none"); }
                break;
            }
            take(session_.block());
            if(session_.block().position) { newest = session_.block().position; }
        }
        if(newest) {
            last_ = newest;
            static_cast<void>(Session::ack(streamOut, *newest));
        }
    }

    void take(W::Block const& block) {
        if(auto const* const event = std::get_if<W::RttEvent>(&block.body)) {
            if(event->what == uc_log::probe::RttChange::gap) {
                missed += event->bytes;
                gap_ = true;
            }
        } else if(std::holds_alternative<W::RttSession>(block.body)) {
            sessionAt_ = next_;
        } else if(std::holds_alternative<W::ProbeRestart>(block.body)) {
            left = true;
        } else if(auto const* const data = std::get_if<W::RttData>(&block.body)) {
            if(std::exchange(gap_, false)) { next_ = sessionAt_ + data->offset; }
            if(data->ring != 0 || data->offset != next_ - sessionAt_) {
                return failed(std::format("bytes from {} of the log where {} is next",
                                          sessionAt_ + data->offset,
                                          next_));
            }
            for(auto const byte : data->data) {
                if(byte != static_cast<std::byte>(static_cast<std::uint8_t>(next_))) {
                    return failed(std::format("byte {} of the log is another one's", next_));
                }
                ++next_;
                ++taken;
            }
        }
    }

    Settings                     settings_;
    Session                      session_{};
    Session::Tag                 tag_{};
    Phase                        phase_{Phase::off};
    Inbox                        controlIn_{};
    Inbox                        streamIn_{};
    bool                         controlGreeted_{};
    bool                         streamGreeted_{};
    bool                         streamOpen_{};
    std::uint64_t                token_{};   // RttOpened's: its place
    std::optional<std::uint64_t> last_{};    // the newest block of the pump it has
    std::uint32_t                next_{};
    std::uint32_t sessionAt_{};   // the byte of the log the pump's session began with
    bool          gap_{};
};

}   // namespace KvasirProbeTest
