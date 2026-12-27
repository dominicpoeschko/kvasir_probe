#pragma once
// The probe's diagnostics page (HTTP, port 80) and the status it shows, as core 1 serves them (rp2350/SelfServices.hpp
// puts them beside the search's answer and slook): on a Kvasir::Net node, or anything with its handles' shape - the
// host test serves the page on a scripted connection (tests/diagnostics_page_test.cpp).
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Net/CounterFields.hpp>
#include <kvasir/Net/HttpText.hpp>
#include <kvasir/Net/NetTraits.hpp>
#include <kvasir/Net/TextWriter.hpp>
#include <kvasir_probe/core/PageRequest.hpp>
#include <kvasir_probe/core/StatusPage.hpp>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>

namespace SelfServices {

// The Service's status as core 1 last had it: asked for once a second at most, and in between the last one taken.
// Before core 0 first answered: what core 1 knows itself (serial number, build), nothing attached.
template<typename Clock>
class StatusCache {
public:
    StatusCache(KvasirProbe::StatusMailbox& box,
                std::uint32_t               serial,
                std::string_view            build)
      : box_{box} {
        status_.status.serial = serial;
        status_.status.build
          = decltype(status_.status.build){build.substr(0, KvasirProbe::Limit::build)};
    }

    /// At every pass: what core 0 filled since, taken; a new one asked for when the last is a second old.
    void refresh(typename Clock::time_point now) {
        if(auto taken = box_.take()) {
            status_ = *taken;
            asked_  = false;
        }
        if(!asked_ && now >= next_) {
            box_.ask();
            asked_ = true;
            next_  = now + std::chrono::seconds{1};
        }
    }

    [[nodiscard]] KvasirProbe::PageStatus const& status() const { return status_; }

private:
    KvasirProbe::StatusMailbox& box_;
    KvasirProbe::PageStatus     status_{};
    typename Clock::time_point  next_{};
    bool                        asked_{};
};

// The probe's page (PageRequest.hpp: what can be asked for). GET / answers the page a browser shows, straight out of the
// flash. PUT /name/<name> hands the name to the Service's core and answers what came of it; the probe restarts once
// that answer had time to arrive. GET /status answers the status lines (statusLines), every counter of the stack ("net.")
// and of the W5500's driver ("drv."), and what the stack's two pools have and had in use at most since the start
// ("pool.": the packets of each size it has, the blocks of the connections' rings), "<name> <value>" a line, as plain
// text. One connection at a time, a request head of at most 1 KiB, ten seconds for all of it; one request a connection.
// A connection that has sent nothing for silentMost makes way for one that waits: browsers open some to have them ready.
// Unauthenticated, as the probe's other ports are: whoever reaches the probe can read its counters and rename it.
//
// The status' body is not kept as text: what it is made of is - the status and every counter's value as the request found
// them -, and it is written again for each piece the connection takes (KvasirProbe::PageWriter's window), into a
// buffer of a piece: as much as the send ring has room for, so that each piece written is taken whole, and none at
// all while it has none (a client that does not read costs no writing). Its length for the head is the same writing
// counted (PageWriter::counter). The page is a slow one, a few a minute at most; the text of all of it (the status
// lines and every counter at ten digits) was 8 KiB of RAM held for good.
template<typename Node, typename Clock>
class Diagnostics {
public:
    static constexpr std::uint16_t port{80};
    static constexpr auto          portClass = Kvasir::Net::PortClass::service;

    using Eth          = std::remove_cvref_t<decltype(std::declval<Node&>().eth())>;
    using Stats        = std::remove_cvref_t<decltype(std::declval<Eth&>().stack.host.stats)>;
    using Pool         = std::remove_cvref_t<decltype(std::declval<Eth&>().stack.pool)>;
    using DriverHealth = std::remove_cvref_t<decltype(std::declval<Eth&>().health())>;

    static constexpr std::size_t requestBytes{1024};
    /// The body's bytes written at a time: a piece of it, what the connection takes of it the next turn.
    static constexpr std::size_t pieceBytes{512};
    static_assert(pieceBytes <= requestBytes,
                  "a piece is written where the request was");
    /// How long a connection may say nothing while another one waits.
    static constexpr std::chrono::milliseconds silentMost{250};
    /// From the end of a rename's answer to the restart: for the answer to reach its client.
    static constexpr std::chrono::milliseconds restartAfter{300};

    Diagnostics(Node&                        node,
                StatusCache<Clock> const&    cache,
                KvasirProbe::Identity const& identity,
                KvasirProbe::RenameMailbox&  rename)
      : node_{node}
      , port_{node.tcp(port,
                       portClass)}
      , cache_{cache}
      , identity_{identity}
      , rename_{rename} {}

    template<typename TickT>
    void service(TickT const& tick) {
        auto const now = tick.now;
        if(restartAt_ && now >= *restartAt_) {
            rename_.restart();
            restartAt_.reset();
        }
        if(renaming_) {
            // the Service's core always answers, its client gone or not: a name that was stored restarts the probe
            auto const renamed = rename_.take();
            if(!renamed) { return; }
            renaming_   = false;
            wasRenamed_ = *renamed == KvasirProbe::Renamed::stored;
            answer(now, KvasirProbe::httpStatusOf(*renamed));
        }
        if(!conn_) {
            conn_ = port_.take();
            if(conn_) { begin(now); }
        }
        if(!conn_) { return; }
        if(!conn_.closed() && answered_) {
            drain(now);
        } else if(conn_.open() && !answered_) {
            collect(now);
            // looked at just now: a request that is there is never thrown away
            if(used_ == 0 && now >= silentUntil_) { makeWay(now); }
        }
        if(conn_ && (conn_.closed() || now >= deadline_) && !renaming_) { release(now); }
    }

private:
    using Stream     = typename decltype(std::declval<Node&>().tcp(std::uint16_t{}))::Stream;
    using time_point = typename Clock::time_point;

    static constexpr std::string_view crlf{"\r\n"};
    static constexpr std::size_t      netCounters{Stats::fields().size()};
    static constexpr std::size_t      driverCounters{DriverHealth::fields().size()};

    // The connection that says nothing ended for one that waits, if there is one.
    void makeWay(time_point now) {
        if(auto next = port_.take()) {
            release(now);
            conn_ = std::move(next);
            begin(now);
        }
    }

    void begin(time_point now) {
        deadline_    = now + std::chrono::seconds{10};
        silentUntil_ = now + silentMost;
        used_        = 0;
        sent_        = 0;
        answered_    = false;
        said_        = {};
        page_        = false;
        head_.clear();
    }

    void release(time_point now) {
        if(conn_ && !conn_.closed()) { conn_.close(); }
        conn_ = Stream{};
        if(std::exchange(wasRenamed_, false)) { restartAt_ = now + restartAfter; }
    }

    // The body, or the piece of it from `out`'s window: one line, or the status.
    void body(KvasirProbe::PageWriter& out) const {
        if(!said_.empty()) {
            out.text(said_).text("\n");
            return;
        }
        KvasirProbe::statusLines(out, status_, identity_);
        // static: the descriptor tables stay in flash. As temporaries the sanitize image built them on core 1's
        // stack, ~16 B a counter (a 4160 B frame at 264 counters; nine more failed STACK_BOUND_CHECK by 144 B).
        static constexpr auto netFields    = Stats::fields();
        static constexpr auto driverFields = DriverHealth::fields();
        std::size_t           i            = 0;
        for(auto const& field : netFields) {
            out.text("net.").text(field.name).text(" ").number(net_[i++]).text("\n");
        }
        i = 0;
        for(auto const& field : driverFields) {
            out.text("drv.").text(field.name).text(" ").number(driver_[i++]).text("\n");
        }
        pool(out, "tiny_packets", Pool::tinySlots, packets_.tiny);
        pool(out, "packets", Pool::smallSlots, packets_.small);
        pool(out, "large_packets", Pool::largeSlots, packets_.large);
        pool(out, "arena_blocks", node_.eth().stack.tcp.arenaUsage().blocks, arenaPeak_);
    }

    // What a pool has and had in use at most since the start; nothing of one the stack does not have.
    static void pool(KvasirProbe::PageWriter& out,
                     std::string_view         name,
                     std::size_t              has,
                     std::size_t              peak) {
        if(has == 0) { return; }
        out.text("pool.").line(name, has);
        out.text("pool.").text(name).line("_peak", peak);
    }

    void drain(time_point now) {
        auto const head = head_.view();
        if(sent_ < head.size()) {
            sent_ += conn_.send(head.substr(sent_));
            if(sent_ < head.size()) { return; }
        }
        if(page_) {   // a constant: out of the flash as the ring takes it
            sent_
              += conn_.send(KvasirProbe::indexHtml.substr(sent_ - head.size(), conn_.sendSpace()));
            if(sent_ == head.size() + bodySize_) { release(now); }
            return;
        }
        while(sent_ < head.size() + bodySize_) {
            auto const room = std::min(conn_.sendSpace(), pieceBytes);
            // the ring is full: nothing written until the peer took some
            if(room == 0) { return; }
            KvasirProbe::PageWriter piece{std::span{buffer_}.first(room), sent_ - head.size()};
            body(piece);
            auto const took = conn_.send(piece.view());
            sent_ += took;
            // a piece the ring did not take whole - or none at all, where the body would end before its length (it
            // cannot: it is written from the snapshot that was counted) - waits for the next turn, or the deadline
            if(took == 0 || took < piece.size()) { return; }
        }
        release(now);
    }

    void collect(time_point now) {
        auto const room = std::span{buffer_}.subspan(used_);
        if(!room.empty()) { used_ += conn_.receive(std::as_writable_bytes(room)).size(); }
        std::string_view const pending{buffer_.data(), used_};
        if(!Kvasir::Net::http::headersEnd(pending)) {
            if(used_ == buffer_.size()) { answer(now, "431 Request Header Fields Too Large"); }
            return;
        }
        using What         = KvasirProbe::PageRequest::What;
        auto const request = KvasirProbe::pageRequestOf(pending, identity_.name);
        if(request.what == What::rename) { return askRename(now, request.name); }
        auto const code = KvasirProbe::httpStatusOf(request.what);
        if(request.what == What::page) {
            page_ = true;
            return finish(now, code);
        }
        if(request.what != What::status) { return answer(now, code); }
        // the status as it is now: written again piece by piece, it must not change while it is sent
        status_       = cache_.status();
        std::size_t i = 0;
        Kvasir::Net::forEachCounter(
          node_.eth().stack.host.stats,
          [this, &i](std::string_view, std::uint32_t value) { net_[i++] = value; });
        i = 0;
        Kvasir::Net::forEachCounter(
          node_.eth().health(),
          [this, &i](std::string_view, std::uint32_t value) { driver_[i++] = value; });
        packets_   = node_.eth().stack.pool.peakInUse();
        arenaPeak_ = node_.eth().stack.tcp.arenaUsage().peak;
        finish(now, code);
    }

    void askRename(time_point       now,
                   std::string_view name) {
        // a restart on its way already takes no other name with it
        if(restartAt_) {
            return answer(now, KvasirProbe::httpStatusOf(KvasirProbe::Renamed::busy));
        }
        if(!KvasirProbe::Detail::goodHostname(name)) {
            return answer(now, KvasirProbe::httpStatusOf(KvasirProbe::Renamed::badName));
        }
        renaming_ = rename_.ask(name);
        if(!renaming_) { answer(now, KvasirProbe::httpStatusOf(KvasirProbe::Renamed::busy)); }
    }

    // One line, the HTTP status itself.
    void answer(time_point       now,
                std::string_view status) {
        said_ = status;
        finish(now, status);
    }

    void finish(time_point       now,
                std::string_view status) {
        if(page_) {
            bodySize_ = KvasirProbe::indexHtml.size();
        } else {
            auto counted = KvasirProbe::PageWriter::counter();
            body(counted);
            bodySize_ = counted.written();
        }
        head_.put("HTTP/1.1 ");
        head_.put(status);
        head_.put(crlf);
        head_.put("Content-Type: ");
        head_.put(page_ ? std::string_view{"text/html"} : std::string_view{"text/plain"});
        head_.put("; charset=utf-8\r\nContent-Length: ");
        head_.putUint(static_cast<std::uint32_t>(bodySize_));
        head_.put(crlf);
        // no other site shows the page in a frame of its own, where a click would land on the rename
        head_.put("Connection: close\r\nCache-Control: no-store\r\nX-Frame-Options: DENY\r\n\r\n");
        answered_ = true;
        sent_     = 0;
        deadline_ = now + std::chrono::seconds{10};   // for the drain as well
    }

    Node&                                                node_;
    decltype(std::declval<Node&>().tcp(std::uint16_t{})) port_;
    StatusCache<Clock> const&                            cache_;
    KvasirProbe::Identity const&                         identity_;
    KvasirProbe::RenameMailbox&                          rename_;
    Stream                                               conn_{};
    Kvasir::Net::TextWriter<256>                         head_{};
    // what the body is made of, as the request found it (what a pool has does not change); said_: the body is this
    // line instead; page_: it is the page
    KvasirProbe::PageStatus                   status_{};
    std::array<std::uint32_t, netCounters>    net_{};
    std::array<std::uint32_t, driverCounters> driver_{};
    typename Pool::Peak                       packets_{};
    std::size_t                               arenaPeak_{};
    std::string_view                          said_{};
    bool                                      page_{};
    std::size_t                               bodySize_{};
    // the request while it comes; once it is answered nothing reads it any more, and the body's pieces are written here
    std::array<char, requestBytes> buffer_{};
    std::size_t                    used_{};
    std::size_t                    sent_{};
    bool                           answered_{};
    bool                           renaming_{};     // the Service's core has a name
    bool                           wasRenamed_{};   // the answer says it was stored
    time_point                     deadline_{};
    time_point                     silentUntil_{};
    std::optional<time_point>      restartAt_{};
};

}   // namespace SelfServices
