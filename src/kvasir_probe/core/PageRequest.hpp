#pragma once
// What a request to the probe's page asks for, the page itself (page/index.html, a constant of the image), and the
// rename it can ask for, handed from the core that serves the network to the core that runs the Service. The board
// (DiagnosticsPage.hpp) and probe_sim (host/kvasir_probe/sim/SimSide.cpp) both answer by it.
//
//   GET /             the page: HTML and script, which asks for /status once a second and draws it
//   GET /status       the status as plain text, "<key> <value>" a line: what a script reads
//   PUT /name/<name>  stores <name> as the probe's name; the probe restarts with it once the answer is out
//
// The name is in the path: a name's letters (Product.hpp goodHostname) need no escaping, and no body is read. PUT, not
// POST: a page of another site can make a browser send a GET or a form's POST here unasked, while for a PUT the
// browser first asks this server for its leave (the Fetch standard's CORS preflight, an OPTIONS request; not in
// ~/datasheeds), which is refused like any other method. A site whose own name is pointed at the probe's address (DNS
// rebinding) needs no leave: its requests name that site as their Host, and a rename is taken only under the probe's
// name or an address.
#include "kvasir_probe/core/Product.hpp"
#include "kvasir_probe/core/Wire.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <kvasir/Net/HttpText.hpp>
#include <optional>
#include <string_view>

namespace KvasirProbe {

namespace Detail {
#ifdef __clang__
    #pragma clang diagnostic push
    // #embed is C++26 (P1967); clang still calls it an extension of C23
    #pragma clang diagnostic ignored "-Wc23-extensions"
#endif
    inline constexpr auto indexHtmlBytes = std::to_array<char>({
#embed "page/index.html"
    });
#ifdef __clang__
    #pragma clang diagnostic pop
#endif
}   // namespace Detail

/// The page, as the browser gets it.
inline constexpr std::string_view indexHtml{Detail::indexHtmlBytes.data(),
                                            Detail::indexHtmlBytes.size()};

struct PageRequest {
    enum class What : std::uint8_t {
        page,
        status,
        rename,
        badRequest,
        otherHost,   // a rename under a name that is not the probe's
        notFound,
        notAllowed
    };

    What             what{What::badRequest};
    std::string_view name{};   // rename: the name asked for, unchecked, in the request's bytes
};

namespace Detail {
    // The Host field of a request's head (RFC 9112 3.2), its port left out; nullopt: it has none.
    [[nodiscard]] constexpr std::optional<std::string_view> hostOf(std::string_view request) {
        auto const blank = [](char c) { return c == ' ' || c == '\t'; };
        while(true) {
            auto const end = request.find('\n');
            if(end == std::string_view::npos) { return std::nullopt; }
            request.remove_prefix(end + 1);
            auto const line  = Kvasir::Net::http::firstLine(request);
            auto const colon = line.find(':');
            if(colon == std::string_view::npos
               || !Kvasir::Net::http::equalIgnoringCase(line.substr(0, colon), "host"))
            {
                continue;
            }
            auto host = line.substr(colon + 1);
            while(!host.empty() && blank(host.front())) { host.remove_prefix(1); }
            while(!host.empty() && blank(host.back())) { host.remove_suffix(1); }
            // an IPv6 address stands in brackets, its colons with it
            auto const port = host.find(':', host.starts_with('[') ? host.find(']') : 0);
            return host.substr(0, port);
        }
    }

    // Whether `host` can only mean this probe: an address, its name - as it is or in mDNS -, or the near end of a
    // tunnel. No name a site's owner can point at the probe.
    [[nodiscard]] constexpr bool isThisProbe(std::string_view host,
                                             std::string_view probeName) {
        using Kvasir::Net::http::equalIgnoringCase;
        constexpr std::string_view mdns{".local"};
        if(host.starts_with('[')) { return true; }
        if(!host.empty()
           && std::ranges::all_of(host, [](char c) { return (c >= '0' && c <= '9') || c == '.'; }))
        {
            return true;
        }
        if(equalIgnoringCase(host, "localhost")) { return true; }
        if(host.size() > mdns.size()
           && equalIgnoringCase(host.substr(host.size() - mdns.size()), mdns))
        {
            host.remove_suffix(mdns.size());
        }
        return equalIgnoringCase(host, probeName);
    }
}   // namespace Detail

/// What `request`, a whole head, asks of the probe that runs as `probeName`.
[[nodiscard]] constexpr PageRequest pageRequestOf(std::string_view request,
                                                  std::string_view probeName) {
    using enum PageRequest::What;
    constexpr std::string_view naming{"/name/"};
    auto const                 line = Kvasir::Net::http::parseRequestLine(request);
    if(!line) { return {.what = badRequest}; }
    auto const path = Kvasir::Net::http::pathOf(line->target);
    if(line->method == "PUT" && path.starts_with(naming)) {
        // a browser always names the host; what sends none is a program of someone's own
        auto const host = Detail::hostOf(request);
        if(host && !Detail::isThisProbe(*host, probeName)) { return {.what = otherHost}; }
        return {.what = rename, .name = path.substr(naming.size())};
    }
    if(line->method != "GET") { return {.what = notAllowed}; }
    if(path == "/") { return {.what = page}; }
    if(path == "/status") { return {.what = status}; }
    return {.what = path.starts_with(naming) ? notAllowed : notFound};
}

/// The HTTP status a request is answered with, a rename's aside.
[[nodiscard]] constexpr std::string_view httpStatusOf(PageRequest::What what) {
    using enum PageRequest::What;
    switch(what) {
    case page:
    case status:
    case rename:     break;
    case badRequest: return "400 Bad Request";
    case otherHost:  return "403 Forbidden";
    case notFound:   return "404 Not Found";
    case notAllowed: return "405 Method Not Allowed";
    }
    return "200 OK";
}

/// The HTTP status a rename is answered with; the page's script tells a person what each means.
[[nodiscard]] constexpr std::string_view httpStatusOf(Renamed renamed) {
    switch(renamed) {
    case Renamed::stored:    return "200 OK";
    case Renamed::badName:   return "400 Bad Request";
    case Renamed::busy:      return "409 Conflict";
    case Renamed::notStored: break;
    }
    return "500 Internal Server Error";
}

/// A rename handed from the core that serves the page to the Service's core, as StatusMailbox hands the status back:
/// the page's core asks (ask()) and takes what came of it (take()); behind the answer to its client it lets the probe
/// restart (restart()). One asker, one server; the state word orders the rest (acquire/release).
class RenameMailbox {
public:
    /// The asker's: `name` wanted. False: a rename before it is not over, nothing asked.
    [[nodiscard]] bool ask(std::string_view name) {
        if(name.size() > name_.size() || state_.load(std::memory_order_acquire) != State::idle) {
            return false;
        }
        std::ranges::copy(name, name_.begin());
        length_ = name.size();
        state_.store(State::asked, std::memory_order_release);
        return true;
    }

    /// The asker's: what came of it, once, or nothing yet.
    [[nodiscard]] std::optional<Renamed> take() {
        if(state_.load(std::memory_order_acquire) != State::done) { return std::nullopt; }
        auto const out = renamed_;
        state_.store(State::idle, std::memory_order_release);
        return out;
    }

    /// The asker's, behind the answer to a name that was stored: the probe restarts.
    void restart() { state_.store(State::restart, std::memory_order_release); }

    /// The server's, at every turn of its loop. A restart waits for the end of what it would cut short.
    template<typename ProbeT>
    void serve(ProbeT& probe) {
        switch(state_.load(std::memory_order_acquire)) {
        case State::idle:
        case State::done: return;
        case State::asked:
            renamed_ = probe.rename({name_.data(), length_});
            state_.store(State::done, std::memory_order_release);
            return;
        case State::restart:
            if(!probe.restartRenamed()) { return; }
            state_.store(State::idle, std::memory_order_release);
            return;
        }
    }

private:
    enum class State : std::uint8_t { idle, asked, done, restart };
    std::atomic<State>            state_{State::idle};
    Renamed                       renamed_{};
    std::array<char, Limit::name> name_{};
    std::size_t                   length_{};
};

}   // namespace KvasirProbe
