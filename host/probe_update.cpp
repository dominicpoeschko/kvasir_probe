// probe_update: a new firmware into a Kvasir debug probe, over its control channel - its control port on the network,
// or a session on USB - whatever version of the probe protocol either side speaks (uc_log/probe/Update.hpp), with what
// became of it:
//
//   probe_update --host HOST[:PORT] [--port N] [--ask HOST[:PORT]]... | --usb SERIAL|any
//                [--wait-s N]  IMAGE | --look
//
// --host: the probe on the network; its control port is PORT or --port N (15373, the probe's own), as probe_sim and the
// printer have them. An IPv6 address is taken whole, or with a port in brackets: [2001:db8::7]:4100. --usb: the probe
// on USB, by its serial number as 8 hexadecimal digits, or `any`: the one there is (it comes back on USB after the
// restart, and is looked for there again). IMAGE: the image file of the probe's firmware, as its build writes it (a
// probe_sim takes what `probe_sim --make-image` writes). The probe checks every piece and the whole image, and that it
// is one of its own firmware for its chip, before it starts it on trial; this program then connects again until the
// probe answers and looks until it keeps the new image - for --wait-s (90) at most: a probe keeps an image on trial
// once a client reached it, this one, and it brought a target up or ran for half its trial time (30 s on a board); it
// gives the image up when no client comes. Last, the printer's client asks the probe for its Status.
//
// The new image may give the probe another address (its hardware address is the firmware's, and a DHCP server goes
// by that). So on the network the probe is asked for its serial number and name before the image goes out (slook,
// uc_log/probe/Discovery.hpp), and while its address is silent afterwards, it is searched for: in slook's multicast group, at HOST, and at every --ask (PORT there: slook's, 7331) - a
// probe the group does not reach. Found elsewhere, it is said, and the probe is looked at there: without
// a client the new image would be given up. A probe that does not answer the search is looked for at HOST only. The
// search is IPv4.
//
// --look: no image. What the probe runs, from which slot, and whether it takes updates (a board whose flash has no
// place for a second image does not); asked again until it answers for --wait-s, 0 here if not given.
//
// Exit codes:
//   0  the probe runs the new image and keeps it; --look: it takes updates
//   1  the image file cannot be read
//   2  the command line is wrong
//   3  the probe did not take the image (refused, or the connection failed before the Commit went out): the probe
//      runs what it ran; --look: it takes no updates, or is no probe
//   4  after the Commit, the probe runs the image it ran before: the new one did not come up or was not kept - or the
//      Commit's reply was lost, and whether the probe ever took the image is not known
//   5  after the Commit, the probe did not answer again within --wait-s, or had the image on trial still; --look: it did
//      not answer
//
// A Commit whose reply does not come (the link failed, the probe was slow) is no refusal: the probe may have taken
// the image and started it. So this program looks, as after a Commit answered ok: the Hello says which image runs.
#include <aglio/packager.hpp>
#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <expected>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <uc_log/probe/Client.hpp>
#include <uc_log/probe/Finder.hpp>
#include <uc_log/probe/HostAndPort.hpp>
#include <uc_log/probe/Update.hpp>
#include <uc_log/probe/UsbChannel.hpp>
#include <uc_log/probe/Wire.hpp>
#include <utility>
#include <vector>

namespace {

namespace P  = uc_log::probe;
namespace Up = uc_log::probe::update;
using Clock  = uc_log::printer::Clock;   // the channels' deadlines; real time in this program

enum Exit : int {
    updated    = 0,
    fileError  = 1,
    usageError = 2,
    notTaken   = 3,
    fellBack   = 4,
    gone       = 5
};

int usage() {
    std::fputs(
      "usage: probe_update --host HOST[:PORT] [--port N] [--ask HOST[:PORT]]... | "
      "--usb SERIAL|any  [--wait-s N]  IMAGE | --look\n",
      stderr);
    return usageError;
}

std::optional<std::uint32_t> number(std::string_view text) {
    std::uint32_t value{};
    auto const [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if(error != std::errc{} || end != text.data() + text.size()) { return std::nullopt; }
    return value;
}

struct Options {
    std::string                host{};   // on the network
    std::uint16_t              port{15373};
    bool                       portGiven{};
    std::vector<P::AskAt>      ask{};   // asked for the probe besides the group and `host`
    std::optional<std::string> usb{};   // on USB: its serial number, empty for the one there is
    std::optional<std::chrono::seconds> wait{};
    std::string                         image{};
    bool look{};   // no image: what the probe runs, whether it takes updates
};

std::optional<Options> parse(std::span<char*> arguments) {
    Options o{};
    for(std::size_t i = 1; i < arguments.size(); ++i) {
        std::string_view const argument{arguments[i]};
        if(!argument.starts_with("--")) {
            if(!o.image.empty()) { return std::nullopt; }
            o.image = argument;
            continue;
        }
        if(argument == "--look") {
            o.look = true;
            continue;
        }
        if(i + 1 >= arguments.size()) { return std::nullopt; }
        std::string_view const value{arguments[++i]};
        if(argument == "--host") {
            // HOST, HOST:PORT, an IPv6 address whole, or [IPV6]:PORT
            auto const at = P::hostAndPort(value);
            if(!at) { return std::nullopt; }
            o.host = at->host;
            if(at->port) { o.port = *at->port; }
        } else if(argument == "--port") {
            auto const port = number(value);
            if(!port || *port == 0 || *port > 0xFFFF) { return std::nullopt; }
            o.port      = static_cast<std::uint16_t>(*port);
            o.portGiven = true;
        } else if(argument == "--ask") {
            auto const at = P::hostAndPort(value);
            if(!at) { return std::nullopt; }
            o.ask.push_back(
              P::AskAt{.address = at->host, .port = at->port.value_or(slook::defaultPort)});
        } else if(argument == "--usb") {
            o.usb = value == "any" ? std::string{} : std::string{value};
        } else if(argument == "--wait-s") {
            auto const seconds = number(value);
            if(!seconds) { return std::nullopt; }
            o.wait = std::chrono::seconds{*seconds};
        } else {
            return std::nullopt;
        }
    }
    bool const network = !o.host.empty();
    if(o.image.empty() != o.look || network == o.usb.has_value()
       || ((o.portGiven || !o.ask.empty()) && !network))
    {
        return std::nullopt;
    }
    return o;
}

// What the options name: "192.0.2.7:15373", "the probe on USB".
std::string where(Options const& o) {
    if(o.usb) { return o.usb->empty() ? "the probe on USB" : "the probe " + *o.usb + " on USB"; }
    return o.host + ":" + std::to_string(o.port);
}

// The probe's control channel (uc_log/probe: a TCP connection, or the control pipe of a session on USB), read whole or
// not at all, every read bounded in time; a write is one message of at most a chunk, answered before the next. The
// update's frames are read as far as each needs (Framing::wanted), never a byte past it: the probe closes behind a
// reply that is not ok, and a read that asked for more would wait for its deadline.
std::unique_ptr<P::Channel> channelTo(Options const&            o,
                                      std::chrono::milliseconds connectTimeout) {
    if(o.usb) {
        return P::openUsb(*o.usb)
          .control;   // the stream pipe is not read here: it ends with the session
    }
    return std::make_unique<P::TcpChannel>(o.host, o.port, connectTimeout);
}

class Connection {
public:
    Connection(Options const&    o,
               Clock::time_point deadline) {
        auto const left
          = std::max(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()),
                     std::chrono::milliseconds{1});
        try {
            channel_ = channelTo(o, left);
        } catch(std::exception const& e) { why_ = e.what(); }
    }

    [[nodiscard]] bool open() const { return channel_ != nullptr; }

    /// Why it is not open: which probes there are on USB, that one is held by another program, refused, ...
    [[nodiscard]] std::string const& why() const { return why_; }

    bool write(std::span<std::byte const> bytes,
               Clock::time_point          deadline) {
        try {
            channel_->write(bytes, deadline);
            return true;
        } catch(std::exception const&) { return false; }
    }

    bool read(std::span<std::byte> bytes,
              Clock::time_point    deadline) {
        try {
            while(!bytes.empty()) {
                auto const n = channel_->read(bytes, deadline);
                if(n == 0) { return false; }   // nothing came in time
                bytes = bytes.subspan(n);
            }
            return true;
        } catch(std::exception const&) { return false; }
    }

    /// `message` as one frame of the update protocol.
    template<typename T>
    bool send(T const&          message,
              Clock::time_point deadline) {
        std::vector<std::byte> out;
        return Up::Frame::append(out, message) && write(out, deadline);
    }

    /// The next frame of the update protocol into `message`. False: it did not come whole in time, or it is none.
    template<typename T>
    bool receive(T&                message,
                 Clock::time_point deadline) {
        while(true) {
            auto const taken = in_.take(message);
            if(taken) { return true; }
            if(taken.error().kind != aglio::TakeErrorKind::needMore) { return false; }
            auto const room = in_.writable(taken.error().wanted - in_.pending().size());
            auto const came = read(room, deadline);
            in_.commit(came ? room.size() : 0);
            if(!came) { return false; }
        }
    }

private:
    std::unique_ptr<P::Channel>              channel_;
    std::string                              why_;
    Up::Frame::Inbox<std::vector<std::byte>> in_{};
};

// Why hello() got no Hello.
enum class NoHello : std::uint8_t {
    silent,          // no preamble came in time, or the connection ended
    foreign,         // what answered is no Kvasir debug probe
    otherProtocol,   // a probe of another schema that sends no Hello of this protocol
    unanswered       // a probe of this schema that sends no Hello
};

char const* describe(NoHello why) {
    switch(why) {
    case NoHello::silent:  return "the probe sent no preamble";
    case NoHello::foreign: return "what answers there is no Kvasir debug probe";
    case NoHello::otherProtocol:
        return "the probe runs a firmware of another schema whose update protocol is not this "
               "tool's (it changes with aglio's encoding): install the image through the probe's "
               "own debug port (`just install`), or use the probe_update built with the firmware "
               "the probe runs";
    case NoHello::unanswered: return "the probe did not answer the update's hello";
    }
    return "";
}

void tell(NoHello why) { std::fprintf(stderr, "probe_update: %s\n", describe(why)); }

// The probe's preamble, the update's magic, its Hello.
std::expected<Up::Hello,
              NoHello>
hello(Connection&       c,
      Clock::time_point deadline) {
    std::array<std::byte, uc_log::probe::Preamble::size> preamble{};
    if(!c.read(preamble, deadline)) { return std::unexpected{NoHello::silent}; }
    // (a probe of another schema is one too: the update is what brings it to this one)
    auto const greeting = uc_log::probe::Preamble::check(preamble, uc_log::probe::schemaHash);
    if(greeting == uc_log::probe::Preamble::Check::foreign) {
        return std::unexpected{NoHello::foreign};
    }
    auto const other = greeting == uc_log::probe::Preamble::Check::otherSchema;
    // a probe answers the Hello as soon as the Opening is there; one of another schema that does not may speak an
    // update protocol of its own, whose Hello never makes a frame of this one - not worth a whole step's wait
    auto const helloBy
      = other ? std::min(deadline, Clock::now() + std::chrono::seconds{5}) : deadline;
    Up::Hello h{};
    if(!c.write(Up::Opening::bytes, deadline) || !c.receive(h, helloBy)) {
        return std::unexpected{other ? NoHello::otherProtocol : NoHello::unanswered};
    }
    return h;
}

// One message and its reply. nullopt: the connection ended, or what came is no reply.
std::optional<Up::Reply> exchange(Connection&        c,
                                  Up::Message const& message,
                                  Clock::time_point  deadline) {
    Up::Reply r{};
    if(!c.send(message, deadline) || !c.receive(r, deadline)) { return std::nullopt; }
    return r;
}

void say(std::string_view what) {
    std::fwrite(what.data(), 1, what.size(), stdout);
    std::fputc('\n', stdout);
    std::fflush(stdout);
}

std::string describe(Up::Hello const& h) {
    return std::string{"build \""} + std::string{h.build.view()} + "\", slot "
         + std::to_string(h.slot) + (h.onTrial ? ", on trial" : "");
}

void sayRuns(Up::Hello const& h) {
    say("probe runs " + describe(h) + ", takes " + std::to_string(h.capacity) + " bytes at most");
}

// Whether the probe takes an image now; else why not, said.
bool takesImage(Up::Hello const& h) {
    if(h.status == Up::Status::ok) { return true; }
    std::fprintf(stderr,
                 "probe_update: refused: %s\n",
                 std::string{Up::describe(h.status)}.c_str());
    return false;
}

// --look: the probe's Hello and nothing behind it, asked until one comes or the time is over.
Exit look(Options const& o) {
    auto const step     = std::chrono::seconds{5};
    auto const deadline = Clock::now() + o.wait.value_or(std::chrono::seconds{0});
    while(true) {
        std::string why;
        auto const  h = [&]() -> std::expected<Up::Hello, NoHello> {
            Connection c{o, Clock::now() + step};
            if(!c.open()) {
                why = c.why();
                return std::unexpected{NoHello::silent};
            }
            auto answer = hello(c, Clock::now() + step);
            if(!answer) { why = where(o) + ": " + describe(answer.error()); }
            return answer;
        }();
        if(h) {
            sayRuns(*h);
            return takesImage(*h) ? updated : notTaken;
        }
        if(h.error() == NoHello::foreign || h.error() == NoHello::otherProtocol) {
            tell(h.error());
            return notTaken;
        }
        if(Clock::now() >= deadline) {
            std::fprintf(stderr, "probe_update: no answer: %s\n", why.c_str());
            return gone;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds{200});
    }
}

// The probes that answer a search now (the file's top).
std::vector<P::FoundProbe> search(Options const& o) {
    static constexpr std::chrono::milliseconds wait{500};
    std::vector<P::AskAt> places{P::AskAt{},
                                 P::AskAt{.address = o.host}};   // slook's group, the address
    places.insert(places.end(), o.ask.begin(), o.ask.end());
    P::UdpDatagrams port;
    return P::findProbes(port, places, wait);
}

// The probe at o.host, given as its address or its name, as it answers a search; nullopt: it answers none.
std::optional<P::FoundProbe> probeOf(Options const& o) {
    if(o.usb) { return std::nullopt; }
    std::string_view const local{".local"};
    std::string_view       name{o.host};
    if(name.ends_with(local)) { name.remove_suffix(local.size()); }
    std::optional<P::FoundProbe> probe{};
    for(auto const& f : search(o)) {
        // another probe may be behind another port of that address
        if((f.address != o.host && f.name != name) || f.controlPort != o.port) { continue; }
        if(probe) { return std::nullopt; }   // two of that name: which one it is is not known
        probe = f;
    }
    return probe;
}

// o's address and port made those `probe` answers a search from, where they are others. By its serial number; by its
// name where the image before or the new one tells what this program cannot read, if one probe alone has that name.
void follow(Options&             o,
            P::FoundProbe const& probe) {
    auto const found = search(o);
    bool const alone = std::ranges::count(found, probe.name, &P::FoundProbe::name) == 1;
    auto const at    = std::ranges::find_if(found, [&](P::FoundProbe const& f) {
        return f.info && probe.info ? f.info->serial == probe.info->serial
                                    : alone && f.name == probe.name;
    });
    if(at == found.end() || (at->address == o.host && at->controlPort == o.port)) { return; }
    auto const before = where(o);
    o.host            = at->address;
    o.port            = at->controlPort;
    say("the probe answers at " + where(o) + " now, not at " + before);
}

enum class Sent : std::uint8_t {
    refused,   // the image is not taken: refused, or the connection ended before the Commit went out
    committed,   // the Commit was answered ok
    unanswered   // the Commit went out and its reply did not come
};

// The image to the probe, and how far it came.
Sent send(Options const&             o,
          std::span<std::byte const> image,
          Up::Hello&                 before) {
    auto const step = std::chrono::seconds{30};   // a Commit reads the whole image back
    auto const crc  = Up::Crc32::of(
      image);   // before anything is sent: no gap between the last piece and the Commit
    Connection c{o, Clock::now() + step};
    if(!c.open()) {
        std::fprintf(stderr, "probe_update: no connection: %s\n", c.why().c_str());
        return Sent::refused;
    }
    auto const h = hello(c, Clock::now() + step);
    if(!h) {
        tell(h.error());
        return Sent::refused;
    }
    before = *h;
    sayRuns(*h);
    if(!takesImage(*h)) { return Sent::refused; }
    auto const refused = [](char const* what, std::optional<Up::Reply> const& r) {
        if(!r) {
            std::fprintf(stderr, "probe_update: the connection ended at the %s\n", what);
        } else {
            std::fprintf(stderr,
                         "probe_update: the %s was refused at byte %u: %s\n",
                         what,
                         unsigned{r->value},
                         std::string{Up::describe(r->status)}.c_str());
        }
        return Sent::refused;
    };
    if(auto const r = exchange(c,
                               Up::Begin{.size = static_cast<std::uint32_t>(image.size())},
                               Clock::now() + step);
       !r || r->status != Up::Status::ok)
    {
        return refused("begin", r);
    }
    unsigned told{};
    for(std::size_t at = 0; at != image.size();) {
        auto const piece = image.subspan(at, std::min(Up::chunkMost, image.size() - at));
        if(auto const r
           = exchange(c, Up::Data::of(static_cast<std::uint32_t>(at), piece), Clock::now() + step);
           !r || r->status != Up::Status::ok)
        {
            return refused("data", r);
        }
        at += piece.size();
        auto const percent = static_cast<unsigned>((at * 100U) / image.size());
        if(percent >= told + 10U || at == image.size()) {
            told = percent - (percent % 10U);
            say("sent " + std::to_string(at) + " of " + std::to_string(image.size()) + " bytes ("
                + std::to_string(percent) + " %)");
        }
    }
    // the Commit on the wire, then said: a cut after this line is one the probe may have taken
    // a write that failed may still have reached the probe (a USB transfer done on the device, its status lost):
    // looked at as an unanswered Commit
    if(!c.send(Up::Message{Up::Commit{.crc = crc}}, Clock::now() + step)) {
        say("the Commit's write failed: the probe may have taken the image, looking");
        return Sent::unanswered;
    }
    say("commit sent");
    auto const r = [&]() -> std::optional<Up::Reply> {
        Up::Reply reply{};
        return c.receive(reply, Clock::now() + step) ? std::optional{reply} : std::nullopt;
    }();
    if(!r) {
        say("the Commit's reply did not come: the probe may have taken the image, looking");
        return Sent::unanswered;
    }
    if(r->status != Up::Status::ok) { return refused("commit", r); }
    say("the probe took the image and starts it");
    return Sent::committed;
}

// The Status through the printer's client: what the probe says of itself once it is back.
void status(Options const& o) {
    try {
        uc_log::probe::Client client{channelTo(o, std::chrono::seconds{5}), "probe_update"};
        auto const            s = client.call(uc_log::probe::HostWire::Status{});
        say(
          "status: build \"" + s.build + "\", serial " + std::to_string(s.serial) + ", up "
          + std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(s.uptime).count())
          + " ms");
    } catch(std::exception const& e) {
        std::fprintf(stderr, "probe_update: no status: %s\n", e.what());
    }
}

}   // namespace

int main(int    argc,
         char** argv) {
    auto const options = parse(std::span<char*>{argv, static_cast<std::size_t>(argc)});
    if(!options) { return usage(); }
    auto o = *options;
    if(o.look) { return look(o); }

    std::error_code   error;
    auto const        size = std::filesystem::file_size(o.image, error);
    std::ifstream     in{o.image, std::ios::binary};
    std::vector<char> raw(error ? 0 : size);
    in.read(raw.data(), static_cast<std::streamsize>(raw.size()));
    if(error || !in || raw.empty()) {
        std::fprintf(stderr, "probe_update: cannot read %s, or it is empty\n", o.image.c_str());
        return fileError;
    }
    std::vector<std::byte> image(raw.size());
    std::ranges::transform(raw, image.begin(), [](char c) { return static_cast<std::byte>(c); });

    auto const probe = probeOf(o);
    Up::Hello  before{};
    auto const sent = send(o, image, before);
    if(sent == Sent::refused) {
        say("not updated: the probe runs what it ran");
        return notTaken;
    }

    // until the probe answers again, and keeps the image or is back on the one before
    auto const deadline = Clock::now() + o.wait.value_or(std::chrono::seconds{90});
    bool       onTrial{};
    while(Clock::now() < deadline) {
        // closed before the Status below: on USB one program holds the probe's interface at a time
        auto const h = [&]() -> std::optional<Up::Hello> {
            Connection c{o, std::min(deadline, Clock::now() + std::chrono::seconds{2})};
            if(!c.open()) { return std::nullopt; }
            auto const back = hello(c, std::min(deadline, Clock::now() + std::chrono::seconds{2}));
            return back ? std::optional{*back} : std::nullopt;
        }();
        if(!h) {
            if(probe) {
                follow(o, *probe);
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds{200});
            }
            continue;
        }
        if(!onTrial || !h->onTrial) { say("probe is back: " + describe(*h)); }
        if(h->slot == before.slot) {
            say(sent == Sent::committed ? "fell back: the probe runs the image it ran before"
                                        : "the probe runs the image it ran before: it fell back, "
                                          "or never took the new one");
            return fellBack;
        }
        if(h->onTrial) {
            if(!std::exchange(onTrial, true)) {
                say("the new image runs on trial: kept once it has shown that it works");
            }
            std::this_thread::sleep_for(std::chrono::seconds{1});
            continue;
        }
        status(o);
        say("updated");
        return updated;
    }
    say(onTrial ? "not known to be kept: the new image was on trial at the last look"
        : probe || o.usb
          ? "the probe did not answer again"
          : "the probe did not answer again at " + where(o)
              + "; it answered no search before the update either: with another address now "
                "it is not found");
    return gone;
}
