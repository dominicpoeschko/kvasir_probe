// probe_config: a Kvasir debug probe's settings - what it is named on the network above all - read, and its name set:
//
//   probe_config [--host HOST[:PORT] | --probe NAME | --usb SERIAL|any] [--port N] [--name NEW [--no-reboot]]
//                [--leave-stuck on|off] [--wait-s N] [--attach [--speed-khz N]]
//
// The probe: at --host (its control port PORT or --port N, 15373 the probe's own; an IPv6 address whole, or
// [IPV6]:PORT), on USB with --usb (its serial number
// as 8 hexadecimal digits, or `any`: the one there is), else the one a search on the network finds - by --probe (its
// name, or its serial number as 8 hexadecimal digits or in decimal), or the only one that answers. Without --name: what it runs with and what it has stored. --name NEW: the name stored (1 to 32 letters,
// digits and '-', neither first nor last a '-': the probe checks it), then the probe restarted, which is when a probe
// takes a new name (for its mDNS name, a search's answer, its page and slook's announcements) - and this program
// connects again until it answers, for --wait-s (60) at most, and reads the name it runs with. --no-reboot: stored
// only, taken at the probe's next start. --leave-stuck on: a target whose bus is stuck is left as it is, off: freed by
// a reset after a second - stored, and the probe does it at once. --attach: the wire to the target checked - the probe
// attaches to it (an RP2350, SWCLK at most --speed-khz, 50000 if not given, or the probe's slowest clock where that is
// above it), says the target's DPIDR, CPUID and the clock it reached, and lets it go again; the target runs on.
//
// Exit codes:
//   0  done: read, or the probe runs with the new name (or, with --no-reboot, has it stored)
//   2  the command line is wrong (a name longer than 32 characters too: no probe could take it)
//   3  the probe was not reached, or refused the name (nothing stored)
//   4  the probe came back with another name than the one stored
//   5  the probe did not answer again within --wait-s
//   6  --attach: the probe did not reach the target (no answer on the wire, or the attach refused)
#include "uc_log/probe/Client.hpp"
#include "uc_log/probe/Finder.hpp"
#include "uc_log/probe/HostAndPort.hpp"
#include "uc_log/probe/HostWire.hpp"
#include "uc_log/probe/UsbChannel.hpp"

#include <array>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fmt/format.h>
#include <memory>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>

namespace {

namespace P = uc_log::probe;
using W     = P::HostWire;
using Clock = std::chrono::steady_clock;

enum Exit : int { done = 0, usageError = 2, notReached = 3, otherName = 4, gone = 5, noTarget = 6 };

int usage() {
    std::fputs(
      "usage: probe_config [--host HOST[:PORT] | --probe NAME | --usb SERIAL|any] [--port N] "
      "[--name NEW [--no-reboot]] [--leave-stuck on|off] [--wait-s N] [--attach [--speed-khz N]]\n",
      stderr);
    return usageError;
}

void say(std::string const& line) { std::printf("probe_config: %s\n", line.c_str()); }

std::optional<std::uint32_t> number(std::string_view text) {
    std::uint32_t value{};
    auto const [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if(error != std::errc{} || end != text.data() + text.size()) { return std::nullopt; }
    return value;
}

struct Options {
    std::string                  host{};   // empty: found by a search
    std::uint16_t                port{15373};
    bool                         portGiven{};   // --port: only with --host, the others find theirs
    std::string                  probe{};       // with a search: which one
    std::optional<std::string>   usb{};   // on USB: its serial number, empty for the one there is
    std::optional<std::string>   name{};
    std::optional<bool>          leaveStuck{};
    bool                         reboot{true};
    bool                         attach{};
    std::optional<std::uint32_t> speedKhz{};
    std::chrono::seconds         wait{60};
};

std::optional<std::uint16_t> portOf(std::string_view text) {
    auto const port = number(text);
    if(!port || *port == 0 || *port > 0xFFFF) { return std::nullopt; }
    return static_cast<std::uint16_t>(*port);
}

std::optional<Options> parse(std::span<char*> arguments) {
    Options o{};
    for(std::size_t i = 1; i < arguments.size(); ++i) {
        std::string_view const argument{arguments[i]};
        if(argument == "--no-reboot") {
            o.reboot = false;
            continue;
        }
        if(argument == "--attach") {
            o.attach = true;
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
            auto const port = portOf(value);
            if(!port) { return std::nullopt; }
            o.port      = *port;
            o.portGiven = true;
        } else if(argument == "--probe") {
            o.probe = value;
        } else if(argument == "--usb") {
            o.usb = value == "any" ? std::string{} : std::string{value};
        } else if(argument == "--name") {
            o.name = std::string{value};
        } else if(argument == "--leave-stuck") {
            if(value != "on" && value != "off") { return std::nullopt; }
            o.leaveStuck = value == "on";
        } else if(argument == "--speed-khz") {
            auto const khz = number(value);
            if(!khz || *khz == 0) { return std::nullopt; }
            o.speedKhz = khz;
        } else if(argument == "--wait-s") {
            auto const seconds = number(value);
            if(!seconds) { return std::nullopt; }
            o.wait = std::chrono::seconds{*seconds};
        } else {
            return std::nullopt;
        }
    }
    if(int{!o.host.empty()} + int{!o.probe.empty()} + int{o.usb.has_value()} > 1) {
        return std::nullopt;
    }
    if(o.portGiven && o.host.empty()) {
        return std::nullopt;
    }   // a search's answer or USB: no port to give
    if(!o.reboot && !o.name) { return std::nullopt; }
    if(o.speedKhz && !o.attach) { return std::nullopt; }
    if(o.attach && o.name) {
        return std::nullopt;
    }   // one thing at a time: a rename restarts the probe
    // the wire carries no longer one (Limit::name): the probe would take it as a malformed message, not refuse it
    if(o.name && (o.name->empty() || o.name->size() > P::Limit::name)) {
        std::fprintf(stderr, "probe_config: a name has 1 to %zu characters\n", P::Limit::name);
        return std::nullopt;
    }
    return o;
}

// Where the probe is: the address given, or the one of the probe a search finds (its control port from its answer) -
// or on USB.
struct Where {
    std::string                host;
    std::uint16_t              port;
    std::optional<std::string> usb{};
};

std::optional<Where> find(Options const& o) {
    if(o.usb) { return Where{.host = {}, .port = 0, .usb = o.usb}; }
    if(!o.host.empty()) { return Where{o.host, o.port}; }
    P::UdpDatagrams               datagrams;
    std::array<P::AskAt, 1> const askAt{};   // slook's group
    auto const found  = P::findProbes(datagrams, askAt, std::chrono::milliseconds{1500});
    auto const picked = P::pick(found, o.probe);
    if(!picked) {
        std::fprintf(stderr, "probe_config: %s\n", picked.error().c_str());
        return std::nullopt;
    }
    say(fmt::format("found {} ({}) at {}",
                    picked->name,
                    picked->info ? picked->serialText() : "serial number unknown",
                    picked->address));
    return Where{picked->address, picked->controlPort};
}

std::unique_ptr<P::Client> connect(Where const& at) {
    if(at.usb) {
        // a session on USB: the control pipe is the client's, the stream pipe is not read here
        return std::make_unique<P::Client>(P::openUsb(*at.usb).control, "probe_config");
    }
    return std::make_unique<P::Client>(
      std::make_unique<P::TcpChannel>(at.host, at.port, std::chrono::seconds{3}),
      "probe_config");
}

std::string text(P::Ipv4 const& a) {
    return fmt::format("{}.{}.{}.{}", a.octets[0], a.octets[1], a.octets[2], a.octets[3]);
}

void show(std::string_view        which,
          W::ProbeSettings const& s) {
    namespace si = mp_units::si;
    say(fmt::format("{}: name {}, address {}, SWCLK at most {} kHz, a stuck target {}",
                    which,
                    s.hostname,
                    s.mode == P::AddressMode::dhcp
                      ? std::string{"by DHCP"}
                      : fmt::format("{}/{} gateway {}", text(s.address), s.prefix, text(s.gateway)),
                    s.swdClockMost.numerical_value_in(si::kilo<si::hertz>),
                    s.leaveStuck ? "left as it is" : "freed by a reset"));
}

// Connected again until the probe answers, for `wait` at most: what it runs with then.
std::optional<W::SettingsState> back(Where const&         at,
                                     std::chrono::seconds wait) {
    auto const deadline = Clock::now() + wait;
    while(Clock::now() < deadline) {
        try {
            auto client = connect(at);
            return client->call(W::Settings{});
        } catch(std::exception const&) {
            std::this_thread::sleep_for(std::chrono::milliseconds{200});
        }
    }
    return std::nullopt;
}

// The wire to the target: an Attach, what it found, a Detach (the target runs on).
int attach(P::Client&     client,
           Options const& o) {
    namespace si   = mp_units::si;
    auto const cap = P::KiloHertz{o.speedKhz.value_or(50'000U) * si::kilo<si::hertz>};
    try {
        auto const a = client.call(
          W::Attach{.chip = P::Chip::rp2350, .core = 0, .speedCap = cap, .debugKey = {}},
          std::chrono::seconds{10});
        say(fmt::format("target: DPIDR {:#010x}, CPUID {:#010x}, SWCLK {} kHz",
                        a.dpidr,
                        a.cpuid,
                        a.speed.numerical_value_in(si::kilo<si::hertz>)));
        // a cap below the probe's slowest clock gets that one (its SWCLK divider has a ceiling)
        if(a.speed > cap) { say("that is the probe's slowest clock, above the cap asked for"); }
        static_cast<void>(client.call(W::Detach{}));
        return done;
    } catch(P::Refused const& e) {
        std::fprintf(stderr, "probe_config: no target: %s\n", e.what());
        return noTarget;
    }
}

}   // namespace

int main(int    argc,
         char** argv) {
    auto const options = parse(std::span<char*>{argv, static_cast<std::size_t>(argc)});
    if(!options) { return usage(); }
    auto const& o     = *options;
    auto const  where = find(o);
    if(!where) { return notReached; }
    try {
        auto       client = connect(*where);
        auto const state  = client->call(W::Settings{});
        say(fmt::format("probe {:08X}, build \"{}\"",
                        client->welcome().serial,
                        client->welcome().build));
        show("runs with", state.running);
        if(state.stored != state.running) { show("stored", state.stored); }
        auto settings = state.stored;
        if(o.leaveStuck) {
            settings.leaveStuck = *o.leaveStuck;
            show("runs with now", client->call(W::SettingsWrite{.settings = settings}).running);
        }
        // (behind the setting: whether the probe may reset a stuck target is about this attach too)
        if(o.attach) { return attach(*client, o); }
        if(!o.name) { return done; }

        settings.hostname = *o.name;
        try {
            static_cast<void>(client->call(W::SettingsWrite{.settings = settings}));
        } catch(P::Refused const& e) {
            std::fprintf(stderr,
                         "probe_config: the name %s was refused: %s\n",
                         o.name->c_str(),
                         e.what());
            return notReached;
        }
        say("stored the name " + *o.name);
        if(!o.reboot) {
            say("taken at the probe's next start");
            return done;
        }
        static_cast<void>(client->call(W::Reboot{}));
        say("the probe restarts");
    } catch(std::exception const& e) {
        std::fprintf(stderr, "probe_config: %s\n", e.what());
        return notReached;
    }

    auto const after = back(*where, o.wait);
    if(!after) {
        say("the probe did not answer again");
        return gone;
    }
    show("back, runs with", after->running);
    if(after->running.hostname != *o.name) {
        say("not the name stored: " + after->running.hostname);
        return otherName;
    }
    return done;
}
