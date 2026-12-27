// The probe's USB transport without a board: its device (core/UsbDevice.hpp) on kvasir_devices' fake controller, with
// the host on the controller's other side doing what libusb does on a PC (whole 64-byte packets, a short one ending a
// transfer, a NAK when the device has nothing or no room), and UsbChannels between the device and the Bridges. On the
// Bridges' other side the real Probe on the simulated target, or a scripted one where the test needs a probe that
// echoes, floods its stream or ends a session. Time is the fake clock's; nothing sleeps.
//
// Against both kinds of controller the USB tests know (FakeUsbBackend.hpp): one packet armed per endpoint with a cancel
// done on return (the RP2350's shape), and two armed with a cancel answered later. The device's descriptors are held
// against what the printer looks for (uc_log/probe/Usb.hpp isProbe), and a request can be let in between two of the
// channels' steps, as the interrupt can come.
#include "UsbHost.hpp"
//
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <kvasir_probe/core/Bridge.hpp>
#include <kvasir_probe/core/Probe.hpp>
#include <kvasir_probe/core/UsbChannels.hpp>
#include <kvasir_probe/core/UsbDevice.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string>
#include <support/ProbeTestClient.hpp>
#include <uc_log/host_rtt/Rings.hpp>
#include <uc_log/probe/HostWire.hpp>
#include <uc_log/probe/Usb.hpp>
#include <utility>
#include <variant>
#include <vector>

using namespace Kvasir::Test;
using namespace Kvasir::Test::Usb;
using namespace KvasirProbe;
namespace Ids = uc_log::probe::usb;
using H       = uc_log::probe::HostWire;
using Client  = uc_log_test_probe::TestClient<H>;
using Bytes   = std::vector<std::byte>;

namespace {

// the chip id of the test's probe, and its serial number as the firmware makes it (rp2350/ApplicationConfig.hpp)
constexpr std::array<std::byte,
                     8>
testChipId() {
    return {std::byte{0x01},
            std::byte{0x02},
            std::byte{0x03},
            std::byte{0x04},
            std::byte{0x05},
            std::byte{0x06},
            std::byte{0x07},
            std::byte{0x08}};
}

using TestSerial = KvasirProbe::Usb::SerialNumber<&testChipId>;

// the firmware's sizes and strings (UsbDevice.hpp InterfaceConfig, as rp2350/ApplicationConfig.hpp has them)
struct Config
  : TestConfig
  , KvasirProbe::Usb::InterfaceConfig {
    static constexpr auto serialNumberString = [] { return TestSerial::text(); };
    static constexpr auto productString      = KvasirProbe::Usb::InterfaceConfig::productString;
    static constexpr auto productVersionBcd  = KvasirProbe::Usb::InterfaceConfig::productVersionBcd;
    static constexpr auto vendorId           = Ids::vendorId;
    static constexpr auto productId          = Ids::productId;
};

struct Tick {
    Clock::time_point now;
};

void append(Bytes&                     to,
            std::span<std::byte const> bytes) {
    to.insert(to.end(), bytes.begin(), bytes.end());
}

// ---- probes the Bridges' other side can have ------------------------------------------------------------------------
template<typename ProbeT>
struct RealProbe {
    ProbeT& probe;

    template<typename C,
             typename S>
    void serve(C& control,
               S& stream) {
        static_cast<void>(control.serve(ControlOf{probe}));
        static_cast<void>(stream.serve(StreamOf{probe}));
    }
};

constexpr std::size_t scriptSlots{2};

/// The control channel: an echo with room for `room` bytes of answers. Asked to, it ends its connections.
struct Echo {
    std::array<Bytes, scriptSlots> out{};
    std::array<int, scriptSlots>   opens{};
    std::array<int, scriptSlots>   closes{};
    std::size_t                    room{200};
    bool                           endAll{};

    bool opened(std::size_t i,
                bool /*routed*/) {
        out[i].clear();
        ++opens[i];
        return true;
    }

    void closed(std::size_t i) {
        out[i].clear();
        ++closes[i];
    }

    std::size_t received(std::size_t                i,
                         std::span<std::byte const> bytes) {
        auto const taken = std::min(bytes.size(), room - std::min(room, out[i].size()));
        append(out[i], bytes.first(taken));
        return taken;
    }

    [[nodiscard]] std::span<std::byte const> pending(std::size_t i) const { return out[i]; }

    void sent(std::size_t i,
              std::size_t n) {
        out[i].erase(out[i].begin(), out[i].begin() + static_cast<std::ptrdiff_t>(n));
    }

    [[nodiscard]] bool shouldClose(std::size_t) const { return endAll; }
};

constexpr std::byte floodByte(std::uint64_t at) {
    return static_cast<std::byte>((at * 13U + 5U) & 0xFFU);
}

/// The stream channel: what comes up is taken and thrown away; with `on`, an endless run of floodByte() goes down.
struct Flood {
    bool                                   on{};
    bool                                   ends{};
    std::array<std::uint64_t, scriptSlots> at{};
    std::array<std::byte, 96>              block{};

    bool opened(std::size_t i,
                bool /*routed*/) {
        at[i] = 0;
        return true;
    }

    void closed(std::size_t) {}

    std::size_t received(std::size_t,
                         std::span<std::byte const> bytes) {
        return bytes.size();
    }

    [[nodiscard]] std::span<std::byte const> pending(std::size_t i) {
        if(!on || ends) { return {}; }
        for(std::size_t k = 0; k != block.size(); ++k) { block[k] = floodByte(at[i] + k); }
        return block;
    }

    void sent(std::size_t i,
              std::size_t n) {
        at[i] += n;
    }

    [[nodiscard]] bool shouldClose(std::size_t) const { return ends; }
};

struct Script {
    Echo  echo{};
    Flood flood{};

    template<typename C,
             typename S>
    void serve(C& control,
               S& stream) {
        static_cast<void>(control.serve(echo));
        static_cast<void>(stream.serve(flood));
    }
};

// ---- the device, the host and the channels --------------------------------------------------------------------------
/// The device as UsbChannels sees it, with an interrupt a test lets in just before the channels next mask it: a request
/// that lands between two of their steps, as one can on the board.
template<typename DeviceT>
struct RacyDevice : DeviceT {
    static inline std::function<void()> pending{};

    template<typename F>
    static decltype(auto) withIsrMasked(F&& f) {
        if(auto const interrupt = std::exchange(pending, {})) { interrupt(); }
        return DeviceT::withIsrMasked(std::forward<F>(f));
    }
};

template<typename BridgeT>
std::size_t held(BridgeT& bridge) {
    std::size_t n{};
    for(std::size_t i = 0; i != BridgeT::slots; ++i) { n += bridge.free(i) ? 0U : 1U; }
    return n;
}

template<typename Fake, std::size_t Slots, std::size_t ControlDown>
struct Rig {
    using Device        = KvasirProbe::Usb::Device<Fake::template Backend, Clock, Config>;
    using Racy          = RacyDevice<Device>;
    using Host          = UsbHost<Fake, Device>;
    using ControlBridge = Bridge<Slots, 256, ControlDown>;
    using StreamBridge  = Bridge<Slots, 64, 1024>;
    using Channels      = UsbChannels<Racy, ControlBridge, StreamBridge, Clock>;
    using Control       = typename Device::template Function<KvasirProbe::Usb::controlFunction>;
    using Stream        = typename Device::template Function<KvasirProbe::Usb::streamFunction>;

    static constexpr std::size_t controlIn = Ids::controlEndpoint;
    static constexpr std::size_t streamIn  = Ids::streamEndpoint;

    ControlBridge control{};
    StreamBridge  stream{};
    Channels      channels{control, stream};
    /// The host says Request::alive every Usb.hpp aliveEvery, as UsbLink does while it is used.
    bool              alive{true};
    Clock::time_point aliveAt{};

    Rig() {
        Racy::pending = {};
        Host::plugIn();
        check(Host::enumerate(), "enumerated");
    }

    /// One pass of each side: the network core's loop (the channels), the probe's core, the controller.
    template<typename Side>
    void step(Side&                     side,
              std::chrono::microseconds by = std::chrono::milliseconds{1}) {
        Clock::advance(by);
        if(alive && (Clock::now() - aliveAt >= Ids::aliveEvery || Clock::now() < aliveAt)) {
            static_cast<void>(request(Ids::Request::alive));
            aliveAt = Clock::now();
        }
        channels.service(Tick{Clock::now()});
        side.serve(control, stream);
        channels.service(Tick{Clock::now()});
        Host::pump();
    }

    template<typename Side>
    void steps(Side& side,
               int   n) {
        for(int i = 0; i != n; ++i) { step(side); }
    }

    static bool request(Ids::Request r) {
        return Host::controlOut(Host::makeSetup(vendorToInterface, r, 0, Ids::controlInterface, 0))
          .ok();
    }

    /// What a host does to begin a session (uc_log/probe/Usb.hpp): both interfaces to alternate setting 0, the open.
    static bool begin() {
        return Host::controlOut(Host::makeSetup(toInterface,
                                                Setup::Request::setInterface,
                                                0,
                                                Ids::streamInterface,
                                                0))
                 .ok()
            && Host::controlOut(Host::makeSetup(toInterface,
                                                Setup::Request::setInterface,
                                                0,
                                                Ids::controlInterface,
                                                0))
                 .ok()
            && request(Ids::Request::open);
    }

    /// Everything that comes on `ep` within `passes` passes, read as a host reads: transfer after transfer.
    template<typename Side>
    Bytes read(Side&       side,
               std::size_t ep,
               int         passes) {
        Bytes got;
        for(int i = 0; i != passes; ++i) {
            for(auto r = Host::bulkIn(ep); !r.data.empty(); r = Host::bulkIn(ep)) {
                append(got, r.data);
            }
            step(side);
        }
        return got;
    }

    /// `bytes` written as the host's transfers of at most `piece` bytes each, with passes between them; true: all
    /// taken within `passes` passes.
    template<typename Side>
    bool write(Side&                      side,
               std::size_t                ep,
               std::span<std::byte const> bytes,
               std::size_t                piece,
               int                        passes = 2000) {
        for(int i = 0; i != passes && !bytes.empty(); ++i) {
            auto const n = Host::bulkOut(ep, bytes.first(std::min(piece, bytes.size())));
            bytes        = bytes.subspan(n);
            step(side);
        }
        return bytes.empty();
    }
};

// the client's side of the wire: uc_log's test client (tests/support/ProbeTestClient.hpp)
Bytes preamble() { return Client::preamble(); }

// ---- the cases ------------------------------------------------------------------------------------------------------
template<typename Fake>
void realProbe() {
    testCase(
      "the Probe over USB: preambles on both interfaces, a Hello in 5-byte transfers, its Welcome, "
      "a stream that opens; the host's close gives the session back");
    using Core = Probe<SimPlatform>;
    SimPlatform                  platform{};
    Core                         probe{platform};
    RealProbe<Core>              side{probe};
    Rig<Fake, Core::slots, 2048> rig;
    using R = decltype(rig);

    check(R::begin(), "SET_INTERFACE on both, then the open");
    auto const greeting = rig.read(side, R::controlIn, 5);
    check(greeting == preamble(), "the probe's preamble on the control interface");
    Client client{};
    auto   request = preamble();
    append(request, client.request(H::Hello{.client = "usb test"}));
    check(rig.write(side, Ids::controlEndpoint, request, 5),
          "the host's preamble and Hello, 5 bytes a transfer");
    auto const welcome = Client::answer(rig.read(side, R::controlIn, 5));
    check(welcome && welcome->tag == client.tag() && welcome->result
            && std::holds_alternative<H::Welcome>(*welcome->result),
          "one answer: the Welcome");
    auto const session = welcome && welcome->result ? std::get<H::Welcome>(*welcome->result).session
                                                    : std::uint16_t{};

    check(rig.read(side, R::streamIn, 5) == preamble(),
          "the probe's preamble on the stream interface");
    auto const open = client.openStream(session);
    check(rig.write(side, Ids::streamEndpoint, open, 7),
          "the stream's preamble and StreamOpen, 7 bytes a transfer");
    auto const opened = Client::blocks(rig.read(side, R::streamIn, 5));
    check(opened && opened->size() == 1
            && std::holds_alternative<H::StreamOpened>(opened->front().body)
            && std::get<H::StreamOpened>(opened->front().body).session == session,
          "StreamOpened for the session");
    checkEq(rig.channels.counts().opened, 1U, "one USB client");

    check(R::request(Ids::Request::close), "the host's close");
    rig.steps(side, 5);
    checkEq(rig.channels.counts().endedByHost, 1U, "ended by the host");
    check(!rig.channels.open(), "no slot held");
    std::size_t freeControl{};
    for(std::size_t i = 0; i != Core::slots; ++i) { freeControl += rig.control.free(i) ? 1U : 0U; }
    checkEq(freeControl,
            Core::slots,
            "every control slot is free again: the session is given back");
}

template<typename Fake>
void hostWritesFirst() {
    testCase(
      "a host that writes its preamble and Hello right behind the open, before the probe's "
      "preamble came "
      "(the printer does; on the board the first session's Hello was lost): answered, session "
      "after session");
    using Core = Probe<SimPlatform>;
    SimPlatform                  platform{};
    Core                         probe{platform};
    RealProbe<Core>              side{probe};
    Rig<Fake, Core::slots, 2048> rig;
    using R = decltype(rig);

    for(std::uint32_t round = 0; round != 3; ++round) {
        check(R::begin(), "SET_INTERFACE on both, then the open");
        Client client{};
        auto   request = preamble();
        append(request, client.request(H::Hello{.client = "early"}));
        // the host's transfers go in before the channels' next pass: no step in front of the first one
        auto const first
          = R::Host::bulkOut(Ids::controlEndpoint, std::span<std::byte const>{request});
        auto const rest = std::span<std::byte const>{request}.subspan(first);
        check(rest.empty() || rig.write(side, Ids::controlEndpoint, rest, 64),
              "the host's preamble and Hello taken");
        auto const got = rig.read(side, R::controlIn, 20);
        auto const p   = preamble();
        bool const preambleFirst
          = got.size() >= p.size() && std::equal(p.begin(), p.end(), got.begin());
        check(preambleFirst, "the probe's preamble first");
        auto const welcome = preambleFirst
                             ? Client::answer(std::span<std::byte const>{got}.subspan(p.size()))
                             : std::nullopt;
        check(welcome && welcome->tag == client.tag() && welcome->result
                && std::holds_alternative<H::Welcome>(*welcome->result),
              "and the Welcome behind it");
        check(R::request(Ids::Request::close), "the host's close");
        rig.steps(side, 5);
    }
}

template<typename Fake>
void framesAcrossPackets() {
    testCase(
      "128 bytes at once end their transfer with a zero-length packet; 1000 bytes in one transfer "
      "of 16 packets come back whole and in order, in transfers that end short");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    check(R::begin(), "begun");
    rig.steps(side, 2);
    // two whole packets the probe has for the host at once, and nothing behind them: the host learns that the
    // transfer is over from a zero-length packet
    auto const whole = pattern(128, 5);
    append(side.echo.out[scriptSlots - 1], whole);
    Bytes echoed;
    bool  zeroLength{};
    for(int i = 0; i != 5; ++i) {
        rig.step(side);
        for(auto r = R::Host::bulkIn(R::controlIn); !r.data1.empty();
            r      = R::Host::bulkIn(R::controlIn))
        {
            append(echoed, r.data);
            zeroLength = r.endedShort && r.data.size() % 64 == 0;
        }
    }
    check(echoed == whole && zeroLength, "come back in a transfer that a zero-length packet ends");
    auto const  data = pattern(1000, 3);
    Bytes       back;
    std::size_t sent{};
    bool        endedShort{true};
    for(int i = 0; i != 400 && back.size() != data.size(); ++i) {
        sent += R::Host::bulkOut(Ids::controlEndpoint, std::span{data}.subspan(sent));
        rig.step(side);
        for(auto r = R::Host::bulkIn(R::controlIn); !r.data.empty();
            r      = R::Host::bulkIn(R::controlIn))
        {
            append(back, r.data);
            endedShort = r.endedShort;
        }
    }
    checkEq(sent, data.size(), "the device takes all of it, held back while the echo has no room");
    check(back == data, "and it comes back whole and in order");
    check(endedShort, "the last transfer ends with a short packet: the host's read returns");
    checkEq(side.echo.opens[scriptSlots - 1], 1, "the session took the top slot");
}

template<typename Fake>
void fullStream() {
    testCase("a stream the host does not read holds up no answer");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    check(R::begin(), "begun");
    side.flood.on = true;
    rig.steps(side, 5);
    check(R::Stream::writeAvailable() == 0, "the stream's ring is full: the host reads none of it");
    for(unsigned k = 0; k != 50; ++k) {
        auto const ask = pattern(10 + k, k);
        if(!rig.write(side, Ids::controlEndpoint, ask, 64, 5)) {
            check(false, "the control interface takes a request");
            return;
        }
        if(rig.read(side, R::controlIn, 2) != ask) {
            check(false, "its answer comes");
            return;
        }
    }
    check(true, "50 answers while the stream stood full");
    auto const got     = rig.read(side, R::streamIn, 3);
    bool       inOrder = got.size() > 4096;
    for(std::size_t i = 0; inOrder && i != got.size(); ++i) { inOrder = got[i] == floodByte(i); }
    check(inOrder, "the stream, read at last, is whole and in order");
}

template<typename Fake>
void unplugMidFrame() {
    testCase("the cable out in the middle of a frame, and in again: the next session begins clean");
    using Core = Probe<SimPlatform>;
    SimPlatform                  platform{};
    Core                         probe{platform};
    RealProbe<Core>              side{probe};
    Rig<Fake, Core::slots, 2048> rig;
    using R = decltype(rig);
    check(R::begin(), "begun");
    check(rig.read(side, R::controlIn, 3) == preamble(), "the preamble");
    Client client{};
    auto   request = preamble();
    append(request, client.request(H::Hello{.client = "half"}));
    auto const half = std::span<std::byte const>{request}.first(Preamble::size + 6);
    check(rig.write(side, Ids::controlEndpoint, half, 64), "the preamble and half a frame");
    Fake::hostSuspend();   // the cable out: the bus goes quiet
    R::Host::pump();
    rig.steps(side, 3);
    checkEq(rig.channels.counts().endedByHost, 1U, "the suspend ends the session");
    check(!rig.channels.open(), "and its slots");

    R::Host::plugIn();   // in again: a reset, an enumeration
    check(R::Host::enumerate(), "enumerated again");
    rig.steps(side, 3);
    checkEq(rig.channels.counts().opened, 1U, "no session without an open");
    check(R::begin(), "a new session");
    check(rig.read(side, R::controlIn, 3) == preamble(),
          "a fresh preamble, nothing of the session before");
    auto again = preamble();
    append(again, client.request(H::Hello{.client = "whole"}));
    check(rig.write(side, Ids::controlEndpoint, again, 64), "a whole Hello");
    auto const welcome = Client::answer(rig.read(side, R::controlIn, 5));
    check(welcome && welcome->tag == client.tag() && welcome->result
            && std::holds_alternative<H::Welcome>(*welcome->result),
          "its Welcome: the half frame of before reached nobody");
}

template<typename Fake>
void reopen() {
    testCase("an open in the middle of a session ends it, and what it left is dropped both ways");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    check(R::begin(), "begun");
    rig.steps(side, 2);
    // more than the ring, the Bridge and the echo hold together: some of it is still on its way to the ring when the
    // host begins anew, and the old session goes on moving it until the open is seen
    auto const old = pattern(2400, 1);
    check(!rig.write(side, Ids::controlEndpoint, old, 64, 40),
          "2400 bytes the host does not read back: held back");
    auto const waiting = R::Control::sendDiagnostics();
    check(waiting.queuedBytes + waiting.heldBytes != 0 || waiting.armed,
          "the echo waits for the host");
    check(
      R::Host::controlOut(
        R::Host::makeSetup(toInterface, Setup::Request::setInterface, 0, Ids::streamInterface, 0))
          .ok()
        && R::Host::controlOut(R::Host::makeSetup(toInterface,
                                                  Setup::Request::setInterface,
                                                  0,
                                                  Ids::controlInterface,
                                                  0))
             .ok(),
      "the next session's SET_INTERFACEs");
    rig.steps(side, 3);
    check(R::Control::sendDiagnostics().queuedBytes != 0,
          "the session before refilled the ring meanwhile");
    check(R::request(Ids::Request::open), "then its open");
    rig.steps(side, 3);
    checkEq(rig.channels.counts().endedByHost, 1U, "the session before ended");
    checkEq(rig.channels.counts().opened, 2U, "and the next began");
    checkEq(held(rig.control), 1U, "one control slot held: the session before gave its own back");
    checkEq(held(rig.stream), 1U, "and its stream slot");
    auto const fresh = pattern(20, 2);
    check(rig.write(side, Ids::controlEndpoint, fresh, 64), "20 new bytes");
    check(rig.read(side, R::controlIn, 3) == fresh, "only they come back");
}

// A session that ends with its OUT queue full (the host wrote more than the probe took) leaves that endpoint paused;
// the next host writes right behind its open (UsbLink). The re-arm is the reading side's, done every turn (frames
// pass between the host's control transfers): the first write is taken at once. Mutation: the channels servicing the
// queues only in a session (the write NAKed until the session's first pass arms it - on an RP2350 that arm meets the
// host's write and loses it).
template<typename Fake>
void fullQueueAcrossSessions() {
    testCase(
      "a session that ended with its OUT queue full: the next session's first write is taken at "
      "once");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    check(R::begin(), "begun");
    rig.steps(side, 2);
    check(!rig.write(side, Ids::controlEndpoint, pattern(2400, 3), 64, 40),
          "2400 bytes the host does not read back: held back");
    check(R::request(Ids::Request::close), "the host's close");
    rig.steps(side, 3);
    check(
      R::Host::controlOut(
        R::Host::makeSetup(toInterface, Setup::Request::setInterface, 0, Ids::streamInterface, 0))
          .ok()
        && R::Host::controlOut(R::Host::makeSetup(toInterface,
                                                  Setup::Request::setInterface,
                                                  0,
                                                  Ids::controlInterface,
                                                  0))
             .ok(),
      "the next session's SET_INTERFACEs");
    rig.steps(side, 1);
    check(R::request(Ids::Request::open), "its open");
    auto const fresh = pattern(20, 4);
    checkEq(R::Host::bulkOut(Ids::controlEndpoint, fresh),
            fresh.size(),
            "its first write, before any pass: taken");
    check(rig.read(side, R::controlIn, 5) == fresh, "and only it comes back");
}

template<typename Fake>
void noSlot() {
    testCase(
      "no slot free: the session is refused after openWait, both interfaces halted; a free slot "
      "takes the next");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    // two network clients hold both control slots
    for(std::size_t i = 0; i != scriptSlots; ++i) {
        check(rig.control.free(i), "free");
        rig.control.opened(i);
    }
    check(R::begin(), "begun");
    rig.steps(side, 900);
    check(rig.channels.counts().refused == 0 && !R::Host::bulkIn(R::controlIn).stalled,
          "still waiting");
    rig.steps(side, 200);
    checkEq(rig.channels.counts().refused, 1U, "refused after a second");
    check(R::Host::bulkIn(R::controlIn).stalled && R::Host::bulkIn(R::streamIn).stalled,
          "both IN endpoints stall");
    check(Fake::hostOut(Ids::controlEndpoint, pattern(4)) == Fake::Handshake::stall,
          "and the OUT ones");
    rig.control.closed(0);   // a network client leaves
    rig.steps(side, 3);
    check(R::begin(), "the host tries again: SET_INTERFACE clears the halts");
    rig.steps(side, 3);
    check(rig.channels.open(), "the session holds slots");
    check(!rig.control.free(0), "the one the network client left");
    auto const bytes = pattern(30, 9);
    check(rig.write(side, Ids::controlEndpoint, bytes, 64), "and carries bytes");
    check(rig.read(side, R::controlIn, 3) == bytes, "both ways");
}

template<typename Fake>
void probeCloses() {
    testCase(
      "the probe ends the session: what it wrote goes out first, then both interfaces stall");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    check(R::begin(), "begun");
    rig.steps(side, 2);
    auto const last = pattern(150, 4);
    check(rig.write(side, Ids::controlEndpoint, last, 64), "150 bytes for the echo");
    side.echo.endAll = true;
    rig.steps(side, 3);
    checkEq(rig.channels.counts().endedByProbe, 1U, "the probe's close is seen");
    check(rig.read(side, R::controlIn, 3) == last, "its last answer still reaches the host");
    rig.steps(side, 2);
    check(R::Host::bulkIn(R::controlIn).stalled && R::Host::bulkIn(R::streamIn).stalled,
          "then the IN endpoints stall");
    check(Fake::hostOut(Ids::streamEndpoint, pattern(4)) == Fake::Handshake::stall,
          "and the OUT ones");
    checkEq(rig.channels.counts().unread, 0U, "nothing was left unread");

    testCase(
      "the probe ends a session whose host does not read: halted after closeGrace all the same");
    side.echo.endAll = false;
    check(R::begin(), "a new session");
    rig.steps(side, 3);
    check(rig.write(side, Ids::controlEndpoint, last, 64), "150 bytes for the echo, never read");
    side.echo.endAll = true;
    rig.steps(side, 1900);
    check(!R::Host::bulkIn(R::streamIn).stalled, "within closeGrace the endpoints wait");
    rig.steps(side, 200);
    checkEq(rig.channels.counts().unread, 1U, "after it, halted with bytes unread");
    check(R::Host::bulkIn(R::controlIn).stalled, "the host's next read stalls");
}

template<typename Fake>
void hungStream() {
    testCase(
      "the probe ends the stream of a host that reads its answers and not its log: the session "
      "ends after closeGrace, whatever waits");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    check(R::begin(), "begun");
    side.flood.on = true;
    for(int second = 0; second != 60; ++second) {
        rig.step(side, std::chrono::seconds{1});
        check(rig.write(side, Ids::controlEndpoint, pattern(4, 6), 64), "a request");
        rig.steps(side, 2);
        check(rig.read(side, R::controlIn, 2) == pattern(4, 6), "answered");
    }
    check(rig.channels.open(), "a minute without a read of its log: still the session");
    side.flood.ends = true;
    rig.steps(side, 1900);
    check(rig.channels.open(), "within closeGrace its last bytes are waited for");
    rig.steps(side, 200);
    checkEq(rig.channels.counts().endedByProbe, 1U, "after it the session ends");
    check(!rig.channels.open(), "its slots given back");
    rig.steps(side, 2100);
    check(R::Host::bulkIn(R::streamIn).stalled && R::Host::bulkIn(R::controlIn).stalled,
          "its endpoints halted: the host's next read says so");
    side.flood = {};
    check(R::begin(), "a new session");
    rig.steps(side, 3000);
    check(rig.channels.open(), "which waits for nothing of the one before");
}

template<typename Fake>
void silentHost() {
    testCase(
      "a host that stops reading its answers loses the session after `silence`; a slow one "
      "does not");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    check(R::begin(), "begun");
    rig.steps(side, 2);
    // slow: an answer read every 8 seconds
    for(int round = 0; round != 3; ++round) {
        check(rig.write(side, Ids::controlEndpoint, pattern(40, 6), 64), "a request");
        rig.step(side, std::chrono::seconds{8});
        check(rig.read(side, R::controlIn, 2) == pattern(40, 6), "read 8 seconds later");
    }
    checkEq(rig.channels.counts().silent, 0U, "still the session");
    check(rig.write(side, Ids::controlEndpoint, pattern(40, 7), 64),
          "a request whose answer is never read");
    for(int i = 0; i != 9; ++i) { rig.step(side, std::chrono::seconds{1}); }
    checkEq(rig.channels.counts().silent, 0U, "9 seconds: still the session");
    rig.step(side, std::chrono::seconds{2});
    checkEq(rig.channels.counts().silent, 1U, "11 seconds: ended");
    check(!rig.channels.open(), "its slots given back");
    check(R::Host::bulkIn(R::streamIn).stalled, "its endpoints halted");
}

template<typename Fake>
void descriptors() {
    testCase(
      "the device as the printer finds it: its ids, interface 0 vendor class with 0x4B, interface "
      "1 "
      "with 0x6B, 64-byte bulk endpoints, the serial number string the Welcome's serial");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R           = decltype(rig);
    using Type        = Kvasir::USB::DescriptorType;
    auto const device = R::Host::getDescriptor(Type::device, 0, 18);
    check(device.ok() && device.data.size() == 18, "the device descriptor");
    if(device.data.size() != 18) { return; }
    auto const word = [](std::span<std::byte const> d, std::size_t at) {
        return static_cast<std::uint16_t>(std::to_integer<unsigned>(d[at])
                                          | (std::to_integer<unsigned>(d[at + 1]) << 8U));
    };
    // USB 2.0 Table 9-8: idVendor at 8, idProduct at 10, iSerialNumber at 16
    auto const idVendor  = word(device.data, 8);
    auto const idProduct = word(device.data, 10);
    auto const config    = R::Host::getDescriptor(Type::configuration, 0, 255);
    check(config.ok(), "the configuration descriptor");
    // USB 2.0 Tables 9-12 and 9-13: an interface's number at 2, class at 5, protocol at 7; an endpoint's address at
    // 2, attributes at 3, wMaxPacketSize at 4
    std::vector<uc_log::probe::usb::InterfaceSeen> interfaces;
    std::vector<std::array<std::uint16_t, 4>>
      endpoints;   // interface, address, attributes, packet size
    for(std::size_t at = 0; at + 2 <= config.data.size();) {
        auto const length = std::to_integer<std::size_t>(config.data[at]);
        auto const type   = std::to_integer<std::uint8_t>(config.data[at + 1]);
        if(length < 2 || at + length > config.data.size()) { break; }
        auto const d = std::span{config.data}.subspan(at, length);
        if(type == std::to_underlying(Type::interface) && length >= 9) {
            interfaces.push_back({.number         = std::to_integer<std::uint8_t>(d[2]),
                                  .interfaceClass = std::to_integer<std::uint8_t>(d[5]),
                                  .protocol       = std::to_integer<std::uint8_t>(d[7])});
        } else if(type == std::to_underlying(Type::endpoint) && length >= 7 && !interfaces.empty())
        {
            endpoints.push_back({interfaces.back().number,
                                 std::to_integer<std::uint16_t>(d[2]),
                                 std::to_integer<std::uint16_t>(d[3]),
                                 word(d, 4)});
        }
        at += length;
    }
    check(uc_log::probe::usb::isProbe(idVendor, idProduct, interfaces),
          "the printer's search takes it for a Kvasir probe");
    auto const has = [&](std::uint8_t number, std::uint8_t protocol) {
        return std::ranges::any_of(interfaces, [&](auto const& i) {
            return i.number == number && i.interfaceClass == uc_log::probe::usb::vendorClass
                && i.protocol == protocol;
        });
    };
    check(has(Ids::controlInterface, Ids::controlProtocol)
            && has(Ids::streamInterface, Ids::streamProtocol),
          "interface 0 the control channel's, interface 1 the stream's");
    // bmAttributes 2: bulk (USB 2.0 Table 9-13)
    std::vector<std::array<std::uint16_t, 4>> const bulk{
      {Ids::controlInterface,         Ids::controlEndpoint, 2, Ids::packetSize},
      {Ids::controlInterface, 0x80U | Ids::controlEndpoint, 2, Ids::packetSize},
      { Ids::streamInterface,          Ids::streamEndpoint, 2, Ids::packetSize},
      { Ids::streamInterface,  0x80U | Ids::streamEndpoint, 2, Ids::packetSize},
      {    Ids::dapInterface,             Ids::dapEndpoint, 2, Ids::packetSize},
      {    Ids::dapInterface,     0x80U | Ids::dapEndpoint, 2, Ids::packetSize}
    };
    check(endpoints == bulk,
          "a bulk pair of 64-byte endpoints each, OUT before IN: 0x01/0x81, 0x02/0x82, 0x03/0x83");
    auto const  index  = std::to_integer<std::uint8_t>(device.data[16]);
    auto const  serial = R::Host::getDescriptor(Type::string, index, 255, 0x0409);
    std::string text;
    for(std::size_t i = 2; i + 1 < serial.data.size(); i += 2) {
        text.push_back(static_cast<char>(std::to_integer<unsigned>(serial.data[i])));
    }
    check(serial.ok() && Ids::serialOf(text) == TestSerial::value(),
          "the serial number string is the probe's serial, as the printer reads it back");
    checkEq(TestSerial::value(), 0x0403'0201U ^ 0x0807'0605U, "the chip id's two words folded");
}

// One interface setting as a host's libusb hands it over: what OpenOCD's choice reads of it.
struct InterfaceDescriptor {
    std::uint8_t number{};
    std::uint8_t interfaceClass{};
    std::uint8_t subClass{};
    std::uint8_t protocol{};
    std::uint8_t string{};
    // bEndpointAddress, bmAttributes, wMaxPacketSize, in the descriptors' order
    std::vector<std::array<std::uint16_t, 3>> endpoints{};
};

// What OpenOCD takes of a device: the interface, its packet size and endpoints.
struct OpenOcdChoice {
    std::uint8_t  interface{};
    std::uint16_t packetSize{};
    std::uint8_t  out{};
    std::uint8_t  in{};

    constexpr bool operator==(OpenOcdChoice const&) const = default;
};

// OpenOCD's choice of a CMSIS-DAP v2 interface (master d8e9ca8, src/jtag/drivers/cmsis_dap_usb_bulk.c, the interface
// loop of cmsis_dap_usb_open), ported line for line, with no serial number, VID:PID or interface number configured:
// "CMSIS-DAP" in the product or the interface string, endpoint[0] bulk OUT, endpoint[1] bulk IN, class 0xFF/0/0 or a
// reliably identified interface of class 0 or above 0x12; the first reliably identified one, else the first candidate.
std::optional<OpenOcdChoice>
openocdChoice(std::string const&                              product,
              std::vector<InterfaceDescriptor> const&         interfaces,
              std::function<std::string(std::uint8_t)> const& stringOf) {
    bool const                 contains                 = product.contains("CMSIS-DAP");
    bool const                 deviceIdentifiedReliably = contains;   // no serial, no id configured
    InterfaceDescriptor const* candidate                = nullptr;
    InterfaceDescriptor const* found                    = nullptr;
    for(auto const& intf : interfaces) {
        bool const inString = intf.string != 0 && stringOf(intf.string).contains("CMSIS-DAP");
        if(!contains && !inString) { continue; }
        if(intf.endpoints.size() < 2) { continue; }
        if((intf.endpoints[0][1] & 3U) != 2 || (intf.endpoints[0][0] & 0x80U) != 0) { continue; }
        if((intf.endpoints[1][1] & 3U) != 2 || (intf.endpoints[1][0] & 0x80U) == 0) { continue; }
        bool const reliably = inString || (deviceIdentifiedReliably && interfaces.size() == 1);
        if(intf.interfaceClass != 0xFF || intf.subClass != 0 || intf.protocol != 0) {
            if(!(reliably && (intf.interfaceClass == 0 || intf.interfaceClass > 0x12))) {
                continue;
            }
        }
        if(reliably) {
            found = &intf;
            break;
        }
        if(candidate == nullptr && deviceIdentifiedReliably) { candidate = &intf; }
    }
    if(found == nullptr) { found = candidate; }
    if(found == nullptr) { return std::nullopt; }
    return OpenOcdChoice{.interface  = found->number,
                         .packetSize = found->endpoints[0][2],
                         .out        = static_cast<std::uint8_t>(found->endpoints[0][0]),
                         .in         = static_cast<std::uint8_t>(found->endpoints[1][0])};
}

template<typename Fake>
void openocdFinds() {
    testCase(
      "OpenOCD finds the DAP interface: interface 2, 0x03 / 0x83, 64 bytes - by its string, by the "
      "product string "
      "alone, and not at all without either; the printer's search still takes the device for a "
      "probe");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R             = decltype(rig);
    using Type          = Kvasir::USB::DescriptorType;
    auto const stringOf = [](std::uint8_t index) {
        auto const  d = R::Host::getDescriptor(Type::string, index, 255, 0x0409);
        std::string text;
        for(std::size_t i = 2; i + 1 < d.data.size(); i += 2) {
            text.push_back(static_cast<char>(std::to_integer<unsigned>(d.data[i])));
        }
        return d.ok() ? text : std::string{};
    };
    auto const device = R::Host::getDescriptor(Type::device, 0, 18);
    auto const config = R::Host::getDescriptor(Type::configuration, 0, 255);
    check(device.ok() && device.data.size() == 18 && config.ok(), "the descriptors");
    if(device.data.size() != 18) { return; }
    std::vector<InterfaceDescriptor> interfaces;
    for(std::size_t at = 0; at + 2 <= config.data.size();) {
        auto const length = std::to_integer<std::size_t>(config.data[at]);
        auto const type   = std::to_integer<std::uint8_t>(config.data[at + 1]);
        if(length < 2 || at + length > config.data.size()) { break; }
        auto const d    = std::span{config.data}.subspan(at, length);
        auto const byte = [&](std::size_t i) { return std::to_integer<std::uint8_t>(d[i]); };
        if(type == std::to_underlying(Type::interface) && length >= 9) {
            interfaces.push_back({.number         = byte(2),
                                  .interfaceClass = byte(5),
                                  .subClass       = byte(6),
                                  .protocol       = byte(7),
                                  .string         = byte(8),
                                  .endpoints      = {}});
        } else if(type == std::to_underlying(Type::endpoint) && length >= 7 && !interfaces.empty())
        {
            interfaces.back().endpoints.push_back(
              {byte(2), byte(3), static_cast<std::uint16_t>(byte(4) | (byte(5) << 8U))});
        }
        at += length;
    }
    auto const product = stringOf(std::to_integer<std::uint8_t>(device.data[15]));
    check(product == "Kvasir probe CMSIS-DAP",
          "the product string: OpenOCD's udev rule matches *CMSIS-DAP*");
    check(interfaces.size() == 3 && interfaces[2].string != 0
            && stringOf(interfaces[2].string) == "Kvasir probe CMSIS-DAP"
            && interfaces[0].string == 0 && interfaces[1].string == 0,
          "the DAP interface's own string, none on the probe's two");
    OpenOcdChoice const wanted{.interface  = Ids::dapInterface,
                               .packetSize = Ids::packetSize,
                               .out        = Ids::dapEndpoint,
                               .in         = static_cast<std::uint8_t>(0x80U | Ids::dapEndpoint)};
    check(openocdChoice(product, interfaces, stringOf) == wanted, "OpenOCD takes interface 2");
    check(openocdChoice("Kvasir probe", interfaces, stringOf) == wanted,
          "by the interface's string alone too");
    check(openocdChoice(product, interfaces, [](std::uint8_t) { return std::string{}; }) == wanted,
          "and by the product string alone: interfaces 0 and 1 are not class 0xFF/0/0");
    check(!openocdChoice("Kvasir probe", interfaces, [](std::uint8_t) { return std::string{}; })
             .has_value(),
          "neither: no interface (the oracle finds nothing it should not)");
    std::vector<uc_log::probe::usb::InterfaceSeen> seen;
    seen.reserve(interfaces.size());
    for(auto const& i : interfaces) {
        seen.push_back(
          {.number = i.number, .interfaceClass = i.interfaceClass, .protocol = i.protocol});
    }
    auto const word = [&](std::size_t at) {
        return static_cast<std::uint16_t>(std::to_integer<unsigned>(device.data[at])
                                          | (std::to_integer<unsigned>(device.data[at + 1]) << 8U));
    };
    check(uc_log::probe::usb::isProbe(word(8), word(10), seen), "isProbe: still a Kvasir probe");
    checkEq(word(12),
            0x0200U,
            "bcdDevice 2.00: a version Windows has not seen without the DAP interface");
    // MS OS 2.0: WinUSB bound to all three, each its own function subset (WinUsb.hpp; MS OS 2.0 descriptors
    // specification, Table 11: wDescriptorType 0x0002 a function subset header)
    auto const msos
      = R::Host::controlIn(R::Host::makeSetup(vendorFromDevice,
                                              std::uint8_t{0x57},
                                              0,
                                              Kvasir::USB::WinUsb::MsOs20::descriptorIndex,
                                              1024));
    std::vector<std::uint8_t> subsets;
    for(std::size_t at = 10; at + 4 <= msos.data.size();) {
        auto const length = std::to_integer<std::size_t>(msos.data[at])
                          | (std::to_integer<std::size_t>(msos.data[at + 1]) << 8U);
        auto const kind   = std::to_integer<unsigned>(msos.data[at + 2])
                          | (std::to_integer<unsigned>(msos.data[at + 3]) << 8U);
        if(length < 4) { break; }
        if(kind == 0x0002) {   // function subset header: bFirstInterface at 4
            subsets.push_back(std::to_integer<std::uint8_t>(msos.data[at + 4]));
            at += 8;   // the header only: its features follow
            continue;
        }
        at += length;
    }
    check(msos.ok() && (subsets == std::vector<std::uint8_t>{0, 1, 2}),
          "WinUSB for interfaces 0, 1 and 2");
}

// ---- CMSIS-DAP on interface 2 (CMSIS-DAP 2.1.2, ~/datasheeds/other/CMSIS-DAP.md: DAP_Info 0x00, DAP_Connect 0x02,
// DAP_Transfer 0x05, DAP_TransferBlock 0x06, DAP_SWJ_Sequence 0x12) -----------------------------------------------
Bytes dapBytes(std::initializer_list<unsigned> values) {
    Bytes b;
    for(auto const v : values) { b.push_back(static_cast<std::byte>(v)); }
    return b;
}

// DAP_SWJ_Sequence of `bits` bits
Bytes swjSequence(unsigned                        bits,
                  std::initializer_list<unsigned> data) {
    Bytes b = dapBytes({0x12, bits & 0xFFU});
    append(b, dapBytes(data));
    return b;
}

// the RP2350's way out of dormant (IHI 0031H B5.3.4: line high >= 8, the selection alert, the SWD activation code),
// then a line reset and idle - OpenOCD's swd_seq_jtag_to_dormant and swd_seq_dormant_to_swd (src/jtag/swd.h)
Bytes const toDormant = swjSequence(40, {0xff, 0x75, 0x77, 0x77, 0x67});
Bytes const toSwd = swjSequence(224, {0xff, 0x92, 0xf3, 0x09, 0x62, 0x95, 0x2d, 0x85, 0x86, 0xe9,
                                      0xaf, 0xdd, 0xe3, 0xa2, 0x0e, 0xbc, 0x19, 0xa0, 0xf1, 0xff,
                                      0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00});
constexpr std::uint32_t simDpidr = 0x4C01'3477;   // SimTarget's DPIDR (dap_test.cpp)

Bytes dpidrLe() {
    return dapBytes(
      {simDpidr & 0xFFU, (simDpidr >> 8U) & 0xFFU, (simDpidr >> 16U) & 0xFFU, simDpidr >> 24U});
}

/// The DAP interface's IN transfers as OpenOCD reads them: one of at most 64 bytes at a time; a zero-length packet
/// would come back as an empty transfer that ended short.
template<typename R,
         typename Side>
std::vector<typename R::Host::BulkResult> dapResponses(R&          rig,
                                                       Side&       side,
                                                       std::size_t n,
                                                       int         passes = 50) {
    std::vector<typename R::Host::BulkResult> got;
    for(int i = 0; i != passes && got.size() != n; ++i) {
        for(auto r = R::Host::bulkIn(Ids::dapEndpoint, Ids::packetSize);
            !r.data.empty() || r.endedShort;
            r = R::Host::bulkIn(Ids::dapEndpoint, Ids::packetSize))
        {
            got.push_back(std::move(r));
        }
        rig.step(side);
    }
    return got;
}

template<typename R,
         typename Side>
Bytes dapAsk(R&           rig,
             Side&        side,
             Bytes const& command) {
    check(R::Host::bulkOut(Ids::dapEndpoint, command) == command.size(), "the command taken");
    auto const got = dapResponses(rig, side, 1);
    check(got.size() == 1, "one response transfer");
    return got.empty() ? Bytes{} : got.front().data;
}

template<typename Fake>
void dapOverUsb() {
    testCase(
      "CMSIS-DAP over interface 2 with the real Probe: OpenOCD's init, a 64-byte command and a "
      "64-byte response with "
      "no zero-length packet, 4 commands in flight, a printer's session on interface 0 beside it, "
      "a bus reset ends it");
    using Core = Probe<SimPlatform>;
    SimPlatform                  platform{};
    Core                         probe{platform};
    RealProbe<Core>              side{probe};
    Rig<Fake, Core::slots, 2048> rig;
    using R = decltype(rig);
    rig.steps(side, 3);
    check(!rig.channels.dapOpen(), "no DAP channel before the host says something");
    // OpenOCD's cmsis_dap_open / cmsis_dap_init order (cmsis_dap.c), each an OUT transfer of its own
    auto const caps = dapAsk(rig, side, dapBytes({0x00, 0xF0}));
    check(caps.size() >= 3 && caps[0] == std::byte{0x00}
            && (std::to_integer<unsigned>(caps[2]) & 1U) != 0,
          "Info capabilities: SWD");
    check(rig.channels.dapOpen() && rig.channels.counts().dapOpened == 1,
          "the DAP channel opened on its bytes");
    check(dapAsk(rig, side, dapBytes({0x00, 0xFF})) == dapBytes({0x00, 0x02, 0x40, 0x00}),
          "Info packet size 64");
    check(dapAsk(rig, side, dapBytes({0x00, 0xFE})) == dapBytes({0x00, 0x01, 0x04}),
          "Info packet count 4");
    check(dapAsk(rig, side, dapBytes({0x02, 0x01})) == dapBytes({0x02, 0x01}), "Connect SWD");
    check(dapAsk(rig, side, dapBytes({0x04, 0x00, 0x40, 0x00, 0x00, 0x00}))
            == dapBytes({0x04, 0x00}),
          "TransferConfigure (0, 64, 0)");
    check(dapAsk(rig, side, dapBytes({0x11, 0x00, 0x09, 0x3D, 0x00})) == dapBytes({0x11, 0x00}),
          "SWJ_Clock 4 MHz");
    check(dapAsk(rig, side, toDormant) == dapBytes({0x12, 0x00})
            && dapAsk(rig, side, toSwd) == dapBytes({0x12, 0x00}),
          "the line out of dormant");
    // a 64-byte command: DAP_Transfer of 12 SELECT writes and a DPIDR read (3 + 12 * 5 + 1), no ZLP behind it
    Bytes sixtyFour = dapBytes({0x05, 0x00, 13});
    for(int i = 0; i != 12; ++i) { append(sixtyFour, dapBytes({0x08, 0, 0, 0, 0})); }
    append(sixtyFour, dapBytes({0x02}));
    checkEq(sixtyFour.size(), std::size_t{64}, "the command is one full packet");
    auto expected = dapBytes({0x05, 13, 0x01});
    append(expected, dpidrLe());
    // after a line reset the first access is a DPIDR read (IHI 0031H B4.3.3), as OpenOCD's connect makes it
    auto first = dapBytes({0x05, 0x01, 0x01});
    append(first, dpidrLe());
    check(dapAsk(rig, side, dapBytes({0x05, 0x00, 0x01, 0x02})) == first, "the DPIDR");
    check(dapAsk(rig, side, sixtyFour) == expected, "13 transfers, OK, the DPIDR");
    // a 64-byte response: DAP_TransferBlock of 15 DPIDR reads (4 + 15 * 4), then the next answer straight behind it
    check(R::Host::bulkOut(Ids::dapEndpoint, dapBytes({0x06, 0x00, 15, 0x00, 0x02})) == 5
            && R::Host::bulkOut(Ids::dapEndpoint, dapBytes({0x00, 0xFE})) == 2,
          "a block read and an Info in flight");
    auto const two   = dapResponses(rig, side, 2);
    Bytes      block = dapBytes({0x06, 15, 0x00, 0x01});
    for(int i = 0; i != 15; ++i) { append(block, dpidrLe()); }
    check(two.size() == 2 && two[0].data == block && !two[0].endedShort,
          "the 64-byte response: one full packet");
    check(two.size() == 2 && two[1].data == dapBytes({0x00, 0x01, 0x04}),
          "and the next transfer is the next response, no zero-length packet between");
    // the printer's session on interface 0, its preamble and Hello, while 4 DAP commands are in flight
    check(R::begin(), "a session on the probe's interfaces");
    auto const greeting = rig.read(side, R::controlIn, 5);
    check(greeting == preamble(), "its preamble");
    std::vector<Bytes> const four{dapBytes({0x05, 0x00, 0x01, 0x02}),
                                  dapBytes({0x00, 0xFF}),
                                  dapBytes({0x05, 0x00, 0x01, 0x06}),   // CTRL/STAT read
                                  dapBytes({0x00, 0xFE})};
    for(auto const& c : four) {
        check(R::Host::bulkOut(Ids::dapEndpoint, c) == c.size(), "a pipelined command taken");
    }
    Client client{};
    auto   request = preamble();
    append(request, client.request(H::Hello{.client = "beside a debugger"}));
    check(rig.write(side, Ids::controlEndpoint, request, 64), "the session's Hello");
    auto const answers = dapResponses(rig, side, 4);
    auto       id      = dapBytes({0x05, 0x01, 0x01});
    append(id, dpidrLe());
    check(answers.size() == 4 && answers[0].data == id
            && answers[1].data == dapBytes({0x00, 0x02, 0x40, 0x00}) && answers[2].data.size() == 7
            && answers[2].data[0] == std::byte{0x05} && answers[2].data[1] == std::byte{0x01}
            && answers[2].data[2] == std::byte{0x01}
            && answers[3].data == dapBytes({0x00, 0x01, 0x04}),
          "4 responses, in order, each its own transfer");
    auto const welcome = Client::answer(rig.read(side, R::controlIn, 5));
    check(welcome && welcome->tag == client.tag() && welcome->result
            && std::holds_alternative<H::Welcome>(*welcome->result),
          "the session's Welcome beside them");
    check(R::request(Ids::Request::close), "the session's close");
    rig.steps(side, 5);
    checkEq(rig.channels.counts().endedByHost, 1U, "the session ended");
    check(rig.channels.dapOpen()
            && dapAsk(rig, side, dapBytes({0x00, 0xFF})) == dapBytes({0x00, 0x02, 0x40, 0x00}),
          "the DAP channel lives on");
    check(!R::Host::bulkIn(Ids::dapEndpoint).stalled, "never halted");
    R::Host::busReset();
    rig.steps(side, 3);
    check(!rig.channels.dapOpen() && rig.channels.counts().dapEnded == 1,
          "a bus reset ends the DAP channel");
    std::size_t freeControl{};
    for(std::size_t i = 0; i != Core::slots; ++i) { freeControl += rig.control.free(i) ? 1U : 0U; }
    checkEq(freeControl, Core::slots, "its slot is given back");
    check(R::Host::enumerate(), "enumerated again");
    check(dapAsk(rig, side, dapBytes({0x00, 0xFF})) == dapBytes({0x00, 0x02, 0x40, 0x00})
            && rig.channels.counts().dapOpened == 2,
          "a debugger after it opens a new one");
}

template<typename Fake>
void servingClient() {
    testCase(
      "a client served over USB, which a silent network must not restart the probe under: a "
      "session "
      "as long as its host is heard, a debugger until dapServed behind its last bytes");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R      = decltype(rig);
    using Served = typename R::Channels;
    rig.steps(side, 2);
    check(!rig.channels.serving(Clock::now()), "nobody there");
    check(R::begin(), "a session begun");
    rig.steps(side, 2);
    check(rig.channels.open() && rig.channels.serving(Clock::now()), "a session: served");
    for(int i = 0; i != 60; ++i) { rig.step(side, std::chrono::seconds{10}); }
    check(rig.channels.serving(Clock::now()), "ten minutes later: served");
    rig.alive = false;
    rig.step(side, Served::unheardFor + std::chrono::seconds{1});
    rig.steps(side, 2);
    check(!rig.channels.open() && !rig.channels.serving(Clock::now()),
          "its host gone without a word: not served any more");

    side.echo.room = 0;   // no answer: an echo is no response
    check(R::Host::bulkOut(Ids::dapEndpoint, dapBytes({0x00, 0xFF})) == 2, "a debugger's command");
    rig.steps(side, 2);
    check(rig.channels.dapOpen() && rig.channels.serving(Clock::now()), "a debugger: served");
    rig.step(side, std::chrono::minutes{50});
    check(rig.channels.serving(Clock::now()), "50 minutes at a breakpoint: served");
    check(R::Host::bulkOut(Ids::dapEndpoint, dapBytes({0x00, 0xFF})) == 2, "it goes on");
    rig.steps(side, 2);
    rig.step(side, std::chrono::minutes{50});
    check(rig.channels.serving(Clock::now()), "served from its last bytes on");
    rig.step(side, std::chrono::minutes{11});
    check(rig.channels.dapOpen() && !rig.channels.serving(Clock::now()),
          "silent for longer than dapServed: its channel is kept, but it counts no more");
}

template<typename Fake>
void sessionEnds() {
    testCase("a bus reset and a SET_CONFIGURATION end the session, and give its slots back");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    check(R::begin(), "begun");
    rig.steps(side, 3);
    check(rig.channels.open(), "a session");
    R::Host::busReset();
    rig.steps(side, 3);
    checkEq(rig.channels.counts().endedByHost, 1U, "a bus reset ends it");
    check(!rig.channels.open() && held(rig.control) == 0 && held(rig.stream) == 0,
          "its slots are free");
    check(R::Host::enumerate() && R::begin(), "enumerated again, a new session");
    rig.steps(side, 3);
    check(rig.channels.open(), "it holds slots");
    check(R::Host::setConfiguration(1).ok(), "SET_CONFIGURATION, the same one");
    rig.steps(side, 3);
    checkEq(rig.channels.counts().endedByHost, 2U, "ends it too");
    check(!rig.channels.open() && held(rig.control) == 0 && held(rig.stream) == 0,
          "its slots are free");
}

template<typename Fake>
void fullTransfer() {
    testCase(
      "a host whose transfer ended full has every answer: the zero-length packet behind it is no "
      "answer left unread");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    check(R::begin(), "begun");
    rig.steps(side, 2);
    append(side.echo.out[scriptSlots - 1], pattern(128, 21));
    rig.steps(side, 3);
    auto const got = R::Host::bulkIn(R::controlIn, 128);
    check(got.data == pattern(128, 21) && !got.endedShort,
          "the host's transfer of 128 bytes ends full");
    auto const waiting = R::Control::sendDiagnostics();
    check(waiting.armed && waiting.armedBytes == 0 && waiting.queuedBytes == 0,
          "a zero-length packet stays with the controller");
    for(int i = 0; i != 12; ++i) { rig.step(side, std::chrono::seconds{1}); }
    check(rig.channels.counts().silent == 0 && rig.channels.open(),
          "12 s later: still the session");
}

template<typename Fake>
void unheardHost() {
    testCase(
      "a host that says nothing for aliveLost: gone, the session ends; one that says alive keeps "
      "it");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R   = decltype(rig);
    rig.alive = false;
    check(R::begin(), "begun");
    rig.steps(side, 2);
    for(int i = 0; i != 9; ++i) { rig.step(side, std::chrono::seconds{1}); }
    checkEq(rig.channels.counts().unheard, 0U, "9 s without a word: still the session");
    rig.step(side, std::chrono::seconds{2});
    checkEq(rig.channels.counts().unheard, 1U, "11 s: ended");
    rig.steps(side, 2);
    check(!rig.channels.open() && held(rig.control) == 0 && held(rig.stream) == 0,
          "its slots given back");
    check(R::Host::bulkIn(R::controlIn).stalled, "its endpoints halted");
    rig.alive = true;
    check(R::begin(), "a host that is there");
    for(int i = 0; i != 30; ++i) { rig.step(side, std::chrono::seconds{1}); }
    check(rig.channels.counts().unheard == 1 && rig.channels.open(),
          "30 s later: still its session");
}

template<typename Fake>
void openInsideAPass() {
    testCase("an open that lands as a pass begins: nothing of the session before reaches the next");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    check(R::begin(), "begun");
    rig.steps(side, 2);
    // the old session's answer in the Bridge, on its way to the endpoint
    append(side.echo.out[scriptSlots - 1], pattern(40, 31));
    side.serve(rig.control, rig.stream);
    R::Racy::pending = [] { check(R::request(Ids::Request::open), "the next session's open"); };
    rig.channels.service(Tick{Clock::now()});
    check(!R::Racy::pending, "it came in the pass");
    rig.steps(side, 3);
    checkEq(rig.channels.counts().opened, 2U, "the next session began");
    check(rig.read(side, R::controlIn, 3).empty(), "with nothing of the one before");
    auto const fresh = pattern(20, 32);
    check(rig.write(side, Ids::controlEndpoint, fresh, 64)
            && rig.read(side, R::controlIn, 3) == fresh,
          "and carries its own bytes");
}

template<typename Fake>
void openBeforeAHalt() {
    testCase("an open that lands just before a refusal's halt: the next session is not halted");
    Script                      side{};
    Rig<Fake, scriptSlots, 256> rig;
    using R = decltype(rig);
    for(std::size_t i = 0; i != scriptSlots; ++i) { rig.control.opened(i); }
    check(R::begin(), "begun, no slot free");
    rig.steps(side, 990);
    R::Racy::pending = [] { check(R::begin(), "the host begins anew"); };
    for(int i = 0; i != 30 && rig.channels.counts().refused == 0; ++i) { rig.step(side); }
    checkEq(rig.channels.counts().refused, 1U, "the first session is refused");
    check(!R::Racy::pending, "the next one's open came just before its halt");
    check(!R::Host::bulkIn(R::controlIn).stalled && !R::Host::bulkIn(R::streamIn).stalled,
          "the next session's endpoints are not halted");
}

// A probe that nobody reaches but over USB, as one without a network chip is: a target's log, its core held in a reset
// and let go again, all told on that one session.
template<typename Fake>
void resetOverUsb() {
    testCase("no network served: the log, a reset that lasts and its end come over USB alone");
    namespace Rtt = uc_log::host_rtt::Block;
    using Core    = Probe<SimPlatform>;
    SimPlatform                  platform{};
    Core                         probe{platform};
    RealProbe<Core>              side{probe};
    Rig<Fake, Core::slots, 2048> rig;
    using R = decltype(rig);

    // the target's block: one up ring, the epoch of its boot beside it
    constexpr std::uint32_t epoch  = SimPlatform::ramBase + 0x0100;
    constexpr std::uint32_t block  = SimPlatform::ramBase + 0x1000;
    constexpr std::uint32_t buffer = SimPlatform::ramBase + 0x2000;
    auto&                   ram    = platform.ram;
    for(std::uint32_t i = 0; i != 16; ++i) {
        ram.writeByte(block + i, static_cast<std::uint8_t>(i < Rtt::id.size() ? Rtt::id[i] : '\0'));
    }
    ram.setWord(epoch, 2);
    ram.setWord(block + Rtt::upCountAt, 1);
    ram.setWord(block + Rtt::downCountAt, 0);
    constexpr auto ring = static_cast<std::uint32_t>(block + Rtt::descriptorAt(0));
    ram.setWord(ring + Rtt::nameField, 0);
    ram.setWord(ring + Rtt::bufferField, buffer);
    ram.setWord(ring + Rtt::sizeField, 256);
    ram.setWord(ring + Rtt::writeOffsetField, 0);
    ram.setWord(ring + Rtt::readOffsetField, 0);
    ram.setWord(ring + Rtt::flagsField, 0);
    auto const log = [&](std::uint32_t until) {
        for(auto at = ram.word(ring + Rtt::writeOffsetField); at != until; ++at) {
            ram.writeByte(buffer + at, static_cast<std::uint8_t>(at));
        }
        ram.setWord(ring + Rtt::writeOffsetField, until);
    };

    Client     client{};
    auto const ask = [&](auto const& body) {
        check(rig.write(side, Ids::controlEndpoint, client.request(body), 64), "a request");
        return Client::answer(rig.read(side, R::controlIn, 5));
    };
    // `time` of the probe's turns, and what they put on the stream
    Bytes      told{};
    auto const run = [&](std::chrono::milliseconds time) {
        for(std::chrono::milliseconds t{}; t != time; t += std::chrono::milliseconds{1}) {
            static_cast<void>(probe.work());
            platform.wait(std::chrono::milliseconds{1});
            append(told, rig.read(side, R::streamIn, 1));
        }
        append(told, rig.read(side, R::streamIn, 5));
    };

    check(R::begin(), "the open");
    static_cast<void>(rig.read(side, R::controlIn, 5));
    check(rig.write(side, Ids::controlEndpoint, preamble(), 64), "the host's preamble");
    auto const welcome = ask(H::Hello{.client = "usb test"});
    check(welcome && welcome->result && std::holds_alternative<H::Welcome>(*welcome->result),
          "the Welcome");
    if(!welcome || !welcome->result) { return; }
    static_cast<void>(rig.read(side, R::streamIn, 5));
    check(rig.write(side,
                    Ids::streamEndpoint,
                    client.openStream(std::get<H::Welcome>(*welcome->result).session),
                    64),
          "the stream");
    H::Attach attach{};
    attach.chip         = uc_log::probe::Chip::rp2350;
    attach.speedCap     = 25'000 * mp_units::si::kilo<mp_units::si::hertz>;
    auto const attached = ask(attach);
    check(attached && attached->result, "attached");
    H::RttOpen open{};
    open.block        = block;
    open.buffers      = 1;
    open.epoch        = epoch;
    open.lossless     = true;
    auto const opened = ask(open);
    check(opened && opened->result && std::holds_alternative<H::RttOpened>(*opened->result),
          "RTT open");

    log(40);
    run(std::chrono::milliseconds{20});
    platform.core0.zeroInReset = true;
    platform.core0.holdInReset();
    run(std::chrono::milliseconds{1500});
    platform.core0.releaseReset();
    log(100);
    run(std::chrono::milliseconds{50});

    auto const blocks = Client::blocks(told);
    check(blocks.has_value(), "whole frames");
    if(!blocks) { return; }
    using uc_log::probe::RttChange;
    std::vector<std::uint8_t> bytes;
    std::vector<RttChange>    changes;
    unsigned                  resets{};
    for(auto const& b : *blocks) {
        if(auto const* const data = std::get_if<H::RttData>(&b.body)) {
            for(auto const byte : data->data) {
                bytes.push_back(std::to_integer<std::uint8_t>(byte));
            }
        } else if(auto const* const event = std::get_if<H::RttEvent>(&b.body)) {
            changes.push_back(event->what);
        } else if(auto const* const target = std::get_if<H::TargetEvent>(&b.body)) {
            if(target->what == uc_log::probe::TargetChange::resetSeen) { ++resets; }
        }
    }
    checkEq(resets, 1U, "one reset told");
    check(changes == std::vector{RttChange::heldInReset, RttChange::resetOver},
          "that it lasts, and that it is over");
    bool inOrder = bytes.size() == 100;
    for(std::size_t i = 0; i != bytes.size(); ++i) { inOrder = inOrder && bytes[i] == i; }
    check(inOrder, "every byte of the log once and in order");
    check(rig.channels.open() && rig.channels.counts().opened == 1U, "in the one session");
}

template<typename Fake>
void run(char const* name) {
    std::printf("== %s\n", name);
    realProbe<Fake>();
    hostWritesFirst<Fake>();
    framesAcrossPackets<Fake>();
    fullStream<Fake>();
    unplugMidFrame<Fake>();
    reopen<Fake>();
    fullQueueAcrossSessions<Fake>();
    noSlot<Fake>();
    probeCloses<Fake>();
    silentHost<Fake>();
    hungStream<Fake>();
    descriptors<Fake>();
    openocdFinds<Fake>();
    dapOverUsb<Fake>();
    sessionEnds<Fake>();
    fullTransfer<Fake>();
    unheardHost<Fake>();
    servingClient<Fake>();
    openInsideAPass<Fake>();
    openBeforeAHalt<Fake>();
    resetOverUsb<Fake>();
    checkEq(Fake::violations, 0, "the device kept to the backend contract throughout");
}
}   // namespace

int main() {
    TestSerial::runtimeInit();
    run<FakeUsb<1, false>>("one packet per endpoint, cancel done on return");
    run<FakeUsb<2, true>>("two IN packets armed, cancel answered later");
    return finish();
}
