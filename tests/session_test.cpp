// uc_log's ClientSession (uc_log/probe/Session.hpp) against the probe (src/kvasir_probe/core/Probe.hpp) on the
// simulated platform, as the printer's client will talk to it: the preambles, Hello, Status, Attach, two requests
// sent before the first answer is read, and the stream with an acknowledgement. The bytes the session writes are the
// ones probe_test encodes by hand.
#include <cstddef>
#include <cstdint>
#include <kvasir_probe/core/Probe.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <mp-units/systems/si.h>
#include <span>
#include <test_harness.hpp>
#include <uc_log/probe/HostWire.hpp>
#include <uc_log/probe/Session.hpp>
#include <variant>
#include <vector>

namespace {

using namespace KvasirProbe;
using Kvasir::Test::test;
using H      = uc_log::probe::HostWire;
using Bytes  = std::vector<std::byte>;
using Inbox  = uc_log::probe::Frame::Inbox<Bytes>;
namespace si = mp_units::si;
using uc_log::probe::ClientSession;
using uc_log::probe::Greeting;

constexpr std::uint32_t ram = SimPlatform::ramBase;

struct Bench {
    SimPlatform        platform{};
    Probe<SimPlatform> probe{platform};
    ClientSession<H>   session{};
    Inbox              control{};
    Inbox              stream{};

    // what the probe has for control slot 0, into the client's inbox
    void fromControl() {
        auto const pending = probe.controlPending(0);
        CHECK_EQ(control.append(pending), pending.size());
        probe.controlSent(0, pending.size());
    }

    void fromStream() {
        auto const pending = probe.streamPending(0);
        CHECK_EQ(stream.append(pending), pending.size());
        probe.streamSent(0, pending.size());
    }

    void toControl(Bytes const& bytes) { CHECK_EQ(probe.controlReceived(0, bytes), bytes.size()); }

    // `request` on slot 0 and its answer; the bytes it sent
    template<typename Request>
    Bytes ask(Request const& request) {
        Bytes      out;
        auto const tag = session.request(out, request);
        CHECK(tag.has_value());
        toControl(out);
        fromControl();
        CHECK(session.template answer<Request>(control, tag.value_or(0)).has_value());
        return out;
    }
};

// what probe_test's Bench::framed writes for the request with this tag
template<typename Request>
Bytes byHand(std::uint32_t  tag,
             Request const& request) {
    Bytes bytes;
    CHECK(Frame::append(bytes, H::Request{.tag = tag, .body = H::Body{request}}));
    return bytes;
}

H::Access readOf(std::uint32_t address,
                 std::uint32_t size) {
    H::Access access{};
    access.ops.push_back(AccessOp{.kind = AccessKind::read, .address = address, .size = size});
    return access;
}

void session() {
    test("ClientSession: the preambles");
    Bench b;
    CHECK(b.probe.controlOpened(0));
    b.fromControl();
    CHECK(ClientSession<H>::greet(b.control) == Greeting::same);
    auto const mine = ClientSession<H>::preamble();
    b.toControl(Bytes{mine.begin(), mine.end()});

    test("Hello, Status, Attach: the bytes probe_test writes, the answers the probe gives");
    CHECK(b.ask(H::Hello{.client = "session"}) == byHand(1, H::Hello{.client = "session"}));
    auto const sessionId = b.session.reply<H::Hello>().session;
    CHECK(b.session.reply<H::Hello>().serial == SimPlatform::serial() && sessionId != 0);
    CHECK(b.ask(H::Status{}) == byHand(2, H::Status{}));
    CHECK(b.session.reply<H::Status>().serial == SimPlatform::serial());
    auto const attach
      = H::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>};
    CHECK(b.ask(attach) == byHand(3, attach));
    CHECK(b.session.reply<H::Attach>().dpidr != 0);

    test("two requests before the first answer is read: answered in order");
    Bytes      both;
    auto const first  = b.session.request(both, readOf(ram, 16));
    auto const second = b.session.request(both, readOf(ram + 16, 8));
    CHECK(first == 4U && second == 5U);
    b.toControl(both);
    b.fromControl();
    CHECK(b.session.answer<H::Access>(b.control, 4).has_value());
    CHECK_EQ(b.session.reply<H::Access>().data.size(), 16U);
    CHECK(b.session.answer<H::Access>(b.control, 5).has_value());
    CHECK_EQ(b.session.reply<H::Access>().data.size(), 8U);
    auto const none = b.session.answer<H::Status>(b.control, 6);
    CHECK(!none && none.error().fault == uc_log::probe::SessionFault::needMore);

    test("the stream: opened for this session, an acknowledgement taken");
    b.probe.streamOpened(0);
    b.fromStream();
    CHECK(ClientSession<H>::greet(b.stream) == Greeting::same);
    Bytes open{mine.begin(), mine.end()};
    CHECK(b.session.openStream(open, sessionId));
    CHECK_EQ(b.probe.streamReceived(0, open), open.size());
    b.fromStream();
    CHECK(b.session.streamOpened(b.stream).has_value());
    Bytes ack;
    CHECK(ClientSession<H>::ack(ack, 0));
    CHECK_EQ(b.probe.streamReceived(0, ack), ack.size());
    CHECK(!b.probe.streamShouldClose(0) && !b.probe.controlShouldClose(0));
}

}   // namespace

int main() {
    session();
    return Kvasir::Test::report();
}
