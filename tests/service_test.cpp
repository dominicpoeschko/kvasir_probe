// The probe's Service (src/kvasir_probe/core/Service.hpp) on the simulated platform: sessions, the attach out of a
// dormant debug port, memory with the reset flag kept for every session, the core, both resets, the raw layer, a
// target that stops answering, the events all of it leaves for the streams, and halting debug held while the target
// is in use (plans/kvasir_probe/DEBUG_ENABLE.md).
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <kvasir/Swd/CortexM.hpp>
#include <kvasir_probe/core/Service.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <memory>
#include <mp-units/systems/si.h>
#include <optional>
#include <set>
#include <span>
#include <string_view>
#include <test_harness.hpp>
#include <utility>
#include <variant>
#include <vector>

namespace {

using namespace KvasirProbe;
namespace Scs = Kvasir::Swd::Scs;
namespace si  = mp_units::si;
using Kvasir::Test::test;

constexpr std::uint32_t ram = SimPlatform::ramBase;
using Name                  = Kvasir::StaticString<Limit::name>;

// the flash writer's own errors as Wire.hpp's flash requests name them
static_assert(failureOf(Kvasir::Swd::Error::flashMismatch) == Failure::flash
                && failureOf(Kvasir::Swd::Error::badArgument) == Failure::badRequest,
              "FlashVerify: Failure::flash, badRequest");

struct Bench {
    SimPlatform          platform{};
    Service<SimPlatform> service{platform};
    W::Answer            answer{};
    std::uint32_t        tag{};

    template<typename Request>
    W::Answer const& ask(std::uint8_t   slot,
                         Request const& request) {
        W::Request const r{.tag = ++tag, .body = W::Body{request}};
        service.handle(slot, r, answer);
        CHECK_EQ(answer.tag, tag);
        return answer;
    }

    /// The reply of kind R, or nullptr when the answer is a refusal or another kind.
    template<typename R,
             typename Request>
    R const* reply(std::uint8_t   slot,
                   Request const& request) {
        auto const& a = ask(slot, request);
        return a.result ? std::get_if<R>(&*a.result) : nullptr;
    }

    template<typename Request>
    std::optional<Refusal> refusal(std::uint8_t   slot,
                                   Request const& request) {
        auto const& a = ask(slot, request);
        return a.result ? std::nullopt : std::optional{a.result.error()};
    }

    /// A session that said hello and attached core `core`.
    std::uint8_t client(char const*  name,
                        std::uint8_t core = 0) {
        auto const opened = service.open();
        CHECK(opened.has_value());
        auto const slot = opened.value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{name}};
        CHECK(reply<W::Welcome>(slot, hello) != nullptr);
        CHECK(
          reply<W::Attached>(
            slot,
            W::Attach{.chip = Chip::rp2350, .core = core, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
        return slot;
    }

    std::vector<Service<SimPlatform>::Event> events() {
        std::vector<Service<SimPlatform>::Event> out;
        service.drainEvents([&](Service<SimPlatform>::Event const& e) { out.push_back(e); });
        return out;
    }

    /// One read through an Access; nullopt when it was refused.
    std::optional<std::vector<std::byte>> read(std::uint8_t  slot,
                                               std::uint32_t address,
                                               std::uint32_t size) {
        W::Access access{};
        access.ops.push_back(AccessOp{.kind = AccessKind::read, .address = address, .size = size});
        auto const* const accessed = reply<W::Accessed>(slot, access);
        if(accessed == nullptr) { return std::nullopt; }
        return std::vector<std::byte>(accessed->data.begin(), accessed->data.end());
    }

    std::optional<std::uint32_t> readWord(std::uint8_t  slot,
                                          std::uint32_t address) {
        auto const bytes = read(slot, address, 4);
        if(!bytes || bytes->size() != 4) { return std::nullopt; }
        std::uint32_t v{};
        for(std::size_t i = 0; i != 4; ++i) {
            v |= std::to_integer<std::uint32_t>((*bytes)[i]) << (8U * i);
        }
        return v;
    }
};

template<typename E>
bool is(Service<SimPlatform>::Event const& event,
        E const&                           expected,
        std::uint16_t                      from) {
    auto const* const body = std::get_if<E>(&event.body);
    return body != nullptr && *body == expected && event.from == from;
}

void sessions() {
    test("sessions: as many as the limit, each its own id");
    Bench                                     b;
    std::array<std::uint8_t, Limit::sessions> slots{};
    for(auto& s : slots) {
        auto const slot = b.service.open();
        CHECK(slot.has_value());
        s = slot.value_or(0);
    }
    CHECK(!b.service.open().has_value());
    CHECK(b.service.idOf(slots[0]) != b.service.idOf(slots[1]));
    CHECK_EQ(b.service.sessionCount(), Limit::sessions);
    b.service.close(slots[1]);
    auto const again = b.service.open();
    CHECK(again == slots[1]);
    CHECK(b.service.idOf(again.value_or(0)) != b.service.idOf(slots[0]));
    CHECK(b.service.slotOf(b.service.idOf(slots[0])) == slots[0]);
    CHECK(!b.service.slotOf(0x7777).has_value());

    test("hello first, and once");
    auto const refused = b.refusal(slots[0], W::Status{});
    CHECK(refused && refused->why == Failure::badRequest);
    W::Hello hello{};
    hello.client              = Name{"first"};
    auto const* const welcome = b.reply<W::Welcome>(slots[0], hello);
    CHECK(welcome != nullptr && welcome->session == b.service.idOf(slots[0])
          && welcome->serial == SimPlatform::serial()
          && std::string_view{welcome->build} == SimPlatform::firstBuild);
    auto const twice = b.refusal(slots[0], hello);
    CHECK(twice && twice->why == Failure::badRequest);
    auto const events = b.events();
    CHECK(events.size() == 1 && events[0].from == b.service.idOf(slots[0])
          && std::holds_alternative<W::SessionEvent>(events[0].body)
          && std::get<W::SessionEvent>(events[0].body).what == SessionChange::joined);
}

void attach() {
    test("attach: the dormant port woken, the target identified");
    Bench      b;
    auto const first = b.service.open().value_or(0);
    W::Hello   hello{};
    hello.client = Name{"a"};
    CHECK(b.reply<W::Welcome>(first, hello) != nullptr);
    auto const before = b.refusal(first, W::CoreStatus{});
    CHECK(before && before->why == Failure::notAttached);
    auto const* const attached = b.reply<W::Attached>(
      first,
      W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>});
    CHECK(attached != nullptr && attached->dpidr == 0x4C01'3477U
          && attached->cpuid == b.platform.core0.cpuid
          && attached->speed == 25'000 * si::kilo<si::hertz>);
    CHECK_EQ(b.platform.target.wakeUps, 1U);
    CHECK(b.platform.target.answering());

    test("attach: a core the chip does not have");
    auto const noCore = b.refusal(
      first,
      W::Attach{.chip = Chip::rp2350, .core = 2, .speedCap = 25'000 * si::kilo<si::hertz>});
    CHECK(noCore && noCore->why == Failure::unsupported);

    test("attach: a second client takes the port as it is, and its own core");
    auto const second = b.client("b", 1);
    CHECK_EQ(b.platform.target.wakeUps, 1U);
    b.platform.core1.cpuid  = 0x1234'5678;
    auto const* const other = b.reply<W::Attached>(
      second,
      W::Attach{.chip = Chip::rp2350, .core = 1, .speedCap = 50'000 * si::kilo<si::hertz>});
    CHECK(other != nullptr && other->cpuid == 0x1234'5678U);
    auto const* const status = b.reply<W::ProbeStatus>(second, W::Status{});
    CHECK(status != nullptr && status->attached && status->sessions == 2
          && status->dpidr == 0x4C01'3477U && status->counters.attaches == 1
          && status->speed == 50'000 * si::kilo<si::hertz>);

    test("attach: nothing on the wires");
    Bench absent;
    absent.platform.target.absent = true;
    auto const slot               = absent.service.open().value_or(0);
    CHECK(absent.reply<W::Welcome>(slot, hello) != nullptr);
    auto const nobody = absent.refusal(
      slot,
      W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>});
    CHECK(nobody && nobody->why == Failure::noAnswer);
    // mutation: no release on a failed bring-up (the pins stay driven towards a board that did not answer)
    CHECK_EQ(absent.platform.releases, 1U);   // the pins let go again: nobody holds the target
    absent.platform.target.absent = false;
    CHECK(absent.reply<W::Attached>(
            slot,
            W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
}

void debugKey() {
    constexpr DebugKey key{0x1111, 0x2222, 0x3333, 0x4444, 0x5555, 0x6666, 0x7777, 0x8888};
    auto const         attachWith = [](std::optional<DebugKey> k) {
        return W::Attach{.chip     = Chip::rp2350,
                         .core     = 0,
                         .speedCap = 25'000 * si::kilo<si::hertz>,
                         .debugKey = k};
    };
    auto const hello = [](Bench& b) {
        auto const slot = b.service.open().value_or(0);
        W::Hello   h{};
        h.client = Name{"keyed"};
        CHECK(b.reply<W::Welcome>(slot, h) != nullptr);
        return slot;
    };

    test("debug key: a locked chip without a key - Failure::locked, not an access fault");
    {
        Bench b;
        b.platform.lock(key);
        auto const slot    = hello(b);
        auto const refused = b.refusal(slot, attachWith(std::nullopt));
        CHECK(refused && refused->why == Failure::locked);
        CHECK_EQ(b.platform.rp.pushed(), 0U);
    }
    test("debug key: another key - still locked, said so");
    {
        Bench b;
        b.platform.lock(key);
        auto const slot    = hello(b);
        auto       wrong   = key;
        wrong[3]           = 0x4445;
        auto const refused = b.refusal(slot, attachWith(wrong));
        CHECK(refused && refused->why == Failure::locked);
        CHECK_EQ(b.platform.rp.pushed(), 128U);   // entered whole, and no match
    }
    test("debug key: its key - entered behind the port's power-up, the core answers");
    {
        Bench b;
        b.platform.lock(key);
        auto const        slot     = hello(b);
        auto const* const attached = b.reply<W::Attached>(slot, attachWith(key));
        CHECK(attached != nullptr && attached->cpuid == b.platform.core0.cpuid);
        CHECK(b.platform.rp.unlocked());
        CHECK(b.readWord(slot, ram).has_value());

        test("debug key: a line reset locks the chip again - entered again at the bring-up");
        W::Reset reset{};
        reset.kind = ResetKind::line;
        reset.low  = Millis{1};
        CHECK(b.reply<W::Done>(slot, reset) != nullptr);
        CHECK(b.platform.rp.unlocked());
        CHECK(b.readWord(slot, ram).has_value());

        test("debug key: a second client without a key takes the open chip as it is");
        auto const        other  = hello(b);
        auto const* const second = b.reply<W::Attached>(other, attachWith(std::nullopt));
        CHECK(second != nullptr);
    }
    test("debug key: a key given to a port already up goes in at once");
    {
        Bench      b;
        auto const first           = b.client("open");   // attached while the chip was not locked
        b.platform.rp.key          = key;
        b.platform.rp.keyInstalled = true;   // locked now: as after a reset the probe did not make
        auto const slot            = hello(b);
        CHECK(b.reply<W::Attached>(slot, attachWith(key)) != nullptr);
        CHECK(b.platform.rp.unlocked() && b.readWord(first, ram).has_value());
    }
    test("debug key: a chip without one takes a key and works on");
    {
        Bench      b;
        auto const slot = hello(b);
        CHECK(b.reply<W::Attached>(slot, attachWith(key)) != nullptr);
        CHECK(b.readWord(slot, ram).has_value());
    }
    test(
      "debug key: another client's wrong key - refused, and the chip stays open for the one that "
      "has it");
    {
        Bench b;
        b.platform.lock(key);
        auto const first = hello(b);
        CHECK(b.reply<W::Attached>(first, attachWith(key)) != nullptr);
        auto const second  = hello(b);
        auto       wrong   = key;
        wrong[0]           = 0x1110;
        auto const refused = b.refusal(second, attachWith(wrong));
        CHECK(refused && refused->why == Failure::locked);
        CHECK(b.platform.rp.unlocked() && b.readWord(first, ram).has_value());

        test("debug key: ... and the key entered at the next bring-up is the one that opened it");
        W::Reset reset{};
        reset.kind = ResetKind::line;
        reset.low  = Millis{1};
        CHECK(b.reply<W::Done>(first, reset) != nullptr);
        CHECK(b.platform.rp.unlocked() && b.readWord(first, ram).has_value());
        CHECK(b.reply<W::Attached>(second, attachWith(std::nullopt)) != nullptr);
    }
    test(
      "debug key: a chip locked again while its port stayed up - the key held entered once more");
    {
        Bench b;
        b.platform.lock(key);
        auto const first = hello(b);
        CHECK(b.reply<W::Attached>(first, attachWith(key)) != nullptr);
        // the entered key gone, the debug port still up: a reset the probe did not make
        b.platform.rp.powerOn();
        CHECK(!b.readWord(first, ram).has_value());
        auto const again = hello(b);
        CHECK(b.reply<W::Attached>(again, attachWith(key)) != nullptr);
        CHECK(b.platform.rp.unlocked() && b.readWord(first, ram).has_value());
        b.platform.rp.powerOn();
        auto const keyless = hello(b);
        CHECK(b.reply<W::Attached>(keyless, attachWith(std::nullopt)) != nullptr);
    }
    test("debug key: an open chip whose core refuses an access - the access fault, not `locked`");
    {
        Bench b;
        // the core in a reset that lasts: its Mem-AP faults, DeviceEn 1
        b.platform.core0.resetAccesses = 1000;
        b.platform.core0.reset();
        auto const slot    = hello(b);
        auto const refused = b.refusal(slot, attachWith(std::nullopt));
        CHECK(refused && refused->why == Failure::accessFault);
        auto const keyed = b.refusal(slot, attachWith(key));
        CHECK(keyed && keyed->why == Failure::accessFault);

        test(
          "debug key: ... and the key of that refused Attach is not held - no bring-up enters it");
        b.platform.core0.resetAccesses = 0;
        b.platform.core0.endReset();
        CHECK(b.reply<W::Attached>(slot, attachWith(std::nullopt)) != nullptr);
        W::Reset reset{};
        reset.kind = ResetKind::line;
        reset.low  = Millis{1};
        CHECK(b.reply<W::Done>(slot, reset) != nullptr);
        CHECK_EQ(b.platform.rp.pushed(), 0U);
        CHECK(b.readWord(slot, ram).has_value());
    }
}

void memory() {
    test("memory: bytes, a word, and the read that sees both, in one request");
    Bench      b;
    auto const s = b.client("a");
    W::Access  access{};
    access.ops.push_back(AccessOp{.kind = AccessKind::write, .address = ram + 0x101, .size = 5});
    access.ops.push_back(
      AccessOp{.kind = AccessKind::writeWord, .address = ram + 0x108, .value = 0xCAFE'F00D});
    access.ops.push_back(AccessOp{.kind = AccessKind::read, .address = ram + 0x100, .size = 12});
    for(unsigned i = 0; i != 5; ++i) { access.data.push_back(static_cast<std::byte>(0xB0U + i)); }
    auto const* const accessed = b.reply<W::Accessed>(s, access);
    CHECK(accessed != nullptr && accessed->data.size() == 12);
    if(accessed != nullptr && accessed->data.size() == 12) {
        CHECK(accessed->data[0] == std::byte{0} && accessed->data[1] == std::byte{0xB0}
              && accessed->data[5] == std::byte{0xB4} && accessed->data[6] == std::byte{0}
              && accessed->data[8] == std::byte{0x0D} && accessed->data[11] == std::byte{0xCA});
    }
    CHECK_EQ(b.platform.ram.word(ram + 0x108), 0xCAFE'F00DU);

    test("memory: a read as long as the limit, across the 1 KiB steps of the address register");
    for(std::uint32_t i = 0; i != Limit::accessBytes + 8; i += 4) {
        b.platform.ram.setWord(ram + 0x3FC + i, 0xA000'0000U + i);
    }
    auto const block = b.read(s, ram + 0x3FE, Limit::accessBytes);
    CHECK(block.has_value() && block->size() == Limit::accessBytes);
    bool same = block.has_value();
    for(std::size_t i = 0; same && i != block->size(); ++i) {
        std::uint32_t const address = 0x3FEU + static_cast<std::uint32_t>(i);
        std::uint32_t const word    = 0xA000'0000U + ((address - 0x3FCU) & ~3U);
        same = (*block)[i] == static_cast<std::byte>((word >> (8U * (address & 3U))) & 0xFFU);
    }
    CHECK(same);

    test("memory: a read's unaligned edges byte by byte, its whole words as words");
    {
        std::vector<unsigned> sizes;
        unsigned              reads    = b.platform.port0.memoryReads;
        b.platform.target.accessTimeOf = [&] {
            auto const& port = b.platform.port0;
            if(port.memoryReads != reads) {
                reads = port.memoryReads;
                sizes.push_back(port.csw & 7U);
            }
            return 0U;
        };
        // 3 bytes up to the word, two words, 2 bytes after them
        auto const edges               = b.read(s, ram + 0x101, 13);
        b.platform.target.accessTimeOf = nullptr;
        CHECK(edges.has_value() && edges->size() == 13);
        CHECK((sizes == std::vector<unsigned>{0, 0, 0, 2, 2, 0, 0}));
    }

    test("memory: what a request may not ask");
    W::Access tooMuch{};
    tooMuch.ops.push_back(AccessOp{.kind = AccessKind::read, .address = ram, .size = 4000});
    tooMuch.ops.push_back(AccessOp{.kind = AccessKind::read, .address = ram, .size = 97});
    auto const over = b.refusal(s, tooMuch);
    CHECK(over && over->why == Failure::badRequest && over->at == 1);
    W::Access noData{};
    noData.ops.push_back(AccessOp{.kind = AccessKind::write, .address = ram, .size = 2});
    noData.data.push_back(std::byte{1});
    auto const under = b.refusal(s, noData);
    CHECK(under && under->why == Failure::badRequest && under->at == 0);

    test("memory: an address nothing answers at");
    W::Access fault{};
    fault.ops.push_back(AccessOp{.kind = AccessKind::read, .address = ram, .size = 4});
    fault.ops.push_back(AccessOp{.kind = AccessKind::read, .address = 0x9000'0000, .size = 4});
    auto const refused = b.refusal(s, fault);
    CHECK(refused && refused->why == Failure::accessFault && refused->at == 1);
    CHECK(b.readWord(s, ram + 0x108) == 0xCAFE'F00DU);   // and the port works on
    CHECK(!b.platform.target.stickyErr);
}

void resetFlag() {
    test("DHCSR's reset flag: once for every session, whoever read the register");
    Bench      b;
    auto const a     = b.client("a");
    auto const other = b.client("b");
    b.events();
    CHECK((b.readWord(a, Scs::dhcsr).value_or(~0U) & Scs::Dhcsr::sResetSt) == 0);
    b.platform.core0.reset();   // somebody's reset
    CHECK((b.readWord(a, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0);
    CHECK((b.readWord(a, Scs::dhcsr).value_or(~0U) & Scs::Dhcsr::sResetSt) == 0);
    // the other session: its state asked first, which reads DHCSR in the target - and takes nothing away
    CHECK(b.reply<CoreState>(other, W::CoreStatus{}) != nullptr);
    CHECK((b.readWord(other, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0);
    CHECK((b.readWord(other, Scs::dhcsr).value_or(~0U) & Scs::Dhcsr::sResetSt) == 0);
    auto const events = b.events();
    CHECK(events.size() == 1 && is(events[0], W::TargetEvent{TargetChange::resetSeen}, 0));

    test(
      "DHCSR's reset flag: a reset of core 1 (its launch by core 0, its own SYSRESETREQ) is not "
      "core 0's");
    {
        Bench      b0;
        auto const zero = b0.client("a");
        auto const one  = b0.client("c", 1);
        b0.events();
        b0.platform.core1.reset();
        // the core-1 session's read takes it (as the probe's own reads of core 1 do: halting debug held there)
        CHECK((b0.readWord(one, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0);
        // a printer on core 0 reads no reset: its boot goes on (it waited for an RTT epoch that never came)
        CHECK((b0.readWord(zero, Scs::dhcsr).value_or(~0U) & Scs::Dhcsr::sResetSt) == 0);
        b0.platform.core0.reset();
        CHECK((b0.readWord(zero, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0);
        CHECK((b0.readWord(one, Scs::dhcsr).value_or(~0U) & Scs::Dhcsr::sResetSt) == 0);
    }

    test("DHCSR inside a longer read, and a part of it");
    b.platform.core0.reset();
    b.platform.ram.setWord(ram, 0);
    auto const around = b.read(a, Scs::dhcsr - 4, 12);   // AIRCR's neighbours: DFSR.., DHCSR, DCRSR
    CHECK(around.has_value() && around->size() == 12);
    if(around && around->size() == 12) {
        CHECK((std::to_integer<unsigned>((*around)[7]) & 2U) != 0);   // bit 25 is bit 1 of byte 3
    }
    b.platform.core0.reset();
    auto const upper = b.read(a, Scs::dhcsr + 2, 2);
    CHECK(upper.has_value() && upper->size() == 2
          && (std::to_integer<unsigned>((*upper)[1]) & 2U) != 0);
    auto const again = b.read(a, Scs::dhcsr + 2, 2);
    CHECK(again.has_value() && (std::to_integer<unsigned>((*again)[1]) & 2U) == 0);

    test("DHCSR inside a longer read: the words behind it are theirs");
    W::Access dcrdr{};
    dcrdr.ops.push_back(
      AccessOp{.kind = AccessKind::writeWord, .address = Scs::dcrdr, .value = 0xA5C3'5A3CU});
    CHECK(b.reply<W::Accessed>(a, dcrdr) != nullptr);
    auto const behind = b.read(a, Scs::dhcsr, 12);   // DHCSR, DCRSR, DCRDR
    CHECK(behind.has_value() && behind->size() == 12);
    if(behind && behind->size() == 12) {
        CHECK((*behind)[8] == std::byte{0x3C} && (*behind)[9] == std::byte{0x5A}
              && (*behind)[10] == std::byte{0xC3} && (*behind)[11] == std::byte{0xA5});
    }
}

// A reset from outside, and then an access of the target's memory that outlasts the transfer behind it, wherever in the
// request it falls: the value of DHCSR must not be lost with it, or the reset is seen by nobody.
void resetFlagAndSlowAccess() {
    test(
      "DHCSR's reset flag: kept where an access outlasts the transfer behind it, in every request");
    using Ask = bool (*)(Bench&, std::uint8_t);
    constexpr std::array<Ask, 4> asks{
      [](Bench& b, std::uint8_t s) { return b.reply<CoreState>(s, W::CoreStatus{}) != nullptr; },
      [](Bench& b, std::uint8_t s) { return b.readWord(s, Scs::dhcsr).has_value(); },
      // a look of a wait
      [](Bench& b, std::uint8_t s) {
          return b.reply<W::Waited>(s,
                                    W::Wait{.address = Scs::dhcsr,
                                            .size    = 4,
                                            .mask    = Scs::Dhcsr::cDebugEn,
                                            .what    = WaitFor::equal,
                                            .value   = Scs::Dhcsr::cDebugEn,
                                            .timeout = Millis{100}})
              != nullptr;
      },
      // a client's list with other words around it
      [](Bench& b, std::uint8_t s) { return b.read(s, Scs::dhcsr - 8U, 16).has_value(); },
    };
    for(std::size_t i = 0; i != asks.size(); ++i) {
        unsigned lost     = 0;
        unsigned invented = 0;
        unsigned late     = 0;
        for(unsigned slow = 0; slow != 16; ++slow) {
            Bench      b;
            auto const s     = b.client("a");
            auto const other = b.client("b");
            CHECK(b.reply<CoreState>(s, W::CoreStatus{}) != nullptr);
            static_cast<void>(b.readWord(other, Scs::dhcsr));
            b.events();
            auto const before = b.service.lateFetches();
            auto const resets = b.service.resetsSeen();
            b.platform.core0.reset();
            unsigned access                = 0;
            b.platform.target.accessTimeOf = [&] { return access++ == slow ? 200U : 0U; };
            CHECK(asks[i](b, s));
            b.platform.target.accessTimeOf = nullptr;
            if(b.service.lateFetches() != before) { ++late; }
            // told once by an event, and the bit shown once to the session that did not ask
            unsigned told = 0;
            for(auto const& e : b.events()) {
                if(is(e, W::TargetEvent{TargetChange::resetSeen}, 0)) { ++told; }
            }
            auto const shown = [&] {
                return (b.readWord(other, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0;
            };
            if(told != 1 || !shown()) { ++lost; }
            if(shown()) { ++invented; }
            CHECK_EQ(b.service.resetsSeen() - resets, 1U);
        }
        std::printf("request %zu: late fetches met %u times\n", i, late);
        CHECK(late != 0);
        CHECK_EQ(lost, 0U);
        CHECK_EQ(invented, 0U);
    }
}

void core() {
    test("the core: halt, registers, go");
    Bench       b;
    auto const  s     = b.client("a");
    auto const* state = b.reply<CoreState>(s, W::CoreStatus{});
    CHECK(state != nullptr && !state->halted && !state->sleeping && !state->lockedUp);
    auto const running = b.refusal(s, W::ReadRegisters{.which = 1});
    CHECK(running && running->why == Failure::notHalted);
    CHECK(b.reply<W::Done>(s, W::Halt{}) != nullptr);
    CHECK(b.platform.core0.halted);
    state = b.reply<CoreState>(s, W::CoreStatus{});
    CHECK(state != nullptr && state->halted);
    b.platform.core0.registers[0]  = 0x1111'1111;
    b.platform.core0.registers[13] = 0x2000'0FF0;
    b.platform.core0.registers[15] = 0x1000'0456;
    auto const* const values       = b.reply<W::RegisterValues>(
      s,
      W::ReadRegisters{.which = (1U << 0U) | (1U << 13U) | (1U << 15U)});
    CHECK(values != nullptr && values->values.size() == 3 && values->values[0] == 0x1111'1111U
          && values->values[1] == 0x2000'0FF0U && values->values[2] == 0x1000'0456U);
    CHECK(b.reply<W::Done>(s, W::WriteRegister{.index = 15, .value = 0x1000'0801}) != nullptr);
    CHECK_EQ(b.platform.core0.registers[15], 0x1000'0801U);
    auto const noSuch = b.refusal(s, W::WriteRegister{.index = 32, .value = 0});
    CHECK(noSuch && noSuch->why == Failure::badRequest);
    for(auto& c : b.platform.core0.comparators) { c = 0x1000'0001; }
    CHECK(b.reply<W::Done>(s, W::ClearBreakpoints{}) != nullptr);
    CHECK_EQ(b.platform.core0.comparators[0], 0U);
    CHECK(b.reply<W::Done>(s, W::Go{}) != nullptr);
    CHECK(!b.platform.core0.halted);

    test("the core: a client of core 1 halts core 1");
    auto const one = b.client("b", 1);
    CHECK(b.reply<W::Done>(one, W::Halt{}) != nullptr);
    CHECK(b.platform.core1.halted && !b.platform.core0.halted);
}

void resets() {
    test("reset by SYSRESETREQ: the writes before it, halted at the vector, told to the others");
    Bench      b;
    auto const a     = b.client("a");
    auto const other = b.client("b");
    b.events();
    W::Reset reset{.kind = ResetKind::system, .haltAtVector = true, .low = Millis{0}, .before = {}};
    reset.before.push_back(WriteWord{.address = ram + 0x40, .value = 0x8000'0000});
    b.platform.core0.resetAccesses = 5;   // the first accesses behind the reset fail
    CHECK(b.reply<W::Done>(a, reset) != nullptr);
    CHECK_EQ(b.platform.core0.resets, 1U);
    CHECK(b.platform.core0.halted);
    CHECK_EQ(b.platform.ram.word(ram + 0x40), 0x8000'0000U);
    auto const id     = b.service.idOf(a);
    auto const events = b.events();
    CHECK(events.size() == 3);
    if(events.size() == 3) {
        W::SessionEvent begin{id, SessionChange::resetBegin, {}};
        begin.client = Name{"a"};
        W::SessionEvent end{id, SessionChange::resetEnd, {}};
        end.client = Name{"a"};
        CHECK(is(events[0], begin, id));
        CHECK(is(events[1], end, id));
        CHECK(is(events[2], W::TargetEvent{TargetChange::resetSeen}, 0));
        CHECK(events[0].at < events[1].at && events[1].at < events[2].at);
    }
    CHECK((b.readWord(a, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0);
    CHECK((b.readWord(other, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0);
    CHECK(b.reply<W::Done>(a, W::Go{}) != nullptr);

    test("reset by the line: held as long as asked, the port brought up again");
    b.events();
    CHECK(
      b.reply<W::Done>(
        a,
        W::Reset{.kind = ResetKind::line, .haltAtVector = false, .low = Millis{20}, .before = {}})
      != nullptr);
    CHECK_EQ(b.platform.linePulses, 1U);
    CHECK(b.platform.lastLow == Millis{20});
    CHECK_EQ(b.platform.target.wakeUps, 2U);
    CHECK(b.platform.target.answering());
    CHECK(!b.platform.core0.halted);
    CHECK((b.readWord(other, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0);
    b.platform.ram.setWord(ram + 0x80, 0x0BAD'CAFE);
    CHECK(b.readWord(a, ram + 0x80) == 0x0BAD'CAFEU);

    test("reset by the line: held no longer than the probe may serve nobody else");
    b.events();
    auto const tooLong = b.refusal(
      a,
      W::Reset{.kind = ResetKind::line, .haltAtVector = false, .low = Millis{1001}, .before = {}});
    CHECK(tooLong && tooLong->why == Failure::badRequest);
    CHECK_EQ(b.platform.linePulses, 1U);
    CHECK(b.events().empty());   // refused before anybody is told of a reset
    CHECK(
      b.reply<W::Done>(
        a,
        W::Reset{.kind = ResetKind::line, .haltAtVector = false, .low = Millis{1000}, .before = {}})
      != nullptr);
    CHECK_EQ(b.platform.linePulses, 2U);
    b.events();

    test("reset by the line: a target that does not come back");
    b.platform.target.absent = true;
    auto const gone          = b.refusal(
      a,
      W::Reset{.kind = ResetKind::line, .haltAtVector = false, .low = Millis{1}, .before = {}});
    CHECK(gone && gone->why == Failure::noAnswer);
    b.platform.target.absent = false;
}

W::Reset resetBy(ResetKind kind) {
    return W::Reset{.kind = kind, .haltAtVector = false, .low = Millis{5}, .before = {}};
}

void chipResets() {
    test("a reset line that is not wired to the target: its pulse is no reset, and said so");
    {
        auto const bHeld     = std::make_unique<Bench>();
        Bench&     b         = *bHeld;
        auto const a         = b.client("a");
        b.platform.lineWired = false;
        // the reset the target's power-up left in DHCSR is not taken for this one
        auto const nothing = b.refusal(a, resetBy(ResetKind::line));
        CHECK(nothing && nothing->why == Failure::noReset);
        CHECK_EQ(b.platform.linePulses, 1U);
        CHECK(b.readWord(a, ram).has_value());   // the target is as it was
        // the same reset over the debug wires alone
        CHECK(b.reply<W::Done>(a, resetBy(ResetKind::debug)) != nullptr);
        CHECK_EQ(b.platform.debugResets, 1U);
        CHECK_EQ(b.platform.core0.coldResets, 1U);
        CHECK(b.readWord(a, ram).has_value());
    }

    test(
      "... and from a client that is not attached, the first thing the probe is asked: what the "
      "target's power-up left in DHCSR is not this reset either");
    for(auto const kind : {ResetKind::line, ResetKind::debug, ResetKind::rescue}) {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const slot  = b.service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"tool"}};
        CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
        b.platform.core0
          .coldReset();   // the target's power-up: S_RESET_ST, and nobody has looked yet
        auto const resets = b.platform.core0.coldResets;
        // (a reset over the wires that the chip does not take: its request goes, nothing comes of it)
        b.platform.lineWired           = false;
        b.platform.target.onDebugReset = [] {};
        b.platform.rp.onRescue         = {};
        // mutation: the look in front of the reset only for an attached client (the tool says "target reset")
        auto const nothing = b.refusal(slot, resetBy(kind));
        CHECK(nothing && nothing->why == Failure::noReset);
        CHECK_EQ(b.platform.linePulses, kind == ResetKind::line ? 1U : 0U);
        CHECK_EQ(b.platform.core0.coldResets, resets);
        if(kind == ResetKind::line) {
            b.platform.lineWired = true;
            CHECK(b.reply<W::Done>(slot, resetBy(kind)) != nullptr);
            CHECK_EQ(b.platform.core0.coldResets, resets + 1U);
        }
    }

    test("a reset by the line of a target whose debug port does not come up in front of it");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const slot  = b.service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"tool"}};
        CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
        b.platform.busStuck = true;
        CHECK(b.reply<W::Done>(slot, resetBy(ResetKind::line)) != nullptr);
        CHECK(!b.platform.busStuck);
        CHECK_EQ(b.platform.core0.coldResets, 1U);
    }

    test("the debug reset and the rescue from a client that is not attached: a stuck bus freed");
    for(auto const kind : {ResetKind::debug, ResetKind::rescue}) {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const slot  = b.service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"tool"}};
        CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
        b.platform.busFaults = true;
        CHECK(b.reply<W::Done>(slot, resetBy(kind)) != nullptr);
        CHECK(!b.platform.busFaults);
        CHECK_EQ(b.platform.debugResets, kind == ResetKind::debug ? 1U : 0U);
        CHECK_EQ(b.platform.rp.rescues, kind == ResetKind::rescue ? 1U : 0U);
        CHECK_EQ(b.platform.rp.ctrl >> 31U, 0U);
        CHECK_EQ(b.platform.linePulses, 0U);
        CHECK_EQ(b.platform.core0.coldResets, 1U);
        // the rescue leaves the core where the boot ROM stopped it
        CHECK_EQ(b.platform.core0.halted, kind == ResetKind::rescue);
    }

    test("a rescue is for whoever flashes the target next: its client gone, the core still stands");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("a");
        CHECK(b.reply<W::Done>(a, resetBy(ResetKind::rescue)) != nullptr);
        auto const resets = b.platform.core0.resets;
        b.service.close(a);
        for(unsigned i = 0; i != 200; ++i) {
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{100});
        }
        CHECK(b.platform.core0.halted);
        // mutation: heldFor_ set as for a Reset{haltAtVector} (the image that breaks the chip boots again)
        CHECK_EQ(b.platform.core0.resets, resets);
    }

    test("the resets over the wires: told to the others as any reset, S_RESET_ST for each");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("a");
        auto const other = b.client("b");
        CHECK(b.readWord(other, Scs::dhcsr).has_value());
        b.events();
        CHECK(b.reply<W::Done>(a, resetBy(ResetKind::debug)) != nullptr);
        auto const events = b.events();
        auto const id     = b.service.idOf(a);
        CHECK(events.size() == 3 && std::holds_alternative<W::SessionEvent>(events[0].body)
              && std::get<W::SessionEvent>(events[0].body).what == SessionChange::resetBegin
              && events[0].from == id && std::holds_alternative<W::SessionEvent>(events[1].body)
              && std::get<W::SessionEvent>(events[1].body).what == SessionChange::resetEnd
              && is(events[2], W::TargetEvent{TargetChange::resetSeen}, 0));
        CHECK((b.readWord(other, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0);
        CHECK((b.readWord(a, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0);
    }

    test(
      "S_RESET_ST of a reset that lasts: once to each client, then at every read; one that ended: "
      "once");
    {
        using std::chrono::milliseconds;
        for(auto const bit : {SwdSim::ResetBit::again, SwdSim::ResetBit::whileHeld}) {
            auto const bHeld = std::make_unique<Bench>();
            Bench&     b     = *bHeld;
            auto const a     = b.client("a");
            auto const other = b.client("b");
            auto const shown = [&](auto const& client) {
                return (b.readWord(client, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0;
            };
            static_cast<void>(shown(a));
            static_cast<void>(shown(other));
            CHECK(!shown(a) && !shown(other));
            b.platform.core0.resetBit = bit;
            b.platform.core0.holdInReset();
            CHECK(shown(a) && shown(other));
            CHECK(!shown(a) && !shown(other));
            unsigned looks{};
            for(unsigned i = 0; i != 10;
                ++i) {   // a look every 100 ms, as the printer's (HeldCore.hpp)
                b.platform.wait(milliseconds{100});
                looks += shown(a) ? 1U : 0U;
            }
            CHECK(looks >= 7U);
            CHECK(shown(other));
            b.platform.core0.releaseReset();
            // (the bit the core kept behind the hold is a last one)
            static_cast<void>(shown(a));
            static_cast<void>(shown(other));
            CHECK(!shown(a) && !shown(other));
            b.platform.wait(milliseconds{400});
            CHECK(!shown(a) && !shown(other));
        }
    }

    test("nothing on the wires: a reset over them is refused");
    {
        auto const bHeld         = std::make_unique<Bench>();
        Bench&     b             = *bHeld;
        auto const a             = b.client("a");
        b.platform.target.absent = true;
        for(auto const kind : {ResetKind::debug, ResetKind::rescue}) {
            auto const gone = b.refusal(a, resetBy(kind));
            CHECK(gone && gone->why == Failure::noAnswer);
        }
        CHECK_EQ(b.platform.debugResets, 0U);
        CHECK_EQ(b.platform.rp.rescues, 0U);
    }
}

void runStartAndHealth() {
    test("the Welcome says why this run of the probe began, as its board found it");
    {
        auto const bHeld   = std::make_unique<Bench>();
        Bench&     b       = *bHeld;
        b.platform.started = W::RunStart{.by       = StartedBy::watchdog,
                                         .before   = RunEnded::starved,
                                         .failures = 3,
                                         .core     = 1,
                                         .pc       = 0,
                                         .code     = 0,
                                         .part     = Name{std::string_view{"the network"}},
                                         .lasted   = std::chrono::hours{2}};
        auto const slot    = b.service.open().value_or(0);
        W::Hello   hello{};
        hello.client              = Name{std::string_view{"a"}};
        auto const* const welcome = b.reply<W::Welcome>(slot, hello);
        CHECK(welcome != nullptr && welcome->start == b.platform.started);
    }

    test(
      "a Health request: the core's counts and the board's, no Attach needed, no target touched");
    {
        auto const bHeld                      = std::make_unique<Bench>();
        Bench&     b                          = *bHeld;
        b.platform.boardHealth.netTurns       = 77;
        b.platform.boardHealth.burstsTimedOut = 5;
        b.platform.boardHealth.samplesLost    = 6;
        b.platform.boardHealth.dmaStuck       = 7;
        b.platform.boardHealth.stacks.push_back(W::StackUse{.used = 900, .size = 4096});
        b.platform.boardHealth.stacks.push_back(W::StackUse{.used = 1200, .size = 8192});
        auto const slot = b.service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"a"}};
        CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
        auto const transfers = b.platform.target.transfers;
        for(unsigned i = 0; i != 9; ++i) { static_cast<void>(b.service.work()); }
        auto const* const health = b.reply<W::ProbeHealth>(slot, W::Health{});
        CHECK(health != nullptr);
        if(health != nullptr) {
            CHECK_EQ(health->turns, 9U);
            CHECK_EQ(health->turns, b.service.turns());
            CHECK(health->at != ProbeTime{} && health->at <= b.platform.now());
            CHECK_EQ(health->looks, 0U);
            CHECK_EQ(health->heldBack, 0U);
            CHECK_EQ(health->untold, 0U);
            CHECK(health->netTurns == 77 && health->burstsTimedOut == 5 && health->samplesLost == 6
                  && health->dmaStuck == 7);
            CHECK(health->stacks == b.platform.boardHealth.stacks);
        }
        CHECK_EQ(b.platform.target.transfers, transfers);
        // events nobody takes are what the probe could not tell
        auto const a = b.client("b");
        for(unsigned i = 0; i != 40; ++i) {
            b.platform.core0.reset();
            CHECK(b.reply<CoreState>(a, W::CoreStatus{}) != nullptr);
        }
        auto const* const late = b.reply<W::ProbeHealth>(slot, W::Health{});
        CHECK(late != nullptr && late->untold == b.service.eventsLost() && late->untold != 0);
    }
}

// The probe's last freeing as a client that connects now learns it - its Welcome, with no stream and no attach - and
// as a Status tells it: both the same, and no later than the Welcome's time.
std::optional<Freeing> freedSeen(Bench& b) {
    auto const opened = b.service.open();
    CHECK(opened.has_value());
    auto const slot = opened.value_or(0);
    W::Hello   hello{};
    hello.client              = Name{std::string_view{"late"}};
    auto const* const welcome = b.reply<W::Welcome>(slot, hello);
    CHECK(welcome != nullptr);
    if(welcome == nullptr) { return std::nullopt; }
    auto const freed = welcome->freed;
    CHECK(welcome->uptime != ProbeTime{}
          && welcome->uptime <= b.platform.now());   // (the simulated clock runs)
    CHECK(!freed || freed->at <= welcome->uptime);
    auto const* const status = b.reply<W::ProbeStatus>(slot, W::Status{});
    CHECK(status != nullptr && status->freed == freed);
    b.service.close(slot);
    b.events();
    return freed;
}

bool freedAs(Bench&        b,
             FreeStep      step,
             std::uint32_t number) {
    auto const freed = freedSeen(b);
    return freed && freed->step == step && freed->number == number;
}

// A client that keeps reading while the service loop runs, until the probe tried to free the target `frees` times
// (or long enough that it should have).
void clientLists() {
    test(
      "a client's reads as lists: counted apart from the pump's, a target that ends them read "
      "access by access");
    Bench      b;
    auto const s = b.client("a");
    CHECK(b.reply<W::Done>(s, W::Halt{}) != nullptr);
    b.platform.ram.setWord(ram + 0x100, 0x5EED'0001);
    auto const slow  = [&] { b.platform.target.accessTimeOf = [] { return 200U; }; };
    auto const fast  = [&] { b.platform.target.accessTimeOf = nullptr; };
    auto const reads = [&](unsigned n) {
        bool right = true;
        for(unsigned i = 0; i != n; ++i) {
            right = right && b.readWord(s, ram + 0x100) == 0x5EED'0001U;
        }
        return right;
    };
    // a memory too slow for a list (200 periods an access: busy at the next transfer) ends each, a read access by
    // access waits for it; a carried list between starts the count again
    auto const ended0   = b.service.clientListsEnded();
    auto const carried0 = b.service.clientListsCarried();
    auto const pump0    = std::pair{b.service.listsEnded(), b.service.listsCarried()};
    slow();
    CHECK(reads(5));
    fast();
    CHECK(reads(1));
    slow();
    CHECK(reads(5));
    CHECK_EQ(b.service.clientListsEnded() - ended0, 10U);
    CHECK_EQ(b.service.clientListsCarried() - carried0, 1U);
    // three more in a row make eight: no list for a while, the reads go on access by access
    CHECK(reads(3));
    CHECK_EQ(b.service.clientListsEnded() - ended0, 13U);
    CHECK(reads(4));
    CHECK_EQ(b.service.clientListsEnded() - ended0, 13U);
    // and the core's state while there is no list: read by itself, not taken from a list that was not made
    fast();
    auto const* const state = b.reply<CoreState>(s, W::CoreStatus{});
    CHECK(state != nullptr && state->halted);
    // none of it is the pump's: its counts (the status page's rtt.lists) did not move
    CHECK(pump0 == std::pair{b.service.listsEnded(), b.service.listsCarried()});

    test("a client's reads of memory that faults pause the client's lists, not the pump's");
    Bench      c;
    auto const t = c.client("a");
    CHECK(c.reply<W::Done>(t, W::Halt{}) != nullptr);
    auto const pump1    = std::pair{c.service.listsEnded(), c.service.listsCarried()};
    auto const cEnded   = c.service.clientListsEnded();
    auto const cCarried = c.service.clientListsCarried();
    W::Access  hole{};
    hole.ops.push_back(AccessOp{.kind = AccessKind::read, .address = 0x6000'0000U, .size = 8});
    for(unsigned i = 0; i != 8; ++i) { CHECK(c.refusal(t, hole).has_value()); }
    CHECK_EQ(c.service.clientListsEnded() - cEnded, 8U);
    c.platform.ram.setWord(ram + 0x100, 0x1234'5678);
    CHECK(c.readWord(t, ram + 0x100) == 0x1234'5678U);
    CHECK_EQ(c.service.clientListsCarried() - cCarried, 0U);   // paused: read access by access
    CHECK(pump1 == std::pair{c.service.listsEnded(), c.service.listsCarried()});

    test("a client's question for the core's state is one of the clients' lists");
    Bench      d;
    auto const u        = d.client("a");
    auto const dCarried = d.service.clientListsCarried();
    CHECK(d.reply<CoreState>(u, W::CoreStatus{}) != nullptr);
    CHECK_EQ(d.service.clientListsCarried() - dCarried, 1U);
}

// A client's read of memory where reading changes something (a FIFO, a register that clears when read): a list that
// ends is read on from where its bytes ended, not again from its first word - every word once, and the one the port
// had read ahead where the list ended (as a run taken up again: kvasir_devices' MemAp).
void clientReadsOnce() {
    test(
      "a client's read whose list ends: read on from where it ended, no word read twice but the "
      "one read ahead");
    bool     same  = true;
    bool     once  = true;
    unsigned ended = 0;
    for(unsigned slowAt = 0; slowAt != 20; ++slowAt) {
        Bench      b;
        auto const s = b.client("a");
        CHECK(b.reply<W::Done>(s, W::Halt{}) != nullptr);
        for(unsigned i = 0; i != 16; ++i) {
            b.platform.ram.setWord(ram + 0x200 + (4 * i), 0x1000 + i);
        }
        unsigned   n                   = 0;
        auto const before              = b.platform.port0.memoryReads;
        auto const ended0              = b.service.clientListsEnded();
        b.platform.target.accessTimeOf = [&] { return n++ == slowAt ? 200U : 0U; };
        auto const got                 = b.read(s, ram + 0x200, 64);
        b.platform.target.accessTimeOf = nullptr;
        ended += b.service.clientListsEnded() - ended0;
        std::vector<std::byte> const bytes = got.value_or(std::vector<std::byte>{});
        bool                         right = bytes.size() == 64;
        for(std::size_t i = 0; right && i != bytes.size(); ++i) {
            right = bytes[i]
                 == static_cast<std::byte>(((0x1000U + (i / 4U)) >> (8U * (i % 4U))) & 0xFFU);
        }
        same = same && right;
        once = once && b.platform.port0.memoryReads - before <= 17U;
    }
    CHECK(ended >= 10U);   // (the slow access ended the list at most places)
    CHECK(same);
    CHECK(once);
}

void readOnStuck(Bench&       b,
                 std::uint8_t a,
                 unsigned     frees) {
    for(unsigned i = 0; i != 20'000 && b.service.stuckFrees() < frees; ++i) {
        static_cast<void>(b.read(a, ram, 4));
        static_cast<void>(b.service.work());
        b.events();   // (a stream would take them: the queue never fills)
    }
}

// A client's Attach that asks for a stuck target to be left alone, or not.
W::Attach attachThat(bool leaveStuck) {
    return W::Attach{.chip       = Chip::rp2350,
                     .core       = 0,
                     .speedCap   = 25'000 * si::kilo<si::hertz>,
                     .debugKey   = std::nullopt,
                     .leaveStuck = leaveStuck};
}

// `time` of a client that reads every 100 ms while the service loop runs.
void readFor(Bench&               b,
             std::uint8_t         a,
             std::chrono::seconds time) {
    for(auto const until = b.platform.now() + time; b.platform.now() < until;) {
        static_cast<void>(b.read(a, ram, 4));
        static_cast<void>(b.service.work());
        b.events();
        b.platform.pass(std::chrono::milliseconds{100});
    }
}

// A printer's connections to a target that refuses every Attach: one a second, each gone again.
void connectFor(Bench&               b,
                std::string_view     name,
                bool                 leaveStuck,
                std::chrono::seconds time) {
    for(auto const until = b.platform.now() + time; b.platform.now() < until;) {
        auto const slot = b.service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{name};
        CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
        static_cast<void>(b.ask(slot, attachThat(leaveStuck)));
        static_cast<void>(b.service.work());
        b.service.close(slot);
        b.events();
        b.platform.pass(std::chrono::seconds{1});
    }
}

unsigned resetsMade(Bench const& b) { return b.platform.debugResets + b.platform.linePulses; }

void leftAlone() {
    test("a client asked for a stuck target to be left alone: no reset, told once, freed after it");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("a");
        CHECK(b.reply<W::Attached>(a, attachThat(true)) != nullptr);
        b.platform.busStuck = true;
        readFor(b, a, std::chrono::seconds{40});
        // mutation: the wish not asked in freeStuck (the target reset after a second)
        CHECK_EQ(resetsMade(b), 0U);
        CHECK(freedAs(b, FreeStep::leftAlone, 1));   // once a stretch, not every freeAgain
        CHECK_EQ(b.service.stuckNotFreed(), 0U);
        // another client without the wish changes nothing while the first is there
        auto const other = b.service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"b"}};
        CHECK(b.reply<W::Welcome>(other, hello) != nullptr);
        static_cast<void>(b.ask(other, attachThat(false)));
        readFor(b, a, std::chrono::seconds{15});
        CHECK_EQ(resetsMade(b), 0U);
        // the client takes its wish back: the target is freed as any
        static_cast<void>(b.ask(a, attachThat(false)));
        readFor(b, a, std::chrono::seconds{5});
        CHECK_EQ(b.platform.debugResets, 1U);
        CHECK(freedAs(b, FreeStep::debugReset, 2));
    }

    test("a stuck target that answers again by itself and is stuck once more: told again");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("a");
        CHECK(b.reply<W::Attached>(a, attachThat(true)) != nullptr);
        b.platform.busStuck = true;
        readFor(b, a, std::chrono::seconds{5});
        CHECK(freedAs(b, FreeStep::leftAlone, 1));
        b.platform.busStuck = false;
        readFor(b, a, std::chrono::seconds{20});
        CHECK(b.readWord(a, ram).has_value());
        b.platform.busStuck = true;
        readFor(b, a, std::chrono::seconds{5});
        CHECK(freedAs(b, FreeStep::leftAlone, 2));
        CHECK_EQ(resetsMade(b), 0U);
    }

    test("a printer with the wish whose every connection ends at the stuck target: left alone too");
    {
        auto const bHeld    = std::make_unique<Bench>();
        Bench&     b        = *bHeld;
        b.platform.busStuck = true;
        connectFor(b, "p", true, std::chrono::seconds{30});
        CHECK_EQ(resetsMade(b), 0U);
        CHECK(freedAs(b, FreeStep::leftAlone, 1));
        // another client's short visit does not end it, its staying does: leaveKept behind the last with the wish
        connectFor(b, "q", false, std::chrono::seconds{3});
        CHECK_EQ(resetsMade(b), 0U);
        connectFor(b, "p", true, std::chrono::seconds{5});
        CHECK_EQ(resetsMade(b), 0U);
        connectFor(b, "q", false, std::chrono::seconds{20});
        CHECK_EQ(b.platform.debugResets, 1U);
        CHECK(freedAs(b, FreeStep::debugReset, 2));
    }

    test("the stored setting: every client's target left alone, from the write on");
    {
        auto const bHeld   = std::make_unique<Bench>();
        Bench&     b       = *bHeld;
        auto const a       = b.client("a");
        auto       written = b.service.settings().stored;
        CHECK(!written.leaveStuck);
        written.leaveStuck = true;
        auto const* const stored
          = b.reply<W::SettingsState>(a, W::SettingsWrite{.settings = written});
        CHECK(stored != nullptr && stored->running.leaveStuck && stored->stored.leaveStuck);
        b.platform.busStuck = true;
        readFor(b, a, std::chrono::seconds{20});
        CHECK_EQ(resetsMade(b), 0U);
        CHECK(freedAs(b, FreeStep::leftAlone, 1));
        written.leaveStuck = false;
        CHECK(b.reply<W::SettingsState>(a, W::SettingsWrite{.settings = written}) != nullptr);
        readFor(b, a, std::chrono::seconds{15});
        CHECK_EQ(b.platform.debugResets, 1U);
    }

    test("a client's own Reset of a target left alone is made: the wish is about the probe's");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("a");
        CHECK(b.reply<W::Attached>(a, attachThat(true)) != nullptr);
        b.platform.busStuck = true;
        readFor(b, a, std::chrono::seconds{3});
        CHECK(b.reply<W::Done>(a, resetBy(ResetKind::line)) != nullptr);
        CHECK(b.readWord(a, ram).has_value());
    }
}

void stuckBus() {
    test(
      "a slow memory (an XIP miss in the boot ROM's serial mode, 250 us): read whole, no access "
      "given up");
    {
        Bench      b;
        auto const a = b.client("a");
        b.platform.ram.setWord(ram + 0x100, 0x1234'5678);
        // a read of a line of 8 bytes not read before takes 250 us (in periods of the fastest clock), a hit nothing
        std::set<std::uint32_t> lines;
        unsigned                reads  = 0;
        b.platform.target.accessTimeOf = [&] {
            auto const& port = b.platform.port0;
            if(port.memoryReads == reads) { return 0U; }
            reads                     = port.memoryReads;
            bool const          moves = ((port.csw >> 4U) & 3U) != 0;
            std::uint32_t const at    = moves ? port.tar - 4U : port.tar;
            return lines.insert(at / 8U).second ? 12'500U : 0U;
        };
        CHECK(b.readWord(a, ram + 0x100) == 0x1234'5678U);
        CHECK(b.read(a, ram, 1024).has_value());
        CHECK_EQ(b.service.stuckFrees(), 0U);
        CHECK_EQ(b.platform.target.clockSteps, 0U);
    }

    test("a reset by the line on a stuck bus: the writes before it left out, the target back");
    {
        Bench      b;
        auto const a        = b.client("a");
        b.platform.busStuck = true;
        W::Reset reset{.kind         = ResetKind::line,
                       .haltAtVector = false,
                       .low          = Millis{5},
                       .before       = {}};
        reset.before.push_back(WriteWord{.address = ram + 0x40, .value = 0x8000'0000});
        CHECK(b.reply<W::Done>(a, reset) != nullptr);
        CHECK_EQ(b.platform.linePulses, 1U);
        CHECK(b.platform.ram.word(ram + 0x40) != 0x8000'0000U);
        b.platform.ram.setWord(ram + 0x80, 0x0BAD'CAFE);
        CHECK(b.readWord(a, ram + 0x80) == 0x0BAD'CAFEU);
    }

    test("access ports Non-secure behind a reset by the line: made Secure again, the memory read");
    {
        Bench      b;
        auto const a                   = b.client("a");
        b.platform.lineLeavesNonSecure = true;
        CHECK(b.reply<W::Done>(a,
                               W::Reset{.kind         = ResetKind::line,
                                        .haltAtVector = false,
                                        .low          = Millis{5},
                                        .before       = {}})
              != nullptr);
        b.platform.ram.setWord(ram + 0x80, 0x0BAD'CAFE);
        CHECK(b.readWord(a, ram + 0x80) == 0x0BAD'CAFEU);
        CHECK(b.service.secured() >= 1U);
        std::uint32_t csw{};
        CHECK(b.platform.port0.read(Kvasir::Swd::MemApRegister::csw, csw));
        CHECK((csw & (1U << 30U)) == 0U);
        // the port made Non-secure behind the probe's back (CSW written, the probe's MemAp unaware): put right behind
        // the first access that faults
        CHECK(b.platform.port0.write(Kvasir::Swd::MemApRegister::csw, csw | (1U << 30U)));
        CHECK(!b.readWord(a, ram + 0x80).has_value());
        CHECK(b.readWord(a, ram + 0x80) == 0x0BAD'CAFEU);
    }

    test("a stuck bus frees itself: the debug reset after a second of accesses given up");
    {
        Bench      b;
        auto const a        = b.client("a");
        b.platform.busStuck = true;
        auto const start    = b.platform.now();
        CHECK(!freedSeen(b).has_value());   // none before
        readOnStuck(b, a, 1);
        CHECK_EQ(b.service.stuckFrees(), 1U);
        CHECK(b.platform.now() - start >= Service<SimPlatform>::stuckTime);
        CHECK_EQ(b.platform.debugResets, 1U);
        CHECK_EQ(b.platform.linePulses, 0U);
        // mutation: the freeing kept nowhere (a client without a stream never learns it)
        CHECK(freedAs(b, FreeStep::debugReset, 1));
        CHECK(freedSeen(b).value_or(Freeing{}).at - start >= Service<SimPlatform>::stuckTime);
        b.platform.ram.setWord(ram + 0x80, 0x0BAD'CAFE);
        CHECK(b.readWord(a, ram + 0x80) == 0x0BAD'CAFEU);
        CHECK_EQ(b.service.stuckNotFreed(), 0U);
        CHECK(b.platform.longestUnfed() < std::chrono::seconds{2});
    }

    test("a stuck target no attach gets through: freed after a second of attaches that fail");
    {
        Bench      b;
        auto const opened = b.service.open();
        CHECK(opened.has_value());
        auto const slot = opened.value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"a"}};
        CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
        b.platform.target.garbled = true;
        W::Attach const attach{.chip     = Chip::rp2350,
                               .core     = 0,
                               .speedCap = 25'000 * si::kilo<si::hertz>};
        bool            attached = false;
        for(unsigned i = 0; i != 20 && !attached; ++i) {
            attached = b.reply<W::Attached>(slot, attach) != nullptr;
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{
              1050});   // a printer tries again a little over a second later
        }
        CHECK(attached);
        CHECK_EQ(b.service.stuckFrees(), 1U);
        CHECK_EQ(b.platform.linePulses, 1U);   // the debug reset cannot reach a port out of step
        CHECK(freedAs(b,
                      FreeStep::resetLine,
                      1));   // what the printer whose attaches failed hears at its next
        CHECK(b.readWord(slot, ram).has_value());
    }

    // the wedge of FLASH_SPEED.md "Fixes of the step 1 check": DPIDR answers, every memory access is refused
    test("a bus that refuses every access: freed after a second of attaches refused");
    {
        Bench      b;
        auto const opened = b.service.open();
        CHECK(opened.has_value());
        auto const slot = opened.value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"a"}};
        CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
        b.platform.busFaults = true;
        W::Attach const attach{.chip     = Chip::rp2350,
                               .core     = 0,
                               .speedCap = 25'000 * si::kilo<si::hertz>};
        bool            attached = false;
        unsigned        refused  = 0;
        for(unsigned i = 0; i != 20 && !attached; ++i) {
            auto const r = b.refusal(slot, attach);
            attached     = !r.has_value();
            if(r && r->why == Failure::accessFault) { ++refused; }
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{1050});
        }
        CHECK(attached);
        CHECK(refused >= 2U);   // what the board answered: the access fault, again and again
        CHECK_EQ(b.service.stuckFrees(), 1U);
        CHECK_EQ(b.platform.debugResets, 1U);
        CHECK(freedAs(b, FreeStep::debugReset, 1));
        CHECK(b.readWord(slot, ram).has_value());
    }

    // the chip held in a reset after a reset by the line in the middle of a flashing and the flashing begun again at
    // once (FLASH_SPEED.md "Fixes of the step 1 check"): CDBGRSTACK 1 with no request, both cores' ports DeviceEn 0 -
    // what a debug key's lock shows too, but that one leaves CDBGRSTACK 0
    for(bool const debugResetFrees : {true, false}) {
        test(debugResetFrees
               ? "a chip held in a reset (CDBGRSTACK, DeviceEn 0): freed by the debug reset (as on "
                 "a board)"
               : "a chip held in a reset the debug reset does not end: freed by the line");
        Bench      b;
        auto const opened = b.service.open();
        CHECK(opened.has_value());
        auto const slot = opened.value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"a"}};
        CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
        b.platform.chipHeld        = true;
        b.platform.debugResetFrees = debugResetFrees;
        W::Attach const attach{.chip     = Chip::rp2350,
                               .core     = 0,
                               .speedCap = 25'000 * si::kilo<si::hertz>};
        bool            attached = false;
        unsigned        refused  = 0;
        for(unsigned i = 0; i != 20 && !attached; ++i) {
            auto const r = b.refusal(slot, attach);
            attached     = !r.has_value();
            if(r && r->why == Failure::locked) { ++refused; }   // what the board answered
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{1050});
        }
        CHECK(attached);
        CHECK(refused >= 2U);
        CHECK_EQ(b.service.stuckFrees(), 1U);
        CHECK_EQ(b.platform.debugResets, 1U);
        CHECK_EQ(b.platform.linePulses, debugResetFrees ? 0U : 1U);
        CHECK(freedAs(b, debugResetFrees ? FreeStep::debugReset : FreeStep::resetLine, 1));
        CHECK(!b.platform.chipHeld);
        CHECK(b.readWord(slot, ram).has_value());
    }

    test(
      "a bus that refuses every access, read by a client: freed, by the line where the debug "
      "reset does not");
    {
        Bench      b;
        auto const a               = b.client("a");
        b.platform.busFaults       = true;
        b.platform.debugResetFrees = false;
        for(unsigned i = 0; i != 40 && b.service.stuckFrees() == 0; ++i) {
            CHECK(!b.read(a, ram, 4).has_value());
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{100});
        }
        CHECK_EQ(b.service.stuckFrees(), 1U);
        CHECK_EQ(b.platform.linePulses, 1U);
        CHECK(freedAs(b, FreeStep::resetLine, 1));
        CHECK(b.readWord(a, ram).has_value());
    }

    test("an address nothing answers at, read for seconds: no freeing - the memory answers");
    {
        Bench      b;
        auto const a = b.client("a");
        for(unsigned i = 0; i != 60; ++i) {
            CHECK(!b.read(a, 0x9000'0000, 4).has_value());
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{100});
        }
        CHECK_EQ(b.service.stuckFrees(), 0U);
        CHECK_EQ(b.platform.debugResets + b.platform.linePulses, 0U);
    }

    test("a chip locked by a debug key, its refusals for seconds: no freeing - not a stuck bus");
    {
        constexpr DebugKey key{0x1111, 0x2222, 0x3333, 0x4444, 0x5555, 0x6666, 0x7777, 0x8888};
        Bench              b;
        b.platform.lock(key);
        auto const opened = b.service.open();
        auto const slot   = opened.value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"a"}};
        CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
        for(unsigned i = 0; i != 8; ++i) {
            auto const r = b.refusal(
              slot,
              W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>});
            CHECK(r && r->why == Failure::locked);
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{1050});
        }
        CHECK_EQ(b.service.stuckFrees(), 0U);
        CHECK_EQ(b.platform.debugResets + b.platform.linePulses, 0U);
    }

    test(
      "a reset by the line from a client that is not attached: the line pulsed, the target back");
    {
        Bench      b;
        auto const opened = b.service.open();
        auto const slot   = opened.value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"tool"}};
        CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
        b.platform.busFaults = true;
        auto const system    = b.refusal(slot,
                                         W::Reset{.kind         = ResetKind::system,
                                                  .haltAtVector = false,
                                                  .low          = Millis{5},
                                                  .before       = {}});
        CHECK(system && system->why == Failure::notAttached);   // a core's reset needs its Attach
        CHECK(b.reply<W::Done>(slot,
                               W::Reset{.kind         = ResetKind::line,
                                        .haltAtVector = false,
                                        .low          = Millis{5},
                                        .before       = {}})
              != nullptr);
        CHECK_EQ(b.platform.linePulses, 1U);
        CHECK(!b.platform.busFaults);
        CHECK(
          b.reply<W::Attached>(
            slot,
            W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
    }

    test("a stuck bus the debug reset does not free: the reset line");
    {
        Bench      b;
        auto const a               = b.client("a");
        b.platform.busStuck        = true;
        b.platform.debugResetFrees = false;
        readOnStuck(b, a, 1);
        CHECK_EQ(b.platform.debugResets, 1U);
        CHECK_EQ(b.platform.linePulses, 1U);
        // mutation: the step kept as the debug reset's
        CHECK(freedAs(b, FreeStep::resetLine, 1));
        CHECK(b.readWord(a, ram).has_value());
    }

    test(
      "a stuck bus nothing frees: told, tried again after freeAgain, back when the cause is gone");
    {
        Bench      b;
        auto const a               = b.client("a");
        b.platform.busStuck        = true;
        b.platform.debugResetFrees = false;
        b.platform.lineFrees       = false;
        readOnStuck(b, a, 1);
        CHECK(freedAs(b, FreeStep::notFreed, 1));
        CHECK_EQ(b.service.stuckNotFreed(), 1U);
        auto const notFreedAt = b.platform.now();
        readOnStuck(b, a, 2);
        CHECK_EQ(b.service.stuckFrees(), 2U);
        CHECK(b.platform.now() - notFreedAt >= Service<SimPlatform>::freeAgain);
        b.platform.lineFrees = true;
        readOnStuck(b, a, 3);
        CHECK_EQ(b.service.stuckNotFreed(), 2U);
        CHECK(freedAs(b, FreeStep::resetLine, 3));   // the last one, numbered
        CHECK(b.readWord(a, ram).has_value());
    }

    leftAlone();

    test("accesses given up more than stuckGap apart: no streak, nothing freed");
    {
        Bench      b;
        auto const a = b.client("a");
        for(unsigned i = 0; i != 4; ++i) {
            b.platform.busStuck = true;
            CHECK(!b.read(a, ram, 4).has_value());   // one access given up
            static_cast<void>(b.service.work());     // looked at while the bus is still stuck
            b.platform.busStuck = false;
            for(unsigned t = 0; t != 6; ++t) {   // 6 s of a working target: longer than stuckGap
                static_cast<void>(b.service.work());
                b.platform.pass(std::chrono::seconds{1});
            }
        }
        // the same with no look in the gaps (the loop held up by a long request): the next end starts a new streak
        for(unsigned i = 0; i != 4; ++i) {
            b.platform.busStuck = true;
            CHECK(!b.read(a, ram, 4).has_value());
            static_cast<void>(b.service.work());
            b.platform.busStuck = false;
            b.platform.pass(std::chrono::seconds{6});
        }
        CHECK(Service<SimPlatform>::stuckGap < std::chrono::seconds{6});
        CHECK_EQ(b.service.stuckFrees(), 0U);
        CHECK_EQ(b.platform.debugResets, 0U);
        CHECK_EQ(b.platform.linePulses, 0U);
    }

    test(
      "a guest connected: no freeing while it holds the target; once it has gone, the target "
      "freed");
    {
        Bench      b;
        auto const a = b.client("a");
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        b.platform.busStuck = true;
        auto const start    = b.platform.now();
        while(b.platform.now() - start < std::chrono::seconds{3}) {
            static_cast<void>(b.read(a, ram, 4));
            static_cast<void>(b.service.work());
        }
        CHECK_EQ(b.service.stuckFrees(), 0U);
        CHECK_EQ(b.platform.debugResets, 0U);
        CHECK_EQ(b.platform.linePulses, 0U);
        CHECK(!freedSeen(b).has_value());
        b.service.disconnectGuest();
        readOnStuck(b, a, 1);
        CHECK_EQ(b.service.stuckFrees(), 1U);
        CHECK_EQ(b.platform.debugResets, 1U);
        CHECK(freedAs(b, FreeStep::debugReset, 1));
    }

    test(
      "a guest that sends nothing any more (a killed debugger whose channel stands): the target "
      "freed once it was idle for guestIdle");
    {
        Bench      b;
        auto const a = b.client("a");
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        b.platform.busStuck = true;
        auto const start    = b.platform.now();
        auto const readFor  = [&](std::chrono::seconds time) {
            auto const from = b.platform.now();
            while(b.platform.now() - from < time && b.service.stuckFrees() == 0) {
                static_cast<void>(b.read(a, ram, 4));
                static_cast<void>(b.service.work());
                b.platform.pass(std::chrono::milliseconds{100});
            }
        };
        readFor(std::chrono::seconds{8});
        CHECK_EQ(b.service.stuckFrees(), 0U);
        b.service.guestHeard();   // it is there after all: its target
        readFor(std::chrono::seconds{8});
        CHECK_EQ(b.service.stuckFrees(), 0U);
        readFor(std::chrono::seconds{5});
        CHECK_EQ(b.service.stuckFrees(), 1U);
        CHECK(b.platform.now() - start >= std::chrono::seconds{18});
        CHECK(freedAs(b, FreeStep::debugReset, 1));
        CHECK(b.readWord(a, ram).has_value());
        CHECK(!b.service.connectGuest("another", Kvasir::Swd::DataPhase::always).has_value());
        CHECK(b.service.guestTurn() != nullptr);   // its session stands: its next command goes on
    }

    test("... the same with a bus that refuses every access: its faults counted from then on");
    {
        Bench      b;
        auto const a = b.client("a");
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        b.platform.busFaults = true;
        auto const readFor   = [&](std::chrono::seconds time) {
            auto const from = b.platform.now();
            while(b.platform.now() - from < time && b.service.stuckFrees() == 0) {
                static_cast<void>(b.read(a, ram, 4));
                static_cast<void>(b.service.work());
                b.platform.pass(std::chrono::milliseconds{100});
            }
        };
        readFor(std::chrono::seconds{8});
        CHECK_EQ(b.service.stuckFrees(), 0U);
        CHECK_EQ(b.platform.debugResets + b.platform.linePulses, 0U);
        readFor(std::chrono::seconds{8});
        CHECK_EQ(b.service.stuckFrees(), 1U);
        CHECK(b.readWord(a, ram).has_value());
    }

    test(
      "a debugger silent at a breakpoint for an hour, a printer reading beside it: the core stays "
      "halted, nothing of the probe's resets it or writes its DHCSR");
    {
        Bench      b;
        auto const a = b.client("a");
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        CHECK(b.service.guestTurn() != nullptr);
        b.platform.core0.halted       = true;
        b.platform.core0.debugEnabled = true;
        auto const writes             = b.platform.core0.dhcsrWrites;
        auto const resets             = b.platform.core0.resets;
        for(unsigned i = 0; i != 60; ++i) {
            CHECK(b.read(a, ram, 4).has_value());
            static_cast<void>(b.read(a, 0xF000'0000, 4));   // an address that faults: no stuck bus
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::minutes{1});
        }
        CHECK(b.platform.core0.halted && b.platform.core0.debugEnabled);
        CHECK_EQ(b.platform.core0.dhcsrWrites, writes);
        CHECK_EQ(b.platform.core0.resets, resets);
        CHECK_EQ(b.platform.debugResets + b.platform.linePulses, 0U);
        CHECK(b.service.guestTurn() != nullptr);
    }

    test(
      "a guest that freed the target itself and left within stuckGap: no reset of the target that "
      "answers");
    {
        Bench      b;
        auto const a = b.client("a");
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        b.platform.busStuck = true;
        auto const start    = b.platform.now();
        while(b.platform.now() - start < std::chrono::seconds{2}) {
            static_cast<void>(b.read(a, ram, 4));
            static_cast<void>(b.service.work());
        }
        b.service.guestHoldReset(true, "openocd");   // its own reset by the line frees the bus
        b.platform.busStuck = false;
        b.service.guestHoldReset(false, "openocd");
        b.service.disconnectGuest();
        for(unsigned i = 0; i != 20; ++i) { static_cast<void>(b.service.work()); }
        CHECK_EQ(b.service.stuckFrees(), 0U);
        CHECK_EQ(b.platform.debugResets, 0U);
        CHECK(!freedSeen(b).has_value());
        b.platform.ram.setWord(ram + 0x80, 0x0BAD'CAFE);
        CHECK(b.readWord(a, ram + 0x80) == 0x0BAD'CAFEU);
    }

    test(
      "a debug reset the chip does not acknowledge (CDBGRSTACK reads 0) but takes: freed by it, no "
      "line reset");
    {
        Bench      b;
        auto const a                             = b.client("a");
        b.platform.target.debugResetAcknowledged = false;
        b.platform.busStuck                      = true;
        readOnStuck(b, a, 1);
        CHECK_EQ(b.platform.debugResets, 1U);
        CHECK_EQ(b.platform.linePulses, 0U);
        CHECK(freedAs(b, FreeStep::debugReset, 1));
        CHECK(b.readWord(a, ram).has_value());
    }

    // What noteStuck must not count: a fault the probe put right itself, one its own freeing met. Counted, it starts a
    // streak, and a stall within stuckGap behind it is freed at its first refusal instead of after stuckTime of its own.
    auto const freedAfterItsOwnSecond = [](Bench& b, std::uint8_t a, unsigned frees) {
        for(unsigned i = 0; i != 20;
            ++i) {   // two seconds of a target that answers: no trouble in them
            CHECK(b.read(a, ram, 4).has_value());
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{100});
        }
        CHECK(Service<SimPlatform>::stuckGap > std::chrono::seconds{2});
        b.platform.busFaults = true;
        auto const start     = b.platform.now();
        for(unsigned i = 0; i != 40 && b.service.stuckFrees() == frees; ++i) {
            static_cast<void>(b.read(a, ram, 4));
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{50});
        }
        CHECK_EQ(b.service.stuckFrees(), frees + 1U);
        CHECK(freedSeen(b).value_or(Freeing{}).at - start >= Service<SimPlatform>::stuckTime);
        CHECK(b.readWord(a, ram).has_value());
    };

    test(
      "a port made Non-secure behind the probe's back, put right: no trouble - a stall behind it "
      "gets its own second");
    {
        Bench         b;
        auto const    a = b.client("a");
        std::uint32_t csw{};
        CHECK(b.platform.port0.read(Kvasir::Swd::MemApRegister::csw, csw));
        b.platform.port0.refusesNonSecure = true;
        CHECK(b.platform.port0.write(Kvasir::Swd::MemApRegister::csw, csw | (1U << 30U)));
        CHECK(!b.readWord(a, ram + 0x80).has_value());   // faults once, made Secure again behind it
        static_cast<void>(b.service.work());
        CHECK(b.service.secured() >= 1U);
        freedAfterItsOwnSecond(b, a, 0);
    }

    test(
      "a freeing by the line whose core port answers late: what it met is no trouble - a stall "
      "behind it gets its own second");
    {
        Bench      b;
        auto const a               = b.client("a");
        b.platform.busFaults       = true;
        b.platform.debugResetFrees = false;
        b.platform.lineCoreLate    = std::chrono::milliseconds{20};   // behind lineAttachPause
        for(unsigned i = 0; i != 40 && b.service.stuckFrees() == 0; ++i) {
            static_cast<void>(b.read(a, ram, 4));
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{100});
        }
        CHECK(freedAs(b, FreeStep::resetLine, 1));
        b.platform.lineCoreLate = {};
        freedAfterItsOwnSecond(b, a, 1);
    }

    test("a bus that refuses every access, core 1's port its registers too: no lock read - freed");
    {
        Bench      b;
        auto const a                     = b.client("a");
        b.platform.busFaults             = true;
        b.platform.core1RegistersRefused = true;
        for(unsigned i = 0; i != 40 && b.service.stuckFrees() == 0; ++i) {
            CHECK(!b.read(a, ram, 4).has_value());
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{100});
        }
        CHECK_EQ(b.service.stuckFrees(), 1U);
        CHECK(freedAs(b, FreeStep::debugReset, 1));
        b.platform.core1RegistersRefused = false;
        CHECK(b.readWord(a, ram).has_value());
    }

    test("core 1's port refusing its registers beside a core 0 that answers: one look, then quiet");
    {
        Bench      b;
        auto const a                     = b.client("a");
        b.platform.core1RegistersRefused = true;
        CHECK(!b.read(a, 0x9000'0000, 4).has_value());   // a fault: noteStuck looks at both ports
        auto const idle = [&](std::chrono::milliseconds time) {
            auto const reads = b.platform.port0.memoryReads;
            auto const until = b.platform.now() + time;
            while(b.platform.now() < until) {
                static_cast<void>(b.service.work());
                b.platform.pass(std::chrono::milliseconds{10});
            }
            return b.platform.port0.memoryReads - reads;
        };
        static_cast<void>(
          idle(std::chrono::seconds{2}));   // its looks fault again; the SRAM answers: put to rest
        CHECK_EQ(idle(std::chrono::seconds{4}), 0U);   // no more looks, no more SRAM reads
        CHECK_EQ(b.service.stuckFrees(), 0U);
        CHECK_EQ(b.platform.debugResets + b.platform.linePulses, 0U);
    }

    test("a guest gone with its debug reset request standing (the chip held, DeviceEn 0): freed");
    {
        namespace Dp = Kvasir::Swd::Dp;
        Bench      b;
        auto const a = b.client("a");
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        auto* const phy = b.service.guestTurn();
        CHECK(phy != nullptr);
        if(phy != nullptr) {
            Kvasir::Swd::Transfer const t{
              Kvasir::Swd::request(Kvasir::Swd::Port::debug, false, Dp::ctrlStat),
              Dp::CtrlStat::orunDetect | Dp::CtrlStat::cdbgPwrUpReq | Dp::CtrlStat::csysPwrUpReq
                | Dp::CtrlStat::cdbgRstReq};
            Kvasir::Swd::Answer answer{};
            CHECK(phy->transfer(std::span{&t, 1}, std::span{&answer, 1}));
            static_cast<void>(b.service.guestWire().took(t));
        }
        b.service.disconnectGuest();
        CHECK(b.platform.target.debugResetRequested());
        auto const start = b.platform.now();
        for(unsigned i = 0; i != 40 && b.platform.target.debugResetRequested(); ++i) {
            static_cast<void>(b.read(a, ram, 4));
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{100});
        }
        // after stuckTime of refusals: the freeing's attach takes the request back (CTRL/STAT written without it), the
        // memory answers behind it - no reset needed
        CHECK(!b.platform.target.debugResetRequested());
        CHECK(b.platform.now() - start
              <= Service<SimPlatform>::stuckTime + std::chrono::milliseconds{300});
        CHECK_EQ(b.platform.linePulses, 0U);
        CHECK(b.readWord(a, ram).has_value());
    }
}

void raw() {
    test("the raw layer: transfers as they are");
    Bench       b;
    auto const  s = b.client("a");
    W::Transfer transfer{};
    transfer.ops.push_back(RawOp{.accessPort = false, .read = true, .address = 0x0, .data = 0});
    auto const* const transferred = b.reply<W::Transferred>(s, transfer);
    CHECK(transferred != nullptr && transferred->answers.size() == 1
          && transferred->answers[0].ack == 1 && transferred->answers[0].parityOk
          && transferred->answers[0].data == 0x4C01'3477U);
    W::Transfer bad{};
    bad.ops.push_back(RawOp{.accessPort = false, .read = true, .address = 0x3, .data = 0});
    auto const refused = b.refusal(s, bad);
    CHECK(refused && refused->why == Failure::badRequest);

    test("the raw layer: a sequence, and the memory layer finds its way again afterwards");
    W::Sequence idle{.bits = 8, .words = {}};
    idle.words.push_back(0);
    CHECK(b.reply<W::Done>(s, idle) != nullptr);
    W::Sequence tooLong{.bits = 33, .words = {}};
    tooLong.words.push_back(0);
    auto const over = b.refusal(s, tooLong);
    CHECK(over && over->why == Failure::badRequest);
    b.platform.ram.setWord(ram + 0x10, 0x1357'9BDF);
    CHECK(b.readWord(s, ram + 0x10) == 0x1357'9BDFU);
}

void link() {
    test("a target that stops answering, and answers again");
    Bench      b;
    auto const s = b.client("a");
    b.events();
    b.platform.target.absent = true;
    CHECK(!b.readWord(s, ram).has_value());
    auto events = b.events();
    CHECK(events.size() == 1 && is(events[0], W::TargetEvent{TargetChange::linkLost}, 0));
    auto const* status = b.reply<W::ProbeStatus>(s, W::Status{});
    CHECK(status != nullptr && !status->attached && status->counters.noAnswers != 0);
    CHECK(!b.readWord(s, ram).has_value());
    CHECK(b.events().empty());   // said once
    b.platform.target.absent = false;
    b.platform.ram.setWord(ram, 0x600D'600D);
    CHECK(b.readWord(s, ram) == 0x600D'600DU);
    events = b.events();
    CHECK(events.size() == 1 && is(events[0], W::TargetEvent{TargetChange::linkBack}, 0));

    test("a target that was power-cycled: the port is brought up again by the next access");
    b.platform.target.powerOn();
    static_cast<void>(b.readWord(s, ram));   // this one meets the dormant port
    CHECK(b.readWord(s, ram) == 0x600D'600DU);
    CHECK(b.platform.target.answering());
}

void release() {
    test("the target is let go when the last client that held it leaves");
    Bench      b;
    auto const a     = b.client("a");
    auto const other = b.client("b");
    CHECK(b.reply<W::Done>(a, W::Detach{}) != nullptr);
    CHECK_EQ(b.platform.releases, 0U);
    auto const detached = b.refusal(a, W::CoreStatus{});
    CHECK(detached && detached->why == Failure::notAttached);
    b.service.close(other);
    CHECK_EQ(b.platform.releases, 1U);
    auto const* const status = b.reply<W::ProbeStatus>(a, W::Status{});
    CHECK(status != nullptr && !status->attached && status->sessions == 1 && status->dpidr == 0);

    test("and attached again by the next");
    CHECK(b.reply<W::Attached>(
            a,
            W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
    auto const* const after = b.reply<W::ProbeStatus>(a, W::Status{});
    CHECK(after != nullptr && after->attached && after->counters.attaches == 2);
}

// The target without a use for debugGrace, the probe's loop turning: halting debug given back.
void graceOver(Bench& b) {
    static_cast<void>(
      b.service.work());   // the loop's first look behind the last use: the grace begins
    b.platform.pass(Service<SimPlatform>::debugGrace);
    static_cast<void>(b.service.work());
}

void haltingDebug() {
    test("halting debug: an attach sets C_DEBUGEN, the core running on, nothing UNPREDICTABLE");
    {
        Bench b;
        CHECK(!b.platform.core0.debugEnabled);
        CHECK(!b.service.debugState().found.has_value());
        auto const a = b.client("a");
        CHECK(b.platform.core0.debugEnabled);
        CHECK(!b.platform.core0.halted && !b.platform.core0.stepping
              && !b.platform.core0.maskingInts);
        CHECK_EQ(b.platform.core0.unpredictableWrites, 0U);
        CHECK(!b.platform.core1.debugEnabled);   // no session on core 1
        auto const& d = b.service.debugState();
        CHECK(d.held && d.found == std::optional{false} && d.sets == 1 && d.clears == 0);

        test(
          "halting debug: a second client keeps it, the last one's leaving clears it - debugGrace "
          "later");
        auto const other = b.client("b");
        CHECK(b.reply<W::Done>(a, W::Detach{}) != nullptr);
        CHECK(b.platform.core0.debugEnabled);
        b.service.close(other);
        CHECK_EQ(b.platform.releases, 1U);   // the pins let go at once
        b.platform.pass(Service<SimPlatform>::debugGrace / 2);
        static_cast<void>(b.service.work());
        CHECK(b.platform.core0.debugEnabled);   // inside the grace: kept
        graceOver(b);
        CHECK(!b.platform.core0.debugEnabled && !b.platform.core0.halted);
        CHECK(!b.service.debugState().held && b.service.debugState().clears == 1);
        CHECK(b.service.debugState().releasedAt.has_value());
        CHECK_EQ(b.platform.releases, 2U);   // the port brought up for it, let go again
        CHECK_EQ(b.platform.core0.unpredictableWrites, 0U);

        test("halting debug: the next attach finds it clear and sets it again");
        CHECK(
          b.reply<W::Attached>(
            a,
            W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
        CHECK(b.platform.core0.debugEnabled);
        CHECK(b.service.debugState().found == std::optional{false}
              && b.service.debugState().sets == 2);
    }
    test("halting debug: a bit somebody left set is found, and cleared at the end all the same");
    {
        Bench b;
        b.platform.core0.debugEnabled = true;
        auto const a                  = b.client("a");
        CHECK(b.service.debugState().found == std::optional{true}
              && b.service.debugState().sets == 0);
        b.service.close(a);
        graceOver(b);
        CHECK(!b.platform.core0.debugEnabled && b.service.debugState().clears == 1);
    }
    test(
      "halting debug: a printer's session restart (its reset: its connection ends, a new one "
      "attaches within "
      "debugGrace) - never cleared, nothing written");
    {
        Bench      b;
        auto const a = b.client("a");
        static_cast<void>(b.reply<W::Done>(a,
                                           W::Reset{.kind         = ResetKind::system,
                                                    .haltAtVector = false,
                                                    .low          = Millis{0},
                                                    .before       = {}}));
        b.service.close(a);
        auto const writes = b.platform.core0.dhcsrWrites;
        b.platform.pass(std::chrono::milliseconds{10});
        static_cast<void>(b.service.work());
        auto const again = b.client("a");
        CHECK(b.platform.core0.debugEnabled);
        CHECK_EQ(b.platform.core0.dhcsrWrites, writes);
        graceOver(b);
        CHECK(b.platform.core0.debugEnabled && b.service.debugState().clears == 0);
        b.service.close(again);
        graceOver(b);
        CHECK(!b.platform.core0.debugEnabled && b.service.debugState().clears == 1);
    }
    test("halting debug: a session on core 1 holds core 1 and core 0");
    {
        Bench      b;
        auto const c = b.client("c", 1);
        CHECK(b.platform.core1.debugEnabled && b.platform.core0.debugEnabled);
        b.service.close(c);
        graceOver(b);
        CHECK(!b.platform.core1.debugEnabled && !b.platform.core0.debugEnabled);
    }
    test("halting debug: set again in the request of a reset by the line (a Cold reset clears it)");
    {
        Bench      b;
        auto const a = b.client("a");
        CHECK(b.reply<W::Done>(a,
                               W::Reset{.kind         = ResetKind::line,
                                        .haltAtVector = false,
                                        .low          = Millis{20},
                                        .before       = {}})
              != nullptr);
        CHECK(b.platform.core0.coldResets >= 1);
        CHECK(b.platform.core0.debugEnabled && !b.platform.core0.halted);
        CHECK_EQ(b.service.debugState().sets, 2U);
    }
    test(
      "halting debug: set again behind the freeing's debug reset (a Cold reset), no DHCSR read by "
      "a client");
    {
        Bench      b;
        auto const a        = b.client("a");
        b.platform.busStuck = true;
        readOnStuck(b, a, 1);
        CHECK_EQ(b.platform.debugResets, 1U);
        CHECK(b.platform.core0.coldResets >= 1);
        // the client goes on reading SRAM only (a peek, a wait): nothing of it reads DHCSR
        for(unsigned i = 0; i != 3; ++i) {
            static_cast<void>(b.read(a, ram, 4));
            static_cast<void>(b.service.work());
        }
        CHECK(b.platform.core0.debugEnabled && !b.platform.core0.halted);
        CHECK(b.service.debugState().held);
        // the probe's own read of the bit took S_RESET_ST: the client is still told of the reset, once
        CHECK((b.readWord(a, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) != 0);
        CHECK((b.readWord(a, Scs::dhcsr).value_or(~0U) & Scs::Dhcsr::sResetSt) == 0);
    }
    test(
      "halting debug: a Cold reset nobody asked for - set again behind the next read that sees it");
    {
        Bench      b;
        auto const a = b.client("a");
        b.platform.core0.coldReset();
        b.platform.core0.endReset();
        CHECK(!b.platform.core0.debugEnabled);
        auto const seen = b.readWord(a, Scs::dhcsr);
        CHECK(seen.has_value() && (*seen & Scs::Dhcsr::cDebugEn) == 0);   // what it was when read
        CHECK(b.platform.core0.debugEnabled);
        b.platform.core0.coldResets = 0;
        b.platform.core0.coldReset();
        b.platform.core0.endReset();
        CHECK(b.reply<CoreState>(a, W::CoreStatus{}) != nullptr);
        CHECK(b.platform.core0.debugEnabled);
        b.platform.core0
          .loseColdState();   // the bit gone, no reset flag: the read of the bit itself tells
        CHECK(b.reply<CoreState>(a, W::CoreStatus{}) != nullptr);
        CHECK(b.platform.core0.debugEnabled);
    }
    test("halting debug: a core the last client left halted keeps it (and its halt)");
    {
        Bench      b;
        auto const a = b.client("a");
        CHECK(b.reply<W::Done>(a, W::Halt{}) != nullptr);
        b.service.close(a);
        graceOver(b);
        CHECK(b.platform.core0.halted && b.platform.core0.debugEnabled);
        CHECK(b.service.debugState().keptHalted == 1 && b.service.debugState().clears == 0);
        CHECK(!b.service.debugState().held);
    }
    test(
      "halting debug: the trace enable a profile set is given back, a firmware's cycle counter "
      "keeps it");
    {
        Bench      b;
        auto const a = b.client("a");
        b.service.setStream(a, true);
        CHECK(b.reply<W::ProfileStarted>(
                a,
                W::ProfileStart{.cores = 1, .mode = ProfileMode::counts, .duration = Millis{0}})
              != nullptr);
        CHECK((b.platform.core0.demcr & Scs::demcrTrcEna) != 0);
        b.service.close(a);
        graceOver(b);
        CHECK((b.platform.core0.demcr & Scs::demcrTrcEna) == 0);
        auto const c = b.client("c");
        b.service.setStream(c, true);
        CHECK(b.reply<W::ProfileStarted>(
                c,
                W::ProfileStart{.cores = 1, .mode = ProfileMode::counts, .duration = Millis{0}})
              != nullptr);
        b.platform.core0.dwtCtrl = Scs::dwtCtrlCycCntEna;   // the firmware counts cycles
        b.service.close(c);
        graceOver(b);
        CHECK((b.platform.core0.demcr & Scs::demcrTrcEna) != 0);
        CHECK(!b.platform.core0.debugEnabled);
    }
    test("halting debug: a trace enable the firmware set itself is not the probe's");
    {
        Bench b;
        b.platform.core0.demcr = Scs::demcrTrcEna;
        auto const a           = b.client("a");
        b.service.setStream(a, true);
        CHECK(b.reply<W::ProfileStarted>(
                a,
                W::ProfileStart{.cores = 1, .mode = ProfileMode::counts, .duration = Millis{0}})
              != nullptr);
        b.service.close(a);
        graceOver(b);
        CHECK((b.platform.core0.demcr & Scs::demcrTrcEna) != 0);
    }
    test(
      "halting debug: a guest drives DHCSR itself - no write of the probe's while it is there; "
      "given back after");
    {
        Bench b;
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        static_cast<void>(b.service.work());
        CHECK_EQ(b.platform.core0.dhcsrWrites, 0U);
        auto const a = b.client("a");   // a printer beside it
        CHECK_EQ(b.platform.core0.dhcsrWrites, 0U);
        CHECK(b.service.guestTurn() != nullptr);   // the guest drives the wire
        b.platform.core0.debugEnabled = true;      // its examine
        b.platform.core0.coldReset();              // and its reset by the line
        b.platform.core0.endReset();
        static_cast<void>(b.service.work());
        CHECK(b.reply<CoreState>(a, W::CoreStatus{}) != nullptr);
        CHECK(!b.platform.core0.debugEnabled);   // the guest's to set
        b.service.disconnectGuest();
        static_cast<void>(b.service.work());
        CHECK(b.platform.core0.debugEnabled);   // the printer still uses the target: set again
        b.service.close(a);
        graceOver(b);
        CHECK(!b.platform.core0.debugEnabled);
    }
    test(
      "halting debug: a guest that is idle for guestIdle holds it no more - set again for the "
      "printer behind a reset, never cleared under the guest");
    {
        Bench      b;
        auto const a = b.client("a");
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        CHECK(b.service.guestTurn() != nullptr);
        b.platform.core0.coldReset();
        b.platform.core0.endReset();
        CHECK(b.reply<CoreState>(a, W::CoreStatus{}) != nullptr);
        static_cast<void>(b.service.work());
        CHECK(!b.platform.core0.debugEnabled);   // the guest's to set
        b.platform.pass(Service<SimPlatform>::guestIdle);
        static_cast<void>(b.service.work());
        CHECK(b.platform.core0.debugEnabled);
        b.service.close(a);
        graceOver(b);
        CHECK(b.platform.core0.debugEnabled);   // the guest's breakpoints need it
        b.service.disconnectGuest();
        graceOver(b);
        CHECK(!b.platform.core0.debugEnabled);
    }
    test("halting debug: a guest alone leaves it set - cleared when it goes");
    {
        Bench b;
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        CHECK(b.service.guestTurn() != nullptr);
        b.platform.core0.debugEnabled = true;
        b.service.disconnectGuest();
        graceOver(b);
        CHECK(!b.platform.core0.debugEnabled);
    }
    test("halting debug: the probe's restart lets every session go - cleared before it, no grace");
    {
        Bench      b;
        auto const a = b.client("a");
        static_cast<void>(a);
        CHECK(b.platform.core0.debugEnabled);
        b.service.leave(Restart::asked);
        CHECK(b.platform.core0.debugEnabled);   // the sessions may still look at the target
        b.service.letGo();
        CHECK(!b.platform.core0.debugEnabled);
    }
}

// The debug clock set again behind a halving (Service::clockBack).
void clockBack() {
    using namespace std::chrono_literals;
    // an access of 60 periods of the fastest clock: the next transfer comes after 46 of them and is answered WAIT, at
    // half the clock after 92 and is carried out
    constexpr unsigned slow = 60;

    test("a clock halved for a slow target is set again once its wait is over");
    {
        Bench      b;
        auto const a                 = b.client("a");
        b.platform.target.accessTime = slow;
        CHECK(b.read(a, ram, 1024).has_value());
        CHECK_EQ(b.platform.target.clockSteps, 1U);
        b.platform.target.accessTime = 0;      // the image has set its clocks up
        static_cast<void>(b.service.work());   // the halving seen: its wait begins
        CHECK_EQ(b.service.clockRaises(), 0U);
        b.platform.pass(99ms);
        static_cast<void>(b.service.work());
        CHECK_EQ(b.platform.target.clockSteps, 1U);
        CHECK_EQ(b.service.clockRaises(), 0U);
        b.platform.pass(1ms);
        static_cast<void>(b.service.work());
        CHECK_EQ(b.platform.target.clockSteps, 0U);
        CHECK_EQ(b.service.clockRaises(), 1U);
        // and stays: nothing halves it, nothing sets it again
        auto const limits = b.platform.speedLimits;
        for(int i = 0; i != 50; ++i) {
            b.platform.pass(100ms);
            static_cast<void>(b.service.work());
            CHECK(b.read(a, ram, 1024).has_value());
        }
        CHECK_EQ(b.platform.target.clockSteps, 0U);
        CHECK_EQ(b.service.clockRaises(), 1U);
        CHECK_EQ(b.platform.speedLimits, limits);
    }

    test("a target that stays slow: each try comes twice as late, one every 6.4 s in the end");
    {
        Bench      b;
        auto const a                 = b.client("a");
        b.platform.target.accessTime = slow;
        std::vector<ProbeTime> tries;   // by the probe's clock: a read takes time of it too
        std::uint32_t          seen = 0;
        for(int turn = 0; turn != 3000; ++turn) {
            CHECK(b.read(a, ram, 64).has_value());
            static_cast<void>(b.service.work());
            if(b.service.clockRaises() != seen) {
                seen = b.service.clockRaises();
                tries.push_back(b.platform.now());
            }
            b.platform.pass(10ms);
        }
        // 100, 200, 400, ... 6400 ms behind the halving before, then every 6400 ms
        CHECK(tries.size() >= 9 && tries.size() <= 10);
        for(std::size_t i = 1; i < tries.size(); ++i) {
            auto const gap    = tries[i] - tries[i - 1];
            auto const wanted = std::min(200ms * (1U << (i - 1)), 6400ms);
            CHECK(gap >= wanted
                  && gap <= wanted + 25ms);   // the halving comes with the turn behind the try
        }
    }

    test("a target slow once more after a second of the full clock: the first wait again");
    {
        Bench      b;
        auto const a = b.client("a");
        for(int round = 0; round != 3; ++round) {
            b.platform.target.accessTime = slow;
            CHECK(b.read(a, ram, 64).has_value());
            CHECK_EQ(b.platform.target.clockSteps, 1U);
            b.platform.target.accessTime = 0;
            static_cast<void>(b.service.work());
            b.platform.pass(100ms);
            static_cast<void>(b.service.work());
            CHECK_EQ(b.platform.target.clockSteps, 0U);
            b.platform.pass(1000ms);
            static_cast<void>(b.service.work());
        }
        CHECK_EQ(b.service.clockRaises(), 3U);
    }

    // a target reset again and again (a flash and the resets behind it, a test run boot by boot): slow for the first
    // milliseconds of every boot. Each boot is a halving of its own, not a target that stays slow: taken for one, the
    // wait doubled boot by boot and whole boots were read at half the clock.
    test(
      "a target reset again 120 ms, 400 ms, 900 ms behind the raise: the first wait for every "
      "boot");
    for(auto const boot : {120ms, 400ms, 900ms}) {
        Bench      b;
        auto const a = b.client("a");
        for(std::uint32_t round = 1; round != 7; ++round) {
            b.platform.target.accessTime = slow;
            CHECK(b.read(a, ram, 64).has_value());
            CHECK_EQ(b.platform.target.clockSteps, 1U);
            b.platform.target.accessTime = 0;
            static_cast<void>(b.service.work());
            b.platform.pass(100ms);
            static_cast<void>(b.service.work());
            CHECK_EQ(b.platform.target.clockSteps, 0U);
            CHECK_EQ(b.service.clockRaises(), round);
            b.platform.pass(boot);
            static_cast<void>(b.service.work());
        }
    }

    test("no client attached: the clock is left as it is");
    {
        Bench b;
        static_cast<void>(b.service.work());
        b.platform.pass(10s);
        static_cast<void>(b.service.work());
        CHECK_EQ(b.service.clockRaises(), 0U);
        CHECK_EQ(b.platform.speedLimits, 0U);
    }
    test(
      "the client that had the clock halved let go of the target before the wait was over: left as "
      "it is");
    {
        Bench      b;
        auto const a                 = b.client("a");
        b.platform.target.accessTime = slow;
        CHECK(b.read(a, ram, 1024).has_value());
        b.platform.target.accessTime = 0;
        static_cast<void>(b.service.work());
        CHECK(b.reply<W::Done>(a, W::Detach{}) != nullptr);
        auto const limits = b.platform.speedLimits;
        b.platform.pass(10s);
        static_cast<void>(b.service.work());
        CHECK_EQ(b.service.clockRaises(), 0U);
        CHECK_EQ(b.platform.speedLimits, limits);
    }
}

void eventQueue() {
    test("events nobody takes: the queue fills, the rest is counted");
    Bench      b;
    auto const s = b.client("a");
    for(unsigned i = 0; i != 40; ++i) {
        b.platform.core0.reset();
        CHECK(b.reply<CoreState>(s, W::CoreStatus{}) != nullptr);
    }
    CHECK_EQ(b.events().size(), Service<SimPlatform>::eventCapacity);
    CHECK(b.service.eventsLost() != 0);
}

}   // namespace

int main() {
    sessions();
    attach();
    debugKey();
    memory();
    clientLists();
    clientReadsOnce();
    resetFlag();
    resetFlagAndSlowAccess();
    core();
    resets();
    chipResets();
    runStartAndHealth();
    stuckBus();
    raw();
    link();
    release();
    haltingDebug();
    clockBack();
    eventQueue();
    return Kvasir::Test::report();
}
