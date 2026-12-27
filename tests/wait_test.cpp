// Waits that go on (src/kvasir_probe/core/Watch.hpp, and the Service's Wait request with waited()): what is waited
// for and which look ends it, then the request on the simulated platform - answered at once or later, by the value or
// by the time, by a target that stops answering, and what a wait on DHCSR does to the reset bit a client sees once.
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Swd/CortexM.hpp>
#include <kvasir/Util/StaticString.hpp>
#include <kvasir_probe/core/Service.hpp>
#include <kvasir_probe/core/Watch.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string_view>
#include <test_harness.hpp>
#include <variant>

namespace {

using namespace KvasirProbe;
namespace Scs = Kvasir::Swd::Scs;
namespace si  = mp_units::si;
using Kvasir::Test::test;
using std::chrono::microseconds;
using std::chrono::milliseconds;

constexpr std::uint32_t ram = SimPlatform::ramBase;
constexpr std::uint64_t all = ~std::uint64_t{};

// ---- what is waited for ------------------------------------------------------------------------------------------
constexpr ProbeTime start{microseconds{1000}};

constexpr W::Wait request(WaitFor       what,
                          std::uint64_t value,
                          std::uint64_t mask    = all,
                          std::uint8_t  size    = 4,
                          Millis        timeout = Millis{100}) {
    return W::Wait{.address = ram + 0x100,
                   .size    = size,
                   .mask    = mask,
                   .what    = what,
                   .value   = value,
                   .timeout = timeout};
}

constexpr Watch watch(WaitFor       what,
                      std::uint64_t value,
                      std::uint64_t mask = all,
                      std::uint8_t  size = 4) {
    return Watch::from(request(what, value, mask, size), 9, start).value_or(Watch{});
}

constexpr std::array<std::byte,
                     8>
bytesOf(std::uint64_t value) {
    std::array<std::byte, 8> out{};
    for(std::size_t i = 0; i != out.size(); ++i) {
        out[i] = static_cast<std::byte>((value >> (8U * i)) & 0xFFU);
    }
    return out;
}

// One look of `w` that reads `value`, `after` the wait began.
constexpr bool look(Watch&        w,
                    std::uint64_t value,
                    microseconds  after = microseconds{1}) {
    auto const bytes = bytesOf(value);
    return w.look(std::span{bytes}.first(w.size), start + after);
}

// The looks that read `values` one after the other: whether the last of them ended the wait as met.
template<std::size_t N>
constexpr bool metBy(Watch                w,
                     std::array<std::uint64_t,
                                N> const& values) {
    bool over{};
    for(auto const value : values) {
        if(over) { return false; }   // ended before the last
        over = look(w, value);
    }
    return over && w.met();
}

template<std::size_t N>
constexpr bool goesOn(Watch                w,
                      std::array<std::uint64_t,
                                 N> const& values) {
    for(auto const value : values) {
        if(look(w, value)) { return false; }
    }
    return true;
}

// what the wire does not allow
static_assert(!Watch::from(request(WaitFor::equal,
                                   1,
                                   all,
                                   0),
                           9,
                           start));
static_assert(!Watch::from(request(WaitFor::equal,
                                   1,
                                   all,
                                   9),
                           9,
                           start));
static_assert(Watch::from(request(WaitFor::equal,
                                  1,
                                  all,
                                  8),
                          9,
                          start));
static_assert(!Watch::from(request(static_cast<WaitFor>(5),
                                   1),
                           9,
                           start));
static_assert(watch(WaitFor::equal,
                    0xFF12,
                    0x00FF)
                  .value
                == 0x12,
              "compared under the mask");
static_assert(watch(WaitFor::equal,
                    1)
                .tag
              == 9);
static_assert(watch(WaitFor::equal,
                    1)
                .until
              == start + milliseconds{100});

// changed: another value than at the first look, whatever `value` says
static_assert(goesOn(watch(WaitFor::changed,
                           6),
                     std::array<std::uint64_t,
                                3>{5,
                                   5,
                                   5}));
static_assert(metBy(watch(WaitFor::changed,
                          5),
                    std::array<std::uint64_t,
                               3>{5,
                                  5,
                                  6}));
static_assert(goesOn(watch(WaitFor::changed,
                           0,
                           0xF0),
                     std::array<std::uint64_t,
                                2>{0x15,
                                   0x1A}),
              "a change the mask hides is none");
static_assert(metBy(watch(WaitFor::changed,
                          0,
                          0xF0),
                    std::array<std::uint64_t,
                               2>{0x15,
                                  0x25}));
// the others: at the first look already
static_assert(metBy(watch(WaitFor::equal,
                          5),
                    std::array<std::uint64_t,
                               1>{5}));
static_assert(goesOn(watch(WaitFor::equal,
                           5),
                     std::array<std::uint64_t,
                                2>{4,
                                   6}));
static_assert(metBy(watch(WaitFor::notEqual,
                          5),
                    std::array<std::uint64_t,
                               2>{5,
                                  4}));
static_assert(goesOn(watch(WaitFor::notEqual,
                           5),
                     std::array<std::uint64_t,
                                2>{5,
                                   5}));
static_assert(metBy(watch(WaitFor::below,
                          5),
                    std::array<std::uint64_t,
                               3>{6,
                                  5,
                                  4}));
static_assert(metBy(watch(WaitFor::above,
                          5),
                    std::array<std::uint64_t,
                               3>{4,
                                  5,
                                  6}));
// without a sign
static_assert(metBy(watch(WaitFor::above,
                          1),
                    std::array<std::uint64_t,
                               1>{0xFFFF'FFFF}));
static_assert(metBy(watch(WaitFor::above,
                          1,
                          all,
                          8),
                    std::array<std::uint64_t,
                               1>{0x8000'0000'0000'0000}));
static_assert(goesOn(watch(WaitFor::below,
                           1),
                     std::array<std::uint64_t,
                                1>{0xFFFF'FFFF}));
// the value is the bytes read, low byte first, and no more of them than its size
static_assert(metBy(watch(WaitFor::equal,
                          0x1234,
                          all,
                          2),
                    std::array<std::uint64_t,
                               1>{0xAB'1234}));
static_assert(metBy(watch(WaitFor::equal,
                          0x34,
                          all,
                          1),
                    std::array<std::uint64_t,
                               1>{0x1234}));
static_assert(metBy(watch(WaitFor::equal,
                          0x0807'0605'0403'0201,
                          all,
                          8),
                    std::array<std::uint64_t,
                               1>{0x0807'0605'0403'0201}));
static_assert(metBy(watch(WaitFor::equal,
                          0x30,
                          0xF0),
                    std::array<std::uint64_t,
                               1>{0x1234'5639}));

// the time
constexpr bool timeEnds() {
    auto w = watch(WaitFor::equal, 5);
    if(look(w, 4, milliseconds{100} - microseconds{1})) { return false; }
    if(!look(w, 4, milliseconds{100})) { return false; }   // at the time, not behind it
    if(w.met()) { return false; }
    W::Waited waited{};
    w.answerInto(waited);
    return !waited.met && waited.first == 4 && waited.last == 4 && waited.looks == 2
        && waited.waited == milliseconds{100};
}

static_assert(timeEnds());

constexpr bool metAtTheLastLook() {
    auto w = watch(WaitFor::equal, 5);
    if(look(w, 3)) { return false; }
    if(!look(w, 5, milliseconds{250})) { return false; }   // late, and as waited for: met
    W::Waited waited{};
    w.answerInto(waited);
    return waited.met && waited.first == 3 && waited.last == 5 && waited.looks == 2
        && waited.waited == milliseconds{250};
}

static_assert(metAtTheLastLook());

// which bit of a word the value shows to the client: DHCSR's reset bit is bit 25, bit 1 of the word's fourth byte
constexpr Watch at(std::uint32_t address,
                   std::uint8_t  size,
                   std::uint64_t mask) {
    return Watch::from(W::Wait{.address = address,
                               .size    = size,
                               .mask    = mask,
                               .what    = WaitFor::changed,
                               .value   = 0,
                               .timeout = Millis{1}},
                       1,
                       start)
      .value_or(Watch{});
}

constexpr std::uint32_t word = 0xE000'EDF0;
static_assert(at(word,
                 4,
                 all)
                .shows(word,
                       25));
static_assert(at(word,
                 4,
                 std::uint64_t{1} << 25U)
                .shows(word,
                       25));
static_assert(!at(word,
                  4,
                  ~(std::uint64_t{1} << 25U))
                 .shows(word,
                        25),
              "hidden by the mask");
static_assert(!at(word,
                  3,
                  all)
                 .shows(word,
                        25),
              "the value ends in front of the byte");
static_assert(at(word + 3,
                 1,
                 0x02)
                .shows(word,
                       25));
static_assert(!at(word + 3,
                  1,
                  0x01)
                 .shows(word,
                        25));
static_assert(!at(word + 4,
                  4,
                  all)
                 .shows(word,
                        25));
static_assert(at(word - 4,
                 8,
                 std::uint64_t{1} << 57U)
                .shows(word,
                       25),
              "bit 25 of the second word of eight bytes");
static_assert(!at(word - 4,
                  8,
                  std::uint64_t{1} << 25U)
                 .shows(word,
                        25));
static_assert(at(word,
                 4,
                 all)
                .shows(word,
                       0)
              && !at(word,
                     4,
                     all)
                    .shows(word,
                           32));

// ---- the request, on the simulated platform ----------------------------------------------------------------------
using Name = Kvasir::StaticString<Limit::name>;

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
        return answer;
    }

    template<typename R,
             typename Request>
    R const* reply(std::uint8_t   slot,
                   Request const& request) {
        auto const& a = ask(slot, request);
        return a.result ? std::get_if<R>(&*a.result) : nullptr;
    }

    std::uint8_t client(char const* name,
                        bool        attached = true) {
        auto const slot = service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{name}};
        CHECK(reply<W::Welcome>(slot, hello) != nullptr);
        if(attached) {
            CHECK(reply<W::Attached>(slot,
                                     W::Attach{.chip     = Chip::rp2350,
                                               .core     = 0,
                                               .speedCap = 25'000 * si::kilo<si::hertz>})
                  != nullptr);
        }
        return slot;
    }

    /// A Wait of the session in `slot`. True: it goes on - nothing is answered yet.
    bool wait(std::uint8_t  slot,
              std::uint32_t address,
              WaitFor       what,
              std::uint64_t value,
              Millis        timeout,
              std::uint64_t mask = all,
              std::uint8_t  size = 4) {
        ask(slot,
            W::Wait{.address = address,
                    .size    = size,
                    .mask    = mask,
                    .what    = what,
                    .value   = value,
                    .timeout = timeout});
        return service.waiting(slot);
    }

    /// The answer in `answer`, if it is a wait's.
    [[nodiscard]] W::Waited const* waited() const {
        return answer.result ? std::get_if<W::Waited>(&*answer.result) : nullptr;
    }

    [[nodiscard]] std::optional<Failure> refused() const {
        return answer.result ? std::nullopt : std::optional{answer.result.error().why};
    }

    std::optional<std::uint32_t> readWord(std::uint8_t  slot,
                                          std::uint32_t address) {
        W::Access access{};
        access.ops.push_back(
          AccessOp{.kind = AccessKind::read, .address = address, .size = 4, .value = 0});
        auto const* const accessed = reply<W::Accessed>(slot, access);
        if(accessed == nullptr || accessed->data.size() != 4) { return std::nullopt; }
        std::uint32_t v{};
        for(std::size_t i = 0; i != 4; ++i) {
            v |= std::to_integer<std::uint32_t>(accessed->data[i]) << (8U * i);
        }
        return v;
    }
};

void answeredAtOnce() {
    test("Wait: refused without a target, and for a value of no byte or of nine");
    Bench      b;
    auto const loose = b.client("loose", false);
    CHECK(!b.wait(loose, ram, WaitFor::changed, 0, Millis{100}));
    CHECK(b.refused() == Failure::notAttached);
    auto const a = b.client("a");
    CHECK(!b.wait(a, ram, WaitFor::changed, 0, Millis{100}, all, 0));
    CHECK(b.refused() == Failure::badRequest);
    CHECK(!b.wait(a, ram, WaitFor::changed, 0, Millis{100}, all, 9));
    CHECK(b.refused() == Failure::badRequest);
    CHECK(!b.wait(a, ram, std::bit_cast<WaitFor>(std::uint8_t{9}), 0, Millis{100}));
    CHECK(b.refused() == Failure::badRequest);

    test("Wait: a value that is as waited for is answered at once");
    b.platform.ram.setWord(ram + 0x100, 5);
    CHECK(!b.wait(a, ram + 0x100, WaitFor::equal, 5, Millis{1000}));
    auto const* waited = b.waited();
    CHECK(waited != nullptr && waited->met && waited->first == 5 && waited->last == 5
          && waited->looks == 1);
    CHECK_EQ(b.answer.tag, b.tag);

    test("Wait: no time to wait - one look, and the answer says it was not");
    CHECK(!b.wait(a, ram + 0x100, WaitFor::above, 5, Millis{0}));
    waited = b.waited();
    CHECK(waited != nullptr && !waited->met && waited->last == 5 && waited->looks == 1);
    CHECK(!b.wait(a,
                  ram + 0x100,
                  WaitFor::changed,
                  0,
                  Millis{0}));   // changed from what it is: never at once
    waited = b.waited();
    CHECK(waited != nullptr && !waited->met);

    test("Wait: one byte under a mask, two bytes across a word's end, eight bytes");
    b.platform.ram.setWord(ram + 0x100, 0x4433'2211);
    b.platform.ram.setWord(ram + 0x104, 0x8877'6655);
    CHECK(!b.wait(a, ram + 0x103, WaitFor::above, 3, Millis{1000}, 0x0F, 1));
    waited = b.waited();
    CHECK(waited != nullptr && waited->met && waited->last == 4);
    CHECK(!b.wait(a, ram + 0x103, WaitFor::below, 0x5545, Millis{1000}, all, 2));
    waited = b.waited();
    CHECK(waited != nullptr && waited->met && waited->last == 0x5544);
    CHECK(!b.wait(a, ram + 0x100, WaitFor::equal, 0x8877'6655'4433'2211, Millis{1000}, all, 8));
    waited = b.waited();
    CHECK(waited != nullptr && waited->met && waited->last == 0x8877'6655'4433'2211);
    CHECK(!b.service.waiting(a));
}

void goesOn() {
    test("Wait: a wait that goes on is answered by the look that sees the value");
    Bench      b;
    auto const a     = b.client("a");
    auto const other = b.client("other");
    b.platform.ram.setWord(ram + 0x100, 7);
    CHECK(b.wait(a, ram + 0x100, WaitFor::changed, 0, Millis{1000}));
    auto const waitTag = b.tag;
    W::Answer  later{};
    for(int i = 0; i != 3; ++i) { CHECK(!b.service.waited(a, later)); }
    CHECK(!b.service.waited(other, later));   // nobody waits there
    // the other client is served meanwhile, and what it writes is what is waited for
    CHECK(b.readWord(other, ram + 0x100) == 7U);
    CHECK(b.reply<W::Done>(other, W::Halt{}) != nullptr);
    CHECK(b.reply<W::Done>(other, W::Go{}) != nullptr);
    CHECK(!b.service.waited(a, later));
    W::Access write{};
    write.ops.push_back(
      AccessOp{.kind = AccessKind::writeWord, .address = ram + 0x100, .size = 0, .value = 8});
    CHECK(b.reply<W::Accessed>(other, write) != nullptr);
    CHECK(b.service.waiting(a));
    CHECK(b.service.waited(a, later));
    CHECK_EQ(later.tag, waitTag);
    auto const* const waited = later.result ? std::get_if<W::Waited>(&*later.result) : nullptr;
    CHECK(waited != nullptr && waited->met && waited->first == 7 && waited->last == 8
          && waited->looks == 6 && waited->waited > ProbeTime{});
    CHECK(!b.service.waiting(a));
    CHECK(!b.service.waited(a, later));   // answered once

    test("Wait: the time runs out - the answer says what the value was last");
    CHECK(b.wait(a, ram + 0x100, WaitFor::equal, 99, Millis{20}));
    b.platform.wait(milliseconds{19});
    CHECK(!b.service.waited(a, later));
    b.platform.ram.setWord(ram + 0x100, 9);
    b.platform.wait(milliseconds{1});
    CHECK(b.service.waited(a, later));
    auto const* const late = later.result ? std::get_if<W::Waited>(&*later.result) : nullptr;
    CHECK(late != nullptr && !late->met && late->first == 8 && late->last == 9 && late->looks == 3
          && late->waited >= milliseconds{20} && late->waited < milliseconds{21});
    CHECK_EQ(later.tag, b.tag);

    test("Wait: a target that stops answering ends the wait with that failure");
    b.service.drainEvents([](auto const&) {});
    CHECK(b.wait(a, ram + 0x100, WaitFor::changed, 0, Millis{1000}));
    b.platform.target.absent = true;
    CHECK(b.service.waited(a, later));
    CHECK(!later.result && later.result.error().why == Failure::noAnswer);
    CHECK_EQ(later.tag, b.tag);
    CHECK(!b.service.waiting(a));
    bool lost{};
    b.service.drainEvents([&](Service<SimPlatform>::Event const& e) {
        auto const* const event = std::get_if<W::TargetEvent>(&e.body);
        lost = lost || (event != nullptr && event->what == TargetChange::linkLost);
    });
    CHECK(lost);

    test("Wait: a target that does not answer the first look - refused, and nothing waits");
    CHECK(!b.wait(a, ram + 0x100, WaitFor::changed, 0, Millis{1000}));
    CHECK(b.refused() == Failure::noAnswer);
    CHECK(!b.service.waited(a, later));
    b.platform.target.absent = false;

    test("Wait: a client that leaves waits no more, and the next in its place never did");
    CHECK(b.wait(a, ram + 0x100, WaitFor::changed, 0, Millis{1000}));
    b.service.close(a);
    CHECK(!b.service.waiting(a));
    CHECK(!b.service.waited(a, later));
    auto const next = b.client("next");
    CHECK_EQ(next, a);
    CHECK(!b.service.waiting(next));
    CHECK(b.readWord(next, ram + 0x100) == 9U);
}

void resetBit() {
    namespace Dhcsr = Scs::Dhcsr;
    test("a wait for DHCSR's reset bit: its answer shows the bit, and the client has seen it");
    Bench      b;
    auto const a     = b.client("a");
    auto const other = b.client("other");
    static_cast<void>(b.readWord(a, Scs::dhcsr));   // what the attach left of a reset: seen
    static_cast<void>(b.readWord(other, Scs::dhcsr));
    CHECK(b.wait(a, Scs::dhcsr, WaitFor::notEqual, 0, Millis{1000}, Dhcsr::sResetSt));
    W::Answer later{};
    CHECK(!b.service.waited(a, later));
    b.platform.core0.reset();
    CHECK(b.service.waited(a, later));
    auto const* const waited = later.result ? std::get_if<W::Waited>(&*later.result) : nullptr;
    CHECK(waited != nullptr && waited->met && waited->first == 0
          && waited->last == Dhcsr::sResetSt);
    auto const mine = b.readWord(a, Scs::dhcsr);
    CHECK(mine && (*mine & Dhcsr::sResetSt) == 0);   // once: the answer was it
    auto const theirs = b.readWord(other, Scs::dhcsr);
    CHECK(theirs && (*theirs & Dhcsr::sResetSt) != 0);   // the other client's own

    test("a wait for another bit of DHCSR leaves the reset bit to the client's next read");
    CHECK(b.wait(a, Scs::dhcsr, WaitFor::notEqual, 0, Millis{1000}, Dhcsr::sHalt));
    b.platform.core0.reset();
    for(int i = 0; i != 3; ++i) { CHECK(!b.service.waited(a, later)); }
    b.platform.core0.halted = true;
    CHECK(b.service.waited(a, later));
    auto const* const halted = later.result ? std::get_if<W::Waited>(&*later.result) : nullptr;
    CHECK(halted != nullptr && halted->met && halted->last == Dhcsr::sHalt);
    auto const first = b.readWord(a, Scs::dhcsr);
    CHECK(first && (*first & Dhcsr::sResetSt) != 0);
    auto const second = b.readWord(a, Scs::dhcsr);
    CHECK(second && (*second & Dhcsr::sResetSt) == 0);

    test("a wait that ends by its time shows the bit too: seen");
    b.platform.core0.halted = false;
    CHECK(b.wait(a, Scs::dhcsr, WaitFor::equal, Dhcsr::sHalt, Millis{5}));
    b.platform.core0.reset();
    b.platform.wait(milliseconds{5});
    CHECK(b.service.waited(a, later));
    auto const* const timedOut = later.result ? std::get_if<W::Waited>(&*later.result) : nullptr;
    CHECK(timedOut != nullptr && !timedOut->met && (timedOut->last & Dhcsr::sResetSt) != 0);
    auto const after = b.readWord(a, Scs::dhcsr);
    CHECK(after && (*after & Dhcsr::sResetSt) == 0);
}

}   // namespace

int main() {
    answeredAtOnce();
    goesOn();
    resetBit();
    return Kvasir::Test::report();
}
