// The profiler (src/kvasir_probe/core/ProfileTable.hpp, Profiler.hpp) and the Service's profile requests.
//
// The table and the profile itself run on a scripted target here - a function that hands out the addresses a test
// chose, and counts what it handed out: every count told must add up to exactly that, whatever the client's stream
// does (takes everything, takes nothing for a while, takes a block at a time). The clock is a number the test moves.
// The requests then run on the simulated platform: its cores hand out a program counter that moves with every read.
#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Swd/CortexM.hpp>
#include <kvasir/Util/StaticString.hpp>
#include <kvasir/Util/StaticVector.hpp>
#include <kvasir_probe/core/ProfileTable.hpp>
#include <kvasir_probe/core/Profiler.hpp>
#include <kvasir_probe/core/Service.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <map>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string_view>
#include <support/ProbeTestClient.hpp>
#include <test_harness.hpp>
#include <utility>
#include <variant>
#include <vector>

namespace {

using namespace KvasirProbe;
namespace Scs = Kvasir::Swd::Scs;
namespace si  = mp_units::si;
using Kvasir::Test::test;
using std::chrono::microseconds;
using std::chrono::milliseconds;

// (core, address) -> how often
using Counts = std::map<std::pair<std::uint8_t, std::uint32_t>, std::uint64_t>;

// ---- the table -------------------------------------------------------------------------------------------------
using SmallTable = ProfileTable<16>;
static_assert(SmallTable::capacity == 12);

// Everything the walk hands out of `table`, five entries at a time, core 0 then core 1.
template<typename Table>
Counts walk(Table& table) {
    Counts out;
    for(std::uint8_t core = 0; core != 2; ++core) {
        table.rewind();
        while(true) {
            Kvasir::StaticVector<PcCount, 5> part{};
            table.take(core, part);
            for(auto const& entry : part) {
                CHECK(!out.contains({core, entry.pc}));   // every address once
                out[{core, entry.pc}] = entry.count;
            }
            if(part.empty()) { break; }
        }
        CHECK(table.walked());
    }
    return out;
}

void table() {
    test("table: counts by address and core");
    SmallTable t{};
    CHECK(t.empty() && t.room() == 12);
    CHECK(t.add(0, 0x1000'0100));
    CHECK(t.add(0, 0x1000'0100));
    CHECK(t.add(0, 0x1000'0102));
    CHECK(t.add(1, 0x1000'0100));   // the other core's is another address
    CHECK(t.add(1, 0x1000'0100));
    CHECK(t.add(1, 0x1000'0100));
    CHECK(t.add(0, 0));   // an address like any other
    CHECK_EQ(t.used(), 4U);
    CHECK_EQ(t.room(), 8U);
    auto const told = walk(t);
    CHECK((told
           == Counts{
             {{0, 0x1000'0100}, 2},
             {{0, 0x1000'0102}, 1},
             {{1, 0x1000'0100}, 3},
             {          {0, 0}, 1}
    }));

    test("table: a walk goes on where it stopped, and again after a rewind");
    CHECK((walk(t) == told));

    test("table: at its capacity a new address is refused, a known one counted");
    for(std::uint32_t i = 0; t.room() != 0; ++i) { CHECK(t.add(0, 0x2000'0000U + (2U * i))); }
    CHECK_EQ(t.used(), SmallTable::capacity);
    auto const samplesRoom = t.samplesRoom();
    CHECK(!t.add(0, 0x3000'0000));
    CHECK(!t.add(1, 0x1000'0102));
    CHECK_EQ(t.samplesRoom(), samplesRoom);   // what is refused is no sample the table took
    CHECK(t.add(1, 0x1000'0100));
    CHECK_EQ(t.samplesRoom(), samplesRoom - 1U);
    CHECK_EQ(t.used(), SmallTable::capacity);
    auto const full = walk(t);
    CHECK_EQ(full.size(), SmallTable::capacity);
    CHECK((full.at({1, 0x1000'0100}) == 4 && full.at({0, 0x2000'0000}) == 1));
    CHECK(!full.contains({0, 0x3000'0000}));

    test("table: cleared, it is empty, its walk at the beginning, and takes everything again");
    CHECK(t.walked());
    t.clear();
    CHECK(!t.walked());
    CHECK(t.empty() && t.room() == SmallTable::capacity && walk(t).empty());
    CHECK(t.add(0, 0x3000'0000));
    CHECK((walk(t)
           == Counts{
             {{0, 0x3000'0000}, 1}
    }));

    test("table: addresses that fall onto one slot are kept apart");
    // twelve addresses in sixteen slots (the top four bits of address * 0x9E3779B1): the eleventh and the twelfth
    // fall onto the slots of the second and the third
    SmallTable crowded{};
    Counts     expected;
    for(std::uint32_t i = 0; i != SmallTable::capacity; ++i) {
        auto const pc = 0x1000'0000U + (0x40U * i);
        for(std::uint32_t n = 0; n != i + 1U; ++n) { CHECK(crowded.add(0, pc)); }
        expected[{0, pc}] = i + 1U;
    }
    CHECK((walk(crowded) == expected));

    test("table: one core's search for an address passes the other core's count of it");
    // 0x1000'0100 begins in slot 4 for core 0 and in slot 14 for core 1. Six other addresses of core 1 that begin in
    // slot 14 lie in 14, 15, 0, 1, 2, 3: core 1's 0x1000'0100, added behind them, is looked for along them and meets
    // core 0's count of the same address in slot 4 - which is not its own
    static constexpr std::array<std::uint32_t, 6> inFront{0x2000'000AU,
                                                          0x2000'002CU,
                                                          0x2000'0034U,
                                                          0x2000'0056U,
                                                          0x2000'0078U,
                                                          0x2000'009AU};
    SmallTable                                    passing{};
    Counts                                        passed{
      {{0, 0x1000'0100}, 1},
      {{1, 0x1000'0100}, 2}
    };
    CHECK(passing.add(0, 0x1000'0100));
    for(auto const pc : inFront) {
        CHECK(passing.add(1, pc));
        passed[{1, pc}] = 1;
    }
    CHECK(passing.add(1, 0x1000'0100));
    CHECK(passing.add(1, 0x1000'0100));
    CHECK_EQ(passing.used(), 8U);
    CHECK((walk(passing) == passed));

    test(
      "table: at the most samples it takes it refuses every one, and takes them again once "
      "cleared");
    ProfileTable<16, 5> low{};
    static_assert(ProfileTable<16, 5>::samplesMax == 5 && SmallTable::samplesMax == 0x7FFF);
    CHECK_EQ(low.samplesRoom(), 5U);
    for(int n = 0; n != 3; ++n) { CHECK(low.add(1, 0x1000'0100)); }
    CHECK(low.add(0, 0x1000'0100));
    CHECK_EQ(low.samplesRoom(), 1U);
    CHECK(low.add(1, 0x1000'0102));
    CHECK_EQ(low.samplesRoom(), 0U);
    CHECK(!low.add(1, 0x1000'0100));   // a known address
    CHECK(!low.add(0, 0x1000'0104));   // a new one: it takes no slot
    CHECK_EQ(low.used(), 3U);
    CHECK((walk(low)
           == Counts{
             {{1, 0x1000'0100}, 3},
             {{0, 0x1000'0100}, 1},
             {{1, 0x1000'0102}, 1}
    }));
    low.clear();
    CHECK(low.empty() && low.samplesRoom() == 5U);
    CHECK(low.add(0, 0x1000'0104));
    CHECK((walk(low)
           == Counts{
             {{0, 0x1000'0104}, 1}
    }));

    test("table: one address on either core counts to all the samples a table takes, exactly");
    ProfileTable<16> spinning{};
    for(std::uint32_t n = 0; n != SmallTable::samplesMax - 1U; ++n) {
        CHECK(spinning.add(1, 0x1000'0100));
    }
    CHECK(spinning.add(0, 0x1000'0100));
    CHECK(!spinning.add(1, 0x1000'0100));
    CHECK((walk(spinning)
           == Counts{
             {{0, 0x1000'0100},                           1},
             {{1, 0x1000'0100}, SmallTable::samplesMax - 1U}
    }));
}

void footprint() {
    // The probe's RAM: two tables of 2048 slots are its largest object behind the stream ring. A slot is an address and
    // sixteen bits, and beside the tables a profile keeps one burst and one block of counts, not a copy of either.
    test(
      "a table costs six bytes a slot, a profile one burst and one block of counts beside its two");
    constexpr std::size_t slots{2048};
    constexpr std::size_t table{slots * (sizeof(std::uint32_t) + sizeof(std::uint16_t))};
    constexpr std::size_t counters{3U * sizeof(std::size_t)};
    CHECK(sizeof(ProfileTable<slots>) <= table + counters);
    CHECK(sizeof(Profiler<slots>) <= (2U * sizeof(ProfileTable<slots>)) + sizeof(W::ProfileSamples)
                                       + sizeof(W::ProfileCounts) + 256U);
}

// ---- the profile on a scripted target ----------------------------------------------------------------------------
using Small                 = Profiler<512>;   // 384 addresses a table: a burst and a half
constexpr std::size_t burst = Small::burst;

// What is sampled: the addresses of `program` one after the other, on core 1 `core1Offset` further.
struct Target {
    static constexpr std::uint32_t core1Offset{0x0010'0000};

    std::vector<std::uint32_t> program{0x1000'0100};
    bool                       answers{true};
    microseconds               burstTakes{0};
    ProbeTime*                 clock{};

    std::size_t               at{};
    std::vector<std::uint8_t> bursts{};   // the core of each
    Counts                    taken{};    // what was handed out with an address
    std::uint64_t             none{};     // and without

    bool operator()(std::uint8_t             core,
                    std::span<std::uint32_t> pcs) {
        if(!answers) { return false; }
        bursts.push_back(core);
        for(auto& pc : pcs) {
            auto const next = program[at++ % program.size()];
            if(next == Small::noAddress) {
                pc = next;
                ++none;
            } else {
                pc = next + (core == 0 ? 0U : core1Offset);
                ++taken[{core, pc}];
            }
        }
        if(clock != nullptr) { *clock += burstTakes; }
        return true;
    }
};

// The client's stream: what it was told, and how many more blocks it has room for.
struct Told {
    std::size_t room{~std::size_t{}};

    Counts                         counts{};
    std::vector<W::ProfileSamples> bursts{};
    std::vector<ProbeTime>         burstAt{};
    std::optional<W::ProfileEnded> ended{};
    ProbeTime                      endedAt{};
    std::size_t                    blocks{};
    std::size_t                    longest{};
    std::vector<std::uint32_t>     runs{};
    bool                           afterEnd{};   // something came behind the end

    bool take(std::uint32_t run) {
        if(room == 0) { return false; }
        --room;
        ++blocks;
        runs.push_back(run);
        afterEnd = afterEnd || ended.has_value();
        return true;
    }

    bool operator()(W::ProfileCounts const& block,
                    ProbeTime) {
        if(!take(block.run)) { return false; }
        longest = std::max(longest, block.counts.size());
        CHECK(!block.counts.empty());
        for(auto const& entry : block.counts) {
            CHECK(entry.count != 0);
            counts[{block.core, entry.pc}] += entry.count;
        }
        return true;
    }

    bool operator()(W::ProfileSamples const& block,
                    ProbeTime                at) {
        if(!take(block.run)) { return false; }
        bursts.push_back(block);
        burstAt.push_back(at);
        return true;
    }

    bool operator()(W::ProfileEnded const& block,
                    ProbeTime              at) {
        if(!take(block.run)) { return false; }
        ended   = block;
        endedAt = at;
        return true;
    }

    [[nodiscard]] std::uint64_t sum() const {
        std::uint64_t all{};
        for(auto const& [where, count] : counts) { all += count; }
        return all;
    }
};

struct Run {
    Small     profiler{};
    Target    target{};
    Told      told{};
    ProbeTime now{microseconds{1000}};

    Run() { target.clock = &now; }

    bool step() {
        return profiler.step(target, [this] { return now; });
    }

    bool tell() { return profiler.tell(told, now); }

    /// Steps until `bursts` more bursts were taken, each `apart` after the one before, the stream read behind each.
    void sample(std::size_t  bursts,
                microseconds apart = microseconds{500}) {
        auto const until = target.bursts.size() + bursts;
        for(unsigned tries = 0; target.bursts.size() != until && tries != 100'000; ++tries) {
            static_cast<void>(step());
            static_cast<void>(tell());
            now += apart;
        }
        CHECK_EQ(target.bursts.size(), until);
    }

    /// Stopped, and everything told: the end's block.
    W::ProfileEnded finish() {
        static_cast<void>(profiler.stop(now));
        static_cast<void>(tell());
        CHECK(told.ended.has_value());
        CHECK(!told.afterEnd);
        CHECK(!profiler.busy());
        return told.ended.value_or(W::ProfileEnded{});
    }
};

void counts() {
    test("counts: nothing is told before a table is due, then every sample is in a count");
    Run r;
    r.target.program = {0x1000'0100, 0x1000'0102, 0x1000'0102, 0x1000'0200, Small::noAddress};
    CHECK(!r.profiler.busy() && !r.step() && !r.tell());
    CHECK_EQ(r.profiler.start(7, 0b01, ProfileMode::counts, Millis{0}, r.now), 1U);
    CHECK(r.profiler.busy() && r.profiler.sampling() && r.profiler.owner() == 7);
    for(int i = 0; i != 10; ++i) {
        CHECK(r.step());
        CHECK(
          !r.tell());   // 10 bursts in 10 ms: the table is not 100 ms old, and three addresses fill nothing
        r.now += milliseconds{1};
    }
    CHECK_EQ(r.told.blocks, 0U);

    test("counts: a table 100 ms old is told while the other is filled");
    r.now += milliseconds{90};
    CHECK(r.step());   // the 11th burst is the other table's first
    CHECK(r.tell());
    CHECK_EQ(r.told.blocks, 1U);
    CHECK_EQ(r.told.sum(), 10U * burst / 5U * 4U);
    CHECK(!r.tell());   // told once

    test("counts: the end tells the rest, then the totals");
    auto const ended = r.finish();
    CHECK((r.told.counts == r.target.taken));
    CHECK((ended.run == 1 && ended.why == ProfileEnd::stopped && ended.cores.size() == 1));
    auto const& core0 = ended.cores[0];
    CHECK((core0.core == 0 && core0.samples == 11U * burst && core0.none == r.target.none
           && core0.uncounted == 0 && core0.failed == 0));
    CHECK_EQ(core0.samples, core0.none + r.told.sum());
    CHECK(ended.lasted == milliseconds{100});
    CHECK(r.told.endedAt == r.now);
    CHECK(!r.step() && !r.tell());

    test("counts: the next profile begins empty, with the next number");
    Run again;
    again.target.program = {0x2000'0000};
    static_cast<void>(again.profiler.start(1, 0b01, ProfileMode::counts, Millis{0}, again.now));
    again.sample(3);
    static_cast<void>(again.finish());
    again.told           = Told{};
    again.target         = Target{};
    again.target.clock   = &again.now;
    again.target.program = {0x3000'0000};
    CHECK_EQ(again.profiler.start(2, 0b01, ProfileMode::counts, Millis{0}, again.now), 2U);
    CHECK_EQ(again.profiler.owner(), 2);
    again.sample(2);
    auto const second = again.finish();
    CHECK((second.run == 2 && again.told.counts == again.target.taken
           && second.cores[0].samples == 2U * burst));
    CHECK((again.told.runs == std::vector<std::uint32_t>(again.told.blocks, 2U)));

    test("counts: a table with room for exactly one more burst of new addresses is not due yet");
    Run fits;
    fits.target.program.clear();
    for(std::uint32_t i = 0; i != Small::Table::capacity - burst; ++i) {
        fits.target.program.push_back(0x1000'0000U + (2U * i));
    }
    static_cast<void>(fits.profiler.start(1, 0b01, ProfileMode::counts, Millis{0}, fits.now));
    fits.sample(2);   // 144 addresses, twice: a burst of 240 new ones would still fit
    CHECK_EQ(fits.told.blocks, 0U);

    test("counts: a table is as old as its first count - samples without an address do not age it");
    Run slept;
    slept.target.program = {Small::noAddress};
    static_cast<void>(slept.profiler.start(1, 0b01, ProfileMode::counts, Millis{0}, slept.now));
    slept.sample(2, milliseconds{45});   // 90 ms asleep
    slept.target.program = {0x1000'0100};
    slept.sample(1, milliseconds{20});   // the first address 90 ms after the start
    CHECK(slept.step());   // 110 ms after the start, 20 ms after that address: a burst
    CHECK(!slept.tell());
    CHECK_EQ(slept.told.blocks, 0U);
    slept.now += milliseconds{80};
    CHECK(slept.step());   // 100 ms after the address
    CHECK(slept.tell());
    CHECK_EQ(slept.told.sum(), 2U * burst);
}

void fewAddresses() {
    test(
      "counts: a table that took all the samples it counts is told, whatever its age - none goes "
      "uncounted");
    // 160 samples of a burst have the one address, 80 have none and take no room: two bursts leave 180 of the 500, too
    // few for a burst that has an address in every sample
    Profiler<512, (2 * burst) + 20> profiler{};
    Target                          target{};
    Told                            told{};
    ProbeTime const                 now{microseconds{1000}};   // it does not move: never by age
    auto const                      clock = [&now] { return now; };
    target.program                        = {0x1000'0100, 0x1000'0100, Small::noAddress};
    static_cast<void>(profiler.start(1, 0b01, ProfileMode::counts, Millis{0}, now));
    for(int i = 0; i != 2; ++i) {
        CHECK(profiler.step(target, clock));
        CHECK(!profiler.tell(told, now));
    }
    CHECK(profiler.step(target, clock));   // into the other table
    CHECK(profiler.tell(told, now));
    CHECK_EQ(told.sum(), 2U * (burst / 3U * 2U));
    for(int i = 0; i != 40; ++i) {
        CHECK(profiler.step(target, clock));
        static_cast<void>(profiler.tell(told, now));
    }

    test("counts: a stream that takes nothing - sampling waits, and still nothing goes uncounted");
    told.room = 0;
    for(int i = 0; i != 20; ++i) {
        static_cast<void>(profiler.step(target, clock));
        CHECK(!profiler.tell(told, now));
    }
    CHECK(!profiler.step(target, clock));
    told.room = ~std::size_t{};
    static_cast<void>(profiler.stop(now));
    CHECK(profiler.tell(told, now));
    auto const ended = told.ended.value_or(W::ProfileEnded{});
    CHECK((ended.cores.size() == 1 && ended.cores[0].uncounted == 0
           && ended.cores[0].samples == target.bursts.size() * burst
           && ended.cores[0].none == target.none));
    CHECK((told.counts == target.taken));

    test(
      "counts: a table with room for exactly one more burst of samples is not due yet, one sample "
      "less and it is");
    auto const burstsInOne = []<std::uint16_t SamplesMax>() {
        Profiler<512, SamplesMax> spun{};
        Target                    one{};   // one address in every sample
        Told                      counted{};
        ProbeTime const           at{microseconds{1000}};
        counted.room = 1;
        static_cast<void>(spun.start(1, 0b01, ProfileMode::counts, Millis{0}, at));
        unsigned bursts{};
        while(!spun.tell(counted, at) && bursts != 100) {
            CHECK(spun.step(one, [&at] { return at; }));
            ++bursts;
        }
        counted.room = ~std::size_t{};
        static_cast<void>(spun.stop(at));
        static_cast<void>(spun.tell(counted, at));
        CHECK((counted.ended && counted.ended->cores[0].uncounted == 0));
        CHECK((counted.counts == one.taken));
        return bursts - 1U;   // the last went into the other table
    };
    CHECK_EQ(burstsInOne.template operator()<3 * burst>(), 3U);
    CHECK_EQ(burstsInOne.template operator()<(3 * burst) - 1>(), 2U);
}

void manyAddresses() {
    test(
      "counts: more addresses than a table holds - the tables take turns, no sample goes "
      "uncounted");
    Run r;
    r.target.program.clear();
    for(std::uint32_t i = 0; i != 5000; ++i) {
        r.target.program.push_back(0x1000'0000U + (2U * i));
    }
    static_cast<void>(r.profiler.start(1, 0b01, ProfileMode::counts, Millis{0}, r.now));
    r.sample(40, microseconds{10});   // 9600 samples in 400 us: never by age
    CHECK(r.told.blocks >= 40U * burst / Limit::profileCounts - 4U);
    CHECK_EQ(r.told.longest, Limit::profileCounts);
    auto const ended = r.finish();
    CHECK((r.told.counts == r.target.taken));
    CHECK((ended.cores[0].samples == 40U * burst && ended.cores[0].uncounted == 0));

    test(
      "counts: a stream that takes nothing - sampling waits with two tables full, and loses "
      "nothing");
    Run held;
    held.target.program = r.target.program;
    held.told.room      = 0;
    static_cast<void>(held.profiler.start(1, 0b01, ProfileMode::counts, Millis{0}, held.now));
    CHECK(held.step());    // 240 addresses: no room for another burst of new ones
    CHECK(!held.tell());   // nothing is due
    CHECK(held.step());    // the other table
    CHECK(!held.tell());   // the first is due and the stream takes nothing
    for(int i = 0; i != 5; ++i) {
        held.now += milliseconds{200};
        CHECK(!held.step());
        CHECK(!held.tell());
    }
    CHECK_EQ(held.target.bursts.size(), 2U);

    test("counts: a block at a time - the same block is offered until it is taken");
    held.told.room = 1;
    CHECK(held.tell());
    CHECK_EQ(held.told.sum(), Limit::profileCounts);
    CHECK(!held.step());   // the table is not told yet
    held.told.room = 1;
    CHECK(held.tell());
    CHECK_EQ(held.told.sum(), burst);
    CHECK(!held.tell());   // that was the table's last block
    held.told.room = ~std::size_t{};
    static_cast<void>(held.tell());
    CHECK(held.step());   // the first table is free again
    CHECK_EQ(held.target.bursts.size(), 3U);
    static_cast<void>(held.finish());
    CHECK((held.told.counts == held.target.taken));

    test("counts: the end's block waits for room like any other");
    Run late;
    static_cast<void>(late.profiler.start(1, 0b01, ProfileMode::counts, Millis{0}, late.now));
    late.sample(1);
    late.told.room = 1;
    static_cast<void>(late.profiler.stop(late.now));
    CHECK(late.tell());   // the counts
    CHECK(!late.told.ended && late.profiler.busy() && !late.profiler.sampling());
    CHECK(!late.step());
    late.told.room = 1;
    CHECK(late.tell());
    CHECK(late.told.ended && !late.profiler.busy());
}

void cores() {
    test("two cores: a burst each in turn, each core's counts and totals its own");
    Run r;
    r.target.program = {0x1000'0100, 0x1000'0102};
    static_cast<void>(r.profiler.start(1, 0b11, ProfileMode::counts, Millis{0}, r.now));
    r.sample(6);
    CHECK((r.target.bursts == std::vector<std::uint8_t>{0, 1, 0, 1, 0, 1}));
    auto const ended = r.finish();
    CHECK((r.told.counts == r.target.taken));
    CHECK_EQ(r.told.counts.size(), 4U);
    CHECK((r.told.counts.at({1, 0x1000'0100 + Target::core1Offset}) == 3U * burst / 2U));
    CHECK((ended.cores.size() == 2 && ended.cores[0].core == 0 && ended.cores[1].core == 1
           && ended.cores[0].samples == 3U * burst && ended.cores[1].samples == 3U * burst));

    test("the second core alone");
    Run one;
    static_cast<void>(one.profiler.start(1, 0b10, ProfileMode::counts, Millis{0}, one.now));
    one.sample(3);
    CHECK((one.target.bursts == std::vector<std::uint8_t>{1, 1, 1}));
    auto const second = one.finish();
    CHECK((second.cores.size() == 1 && second.cores[0].core == 1
           && second.cores[0].samples == 3U * burst));
    CHECK((one.told.counts == one.target.taken));
}

void samples() {
    test(
      "samples: a burst is a block, in the order sampled, with when it began and how long it took");
    Run r;
    r.target.program    = {0x1000'0100, 0x1000'0102, Small::noAddress, 0x1000'0106, 0x1000'0108};
    r.target.burstTakes = microseconds{480};
    r.told.room         = 0;
    static_cast<void>(r.profiler.start(1, 0b01, ProfileMode::samples, Millis{0}, r.now));
    auto const began = r.now;
    CHECK(r.step());
    CHECK(r.now == began + microseconds{480});

    test("samples: the next burst waits until the block is on its way");
    for(int i = 0; i != 3; ++i) {
        CHECK(!r.step());
        CHECK(!r.tell());
        r.now += milliseconds{150};
    }
    CHECK_EQ(r.target.bursts.size(), 1U);
    r.told.room = 1;
    CHECK(r.tell());
    CHECK_EQ(r.told.bursts.size(), 1U);
    auto const& first = r.told.bursts[0];
    CHECK((first.run == 1 && first.core == 0 && first.took == microseconds{480}
           && first.pcs.size() == burst));
    CHECK(r.told.burstAt[0] == began);
    bool inOrder = true;
    for(std::size_t i = 0; i != first.pcs.size(); ++i) {
        inOrder = inOrder && first.pcs[i] == r.target.program[i % r.target.program.size()];
    }
    CHECK(inOrder);
    CHECK(r.step());
    CHECK_EQ(r.target.bursts.size(), 2U);

    test("samples: the end comes behind the last burst, and counts what had no address");
    r.told.room      = ~std::size_t{};
    auto const ended = r.finish();
    CHECK_EQ(r.told.bursts.size(), 2U);
    CHECK((r.told.bursts[1].pcs[0] == r.target.program[burst % 5U]));
    CHECK((ended.cores[0].samples == 2U * burst && ended.cores[0].none == r.target.none
           && ended.cores[0].uncounted == 0));
    CHECK(r.told.counts.empty());

    test("samples: two cores in turn");
    Run two;
    static_cast<void>(two.profiler.start(1, 0b11, ProfileMode::samples, Millis{0}, two.now));
    two.sample(4);
    static_cast<void>(two.finish());
    CHECK_EQ(two.told.bursts.size(), 4U);
    CHECK((two.told.bursts[0].core == 0 && two.told.bursts[1].core == 1
           && two.told.bursts[2].core == 0 && two.told.bursts[3].core == 1));
    CHECK((two.told.bursts[1].pcs[0] == 0x1000'0100 + Target::core1Offset));
}

void ends() {
    test("a time asked for: over at that time, to the microsecond, whenever the step comes");
    Run r;
    static_cast<void>(r.profiler.start(1, 0b01, ProfileMode::counts, Millis{50}, r.now));
    auto const began = r.now;
    r.sample(4, milliseconds{10});
    r.now = began + milliseconds{50} - microseconds{1};
    CHECK(r.step());
    CHECK(r.profiler.sampling());
    CHECK_EQ(r.target.bursts.size(), 5U);
    r.now = began + milliseconds{73};
    CHECK(r.step());   // the end, not a burst
    CHECK_EQ(r.target.bursts.size(), 5U);
    CHECK(!r.profiler.sampling() && r.profiler.busy());
    CHECK(r.tell());
    CHECK(r.told.ended && r.told.ended->why == ProfileEnd::timeUp);
    CHECK(r.told.ended && r.told.ended->lasted == milliseconds{50});
    CHECK(r.told.endedAt == began + milliseconds{50});
    CHECK((r.told.counts == r.target.taken));
    CHECK(!r.profiler.busy());

    test("a time asked for: the step at that very microsecond is the end, not one burst more");
    Run exact;
    static_cast<void>(exact.profiler.start(1, 0b01, ProfileMode::counts, Millis{50}, exact.now));
    exact.now += milliseconds{50};
    CHECK(exact.step());
    CHECK(!exact.profiler.sampling());
    CHECK_EQ(exact.target.bursts.size(), 0U);

    test("stopped twice: the same profile, one end");
    Run twice;
    CHECK_EQ(twice.profiler.start(1, 0b01, ProfileMode::counts, Millis{0}, twice.now), 1U);
    twice.sample(1);
    twice.told.room = 0;
    CHECK_EQ(twice.profiler.stop(twice.now), 1U);
    auto const stoppedAt = twice.now;
    twice.now += milliseconds{5};
    CHECK_EQ(twice.profiler.stop(twice.now), 1U);
    twice.told.room = ~std::size_t{};
    CHECK(twice.tell());
    CHECK((twice.told.ended && twice.told.ended->why == ProfileEnd::stopped
           && twice.told.endedAt == stoppedAt));

    test("a burst the target does not answer: counted, and tried again 10 ms later");
    Run dead;
    static_cast<void>(dead.profiler.start(1, 0b11, ProfileMode::counts, Millis{0}, dead.now));
    dead.target.answers = false;
    CHECK(dead.step());    // tried
    CHECK(!dead.step());   // not at once
    dead.now += milliseconds{10} - microseconds{1};
    CHECK(!dead.step());
    dead.now += microseconds{1};
    CHECK(dead.step());   // the other core's turn, and it fails too
    dead.now += milliseconds{10};
    dead.target.answers = true;
    CHECK(dead.step());
    CHECK_EQ(dead.target.bursts.size(), 1U);
    auto const ended = dead.finish();
    CHECK((ended.cores[0].failed + ended.cores[1].failed == 2 && ended.cores[0].failed == 1));
    CHECK((ended.cores[0].samples + ended.cores[1].samples == burst));
    CHECK((dead.told.counts == dead.target.taken));

    test("dropped: nothing more is sampled or told, and the next profile knows nothing of it");
    Run gone;
    static_cast<void>(gone.profiler.start(1, 0b01, ProfileMode::counts, Millis{0}, gone.now));
    gone.told.room = 0;
    CHECK(gone.step());
    gone.profiler.drop();
    gone.told.room = ~std::size_t{};
    CHECK(!gone.profiler.busy() && !gone.step() && !gone.tell());
    CHECK_EQ(gone.told.blocks, 0U);
    gone.target         = Target{};
    gone.target.clock   = &gone.now;
    gone.target.program = {0x4000'0000};
    CHECK_EQ(gone.profiler.start(1, 0b01, ProfileMode::counts, Millis{0}, gone.now), 2U);
    gone.sample(1);
    static_cast<void>(gone.finish());
    CHECK((gone.told.counts == gone.target.taken));
}

// ---- the requests, on the simulated platform -----------------------------------------------------------------------
using Name = Kvasir::StaticString<Limit::name>;

struct Bench {
    SimPlatform          platform{};
    Service<SimPlatform> service{platform};
    W::Answer            answer{};
    std::uint32_t        tag{};
    // a client's stream channel, as Probe.hpp keeps one
    Kvasir::StaticVector<std::byte, 2 * streamFrameBytes> out{};

    template<typename Request>
    W::Answer const& ask(std::uint8_t   slot,
                         Request const& request) {
        W::Request const r{.tag = ++tag, .body = W::Body{request}};
        service.handle(slot, r, answer);
        CHECK_EQ(answer.tag, tag);
        return answer;
    }

    template<typename R,
             typename Request>
    R const* reply(std::uint8_t   slot,
                   Request const& request) {
        auto const& a = ask(slot, request);
        return a.result ? std::get_if<R>(&*a.result) : nullptr;
    }

    template<typename Request>
    std::optional<Failure> refusal(std::uint8_t   slot,
                                   Request const& request) {
        auto const& a = ask(slot, request);
        return a.result ? std::nullopt : std::optional{a.result.error().why};
    }

    /// A session that said hello, attached core 0 and has its stream channel.
    std::uint8_t client(char const* name,
                        bool        attached = true,
                        bool        stream   = true) {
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
        if(stream) { service.setStream(slot, true); }
        return slot;
    }

    std::uint32_t start(std::uint8_t slot,
                        std::uint8_t cores,
                        ProfileMode  mode     = ProfileMode::counts,
                        Millis       duration = Millis{0}) {
        auto const* const started = reply<W::ProfileStarted>(
          slot,
          W::ProfileStart{.cores = cores, .mode = mode, .duration = duration});
        CHECK(started != nullptr);
        return started != nullptr ? started->run : 0;
    }

    /// Steps until none has anything to do, at most `most`; how many did something.
    unsigned work(unsigned most) {
        unsigned did{};
        while(did != most && service.work()) { ++did; }
        return did;
    }

    /// What the profile has for the session in `slot`, read off its stream channel until nothing more comes.
    Told read(std::uint8_t slot) {
        Told told;
        while(true) {
            service.profileInto(service.idOf(slot), out);
            if(out.empty()) { return told; }
            auto const blocks = uc_log_test_probe::TestClient<W>::blocks(out);
            CHECK(blocks.has_value());
            if(!blocks) { return told; }
            for(auto const& block : *blocks) {
                CHECK(!block.position.has_value());   // not a block of the RTT pump's stream
                std::visit(
                  [&](auto const& body) {
                      if constexpr(requires { told(body, block.at); }) {
                          CHECK(told(body, block.at));
                      } else {
                          CHECK(false);   // nothing else comes from a profile
                      }
                  },
                  block.body);
            }
            out.clear();
        }
    }
};

void requests() {
    test(
      "ProfileStart: refused without a target, without a stream channel, for no core or one too "
      "many");
    Bench           b;
    auto const      loose = b.client("loose", false);
    W::ProfileStart both{.cores = 0b11, .mode = ProfileMode::counts, .duration = Millis{0}};
    CHECK(b.refusal(loose, both) == Failure::notAttached);
    auto const mute = b.client("mute", true, false);
    CHECK(b.refusal(mute, both) == Failure::badRequest);
    auto const a = b.client("a");
    CHECK(
      b.refusal(a, W::ProfileStart{.cores = 0, .mode = ProfileMode::counts, .duration = Millis{0}})
      == Failure::badRequest);
    CHECK(
      b.refusal(a,
                W::ProfileStart{.cores = 0b100, .mode = ProfileMode::counts, .duration = Millis{0}})
      == Failure::badRequest);
    CHECK(b.refusal(a,
                    W::ProfileStart{.cores    = 0b01,
                                    .mode     = std::bit_cast<ProfileMode>(std::uint8_t{7}),
                                    .duration = Millis{0}})
          == Failure::badRequest);
    CHECK(!b.service.profiling());
    CHECK_EQ(b.platform.core0.demcr & Scs::demcrTrcEna, 0U);
    CHECK_EQ(b.work(10), 0U);

    test(
      "ProfileStart: the trace unit enabled on the cores asked for, and bursts between the "
      "requests");
    CHECK_EQ(b.start(a, 0b01), 1U);
    CHECK(b.service.profiling());
    CHECK((b.platform.core0.demcr & Scs::demcrTrcEna) != 0);
    CHECK_EQ(b.platform.core1.demcr & Scs::demcrTrcEna, 0U);
    auto const first
      = b.platform.core0.pcSample + 2U;   // the simulated core moves by an instruction a read
    CHECK_EQ(b.work(3), 3U);
    CHECK(b.read(a).blocks == 0);   // not 100 ms old yet

    test("one profile a probe: busy for the next, also for its owner");
    auto const other = b.client("other");
    CHECK(b.refusal(other, both) == Failure::busy);
    CHECK(b.refusal(a, both) == Failure::busy);

    test("the counts go to the client that started it, and to nobody else");
    b.platform.wait(milliseconds{100});
    CHECK_EQ(b.work(1), 1U);
    b.service.profileInto(b.service.idOf(other), b.out);
    CHECK(b.out.empty());
    auto told = b.read(a);
    CHECK(told.blocks == 3U * burst / Limit::profileCounts);
    CHECK_EQ(told.sum(), 3U * burst);
    CHECK_EQ(told.counts.size(), 3U * burst);   // every read another address
    CHECK((told.counts.begin()->first == std::pair<std::uint8_t, std::uint32_t>{0, first}));
    CHECK((told.counts.rbegin()->first
           == std::pair<std::uint8_t, std::uint32_t>{0, first + (2U * ((3U * burst) - 1U))}));

    test(
      "ProfileStop of another client's profile stops nothing; the owner's ends it, with the "
      "totals");
    auto const* const none = b.reply<W::ProfileStopped>(other, W::ProfileStop{});
    CHECK(none != nullptr && none->run == 0);
    CHECK_EQ(b.work(1), 1U);
    b.platform.core0.halted = true;   // a halted core has no address to sample
    CHECK_EQ(b.work(1), 1U);
    auto const* const stopped = b.reply<W::ProfileStopped>(a, W::ProfileStop{});
    CHECK(stopped != nullptr && stopped->run == 1);
    CHECK_EQ(b.work(10), 0U);       // nothing is sampled any more
    CHECK(b.service.profiling());   // but something is still to tell
    auto const rest = b.read(a);
    CHECK(rest.ended.has_value() && !rest.afterEnd);
    auto const ended = rest.ended.value_or(W::ProfileEnded{});
    CHECK((ended.run == 1 && ended.why == ProfileEnd::stopped && ended.cores.size() == 1));
    CHECK((ended.cores[0].samples == 6U * burst && ended.cores[0].none == burst
           && ended.cores[0].uncounted == 0 && ended.cores[0].failed == 0));
    CHECK_EQ(rest.sum(), 2U * burst);
    CHECK_EQ(told.sum() + rest.sum() + ended.cores[0].none, ended.cores[0].samples);
    CHECK(!b.service.profiling());
    auto const* const again = b.reply<W::ProfileStopped>(a, W::ProfileStop{});
    CHECK(again != nullptr && again->run == 0);   // it has told its end

    test("both cores, every sample in order, for a time: the profile ends by itself");
    b.platform.core0.halted = false;
    CHECK_EQ(b.start(other, 0b11, ProfileMode::samples, Millis{5}), 2U);
    CHECK((b.platform.core1.demcr & Scs::demcrTrcEna) != 0);
    auto const pc0 = b.platform.core0.pcSample;
    auto const pc1 = b.platform.core1.pcSample;
    CHECK_EQ(b.work(5), 1U);   // one burst: the next waits for the stream
    auto burstsTold = b.read(other);
    CHECK_EQ(b.work(5), 1U);
    auto more = b.read(other);
    CHECK((burstsTold.bursts.size() == 1 && more.bursts.size() == 1));
    CHECK((burstsTold.bursts[0].core == 0 && burstsTold.bursts[0].pcs.size() == burst
           && burstsTold.bursts[0].pcs[0] == pc0 + 2U
           && burstsTold.bursts[0].pcs[burst - 1U] == pc0 + (2U * burst)));
    CHECK((more.bursts[0].core == 1 && more.bursts[0].pcs[0] == pc1 + 2U));
    b.platform.wait(milliseconds{5});
    CHECK_EQ(b.work(5), 1U);   // the end
    auto const last = b.read(other);
    CHECK((last.ended && last.ended->run == 2 && last.ended->why == ProfileEnd::timeUp
           && last.ended->lasted == milliseconds{5} && last.ended->cores.size() == 2));
    CHECK(!b.service.profiling());
}

void interruptions() {
    test("another client's stream channel ends, another client leaves: the profile is not theirs");
    Bench      b;
    auto const a = b.client("a");
    static_cast<void>(b.start(a, 0b01));
    CHECK_EQ(b.work(2), 2U);
    auto const bystander = b.client("bystander");
    b.service.setStream(bystander, false);
    CHECK(b.service.profiling());
    b.service.close(bystander);
    CHECK(b.service.profiling());
    CHECK_EQ(b.work(1), 1U);

    test("the client leaves: its profile is gone, and the next client's starts");
    b.service.close(a);
    CHECK(!b.service.profiling());
    CHECK_EQ(b.work(10), 0U);

    test("the client's stream channel ends: the same");
    auto const c = b.client("c");
    static_cast<void>(b.start(c, 0b01));
    b.service.setStream(c, false);
    CHECK(!b.service.profiling());
    b.service.setStream(c, true);

    test(
      "a target that stops answering: bursts fail, are tried again, and the profile goes on when "
      "it is back");
    CHECK_EQ(b.start(c, 0b01), 3U);
    CHECK_EQ(b.work(1), 1U);
    b.service.drainEvents([](auto const&) {});
    b.platform.target.absent = true;
    CHECK_EQ(b.work(5), 1U);   // tried once; the next try is 10 ms away
    bool lost{};
    b.service.drainEvents([&](Service<SimPlatform>::Event const& e) {
        auto const* const event = std::get_if<W::TargetEvent>(&e.body);
        lost = lost || (event != nullptr && event->what == TargetChange::linkLost);
    });
    CHECK(lost);
    b.platform.wait(milliseconds{10});
    CHECK_EQ(b.work(5), 1U);   // and fails again
    // the target comes back as from a reset that cleared the trace enable: the profile sets it again
    b.platform.target.absent = false;
    b.platform.core0.demcr &= ~Scs::demcrTrcEna;
    b.platform.wait(milliseconds{10});
    CHECK_EQ(b.work(1), 1U);
    CHECK((b.platform.core0.demcr & Scs::demcrTrcEna) != 0);
    auto const* const stopped = b.reply<W::ProfileStopped>(c, W::ProfileStop{});
    CHECK(stopped != nullptr && stopped->run == 3);
    auto const told = b.read(c);
    CHECK(told.ended.has_value());
    auto const ended = told.ended.value_or(W::ProfileEnded{});
    CHECK((ended.cores.size() == 1 && ended.cores[0].failed == 2
           && ended.cores[0].samples == 2U * burst && ended.cores[0].none == 0));
    CHECK_EQ(told.sum(), 2U * burst);
    CHECK(!told.counts.contains({0, 0}));   // no burst was taken with the trace unit off

    test(
      "the trace unit switched off under a profile, and nothing fails: a burst without an address, "
      "then it is on");
    CHECK_EQ(b.start(c, 0b01), 4U);
    CHECK_EQ(b.work(1), 1U);
    b.platform.core0.demcr &= ~Scs::demcrTrcEna;   // the target's own doing
    CHECK_EQ(b.work(1), 1U);
    CHECK_EQ(b.platform.core0.demcr & Scs::demcrTrcEna,
             0U);   // seen by what the burst read, not before it
    CHECK_EQ(b.work(1), 1U);
    CHECK((b.platform.core0.demcr & Scs::demcrTrcEna) != 0);
    CHECK(b.reply<W::ProfileStopped>(c, W::ProfileStop{}) != nullptr);
    auto const off      = b.read(c);
    auto const offEnded = off.ended.value_or(W::ProfileEnded{});
    CHECK((offEnded.cores.size() == 1 && offEnded.cores[0].samples == 3U * burst
           && offEnded.cores[0].none == burst && offEnded.cores[0].failed == 0));
    CHECK_EQ(off.sum(), 2U * burst);

    test(
      "a halted core: every burst without an address, and the profile goes on when the core runs "
      "again");
    CHECK_EQ(b.start(c, 0b01), 5U);
    b.platform.core0.halted = true;
    CHECK_EQ(b.work(3), 3U);
    b.platform.core0.halted = false;
    CHECK_EQ(b.work(2), 2U);
    CHECK(b.reply<W::ProfileStopped>(c, W::ProfileStop{}) != nullptr);
    auto const slept      = b.read(c);
    auto const sleptEnded = slept.ended.value_or(W::ProfileEnded{});
    CHECK((sleptEnded.cores.size() == 1 && sleptEnded.cores[0].samples == 5U * burst
           && sleptEnded.cores[0].none == 3U * burst && sleptEnded.cores[0].failed == 0));
    CHECK_EQ(slept.sum(), 2U * burst);

    test(
      "a reset that takes the trace enable, seen by a client's look: on again in front of the next "
      "burst");
    CHECK_EQ(b.start(c, 0b01), 6U);
    CHECK_EQ(b.work(1), 1U);
    b.platform.core0.coldReset();
    b.platform.core0.endReset();
    CHECK(b.reply<CoreState>(c, W::CoreStatus{}) != nullptr);
    CHECK_EQ(b.platform.core0.demcr & Scs::demcrTrcEna, 0U);
    for(unsigned i = 0; i != 3; ++i) { static_cast<void>(b.service.work()); }
    CHECK(b.reply<W::ProfileStopped>(c, W::ProfileStop{}) != nullptr);
    auto const reset      = b.read(c);
    auto const resetEnded = reset.ended.value_or(W::ProfileEnded{});
    CHECK((resetEnded.cores.size() == 1 && resetEnded.cores[0].samples > burst
           && resetEnded.cores[0].none == 0));
}

}   // namespace

int main() {
    table();
    footprint();
    counts();
    manyAddresses();
    fewAddresses();
    cores();
    samples();
    ends();
    requests();
    interruptions();
    return Kvasir::Test::report();
}
