// Flashing through the probe (src/kvasir_probe/core/Flasher.hpp and the Service's FlashBegin, FlashPlan, FlashData,
// FlashSync, FlashVerify, FlashEnd) on the simulated platform with a target that has flash: core 0's access port on
// kvasir_devices' simulated RP2350 (its boot ROM, its routines, its flash part; SimPlatform::useFlashChip), core 1's on
// the simulated RAM. A host's flashing (SimFlashHost.hpp) through every request; the engine's plan, stages, units, the
// first sector programmed last, a stage that arrives corrupt, a unit the flash does not hold, a routine that never
// returns, the owner gone or the probe restarting in every state; the target the flashing client's alone (what another
// client asks of it refused busy, the RTT pump and the waits paused, a profile ended), the events the others see, the
// request's deadline, the owed reset; and the time of four images (the budget guard).
#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <kvasir_probe/core/Flasher.hpp>
#include <kvasir_probe/core/Service.hpp>
#include <kvasir_probe/sim/SimFlashHost.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <memory>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string_view>
#include <support/ProbeTestClient.hpp>
#include <test_harness.hpp>
#include <uc_log/host_rtt/Rings.hpp>
#include <variant>
#include <vector>

namespace {

using namespace KvasirProbe;
namespace si    = mp_units::si;
namespace Block = uc_log::host_rtt::Block;
using Kvasir::Test::test;
using Name    = Kvasir::StaticString<Limit::name>;
using SimChip = SwdSim::Rp2350Chip;
using Routine = SimChip::Routine;
using Flash   = Service<SimPlatform>::Flash;
using SimFlash::Image;
using SimFlash::Sector;

constexpr std::uint32_t flashBase   = 0x1000'0000;
constexpr std::uint32_t sectorBytes = 4096;
constexpr std::uint32_t unitBytes   = 0x1'0000;
constexpr std::uint32_t ram         = SimPlatform::ramBase;

Sector pattern(std::uint32_t seed) { return SimFlash::pattern(seed); }

// the longest step is a request's deadline (an open() fits it); a call's set-up is the longest step after it: ten
// registers of CortexM::registerPolls and three accesses more, nine transfers an access
static_assert(Flash::requestTime == std::chrono::milliseconds{5000});
static_assert(Flash::longestStep == Flash::requestTime);
static_assert(Flash::stepTransfers() == ((10U * 202U) + 3U) * 9U);
static_assert(Flash::endTransfers() == (341U * 9U));
static_assert(Flash::closeTime == std::chrono::milliseconds{1200});

using Tuning = Kvasir::Swd::Rp2350::FlashTuning;

// A probe on its simulated chip. 130 KB: every test holds its benches on the heap (`bHeld`), as the test functions
// inlined into main() would put them all into its frame (past 8 MiB under ASan).
struct Bench {
    SimPlatform          platform{};
    Service<SimPlatform> service;
    W::Answer            answer{};
    std::uint32_t        tag{};
    SimChip&             chip;
    // the longest a request or a turn of the loop kept the probe, by the platform's clock
    std::chrono::microseconds longestHandler{};

    Bench() : Bench{Service<SimPlatform>::Flash::tuning} {}

    /// A probe whose flash writer has other switches than Flasher::tuning (the platform states them).
    explicit Bench(Tuning tuning)
      : service{tuned(platform,
                      tuning)}
      , chip{platform.useFlashChip()} {}

    static SimPlatform& tuned(SimPlatform& p,
                              Tuning       tuning) {
        p.flashTuning = tuning;
        return p;
    }

    W::Answer const& askBody(std::uint8_t   slot,
                             W::Body const& body) {
        W::Request const r{.tag = ++tag, .body = body};
        auto const       from = platform.now();
        service.handle(slot, r, answer);
        longestHandler
          = std::max(longestHandler,
                     std::chrono::duration_cast<std::chrono::microseconds>(platform.now() - from));
        CHECK_EQ(answer.tag, tag);
        return answer;
    }

    template<typename Request>
    W::Answer const& ask(std::uint8_t   slot,
                         Request const& request) {
        return askBody(slot, W::Body{request});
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

    /// A session that said hello, has its stream channel and attached core `core`.
    std::uint8_t client(char const*  name,
                        std::uint8_t core = 0) {
        auto const slot = service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{name}};
        CHECK(reply<W::Welcome>(slot, hello) != nullptr);
        service.setStream(slot, true);
        CHECK(
          reply<W::Attached>(
            slot,
            W::Attach{.chip = Chip::rp2350, .core = core, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
        return slot;
    }

    /// A turn of the probe's loop, timed.
    bool turn() {
        auto const from = platform.now();
        bool const more = service.work();
        longestHandler
          = std::max(longestHandler,
                     std::chrono::duration_cast<std::chrono::microseconds>(platform.now() - from));
        return more;
    }

    /// The host of a flashing by the client in `slot`.
    SimFlash::Host host(std::uint8_t slot,
                        Image        image) {
        return SimFlash::Host{
          [this, slot](W::Body const& body) -> W::Answer const& { return askBody(slot, body); },
          [this] { static_cast<void>(turn()); },
          std::move(image)};
    }

    /// One sector written in the flashing the client in `slot` began: planned, sent, synced, verified - the image of
    /// that one sector up to its FlashEnd. Whether it was wanted (nullopt: a request refused; `answer` says why).
    std::optional<bool> put(std::uint8_t  slot,
                            std::uint32_t address,
                            Sector const& bytes) {
        auto h = host(slot,
                      Image{
                        {address, bytes}
        });
        if(!h.plan() || !h.send() || !h.syncAll() || !h.verify() || !h.commit()) {
            return std::nullopt;
        }
        return h.firstWanted();
    }

    [[nodiscard]] bool holds(std::uint32_t address,
                             Sector const& bytes) const {
        for(std::size_t i = 0; i != bytes.size(); ++i) {
            if(chip.flash[address - flashBase + i] != std::to_integer<std::uint8_t>(bytes[i])) {
                return false;
            }
        }
        return true;
    }

    [[nodiscard]] bool holds(Image const& image) const {
        return std::ranges::all_of(image,
                                   [this](auto const& s) { return holds(s.first, s.second); });
    }

    /// `image` written into the flash as it stood before (no flashing).
    void preload(Image const& image) {
        for(auto const& [address, bytes] : image) {
            for(std::size_t i = 0; i != bytes.size(); ++i) {
                chip.flash[address - flashBase + i] = std::to_integer<std::uint8_t>(bytes[i]);
            }
        }
    }

    std::vector<Service<SimPlatform>::Event> events() {
        std::vector<Service<SimPlatform>::Event> out;
        service.drainEvents([&](Service<SimPlatform>::Event const& e) { out.push_back(e); });
        return out;
    }

    unsigned work(unsigned most) {
        unsigned did{};
        while(did != most && turn()) { ++did; }
        return did;
    }

    /// Calls of the boot ROM's erase and program routines the chip ran.
    [[nodiscard]] unsigned writeCalls() const {
        return static_cast<unsigned>(std::ranges::count_if(chip.calls, [](Routine r) {
            return r == Routine::rangeErase || r == Routine::rangeProgram;
        }));
    }
};

// A session event of `what` from `from`.
bool told(std::vector<Service<SimPlatform>::Event> const& events,
          SessionChange                                   what,
          std::uint16_t                                   from) {
    return std::ranges::any_of(events, [&](Service<SimPlatform>::Event const& e) {
        auto const* const body = std::get_if<W::SessionEvent>(&e.body);
        return body != nullptr && body->what == what && body->session == from && e.from == from;
    });
}

bool resetSeen(std::vector<Service<SimPlatform>::Event> const& events) {
    return std::ranges::any_of(events, [](Service<SimPlatform>::Event const& e) {
        auto const* const body = std::get_if<W::TargetEvent>(&e.body);
        return body != nullptr && body->what == TargetChange::resetSeen;
    });
}

// Table 487 with the IMAGE_DEF item of Table 492 (RP2350 datasheet 5.9.1): header, 42h 01h flags (EXE 1, Arm, Secure
// 2: 0x1021), the last item ffh with the other items' size 1, link 0 (a loop of one), footer - at `at` of a sector.
Sector bootable(std::uint32_t seed,
                std::size_t   at = 0x100) {
    Sector                                        s = pattern(seed);
    static constexpr std::array<std::uint8_t, 20> block{0xD3, 0xDE, 0xFF, 0xFF, 0x42, 0x01, 0x21,
                                                        0x10, 0xFF, 0x01, 0x00, 0x00, 0x00, 0x00,
                                                        0x00, 0x00, 0x79, 0x35, 0x12, 0xAB};
    for(std::size_t i = 0; i != block.size(); ++i) { s[at + i] = static_cast<std::byte>(block[i]); }
    return s;
}

// The routines at the part's own times (SimRp2350.hpp partTime: the row's typical times, or its maximum ones).
void partTimes(Bench& b) {
    b.chip.routineTime = [&b](Routine r, std::array<std::uint32_t, 4> const& args) {
        return b.chip.partTime(r, args);
    };
}

// ---- the engine (FLASH design 2.4)

void plan() {
    test("FlashPlan changes nothing, is never busy, and says what each unit wants");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    auto const a     = b.client("flasher");
    // unit 0: sectors 0-3 equal, 4-7 differ; unit 1: blank where the image goes; unit 2: equal
    Image const image = SimFlash::patterned(flashBase, 8, 10);
    Image       older = image;
    for(std::uint32_t s = 4; s != 8; ++s) {
        older[flashBase + (s * sectorBytes)] = pattern(200 + s);
    }
    Image const tail = SimFlash::patterned(flashBase + unitBytes, 3, 40);
    Image const kept = SimFlash::patterned(flashBase + (2 * unitBytes), 16, 60);
    b.preload(older);
    b.preload(kept);
    Image all = image;
    all.insert(tail.begin(), tail.end());
    all.insert(kept.begin(), kept.end());
    auto const before = b.chip.flash;
    auto       h      = b.host(a, all);
    CHECK(h.begin());
    auto const calls = b.writeCalls();
    CHECK(h.plan());
    CHECK(b.chip.flash == before);
    CHECK_EQ(b.writeCalls(), calls);
    CHECK_EQ(h.counts().busy, 0U);
    CHECK_EQ(h.units().size(), 3U);
    CHECK_EQ(h.units()[0].wanted, 0x00F0U);
    CHECK_EQ(h.units()[1].wanted, 0x0007U);
    CHECK_EQ(h.units()[2].wanted, 0x0000U);
    CHECK(!b.chip.routineRunning());

    test("FlashPlan refused: off a unit, crcs that do not match present, nothing present, outside");
    W::FlashPlan off{.address = flashBase + sectorBytes, .present = 1, .crcs = {}};
    off.crcs.push_back(0);
    CHECK(b.refusal(a, off) == Failure::badRequest);
    W::FlashPlan counted{.address = flashBase, .present = 0b11, .crcs = {}};
    counted.crcs.push_back(0);
    CHECK(b.refusal(a, counted) == Failure::badRequest);
    CHECK(b.refusal(a, W::FlashPlan{.address = flashBase, .present = 0, .crcs = {}})
          == Failure::badRequest);
    W::FlashPlan outside{.address = flashBase + 0x0100'0000U, .present = 1, .crcs = {}};
    outside.crcs.push_back(0);
    CHECK(b.refusal(a, outside) == Failure::badRequest);
    CHECK(b.chip.flash == before);

    test(
      "the flashing goes on behind the plans; a FlashPlan of a unit after the first FlashData is "
      "refused");
    CHECK(h.send());
    CHECK(h.planOf(flashBase + unitBytes, 0x0007) == std::nullopt);
    CHECK(h.refused() == Failure::badRequest);
    CHECK(h.syncAll() && h.verify() && h.commit());
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault);
    CHECK(b.holds(all));
    if(ended) {
        CHECK_EQ(ended->sectors, 8U + 3U + 16U);
        CHECK_EQ(ended->programmed,
                 4U + 3U + 1U);   // and the first sector, erased and programmed again
    }
}

void unchanged() {
    test(
      "an image the flash holds: nothing erased, nothing programmed, the first sector too (9.1 a)");
    static_assert(!uc_log::probe::flashFirstSectorAlways);
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 40, 3);
    b.preload(image);
    b.events();
    auto h = b.host(a, image);
    CHECK(h.flash());
    CHECK(!h.firstWanted());
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault);
    if(ended) {
        CHECK_EQ(ended->sectors, 40U);
        CHECK_EQ(ended->equal, 40U);
        CHECK_EQ(ended->programmed, 0U);
        CHECK_EQ(ended->erasedSectors + ended->erasedHalves + ended->erasedBlocks, 0U);
    }
    CHECK_EQ(b.writeCalls(), 0U);
    CHECK(told(b.events(), SessionChange::flashEnd, b.service.idOf(a)));
}

void oneSectorOfMany() {
    test("one sector of many changed: that sector and the first one written, nothing else");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const older = SimFlash::patterned(flashBase, 64, 3);
    b.preload(older);
    Image image                           = older;
    image[flashBase + (37 * sectorBytes)] = pattern(900);
    auto h                                = b.host(a, image);
    CHECK(h.flash());
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault);
    if(ended) {
        CHECK_EQ(ended->programmed, 2U);
        CHECK_EQ(ended->erasedSectors, 2U);
        CHECK_EQ(ended->erasedHalves + ended->erasedBlocks, 0U);
    }
    CHECK(b.holds(image));
    // the first sector's erase is the first write call, its program the last
    CHECK(!b.chip.eraseLog.empty() && b.chip.eraseLog.front().offset == 0U);
    CHECK_EQ(b.chip.eraseLog.size(), 2U);
}

void stagedWhileBusy() {
    test(
      "stages written while the chip erases and programs, and the first erase starts before the "
      "first sector is staged");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    partTimes(b);
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 80, 5);
    b.preload(SimFlash::patterned(flashBase, 80, 300));
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan());
    CHECK(h.begun().has_value() && h.begun().value_or(W::FlashBegun{}).slots >= 3U);
    // the first FlashData: the erase over the image's first sector runs before its bytes are written
    std::optional<bool> erasingAtFirstWrite{};
    b.chip.faultsAt = [&b, &erasingAtFirstWrite](std::uint32_t address, bool write) {
        using Kvasir::Swd::Rp2350::FlashRam::stage;
        if(write && !erasingAtFirstWrite && address >= stage(0) && address < stage(4)) {
            erasingAtFirstWrite = b.writeCalls() != 0 && b.chip.calls.back() == Routine::rangeErase;
        }
        return false;
    };
    CHECK(h.send() && h.syncAll() && h.verify() && h.commit());
    b.chip.faultsAt = {};
    CHECK(erasingAtFirstWrite == true);
    CHECK(b.chip.ramWritesInRoutine > 40U * sectorBytes);   // most of the stages
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault && b.holds(image));
    if(ended) {
        std::printf("80 sectors: staging %u us, chip idle %u us, erase %u us, program %u us\n",
                    static_cast<unsigned>(ended->times.staging.count()),
                    static_cast<unsigned>(ended->times.chipIdle.count()),
                    static_cast<unsigned>(ended->times.erase.count()),
                    static_cast<unsigned>(ended->times.program.count()));
    }
}

void corruptOnce() {
    test("a stage that arrives corrupt once: written again by the probe, the image right");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 20, 7);
    auto        h     = b.host(a, image);
    CHECK(h.begin() && h.plan());
    b.chip.stagedFlip = Kvasir::Swd::Rp2350::FlashRam::stage(1) + (3U * sectorBytes) + 9U;
    CHECK(h.send() && h.syncAll() && h.verify() && h.commit());
    CHECK_EQ(b.chip.stagedFlips, 1U);
    CHECK_EQ(h.counts().corrupt, 0U);
    CHECK_EQ(b.service.flashStageRetries(), 1U);
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault && b.holds(image));

    test(
      "a sector whose CRC does not match its bytes (the host's or the network's error): corrupt, "
      "sent again");
    auto const cHeld = std::make_unique<Bench>();
    Bench&     c     = *cHeld;
    auto const d     = c.client("flasher");
    auto       g     = c.host(d, image);
    CHECK(g.begin() && g.plan());
    W::FlashData wrong{.address = flashBase + sectorBytes, .crc = 0x1234'5678U, .data = {}};
    auto const   bytes = pattern(8);
    wrong.data.insert(wrong.data.end(), bytes.begin(), bytes.end());
    CHECK(c.refusal(d, wrong) == Failure::corrupt);
    CHECK_EQ(c.service.flashStageRetries(), 1U);   // written twice before the answer
    CHECK(g.send() && g.syncAll() && g.verify() && g.commit());
    auto const ended2 = g.end();
    CHECK(ended2.has_value() && !ended2->fault && c.holds(image));
}

void verifyReplan() {
    test(
      "a unit the flash does not hold: FlashVerify refused flash, planned and written again, then "
      "right");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 40, 11);
    auto        h     = b.host(a, image);
    CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
    b.chip.programmedWrong = unitBytes + (2U * sectorBytes) + 17U;   // unit 1 was programmed wrong
    // ... (the chip programs it wrong from here on: unit 1 is already programmed - written once more below)
    b.chip.flash[unitBytes + (2U * sectorBytes) + 17U] ^= 0x01U;
    CHECK(h.verifyOnce(flashBase, 0xFFFE));
    CHECK(!h.verifyOnce(flashBase + unitBytes, 0xFFFF));
    CHECK(h.refused() == Failure::flash);
    b.chip.programmedWrong.reset();
    CHECK(h.verify() && h.commit());
    CHECK_EQ(h.counts().flash, 1U);
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault && b.holds(image));
    if(ended) {
        CHECK_EQ(ended->retries, 1U);
        CHECK_EQ(ended->programmed,
                 40U + 16U);   // the unit again whole: its CRCs cannot say which sector
    }

    test(
      "a unit's sum is kept in the target's RAM (Flash::sumsAt), and the unit verified again from "
      "there behind a "
      "later write: one changed there fails the flashing, never a pass");
    auto const eHeld = std::make_unique<Bench>();
    Bench&     e     = *eHeld;
    auto const f     = e.client("flasher");
    auto       k     = e.host(f, image);
    CHECK(k.begin() && k.plan() && k.send() && k.syncAll());
    e.chip.programmedWrong = unitBytes + (2U * sectorBytes) + 17U;
    e.chip.flash[unitBytes + (2U * sectorBytes) + 17U] ^= 0x01U;
    CHECK(k.verifyOnce(flashBase, 0xFFFE));
    std::array<std::uint8_t, 32> stored{};
    std::copy_n(e.chip.sram.begin() + (Flash::sumsAt - SwdSim::Rp2350Chip::sramBase),
                stored.size(),
                stored.begin());
    CHECK(stored == SimFlash::sumOf(k.bytesOf(flashBase, 0xFFFE)));   // unit 0's, at its index
    CHECK(!k.verifyOnce(flashBase + unitBytes, 0xFFFF));
    e.chip.programmedWrong.reset();
    e.chip.sram[Flash::sumsAt - SwdSim::Rp2350Chip::sramBase + 5U]
      ^= 0x10U;   // the copy changed in the target
    auto const wanted = k.planOf(flashBase + unitBytes, 0xFFFF);
    CHECK(wanted.has_value());
    // the unit written again; unit 0 verified again from the changed copy behind it: the fault ends the work, the
    // requests behind it may be refused
    if(k.sendUnit(flashBase + unitBytes, wanted.value_or(0)) && k.syncAll()
       && k.verifyOnce(flashBase + unitBytes, 0xFFFF))
    {
        CHECK(!k.commit());
    }
    auto const failed = k.end();
    CHECK(failed.has_value() && failed->fault.has_value() && !e.holds(image));
    if(failed && failed->fault) {
        CHECK(failed->fault->stage == uc_log::probe::FlashStage::verify
              && failed->fault->address == flashBase);
    }

    test("the first sector's own verify refused: written again, the rest still verified");
    auto const cHeld = std::make_unique<Bench>();
    Bench&     c     = *cHeld;
    auto const d     = c.client("flasher");
    auto       g     = c.host(d, image);
    CHECK(g.begin() && g.plan() && g.send() && g.syncAll() && g.verify());
    // the first sector's first program gets a byte wrong, its second does not
    c.chip.programmedWrong = 3U;
    unsigned firstPrograms{};
    c.chip.duringRoutine = [&c, &firstPrograms](Routine r, unsigned poll) {
        if(r == Routine::rangeProgram && poll == 1 && c.chip.callArgs.back()[0] == 0U
           && ++firstPrograms == 2)
        {
            c.chip.programmedWrong.reset();
        }
    };
    CHECK(g.commit());
    CHECK_EQ(firstPrograms, 2U);
    CHECK_EQ(g.counts().flash, 1U);
    auto const ended2 = g.end();
    CHECK(ended2.has_value() && !ended2->fault && c.holds(image));
}

void neverReturns() {
    test(
      "an erase that never returns once: halted at its bound, opened again one rung lower, the "
      "unit again");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 20, 13);
    b.events();
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan());
    // from here on, until the next reset of the chip (FlashBegin's own is behind)
    b.chip.neverReturns = Routine::rangeErase;
    b.chip.onChipReset  = [&b, then = b.chip.onChipReset] {
        if(then) { then(); }
        b.chip.neverReturns.reset();
    };
    CHECK(h.send() && h.syncAll() && h.verify() && h.commit());
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault && b.holds(image));
    if(ended) { CHECK_EQ(ended->retries, 1U); }
    CHECK(told(b.events(), SessionChange::flashEnd, b.service.idOf(a)));

    test(
      "a program that never returns: the second time a fault with the PC, every request refused, "
      "flashFailed");
    auto const cHeld = std::make_unique<Bench>();
    Bench&     c     = *cHeld;
    c.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    auto const d        = c.client("flasher");
    c.chip.neverReturns = Routine::rangeProgram;
    c.events();
    auto g = c.host(d, image);
    CHECK(g.begin() && g.plan());
    CHECK(!(g.send() && g.syncAll()));
    CHECK(g.refused() == Failure::timeout);
    CHECK(c.refusal(d, W::FlashSync{}) == Failure::timeout);
    auto const failed = g.end(true);
    CHECK(failed.has_value());
    if(failed) {
        CHECK(failed->fault.has_value()
              && failed->fault->stage == uc_log::probe::FlashStage::program
              && failed->fault->pc.has_value());
    }
    CHECK(told(c.events(), SessionChange::flashFailed, c.service.idOf(d)));
    CHECK(!c.chip.routineRunning());
    c.chip.neverReturns.reset();
    CHECK(
      c.reply<W::Done>(
        d,
        W::Reset{.kind = ResetKind::system, .haltAtVector = false, .low = Millis{0}, .before = {}})
      != nullptr);
}

void eraseRunCapped() {
    test("sector erases in runs of eraseRunMost at most (4 with a row, 1 without)");
    for(bool const row : {true, false}) {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        if(row) {
            b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        } else {
            b.chip.jedecId = {0xC8, 0x40, 0x15};   // a part without a row: by sectors, one a call
        }
        auto const a = b.client("flasher");
        // a foreign, non-blank neighbour in every half: no block, no half erase
        Image image = SimFlash::patterned(flashBase, 15, 17);
        b.preload(SimFlash::patterned(flashBase, 16, 400));
        auto h = b.host(a, image);
        CHECK(h.flash(row ? std::nullopt : std::optional<std::uint32_t>{std::uint32_t{2} << 20U}));
        unsigned const most = row ? 4U : 1U;
        unsigned       runs{};
        for(std::size_t i = 0; i != b.chip.calls.size(); ++i) {
            auto const& args = b.chip.callArgs[i];
            // (addr, count, block_size, block_cmd): a run of 20h is a block size of a sector (5.4.8.8)
            if(b.chip.calls[i] != Routine::rangeErase || args[2] != sectorBytes) { continue; }
            ++runs;
            CHECK(args[1] <= most * sectorBytes);
        }
        CHECK(runs != 0U);
        CHECK(h.end().has_value());
        CHECK(b.holds(image));
    }
}

void noHandlerWaits() {
    test(
      "the part at its maximum times: no request and no turn of the loop keeps the probe past "
      "longestStep");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    b.chip.partPace = SwdSim::PartPace::maximum;
    partTimes(b);
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 70, 19);
    b.preload(SimFlash::patterned(flashBase, 70, 500));
    auto h = b.host(a, image);
    CHECK(h.begin());
    b.longestHandler
      = {};   // FlashBegin's open() is bounded by the same deadline, at the part's reset times
    CHECK(h.plan() && h.send() && h.syncAll() && h.verify() && h.commit());
    CHECK(h.end().has_value());
    CHECK(b.holds(image));
    std::printf("the longest request or turn at the part's maximum times: %lld us\n",
                static_cast<long long>(b.longestHandler.count()));
    // a FlashSync steps for flashSyncMost, the rest far less: no handler waits for an erase (tBE2 2 s) or a program
    CHECK(b.longestHandler < std::chrono::milliseconds{400});
    CHECK(b.longestHandler < Flash::longestStep);
    CHECK(b.platform.longestUnfed() < Flash::longestStep);
}

// The loop (Service::work): true while the flashing can go on by itself - the probe's loop does not wait between a
// call's end and the next call.
void loopGoesOn() {
    test(
      "the loop's turns alone carry every unit's erase and program to their end: work() true until "
      "nothing is left");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 20, 23);
    auto        h     = b.host(a, image);
    CHECK(h.begin() && h.plan());
    for(auto const& [address, bytes] : image) {
        if(address != flashBase) { CHECK(h.sendData(address)); }
    }
    unsigned turns{};
    while(b.service.work() && turns < 1'000'000) { ++turns; }
    CHECK(turns > 0);
    // everything but the first sector written without a FlashSync: no turn said false while a call could start
    CHECK(std::ranges::all_of(image, [&b](auto const& s) {
        return s.first == flashBase || b.holds(s.first, s.second);
    }));
    CHECK(!b.service.work());   // and nothing more to do without the host
    CHECK(h.verify() && h.commit() && h.end().has_value() && b.holds(image));
}

// What a host may ask at the wrong time while the engine owes itself work.
void wrongTimes() {
    Image const image = SimFlash::patterned(flashBase, 40, 37);

    test(
      "a FlashPlan after the planning of a unit whose FlashVerify was not refused: badRequest, "
      "nothing changes");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        auto       h     = b.host(a, image);
        CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
        auto const calls = b.chip.calls.size();
        CHECK(!h.planOf(flashBase + unitBytes, 0xFFFF).has_value()
              && h.refused() == Failure::badRequest);
        CHECK_EQ(b.chip.calls.size(), calls);
        CHECK(h.verify() && h.commit());
        auto const ended = h.end();
        CHECK(ended.has_value() && !ended->fault && b.holds(image));
    }

    test(
      "FlashVerify asked every turn while a unit is written again and the others are verified "
      "again behind it: busy "
      "until all of it is over, never hashed in the middle");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        auto       h     = b.host(a, image);
        CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
        b.chip.programmedWrong = unitBytes + (2U * sectorBytes) + 17U;
        b.chip.flash[unitBytes + (2U * sectorBytes) + 17U] ^= 0x01U;
        CHECK(h.verifyOnce(flashBase, 0xFFFE));
        CHECK(!h.verifyOnce(flashBase + unitBytes, 0xFFFF));
        b.chip.programmedWrong.reset();
        auto const wanted = h.planOf(flashBase + unitBytes, 0xFFFF);
        CHECK(wanted.has_value() && h.sendUnit(flashBase + unitBytes, wanted.value_or(0)));
        W::FlashVerify const again{.address = flashBase + unitBytes,
                                   .present = 0xFFFF,
                                   .sha256
                                   = SimFlash::sumOf(h.bytesOf(flashBase + unitBytes, 0xFFFF))};
        bool                 verified{};
        unsigned             busy{};
        for(unsigned i = 0; i != 100'000 && !verified; ++i) {
            auto const why = b.refusal(a, again);
            if(!why) {
                verified = true;
                break;
            }
            CHECK(*why == Failure::busy);
            if(*why != Failure::busy) { break; }
            ++busy;
            b.turn();
        }
        CHECK(verified && busy > 0);
        CHECK(h.verify() && h.commit());
        auto const ended = h.end();
        CHECK(ended.has_value() && !ended->fault && b.holds(image));
    }

    test(
      "a call that failed once and the end right behind it: no open() of the writer again, one "
      "closing reset");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto       a     = b.client("flasher");
        auto       h     = b.host(a, image);
        CHECK(h.begin() && h.plan());
        b.chip.neverReturns = Routine::rangeErase;
        CHECK(h.sendData(flashBase + sectorBytes));
        for(unsigned i = 0; i != 1'000'000 && !b.chip.coreHalted(); ++i) { b.turn(); }
        CHECK(b.chip.coreHalted());   // the writer halted the erase at its bound: open() again owed
        auto const resets = b.chip.chipResets;
        auto const ended  = h.end(true);
        CHECK(ended.has_value() && ended->fault.has_value());
        CHECK_EQ(b.chip.chipResets, resets + 1U);
    }
}

void benchTimes(Bench& b);

// The engine between the requests: steps inside a stage write, FlashSync's early answer, the end that starts nothing.
void inBetween() {
    Image const image = SimFlash::patterned(flashBase, 7U * SimFlash::unitSectors, 41);

    test(
      "a stage write steps between its 1 KiB chunks: calls start while a sector is written into "
      "the target");
    // whether a call ends inside a sector's four chunks is a matter of where the call ends: erases of several lengths
    unsigned within{};
    for(unsigned shift = 0; shift != 8; ++shift) {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        benchTimes(b);
        // (the first unit's erase ends while the stages are filled: its end moved through a sector's 2 ms)
        b.chip.commandTime = [shift](std::uint8_t, std::uint32_t) {
            return std::optional{SimChip::Nanoseconds{97'600'000 + (shift * 250'000)}};
        };
        auto const a = b.client("flasher");
        auto       h = b.host(a, image);
        CHECK(h.begin() && h.plan());
        using Kvasir::Swd::Rp2350::FlashRam::stage;
        std::size_t callsAtFirstChunk{};
        b.chip.faultsAt = [&](std::uint32_t address, bool write) {
            if(!write || address < stage(0) || address >= stage(4)) { return false; }
            auto const in = (address - stage(0)) % sectorBytes;
            if(in == 0) { callsAtFirstChunk = b.chip.calls.size(); }
            if(in == 3U * 1024U && b.chip.calls.size() != callsAtFirstChunk) { ++within; }
            return false;
        };
        CHECK(h.send() && h.syncAll());
        b.chip.faultsAt = {};
        CHECK(h.verify() && h.commit() && h.end().has_value() && b.holds(image));
    }
    std::printf("sectors with a call started between their first and last chunk: %u\n", within);
    CHECK(within > 0);

    test(
      "FlashSync answers as soon as a unit's program ends: a stage free again before "
      "flashSyncMost");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        benchTimes(b);
        auto const a = b.client("flasher");
        auto       h = b.host(a, image);
        CHECK(h.begin() && h.plan());
        unsigned early{};
        for(auto const& [address, bytes] : image) {
            if(address == flashBase) { continue; }
            for(unsigned tries = 0; tries != 1000; ++tries) {
                auto const why = b.refusal(a,
                                           W::FlashData{
                                             .address = address,
                                             .crc     = SimFlash::crcOf(bytes),
                                             .data    = {bytes.begin(), bytes.end()}
                });
                if(!why) { break; }
                CHECK(*why == Failure::busy);
                if(*why != Failure::busy) { break; }
                auto const        from   = b.platform.now();
                auto const* const synced = b.reply<W::FlashSynced>(a, W::FlashSync{});
                CHECK(synced != nullptr);
                if(synced != nullptr && synced->pending != 0
                   && b.platform.now() - from < uc_log::probe::flashSyncMost)
                {
                    ++early;
                }
            }
        }
        CHECK(early > 0);
        CHECK(h.syncAll() && h.verify() && h.commit() && h.end().has_value() && b.holds(image));
    }

    test(
      "FlashEnd in the middle: the call in flight ends, no other starts behind it (no erase of the "
      "units waiting)");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        auto const a = b.client("flasher");
        auto       h = b.host(a, image);
        CHECK(h.begin() && h.plan());
        CHECK(h.sendData(
          flashBase + sectorBytes));   // the first erase starts; six more units wait for theirs
        CHECK(b.chip.routineRunning());
        auto const        calls   = b.writeCalls();
        auto const* const pending = b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true});
        CHECK(pending != nullptr && pending->pending);
        // the loop's turns carry the call to its end, and start nothing behind it
        for(unsigned i = 0; i != 100'000; ++i) { b.turn(); }
        CHECK(!b.chip.routineRunning());
        auto const ended = h.end(true);
        CHECK(ended.has_value() && ended->fault.has_value());
        CHECK_EQ(b.writeCalls(), calls);
    }

    test(
      "a FlashData of the image's first sector once it is programmed: badRequest, the flash as "
      "verified");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        auto       h     = b.host(a, image);
        CHECK(h.flash());
        auto const& first = image.at(flashBase);
        CHECK(b.refusal(a,
                        W::FlashData{
                          .address = flashBase,
                          .crc     = SimFlash::crcOf(first),
                          .data    = {first.begin(), first.end()}
        })
              == Failure::badRequest);
        auto const ended = h.end();
        CHECK(ended.has_value() && !ended->fault && b.holds(image));
    }

    test(
      "a unit planned again behind its plan again, a sector of it stored and its erase over: "
      "badRequest");
    {
        auto const  bHeld = std::make_unique<Bench>();
        Bench&      b     = *bHeld;
        auto const  a     = b.client("flasher");
        Image const small = SimFlash::patterned(flashBase, 40, 43);
        auto        h     = b.host(a, small);
        CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
        // two sectors of unit 1 do not hold what was programmed: both wanted again
        b.chip.flash[unitBytes + (2U * sectorBytes) + 17U] ^= 0x01U;
        b.chip.flash[unitBytes + (9U * sectorBytes) + 5U] ^= 0x01U;
        CHECK(h.verifyOnce(flashBase, 0xFFFE));
        CHECK(!h.verifyOnce(flashBase + unitBytes, 0xFFFF));
        auto const wanted = h.planOf(flashBase + unitBytes, 0xFFFF);
        CHECK(wanted.has_value() && std::popcount(wanted.value_or(0)) > 1);
        CHECK(h.sendData(
          flashBase + unitBytes
          + (static_cast<unsigned>(std::countr_zero(wanted.value_or(1))) * sectorBytes)));
        // its erase over, its stage waits for the rest: no call runs, the stage is held
        for(unsigned i = 0; i != 100'000 && b.service.work(); ++i) {}
        CHECK(!b.chip.routineRunning());
        CHECK(!h.planOf(flashBase + unitBytes, 0xFFFF).has_value()
              && h.refused() == Failure::badRequest);
    }
}

// The order around the first sector and the end, as a host may break it.
void firstAndEnd() {
    Image const image = SimFlash::patterned(flashBase, 20, 29);

    test(
      "the first sector's own FlashVerify before every unit is verified: badRequest, nothing "
      "hashed");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        auto       h     = b.host(a, image);
        CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
        auto const     hashes = b.service.flashCounts().hashes;
        W::FlashVerify first{.address = flashBase, .present = 1, .sha256 = {}};
        CHECK(b.refusal(a, first) == Failure::badRequest);
        CHECK_EQ(b.service.flashCounts().hashes, hashes);
        CHECK(h.verify() && h.commit());
        auto const ended = h.end();
        CHECK(ended.has_value() && !ended->fault && b.holds(image));
    }

    test(
      "the first sector sent before the units are verified: not pending until they are, programmed "
      "behind their "
      "verify, never before");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        auto       h     = b.host(a, image);
        CHECK(h.begin() && h.plan() && h.send() && h.sendData(flashBase));
        CHECK(
          h.syncAll());   // nothing pending: the units written, the first sector waits for their sums
        CHECK(b.chip.flash[0] == 0xFF);
        CHECK(h.verify());
        CHECK(h.syncAll());
        CHECK(b.holds(flashBase, image.at(flashBase)));
        CHECK(h.verifyOnce(flashBase, 1));
        auto const ended = h.end();
        CHECK(ended.has_value() && !ended->fault && b.holds(image));
    }

    test("FlashEnd while a call runs: pending, the chip not reset until the call has returned");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        auto const a = b.client("flasher");
        auto       h = b.host(a, image);
        CHECK(h.begin() && h.plan() && h.sendData(flashBase + sectorBytes));
        CHECK(b.chip.routineRunning());   // the first erase
        auto const        resets  = b.chip.chipResets;
        auto const* const pending = b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true});
        CHECK(pending != nullptr && pending->pending);
        CHECK(b.chip.routineRunning() && b.chip.chipResets == resets);
        auto const ended = h.end(true);
        CHECK(ended.has_value() && ended->fault.has_value() && b.chip.chipResets == resets + 1U);
        CHECK(b.chip.flash[0] == 0xFF);   // the first sector erased: nothing boots
    }

    test(
      "written and ended before the sums: FlashEnded names it unverified, the others are told "
      "flashFailed");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        auto       h     = b.host(a, image);
        CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
        b.events();
        auto const ended = h.end();
        CHECK(ended.has_value() && ended->fault.has_value()
              && ended->fault->stage == uc_log::probe::FlashStage::unverified);
        CHECK(told(b.events(), SessionChange::flashFailed, b.service.idOf(a)));
    }

    test(
      "a fault behind the whole image verified (a hash that fails twice): flashFailed, as "
      "FlashEnded names it");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        auto       h     = b.host(a, image);
        CHECK(h.begin() && h.plan() && h.send() && h.syncAll() && h.verify() && h.commit());
        b.chip.faultsAt = [](std::uint32_t address, bool) {
            return address == Kvasir::Swd::Rp2350::FlashRegisters::shaCsr;
        };
        CHECK(!h.verifyOnce(flashBase, static_cast<std::uint16_t>(0xFFFE)));
        b.chip.faultsAt = {};
        b.events();
        auto const ended = h.end();
        CHECK(ended.has_value() && ended->fault.has_value());
        CHECK(told(b.events(), SessionChange::flashFailed, b.service.idOf(a)));
    }
}

// The flashing's write calls: whenever anything is written, the image's first sector is erased by the first and
// programmed by the last.
void commitAlways() {
    test(
      "commit order: the first write call erases the image's first sector, the last programs it");
    for(std::uint32_t const at : {std::uint32_t{0},
                                  std::uint32_t{3U * sectorBytes},
                                  std::uint32_t{unitBytes + (5U * sectorBytes)}})
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        auto const  a     = b.client("flasher");
        Image const image = SimFlash::patterned(flashBase + at, 50, 23);
        b.preload(SimFlash::patterned(flashBase + at, 50, 600));
        auto h = b.host(a, image);
        CHECK(h.flash());
        CHECK(h.end().has_value());
        CHECK(b.holds(image));
        std::vector<std::size_t> writes;
        for(std::size_t i = 0; i != b.chip.calls.size(); ++i) {
            if(b.chip.calls[i] == Routine::rangeErase || b.chip.calls[i] == Routine::rangeProgram) {
                writes.push_back(i);
            }
        }
        CHECK(!writes.empty());
        if(writes.empty()) { continue; }
        auto const& firstCall = b.chip.callArgs[writes.front()];
        auto const& lastCall  = b.chip.callArgs[writes.back()];
        CHECK(b.chip.calls[writes.front()] == Routine::rangeErase);
        CHECK(firstCall[0] <= at && at < firstCall[0] + firstCall[1]);
        CHECK(b.chip.calls[writes.back()] == Routine::rangeProgram);
        CHECK_EQ(lastCall[0], at);
        CHECK_EQ(lastCall[2], sectorBytes);   // (addr, data, count): 5.4.8.9
        // no other program call touches it
        for(auto const i : writes) {
            if(i == writes.back() || b.chip.calls[i] != Routine::rangeProgram) { continue; }
            auto const& c = b.chip.callArgs[i];
            CHECK(!(c[0] <= at && at < c[0] + c[2]));
        }
    }
}

// Every state a flashing can be cut in - its owner leaves after any of its requests: the boot ROM finds the old image
// whole, the new one whole, or none (the first sector erased and not programmed); never a half image that boots.
void cutNeverBoots() {
    test("the owner leaves after every request of a flashing: never a bootable half image");
    Image older      = SimFlash::patterned(flashBase, 40, 700);
    older[flashBase] = bootable(700);
    Image image      = SimFlash::patterned(flashBase, 40, 31);
    image[flashBase] = bootable(31);
    unsigned total{};
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        b.preload(older);
        auto h = b.host(a, image);
        CHECK(h.flash());
        CHECK(h.end().has_value());
        total = static_cast<unsigned>(b.tag);
    }
    unsigned bootsOld{};
    unsigned bootsNew{};
    unsigned bootsNone{};
    for(unsigned cut = 3; cut <= total + 1; ++cut) {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        b.chip.bootLooksForImage = true;
        b.preload(older);
        auto const a     = b.client("flasher");
        auto const other = b.client("other");
        b.events();
        auto const id = b.service.idOf(a);
        W::Answer  refused{};
        refused.result = std::unexpected{
          Refusal{.why = Failure::badRequest, .at = 0}
        };
        SimFlash::Host h{[&](W::Body const& body) -> W::Answer const& {
                             if(b.tag >= cut) { return refused; }
                             return b.askBody(a, body);
                         },
                         [&b] { static_cast<void>(b.turn()); },
                         image};
        bool const     whole = h.flash() && h.end().has_value();
        if(!whole) { b.service.close(a); }
        b.work(10'000);
        CHECK(!b.service.flashing());
        auto const events = b.events();
        bool const boots  = b.chip.flashBoots();
        bool const isOld  = b.holds(older);
        bool const isNew  = b.holds(image);
        CHECK(!boots || isOld || isNew);
        if(boots && isOld) { ++bootsOld; }
        if(boots && isNew) { ++bootsNew; }
        if(!boots) { ++bootsNone; }
        if(!whole && h.begun()) {
            // flashEnd only where nothing was written or the whole image verified
            bool const end    = told(events, SessionChange::flashEnd, id);
            bool const failed = told(events, SessionChange::flashFailed, id);
            CHECK(end != failed);
            CHECK(!end || isOld || isNew);
        }
        static_cast<void>(other);
    }
    // (the first two requests, Hello and Attach, begin no flashing; cut = total + 1 cuts none off)
    std::printf("cut in front of each of %u requests: old image %u, new image %u, none %u\n",
                total - 1U,
                bootsOld,
                bootsNew,
                bootsNone);
    CHECK(bootsOld > 0U && bootsNew > 0U && bootsNone > 0U);
}

void ownerLeavesMidWrite() {
    test(
      "the owner leaves while an erase runs: ended by the loop's steps, then the closing reset and "
      "flashFailed");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    partTimes(b);
    auto const  a     = b.client("flasher");
    auto const  other = b.client("other");
    auto const  id    = b.service.idOf(a);
    Image const image = SimFlash::patterned(flashBase, 60, 37);
    b.preload(SimFlash::patterned(flashBase, 60, 800));
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan());
    CHECK(h.sendData(flashBase + sectorBytes));   // the first erase runs now
    CHECK(b.chip.routineRunning());
    b.events();
    b.service.close(a);
    CHECK(b.service.flashing());   // the erase is let end
    CHECK(b.chip.routineRunning());
    W::Access read{};
    read.ops.push_back(AccessOp{.kind = AccessKind::read, .address = flashBase, .size = 4});
    CHECK(b.refusal(other, read) == Failure::busy);
    for(unsigned i = 0; i != 100'000 && b.service.flashing(); ++i) { static_cast<void>(b.turn()); }
    CHECK(!b.service.flashing());
    auto const events = b.events();
    CHECK(told(events, SessionChange::left, id));
    CHECK(told(events, SessionChange::flashFailed, id));
    CHECK(!told(events, SessionChange::flashEnd, id));
    CHECK(!b.chip.routineRunning());
    CHECK(b.chip.runsFirmware() || b.chip.foundNoImage());   // run after a failed flashing (9.2 a)
    CHECK(b.chip.clocks == b.chip.clocksAtReset);
    CHECK(b.reply<W::Accessed>(other, read) != nullptr);
}

void leaveWaits() {
    test(
      "the probe restarts while a program runs: leave() returns once the flashing is closed, "
      "flashFailed");
    static_assert(uc_log::probe::flashRunsAfterFailure);
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    partTimes(b);
    auto const  a     = b.client("flasher");
    auto const  id    = b.service.idOf(a);
    Image const image = SimFlash::patterned(flashBase, 60, 41);
    auto        h     = b.host(a, image);
    CHECK(h.begin() && h.plan() && h.sendUnit(flashBase + unitBytes, 0xFFFF));
    for(unsigned i = 0;
        i != 100'000 && !(b.chip.routineRunning() && b.chip.calls.back() == Routine::rangeProgram);
        ++i)
    {
        static_cast<void>(b.turn());
    }
    CHECK(b.chip.routineRunning());
    b.events();
    b.service.leave(Restart::update);
    CHECK(!b.service.flashing());
    CHECK(!b.chip.routineRunning());
    auto const events = b.events();
    CHECK(told(events, SessionChange::flashFailed, id));
    CHECK(resetSeen(events));
    CHECK(b.service.leaving().has_value());
    CHECK(b.platform.longestUnfed() < Flash::longestStep);
}

void constantContent() {
    test(
      "FlashEnded::control: false for an image of fills only, true once a varied unit is verified");
    for(bool const varied : {false, true}) {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        Image      image;
        // a unit of one fill: constant; the second unit's of another
        for(std::uint32_t s = 0; s != 20; ++s) {
            image[flashBase + (s * sectorBytes)]
              = SimFlash::fill(static_cast<std::uint8_t>(s < 16 ? 0x00 : 0xA5));
        }
        if(varied) { image[flashBase + (18 * sectorBytes)] = pattern(4); }
        auto h = b.host(a, image);
        CHECK(h.flash());
        auto const ended = h.end();
        CHECK(ended.has_value() && !ended->fault && b.holds(image));
        if(ended) { CHECK_EQ(ended->control, varied); }
    }
}

// The chip's times FLASH design 3.2's sums are made of (a W25Q32JV on the bench: D8h 97.6 ms, 52h 70 ms, 20h 35 ms
// a sector, a sector programmed 6.15 ms); the rest of every routine at the part's row.
void benchTimes(Bench& b) {
    using Ns           = SimChip::Nanoseconds;
    b.chip.commandTime = [](std::uint8_t command, std::uint32_t) -> std::optional<Ns> {
        switch(command) {
        case 0xD8: return Ns{97'600'000};
        case 0x52: return Ns{70'000'000};
        case 0x20: return Ns{35'000'000};
        default:   return std::nullopt;
        }
    };
    b.chip.routineTime = [&b](Routine r, std::array<std::uint32_t, 4> const& args) {
        if(r == Routine::rangeProgram) { return Ns{6'150'000} * (args[2] / sectorBytes); }
        return b.chip.partTime(r, args);
    };
}

// The time of a flashing, by the sim's clock, of four shapes of image (FLASH design 3.2) on a W25Q32JV at its typical
// times: ROM write calls, no XIP read over the wire, the chip's idle time between the first erase and the last program.
struct Shape {
    char const* name;
    Image       older;
    Image       image;
    double      designSeconds;
    double
      simSeconds;   // what this sim gave when the bound was set: a slower engine fails the guard
};

void budgetGuard() {
    test(
      "budget guard: F1-F4 on the W25Q32JV row - calls, no flash read over the wire, the chip kept "
      "busy");
    auto const tailOf = [](std::uint32_t from, std::uint32_t sectors, std::uint32_t seed) {
        return SimFlash::patterned(flashBase + (from * sectorBytes), sectors, seed);
    };
    std::vector<Shape> shapes;
    {
        // F1: 408 KiB (102 sectors) over an older image, the ten sectors behind it other data
        Image older = tailOf(0, 112, 1000);
        shapes.push_back({"F1 408 KiB changed", older, tailOf(0, 102, 1), 1.71, 1.501});
        Image same     = tailOf(0, 102, 1);
        Image withTail = tailOf(102, 10, 1102);
        same.insert(withTail.begin(), withTail.end());
        shapes.push_back({"F2 408 KiB unchanged", same, tailOf(0, 102, 1), 0.20, 0.092});
        // F1 like for like (the J-Link's record, FLASH design section 0): 384 KiB, six whole units over an older image
        shapes.push_back(
          {"F1 384 KiB like for like", tailOf(0, 96, 1500), tailOf(0, 96, 5), 1.44, 1.245});
        // F3 as the design has it: 72 KiB over another image, the rest of its second unit that image's data
        shapes.push_back(
          {"F3 72 KiB over data", tailOf(0, 32, 2000), tailOf(0, 18, 3), 0.44, 0.307});
        // and over a blank tail: the neighbours proven blank where a larger erase can win
        shapes.push_back(
          {"F3 72 KiB, blank behind", tailOf(0, 18, 2000), tailOf(0, 18, 3), 0.44, 0.307});
        // F3 like for like: 64 KiB, one whole unit
        shapes.push_back(
          {"F3 64 KiB like for like", tailOf(0, 16, 2500), tailOf(0, 16, 6), 0.34, 0.218});
        shapes.push_back(
          {"F4 1 MiB changed", tailOf(0, 256, 3000), tailOf(0, 256, 4), 3.63, 3.296});
        Image one                               = tailOf(0, 256, 4);
        Image changed                           = one;
        changed[flashBase + (77 * sectorBytes)] = pattern(4242);
        shapes.push_back({"F4 1 MiB, one sector changed", one, changed, 0.50, 0.293});
    }
    for(auto const& shape : shapes) {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        benchTimes(b);
        b.preload(shape.older);
        auto const a = b.client("flasher");
        unsigned   xipReads{};
        b.chip.faultsAt = [&xipReads](std::uint32_t address, bool) {
            if(address >= 0x1000'0000U && address < 0x1800'0000U) { ++xipReads; }
            return false;
        };
        auto       h    = b.host(a, shape.image);
        auto const from = b.platform.now();
        CHECK(h.begin());
        auto const romAtBegin = b.chip.calls.size();
        bool const ok         = h.plan() && h.send() && h.syncAll() && h.verify() && h.commit();
        auto const ended      = h.end(true);
        auto const took
          = std::chrono::duration_cast<std::chrono::microseconds>(b.platform.now() - from);
        b.chip.faultsAt = {};
        CHECK(ok && ended.has_value() && !ended->fault);
        CHECK(b.holds(shape.image));
        auto const units = static_cast<unsigned>(h.units().size());
        auto const calls = b.writeCalls();
        // every boot ROM call behind the FlashBegin: erases, programs, read mode selects and flushes
        auto const romCalls = static_cast<unsigned>(b.chip.calls.size() - romAtBegin);
        CHECK(romCalls <= (3U * units) + 5U);
        // the read ladder's look at its control (one word, Rp2350Flash.hpp asControl); a blank proof reads the DMA's
        // copy in RAM
        CHECK(xipReads <= 4U);
        double const seconds = static_cast<double>(took.count()) / 1e6;
        double       chipBusy{};
        double       idle{};
        if(ended) {
            chipBusy
              = static_cast<double>((ended->times.erase + ended->times.program).count()) / 1e6;
            idle = static_cast<double>(ended->times.chipIdle.count()) / 1e6;
            if(chipBusy > 0) { CHECK(idle < 0.10 * (chipBusy + idle)); }
        }
        std::printf(
          "%-30s sim %.3f s, design %.2f s (%+.0f %%): %u units, %u write calls, chip busy %.3f s, "
          "idle %.3f s, %u ROM calls, proofs %u, open %.3f s, plan %.3f s, verify %.3f s, staging "
          "%.3f s\n",
          shape.name,
          seconds,
          shape.designSeconds,
          100.0 * ((seconds / shape.designSeconds) - 1.0),
          units,
          calls,
          chipBusy,
          idle,
          romCalls,
          b.service.flashCounts().proofs,
          ended ? static_cast<double>(ended->times.open.count()) / 1e6 : 0.0,
          ended ? static_cast<double>(ended->times.plan.count()) / 1e6 : 0.0,
          ended ? static_cast<double>(ended->times.verify.count()) / 1e6 : 0.0,
          ended ? static_cast<double>(ended->times.staging.count()) / 1e6 : 0.0);
        CHECK(seconds <= shape.designSeconds);
        CHECK(seconds <= (1.03 * shape.simSeconds) + 0.005);
    }
}

// ---- the Service around a flashing (step 1 on, ported to the new requests)

void wholeFlashing() {
    test(
      "a flashing: begun, planned, sent, synced, verified, the first sector last, ended with the "
      "counts; "
      "the image boots after a Reset");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    auto const a     = b.client("flasher");
    b.events();
    Image      image = SimFlash::patterned(flashBase, 2, 1);
    auto const last  = flashBase + static_cast<std::uint32_t>(b.chip.flash.size()) - sectorBytes;
    image[last]      = pattern(2);
    auto h           = b.host(a, image);
    CHECK(h.begin());
    CHECK(h.begun().has_value() && h.begun()->base == flashBase && h.begun()->sector == sectorBytes
          && h.begun()->block == unitBytes);
    CHECK_EQ(b.chip.chipResets, 1U);   // the writer's watchdog reset of the chip
    CHECK(h.plan() && h.send() && h.syncAll() && h.verify() && h.commit());
    auto const ended = h.end(true);
    CHECK(ended.has_value() && ended->sectors == 3 && ended->programmed == 3 && !ended->fault);
    CHECK(b.holds(image));
    CHECK(b.chip.coreHalted()
          && !b.chip.runsFirmware());   // halted at its vector: a Reset comes next
    CHECK(
      b.reply<W::Done>(
        a,
        W::Reset{.kind = ResetKind::system, .haltAtVector = false, .low = Millis{0}, .before = {}})
      != nullptr);
    CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());

    test("a second flashing on the same probe: the counts start again");
    auto g = b.host(a, image);
    CHECK(g.flash());
    auto const again = g.end(true);
    CHECK(again.has_value() && again->sectors == 3 && again->programmed == 0);

    test("a FlashEnd without halt: the image runs behind the closing reset");
    auto k = b.host(a, SimFlash::patterned(flashBase, 1, 3));
    CHECK(k.flash());
    CHECK(k.end(false).has_value());
    b.work(20);
    CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());

    test("a client attached to core 1 is refused: its Reset would not boot the image");
    auto const other  = b.client("core one", 1);
    auto const resets = b.chip.chipResets;
    b.events();
    CHECK(b.refusal(other, W::FlashBegin{}) == Failure::badRequest);
    CHECK_EQ(b.chip.chipResets, resets);
    CHECK(b.events().empty());                                      // nothing begun, nothing told
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);   // core 0's client still can
    CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
}

void everyState() {
    test("the flash requests without a FlashBegin, and without a target");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    auto const loose = b.service.open().value_or(0);
    CHECK(b.refusal(loose, W::FlashBegin{}) == Failure::badRequest);   // no hello
    W::Hello hello{};
    hello.client = Name{"loose"};
    CHECK(b.reply<W::Welcome>(loose, hello) != nullptr);
    CHECK(b.refusal(loose, W::FlashBegin{}) == Failure::notAttached);
    CHECK(b.refusal(loose, W::FlashEnd{}) == Failure::badRequest);
    auto const a = b.client("a");
    CHECK(!b.put(a, flashBase, pattern(1)).has_value());
    CHECK(b.answer.result.error().why == Failure::badRequest);
    CHECK(b.refusal(a, W::FlashSync{}) == Failure::badRequest);
    CHECK(b.refusal(a, W::FlashVerify{}) == Failure::badRequest);
    CHECK(b.refusal(a, W::FlashEnd{}) == Failure::badRequest);
    CHECK_EQ(b.chip.chipResets, 0U);   // nothing of the target touched

    test(
      "in a flashing: a FlashBegin again, a sector of the wrong length, an address that is no "
      "sector, "
      "a sector no plan wants, a FlashVerify before anything is planned");
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    CHECK(b.refusal(a, W::FlashBegin{}) == Failure::badRequest);
    CHECK(b.refusal(a, W::FlashVerify{.address = flashBase, .present = 1, .sha256 = {}})
          == Failure::badRequest);
    auto h = b.host(a,
                    Image{
                      {flashBase, pattern(3)}
    });
    CHECK(h.plan());
    auto const bytes = pattern(3);
    auto const data  = [&bytes](std::uint32_t address, std::size_t size) {
        W::FlashData request{.address = address, .crc = SimFlash::crcOf(bytes), .data = {}};
        request.data.insert(request.data.end(),
                            bytes.begin(),
                            bytes.begin() + static_cast<std::ptrdiff_t>(size));
        return request;
    };
    for(std::size_t const size : {std::size_t{0}, std::size_t{1}, std::size_t{sectorBytes - 1}}) {
        CHECK(b.refusal(a, data(flashBase, size)) == Failure::badRequest);
    }
    for(std::uint32_t const address : {flashBase + 1U,
                                       flashBase + (sectorBytes / 2U),
                                       flashBase - sectorBytes,
                                       flashBase + 0x0100'0000U,
                                       flashBase + sectorBytes,   // no plan wants it
                                       0U})
    {
        CHECK(b.refusal(a, data(address, sectorBytes)) == Failure::badRequest);
    }
    CHECK(h.send() && h.syncAll() && h.verify() && h.commit());

    test("in a flashing: the flashing client's other requests refused (FlashEnd first)");
    CHECK(b.refusal(a, W::Detach{}) == Failure::badRequest);   // it would let go of the debug port
    W::Access read{};
    read.ops.push_back(AccessOp{.kind = AccessKind::read, .address = ram, .size = 4});
    CHECK(b.refusal(a, read) == Failure::badRequest);
    CHECK(b.refusal(a, W::Halt{}) == Failure::badRequest);
    CHECK(
      b.refusal(
        a,
        W::Reset{.kind = ResetKind::system, .haltAtVector = false, .low = Millis{0}, .before = {}})
      == Failure::badRequest);
    CHECK(b.reply<W::ProbeStatus>(a, W::Status{}) != nullptr);
    CHECK(b.reply<W::ProfileStopped>(a, W::ProfileStop{}) != nullptr);
    CHECK(b.reply<W::RttClosed>(a, W::RttClose{}) != nullptr);
    CHECK(b.reply<W::SettingsState>(a, W::Settings{}) != nullptr);
    CHECK(b.refusal(a, W::SettingsWrite{.settings = b.service.settings().stored})
          == Failure::badRequest);
    CHECK(b.refusal(a, W::Reboot{}) == Failure::badRequest);
    CHECK(!b.service.leaving());

    test("after the FlashEnd: the flash requests without a flashing again, the rest as before");
    auto const* const ended = b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true});
    CHECK(ended != nullptr && ended->sectors == 1 && ended->programmed == 1);
    CHECK(b.refusal(a, data(flashBase, sectorBytes)) == Failure::badRequest);
    CHECK(b.refusal(a, W::FlashSync{}) == Failure::badRequest);
    CHECK(b.refusal(a, W::FlashEnd{}) == Failure::badRequest);
    CHECK(b.reply<W::Accessed>(a, read) != nullptr);
}

void exclusive() {
    test("exclusive: what another client asks of the target is refused busy, and touches nothing");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    auto const a     = b.client("flasher");
    auto const other = b.client("other");
    auto const third = b.client("third", 1);
    b.events();
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    {
        auto const events = b.events();
        CHECK(told(events, SessionChange::flashBegin, b.service.idOf(a)));
        CHECK(resetSeen(events));   // the writer's reset of the chip
    }
    auto const transfers = b.platform.target.transfers;
    W::Access  read{};
    read.ops.push_back(AccessOp{.kind = AccessKind::read, .address = ram, .size = 4});
    CHECK(b.refusal(other, read) == Failure::busy);
    CHECK(b.refusal(other,
                    W::RttOpen{.block    = ram + 0x1000,
                               .buffers  = 1,
                               .epoch    = 0,
                               .lossless = false,
                               .resume   = {}})
          == Failure::busy);
    CHECK(b.refusal(other,
                    W::ProfileStart{.cores = 1, .mode = ProfileMode::counts, .duration = Millis{0}})
          == Failure::busy);
    CHECK(b.refusal(other,
                    W::Wait{.address = ram,
                            .size    = 4,
                            .mask    = 0xFFFF'FFFFU,
                            .what    = WaitFor::changed,
                            .value   = 0,
                            .timeout = Millis{100}})
          == Failure::busy);
    CHECK(
      b.refusal(
        other,
        W::Reset{.kind = ResetKind::system, .haltAtVector = false, .low = Millis{0}, .before = {}})
      == Failure::busy);
    CHECK(b.refusal(other, W::FlashBegin{}) == Failure::busy);
    CHECK(!b.put(other, flashBase, pattern(1)).has_value());
    CHECK(b.answer.result.error().why == Failure::busy);
    CHECK(b.refusal(other, W::FlashEnd{.halt = true}) == Failure::busy);
    CHECK(b.refusal(other, W::Halt{}) == Failure::busy);
    CHECK(b.refusal(other, W::Go{}) == Failure::busy);
    CHECK(b.refusal(other, W::CoreStatus{}) == Failure::busy);
    CHECK(b.refusal(other, W::ReadRegisters{.which = 1}) == Failure::busy);
    CHECK(b.refusal(
            other,
            W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
          == Failure::busy);
    CHECK(b.refusal(other, W::Transfer{}) == Failure::busy);
    CHECK(b.refusal(third, read) == Failure::busy);   // core 1's port is the same target
    {
        // a SettingsWrite changes the clock the flashing runs at, a Reboot would leave the core in the routines
        auto written         = b.service.settings().stored;
        written.swdClockMost = 1'000 * si::kilo<si::hertz>;
        auto const before    = b.service.settings();
        CHECK(b.refusal(other, W::SettingsWrite{.settings = written}) == Failure::busy);
        CHECK(b.service.settings() == before);
        CHECK(b.refusal(other, W::Reboot{}) == Failure::busy);
        CHECK(!b.service.leaving());
    }
    CHECK_EQ(b.platform.target.transfers, transfers);
    CHECK(b.platform.linePulses == 0);
    CHECK(b.chip.coreHalted());

    test("exclusive: what touches no target is answered; the others' Detach too");
    CHECK(b.reply<W::ProbeStatus>(other, W::Status{}) != nullptr);
    CHECK(b.reply<W::ProfileStopped>(other, W::ProfileStop{}) != nullptr);
    CHECK(b.reply<W::RttClosed>(other, W::RttClose{}) != nullptr);
    CHECK(b.reply<W::SettingsState>(other, W::Settings{}) != nullptr);
    CHECK(b.reply<W::Done>(third, W::Detach{}) != nullptr);
    CHECK_EQ(b.platform.target.transfers, transfers);
    CHECK_EQ(b.platform.releases, 0U);   // the flashing client still holds the port
    auto const late = b.service.open().value_or(0);
    W::Hello   hello{};
    hello.client = Name{"late"};
    CHECK(b.reply<W::Welcome>(late, hello) != nullptr);

    test("exclusive: the target is everyone's again behind the FlashEnd, the others told");
    b.events();
    CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
    CHECK(told(b.events(), SessionChange::flashEnd, b.service.idOf(a)));
    CHECK(b.reply<W::Accessed>(other, read) != nullptr);
    CHECK(b.reply<W::FlashBegun>(other, W::FlashBegin{}) != nullptr);   // its own flashing now
    CHECK(b.refusal(a, W::FlashBegin{}) == Failure::busy);
    CHECK(b.reply<W::FlashEnded>(other, W::FlashEnd{.halt = true}) != nullptr);
}

// The lever on a flashing that holds a target nobody can reach otherwise (FLASH_SPEED.md "Fixes of the step 1 check",
// finding 4): the reset line, from any client, ends the flashing - its client hears the end and is refused its next
// FlashData - and resets the chip; the CMSIS-DAP's nRESET pin the same (dap_test).
// Or a reset of the whole chip over the debug wires, where the line is not wired.
void lineEndsFlashing() {
    for(auto const& [owner, kind] :
        {
          std::pair{false,   ResetKind::line},
          std::pair{ true,   ResetKind::line},
          std::pair{false,  ResetKind::debug},
          std::pair{ true, ResetKind::rescue}
    })
    {
        test(
          owner
            ? "the flashing client's own reset of the chip: the flashing over, the chip reset"
            : "another client's reset of the chip: the flashing over, the chip reset, both told");
        Bench      b;
        auto const a     = b.client("flasher");
        auto const other = b.client("other");
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.put(a, flashBase, pattern(1)).has_value());
        b.events();
        auto const by        = owner ? a : other;
        auto const resetsNow = b.chip.chipResets;
        CHECK(b.reply<W::Done>(
                by,
                W::Reset{.kind = kind, .haltAtVector = false, .low = Millis{10}, .before = {}})
              != nullptr);
        CHECK_EQ(b.platform.linePulses, kind == ResetKind::line ? 1U : 0U);
        CHECK_EQ(b.chip.chipResets, resetsNow + 1U);
        CHECK(!b.service.flashing());
        CHECK(told(b.events(), SessionChange::flashEnd, b.service.idOf(a)));
        // the line reset the chip: no reset of the chip is owed behind it (payOwedReset would make one)
        auto const chipResets = b.chip.chipResets;
        for(int i = 0; i != 4; ++i) {
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{1000});
        }
        CHECK_EQ(b.chip.chipResets, chipResets);
        Sector const second = pattern(2);
        W::FlashData late{.address = flashBase, .crc = SimFlash::crcOf(second), .data = {}};
        late.data.insert(late.data.end(), second.begin(), second.end());
        CHECK(b.refusal(a, late) == Failure::badRequest);   // no flashing any more
        W::Access read{};
        read.ops.push_back(AccessOp{.kind = AccessKind::read, .address = ram, .size = 4});
        CHECK(b.reply<W::Accessed>(other, read) != nullptr);
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);   // and it can begin again
        CHECK(b.put(a, flashBase, pattern(3)).has_value());
        CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{}) != nullptr);
    }
}

// A reset of the whole chip that ends another client's flashing and does not reach the chip: the flashing is over all
// the same (its client may be one that hangs), and nobody but the probe knows that core 0 still stands in the flash
// routines, on the flashing's clocks: the probe makes the flashing's own closing reset, and the target runs.
void lineNotWiredEndsFlashing() {
    enum class Then : std::uint8_t { flasherStays, flasherGoes, calls };
    for(auto const then : {Then::flasherStays, Then::flasherGoes, Then::calls}) {
        test(then == Then::flasherGoes
               ? "a flashing ended by a line that is not wired, its client gone: the target runs"
             : then == Then::calls
               ? "... in the middle of an erase or a program"
               : "a flashing ended by a line that is not wired: noReset, and the target runs");
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        auto const a     = b.client("flasher");
        auto const slot  = b.service.open().value_or(0);
        W::Hello   hello{};
        hello.client
          = Name{std::string_view{"tool"}};   // (uc_log_probe_tool reset attaches nothing)
        CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
        b.preload(Image{
          {flashBase + (4U * sectorBytes), pattern(7)}
        });
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        if(then == Then::calls) {
            auto h = b.host(a, SimFlash::patterned(flashBase, 2, 33));
            CHECK(h.plan() && h.send());
        } else {
            CHECK(b.put(a, flashBase, pattern(1)).has_value());
        }
        b.events();
        b.platform.lineWired = false;
        auto const resets    = b.chip.chipResets;
        CHECK(b.refusal(slot,
                        W::Reset{.kind         = ResetKind::line,
                                 .haltAtVector = false,
                                 .low          = Millis{10},
                                 .before       = {}})
              == Failure::noReset);
        CHECK(!b.service.flashing());
        CHECK(told(b.events(), SessionChange::flashEnd, b.service.idOf(a)));
        if(then == Then::flasherGoes) { b.service.close(a); }
        static_cast<void>(b.work(20));
        // mutation: the flashing given up as if the line had reset the chip (core 0 halted for good)
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        CHECK(!b.chip.coreHalted() && b.chip.runsFirmware());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
        // once: nothing is owed any more
        for(int i = 0; i != 4; ++i) {
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{1000});
        }
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        if(then == Then::flasherGoes) { continue; }
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);   // and it can begin again
        CHECK(b.put(a, flashBase, pattern(3)).has_value());
        CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{}) != nullptr);
        CHECK(b.holds(flashBase, pattern(3)));
    }

    test("... and no reset of its own to be had either: owed, and made when it can be");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        auto const a     = b.client("flasher");
        auto const other = b.client("other");
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.put(a, flashBase, pattern(1)).has_value());
        b.platform.lineWired  = false;
        b.chip.triggerIgnored = true;
        auto const resets     = b.chip.chipResets;
        CHECK(b.refusal(other,
                        W::Reset{.kind         = ResetKind::line,
                                 .haltAtVector = false,
                                 .low          = Millis{10},
                                 .before       = {}})
              == Failure::noReset);
        CHECK(b.chip.coreHalted());
        b.chip.triggerIgnored = false;
        for(int i = 0; i != 3; ++i) {
            static_cast<void>(b.work(20));
            b.platform.pass(Service<SimPlatform>::owedRetry);
        }
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        CHECK(!b.chip.coreHalted() && b.chip.runsFirmware());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
    }

    test("a reset over the wires that ends a flashing, the target not answering: owed as well");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        auto const a     = b.client("flasher");
        auto const other = b.client("other");
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.put(a, flashBase, pattern(1)).has_value());
        b.platform.target.absent = true;   // (its link gone, not its supply)
        CHECK(b.refusal(other,
                        W::Reset{.kind         = ResetKind::debug,
                                 .haltAtVector = false,
                                 .low          = Millis{0},
                                 .before       = {}})
              == Failure::noAnswer);
        CHECK(!b.service.flashing());
        b.platform.target.absent = false;
        auto const resets        = b.chip.chipResets;
        CHECK(b.chip.coreHalted());
        CHECK(
          b.reply<W::Attached>(
            other,
            W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
        for(int i = 0; i != 3; ++i) {
            static_cast<void>(b.work(20));
            b.platform.pass(Service<SimPlatform>::owedRetry);
        }
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        CHECK(!b.chip.coreHalted() && b.chip.runsFirmware());
    }
}

// A FlashBegin while core 0 runs an image that keeps the debugger off the bus (on a board: an image cut half way that
// runs into a stalled flash fetch or a lockup - FLASH_SPEED.md "Fixes of the step 1 check", finding 1): core 0 is
// reset and caught at its reset vector first, where no instruction of the image has run, and the writer opens there.
void beginFromVector() {
    test(
      "a FlashBegin on a core that runs an image which keeps the bus: caught at its vector "
      "first, flashed");
    Bench      b;
    auto const a = b.client("flasher");
    CHECK(
      b.reply<W::Done>(
        a,
        W::Reset{.kind = ResetKind::system, .haltAtVector = false, .low = Millis{0}, .before = {}})
      != nullptr);
    CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());
    // every access but the core's own debug registers (0xE000xxxx) refused while that image runs
    b.chip.faultsAt = [&chip = b.chip](std::uint32_t address, bool) {
        return chip.runsFirmware() && !chip.coreHalted() && address < 0xE000'0000U;
    };
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    CHECK(b.put(a, flashBase, pattern(1)).has_value());
    CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{}) != nullptr);
    CHECK(b.holds(flashBase, pattern(1)));
}

// RP2350-E19 (A2, datasheet D.2.6): "Don't perform a WATCHDOG or POWMAN boot, or a core0 reset with bits other than
// FRCE_OFF.PROC1 set". A half image's random code left FRCE_OFF 0x0000a500 on a board (ROM, SRAM0, SRAM3, SRAM5 forced
// off), and every reset of core 0 the printer asked for then held the core in its reset: "the target did not get
// there in time", for good, the flash never written. The probe clears those bits before core 0's reset.
void forcedOffBeforeCoreReset() {
    for(bool const haltAtVector : {true, false}) {
        test(haltAtVector
               ? "FRCE_OFF bits left by an image: core 0's reset (halted at its vector) still gets "
                 "there"
               : "FRCE_OFF bits left by an image: core 0's reset to run still gets there");
        Bench      b;
        auto const a = b.client("printer");
        // a reset with none of them set writes nothing of FRCE_OFF (each write runs a partial sequence, 7.4)
        CHECK(b.reply<W::Done>(a,
                               W::Reset{.kind         = ResetKind::system,
                                        .haltAtVector = haltAtVector,
                                        .low          = Millis{0},
                                        .before       = {}})
              != nullptr);
        CHECK_EQ(b.chip.frceOffWrites, 0U);
        b.chip.frceOff
          = 0x0100'0000U;   // core 1 forced off alone: no write either (E19 allows PROC1)
        CHECK(b.reply<W::Done>(a,
                               W::Reset{.kind         = ResetKind::system,
                                        .haltAtVector = haltAtVector,
                                        .low          = Millis{0},
                                        .before       = {}})
              != nullptr);
        CHECK_EQ(b.chip.frceOffWrites, 0U);
        b.chip.frceOff = 0;
        // core 1's reset leaves what core 0's image forced off alone (E19 is about core 0's)
        auto const core1 = b.client("core1", 1);
        b.chip.frceOff   = 0x0100'A500U;
        CHECK(b.reply<W::Done>(core1,
                               W::Reset{.kind         = ResetKind::system,
                                        .haltAtVector = false,
                                        .low          = Millis{0},
                                        .before       = {}})
              != nullptr);
        CHECK_EQ(b.chip.frceOff, 0x0100'A500U);
        CHECK(b.reply<W::Done>(a,
                               W::Reset{.kind         = ResetKind::system,
                                        .haltAtVector = haltAtVector,
                                        .low          = Millis{0},
                                        .before       = {}})
              != nullptr);
        CHECK_EQ(b.chip.frceOff, 0x0100'0000U);   // PROC1 as it was
        CHECK(!b.chip.core.heldInReset());
        CHECK_EQ(b.chip.coreResetHolds, 0U);
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.put(a, flashBase, pattern(41)).has_value());
        CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{}) != nullptr);
        CHECK(b.holds(flashBase, pattern(41)));
    }
    test(
      "FRCE_OFF bits left by an image, a FlashBegin first: it catches core 0 at its vector all the "
      "same");
    {
        Bench      b;
        auto const a   = b.client("tool");
        b.chip.frceOff = 0x0000'A500U;
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.put(a, flashBase, pattern(42)).has_value());
        CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{}) != nullptr);
        CHECK(b.holds(flashBase, pattern(42)));
        CHECK_EQ(b.chip.coreResetHolds, 0U);
    }
}

// A Reset whose kind is no enumerator (the wire carries any byte of ResetKind's type: aglio FixedEnum) is no reset by
// the line: while one client flashes, another's is refused busy as its system reset is, and the flashing goes on.
void unknownResetKindWhileFlashing() {
    test(
      "a reset of a kind the wire does not name, from another client in a flashing: refused busy");
    Bench      b;
    auto const a     = b.client("flasher");
    auto const other = b.client("other");
    auto       h     = b.host(a,
                              Image{
                                {              flashBase, pattern(31)},
                                {flashBase + sectorBytes, pattern(32)}
    });
    CHECK(h.begin() && h.plan() && h.send());
    auto const pulses = b.platform.linePulses;
    CHECK(b.refusal(other,
                    W::Reset{.kind         = std::bit_cast<ResetKind>(std::uint8_t{4}),
                             .haltAtVector = false,
                             .low          = Millis{10},
                             .before       = {}})
          == Failure::busy);
    CHECK(b.service.flashing());
    CHECK_EQ(b.platform.linePulses, pulses);
    CHECK_EQ(b.platform.debugResets, 0U);
    CHECK(h.syncAll() && h.verify() && h.commit());
    CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{}) != nullptr);
    CHECK(b.holds(flashBase, pattern(31)) && b.holds(flashBase + sectorBytes, pattern(32)));
}

// The wedge of flash step 1 (FLASH_SPEED.md): a reset by the line ends a flashing behind the image's first sectors;
// the boot ROM launches that head, which dies before its start-up starts the watchdog's tick, and every reset by the
// line or the debug port boots it again. The writer's watchdog trigger without the tick put the chip into a reset that
// never ended; the flashing begun again at once - and any later one - timed out. The writer starts the tick
// (Rp2350Flash.hpp, step 5): the next flashing goes through, at once and after the next line and debug resets.
void lineCutsHead() {
    for(bool const debugReset : {false, true}) {
        test(debugReset
               ? "a head cut by the line, then the debug reset: the next flashing goes through"
               : "a head cut by the line, the flashing begun again at once: it goes through");
        Bench b;
        b.chip.imageStartsTick = false;
        auto const a           = b.client("flasher");
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(
          b.put(a, flashBase, pattern(21)).has_value());   // a head that boots and starts no tick
        CHECK(b.reply<W::Done>(a,
                               W::Reset{.kind         = ResetKind::line,
                                        .haltAtVector = false,
                                        .low          = Millis{10},
                                        .before       = {}})
              != nullptr);
        CHECK(!b.service.flashing());
        static_cast<void>(b.work(10));
        CHECK(!b.chip.tickRuns());   // the head booted, no tick
        if(debugReset) {
            b.platform.target
              .onDebugReset();   // the debug port's reset request: a chip-level reset
            static_cast<void>(b.work(10));
            CHECK(!b.chip.tickRuns());
        }
        for(int round = 0; round != 2; ++round) {
            auto h = b.host(a,
                            Image{
                              {              flashBase, pattern(22)},
                              {flashBase + sectorBytes, pattern(23)}
            });
            CHECK(h.flash());
            CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{}) != nullptr);
            CHECK_EQ(b.chip.heldResets, 0U);
            CHECK(!b.chip.held());
            CHECK(b.holds(flashBase, pattern(22)) && b.holds(flashBase + sectorBytes, pattern(23)));
        }
    }
}

// One up ring in the RAM core 1's port reaches (SimPlatform's `ram`), as a boot's .data copy leaves it.
struct LogRing {
    static constexpr std::uint32_t block      = ram + 0x1000;
    static constexpr std::uint32_t buffer     = ram + 0x2000;
    static constexpr std::uint32_t size       = 1024;
    static constexpr std::uint32_t descriptor = block + Block::descriptorAt(0);

    explicit LogRing(SwdSim::Ram& memory) : ram_{memory} {
        for(std::uint32_t i = 0; i != 16; ++i) {
            ram_.writeByte(block + i,
                           static_cast<std::uint8_t>(i < Block::id.size() ? Block::id[i] : '\0'));
        }
        ram_.setWord(block + Block::upCountAt, 1);
        ram_.setWord(block + Block::downCountAt, 0);
        ram_.setWord(descriptor + Block::nameField, 0);
        ram_.setWord(descriptor + Block::bufferField, buffer);
        ram_.setWord(descriptor + Block::sizeField, size);
        ram_.setWord(descriptor + Block::writeOffsetField, 0);
        ram_.setWord(descriptor + Block::readOffsetField, 0);
        ram_.setWord(descriptor + Block::flagsField, 0);
    }

    void log(std::uint32_t count) {
        auto const wr = ram_.word(descriptor + Block::writeOffsetField);
        for(std::uint32_t i = 0; i != count; ++i) {
            ram_.writeByte(buffer + ((wr + i) % size), 0x55);
        }
        ram_.setWord(descriptor + Block::writeOffsetField, (wr + count) % size);
    }

    [[nodiscard]] std::uint32_t readOffset() const {
        return ram_.word(descriptor + Block::readOffsetField);
    }

    [[nodiscard]] std::uint32_t writeOffset() const {
        return ram_.word(descriptor + Block::writeOffsetField);
    }

private:
    SwdSim::Ram& ram_;
};

void paused() {
    test(
      "the RTT pump: read up to the FlashBegin, nothing while the flashing runs, on again behind "
      "its end");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    LogRing    ring{b.platform.ram};
    auto const reader = b.client("reader", 1);
    CHECK(b.reply<W::RttOpened>(reader,
                                W::RttOpen{.block    = LogRing::block,
                                           .buffers  = 1,
                                           .epoch    = 0,
                                           .lossless = false,
                                           .resume   = {}})
          != nullptr);
    auto const quitter = b.client("quitter", 1);
    CHECK(b.reply<W::RttOpened>(quitter,
                                W::RttOpen{.block    = LogRing::block,
                                           .buffers  = 1,
                                           .epoch    = 0,
                                           .lossless = false,
                                           .resume   = {}})
          != nullptr);
    ring.log(100);
    b.work(20);
    CHECK_EQ(ring.readOffset(), 100U);
    auto const a = b.client("flasher");
    ring.log(50);
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    CHECK_EQ(ring.readOffset(),
             150U);   // the ending boot's last words, read in front of the flashing
    ring.log(70);
    auto const reads = b.platform.port1.memoryReads;
    b.work(20);
    CHECK(b.put(a, flashBase, pattern(4)) == std::optional{true});
    b.work(20);
    CHECK(b.reply<W::RttClosed>(quitter, W::RttClose{})
          != nullptr);   // without the drain in front of its mark
    CHECK_EQ(b.platform.port1.memoryReads, reads);
    CHECK_EQ(ring.readOffset(), 150U);
    CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
    b.work(20);
    CHECK_EQ(ring.readOffset(), ring.writeOffset());

    test(
      "a close for an announced reset while another client flashes: no look at the target (the "
      "pause comes with the close, RttClose::resetPause), nor at the firmware's block");
    {
        auto const              cHeld     = std::make_unique<Bench>();
        Bench&                  c         = *cHeld;
        constexpr std::uint32_t announced = ram + 0x200;   // the image's kvasir_announced_reset
        LogRing                 log{c.platform.ram};
        c.platform.ram.setWord(announced, AnnouncedReset::magicValue);
        c.platform.ram.setWord(announced + 4, AnnouncedReset::hostArmed);
        auto const closing = c.client("closing", 1);
        CHECK(c.reply<W::RttOpened>(closing,
                                    W::RttOpen{.block     = LogRing::block,
                                               .buffers   = 1,
                                               .epoch     = 0,
                                               .announced = announced,
                                               .lossless  = true,
                                               .resume    = {}})
              != nullptr);
        log.log(20);
        c.work(20);
        auto const writer = c.client("flasher");
        CHECK(c.reply<W::FlashBegun>(writer, W::FlashBegin{}) != nullptr);
        c.platform.ram.setWord(announced + 8, 1);   // pending: the printer answers it
        auto const looks  = c.platform.port1.memoryReads;
        auto const writes = c.platform.port1.memoryWrites;
        CHECK(c.reply<W::RttClosed>(closing, W::RttClose{.resetPause = Millis{1500}, .place = 0})
              != nullptr);
        CHECK_EQ(c.platform.port1.memoryReads, looks);
        CHECK_EQ(c.platform.port1.memoryWrites, writes);
        CHECK(c.reply<W::FlashEnded>(writer, W::FlashEnd{.halt = true}) != nullptr);
    }

    test(
      "a client away whose pump session a boot ended: no look for the next one while another "
      "client flashes, the next session begun behind its end");
    {
        auto const              cHeld = std::make_unique<Bench>();
        Bench&                  c     = *cHeld;
        constexpr std::uint32_t epoch = ram + 0x100;   // the RTT epoch: a boot is seen
        LogRing                 log{c.platform.ram};
        auto const              away = c.client("away", 1);
        CHECK(c.reply<W::RttOpened>(away,
                                    W::RttOpen{.block    = LogRing::block,
                                               .buffers  = 1,
                                               .epoch    = epoch,
                                               .lossless = true,
                                               .resume   = {}})
              != nullptr);
        c.service.close(away);   // its connection dies with RTT open: read for while it is away
        log.log(100);
        c.work(20);
        CHECK_EQ(log.readOffset(), 100U);
        // a boot: the block made again between an odd and an even epoch
        c.platform.ram.setWord(epoch, 1);
        LogRing const rebooted{c.platform.ram};
        c.platform.ram.setWord(epoch, 2);
        log.log(10);
        CHECK(c.service.work());   // the boot seen: the pump's session ends
        auto const writer = c.client("flasher");
        CHECK(c.reply<W::FlashBegun>(writer, W::FlashBegin{}) != nullptr);
        auto const looks = c.platform.port1.memoryReads;
        c.platform.wait(Service<SimPlatform>::awayRestartEvery);
        c.work(20);
        CHECK_EQ(c.platform.port1.memoryReads, looks);   // the target is the flashing's
        CHECK(c.reply<W::FlashEnded>(writer, W::FlashEnd{.halt = true}) != nullptr);
        c.platform.wait(Service<SimPlatform>::awayRestartEvery);
        c.work(20);
        CHECK_EQ(log.readOffset(), log.writeOffset());   // the next session begun, and read
    }

    test(
      "a session only kept for a place closed for good (its client is the one that flashes next): "
      "the FlashBegin reads the boot's last words into it and ends it there - back on its place "
      "behind the flashing, the client begins the session of the image that boots (the kept "
      "session joined instead: its first pass met the boot, and nothing read the new one)");
    {
        auto const              cHeld = std::make_unique<Bench>();
        Bench&                  c     = *cHeld;
        constexpr std::uint32_t epoch = ram + 0x100;
        LogRing                 log{c.platform.ram};
        W::RttOpen              open{.block    = LogRing::block,
                                     .buffers  = 1,
                                     .epoch    = epoch,
                                     .lossless = true,
                                     .resume   = {}};
        auto const              away  = c.client("away", 1);
        auto const* const       first = c.reply<W::RttOpened>(away, open);
        CHECK(first != nullptr);
        auto const token   = first != nullptr ? first->token : 0U;
        auto const session = first != nullptr ? first->session : 0U;
        c.service.close(away);   // its connection dies with RTT open: read for while it is away
        log.log(100);
        c.work(20);
        CHECK_EQ(log.readOffset(), 100U);
        // its client, alive on a connection that attaches nothing, closes the place for good
        auto const closer = c.service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"away"}};
        CHECK(c.reply<W::Welcome>(closer, hello) != nullptr);
        CHECK(c.reply<W::RttClosed>(closer, W::RttClose{.resetPause = {}, .place = token})
              != nullptr);
        c.service.close(closer);
        log.log(50);
        c.work(20);
        CHECK_EQ(log.readOffset(), 100U);   // kept, with no passes
        auto const writer = c.client("flasher");
        CHECK(c.reply<W::FlashBegun>(writer, W::FlashBegin{}) != nullptr);
        CHECK_EQ(log.readOffset(), 150U);   // the boot's last words, in front of the flashing
        CHECK(c.reply<W::FlashEnded>(writer, W::FlashEnd{.halt = true}) != nullptr);
        // the image boots: the block made again between an odd and an even epoch
        c.platform.ram.setWord(epoch, 1);
        LogRing const rebooted{c.platform.ram};
        c.platform.ram.setWord(epoch, 2);
        log.log(10);
        auto const back          = c.client("away", 1);
        open.resume              = RttResume{.token = token, .last = std::nullopt};
        auto const* const opened = c.reply<W::RttOpened>(back, open);
        CHECK(opened != nullptr && opened->resumed);
        if(opened != nullptr) { CHECK_EQ(opened->session, session + 1U); }
        c.work(20);
        CHECK_EQ(log.readOffset(), log.writeOffset());   // the new boot is read
    }

    test("a wait of another client: no look while the flashing runs, answered behind it");
    auto const wHeld  = std::make_unique<Bench>();
    Bench&     w      = *wHeld;
    auto const waiter = w.client("waiter", 1);
    w.platform.ram.setWord(ram + 0x100, 1);
    CHECK(w.ask(waiter,
                W::Wait{.address = ram + 0x100,
                        .size    = 4,
                        .mask    = 0xFFFF'FFFFU,
                        .what    = WaitFor::changed,
                        .value   = 0,
                        .timeout = Millis{10'000}})
            .result.has_value());
    CHECK(w.service.waiting(waiter));
    auto const flasher = w.client("flasher");
    CHECK(w.reply<W::FlashBegun>(flasher, W::FlashBegin{}) != nullptr);
    w.platform.ram.setWord(ram + 0x100, 2);
    auto const looks = w.platform.port1.memoryReads;
    W::Answer  answer{};
    CHECK(!w.service.waited(waiter, answer));
    CHECK_EQ(w.platform.port1.memoryReads, looks);
    CHECK(w.reply<W::FlashEnded>(flasher, W::FlashEnd{.halt = true}) != nullptr);
    CHECK(w.service.waited(waiter, answer));
    auto const* const waited = answer.result ? std::get_if<W::Waited>(&*answer.result) : nullptr;
    CHECK(waited != nullptr && waited->met && waited->first == 1 && waited->last == 2);

    test("a wait whose time runs out while the flashing runs: answered then, from its last look");
    auto const tHeld = std::make_unique<Bench>();
    Bench&     t     = *tHeld;
    auto const early = t.client("waiter", 1);
    auto const later = t.client("patient", 1);
    t.platform.ram.setWord(ram + 0x100, 1);
    auto const wait = [&t](std::uint8_t slot, Millis timeout) {
        return t
          .ask(slot,
               W::Wait{.address = ram + 0x100,
                       .size    = 4,
                       .mask    = 0xFFFF'FFFFU,
                       .what    = WaitFor::changed,
                       .value   = 0,
                       .timeout = timeout})
          .result.has_value();
    };
    CHECK(wait(early, Millis{10}));
    auto const asked = t.tag;
    CHECK(wait(later, Millis{60'000}));
    auto const owner = t.client("flasher");
    CHECK(t.reply<W::FlashBegun>(owner, W::FlashBegin{}) != nullptr);
    t.platform.wait(std::chrono::seconds{1});
    auto const unread = t.platform.port1.memoryReads;
    W::Answer  over{};
    CHECK(t.service.waited(early, over));
    CHECK_EQ(over.tag, asked);   // the Wait's own request
    auto const* const ran = over.result ? std::get_if<W::Waited>(&*over.result) : nullptr;
    CHECK(ran != nullptr && !ran->met && ran->first == 1 && ran->last == 1 && ran->looks == 1);
    CHECK(!t.service.waiting(early));
    W::Answer still{};
    CHECK(!t.service.waited(later, still));           // its time is not over: it waits for the end
    CHECK_EQ(t.platform.port1.memoryReads, unread);   // and nothing was read for either
    CHECK(t.reply<W::FlashEnded>(owner, W::FlashEnd{.halt = true}) != nullptr);
    CHECK(t.service.waiting(later));
}

void profileEnded() {
    test(
      "a profile that sampled ends with the FlashBegin: the rest of it, then its ProfileEnded "
      "(stopped)");
    auto const        bHeld   = std::make_unique<Bench>();
    Bench&            b       = *bHeld;
    auto const        sampler = b.client("sampler", 1);
    auto const* const started = b.reply<W::ProfileStarted>(
      sampler,
      W::ProfileStart{.cores = 0b10, .mode = ProfileMode::counts, .duration = Millis{0}});
    CHECK(started != nullptr);
    auto const run = started != nullptr ? started->run : 0U;
    CHECK(b.work(3) == 3);
    auto const a = b.client("flasher");
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    auto const reads = b.platform.port1.memoryReads;
    CHECK_EQ(b.work(10), 0U);   // no burst any more
    CHECK_EQ(b.platform.port1.memoryReads, reads);
    CHECK(b.service.profiling());   // but still something to tell
    Kvasir::StaticVector<std::byte, 2 * streamFrameBytes> out{};
    std::optional<W::ProfileEnded>                        ended{};
    for(unsigned round = 0; round != 10 && !ended; ++round) {
        out.clear();
        b.service.profileInto(b.service.idOf(sampler), out);
        auto const blocks = uc_log_test_probe::TestClient<W>::blocks(out);
        CHECK(blocks.has_value());
        for(auto const& block : blocks.value_or(std::vector<W::Block>{})) {
            if(auto const* const e = std::get_if<W::ProfileEnded>(&block.body)) { ended = *e; }
        }
    }
    CHECK(ended.has_value() && ended->run == run && ended->why == ProfileEnd::stopped
          && ended->cores.size() == 1 && ended->cores[0].samples == 3U * Profiler<2048>::burst);
    CHECK(!b.service.profiling());
    CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
}

void ownerLeaves() {
    test(
      "the flashing client goes away in the middle: ended as a FlashEnd would, the target reset, "
      "the others told");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    auto const a     = b.client("flasher");
    auto const other = b.client("other");
    auto const wdsel = b.chip.wdsel;
    auto const id    = b.service.idOf(a);
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    CHECK(b.put(a, flashBase, pattern(5)) == std::optional{true});
    b.events();
    b.service.close(a);
    auto const events = b.events();
    CHECK(told(events, SessionChange::left, id));
    CHECK(told(events, SessionChange::flashEnd, id));
    CHECK(resetSeen(events));
    CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());   // the image booted
    CHECK_EQ(b.chip.wdsel, wdsel);   // what the writer changed for its reset, as found
    CHECK(b.holds(flashBase, pattern(5)));
    W::Access read{};
    read.ops.push_back(AccessOp{.kind = AccessKind::read, .address = flashBase, .size = 4});
    CHECK(b.reply<W::Accessed>(other, read) != nullptr);
    CHECK(b.reply<W::FlashBegun>(other, W::FlashBegin{})
          != nullptr);   // the next flashing is anyone's

    test(
      "the flashing client goes away while the target does not answer: the next flashing repairs");
    auto const lostHeld = std::make_unique<Bench>();
    Bench&     lost     = *lostHeld;
    auto const c        = lost.client("flasher");
    auto const d        = lost.client("next");
    CHECK(lost.reply<W::FlashBegun>(c, W::FlashBegin{}) != nullptr);
    lost.chip.duringRoutine = [&lost](Routine r, unsigned poll) {
        if(r == Routine::rangeErase && poll == 3) { lost.platform.target.absent = true; }
    };
    CHECK(!lost.put(c, flashBase, pattern(6)).has_value());
    CHECK(lost.answer.result.error().why == Failure::noAnswer);
    lost.service.close(c);   // the end and the reset fail: nobody answers
    CHECK(told(lost.events(), SessionChange::flashFailed, lost.service.idOf(c)));
    lost.chip.duringRoutine     = {};
    lost.platform.target.absent = false;
    CHECK(lost.reply<W::Attached>(
            d,
            W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
    CHECK(lost.reply<W::FlashBegun>(d, W::FlashBegin{}) != nullptr);
    CHECK(lost.put(d, flashBase, pattern(6)) == std::optional{true});
    CHECK(lost.reply<W::FlashEnded>(d, W::FlashEnd{.halt = true}) != nullptr);
    CHECK(lost.holds(flashBase, pattern(6)));

    test(
      "the target gone just when the flashing client leaves: the others told it does not answer");
    auto const quietHeld = std::make_unique<Bench>();
    Bench&     quiet     = *quietHeld;
    auto const q         = quiet.client("flasher");
    quiet.client("other");
    CHECK(quiet.reply<W::FlashBegun>(q, W::FlashBegin{}) != nullptr);
    CHECK(quiet.put(q, flashBase, pattern(6)) == std::optional{true});
    quiet.events();
    quiet.platform.target.absent = true;
    quiet.service.close(q);
    auto const gone = quiet.events();
    CHECK(told(gone, SessionChange::flashEnd, quiet.service.idOf(q)));
    CHECK(std::ranges::any_of(gone, [](Service<SimPlatform>::Event const& e) {
        auto const* const body = std::get_if<W::TargetEvent>(&e.body);
        return body != nullptr && body->what == TargetChange::linkLost;
    }));

    test(
      "the probe restarts while a client flashes (an update's Commit): ended as by its going away, "
      "the image booted, then the target let go");
    auto const rHeld = std::make_unique<Bench>();
    Bench&     r     = *rHeld;
    auto const f     = r.client("flasher");
    auto const fid   = r.service.idOf(f);
    r.client("other");
    CHECK(r.reply<W::FlashBegun>(f, W::FlashBegin{}) != nullptr);
    CHECK(r.put(f, flashBase, pattern(9)) == std::optional{true});
    CHECK(r.chip.coreHalted() && !r.chip.runsFirmware());   // at the stub
    r.events();
    r.service.leave(Restart::update);
    auto const restarting = r.events();
    CHECK(told(restarting, SessionChange::flashEnd, fid));
    CHECK(resetSeen(restarting));
    CHECK(r.chip.runsFirmware() && !r.chip.coreHalted());
    CHECK(r.holds(flashBase, pattern(9)));
    CHECK_EQ(r.platform.releases, 0U);
    CHECK(r.service.leaving().has_value());
    r.service.endFlashing();   // nothing left to end
    CHECK(r.events().empty());
    r.service.letGo();
    CHECK_EQ(r.platform.releases, 1U);
}

void failures() {
    test(
      "a sector that takes nothing: its unit refused flash, written again twice, then the host "
      "gives up; "
      "FlashEnd ends cleanly, flashFailed");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 20, 7);
    b.events();
    auto h            = b.host(a, image);
    b.chip.deafSector = unitBytes + sectorBytes;
    CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
    CHECK(!h.verify());
    CHECK(h.refused() == Failure::flash);
    CHECK_EQ(h.counts().flash, 2U);
    auto const ended = h.end(true);
    CHECK(ended.has_value() && ended->fault.has_value()
          && ended->fault->stage == uc_log::probe::FlashStage::verify
          && ended->fault->address == flashBase + unitBytes);
    CHECK(told(b.events(), SessionChange::flashFailed, b.service.idOf(a)));
    CHECK(b.chip.coreHalted() && !b.chip.routineRunning());
    b.chip.deafSector.reset();

    test("the link lost in a program: the writer opened again, the stages checked, the unit again");
    auto const lHeld = std::make_unique<Bench>();
    Bench&     l     = *lHeld;
    auto const c     = l.client("flasher");
    bool       once{};
    l.chip.duringRoutine = [&l, &once](Routine r, unsigned poll) {
        if(r == Routine::rangeProgram && poll == 5 && !once) {
            once                       = true;
            l.platform.target.loseCall = 1;
        }
    };
    auto g = l.host(c, image);
    CHECK(g.flash());
    auto const ended2 = g.end(true);
    CHECK(ended2.has_value() && !ended2->fault && l.holds(image));
    if(ended2) { CHECK_EQ(ended2->retries, 1U); }

    test(
      "FlashEnd behind a call that never returned twice: the state made again, the flashing over");
    auto const eHeld = std::make_unique<Bench>();
    Bench&     e     = *eHeld;
    auto const f     = e.client("flasher");
    auto const k     = e.client("other");
    CHECK(e.reply<W::FlashBegun>(f, W::FlashBegin{}) != nullptr);
    e.chip.neverReturns = Routine::rangeErase;
    CHECK(!e.put(f, flashBase, pattern(10)).has_value());
    CHECK(e.answer.result.error().why == Failure::timeout);
    e.chip.neverReturns.reset();
    auto const* const closed = e.reply<W::FlashEnded>(f, W::FlashEnd{.halt = true});
    CHECK(closed != nullptr && closed->sectors == 1 && closed->programmed == 0
          && closed->fault.has_value());
    // out of the routine: the chip reset, core 0 held at its reset vector for the client's Reset
    CHECK(!e.chip.routineRunning() && e.chip.coreHalted());
    CHECK(e.chip.clocks == e.chip.clocksAtReset);
    CHECK(
      e.reply<W::Done>(
        f,
        W::Reset{.kind = ResetKind::system, .haltAtVector = false, .low = Millis{0}, .before = {}})
      != nullptr);
    CHECK(e.chip.runsFirmware() || e.chip.foundNoImage());
    W::Access read{};
    read.ops.push_back(AccessOp{.kind = AccessKind::read, .address = flashBase, .size = 4});
    CHECK(e.reply<W::Accessed>(k, read) != nullptr);   // the flash readable again

    test("FlashEnd whose clean-up fails: refused with why, and the flashing is over all the same");
    auto const h2Held = std::make_unique<Bench>();
    Bench&     h2     = *h2Held;
    auto const i      = h2.client("flasher");
    auto const j      = h2.client("other");
    CHECK(h2.reply<W::FlashBegun>(i, W::FlashBegin{}) != nullptr);
    h2.chip.neverReturns = Routine::rangeErase;
    CHECK(!h2.put(i, flashBase, pattern(11)).has_value());
    h2.platform.target.absent = true;   // close() cannot reset the chip: nobody answers
    h2.events();
    CHECK(h2.refusal(i, W::FlashEnd{}) == Failure::noAnswer);
    CHECK(told(h2.events(), SessionChange::flashFailed, h2.service.idOf(i)));
    CHECK(h2.refusal(i, W::FlashEnd{}) == Failure::badRequest);
    h2.platform.target.absent = false;
    h2.chip.neverReturns.reset();
    CHECK(h2.reply<W::ProbeStatus>(j, W::Status{}) != nullptr);
    CHECK(h2.reply<W::Attached>(
            j,
            W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
    CHECK(h2.reply<W::FlashBegun>(j, W::FlashBegin{}) != nullptr);   // the next flashing repairs
    CHECK(h2.put(j, flashBase, pattern(11)) == std::optional{true});
    CHECK(h2.reply<W::FlashEnded>(j, W::FlashEnd{.halt = true}) != nullptr);

    test("a FlashBegin that fails: refused, no flashing, the others told its begin and its end");
    auto const vHeld   = std::make_unique<Bench>();
    Bench&     v       = *vHeld;
    auto const k2      = v.client("flasher");
    auto const m       = v.client("other");
    v.chip.vectorTaken = false;
    v.chip.wdsel       = 0x0000'0001;   // the firmware's own choice of what its watchdog resets
    v.events();
    CHECK(v.refusal(k2, W::FlashBegin{}) == Failure::timeout);
    CHECK_EQ(v.chip.wdsel, 0x0000'0001U);   // what the writer changed for its reset, put back
    auto const events = v.events();
    CHECK(told(events, SessionChange::flashBegin, v.service.idOf(k2)));
    CHECK(told(events, SessionChange::flashEnd, v.service.idOf(k2)));
    CHECK(v.reply<CoreState>(m, W::CoreStatus{}) != nullptr);   // not busy
    CHECK(!v.put(k2, flashBase, pattern(1)).has_value());
    CHECK(v.answer.result.error().why == Failure::badRequest);
    v.chip.vectorTaken = true;
    CHECK(v.reply<W::FlashBegun>(k2, W::FlashBegin{}) != nullptr);
    CHECK(v.reply<W::FlashEnded>(k2, W::FlashEnd{.halt = true}) != nullptr);

    test(
      "a FlashBegin that fails behind a successful clean-up: the target reset, its image runs "
      "again");
    auto const uHeld = std::make_unique<Bench>();
    Bench&     u     = *uHeld;
    auto const x     = u.client("flasher");
    bool       first{};
    u.chip.duringRoutine = [&u, &first](Routine which, unsigned poll) {
        if(which == Routine::exitXip && poll == 1 && !first) {
            first                      = true;
            u.platform.target.loseCall = 1;
        }
    };
    u.events();
    CHECK(u.refusal(x, W::FlashBegin{}) == Failure::probe);
    CHECK_EQ(u.chip.chipResets, 2U);   // the open() that failed and the clean-up's open()
    CHECK(u.chip.runsFirmware() && !u.chip.coreHalted());
    auto const told2 = u.events();
    CHECK(told(told2, SessionChange::flashEnd, u.service.idOf(x)));
    CHECK(resetSeen(told2));

    test("a ROM without the routines: unsupported, no reset of the chip, the image runs again");
    auto const rHeld = std::make_unique<Bench>();
    Bench&     r     = *rHeld;
    auto const n     = r.client("flasher");
    r.chip.removeEntry(SimChip::code('R', 'E'));
    CHECK(r.refusal(n, W::FlashBegin{}) == Failure::unsupported);
    CHECK_EQ(r.chip.chipResets, 0U);
    CHECK(r.chip.runsFirmware()
          && !r.chip.coreHalted());   // let go from the vector it was caught at
}

void costs() {
    test("what one request costs: FlashBegin's transfers and its time");
    auto const bHeld  = std::make_unique<Bench>();
    Bench&     b      = *bHeld;
    auto const a      = b.client("flasher");
    auto const before = b.platform.target.transfers;
    auto const began  = b.platform.now();
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    auto const begin  = b.platform.target.transfers - before;
    auto const middle = b.platform.target.transfers;
    auto const from   = b.platform.now();
    CHECK(b.put(a, flashBase, pattern(12)) == std::optional{true});
    auto const sector = b.platform.target.transfers - middle;
    auto const took   = b.platform.now() - from;
    std::printf("transfers: FlashBegin %u (%llu us), a one-sector image written %u (%llu us)\n",
                begin,
                static_cast<unsigned long long>((from - began).count()),
                sector,
                static_cast<unsigned long long>(took.count()));
    CHECK(begin < Flash::stepTransfers());
    std::printf("the flasher's RAM here: %zu bytes, a bench %zu bytes\n",
                sizeof(Flash),
                sizeof(Bench));
    CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);

    test(
      "a routine that never returns on a wire that slows down: over after its bound, no request "
      "longer");
    auto const sHeld = std::make_unique<Bench>();
    Bench&     s     = *sHeld;
    auto const c     = s.client("flasher");
    CHECK(s.reply<W::FlashBegun>(c, W::FlashBegin{}) != nullptr);
    s.chip.neverReturns  = Routine::rangeErase;
    s.chip.duringRoutine = [&s](Routine which, unsigned poll) {
        // an access outlasts a transfer and its most idle cycles: the debug port halves the clock until it does not
        if(which == Routine::rangeErase && poll == 1) { s.platform.target.accessTime = 300; }
    };
    s.longestHandler = {};
    CHECK(!s.put(c, flashBase, pattern(13)).has_value());
    CHECK(s.answer.result.error().why == Failure::timeout);
    CHECK(s.platform.target.clockSteps >= 2U);
    std::printf("a hung erase on a wire slowed down %u times: the longest request %llu us\n",
                s.platform.target.clockSteps,
                static_cast<unsigned long long>(s.longestHandler.count()));
    // tried twice: on the raised clock, then behind a reset one rung lower
    CHECK_EQ(s.chip.chipResets, 2U);
    CHECK(s.longestHandler < Flash::requestTime);

    test("the request's deadline: a FlashBegin whose clean-up would begin behind it does not");
    auto const dHeld     = std::make_unique<Bench>();
    Bench&     d         = *dHeld;
    auto const e         = d.client("flasher");
    d.chip.neverReturns  = Routine::flushCache;
    d.chip.duringRoutine = [&d](Routine which, unsigned poll) {
        // the wire stalls in the first open(): most of the request's time is gone when its last routine hangs
        if(which == Routine::connectInternalFlash && poll == 1 && d.chip.chipResets == 1) {
            d.platform.wait(std::chrono::milliseconds{4950});
        }
    };
    auto const start = d.platform.now();
    CHECK(d.refusal(e, W::FlashBegin{}) == Failure::timeout);
    auto const spent = d.platform.now() - start;
    // no second open() began behind the deadline; the closing reset of the chip has its own time
    CHECK_EQ(d.chip.chipResets, 2U);
    CHECK(spent >= Flash::requestTime);
    CHECK(spent < Flash::requestTime + Flash::closeTime);
    d.work(20);
    CHECK(d.chip.runsFirmware() && !d.chip.coreHalted());   // the image boots behind it
    CHECK(d.chip.clocks == d.chip.clocksAtReset);
}

// The chip's reset in the writer's open() and the boot ROM's slow flash behind it leave the debug port with idle cycles
// behind every access and a halved clock (Dap.hpp): both are taken back when the reset is over, and stay away.
void portRelaxed() {
    test("WAITs in the chip's reset: no idle cycle and the wire's full clock at the first routine");
    auto const bHeld   = std::make_unique<Bench>();
    Bench&     b       = *bHeld;
    auto const a       = b.client("flasher");
    auto const full    = b.platform.speed();
    bool       booting = false;
    b.chip.onChipReset = [&booting, then = b.chip.onChipReset] {
        if(then) { then(); }
        booting = true;
    };
    // every access slower than a transfer and its most idle cycles while the chip boots to the writer's stub
    bool ran                       = false;
    b.platform.target.accessTimeOf = [&b, &booting, &ran] {
        if(booting && !b.chip.coreHalted()) { ran = true; }
        if(booting && ran && b.chip.coreHalted()) { booting = false; }   // at the stub
        return booting ? 300U : 0U;
    };
    std::optional<unsigned> idleAtFirst{};
    std::optional<unsigned> stepsAtFirst{};
    unsigned                idleMost{};
    b.chip.duringRoutine = [&idleAtFirst, &stepsAtFirst, &b](Routine, unsigned) {
        if(!idleAtFirst) {
            idleAtFirst  = b.service.dap().idleCycles();
            stepsAtFirst = b.platform.target.clockSteps;
        }
    };
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    CHECK(b.service.dap().counters().slowerSteps >= 1U);   // the reset did slow the wire down
    CHECK(idleAtFirst.has_value() && *idleAtFirst == 0U);
    CHECK(stepsAtFirst.has_value() && *stepsAtFirst == 0U);
    CHECK(b.platform.speed() == full);
    // a routine's WAITs add idle cycles again: every access slow while the erase runs
    b.chip.duringRoutine = [&](Routine which, unsigned) {
        b.platform.target.accessTime = which == Routine::rangeErase ? 300U : 0U;
        idleMost                     = std::max(idleMost, b.service.dap().idleCycles());
    };
    b.platform.target.accessTimeOf = {};
    CHECK(b.put(a, flashBase, pattern(21)) == std::optional{true});
    CHECK(idleMost != 0U);
    // they are gone again when the routines have returned
    CHECK_EQ(b.service.dap().idleCycles(), 0U);
    b.chip.duringRoutine         = {};
    b.platform.target.accessTime = 0;
    CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);

    test("the clock the flashing runs on: raised, and as a reset leaves it behind every ending");
    auto const cHeld = std::make_unique<Bench>();
    Bench&     c     = *cHeld;
    auto const d     = c.client("flasher");
    CHECK(c.reply<W::FlashBegun>(d, W::FlashBegin{}) != nullptr);
    CHECK(c.service.flashClock().measured);
    CHECK(c.service.flashClock().rung == Kvasir::Swd::Rp2350::ClockRung::rosc);
    CHECK(c.service.flashPart()
          == std::optional{c.chip.jedecId});   // the part it found, for the log
    CHECK(!(c.chip.clocks == c.chip.clocksAtReset));
    CHECK(c.put(d, flashBase, pattern(22)) == std::optional{true});
    c.service.close(d);   // its client goes away
    CHECK(c.chip.clocks == c.chip.clocksAtReset);
    CHECK_EQ(c.chip.scratch[4], 0U);
    c.work(20);
    CHECK(c.chip.runsFirmware());

    test("a flashing that had to go on with the clocks as found: the next one raises them again");
    auto const lHeld       = std::make_unique<Bench>();
    Bench&     l           = *lHeld;
    auto const m           = l.client("flasher");
    l.chip.readsWrongAbove = Kvasir::Units::hertz(50'000'000);
    CHECK(l.reply<W::FlashBegun>(m, W::FlashBegin{}) != nullptr);
    CHECK(l.put(m, flashBase, pattern(24)) == std::optional{true});
    CHECK(l.holds(flashBase, pattern(24)));
    CHECK(l.service.flashClock().rung == Kvasir::Swd::Rp2350::ClockRung::asFound);
    CHECK_EQ(unsigned{l.service.flashClock().lowered}, 1U);
    CHECK(l.reply<W::FlashEnded>(m, W::FlashEnd{.halt = true}) != nullptr);
    l.chip.readsWrongAbove = {};
    CHECK(l.reply<W::FlashBegun>(m, W::FlashBegin{}) != nullptr);
    CHECK(l.service.flashClock().rung == Kvasir::Swd::Rp2350::ClockRung::rosc);
    CHECK_EQ(unsigned{l.service.flashClock().lowered}, 0U);
    CHECK(l.reply<W::FlashEnded>(m, W::FlashEnd{.halt = true}) != nullptr);

    test("a flash part that stays busy: FlashBegin refused as that, the image running again");
    auto const eHeld       = std::make_unique<Bench>();
    Bench&     e           = *eHeld;
    auto const f           = e.client("flasher");
    e.chip.partBusyForever = true;
    // not Failure::busy: its client would look for another one that flashes
    CHECK(e.refusal(f, W::FlashBegin{}) == Failure::flashBusy);
    CHECK(!e.service.flashing());
    CHECK(e.chip.clocks == e.chip.clocksAtReset);
    e.work(20);
    CHECK(e.chip.runsFirmware());
    e.chip.partBusyForever = false;
    CHECK(e.reply<W::FlashBegun>(f, W::FlashBegin{}) != nullptr);
    CHECK(e.put(f, flashBase, pattern(23)) == std::optional{true});
    CHECK(e.reply<W::FlashEnded>(f, W::FlashEnd{.halt = true}) != nullptr);
}

// The polls of the core's DHCSR while the chip boots on its ring oscillator: a bus access as long as two transfers,
// which idle cycles in front of the fetch make up for - no reason for a slower clock (MemAp run()).
void bootKeepsClock() {
    test("a chip that boots slowly, not slower than the idle cycles make up for: no clock step");
    auto const bHeld   = std::make_unique<Bench>();
    Bench&     b       = *bHeld;
    auto const a       = b.client("flasher");
    bool       booting = false;
    b.chip.onChipReset = [&booting, then = b.chip.onChipReset] {
        if(then) { then(); }
        booting = true;
    };
    bool          ran              = false;
    std::uint32_t tar              = 0;
    b.platform.target.accessTimeOf = [&b, &booting, &ran, &tar] {
        if(booting && !b.chip.coreHalted()) { ran = true; }
        if(booting && ran && b.chip.coreHalted()) { booting = false; }   // at the stub
        // DRW moves TAR on by a word: a bus access. An access port register's own write is no such access.
        std::uint32_t const now = b.platform.chipPort->tar;
        bool const          bus = now == tar + 4U;
        tar                     = now;
        return booting && bus ? 100U : 0U;
    };
    auto const waits = b.platform.target.waits;
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    CHECK(b.platform.target.waits != waits);   // the boot did keep the port waiting
    CHECK_EQ(b.service.dap().counters().slowerSteps, 0U);
    b.platform.target.accessTimeOf = {};
    CHECK(b.put(a, flashBase, pattern(25)) == std::optional{true});
    CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
}

// What a flashing leaves of the debug link and the clock it measured with.
void linkAfter() {
    test("the SWD clock behind the writer's reset: the lower of the session's and the setting's");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        auto const state = b.reply<W::SettingsState>(a, W::Settings{});
        CHECK(state != nullptr);
        W::ProbeSettings settings = state->stored;
        settings.swdClockMost     = 8'000 * si::kilo<si::hertz>;   // below the session's 25 MHz
        CHECK(b.reply<W::SettingsState>(a, W::SettingsWrite{.settings = settings}) != nullptr);
        std::optional<KiloHertz> atFirst{};
        b.chip.duringRoutine = [&atFirst, &b](Routine, unsigned) {
            if(!atFirst) { atFirst = b.platform.speed(); }
        };
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(atFirst.has_value() && *atFirst == 8'000 * si::kilo<si::hertz>);
        b.chip.duringRoutine = {};
        CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
        CHECK(b.platform.speed() == 8'000 * si::kilo<si::hertz>);
    }

    test("a flashing its client left, WAITs in the closing reset: no idle cycle is left behind");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        auto const other = b.client("other");
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.put(a, flashBase, pattern(25)) == std::optional{true});
        // every access slow from the closing reset's trigger on, while the chip boots
        unsigned const resets          = b.chip.chipResets;
        unsigned       idleMost        = 0;
        b.platform.target.accessTimeOf = [&b, resets, &idleMost] {
            idleMost = std::max(idleMost, b.service.dap().idleCycles());
            return b.chip.chipResets != resets ? 300U : 0U;
        };
        b.service.close(a);
        b.platform.target.accessTimeOf = {};
        CHECK(idleMost != 0U);   // the reset did make the port wait
        CHECK_EQ(b.service.dap().idleCycles(), 0U);
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
        static_cast<void>(other);
    }

    test("a FlashEnd long after the last sector: the closing reset has its own time");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.put(a, flashBase, pattern(26)) == std::optional{true});
        b.platform.pass(
          std::chrono::duration_cast<std::chrono::microseconds>(2 * Flash::requestTime));
        b.chip.bootPolls = 8;   // the reset takes a moment to be seen
        CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
        CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
    }

    test("the measure on the wire's full clock: its window is never shorter than measureWindow");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        auto const& info = b.service.flashClock();
        CHECK(info.measured);
        auto const high = info.found.numerical_value_in(si::hertz);
        auto const low  = info.foundLeast.numerical_value_in(si::hertz);
        CHECK(low <= 10'850'000U && high >= 10'850'000U);
        // a read of the counter is 5 us here behind the raise (longer on the boot clock, paced): over 2 ms the two ends
        // are 0.5 % apart - over a hundred reads' time, which a shorter least window would leave, 2 %; the bound has the
        // drift's 10 % on top
        CHECK(info.bound.numerical_value_in(si::hertz) <= 86'800'000U / 100U * 111U);
        CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
    }

    test("a chip whose routines hang on the raised clock: flashed as found, and not raised again");
    {
        using Kvasir::Swd::Rp2350::ClockRung;
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        // flash_select_xip_read_mode does not return while the oscillator's divider is lowered
        b.chip.onClockWrite = [&b](std::uint32_t address) {
            if(address == Kvasir::Swd::Rp2350::FlashRegisters::roscDiv) {
                b.chip.neverReturns = Routine::selectXipReadMode;
            }
        };
        b.chip.onChipReset = [&b, then = b.chip.onChipReset] {
            if(then) { then(); }
            b.chip.neverReturns.reset();
        };
        for(unsigned flashing = 0; flashing != 4; ++flashing) {
            CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
            auto const& info = b.service.flashClock();
            CHECK(info.rung == ClockRung::asFound);
            CHECK_EQ(unsigned{info.lowered}, flashing < 2 ? 1U : 0U);
            CHECK_EQ(info.barred, flashing >= 2);
            CHECK(b.put(a, flashBase + (flashing * 0x1000U), pattern(27)) == std::optional{true});
            CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
        }
    }
}

// Flasher::tuning's closeByChipReset switched off (a chip on which the closing reset does not do what the writer
// needs): no clock is raised, and what the writer no longer does - booting the image behind a flashing nobody ends
// with a Reset - is the Service's reset of the core again.
void withoutChipResetClose() {
    test(
      "FlashTuning::closeByChipReset false: nothing raised, the core's own reset boots the image");
    static_assert(Service<SimPlatform>::Flash::tuning.closeByChipReset);
    auto const bHeld = std::make_unique<Bench>(Tuning{.closeByChipReset = false});
    Bench&     b     = *bHeld;
    auto const a     = b.client("flasher");
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    CHECK(b.service.flashClock().rung == Kvasir::Swd::Rp2350::ClockRung::asFound);
    CHECK(b.chip.clocks == b.chip.clocksAtReset);
    CHECK(b.put(a, flashBase, pattern(31)) == std::optional{true});
    unsigned const resets = b.chip.chipResets;
    b.service.close(a);                    // its client goes away
    CHECK_EQ(b.chip.chipResets, resets);   // no reset of the chip closes the flashing
    b.work(20);
    CHECK(b.chip.runsFirmware());
    CHECK(b.holds(flashBase, pattern(31)));

    // a FlashBegin that fails, and a flashing ended by its client
    auto const c           = b.client("again");
    b.chip.partBusyForever = true;
    CHECK(b.refusal(c, W::FlashBegin{}) == Failure::flashBusy);
    b.work(20);
    CHECK(b.chip.runsFirmware());
    b.chip.partBusyForever = false;
    CHECK(b.reply<W::FlashBegun>(c, W::FlashBegin{}) != nullptr);
    CHECK(b.put(c, flashBase, pattern(32)) == std::optional{true});
    CHECK(b.reply<W::FlashEnded>(c, W::FlashEnd{.halt = true}) != nullptr);
    CHECK(
      b.reply<W::Done>(
        c,
        W::Reset{.kind = ResetKind::system, .haltAtVector = false, .low = Millis{0}, .before = {}})
      != nullptr);
    b.work(20);
    CHECK(b.chip.runsFirmware());
    CHECK(b.holds(flashBase, pattern(32)));
    CHECK(b.chip.clocks == b.chip.clocksAtReset);

    // the core's reset behind an abandoned flashing meets no target: the others are told, whatever the close said
    auto const d = b.client("third");
    b.client("other");
    CHECK(b.reply<W::FlashBegun>(d, W::FlashBegin{}) != nullptr);
    CHECK(b.put(d, flashBase, pattern(33)) == std::optional{true});
    b.events();
    b.chip.core.refuses = [&b](std::uint32_t address, bool write) {
        if(write && address == Kvasir::Swd::Scs::aircr) { b.platform.target.absent = true; }
        return false;
    };
    b.service.close(d);
    CHECK(std::ranges::any_of(b.events(), [](Service<SimPlatform>::Event const& e) {
        auto const* const body = std::get_if<W::TargetEvent>(&e.body);
        return body != nullptr && body->what == TargetChange::linkLost;
    }));
}

// What 18 sectors cost on a flash part at its typical times (SimRp2350.hpp typicalTime: tSE 45 ms, tPP 0.4 ms,
// the bytes at the flash clock), by the platform's clock: the wire at 25 MHz, the chip's routines and its copies. The
// bounds pin the shape - the part's own time and a bounded rest -, not a board's numbers.
void sectorCosts() {
    test("18 sectors programmed, then found unchanged: the part's time and a bounded rest");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    auto const a     = b.client("flasher");
    partTimes(b);
    Image const image = SimFlash::patterned(flashBase, 18, 100);
    for(bool const again : {false, true}) {
        auto       h    = b.host(a, image);
        auto const from = b.platform.now();
        CHECK(h.flash());
        auto const ended = h.end(false);
        auto const took
          = std::chrono::duration_cast<std::chrono::microseconds>(b.platform.now() - from);
        CHECK(ended.has_value() && !ended->fault);
        if(ended) { CHECK_EQ(ended->programmed, again ? 0U : 18U); }
        std::printf("18 sectors %s: %lld us\n",
                    again ? "unchanged" : "programmed",
                    static_cast<long long>(took.count()));
        if(again) {
            CHECK(took < std::chrono::milliseconds{150});
        } else {
            // a block erase (tBE2 150 ms), two sector erases and 18 x 16 pages of 0.4 ms of the part itself
            CHECK(took >= std::chrono::microseconds{150'000 + 90'000 + 115'200});
            CHECK(took < std::chrono::milliseconds{700});
        }
        b.work(20);
    }
    CHECK(b.holds(image));
}

void portsAgain() {
    test(
      "behind a flashing the other core's access port is set up again: a reset may have reached "
      "it");
    auto const bHeld             = std::make_unique<Bench>();
    Bench&     b                 = *bHeld;
    b.platform.resetReachesPorts = true;
    auto const reader            = b.client("reader", 1);
    auto const a                 = b.client("flasher");
    b.platform.ram.setWord(ram + 0x100, 0x1111'1111U);
    b.platform.ram.setWord(ram + 0x104, 0x2222'2222U);
    auto const word = [&b, reader](std::uint32_t address) -> std::optional<std::uint32_t> {
        W::Access read{};
        read.ops.push_back(AccessOp{.kind = AccessKind::read, .address = address, .size = 4});
        auto const* const accessed = b.reply<W::Accessed>(reader, read);
        if(accessed == nullptr || accessed->data.size() != 4) { return std::nullopt; }
        std::uint32_t value{};
        for(std::size_t i = 0; i != 4; ++i) {
            value |= std::to_integer<std::uint32_t>(accessed->data[i]) << (8U * i);
        }
        return value;
    };
    CHECK(word(ram + 0x100) == 0x1111'1111U);   // TAR behind it: the next word's
    auto ports = b.platform.portResets;
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
    // the chip's reset reached it (its TAR is not the witness: the probe sets halting debug again behind the reset,
    // through that port)
    CHECK(b.platform.portResets > ports);
    CHECK(word(ram + 0x104) == 0x2222'2222U);

    test(
      "behind a flashing whose last sector failed in a routine: the FlashEnd opens again, which "
      "resets the chip, and the other core's port is set up again");
    CHECK(word(ram + 0x100) == 0x1111'1111U);
    ports = b.platform.portResets;
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    b.chip.neverReturns = Routine::rangeErase;
    CHECK(!b.put(a, flashBase, pattern(3)).has_value());
    CHECK(b.answer.result.error().why == Failure::timeout);
    b.chip.neverReturns.reset();
    auto const resets = b.chip.chipResets;
    CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
    CHECK_EQ(b.chip.chipResets, resets + 1U);   // close() opened again
    CHECK(b.platform.portResets > ports);
    CHECK(word(ram + 0x104) == 0x2222'2222U);

    test("behind a flashing whose client left: the other core's port is set up again");
    CHECK(word(ram + 0x100) == 0x1111'1111U);
    auto const leaving = b.client("leaving");
    CHECK(b.reply<W::FlashBegun>(leaving, W::FlashBegin{}) != nullptr);
    CHECK_EQ(b.platform.port1.tar, 0U);
    b.service.close(leaving);
    CHECK(b.chip.runsFirmware());
    CHECK(word(ram + 0x104) == 0x2222'2222U);
}

// A bus stuck while a flashing holds the target (Service.hpp, "a target whose bus is stuck"): the flashing's own
// accesses give up, and still the probe frees nothing while it runs - a reset between an erase and its program would
// leave a sector half written. Behind the FlashEnd the stuck bus is freed as anywhere else.
void stuckWhileFlashing() {
    test("a bus stuck in a flashing: no freeing while it runs, freed behind its end");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    auto const a     = b.client("flasher");
    CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
    b.platform.busStuck = true;
    auto const start    = b.platform.now();
    unsigned   tries    = 0;
    while(b.platform.now() - start < std::chrono::seconds{3} && tries != 1000) {
        ++tries;
        static_cast<void>(b.put(a, flashBase, pattern(14)));
        static_cast<void>(b.work(10));
        b.platform.pass(
          std::chrono::milliseconds{50});   // the client sends the sector again a little later
    }
    CHECK(b.platform.debugResets == 0U && b.platform.target.waits > 0U);
    CHECK(b.platform.now() - start >= std::chrono::seconds{3});
    CHECK(b.service.stuckFrees() == 0U);
    CHECK_EQ(b.platform.debugResets, 0U);
    CHECK_EQ(b.platform.linePulses, 0U);
    static_cast<void>(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}));
    for(unsigned i = 0; i != 2000 && b.service.stuckFrees() == 0U; ++i) {
        W::Access read{};
        read.ops.push_back(AccessOp{.kind = AccessKind::read, .address = 0x2000'0000, .size = 4});
        static_cast<void>(b.reply<W::Accessed>(a, read));
        static_cast<void>(b.service.work());
    }
    CHECK_EQ(b.service.stuckFrees(), 1U);
    CHECK_EQ(b.platform.debugResets, 1U);
    // the debug reset was the chip's reset (RP2350 datasheet 7.3.1, Table 560): the flashing owes none any more, and
    // the client's Reset is the core's own again
    CHECK(b.chip.clocks == b.chip.clocksAtReset);
    unsigned const resets = b.chip.chipResets;
    CHECK(
      b.reply<W::Done>(
        a,
        W::Reset{.kind = ResetKind::system, .haltAtVector = false, .low = Millis{0}, .before = {}})
      != nullptr);
    CHECK_EQ(b.chip.chipResets, resets);
}

// FlashEnd{halt} leaves core 0 at its reset vector for the Reset its client sends next. A client that goes away between
// the two (killed, its connection gone) would leave the whole image there for good.
void ownerLeavesHeld() {
    auto const reset = [](bool haltAtVector, ResetKind kind = ResetKind::system) {
        return W::Reset{.kind         = kind,
                        .haltAtVector = haltAtVector,
                        .low          = Millis{kind == ResetKind::line ? 10 : 0},
                        .before       = {}};
    };
    auto const flashed = [](Bench& b, std::uint8_t a, bool halt = true) {
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.put(a, flashBase, pattern(31)) == std::optional{true});
        CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = halt}) != nullptr);
        CHECK(b.chip.coreHalted() == halt);
        b.events();
    };

    test(
      "the flashing client goes away (or lets the target go) between its FlashEnd and its Reset: "
      "the image boots, the others told of a reset");
    for(bool const detaches : {false, true}) {
        for(bool const alone : {false, true}) {
            auto const held = std::make_unique<Bench>();
            Bench&     b    = *held;
            auto const a    = b.client("flasher");
            auto const id   = b.service.idOf(a);
            if(!alone) { b.client("other"); }
            flashed(b, a);
            unsigned const resets = b.chip.core.resets;
            if(detaches) {
                CHECK(b.reply<W::Done>(a, W::Detach{}) != nullptr);
            } else {
                b.service.close(a);
            }
            auto const events = b.events();
            CHECK(told(events, SessionChange::resetBegin, id));
            CHECK(told(events, SessionChange::resetEnd, id));
            CHECK_EQ(b.chip.core.resets, resets + 1U);
            CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());
            CHECK(b.chip.clocks == b.chip.clocksAtReset);
            if(
              detaches) {   // once: a breakpoint the image meets then is not let go by its client's going away
                b.chip.core.halted = true;
                b.service.close(a);
                CHECK(b.chip.coreHalted());
                CHECK_EQ(b.chip.core.resets, resets + 1U);
            }
        }
    }

    test(
      "... behind a Reset that was refused (a write in front of it): the image boots all the same");
    {
        auto const held = std::make_unique<Bench>();
        Bench&     b    = *held;
        auto const a    = b.client("flasher");
        flashed(b, a);
        auto refused = reset(false);
        refused.before.push_back(
          WriteWord{.address = 0x3000'0000, .value = 1});   // nothing is there
        CHECK(b.refusal(a, refused).has_value());
        CHECK(b.chip.coreHalted());
        b.service.close(a);
        CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());
    }

    test("... the probe restarts between the two: the image boots");
    {
        auto const held = std::make_unique<Bench>();
        Bench&     b    = *held;
        auto const a    = b.client("flasher");
        flashed(b, a);
        b.service.leave(Restart::update);
        CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());
    }

    test("... another client goes away: the core waits for the flasher's Reset");
    {
        auto const held  = std::make_unique<Bench>();
        Bench&     b     = *held;
        auto const a     = b.client("flasher");
        auto const other = b.client("other");
        flashed(b, a);
        unsigned const resets = b.chip.core.resets;
        b.service.close(other);
        CHECK(b.chip.coreHalted());
        CHECK_EQ(b.chip.core.resets, resets);
        b.service.close(a);
        CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());
    }

    test("a halt that is not the flashing's stays when the flashing client goes away");
    using Act
      = void (*)(Bench&, std::uint8_t flasher, std::uint8_t other, W::Reset const& atVector);
    for(Act const act :
        {
          // somebody else's Reset that holds the core, a Halt, one behind a Go
          Act{[](Bench& b, std::uint8_t, std::uint8_t o, W::Reset const& r) {
              CHECK(b.reply<W::Done>(o, r) != nullptr);
          }},
          Act{[](Bench& b, std::uint8_t, std::uint8_t o, W::Reset const&) {
              CHECK(b.reply<W::Done>(o, W::Halt{}) != nullptr);
          }},
          Act{[](Bench& b, std::uint8_t a, std::uint8_t o, W::Reset const&) {
              CHECK(b.reply<W::Done>(a, W::Go{}) != nullptr);
              CHECK(b.reply<W::Done>(o, W::Halt{}) != nullptr);
          }},
        })
    {
        auto const held  = std::make_unique<Bench>();
        Bench&     b     = *held;
        auto const a     = b.client("flasher");
        auto const other = b.client("other");
        flashed(b, a);
        act(b, a, other, reset(true));
        CHECK(b.chip.coreHalted());
        unsigned const resets = b.chip.core.resets;
        b.service.close(a);
        CHECK(b.chip.coreHalted());
        CHECK_EQ(b.chip.core.resets, resets);
    }

    test(
      "a Reset that holds the core at its vector waits for its client in the same way: behind a "
      "FlashEnd (what "
      "a host's flashing sends), behind a line reset between the two, without a flashing (a RAM "
      "image's begin)");
    for(int const way : {0, 1, 2}) {
        auto const held  = std::make_unique<Bench>();
        Bench&     b     = *held;
        auto const a     = b.client("flasher");
        auto const other = b.client("other");
        if(way != 2) { flashed(b, a); }
        if(way == 1) { CHECK(b.reply<W::Done>(other, reset(false, ResetKind::line)) != nullptr); }
        CHECK(b.reply<W::Done>(a, reset(true)) != nullptr);
        CHECK(b.chip.coreHalted());
        b.service.close(other);
        CHECK(b.chip.coreHalted());
        b.service.close(a);
        CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());
    }

    test("... nor one behind a FlashEnd that let the core run");
    {
        auto const held  = std::make_unique<Bench>();
        Bench&     b     = *held;
        auto const a     = b.client("flasher");
        auto const other = b.client("other");
        flashed(b, a, false);
        CHECK(b.reply<W::Done>(other, W::Halt{}) != nullptr);
        b.service.close(a);
        CHECK(b.chip.coreHalted());
    }

    test("... nor the image's own behind a FlashEnd that let the core run (a breakpoint)");
    {
        auto const held = std::make_unique<Bench>();
        Bench&     b    = *held;
        auto const a    = b.client("flasher");
        flashed(b, a, false);
        unsigned const resets = b.chip.core.resets;
        b.chip.core.halted    = true;
        b.service.close(a);
        CHECK(b.chip.coreHalted());
        CHECK_EQ(b.chip.core.resets, resets);
    }

    test("... nor the image's own behind the Reset that let it run, by the core's or by the line");
    for(auto const& ran : {reset(false), reset(true, ResetKind::line)}) {
        auto const held = std::make_unique<Bench>();
        Bench&     b    = *held;
        auto const a    = b.client("flasher");
        flashed(b, a);
        CHECK(b.reply<W::Done>(a, ran) != nullptr);
        static_cast<void>(b.work(20));
        CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());
        unsigned const resets = b.chip.core.resets;
        b.chip.core.halted    = true;
        b.service.close(a);
        CHECK(b.chip.coreHalted());
        CHECK_EQ(b.chip.core.resets, resets);
    }

    test("the core let go past the probe's requests (DHCSR written): no reset");
    {
        auto const held = std::make_unique<Bench>();
        Bench&     b    = *held;
        auto const a    = b.client("flasher");
        flashed(b, a);
        W::Access go{};
        go.ops.push_back(AccessOp{.kind    = AccessKind::writeWord,
                                  .address = Kvasir::Swd::Scs::dhcsr,
                                  .size    = 0,
                                  .value   = 0xA05F'0001});
        CHECK(b.reply<W::Accessed>(a, go) != nullptr);
        CHECK(!b.chip.coreHalted());
        unsigned const resets = b.chip.core.resets;
        b.service.close(a);
        CHECK_EQ(b.chip.core.resets, resets);
    }

    test("the target does not answer when the flashing client goes away: the others are told");
    {
        auto const held = std::make_unique<Bench>();
        Bench&     b    = *held;
        auto const a    = b.client("flasher");
        b.client("other");
        flashed(b, a);
        b.platform.target.absent = true;
        b.service.close(a);
        CHECK(std::ranges::any_of(b.events(), [](Service<SimPlatform>::Event const& e) {
            auto const* const body = std::get_if<W::TargetEvent>(&e.body);
            return body != nullptr && body->what == TargetChange::linkLost;
        }));
    }

    test("the image runs already when the flashing client goes away: no second reset");
    for(auto const& go :
        {W::Body{reset(false)}, W::Body{reset(false, ResetKind::line)}, W::Body{W::Go{}}})
    {
        auto const held  = std::make_unique<Bench>();
        Bench&     b     = *held;
        auto const a     = b.client("flasher");
        auto const other = b.client("other");
        flashed(b, a);
        CHECK(b.askBody(other, go).result.has_value());
        static_cast<void>(b.work(20));
        unsigned const resets = b.chip.core.resets;
        b.service.close(a);
        CHECK_EQ(b.chip.core.resets, resets);
        CHECK(b.chip.runsFirmware());
    }

    test("another client flashes behind it: its flashing is not reset away");
    {
        auto const held = std::make_unique<Bench>();
        Bench&     b    = *held;
        auto const a    = b.client("flasher");
        auto const next = b.client("next");
        flashed(b, a);
        CHECK(b.reply<W::FlashBegun>(next, W::FlashBegin{}) != nullptr);
        unsigned const resets = b.chip.core.resets;
        b.service.close(a);
        CHECK_EQ(b.chip.core.resets, resets);
        CHECK(b.put(next, flashBase, pattern(32)) == std::optional{true});
        CHECK(b.reply<W::FlashEnded>(next, W::FlashEnd{.halt = true}) != nullptr);
        CHECK(b.chip.coreHalted());
        CHECK(b.holds(flashBase, pattern(32)));
    }

    test("a guest took the wire behind it: the core is the guest's");
    {
        auto const held = std::make_unique<Bench>();
        Bench&     b    = *held;
        auto const a    = b.client("flasher");
        flashed(b, a);
        CHECK(b.service.connectGuest("debugger", Kvasir::Swd::DataPhase::afterOk).has_value());
        unsigned const resets = b.chip.core.resets;
        b.service.close(a);
        CHECK(b.chip.coreHalted());
        CHECK_EQ(b.chip.core.resets, resets);
    }
}

// A flashing the run of the probe before did not end (Service::lookForLeftBehind): found and ended by the next run
// without a client, and everything else of the target left as it is.
void leftBehind() {
    using Kvasir::Swd::Rp2350::ClockRung;
    using Next = Service<SimPlatform>;
    // the probe's next run, behind an end nobody asked for: its RAM is new, the target as the run before left it
    auto const crashed = [](Bench& b) {
        b.platform.crash();
        b.platform.startImage();
        return std::make_unique<Next>(b.platform);
    };
    auto const turns = [](Bench& b, Next& next, std::chrono::milliseconds time) {
        auto const from = b.platform.now();
        while(b.platform.now() - from < time) {
            static_cast<void>(next.work());
            b.platform.pass(std::chrono::milliseconds{1});
        }
    };
    // a client's flashing on the raised clock, one sector of it written: core 0 halted in the writer's stub
    auto const midFlashing = [](Bench& b) {
        auto const a = b.client("flasher");
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.service.flashClock().rung == ClockRung::rosc);
        CHECK(b.put(a, flashBase, pattern(21)) == std::optional{true});
        CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());
        CHECK(!(b.chip.clocks == b.chip.clocksAtReset));
    };
    auto const setStubWord = [](Bench& b) {
        constexpr std::uint32_t word = Kvasir::Swd::Rp2350::FlashRam::WordUnderStub::stub;
        for(std::uint32_t i = 0; i != 4; ++i) {
            b.platform.setMemoryByte(Kvasir::Swd::Rp2350::FlashRam::stub + i,
                                     static_cast<std::uint8_t>(word >> (8U * i)));
        }
    };
    // a client of the next run
    auto const ask
      = [](Bench& b, Next& next, std::uint8_t slot, W::Body const& body) -> W::Answer const& {
        next.handle(slot, W::Request{.tag = ++b.tag, .body = body}, b.answer);
        return b.answer;
    };
    auto const attach = [&ask](Bench& b, Next& next, std::uint8_t slot, std::uint8_t core) {
        return ask(b,
                   next,
                   slot,
                   W::Attach{.chip     = Chip::rp2350,
                             .core     = core,
                             .speedCap = 25'000 * si::kilo<si::hertz>})
          .result.has_value();
    };
    auto const join = [&ask](Bench& b, Next& next) {
        auto const slot = next.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"next"}};
        CHECK(ask(b, next, slot, hello).result.has_value());
        next.setStream(slot, true);
        return slot;
    };

    test(
      "the probe stops in the middle of a flashing (a panic): its next run resets the target by "
      "itself, without a client, and lets it go");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        midFlashing(b);
        unsigned const resets   = b.chip.chipResets;
        unsigned const releases = b.platform.releases;
        auto const     next     = crashed(b);
        turns(b, *next, std::chrono::milliseconds{100});
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
        CHECK_EQ(next->leftBehind(), 1U);
        CHECK(b.platform.releases > releases);
        turns(b, *next, std::chrono::seconds{10});
        CHECK_EQ(b.chip.chipResets, resets + 1U);   // once
        CHECK(b.chip.runsFirmware());
        CHECK(!b.chip.core.debugEnabled);   // the flashing's halting debug given back
    }

    test("... while an erase runs: looked at again until the routine is back in the stub");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        partTimes(b);
        auto const  a     = b.client("flasher");
        Image const image = SimFlash::patterned(flashBase, 60, 37);
        b.preload(SimFlash::patterned(flashBase, 60, 800));
        auto h = b.host(a, image);
        CHECK(h.begin() && h.plan());
        CHECK(h.sendData(flashBase + sectorBytes));
        CHECK(b.chip.routineRunning());
        auto const next = crashed(b);
        turns(b, *next, std::chrono::seconds{3});
        CHECK(!b.chip.routineRunning());
        CHECK_EQ(next->leftBehind(), 1U);
        CHECK(b.chip.runsFirmware() || b.chip.foundNoImage());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
    }

    test("... the reset cannot be made at first: owed, and made without a client");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        midFlashing(b);
        b.chip.triggerIgnored = true;
        auto const next       = crashed(b);
        turns(b, *next, std::chrono::seconds{8});
        CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());
        b.chip.triggerIgnored   = false;
        unsigned const releases = b.platform.releases;
        turns(b, *next, std::chrono::seconds{8});
        CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
        CHECK(b.platform.releases > releases);
        CHECK(!b.chip.core.debugEnabled);
    }

    test(
      "a core somebody halted is left alone by the run behind a panic, also with the stub's word "
      "in its RAM");
    for(bool const stubWord : {false, true}) {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        auto const a     = b.client("a person");
        CHECK(b.reply<W::Done>(a, W::Halt{}) != nullptr);
        CHECK(b.chip.coreHalted());
        if(stubWord) { setStubWord(b); }
        unsigned const resets = b.chip.chipResets;
        auto const     writes = b.chip.core.dhcsrWrites;
        auto const     next   = crashed(b);
        turns(b, *next, std::chrono::seconds{20});
        CHECK(b.chip.coreHalted() && b.chip.core.debugEnabled);
        CHECK_EQ(b.chip.core.dhcsrWrites, writes);
        CHECK_EQ(b.chip.chipResets, resets);
        CHECK_EQ(next->leftBehind(), 0U);
    }

    test("... nor one halted at the stub's address, where the stub does not stand");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        auto const a     = b.client("a person");
        CHECK(b.reply<W::Done>(a, W::Halt{}) != nullptr);
        b.chip.core.registers[15] = Kvasir::Swd::Rp2350::FlashRam::returnTo;
        unsigned const resets     = b.chip.chipResets;
        auto const     next       = crashed(b);
        turns(b, *next, std::chrono::seconds{20});
        CHECK(b.chip.coreHalted());
        CHECK_EQ(b.chip.chipResets, resets);
        CHECK_EQ(next->leftBehind(), 0U);
    }

    test(
      "a target nobody used since its power-up: looked at once, its debug port alone, and not "
      "woken - no power-up request is written, none stands behind the look");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        unsigned   writes{};
        b.platform.target.onCtrlWrite = [&writes](std::uint32_t) { ++writes; };
        auto const next               = crashed(b);
        turns(b, *next, std::chrono::seconds{10});
        CHECK_EQ(writes, 0U);
        CHECK_EQ(b.platform.target.wakeUps, 1U);   // one look at the port, no more
        CHECK_EQ(b.platform.releases, 1U);
        CHECK_EQ(next->leftBehind(), 0U);
        auto const left = next->dap().controlFound(true);
        CHECK(
          left.has_value()
          && (*left
              & (Kvasir::Swd::Dp::CtrlStat::cdbgPwrUpReq | Kvasir::Swd::Dp::CtrlStat::csysPwrUpReq))
               == 0);
    }

    test(
      "a target whose bus is stuck, or refuses every access, used before the probe's crash: not "
      "reset for the look's sake - freed once a client wants it");
    for(bool const refuses : {false, true}) {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        b.client("before");
        (refuses ? b.platform.busFaults : b.platform.busStuck) = true;
        auto const     next                                    = crashed(b);
        unsigned const transfers                               = b.platform.target.transfers;
        turns(b, *next, std::chrono::seconds{30});
        CHECK(b.platform.target.transfers > transfers);   // looked at
        CHECK_EQ(next->stuckFrees(), 0U);
        CHECK_EQ(b.platform.debugResets + b.platform.linePulses, 0U);
        auto const slot = join(b, *next);
        for(unsigned i = 0; i != 8 && !attach(b, *next, slot, 0); ++i) {
            turns(b, *next, std::chrono::milliseconds{500});
        }
        CHECK_EQ(next->stuckFrees(), 1U);
        CHECK(attach(b, *next, slot, 0));
    }

    test(
      "a debugger connects before the look: the target is its own, and looked at again when it "
      "goes");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        midFlashing(b);
        unsigned const resets = b.chip.chipResets;
        auto const     next   = crashed(b);
        CHECK(next->connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        unsigned const transfers = b.platform.target.transfers;
        turns(b, *next, std::chrono::seconds{3});
        CHECK_EQ(b.platform.target.transfers, transfers);
        CHECK_EQ(b.chip.chipResets, resets);
        CHECK(b.chip.coreHalted());
        next->disconnectGuest();
        turns(b, *next, std::chrono::seconds{1});
        CHECK_EQ(next->leftBehind(), 1U);
        CHECK(b.chip.runsFirmware());
    }

    test("a client flashes before the look: its flashing goes through");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        midFlashing(b);
        auto const next = crashed(b);
        auto const slot = join(b, *next);
        CHECK(attach(b, *next, slot, 0));
        CHECK(ask(b, *next, slot, W::FlashBegin{}).result.has_value());
        unsigned const resets = b.chip.chipResets;
        turns(b, *next, std::chrono::seconds{1});
        SimFlash::Host h{
          [&](W::Body const& body) -> W::Answer const& { return ask(b, *next, slot, body); },
          [&] { static_cast<void>(next->work()); },
          Image{{flashBase, pattern(77)}}};
        CHECK(h.plan() && h.send() && h.syncAll() && h.verify() && h.commit());
        CHECK(ask(b, *next, slot, W::FlashEnd{.halt = false}).result.has_value());
        CHECK_EQ(b.chip.chipResets, resets + 1U);   // the flashing's own end
        CHECK(b.holds(flashBase, pattern(77)));
        turns(b, *next, std::chrono::seconds{10});
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        CHECK_EQ(next->leftBehind(), 0U);
    }

    test("the pause of a reset the firmware announced: no look at the target in it");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        LogRing    ring{b.platform.ram};
        b.client("before");
        setStubWord(b);   // and core 0 runs: a routine that goes on, looked at again and again
        auto const next = crashed(b);
        auto const slot = join(b, *next);
        CHECK(attach(b, *next, slot, 1));
        CHECK(ask(b,
                  *next,
                  slot,
                  W::RttOpen{.block    = LogRing::block,
                             .buffers  = 1,
                             .epoch    = 0,
                             .lossless = true,
                             .resume   = {}})
                .result.has_value());
        turns(b, *next, std::chrono::milliseconds{700});
        CHECK(ask(b, *next, slot, W::RttClose{.resetPause = Millis{1500}, .place = 0})
                .result.has_value());
        unsigned const transfers = b.platform.target.transfers;
        turns(b, *next, std::chrono::milliseconds{1400});
        CHECK_EQ(b.platform.target.transfers, transfers);
        turns(b, *next, std::chrono::milliseconds{700});
        CHECK(b.platform.target.transfers > transfers);   // and again behind it
        CHECK_EQ(next->leftBehind(), 0U);
    }

    test("a run that was asked for looks at no target by itself");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        b.platform.restart(KvasirProbe::Restart::asked);
        b.platform.startImage();
        Next next{b.platform};
        turns(b, next, std::chrono::seconds{10});
        CHECK_EQ(b.platform.target.transfers, 0U);
        CHECK_EQ(b.platform.target.wakeUps, 0U);
        CHECK_EQ(b.platform.releases, 0U);
    }

    test("no target there: looked for a few times, the pins let go between, then no more");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        midFlashing(b);
        b.platform.target.absent = true;
        auto const     next      = crashed(b);
        unsigned const before    = b.platform.releases;
        turns(b, *next, std::chrono::seconds{20});
        unsigned const tries = b.platform.releases - before;
        CHECK(tries >= 5U && tries <= 12U);
        b.platform.target.absent = false;
        turns(b, *next, std::chrono::seconds{20});
        CHECK_EQ(b.platform.releases, before + tries);
        CHECK_EQ(next->leftBehind(), 0U);
    }
}

// A flashing whose closing reset of the chip was not made (Rp2350Flash.hpp, "How a flashing ends"): core 0 stays
// halted on what the flashing made of the clocks, and nothing a client asks lets it go from there - a Reset of core 0
// and a Go make the chip's reset first, or are refused. uc_log's host does just that behind a refused FlashEnd:
// FlashEnd once more, then its Reset.
void resetOwed() {
    using Kvasir::Swd::Rp2350::ClockRung;
    auto const reset = [](bool haltAtVector, ResetKind kind = ResetKind::system) {
        return W::Reset{.kind         = kind,
                        .haltAtVector = haltAtVector,
                        .low          = Millis{kind == ResetKind::line ? 10 : 0},
                        .before       = {}};
    };
    // a flashing on the raised clock whose FlashEnd could not reset the chip
    auto const failedEnd = [](Bench& b, std::uint8_t a) {
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.service.flashClock().rung == ClockRung::rosc);
        CHECK(b.put(a, flashBase, pattern(21)) == std::optional{true});
        b.chip.triggerIgnored = true;
        CHECK(b.refusal(a, W::FlashEnd{.halt = true}) == Failure::timeout);
        CHECK(b.chip.coreHalted());
        CHECK(!(b.chip.clocks == b.chip.clocksAtReset));
        CHECK(b.refusal(a, W::FlashEnd{.halt = true}) == Failure::badRequest);
    };

    test(
      "FlashEnd whose reset is not made, then the client's Reset: the chip's reset, not the "
      "core's");
    for(bool const haltAtVector : {false, true}) {
        auto const bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&     b = *bench;
        auto const a = b.client("flasher");
        failedEnd(b, a);
        // still no reset to be had: refused, and the core stays halted - it never runs on the raised clock
        CHECK(b.refusal(a, reset(haltAtVector)) == Failure::timeout);
        CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());
        CHECK(b.refusal(a, W::Go{}) == Failure::timeout);
        CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());
        b.chip.triggerIgnored = false;
        unsigned const resets = b.chip.chipResets;
        b.events();
        CHECK(b.reply<W::Done>(a, reset(haltAtVector)) != nullptr);
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
        auto const events = b.events();
        CHECK(told(events, SessionChange::resetBegin, b.service.idOf(a)));
        CHECK(told(events, SessionChange::resetEnd, b.service.idOf(a)));
        if(haltAtVector) {
            CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());
        } else {
            static_cast<void>(b.work(20));
            CHECK(b.chip.runsFirmware());
        }
        // nothing is owed any more: the next Reset is the core's own
        CHECK(b.reply<W::Done>(a, reset(false)) != nullptr);
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        static_cast<void>(b.work(20));
        CHECK(b.chip.runsFirmware());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
    }

    test("... then a Go: the image runs behind the chip's reset");
    {
        auto const bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&     b = *bench;
        auto const a = b.client("flasher");
        failedEnd(b, a);
        b.chip.triggerIgnored = false;
        unsigned const resets = b.chip.chipResets;
        CHECK(b.reply<W::Done>(a, W::Go{}) != nullptr);
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        static_cast<void>(b.work(20));
        CHECK(b.chip.runsFirmware());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
        // and a Go behind it is a Go
        CHECK(b.reply<W::Done>(a, W::Go{}) != nullptr);
        CHECK_EQ(b.chip.chipResets, resets + 1U);
    }

    test("the link lost in the FlashEnd and back: the next Reset makes the chip's reset");
    {
        auto const bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&     b = *bench;
        auto const a = b.client("flasher");
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.put(a, flashBase, pattern(22)) == std::optional{true});
        b.platform.target.absent = true;
        CHECK(b.refusal(a, W::FlashEnd{.halt = true}) == Failure::noAnswer);
        b.platform.target.absent = false;
        CHECK(
          b.reply<W::Attached>(
            a,
            W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
        CHECK(!(b.chip.clocks == b.chip.clocksAtReset));
        unsigned const resets = b.chip.chipResets;
        CHECK(b.reply<W::Done>(a, reset(false)) != nullptr);
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        static_cast<void>(b.work(20));
        CHECK(b.chip.runsFirmware());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
    }

    test("another client's Reset of core 0 makes it too; core 1's leaves core 0 where it is");
    {
        auto const bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&     b = *bench;
        auto const a = b.client("flasher");
        auto const c = b.client("core 1", 1);
        auto const o = b.client("other");
        failedEnd(b, a);
        b.chip.triggerIgnored = false;
        unsigned const resets = b.chip.chipResets;
        CHECK(b.reply<W::Done>(c, reset(false)) != nullptr);
        CHECK(b.reply<W::Done>(c, W::Go{}) != nullptr);
        CHECK_EQ(b.chip.chipResets, resets);
        CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());
        CHECK(b.reply<W::Done>(o, reset(false)) != nullptr);
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        static_cast<void>(b.work(20));
        CHECK(b.chip.runsFirmware());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
    }

    test("a Reset by the line behind it: the line's reset is the chip's, nothing is owed after");
    {
        auto const bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&     b = *bench;
        auto const a = b.client("flasher");
        failedEnd(b, a);
        CHECK(b.reply<W::Done>(a, reset(false, ResetKind::line)) != nullptr);
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
        b.chip.triggerIgnored = false;
        unsigned const resets = b.chip.chipResets;
        CHECK(b.reply<W::Done>(a, reset(false)) != nullptr);
        CHECK_EQ(b.chip.chipResets,
                 resets);   // the core's own reset: no watchdog reset of the chip
        static_cast<void>(b.work(20));
        CHECK(b.chip.runsFirmware());
    }

    test("nobody asks: the probe makes the owed reset itself, every owedRetry until it is made");
    {
        constexpr auto retry = Service<SimPlatform>::owedRetry;
        auto const     bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&     b = *bench;
        auto const a = b.client("flasher");
        failedEnd(b, a);
        unsigned const resets = b.chip.chipResets;
        b.chip.triggerIgnored = false;
        static_cast<void>(b.work(20));
        // not at once, although a reset could be had: the client's own Reset has its turn
        CHECK_EQ(b.chip.chipResets, resets);
        CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());
        b.chip.triggerIgnored = true;
        b.platform.pass(retry);
        static_cast<void>(b.work(20));
        CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());   // still no reset to be had
        b.chip.triggerIgnored = false;
        static_cast<void>(b.work(20));
        CHECK_EQ(b.chip.chipResets, resets);   // and not again before owedRetry is over
        b.platform.pass(retry);
        b.events();
        static_cast<void>(b.work(20));
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        CHECK(resetSeen(b.events()));
        static_cast<void>(b.work(20));
        CHECK(b.chip.runsFirmware());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
        b.platform.pass(retry);
        static_cast<void>(b.work(20));
        b.platform.pass(retry);
        static_cast<void>(b.work(20));
        CHECK_EQ(b.chip.chipResets, resets + 1U);   // once
    }

    // `time` of the loop's turns
    auto const turns = [](Bench& b, std::chrono::seconds time) {
        auto const from = b.platform.now();
        while(b.platform.now() - from < time) {
            static_cast<void>(b.turn());
            b.platform.pass(std::chrono::milliseconds{100});
        }
    };
    using Probed = Service<SimPlatform>;

    test(
      "a debugger killed while the reset is owed (its session stands, it sends nothing): made "
      "once it was idle for guestIdle, core 0 still in the stub");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        auto const a     = b.client("flasher");
        failedEnd(b, a);
        b.chip.triggerIgnored = false;
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        CHECK(b.service.guestTurn() != nullptr);
        b.service.close(a);
        unsigned const resets = b.chip.chipResets;
        turns(b, Probed::guestIdle - std::chrono::seconds{2});
        CHECK_EQ(b.chip.chipResets, resets);   // the debugger's, as long as it may still be there
        CHECK(b.chip.coreHalted());
        turns(b, std::chrono::seconds{6});
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
        CHECK(b.service.guestTurn() != nullptr);   // its next command goes on
    }

    test(
      "a debugger that reset the chip by nRESET and sits at a breakpoint: nothing is owed any "
      "more, whoever read core 0's word on the reset - its processor state stays, for minutes "
      "and behind its end");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        b.client("printer", 1);
        auto const a = b.client("flasher");
        failedEnd(b, a);
        b.chip.triggerIgnored = false;
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        CHECK(b.service.guestTurn() != nullptr);
        b.service.close(a);
        b.service.guestHoldReset(true, "openocd");
        b.platform.wait(std::chrono::milliseconds{10});
        b.service.guestHoldReset(false, "openocd");
        CHECK(b.chip.clocks == b.chip.clocksAtReset);   // the chip's reset
        // the debugger brings the port up and reads DHCSR: the probe looked at the core before it, and hands on what
        // that look took (S_RESET_ST clears with the read)
        CHECK(b.service.dap().attach(true).has_value());
        std::uint32_t dhcsr{};
        for(std::uint32_t i = 0; i != 4; ++i) {
            dhcsr |= std::uint32_t{b.chip.core.readByte(Kvasir::Swd::Scs::dhcsr + i).value_or(0)}
                  << (8U * i);
        }
        CHECK((b.service.guestDhcsr(0, dhcsr) & Kvasir::Swd::Scs::Dhcsr::sResetSt) != 0);
        CHECK((b.service.guestDhcsr(0, dhcsr & ~Kvasir::Swd::Scs::Dhcsr::sResetSt)
               & Kvasir::Swd::Scs::Dhcsr::sResetSt)
              == 0);   // once
        b.chip.core.debugEnabled  = true;
        b.chip.core.halted        = true;
        b.chip.core.registers[15] = flashBase + 0x300U;
        unsigned const resets     = b.chip.chipResets;
        turns(b, std::chrono::minutes{5});
        CHECK_EQ(b.chip.chipResets, resets);
        CHECK(b.chip.coreHalted());
        b.service.disconnectGuest();
        turns(b, std::chrono::seconds{10});
        CHECK_EQ(b.chip.chipResets, resets);
    }

    test(
      "a debugger that took core 0 out of the stub without a reset of the chip: at its breakpoint "
      "for minutes nothing resets it, the owed reset is made behind its end");
    {
        auto const bench = std::make_unique<Bench>();
        Bench&     b     = *bench;
        b.client("printer", 1);
        auto const a = b.client("flasher");
        failedEnd(b, a);
        b.chip.triggerIgnored = false;
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        CHECK(b.service.guestTurn() != nullptr);
        b.service.close(a);
        b.chip.core.registers[15] = ram + 0x4000U;   // a program of its own in the RAM
        unsigned const resets     = b.chip.chipResets;
        turns(b, std::chrono::minutes{5});
        CHECK_EQ(b.chip.chipResets, resets);
        CHECK(b.chip.coreHalted());
        b.service.disconnectGuest();
        turns(b, std::chrono::seconds{5});
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        CHECK(b.chip.runsFirmware());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
    }

    test(
      "the owed reset the probe makes itself: the other core's port set up again, no idle cycle "
      "left behind");
    {
        constexpr auto retry = Service<SimPlatform>::owedRetry;
        auto const     bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench& b                     = *bench;
        b.platform.resetReachesPorts = true;
        auto const reader            = b.client("reader", 1);
        auto const a                 = b.client("flasher");
        b.platform.ram.setWord(ram + 0x100, 0x1111'1111U);
        b.platform.ram.setWord(ram + 0x104, 0x2222'2222U);
        auto const word = [&b, reader](std::uint32_t address) -> std::optional<std::uint32_t> {
            W::Access read{};
            read.ops.push_back(AccessOp{.kind = AccessKind::read, .address = address, .size = 4});
            auto const* const accessed = b.reply<W::Accessed>(reader, read);
            if(accessed == nullptr || accessed->data.size() != 4) { return std::nullopt; }
            std::uint32_t value{};
            for(std::size_t i = 0; i != 4; ++i) {
                value |= std::to_integer<std::uint32_t>(accessed->data[i]) << (8U * i);
            }
            return value;
        };
        failedEnd(b, a);
        CHECK(word(ram + 0x100) == 0x1111'1111U);   // core 1's port: TAR behind it, the next word's
        b.chip.triggerIgnored = false;
        // every access slow from the owed reset's trigger on, while the chip boots
        unsigned const resets          = b.chip.chipResets;
        unsigned       idleMost        = 0;
        b.platform.target.accessTimeOf = [&b, resets, &idleMost] {
            idleMost = std::max(idleMost, b.service.dap().idleCycles());
            return b.chip.chipResets != resets ? 300U : 0U;
        };
        auto const ports = b.platform.portResets;
        static_cast<void>(b.work(20));   // the first try waits owedRetry too
        b.platform.pass(retry);
        static_cast<void>(b.work(20));
        b.platform.target.accessTimeOf = {};
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        CHECK(b.platform.portResets > ports);   // the reset reached core 1's port
        CHECK(idleMost != 0U);                  // and made the port wait
        CHECK_EQ(b.service.dap().idleCycles(), 0U);
        CHECK(word(ram + 0x104) == 0x2222'2222U);
    }

    test("a flashing that goes on for longer than owedRetry owes nothing: no reset in its middle");
    {
        constexpr auto retry = Service<SimPlatform>::owedRetry;
        auto const     bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&      b     = *bench;
        auto const  a     = b.client("flasher");
        Image const image = SimFlash::patterned(flashBase, 2, 24);
        auto        h     = b.host(a, image);
        CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
        unsigned const resets = b.chip.chipResets;
        for(unsigned turn = 0; turn != 3; ++turn) {
            b.platform.pass(retry);
            static_cast<void>(b.work(20));
        }
        CHECK_EQ(b.chip.chipResets, resets);
        CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());
        CHECK(h.verify() && h.commit());
        CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        CHECK(b.holds(image));
    }

    test(
      "a new flashing while a reset is owed: its own resets are not taken for one from elsewhere");
    {
        auto const bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&     b = *bench;
        auto const a = b.client("flasher");
        failedEnd(b, a);
        b.chip.triggerIgnored = false;
        // open()'s reset of the chip shows in core 0's flag while the watch for a reset from elsewhere is still
        // armed: the writer of the flashing that runs is not told "the chip was reset, nothing to close"
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        static_cast<void>(b.work(20));
        CHECK(b.service.flashClock().rung == ClockRung::rosc);
        unsigned const resets = b.chip.chipResets;
        CHECK(b.put(a, flashBase, pattern(26)) == std::optional{true});
        CHECK_EQ(b.chip.chipResets, resets);   // still open: no open() made again for the sector
        CHECK(b.reply<W::FlashEnded>(a, W::FlashEnd{.halt = true}) != nullptr);
        CHECK_EQ(b.chip.chipResets, resets + 1U);   // and closed by the chip's reset
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
        CHECK(b.reply<W::Done>(a, reset(false)) != nullptr);
        static_cast<void>(b.work(20));
        CHECK(b.chip.runsFirmware());
        CHECK(b.holds(flashBase, pattern(26)));
    }

    test(
      "a FlashBegin that fails while a reset is owed: closed by the chip's reset, the image runs "
      "again");
    {
        auto const bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&     b = *bench;
        auto const a = b.client("flasher");
        failedEnd(b, a);
        b.chip.triggerIgnored = false;
        // the core is not caught at its vector then (it stays where the owed reset left it): nothing but the writer's
        // closing reset lets it go
        bool lost{};
        b.chip.duringRoutine = [&b, &lost](Routine which, unsigned poll) {
            if(which == Routine::exitXip && poll == 1 && !lost) {
                lost                       = true;
                b.platform.target.loseCall = 1;
            }
        };
        CHECK(b.refusal(a, W::FlashBegin{}) == Failure::probe);
        CHECK(lost);
        CHECK(b.chip.runsFirmware() && !b.chip.coreHalted());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
    }

    test("the flashing client gone, no reset to be had: made when the target is somebody's again");
    {
        constexpr auto retry = Service<SimPlatform>::owedRetry;
        auto const     bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&     b = *bench;
        auto const a = b.client("flasher");
        CHECK(b.reply<W::FlashBegun>(a, W::FlashBegin{}) != nullptr);
        CHECK(b.put(a, flashBase, pattern(23)) == std::optional{true});
        b.chip.triggerIgnored = true;
        b.service.close(a);
        CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());
        CHECK(!(b.chip.clocks == b.chip.clocksAtReset));
        b.chip.triggerIgnored = false;
        // nobody holds the target, its pins are let go: nothing is tried on it
        unsigned const resets = b.chip.chipResets;
        for(unsigned turn = 0; turn != 3; ++turn) {
            b.platform.pass(retry);
            static_cast<void>(b.work(20));
        }
        CHECK_EQ(b.chip.chipResets, resets);
        CHECK(b.chip.coreHalted() && !b.chip.runsFirmware());
        auto const next = b.client("next");
        static_cast<void>(b.work(20));
        b.platform.pass(retry);
        static_cast<void>(b.work(20));
        static_cast<void>(b.work(20));
        CHECK(b.chip.runsFirmware());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
        W::Access read{};
        read.ops.push_back(AccessOp{.kind = AccessKind::read, .address = flashBase, .size = 4});
        CHECK(b.reply<W::Accessed>(next, read) != nullptr);
    }

    test("a reset of the chip from elsewhere while one is owed: seen, and none is made on top");
    {
        constexpr auto retry = Service<SimPlatform>::owedRetry;
        auto const     bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&     b = *bench;
        auto const a = b.client("flasher");
        failedEnd(b, a);
        b.chip.triggerIgnored = false;
        // the board's own reset (its button, its supply): the chip's reset, the image boots
        b.platform.core0.coldReset();
        b.chip.core.loseColdState();
        b.chip.interrupt();
        unsigned const resets = b.chip.chipResets;
        static_cast<void>(b.work(20));
        b.platform.pass(retry);
        static_cast<void>(b.work(20));
        b.platform.pass(retry);
        static_cast<void>(b.work(20));
        CHECK_EQ(b.chip.chipResets, resets);
        CHECK(b.chip.runsFirmware());
        CHECK(b.reply<W::Done>(a, reset(false)) != nullptr);
        CHECK_EQ(b.chip.chipResets, resets);   // the core's own reset
    }

    test("a FlashBegin that failed and could not reset the chip: its client's Reset makes it");
    {
        auto const bench
          = std::make_unique<Bench>();   // on the heap: nine benches overflow the stack under ASan
        Bench&     b = *bench;
        auto const a = b.client("flasher");
        // open() fails behind its raise, and no reset is to be had from then on
        b.chip.onClockWrite = [&b](std::uint32_t address) {
            if(address == Kvasir::Swd::Rp2350::FlashRegisters::roscDiv) {
                b.chip.neverReturns   = Routine::selectXipReadMode;
                b.chip.triggerIgnored = true;
            }
        };
        CHECK(b.refusal(a, W::FlashBegin{}) == Failure::timeout);
        CHECK(b.chip.coreHalted());
        CHECK(!(b.chip.clocks == b.chip.clocksAtReset));
        b.chip.onClockWrite   = {};
        b.chip.triggerIgnored = false;
        b.chip.neverReturns.reset();
        unsigned const resets = b.chip.chipResets;
        CHECK(b.reply<W::Done>(a, reset(false)) != nullptr);
        CHECK_EQ(b.chip.chipResets, resets + 1U);
        static_cast<void>(b.work(20));
        CHECK(b.chip.runsFirmware());
        CHECK(b.chip.clocks == b.chip.clocksAtReset);
    }
}

// ---- the review round's cases

// A sector that is not `s` whose zlib CRC-32 is s's: bits among the first 33 flipped whose CRC deltas cancel (CRC-32 is
// affine over GF(2): 33 columns of 32 bits have a dependent set).
Sector collide(Sector const& s) {
    auto const                    base = SimFlash::crcOf(s);
    std::array<std::uint64_t, 33> rows{};   // each flip's CRC delta
    std::array<std::uint64_t, 33> who{};    // which flips it combines
    for(unsigned i = 0; i != 33; ++i) {
        Sector t = s;
        t[i / 8] ^= static_cast<std::byte>(1U << (i % 8));
        rows[i] = std::uint64_t{SimFlash::crcOf(t) ^ base};
        who[i]  = std::uint64_t{1} << i;
    }
    unsigned r = 0;
    for(unsigned bit = 0; bit != 32 && r != 33; ++bit) {
        unsigned p = r;
        while(p != 33 && ((rows[p] >> bit) & 1U) == 0) { ++p; }
        if(p == 33) { continue; }
        std::swap(rows[p], rows[r]);
        std::swap(who[p], who[r]);
        for(unsigned q = 0; q != 33; ++q) {
            if(q != r && ((rows[q] >> bit) & 1U) != 0) {
                rows[q] ^= rows[r];
                who[q] ^= who[r];
            }
        }
        ++r;
    }
    for(unsigned q = 0; q != 33; ++q) {
        if(rows[q] != 0 || who[q] == 0) { continue; }
        Sector t = s;
        for(unsigned i = 0; i != 33; ++i) {
            if(((who[q] >> i) & 1U) != 0) { t[i / 8] ^= static_cast<std::byte>(1U << (i % 8)); }
        }
        return t;
    }
    return s;
}

// The last program call of the flashing started in the image's first sector: the commit came last.
bool firstProgramLast(Bench const& b) {
    for(std::size_t i = b.chip.calls.size(); i != 0; --i) {
        if(b.chip.calls[i - 1] == Routine::rangeErase) { return false; }
        if(b.chip.calls[i - 1] == Routine::rangeProgram) {
            return i - 1 < b.chip.callArgs.size() && b.chip.callArgs[i - 1][0] < sectorBytes;
        }
    }
    return false;
}

void crcCollision() {
    for(unsigned const sector : {18U, 5U}) {
        test(sector == 18U
               ? "a sector of unit 1 that differs under the image's CRC-32: the SHA-256 finds it, "
                 "the unit "
                 "written again whole, the first sector erased first and programmed last"
               : "the same in the image's lowest unit (beside the first sector)");
        auto const  bHeld = std::make_unique<Bench>();
        Bench&      b     = *bHeld;
        auto const  a     = b.client("flasher");
        Image const image = SimFlash::patterned(flashBase, 20, 41);
        Image       older = image;
        auto const  at    = flashBase + (sector * sectorBytes);
        older[at]         = collide(image.at(at));
        CHECK(older.at(at) != image.at(at));
        CHECK_EQ(SimFlash::crcOf(older.at(at)), SimFlash::crcOf(image.at(at)));
        b.preload(older);
        b.events();
        auto h = b.host(a, image);
        CHECK(h.begin() && h.plan());
        CHECK(std::ranges::all_of(h.units(), [](auto const& u) { return u.wanted == 0; }));
        CHECK(h.send() && h.syncAll() && h.verify());
        CHECK_EQ(h.counts().flash, 1U);
        auto const unitAt = at & ~(unitBytes - 1U);
        CHECK(h.lastPlanned().has_value()
              && h.lastPlanned().value_or(W::FlashPlanned{}).wanted
                   == (unitAt == flashBase ? 0xFFFEU : 0x000FU));
        CHECK(h.commit());
        auto const ended = h.end();
        CHECK(ended.has_value() && !ended->fault && b.holds(image));
        if(ended) { CHECK_EQ(ended->retries, 1U); }
        CHECK(!b.chip.eraseLog.empty() && b.chip.eraseLog.front().offset == 0U);
        CHECK(firstProgramLast(b));
        CHECK(told(b.events(), SessionChange::flashEnd, b.service.idOf(a)));
        auto again = b.host(a, image);
        CHECK(again.flash());
        auto const twice = again.end();
        CHECK(twice.has_value() && !twice->fault && twice->programmed == 0U);
    }
}

// The target cut (SimRp2350 interrupt(): the routine half done, a reset of the chip) in every write call of a flashing
// in turn: what the boot ROM finds in the flash right then is the old image, the new one, or nothing.
void powerCut() {
    for(bool const laterOnly : {false, true}) {
        test(laterOnly
               ? "the target cut in every write call of a flashing of one unit: never a half image "
                 "that boots"
               : "the target cut in every write call of a flashing: never a half image that boots");
        Image older      = SimFlash::patterned(flashBase, 40, 700);
        older[flashBase] = bootable(700);
        Image image      = SimFlash::patterned(flashBase, 40, 31);
        image[flashBase] = bootable(31);
        if(laterOnly) {
            image = older;
            for(unsigned i = 32; i != 40; ++i) {
                image[flashBase + (i * sectorBytes)] = pattern(5000 + i);
            }
        }
        unsigned writes{};
        {
            auto const bHeld = std::make_unique<Bench>();
            Bench&     b     = *bHeld;
            b.preload(older);
            auto const a = b.client("flasher");
            auto       h = b.host(a, image);
            CHECK(h.flash() && h.end().has_value() && b.holds(image));
            writes = b.writeCalls();
        }
        CHECK(writes >= 4U);
        unsigned halfBoots{};
        unsigned cuts{};
        for(unsigned k = 0; k != writes; ++k) {
            auto const bHeld         = std::make_unique<Bench>();
            Bench&     b             = *bHeld;
            b.chip.bootLooksForImage = true;
            b.preload(older);
            auto const a = b.client("flasher");
            unsigned   seen{};
            bool       cut{};
            bool       half{};
            b.chip.duringRoutine = [&](Routine r, unsigned poll) {
                if(cut || poll != 1 || (r != Routine::rangeErase && r != Routine::rangeProgram)) {
                    return;
                }
                if(seen++ != k) { return; }
                b.chip.interrupt();
                cut  = true;
                half = b.chip.flashBoots() && !b.holds(older) && !b.holds(image);
            };
            auto h = b.host(a, image);
            static_cast<void>(h.flash());
            static_cast<void>(h.end());
            if(cut) { ++cuts; }
            if(half) {
                ++halfBoots;
                std::printf("a cut in write call %u leaves a half image that boots\n", k);
            }
        }
        CHECK_EQ(cuts, writes);
        CHECK_EQ(halfBoots, 0U);
    }
}

// The commit's calls ended by the probe itself: the routine faults, or runs past its bound (the halt leaves what it
// had programmed: SimRp2350 neverReturns [assumed: hang-half]); the host ends the failed flashing with halt false (the
// target let run, Wire.hpp flashRunsAfterFailure).
void firstProgramCut() {
    for(bool const timeoutInstead : {false, true}) {
        for(unsigned call = 1; call != 4; ++call) {
            test(timeoutInstead ? "a commit call that never returns: the boot ROM finds the old "
                                  "image, the new, or none"
                                : "a commit call that faults halfway: the boot ROM finds the old "
                                  "image, the new, or none");
            auto const bHeld = std::make_unique<Bench>();
            Bench&     b     = *bHeld;
            b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
            Image older      = SimFlash::patterned(flashBase, 20, 700);
            older[flashBase] = bootable(700);
            Image image      = SimFlash::patterned(flashBase, 20, 31);
            image[flashBase] = bootable(31);
            // a second marker word in data above the block (page 8): the commit takes three calls
            for(std::size_t i = 0; i != 4; ++i) {
                image[flashBase][0x804 + i]
                  = static_cast<std::byte>(std::array<std::uint8_t, 4>{0xD3, 0xDE, 0xFF, 0xFF}[i]);
            }
            b.preload(older);
            b.chip.bootLooksForImage = true;
            auto const a             = b.client("flasher");
            auto       h             = b.host(a, image);
            CHECK(h.begin() && h.plan() && h.send() && h.syncAll() && h.verify());
            unsigned seen{};
            b.chip.duringRoutine = [&b, &seen, call, timeoutInstead](Routine r, unsigned poll) {
                if(r != Routine::rangeProgram || poll != 1
                   || b.chip.callArgs.back()[0] >= sectorBytes || ++seen != call)
                {
                    return;
                }
                if(timeoutInstead) {
                    b.chip.neverReturns = Routine::rangeProgram;
                } else {
                    b.chip.faultingRoutine = Routine::rangeProgram;
                }
            };
            static_cast<void>(h.commit());
            b.chip.duringRoutine = {};
            b.chip.faultingRoutine.reset();
            b.chip.neverReturns.reset();
            auto const cut = h.end(false);
            static_cast<void>(b.work(100));
            CHECK_EQ(seen, call);
            // the commit's call is not tried again (a half-written first sector is not programmed over): the flashing
            // fails there, the next one repairs it
            CHECK(cut.has_value() && cut->fault.has_value());
            if(cut && cut->fault) {
                CHECK(cut->fault->stage == uc_log::probe::FlashStage::program);
                CHECK_EQ(cut->fault->address, flashBase);
            }
            CHECK(!b.chip.flashBoots() || b.holds(image) || b.holds(older));
            CHECK(!b.service.flashing());
            // and the next flashing repairs it
            auto g = b.host(a, image);
            CHECK(g.flash());
            auto const ended = g.end();
            CHECK(ended.has_value() && !ended->fault && b.holds(image));
        }
    }
}

void corruptSoleSector() {
    test(
      "a unit that wants one sector, which arrives corrupt: its stage kept, FlashSync still counts "
      "the unit (the "
      "host's count of units in flight)");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 20, 51);
    Image       older = image;
    auto const  at    = flashBase + (17U * sectorBytes);
    older[at]         = pattern(9000);
    b.preload(older);
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan());
    CHECK_EQ(h.units()[1].wanted, 0x0002U);
    W::FlashData wrong{.address = at, .crc = SimFlash::crcOf(image.at(at)) ^ 1U, .data = {}};
    wrong.data.insert(wrong.data.end(), image.at(at).begin(), image.at(at).end());
    CHECK(b.refusal(a, wrong) == Failure::corrupt);
    static_cast<void>(b.work(10'000));   // the first sector's erase over
    auto const* const synced = b.reply<W::FlashSynced>(a, W::FlashSync{});
    CHECK(synced != nullptr && synced->pending == 1U);
    CHECK(h.send() && h.syncAll() && h.verify() && h.commit());
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault && b.holds(image));
}

void ranWhenStartFailed() {
    test(
      "the first erase's start told failed after its DHCSR write took effect (the line gone behind "
      "the write): counted "
      "as run, the others told flashFailed, never flashEnd");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    auto const  o     = b.client("other");
    Image const image = SimFlash::patterned(flashBase, 20, 61);
    b.preload(SimFlash::patterned(flashBase, 20, 62));
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan());
    unsigned gone{};
    b.chip.core.onRun = [&b, &gone, then = b.chip.core.onRun] {
        if(then) { then(); }
        if(gone == 0U && b.chip.routineRunning() && !b.chip.calls.empty()
           && b.chip.calls.back() == Routine::rangeErase)
        {
            b.platform.target.absent
              = true;   // CTRL/STAT behind the write unanswered (Dap.hpp settle)
            ++gone;
        }
    };
    b.events();
    static_cast<void>(h.send());
    b.platform.target.absent = false;
    auto const ended         = h.end(true);
    CHECK_EQ(gone, 1U);
    CHECK(ended.has_value() && ended->fault.has_value());
    auto const events = b.events();
    CHECK(told(events, SessionChange::flashFailed, b.service.idOf(a)));
    CHECK(!told(events, SessionChange::flashEnd, b.service.idOf(a)));
    static_cast<void>(o);
}

void staleFault() {
    test(
      "a mismatch on the raised clock and the writer's open() behind it failing: the fault names "
      "the verify and its "
      "unit, not an earlier stage");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 40, 71);
    auto        h     = b.host(a, image);
    CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
    CHECK(h.begun().has_value()
          && h.begun().value_or(W::FlashBegun{}).rung != uc_log::probe::FlashRung::asFound);
    b.chip.flash[unitBytes + 17U] ^= 0x01U;   // unit 1 not what was programmed, in every read mode
    bool lost{};
    b.chip.duringRoutine = [&b, &lost](Routine r, unsigned poll) {
        if(r == Routine::exitXip && poll == 1 && !lost) {
            lost                       = true;
            b.platform.target.loseCall = 1;
        }
    };
    CHECK(h.verifyOnce(flashBase, 0xFFFE));
    CHECK(!h.verifyOnce(flashBase + unitBytes, 0xFFFF));
    CHECK(h.refused() == Failure::flash);
    static_cast<void>(b.work(100));
    b.chip.duringRoutine = {};
    CHECK(lost);
    auto const ended = h.end(true);
    CHECK(ended.has_value() && ended->fault.has_value());
    if(ended && ended->fault) {
        CHECK(ended->fault->stage == uc_log::probe::FlashStage::verify);
        CHECK_EQ(ended->fault->address, flashBase + unitBytes);
    }
}

void modeAfterMismatch() {
    test(
      "a mismatch the re-read confirms, on the raised clock: the rest of the flashing on the "
      "clocks as found, its read "
      "mode climbed again (not 03h)");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 40, 81);
    auto        h     = b.host(a, image);
    CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
    b.chip.programmedWrong = unitBytes + 17U;
    b.chip.flash[unitBytes + 17U] ^= 0x01U;
    CHECK(h.verifyOnce(flashBase, 0xFFFE));
    CHECK(!h.verifyOnce(flashBase + unitBytes, 0xFFFF));
    b.chip.programmedWrong.reset();
    b.chip.calls.clear();
    b.chip.callArgs.clear();
    CHECK(h.verify() && h.commit());
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault && b.holds(image));
    if(ended) {
        CHECK(!ended->readFellBack);
        CHECK(ended->rung == uc_log::probe::FlashRung::asFound);
    }
    std::optional<std::uint32_t> mode{};
    for(std::size_t i = 0; i != b.chip.calls.size(); ++i) {
        if(b.chip.calls[i] == Routine::selectXipReadMode) { mode = b.chip.callArgs[i][0]; }
    }
    CHECK(mode.has_value() && mode != 0U);
}

void failedLetRun() {
    test(
      "a failed flashing whose closing reset let core 0 run: the others told flashFailed, then "
      "resetEnd (a reader "
      "held by the failure takes the target up again)");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    auto const  o     = b.client("other");
    Image const image = SimFlash::patterned(flashBase, 20, 91);
    b.events();
    auto h            = b.host(a, image);
    b.chip.deafSector = unitBytes + sectorBytes;
    CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
    CHECK(!h.verify());
    b.chip.deafSector.reset();
    auto const ended = h.end(false);
    CHECK(ended.has_value() && ended->fault.has_value());
    auto const              events = b.events();
    auto const              id     = b.service.idOf(a);
    std::optional<unsigned> failedAt{};
    std::optional<unsigned> resetAt{};
    for(unsigned i = 0; i != events.size(); ++i) {
        auto const* const e = std::get_if<W::SessionEvent>(&events[i].body);
        if(e == nullptr || e->session != id) { continue; }
        if(e->what == SessionChange::flashFailed) { failedAt = i; }
        if(e->what == SessionChange::resetEnd) { resetAt = i; }
    }
    CHECK(failedAt.has_value() && resetAt.has_value() && failedAt < resetAt);
    CHECK(!b.chip.coreHalted());

    test("the same flashing ended with halt: flashFailed alone, the core held");
    auto const cHeld = std::make_unique<Bench>();
    Bench&     c     = *cHeld;
    auto const d     = c.client("flasher");
    c.events();
    auto g            = c.host(d, image);
    c.chip.deafSector = unitBytes + sectorBytes;
    CHECK(g.begin() && g.plan() && g.send() && g.syncAll());
    CHECK(!g.verify());
    c.chip.deafSector.reset();
    CHECK(g.end(true).has_value());
    auto const held = c.events();
    CHECK(told(held, SessionChange::flashFailed, c.service.idOf(d)));
    CHECK(!told(held, SessionChange::resetEnd, c.service.idOf(d)));
    static_cast<void>(o);
}

void silentOwner() {
    test(
      "a flashing client that stays connected and sends nothing: after silenceOfPatiences times "
      "its patience the "
      "flashing is ended as for one that left, the target let run, the others told");
    static_assert(Flash::silenceOfPatiences == 2U);
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    auto const  o     = b.client("other");
    Image const image = SimFlash::patterned(flashBase, 20, 95);
    b.preload(SimFlash::patterned(flashBase, 20, 96));
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan() && h.send());
    auto const patience = h.begun().value_or(W::FlashBegun{}).patience;
    static_cast<void>(b.work(10'000));
    b.events();
    b.platform.pass(std::chrono::duration_cast<std::chrono::microseconds>(patience));
    static_cast<void>(b.work(100));
    CHECK(b.service.flashing());   // one patience: still the client's
    b.platform.pass(std::chrono::duration_cast<std::chrono::microseconds>(patience));
    b.platform.pass(std::chrono::milliseconds{1});
    static_cast<void>(b.work(10'000));
    CHECK(!b.service.flashing());
    CHECK(told(b.events(), SessionChange::flashFailed, b.service.idOf(a)));
    CHECK(b.reply<CoreState>(o, W::CoreStatus{}) != nullptr);   // the target the others' again
    CHECK(b.refusal(a, W::FlashSync{}) == Failure::badRequest);
}

// The image's unit 2 (of 3) told not what was programmed (a byte of it flipped behind the probe's back) after units 0
// and 1 were verified: unit 2 planned again and rewritten, the units verified before it hashed again by the engine
// against the sums it keeps (Flasher::startReverify). `armed`: what the next flush (the select and flush behind the
// rewrite's last program) does to the chip; `select`: what a select of the read mode does to it.
struct Reverified {
    bool                         verified{};
    std::optional<W::FlashEnded> ended{};
    unsigned                     busyAfterRewrite{};
};

Reverified reverifyCase(std::function<void(Bench&)> const& armed,
                        std::function<void(Bench&)> const& select,
                        bool                               unit1InParts = false) {
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 48, 131);
    b.preload(SimFlash::patterned(flashBase, 48, 132));
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
    CHECK(h.verifyOnce(flashBase, 0xFFFE));
    if(unit1InParts) {
        CHECK(h.verifyOnce(flashBase + unitBytes, 0x00FF)
              && h.verifyOnce(flashBase + unitBytes, 0xFF00));
    } else {
        CHECK(h.verifyOnce(flashBase + unitBytes, 0xFFFF));
    }
    b.chip.flash[(2U * unitBytes) + 17U] ^= 0x01U;
    bool rewritten{};
    bool fired{};
    b.chip.duringRoutine = [&](Routine r, unsigned poll) {
        if(poll != 1) { return; }
        if(r == Routine::rangeProgram && b.chip.callArgs.back()[0] >= 2U * unitBytes) {
            rewritten = true;
        }
        if(r == Routine::flushCache && rewritten && !fired) {
            fired = true;
            armed(b);
        } else if(r == Routine::selectXipReadMode && fired) {
            select(b);
        }
    };
    auto const busy = h.counts().busy;
    Reverified out{};
    out.verified         = h.verifyAgain(flashBase + (2U * unitBytes), 0xFFFF);
    out.busyAfterRewrite = h.counts().busy - busy;
    b.chip.duringRoutine = {};
    b.chip.shaDreqNever  = false;
    if(out.verified && unit1InParts) { out.verified = h.verify(); }
    if(out.verified) { out.verified = h.commit(); }
    out.ended = h.end(true);
    CHECK(fired);
    if(out.verified) { CHECK(b.holds(image)); }
    return out;
}

void reverifyHash() {
    test(
      "a hash of the engine's own re-verify that fails once: tried again behind a select of the "
      "read mode");
    {
        auto const r = reverifyCase([](Bench& b) { b.chip.shaDreqNever = true; },
                                    [](Bench& b) { b.chip.shaDreqNever = false; });
        CHECK(r.verified && r.ended.has_value() && !r.ended->fault);
        CHECK_EQ(r.busyAfterRewrite, 0U);   // FlashSync said 0 only once the re-verify was done
    }
    test(
      "a hash of the re-verify that keeps failing: the flashing fails (verify), it does not try "
      "for ever");
    {
        auto const r = reverifyCase([](Bench& b) { b.chip.shaDreqNever = true; }, [](Bench&) {});
        CHECK(!r.verified && r.ended.has_value() && r.ended->fault.has_value());
        if(r.ended && r.ended->fault) {
            CHECK(r.ended->fault->stage == uc_log::probe::FlashStage::verify);
            CHECK_EQ(r.ended->fault->address, flashBase);   // unit 0's own re-verify
        }
    }
    test(
      "a unit verified in two parts keeps no sum of the unit: no re-verify of it against a part's "
      "sum");
    {
        auto const r = reverifyCase([](Bench&) {}, [](Bench&) {}, true);
        CHECK(r.verified && r.ended.has_value() && !r.ended->fault);
    }
}

void reopenChecksStages() {
    test(
      "an erase that faults, a stage changed in the target's RAM behind it: the reopen finds it, "
      "the flashing "
      "fails (staged) instead of programming it");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 48, 141);
    b.preload(SimFlash::patterned(flashBase, 48, 142));
    auto     h = b.host(a, image);
    unsigned flipped{};
    b.chip.duringRoutine = [&](Routine r, unsigned poll) {
        if(r != Routine::rangeErase || poll != 1 || flipped != 0
           || b.chip.callArgs.back()[0] < 2U * unitBytes)
        {
            return;
        }
        b.chip.faultingRoutine = Routine::rangeErase;
        for(unsigned slot = 0; slot != Kvasir::Swd::Rp2350::FlashRam::stagesMost; ++slot) {
            for(unsigned n = 0; n != 16U; ++n) {
                auto const at = Kvasir::Swd::Rp2350::FlashRam::stage(slot) + (n * sectorBytes)
                              - SimChip::sramBase;
                if(at < b.chip.sram.size()) {
                    b.chip.sram[at] ^= 0x01U;
                    ++flipped;
                }
            }
        }
    };
    CHECK(h.begin() && h.plan());
    static_cast<void>(h.send() && h.syncAll());
    b.chip.duringRoutine = {};
    b.chip.faultingRoutine.reset();
    auto const ended = h.end(true);
    CHECK(flipped != 0U);
    CHECK(ended.has_value() && ended->fault.has_value());
    if(ended && ended->fault) { CHECK(ended->fault->stage == uc_log::probe::FlashStage::staged); }
}

void unitProgramCut() {
    test(
      "a unit's program that faults halfway: the unit erased again before it is programmed again");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 48, 151);
    b.preload(SimFlash::patterned(flashBase, 48, 152));
    auto h               = b.host(a, image);
    bool once            = false;
    b.chip.duringRoutine = [&](Routine r, unsigned poll) {
        if(r == Routine::rangeProgram && poll == 1 && !once
           && b.chip.callArgs.back()[0] >= unitBytes)
        {
            once                   = true;
            b.chip.faultingRoutine = Routine::rangeProgram;
        } else if(once && r != Routine::rangeProgram) {
            b.chip.faultingRoutine.reset();
        }
    };
    CHECK(h.flash());
    b.chip.duringRoutine = {};
    auto const ended     = h.end();
    CHECK(once);
    CHECK(ended.has_value() && !ended->fault && b.holds(image));
    if(ended) { CHECK_EQ(ended->retries, 1U); }
    CHECK_EQ(b.chip.pagesOverUnerased, 0U);
}

void firstStagedEarly() {
    test(
      "the first sector sent early, then a mismatch on the raised clock: the reopen forgets its "
      "stage, the host "
      "sends it again, nothing programmed from a stage that is gone");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 40, 161);
    b.preload(SimFlash::patterned(flashBase, 40, 162));
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
    CHECK(h.sendData(flashBase));
    b.chip.flash[unitBytes + 17U] ^= 0x01U;
    CHECK(h.verify() && h.commit());
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault && b.holds(image));
}

void plannedTwice() {
    test("units planned twice before the first FlashData: counted once in FlashEnded::sectors");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 20, 171);
    auto        h     = b.host(a, image);
    CHECK(h.begin() && h.plan() && h.plan());
    CHECK(h.send() && h.syncAll() && h.verify() && h.commit());
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault && b.holds(image));
    if(ended) { CHECK_EQ(ended->sectors, 20U); }
}

void untouchedEnd() {
    test(
      "a flashing ended right after its plan, nothing written: no fault (not 'unverified'), "
      "flashEnd told");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 20, 181);
    b.preload(SimFlash::patterned(flashBase, 20, 182));
    b.events();
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan());
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault);
    CHECK(told(b.events(), SessionChange::flashEnd, b.service.idOf(a)));
}

void erasedCounts() {
    test(
      "two adjacent sectors that differ: one 20h call of two sectors, FlashEnded::erasedSectors 3 "
      "(and the first)");
    auto const  bHeld                      = std::make_unique<Bench>();
    Bench&      b                          = *bHeld;
    auto const  a                          = b.client("flasher");
    Image const image                      = SimFlash::patterned(flashBase, 20, 191);
    Image       older                      = image;
    older[flashBase + (17U * sectorBytes)] = pattern(9101);
    older[flashBase + (18U * sectorBytes)] = pattern(9102);
    b.preload(older);
    auto h = b.host(a, image);
    CHECK(h.flash());
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault && b.holds(image));
    if(ended) {
        CHECK_EQ(ended->erasedSectors, 3U);
        CHECK_EQ(ended->programmed, 3U);
    }
}

void controlFlags() {
    test(
      "a unit of one sector repeated that is not one byte over and over proves the flash was read "
      "(control)");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        Image      image{};
        Sector     zero{};
        for(unsigned s = 0; s != 16U; ++s) { image[flashBase + (s * sectorBytes)] = zero; }
        for(unsigned s = 16; s != 32U; ++s) { image[flashBase + (s * sectorBytes)] = pattern(77); }
        auto h = b.host(a, image);
        CHECK(h.flash());
        auto const ended = h.end();
        CHECK(ended.has_value() && !ended->fault && b.holds(image));
        if(ended) { CHECK(ended->control); }
    }
    test("an image of one sector that is not constant: its own verify is the control");
    {
        auto const bHeld = std::make_unique<Bench>();
        Bench&     b     = *bHeld;
        auto const a     = b.client("flasher");
        Image      image{};
        image[flashBase] = pattern(78);
        auto h           = b.host(a, image);
        CHECK(h.flash());
        auto const ended = h.end();
        CHECK(ended.has_value() && !ended->fault && b.holds(image));
        if(ended) { CHECK(ended->control); }
    }
}

void patienceOfBoth() {
    test(
      "FlashBegun::patience covers the longest call: a whole unit's program (2.70 s on the "
      "W25Q32JV) beyond a "
      "D8h's 2.5 s, and a request's deadline");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    auto const a = b.client("flasher");
    auto       h = b.host(a, SimFlash::patterned(flashBase, 16, 201));
    CHECK(h.begin());
    auto const patience = h.begun().value_or(W::FlashBegun{}).patience;
    CHECK(patience > std::chrono::milliseconds{2500 + 5000});
    CHECK(patience < std::chrono::milliseconds{2800 + 5000});
    static_cast<void>(h.end());
}

void dataWhileProgramming() {
    test(
      "a sector of a unit whose program runs (between its program calls) refused: its stage is the "
      "ROM's to read");
    auto const  bHeld                      = std::make_unique<Bench>();
    Bench&      b                          = *bHeld;
    auto const  a                          = b.client("flasher");
    Image const image                      = SimFlash::patterned(flashBase, 32, 211);
    Image       older                      = image;
    older[flashBase + (16U * sectorBytes)] = pattern(9201);
    older[flashBase + (31U * sectorBytes)] = pattern(9202);
    b.preload(older);
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan());
    CHECK_EQ(h.units()[1].wanted, 0x8001U);
    CHECK(h.send());
    unsigned programs{};
    for(unsigned turns = 0; turns != 100'000U && programs == 0U; ++turns) {
        static_cast<void>(b.turn());
        if(!b.chip.routineRunning()) {
            programs
              = static_cast<unsigned>(std::ranges::count_if(b.chip.callArgs, [](auto const& args) {
                    return args[0] >= unitBytes && args[0] < 2U * unitBytes;
                }));
            // calls of unit 1: its two erases, then its programs
            programs = programs > 2U ? programs - 2U : 0U;
        }
    }
    CHECK_EQ(programs, 1U);
    auto const   at    = flashBase + (31U * sectorBytes);
    Sector const wrong = pattern(9203);
    W::FlashData late{.address = at, .crc = SimFlash::crcOf(wrong), .data = {}};
    late.data.insert(late.data.end(), wrong.begin(), wrong.end());
    CHECK(b.refusal(a, late) == Failure::badRequest);
    CHECK(h.syncAll() && h.verify() && h.commit());
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault && b.holds(image));
}

void storedAgain() {
    test(
      "a stored sector sent again and arriving corrupt is not stored any more: its unit waits for "
      "it");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 40, 221);
    b.preload(SimFlash::patterned(flashBase, 40, 222));
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan());
    auto const at = flashBase + (31U * sectorBytes);
    CHECK(h.sendData(at));
    Sector const wrong = pattern(9301);
    W::FlashData bad{.address = at, .crc = SimFlash::crcOf(image.at(at)), .data = {}};
    bad.data.insert(bad.data.end(), wrong.begin(), wrong.end());
    CHECK(b.refusal(a, bad) == Failure::corrupt);
    CHECK(h.send() && h.syncAll() && h.verify() && h.commit());
    CHECK_EQ(h.counts().flash, 0U);
    auto const ended = h.end();
    CHECK(ended.has_value() && !ended->fault && b.holds(image));
}

void hashRetried() {
    test(
      "a plan whose CRC never ends once (the DMA stuck): planned again behind a select of the read "
      "mode");
    {
        auto const  bHeld = std::make_unique<Bench>();
        Bench&      b     = *bHeld;
        auto const  a     = b.client("flasher");
        Image const image = SimFlash::patterned(flashBase, 20, 231);
        b.preload(SimFlash::patterned(flashBase, 20, 232));
        auto h = b.host(a, image);
        CHECK(h.begin()
              && h.planOf(flashBase, 0xFFFF).has_value());   // the read ladder climbed on it
        b.chip.dmaNeverEnds  = true;
        b.chip.duringRoutine = [&b](Routine r, unsigned) {
            if(r == Routine::selectXipReadMode) { b.chip.dmaNeverEnds = false; }
        };
        CHECK(h.plan());
        b.chip.duringRoutine = {};
        CHECK(!b.chip.dmaNeverEnds);
        CHECK(h.send() && h.syncAll() && h.verify() && h.commit());
        auto const ended = h.end();
        CHECK(ended.has_value() && !ended->fault && b.holds(image));
    }
    test("a verify whose SHA-256 fails once: hashed again behind a select of the read mode");
    {
        auto const  bHeld = std::make_unique<Bench>();
        Bench&      b     = *bHeld;
        auto const  a     = b.client("flasher");
        Image const image = SimFlash::patterned(flashBase, 20, 241);
        auto        h     = b.host(a, image);
        CHECK(h.begin() && h.plan() && h.send() && h.syncAll());
        b.chip.shaDreqNever  = true;
        b.chip.duringRoutine = [&b](Routine r, unsigned) {
            if(r == Routine::selectXipReadMode) { b.chip.shaDreqNever = false; }
        };
        CHECK(h.verify());
        b.chip.duringRoutine = {};
        CHECK(!b.chip.shaDreqNever);
        CHECK(h.commit());
        auto const ended = h.end();
        CHECK(ended.has_value() && !ended->fault && b.holds(image));
    }
}

// Design 2.5: a staged unit's program goes before the next unit's erase, so the stages empty while the chip works
// (an erase preferred would erase every planned unit first and hold every stage to the end).
void programBeforeNextErase() {
    test(
      "a unit whose stage is full and whose erase ended is programmed before the next unit is "
      "erased");
    auto const bHeld = std::make_unique<Bench>();
    Bench&     b     = *bHeld;
    auto const a     = b.client("flasher");
    // unit 0: two sectors differ (a short 20h, its stage full long before it ends); unit 1: every sector
    Image const image = SimFlash::patterned(flashBase, 32, 261);
    Image       older = SimFlash::patterned(flashBase, 32, 262);
    for(std::uint32_t s = 2; s != SimFlash::unitSectors; ++s) {
        older[flashBase + (s * sectorBytes)] = image.at(flashBase + (s * sectorBytes));
    }
    b.preload(older);
    auto h = b.host(a, image);
    CHECK(h.begin());
    CHECK(h.planOf(flashBase, 0xFFFF).has_value()
          && h.planOf(flashBase + unitBytes, 0xFFFF).has_value());
    CHECK(h.sendUnit(flashBase, 0x0002));   // unit 0's other sector (the first is the commit's)
    auto const inUnit = [](std::uint32_t offset, std::uint32_t unit) {
        return offset >= unit * unitBytes && offset < (unit + 1U) * unitBytes;
    };
    std::optional<std::size_t> program0{};
    std::optional<std::size_t> erase1{};
    for(unsigned i = 0; i != 400U && !(program0 && erase1); ++i) {
        static_cast<void>(b.reply<W::FlashSynced>(a, W::FlashSync{}));
        for(std::size_t c = 0; c != b.chip.calls.size(); ++c) {
            auto const offset = b.chip.callArgs[c][0];
            if(!program0 && b.chip.calls[c] == Routine::rangeProgram && inUnit(offset, 0)) {
                program0 = c;
            }
            if(!erase1 && b.chip.calls[c] == Routine::rangeErase && inUnit(offset, 1)) {
                erase1 = c;
            }
        }
    }
    CHECK(program0.has_value());
    CHECK(!erase1 || (program0 && *program0 < *erase1));
    static_cast<void>(h.end(true));
}

void syncTellsFault() {
    test(
      "a program that faults twice inside a FlashSync's steps: that FlashSync is refused, none "
      "says 0 pending");
    auto const  bHeld = std::make_unique<Bench>();
    Bench&      b     = *bHeld;
    auto const  a     = b.client("flasher");
    Image const image = SimFlash::patterned(flashBase, 20, 251);
    b.preload(SimFlash::patterned(flashBase, 20, 252));
    auto h = b.host(a, image);
    CHECK(h.begin() && h.plan() && h.send());
    b.chip.faultingRoutine = Routine::rangeProgram;
    bool zero{};
    bool refused{};
    // the refusal comes from the FlashSync whose steps found the fault (it worked a while), not from the next one
    // that a FlashSync answered behind the fault left to tell it (refused at once, no step made)
    bool refusedWhileWorking{};
    for(unsigned i = 0; i != 10'000U && !refused; ++i) {
        auto const        from   = b.platform.now();
        auto const* const synced = b.reply<W::FlashSynced>(a, W::FlashSync{});
        if(synced == nullptr) {
            refused             = true;
            refusedWhileWorking = b.platform.now() - from >= std::chrono::microseconds{100};
        } else if(synced->pending == 0U) {
            zero = true;
            break;
        }
    }
    b.chip.faultingRoutine.reset();
    CHECK(refused && !zero);
    CHECK(refusedWhileWorking);
    static_cast<void>(h.end(true));
}

}   // namespace

int main() {
    plan();
    unchanged();
    oneSectorOfMany();
    stagedWhileBusy();
    corruptOnce();
    verifyReplan();
    neverReturns();
    eraseRunCapped();
    noHandlerWaits();
    loopGoesOn();
    firstAndEnd();
    wrongTimes();
    inBetween();
    commitAlways();
    cutNeverBoots();
    ownerLeavesMidWrite();
    leaveWaits();
    constantContent();
    budgetGuard();
    stuckWhileFlashing();
    resetOwed();
    leftBehind();
    wholeFlashing();
    everyState();
    exclusive();
    lineEndsFlashing();
    lineNotWiredEndsFlashing();
    lineCutsHead();
    unknownResetKindWhileFlashing();
    forcedOffBeforeCoreReset();
    beginFromVector();
    paused();
    profileEnded();
    ownerLeaves();
    ownerLeavesHeld();
    failures();
    costs();
    portRelaxed();
    bootKeepsClock();
    linkAfter();
    withoutChipResetClose();
    sectorCosts();
    portsAgain();
    crcCollision();
    powerCut();
    firstProgramCut();
    corruptSoleSector();
    ranWhenStartFailed();
    staleFault();
    modeAfterMismatch();
    failedLetRun();
    silentOwner();
    reverifyHash();
    reopenChecksStages();
    unitProgramCut();
    firstStagedEarly();
    plannedTwice();
    untouchedEnd();
    erasedCounts();
    controlFlags();
    patienceOfBoth();
    dataWhileProgramming();
    storedAgain();
    hashRetried();
    syncTellsFault();
    programBeforeNextErase();
    return Kvasir::Test::report();
}
