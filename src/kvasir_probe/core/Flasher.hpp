#pragma once
// One flashing of the target (the wire's FlashBegin to FlashEnd, uc_log/probe/Wire.hpp): whose it is, what the image's
// units need, and the chip's work, stepped - on top of kvasir_devices' RP2350 flash writer (Kvasir::Swd::Rp2350::
// FlashWriter: open, the plan of a unit, stages, erase and program calls started and polled, the SHA-256 of the flash,
// the closing chip reset) and its pure functions (Rp2350FlashPlan.hpp). No hardware here, and nothing of the other
// clients: the Service keeps the rest of the probe off the target while a flashing runs and tells the others
// (Service.hpp), this class only flashes.
//
// The engine. A flashing has three phases (Wire.hpp FlashBegin):
//   - planning: every FlashPlan hashes its unit in the flash, proves blank neighbours and decides the erase kinds
//     (FlashWriter::planUnit), and changes nothing. The plan table holds what it decided, one entry a 64 KiB unit of
//     the chip's window; the image's lowest unit keeps its CRCs as well (a unit planned again names the image's first
//     sector, which its host leaves out of a later FlashPlan's `present`).
//   - writing: the first FlashData (or FlashVerify) ends the planning. If anything is wanted, the image's first sector
//     is wanted too and its erase is the flashing's first chip call (commit order); it is programmed last. The sectors
//     go into stages in the target's RAM (FlashWriter::slots(), a 64 KiB stage a unit) while the chip erases and
//     programs other units; a unit's program starts once all its wanted sectors are staged.
//   - verifying: the target's SHA-256 of every unit (the first sector left out) against the host's sum, then the first
//     sector programmed, then its own sum. The hosts' sums are kept in the target's RAM (sumsAt): a unit verified
//     before a later write is verified again from there.
//
// step() does one thing and never waits for the chip: a call in flight is polled once (one read of DHCSR), else the
// next call is started - a unit erased and fully staged: its program; else the next unit to erase, in address order
// (the first sector's unit is the lowest); once every unit is written: the flash made readable, sums the engine owes
// itself (a unit verified before a later write), and the first sector's program. The Service calls it every turn of
// its loop while a flashing runs, at the start and end of every flash request, and between the 1 KiB chunks of a
// stage write. One call of the chip is in flight at most.
//
// Time. Each entry (a request, a step of the loop) gives the writer requestTime as its deadline (FlashWriter::endBy):
// no wait goes on past it and no step of the writer starts behind it. No request waits for an erase or a program: the
// longest are FlashBegin's open() and an open() made again inside a step (the chip reset, its boot path, the part
// ready, the clock measured: longestStep), then FlashSync's flashSyncMost of polls, a plan's and a verify's hashes.
// rp2350/Platform.hpp holds longestStep and what follows it against the probe's watchdog at the wire's slowest clock;
// the Service feeds it between requests and between the steps of a flashing that ends by itself.
//
// Failures, each ending by itself (FLASH design 2.7): a stage whose CRC in the target's RAM differs is written once
// more, then refused `corrupt` (the host sends it again); a unit whose SHA-256 differs was read again in the base mode
// by the writer before it is refused `flash` (the host plans it again: its FlashPlan is taken once more); a call that
// does not return within its bound is halted, the writer opened again (its chip reset, one clock rung lower), the
// stages checked against their CRCs and the unit's work begun again - once a flashing, the second time a fault; a hash
// that fails (the DMA's or the SHA-256 block's error) is tried again behind a select of the read mode - once, then a
// fault. A fault ends the chip's work: every flash request but FlashEnd is refused with its error, FlashEnd ends the
// flashing and names it.
//
// The end. FlashEnd, its owner gone, the probe's restart: no new call is started, a call in flight is let finish (each
// has its bound), then the writer's chip reset closes (step 1): core 0 held at its reset vector (FlashEnd::halt) or let
// go. The others are told flashEnd where the flash holds what it held before (nothing erased or programmed) or the
// whole image verified (every unit and the first sector), flashFailed else.
//
// The debug wire. The chip's reset in the writer's open() and the boot ROM's slow flash behind it make the debug port
// put idle cycles behind every access and halve the wire's clock (Dap.hpp): the writer says when the reset is over
// (FlashWriter's Hooks::settled) and when a routine returned (Hooks::returned), and the Service's hooks take the idle
// cycles away again and put the wire's clock back (Service.hpp).
#include "kvasir_probe/core/Wire.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <kvasir/Swd/CortexM.hpp>
#include <kvasir/Swd/Dap.hpp>
#include <kvasir/Swd/targets/Rp2350Flash.hpp>
#include <kvasir/Swd/targets/Rp2350FlashPlan.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <utility>

namespace KvasirProbe {

/// What the wire says for an error of the debug port layer or the flash writer.
constexpr Failure failureOf(Kvasir::Swd::Error error) {
    using Kvasir::Swd::Error;
    switch(error) {
    case Error::noAnswer:    return Failure::noAnswer;
    case Error::unsupported: return Failure::unsupported;
    case Error::noPower:     return Failure::noPower;
    case Error::wait:
    case Error::busy:        return Failure::wait;
    case Error::accessFault: return Failure::accessFault;
    case Error::parity:      return Failure::parity;
    case Error::protocol:    return Failure::protocol;
    case Error::phy:         return Failure::probe;
    case Error::timeout:     return Failure::timeout;

    case Error::flashMismatch: return Failure::flash;
    case Error::badArgument:   return Failure::badRequest;
    }
    return Failure::probe;
}

/// `Cpu`: Kvasir::Swd::CortexM on core 0's memory access port - the boot ROM's routines run on core 0 (the writer
/// forces core 1 off and resets the chip). `Clock`: the probe's, `clock.now()` its time (the Service's platform).
/// `Hooks`: the writer's (Rp2350Flash.hpp), for the debug wire.
template<typename Cpu, typename Clock, typename Hooks = Kvasir::Swd::Rp2350::NoFlashHooks>
class Flasher {
public:
    using Writer    = Kvasir::Swd::Rp2350::FlashWriter<Cpu, Clock, Hooks>;
    using Bound     = typename Writer::Bound;
    using Error     = Kvasir::Swd::Error;
    using Mask      = Kvasir::Swd::Rp2350::FlashPlan::Mask;
    using UnitPlan  = Kvasir::Swd::Rp2350::FlashPlan::UnitPlan;
    using Erase     = Kvasir::Swd::Rp2350::FlashPlan::Erase;
    using Time      = typename Writer::Time;
    using Sha256Sum = typename Writer::Sha256Sum;
    template<typename T>
    using Outcome = std::expected<T, Failure>;

    /// What the writer does of its fast path (Rp2350Flash.hpp, FlashTuning): each switch is one experiment on a chip.
    static constexpr Kvasir::Swd::Rp2350::FlashTuning tuning{};

    /// The deadline of one entry (a request, a step): no wait of the writer goes on past it. An open() - FlashBegin's,
    /// or one made again inside a step behind a call that did not return - fits it with its waits at their bounds: the
    /// reset and its boot path, and the closing reset of a failure in front of it (2 vectorTime), the routines around
    /// it (9 shortCallTime), the flash part waited ready (readyTime) and the clock measured before and behind its raise
    /// (2 measureTime) = 4.5 s.
    static constexpr Bound requestTime{5000};
    static_assert(requestTime >= (2 * Writer::vectorTime) + (9 * Writer::shortCallTime)
                                   + Writer::readyTime + (2 * Writer::measureTime));

    /// The longest a flash request or a step keeps the probe's core, by the writer's deadline: no step waits for an
    /// erase or a program (their calls run while the probe serves), the open() above is the longest. What follows a
    /// step that ran into the deadline is stepTransfers() and, behind it, the closing reset (closeTime,
    /// endTransfers()): rp2350/Platform.hpp holds the sum against the watchdog.
    static constexpr Bound longestStep{requestTime};

    /// A flashing whose client sends no request for this many times FlashBegun::patience (the longest its host waits
    /// for progress before it gives up) is ended as if the client had gone (silent(): a host that hangs, or a peer
    /// that keeps the connection but no longer reads, would hold the target halted with its first sector erased).
    static constexpr unsigned silenceOfPatiences{2};

    /// The time of a closing reset that has a deadline of its own - behind a FlashBegin that failed, on top of
    /// requestTime, and of one that was owed (makeReset): the chip must not be left on a raised clock because the
    /// request's time was spent. Writer::close: the reset with the core held at its vector (catchTime), and
    /// closePrepare for the accesses in front of it (the halt, the vector disarmed, the reset prepared).
    static constexpr Bound closePrepare{200};
    static constexpr Bound closeTime{Writer::catchTime + closePrepare};

    /// SWD transfers of one access to one word through the memory access port at most, without the debug port's
    /// repeats of a WAIT or a damaged word: SELECT (1), CSW read and written after the port was forgotten (2 + 2: a
    /// read is the access and RDBUFF, a write the access and CTRL/STAT; Dap.hpp readAp, writeAp), TAR (2), DRW (2).
    static constexpr std::uint32_t accessTransfers{9};

    /// Transfers of the longest step the writer may have begun when the deadline passes: a routine's call - eight
    /// registers set and two read (Call.hpp: R0-R3, LR, MSP, XPSR, PC; then PC and R0), each the selector,
    /// CortexM::registerPolls polls of S_REGRDY and DCRDR -, the core let go, a poll of its wait after the deadline.
    /// The other steps are shorter: the ROM's table (8192 words at most, in runs of 256 behind a TAR and CSW each), a
    /// chunk of a stage (256 words), a hash's trigger and its polls.
    static constexpr std::uint32_t stepTransfers() {
        constexpr std::uint32_t registerAccesses = Cpu::registerPolls + 2U;
        constexpr std::uint32_t call             = (10U * registerAccesses) + 3U;
        constexpr std::uint32_t romWalk          = 8192U + (accessTransfers * (8192U / 256U));
        static_assert(romWalk < call * accessTransfers);
        return call * accessTransfers;
    }

    /// Transfers of what follows a request that ran into its deadline, at most, besides the polls closeTime bounds:
    /// close() halts the core (CortexM::haltPolls), disarms the vector (2), starts the watchdog's tick where it stands
    /// (5: two reads, three writes), prepares the reset (5 and Writer::resetDonePolls), triggers it once (7, a poll
    /// behind the wait's end and the catch's restore: 16), reads the core's state where it was not held (1), puts back
    /// PSM WDSEL and POWMAN WDSEL (2) and lets the core go (1).
    static constexpr std::uint32_t endTransfers() {
        return accessTransfers
             * (1U + Cpu::haltPolls + 2U + 5U + 5U + Writer::resetDonePolls + 1U + 23U + 1U + 2U
                + 1U);
    }

    // ---- two choices both ends of the protocol share, one constant each in uc_log's Wire.hpp:
    // flashFirstSectorAlways (a flashing that finds nothing to write erases nothing; read by wantFirst) and
    // flashRunsAfterFailure (a flashing that fails or is given up lets the target run behind its closing reset).
    static constexpr bool runAfterFailure = uc_log::probe::flashRunsAfterFailure;

    /// Units of the chip's window the plan table holds: one entry a 64 KiB block of the 16 MiB a part can have.
    static constexpr std::size_t unitsMost
      = Kvasir::Swd::Rp2350::FlashMap::windowBytes / Kvasir::Swd::Rp2350::FlashPlan::unitBytes;
    static constexpr std::uint32_t sectorBytes = Kvasir::Swd::Rp2350::FlashPlan::sectorBytes;
    static constexpr std::uint32_t unitBytes   = Kvasir::Swd::Rp2350::FlashPlan::unitBytes;
    static constexpr unsigned      unitSectors = Kvasir::Swd::Rp2350::FlashPlan::unitSectors;
    /// A stage is written in chunks of this many bytes, a step of the engine between two.
    static constexpr std::uint32_t chunkBytes = 1024;
    static constexpr unsigned      stagesMost = Kvasir::Swd::Rp2350::FlashRam::stagesMost;
    /// The hosts' sums of the units (FlashVerify), one a unit at its index, kept in the target's RAM between the
    /// writer's own (FlashRam::end) and the stages: 8 KiB the probe's RAM does not have. A unit verified before a later
    /// write is verified again from there; a sum changed there makes that verify differ - a failed flashing, never a
    /// pass.
    static constexpr std::uint32_t sumsAt = Kvasir::Swd::Rp2350::FlashRam::end;
    static_assert(sumsAt + (unitsMost * std::tuple_size_v<Sha256Sum>)
                    <= Kvasir::Swd::Rp2350::FlashRam::stages
                  && std::tuple_size_v<Sha256Sum> == 32);

    constexpr Flasher(Cpu&                             core0,
                      Clock&                           clock,
                      Hooks                            hooks  = {},
                      Kvasir::Swd::Rp2350::FlashTuning chosen = tuning)
      : cpu_{core0}
      , clock_{clock}
      , writer_{core0,
                clock,
                chosen,
                hooks}
      , chipReset_{chosen.closeByChipReset} {}

    /// A flashing ends in the writer's reset of the chip (FlashTuning::closeByChipReset). false: a flashing's end and a
    /// failed begin() leave core 0 halted at the writer's stub, no clock raised, and the caller's reset of the core
    /// boots the image.
    [[nodiscard]] constexpr bool endsInChipReset() const { return chipReset_; }

    /// A flashing runs (FlashBegin answered, its end not made yet - a flashing whose client went away runs on until its
    /// call in flight is over).
    [[nodiscard]] constexpr bool busy() const { return owner_ != 0; }

    /// The session whose flashing it is, while busy().
    [[nodiscard]] constexpr std::uint16_t owner() const { return owner_; }

    /// What the writer's DMA copies came to since the start (Rp2350Flash.hpp, "the speed of the reads").
    [[nodiscard]] constexpr typename Writer::CopyStats const& copyStats() const {
        return writer_.copyStats();
    }

    /// The flash made ready (Writer::open) for `owner` (a session id, never 0), its size stated where the part has no
    /// row (`stated`: FlashBegin::size; ignored for a part with a row, and for a size that is no power of two from a
    /// unit to the window), the read ladder climbed on the flash's first sectors (Writer::climbLadder: a control
    /// there, else at the first FlashPlan). On a failure nothing runs, and what the writer changed of the target is put
    /// back by the chip's reset (Writer::close(false), with closeTime of its own: the image boots): the error is
    /// open()'s, and partBusy() says whether it is the flash part that was not ready. A reset that could not be made
    /// leaves the core halted where open() stopped: owesReset().
    Kvasir::Swd::Result<W::FlashBegun> begin(std::uint16_t                owner,
                                             std::optional<std::uint32_t> stated) {
        startRequest();
        auto const from = clock_.now();
        writer_.newFlashing();
        auto const                opened = writer_.open();
        Kvasir::Swd::Result<void> ready
          = opened ? Kvasir::Swd::Result<void>{} : std::unexpected{opened.error()};
        if(ready && stated && !writer_.row()) { static_cast<void>(writer_.stateSize(*stated)); }
        if(ready) {
            std::array<std::uint32_t, 4> candidates{};
            for(std::uint32_t i = 0; i != candidates.size(); ++i) {
                candidates[i] = Writer::base + (i * sectorBytes);
            }
            ready = writer_.climbLadder(candidates);
        }
        if(!ready) {
            writer_.endBy(clock_.now() + closeTime);
            static_cast<void>(writer_.close(false));
            return std::unexpected{ready.error()};
        }
        reset(owner);
        times_.open  = micros(clock_.now() - from);
        auto out     = begun();
        silence_     = silenceOfPatiences * std::chrono::duration_cast<Bound>(out.patience);
        lastRequest_ = clock_.now();
        return out;
    }

    /// The FlashBegun of the flashing that runs.
    [[nodiscard]] W::FlashBegun begun() const {
        namespace si        = mp_units::si;
        auto const& info    = writer_.clockInfo();
        auto const  size    = writer_.size();
        auto const  id      = writer_.partId().value_or(typename Writer::PartId{});
        Bound const erase   = writer_.callBoundOf(Kvasir::Swd::Rp2350::FlashPlan::EraseCall{
          .offset     = 0,
          .bytes      = unitBytes,
          .blockBytes = unitBytes,
          .command    = Kvasir::Swd::Rp2350::FlashPlan::blockErase});
        Bound const program = writer_.callBoundOf(
          Kvasir::Swd::Rp2350::FlashPlan::ProgramCall{.offset  = 0,
                                                      .sectors = writer_.programRunMost()});
        return W::FlashBegun{.base     = Writer::base,
                             .sector   = sectorBytes,
                             .block    = unitBytes,
                             .size     = size.bytes,
                             .sizeFrom = static_cast<uc_log::probe::FlashSizeFrom>(size.from),
                             .jedec    = id,
                             .slots    = static_cast<std::uint8_t>(writer_.slots()),
                             .patience = Millis{std::max(erase, program) + requestTime},
                             .rung     = static_cast<uc_log::probe::FlashRung>(info.rung),
                             .clkSys
                             = static_cast<std::uint32_t>(info.found.numerical_value_in(si::hertz))
                             * si::hertz,
                             .readMode = static_cast<uc_log::probe::FlashReadMode>(info.readMode),
                             .divisor  = info.divisor};
    }

    // ---- the flash requests of the flashing's client (Wire.hpp). Each starts and ends with a step.

    /// FlashPlan: the unit at `address` planned (Writer::planUnit) - nothing changes. Before the first FlashData any
    /// unit; after it only a unit whose FlashVerify was refused `flash`, nothing of it staged or in a call.
    Outcome<W::FlashPlanned> plan(W::FlashPlan const& request) {
        startRequest();
        if(auto const r = usable(); !r) { return std::unexpected{r.error()}; }
        auto const from = clock_.now();
        auto const unit = unitOf(request.address);
        if(!unit || (request.address - Writer::base) % unitBytes != 0 || request.present == 0
           || request.crcs.size() != count(request.present))
        {
            return std::unexpected{Failure::badRequest};
        }
        Unit& u = units_[*unit];
        // (a refused unit holds no stage: its FlashVerify came behind all of its program, and a plan of it again
        // clears the refusal - nothing of it is stored while it is refused)
        if(!planning_ && (!u.planned() || !u.refused() || call_)) {
            return std::unexpected{Failure::badRequest};
        }
        if(auto const r = settle(); !r) { return std::unexpected{failureOf(r.error())}; }
        // the image's lowest unit: its present sectors and their CRCs kept for a plan of it again
        bool const lowest = planning_ && (!lowest_ || *unit <= *lowest_);
        if(lowest) {
            lowest_        = unit;
            lowestPresent_ = request.present;
            lowestCrcs_.fill(0);
            std::ranges::copy(request.crcs, lowestCrcs_.begin());
        }
        if(planning_ && !laddered_) {
            // the read ladder on the image's own sectors where the flash's first ones held no control
            std::array<std::uint32_t, unitSectors> candidates{};
            std::size_t                            n{};
            for(unsigned s = 0; s != unitSectors; ++s) {
                if((request.present & (1U << s)) != 0) {
                    candidates[n++] = request.address + (s * sectorBytes);
                }
            }
            laddered_ = true;
            if(auto const r = writer_.climbLadder(std::span{candidates}.first(n)); !r) {
                return std::unexpected{failed(Stage::plan, request.address, r.error())};
            }
        }
        bool const                     again   = !planning_ && lowest_ == *unit;
        Mask const                     present = again ? lowestPresent_ : request.present;
        std::span<std::uint32_t const> crcs
          = again ? std::span<std::uint32_t const>{lowestCrcs_}.first(count(lowestPresent_))
                  : std::span<std::uint32_t const>{request.crcs.data(), request.crcs.size()};
        // a unit planned again (its FlashVerify refused flash) is written again whole - the sectors its host names
        // (the image's lowest unit: the first sector's own FlashVerify names that sector alone): the SHA-256 of them
        // differed, and where every CRC matches (a CRC-32 collision) the CRCs cannot say which sector differs
        Mask const rewrite = planning_ ? Mask{0} : static_cast<Mask>(request.present & present);
        auto       planned = writer_.planUnit(request.address, present, crcs, rewrite);
        if(!planned && planned.error() != Error::badArgument) {
            // a hash that failed: the read mode selected again, hashed again once
            if(auto const r = readableNow(); !r) {
                return std::unexpected{failed(Stage::plan, request.address, r.error())};
            }
            planned = writer_.planUnit(request.address, present, crcs, rewrite);
        }
        if(!planned) {
            if(planned.error() == Error::badArgument) {
                return std::unexpected{Failure::badRequest};
            }
            return std::unexpected{failed(Stage::plan, request.address, planned.error())};
        }
        if(planning_ && !u.planned()) { sectors_ += count(present); }
        if(!planning_) { ++retries_; }
        auto const kept = static_cast<std::uint8_t>(u.flags & Unit::hasSum);
        u               = Unit{};
        u.present       = planned->present;
        u.owned         = planned->owned;
        u.wanted        = planned->wanted;
        u.erase = static_cast<std::uint8_t>((static_cast<unsigned>(planned->erase[0]))
                                            | (static_cast<unsigned>(planned->erase[1]) << 4U));
        u.flags = static_cast<std::uint8_t>(Unit::isPlanned | kept);
        if(varied(crcs)) { u.flags |= Unit::isVariedBit; }
        if(again) {
            // the image's first sector is not programmed, staged or verified any more: it goes again
            firstStaged_     = false;
            firstProgrammed_ = false;
            firstVerified_   = false;
            wantFirst(true);
        } else if(!planning_) {
            wantFirst(u.wanted != 0);
        }
        times_.plan += micros(clock_.now() - from);
        step();
        return W::FlashPlanned{
          .wanted = static_cast<std::uint16_t>(u.wanted & request.present),
          .erase  = {static_cast<uc_log::probe::FlashErase>(planned->erase[0]),
                     static_cast<uc_log::probe::FlashErase>(planned->erase[1])}
        };
    }

    /// FlashData: the sector into its unit's stage in the target's RAM (the image's first sector into a stage of its
    /// own), its CRC compared there. The first FlashData ends the planning, and the first erase starts before this
    /// sector is written.
    Outcome<W::FlashStored> data(W::FlashData const& request) {
        startRequest();
        if(auto const r = usable(); !r) { return std::unexpected{r.error()}; }
        auto const unit = unitOf(request.address);
        if(!unit || (request.address - Writer::base) % sectorBytes != 0
           || request.data.size() != sectorBytes)
        {
            return std::unexpected{Failure::badRequest};
        }
        if(planning_ && !endPlanning()) { return std::unexpected{Failure::badRequest}; }
        step();
        Unit&      u   = units_[*unit];
        auto const n   = (request.address - unitAddress(*unit)) / sectorBytes;
        Mask const bit = static_cast<Mask>(1U << n);
        if(!u.planned() || (u.wanted & bit) == 0) { return std::unexpected{Failure::badRequest}; }
        auto const from = clock_.now();
        if(auto const r = settleHash(); !r) { return std::unexpected{r.error()}; }
        typename Writer::SectorData const bytes{request.data.data(), sectorBytes};
        if(request.address == first_) {
            if(firstProgrammed_ || (call_ && call_->what == CallOf::first)) {
                return std::unexpected{Failure::badRequest};
            }
            auto const staged = writer_.stageFirst(bytes, request.crc);
            times_.staging += micros(clock_.now() - from);
            if(!staged) { return std::unexpected{failureOf(staged.error())}; }
            firstStaged_ = *staged;
            if(!*staged) { return std::unexpected{Failure::corrupt}; }
            step();
            return W::FlashStored{};
        }
        if(u.programmed() || u.programming) { return std::unexpected{Failure::badRequest}; }
        auto slot = slotOf(*unit);
        if(!slot) {
            slot = freeSlot();
            if(!slot) { return std::unexpected{Failure::busy}; }
            stages_[*slot] = StageRecord{.unit = static_cast<std::uint16_t>(*unit)};
        }
        StageRecord& stage = stages_[*slot];
        stage.stored       = static_cast<Mask>(stage.stored & ~bit);
        auto const at
          = Kvasir::Swd::Rp2350::FlashRam::stage(static_cast<unsigned>(*slot)) + (n * sectorBytes);
        auto const staged = stageSector(at, bytes, request.crc);
        times_.staging += micros(clock_.now() - from);
        if(!staged) { return std::unexpected{failureOf(staged.error())}; }
        // a sector that arrived corrupt keeps its unit's stage (its host sends it again and counts the unit as one
        // in flight until a FlashSync no longer names it: Wire.hpp FlashSynced)
        if(!*staged) { return std::unexpected{Failure::corrupt}; }
        stage.stored  = static_cast<Mask>(stage.stored | bit);
        stage.crcs[n] = request.crc;
        step();
        return W::FlashStored{};
    }

    /// FlashSync: steps for flashSyncMost at most - less once a unit's program ends or nothing is pending: what is
    /// pending then.
    Outcome<W::FlashSynced> sync() {
        startRequest();
        if(auto const r = usable(); !r) { return std::unexpected{r.error()}; }
        auto const from     = clock_.now();
        auto const programs = unitsProgrammed_;
        while(true) {
            step();
            if(fault_) { return std::unexpected{failureOf(error_)}; }
            if(pending() == 0 || unitsProgrammed_ != programs) { break; }
            if(!(clock_.now() - from
                 < std::chrono::duration_cast<Time>(uc_log::probe::flashSyncMost)))
            {
                break;
            }
        }
        return W::FlashSynced{.pending = pending()};
    }

    /// FlashVerify: the SHA-256 the target computes of the unit's sectors `present` in the flash (Writer::startVerify:
    /// a sum that differs is read again in the base mode first) against the host's. Busy while anything stored is not
    /// programmed or the flash not readable; the image's first sector on its own, the last, once every unit is.
    Outcome<W::FlashVerified> verify(W::FlashVerify const& request) {
        startRequest();
        if(auto const r = usable(); !r) { return std::unexpected{r.error()}; }
        auto const unit = unitOf(request.address);
        if(!unit || (request.address - Writer::base) % unitBytes != 0) {
            return std::unexpected{Failure::badRequest};
        }
        if(planning_ && !endPlanning()) { return std::unexpected{Failure::badRequest}; }
        step();
        Unit&      u        = units_[*unit];
        Mask const firstBit = firstBitOf(*unit);
        if(!u.planned() || request.present == 0 || (request.present & ~u.present) != 0) {
            return std::unexpected{Failure::badRequest};
        }
        bool const firstOnly = firstBit != 0 && request.present == firstBit;
        if((request.present & firstBit) != 0 && !firstOnly) {
            return std::unexpected{Failure::badRequest};
        }
        if(pending() != 0 || !unitWritesDone() || !readable_) {
            return std::unexpected{Failure::busy};
        }
        if(firstOnly && !allVerified()) { return std::unexpected{Failure::badRequest}; }
        auto const from    = clock_.now();
        auto const verdict = verifyNow(request.address, request.present, request.sha256);
        times_.verify += micros(clock_.now() - from);
        if(!verdict) {
            return std::unexpected{failed(Stage::verify, request.address, verdict.error())};
        }
        if(!verdict->equal) {
            u.flags |= Unit::isRefused;
            // the sums differed in every read mode on the raised clock: the rest of the flashing on the clocks as
            // found (the writer opened again by the next step), the unit planned again by its host
            if(writer_.lowerClock()) {
                reopen_      = true;
                climbAgain_  = true;
                failedStage_ = Stage::verify;
                failedAt_    = request.address;
            }
            lastMismatch_ = uc_log::probe::FlashFault{.address  = request.address,
                                                      .stage    = uc_log::probe::FlashStage::verify,
                                                      .expected = request.sha256,
                                                      .found    = verdict->found};
            step();
            return std::unexpected{Failure::flash};
        }
        u.flags = static_cast<std::uint8_t>(u.flags & ~Unit::isRefused);
        if(lastMismatch_ && lastMismatch_->address == request.address) { lastMismatch_.reset(); }
        if(firstOnly) {
            firstVerified_ = true;
            control_       = control_ || !constantCrc(lowestCrcs_[0]);
        } else {
            u.verified = static_cast<Mask>(u.verified | request.present);
            if(request.present == static_cast<Mask>(u.present & ~firstBit)) {
                if(auto const r
                   = cpu_.memory().writeBytes(sumAt(*unit),
                                              std::as_bytes(std::span{request.sha256}));
                   !r)
                {
                    u.verified = static_cast<Mask>(u.verified & ~request.present);
                    return std::unexpected{failed(Stage::verify, request.address, r.error())};
                }
                u.flags |= Unit::hasSum;
            }
            control_ = control_ || u.varies();
        }
        step();
        return W::FlashVerified{};
    }

    /// The end asked for (FlashEnd): no new call starts; nullopt while one runs (`pending`), else the flashing ended
    /// by end(halt).
    struct Ending {
        W::FlashEnded        ended{};
        SessionChange        told{};    // what the others are told: flashEnd or flashFailed
        std::optional<Error> error{};   // the closing reset's, the flashing over all the same
        bool                 ran{};   // the closing reset was made and let core 0 run (not `halt`)
    };

    std::optional<Ending> finishAsked(bool halt) {
        startRequest();
        ending_ = true;
        step();
        if(call_) { return std::nullopt; }
        return finish(halt);
    }

    /// The flashing's client is gone (its connection, the probe's restart): the flashing ends by itself - steps carry
    /// a call in flight to its end, then finish(!runAfterFailure ...) closes it.
    constexpr void abandon() {
        ending_    = true;
        abandoned_ = true;
    }

    [[nodiscard]] constexpr bool abandoned() const { return busy() && abandoned_; }

    /// The flashing's client sent no request for silenceOfPatiences times its patience: to be abandoned.
    [[nodiscard]] bool silent() const {
        return busy() && !abandoned_ && clock_.now() - lastRequest_ > silence_;
    }

    /// Nothing of the chip's runs any more: a flashing that ends can be closed.
    [[nodiscard]] constexpr bool callInFlight() const { return call_.has_value(); }

    /// The flashing closed: the writer's chip reset (FlashTuning::closeByChipReset), core 0 held at its reset vector
    /// (`halt`) or let go; what it did, and how the others are told. A reset that was not made is owed from here on
    /// (owesReset()).
    Ending finish(bool halt) {
        writer_.endBy(clock_.now() + requestTime);
        Ending     out{};
        bool const whole  = !touched_ || (firstVerified_ && allVerified() && !fault_);
        out.told          = whole ? SessionChange::flashEnd : SessionChange::flashFailed;
        out.ended         = ended();
        owner_            = 0;
        auto const closed = writer_.close(halt);
        if(!closed) { out.error = closed.error(); }
        out.ran = closed.has_value() && !halt;
        return out;
    }

    /// One thing of the flashing's, never a wait: a call in flight polled once, or the next call started. The
    /// Service's loop calls it every turn while busy(), every flash request at its start and its end. False: nothing
    /// was done and nothing can go on without the host (or the end).
    bool step() {
        if(!busy()) { return false; }
        if(reopen_ && !ending_) {
            reopenNow();
            return true;
        }
        if(call_) {
            pollCall(*call_);
            return true;
        }
        if(reverify_) {
            pollReverify(*reverify_);
            return true;
        }
        if(ending_ || planning_ || fault_) { return false; }
        if(startUnitProgram()) { return true; }
        if(startUnitErase()) { return true; }
        if(!unitWritesDone()) { return false; }
        if(!readable_) {
            startCall(CallOf::readable, 0, writer_.startReadable());
            return true;
        }
        // (no unit is staged here: a stage is written only while its unit's writes are not done)
        if(startReverify()) { return true; }
        return startFirst();
    }

    /// The step of the loop (Service::work): the deadline of an entry, then step(). True: there may be more at once.
    bool work() {
        // a step's deadline, no request of the client (silent())
        writer_.endBy(clock_.now() + requestTime);
        return step();
    }

    /// FlashSynced::pending: units whose sectors are stored and not all programmed (each holds a stage), the first
    /// sector staged and not programmed, and one more for what belongs to none of them - a call in flight that is not
    /// a staged unit's, the flash still to be made readable, a sum the engine owes itself.
    [[nodiscard]] std::uint8_t pending() const {
        unsigned n{};
        for(auto const& s : stages_) {
            if(s.unit != noUnit) { ++n; }
        }
        // the first sector waits for every unit's sum: pending once they are all verified (a host that sent it early
        // gets to its FlashVerifys)
        if(firstStaged_ && !firstProgrammed_ && allVerified()) { ++n; }
        bool const callOfAStage = call_ && call_->what != CallOf::readable
                               && call_->what != CallOf::first && slotOf(call_->unit).has_value();
        bool const owed         = reopen_ || reverify_ || (call_ && !callOfAStage)
                               || (!call_ && unitWritesDone() && (!readable_ || reverifyDue()));
        if(owed) { ++n; }
        return static_cast<std::uint8_t>(std::min(n, 255U));
    }

    /// No flashing runs, and the last one could not make its closing reset of the chip (Writer::owesReset): core 0
    /// is halted on what that flashing made of the clocks. Nothing may let it go from there but that reset -
    /// makeReset(), or the next begin().
    [[nodiscard]] constexpr bool owesReset() const { return !busy() && writer_.owesReset(); }

    /// Core 0 stands halted in the writer's stub, where a flashing left it. False too where the target did not say.
    [[nodiscard]] bool coreAtStub() {
        auto const at = writer_.whereIsCore();
        return at && *at == Writer::CoreAt::stub;
    }

    /// A flashing that a run of the probe before this one did not end (Writer::findLeftBehind): with CoreAt::stub its
    /// reset is owed from here on.
    Kvasir::Swd::Result<typename Writer::CoreAt> findLeftBehind() {
        if(busy()) { return Writer::CoreAt::elsewhere; }
        writer_.endBy(clock_.now() + requestTime);
        return writer_.findLeftBehind();
    }

    /// The owed reset made now (Writer::close, with closeTime of its own): `haltAtVector` as in finish(). An error:
    /// still owed, the core as it was.
    Kvasir::Swd::Result<void> makeReset(bool haltAtVector) {
        writer_.endBy(clock_.now() + closeTime);
        return writer_.close(haltAtVector);
    }

    /// The chip was reset by somebody else while no flashing ran (its reset line, the debug port's reset request,
    /// its supply): nothing is owed any more.
    constexpr void chipWasReset() {
        if(!busy()) { writer_.chipWasReset(); }
    }

    /// The flashing given up because the caller resets the whole chip now (a client's lever on a target the flashing
    /// cannot get on with): nothing of the writer's close() - that reset puts the clocks, the flash interface and the
    /// selections back. Whether it reaches the chip shows behind it: owesReset() until chipWasReset() says so, or
    /// makeReset() makes the flashing's own. (FlashTuning::closeByChipReset false: nothing is ever owed.)
    constexpr void abandonForLine() {
        owner_ = 0;
        if(!chipReset_) { writer_.chipWasReset(); }
    }

    /// The last begin() failed because the flash part stayed busy (Writer::partBusy): worth asking again.
    [[nodiscard]] constexpr bool partBusy() const { return writer_.partBusy(); }

    /// The JEDEC id of the flash part the last begin() read (Writer::partId; nullopt: not read): for the probe's own
    /// log - a part without a row (Writer::partRow) is flashed by sectors.
    [[nodiscard]] constexpr std::optional<typename Writer::PartId> const& partId() const {
        return writer_.partId();
    }

    /// The clock the flashing runs on (Writer::clockInfo): for the probe's own log.
    [[nodiscard]] constexpr typename Writer::ClockInfo const& clockInfo() const {
        return writer_.clockInfo();
    }

    /// What the flashing did so far (FlashEnded without `pending`): for the end, and for a test.
    [[nodiscard]] W::FlashEnded ended() const {
        W::FlashEnded e{.pending       = false,
                        .sectors       = sectors_,
                        .equal         = sectors_ - std::min(sectors_, programmed_),
                        .programmed    = programmed_,
                        .erasedSectors = erasedSectors_,
                        .erasedHalves  = erasedHalves_,
                        .erasedBlocks  = erasedBlocks_,
                        .retries       = retries_,
                        .rung = static_cast<uc_log::probe::FlashRung>(writer_.clockInfo().rung),
                        .readFellBack = writer_.clockInfo().readFellBack,
                        .control      = control_,
                        .times        = times_,
                        .fault        = fault_};
        e.times.chipIdle = micros(idle_);
        if(!e.fault && lastMismatch_) { e.fault = lastMismatch_; }
        bool const whole = !touched_ || (firstVerified_ && allVerified());
        if(!e.fault && !whole) {
            e.fault = uc_log::probe::FlashFault{.address = first_,
                                                .stage   = uc_log::probe::FlashStage::unverified};
        }
        return e;
    }

    /// The writer's counts (hashes, proofs, rereads, stage retries): for a test.
    [[nodiscard]] constexpr typename Writer::Counts const& counts() const {
        return writer_.counts();
    }

    /// Stage writes that were written a second time behind a CRC that differed in the target's RAM.
    [[nodiscard]] constexpr std::uint32_t stageRetries() const { return stageRetries_; }

private:
    enum class CallOf : std::uint8_t { erase, program, first, readable };
    using Stage = uc_log::probe::FlashStage;

    static constexpr std::uint16_t noUnit = 0xFFFF;

    // A unit of the chip's window as its plan left it.
    struct Unit {
        static constexpr std::uint8_t isPlanned    = 1U << 0U;
        static constexpr std::uint8_t isErased     = 1U << 1U;
        static constexpr std::uint8_t isProgrammed = 1U << 2U;
        static constexpr std::uint8_t isRefused    = 1U << 3U;   // its FlashVerify refused (flash)
        static constexpr std::uint8_t isVariedBit  = 1U << 4U;   // not one byte over and over
        static constexpr std::uint8_t hasSum       = 1U << 5U;   // its host's sum is at sumAt(unit)

        Mask         present{};
        Mask         owned{};
        Mask         wanted{};
        Mask         verified{};   // since the last erase or program of a unit
        std::uint8_t erase{};      // FlashPlan::Erase of half 0, of half 1 << 4
        std::uint8_t flags{};
        std::uint8_t next{};   // the unit's next erase call (not erased), program call (erased)
        bool         programming{};

        [[nodiscard]] constexpr bool planned() const { return (flags & isPlanned) != 0; }

        [[nodiscard]] constexpr bool erased() const { return (flags & isErased) != 0; }

        [[nodiscard]] constexpr bool programmed() const { return (flags & isProgrammed) != 0; }

        [[nodiscard]] constexpr bool refused() const { return (flags & isRefused) != 0; }

        [[nodiscard]] constexpr bool varies() const { return (flags & isVariedBit) != 0; }

        [[nodiscard]] constexpr bool sum() const { return (flags & hasSum) != 0; }
    };

    // A stage in the target's RAM (FlashRam::stage(slot)): the unit whose sectors it holds, which, and their CRCs.
    struct StageOf {
        std::uint16_t                          unit{noUnit};
        Mask                                   stored{};
        std::array<std::uint32_t, unitSectors> crcs{};
    };

    using StageRecord = StageOf;

    struct InFlight {
        CallOf        what{};
        std::uint16_t unit{};
        Time          since{};
    };

    static constexpr unsigned count(Mask m) { return Kvasir::Swd::Rp2350::FlashPlan::count(m); }

    template<typename D>
    static constexpr Micros micros(D d) {
        return std::chrono::duration_cast<Micros>(d);
    }

    void startRequest() {
        lastRequest_ = clock_.now();
        writer_.endBy(lastRequest_ + requestTime);
    }

    void reset(std::uint16_t owner) {
        owner_     = owner;
        planning_  = true;
        ending_    = false;
        abandoned_ = false;
        units_.fill(Unit{});
        stages_.fill(StageRecord{});
        lowest_.reset();
        lowestPresent_ = 0;
        lowestCrcs_.fill(0);
        first_           = 0;
        firstUnit_       = noUnit;
        firstWanted_     = false;
        firstStaged_     = false;
        firstProgrammed_ = false;
        firstVerified_   = false;
        call_.reset();
        reverify_.reset();
        readable_    = true;
        laddered_    = false;
        touched_     = false;
        reopen_      = false;
        climbAgain_  = false;
        callRetried_ = false;
        hashRetried_ = false;
        failedStage_ = Stage::plan;
        failedAt_    = 0;
        fault_.reset();
        lastMismatch_.reset();
        error_           = Error::timeout;
        control_         = false;
        sectors_         = 0;
        programmed_      = 0;
        erasedSectors_   = 0;
        erasedHalves_    = 0;
        erasedBlocks_    = 0;
        retries_         = 0;
        unitsProgrammed_ = 0;
        stageRetries_    = 0;
        times_           = {};
        lastWriteEnd_.reset();
        idle_ = {};
    }

    // The flashing takes flash requests: a fault refuses them with its error, an ending with badRequest.
    [[nodiscard]] std::expected<void,
                                Failure>
    usable() const {
        if(!busy() || ending_) { return std::unexpected{Failure::badRequest}; }
        if(fault_) { return std::unexpected{failureOf(error_)}; }
        return {};
    }

    [[nodiscard]] static constexpr std::optional<std::size_t> unitOf(std::uint32_t address) {
        if(address < Writer::base
           || address - Writer::base >= Kvasir::Swd::Rp2350::FlashMap::windowBytes)
        {
            return std::nullopt;
        }
        return (address - Writer::base) / unitBytes;
    }

    [[nodiscard]] static constexpr std::uint32_t unitAddress(std::size_t unit) {
        return Writer::base + static_cast<std::uint32_t>(unit * unitBytes);
    }

    [[nodiscard]] constexpr Mask firstBitOf(std::size_t unit) const {
        if(firstUnit_ != unit) { return 0; }
        return static_cast<Mask>(1U << ((first_ - unitAddress(unit)) / sectorBytes));
    }

    [[nodiscard]] constexpr unsigned firstIndexIn(std::size_t unit) const {
        if(firstUnit_ != unit) { return unitSectors; }
        return (first_ - unitAddress(unit)) / sectorBytes;
    }

    [[nodiscard]] constexpr UnitPlan planOf(std::size_t unit) const {
        Unit const& u = units_[unit];
        return UnitPlan{
          .offset  = static_cast<std::uint32_t>(unit * unitBytes),
          .present = u.present,
          .differ  = 0,
          .owned   = u.owned,
          .erase   = {static_cast<Erase>(u.erase & 0xFU), static_cast<Erase>(u.erase >> 4U)},
          .wanted  = u.wanted
        };
    }

    [[nodiscard]] std::optional<std::size_t> slotOf(std::size_t unit) const {
        for(std::size_t i = 0; i != writer_.slots(); ++i) {
            if(stages_[i].unit == unit) { return i; }
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<std::size_t> freeSlot() const {
        for(std::size_t i = 0; i != writer_.slots(); ++i) {
            if(stages_[i].unit == noUnit) { return i; }
        }
        return std::nullopt;
    }

    // The planning over: the image's first sector is its lowest unit's lowest present sector, wanted where anything
    // is (commit order; Wire.hpp flashFirstSectorAlways). False: no unit planned.
    bool endPlanning() {
        if(!lowest_) { return false; }
        planning_  = false;
        firstUnit_ = static_cast<std::uint16_t>(*lowest_);
        first_     = unitAddress(*lowest_)
                   + static_cast<std::uint32_t>(std::countr_zero(lowestPresent_)) * sectorBytes;
        bool const any
          = std::ranges::any_of(units_, [](Unit const& u) { return u.planned() && u.wanted != 0; });
        wantFirst(any);
        return true;
    }

    // Something is written (`any`, or Wire.hpp flashFirstSectorAlways): the image's first sector is wanted - its
    // unit erased again by a call over it, which comes first (FlashPlan::eraseCalls) and is the lowest unit's.
    void wantFirst(bool any) {
        if(firstUnit_ == noUnit || !(any || uc_log::probe::flashFirstSectorAlways)) { return; }
        firstWanted_         = true;
        Unit&          u     = units_[firstUnit_];
        unsigned const index = firstIndexIn(firstUnit_);
        u.wanted             = static_cast<Mask>(u.wanted | (1U << index));
        unsigned const shift = 4U * (index / (unitSectors / 2U));
        if(static_cast<Erase>((u.erase >> shift) & 0xFU) == Erase::none) {
            u.erase = static_cast<std::uint8_t>((u.erase & ~(0xFU << shift))
                                                | (static_cast<unsigned>(Erase::sectors) << shift));
        }
    }

    [[nodiscard]] bool allVerified() const {
        for(std::size_t i = 0; i != units_.size(); ++i) {
            Unit const& u = units_[i];
            if(!u.planned()) { continue; }
            Mask const rest = static_cast<Mask>(u.present & ~firstBitOf(i));
            if((u.verified & rest) != rest) { return false; }
        }
        return true;
    }

    // Every unit's erase and program done (the image's first sector's program aside).
    [[nodiscard]] bool unitWritesDone() const {
        if(planning_) { return true; }
        for(std::size_t i = 0; i != units_.size(); ++i) {
            Unit const& u = units_[i];
            if(!u.planned() || u.wanted == 0) { continue; }
            if(!u.erased() || !u.programmed()) { return false; }
        }
        return true;
    }

    [[nodiscard]] bool reverifyDue() const {
        return std::ranges::any_of(units_, [this](Unit const& u) {
            return u.planned() && u.sum() && !fullyVerified(u);
        });
    }

    [[nodiscard]] bool fullyVerified(Unit const& u) const {
        auto const i    = static_cast<std::size_t>(&u - units_.data());
        Mask const rest = static_cast<Mask>(u.present & ~firstBitOf(i));
        return (u.verified & rest) == rest;
    }

    // ---- starting calls
    // A write (an erase or a program) is about to be started: the flash counts as touched from here on, whether the
    // start then reports success or not - a start that fails behind the core let go (a wire error in the check behind
    // the DHCSR write, Dap::writeAp) may have the routine running.
    void beforeWrite() {
        readable_ = false;
        touched_  = true;
    }

    void startCall(CallOf                           what,
                   std::size_t                      unit,
                   Kvasir::Swd::Result<void> const& started) {
        if(!started) {
            callFailed(what, unit, started.error());
            return;
        }
        auto const now = clock_.now();
        call_ = InFlight{.what = what, .unit = static_cast<std::uint16_t>(unit), .since = now};
        if(what == CallOf::readable) { return; }
        // the chip idle between two of the units' writes (the first sector's program waits for the sums: not idle)
        if(what != CallOf::first && lastWriteEnd_) { idle_ += now - *lastWriteEnd_; }
        if(what != CallOf::first) {
            // a unit's erase or program: what was verified before does not stand behind it
            for(auto& u : units_) { u.verified = 0; }
        }
    }

    bool startUnitProgram() {
        for(std::size_t slot = 0; slot != writer_.slots(); ++slot) {
            StageRecord const& s = stages_[slot];
            if(s.unit == noUnit) { continue; }
            Unit&      u    = units_[s.unit];
            Mask const need = static_cast<Mask>(u.wanted & ~firstBitOf(s.unit));
            if(!u.erased() || u.programmed() || (s.stored & need) != need) { continue; }
            auto const calls
              = Kvasir::Swd::Rp2350::FlashPlan::programCalls(planOf(s.unit),
                                                             firstIndexIn(s.unit),
                                                             writer_.programRunMost());
            if(u.next >= calls.size) {
                programmedUnit(s.unit);
                return true;
            }
            u.programming = true;
            beforeWrite();
            startCall(CallOf::program,
                      s.unit,
                      writer_.startProgram(planOf(s.unit),
                                           calls.calls[u.next],
                                           static_cast<unsigned>(slot)));
            return true;
        }
        return false;
    }

    bool startUnitErase() {
        for(std::size_t i = 0; i != units_.size(); ++i) {
            Unit& u = units_[i];
            if(!u.planned() || u.wanted == 0 || u.erased()) { continue; }
            auto const calls = Kvasir::Swd::Rp2350::FlashPlan::eraseCalls(planOf(i),
                                                                          firstIndexIn(i),
                                                                          writer_.eraseRunMost());
            if(u.next >= calls.size) {
                erasedUnit(i);
                return true;
            }
            beforeWrite();
            startCall(CallOf::erase, i, writer_.startErase(planOf(i), calls.calls[u.next]));
            return true;
        }
        return false;
    }

    bool startReverify() {
        for(std::size_t i = 0; i != units_.size(); ++i) {
            Unit const& u = units_[i];
            if(!u.planned() || !u.sum() || fullyVerified(u)) { continue; }
            Mask const mask = static_cast<Mask>(u.present & ~firstBitOf(i));
            if(auto const r
               = cpu_.memory().readBytes(sumAt(i), std::as_writable_bytes(std::span{reverifySum_}));
               !r)
            {
                fault(Stage::verify, unitAddress(i), r.error());
                return true;
            }
            if(auto const r = writer_.startVerify(unitAddress(i), mask, reverifySum_); !r) {
                fault(Stage::verify, unitAddress(i), r.error());
                return true;
            }
            reverify_ = static_cast<std::uint16_t>(i);
            return true;
        }
        return false;
    }

    bool startFirst() {
        if(!firstWanted_ || !firstStaged_ || firstProgrammed_ || firstUnit_ == noUnit
           || !units_[firstUnit_].erased() || !allVerified())
        {
            return false;
        }
        beforeWrite();
        startCall(CallOf::first, firstUnit_, writer_.startProgramFirst(first_));
        return true;
    }

    // ---- a call in flight
    void pollCall(InFlight const c) {
        auto const done = writer_.pollCall();
        if(!done) {
            call_.reset();
            callFailed(c.what, c.unit, done.error());
            return;
        }
        if(!*done) { return; }
        auto const now = clock_.now();
        call_.reset();
        auto const took = now - c.since;
        switch(c.what) {
        case CallOf::erase:
            {
                times_.erase += micros(took);
                writeEnded(now, took);
                Unit&      u = units_[c.unit];
                auto const calls
                  = Kvasir::Swd::Rp2350::FlashPlan::eraseCalls(planOf(c.unit),
                                                               firstIndexIn(c.unit),
                                                               writer_.eraseRunMost());
                auto const& made = calls.calls[u.next];
                if(made.command == Kvasir::Swd::Rp2350::FlashPlan::blockErase) {
                    ++erasedBlocks_;
                } else if(made.command == Kvasir::Swd::Rp2350::FlashPlan::halfErase) {
                    ++erasedHalves_;
                } else {
                    erasedSectors_ += made.bytes / sectorBytes;
                }
                ++u.next;
                if(u.next >= calls.size) { erasedUnit(c.unit); }
                return;
            }
        case CallOf::program:
            {
                times_.program += micros(took);
                writeEnded(now, took);
                Unit&      u = units_[c.unit];
                auto const calls
                  = Kvasir::Swd::Rp2350::FlashPlan::programCalls(planOf(c.unit),
                                                                 firstIndexIn(c.unit),
                                                                 writer_.programRunMost());
                programmed_ += calls.calls[u.next].sectors;
                ++u.next;
                if(u.next >= calls.size) { programmedUnit(c.unit); }
                return;
            }
        case CallOf::first:
            times_.program += micros(took);
            writeEnded(now, took);
            firstProgrammed_ = true;
            ++programmed_;
            return;
        case CallOf::readable:
            times_.verify += micros(took);
            readable_ = true;
            return;
        }
    }

    void writeEnded(Time now,
                    Time) {
        lastWriteEnd_ = now;
    }

    void erasedUnit(std::size_t unit) {
        Unit& u = units_[unit];
        u.flags |= Unit::isErased;
        u.next = 0;
        if((u.wanted & ~firstBitOf(unit)) == 0) { programmedUnit(unit); }
    }

    void programmedUnit(std::size_t unit) {
        Unit& u = units_[unit];
        u.flags |= Unit::isProgrammed;
        u.programming = false;
        u.next        = 0;
        ++unitsProgrammed_;
        if(auto const slot = slotOf(unit)) { stages_[*slot] = StageRecord{}; }
    }

    // A call that failed: halted by the writer, its PC kept. Once a flashing the writer is opened again (its chip
    // reset, one rung lower) and the unit's work begun again; else, and while the flashing ends, a fault.
    void callFailed(CallOf      what,
                    std::size_t unit,
                    Error       e) {
        Stage const         stage   = what == CallOf::erase    ? Stage::erase
                                    : what == CallOf::readable ? Stage::verify
                                                               : Stage::program;
        std::uint32_t const address = what == CallOf::first ? first_ : unitAddress(unit);
        readable_                   = false;
        if(ending_ || callRetried_ || what == CallOf::first) {
            fault(stage, address, e);
            return;
        }
        callRetried_ = true;
        reopen_      = true;
        ++retries_;
        failedStage_ = stage;
        failedAt_    = address;
        if(what != CallOf::readable) {
            Unit& u = units_[unit];
            u.flags = static_cast<std::uint8_t>(u.flags & ~(Unit::isErased | Unit::isProgrammed));
            u.next  = 0;
            u.programming = false;
        }
    }

    // The writer opened again behind a call that failed: the stages' sectors checked against their CRCs in the
    // target's RAM, the first sector's stage gone with the open (stageFirst again: the host sends it last anyway).
    void reopenNow() {
        reopen_         = false;
        auto const from = clock_.now();
        auto const r    = writer_.open();
        times_.open += micros(clock_.now() - from);
        if(!r) {
            fault(failedStage_, failedAt_, r.error());
            return;
        }
        readable_ = true;
        // the open() cleared the first sector's stage: its FlashVerify finds it not written and is refused flash, and
        // its host plans and sends it again
        firstStaged_ = false;
        if(std::exchange(climbAgain_, false) && lowest_) {
            // behind sums that differed in every read mode on the raised clock: the open() put the read mode back to
            // 03h on the clocks as found - the ladder climbed again there, on the image's lowest unit
            std::array<std::uint32_t, unitSectors> candidates{};
            std::size_t                            n{};
            for(unsigned s = 0; s != unitSectors; ++s) {
                if((lowestPresent_ & (1U << s)) != 0) {
                    candidates[n++] = unitAddress(*lowest_) + (s * sectorBytes);
                }
            }
            if(auto const climbed = writer_.climbLadder(std::span{candidates}.first(n)); !climbed) {
                fault(Stage::verify, failedAt_, climbed.error());
                return;
            }
        }
        for(std::size_t slot = 0; slot != writer_.slots(); ++slot) {
            StageRecord const& s = stages_[slot];
            if(s.unit == noUnit) { continue; }
            for(unsigned n = 0; n != unitSectors; ++n) {
                if((s.stored & (1U << n)) == 0) { continue; }
                auto const at = Kvasir::Swd::Rp2350::FlashRam::stage(static_cast<unsigned>(slot))
                              + (n * sectorBytes);
                auto const c  = writer_.crc(at, sectorBytes);
                if(!c || *c != s.crcs[n]) {
                    fault(Stage::staged,
                          unitAddress(s.unit) + (n * sectorBytes),
                          c ? Error::flashMismatch : c.error());
                    return;
                }
            }
        }
    }

    void pollReverify(std::uint16_t const unit) {
        auto const v = writer_.pollVerify();
        if(!v) {
            reverify_.reset();
            // a hash that failed: once more behind a select of the read mode, then a fault
            if(hashRetried_) {
                fault(Stage::verify, unitAddress(unit), v.error());
                return;
            }
            hashRetried_ = true;
            readable_    = false;
            return;
        }
        if(!v->done) { return; }
        reverify_.reset();
        Unit& u = units_[unit];
        if(!v->equal) {
            // a unit verified before a later write that does not hold it any more (an address that wraps)
            fault_ = uc_log::probe::FlashFault{.address  = unitAddress(unit),
                                               .stage    = Stage::verify,
                                               .expected = reverifySum_,
                                               .found    = v->found};
            error_ = Error::flashMismatch;
            return;
        }
        u.verified = static_cast<Mask>(u.present & ~firstBitOf(unit));
    }

    // ---- what a request does to the end
    // The hash and the short calls of the engine's own finished (a request that reads the flash or a stage comes behind
    // them), the flash readable: bounded by their bounds. A write call in flight is not waited for: badRequest.
    Kvasir::Swd::Result<void> settle() {
        if(auto const r = settleHash(); !r) { return std::unexpected{Error::badArgument}; }
        if(reopen_ && !call_) { reopenNow(); }
        while(call_ && call_->what == CallOf::readable) { pollCall(*call_); }
        if(call_ || reopen_ || fault_) { return std::unexpected{Error::badArgument}; }
        if(!readable_) { return readableNow(); }
        return {};
    }

    std::expected<void,
                  Failure>
    settleHash() {
        while(reverify_) { pollReverify(*reverify_); }
        if(fault_) { return std::unexpected{failureOf(error_)}; }
        return {};
    }

    // The read mode selected and the cache flushed now (Writer::startReadable, polled to its end).
    Kvasir::Swd::Result<void> readableNow() {
        if(auto const r = writer_.startReadable(); !r) { return r; }
        auto const from = clock_.now();
        while(true) {
            auto const done = writer_.pollCall();
            if(!done) { return std::unexpected{done.error()}; }
            if(*done) { break; }
        }
        times_.verify += micros(clock_.now() - from);
        readable_ = true;
        return {};
    }

    // The unit's sum computed by the target, polled to its end; a hash that fails is tried once more behind a select
    // of the read mode.
    Kvasir::Swd::Result<typename Writer::Verdict> verifyNow(std::uint32_t    address,
                                                            Mask             mask,
                                                            Sha256Sum const& expected) {
        for(unsigned attempt = 0;; ++attempt) {
            auto const once = [&]() -> Kvasir::Swd::Result<typename Writer::Verdict> {
                if(auto const r = writer_.startVerify(address, mask, expected); !r) {
                    return std::unexpected{r.error()};
                }
                while(true) {
                    auto const v = writer_.pollVerify();
                    if(!v || v->done) { return v; }
                }
            }();
            if(once || attempt != 0 || once.error() == Error::badArgument) { return once; }
            if(auto const r = readableNow(); !r) { return std::unexpected{r.error()}; }
        }
    }

    // `data` into the target's RAM at `address` in chunks, a step between two, and its CRC there compared with `crc`:
    // written twice at most (true: equal).
    Kvasir::Swd::Result<bool> stageSector(std::uint32_t               address,
                                          typename Writer::SectorData data,
                                          std::uint32_t               crc) {
        for(unsigned attempt = 0; attempt != 2; ++attempt) {
            if(attempt != 0) { ++stageRetries_; }
            for(std::uint32_t at = 0; at != sectorBytes; at += chunkBytes) {
                if(at != 0) { step(); }
                if(auto const r
                   = cpu_.memory().writeBytes(address + at, data.subspan(at, chunkBytes));
                   !r)
                {
                    return std::unexpected{r.error()};
                }
            }
            auto const c = writer_.crc(address, sectorBytes);
            if(!c) { return std::unexpected{c.error()}; }
            if(*c == crc) { return true; }
        }
        return false;
    }

    // A fault: the chip's work over, the flashing's requests refused with `e`, FlashEnd names it.
    [[nodiscard]] static constexpr std::uint32_t sumAt(std::size_t unit) {
        return sumsAt + static_cast<std::uint32_t>(unit * std::tuple_size_v<Sha256Sum>);
    }

    void fault(Stage         stage,
               std::uint32_t address,
               Error         e) {
        if(fault_) { return; }
        fault_
          = uc_log::probe::FlashFault{.address = address, .stage = stage, .pc = writer_.stuckPc()};
        error_ = e;
    }

    // A request's failure that ends the flashing's work (a plan or a verify whose hash failed twice).
    Failure failed(Stage         stage,
                   std::uint32_t address,
                   Error         e) {
        fault(stage, address, e);
        return failureOf(e);
    }

    // ---- constant content: a sector of one byte over and over (zlib's CRC-32 of 4096 copies of it)
    static constexpr std::array<std::uint32_t, 256> crcTable = [] {
        std::array<std::uint32_t, 256> t{};
        for(std::uint32_t i = 0; i != 256; ++i) {
            std::uint32_t c = i;
            for(unsigned b = 0; b != 8; ++b) { c = (c >> 1U) ^ (0xEDB8'8320U & (0U - (c & 1U))); }
            t[i] = c;
        }
        return t;
    }();

    static constexpr std::uint32_t fillCrc(std::uint8_t fill) {
        std::uint32_t c = 0xFFFF'FFFFU;
        for(std::uint32_t i = 0; i != sectorBytes; ++i) {
            c = crcTable[(c ^ fill) & 0xFFU] ^ (c >> 8U);
        }
        return ~c;
    }

    // The CRC is affine in the bytes of a message of one length: a fill of `b` is the fill of 0 and of each of b's
    // bits, XORed.
    static constexpr std::array<std::uint32_t, 9> fillBasis = [] {
        std::array<std::uint32_t, 9> f{};
        f[0] = fillCrc(0);
        for(unsigned i = 0; i != 8; ++i) {
            f[i + 1U] = fillCrc(static_cast<std::uint8_t>(1U << i)) ^ f[0];
        }
        return f;
    }();

    [[nodiscard]] static constexpr bool constantCrc(std::uint32_t crc) {
        for(unsigned b = 0; b != 256; ++b) {
            std::uint32_t c = fillBasis[0];
            for(unsigned i = 0; i != 8; ++i) {
                if((b & (1U << i)) != 0) { c ^= fillBasis[i + 1U]; }
            }
            if(c == crc) { return true; }
        }
        return false;
    }

    // zlib's CRC-32 of 4096 bytes 0xFF and 0x00 (computed with Python's zlib.crc32)
    static_assert(fillCrc(0xFF) == 0xF154'670AU && fillCrc(0x00) == 0xC71C'0011U);
    static_assert(constantCrc(fillCrc(0xA5)) && constantCrc(fillCrc(0x00))
                  && constantCrc(fillCrc(0xFF)));

    // Sectors whose CRCs are not those of one sector of one byte over and over.
    [[nodiscard]] static constexpr bool varied(std::span<std::uint32_t const> crcs) {
        if(crcs.empty()) { return false; }
        bool const same = std::ranges::all_of(crcs, [&](std::uint32_t c) { return c == crcs[0]; });
        return !same || !constantCrc(crcs[0]);
    }

    Cpu&   cpu_;
    Clock& clock_;
    Writer writer_;
    bool   chipReset_;

    std::uint16_t               owner_{};
    bool                        planning_{};
    bool                        ending_{};
    bool                        abandoned_{};
    Time                        lastRequest_{};   // the client's last request (silent())
    Bound                       silence_{};   // silenceOfPatiences times the flashing's patience
    std::array<Unit, unitsMost> units_{};
    Sha256Sum                   reverifySum_{};   // the sum of the unit verified again (sumsAt)
    std::array<StageRecord, stagesMost>    stages_{};
    std::optional<std::size_t>             lowest_{};
    Mask                                   lowestPresent_{};
    std::array<std::uint32_t, unitSectors> lowestCrcs_{};
    std::uint32_t                          first_{};
    std::uint16_t                          firstUnit_{noUnit};
    bool                                   firstWanted_{};
    bool                                   firstStaged_{};
    bool                                   firstProgrammed_{};
    bool                                   firstVerified_{};
    std::optional<InFlight>                call_{};
    std::optional<std::uint16_t>           reverify_{};
    bool                                   readable_{true};
    bool                                   laddered_{};
    bool                                   touched_{};
    bool                                   reopen_{};
    bool          climbAgain_{};   // the reopen behind a mismatch: the ladder again
    bool          callRetried_{};
    bool          hashRetried_{};
    Stage         failedStage_{};
    std::uint32_t failedAt_{};
    std::optional<uc_log::probe::FlashFault> fault_{};
    std::optional<uc_log::probe::FlashFault> lastMismatch_{};
    Error                                    error_{Error::timeout};
    bool                                     control_{};
    std::uint32_t                            sectors_{};
    std::uint32_t                            programmed_{};
    std::uint32_t                            erasedSectors_{};
    std::uint32_t                            erasedHalves_{};
    std::uint32_t                            erasedBlocks_{};
    std::uint32_t                            retries_{};
    std::uint32_t                            unitsProgrammed_{};
    std::uint32_t                            stageRetries_{};
    uc_log::probe::FlashTimes                times_{};
    std::optional<Time>                      lastWriteEnd_{};
    Time                                     idle_{};
};

}   // namespace KvasirProbe
