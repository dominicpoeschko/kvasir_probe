#pragma once
// Why this run of the probe began, for its clients (uc_log/probe/Wire.hpp, RunStart in every Welcome): the reset's
// kind, and what the run before it left behind - a panic's or a fault's record, or the health check it starved. A
// client tells its user with it whose restart that was and where to look.
//
// A Startup entry, listed in front of Runtime (Boot::Report behind it takes the records it logs) and so in front of
// Health::logReport(), which takes the starvation: it reads all three and takes none, so the log says what it always
// did. The boot guard's verdict - a restart the probe was asked for or made for itself (Guard::plannedReset) - and how
// many runs failed in a row come from the guard's own report, when the first client asks.
#include <chrono>
#include <cstdint>
#include <kvasir/Health/HealthRecords.hpp>
#include <kvasir/Port/ResetKind.hpp>
#include <kvasir/Runtime/FaultRecord.hpp>
#include <kvasir/Runtime/Panic.hpp>
#include <kvasir_probe/core/Wire.hpp>
#include <optional>
#include <string_view>

/// What the records of the run before said, read before anyone takes them (RunRecord).
struct KeptRun {
    KvasirProbe::ProbeTime lasted{};   // 0: the record does not say
    std::uint32_t          pc{};
    std::uint32_t code{};   // a panic's cause, a fault's CFSR, a starved check's name's hash
    KvasirProbe::RunEnded ended{};
    std::uint8_t          core{};
};

struct RunRecord {
    // The reset as the wire names it. `planned`: the run before said it would restart (the boot guard's verdict) - the
    // boot ROM's reboot is a watchdog timeout by its cause registers (kvasir/Port/ResetKind.hpp), and is none then.
    static constexpr KvasirProbe::StartedBy by(Kvasir::ResetKind kind,
                                               bool              planned) {
        using KvasirProbe::StartedBy;
        switch(kind) {
        case Kvasir::ResetKind::powerOn:  return StartedBy::powerOn;
        case Kvasir::ResetKind::brownOut: return StartedBy::brownOut;
        case Kvasir::ResetKind::external: return StartedBy::resetLine;
        case Kvasir::ResetKind::watchdogTimeout:
            return planned ? StartedBy::software : StartedBy::watchdog;
        case Kvasir::ResetKind::watchdogForced:
        case Kvasir::ResetKind::softwareRequest: return StartedBy::software;
        case Kvasir::ResetKind::debugger:        return StartedBy::debugger;
        case Kvasir::ResetKind::lowPower:
        case Kvasir::ResetKind::unknown:         return StartedBy::unknown;
        }
        return StartedBy::unknown;
    }

    static void runtimeInit() {
        using KvasirProbe::RunEnded;
        // a starved check first: what ended that run then is the policy for it, whatever record that left as well
        if(auto const starved = Kvasir::Health::lastStarvation.load()) {
            kept_ = {.lasted = std::chrono::milliseconds{starved->uptimeMs},
                     .pc     = 0,
                     .code   = starved->nameHash,
                     .ended  = RunEnded::starved,
                     .core   = 0};
        } else {
            kept_ = failureOf(Kvasir::Panic::lastPanic.load(), Kvasir::Fault::lastFault.load());
        }
    }

    /// The failure the two records tell. A processor fault leaves both: the fault handler writes its record and then ends
    /// in a panic "fault", whose pc is the handler's own call - the same for every fault. So the fault's record says where
    /// and what (its pc and CFSR), the panic's only how long the run had lasted.
    static constexpr KeptRun failureOf(std::optional<Kvasir::Panic::FullRecord> const& panic,
                                       std::optional<Kvasir::Fault::FullRecord> const& fault) {
        using KvasirProbe::RunEnded;
        KeptRun kept{};
        if(panic) {
            kept = {.lasted = std::chrono::microseconds{panic->timeUs()},
                    .pc     = panic->pc,
                    .code   = panic->cause,
                    .ended  = RunEnded::panic,
                    .core   = static_cast<std::uint8_t>(panic->core)};
        }
        bool const ofTheFault
          = !panic || panic->cause == static_cast<std::uint32_t>(Kvasir::Panic::Cause::fault);
        if(fault && ofTheFault) {
            kept.pc    = fault->pc;
            kept.code  = fault->cfsr;
            kept.ended = RunEnded::fault;
            kept.core  = static_cast<std::uint8_t>(
              (fault->flags >> Kvasir::Fault::FullRecord::coreShift) & 0xFU);
        }
        return kept;
    }

    /// What the Welcome says. `planned`, `failures`: the boot guard's (Guard::report()). `parts`: the names of the
    /// health checks, of which the starved one is found by its hash.
    template<typename Parts>
    static KvasirProbe::W::RunStart start(Kvasir::ResetKind kind,
                                          bool              planned,
                                          std::uint32_t     failures,
                                          Parts const&      parts) {
        using KvasirProbe::RunEnded;
        KvasirProbe::W::RunStart out{.by       = by(kind, planned),
                                     .before   = kept_.ended,
                                     .failures = failures,
                                     .core     = kept_.core,
                                     .pc       = kept_.pc,
                                     .code     = kept_.code,
                                     .part     = {},
                                     .lasted   = {}};
        if(kept_.ended == RunEnded::unknown && planned) { out.before = RunEnded::planned; }
        if(kept_.lasted != std::chrono::microseconds{}) { out.lasted = kept_.lasted; }
        if(kept_.ended == RunEnded::starved) {
            out.code = 0;
            for(std::string_view const part : parts) {
                if(Kvasir::Health::fnv1a(part) == kept_.code) { out.part = part; }
            }
        }
        return out;
    }

private:
    static inline constinit KeptRun kept_{};
};

static_assert(RunRecord::by(Kvasir::ResetKind::watchdogTimeout,
                            true)
                == KvasirProbe::StartedBy::software
              && RunRecord::by(Kvasir::ResetKind::watchdogTimeout,
                               false)
                   == KvasirProbe::StartedBy::watchdog);

// A fault's two records: its own says where, the panic behind it only how long the run had lasted.
static_assert([] {
    Kvasir::Panic::FullRecord panic{};
    panic.cause = static_cast<std::uint32_t>(Kvasir::Panic::Cause::fault);
    panic.pc    = 0x1000'0201;
    Kvasir::Fault::FullRecord fault{};
    fault.pc         = 0x1000'0400;
    fault.cfsr       = 0x0001'0000;
    fault.flags      = 1U << Kvasir::Fault::FullRecord::coreShift;
    auto const both  = RunRecord::failureOf(panic, fault);
    auto const alone = RunRecord::failureOf(panic, std::nullopt);
    // a panic of another cause is what ended the run, whatever fault record stands beside it
    panic.cause      = static_cast<std::uint32_t>(Kvasir::Panic::Cause::assertion);
    auto const other = RunRecord::failureOf(panic, fault);
    using KvasirProbe::RunEnded;
    return both.ended == RunEnded::fault && both.pc == 0x1000'0400 && both.code == 0x0001'0000
        && both.core == 1 && alone.ended == RunEnded::panic && alone.pc == 0x1000'0201
        && other.ended == RunEnded::panic && other.pc == 0x1000'0201
        && RunRecord::failureOf(std::nullopt, fault).ended == RunEnded::fault
        && RunRecord::failureOf(std::nullopt, std::nullopt).ended == RunEnded::unknown;
}());
