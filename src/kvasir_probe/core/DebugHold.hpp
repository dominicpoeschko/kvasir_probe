#pragma once
// What the probe did with the target's halting debug enable (DHCSR.C_DEBUGEN) - for its diagnostics page, not its wire.
//
// Kvasir firmware reads C_DEBUGEN as "a debugger is attached": a reset it announces is waited for only with it set, its
// MPU image protection is on only without it. So the probe holds the bit while the target is in use (a session
// attached, a client away read for) and gives it back when the last use ends (Service.hpp, "halting debug"); the
// design and the bench evidence: plans/kvasir_probe/DEBUG_ENABLE.md in kvasir_work.
#include "kvasir_probe/core/Wire.hpp"

#include <cstdint>
#include <optional>

namespace KvasirProbe {

struct DebugState {
    /// C_DEBUGEN held now for a use of the target.
    bool held{};
    /// C_DEBUGEN of core 0 as the beginning of the last use found it (nullopt: no use yet) - a 1 found is what a client
    /// before left behind (a guest, an earlier run of the probe that ended unplanned).
    std::optional<bool> found{};
    /// Writes that set it: at an attach, behind a reset that cleared it.
    std::uint32_t sets{};
    /// Ends of a use that cleared it, and the ones that left it on a core somebody halted (or steps, or masks the
    /// interrupts of).
    std::uint32_t clears{};
    std::uint32_t keptHalted{};
    /// When the last use ended.
    std::optional<ProbeTime> releasedAt{};

    bool operator==(DebugState const&) const = default;
};

}   // namespace KvasirProbe
