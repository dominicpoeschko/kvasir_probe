#pragma once
// A probe that crashes on purpose: the test image of the way back from a crash loop, and of what a printer makes of a
// probe that goes away under it (CMake options PROBE_CRASH and PROBE_CRASH_LOOP; off, and nothing of it in an image
// without them). When it crashes is decided here, how is the firmware's (main.cpp).
#include <chrono>
#include <cstdint>
#include <string_view>

namespace KvasirProbe {

enum class CrashKind : std::uint8_t {
    none,
    panic,    // core 0 panics
    fault,    // core 0 reads where nothing answers
    hang,     // core 0's loop stands still
    netHang   // core 1's loop stands still
};

constexpr std::string_view describe(CrashKind kind) {
    switch(kind) {
    case CrashKind::none:    return "none";
    case CrashKind::panic:   return "a panic";
    case CrashKind::fault:   return "a bus fault";
    case CrashKind::hang:    return "core 0's loop stands still";
    case CrashKind::netHang: return "core 1's loop stands still";
    }
    return "?";
}

/// One run of the test image.
struct CrashTest {
    using Seconds = std::chrono::duration<std::uint32_t>;

    /// In a loop: this long after each start. Long enough for the start's lines to leave, short of a healthy run.
    static constexpr Seconds loopAfter{5};
    /// Once: this long after a start that follows no failure - a printer is at work by then.
    static constexpr Seconds onceAfter{60};
    /// A loop ends here, whether there was a way back or not: a probe that crashes for good takes no update. Above the
    /// boot guard's limit, at which the probe leaves such an image.
    static constexpr std::uint16_t loopEnds = 6;

    CrashKind kind{};
    bool      loop{};
    /// The image runs on trial: it behaves, or it would never be kept.
    bool onTrial{};
    /// The runs before this one that ended in a failure, in a row (Kvasir::BootGuard).
    std::uint16_t failedBefore{};

    /// How long after the start this run crashes; zero: it does not.
    [[nodiscard]] constexpr Seconds crashesAfter() const {
        if(kind == CrashKind::none || onTrial) { return Seconds{}; }
        if(loop) { return failedBefore < loopEnds ? loopAfter : Seconds{}; }
        return failedBefore == 0 ? onceAfter : Seconds{};
    }

    template<typename Rep,
             typename Period>
    [[nodiscard]] constexpr bool due(std::chrono::duration<Rep,
                                                           Period> sinceStart) const {
        auto const after = crashesAfter();
        return after != Seconds{} && sinceStart >= after;
    }
};

}   // namespace KvasirProbe
