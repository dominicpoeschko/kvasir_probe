#pragma once
// The image's config header (CMakeLists.txt, CONFIG_HEADER): the probe's own log and its clocks. Two cores log: each
// its own rings (uc_log TwoCores), and the log's time is the timer both read alike.
#include "chip/rp_common/DebuggerPresent.hpp"

#include <chip/rp_common/PinConfig.hpp>
#include <chip/rp_common/Sio.hpp>
#include <uc_log/RttLog.hpp>

namespace uc_log {
// 6 KiB a core: what the image left once flash, update, USB and the status page were in (the link refused 8 KiB by
// 1.1 KB); the probe's own lines are few, the target's log goes through the Bridges, not these rings.
static constexpr auto rttThreadBufferSize = 6144;
static constexpr auto rttIsrBufferSize    = 2048;

template<>
struct ComBackend<uc_log::Tag::User>
  : public uc_log::RttLog<Kvasir::Chip::DebuggerPresent,
                          uc_log::RingLayout<uc_log::TwoCores<Kvasir::Sio::CpuId>>,
                          uc_log::Rings<rttThreadBufferSize, rttIsrBufferSize>,
                          uc_log::IsrPolicy::MaskedRecord> {};
}   // namespace uc_log

#include <chip/rp_common/Timer.hpp>
#include <uc_log/LogClock.hpp>

namespace HW {
// clk_sys. SWCLK is this over the SWD machines' cycles a bit (three: 50 MHz, the fastest an RP2350's debug port
// takes - RP2350 datasheet Table 1687, "SWCLK pin characteristics": fSWCLK 50 MHz at most) and a whole divider
// (HWConfig.hpp, SwdConfig); the W5500's bus is this over four.
static constexpr auto clockSpeedValue = 150'000'000;
static constexpr auto crystalSpeed    = 12'000'000;

// TIMER0: one clock for both cores (a SysTick is its core's own), and the time the probe stamps what it sends with.
struct TimerClockConfig {
    static constexpr unsigned instance    = 0;
    static constexpr auto     tickClockHz = crystalSpeed;   // clk_ref runs from the crystal
};

using TimerClock = Kvasir::Timer::TimerClockBase<TimerClockConfig>;
}   // namespace HW

namespace uc_log {
template<>
struct LogClock<uc_log::Tag::User> : public HW::TimerClock {};
}   // namespace uc_log
