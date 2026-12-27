#pragma once
// The probe's platform on its board (core/Service.hpp, the Platform concept): the debug wire is the PIO Phy, the
// target's reset line a pin, time the timer both cores read. Core 0's, like everything the Probe touches. What it is as
// a product - its settings, its restart, its updates - is BoardProduct.hpp's.
#include "ApplicationConfig.hpp"
#include "BoardProduct.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmake_git_version/version.hpp>
#include <cstddef>
#include <cstdint>
#include <kvasir/Runtime/StackUsage.hpp>
#include <kvasir_probe/core/CmsisDap.hpp>
#include <kvasir_probe/core/Service.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <string_view>

/// A kept image that fails at every start (BoardProduct.hpp).
template<>
struct Kvasir::BootGuard::LimitReaction<Kvasir::Tag::User> {
    using type = OnLimit::Call<&BoardProduct::leaveCrashingImage<::Runtime::Guard>>;
};

class BoardPlatform {
public:
    using Phy = SwdPhy;

    /// After the Startup: it drew this run's number (BootNonce), and core 1 has the random number generator since; the
    /// serial is ProbeSerial's, the one the USB device names too.
    BoardPlatform()
      : serial_{ProbeIdentity::serial()}
      , nonce_{BootNonce::value()}
      , boot_{Kvasir::Bootrom::bootInfo()}
      , trial_{boot_.trialBoot()}
      , slot_{boot_.partition} {
        logBoot();
    }

    BoardPlatform(BoardPlatform const&)            = delete;
    BoardPlatform& operator=(BoardPlatform const&) = delete;

    Phy& phy() { return phy_; }

    /// Low, or not driven: the line is the target's (its own pull-up, its own reset sources), and a probe on another
    /// supply than its target never drives a level into it.
    static void holdReset(bool held) {
        if(held) {
            apply(makeOutput(HW::Pin::target_reset{}));
        } else {
            apply(makeInput(HW::Pin::target_reset{}));
        }
    }

    /// The Probe's waits are part of a request (a reset line held, a pause before an attach): the core serves nobody
    /// else meanwhile, which is why the Service bounds them.
    static void wait(std::chrono::microseconds time) { Clock::delay(time); }

    /// Between two requests carried out in one turn of the loop, and in front of the end of a flashing whose client
    /// left: the supervisor's turn, as the loop has it (it feeds the watchdog while core 1's checks beat). The longest
    /// the watchdog waits is one of them, which the asserts below hold against its time.
    static void keepAlive() { Health::service(); }

    [[nodiscard]] static KvasirProbe::ProbeTime now() {
        return std::chrono::duration_cast<KvasirProbe::ProbeTime>(Clock::now().time_since_epoch());
    }

    /// A cap above every clock the Phy has asks for its fastest, one below a kilohertz for its slowest.
    KvasirProbe::KiloHertz limitSpeed(KvasirProbe::KiloHertz cap) {
        namespace si      = mp_units::si;
        auto const wanted = std::clamp<std::uint32_t>(
          cap.numerical_value_in(si::kilo<si::hertz>),
          1U,
          inWireUnit(Phy::fastestClock).numerical_value_in(si::kilo<si::hertz>));
        static_cast<void>(phy_.limit(Kvasir::Units::hertz(wanted * 1000U)));
        return speed();
    }

    [[nodiscard]] static KvasirProbe::KiloHertz speed() { return inWireUnit(Phy::clock()); }

    static void releaseTarget() { Phy::release(); }

    [[nodiscard]] std::uint32_t serial() const { return serial_; }

    [[nodiscard]] std::uint32_t nonce() const { return nonce_; }

    [[nodiscard]] static std::string_view build() { return CMakeGitVersion::fullVersion; }

    /// Why this run began (RunRecord.hpp), for every Welcome. An image that began on trial was started by the update that
    /// brought it: the note of that planned restart is the image's before it, in its layout, and no record of this one's
    /// guard - which would leave the boot ROM's reboot, a watchdog timeout by its cause registers, as what started it.
    [[nodiscard]] KvasirProbe::W::RunStart runStart() const {
        auto const& guard = Runtime::Guard::report();
        return RunRecord::start(Kvasir::PM::resetKind(),
                                boot_.trialBoot()
                                  || guard.verdict == Kvasir::BootGuard::Verdict::planned,
                                guard.state.consecutive,
                                std::array{NetLinkHealth::name, NetLoopHealth::name});
    }

    /// The board's part of a Health request's answer: core 1's loop, the debug wires' driver, both stacks.
    static void healthInto(KvasirProbe::W::ProbeHealth& health) {
        health.netTurns       = Bridges::netTurns.load(std::memory_order_relaxed);
        health.burstsTimedOut = Phy::timeouts();
        health.samplesLost    = Phy::samplesLost();
        health.dmaStuck       = Phy::channelsStuck();
        auto const stack      = [&](std::size_t used, std::size_t size) {
            health.stacks.push_back(
              KvasirProbe::W::StackUse{.used = static_cast<std::uint32_t>(used),
                                       .size = static_cast<std::uint32_t>(size)});
        };
        stack(Kvasir::StackUsage::size() - Kvasir::StackUsage::free(), Kvasir::StackUsage::size());
        stack(Core1::stackHighWater(), Core1::stackSize());
    }

    // ---- the product (core/Product.hpp)
    struct FeedWatchdog {
        static void now() { Health::service(); }
    };

    using Slot = BoardProduct::FlashSlot<FeedWatchdog>;

    /// Read once, by the Startup entry in front of core 1's.
    [[nodiscard]] static std::optional<KvasirProbe::StoredSettings> loadSettings() {
        return BoardProduct::Settings::loaded();
    }

    static bool storeSettings(KvasirProbe::StoredSettings const& stored) {
        return static_cast<bool>(BoardProduct::SettingsStore::store(stored));
    }

    [[nodiscard]] static KvasirProbe::W::ProbeSettings defaultSettings() {
        KvasirProbe::W::ProbeSettings settings{};
        settings.hostname     = ProbeIdentity::madeName();   // the name made of its serial number
        settings.mode         = KvasirProbe::AddressMode::dhcp;
        settings.prefix       = 24;
        settings.swdClockMost = inWireUnit(Phy::fastestClock);
        return settings;
    }

    /// The name only (core 1 gives it to the stack's DHCP and mDNS): the address is DHCP's until Kvasir::Net takes its IP
    /// configuration at run time (NetCfg::ipConfig is a constant), so a fixed address is stored and not run.
    [[nodiscard]] static bool applies(KvasirProbe::SettingField field) {
        return field == KvasirProbe::SettingField::hostname;
    }

    /// The stream ring (Service::streamBytes): what a client can be behind before the pump holds the target's log
    /// back. Its need is a USB host's: it took the stream up to 146 ms late under load (THROUGHPUT.md 7.3), at
    /// 380 KB/s 55.5 KB and at the 15 000 rec/s rate (~460 KB/s, 9.3) 67 KB - 68 KiB holds that with ~2.4 KiB over,
    /// the image whose hot code is in RAM (release). The others run their code from flash and keep 104 KiB. A fixed
    /// size with its need stated, no longer what the image has left: the RAM a change gives back goes to the hot code
    /// and the 20 KiB reserve that core 0's MIN_STACK_SIZE holds (CMakeLists.txt) - a growth past it fails the link
    /// there -, not here (but for 2 KiB of it, 70 -> 68 on 2026-12-26: release had 36 bytes left; what the map calls free
    /// is the linker's alignment margin, 1/256 of the RAM). Flash step 2's units table and state (5 480 B) are in that budget.
#ifdef KVASIR_HOT_FUNCS_RAM
    static constexpr std::size_t streamBytes{std::size_t{68} * 1024};
#else
    static constexpr std::size_t streamBytes{std::size_t{104} * 1024};
#endif

    /// The longest a restart waits for the clients' last bytes: a LAN's round trip is a millisecond, a host's USB poll
    /// one frame; what is still not out by then belongs to a peer that does not take it.
    static constexpr std::chrono::milliseconds restartFlushMost{500};

    /// Through the SDK's announced reset, so that the next boot's report says "planned"; an update into the image
    /// sealed in the other partition, on trial (a flash update boot). An image on trial that a client restarts runs
    /// again, on trial: a normal boot would leave it for the one before (RP2350 datasheet 5.1.17 step 4), so it is a
    /// flash update boot of its own partition. The clients' last bytes - the answer to the
    /// request that restarts it, an update's Commit reply - out first: core 0 has them in the Bridges, core 1 still
    /// carries them on to the peers (core/Bridge.hpp "A restart's last bytes"); the watchdog fed meanwhile.
    [[noreturn]] void restart(KvasirProbe::Restart why) {
        // said first: the flush wait below gives the printer the time to read it before the RAM goes
        if(auto const target = slot_.target(); why == KvasirProbe::Restart::update && target) {
            UC_LOG_I("restart: an update, into slot {} on trial (slot {} runs now)",
                     *target,
                     runningSlot());
        } else if(trial_) {
            UC_LOG_I("restart: {} - the image of slot {} again, on trial from the start",
                     why,
                     runningSlot());
        } else {
            UC_LOG_I("restart: {} - the image of slot {} again", why, runningSlot());
        }
        auto const until = Clock::now() + restartFlushMost;
        while(!(Bridges::control.carriedOut() && Bridges::stream.carriedOut())
              && Clock::now() < until)
        {
            Health::service();
        }
        Runtime::Guard::plannedReset();
        if(auto const target = slot_.target(); why == KvasirProbe::Restart::update && target) {
            Kvasir::Bootrom::rebootFlashUpdate(Kvasir::Flash::xipBase
                                               + BoardProduct::partitionStart[*target]);
        }
        if(trial_) {
            Kvasir::Bootrom::rebootFlashUpdate(Kvasir::Flash::xipBase
                                               + BoardProduct::partitionStart[runningSlot()]);
        }
        Kvasir::Bootrom::reboot();
    }

    /// A normal boot: the boot ROM leaves an image on trial that was not bought for the one before it.
    [[noreturn]] static void fallBack() {
        UC_LOG_W(
          "restart: fall back - this image on trial was not kept within {} (no client, or its buy "
          "failed), the one before it again",
          trialTime());
        auto const until = Clock::now() + BoardProduct::sayTime;
        while(Clock::now() < until) { Health::service(); }
        Runtime::Guard::plannedReset();
        Kvasir::Bootrom::reboot();
    }

    /// The boot guard's verdict on the run before: whatever was not announced as planned, the supply's going too.
    [[nodiscard]] static bool startedUnplanned() {
        return Runtime::Guard::report().verdict != Kvasir::BootGuard::Verdict::planned;
    }

    [[nodiscard]] bool onTrial() const { return trial_; }

    bool buy() {
        if(!trial_) { return true; }
        auto const answer = Kvasir::Bootrom::explicitBuy(slot_.scratch());
        if(answer == 0) {
            trial_ = false;
            UC_LOG_I("update: slot {} bought - it is the image from now on", runningSlot());
        } else {
            UC_LOG_W("update: the buy of slot {} failed (boot ROM answer {}) - still on trial",
                     runningSlot(),
                     answer);
        }
        return !trial_;
    }

    /// The core's own. The boot ROM enters an image on trial under a watchdog of 16.7 s (RP2350 datasheet 5.1.17);
    /// main's Health::holdOff() stops it and the supervisor's own takes over. A hang on trial is still a watchdog reset,
    /// and the boot after it a normal one, which an image on trial loses (5.1.17 step 4).
    [[nodiscard]] static std::chrono::milliseconds trialTime() { return std::chrono::seconds{60}; }

    [[nodiscard]] std::uint8_t runningSlot() const { return boot_.partition == 1 ? 1 : 0; }

    Slot& updateSlot() { return slot_; }

private:
    // One line of how the boot ROM started this run (BOOT_INFO, RP2350 datasheet 5.4.8.17, word 0 = 0xttppbbdd): which
    // slot, which boot type, on trial or not - so a log tells an update's boot from an ordinary one by itself.
    void logBoot() const {
        auto const type
          = static_cast<std::uint8_t>(boot_.bootType & ~Kvasir::Bootrom::BootInfo::typeChainedFlag);
        std::string_view const typeName
          = type == Kvasir::Bootrom::BootInfo::typeNormal      ? "normal"
          : type == Kvasir::Bootrom::BootInfo::typeFlashUpdate ? "flash update"
          : type == Kvasir::Bootrom::BootInfo::typeRamImage    ? "RAM image"
          : type == Kvasir::Bootrom::BootInfo::typeBootsel     ? "BOOTSEL"
                                                               : "other";
        UC_LOG_I(
          "boot: slot {} (partition {:#04x}), a {} boot (type {:#04x}), {} (TBYB flags {:#04x}){}",
          runningSlot(),
          boot_.partition,
          typeName,
          boot_.bootType,
          trial_ ? std::string_view{"on trial"} : std::string_view{"not on trial"},
          boot_.tbybAndUpdate,
          boot_.valid ? std::string_view{} : std::string_view{" - the boot ROM gave no BOOT_INFO"});
    }

    // A clock of the Phy in the wire's unit, rounded up: a cap of what speed() said never asks for a slower clock than
    // the one it said it of (16 667 kHz for 16.67 MHz; 16 666 would be the next one down).
    [[nodiscard]] static constexpr KvasirProbe::KiloHertz inWireUnit(Kvasir::Units::Hertz clock) {
        namespace si = mp_units::si;
        return ((clock.numerical_value_in(si::hertz) + 999U) / 1000U) * si::kilo<si::hertz>;
    }

    Phy                       phy_{};
    std::uint32_t             serial_;
    std::uint32_t             nonce_;
    Kvasir::Bootrom::BootInfo boot_;
    bool                      trial_;
    Slot                      slot_;
};

static_assert(KvasirProbe::Platform<BoardPlatform>);

// The watchdog against the longest core 0 goes without a feed by design: one request - the loop feeds, and so does the
// Service between two requests and in front of a flashing's end (keepAlive above), however many a turn carries out.
// Of the requests a reset by the line - the line held low, then the port brought up and the core read, each for its
// time and for one try more, and a try is an attach at worst: Dap's attempts, each with every poll of a power-up that
// never comes. Counted at the Phy's slowest clock, a transfer taken as 64 clock periods (it has 46, and what a record
// adds).
namespace BoardChecks {
using Service = KvasirProbe::Service<BoardPlatform>;
using Dap     = Service::Dap;

inline constexpr std::chrono::nanoseconds slowestTransfer{
  64LL * 1'000'000'000LL * SwdPhy::Link::cyclesPerBit * SwdPhy::Link::maxDivider
  / HW::clockSpeedValue};
// What the Dap waits for a busy port past its tries, by the probe's clock (Dap.hpp): its budget for a turn and the
// patience of the access that spends the last of it - in every bound below.
inline constexpr auto waitedMost
  = std::chrono::duration_cast<std::chrono::nanoseconds>(Dap::waitBudget + Dap::waitPatience);
// a debug key, when a client gave one, is entered at every bring-up: a reset, then 128 pushes, an AP write each (a
// transfer, and a SELECT write before the first)
inline constexpr auto longestAttach
  = slowestTransfer * ((Dap::attachAttempts * (Dap::powerUpPolls + 100LL)) + 1 + 128 + 2);

static_assert(
  Service::lineLowMax + Service::lineAttachTime + Service::lineCoreTime + 2 * longestAttach
      + waitedMost
    < WatchdogConfig::overrunTime,
  "a reset by the line can outlast the watchdog at the debug wire's slowest clock: a smaller "
  "HW::SwdConfig::maxDivider, or a longer WatchdogConfig::overrunTime");

// And of a reset of the whole chip over the two debug wires (Service::wireReset), behind its keepAlive - the port
// brought up in front of that is one attach: the debug reset asked for (its request written and taken back,
// Dap::powerUpPolls polls of the acknowledge each way) or the RP-AP's rescue, then the chip looked at as behind the line
// above.
static_assert(
  Service::lineAttachTime + Service::lineCoreTime + 2 * longestAttach
      + slowestTransfer
          * static_cast<std::int64_t>((2U * Service::dapAccessTransfers) + (2U * Dap::powerUpPolls))
      + waitedMost
    < WatchdogConfig::overrunTime,
  "a reset over the debug wires can outlast the watchdog: a smaller HW::SwdConfig::maxDivider, or "
  "a longer WatchdogConfig::overrunTime");

// And of a flashing's longest step (core/Flasher.hpp): no flash request and no step of the loop waits for an erase or
// a program, the longest of them (an open() of the writer) ends by its deadline on the probe's clock (longestStep),
// then the step under way and the closing reset behind it, at the slowest clock.
using Flash = Service::Flash;
static_assert(
  std::chrono::duration_cast<std::chrono::nanoseconds>(Flash::longestStep + Flash::closeTime)
      + slowestTransfer * (Flash::stepTransfers() + Flash::endTransfers()) + waitedMost
    < WatchdogConfig::overrunTime,
  "a flashing's step can outlast the watchdog: a shorter Flasher::requestTime, a smaller "
  "HW::SwdConfig::maxDivider, or a longer WatchdogConfig::overrunTime");

// And of a CMSIS-DAP host's (core/CmsisDap.hpp): a packet's commands end by its deadline on the probe's clock, then the
// transfer under way and its idle cycles; a hand-over of the wire between that host and the probe's own sessions
// (Service.hpp, the guest) at most one reattach and its own transfers. keepAlive() comes between the two.
static_assert(std::chrono::duration_cast<std::chrono::nanoseconds>(KvasirProbe::Cmsis::packetTime)
                  + slowestTransfer * KvasirProbe::Cmsis::transfersPastDeadline
                < WatchdogConfig::overrunTime,
              "a CMSIS-DAP packet can outlast the watchdog: a shorter Cmsis::packetTime, a smaller "
              "HW::SwdConfig::maxDivider, or a longer WatchdogConfig::overrunTime");
static_assert(
  slowestTransfer * static_cast<std::int64_t>(Service::guestTurnTransfers) + longestAttach
      + waitedMost
    < WatchdogConfig::overrunTime,
  "a hand-over of the wire to or from a CMSIS-DAP host can outlast the watchdog: a smaller "
  "HW::SwdConfig::maxDivider, or a longer WatchdogConfig::overrunTime");
// And of the freeing of a stuck target (Service::freeStuck), up to its keepAlive in the middle: the debug reset (its
// request written as an access, Dap::powerUpPolls polls of the acknowledge each way, the request taken back), the
// attach behind it and the SRAM read; behind the keepAlive the reset line, as a Reset by the line above.
static_assert(
  slowestTransfer
        * static_cast<std::int64_t>((2U * Service::dapAccessTransfers) + (2U * Dap::powerUpPolls)
                                    + Service::dapAccessTransfers)
      + longestAttach + waitedMost
    < WatchdogConfig::overrunTime,
  "freeing a stuck target can outlast the watchdog: a smaller HW::SwdConfig::maxDivider, or a "
  "longer WatchdogConfig::overrunTime");
}   // namespace BoardChecks
