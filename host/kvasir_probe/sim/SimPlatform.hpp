#pragma once
// A probe's platform without a board: the two debug pins are kvasir_devices' simulated target (its test/swd/
// SimTarget.hpp and SimCore.hpp - an RP2350's debug port, dormant after power-up, a Cortex-M's access port for each
// core over one RAM, the chip's own access port), the reset line powers that target on again, and time is a counter
// the waits and the debug wire move (its transfers' clock periods, at the clock asked for) - the same in every run of a
// test. A program that people and printers talk to lets it follow the
// machine's clock instead (followClock), so that a wait's time and a profile's duration last what they say. For the
// host tests of the core and for probe_sim. What it is as a product - its settings, its images, its restarts - is
// SimProduct.hpp's; a restart is a new start of the core on the same platform (start()), the target running on.
#include <SimCore.hpp>
#include <SimRp2350.hpp>
#include <SimTarget.hpp>
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Swd/targets/Rp2350.hpp>
#include <kvasir_probe/core/Wire.hpp>
#include <kvasir_probe/sim/SimProduct.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <string_view>
#include <thread>

namespace KvasirProbe {

struct SimPlatform : SimProduct {
    using Phy = SwdSim::Target;

    static constexpr std::uint32_t ramBase{0x2000'0000};
    static constexpr std::uint32_t ramSize{0x0008'2000};   // an RP2350's 520 KiB
    /// The stream ring the tests are written against (Service::streamBytes); the board's is its image's free RAM.
    static constexpr std::size_t streamBytes{std::size_t{64} * 1024};

    /// The flash writer's switches of a Service on this platform (Service.hpp looks for the member; the probe's own
    /// platform has none and gets Flasher::tuning).
    Kvasir::Swd::Rp2350::FlashTuning flashTuning{};

    SwdSim::Ram                            ram{ramBase, ramSize};
    SwdSim::Core                           core0{ram};
    SwdSim::Core                           core1{ram};
    SwdSim::MemoryAccessPort<SwdSim::Core> port0{core0};
    SwdSim::MemoryAccessPort<SwdSim::Core> port1{core1};
    SwdSim::RpAccessPort                   rp{};
    SwdSim::Target                         target{};

    // ---- a target the probe can flash: core 0's access port on a simulated RP2350 (kvasir_devices test/swd/
    // SimRp2350.hpp: its boot ROM and routines, 2 MiB of flash, its own SRAM and core 0) instead of `ram` and `core0`;
    // core 1's still reaches `ram` and `core1`. Made by useFlashChip(), before the probe attaches.
    std::optional<SwdSim::Rp2350Chip>                           chip{};
    std::optional<SwdSim::MemoryAccessPort<SwdSim::Rp2350Chip>> chipPort{};

    /// With useFlashChip(): the chip's reset puts core 1's access port's TAR and CSW back to their reset values. That
    /// a watchdog reset reaches the access ports is not documented (RP2350 datasheet): a test that wants the probe to
    /// set them up again behind one asks for it.
    bool resetReachesPorts{};
    /// Chip resets that reached the access ports so (resetReachesPorts).
    std::uint32_t portResets{};

    SwdSim::Rp2350Chip& useFlashChip() {
        auto& made = chip.emplace();
        chipPort.emplace(made);
        // locked by a debug key as port0 is (lock())
        chipPort->enabled = [this] {
            return rp.debugEnabled() && !chipHeld && !chip->held() && !target.debugResetRequested();
        };
        // the chip's clocks count this platform's time
        made.time            = [this] { return timeNow(); };
        chipPort->refusesAll = [this] { return busFaults || time_ < lineLetGo_ + lineCoreLate; };
        target.add(Kvasir::Swd::Rp2350::Ap::core0, *chipPort);
        made.onChipReset = [this] {
            if(!resetReachesPorts) { return; }
            ++portResets;
            port1.tar = 0;
            port1.csw = SwdSim::MemoryAccessPort<SwdSim::Core>{core1}.csw;
        };
        return made;
    }

    /// Core 0 as its access port reaches it.
    SwdSim::Core& firstCore() { return chip ? chip->core : core0; }

    /// A word of the memory core 0's access port reaches, and the same written.
    [[nodiscard]] std::uint32_t memoryWord(std::uint32_t address) const {
        return chip ? chip->sramWord(address) : ram.word(address);
    }

    void setMemoryByte(std::uint32_t address,
                       std::uint8_t  value) {
        if(chip) {
            // outside the chip's SRAM: nowhere, as the RAM's own writeByte
            if(address >= SwdSim::Rp2350Chip::sramBase && address < SwdSim::Rp2350Chip::sramEnd) {
                chip->sram[address - SwdSim::Rp2350Chip::sramBase] = value;
            }
        } else {
            ram.writeByte(address, value);
        }
    }

    // ---- a stuck bus: every access through an access port answered WAIT until the chip is reset - by the reset line,
    // or (unless debugResetFrees is false) by the debug reset, CTRL/STAT.CDBGRSTREQ, which on an RP2350 resets the chip
    // but its SW-DP (datasheet 7.3.1, Table 560)
    bool busStuck{};
    bool debugResetFrees{true};
    bool lineFrees{true};   // false: a bus no reset frees
    /// A bus that refuses every access through either core's port (the access fault, DeviceEn 1) until the chip is
    /// reset, by the same two (debugResetFrees, lineFrees): as an RP2350 did on the bench behind an access that never
    /// ended and was given up (plans/kvasir_probe/FLASH_SPEED.md, the wedge).
    bool busFaults{};
    /// The reset line is not wired to the target: a pulse of it does nothing.
    bool lineWired{true};
    /// The chip held in a reset that does not end until the chip is reset, by the same two (debugResetFrees,
    /// lineFrees): CTRL/STAT.CDBGRSTACK 1 with no request, both cores' ports DeviceEn 0 - as an RP2350 showed on a board
    /// behind a reset by the line in the middle of a flashing and the flashing begun again at once (the debug reset
    /// freed it there). That was a watchdog trigger without the watchdog's tick (FLASH_SPEED.md, the wedge): with
    /// useFlashChip() the chip holds itself so too (SimRp2350.hpp held()); this switch holds any target.
    bool chipHeld{};
    /// The cores' access ports come out of a reset by the line with CSW.HNONSEC 1, and their memory refuses Non-secure
    /// accesses - as an RP2350 did on the bench (kvasir_devices targets/Rp2350.hpp, preferSecure).
    bool lineLeavesNonSecure{};
    /// Core 0's port refuses its memory accesses this long behind a reset by the line, DeviceEn 1: "its access port may
    /// refuse a moment longer than the debug port" (Service.hpp lineReset).
    std::chrono::microseconds lineCoreLate{};
    /// Core 1's port refuses its own registers (CSW, TAR) while set: nothing learnt of its DeviceEn.
    bool     core1RegistersRefused{};
    unsigned debugResets{};

    // ---- what a test looks at
    unsigned linePulses{};
    unsigned releases{};
    Millis   lastLow{};

    SimPlatform() {
        target.add(Kvasir::Swd::Rp2350::Ap::core0, port0);
        target.add(Kvasir::Swd::Rp2350::Ap::core1, port1);
        target.add(Kvasir::Swd::Rp2350::Ap::rp, rp);
        // a chip locked by a debug key refuses both cores' memory until its key is entered (lock())
        // a request of the debug reset (CTRL/STAT.CDBGRSTREQ) not taken back holds the chip's reset (RP2350 datasheet
        // 7.3.1, Table 560): both ports DeviceEn 0 meanwhile, as the held chip showed on a board
        port0.enabled = [this] { return portsEnabled(); };
        port1.enabled = [this] { return portsEnabled(); };
        // held by the platform's switch, or by the chip's own reset that never ends (SimRp2350.hpp, the tick)
        target.resetHeld       = [this] { return chipHeld || (chip && chip->held()); };
        port0.refusesAll       = [this] { return busFaults || time_ < lineLetGo_ + lineCoreLate; };
        port1.refusesRegisters = [this] { return core1RegistersRefused; };
        port1.refusesAll       = [this] { return busFaults; };
        target.accessTimeOf    = [this] { return busStuck ? stuckAccess : target.accessTime; };
        // a chip-level reset resets the PSM, and with it "the processor cold and warm reset domains" (RP2350 datasheet
        // 7.3.1, below Table 560): halting debug and the trace enables go with it (Cold reset, DDI0553B.y D1.2.37,
        // D1.2.39)
        target.onDebugReset = [this] {
            ++debugResets;
            resetOverTheWires();
        };
        // the rescue: the same reset ("DEBUGGER RESCUE", Table 560); the boot ROM then stops before it runs anything of
        // the flash (3.5.8)
        rp.onRescue = [this] { resetOverTheWires(); };
    }

    /// The chip with `key` installed in OTP: its debug locked until a host enters that key (RP2350 datasheet 3.5.9.2).
    void lock(Kvasir::Swd::Rp2350::DebugKey const& key) {
        rp.key          = key;
        rp.keyInstalled = true;
        rp.powerOn();
    }

    SimPlatform(SimPlatform const&)            = delete;
    SimPlatform& operator=(SimPlatform const&) = delete;

    Phy& phy() { return target; }

    /// Letting the line go is the chip's power-on reset: the debug port dormant again, both cores reset.
    void holdReset(bool held) {
        if(held && !held_) { heldSince_ = time_; }
        if(!held && held_ && !lineWired) {
            ++linePulses;
        } else if(!held && held_) {
            ++linePulses;
            busStuck  = busStuck && !lineFrees;
            busFaults = busFaults && !lineFrees;
            chipHeld  = chipHeld && !lineFrees;
            for(auto* const p : {&port0, &port1}) {
                p->reset();
                if(lineLeavesNonSecure) {
                    p->fixedCsw |= 1U << 30U;
                    p->refusesNonSecure = true;
                }
            }
            if(chipPort) { chipPort->reset(); }
            lastLow    = std::chrono::duration_cast<Millis>(time_ - heldSince_);
            lineLetGo_ = time_;
            target.powerOn();
            rp.powerOn();
            core0.coldReset();
            core1.coldReset();
            // the chip's reset: what a routine was doing stops, the ROM boots
            if(chip) {
                chip->core.loseColdState();
                chip->chipLevelReset();
            }
        }
        held_ = held;
    }

    void wait(std::chrono::microseconds time) {
        time_ += time;
        if(clockFrom_) {
            std::this_thread::sleep_for(time);
        }   // the probe is busy that long, as on a board
    }

    /// Where a board feeds its watchdog (Platform::keepAlive). A test calls it too where a board's loop feeds, and
    /// holds longestUnfed() - the longest time between two calls, by this clock - against a bound.
    /// It does not move the clock: the wire's time is folded in as a look at the clock folds it, without the step a
    /// look adds.
    void keepAlive() {
        auto const wire = wireTime();
        if(!clockFrom_) { time_ += wire; }
        longestUnfed_ = std::max(longestUnfed_, time_ - lastFed_);
        lastFed_      = time_;
    }

    [[nodiscard]] std::chrono::microseconds longestUnfed() const { return longestUnfed_; }

    /// Every look at the clock moves it: two events never carry the same time. And the counter moves by what the
    /// debug wire's transfers since the last look take (the machine's clock has them already). The probe's time is
    /// since its start.
    ProbeTime now() {
        auto const wire = wireTime();
        time_ += std::chrono::microseconds{1} + (clockFrom_ ? std::chrono::microseconds{} : wire);
        if(clockFrom_) {
            time_ = std::max(time_,
                             std::chrono::duration_cast<std::chrono::microseconds>(
                               std::chrono::steady_clock::now() - *clockFrom_));
        }
        return std::chrono::duration_cast<ProbeTime>(time_ - startedAt_);
    }

    /// The probe starts again (restartDue()): the image SimProduct says, its time from 0, another nonce. The target
    /// is not touched, and its pins are let go as a probe's are while it starts.
    void start() {
        startImage();
        startedAt_ = time_;
        cap_       = fastestKiloHertz * mp_units::si::kilo<mp_units::si::hertz>;
        ++bootNonce;
    }

    /// Time moves on by itself (an image that never came up waits for nobody): for whoever runs the core.
    /// Where time follows the machine's clock (followClock), it is that much ahead of it from here on.
    void pass(std::chrono::microseconds time) {
        time_ += time;
        if(clockFrom_) { *clockFrom_ -= time; }
    }

    /// From here on time is the machine's clock (never behind what it was), and a wait lasts. Not for a test: its
    /// time is the counter.
    void followClock() { clockFrom_ = std::chrono::steady_clock::now() - time_; }

    /// As the board's: the Phy's clock set anew, so what the Dap halved since is undone.
    KiloHertz limitSpeed(KiloHertz cap) {
        cap_       = cap;
        slowestCap = std::min(slowestCap, cap);
        target.fastest();
        ++speedLimits;
        return speed();
    }

    /// The fastest clock, halved as often as the target's Phy was slowed, and never above the cap.
    [[nodiscard]] KiloHertz speed() const {
        namespace si = mp_units::si;
        return std::min(cap_, (fastestKiloHertz >> target.clockSteps) * si::kilo<si::hertz>);
    }

    unsigned  speedLimits{};   // limitSpeed() calls
    KiloHertz slowestCap{fastestKiloHertz * mp_units::si::kilo<mp_units::si::hertz>};   // of them

    /// This platform's time without a look at the clock (which would move it): what now() would fold in included.
    [[nodiscard]] SwdSim::Rp2350Chip::Nanoseconds timeNow() const {
        namespace si      = mp_units::si;
        using Nanoseconds = SwdSim::Rp2350Chip::Nanoseconds;
        if(clockFrom_) {
            return std::chrono::duration_cast<Nanoseconds>(std::chrono::steady_clock::now()
                                                           - *clockFrom_);
        }
        // the wire's periods since the last look, at the clock they ran at: a clock of n kHz makes n periods in 1 ms
        KiloHertz const     clock = std::min(cap_, fastestKiloHertz * si::kilo<si::hertz>);
        std::uint64_t const periodsInMillisecond{clock.numerical_value_in(si::kilo<si::hertz>)};
        Nanoseconds const   sinceLook = (target.elapsed() - wirePeriods_)
                                      * Nanoseconds{std::chrono::milliseconds{1}}
                                      / std::max<std::uint64_t>(periodsInMillisecond, 1U);
        return std::chrono::duration_cast<Nanoseconds>(time_) + Nanoseconds{wireNanoseconds_}
             + sinceLook;
    }

    void releaseTarget() { ++releases; }

    /// A test's to set: another number is another run of the probe.
    std::uint32_t bootNonce{0x0B00'7001};

    [[nodiscard]] std::uint32_t nonce() const { return bootNonce; }

private:
    static constexpr std::uint32_t fastestKiloHertz{50'000};
    static constexpr unsigned      stuckAccess{
      4'000'000'000U};   // clock periods: an access that never ends

    // The debug reset's and the rescue's: the whole chip but its debug port.
    void resetOverTheWires() {
        if(debugResetFrees) {
            busStuck  = false;
            busFaults = false;
            chipHeld  = false;
        }
        rp.powerOn();
        core0.coldReset();
        core1.coldReset();
        if(chip) {
            chip->core.loseColdState();
            chip->chipLevelReset();
        }
    }

    // The time of the clock periods the target counted since the last look (each of the fastest clock's, at the
    // clock asked for: SimTarget halves the clock by doubling its periods), whole microseconds; the rest is kept.
    // Both cores' ports may issue accesses: debug not locked by a key, the chip in no reset held.
    [[nodiscard]] bool portsEnabled() const {
        return rp.debugEnabled() && !chipHeld && !(chip && chip->held())
            && !target.debugResetRequested();
    }

    std::chrono::microseconds wireTime() {
        namespace si            = mp_units::si;
        std::uint64_t const now = target.elapsed();
        std::uint64_t const kHz
          = std::min(cap_.numerical_value_in(si::kilo<si::hertz>), fastestKiloHertz);
        wireNanoseconds_ += (now - wirePeriods_) * 1'000'000U / std::max<std::uint64_t>(kHz, 1U);
        wirePeriods_     = now;
        auto const whole = wireNanoseconds_ / 1000U;
        wireNanoseconds_ -= whole * 1000U;
        return std::chrono::microseconds{static_cast<std::int64_t>(whole)};
    }

    std::chrono::microseconds                            time_{};
    std::optional<std::chrono::steady_clock::time_point> clockFrom_{};
    std::chrono::microseconds                            heldSince_{};
    std::chrono::microseconds                            lineLetGo_{};
    std::uint64_t                                        wirePeriods_{};
    std::uint64_t                                        wireNanoseconds_{};
    std::chrono::microseconds                            lastFed_{};
    std::chrono::microseconds                            longestUnfed_{};
    std::chrono::microseconds                            startedAt_{};
    KiloHertz cap_{fastestKiloHertz * mp_units::si::kilo<mp_units::si::hertz>};
    bool      held_{};
};

}   // namespace KvasirProbe
