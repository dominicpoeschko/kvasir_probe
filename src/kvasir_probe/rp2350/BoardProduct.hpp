#pragma once
// The probe as a product on its board (kvasir_probe/core/Product.hpp): its settings in a CellStore at the end of the
// flash, its restart through the SDK's announced reset (the boot report says "planned"), and its updates into the
// other partition of an A/B pair with try-before-you-buy - the blocks of test_examples' 199_tbyb_ab_update: a sector
// at a time with Bootrom::flashErase / flashWrite, sealed with Picobin::sealOf() (TBYB, a version above the running
// image's), launched with Bootrom::rebootFlashUpdate(), kept with Bootrom::explicitBuy().
//
// Run on the board (the WIZnet board, 2026-12-03): settings and the restart; what else a board has to show is listed in
// the probe's README ("The probe's own firmware").
//
// The flash: the partition table in sector 0 (rp2350/partition_table.bin, made by picotool from
// partition_table.json), A in sectors 2..255, B in 256..508, sector 509 free, the settings in 510..511 - a flash of
// 2 MiB, the smallest a board has: the WIZnet board's is 2048 KiB (`picotool info -d` in BOOTSEL, 2026-12-03; its OTP
// FLASH_DEVINFO is not programmed, CS0_SIZE reads the 16 MiB default, RP2350 datasheet 13.10 FLASH_DEVINFO). The
// first layout assumed 4 MiB: a flash of 2 MiB answers an offset past its end at that offset less 2 MiB, so the
// update's writes into B went onto the table and A's first sector, and the probe came up in BOOTSEL. On a larger
// flash the rest stays unused. Sector 509 stays out of the table: picotool keeps the last three sectors free of one
// (RP2350-E10, datasheet D.2.1: on an A2 boot ROM a UF2 dropped onto the drive erases the last sector, which is then
// the settings' second - they fall back to the defaults, as for any damaged cell). The table is not written by the
// firmware: it goes on with picotool (`picotool partition create` + load) or a probe flash of the table and the image
// in A, once per board. Without it the probe runs as a plain image: it keeps its settings and restarts, and refuses
// an update (Status::unsupported).
//
// Every flash write of the update waits on core 1 (the boot ROM's flash calls take XIP away; the SDK's flash
// operations hold core 1 off flash meanwhile): the network stands for an erase's and a sector's program time, and a
// Commit reads the whole image back for its check value and seals it (SHA-256 over it) in one request of core 0. The
// watchdog (overrunTime 10 s, ApplicationConfig.hpp) is fed between the Commit's steps and after every 4 KiB of the
// seal's hash and of a walk's. The longest stretch without a feed is the read back for the check value (Updater.hpp):
// 2.5 s for an image that fills the slot (1 039 992 B; 2026-12-05, sanitize), about 5 s for one of 2 MiB. The hashes run
// on the chip's SHA-256 block (Sha, in the Startup list); when that has no digest, the seal or the walk is made once more
// in software, with a warning: a Commit does not hang on the block. In software they were most of a Commit (the same day
// and image): 4.96 us a byte, the same through a RAM copy (the flash reads cost 0.05 us a byte), 5.4 s for the seal's and
// 5.2 s for the walk's. Not checked: the erase and program times (no datasheet of the board's flash chip in
// ~/datasheeds). A Commit the watchdog cuts leaves the image that runs: before the seal the slot is no image, after it
// the image is on trial and loses a normal boot (RP2350 datasheet 5.1.17).
#include "HWConfig.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chip/PicobinReader.hpp>
#include <chip/PicobinSeal.hpp>
#include <chip/rp_common/BootInfo.hpp>
#include <chip/rp_common/BootromReboot.hpp>
#include <chip/rp_common/FlashOps.hpp>
#include <chip/rp_common/FlashRegion.hpp>
#include <chip/rp_common/Sha256.hpp>
#include <chip/rp_common/XipTiming.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <kvasir/Register/Memory.hpp>
#include <kvasir/Runtime/BootGuard.hpp>
#include <kvasir/Runtime/CellStore.hpp>
#include <kvasir/Util/attributes.hpp>
#include <kvasir_probe/core/Product.hpp>
#include <optional>
#include <span>
#include <string_view>
#include <uc_log/uc_log.hpp>

namespace BoardProduct {
namespace Pb      = Kvasir::Picobin;
namespace Bootrom = Kvasir::Bootrom;

inline constexpr std::uint32_t sector = Kvasir::Flash::sectorSize;

// ---- the flash's layout
// partition_table.bin (picotool 2.3.1: `picotool partition create partition_table.json partition_table.bin -t bin`;
// the json is picotool's json/default-pt.json with A 1016K and B 1012K), its words as the file holds them.
inline constexpr std::array<std::uint32_t, 29> partitionTableWords{
  0xffffded3U, 0x02000c0aU, 0xfc008000U, 0xfc1fe002U, 0xfc061001U, 0x00000000U,
  0x00000000U, 0x00004101U, 0xfc3f8100U, 0xfc061003U, 0x00000001U, 0x00000000U,
  0x00004201U, 0x00000248U, 0x00010000U, 0x01000247U, 0x00000011U, 0x0000094bU,
  0xddfabfa5U, 0x64dcfb3bU, 0xa336c252U, 0x4147f227U, 0xa1088dd7U, 0x64822c0eU,
  0x384c03aeU, 0xe385f7f5U, 0x000019ffU, 0x00000000U, 0xab123579U};

inline constexpr auto table = Pb::partitionTable(Pb::asBytes(partitionTableWords)).value();

inline constexpr std::array<std::uint32_t, 2> partitionStart{
  table.partitions[0].firstSector() * sector,
  table.partitions[1].firstSector() * sector};
inline constexpr std::array<std::uint32_t, 2> partitionBytes{
  (table.partitions[0].lastSector() + 1U) * sector - partitionStart[0],
  (table.partitions[1].lastSector() + 1U) * sector - partitionStart[1]};

inline constexpr std::uint32_t flashBytes{2U << 20U};
inline constexpr std::uint32_t settingsSector{510};

static_assert(table.partitions[0].firstSector() == 2 && table.partitions[0].lastSector() == 255
                && table.partitions[1].firstSector() == 256
                && table.partitions[1].lastSector() == 508,
              "partition_table.bin: A in sectors 2..255, B in 256..508");
static_assert(table.partitions[1].lastSector() < settingsSector
                && (settingsSector + 2U) * sector == flashBytes,
              "the settings' two sectors lie behind partition B, at the end of a 2 MiB flash");

// ---- the hash of an update
/// The chip's SHA-256 block, in the Startup list: what an update's seal and the walk behind it hash with (Sha::Engine).
/// Nothing else of the probe uses it, and it calls no boot ROM function that does.
using Sha = Kvasir::Sha256::Sha256<>;
static_assert(Pb::HashEngine<Sha::Engine>);

// ---- the settings
using SettingsRegion = Kvasir::Flash::Region<settingsSector * sector, 2>;
using SettingsStore  = Kvasir::Flash::CellStore<SettingsRegion, KvasirProbe::StoredSettings>;

/// A Startup entry in front of Core1's: the settings read before core 1 names itself on the network with them.
struct Settings {
    static void runtimeInit() {
        KvasirProbe::StoredSettings stored{};
        if(SettingsStore::load(stored)) { loaded_ = stored; }
    }

    [[nodiscard]] static std::optional<KvasirProbe::StoredSettings> const& loaded() {
        return loaded_;
    }

    /// The name core 1 gives the network stack (DHCP, mDNS): the stored one if it holds; nullopt: the default's.
    [[nodiscard]] static std::optional<std::string_view> hostname() {
        if(loaded_ && KvasirProbe::settingsOf(*loaded_)) {
            return std::string_view{
              static_cast<char const*>(static_cast<void const*>(loaded_->hostname.data())),
              loaded_->length};
        }
        return std::nullopt;
    }

private:
    static inline std::optional<KvasirProbe::StoredSettings> loaded_{};
};

// ---- the image of the probe's firmware
/// Bytes every image of this firmware carries, and nothing else does: how a Commit knows an image is the probe's for
/// its chip (with the IMAGE_DEF the boot ROM would launch, for this chip).
inline constexpr std::string_view productMark{"Kvasir debug probe, RP2350 ARM-S"};

/// The mark as an object of the image, kept by the compiler and the linker whether anything reads it or not. The
/// search of forThisProbe() alone does not put it there: an optimiser is free to compare against the mark as immediates
/// of its instructions (a build for speed did, and the probe it was sent to refused it as not its firmware).
[[KVASIR_USED_RETAIN]] inline constinit std::array<char, productMark.size()> const
  productMarkInImage{[] {
      std::array<char, productMark.size()> bytes{};
      std::ranges::copy(productMark, bytes.begin());
      return bytes;
  }()};

/// Whether IMAGE_TYPE's flags name an image of this firmware's kind: an executable for Secure Arm on an RP2350, as
/// every Kvasir image is (RP2350 datasheet 5.9.3.1 table 493: image type bits 0-3, EXE security 4-5, EXE CPU 8-10, EXE
/// chip 12-14; table 503, the minimum Arm IMAGE_DEF, is 0x1021). The TBYB bit and extra security are left out. The
/// product mark alone does not tell this: a build of this source for RISC-V or for Non-secure Arm carries it too, and
/// the partition table takes RISC-V images.
[[nodiscard]] constexpr bool ourImageType(std::uint16_t flags) {
    constexpr std::uint16_t kind{0x773FU};   // chip, CPU, security, image type
    constexpr std::uint16_t secureArmExeOnRp2350{0x1021U};
    return (flags & kind) == secureArmExeOnRp2350;
}

static_assert(ourImageType(0x1021U) && ourImageType(0x9021U) && ourImageType(0x1821U),
              "Secure Arm on RP2350, with TBYB or extra security too");
static_assert(!ourImageType(0x1121U) && !ourImageType(0x1011U) && !ourImageType(0x1001U)
                && !ourImageType(0x0021U) && !ourImageType(0x1022U),
              "RISC-V, Non-secure, security unspecified, RP2040, a data image: not this firmware");

/// The bytes of the flash from `offset` on, as the XIP window reads them without translation (the flash's own
/// addresses, not the partition the image runs from). The one cast of a flash address to bytes here, an exception to
/// "memory through Kvasir::Memory": Picobin::walk and Picobin::sealOf take the image as one span (the seal hashes it
/// whole), and a copy of up to 2 MiB has no room; example 199_tbyb_ab_update reads its partner the same way.
[[nodiscard]] inline std::span<std::byte const> flashBytesAt(std::uint32_t offset,
                                                             std::uint32_t bytes) {
    return {reinterpret_cast<std::byte const*>(Kvasir::Flash::xipUntranslatedBase + offset), bytes};
}

/// The other partition of the A/B pair: the place for the next image (core/Updater.hpp's UpdateSlot). `Feed`: the
/// watchdog's feed (`Feed::now()`), given between the Commit's steps and between the pieces of a hash and a walk - a
/// Commit is one request, and its read back, check, hash, seal and walk took more than the watchdog's period together in
/// a sanitize image (2026-12-05, the hashes in software, a slot-filling 1 039 992 B image: 2.5 + 0.6 + 5.4 + 0.1 +
/// 5.2 s).
template<typename Feed>
class FlashSlot {
public:
    /// Room for the seal behind the image: one more block (Picobin::Seal::maxWords) and the word alignment.
    static constexpr std::uint32_t sealRoom{(Pb::Seal::maxWords * 4U) + 4U};

    /// `running`: the partition the image that runs came from (BOOT_INFO), BootInfo::noPartition on a plain image.
    explicit FlashSlot(std::uint8_t running)
      : target_{running == 0   ? std::optional<std::uint8_t>{1}
                : running == 1 ? std::optional<std::uint8_t>{0}
                               : std::nullopt} {}

    [[nodiscard]] std::uint32_t capacity() const {
        return target_ ? partitionBytes[*target_] - sealRoom : 0U;
    }

    bool begin(std::uint32_t size) {
        if(!target_ || size > capacity()) {
            UC_LOG_W("update: {} bytes refused ({} at most, slot {})",
                     size,
                     capacity(),
                     target_ ? int{*target_} : -1);
            return false;
        }
        UC_LOG_I("update: {} bytes into slot {}", size, *target_);
        filled_ = 0;
        at_     = 0;
        return eraseFirst(*target_);
    }

    // after a begin that took the size: there is a target then
    bool write(std::uint32_t              at,
               std::span<std::byte const> bytes) {
        if(!target_ || at != at_ + filled_) { return false; }
        auto const target = *target_;
        while(!bytes.empty()) {
            auto const n = std::min<std::size_t>(bytes.size(), sector - filled_);
            std::memcpy(std::as_writable_bytes(std::span{buffer_}).subspan(filled_).data(),
                        bytes.data(),
                        n);
            filled_ += static_cast<std::uint32_t>(n);
            bytes = bytes.subspan(n);
            if(filled_ == sector && !flush(target)) { return false; }
        }
        return true;
    }

    // the Commit's steps behind it, each said with its time: read back (core/Updater.hpp), checked, sealed
    bool finish() {
        stepStart_ = HW::TimerClock::now();
        return filled_ == 0 || (target_ && flush(*target_));
    }

    [[nodiscard]] bool read(std::uint32_t        at,
                            std::span<std::byte> out) const {
        if(!target_) { return false; }
        Kvasir::Memory::loadBytes(Kvasir::Flash::xipUntranslatedBase + partitionStart[*target_]
                                    + at,
                                  out.data(),
                                  out.size());
        return true;
    }

    /// An image of this probe for this chip: the boot ROM would launch an executable IMAGE_DEF from it, one for Secure
    /// Arm on an RP2350 (ourImageType), and it carries productMark.
    [[nodiscard]] bool forThisProbe(std::uint32_t size) {
        if(!target_) { return false; }
        auto const target = *target_;
        step("read back");
        auto const image = flashBytesAt(partitionStart[target], size);
        auto const def   = launched(partitionStart[target], size, true);
        if(!def || !def->exe || def->rejected || !ourImageType(def->imageTypeFlags)) {
            refused("not an image for this chip", def);
            return false;
        }
        auto const mark  = std::as_bytes(std::span{productMark.data(), productMark.size()});
        bool const found = !std::ranges::search(image, mark).empty();
        step("checked");
        if(!found) { UC_LOG_W("update: an image for this chip, but not one of this probe"); }
        return found;
    }

    /// Sealed as `picotool seal --hash` with TBYB seals it, its version one minor above the running image's, and walked
    /// again: it must be what the boot ROM launches, verified, on trial. The version: once bought (its TBYB flag
    /// cleared), a normal boot of the pair takes the image of the higher version (RP2350 datasheet 5.1.13; 5.1.17 for
    /// an image on trial, which loses a normal boot). explicit_buy erases the other partition's first sector only on a
    /// version downgrade, and with equal versions A wins (boot ROM source, not the datasheet: the notebook's
    /// boot-rom-picobin.md) - so the new image's version must be above the running one's. A Kvasir image carries no
    /// VERSION item before its first update: 0.0 then.
    bool seal(std::uint32_t size) {
        if(!target_) { return false; }
        auto const target = *target_;
        auto const start  = partitionStart[target];
        auto const image  = flashBytesAt(start, size);
        auto const s      = Pb::sealOrSoftware<Sha::Engine>(
          image,
          {.version = nextVersion(target), .tbyb = true},
          [] { Feed::now(); },
          [] {
              UC_LOG_W("update: the seal had no digest from the SHA-256 block, again in software");
          });
        step("hashed");
        if(!s) {
            UC_LOG_W("update: not sealed, Picobin::SealError {}", static_cast<unsigned>(s.error()));
            return false;
        }
        // the sectors the seal touches: the link's, and the block's behind the image, each read, patched, written
        auto const sealed = s->blockOffset + (s->wordCount * 4U);
        auto const patch  = [&](std::uint32_t first) {
            std::array<std::uint32_t, sector / 4U> words{};
            for(std::uint32_t at = first; at != first + sector; at += 4U) {
                if(at == s->linkAt || (at >= s->blockOffset && at < sealed)) {
                    words[(at - first) / 4U] = s->wordOf(image, at);
                } else {
                    words[(at - first) / 4U]
                      = at < s->blockOffset ? wordAt(start + at) : 0xFFFF'FFFFU;
                }
            }
            return program(start + first, std::as_bytes(std::span{words}));
        };
        auto const linkSector = (s->linkAt / sector) * sector;
        if(!patch(linkSector)) { return false; }
        for(auto first = (s->blockOffset / sector) * sector; first < sealed; first += sector) {
            if(first != linkSector && !patch(first)) { return false; }
        }
        step("sealed");
        auto const def = launched(start, sealed, true);
        bool const launched
          = def && def->exe && def->tbyb && def->verified() && def->offset == s->blockOffset;
        step("walked");
        if(!launched) { refused("sealed, but the boot ROM would not try it", def); }
        return launched;
    }

    /// Partition `which` holds an image of this probe that was kept once: an IMAGE_DEF the boot ROM launches, of this
    /// firmware's kind, its TBYB flag cleared - explicit_buy clears it (RP2350 datasheet 5.1.17), so an image that still
    /// has it was only ever on trial. Its hash is not checked here: the boot ROM does before it launches it, and one
    /// whose hash does not hold leaves the image that runs in place.
    [[nodiscard]] static bool holdsKept(std::uint8_t which) {
        auto const def = launched(partitionStart[which], partitionBytes[which], false);
        return def && def->exe && !def->rejected && !def->tbyb && ourImageType(def->imageTypeFlags);
    }

    /// An update cut short: the partition's first sector erased, so that no part of it is ever taken for an image.
    void drop() {
        if(target_) { static_cast<void>(eraseFirst(*target_)); }
    }

    [[nodiscard]] std::optional<std::uint8_t> target() const { return target_; }

    /// The sector's buffer as the 4 KiB Bootrom::explicitBuy() takes: a buy is never made while an update runs (an
    /// image on trial takes none, core/Probe.hpp).
    [[nodiscard]] std::span<std::uint32_t,
                            Bootrom::explicitBuyScratchBytes / 4>
    scratch() {
        return buffer_;
    }

private:
    void step(std::string_view what) {
        Feed::now();
        auto const now = HW::TimerClock::now();
        UC_LOG_D("update: {} in {}",
                 what,
                 std::chrono::duration_cast<std::chrono::milliseconds>(now - stepStart_));
        stepStart_ = now;
    }

    // Why a walk's answer is not good enough: what it found.
    static void refused(std::string_view                      what,
                        std::optional<Pb::ParsedBlock> const& def) {
        if(!def) {
            UC_LOG_W("update: {}: no IMAGE_DEF", what);
            return;
        }
        UC_LOG_W(
          "update: {}: IMAGE_DEF at {:#x}, type {:#06x}, rejected {}, on trial {}, "
          "Picobin::ParsedBlock::Hash {}",
          what,
          def->offset,
          def->imageTypeFlags,
          def->rejected,
          def->tbyb,
          static_cast<unsigned>(def->hash));
    }

    [[nodiscard]] static std::uint32_t wordAt(std::uint32_t offset) {
        std::array<std::byte, 4> word{};
        Kvasir::Memory::loadBytes(Kvasir::Flash::xipUntranslatedBase + offset,
                                  word.data(),
                                  word.size());
        return std::bit_cast<std::uint32_t>(word);
    }

    // One sector at `offset`, erased and programmed. Refused while XIP reads are not right at the clock clk_sys
    // runs at (XipTiming.hpp), as Flash::Region refuses it.
    static bool program(std::uint32_t              offset,
                        std::span<std::byte const> bytes) {
        if(!Kvasir::Clocks::xipTimingTrusted()) { return false; }
        Kvasir::Core::IrqGuard const guard{};
        Bootrom::flashErase(offset, 1);
        Bootrom::flashWrite(
          offset,
          static_cast<std::uint8_t const*>(static_cast<void const*>(bytes.data())),
          sector);
        return true;
    }

    static bool eraseFirst(std::uint8_t target) {
        if(!Kvasir::Clocks::xipTimingTrusted()) { return false; }
        Kvasir::Core::IrqGuard const guard{};
        Bootrom::flashErase(partitionStart[target], 1);
        return true;
    }

    bool flush(std::uint8_t target) {
        auto const bytes = std::as_writable_bytes(std::span{buffer_});
        std::ranges::fill(bytes.subspan(filled_), std::byte{0xFF});
        if(!program(partitionStart[target] + at_, bytes)) { return false; }
        at_ += sector;
        filled_ = 0;
        return true;
    }

    // The IMAGE_DEF the boot ROM launches from the `bytes` of flash at `start` (Picobin::walkOrSoftware()), its hash
    // checked or not (Walker's hashImageDef: a hash reads the whole image). The watchdog is fed between the walker's
    // reads.
    // Inlined: its Walker (~3 KB) then shares the request's frame (Probe::serve's) as Picobin::walk's did; out of line
    // it stood on top of that frame, 3.2 KB more on core 0's deepest path (stack_bound, release_log).
    [[nodiscard]] [[gnu::always_inline]] static std::optional<Pb::ParsedBlock>
    launched(std::uint32_t start,
             std::uint32_t bytes,
             bool          hashImageDef) {
        return Pb::walkOrSoftware<Sha::Engine>(
                 flashBytesAt(start, bytes),
                 Pb::Window{.bytes = bytes, .xipAddress = Kvasir::Flash::xipBase + start},
                 {},
                 true,
                 hashImageDef,
                 [] { Feed::now(); },
                 [] {
                     UC_LOG_W(
                       "update: a walk had no digest from the SHA-256 block, again in software");
                 })
          .imageDef();
    }

    // one minor above the running image's VERSION (0.0 without one). Its version only, its hash not checked: it runs,
    // the boot ROM checked it. Checked, it was a second hash in the Commit's hash step: 3.3-4.0 s where the seal's
    // own took 1.7-1.9 (2026-12-04/05, sanitize, 320-360 KB) - for any image but the first after a J-Link install,
    // whose running image had no hash - and a slot's 1 MiB would have taken that step past the watchdog's 10 s.
    [[nodiscard]] static Pb::ParsedBlock::Version nextVersion(std::uint8_t target) {
        auto const running = target == 0 ? 1U : 0U;
        auto const def     = launched(partitionStart[running], partitionBytes[running], false);
        auto const now     = def && def->version ? *def->version : Pb::ParsedBlock::Version{};
        if(now.minor == 0xFFFFU) {
            return {.major = static_cast<std::uint16_t>(now.major + 1U), .minor = 0};
        }
        return {.major = now.major, .minor = static_cast<std::uint16_t>(now.minor + 1U)};
    }

    std::optional<std::uint8_t> target_;
    std::uint32_t at_{};       // where the buffer's sector goes, from the partition's start
    std::uint32_t filled_{};   // bytes in the buffer
    std::array<std::uint32_t, sector / 4U> buffer_{};
    HW::TimerClock::time_point             stepStart_{};
};

struct NoFeed {
    static void now() {}
};

static_assert(KvasirProbe::UpdateSlot<FlashSlot<NoFeed>>);

/// How long a line about a restart gets to leave before the RAM goes: a printer reads within milliseconds.
inline constexpr std::chrono::milliseconds sayTime{50};

/// The boot guard's reaction at its limit (Runtime::Standard: three runs in a row that ended in a failure before they
/// were healthy): the image in the other partition again if it is one to go back to (core/Product.hpp CrashLoop,
/// core/Probe.hpp's table), and it says so. Else the image runs on: the guard's own line has said how often it failed.
///
/// The way back is a flash update boot of the other partition: a normal one would take this image again, whose version
/// is the higher one (FlashSlot::seal). The boot ROM launches the partition named, "irrespective of the version" (RP2350
/// datasheet 5.1.16), and erases this partition's first sector then - 5.1.16 says so of any such boot, the boot ROM's
/// source only of one to a lower version, which this one is -: the image that crashes is no choice for the boots
/// behind it, and there is no way back to it. The other image starts a count of its own: at 0, or at 1 where this one
/// ended in a panic or a fault and the other finds the record - the guard runs in front of Boot::Report, which takes
/// it, and judges a record before a planned reset (BootGuardRules.hpp judge()). The other's boot report tells it then.
///
/// From the guard's runtimeInit: the clock and the log are up, nothing else is, core 1 does not run yet. The watchdog
/// that may still run from the run before has its whole period left (the boot ROM and this function take milliseconds).
template<typename Guard>
void leaveCrashingImage(Kvasir::BootGuard::Report const& report) {
    auto const boot = Bootrom::bootInfo();
    if(boot.partition > 1) { return; }   // a plain image: there is no other
    auto const                   running = boot.partition;
    auto const                   other   = static_cast<std::uint8_t>(1U - running);
    KvasirProbe::CrashLoop const loop{.failed
                                      = report.verdict == Kvasir::BootGuard::Verdict::failure,
                                      .onTrial   = boot.trialBoot(),
                                      .otherKept = FlashSlot<NoFeed>::holdsKept(other)};
    if(!loop.goesBack()) {
        UC_LOG_W("boot guard: the image of slot {} runs on: {}",
                 running,
                 !loop.failed   ? std::string_view{"its last run ended as planned"}
                 : loop.onTrial ? std::string_view{"it is on trial"}
                                : std::string_view{"the other slot holds none that was kept"});
        return;
    }
    UC_LOG_E("boot guard: slot {} failed {} times in a row - back to the image of slot {}",
             running,
             report.state.consecutive,
             other);
    HW::TimerClock::delay(sayTime);
    Guard::markHealthy();   // the count so far is this image's
    Guard::plannedReset();
    Bootrom::rebootFlashUpdate(Kvasir::Flash::xipBase + partitionStart[other]);
}

}   // namespace BoardProduct
