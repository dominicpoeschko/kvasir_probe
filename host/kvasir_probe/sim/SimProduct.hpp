#pragma once
// The simulated probe as a product (kvasir_probe/core/Product.hpp): its settings in memory or in a file, two places for
// an image of its firmware, a restart that is a new start of the probe's core, and the trial of a new image. For the
// host tests and probe_sim; SimPlatform derives from it.
//
// An image of the simulated probe is `imageMark`, then its build stamp (buildBytes, unused bytes 0), then whatever:
// makeImage() makes one. Whoever runs the core looks at restartDue() after each of its steps and, when it says so,
// makes a new core and calls start() (SimServer does, and the tests that restart one).
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <kvasir_probe/core/Product.hpp>
#include <kvasir_probe/core/StatusPage.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace KvasirProbe {

/// One place for an image of the simulated probe's firmware.
class SimSlot {
public:
    static constexpr std::uint32_t capacityBytes{std::uint32_t{1} << 20U};

    // ---- what a test sets
    std::optional<std::uint32_t> failWriteAt{};   // a write that reaches this byte fails
    std::optional<std::uint32_t>
         flipOnReadAt{};   // a read back has this byte's lowest bit the other way
    bool failSeal{};
    bool none{};   // no place for an image: a board without its second partition

    // ---- what a test looks at
    unsigned drops{};
    bool     sealed{};
    bool     kept{};   // it ran, and was kept: not an image that only ever was on trial

    [[nodiscard]] std::uint32_t capacity() const { return none ? 0U : capacityBytes; }

    bool begin(std::uint32_t size) {
        image_.clear();
        image_.reserve(size);
        sealed = false;
        kept   = false;
        return true;
    }

    bool write(std::uint32_t              at,
               std::span<std::byte const> bytes) {
        if(at != image_.size()) { return false; }
        if(failWriteAt && *failWriteAt >= at && *failWriteAt - at < bytes.size()) { return false; }
        image_.insert(image_.end(), bytes.begin(), bytes.end());
        return true;
    }

    static bool finish() { return true; }

    [[nodiscard]] bool read(std::uint32_t        at,
                            std::span<std::byte> out) const {
        if(at > image_.size() || out.size() > image_.size() - at) { return false; }
        auto const from = image_.begin() + static_cast<std::ptrdiff_t>(at);
        std::copy(from, from + static_cast<std::ptrdiff_t>(out.size()), out.begin());
        if(flipOnReadAt && *flipOnReadAt >= at && *flipOnReadAt - at < out.size()) {
            out[*flipOnReadAt - at] ^= std::byte{1};
        }
        return true;
    }

    [[nodiscard]] bool forThisProbe(std::uint32_t size) const {
        return size == image_.size() && image_.size() >= headerBytes
            && std::ranges::equal(std::span{image_}.first(imageMark.size()), markBytes());
    }

    bool seal(std::uint32_t size) {
        if(failSeal || !forThisProbe(size)) { return false; }
        sealed = true;
        return true;
    }

    void drop() {
        image_.clear();
        sealed = false;
        kept   = false;
        ++drops;
    }

    /// The image's build stamp; empty for a slot without one.
    [[nodiscard]] std::string stamp() const {
        if(image_.size() < headerBytes) { return {}; }
        std::string out;
        for(auto const b : std::span{image_}.subspan(imageMark.size(), buildBytes)) {
            if(b == std::byte{0}) { break; }
            out.push_back(static_cast<char>(b));
        }
        return out;
    }

    /// The slot holds `image`, as if it had been written and sealed (the image a probe starts with).
    void hold(std::vector<std::byte> image) {
        image_ = std::move(image);
        sealed = true;
        kept   = true;
    }

    static constexpr std::string_view imageMark{"KvasirProbe sim\n"};
    static constexpr std::size_t      buildBytes{32};
    static constexpr std::size_t      headerBytes{imageMark.size() + buildBytes};

    /// An image of the simulated probe with this stamp, `padding` bytes behind its header.
    [[nodiscard]] static std::vector<std::byte> makeImage(std::string_view stamp,
                                                          std::size_t      padding = 0) {
        std::vector<std::byte> image;
        for(char const c : imageMark) { image.push_back(static_cast<std::byte>(c)); }
        for(std::size_t i = 0; i != buildBytes; ++i) {
            image.push_back(i < stamp.size() ? static_cast<std::byte>(stamp[i]) : std::byte{0});
        }
        for(std::size_t i = 0; i != padding; ++i) {
            image.push_back(static_cast<std::byte>((i * 131U) & 0xFFU));
        }
        return image;
    }

private:
    static std::array<std::byte,
                      imageMark.size()>
    markBytes() {
        std::array<std::byte, imageMark.size()> out{};
        std::ranges::transform(imageMark, out.begin(), [](char c) {
            return static_cast<std::byte>(c);
        });
        return out;
    }

    std::vector<std::byte> image_{};
};

class SimProduct {
public:
    using Slot = SimSlot;

    static constexpr std::string_view firstBuild{"simulated probe"};
    /// Bytes of a stored record: the settings, then their CRC-32.
    static constexpr std::size_t storedBytes{sizeof(StoredSettings) + 4};

    /// The probe's serial number: its default host name is made of it, as a board's is (core/StatusPage.hpp).
    [[nodiscard]] static std::uint32_t serial() { return 0x5100'0001; }

    // ---- what a test or probe_sim sets
    /// Where the settings are kept; empty: in memory (`memory`).
    std::filesystem::path  settingsFile{};
    std::vector<std::byte> memory{};
    bool                   failStore{};
    bool                   failBuy{};
    /// A new image never comes up: nothing answers until its trial time is over, then the one before it runs again.
    bool                      updateDead{};
    std::chrono::milliseconds trial{60'000};
    /// Why the run that goes on began (W::Welcome::start): a start of its own later on says so by itself (startImage).
    W::RunStart started{.by       = StartedBy::powerOn,
                        .before   = RunEnded::unknown,
                        .failures = 0,
                        .core     = 0,
                        .pc       = 0,
                        .code     = 0,
                        .part     = {},
                        .lasted   = std::nullopt};
    /// What a Health request says of the board: the network's turns, the line driver's faults, the stacks. (The rest of
    /// it is the core's own.)
    W::ProbeHealth boardHealth{};

    // ---- what a test looks at
    unsigned starts{};   // starts after the first
    unsigned buys{};
    unsigned fallBacks{};   // starts of the image before, an image on trial given up
    unsigned
      wentBack{};   // starts of the image before, a kept image left at the boot guard's limit

    /// The boot guard's: this many failed runs in a row, and the start behind them is at the limit (a board's
    /// Runtime::Standard).
    static constexpr unsigned crashLimit{3};

    SimProduct() { firstImage(firstBuild); }

    /// The first image's stamp: before anything else is done with the probe.
    void firstImage(std::string_view stamp) {
        slots_[0].hold(SimSlot::makeImage(stamp));
        stamp_ = slots_[0].stamp();
    }

    // ---- Product
    [[nodiscard]] std::optional<StoredSettings> loadSettings() const {
        std::vector<std::byte> bytes;
        if(settingsFile.empty()) {
            bytes = memory;
        } else {
            std::ifstream in{settingsFile, std::ios::binary};
            if(!in) { return std::nullopt; }
            std::array<char, storedBytes + 1> raw{};
            in.read(raw.data(), static_cast<std::streamsize>(raw.size()));
            auto const n = static_cast<std::size_t>(in.gcount());
            std::ranges::transform(std::span{raw}.first(n), std::back_inserter(bytes), [](char c) {
                return static_cast<std::byte>(c);
            });
        }
        if(bytes.size() != storedBytes) { return std::nullopt; }
        auto const    body = std::span<std::byte const>{bytes}.first(sizeof(StoredSettings));
        std::uint32_t crc{};
        for(std::size_t i = 0; i != 4; ++i) {
            crc |= std::to_integer<std::uint32_t>(bytes[sizeof(StoredSettings) + i]) << (8U * i);
        }
        if(uc_log::probe::update::Crc32::of(body) != crc) { return std::nullopt; }
        StoredSettings stored{};
        std::memcpy(&stored, body.data(), sizeof(stored));
        return stored;
    }

    bool storeSettings(StoredSettings const& stored) {
        if(failStore) { return false; }
        std::vector<std::byte> bytes(sizeof(StoredSettings));
        std::memcpy(bytes.data(), &stored, sizeof(stored));
        auto const crc = uc_log::probe::update::Crc32::of(bytes);
        for(std::size_t i = 0; i != 4; ++i) {
            bytes.push_back(static_cast<std::byte>(crc >> (8U * i)));
        }
        if(settingsFile.empty()) {
            memory = std::move(bytes);
            return true;
        }
        // written whole, then named: a store cut short leaves the one before
        auto part = settingsFile;
        part += ".part";
        {
            std::ofstream out{part, std::ios::binary | std::ios::trunc};
            for(auto const b : bytes) { out.put(static_cast<char>(b)); }
            if(!out) { return false; }
        }
        std::error_code error;
        std::filesystem::rename(part, settingsFile, error);
        return !error;
    }

    [[nodiscard]] static W::ProbeSettings defaultSettings() {
        namespace si = mp_units::si;
        W::ProbeSettings settings{};
        settings.hostname     = hostNameOf(serial()).view();
        settings.mode         = AddressMode::dhcp;
        settings.prefix       = 24;
        settings.swdClockMost = 50'000 * si::kilo<si::hertz>;
        return settings;
    }

    /// The simulated probe applies every setting at its start.
    [[nodiscard]] static bool applies(SettingField) { return true; }

    void restart(Restart why) { due_ = why; }

    void fallBack() { fallBackDue_ = true; }

    [[nodiscard]] bool startedUnplanned() const { return unplanned_; }

    [[nodiscard]] bool onTrial() const { return trial_; }

    bool buy() {
        if(failBuy) { return false; }
        if(trial_) { ++buys; }
        trial_                = false;
        slots_[running_].kept = true;
        return true;
    }

    [[nodiscard]] std::chrono::milliseconds trialTime() const { return trial; }

    [[nodiscard]] std::uint8_t runningSlot() const { return running_; }

    Slot& updateSlot() { return slots_[1U - running_]; }

    // ---- whoever runs the core
    /// The run ends as nobody asked for: a panic, a watchdog's reset. `healthy`: it had lasted long enough for the boot
    /// guard to count it as a healthy one.
    void crash(bool healthy = false) {
        crashed_ = true;
        if(healthy) { failures_ = 0; }
    }

    /// The core asked for a restart, gave up its image, or crashed: make a new core, and start() first.
    [[nodiscard]] bool restartDue() const { return due_.has_value() || fallBackDue_ || crashed_; }

    /// The image of this run never came up (updateDead): no client is answered.
    [[nodiscard]] bool dead() const { return dead_; }

    /// The image that runs now: the one before after a fall back or a crash of an image on trial, the slot's new one
    /// after a Restart::update, the kept one before at the crash limit; else the one that ran (one on trial, asked to
    /// restart, on trial again).
    void startImage() {
        auto& other = slots_[1U - running_];
        if(crashed_) { ++failures_; }
        if(fallBackDue_ || (crashed_ && trial_)) {
            running_ = static_cast<std::uint8_t>(1U - running_);
            trial_   = false;
            dead_    = false;
            ++fallBacks;
        } else if(due_ == Restart::update && other.sealed) {
            running_ = static_cast<std::uint8_t>(1U - running_);
            trial_   = true;
            dead_    = updateDead;
        } else if(failures_ >= crashLimit
                  && CrashLoop{.failed = crashed_, .onTrial = trial_, .otherKept = other.kept}
                       .goesBack())
        {
            slots_[running_]
              .drop();   // the boot ROM's: it launches the older one, and erases the newer
            running_  = static_cast<std::uint8_t>(1U - running_);
            failures_ = 0;
            ++wentBack;
        }
        started = W::RunStart{.by       = StartedBy::software,
                              .before   = RunEnded::planned,
                              .failures = 0,
                              .core     = 0,
                              .pc       = 0,
                              .code     = 0,
                              .part     = {},
                              .lasted   = std::nullopt};
        due_.reset();
        fallBackDue_ = false;
        unplanned_   = std::exchange(crashed_, false);
        stamp_       = slots_[running_].stamp();
        ++starts;
    }

    [[nodiscard]] W::RunStart runStart() const { return started; }

    void healthInto(W::ProbeHealth& health) const {
        health.netTurns       = boardHealth.netTurns;
        health.burstsTimedOut = boardHealth.burstsTimedOut;
        health.samplesLost    = boardHealth.samplesLost;
        health.dmaStuck       = boardHealth.dmaStuck;
        health.stacks         = boardHealth.stacks;
    }

    /// The build stamp of the image that runs.
    [[nodiscard]] std::string_view build() const { return stamp_; }

    [[nodiscard]] Slot& slot(std::uint8_t which) { return slots_[which]; }

private:
    std::array<SimSlot, 2> slots_{};
    std::uint8_t           running_{};
    bool                   trial_{};
    bool                   dead_{};
    std::optional<Restart> due_{};
    bool                   fallBackDue_{};
    bool                   crashed_{};
    bool                   unplanned_{};
    unsigned               failures_{};   // failed runs in a row
    std::string            stamp_{};
};

}   // namespace KvasirProbe
