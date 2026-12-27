#pragma once
// A flashing client for the probe's own tests: the wire's flash requests (uc_log/probe/Wire.hpp FlashBegin .. FlashEnd)
// in the order a host sends them (uc_log's ProbeFlash.hpp, FlashRun), one at a time through a test's `ask` - every unit
// planned, the wanted sectors sent ahead by FlashBegun::slots, synced, every unit verified by its SHA-256, a unit the
// flash does not hold planned and written again, the image's first sector last, then FlashEnd asked again while it is
// pending. Each phase is a call of its own, so that a test can stop or break a flashing between two.
#include "SimHash.hpp"
#include "kvasir_probe/core/Wire.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <kvasir/Util/Crc.hpp>
#include <map>
#include <optional>
#include <span>
#include <variant>
#include <vector>

namespace KvasirProbe::SimFlash {

inline constexpr std::uint32_t sectorBytes = 4096;
inline constexpr std::uint32_t unitBytes   = 0x1'0000;
inline constexpr unsigned      unitSectors = unitBytes / sectorBytes;

using Sector = std::array<std::byte, sectorBytes>;
/// An image: its sectors by their address in the flash's window.
using Image = std::map<std::uint32_t, Sector>;

/// zlib's CRC-32 of a sector (FlashPlan::crcs, FlashData::crc).
inline std::uint32_t crcOf(Sector const& s) {
    return Kvasir::Crc::Crc32::compute(std::span<std::byte const>{s});
}

/// The SHA-256 of `bytes` as the wire carries it: H0's high byte first.
inline uc_log::probe::Sha256Sum sumOf(std::vector<std::uint8_t> const& bytes) {
    auto const               h = SwdSim::Sha256::digest(bytes);
    uc_log::probe::Sha256Sum s{};
    for(std::size_t i = 0; i < h.size(); ++i) {
        for(std::size_t b = 0; b < 4; ++b) {
            s[(4U * i) + b] = static_cast<std::uint8_t>(h[i] >> (24U - (8U * b)));
        }
    }
    return s;
}

/// A sector of `seed`: no two seeds alike, no byte repeated over a sector.
inline Sector pattern(std::uint32_t seed) {
    Sector s{};
    for(std::size_t i = 0; i != s.size(); ++i) {
        s[i] = static_cast<std::byte>(seed + (seed >> 8U) + (i * 7U) + (i >> 8U));
    }
    return s;
}

/// A sector of one byte over and over.
inline Sector fill(std::uint8_t value) {
    Sector s{};
    s.fill(static_cast<std::byte>(value));
    return s;
}

/// `sectors` sectors from `address` on, sector i of pattern(seed + i).
inline Image patterned(std::uint32_t address,
                       std::uint32_t sectors,
                       std::uint32_t seed) {
    Image image;
    for(std::uint32_t i = 0; i != sectors; ++i) {
        image[address + (i * sectorBytes)] = pattern(seed + i);
    }
    return image;
}

/// The host's side of one flashing. `Ask`: `W::Answer const& (W::Body const&)`, one request answered; `Work`: one turn
/// of the probe's loop.
class Host {
public:
    using Ask  = std::function<W::Answer const&(W::Body const&)>;
    using Work = std::function<void()>;

    struct Unit {
        std::uint32_t address{};
        std::uint16_t present{};
        std::uint16_t wanted{};
    };

    /// What a run counted: requests by kind and their refusals.
    struct Counts {
        unsigned plans{};
        unsigned data{};
        unsigned syncs{};
        unsigned verifies{};
        unsigned ends{};
        unsigned busy{};
        unsigned corrupt{};
        unsigned flash{};   // FlashVerify refused flash: the unit written again
    };

    Host(Ask   ask,
         Work  work,
         Image image)
      : ask_{std::move(ask)}
      , work_{std::move(work)}
      , image_{std::move(image)} {
        for(auto const& [address, bytes] : image_) {
            auto const unit = address & ~(unitBytes - 1U);
            if(units_.empty() || units_.back().address != unit) {
                units_.push_back(Unit{.address = unit});
            }
            units_.back().present = static_cast<std::uint16_t>(
              units_.back().present | (1U << ((address - unit) / sectorBytes)));
        }
        first_ = image_.empty() ? 0U : image_.begin()->first;
    }

    [[nodiscard]] Counts const& counts() const { return counts_; }

    [[nodiscard]] std::vector<Unit> const& units() const { return units_; }

    [[nodiscard]] std::optional<W::FlashBegun> const& begun() const { return begun_; }

    /// The last refusal (nullopt: the last request was answered).
    [[nodiscard]] std::optional<Failure> refused() const { return refused_; }

    [[nodiscard]] bool firstWanted() const { return firstWanted_; }

    /// Sectors the plans wanted, the first one included when wanted.
    [[nodiscard]] unsigned wantedSectors() const {
        unsigned n{};
        for(auto const& u : units_) { n += static_cast<unsigned>(std::popcount(u.wanted)); }
        return n + (firstWanted_ && !wantedHasFirst() ? 1U : 0U);
    }

    bool begin(std::optional<std::uint32_t> size = {}) {
        auto const* const begun = reply<W::FlashBegun>(W::FlashBegin{.size = size});
        if(begun != nullptr) { begun_ = *begun; }
        return begun != nullptr;
    }

    /// FlashPlan of every unit.
    bool plan() {
        for(auto& unit : units_) {
            auto const planned = planOf(unit.address, unit.present);
            if(!planned) { return false; }
            unit.wanted = *planned;
        }
        firstWanted_ = std::ranges::any_of(units_, [](Unit const& u) { return u.wanted != 0; });
        return true;
    }

    /// The FlashPlan of one unit: what it wants of `present`.
    std::optional<std::uint16_t> planOf(std::uint32_t address,
                                        std::uint16_t present) {
        W::FlashPlan request{.address = address, .present = present, .crcs = {}};
        for(unsigned s = 0; s != unitSectors; ++s) {
            if((present & (1U << s)) != 0) {
                request.crcs.push_back(crcOf(image_.at(address + (s * sectorBytes))));
            }
        }
        ++counts_.plans;
        auto const* const planned = reply<W::FlashPlanned>(request);
        if(planned == nullptr) { return std::nullopt; }
        lastPlanned_ = *planned;
        return planned->wanted;
    }

    [[nodiscard]] std::optional<W::FlashPlanned> const& lastPlanned() const { return lastPlanned_; }

    /// Every wanted sector but the first, a unit's after another, at most FlashBegun::slots units ahead of the
    /// programs (FlashSync between).
    bool send() {
        for(auto const& unit : units_) {
            if(!sendUnit(unit.address, static_cast<std::uint16_t>(unit.wanted & ~firstBit(unit)))) {
                return false;
            }
        }
        return true;
    }

    /// The sectors `wanted` of the unit at `address`.
    bool sendUnit(std::uint32_t address,
                  std::uint16_t wanted) {
        for(unsigned s = 0; s != unitSectors; ++s) {
            if((wanted & (1U << s)) == 0) { continue; }
            if(!sendData(address + (s * sectorBytes))) { return false; }
        }
        return true;
    }

    /// One FlashData: asked again behind a FlashSync while busy, once more where it arrived corrupt.
    bool sendData(std::uint32_t address) {
        unsigned corrupt{};
        for(unsigned tries = 0; tries != 1000; ++tries) {
            auto const&  bytes = image_.at(address);
            W::FlashData request{.address = address, .crc = crcOf(bytes), .data = {}};
            request.data.insert(request.data.end(), bytes.begin(), bytes.end());
            ++counts_.data;
            if(reply<W::FlashStored>(request) != nullptr) { return true; }
            if(refused_ == Failure::busy) {
                ++counts_.busy;
                if(!syncPending()) { return false; }
                continue;
            }
            if(refused_ == Failure::corrupt && corrupt++ == 0) {
                ++counts_.corrupt;
                continue;
            }
            return false;
        }
        return false;
    }

    /// FlashSync until nothing is pending.
    bool syncAll() {
        for(unsigned tries = 0; tries != 10'000; ++tries) {
            auto const pending = syncPending();
            if(!pending) { return false; }
            if(*pending == 0) { return true; }
        }
        return false;
    }

    std::optional<std::uint8_t> syncPending() {
        ++counts_.syncs;
        auto const* const synced = reply<W::FlashSynced>(W::FlashSync{});
        if(synced == nullptr) { return std::nullopt; }
        return synced->pending;
    }

    /// Every unit's FlashVerify (the first sector left out); one the flash does not hold planned, sent, synced and
    /// verified again, twice at most.
    bool verify() {
        for(auto const& unit : units_) {
            auto const present = static_cast<std::uint16_t>(unit.present & ~firstBit(unit));
            if(present == 0) { continue; }
            if(!verifyAgain(unit.address, present)) { return false; }
        }
        return true;
    }

    /// The image's first sector: sent where anything was wanted, synced, verified on its own (written again where its
    /// sum differs).
    bool commit() {
        if(units_.empty()) { return false; }
        if(firstWanted_ && (!sendData(first_) || !syncAll())) { return false; }
        return verifyAgain(units_.front().address, firstBit(units_.front()));
    }

    /// FlashEnd, asked again (a turn of the loop between) while pending.
    std::optional<W::FlashEnded> end(bool halt = false) {
        for(unsigned tries = 0; tries != 100'000; ++tries) {
            ++counts_.ends;
            auto const* const ended = reply<W::FlashEnded>(W::FlashEnd{.halt = halt});
            if(ended == nullptr) { return std::nullopt; }
            if(!ended->pending) { return *ended; }
            work_();
        }
        return std::nullopt;
    }

    /// The whole flashing up to the FlashEnd.
    bool flash(std::optional<std::uint32_t> size = {}) {
        return begin(size) && plan() && send() && syncAll() && verify() && commit();
    }

    /// The image's bytes of the unit at `address`, sectors `mask`, in address order.
    [[nodiscard]] std::vector<std::uint8_t> bytesOf(std::uint32_t address,
                                                    std::uint16_t mask) const {
        std::vector<std::uint8_t> out;
        for(unsigned s = 0; s != unitSectors; ++s) {
            if((mask & (1U << s)) == 0) { continue; }
            for(auto const b : image_.at(address + (s * sectorBytes))) {
                out.push_back(std::to_integer<std::uint8_t>(b));
            }
        }
        return out;
    }

    bool verifyOnce(std::uint32_t address,
                    std::uint16_t present) {
        for(unsigned tries = 0; tries != 100; ++tries) {
            ++counts_.verifies;
            if(reply<W::FlashVerified>(W::FlashVerify{.address = address,
                                                      .present = present,
                                                      .sha256  = sumOf(bytesOf(address, present))})
               != nullptr)
            {
                return true;
            }
            if(refused_ != Failure::busy) { return false; }
            ++counts_.busy;
            if(!syncAll()) { return false; }
        }
        return false;
    }

    [[nodiscard]] std::uint16_t firstBit(Unit const& unit) const {
        if(unit.address != (first_ & ~(unitBytes - 1U))) { return 0; }
        return static_cast<std::uint16_t>(1U << ((first_ - unit.address) / sectorBytes));
    }

    [[nodiscard]] std::uint32_t first() const { return first_; }

    /// The unit's FlashVerify; refused flash: planned, sent and verified again, three times at most.
    bool verifyAgain(std::uint32_t address,
                     std::uint16_t present) {
        for(unsigned again = 0; again != 3; ++again) {
            if(verifyOnce(address, present)) { return true; }
            if(refused_ != Failure::flash || again == 2) { return false; }
            ++counts_.flash;
            auto const wanted = planOf(address, present);
            if(!wanted) { return false; }
            auto const firstAt = static_cast<std::uint16_t>(
              (first_ & ~(unitBytes - 1U)) == address ? 1U << ((first_ - address) / sectorBytes)
                                                      : 0U);
            // as FlashRun::writeAgain: a unit written again makes the probe erase the first sector, which commit()
            // then sends
            if(*wanted != 0) { firstWanted_ = true; }
            if(!sendUnit(address, static_cast<std::uint16_t>(*wanted & ~firstAt))) { return false; }
            if((*wanted & firstAt) != 0 && !sendData(first_)) { return false; }
            if(!syncAll()) { return false; }
        }
        return false;
    }

private:
    [[nodiscard]] bool wantedHasFirst() const {
        return !units_.empty() && (units_.front().wanted & firstBit(units_.front())) != 0;
    }

    template<typename R,
             typename Request>
    R const* reply(Request const& request) {
        auto const& answer = ask_(W::Body{request});
        if(!answer.result) {
            refused_ = answer.result.error().why;
            return nullptr;
        }
        refused_ = std::nullopt;
        return std::get_if<R>(&*answer.result);
    }

    Ask                            ask_;
    Work                           work_;
    Image                          image_;
    std::vector<Unit>              units_{};
    std::uint32_t                  first_{};
    bool                           firstWanted_{};
    std::optional<W::FlashBegun>   begun_{};
    std::optional<W::FlashPlanned> lastPlanned_{};
    std::optional<Failure>         refused_{};
    Counts                         counts_{};
};

}   // namespace KvasirProbe::SimFlash
