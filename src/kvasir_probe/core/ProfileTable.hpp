#pragma once
// The profiler's counts: how often each address was sampled on each core since the table was last cleared. Open
// addressing in a fixed number of slots, and nothing is ever taken out of the middle: a table is filled, then told
// slot by slot (take), then cleared whole.
//
// A slot is six bytes, in two arrays: the address, and sixteen bits for the core and the count. A table takes no more
// samples than those fifteen bits count to (samplesMax), so no count runs over, however few the addresses are - a core
// that waits in one place has all its samples on one.
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <kvasir_probe/core/Wire.hpp>

namespace KvasirProbe {

/// `SamplesMax`: the most samples between two clears - what a slot's 15 bits count to, unless a test wants to get
/// there.
template<std::size_t Slots, std::uint16_t SamplesMax = 0x7FFF>
    requires(std::has_single_bit(Slots) && Slots >= 8 && Slots <= (std::size_t{1} << 24U)
             && SamplesMax != 0 && SamplesMax <= 0x7FFF)
class ProfileTable {
public:
    /// Addresses the table holds at most: three quarters of its slots, so that the way to an address stays short.
    static constexpr std::size_t capacity{Slots / 4U * 3U};
    /// Samples the table takes between two clears.
    static constexpr std::size_t samplesMax{SamplesMax};

    /// One more sample of `pc` on `core` (0 or 1). False, and nothing counted: the address is new and the table
    /// holds `capacity` of them, or the table took samplesMax samples.
    [[nodiscard]] constexpr bool add(std::uint8_t  core,
                                     std::uint32_t pc) {
        if(samples_ == samplesMax) { return false; }
        auto const tag = tagOf(core);
        for(std::size_t at = slotOf(core, pc);; at = (at + 1U) & (Slots - 1U)) {
            auto& counted = counted_[at];
            if(counted == 0) {
                if(used_ == capacity) { return false; }
                pcs_[at] = pc;
                counted  = static_cast<std::uint16_t>(tag | 1U);
                ++used_;
                break;
            }
            if(pcs_[at] == pc && (counted & coreBit) == tag) {
                ++counted;
                break;
            }
        }
        ++samples_;
        return true;
    }

    [[nodiscard]] constexpr std::size_t used() const { return used_; }

    [[nodiscard]] constexpr bool empty() const { return used_ == 0; }

    /// New addresses the table still takes.
    [[nodiscard]] constexpr std::size_t room() const { return capacity - used_; }

    /// Samples the table still takes, whatever their addresses, as far as room() goes for new ones.
    [[nodiscard]] constexpr std::size_t samplesRoom() const { return samplesMax - samples_; }

    /// The walk over the table: the addresses of `core` behind the walk's place, appended to `out` until it is full.
    /// Whoever walks takes one core to the end (walked()), rewinds, and takes the next.
    template<typename Out>
    constexpr void take(std::uint8_t core,
                        Out&         out) {
        auto const tag = tagOf(core);
        for(; walk_ != Slots && out.size() != out.capacity(); ++walk_) {
            auto const counted = counted_[walk_];
            if(counted != 0 && (counted & coreBit) == tag) {
                out.push_back(PcCount{.pc = pcs_[walk_], .count = counted & countBits});
            }
        }
    }

    /// The walk is at the table's end: a take adds nothing more.
    [[nodiscard]] constexpr bool walked() const { return walk_ == Slots; }

    constexpr void rewind() { walk_ = 0; }

    constexpr void clear() {
        counted_.fill(0);   // an address is read where its count is not 0
        samples_ = 0;
        used_    = 0;
        walk_    = 0;
    }

private:
    static constexpr std::uint32_t coreBit{0x8000U};
    static constexpr std::uint32_t countBits{0x7FFFU};

    [[nodiscard]] static constexpr std::uint32_t tagOf(std::uint8_t core) {
        return (core & 1U) != 0 ? coreBit : 0U;
    }

    // Code addresses differ in their low bits and little else: a multiplication by the golden ratio's odd neighbour
    // spreads them over the high bits, which are taken.
    [[nodiscard]] static constexpr std::size_t slotOf(std::uint8_t  core,
                                                      std::uint32_t pc) {
        auto const mixed = static_cast<std::uint32_t>((pc ^ (core & 1U)) * 0x9E37'79B1U);
        return mixed >> (32U - static_cast<unsigned>(std::countr_zero(Slots)));
    }

    std::array<std::uint32_t, Slots> pcs_{};
    // 0: the slot is free; else the count in the low 15 bits (never 0 in a slot that is used), the core in the top one
    std::array<std::uint16_t, Slots> counted_{};
    std::size_t                      samples_{};
    std::size_t                      used_{};
    std::size_t                      walk_{};
};

}   // namespace KvasirProbe
