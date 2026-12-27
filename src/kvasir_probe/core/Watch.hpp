#pragma once
// A wait that goes on: a value in the target a client waits for (the Wait request). The probe looks at it with every
// pass of its loop instead of the client asking again and again over its connection. Here: what is waited for and
// whether a look ends it; the reads are the Service's.
#include <cstddef>
#include <cstdint>
#include <kvasir_probe/core/Wire.hpp>
#include <optional>
#include <span>

namespace KvasirProbe {

struct Watch {
    std::uint32_t tag{};   // the request's: its answer carries it, whenever it comes
    std::uint32_t address{};
    std::uint8_t  size{};
    std::uint64_t mask{};
    WaitFor       what{};
    std::uint64_t value{};   // what `what` compares with, under the mask
    ProbeTime     began{};
    ProbeTime     until{};

    std::uint64_t first{};   // the value at the first look, under the mask
    std::uint64_t last{};    // and at the last
    ProbeTime     lastAt{};
    std::uint32_t looks{};

    /// The wait a request asks for, begun at `now`. nullopt: not a request the wire allows.
    [[nodiscard]] static constexpr std::optional<Watch> from(W::Wait const& wait,
                                                             std::uint32_t  tag,
                                                             ProbeTime      now) {
        if(wait.size == 0 || wait.size > Limit::waitBytes) { return std::nullopt; }
        if(wait.what > WaitFor::above) { return std::nullopt; }   // not one of the wire's
        return Watch{.tag     = tag,
                     .address = wait.address,
                     .size    = wait.size,
                     .mask    = wait.mask,
                     .what    = wait.what,
                     .value   = wait.value & wait.mask,
                     .began   = now,
                     .until   = now + wait.timeout,
                     .first   = 0,
                     .last    = 0,
                     .lastAt  = now,
                     .looks   = 0};
    }

    /// A look read `bytes` (the value's, low byte first) at `now`. True: the wait is over - met() says how.
    constexpr bool look(std::span<std::byte const> bytes,
                        ProbeTime                  now) {
        std::uint64_t number{};
        for(std::size_t i = 0; i != bytes.size() && i != sizeof(number); ++i) {
            number |= std::to_integer<std::uint64_t>(bytes[i]) << (8U * i);
        }
        last = number & mask;
        if(looks == 0) { first = last; }
        ++looks;
        lastAt = now;
        return met() || now >= until;
    }

    /// The value at the last look is what is waited for.
    [[nodiscard]] constexpr bool met() const {
        switch(what) {
        case WaitFor::changed:  return last != first;
        case WaitFor::equal:    return last == value;
        case WaitFor::notEqual: return last != value;
        case WaitFor::below:    return last < value;
        case WaitFor::above:    return last > value;
        }
        return false;
    }

    /// Whether the value shows bit `bit` of the word at `word` to the client: the bit is among the value's bytes and
    /// not hidden by the mask.
    [[nodiscard]] constexpr bool shows(std::uint32_t word,
                                       unsigned      bit) const {
        std::uint64_t const byteAt = std::uint64_t{word} + (bit / 8U);
        if(byteAt < address || byteAt >= std::uint64_t{address} + size) { return false; }
        return ((mask >> ((8U * (byteAt - address)) + (bit % 8U))) & 1U) != 0;
    }

    constexpr void answerInto(W::Waited& waited) const {
        waited.met    = met();
        waited.first  = first;
        waited.last   = last;
        waited.waited = lastAt - began;
        waited.looks  = looks;
    }
};

}   // namespace KvasirProbe
