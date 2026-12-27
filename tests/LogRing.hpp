#pragma once
// The firmware's log in the simulated RAM, for the tests that read one through the probe's byte channels: a control
// block with one up ring, as a boot's .data copy leaves it. Byte i of the log is i modulo 256, so a byte lost, told
// twice or out of place shows at the first position it touches.
#include <cstddef>
#include <cstdint>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <uc_log/host_rtt/Rings.hpp>

namespace KvasirProbeTest {

namespace Block = uc_log::host_rtt::Block;

struct LogRing {
    static constexpr std::uint32_t block  = KvasirProbe::SimPlatform::ramBase + 0x1000;
    static constexpr std::uint32_t buffer = KvasirProbe::SimPlatform::ramBase + 0x2000;
    static constexpr std::uint32_t size   = 4096;

    explicit LogRing(SwdSim::Ram& memory) : ram_{memory} {
        for(std::uint32_t i = 0; i != 16; ++i) {
            ram_.writeByte(block + i,
                           static_cast<std::uint8_t>(i < Block::id.size() ? Block::id[i] : '\0'));
        }
        ram_.setWord(block + Block::upCountAt, 1);
        ram_.setWord(block + Block::downCountAt, 0);
        ram_.setWord(descriptor + Block::nameField, 0);
        ram_.setWord(descriptor + Block::bufferField, buffer);
        ram_.setWord(descriptor + Block::sizeField, size);
        ram_.setWord(descriptor + Block::writeOffsetField, 0);
        ram_.setWord(descriptor + Block::readOffsetField, 0);
        ram_.setWord(descriptor + Block::flagsField, 0);
    }

    /// `count` more bytes: all or nothing.
    bool log(std::uint32_t count) {
        auto const wr = ram_.word(descriptor + Block::writeOffsetField);
        auto const rd = ram_.word(descriptor + Block::readOffsetField);
        if(Block::space(size, wr, rd) < count) { return false; }
        for(std::uint32_t i = 0; i != count; ++i) {
            ram_.writeByte(buffer + ((wr + i) % size), static_cast<std::uint8_t>(logged + i));
        }
        ram_.setWord(descriptor + Block::writeOffsetField, (wr + count) % size);
        logged += count;
        return true;
    }

    std::uint32_t logged{};

private:
    static constexpr std::uint32_t descriptor = block + Block::descriptorAt(0);

    SwdSim::Ram& ram_;
};

}   // namespace KvasirProbeTest
