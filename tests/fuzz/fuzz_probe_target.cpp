// libFuzzer: a target that goes wrong while the probe reads its log. What the probe takes from a target nobody checks
// before: the RTT control block, its descriptors and offsets, the epoch, the core's status - after a crash, a wrong
// flash read or a reset in the middle of a write they hold anything. The input is a program of steps (README.md): the
// target logs, overwrites its own blocks, halts, locks up, sleeps, resets, boots; its bus faults or is stuck; clients
// ask beside it, close, and come back.
//
// Held: AddressSanitizer, UBSan and the containers' asserts say nothing; the pump comes to rest within a bounded
// number of steps; every block of the stream reads back as one; and once the target runs again, a client that comes
// afterwards opens its RTT and gets what is logged then, byte for byte.
#include "FuzzProbe.hpp"

//
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir_probe/core/Service.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <uc_log/host_rtt/Rings.hpp>
#include <variant>
#include <vector>

namespace {

using namespace KvasirProbe;
using KvasirProbeFuzz::hold;
using KvasirProbeFuzz::Input;
namespace Block = uc_log::host_rtt::Block;
namespace si    = mp_units::si;

/// The firmware's side, where the probe looks for it.
struct Firmware {
    static constexpr std::uint32_t                    epoch     = SimPlatform::ramBase + 0x0100;
    static constexpr std::uint32_t                    announced = SimPlatform::ramBase + 0x0200;
    static constexpr std::uint32_t                    block     = SimPlatform::ramBase + 0x1000;
    static constexpr std::uint32_t                    buffer    = SimPlatform::ramBase + 0x2000;
    static constexpr std::uint8_t                     rings     = 3;   // two up, one down
    static constexpr std::array<std::uint32_t, rings> sizes{4096, 1000, 64};

    SwdSim::Ram& ram;

    static constexpr std::uint32_t descriptor(std::uint32_t ring) {
        return block + Block::descriptorAt(ring);
    }

    void start() {
        ram.setWord(announced, 0);
        for(std::uint32_t i = 0; i != 16; ++i) {
            ram.writeByte(block + i,
                          static_cast<std::uint8_t>(i < Block::id.size() ? Block::id[i] : '\0'));
        }
        ram.setWord(block + Block::upCountAt, 2);
        ram.setWord(block + Block::downCountAt, 1);
        for(std::uint32_t ring = 0; ring != rings; ++ring) {
            auto const at = descriptor(ring);
            ram.setWord(at + Block::bufferField, buffer + (0x1000U * ring));
            ram.setWord(at + Block::sizeField, sizes.at(ring));
            ram.setWord(at + Block::writeOffsetField, 0);
            ram.setWord(at + Block::readOffsetField, 0);
        }
    }

    void boot() {
        auto const odd = ram.word(epoch) | 1U;
        ram.setWord(epoch, odd);
        start();
        ram.setWord(epoch, odd + 1U);
    }

    /// `count` bytes into up ring 0 as the firmware would, wherever its descriptor stands now.
    bool log(std::uint8_t  from,
             std::uint32_t count) {
        auto const at   = descriptor(0);
        auto const size = ram.word(at + Block::sizeField);
        auto const wr   = ram.word(at + Block::writeOffsetField);
        auto const rd   = ram.word(at + Block::readOffsetField);
        if(size != sizes[0] || wr >= size || rd >= size) { return false; }
        if(Block::space(size, wr, rd) < count) { return false; }
        for(std::uint32_t i = 0; i != count; ++i) {
            ram.writeByte(buffer + ((wr + i) % size), static_cast<std::uint8_t>(from + i));
        }
        ram.setWord(at + Block::writeOffsetField, (wr + count) % size);
        return true;
    }
};

struct Rig {
    SimPlatform                 platform{};
    Firmware                    firmware{platform.ram};
    Service<SimPlatform>        service{platform};
    W::Answer                   answer{};
    std::uint32_t               tag{};
    std::optional<std::uint8_t> client{};
    bool                        over{};   // take(): the client was told that its RTT session ended

    Rig() { firmware.start(); }

    template<typename Request>
    typename Request::Reply const* ask(std::uint8_t   slot,
                                       Request const& request) {
        service.handle(slot, W::Request{.tag = ++tag, .body = W::Body{request}}, answer);
        return answer.result ? std::get_if<typename Request::Reply>(&*answer.result) : nullptr;
    }

    void pump() {
        // each step is at most one pass: at rest long before this, whatever the target holds
        unsigned steps{};
        while(service.work()) { hold(++steps != 20'000, "the pump does not come to rest"); }
        service.drainEvents([](auto const&) {});
    }

    void pass(std::chrono::microseconds time) {
        platform.pass(time);
        pump();
    }

    void come() {
        if(client) { return; }
        auto const slot = service.open();
        if(!slot) { KvasirProbeFuzz::fail("no slot for a client though none is there"); }
        client = slot;
        W::Hello hello{};
        hello.client = Kvasir::StaticString<Limit::name>{"fuzz"};
        hold(ask(*slot, hello) != nullptr, "a client gets no Welcome");
        attach();
    }

    bool attach() {
        auto const slot = client;
        if(!slot) { return false; }
        bool const attached
          = ask(
              *slot,
              W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
         != nullptr;
        service.setStream(*slot, true);
        return attached;
    }

    bool openRtt() {
        if(!client) { return false; }
        return ask(*client,
                   W::RttOpen{.block     = Firmware::block,
                              .buffers   = Firmware::rings,
                              .epoch     = Firmware::epoch,
                              .announced = Firmware::announced,
                              .lossless  = true,
                              .resume    = {}})
            != nullptr;
    }

    void go() {
        if(!client) { return; }
        service.close(*client);
        client.reset();
    }

    /// What the stream holds for the client, taken and acknowledged: the bytes of up ring 0.
    std::vector<std::uint8_t> take() {
        std::vector<std::uint8_t> out;
        if(!client) { return out; }
        auto const place = service.ringOfSlot(*client);
        if(!place) { return out; }
        std::array<std::byte, streamFrameBytes> frame{};
        std::optional<std::uint64_t>            position{};
        while(auto const n = service.rttStream().take(*place, frame)) {
            hold(n <= frame.size(), "a frame longer than it may be");
            W::Block block{};
            hold(Frame::take(std::span<std::byte const>{frame}.first(n), block).has_value(),
                 "a block of the stream that does not read back");
            if(auto const* const data = std::get_if<W::RttData>(&block.body)) {
                hold(data->ring < Firmware::rings, "bytes of a ring the target does not have");
                if(data->ring == 0) {
                    for(auto const b : data->data) {
                        out.push_back(std::to_integer<std::uint8_t>(b));
                    }
                }
            }
            if(auto const* const event = std::get_if<W::RttEvent>(&block.body)) {
                over = over || event->what == RttChange::reinit
                    || event->what == RttChange::offsetsOutOfRange;
            }
            if(std::holds_alternative<W::RttSession>(block.body)) { over = false; }
            if(block.position) { position = block.position; }
        }
        if(position) { service.acknowledge(*client, *position); }
        return out;
    }
};

/// A value a crashed firmware leaves: small, at an edge, an address, or anything.
std::uint32_t valueOf(Input& in) {
    auto const which = in.byte();
    switch(which >> 5U) {
    case 0:  return which & 31U;
    case 1:  return Firmware::sizes[0] - 16U + (which & 31U);
    case 2:  return 0xFFFF'FFFFU - (which & 31U);
    case 3:  return SimPlatform::ramBase + SimPlatform::ramSize - 16U + (which & 31U);
    case 4:  return SimPlatform::ramBase + in.number();
    case 5:  return 0x8000'0000U >> (which & 31U);
    default: return in.number() | (in.number() << 16U);
    }
}

void step(Rig&   rig,
          Input& in) {
    auto const what = in.byte();
    auto const arg  = static_cast<std::uint8_t>(what >> 4U);
    auto&      core = rig.platform.core0;
    auto&      ram  = rig.platform.ram;
    switch(what & 0x0FU) {
    case 0:   static_cast<void>(rig.firmware.log(in.byte(), 1U + in.number() % 4095U)); break;
    case 1:   // a word of the control block or a descriptor
        ram.setWord(Firmware::block + (4U * (in.byte() % 24U)), valueOf(in));
        break;
    case 2:   ram.setWord(Firmware::epoch + (4U * (arg & 3U)), valueOf(in)); break;
    case 3:   ram.setWord(Firmware::announced + (4U * (arg & 3U)), valueOf(in)); break;
    case 4:   // a run of rubbish anywhere in the low RAM
        {
            auto const at = SimPlatform::ramBase + (4U * (in.number() % 0x1000U));
            for(std::uint32_t i = 0; i <= arg; ++i) { ram.setWord(at + (4U * i), valueOf(in)); }
            break;
        }
    case 5: core.halted = (arg & 1U) != 0; break;
    case 6: core.lockedUp = (arg & 1U) != 0; break;
    case 7: core.sleeping = (arg & 1U) != 0; break;
    case 8:
        core.reset();
        if((arg & 1U) != 0) { rig.firmware.boot(); }
        break;
    case 9:  rig.firmware.boot(); break;
    case 10: rig.platform.busFaults = (arg & 1U) != 0; break;
    case 11: rig.platform.busStuck = (arg & 1U) != 0; break;
    case 12: rig.pass(std::chrono::microseconds{1U + (std::uint32_t{in.byte()} << arg)}); break;
    case 13: static_cast<void>(rig.take()); break;
    case 14:
        if((arg & 1U) != 0) {
            rig.go();
        } else {
            rig.come();
            static_cast<void>(rig.openRtt());
        }
        break;
    default:
        if(!rig.client) { break; }
        switch(arg & 7U) {
        case 0: static_cast<void>(rig.ask(*rig.client, W::Halt{})); break;
        case 1: static_cast<void>(rig.ask(*rig.client, W::Go{})); break;
        case 2: static_cast<void>(rig.ask(*rig.client, W::CoreStatus{})); break;
        case 3: static_cast<void>(rig.ask(*rig.client, W::RttClose{})); break;
        case 4: static_cast<void>(rig.attach()); break;
        case 5:
            static_cast<void>(rig.ask(*rig.client,
                                      W::Reset{.kind         = ResetKind::system,
                                               .haltAtVector = (arg & 8U) != 0,
                                               .low          = Millis{0},
                                               .before       = {}}));
            break;
        case 6:
            {
                W::RttWrite write{};
                write.ring = static_cast<std::uint8_t>(2U + (arg >> 3U));
                for(unsigned i = 0; i != 40; ++i) { write.data.push_back(std::byte{0x5A}); }
                static_cast<void>(rig.ask(*rig.client, write));
                break;
            }
        default: static_cast<void>(rig.openRtt()); break;
        }
        break;
    }
    rig.pump();
}

/// The target runs again, booted; whoever comes now is served.
void afterwards(Rig& rig) {
    rig.go();
    rig.platform.busFaults = false;
    rig.platform.busStuck  = false;
    auto& core             = rig.platform.core0;
    core.lockedUp          = false;
    core.sleeping          = false;
    core.halted            = false;
    core.reset();
    core.halted = false;
    rig.firmware.boot();
    // whatever the probe still waits for (a client that may come back, a quiet behind a reset) is over
    for(unsigned i = 0; i != 40; ++i) { rig.pass(std::chrono::seconds{1}); }
    rig.come();
    hold(rig.attach(), "a target that runs again cannot be attached");
    hold(rig.openRtt(), "a target that runs again gets no RTT session");
    rig.pass(std::chrono::milliseconds{500});
    static_cast<void>(rig.take());
    // a boot ends the pump's session, told by the pass that meets it: a client opens again then, as the printer does
    rig.firmware.boot();
    rig.pass(std::chrono::milliseconds{500});
    static_cast<void>(rig.take());
    hold(rig.firmware.log(7, 100), "the probe left the ring's read offset standing or broken");
    rig.over = false;
    std::vector<std::uint8_t> bytes;
    for(unsigned i = 0; i != 20; ++i) {
        rig.pass(std::chrono::milliseconds{10});
        auto const more = rig.take();
        bytes.insert(bytes.end(), more.begin(), more.end());
        if(rig.over) {
            rig.over = false;
            hold(rig.openRtt(), "a target that booted again gets no RTT session");
        }
    }
    hold(bytes.size() == 100, "what is logged afterwards does not arrive once");
    for(std::size_t i = 0; i != bytes.size(); ++i) {
        hold(bytes[i] == static_cast<std::uint8_t>(7 + i),
             "what is logged afterwards arrives wrong");
    }
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    Input in{
      std::span{data, size}
    };
    Rig rig{};
    rig.come();
    hold(rig.openRtt(), "a target that runs gets no RTT session");
    for(unsigned steps = 0; !in.done() && steps != 200; ++steps) { step(rig, in); }
    afterwards(rig);
    return 0;
}
