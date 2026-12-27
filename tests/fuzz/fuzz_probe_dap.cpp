// libFuzzer: a CMSIS-DAP debugger (core/CmsisDap.hpp) through a control channel of the real Probe on the simulated
// target, over either route - commands back to back as USB delivers them, or packets behind OpenOCD's TCP header. What
// comes is from outside the probe's sessions and nothing checks it before: the lengths in it, the counts, the nesting.
// The input is a program of a host's steps (README.md): commands put together right with fields of the input's, the
// way onto the wire a host takes, queues, headers that lie, raw bytes, a printer beside it, a target whose bus is
// stuck, connections that end anywhere.
//
// Held: every packet behind a header is answered once and in order, by its own command's response - by 0xFF if it holds
// no whole command, or one whose response is longer than a packet, and then only -, and none is longer than the packet
// size; a header that is none ends the connection, and nothing else does; a command's length
// does not change with the bytes behind it; a packet ends within its time; afterwards a debugger and a printer are
// served.
#include "FuzzProbe.hpp"

//
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <kvasir_probe/core/CmsisDap.hpp>
#include <memory>
#include <mp-units/systems/si.h>
#include <span>
#include <utility>
#include <vector>

namespace {

using namespace KvasirProbeFuzz;
using KvasirProbe::SimPlatform;
namespace Cmsis = KvasirProbe::Cmsis;
using Command   = Cmsis::Command;
using State     = Cmsis::Length::State;

constexpr std::uint32_t core0Ap{Kvasir::Swd::Rp2350::Ap::core0};
constexpr std::size_t   debuggerSlotAt{0};
constexpr std::size_t   secondSlotAt{1};
constexpr std::size_t   printerSlotAt{2};

/// Clock periods of a packet behind its deadline: the transfers under way there (CmsisDap.hpp), and the sequences of a
/// DAP_ExecuteCommands, which no deadline ends - all the bits a packet holds.
constexpr std::int64_t periodsPastDeadline{(std::int64_t{Core::TcpDap::packetSize} * 8) + 1'000};

struct Rig {
    SimPlatform platform{};
    Core        probe{platform};
    Pieces      pieces;

    explicit Rig(std::uint8_t seed) : pieces{seed} {
        for(std::uint32_t i = 0; i != 64; ++i) {
            platform.ram.setWord(SimPlatform::ramBase + (4 * i), 0xA5A5'0000U + i);
        }
    }

    void work() {
        platform.pass(std::chrono::microseconds{100});
        for(unsigned i = 0; i != 4; ++i) {
            static_cast<void>(probe.work());
            platform.keepAlive();
        }
    }

    /// The longest a packet may take, at the slowest clock a host asked for.
    [[nodiscard]] std::chrono::microseconds packetMost() const {
        namespace si = mp_units::si;
        auto const kHz
          = std::max<std::int64_t>(platform.slowestCap.numerical_value_in(si::kilo<si::hertz>), 1);
        return Cmsis::packetTime
             + std::chrono::ceil<std::chrono::microseconds>(
                 std::chrono::nanoseconds{periodsPastDeadline * 1'000'000 / kHz});
    }
};

void put16(Bytes&        to,
           std::uint32_t value) {
    append(to,
           std::array{static_cast<std::byte>(value & 0xFFU),
                      static_cast<std::byte>((value >> 8U) & 0xFFU)});
}

void put32(Bytes&        to,
           std::uint32_t value) {
    put16(to, value & 0xFFFFU);
    put16(to, value >> 16U);
}

Bytes of(std::initializer_list<std::uint8_t> values) {
    Bytes out;
    for(auto const value : values) { out.push_back(std::byte{value}); }
    return out;
}

// ---- commands, right by themselves ----------------------------------------------------------------------------------
/// A register's value a host writes: what gets a MEM-AP to the simulated RAM, or four bytes of the input.
std::uint32_t valueOf(Input& in) {
    auto const which = in.byte();
    switch(which >> 5U) {
    case 0:  return SimPlatform::ramBase + (4U * (which & 31U));   // TAR
    case 1:  return 0xA380'0050U | (which & 3U);                   // CSW: byte ... word, increment
    case 2:  return core0Ap | ((which & 1U) != 0 ? 0xD00U : 0U);   // SELECT
    case 3:  return 0x5000'0000U | (which & 1U);                   // CTRL/STAT: power, ORUNDETECT
    case 4:  return 0x1EU;                                         // ABORT: every sticky flag
    case 5:  return which & 31U;
    default: return in.number() | (in.number() << 16U);
    }
}

Bytes simple(Input& in) {
    auto const which = in.byte();
    auto const arg   = static_cast<std::uint8_t>(which >> 4U);
    switch(which & 0x0FU) {
    case 0:
        return of({0x00, static_cast<std::uint8_t>(arg < 10 ? arg : 0xF0U | arg)});   // DAP_Info
    case 1: return of({0x01, arg, 0x01});
    case 2: return of({0x02, static_cast<std::uint8_t>(arg & 3U)});
    case 3: return of({0x03});
    case 4:
        {
            auto out = of({0x04, arg});
            put16(out, in.number());
            put16(out, in.number());
            return out;
        }
    case 5: return of({0x07});
    case 6:
        {
            auto out = of({0x08, 0x00});
            put32(out, valueOf(in));
            return out;
        }
    case 7:
        {
            auto out = of({0x09});
            put16(out, in.number());
            return out;
        }
    case 8: return of({0x0A});
    case 9:
        {
            auto out = of({0x10, static_cast<std::uint8_t>((arg & 1U) != 0 ? 0x80U : 0U), 0x80});
            put32(out, 0);
            return out;
        }
    case 10:
        {
            auto out = of({0x11});
            put32(out,
                  (1U + arg) * 1'000'000U);   // no slower than a board's slowest (HWConfig.hpp)
            return out;
        }
    case 11:
        {
            auto const bits = in.byte();
            auto       out  = of({0x12, bits});
            for(std::size_t i = 0; i != ((bits == 0 ? 256U : bits) + 7U) / 8U; ++i) {
                out.push_back(static_cast<std::byte>(in.byte()));
            }
            return out;
        }
    case 12: return of({0x13, arg});
    case 13:
        {   // DAP_SWD_Sequence: TARGETSEL, or one piece
            if((arg & 1U) != 0) {
                auto out = of({0x1D, 0x03, 0x08, 0x99, 0x85, 0x21});
                put32(out, valueOf(in));
                out.push_back(std::byte{});
                return out;
            }
            return of({0x1D, 0x01, 0x08, in.byte()});
        }
    default: return of({in.byte()});   // a command by its byte alone: most are not known
    }
}

Bytes transfer(Input& in) {
    auto const count = static_cast<std::uint8_t>(in.byte() % 24U);
    auto       out   = of({0x05, 0x00, count});
    for(unsigned i = 0; i != count; ++i) {
        auto const request = in.byte();
        out.push_back(std::byte{request});
        if((request & Cmsis::Request::read) == 0 || (request & Cmsis::Request::matchValue) != 0) {
            put32(out, valueOf(in));
        }
    }
    return out;
}

Bytes block(Input& in) {
    auto const request = in.byte();
    auto const count   = in.byte();
    auto       out     = of({0x06, 0x00, count, 0x00, request});
    if((request & Cmsis::Request::read) == 0) {
        for(unsigned i = 0; i != count; ++i) { put32(out, valueOf(in)); }
    }
    return out;
}

Bytes anyCommand(Input& in) {
    switch(in.byte() % 4U) {
    case 0:  return transfer(in);
    case 1:  return block(in);
    default: return simple(in);
    }
}

/// Whether a whole command's response, as long as the spec has it, is longer than a packet: only a block of reads and a
/// run of captured sequences can be (a DAP_Transfer has at most 255 reads, a word each).
bool answersTooMuch(Bytes const& command) {
    auto const  at = [&](std::size_t i) { return std::to_integer<std::uint8_t>(command[i]); };
    std::size_t response{};
    if(at(0) == std::to_underlying(Command::transferBlock)) {
        // the command, a count of 16 bits, the response, a word for each read
        std::size_t const count = at(2) | (std::size_t{at(3)} << 8U);
        response                = 4 + ((at(4) & Cmsis::Request::read) != 0 ? 4 * count : 0);
    } else if(at(0) == std::to_underlying(Command::swdSequence)) {
        // the command, its status, what every input sequence captured
        response        = 2;
        std::size_t pos = 2;
        for(unsigned i = 0; i != at(1); ++i) {
            auto const        info = at(pos++);
            unsigned const    bits = info & Cmsis::Sequence::cycles;
            std::size_t const n    = ((bits == 0 ? 64U : bits) + 7U) / 8U;
            if((info & Cmsis::Sequence::input) != 0) {
                response += n;
            } else {
                pos += n;
            }
        }
    }
    return response > Core::TcpDap::packetSize;
}

/// DAP_ExecuteCommands or DAP_QueueCommands around up to seven commands.
Bytes atomic(Command kind,
             Input&  in) {
    auto const count = static_cast<std::uint8_t>(in.byte() % 8U);
    auto       out   = of({std::to_underlying(kind), count});
    for(unsigned i = 0; i != count; ++i) { append(out, anyCommand(in)); }
    return out;
}

// ---- the host -------------------------------------------------------------------------------------------------------
class Debugger {
public:
    Debugger(Rig&         rig,
             Cmsis::Input route,
             std::size_t  slot)
      : rig_{rig}
      , route_{route}
      , line_{rig.probe,
              slot} {}

    void open() {
        if(line_.isOpen()) { return; }
        line_.open(framed() ? std::span<std::byte const>{Cmsis::routeBytes<Cmsis::tcpRoute>}
                            : std::span<std::byte const>{Cmsis::routeBytes<Cmsis::usbRoute>});
        expected_.clear();
        queued_.clear();
        raw_    = false;
        broken_ = false;
    }

    void close() {
        settle();
        line_.close();
    }

    [[nodiscard]] bool framed() const { return route_ == Cmsis::Input::framed; }

    /// A packet as the host's driver sends it.
    void packet(Bytes const& payload) {
        if(!line_.isOpen()) { return; }
        if(!framed()) {
            line_.send(payload);
            return;
        }
        if(payload.size() > Core::TcpDap::packetSize) {
            return broken(payload.size(), Cmsis::Tcp::request);
        }
        header(payload.size(), Cmsis::Tcp::request);
        line_.send(payload);
        foretell(payload);
    }

    /// A header that is none: too long, or of another type. (`length` behind it is not sent.)
    void broken(std::size_t  length,
                std::uint8_t type) {
        if(!line_.isOpen() || !framed()) { return; }
        if(type == Cmsis::Tcp::request && length <= Core::TcpDap::packetSize) { return; }
        header(length, type);
        if(raw_ || broken_) { return; }
        // the queue in front of it is carried out before the connection ends
        for(auto const& waiting : std::exchange(queued_, {})) { expected_.push_back(waiting); }
        broken_ = true;
    }

    void raw(Bytes const& bytes) {
        if(!line_.isOpen() || bytes.empty()) { return; }
        line_.send(bytes);
        raw_ = true;
    }

    void turns(unsigned n) {
        for(; n != 0; --n) { static_cast<void>(line_.turn(rig_.pieces)); }
    }

    void settle() {
        bool const wasOpen = line_.isOpen();
        line_.settle(rig_.pieces);
        judge(wasOpen);
    }

    /// DAP_Info answers it: it is served.
    void isServed() {
        open();
        packet(of({0x00, 0xFE}));
        settle();
        hold(answers_ == 1, "a debugger that comes afterwards is not answered");
        line_.close();
    }

private:
    static constexpr std::uint8_t refused{0xFF};   // expected_: no response of a command's

    void header(std::size_t  length,
                std::uint8_t type) {
        std::array<std::byte, Cmsis::Tcp::headerBytes> bytes{};
        Cmsis::Tcp::write(bytes, static_cast<std::uint16_t>(length), type);
        line_.send(bytes);
    }

    // What the packet is answered with: the first byte of its response.
    void foretell(Bytes const& payload) {
        if(raw_ || broken_) { return; }
        auto const measured = Cmsis::measure(payload, Core::TcpDap::packetSize);
        bool const whole    = measured.state == State::complete;
        bool const answered = whole && !answersTooMuch(payload);
        auto const command  = whole ? std::to_integer<std::uint8_t>(payload[0]) : refused;
        if(whole && command == std::to_underlying(Command::queueCommands)) {
            queued_.push_back(std::to_underlying(Command::executeCommands));
            // as many as a host may have in flight, and one: carried out without waiting for the queue's end
            if(queued_.size() != Core::TcpDap::packetCount + 1U) { return; }
        }
        for(auto const& waiting : std::exchange(queued_, {})) { expected_.push_back(waiting); }
        if(!answered) {
            expected_.push_back(refused);
        } else if(command != std::to_underlying(Command::queueCommands)
                  && command != std::to_underlying(Command::transferAbort))
        {
            expected_.push_back(command);
        }
    }

    void judge(bool wasOpen) {
        std::span<std::byte const> bytes{line_.got};
        answers_ = 0;
        while(!bytes.empty()) {
            auto const header = Cmsis::Tcp::header(bytes);
            hold(header && header->type == Cmsis::Tcp::response,
                 "a response without a header, or behind another's end");
            std::size_t const length = header ? header->length : 0;
            auto const        most = framed() ? Core::TcpDap::packetSize : Core::UsbDap::packetSize;
            hold(length != 0 && length <= most, "a response longer than a packet, or empty");
            hold(bytes.size() >= Cmsis::Tcp::headerBytes + length, "a response cut short");
            auto const first = std::to_integer<std::uint8_t>(bytes[Cmsis::Tcp::headerBytes]);
            if(framed() && answers_ < expected_.size()) {
                hold(first == expected_[answers_],
                     "a packet answered with another command's response, or refused");
            } else {
                hold(!framed() || raw_, "a response to no packet");
            }
            bytes = bytes.subspan(Cmsis::Tcp::headerBytes + length);
            ++answers_;
        }
        if(framed() && !raw_) {
            hold(answers_ == expected_.size(), "a packet without its response");
            hold(!wasOpen || line_.isOpen() != broken_,
                 "the connection ended, or went on, against its headers");
        }
        hold(framed() || !line_.endedByProbe, "a stream of commands was ended by the probe");
    }

    Rig&                      rig_;
    Cmsis::Input              route_;
    Line                      line_;
    std::vector<std::uint8_t> expected_{};
    std::vector<std::uint8_t> queued_{};
    std::size_t               answers_{};
    bool raw_{};      // bytes without a header were sent: nothing is foretold any more
    bool broken_{};   // a header that is none was
};

/// OpenOCD's way onto the wire of a port that sleeps (adi_v5_swd.c swd_connect_single), and the power requested.
void ontoTheWire(Debugger& debugger) {
    debugger.packet(of({0x02, 0x01}));
    debugger.packet(of({0x13, 0x00}));
    debugger.packet(of({0x12, 40, 0xff, 0x75, 0x77, 0x77, 0x67}));
    debugger.packet(of({0x12, 224,  0xff, 0x92, 0xf3, 0x09, 0x62, 0x95, 0x2d, 0x85,
                        0x86, 0xe9, 0xaf, 0xdd, 0xe3, 0xa2, 0x0e, 0xbc, 0x19, 0xa0,
                        0xf1, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00}));
    auto setup = of({0x05, 0x00, 0x04, 0x02, 0x00});
    put32(setup, 0x1E);
    setup.push_back(std::byte{0x08});
    put32(setup, core0Ap | 0xD00U);
    setup.push_back(std::byte{0x04});
    put32(setup, 0x5000'0000U);
    debugger.packet(setup);
}

/// A command's length is in its own bytes: the same with fewer behind it, and `partial` until they are all there.
void lengthsHold(Bytes const& bytes) {
    for(std::size_t const limit : {Core::UsbDap::packetSize, Core::TcpDap::packetSize}) {
        auto const whole = Cmsis::measure(bytes, limit);
        for(std::size_t n = 0; n != bytes.size(); ++n) {
            auto const part = Cmsis::measure(std::span<std::byte const>{bytes}.first(n), limit);
            if(part.state == State::partial) {
                hold(part.bytes > n,
                     "a command that needs no more bytes than there are is not whole");
            } else {
                hold(part == whole, "a command's length changed with the bytes behind it");
            }
        }
        hold(whole.state != State::complete
               || (whole.bytes <= bytes.size() && whole.bytes <= limit),
             "a command longer than its bytes or a packet");
    }
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    Input in{
      std::span{data, size}
    };
    auto const rig   = std::make_unique<Rig>(in.byte());
    auto const how   = in.byte();
    auto const route = (how & 1U) != 0 ? Cmsis::Input::framed : Cmsis::Input::stream;
    Debugger   debugger{*rig, route, debuggerSlotAt};
    debugger.open();
    if((how & 2U) != 0) { ontoTheWire(debugger); }
    while(!in.done()) {
        auto const op = in.byte();
        switch(op >> 4U) {
        case 0:
        case 1:
        case 2:   debugger.packet(simple(in)); break;
        case 3:
        case 4:
        case 5:   debugger.packet(transfer(in)); break;
        case 6:   debugger.packet(block(in)); break;
        case 7:   debugger.packet(atomic(Command::executeCommands, in)); break;
        case 8:   debugger.packet(atomic(Command::queueCommands, in)); break;
        case 9:   // a payload whose fields may say more than there is
            {
                auto const payload = in.bytes(in.byte());
                lengthsHold(payload);
                debugger.packet(payload);
            }
            break;
        case 10:   debugger.raw(in.bytes(1U + (op & 15U))); break;
        case 11:   debugger.broken(in.number(), static_cast<std::uint8_t>(op & 3U)); break;
        case 12:   ontoTheWire(debugger); break;
        case 13:   // the target: its bus stuck, or free again
            rig->platform.busStuck = (op & 1U) != 0;
            break;
        case 14:
            if((op & 1U) != 0) {
                debugger.settle();
                isServed(rig->probe, printerSlotAt);
            } else {
                debugger.close();
                debugger.open();
            }
            break;
        case 15: debugger.turns(op & 15U); break;
        default: break;
        }
        rig->work();
        hold(rig->platform.longestUnfed() <= rig->packetMost(), "a packet outlasts its time");
    }
    debugger.close();
    hold(rig->platform.longestUnfed() <= rig->packetMost(), "a packet outlasts its time");
    rig->platform.busStuck = false;
    Debugger{*rig, route, secondSlotAt}.isServed();
    isServed(rig->probe, printerSlotAt);
    return 0;
}
