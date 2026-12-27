// RTT on the probe (src/kvasir_probe/core/RttPump.hpp, the Service's RTT requests and its work() step) on the
// simulated platform. The firmware's side of the rings is played here, in the simulated target's RAM: a control block,
// records written the way rtt.hpp writes them (bytes first, then the write offset), a boot that re-initialises it.
// What the probe read comes out of the stream ring as blocks, for every client that opened RTT.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <kvasir_probe/core/RttPump.hpp>
#include <kvasir_probe/core/Service.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <memory>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string_view>
#include <test_harness.hpp>
#include <uc_log/host_rtt/Rings.hpp>
#include <utility>
#include <variant>
#include <vector>

namespace {

using namespace KvasirProbe;
namespace Block = uc_log::host_rtt::Block;
namespace si    = mp_units::si;
using Kvasir::Test::test;
using SwdSim::ResetBit;
using Name = Kvasir::StaticString<Limit::name>;

// The firmware's side: a control block with two up rings and a down ring in the simulated RAM, the RTT epoch beside it.
struct Firmware {
    static constexpr std::uint32_t block = SimPlatform::ramBase + 0x1000;
    static constexpr std::uint32_t epoch = SimPlatform::ramBase + 0x0100;
    // kvasir_announced_reset (Kvasir_SDK Runtime/AnnouncedReset.hpp): magic, armed, request, ack
    static constexpr std::uint32_t announced = SimPlatform::ramBase + 0x0200;
    static constexpr std::uint32_t firstBuf  = SimPlatform::ramBase + 0x2000;
    static constexpr std::uint32_t firstSize = 4096;
    static constexpr std::uint32_t smallBuf  = SimPlatform::ramBase + 0x4000;
    static constexpr std::uint32_t smallSize = 1000;
    static constexpr std::uint32_t downBuf   = SimPlatform::ramBase + 0x5000;
    static constexpr std::uint32_t downSize  = 64;
    static constexpr std::uint8_t  buffers   = 3;

    explicit Firmware(SwdSim::Ram& ram) : ram_{ram} { start(); }

    // the blocks as a boot's .data copy leaves them
    void start() {
        ram_.setWord(announced, AnnouncedReset::magicValue);
        for(std::uint32_t word = 1; word != 4; ++word) { ram_.setWord(announced + (4 * word), 0); }
        for(std::uint32_t i = 0; i != 16; ++i) {
            ram_.writeByte(block + i,
                           static_cast<std::uint8_t>(i < Block::id.size() ? Block::id[i] : '\0'));
        }
        ram_.setWord(block + Block::upCountAt, 2);
        ram_.setWord(block + Block::downCountAt, 1);
        describe(0, firstBuf, firstSize);
        describe(1, smallBuf, smallSize);
        describe(2, downBuf, downSize);
    }

    // a boot nobody announced: the epoch odd, the block re-initialised, the epoch even
    void boot() {
        auto const odd = ram_.word(epoch) | 1U;
        ram_.setWord(epoch, odd);
        start();
        ram_.setWord(epoch, odd + 1U);
    }

    // `count` bytes into up ring `ring`, counting on from `from`: all or nothing, the offset after the bytes
    bool log(std::size_t   ring,
             std::uint8_t  from,
             std::uint32_t count) {
        auto const at   = descriptor(ring);
        auto const size = ram_.word(at + Block::sizeField);
        auto const wr   = ram_.word(at + Block::writeOffsetField);
        auto const rd   = ram_.word(at + Block::readOffsetField);
        if(Block::space(size, wr, rd) < count) { return false; }
        auto const buffer = ram_.word(at + Block::bufferField);
        for(std::uint32_t i = 0; i != count; ++i) {
            ram_.writeByte(buffer + ((wr + i) % size), static_cast<std::uint8_t>(from + i));
        }
        ram_.setWord(at + Block::writeOffsetField, (wr + count) % size);
        return true;
    }

    // everything the down ring holds, taken
    std::vector<std::uint8_t> received() {
        auto const                at     = descriptor(2);
        auto const                size   = ram_.word(at + Block::sizeField);
        auto const                wr     = ram_.word(at + Block::writeOffsetField);
        auto const                buffer = ram_.word(at + Block::bufferField);
        auto                      rd     = ram_.word(at + Block::readOffsetField);
        std::vector<std::uint8_t> out;
        while(rd != wr) {
            out.push_back(ram_.readByte(buffer + rd).value_or(0));
            rd = (rd + 1U) % size;
        }
        ram_.setWord(at + Block::readOffsetField, rd);
        return out;
    }

    // The firmware announces its reset (AnnouncedReset::announce()): `request` (bits 31:16 the stay-away in 100 ms)
    void announce(std::uint32_t request) { ram_.setWord(announced + 8, request); }

    [[nodiscard]] std::uint32_t armed() const { return ram_.word(announced + 4); }

    [[nodiscard]] std::uint32_t ack() const { return ram_.word(announced + 12); }

    // a printer armed the block in this boot (and was killed: it never disarmed it)
    void armedByAPrinter() { ram_.setWord(announced + 4, AnnouncedReset::hostArmed); }

    [[nodiscard]] std::uint32_t readOffset(std::size_t ring) const {
        return ram_.word(descriptor(ring) + Block::readOffsetField);
    }

    // the bytes up ring `ring` holds that nobody has read yet
    [[nodiscard]] std::uint32_t filled(std::size_t ring) const {
        auto const at   = descriptor(ring);
        auto const size = ram_.word(at + Block::sizeField);
        return (ram_.word(at + Block::writeOffsetField) + size - readOffset(ring)) % size;
    }

    // a reader before the probe left up ring `ring`'s read offset at `offset`
    void setReadOffset(std::size_t   ring,
                       std::uint32_t offset) {
        ram_.setWord(descriptor(ring) + Block::readOffsetField, offset);
    }

private:
    static constexpr std::uint32_t descriptor(std::size_t index) {
        return block + Block::descriptorAt(index);
    }

    void describe(std::size_t   index,
                  std::uint32_t buffer,
                  std::uint32_t size) {
        auto const at = descriptor(index);
        ram_.setWord(at + Block::nameField, 0);
        ram_.setWord(at + Block::bufferField, buffer);
        ram_.setWord(at + Block::sizeField, size);
        ram_.setWord(at + Block::writeOffsetField, 0);
        ram_.setWord(at + Block::readOffsetField, 0);
        ram_.setWord(at + Block::flagsField, 0);
    }

    SwdSim::Ram& ram_;
};

// Every block the stream ring `ring` has for the subscriber in `place`, taken as a connection takes them (handed
// out, not acknowledged) - at most `most` of them.
template<typename Ring>
std::vector<W::Block> takenOf(Ring&        ring,
                              std::uint8_t place,
                              std::size_t  most = 100'000) {
    std::vector<W::Block>                   out;
    std::array<std::byte, streamFrameBytes> frame{};
    while(out.size() != most) {
        auto const n = ring.take(place, frame);
        if(n == 0) { break; }
        W::Block   block{};
        auto const taken = Frame::take(std::span<std::byte const>{frame}.first(n), block);
        CHECK(taken.has_value());
        CHECK(block.position
                .has_value());   // every block of the ring is known by where it stands in it
        out.push_back(block);
    }
    return out;
}

// The same, and acknowledged as a client that has them does: the last one acknowledges all.
template<typename Ring>
std::vector<W::Block> blocksOf(Ring&        ring,
                               std::uint8_t place,
                               std::size_t  most = 100'000) {
    auto blocks = takenOf(ring, place, most);
    if(!blocks.empty()) {
        if(auto const position = blocks.back().position) {
            static_cast<void>(ring.acknowledge(place, *position));
        }
    }
    return blocks;
}

// The pump without a probe around it: the firmware's RAM read directly, and a hook in front of every memory access -
// what a test puts between two accesses of a pass (a boot), or makes fail.
struct Direct {
    SwdSim::Ram&                  ram;
    std::function<bool(unsigned)> before{};   // the access's number; false: it fails
    unsigned                      accesses{};
    std::chrono::microseconds     time{};

    bool allowed() {
        auto const n = accesses++;
        return !before || before(n);
    }

    bool read(std::uint32_t        address,
              std::span<std::byte> out) {
        if(!allowed()) { return false; }
        for(std::size_t i = 0; i != out.size(); ++i) {
            auto const byte = ram.readByte(address + static_cast<std::uint32_t>(i));
            if(!byte) { return false; }
            out[i] = static_cast<std::byte>(*byte);
        }
        return true;
    }

    bool write(std::uint32_t              address,
               std::span<std::byte const> data) {
        if(!allowed()) { return false; }
        for(std::size_t i = 0; i != data.size(); ++i) {
            if(!ram.writeByte(address + static_cast<std::uint32_t>(i),
                              std::to_integer<std::uint8_t>(data[i])))
            {
                return false;
            }
        }
        return true;
    }

    bool writeWord(std::uint32_t address,
                   std::uint32_t value) {
        if(!allowed()) { return false; }
        ram.setWord(address, value);
        return true;
    }

    std::chrono::microseconds now() {
        time += std::chrono::microseconds{1};
        return time;
    }

    void wait(std::chrono::microseconds t) { time += t; }
};

// Direct with a look at the core in the pump's lists (uc_log::host_rtt::ResetWitness): look number `showsAt` (from 1)
// shows a reset. `answered` may change what a read brought, by the access's number.
struct Looking {
    static constexpr std::uint32_t lookAt = 0xE000'EDF0;

    Direct                                              direct;
    unsigned                                            looks{};
    unsigned                                            showsAt{};
    std::function<void(unsigned, std::span<std::byte>)> answered{};

    bool read(std::uint32_t        address,
              std::span<std::byte> out) {
        if(address == lookAt) {
            std::ranges::fill(out, std::byte{});
            ++looks;
            out[0] = looks == showsAt ? std::byte{1} : std::byte{0};
            return true;
        }
        auto const n = direct.accesses;
        if(!direct.read(address, out)) { return false; }
        if(answered) { answered(n, out); }
        return true;
    }

    // (an Environment has it; nothing here writes bytes)
    [[maybe_unused]] bool write(std::uint32_t              address,
                                std::span<std::byte const> data) {
        return direct.write(address, data);
    }

    bool writeWord(std::uint32_t address,
                   std::uint32_t value) {
        return direct.writeWord(address, value);
    }

    std::chrono::microseconds now() { return direct.now(); }

    void wait(std::chrono::microseconds t) { direct.wait(t); }

    static uc_log::host_rtt::Access resetLook(std::span<std::byte,
                                                        4> out) {
        return uc_log::host_rtt::Access{.address = lookAt, .out = out, .value = 0};
    }

    bool resetSince(std::span<std::byte const> value) {
        std::array<std::byte, 4> word{};
        if(value.empty()) {
            static_cast<void>(read(lookAt, word));
            return word[0] != std::byte{};
        }
        return value[0] != std::byte{};
    }
};

static_assert(uc_log::host_rtt::ResetWitness<Looking>);

struct Bench {
    SimPlatform          platform{};
    Firmware             firmware{platform.ram};
    Service<SimPlatform> service{platform};
    W::Answer            answer{};
    std::uint32_t        tag{};

    template<typename Request>
    W::Answer const& ask(std::uint8_t   slot,
                         Request const& request) {
        W::Request const r{.tag = ++tag, .body = W::Body{request}};
        service.handle(slot, r, answer);
        return answer;
    }

    template<typename R,
             typename Request>
    R const* reply(std::uint8_t   slot,
                   Request const& request) {
        auto const& a = ask(slot, request);
        return a.result ? std::get_if<R>(&*a.result) : nullptr;
    }

    template<typename Request>
    std::optional<Failure> refusal(std::uint8_t   slot,
                                   Request const& request) {
        auto const& a = ask(slot, request);
        return a.result ? std::nullopt : std::optional{a.result.error().why};
    }

    /// A session that said hello, attached core `core` and has its stream channel.
    std::uint8_t client(std::string_view name,
                        std::uint8_t     core = 0) {
        auto const slot = service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{name};
        CHECK(reply<W::Welcome>(slot, hello) != nullptr);
        CHECK(
          reply<W::Attached>(
            slot,
            W::Attach{.chip = Chip::rp2350, .core = core, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
        service.setStream(slot, true);
        return slot;
    }

    static constexpr W::RttOpen open(bool lossless = true) {
        return W::RttOpen{.block     = Firmware::block,
                          .buffers   = Firmware::buffers,
                          .epoch     = Firmware::epoch,
                          .announced = Firmware::announced,
                          .lossless  = lossless,
                          .resume    = {}};
    }

    /// RTT opened on the firmware's block by `slot`.
    W::RttOpened const* openRtt(std::uint8_t slot,
                                bool         lossless = true) {
        return reply<W::RttOpened>(slot, open(lossless));
    }

    /// The time the firmware takes to log `bytes` at test_examples 229's rate (2000 lines of ~12 bytes a second): a
    /// test that logs much for a client away lets it pass, or the pump that waits for a share of the ring would not
    /// come before the ring is full (AwayPace.hpp).
    static constexpr std::chrono::microseconds logTime(std::uint32_t bytes) {
        return std::chrono::microseconds{std::uint64_t{bytes} * 1'000'000U / 24'000U};
    }

    /// `count` bytes into up ring 0, counting on from `from`, and the time that takes at 229's rate; false: refused.
    bool logAtRate(std::uint8_t  from,
                   std::uint32_t count) {
        if(!firmware.log(0, from, count)) { return false; }
        platform.wait(logTime(count));
        return true;
    }

    /// work() until it has nothing more to do; the steps that did something.
    unsigned pump() {
        unsigned steps{};
        while(service.work() && steps != 1000) { ++steps; }
        return steps;
    }

    /// The same once the pass that meets a reset has done so, and behind the time nothing of the target is believed then
    /// (uc_log::host_rtt::Rings::resetQuiet).
    unsigned pumpBehindReset() {
        auto const steps = pump();
        platform.wait(RttPump<1024>::Reader::resetQuiet + std::chrono::milliseconds{1});
        return steps + pump();
    }

    /// Every block the stream ring has for the session in `slot`, handed to its connection and not acknowledged -
    /// at most `most` of them.
    std::vector<W::Block> taken(std::uint8_t slot,
                                std::size_t  most = 100'000) {
        auto const place = service.ringOfSlot(slot);
        return place ? takenOf(service.rttStream(), *place, most) : std::vector<W::Block>{};
    }

    /// The same, and acknowledged by its client (as the byte layer passes a StreamAck on).
    std::vector<W::Block> blocks(std::uint8_t slot,
                                 std::size_t  most = 100'000) {
        auto found = taken(slot, most);
        if(!found.empty()) {
            if(auto const position = found.back().position) {
                service.acknowledge(slot, *position);
            }
        }
        return found;
    }

    /// Whether the stream ring still has something for the session in `slot`, or will have.
    [[nodiscard]] bool subscribed(std::uint8_t slot) {
        auto const place = service.ringOfSlot(slot);
        return place && service.rttStream().subscribed(*place);
    }

    /// Bytes of blocks that went by the session in `slot` since this was asked last.
    std::uint32_t gap(std::uint8_t slot) {
        auto const place = service.ringOfSlot(slot);
        return place ? service.rttStream().takeGap(*place) : 0U;
    }

    /// The number of the mark that is the last block in `blocks`; 0: it is something else.
    static std::uint32_t lastMark(std::vector<W::Block> const& blocks) {
        if(blocks.empty()) { return 0; }
        auto const* const event = std::get_if<W::RttEvent>(&blocks.back().body);
        return event != nullptr && event->what == RttChange::mark ? event->bytes : 0U;
    }

    /// The bytes of up ring `ring` in `blocks`, in order - and whether each block's offset was the count before it.
    static std::vector<std::uint8_t> bytesOf(std::vector<W::Block> const& blocks,
                                             std::uint8_t                 ring,
                                             std::uint32_t                toldBefore = 0) {
        std::vector<std::uint8_t> out;
        for(auto const& block : blocks) {
            auto const* const data = std::get_if<W::RttData>(&block.body);
            if(data == nullptr || data->ring != ring) { continue; }
            CHECK_EQ(data->offset, toldBefore + out.size());
            for(auto const b : data->data) { out.push_back(std::to_integer<std::uint8_t>(b)); }
        }
        return out;
    }

    /// `blocks` in the pieces the pump's sessions make of them: [0] what came in front of the first RttSession
    /// block, [n] what came behind the n-th.
    static std::vector<std::vector<W::Block>> sessions(std::vector<W::Block> const& blocks) {
        std::vector<std::vector<W::Block>> out(1);
        for(auto const& block : blocks) {
            if(std::holds_alternative<W::RttSession>(block.body)) {
                out.emplace_back();
            } else {
                out.back().push_back(block);
            }
        }
        return out;
    }

    static unsigned count(std::vector<W::Block> const& blocks,
                          RttChange                    what) {
        unsigned n{};
        for(auto const& block : blocks) {
            auto const* const event = std::get_if<W::RttEvent>(&block.body);
            if(event != nullptr && event->what == what) { ++n; }
        }
        return n;
    }
};

bool counting(std::vector<std::uint8_t> const& bytes,
              std::uint8_t                     from,
              std::size_t                      count) {
    if(bytes.size() != count) { return false; }
    for(std::size_t i = 0; i != count; ++i) {
        if(bytes[i] != static_cast<std::uint8_t>(from + i)) { return false; }
    }
    return true;
}

void opening() {
    test("RTT needs a target, a stream channel, and a block");
    Bench      b;
    auto const slot = b.service.open().value_or(0);
    W::Hello   hello{};
    hello.client = Name{"a"};
    CHECK(b.reply<W::Welcome>(slot, hello) != nullptr);
    W::RttOpen const open{.block    = Firmware::block,
                          .buffers  = Firmware::buffers,
                          .epoch    = Firmware::epoch,
                          .lossless = true,
                          .resume   = {}};
    CHECK(b.refusal(slot, open) == Failure::notAttached);
    CHECK(b.reply<W::Attached>(
            slot,
            W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
    CHECK(b.refusal(slot, open) == Failure::badRequest);   // no stream channel to tell the bytes on
    b.service.setStream(slot, true);
    auto wrong  = open;
    wrong.block = Firmware::block + 0x40;
    CHECK(b.refusal(slot, wrong) == Failure::noRttBlock);
    wrong         = open;
    wrong.buffers = 2;
    CHECK(b.refusal(slot, wrong) == Failure::noRttBlock);
    wrong       = open;
    wrong.block = 0x9000'0000;   // nothing answers there
    CHECK(b.refusal(slot, wrong) == Failure::accessFault);
    CHECK(!b.service.work());   // no session: nothing to do

    test("opened: the rings as the block describes them, the epoch that fences the session");
    auto const* const opened = b.reply<W::RttOpened>(slot, open);
    CHECK(opened != nullptr);
    if(opened != nullptr) {
        CHECK(opened->fenced && opened->epoch == 0 && !opened->staleSkipped.has_value());
        CHECK(opened->up.size() == 2 && opened->up[0].size == Firmware::firstSize
              && opened->up[1].size == Firmware::smallSize);
        CHECK(opened->down.size() == 1 && opened->down[0].size == Firmware::downSize);
        CHECK(opened->told.size() == 2 && opened->told[0] == 0 && opened->told[1] == 0);
    }
    CHECK(b.refusal(slot, wrong) == Failure::busy);   // another block while this one is read
    CHECK(!b.service.work());                         // quiet rings: nothing to do
}

void bytesInOrder() {
    test("what the firmware logs comes out as blocks, every byte once, in order");
    Bench      b;
    auto const s = b.client("a");
    CHECK(b.openRtt(s) != nullptr);
    CHECK(b.firmware.log(0, 0, 300));
    CHECK(b.pump() == 1);
    auto blocks = b.blocks(s);
    CHECK(blocks.size() == 1 && counting(Bench::bytesOf(blocks, 0), 0, 300));
    if(blocks.size() == 1) {
        auto const* const data = std::get_if<W::RttData>(&blocks[0].body);
        CHECK(data != nullptr && data->epoch == 0 && blocks[0].at > ProbeTime{0});
    }
    CHECK_EQ(b.firmware.readOffset(0), 300U);

    test("more than a block: one pass a block, the ring wrapping");
    CHECK(b.firmware.log(0, 44, 3000));
    CHECK(b.firmware.log(1, 200, 100));
    b.pump();
    blocks = b.blocks(s);
    CHECK(counting(Bench::bytesOf(blocks, 0, 300), 44, 3000));
    CHECK(counting(Bench::bytesOf(blocks, 1), 200, 100));
    CHECK(b.firmware.log(0, 7, 2500));   // across the end of the 4096-byte ring
    b.pump();
    blocks = b.blocks(s);
    CHECK(counting(Bench::bytesOf(blocks, 0, 3300), 7, 2500));
    for(auto const& block : blocks) {
        auto const* const data = std::get_if<W::RttData>(&block.body);
        CHECK(data != nullptr && data->data.size() <= Limit::rttData);
    }
}

void twoClients() {
    test("a second client joins the session: it is told from where on, and both get every block");
    Bench      b;
    auto const first = b.client("a");
    CHECK(b.openRtt(first) != nullptr);
    CHECK(b.firmware.log(0, 0, 500));
    b.pump();
    CHECK(b.openRtt(first) != nullptr);   // asked again: it keeps its place in the stream
    auto const        second = b.client("b");
    auto const* const joined = b.openRtt(second);
    CHECK(joined != nullptr && joined->told.size() == 2 && joined->told[0] == 500);
    CHECK(b.firmware.log(0, 10, 700));
    b.pump();
    auto const forFirst  = b.blocks(first);
    auto const forSecond = b.blocks(second);
    CHECK(Bench::bytesOf(forFirst, 0).size() == 1200);
    CHECK(counting(Bench::bytesOf(forSecond, 0, 500), 10, 700));

    test("one leaves: the other reads on; the last closes and leaves: the session stops");
    CHECK(b.reply<W::RttClosed>(first, W::RttClose{}) != nullptr);
    CHECK(b.firmware.log(0, 3, 50));
    b.pump();
    CHECK(counting(Bench::bytesOf(b.blocks(second), 0, 1200), 3, 50));
    CHECK(b.reply<W::RttClosed>(second, W::RttClose{}) != nullptr);   // it said it goes
    b.service.close(second);
    CHECK(b.firmware.log(0, 9, 50));
    CHECK(!b.service.work());
    CHECK_EQ(b.firmware.readOffset(0), 1250U);   // what nobody takes stays in the target
    CHECK(b.refusal(first, W::RttDrain{}) == Failure::badRequest);
}

void heldBack() {
    test("a client that wants every byte and takes none: the pump stops, the target's ring fills");
    Bench      b;
    auto const s = b.client("a");
    CHECK(b.openRtt(s, true) != nullptr);
    unsigned     logged{};
    std::uint8_t next{};
    while(logged != 200 && b.firmware.log(0, next, 1000)) {
        next = static_cast<std::uint8_t>(next + 1000);
        ++logged;
        b.pump();
    }
    CHECK(logged > 50 && logged < 80);   // about a stream ring and a target ring of kilobytes
    auto const reads      = b.platform.port0.memoryReads;
    auto const heldBefore = b.service.heldBack();
    // (a turn whose pass had its room is not one: the loop above made more turns than this before the stream was
    // full)
    CHECK(heldBefore < logged);
    CHECK(!b.service.work());
    CHECK_EQ(b.platform.port0.memoryReads, reads);   // held back, the pump leaves the target alone
    // and says so: a turn without its pass for lack of room, and what the stream holds for the client
    CHECK_EQ(b.service.heldBack(), heldBefore + 1U);
    CHECK(b.service.streamHeld() > 60'000U
          && b.service.streamHeld() <= Service<SimPlatform>::streamBytes);
    // ... and any client that asks for the probe's health: the same counts, and the pump's looks at the rings
    auto const* const health = b.reply<W::ProbeHealth>(s, W::Health{});
    CHECK(health != nullptr);
    if(health != nullptr) {
        CHECK(health->looks != 0U && health->heldBack != 0U);
        CHECK_EQ(health->looks, b.service.pumpCounts().passes);
        CHECK_EQ(health->heldBack, b.service.heldBack());
    }
    // A drain then reads nothing and says so, with its mark behind what the stream holds: its client takes that up
    // to the mark. (Refused as busy, the client had nothing to do about it - the room is made by what its log file
    // has, not by asking again - and a printer's drain under a flood failed its session.)
    auto const* const none = b.reply<W::RttDrained>(s, W::RttDrain{});
    CHECK(none != nullptr && !none->complete && none->mark == 1);
    CHECK_EQ(b.platform.port0.memoryReads, reads);
    std::vector<std::uint8_t> all;
    // what the client got, in the order it got it
    auto const got = [&](std::vector<W::Block> const& blocks) {
        CHECK(Bench::count(blocks, RttChange::gap) == 0
              && Bench::count(blocks, RttChange::lost) == 0);
        auto const bytes = Bench::bytesOf(blocks, 0, static_cast<std::uint32_t>(all.size()));
        all.insert(all.end(), bytes.begin(), bytes.end());
    };
    auto const take = [&](std::size_t most) {
        auto blocks = b.blocks(s, most);
        got(blocks);
        return blocks;
    };

    test("blocks handed to its connection and not acknowledged hold the pump back all the same");
    {
        auto const handed = b.taken(s, 3);
        CHECK(handed.size() == 3);
        CHECK(!b.service.work());
        got(handed);
        if(handed.size() == 3) { b.service.acknowledge(s, handed[2].position.value_or(0)); }
    }

    test(
      "room for some of what the target's ring holds: a drain reads that much and says it is not "
      "all");
    auto const* const part = b.reply<W::RttDrained>(s, W::RttDrain{});
    CHECK(part != nullptr && !part->complete && part->mark == 2);
    CHECK(b.firmware.readOffset(0) != (std::uint32_t{logged} * 1000U) % Firmware::firstSize);
    CHECK_EQ(Bench::lastMark(take(100'000)), 2U);
    auto const* const whole = b.reply<W::RttDrained>(s, W::RttDrain{});
    CHECK(whole != nullptr && whole->complete && whole->mark == 3);
    take(100'000);
    CHECK(counting(all, 0, std::size_t{logged} * 1000));
    CHECK(b.gap(s) == 0);
}

// A client that is there and takes nothing holds the pump back for stalledLimit at most while another one reads.
void stoodStill() {
    using S                = Service<SimPlatform>;
    constexpr auto justNot = S::stalledLimit - std::chrono::seconds{1};
    // the firmware logs until the stream ring and its own are full, whoever reads taking every block; the bytes logged
    auto const flood = [](Bench& b, std::uint32_t from, auto const& read) {
        std::uint32_t logged{};
        while(logged < 200'000U
              && b.firmware.log(0, static_cast<std::uint8_t>(from + logged), 1000))
        {
            logged += 1000U;
            b.pump();
            read();
        }
        CHECK(logged > 50'000U && logged < 80'000U);
        return logged;
    };
    auto const append = [](std::vector<std::uint8_t>& all, std::vector<W::Block> const& blocks) {
        auto const bytes = Bench::bytesOf(blocks, 0, static_cast<std::uint32_t>(all.size()));
        all.insert(all.end(), bytes.begin(), bytes.end());
    };

    test("one of two takes nothing for stalledLimit: its stream is ended, the other reads on");
    {
        Bench                     b;
        auto const                reader = b.client("r");
        auto const                hung   = b.client("h");
        std::vector<std::uint8_t> all;
        std::vector<std::uint8_t> its;
        CHECK(b.openRtt(reader) != nullptr);
        auto const* const opened = b.openRtt(hung);
        auto const        token  = opened == nullptr ? 0U : opened->token;
        auto const        id     = b.service.idOf(hung);
        CHECK(b.firmware.log(0, 0, 100));
        b.pump();
        append(its, b.blocks(hung));   // it read until here
        append(all, b.blocks(reader));
        std::uint32_t logged = 100;
        logged += flood(b, logged, [&] { append(all, b.blocks(reader)); });
        CHECK(!b.service.work());
        b.platform.wait(justNot);
        CHECK(!b.service.work());
        CHECK(!b.service.takeStreamsCut() && !b.service.streamCut(id));
        CHECK_EQ(b.service.stalledClients(), 0U);
        b.platform.wait(std::chrono::seconds{2});
        b.pump();
        CHECK(b.service.takeStreamsCut() && !b.service.takeStreamsCut());   // told once
        CHECK(b.service.streamCut(id) && !b.service.streamCut(b.service.idOf(reader)));
        CHECK_EQ(b.service.stalledClients(), 1U);
        CHECK(b.service.orphaned() > 60'000U);
        append(all, b.blocks(reader));
        CHECK(b.firmware.log(0, static_cast<std::uint8_t>(logged), 1000));
        logged += 1000U;
        b.pump();
        append(all, b.blocks(reader));
        CHECK(counting(all, 0, logged));   // every byte, in order

        test(
          "... and comes back when it goes on: a new place, and it can tell how much went by it");
        b.service.setStream(hung, false);
        b.service.setStream(hung, true);
        CHECK(!b.service.streamCut(id));
        auto again                = Bench::open();
        again.resume              = RttResume{.token = token, .last = std::nullopt};
        auto const* const resumed = b.reply<W::RttOpened>(hung, again);
        CHECK(resumed != nullptr && !resumed->resumed && resumed->token != token);
        CHECK(resumed != nullptr && !resumed->told.empty() && resumed->told[0] == logged);
        CHECK_EQ(its.size(), 100U);   // so logged - 100 bytes are what it missed
        CHECK(b.firmware.log(0, static_cast<std::uint8_t>(logged), 500));
        b.pump();
        CHECK(counting(Bench::bytesOf(b.blocks(hung), 0, logged),
                       static_cast<std::uint8_t>(logged),
                       500));
        append(all, b.blocks(reader));
        CHECK(counting(all, 0, logged + 500U));
    }

    test("back before its room was needed again: its place still there, nothing missed");
    {
        Bench                     b;
        auto const                reader = b.client("r");
        auto const                hung   = b.client("h");
        std::vector<std::uint8_t> all;
        CHECK(b.openRtt(reader) != nullptr);
        auto const* const opened = b.openRtt(hung);
        auto const        token  = opened == nullptr ? 0U : opened->token;
        auto const        logged = flood(b, 0, [&] { append(all, b.blocks(reader)); });
        b.platform.wait(S::stalledLimit + std::chrono::seconds{1});
        CHECK(b.service.work());   // the step that ends it; the next would take its place's room
        CHECK(b.service.takeStreamsCut());
        CHECK_EQ(b.service.orphaned(), 0U);
        b.service.setStream(hung, false);
        b.service.setStream(hung, true);
        auto again              = Bench::open();
        again.resume            = RttResume{.token = token, .last = std::nullopt};
        auto const* const there = b.reply<W::RttOpened>(hung, again);
        CHECK(there != nullptr && there->resumed && there->token == token);
        // the pump has waited for it all the time: it has its own ten seconds from here on
        b.platform.wait(justNot);
        CHECK(!b.service.work());
        CHECK_EQ(b.service.stalledClients(), 1U);
        std::vector<std::uint8_t> its;
        for(unsigned round = 0; round != 200 && its.size() != logged; ++round) {
            append(its, b.blocks(hung));
            append(all, b.blocks(reader));
            b.pump();
        }
        CHECK(counting(its, 0, logged) && counting(all, 0, logged));
    }

    test("the only client takes nothing: the target waits for it, however long");
    {
        Bench                     b;
        auto const                only = b.client("o");
        std::vector<std::uint8_t> all;
        CHECK(b.openRtt(only) != nullptr);
        auto const logged = flood(b, 0, [] {});
        for(unsigned minute = 0; minute != 60; ++minute) {
            b.platform.wait(std::chrono::minutes{1});
            CHECK(!b.service.work());
        }
        CHECK(!b.service.takeStreamsCut());
        CHECK_EQ(b.service.stalledClients(), 0U);
        CHECK_EQ(b.service.orphaned(), 0U);
        for(unsigned round = 0; round != 200 && all.size() != logged; ++round) {
            append(all, b.blocks(only));
            b.pump();
        }
        CHECK(counting(all, 0, logged));
    }

    test("a client beside another that takes a block now and then is slow: never let go");
    {
        Bench                     b;
        auto const                reader = b.client("r");
        auto const                slow   = b.client("s");
        std::vector<std::uint8_t> all;
        std::vector<std::uint8_t> its;
        CHECK(b.openRtt(reader) != nullptr && b.openRtt(slow) != nullptr);
        auto const logged = flood(b, 0, [&] { append(all, b.blocks(reader)); });
        for(unsigned round = 0; round != 30; ++round) {
            b.platform.wait(justNot);
            b.pump();
            append(its, b.blocks(slow, 1));
            append(all, b.blocks(reader));
        }
        CHECK(!b.service.takeStreamsCut());
        CHECK_EQ(b.service.stalledClients(), 0U);
        CHECK_EQ(b.service.orphaned(), 0U);
        for(unsigned round = 0; round != 200 && its.size() != logged; ++round) {
            append(its, b.blocks(slow));
            append(all, b.blocks(reader));
            b.pump();
        }
        CHECK(counting(its, 0, logged) && counting(all, 0, logged));
    }

    test(
      "one behind, that took something while the other took nothing: still owed some, it is not "
      "let "
      "go with it");
    {
        Bench                     b;
        auto const                behind = b.client("b");
        auto const                hung   = b.client("h");
        std::vector<std::uint8_t> all;
        CHECK(b.openRtt(behind) != nullptr && b.openRtt(hung) != nullptr);
        auto const logged = flood(b, 0, [&] {
            if(all.size() < 30'000U) { append(all, b.blocks(behind)); }
        });
        CHECK(!b.service.work());
        b.platform.wait(justNot);
        auto const before = all.size();
        append(all, b.blocks(behind, 1));   // (which makes no room: the other one has none of it)
        CHECK(all.size() > before && all.size() < logged);
        CHECK(!b.service.work());
        b.platform.wait(std::chrono::seconds{2});
        b.pump();
        CHECK_EQ(b.service.stalledClients(), 1U);
        CHECK(b.service.streamCut(b.service.idOf(hung)));
        CHECK(!b.service.streamCut(b.service.idOf(behind)));
        for(unsigned round = 0; round != 200 && all.size() != logged; ++round) {
            append(all, b.blocks(behind));
            b.pump();
        }
        CHECK(counting(all, 0, logged));
    }

    test("two that take nothing beside one that reads: both let go at once");
    {
        Bench                     b;
        auto const                reader = b.client("r");
        auto const                one    = b.client("1");
        std::vector<std::uint8_t> all;
        CHECK(b.openRtt(reader) != nullptr && b.openRtt(one) != nullptr);
        CHECK(b.firmware.log(0, 0, 1000));   // the second one opens further on: it holds less
        b.pump();
        append(all, b.blocks(reader));
        auto const two = b.client("2");
        CHECK(b.openRtt(two) != nullptr);
        auto const logged = 1000U + flood(b, 1000U, [&] { append(all, b.blocks(reader)); });
        CHECK(!b.service.work());
        b.platform.wait(S::stalledLimit + std::chrono::seconds{1});
        b.pump();
        CHECK_EQ(b.service.stalledClients(), 2U);
        CHECK(b.service.streamCut(b.service.idOf(one)) && b.service.streamCut(b.service.idOf(two)));
        append(all, b.blocks(reader));
        b.pump();
        append(all, b.blocks(reader));
        CHECK(counting(all, 0, logged));
    }

    test(
      "one that closed its log and stays: its place goes as any that is away, its stream lives on");
    {
        Bench                     b;
        auto const                reader = b.client("r");
        auto const                closed = b.client("c");
        std::vector<std::uint8_t> all;
        CHECK(b.openRtt(reader) != nullptr && b.openRtt(closed) != nullptr);
        CHECK(b.reply<W::RttClosed>(closed, W::RttClose{}) != nullptr);
        static_cast<void>(b.blocks(closed));
        auto const logged = flood(b, 0, [&] { append(all, b.blocks(reader)); });
        CHECK(!b.service.work());
        b.platform.wait(S::stalledLimit + std::chrono::seconds{1});
        b.pump();
        append(all, b.blocks(reader));
        CHECK(counting(all, 0, logged));
        CHECK_EQ(b.service.stalledClients(), 0U);
        CHECK(!b.service.takeStreamsCut() && !b.service.streamCut(b.service.idOf(closed)));
    }

    test(
      "two that have everything beside one that takes nothing, and one block more just before "
      "stalledLimit: who has not taken that yet does not hang");
    {
        using std::chrono::milliseconds;
        Bench      b;
        auto const hung = b.client("h");
        auto const one  = b.client("1");
        auto const two  = b.client("2");
        CHECK(b.openRtt(hung) != nullptr && b.openRtt(one) != nullptr && b.openRtt(two) != nullptr);
        static_cast<void>(flood(b, 0, [&] {
            static_cast<void>(b.blocks(one));
            static_cast<void>(b.blocks(two));
        }));
        CHECK(!b.service.work());
        b.platform.wait(S::stalledLimit - milliseconds{1});
        CHECK(!b.service.work());
        CHECK(b.reply<W::RttDrained>(one, W::RttDrain{}) != nullptr);   // its mark, for all of them
        CHECK(!b.blocks(one).empty());
        b.platform.wait(milliseconds{2});
        static_cast<void>(b.service.work());
        CHECK_EQ(b.service.stalledClients(), 1U);
        CHECK(b.service.streamCut(b.service.idOf(hung)));
        CHECK(!b.service.streamCut(b.service.idOf(two)));
    }

    test(
      "one that took nothing for nearly stalledLimit and closes its log then: no client that "
      "hangs, "
      "its place waits for its return as any");
    {
        Bench                     b;
        auto const                reader = b.client("r");
        auto const                closes = b.client("c");
        std::vector<std::uint8_t> all;
        CHECK(b.openRtt(reader) != nullptr && b.openRtt(closes) != nullptr);
        auto const logged = flood(b, 0, [&] { append(all, b.blocks(reader)); });
        CHECK(!b.service.work());
        b.platform.wait(justNot);
        CHECK(!b.service.work());
        CHECK(b.reply<W::RttClosed>(closes, W::RttClose{}) != nullptr);
        b.platform.wait(std::chrono::seconds{2});
        static_cast<void>(b.service.work());
        CHECK_EQ(b.service.stalledClients(), 0U);
        CHECK(!b.service.takeStreamsCut() && !b.service.streamCut(b.service.idOf(closes)));
        CHECK_EQ(b.service.orphaned(), 0U);
        b.platform.wait(S::resumeGrace);   // it does not come back
        b.pump();
        append(all, b.blocks(reader));
        CHECK(counting(all, 0, logged));
        CHECK_EQ(b.service.stalledClients(), 0U);
    }

    test(
      "the target boots while one takes nothing: the other one has the new boot once that is let "
      "go");
    {
        Bench                     b;
        auto const                hung   = b.client("h");
        auto const                reader = b.client("r");
        std::vector<std::uint8_t> all;
        CHECK(b.openRtt(hung) != nullptr && b.openRtt(reader) != nullptr);
        static_cast<void>(flood(b, 0, [&] { append(all, b.blocks(reader)); }));
        b.firmware.boot();
        CHECK(b.firmware.log(0, 7, 100));
        b.platform.wait(justNot);
        b.pump();
        CHECK(b.blocks(reader).empty());
        b.platform.wait(std::chrono::seconds{2});
        b.pump();
        CHECK_EQ(b.service.stalledClients(), 1U);
        CHECK(Bench::count(b.blocks(reader), RttChange::reinit) == 1);
        CHECK(b.openRtt(reader) != nullptr);
        b.pump();
        CHECK(counting(Bench::bytesOf(b.blocks(reader), 0), 7, 100));
    }

    test("a newcomer beside one that takes nothing: refused busy, served once that is let go");
    {
        Bench      b;
        auto const hung = b.client("h");
        CHECK(b.openRtt(hung) != nullptr);
        static_cast<void>(flood(b, 0, [] {}));
        CHECK(!b.service.work());
        auto const newcomer = b.client("n");
        auto       other    = Bench::open();
        other.block         = Firmware::block + 4U;   // another image's: it cannot join
        CHECK(b.refusal(newcomer, other) == Failure::busy);
        b.platform.wait(justNot);
        CHECK(!b.service.work());
        CHECK(b.refusal(newcomer, other) == Failure::busy);
        CHECK_EQ(b.service.stalledClients(), 0U);
        b.platform.wait(std::chrono::seconds{2});
        CHECK(b.refusal(newcomer, other) != Failure::busy);
        CHECK_EQ(b.service.stalledClients(), 1U);
        CHECK(b.service.takeStreamsCut());
    }
}

// The RttHeld blocks among `blocks`, each as what it says and how many bytes of ring 0 stand in front of it.
struct HeldAt {
    W::RttHeld  held{};
    std::size_t behind{};
};

std::vector<HeldAt> heldIn(std::vector<W::Block> const& blocks) {
    std::vector<HeldAt> out;
    std::size_t         bytes{};
    for(auto const& block : blocks) {
        if(auto const* const held = std::get_if<W::RttHeld>(&block.body)) {
            out.push_back({.held = *held, .behind = bytes});
        } else if(auto const* const data = std::get_if<W::RttData>(&block.body);
                  data != nullptr && data->ring == 0)
        {
            bytes += data->data.size();
        }
    }
    return out;
}

// Why a log has holes that are not its firmware's fault: the pump held back by a client that is behind while the
// target's ring filled (RttHeld).
void heldTold() {
    test("the target's ring full while the pump was held back: told, in front of what it held");
    {
        Bench      b;
        auto const s = b.client("a");
        CHECK(b.openRtt(s, true) != nullptr);
        std::uint8_t next{};
        std::size_t  logged{};
        while(b.platform.now() < std::chrono::minutes{5} && b.firmware.log(0, next, 1000)) {
            next = static_cast<std::uint8_t>(next + 1000);
            logged += 1000;
            b.pump();
        }
        CHECK(!b.service.work());   // held back: the stream is full
        auto const inRing = b.firmware.filled(0);
        CHECK(inRing > Firmware::firstSize - 1001U);
        b.platform.pass(std::chrono::milliseconds{300});
        // the client takes what was there: nothing told yet, the probe had not read since
        auto const before = b.blocks(s);
        CHECK(heldIn(before).empty());
        b.pump();
        auto const after = b.blocks(s);
        auto const held  = heldIn(after);
        // mutation: no holdBack() in the pump's step, or no tellHeld() in the pass (the user looks in the firmware)
        CHECK_EQ(held.size(), 1U);
        if(held.size() == 1) {
            CHECK_EQ(held[0].behind, 0U);   // in front of the bytes the ring held meanwhile
            CHECK(held[0].held.length >= std::chrono::milliseconds{300}
                  && held[0].held.length < std::chrono::milliseconds{400});
            CHECK_EQ(held[0].held.times, 1U);
            CHECK_EQ(unsigned{held[0].held.ring}, 0U);
            CHECK_EQ(held[0].held.waiting, inRing);
            CHECK_EQ(held[0].held.size, Firmware::firstSize);
        }
        CHECK_EQ(
          Bench::bytesOf(before, 0).size()
            + Bench::bytesOf(after, 0, static_cast<std::uint32_t>(Bench::bytesOf(before, 0).size()))
                .size(),
          logged);
        b.firmware.log(0, next, 100);
        b.pump();
        CHECK(heldIn(b.blocks(s)).empty());   // once a stretch
    }

    test("held back while the target's rings had room: nothing was lost, nothing told");
    {
        Bench      b;
        auto const s = b.client("a");
        CHECK(b.openRtt(s, true) != nullptr);
        std::uint8_t next{};
        while(b.service.heldBack() == 0 && b.firmware.log(0, next, 500)) {
            next = static_cast<std::uint8_t>(next + 500);
            b.pump();
        }
        CHECK(b.service.heldBack() != 0);
        CHECK(b.firmware.filled(0) < Firmware::firstSize / 2U);
        b.platform.pass(std::chrono::seconds{2});
        b.blocks(s);
        b.pump();
        CHECK(heldIn(b.blocks(s)).empty());
    }

    test("a client that stays behind: told seldom, every stretch counted");
    {
        Bench      b;
        auto const s = b.client("a");
        CHECK(b.openRtt(s, true) != nullptr);
        std::uint8_t                 next{};
        std::vector<HeldAt>          told;
        std::uint32_t                stretches{};
        auto const                   from = b.platform.now();
        std::optional<std::uint32_t> heldBefore{};
        std::vector<ProbeTime>       at;
        for(unsigned i = 0; i != 8000; ++i) {
            while(b.firmware.log(0, next, 200)) { next = static_cast<std::uint8_t>(next + 200); }
            static_cast<void>(b.service.work());
            if(heldBefore && b.service.heldBack() != *heldBefore) { ++stretches; }
            heldBefore = b.service.heldBack();
            b.platform.pass(std::chrono::milliseconds{1});
            // a slow client: a few blocks now and then
            if(i % 8U != 0) { continue; }
            for(auto const& block : b.blocks(s, 2)) {
                if(auto const* const held = std::get_if<W::RttHeld>(&block.body)) {
                    told.push_back({.held = *held, .behind = 0});
                    at.push_back(block.at);
                }
            }
        }
        auto const lasted = b.platform.now() - from;
        CHECK(told.size() >= 5U);
        CHECK(told.size() <= static_cast<std::size_t>(lasted / RttPump<1024>::heldTold) + 1U);
        for(std::size_t i = 1; i < at.size(); ++i) {
            CHECK(at[i] - at[i - 1] >= RttPump<1024>::heldTold);
        }
        std::uint32_t times{};
        ProbeTime     length{};
        for(auto const& t : told) {
            times += t.held.times;
            length += t.held.length;
        }
        CHECK(times > told.size());   // the ones in between are in the next one's sum
        CHECK(length > lasted / 4 && length < lasted);
        CHECK(stretches != 0);
    }
}

void drainWithoutRoom() {
    test("a drain without room for its mark is refused: what the stream keeps free is the events'");
    Bench      b;
    auto const s = b.client("a");
    CHECK(b.openRtt(s, true) != nullptr);
    std::uint8_t next{};
    for(unsigned logged = 0; logged != 200 && b.firmware.log(0, next, 1000); ++logged) {
        next = static_cast<std::uint8_t>(next + 1000);
        b.pump();
    }
    CHECK(!b.service.work());   // held back
    unsigned answered{};
    while(answered != 1000 && b.reply<W::RttDrained>(s, W::RttDrain{}) != nullptr) { ++answered; }
    CHECK(answered != 0 && answered != 1000);   // marks, until the reserve is theirs
    CHECK(b.refusal(s, W::RttDrain{}) == Failure::busy);
    CHECK_EQ(Bench::lastMark(b.blocks(s, 100'000)),
             answered);   // each one answered is in the stream
}

void goesBy() {
    test(
      "a client that did not ask for every byte and takes none: the pump runs on, blocks go by it");
    Bench      b;
    auto const s = b.client("a");
    CHECK(b.openRtt(s, false) != nullptr);
    std::uint8_t next{};
    for(unsigned i = 0; i != 200; ++i) {
        CHECK(b.firmware.log(0, next, 1000));
        next = static_cast<std::uint8_t>(next + 1000);
        b.pump();
    }
    CHECK(b.gap(s) > 100'000);
    auto const blocks = b.blocks(s);
    // (the gap itself is told to the client by the byte layer, in front of the next block it gets)
    CHECK(Bench::count(blocks, RttChange::gap) == 0 && !blocks.empty());
    // what it still gets are the newest blocks, whole and in order among themselves
    auto const* const last = std::get_if<W::RttData>(&blocks.back().body);
    CHECK(last != nullptr && last->offset + last->data.size() == 200'000);
}

void drain() {
    test("a drain: every ring read up to its write offset, and a mark behind it");
    Bench      b;
    auto const s = b.client("a");
    CHECK(b.openRtt(s) != nullptr);
    CHECK(b.firmware.log(0, 0, 3500) && b.firmware.log(1, 90, 900));
    auto const* const drained = b.reply<W::RttDrained>(s, W::RttDrain{});
    CHECK(drained != nullptr && drained->complete && drained->mark == 1);
    auto const blocks = b.blocks(s);
    CHECK(counting(Bench::bytesOf(blocks, 0), 0, 3500)
          && counting(Bench::bytesOf(blocks, 1), 90, 900));
    // a drain's pass takes a ring whole where a block holds it (a live pass shares: at most half of each)
    unsigned ofTheSmallRing{};
    for(auto const& block : blocks) {
        auto const* const data = std::get_if<W::RttData>(&block.body);
        if(data != nullptr && data->ring == 1) { ++ofTheSmallRing; }
    }
    CHECK_EQ(ofTheSmallRing, 1U);
    CHECK_EQ(Bench::lastMark(blocks), 1U);
    auto const* const again = b.reply<W::RttDrained>(s, W::RttDrain{});
    CHECK(again != nullptr && again->complete && again->mark == 2);
    CHECK(Bench::count(b.blocks(s), RttChange::mark) == 1);

    test("a client's reset: what the rings hold is read first");
    CHECK(b.firmware.log(0, 5, 2000));
    CHECK(
      b.reply<W::Done>(
        s,
        W::Reset{.kind = ResetKind::system, .haltAtVector = false, .low = Millis{0}, .before = {}})
      != nullptr);
    CHECK(counting(Bench::bytesOf(b.blocks(s), 0, 3500), 5, 2000));
}

void boots() {
    test(
      "a boot nobody announced: seen when the new boot logs, the session over, nothing of the pass "
      "told");
    Bench      b;
    auto const s = b.client("a");
    CHECK(b.openRtt(s) != nullptr);
    CHECK(b.firmware.log(0, 0, 100));
    b.pump();
    CHECK(b.firmware.log(0, 100, 20));
    b.pump();
    CHECK(Bench::bytesOf(b.blocks(s), 0).size() == 120);
    b.firmware.boot();
    CHECK(!b.service.work());   // a boot that has logged nothing: nothing read, nothing ended
    CHECK(b.firmware.log(0, 70, 40));
    CHECK(b.pump() == 1);
    auto const blocks = b.blocks(s);
    CHECK(Bench::bytesOf(blocks, 0).empty() && Bench::count(blocks, RttChange::reinit) == 1);
    CHECK(!b.service.work());
    CHECK_EQ(b.firmware.readOffset(0), 0U);

    test("opened again: the new boot from its first byte, under its own epoch");
    auto const* const opened = b.openRtt(s);
    CHECK(opened != nullptr && opened->epoch == 2 && opened->told.size() == 2
          && opened->told[0] == 0);
    b.pump();
    auto const fresh = b.blocks(s);
    CHECK(counting(Bench::bytesOf(fresh, 0), 70, 40));
    CHECK(fresh.size() == 2);
    if(fresh.size() == 2) {
        // its place went through the boot: the new session's beginning is told in it, then the session's bytes
        auto const* const session = std::get_if<W::RttSession>(&fresh[0].body);
        CHECK(session != nullptr && session->number == 2 && session->epoch == 2);
        auto const* const data = std::get_if<W::RttData>(&fresh[1].body);
        CHECK(data != nullptr && data->epoch == 2);
    }

    test("the block's id gone and back: told, and the session lives");
    for(std::uint32_t i = 0; i != 16; ++i) { b.platform.ram.writeByte(Firmware::block + i, 0); }
    CHECK(b.firmware.log(0, 1, 10));
    b.pump();
    CHECK(b.blocks(s).empty());   // (zeros can be a reset's: not said at once)
    for(ProbeTime t{}; t < RttPump<1024>::hiddenTold; t += std::chrono::milliseconds{10}) {
        b.platform.wait(std::chrono::milliseconds{10});
        static_cast<void>(b.service.work());
    }
    b.pump();
    auto const gone = b.blocks(s);
    CHECK(Bench::count(gone, RttChange::blockGone) == 1 && Bench::bytesOf(gone, 0).empty());
    for(std::uint32_t i = 0; i != Block::id.size(); ++i) {
        b.platform.ram.writeByte(Firmware::block + i, static_cast<std::uint8_t>(Block::id[i]));
    }
    b.pumpBehindReset();
    auto const back = b.blocks(s);
    CHECK(Bench::count(back, RttChange::blockBack) == 1
          && counting(Bench::bytesOf(back, 0, 40), 1, 10));

    test("offsets outside a ring: the session ends, said with the ring");
    b.platform.ram.setWord(Firmware::block + Block::descriptorAt(1) + Block::readOffsetField, 5000);
    CHECK(b.pump() == 1);
    auto const out = b.blocks(s);
    CHECK(Bench::count(out, RttChange::offsetsOutOfRange) == 1);
    if(!out.empty()) {
        auto const* const event = std::get_if<W::RttEvent>(&out.back().body);
        CHECK(event != nullptr && event->ring == 1);
    }
    CHECK(b.openRtt(s) == nullptr);   // such a block does not open either
}

void downAndCore() {
    test("bytes into a down ring, as many as it has room for");
    Bench      b;
    auto const s = b.client("a");
    CHECK(b.refusal(s, W::RttWrite{.ring = 0, .data = {}}) == Failure::badRequest);   // no session
    CHECK(b.openRtt(s) != nullptr);
    W::RttWrite write{.ring = 0, .data = {}};
    for(unsigned i = 0; i != 100; ++i) { write.data.push_back(static_cast<std::byte>(i)); }
    auto const* const written = b.reply<W::RttWritten>(s, write);
    CHECK(written != nullptr && written->taken == Firmware::downSize - 1);
    auto const received = b.firmware.received();
    CHECK(counting(received, 0, Firmware::downSize - 1));
    write.ring             = 3;
    auto const* const none = b.reply<W::RttWritten>(s, write);
    CHECK(none != nullptr && none->taken == 0);

    test("the pump's look at the core: a halt and a go are told");
    auto const                               other = b.client("b");
    std::vector<Service<SimPlatform>::Event> events;
    auto const                               drainEvents = [&] {
        events.clear();
        b.service.drainEvents([&](Service<SimPlatform>::Event const& e) { events.push_back(e); });
    };
    drainEvents();
    CHECK(b.reply<W::Done>(other, W::Halt{}) != nullptr);
    CHECK(b.firmware.log(0, 0, 10));
    b.pump();
    drainEvents();
    bool halted{};
    for(auto const& e : events) {
        auto const* const target = std::get_if<W::TargetEvent>(&e.body);
        halted
          = halted || (target != nullptr && target->what == TargetChange::halted && e.from == 0);
    }
    CHECK(halted);
    CHECK(b.reply<W::Done>(other, W::Go{}) != nullptr);
    CHECK(b.firmware.log(0, 0, 10));
    b.pump();
    drainEvents();
    bool resumed{};
    for(auto const& e : events) {
        auto const* const target = std::get_if<W::TargetEvent>(&e.body);
        resumed = resumed || (target != nullptr && target->what == TargetChange::resumed);
    }
    CHECK(resumed);

    test(
      "a client whose stream channel goes loses RTT with it (and is read for as one that is away)");
    b.service.setStream(s, false);
    {
        auto const* const closed = b.reply<W::RttClosed>(s, W::RttClose{});
        CHECK(closed != nullptr && closed->mark == 0);   // nothing open any more
    }
    CHECK(b.firmware.log(0, 0, 10));
    CHECK(b.service.work());   // its place, kept for its token, is read into
}

// A session opened on a block a crashed firmware left: up ring 0's buffer is no memory.
void bootBehindAWildBuffer() {
    test(
      "a boot behind failing reads: a ring whose buffer was no memory as the session began ends "
      "with the boot that puts "
      "it right, and the next session has the log");
    Bench b;
    b.platform.ram.setWord(Firmware::block + Block::descriptorAt(0) + Block::bufferField, 1U);
    auto const s = b.client("a");
    CHECK(b.openRtt(s) != nullptr);
    b.platform.ram.setWord(Firmware::block + Block::descriptorAt(0) + Block::writeOffsetField, 50);
    for(unsigned i = 0; i != 5; ++i) {
        b.platform.wait(std::chrono::milliseconds{10});
        b.pump();
    }
    CHECK(Bench::count(b.blocks(s), RttChange::reinit) == 0);   // it failed, and nothing booted
    b.firmware.boot();
    CHECK(b.firmware.log(0, 7, 100));
    // mutation: the epoch not looked at behind a failed read of a ring's bytes: no reinit, ever
    for(unsigned i = 0; i != 5; ++i) {
        b.platform.wait(std::chrono::milliseconds{10});
        b.pump();
    }
    CHECK_EQ(Bench::count(b.blocks(s), RttChange::reinit), 1U);
    CHECK(b.openRtt(s) != nullptr);
    b.platform.wait(std::chrono::milliseconds{10});
    b.pump();
    CHECK(counting(Bench::bytesOf(b.blocks(s), 0), 7, 100));
}

void closing() {
    test(
      "a close: the rings are read once more, what the probe has read is told, then the mark - and "
      "nothing is read behind it");
    Bench             b;
    auto const        s      = b.client("a");
    auto const* const opened = b.openRtt(s);
    CHECK(opened != nullptr && opened->session == 1 && !opened->resumed);
    auto const token = opened != nullptr ? opened->token : 0U;
    CHECK(b.firmware.log(0, 0, 300));
    b.pump();
    CHECK(b.firmware.log(0, 44, 200));   // logged behind the last pass
    auto const* const closed = b.reply<W::RttClosed>(s, W::RttClose{});
    CHECK(closed != nullptr && closed->mark == 1);
    CHECK_EQ(b.firmware.readOffset(0),
             500U);   // read by the close: the log it has ends with a whole record
    CHECK(b.firmware.log(0, 244, 100));   // logged behind the close
    CHECK(!b.service.work());             // its last client closed: the pump has stopped
    CHECK_EQ(b.firmware.readOffset(0), 500U);
    std::optional<std::uint64_t> markAt{};
    {
        auto const blocks = b.blocks(s);
        CHECK(counting(Bench::bytesOf(blocks, 0), 0, 500));
        CHECK_EQ(Bench::lastMark(blocks), 1U);
        if(!blocks.empty()) { markAt = blocks.back().position; }
    }
    CHECK(b.subscribed(s));   // it has everything, and its place is kept for when it comes back
    {
        auto const* const again = b.reply<W::RttClosed>(s, W::RttClose{});
        CHECK(again != nullptr && again->mark == 0);   // nothing open: no mark follows
        CHECK(b.blocks(s).empty());
    }

    test("opened again by its token: its place was kept, and the new session begins in it");
    auto back   = Bench::open();
    back.resume = RttResume{.token = token, .last = markAt};
    {
        auto const* const again = b.reply<W::RttOpened>(s, back);
        CHECK(again != nullptr && again->resumed && again->token == token && again->session == 2);
        b.pump();
        auto const pieces = Bench::sessions(b.blocks(s));
        CHECK(pieces.size() == 2 && pieces[0].empty());   // nothing was read while it was away
        if(pieces.size() == 2) {
            // what the firmware logged meanwhile waited in its ring, and is counted from 0 in the new session
            CHECK(counting(Bench::bytesOf(pieces[1], 0), 244, 100));
        }
    }

    test(
      "closed and opened again on the same connection: what is on its way does not come a second "
      "time");
    CHECK(b.firmware.log(0, 88, 30));
    b.pump();
    {
        auto const* const shut = b.reply<W::RttClosed>(s, W::RttClose{});
        CHECK(shut != nullptr && shut->mark == 2);
        auto const onTheWay = b.taken(s);   // handed to its connection, not acknowledged yet
        CHECK(counting(Bench::bytesOf(onTheWay, 0, 100), 88, 30) && Bench::lastMark(onTheWay) == 2);
        back.resume             = RttResume{.token = token, .last = std::nullopt};
        auto const* const again = b.reply<W::RttOpened>(s, back);
        CHECK(again != nullptr && again->resumed && again->session == 3);
        b.pump();
        auto const then = b.blocks(s);
        CHECK(Bench::bytesOf(then, 0).empty() && Bench::count(then, RttChange::mark) == 0);
    }

    test("opened again without naming its place: a new one, where the log stands");
    CHECK(b.firmware.log(0, 118, 50));
    b.pump();
    CHECK(b.reply<W::RttClosed>(s, W::RttClose{}) != nullptr);   // with a block it has not taken
    {
        auto const* const fresh = b.reply<W::RttOpened>(s, Bench::open());
        CHECK(fresh != nullptr && !fresh->resumed && fresh->token != token
              && fresh->told.size() == 2 && fresh->told[0] == 0);
        CHECK(b.blocks(s).empty());   // what its old place held went with it
        // and the old place is not kept under its name for anybody
        auto const asker       = b.client("p");
        auto       asking      = Bench::open();
        asking.resume          = RttResume{.token = token, .last = std::nullopt};
        auto const* const none = b.reply<W::RttOpened>(asker, asking);
        CHECK(none != nullptr && !none->resumed);
        CHECK(b.reply<W::RttClosed>(asker, W::RttClose{}) != nullptr);
        static_cast<void>(b.blocks(asker));
        static_cast<void>(b.blocks(s));   // (the asker's mark)
        CHECK(b.firmware.log(0, 168, 20));
        b.pump();
        CHECK(counting(Bench::bytesOf(b.blocks(s), 0), 168, 20));
    }

    test("one of two closes: the mark is the last block it is handed, the other reads on");
    auto const        other  = b.client("b");
    auto const* const joined = b.openRtt(other);
    CHECK(joined != nullptr && joined->told.size() == 2 && joined->told[0] == 20);
    CHECK(b.firmware.log(0, 188, 100));
    b.pump();
    auto const* const mine = b.reply<W::RttOpened>(s, Bench::open());   // asked again: where it is
    auto const        own  = mine != nullptr ? mine->token : 0U;
    CHECK(mine != nullptr && mine->resumed);
    auto const* const left = b.reply<W::RttClosed>(s, W::RttClose{});
    CHECK(left != nullptr && left->mark == 5);
    CHECK(b.firmware.log(0, 32, 60));
    CHECK(b.pump() == 1);
    std::optional<std::uint64_t> leftAt{};
    {
        auto const had = b.blocks(s);
        CHECK(counting(Bench::bytesOf(had, 0, 20), 188, 100));
        CHECK_EQ(Bench::lastMark(had), 5U);
        if(!had.empty()) { leftAt = had.back().position; }
        auto const theirs = b.blocks(other);
        CHECK(counting(Bench::bytesOf(theirs, 0, 20), 188, 160)
              && Bench::count(theirs, RttChange::mark) == 1);
    }

    test("and comes back: what the pump read for the other meanwhile stands in its place");
    back.resume = RttResume{.token = own, .last = leftAt};
    {
        auto const* const again = b.reply<W::RttOpened>(s, back);
        CHECK(again != nullptr && again->resumed && again->session == 4);
        CHECK(counting(Bench::bytesOf(b.blocks(s), 0, 120), 32, 60));
    }

    test(
      "one that did not ask for every byte closes: the mark is its last block, and its place is "
      "gone");
    auto const        lossy = b.client("l");
    auto const* const lOpen = b.openRtt(lossy, false);
    CHECK(lOpen != nullptr && lOpen->told.size() == 2);
    auto const from = lOpen != nullptr && lOpen->told.size() == 2 ? lOpen->told[0] : 0U;
    CHECK(b.firmware.log(0, 92, 10));
    b.pump();
    {
        auto const* const shut     = b.reply<W::RttClosed>(lossy, W::RttClose{});
        auto const        lastMark = shut != nullptr ? shut->mark : 0U;
        CHECK(lastMark != 0);
        CHECK(b.firmware.log(0, 102, 10));
        CHECK(b.pump() == 1);   // the others read on
        auto const last = b.blocks(lossy);
        CHECK(counting(Bench::bytesOf(last, 0, from), 92, 10));
        CHECK_EQ(Bench::lastMark(last), lastMark);
        CHECK(!b.subscribed(lossy) && b.blocks(lossy).empty());
    }
}

void bothAwayTogether() {
    test(
      "two whose connections went together (a cable), the stream ring full of what is kept for "
      "both: the first one back holds the second's place back for reconnectGrace from then on, not "
      "from the connections' end");
    for(bool const inTime : {true, false}) {
        Bench                        bench;
        std::array<std::uint64_t, 2> tokens{};
        std::array const             pair{bench.client("a"), bench.client("b")};
        for(std::size_t i = 0; i != pair.size(); ++i) {
            auto const* const opened = bench.openRtt(pair[i]);
            CHECK(opened != nullptr);
            tokens[i] = opened != nullptr ? opened->token : 0U;
        }
        for(auto const one : pair) { bench.service.close(one); }
        std::uint8_t from{};
        // the target logs until its own ring is full too; `reads` takes what the probe has for it
        auto const flood = [&](std::optional<std::uint8_t> reads) {
            for(unsigned i = 0; i != 200; ++i) {
                if(bench.firmware.log(0, from, 1000)) {
                    from = static_cast<std::uint8_t>(from + 1000);
                }
                bench.pump();
                if(reads) { static_cast<void>(bench.blocks(*reads)); }
            }
        };
        flood(std::nullopt);
        bench.platform.wait(3 * Service<SimPlatform>::reconnectGrace);
        auto const back = [&](std::string_view name, std::uint64_t token) {
            auto const client        = bench.client(name);
            auto       open          = Bench::open();
            open.resume              = RttResume{.token = token, .last = std::nullopt};
            auto const* const opened = bench.reply<W::RttOpened>(client, open);
            return std::pair{client, opened != nullptr && opened->resumed};
        };
        auto const [first, kept] = back("a", tokens[0]);
        CHECK(kept);
        static_cast<void>(bench.blocks(first));
        flood(first);   // the other's place holds the room now
        CHECK_EQ(bench.service.orphaned(), 0U);
        bench.platform.wait(Service<SimPlatform>::reconnectGrace - std::chrono::milliseconds{100});
        bench.pump();
        CHECK_EQ(bench.service.orphaned(), 0U);
        if(!inTime) {
            bench.platform.wait(std::chrono::milliseconds{200});
            bench.pump();
            CHECK(bench.service.orphaned() > 50'000);
        }
        CHECK_EQ(back("b", tokens[1]).second, inTime);
    }

    test(
      "a client that opens RTT again and again, as behind the resets of a target in a loop, does "
      "not put off the end of a killed one's place");
    {
        Bench      bench;
        auto const there  = bench.client("r");
        auto const killed = bench.client("k");
        CHECK(bench.openRtt(there) != nullptr && bench.openRtt(killed) != nullptr);
        bench.service.close(killed);
        std::uint8_t from{};
        for(unsigned i = 0; i != 200; ++i) {
            if(bench.firmware.log(0, from, 1000)) { from = static_cast<std::uint8_t>(from + 1000); }
            bench.pump();
            static_cast<void>(bench.blocks(there));
        }
        CHECK_EQ(bench.service.orphaned(), 0U);
        for(unsigned i = 0; i != 5; ++i) {
            bench.platform.wait(std::chrono::milliseconds{Service<SimPlatform>::reconnectGrace}
                                / 4);
            CHECK(bench.reply<W::RttClosed>(there, W::RttClose{}) != nullptr);
            CHECK(bench.openRtt(there) != nullptr);
        }
        bench.pump();
        CHECK(bench.service.orphaned() > 50'000);
    }
}

void resuming() {
    test(
      "a client that asked for every byte loses its connection: its place is kept, and its next "
      "connection is handed again what it had not acknowledged");
    Bench      b;
    auto const watcher
      = b.client("w");   // a second client: the pump has somebody to read for throughout
    CHECK(b.openRtt(watcher) != nullptr);
    auto const        first  = b.client("a");
    auto const* const opened = b.openRtt(first);
    CHECK(opened != nullptr && opened->token != 0 && !opened->resumed && opened->session == 1);
    auto const token = opened != nullptr ? opened->token : 0U;
    CHECK(b.firmware.log(0, 0, 300));
    b.pump();
    CHECK(b.firmware.log(0, 44, 500));
    b.pump();
    auto const handed = b.taken(first);   // both blocks are on their way to it
    CHECK(handed.size() == 2);
    if(handed.size() != 2) { return; }
    b.service.close(first);   // and its connection dies
    CHECK(b.firmware.log(0, 32, 200));
    CHECK(b.pump() == 1);   // the pump reads on for the other, and the place fills
    auto const again  = b.client("a");
    auto       resume = Bench::open();
    resume.resume     = RttResume{.token = token, .last = handed[0].position};   // it has the first
    {
        auto const* const back = b.reply<W::RttOpened>(again, resume);
        CHECK(back != nullptr && back->resumed && back->token == token && back->session == 1);
        CHECK(counting(Bench::bytesOf(b.blocks(again), 0, 300), 44, 700));
    }
    CHECK(counting(Bench::bytesOf(b.blocks(watcher), 0), 0, 1000));

    test("a place whose client is there is nobody else's, and stays however long");
    {
        auto const thief        = b.client("t");
        auto       taking       = Bench::open();
        taking.resume           = RttResume{.token = token, .last = std::nullopt};
        auto const* const other = b.reply<W::RttOpened>(thief, taking);
        CHECK(other != nullptr && !other->resumed && other->token != token);
        b.service.close(thief);
        b.platform.wait(std::chrono::seconds{700});
        static_cast<void>(b.service.work());
        CHECK(b.firmware.log(0, 232, 100));
        b.pump();
        CHECK(counting(Bench::bytesOf(b.blocks(again), 0, 1000), 232, 100));
        static_cast<void>(b.blocks(watcher));
    }

    test("it names no block: everything it was handed and has not acknowledged comes again");
    CHECK(b.firmware.log(0, 76, 100));
    b.pump();
    CHECK(b.taken(again).size() == 1);
    b.service.setStream(again, false);   // this time its stream channel alone
    b.service.setStream(again, true);
    resume.resume = RttResume{.token = token, .last = std::nullopt};
    {
        auto const* const back = b.reply<W::RttOpened>(again, resume);
        CHECK(back != nullptr && back->resumed);
        CHECK(counting(Bench::bytesOf(b.blocks(again), 0, 1100), 76, 100));
    }

    test("a token nobody has: a new place, and the client is told it is one");
    CHECK(b.firmware.log(0, 176, 10));
    b.pump();
    CHECK(b.taken(again).size() == 1);
    b.service.close(again);
    auto const stranger = b.client("b");
    resume.resume       = RttResume{.token = token + 1, .last = std::nullopt};
    {
        auto const* const fresh = b.reply<W::RttOpened>(stranger, resume);
        CHECK(fresh != nullptr && !fresh->resumed && fresh->token != 0 && fresh->token != token
              && fresh->told.size() == 2 && fresh->told[0] == 1210);
        CHECK(b.blocks(stranger)
                .empty());   // from where the log stands: what was told before is not its
    }

    test("a place nobody comes back to costs nothing: it is kept");
    b.platform.wait(std::chrono::seconds{60});
    static_cast<void>(b.service.work());
    CHECK_EQ(b.service.orphaned(), 0U);
    resume.resume = RttResume{.token = token, .last = std::nullopt};
    {
        auto const        late = b.client("a");
        auto const* const back = b.reply<W::RttOpened>(late, resume);
        CHECK(back != nullptr && back->resumed);
        CHECK(counting(Bench::bytesOf(b.blocks(late), 0, 1200),
                       176,
                       10));   // the block it never acknowledged
        b.service.close(late);
    }
    b.platform.wait(std::chrono::seconds{601});
    static_cast<void>(b.service.work());
    CHECK(b.service.orphaned() == 0);   // it had everything: nothing was dropped with it
    {
        auto const        late  = b.client("a");
        auto const* const fresh = b.reply<W::RttOpened>(late, resume);
        CHECK(fresh != nullptr && !fresh->resumed);   // but after that long the place is gone
        b.service.close(late);
    }

    test(
      "a place that holds the pump back while its client is away (it closed RTT first): dropped "
      "after a while, counted, and the others read on");
    Bench      crowded;
    auto const reader = crowded.client("r");
    CHECK(crowded.openRtt(reader) != nullptr);
    auto const gone = crowded.client("g");
    CHECK(crowded.openRtt(gone) != nullptr);
    CHECK(crowded.reply<W::RttClosed>(gone, W::RttClose{}) != nullptr);
    crowded.service.close(gone);
    unsigned     logged{};
    std::uint8_t next{};
    while(logged != 200 && crowded.firmware.log(0, next, 1000)) {
        next = static_cast<std::uint8_t>(next + 1000);
        ++logged;
        crowded.pump();
        static_cast<void>(crowded.blocks(reader));   // the one that is there has every block
    }
    CHECK(logged > 50 && logged < 80);   // the place of the one that is away filled the ring
    CHECK(!crowded.service.work());
    CHECK_EQ(crowded.service.orphaned(), 0U);
    crowded.platform.wait(std::chrono::seconds{4});
    CHECK(!crowded.service.work());   // not yet: it may still come back
    crowded.platform.wait(std::chrono::seconds{2});
    CHECK(crowded.service.work());   // now the others go first
    CHECK(crowded.service.orphaned() > 60'000);
    crowded.pump();
    static_cast<void>(crowded.blocks(reader));
    CHECK(crowded.firmware.log(0, next, 1000));
    CHECK(crowded.pump() == 1);

    test(
      "a slow printer's connection goes with RTT open and the ring full of what it has not taken: "
      "it "
      "is back a moment later (its next session, behind a boot) - its place there, every byte");
    {
        // mutation: such a place given up as soon as the client that is there needs the room
        Bench      b3;
        auto const quick = b3.client("q");
        CHECK(b3.openRtt(quick) != nullptr);
        auto const                slow    = b3.client("s");
        auto const* const         sOpened = b3.openRtt(slow);
        auto const                sToken  = sOpened != nullptr ? sOpened->token : 0U;
        std::uint32_t             logged3{};
        std::vector<std::uint8_t> itsBytes;
        auto const                append3 = [&](std::vector<W::Block> const& blocks) {
            auto const bytes
              = Bench::bytesOf(blocks, 0, static_cast<std::uint32_t>(itsBytes.size()));
            itsBytes.insert(itsBytes.end(), bytes.begin(), bytes.end());
        };
        while(logged3 < 200'000U && b3.firmware.log(0, static_cast<std::uint8_t>(logged3), 1000)) {
            logged3 += 1000U;
            b3.pump();
            static_cast<void>(b3.blocks(quick));
        }
        CHECK(logged3 > 50'000U && logged3 < 80'000U);   // the ring is full, the target's too
        b3.service.close(slow);
        for(unsigned turn = 0; turn != 6; ++turn) {
            b3.platform.wait(std::chrono::milliseconds{50});
            CHECK(!b3.service.work());   // the one that is there waits for it as it did before
        }
        CHECK_EQ(b3.service.orphaned(), 0U);
        auto const slowAgain   = b3.client("s");
        auto       sOpen       = Bench::open();
        sOpen.resume           = RttResume{.token = sToken, .last = std::nullopt};
        auto const* const back = b3.reply<W::RttOpened>(slowAgain, sOpen);
        CHECK(back != nullptr && back->resumed && back->token == sToken);
        for(unsigned round = 0; round != 200 && itsBytes.size() != logged3; ++round) {
            append3(b3.blocks(slowAgain));
            b3.pump();
            static_cast<void>(b3.blocks(quick));
        }
        CHECK(counting(itsBytes, 0, logged3));
    }

    test(
      "a place the probe read for while its client was away holds the pump back for the one that "
      "is there: dropped after reconnectGrace, counted - the stream ring was the away client's "
      "buffer, and it is full");
    {
        Bench      b2;
        auto const there = b2.client("r");
        CHECK(b2.openRtt(there) != nullptr);
        auto const        killed  = b2.client("k");
        auto const* const kOpened = b2.openRtt(killed);
        auto const        kToken  = kOpened != nullptr ? kOpened->token : 0U;
        b2.service.close(killed);   // its connection dies with RTT open: read for
        unsigned     chunks{};
        std::uint8_t from{};
        auto const   flood2 = [&] {
            while(chunks != 200 && b2.firmware.log(0, from, 1000)) {
                from = static_cast<std::uint8_t>(from + 1000);
                ++chunks;
                b2.pump();
                static_cast<void>(b2.blocks(there));
            }
        };
        flood2();
        CHECK(chunks > 50 && chunks < 80);   // the away one's share: the ring
        b2.platform.wait(Service<SimPlatform>::reconnectGrace - std::chrono::milliseconds{100});
        CHECK(!b2.service.work());
        CHECK_EQ(b2.service.orphaned(), 0U);
        b2.platform.wait(std::chrono::milliseconds{200});
        b2.pump();   // mutation: kept for resumeGrace, as one that closed its log
        CHECK(b2.service.orphaned() > 60'000);
        static_cast<void>(b2.blocks(there));
        flood2();
        CHECK_EQ(chunks, 200U);   // from then on the target never has to refuse
        auto const kAgain      = b2.client("k");
        auto       kOpen       = Bench::open();
        kOpen.resume           = RttResume{.token = kToken, .last = std::nullopt};
        auto const* const back = b2.reply<W::RttOpened>(kAgain, kOpen);
        CHECK(back != nullptr && !back->resumed);   // its place is gone
    }

    test(
      "alone, and its connection dies: the pump reads on into its place; back, it is handed again "
      "what it had not acknowledged, then what was read while it was away, in the same session");
    Bench             solo;
    auto const        s       = solo.client("s");
    auto const* const sOpened = solo.openRtt(s);
    auto const        sToken  = sOpened != nullptr ? sOpened->token : 0U;
    CHECK(solo.firmware.log(0, 0, 300));
    solo.pump();
    CHECK(solo.taken(s).size() == 1);
    solo.service.close(s);
    CHECK(solo.firmware.log(0, 44, 100));
    CHECK(solo.service.work());
    CHECK_EQ(solo.firmware.readOffset(0), 400U);   // read for it, not waiting in the target
    auto const sAgain = solo.client("s");
    auto       sOpen  = Bench::open();
    sOpen.resume      = RttResume{.token = sToken, .last = std::nullopt};
    {
        auto const* const back = solo.reply<W::RttOpened>(sAgain, sOpen);
        CHECK(back != nullptr && back->resumed && back->session == 1);
        solo.pump();
        auto const pieces = Bench::sessions(solo.blocks(sAgain));
        CHECK(pieces.size() == 1);
        if(pieces.size() == 1) { CHECK(counting(Bench::bytesOf(pieces[0], 0), 0, 400)); }
    }

    test("the probe restarted: a token of the run before is none of this run's");
    {
        Bench earlier;
        earlier.platform.bootNonce = 0x1111'2222;
        Bench later;
        later.platform.bootNonce  = 0x3333'4444;
        auto const        e       = earlier.client("p");
        auto const        l2      = later.client("p");
        auto const* const eOpened = earlier.openRtt(e);
        auto const        eToken  = eOpened != nullptr ? eOpened->token : 0U;
        auto const* const lOpened = later.openRtt(l2);
        auto const        lToken  = lOpened != nullptr ? lOpened->token : 0U;
        CHECK(eToken != 0 && lToken != 0 && eToken != lToken);
        later.service.close(l2);
        auto const lBack        = later.client("p");
        auto       asking       = Bench::open();
        asking.resume           = RttResume{.token = eToken, .last = std::nullopt};
        auto const* const fresh = later.reply<W::RttOpened>(lBack, asking);
        CHECK(fresh != nullptr && !fresh->resumed);
    }

    test("more clients away than there are places: the one away the longest makes room, counted");
    {
        Bench                      many;
        std::vector<std::uint64_t> tokens;
        for(unsigned i = 0; i != Service<SimPlatform>::subscriptions + 1; ++i) {
            auto const        c      = many.client("c");
            auto const* const cOpen2 = many.openRtt(c);
            CHECK(cOpen2 != nullptr);
            tokens.push_back(cOpen2 != nullptr ? cOpen2->token : 0U);
            CHECK(many.firmware.log(0, static_cast<std::uint8_t>(i), 10));
            many.pump();   // a block it never acknowledges
            many.service.close(c);
            many.platform.wait(std::chrono::seconds{1});
        }
        CHECK(many.service.orphaned() != 0);   // the ninth put the first one out
        auto const back   = many.client("c");
        auto       asking = Bench::open();
        asking.resume     = RttResume{.token = tokens.front(), .last = std::nullopt};
        {
            auto const* const fresh = many.reply<W::RttOpened>(back, asking);
            CHECK(fresh != nullptr && !fresh->resumed);   // (and this one the second)
        }
        many.service.close(back);
        auto const last = many.client("c");
        asking.resume   = RttResume{.token = tokens.back(), .last = std::nullopt};
        {
            auto const* const kept = many.reply<W::RttOpened>(last, asking);
            CHECK(kept != nullptr && kept->resumed);   // the one that left last is still there
        }
    }

    test("a client that did not ask for every byte has no token, and nothing is kept for it");
    Bench             lossy;
    auto const        l    = lossy.client("l");
    auto const* const open = lossy.openRtt(l, false);
    CHECK(open != nullptr && open->token == 0);
    lossy.service.close(l);
    auto const lAgain = lossy.client("l");
    auto       lOpen  = Bench::open(false);
    lOpen.resume      = RttResume{.token = 0, .last = std::nullopt};
    {
        auto const* const fresh = lossy.reply<W::RttOpened>(lAgain, lOpen);
        CHECK(fresh != nullptr && !fresh->resumed && fresh->session == 2);
    }

    test(
      "a boot while it is away: the probe begins the next session itself; back, the old boot's "
      "last bytes first, then the new boot's session");
    Bench             booted;
    auto const        v       = booted.client("v");
    auto const* const vOpened = booted.openRtt(v);
    auto const        vToken  = vOpened != nullptr ? vOpened->token : 0U;
    CHECK(booted.firmware.log(0, 0, 60));
    booted.pump();
    CHECK(booted.taken(v).size() == 1);
    booted.service.close(v);
    booted.firmware.boot();
    CHECK(booted.firmware.log(0, 9, 30));
    // the probe's loop while it is away: the boot seen, the next session begun, read
    booted.pump();
    CHECK_EQ(booted.firmware.readOffset(0), 30U);
    auto const vAgain = booted.client("v");
    auto       vOpen  = Bench::open();
    vOpen.resume      = RttResume{.token = vToken, .last = std::nullopt};
    {
        auto const* const back = booted.reply<W::RttOpened>(vAgain, vOpen);
        CHECK(back != nullptr && back->resumed && back->epoch == 2 && back->session == 2);
        booted.pump();
        auto const all    = booted.blocks(vAgain);
        auto const pieces = Bench::sessions(all);
        CHECK(pieces.size() == 2);
        if(pieces.size() == 2) {
            CHECK(counting(Bench::bytesOf(pieces[0], 0), 0, 60));
            CHECK(counting(Bench::bytesOf(pieces[1], 0), 9, 30));
        }
        for(auto const& block : all) {
            if(auto const* const session = std::get_if<W::RttSession>(&block.body)) {
                CHECK(session->number == 2 && session->epoch == 2 && session->fenced);
            }
        }
    }
}

// A lossless client whose connection dies with RTT open (a printer killed, a network cut): the probe reads on into its
// place while it is away (plans/kvasir_probe/RTT_WHILE_AWAY.md).
struct Away {
    Bench         b;
    std::uint8_t  slot{b.client("a")};
    std::uint64_t token{};
    std::uint32_t logged{};   // bytes the firmware's ring took, counting from 0

    explicit Away(bool closeFirst = false) {
        auto const* const opened = b.openRtt(slot);
        token                    = opened != nullptr ? opened->token : 0U;
        CHECK(token != 0);
        if(closeFirst) { CHECK(b.reply<W::RttClosed>(slot, W::RttClose{}) != nullptr); }
        b.service.close(slot);   // its connection dies
    }

    /// `count` bytes in chunks of `chunk`, the probe's loop turning between them; false: the target's ring refused one.
    bool log(std::uint32_t count,
             std::uint32_t chunk = 1000) {
        for(std::uint32_t done = 0; done < count; done += chunk) {
            auto const n = std::min(chunk, count - done);
            if(!b.logAtRate(static_cast<std::uint8_t>(logged), n)) { return false; }
            logged += n;
            b.pump();
        }
        return true;
    }

    /// The firmware logging a 12-byte line every `lineEvery` for `time`, the probe's loop turning every 50 us; `most`:
    /// the most ring 0 held unread at any turn. False: the target's ring refused a line.
    bool steady(std::chrono::microseconds lineEvery,
                std::chrono::milliseconds time,
                std::uint32_t&            most) {
        constexpr std::chrono::microseconds turn{50};
        constexpr std::uint32_t             line{12};
        for(std::chrono::microseconds t{}; t < time; t += lineEvery) {
            if(!b.firmware.log(0, static_cast<std::uint8_t>(logged), line)) { return false; }
            logged += line;
            for(std::chrono::microseconds in{}; in < lineEvery; in += turn) {
                b.platform.wait(turn);
                static_cast<void>(b.service.work());
                most = std::max(most, b.firmware.filled(0));
            }
        }
        return true;
    }

    /// The client back on a new connection, naming its place.
    std::optional<std::uint8_t> back(W::RttOpened const** opened = nullptr) {
        auto const again         = b.client("a");
        auto       open          = Bench::open();
        open.resume              = RttResume{.token = token, .last = std::nullopt};
        auto const* const answer = b.reply<W::RttOpened>(again, open);
        if(opened != nullptr) { *opened = answer; }
        return answer != nullptr ? std::optional{again} : std::nullopt;
    }

    /// Everything the place has for the session in `slot`, taken and acknowledged until the pump has nothing more.
    std::vector<W::Block> drain(std::uint8_t s) {
        std::vector<W::Block> all;
        for(unsigned i = 0; i != 1000; ++i) {
            auto const blocks = b.blocks(s);
            b.pump();
            if(blocks.empty()) { break; }
            all.insert(all.end(), blocks.begin(), blocks.end());
        }
        return all;
    }
};

void awayReading() {
    test(
      "away for longer than the target's ring holds: back, it gets every byte, nothing counted "
      "lost");
    {
        Away       a;
        auto const releases = a.b.platform.releases;
        CHECK(a.log(10 * Firmware::firstSize));      // ten rings' worth, and the target never waits
        CHECK_EQ(a.b.platform.releases, releases);   // the target held for it meanwhile
        auto const again = a.back();
        CHECK(again.has_value());
        if(again) {
            auto const blocks = a.drain(*again);
            CHECK(Bench::sessions(blocks).size() == 1);   // one session: nothing ended it
            CHECK(counting(Bench::bytesOf(blocks, 0), 0, a.logged));
            CHECK_EQ(a.b.gap(*again), 0U);
        }
        CHECK_EQ(a.b.service.orphaned(), 0U);
    }

    test(
      "away until the stream ring is full: the reading ends there and the target is let go, the "
      "pump's session kept; back, the probe's ring, then the target's in the same session - the "
      "bytes its ring refused are the only gap");
    {
        Away a;
        // away longer than resumeGrace, and nobody else is there
        a.b.platform.wait(std::chrono::seconds{6});
        auto const releases = a.b.platform.releases;
        while(a.log(1000)) {}
        auto const held = a.logged;
        CHECK(held > Service<SimPlatform>::streamBytes - 2 * streamFrameBytes);
        CHECK(held < Service<SimPlatform>::streamBytes + Firmware::firstSize);
        // the target's ring is full: what it logs now it refuses (counts)
        CHECK(!a.b.firmware.log(0, 0, 1000));
        CHECK(!a.b.service.work());
        // the pins let go: nobody is read for any more
        CHECK_EQ(a.b.platform.releases, releases + 1);
        a.b.platform.wait(std::chrono::seconds{6});
        static_cast<void>(a.b.service.work());
        CHECK_EQ(a.b.service.orphaned(), 0U);   // the place is kept: it costs nobody anything
        W::RttOpened const* opened{};
        auto const          again = a.back(&opened);
        // nothing begins anew: the resume needs no room for a session's beginning (the ring is full of its own)
        CHECK(again && opened != nullptr && opened->resumed && opened->session == 1);
        if(again) {
            auto const blocks = a.drain(*again);
            CHECK(Bench::sessions(blocks).size() == 1);
            CHECK(counting(Bench::bytesOf(blocks, 0), 0, held));
        }
        CHECK(a.log(1000));   // the target logs again
        CHECK_EQ(a.b.service.orphaned(), 0U);
    }

    test(
      "a client that never comes back: its place dropped after resumeLimit, counted; the reading "
      "stops and the target is let go");
    {
        Away       a;
        auto const releases = a.b.platform.releases;
        CHECK(a.log(3000));
        a.b.platform.wait(std::chrono::seconds{601});
        static_cast<void>(a.b.service.work());
        CHECK(a.b.service.orphaned() >= 3000);
        CHECK_EQ(a.b.platform.releases, releases + 1);
        auto const at = a.b.firmware.readOffset(0);
        CHECK(a.b.firmware.log(0, 0, 100));
        CHECK(!a.b.service.work());   // nobody is read for
        CHECK_EQ(a.b.firmware.readOffset(0), at);
        W::RttOpened const* opened{};
        CHECK(a.back(&opened) && opened != nullptr
              && !opened->resumed);   // a new place: the old one is gone
    }

    test("a client that closed RTT before it went (an announced reset): nothing is read for it");
    {
        Away       a{true};
        auto const at = a.b.firmware.readOffset(0);
        CHECK(a.b.firmware.log(0, 0, 100));
        CHECK(!a.b.service.work());
        CHECK_EQ(a.b.firmware.readOffset(0), at);
        CHECK_EQ(a.b.platform.releases, 1U);   // the target let go with its last client
    }

    test("back on its place, then closing RTT: it is not read for any more");
    {
        Away a;
        CHECK(a.log(100));
        auto const again = a.back();
        CHECK(again.has_value());
        if(again) {
            static_cast<void>(a.drain(*again));
            CHECK(a.b.reply<W::RttClosed>(*again, W::RttClose{}) != nullptr);
            auto const at = a.b.firmware.readOffset(0);
            CHECK(a.b.firmware.log(0, 0, 100));
            CHECK(!a.b.service.work());
            CHECK_EQ(a.b.firmware.readOffset(0), at);
        }
    }

    test(
      "a boot while a client is away, its block not set up yet: the probe looks again every "
      "awayRestartEvery, and begins the next session once it is there");
    {
        Away a;
        CHECK(a.log(100));
        a.b.firmware.boot();
        CHECK(a.b.firmware.log(0, 0, 30));
        CHECK(a.b.service.work());   // the boot seen: the session ends
        // (as if its init had not written the id yet)
        a.b.platform.ram.writeByte(Firmware::block, 0);
        CHECK(!a.b.service.work());   // a look finds no block
        auto const transfers = a.b.platform.target.transfers;
        for(unsigned i = 0; i != 5; ++i) { CHECK(!a.b.service.work()); }
        CHECK_EQ(a.b.platform.target.transfers, transfers);   // not at every turn
        a.b.platform.wait(Service<SimPlatform>::awayRestartEvery);
        CHECK(!a.b.service.work());
        CHECK(a.b.platform.target.transfers > transfers);   // looked again
        a.b.firmware.start();
        CHECK(a.b.firmware.log(0, 7, 50));
        a.b.platform.wait(Service<SimPlatform>::awayRestartEvery);
        a.b.pump();
        CHECK_EQ(a.b.firmware.readOffset(0), 50U);
        W::RttOpened const* opened{};
        auto const          again = a.back(&opened);
        CHECK(again && opened != nullptr && opened->resumed && opened->session == 2);
    }

    test(
      "offsets outside a ring while a client is away: the session ends, and is not begun again "
      "(also where a boot's end began the one before)");
    {
        Away a;
        CHECK(a.log(100));
        a.b.firmware.boot();
        CHECK(a.b.firmware.log(0, 0, 100));
        a.b.pump();   // the boot seen, the next session begun by the probe and read
        CHECK_EQ(a.b.firmware.readOffset(0), 100U);
        auto const field = Firmware::block + Block::descriptorAt(1) + Block::readOffsetField;
        a.b.platform.ram.setWord(field, 5000);
        a.b.pump();
        a.b.platform.ram.setWord(field, 0);   // right again: the client decides when it is back
        a.b.platform.wait(Service<SimPlatform>::awayRestartEvery);
        CHECK(a.b.firmware.log(0, 100, 50));
        CHECK(!a.b.service.work());
        CHECK_EQ(a.b.firmware.readOffset(0), 100U);
    }

    test("the probe restarts while a client is away: the target is let go with the sessions");
    {
        Away       a;
        auto const releases = a.b.platform.releases;
        a.b.service.leave(Restart::asked);
        a.b.service.letGo();
        CHECK_EQ(a.b.platform.releases, releases + 1);
    }

    test(
      "a client that is there beside one that is away: its view is the same - every byte once, in "
      "order, one session; a third joins the session read for the away one");
    {
        Bench      b;
        auto const watcher = b.client("w");
        CHECK(b.openRtt(watcher) != nullptr);
        auto const        gone   = b.client("g");
        auto const* const opened = b.openRtt(gone);
        auto const        token  = opened != nullptr ? opened->token : 0U;
        b.service.close(gone);
        std::uint32_t logged{};
        for(unsigned i = 0; i != 10; ++i) {
            CHECK(b.firmware.log(0, static_cast<std::uint8_t>(logged), 1000));
            logged += 1000;
            b.pump();
        }
        auto const seen = b.blocks(watcher);
        CHECK(Bench::sessions(seen).size() == 1 && counting(Bench::bytesOf(seen, 0), 0, logged));
        CHECK(b.reply<W::RttClosed>(watcher, W::RttClose{}) != nullptr);
        b.service.close(watcher);   // gone too, having said so: the away one alone is read for
        CHECK(b.firmware.log(0, static_cast<std::uint8_t>(logged), 500));
        logged += 500;
        CHECK(b.service.work());
        auto const        third  = b.client("t");
        auto const* const joined = b.openRtt(third, false);
        CHECK(joined != nullptr && !joined->resumed && joined->session == 1
              && joined->start == PlaceStart::record);
        CHECK(b.firmware.log(0, static_cast<std::uint8_t>(logged), 200));
        b.pump();
        CHECK(counting(Bench::bytesOf(b.blocks(third), 0, logged),
                       static_cast<std::uint8_t>(logged),
                       200));
        logged += 200;
        auto const again       = b.client("g");
        auto       open        = Bench::open();
        open.resume            = RttResume{.token = token, .last = std::nullopt};
        auto const* const back = b.reply<W::RttOpened>(again, open);
        CHECK(back != nullptr && back->resumed && back->session == 1);
        auto const all = b.blocks(again);
        CHECK(Bench::sessions(all).size() == 1 && counting(Bench::bytesOf(all, 0), 0, logged));
    }

    test(
      "read for clients away only, the pump gives way to a client that opens another block (its "
      "image changed): not refused as busy");
    {
        Away a;
        CHECK(a.log(100));
        auto const other = a.b.client("o");
        auto       open  = Bench::open();
        open.block       = Firmware::block + 0x40;   // no control block there
        CHECK(a.b.refusal(other, open) == Failure::noRttBlock);
        // refused, it took nothing from the one away: the reading for it goes on, in its session
        CHECK(a.log(3 * Firmware::firstSize));
        auto const again = a.back();
        CHECK(again.has_value());
        if(again) {
            auto const blocks = a.drain(*again);
            CHECK(Bench::sessions(blocks).size() == 1);
            CHECK(counting(Bench::bytesOf(blocks, 0), 0, a.logged));
        }
    }

    test(
      "offsets outside a ring end the session while a client is away: the reading for it ends, "
      "the target is let go");
    {
        Away       a;
        auto const releases = a.b.platform.releases;
        CHECK(a.log(100));
        auto const field = Firmware::block + Block::descriptorAt(1) + Block::readOffsetField;
        a.b.platform.ram.setWord(field, 5000);
        a.b.pump();
        CHECK_EQ(a.b.platform.releases, releases + 1);
        W::RttOpened const* opened{};
        a.b.platform.ram.setWord(field, 0);
        CHECK(a.back(&opened) && opened != nullptr && opened->resumed);   // the place is kept
    }

    test(
      "a boot while a client is away, and the block never set up again (another image): the probe "
      "looks for awayRestartFor, then the reading ends and the target is let go");
    {
        Away       a;
        auto const releases = a.b.platform.releases;
        CHECK(a.log(100));
        a.b.firmware.boot();
        CHECK(a.b.firmware.log(0, 0, 30));
        CHECK(a.b.service.work());   // the boot seen: the session ends
        a.b.platform.ram.writeByte(Firmware::block, 0);
        for(unsigned i = 0; i != 20; ++i) {
            a.b.platform.wait(std::chrono::milliseconds{500});
            static_cast<void>(a.b.service.work());
        }
        CHECK_EQ(a.b.platform.releases, releases);   // still looking
        a.b.platform.wait(std::chrono::seconds{1});
        static_cast<void>(a.b.service.work());
        CHECK_EQ(a.b.platform.releases, releases + 1);
        auto const transfers = a.b.platform.target.transfers;
        a.b.platform.wait(Service<SimPlatform>::awayRestartEvery);
        CHECK(!a.b.service.work());
        CHECK_EQ(a.b.platform.target.transfers, transfers);   // no more looks
    }

    test(
      "a client back on its place, the stream ring full of what it has not acknowledged, the "
      "session "
      "ended by a reset: its open is answered whatever the room - the client is the one that makes "
      "room, and it reads its place only with RTT open - and the session's beginning is told once "
      "there is room, in front of everything else of that session");
    {
        constexpr W::Reset reset{.kind         = ResetKind::system,
                                 .haltAtVector = false,
                                 .low          = Millis{0},
                                 .before       = {}};
        Bench              b;
        auto               s      = b.client("a");
        auto const         other  = b.client("b");
        auto const* const  opened = b.openRtt(s);
        auto const         token  = opened != nullptr ? opened->token : 0U;
        std::uint8_t       next{};
        // the client acknowledges nothing: the stream fills with the log, the target's ring behind it
        for(unsigned i = 0; i != 200 && b.firmware.log(0, next, 1000); ++i) {
            next = static_cast<std::uint8_t>(next + 1000);
            b.pump();
        }
        auto again   = Bench::open();
        again.resume = RttResume{.token = token,
                                 .last  = std::nullopt};   // (it has nothing that is in its log)
        std::uint32_t session{};
        unsigned      waited{};
        // Each round: the first client's connection dies, another client resets the target (the end of the session
        // nobody reads is told, whatever the room), the first one comes back to its place and opens RTT: a session
        // begins. The room shrinks by what is told, until a beginning has none.
        unsigned inReserve{};
        for(unsigned round = 0; round != 40 && waited < 2; ++round) {
            b.service.close(s);
            b.pump();   // (the reading for the one away ends at the full stream: nobody reads the session)
            CHECK(b.reply<W::Done>(other, reset) != nullptr);
            b.firmware.boot();
            s = b.client("a");
            if(b.service.rttStream().room() < Service<SimPlatform>::Pump::eventReserve) {
                ++inReserve;
                // (a client without a place there cannot make that room: it is told to ask again)
                CHECK(b.refusal(other, Bench::open()) == Failure::busy);
            }
            auto const        held    = b.service.streamHeld();
            auto const* const resumed = b.reply<W::RttOpened>(s, again);
            CHECK(resumed != nullptr && resumed->resumed);   // never "busy"
            if(resumed == nullptr) { break; }
            CHECK(resumed->session > session);
            session = resumed->session;
            if(b.service.streamHeld() == held) { ++waited; }   // its beginning waits for room
        }
        CHECK_EQ(waited, 2U);
        CHECK(
          inReserve
          > waited);   // answered with less than a mark's reserve left, its beginning told at once
        // the session runs; no pass reads while the stream has no room
        CHECK(b.firmware.log(1, 7, 30));
        b.pump();
        CHECK_EQ(b.firmware.filled(1), 30U);
        // the client reads its place: room, and the beginning comes, then what the session read
        auto blocks = b.blocks(s);
        b.pump();
        std::size_t const before = blocks.size();
        for(auto const& block : b.blocks(s)) { blocks.push_back(block); }
        CHECK(blocks.size() >= before + 2);
        if(blocks.size() >= before + 2) {
            auto const* const begun = std::get_if<W::RttSession>(&blocks[before].body);
            CHECK(begun != nullptr && begun->number == session);
            CHECK(counting(
              Bench::bytesOf({blocks.begin() + static_cast<std::ptrdiff_t>(before), blocks.end()},
                             1),
              7,
              30));
        }
        // What the stream tells is a sequence of sessions: beginnings with rising numbers, at most one end behind
        // each (an end without room is counted, not told: rttBlocksLost) - and none for a session whose beginning
        // never came (it would be read as a second end of the session before it).
        std::uint32_t last{};
        bool          rising{true};
        bool          ended{true};   // (the first session's beginning stood in front of this place)
        unsigned      ends{};
        unsigned      doubled{};
        for(auto const& block : blocks) {
            if(auto const* const begun = std::get_if<W::RttSession>(&block.body)) {
                rising = rising && begun->number > last;
                last   = begun->number;
                ended  = false;
            } else if(auto const* const event = std::get_if<W::RttEvent>(&block.body);
                      event != nullptr && event->what == RttChange::reinit)
            {
                if(std::exchange(ended, true) && ends != 0) { ++doubled; }
                ++ends;
            }
        }
        CHECK(rising);
        CHECK_EQ(doubled, 0U);
        CHECK_EQ(last, session);
    }

    test(
      "a client that is there and slow, one away read for behind it: the full ring does not end "
      "that reading - once the slow one has caught up and gone, the pump reads on for the one "
      "away");
    {
        Bench      b;
        auto const slow = b.client("s");
        CHECK(b.openRtt(slow) != nullptr);
        std::uint32_t logged{};
        // the slow one lags 60 KB behind, then one joins and is killed
        while(logged < 60'000) {
            CHECK(b.firmware.log(0, static_cast<std::uint8_t>(logged), 1000));
            logged += 1000;
            b.pump();
        }
        auto const        gone   = b.client("g");
        auto const* const opened = b.openRtt(gone, true);
        auto const        token  = opened != nullptr ? opened->token : 0U;
        auto const        joined = logged;
        b.service.close(gone);
        while(b.firmware.log(0, static_cast<std::uint8_t>(logged), 1000)) {
            logged += 1000;
            b.pump();
        }
        CHECK(!b.service.work());   // the ring full: the slow one holds it
        static_cast<void>(b.blocks(slow));
        b.pump();
        CHECK(b.reply<W::RttClosed>(slow, W::RttClose{}) != nullptr);
        static_cast<void>(b.blocks(slow));
        b.service.close(slow);
        auto const at = b.firmware.readOffset(0);
        CHECK(b.firmware.log(0, static_cast<std::uint8_t>(logged), 500));
        logged += 500;
        b.pump();
        CHECK(b.firmware.readOffset(0) != at);   // read on, for the one away
        auto const again = b.client("g");
        auto       open  = Bench::open();
        open.resume      = RttResume{.token = token, .last = std::nullopt};
        CHECK(b.reply<W::RttOpened>(again, open) != nullptr);
        auto const blocks = b.blocks(again);
        auto const bytes  = Bench::bytesOf(blocks, 0, joined);
        CHECK(!bytes.empty() && bytes.size() == logged - joined);
    }
}

void closedPlaceHoldsNobodyBack() {
    test(
      "a place its client closed for good (a printer that flashes: its session's RttClose, then "
      "RttClose::place from its next connection, then a new place) holds the client reading now "
      "back for no grace: dropped as soon as the stream has no room, the target never refuses");
    Bench             b;
    auto const        first  = b.client("a");
    auto const* const opened = b.openRtt(first);
    auto const        token  = opened != nullptr ? opened->token : 0U;
    CHECK(token != 0);
    CHECK(b.firmware.log(0, 0, 300));
    b.pump();
    static_cast<void>(b.blocks(first));
    CHECK(b.reply<W::RttClosed>(first, W::RttClose{}) != nullptr);   // the session's end
    static_cast<void>(b.blocks(first));
    b.service.close(first);
    auto const closer = b.client("a");   // the next connection: the flash's
    CHECK(b.reply<W::RttClosed>(closer, W::RttClose{.resetPause = {}, .place = token}) != nullptr);
    b.service.close(closer);
    auto const reader = b.client("a");   // the boot behind the flash, on a place of its own
    CHECK(b.openRtt(reader) != nullptr);
    // at 229's rate until just before resumeGrace, the reader taking everything: more than the stream ring and the
    // target's ring hold together
    constexpr auto until = std::chrono::duration_cast<ProbeTime>(Service<SimPlatform>::resumeGrace
                                                                 - std::chrono::milliseconds{500});
    std::uint32_t  logged{};
    bool           refused{};
    std::uint32_t  got{};
    while(b.service.now() < until) {
        if(!b.logAtRate(static_cast<std::uint8_t>(logged), 1000)) {
            refused = true;
            break;
        }
        logged += 1000;
        b.pump();
        got += static_cast<std::uint32_t>(Bench::bytesOf(b.blocks(reader), 0, got).size());
    }
    CHECK(!refused);
    CHECK(logged > Service<SimPlatform>::streamBytes + Firmware::firstSize);
    b.pump();
    got += static_cast<std::uint32_t>(Bench::bytesOf(b.blocks(reader), 0, got).size());
    CHECK_EQ(got, logged);

    test(
      "a place closed for good and then taken back by its client (what the probe read behind a "
      "reset's pause) is kept again as any other when it goes away: for resumeGrace, held back "
      "for");
    {
        Bench             c;
        auto const        a      = c.client("a");
        auto const* const placed = c.openRtt(a);
        auto const        kept   = placed != nullptr ? placed->token : 0U;
        CHECK(kept != 0);
        CHECK(c.firmware.log(0, 0, 300));
        c.pump();
        static_cast<void>(c.blocks(a));
        CHECK(c.reply<W::RttClosed>(a, W::RttClose{}) != nullptr);
        static_cast<void>(c.blocks(a));
        c.service.close(a);
        auto const again = c.client("a");
        CHECK(c.reply<W::RttClosed>(again, W::RttClose{.resetPause = {}, .place = kept})
              != nullptr);
        auto open                 = Bench::open();
        open.resume               = RttResume{.token = kept, .last = std::nullopt};
        auto const* const resumed = c.reply<W::RttOpened>(again, open);
        CHECK(resumed != nullptr && resumed->resumed);
        static_cast<void>(c.blocks(again));
        CHECK(c.reply<W::RttClosed>(again, W::RttClose{}) != nullptr);   // away again, kept
        static_cast<void>(c.blocks(again));
        c.service.close(again);
        auto const other = c.client("b");
        CHECK(c.openRtt(other) != nullptr);
        std::uint32_t done{};
        while(done < 2 * Service<SimPlatform>::streamBytes
              && c.logAtRate(static_cast<std::uint8_t>(done), 1000))
        {
            done += 1000;
            c.pump();
            static_cast<void>(c.blocks(other));
        }
        CHECK(c.service.now()
              < std::chrono::duration_cast<ProbeTime>(Service<SimPlatform>::resumeGrace));
        auto const back         = c.client("a");
        auto       open2        = Bench::open();
        open2.resume            = RttResume{.token = kept, .last = std::nullopt};
        auto const* const there = c.reply<W::RttOpened>(back, open2);
        CHECK(there != nullptr && there->resumed);
    }
}

// Two printers away, `cut` nearly a whole stream ring behind `killed`, and one reading: the ring is full of what the
// first one left. `holderFirst`: that one has the lower place; `graceOver`: both are away for longer than resumeGrace.
void onlyTheHolderGivenUp(bool holderFirst,
                          bool graceOver) {
    Bench                           b;
    std::array<std::uint64_t, 2>    tokens{};
    std::array<std::uint8_t, 2>     slots{};
    std::array<std::string_view, 2> names{"a", "b"};
    std::size_t const               killed = holderFirst ? 0 : 1;
    std::size_t const               cut    = holderFirst ? 1 : 0;
    for(std::size_t i = 0; i != slots.size(); ++i) {
        slots[i]                 = b.client(names[i]);
        auto const* const opened = b.openRtt(slots[i]);
        tokens[i]                = opened != nullptr ? opened->token : 0U;
        CHECK(tokens[i] != 0);
    }
    auto const reader = b.client("c");
    CHECK(b.openRtt(reader) != nullptr);
    b.service.close(slots[killed]);
    std::uint32_t logged{};
    auto const    log = [&] {
        CHECK(b.logAtRate(static_cast<std::uint8_t>(logged), 500));
        logged += 500;
        b.pump();
        static_cast<void>(b.blocks(reader));
    };
    // the other one is cut near the end: all but the last bytes of the ring are the first one's
    constexpr std::size_t nearlyFull{Service<SimPlatform>::streamBytes
                                     - (2 * Service<SimPlatform>::Pump::eventReserve)
                                     - (4 * streamFrameBytes)};
    while(b.service.streamHeld() < nearlyFull) {
        log();
        static_cast<void>(b.blocks(slots[cut]));
    }
    auto const had = logged;
    b.service.close(slots[cut]);
    constexpr auto grace
      = std::chrono::ceil<std::chrono::microseconds>(Service<SimPlatform>::resumeGrace);
    if(graceOver) {
        b.platform.wait(grace);
        b.pump();
    }
    for(std::size_t held = 0; b.service.streamHeld() > held;) {   // until a place is given up
        held = b.service.streamHeld();
        log();
    }
    CHECK(graceOver == (b.service.now() >= grace));
    auto const resumed = [&](std::size_t which) {
        auto const slot         = b.client(names[which]);
        auto       open         = Bench::open();
        open.resume             = RttResume{.token = tokens[which], .last = std::nullopt};
        auto const* const reply = b.reply<W::RttOpened>(slot, open);
        return reply != nullptr && reply->resumed ? std::optional{slot} : std::nullopt;
    };
    auto const again = resumed(cut);
    CHECK(again.has_value());
    CHECK(again
          && counting(Bench::bytesOf(b.blocks(*again), 0, had),
                      static_cast<std::uint8_t>(had),
                      logged - had));
    CHECK(!resumed(killed).has_value());
}

// The stream ring full of what a killed printer left, nobody reading, and a printer that has no place there: it is the
// one that waits for the room, and nobody else is there to make it.
void newcomerBehindTheKilled() {
    test(
      "a printer killed with the stream ring full, the session ended by a reset: a new one without "
      "that place is told to ask again for resumeGrace, not for resumeLimit - then the killed "
      "one's place is given up, and the new one gets the log");
    constexpr W::Reset reset{.kind         = ResetKind::system,
                             .haltAtVector = false,
                             .low          = Millis{0},
                             .before       = {}};
    Bench              b;
    auto               killed   = b.client("a");
    auto const         newcomer = b.client("b");
    auto const* const  opened   = b.openRtt(killed);
    auto               back     = Bench::open();
    back.resume = RttResume{.token = opened != nullptr ? opened->token : 0U, .last = std::nullopt};
    std::uint8_t next{};
    // it acknowledges nothing: the stream fills with the log, the target's ring behind it
    for(unsigned i = 0; i != 200 && b.firmware.log(0, next, 1000); ++i) {
        next = static_cast<std::uint8_t>(next + 1000);
        b.pump();
    }
    // killed, the target reset, back and killed again: every end that is told takes of the last room
    for(unsigned round = 0;
        round != 40 && b.service.rttStream().room() >= Service<SimPlatform>::Pump::eventReserve;
        ++round)
    {
        if(round != 0) {
            killed = b.client("a");
            CHECK(b.reply<W::RttOpened>(killed, back) != nullptr);
        }
        b.service.close(killed);
        b.pump();
        CHECK(b.reply<W::Done>(newcomer, reset) != nullptr);
        b.firmware.boot();
    }
    CHECK(b.service.rttStream().room() < Service<SimPlatform>::Pump::eventReserve);
    auto const orphaned = b.service.orphaned();

    // the killed one's successor may be on its way: its place is kept for that long
    CHECK(b.refusal(newcomer, Bench::open()) == Failure::busy);
    CHECK_EQ(b.service.orphaned(), orphaned);
    constexpr auto grace
      = std::chrono::ceil<std::chrono::microseconds>(Service<SimPlatform>::resumeGrace);
    b.platform.wait(grace);
    b.pump();
    CHECK(b.openRtt(newcomer) != nullptr);
    CHECK(b.service.orphaned() > orphaned);   // what was kept is lost, and counted
    CHECK(b.firmware.log(0, 7, 300));
    b.pump();
    CHECK(counting(Bench::bytesOf(b.blocks(newcomer), 0), 7, 300));

    // whoever comes for the place now begins a new one
    killed                    = b.client("a");
    auto const* const resumed = b.reply<W::RttOpened>(killed, back);
    CHECK(resumed != nullptr && !resumed->resumed);
}

void placesGivenUp() {
    test(
      "two away, one reading, the stream ring full of what one of them left: that one's place is "
      "given up, the other's, which holds nothing back, is kept - whichever has the lower place, "
      "and however long they are away");
    for(bool const holderFirst : {true, false}) {
        for(bool const graceOver : {false, true}) { onlyTheHolderGivenUp(holderFirst, graceOver); }
    }

    test(
      "the one that holds the room is there and slow: the place of one away for longer than "
      "resumeGrace, which makes no room, is kept");
    Bench      b;
    auto const slow = b.client("s");
    CHECK(b.openRtt(slow) != nullptr);
    std::uint32_t logged{};
    auto const    log = [&] {
        if(!b.logAtRate(static_cast<std::uint8_t>(logged), 500)) { return false; }
        logged += 500;
        b.pump();
        return true;
    };
    for(unsigned i = 0; i != 40; ++i) { CHECK(log()); }   // the slow one is that far behind
    auto const        gone   = b.client("g");
    auto const* const opened = b.openRtt(gone, true);
    auto const        token  = opened != nullptr ? opened->token : 0U;
    CHECK(token != 0);
    auto const joined = logged;
    b.service.close(gone);
    while(log()) {}   // the stream ring and the target's are full
    b.platform.wait(
      std::chrono::ceil<std::chrono::microseconds>(Service<SimPlatform>::resumeGrace));
    b.pump();
    static_cast<void>(b.blocks(slow));   // it reads on
    b.pump();
    auto const again        = b.client("g");
    auto       open         = Bench::open();
    open.resume             = RttResume{.token = token, .last = std::nullopt};
    auto const* const reply = b.reply<W::RttOpened>(again, open);
    CHECK(reply != nullptr && reply->resumed);
    CHECK(counting(Bench::bytesOf(b.blocks(again), 0, joined),
                   static_cast<std::uint8_t>(joined),
                   logged - joined));
}

void awayReadingEnded() {
    test(
      "two away, the stream ring full: the reading ends for both; one back, then closing RTT: the "
      "pump keeps the session for the other but reads nothing for it any more");
    Bench             b;
    auto const        first  = b.client("a");
    auto const* const opened = b.openRtt(first);
    auto const        token  = opened != nullptr ? opened->token : 0U;
    b.service.close(first);
    std::uint32_t logged{};
    while(logged < 30'000) {
        CHECK(b.logAtRate(static_cast<std::uint8_t>(logged), 1000));
        logged += 1000;
        b.pump();
    }
    auto const second = b.client("b");
    CHECK(b.openRtt(second) != nullptr);
    b.service.close(second);
    while(b.logAtRate(static_cast<std::uint8_t>(logged), 1000)) {
        logged += 1000;
        b.pump();
    }
    CHECK(!b.service.work());
    auto const again = b.client("a");
    auto       open  = Bench::open();
    open.resume      = RttResume{.token = token, .last = std::nullopt};
    CHECK(b.reply<W::RttOpened>(again, open) != nullptr);
    for(unsigned i = 0; i != 100 && !b.blocks(again).empty(); ++i) { b.pump(); }
    CHECK(b.reply<W::RttClosed>(again, W::RttClose{}) != nullptr);
    static_cast<void>(b.blocks(again));
    auto const at = b.firmware.readOffset(0);
    CHECK(b.firmware.log(0, static_cast<std::uint8_t>(logged), 100));
    b.pump();
    CHECK_EQ(b.firmware.readOffset(0), at);
}

// While only clients away are read for the pump waits for a share of the target's ring between two passes
// (AwayPace.hpp, RTT_WHILE_AWAY.md "Fewer passes while away").
void awayPace() {
    using std::chrono::microseconds;
    using std::chrono::milliseconds;

    test(
      "AwayPace: a window closes once a ring told a share; the wait is share / the rate, "
      "bounded by half the ring at the fastest rate seen; a pass that left bytes keeps the next "
      "one due; a new session or reset(): every pass at once");
    {
        using Ring                   = AwayPace::Ring;
        auto const                at = [](unsigned ms) { return ProbeTime{milliseconds{ms}}; };
        std::array<Ring, 1> const rings{Ring{.size = 4096}};
        constexpr auto            share = AwayPace::shareOf(4096);
        static_assert(share == Limit::rttData / 2 && AwayPace::shareOf(600) == 300);
        AwayPace pace;
        auto     told = [&](std::uint32_t n) { return std::array<std::uint32_t, 1>{n}; };
        pace.passed(1, rings, told(0), true, at(0));
        pace.passed(1, rings, told(share / 2), true, at(10));
        CHECK(!pace.interval() && pace.due(at(10)));   // no window closed: at every turn
        pace.passed(1, rings, told(share), true, at(20));
        CHECK(pace.interval() == at(20));   // a share in 20 ms
        CHECK(!pace.due(at(39)) && pace.due(at(40)));
        pace.passed(1, rings, told(2 * share), true, at(120));   // a share in 100 ms: slower
        CHECK(pace.interval() == at(80));   // half the ring at the fastest rate: 2048 B in 80 ms
        pace.passed(1, rings, told(3 * share), false, at(200));   // bytes left in the ring
        CHECK(pace.due(at(200)));
        // two shares in 81 ms: faster again
        pace.passed(1, rings, told(4 * share), true, at(201));
        CHECK(pace.interval() == ProbeTime{microseconds{40'500}});
        CHECK(!pace.due(at(241)) && pace.due(at(242)));
        pace.passed(2, rings, told(10), true, at(282));   // a new session: measured anew
        CHECK(!pace.interval() && pace.due(at(282)));
        pace.passed(2, rings, told(10 + share), true, at(292));
        CHECK(pace.interval().has_value() && !pace.due(at(293)));
        pace.reset();
        CHECK(!pace.interval() && pace.due(at(293)));
        // a share in 5 s (a heartbeat): the wait is longestWait, not 5 s
        pace.passed(3, rings, told(0), true, at(300));
        pace.passed(3, rings, told(share), true, at(5300));
        CHECK(pace.interval() == AwayPace::longestWait);
        CHECK(!pace.due(at(5399)) && pace.due(at(5400)));
    }

    // 229's rate: 2000 lines of 12 bytes a second
    constexpr microseconds fast{500};
    constexpr auto         half = Firmware::firstSize / 2;

    test(
      "away at a steady rate: the passes wait for a share of the ring - the frames carry about a "
      "share, the target's ring is never more than half full, every byte comes once");
    {
        Away          a;
        std::uint32_t most{};
        CHECK(a.steady(fast, milliseconds{2000}, most));
        CHECK(most <= half);
        auto const again = a.back();
        CHECK(again.has_value());
        if(again) {
            auto const    blocks = a.drain(*again);
            std::uint32_t frames{};
            std::uint32_t small{};
            for(auto const& block : blocks) {
                if(auto const* const data = std::get_if<W::RttData>(&block.body)) {
                    ++frames;
                    if(data->data.size() < AwayPace::shareOf(Firmware::firstSize) / 2) {
                        small += static_cast<std::uint32_t>(data->data.size());
                    }
                }
            }
            CHECK(counting(Bench::bytesOf(blocks, 0), 0, a.logged));
            // at the pace of a client that is there a frame for every line or two; here the bytes in frames of less
            // than half a share are the first window's (a share, read at that pace) and a pass's tail now and then
            CHECK(frames != 0 && frames < a.logged / AwayPace::shareOf(Firmware::firstSize) * 2);
            CHECK(small <= 2 * AwayPace::shareOf(Firmware::firstSize));
        }
    }

    test(
      "away, the target slows down to an eighth and then logs at its fastest again: a wait fills "
      "at most half its ring (the fastest rate seen bounds it)");
    {
        Away          a;
        std::uint32_t most{};
        CHECK(a.steady(fast, milliseconds{500}, most));
        CHECK(a.steady(8 * fast, milliseconds{1500}, most));
        most = 0;
        CHECK(a.steady(fast, milliseconds{1000}, most));
        // the pass comes at the first turn behind its time: a line at most behind it - and the window the fastest rate
        // was measured in may have ended just in front of a line: another
        CHECK(most <= half + 24);
    }

    test(
      "a client that connects while the pump waits between two passes for clients away: its "
      "passes come at once");
    {
        Away          a;
        std::uint32_t most{};
        CHECK(a.steady(fast, milliseconds{500}, most));
        // right behind a pass: what is logged now waits for the next one
        for(unsigned i = 0; i != 1000 && a.b.firmware.filled(0) != 0; ++i) {
            a.b.platform.wait(microseconds{50});
            static_cast<void>(a.b.service.work());
        }
        CHECK(a.b.firmware.log(0, static_cast<std::uint8_t>(a.logged), 12));
        a.logged += 12;
        static_cast<void>(a.b.service.work());
        CHECK_EQ(a.b.firmware.filled(0), 12U);   // waited
        auto const there = a.b.client("t");
        CHECK(a.b.openRtt(there, false) != nullptr);
        CHECK(a.b.firmware.log(0, static_cast<std::uint8_t>(a.logged), 12));
        a.logged += 12;
        static_cast<void>(a.b.service.work());
        CHECK_EQ(a.b.firmware.filled(0), 0U);   // read at once
    }

    test(
      "while the pump waits between two passes for clients away it still looks for a reset the "
      "firmware announces, every announcedLookEvery");
    {
        Away a;
        a.b.firmware.armedByAPrinter();
        std::uint32_t most{};
        CHECK(a.steady(fast, milliseconds{500}, most));
        for(unsigned i = 0; i != 1000 && a.b.firmware.filled(0) != 0; ++i) {
            a.b.platform.wait(microseconds{50});
            static_cast<void>(a.b.service.work());
        }
        a.b.firmware.announce(1);
        for(unsigned i = 0; i != 12; ++i) {
            a.b.platform.wait(milliseconds{1});
            static_cast<void>(a.b.service.work());
        }
        CHECK_EQ(a.b.firmware.ack(), 1U);
    }

    test("the client that was away back on its place: its passes come at once too");
    {
        Away          a;
        std::uint32_t most{};
        CHECK(a.steady(fast, milliseconds{500}, most));
        for(unsigned i = 0; i != 1000 && a.b.firmware.filled(0) != 0; ++i) {
            a.b.platform.wait(microseconds{50});
            static_cast<void>(a.b.service.work());
        }
        CHECK(a.b.firmware.log(0, static_cast<std::uint8_t>(a.logged), 12));
        a.logged += 12;
        static_cast<void>(a.b.service.work());
        CHECK_EQ(a.b.firmware.filled(0), 12U);
        CHECK(a.back().has_value());
        static_cast<void>(a.b.service.work());
        CHECK_EQ(a.b.firmware.filled(0), 0U);
    }

    // a heartbeat: a 12-byte line every 100 ms, a share in ~4.3 s
    constexpr microseconds heartbeat{100'000};

    test(
      "away, the target idles at a heartbeat and then bursts (three rings' worth in 600 ms): no "
      "wait is longer than longestWait, nothing is lost");
    {
        Away          a;
        std::uint32_t most{};
        CHECK(a.steady(heartbeat, milliseconds{6000}, most));
        // the window closed at the heartbeat's rate: share / rate would be ~4.3 s
        bool lost{};
        for(unsigned chunk = 0; chunk != 12; ++chunk) {
            lost = lost || !a.b.firmware.log(0, static_cast<std::uint8_t>(a.logged), 1000);
            a.logged += 1000;
            for(unsigned in = 0; in != 1000; ++in) {
                a.b.platform.wait(microseconds{50});
                static_cast<void>(a.b.service.work());
            }
        }
        CHECK(!lost);
        auto const again = a.back();
        CHECK(again.has_value());
        if(again) { CHECK(counting(Bench::bytesOf(a.drain(*again), 0), 0, a.logged)); }
    }

    test(
      "a reset announced while the pump waits for a heartbeat's share: the new boot's first lines "
      "are read as soon as the pause is over, not at the old session's next pass");
    {
        Away a;
        a.b.firmware.armedByAPrinter();
        std::uint32_t most{};
        CHECK(a.steady(heartbeat, milliseconds{6000}, most));
        a.b.firmware.announce(1);
        for(unsigned i = 0; i != 12 && a.b.firmware.ack() == 0; ++i) {
            a.b.platform.wait(milliseconds{1});
            static_cast<void>(a.b.service.work());
        }
        CHECK_EQ(a.b.firmware.ack(), 1U);
        a.b.firmware.boot();
        CHECK(a.b.firmware.log(0, 0, 40));
        // the pause (1.5 s), then the restart's look and its first pass
        a.b.platform.wait(milliseconds{1500});
        for(unsigned i = 0; i != 40; ++i) {
            a.b.platform.wait(milliseconds{1});
            static_cast<void>(a.b.service.work());
        }
        CHECK_EQ(a.b.firmware.readOffset(0), 40U);
    }

    test(
      "away, then a client there while the target becomes 16 times as fast, gone again: the pace "
      "is measured anew from the client's going - the target's ring never more than half full");
    {
        Away          a;
        std::uint32_t most{};
        CHECK(a.steady(16 * fast, milliseconds{3000}, most));
        auto const there = a.b.client("t");
        CHECK(a.b.openRtt(there, false) != nullptr);
        CHECK(a.steady(fast, milliseconds{20}, most));
        CHECK(a.b.reply<W::RttClosed>(there, W::RttClose{}) != nullptr);
        a.b.service.close(there);
        most = 0;
        CHECK(a.steady(fast, milliseconds{500}, most));
        CHECK(most <= half + 12);
    }

    test(
      "away slow, a client there for a while, gone the moment the target becomes 16 times as "
      "fast: the window does not reach back over the client's time (its slow average would set "
      "the wait) - the target's ring never more than half full");
    {
        Away          a;
        std::uint32_t most{};
        CHECK(a.steady(16 * fast, milliseconds{3000}, most));
        auto const there = a.b.client("t");
        CHECK(a.b.openRtt(there, false) != nullptr);
        CHECK(a.steady(16 * fast, milliseconds{3000}, most));
        CHECK(a.b.reply<W::RttClosed>(there, W::RttClose{}) != nullptr);
        a.b.service.close(there);
        most = 0;
        CHECK(a.steady(fast, milliseconds{500}, most));
        CHECK(most <= half + 12);
    }
}

void announcedWhileAway() {
    test(
      "a reset the firmware announces while its printer is away: the probe answers it as the "
      "printer would, stays off the target for the pause, then reads the next boot for it");
    {
        Away a;
        a.b.firmware.armedByAPrinter();
        CHECK(a.log(300));
        auto const releases = a.b.platform.releases;
        a.b.firmware.announce(1);
        a.b.platform.wait(Service<SimPlatform>::announcedLookEvery);
        CHECK(a.b.service.work());
        CHECK_EQ(a.b.firmware.ack(), 1U);   // answered
        CHECK_EQ(a.b.platform.ram.readByte(Firmware::block).value_or(1),
                 0);                                     // the old block's id gone
        CHECK_EQ(a.b.platform.releases, releases + 1);   // and the target let go
        // the firmware resets; nothing touches the target for the pause
        a.b.firmware.boot();
        CHECK(a.b.firmware.log(0, 0, 40));
        auto const transfers = a.b.platform.target.transfers;
        for(unsigned i = 0; i != 14; ++i) {
            a.b.platform.wait(std::chrono::milliseconds{100});
            CHECK(!a.b.service.work());
        }
        CHECK_EQ(a.b.platform.target.transfers, transfers);
        {   // a client that comes back in the pause is turned away (busy): it opens again
            auto const early = a.b.client("e");
            auto       open  = Bench::open();
            open.resume      = RttResume{.token = a.token, .last = std::nullopt};
            CHECK(a.b.refusal(early, open) == Failure::busy);
            a.b.service.close(early);
        }
        a.b.platform.wait(std::chrono::milliseconds{150});
        a.b.pump();
        CHECK_EQ(a.b.firmware.readOffset(0), 40U);   // the next boot read
        CHECK_EQ(a.b.firmware.armed(), 0U);   // not listened at yet: the one turned away first
        a.b.platform.wait(Service<SimPlatform>::turnedAwayGrace);
        a.b.pump();
        CHECK_EQ(a.b.firmware.armed(), AnnouncedReset::hostArmed);   // it did not come back
        W::RttOpened const* opened{};
        auto const          again = a.back(&opened);
        CHECK(again && opened != nullptr && opened->resumed && opened->session == 2);
        if(again) {
            auto const blocks = a.drain(*again);
            auto const parts  = Bench::sessions(blocks);
            CHECK(parts.size() == 2 && Bench::count(parts[0], RttChange::reinit) == 1);
            if(parts.size() == 2) {
                CHECK(counting(Bench::bytesOf(parts[0], 0), 0, 300));
                CHECK(counting(Bench::bytesOf(parts[1], 0), 0, 40));
            }
        }
    }

    test(
      "resets announced one behind the other while the printer is away (test_examples 80's tour): "
      "the probe answers every one, arms every new boot and reads it");
    {
        Away a;
        a.b.firmware.armedByAPrinter();
        CHECK(a.log(100));
        std::uint32_t request{1};
        for(unsigned boot = 0; boot != 4; ++boot, ++request) {
            a.b.firmware.announce(request);
            for(unsigned i = 0; i != 20 && a.b.firmware.ack() != request; ++i) {
                a.b.platform.wait(std::chrono::milliseconds{1});
                static_cast<void>(a.b.service.work());
            }
            CHECK_EQ(a.b.firmware.ack(), request);
            a.b.firmware.boot();
            // the boot waits until somebody arms its block (AnnouncedReset::waitForPrinter), then logs
            unsigned waited{};
            while(a.b.firmware.armed() != AnnouncedReset::hostArmed && waited != 3000) {
                a.b.platform.wait(std::chrono::milliseconds{1});
                static_cast<void>(a.b.service.work());
                ++waited;
            }
            CHECK(waited >= 1400 && waited < 1700);
            CHECK(a.b.firmware.log(0, 0, 200));
            CHECK(a.b.firmware.log(1, 0, 50));
            for(unsigned i = 0; i != 50; ++i) {
                a.b.platform.wait(std::chrono::milliseconds{1});
                static_cast<void>(a.b.service.work());
            }
            CHECK_EQ(a.b.firmware.readOffset(0), 200U);
            CHECK_EQ(a.b.firmware.readOffset(1), 50U);
        }
    }

    test(
      "a firmware that asks for its next reset as soon as somebody listens (test_examples 80's "
      "tour), its printer back and asking once a second: let in at the first pause's end it asks "
      "behind, whatever the phase - the probe does not answer the next reset in its stead first");
    for(unsigned phase = 50; phase < 1500; phase += 100) {
        Away a;
        a.b.firmware.armedByAPrinter();
        CHECK(a.log(100));
        std::uint32_t request{};
        bool          asked{};
        unsigned      tries{};
        bool          in{};
        for(unsigned ms = 0; ms != 60'000U && !in; ++ms) {
            if(!asked && a.b.firmware.armed() == AnnouncedReset::hostArmed) {
                a.b.firmware.announce(++request);
                asked = true;
            }
            a.b.platform.wait(std::chrono::milliseconds{1});
            static_cast<void>(a.b.service.work());
            if(asked && a.b.firmware.ack() == request) {
                a.b.firmware.boot();
                CHECK(a.b.firmware.log(0, 0, 40));   // its banner
                asked = false;
            }
            if(ms < phase || (ms - phase) % 1008U != 0) { continue; }
            ++tries;
            auto const again = a.b.client("a");
            auto       open  = Bench::open();
            open.resume      = RttResume{.token = a.token, .last = std::nullopt};
            in               = !a.b.refusal(again, open).has_value();
            if(!in) { a.b.service.close(again); }
        }
        CHECK(in);
        CHECK(tries <= 3U);   // two of them in the pause
    }

    test("the pause the firmware asks for: 3 s, not the printer's 1.5 s");
    {
        Away a;
        CHECK(a.log(100));
        a.b.firmware.announce((30U << 16U) | 1U);
        a.b.platform.wait(Service<SimPlatform>::announcedLookEvery);
        CHECK(a.b.service.work());
        a.b.firmware.boot();
        a.b.platform.wait(std::chrono::milliseconds{2900});
        auto const transfers = a.b.platform.target.transfers;
        CHECK(!a.b.service.work());
        CHECK_EQ(a.b.platform.target.transfers, transfers);
        a.b.platform.wait(std::chrono::milliseconds{150});
        a.b.pump();
        CHECK(a.b.platform.target.transfers > transfers);
    }

    test(
      "a printer that is there with RTT open answers the firmware itself: the probe does not, "
      "nor does it stay off");
    {
        Away       a;
        auto const there = a.b.client("t");
        CHECK(a.b.openRtt(there) != nullptr);
        a.b.firmware.announce(1);
        a.b.platform.wait(Service<SimPlatform>::announcedLookEvery);
        CHECK(a.log(100));
        a.b.platform.wait(Service<SimPlatform>::announcedLookEvery);
        a.b.pump();
        CHECK_EQ(a.b.firmware.ack(), 0U);
    }

    test(
      "the reading for one away ends (the stream ring full): the block it listened at is disarmed, "
      "a later reset of the firmware does not wait for an answer that does not come");
    {
        Away a;
        a.b.firmware.armedByAPrinter();
        while(a.log(1000)) {}
        CHECK(!a.b.service.work());
        CHECK_EQ(a.b.firmware.armed(), 0U);
    }

    test("a client that closed RTT first: the probe does not listen for it (it stays off)");
    {
        Away a{true};
        a.b.firmware.armedByAPrinter();
        a.b.firmware.announce(1);
        a.b.platform.wait(Service<SimPlatform>::announcedLookEvery);
        CHECK(!a.b.service.work());
        CHECK_EQ(a.b.firmware.ack(), 0U);
        CHECK_EQ(a.b.firmware.armed(), AnnouncedReset::hostArmed);
    }
}

// A printer that answers a reset its firmware announced, as RttReaderImpl::pollAnnouncedReset does it: RTT closed for
// the pause it keeps (RttClose::resetPause), the control block's id cleared, the ack - then it is killed inside that
// pause (or lives on, `kill` false).
struct InPause {
    Bench         b;
    std::uint8_t  slot{b.client("a")};
    std::uint64_t token{};

    /// The pause a printer keeps for `request` (AnnouncedReset::Block::pause).
    static Millis pauseOf(std::uint32_t request) {
        return std::chrono::duration_cast<Millis>(
          AnnouncedReset::Block{.magic   = AnnouncedReset::magicValue,
                                .armed   = AnnouncedReset::hostArmed,
                                .request = request,
                                .ack     = 0}
            .pause());
    }

    explicit InPause(std::uint32_t request = 1,
                     bool          kill    = true) {
        auto const* const opened = b.openRtt(slot);
        token                    = opened != nullptr ? opened->token : 0U;
        CHECK(token != 0);
        b.firmware.armedByAPrinter();
        CHECK(b.firmware.log(0, 0, 300));
        b.pump();
        b.firmware.announce(request);
        static_cast<void>(b.blocks(slot));
        CHECK(b.reply<W::RttClosed>(slot, W::RttClose{.resetPause = pauseOf(request), .place = 0})
              != nullptr);
        static_cast<void>(b.blocks(slot));   // the close mark with the printer
        b.platform.ram.setWord(Firmware::block, 0);
        b.platform.ram.setWord(Firmware::announced + 12, request);
        if(kill) { b.service.close(slot); }
    }

    /// The firmware resets and logs its next boot (it waits for nobody: the probe's look is what is tested).
    void boot(std::uint32_t bytes = 40) {
        b.firmware.boot();
        CHECK(b.firmware.log(0, 0, bytes));
    }

    std::optional<std::uint8_t> back(W::RttOpened const** opened = nullptr) {
        auto const again         = b.client("a");
        auto       open          = Bench::open();
        open.resume              = RttResume{.token = token, .last = std::nullopt};
        auto const* const answer = b.reply<W::RttOpened>(again, open);
        if(opened != nullptr) { *opened = answer; }
        return answer != nullptr ? std::optional{again} : std::nullopt;
    }

    /// The printer alive on a connection of its own (no target attached, as uc_log's closePlace makes it) closes its
    /// place for good: it stopped in the pause, or flashes or resets the target first. The answer's mark (0).
    std::optional<std::uint32_t> closedForGood() {
        auto const slot2 = b.service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{"a"}};
        CHECK(b.reply<W::Welcome>(slot2, hello) != nullptr);
        auto const* const closed
          = b.reply<W::RttClosed>(slot2, W::RttClose{.resetPause = {}, .place = token});
        b.service.close(slot2);
        return closed != nullptr ? std::optional{closed->mark} : std::nullopt;
    }
};

void readAfterPause() {
    using std::chrono::milliseconds;
    constexpr auto grace = Service<SimPlatform>::resetReturnGrace;

    test(
      "a printer killed inside the pause of a reset it closed RTT for: nobody touches the target "
      "for the pause; from its end the probe reads the next boot for the place - the boot's block "
      "armed and its resets answered once the grace to come back is over too");
    {
        InPause    p;
        auto const releases = p.b.platform.releases;
        CHECK_EQ(releases, 1U);   // the target let go with the client
        p.boot();
        auto const transfers = p.b.platform.target.transfers;
        for(unsigned i = 0; i != 14; ++i) {
            p.b.platform.wait(milliseconds{100});
            CHECK(!p.b.service.work());
        }
        CHECK_EQ(p.b.platform.target.transfers, transfers);   // nothing touched in the pause
        p.b.platform.wait(milliseconds{150});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 40U);   // the next boot read from the pause's end
        CHECK_EQ(p.b.firmware.armed(), 0U);          // its block left to the printer in the grace
        p.b.platform.wait(grace);
        p.b.pump();
        CHECK_EQ(p.b.firmware.armed(), AnnouncedReset::hostArmed);   // then armed by the probe
        // a later reset of that boot is answered by the probe (the away reading's own path)
        p.b.firmware.announce(2);
        p.b.platform.wait(Service<SimPlatform>::announcedLookEvery);
        p.b.pump();
        CHECK_EQ(p.b.firmware.ack(), 2U);
        p.b.firmware.boot();
        CHECK(p.b.firmware.log(0, 40, 20));
        p.b.platform.wait(milliseconds{1600});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 20U);
        W::RttOpened const* opened{};
        auto const          again = p.back(&opened);
        CHECK(again && opened != nullptr && opened->resumed);
        if(again) {
            auto const blocks = p.b.blocks(*again);
            auto const parts  = Bench::sessions(blocks);
            CHECK_EQ(parts.size(),
                     3U);   // in front of the first session told: nothing (the close took it)
            if(parts.size() == 3) {
                CHECK(Bench::bytesOf(parts[0], 0).empty());
                CHECK(counting(Bench::bytesOf(parts[1], 0), 0, 40)
                      && Bench::count(parts[1], RttChange::reinit) == 1);
                CHECK(counting(Bench::bytesOf(parts[2], 0), 40, 20));
            }
        }
    }

    test(
      "a boot behind the reset that resets again by itself inside the grace (its block armed by "
      "nobody: unannounced): its lines were read from the pause's end, not lost with it");
    {
        InPause p;
        p.boot(40);
        p.b.platform.wait(milliseconds{1550});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 40U);
        p.b.firmware.boot();   // the firmware did not wait: nobody listened
        CHECK(p.b.firmware.log(0, 0, 30));
        p.b.platform.wait(milliseconds{50});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 30U);   // the probe began the next session itself
        auto const again = p.back();
        CHECK(again.has_value());
        if(again) {
            auto const parts = Bench::sessions(p.b.blocks(*again));
            CHECK_EQ(parts.size(), 3U);
            if(parts.size() == 3) {
                CHECK(counting(Bench::bytesOf(parts[1], 0), 0, 40));
                CHECK(counting(Bench::bytesOf(parts[2], 0), 0, 30));
            }
        }
    }

    test(
      "a reset announced in the grace (the printer's to answer: it comes back on its place) is not "
      "answered by the probe - nor is the target let go for it");
    {
        InPause p;
        p.boot();
        p.b.platform.wait(milliseconds{1550});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 40U);
        auto const releases = p.b.platform.releases;
        p.b.firmware.announce(2);
        for(unsigned i = 0; i != 5; ++i) {
            p.b.platform.wait(Service<SimPlatform>::announcedLookEvery);
            static_cast<void>(p.b.service.work());
        }
        CHECK(p.b.firmware.ack() != 2U);
        CHECK_EQ(p.b.platform.releases, releases);
        CHECK(p.back().has_value());   // not refused: the probe stays off nothing
    }

    test(
      "the printer's own return: its connection goes for the pause, it is back on its place right "
      "after - the probe may have read for it from the pause's end, but the new boot's block is "
      "left to it, and so are its resets (test_examples 80's control tour)");
    for(auto const late : {milliseconds{0}, milliseconds{900}}) {
        InPause p;
        p.boot();
        p.b.platform.wait(milliseconds{1500} + late);
        p.b.pump();
        CHECK_EQ(p.b.firmware.armed(), 0U);
        W::RttOpened const* opened{};
        auto const          again = p.back(&opened);   // not refused: the probe answered nothing
        CHECK(again && opened != nullptr && opened->resumed);
        CHECK_EQ(p.b.firmware.armed(), 0U);   // the printer arms it (its own write), not the probe
        p.b.firmware.armedByAPrinter();
        p.b.platform.wait(grace);
        p.b.pump();
        p.b.firmware.announce(2);
        p.b.platform.wait(Service<SimPlatform>::announcedLookEvery);
        p.b.pump();
        CHECK_EQ(p.b.firmware.ack(), 0U);   // the printer that is there answers, not the probe
        if(again) { CHECK(counting(Bench::bytesOf(p.b.blocks(*again), 0), 0, 40)); }
    }

    test(
      "the pause the firmware asked for (3 s) is kept before the probe reads, the grace before it "
      "arms");
    {
        InPause p{(30U << 16U) | 1U};
        p.boot();
        p.b.platform.wait(milliseconds{2900});
        CHECK(!p.b.service.work());
        CHECK_EQ(p.b.firmware.readOffset(0), 0U);
        p.b.platform.wait(milliseconds{150});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 40U);
        CHECK_EQ(p.b.firmware.armed(), 0U);
        p.b.platform.wait(grace);
        p.b.pump();
        CHECK_EQ(p.b.firmware.armed(), AnnouncedReset::hostArmed);
    }

    test(
      "killed after the pause ended (before it opened RTT again): read for at once, listened for "
      "once the grace from the pause's end is over");
    {
        InPause p{1, false};
        p.boot();
        p.b.platform.wait(milliseconds{1600});
        p.b.service.close(p.slot);
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 40U);
        CHECK_EQ(p.b.firmware.armed(), 0U);
        p.b.platform.wait(grace);
        p.b.pump();
        CHECK_EQ(p.b.firmware.armed(), AnnouncedReset::hostArmed);
    }

    test(
      "a client that closed RTT for good (no pause asked: its stop, a flashing) and then went: not "
      "read for, after any pause - also while the firmware's reset is pending (a stop the printer "
      "saw before the announcement)");
    {
        Away a{true};
        a.b.firmware.boot();
        CHECK(a.b.firmware.log(0, 0, 40));
        a.b.platform.wait(std::chrono::milliseconds{1500} + grace + std::chrono::milliseconds{500});
        CHECK(!a.b.service.work());
        CHECK_EQ(a.b.firmware.readOffset(0), 0U);
    }
    {
        Bench      b;
        auto const slot = b.client("a");
        CHECK(b.openRtt(slot) != nullptr);
        b.firmware.armedByAPrinter();
        b.firmware.announce(1);   // pending: the printer stops before it answers
        CHECK(b.reply<W::RttClosed>(slot, W::RttClose{}) != nullptr);
        b.service.close(slot);
        b.firmware.boot();
        CHECK(b.firmware.log(0, 0, 40));
        b.platform.wait(std::chrono::milliseconds{1500} + grace + std::chrono::milliseconds{500});
        CHECK(!b.service.work());
        CHECK_EQ(b.firmware.readOffset(0), 0U);
    }

    test(
      "a printer stopped in the pause closes its place for good from a connection of its own "
      "(RttClose::place, nothing of the target): not read for after the pause, nor listened for - "
      "and the place is still kept for it");
    {
        InPause p;
        p.boot();
        auto const transfers = p.b.platform.target.transfers;
        CHECK(p.closedForGood() == std::optional<std::uint32_t>{0U});
        CHECK_EQ(p.b.platform.target.transfers, transfers);
        p.b.platform.wait(milliseconds{1500} + grace + milliseconds{500});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 0U);
        CHECK_EQ(p.b.firmware.armed(), 0U);
        W::RttOpened const* opened{};
        auto const          again = p.back(&opened);
        CHECK(again && opened != nullptr && opened->resumed);
    }

    test(
      "closed for good in the grace, the probe reading for it already (its printer flashes or "
      "resets the target next): the reading ends; after the grace the block the probe armed is "
      "disarmed");
    {
        InPause p;
        p.boot();
        p.b.platform.wait(milliseconds{1550});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 40U);
        CHECK(p.closedForGood().has_value());
        CHECK(p.b.firmware.log(0, 40, 30));
        p.b.platform.wait(milliseconds{2000});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 40U);
        CHECK_EQ(p.b.firmware.armed(), 0U);
    }
    {
        InPause p;
        p.boot();
        p.b.platform.wait(milliseconds{1500} + grace + milliseconds{50});
        p.b.pump();
        CHECK_EQ(p.b.firmware.armed(), AnnouncedReset::hostArmed);
        CHECK(p.closedForGood().has_value());
        CHECK_EQ(p.b.firmware.armed(), 0U);
        CHECK(p.b.firmware.log(0, 40, 30));
        p.b.platform.wait(milliseconds{2000});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 40U);
    }

    test(
      "back on its place within the grace, then closed for its stop and gone: not read for (what "
      "the reset's close set is spent by the return)");
    {
        InPause p;
        p.boot();
        p.b.platform.wait(std::chrono::milliseconds{1600});
        auto const again = p.back();
        CHECK(again.has_value());
        if(again) {
            p.b.pump();
            static_cast<void>(p.b.blocks(*again));
            CHECK(p.b.reply<W::RttClosed>(*again, W::RttClose{}) != nullptr);
            p.b.service.close(*again);
            CHECK(p.b.firmware.log(0, 40, 30));
            p.b.platform.wait(std::chrono::milliseconds{3000});
            p.b.pump();
            CHECK_EQ(p.b.firmware.readOffset(0), 40U);   // left where its close read it
        }
    }

    test(
      "back on its place after a reset's pause, then closed for its stop and gone: the reset it "
      "closed for before does not make it read for");
    {
        InPause p{1, false};
        p.boot();
        p.b.platform.wait(std::chrono::milliseconds{1600});
        p.b.service.close(p.slot);
        p.b.platform.wait(grace);
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 40U);
        auto const again = p.back();
        CHECK(again.has_value());
        if(again) {
            static_cast<void>(p.b.blocks(*again));
            CHECK(p.b.reply<W::RttClosed>(*again, W::RttClose{}) != nullptr);
            p.b.service.close(*again);
            CHECK(p.b.firmware.log(0, 40, 30));
            p.b.platform.wait(std::chrono::milliseconds{2000});
            p.b.pump();
            CHECK_EQ(p.b.firmware.readOffset(0), 40U);   // left where its close read it
        }
    }

    test(
      "another client is there with RTT open: the boot ends the pump's session for both; the place "
      "killed in the pause is read for after the pause as any other - the probe begins the "
      "session");
    {
        Bench      b;
        auto const there = b.client("t");
        CHECK(b.openRtt(there) != nullptr);
        auto const        slot   = b.client("a");
        auto const* const opened = b.openRtt(slot);
        auto const        token  = opened != nullptr ? opened->token : 0U;
        b.firmware.announce(1);
        CHECK(b.reply<W::RttClosed>(slot, W::RttClose{.resetPause = Millis{1500}, .place = 0})
              != nullptr);
        b.service.close(slot);
        b.firmware.boot();
        CHECK(b.firmware.log(0, 0, 40));
        b.platform.wait(std::chrono::milliseconds{20});
        b.pump();
        CHECK_EQ(b.firmware.readOffset(0), 0U);   // nobody began the next session yet
        b.platform.wait(std::chrono::milliseconds{1500});
        b.pump();
        CHECK_EQ(b.firmware.readOffset(0), 40U);
        auto const again = b.client("a");
        auto       open  = Bench::open();
        open.resume      = RttResume{.token = token, .last = std::nullopt};
        CHECK(b.reply<W::RttOpened>(again, open) != nullptr);
    }

    test(
      "the same, no boot, the place read for after the pause, and the session that runs then ends "
      "with offsets outside a ring: not a boot's end - no session begun again, nothing read");
    {
        Bench      b;
        auto const there = b.client("t");
        CHECK(b.openRtt(there) != nullptr);
        auto const slot = b.client("a");
        CHECK(b.openRtt(slot) != nullptr);
        b.firmware.announce(1);
        CHECK(b.reply<W::RttClosed>(slot, W::RttClose{.resetPause = Millis{1500}, .place = 0})
              != nullptr);
        b.service.close(slot);
        b.platform.wait(std::chrono::milliseconds{1500} + grace);
        b.pump();   // read for now, beside the client that is there
        b.platform.ram.setWord(Firmware::block + Block::descriptorAt(1) + Block::readOffsetField,
                               5000);
        b.pump();
        CHECK(Bench::count(b.blocks(there), RttChange::offsetsOutOfRange) == 1);
        auto const transfers = b.platform.target.transfers;
        for(unsigned i = 0; i != 10; ++i) {
            b.platform.wait(std::chrono::milliseconds{20});
            static_cast<void>(b.service.work());
        }
        CHECK_EQ(b.platform.target.transfers, transfers);
        CHECK(b.blocks(there).empty());
    }

    test(
      "the words behind the RTT epoch go with a session's beginning (RttSession::boots, "
      "RttOpened::boots): which boot its bytes are, also where they are handed out late");
    {
        Away                a;
        std::uint32_t const before = 0x0007'0000U;   // a count the boot below did not move yet
        a.b.platform.ram.setWord(Firmware::epoch + 4, before);
        a.b.platform.ram.setWord(Firmware::epoch + 8, ~before);
        a.b.firmware.boot();                         // the epoch 2 now
        std::uint32_t const logged = 0x0008'0002U;   // its first record counted it
        a.b.platform.ram.setWord(Firmware::epoch + 4, logged);
        a.b.platform.ram.setWord(Firmware::epoch + 8, ~logged);
        // the build id as the boot leaves it (uc_log/detail/BuildId.hpp): each word XOR the epoch
        a.b.platform.ram.setWord(Firmware::epoch + 12, 0x5566'7788U ^ 2U);
        a.b.platform.ram.setWord(Firmware::epoch + 16, 0x1122'3344U ^ 2U);
        BootWords const words{.logged = logged, .check = ~logged, .build = 0x1122'3344'5566'7788U};
        CHECK(a.b.firmware.log(0, 0, 10));
        a.b.platform.wait(std::chrono::milliseconds{20});
        a.b.pump();   // the boot ends the session, the probe begins the next for the place
        W::RttOpened const* opened{};
        auto const          again = a.back(&opened);
        CHECK(again && opened != nullptr && opened->boots == words);
        std::optional<BootWords> told{};
        if(again) {
            for(auto const& block : a.b.blocks(*again)) {
                if(auto const* const s = std::get_if<W::RttSession>(&block.body)) {
                    told = s->boots;
                }
            }
        }
        CHECK(told == words);
    }
}

// A session the probe only keeps for a place away has no passes: the place was read for (the probe's own session
// behind the pause of a reset its printer closed RTT for), then closed for good by that printer from another
// connection - it is back to reset or flash the target itself. What ends the session is then the probe's own reset.
void keptSessionAtAReset() {
    using std::chrono::milliseconds;
    constexpr W::Reset reset{.kind         = ResetKind::system,
                             .haltAtVector = false,
                             .low          = Millis{0},
                             .before       = {}};
    // the probe read the boot behind the announced reset for the place (40 bytes), then the place was closed for good
    auto const held = [](InPause& p) {
        p.boot();
        p.b.platform.wait(milliseconds{1550});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 40U);
        CHECK(p.closedForGood().has_value());
        CHECK(p.b.firmware.log(0, 40, 30));   // the boot's last words: no pass reads them
        p.b.platform.wait(milliseconds{100});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 40U);
    };

    test(
      "the printer's reset under a session only kept for its place: the boot's last words are read "
      "into it, and it ends there as by a boot - back on its place, the printer begins the session "
      "of the boot behind the reset and is handed that boot from its first byte (the kept session "
      "joined instead: its first pass met the boot, and nothing read the new one)");
    {
        InPause p;
        held(p);
        auto const printer = p.b.client("a");
        CHECK(p.b.reply<W::Done>(printer, reset) != nullptr);
        CHECK_EQ(p.b.firmware.readOffset(0), 70U);
        p.b.firmware.boot();
        CHECK(p.b.firmware.log(0, 0, 20));
        p.b.platform.wait(milliseconds{2000});
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0),
                 0U);   // nobody is read for: the next session is its client's
        auto open                = Bench::open();
        open.resume              = RttResume{.token = p.token, .last = std::nullopt};
        auto const* const opened = p.b.reply<W::RttOpened>(printer, open);
        CHECK(opened != nullptr && opened->resumed);
        p.b.pump();
        CHECK_EQ(p.b.firmware.readOffset(0), 20U);
        auto const parts = Bench::sessions(p.b.blocks(printer));
        CHECK_EQ(parts.size(), 3U);
        if(parts.size() == 3) {
            CHECK(counting(Bench::bytesOf(parts[1], 0), 0, 70)
                  && Bench::count(parts[1], RttChange::reinit) == 1);
            CHECK(counting(Bench::bytesOf(parts[2], 0), 0, 20)
                  && Bench::count(parts[2], RttChange::reinit) == 0);
        }
    }

    test(
      "a reset of core 1 only (SYSRESETREQ resets the core it is asked of): the boot that logs "
      "runs on, the kept session with it - back, its client goes on in it");
    {
        InPause p;
        held(p);
        auto const other = p.b.client("b", 1);
        CHECK(p.b.reply<W::Done>(other, reset) != nullptr);
        CHECK(p.b.firmware.log(0, 70, 10));
        W::RttOpened const* opened{};
        auto const          again = p.back(&opened);
        CHECK(again && opened != nullptr && opened->resumed);
        p.b.pump();
        if(again) {
            auto const parts = Bench::sessions(p.b.blocks(*again));
            CHECK_EQ(parts.size(), 2U);
            if(parts.size() == 2) {
                CHECK(counting(Bench::bytesOf(parts[1], 0), 0, 80)
                      && Bench::count(parts[1], RttChange::reinit) == 0);
            }
        }
    }

    test(
      "a reset by the line resets the whole chip, whichever core its client attached: the kept "
      "session ends");
    {
        InPause p;
        held(p);
        auto const other = p.b.client("b", 1);
        CHECK(p.b.reply<W::Done>(other,
                                 W::Reset{.kind         = ResetKind::line,
                                          .haltAtVector = false,
                                          .low          = Millis{10},
                                          .before       = {}})
              != nullptr);
        p.b.firmware.boot();
        CHECK(p.b.firmware.log(0, 0, 20));
        W::RttOpened const* opened{};
        auto const          again = p.back(&opened);
        CHECK(again && opened != nullptr && opened->resumed);
        p.b.pump();
        if(again) {
            auto const parts = Bench::sessions(p.b.blocks(*again));
            CHECK_EQ(parts.size(), 3U);
            if(parts.size() == 3) {
                CHECK(Bench::count(parts[1], RttChange::reinit) == 1);
                CHECK(counting(Bench::bytesOf(parts[2], 0), 0, 20));
            }
        }
    }

    test("a reset the target does not answer: nothing booted, the kept session stays");
    {
        InPause p;
        held(p);
        auto const printer         = p.b.client("a");
        p.b.platform.target.absent = true;
        CHECK(p.b.refusal(printer, reset).has_value());
        p.b.platform.target.absent = false;
        W::RttOpened const* opened{};
        auto const          again = p.back(&opened);
        CHECK(again && opened != nullptr && opened->resumed);
        p.b.pumpBehindReset();
        if(again) {
            auto const parts = Bench::sessions(p.b.blocks(*again));
            CHECK_EQ(parts.size(), 2U);
            if(parts.size() == 2) {
                CHECK(counting(Bench::bytesOf(parts[1], 0), 0, 70)
                      && Bench::count(parts[1], RttChange::reinit) == 0);
            }
        }
    }

    test(
      "a session its client reads goes on across that client's reset: no end is told there - a "
      "pass meets the boot");
    {
        Bench      b;
        auto const s = b.client("a");
        CHECK(b.openRtt(s) != nullptr);
        CHECK(b.firmware.log(0, 0, 100));
        b.pump();
        CHECK(b.reply<W::Done>(s, reset) != nullptr);
        auto const before = b.blocks(s);
        CHECK(counting(Bench::bytesOf(before, 0), 0, 100)
              && Bench::count(before, RttChange::reinit) == 0);
        b.firmware.boot();
        CHECK(b.firmware.log(0, 0, 20));
        b.pumpBehindReset();
        CHECK_EQ(Bench::count(b.blocks(s), RttChange::reinit), 1U);
    }

    test(
      "a session that is read for (its client away, the place not closed) goes on across another "
      "client's reset: its pass meets the boot, and the probe begins the next one itself - one "
      "boot's end told, not two");
    {
        Away a;
        CHECK(a.log(100));
        auto const other = a.b.client("b");
        CHECK(a.b.reply<W::Done>(other, reset) != nullptr);
        a.b.platform.wait(Service<SimPlatform>::awayRestartEvery);
        a.b.pump();   // the firmware has not booted yet: nothing ended, nothing begun
        a.b.firmware.boot();
        CHECK(a.b.firmware.log(0, 0, 20));
        a.b.platform.wait(Service<SimPlatform>::awayRestartEvery);
        a.b.pump();
        a.b.platform.wait(Service<SimPlatform>::awayRestartEvery);
        a.b.pump();
        CHECK_EQ(a.b.firmware.readOffset(0), 20U);
        auto const again = a.back();
        CHECK(again.has_value());
        if(again) {
            auto const blocks = a.drain(*again);
            auto const parts  = Bench::sessions(blocks);
            CHECK_EQ(Bench::count(blocks, RttChange::reinit), 1U);
            CHECK_EQ(parts.size(), 2U);
            if(parts.size() == 2) {
                CHECK(counting(Bench::bytesOf(parts[0], 0), 0, 100));
                CHECK(counting(Bench::bytesOf(parts[1], 0), 0, 20));
            }
        }
    }
}

void fullStream() {
    test(
      "no room in the stream for what a close tells: refused until there is. An open by the client "
      "that comes back to its place is answered whatever the room - its session's beginning comes "
      "once there is room - and nothing that was answered is missing in the stream");

    // The client takes nothing: the stream fills with the log (`chunk` bytes a block), then with the marks of closes
    // and the beginnings of sessions, until a close is refused three times in a row. (An open was refused there
    // too, until 2026-12: the client that comes back to its place is the only one that can make the room - by
    // taking what the place holds - and it takes that only with RTT open; refused, it asked again for as long as
    // the probe kept the place.)
    struct Met {
        bool closeRefused{};
        bool openWithoutRoom{};
    };

    auto const fill = [](std::uint32_t chunk) {
        Bench             b;
        auto const        s      = b.client("a");
        auto const* const opened = b.openRtt(s);
        auto const        token  = opened != nullptr ? opened->token : 0U;
        std::uint8_t      next{};
        for(unsigned i = 0; i != 200 && b.firmware.log(0, next, chunk); ++i) {
            next = static_cast<std::uint8_t>(next + chunk);
            b.pump();
        }
        auto again   = Bench::open();
        again.resume = RttResume{.token = token, .last = std::nullopt};
        Met      met{};
        unsigned closes{};
        unsigned begun{};
        unsigned refused{};
        bool     open{true};
        for(unsigned i = 0; i != 400 && refused != 3; ++i) {
            auto const  room   = b.service.rttStream().room();
            auto const& answer = open ? b.ask(s, W::RttClose{}) : b.ask(s, again);
            if(!answer.result) {
                CHECK(open);   // a close only
                CHECK(answer.result.error().why == Failure::busy);
                CHECK(room < Service<SimPlatform>::Pump::eventReserve);
                met.closeRefused = true;
                ++refused;
                continue;
            }
            refused = 0;
            if(open) {
                // a mark has its room kept: none is answered that could not be told
                CHECK(room >= Service<SimPlatform>::Pump::eventReserve);
            } else if(room < Service<SimPlatform>::Pump::eventReserve) {
                met.openWithoutRoom = true;
            }
            ++(open ? closes : begun);
            open = !open;
        }
        CHECK(refused == 3 && closes >= 1);   // it came to that, after a session or more
        CHECK_EQ(b.service.rttBlocksLost(), 0U);
        // the client takes what is there, and what the pump tells once that made room: every close's mark and every
        // session's beginning that was answered, each beginning in front of its session's blocks and marks
        auto blocks = b.blocks(s);
        b.pump();
        for(auto const& block : b.blocks(s)) { blocks.push_back(block); }
        unsigned sessions{};
        unsigned marks{};
        bool     inOrder{true};
        for(auto const& block : blocks) {
            if(std::holds_alternative<W::RttSession>(block.body)) {
                ++sessions;
                // behind the mark of the session before (the first session's beginning stood in front of this
                // client's place)
                inOrder = inOrder && marks == sessions;
            } else if(auto const* const event = std::get_if<W::RttEvent>(&block.body);
                      event != nullptr && event->what == RttChange::mark)
            {
                ++marks;
            }
        }
        CHECK_EQ(marks, closes);
        CHECK_EQ(sessions, begun);
        CHECK(inOrder);
        // and what was refused is taken now
        CHECK(b.ask(s, W::RttClose{}).result.has_value());
        return met;
    };

    Met both{};
    for(std::uint32_t chunk = 1000; chunk != 960 && !(both.closeRefused && both.openWithoutRoom);
        --chunk)
    {
        auto const met       = fill(chunk);
        both.closeRefused    = both.closeRefused || met.closeRefused;
        both.openWithoutRoom = both.openWithoutRoom || met.openWithoutRoom;
    }
    CHECK(both.closeRefused);   // a close with no room for its mark
    CHECK(
      both
        .openWithoutRoom);   // an open with no room for its session's beginning: answered all the same
}

void pumpAlone() {
    using Pump = RttPump<16'384>;
    // a pass over one ring with data: access 0 the block, 1 the ring's bytes, 2 the epoch, 3 the read offset, 4 the
    // epoch again
    test(
      "a boot between the epoch check and the offset write: the offset that landed in the new "
      "block is told, in front of the session's end");
    {
        SwdSim::Ram ram{SimPlatform::ramBase, 0x8000};
        Firmware    firmware{ram};
        Direct      direct{ram};
        auto const  pump = std::make_unique<Pump>();
        // behind the session's beginning
        CHECK(pump->start(direct,
                          Pump::Opening{.block   = Firmware::block,
                                        .buffers = Firmware::buffers,
                                        .epoch   = Firmware::epoch,
                                        .core    = 0},
                          ProbeTime{1}));
        pump->stream().subscribe(0, true);
        CHECK(firmware.log(0, 0, 100));
        direct.accesses = 0;
        direct.before   = [&](unsigned n) {
            if(n == 3) {
                firmware.boot();
                CHECK(firmware.log(0, 50, 10));
            }
            return true;
        };
        CHECK(pump->pass(direct, Pump::Cap::halfWhenShared, ProbeTime{5}));
        CHECK(!pump->running());
        // put back: the new boot's ten bytes are read by the next session
        CHECK_EQ(firmware.readOffset(0), 0U);
        auto const blocks = blocksOf(pump->stream(), 0);
        CHECK(blocks.size() == 2);
        if(blocks.size() == 2) {
            auto const* const landed = std::get_if<W::RttLanded>(&blocks[0].body);
            CHECK(landed != nullptr && landed->ring == 0 && landed->staleOffset == 100
                  && landed->writeOffset == 10 && landed->size == Firmware::firstSize
                  && landed->window > ProbeTime{0});
            auto const* const end = std::get_if<W::RttEvent>(&blocks[1].body);
            CHECK(end != nullptr && end->what == RttChange::reinit && blocks[1].at == ProbeTime{5});
        }
    }

    test(
      "a pump whose clients stopped it: it says nothing of the session it had, and reads nothing");
    {
        SwdSim::Ram ram{SimPlatform::ramBase, 0x8000};
        Firmware    firmware{ram};
        Direct      direct{ram};
        auto const  pump = std::make_unique<Pump>();
        CHECK(pump->start(direct,
                          Pump::Opening{.block   = Firmware::block,
                                        .buffers = Firmware::buffers,
                                        .epoch   = Firmware::epoch,
                                        .core    = 0},
                          ProbeTime{1}));
        pump->stream().subscribe(0, true);
        CHECK(pump->running() && !pump->endedByBoot() && pump->told().size() == 2);
        pump->stop();
        CHECK(firmware.log(0, 0, 10));
        direct.accesses = 0;
        CHECK(!pump->running() && !pump->endedByBoot() && !pump->joinPoint());
        CHECK(pump->told().empty() && pump->upRings().empty());
        CHECK(!pump->hasRoom() && pump->passBudget() == 0);
        CHECK(!pump->pass(direct, Pump::Cap::none, ProbeTime{2}));
        CHECK(!pump->write(direct, 0, std::array<std::byte, 3>{}));
        W::RttOpened opened{};
        pump->describe(opened);
        CHECK(opened.up.empty() && opened.down.empty() && opened.told.empty());
        pump->endForReset(ProbeTime{3});
        CHECK(!pump->endedByBoot() && direct.accesses == 0);
        CHECK(blocksOf(pump->stream(), 0).empty());
    }

    test(
      "the epoch check behind an offset write fails: the bytes are gone from the target and from "
      "the probe - said, with how many");
    {
        SwdSim::Ram ram{SimPlatform::ramBase, 0x8000};
        Firmware    firmware{ram};
        Direct      direct{ram};
        auto const  pump = std::make_unique<Pump>();
        CHECK(pump->start(direct,
                          Pump::Opening{.block   = Firmware::block,
                                        .buffers = Firmware::buffers,
                                        .epoch   = Firmware::epoch,
                                        .core    = 0},
                          ProbeTime{1}));
        pump->stream().subscribe(0, true);   // behind the session's beginning
        CHECK(firmware.log(0, 0, 100));
        direct.accesses = 0;
        direct.before   = [](unsigned n) { return n != 4; };
        CHECK(pump->pass(direct, Pump::Cap::halfWhenShared, ProbeTime{1}));
        CHECK(pump->running());
        CHECK_EQ(firmware.readOffset(0), 100U);
        auto const blocks = blocksOf(pump->stream(), 0);
        CHECK(blocks.size() == 1);
        if(blocks.size() == 1) {
            auto const* const lost = std::get_if<W::RttEvent>(&blocks[0].body);
            CHECK(lost != nullptr && lost->what == RttChange::lost && lost->bytes == 100);
        }
        // the first access of a pass fails: nothing was moved, nothing is said
        direct.accesses = 0;
        direct.before   = [](unsigned n) { return n != 0; };
        CHECK(!pump->pass(direct, Pump::Cap::halfWhenShared, ProbeTime{2}));
        CHECK(blocksOf(pump->stream(), 0).empty());
        direct.before = {};
        CHECK(firmware.log(0, 100, 20));
        CHECK(pump->pass(direct, Pump::Cap::halfWhenShared, ProbeTime{3}));
        CHECK(counting(Bench::bytesOf(blocksOf(pump->stream(), 0), 0), 100, 20));
        // and into the down ring
        std::array<std::byte, 4> const down{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
        CHECK(pump->write(direct, 0, down) == std::optional<std::size_t>{4});
        CHECK(firmware.received() == std::vector<std::uint8_t>{1, 2, 3, 4});
        direct.before = [](unsigned) { return false; };
        CHECK(!pump->write(direct, 0, down).has_value());
    }

    test(
      "a session's beginning is told to the places that are there, with its number and its epoch");
    {
        SwdSim::Ram ram{SimPlatform::ramBase, 0x8000};
        Firmware    firmware{ram};
        Direct      direct{ram};
        auto const  pump = std::make_unique<Pump>();
        pump->stream().subscribe(0, true);
        Pump::Opening const opening{.block   = Firmware::block,
                                    .buffers = Firmware::buffers,
                                    .epoch   = Firmware::epoch,
                                    .core    = 0};
        CHECK(pump->start(direct, opening, ProbeTime{7}));
        CHECK_EQ(pump->session(), 1U);
        pump->stop();
        firmware.boot();
        CHECK(pump->start(direct, opening, ProbeTime{9}));
        auto const blocks = blocksOf(pump->stream(), 0);
        CHECK(blocks.size() == 2);
        if(blocks.size() == 2) {
            auto const* const one = std::get_if<W::RttSession>(&blocks[0].body);
            auto const* const two = std::get_if<W::RttSession>(&blocks[1].body);
            CHECK(one != nullptr && one->number == 1 && one->epoch == 0 && one->fenced
                  && blocks[0].at == ProbeTime{7});
            CHECK(two != nullptr && two->number == 2 && two->epoch == 2 && two->fenced);
            CHECK(blocks[0].position == std::optional<std::uint64_t>{0}
                  && blocks[1].position.value_or(0) > 0);
        }
        // an image without an epoch: not fenced
        pump->stop();
        auto bare  = opening;
        bare.epoch = 0;
        CHECK(pump->start(direct, bare, ProbeTime{11}));
        auto const third = blocksOf(pump->stream(), 0);
        CHECK(third.size() == 1);
        if(third.size() == 1) {
            auto const* const session = std::get_if<W::RttSession>(&third[0].body);
            CHECK(session != nullptr && session->number == 3 && !session->fenced);
        }
    }

    test(
      "a session that begins without room for its beginning in the ring: told once there is room, "
      "in front of "
      "everything else of the session; ended before that, neither its beginning nor its end is "
      "told");
    {
        using Small = RttPump<2048>;
        SwdSim::Ram ram{SimPlatform::ramBase, 0x8000};
        Firmware    firmware{ram};
        Direct      direct{ram};
        auto const  small = std::make_unique<Small>();
        small->stream().subscribe(0, true);
        Small::Opening const opening{.block   = Firmware::block,
                                     .buffers = 3,
                                     .epoch   = Firmware::epoch,
                                     .core    = 0};
        // marks until none fits any more: the marks told
        auto const fill = [&] {
            auto const lost = small->blocksLost();
            unsigned   marks{};
            while(small->blocksLost() == lost) {
                small->tell(W::RttEvent{.what = RttChange::mark, .ring = 0, .bytes = 1000 + marks},
                            ProbeTime{1});
                ++marks;
            }
            return marks - 1;   // the last one was counted, not told
        };
        auto const onlyTheMark = [&](std::uint32_t number) {
            small->tell(W::RttEvent{.what = RttChange::mark, .ring = 0, .bytes = number},
                        ProbeTime{2});
            auto const        told = blocksOf(small->stream(), 0);
            auto const* const mark
              = told.size() == 1 ? std::get_if<W::RttEvent>(&told[0].body) : nullptr;
            return mark != nullptr && mark->what == RttChange::mark && mark->bytes == number;
        };

        // ended for a reset before there was room: nothing of the session is in the stream, so not its end either
        auto marks = fill();
        auto lost  = small->blocksLost();
        CHECK(small->start(direct, opening, ProbeTime{5}));
        CHECK(small->running()
              && small->blocksLost() == lost);   // begun, its beginning not lost: it waits
        auto session = small->session();
        small->endForReset(ProbeTime{6});
        CHECK(!small->running() && small->endedByBoot() && small->blocksLost() == lost);
        CHECK_EQ(blocksOf(small->stream(), 0).size(), std::size_t{marks});
        CHECK(onlyTheMark(1));

        // ended by its clients before there was room: the same
        marks = fill();
        lost  = small->blocksLost();
        CHECK(small->start(direct, opening, ProbeTime{5}));
        CHECK(small->session() == session + 1 && small->blocksLost() == lost);
        small->stop();
        CHECK_EQ(blocksOf(small->stream(), 0).size(), std::size_t{marks});
        CHECK(onlyTheMark(2));

        // it runs on: no pass without room; with room the beginning, then what the pass read
        marks = fill();
        lost  = small->blocksLost();
        firmware.boot();
        CHECK(small->start(direct, opening, ProbeTime{7}));
        session = small->session();
        CHECK(firmware.log(0, 0, 40));
        CHECK(!small->hasRoom() && !small->pass(direct, Small::Cap::halfWhenShared, ProbeTime{8}));
        CHECK_EQ(blocksOf(small->stream(), 0).size(), std::size_t{marks});
        CHECK(small->pass(direct, Small::Cap::halfWhenShared, ProbeTime{9}));
        auto const after = blocksOf(small->stream(), 0);
        CHECK(after.size() == 2);
        if(after.size() == 2) {
            auto const* const begun = std::get_if<W::RttSession>(&after[0].body);
            CHECK(begun != nullptr && begun->number == session && begun->fenced
                  && after[0].at == ProbeTime{7});
            auto const* const data = std::get_if<W::RttData>(&after[1].body);
            CHECK(data != nullptr && data->data.size() == 40);
        }
        CHECK_EQ(small->blocksLost(), lost);
        // where the session began (RttOpen::fromBeginning) is behind its beginning told late, as a joiner's point is
        auto const begun = small->beginning();
        CHECK(begun.has_value());
        if(begun) {
            small->stream().subscribeAt(1, true, begun->position);
            auto const fromBeginning = blocksOf(small->stream(), 1);
            CHECK(fromBeginning.size() == 1
                  && std::holds_alternative<W::RttData>(fromBeginning[0].body));
            small->stream().unsubscribe(1);
        }
        small->endForReset(ProbeTime{10});   // told: the session's beginning is there
        CHECK_EQ(Bench::count(blocksOf(small->stream(), 0), RttChange::reinit), 1U);

        // something else told while a beginning waits: the beginning first; and a client that joins the session
        // begins behind its beginning, as where it was told at once
        marks = fill();
        firmware.boot();
        CHECK(small->start(direct, opening, ProbeTime{12}));
        CHECK_EQ(blocksOf(small->stream(), 0).size(), std::size_t{marks});
        small->tell(W::RttEvent{.what = RttChange::mark, .ring = 0, .bytes = 77}, ProbeTime{13});
        auto const join = small->joinPoint();
        CHECK(join.has_value());
        if(join) { small->stream().subscribeAt(1, true, join->position); }
        auto const both = blocksOf(small->stream(), 0);
        CHECK(both.size() == 2);
        if(both.size() == 2) {
            CHECK(std::holds_alternative<W::RttSession>(both[0].body));
            auto const* const mark = std::get_if<W::RttEvent>(&both[1].body);
            CHECK(mark != nullptr && mark->bytes == 77);
        }
        auto const joined = blocksOf(small->stream(), 1);
        CHECK(joined.size() == 1 && std::holds_alternative<W::RttEvent>(joined[0].body));
    }

    test("something to tell and no room for it in the ring: counted");
    {
        auto const small = std::make_unique<RttPump<256>>();
        small->stream().subscribe(0, true);
        CHECK(small->hasRoomToTell());
        for(std::uint32_t i = 0; i != 30; ++i) {
            small->tell(W::RttEvent{.what = RttChange::mark, .ring = 0, .bytes = i}, ProbeTime{i});
        }
        CHECK(!small->hasRoomToTell());   // (a close's mark is refused then, not lost)
        auto const told = blocksOf(small->stream(), 0);
        CHECK(small->blocksLost() != 0 && !told.empty());
        CHECK_EQ(told.size() + small->blocksLost(), 30U);
        for(std::size_t i = 0; i != told.size(); ++i) {
            auto const* const mark = std::get_if<W::RttEvent>(&told[i].body);
            CHECK(mark != nullptr
                  && mark->bytes == i);   // the first ones: what came with no room is what is lost
        }
    }
}

}   // namespace

namespace {
// The pump kept behind the firmware: while both rings hold bytes a pass takes half of the first ring
// (Cap::halfWhenShared), and the firmware has written as much again before the next - no pass reads the first ring up
// to its write offset.
bool keptBehind(Bench&       b,
                std::uint8_t reader,
                int          rounds) {
    bool behind = b.firmware.log(0, 0, 3000) && b.firmware.log(1, 0, 10) && b.service.work();
    for(int i = 0; i != rounds; ++i) {
        behind = behind && b.firmware.log(0, 0, Firmware::firstSize / 2) && b.firmware.log(1, 0, 10)
              && b.service.work();
        static_cast<void>(b.blocks(reader));
    }
    return behind;
}

void joining() {
    test(
      "a client that joins begins at a record boundary: behind the last pass that read every "
      "ring up to its write offset, the blocks since handed to it too");
    {
        Bench      b;
        auto const first = b.client("a");
        CHECK(b.openRtt(first) != nullptr);
        CHECK(b.firmware.log(0, 0, 3500) && b.firmware.log(1, 0, 10));
        // one pass: half the first ring while the second holds bytes too - it ends inside the first ring's bytes
        CHECK(b.service.work());
        CHECK_EQ(b.firmware.readOffset(0), Firmware::firstSize / 2);
        auto const        second = b.client("b");
        auto const* const joined = b.openRtt(second);
        CHECK(joined != nullptr && joined->start == PlaceStart::record && joined->told.size() == 2
              && joined->told[0] == 0);
        b.pump();
        CHECK(counting(Bench::bytesOf(b.blocks(second), 0, 0), 0, 3500));
        CHECK(counting(Bench::bytesOf(b.blocks(first), 0, 0), 0, 3500));

        test(
          "a ring that wraps is read in one pass all the same: a client that joins behind it "
          "begins there");
        CHECK(b.firmware.log(0,
                             static_cast<std::uint8_t>(3500 % 256),
                             1000));   // across the ring's end
        CHECK(b.service.work());
        auto const        third  = b.client("c");
        auto const* const behind = b.openRtt(third);
        CHECK(behind != nullptr && behind->start == PlaceStart::record && behind->told[0] == 4500);
        b.pump();
        CHECK(Bench::bytesOf(b.blocks(third), 0, 4500).empty());
        CHECK(counting(Bench::bytesOf(b.blocks(first), 0, 3500),
                       static_cast<std::uint8_t>(3500 % 256),
                       1000));
    }

    test(
      "the last such point gone from the stream: the rings are read up to their write offsets "
      "for the client that joins, and it begins behind that");
    {
        Bench      b;
        auto const first = b.client("a");
        CHECK(b.openRtt(first) != nullptr);
        // more than the stream ring holds, the pump a pass behind the firmware
        CHECK(keptBehind(b, first, 80));
        auto const        second = b.client("b");
        auto const* const joined = b.openRtt(second);
        CHECK(joined != nullptr && joined->start == PlaceStart::record);
        auto const told = joined != nullptr ? joined->told[0] : 0U;
        CHECK_EQ(b.firmware.readOffset(0), told % Firmware::firstSize);
        b.pump();
        CHECK(Bench::bytesOf(b.blocks(second), 0, told).empty());
    }

    test(
      "no such point in the stream and no room to read up to one: the head, inside a record, "
      "said by RttOpened::start");
    {
        Bench      b;
        auto const first = b.client("a");
        CHECK(b.openRtt(first) != nullptr);
        CHECK(keptBehind(b, first, 80));
        // the client takes no more: the stream ring fills. The first ring full and the second with bytes before
        // every pass: none reads the first up to its write offset, however little room cuts it down to
        auto const full = [&b] {
            auto const free = Firmware::firstSize - 1U - b.firmware.filled(0);
            return (free == 0 || b.firmware.log(0, 0, free))
                && (b.firmware.filled(1) != 0 || b.firmware.log(1, 0, 10));
        };
        unsigned more{};
        while(more != 200 && full() && b.service.work()) { ++more; }
        CHECK(more != 200 && !b.service.work());
        auto const        second = b.client("b");
        auto const* const joined = b.openRtt(second);
        CHECK(joined != nullptr && joined->start == PlaceStart::behind);
        auto const told = joined != nullptr ? joined->told[0] : 0U;
        static_cast<void>(b.blocks(first));   // room again
        b.pump();
        CHECK(
          !Bench::bytesOf(b.blocks(second), 0, told).empty());   // from the offset it was told on
    }

    test(
      "a client behind its own reset that asks for the session from its beginning "
      "(RttOpen::fromBeginning) while the probe reads for a client away: its new place begins at "
      "the session's beginning - the boot's first bytes are its (a printer that reset or flashed "
      "the target lost its boot's first lines: it joined behind the passes made for another)");
    {
        using std::chrono::milliseconds;
        Bench      b;
        auto const away = b.client("away");
        CHECK(b.openRtt(away) != nullptr);
        CHECK(b.firmware.log(0, 0, 50));
        b.pump();
        b.service.close(away);   // its connection dies with RTT open: read for while it is away
        auto const printer = b.client("printer");
        CHECK(b.reply<W::Done>(printer,
                               W::Reset{.kind         = ResetKind::system,
                                        .haltAtVector = false,
                                        .low          = Millis{0},
                                        .before       = {}})
              != nullptr);
        b.firmware.boot();
        CHECK(b.firmware.log(0, 0, 20));
        b.platform.wait(milliseconds{100});
        b.pumpBehindReset();
        CHECK_EQ(b.firmware.readOffset(0), 20U);   // read for the client away
        auto from                = Bench::open();
        from.fromBeginning       = true;
        auto const* const opened = b.reply<W::RttOpened>(printer, from);
        CHECK(opened != nullptr && opened->start == PlaceStart::record && !opened->resumed);
        if(opened != nullptr) { CHECK_EQ(opened->told[0], 0U); }
        CHECK(b.firmware.log(0, 20, 5));
        b.pump();
        auto const blocks = b.blocks(printer);
        CHECK(counting(Bench::bytesOf(blocks, 0), 0, 25));

        test("one that does not ask joins as any joiner: behind the last whole pass");
        auto const        second = b.client("second");
        auto const* const joined = b.openRtt(second);
        CHECK(joined != nullptr && joined->start == PlaceStart::record);
        if(joined != nullptr) { CHECK_EQ(joined->told[0], 25U); }

        test("one that asks while another reads: the same beginning");
        auto const        third = b.client("third");
        auto const* const asked = b.reply<W::RttOpened>(third, from);
        CHECK(asked != nullptr && asked->start == PlaceStart::record);
        if(asked != nullptr) { CHECK_EQ(asked->told[0], 0U); }
        CHECK(counting(Bench::bytesOf(b.blocks(third), 0), 0, 25));
    }

    test(
      "a client that asks for the beginning when the stream no longer holds it: it joins as any "
      "joiner");
    {
        Bench      b;
        auto const first = b.client("a");
        CHECK(b.openRtt(first) != nullptr);
        CHECK(keptBehind(b, first, 80));   // more than the stream ring holds
        auto from                = Bench::open();
        from.fromBeginning       = true;
        auto const        second = b.client("b");
        auto const* const joined = b.reply<W::RttOpened>(second, from);
        CHECK(joined != nullptr && joined->start == PlaceStart::record);
        auto const told = joined != nullptr ? joined->told[0] : 0U;
        CHECK(told != 0U);
        CHECK_EQ(b.firmware.readOffset(0), told % Firmware::firstSize);
    }
}

// Halting debug (Service.hpp, "halting debug"; plans/kvasir_probe/DEBUG_ENABLE.md): a client away that is read for, and
// one in the pause of a reset the firmware announced that is read for behind it, are uses of the target - the bit
// stays set for them (the firmware waits for an answer only with it); it goes with the last use.
void haltingDebugAway() {
    using std::chrono::milliseconds;
    test(
      "halting debug: held for a client away that is read for; set again behind a Cold reset the "
      "pump sees");
    {
        Away a;
        CHECK(a.b.platform.core0.debugEnabled);
        CHECK(a.b.service.debugState().held && a.b.service.debugState().clears == 0);
        CHECK(a.log(300));
        a.b.platform.core0.coldReset();   // RUN pressed: the firmware starts again, without it
        a.b.platform.core0.endReset();
        a.b.firmware.boot();
        CHECK(a.b.firmware.log(0, 0, 40));
        CHECK(!a.b.platform.core0.debugEnabled);
        for(unsigned i = 0; i != 20 && !a.b.platform.core0.debugEnabled; ++i) {
            a.b.platform.wait(milliseconds{5});
            static_cast<void>(a.b.service.work());
        }
        CHECK(a.b.platform.core0.debugEnabled);
        CHECK(!a.b.platform.core0.halted && a.b.platform.core0.unpredictableWrites == 0);
        CHECK_EQ(a.b.service.debugState().sets, 2U);

        test("halting debug: the client back and closing for good - the last use ended, cleared");
        W::RttOpened const* opened{};
        auto const          again = a.back(&opened);
        CHECK(again.has_value());
        if(again) {
            static_cast<void>(a.drain(*again));
            CHECK(a.b.reply<W::RttClosed>(*again, W::RttClose{}) != nullptr);
            CHECK(a.b.platform.core0.debugEnabled);   // still attached
            a.b.service.close(*again);
        }
        static_cast<void>(a.b.service.work());
        a.b.platform.wait(Service<SimPlatform>::debugGrace);
        static_cast<void>(a.b.service.work());
        CHECK(!a.b.platform.core0.debugEnabled);
        CHECK(!a.b.service.debugState().held && a.b.service.debugState().clears == 1);
    }
    test(
      "halting debug: held through the pause of an announced reset its printer closed for, and "
      "behind it");
    {
        InPause p;
        CHECK(p.b.platform.core0
                .debugEnabled);   // not given back at the kill: read for after the pause
        p.boot();
        auto const transfers = p.b.platform.target.transfers;
        p.b.platform.wait(milliseconds{100});
        static_cast<void>(p.b.service.work());
        CHECK_EQ(p.b.platform.target.transfers, transfers);   // nothing in the pause
        p.b.platform.wait(milliseconds{1500});
        p.b.pump();
        CHECK(p.b.platform.core0.debugEnabled && p.b.service.debugState().clears == 0);
    }
    test(
      "halting debug: a place closed for good in the pause - given back, but only behind the "
      "pause");
    {
        InPause p;
        p.boot();
        auto const transfers = p.b.platform.target.transfers;
        CHECK(p.closedForGood() == std::optional<std::uint32_t>{0U});
        static_cast<void>(p.b.service.work());
        CHECK_EQ(p.b.platform.target.transfers, transfers);
        CHECK(p.b.platform.core0.debugEnabled);
        p.b.platform.wait(milliseconds{1500});
        static_cast<void>(p.b.service.work());
        CHECK(!p.b.platform.core0.debugEnabled && p.b.service.debugState().clears == 1);
        CHECK(!p.b.service.debugState().held);
    }
}

void joiningAtTheBeginning() {
    test(
      "a session that begins where the probe's last session stopped inside a record: told as "
      "such, and a place that joins behind a pass that caught up is at a record again");
    {
        Bench      b;
        auto const first = b.client("a");
        CHECK(b.openRtt(first, false) != nullptr);   // (nothing is kept, nor read on, for it)
        CHECK(b.firmware.log(0, 0, 3500) && b.firmware.log(1, 0, 10));
        CHECK(
          b.service
            .work());   // half the first ring, 2048 of the 3500: the second ring shares the pass
        b.service.close(first);   // its connection dies: the pump stops, nothing drained
        CHECK(!b.service.work());
        CHECK_EQ(b.firmware.readOffset(0), 2048U);
        auto const        second = b.client("b");
        auto const* const began  = b.openRtt(second);
        CHECK(began != nullptr && began->session == 2 && began->start == PlaceStart::readBefore);
        b.pump();
        CHECK(counting(Bench::bytesOf(b.blocks(second), 0, 0),
                       static_cast<std::uint8_t>(2048 % 256),
                       3500 - 2048));   // from where the first session's reader stopped
        auto const        third  = b.client("c");
        auto const* const joined = b.openRtt(third);
        CHECK(joined != nullptr && joined->start == PlaceStart::record
              && joined->told[0] == 3500 - 2048);
    }

    test(
      "the probe's first session: read offsets at 0 or at the write offsets are where a boot or a "
      "reader that caught up put them; one inside the ring may be inside a record");
    {
        Bench b;
        CHECK(b.firmware.log(0, 0, 500));   // logged before the probe came, nothing read
        auto const        s      = b.client("a");
        auto const* const opened = b.openRtt(s);
        CHECK(opened != nullptr && opened->start == PlaceStart::record);
    }
    {
        Bench b;
        CHECK(b.firmware.log(0, 0, 500));
        b.firmware.setReadOffset(0, 500);   // read up to the write offset before
        CHECK(b.firmware.log(1, 0, 10));
        b.firmware.setReadOffset(1, 10);
        auto const        s      = b.client("a");
        auto const* const opened = b.openRtt(s);
        CHECK(opened != nullptr && opened->start == PlaceStart::record);
    }
    {
        Bench b;
        CHECK(b.firmware.log(0, 0, 500));
        b.firmware.setReadOffset(0, 120);   // a reader before stopped there
        auto const        s      = b.client("a");
        auto const* const opened = b.openRtt(s);
        CHECK(opened != nullptr && opened->start == PlaceStart::readBefore);
    }

    test(
      "a boot while the rings are read up for a client that joins: it begins the next session, "
      "told as one");
    {
        Bench      b;
        auto const first = b.client("a");
        CHECK(b.openRtt(first) != nullptr);
        CHECK(keptBehind(b, first, 80));
        b.firmware.boot();   // seen by the reading up for the joiner
        CHECK(b.firmware.log(0, 0, 100));
        auto const        second = b.client("b");
        auto const* const joined = b.openRtt(second);
        CHECK(joined != nullptr && joined->session == 2 && joined->up.size() == 2
              && joined->start == PlaceStart::record && joined->told[0] == 0);
        b.pump();
        CHECK(counting(Bench::bytesOf(b.blocks(second), 0, 0), 0, 100));
    }
}

void welcomeRun() {
    test("the Welcome carries the probe's run, drawn at its start: another run, another value");
    for(std::uint32_t const run : {0x1234'5678U, 0x9ABC'DEF0U}) {
        Bench b;
        b.platform.bootNonce = run;
        auto const slot      = b.service.open().value_or(0);
        W::Hello   hello{};
        hello.client              = Name{"a"};
        auto const* const welcome = b.reply<W::Welcome>(slot, hello);
        CHECK(welcome != nullptr && welcome->run == run);
    }
}

// What the pump did, for the probe's own report of its speed (its page): passes that ran, the bytes they read, the
// passes that left a ring with more than they took (the cap of a pass: Limit::rttData, half a shared ring).
// Service::pumpSteps(): a pass that carried log is followed at once.
void followedPasses() {
    using namespace std::chrono_literals;
    test(
      "a pass that found nothing is the turn's only one; one that carried log is followed by the "
      "next");
    {
        Bench      b;
        auto const s = b.client("a");
        CHECK(b.openRtt(s) != nullptr);
        b.pump();
        auto passes = b.service.pumpCounts().passes;
        static_cast<void>(b.service.work());
        CHECK_EQ(b.service.pumpCounts().passes, passes + 1U);
        CHECK(b.firmware.log(0, 0, 300));
        passes = b.service.pumpCounts().passes;
        CHECK(b.service.work());
        // the pass that carried the 300 bytes, and the one behind it that found the ring empty
        CHECK_EQ(b.service.pumpCounts().passes, passes + 2U);
        CHECK_EQ(b.firmware.readOffset(0), 300U);
        CHECK(counting(Bench::bytesOf(b.blocks(s), 0), 0, 300));
    }
    test(
      "a writer that goes on while the passes run is followed for a millisecond, then the clients "
      "have their turn");
    {
        Bench      b;
        auto const s = b.client("a");
        CHECK(b.openRtt(s) != nullptr);
        b.pump();
        // 16 bytes more every 10 accesses to the target's memory: every pass (some twenty accesses) finds some
        unsigned     accesses{};
        std::uint8_t next{};
        bool         fits              = true;
        b.platform.target.accessTimeOf = [&] {
            if(++accesses % 10U == 0) {
                fits = b.firmware.log(1, next, 16) && fits;
                next = static_cast<std::uint8_t>(next + 16U);
            }
            return 0U;
        };
        for(int turn = 0; turn != 20; ++turn) {
            auto const passes = b.service.pumpCounts().passes;
            auto const from   = b.platform.now();
            CHECK(b.service.work());
            auto const took = b.platform.now() - from;
            // passes one behind the other until the millisecond is over, and the last of them ended behind it
            CHECK(b.service.pumpCounts().passes >= passes + 8U);
            CHECK(took >= 1000us && took < 1200us);
        }
        b.platform.target.accessTimeOf = {};
        b.pump();
        // the small ring (1000 bytes) never held more than the writer's share of one pass: nothing was refused
        CHECK(fits);
        auto const bytes = Bench::bytesOf(b.blocks(s), 1);
        CHECK(bytes.size() > 3000
              && counting(bytes, 0, bytes.size()));   // every byte once, in order
        CHECK_EQ(std::uint64_t{bytes.size()}, b.service.pumpCounts().bytes);
    }
    test(
      "a pass that its time bound ended is followed once more, whatever the turn's time: then the "
      "clients");
    {
        Bench      b;
        auto const s = b.client("a");
        CHECK(b.openRtt(s) != nullptr);
        b.pump();
        CHECK(b.firmware.log(0, 0, 4000));
        // every access to the target's memory costs the probe 3 ms: a pass is over its 4 ms behind its first group
        b.platform.target.accessTimeOf = [&] {
            b.platform.pass(3ms);
            return 0U;
        };
        auto const before = b.service.pumpCounts();
        CHECK(b.service.work());
        auto const after               = b.service.pumpCounts();
        b.platform.target.accessTimeOf = {};
        CHECK_EQ(after.passes, before.passes + 2U);
        CHECK_EQ(after.byTime, before.byTime + 2U);
        CHECK_EQ(after.bytes, before.bytes + 2048U);
        b.pump();
        CHECK(counting(Bench::bytesOf(b.blocks(s), 0), 0, 4000));
    }
    test(
      "passes that their time bound ends read from another ring each time: a ring behind a busy "
      "one is not left");
    {
        // (the first ring first every time, the small ring was never read while the first gave a group a pass: a
        // record of it that a block had cut never got its rest, the client - which acknowledges nothing behind an
        // unfinished record - held the stream until it was full, and the log stood for good)
        Bench      b;
        auto const s = b.client("a");
        CHECK(b.openRtt(s, true) != nullptr);
        b.pump();
        CHECK(b.firmware.log(1, 0, 100));
        std::uint8_t next{};
        auto const   busy = [&] {
            while(b.firmware.log(0, next, 500)) { next = static_cast<std::uint8_t>(next + 500); }
        };
        b.platform.target.accessTimeOf = [&] {
            b.platform.pass(3ms);
            return 0U;
        };
        busy();
        CHECK(b.service.work());   // two passes, each over its time behind its first group
        b.platform.target.accessTimeOf = {};
        CHECK_EQ(b.firmware.readOffset(1), 100U);
        CHECK(counting(Bench::bytesOf(b.blocks(s), 1), 0, 100));
        // and with nothing acknowledged at all the pump stops only when the stream is full - with the small ring's
        // later bytes in it, however busy the first is
        b.platform.target.accessTimeOf = [&] {
            b.platform.pass(3ms);
            return 0U;
        };
        for(int turn = 0; turn != 4; ++turn) {
            CHECK(b.firmware.log(1, static_cast<std::uint8_t>(100 + (turn * 20)), 20));
            busy();
            CHECK(b.service.work());
        }
        b.platform.target.accessTimeOf = {};
        CHECK_EQ(b.firmware.readOffset(1), 180U);
    }
}

void passCounts() {
    using Pump = RttPump<16'384>;
    test("the pump counts its passes, their bytes and the capped ones");
    SwdSim::Ram ram{SimPlatform::ramBase, 0x8000};
    Firmware    firmware{ram};
    Direct      direct{ram};
    auto const  pump = std::make_unique<Pump>();
    CHECK(pump->start(direct,
                      Pump::Opening{.block   = Firmware::block,
                                    .buffers = Firmware::buffers,
                                    .epoch   = Firmware::epoch,
                                    .core    = 0},
                      ProbeTime{1}));
    pump->stream().subscribe(0, true);
    CHECK(pump->passCounts() == Pump::PassCounts{});
    // more than a pass takes of the first ring (its half, while the second ring has bytes too): capped
    CHECK(firmware.log(0, 0, 3000) && firmware.log(1, 0, 10));
    CHECK(pump->pass(direct, Pump::Cap::halfWhenShared, ProbeTime{10}));
    auto counts = pump->passCounts();
    CHECK_EQ(counts.passes, 1U);
    CHECK_EQ(counts.capped, 1U);
    CHECK_EQ(counts.bytes, std::uint64_t{2048 + 10});
    // the rest: caught up, not capped
    CHECK(pump->pass(direct, Pump::Cap::halfWhenShared, ProbeTime{20}));
    counts = pump->passCounts();
    CHECK_EQ(counts.passes, 2U);
    CHECK_EQ(counts.capped, 1U);
    CHECK_EQ(counts.byTime, 0U);
    CHECK_EQ(counts.bytes, std::uint64_t{3000 + 10});
    // a pass that finds nothing is a pass that ran
    CHECK(!pump->pass(direct, Pump::Cap::halfWhenShared, ProbeTime{30}));
    counts = pump->passCounts();
    CHECK_EQ(counts.passes, 3U);
    CHECK_EQ(counts.bytes, std::uint64_t{3000 + 10});
    // counted across sessions
    pump->stop();
    CHECK(pump->start(direct,
                      Pump::Opening{.block   = Firmware::block,
                                    .buffers = Firmware::buffers,
                                    .epoch   = Firmware::epoch,
                                    .core    = 0},
                      ProbeTime{40}));
    CHECK(pump->passCounts().passes == 3U);
}

// The pump's pass looks at the core with the first list it makes: a reset from outside and a slow access anywhere in
// the pass - told once, whichever access it is.
void resetAndSlowAccess() {
    test("a reset from outside is told once, wherever in a pass an access outlasts its transfer");
    unsigned wrong = 0;
    unsigned late  = 0;
    for(unsigned slow = 0; slow != 40; ++slow) {
        Bench      b;
        auto const s = b.client("a");
        CHECK(b.openRtt(s) != nullptr);
        CHECK(b.firmware.log(0, 0, 10));
        b.pump();
        unsigned   told  = 0;
        auto const count = [&] {
            b.service.drainEvents([&](Service<SimPlatform>::Event const& e) {
                auto const* const target = std::get_if<W::TargetEvent>(&e.body);
                if(target != nullptr && target->what == TargetChange::resetSeen) { ++told; }
            });
        };
        count();
        told              = 0;
        auto const before = b.service.lateFetches();
        b.platform.core0.reset();
        CHECK(b.firmware.log(0, 10, 10));
        unsigned access                = 0;
        b.platform.target.accessTimeOf = [&] { return access++ == slow ? 200U : 0U; };
        static_cast<void>(b.service.work());
        b.platform.target.accessTimeOf = {};
        b.pump();
        count();
        if(told != 1) { ++wrong; }
        if(b.service.lateFetches() != before) { ++late; }
    }
    CHECK(late != 0);
    CHECK_EQ(wrong, 0U);
}

// A reset from outside that a pass meets: while it holds the core the chip's memory answers every read with 0 and takes
// no write, acknowledged all the same, and holds its old content again behind it; the boot comes later. What its
// S_RESET_ST shows behind the first look: `bit`.
void resetAnswersZerosOf(ResetBit bit) {
    test(
      "a reset of any length at any access of a pass: every byte once and in order, the reset told "
      "and counted once, the boot behind it told once");
    unsigned wrong    = 0;
    unsigned notOnce  = 0;
    unsigned miscount = 0;
    unsigned newWrong = 0;
    unsigned landed   = 0;
    for(unsigned from = 0; from != 60; ++from) {
        for(unsigned const length : {1U, 2U, 5U, 9U, 20U, 60U}) {
            Bench b;
            b.firmware.boot();   // (an epoch that is not 0)
            auto const s = b.client("a");
            CHECK(b.openRtt(s) != nullptr);
            CHECK(b.firmware.log(0, 0, 200) && b.firmware.log(1, 0, 100));
            b.pump();
            CHECK(b.firmware.log(0, 200, 77) && b.firmware.log(1, 100, 900));
            unsigned   told  = 0;
            auto const count = [&] {
                b.service.drainEvents([&](Service<SimPlatform>::Event const& e) {
                    auto const* const target = std::get_if<W::TargetEvent>(&e.body);
                    if(target != nullptr && target->what == TargetChange::resetSeen) { ++told; }
                });
            };
            count();
            told                           = 0;
            auto const before              = b.service.resetsSeen();
            b.platform.core0.zeroInReset   = true;
            b.platform.core0.resetBit      = bit;
            unsigned accesses              = 0;
            b.platform.target.accessTimeOf = [&] {
                if(accesses == from) { b.platform.core0.holdInReset(); }
                if(accesses == from + length) { b.platform.core0.releaseReset(); }
                ++accesses;
                return 0U;
            };
            for(unsigned step = 0; step != 400 && accesses <= from + length; ++step) {
                static_cast<void>(b.service.work());
            }
            b.platform.target.accessTimeOf = {};
            b.pumpBehindReset();
            auto blocks = b.blocks(s);
            CHECK(Bench::count(blocks, RttChange::reinit) == 0);
            if(!counting(Bench::bytesOf(blocks, 0), 0, 277)
               || !counting(Bench::bytesOf(blocks, 1), 0, 1000))
            {
                ++wrong;
            }
            count();
            if(told != 1) { ++notOnce; }
            if(b.service.resetsSeen() != before + 1U) { ++miscount; }
            // the boot
            b.firmware.boot();
            CHECK(b.firmware.log(0, 50, 30));
            b.pump();
            blocks = b.blocks(s);
            if(Bench::count(blocks, RttChange::reinit) != 1) { ++notOnce; }
            for(auto const& block : blocks) {
                if(std::holds_alternative<W::RttLanded>(block.body)) { ++landed; }
            }
            CHECK(b.openRtt(s) != nullptr);
            b.pump();
            if(!counting(Bench::bytesOf(b.blocks(s), 0), 50, 30)) { ++newWrong; }
        }
    }
    CHECK_EQ(wrong, 0U);
    CHECK_EQ(notOnce, 0U);
    CHECK_EQ(miscount, 0U);
    CHECK_EQ(newWrong, 0U);
    CHECK_EQ(landed, 0U);
}

void resetAnswersZeros() {
    for(auto const bit : {ResetBit::again, ResetBit::whileHeld, ResetBit::once}) {
        resetAnswersZerosOf(bit);
    }
}

// The resets of core 0 told to the clients, and the ones counted, since it was asked last.
struct ToldResets {
    Bench&        b;
    std::uint32_t counted{b.service.resetsSeen()};

    struct Since {
        unsigned told{};
        unsigned counted{};
        bool     operator==(Since const&) const = default;
    };

    Since take() {
        Since since{.told = 0, .counted = b.service.resetsSeen() - counted};
        counted += since.counted;
        b.service.drainEvents([&](Service<SimPlatform>::Event const& e) {
            auto const* const target = std::get_if<W::TargetEvent>(&e.body);
            if(target != nullptr && target->what == TargetChange::resetSeen) { ++since.told; }
        });
        return since;
    }
};

// One reset is told and counted once, whoever looks at it, however often, and however late the next look comes; two
// with a look between them that shows the core out of the first are two.
void resetToldOnce() {
    using std::chrono::microseconds;
    using Since = ToldResets::Since;
    for(auto const bit : {ResetBit::again, ResetBit::whileHeld, ResetBit::once}) {
        test(
          "a client asks for the core's state again and again in one reset: told once, shown "
          "to each client once");
        for(bool const reads : {false, true}) {   // RTT open, or a client alone
            Bench b;
            b.firmware.boot();
            auto const s     = b.client("a");
            auto const other = b.client("b");
            if(reads) { CHECK(b.openRtt(s) != nullptr); }
            b.pump();
            ToldResets resets{b};
            static_cast<void>(resets.take());
            b.platform.core0.zeroInReset = true;
            b.platform.core0.resetBit    = bit;
            unsigned   shown             = 0;
            auto const ask               = [&](std::uint8_t slot) {
                W::Access access{};
                access.ops.push_back(AccessOp{.kind    = AccessKind::read,
                                              .address = Kvasir::Swd::Scs::dhcsr,
                                              .size    = 4});
                auto const* const got = b.reply<W::Accessed>(slot, access);
                // (bit 25, S_RESET_ST)
                return got != nullptr && (got->data[3] & std::byte{2}) != std::byte{} ? 1U : 0U;
            };
            b.platform.core0.holdInReset();
            for(unsigned i = 0; i != 5; ++i) {
                shown += ask(s);
                static_cast<void>(b.service.work());
                b.platform.wait(microseconds{100});
            }
            b.platform.core0.releaseReset();
            for(unsigned i = 0; i != 5; ++i) {
                static_cast<void>(b.service.work());
                shown += ask(s);
            }
            CHECK(resets.take() == Since{.told = 1, .counted = 1});
            CHECK_EQ(shown, 1U);
            CHECK_EQ(ask(other), 1U);
            CHECK_EQ(ask(other), 0U);

            test("the next one is another");
            b.platform.core0.holdInReset();
            b.platform.core0.releaseReset();
            static_cast<void>(ask(s));   // (without RTT nobody looks at the core but who asks)
            for(unsigned i = 0; i != 5; ++i) { static_cast<void>(b.service.work()); }
            CHECK(resets.take() == Since{.told = 1, .counted = 1});
        }

        test("the probe's next turn comes late: one reset all the same");
        for(auto const gap : {500, 1500, 2500, 5000, 200'000}) {
            for(bool const reads : {false, true}) {
                Bench b;
                b.firmware.boot();
                auto const s = b.client("a");
                if(reads) { CHECK(b.openRtt(s) != nullptr); }
                b.pump();
                ToldResets resets{b};
                static_cast<void>(resets.take());
                b.platform.core0.zeroInReset = true;
                b.platform.core0.resetBit    = bit;
                b.platform.core0.holdInReset();
                static_cast<void>(b.reply<CoreState>(s, W::CoreStatus{}));
                static_cast<void>(b.service.work());
                b.platform.wait(microseconds{400});
                b.platform.core0.releaseReset();
                b.platform.wait(microseconds{gap - 400});
                for(unsigned i = 0; i != 5; ++i) { static_cast<void>(b.service.work()); }
                static_cast<void>(b.reply<CoreState>(s, W::CoreStatus{}));
                CHECK(resets.take() == Since{.told = 1, .counted = 1});
            }
        }
    }

    test(
      "a client alone looks once in each of two resets: the probe's own look between them tells "
      "them apart");
    for(auto const bit : {ResetBit::again, ResetBit::whileHeld, ResetBit::once}) {
        Bench b;
        b.firmware.boot();
        auto const s = b.client("a");
        b.pump();
        ToldResets resets{b};
        static_cast<void>(resets.take());
        b.platform.core0.zeroInReset = true;
        b.platform.core0.resetBit    = bit;
        for(unsigned reset = 0; reset != 2; ++reset) {
            b.platform.core0.holdInReset();
            static_cast<void>(b.reply<CoreState>(s, W::CoreStatus{}));
            b.platform.wait(microseconds{400});
            b.platform.core0.releaseReset();
            for(unsigned i = 0; i != 5; ++i) {
                static_cast<void>(b.service.work());
                b.platform.wait(microseconds{1000});
            }
            CHECK(resets.take() == Since{.told = 1, .counted = 1});
        }
    }

    test("core 1's only client leaves in its reset, another client stays: the next reset is told");
    {
        Bench b;
        b.firmware.boot();
        static_cast<void>(b.client("a"));
        auto const first = b.client("b", 1);
        b.pump();
        b.platform.core1.holdInReset();
        static_cast<void>(b.reply<CoreState>(first, W::CoreStatus{}));
        b.service.close(first);
        b.platform.core1.releaseReset();
        b.pump();
        auto const second = b.client("c", 1);
        b.pump();
        ToldResets resets{b};
        static_cast<void>(resets.take());
        b.platform.core1.holdInReset();
        b.platform.core1.releaseReset();
        static_cast<void>(b.reply<CoreState>(second, W::CoreStatus{}));
        CHECK(resets.take() == Since{.told = 1, .counted = 0});   // (the count is core 0's)
    }

    test("a target let go and taken up again: a reset meanwhile is another");
    {
        Bench b;
        b.firmware.boot();
        auto const s = b.client("a");
        b.platform.core0.holdInReset();
        static_cast<void>(b.reply<CoreState>(s, W::CoreStatus{}));
        ToldResets resets{b};
        static_cast<void>(resets.take());
        b.service.close(s);
        b.platform.core0.releaseReset();
        auto const again = b.client("a");
        static_cast<void>(b.reply<CoreState>(again, W::CoreStatus{}));
        static_cast<void>(b.service.work());
        CHECK(resets.take() == Since{.told = 1, .counted = 1});
    }

    test("a look behind a reset that the target does not answer is not made on and on");
    {
        Bench b;
        b.firmware.boot();
        auto const s                 = b.client("a");
        b.platform.core0.zeroInReset = true;
        b.platform.core0.holdInReset();
        static_cast<void>(b.reply<CoreState>(s, W::CoreStatus{}));
        b.platform.target.absent = true;
        static_cast<void>(b.service.work());
        auto const gaveUp = b.service.stuckFrees();
        for(unsigned i = 0; i != 5000; ++i) {
            static_cast<void>(b.service.work());
            b.platform.wait(std::chrono::milliseconds{1});
        }
        CHECK_EQ(b.service.stuckFrees(), gaveUp);
    }
}

// Whoever takes a reset's look - a client, a guest that drives the wire, a reset of the probe's own whose flag was lost
// -, everybody else has it too: the pump, which believes nothing for a moment then, the sessions and the count.
void lookTakenByAnother() {
    using std::chrono::milliseconds;
    using Since = ToldResets::Since;
    using Kvasir::Swd::Scs::Dhcsr::sResetSt;
    // the first turns behind the look, a few hundred microseconds, and those behind the quiet time
    auto const heldBack = [](Bench& b, std::uint8_t s) {
        CHECK(b.firmware.log(0, 0, 10));
        for(unsigned i = 0; i != 4; ++i) { static_cast<void>(b.service.work()); }
        CHECK(Bench::bytesOf(b.blocks(s), 0).empty());
        b.platform.wait(milliseconds{4});
        for(unsigned i = 0; i != 8; ++i) {
            static_cast<void>(b.service.work());
            b.platform.wait(milliseconds{1});
        }
        CHECK(counting(Bench::bytesOf(b.blocks(s), 0), 0, 10));
    };
    test("a client's look takes the reset: the pump waits as behind its own");
    {
        Bench b;
        b.firmware.boot();
        auto const s = b.client("a");
        CHECK(b.openRtt(s) != nullptr);
        b.pump();
        static_cast<void>(b.blocks(s));
        b.platform.core0.resetBit = ResetBit::whileHeld;
        b.platform.core0.holdInReset();
        static_cast<void>(b.reply<CoreState>(s, W::CoreStatus{}));
        b.platform.core0.releaseReset();
        heldBack(b, s);
    }
    test("a guest reads the core again and again in one reset: told once, counted once for core 0");
    for(std::uint8_t core = 0; core != 2; ++core) {
        Bench b;
        b.firmware.boot();
        auto const s = b.client("a");
        CHECK(b.openRtt(s) != nullptr);
        b.pump();
        static_cast<void>(b.blocks(s));
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        ToldResets resets{b};
        static_cast<void>(resets.take());
        for(unsigned i = 0; i != 3; ++i) {
            CHECK((b.service.guestDhcsr(core, sResetSt) & sResetSt) != 0);
        }
        CHECK(resets.take() == Since{.told = 1, .counted = core == 0 ? 1U : 0U});
        if(core == 0) { heldBack(b, s); }
    }
    test("the probe's own look takes it: the guest's next read of that core shows it, once");
    {
        Bench b;
        b.firmware.boot();
        auto const s = b.client("a");
        CHECK(b.service.connectGuest("openocd", Kvasir::Swd::DataPhase::always).has_value());
        b.platform.core0.holdInReset();
        static_cast<void>(b.reply<CoreState>(s, W::CoreStatus{}));
        b.platform.core0.releaseReset();
        CHECK((b.service.guestDhcsr(0, 0) & sResetSt) != 0);
        CHECK((b.service.guestDhcsr(0, 0) & sResetSt) == 0);
    }
    test("a reset of the probe's own that only the vector catch shows is counted as any");
    {
        Bench b;
        b.firmware.boot();
        auto const s = b.client("a");
        b.pump();
        ToldResets resets{b};
        static_cast<void>(resets.take());
        b.platform.core0.resetFlagLost = true;
        CHECK(b.reply<W::Done>(s,
                               W::Reset{.kind         = ResetKind::system,
                                        .haltAtVector = false,
                                        .low          = Millis{0},
                                        .before       = {}})
              != nullptr);
        CHECK_EQ(resets.take().counted, 1U);
    }
    test(
      "a client's bytes for the target while its core is in the reset: none taken, all behind it");
    {
        Bench b;
        b.firmware.boot();
        auto const s = b.client("a");
        CHECK(b.openRtt(s) != nullptr);
        b.pump();
        W::RttWrite write{.ring = 0, .data = {}};
        write.data.push_back(std::byte{7});
        write.data.push_back(std::byte{8});
        b.platform.core0.zeroInReset = true;
        b.platform.core0.holdInReset();
        auto const* const none = b.reply<W::RttWritten>(s, write);
        CHECK(none != nullptr && none->taken == 0);
        b.platform.core0.releaseReset();
        b.platform.wait(milliseconds{4});
        for(unsigned i = 0; i != 8; ++i) {
            static_cast<void>(b.service.work());
            b.platform.wait(milliseconds{1});
        }
        auto const* const all = b.reply<W::RttWritten>(s, write);
        CHECK(all != nullptr && all->taken == 2);
        CHECK(b.firmware.received() == std::vector<std::uint8_t>({7, 8}));
    }
}

// The boot words a session's beginning tells are that session's boot's: whatever falls into the reads that begin it - a
// boot, zeros, a look that shows a reset -, they are right or not there.
void wordsOfTheSessionsBoot() {
    using Pump = RttPump<16 * 1024>;

    struct Begun {
        SwdSim::Ram           ram{SimPlatform::ramBase, 0x8000};
        Firmware              firmware{ram};
        Looking               looking{Direct{ram}};
        std::unique_ptr<Pump> pump{std::make_unique<Pump>()};

        // (a boot writes its words before it makes its epoch even)
        void boot() {
            firmware.boot();
            auto const epoch = ram.word(Firmware::epoch);
            ram.setWord(Firmware::epoch + 4, epoch);
            ram.setWord(Firmware::epoch + 8, ~epoch);
        }

        std::optional<W::RttSession> start() {
            pump->stream().subscribe(0, true);
            if(!pump->start(looking,
                            Pump::Opening{.block   = Firmware::block,
                                          .buffers = Firmware::buffers,
                                          .epoch   = Firmware::epoch,
                                          .core    = 0},
                            ProbeTime{1}))
            {
                return std::nullopt;
            }
            auto const blocks = blocksOf(pump->stream(), 0);
            CHECK(blocks.size() == 1 && std::holds_alternative<W::RttSession>(blocks[0].body));
            return blocks.empty() ? std::nullopt
                                  : std::optional{std::get<W::RttSession>(blocks[0].body)};
        }
    };

    test("a boot inside any read of a session's beginning: its words, or none");
    unsigned with{};
    for(unsigned at = 0; at != 8; ++at) {
        Begun b;
        b.boot();
        b.looking.answered = [&](unsigned n, std::span<std::byte> out) {
            if(n != at) { return; }
            // (behind the read's first word: what it reads on is the new boot's)
            b.boot();
            for(std::size_t i = 4; i < out.size() && out.size() < 32; ++i) {
                out[i] = static_cast<std::byte>(
                  b.ram.readByte(Firmware::epoch + static_cast<std::uint32_t>(i)).value_or(0));
            }
        };
        auto const session = b.start();
        if(!session || !session->boots) { continue; }
        ++with;
        CHECK_EQ(session->boots->logged, session->epoch);
    }
    CHECK(with >= 4);

    test("zeros in any of them, no look showing why: read again, the words are there");
    for(unsigned at = 0; at != 6; ++at) {
        for(unsigned count = 1; count != 3; ++count) {
            Begun b;
            b.boot();
            b.looking.answered = [&](unsigned n, std::span<std::byte> out) {
                if(n >= at && n < at + count) { std::ranges::fill(out, std::byte{}); }
            };
            auto const session = b.start();
            CHECK(session && session->boots && session->boots->logged == session->epoch);
        }
    }

    test(
      "a look behind the words that shows a reset: read again, and the first passes wait as behind "
      "any");
    {
        Begun b;
        b.boot();
        b.looking.showsAt  = 2;
        auto const session = b.start();
        CHECK(session && session->boots && b.looking.looks == 3);
        CHECK(b.firmware.log(0, 0, 10));
        static_cast<void>(b.pump->pass(b.looking, Pump::Cap::none, ProbeTime{2}));
        CHECK(Bench::bytesOf(blocksOf(b.pump->stream(), 0), 0).empty());
        b.looking.wait(std::chrono::milliseconds{4});
        static_cast<void>(b.pump->pass(b.looking, Pump::Cap::none, ProbeTime{3}));
        CHECK(counting(Bench::bytesOf(blocksOf(b.pump->stream(), 0), 0), 0, 10));
        std::array const input{std::byte{1}, std::byte{2}};
        CHECK(b.pump->write(b.looking, 0, input) == input.size());
    }
}

// A core that does not come out of its reset: the clients that read its log are told, once and after a second, and
// again when its memory answers - and the log goes on by itself, with every byte the ring kept.
void heldInReset() {
    using std::chrono::milliseconds;
    for(auto const bit : {ResetBit::again, ResetBit::whileHeld, ResetBit::once}) {
        test("a core held in its reset for good: said once, its end said, the log read on");
        Bench b;
        b.firmware.boot();
        auto const s = b.client("a");
        CHECK(b.openRtt(s) != nullptr);
        CHECK(b.firmware.log(0, 0, 50));
        b.pump();
        static_cast<void>(b.blocks(s));
        CHECK(b.firmware.log(0, 50, 30));
        for(unsigned round = 0; round != 2; ++round) {
            b.platform.core0.zeroInReset = true;
            b.platform.core0.resetBit    = bit;
            b.platform.core0.holdInReset();
            auto const run = [&](milliseconds time) {
                for(milliseconds t{}; t != time; t += milliseconds{1}) {
                    static_cast<void>(b.service.work());
                    b.platform.wait(milliseconds{1});
                }
                return b.blocks(s);
            };
            CHECK(run(milliseconds{900}).empty());
            CHECK_EQ(Bench::count(run(milliseconds{300}), RttChange::heldInReset), 1U);
            CHECK(run(milliseconds{20'000}).empty());
            b.platform.core0.releaseReset();
            auto const behind = run(milliseconds{20});
            CHECK_EQ(Bench::count(behind, RttChange::resetOver), 1U);
            CHECK_EQ(Bench::count(behind, RttChange::reinit), 0U);
            CHECK(counting(Bench::bytesOf(behind, 0, 50), 50, round == 0 ? 30 : 0));
        }
        test("and its boot is one");
        b.firmware.boot();
        CHECK(b.firmware.log(0, 0, 20));
        b.pumpBehindReset();
        auto const blocks = b.blocks(s);
        CHECK_EQ(Bench::count(blocks, RttChange::reinit), 1U);
        CHECK_EQ(Bench::count(blocks, RttChange::heldInReset)
                   + Bench::count(blocks, RttChange::resetOver),
                 0U);
    }

    // a client with the log open on a target that just booted, and everything it was told since
    struct Reading {
        Bench                 b{};
        std::uint8_t          s{begin(b)};
        std::vector<W::Block> all{};

        static std::uint8_t begin(Bench& b) {
            b.firmware.boot();
            return b.client("a");
        }

        Reading() {
            CHECK(b.openRtt(s) != nullptr);
            b.pump();
            static_cast<void>(b.blocks(s));
            CHECK(b.firmware.log(0, 0, 30));
            b.platform.core0.zeroInReset = true;
        }

        void run(milliseconds time) {
            for(milliseconds t{}; t != time; t += milliseconds{1}) {
                static_cast<void>(b.service.work());
                b.platform.wait(milliseconds{1});
            }
            std::ranges::move(b.blocks(s), std::back_inserter(all));
        }

        [[nodiscard]] unsigned told(RttChange what) const { return Bench::count(all, what); }
    };

    test("a target that goes off in a reset and comes back in one: neither was held");
    {
        Reading r;
        r.b.platform.core0.holdInReset();
        r.run(milliseconds{5});
        r.b.platform.target.absent = true;
        r.run(milliseconds{5000});
        r.b.platform.target.absent = false;
        r.run(milliseconds{50});
        r.b.platform.core0.releaseReset();
        r.run(milliseconds{50});
        CHECK_EQ(r.told(RttChange::heldInReset) + r.told(RttChange::resetOver), 0U);
        CHECK(counting(Bench::bytesOf(r.all, 0), 0, 30));
    }

    test("a core held whose link fails now and then: said once all the same");
    for(auto const down : {milliseconds{1}, milliseconds{300}}) {
        Reading r;
        r.b.platform.core0.holdInReset();
        for(unsigned i = 0; i != 10; ++i) {
            r.run(milliseconds{500});
            r.b.platform.busFaults = true;
            r.run(down);
            r.b.platform.busFaults = false;
        }
        CHECK_EQ(r.told(RttChange::heldInReset), 1U);
        CHECK_EQ(r.told(RttChange::resetOver), 0U);
        r.b.platform.core0.releaseReset();
        r.run(milliseconds{50});
        CHECK_EQ(r.told(RttChange::resetOver), 1U);
        CHECK(counting(Bench::bytesOf(r.all, 0), 0, 30));
    }

    test(
      "resets met far apart, no pass between them (a flashing, a full stream): none of them was "
      "held, however many");
    for(auto const more : {milliseconds{0}, milliseconds{1}, milliseconds{5000}}) {
        using Pump = RttPump<16 * 1024>;
        SwdSim::Ram ram{SimPlatform::ramBase, 0x8000};
        Firmware    firmware{ram};
        Looking     looking{Direct{ram}};
        firmware.boot();
        auto const pump = std::make_unique<Pump>();
        CHECK(pump->start(looking,
                          Pump::Opening{.block   = Firmware::block,
                                        .buffers = Firmware::buffers,
                                        .epoch   = Firmware::epoch,
                                        .core    = 0},
                          ProbeTime{1}));
        pump->stream().subscribe(0, true);
        ProbeTime  now{2};
        auto const pass = [&] {
            static_cast<void>(pump->pass(looking, Pump::Cap::none, now));
            looking.wait(Pump::hiddenGap + more);
            now += Pump::hiddenGap + more;
        };
        for(unsigned i = 0; i != 20; ++i) {
            looking.showsAt = looking.looks + 1;
            pass();
            CHECK(pump->hidden());
        }
        pass();
        CHECK(!pump->hidden());
        auto const     blocks = blocksOf(pump->stream(), 0);
        unsigned const held   = more == milliseconds{0} ? 1 : 0;
        CHECK_EQ(Bench::count(blocks, RttChange::heldInReset), held);
        CHECK_EQ(Bench::count(blocks, RttChange::resetOver), held);
    }

    test("one told as held that goes off: it is not out of its reset before it says so");
    {
        Reading r;
        r.b.platform.core0.holdInReset();
        r.run(milliseconds{1500});
        r.b.platform.target.absent = true;
        r.run(milliseconds{500});
        r.b.platform.target.absent = false;
        r.run(milliseconds{50});
        CHECK_EQ(r.told(RttChange::heldInReset), 1U);
        CHECK_EQ(r.told(RttChange::resetOver), 0U);
        r.b.platform.core0.releaseReset();
        r.run(milliseconds{50});
        CHECK_EQ(r.told(RttChange::resetOver), 1U);
    }

    test(
      "held with its memory there: no block is gone; a block that goes without a reset: no reset "
      "is told");
    for(bool const reset : {true, false}) {
        Reading r;
        r.b.platform.core0.zeroInReset = false;
        if(reset) {
            r.b.platform.core0.holdInReset();
        } else {
            for(std::uint32_t i = 0; i != Block::idBytes; i += 4) {
                r.b.platform.ram.setWord(Firmware::block + i, 0);
            }
        }
        r.run(milliseconds{1500});
        CHECK_EQ(r.told(RttChange::heldInReset), reset ? 1U : 0U);
        CHECK_EQ(r.told(RttChange::blockGone), reset ? 0U : 1U);
    }

    test(
      "held, told, the log closed and opened again behind it: the new session has no reset to end");
    {
        Reading r;
        r.b.platform.core0.holdInReset();
        r.run(milliseconds{1500});
        CHECK_EQ(r.told(RttChange::heldInReset), 1U);
        CHECK(r.b.reply<W::RttClosed>(r.s, W::RttClose{}) != nullptr);
        r.b.platform.core0.releaseReset();
        r.b.platform.wait(milliseconds{50});
        r.all.clear();
        CHECK(r.b.openRtt(r.s) != nullptr);
        r.run(milliseconds{50});
        CHECK_EQ(r.told(RttChange::heldInReset) + r.told(RttChange::resetOver), 0U);
        CHECK(counting(Bench::bytesOf(r.all, 0), 0, 30));
    }
}

// A reset takes a pass's read offset, and the last client closes before another pass finds it: the next client's
// session, on the same boot, has none of the bytes the first one had.
void closedInAReset() {
    test("a read offset the reset swallowed, its session closed: no byte twice in the next one");
    unsigned met   = 0;
    unsigned twice = 0;
    for(auto const bit : {ResetBit::again, ResetBit::whileHeld, ResetBit::once}) {
        for(unsigned at = 0; at != 3 * 200; ++at) {
            unsigned const from   = at / 3;
            unsigned const length = std::array{1U, 30U, 1'000U}[at % 3];
            Bench          b;
            b.firmware.boot();
            auto const s = b.client("a");
            CHECK(b.openRtt(s, false) != nullptr);
            CHECK(b.firmware.log(0, 0, 100));
            b.platform.core0.zeroInReset   = true;
            b.platform.core0.resetBit      = bit;
            unsigned accesses              = 0;
            b.platform.target.accessTimeOf = [&] {
                if(accesses == from) { b.platform.core0.holdInReset(); }
                if(accesses == from + length) { b.platform.core0.releaseReset(); }
                ++accesses;
                return 0U;
            };
            for(unsigned i = 0; i != 5 && accesses <= from; ++i) {
                static_cast<void>(b.service.work());
            }
            b.platform.target.accessTimeOf = {};
            b.platform.core0.releaseReset();
            auto got = Bench::bytesOf(b.blocks(s), 0);
            if(got.size() != 100 || b.firmware.readOffset(0) == 100) { continue; }
            ++met;
            b.service.close(s);
            auto const next = b.client("b");
            CHECK(b.openRtt(next) != nullptr);
            CHECK(b.firmware.log(0, 100, 20));
            b.pumpBehindReset();
            if(!counting(Bench::bytesOf(b.blocks(next), 0), 100, 20)) { ++twice; }
        }
    }
    CHECK(met != 0);
    CHECK_EQ(twice, 0U);
}

// A printer that reset the target itself, or flashed it, opens RTT before a pass has found the boot - the probe reads
// for another client, or went on with the session: it joins the new boot's session, not the one its log has already.
void opensBehindItsReset() {
    test("opened right behind a reset of its own, from the beginning: the new boot's session");
    for(bool const passed : {false, true}) {
        Bench      b;
        auto const other = b.client("other");
        b.firmware.boot();
        CHECK(b.openRtt(other) != nullptr);
        CHECK(b.firmware.log(0, 0, 50));
        b.pump();
        auto const printer = b.client("printer");
        CHECK(b.reply<W::Done>(printer,
                               W::Reset{.kind         = ResetKind::system,
                                        .haltAtVector = false,
                                        .low          = Millis{0},
                                        .before       = {}})
              != nullptr);
        if(passed) { static_cast<void>(b.service.work()); }
        b.firmware.boot();
        CHECK(b.firmware.log(0, 100, 20));
        auto from           = Bench::open();
        from.fromBeginning  = true;
        auto const* const o = b.reply<W::RttOpened>(printer, from);
        CHECK(o != nullptr && o->start == PlaceStart::record
              && o->epoch == b.platform.ram.word(Firmware::epoch));
        b.pump();
        CHECK(counting(Bench::bytesOf(b.blocks(printer), 0), 100, 20));
    }
}

// What the probe makes of resets it looks at: one held for long is one, two right behind each other are two, the rings
// read while one holds are not read whole, and an open that meets one has the boot's words all the same.
void resetsItLooksAt() {
    using std::chrono::milliseconds;
    test("a reset held for longer than a second one takes to come: one, told and counted");
    {
        Bench b;
        b.firmware.boot();
        auto const s = b.client("a");
        CHECK(b.openRtt(s) != nullptr);
        b.pump();
        auto const before            = b.service.resetsSeen();
        b.platform.core0.zeroInReset = true;
        b.platform.core0.holdInReset();
        for(unsigned i = 0; i != 20; ++i) {
            b.platform.wait(milliseconds{1});
            static_cast<void>(b.service.work());
        }
        CHECK_EQ(b.service.resetsSeen(), before + 1U);

        test("rings the core's reset hides are not drained whole");
        auto const* const hidden = b.reply<W::RttDrained>(s, W::RttDrain{});
        CHECK(hidden != nullptr && !hidden->complete);
        b.platform.core0.releaseReset();
        auto const* const whole = b.reply<W::RttDrained>(s, W::RttDrain{});
        CHECK(whole != nullptr && whole->complete);

        test("two resets within that time, the core seen out of the first: two");
        for(unsigned i = 0; i != 3; ++i) { static_cast<void>(b.service.work()); }
        auto const first = b.service.resetsSeen();
        for(unsigned i = 0; i != 2; ++i) {
            b.platform.core0.holdInReset();
            b.platform.core0.releaseReset();
            for(unsigned step = 0; step != 4; ++step) { static_cast<void>(b.service.work()); }
        }
        CHECK_EQ(b.service.resetsSeen(), first + 2U);
    }

    resetToldOnce();
    lookTakenByAnother();
    wordsOfTheSessionsBoot();
    heldInReset();
    closedInAReset();
    opensBehindItsReset();

    test("an open in a short reset: the boot's words with the session");
    unsigned without = 0;
    unsigned met     = 0;
    for(unsigned from = 0; from != 40; ++from) {
        Bench b;
        b.firmware.boot();
        constexpr std::uint32_t logged = 0x0008'0002U;
        b.platform.ram.setWord(Firmware::epoch + 4, logged);
        b.platform.ram.setWord(Firmware::epoch + 8, ~logged);
        b.platform.ram.setWord(Firmware::epoch + 12, 0x5566'7788U ^ 2U);
        b.platform.ram.setWord(Firmware::epoch + 16, 0x1122'3344U ^ 2U);
        BootWords const words{.logged = logged, .check = ~logged, .build = 0x1122'3344'5566'7788U};
        auto const      s              = b.client("a");
        b.platform.core0.zeroInReset   = true;
        unsigned accesses              = 0;
        b.platform.target.accessTimeOf = [&] {
            if(accesses == from) { b.platform.core0.holdInReset(); }
            if(accesses == from + 1) { b.platform.core0.releaseReset(); }
            ++accesses;
            return 0U;
        };
        auto const* const opened       = b.openRtt(s);
        b.platform.target.accessTimeOf = {};
        met += accesses > from + 1 ? 1U : 0U;
        if(opened == nullptr || opened->boots != words) { ++without; }
    }
    CHECK(met > 5);
    // (the one that lasts from the first look into the second: no words, the epoch alone)
    CHECK(without <= 1);
}

}   // namespace

int main() {
    resetAnswersZeros();
    resetsItLooksAt();
    resetAndSlowAccess();
    opening();
    bytesInOrder();
    twoClients();
    heldBack();
    stoodStill();
    heldTold();
    drainWithoutRoom();
    goesBy();
    drain();
    bootBehindAWildBuffer();
    closing();
    bothAwayTogether();
    resuming();
    awayReading();
    newcomerBehindTheKilled();
    placesGivenUp();
    awayReadingEnded();
    closedPlaceHoldsNobodyBack();
    awayPace();
    announcedWhileAway();
    readAfterPause();
    keptSessionAtAReset();
    fullStream();
    boots();
    downAndCore();
    pumpAlone();
    joining();
    joiningAtTheBeginning();
    haltingDebugAway();
    welcomeRun();
    followedPasses();
    passCounts();
    return Kvasir::Test::report();
}
