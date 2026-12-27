// CMSIS-DAP on the probe (src/kvasir_probe/core/CmsisDap.hpp) against the simulated platform: the commands as OpenOCD
// sends them (its init, the SWD connect out of a dormant port, DP and MEM-AP transfers with overrun detection off),
// WAIT and FAULT without a data phase, posted reads, blocks, sequences, the reset line, value match, the packets'
// edges (a 63-byte response, a 64-byte command in a stream, atomic commands, unknown ones), the bound of a packet - and
// the probe's own sessions beside the host: a printer's memory reads and RTT pump between its packets, DHCSR.S_RESET_ST
// for both, a flashing, the sessions' limit, the pins.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <kvasir/Swd/CortexM.hpp>
#include <kvasir_probe/core/CmsisDap.hpp>
#include <kvasir_probe/core/Service.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string_view>
#include <test_harness.hpp>
#include <uc_log/host_rtt/Rings.hpp>
#include <variant>
#include <vector>

namespace {

using namespace KvasirProbe;
namespace Scs   = Kvasir::Swd::Scs;
namespace Block = uc_log::host_rtt::Block;
namespace si    = mp_units::si;
using Kvasir::Test::test;

using Bytes = std::vector<std::uint8_t>;
using Name  = Kvasir::StaticString<Limit::name>;
using Dap   = CmsisDap<SimPlatform, 64, 1>;

constexpr std::uint32_t ram     = SimPlatform::ramBase;
constexpr std::uint32_t dpidr   = 0x4C01'3477;   // SimTarget's
constexpr std::uint32_t core0Ap = Kvasir::Swd::Rp2350::Ap::core0;
constexpr std::uint32_t apBank  = core0Ap | 0xD00U;   // SELECT for CSW, TAR, DRW of core 0's MEM-AP
constexpr std::uint32_t cswWord = 0xA380'0052;   // the port's fixed bits, a word, increment single
constexpr std::uint32_t cswByte = 0xA380'0050;   // a byte, increment single
constexpr std::uint32_t power   = 0x5000'0000;   // CDBGPWRUPREQ | CSYSPWRUPREQ, ORUNDETECT clear
constexpr std::uint32_t poweredUp = 0xF000'0000;

// The request bits (spec 6, DAP_Transfer) and the registers' A[3:2].
constexpr std::uint8_t apReq  = 0x01;
constexpr std::uint8_t rdReq  = 0x02;
constexpr std::uint8_t cswReg = 0x0;
constexpr std::uint8_t tarReg = 0x4;
constexpr std::uint8_t drwReg = 0xC;

void put32(Bytes&        b,
           std::uint32_t v) {
    auto const byte = [v](unsigned i) { return static_cast<std::uint8_t>(v >> (8U * i)); };
    b.insert(b.end(), {byte(0), byte(1), byte(2), byte(3)});
}

std::uint32_t get32(Bytes const& b,
                    std::size_t  at) {
    std::uint32_t v{};
    for(std::size_t i = 0; i != 4; ++i) { v |= std::uint32_t{b.at(at + i)} << (8U * i); }
    return v;
}

// A DAP_Transfer, built transfer by transfer.
struct Transfer {
    // room for a packet's transfers up front: gcc -O3 otherwise takes the 3-byte buffer of the initializer for the one
    // push_back writes into (-Warray-bounds, kvasir-build gcc-builds.md)
    Bytes bytes = [] {
        Bytes b;
        b.reserve(64);
        b.insert(b.end(), {0x05, 0x00, 0x00});
        return b;
    }();

    Transfer& read(bool         ap,
                   std::uint8_t address) {
        bytes.push_back(static_cast<std::uint8_t>((ap ? apReq : 0U) | rdReq | address));
        ++bytes[2];
        return *this;
    }

    Transfer& write(bool          ap,
                    std::uint8_t  address,
                    std::uint32_t value) {
        bytes.push_back(static_cast<std::uint8_t>((ap ? apReq : 0U) | address));
        put32(bytes, value);
        ++bytes[2];
        return *this;
    }

    Transfer& match(bool          ap,
                    std::uint8_t  address,
                    std::uint32_t value) {
        bytes.push_back(static_cast<std::uint8_t>((ap ? apReq : 0U) | rdReq | address | 0x10U));
        put32(bytes, value);
        ++bytes[2];
        return *this;
    }

    Transfer& mask(std::uint32_t value) {
        bytes.push_back(0x20);
        put32(bytes, value);
        ++bytes[2];
        return *this;
    }
};

// What a DAP_Transfer response says.
struct Transferred {
    std::uint8_t               count{};
    std::uint8_t               value{};
    std::vector<std::uint32_t> data{};
};

Transferred transferred(Bytes const& r) {
    Transferred t{};
    CHECK(r.size() >= 3 && r[0] == 0x05 && (r.size() - 3) % 4 == 0);
    if(r.size() < 3) { return t; }
    t.count = r[1];
    t.value = r[2];
    for(std::size_t at = 3; at + 4 <= r.size(); at += 4) { t.data.push_back(get32(r, at)); }
    return t;
}

// OpenOCD's sequences (src/jtag/swd.h), LSB first.
Bytes swj(unsigned                            bits,
          std::initializer_list<std::uint8_t> data) {
    Bytes b{0x12, static_cast<std::uint8_t>(bits == 256 ? 0 : bits)};
    b.insert(b.end(), data);
    return b;
}

Bytes const lineReset     = swj(64, {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00});
Bytes const jtagToSwd     = swj(136,
                                {0xff,
                                 0xff,
                                 0xff,
                                 0xff,
                                 0xff,
                                 0xff,
                                 0xff,
                                 0x9e,
                                 0xe7,
                                 0xff,
                                 0xff,
                                 0xff,
                                 0xff,
                                 0xff,
                                 0xff,
                                 0xff,
                                 0x00});
Bytes const jtagToDormant = swj(40, {0xff, 0x75, 0x77, 0x77, 0x67});
Bytes const dormantToSwd
  = swj(224, {0xff, 0x92, 0xf3, 0x09, 0x62, 0x95, 0x2d, 0x85, 0x86, 0xe9, 0xaf, 0xdd, 0xe3, 0xa2,
              0x0e, 0xbc, 0x19, 0xa0, 0xf1, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00});

Bytes clock(std::uint32_t hertz) {
    Bytes b{0x11};
    put32(b, hertz);
    return b;
}

Bytes pins(std::uint8_t output,
           std::uint8_t select) {
    Bytes b{0x10, output, select};
    put32(b, 0);
    return b;
}

Bytes transferConfigure(std::uint8_t  idle,
                        std::uint16_t waitRetry,
                        std::uint16_t matchRetry) {
    return Bytes{0x04,
                 idle,
                 static_cast<std::uint8_t>(waitRetry & 0xFFU),
                 static_cast<std::uint8_t>(waitRetry >> 8U),
                 static_cast<std::uint8_t>(matchRetry & 0xFFU),
                 static_cast<std::uint8_t>(matchRetry >> 8U)};
}

// The RTT side of a firmware that logs: a control block with one up ring in the simulated RAM (rtt_test.cpp has more).
struct Firmware {
    static constexpr std::uint32_t block = ram + 0x1000;
    static constexpr std::uint32_t epoch = ram + 0x0100;
    static constexpr std::uint32_t buf   = ram + 0x2000;
    static constexpr std::uint32_t size  = 1024;

    explicit Firmware(SwdSim::Ram& memory) : ram_{memory} {
        for(std::uint32_t i = 0; i != 16; ++i) {
            ram_.writeByte(block + i,
                           static_cast<std::uint8_t>(i < Block::id.size() ? Block::id[i] : '\0'));
        }
        ram_.setWord(block + Block::upCountAt, 1);
        ram_.setWord(block + Block::downCountAt, 0);
        auto const at = block + Block::descriptorAt(0);
        ram_.setWord(at + Block::nameField, 0);
        ram_.setWord(at + Block::bufferField, buf);
        ram_.setWord(at + Block::sizeField, size);
        ram_.setWord(at + Block::writeOffsetField, 0);
        ram_.setWord(at + Block::readOffsetField, 0);
        ram_.setWord(at + Block::flagsField, 0);
    }

    void log(std::uint8_t  from,
             std::uint32_t count) {
        auto const at = block + Block::descriptorAt(0);
        auto const wr = ram_.word(at + Block::writeOffsetField);
        for(std::uint32_t i = 0; i != count; ++i) {
            ram_.writeByte(buf + ((wr + i) % size), static_cast<std::uint8_t>(from + i));
        }
        ram_.setWord(at + Block::writeOffsetField, (wr + count) % size);
    }

    [[nodiscard]] std::uint32_t readOffset() const {
        return ram_.word(block + Block::descriptorAt(0) + Block::readOffsetField);
    }

    SwdSim::Ram& ram_;
};

// serve()'s output as a channel's buffer would take it, and the responses read back out of their headers.
struct Collect {
    std::vector<std::byte> bytes;
    std::size_t            most{std::size_t{64} * 1024};
    std::size_t            reserved{};

    [[nodiscard]] std::size_t room() const { return most - bytes.size(); }

    std::span<std::byte> reserve(std::size_t n) {
        reserved = bytes.size();
        bytes.resize(reserved + n);
        return std::span{bytes}.subspan(reserved);
    }

    void commit(std::size_t n) { bytes.resize(reserved + n); }

    // Every response, its header checked as OpenOCD's TCP backend checks it.
    [[nodiscard]] std::vector<Bytes> responses() const {
        std::vector<Bytes>         out;
        std::span<std::byte const> rest{bytes};
        while(!rest.empty()) {
            auto const header = Cmsis::Tcp::header(rest);
            CHECK(header.has_value());
            if(!header) { break; }
            CHECK_EQ(header->type, Cmsis::Tcp::response);
            CHECK_EQ(std::to_integer<unsigned>(rest[7]), 0U);
            Bytes response;
            for(auto const b : rest.subspan(Cmsis::Tcp::headerBytes, header->length)) {
                response.push_back(std::to_integer<std::uint8_t>(b));
            }
            out.push_back(response);
            rest = rest.subspan(Cmsis::Tcp::headerBytes + header->length);
        }
        return out;
    }
};

struct Bench {
    SimPlatform          platform{};
    Service<SimPlatform> service{platform};
    Dap                  dap{service, platform};
    W::Answer            answer{};
    std::uint32_t        tag{};
    Bytes                pending{};   // what the host sent and serve() has not taken yet (a queue)

    // ---- the host's side: one packet more in the stream, every response it brings
    std::vector<Bytes> packets(Bytes const& command) {
        pending.insert(pending.end(), command.begin(), command.end());
        Collect    out{};
        auto const served = dap.serve(std::as_bytes(std::span{pending}), Cmsis::Input::stream, out);
        CHECK(!served.broken);
        pending.erase(pending.begin(), pending.begin() + static_cast<std::ptrdiff_t>(served.taken));
        return out.responses();
    }

    Bytes ask(Bytes const& command) {
        auto const r = packets(command);
        CHECK_EQ(r.size(), 1U);
        return r.empty() ? Bytes{} : r.front();
    }

    Transferred transfer(Transfer const& t) { return transferred(ask(t.bytes)); }

    // OpenOCD's cmsis_dap_init (master d8e9ca8; the session scratchpad's report_openocd.md, section B), every answer
    // checked as OpenOCD checks it.
    void openocdInit() {
        auto const caps = ask({0x00, 0xF0});
        CHECK(caps.size() >= 3 && caps[0] == 0x00 && (caps[1] == 1 || caps[1] == 2)
              && (caps[2] & 0x01U) != 0);
        auto const version = ask({0x00, 0x04});
        CHECK(version.size() >= 2 && version[0] == 0x00 && version.size() == 2U + version[1]);
        auto const serial = ask({0x00, 0x03});
        CHECK(serial.size() >= 2 && serial[0] == 0x00 && serial.size() == 2U + serial[1]);
        CHECK((ask({0x02, 0x01}) == Bytes{0x02, 0x01}));
        CHECK((ask({0x00, 0xFF}) == Bytes{0x00, 0x02, 0x40, 0x00}));
        CHECK((ask({0x00, 0xFE}) == Bytes{0x00, 0x01, 0x01}));
        CHECK((ask(pins(0, 0)) == Bytes{0x10, 0x80}));   // nRESET not held
        CHECK((ask(clock(4'000'000)) == Bytes{0x11, 0x00}));
        CHECK((ask(transferConfigure(0, 64, 0)) == Bytes{0x04, 0x00}));
        CHECK((ask({0x13, 0x00})
               == Bytes{0x13, 0x00}));   // one turnaround, no data phase on WAIT/FAULT
        CHECK((ask({0x01, 0x00, 0x01}) == Bytes{0x01, 0x00}));
        CHECK((ask({0x01, 0x01, 0x01}) == Bytes{0x01, 0x00}));
    }

    // OpenOCD's SWD connect to a dormant port (adi_v5_swd.c swd_connect_single: JTAG-to-SWD, then through dormant),
    // and its DP setup: sticky flags cleared, SELECT, the power requested without ORUNDETECT and polled.
    void openocdConnect() {
        CHECK((ask(jtagToSwd) == Bytes{0x12, 0x00}));
        auto const silent = transfer(Transfer{}.read(false, 0x0));
        CHECK(silent.count == 0 && silent.value == 0x07);   // dormant: nobody drives the line
        CHECK((ask(jtagToDormant) == Bytes{0x12, 0x00}));
        CHECK((ask(dormantToSwd) == Bytes{0x12, 0x00}));
        CHECK(
          (ask(clock(4'000'000)) == Bytes{0x11, 0x00}));   // as OpenOCD does behind every sequence
        auto const id = transfer(Transfer{}.read(false, 0x0));
        CHECK(id.count == 1 && id.value == 1 && id.data == std::vector<std::uint32_t>{dpidr});
        auto const setup = transfer(
          Transfer{}.write(false, 0x0, 0x1E).write(false, 0x8, 0).write(false, 0x4, power));
        CHECK(setup.count == 3 && setup.value == 1);
        auto const status = transfer(Transfer{}.read(false, 0x4));
        CHECK(status.count == 1 && status.value == 1 && status.data.size() == 1);
        CHECK(!status.data.empty() && (status.data[0] & poweredUp) == poweredUp
              && (status.data[0] & 1U) == 0);
        CHECK(!platform.target.orunDetect);
    }

    // core 0's MEM-AP: a word access with the address incrementing, TAR at `address`
    void memAp(std::uint32_t target,
               std::uint32_t cswValue = cswWord) {
        auto const r = transfer(Transfer{}
                                  .write(false, 0x8, apBank)
                                  .write(true, cswReg, cswValue)
                                  .write(true, tarReg, target));
        CHECK(r.count == 3 && r.value == 1);
    }

    // ---- the probe's own sessions
    template<typename Request>
    W::Answer const& request(std::uint8_t   slot,
                             Request const& r) {
        service.handle(slot, W::Request{.tag = ++tag, .body = W::Body{r}}, answer);
        return answer;
    }

    template<typename R,
             typename Request>
    R const* reply(std::uint8_t   slot,
                   Request const& r) {
        auto const& a = request(slot, r);
        return a.result ? std::get_if<R>(&*a.result) : nullptr;
    }

    std::uint8_t client(char const* name) {
        auto const slot = service.open().value_or(0);
        W::Hello   hello{};
        hello.client = Name{std::string_view{name}};
        CHECK(reply<W::Welcome>(slot, hello) != nullptr);
        CHECK(
          reply<W::Attached>(
            slot,
            W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
        return slot;
    }

    std::optional<std::uint32_t> readWord(std::uint8_t  slot,
                                          std::uint32_t address) {
        W::Access access{};
        access.ops.push_back(AccessOp{.kind = AccessKind::read, .address = address, .size = 4});
        auto const* const accessed = reply<W::Accessed>(slot, access);
        if(accessed == nullptr || accessed->data.size() != 4) { return std::nullopt; }
        std::uint32_t v{};
        for(std::size_t i = 0; i != 4; ++i) {
            v |= std::to_integer<std::uint32_t>(accessed->data[i]) << (8U * i);
        }
        return v;
    }

    std::vector<Service<SimPlatform>::Event> events() {
        std::vector<Service<SimPlatform>::Event> out;
        service.drainEvents([&](Service<SimPlatform>::Event const& e) { out.push_back(e); });
        return out;
    }
};

bool sessionEvent(std::vector<Service<SimPlatform>::Event> const& events,
                  SessionChange                                   what) {
    return std::ranges::any_of(events, [&](Service<SimPlatform>::Event const& e) {
        auto const* const body = std::get_if<W::SessionEvent>(&e.body);
        return body != nullptr && body->what == what
            && std::string_view{body->client} == Cmsis::sessionName;
    });
}

bool resetSeen(std::vector<Service<SimPlatform>::Event> const& events) {
    return std::ranges::any_of(events, [](Service<SimPlatform>::Event const& e) {
        auto const* const body = std::get_if<W::TargetEvent>(&e.body);
        return body != nullptr && body->what == TargetChange::resetSeen;
    });
}

// ---- the cases
void info() {
    test(
      "DAP_Info: strings with their terminator, capabilities, packet size and count, an unknown "
      "ID");
    Bench      b;
    auto const string = [&](std::uint8_t id) {
        auto const r = b.ask({0x00, id});
        CHECK(r.size() >= 3 && r[0] == 0x00 && r.size() == 2U + r[1] && r.back() == 0);
        return r.size() >= 3 ? std::string(r.begin() + 2, r.end() - 1) : std::string{};
    };
    CHECK(string(0x01) == std::string{"Kvasir"});
    CHECK(string(0x02) == std::string{"Kvasir probe CMSIS-DAP"});
    CHECK(string(0x03)
          == std::string{"51000001"});   // the USB serial number's text of SimProduct's serial
    CHECK(string(0x04) == std::string{"2.1.2"});
    CHECK(string(0x09) == std::string{b.platform.build()});
    CHECK((b.ask({0x00, 0xF0}) == Bytes{0x00, 0x01, 0x11}));   // SWD, atomic commands
    CHECK((b.ask({0x00, 0x05}) == Bytes{0x00, 0x00}));         // no target device known
    CHECK((b.ask({0x00, 0xFD}) == Bytes{0x00, 0x00}));         // no SWO
    CHECK((CmsisDap<SimPlatform, 1024, 4>{b.service, b.platform}.connected() == false));
    // A string cut to the packet ends one byte short of it: pyOCD asks DAP_Info before it knows the packet size
    // and reads 512 bytes, which on USB only a short packet ends. Seven vendor strings in one DAP_ExecuteCommands:
    // 2 + 6 * 9 bytes, and the seventh would fill the packet's last 8 bytes whole.
    Bytes seven{0x7F, 7};
    for(unsigned i = 0; i != 7; ++i) { seven.insert(seven.end(), {0x00, 0x01}); }
    auto const cut = b.ask(seven);
    CHECK(cut.size() < 64U && cut.size() >= 2 && cut[1] == 7);
    if(cut.size() >= 2) { CHECK_EQ(cut[cut.size() - 1], 0U); }   // the cut string still ends
}

void openocd() {
    test(
      "OpenOCD's init and connect: every answer it checks, a dormant port woken, ORUNDETECT left "
      "clear");
    Bench b;
    b.openocdInit();
    CHECK_EQ(b.platform.speed().numerical_value_in(si::kilo<si::hertz>), 4000U);
    b.openocdConnect();
    CHECK_EQ(b.platform.target.protocolErrors, 0U);
    CHECK_EQ(b.platform.target.wakeUps, 1U);
    CHECK((b.ask({0x03}) == Bytes{0x03, 0x00}));
    CHECK(!b.dap.connected());
}

void memory() {
    test("MEM-AP: CSW, TAR, DRW reads and writes, posted reads resolved in request order");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    for(std::uint32_t i = 0; i != 8; ++i) {
        b.platform.ram.setWord(ram + 0x100 + (4 * i), 0x1111'0000U + i);
    }
    b.memAp(ram + 0x100);
    auto const r = b.transfer(
      Transfer{}.read(true, drwReg).read(true, drwReg).read(false, 0x4).read(true, drwReg));
    CHECK(r.count == 4 && r.value == 1 && r.data.size() == 4);
    if(r.data.size() == 4) {
        CHECK_EQ(r.data[0], 0x1111'0000U);
        CHECK_EQ(r.data[1], 0x1111'0001U);
        CHECK((r.data[2] & poweredUp) == poweredUp);   // CTRL/STAT between them
        CHECK_EQ(r.data[3], 0x1111'0002U);
    }
    // writes, the last checked by RDBUFF; then read back from TAR again
    auto const w = b.transfer(Transfer{}
                                .write(true, tarReg, ram + 0x200)
                                .write(true, drwReg, 0xCAFE'0001)
                                .write(true, drwReg, 0xCAFE'0002));
    CHECK(w.count == 3 && w.value == 1 && w.data.empty());
    CHECK_EQ(b.platform.ram.word(ram + 0x200), 0xCAFE'0001U);
    CHECK_EQ(b.platform.ram.word(ram + 0x204), 0xCAFE'0002U);
    // a byte access: the byte lane of its address (C2.2.6)
    b.memAp(ram + 0x201, cswByte);
    auto const byte = b.transfer(Transfer{}.read(true, drwReg));
    CHECK(byte.count == 1 && byte.data.size() == 1 && !byte.data.empty()
          && ((byte.data[0] >> 8U) & 0xFFU) == 0x00U);
    // a read of the AP after its own TAR: AP register reads give the register's value
    auto const regs = b.transfer(Transfer{}.read(true, tarReg).read(true, cswReg));
    CHECK(regs.count == 2 && regs.data.size() == 2 && !regs.data.empty()
          && regs.data[0] == ram + 0x202);
    CHECK_EQ(b.platform.target.protocolErrors, 0U);
}

void responseEdges() {
    test(
      "a 63-byte response, a 64-byte command in a stream with no short packet behind it, a block "
      "each way");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    for(std::uint32_t i = 0; i != 32; ++i) {
        b.platform.ram.setWord(ram + 0x400 + (4 * i), 0xB000'0000U + i);
    }
    b.memAp(ram + 0x400);
    Transfer fifteen{};
    for(unsigned i = 0; i != 15; ++i) { fifteen.read(true, drwReg); }
    auto const r = b.ask(fifteen.bytes);
    CHECK_EQ(r.size(), 63U);
    auto const t = transferred(r);
    CHECK(t.count == 15 && t.value == 1 && t.data.size() == 15 && !t.data.empty()
          && t.data.back() == 0xB000'000EU);
    // 12 writes and a read: 3 + 60 + 1 = 64 bytes, then DAP_Info packet count, in two pieces of a stream
    Transfer sixtyFour{};
    sixtyFour.write(true, tarReg, ram + 0x600);
    for(std::uint32_t i = 0; i != 11; ++i) { sixtyFour.write(true, drwReg, 0xD000'0000U + i); }
    sixtyFour.read(true, drwReg);
    CHECK_EQ(sixtyFour.bytes.size(), 64U);
    Bytes stream = sixtyFour.bytes;
    stream.insert(stream.end(), {0x00, 0xFE});
    Collect    collect{};
    auto const bytes = std::as_bytes(std::span{stream});
    CHECK_EQ(b.dap.serve(bytes.first(40), Cmsis::Input::stream, collect).taken,
             0U);   // not whole yet
    CHECK(collect.bytes.empty());
    // no room for a response: nothing carried out, nothing taken
    Collect full{.bytes = {}, .most = Dap::responseBytes - 1, .reserved = 0};
    CHECK_EQ(b.dap.serve(bytes, Cmsis::Input::stream, full).taken, 0U);
    CHECK_EQ(b.dap.serve(bytes, Cmsis::Input::stream, collect).taken, stream.size());
    auto const out = collect.responses();
    CHECK_EQ(out.size(), 2U);
    if(out.size() == 2) {
        auto const written = transferred(out[0]);
        CHECK(written.count == 13 && written.value == 1 && written.data.size() == 1);
        CHECK((out[1] == Bytes{0x00, 0x01, 0x01}));
    }
    CHECK_EQ(b.platform.ram.word(ram + 0x600 + (4 * 10)), 0xD000'000AU);
    // DAP_TransferBlock: 14 words read (4 + 56 bytes), 14 written (5 + 56)
    b.memAp(ram + 0x400);
    Bytes const read14{0x06, 0x00, 14, 0x00, static_cast<std::uint8_t>(apReq | rdReq | drwReg)};
    auto const  block = b.ask(read14);
    CHECK(block.size() == 60 && block[1] == 14 && block[2] == 0 && block[3] == 1);
    if(block.size() == 60) {
        for(std::uint32_t i = 0; i != 14; ++i) {
            CHECK_EQ(get32(block, 4 + (4 * i)), 0xB000'0000U + i);
        }
    }
    b.memAp(ram + 0x800);
    Bytes write14{0x06, 0x00, 14, 0x00, static_cast<std::uint8_t>(apReq | drwReg)};
    for(std::uint32_t i = 0; i != 14; ++i) { put32(write14, 0xE000'0000U + i); }
    CHECK((b.ask(write14) == Bytes{0x06, 14, 0x00, 0x01}));
    CHECK_EQ(b.platform.ram.word(ram + 0x800 + (4 * 13)), 0xE000'000DU);
    // 15 words fill the packet (4 + 60); 16 would not fit: not carried out
    Bytes const read15{0x06, 0x00, 15, 0x00, static_cast<std::uint8_t>(apReq | rdReq | drwReg)};
    CHECK_EQ(b.ask(read15).size(), 64U);
    Bytes const read16{0x06, 0x00, 16, 0x00, static_cast<std::uint8_t>(apReq | rdReq | drwReg)};
    CHECK((b.ask(read16) == Bytes{0xFF}));
}

void waitAndFault() {
    test(
      "WAIT without ORUNDETECT: no data phase, tried again, the line in step; WAIT retry spent; "
      "FAULT; ABORT");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    for(std::uint32_t i = 0; i != 4; ++i) {
        b.platform.ram.setWord(ram + 0x100 + (4 * i), 0x7000'0000U + i);
    }
    b.memAp(ram + 0x100);
    b.platform.target.accessTime = 300;   // longer than a transfer: the next access waits
    auto const waits             = b.platform.target.waits;
    auto const r = b.transfer(Transfer{}.read(true, drwReg).read(true, drwReg).read(true, drwReg));
    CHECK(r.count == 3 && r.value == 1
          && r.data == (std::vector<std::uint32_t>{0x7000'0000U, 0x7000'0001U, 0x7000'0002U}));
    CHECK(b.platform.target.waits > waits);
    CHECK_EQ(b.platform.target.protocolErrors, 0U);
    // no retries left: the WAIT reported, the transfers that succeeded counted
    CHECK((b.ask(transferConfigure(0, 0, 0)) == Bytes{0x04, 0x00}));
    auto const spent = b.transfer(
      Transfer{}.write(true, tarReg, ram + 0x100).read(true, drwReg).read(true, drwReg));
    CHECK_EQ(
      spent.count,
      1U);   // the TAR write is an access of the port's too (SimTarget): the read behind it WAITs
    CHECK_EQ(spent.value, 2U);
    CHECK(spent.data.empty());
    CHECK_EQ(b.platform.target.protocolErrors, 0U);
    // FAULT: an address nothing answers at; STICKYERR, then every access FAULT until ABORT clears it
    b.platform.target.accessTime = 0;
    CHECK((b.ask(transferConfigure(0, 64, 0)) == Bytes{0x04, 0x00}));
    auto const fault = b.transfer(Transfer{}.write(true, tarReg, 0x1000'0000U).read(true, drwReg));
    CHECK(fault.count == 2 && fault.value == 4 && fault.data.empty());
    CHECK(b.platform.target.stickyErr);
    Bytes abort{0x08, 0x00};
    put32(abort, 0x04);   // STKERRCLR
    CHECK((b.ask(abort) == Bytes{0x08, 0x00}));
    CHECK(!b.platform.target.stickyErr);
    auto const again = b.transfer(Transfer{}.read(false, 0x0));
    CHECK(again.count == 1 && again.value == 1);
    CHECK_EQ(b.platform.target.protocolErrors, 0U);
}

void dataPhase() {
    test(
      "DAP_SWD_Configure: the data phase as asked; with it clocked and ORUNDETECT clear a WAIT "
      "desyncs the port");
    Bench b;
    b.openocdInit();
    CHECK((b.ask({0x13, 0x01}) == Bytes{0x13, 0xFF}));   // two turnaround cycles: not the Phy's
    CHECK((b.ask({0x13, 0x08}) == Bytes{0x13, 0xFF}));
    CHECK((b.ask({0x13, 0x04})
           == Bytes{0x13, 0x00}));   // always: what a host with ORUNDETECT set wants
    b.openocdConnect();
    b.memAp(ram + 0x100);
    b.platform.target.accessTime = 300;
    auto const r                 = b.transfer(Transfer{}.read(true, drwReg).read(true, drwReg));
    CHECK(r.value != 1);
    CHECK(b.platform.target.protocolErrors
          != 0U);   // the oracle: the data phase must follow the port's ORUNDETECT
}

void sequences() {
    test(
      "DAP_SWJ_Sequence: line reset, JTAG-to-SWD, dormant-to-SWD 224 bits, 256 as 0; without a "
      "session refused");
    Bench b;
    CHECK((b.ask(lineReset) == Bytes{0x12, 0xFF}));   // no DAP_Connect
    b.openocdInit();
    auto const dormant = b.platform.target.lineResets;
    CHECK((b.ask(lineReset) == Bytes{0x12, 0x00}));
    CHECK_EQ(b.platform.target.lineResets, dormant);   // a dormant port does not see one
    CHECK_EQ(b.platform.target.wakeUps, 0U);
    CHECK((b.ask(jtagToDormant) == Bytes{0x12, 0x00}));
    CHECK((b.ask(dormantToSwd) == Bytes{0x12, 0x00}));
    CHECK_EQ(b.platform.target.wakeUps, 1U);
    auto const resets = b.platform.target.lineResets;
    CHECK((b.ask(lineReset) == Bytes{0x12, 0x00}));
    CHECK_EQ(b.platform.target.lineResets, resets + 1);
    auto const id = b.transfer(Transfer{}.read(false, 0x0));
    CHECK(id.count == 1 && id.value == 1);
    auto const before = b.platform.target.elapsed();
    Bytes      full{0x12, 0x00};
    full.insert(full.end(), 32, 0x00);
    CHECK((b.ask(full) == Bytes{0x12, 0x00}));
    CHECK_EQ(b.platform.target.elapsed() - before, 256U);
    // DAP_SWD_Sequence: output only (a line reset), one input piece alone (refused)
    Bytes swdReset{0x1D, 0x01, 0x00};   // 64 cycles
    swdReset.insert(swdReset.end(), {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00});
    CHECK((b.ask(swdReset) == Bytes{0x1D, 0x00}));
    CHECK_EQ(b.platform.target.lineResets, resets + 2);
    CHECK((b.ask({0x1D, 0x01, 0x88}) == Bytes{0x1D, 0xFF}));
}

void targetSelect() {
    test(
      "DAP_SWD_Sequence: OpenOCD's multidrop TARGETSEL (out 8, in 5, out 33), its data clocked "
      "whatever the ACK");
    Bench b;
    b.openocdInit();
    CHECK((b.ask(dormantToSwd) == Bytes{0x12, 0x00}));
    CHECK((b.ask(lineReset) == Bytes{0x12, 0x00}));
    std::uint32_t const id = 0x0100'2927;   // an RP2350's TARGETSEL (DLPIDR TINSTANCE 0, DS 3.5.1)
    Bytes               select{0x1D, 0x03, 0x08, 0x99, 0x85, 0x21};
    put32(select, id);
    select.push_back(static_cast<std::uint8_t>(std::popcount(id) & 1));
    CHECK((b.ask(select)
           == Bytes{0x1D, 0x00, 0x1F}));   // nobody drives the response: the pull-up's ones
    CHECK(b.platform.target.targetSelected == id);
    auto const r = b.transfer(Transfer{}.read(false, 0x0));
    CHECK(r.count == 1 && r.value == 1);
}

void resetLine() {
    test(
      "DAP_SWJ_Pins: nRESET held and let go through the platform, told as a reset of the host's; "
      "read back");
    Bench b;
    // no session: driven all the same (reference firmware; a connect under reset asserts before DAP_Connect), told
    // from nobody; a connection that ends lets it go
    CHECK((b.ask(pins(0x00, 0x80)) == Bytes{0x10, 0x00}));
    CHECK(sessionEvent(b.events(), SessionChange::resetBegin));
    b.dap.close();
    CHECK_EQ(b.platform.linePulses, 1U);
    CHECK(sessionEvent(b.events(), SessionChange::resetEnd));
    // held before DAP_Connect, kept through it, let go by the host
    CHECK((b.ask(pins(0x00, 0x80)) == Bytes{0x10, 0x00}));
    CHECK((b.ask({0x02, 0x01}) == Bytes{0x02, 0x01}));
    CHECK_EQ(b.platform.linePulses, 1U);
    CHECK((b.ask(pins(0x80, 0x80)) == Bytes{0x10, 0x80}));
    CHECK_EQ(b.platform.linePulses, 2U);
    CHECK((b.ask({0x03}) == Bytes{0x03, 0x00}));
    b.platform.linePulses = 0;
    b.openocdInit();
    b.openocdConnect();
    b.events();
    CHECK((b.ask(pins(0x00, 0x80)) == Bytes{0x10, 0x00}));
    CHECK((b.ask(pins(0x00, 0x00)) == Bytes{0x10, 0x00}));   // nothing selected: as it is
    CHECK_EQ(b.platform.linePulses, 0U);
    CHECK((b.ask(pins(0x80, 0x80)) == Bytes{0x10, 0x80}));
    CHECK_EQ(b.platform.linePulses, 1U);
    CHECK(!b.platform.target.answering());   // the chip's reset: the port dormant again
    auto const events = b.events();
    CHECK(sessionEvent(events, SessionChange::resetBegin));
    CHECK(sessionEvent(events, SessionChange::resetEnd));
    // held at the disconnect: let go with the pins
    CHECK((b.ask(pins(0x00, 0x80)) == Bytes{0x10, 0x00}));
    CHECK((b.ask({0x03}) == Bytes{0x03, 0x00}));
    CHECK_EQ(b.platform.linePulses, 2U);
}

void match() {
    test("value match: the mask, a match, a mismatch after Match Retry reads, a DP poll");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    CHECK((b.ask(transferConfigure(0, 64, 3)) == Bytes{0x04, 0x00}));
    b.platform.ram.setWord(ram + 0x300, 0x0000'1234);
    b.memAp(ram + 0x300, cswWord & ~0x30U);   // the address stays
    auto const hit = b.transfer(Transfer{}.mask(0xFF00).match(true, drwReg, 0x1200));
    CHECK(hit.count == 2 && hit.value == 1 && hit.data.empty());
    auto const reads = b.platform.port0.memoryReads;
    auto const miss  = b.transfer(Transfer{}.match(true, drwReg, 0x5600).read(false, 0x0));
    CHECK(miss.count == 0 && miss.value == 0x11 && miss.data.empty());
    CHECK_EQ(b.platform.port0.memoryReads - reads, 1U + 4U);   // posted, then Match Retry + 1 reads
    auto const poll
      = b.transfer(Transfer{}.mask(poweredUp).match(false, 0x4, poweredUp).read(false, 0x0));
    CHECK(poll.count == 3 && poll.value == 1 && poll.data == std::vector<std::uint32_t>{dpidr});
}

void commands() {
    test(
      "the rest: unknown commands, before DAP_Connect, Delay, ResetTarget, HostStatus, Clock 0, "
      "atomic commands");
    Bench b;
    CHECK((b.ask({0x55}) == Bytes{0xFF}));
    CHECK((b.ask({0x14, 0x01, 0x01, 0x00}) == Bytes{0xFF}));   // JTAG
    CHECK((b.ask({0x80}) == Bytes{0xFF}));                     // a vendor command
    CHECK((b.ask({0x02, 0x02}) == Bytes{0x02, 0x00}));         // JTAG port: failed
    CHECK((b.ask(Transfer{}.read(false, 0x0).bytes) == Bytes{0x05, 0x00, 0x00}));
    CHECK((b.ask({0x06, 0x00, 0x01, 0x00, 0x02}) == Bytes{0x06, 0x00, 0x00, 0x00}));
    CHECK((b.ask({0x0A}) == Bytes{0x0A, 0x00, 0x00}));
    CHECK((b.ask({0x01, 0x02, 0x01}) == Bytes{0x01, 0xFF}));
    CHECK((b.ask(clock(0)) == Bytes{0x11, 0xFF}));
    CHECK(b.packets({0x07}).empty());   // DAP_TransferAbort: no response
    auto const before = b.platform.now();
    CHECK((b.ask({0x09, 0xE8, 0x03}) == Bytes{0x09, 0x00}));   // 1000 us
    CHECK(b.platform.now() - before >= std::chrono::microseconds{1000});
    // DAP_ExecuteCommands: SWJ_Pins, Delay, SWJ_Pins (spec 6's example)
    Bytes execute{0x7F, 0x03};
    for(auto const& c :
        {
          pins(0x80, 0x00),
          Bytes{0x09, 0x01, 0x00},
          pins(0x80, 0x00)
    })
    {
        execute.insert(execute.end(), c.begin(), c.end());
    }
    CHECK((b.ask(execute) == Bytes{0x7F, 0x03, 0x10, 0x80, 0x09, 0x00, 0x10, 0x80}));
    // DAP_QueueCommands: no response until a packet that is not one, then each as 0x7F
    Bytes queue{0x7E, 0x02};
    for(auto const& c :
        {
          Bytes{0x00, 0xFE},
          Bytes{0x09, 0x01, 0x00}
    })
    {
        queue.insert(queue.end(), c.begin(), c.end());
    }
    CHECK(b.packets(queue).empty());
    auto const answered = b.packets({0x00, 0xFF});
    CHECK_EQ(answered.size(), 2U);
    if(answered.size() == 2) {
        CHECK((answered[0] == Bytes{0x7F, 0x02, 0x00, 0x01, 0x01, 0x09, 0x00}));
        CHECK((answered[1] == Bytes{0x00, 0x02, 0x40, 0x00}));
    }
    // measured: a command split anywhere, an unknown one in a stream
    for(std::size_t cut = 0; cut != execute.size(); ++cut) {
        auto const length = Cmsis::measure(std::as_bytes(std::span{execute}).first(cut), 64);
        CHECK(length.state == Cmsis::Length::State::partial);
    }
    CHECK((Cmsis::measure(std::as_bytes(std::span{execute}), 64)
           == Cmsis::Length{Cmsis::Length::State::complete, execute.size()}));
    Bytes const nested{0x7F, 0x01, 0x7F, 0x00};
    CHECK(Cmsis::measure(std::as_bytes(std::span{nested}), 64).state
          == Cmsis::Length::State::unknown);
    Bytes const huge{0x06, 0x00, 0xFF, 0xFF, 0x00};   // 65535 writes
    CHECK(Cmsis::measure(std::as_bytes(std::span{huge}), 64).state
          == Cmsis::Length::State::tooLong);
    Collect     out{};
    Bytes const junk{0x55, 0x00, 0xFE};
    CHECK_EQ(b.dap.serve(std::as_bytes(std::span{junk}), Cmsis::Input::stream, out).taken,
             junk.size());
    CHECK((out.responses() == std::vector<Bytes>{Bytes{0xFF}}));
    // a queue as long as the host may have in flight (PacketCount 1) is carried out without its end
    Collect two{};
    Bytes   queues = queue;
    queues.insert(queues.end(), queue.begin(), queue.end());
    CHECK_EQ(b.dap.serve(std::as_bytes(std::span{queues}), Cmsis::Input::stream, two).taken,
             queues.size());
    CHECK_EQ(two.responses().size(), 2U);
}

void framed() {
    test(
      "OpenOCD's TCP framing: a header in front of every packet both ways, a packet split "
      "anywhere, "
      "1024-byte packets, a header that is none");
    using TcpDap = CmsisDap<SimPlatform, 1024, 4>;
    Bench      b;
    TcpDap     dap{b.service, b.platform};
    auto const frame = [](Bytes const& payload) {
        std::array<std::byte, Cmsis::Tcp::headerBytes> header{};
        Cmsis::Tcp::write(header, static_cast<std::uint16_t>(payload.size()), Cmsis::Tcp::request);
        Bytes f;
        for(auto const h : header) { f.push_back(std::to_integer<std::uint8_t>(h)); }
        f.insert(f.end(), payload.begin(), payload.end());
        return f;
    };
    CHECK(
      (frame({0x00, 0xFF}) == Bytes{0x44, 0x41, 0x50, 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0xFF}));
    Bytes stream;
    for(auto const& p :
        {
          Bytes{0x00, 0xFF},
          Bytes{0x00, 0xFE},
          Bytes{0x02, 0x01},
          Bytes{0x07}
    })
    {
        auto const f = frame(p);
        stream.insert(stream.end(), f.begin(), f.end());
    }
    // every cut of the stream: what is taken is whole packets, and the responses are the same
    for(std::size_t cut = 0; cut <= stream.size(); ++cut) {
        TcpDap     d{b.service, b.platform};
        Collect    out{};
        auto const bytes = std::as_bytes(std::span{stream});
        auto const first = d.serve(bytes.first(cut), Cmsis::Input::framed, out);
        CHECK(!first.broken);
        auto const second = d.serve(bytes.subspan(first.taken), Cmsis::Input::framed, out);
        CHECK(!second.broken);
        CHECK_EQ(first.taken + second.taken, stream.size());
        CHECK((out.responses()
               == std::vector<Bytes>{
                 Bytes{0x00, 0x02, 0x00, 0x04},
                 Bytes{0x00, 0x01, 0x04},
                 Bytes{0x02, 0x01}
        }));   // TransferAbort: none
        d.close();
    }
    // the port woken by a host on USB, which then lets it go; the TCP host's 1024-byte packets: DAP_TransferBlock of
    // 255 DPIDR reads, 4 + 1020 bytes back
    b.openocdInit();
    b.openocdConnect();
    CHECK((b.ask({0x03}) == Bytes{0x03, 0x00}));
    auto const ask = [&](Bytes const& payload) {
        Collect    o{};
        auto const f = frame(payload);
        CHECK_EQ(dap.serve(std::as_bytes(std::span{f}), Cmsis::Input::framed, o).taken, f.size());
        auto const r = o.responses();
        CHECK_EQ(r.size(), 1U);
        return r.empty() ? Bytes{} : r.front();
    };
    CHECK((ask({0x00, 0xFF}) == Bytes{0x00, 0x02, 0x00, 0x04}));
    CHECK((ask({0x02, 0x01}) == Bytes{0x02, 0x01}));
    auto const id = transferred(ask(Transfer{}.read(false, 0x0).bytes));
    CHECK(id.count == 1 && id.value == 1 && id.data == std::vector<std::uint32_t>{dpidr});
    Bytes const block{0x06, 0x00, 0xFF, 0x00, rdReq};
    auto const  blockAnswer = ask(block);
    CHECK_EQ(blockAnswer.size(), 4U + (4U * 255U));
    CHECK(blockAnswer.size() >= 8 && get32(blockAnswer, blockAnswer.size() - 4) == dpidr);
    CHECK((ask({0x03}) == Bytes{0x03, 0x00}));
    // a header that is none: broken at once, before 8 bytes are there
    Collect     o{};
    Bytes const stranger{0x47, 0x45, 0x54};   // "GET"
    CHECK(dap.serve(std::as_bytes(std::span{stranger}), Cmsis::Input::framed, o).broken);
    auto wrongType = frame({0x00, 0xFF});
    wrongType[6]   = Cmsis::Tcp::response;
    CHECK(dap.serve(std::as_bytes(std::span{wrongType}), Cmsis::Input::framed, o).broken);
    Bytes tooLong = frame({});
    tooLong[4]    = 0x01;
    tooLong[5]    = 0x04;   // 1025 bytes
    CHECK(dap.serve(std::as_bytes(std::span{tooLong}), Cmsis::Input::framed, o).broken);
    CHECK(o.bytes.empty());
    // a payload shorter than its command says (no ID, a sequence without its bits, a block's words missing), and an
    // empty one: 0xFF, just that packet taken, nothing read past it - the next packet is answered as usual
    for(auto const& shortPayload :
        {
          Bytes{0x00},
          Bytes{0x12, 0x00},
          Bytes{0x06, 0x00, 0xFF, 0xFF, 0x00},
          Bytes{}
    })
    {
        auto stream2 = frame(shortPayload);
        auto next    = frame({0x00, 0xFE});
        stream2.insert(stream2.end(), next.begin(), next.end());
        Collect    c{};
        auto const served = dap.serve(std::as_bytes(std::span{stream2}), Cmsis::Input::framed, c);
        CHECK(!served.broken);
        CHECK_EQ(served.taken, stream2.size());
        CHECK((c.responses()
               == std::vector<Bytes>{
                 Bytes{0xFF},
                 Bytes{0x00, 0x01, 0x04}
        }));
    }
    // a queue in front of input that is no packet: the queue is carried out and answered, then the connection ends
    // (it waited for ever before)
    {
        TcpDap d{b.service, b.platform};
        auto   queued = frame({0x7E, 0x01, 0x00, 0xFE});
        queued.insert(queued.end(), stranger.begin(), stranger.end());
        Collect    c{};
        auto const served = d.serve(std::as_bytes(std::span{queued}), Cmsis::Input::framed, c);
        CHECK(served.broken);
        CHECK((c.responses()
               == std::vector<Bytes>{
                 Bytes{0x7F, 0x01, 0x00, 0x01, 0x04}
        }));
    }
}

void bounded() {
    test(
      "a packet ends within packetTime: a target busy for ever with 65535 WAIT retries, a match "
      "that never comes, "
      "Delays that add up");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    b.memAp(ram + 0x100, cswWord & ~0x30U);
    CHECK((b.ask(clock(1'000'000)) == Bytes{0x11, 0x00}));   // the slowest wire: every try counts
    CHECK((b.ask(transferConfigure(255, 0xFFFF, 0xFFFF)) == Bytes{0x04, 0x00}));
    auto const bound
      = std::chrono::duration_cast<ProbeTime>(Cmsis::packetTime) + std::chrono::milliseconds{2};
    b.platform.target.accessTime = 1'000'000'000;
    auto       start             = b.platform.now();
    auto const busy              = b.transfer(Transfer{}.read(true, drwReg).read(true, drwReg));
    CHECK(busy.value == 2 && busy.count == 1);
    CHECK(b.platform.now() - start < bound);
    b.platform.target.accessTime = 0;
    Bytes abort{0x08, 0x00};
    put32(abort, 0x01);   // DAPABORT: the access dropped
    CHECK((b.ask(abort) == Bytes{0x08, 0x00}));
    start           = b.platform.now();
    auto const miss = b.transfer(Transfer{}.match(true, drwReg, 0xFFFF'FFFF));
    CHECK(miss.count == 0 && (miss.value & 0x07U) == 2);   // stopped at the deadline: WAIT
    CHECK(b.platform.now() - start < bound);
    Bytes delays{0x7F, 20};
    for(unsigned i = 0; i != 20; ++i) { delays.insert(delays.end(), {0x09, 0xFF, 0xFF}); }
    start = b.platform.now();
    CHECK_EQ(b.ask(delays).size(), 2U + (20U * 2U));
    CHECK(b.platform.now() - start < bound);
}

void besidePrinter() {
    test(
      "beside a printer: its memory reads between the host's packets; SELECT, CSW, TAR and "
      "ORUNDETECT as each "
      "left them");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    for(std::uint32_t i = 0; i != 64; ++i) {
        b.platform.ram.setWord(ram + 0x100 + (4 * i), 0x5000'0000U + i);
    }
    b.memAp(ram + 0x100);
    auto const first = b.transfer(Transfer{}.read(true, drwReg));
    CHECK(first.data == std::vector<std::uint32_t>{0x5000'0000U});
    auto const printer = b.client("printer");
    CHECK(b.readWord(printer, ram + 0x180) == 0x5000'0020U);
    CHECK(b.readWord(printer, ram + 0x184) == 0x5000'0021U);
    // the printer's MemAp knows its TAR: the host's next read is where the host's TAR was, not where the printer's is
    auto const second = b.transfer(Transfer{}.read(true, drwReg).read(true, drwReg));
    CHECK(second.data == (std::vector<std::uint32_t>{0x5000'0001U, 0x5000'0002U}));
    CHECK(!b.platform.target.orunDetect);   // the host's CTRL/STAT again
    // the host's TAR elsewhere: the printer's cache forgotten
    auto const moved = b.transfer(Transfer{}.write(true, tarReg, ram + 0x1C0).read(true, drwReg));
    CHECK(moved.data == std::vector<std::uint32_t>{0x5000'0030U});
    CHECK(b.readWord(printer, ram + 0x188) == 0x5000'0022U);
    CHECK(b.platform.target.orunDetect);   // the probe's own sessions: overrun detection on
    // a busy target in the printer's turn: Dap's WAIT handling needs ORUNDETECT, the host's turn needs it clear
    b.platform.target.accessTime = 300;
    CHECK(b.readWord(printer, ram + 0x18C) == 0x5000'0023U);
    auto const third = b.transfer(Transfer{}.read(true, drwReg).read(true, drwReg));
    CHECK(third.data == (std::vector<std::uint32_t>{0x5000'0031U, 0x5000'0032U}));
    // the host's CSW: a byte access set, a printer's word read between, the host's next byte read a byte
    b.platform.target.accessTime = 0;
    b.memAp(ram + 0x101, cswByte);
    CHECK(b.readWord(printer, ram + 0x190) == 0x5000'0024U);
    auto const byte = b.transfer(Transfer{}.read(true, drwReg).read(true, tarReg));
    CHECK(byte.data.size() == 2 && !byte.data.empty() && byte.data[0] == 0x0000'0000U
          && byte.data[1] == ram + 0x102);
    CHECK_EQ(b.platform.target.protocolErrors, 0U);
    // DPBANKSEL left by the host at 1: the printer's CTRL/STAT reads are CTRL/STAT's
    CHECK(b.transfer(Transfer{}.write(false, 0x8, apBank | 0x1U)).value == 1);
    CHECK(b.readWord(printer, ram + 0x194) == 0x5000'0025U);
    CHECK_EQ(b.platform.target.select, apBank);   // the probe's turn left DPBANKSEL 0
    CHECK(b.transfer(Transfer{}.read(false, 0x0)).value == 1);
    CHECK_EQ(b.platform.target.select, apBank | 0x1U);   // the host's turn: its SELECT back
    auto const swapped = b.transfer(Transfer{}.write(false, 0x8, apBank).read(true, drwReg));
    CHECK(swapped.value == 1);
    CHECK_EQ(b.platform.target.protocolErrors, 0U);
}

void besideFault() {
    test(
      "a FAULT the host has not cleared yet, then a printer's turn: the flags cleared for it, "
      "overrun detection on, "
      "the host's CTRL/STAT still showing them until its ABORT");
    for(bool const bankOne : {false, true}) {
        Bench b;
        b.openocdInit();
        b.openocdConnect();
        b.platform.ram.setWord(ram + 0x100, 0x6000'0000U);
        b.memAp(ram + 0x100);
        auto const printer = b.client("printer");
        CHECK(b.readWord(printer, ram + 0x100) == 0x6000'0000U);
        // an address nothing answers at: FAULT, STICKYERR set, OpenOCD's ABORT only in its next packet
        CHECK(b.transfer(Transfer{}.write(true, tarReg, 0x1000'0000U)).value == 1);
        if(bankOne) { CHECK(b.transfer(Transfer{}.write(false, 0x8, apBank | 0x1U)).value == 1); }
        auto const fault = b.transfer(Transfer{}.read(true, drwReg));
        CHECK(fault.value == 4);
        CHECK(b.platform.target.stickyErr);
        // the printer's read between: no fault of its own, overrun detection on for it
        CHECK(b.readWord(printer, ram + 0x100) == 0x6000'0000U);
        CHECK(b.platform.target.orunDetect);
        CHECK(!b.platform.target.stickyErr);
        if(bankOne) { CHECK(b.transfer(Transfer{}.write(false, 0x8, apBank)).value == 1); }
        // the host's turn: its CTRL/STAT read shows STICKYERR, its ABORT clears it, ORUNDETECT is the host's again
        auto const status = b.transfer(Transfer{}.read(false, 0x4));
        CHECK(status.data.size() == 1 && !status.data.empty() && (status.data[0] & 0x20U) != 0);
        CHECK(!b.platform.target.orunDetect);
        Bytes abort{0x08, 0x00};
        put32(abort, 0x1E);
        CHECK((b.ask(abort) == Bytes{0x08, 0x00}));
        auto const cleared = b.transfer(Transfer{}.read(false, 0x4));
        CHECK(cleared.data.size() == 1 && !cleared.data.empty() && (cleared.data[0] & 0xB2U) == 0);
        CHECK_EQ(b.platform.target.protocolErrors, 0U);
    }
}

void besidePump() {
    test(
      "beside the RTT pump: its passes between the host's packets read the ring right, the host's "
      "TAR stays");
    Bench    b;
    Firmware firmware{b.platform.ram};
    b.openocdInit();
    b.openocdConnect();
    for(std::uint32_t i = 0; i != 64; ++i) {
        b.platform.ram.setWord(ram + 0x8000 + (4 * i), 0x6000'0000U + i);
    }
    auto const printer = b.client("printer");
    b.service.setStream(printer, true);
    auto const* const opened = b.reply<W::RttOpened>(printer,
                                                     W::RttOpen{.block    = Firmware::block,
                                                                .buffers  = 1,
                                                                .epoch    = Firmware::epoch,
                                                                .lossless = true,
                                                                .resume   = {}});
    CHECK(opened != nullptr);
    b.memAp(ram + 0x8000);
    std::uint32_t expected = 0x6000'0000U;
    for(unsigned round = 0; round != 8; ++round) {
        firmware.log(static_cast<std::uint8_t>(round * 16), 16);
        for(unsigned step = 0; step != 4 && b.service.work(); ++step) {}
        auto const r = b.transfer(Transfer{}.read(true, drwReg).read(true, drwReg));
        CHECK(r.data == (std::vector<std::uint32_t>{expected, expected + 1}));
        expected += 2;
    }
    CHECK_EQ(firmware.readOffset(), 8U * 16U);   // the pump read every byte the firmware wrote
    CHECK_EQ(b.platform.target.protocolErrors, 0U);
}

// probe-rs's reset of an RP2350: RP-AP CTRL.RESCUE_RESTART set with one command, cleared with a later one, and on with the
// port as it was (RP2350 datasheet 3.5.8).
void rescueBesidePump() {
    test(
      "a rescue reset of the host's beside the RTT pump: the probe stays off the wire until the "
      "chip "
      "is out of it");
    namespace Rp = Kvasir::Swd::Rp2350;
    Bench    b;
    Firmware firmware{b.platform.ram};
    b.openocdInit();
    b.openocdConnect();
    auto const printer = b.client("printer");
    b.service.setStream(printer, true);
    CHECK(b.reply<W::RttOpened>(printer,
                                W::RttOpen{.block    = Firmware::block,
                                           .buffers  = 1,
                                           .epoch    = Firmware::epoch,
                                           .lossless = true,
                                           .resume   = {}})
          != nullptr);
    static_cast<void>(b.service.work());
    auto const rescueBit = [&](bool on) {
        return b.transfer(Transfer{}
                            .write(false, 0x8, Rp::RpAp::ctrl)
                            .write(true, 0x0, on ? Rp::RpAp::ctrlRescueRestart : 0U)
                            .read(false, 0xC));
    };
    // the probe's own use of the wire sets overrun detection, the host's connect left it clear
    auto const steps = [&] {
        for(unsigned step = 0; step != 8; ++step) { CHECK(!b.service.work()); }
    };
    auto const set = rescueBit(true);
    CHECK(set.count == 3 && set.value == 1);
    CHECK(b.service.guestKeepsChip());
    CHECK(b.service.targetWorkedOn());   // it wrote a moment ago: no rename restarts the probe now
    CHECK((b.platform.rp.ctrl & Rp::RpAp::ctrlRescueRestart) != 0);
    firmware.log(0x20, 16);
    // mutation: without guestKeepsChip() in work() the pump's pass takes the wire here
    steps();
    CHECK(!b.platform.target.orunDetect);
    CHECK_EQ(firmware.readOffset(), 0U);
    auto const cleared = rescueBit(false);
    CHECK(cleared.count == 3 && cleared.value == 1);
    CHECK_EQ(b.platform.rp.rescues, 1U);
    // the chip comes out of it: the host's a moment longer
    steps();
    CHECK(!b.platform.target.orunDetect);
    b.platform.pass(std::chrono::milliseconds{10});
    CHECK(!b.service.guestKeepsChip());
    static_cast<void>(b.service.work());
    CHECK(b.platform.target.orunDetect);
    CHECK_EQ(b.platform.target.protocolErrors, 0U);

    test(
      "... a host that goes silent, or leaves, with the bit set does not keep the chip in reset");
    CHECK(rescueBit(true).value == 1);
    steps();
    CHECK_EQ(b.platform.rp.rescues, 1U);
    b.platform.pass(std::chrono::seconds{11});
    static_cast<void>(b.readWord(printer, ram));
    CHECK_EQ(b.platform.rp.rescues, 2U);
    CHECK((b.platform.rp.ctrl & Rp::RpAp::ctrlRescueRestart) == 0);
    CHECK(b.readWord(printer, ram).has_value());
    CHECK(rescueBit(true).value == 1);
    CHECK((b.ask({0x03}) == Bytes{0x03, 0x00}));
    CHECK_EQ(b.platform.rp.rescues, 3U);
    CHECK((b.platform.rp.ctrl & Rp::RpAp::ctrlRescueRestart) == 0);
    CHECK(!b.service.guestKeepsChip());
    CHECK(b.readWord(printer, ram).has_value());
}

void guestAtWork() {
    test(
      "a host that writes to the target has it alone, as a client that flashes; one that watches "
      "and "
      "steps shares it");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    auto const printer = b.client("printer");
    auto const refused = [&] {
        W::Access access{};
        access.ops.push_back(AccessOp{.kind = AccessKind::read, .address = ram, .size = 4});
        auto const& answer = b.request(printer, access);
        return !answer.result && answer.result.error().why == Failure::busy;
    };
    auto const write = [&](std::uint32_t at, std::uint32_t value) {
        b.memAp(at);
        CHECK_EQ(b.transfer(Transfer{}.write(true, drwReg, value)).value, 1U);
    };
    CHECK(!refused());
    write(Scs::dhcsr, Scs::Dhcsr::dbgKey | Scs::Dhcsr::cDebugEn);
    write(Scs::dcrsr, 15);
    CHECK(!refused());
    for(auto const at : {ram + 0x100, Scs::dcrdr}) {
        write(at, 0);
        CHECK(refused());
        CHECK(b.reply<W::ProbeStatus>(printer, W::Status{}) != nullptr);
        b.platform.pass(std::chrono::seconds{2});
        CHECK(refused());
        b.platform.pass(std::chrono::seconds{1});
        CHECK(!refused());
    }
    // an Attach (a line reset) too; and it is over with the host
    write(ram + 0x100, 1);
    auto const& attach = b.request(
      printer,
      W::Attach{.chip = Chip::rp2350, .core = 0, .speedCap = 25'000 * si::kilo<si::hertz>});
    CHECK(!attach.result && attach.result.error().why == Failure::busy);
    CHECK((b.ask({0x03}) == Bytes{0x03, 0x00}));
    CHECK(!refused());
}

void resetBit() {
    test(
      "DHCSR.S_RESET_ST one bit for the host and the printers: seen first by the probe, or first "
      "by the host");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    auto const printer = b.client("printer");
    auto const dhcsr   = [&] {
        b.memAp(Scs::dhcsr);
        auto const r = b.transfer(Transfer{}.read(true, drwReg));
        return r.data.empty() ? 0U : r.data[0];
    };
    CHECK((dhcsr() & Scs::Dhcsr::sResetSt) == 0);
    // the printer's look takes the register's bit: the host's next read has it once
    b.platform.core0.reset();
    CHECK(b.reply<CoreState>(printer, W::CoreStatus{}) != nullptr);
    CHECK((dhcsr() & Scs::Dhcsr::sResetSt) != 0);
    CHECK((dhcsr() & Scs::Dhcsr::sResetSt) == 0);
    // the host's read takes it: the printer is told, and its own read of DHCSR has it once
    b.events();
    b.platform.core0.reset();
    CHECK((dhcsr() & Scs::Dhcsr::sResetSt) != 0);
    CHECK(resetSeen(b.events()));
    auto const word = b.readWord(printer, Scs::dhcsr);
    CHECK(word.has_value() && (*word & Scs::Dhcsr::sResetSt) != 0);
    auto const again = b.readWord(printer, Scs::dhcsr);
    CHECK(again.has_value() && (*again & Scs::Dhcsr::sResetSt) == 0);
    // reached by TAR's increment (C2.2.2): DFSR in front of it, then DHCSR - still known as DHCSR
    b.platform.core0.reset();
    CHECK(b.reply<CoreState>(printer, W::CoreStatus{}) != nullptr);
    b.memAp(Scs::dhcsr - 4);
    auto const walked = b.transfer(Transfer{}.read(true, drwReg).read(true, drwReg));
    CHECK(walked.data.size() == 2 && (walked.data.back() & Scs::Dhcsr::sResetSt) != 0);
    // a DHCSR poll by value match: the read posted last takes the bit too - kept for the host's next read
    CHECK((b.ask(transferConfigure(0, 64, 0)) == Bytes{0x04, 0x00}));
    b.memAp(Scs::dhcsr, cswWord & ~0x30U);
    CHECK(b.transfer(Transfer{}.mask(0).match(true, drwReg, 0)).value == 1);
    b.platform.core0.reset();
    CHECK(b.transfer(Transfer{}.mask(0).match(true, drwReg, 0)).value == 1);
    CHECK((dhcsr() & Scs::Dhcsr::sResetSt) != 0);
    // OpenOCD's poll (cortex_m_read_dhcsr_atomic_sticky -> mem_ap_read_u32): TAR at DHCSR & ~0xF, DHCSR through its
    // banked register BD0 (SELECT 0xD10, A[3:2] 0; C2.6.3) - recognised as DHCSR too
    b.platform.core0.reset();
    CHECK(b.reply<CoreState>(printer, W::CoreStatus{}) != nullptr);
    b.memAp(Scs::dhcsr & ~0xFU);
    auto const banked
      = b.transfer(Transfer{}.write(false, 0x8, apBank | 0x10U).read(true, (Scs::dhcsr & 0xCU)));
    CHECK(banked.count == 2 && banked.data.size() == 1
          && (banked.data.back() & Scs::Dhcsr::sResetSt) != 0);
    CHECK_EQ(b.platform.port0.bankedAccesses, 1U);
    CHECK_EQ(b.platform.target.protocolErrors, 0U);
}

// The same beside a memory that answers late: whoever's read takes the bit, a WAIT at its value does not lose it.
void resetBitSlow() {
    test(
      "DHCSR.S_RESET_ST and an access that outlasts its transfer: kept, the host's read or a "
      "printer's");
    for(bool const hostReads : {true, false}) {
        unsigned lost = 0;
        unsigned met  = 0;
        for(unsigned slow = 0; slow != 12; ++slow) {
            Bench b;
            b.openocdInit();
            b.openocdConnect();
            auto const printer = b.client("printer");
            auto const dhcsr   = [&] {
                b.memAp(Scs::dhcsr);
                auto const r = b.transfer(Transfer{}.read(true, drwReg));
                return r.data.empty() ? 0U : r.data[0];
            };
            static_cast<void>(dhcsr());
            static_cast<void>(b.readWord(printer, Scs::dhcsr));
            b.platform.core0.reset();
            auto const waits               = b.platform.target.waits;
            unsigned   access              = 0;
            b.platform.target.accessTimeOf = [&] { return access++ == slow ? 200U : 0U; };
            std::uint32_t const first
              = hostReads ? dhcsr() : b.readWord(printer, Scs::dhcsr).value_or(0);
            b.platform.target.accessTimeOf = {};
            if(b.platform.target.waits != waits) { ++met; }
            std::uint32_t const second
              = hostReads ? b.readWord(printer, Scs::dhcsr).value_or(0) : dhcsr();
            if((first & second & Scs::Dhcsr::sResetSt) == 0) { ++lost; }
            CHECK_EQ(b.platform.target.protocolErrors, 0U);
        }
        CHECK(met != 0);
        CHECK_EQ(lost, 0U);
    }

    test(
      "a printer's look at the core beside the host: the host's bits of CTRL/STAT stay as they "
      "are");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    auto const              printer = b.client("printer");
    constexpr std::uint32_t theirs  = 0x5000'0F00U;   // both power requests, and MASKLANE (B2.2.2)
    CHECK(b.transfer(Transfer{}.write(false, 0x4, theirs)).value == 1);
    unsigned writes               = 0;
    bool     changed              = false;
    b.platform.target.onCtrlWrite = [&](std::uint32_t value) {
        ++writes;
        changed = changed || (value & ~Kvasir::Swd::Dp::CtrlStat::orunDetect) != theirs;
    };
    CHECK(b.reply<CoreState>(printer, W::CoreStatus{}) != nullptr);
    CHECK(writes >= 2U && !changed);
}

void resetBitTwoCores() {
    test(
      "DHCSR.S_RESET_ST for the host one bit per core: a printer on core 1 takes core 1's, the "
      "host reads core 0's "
      "first - core 1's still shown to it once");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    auto const printer = b.service.open().value_or(0);
    W::Hello   hello{};
    hello.client = Name{std::string_view{"printer"}};
    CHECK(b.reply<W::Welcome>(printer, hello) != nullptr);
    CHECK(b.reply<W::Attached>(
            printer,
            W::Attach{.chip = Chip::rp2350, .core = 1, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
    constexpr std::uint32_t core1Ap = Kvasir::Swd::Rp2350::Ap::core1;
    auto const              dhcsrOf = [&](std::uint32_t ap) {
        auto const w = b.transfer(Transfer{}
                                    .write(false, 0x8, ap | 0xD00U)
                                    .write(true, cswReg, cswWord)
                                    .write(true, tarReg, Scs::dhcsr)
                                    .read(true, drwReg));
        return w.data.empty() ? 0U : w.data[0];
    };
    CHECK((dhcsrOf(core0Ap) & Scs::Dhcsr::sResetSt) == 0);
    CHECK((dhcsrOf(core1Ap) & Scs::Dhcsr::sResetSt) == 0);
    b.platform.core0.reset();
    b.platform.core1.reset();
    CHECK(b.reply<CoreState>(printer, W::CoreStatus{}) != nullptr);   // core 1's register bit taken
    CHECK((dhcsrOf(core0Ap) & Scs::Dhcsr::sResetSt) != 0);            // core 0's: fresh
    CHECK((dhcsrOf(core1Ap) & Scs::Dhcsr::sResetSt) != 0);   // core 1's: the printer's, shown once
    CHECK((dhcsrOf(core1Ap) & Scs::Dhcsr::sResetSt) == 0);
    CHECK((dhcsrOf(core0Ap) & Scs::Dhcsr::sResetSt) == 0);
    CHECK_EQ(b.platform.target.protocolErrors, 0U);
}

void resetBitOtherCore() {
    test(
      "DHCSR.S_RESET_ST: core 0's reset is not shown to a printer on core 1 - SYSRESETREQ \"resets "
      "only the core on which SYSRESETREQ is asserted\" (RP2350 datasheet, AIRCR)");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    auto const printer = b.service.open().value_or(0);
    W::Hello   hello{};
    hello.client = Name{std::string_view{"printer"}};
    CHECK(b.reply<W::Welcome>(printer, hello) != nullptr);
    CHECK(b.reply<W::Attached>(
            printer,
            W::Attach{.chip = Chip::rp2350, .core = 1, .speedCap = 25'000 * si::kilo<si::hertz>})
          != nullptr);
    auto const dhcsr0 = [&] {
        auto const w = b.transfer(Transfer{}
                                    .write(false, 0x8, core0Ap | 0xD00U)
                                    .write(true, cswReg, cswWord)
                                    .write(true, tarReg, Scs::dhcsr)
                                    .read(true, drwReg));
        return w.data.empty() ? 0U : w.data[0];
    };
    CHECK((dhcsr0() & Scs::Dhcsr::sResetSt) == 0);
    CHECK((b.readWord(printer, Scs::dhcsr).value_or(0) & Scs::Dhcsr::sResetSt) == 0);
    b.platform.core0.reset();
    CHECK((dhcsr0() & Scs::Dhcsr::sResetSt) != 0);   // the host takes core 0's
    auto const printers = b.readWord(printer, Scs::dhcsr);
    CHECK(printers.has_value()
          && (*printers & Scs::Dhcsr::sResetSt) == 0);   // core 1 was not reset
    CHECK_EQ(b.platform.target.protocolErrors, 0U);
}

void flashing() {
    test(
      "while a printer flashes: the host's transfers WAIT, its sequences refused, its clock kept "
      "for later");
    Bench      b;
    auto&      chip    = b.platform.useFlashChip();
    auto const printer = b.client("flasher");
    b.openocdInit();
    CHECK(b.reply<W::FlashBegun>(printer, W::FlashBegin{}) != nullptr);
    CHECK(b.service.flashing());
    CHECK((b.ask(Transfer{}.read(false, 0x0).bytes) == Bytes{0x05, 0x00, 0x02}));
    CHECK((b.ask({0x06, 0x00, 0x01, 0x00, 0x02}) == Bytes{0x06, 0x00, 0x00, 0x02}));
    CHECK((b.ask(lineReset) == Bytes{0x12, 0xFF}));
    auto const speed = b.platform.speed();
    CHECK((b.ask(clock(2'000'000)) == Bytes{0x11, 0x00}));
    CHECK(b.platform.speed() == speed);
    CHECK(b.reply<W::FlashEnded>(printer, W::FlashEnd{.halt = true}) != nullptr);
    CHECK((b.ask(lineReset) == Bytes{0x12, 0x00}));
    CHECK_EQ(b.platform.speed().numerical_value_in(si::kilo<si::hertz>), 2000U);
    auto const id = b.transfer(Transfer{}.read(false, 0x0));
    CHECK(id.count == 1 && id.value == 1);

    test("while a printer flashes: the host's nRESET is taken - the flashing ends, the line held");
    CHECK(b.reply<W::FlashBegun>(printer, W::FlashBegin{}) != nullptr);
    auto const pulses = b.platform.linePulses;
    CHECK((b.ask(pins(0x00, 0x80)) == Bytes{0x10, 0x00}));   // held
    CHECK(!b.service.flashing());
    auto const& ended = b.request(printer, W::FlashEnd{});   // its flashing is over
    CHECK(!ended.result && ended.result.error().why == Failure::badRequest);
    CHECK((b.ask(pins(0x80, 0x80)) == Bytes{0x10, 0x80}));   // let go: the chip's reset
    CHECK_EQ(b.platform.linePulses, pulses + 1U);
    CHECK(!chip.coreHalted());

    test("... by a line that is not wired: the flashing's own reset of the chip instead");
    CHECK(b.reply<W::FlashBegun>(printer, W::FlashBegin{}) != nullptr);
    b.platform.lineWired = false;
    auto const resets    = chip.chipResets;
    CHECK((b.ask(pins(0x00, 0x80)) == Bytes{0x10, 0x00}));
    CHECK(!b.service.flashing() && chip.coreHalted());
    CHECK((b.ask(pins(0x80, 0x80)) == Bytes{0x10, 0x80}));
    // mutation: the flashing given up as if the line had reset the chip (core 0 halted for good)
    CHECK_EQ(chip.chipResets, resets + 1U);
    CHECK(!chip.coreHalted());
    // the host brings the port up anew, and reads the reset in DHCSR
    b.openocdInit();
    CHECK((b.ask(lineReset) == Bytes{0x12, 0x00}));
}

void sessions() {
    test(
      "the host's session: counted among the probe's, named in the events, the pins kept for an "
      "attached printer");
    {
        Bench                                     b;
        std::array<std::uint8_t, Limit::sessions> slots{};
        for(auto& s : slots) { s = b.service.open().value_or(0); }
        CHECK((b.ask({0x02, 0x01}) == Bytes{0x02, 0x00}));   // no session left
        b.service.close(slots[0]);
        CHECK((b.ask({0x02, 0x00}) == Bytes{0x02, 0x01}));   // the default port: SWD
        CHECK(!b.service.open().has_value());
        CHECK((b.ask({0x02, 0x01}) == Bytes{0x02, 0x01}));   // again: the same session
    }
    {
        Bench b;
        b.openocdInit();
        auto const events = b.events();
        CHECK(sessionEvent(events, SessionChange::joined));
        CHECK(sessionEvent(events, SessionChange::attached));
        b.openocdConnect();
        auto const printer  = b.client("printer");
        auto const releases = b.platform.releases;
        CHECK((b.ask({0x03}) == Bytes{0x03, 0x00}));
        CHECK_EQ(b.platform.releases, releases);   // the printer holds the target
        auto const left = b.events();
        CHECK(sessionEvent(left, SessionChange::detached));
        CHECK(sessionEvent(left, SessionChange::left));
        CHECK(b.readWord(printer, ram).has_value());
        CHECK(b.platform.target.orunDetect);   // the port the probe's again
        CHECK((b.ask({0x02, 0x01}) == Bytes{0x02, 0x01}));
        b.service.close(printer);
        CHECK_EQ(b.platform.releases, releases);   // the host holds it now
        b.dap.close();                             // the host's connection gone
        CHECK(!b.dap.connected());
        CHECK_EQ(b.platform.releases, releases + 1);
    }
    {
        Bench b;   // a host alone: its disconnect lets the pins go
        b.openocdInit();
        auto const releases = b.platform.releases;
        CHECK((b.ask({0x03}) == Bytes{0x03, 0x00}));
        CHECK_EQ(b.platform.releases, releases + 1);
    }
}

void idleHost() {
    test(
      "a host that sends a command now and then holds the recovery of a stuck target; one that was "
      "killed (its channel stands) does not");
    Bench b;
    b.openocdInit();
    b.openocdConnect();
    auto const printer  = b.client("printer");
    b.platform.busStuck = true;
    auto const reads    = [&](std::chrono::seconds time) {
        auto const from = b.platform.now();
        while(b.platform.now() - from < time && b.service.stuckFrees() == 0) {
            static_cast<void>(b.readWord(printer, ram));
            static_cast<void>(b.service.work());
            b.platform.pass(std::chrono::milliseconds{100});
        }
    };
    for(unsigned i = 0; i != 6; ++i) {
        reads(std::chrono::seconds{5});
        CHECK((b.ask({0x00, 0xF0}) == Bytes{0x00, 0x01, 0x11}));   // DAP_Info: its capabilities
    }
    CHECK_EQ(b.service.stuckFrees(), 0U);
    reads(std::chrono::seconds{15});
    CHECK_EQ(b.service.stuckFrees(), 1U);
    CHECK(b.readWord(printer, ram).has_value());
    CHECK(b.dap.connected());   // its next command goes on where it was
}

}   // namespace

int main() {
    info();
    openocd();
    memory();
    responseEdges();
    waitAndFault();
    dataPhase();
    sequences();
    targetSelect();
    resetLine();
    match();
    commands();
    framed();
    bounded();
    besidePrinter();
    besideFault();
    besidePump();
    rescueBesidePump();
    guestAtWork();
    resetBit();
    resetBitSlow();
    resetBitTwoCores();
    resetBitOtherCore();
    flashing();
    sessions();
    idleHost();
    return Kvasir::Test::report();
}
