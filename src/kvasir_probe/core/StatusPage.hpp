#pragma once
// What the probe says of itself outside its wire protocol: the text of its diagnostics page and its answer to a search
// on the network (uc_log/probe/Discovery.hpp), both made from what a Status request answers (W::ProbeStatus) and, on
// the page, what the probe did with the target's halting debug (DebugHold.hpp, not on the wire), and the hand-over of
// that status from the core that runs the Service to the core that runs the network.
//
// Pure: no allocation, every size fixed at compile time. The firmware's HTTP and discovery services wrap them
// (rp2350/SelfServices.hpp), probe_sim serves them on the host (host/kvasir_probe/sim/SimSide.hpp).
#include "kvasir_probe/core/DebugHold.hpp"
#include "kvasir_probe/core/Wire.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <kvasir/Net/Address.hpp>
#include <kvasir/Swd/Phy.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <ratio>
#include <span>
#include <string_view>
#include <system_error>
#include <uc_log/probe/Discovery.hpp>

namespace KvasirProbe {

/// Text into a fixed buffer: what does not fit is cut off at the end, and the writer says so (full()). Or a window of
/// the text: the bytes from `from` on that the buffer holds - a page written again for each piece of it that is sent
/// is one buffer of a piece's size, not one of the whole page. A writer that is full takes nothing more and writes no
/// number more: the rest of a page costs a window nothing. Or a counter (counter()): every byte of the text counted
/// (written()), none kept - the page's length.
class PageWriter {
public:
    constexpr explicit PageWriter(std::span<char> out) : out_{out} {}

    constexpr PageWriter(std::span<char> out,
                         std::size_t     from)
      : out_{out}
      , from_{from} {}

    /// A writer that keeps nothing and counts every byte of the text (written()).
    [[nodiscard]] static constexpr PageWriter counter() {
        PageWriter counting{std::span<char>{}};
        counting.counting_ = true;
        return counting;
    }

    constexpr PageWriter& text(std::string_view s) {
        if(cut_) { return *this; }
        if(counting_ || written_ + s.size() <= from_) {   // nothing of it in the window
            written_ += s.size();
            return *this;
        }
        for(char const c : s) {
            if(written_ >= from_) {
                if(written_ - from_ == out_.size()) {
                    cut_ = true;
                    return *this;
                }
                out_[written_ - from_] = c;
            }
            ++written_;
        }
        return *this;
    }

    constexpr PageWriter& number(std::uint64_t value,
                                 int           base = 10) {
        if(cut_) { return *this; }
        std::array<char, 24> digits{};
        auto const [end, error]
          = std::to_chars(digits.data(), digits.data() + digits.size(), value, base);
        if(error != std::errc{}) { return text("?"); }
        return text({digits.data(), end});
    }

    /// `value` as 8 hexadecimal digits, upper case, with "0x" (as the printer shows a serial number or DPIDR).
    constexpr PageWriter& hex8(std::uint32_t value) {
        constexpr std::string_view digits{"0123456789ABCDEF"};
        text("0x");
        for(int shift = 28; shift >= 0; shift -= 4) {
            text(digits.substr((value >> static_cast<unsigned>(shift)) & 0xFU, 1));
        }
        return *this;
    }

    /// "<key> <value>\n", the value a number.
    constexpr PageWriter& line(std::string_view key,
                               std::uint64_t    value) {
        return text(key).text(" ").number(value).text("\n");
    }

    constexpr PageWriter& line(std::string_view key,
                               std::string_view value) {
        return text(key).text(" ").text(value).text("\n");
    }

    /// "<key> <value>\n", the value a number that may be below 0.
    constexpr PageWriter& signedLine(std::string_view key,
                                     std::int64_t     value) {
        // (0 - x: the magnitude of the lowest number there is, too)
        auto const bits = static_cast<std::uint64_t>(value);
        return text(key)
          .text(value < 0 ? " -" : " ")
          .number(value < 0 ? 0U - bits : bits)
          .text("\n");
    }

    /// The bytes the buffer holds.
    [[nodiscard]] constexpr std::size_t size() const {
        return written_ <= from_ ? 0 : std::min(written_ - from_, out_.size());
    }

    /// Bytes of the text so far, the window's or not - up to where a writer became full (a counter never does).
    [[nodiscard]] constexpr std::size_t written() const { return written_; }

    [[nodiscard]] constexpr bool full() const { return cut_; }

    [[nodiscard]] constexpr std::string_view view() const { return {out_.data(), size()}; }

private:
    std::span<char> out_;
    std::size_t     from_{};
    std::size_t     written_{};
    bool            cut_{};
    bool            counting_{};
};

/// The probe's host name: "kvasir-probe-" and its serial number as 8 hexadecimal digits, lower case - one label of
/// 21 characters, far inside DNS's 63 (RFC 6762 Appendix C, quoting RFC 1035), unique among probes, and the same at
/// every start.
struct HostName {
    static constexpr std::string_view   prefix{"kvasir-probe-"};
    std::array<char, prefix.size() + 8> chars{};

    [[nodiscard]] constexpr std::string_view view() const { return {chars.data(), chars.size()}; }
};

constexpr HostName hostNameOf(std::uint32_t serial) {
    constexpr std::string_view digits{"0123456789abcdef"};
    HostName                   name{};
    std::size_t                at{};
    for(char const c : HostName::prefix) { name.chars[at++] = c; }
    for(int shift = 28; shift >= 0; shift -= 4) {
        name.chars[at++] = digits[(serial >> static_cast<unsigned>(shift)) & 0xFU];
    }
    return name;
}

/// The probe's hardware address: 02:4B and the serial number's four octets, the digits of its host name - an address of
/// one station (bit 0 of the first octet clear) and locally administered (bit 1 set, IEEE 802), another one for each
/// serial number, and the same at every start.
constexpr Kvasir::Net::MacAddress macAddressOf(std::uint32_t serial) {
    auto const octet
      = [&](unsigned shift) { return static_cast<std::byte>((serial >> shift) & 0xFFU); };
    std::array const octets{std::byte{0x02},
                            std::byte{0x4B},
                            octet(24),
                            octet(16),
                            octet(8),
                            octet(0)};
    return Kvasir::Net::MacAddress{std::span<std::byte const, 6>{octets}};
}

/// Which host a probe is on its network, both halves a network stack's configuration asks for: the address made of its
/// serial number, and its name - the one its settings hold, else the one made of the serial number. So two probes with
/// one image are two hosts. `Serial::value()` is the serial number, `Settings::hostname()` the stored name or nullopt.
/// A Startup entry behind Serial's; the name in the settings is asked for each time.
template<typename Serial, typename Settings>
struct NetworkIdentity {
    static void runtimeInit() { made_ = hostNameOf(Serial::value()); }

    [[nodiscard]] static std::uint32_t serial() { return Serial::value(); }

    /// The name made of the serial number: what the probe goes by as long as none is stored.
    [[nodiscard]] static std::string_view madeName() { return made_.view(); }

    [[nodiscard]] static std::string_view hostname() {
        return Settings::hostname().value_or(madeName());
    }

    [[nodiscard]] static Kvasir::Net::MacAddress mac() { return macAddressOf(Serial::value()); }

private:
    static inline HostName made_{};
};

/// Who the probe is on the network.
struct Identity {
    std::string_view
      name{};   // its host name: its mDNS name without ".local", the name a search answers with
    std::uint16_t controlPort{};
    std::uint16_t streamPort{};
    std::uint16_t pagePort{};   // its diagnostics page; 0: none served
};

/// A FreeStep as the page names it.
constexpr std::string_view freeStepName(FreeStep step) {
    switch(step) {
    case FreeStep::debugReset: return "debug_reset";
    case FreeStep::resetLine:  return "reset_line";
    case FreeStep::notFreed:   return "not_freed";
    case FreeStep::leftAlone:  return "left_alone";
    }
    return "unknown";
}

/// The probe's own speed, as counts since its start: a reader takes the page twice, a time apart it knows
/// (probe.uptime_us), and divides. `turns`: the turns of the loop that serves the clients and runs the pump (it wraps
/// after 2^32). The others are the RTT pump's (RttPump::PassCounts): passes that read the block, those of them that
/// left a ring holding more than the pass took, the bytes they read, the passes whose reading ended by time
/// (RttPump::passReadTime); the pump's lists of accesses carried out whole and ended early by the target
/// (Service::listsCarried); how often the debug clock was set back up after a halving (Service::clockBack);
/// `heldBack`: turns in which a pass was due and the stream had no room for one (the clients have not acknowledged
/// what it holds: the target's rings fill meanwhile); `streamHeld`: the stream's bytes no client that wants every
/// one has acknowledged yet, now (a gauge, not a count). What the probe had to tell and could not, each 0 on a
/// probe that lost nothing: `blocksLost`: blocks the pump told with no room for them in the stream (a session's
/// end, a loss - never log bytes, never a session's beginning: Service::rttBlocksLost); `eventsLost`: events that
/// found the clients' queue full (Service::eventsLost); `orphaned`: the bytes of blocks dropped with the place of
/// a client that asked for every byte and did not come back in time (Service::orphaned); `stalledClients`: clients
/// that took nothing for so long that the probe went on without them (Service::stalledClients).
struct SpeedCounts {
    std::uint32_t turns{};
    std::uint32_t passes{};
    std::uint32_t cappedPasses{};
    std::uint64_t bytes{};
    std::uint32_t passesByTime{};
    std::uint32_t lists{};
    std::uint32_t listsEnded{};
    std::uint32_t clockRaises{};
    std::uint32_t lateFetches{};
    std::uint32_t resetsSeen{};
    std::uint32_t heldBack{};
    std::uint32_t streamHeld{};
    std::uint32_t blocksLost{};
    std::uint32_t eventsLost{};
    std::uint64_t orphaned{};
    std::uint32_t stalledClients{};
    bool          operator==(SpeedCounts const&) const = default;
};

/// The flash writer as its last flashing left it (Service::flashClock(), flashPart(), flashCopies(); kvasir_devices
/// Swd/targets/Rp2350Flash.hpp ClockInfo, PartId, CopyStats): all zero / none before the first. `raised`: the
/// flashing ran with clk_sys raised onto the ring oscillator; `measured`: the cycle counter gave a measure;
/// `foundLeast` / `found`: clk_sys at open() lay between the two; `bound`: what every limit was computed from;
/// `divisor`: the flash clock divisor of the read mode, `windowsChecked` it stands on the QMI's sample windows as read
/// back; `sram1`: the SRAM1 power domain was up; `lowered`: failures behind a raise that took the rung down;
/// `barred`: the writer raises no more; `part`: the JEDEC id read (none: not read); `copies`: the sector copies by the
/// DMA, `copyFallBacks` the ones that failed or came late.
struct FlashState {
    using Hertz = mp_units::quantity<mp_units::si::hertz, std::uint32_t>;
    bool                                       raised{};
    bool                                       measured{};
    Hertz                                      foundLeast{};
    Hertz                                      found{};
    Hertz                                      bound{};
    std::uint8_t                               divisor{};
    bool                                       windowsChecked{};
    bool                                       sram1{};
    std::uint8_t                               lowered{};
    bool                                       barred{};
    std::optional<std::array<std::uint8_t, 3>> part{};
    std::uint32_t                              copies{};
    std::uint32_t                              copyFallBacks{};
    bool                                       operator==(FlashState const&) const = default;
};

/// A cycle of the debug wire's Phy is 6.7 ns at its fastest: a time of a few of them, in whole picoseconds.
using SamplePicoseconds = std::chrono::duration<std::int64_t, std::pico>;

/// `cycles` of a Phy's cycles (`cyclesPerBit` of them a period of SWCLK) at the clock `swclk`, cut to whole picoseconds;
/// nothing where the clock or the shape is not known (0).
constexpr SamplePicoseconds sampleTime(int       cycles,
                                       unsigned  cyclesPerBit,
                                       KiloHertz swclk) {
    namespace si = mp_units::si;
    // a period of SWCLK at n kHz is 10^9 / n ps
    auto const perPeriod
      = std::int64_t{swclk.numerical_value_in(si::kilo<si::hertz>)} * cyclesPerBit;
    if(perPeriod == 0) { return {}; }
    return SamplePicoseconds{std::int64_t{cycles} * 1'000'000'000 / perPeriod};
}

/// What the page shows of the Service: a Status request's answer, its halting debug, its own speed, its flash writer's
/// last state and where the debug wire is sampled (no client needs those).
struct PageStatus {
    W::ProbeStatus                           status{};
    DebugState                               debug{};
    SpeedCounts                              speed{};
    FlashState                               flash{};
    std::optional<Kvasir::Swd::SampleWindow> sample{};
};

/// When the probe's own log has something new to say of the sample point: the clock SWCLK runs at belongs to it, as the
/// same cycles are another time then.
class SampleNews {
public:
    /// True: this window, or this clock, is another one than the last it was true for. A search that found none is no
    /// news.
    constexpr bool operator()(std::optional<Kvasir::Swd::SampleWindow> const& window,
                              KiloHertz                                       swclk) {
        if(!window || (window == window_ && swclk == swclk_)) { return false; }
        window_ = window;
        swclk_  = swclk;
        return true;
    }

private:
    std::optional<Kvasir::Swd::SampleWindow> window_{};
    KiloHertz                                swclk_{};
};

/// `service`'s page status: what the board's loop and probe_sim both put on the page.
template<typename ServiceT>
constexpr void pageStatusOf(ServiceT&   service,
                            PageStatus& page) {
    service.statusInto(page.status);
    page.debug         = service.debugState();
    auto const& passes = service.pumpCounts();
    page.speed         = SpeedCounts{.turns          = service.turns(),
                                     .passes         = passes.passes,
                                     .cappedPasses   = passes.capped,
                                     .bytes          = passes.bytes,
                                     .passesByTime   = passes.byTime,
                                     .lists          = service.listsCarried(),
                                     .listsEnded     = service.listsEnded(),
                                     .clockRaises    = service.clockRaises(),
                                     .lateFetches    = service.lateFetches(),
                                     .resetsSeen     = service.resetsSeen(),
                                     .heldBack       = service.heldBack(),
                                     .streamHeld     = service.streamHeld(),
                                     .blocksLost     = service.rttBlocksLost(),
                                     .eventsLost     = service.eventsLost(),
                                     .orphaned       = service.orphaned(),
                                     .stalledClients = service.stalledClients()};
    auto const& clock  = service.flashClock();
    auto const& copies = service.flashCopies();
    page.flash         = FlashState{.raised         = clock.rung != decltype(clock.rung){},
                                    .measured       = clock.measured,
                                    .foundLeast     = clock.foundLeast,
                                    .found          = clock.found,
                                    .bound          = clock.bound,
                                    .divisor        = clock.divisor,
                                    .windowsChecked = clock.windowsChecked,
                                    .sram1          = clock.sram1,
                                    .lowered        = clock.lowered,
                                    .barred         = clock.barred,
                                    .part           = service.flashPart(),
                                    .copies         = copies.copies,
                                    .copyFallBacks  = copies.failed + copies.late};
    page.sample        = service.sampleWindow();
}

/// The page's status part: one "<key> <value>" line each, the keys stable for a script that reads them. A
/// statusBytes buffer always holds all of it.
constexpr void statusLines(PageWriter&       out,
                           PageStatus const& page,
                           Identity const&   identity) {
    namespace si       = mp_units::si;
    auto const& status = page.status;
    auto const& debug  = page.debug;
    out.line("probe.name", identity.name);
    out.text("probe.serial ").hex8(status.serial).text("\n");
    out.line("probe.build", std::string_view{status.build});
    out.text("probe.schema 0x").number(schemaHash, 16).text("\n");
    out.line("probe.control_port", identity.controlPort);
    out.line("probe.stream_port", identity.streamPort);
    out.line("probe.uptime_us", status.uptime.count());
    out.line("probe.sessions", status.sessions);
    out.line("target.attached", status.attached ? 1U : 0U);
    out.text("target.dpidr ").hex8(status.dpidr).text("\n");
    out.line("target.swclk_khz", status.speed.numerical_value_in(si::kilo<si::hertz>));
    out.line("swd.requests", status.counters.requests);
    out.line("swd.waits", status.counters.waits);
    out.line("swd.access_faults", status.counters.accessFaults);
    out.line("swd.parity_errors", status.counters.parityErrors);
    out.line("swd.no_answers", status.counters.noAnswers);
    out.line("swd.attaches", status.counters.attaches);
    out.line("swd.slower_steps", status.counters.slowerSteps);
    // where the debug wire is sampled (Swd/Phy.hpp, SampleWindow): in one word, then the cycle an answer is taken at
    // behind the edge the target drives it at, and the cycles that read right around it - all 0 while there is none
    auto const sample = page.sample.value_or(Kvasir::Swd::SampleWindow{});
    auto const time
      = [&](int cycles) { return sampleTime(cycles, sample.cyclesPerBit, status.speed).count(); };
    out.line("swd.sample_margin",
             !page.sample      ? std::string_view{"none"}
             : sample.narrow() ? "narrow"
                               : "ok");
    out.signedLine("swd.sample_delay_cycles", sample.delay);
    out.signedLine("swd.sample_delay_ps", time(sample.delay));
    out.line("swd.sample_window_cycles", sample.width);
    out.signedLine("swd.sample_window_ps", time(sample.width));
    out.line("swd.cycles_per_bit", sample.cyclesPerBit);
    // the probe's own speed (SpeedCounts): counts since its start
    out.line("loop.turns", page.speed.turns);
    out.line("rtt.passes", page.speed.passes);
    out.line("rtt.capped_passes", page.speed.cappedPasses);
    out.line("rtt.bytes", page.speed.bytes);
    out.line("rtt.passes_by_time", page.speed.passesByTime);
    out.line("rtt.lists", page.speed.lists);
    out.line("rtt.lists_ended", page.speed.listsEnded);
    out.line("swd.clock_raises", page.speed.clockRaises);
    out.line("swd.late_fetches", page.speed.lateFetches);
    out.line("target.resets_seen", page.speed.resetsSeen);
    out.line("rtt.held_back", page.speed.heldBack);
    out.line("stream.held_bytes", page.speed.streamHeld);
    out.line("stream.blocks_lost", page.speed.blocksLost);
    out.line("stream.events_lost", page.speed.eventsLost);
    out.line("stream.orphaned_bytes", page.speed.orphaned);
    out.line("stream.stalled_clients", page.speed.stalledClients);
    // the last freeing of a stuck target (Service.hpp): 0 / none while there was none
    out.line("stuck.freeings", status.freed ? status.freed->number : 0U);
    out.line("stuck.last_step", status.freed ? freeStepName(status.freed->step) : "none");
    out.line("stuck.last_at_us", status.freed ? status.freed->at.count() : 0U);
    // halting debug (DHCSR.C_DEBUGEN), held while the target is in use (Service.hpp): held now, what the last use's
    // beginning found on core 0 (none before the first), the writes that set it, the ends of a use that cleared it or
    // left it on a halted core, when the last use ended (0: none yet)
    out.line("target.debug_held", debug.held ? 1U : 0U);
    out.line("target.debug_found",
             !debug.found   ? std::string_view{"none"}
             : *debug.found ? "1"
                            : "0");
    out.line("target.debug_sets", debug.sets);
    out.line("target.debug_clears", debug.clears);
    out.line("target.debug_kept_halted", debug.keptHalted);
    out.line("target.debug_given_at_us", debug.releasedAt ? debug.releasedAt->count() : 0U);
    // the flash writer as its last flashing left it (FlashState)
    auto const& flash = page.flash;
    out.line("flash.raised", flash.raised ? 1U : 0U);
    out.line("flash.measured", flash.measured ? 1U : 0U);
    out.line("flash.found_least_hz", flash.foundLeast.numerical_value_in(si::hertz));
    out.line("flash.found_hz", flash.found.numerical_value_in(si::hertz));
    out.line("flash.bound_hz", flash.bound.numerical_value_in(si::hertz));
    out.line("flash.divisor", flash.divisor);
    out.line("flash.windows_checked", flash.windowsChecked ? 1U : 0U);
    out.line("flash.sram1", flash.sram1 ? 1U : 0U);
    out.line("flash.lowered", flash.lowered);
    out.line("flash.barred", flash.barred ? 1U : 0U);
    if(flash.part) {
        auto const& id = *flash.part;
        out.text("flash.part_id ")
          .hex8((std::uint32_t{id[0]} << 16U) | (std::uint32_t{id[1]} << 8U) | id[2])
          .text("\n");
    } else {
        out.line("flash.part_id", std::string_view{"none"});
    }
    out.line("flash.copies", flash.copies);
    out.line("flash.copy_fallbacks", flash.copyFallBacks);
}

/// The most statusLines writes: 21 lines of a key (at most 19 characters) and a value (at most 20 digits, a name of
/// Limit::name or the build stamp of Limit::build), each with a space and a line end; then its own speed's fifteen and
/// halting debug's six, each key with its widest value ("none", 10 digits of a count, 20 of a time or of the bytes);
/// then the flash writer's thirteen (a hertz value 10 digits, the part's id as 0x and 8 hex digits) and the sample
/// window's six (a time: the widest count of cycles, each a period of 1 kHz).
inline constexpr std::size_t statusBytes{
  (21 * (19 + 1 + 20 + 1)) + Limit::name + Limit::build
  + (std::string_view{"loop.turns 4294967295\n"}.size()
     + std::string_view{"rtt.passes 4294967295\n"}.size()
     + std::string_view{"rtt.capped_passes 4294967295\n"}.size()
     + std::string_view{"rtt.bytes 18446744073709551615\n"}.size()
     + std::string_view{"rtt.passes_by_time 4294967295\n"}.size()
     + std::string_view{"rtt.lists 4294967295\n"}.size()
     + std::string_view{"rtt.lists_ended 4294967295\n"}.size()
     + std::string_view{"swd.clock_raises 4294967295\n"}.size()
     + std::string_view{"swd.late_fetches 4294967295\n"}.size()
     + std::string_view{"target.resets_seen 4294967295\n"}.size()
     + std::string_view{"rtt.held_back 4294967295\n"}.size()
     + std::string_view{"stream.held_bytes 4294967295\n"}.size()
     + std::string_view{"stream.blocks_lost 4294967295\n"}.size()
     + std::string_view{"stream.events_lost 4294967295\n"}.size()
     + std::string_view{"stream.orphaned_bytes 18446744073709551615\n"}.size()
     + std::string_view{"stream.stalled_clients 4294967295\n"}.size())
  + (std::string_view{"target.debug_held 1\n"}.size()
     + std::string_view{"target.debug_found none\n"}.size()
     + std::string_view{"target.debug_sets 4294967295\n"}.size()
     + std::string_view{"target.debug_clears 4294967295\n"}.size()
     + std::string_view{"target.debug_kept_halted 4294967295\n"}.size()
     + std::string_view{"target.debug_given_at_us 18446744073709551615\n"}.size())
  + (std::string_view{"flash.raised 1\n"}.size() + std::string_view{"flash.measured 1\n"}.size()
     + std::string_view{"flash.found_least_hz 4294967295\n"}.size()
     + std::string_view{"flash.found_hz 4294967295\n"}.size()
     + std::string_view{"flash.bound_hz 4294967295\n"}.size()
     + std::string_view{"flash.divisor 255\n"}.size()
     + std::string_view{"flash.windows_checked 1\n"}.size()
     + std::string_view{"flash.sram1 1\n"}.size() + std::string_view{"flash.lowered 255\n"}.size()
     + std::string_view{"flash.barred 1\n"}.size()
     + std::string_view{"flash.part_id 0x00FFFFFF\n"}.size()
     + std::string_view{"flash.copies 4294967295\n"}.size()
     + std::string_view{"flash.copy_fallbacks 4294967295\n"}.size())
  + (std::string_view{"swd.sample_margin narrow\n"}.size()
     + std::string_view{"swd.sample_delay_cycles -128\n"}.size()
     + std::string_view{"swd.sample_delay_ps -128000000000\n"}.size()
     + std::string_view{"swd.sample_window_cycles 255\n"}.size()
     + std::string_view{"swd.sample_window_ps 255000000000\n"}.size()
     + std::string_view{"swd.cycles_per_bit 255\n"}.size())};

/// What a search for probes learns of this one beside its name and control port (Discovery.hpp), as `status` and
/// `identity` have it.
constexpr uc_log::probe::discovery::ProbeInfo probeInfo(W::ProbeStatus const& status,
                                                        Identity const&       identity) {
    return {.schemaHash = schemaHash,
            .serial     = status.serial,
            .streamPort = identity.streamPort,
            .pagePort   = identity.pagePort,
            .sessions   = status.sessions,
            .build      = decltype(uc_log::probe::discovery::ProbeInfo::build)::of(
              std::string_view{status.build})};
}

/// The name of the service slook announces the probe as, "kvasir-probe.<name>", into `into`, cut to its size: slook
/// takes a string_view and keeps a copy. The name is the hostname its settings hold.
constexpr std::string_view serviceName(std::span<char>  into,
                                       std::string_view name) {
    std::size_t n{};
    for(std::string_view const part : {uc_log::probe::discovery::servicePrefix, name}) {
        for(char const c : part) {
            if(n == into.size()) { return {into.data(), n}; }
            into[n++] = c;
        }
    }
    return {into.data(), n};
}

/// The Service's status handed from the core that runs it to another: that one asks, the Service's core fills it at
/// its next look (serve()), the asker takes it. One asker, one server; the status itself is plain data in between
/// (acquire/release on the state word orders it).
class StatusMailbox {
public:
    /// The asker's: a new status wanted.
    void ask() {
        auto expected = State::idle;
        state_.compare_exchange_strong(expected, State::asked, std::memory_order_acq_rel);
    }

    /// The asker's: the status filled since the last take, or nothing (not yet filled).
    std::optional<PageStatus> take() {
        if(state_.load(std::memory_order_acquire) != State::filled) { return std::nullopt; }
        auto const out = status_;
        state_.store(State::idle, std::memory_order_release);
        return out;
    }

    /// The server's, at every turn of its loop: fills the status when asked (`fill(PageStatus&)`).
    template<typename F>
    void serve(F&& fill) {
        if(state_.load(std::memory_order_acquire) != State::asked) { return; }
        fill(status_);
        state_.store(State::filled, std::memory_order_release);
    }

private:
    enum class State : std::uint8_t { idle, asked, filled };
    std::atomic<State> state_{State::idle};
    PageStatus         status_{};
};

}   // namespace KvasirProbe
