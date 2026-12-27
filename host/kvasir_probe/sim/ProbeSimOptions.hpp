#pragma once
// probe_sim's command line (host/probe_sim.cpp says what each option does), parsed where a test reaches it.
#include <array>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <kvasir_probe/sim/SimProduct.hpp>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>

namespace KvasirProbe {

struct ProbeSimOptions {
    std::uint16_t control{15373};
    std::uint16_t stream{15374};
    bool          pair{};
    bool          any{};
    std::string   portsFile{};
    // the search's UDP port and the diagnostics page's TCP port (0: any free one); none: not served
    std::optional<std::uint16_t> discoveryPort{};
    std::optional<std::uint16_t> pagePort{};
    // CMSIS-DAP over TCP (OpenOCD's TCP backend) on this port (0: any free one); none: not served
    std::optional<std::uint16_t> dapPort{};
    std::string debugKeyFile{};   // the chip locked by the key in it; empty: not locked
    std::string firmware{};       // the directory its files go to; empty: the target runs nothing
    std::chrono::milliseconds period{100};   // between the simulated firmware's log lines
    std::uint32_t             lines{};
    std::uint32_t             bootEvery{};
    // every boot of --boot-every announced, as test_examples 80's tour: the reset waits for a listening host's ack
    // (500 ms at most), and the next boot waits up to 3 s for a host to listen before it logs
    bool announce{};
    // the lines a boot of an --announce tour logs before it waits for a host to listen (test_examples 80's banner
    // and boot report): what a boot holds for a reader that is not there yet. Fewer than --boot-every
    std::uint32_t banner{};
    // a boot's reset comes when its lines are logged, read or not - a real firmware's does: what nobody read is gone
    bool          bootsUnread{};
    std::uint32_t cutEvery{};
    // the number of lines the firmware has logged, written there as it grows; empty: not written
    std::string loggedFile{};
    // commands from the standard input (host/probe_sim.cpp: `pass N`, `build`, `flash`)
    bool steered{};
    bool flash{};
    // the flash part's JEDEC id (9Fh): a part of SimFlashPart.hpp's rows by its id, else one without a row; only with
    // --flash
    std::optional<std::array<std::uint8_t, 3>> flashChip{};
    // the simulated chip's own id, which the serial number of a probe on such a chip is made of (SimServer::chipId);
    // only with --flash
    std::optional<std::uint64_t> chipId{};
    // the second sector of the first stage in the target's RAM arrives corrupt at both of the probe's writes, once:
    // its first FlashData is refused corrupt (SimServer::failStage); only with --flash
    bool failStage{};
    // every connection cut at the start of the n-th erase or program call of the flash chip (SimServer::
    // countWriteCalls); only with --flash
    std::optional<std::uint32_t> cutAtWriteCall{};
    std::string cutFlashFile{};   // the flash as the cut left it; only with --cut-at-write-call
    // the firmware is built anew at the start of that call, its files are the next build's; only with --flash and
    // --firmware
    std::optional<std::uint32_t> buildAtWriteCall{};
    std::string                  settings{};   // the settings' file; empty: in memory
    std::string                  build{};      // empty: SimProduct's own
    std::chrono::milliseconds    trial{60'000};
    bool                         updateDead{};
    bool                         loseCommitReply{};
    std::string                  makeImage{};   // only write an image to this file
    std::uint32_t                imageBytes{};
};

namespace ProbeSimDetail {
    inline std::optional<std::uint32_t> number(std::string_view text) {
        std::uint32_t value{};
        auto const [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
        if(error != std::errc{} || end != text.data() + text.size()) { return std::nullopt; }
        return value;
    }

    /// Six hex digits, the JEDEC id's three bytes in the order 9Fh returns them (ef4016: EFh 40h 16h).
    inline std::optional<std::array<std::uint8_t,
                                    3>>
    jedecId(std::string_view text) {
        if(text.size() != 6) { return std::nullopt; }
        std::array<std::uint8_t, 3> id{};
        for(std::size_t i = 0; i != id.size(); ++i) {
            auto const [end, error]
              = std::from_chars(text.data() + (2 * i), text.data() + (2 * i) + 2, id[i], 16);
            if(error != std::errc{} || end != text.data() + (2 * i) + 2) { return std::nullopt; }
        }
        return id;
    }

    /// Sixteen hex digits, a chip's id as a person reads it: its highest digit first.
    inline std::optional<std::uint64_t> chipId(std::string_view text) {
        std::uint64_t value{};
        auto const [end, error]
          = std::from_chars(text.data(), text.data() + text.size(), value, 16);
        if(text.size() != 16 || error != std::errc{} || end != text.data() + text.size()) {
            return std::nullopt;
        }
        return value;
    }
}   // namespace ProbeSimDetail

/// `arguments` as main() has them, the program's name first. nullopt: not a command line probe_sim takes.
inline std::optional<ProbeSimOptions> parseProbeSimOptions(std::span<char const* const> arguments) {
    ProbeSimOptions o{};
    for(std::size_t i = 1; i < arguments.size(); ++i) {
        std::string_view const argument{arguments[i]};
        if(argument == "--any") {
            o.any = true;
            continue;
        }
        if(argument == "--flash") {
            o.flash = true;
            continue;
        }
        if(argument == "--fail-stage") {
            o.failStage = true;
            continue;
        }
        if(argument == "--update-dead") {
            o.updateDead = true;
            continue;
        }
        if(argument == "--lose-commit-reply") {
            o.loseCommitReply = true;
            continue;
        }
        if(argument == "--announce") {
            o.announce = true;
            continue;
        }
        if(argument == "--boots-unread") {
            o.bootsUnread = true;
            continue;
        }
        if(argument == "--steered") {
            o.steered = true;
            continue;
        }
        if(i + 1 >= arguments.size()) { return std::nullopt; }
        std::string_view const value{arguments[++i]};
        if(argument == "--ports-file") {
            o.portsFile = value;
        } else if(argument == "--firmware") {
            o.firmware = value;
        } else if(argument == "--settings") {
            o.settings = value;
        } else if(argument == "--build") {
            if(value.empty() || value.size() > SimSlot::buildBytes) { return std::nullopt; }
            o.build = value;
        } else if(argument == "--make-image") {
            o.makeImage = value;
        } else if(argument == "--debug-key-file") {
            o.debugKeyFile = value;
        } else if(argument == "--logged-file") {
            o.loggedFile = value;
        } else if(argument == "--cut-flash-file") {
            o.cutFlashFile = value;
        } else if(argument == "--chip-id") {
            auto const id = ProbeSimDetail::chipId(value);
            if(!id) { return std::nullopt; }
            o.chipId = id;
        } else if(argument == "--flash-chip") {
            auto const id = ProbeSimDetail::jedecId(value);
            if(!id) { return std::nullopt; }
            o.flashChip = id;
        } else {
            auto const n = ProbeSimDetail::number(value);
            if(!n) { return std::nullopt; }
            if(argument == "--control-port" && *n <= 0xFFFF) {
                o.control = static_cast<std::uint16_t>(*n);
            } else if(argument == "--stream-port" && *n <= 0xFFFF) {
                o.stream = static_cast<std::uint16_t>(*n);
            } else if(argument == "--port" && *n < 0xFFFF) {
                o.control = static_cast<std::uint16_t>(*n);
                o.pair    = true;
            } else if(argument == "--discovery-port" && *n <= 0xFFFF) {
                o.discoveryPort = static_cast<std::uint16_t>(*n);
            } else if(argument == "--page-port" && *n <= 0xFFFF) {
                o.pagePort = static_cast<std::uint16_t>(*n);
            } else if(argument == "--dap-port" && *n <= 0xFFFF) {
                o.dapPort = static_cast<std::uint16_t>(*n);
            } else if(argument == "--period-ms") {
                o.period = std::chrono::milliseconds{*n};
            } else if(argument == "--lines") {
                o.lines = *n;
            } else if(argument == "--boot-every") {
                o.bootEvery = *n;
            } else if(argument == "--banner") {
                o.banner = *n;
            } else if(argument == "--cut-every") {
                o.cutEvery = *n;
            } else if(argument == "--cut-at-write-call" && *n != 0) {
                o.cutAtWriteCall = n;
            } else if(argument == "--build-at-write-call" && *n != 0) {
                o.buildAtWriteCall = n;
            } else if(argument == "--trial-ms") {
                o.trial = std::chrono::milliseconds{*n};
            } else if(argument == "--image-bytes" && *n <= SimSlot::capacityBytes) {
                o.imageBytes = *n;
            } else {
                return std::nullopt;
            }
        }
    }
    if((o.chipId || o.flashChip || o.failStage || o.cutAtWriteCall || o.buildAtWriteCall)
       && !o.flash)
    {
        return std::nullopt;
    }
    if(o.buildAtWriteCall && o.firmware.empty()) { return std::nullopt; }       // nothing to build
    if(!o.cutFlashFile.empty() && !o.cutAtWriteCall) { return std::nullopt; }   // no cut to write
    if(!o.loggedFile.empty() && o.firmware.empty()) { return std::nullopt; }    // nothing logs
    if(o.announce && o.bootEvery == 0) { return std::nullopt; }      // nothing to announce
    if(o.bootsUnread && o.bootEvery == 0) { return std::nullopt; }   // no boot
    // a banner is what a boot logs before it waits for a listener: of a tour that announces, and not the whole boot
    if(o.banner != 0 && (!o.announce || o.banner >= o.bootEvery)) { return std::nullopt; }
    return o;
}

}   // namespace KvasirProbe
