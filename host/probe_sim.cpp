// probe_sim: a Kvasir debug probe without the board and without a target. The firmware's core serves its clients over
// TCP as the board does, and the target behind it is simulated (an RP2350's debug port and cores over 520 KiB of RAM
// that holds what is written into it). For trying the printer's probe backend and the tools on a PC:
//
//   probe_sim [--control-port N] [--stream-port N] [--port N] [--any] [--ports-file FILE]
//             [--discovery-port N] [--page-port N] [--dap-port N] [--debug-key-file FILE] [--steered]
//             [--firmware DIR [--period-ms N] [--lines N]
//                             [--boot-every N [--announce [--banner N]] [--boots-unread]]
//                             [--cut-every N] [--logged-file FILE]]
//             [--flash [--flash-chip ID] [--chip-id ID] [--fail-stage] [--build-at-write-call N]]
//
// The ports default to the probe's own (15373, 15374); 0 takes any free one, and the ones taken are printed.
// --port N: the control port N and the stream port right above it, as a printer reaches a probe at `host:N` (0: any
// free pair). --any listens on every address instead of 127.0.0.1. --ports-file: the two ports, written once it
// listens (for a script that started it with 0). --discovery-port N: it answers a search for probes
// (slook, uc_log/probe/Discovery.hpp) sent to that UDP port - the probe's own is 7331; no multicast group is joined, a
// client asks the address. --page-port N: the diagnostics page on that TCP port (GET /). Both: 0 is any free port, the
// one taken is printed. --dap-port N: CMSIS-DAP for a debugger on that TCP port, as the probe serves it on 4441 to
// OpenOCD's `cmsis-dap backend tcp` (its 8-byte header in front of every packet; core/CmsisDap.hpp); 0 is any free
// port, the one taken is printed and is the ports file's third number. --debug-key-file FILE: the simulated chip is locked by the debug key in FILE (32 hexadecimal
// digits, as the printer's --debug_key_file takes it) until a client's Attach enters it. Ctrl-C ends it. The probe's
// time is the machine's clock: what a client asks to last a second (a wait, a profile, the reset line held low) lasts
// one. Every start is another run of the probe (Welcome::run), as every boot of a probe is: started again on the same
// port, it is a probe that restarted.
//
// --steered: a test moves the probe's time. `pass N` on the standard input, a line of its own: the probe's time goes on by
// N ms at once, the probe lives through it (SimServer::passTime), and one line on the standard output says it did and
// what the firmware's log is then: "passed N ms: L lines logged, B bytes unread, runs, at T ms" - or "waits", where the
// firmware logs no line more before what it logged is read; T is the probe's time, read in front of the rest. What a probe does or leaves "after a while" is seen without waiting
// for that while; `pass 0` only asks. `build`: the firmware (--firmware) is built anew - its files in DIR are the next
// build's, "built N" says so (N counts them), and the target runs the one it has. `flash`: another tool flashes what is
// in DIR and resets the target, once a reader has taken what the firmware logged (--flash: a client flashes it).
//
// --firmware DIR: the simulated target runs a firmware that logs (host/kvasir_probe/sim/SimFirmware.hpp) - a line
// every --period-ms (100) until --lines (0: for ever) are logged - and DIR gets the map, the string catalog and the
// image file a printer reads that log with. Every build of it says another thing ("simulated line 7", then "line 7 of
// build 1") and has its control block elsewhere:
//
//   uc_log_printer --backend probe --host 127.0.0.1[:N] --device RP2350_M33_0 --speed 25000 --build_command true
//       --map_file DIR/sim.map --hex_file DIR/sim.hex --string_constants_file DIR/sim_string_constants.json
//       --log_dir DIR/log
//
// The firmware loses no line: it waits while its ring is full (--logged-file FILE: the number of lines it has logged
// is written there - whole, by a rename - as it grows, at most every 20 ms, and exact wherever the firmware waits or
// ends: whether it waited for a reader shows from outside). --boot-every N: the target resets after every N lines (--announce: each reset announced as Kvasir's
// AnnouncedReset::announce does it - the ack waited for 500 ms at most where a host listens, 100 ms of grace behind
// it - and each boot waits up to 3 s for a host to listen before it logs, as AnnouncedReset::waitForPrinter; these
// times are the probe's, so `pass` moves them too),
// once a reader has taken them. --banner N (with --announce): a boot logs its first N lines before that wait, as
// test_examples 80 logs its banner and boot report - lines that stand in the ring while no host is there; the boot
// behind a client's reset then waits for a host too (without it that boot logs at once). --boots-unread: the reset
// does not wait for a reader - as a real firmware's: what nobody took by then is gone with it, and only the count of
// boots that logged tells. --cut-every N: every connection is cut after every N lines, as a network that fails cuts
// them.
//
// --flash: core 0's access port reaches a simulated RP2350 with its boot ROM and 2 MiB of flash (kvasir_devices
// test/swd/SimRp2350.hpp) that a client flashes with FlashBegin, FlashPlan, FlashData, FlashSync, FlashVerify,
// FlashEnd; the firmware's log is in that chip's RAM, and the firmware boots again (its control block as new) once the
// chip runs its image after a reset of core 0 - a flashing writes over that RAM. --flash-chip ID: the flash part's
// JEDEC id, six hex digits (ef4016: a W25Q32JV-IQ of 4 MiB with its row's times; an id without a row: a part flashed by
// sectors). --chip-id ID: the chip's own id, 16 hex digits - what the serial number of a probe on that chip is made of.
// --fail-stage: the second sector of the first stage in the target's RAM (an image from the flash's first
// sector: its second one) arrives corrupt at both of the probe's writes, once - that FlashData is refused corrupt, its
// host sends it again. --build-at-write-call N: the firmware is built anew, as by `build`, at the start of the n-th
// erase or program call of the flash part: under a client that flashes the build before.
//
// The probe as a product (host/kvasir_probe/sim/SimProduct.hpp): --settings FILE keeps its settings in FILE across
// runs (else in memory, for one run). --build STAMP: the build stamp of the image it starts with (Status, the
// update's Hello). Its firmware is updated with probe_update as a board's is; a new image is kept once a client
// reached it and it brought a target up or ran for half of --trial-ms (60000), and gives itself up after --trial-ms
// without a client. --update-dead: a new image never comes up
// (nothing answers until its trial time is over, then the image before it runs again). --lose-commit-reply: the
// reply to an update's Commit never reaches its client (the link fails at that moment), the probe restarts into the
// image all the same.
//
//   probe_sim --make-image FILE [--build STAMP] [--image-bytes N]
//
// writes an image of the simulated probe's firmware with that stamp (N bytes behind its header) and ends: what
// probe_update sends to it.
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <kvasir_probe/sim/ProbeSimOptions.hpp>
#include <kvasir_probe/sim/SimFirmware.hpp>
#include <kvasir_probe/sim/SimProduct.hpp>
#include <kvasir_probe/sim/SimServer.hpp>
#include <kvasir_probe/sim/SimSide.hpp>
#include <mutex>
#include <optional>
#include <poll.h>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <uc_log/probe/DebugKeyText.hpp>
#include <unistd.h>
#include <utility>

namespace {

KvasirProbe::SimServer*    running = nullptr;
std::atomic<bool>          stopping{};
std::atomic<std::uint32_t> linesLogged{};   // by the simulated firmware
std::atomic<bool> waitsForReader{};   // it logs nothing more before a reader took what there is

// The builds of the simulated firmware: which one its files are (`build`, --build-at-write-call), and whether another
// tool is to flash it (`flash`).
struct Builds {
    std::mutex            mutex{};
    std::filesystem::path directory{};
    std::uint8_t          newest{};
    bool                  flashDue{};
};

Builds builds;

void buildAnew() {
    std::scoped_lock<std::mutex> const lock{builds.mutex};
    ++builds.newest;
    if(!KvasirProbe::SimFirmware::writeFiles(builds.directory, {.number = builds.newest})) {
        std::fprintf(stderr,
                     "probe_sim: cannot write the firmware's files into %s\n",
                     builds.directory.c_str());
    }
    std::printf("built %u\n", unsigned{builds.newest});
    std::fflush(stdout);
}

void flashNewest() {
    std::scoped_lock<std::mutex> const lock{builds.mutex};
    builds.flashDue = true;
}

// The build another tool is to flash now; once for each `flash`.
std::optional<KvasirProbe::SimFirmware::Image> flashDue() {
    std::scoped_lock<std::mutex> const lock{builds.mutex};
    if(!std::exchange(builds.flashDue, false)) { return std::nullopt; }
    return KvasirProbe::SimFirmware::Image{.number = builds.newest};
}

void onSignal(int) {
    stopping.store(true);
    if(running != nullptr) { running->stop(); }
}

int usage() {
    std::fputs(
      "usage: probe_sim [--control-port N] [--stream-port N] [--port N] [--any] "
      "[--ports-file FILE]\n"
      "                 [--discovery-port N] [--page-port N] [--dap-port N] [--debug-key-file "
      "FILE] [--steered]\n"
      "                 [--firmware DIR [--period-ms N] [--lines N]\n"
      "                                 [--boot-every N [--announce [--banner N]] "
      "[--boots-unread]]\n"
      "                                 [--cut-every N] [--logged-file FILE]]\n"
      "                 [--flash [--flash-chip ID] [--chip-id ID] [--fail-stage] "
      "[--build-at-write-call N]]\n"
      "                 [--settings FILE] [--build STAMP] [--trial-ms N] [--update-dead] "
      "[--lose-commit-reply]\n"
      "       probe_sim --make-image FILE [--build STAMP] [--image-bytes N]\n",
      stderr);
    return 2;
}

// `lines` into `file`, whole: a reader never sees half a number.
void writeLogged(std::filesystem::path const& file,
                 std::uint32_t                lines) {
    auto part = file;
    part += ".part";
    {
        std::ofstream out{part, std::ios::trunc};
        out << lines << '\n';
    }
    std::error_code error;
    std::filesystem::rename(part, file, error);
}

// --logged-file, from the firmware's thread.
class LoggedFile {
public:
    explicit LoggedFile(std::filesystem::path file) : file_{std::move(file)} {}

    /// The firmware goes on: at most every 20 ms.
    void grown(std::uint32_t lines) {
        if(std::chrono::steady_clock::now() - writtenAt_ >= std::chrono::milliseconds{20}) {
            stands(lines);
        }
    }

    /// The firmware waits, or is at its end: the number is exact from here on.
    void stands(std::uint32_t lines) {
        if(file_.empty() || lines == written_) { return; }
        written_   = lines;
        writtenAt_ = std::chrono::steady_clock::now();
        writeLogged(file_, lines);
    }

private:
    std::filesystem::path                 file_;
    std::uint32_t                         written_{};
    std::chrono::steady_clock::time_point writtenAt_{};
};

// A reset announced (Kvasir_SDK Runtime/AnnouncedReset.hpp announceVia): where a host listens, the request, the ack
// waited for (500 ms at most), the grace behind it (100 ms). `over`: the boot that asks is over (a client's reset of
// the core) - nothing more is waited for.
void announceReset(KvasirProbe::SimServer&      server,
                   KvasirProbe::SimFirmware&    firmware,
                   std::function<bool()> const& over) {
    if(!firmware.listened()) { return; }
    auto const request = firmware.announce();
    auto const end     = server.time() + std::chrono::milliseconds{500};
    while(!stopping.load() && !firmware.acknowledged(request) && !over() && server.time() < end) {
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
    if(!firmware.acknowledged(request)) { return; }
    auto const gone = server.time() + std::chrono::milliseconds{100};
    while(!stopping.load() && server.time() < gone) {
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
}

// The boot waits for a host to listen (AnnouncedReset::waitForPrinter, test_examples 80's 3 s) - or until it is
// `over`: the host that listens behind a client's reset listens to the next boot. Looked at every 50 us: a firmware
// sees the host within microseconds of its arming, and what it does next (its reset asked for) meets a printer whose
// session has not made its first pass yet.
void waitForListener(KvasirProbe::SimServer&         server,
                     KvasirProbe::SimFirmware const& firmware,
                     std::function<bool()> const&    over) {
    auto const end = server.time() + std::chrono::seconds{3};
    while(!stopping.load() && !firmware.listened() && !over() && server.time() < end) {
        std::this_thread::sleep_for(std::chrono::microseconds{50});
    }
}

// --steered: the commands of the standard input, until it closes or the program stops.
void steer(KvasirProbe::SimServer&             server,
           KvasirProbe::ProbeSimOptions const& o) {
    std::string said;
    while(!stopping.load()) {
        pollfd p{.fd = STDIN_FILENO, .events = POLLIN, .revents = 0};
        if(::poll(&p, 1, 50) <= 0) { continue; }
        std::array<char, 256> chunk{};
        auto const            n = ::read(STDIN_FILENO, chunk.data(), chunk.size());
        if(n <= 0) { return; }
        said.append(chunk.data(), static_cast<std::size_t>(n));
        for(auto end = said.find('\n'); end != std::string::npos; end = said.find('\n')) {
            auto const                 line = said.substr(0, end);
            constexpr std::string_view pass{"pass "};
            auto const                 time
              = line.starts_with(pass)
                ? KvasirProbe::ProbeSimDetail::number(std::string_view{line}.substr(pass.size()))
                : std::nullopt;
            said.erase(0, end + 1);
            if(line == "build" && !o.firmware.empty()) {
                buildAnew();
                continue;
            }
            if(line == "flash" && !o.firmware.empty() && !o.flash) {
                flashNewest();
                continue;
            }
            if(!time) {
                std::fprintf(stderr, "probe_sim: no command \"%s\"\n", line.c_str());
                continue;
            }
            server.passTime(std::chrono::milliseconds{*time});
            auto const at = std::chrono::duration_cast<std::chrono::milliseconds>(server.time());
            // in this order: a line logged behind the first look shows as unread bytes, never as read ones
            bool const waits  = waitsForReader.load();
            auto const logged = linesLogged.load();
            std::printf("passed %u ms: %u lines logged, %u bytes unread, %s, at %lld ms\n",
                        static_cast<unsigned>(*time),
                        static_cast<unsigned>(logged),
                        static_cast<unsigned>(KvasirProbe::SimFirmware::unread(server)),
                        waits ? "waits" : "runs",
                        static_cast<long long>(at.count()));
            std::fflush(stdout);
        }
    }
}

// The simulated target's firmware, until the program stops: a line every period; where the ring is full, the same
// line again a little later.
void runFirmware(KvasirProbe::SimServer&             server,
                 KvasirProbe::ProbeSimOptions const& o) {
    KvasirProbe::SimFirmware firmware{server};
    LoggedFile               told{o.loggedFile};
    std::uint32_t            inBoot{};   // lines the boot that runs has logged
    // it has still to wait for a host to listen, behind its banner (the first boot too where boots log one: its
    // reset would not wait for a printer that is still starting)
    bool waits{o.announce && o.banner != 0};
    // a client reset the core and the image boots again behind it (--flash): the boot that runs is over
    std::function<bool()> const over{[&] { return o.flash && firmware.resetSeen(); }};
    // the reset waits for a reader of what is logged, as long as it is not `over`
    auto const untilRead = [&] {
        told.stands(firmware.lines());
        waitsForReader.store(true);
        while(!stopping.load() && !firmware.read() && !over()) {
            std::this_thread::sleep_for(std::chrono::milliseconds{1});
        }
        waitsForReader.store(false);
    };
    while(!stopping.load() && (o.lines == 0 || firmware.lines() != o.lines)) {
        told.grown(firmware.lines());
        if(auto const image = flashDue()) {
            untilRead();
            firmware.flash(*image);
            inBoot = 0;
            waits  = o.announce && o.banner != 0;
        }
        if(o.flash && firmware.bootBehindReset()) {
            // a client's reset: a boot of the tour like any other where boots log a banner first (--banner: it waits
            // for a host behind it); without one it logs at once
            inBoot = 0;
            waits  = o.announce && o.banner != 0;
        }
        if(waits && inBoot == o.banner) {
            told.stands(firmware.lines());
            waitForListener(server, firmware, over);
            waits = false;
            continue;   // (a client's reset in the wait: the boot behind it comes first)
        }
        if(!firmware.log()) {
            told.stands(firmware.lines());
            waitsForReader.store(true);
            std::this_thread::sleep_for(std::chrono::milliseconds{1});
            continue;
        }
        waitsForReader.store(false);
        ++inBoot;
        auto const logged = firmware.lines();
        linesLogged.store(logged);
        if(o.cutEvery != 0 && logged % o.cutEvery == 0) { server.dropClients(); }
        if(o.bootEvery != 0 && inBoot == o.bootEvery && logged != o.lines) {
            // a reset once its log is read: the lines of the boot that ends are a reader's, whole (--boots-unread:
            // read or not)
            told.stands(logged);
            if(!o.bootsUnread) { untilRead(); }
            if(o.announce && !over()) { announceReset(server, firmware, over); }
            if(over()) { continue; }   // a client's reset came first: its boot is the next one
            firmware.boot();
            inBoot = 0;
            waits  = o.announce;
        }
        std::this_thread::sleep_for(o.period);
    }
    told.stands(firmware.lines());
}

}   // namespace

int main(int    argc,
         char** argv) {
    auto const options = KvasirProbe::parseProbeSimOptions(
      std::span<char const* const>{argv, static_cast<std::size_t>(argc)});
    if(!options) { return usage(); }
    auto const& o = *options;
    if(!o.makeImage.empty()) {
        auto const header = KvasirProbe::SimSlot::headerBytes;
        auto const image  = KvasirProbe::SimSlot::makeImage(
          o.build.empty() ? KvasirProbe::SimProduct::firstBuild : std::string_view{o.build},
          o.imageBytes > header ? o.imageBytes - header : 0);
        std::ofstream out{o.makeImage, std::ios::binary | std::ios::trunc};
        for(auto const b : image) { out.put(static_cast<char>(b)); }
        if(!out) {
            std::fprintf(stderr, "probe_sim: cannot write %s\n", o.makeImage.c_str());
            return 1;
        }
        return 0;
    }
    builds.directory = o.firmware;
    if(!o.firmware.empty() && !KvasirProbe::SimFirmware::writeFiles(o.firmware, {})) {
        std::fprintf(stderr,
                     "probe_sim: cannot write the firmware's files into %s\n",
                     o.firmware.c_str());
        return 1;
    }
    // static: the signal handler's pointer to it is good for as long as the program runs, whichever way main ends
    static KvasirProbe::SimServer server{o.control, o.stream, o.any, o.pair};
    if(!o.build.empty()) { server.firstBuild(o.build); }
    if(!o.settings.empty()) { server.settingsFile(o.settings); }
    server.trialTime(o.trial);
    server.updateDead(o.updateDead);
    server.loseCommitReply(o.loseCommitReply);
    server.followClock();
    if(o.flash) {
        server.useFlashChip(o.flashChip);
        if(o.chipId) { server.chipId(*o.chipId); }
        if(o.failStage) { server.failStage(); }
        if(o.buildAtWriteCall) {
            server.onWriteCall([at = *o.buildAtWriteCall](unsigned call) {
                if(call == at) { buildAnew(); }
            });
        }
        server.countWriteCalls(o.cutAtWriteCall, o.cutFlashFile);
    }
    server.startRun(std::random_device{}());   // another start, another run
    if(!o.debugKeyFile.empty()) {
        std::ifstream     in{o.debugKeyFile};
        std::string const text{std::istreambuf_iterator<char>{in},
                               std::istreambuf_iterator<char>{}};
        auto const        key = uc_log::probe::parseDebugKey(text);
        if(!in || !key) {
            // why, never what the file holds
            std::fprintf(stderr,
                         "probe_sim: %s holds no debug key (32 hexadecimal digits)\n",
                         o.debugKeyFile.c_str());
            return 1;
        }
        server.lock(*key);
        std::printf("probe_sim: the chip is locked by the debug key in %s\n",
                    o.debugKeyFile.c_str());
    }
    if(o.dapPort) {
        server.listenDap(*o.dapPort);
        std::printf("probe_sim: CMSIS-DAP on TCP port %u\n",
                    static_cast<unsigned>(server.dapPort()));
    }
    KvasirProbe::SimSide side{server, o.discoveryPort, o.pagePort, o.any};
    if(o.discoveryPort) {
        std::printf("probe_sim: answers a search on UDP port %u\n",
                    static_cast<unsigned>(side.discoveryPort()));
    }
    if(o.pagePort) {
        std::printf("probe_sim: diagnostics page on port %u\n",
                    static_cast<unsigned>(side.pagePort()));
    }
    running = &server;
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::printf("probe_sim: control port %u, stream port %u, on %s\n",
                static_cast<unsigned>(server.controlPort()),
                static_cast<unsigned>(server.streamPort()),
                o.any ? "every address" : "127.0.0.1");
    std::fflush(stdout);
    if(!o.portsFile.empty()) {
        // written whole, then named: a reader of the name never sees half a line
        auto const whole = std::filesystem::path{o.portsFile};
        auto       part  = whole;
        part += ".part";
        {
            std::ofstream out{part, std::ios::trunc};
            out << server.controlPort() << ' ' << server.streamPort();
            if(o.dapPort) { out << ' ' << server.dapPort(); }
            out << '\n';
        }
        std::error_code error;
        std::filesystem::rename(part, whole, error);
        if(error) {
            std::fprintf(stderr, "probe_sim: cannot write %s\n", o.portsFile.c_str());
            return 1;
        }
    }
    std::jthread firmware;
    if(!o.firmware.empty()) {
        firmware = std::jthread{[&o] { runFirmware(server, o); }};
    }
    std::jthread steering;
    if(o.steered) {
        steering = std::jthread{[&o] { steer(server, o); }};
    }
    server.run();
    stopping.store(true);
    running = nullptr;
    return 0;
}
