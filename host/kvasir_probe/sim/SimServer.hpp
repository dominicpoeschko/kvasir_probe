#pragma once
// The probe's core on the simulated platform (SimPlatform.hpp), served over TCP as the board serves it: a control port
// and a stream port, as many clients as the probe has sessions. For probe_sim, and for the tests that talk to a probe
// the way the printer does. Nothing of the core shows here: a program on the printer's side of the wire can include
// this header.
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <uc_log/probe/Discovery.hpp>
#include <vector>

namespace KvasirProbe {

enum class Renamed : std::uint8_t;   // core/Product.hpp

class SimServer {
public:
    /// Listens on 127.0.0.1 - or, with `everyAddress`, on every address of the machine. A port of 0: any free one.
    /// `streamBehindControl`: the stream port is the one above the control port, as on a probe (`streamPort` is not
    /// looked at; with a control port of 0, any free port whose next one is free too).
    /// A port that cannot be had ends the program with the reason on stderr.
    SimServer(std::uint16_t controlPort,
              std::uint16_t streamPort,
              bool          everyAddress        = false,
              bool          streamBehindControl = false);
    ~SimServer();

    SimServer(SimServer const&)            = delete;
    SimServer& operator=(SimServer const&) = delete;

    [[nodiscard]] std::uint16_t controlPort() const;
    [[nodiscard]] std::uint16_t streamPort() const;

    /// CMSIS-DAP over TCP as OpenOCD's TCP backend speaks it (core/CmsisDap.hpp Cmsis::Tcp), on `port` (0: any free
    /// one) of the addresses the server listens on: a connection takes a control slot, as on the board. Before run().
    void listenDap(std::uint16_t port);
    /// The CMSIS-DAP port; 0 without listenDap().
    [[nodiscard]] std::uint16_t dapPort() const;

    /// Serves its clients until stop(). stop() may come from another thread or a signal handler.
    void run();
    void stop();

    /// The probe's time follows the machine's clock from here on (SimPlatform::followClock): for a program a person
    /// or a printer talks to. Without it time is a counter - a test's choice.
    void followClock();

    /// The probe's time goes on by `time` at once, and the probe lives through it: what it does by itself in that
    /// time (a pause that ends, a place read for a client that is away) is done when this returns. No client is served
    /// meanwhile. For a test of what the probe does later, or leaves, with nobody waiting for it. From another
    /// thread than run()'s.
    void passTime(std::chrono::milliseconds time);
    /// The probe's time so far, passTime()'s included.
    [[nodiscard]] std::chrono::nanoseconds time();

    /// The probe's run (Welcome::run, SimPlatform::bootNonce): drawn at each start of a program, as a probe draws one
    /// at its boot - a printer knows a probe that started again by it.
    void startRun(std::uint32_t run);

    // ---- the probe as a product (SimProduct.hpp), before run()
    /// Its settings kept in this file (it need not be there yet), instead of in memory.
    void settingsFile(std::string const& path);
    /// The build stamp of the image it starts with.
    void firstBuild(std::string_view stamp);
    /// How long a new image waits for a client before it gives itself up.
    void trialTime(std::chrono::milliseconds time);
    /// A new image never comes up: nothing is answered until its trial time is over, then the image before runs.
    void updateDead(bool dead);
    /// The reply to an update's Commit never leaves: the client's connection ends without it, as a link that fails at
    /// that moment ends it, and the probe restarts into the image all the same.
    void loseCommitReply(bool lose);
    /// Starts of the probe since the program began (a Reboot, an update, a fall back).
    [[nodiscard]] unsigned restarts();

    // ---- the simulated target, from another thread than run()'s
    /// The target as hold() hands it: the calls below of the same names, with nothing of a client between them.
    class Target {
    public:
        [[nodiscard]] std::uint32_t word(std::uint32_t address);
        void                        setWord(std::uint32_t address,
                                            std::uint32_t value);
        void                        setBytes(std::uint32_t              address,
                                             std::span<std::byte const> bytes);
        void                        resetCore();
        [[nodiscard]] bool          firmwareRuns();
        [[nodiscard]] unsigned      coreResets();
        /// A word of the flash at its address in the chip's memory map; nullopt outside it, and without
        /// useFlashChip().
        [[nodiscard]] std::optional<std::uint32_t> flashWord(std::uint32_t address);

    private:
        friend class SimServer;

        explicit Target(SimServer& server) : server_{server} {}

        SimServer& server_;
    };

    /// `use` with the target held: no client's access, reset or flashing step comes between its reads and writes -
    /// a step of a firmware that a reset cuts on a chip (a boot's init) is all in front of such a reset or all behind
    /// it. What `use` returns.
    bool hold(std::function<bool(Target&)> const& use);

    [[nodiscard]] std::uint32_t word(std::uint32_t address);
    void                        setWord(std::uint32_t address,
                                        std::uint32_t value);
    /// `bytes` into the target's RAM at `address`, at once for whoever reads it through the probe.
    void setBytes(std::uint32_t              address,
                  std::span<std::byte const> bytes);
    /// Every connection is cut, as a network that fails cuts them: what was on its way is gone, the clients find
    /// their connections dead, the probe goes on listening.
    void dropClients();
    /// The bytes of its clients' streams (their opening, their acknowledgements) the probe has taken since the
    /// program began.
    [[nodiscard]] std::uint64_t streamTaken();
    /// Core 0 was reset by something that is not the probe.
    void resetCore();
    /// The program both cores run, as their sampled program counters tell it: round the instructions from `first`
    /// to `last`. Without it every sample is of an address not sampled before.
    void runLoop(std::uint32_t first,
                 std::uint32_t last);
    /// The target loses its power and has it again: its debug port is dormant.
    void powerCycle();
    /// Nothing drives the debug wires any more, or the target is back on them.
    void unplug(bool unplugged);
    /// Core 0's access port reaches a simulated RP2350 with its boot ROM and flash (SimPlatform::useFlashChip) that a
    /// client can flash, and the RAM the calls above and below reach is that chip's. Before run(). `part`: the JEDEC
    /// id of its flash part - a row of SimFlashPart.hpp with its size and times, else a part without a row (2 MiB);
    /// nullopt: the chip's own (2 MiB).
    void useFlashChip(std::optional<std::array<std::uint8_t,
                                               3>> part = std::nullopt);
    /// That chip's own id, the 64 bits of OTP_DATA's CHIPID0 to CHIPID3. With useFlashChip() only.
    void chipId(std::uint64_t id);
    /// The second sector of the first stage in the target's RAM (FlashRam::stage(0); its first is the image's first
    /// sector, staged apart) arrives corrupt at both of the probe's writes, once: that FlashData is refused corrupt,
    /// the next one takes. With useFlashChip() only.
    void failStage();
    /// Every erase and program call the flash chip starts printed ("write call <n>: erase|program at <offset>"),
    /// counted from the start; at the start of call `cutAt` every connection is cut (dropClients): the flashing's
    /// client gone at a point of the flashing's own, not of the clock. When the probe has closed that flashing, the
    /// whole flash into `flashFile` (none: empty) - what the cut left, whatever a client that retries writes later.
    /// With useFlashChip() only.
    void countWriteCalls(std::optional<unsigned> cutAt,
                         std::string const&      flashFile);
    /// `told` at the start of each of those calls, with its number: on the thread that serves the clients, the target
    /// held - it calls nothing of this server. Before countWriteCalls().
    void onWriteCall(std::function<void(unsigned)> told);
    /// `size` bytes of the flash from `offset` on (fewer at its end; none without useFlashChip()).
    [[nodiscard]] std::vector<std::uint8_t> flashBytes(std::uint32_t offset,
                                                       std::size_t   size);
    /// Core 0 runs the target's image: with useFlashChip(), the chip booted it (and not a flashing's stub); always
    /// without.
    [[nodiscard]] bool     firmwareRuns();
    [[nodiscard]] bool     coreHalted();
    [[nodiscard]] unsigned coreResets();
    [[nodiscard]] unsigned linePulses();
    [[nodiscard]] unsigned wakeUps();
    /// The chip locked by a debug key: the key's 8 rows, KEYn_0 first (RP2350 datasheet 3.5.9.2; SimPlatform::lock).
    void lock(std::span<std::uint16_t const,
                        8> key);

    // ---- what the probe says of itself outside the wire protocol (core/StatusPage.hpp), from another thread
    /// The diagnostics page's status lines into `out`: the bytes written.
    std::size_t statusPage(std::span<char> out);
    /// A name asked for on the page: stored, and the simulated probe restarts with it.
    [[nodiscard]] Renamed rename(std::string_view name);
    /// The name it runs with.
    [[nodiscard]] std::string runningName();

    /// What a search for probes learns of it, but for the page, which is not the server's.
    struct Announced {
        std::string                         name{};
        std::uint16_t                       controlPort{};
        uc_log::probe::discovery::ProbeInfo info{};
    };

    [[nodiscard]] Announced announced();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}   // namespace KvasirProbe
