#pragma once
// What a probe does for its clients, without the hardware and without the bytes: a request of a session in, its answer
// out, the target driven through Kvasir::Swd on whatever Phy the platform has (the PIO driver on the board, a simulated
// target in a host test). One request at a time: the wire has one owner.
//
// Every client is an owner. What they share: the one debug port (attached by the first that asks, released when the
// last detaches or leaves) and what the core says about a reset. DHCSR.S_RESET_ST is cleared by whoever reads the
// register, so the register is read in one place (Kvasir::Swd::CortexM), a reset it showed is kept for every session,
// and a session's own read of DHCSR - the way a host looks for a reset - gets the bit once.
//
// What happens besides the answers (the core was reset, the target stopped answering, another client attached or
// resets) is queued as events for the sessions' stream channels (Probe.hpp sends them).
//
// And what the probe does unasked: the RTT pump (RttPump.hpp), a profile's bursts (Profiler.hpp), and the looks of
// the waits that go on (Watch.hpp). work() is a step of the first two; whoever drives the probe calls it between the
// requests, and waited() for every client that waits.
//
// One client can drive the wire itself, transfer by transfer: a CMSIS-DAP host (CmsisDap.hpp), a "guest" here. It has
// a session as the others have, and the wire is handed over between its turns and the probe's own (GuestWire.hpp).
//
// While the target is in use the probe holds its halting debug enable (DHCSR.C_DEBUGEN), what Kvasir firmware reads as
// "a debugger is attached", and gives it back when the last use ends ("halting debug" below, DebugHold.hpp).
#include "kvasir_probe/core/AwayPace.hpp"
#include "kvasir_probe/core/DebugHold.hpp"
#include "kvasir_probe/core/Flasher.hpp"
#include "kvasir_probe/core/GuestWire.hpp"

#include <kvasir/Util/attributes.hpp>
//
// The probe as a product (Product.hpp): its settings, read and written here, and its restart - a Reboot lets the
// target go and leaves the restart to Probe.hpp, which tells every stream and restarts once the answers are out.
#include "kvasir_probe/core/Product.hpp"
#include "kvasir_probe/core/Profiler.hpp"
#include "kvasir_probe/core/RttPump.hpp"
#include "kvasir_probe/core/Watch.hpp"
#include "kvasir_probe/core/Wire.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <functional>
#include <kvasir/Swd/CortexM.hpp>
#include <kvasir/Swd/Dap.hpp>
#include <kvasir/Swd/MemAp.hpp>
#include <kvasir/Swd/Phy.hpp>
#include <kvasir/Swd/Protocol.hpp>
#include <kvasir/Swd/targets/Rp2350.hpp>
#include <mp-units/systems/si.h>
#include <optional>
#include <span>
#include <string_view>
#include <uc_log/host_rtt/AnnouncedReset.hpp>
#include <utility>
#include <variant>

namespace KvasirProbe {

namespace AnnouncedReset = uc_log::host_rtt::announced_reset;
using AnnouncedBlock     = AnnouncedReset::Block;

/// What the core needs of the board: the two debug pins as a Phy, the target's reset line, time, and who it is.
template<typename T>
concept Platform = requires(T&                        p,
                            T const&                  cp,
                            bool                      held,
                            std::chrono::microseconds time,
                            KiloHertz                 cap,
                            W::ProbeHealth&           health) {
    typename T::Phy;
    requires Kvasir::Swd::Phy<typename T::Phy>;
    { p.phy() } -> std::same_as<typename T::Phy&>;
    /// The target's reset line held low, or let go.
    { p.holdReset(held) } -> std::same_as<void>;
    { p.wait(time) } -> std::same_as<void>;
    /// Between two things that may each last their whole bound - two requests the core carries out in one turn of
    /// its loop, a request and the end of a flashing whose client left: a board feeds its watchdog here as its loop
    /// does, so the watchdog waits for the longest of them, never for their sum.
    { p.keepAlive() } -> std::same_as<void>;
    { p.now() } -> std::same_as<ProbeTime>;
    /// SWCLK never above `cap` from now on; what it is.
    { p.limitSpeed(cap) } -> std::same_as<KiloHertz>;
    { p.speed() } -> std::same_as<KiloHertz>;
    /// The debug pins let go (nobody is attached).
    { p.releaseTarget() } -> std::same_as<void>;
    { p.serial() } -> std::same_as<std::uint32_t>;
    /// A number that differs from one start of the probe to the next (the chip's random number generator): what a
    /// client holds from before a restart must not be taken for something of this run.
    { p.nonce() } -> std::same_as<std::uint32_t>;
    { p.build() } -> std::convertible_to<std::string_view>;
    /// Why this run began: the reset cause, and how the run before ended as its records say. The same all run long.
    { cp.runStart() } -> std::same_as<W::RunStart>;
    /// What the board knows of its own health into a Health request's answer: the network's loop, the debug wires'
    /// line driver, the stacks. The rest of it is the core's (Service::on(W::Health)).
    { p.healthInto(health) } -> std::same_as<void>;
    /// The bytes of the ring the RTT pump fills for the clients' streams (Service::streamBytes): what a client that
    /// is late can be behind before the pump holds back.
    requires std::same_as<decltype(T::streamBytes), std::size_t const>;
    /// Its settings, its restart and the update of its firmware.
    requires Product<T>;
};

template<Platform Pf>
class Service {
public:
    using Phy = typename Pf::Phy;
    // with the probe's clock: an access the port answers WAIT to is asked again for Dap::waitPatience (a flash read
    // in the boot ROM's serial mode, Dap.hpp), and what a turn waits so is bounded by Dap::waitBudget (newTurn())
    using Dap    = Kvasir::Swd::Dap<Phy, Pf>;
    using Memory = Kvasir::Swd::MemAp<Dap>;
    using Cpu    = Kvasir::Swd::CortexM<Memory>;

    /// The flash writer's hooks (Flasher.hpp, "The debug wire").
    struct FlashHooks {
        Service* service;

        void settled() const { service->flashSettled(); }

        void returned() const { service->dap_.relax(); }
    };

    using Flash = Flasher<Cpu, Pf, FlashHooks>;

    /// The flash writer's switches: Flasher::tuning, unless the platform states its own (a test's).
    [[nodiscard]] static constexpr Kvasir::Swd::Rp2350::FlashTuning
    flashTuning(Pf const& platform) {
        if constexpr(requires { platform.flashTuning; }) {
            return platform.flashTuning;
        } else {
            return Flash::tuning;
        }
    }

    /// An event, when it happened, and the session whose own doing it is (0: nobody's): that one is not told.
    struct Event {
        ProbeTime                                     at{};
        std::variant<W::TargetEvent, W::SessionEvent> body{};
        std::uint16_t                                 from{};
    };

    static constexpr std::size_t eventCapacity{16};
    /// The ring the RTT pump fills for the clients' streams: the platform's (Platform::streamBytes - the probe's own
    /// gives it the RAM its image has left), and any size, not only a power of two (StreamRing counts positions).
    static constexpr std::size_t streamBytes{Pf::streamBytes};
    /// Places in that ring: one for every client, and as many for clients whose connection died and that may come
    /// back for what they had not acknowledged.
    static constexpr std::size_t subscriptions{2 * Limit::sessions};
    /// A client that asked for every byte and is away (it closed RTT, or its connection is gone) keeps its place in
    /// the stream: for resumeLimit while that costs nobody anything, and for at least resumeGrace when it does - when
    /// the pump reads for other clients and has no room left because of what is kept.
    static constexpr std::chrono::seconds resumeGrace{5};
    /// The same for a client whose connection went while it had RTT open. That is a printer killed or cut off - or one
    /// on its way into its next session: it met a boot in the stream and connects anew, without closing first, so that
    /// the probe reads on for it. It is back in under 0.1 s mostly, 0.3 s at the most; the stream ring can be full as it
    /// goes (its host was slower than the log), and with its place given up right then it lost the beginning of the boot
    /// it came back for. One that was killed holds the others back for this long, once, and what the target cannot log
    /// meanwhile is counted there. What counts is the time in which some client read (readTime()), not the time away: a
    /// cable out takes every client's connection, and the first one back found the time of the others over and pushed
    /// them out, however shortly behind it they were.
    static constexpr std::chrono::seconds reconnectGrace{1};
    static constexpr std::chrono::seconds resumeLimit{600};
    /// A client that asked for every byte, is there and takes none (its program stopped, its host hangs, the
    /// connection lives on) holds the pump back for this long at most while another client reads: then its stream is
    /// ended, and what is kept for it goes as soon as the room is needed (cutStalled). One that takes a byte now and
    /// then is slow, not gone, and holds the pump back for as long as it needs; so does the only one that reads.
    static constexpr std::chrono::seconds stalledLimit{10};
    /// A client whose connection went while it had RTT open (a printer killed, a network cut) is read for while it is
    /// away: the pump goes on into its place until it is back, the stream ring is full, or the place is dropped. A
    /// boot ends the pump's session; with nobody there the probe begins the next one itself, a look this often until
    /// the boot has set the block up again.
    static constexpr ProbeTime awayRestartEvery{
      std::chrono::duration_cast<ProbeTime>(std::chrono::milliseconds{10})};
    /// How long it looks so: a boot that has not set the block up again by then does not (another image, a chip held
    /// in its boot ROM) - the reading for the clients away ends, the target is let go.
    static constexpr std::chrono::seconds awayRestartFor{10};
    /// While it reads for clients away and nobody that is there has RTT open, the probe listens for a reset the
    /// firmware announces, as the printer does (uc_log host_rtt/AnnouncedReset.hpp): it looks at the block this often
    /// (the firmware waits ~0.5 s for the answer), answers, and stays off the target for the pause asked.
    static constexpr ProbeTime announcedLookEvery{
      std::chrono::duration_cast<ProbeTime>(std::chrono::milliseconds{10})};
    /// A client that closed RTT for a reset the firmware announced (RttClose::resetPause) lets its connection go for
    /// the pause as well (a printer makes a new connection for its next session) - or is killed in it. From the
    /// pause's end its place is read for (the boot behind the reset logs into nobody's ring otherwise, and one that
    /// resets again unarmed is gone with its log); the client back on it takes it over. Its block armed and its resets
    /// answered only once it is not back this long after the pause either: a printer is back ~0.1-0.3 s after it, and a
    /// probe that armed the block and answered the next reset in the gap kept the returning printer out (refused busy
    /// for its stay-off) while the boots went by unread. A boot that waits for a listening host
    /// (AnnouncedReset::waitForPrinter, 3 s) is armed by the probe ~2.5 s after the ack.
    static constexpr ProbeTime resetReturnGrace{
      std::chrono::duration_cast<ProbeTime>(std::chrono::milliseconds{1000})};
    /// The same for a client turned away in the pause of a reset the probe answered (listenLater()): it asks again a
    /// second after its try, which was at the pause's end at the latest. (With the pause, 1.5 s, within the 3 s a boot
    /// waits for a listening host.)
    static constexpr ProbeTime turnedAwayGrace{
      std::chrono::duration_cast<ProbeTime>(std::chrono::milliseconds{1250})};
    using Pump = RttPump<streamBytes, subscriptions>;
    /// Passes one RttDrain makes at most (a target that logs on never has empty rings).
    static constexpr unsigned drainPasses{64};
    /// The longest the reset line is held for one request: the probe serves nobody else meanwhile.
    static constexpr Millis lineLowMax{1000};
    /// Slots of each of the profiler's two tables: 12 KiB a table, 1536 addresses between two times it is told.
    static constexpr std::size_t profileSlots{2048};
    /// After the reset line is let go: how long attaches are tried for, and the time between two.
    static constexpr std::chrono::milliseconds lineAttachTime{300};
    static constexpr std::chrono::microseconds lineAttachPause{2000};
    /// Then: how long the core's state is read for until a read is answered.
    /// Both are times and not numbers of tries: a try lasts as long as the debug wire's clock makes it, and the probe
    /// serves nobody else meanwhile - nor its own watchdog (a board bounds the sum: rp2350/Platform.hpp).
    static constexpr std::chrono::milliseconds lineCoreTime{300};
    /// Halting debug is given back when the target has had no use this long: a printer's own reset or flashing ends
    /// its connections and opens new ones (its session restart, milliseconds apart) - a give-back in that gap would
    /// clear the bit for the first milliseconds of the boot behind it, as a J-Link's close does (the firmware sees no
    /// debugger there: plans/kvasir_probe/DEBUG_ENABLE.md in kvasir_work). A planned restart gives it back at once.
    static constexpr ProbeTime debugGrace{
      std::chrono::duration_cast<ProbeTime>(std::chrono::milliseconds{500})};
    /// A core whose halting debug could not be set (its port did not answer) is asked again no sooner than this.
    static constexpr ProbeTime debugRetry{
      std::chrono::duration_cast<ProbeTime>(std::chrono::milliseconds{10})};

    explicit constexpr Service(Pf& platform)
      : platform_{
          platform
    }
      , dap_{platform.phy(),
             platform}
      , memory_{Memory{dap_,
                       Kvasir::Swd::Rp2350::Ap::core0},
                Memory{dap_,
                       Kvasir::Swd::Rp2350::Ap::core1}},
      cpu_{Cpu{memory_[0]},
           Cpu{memory_[1]}},
      leftBehindDue_{platform.startedUnplanned()} {
        auto const loaded = platform.loadSettings();
        auto const stored = loaded ? settingsOf(*loaded) : std::nullopt;
        settings_.stored  = stored ? *stored : platform.defaultSettings();
        settings_.running = runningOf(platform, settings_.stored);
    }

    Service(Service const&)            = delete;
    Service& operator=(Service const&) = delete;

    // ---- sessions
    /// A new client: its slot, or nullopt when Limit::sessions are connected.
    [[nodiscard]] constexpr std::optional<std::uint8_t> open() {
        for(std::size_t i = 0; i != sessions_.size(); ++i) {
            if(!sessions_[i].used) {
                sessions_[i]      = Session{};
                sessions_[i].used = true;
                sessions_[i].slot = static_cast<std::uint8_t>(i);
                sessions_[i].id   = freshId();
                return static_cast<std::uint8_t>(i);
            }
        }
        return std::nullopt;
    }

    /// The client is gone: what it held is let go.
    void close(std::uint8_t slot) {
        auto& s = sessions_[slot];
        if(!s.used) { return; }
        if(guestSlot_ == slot) {
            bool const usedWire = guestUsedWire_;
            endGuest(s);
            // what a guest that drove the wire did to DHCSR is not known: set again for the others, or given back (its
            // leftover)
            if(usedWire) {
                debugHeld_.fill(true);
                debug_.held = true;
                debugDue_   = true;
            }
        }
        if(s.hello) { tell(W::SessionEvent{s.id, SessionChange::left, s.name}, s.id); }
        if(flasher_.busy() && flasher_.owner() == s.id) { abandonFlashing(s); }
        if(heldFor_ == s.id) { startHeld(); }
        noteLeaveWish(s);
        dropRtt(s);
        dropProfile(s);
        s.watch.reset();
        s.used     = false;
        s.attached = false;
        releaseIfUnused();
    }

    /// The session in `slot` has its stream channel, or has it no more. Without one it cannot take ring bytes or a
    /// profile's blocks: neither is opened for it, and what it had open is closed.
    constexpr void setStream(std::uint8_t slot,
                             bool         has) {
        auto& s  = sessions_[slot];
        s.stream = has;
        s.cut    = false;
        if(!has) {
            dropRtt(s);
            dropProfile(s);
        }
    }

    [[nodiscard]] constexpr std::uint16_t idOf(std::uint8_t slot) const {
        return sessions_[slot].id;
    }

    [[nodiscard]] constexpr std::uint8_t sessionCount() const {
        return static_cast<std::uint8_t>(
          std::ranges::count_if(sessions_, [](Session const& s) { return s.used; }));
    }

    /// The slot of the session with this id, if it is connected.
    [[nodiscard,
      KVASIR_HOT_FUNC]] constexpr std::optional<std::uint8_t>
    slotOf(std::uint16_t id) const {
        for(std::size_t i = 0; i != sessions_.size(); ++i) {
            if(sessions_[i].used && sessions_[i].id == id) { return static_cast<std::uint8_t>(i); }
        }
        return std::nullopt;
    }

    /// The place in the pump's stream ring of the session with this id, if it has one.
    [[nodiscard]] constexpr std::optional<std::uint8_t> ringOf(std::uint16_t id) const {
        auto const slot = slotOf(id);
        return slot ? sessions_[*slot].ring : std::nullopt;
    }

    /// The same by the session's slot.
    [[nodiscard]] constexpr std::optional<std::uint8_t> ringOfSlot(std::uint8_t slot) const {
        return sessions_[slot].ring;
    }

    /// The client of the session in `slot` has the pump's block at `position` and every one in front of it.
    constexpr void acknowledge(std::uint8_t  slot,
                               std::uint64_t position) {
        auto const& s = sessions_[slot];
        if(!s.used || !s.ring) { return; }
        auto const ring = *s.ring;
        if(pump_.stream().acknowledge(ring, position) && held_) {
            places_[ring].tookAt = platform_.now();
        }
        settle();
    }

    /// Blocks the pump could not tell because its stream had no room (what must not be lost is refused before).
    [[nodiscard]] constexpr std::uint32_t rttBlocksLost() const { return pump_.blocksLost(); }

    /// Bytes of blocks dropped with the places of clients that asked for every byte, went away and did not come
    /// back in time.
    [[nodiscard]] constexpr std::uint64_t orphaned() const { return orphaned_; }

    /// Clients whose stream was ended because they took nothing of it for stalledLimit while another one read.
    [[nodiscard]] constexpr std::uint32_t stalledClients() const { return stalledClients_; }

    /// Whether streams of such clients are to be ended now (asked once after each: whoever has the channels asks, and
    /// ends those of the sessions streamCut() names).
    [[nodiscard]] constexpr bool takeStreamsCut() { return std::exchange(streamsCut_, false); }

    [[nodiscard]] constexpr bool streamCut(std::uint16_t id) const {
        auto const slot = slotOf(id);
        return slot && sessions_[*slot].cut;
    }

    // ---- requests
    /// `request` of the session in `slot`, carried out; `answer` is its answer.
    [[KVASIR_HOT_FUNC]] void handle(std::uint8_t      slot,
                                    W::Request const& request,
                                    W::Answer&        answer) {
        alive();
        own();
        auto& session = sessions_[slot];
        ++counters_.requests;
        answer.tag         = request.tag;
        auto const outcome = std::visit(
          [&](auto const& body) -> Outcome {
              if constexpr(!std::same_as<std::remove_cvref_t<decltype(body)>, W::Hello>) {
                  if(!session.hello) { return refuse(Failure::badRequest); }
              }
              if(auto const free = whileFlashing(session, body); !free) { return free; }
              return on(session, body, answer);
          },
          request.body);
        if(!outcome) {
            answer.result = std::unexpected{outcome.error()};
            if(outcome.error().why == Failure::noAnswer) { noteLink(false); }
        } else if(std::visit([](auto const& body) { return reachesTarget(body); }, request.body)) {
            noteLink(true);
        }
        noteCore();
        noteStuck();
        keepDebug();
    }

    // ---- events
    /// Every queued event to `sink(event)`, oldest first; the queue is empty afterwards.
    template<typename Sink>
    constexpr void drainEvents(Sink&& sink) {
        for(auto const& e : events_) { sink(e); }
        events_.clear();
    }

    // ---- unasked
    /// A step of what the probe does by itself: one pass of the RTT pump, with a look at the core in front of it (a
    /// halt, a reset, a target that is gone), then one burst of the profile. The log comes first: a burst is a
    /// quarter of a millisecond of the wire at 50 MHz, and a pass waits no longer for it. True: there may be more to
    /// do at once; false: nothing now.
    [[KVASIR_HOT_FUNC,
      gnu::noinline]] bool
    work() {
        ++turns_;
        dap_.newTurn();   // the loop's turn: the board fed its watchdog in front of it
        expire();
        settle();
        endAwayReadingWhenFull();
        if(guestKeepsChip()) { return false; }
        if(leftBehindDue_) { lookForLeftBehind(); }
        bool const flashed = flashStep();
        bool const pumped  = pumpSteps();
        bool const sampled = profileStep();
        noteStuck();
        bool const freed = freeStuck();
        keepDebug();
        clockBack();
        payOwedReset();
        return flashed || pumped || sampled || freed;
    }

    /// The session in `slot` asked for a wait that goes on: its answer comes from waited().
    [[nodiscard]] constexpr bool waiting(std::uint8_t slot) const {
        return sessions_[slot].used && sessions_[slot].watch.has_value();
    }

    /// One more look of the wait of the session in `slot`. True: the wait is over and `answer` is its answer.
    bool waited(std::uint8_t slot,
                W::Answer&   answer) {
        auto& s = sessions_[slot];
        if(!s.used || !s.watch) { return false; }
        if(flasher_.busy() || guestKeepsChip()) {
            // a wait looks at nothing while a client flashes or a debugger holds the chip in reset; one whose time is over is answered from its last look
            if(platform_.now() < s.watch->until) { return false; }
            answer.tag = s.watch->tag;
            s.watch->answerInto(reply<W::Waited>(answer));
            s.watch.reset();
            return true;
        }
        own();
        auto const over = look(s, *s.watch);
        if(over && !*over) { return false; }
        answer.tag = s.watch->tag;
        if(over) {
            s.watch->answerInto(reply<W::Waited>(answer));
            noteLink(true);
        } else {
            answer.result = refuse(over.error());
            if(over.error() == Error::noAnswer) { noteLink(false); }
        }
        s.watch.reset();
        noteCore();
        return true;
    }

    /// What the profile of the session with this id has to tell, as frames at the end of `out` (its stream channel),
    /// as far as that has room.
    template<typename Buffer>
    constexpr void profileInto(std::uint16_t id,
                               Buffer&       out) {
        if(!profiler_.busy() || profiler_.owner() != id) { return; }
        static_cast<void>(profiler_.tell(
          [&](auto const& block, ProbeTime at) { return pump_.frameInto(out, block, at); },
          platform_.now()));
    }

    /// A profile runs or still has something to tell.
    [[nodiscard]] constexpr bool profiling() const { return profiler_.busy(); }

    /// The RTT pump's stream of blocks, for whoever feeds the clients' stream channels from it.
    [[nodiscard]] constexpr typename Pump::Stream& rttStream() { return pump_.stream(); }

    /// An event for one client's stream channel alone, as a frame at the end of `out`. False: no room.
    template<typename E,
             typename Buffer>
    constexpr bool frameInto(Buffer&   out,
                             E const&  event,
                             ProbeTime at) {
        return pump_.frameInto(out, event, at);
    }

    /// The probe's time, as the events carry it.
    [[nodiscard]] constexpr ProbeTime now() { return platform_.now(); }

    /// A client's Attach was carried out in this run: the debug wire works, a core answered through its access port.
    [[nodiscard]] constexpr bool reachedTarget() const { return reachedTarget_; }

    /// Events that found the queue full since the probe started.
    [[nodiscard]] constexpr std::uint32_t eventsLost() const { return eventsLost_; }

    /// What the probe did with the target's halting debug enable (DebugHold.hpp): for its page.
    [[nodiscard]] constexpr DebugState const& debugState() const { return debug_; }

    /// The probe's own speed, for its page (StatusPage.hpp's SpeedCounts): how often work() ran since the start - the
    /// loop that serves the clients calls it once a turn; the count wraps, a reader takes differences - and what the
    /// RTT pump's passes did.
    [[nodiscard]] constexpr std::uint32_t turns() const { return turns_; }

    [[nodiscard]] constexpr Pump::PassCounts const& pumpCounts() const {
        return pump_.passCounts();
    }

    /// The pump's lists of accesses since the probe started: carried out whole, and ended early by the target.
    [[nodiscard]] constexpr std::uint32_t listsCarried() const { return lists_.carried; }

    [[nodiscard]] constexpr std::uint32_t listsEnded() const { return lists_.ended; }

    /// The clients' reads as lists (readMemory, coreStatus): carried out whole, and ended early - counted and paused
    /// apart from the pump's, so that a client's reads of memory that faults or is slow cost the pump nothing.
    [[nodiscard]] constexpr std::uint32_t clientListsCarried() const {
        return clientLists_.carried;
    }

    [[nodiscard]] constexpr std::uint32_t clientListsEnded() const { return clientLists_.ended; }

    /// How often the probe set the debug clock back to what the session asked for after the Dap had halved it
    /// (clockBack()).
    [[nodiscard]] constexpr std::uint32_t clockRaises() const { return clock_.raises; }

    /// Reads of DHCSR whose value came later than its first fetch (kvasir_devices Dap's lateFetches): each one a reset
    /// that a read made again would have missed.
    [[nodiscard]] constexpr std::uint32_t lateFetches() const {
        return dap_.counters().lateFetches;
    }

    /// Resets of core 0 that its DHCSR showed, the probe's own among them.
    [[nodiscard]] constexpr std::uint32_t resetsSeen() const { return resetsSeen_; }

    /// Turns in which a pass was due and the stream had no room for it: the clients have not acknowledged what the
    /// stream holds, and the target's rings fill meanwhile (what they then drop is the firmware's count). And what
    /// the stream holds unacknowledged now.
    [[nodiscard]] constexpr std::uint32_t heldBack() const { return heldBack_; }

    [[nodiscard]] constexpr std::uint32_t streamHeld() const {
        return static_cast<std::uint32_t>(pump_.streamHeld());
    }

    [[nodiscard]] constexpr Dap& dap() { return dap_; }

    // ---- the product
    /// The probe is to restart: a flashing ends as its client's going away ends it, the pump reads no more, and of the
    /// requests only the ones servedLeaving() names are taken. Probe.hpp tells the streams, and once the answers are
    /// out letGo() and restarts. `asker`: whose Reboot it is (0: nobody's).
    void leave(Restart       why,
               std::uint16_t asker = 0) {
        if(leaving_) { return; }
        endFlashing();
        startHeld();   // nobody is left to send the Reset either
        leaving_ = W::ProbeRestart{.why = why, .session = asker};
    }

    /// Whether the probe still carries `request` out while it leaves: a printer's looks at its target between two
    /// passes over its stream, its waits among them (it asks for one in slices of milliseconds, one behind the other).
    /// Unanswered, it waited for its answer instead of reading, and what the stream still held for it was lost with
    /// the restart. A request that would begin something the restart cuts (an attach, a flashing, a profile, RTT
    /// opened) or that reads the target's rings (a drain, a close: what they read would come behind the stream's last
    /// block) waits for the connection's end, as a wait does that is longer than the probe stays.
    [[nodiscard,
      gnu::noinline]] static constexpr bool
    servedLeaving(W::Request const& request) {
        return std::holds_alternative<W::Access>(request.body)
            || std::holds_alternative<W::CoreStatus>(request.body)
            || std::holds_alternative<W::Status>(request.body)
            || std::holds_alternative<W::Wait>(request.body)
            || std::holds_alternative<W::RttWrite>(request.body)
            || std::holds_alternative<W::Detach>(request.body);
    }

    /// The end of a restart's leaving: every session lets the target go, as by a Detach.
    void letGo() {
        for(auto& s : sessions_) { s.attached = false; }
        for(auto& place : places_) {
            // nobody is read for any more, not after a reset's pause either: the last use of the target ends here,
            // and its halting debug is given back before the restart (nobody could answer a reset meanwhile)
            place.reading = false;
            place.readAfter.reset();
            place.listenAfter.reset();
        }
        if(!debugInUse() && debugHolding()) { giveDebugBack(); }   // at once, not after debugGrace
        releaseIfUnused();
    }

    /// What the streams are told before the probe restarts, once leave() was called.
    [[nodiscard]] constexpr std::optional<W::ProbeRestart> const& leaving() const {
        return leaving_;
    }

    [[nodiscard]] constexpr W::SettingsState const& settings() const { return settings_; }

    /// `name` stored as the probe's name, the other settings as they are: a rename from the page, which is no session.
    /// Whether the moment suits is Probe::rename's to say.
    [[nodiscard,
      gnu::noinline]] Renamed
    rename(std::string_view name) {
        if(leaving_) { return Renamed::busy; }
        if(!Detail::goodHostname(name)) { return Renamed::badName; }
        auto next     = settings_.stored;
        next.hostname = decltype(next.hostname){name};
        return store(next) ? Renamed::stored : Renamed::notStored;
    }

    /// The target is a flashing client's, or a debugger on the probe's CMSIS-DAP writes to it.
    [[nodiscard]] bool targetWorkedOn() { return flasher_.busy() || guestWorks(); }

    /// A flashing that goes on ends as its client's going away ends it, and the target's image boots: before the
    /// probe restarts by any way (a Reboot waits for the FlashEnd, an update or an image on trial given up does not),
    /// as the restarted probe knows nothing of it and the target would stay halted in the flash routines.
    /// It returns when the flashing's closing reset is made: the loop's steps (flashStep) carry a call in flight to its
    /// end - each within the writer's bounds, the watchdog fed between two.
    void endFlashing() {
        if(!flasher_.busy()) { return; }
        if(!flasher_.abandoned()) {
            if(auto const slot = slotOf(flasher_.owner())) {
                abandonFlashing(sessions_[*slot]);
            } else {
                abandonedName_ = Name{};
                flasher_.abandon();
            }
        }
        while(flasher_.busy()) {
            alive();
            static_cast<void>(flashStep());
        }
    }

    /// A flashing holds the target (FlashBegin to FlashEnd).
    [[nodiscard]] constexpr bool flashing() const { return flasher_.busy(); }

    /// A flashing that goes on ends because the whole chip is reset now (a client's Reset of it, the CMSIS-DAP host's
    /// nRESET): its client is told flashEnd and its next FlashData is refused; nothing of the writer's close() is
    /// done - that reset is the chip's ("EXTERNAL RESET (RUN)", RP2350 datasheet 7.3.1, Table 560). Whether it reached
    /// the chip is seen behind it (behindFlashing). Nothing without a flashing.
    void endFlashingForLine() {
        if(!flasher_.busy()) { return; }
        auto const owner = slotOf(flasher_.owner());
        flasher_.abandonForLine();
        if(owner) {
            auto const& o = sessions_[*owner];
            tell(W::SessionEvent{o.id, SessionChange::flashEnd, o.name}, o.id);
        }
        forget();
        dap_.relax();
        noteCore();   // the flashing's own resets taken: what core 0 shows from here on is another's (owedWatched_)
    }

    // ---- the guest: a client that drives the wire itself (CmsisDap.hpp)
    // One at a time. Its session counts among Limit::sessions and tells the others its comings and goings as theirs
    // do; it holds the pins from its connect to its disconnect, as an attached session does. Before the probe's own
    // use of the wire behind a turn of the guest's, the port is made the probe's again; before the guest's next turn,
    // the guest's (GuestWire.hpp). Each hand-over ends with the platform's keepAlive(): it is bounded on its own.
    //
    // While the guest is heard, the target is its alone to put right: the probe frees no stuck bus, makes no owed reset
    // and holds no C_DEBUGEN. A debugger that was killed says no word of its going on USB (UsbChannels.hpp), and its
    // session stands until the next one or the cable. So a guest that sent no command for guestIdle switches that off no
    // more, until its next command. Its session, its port and what it did to the cores stay as they are - it may be
    // somebody at a breakpoint for an hour: a stuck bus is freed (by a reset) only where the target's memory does not
    // answer, a flashing's owed reset is made only where core 0 still stands in the flash writer's stub, which is
    // nobody's breakpoint (payOwedReset), and C_DEBUGEN is only ever set behind an idle guest, on a core that lost it,
    // never cleared.

    // A guest that has the chip in the rescue reset (GuestWire::keepsChip) has set the bit with one command and clears
    // it with a later one, and goes on with the port as it left it - unlike one that pulsed the reset line, it does not
    // bring the port up again. An access of the probe's own between the two gets no answer, and the line reset the
    // probe tries then takes the port from the guest. So until the bit is cleared, and rescueSettle longer for the chip
    // to come out of it, nothing but the guest uses the wire: no pass of the pump, no look of a wait, and the other
    // clients' requests stay in their channels (Probe::serve). A guest that goes silent with the bit set (guestIdle),
    // or leaves, does not keep the chip in reset: the hand-over clears the bit (yieldGuest).

    // A guest at work on the target - it loads code, runs a flash routine, resets the chip (GuestWire::works) - has it
    // alone, as a client that flashes has: what the others ask of the target is refused meanwhile (Failure::busy,
    // whileFlashing), which a printer waits out. Its own checks read the flash, and a read there while a routine has the
    // flash out of its execute-in-place mode never ends; its Attach drives a line reset between two of the guest's
    // commands. A guest that watches, halts and steps shares the target as before. The log is read on either way.

    /// How long behind its last such write a guest counts as at work: longer than a flash routine that is waited for.
    static constexpr std::chrono::seconds guestWork{3};

    /// How long behind a rescue reset of the guest's the probe leaves the target to it.
    static constexpr std::chrono::milliseconds rescueSettle{10};

    /// Whether the guest holds the chip in the rescue reset, or did until rescueSettle ago.
    [[nodiscard,
      KVASIR_HOT_FUNC]] bool
    guestKeepsChip() {
        if(!guest_.keepsChip && !keptUntil_) { return false; }
        return guestStillKeeps();
    }

    /// Whether the guest can have the data phase after an OK only (CMSIS-DAP's default, DAP_SWD_Configure).
    static constexpr bool guestDataPhase = Kvasir::Swd::DataPhasePhy<Phy>;

    /// Tries of a write of the debug port's that the hand-over makes in the guest's data phase, against WAIT.
    static constexpr unsigned guestRawAttempts{64};

    /// The transfers of one Dap access at most (Dap.hpp): `accessAttempts` tries of the access and of its SELECT
    /// write, each try the transfer, the idle cycles' drive and the flags read and cleared, and a RDBUFF read behind
    /// an access port read - an upper bound. A reattach beside them is longestAttach on a board, once: a hand-over
    /// stops at the first access that fails. The tries past accessAttempts are bounded by time, not counted here:
    /// Dap::waitBudget for all accesses of a turn together, and one waitPatience beyond (rp2350/Platform.hpp).
    static constexpr std::size_t dapAccessTransfers{(Dap::accessAttempts + 1U)
                                                    * ((Dap::accessAttempts * 4U) + 5U)};

    /// The transfers of the longest hand-over of the wire: to the probe (the guest's sticky flags read and cleared, its
    /// SELECT and CTRL/STAT writes, the power-up acknowledged, CSW and TAR of both cores' access ports read) or back
    /// (those written, CTRL/STAT and SELECT).
    static constexpr std::size_t guestTurnTransfers{std::max<std::size_t>(
      (4U * guestRawAttempts) + Dap::powerUpPolls + (2U * Limit::cores * dapAccessTransfers),
      ((2U * Limit::cores) + 2U) * dapAccessTransfers)};

    /// The guest connects: a session of its own under `name`, joined and attached, the pins held, the data phase
    /// `phase`. nullopt: a guest is connected, or Limit::sessions are.
    std::optional<std::uint8_t> connectGuest(std::string_view       name,
                                             Kvasir::Swd::DataPhase phase) {
        if(guestSlot_ || leaving_) { return std::nullopt; }
        auto const slot = open();
        if(!slot) { return std::nullopt; }
        auto& s        = sessions_[*slot];
        s.hello        = true;
        s.name         = Name{name.substr(0, Limit::name)};
        s.attached     = true;
        guest_         = GuestWire{};
        guest_.phase   = phase;
        guestSlot_     = slot;
        guestHeardAt_  = platform_.now();
        guestUsedWire_ = false;
        guestResetPending_.fill(false);
        guestPins_ = true;
        heldFor_.reset();   // what the core does is the guest's now
        tell(W::SessionEvent{s.id, SessionChange::joined, s.name}, s.id);
        tell(W::SessionEvent{s.id, SessionChange::attached, s.name}, s.id);
        return slot;
    }

    /// How long a guest may send no command before the probe looks after the target again (above). OpenOCD asks for
    /// its target's state several times a second.
    static constexpr std::chrono::seconds guestIdle{10};

    /// The guest sent a command.
    void guestHeard() { guestHeardAt_ = platform_.now(); }

    /// What the guest's transfers tell of its port (GuestWire::took) and the data phase it asked for.
    [[nodiscard]] constexpr GuestWire& guestWire() { return guest_; }

    /// The guest's turn: the wire as it left it (put back if the probe used it since), its data phase, the probe's
    /// access port caches given up. nullptr: a flashing holds the target - nothing of the guest's touches it.
    Phy* guestTurn() {
        if(!guestSlot_ || flasher_.busy()) { return nullptr; }
        if(guest_.yielded) {
            restoreGuest();
            alive();
        }
        setPhase(guest_.phase);
        guest_.last    = true;
        guestUsedWire_ = true;
        forget();   // what the guest does to SELECT, CSW and TAR is not known to the probe's MemAps
        return &dap_.raw();
    }

    /// DHCSR as the guest read it from `core`: S_RESET_ST one bit for every session (the header), for the guest one
    /// per core - it reads both cores' (a printer's session is bound to one). A reset the guest's read shows is told to
    /// the others; one another read of that core showed first is shown to the guest once. `seen` false: a read whose
    /// value the guest is not handed - what it showed is kept for its next.
    std::uint32_t guestDhcsr(std::uint8_t  core,
                             std::uint32_t dhcsr,
                             bool          seen = true) {
        using Kvasir::Swd::Scs::Dhcsr::sResetSt;
        if(!guestSlot_ || core >= Limit::cores) { return dhcsr; }
        auto&      s       = sessions_[*guestSlot_];
        auto&      pending = guestResetPending_[core];
        bool const fresh   = (dhcsr & sResetSt) != 0;
        bool const shown   = fresh || pending;
        // (one reset told once, as noteCore(): the guest reads what the core says, however often)
        static_cast<void>(cpu_[core].statusOf(dhcsr));
        if(cpu_[core].takeResetShown()) { pumpMissed_[core] = true; }
        if(cpu_[core].takeResetSeen()) {
            if(core == 0) { ++resetsSeen_; }
            for(auto& other : sessions_) {
                if(&other == &s) {
                    other.resetPending = false;
                } else if(other.used && other.core == core) {
                    other.resetPending = true;   // that core's alone (noteCore)
                }
            }
            traceDue_.fill(true);   // as noteCore(): a reset clears DEMCR.TRCENA
            tell(W::TargetEvent{TargetChange::resetSeen}, s.id);
        }
        pending = !seen && shown;   // behind the others': the guest's own is not theirs
        return (dhcsr & ~sResetSt) | (shown ? sResetSt : 0U);
    }

    /// The guest's clock (DAP_SWJ_Clock): the cap an Attach sets, under the settings' bound. What it is now.
    KiloHertz guestClock(KiloHertz cap) {
        speedCap_ = cap;
        return platform_.limitSpeed(std::min(speedCap_, settings_.running.swdClockMost));
    }

    /// The guest holds the target's reset line, or lets it go: told as a reset of a client's. Letting it go resets the
    /// chip, its debug port with it (what the guest wrote there is gone; the probe's sessions bring the port up again
    /// when they next find it silent), and is the reset a flashing may owe. With no session too (a host's reset before
    /// its DAP_Connect: the reference firmware drives the pin whatever the port's state), then told under `name` from
    /// nobody (id 0).
    void guestHoldReset(bool             held,
                        std::string_view name) {
        auto const change = held ? SessionChange::resetBegin : SessionChange::resetEnd;
        if(guestSlot_) {
            auto const& s = sessions_[*guestSlot_];
            tell(W::SessionEvent{s.id, change, s.name}, s.id);
        } else {
            tell(W::SessionEvent{0, change, Name{name.substr(0, Limit::name)}}, 0);
        }
        platform_.holdReset(held);
        if(!held) {
            // what it holds is gone; whose the wire was last, and its data phase, are not
            GuestWire fresh{};
            fresh.phase   = guest_.phase;
            fresh.last    = guest_.last;
            fresh.yielded = guest_.yielded;
            guest_        = fresh;
            forget();
            // A flashing this pulse ended (endFlashingForLine): whether the pulse reached the chip is looked at here,
            // once - the guest brings the port up anew behind it.
            if(flasher_.owesReset()) {
                alive();
                own();
                behindFlashing(afterChipReset(0));
                noteCore();   // what that look took of core 0's S_RESET_ST is the guest's to read
            }
        }
    }

    /// The guest disconnects: the port made the probe's, the session closed.
    void disconnectGuest() {
        if(guestSlot_) { close(*guestSlot_); }
    }

private:
    using Outcome = std::expected<void, Refusal>;
    using Error   = Kvasir::Swd::Error;
    using Name    = Kvasir::StaticString<Limit::name>;
    using Build   = Kvasir::StaticString<Limit::build>;

    static_assert(Limit::cores == 2,
                  "the two access ports of an RP2350's cores");

    struct Session {
        bool used{};
        bool hello{};
        bool attached{};
        bool resetPending{};   // S_RESET_ST this session has not read yet
        bool stream{};         // its stream channel is open
        bool rtt{};            // it takes the RTT pump's blocks
        bool cut{};            // its stream channel is to be ended (cutStalled)
        bool leaveStuck{};     // its last Attach asked for it (leavesStuck)
        // its place in the pump's stream ring: while it takes blocks, and after its close until it has the last
        std::optional<std::uint8_t> ring{};
        std::uint8_t                slot{};
        std::uint8_t                core{};
        std::uint16_t               id{};
        Name                        name{};
        // its wait that goes on: its control channel has no answer yet and takes no request
        std::optional<Watch> watch{};
    };

    // An id no connected session has, never 0 (0 is "nobody" in an event's `from`): a stream that names a session
    // long gone must not find a new one under its number.
    constexpr std::uint16_t freshId() {
        while(true) {
            auto const id = nextId_;
            nextId_       = static_cast<std::uint16_t>(nextId_ == 0xFFFFU ? 1U : nextId_ + 1U);
            if(!slotOf(id)) { return id; }
        }
    }

    // Whether a request of this kind, answered, says that the target answers (the raw layer's are answered whatever
    // the line said).
    template<typename Request>
    static constexpr bool reachesTarget(Request const&) {
        return !(std::same_as<Request, W::Hello> || std::same_as<Request, W::Status>
                 || std::same_as<Request, W::Health> || std::same_as<Request, W::Detach>
                 || std::same_as<Request, W::Transfer> || std::same_as<Request, W::Sequence>
                 || std::same_as<Request, W::RttClose> || std::same_as<Request, W::ProfileStop>
                 || std::same_as<Request, W::Settings> || std::same_as<Request, W::SettingsWrite>
                 || std::same_as<Request, W::Reboot>);
    }

    static constexpr std::unexpected<Refusal> refuse(Failure      why,
                                                     std::uint8_t at = 0) {
        return std::unexpected{
          Refusal{.why = why, .at = at}
        };
    }

    static constexpr std::unexpected<Refusal> refuse(Error        error,
                                                     std::uint8_t at = 0) {
        return refuse(failureOf(error), at);
    }

    // The answer's reply, made in place (one with data is some kilobytes: never a temporary).
    template<typename R>
    static constexpr R& reply(W::Answer& answer) {
        answer.result.emplace();   // a value again after a refusal: the smallest reply
        return answer.result->template emplace<R>();
    }

    template<typename E>
    constexpr void tell(E const&      event,
                        std::uint16_t from) {
        if(events_.full()) {
            ++eventsLost_;
            return;
        }
        events_.push_back(Event{.at = platform_.now(), .body = event, .from = from});
    }

    // What the core layer saw of a reset since the last look: for every session bound to that core, and told. A core's
    // S_RESET_ST is its own (DDI0553B.y D1.2.39: "At least one reset since last DHCSR read" of that PE): core 1's reset - its
    // launch by core 0, its own SYSRESETREQ - leaves the boot core 0 runs as it is. Shown to a printer on core 0, it
    // was taken for a new boot, and the printer waited for an RTT epoch the running boot never gets (review 2026-12-06).
    [[KVASIR_HOT_FUNC]] constexpr void noteCore() {
        std::array<bool, Limit::cores> seenOn{};
        for(std::size_t i = 0; i != cpu_.size(); ++i) {
            bool const shown = cpu_[i].takeResetShown();
            bool const seen  = cpu_[i].takeResetSeen();
            if(!shown && !seen) { continue; }
            // what was read of the target since the look before is not believed (pumpLooked()), and what was set again
            // since this reset's first look it may have cleared again: a Cold reset among them clears C_DEBUGEN
            // (DDI0553B.y D1.2.39) and DEMCR.TRCENA (D1.2.37), without which DWT_PCSR reads 0xFFFFFFFF (B14.2.10, rule
            // RYPHZ) - set again where it is held, and by a profile before its next burst
            pumpMissed_[i] = true;
            debugDue_      = true;
            traceDue_.fill(true);
            // a reset is counted and told once, whoever looked and however often (CortexM::takeResetSeen). Two are told
            // apart by a look between them that shows the core out of the first: holdDebug() makes it at the next turns,
            // debugDue_ set here until one does, so a client that looks once in each has both
            if(seen) {
                seenOn[i] = true;
                if(i == 0) { ++resetsSeen_; }
                // the probe's read cleared that core's bit: the guest reads it from here
                guestResetPending_[i] = guestSlot_.has_value();
            }
        }
        // Core 0 reset while a flashing owes the chip its reset (owedWatched_: the flags of the flashing's own resets
        // were taken before): nothing of the probe resets core 0 alone then (on(Reset), on(Go)), so it is the chip's
        // reset - its line, the debug port's request, its supply - and nothing is owed any more.
        if(seenOn[0] && owedWatched_) { flasher_.chipWasReset(); }
        owedWatched_ = flasher_.owesReset();
        if(std::ranges::none_of(seenOn, std::identity{})) { return; }
        for(auto& s : sessions_) {
            if(s.used && s.core < Limit::cores && seenOn[s.core]) { s.resetPending = true; }
        }
        tell(W::TargetEvent{TargetChange::resetSeen}, 0);
    }

    [[KVASIR_HOT_FUNC]] constexpr void noteLink(bool answers) {
        if(answers == linkUp_) { return; }
        linkUp_ = answers;
        tell(W::TargetEvent{answers ? TargetChange::linkBack : TargetChange::linkLost}, 0);
    }

    void releaseIfUnused() {
        if(
          (!attached_ && !guestPins_)
          || std::ranges::any_of(sessions_, [](Session const& s) { return s.used && s.attached; })
          // the pump goes on for a client that is away: the target stays held for it - but for a reset it announced
          || (readsForAway() && !stayingOff()))
        {
            return;
        }
        attached_  = false;
        guestPins_ = false;
        linkUp_    = true;
        for(auto& cpu : cpu_) { cpu.lookedAway(); }
        inResetSince_ = {};
        platform_.releaseTarget();
    }

    // The board's watchdog fed (Platform::keepAlive) - and so a new turn for what the Dap waits for a busy port.
    void alive() {
        platform_.keepAlive();
        dap_.newTurn();
    }

    // ---- halting debug (DebugHold.hpp; the design: plans/kvasir_probe/DEBUG_ENABLE.md in kvasir_work)
    // Kvasir firmware reads DHCSR.C_DEBUGEN as "a debugger is attached" (a reset it announces is waited for only with it,
    // its MPU image protection is on only without it). The probe holds it while the target is in use and gives it back
    // when the last use ends, as a J-Link session sets it at its connect and clears it at its close. A Cold reset clears
    // it (D1.2.39), so it is set again behind every reset the probe sees; a guest (a CMSIS-DAP debugger) drives DHCSR
    // itself, the probe writes none while it is there.

    // Whether the target is in use: a session attached, a client away read for, or one in the pause of a reset the
    // firmware announced that is to be read for behind it (its connection is gone for the pause).
    [[nodiscard]] bool debugInUse() const {
        return std::ranges::any_of(sessions_, [](Session const& s) { return s.used && s.attached; })
            || std::ranges::any_of(places_, [](Place const& p) {
                   return p.used && (p.reading || (p.away && p.readAfter.has_value()));
               });
    }

    // The cores whose bit is held: core 0 always (it boots the image, and announces its resets), and every core a
    // session is bound to or the pump reads through.
    [[nodiscard]] std::array<bool,
                             Limit::cores>
    debugWanted() const {
        std::array<bool, Limit::cores> wanted{};
        wanted[0] = true;
        for(auto const& s : sessions_) {
            if(s.used && s.attached && s.core < Limit::cores) { wanted[s.core] = true; }
        }
        if(pump_.running() && pump_.opening().core < Limit::cores) {
            wanted[pump_.opening().core] = true;
        }
        return wanted;
    }

    // Whether the probe has anything to give back: C_DEBUGEN held on a core, or a trace enable it set.
    [[nodiscard]] constexpr bool debugHolding() const {
        return debug_.held || std::ranges::any_of(debugHeld_, std::identity{})
            || std::ranges::any_of(traceSet_, std::identity{});
    }

    // Whether the target is in the pause of a reset the firmware announced that a client closed for: nothing of the
    // probe's touches it then (the reset happens in it).
    [[nodiscard,
      KVASIR_HOT_FUNC]] bool
    inResetPause() {
        if(resetPauseUntil_ && platform_.now() >= *resetPauseUntil_) { resetPauseUntil_.reset(); }
        return resetPauseUntil_.has_value();
    }

    // A DHCSR read of `core` that shows C_DEBUGEN 0 where the probe holds it: a reset cleared it (one whose S_RESET_ST
    // another read took). And since when every read shows S_RESET_ST (resetLasts()).
    [[KVASIR_HOT_FUNC]] constexpr void sawDhcsr(std::uint8_t  core,
                                                std::uint32_t dhcsr) {
        if(core >= Limit::cores) { return; }
        if(debugHeld_[core] && (dhcsr & Kvasir::Swd::Scs::Dhcsr::cDebugEn) == 0) {
            debugDue_ = true;
        }
        auto& since = inResetSince_[core];
        if((dhcsr & Kvasir::Swd::Scs::Dhcsr::sResetSt) == 0) {
            since.reset();
        } else if(!since) {
            since = platform_.now();
        }
    }

    // Whether `core` is in a reset that lasts: a read of DHCSR in a reset does not clear S_RESET_ST for good
    // (CortexM::takeResetSeen()), so reads that show it one behind the other for this long are a reset nobody ends. One
    // that ends is shown to a client once - a client that sees the bit twice takes the second for another reset.
    static constexpr ProbeTime lastingReset{std::chrono::milliseconds{300}};

    [[nodiscard]] constexpr bool resetLasts(std::uint8_t core) {
        if(core >= Limit::cores) { return false; }
        auto const& since = inResetSince_[core];
        return since && platform_.now() - *since >= lastingReset;
    }

    // What the uses of the target need of halting debug now: held where it is in use, given back where there has been
    // none for debugGrace. Never while a flashing holds the target (its writer halts and resets the core itself) or a
    // guest drives DHCSR.
    // ---- the debug clock back up
    // The Dap halves the debug clock when the target answered WAIT twice in a row with nothing carried out: a target
    // slower than the line (Dap.hpp). That is a state of the target, not of the wiring: an RP2350 is slow from a
    // reset until its image has set its clocks up (the boot ROM and the first milliseconds of an image run on the ring
    // oscillator), and a session's first reads behind a flashing fall into it - the session then stayed at half the
    // clock, and at a quarter behind the next (seen on the board 2026-12-07: 25 and 12.5 MHz of 50). So the clock
    // the session asked for is set again `clockBackFirst` after a halving, and twice as long after each one that
    // was halved again within `clockBackJudge` - a target that stays slow pays two WAITs a try, one try every
    // `clockBackMost` in the end. Such a target shows at once: the pump and every client's read ask at the full clock
    // from the raise on, and two WAITs are microseconds. A halving later than that is a boot's (a reset behind the
    // raise, whoever made it) and has its own first wait: with a judge of a second the boots of a flash and the
    // resets behind it, each within a second of the raise before, doubled the wait until whole boots were read at half
    // the clock. Not while a flashing runs: its target is held slow for all of it.
    static constexpr ProbeTime clockBackFirst{std::chrono::milliseconds{100}};
    static constexpr ProbeTime clockBackMost{std::chrono::milliseconds{6400}};
    static constexpr ProbeTime clockBackJudge{std::chrono::milliseconds{50}};

    struct ClockBack {
        std::uint32_t steps{};   // the Dap's count of halvings at the last look
        std::uint32_t raises{};
        bool          halved{};   // a halving is not undone yet
        bool          raised{};   // raisedAt is one
        ProbeTime     wait{clockBackFirst};
        ProbeTime     due{};
        ProbeTime     raisedAt{};
    };

    [[KVASIR_HOT_FUNC]] void clockBack() {
        auto const steps = dap_.counters().slowerSteps;
        if(steps == clock_.steps && !clock_.halved) { return; }
        auto const now = platform_.now();
        if(steps != clock_.steps) {
            clock_.steps  = steps;
            clock_.wait   = clock_.raised && now - clock_.raisedAt < clockBackJudge
                            ? std::min<ProbeTime>(clock_.wait * 2, clockBackMost)
                            : clockBackFirst;
            clock_.due    = now + clock_.wait;
            clock_.halved = true;
            return;
        }
        if(now < clock_.due || !attached_ || flasher_.busy()) { return; }
        static_cast<void>(
          platform_.limitSpeed(std::min(speedCap_, settings_.running.swdClockMost)));
        clock_.halved   = false;
        clock_.raised   = true;
        clock_.raisedAt = now;
        ++clock_.raises;
    }

    [[KVASIR_HOT_FUNC]] void keepDebug() {
        if(flasher_.busy() || guestHolds()) { return; }
        if(debugInUse()) {
            debugUnusedSince_.reset();
            holdDebug();
            return;
        }
        if(!debugHolding()) {
            debugUnusedSince_.reset();
            return;
        }
        auto const now = platform_.now();
        if(!debugUnusedSince_) { debugUnusedSince_ = now; }
        if(now - *debugUnusedSince_ >= debugGrace) { giveDebugBack(); }
    }

    // guestKeepsChip(), out of the loop's hot path.
    [[gnu::noinline]] bool guestStillKeeps() {
        auto const now = platform_.now();
        if(guest_.keepsChip) {
            if(!guestActive()) { return false; }
            keptUntil_ = now + rescueSettle;
            return true;
        }
        if(keptUntil_ && now < *keptUntil_) { return true; }
        keptUntil_.reset();
        return false;
    }

    // A guest is there and wrote to the target a moment ago (guestWork).
    [[gnu::noinline]] bool guestWorks() {
        if(!guestSlot_) {
            guestWroteAt_.reset();
            return false;
        }
        if(std::exchange(guest_.wrote, false)) { guestWroteAt_ = guestHeardAt_; }
        if(guestWroteAt_ && platform_.now() - *guestWroteAt_ >= guestWork) {
            guestWroteAt_.reset();
        }
        return guestWroteAt_.has_value();
    }

    // The rescue reset of a guest that is gone or silent, ended: "write to 0 to restart the chip" (RP2350 datasheet
    // Table 100). The boot ROM halts behind it (3.5.8), as behind the tool's.
    void endGuestRescue() {
        namespace RpAp = Kvasir::Swd::Rp2350::RpAp;
        if(!std::exchange(guest_.keepsChip, false)) { return; }
        keptUntil_.reset();
        if(auto const control = dap_.readAp(RpAp::ctrl)) {
            static_cast<void>(dap_.writeAp(RpAp::ctrl, *control & ~RpAp::ctrlRescueRestart));
        }
        // the guest is gone: nobody waits for this answer
        [[maybe_unused]] auto const seen = afterChipReset(0);
    }

    // A guest is there, and heard: the target is its to put right (the guest, above). Without one no look at the clock.
    [[nodiscard,
      gnu::noinline]] bool
    guestActive() {
        return platform_.now() - guestHeardAt_ < guestIdle;
    }

    [[nodiscard,
      KVASIR_HOT_FUNC]] bool
    guestHolds() {
        return guestSlot_ && guestActive();
    }

    // C_DEBUGEN set on every wanted core that is not held, or where it is due again. Not in the pause of a reset the
    // probe answered (it stays off the target), and not with the pins let go (the use that brings the port up again
    // asks again). A core that does not answer is tried again at the next step that asks, no sooner than debugRetry.
    void holdDebug() {
        auto const wanted = debugWanted();
        bool       needed = debugDue_;
        for(std::size_t c = 0; c != Limit::cores; ++c) {
            needed = needed || (wanted[c] && !debugHeld_[c]);
        }
        if(!needed || !attached_ || stayingOff() || inResetPause()) { return; }
        if(debugRetryAt_ && platform_.now() < *debugRetryAt_) { return; }
        own();
        bool const fresh  = !debug_.held;   // the beginning of a use: what it finds is told
        bool       failed = false;
        for(std::uint8_t core = 0; core != Limit::cores; ++core) {
            if(!wanted[core]) {
                cpu_[core]
                  .lookedAway();   // nobody looks at it: what it shows next is a reset of its own
                continue;
            }
            auto const was = cpu_[core].enableDebug();
            if(!was) {
                failed = true;
                if(was.error() == Error::noAnswer) { noteLink(false); }
                continue;
            }
            bool const wasSet = (*was & Kvasir::Swd::Scs::Dhcsr::cDebugEn) != 0;
            if(core == 0 && fresh) { debug_.found = wasSet; }
            if(!wasSet) { ++debug_.sets; }
            debugHeld_[core] = true;
        }
        debug_.held = std::ranges::any_of(debugHeld_, std::identity{});
        debugDue_   = failed;
        debugRetryAt_.reset();
        if(failed) { debugRetryAt_ = platform_.now() + debugRetry; }
        noteCore();   // the reads may have taken a reset's flag
    }

    // The last use ended debugGrace ago (or the probe restarts): C_DEBUGEN cleared on every core the probe held it on (a core somebody halted keeps it, and
    // its halt), the trace enable it set itself cleared where nothing else uses the trace units. Nothing is left of a
    // use. With the pins let go (the use ended in the pause of a reset it answered), not before the pause is over: then
    // the port is brought up for it and let go again. A target that does not answer is not asked again (one that went
    // off has lost the bit with its power).
    void giveDebugBack() {
        if(stayingOff() || inResetPause()) { return; }
        // the port not up (the pins let go, or a guest's only): brought up for this, let go again where nobody holds it
        bool const ownPins = !attached_;
        if(ownPins && !bringUp()) {
            debugHeld_.fill(false);
            traceSet_.fill(false);
            debug_.held       = false;
            debug_.releasedAt = platform_.now();
            debugUnusedSince_.reset();
            return;
        }
        own();
        for(std::uint8_t core = 0; core != Limit::cores; ++core) {
            if(std::exchange(debugHeld_[core], false)) {
                auto const r = cpu_[core].disableDebug();
                if(r && *r == Kvasir::Swd::Release::cleared) { ++debug_.clears; }
                if(r && *r == Kvasir::Swd::Release::kept) { ++debug_.keptHalted; }
            }
            if(std::exchange(traceSet_[core], false)) {
                static_cast<void>(cpu_[core].disableTrace());
            }
        }
        debug_.held       = false;
        debug_.releasedAt = platform_.now();
        debugDue_         = false;
        debugRetryAt_.reset();
        debugUnusedSince_.reset();
        noteCore();
        if(ownPins && !guestPins_) {
            attached_ = false;
            linkUp_   = true;
            platform_.releaseTarget();
        }
    }

    // ---- the guest's hand-overs (the public part above)
    // The probe is to use the wire: if the guest used it last, the port made the probe's again first.
    [[KVASIR_HOT_FUNC]] void own() {
        if(!guest_.last) { return; }
        yieldGuest(true);
        alive();
    }

    template<typename P = Phy>
    void setPhase(Kvasir::Swd::DataPhase phase) {
        if constexpr(Kvasir::Swd::DataPhasePhy<P>) {
            auto& phy = dap_.raw();
            if(phy.dataPhase() != phase) { static_cast<void>(phy.dataPhase(phase)); }
        }
    }

    // A debug port register written as the guest left the port (its data phase, maybe no overrun detection): tried
    // again on WAIT, no flag cleared (a WAIT sets none without overrun detection, IHI 0074E B4.2.3). False: not taken.
    bool rawWrite(std::uint8_t  address,
                  std::uint32_t value) {
        namespace Swd = Kvasir::Swd;
        Swd::Transfer const t{.request = Swd::request(Swd::Port::debug, false, address),
                              .data    = value};
        auto&               phy = dap_.raw();
        for(unsigned attempt = 0; attempt != guestRawAttempts; ++attempt) {
            Swd::Answer a{};
            if(!phy.transfer(std::span{&t, 1}, std::span{&a, 1})) { return false; }
            if(a.ok()) { return true; }
            if(!a.is(Swd::Ack::wait)) { return false; }
        }
        return false;
    }

    // A debug port register read as the guest left the port, tried again on WAIT. nullopt: not answered OK.
    std::optional<std::uint32_t> rawRead(std::uint8_t address) {
        namespace Swd = Kvasir::Swd;
        Swd::Transfer const t{.request = Swd::request(Swd::Port::debug, true, address), .data = 0};
        auto&               phy = dap_.raw();
        for(unsigned attempt = 0; attempt != guestRawAttempts; ++attempt) {
            Swd::Answer a{};
            if(!phy.transfer(std::span{&t, 1}, std::span{&a, 1})) { return std::nullopt; }
            if(a.ok()) { return a.data; }
            if(!a.is(Swd::Ack::wait)) { return std::nullopt; }
        }
        return std::nullopt;
    }

    // The sticky flags a FAULT of the guest's left: every write of the hand-over would FAULT behind them (B4.2.4), and
    // the port would stay with overrun detection off. Cleared through ABORT - a write never refused - and kept for the
    // guest (GuestWire::sticky): its CTRL/STAT reads show them until its own ABORT write. Which ones: CTRL/STAT read
    // (a read never refused) if DPBANKSEL is 0 there, else STICKYERR, what a FAULT says.
    bool clearGuestSticky() {
        namespace Dp = Kvasir::Swd::Dp;
        if(!guest_.faulted) { return true; }
        std::uint32_t flags = Dp::CtrlStat::stickyErr;
        if(guest_.bankZero()) {
            auto const status = rawRead(Dp::ctrlStat);
            if(!status) { return false; }
            flags = *status & Dp::CtrlStat::everySticky;
        }
        if(flags != 0 && !rawWrite(Dp::abort, GuestWire::abortFor(flags))) { return false; }
        guest_.sticky |= flags;
        guest_.faulted = false;
        return true;
    }

    // The port the probe's again behind the guest's turn: DPBANKSEL 0, overrun detection on (Dap.hpp needs both) and
    // the debug and system power the probe's attached sessions asked for, the data phase always; with `keep`, CSW and
    // TAR of the core access ports the guest reached read for its next turn. Sticky flags a FAULT of the guest's left
    // are cleared first (and kept for it). Stops at the first access that fails: the probe's sessions find a port that
    // does not answer and bring it up again (Dap::reattach).
    void yieldGuest(bool keep) {
        namespace Dp   = Kvasir::Swd::Dp;
        guest_.last    = false;
        guest_.yielded = keep;
        bool ok        = clearGuestSticky();
        if(guest_.select && (*guest_.select & 0xFU) != 0) {
            ok = rawWrite(Dp::select, *guest_.select & ~0xFU);
        }
        bool const          others = std::ranges::any_of(sessions_, [this](Session const& s) {
            return s.used && s.attached && guestSlot_ != s.slot;
        });
        std::uint32_t const power  = Dp::CtrlStat::cdbgPwrUpReq | Dp::CtrlStat::csysPwrUpReq;
        if(ok && guest_.ctrlStat) {
            std::uint32_t const wanted
              = *guest_.ctrlStat | Dp::CtrlStat::orunDetect | (others ? power : 0U);
            if(wanted != *guest_.ctrlStat) { ok = rawWrite(Dp::ctrlStat, wanted); }
            dap_.controlIs(wanted);
            if(ok && (wanted & power) != (*guest_.ctrlStat & power)) {
                // acknowledged as an attach waits for it (Dap.hpp attachOnce): a CTRL/STAT read is never refused
                setPhase(Kvasir::Swd::DataPhase::always);
                std::uint32_t const up
                  = power | Dp::CtrlStat::cdbgPwrUpAck | Dp::CtrlStat::csysPwrUpAck;
                bool acknowledged = false;
                for(unsigned poll = 0; poll != Dap::powerUpPolls && ok && !acknowledged; ++poll) {
                    auto const status = dap_.readDp(Dp::ctrlStat);
                    ok                = status.has_value();
                    acknowledged      = ok && (*status & up) == up;
                }
            }
        }
        setPhase(Kvasir::Swd::DataPhase::always);
        endGuestRescue();
        for(std::size_t i = 0; i != guest_.ports.size(); ++i) {
            auto& port = guest_.ports[i];
            port.savedCsw.reset();
            port.savedTar.reset();
            if(!keep || !ok || !port.touched) { continue; }
            auto const base = GuestWire::coreAps[i];
            auto const csw  = dap_.readAp(base + Kvasir::Swd::MemApRegister::csw);
            auto const tar  = csw ? dap_.readAp(base + Kvasir::Swd::MemApRegister::tar) : csw;
            ok              = csw && tar;
            if(ok) {
                port.savedCsw = *csw;
                port.savedTar = *tar;
            }
        }
        forget();
    }

    // The port the guest's again before its turn: CSW and TAR read at the hand-over written back, its CTRL/STAT (in
    // the data phase that wants: overrun detection is still on), its data phase, its SELECT. Stops at the first access
    // that fails: the guest sees what its own next transfer gets.
    void restoreGuest() {
        namespace Dp   = Kvasir::Swd::Dp;
        guest_.yielded = false;
        bool ok        = true;
        for(std::size_t i = 0; i != guest_.ports.size(); ++i) {
            auto& port = guest_.ports[i];
            if(ok && port.savedCsw && port.savedTar) {
                auto const base = GuestWire::coreAps[i];
                ok
                  = dap_.writeAp(base + Kvasir::Swd::MemApRegister::csw, *port.savedCsw).has_value()
                 && dap_.writeAp(base + Kvasir::Swd::MemApRegister::tar, *port.savedTar)
                      .has_value();
                // what the port holds, read: better than the guest's own accesses tell
                port.csw = port.savedCsw;
                port.tar = port.savedTar;
            }
            port.savedCsw.reset();
            port.savedTar.reset();
        }
        if(ok && guest_.ctrlStat) { ok = dap_.writeDp(Dp::ctrlStat, *guest_.ctrlStat).has_value(); }
        setPhase(guest_.phase);
        if(ok && guest_.select) { ok = dap_.writeDp(Dp::select, *guest_.select).has_value(); }
        forget();
    }

    // The guest's session ends: the port the probe's (nothing kept for a next turn), its data phase gone.
    void endGuest(Session& s) {
        if(guest_.last) {
            yieldGuest(false);
            alive();
        }
        setPhase(Kvasir::Swd::DataPhase::always);
        guest_ = GuestWire{};
        guestSlot_.reset();
        if(s.attached) { tell(W::SessionEvent{s.id, SessionChange::detached, s.name}, s.id); }
    }

    constexpr void forget() {
        for(auto& m : memory_) { m.forget(); }
    }

    // The debug port up, and the debug key entered when the probe holds one: right behind the power-up and before
    // any access through a core's Mem-AP, which a chip with a key installed refuses until it is entered (RP2350
    // datasheet 3.5.9.2). The RP-AP that takes it needs no more than the debug port (3.5.10: "always accessible").
    // At every bring-up: a reset or power cycle of the chip takes an entered key away with the port's state.
    Kvasir::Swd::Result<std::uint32_t> bringUp() {
        auto const id = dap_.attach(true);
        forget();
        if(id) {
            if(auto const r = enterKey(); !r) { return std::unexpected{r.error()}; }
            secureAccesses();
            dpidr_    = *id;
            attached_ = true;
            ++counters_.attaches;
        } else if(id.error() != Error::noAnswer && id.error() != Error::phy) {
            // a port that answers and still cannot be brought up (out of step for good, or held busy): what a stuck
            // target looks like to an attach - counted with the accesses given up (noteStuck)
            ++attachTrouble_;
        }
        if(!id && !attached_ && !guestPins_) {
            // nobody holds the target: the pins let go again, as before the try - a probe that found nothing does not
            // go on driving a board that may be on another supply (the next try takes them back by itself)
            platform_.releaseTarget();
        }
        return id;
    }

    // Both cores' access ports made to issue the accesses they may (Rp2350::matchSecurity): Secure where they may -
    // behind a reset by the RUN pin they come up Non-secure, and the memory refuses them -, Non-secure where only those
    // are permitted (SECURE_DEBUG_DISABLE, key 6 alone) - at every bring-up and behind every access that faulted
    // (noteStuck). What the MemAps believed of CSW is forgotten when one was changed.
    void secureAccesses() {
        bool changed = false;
        for(auto const ap : {Kvasir::Swd::Rp2350::Ap::core0, Kvasir::Swd::Rp2350::Ap::core1}) {
            auto const r = Kvasir::Swd::Rp2350::matchSecurity(dap_, ap);
            changed      = changed || (r && *r);
        }
        if(changed) {
            ++secured_;
            forget();
        }
        seenFaults_ = dap_.counters().accessFaults;
    }

    // The key the probe holds into the chip (nothing without one). An RP-AP write each: the port must be up.
    Kvasir::Swd::Result<void> enterKey() {
        if(!key_) { return {}; }
        auto const& key = *key_;
        forget();
        return Kvasir::Swd::Rp2350::enterDebugKey(dap_, key);
    }

    // Whether an access the core's Mem-AP refused was refused because the port may not issue it: CSW.DeviceEn 0 (a
    // debug key installed and not matched, or debug disabled by OTP), or SDeviceEn 0 for its Secure accesses (key 6
    // alone entered, SECURE_DEBUG_DISABLE) (3.5.9.1, 3.5.9.2). Any other fault is not that.
    bool coreLocked(std::uint8_t       core,
                    Kvasir::Swd::Error error) {
        if(error != Error::accessFault) { return false; }
        auto const enabled = Kvasir::Swd::Rp2350::deviceEnabled(
          dap_,
          core == 0 ? Kvasir::Swd::Rp2350::Ap::core0 : Kvasir::Swd::Rp2350::Ap::core1);
        return enabled && !*enabled;
    }

    // ---- hello, attach, detach, status
    Outcome on(Session&        s,
               W::Hello const& hello,
               W::Answer&      answer) {
        if(s.hello) { return refuse(Failure::badRequest); }
        s.hello = true;
        s.name  = hello.client;
        tell(W::SessionEvent{s.id, SessionChange::joined, s.name}, s.id);
        auto& welcome   = reply<W::Welcome>(answer);
        welcome.session = s.id;
        welcome.serial  = platform_.serial();
        welcome.run     = platform_.nonce();
        welcome.build   = Build{std::string_view{platform_.build()}.substr(0, Limit::build)};
        welcome.uptime  = platform_.now();
        welcome.freed   = freed_;
        welcome.start   = platform_.runStart();
        return {};
    }

    Outcome on(Session&         s,
               W::Attach const& attach,
               W::Answer&       answer) {
        if(attach.chip != Chip::rp2350 || attach.core > 1) { return refuse(Failure::unsupported); }
        // in front of all that can refuse it: a stuck target refuses every Attach, and is what the wish is about
        takeLeaveWish(s, attach.leaveStuck);
        speedCap_ = attach.speedCap;
        auto const speed
          = platform_.limitSpeed(std::min(speedCap_, settings_.running.swdClockMost));
        // The key the probe holds (key_) is the last one that opened the chip, entered at every bring-up. A key an
        // Attach gives that differs is tried, and held only once the chip opened with it: entering a key that does
        // not match locks the chip again (3.5.9.2: "Failure to supply a matching key through the RP-AP disables
        // debug"), so a wrong one would lock out every session that has the chip open - the held one goes back in.
        auto const held  = key_;
        bool const tried = attach.debugKey && attach.debugKey != held;
        if(tried) { key_ = attach.debugKey; }
        bool entered = false;   // the key held entered by this Attach
        if(!attached_) {
            if(auto const id = bringUp(); !id) {
                key_ = held;
                return refuse(id.error());
            }
            entered = true;
        } else if(tried) {
            if(auto const r = enterKey(); !r) {
                key_ = held;
                return refuse(r.error());
            }
            entered = true;
        }
        auto cpuid = cpu_[attach.core].cpuid();
        if(!cpuid && cpuid.error() == Error::noAnswer) {
            // the port another client attached was reset or powered off since: once more from the start
            if(auto const id = bringUp(); !id) {
                key_ = held;
                return refuse(id.error());
            }
            entered = true;
            cpuid   = cpu_[attach.core].cpuid();
        }
        bool locked = !cpuid && coreLocked(attach.core, cpuid.error());
        if(locked && !entered && key_) {
            // locked again while the port stayed up (a reset the probe did not make): the key held, once more
            if(auto const r = enterKey(); !r) { return refuse(r.error()); }
            cpuid  = cpu_[attach.core].cpuid();
            locked = !cpuid && coreLocked(attach.core, cpuid.error());
        }
        if(!cpuid && tried) {
            // not the chip's key, or not known to be one (the core refused for another reason, or did not answer):
            // the one that opened it before back in, for the sessions that have it open
            key_                                 = held;
            [[maybe_unused]] auto const restored = enterKey();
        }
        if(!cpuid) { return refuse(locked ? Failure::locked : failureOf(cpuid.error())); }
        reachedTarget_ = true;
        s.attached     = true;
        s.core         = attach.core;
        tell(W::SessionEvent{s.id, SessionChange::attached, s.name}, s.id);
        auto& attached = reply<W::Attached>(answer);
        attached.dpidr = dpidr_;
        attached.cpuid = *cpuid;
        attached.speed = speed;
        return {};
    }

    Outcome on(Session& s,
               W::Detach const&,
               W::Answer& answer) {
        if(s.attached) {
            if(heldFor_ == s.id) { startHeld(); }
            noteLeaveWish(s);
            s.attached = false;
            tell(W::SessionEvent{s.id, SessionChange::detached, s.name}, s.id);
            releaseIfUnused();
        }
        reply<W::Done>(answer);
        return {};
    }

    [[KVASIR_HOT_FUNC,
      gnu::noinline]] Outcome
    on(Session&,
       W::Status const&,
       W::Answer& answer) {
        statusInto(reply<W::ProbeStatus>(answer));
        return {};
    }

    Outcome on(Session&,
               W::Health const&,
               W::Answer& answer) {
        auto& health    = reply<W::ProbeHealth>(answer);
        health.at       = platform_.now();
        health.turns    = turns_;
        health.looks    = pump_.passCounts().passes;
        health.heldBack = heldBack_;
        health.untold   = pump_.blocksLost() + eventsLost_;
        platform_.healthInto(health);
        return {};
    }

public:
    /// What a Status request answers, into `status`: for the probe's own reports (its diagnostics page) as well.
    [[KVASIR_HOT_FUNC]] void statusInto(W::ProbeStatus& status) {
        auto const& dap       = dap_.counters();
        status.serial         = platform_.serial();
        status.build          = Build{std::string_view{platform_.build()}.substr(0, Limit::build)};
        status.uptime         = platform_.now();
        status.sessions       = sessionCount();
        status.attached       = attached_ && linkUp_;
        status.dpidr          = attached_ ? dpidr_ : 0;
        status.speed          = platform_.speed();
        status.counters       = counters_;
        status.counters.waits = dap.waits;
        status.counters.accessFaults = dap.accessFaults;
        status.counters.parityErrors = dap.parityErrors;
        status.counters.noAnswers    = dap.noAnswers;
        status.counters.slowerSteps  = dap.slowerSteps;
        status.freed                 = freed_;
    }

    /// Where the debug wire is sampled, as the last search for that place found it (Phy.hpp, SampledPhy): for the
    /// probe's own reports. nullopt: none found, or a Phy that does not look for one.
    [[nodiscard]] std::optional<Kvasir::Swd::SampleWindow> sampleWindow() const {
        if constexpr(Kvasir::Swd::SampledPhy<Phy>) {
            return platform_.phy().sampleWindow();
        } else {
            return std::nullopt;
        }
    }

    /// What the flashings' DMA copies of the sectors came to (Flasher::copyStats): for the probe's own log.
    [[nodiscard]] constexpr auto const& flashCopies() const { return flasher_.copyStats(); }

    /// The clock the last flashing ran on (Flasher::clockInfo): for the probe's own log.
    [[nodiscard]] constexpr auto const& flashClock() const { return flasher_.clockInfo(); }

    /// The flash writer's counts (hashes, blank proofs, reads again, stage writes again): for a test.
    [[nodiscard]] constexpr auto const& flashCounts() const { return flasher_.counts(); }

    /// Stage writes the engine made again behind a CRC that differed in the target's RAM.
    [[nodiscard]] constexpr std::uint32_t flashStageRetries() const {
        return flasher_.stageRetries();
    }

    /// The JEDEC id of the flash part the last flashing found (Flasher::partId): for the probe's own log.
    [[nodiscard]] constexpr auto const& flashPart() const { return flasher_.partId(); }

private:
    // ---- the product
    Outcome on(Session&,
               W::Settings const&,
               W::Answer& answer) {
        reply<W::SettingsState>(answer) = settings_;
        return {};
    }

    // Checked whole, then stored, then taken: a refusal changes nothing. The SWD clock's bound holds at once, also for
    // the clock that runs now; the rest with the next start.
    Outcome store(W::ProbeSettings const& wanted) {
        if(auto const field = refusedField(wanted)) {
            return refuse(Failure::badSetting, static_cast<std::uint8_t>(*field));
        }
        if(!platform_.storeSettings(storedOf(wanted))) { return refuse(Failure::store); }
        settings_.stored               = wanted;
        settings_.running.swdClockMost = wanted.swdClockMost;
        settings_.running.leaveStuck   = wanted.leaveStuck;
        if(attached_) {
            static_cast<void>(
              platform_.limitSpeed(std::min(speedCap_, settings_.running.swdClockMost)));
        }
        return {};
    }

    Outcome on(Session&,
               W::SettingsWrite const& write,
               W::Answer&              answer) {
        if(auto const stored = store(write.settings); !stored) { return stored; }
        reply<W::SettingsState>(answer) = settings_;
        return {};
    }

    Outcome on(Session& s,
               W::Reboot const&,
               W::Answer& answer) {
        leave(Restart::asked, s.id);
        reply<W::Done>(answer);
        return {};
    }

    // ---- memory
    // `out.size()` bytes from `address`. The part of it that is DHCSR comes from the core layer's read, with the
    // reset bit this session has not seen yet instead of the register's own, or a reset's that lasts. `seen`: this read shows the bit to the
    // client, which has then seen it (false: a look of a wait that goes on - nothing is answered yet).
    [[KVASIR_HOT_FUNC]] Kvasir::Swd::Result<void> readRange(Session&             s,
                                                            std::uint32_t        address,
                                                            std::span<std::byte> out,
                                                            bool                 seen = true) {
        namespace Scs             = Kvasir::Swd::Scs;
        std::uint64_t const begin = address;
        std::uint64_t const end   = begin + out.size();
        std::uint64_t const from  = std::max<std::uint64_t>(begin, Scs::dhcsr);
        std::uint64_t const to    = std::min<std::uint64_t>(end, std::uint64_t{Scs::dhcsr} + 4U);
        if(from >= to) { return readMemory(s.core, address, out); }
        auto const before = static_cast<std::size_t>(from - begin);
        auto const inside = static_cast<std::size_t>(to - from);
        if(before != 0) {
            if(auto const r = readMemory(s.core, address, out.first(before)); !r) { return r; }
        }
        auto const status = coreStatus(s.core);
        if(!status) { return std::unexpected{status.error()}; }
        sawDhcsr(s.core, status->dhcsr);
        noteCore();
        bool const          shown = s.resetPending || resetLasts(s.core);
        std::uint32_t const word
          = (status->dhcsr & ~Scs::Dhcsr::sResetSt) | (shown ? Scs::Dhcsr::sResetSt : 0U);
        if(seen) { s.resetPending = false; }
        for(std::size_t i = 0; i != inside; ++i) {
            auto const byte = static_cast<unsigned>(from - Scs::dhcsr) + static_cast<unsigned>(i);
            out[before + i] = static_cast<std::byte>((word >> (8U * byte)) & 0xFFU);
        }
        auto const after = out.subspan(before + inside);
        if(after.empty()) { return {}; }
        return readMemory(s.core, Scs::dhcsr + 4U, after);
    }

    // A client's read of the target's memory: the whole words as one list of the wire (MemAp::batchRead) - a burst of
    // the line, where an access port transfer at a time (readBytes) is a call of the Phy each - while the clients'
    // lists go on (listsFor: a target that cannot keep up with them is read access by access for a while). Where a
    // list ends, readBytes reads on from the bytes that arrived, and waits for a busy target: no word is read twice
    // but the one the port had read ahead (memory that changes when read: a FIFO, a register that clears). Word
    // accesses only for the words, as readBytes makes them: no byte of the target is read that the client did not
    // ask for.
    [[KVASIR_HOT_FUNC]] Kvasir::Swd::Result<void> readMemory(std::uint8_t         core,
                                                             std::uint32_t        address,
                                                             std::span<std::byte> out) {
        auto&             memory = memory_[core];
        std::size_t const head   = std::min<std::size_t>(out.size(), (0U - address) & 3U);
        std::size_t const words  = (out.size() - head) & ~std::size_t{3};
        if(words == 0) { return memory.readBytes(address, out); }
        if(head != 0) {
            if(auto const r = memory.readBytes(address, out.first(head)); !r) { return r; }
        }
        std::uint32_t const wordsAt = address + static_cast<std::uint32_t>(head);
        auto const          middle  = out.subspan(head, words);
        if(std::size_t const listed = readListed(memory, wordsAt, middle); listed != words) {
            if(auto const r = memory.readBytes(wordsAt + static_cast<std::uint32_t>(listed),
                                               middle.subspan(listed));
               !r)
            {
                return r;
            }
        }
        auto const tail = out.subspan(head + words);
        if(tail.empty()) { return {}; }
        return memory.readBytes(wordsAt + static_cast<std::uint32_t>(words), tail);
    }

    // Whole words from a word address as a list of one access, counted with the clients' lists: how many bytes of
    // `out` arrived, from the first on (MemAp::batchRead) - none while the lists are paused. The rest is the caller's.
    [[KVASIR_HOT_FUNC]] std::size_t readListed(Memory&              memory,
                                               std::uint32_t        address,
                                               std::span<std::byte> out) {
        auto const   now   = platform_.now();
        Lists* const lists = listsFor(clientLists_, now);
        if(lists == nullptr) { return 0; }
        std::size_t const arrived = memory.batchRead(address, out);
        listCounted(*lists, arrived == out.size());
        listsDone(clientLists_, now);
        return arrived;
    }

    // The core's DHCSR as a list of one word where lists go on (counted with the clients', as readListed), else as the
    // core layer reads it. Its read clears S_RESET_ST: a list that was not carried out has not made it.
    [[KVASIR_HOT_FUNC]] Kvasir::Swd::Result<Kvasir::Swd::CoreStatus> coreStatus(std::uint8_t core) {
        std::array<std::byte, 4> dhcsr{};
        auto const               now     = platform_.now();
        bool                     carried = false;
        if(Lists* const lists = listsFor(clientLists_, now); lists != nullptr) {
            std::array<Kvasir::Swd::MemAccess, 1> const look{
              Kvasir::Swd::MemAccess{.address      = Kvasir::Swd::Scs::dhcsr,
                                     .out          = dhcsr,
                                     .value        = 0,
                                     .clearsOnRead = true}
            };
            carried = memory_[core].batch(look) == look.size();
            listCounted(*lists, carried);
            listsDone(clientLists_, now);
        }
        if(!carried) { return cpu_[core].status(); }
        std::uint32_t word{};
        for(std::size_t i = 0; i != dhcsr.size(); ++i) {
            word |= std::to_integer<std::uint32_t>(dhcsr[i]) << (8U * i);
        }
        return cpu_[core].statusOf(word);
    }

    [[KVASIR_HOT_FUNC,
      gnu::noinline]] Outcome
    on(Session&         s,
       W::Access const& access,
       W::Answer&       answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        auto&       accessed = reply<W::Accessed>(answer);
        std::size_t written{};
        for(std::size_t i = 0; i != access.ops.size(); ++i) {
            auto const& op = access.ops[i];
            auto const  at = static_cast<std::uint8_t>(i);
            switch(op.kind) {
            case AccessKind::read:
                {
                    auto const have = accessed.data.size();
                    if(op.size > Limit::accessBytes - have) {
                        return refuse(Failure::badRequest, at);
                    }
                    accessed.data.resize(have + op.size);
                    if(auto const r
                       = readRange(s, op.address, std::span{accessed.data}.subspan(have, op.size));
                       !r)
                    {
                        return refuse(r.error(), at);
                    }
                }
                break;
            case AccessKind::write:
                {
                    if(op.size > access.data.size() - written) {
                        return refuse(Failure::badRequest, at);
                    }
                    if(auto const r = memory_[s.core].writeBytes(
                         op.address,
                         std::span{access.data}.subspan(written, op.size));
                       !r)
                    {
                        return refuse(r.error(), at);
                    }
                    written += op.size;
                }
                break;
            case AccessKind::writeWord:
                if(auto const r = memory_[s.core].write32(op.address, op.value); !r) {
                    return refuse(r.error(), at);
                }
                break;
            default: return refuse(Failure::badRequest, at);
            }
        }
        return {};
    }

    // ---- unasked: the pump, the waits, the profile
    // One pass of the RTT pump. True: it read something.
    /// The turn's passes of the pump. A pass that carried log is followed at once by the next, without the clients'
    /// turn in between: a pass frees a ring of what it held when the pass began, so a ring is not overrun only while
    /// that and what is written until the pass after it has freed it again fit the ring - for a 1 KiB ring written at
    /// 0.9 MB/s every 0.1 ms between two passes is a tenth of the ring. A pass that carried nothing ends the turn's
    /// passes, and so does `followTime` since the first began - but for one pass more behind a pass that its time
    /// bound ended (it was following one ring, Rings::chase(), and that ring is still written): a client's request
    /// waits behind two passes' time bounds at most.
    static constexpr ProbeTime followTime{std::chrono::microseconds{1000}};

    [[KVASIR_HOT_FUNC]] bool pumpSteps() {
        auto const from = platform_.now();
        bool       any  = false;
        bool       more = true;
        while(true) {
            auto const before = pump_.passCounts();
            if(!pumpStep()) { return any; }
            any              = true;
            auto const after = pump_.passCounts();
            if(after.bytes == before.bytes) { return true; }
            if(platform_.now() - from < followTime) { continue; }
            if(after.byTime == before.byTime || !std::exchange(more, false)) { return true; }
        }
    }

    // What a look of the pump at `core`'s DHCSR says: halted or not, a reset seen, halting debug still held. `value`:
    // the word as a pass's list read it, empty where the list did not get that far - the look is made by itself then.
    // Whether any look since the pump's before showed a reset, a client's among them; true too where nothing answers.
    [[KVASIR_HOT_FUNC]] bool pumpLooked(std::uint8_t               core,
                                        std::span<std::byte const> value) {
        Kvasir::Swd::CoreStatus status{};
        if(value.size() == sizeof(std::uint32_t)) {
            status = cpu_[core].statusOf(uc_log::host_rtt::Block::word(value, 0));
        } else {
            auto const asked = cpu_[core].status();
            if(!asked) {
                if(asked.error() == Error::noAnswer) { noteLink(false); }
                return true;
            }
            status = *asked;
        }
        noteLink(true);
        sawDhcsr(core, status.dhcsr);
        if(status.halted != pumpSawHalted_) {
            pumpSawHalted_ = status.halted;
            tell(W::TargetEvent{pumpSawHalted_ ? TargetChange::halted : TargetChange::resumed}, 0);
        }
        noteCore();
        return std::exchange(pumpMissed_[core], false);
    }

    [[KVASIR_HOT_FUNC]] bool pumpStep() {
        readAfterPause();
        if(!pump_.running()) {
            if(pump_.endedByBoot()) { return restartForAway(); }
            // ended otherwise (offsets outside a ring): nothing comes for the clients away any more until one is back
            if(readsForAway()) { endAwayReading(); }
            return false;
        }
        awayRestartSince_.reset();
        // a session kept for clients away whose reading the full stream ring ended: no pass until a client reads
        if(!clientsRead() && !readsForAway()) { return false; }
        if(flasher_.busy()) { return false; }
        if(!pump_.hasRoom()) {
            ++heldBack_;
            pump_.holdBack(platform_.now());
            return whileHeldBack();
        }
        held_.reset();
        bool const away = !clientsRead();
        // a client that is there has every pass at once again
        if(!away) { awayPace_.reset(); }
        if(away && !awayPace_.due(platform_.now())) {
            // only the look for an announced reset keeps its own pace
            if(announced_ == 0 || !listens()) { return false; }
            own();
            return answerAnnouncedReset();
        }
        own();
        if(away && listens() && answerAnnouncedReset()) { return true; }
        auto const core        = pump_.opening().core;
        auto const now         = platform_.now();
        auto       environment = pumpEnvironment(core, listsFor(lists_, now));
        bool const did         = pump_.pass(environment, Pump::Cap::halfWhenShared, now);
        listsDone(lists_, now);
        if(away && pump_.running()) {
            awayPace_.passed(pump_.session(),
                             pump_.upRings(),
                             pump_.told(),
                             pump_.caughtUp(),
                             platform_.now());
        }
        return did;
    }

    // One look of a wait at its value: a read of its session's. True: the wait is over.
    Kvasir::Swd::Result<bool> look(Session& s,
                                   Watch&   watch) {
        std::array<std::byte, Limit::waitBytes> bytes{};
        auto const                              value = std::span{bytes}.first(watch.size);
        if(auto const r = readRange(s, watch.address, value, false); !r) {
            return std::unexpected{r.error()};
        }
        bool const over = watch.look(value, platform_.now());
        // the answer shows the client DHCSR's reset bit when its value has that bit: seen, as by a read
        if(over
           && watch.shows(
             Kvasir::Swd::Scs::dhcsr,
             static_cast<unsigned>(std::countr_zero(Kvasir::Swd::Scs::Dhcsr::sResetSt))))
        {
            s.resetPending = false;
        }
        return over;
    }

    [[KVASIR_HOT_FUNC,
      gnu::noinline]] Outcome
    on(Session&       s,
       W::Wait const& wait,
       W::Answer&     answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        auto watch = Watch::from(wait, answer.tag, platform_.now());
        if(!watch) { return refuse(Failure::badRequest); }
        auto const over = look(s, *watch);
        if(!over) { return refuse(over.error()); }
        if(*over) {
            watch->answerInto(reply<W::Waited>(answer));
        } else {
            s.watch = *watch;   // nothing is answered now: waited() answers
        }
        return {};
    }

    // One burst of the profile. True: one was taken or tried.
    [[KVASIR_HOT_FUNC]] bool profileStep() {
        if(!profiler_.sampling()) { return false; }
        return profiler_.step(
          [this](std::uint8_t core, std::span<std::uint32_t> pcs) {
              own();
              if(traceDue_[core]) {
                  auto const r = cpu_[core].enableTrace();
                  if(!r) {
                      if(r.error() == Error::noAnswer) { noteLink(false); }
                      return false;
                  }
                  traceSet_[core] = traceSet_[core] || *r;
                  traceDue_[core] = false;
              }
              auto const r = cpu_[core].samplePc(pcs);
              if(!r) {
                  traceDue_[core]
                    = true;   // whatever stopped the target's answers may have been a reset
                  if(r.error() == Error::noAnswer) { noteLink(false); }
                  return false;
              }
              noteLink(true);
              // A burst without one address: the core is halted or asleep - or its trace unit is off again (the
              // target's own doing, a reset nobody saw). Switched on in front of the next burst: a register read
              // a burst for a core that sleeps, and a profile that finds its way back by itself.
              if(std::ranges::all_of(
                   pcs,
                   [](std::uint32_t pc) { return pc == Profiler<profileSlots>::noAddress; }))
              {
                  traceDue_[core] = true;
              }
              return true;
          },
          [this] { return platform_.now(); });
    }

    constexpr void dropProfile(Session const& s) {
        if(profiler_.busy() && profiler_.owner() == s.id) { profiler_.drop(); }
    }

    Outcome on(Session&               s,
               W::ProfileStart const& start,
               W::Answer&             answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        // the blocks go out on the stream channel
        if(!s.stream) { return refuse(Failure::badRequest); }
        if(start.cores == 0 || (start.cores >> Limit::cores) != 0) {
            return refuse(Failure::badRequest);
        }
        if(start.mode != ProfileMode::counts && start.mode != ProfileMode::samples) {
            return refuse(Failure::badRequest);
        }
        if(profiler_.busy()) { return refuse(Failure::busy); }
        for(std::size_t core = 0; core != cpu_.size(); ++core) {
            if((start.cores & (1U << core)) == 0) { continue; }
            auto const r = cpu_[core].enableTrace();
            if(!r) { return refuse(r.error()); }
            // set by the probe: given back with halting debug (one the firmware set is the firmware's)
            traceSet_[core] = traceSet_[core] || *r;
            traceDue_[core] = false;
        }
        reply<W::ProfileStarted>(answer).run
          = profiler_.start(s.id, start.cores, start.mode, start.duration, platform_.now());
        return {};
    }

    Outcome on(Session& s,
               W::ProfileStop const&,
               W::Answer& answer) {
        auto& stopped = reply<W::ProfileStopped>(answer);
        stopped.run
          = profiler_.busy() && profiler_.owner() == s.id ? profiler_.stop(platform_.now()) : 0U;
        return {};
    }

    // ---- flash (Flasher.hpp). From the FlashBegin to the FlashEnd the target is the flashing client's: what the
    // others ask of it is refused (busy), the RTT pump reads nothing and the waits look at nothing (their time goes
    // on), a profile that sampled has ended. What a client may ask meanwhile touches no target: Hello, Status,
    // Health, Settings, RttClose, ProfileStop, and a Detach of a client that does not flash. The flashing client
    // itself: FlashPlan, FlashData, FlashSync, FlashVerify and FlashEnd, the same five, and nothing else (badRequest:
    // FlashEnd first) - its Detach would let go of the debug port. A SettingsWrite changes the clock the flashing runs
    // at, and a Reboot would leave the target halted in the flash routines: both wait for the FlashEnd like any request
    // about the target. A flashing whose client went away (abandonFlashing) is ended by the loop's steps: the target
    // stays the flashing's until its closing reset is made.
    //
    // One request about the target is taken from anyone: a reset of the whole chip, by the line or over the debug
    // wires. It is the lever on a target the flashing cannot get on with (a flashing client that hangs, a chip that
    // does not answer it): the flashing ends there, its client is told flashEnd and refused its next FlashData
    // (badRequest), and the chip's reset puts back whatever the flashing had changed (on(Reset), endFlashingForLine).
    //
    // A byte that names no kind is not one of them: it ends nobody's flashing.
    [[nodiscard]] static constexpr bool resetsWholeChip(ResetKind kind) {
        return kind == ResetKind::line || kind == ResetKind::debug || kind == ResetKind::rescue;
    }

    template<typename Request>
    [[nodiscard]] Outcome whileFlashing(Session const& s,
                                        Request const& request) {
        if(!targetWorkedOn()) { return {}; }
        if constexpr(std::same_as<Request, W::Reset>) {
            if(resetsWholeChip(request.kind)) { return {}; }
        }
        constexpr bool anyone
          = std::same_as<Request, W::Hello> || std::same_as<Request, W::Status>
         || std::same_as<Request, W::Health> || std::same_as<Request, W::Settings>
         || std::same_as<Request, W::RttClose> || std::same_as<Request, W::ProfileStop>;
        constexpr bool others = std::same_as<Request, W::Detach>;
        constexpr bool itself
          = std::same_as<Request, W::FlashPlan> || std::same_as<Request, W::FlashData>
         || std::same_as<Request, W::FlashSync> || std::same_as<Request, W::FlashVerify>
         || std::same_as<Request, W::FlashEnd>;
        bool const owner = flasher_.busy() && flasher_.owner() == s.id;
        if(anyone || (others && !owner) || (itself && owner)) { return {}; }
        return refuse(owner ? Failure::badRequest : Failure::busy);
    }

    Outcome on(Session&             s,
               W::FlashBegin const& request,
               W::Answer&           answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        // the routines run on core 0, and the Reset behind the FlashEnd boots the image only from core 0: SYSRESETREQ
        // "resets only the core on which SYSRESETREQ is asserted" (RP2350 datasheet, AIRCR)
        if(s.core != 0) { return refuse(Failure::badRequest); }
        heldFor_.reset();
        tell(W::SessionEvent{s.id, SessionChange::flashBegin, s.name}, s.id);
        // what the rings hold is the ending boot's last words: read first, as far as the stream has room
        drainRings();
        // and the boot ends here (the writer resets the chip, the download replaces its image)
        endUnreadSession();
        // its client is told the rest of what was sampled, then the end (stopped: the flashBegin in front of it says
        // why)
        if(profiler_.sampling()) { static_cast<void>(profiler_.stop(platform_.now())); }
        // Core 0 caught at its reset vector first - a core reset, no instruction of the image run (DEMCR.VC_CORERESET,
        // CortexM::reset). An image that runs into a flash fetch that never ends, or into a lockup, can keep the
        // debugger's accesses through that core's port from ending, and the writer's first steps (the ROM's table, its
        // preparation of the chip's reset) would meet that: on a board such a FlashBegin ended "kept the access
        // waiting", and every access was refused from then on until the chip was reset from outside (FLASH_SPEED.md,
        // "Fixes of the step 1 check"); from the vector the same image's flashing went through. A core a flashing left
        // owing the chip's reset stays where it is (stillOwed: the writer's open() makes that reset). Whether the
        // catch came does not matter here: the writer halts the core again and says what it meets.
        bool const caught = !stillOwed();
        if(caught) {
            // (its result: see above - the writer says what it meets)
            [[maybe_unused]] auto const atVector = coreReset(0, true);
            forget();
        }
        auto const begun = flasher_.begin(s.id, request.size);
        if(!begun) {
            // the writer reset the chip again: the image boots, as far as the target answers - nothing was written
            tell(W::SessionEvent{s.id, SessionChange::flashEnd, s.name}, s.id);
            afterFlashing(begun.error());
            // a writer that changed nothing (refused at the ROM's table) left the core where the catch held it
            if(caught && !flasher_.owesReset()) { static_cast<void>(cpu_[0].go()); }
            // a flash part that is still busy (an erase the firmware had started): the client asks again
            if(flasher_.partBusy()) { return refuse(Failure::flashBusy); }
            return refuse(begun.error());
        }
        reply<W::FlashBegun>(answer) = *begun;
        return {};
    }

    // Each flash request of the flashing client: the engine's (Flasher.hpp), which steps at its start and its end.
    template<typename Reply,
             typename Result>
    static Outcome flashAnswer(Result const& result,
                               W::Answer&    answer) {
        if(!result) { return refuse(result.error()); }
        reply<Reply>(answer) = *result;
        return {};
    }

    Outcome on(Session&,
               W::FlashPlan const& request,
               W::Answer&          answer) {
        if(!flasher_.busy()) { return refuse(Failure::badRequest); }
        return flashAnswer<W::FlashPlanned>(flasher_.plan(request), answer);
    }

    Outcome on(Session&,
               W::FlashData const& request,
               W::Answer&          answer) {
        // no flashing (another client's was refused busy before)
        if(!flasher_.busy()) { return refuse(Failure::badRequest); }
        return flashAnswer<W::FlashStored>(flasher_.data(request), answer);
    }

    Outcome on(Session&,
               W::FlashSync const&,
               W::Answer& answer) {
        if(!flasher_.busy()) { return refuse(Failure::badRequest); }
        return flashAnswer<W::FlashSynced>(flasher_.sync(), answer);
    }

    Outcome on(Session&,
               W::FlashVerify const& request,
               W::Answer&            answer) {
        if(!flasher_.busy()) { return refuse(Failure::badRequest); }
        return flashAnswer<W::FlashVerified>(flasher_.verify(request), answer);
    }

    Outcome on(Session&           s,
               W::FlashEnd const& request,
               W::Answer&         answer) {
        if(!flasher_.busy()) { return refuse(Failure::badRequest); }
        // no new call starts; one in flight is let end by the loop's steps (pending: the client asks again)
        auto const ending = flasher_.finishAsked(request.halt);
        if(!ending) {
            reply<W::FlashEnded>(answer).pending = true;
            return {};
        }
        closedFlashing(s.id, s.name, *ending);
        // the closing reset not made: owed from here on (payOwedReset), the flashing over all the same
        if(ending->error) { return refuse(*ending->error); }
        if(request.halt) { heldFor_ = s.id; }
        reply<W::FlashEnded>(answer) = ending->ended;
        return {};
    }

    // The flashing closed (Flasher::finish): the debug wire and both access ports set up again (the closing reset of
    // the chip, and an open() made again inside the flashing), the others told how it ended.
    void closedFlashing(std::uint16_t                 id,
                        Name const&                   name,
                        typename Flash::Ending const& ending) {
        dap_.relax();
        forget();
        tell(W::SessionEvent{id, ending.told, name}, id);
        // a failed flashing whose closing reset let core 0 run (Wire.hpp flashRunsAfterFailure): the target runs
        // what the boot ROM finds - a reset that ended, so that a reader held by the flashFailed takes the target up
        // again (its firmware check says which image runs, or that none does)
        if(ending.told == SessionChange::flashFailed && ending.ran) {
            tell(W::SessionEvent{id, SessionChange::resetEnd, name}, id);
        }
        if(ending.error == Error::noAnswer) { noteLink(false); }
        noteCore();
    }

    // Core 0 stands at its reset vector where a FlashEnd{halt} or a Reset{haltAtVector} left it, for what its client
    // sends next (a flashing's last Reset, a RAM image's Go) - and that client (heldFor_) is gone, lets the target go,
    // or the probe restarts: the core's reset made in its place, so that the image in the flash boots. On a board a
    // client killed there left the whole image halted for good. The others are told as of a Reset. Nothing where
    // the core runs by now (let go or reset past the probe's requests), and no halt of somebody else's is undone: a
    // Reset, Go or Halt of core 0, a FlashBegin and a guest each end the waiting. A target that does not answer is
    // told so and not asked again: what took it off the wire ended its halt.
    void startHeld() {
        if(!heldFor_ || !attached_) { return; }
        auto const id   = *heldFor_;
        auto const slot = slotOf(id);
        heldFor_.reset();
        alive();   // behind the request its client sent last, in the same turn
        own();
        auto const status = cpu_[0].status();
        if(status && !status->halted) { return; }
        auto const name = slot ? sessions_[*slot].name : Name{};
        tell(W::SessionEvent{id, SessionChange::resetBegin, name}, id);
        auto const reset = coreReset(0, false);
        forget();
        dap_.relax();
        if(!reset && reset.error() == Error::noAnswer) { noteLink(false); }
        noteCore();
        tell(W::SessionEvent{id, SessionChange::resetEnd, name}, id);
    }

    // The flashing client is gone (its connection, the probe's restart): the flashing is ended by the loop's steps
    // (flashStep), which then make its closing reset and tell the others flashFailed, or flashEnd where it had written
    // nothing or the whole image was verified.
    void abandonFlashing(Session const& s) {
        abandonedName_ = s.name;
        flasher_.abandon();
        alive();   // behind the request its client sent last, in the same turn
        static_cast<void>(flashStep());   // closed at once where no call runs
    }

    // One step of a flashing in the loop's turn (Flasher::step): the chip's work goes on between the client's
    // requests, and a flashing whose client went away ends here.
    bool flashStep() {
        if(!flasher_.busy()) { return false; }
        own();
        // a client that holds the flashing but sends nothing (Flash::silenceOfPatiences): ended as for one that left
        if(flasher_.silent()) {
            auto const slot = slotOf(flasher_.owner());
            abandonedName_  = slot ? sessions_[*slot].name : Name{};
            flasher_.abandon();
        }
        // a call in flight is polled every turn, the next one started in the turn behind it; with nothing to do
        // without the client the loop may wait
        bool const did = flasher_.work();
        if(!flasher_.abandoned() || flasher_.callInFlight()) { return did; }
        auto const owner  = flasher_.owner();
        auto const ending = flasher_.finish(!Flash::runAfterFailure);
        if(!flasher_.endsInChipReset()) {
            afterFlashing(ending.error);
            tell(W::SessionEvent{owner, ending.told, abandonedName_}, owner);
            // the core's own reset booted what the flash holds (afterFlashing)
            if(ending.told == SessionChange::flashFailed) {
                tell(W::SessionEvent{owner, SessionChange::resetEnd, abandonedName_}, owner);
            }
            return true;
        }
        closedFlashing(owner, abandonedName_, ending);
        return true;
    }

    // Behind a flashing nobody ends with a Reset: the writer's closing reset of the chip booted the image again (its
    // clocks are the reset's: a reset of the core alone would start the image on what the flashing raised) - as far as
    // the target answers; one that does not stays halted where the writer left it, and the reset is owed
    // (payOwedReset). Both access ports are set up again.
    void afterFlashing(std::optional<Error> failed) {
        if(!flasher_.endsInChipReset()) {
            // FlashTuning::closeByChipReset false: the writer left core 0 halted at its stub and raised no clock - the
            // core's own reset boots the image (DHCSR.C_HALT "resets to zero on a Warm reset", DDI0553B.y D1.2.39)
            // (no E19 release here: the image has not run since FlashBegin's coreReset or the writer's FRCE_OFF 0)
            auto const reset = cpu_[0].reset(false);
            failed           = reset ? std::optional<Error>{} : std::optional{reset.error()};
        }
        forget();
        dap_.relax();
        if(failed == Error::noAnswer) { noteLink(false); }
        noteCore();
    }

    // A flashing's closing reset of the chip that could not be made when the flashing ended (Flasher::owesReset: the
    // target did not answer, the reset did not come): core 0 stays halted on what the flashing made of the clocks, and
    // nothing lets it go from there - on(Reset) and on(Go) of core 0 make the chip's reset first or are refused. Where
    // nobody asks, the probe makes it by itself, every owedRetry while a client holds the target, and the image
    // boots; the first try waits owedRetry too - the client's own Reset behind its refused FlashEnd comes first.
    // Beside a guest only behind one that is idle, and only while core 0 is halted in the writer's stub: anywhere else
    // the core is where the debugger took it, whatever became of the clocks, and the reset waits for the guest's end.
    void payOwedReset() {
        if(!flasher_.owesReset()) {
            owedAgainAt_.reset();
            return;
        }
        if(guestHolds() || !attached_ || stayingOff() || inResetPause()) { return; }
        auto const now = platform_.now();
        if(!owedAgainAt_) { owedAgainAt_ = now + owedRetry; }
        if(now < *owedAgainAt_) { return; }
        alive();
        own();
        if(!stillOwed()) { return; }
        if(guestSlot_ && !flasher_.coreAtStub()) {
            owedAgainAt_ = platform_.now() + owedRetry;
            return;
        }
        auto const made = flasher_.makeReset(false);
        afterFlashing(made ? std::optional<Error>{} : std::optional{made.error()});
        owedAgainAt_ = platform_.now() + owedRetry;
        if(made) { letGoLeftBehind(); }
    }

    // ---- a flashing the run before this one did not end
    // What a flashing owes its target is known in this probe's RAM alone. A probe that stopped in the middle of one
    // without being asked (a panic, its watchdog, its supply) left core 0 halted in the flash writer's stub, on raised
    // clocks, and nobody let it go: the board looked dead until it was flashed again, and a client's Reset of the core
    // started the image on those clocks. So behind such a start the probe looks by itself, without a client
    // (Writer::whereIsCore says how it tells this from a core somebody halted, which it leaves alone), and makes the
    // chip's reset. A target that does not answer, or whose core still runs a routine of the boot ROM's (an erase goes
    // on without the probe), is looked at again until leftBehindFor is over.
    //
    // Every power-up of the probe is such a start, and mostly nothing was left behind. So nobody's target is touched:
    //  - the look begins at the debug port, which keeps the power-up requests of whoever used it last (Dap::
    //    controlFound). None there: nobody did since the target's own power-up, no flashing either. The look is over,
    //    and a target that sleeps sleeps on: a request of the look's own would wake it, and keep it awake for good
    //    (CSYSPWRUPREQ "inhibits any further software initiated power state transitions", RP2350 datasheet 6.2.3.3);
    //  - what the look meets is no stuck bus to be freed (noteStuck): that reset is made for a client that wants the
    //    target, and for a flashing's owed one;
    //  - the pins are let go again.
    [[gnu::noinline]] void lookForLeftBehind() {
        auto const now = platform_.now();
        if(now < leftBehindAt_) { return; }
        leftBehindAt_  = now + leftBehindEvery;
        leftBehindDue_ = now < leftBehindFor;
        // a guest looks after its target itself, and nothing touches one in the pause of its announced reset
        if(guestSlot_ || inResetPause()) { return; }
        alive();
        own();
        bool const ownPins = !attached_;
        if(ownPins && !portWasUsed()) { return; }
        if(!ownPins || bringUp()) {
            using At        = typename Flash::Writer::CoreAt;
            auto const core = flasher_.findLeftBehind();
            if(core && *core != At::routine) { leftBehindDue_ = false; }
            if(core && *core == At::stub) {
                ++leftBehind_;
                auto const made = flasher_.makeReset(false);
                afterFlashing(made ? std::optional<Error>{} : std::optional{made.error()});
                if(!made) { return; }   // owed: the pins stay held for payOwedReset's next try
                letGoLeftBehind();
            } else if(ownPins) {
                releaseIfUnused();
            }
        }
        if(!debugInUse()) {
            seenFaults_ = dap_.counters().accessFaults;
            seenGaveUp_ = troubles();
        }
    }

    // The debug port of a target nobody is attached to carries the power-up requests of somebody who used it. False: it
    // does not, and there is nothing to look for any more, or it did not answer; the pins are let go.
    bool portWasUsed() {
        constexpr std::uint32_t power
          = Kvasir::Swd::Dp::CtrlStat::cdbgPwrUpReq | Kvasir::Swd::Dp::CtrlStat::csysPwrUpReq;
        auto const found = dap_.controlFound(true);
        if(found && (*found & power) == power) { return true; }
        if(found) { leftBehindDue_ = false; }
        platform_.releaseTarget();
        return false;
    }

    // The reset of a flashing nobody is there for is made: its halting debug is given back as that of a use that ended
    // now (keepDebug), and the pins are let go.
    void letGoLeftBehind() {
        if(debugInUse()) { return; }
        debugHeld_[0] = true;
        debug_.held   = true;
        releaseIfUnused();
    }

    // Flasher::owesReset() after a look at core 0: a reset of the chip that came from elsewhere meanwhile (the
    // board's button, its supply) shows in the core's own word on it (noteCore), and an image that booted behind it is
    // not reset once more.
    bool stillOwed() {
        if(!flasher_.owesReset()) { return false; }
        static_cast<void>(cpu_[0].status());
        noteCore();
        return flasher_.owesReset();
    }

    // Behind a reset of the whole chip that ended a flashing, or came while one owed the chip its reset: `shown` by
    // the core (afterChipReset), it was that reset. Else core 0 still stands where the flashing left it, and nobody
    // else may come for it - this reset was somebody's lever on a flashing whose client hangs: the flashing's own
    // closing reset is made. One that cannot be made either stays owed (payOwedReset).
    void behindFlashing(Kvasir::Swd::Result<bool> const& shown) {
        if(shown && *shown) {
            flasher_.chipWasReset();
            return;
        }
        alive();
        if(!stillOwed()) { return; }
        auto const made = flasher_.makeReset(false);
        afterFlashing(made ? std::optional<Error>{} : std::optional{made.error()});
    }

    // The flash writer's reset of the chip is over (FlashHooks): the idle cycles and the slower clock its boot ROM's
    // slow flash made the debug port take are not needed for the flashing.
    void flashSettled() {
        dap_.relax();
        static_cast<void>(
          platform_.limitSpeed(std::min(speedCap_, settings_.running.swdClockMost)));
    }

    // ---- the core
    Outcome on(Session& s,
               W::Halt const&,
               W::Answer& answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        if(auto const r = cpu_[s.core].halt(); !r) { return refuse(r.error()); }
        if(s.core == 0) { heldFor_.reset(); }
        reply<W::Done>(answer);
        return {};
    }

    Outcome on(Session& s,
               W::Go const&,
               W::Answer& answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        if(s.core == 0 && stillOwed()) {
            // halted where a flashing left it, on that flashing's clocks: it goes behind the chip's reset, or not
            auto const made = flasher_.makeReset(false);
            afterFlashing(made ? std::optional<Error>{} : std::optional{made.error()});
            if(!made) { return refuse(made.error()); }
            reply<W::Done>(answer);
            return {};
        }
        if(auto const r = cpu_[s.core].go(); !r) { return refuse(r.error()); }
        if(s.core == 0) { heldFor_.reset(); }
        reply<W::Done>(answer);
        return {};
    }

    [[KVASIR_HOT_FUNC,
      gnu::noinline]] Outcome
    on(Session& s,
       W::CoreStatus const&,
       W::Answer& answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        auto const status = coreStatus(s.core);
        if(!status) { return refuse(status.error()); }
        sawDhcsr(s.core, status->dhcsr);
        auto& state    = reply<CoreState>(answer);
        state.halted   = status->halted;
        state.sleeping = status->sleeping;
        state.lockedUp = status->lockedUp;
        return {};
    }

    Kvasir::Swd::Result<bool> halted(Session& s) {
        auto const status = coreStatus(s.core);
        if(!status) { return std::unexpected{status.error()}; }
        sawDhcsr(s.core, status->dhcsr);
        return status->halted;
    }

    Outcome on(Session&                s,
               W::ReadRegisters const& read,
               W::Answer&              answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        auto const stopped = halted(s);
        if(!stopped) { return refuse(stopped.error()); }
        if(!*stopped) { return refuse(Failure::notHalted); }
        auto& values = reply<W::RegisterValues>(answer);
        for(unsigned i = 0; i != Limit::registers; ++i) {
            if(((read.which >> i) & 1U) == 0) { continue; }
            auto const value = cpu_[s.core].readRegister(static_cast<Kvasir::Swd::CoreRegister>(i));
            if(!value) { return refuse(value.error(), static_cast<std::uint8_t>(i)); }
            values.values.push_back(*value);
        }
        return {};
    }

    Outcome on(Session&                s,
               W::WriteRegister const& write,
               W::Answer&              answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        if(write.index >= Limit::registers) { return refuse(Failure::badRequest); }
        auto const stopped = halted(s);
        if(!stopped) { return refuse(stopped.error()); }
        if(!*stopped) { return refuse(Failure::notHalted); }
        if(auto const r
           = cpu_[s.core].writeRegister(static_cast<Kvasir::Swd::CoreRegister>(write.index),
                                        write.value);
           !r)
        {
            return refuse(r.error());
        }
        reply<W::Done>(answer);
        return {};
    }

    Outcome on(Session& s,
               W::ClearBreakpoints const&,
               W::Answer& answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        if(auto const r = cpu_[s.core].clearBreakpoints(); !r) { return refuse(r.error()); }
        reply<W::Done>(answer);
        return {};
    }

    // ---- resets
    // A core's own reset (SYSRESETREQ, CortexM::reset). Core 0's behind RP2350-E19's workaround (Rp2350::
    // releaseForcedOff): a FRCE_OFF bit an image set besides PROC1 held core 0 in that reset for good on a board -
    // every Reset "did not get there in time", no flashing began (FLASH_SPEED.md, "The wedge of step 1").
    Kvasir::Swd::Result<void> coreReset(std::uint8_t core,
                                        bool         haltAtVector) {
        // what the release cannot reach (an image that keeps the bus, a PSM that is not there) the reset is tried on all
        // the same: it is the cure for the first, and says what it meets itself
        if(core == 0) { static_cast<void>(Kvasir::Swd::Rp2350::releaseForcedOff(memory_[0])); }
        return cpu_[core].reset(haltAtVector);
    }

    // The reset line pulsed: the whole chip reset, its debug port with it. The answer: afterChipReset's.
    Kvasir::Swd::Result<bool> lineReset(std::uint8_t core,
                                        Millis       low) {
        platform_.holdReset(true);
        platform_.wait(std::chrono::duration_cast<std::chrono::microseconds>(low));
        platform_.holdReset(false);
        return afterChipReset(core);
    }

    // Read once in front of a reset of the whole chip, where the port is up: S_RESET_ST is sticky, and what shows
    // behind the reset is to be this reset's - not the target's power-up, which nobody may have looked at yet.
    void lookBeforeReset(std::uint8_t core) {
        static_cast<void>(cpu_[core].status());
        noteCore();
    }

    // The whole chip reset over the two debug wires: the debug reset (Dap::debugReset) or the rescue (Rp2350::rescue) -
    // from the port brought up new, as a target that needs one may have lost it or be out of step (then the request is
    // tried all the same, as freeStuck does). The answer: afterChipReset's.
    Kvasir::Swd::Result<bool> wireReset(std::uint8_t core,
                                        ResetKind    kind) {
        if(auto const id = bringUp(); id) {
            lookBeforeReset(core);
        } else if(id.error() == Error::noAnswer || id.error() == Error::phy) {
            return std::unexpected{id.error()};
        }
        alive();   // the bring-up is over: what follows takes no longer than a reset by the line (BoardChecks)
        if(kind == ResetKind::rescue) {
            if(auto const r = Kvasir::Swd::Rp2350::rescue(dap_); !r) {
                return std::unexpected{r.error()};
            }
        } else if(auto const r = dap_.debugReset();
                  !r && r.error() != Error::unsupported && r.error() != Error::protocol)
        {
            // (these two: the request was written, its acknowledge did not come or did not go - freeStuck's comment)
            return std::unexpected{r.error()};
        }
        auto const shown = afterChipReset(core);
        // The boot ROM stands where the rescue stops it (RP2350 datasheet 3.5.8: it "halts the processor"): held by the
        // debugger too, so that core registers and a flashing find it as any halted core.
        if(shown && kind == ResetKind::rescue) {
            if(auto const r = cpu_[core].halt(); !r) { return std::unexpected{r.error()}; }
        }
        return shown;
    }

    // Behind a reset of the whole chip: the port brought up again, as often as it takes the chip to answer. False: the
    // core answers and says it was not reset (its first look, S_RESET_ST clear) - the reset did not reach it.
    Kvasir::Swd::Result<bool> afterChipReset(std::uint8_t core) {
        Kvasir::Swd::Result<std::uint32_t> id{std::unexpected{Error::noAnswer}};
        auto const                         attachBy = platform_.now() + lineAttachTime;
        do {
            platform_.wait(lineAttachPause);
            id = bringUp();
        } while(!id && platform_.now() < attachBy);
        if(!id) { return std::unexpected{id.error()}; }
        // The core's own word on it (S_RESET_ST), for every session - once the core can be reached: its access port
        // may refuse a moment longer than the debug port.
        Kvasir::Swd::Result<Kvasir::Swd::CoreStatus> status{std::unexpected{Error::timeout}};
        auto const                                   coreBy = platform_.now() + lineCoreTime;
        bool                                         first  = true;
        do {
            forget();
            status = cpu_[core].status();
            // a look that failed may have cleared the bit: only the first says that there was no reset
            first = first && status.has_value();
        } while(!status && platform_.now() < coreBy);
        dap_
          .relax();   // the chip starts again: what its boot ROM's slow flash made necessary is not
        if(!status) { return std::unexpected{status.error()}; }
        return !first || (status->dhcsr & Kvasir::Swd::Scs::Dhcsr::sResetSt) != 0;
    }

    // A reset of the whole chip (every kind but `system`) needs no Attach: it is the lever on a target no attach gets
    // through to (a bus that refuses every access, a debug port that does not come up), and it brings the debug port up
    // itself. Asked while a flashing runs, by anyone, it ends that flashing first (whileFlashing, endFlashingForLine).
    //
    // Whether the chip was reset the core says (afterChipReset): on a target whose reset line is not wired a pulse of
    // it does nothing, and an answer Done would send a user looking elsewhere (Failure::noReset). The bit is sticky:
    // read once in front of the reset (lookBeforeReset), with the port brought up for it where nobody is attached.
    // Where the port does not come up in front of the reset and does behind it, that is the reset's doing.
    Outcome on(Session&        s,
               W::Reset const& reset,
               W::Answer&      answer) {
        bool const wholeChip = resetsWholeChip(reset.kind);
        bool const byLine    = reset.kind == ResetKind::line;
        if(!s.attached && !wholeChip) { return refuse(Failure::notAttached); }
        if(byLine && reset.low > lineLowMax) { return refuse(Failure::badRequest); }
        endFlashingForLine();
        bool const owedByFlashing = flasher_.owesReset();
        tell(W::SessionEvent{s.id, SessionChange::resetBegin, s.name}, s.id);
        // what the rings hold is the ending boot's last words: read first, as far as the stream has room
        drainRings();
        Outcome outcome{};
        // The line, the debug reset and the rescue reset the whole chip ("EXTERNAL RESET (RUN)", "DEBUGGER RESET REQ",
        // "DEBUGGER RESCUE": RP2350 datasheet 7.3.1, Table 560): what `before` writes is reset with it, and these are
        // what frees a target whose bus is stuck - where those writes are refused. They are left out.
        for(std::size_t i = 0; !wholeChip && i != reset.before.size() && outcome; ++i) {
            if(auto const r
               = memory_[s.core].write32(reset.before[i].address, reset.before[i].value);
               !r)
            {
                outcome = refuse(r.error(), static_cast<std::uint8_t>(i));
            }
        }
        // Core 0 halted where a flashing left it that could not reset the chip (Flasher::owesReset): its own reset
        // would boot the image on that flashing's clocks - the chip's reset is made, which is the core's too. What
        // `before` wrote into RAM stays, as with the core's reset.
        bool const owed = !wholeChip && s.core == 0 && stillOwed();
        if(wholeChip) {
            if(byLine) {
                if((attached_ && linkUp_) || bringUp()) { lookBeforeReset(s.core); }
                alive();   // what follows is bounded on its own (BoardChecks)
            }
            auto const shown
              = byLine ? lineReset(s.core, reset.low) : wireReset(s.core, reset.kind);
            forget();
            dap_.relax();
            if(owedByFlashing) { behindFlashing(shown); }
            if(!shown) {
                outcome = refuse(shown.error());
            } else if(!*shown) {
                outcome = refuse(Failure::noReset);
            } else {
                // the image boots again - behind a rescue the core stands in the boot ROM, for as long as nobody lets
                // it go: its client leaves it so for whoever flashes it (no startHeld)
                heldFor_.reset();
                debugDue_ = true;
                traceDue_.fill(true);
                endUnreadSession();
            }
        } else if(outcome) {
            auto const r = owed ? flasher_.makeReset(reset.haltAtVector)
                                : coreReset(s.core, reset.haltAtVector);
            forget();
            dap_.relax();
            if(!r) {
                outcome = refuse(r.error(), static_cast<std::uint8_t>(reset.before.size()));
            } else if(s.core == 0) {
                // the image boots again: SYSRESETREQ "resets only the core on which SYSRESETREQ is asserted, and not
                // the wider system" (RP2350 datasheet, M33 AIRCR) - core 0 is the one that boots the image, core 1's
                // reset leaves the boot that logs running
                heldFor_.reset();
                if(reset.haltAtVector) { heldFor_ = s.id; }
                endUnreadSession();
            }
        }
        tell(W::SessionEvent{s.id, SessionChange::resetEnd, s.name}, s.id);
        if(outcome) { reply<W::Done>(answer); }
        return outcome;
    }

    // ---- a target whose bus is stuck
    // An access port whose accesses never end - an RP2350's core 0 bus waiting for an access that never comes
    // (kvasir_probe/notes/debuggers.md, STALL.md in plans/kvasir_probe) - answers WAIT to all but DPIDR, CTRL/STAT and
    // ABORT, and no DAPABORT ends it (IHI 0074E B4.2.3: "an AP implementation might be unable to terminate a
    // transfer"). Each access then ends Error::busy behind its patience (Dap.hpp), and an attach that meets a port out of
    // step ends Error::protocol. When such ends go on for stuckTime, with no gap of stuckGap between two, the probe
    // frees the target by itself - never while a flashing or a guest that is heard holds it (a debugger that decides
    // about its target), and not when the target answers by then (the guest's own reset or the flashing's freed it while
    // the ends were still counted): first the debug reset (CDBGRSTREQ: on an RP2350 a chip-level reset that keeps the SW-DP,
    // datasheet 7.3.1 Table 560 "DEBUGGER RESET REQ"; Arm's "last resort to unblock a locked up system", B1.5) - the
    // datasheet does not say that its SW-DP acknowledges it (CDBGRSTACK may read 0, IHI 0074E B2.4.1), so whether it
    // freed the target is asked of the target whatever debugReset() said once the request was written -, then the
    // reset line ("EXTERNAL RESET (RUN)", the same table: the whole chip). Freed: the SRAM answers through core 0's
    // access port. Kept as the probe's last Freeing, which every Welcome and Status carries: a client learns it at its
    // next connection, with a stream or without one (a printer whose accesses fail connects again every second, and
    // has no stream while its attaches fail). A target neither frees is kept so too, and tried again after freeAgain.
    static constexpr Millis stuckLineLow{10};
    /// The start of the RP2350's SRAM (datasheet 2.2, the address map): what a freed target answers.
    static constexpr std::uint32_t sramBase{0x2000'0000};

    // Whether the Dap gave an access up since the last look, and since when that goes on.
    //
    // An access the port refused (the access fault) counts too - one a port that may issue it refused, nothing of its
    // security changed by the look behind it (secureAccesses) and neither core's port locked (DeviceEn 1, 3.5.9.2: a
    // locked chip is no stuck bus) unless the chip holds a reset it does not end (resetHeld). On a board a bus refused every access so, for good, behind an access that never
    // ended and was given up (FLASH_SPEED.md, "Fixes of the step 1 check": attaches refused for 12 minutes, freed by
    // the reset line from outside). A wrong address a client reads is counted the same: freeStuck looks at the SRAM
    // first and leaves a target alone whose memory answers.
    [[KVASIR_HOT_FUNC]] void noteStuck() {
        if(dap_.counters().accessFaults != seenFaults_ && !guestHolds() && !flasher_.busy()) {
            auto const secured = secured_;
            secureAccesses();
            if(secured_ == secured && (!aCoreLocked() || resetHeld())) { ++faultTrouble_; }
        }
        auto const gaveUp = troubles();
        if(gaveUp == seenGaveUp_) {
            if(stuckSince_ && platform_.now() - lastGaveUp_ > stuckGap) { stuckSince_.reset(); }
            return;
        }
        seenGaveUp_    = gaveUp;
        auto const now = platform_.now();
        if(now - lastGaveUp_ > stuckGap) {
            stuckSince_.reset();
            leftAlone_ = false;   // a stretch of its own
        }
        if(!stuckSince_) { stuckSince_ = now; }
        lastGaveUp_ = now;
    }

    // What noteStuck counts: accesses the Dap gave up, attaches that met a port out of step, accesses refused.
    [[nodiscard]] std::uint32_t troubles() {
        return dap_.counters().gaveUp + attachTrouble_ + faultTrouble_;
    }

    // The chip holds a reset of its debug domain: CTRL/STAT.CDBGRSTACK 1 (IHI 0074E B2.4.1, Figure B2-4). The probe
    // never has a request of its own out when it looks (Dap::debugReset takes it back, every attach writes CTRL/STAT
    // without it), so the reset is one nobody ends: the system's (on a board an RP2350 stayed so for minutes, both
    // cores' ports DeviceEn 0 beside it - what a debug key's lock shows too, which leaves CDBGRSTACK 0 -, until its
    // reset line was pulsed: FLASH_SPEED.md, "Fixes of the step 1 check"), or a guest's request it left standing when
    // it went (yieldGuest puts its CTRL/STAT back).
    bool resetHeld() {
        auto const status = dap_.readDp(Kvasir::Swd::Dp::ctrlStat);
        return status && (*status & Kvasir::Swd::Dp::CtrlStat::cdbgRstAck) != 0;
    }

    // Either core's access port may not issue accesses (CSW.DeviceEn 0: a debug key not entered, debug disabled).
    bool aCoreLocked() {
        return std::ranges::any_of(
          std::array{Kvasir::Swd::Rp2350::Ap::core0, Kvasir::Swd::Rp2350::Ap::core1},
          [this](auto ap) {
              auto const enabled = Kvasir::Swd::Rp2350::deviceEnabled(dap_, ap);
              return enabled && !*enabled;
          });
    }

    // ---- a stuck target left as it is (Attach::leaveStuck, ProbeSettings::leaveStuck)
    // A client's wish holds while the client is connected - its Attach may be refused, a stuck target refuses all - and
    // behind that until another client attaches without it: a printer whose accesses fail connects again every second,
    // and the target is not to be reset in the gap. An Attach without the wish ends it only leaveKept after the last
    // client that had it, so another client's short visit in that gap does not; one kept longer than its client by such
    // a visit ends at the next Attach (a stuck target makes every client attach again and again).

    [[nodiscard]] bool leavesStuck() const {
        return settings_.running.leaveStuck || leaveWished_.has_value();
    }

    [[nodiscard]] bool leaveWishHeld() const {
        return std::ranges::any_of(sessions_,
                                   [](Session const& s) { return s.used && s.leaveStuck; });
    }

    // The session lets go of the target, or is gone: from here on its wish is only remembered.
    void noteLeaveWish(Session& s) {
        if(std::exchange(s.leaveStuck, false)) { leaveWished_ = platform_.now(); }
    }

    void takeLeaveWish(Session& s,
                       bool     wished) {
        bool const had = std::exchange(s.leaveStuck, wished);
        if(wished) {
            leaveWished_ = platform_.now();
            return;
        }
        if(!leaveWished_ || leaveWishHeld()) { return; }
        // the client that asked for it takes it back, or another one comes and the last that had it does not
        if(had || platform_.now() - *leaveWished_ >= leaveKept) {
            leaveWished_.reset();
            freeAgainAt_.reset();   // what the wish put off
        }
    }

    void keepFreeing(FreeStep step) {
        freed_ = Freeing{.number = stuckFrees_, .step = step, .at = platform_.now()};
    }

    // The SRAM read through core 0's access port: a target whose bus works.
    bool memoryAnswers() {
        forget();
        return memory_[0].read32(sramBase).has_value();
    }

    // The steps above, when it is time for them. True: they were taken.
    [[KVASIR_HOT_FUNC]] bool freeStuck() {
        if(!stuckSince_ || lastGaveUp_ - *stuckSince_ < stuckTime || flasher_.busy()
           || guestHolds())
        {
            return false;
        }
        if(freeAgainAt_ && platform_.now() < *freeAgainAt_) { return false; }
        stuckSince_.reset();
        own();
        if(memoryAnswers() || (bringUp().has_value() && memoryAnswers())) {
            // freed meanwhile: the ends counted are history
            seenFaults_ = dap_.counters().accessFaults;
            seenGaveUp_ = troubles();
            freeAgainAt_.reset();
            alive();
            return false;
        }
        if(leavesStuck()) {
            // told once a stretch, and looked at again as seldom as a target no step frees
            if(!std::exchange(leftAlone_, true)) {
                ++stuckFrees_;
                keepFreeing(FreeStep::leftAlone);
            }
            freeAgainAt_ = platform_.now() + freeAgain;
            seenFaults_  = dap_.counters().accessFaults;
            seenGaveUp_  = troubles();
            alive();
            return false;
        }
        ++stuckFrees_;
        // the request written (unsupported: no acknowledge; protocol: one that stayed): the chip may have reset
        auto const requested = dap_.debugReset();
        bool const written   = requested.has_value() || requested.error() == Error::unsupported
                            || requested.error() == Error::protocol;
        bool       freed     = written && bringUp().has_value() && memoryAnswers();
        if(freed) {
            keepFreeing(FreeStep::debugReset);
            // a chip-level reset, the processor's Cold reset with it (RP2350 datasheet 7.3.1, Table 560 "DEBUGGER
            // RESET REQ"): its own word on it taken for every session, as lineReset does - noteCore below then sets
            // C_DEBUGEN and the trace enable due again (both "reset to zero on a Cold reset", DDI0553B.y D1.2.39,
            // D1.2.37); due also where that read fails
            static_cast<void>(cpu_[0].status());
            debugDue_ = true;
            traceDue_.fill(true);
        } else {
            alive();
            freed = lineReset(0, stuckLineLow).has_value() && memoryAnswers();
            keepFreeing(freed ? FreeStep::resetLine : FreeStep::notFreed);
        }
        forget();
        dap_.relax();
        noteCore();
        if(freed) {
            freeAgainAt_.reset();
        } else {
            ++stuckNotFreed_;
            freeAgainAt_ = platform_.now() + freeAgain;
        }
        // what the steps met themselves is no new stall
        seenFaults_ = dap_.counters().accessFaults;
        seenGaveUp_ = troubles();
        alive();
        return true;
    }

public:
    /// How long accesses given up go on before the probe frees the target, and how long after a freeing that failed it
    /// tries again (above).
    static constexpr std::chrono::milliseconds stuckTime{1000};
    /// The longest gap between two that still counts as going on: longer than a client's pause between two tries (a
    /// printer attaches again once a second).
    static constexpr std::chrono::seconds stuckGap{5};
    static constexpr std::chrono::seconds freeAgain{10};
    /// How long behind the last client that asked for a stuck target to be left alone an Attach without that wish does
    /// not end it (leavesStuck): longer than a client that lost its connection takes to come back.
    static constexpr std::chrono::seconds leaveKept{10};

    /// How long behind a flashing whose closing reset of the chip was not made, and behind every try that failed, the
    /// probe makes that reset by itself (payOwedReset).
    static constexpr std::chrono::milliseconds owedRetry{2000};

    /// Behind a start nobody asked for: how often the probe looks for a flashing left behind (lookForLeftBehind), and
    /// for how long - more than the longest erase of a unit the flash parts state (2 s, W25Q128JV tBE2).
    static constexpr std::chrono::milliseconds leftBehindEvery{500};
    static constexpr std::chrono::seconds      leftBehindFor{5};

    /// Flashings of the run before that this one found unended.
    [[nodiscard]] constexpr std::uint32_t leftBehind() const { return leftBehind_; }

    /// Stuck targets the probe tried to free (above) or left alone as it was told to, and of them the ones it could not
    /// free.
    [[nodiscard]] constexpr std::uint32_t stuckFrees() const { return stuckFrees_; }

    [[nodiscard]] constexpr std::uint32_t stuckNotFreed() const { return stuckNotFreed_; }

    /// Times a core's access port was made to issue the accesses it may (secureAccesses, Rp2350::matchSecurity).
    [[nodiscard]] constexpr std::uint32_t secured() const { return secured_; }

private:
    // ---- RTT
    // The pump's surroundings: the memory of the core it reads through, the platform's time.
    // The pump's lists (MemAp::batch, uc_log's Rings::readInto), and apart from them the clients' reads as lists
    // (readListed): what they came to. A list that ends early (the target did not take a transfer) costs its pass only
    // speed - what it left goes access by access, which waits for a busy target. A target that cannot keep up with
    // lists at all (a slow clock) ends every one: after listEndsInARow in a row the passes (reads) go access by access
    // for stepByStep, then lists are tried again. Apart, so that a client's reads of memory that faults (a debugger
    // that probes) pause no pass of the pump, and its carried ones hide no target that cannot keep up with the pump's.
    std::uint32_t heldBack_{};   // heldBack()

    struct Lists {
        std::uint32_t            carried{};   // lists carried out whole
        std::uint32_t            ended{};     // lists that ended early
        unsigned                 inARow{};
        std::optional<ProbeTime> stepUntil{};
    };

    static constexpr unsigned  listEndsInARow{8};
    static constexpr ProbeTime stepByStep{std::chrono::milliseconds{100}};

    // The counts of `lists` (the pump's lists_, the clients' clientLists_) for a pass or read that begins `now`;
    // nullptr: it goes access by access.
    static constexpr Lists* listsFor(Lists&    lists,
                                     ProbeTime now) {
        if(lists.stepUntil) {
            if(now < *lists.stepUntil) { return nullptr; }
            lists.stepUntil.reset();
        }
        return &lists;
    }

    static constexpr void listCounted(Lists& lists,
                                      bool   carried) {
        if(carried) {
            ++lists.carried;
            lists.inARow = 0;
        } else {
            ++lists.ended;
            ++lists.inARow;
        }
    }

    static constexpr void listsDone(Lists&    lists,
                                    ProbeTime now) {
        if(lists.inARow < listEndsInARow) { return; }
        lists.inARow    = 0;
        lists.stepUntil = now + stepByStep;
    }

    struct MemoryEnvironment {
        Memory& memory;
        Pf&     platform;
        bool    failed{};   // an access failed
        Error   last{};     // and why the last one did
        Lists*  lists{};    // nullptr: every access by itself

        /// A list of the pump's accesses as few bursts of the debug wire (uc_log::host_rtt::BatchEnvironment): how
        /// many were done; the caller asks for the rest by read() and writeWord().
        [[KVASIR_HOT_FUNC]] std::size_t batch(std::span<uc_log::host_rtt::Access const> list) {
            if(lists == nullptr || list.empty()) { return 0; }
            std::array<Kvasir::Swd::MemAccess, (2 * Limit::rttRings) + 2> accesses{};
            std::size_t const count = std::min(list.size(), accesses.size());
            for(std::size_t i = 0; i != count; ++i) {
                accesses[i] = Kvasir::Swd::MemAccess{.address      = list[i].address,
                                                     .out          = list[i].out,
                                                     .value        = list[i].value,
                                                     .clearsOnRead = clearsOnRead(list[i])};
            }
            std::size_t const done
              = memory.batch(std::span<Kvasir::Swd::MemAccess const>{accesses}.first(count));
            listCounted(*lists, done == count);
            return done;
        }

        // The look at the core that rides in a pass's list (pumpStep): its read clears S_RESET_ST.
        [[KVASIR_HOT_FUNC]] static constexpr bool
        clearsOnRead(uc_log::host_rtt::Access const& access) {
            return access.address == Kvasir::Swd::Scs::dhcsr && access.out.size() == 4;
        }

        bool read(std::uint32_t        address,
                  std::span<std::byte> out) {
            return took(memory.readBytes(address, out));
        }

        bool write(std::uint32_t              address,
                   std::span<std::byte const> data) {
            return took(memory.writeBytes(address, data));
        }

        bool writeWord(std::uint32_t address,
                       std::uint32_t value) {
            return took(memory.write32(address, value));
        }

        std::chrono::microseconds now() {
            return std::chrono::duration_cast<std::chrono::microseconds>(platform.now());
        }

        void wait(std::chrono::microseconds time) { platform.wait(time); }

        bool took(Kvasir::Swd::Result<void> const& result) {
            if(!result) {
                failed = true;
                last   = result.error();
            }
            return result.has_value();
        }
    };

    // The surroundings of the RTT reader, which asks for a look at the core behind what it read (pumpLooked()): a core in
    // reset answers with zeros (uc_log/host_rtt/Rings.hpp, ResetWitness).
    struct PumpEnvironment : MemoryEnvironment {
        Service&     service;
        std::uint8_t core{};

        [[KVASIR_HOT_FUNC]] static constexpr uc_log::host_rtt::Access resetLook(std::span<std::byte,
                                                                                          4> out) {
            return uc_log::host_rtt::Access{.address = Kvasir::Swd::Scs::dhcsr,
                                            .out     = out,
                                            .value   = 0};
        }

        [[KVASIR_HOT_FUNC]] bool resetSince(std::span<std::byte const> value) {
            return service.pumpLooked(core, value);
        }
    };

    [[KVASIR_HOT_FUNC]] PumpEnvironment pumpEnvironment(std::uint8_t core,
                                                        Lists*       lists) {
        return PumpEnvironment{
          MemoryEnvironment{memory_[core], platform_, false, {}, lists},
          *this,
          core
        };
    }

    // Every ring read up to its write offset, as far as the stream has room and for at most drainPasses passes.
    // True: the last pass read every ring up to the write offset it saw - what was told ends with a whole record.
    bool drainRings() {
        if(!pump_.running()) { return true; }
        if(flasher_.busy()) { return false; }   // the target is a flashing's
        auto environment = pumpEnvironment(pump_.opening().core, listsFor(lists_, platform_.now()));
        for(unsigned pass = 0; pass != drainPasses && pump_.running() && pump_.hasRoom(); ++pass) {
            static_cast<void>(pump_.pass(environment, Pump::Cap::none, platform_.now()));
            if(!pump_.running() || pump_.caughtUp()) { return true; }
        }
        return false;
    }

    // What is kept of a place in the stream ring beside the ring's own cursors.
    struct Place {
        bool used{};
        std::uint64_t
          token{};   // what its client names to come back to it; 0: it did not ask for every byte
        bool      away{};   // its client closed RTT, or is gone: it may come back
        ProbeTime awaySince{};
        ProbeTime awayAtReadTime{};   // readTime() then
        // its connection is gone: what that was handed and the client does not have is handed out again
        bool again{};
        // its connection went while it had RTT open: the pump reads on into it while it is away
        bool reading{};
        // it was read for while away (also once that reading ended): what it holds is the probe's own buffering - a
        // client that is there and held back by it comes first, and the pump's session is kept for it
        bool readFor{};
        // its client closed RTT to answer a reset the firmware announced (RttClose::resetPause): when the pause it
        // keeps then ends
        std::optional<ProbeTime> resetPauseEnds{};
        // its connection went after such a close (a printer's new connection for the next session, or a kill): read
        // for from then on (the pause's end) unless it is back on its place before
        std::optional<ProbeTime> readAfter{};
        // ... and from then on (resetReturnGrace later; so too behind a pause a client was turned away for,
        // listenLater()) also listened for: the block armed, its resets answered - until
        // then a client that comes back finds them its own
        std::optional<ProbeTime> listenAfter{};
        // its client closed it for good (RttClose::place), or stood still for too long (cutStalled()): it is kept only for
        // that client to take at once (what the probe read behind a reset's pause) - not against a client reading now,
        // whom it never holds back
        bool closed{};
        // when its client opened RTT; while the pump waits for room, when it last acknowledged something or had
        // everything (stalled())
        ProbeTime tookAt{};
    };

    // The client, or its stream channel, is gone. One that asked for every byte keeps its place (RttOpen with the
    // token comes back to it); for any other nothing the pump read can reach it any more.
    constexpr void dropRtt(Session& s) {
        if(s.ring) {
            auto& place = places_[*s.ring];
            if(place.token != 0) {
                // (also for a place it had closed: its time away counts from the connection's end)
                place.away           = true;
                place.awaySince      = platform_.now();
                place.awayAtReadTime = readTime(place.awaySince);
                place.again          = true;
                // with RTT open: it did not say it goes (a printer killed, a network cut), the pump reads on for it;
                // one that closed RTT first asked the probe to leave the target alone - for good (its stop, a
                // flashing), or for the pause of a reset the firmware announced: then it is read for from the pause's
                // end and listened for after the grace, where it is not back by then (readAfterPause)
                place.reading = s.rtt;
                place.readFor = s.rtt;
                if(!s.rtt && place.resetPauseEnds) {
                    place.readAfter   = *place.resetPauseEnds;
                    place.listenAfter = *place.resetPauseEnds + resetReturnGrace;
                }
            } else {
                forget(*s.ring);
            }
        }
        s.ring.reset();
        setReads(s, false);
        stopUnread();
    }

    // A client that closed RTT for an announced reset, whose connection went and that is not back on its place by
    // its readAfter (the pause's end): read for from now as one whose connection went with RTT open. The pump's
    // session, stopped at its close, is taken as ended by the boot - restartForAway() begins the next one on the same
    // opening (nobody touched the target in the pause). Not back by its listenAfter either (the grace): the probe
    // listens for it - the new boot's block armed now, its resets answered.
    [[KVASIR_HOT_FUNC]] void readAfterPause() {
        std::optional<ProbeTime> now{};
        bool                     listensNow{};
        for(auto& place : places_) {
            if(!place.used || !place.away || (!place.readAfter && !place.listenAfter)) { continue; }
            if(!now) { now = platform_.now(); }
            if(place.readAfter && *now >= *place.readAfter) {
                place.readAfter.reset();
                place.reading = true;
                place.readFor = true;
                pump_.stoppedForReset();
            }
            if(!place.readAfter && place.listenAfter && *now >= *place.listenAfter) {
                place.listenAfter.reset();
                listensNow = listensNow || place.reading;
            }
        }
        // a session that runs already (begun in the grace) has its block armed now; one that does not yet, at its
        // beginning (restartForAway)
        if(listensNow && pump_.running() && attached_ && !clientsRead() && !flasher_.busy()) {
            own();
            armAnnounced();
        }
    }

    // A client that is here was turned away for the pause of a reset the probe answered: it asks again, and is to find
    // the target free then. A firmware that asks for its next reset as soon as somebody listens (test_examples 80's
    // tour) had the probe's answer first and the client turned away once more, for as long as that went on. So the
    // probe reads the boot behind the pause for the clients away as ever, but listens for them only after turnedAwayGrace.
    void listenLater() {
        if(!stayOffUntil_) { return; }
        ProbeTime const after = *stayOffUntil_ + turnedAwayGrace;
        for(auto& place : places_) {
            if(place.used && place.reading) { place.listenAfter = after; }
        }
    }

    // Whether the probe listens for a reset announced in place of a client away: one is read for whose grace to come
    // back is over (or that never closed for a reset: its connection went with RTT open).
    [[nodiscard,
      KVASIR_HOT_FUNC]] constexpr bool
    listens() const {
        return std::ranges::any_of(places_, [](Place const& p) {
            return p.used && p.reading && !p.listenAfter;
        });
    }

    // The client of the kept place `ring`, alive on another connection, closed it for good (RttClose::place): nothing
    // is read for it in its stead any more - not after a reset's pause, nor on (what was read for it stays its: the
    // pump's session is kept, readFor). Where nobody else is read for or reads, the block the probe armed is disarmed.
    void closedForGood(std::uint8_t ring) {
        auto& place  = places_[ring];
        place.closed = true;
        place.resetPauseEnds.reset();
        place.readAfter.reset();
        place.listenAfter.reset();
        if(!std::exchange(place.reading, false)) { return; }
        if(!clientsRead() && !readsForAway() && !flasher_.busy()) { disarmAnnounced(); }
        awayEnded();
    }

    // The place is nobody's any more, and what it held is free.
    constexpr void forget(std::uint8_t ring) {
        pump_.stream().unsubscribe(ring);
        places_[ring] = Place{};
        for(auto& s : sessions_) {
            if(s.used && s.ring == ring) { s.ring.reset(); }
        }
    }

    // A place whose subscriber is gone from the ring (it ended and has its last block) leaves its session.
    [[KVASIR_HOT_FUNC]] constexpr void settle() {
        for(auto& s : sessions_) {
            if(s.used && s.ring && !pump_.stream().subscribed(*s.ring)) {
                places_[*s.ring] = Place{};
                s.ring.reset();
            }
        }
    }

    // What is kept for clients that are away: dropped, counted, after resumeLimit - and as soon as the pump has no
    // room to read for the clients that are there: after resumeGrace, after reconnectGrace for a place the probe reads
    // for (its connection went with RTT open; the stream ring is full of the probe's own buffering for it soon: it had
    // its share, the loss is counted), or at once for one its client closed for good (a printer that flashed opens a new
    // place: its old one held the boot behind the flash back for resumeGrace, ~2 s of a fast log lost on the target) and
    // for one that was let go because it stood still (it had its time: stalledLimit). Only a place that holds the
    // room, one after the other until there is room again: giving up any other makes none, and one that holds nothing
    // back costs nobody anything.
    [[KVASIR_HOT_FUNC]] void expire() {
        if(std::ranges::none_of(places_, [](Place const& p) { return p.used && p.away; })) {
            return;
        }
        bool const listened = !clientsRead() && readsForAway();
        auto const now      = platform_.now();
        bool       dropped{};
        for(std::size_t i = 0; i != places_.size(); ++i) {
            auto const& place = places_[i];
            if(place.used && place.away && now - place.awaySince >= resumeLimit) {
                giveUp(i);
                dropped = true;
            }
        }
        while(pump_.running() && clientsRead() && !pump_.hasRoom()) {
            auto const i = holdsTheRoomAway([&](Place const& p) {
                return p.closed
                    || (p.readFor ? readTime(now) - p.awayAtReadTime >= reconnectGrace
                                  : now - p.awaySince >= resumeGrace);
            });
            if(!i) { break; }
            giveUp(*i);
            dropped = true;
        }
        if(!dropped) { return; }
        // the probe listened for a reset announced in place of the client that is gone for good: not any more
        if(listened && !readsForAway()) { disarmAnnounced(); }
        awayEnded();
    }

    // The place kept for a client away that holds the stream ring's room (StreamRing::holdsTheRoom), if it `may` go.
    template<typename May>
    [[nodiscard]] constexpr std::optional<std::size_t> holdsTheRoomAway(May may) {
        for(std::size_t i = 0; i != places_.size(); ++i) {
            auto const& place = places_[i];
            if(place.used && place.away && pump_.stream().holdsTheRoom(i) && may(place)) {
                return i;
            }
        }
        return std::nullopt;
    }

    // What is kept there is lost, and counted.
    constexpr void giveUp(std::size_t place) {
        orphaned_ += pump_.stream().owed(place);
        forget(static_cast<std::uint8_t>(place));
    }

    // The pump waits for room: with another client reading, those that take nothing for too long are let go. True:
    // some were.
    [[gnu::noinline]] bool whileHeldBack() {
        auto const now = platform_.now();
        if(!held_) { held_ = now; }
        for(auto const& s : sessions_) {
            // (one that has everything is owed nothing yet: its time begins with the next block)
            if(s.used && s.ring && pump_.stream().owed(*s.ring) == 0) {
                places_[*s.ring].tookAt = now;
            }
        }
        if(now - *held_ < stalledLimit) { return false; }
        bool const othersRead = std::ranges::any_of(sessions_, [&](Session const& s) {
            return s.used && s.rtt && s.ring && !stalled(s, now);
        });
        return othersRead && cutStalled();
    }

    // Whether the client of `s`, which is there and asked for every byte, has taken nothing of what the stream ring
    // holds for it for stalledLimit, the pump waiting for room all the while.
    [[nodiscard]] bool stalled(Session const& s,
                               ProbeTime      now) {
        if(!held_ || !s.used || !s.rtt || !s.ring) { return false; }
        auto const& place = places_[*s.ring];
        return place.token != 0 && pump_.stream().owed(*s.ring) != 0
            && now - std::max(*held_, place.tookAt) >= stalledLimit;
    }

    // Those clients: each is from now on one that went away, whose place holds nobody back, and its stream channel is
    // ended - so that it finds out when it goes on, comes back as after any lost connection, and is told what went by
    // it.
    bool cutStalled() {
        auto const now = platform_.now();
        bool       any{};
        for(auto& s : sessions_) {
            if(!stalled(s, now) || !s.ring) { continue; }
            auto& place = places_[*s.ring];
            dropRtt(s);
            place.closed = true;
            s.cut        = true;
            streamsCut_  = true;
            ++stalledClients_;
            any = true;
        }
        return any;
    }

    // A client that has no place yet wants to read, and the stream has no room for the beginning of its session: what
    // is kept for clients away goes, one place after the other until there is room - each once its client was away for
    // resumeGrace, or closed for good. expire() does not see this client, it reads nothing yet: without this it was
    // refused until resumeLimit had passed, minutes without a line of log, where a printer had been killed under a
    // flood and the next one had another log directory. (One that is there and stands still: cutStalled.)
    void makeRoomToTell() {
        auto const now      = platform_.now();
        bool const listened = !clientsRead() && readsForAway();
        while(!pump_.hasRoomToTell()) {
            auto const i = holdsTheRoomAway(
              [&](Place const& p) { return p.closed || now - p.awaySince >= resumeGrace; });
            if(!i) { break; }
            giveUp(*i);
        }
        if(listened && !readsForAway()) { disarmAnnounced(); }
        stopUnread();
    }

    // Whether a client that is there has RTT open.
    [[nodiscard,
      KVASIR_HOT_FUNC]] constexpr bool
    clientsRead() const {
        return std::ranges::any_of(sessions_, [](Session const& s) { return s.used && s.rtt; });
    }

    // The client has RTT open from now on, or no more.
    constexpr void setReads(Session& s,
                            bool     reads) {
        auto const now = platform_.now();
        readTime_      = readTime(now);
        readTimeAt_    = now;
        s.rtt          = reads;
    }

    // For how long some client that is there had RTT open, all in all: a client's time away that somebody could be held
    // back in (reconnectGrace). A sum, not a time since the last one began: a client that opens RTT again and again - a
    // target that resets in a loop - would put the end off each time.
    [[nodiscard,
      KVASIR_HOT_FUNC]] constexpr ProbeTime
    readTime(ProbeTime now) const {
        return clientsRead() ? readTime_ + (now - readTimeAt_) : readTime_;
    }

    // Whether the pump reads for a client that is away.
    [[nodiscard,
      KVASIR_HOT_FUNC]] constexpr bool
    readsForAway() const {
        return std::ranges::any_of(places_, [](Place const& p) { return p.used && p.reading; });
    }

    // Nobody is read for any more who is away, or fewer are: the pump stops and the target is let go where nobody
    // else holds them.
    void awayEnded() {
        stopUnread();
        releaseIfUnused();
    }

    // Nothing is read for the clients away any more (their places stay, for them to come back to): where nobody that
    // is there listens, the announced-reset block the probe listened at is disarmed - a later reset of the firmware
    // must not wait for an answer that does not come -, and the target is let go where nobody else holds it.
    void endAwayReading() {
        for(auto& place : places_) { place.reading = false; }
        if(!clientsRead()) { disarmAnnounced(); }
        awayEnded();
    }

    // The stream ring is full of what is kept for clients that are away, and nobody is there: reading on cannot put
    // anything anywhere. The reading ends (the rest waits in the target's ring, and what does not fit there the target
    // counts); the places stay, for their clients to come back to - and so does the pump's session (without passes, the
    // target let go): the client that is back goes on in it once it took what is kept, nothing begins anew.
    [[KVASIR_HOT_FUNC]] void endAwayReadingWhenFull() {
        if(!pump_.running() || pump_.hasRoom() || clientsRead() || !readsForAway()) { return; }
        endAwayReading();
    }

    // The pump's session ended by a boot (pumpStep asks) and a client away is read for: nobody may come to open the
    // next session, so the probe opens it itself, on the same block, once the boot has set it up (a client that is
    // there finds it running when it opens again, as it finds one another client began) - not in the pause of a reset
    // it answered, and for awayRestartFor at most. True: it began.
    bool restartForAway() {
        if(!readsForAway() || flasher_.busy() || !pump_.hasRoomToTell()) { return false; }
        auto const now = platform_.now();
        if(stayingOff()) { return false; }
        if(!awayRestartSince_) { awayRestartSince_ = now; }
        if(now - *awayRestartSince_ >= awayRestartFor) {
            // the boot did not set the block up again: the clients away are not read for any more
            awayRestartSince_.reset();
            endAwayReading();
            return false;
        }
        if(nextAwayRestart_ && now < *nextAwayRestart_) { return false; }
        // a reset answered let the target go: brought up again first
        if(!attached_ && !bringUp()) {
            nextAwayRestart_ = platform_.now() + awayRestartEvery;
            return false;
        }
        own();
        auto const opening     = pump_.opening();
        auto       environment = pumpEnvironment(opening.core, nullptr);
        if(!pump_.start(environment, opening, now)) {
            // from the look's end: a look at a block whose epoch is odd waits in it
            nextAwayRestart_ = platform_.now() + awayRestartEvery;
            return false;
        }
        nextAwayRestart_.reset();
        awayRestartSince_.reset();
        // the old session's wait is not the new boot's: its first lines (boot report, start-up) are read at once
        awayPace_.reset();
        // a boot behind a Cold reset has halting debug off: on again before the block is armed (the firmware asks
        // C_DEBUGEN before it announces a reset)
        debugDue_ = true;
        keepDebug();
        // the new boot's block is armed by nobody: the probe listens in place of the client away (not in the grace a
        // client that closed for the reset has to come back: it arms it itself)
        if(!clientsRead() && listens()) { armAnnounced(); }
        return true;
    }

    // ---- a reset the firmware announces while the probe reads for clients away (uc_log host_rtt/AnnouncedReset.hpp)
    // Whether the probe stays off the target for a reset it answered.
    [[nodiscard,
      KVASIR_HOT_FUNC]] bool
    stayingOff() {
        if(stayOffUntil_ && platform_.now() >= *stayOffUntil_) { stayOffUntil_.reset(); }
        return stayOffUntil_.has_value();
    }

    // The block as the target holds it; nullopt: the image has none, or it cannot be read.
    std::optional<AnnouncedBlock> announcedBlock() {
        if(announced_ == 0) { return std::nullopt; }
        std::array<std::byte, AnnouncedReset::blockSize> raw{};
        if(!readMemory(pump_.opening().core, announced_, std::span{raw})) { return std::nullopt; }
        return AnnouncedReset::decode(raw);
    }

    // `value` into the block's word at `offset`, where the block is there. False: it is not, or the write failed.
    bool writeAnnounced(std::uint32_t offset,
                        std::uint32_t value) {
        auto const block = announcedBlock();
        return block && block->valid()
            && memory_[pump_.opening().core].write32(announced_ + offset, value).has_value();
    }

    void armAnnounced() {
        static_cast<void>(writeAnnounced(AnnouncedReset::armedOffset, AnnouncedReset::hostArmed));
    }

    void disarmAnnounced() {
        if(!attached_) { return; }
        own();
        static_cast<void>(writeAnnounced(AnnouncedReset::armedOffset, 0));
    }

    // A look at the block, every announcedLookEvery; a reset asked for is answered as the printer answers it: the
    // rings read up to their write offsets, the control block's id cleared (a reboot that keeps RAM must not show the
    // next session the old block), the ack as the last access - then the session ends as by a boot, and the target
    // is let go for the pause the firmware asked (at least the printer's). True: it answered one.
    bool answerAnnouncedReset() {
        if(announced_ == 0) { return false; }
        auto const now = platform_.now();
        if(nextAnnouncedLook_ && now < *nextAnnouncedLook_) { return false; }
        nextAnnouncedLook_ = now + announcedLookEvery;
        auto const asked   = announcedBlock();
        if(!asked || !asked->pending()) { return false; }
        static_cast<void>(drainRings());
        // a reset that came before the answer: the passes see its boot
        auto const still = announcedBlock();
        if(!pump_.running() || !still || !still->pending() || still->request != asked->request) {
            return true;
        }
        auto& memory = memory_[pump_.opening().core];
        static_cast<void>(memory.write32(pump_.opening().block, 0));
        static_cast<void>(memory.write32(announced_ + AnnouncedReset::ackOffset, asked->request));
        pump_.endForReset(platform_.now());
        stayOffUntil_ = platform_.now() + std::chrono::duration_cast<ProbeTime>(asked->pause());
        releaseIfUnused();
        return true;
    }

    // A free place in the stream ring; with none free, the one whose client has been away the longest (what was
    // kept for it is dropped, counted). nullopt: every place is a client's that is there.
    constexpr std::optional<std::uint8_t> freePlace() {
        std::optional<std::uint8_t> longest{};
        for(std::size_t i = 0; i != places_.size(); ++i) {
            auto const& place = places_[i];
            if(!place.used) { return static_cast<std::uint8_t>(i); }
            if(place.away && (!longest || place.awaySince < places_[*longest].awaySince)) {
                longest = static_cast<std::uint8_t>(i);
            }
        }
        if(longest) { giveUp(*longest); }
        return longest;
    }

    // The place kept for the client that names `token`.
    [[nodiscard]] constexpr std::optional<std::uint8_t> keptFor(std::uint64_t token) const {
        for(std::size_t i = 0; i != places_.size(); ++i) {
            auto const& place = places_[i];
            if(place.used && place.away && token != 0 && place.token == token) {
                return static_cast<std::uint8_t>(i);
            }
        }
        return std::nullopt;
    }

    // never 0, and not a token of an earlier run of the probe
    constexpr std::uint64_t freshToken() {
        ++tokens_;
        if(tokens_ == 0) { ++tokens_; }
        return (std::uint64_t{platform_.nonce()} << 32U) | tokens_;
    }

    // The pump reads for the clients that are there, and for those away it reads on for: with none, the rings are
    // the target's. Its session is kept for a client away whose reading the full stream ring ended (no passes): back,
    // it goes on in it.
    constexpr void stopUnread() {
        if(!clientsRead() && !readsForAway() && !heldForAway()) { pump_.stop(); }
    }

    // Whether a client away was read for: what is kept for it is the pump's session's.
    [[nodiscard]] constexpr bool heldForAway() const {
        return std::ranges::any_of(places_,
                                   [](Place const& p) { return p.used && p.away && p.readFor; });
    }

    // The probe itself ended the boot the pump's session reads (a client's Reset, a flashing). A session nobody reads
    // - kept for a client away whose place was closed for good, or whose reading the full stream ring ended - ends
    // here as by a boot, told to the places that are kept: it has no passes that would meet the boot. Left running,
    // the client that came back joined the old boot's session, its first pass met the boot and ended it, and nothing
    // read the new boot until a session more - a boot that resets again meanwhile was never read. A session that is
    // read goes on: its passes meet the boot, and the next one begins as behind any.
    constexpr void endUnreadSession() {
        if(!pump_.running() || clientsRead() || readsForAway()) { return; }
        pump_.endForReset(platform_.now());
    }

    Outcome on(Session&          s,
               W::RttOpen const& open,
               W::Answer&        answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        // ring bytes go out on the stream channel: without one they would stand in the ring and hold the pump
        if(!s.stream) { return refuse(Failure::badRequest); }
        settle();
        typename Pump::Opening const opening{.block   = open.block,
                                             .buffers = open.buffers,
                                             .epoch   = open.epoch,
                                             .core    = s.core};
        // a pump that reads for clients away only gives way to the one that is here and opens another block (its
        // image changed): the next session is begun on that block - once it is there, the one that runs goes on until
        // then -, and the places kept are told its beginning
        bool const switches = pump_.running() && pump_.opening() != opening;
        if(switches && clientsRead()) { static_cast<void>(cutStalled()); }
        if(switches && clientsRead()) { return refuse(Failure::busy); }
        // the target reset itself after a reset it announced, answered: the probe stays off it
        if(!pump_.running() && stayingOff()) {
            listenLater();
            return refuse(Failure::busy);
        }
        // Where in the stream it reads: where it is (asked again), the place kept for it, or a new one.
        std::optional<std::uint8_t> kept{};
        std::optional<std::uint8_t> fresh{};
        std::optional<std::uint64_t>
          has{};   // the last block the client says it has, where it names its place
        if(!s.rtt) {
            if(open.resume) {
                kept = keptFor(open.resume->token);
                has  = open.resume->last;
            }
            if(!kept) {
                if(s.ring) {
                    forget(*s.ring);
                }   // what was left of a place it closed and does not name
                fresh = freePlace();
                if(!fresh) { return refuse(Failure::busy); }
            }
        }
        if(kept) {
            // what the client has frees its place first: room for what is told below, where the place it comes back to
            // was all that held the stream ring and nobody else can acknowledge it
            auto& stream = pump_.stream();
            if(has) { static_cast<void>(stream.acknowledge(*kept, *has)); }
            if(std::exchange(places_[*kept].again, false)) { stream.rewind(*kept); }
        }
        if(!kept && (!pump_.running() || switches) && !pump_.hasRoomToTell()) { makeRoomToTell(); }
        bool const begins = !pump_.running() || switches;
        if(begins) {
            // A session's beginning is told in the stream, to the places that are kept too: not without room for it -
            // except for the client that comes back to its place. It is the one that makes the room, by taking what
            // the place holds, and it takes that only with RTT open: refused, it asked again for as long as the
            // place was kept (minutes without a line of log). Its session begins now and the beginning is told once
            // there is room, in front of the session's first block (RttPump::tellSession).
            if(!kept && !pump_.hasRoomToTell()) { return refuse(Failure::busy); }
            auto environment = pumpEnvironment(s.core, nullptr);
            pumpSawHalted_   = false;
            if(!pump_.start(environment, opening, platform_.now())) {
                return environment.failed ? refuse(environment.last) : refuse(Failure::noRttBlock);
            }
        }
        std::optional<typename Pump::JoinPoint> joins{};   // where a new place begins
        announced_ = open.announced;
        if(kept) {
            auto& place = places_[*kept];
            pump_.stream().unpause(*kept);
            place.away    = false;
            place.reading = false;
            place.readFor = false;
            place.closed  = false;
            place.readAfter.reset();
            place.listenAfter.reset();
            if(s.ring && *s.ring != *kept) { forget(*s.ring); }
            place.tookAt = platform_.now();
            s.ring       = kept;
            setReads(s, true);
        } else if(fresh) {
            if(!begins) { settleReset(); }
            joins = joinPoint(begins);
            if(!pump_.running()) {
                // the drain met the session's end (a boot): this client begins the next one, at its beginning
                if(!pump_.hasRoomToTell()) { return refuse(Failure::busy); }
                auto environment = pumpEnvironment(s.core, nullptr);
                pumpSawHalted_   = false;
                if(!pump_.start(environment, opening, platform_.now())) {
                    return environment.failed ? refuse(environment.last)
                                              : refuse(Failure::noRttBlock);
                }
                joins = pump_.joinPoint();
            }
            // A client behind its own reset or flashing (RttOpen::fromBeginning): the session from its beginning, as far
            // as the stream holds it. Passes for another client - one that reads the other image's log, one away that
            // is read for - can have read the boot's first records before this client is back; joined behind them,
            // a printer lost its boot's first lines (2026-12-12, two printers on one probe; one killed earlier).
            if(open.fromBeginning) {
                if(auto const beginning = pump_.beginning()) { joins = beginning; }
            }
            if(joins) {
                pump_.stream().subscribeAt(*fresh, open.lossless, joins->position);
            } else {
                pump_.stream().subscribe(*fresh, open.lossless);
            }
            places_[*fresh] = Place{.used           = true,
                                    .token          = open.lossless ? freshToken() : 0U,
                                    .away           = false,
                                    .awaySince      = {},
                                    .awayAtReadTime = {},
                                    .again          = false,
                                    .tookAt         = platform_.now()};
            s.ring          = fresh;
            setReads(s, true);
        }
        auto& opened = reply<W::RttOpened>(answer);
        pump_.describe(opened);
        opened.token   = s.ring ? places_[*s.ring].token : 0U;
        opened.resumed = !fresh;
        opened.start   = !fresh ? PlaceStart::kept
                       : !joins ? PlaceStart::behind
                                : (joins->whole ? PlaceStart::record : PlaceStart::readBefore);
        if(joins) {
            for(std::size_t i = 0; i != opened.told.size(); ++i) {
                opened.told[i] = joins->told[i];
            }
        }
        return {};
    }

    // A reset was seen and no pass behind it has said yet whether the session is over (a pass believes nothing of the
    // target for a moment then, Rings::resetQuiet): passes until one does, for a while. A client that joined without
    // would have the log of the boot before from its beginning (RttOpen::fromBeginning) - a printer behind its own
    // flashing, whose log has those lines.
    static constexpr std::chrono::milliseconds resetSettles{10};

    void settleReset() {
        if(flasher_.busy()) { return; }
        auto       environment = pumpEnvironment(pump_.opening().core, nullptr);
        auto const until       = platform_.now() + resetSettles;
        while(pump_.running() && pump_.hasRoom()
              && (pump_.hidden() || pumpMissed_[pump_.opening().core]) && platform_.now() < until)
        {
            static_cast<void>(pump_.pass(environment, Pump::Cap::none, platform_.now()));
            if(pump_.hidden()) { environment.wait(std::chrono::milliseconds{1}); }
        }
    }

    // Where a new place begins: at the last point every ring stood at a record boundary (RttPump::joinPoint). The
    // client that begins the session begins at its beginning, whatever stood there - the bytes in front of it are
    // nobody's. One that joins a running session where no such point is held (or only a beginning inside a record)
    // has the rings read up to their write offsets first, as far as the stream has room, and begins behind that;
    // where even that does not catch up, at the stream's head - which can be inside a record (PlaceStart::behind).
    // nullopt: at the head, or the drain met the session's end (the pump does not run any more).
    std::optional<typename Pump::JoinPoint> joinPoint(bool begins) {
        auto held = pump_.joinPoint();
        if(begins || (held && held->whole) || !pump_.hasRoom()) { return held; }
        static_cast<void>(drainRings());
        if(!pump_.running()) { return std::nullopt; }
        if(auto const caught = pump_.joinPoint(); caught && caught->whole) { return caught; }
        return held;
    }

    Outcome on(Session&           s,
               W::RttWrite const& write,
               W::Answer&         answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        if(!pump_.running()) { return refuse(Failure::badRequest); }
        auto       environment = pumpEnvironment(pump_.opening().core, nullptr);
        auto const taken
          = pump_.write(environment, write.ring, std::span<std::byte const>{write.data});
        if(!taken) { return refuse(environment.last); }
        reply<W::RttWritten>(answer).taken = static_cast<std::uint16_t>(*taken);
        return {};
    }

    Outcome on(Session& s,
               W::RttDrain const&,
               W::Answer& answer) {
        if(!s.attached) { return refuse(Failure::notAttached); }
        if(!pump_.running()) { return refuse(Failure::badRequest); }
        // Room for the mark is all a drain needs: with none for a pass it reads nothing and says "not all"
        // (drainRings). The stream is full whenever the target logs faster than the client's link carries, and what
        // makes room is the client's log file having the lines (StreamAck) - not its asking again: refused there,
        // a printer's drain under a flood ended its session as a failure.
        if(!pump_.hasRoomToTell()) { return refuse(Failure::busy); }
        bool const complete = drainRings();
        // behind everything the drain read, whether the session outlived it or not
        auto const mark = ++marks_;
        pump_.tell(W::RttEvent{.what = RttChange::mark, .ring = 0, .bytes = mark}, platform_.now());
        auto& drained    = reply<W::RttDrained>(answer);
        drained.mark     = mark;
        drained.complete = complete;
        return {};
    }

    Outcome on(Session&           s,
               W::RttClose const& close,
               W::Answer&         answer) {
        if(!s.rtt && close.place != 0) {
            // the place its client had on an earlier connection, closed for good from this one (nothing of the target)
            if(auto const kept = keptFor(close.place)) { closedForGood(*kept); }
            reply<W::RttClosed>(answer).mark = 0;
            return {};
        }
        if(!s.rtt || !s.ring) {
            reply<W::RttClosed>(answer).mark = 0;
            return {};
        }
        if(!pump_.hasRoomToTell()) { return refuse(Failure::busy); }
        // what the rings hold is read first, as far as the stream has room: the client's log then ends with a whole
        // record, and its next session begins with one
        static_cast<void>(drainRings());
        // the last block of the pump this client is handed: what was read until here is in front of it
        auto const mark = ++marks_;
        auto const now  = platform_.now();
        pump_.tell(W::RttEvent{.what = RttChange::mark, .ring = 0, .bytes = mark}, now);
        auto& place = places_[*s.ring];
        if(place.token != 0) {
            // it asked for every byte: its place is kept, and what other clients have the pump read stands there
            // when it comes back
            pump_.stream().pause(*s.ring);
            place.away           = true;
            place.awaySince      = now;
            place.awayAtReadTime = readTime(now);
            // closed to answer a reset the firmware announced: back after the pause it keeps (dropRtt, readAfterPause)
            place.resetPauseEnds
              = close.resetPause.count() == 0
                ? std::nullopt
                : std::optional{
                    now
                    + std::chrono::duration_cast<ProbeTime>(
                      std::min<std::chrono::milliseconds>(close.resetPause,
                                                          AnnouncedReset::printerPauseMax))};
            if(place.resetPauseEnds
               && (!resetPauseUntil_ || *resetPauseUntil_ < *place.resetPauseEnds))
            {
                resetPauseUntil_ = place.resetPauseEnds;
            }
        } else {
            pump_.stream().end(*s.ring);
        }
        setReads(s, false);
        settle();
        stopUnread();
        reply<W::RttClosed>(answer).mark = mark;
        return {};
    }

    // ---- the raw layer
    Outcome on(Session&,
               W::Transfer const& transfer,
               W::Answer&         answer) {
        namespace Swd = Kvasir::Swd;
        std::array<Swd::Transfer, Limit::rawOps> transfers{};
        std::array<Swd::Answer, Limit::rawOps>   answers{};
        auto const                               n = transfer.ops.size();
        for(std::size_t i = 0; i != n; ++i) {
            auto const& op = transfer.ops[i];
            if((op.address & ~std::uint8_t{0xC}) != 0) {
                return refuse(Failure::badRequest, static_cast<std::uint8_t>(i));
            }
            transfers[i] = Swd::Transfer{
              .request = Swd::request(op.accessPort ? Swd::Port::access : Swd::Port::debug,
                                      op.read,
                                      op.address),
              .data    = op.data};
        }
        // what these do to SELECT, TAR and CSW is not known afterwards
        auto& phy = dap_.raw();
        forget();
        if(auto const r = phy.transfer(std::span{transfers}.first(n), std::span{answers}.first(n));
           !r)
        {
            return refuse(Failure::probe);
        }
        auto& transferred = reply<W::Transferred>(answer);
        for(std::size_t i = 0; i != n; ++i) {
            transferred.answers.push_back(RawAnswer{.ack      = answers[i].ack,
                                                    .parityOk = answers[i].parityOk,
                                                    .data     = answers[i].data});
        }
        return {};
    }

    Outcome on(Session&,
               W::Sequence const& sequence,
               W::Answer&         answer) {
        if(sequence.bits > sequence.words.size() * 32U) { return refuse(Failure::badRequest); }
        auto& phy = dap_.raw();
        forget();
        if(auto const r = phy.drive(std::span{sequence.words}, sequence.bits); !r) {
            return refuse(Failure::probe);
        }
        reply<W::Done>(answer);
        return {};
    }

    Pf&                                        platform_;
    Dap                                        dap_;
    std::array<Memory, 2>                      memory_;
    std::array<Cpu, 2>                         cpu_;
    std::array<Session, Limit::sessions>       sessions_{};
    Kvasir::StaticVector<Event, eventCapacity> events_{};
    Counters                                   counters_{};
    std::uint32_t                              eventsLost_{};
    std::uint32_t                              dpidr_{};
    std::optional<DebugKey>                    key_{};
    std::uint16_t                              nextId_{1};
    bool                                       attached_{};
    bool                                       linkUp_{true};
    bool                                       pumpSawHalted_{};
    Lists                                      lists_{};   // the pump's
    std::uint32_t                              resetsSeen_{};
    // by core: a look showed it in a reset, and the pump has not been told yet (pumpLooked())
    std::array<bool, Limit::cores> pumpMissed_{};
    Lists                          clientLists_{};   // the clients' reads (readListed)
    ClockBack                      clock_{};
    std::uint32_t                  marks_{};
    std::uint32_t                  tokens_{};
    std::uint64_t                  orphaned_{};
    std::optional<ProbeTime>       held_{};   // since when the pump waits for room (whileHeldBack)
    std::uint32_t                  stalledClients_{};
    bool                           streamsCut_{};
    std::array<Place, subscriptions> places_{};
    ProbeTime                        readTime_{};   // readTime() up to readTimeAt_
    ProbeTime                        readTimeAt_{};
    // when restartForAway() looks again for the block a boot set up, and when it looked first
    std::optional<ProbeTime> nextAwayRestart_{};
    std::optional<ProbeTime> awayRestartSince_{};
    // the image's announced-reset block (RttOpen::announced, 0: none), when the probe looks at it next while it
    // listens there, and until when it stays off the target for a reset it answered
    std::uint32_t            announced_{};
    std::optional<ProbeTime> nextAnnouncedLook_{};
    std::optional<ProbeTime> stayOffUntil_{};

    // the target is left to a guest that made a rescue reset until then (guestKeepsChip)
    std::optional<ProbeTime> keptUntil_{};
    std::optional<ProbeTime> guestWroteAt_{};   // guestWorks()
    Pump                     pump_{};
    // how often the pump reads while only clients away are read for (AwayPace.hpp)
    AwayPace               awayPace_{};
    Profiler<profileSlots> profiler_{};
    Flash                  flasher_{cpu_[0], platform_, FlashHooks{this}, flashTuning(platform_)};
    // the name of a flashing's client that went away, for the event its end tells
    Name abandonedName_{};
    // The session whose FlashEnd{halt} or Reset{haltAtVector} left core 0 at its reset vector (startHeld).
    std::optional<std::uint16_t> heldFor_{};
    // DEMCR.TRCENA of a core is to be set before the profile's next burst of it
    std::array<bool, Limit::cores> traceDue_{};
    // halting debug: C_DEBUGEN held on a core, set again where due (a reset seen), the trace enable the probe set
    std::array<bool, Limit::cores> debugHeld_{};
    bool                           debugDue_{};
    // the first of the reads of a core's DHCSR that all showed S_RESET_ST (sawDhcsr)
    std::array<std::optional<ProbeTime>, Limit::cores> inResetSince_{};
    std::optional<ProbeTime>                           debugRetryAt_{};
    std::optional<ProbeTime>
      debugUnusedSince_{};   // the last use's end, while the bit is still held
    std::array<bool, Limit::cores> traceSet_{};
    DebugState                     debug_{};
    std::uint32_t                  turns_{};   // work() calls since the start (turns())
    // the end of the latest reset pause a client closed RTT for (RttClose::resetPause)
    std::optional<ProbeTime> resetPauseUntil_{};
    // the guest took the wire at least once since it connected
    bool             guestUsedWire_{};
    W::SettingsState settings_{};
    // what the last Attach asked for: the clock runs at the lower of it and the settings' bound
    KiloHertz                      speedCap_{};
    std::optional<W::ProbeRestart> leaving_{};
    // the guest's session, what is kept of its port, and whether it holds the pins (they are let go with the last
    // session that holds them, as attached_ is)
    std::optional<std::uint8_t> guestSlot_{};
    ProbeTime                   guestHeardAt_{};   // its last command
    // S_RESET_ST of each core the guest has not read yet (guestDhcsr)
    std::array<bool, Limit::cores> guestResetPending_{};
    GuestWire                      guest_{};
    bool                           guestPins_{};
    // a stuck target (freeStuck)
    std::uint32_t            seenGaveUp_{};
    std::optional<ProbeTime> stuckSince_{};
    ProbeTime                lastGaveUp_{};
    std::optional<ProbeTime> freeAgainAt_{};
    // a flashing's reset of the chip that is still to be made (payOwedReset): the next try, and whether a reset of
    // core 0 seen from here on is somebody else's (noteCore)
    std::optional<ProbeTime> owedAgainAt_{};
    bool                     owedWatched_{};
    bool                     reachedTarget_{};   // reachedTarget()
    // a flashing of the run before (lookForLeftBehind): to be looked for, the next look
    bool                   leftBehindDue_{};
    std::uint32_t          leftBehind_{};
    ProbeTime              leftBehindAt_{};
    std::optional<Freeing> freed_{};   // the last freeing (keepFreeing)
    std::uint32_t          stuckFrees_{};
    std::uint32_t          stuckNotFreed_{};
    // a client asked for a stuck target to be left alone (leavesStuck): when one that did was last there
    std::optional<ProbeTime> leaveWished_{};
    bool                     leftAlone_{};   // told of the stretch that goes on
    std::uint32_t            seenFaults_{};
    std::uint32_t            attachTrouble_{};
    std::uint32_t            faultTrouble_{};   // accesses refused that noteStuck counted
    std::uint32_t            secured_{};
};

}   // namespace KvasirProbe
