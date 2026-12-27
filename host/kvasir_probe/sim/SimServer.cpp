// SimServer.hpp: POSIX sockets and one poll() loop around the probe's core. The loop holds the mutex whenever it is
// inside the core, so another thread can look at the simulated target between two steps.
#include <algorithm>
#include <arpa/inet.h>
#include <array>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <kvasir/Swd/targets/Rp2350Flash.hpp>
#include <kvasir_probe/core/Probe.hpp>
#include <kvasir_probe/core/StatusPage.hpp>
#include <kvasir_probe/sim/SimPlatform.hpp>
#include <kvasir_probe/sim/SimServer.hpp>
#include <memory>
#include <mutex>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <optional>
#include <poll.h>
#include <span>
#include <string>
#include <sys/socket.h>
#include <system_error>
#include <unistd.h>
#include <utility>
#include <vector>

namespace KvasirProbe {
namespace {

    [[noreturn]] void die(char const* what) {
        auto const why = std::generic_category().message(errno);
        std::fprintf(stderr, "probe_sim: %s: %s\n", what, why.c_str());
        std::exit(1);
    }

    // `mayFail`: -1 where the port cannot be had (another program has it), instead of the program's end
    int listenOn(std::uint16_t port,
                 bool          everyAddress,
                 bool          mayFail = false) {
        int const fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if(fd < 0) { die("socket"); }
        int const on = 1;
        if(::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) != 0) {
            die("SO_REUSEADDR");
        }
        sockaddr_in address{};
        address.sin_family      = AF_INET;
        address.sin_port        = htons(port);
        address.sin_addr.s_addr = htonl(everyAddress ? INADDR_ANY : INADDR_LOOPBACK);
        sockaddr_storage storage{};
        std::memcpy(&storage, &address, sizeof(address));
        if(::bind(fd,
                  static_cast<sockaddr const*>(static_cast<void const*>(&storage)),
                  sizeof(address))
           != 0)
        {
            if(mayFail) {
                ::close(fd);
                return -1;
            }
            die("bind");
        }
        if(::listen(fd, 8) != 0) { die("listen"); }
        return fd;
    }

    std::uint16_t portOf(int fd) {
        sockaddr_storage storage{};
        socklen_t        size = sizeof(storage);
        if(::getsockname(fd, static_cast<sockaddr*>(static_cast<void*>(&storage)), &size) != 0) {
            die("getsockname");
        }
        sockaddr_in address{};
        std::memcpy(&address, &storage, sizeof(address));
        return ntohs(address.sin_port);
    }

    // A socket call that did nothing and is to be made again later (EWOULDBLOCK is EAGAIN's other name on Linux, and
    // gcc refuses a test for both).
    bool notNow(int error) { return error == EAGAIN || error == EINTR; }

    // One accepted connection of a slot: its socket, and bytes read that the core had no room for yet.
    struct Connection {
        int                    fd{-1};
        std::vector<std::byte> held{};
    };

}   // namespace

struct SimServer::Impl {
    using Core = Probe<SimPlatform>;

    // the wake pipe, the control, stream and CMSIS-DAP listeners
    static constexpr std::size_t listeners{4};

    std::mutex                          mutex{};
    SimPlatform                         platform{};
    Core                                probe{platform};
    int                                 controlListen{-1};
    int                                 streamListen{-1};
    int                                 dapListen{-1};
    bool                                anyAddress{};
    std::array<int, 2>                  wake{-1, -1};
    std::array<Connection, Core::slots> control{};
    std::array<Connection, Core::slots> stream{};
    std::atomic<bool>                   stopping{};
    bool                                loseCommitReply{};
    std::uint64_t                       streamTaken{};
    unsigned                      writeCalls{};   // erase and program calls the flash chip started
    std::function<void(unsigned)> onWriteCall{};
    std::optional<unsigned>       cutAtWriteCall{};
    bool                          cutDue{};
    std::string cutFlashFile{};   // the flash as the cut flashing left it, written here
    bool        cutPending{};     // cut, its flashing not closed yet

    // The cut's flashing closed by the probe (the client gone): the flash as it left it, into cutFlashFile - before a
    // retrying client's next flashing can write anything (that takes its FlashBegin and a FlashData first).
    void afterCut() {
        if(std::exchange(cutDue, false)) {
            dropAll();
            cutPending = true;
        }
        if(!cutPending || probe.service().flashing() || !platform.chip) { return; }
        cutPending = false;
        if(cutFlashFile.empty()) { return; }
        auto const&   flash = platform.chip->flash;
        std::ofstream out{cutFlashFile, std::ios::binary};
        if(!out) { return; }
        out << std::string(flash.begin(), flash.end());
        std::printf("the cut flashing closed: the flash written to %s\n", cutFlashFile.c_str());
        std::fflush(stdout);
    }

    // Every connection cut (dropClients, and a cut at a write call): the probe sees each of its clients gone.
    void dropAll() {
        for(std::size_t i = 0; i != Core::slots; ++i) {
            if(control[i].fd >= 0) {
                closeFd(control[i].fd);
                control[i].held.clear();
                probe.controlClosed(i);
            }
            if(stream[i].fd >= 0) {
                closeFd(stream[i].fd);
                probe.streamClosed(i);
            }
        }
    }

    Impl(std::uint16_t controlPort,
         std::uint16_t streamPort,
         bool          everyAddress,
         bool          streamBehindControl)
      : anyAddress{everyAddress} {
        if(streamBehindControl) {
            // a free pair: the port above a free one may be somebody's, then another one is tried
            for(unsigned tries = 0; tries != 64 && streamListen < 0; ++tries) {
                controlListen     = listenOn(controlPort, everyAddress);
                auto const behind = static_cast<std::uint16_t>(portOf(controlListen) + 1U);
                streamListen      = listenOn(behind, everyAddress, controlPort == 0);
                if(streamListen < 0) { closeFd(controlListen); }
            }
            if(streamListen < 0) { die("no two free ports one above the other"); }
        } else {
            controlListen = listenOn(controlPort, everyAddress);
            streamListen  = listenOn(streamPort, everyAddress);
        }
        if(::pipe2(wake.data(), O_CLOEXEC) != 0) { die("pipe"); }
    }

    ~Impl() {
        for(auto& c : control) { closeFd(c.fd); }
        for(auto& s : stream) { closeFd(s.fd); }
        closeFd(controlListen);
        closeFd(streamListen);
        closeFd(dapListen);
        closeFd(wake[0]);
        closeFd(wake[1]);
    }

    Impl(Impl const&)            = delete;
    Impl& operator=(Impl const&) = delete;

    static void closeFd(int& fd) {
        if(fd >= 0) { ::close(fd); }
        fd = -1;
    }

    template<typename Slots,
             typename Opened>
    void accept(int      listener,
                Slots&   slots,
                Opened&& opened) {
        int fd = ::accept4(listener, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
        if(fd < 0) { return; }
        int const on = 1;
        ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
        for(std::size_t i = 0; i != slots.size(); ++i) {
            if(slots[i].fd < 0) {
                if(opened(i)) {
                    slots[i].fd = fd;
                    slots[i].held.clear();
                    return;
                }
                break;
            }
        }
        closeFd(fd);   // no slot: a client too many
    }

    // What the socket has, into the core. False: the peer is gone.
    template<typename Received>
    static bool receive(Connection& connection,
                        Received&&  received) {
        if(!connection.held.empty()) {
            auto const taken = received(std::span<std::byte const>{connection.held});
            connection.held.erase(connection.held.begin(),
                                  connection.held.begin() + static_cast<std::ptrdiff_t>(taken));
            if(!connection.held.empty()) { return true; }
        }
        std::array<std::byte, 4096> buffer{};
        auto const                  n = ::recv(connection.fd, buffer.data(), buffer.size(), 0);
        if(n == 0) { return false; }
        if(n < 0) { return notNow(errno); }
        auto const bytes = std::span<std::byte const>{buffer}.first(static_cast<std::size_t>(n));
        auto const taken = received(bytes);
        connection.held.assign(bytes.begin() + static_cast<std::ptrdiff_t>(taken), bytes.end());
        return true;
    }

    // The probe starts again, as its platform asked: every connection ends (a board's network goes with it), a new core
    // on the same platform - its target runs on.
    void restartCore() {
        for(auto& c : control) {
            closeFd(c.fd);
            c.held.clear();
        }
        for(auto& s : stream) {
            closeFd(s.fd);
            s.held.clear();
        }
        platform.start();
        newCore();
    }

    // A core that reads its platform afresh (its settings), on no connection.
    void newCore() {
        std::destroy_at(&probe);
        std::construct_at(&probe, platform);
    }

    // An image that never came up: a connection is taken and ended at once, and after its trial time the image before
    // it runs (the boot ROM's own watchdog does that on a board).
    void deadStep(std::array<pollfd,
                             listeners + (2 * Core::slots)> const& fds) {
        for(std::size_t i = 1; i != listeners; ++i) {
            if((fds[i].revents & POLLIN) != 0) {
                int fd = ::accept4(fds[i].fd, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
                closeFd(fd);
            }
        }
        if(platform.now() >= std::chrono::duration_cast<ProbeTime>(platform.trialTime())) {
            platform.fallBack();
            restartCore();
        }
    }

    // What the core has pending, into the socket. False: the peer is gone.
    template<typename Sent>
    static bool send(Connection&                connection,
                     std::span<std::byte const> pending,
                     Sent&&                     sent) {
        if(pending.empty()) { return true; }
        auto const n = ::send(connection.fd, pending.data(), pending.size(), MSG_NOSIGNAL);
        if(n < 0) { return notNow(errno); }
        sent(static_cast<std::size_t>(n));
        return true;
    }

    void serveControl(std::size_t i,
                      short       events) {
        auto& connection = control[i];
        bool  alive      = true;
        if((events & (POLLIN | POLLHUP | POLLERR)) != 0 || !connection.held.empty()) {
            alive = receive(connection, [&](std::span<std::byte const> bytes) {
                return probe.controlReceived(i, bytes);
            });
        }
        auto const& leaving = probe.service().leaving();
        if(loseCommitReply && leaving && leaving->why == Restart::update) {
            // what the probe still has for its clients once it leaves for an update is lost on the way
            probe.controlSent(i, probe.controlPending(i).size());
        }
        alive = alive && send(connection, probe.controlPending(i), [&](std::size_t n) {
                    probe.controlSent(i, n);
                });
        if(!alive || probe.controlShouldClose(i)) {
            closeFd(connection.fd);
            probe.controlClosed(i);
        }
    }

    void serveStream(std::size_t i,
                     short       events) {
        auto& connection = stream[i];
        bool  alive      = true;
        if((events & (POLLIN | POLLHUP | POLLERR)) != 0 || !connection.held.empty()) {
            // what the core's stream input has no room for yet is held, as on a control channel: dropped, the
            // acknowledgements behind it would be read out of step
            alive = receive(connection, [&](std::span<std::byte const> bytes) {
                auto const taken = probe.streamReceived(i, bytes);
                streamTaken += taken;
                return taken;
            });
        }
        alive = alive && send(connection, probe.streamPending(i), [&](std::size_t n) {
                    probe.streamSent(i, n);
                });
        if(!alive || probe.streamShouldClose(i)) {
            closeFd(connection.fd);
            probe.streamClosed(i);
        }
    }

    // A debugger's connection: a control slot, the route in front of its bytes (as the board's TcpChannels put it).
    void acceptDap() {
        accept(dapListen, control, [&](std::size_t i) {
            if(!probe.controlOpened(i, true)) { return false; }
            auto const& route = Cmsis::routeBytes<Cmsis::tcpRoute>;
            return probe.controlReceived(i, route) == route.size();
        });
    }

    void run() {
        while(!stopping.load()) {
            std::array<pollfd, listeners + (2 * Core::slots)> fds{};
            bool                                              more{};
            {
                std::scoped_lock<std::mutex> const lock{mutex};
                // what the probe does unasked (its RTT pump, a profile's burst, a look of every wait that goes on),
                // a step of it between the sockets' events
                more = !platform.dead() && probe.work();
                afterCut();
                if(platform.restartDue()) {
                    restartCore();
                    more = true;
                }
                fds[0] = pollfd{.fd = wake[0], .events = POLLIN, .revents = 0};
                fds[1] = pollfd{.fd = controlListen, .events = POLLIN, .revents = 0};
                fds[2] = pollfd{.fd = streamListen, .events = POLLIN, .revents = 0};
                fds[3] = pollfd{.fd = dapListen, .events = POLLIN, .revents = 0};   // -1: ignored
                for(std::size_t i = 0; i != Core::slots; ++i) {
                    // a connection whose bytes the core could not take yet is not read further: its sender waits
                    auto const controlEvents
                      = static_cast<short>((control[i].held.empty() ? POLLIN : 0)
                                           | (probe.controlPending(i).empty() ? 0 : POLLOUT));
                    fds[listeners + i]
                      = pollfd{.fd = control[i].fd, .events = controlEvents, .revents = 0};
                    auto const streamEvents
                      = static_cast<short>((stream[i].held.empty() ? POLLIN : 0)
                                           | (probe.streamPending(i).empty() ? 0 : POLLOUT));
                    fds[listeners + Core::slots + i]
                      = pollfd{.fd = stream[i].fd, .events = streamEvents, .revents = 0};
                }
            }
            // the timeout: events another session's request left for a stream are sent without a socket event of
            // that stream, and the pump's next step waits for nobody
            if(::poll(fds.data(), fds.size(), more ? 0 : 5) < 0 && errno != EINTR) { die("poll"); }
            std::scoped_lock<std::mutex> const lock{mutex};
            if(platform.dead()) {
                deadStep(fds);
                continue;
            }
            if((fds[1].revents & POLLIN) != 0) {
                accept(controlListen, control, [&](std::size_t i) {
                    return probe.controlOpened(i);
                });
            }
            if((fds[2].revents & POLLIN) != 0) {
                accept(streamListen, stream, [&](std::size_t i) {
                    probe.streamOpened(i);
                    return true;
                });
            }
            if((fds[3].revents & POLLIN) != 0) { acceptDap(); }
            for(std::size_t i = 0; i != Core::slots; ++i) {
                if(control[i].fd >= 0) { serveControl(i, fds[listeners + i].revents); }
            }
            for(std::size_t i = 0; i != Core::slots; ++i) {
                if(stream[i].fd >= 0) { serveStream(i, fds[listeners + Core::slots + i].revents); }
            }
            afterCut();
        }
    }
};

SimServer::SimServer(std::uint16_t controlPort,
                     std::uint16_t streamPort,
                     bool          everyAddress,
                     bool          streamBehindControl)
  : impl_{std::make_unique<Impl>(controlPort,
                                 streamPort,
                                 everyAddress,
                                 streamBehindControl)} {}

SimServer::~SimServer() = default;

std::uint16_t SimServer::controlPort() const { return portOf(impl_->controlListen); }

std::uint16_t SimServer::streamPort() const { return portOf(impl_->streamListen); }

void SimServer::listenDap(std::uint16_t port) {
    impl_->dapListen = listenOn(port, impl_->anyAddress);
}

std::uint16_t SimServer::dapPort() const {
    return impl_->dapListen < 0 ? std::uint16_t{0} : portOf(impl_->dapListen);
}

void SimServer::run() { impl_->run(); }

void SimServer::stop() {
    impl_->stopping.store(true);
    char const byte{};
    // async-signal-safe: one write to the wake pipe; a full pipe means a wake-up is pending already
    static_cast<void>(::write(impl_->wake[1], &byte, 1));
}

void SimServer::settingsFile(std::string const& path) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->platform.settingsFile = path;
    impl_->newCore();   // the core reads the settings at its start
}

void SimServer::firstBuild(std::string_view stamp) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->platform.firstImage(stamp);
}

void SimServer::trialTime(std::chrono::milliseconds time) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->platform.trial = time;
}

void SimServer::updateDead(bool dead) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->platform.updateDead = dead;
}

void SimServer::loseCommitReply(bool lose) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->loseCommitReply = lose;
}

unsigned SimServer::restarts() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    return impl_->platform.starts;
}

void SimServer::followClock() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->platform.followClock();
}

void SimServer::passTime(std::chrono::milliseconds time) {
    using namespace std::chrono_literals;
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    // in steps, each with what the probe has to do by then: a session begins, its log is read, the next one is due.
    // The bound is for work that has no end, a profile's bursts
    constexpr unsigned mostSteps{1000};
    for(auto left = time; left > 0ms && !impl_->platform.dead(); left -= 1ms) {
        impl_->platform.pass(1ms);
        for(unsigned step = 0; step != mostSteps && impl_->probe.work(); ++step) {}
    }
}

std::chrono::nanoseconds SimServer::time() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    return impl_->platform.timeNow();
}

void SimServer::startRun(std::uint32_t run) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->platform.bootNonce = run;
}

// ---- Target: the calls of the same names without the lock, which hold() has taken
std::uint32_t SimServer::Target::word(std::uint32_t address) {
    return server_.impl_->platform.memoryWord(address);
}

void SimServer::Target::setBytes(std::uint32_t              address,
                                 std::span<std::byte const> bytes) {
    for(std::size_t i = 0; i != bytes.size(); ++i) {
        server_.impl_->platform.setMemoryByte(address + static_cast<std::uint32_t>(i),
                                              std::to_integer<std::uint8_t>(bytes[i]));
    }
}

void SimServer::Target::setWord(std::uint32_t address,
                                std::uint32_t value) {
    for(unsigned b = 0; b != 4; ++b) {
        server_.impl_->platform.setMemoryByte(address + b,
                                              static_cast<std::uint8_t>(value >> (8U * b)));
    }
}

void SimServer::Target::resetCore() { server_.impl_->platform.firstCore().reset(); }

bool SimServer::Target::firmwareRuns() {
    return !server_.impl_->platform.chip || server_.impl_->platform.chip->runsFirmware();
}

unsigned SimServer::Target::coreResets() { return server_.impl_->platform.firstCore().resets; }

std::optional<std::uint32_t> SimServer::Target::flashWord(std::uint32_t address) {
    if(!server_.impl_->platform.chip) { return std::nullopt; }
    auto const&           flash = server_.impl_->platform.chip->flash;
    constexpr std::size_t base{SwdSim::Rp2350Chip::xipCached};
    if(address < base || address - base + 4U > flash.size()) { return std::nullopt; }
    std::uint32_t word{};
    for(std::size_t b = 0; b != 4; ++b) {
        word |= std::uint32_t{flash[address - base + b]} << (8U * static_cast<unsigned>(b));
    }
    return word;
}

bool SimServer::hold(std::function<bool(Target&)> const& use) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    Target                             target{*this};
    return use(target);
}

std::uint32_t SimServer::word(std::uint32_t address) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    return Target{*this}.word(address);
}

void SimServer::setBytes(std::uint32_t              address,
                         std::span<std::byte const> bytes) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    Target{*this}.setBytes(address, bytes);
}

void SimServer::setWord(std::uint32_t address,
                        std::uint32_t value) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    Target{*this}.setWord(address, value);
}

void SimServer::dropClients() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->dropAll();
}

void SimServer::countWriteCalls(std::optional<unsigned> cutAt,
                                std::string const&      flashFile) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    if(!impl_->platform.chip) { return; }
    auto& chip            = *impl_->platform.chip;
    impl_->cutAtWriteCall = cutAt;
    impl_->cutFlashFile   = flashFile;
    chip.duringRoutine    = [this, &chip, then = chip.duringRoutine](SwdSim::Rp2350Chip::Routine r,
                                                                     unsigned poll) {
        if(then) { then(r, poll); }
        using Routine = SwdSim::Rp2350Chip::Routine;
        if(poll != 1 || (r != Routine::rangeErase && r != Routine::rangeProgram)) { return; }
        auto& impl = *impl_;
        ++impl.writeCalls;
        std::printf("write call %u: %s at %#x\n",
                    impl.writeCalls,
                    r == Routine::rangeErase ? "erase" : "program",
                    static_cast<unsigned>(chip.callArgs.empty() ? 0U : chip.callArgs.back()[0]));
        std::fflush(stdout);
        if(impl.onWriteCall) { impl.onWriteCall(impl.writeCalls); }
        if(impl.cutAtWriteCall == impl.writeCalls) { impl.cutDue = true; }
    };
}

void SimServer::onWriteCall(std::function<void(unsigned)> told) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->onWriteCall = std::move(told);
}

std::uint64_t SimServer::streamTaken() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    return impl_->streamTaken;
}

void SimServer::resetCore() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    Target{*this}.resetCore();
}

void SimServer::runLoop(std::uint32_t first,
                        std::uint32_t last) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->platform.firstCore().pcLoop = SwdSim::Core::Loop{.first = first, .last = last};
    impl_->platform.core1.pcLoop       = impl_->platform.firstCore().pcLoop;
}

void SimServer::powerCycle() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->platform.target.powerOn();
    impl_->platform.rp.powerOn();
    // a power-on is a Cold reset: halting debug and the trace enables are gone (DDI0553B.y D1.2.37, D1.2.39)
    impl_->platform.core0.coldReset();
    impl_->platform.core1.coldReset();
}

void SimServer::lock(std::span<std::uint16_t const,
                               8> key) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    Kvasir::Swd::Rp2350::DebugKey      k{};
    std::ranges::copy(key, k.begin());
    impl_->platform.lock(k);
}

std::size_t SimServer::statusPage(std::span<char> out) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    PageStatus                         status{};
    pageStatusOf(impl_->probe.service(), status);
    PageWriter writer{out};
    // the name it runs with, as a board's: the stored one, or the one made of its serial number
    auto const name = std::string_view{impl_->probe.service().settings().running.hostname};
    statusLines(writer,
                status,
                Identity{.name        = name,
                         .controlPort = portOf(impl_->controlListen),
                         .streamPort  = portOf(impl_->streamListen)});
    return writer.size();
}

Renamed SimServer::rename(std::string_view name) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    auto const                         renamed = impl_->probe.rename(name);
    // the same lock as the rename: nothing can have begun in between
    if(renamed == Renamed::stored) { static_cast<void>(impl_->probe.restartRenamed()); }
    return renamed;
}

std::string SimServer::runningName() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    return std::string{std::string_view{impl_->probe.service().settings().running.hostname}};
}

SimServer::Announced SimServer::announced() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    W::ProbeStatus                     status{};
    impl_->probe.service().statusInto(status);
    // the name it runs with, as a board's: the stored one, or the one made of its serial number
    auto const     name = std::string_view{impl_->probe.service().settings().running.hostname};
    Identity const identity{.name        = name,
                            .controlPort = portOf(impl_->controlListen),
                            .streamPort  = portOf(impl_->streamListen)};
    return Announced{.name        = std::string{name},
                     .controlPort = identity.controlPort,
                     .info        = probeInfo(status, identity)};
}

void SimServer::unplug(bool unplugged) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    impl_->platform.target.absent = unplugged;
}

bool SimServer::coreHalted() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    return impl_->platform.firstCore().halted;
}

unsigned SimServer::coreResets() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    return Target{*this}.coreResets();
}

void SimServer::useFlashChip(std::optional<std::array<std::uint8_t,
                                                      3>> part) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    auto&                              chip = impl_->platform.useFlashChip();
    if(!part) { return; }
    using namespace SwdSim::FlashParts;
    for(auto const& row :
        {w25q16jvIq, w25q16jvIm, w25q32jvIq, w25q32jvIm, w25q128jvIq, w25q128jvIm})
    {
        if(row.id == *part) {
            chip.usePart(row);
            return;
        }
    }
    chip.jedecId = *part;
}

void SimServer::chipId(std::uint64_t id) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    if(!impl_->platform.chip) { return; }
    impl_->platform.chip->chipId
      = {static_cast<std::uint32_t>(id), static_cast<std::uint32_t>(id >> 32U)};
}

void SimServer::failStage() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    if(!impl_->platform.chip) { return; }
    auto& chip = *impl_->platform.chip;
    // its second sector: the image's first one is staged apart (FlashRam::buffer)
    static constexpr std::uint32_t at = Kvasir::Swd::Rp2350::FlashRam::stage(0) + 0x1100U;
    chip.stagedFlip                   = at;
    // armed once more behind its first flip: the probe's second write of that sector is wrong too
    chip.faultsAt = [&chip, armed = true](std::uint32_t address, bool write) mutable {
        if(write && armed && address == at && chip.stagedFlips == 1 && !chip.stagedFlip) {
            armed           = false;
            chip.stagedFlip = at;
        }
        return false;
    };
}

std::vector<std::uint8_t> SimServer::flashBytes(std::uint32_t offset,
                                                std::size_t   size) {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    if(!impl_->platform.chip) { return {}; }
    auto const& flash = impl_->platform.chip->flash;
    auto const  from  = std::min<std::size_t>(offset, flash.size());
    auto const  to    = std::min(from + size, flash.size());
    return {flash.begin() + static_cast<std::ptrdiff_t>(from),
            flash.begin() + static_cast<std::ptrdiff_t>(to)};
}

bool SimServer::firmwareRuns() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    return Target{*this}.firmwareRuns();
}

unsigned SimServer::linePulses() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    return impl_->platform.linePulses;
}

unsigned SimServer::wakeUps() {
    std::scoped_lock<std::mutex> const lock{impl_->mutex};
    return impl_->platform.target.wakeUps;
}

}   // namespace KvasirProbe
