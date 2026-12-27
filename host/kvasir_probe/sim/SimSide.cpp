// SimSide.hpp: one thread, one poll() over a UDP socket (the search), a TCP listener (the page), the page's connections
// and a wake pipe. The board serves one page connection at a time and ends one whose request does not come in time.
// Here none is waited for and none has a time bound - a test's client is as slow as its machine is busy, a browser
// opens connections it does not use: each is answered when its request is whole, the others and the search beside it.
#include <arpa/inet.h>
#include <array>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <kvasir_probe/core/PageRequest.hpp>
#include <kvasir_probe/core/StatusPage.hpp>
#include <kvasir_probe/sim/SimServer.hpp>
#include <kvasir_probe/sim/SimSide.hpp>
#include <netinet/in.h>
#include <poll.h>
#include <slook/slook.hpp>
#include <slook/std_lookup.hpp>
#include <span>
#include <string>
#include <string_view>
#include <sys/socket.h>
#include <system_error>
#include <thread>
#include <uc_log/probe/Discovery.hpp>
#include <unistd.h>
#include <vector>

namespace KvasirProbe {
namespace {

    [[noreturn]] void die(char const* what) {
        auto const why = std::generic_category().message(errno);
        std::fprintf(stderr, "probe_sim: %s: %s\n", what, why.c_str());
        std::exit(1);
    }

    sockaddr_in addressOf(std::uint16_t port,
                          bool          everyAddress) {
        sockaddr_in address{};
        address.sin_family      = AF_INET;
        address.sin_port        = htons(port);
        address.sin_addr.s_addr = htonl(everyAddress ? INADDR_ANY : INADDR_LOOPBACK);
        return address;
    }

    void bindTo(int           fd,
                std::uint16_t port,
                bool          everyAddress) {
        auto const       address = addressOf(port, everyAddress);
        sockaddr_storage storage{};
        std::memcpy(&storage, &address, sizeof(address));
        if(::bind(fd,
                  static_cast<sockaddr const*>(static_cast<void const*>(&storage)),
                  sizeof(address))
           != 0)
        {
            die("bind");
        }
    }

    std::uint16_t portOf(int fd) {
        if(fd < 0) { return 0; }
        sockaddr_storage storage{};
        socklen_t        size = sizeof(storage);
        if(::getsockname(fd, static_cast<sockaddr*>(static_cast<void*>(&storage)), &size) != 0) {
            die("getsockname");
        }
        sockaddr_in address{};
        std::memcpy(&address, &storage, sizeof(address));
        return ntohs(address.sin_port);
    }

    void closeFd(int& fd) {
        if(fd >= 0) { ::close(fd); }
        fd = -1;
    }

    // The page's answer to `request` (its head, as far as it came): the whole HTTP response.
    std::string respond(std::string_view request,
                        SimServer&       server) {
        auto const lineEnd = request.find("\r\n");
        auto const status
          = [](std::string_view code, std::string_view body, std::string_view type = "text/plain") {
                return std::string{"HTTP/1.1 "}
                  .append(code)
                  .append("\r\nContent-Type: ")
                  .append(type)
                  .append(
                    "; charset=utf-8\r\nCache-Control: "
                    "no-store\r\nConnection: "
                    "close\r\nContent-Length: "
                    + std::to_string(body.size()) + "\r\n\r\n")
                  .append(body);
            };
        if(lineEnd == std::string_view::npos) { return status("400 Bad Request", "bad request\n"); }
        using What       = PageRequest::What;
        auto const asked = pageRequestOf(request, server.runningName());
        auto const code  = asked.what == What::rename ? httpStatusOf(server.rename(asked.name))
                                                      : httpStatusOf(asked.what);
        if(asked.what == What::page) { return status(code, indexHtml, "text/html"); }
        if(asked.what != What::status) { return status(code, std::string{code} + "\n"); }
        std::array<char, 2048> page{};
        auto const             size = server.statusPage(page);
        return status("200 OK", {page.data(), size});
    }

}   // namespace

struct SimSide::Impl {
    /// A page connection and what came of its request.
    struct Page {
        int         fd{-1};
        std::string request{};
    };

    SimServer&         server;
    int                udp{-1};
    int                listen{-1};
    std::array<int, 2> wake{-1, -1};
    std::vector<Page>  pages{};   // the thread's, oldest first
    std::atomic<bool>  stopping{};
    std::thread        thread{};

    Impl(SimServer&                   s,
         std::optional<std::uint16_t> discoveryPort,
         std::optional<std::uint16_t> pagePort,
         bool                         everyAddress)
      : server{s} {
        if(discoveryPort) {
            udp = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
            if(udp < 0) { die("socket"); }
            bindTo(udp, *discoveryPort, everyAddress);
        }
        if(pagePort) {
            listen = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
            if(listen < 0) { die("socket"); }
            int const on = 1;
            if(::setsockopt(listen, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) != 0) {
                die("SO_REUSEADDR");
            }
            bindTo(listen, *pagePort, everyAddress);
            if(::listen(listen, static_cast<int>(pagesMost)) != 0) { die("listen"); }
        }
        if(::pipe2(wake.data(), O_CLOEXEC) != 0) { die("pipe"); }
        thread = std::thread{[this] { run(); }};
    }

    ~Impl() {
        stopping.store(true);
        char const byte{};
        static_cast<void>(::write(wake[1], &byte, 1));
        if(thread.joinable()) { thread.join(); }
        for(auto& page : pages) { closeFd(page.fd); }
        closeFd(udp);
        closeFd(listen);
        closeFd(wake[0]);
        closeFd(wake[1]);
    }

    Impl(Impl const&)            = delete;
    Impl& operator=(Impl const&) = delete;

    void run() {
        while(!stopping.load()) {
            std::array<pollfd, 3> fds{
              pollfd{.fd = wake[0], .events = POLLIN, .revents = 0},
              pollfd{    .fd = udp, .events = POLLIN, .revents = 0},
              pollfd{ .fd = listen, .events = POLLIN, .revents = 0},
            };
            std::vector<pollfd> all(fds.begin(), fds.end());
            for(auto const& page : pages) {
                all.push_back(pollfd{.fd = page.fd, .events = POLLIN, .revents = 0});
            }
            if(::poll(all.data(), all.size(), -1) < 0) {
                if(errno == EINTR) { continue; }
                die("poll");
            }
            if((all[1].revents & POLLIN) != 0) { answerOne(); }
            for(std::size_t i = 0; i != pages.size(); ++i) {
                if(all[fds.size() + i].revents != 0 && over(pages[i])) { closeFd(pages[i].fd); }
            }
            std::erase_if(pages, [](Page const& page) { return page.fd < 0; });
            if((all[2].revents & POLLIN) != 0) { acceptOne(); }
        }
    }

    void answerOne() {
        std::array<std::byte, slook::maxDatagramBytes> in{};
        sockaddr_storage                               from{};
        socklen_t                                      fromSize = sizeof(from);
        auto const got = ::recvfrom(udp,
                                    in.data(),
                                    in.size(),
                                    MSG_DONTWAIT,
                                    static_cast<sockaddr*>(static_cast<void*>(&from)),
                                    &fromSize);
        if(got < 0) { return; }
        // its service as it is now, in a slook of its own for each datagram: nobody here is told of a change
        slook::StdLookup lookup{
          [&](std::optional<slook::Endpoint> const& to, std::span<std::byte const> datagram) {
              if(!to) { return true; }   // the announcement: this side joined no group
              static_cast<void>(
                ::sendto(udp,
                         datagram.data(),
                         datagram.size(),
                         0,
                         static_cast<sockaddr const*>(static_cast<void const*>(&from)),
                         fromSize));
              return true;
          }};
        auto announced          = server.announced();
        announced.info.pagePort = portOf(listen);
        std::array<char, slook::maxNameSize> name{};
        slook::StdService                    service{};
        service.name     = serviceName(name, announced.name);
        service.port     = announced.controlPort;
        service.protocol = slook::Protocol::tcp;
        service.info     = slook::infoOf<slook::StdVector>(announced.info);
        lookup.addService(service);
        lookup.messageCallback(slook::Endpoint{},   // the socket's `from` is who is answered
                               std::span{in}.first(static_cast<std::size_t>(got)));
    }

    void acceptOne() {
        int const fd = ::accept4(listen, nullptr, nullptr, SOCK_CLOEXEC);
        if(fd < 0) { return; }
        if(pages.size() == pagesMost) {
            closeFd(pages.front().fd);
            pages.erase(pages.begin());
        }
        pages.push_back(Page{.fd = fd, .request = {}});
    }

    // What came on `page`, which has something. True: its request's head is there - whole, within 1024 bytes, or as
    // much of it as its client sent before it stopped - and was answered.
    bool over(Page& page) {
        std::array<char, 256> chunk{};
        auto const            n = ::recv(page.fd, chunk.data(), chunk.size(), 0);
        if(n > 0) {
            page.request.append(chunk.data(), static_cast<std::size_t>(n));
            if(!page.request.contains("\r\n\r\n") && page.request.size() < 1024) { return false; }
        }
        auto const  response = respond(page.request, server);
        std::size_t sent{};
        while(sent < response.size()) {
            auto const more
              = ::send(page.fd, response.data() + sent, response.size() - sent, MSG_NOSIGNAL);
            if(more <= 0) { break; }
            sent += static_cast<std::size_t>(more);
        }
        return true;
    }
};

SimSide::SimSide(SimServer&                   server,
                 std::optional<std::uint16_t> discoveryPort,
                 std::optional<std::uint16_t> pagePort,
                 bool                         everyAddress)
  : impl_{std::make_unique<Impl>(server,
                                 discoveryPort,
                                 pagePort,
                                 everyAddress)} {}

SimSide::~SimSide() = default;

std::uint16_t SimSide::discoveryPort() const { return portOf(impl_->udp); }

std::uint16_t SimSide::pagePort() const { return portOf(impl_->listen); }

}   // namespace KvasirProbe
