#pragma once
// What the probe serves on core 1 beside its two wire-protocol ports: its diagnostics page (HTTP, port 80), and the
// answer to a search for probes, through slook. Both say what core 0's Service says of itself - a Status request's
// answer, fetched through the StatusMailbox (core/StatusPage.hpp) - and the page adds the network's own counters. The
// core functions they wrap are host-tested (tests/status_page_test.cpp), the page itself as well
// (core/DiagnosticsPage.hpp, tests/diagnostics_page_test.cpp); probe_sim serves both (host/kvasir_probe/sim/SimSide.cpp).
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Net/IpAddr.hpp>
#include <kvasir/Net/Node.hpp>
#include <kvasir_probe/core/DiagnosticsPage.hpp>
#include <kvasir_probe/core/StatusPage.hpp>
#include <slook/kvasir_net.hpp>
#include <span>
#include <string_view>
#include <type_traits>
#include <uc_log/probe/Discovery.hpp>

namespace SelfServices {

// slook's service discovery (the slook library; UDP 7331 on 239.255.13.37), by which a printer finds the probe
// (uc_log/probe/Discovery.hpp): one service, "kvasir-probe.<name>" on the control port, with what a list of probes shows
// and a connection needs as its info. The name is the one its settings hold, so a probe given a name (a SettingsWrite and
// a Reboot: probe_config --name) is found by it. It asks for nothing. Started once the probe has an IPv4 address (slook
// announces no service without one), tried again each second while no UDP socket is free; what it says is compared each
// second, and slook puts it on the wire only when it changed (a client came or went, DHCP gave another address).
template<typename Node, typename Clock, typename Server>
class Slook {
public:
    static constexpr bool resetOnLinkLoss
      = true;   // the socket and what was announced belong to the old network

    Slook(Node&                        node,
          StatusCache<Clock> const&    cache,
          KvasirProbe::Identity const& identity)
      : node_{node}
      , cache_{cache}
      , identity_{identity}
      , server_{node.eth().stack}
      , service_{KvasirProbe::serviceName(serviceName_,
                                          identity.name)} {}

    Slook(Slook const&)            = delete;
    Slook& operator=(Slook const&) = delete;

    template<typename TickT>
    void service(TickT const& tick) {
        if(!node_.eth().stack.host.hasIp()) { return; }
        auto const now = tick.now;
        if(!server_.started()) {
            if(now < startAt_) { return; }
            startAt_ = now + std::chrono::seconds{1};
            if(!server_.start()) { return; }
        }
        server_.service();
        if(now < announceAt_) { return; }
        announceAt_ = now + std::chrono::seconds{1};
        announced_  = server_.announce(service_,
                                       identity_.controlPort,
                                       slook::Protocol::tcp,
                                       KvasirProbe::probeInfo(cache_.status().status, identity_));
    }

    void reset() {
        server_.stop();
        startAt_    = {};
        announceAt_ = {};
        announced_  = false;
    }

    [[nodiscard]] bool announced() const { return announced_; }

    [[nodiscard]] std::string_view serviceName() const { return service_; }

    [[nodiscard]] std::uint32_t received() const { return server_.received(); }

    [[nodiscard]] std::uint32_t sent() const { return server_.sent(); }

    [[nodiscard]] std::uint32_t sendFailures() const { return server_.sendFailures(); }

private:
    using time_point = typename Clock::time_point;

    Node&                                node_;
    StatusCache<Clock> const&            cache_;
    KvasirProbe::Identity const&         identity_;
    Server                               server_;
    std::array<char, slook::maxNameSize> serviceName_{};
    std::string_view                     service_;
    time_point                           startAt_{};
    time_point                           announceAt_{};
    bool                                 announced_{};
};

}   // namespace SelfServices
