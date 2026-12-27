// The search for probes behind the probe's own network stack: slook's server (slook/kvasir_net.hpp) as the firmware's
// second core runs it (rp2350/SelfServices.hpp), with the firmware's sizing, and PCs that ask the group on a simulated
// Ethernet. What only the real stack shows is here: an asker the probe has no way back to, which the stack refuses for
// good. status_page_test has what the probe says of itself, tcp_test the search end to end over a PC's sockets.
//
// One thread, one clock that only moves when the test says so (kvasir_devices test/net/SimNet.hpp).
#include "MemoryFrames.hpp"
#include "ProbeNetTraits.hpp"
#include "SimNet.hpp"

//
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <slook/kvasir_net.hpp>
#include <string_view>
#include <test_harness.hpp>
#include <uc_log/probe/Discovery.hpp>

namespace {

using namespace std::chrono_literals;
using Kvasir::Net::operator""_gateway;
using Kvasir::Net::operator""_ip;
using Kvasir::Net::operator""_mac;
using Kvasir::Net::operator""_subnet_mask;
namespace D = uc_log::probe::discovery;

/// The one clock.
struct Clock {
    using duration   = std::chrono::milliseconds;
    using time_point = std::chrono::time_point<Clock, duration>;

    static inline time_point current{5s};

    static time_point now() { return current; }
};

/// A network without a router, as a probe on a cable to one PC has it.
struct ProbeConfig {
    using Traits = Kvasir::Net::ResolvedTraits<ProbeNetTraits>;

    static constexpr Kvasir::Net::MacAddress     mac      = "02:00:00:00:00:0b"_mac;
    static constexpr std::string_view            hostname = "probe";
    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.20"_ip,
                                                          "0.0.0.0"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

struct NearConfig {
    using Traits = Kvasir::Net::ResolvedTraits<ProbeNetTraits>;

    static constexpr Kvasir::Net::MacAddress     mac      = "02:00:00:00:00:0a"_mac;
    static constexpr std::string_view            hostname = "near";
    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.10"_ip,
                                                          "0.0.0.0"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

/// On the same wire with an address of another network: the group hears it, nothing finds the way back.
struct FarConfig {
    using Traits = Kvasir::Net::ResolvedTraits<ProbeNetTraits>;

    static constexpr Kvasir::Net::MacAddress     mac      = "02:00:00:00:00:0c"_mac;
    static constexpr std::string_view            hostname = "far";
    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"198.51.100.10"_ip,
                                                          "0.0.0.0"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

using Ethernet = NetSim::Wire<Clock, NetSim::MemoryIo>;

template<typename Config>
struct Station {
    NetSim::Station<Config, NetSim::MemoryIo, Clock>                          end;
    slook::KvasirNetServer<std::remove_cvref_t<decltype(end.stack())>, Clock> search{end.stack()};

    Station(Ethernet&     wire,
            std::uint64_t key)
      : end{wire,
            key} {}

    void pass() {
        static_cast<void>(end.node.poll());
        static_cast<void>(search.start());
        search.service();
    }
};

void anAskerWithoutAWayBack() {
    Ethernet             wire{1};
    Station<ProbeConfig> probe{wire, 1};
    Station<NearConfig>  near{wire, 2};
    Station<FarConfig>   far{wire, 3};

    auto const passes = [&](int count) {
        for(int i = 0; i != count; ++i) {
            probe.pass();
            near.pass();
            far.pass();
            wire.pass(Clock::now());
            Clock::current += 1ms;
        }
    };
    auto const announce = [&](std::uint8_t sessions) {
        return probe.search.announce("kvasir-probe.probe",
                                     15373,
                                     slook::Protocol::tcp,
                                     D::ProbeInfo{.serial = 0x1234'5678, .sessions = sessions});
    };

    passes(100);
    CHECK(announce(0));
    passes(100);
    CHECK_EQ(probe.search.sent(), 1U);

    int farHeard = 0;
    CHECK(far.search.findServices(D::everyProbe, [&](auto const&, auto const&) { ++farHeard; }));
    passes(1000);
    CHECK_EQ(farHeard, 0);
    // tried once, not in each of a thousand passes
    CHECK_EQ(probe.search.sendFailures(), 1U);
    CHECK_EQ(probe.search.sent(), 1U);

    // and it holds nobody up: who can be answered is, and a change is told to the group
    struct Heard {
        int                          count{};
        std::optional<D::ProbeInfo>  said{};
        std::optional<std::uint16_t> from{};
    };

    Heard heard;
    CHECK(near.search.findServices(D::everyProbe, [&heard](auto const& service, auto const& who) {
        ++heard.count;
        heard.said = slook::readInfo<D::ProbeInfo>(service.info);
        heard.from = who.port;
    }));
    passes(100);
    CHECK_EQ(heard.count, 1);
    CHECK(heard.said && heard.said->serial == 0x1234'5678);
    CHECK(heard.from == slook::defaultPort);
    CHECK(announce(1));
    passes(100);
    CHECK_EQ(heard.count, 2);
    CHECK(heard.said && heard.said->sessions == 1);
    CHECK_EQ(farHeard, 1);
    CHECK_EQ(probe.search.sendFailures(), 1U);

    for(auto const& finding :
        {probe.end.wireFinding(), near.end.wireFinding(), far.end.wireFinding()})
    {
        if(finding) { Kvasir::Test::fail(*finding); }
    }
}

}   // namespace

int main() {
    anAskerWithoutAWayBack();
    return Kvasir::Test::report();
}
