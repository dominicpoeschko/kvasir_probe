#pragma once
// What the simulated probe serves beside its wire protocol, as the board does (src/kvasir_probe/rp2350/
// SelfServices.hpp): the answer to a search for probes (slook over UDP, uc_log/probe/Discovery.hpp) and the diagnostics page
// (HTTP, GET /). On 127.0.0.1 - or every address - in a thread of its own, from a SimServer's status. No multicast: a
// client on this machine asks the port directly.
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>

namespace KvasirProbe {

class SimServer;

class SimSide {
public:
    /// Page connections open at a time; one more, and the one that is open the longest is ended.
    static constexpr std::size_t pagesMost{16};

    /// `discoveryPort`, `pagePort`: nothing - that one is not served; 0 - any free port. A port that cannot be had
    /// ends the program with the reason on stderr.
    SimSide(SimServer&                   server,
            std::optional<std::uint16_t> discoveryPort,
            std::optional<std::uint16_t> pagePort,
            bool                         everyAddress = false);
    ~SimSide();   // stops the thread

    SimSide(SimSide const&)            = delete;
    SimSide& operator=(SimSide const&) = delete;

    /// The ports it got; 0: not served.
    [[nodiscard]] std::uint16_t discoveryPort() const;
    [[nodiscard]] std::uint16_t pagePort() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}   // namespace KvasirProbe
