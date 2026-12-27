#pragma once
// The probe as a product, beside its debug work: its settings (what it keeps across its starts: its name on the
// network, how it takes its address, the SWD clock its wiring takes), its own restart, and the update of its own
// firmware (Updater.hpp) with the trial a new image runs on before it is kept.
//
// What a board gives the core for it (the Product concept, a part of Platform in Service.hpp): a store of the settings,
// its defaults and which settings it can apply at its start, a restart, the trial of a new image (whether the image
// that runs is on trial, keeping it, leaving it) and the place for the next image (an UpdateSlot).
//
// Settings take effect so: the SWD clock's bound at once (every Attach from then on, and the clock that runs); the
// name and the address with the next start, as far as the platform can apply them (Product::applies) - SettingsState
// tells the stored and the running ones apart, so a client sees what waits for a restart and what the board cannot do.
#include "kvasir_probe/core/Updater.hpp"
#include "kvasir_probe/core/Wire.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <type_traits>

namespace KvasirProbe {

/// The settings as a store keeps them: integers only, every byte a value's (a CRC over them holds after a copy).
/// Whatever a store gives back is checked as a SettingsWrite is (settingsOf): a record that does not hold is none.
struct StoredSettings {
    std::array<std::uint8_t, Limit::name> hostname{};   // `length` of them, the rest 0
    std::uint8_t                          length{};
    std::uint8_t                          mode{};   // AddressMode
    std::array<std::uint8_t, 4>           address{};
    std::uint8_t                          prefix{};
    std::array<std::uint8_t, 4>           gateway{};
    std::uint8_t                          leaveStuck{};   // 0 or 1
    KiloHertz                             swdClockMost{};
    bool                                  operator==(StoredSettings const&) const = default;
};

static_assert(std::has_unique_object_representations_v<StoredSettings>,
              "every byte of the stored settings is a value's: no padding");
static_assert(sizeof(StoredSettings) == 48);

// ---- the checks
namespace Detail {
    constexpr std::uint32_t wordOf(Ipv4 const& a) {
        return (std::uint32_t{a.octets[0]} << 24U) | (std::uint32_t{a.octets[1]} << 16U)
             | (std::uint32_t{a.octets[2]} << 8U) | std::uint32_t{a.octets[3]};
    }

    constexpr bool hostnameLetter(char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')
            || c == '-';
    }

    // A host name's label as RFC 1035 2.3.1 prefers it - letters, digits and '-', neither first nor last a '-' -
    // with a digit allowed first (RFC 1123 2.1); one to Limit::name of them (RFC 1035 2.3.4 allows 63, the wire's
    // names have Limit::name). This is the probe's own choice, stricter than mDNS asks: RFC 6762 section 16 allows
    // any precomposed UTF-8 (~/datasheeds/rfc/rfc6762.md), and a name of these letters is one every resolver and
    // every shell takes as it is. Not in ~/datasheeds: RFC 1035, RFC 1123 (read at rfc-editor.org).
    constexpr bool goodHostname(std::string_view name) {
        return !name.empty() && name.size() <= Limit::name && name.front() != '-'
            && name.back() != '-' && std::ranges::all_of(name, hostnameLetter);
    }
}   // namespace Detail

/// What came of a rename asked for on the probe's page (PageRequest.hpp, Service::rename).
enum class Renamed : std::uint8_t {
    stored,      // it takes effect with the next start
    badName,     // no name a probe takes (goodHostname)
    busy,        // not now: a restart would cut something short (Probe::rename), or is on its way
    notStored,   // the store failed
};

/// The first field of `s` a probe does not take, or nullopt. Under AddressMode::fixed: a prefix of 1 to 30 (a host
/// number of two bits at least: RFC 1122 3.2.1.3 allows no host number of all 0 or all 1 bits; the /31 of RFC 3021
/// is not taken), an address that is a host's (RFC 1122 3.2.1.3: not {0, host} - 0/8 -, not {127, any}, not class D
/// multicast or class E reserved - from 224 on -, and neither the network's nor its broadcast address), and a gateway
/// of 0.0.0.0 (none) or another address of the same network that is neither the network's, its broadcast address nor
/// the probe's own. Under AddressMode::dhcp the three are kept as they are, unchecked. Not in ~/datasheeds: RFC 1122,
/// RFC 3021 (read at rfc-editor.org).
[[nodiscard]] constexpr std::optional<SettingField> refusedField(W::ProbeSettings const& s) {
    if(!Detail::goodHostname(std::string_view{s.hostname.data(), s.hostname.size()})) {
        return SettingField::hostname;
    }
    if(s.mode != AddressMode::dhcp && s.mode != AddressMode::fixed) {
        return SettingField::addressMode;
    }
    if(s.mode == AddressMode::fixed) {
        if(s.prefix < 1 || s.prefix > 30) { return SettingField::prefix; }
        std::uint32_t const mask    = ~std::uint32_t{0} << (32U - s.prefix);
        std::uint32_t const address = Detail::wordOf(s.address);
        auto const          first   = s.address.octets[0];
        if(first == 0 || first == 127 || first >= 224 || (address & ~mask) == 0
           || (address & ~mask) == ~mask)
        {
            return SettingField::address;
        }
        std::uint32_t const gateway = Detail::wordOf(s.gateway);
        if(gateway != 0
           && ((gateway & mask) != (address & mask) || gateway == address || (gateway & ~mask) == 0
               || (gateway & ~mask) == ~mask))
        {
            return SettingField::gateway;
        }
    }
    if(s.swdClockMost.numerical_value_in(s.swdClockMost.unit) == 0) {
        return SettingField::swdClockMost;
    }
    return std::nullopt;
}

[[nodiscard]] constexpr StoredSettings storedOf(W::ProbeSettings const& s) {
    StoredSettings out{};
    std::ranges::copy(std::string_view{s.hostname.data(), s.hostname.size()}, out.hostname.begin());
    out.length       = static_cast<std::uint8_t>(s.hostname.size());
    out.mode         = static_cast<std::uint8_t>(s.mode);
    out.address      = s.address.octets;
    out.prefix       = s.prefix;
    out.gateway      = s.gateway.octets;
    out.leaveStuck   = s.leaveStuck ? 1U : 0U;
    out.swdClockMost = s.swdClockMost;
    return out;
}

/// The settings a stored record holds, or nullopt: a record that is no settings a SettingsWrite would take (a damaged
/// store, one written by another layout).
[[nodiscard]] constexpr std::optional<W::ProbeSettings> settingsOf(StoredSettings const& stored) {
    if(stored.length > Limit::name) { return std::nullopt; }
    W::ProbeSettings s{};
    for(std::size_t i = 0; i != stored.length; ++i) {
        s.hostname.push_back(static_cast<char>(stored.hostname[i]));
    }
    s.mode         = static_cast<AddressMode>(stored.mode);
    s.address      = Ipv4{stored.address};
    s.prefix       = stored.prefix;
    s.gateway      = Ipv4{stored.gateway};
    s.leaveStuck   = stored.leaveStuck != 0;
    s.swdClockMost = stored.swdClockMost;
    if(refusedField(s) || storedOf(s) != stored) { return std::nullopt; }
    return s;
}

/// What runs after a start with `stored`: each setting the platform applies at its start, its defaults' for the rest.
/// The address mode, the address, the prefix and the gateway go together (AddressMode names the three).
template<typename Pf>
[[nodiscard]] constexpr W::ProbeSettings runningOf(Pf const&               platform,
                                                   W::ProbeSettings const& stored) {
    auto running = platform.defaultSettings();
    if(platform.applies(SettingField::hostname)) { running.hostname = stored.hostname; }
    if(platform.applies(SettingField::addressMode)) {
        running.mode    = stored.mode;
        running.address = stored.address;
        running.prefix  = stored.prefix;
        running.gateway = stored.gateway;
    }
    // the core's own: every platform
    running.swdClockMost = stored.swdClockMost;
    running.leaveStuck   = stored.leaveStuck;
    return running;
}

/// The start of an image whose runs before ended in failures, as many in a row as the board's boot guard allows
/// (core/Probe.hpp, "The trial of a new image"): whether the image in the other place runs again instead.
struct CrashLoop {
    /// The run before this start ended in a failure: not a power-up, not a restart that was asked for.
    bool failed{};
    /// The image that runs is on trial: its next failure leaves it for the other by itself.
    bool onTrial{};
    /// The other place holds a whole image of this probe that was kept once. One that was never kept failed its trial.
    bool otherKept{};

    [[nodiscard]] constexpr bool goesBack() const { return failed && !onTrial && otherKept; }
};

/// What the core needs of a board for the settings, its restart and its updates.
template<typename T>
concept Product
  = requires(T& p, T const& cp, StoredSettings const& stored, Restart why, SettingField field) {
        /// The stored settings, or nullopt when the store has none or none it can read (the platform's defaults then).
        { p.loadSettings() } -> std::same_as<std::optional<StoredSettings>>;
        /// False: not stored, and the store holds what it held.
        { p.storeSettings(stored) } -> std::same_as<bool>;
        { cp.defaultSettings() } -> std::same_as<W::ProbeSettings>;
        /// Whether the platform applies this setting at its start (the SWD clock's and leaveStuck are the core's,
        /// always).
        { cp.applies(field) } -> std::same_as<bool>;
        /// The probe starts again: the image that runs - one on trial again, its trial from the start -, or with
        /// Restart::update the one sealed in the slot, on trial. A start nobody asked for (a panic, a watchdog's reset,
        /// the power) leaves an image on trial for the one before it: the board's, not this function's. On a board it
        /// does not return.
        { p.restart(why) } -> std::same_as<void>;
        /// This run began as nobody asked for: the run before ended in a panic, a watchdog's reset, without its supply.
        { cp.startedUnplanned() } -> std::same_as<bool>;
        /// The image on trial is given up: the probe starts the one it ran before.
        { p.fallBack() } -> std::same_as<void>;
        /// The image that runs is on trial and was not kept yet.
        { cp.onTrial() } -> std::same_as<bool>;
        /// The image on trial is kept from now on. False: it could not be (it stays on trial).
        { p.buy() } -> std::same_as<bool>;
        /// How long an image on trial waits for a client after its start before it gives itself up; half of it is what
        /// one with a client and no target has to run before it is kept (core/Probe.hpp's table).
        { cp.trialTime() } -> std::same_as<std::chrono::milliseconds>;
        /// Which of the two places for an image the one that runs came from.
        { cp.runningSlot() } -> std::same_as<std::uint8_t>;
        typename T::Slot;
        requires UpdateSlot<typename T::Slot>;
        /// The place the next image goes to: never the one that runs.
        { p.updateSlot() } -> std::same_as<typename T::Slot&>;
    };

}   // namespace KvasirProbe
