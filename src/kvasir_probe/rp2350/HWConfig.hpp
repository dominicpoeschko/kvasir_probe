#pragma once
// The board: every pin the probe uses, and what is wired to it. A Pico 2 (RP2350A) with a W5500 on its PIO SPI
// pins - the wiring of the WIZnet evaluation boards - and three pins to the target:
//
//   GP0   SWCLK          to the target's SWCLK
//   GP1   SWDIO          to the target's SWDIO (pulled up here: a line nobody drives reads high)
//   GP2   target reset   to the target's RUN / nRESET; driven low or not driven, never high
//   GP16  W5500 MISO     GP17 CSn    GP18 SCK    GP19 MOSI    GP20 RSTn    GP21 INTn
//   GP25  LED
//
// Another board is another file like this one: nothing else names a pin.
// clockSpeedValue, crystalSpeed and the clocks: kvasir_config.hpp, which uc_log.hpp includes in front of everything.
#include <chip/chip.hpp>
#include <chrono>
#include <cstdint>
#include <uc_log/uc_log.hpp>

namespace HW {

using ComBackend    = uc_log::ComBackend<uc_log::Tag::User>;
using ClockSettings = Kvasir::DefaultClockSettings::Settings<clockSpeedValue, crystalSpeed>;

namespace Pin {
    using swclk        = decltype(makePinLocation(Kvasir::Io::port0, Kvasir::Io::pin0));
    using swdio        = decltype(makePinLocation(Kvasir::Io::port0, Kvasir::Io::pin1));
    using target_reset = decltype(makePinLocation(Kvasir::Io::port0, Kvasir::Io::pin2));

    using eth_miso = decltype(makePinLocation(Kvasir::Io::port0, Kvasir::Io::pin16));
    using eth_cs   = decltype(makePinLocation(Kvasir::Io::port0, Kvasir::Io::pin17));
    using eth_sclk = decltype(makePinLocation(Kvasir::Io::port0, Kvasir::Io::pin18));
    using eth_mosi = decltype(makePinLocation(Kvasir::Io::port0, Kvasir::Io::pin19));
    using eth_rst  = decltype(makePinLocation(Kvasir::Io::port0, Kvasir::Io::pin20));
    using eth_int  = decltype(makePinLocation(Kvasir::Io::port0, Kvasir::Io::pin21));

    using led = decltype(makePinLocation(Kvasir::Io::port0, Kvasir::Io::pin25));
}   // namespace Pin

struct PinConfig {
    static constexpr auto powerClockEnable
      = list(clear(Kvasir::Peripheral::RESETS::Registers<>::RESET::io_bank0),
             clear(Kvasir::Peripheral::RESETS::Registers<>::RESET::pads_bank0));

    // The debug pins and the W5500's bus pins are their state machines'; here the lines driven by hand. The target's
    // reset line starts as an input: a probe that starts resets nobody.
    static constexpr auto initStepPinConfig = list(makeOutput(HW::Pin::led{}),
                                                   makeOutputInitHigh(HW::Pin::eth_cs{}),
                                                   makeOutputInitHigh(HW::Pin::eth_rst{}),
                                                   makeInput(HW::Pin::eth_int{}),
                                                   makeInput(HW::Pin::target_reset{}));
};

// The debug wire: two state machines of PIO1 (chip_rp_common pio/PioSwd.hpp). SWCLK is low for two machine cycles and
// high for one - 50 MHz at clk_sys 150 MHz, and 25, 16.7, 12.5 ... with the whole dividers the Phy steps through.
// The slowest is a 32nd, 1.56 MHz: what a request costs is counted in transfers, the probe's watchdog in seconds, and
// Platform.hpp holds the two against each other.
struct SwdConfig {
    static constexpr auto clockSpeed  = clockSpeedValue;
    static constexpr auto pioInstance = 1;
    static constexpr auto driverSm    = 0;
    static constexpr auto samplerSm   = 1;
    static constexpr auto maxDivider  = 32;
    using Swclk                       = Pin::swclk;
    using Swdio                       = Pin::swdio;
};

// The W5500 on a PIO SPI master (chip_rp_common PioSpiQueued.hpp): SPI mode 3 at clk_sys / 4, MISO sampled where the
// board's round trip puts it - 14..18 ns after the falling edge as the machine sees the pin, measured on this wiring
// with the synchroniser bypassed, 8 mA and fast slew.
struct EthPioSpiConfig {
    static constexpr auto clockSpeed  = clockSpeedValue;
    static constexpr auto pioInstance = 0;
    static constexpr auto smInstance  = 0;
    using Sck                         = Pin::eth_sclk;
    using Mosi                        = Pin::eth_mosi;
    using Miso                        = Pin::eth_miso;
    static constexpr std::chrono::nanoseconds misoRoundTripMin{14};
    static constexpr std::chrono::nanoseconds misoRoundTripMax{18};
};

}   // namespace HW
