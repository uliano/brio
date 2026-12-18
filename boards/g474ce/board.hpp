// boards/g474ce/board.hpp - WeAct Studio's STM32G4xx core board "Long"
// V1.0, fitted with an STM32G474CEU6 (UFQFPN48), board type `g474ce`
// (docs/boards/weact-g474ce.md): what is fitted on it, as constants a
// program reads at compile time. The stm32g4 build puts this directory on
// the include path of every app it configures for the STM32G474CE, and an
// app writes `#include "board.hpp"`; what a board file is and what goes
// in it is docs/boards/README.md's, "The board file".
//
// THE SOURCE: WeAct's schematic of the V1.0 (the
// WeActStudio.STM32G474CoreBoard repository on GitHub, the QFN48 "Long"
// variant), and DS12288 for the package.
//
// Constants and type aliases only: nothing here forms code, and nothing
// under brio/ includes it.

#pragma once

#include <stdint.h>

#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/pin.hpp"

#include <string_view>

namespace board {

/// The board type this file describes: the key the build and the bench
/// tool know the assembly by.
inline constexpr std::string_view type = "g474ce";

/// Whether this is the board of type `t`: decided at compile time at every
/// optimization level (consteval), so a choice keyed on the board costs no
/// code even where the optimizer folds nothing.
consteval bool is(std::string_view t) { return t == type; }

#if !defined(STM32G474xx)
#error "boards/g474ce: the board carries an STM32G474 - the build names another part"
#endif
static_assert(brio::package == brio::Package::ufqfpn48,
              "boards/g474ce: the board carries the UFQFPN48 package - the build names another");

/// The HSE: an 8 MHz crystal on PF0/PF1, so those two pads are not GPIOs.
inline constexpr uint32_t hse_hz = 8'000'000u;
inline constexpr bool hse_crystal = true;

/// The LSE: a 32.768 kHz crystal on PC14/PC15, so those two pads are not
/// GPIOs either.
inline constexpr bool has_lse_crystal = true;
inline constexpr uint32_t lse_hz = 32'768u;

/// The board's clock at the part's ceiling: the main PLL from the crystal
/// to 170 MHz in range 1 boost (stm32g4/clock.hpp: M = 2, N = 85, R = 2).
using Clock = brio::Clock<brio::ClockSource::pll_hse, 170'000'000, brio::PowerRegime::range1_boost, hse_hz>;

/// The blue user LED on PC6, to ground through 5.1 kOhm: lit by a HIGH
/// pad.
using Led = brio::Pin<'C', 6>;
inline constexpr bool led_active_high = true;

/// The user key on PC13, to 3.3 V through 330 Ohm: pressed reads HIGH,
/// and nothing holds the pad low when released, so a program enables the
/// pad's pull-down (`Key::input(brio::PinPull::down)`). On this package
/// the LSE may be disturbed while PC13 toggles (ES0430 2.2.8): a
/// measurement against the LSE is taken with the key untouched.
using Key = brio::Pin<'C', 13>;
inline constexpr bool key_pressed_high = true;
inline constexpr brio::PinPull key_pull = brio::PinPull::down;

/// The console: USART2 on PA2 (TX) and PA3 (RX), AF7 (DS12288 table 13),
/// which the bench wires to the debug probe's serial port - the probe's
/// port is the console at the host.
inline constexpr uint8_t console_usart = 2;
inline constexpr brio::PinSel console_tx{'A', 2, brio::PinFunction::af7};
inline constexpr brio::PinSel console_rx{'A', 3, brio::PinFunction::af7};

/// VREF+ is tied to VDDA on the board, so the converters' reference is the
/// board's 3.3 V and the internal reference buffer must stay off.
inline constexpr bool vref_plus_tied_to_vdda = true;

/// The BOOT0 key on PB8, with 10 kOhm to ground: the system boots from
/// the user flash unless the key is held at reset (the option bit
/// nSWBOOT0 set: PB8 is BOOT0 at reset, RM0440 2.6).
inline constexpr bool has_boot0_key = true;

/// The USB-C connector on PA11/PA12.
inline constexpr bool has_usb_c = true;

/// The pair's wires on the breadboard: nine pads leave this board for the
/// STM32F411CE beside it - PA9 and PA10 (USART1), PA4 to PA7 (SPI1), PA15
/// and PB7 (I2C1), PA8 (MCO) - so none of them reads as an open pad. The
/// I2C pair is pulled up to one board's 3.3 V by resistors on the bus,
/// stated here so that every program on the pair derives its bus figures
/// from one number. PA9 and PA10 are also UCPD1_DBCC1 and UCPD1_DBCC2: a
/// high level on either switches on a dead-battery pull-down on PB6 or
/// PB4 until brio::ucpd_dead_battery(false) removes it (stm32g4/pin.hpp).
inline constexpr uint32_t i2c_pair_pullup_ohm = 1'500u;

}  // namespace board
