// boards/v203c8/board.hpp - WeAct Studio's CH32V203C8T6 core board, board
// type `v203c8` (docs/boards/weact-ch32v203c8.md): what is fitted on it, as
// constants a program reads at compile time. The ch32vx03 build puts this
// directory on the include path of every app it configures for the
// CH32V203C8, and an app writes `#include "board.hpp"`; what a board file
// is and what goes in it is docs/boards/README.md's, "The board file".
//
// THE SOURCE: the board's page, which is the vendor's page checked against
// what the suites measured on two boards of this model (the crystals, the
// LED, the KEY under each pull, the console's route through the probe).
//
// Constants and type aliases only: nothing here forms code, and nothing
// under brio/ includes it.

#pragma once

#include <stdint.h>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/pin.hpp"

#include <string_view>

namespace board {

/// The board type this file describes: the key the build and the bench
/// tool know the assembly by.
inline constexpr std::string_view type = "v203c8";

/// Whether this is the board of type `t`: decided at compile time at every
/// optimization level (consteval), so a choice keyed on the board costs no
/// code even where the optimizer folds nothing.
consteval bool is(std::string_view t) { return t == type; }

static_assert(std::string_view{brio::device::part_name} == "CH32V203C8",
              "boards/v203c8: the board carries a CH32V203C8 - the build names another part");

/// The HSE: an 8 MHz crystal on PD0/PD1, the LQFP48's oscillator pads, so
/// those two are not GPIOs while the oscillator is used.
inline constexpr bool has_crystal = true;
inline constexpr uint32_t xtal_hz = 8'000'000u;

/// The LSE: a 32.768 kHz crystal on PC14/PC15, so those two pads are not
/// GPIOs either.
inline constexpr bool has_lse_crystal = true;
inline constexpr uint32_t lse_hz = 32'768u;

/// The board's clock at the family's ceiling: the PLL from the crystal to
/// 144 MHz (x18).
using Clock = brio::Clock<brio::ClockSource::pll, 144'000'000, xtal_hz>;

/// The blue LED on PB2, lit by a high pad. PB2 is BOOT1 as well, which the
/// boot ROM reads only at reset.
using Led = brio::Pin<'B', 2>;
inline constexpr bool led_active_high = true;

/// The KEY on PA0 ties the pad to 3.3 V when pressed, with no resistor on
/// the board: a program reads it with the pad's own pull-down (measured:
/// high through every press and low between them, never moving under a
/// pull-up). PA0 is also the WKUP pad (Pwr::wakeup_pin()).
using Key = brio::Pin<'A', 0>;
inline constexpr bool key_pressed_high = true;
inline constexpr brio::PinPull key_pull = brio::PinPull::down;

/// The console: USART1 on its default pads, PA9 (TX) and PA10 (RX), wired
/// to the probe's serial bridge.
inline constexpr uint8_t console_usart = 1;

/// The USB-C's data pair on PA11/PA12: the USB device controller of RM
/// ch. 21. PB6/PB7, the host/device controller's pair, are free pads.
inline constexpr bool usb_device_connector = true;

}  // namespace board
