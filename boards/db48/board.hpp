// boards/db48/board.hpp - the self-built AVR128DB48 board, board type
// `db48` (docs/boards/avr128db48.md): what is fitted on it, as constants
// a program reads at compile time. The avrxt build puts this directory on
// the include path of every app it configures for `db48`, and an app
// writes `#include "board.hpp"`; what a board file is and what goes in
// it is docs/boards/README.md's, "The board file".
//
// Constants and type aliases only: nothing here forms code, and nothing
// under brio/ includes it.

#pragma once

#include <stdint.h>

#include "avrxt/clock.hpp"
#include "avrxt/device_tables.hpp"
#include "avrxt/twi.hpp"
#include "avrxt/usart.hpp"

#include <string_view>

namespace board {

/// The board type this file describes: the key the build and the bench
/// tool know the assembly by.
inline constexpr std::string_view type = "db48";

/// Whether this is the board of type `t`: decided at compile time at every
/// optimization level (consteval), so a choice keyed on the board costs
/// no code even where the optimizer folds nothing.
consteval bool is(std::string_view t) { return t == type; }

static_assert(brio::avr_die == brio::AvrDie::avr128db && brio::package_pins == 48,
              "boards/db48: the board carries an AVR128DB48 - the build names another part");

/// The static main clock of the board's HF source: the 24 MHz crystal on
/// PA0/PA1 (XOSCHF), so those two pins are not GPIOs. The OSCHF rate
/// behind it, the fallback, is the Clock type's default: the same 24 MHz.
using Clock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;

/// No 32.768 kHz crystal on PF0/PF1: the RTC and the kernel tick run on
/// the internal OSC32K, and PF0/PF1 are free.
inline constexpr bool xosc32k = false;

/// Whether a 32.768 kHz crystal oscillates: none is fitted.
inline constexpr bool xosc32k_runs = false;

/// Nothing fitted on PA7: CLKOUT, a TCD's WOD on its DEFAULT route and
/// EVOUTA ALT1 may drive it and be read back as a level.
inline constexpr bool pa7_free = true;

/// CLK_PER may be put on PA7 (CLKOUT): PA7 is free.
inline constexpr bool clkout = pa7_free;

/// A crystal pin whose oscillator did not start may be driven (the
/// pin-check tool's way of showing it).
inline constexpr bool wave_crystal_pins = true;

/// No PC-PE jumpers: PC4..PC7 and PE0..PE3 are separate pads.
inline constexpr bool pc_pe_jumpers = false;

/// THE STANDARD I2C BUS: TWI1 on its default route, PF2 (SDA) / PF3
/// (SCL) - the pads every self-built AVR DA and DB board keeps for I2C,
/// as the console's USART and route below are its standard UART. No
/// program drives them for another purpose by default; the pin-check
/// tool, the hand-soldering check, waves both like every free pin on a
/// board with no device on the bus (i2c_eeprom below).
/// On this board the LED's solder jumper on PF2 is bridged
/// (docs/boards/avr128db48.md: "on PF2 through a solder jumper, bridged
/// on this board"), so a bus here carries the LED and its resistor on SDA
/// until the jumper is opened.
inline constexpr bool i2c_bus = true;
inline constexpr uint8_t i2c_twi = 1;
inline constexpr brio::TwiRoute i2c_route = brio::TwiRoute::def;

/// No device on the standard I2C bus: a program that uses the bus
/// brings its devices, and their pull-ups.
inline constexpr bool i2c_eeprom = false;

/// The PCB also fits a LED on PF2 and a button on PF3 (to ground, the pin
/// pulled up), each through a jumper - on the standard I2C bus's pads, so
/// the bus works with both jumpers open, and a program that drives the
/// LED or reads the button names PF2 or PF3 itself and gives the bus up.
/// While the pin-check tool waves the two pads, a LED whose jumper is in
/// shows PF2's wave, and a button pressed meanwhile shorts PF3's high
/// drive to ground.
inline constexpr bool pf2_led_pf3_button = true;

/// No analog net: PD1, PD6 and PD7 are separate pads.
inline constexpr bool analog_net = false;

/// No resistor from an analog net to ground (0 = none).
inline constexpr uint16_t dac_load_ohms = 0;

/// No capacitor on PD1, PD6 or PD7 (0 nF): a suite that joins them with
/// its own wires joins three bare pads.
inline constexpr uint16_t analog_net_nf = 0;

/// No resistor and no capacitor fitted, so no tolerance either (a board
/// with an analog net states its parts').
inline constexpr uint8_t analog_net_tol_pct = 0;
inline constexpr uint8_t dac_load_tol_pct = 0;

/// The console: USART2 on its ALT1 route, PF4 (TX) / PF5 (RX), to the
/// board's CH340 bridge.
inline constexpr uint8_t console_usart = 2;
inline constexpr brio::UsartRoute console_route = brio::UsartRoute::alt1;

}  // namespace board
