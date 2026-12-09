// boards/da48/board.hpp - the self-built REV 1.2 48-pin PCB fitted with
// an AVR128DA48, board type `da48` (docs/boards/avr128da48.md): what is
// fitted on it, as constants a program reads at compile time. The same
// PCB fitted with an AVR64EA48 is another assembly and another board type,
// `ea48`, which is why nothing here can be read off the chip's header: an
// AVR128DA48 says nothing about the oscillator soldered next to it. The
// avrxt build puts this directory on the include path of every app it
// configures for `da48`, and an app writes `#include "board.hpp"`; what a
// board file is and what goes in it is docs/boards/README.md's, "The board
// file".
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
inline constexpr std::string_view type = "da48";

/// Whether this is the board of type `t`: decided at compile time at every
/// optimization level (consteval), so a choice keyed on the board costs
/// no code even where the optimizer folds nothing.
consteval bool is(std::string_view t) { return t == type; }

static_assert(brio::avr_die == brio::AvrDie::avr128da && brio::package_pins == 48,
              "boards/da48: the board carries an AVR128DA48 - the build names another part");

/// The static main clock of the board's HF source. The DA has no crystal
/// oscillator, so the board makes the clock itself - a 24 MHz quartz and
/// two inverters - and feeds it to PA0 as EXTCLK ("EXT CLK OPTS" in the
/// oscillator position); PA1 is then a GPIO. The OSCHF rate behind it,
/// the fallback, is the Clock type's default: the same 24 MHz.
using Clock = brio::Clock<brio::ClockSource::external, 24'000'000>;

/// A 32.768 kHz crystal on PF0/PF1.
inline constexpr bool xosc32k = true;

/// Whether the 32.768 kHz crystal oscillates: it does, started forced on
/// and held by the RTC's request (test_avr_rtc letter 9,
/// docs/avrxt/rtc.md).
inline constexpr bool xosc32k_runs = true;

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

/// THE ANALOG NET: PD1, PD6 (the DAC's output) and PD7 (VREFA) wired
/// together, one net for the DAC-to-ADC and DAC-to-AC loops; a program
/// that drives one of the three drives the net, and a leg that needs one
/// of them as a free digital pad moves elsewhere. The net carries VREFA's
/// decoupling capacitor, 100 nF from PD7 to ground on the REV 1.2 PCB: a
/// pad driving the net charges it, and a DAC step moves it at the
/// buffer's current. The AVR64EA48 board's net is the same.
inline constexpr bool analog_net = true;

/// The resistor from the analog net to ground: the DAC sources it, and a
/// falling step is the resistor's rather than the buffer's weak sink.
inline constexpr uint16_t dac_load_ohms = 10'000;

/// The capacitance on the analog net, in nanofarads: PD7's 100 nF. With
/// dac_load_ohms it is the net's time constant, R C (1 ms nominal), which
/// sets how long a program waits for the net after a DAC step.
inline constexpr uint16_t analog_net_nf = 100;

/// The tolerances a bound on the net's R C takes, in per cent. The two
/// parts' grades are not recorded, so each is taken at the widest of its
/// common grades - 20 % for the ceramic capacitor, 5 % for the resistor;
/// test_avr_analog judges the measured R C against their sum.
inline constexpr uint8_t analog_net_tol_pct = 20;
inline constexpr uint8_t dac_load_tol_pct = 5;

/// The console: USART2 on its ALT1 route, PF4 (TX) / PF5 (RX), to the
/// PCB's isolated CH340B behind its "to UART" solder jumpers.
inline constexpr uint8_t console_usart = 2;
inline constexpr brio::UsartRoute console_route = brio::UsartRoute::alt1;

}  // namespace board
