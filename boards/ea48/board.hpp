// boards/ea48/board.hpp - the self-built REV 1.2 48-pin PCB fitted with
// an AVR64EA48, board type `ea48` (docs/boards/avr64ea48.md): what is
// fitted on it, as constants a program reads at compile time. The same
// PCB fitted with an AVR128DA48 is another assembly and another board
// type, `da48`. The avrxt build puts this directory on the include path
// of every app it configures for `ea48`, and an app writes
// `#include "board.hpp"`; what a board file is and what goes in it is
// docs/boards/README.md's, "The board file".
//
// Constants and type aliases only: nothing here forms code, and nothing
// under brio/ includes it.

#pragma once

#include <stdint.h>

#include "avrxt/clock.hpp"
#include "avrxt/device_tables.hpp"
#include "avrxt/usart.hpp"

#include <string_view>

namespace board {

/// The board type this file describes: the key the build and the bench
/// tool know the assembly by.
inline constexpr std::string_view type = "ea48";

/// Whether this is the board of type `t`: decided at compile time at every
/// optimization level (consteval), so a choice keyed on the board costs
/// no code even where the optimizer folds nothing.
consteval bool is(std::string_view t) { return t == type; }

static_assert(brio::avr_die == brio::AvrDie::avr64ea && brio::package_pins == 48,
              "boards/ea48: the board carries an AVR64EA48 - the build names another part");

/// The static main clock of the board's HF source: a 20 MHz quartz on
/// PA0/PA1 (XOSCHF, "EXT CLK OPTS" in the quartz position), at 5 V - the
/// supply the 20 MHz needs (DS40002443A 35.10.5). The last argument is
/// the OSCHF rate behind it, the fallback: on the AVR EA the OSCCFG fuse's
/// rate, which this board's chip keeps at the factory 0x00, 20 MHz.
using Clock = brio::Clock<brio::ClockSource::crystal, 20'000'000, brio::ClockDiv::div1, 20'000'000>;

/// A 32.768 kHz crystal on PF0/PF1.
inline constexpr bool xosc32k = true;

/// Whether the 32.768 kHz crystal oscillates: on this board it does not.
/// XOSC32K started forced on (64k cycles of start-up, LPMODE off) never
/// sets XOSC32KS within seconds, and an RTC selected onto it never
/// finishes synchronizing CTRLA, where the same RTC on OSC32K does at
/// once (docs/boards/avr64ea48.md). The crystal is fitted, so its pins
/// stay undriven (`xosc32k` above); a program that needs it running reads
/// this fact and declines, and the Ticker runs from OSC32K
/// (RtcClock::preferred() names a crystal only once it runs).
inline constexpr bool xosc32k_runs = false;

/// Nothing fitted on PA7: CLKOUT, a TCD's WOD on its DEFAULT route and
/// EVOUTA ALT1 may drive it and be read back as a level.
inline constexpr bool pa7_free = true;

/// CLK_PER may be put on PA7 (CLKOUT): PA7 is free.
inline constexpr bool clkout = pa7_free;

/// The crystals' pins are never driven on this board, started or not.
inline constexpr bool wave_crystal_pins = false;

/// THE PC-PE JUMPERS: PC4-PE0, PC5-PE1, PC6-PE2 and PC7-PE3 wired (USART1
/// ALT1's pads onto PORTE), each pair ONE net, and PE0..PE3 run on to the
/// partner board; so no program drives both pins of a pair.
inline constexpr bool pc_pe_jumpers = true;

/// No standard I2C bus: PF2/PF3 are TWI1's pads on the AVR DA and DB,
/// and the AVR64EA48 has one TWI, TWI0, whose routes put the host on
/// PA2/PA3, PC2/PC3 or PA0/PA1 and a Dual-mode client on PC2/PC3 or
/// PC6/PC7, never on PORTF (DS40002443A 17.3.6, PORTMUX.TWIROUTEA).
/// So this file states no bus instance and no route: a program that
/// reads board::i2c_twi or board::i2c_route fails to compile here.
inline constexpr bool i2c_bus = false;

/// No I2C EEPROM.
inline constexpr bool i2c_eeprom = false;

/// The PCB fits a LED on PF2 and a button on PF3 (to ground, the pin
/// pulled up), each through a jumper. No app drives the LED or reads the
/// button by default, and one that does names PF2 or PF3 itself; the
/// pin-check tool, the hand-soldering check, waves both pads like every
/// free pin, so a LED whose jumper is in shows PF2's wave, and a button
/// pressed meanwhile shorts PF3's high drive to ground.
inline constexpr bool pf2_led_pf3_button = true;

/// THE ANALOG NET: PD1, PD6 (the DAC's output) and PD7 (VREFA) wired
/// together, one net for the DAC-to-ADC and DAC-to-AC loops; a program
/// that drives one of the three drives the net, and a leg that needs one
/// of them as a free digital pad moves elsewhere. The net carries VREFA's
/// decoupling capacitor, 100 nF from PD7 to ground on the REV 1.2 PCB: a
/// pad driving the net charges it, and a DAC step moves it at the
/// buffer's current.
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
