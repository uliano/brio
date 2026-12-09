// boards/db64/board.hpp - the self-built 64-pin PCB fitted with an
// AVR128DB64, board type `db64` (docs/boards/avr128db64.md): what is
// fitted on it, as constants a program reads at compile time. The avrxt
// build puts this directory on the include path of every app it
// configures for `db64`, and an app writes `#include "board.hpp"`; what a
// board file is and what goes in it is docs/boards/README.md's, "The
// board file".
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
inline constexpr std::string_view type = "db64";

/// Whether this is the board of type `t`: decided at compile time at every
/// optimization level (consteval), so a choice keyed on the board costs
/// no code even where the optimizer folds nothing.
consteval bool is(std::string_view t) { return t == type; }

static_assert(brio::avr_die == brio::AvrDie::avr128db && brio::package_pins == 64,
              "boards/db64: the board carries an AVR128DB64 - the build names another part");

/// The static main clock of the board's HF source: a 24 MHz crystal on
/// PA0/PA1 (XOSCHF, the HF clock's solder jumpers in the crystal
/// position), so those two pins are not GPIOs. The OSCHF rate behind it,
/// the fallback, is the Clock type's default: the same 24 MHz.
using Clock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;

/// A 32.768 kHz crystal on PF0/PF1.
inline constexpr bool xosc32k = true;

/// Whether the 32.768 kHz crystal oscillates: not yet measured on this
/// board, so a program that needs it running declines, and the Ticker
/// runs from OSC32K (RtcClock::preferred() names a crystal only once it
/// runs).
inline constexpr bool xosc32k_runs = false;

/// Nothing fitted on PA7: CLKOUT, a TCD's WOD on its DEFAULT route and
/// EVOUTA ALT1 may drive it and be read back as a level.
inline constexpr bool pa7_free = true;

/// CLK_PER may be put on PA7 (CLKOUT): PA7 is free.
inline constexpr bool clkout = pa7_free;

/// The crystals' pins are never driven, started or not: both crystals
/// are fitted, and a pin-check tool that drives a crystal pin whose
/// oscillator did not start would load the crystal it is checking. The
/// banner says whether each oscillator runs.
inline constexpr bool wave_crystal_pins = false;

/// THE STANDARD I2C BUS: TWI1 on its default route, PF2 (SDA) / PF3
/// (SCL) - the pads every self-built AVR DA and DB board keeps for I2C,
/// as the console's USART and route below are its standard UART. On this
/// board the bus is wired straight to the EEPROM below, with 1.8 kOhm
/// pull-ups to VDD that also reach the pin headers.
inline constexpr bool i2c_bus = true;
inline constexpr uint8_t i2c_twi = 1;
inline constexpr brio::TwiRoute i2c_route = brio::TwiRoute::def;

/// THE I2C EEPROM on the standard bus: a CAT24C256 (U8; 32 KB, 64-byte
/// pages, two address bytes), its address links unfitted, so it answers
/// at 0x50 (a scan finds it there, alone on the bus), and its write
/// protect pin open, so writes are enabled; the organization and the
/// address are onsemi's CAT24C256/D, Rev. 16 (docs/boards/avr128db64.md).
inline constexpr bool i2c_eeprom = true;
inline constexpr uint8_t i2c_eeprom_address = 0x50;
inline constexpr uint32_t i2c_eeprom_bytes = 32'768;
inline constexpr uint8_t i2c_eeprom_page_bytes = 64;

/// No LED and no button on PF2/PF3: the design's LED and button options
/// are jumpered elsewhere, and PF2/PF3 carry the bus alone.
inline constexpr bool pf2_led_pf3_button = false;

/// No PC-PE jumpers: PC4..PC7 and PE0..PE3 are separate pads.
inline constexpr bool pc_pe_jumpers = false;

/// No analog net: PD1, PD6 and PD7 are separate pads. PD7 (VREFA)
/// carries the reference's 100 nF to ground on this PCB.
inline constexpr bool analog_net = false;

/// No resistor from an analog net to ground (0 = none).
inline constexpr uint16_t dac_load_ohms = 0;

/// The console: USART2 on its ALT1 route, PF4 (TX) / PF5 (RX), to the
/// board's CH340B behind a digital isolator.
inline constexpr uint8_t console_usart = 2;
inline constexpr brio::UsartRoute console_route = brio::UsartRoute::alt1;

}  // namespace board
