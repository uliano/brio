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
#include "devices/eeprom24_parts.hpp"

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

/// Whether the 32.768 kHz crystal oscillates: it does, measured by its
/// status bit (CLKCTRL.MCLKSTATUS.XOSC32KS) set within the pin-check
/// tool's wait (docs/boards/avr128db64.md).
inline constexpr bool xosc32k_runs = true;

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

/// THE I2C EEPROM on the standard bus: a CAT24C256 (U8), its address
/// links unfitted, so it answers at 0x50 (a scan finds it there, alone on
/// the bus), and its write protect pin open, so writes are enabled; the
/// address is onsemi's CAT24C256/D, Rev. 16 (docs/boards/avr128db64.md).
/// `I2cEeprom` states the device as the driver of devices/eeprom24.hpp
/// takes it, one name: the part as its traits type, whose constants are its
/// size, page, address bytes, write cycle and clock ceiling
/// (devices/eeprom24_parts.hpp), and the address.
inline constexpr bool i2c_eeprom = true;
struct I2cEeprom {
    using Part = brio::Cat24c256;
    static constexpr uint8_t address = 0x50;
};

/// No PC-PE jumpers: PC4..PC7 and PE0..PE3 are separate pads.
inline constexpr bool pc_pe_jumpers = false;

/// THE ANALOG NET: PD1, PD6 (the DAC's output) and PD7 (VREFA) wired
/// together - flying wires PD1-PD7 and PD6-PD7 - one net for the
/// DAC-to-ADC and DAC-to-AC loops; a program that drives one of the three
/// drives the net, and a leg that needs one of them as a free digital pad
/// moves elsewhere. The net carries VREFA's decoupling capacitor, 100 nF
/// from PD7 to ground on this PCB: a pad driving the net charges it, and
/// a DAC step moves it at the buffer's current.
inline constexpr bool analog_net = true;

/// The resistor from the analog net to ground, 10 kOhm from PD6: the DAC
/// sources it, and a falling step is the resistor's rather than the
/// buffer's weak sink.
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
/// board's CH340B behind a digital isolator.
inline constexpr uint8_t console_usart = 2;
inline constexpr brio::UsartRoute console_route = brio::UsartRoute::alt1;

/// The USERROW carries a board label (avrxt/userrow.hpp's board_id(),
/// docs/avrxt/userrow.md): provisioning written once over UPDI, which
/// every suite's banner prints and test_avr_nvm letter a judges - present,
/// and equal to `userrow_text`, the label this assembly carries (one board
/// of its type on the bench, so the type's file can name it).
inline constexpr bool userrow_label = true;
inline constexpr char userrow_text[] = "brio-c";

}  // namespace board
