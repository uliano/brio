// boards/g0b1cb/board.hpp - WeAct Studio's STM32G0B1 core board V1.0,
// fitted with an STM32G0B1CBT6 (LQFP48, the general-purpose pinout), board
// type `g0b1cb` (docs/boards/weact-g0b1cb.md): what is fitted on it, as
// constants a program reads at compile time. The stm32g0 build puts this
// directory on the include path of every app it configures for the
// STM32G0B1CB, and an app writes `#include "board.hpp"`; what a board file
// is and what goes in it is docs/boards/README.md's, "The board file".
//
// THE SOURCE: WeAct's schematic of the V1.0 (the
// WeActStudio.STM32G0B1CoreBoard repository on GitHub). The stratum's
// suites exercise the console's route, the LSE crystal, the key's pad
// (read floating with the key released) and the LED's pad on this board
// (docs/stm32g0/README.md, "The WeAct STM32G0B1CB"); the HSE crystal, a
// key press, the LED itself and the resistor values are the schematic's
// alone.
//
// Constants and type aliases only: nothing here forms code, and nothing
// under brio/ includes it.

#pragma once

#include <stdint.h>

#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/pin.hpp"

#include <string_view>

namespace board {

/// The board type this file describes: the key the build and the bench
/// tool know the assembly by.
inline constexpr std::string_view type = "g0b1cb";

/// Whether this is the board of type `t`: decided at compile time at every
/// optimization level (consteval), so a choice keyed on the board costs no
/// code even where the optimizer folds nothing.
consteval bool is(std::string_view t) { return t == type; }

#if !defined(STM32G0B1xx)
#error "boards/g0b1cb: the board carries an STM32G0B1 - the build names another part"
#endif
static_assert(brio::package == brio::Package::lqfp48,
              "boards/g0b1cb: the board carries the LQFP48 package - the build names another");
static_assert(brio::flash_part_kb == 128u,
              "boards/g0b1cb: the board carries the 128 KB part, one flash bank - the build names another");

/// The HSE: an 8 MHz crystal on PF0/PF1, so those two pads are not GPIOs.
/// Fitted, and not driven by this stratum: stm32g0/clock.hpp has no HSE
/// root yet (docs/stm32g0/clock.md, "Not covered yet"), so every clock of
/// this board runs from the HSI16.
inline constexpr uint32_t hse_hz = 8'000'000u;
inline constexpr bool hse_crystal = true;

/// The LSE: a 32.768 kHz crystal on PC14/PC15, so those two pads are not
/// GPIOs either.
inline constexpr bool has_lse_crystal = true;
inline constexpr uint32_t lse_hz = 32'768u;

/// The board's clock: the HSI16 through the PLL to the part's 64 MHz
/// ceiling, the crystal unused (above).
using Clock = brio::Clock<brio::ClockSource::pll, 64'000'000>;

/// The blue user LED on PC6, lit by a high pad: 5.1 kOhm to its anode,
/// its cathode to ground.
using Led = brio::Pin<'C', 6>;
inline constexpr bool led_active_high = true;

/// The user key on PC13, wired to the 3.3 V rail through 330 Ohm: pressed
/// reads HIGH, and nothing holds the pad low when released, so a program
/// enables the pad's pull-down (`Key::input(brio::PinPull::down)`).
using Key = brio::Pin<'C', 13>;
inline constexpr bool key_pressed_high = true;
inline constexpr brio::PinPull key_pull = brio::PinPull::down;

/// The console: USART2 on PA2 (TX) and PA3 (RX), AF1 (DS13560 table 13),
/// the Nucleo-64's route. The board has no serial bridge of its own: the
/// header pins are wired to a probe's virtual COM port.
inline constexpr uint8_t console_usart = 2;
inline constexpr brio::PinSel console_tx{'A', 2, brio::PinFunction::af1};
inline constexpr brio::PinSel console_rx{'A', 3, brio::PinFunction::af1};

/// VREF+ has a pin of its own on this package (DS13560 table 12, LQFP48
/// pin 5), and the board feeds it from the 3.3 V rail through a ferrite
/// bead: the pin is not free, and the reference buffer must not drive it.
/// A program hands this fact to `brio::Vref::enable()` as
/// `board_vref_pin_is_free`, which refuses while it is false.
inline constexpr bool vref_plus_pin_free = false;

/// The BOOT0 key on PA14-BOOT0, which a 10 kOhm resistor pulls to ground.
/// The pin counts only while FLASH_OPTR's nBOOT_SEL (bit 24) is 0: then
/// the key held at reset boots ST's boot loader (with nBOOT1, bit 25, at
/// 1; at 0 it boots the SRAM), and the user flash boots otherwise. With
/// nBOOT_SEL at 1, its factory value (RM0444 table 17), the pin is ignored
/// and the nBOOT0 option bit decides (RM0444 2.5, table 8, and 3.7.8).
/// PA14 is also SWCLK.
inline constexpr bool has_boot0_key = true;

/// The USB-C connector on PA11/PA12 (its CC lines pulled down by 5.1 kOhm
/// each, a sink), with no driver in this stratum yet. PA11 and PA12 reach
/// no header pin, and PA13 and PA14 only the four-pin SWD header.
inline constexpr bool has_usb_c = true;

/// The pair's partner: the implementation of the bench protocols' peer
/// (spi_link.hpp, twi_link.hpp, usart_link.hpp under avrxt/src/apps) that
/// the far board of this board's two-board letters runs, by the kind those
/// protocols allocate in Ident::version's high byte - 0x0A, the STM32H5
/// peer, run by the STM32H523CE. The board's pairing, like its pads a
/// board fact: the two-board letters read it to decide at compile time which
/// legs the partner's silicon can serve and whose clocks their bounds are
/// derived from.
inline constexpr uint8_t pair_peer_kind = 0x0Au;

}  // namespace board
