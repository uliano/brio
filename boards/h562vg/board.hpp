// boards/h562vg/board.hpp - WeAct Studio's STM32H5 100-pin core board V1.1,
// fitted with an STM32H562VGT6 (LQFP100), board type `h562vg`
// (docs/boards/weact-h562vg.md): what is fitted on it, as constants a
// program reads at compile time. The stm32h5 build puts this directory on
// the include path of every app it configures for the STM32H562VG, and an
// app writes `#include "board.hpp"`; what a board file is and what goes
// in it is docs/boards/README.md's, "The board file".
//
// THE SOURCE: WeAct's schematic of the V1.0 (the
// WeActStudio.STM32H5_100Pin_CoreBoard repository on GitHub, which holds
// no drawing of the V1.1 the bench carries), checked against the board
// where the bench can see it (the crystals' rates, the LED, the console's
// route through the probe).
//
// Constants and type aliases only: nothing here forms code, and nothing
// under brio/ includes it.

#pragma once

#include <stdint.h>

#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/vref.hpp"

#include <string_view>

namespace board {

/// The board type this file describes: the key the build and the bench
/// tool know the assembly by.
inline constexpr std::string_view type = "h562vg";

/// Whether this is the board of type `t`: decided at compile time at every
/// optimization level (consteval), so a choice keyed on the board costs no
/// code even where the optimizer folds nothing.
consteval bool is(std::string_view t) { return t == type; }

#if !defined(STM32H562xx)
#error "boards/h562vg: the board carries an STM32H562 - the build names another part"
#endif
static_assert(brio::package == brio::Package::lqfp100,
              "boards/h562vg: the board carries the LQFP100 package - the build names another");

/// The HSE: an 8 MHz crystal on PH0/PH1, so those two pads are not GPIOs.
inline constexpr uint32_t hse_hz = 8'000'000u;
inline constexpr bool hse_crystal = true;

/// The LSE: a 32.768 kHz crystal on PC14/PC15, so those two pads are not
/// GPIOs either.
inline constexpr bool has_lse_crystal = true;
inline constexpr uint32_t lse_hz = 32'768u;

/// The board's clock at the part's ceiling: PLL1 from the crystal to
/// 250 MHz (stm32h5/clock.hpp: M = 2, N = 125, P = 2).
using Clock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, hse_hz>;

/// The blue user LED on PB2, lit by a high pad: 5.1 kOhm to ground (and
/// PB2 has a further 10 kOhm to ground on the board).
using Led = brio::Pin<'B', 2>;
inline constexpr bool led_active_high = true;

/// The user key on PC13, wired to the 3.3 V rail through 330 Ohm: pressed
/// reads HIGH, and nothing holds the pad low when released, so a program
/// enables the pad's pull-down (`Key::input(brio::PinPull::down)`).
/// PC13 is one of the backup domain's weak pads (stm32h5/pin.hpp, fact 5),
/// and on this package the LSE may be disturbed while it toggles (ES0565
/// 2.2.1): a measurement against the LSE is taken with the key untouched.
using Key = brio::Pin<'C', 13>;
inline constexpr bool key_pressed_high = true;
inline constexpr brio::PinPull key_pull = brio::PinPull::down;

/// The console: USART1 on PA9 (TX) and PA10 (RX), AF7 (DS14258 table 15),
/// which the board brings to the header the WeAct MiniDebug probe plugs
/// into - the probe's own virtual COM port is the console at the host.
inline constexpr uint8_t console_usart = 1;
inline constexpr brio::PinSel console_tx{'A', 9, brio::PinFunction::af7};
inline constexpr brio::PinSel console_rx{'A', 10, brio::PinFunction::af7};

/// VREF+: fed from VDDA through 47 Ohm on the board, so the converters'
/// reference is the board's 3.3 V analog supply and VREFBUF must stay off -
/// its buffer, or its pull-down, would fight the supply through the
/// resistor (stm32h5/vref.hpp refuses every buffer mode on this word).
inline constexpr brio::VrefPlus vref_plus = brio::VrefPlus::tied_to_vdda;

/// The BOOT0 key, with a 10 kOhm pull-down: the system boots from the user
/// flash unless the key is held at reset. Not a GPIO.
inline constexpr bool has_boot0_key = true;

/// The microSD socket on SDMMC1 and the USB-C connector on PA11/PA12: on
/// the board, with no driver in this stratum yet.
inline constexpr bool has_microsd = true;
inline constexpr bool has_usb_c = true;

/// The pair's I2C wiring: PB6 (SCL) and PB7 (SDA) pulled up to one board's
/// 3.3 V by 1.5 kOhm resistors on the bus - not on the board, a fact of the
/// pair's wires, stated here so that every program on the pair (the I2C and
/// power suites, `twi_peer`) derives its bus figures from one number.
inline constexpr uint32_t i2c_pair_pullup_ohm = 1'500u;

/// The pair's partner: the implementation of the bench protocols' peer
/// (spi_link.hpp, twi_link.hpp, usart_link.hpp under avrxt/src/apps) that
/// the far board of this board's two-board letters runs, by the kind those
/// protocols allocate in Ident::version's high byte - 0x0A, the STM32H5
/// peer, run by the other STM32H562. The board's pairing, like its pads
/// a board fact: the two-board letters read it to decide at compile time which
/// legs the partner's silicon can serve and whose clocks their bounds are
/// derived from.
inline constexpr uint8_t pair_peer_kind = 0x0Au;

}  // namespace board
