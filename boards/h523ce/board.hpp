// boards/h523ce/board.hpp - WeAct Studio's STM32H5x3Cx core board V1.0,
// fitted with an STM32H523CET6 (LQFP48), board type `h523ce`
// (docs/boards/weact-h523ce.md): what is fitted on it, as constants a
// program reads at compile time. The stm32h5 build puts this directory on
// the include path of every app it configures for the STM32H523CE, and an
// app writes `#include "board.hpp"`; what a board file is and what goes
// in it is docs/boards/README.md's, "The board file".
//
// THE SOURCE: WeAct's schematic of the V1.0 (the
// WeActStudio.STM32H523CoreBoard repository on GitHub, the CxTx
// schematic), and DS14540 for the package.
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
inline constexpr std::string_view type = "h523ce";

/// Whether this is the board of type `t`: decided at compile time at every
/// optimization level (consteval), so a choice keyed on the board costs no
/// code even where the optimizer folds nothing.
consteval bool is(std::string_view t) { return t == type; }

#if !defined(STM32H523xx)
#error "boards/h523ce: the board carries an STM32H523 - the build names another part"
#endif
static_assert(brio::package == brio::Package::lqfp48,
              "boards/h523ce: the board carries the LQFP48 package - the build names another");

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

/// The blue user LED on PC13, its anode on 3.3 V through 5.1 kOhm: lit by
/// a LOW pad: PC13 sinks the current, and a backup-domain pad must never
/// source one (DS14540 table 13, note 2; stm32h5/pin.hpp, fact 5). On
/// this package the LSE may be disturbed while PC13 toggles (ES0621
/// 2.2.1): a measurement against the LSE is taken with the LED still.
using Led = brio::Pin<'C', 13>;
inline constexpr bool led_active_high = false;

/// The user key on PA0, to ground through 330 Ohm: pressed reads LOW, and
/// nothing holds the pad high when released, so a program enables the
/// pad's pull-up (`Key::input(brio::PinPull::up)`). PA0 is also WKUP1.
using Key = brio::Pin<'A', 0>;
inline constexpr bool key_pressed_high = false;
inline constexpr brio::PinPull key_pull = brio::PinPull::up;

/// The console: USART1 on PA9 (TX) and PA10 (RX), AF7 (DS14540 table 14),
/// which the bench wires to the ST-LINK's virtual COM port - the probe's
/// port is the console at the host.
inline constexpr uint8_t console_usart = 1;
inline constexpr brio::PinSel console_tx{'A', 9, brio::PinFunction::af7};
inline constexpr brio::PinSel console_rx{'A', 10, brio::PinFunction::af7};

/// VREF+: the LQFP48 bonds it to VDDA inside the package (DS14540's
/// VDDA/VREF+, pin 9, fed from 3.3 V through a ferrite on the board), so
/// the converters' reference is the board's 3.3 V and VREFBUF must stay
/// off (stm32h5/vref.hpp refuses every buffer mode on this package, and on
/// this word).
inline constexpr brio::VrefPlus vref_plus = brio::VrefPlus::tied_to_vdda;

/// The BOOT0 key, to 3.3 V with a 10 kOhm pull-down: the system boots from
/// the user flash unless the key is held at reset. Not a GPIO.
inline constexpr bool has_boot0_key = true;

/// The USB-C connector on PA11/PA12 (with the CC lines' 5.1 kOhm to
/// ground), and an unpopulated footprint for a W25Qxx SPI flash on PA4
/// (select), PA5, PA6 and PA7 - SPI1's pads: no part is fitted, so the
/// pads are free. No microSD socket.
inline constexpr bool has_microsd = false;
inline constexpr bool has_usb_c = true;

/// The pair's I2C wiring: PB6 (SCL) and PB7 (SDA) pulled up to one board's
/// 3.3 V by resistors on the bus - not on the board, a fact of the pair's
/// wires, stated here so that every program on the pair (the I2C and power
/// suites, `twi_peer`) derives its bus figures from one number.
inline constexpr uint32_t i2c_pair_pullup_ohm = 1'500u;

/// The pair's partner: the implementation of the bench protocols' peer
/// (spi_link.hpp, twi_link.hpp, usart_link.hpp under avrxt/src/apps) that
/// the far board of this board's two-board letters runs, by the kind those
/// protocols allocate in Ident::version's high byte - 0x03, the STM32G0
/// peer, run by the STM32G0B1CB. The board's pairing, like its pads a
/// board fact: the two-board letters read it to decide at compile time which
/// legs the partner's silicon can serve and whose clocks their bounds are
/// derived from.
inline constexpr uint8_t pair_peer_kind = 0x03u;

}  // namespace board
