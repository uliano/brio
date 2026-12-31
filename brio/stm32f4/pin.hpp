/*
 * pin.hpp
 *
 * The STM32F4's I/O pins (GPIO, RM0090 ch. 8, RM0390 ch. 7, RM0383 ch. 8):
 * `Pin<'A', 5>` is PA5, `Port<'A'>` its port. The driver is
 * brio/st/gpio_v2.hpp, which the four STM32 families share and where the
 * functions and the contexts that may call them are explained; this header is
 * what the STM32F4 adds to it: the chip's table and the names a program
 * writes. Section numbers here are RM0090's.
 *
 *   using Led = brio::Pin<'A', 5>;
 *   Led::output(false);                     // push-pull, starting low
 *   Led::toggle();
 *   Tx::function(brio::PinFunction::af7);   // USART2_TX, where Tx is PA2
 *
 * THE FACTS OF THIS CHIP (docs/stm32f4/port.md has them whole).
 *
 * 1. There is no BRR: a pin is cleared through the upper half of BSRR
 *    (8.4.7), still one store.
 * 2. The port's clock is RCC_AHB1ENR's GPIOxEN (7.3.10), off at reset. The
 *    read-back that follows the enable is the dummy access ES0206 2.2.7 asks
 *    for.
 * 3. Out of reset a pad is a floating INPUT, not analog (8.4.1), except PA13,
 *    PA14, PA15, PB3 and PB4, the debug port's, in their alternate function.
 *    release() parks a pad in analog, the lowest-power state (8.3.12), which
 *    on this family is not the reset state.
 * 4. Which ports exist is read off the device header
 *    (stm32f4/device_tables.hpp). Which pads of a present port a package
 *    bonds is not tabulated, so nothing refuses a Pin on an unbonded one: it
 *    configures a register nobody wired.
 * 5. No part of this family has a UCPD, so no pad holds a Type-C pull-down.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/gpio_v2.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "util/register.hpp"

namespace brio {

// ---- the table ---------------------------------------------------------------------

/// The chip's table for the GPIO driver (GpioV2Chip in st/gpio_v2.hpp).
struct Stm32f4Gpio {
    using Word = MmioWord;

    static constexpr bool has_brr = false;
    static constexpr bool has_hslvr = false;

    /// The packages' bonded pads were not read, so there is nothing to ask.
    static constexpr bool sel_asks_bonding = false;
    static constexpr bool port_present(char letter) { return gpio_port_present(letter); }
    /// The packages' pads are not tabulated: every pad of a present port.
    static constexpr uint16_t bonded_pads(char letter) {
        return gpio_port_present(letter) ? uint16_t{0xFFFFu} : uint16_t{0};
    }
    /// 8.4.1, 8.4.3 and 8.4.4; port A's OSPEEDR is not the same on every part.
    static constexpr GpioV2Reset reset_state(char letter) {
        switch (letter) {
        case 'A': return {0xA8000000u, gpio_port_a_ospeedr_reset, 0x64000000u};
        case 'B': return {0x00000280u, 0x000000C0u, 0x00000100u};
        default: return {0u, 0u, 0u};
        }
    }

    template <char L>
    [[gnu::always_inline]] static GpioV2Regs::Block<Word>& regs() {
        constexpr uintptr_t base = gpio_port_base(L);
        return block_at<GpioV2Regs::Block<Word>>(base);
    }

    /// RCC_AHB1ENR (7.3.10).
    template <char L>
    static void clock(bool on) { Rcc::io_clock(L, on); }
    template <char L>
    static bool clock() { return Rcc::io_clock(L); }

    /// No part of the family has a UCPD.
    static constexpr uint16_t dead_battery_pads(char) { return 0; }
    template <char L>
    static void release_dead_battery() {}
};
static_assert(GpioV2Chip<Stm32f4Gpio>);

// ---- the names a program writes ----------------------------------------------------

/// Whether this device has GPIO port `letter` at all (the device header's
/// GPIOx_BASE is the authority; stm32f4/device_tables.hpp).
constexpr bool port_exists(char letter) { return gpio_port_present(letter); }

/// The port, the pin, a pin carried by value in an event, a pin and its
/// alternate function in a driver's configuration, and a set of pins
/// (st/gpio_v2.hpp).
template <char L>
using Port = GpioV2Port<Stm32f4Gpio, L>;
template <char L, uint8_t PinNum>
using Pin = GpioV2Pin<Stm32f4Gpio, L, PinNum>;
using PinRef = GpioV2PinRef<Stm32f4Gpio>;
using PinSel = GpioV2PinSel<Stm32f4Gpio>;
template <typename... Pins>
using PinSet = GpioV2PinSet<Pins...>;

} // namespace brio
