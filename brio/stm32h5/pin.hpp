/*
 * pin.hpp
 *
 * The STM32H5's I/O pins (GPIO, RM0481 ch. 13): `Pin<'B', 2>` is PB2,
 * `Port<'B'>` its port. The driver is brio/st/gpio_v2.hpp, which the four
 * STM32 families share and where the functions and the contexts that may
 * call them are explained; this header is what the STM32H5 adds to it: the
 * chip's table and the names a program writes.
 *
 *   using Led = brio::Pin<'B', 2>;
 *   Led::output(false);                     // push-pull, starting low
 *   Led::toggle();
 *   Tx::function(brio::PinFunction::af7);   // USART1_TX, where Tx is PA9
 *
 * THE FACTS OF THIS CHIP (docs/stm32h5/port.md has them whole).
 *
 * 1. The port's clock is RCC_AHB2ENR's GPIOxEN (11.8.27), off at reset, and
 *    "when the peripheral clock is not active, read or write accesses to the
 *    peripheral registers are not supported" (11.4.16).
 * 2. Out of reset every pad is analog except the debug port's: PA13 (SWDIO),
 *    PA14 (SWCLK), PA15 (JTDI), PB3 (JTDO/SWO) and PB4 (NJTRST) are in their
 *    alternate function (13.3.1).
 * 3. The alternate function numbers are the data sheet's: DS14258 tables 15
 *    and 16, DS14540 tables 14 and 15.
 * 4. THE PACKAGE decides which pads exist, finer than the port. The build
 *    names it (stm32h5/device_tables.hpp), and a Pin on a pad the package
 *    has not got is refused at compile time: a pad it does not bond is
 *    "configured as an output tied to VSS" (DS14258 table 14, note 2;
 *    DS14540 table 13, note 1), and a register write to one would succeed
 *    and drive nothing.
 * 5. PC13, PC14 and PC15 are supplied through the backup domain's power
 *    switch, which sinks little: as outputs they run at 2 MHz at most into
 *    30 pF and must never source current, an LED's for one (DS14258 table
 *    14, note 3; DS14540 table 13, note 2). Nothing here refuses them.
 * 6. Two pads can come out of a reset holding a Type-C pull-down. PB13 and
 *    PB14 are UCPD1's CC1 and CC2, and after every reset the "dead battery"
 *    behaviour is enabled, which "may have a pull-down effect" on them
 *    (10.11.10), until PWR_UCPDR.UCPD_DBDIS is set. The driver's configuring
 *    functions set it first on those two pads. The bit acts on both, so
 *    configuring PB13 releases PB14 too; a system reset clears it. On a
 *    board that takes its supply from a Type-C source through this very
 *    pull-down, configuring EITHER pad cuts the supply (docs/stm32h5/port.md,
 *    "A board powered from its Type-C port resets in a loop").
 *
 * WHAT THE RELEASE ADDS TO THE CONTEXT RULE. A configuring function on PB13
 * or PB14 reads PWR_UCPDR, which needs no clock gate, and writes it only
 * while UCPD_DBDIS is clear; after the first it writes nothing. Nothing else
 * in brio writes the register. What a race can lose is a program's own write
 * of it against a release in another context: whichever store comes last
 * stands. So such a write, like the first configuring call on PB13 or PB14,
 * is made in main context.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/gpio_v2.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "util/register.hpp"

namespace brio {

// ---- the dead-battery release ------------------------------------------------------

/// See that PWR_UCPDR.UCPD_DBDIS (stm32h5/device_tables.hpp's
/// ucpd_dead_battery_bit) stands set: the dead-battery pull-down
/// behaviour leaves PB13 and PB14 (RM0481 10.11.10). The register sits
/// in PWR, which is always clocked. The bit is READ first, and where it
/// stands nothing is written; where it is clear it is set, the value
/// read written back with the bit. So after the first configuring verb
/// a later one costs a load and a branch and writes nothing (fact 6
/// says what that buys). Called only where ucpd_dead_battery_bit is
/// not 0.
inline void ucpd_dead_battery_disable() {
    volatile uint32_t& ucpdr = *reinterpret_cast<volatile uint32_t*>(ucpd_dead_battery_register);
    const uint32_t now = ucpdr;
    if ((now & ucpd_dead_battery_bit) == 0u) {
        ucpdr = now | ucpd_dead_battery_bit;
    }
}

// ---- the table ---------------------------------------------------------------------

/// The chip's table for the GPIO driver (GpioV2Chip in st/gpio_v2.hpp).
struct Stm32h5Gpio {
    using Word = MmioWord;

    static constexpr bool has_brr = true;
    static constexpr bool has_hslvr = true;

    /// The drivers above ask PinSel::valid() for the bonding, and refuse a host
    /// on pads this package has not got.
    static constexpr bool sel_asks_bonding = true;
    static constexpr bool port_present(char letter) { return gpio_port_present(letter); }
    static constexpr uint16_t bonded_pads(char letter) { return package_port_pads(letter); }
    /// 13.4.1, 13.4.3 and 13.4.4; STM32H523 and STM32H533 have a value of
    /// their own for GPIOB_MODER. port I has twelve pads.
    static constexpr GpioV2Reset reset_state(char letter) {
        switch (letter) {
        case 'A': return {0xABFFFFFFu, 0x0C000000u, 0x64000000u};
        case 'B': return {expected_dev_id == 0x478u ? 0xFF3FFEBFu : 0xFFFFFEBFu, 0x000000C0u, 0x00000100u};
        case 'I': return {0x00FFFFFFu, 0u, 0u};
        default: return {0xFFFFFFFFu, 0u, 0u};
        }
    }

    template <char L>
    [[gnu::always_inline]] static GpioV2Regs::Block<Word>& regs() {
        constexpr uintptr_t base = gpio_port_base(L);
        return block_at<GpioV2Regs::Block<Word>>(base);
    }

    /// RCC_AHB2ENR (11.8.27).
    template <char L>
    static void clock(bool on) { Rcc::ahb2_clock(gpio_port_enable_bit(L), on); }
    template <char L>
    static bool clock() { return Rcc::ahb2_clock(gpio_port_enable_bit(L)); }

    /// Fact 6. Called by the driver for a port that has such pads alone.
    static constexpr uint16_t dead_battery_pads(char letter) { return ucpd_dead_battery_pads(letter); }
    template <char L>
    static void release_dead_battery() {
        ucpd_dead_battery_disable();
    }
};
static_assert(GpioV2Chip<Stm32h5Gpio>);

// ---- the names a program writes ----------------------------------------------------

/// Whether this device has GPIO port `letter` at all (the device header's
/// GPIOx_BASE is the authority; stm32h5/device_tables.hpp).
constexpr bool port_exists(char letter) { return gpio_port_present(letter); }

/// The port, the pin, a pin carried by value in an event, a pin and its
/// alternate function in a driver's configuration, and a set of pins
/// (st/gpio_v2.hpp).
template <char L>
using Port = GpioV2Port<Stm32h5Gpio, L>;
template <char L, uint8_t PinNum>
using Pin = GpioV2Pin<Stm32h5Gpio, L, PinNum>;
using PinRef = GpioV2PinRef<Stm32h5Gpio>;
using PinSel = GpioV2PinSel<Stm32h5Gpio>;
template <typename... Pins>
using PinSet = GpioV2PinSet<Pins...>;

/**
 * The explicit release, for a pad no verb configures.
 *
 * Every configuring verb releases the pull-down of the pad it
 * configures (fact 6). This verb is for the program that wants it gone
 * from PB13 or PB14 while it does NOT configure them - left analog, their
 * reset state. It sets PWR_UCPDR.UCPD_DBDIS and answers whether the bit
 * reads back set; false, and nothing written, on a part whose header has
 * no UCPD. The option bit USBPD_DIS (FLASH_OPTSR2, programmed through
 * RM0481 7.11.24 and read back in 7.11.23) is a second switch, kept
 * across resets and power-ons until the option bytes are programmed
 * again, that stops the behaviour on CC1 (PB13) alone; this stratum
 * reads and writes no option byte for it.
 *
 * The verb lives with the pads because this stratum has no UCPD driver.
 * The day one is built, the UCPD's own sequence takes these pads - its
 * Rd or Rp programmed BEFORE the bit is set, RM0481 62.4.6 - and the
 * release moves there (docs/stm32h5/port.md, "Not covered yet").
 */
inline bool ucpd_dead_battery_release() {
    if constexpr (ucpd_dead_battery_bit == 0u) {
        return false;
    } else {
        ucpd_dead_battery_disable();
        return (*reinterpret_cast<volatile uint32_t*>(ucpd_dead_battery_register) & ucpd_dead_battery_bit) != 0u;
    }
}

} // namespace brio
