/*
 * pin.hpp
 *
 * The STM32G0's I/O pins (GPIO, RM0444 ch. 7): `Pin<'A', 5>` is PA5,
 * `Port<'A'>` its port. The driver is brio/st/gpio_v2.hpp, which the four
 * STM32 families share and where the functions and the contexts that may
 * call them are explained; this header is what the STM32G0 adds to it: the
 * chip's table and the names a program writes.
 *
 *   using Led = brio::Pin<'A', 5>;
 *   Led::output(false);                     // push-pull, starting low
 *   Led::toggle();
 *   Tx::function(brio::PinFunction::af1);   // USART2_TX, where Tx is PA2
 *
 * THE FACTS OF THIS CHIP (docs/stm32g0/port.md has them whole).
 *
 * 1. The port's clock is RCC_IOPENR's GPIOxEN, off at reset (5.2.17).
 * 2. Out of reset every pad is analog except PA13 (SWDIO) and PA14 (SWCLK),
 *    in their alternate function (7.3.1).
 * 3. THE PACKAGE decides which pads exist, finer than the port. The ports are
 *    the device header's: A, B, C, D and F on every part, E on the G0B1 and
 *    G0C1 alone. The pads are the package's, which the build names
 *    (stm32g0/cmake/stm32g0-parts.cmake), and a Pin on a pad it does not bond
 *    is refused at compile time - PC0 on the 48-pin G0B1, PB10 on the 32-pin
 *    G031 - where it would configure a register nobody wired. A build that
 *    names no package is checked at the port level alone.
 * 4. Four pads come out of a power-on holding a Type-C pull-down. On a part
 *    with a UCPD (the G071, G081, G0B1 and G0C1) PA8 and PB15 are UCPD1's CC1
 *    and CC2, PD0 and PD2 UCPD2's, and a "dead battery" resistor is connected
 *    to them "upon power on" (8.1.1), a few kilohms against the tens of
 *    kilohms of the port's own pull, until SYSCFG_CFGR1's strobe bit of the
 *    instance lets go of it. The driver's configuring functions write that
 *    strobe first on those pads. It acts on the instance, so configuring PA8
 *    releases PB15 too, and PD0 releases PD2. A power-on connects a released
 *    pull-down again and a system reset does not (docs/stm32g0/port.md,
 *    "Bench findings"). On a board that takes its supply from a Type-C source
 *    through this very pull-down, configuring ANY pad of the instance cuts
 *    the supply (the same page, "A board powered from its Type-C port resets
 *    in a loop").
 *
 * A verb on one of the four dead-battery pads (fact 4) also WRITES two
 * shared registers, at every call - the strobe is write-only, so there
 * is nothing to read first: RCC_APBENR2, SYSCFG's clock gate opened by a
 * read-modify-write with its read-back, and SYSCFG_CFGR1, the instance's
 * strobe set by a read-modify-write. Who else writes them: APBENR2 is the
 * clock gate of every driver on it (TIM1, TIM14 to TIM17, SPI1, USART1,
 * the ADC, each from its init(), and SYSCFG's own gate from vref.hpp,
 * comp.hpp, irtim.hpp and the I2C hosts' Fm+ verbs); CFGR1's other fields
 * are irtim.hpp's and the I2C hosts' Fm+ drive bits - all from main
 * context, and no brio handler body writes either register. What a race
 * loses: the strobe bits read 0, so a write-back of CFGR1 writes them as
 * 0, which does nothing, and no write-back undoes a release. Once
 * SYSCFGEN stands - after the first release, and nothing in brio clears
 * it - a release in a handler writes back to both registers what it read
 * (the strobe aside), so a main-context read-modify-write it lands inside
 * keeps its own result and nothing is lost. Before that, a handler's
 * FIRST release landing inside main's read-modify-write of APBENR2 (a
 * driver's init()) has SYSCFGEN cleared again by main's stale store - the
 * strobe written and the pull-down released all the same, the gate opened
 * again by the next release. And a handler's write of either register
 * landing inside a main-context release is undone by the release's
 * store. So the first configuring verb on a block's pad is made in main
 * context, as every driver's init() makes it.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/gpio_v2.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "util/register.hpp"

namespace brio {

// ---- the dead-battery release ------------------------------------------------------

/// Set SYSCFG_CFGR1's UCPD strobe `bit` (stm32g0/device_tables.hpp's
/// ucpd_strobe_bit()): with the UCPD disabled - always, in this stratum -
/// it lets go of the instance's two dead-battery pull-downs (8.1.1). It
/// opens SYSCFG's clock gate first, since the register is behind it
/// (5.2.17), and leaves it open, as vref.hpp's init() does. A
/// read-modify-write of CFGR1, so configuration time, like the verbs that
/// call it. The strobe bits are write-only: they read back nothing, and
/// writing them as 0 in a later read-modify-write does nothing.
inline void ucpd_strobe(uint32_t bit) {
    Rcc::apb2_clock(RCC_APBENR2_SYSCFGEN, true);
    SYSCFG->CFGR1 = SYSCFG->CFGR1 | bit;
}

// ---- the table ---------------------------------------------------------------------

/// The chip's table for the GPIO driver (GpioV2Chip in st/gpio_v2.hpp).
struct Stm32g0Gpio {
    using Word = MmioWord;

    static constexpr bool has_brr = true;
    static constexpr bool has_hslvr = false;

    /// An unbonded pad is refused where a driver forms its Pin.
    static constexpr bool sel_asks_bonding = false;
    static constexpr bool port_present(char letter) { return gpio_port_present(letter); }
    static constexpr uint16_t bonded_pads(char letter) { return package_port_pads(letter); }
    /// 7.5.1, 7.5.3 and 7.5.4.
    static constexpr GpioV2Reset reset_state(char letter) {
        return letter == 'A' ? GpioV2Reset{0xEBFFFFFFu, 0x0C000000u, 0x24000000u}
                             : GpioV2Reset{0xFFFFFFFFu, 0u, 0u};
    }

    template <char L>
    [[gnu::always_inline]] static GpioV2Regs::Block<Word>& regs() {
        constexpr uintptr_t base = gpio_port_base(L);
        return block_at<GpioV2Regs::Block<Word>>(base);
    }

    /// RCC_IOPENR (5.2.17).
    template <char L>
    static void clock(bool on) { Rcc::io_clock(L, on); }
    template <char L>
    static bool clock() { return Rcc::io_clock(L); }

    /// Fact 4. Called by the driver for a port that has such pads alone.
    static constexpr uint16_t dead_battery_pads(char letter) { return ucpd_dead_battery_pads(letter); }
    template <char L>
    static void release_dead_battery() {
        ucpd_strobe(ucpd_strobe_bit(ucpd_dead_battery_instance(L)));
    }
};
static_assert(GpioV2Chip<Stm32g0Gpio>);

// ---- the names a program writes ----------------------------------------------------

/// Whether this device has GPIO port `letter` at all (the device header's
/// GPIOx_BASE is the authority; stm32g0/device_tables.hpp).
constexpr bool port_exists(char letter) { return gpio_port_present(letter); }

/// The port, the pin, a pin carried by value in an event, a pin and its
/// alternate function in a driver's configuration, and a set of pins
/// (st/gpio_v2.hpp).
template <char L>
using Port = GpioV2Port<Stm32g0Gpio, L>;
template <char L, uint8_t PinNum>
using Pin = GpioV2Pin<Stm32g0Gpio, L, PinNum>;
using PinRef = GpioV2PinRef<Stm32g0Gpio>;
using PinSel = GpioV2PinSel<Stm32g0Gpio>;
template <typename... Pins>
using PinSet = GpioV2PinSet<Pins...>;

/**
 * The explicit release, for a pad no verb configures.
 *
 * Every configuring verb releases the pull-down of the pad it
 * configures (fact 4). This verb is for the program that wants the
 * pull-down gone from a pad it does NOT configure - left analog, its
 * reset state, with nothing on it. `instance` is the manual's own
 * 1-based UCPD numbering; `on` false sets that instance's strobe. False,
 * and nothing written, for `on` true (the strobe only ever releases: only
 * a power-on connects the pull-down again, 7.3.16 and 8.1.1) and for an
 * instance this part has not got.
 *
 * The verb lives with the pads because this stratum has no UCPD driver.
 * The day one is built, the UCPD's own sequence takes these pads - its
 * Rd or Rp programmed BEFORE the strobe, 7.3.16 - and the strobe moves
 * there (docs/stm32g0/port.md, "Not covered yet").
 */
inline bool ucpd_dead_battery(uint8_t instance, bool on) {
    const uint32_t bit = ucpd_strobe_bit(instance);
    if (on || bit == 0u) {
        return false;
    }
    ucpd_strobe(bit);
    return true;
}

} // namespace brio
