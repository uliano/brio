/*
 * pin.hpp
 *
 * The STM32G4's I/O pins (GPIO, RM0440 ch. 9): `Pin<'C', 6>` is PC6,
 * `Port<'C'>` its port. The driver is brio/st/gpio_v2.hpp, which the four
 * STM32 families share and where the functions and the contexts that may
 * call them are explained; this header is what the STM32G4 adds to it: the
 * chip's table and the names a program writes.
 *
 *   using Led = brio::Pin<'C', 6>;
 *   Led::output(false);                     // push-pull, starting low
 *   Led::toggle();
 *   Tx::function(brio::PinFunction::af7);   // USART2_TX, where Tx is PA2
 *
 * THE FACTS OF THIS CHIP (docs/stm32g4/port.md has them whole).
 *
 * 1. The port's clock is RCC_AHB2ENR's GPIOxEN (7.4.15), off at reset; with
 *    it clear "read or write access is not supported" (the register's note).
 * 2. Out of reset every pad is analog except the debug port's: PA13 (SWDIO),
 *    PA14 (SWCLK), PA15 (JTDI), PB3 (JTDO) and PB4 (NJTRST) are in their
 *    alternate function (9.3.1).
 * 3. THE PACKAGE decides which pads exist, finer than the port. The build
 *    names it (stm32g4/cmake/stm32g4-parts.cmake), and a Pin on a pad the
 *    package does not bond is refused at compile time - PC6 on the LQFP48,
 *    PD3 on the LQFP64 - where it would configure a register nobody wired. A
 *    build that names no package is checked at the port level alone.
 * 4. Some pads are not plain ones: PB8 is BOOT0 at reset when the option bit
 *    nSWBOOT0 is set; PG10 is NRST unless the option bits NRST_MODE make it
 *    a GPIO; PF0 and PF1 are the HSE's pads and PC14 and PC15 the LSE's,
 *    which the oscillators take over when they run.
 * 5. Two pads can hold a Type-C pull-down. PB6 and PB4 are UCPD1's CC1 and
 *    CC2, and out of every reset each may carry a 5.1 kOhm "dead battery"
 *    pull-down, switched on by a HIGH level on another pad: PA9 for PB6,
 *    PA10 for PB4 (DS12288 table 12, note 6; 47.4.3). A UART's idle line
 *    there is enough. PWR_CR3.UCPD1_DBDIS, set, removes both until a system
 *    reset (6.4.3), and the driver's configuring functions set it first on
 *    those two pads. The bit acts on both, so configuring PB6 releases PB4
 *    too. The G411 and the G414 have no such bit. PB4 is also the JTAG's
 *    NJTRST: a program debugged over JTAG never configures it, and with PA10
 *    high the pull-down holds the TAP in reset, so such a program calls
 *    ucpd_dead_battery(false) at boot (47.4.3). On a board that takes its
 *    supply from a Type-C source through this very pull-down, configuring
 *    EITHER pad cuts the supply (docs/stm32g4/port.md, "A board powered from
 *    its Type-C port resets in a loop").
 *
 * A verb on PB4 or PB6 (fact 5) also READS RCC_APB1ENR1 and PWR_CR3, and
 * writes them only while PWR's clock gate (APB1ENR1.PWREN) or
 * UCPD1_DBDIS is clear - the first configuring verb on either pad, or the
 * first after ucpd_dead_battery(true): the gate opened by a
 * read-modify-write of APB1ENR1 with its read-back, the bit set by one of
 * PWR_CR3. After that a verb writes neither. Who else writes them:
 * APB1ENR1 is the clock gate of every driver on that bus (USART2 to 5,
 * TIM2 to 7, SPI2 and SPI3, the I2Cs, each from its init()) and of the
 * power verbs (stm32g4/pwr.hpp, the clock task's), all from main context;
 * no brio handler body writes it (the clock's restore(), which a wake's
 * handler may call, reaches Pwr's verbs, and sets PWREN alone, which the
 * release sets too). PWR_CR3 is written by the release and
 * ucpd_dead_battery() alone. What a race loses: a handler's FIRST release
 * landing inside main's read-modify-write of APB1ENR1 (a driver's init())
 * has PWREN cleared again by main's stale store - the bit already set and
 * kept, and every PWR verb opens the gate again; one landing inside
 * main's ucpd_dead_battery(true) is undone, the pull-downs back; and a
 * handler's write of either register landing inside main's first release
 * is undone by the release's store. So the first configuring verb on PB4
 * or PB6 is made in main context, as every driver's init() makes it, and
 * so is ucpd_dead_battery(); a later verb, in any context, writes no
 * shared register and races nothing.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/gpio_v2.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "util/register.hpp"

namespace brio {

// ---- the dead-battery release ------------------------------------------------------

/// See that PWR_CR3.UCPD1_DBDIS (stm32g4/device_tables.hpp's
/// ucpd_dead_battery_bit) stands set: the dead-battery pull-downs leave
/// PB4 and PB6 (RM0440 6.4.3). The bit is READ first, and where it
/// stands nothing is written; PWR's registers cannot be read with its
/// bus clock off (7.2.17), so the read is made only where
/// RCC_APB1ENR1.PWREN stands too. Where either is clear, PWR's clock is
/// opened, with its read-back (stm32g4/pwr.hpp), and the bit set by a
/// read-modify-write. So after the first configuring verb a later one
/// costs two loads and two branches and writes no shared register (the
/// header comment says what that buys). Called only where the bit is
/// not 0.
inline void ucpd_dead_battery_disable() {
    if ((RCC->APB1ENR1 & RCC_APB1ENR1_PWREN) != 0u && (PWR->CR3 & ucpd_dead_battery_bit) != 0u) {
        return;
    }
    Pwr::clock_on();
    PWR->CR3 = PWR->CR3 | ucpd_dead_battery_bit;
}

// ---- the table ---------------------------------------------------------------------

/// The chip's table for the GPIO driver (GpioV2Chip in st/gpio_v2.hpp).
struct Stm32g4Gpio {
    using Word = MmioWord;

    static constexpr bool has_brr = true;
    static constexpr bool has_hslvr = false;

    /// An unbonded pad is refused where a driver forms its Pin.
    static constexpr bool sel_asks_bonding = false;
    static constexpr bool port_present(char letter) { return gpio_port_present(letter); }
    static constexpr uint16_t bonded_pads(char letter) { return package_port_pads(letter); }
    /// 9.4.1, 9.4.3 and 9.4.4.
    static constexpr GpioV2Reset reset_state(char letter) {
        switch (letter) {
        case 'A': return {0xABFFFFFFu, 0x0C000000u, 0x64000000u};
        case 'B': return {0xFFFFFEBFu, 0u, 0x00000100u};
        default: return {0xFFFFFFFFu, 0u, 0u};
        }
    }

    template <char L>
    [[gnu::always_inline]] static GpioV2Regs::Block<Word>& regs() {
        constexpr uintptr_t base = gpio_port_base(L);
        return block_at<GpioV2Regs::Block<Word>>(base);
    }

    /// RCC_AHB2ENR (7.4.15).
    template <char L>
    static void clock(bool on) { Rcc::ahb2_clock(gpio_port_clock_mask(L), on); }
    template <char L>
    static bool clock() { return Rcc::ahb2_clock(gpio_port_clock_mask(L)); }

    /// Fact 5. Called by the driver for a port that has such pads alone.
    static constexpr uint16_t dead_battery_pads(char letter) { return ucpd_dead_battery_pads(letter); }
    template <char L>
    static void release_dead_battery() {
        ucpd_dead_battery_disable();
    }
};
static_assert(GpioV2Chip<Stm32g4Gpio>);

// ---- the names a program writes ----------------------------------------------------

/// Whether this device has GPIO port `letter` at all (the device header's
/// GPIOx_BASE is the authority; stm32g4/device_tables.hpp).
constexpr bool port_exists(char letter) { return gpio_port_present(letter); }

/// The port, the pin, a pin carried by value in an event, a pin and its
/// alternate function in a driver's configuration, and a set of pins
/// (st/gpio_v2.hpp).
template <char L>
using Port = GpioV2Port<Stm32g4Gpio, L>;
template <char L, uint8_t PinNum>
using Pin = GpioV2Pin<Stm32g4Gpio, L, PinNum>;
using PinRef = GpioV2PinRef<Stm32g4Gpio>;
using PinSel = GpioV2PinSel<Stm32g4Gpio>;
template <typename... Pins>
using PinSet = GpioV2PinSet<Pins...>;

/**
 * The explicit verb, for a pad no verb configures.
 *
 * Every configuring verb releases the pull-downs of the pad it
 * configures (the header comment). This verb is for the program that
 * wants them gone from PB4 or PB6 while it does NOT configure them -
 * left in their reset state - and for the one that wants them back.
 * `on == false` releases them (UCPD1_DBDIS set); `on == true` gives them
 * back (the bit cleared) until a verb configures PB4 or PB6 again. False,
 * and nothing written, on a part whose device header has no such bit (the
 * G411 and the G414: stm32g4/device_tables.hpp's ucpd_dead_battery_bit).
 *
 * The verb lives with the pads because this stratum has no UCPD driver.
 * The day one is built, the UCPD's own sequence takes these pads - its
 * Rd or Rp programmed BEFORE the bit is set, RM0440 46.4.6 - and the
 * verb moves there (docs/stm32g4/port.md, "Not covered yet").
 */
inline bool ucpd_dead_battery(bool on) {
    if constexpr (ucpd_dead_battery_bit == 0u) {
        (void)on;
        return false;
    } else {
        if (on) {
            Pwr::clock_on();
            PWR->CR3 &= ~ucpd_dead_battery_bit;
        } else {
            ucpd_dead_battery_disable();
        }
        return true;
    }
}

} // namespace brio
