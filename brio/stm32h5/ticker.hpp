/*
 * ticker.hpp
 *
 * The kernel timebase of this target, on the Cortex-M33 SysTick: the
 * 1000 Hz tick every time event of a program is counted in, and the
 * default timebase of Stm32h5Platform (stm32h5/platform.hpp). A program
 * starts it once in main(), after the clock task and before interrupts
 * are enabled, and binds SysTick_Handler to its tick() - the Usage block
 * below is the whole of it. Who calls what: init() is main()'s, after
 * SysClock::init(), because the reload is computed from the rate the
 * clock type claims and not read from the hardware (init() refuses only a
 * reload that does not fit 24 bits); tick() is the interrupt body and
 * runs in the SysTick handler and nowhere else; ticks(), millis() and
 * secs() are single loads, legal from any context, and now() masks
 * interrupts for the two loads that must belong to one instant. The
 * class's own contract is documented where the class is
 * (cortexm/ticker.hpp).
 *
 * Why SysTick and not a TIM or an LPTIM: SysTick is core-private, so
 * claiming it costs a program nothing - every timer stays free.
 *
 * The ticker itself is the core stratum's: `BasicTicker` in
 * cortexm/ticker.hpp, written against the architecture's SysTick, which
 * the M33 implements with the same four registers (PM0264 4.4). It counts
 * the processor clock (CLKSOURCE = 1): HCLK, since the clock task keeps
 * the AHB prescaler at 1 (stm32h5/clock.hpp). The other source RM0481
 * 11.4 gives SysTick - its "external" clock, HCLK / 8 or the LSE or the
 * LSI by RCC_CCIPR4.SYSTICKSEL - is not the kernel's: the platform suite
 * uses the LSE one as its independent ruler for the clock
 * (stm32h5/clock.hpp's LseRuler).
 *
 * The reload fits: SysTick's RELOAD is 24 bits, and at 1000 Hz the
 * period is HCLK / 1000 cycles, 250000 at this family's 250 MHz ceiling
 * (the register holds the period less one, 249999) - well inside 16.7
 * million.
 *
 * The caveat that outlives this file: Stop freezes this timebase (RM0481
 * 10.8.5: the core domain's clocks stop), so kernel time stands still
 * across a Stop; Sleep (WFI with SLEEPDEEP clear, what
 * Stm32h5Platform::idle() does) keeps HCLK and SysTick running.
 * stm32h5/sleep.hpp's sites pause this ticker across a Stop, and its timed
 * site hands the frozen span back through advance() (docs/stm32h5/pwr.md).
 *
 * ## Usage
 * ```cpp
 * #include "stm32h5/clock.hpp"
 * #include "stm32h5/ticker.hpp"
 *
 * using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
 * constexpr SysClock clock;
 *
 * extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
 *
 * int main() {
 *     if (!SysClock::init()) { for (;;) {} }         // the rate the reload assumes
 *     if (!brio::Ticker::init(clock)) { for (;;) {} } // false: the reload does not fit 24 bits
 *     brio::enable_interrupts();
 * }
 * ```
 */
#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "stm32h5/nvic.hpp"
#include "cortexm/ticker.hpp"

namespace brio {

/// The project-wide time base on this target: 1000 ticks/s (1 ms).
/// Change the rate here; everything (time events, apps) follows the alias.
using Ticker = BasicTicker<1000>;

} // namespace brio
