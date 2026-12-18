/*
 * ticker.hpp
 *
 * The kernel timebase of this target, on the Cortex-M4 SysTick: the
 * 1000 Hz tick every time event of a program is counted in, and the
 * default timebase of Stm32g4Platform (stm32g4/platform.hpp). A program
 * starts it once in main(), after the clock task and before interrupts
 * are enabled, and binds SysTick_Handler to its tick() - the Usage block
 * below is the whole of it, a program that compiles as it stands. Who calls what: init() is main()'s, after
 * SysClock::init(), because the reload is computed from the rate the
 * clock type claims and not read from the hardware (init() refuses only
 * a reload that does not fit 24 bits); tick() is the interrupt body and
 * runs in the SysTick handler and nowhere else; ticks(), millis() and
 * secs() are single loads, legal from any context, and now() masks
 * interrupts for the two loads that must belong to one instant. The
 * class's own contract is documented where the class is
 * (cortexm/ticker.hpp).
 *
 * Why SysTick and not a TIM. SysTick is core-private: no application can
 * use it for PWM, capture or anything else, so claiming it costs the app
 * nothing - every TIM, the LPTIM and the RTC stay free. Its clock is HCLK
 * or HCLK/8 (RM0440 7.2: the RCC feeds SysTick HCLK divided by 8 as its
 * external clock); the ticker takes HCLK.
 *
 * The reload fits. SysTick's RELOAD is 24 bits; at 1000 Hz the reload is
 * HCLK / 1000, which at this family's 170 MHz ceiling is 170000 - well
 * inside 16.7 million. init() refuses a reload that does not fit anyway.
 *
 * Stop freezes this timebase: in Stop every clock of the core domain is
 * off (RM0440 6.3.6), so SysTick stops and kernel time stands still for as
 * long as the Stop lasts; Sleep (WFI with SLEEPDEEP clear, what
 * Stm32g4Platform::idle() does) keeps HCLK and SysTick running (6.3.4).
 * This stratum has no Stop site yet.
 *
 * ## Usage
 * ```cpp
 * #include "stm32g4/clock.hpp"
 * #include "stm32g4/ticker.hpp"
 *
 * using SysClock = brio::Clock<brio::ClockSource::hsi, 16'000'000>;   // or the board file's
 * constexpr SysClock clock;
 *
 * extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
 *
 * int main() {
 *     if (!SysClock::init()) { for (;;) {} }
 *     if (!brio::Ticker::init(clock)) { for (;;) {} }   // a reload past 24 bits
 *     brio::enable_interrupts();
 * }
 * ```
 */
#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "stm32g4/nvic.hpp"
#include "cortexm/ticker.hpp"

namespace brio {

/// The project-wide time base on this target: 1000 ticks/s (1 ms).
/// Change the rate here; everything (time events, apps) follows the alias.
using Ticker = BasicTicker<1000>;

} // namespace brio
