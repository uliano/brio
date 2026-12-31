/*
 * desk_stm32f4.hpp
 *
 * The desk of a version's suite on an STM32F4, but for the block under test
 * (test/st/desk.hpp says how a program uses it): each bench board's clock and
 * console, 115200 baud; the core's cycle counter, which runs at HCLK. An
 * APB bus of this family may run slower than that (stm32f4/clock.hpp picks
 * the dividers), so a suite that counts a block's own clock scales it.
 */

#pragma once

#include "stm32f4/clock.hpp"
#include "stm32f4/dwt.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/usart.hpp"

#include "desk.hpp"

namespace brio {

struct Stm32f4DeskParts {
#if defined(STM32F411xE)
    using Clock = brio::Clock<ClockSource::pll_hse, 100'000'000, 25'000'000>;
#elif defined(STM32F429xx) || defined(STM32F469xx)
    using Clock = brio::Clock<ClockSource::pll_hse, 180'000'000, 8'000'000>;
#else
    using Clock = brio::Clock<ClockSource::pll_hse, 180'000'000, 8'000'000, HseMode::bypass>;
#endif

#if defined(STM32F411xE) || defined(STM32F429xx)
    static constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
    using Console = Uart<1, console_pins>;
#elif defined(STM32F469xx)
    static constexpr UartPins console_pins{.tx = {'B', 10, PinFunction::af7}, .rx = {'B', 11, PinFunction::af7}};
    using Console = Uart<3, console_pins>;
#else
    static constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
    using Console = Uart<2, console_pins>;
#endif

    static bool start_counter() { return CycleCounter::init(); }
    static uint32_t cycles() { return CycleCounter::now(); }
};

using Stm32f4Desk = StDesk<Stm32f4DeskParts>;

} // namespace brio
