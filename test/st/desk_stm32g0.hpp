/*
 * desk_stm32g0.hpp
 *
 * The desk of a version's suite on an STM32G0, but for the block under test
 * (test/st/desk.hpp says how a program uses it): 64 MHz from the HSI16
 * through the PLL, PCLK the same; the console on USART2, PA2 (TX) and PA3
 * (RX), 115200 baud; TIM2 as the counter.
 */

#pragma once

#include "stm32g0/clock.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/tim.hpp"
#include "stm32g0/usart.hpp"

#include "desk.hpp"

namespace brio {

struct Stm32g0DeskParts {
    using Clock = brio::Clock<ClockSource::pll, 64'000'000>;

    static constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af1}, .rx = {'A', 3, PinFunction::af1}};
    using Console = Uart<2, console_pins>;

    /// The family's one counter of 32 bits, at PCLK. The tick's cycle count
    /// would not do: it loses a millisecond when interrupts are masked for
    /// longer than one, and a letter may mask them so.
    using Counter = Tim<2>;
    static_assert(Counter::counter_bits == 32u, "a counter that wraps within a letter measures nothing");
    static bool start_counter() {
        Counter::init();
        const bool ok = Counter::configure({.prescaler = 0, .period = Counter::max_period}) && Counter::clock_ok();
        Counter::enable(true);
        return ok;
    }
    static uint32_t cycles() { return Counter::count(); }
};

using Stm32g0Desk = StDesk<Stm32g0DeskParts>;

} // namespace brio
