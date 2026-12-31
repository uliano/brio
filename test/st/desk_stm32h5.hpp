/*
 * desk_stm32h5.hpp
 *
 * The desk of a version's suite on an STM32H5, but for the block under test
 * (test/st/desk.hpp says how a program uses it): the board file's clock
 * (250 MHz on the bench boards) and console, 115200 baud; the
 * core's cycle counter, which runs at HCLK, and every bus with it.
 */

#pragma once

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"

#include "desk.hpp"

namespace brio {

struct Stm32h5DeskParts {
    using Clock = board::Clock;

    static constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
    using Console = Uart<board::console_usart, console_pins>;

    static bool start_counter() { return CycleCounter::init(); }
    static uint32_t cycles() { return CycleCounter::now(); }
};

using Stm32h5Desk = StDesk<Stm32h5DeskParts>;

} // namespace brio
