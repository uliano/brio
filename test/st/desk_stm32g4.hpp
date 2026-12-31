/*
 * desk_stm32g4.hpp
 *
 * The desk of a version's suite on an STM32G4, but for the block under test
 * (test/st/desk.hpp says how a program uses it): the board file's clock
 * (170 MHz on the bench board) and console, 115200 baud; the
 * core's cycle counter, which runs at HCLK, and every bus with it.
 */

#pragma once

#include "board.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/dwt.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/pin.hpp"
#include "stm32g4/platform.hpp"
#include "stm32g4/ticker.hpp"
#include "stm32g4/usart.hpp"

#include "desk.hpp"

namespace brio {

struct Stm32g4DeskParts {
    using Clock = board::Clock;

    static constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
    using Console = Uart<board::console_usart, console_pins>;

    static bool start_counter() { return CycleCounter::init(); }
    static uint32_t cycles() { return CycleCounter::now(); }
};

using Stm32g4Desk = StDesk<Stm32g4DeskParts>;

} // namespace brio
