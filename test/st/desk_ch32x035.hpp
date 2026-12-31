/*
 * desk_ch32x035.hpp
 *
 * The desk of a version's suite on a CH32X035, but for the block under test
 * (test/st/desk.hpp says how a program uses it): 48 MHz from the HSI; the
 * console on USART2, PA2 (TX) and PA3 (RX), 115200 baud, no DMA.
 *
 * THE COUNTER is the kernel tick's, composed with the core's own system timer
 * (qingke/ticker.hpp). It loses time when interrupts are masked for longer
 * than a tick, a millisecond, so a suite that masks them so needs another.
 *
 * test/st/desk.hpp names the interrupt controller and its lines as an STM32
 * family does: the two names it wants are given here.
 */

#pragma once

#include "ch32x035/clock.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/pin.hpp"
#include "ch32x035/platform.hpp"
#include "ch32x035/ticker.hpp"
#include "ch32x035/usart.hpp"

namespace brio {
using Nvic = Pfic;
}
using IRQn_Type = brio::Irq;

#include "desk.hpp"

namespace brio {

struct Ch32x035DeskParts {
    using Clock = brio::Clock<ClockSource::internal, 48'000'000>;
    using Platform = Ch32x035Platform<>;
    using Console = Uart<2, Platform>;

    static bool start_counter() { return true; }   // Ticker::init(), in begin()
    static uint32_t cycles() { return Ticker::cycles(); }
};

struct Ch32x035Desk : StDesk<Ch32x035DeskParts> {
    static bool line_enabled(Irq line) { return Pfic::enabled(line); }

    /// The platform's sleep, for a letter that judges what stops in it.
    struct Sleeper {
        static constexpr uint32_t tick = Clock::hz / Ticker::ticks_per_second;
        static uint32_t ticks() { return Ticker::ticks(); }
        static void idle() { Ch32x035DeskParts::Platform::idle(); }
        static constexpr bool stays_awake = true;
    };
};

} // namespace brio
