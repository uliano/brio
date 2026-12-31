/*
 * desk_ch32v00x.hpp
 *
 * The desk of a version's suite on a CH32V006 or a CH32V003, but for the
 * block under test (test/st/desk.hpp says how a program uses it): 48 MHz from
 * the HSI through the PLL; the console on USART1, PD5 (TX) and PD6 (RX),
 * 115200 baud, no DMA.
 *
 * THE COUNTER is the kernel tick's, composed with the core's own system timer
 * (qingke/ticker.hpp). It loses time when interrupts are masked for longer
 * than a tick, a millisecond, so a suite that masks them so needs another.
 *
 * test/st/desk.hpp names the interrupt controller and its lines as an STM32
 * family does: the two names it wants are given here.
 */

#pragma once

#include "ch32v00x/clock.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "ch32v00x/platform.hpp"
#include "ch32v00x/ticker.hpp"
#include "ch32v00x/usart.hpp"

namespace brio {
using Nvic = Pfic;
}
using IRQn_Type = brio::Irq;

#include "desk.hpp"

namespace brio {

struct Ch32v00xDeskParts {
    using Clock = brio::Clock<ClockSource::pll, 48'000'000>;
    using Platform = Ch32v00xPlatform<>;
    using Console = Uart<1, Platform>;

    static bool start_counter() { return true; }   // Ticker::init(), in begin()
    static uint32_t cycles() { return Ticker::cycles(); }
};

struct Ch32v00xDesk : StDesk<Ch32v00xDeskParts> {
    static bool line_enabled(Irq line) { return Pfic::enabled(line); }

    /// The platform's sleep, for a letter that judges what stops in it.
    struct Sleeper {
        static constexpr uint32_t tick = Clock::hz / Ticker::ticks_per_second;
        static uint32_t ticks() { return Ticker::ticks(); }
        static void idle() { Ch32v00xDeskParts::Platform::idle(); }
        static constexpr bool stays_awake = device::sleep_stops_bus_masters;
    };
};

} // namespace brio
