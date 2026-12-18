// The complete program of docs/stm32g4/clock.md's "A dynamic clock",
// compiled so that the page's text cannot rot: everything between the
// guard's two lines is the page's code block, character for character,
// and a change to one is made to the other. The guard is the STM32G474's
// header, the one part whose data sheet the clock reads (ds12288_part):
// elsewhere the HSE and the PLL are refused.
#if defined(STM32G474xx)

#include <stdint.h>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/panic.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/platform.hpp"
#include "stm32g4/ticker.hpp"
#include "stm32g4/usart.hpp"
#include "util/power.hpp"

// The console: USART2 on PA2/PA3.
constexpr brio::UartPins console_pins{.tx = {'A', 2, brio::PinFunction::af7},
                                      .rx = {'A', 3, brio::PinFunction::af7}};
using Serial = brio::Uart<2, console_pins>;

// The pack: 170 MHz in range 1 boost and 26 MHz in range 2, both from the
// 8 MHz crystal through the PLL, and the HSI16 - the rate the clock
// security system falls to.
using Top = brio::Clock<brio::ClockSource::pll_hse, 170'000'000, brio::PowerRegime::range1_boost, 8'000'000>;
using Low = brio::Clock<brio::ClockSource::pll_hse, 26'000'000, brio::PowerRegime::range2, 8'000'000>;
using Hsi = brio::Clock<brio::ClockSource::hsi, 16'000'000>;

// The users: every driver whose figures follow the core's rate.
using SysClock = brio::DynamicClock<brio::Rates<Top, Low, Hsi>, brio::Ticker, Serial>;
constexpr SysClock clock;

// The platform declares the clock; the power manager runs its rounds.
using P = brio::Managed<brio::Stm32g4Platform<>, SysClock>;
using Pm = brio::RateManager<P>;

struct Turn {};

// Every 10 s, a round to the other end of the ladder: 170 MHz or 26. With
// the crystal dead (after its failure) each turn's round waits for it for
// the bound of its start - 20 to 31 ms, the dispatch and the tick held
// that long - answers failed, and leaves the clock on the HSI16.
struct Pacer : brio::Fsm<Pacer, Turn, brio::RateOutcome> {
    static inline brio::EventQueue<Event, 2, P> queue;
    static inline brio::TimeEvent<P, Pacer, Turn> every{Turn{}};
    static inline bool at_low = false;

    static void init() { start(&running); }

    static Status running(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                every.arm_every(brio::ticks_from_secs<P>(10));
                return handled();
            },
            [](Turn) {
                const uint32_t hz = at_low ? Top::hz : Low::hz;
                (void)brio::post<Pm>(brio::RateRequested{hz, brio::reply_to<Pacer, brio::RateOutcome>()});
                return handled();
            },
            [](brio::RateOutcome o) {
                // done: at the rate asked. busy, refused, deadline: nothing
                // moved, asked again at the next turn. failed: the clock is
                // at the rate SysClock::hz() names, every user with it.
                if (o.result == brio::RateResult::done) {
                    at_low = !at_low;
                }
                return handled();
            },
            [](auto) { return unhandled(); });
    }
};

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }
// The NMI: the crystal's failure, or what else raises it - an SRAM parity
// error (RM0440 2.4.1), a flash ECC double error (3.3.2). failure_isr()
// answers false for those: nothing clears them here, so the handler stops
// the program rather than return into the same NMI for ever.
extern "C" void NMI_Handler() {
    if (!Pm::failure_isr()) {
        brio::panic<P>(brio::PanicCode::kernel_fault);
    }
}

int main() {
    if (!SysClock::init()) {   // Top: the crystal, the PLL, range 1 boost, the fetch aids
        for (;;) {}
    }
    brio::Rcc::css_arm();   // a dead crystal raises the NMI and SYSCLK falls to the HSI16
    if (!brio::Ticker::init(clock) || !Serial::init(clock, 115200)) {
        for (;;) {}
    }
    brio::enable_interrupts();
    brio::Tenuto<P, Pacer, Pm>::run();   // never returns
}

#endif
