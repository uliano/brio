// The complete program of docs/stm32h5/clock.md's "A dynamic clock",
// compiled so that the page's text cannot rot: everything between the
// guard's two lines is the page's code block, character for character,
// and a change to one is made to the other. The guard is the one of
// clock_dynamic.cpp: the H503 and the H5Ex/H5Fx refuse every rate above
// the reset state.
#if !defined(STM32H503xx) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)

#include <stdint.h>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/spi.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/power.hpp"

// The console, and an SPI host on PLL2's P output, whose SCK keeps its rate
// through every switch.
constexpr brio::UartPins console_pins{.tx = {'A', 9, brio::PinFunction::af7},
                                      .rx = {'A', 10, brio::PinFunction::af7}};
using Serial = brio::Uart<1, console_pins>;
constexpr brio::SpiPins spi_pins{.sck = {'A', 5, brio::PinFunction::af5},
                                 .miso = {'A', 6, brio::PinFunction::af5},
                                 .mosi = {'A', 7, brio::PinFunction::af5}};
using Bus = brio::SpiHost<1, spi_pins, brio::NoDmaEngine, brio::NoDmaEngine, brio::SpiKernel::pll2_p>;

// The pack: four rates, PLL2's P at 50 MHz from the 8 MHz crystal in each.
constexpr brio::PllOutputs kernels{.pll2_p = 50'000'000, .pll2_root = brio::PllRoot::hse};
using Top = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal, kernels>;
using Mid = brio::Clock<brio::ClockSource::pll_hse, 100'000'000, 8'000'000, brio::HseMode::crystal, kernels>;
using Low = brio::Clock<brio::ClockSource::hsi, 32'000'000, 8'000'000, brio::HseMode::crystal, kernels>;
using Bare = brio::Clock<brio::ClockSource::hse, 8'000'000, 8'000'000, brio::HseMode::crystal, kernels>;

// The users: every driver whose figures follow the core's rate.
using SysClock = brio::DynamicClock<brio::Rates<Top, Mid, Low, Bare>, brio::Ticker, Serial, Bus>;
constexpr SysClock clock;

// The platform declares the clock; the power manager runs its rounds.
using P = brio::Managed<brio::Stm32h5Platform<>, SysClock>;
using Pm = brio::RateManager<P>;

struct Turn {};

// Every 10 s, a round to the other end of the ladder: 250 MHz or 32.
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
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void NMI_Handler() { (void)Pm::failure_isr(); }   // the crystal's failure

int main() {
    if (!SysClock::init()) {   // Top: the whole tree, PLL1 and PLL2, the cache
        for (;;) {}
    }
    brio::Rcc::css_arm();   // a dead crystal raises the NMI and SYSCLK falls to the HSI
    if (!brio::Ticker::init(clock) || !Serial::init(clock, 115200) || !Bus::init(clock, 5'000'000)) {
        for (;;) {}
    }
    brio::enable_interrupts();
    brio::Tenuto<P, Pacer, Pm>::run();   // never returns
}

#endif
