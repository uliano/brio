// Platform family smoke TU: the STM32G4 realization of the kernel's
// Platform concept (Stm32g4Platform<TB>), the SysTick timebase it takes by
// default, the interrupt-control verbs below it, delay_us and the cycle
// counter - the cortexm core files included by a Cortex-M4 header, which
// is what this TU proves compiles on every header of the pack. IRQn_Type
// is where the headers differ, so this TU names a line every G4 has
// (USART2_IRQn).
#include <optional>

#include "kernel/event_queue.hpp"
#include "kernel/panic.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/delay.hpp"
#include "stm32g4/dwt.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/platform.hpp"
#include "stm32g4/ticker.hpp"

using namespace brio;

using P = Stm32g4Platform<>;

static_assert(Platform<P>);
static_assert(P::atomic_width == 4);
static_assert(P::ticks_per_second == 1000);
static_assert(Ticker::ticks_per_second == 1000);
static_assert(irq_priority_levels == 16);   // __NVIC_PRIO_BITS is 4 on every G4

// The kernel's tick conversions fold to the identity at 1000 Hz.
static_assert(ticks_from_ms<P>(500) == 500);
static_assert(ticks_from_secs<P>(3) == 3000);

// No tickless timebase on this family: the platform offers idle() and no
// idle_until(). (The probe must be dependent - a requires-expression on a
// fixed type is ill-formed rather than false when the call does not
// exist.)
template <class Q>
constexpr bool has_idle_until = requires { Q::idle_until(std::optional<uint32_t>{}); };
static_assert(!has_idle_until<P>);

// The reset state's clock compiles on every header, read manual or not.
using Reset = Clock<ClockSource::hsi, 16'000'000>;
constexpr Reset reset_clock;

struct Ao {
    struct Event { uint8_t n; };
    static inline EventQueue<Event, 2, P> queue;
    static inline TimeEvent<P, Ao, Event> alarm{Event{1}};
    static void init() {}
    static void dispatch(const Event&) {}
};

void kernel_verbs() {
    Tenuto<P, Ao>::init_all();
    Ao::alarm.arm(10);
    Tenuto<P, Ao>::idle_if_empty();
    P::idle();
    (void)P::interrupts_enabled();
    (void)P::in_handler();
    (void)P::now();
    (void)&P::panic_record();
    (void)take_panic_record<P>();
}

void nvic_verbs() {
    {
        InterruptGuard g;
        (void)interrupts_enabled();
    }
    enable_interrupts();
    disable_interrupts();
    Nvic::enable(USART2_IRQn);
    Nvic::disable(USART2_IRQn);
    (void)Nvic::enabled(USART2_IRQn);
    Nvic::set_pending(USART2_IRQn);
    Nvic::clear_pending(USART2_IRQn);
    (void)Nvic::pending(USART2_IRQn);
    (void)Nvic::priority(USART2_IRQn, 3);
    (void)Nvic::priority(USART2_IRQn);
}

void ticker_verbs() {
    (void)Ticker::init(reset_clock);
    Ticker::tick();
    (void)Ticker::ticks();
    (void)Ticker::cycles();
    (void)Ticker::millis();
    (void)Ticker::secs();
    TimeStamp ts{};
    Ticker::now(ts);
    Ticker::commit(16'000'000u);
}

void delay_and_counter_verbs() {
    (void)delay_us(reset_clock, 20);
    (void)CycleCounter::init();
    (void)CycleCounter::now();
}
