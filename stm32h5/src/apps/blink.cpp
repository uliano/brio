// blink - two active objects talking.
//
// Blinker toggles the user LED, driven by its own periodic time event;
// Supervisor cycles the blink period (500 -> 250 -> 100 ms) every 3
// seconds by POSTING a SetPeriod command to the Blinker - the canonical
// AO-to-AO addressed message. No delay loops anywhere: between events
// the CPU is in WFI sleep, woken by the SysTick tick.
//
// Everything above the target glue is portable: the two AOs, their
// events, their queues and every kernel and util header below them.
// Only the glue lines are this target's - the platform and the vector
// binding - and the board's: the clock and the LED come from the board
// file (boards/h562rg/board.hpp, boards/h562vg/board.hpp,
// boards/h523ce/board.hpp), PLL1 from the 8 MHz crystal to 250 MHz and
// the blue LED: on PB2 on the H562 boards, on PC13 (lit low) on the H523's.
// The LED only toggles, so which level lights it does not matter here.
//
// Wiring: none - the user LED is on the board.
//
// build: boards = h562rg,h562vg,h523ce

#include <stdint.h>

#include "board.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/ticker.hpp"

using P = brio::Stm32h5Platform<>;

// The clock: the ONE truth about SYSCLK for every driver of this target
// (stm32h5/clock.hpp), the board's.
using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using Led = board::Led;

// ---- events -----------------------------------------------------------------
struct Toggle {};                      // Blinker's own heartbeat
struct SetPeriod { uint16_t ticks; };  // command: change the blink period
struct Cycle {};                       // Supervisor's own heartbeat

// ---- the blinker ------------------------------------------------------------
struct Blinker : brio::Fsm<Blinker, Toggle, SetPeriod> {
    static inline brio::EventQueue<Event, 4, P> queue;
    static inline brio::TimeEvent<P, Blinker, Toggle> heartbeat{Toggle{}};

    static void init() {
        Led::output();
        start(&running);
    }

    static Status running(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                heartbeat.arm_every(brio::ticks_from_ms<P>(500));
                return handled();
            },
            [](Toggle) {
                Led::toggle();
                return handled();
            },
            [](SetPeriod p) {
                heartbeat.arm_every(p.ticks);  // restart with the new cadence
                return handled();
            },
            [](auto) { return unhandled(); }
        );
    }
};

// ---- the supervisor ---------------------------------------------------------
struct Supervisor : brio::Fsm<Supervisor, Cycle> {
    static inline brio::EventQueue<Event, 2, P> queue;
    static inline brio::TimeEvent<P, Supervisor, Cycle> cadence{Cycle{}};

    static constexpr uint16_t periods[] = {
        static_cast<uint16_t>(brio::ticks_from_ms<P>(500)),
        static_cast<uint16_t>(brio::ticks_from_ms<P>(250)),
        static_cast<uint16_t>(brio::ticks_from_ms<P>(100)),
    };
    static inline uint8_t index = 0;

    static void init() { start(&running); }

    static Status running(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                cadence.arm_every(brio::ticks_from_secs<P>(3));
                return handled();
            },
            [](Cycle) {
                index = static_cast<uint8_t>((index + 1) % 3);
                brio::post<Blinker>(SetPeriod{periods[index]});
                return handled();
            },
            [](auto) { return unhandled(); }
        );
    }
};

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }  // tick + idle wakeup

int main()
{
    // HSE -> PLL1 -> 250 MHz, the instruction cache on. The answer is not
    // acted on: with a root down the LED blinks at the wrong pace (or not
    // at all), which is this program's only output anyway.
    (void)SysClock::init();
    // SysTick timebase (runs through WFI sleep). False only for a reload
    // past SysTick's 24 bits, which no rate of this family makes (250 MHz /
    // 1000 is 250000).
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();

    brio::Tenuto<P, Blinker, Supervisor>::run();  // never returns
}
