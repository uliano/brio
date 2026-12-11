// blink - two active objects talking.
//
// Blinker toggles the board's LED, driven by its own periodic time event;
// Supervisor cycles the blink period (500 -> 250 -> 100 ms) every 3
// seconds by POSTING a SetPeriod command to the Blinker - the canonical
// AO-to-AO addressed message. No delay loops anywhere: between events
// the core sleeps in a WFI, woken by the system counter's tick.
//
// Everything above the target glue is portable: the two AOs, their
// events, their queues and every kernel and util header below them.
// Only the glue lines are this target's - the platform and the vector
// binding - and the board's: the clock and the LED come from the board
// file (boards/v203c8/board.hpp, boards/v303cb/board.hpp), the PLL from
// the 8 MHz crystal to 144 MHz and the blue LED on PB2.
//
// Wiring: none - the LED is on the board.
//
// build: boards = v203c8,v303cb

#include <stdint.h>

#include "board.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/ticker.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"

using P = brio::Ch32vx03Platform<>;

// The clock: the ONE truth about HCLK for every driver of this target
// (ch32vx03/clock.hpp), the board's.
using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using Led = board::Led;   // the board's LED (see the header)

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
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }  // tick + idle wakeup

int main()
{
    // The crystal -> PLL -> 144 MHz. The answer is not acted on: with a
    // root down the clock stops at the step that failed, parked on the HSI,
    // and the LED blinks at the wrong pace (or not at all), which is this
    // program's only output anyway.
    (void)SysClock::init();
    // The STK timebase (it runs through the WFI). False only for a compare
    // of zero, a core too slow for the tick, which no rate of this family
    // makes (144 MHz / 1000 is 144000).
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();

    brio::Tenuto<P, Blinker, Supervisor>::run();  // never returns
}
