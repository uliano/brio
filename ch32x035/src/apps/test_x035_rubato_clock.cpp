// test_x035_rubato_clock - the bench suite of a wait that a preempting
// dispatch's clock round cuts, on the CH32X035 under Rubato, the preemptive
// kernel (kernel/rubato.hpp): qingke/delay.hpp's delay_us() over
// ch32x035/clock.hpp's DynamicClock, whose rate a higher object's round
// moves while a lower object's wait is in progress. It is the one way a
// rate moves under a wait on this part, which has no crystal to fail
// (RM 3.3: the 48 MHz HSI is its one root).
//
// A test_<target>_<subject> suite in the bench grammar (util/testbench.hpp)
// that runs INSIDE the kernel it tests: the program is a Rubato pack of
// three objects, from the highest priority down - the power manager (Pm,
// the clock round's one owner), the Asker (the round's reply) and the
// Console - and the Console, the lowest, owns the UART and runs the letters
// in its own dispatch.
//
// NOTHING TO WIRE, NOTHING LIT: the console is USART2 on PA2/PA3, and no
// other pad is configured.
//
// THE CLOCK: the HSI's 48 MHz undivided and over eight, 6 MHz, the tick and
// the console its users.
//
// THE RULER: TIM2 on HCLK over 8, read at the round's post and again at its
// reply - two spans, each at the rate the core ran it at
// (util/test_cut_wait.hpp). One oscillator feeds the timer and the wait's
// counter at both, so no tolerance enters.
//
// The letter:
//   a  A ROUND UNDER A WAIT: the Console asks delay_us(600) and TIM2's
//      compare, 100 us into it, posts a clock round to the power manager,
//      which preempts the wait and switches; the wait lasts at least 600 us
//      and starts again in full, 48 -> 6 MHz and 6 -> 48
//
// build: boards = x035f8
// build: monitor_speed = 115200

#include <stdint.h>

#include "ch32x035/clock.hpp"
#include "ch32x035/delay.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/platform.hpp"
#include "ch32x035/schedule.hpp"
#include "ch32x035/ticker.hpp"
#include "ch32x035/tim.hpp"
#include "ch32x035/usart.hpp"
#include "kernel/active_object.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/post.hpp"
#include "kernel/rubato.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_cut_wait.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using Base = Ch32x035RubatoPlatform<>;
using Serial = Uart<2, Base>;
constexpr Serial serial;

using Boot = Clock<ClockSource::internal, 48'000'000>;
using SysClock = DynamicClock<Boot, Ticker, Serial>;
constexpr SysClock clock;
/// The ladder's rungs by index: HPRE 1 and 8, 48 and 6 MHz.
constexpr uint8_t r_fast = 0;
constexpr uint8_t r_slow = 7;
static_assert(SysClock::rate_hz(r_fast) == 48'000'000u && SysClock::rate_hz(r_slow) == 6'000'000u);

using P = Managed<Base, SysClock>;

using Watch = Tim<2>;
constexpr uint32_t watch_divider = 8u;
/// TIM2's clock is HCLK at every rate: no peripheral bus of this part has a
/// prescaler (RM figure 3-1).

/// What runs outside the counted cycles after the round (the letter's
/// bounds), in cycles of the rate reached. In the release listing: the wait's
/// own part 45 instructions (the interrupted turn, the restart, the last
/// turn, the return), the Asker's tail and the scheduler's walk back down to
/// the Console under 400, the two traps 29: at six cycles each 2844, rounded
/// up. A wait served twice over would be 600 us more: 3600 cycles at 6 MHz,
/// 4800 at 8.
constexpr uint32_t round_extra = 3'000u;

#include "../../../ch32vx03/src/apps/round_under_wait.inc"

}  // namespace

// ---- target glue ------------------------------------------------------------
BRIO_CH32_VECTOR(usart2_handler) {
    if (Serial::isr()) {
        brio::post<Console>(ConsoleEvent{console_rx});
    }
}

BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

BRIO_CH32_SCHEDULER_VECTOR(software_handler) { brio::scheduler_trap<K>(); }
BRIO_CH32_SCHEDULER_VECTOR(ecall_m_handler) { brio::scheduler_return<K>(); }

BRIO_CH32_VECTOR(tim2_cc_handler) { on_edge(); }

int main() {
    clock_ok = SysClock::init();
    (void)Serial::init(clock, 115200);
    tick_ok = brio::Ticker::init(clock);
    watch_ok = watch_up();
    brio::Pfic::enable(Watch::cc_irq());
    brio::scheduler_init();

    bench.letter('a', "a clock round under a wait, preempting it: to a slower and to a faster clock",
                 ta_round_under_wait);

    brio::enable_interrupts();
    K::run();
}
