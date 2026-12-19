// test_vx03_rubato_clock - the bench suite of a wait that a preempting
// dispatch's clock round cuts, on the CH32V203 and the CH32V303 under
// Rubato, the preemptive kernel (kernel/rubato.hpp): qingke/delay.hpp's
// delay_us() over ch32vx03/clock.hpp's DynamicClock, whose rate a higher
// object's round moves while a lower object's wait is in progress - to a
// slower rate and to a faster one, the direction no crystal's fall of these
// boards can take (test_vx03_wait says why).
//
// A test_<target>_<subject> suite in the bench grammar (util/testbench.hpp)
// that runs INSIDE the kernel it tests: the program is a Rubato pack of
// three objects, from the highest priority down - the power manager (Pm,
// the clock round's one owner), the Asker (the round's reply) and the
// Console - and the Console, the lowest, owns the UART and runs the letters
// in its own dispatch.
//
// NOTHING TO WIRE, NOTHING LIT: the console is USART1 on PA9/PA10, and no
// other pad is configured.
//
// THE CLOCK: 144 MHz on the PLL from the HSI and the bare HSI at 8 MHz (the
// rate a failed switch lands on, which the pack must name), the tick and the
// console its users.
//
// THE RULER: TIM2 on HCLK over 8, read at the round's post and again at its
// reply - two spans, each at the rate the core ran it at
// (util/test_cut_wait.hpp). Both rates are the HSI's own (the PLL exact), so
// the timer and the wait's counter count one oscillator and no tolerance
// enters.
//
// The letter:
//   a  A ROUND UNDER A WAIT: the Console asks delay_us(600) and TIM2's
//      compare, 100 us into it, posts a clock round to the power manager,
//      which preempts the wait and switches; the wait lasts at least 600 us
//      and starts again in full, 144 -> 8 MHz and 8 -> 144
//
// build: boards = v203c8,v303cb,v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/delay.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/schedule.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/tim.hpp"
#include "ch32vx03/usart.hpp"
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

using Base = Ch32vx03RubatoPlatform<>;
using Serial = Uart<1, Base>;
constexpr Serial serial;

using Fast = Clock<ClockSource::pll, 144'000'000>;
using Slow = Clock<ClockSource::internal, 8'000'000>;
using SysClock = DynamicClock<Rates<Fast, Slow>, Ticker, Serial>;
constexpr SysClock clock;
constexpr uint8_t r_fast = SysClock::index_of<Fast>();
constexpr uint8_t r_slow = SysClock::index_of<Slow>();

using P = Managed<Base, SysClock>;

using Watch = Tim<2>;
constexpr uint32_t watch_divider = 8u;
/// TIM2's clock is HCLK at both rates: PCLK1 is HCLK / 2 at 144 MHz and the
/// timer doubles a divided bus (RM 3.3.2), PCLK1 is HCLK at 8 MHz.
static_assert(Watch::clock_hz(Fast{}) == Fast::hz && Watch::clock_hz(Slow{}) == Slow::hz);

/// What runs outside the counted cycles after the round (the letter's
/// bounds), in cycles of the rate reached. In the release listing: the wait's
/// own part 45 instructions (the interrupted turn, the restart, the last
/// turn, the return), the Asker's tail and the scheduler's walk back down to
/// the Console under 400, the two traps 29: at six cycles each 2844, rounded
/// up. A wait served twice over would be 600 us more: 3600 cycles at 6 MHz,
/// 4800 at 8.
constexpr uint32_t round_extra = 3'000u;

#include "round_under_wait.inc"

}  // namespace

// ---- target glue ------------------------------------------------------------
BRIO_CH32_VECTOR(usart1_handler) {
    if (Serial::isr()) {
        brio::post<Console>(ConsoleEvent{console_rx});
    }
}

BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }

BRIO_CH32_SCHEDULER_VECTOR(software_handler) { brio::scheduler_trap<K>(); }
BRIO_CH32_SCHEDULER_VECTOR(ecall_m_handler) { brio::scheduler_return<K>(); }

BRIO_CH32_VECTOR(tim2_handler) { on_edge(); }

int main() {
    clock_ok = SysClock::init();
    (void)Serial::init(clock, 115200);
    tick_ok = brio::Ticker::init(clock);
    watch_ok = watch_up();
    brio::Pfic::enable(Watch::irq());
    brio::scheduler_init();

    bench.letter('a', "a clock round under a wait, preempting it: to a slower and to a faster clock",
                 ta_round_under_wait);

    brio::enable_interrupts();
    K::run();
}
