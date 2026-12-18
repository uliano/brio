// test_stm32_rubato_clock - the bench suite of a wait that a preempting
// dispatch's clock round cuts, on the STM32G0 under Rubato, the preemptive
// kernel (kernel/rubato.hpp): cortexm/delay.hpp's delay_us() over the
// DynamicClock (stm32g0/clock.hpp), whose rate a higher object's round
// moves while a lower object's wait is in progress.
//
// A test_<target>_<subject> suite in the bench grammar (util/testbench.hpp)
// that runs INSIDE the kernel it tests: the program is a Rubato pack of
// three objects, from the highest priority down - the power manager (Pm,
// the clock round's one owner), the Asker (the round's reply) and the
// Console - and the Console, the lowest, owns the UART and runs the
// letters in its own dispatch.
//
// NOTHING TO WIRE, NOTHING LIT. The console is USART2 on PA2/PA3, AF1
// (the Nucleo-G0B1RE's ST-LINK virtual COM port, the WeAct G0B1CB's
// header); the suite configures no other pad.
//
// THE CLOCK: two rates, 64 MHz on the PLL in Range 1 and HSI16 undivided
// in Range 2 (the rate a failed switch lands on, which the pack must
// name), the tick and the console its users.
//
// THE RULER THE ROUND DOES NOT MOVE: HSI16 through the MCO multiplexer
// divided by 64 (250 kHz), fed to TIM2's ETR with no pad - external clock
// mode 2, TIM2_AF1.ETRSEL 0100 = MCO, an ETRSEL code RM0444 22.4.25 gives
// the G0B1/G0C1 sales types alone - so TIM2 counts a 4 us wall whatever
// the core runs at (250 kHz is under a quarter of TIMPCLK, 16 MHz at the
// slower rate, as 22.4.3 asks). Both rates are HSI16's own (the PLL's
// input is HSI16, M, N and R exact), so the wall and the wait's SysTick
// count one oscillator and its error cancels: a span reads in HSI16's
// microseconds.
//
// The letter (its bounds' arithmetic beside its verdicts in the code):
//   a  A ROUND UNDER A WAIT: the Console asks delay_us(600) and TIM14's
//      compare, 100 us into the wait, posts a clock round to the power
//      manager, which preempts the Console's dispatch and switches the
//      rate inside the wait - from 64 MHz to 16 MHz (to a slower clock)
//      and from 16 MHz to 64 MHz (to a faster one). The wait must last
//      at least the 600 us asked, and its part after the round must be a
//      whole 600 us again: the wait starts again in full at the rate the
//      round left.
//
// build: boards = g0b1re,g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/post.hpp"
#include "kernel/rubato.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/delay.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/tim.hpp"
#include "stm32g0/usart.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af1}, .rx = {'A', 3, PinFunction::af1}};
using Serial = Uart<2, console_pins>;
constexpr Serial serial;

using Fast = Clock<ClockSource::pll, 64'000'000>;
using Mid = Clock<ClockSource::internal, 16'000'000, PowerRegime::range2>;
using SysClock = DynamicClock<Rates<Fast, Mid>, Ticker, Serial>;
constexpr SysClock clock;
constexpr uint8_t r_fast = SysClock::index_of<Fast>();
constexpr uint8_t r_mid = SysClock::index_of<Mid>();

using P = Managed<Stm32g0RubatoPlatform<>, SysClock>;

using Edge = Tim<14>;
using Wall = Tim<2>;

// ---- the wall ---------------------------------------------------------------
constexpr uint8_t tim2_etrsel_mco = 4;   ///< TIM2_AF1.ETRSEL 0100 = MCO (RM0444 22.4.25)
static_assert(tim_etrsel_has_mco(2), "this suite's wall is TIM2's ETR on MCO: the G0B1/G0C1 sales types");
constexpr uint32_t wall_hz = 16'000'000u / 64u;
constexpr uint32_t wall_step_us = 1'000'000u / wall_hz;   // 4

bool wall_up() {
    if (!Rcc::mco(Rcc::mco_hsi16_code, 6)) {
        return false;
    }
    Wall::bus_clock(true);
    Wall::reset();
    if (!Wall::configure({.prescaler = 0, .period = 0xFFFF'FFFFu})) {
        return false;
    }
    if (!Wall::external_trigger_select(tim2_etrsel_mco)) {
        return false;
    }
    if (!Wall::external_trigger({.clock_mode2 = true})) {
        return false;
    }
    Wall::enable(true);
    return true;
}
uint32_t wall() { return Wall::count(); }

/// The suite's time-outs: the tick's composed cycles (cortexm/ticker.hpp's
/// cycles()), converted at the faster rate. At 16 MHz a budget lasts four
/// times longer in wall time - harmless for a time-out; no span is
/// measured on it.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return Fast::hz; }
};
static_assert(CycleRuler<Ruler>);

TestBench<Serial> bench;

// ---- the pack ---------------------------------------------------------------
using Pm = RateManager<P>;

/// The round's reply: the result, counted, and the wall at its arrival -
/// the first statement after the round, the Asker being the next object
/// down from the manager.
struct Asker : Fsm<Asker, RateOutcome> {
    using Base = Fsm<Asker, RateOutcome>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline EventQueue<Event, 2, P> queue;
    static inline volatile uint8_t answers = 0;
    static inline volatile RateResult last = RateResult::busy;
    static inline volatile uint32_t stamp = 0;
    static inline volatile bool in_wait = false;   ///< the Console was inside its delay_us() at the reply
    static inline volatile bool waiting = false;   ///< written by the Console around its delay_us()
    static void init() { Base::start(&only); }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static Status only(const Event& e) {
        return match(
            e, [](Entry) { return Base::handled(); }, [](Exit) { return Base::handled(); },
            [](RateOutcome o) {
                stamp = wall();
                in_wait = waiting;
                last = o.result;
                answers = static_cast<uint8_t>(answers + 1u);
                return Base::handled();
            });
    }
};

struct ConsoleEvent {
    uint8_t kind;
};
constexpr uint8_t console_rx = 0;

void console_banner();
void console_turn();

/// The lowest object: the UART's owner and the letters' runner.
struct Console {
    using Event = ConsoleEvent;
    static inline EventQueue<Event, 4, P> queue;
    static void init() {
        console_banner();
        bench.prompt();
    }
    static void dispatch(const Event& e) {
        if (e.kind == console_rx) {
            console_turn();
        }
    }
};

using K = Rubato<P, Pm, Asker, Console>;

bool clock_ok = false;
bool tick_ok = false;
bool wall_ok = false;

// ---- the staged round -------------------------------------------------------
/// The round TIM14's compare posts, and the wall at that compare.
volatile uint8_t edge_to = 0;
volatile uint32_t edge_stamp = 0;
volatile bool edge_fired = false;

/// A round asked from the Console's dispatch: the post runs the manager
/// (above the Console) and then the Asker before it returns (road 2); the
/// answer is awaited all the same, a 100 ms budget at most.
RateResult ask(uint8_t to) {
    const uint8_t before = Asker::answers;
    if (!post<Pm>(RateRequested{SysClock::rate_hz(to), reply_to<Asker, RateOutcome>()})) {
        return RateResult::busy;
    }
    if (!wait_until<Ruler>([&] { return Asker::answers != before; }, 100'000u)) {
        return RateResult::busy;
    }
    return Asker::last;
}

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

// THE BOUNDS, DERIVED.
//  - The wall: two readings bracket a true span T as T - 4 < 4 x counts <
//    T + 4 (one 4 us step either way); the ETR's resynchronization moves
//    an edge by under one TIMPCLK cycle, 62.5 ns at 16 MHz, inside the
//    rounding below. The wait's SysTick and the wall count HSI16 alike,
//    so no oscillator error enters.
//  - The whole wait, t0 to t1, is at least the 600 us asked: counts >
//    600 / 4 - 1 = 149, so at least 150.
//  - The wait after the round, the Asker's stamp h1 to t1: the round has
//    returned (its last step is the reply the Asker stamps), the Console
//    resumes, sees the count moved, and starts again in full at the new
//    rate - 600 us of the new rate's cycles after h1 at the least: at
//    least 150 counts. Its ceiling is 600 us and what the release
//    listing runs outside the counted cycles between h1 and t1 - the
//    Asker's tail, the scheduler's way back into the Console's dispatch,
//    the interrupted poll, the restart, the last poll past the deadline,
//    the return and the read of t1 - counted there: after_extra_us below.
//    A wait that carried its progress over instead would read about 125
//    counts (500 us: the 100 us before the round already counted); one
//    that ended at once - the plain wait's answer when the period it read
//    at its entry no longer matches SysTick's (the wrap folded with the
//    old period) - under 10.
//  - The phase: the wait begins with SysTick's VAL between the lead's
//    cycles plus 1/64 of a period and the lead's cycles plus 3/16 of it,
//    so at 64 MHz (1000 us periods, the 100 us lead under a fifth of
//    one) the round lands with VAL in the last fifth of the period, never
//    across a wrap: the condition the old wait's early answer needs to be
//    certain on the fall to a slower clock (the report's derivation). The
//    rise from 16 MHz needs no phase: the old wait's 32-bit delta wraps
//    whatever VAL held.
constexpr uint32_t asked_us = 600u;
constexpr uint32_t lead_us = 100u;
constexpr uint32_t whole_min = asked_us / wall_step_us;   // 150
constexpr uint32_t after_min = asked_us / wall_step_us;   // 150
/// What runs between h1 and t1 besides the 600 us spin, bounded from the
/// release listing, each piece at most as often as the path can take it
/// and every instruction of the piece counted once at its worst
/// Cortex-M0+ cost (TRM 3.3: a load or store 2 cycles, a branch 2 as if
/// taken, BL 3, PUSH and POP 1+N, POP with the pc 3+N): the Asker's
/// handler (27 instructions, 44 cycles) and Fsm::follow (20, 43);
/// Rubato::activate()'s scan, at most one pass per object of the pack -
/// three passes of its dispatch loop (122, 200 each, 600); the
/// scheduler's way out, scheduler_thread, request_scheduler, the SVC and
/// PendSV handlers (15, 24; 9, 17; 19, 36; 15, 22); the wait itself
/// whole, the interrupted turn's rest, the restart, the last turn and the
/// exit all inside it (105, 168); the caller's 10 instructions to t1's
/// read (20): 586 instructions, 974 cycles. A flash wait state on every
/// instruction's fetch - 1 at 16 MHz in Range 2, 2 at 64 MHz (RM0444
/// 3.3.4) - and the two exceptions' entry and return, 60 cycles: 974 +
/// 586 + 60 = 1620 cycles, 101.3 us at 16 MHz (974 + 1172 + 60 = 2206,
/// 34.5 us at 64 MHz). The ceiling keeps 140 us, 38.7 us above that
/// count. A wait started again twice would read 300 counts or more.
constexpr uint32_t after_extra_us = 140u;
constexpr uint32_t after_max = (asked_us + after_extra_us) / wall_step_us + 1u;   // 186

struct RoundRun {
    bool from_done = false;
    bool phased = false;
    bool fired = false;
    bool served = false;
    bool done = false;
    bool inside = false;
    bool at_to = false;
    uint32_t before = 0;   ///< t0 to the compare
    uint32_t round = 0;    ///< the compare to the Asker's stamp
    uint32_t after = 0;    ///< the Asker's stamp to t1
    uint32_t whole = 0;    ///< t0 to t1
};

RoundRun round_under_wait(uint8_t from, uint8_t to) {
    RoundRun r{};
    console_drain();
    r.from_done = ask(from) == RateResult::done && SysClock::rate_index() == from;
    console_drain();   // the round below must not wait for the console's line
    const uint32_t mhz = SysClock::rate_hz(from) / 1'000'000u;
    const uint32_t period = SysTick->LOAD + 1u;
    const uint32_t lead = lead_us * mhz;
    r.phased = wait_until<Ruler>(
        [&] {
            const uint32_t v = SysTick->VAL;
            return v >= lead + period / 64u && v <= lead + (period * 3u) / 16u;
        },
        10'000u);
    edge_to = to;
    edge_fired = false;
    const uint8_t before_answers = Asker::answers;
    Edge::enable(false);
    Edge::set_count(0);
    Edge::clear_flags(Edge::compare_flag(0));
    (void)Edge::set_compare(0, lead);
    Edge::interrupts(Edge::compare_interrupt(0), true);
    const uint32_t t0 = wall();
    Edge::enable(true);
    Asker::waiting = true;
    r.served = delay_us(clock, asked_us);
    Asker::waiting = false;
    const uint32_t t1 = wall();
    Edge::enable(false);
    Edge::interrupts(Edge::compare_interrupt(0), false);
    r.fired = edge_fired;
    r.done = Asker::answers != before_answers && Asker::last == RateResult::done;
    r.inside = Asker::in_wait;
    r.at_to = SysClock::rate_index() == to;
    r.before = edge_stamp - t0;
    r.round = Asker::stamp - edge_stamp;
    r.after = t1 - Asker::stamp;
    r.whole = t1 - t0;
    print(serial, "  ", SysClock::rate_hz(from), " -> ", SysClock::rate_hz(to), " Hz: delay_us(", asked_us, ") ",
          r.served ? "served" : "REFUSED", " in ", r.whole, " wall counts of 4 us (at least ", whole_min, "): ", r.before,
          " before the round, ", r.round, " in it, ", r.after, " after it (", after_min, " .. ", after_max, ")",
          r.phased ? "" : ", NOT PHASED", r.fired ? "" : ", THE COMPARE NEVER FIRED", r.done ? "" : ", THE ROUND NOT DONE",
          r.inside ? "" : ", THE ROUND OUTSIDE THE WAIT", crlf);
    return r;
}

void ta_round_under_wait() {
    if (!wall_ok) {
        bench.verdict("the wall: TIM2 counting MCO = HSI16/64", false);
        return;
    }
    const RoundRun slower = round_under_wait(r_fast, r_mid);
    const RoundRun faster = round_under_wait(r_mid, r_fast);
    console_drain();
    (void)ask(r_fast);
    auto setup = [](const RoundRun& f) {
        return f.from_done && f.phased && f.fired && f.done && f.inside && f.at_to;
    };
    auto whole = [](const RoundRun& f) { return f.served && f.whole >= whole_min; };
    auto after = [](const RoundRun& f) { return f.after >= after_min && f.after <= after_max; };
    bench.verdict("each round staged inside the wait: the rate left reached, the wait phased, TIM14's compare "
                  "posted the round, the manager preempted the wait and switched, done, at the rate asked",
                  setup(slower) && setup(faster));
    bench.verdict("a round to a slower clock (64 -> 16 MHz): the wait served, at least 600 us (150 wall counts)",
                  whole(slower));
    bench.verdict("a round to a FASTER clock (16 -> 64 MHz): the wait served, at least 600 us (150 wall counts)",
                  whole(faster));
    // after_min = 600 / 4 = 150; after_max = (600 + 140) / 4 + 1 = 186 (THE BOUNDS above).
    bench.verdict("both rounds: the wait after the round alone started again in full, 600 .. 744 us (150 .. 186 "
                  "wall counts)",
                  after(slower) && after(faster));
}

void console_banner() {
    print(serial, crlf, "boot: clk=", clock_ok ? "PLL64" : "FAILED", " tick=", tick_ok ? "SysTick" : "FAILED",
          " wall=", wall_ok ? "TIM2 on MCO = HSI16/64" : "FAILED", crlf);
    print(serial, "test_stm32_rubato_clock - a clock round under a wait, preempting it, on the STM32G0", crlf);
    bench.menu();
}

void console_turn() {
    uint8_t c = 0;
    while (Serial::read_byte(c)) {
        if (c == '\r' || c == '\n') {
            continue;
        }
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            console_banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void BRIO_STM32G0_USART2_HANDLER() {
    if (Serial::isr()) {
        brio::post<Console>(ConsoleEvent{console_rx});
    }
}

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

extern "C" [[gnu::naked]] void PendSV_Handler() { brio::scheduler_exception<K>(); }
extern "C" [[gnu::naked]] void SVC_Handler() { brio::scheduler_return(); }

/// TIM14's compare: the edge disarmed, the wall stamped, the round posted
/// to the manager - which runs as this handler returns, over the
/// Console's wait.
extern "C" void TIM14_IRQHandler() {
    Edge::interrupts(Edge::compare_interrupt(0), false);
    Edge::clear_flags(Edge::compare_flag(0));
    edge_stamp = wall();
    edge_fired = true;
    (void)brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(edge_to), brio::reply_to<Asker, brio::RateOutcome>()});
}

int main() {
    clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    tick_ok = brio::Ticker::init(clock);
    wall_ok = wall_up();
    Edge::init();
    (void)Edge::configure(brio::TimConfig{.prescaler = 0, .period = 0xFFFFu});
    brio::Nvic::enable(Edge::irq());
    brio::scheduler_init();

    bench.letter('a', "a clock round under a wait, preempting it: to a slower and to a faster clock",
                 ta_round_under_wait);

    (void)serial_ok;
    brio::enable_interrupts();
    K::run();
}
