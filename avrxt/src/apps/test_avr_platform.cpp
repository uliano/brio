// test_avr_platform - the PLATFORM test SUITE for the AVR DA/DB target:
// everything the kernel stands on that is not a peripheral driver. The
// short-wait role (avrxt/delay.hpp), the Platform concept's AVR
// realization (avrxt/platform.hpp: critical section, idle/sleep,
// the timebase, atomic_width, the panic breadcrumb) and the reset side
// of the story (avrxt/reset.hpp: RSTCTRL and the watchdog).
//
// Reference test of those three headers (docs/avrxt/platform.md): keep
// it passing.
//
// Every timing here is COUNTED IN CLK_PER CYCLES, not estimated: a TCB
// pair (TCB1+TCB2) cascaded into one 32-bit counter at CLK_PER is the
// stopwatch, latched by a software event on its snapshot channel. Each
// measurement subtracts the cost of two back-to-back stamps, so what is
// reported is the cycle cost of the code between them. Interrupts are
// masked around the fine measurements: the numbers are exact, not
// statistical.
//
// Bench diagnostic, NOT a kernel app (sequential, blocking). Console on
// USART2 ALT1 (PF4/PF5) at 460800. No pin is driven, nothing to wire.
// Event channels 4 (the cascade's carry) and 5 (its snapshot).
//
// Test i RESETS THE BOARD sixteen times on purpose - the last ten the
// watchdog's other periods, 8 ms to 8 s, each timed through a STANDBY
// sleep (some sixteen seconds in all) - and carries its own verdicts
// across the resets in a .noinit token, so `z` still ends with one ALL:
// line. It is always run last.
//
// Commands: ? | a folded delay | b runtime delay | c delay across a
// commit | d delay_cycles | e critical section | f idle | g ring and
// queue on the silicon | h timebase | k the kernel's turns | t a trace
// read whole beside a stamping handler | v the clock failure body
// beside the program's reads | w the idle path against an edge placed
// to the cycle | i panic breadcrumb across real resets | z = all
//
//   t  WHOLE READS: TCB0 stamps a one-slot util/trace.hpp ring at 50 kHz,
//      each mark its own number (the tag the number's low byte), while
//      the loop reads the slot back with at() and the 32-bit count with
//      count() for a second. The AVR loads both a byte at a time, so a
//      read the handler lands inside would hand back halves of two
//      marks; the trace copies each under the platform's mask, and the
//      verdicts judge every read whole.
//   v  THE CLOCK FAILURE BESIDE THE PROGRAM: the detector watching the
//      main clock, its failure forced by CFDTST 512 times with its vector
//      off, while the loop calls run_begins() and reads state() and hz();
//      TCB0's handler then enables the vector one cycle later each trial,
//      so the dynamic clock's failure body first enters at every
//      instruction boundary of the loop's turn in turn. The failure's
//      mark must never be lost under the program's own write of the
//      clock's state, and hz() must read one rate or the other, never
//      half of each. A dry trial first times the turn, which the sweep
//      must span. Between failures the crystal is brought back by init().
//      The DB and the EA (the DA has no detector).
//
// The two letters of the idle contract (design/kernel.md section 11):
//   w  NO LOST WAKE: TCB0's compare, started at a known store, raises
//      its interrupt P cycles later, P = 0..255, and the kernel's own
//      shape runs against it - a masked check, idle(), until one edge
//      (and, a second pass, two: the second edge then walks across the
//      handler, idle()'s tail and the loop that re-enters the sleep).
//      Three paths of idle(): the default (it arms IDLE itself), the
//      power manager's (IDLE armed beforehand, idle() takes it), and
//      the same with STANDBY armed and the two timers running in
//      standby. TCB3, restarted at every try, is the RESCUE: a try it
//      ends is a wake idle() lost (the alarm stops itself at its last
//      edge, so nothing else could end that sleep). Prints the profile
//      of edge-to-loop cycles over P - where the edge stops finding the
//      core awake and starts finding it asleep.
//   k  ONE TURN PER WAKE: a Tenuto pack of three quiet AOs, two with a
//      periodic time event, turned as Tenuto::run() turns it over 100
//      PIT ticks with the tick the only interrupt (once with idle()'s
//      own IDLE, once with IDLE armed beforehand), and what one quiet
//      turn costs - measured with an interrupt pending, so its idle()
//      returns at once.

// build: boards = db48,db64,da48,ea48
// build: monitor_speed = 460800

#include <avr/interrupt.h>
#include <stdint.h>
#include <atomic>
#include <optional>

#include "avrxt/clock.hpp"
#include "avrxt/delay.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/platform.hpp"
#include "avrxt/reset.hpp"
#include "avrxt/tcb.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/usart.hpp"
#include "avrxt/userrow.hpp"
#include "avrxt/sleep.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/panic.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/test_rate.hpp"
#include "util/print.hpp"
#include "util/ring.hpp"
#include "util/test_wait.hpp"
#include "util/trace.hpp"

#include "board.hpp"

// The board's HF clock: its source and rate are the board file's.
using SysClock = board::Clock;   // the board's HF source (board.hpp)
constexpr SysClock clock;

/// The suite's own reset-surviving breadcrumb: test i spans sixteen resets
/// and its verdicts, its tallies and the record it expects to find have
/// to cross them, so `z` can still close with one ALL: line.
///
/// It lives at namespace scope and is `inline` on purpose. gcc gives an
/// INLINE variable with a custom section attribute a COMDAT group and a
/// plain one none, and the two section types cannot be merged: the
/// platform's own panic_record_ is a static inline member, so this must
/// be inline too or the link fails with a section type conflict.
struct Token {
    uint16_t magic;
    uint16_t canary;
    uint8_t phase;        ///< which reset we are waiting for (0 = none pending)
    uint8_t in_all;       ///< the run was `z`: close with the ALL: line
    uint8_t note;         ///< phase 2: 1 = the window violation did NOT reset us
    uint8_t code;         ///< the PanicCode written before the reset
    uint8_t context;      ///< its context byte
    uint16_t all_pass;    ///< tallies banked by the tests before this one
    uint16_t all_fail;
    uint16_t i_pass;      ///< test i's own tallies so far
    uint16_t i_fail;
    uint16_t wakes;       ///< phases 5/6: the sleeps woken before the watchdog reset
    uint16_t all_skip;    ///< the skips banked with all_pass / all_fail
    uint8_t sweep;        ///< phase 7: the index of the period whose reset is pending
};
[[gnu::section(".noinit")]] inline volatile Token token;

namespace {

using namespace brio;

using P = AvrPlatform;
using Serial = Uart<2, Route::alt1>;
constexpr Serial serial;
using DynClock = DynamicClock<SysClock, Serial>;
using DynClockRounds = brio::RateRound<brio::Managed<brio::AvrPlatform, DynClock>>;   // its one switch: a clock round

// ---- the instrument ----------------------------------------------------------
using Alarm = Tcb<0>;                ///< f's wake source, g's producer pace, w's edge
using Rescue = Tcb<3>;               ///< w's rescue: a try it ends is a lost wake
using WatchLo = Tcb<1>;
using WatchHi = Tcb<2>;
using Watch = CascadedCounter<WatchLo, WatchHi>;
using ChCarry = EventChannel<4>;
using ChSnap = EventChannel<5>;

constexpr uint32_t crystal_hz = SysClock::hz;
/// CLK_PER cycles in one PIT tick (24e6 / 1024 on the DA/DB boards,
/// 20e6 / 1024 on the EA board).
constexpr uint32_t cycles_per_tick = crystal_hz / Ticker::ticks_per_second;
/// The letters' arithmetic was first written at 24 MHz and keeps its
/// literal text there; at any other board rate (the AVR EA board's 20 MHz)
/// the same verdicts are derived from the rate.
constexpr bool at24 = crystal_hz == 24'000'000u;
constexpr uint32_t mhz = crystal_hz / 1'000'000u;

/// The 32-bit CLK_PER stamp: a software event latches both halves.
uint32_t cycles_now() { return Watch::read(); }

/// The cascade read as CLK_PER cycles: the ruler of the console drain and
/// of the waits inside a masked section (k's raised flag). Not the kernel
/// tick, because the tick is paused through f's second part and all of w
/// while the drain still runs there; the cascade runs in every letter and
/// every boot of i. Never polled while a handler stamps the cascade too
/// (f's alarm, alarm_mode 1): a software snapshot taken in the loop would
/// race the handler's own.
struct Ruler {
    static uint32_t now() { return Watch::read(); }
    static constexpr uint32_t hz() { return crystal_hz; }
};

void stopwatch_init() {
    Watch::init(TcbClock::div1, ChCarry{}, ChSnap{});
    Watch::reset();
}

// ---- shared with the ISRs -----------------------------------------------------
volatile uint8_t alarm_mode = 0;      ///< 0 off, 1 = f's alarm, 2 = g's producer, 3 = w's edge, 4 = t's stamps, 5 = v's placed failure
volatile uint32_t alarm_stamp = 0;
volatile bool alarm_ran = false;
volatile uint8_t edge_hits = 0;       ///< w: the alarm's edges taken in this try
volatile uint8_t edge_stop = 1;       ///< w: the edge at which the alarm parks
volatile uint8_t rescue_hits = 0;     ///< w: the rescue's edges, ever

Ring<uint16_t, 64, P> ring;
static_assert(P::atomic_width == 1, "the AVR core moves one byte atomically");
static_assert(decltype(ring)::lock_free,
              "an 8-bit index fits atomic_width: this ring must compile to the "
              "LOCK-FREE path, with no interrupt masking in push/pop");
volatile uint16_t produce_seq = 0;
volatile uint16_t produce_limit = 0;
volatile uint16_t produce_rejects = 0;

/// v's: the failure body's entries in the detector's vector.
volatile uint8_t cfd_entries = 0;

/// t's: the ring TCB0 stamps in alarm_mode 4, one slot, so every read of
/// at(0) meets the slot the handler writes; and the mark's number, the
/// handler's alone.
Trace<1, P> race_trace;
volatile uint16_t race_seq = 0;

// ---- the breadcrumb token (spans the resets of test i) -------------------------
constexpr uint16_t token_magic = 0x5A17;
constexpr uint16_t token_canary = 0xC3A5;

// What this boot was caused by, and what it inherited. Sampled by main()
// before anything else can disturb either.
ResetFlags boot_reset{};
std::optional<PanicRecord> boot_record;
bool boot_record_twice = false;

/// A reporter that ends the panic in a software reset: the composition
/// kernel/panic.hpp advertises ("reset now and report at next boot").
struct ResetReporter {
    [[noreturn]] static void report(PanicCode, uint8_t) { Reset::software(); }
};

// ---- tiny test harness --------------------------------------------------------
uint16_t passed = 0, failed = 0;
uint8_t skipped = 0;
bool in_all_run = false;

void verdict(const char* name, bool ok) {
    if (ok) ++passed; else ++failed;
    print(serial, "  ", ok ? "PASS" : "FAIL", "  ", name, crlf);
}
/// A check this board cannot run, counted apart from passes and failures
/// in TestBench's grammar (util/testbench.hpp, "SKIP  <reason>").
void skip(const char* reason) {
    if (skipped != 0xFFu) ++skipped;
    print(serial, "  SKIP  ", reason, crlf);
}
/// A tally line: "N pass, M fail", then ", K skipped" when K is not zero.
void tally(const char* head, uint16_t p, uint16_t f, uint16_t s) {
    print(serial, head, p, " pass, ", f, " fail");
    if (s != 0u) print(serial, ", ", s, " skipped");
    print(serial, crlf);
}
bool near(int32_t a, int32_t b, int32_t tol) {
    const int32_t d = a > b ? a - b : b - a;
    return d <= tol;
}

/// The cost of two back-to-back stamps: what every measurement below
/// subtracts. Constant to the cycle (interrupts masked, min of eight).
uint32_t stamp_cost() {
    uint32_t best = 0xFFFFFFFFu;
    for (uint8_t i = 0; i < 8; ++i) {
        P::CriticalSection cs;
        const uint32_t a = cycles_now();
        const uint32_t b = cycles_now();
        if (b - a < best) best = b - a;
    }
    return best;
}

/// CLK_PER cycles spent inside f(), interrupts masked, best of eight.
template <typename F>
uint32_t cycles_of(uint32_t cost, F f) {
    uint32_t best = 0xFFFFFFFFu;
    for (uint8_t i = 0; i < 8; ++i) {
        P::CriticalSection cs;
        const uint32_t a = cycles_now();
        f();
        const uint32_t b = cycles_now();
        if (b - a < best) best = b - a;
    }
    return best - cost;
}

/// Every queued console byte off the wire, bounded on the cascade
/// (util/test_wait.hpp): false on a wedged console.
bool console_drain() { return brio::console_drain<Ruler, Serial>(); }

/// The drain before a timed window, acted on: a console still busy after
/// the drain's budget fails a verdict, and the caller does not open the
/// window (the transmit interrupt would land inside it).
bool drained_for_window() {
    if (console_drain()) return true;
    verdict("the console drained before the timed window", false);
    return false;
}

/// A switch of the dynamic clock from a letter: the console - one of the
/// clock's users, kept busy by the letter's own prints - drained first,
/// then the switch once, its answer judged (docs/design/clock.md: a user
/// with a byte in flight answers busy and nothing moves).
bool switched(uint32_t hz) {
    (void)console_drain();
    return DynClockRounds::set(hz) == brio::RateChange::done;
}

/// A spin on a flag an interrupt handler sets, or on the tick count,
/// bounded with no clock read in the loop: TCB3 counts CLK_PER / 2 to
/// TOP, a period of 131072 cycles (5.46 ms at 24 MHz, 6.55 ms at 20 MHz),
/// and the spin gives up after `periods` of them. The shared waits
/// (util/test_wait.hpp) read a clock every turn - the tick under a mask,
/// which delays the handler whose entry f measures, and stops while the
/// tick is paused; the cascade, which f's alarm stamps from its handler -
/// so the letters that time a handler's entry, or wait on the tick
/// itself, use this instead. TCB3 is w's rescue there and free everywhere
/// else; its interrupt stays off (init clears INTCTRL). True when done()
/// held, asked once more after the last period.
template <typename F>
bool spin_until(F done, uint16_t periods) {
    (void)Rescue::init({.mode = TcbMode::periodic, .clock = TcbClock::div2, .compare = 0xFFFF});
    uint16_t seen = 0;
    while (!done()) {
        if (Rescue::capt_flag()) {
            Rescue::clear_capt();
            if (++seen >= periods) {
                Rescue::disable();
                return done();
            }
        }
    }
    Rescue::disable();
    return true;
}

/// TCB3's periods in `ms` milliseconds, rounded up, at the board rate.
constexpr uint16_t rescue_periods(uint32_t ms) {
    return static_cast<uint16_t>((ms * (crystal_hz / 1000u) + 131071u) / 131072u);
}

/// The next edge of the kernel tick, bounded at 10 ms (ten periods of the
/// 1024 Hz tick): false when the tick does not run.
bool tick_edge() {
    const uint32_t t = P::now();
    return spin_until([t] { return P::now() != t; }, rescue_periods(10));
}

void quiesce() {
    alarm_mode = 0;
    Alarm::enable_capt_interrupt(false);
    Alarm::disable();
    Rescue::enable_capt_interrupt(false);
    Rescue::disable();
    (void)Watchdog::off();
    Ticker::init();
    stopwatch_init();
    ring.clear();
    produce_rejects = 0;
    produce_limit = produce_rejects;
    produce_seq = produce_limit;
}

// ---- a the folded path ---------------------------------------------------------
// A static Clock and a compile-time `us`: delay_us folds the cycle count
// and __builtin_avr_delay_cycles emits the tightest loop. The measured
// cost must be the nominal cycle count plus a small constant, and must
// never be SHORT - "at least" is the whole contract.
void ta_folded() {
    print(serial, "a delay_us, folded path (static clock, constant us)", crlf);
    quiesce();
    const uint32_t cost = stamp_cost();
    print(serial, "  two back-to-back stamps cost ", cost, " CLK_PER cycles "
                  "(subtracted from every figure below)", crlf);

    struct Row { uint32_t us; uint32_t measured; };
    Row rows[6] = {
        {1, cycles_of(cost, [] { delay_us(clock, 1); })},
        {2, cycles_of(cost, [] { delay_us(clock, 2); })},
        {5, cycles_of(cost, [] { delay_us(clock, 5); })},
        {10, cycles_of(cost, [] { delay_us(clock, 10); })},
        {50, cycles_of(cost, [] { delay_us(clock, 50); })},
        {100, cycles_of(cost, [] { delay_us(clock, 100); })},
    };
    bool at_least = true;
    int32_t lo = 0x7FFFFFFF, hi = -0x7FFFFFFF;
    for (const Row& r : rows) {
        const uint32_t nominal = r.us * (crystal_hz / 1'000'000u);
        const int32_t over = static_cast<int32_t>(r.measured) - static_cast<int32_t>(nominal);
        if (over < 0) at_least = false;
        if (over < lo) lo = over;
        if (over > hi) hi = over;
        print(serial, "  ", r.us, " us: ", r.measured, " cycles, nominal ", nominal,
              ", overhead ", over, crlf);
    }
    verdict("every folded delay is at least as long as asked", at_least);
    print(serial, "  path overhead spans ", lo, " .. ", hi, " cycles", crlf);
    // A per-us cost of one cycle would spread the rows by 99 cycles (1 us
    // to 100 us); the call sites' own register moves differ by a few: 4.
    verdict("the overhead is a small constant, not a per-us cost", hi - lo <= 4);

    // The fold really happened: the same 10 us through a value the
    // compiler cannot see is measurably more expensive (the runtime
    // path computes its loop count). firmware.lst confirms the shape.
    volatile uint32_t opaque = 10;
    const uint32_t runtime10 = cycles_of(cost, [&] { delay_us(clock, opaque); });
    print(serial, "  10 us folded=", rows[3].measured, " vs the same call with an "
                  "opaque us=", runtime10, " cycles", crlf);
    verdict("the constant call took the folded path (cheaper than the loop)",
            rows[3].measured < runtime10);
    quiesce();
}

// ---- b the runtime path --------------------------------------------------------
// A volatile defeats __builtin_constant_p, so delay_us takes the
// fixed-point branch of delay_us_at<hz>: loops = ceil(us * mult / 2^12)
// with mult = ceil(hz/4e6 in Q4.12) folded from the static rate - a
// 16x16 multiply and a shift, never a division. Nominal is unchanged
// (ceil to whole 4-cycle loops).
void tb_runtime() {
    print(serial, "b delay_us, runtime path (the 4-cycle loop)", crlf);
    quiesce();
    const uint32_t cost = stamp_cost();
    // A compile-time fact, so a compile-time check: no run can fail it.
    static_assert(cycles_per_us(crystal_hz) == mhz, "cycles_per_us(the board rate) is its whole MHz");
    const uint8_t cpu = cycles_per_us(crystal_hz);
    print(serial, "  cycles_per_us(", crystal_hz, " Hz) = ", cpu, crlf);

    struct Row { uint32_t us; uint32_t measured; };
    volatile uint32_t v = 0;
    Row rows[6];
    const uint32_t list[6] = {1, 2, 5, 10, 50, 100};
    for (uint8_t i = 0; i < 6; ++i) {
        v = list[i];
        rows[i] = {list[i], cycles_of(cost, [&] { delay_us(clock, v); })};
    }
    bool at_least = true;
    int32_t lo = 0x7FFFFFFF, hi = -0x7FFFFFFF;
    for (const Row& r : rows) {
        const uint32_t nominal = r.us * cpu;
        const uint32_t loops = (r.us * cpu + 3u) / 4u;
        const int32_t over = static_cast<int32_t>(r.measured) - static_cast<int32_t>(nominal);
        if (over < 0) at_least = false;
        if (over < lo) lo = over;
        if (over > hi) hi = over;
        print(serial, "  ", r.us, " us: ", r.measured, " cycles, nominal ", nominal,
              " (", loops, " loops of 4), overhead ", over, crlf);
    }
    verdict("every runtime delay is at least as long as asked", at_least);
    print(serial, "  path overhead spans ", lo, " .. ", hi, " cycles", crlf);
    // The rows round up to whole 4-cycle loops (up to 3 cycles each way)
    // and the call sites' moves differ by a few; a per-us cost of one cycle
    // would spread them by 99: 6.
    verdict("the overhead is a constant, not a per-us cost", hi - lo <= 6);

    if constexpr (at24) {
        // The ceil is what makes 1 us honest: 24 cycles is exactly 6 loops
        // (each row above prints its loop count). The bare loop, without
        // the delay_us wrapper: the pure cost of _delay_loop_2's own
        // iteration.
        const uint32_t bare = cycles_of(cost, [] { delay_us_runtime(24, 1); });
        print(serial, "  delay_us_runtime(24, 1) alone: ", bare, " cycles (6 loops = 24)", crlf);
        verdict("the bare loop is at least its nominal 24 cycles", bare >= 24);
    } else {
        // The ceil is what makes 1 us honest: mhz cycles in ceil(mhz / 4)
        // loops (20 cycles = exactly 5 loops at 20 MHz).
        constexpr uint32_t loops1 = (mhz + 3u) / 4u;
        const uint32_t bare = cycles_of(cost, [] { delay_us_runtime(mhz, 1); });
        print(serial, "  delay_us_runtime(", mhz, ", 1) alone: ", bare, " cycles (", loops1,
              " loops = ", 4u * loops1, ")", crlf);
        verdict("the bare loop is at least its nominal loops x 4 cycles", bare >= 4u * loops1);
    }
    quiesce();
}

// ---- c across a clock commit -----------------------------------------------------
// A DynamicClock's rate is one of a DISCRETE set the type knows
// (source_hz over the twelve prescalers), so delay_us dispatches on the
// current rate INDEX into per-rate branches folded at compile time: no
// division ever runs at wait time, and the per-rate Q4.12 factor makes
// the microsecond arithmetic exact even at sub-MHz rates. The delay
// must stay honest at each rate, the fixed cost must be small (the
// ceiling verdict is what bars a runtime division from creeping back
// in), and at 1.5 MHz there must be no 4/3 overshoot.
void tc_rebase() {
    if constexpr (at24) {
        print(serial, "c delay_us under DynamicClock: the index dispatch, 24 -> 12 -> 24 MHz and 1.5 MHz exact", crlf);
    } else {
        print(serial, "c delay_us under DynamicClock: the index dispatch, ", mhz, " -> ", mhz / 2u,
              " -> ", mhz, " MHz and ", crystal_hz / 16u, " Hz exact", crlf);
    }
    quiesce();
    const bool dyn_ok = DynClock::init();
    // The console is about to be re-owned: a byte still in flight would be
    // cut. Nothing is timed here, so a drain that runs out costs only that
    // byte, and the verdicts below still say what they found.
    (void)console_drain();
    Serial::init(DynClock{}, 460800);
    verdict("DynamicClock init (boot = the crystal)", dyn_ok);
    const uint32_t cost = stamp_cost();

    // Each rate is measured TWICE, at 1000 and 2000 us. The difference
    // is the delay's per-microsecond cost with the call's fixed cost
    // removed; 2*d1 - d2 is that fixed cost. Milliseconds, not
    // microseconds: on this path the fixed part is large enough to hide
    // the thing being measured.
    struct Leg { uint32_t hz; uint32_t d1; uint32_t d2; };
    Leg legs[3];
    volatile uint32_t v = 1000;

    legs[0].hz = crystal_hz;
    legs[0].d1 = cycles_of(cost, [&] { delay_us(DynClock{}, v); });
    v = 2000;
    legs[0].d2 = cycles_of(cost, [&] { delay_us(DynClock{}, v); });
    verdict(at24 ? "switch to 12 MHz" : "switch to half the board rate", switched(crystal_hz / 2u));
    legs[1].hz = crystal_hz / 2u;
    v = 1000;
    legs[1].d1 = cycles_of(cost, [&] { delay_us(DynClock{}, v); });
    v = 2000;
    legs[1].d2 = cycles_of(cost, [&] { delay_us(DynClock{}, v); });
    verdict(at24 ? "back to 24 MHz" : "back to the board rate", switched(crystal_hz));
    legs[2].hz = crystal_hz;
    v = 1000;
    legs[2].d1 = cycles_of(cost, [&] { delay_us(DynClock{}, v); });
    v = 2000;
    legs[2].d2 = cycles_of(cost, [&] { delay_us(DynClock{}, v); });

    bool honest = true, slope_exact = true, fixed_same = true;
    uint32_t fixed0 = 0;
    for (uint8_t i = 0; i < 3; ++i) {
        const Leg& l = legs[i];
        const uint32_t us = static_cast<uint32_t>(
            (static_cast<uint64_t>(l.d1) * 1'000'000u) / l.hz);
        const uint32_t slope = l.d2 - l.d1;
        const uint32_t slope_us = static_cast<uint32_t>(
            (static_cast<uint64_t>(slope) * 1'000'000u) / l.hz);
        const uint32_t fixed = 2u * l.d1 - l.d2;
        if (us < 1000u) honest = false;
        // Each call rounds up to whole 4-cycle loops: the slope is off by
        // at most 4 cycles, under half a microsecond at 10 MHz and up, and
        // the conversion truncates one more: +-1 us.
        if (!near(static_cast<int32_t>(slope_us), 1000, 1)) slope_exact = false;
        if (i == 0) fixed0 = fixed;
        // The dispatch is a chain of rate compares: a rate one position
        // further costs one more compare and branch (a 32-bit compare,
        // five to six cycles), and the legs sit within one position.
        else if (!near(static_cast<int32_t>(fixed), static_cast<int32_t>(fixed0), 8)) {
            fixed_same = false;
        }
        print(serial, "  at ", l.hz, " Hz: 1000 us -> ", l.d1, " cycles (", us,
              " us), 2000 us -> ", l.d2, "; per-1000-us slope ", slope, " cycles = ",
              slope_us, " us; fixed call cost ", fixed, " cycles", crlf);
    }
    verdict("1000 us stays at least 1000 us at every rate", honest);
    verdict("the per-us cost is exact at every whole-MHz rate", slope_exact);
    verdict("the fixed call cost does not depend on the rate", fixed_same);
    print(serial, "  that fixed cost is the index dispatch plus the shared "
                  "fixed-point tail - no division runs at wait time.", crlf);
    // A 32-bit division on this core is several hundred cycles; the
    // dispatch and the fixed-point tail without it are well under 200.
    verdict("the fixed cost stays under 200 cycles (the runtime division "
            "must not come back)", fixed0 < 200u);

    // A CONSTANT us under the dynamic clock: each dispatch branch folds
    // its own exact loop, so the only runtime cost is the index chain.
    const uint32_t k1000 = cycles_of(cost, [] { delay_us(DynClock{}, 1000); });
    if constexpr (at24) {
        print(serial, "  constant 1000 us at 24 MHz through the dispatch: ", k1000,
              " cycles (nominal 24000)", crlf);
    } else {
        print(serial, "  constant 1000 us at ", mhz, " MHz through the dispatch: ", k1000,
              " cycles (nominal ", 1000u * mhz, ")", crlf);
    }
    verdict("a constant us under DynamicClock is at least nominal", k1000 >= 1000u * mhz);
    // The alternative is the runtime path, whose own overhead (letter b)
    // is over a hundred cycles: the folded branch costs only its compares.
    verdict("and its overhead is the dispatch alone, under 100 cycles",
            k1000 - 1000u * mhz < 100u);

    // The sub-MHz honesty. 1.5 MHz is 24 MHz / 16, a rate the prescaler
    // really reaches. Whole-cycles-per-us rounding - still what the
    // stored-byte helper does: cycles_per_us(1.5 MHz) = 2 - would run
    // every delay at 4/3 of nominal; the dispatch's Q4.12 factor for
    // this rate is exact (1536/4096 = 0.375 loops/us), so the slope is
    // 1000 us and not 1333. The console cannot survive 1.5 MHz (BAUD would
    // have to go below its floor of 64), so the leg is measured in
    // silence and printed after the climb back.
    // The slow rate is the board rate over 16: 1.5 MHz from 24 MHz (Q4.12
    // factor 1536, ceil 2 = 4/3 of nominal), 1.25 MHz from 20 MHz (factor
    // 1280 exactly, ceil 2 = 8/5 of nominal).
    constexpr uint32_t slow_hz = crystal_hz / 16u;
    constexpr uint16_t slow_mult = static_cast<uint16_t>((slow_hz * 4096ull + 3'999'999u) / 4'000'000u);
    // Three facts of constants, checked where they are decided: at compile
    // time (1.5 MHz and its factor 1536 at 24 MHz, 1.25 MHz and 1280 at 20).
    static_assert(!Serial::can_baud(slow_hz, 460800u),
                  "the driver knows 460800 is unreachable at the board rate / 16");
    static_assert(cycles_per_us(slow_hz) == 2,
                  "cycles_per_us still rounds the slow rate up to 2 (the stored-byte helper)");
    static_assert(delay_mult(slow_hz) == slow_mult && slow_mult * 4'000'000ull == slow_hz * 4096ull,
                  "the dispatch's Q4.12 factor for the slow rate is exact");
    print(serial, "  at ", slow_hz, " Hz: 460800 baud unreachable, cycles_per_us 2, Q4.12 factor ",
          slow_mult, " (exact; checked at compile time)", crlf);
    if (!drained_for_window()) {
        Serial::init(clock, 460800);
        quiesce();
        return;
    }
    uint32_t s1 = 0, s2 = 0;
    // The console released for the leg: a listed user that is not running
    // answers ready, where a running one at 460800 answers cannot and the
    // switch is refused. Serial::init() below brings it back.
    Serial::release();
    bool slow_ok = switched(slow_hz);
    if (slow_ok) {
        v = 1000;
        s1 = cycles_of(cost, [&] { delay_us(DynClock{}, v); });
        v = 2000;
        s2 = cycles_of(cost, [&] { delay_us(DynClock{}, v); });
        slow_ok = switched(crystal_hz);
    }
    Serial::init(clock, 460800);
    verdict(at24 ? "the rate really reached 1.5 MHz and came back"
                 : "the rate really reached the slow rate and came back", slow_ok);
    const uint32_t slow_us = (s1 * 1'000'000u) / slow_hz;
    const uint32_t slope_us = ((s2 - s1) * 1'000'000u) / slow_hz;
    if constexpr (at24) {
        print(serial, "  at 1500000 Hz: 1000 us -> ", s1, " cycles (", slow_us,
              " us), per-1000-us slope ", s2 - s1, " cycles = ", slope_us,
              " us: the per-rate factor is exact, the old 4/3 overshoot is gone", crlf);
        verdict("1000 us at 1.5 MHz is at least 1000 us", slow_us >= 1000u);
    } else {
        print(serial, "  at ", slow_hz, " Hz: 1000 us -> ", s1, " cycles (", slow_us,
              " us), per-1000-us slope ", s2 - s1, " cycles = ", slope_us,
              " us: the per-rate factor is exact", crlf);
        verdict("1000 us at the slow rate is at least 1000 us", slow_us >= 1000u);
    }
    // Whole 4-cycle loops per call: at most 4 cycles of slope, 3.2 us at
    // 1.25 MHz (2.7 at 1.5), and one more of truncation: +-4 us - the old
    // ceil's overshoot is a third or more.
    verdict("and the slope is the exact 1000 us, not the old ceil's 1333",
            near(static_cast<int32_t>(slope_us), 1000, 4));
    quiesce();
}

// ---- d delay_cycles ---------------------------------------------------------------
void td_cycles() {
    print(serial, "d delay_cycles: rounding to 4 and the 16-bit chunking", crlf);
    quiesce();
    const uint32_t cost = stamp_cost();

    struct Row { uint32_t k; uint32_t measured; };
    Row rows[5] = {
        {4, cycles_of(cost, [] { delay_cycles(4); })},
        {8, cycles_of(cost, [] { delay_cycles(8); })},
        {100, cycles_of(cost, [] { delay_cycles(100); })},
        {1000, cycles_of(cost, [] { delay_cycles(1000); })},
        // 65538 loops: one full 0xFFFF chunk, then a remainder of 3.
        {65536u * 4u + 8u, cycles_of(cost, [] { delay_cycles(65536u * 4u + 8u); })},
    };
    bool at_least = true;
    for (const Row& r : rows) {
        const uint32_t loops = (r.k + 3u) / 4u;
        const uint32_t nominal = loops * 4u;
        const int32_t over = static_cast<int32_t>(r.measured) - static_cast<int32_t>(nominal);
        if (over < 0) at_least = false;
        print(serial, "  ", r.k, " cycles asked: ", r.measured, " measured, ", loops,
              " loops = ", nominal, " nominal, overhead ", over, crlf);
    }
    verdict("every delay_cycles is at least the multiple of 4 it rounds to", at_least);
    // The chunked case must not cost more than its own arithmetic: the
    // extra loop iteration count is exact, the only additions are the
    // subtraction and the second call - a single call's overhead (the
    // first row's) twice, and eight cycles for the 32-bit subtraction.
    const uint32_t chunked = rows[4].measured;
    const uint32_t chunk_nominal = ((65536u * 4u + 8u + 3u) / 4u) * 4u;
    const uint32_t one_call = rows[0].measured - 4u;
    print(serial, "  the chunk boundary adds ", chunked - chunk_nominal,
          " cycles over the two loops' own ", chunk_nominal, crlf);
    verdict("crossing 0xFFFF loops costs only its own arithmetic (two calls' overhead + 8)",
            chunked >= chunk_nominal && chunked - chunk_nominal <= 2u * one_call + 8u);
    quiesce();
}

// ---- e the critical section ---------------------------------------------------------
void te_critical() {
    print(serial, "e CriticalSection: nesting, restore, cost", crlf);
    quiesce();
    const uint32_t cost = stamp_cost();

    sei();
    bool masked_in_outer = false, masked_in_inner = false;
    bool masked_after_inner = false, restored_after_outer = false;
    {
        P::CriticalSection outer;
        masked_in_outer = !P::interrupts_enabled();
        {
            P::CriticalSection inner;
            masked_in_inner = !P::interrupts_enabled();
        }
        masked_after_inner = !P::interrupts_enabled();
    }
    restored_after_outer = P::interrupts_enabled();
    verdict("the guard masks interrupts", masked_in_outer);
    verdict("a nested guard masks them too", masked_in_inner);
    verdict("the INNER exit leaves them masked (it restores, not enables)",
            masked_after_inner);
    verdict("the OUTER exit restores the caller's state", restored_after_outer);

    // Entered with interrupts already masked: the exit must NOT enable
    // them. This is the whole difference between saving SREG and a
    // blind sei, and the reason panic() can hold a guard forever.
    cli();
    bool still_masked = false;
    {
        P::CriticalSection cs;
        still_masked = !P::interrupts_enabled();
    }
    still_masked = still_masked && !P::interrupts_enabled();
    sei();
    verdict("a guard entered with interrupts masked leaves them masked", still_masked);

    const uint32_t empty = cycles_of(cost, [] { P::CriticalSection cs; });
    const uint32_t nested = cycles_of(cost, [] {
        P::CriticalSection a;
        P::CriticalSection b;
    });
    print(serial, "  one empty guard costs ", empty, " CLK_PER cycles, two nested ",
          nested, crlf);
    // The guard inline is IN SREG, CLI, OUT SREG: three cycles. A call and
    // its return alone take seven on this core (CALL 3, RET 4), so a guard
    // that is a call costs at least ten. A second guard saves SREG to one
    // more register, which may cost a move or two: +-2.
    verdict("the guard is a handful of cycles, not a call", empty <= 8);
    verdict("nesting costs the same again", near(static_cast<int32_t>(nested),
                                                 2 * static_cast<int32_t>(empty), 2));
    print(serial, "  the memory-barrier half of the contract is a COMPILE-time "
                  "property: it is exercised, not timed, by every ISR-shared "
                  "counter in this suite (f, g, h).", crlf);
    quiesce();
}

// ---- f idle() ------------------------------------------------------------------------
void tf_idle() {
    print(serial, "f idle(): sleep until the next interrupt", crlf);
    quiesce();
    const uint32_t cost = stamp_cost();

    // 1. woken by the timebase, and disarmed on the way out. The
    // console must be silent first: an unfinished line leaves the DRE
    // interrupt armed, and THAT would be the interrupt doing the waking
    // (measured: a wake every ~250 cycles, one per frame at 460800). The
    // sixteen sleeps below end only on an interrupt: a tick that does not
    // run is a failed verdict here, not a sleep that never ends.
    if (!drained_for_window()) {
        quiesce();
        return;
    }
    if (!tick_edge()) {
        verdict("the 1024 Hz tick runs (an edge within 10 ms)", false);
        quiesce();
        return;
    }
    uint32_t lo = 0xFFFFFFFFu, hi = 0, sum = 0;
    bool woke_on_interrupt = true, disarmed = true, enabled_on_return = true;
    constexpr uint8_t n = 16;
    for (uint8_t i = 0; i < n; ++i) {
        cli();
        const uint32_t before = P::now();
        const uint32_t t0 = cycles_now();
        P::idle();
        const bool armed = P::sleep_armed();
        const bool ints = P::interrupts_enabled();
        cli();
        const uint32_t t1 = cycles_now();
        sei();
        if (armed) disarmed = false;
        if (!ints) enabled_on_return = false;
        if (P::now() == before) woke_on_interrupt = false;
        const uint32_t d = t1 - t0 - cost;
        sum += d;
        if (d < lo) lo = d;
        if (d > hi) hi = d;
    }
    print(serial, "  woken by the 1024 Hz tick: ", lo, " .. ", hi, " cycles (mean ",
          sum / n, ") of a ", cycles_per_tick, "-cycle tick period", crlf);
    verdict("idle() returned only after an interrupt actually fired", woke_on_interrupt);
    // A tick at the OSC32K band's slow end lasts 1/0.9 of nominal (+11.1 %),
    // and the tick's handler and the wake add a few hundred cycles more:
    // inside the 12.5 % of 1/8.
    verdict("the wait never exceeds one tick period", hi <= cycles_per_tick + cycles_per_tick / 8);
    verdict("SLPCTRL is disarmed on return (SEN back to 0)", disarmed);
    verdict("interrupts are enabled on return", enabled_on_return);

    // 2. the wake-up penalty. The same alarm fires at a known cycle; the
    // ISR stamps the clock itself, so the interrupt entry cost cancels
    // and what is left between the two variants is the cost of having
    // been ASLEEP (13.3.3.2: six CLK_PER cycles, plus idle()'s own NOP,
    // arming store and sei). Each wait for the alarm is bounded by
    // spin_until() (no clock read in the loop: the handler's entry is the
    // measurement, and the handler stamps the cascade itself): ten of
    // TCB3's periods, 55 ms or more, against the alarm's 1 ms.
    if (!drained_for_window()) {
        quiesce();
        return;
    }
    Ticker::pause();
    alarm_mode = 1;
    (void)Alarm::init({.mode = TcbMode::periodic, .clock = TcbClock::div1,
                       .compare = static_cast<uint16_t>(crystal_hz / 1000u)});
    Alarm::enable_capt_interrupt(true);
    uint32_t slept = 0xFFFFFFFFu, spun = 0xFFFFFFFFu;
    bool alarm_came = true;
    const auto ran = [] { return alarm_ran; };
    for (uint8_t i = 0; i < 8; ++i) {
        cli();
        alarm_ran = false;
        Alarm::count(0);
        Alarm::clear_capt();
        uint32_t t0 = cycles_now();
        P::idle();
        if (!spin_until(ran, 10)) {    // any other interrupt is not the end
            alarm_came = false;
            break;
        }
        cli();
        uint32_t d = alarm_stamp - t0;
        if (d < slept) slept = d;

        alarm_ran = false;
        Alarm::count(0);
        Alarm::clear_capt();
        t0 = cycles_now();
        sei();
        if (!spin_until(ran, 10)) {
            alarm_came = false;
            break;
        }
        cli();
        d = alarm_stamp - t0;
        if (d < spun) spun = d;
        sei();
    }
    sei();
    alarm_mode = 0;
    Alarm::enable_capt_interrupt(false);
    Alarm::disable();
    Ticker::resume();
    print(serial, "  same alarm, stamped inside its ISR: asleep ", slept,
          " cycles vs spinning ", spun, " -> waking costs ",
          static_cast<int32_t>(slept) - static_cast<int32_t>(spun),
          " cycles (the data sheet: 5 more in a sleep mode)", crlf);
    verdict("the alarm's interrupt came in every try (the instrument)", alarm_came);
    // An interrupt in a sleep mode is answered five cycles later than
    // awake (DS40002443A 15.3.2.3, the DB's CPUINT chapter alike) and IDLE
    // keeps the main clock (no start-up time): never earlier than awake.
    // How much later is printed above, not judged: the five cycles less the
    // instruction the spin was finishing do not account for every cycle
    // measured, and no figure in the chapter does.
    verdict("sleeping never answers the ISR earlier than spinning", alarm_came && slept >= spun);

    // 3. the CPU really stopped. Over the same wall-clock span, a loop
    // that only runs when the CPU runs turns thousands of times awake
    // and once per tick asleep.
    // The busy span is bounded by spin_until() (100 ms of TCB3 periods
    // against 32 ticks, 31.25 ms on the nominal rate, OSC32K +-10 %): its
    // turns are what is counted, so no clock read goes into them either.
    volatile uint32_t work_busy = 0, work_sleep = 0;
    if (!drained_for_window()) {
        quiesce();
        return;
    }
    sei();
    {
        const uint32_t t0 = P::now();
        const bool spanned = spin_until(
            [&] {
                work_busy = work_busy + 1;
                return P::now() - t0 >= 32u;
            },
            rescue_periods(100));
        if (!spanned) {
            verdict("32 ticks passed within 100 ms", false);
            quiesce();
            return;
        }
    }
    {
        const uint32_t t0 = P::now();
        for (;;) {
            cli();
            if (P::now() - t0 >= 32u) {
                sei();
                break;
            }
            P::idle();
            work_sleep = work_sleep + 1;
        }
    }
    print(serial, "  over 32 ticks: ", work_busy, " loop turns awake, ", work_sleep,
          " asleep (one per wake)", crlf);
    // Asleep the loop turns once a wake, and the tick is the only
    // interrupt left (the console drained, the alarm off): 32, and one more
    // for the turn that finds the 32nd tick. A core that did not sleep
    // would turn as often as awake - some 200 times a tick, a tick's 19531
    // cycles at 20 MHz over a turn's hundred or so: ten times is the
    // threshold between the two.
    verdict("the counter is frozen while the CPU sleeps (one turn a tick: 32..33)",
            work_sleep >= 32u && work_sleep <= 33u);
    verdict("the same span awake turns it at least ten times as often",
            work_busy > 10u * (work_sleep ? work_sleep : 1u));
    quiesce();
}

// ---- g the ring and the queue on the silicon --------------------------------------
// util/ring.hpp's lock-free path is the one compiled here (the
// static_assert at the top of this file states it): an 8-bit index fits
// AvrPlatform::atomic_width, so push() and pop() touch no interrupt
// mask. A real ISR produces, main consumes, and the sequence proves it.
void tg_ring() {
    print(serial, "g Ring (lock-free) and EventQueue on the silicon", crlf);
    quiesce();
    verdict("capacity is size - 1", ring.capacity() == 63);

    constexpr uint16_t total = 50000;
    ring.clear();
    produce_seq = 0;
    produce_rejects = 0;
    produce_limit = total;
    // Nothing may print between arming the producer and the consume
    // loop: a console line is 60 slots' worth of production.
    const bool started = PeriodicTick<Alarm>::init(clock, 20'000u);
    alarm_mode = 2;
    const uint32_t t0 = cycles_now();

    // A stall is a time on the kernel tick: 10 ms with nothing to take,
    // two hundred of the producer's 50 us periods, ends the run. The tick
    // is read only when the ring is empty, so a run that keeps up never
    // reads it.
    uint16_t expect = 0;
    uint32_t got = 0;
    bool exact = true;
    while (got < total) {
        std::optional<uint16_t> v = ring.pop();
        if (!v && !wait_ticks<P>([&v] { return (v = ring.pop()).has_value(); },
                                 ticks_from_ms<P>(10))) {
            break;
        }
        if (*v != expect) exact = false;
        ++expect;
        ++got;
    }
    const uint32_t elapsed = cycles_now() - t0;
    alarm_mode = 0;
    Alarm::enable_capt_interrupt(false);
    Alarm::disable();
    print(serial, "  ", got, " elements through the ring in ", elapsed / (crystal_hz / 1000u),
          " ms, ", produce_rejects, " pushes refused", crlf);
    verdict("the producer tick started", started);
    verdict("every element arrived", got == total);
    verdict("in order and uncorrupted", exact);
    verdict("nothing was refused while the consumer kept up", produce_rejects == 0);
    verdict("the ring is empty at the end", ring.empty());

    // A deliberate overrun: the producer runs, nobody consumes.
    ring.clear();
    produce_seq = 0;
    produce_rejects = 0;
    produce_limit = 300;
    alarm_mode = 2;
    (void)PeriodicTick<Alarm>::init(clock, 20'000u);
    delay_us(clock, 50000);
    alarm_mode = 0;
    Alarm::enable_capt_interrupt(false);
    Alarm::disable();
    const uint16_t rejects = produce_rejects;
    const uint16_t seq = produce_seq;
    print(serial, "  overrun: ", seq, " pushed, ", rejects, " refused, ", ring.count(),
          " queued", crlf);
    verdict("a full ring refuses instead of overwriting", rejects > 0);
    verdict("it holds exactly its capacity", ring.count() == ring.capacity());
    verdict("full() agrees", ring.full());
    verdict("the producer stopped at capacity", seq == ring.capacity());
    bool contiguous = true;
    for (uint16_t i = 0; i < 63; ++i) {
        const std::optional<uint16_t> v = ring.pop();
        if (!v || *v != i) contiguous = false;
    }
    verdict("and what survived is the OLDEST 63, in order", contiguous && ring.empty());

    // The kernel's own queue over the same platform: idle and holding
    // nothing, it takes its depth and the spare slot a dispatch would
    // use (kernel/event_queue.hpp, the overflow moment); the overflow
    // counter saturates instead of wrapping. Built fresh in every run, so
    // a second g in one boot starts from an empty queue and a zero count.
    EventQueue<uint8_t, 4, P> queue;
    for (uint8_t i = 0; i < 5; ++i) queue.push(i);
    verdict("the idle queue takes its depth + 1", queue.size() == 5 && queue.overflows() == 0);
    for (uint8_t i = 0; i < 3; ++i) queue.push(i);
    verdict("overflow is counted, not fatal", queue.overflows() == 3 && queue.size() == 5);
    for (uint32_t i = 0; i < 70'000u; ++i) queue.push(0);
    verdict("the counter saturates instead of lying by wrapping",
            queue.overflows() == 0xFFFFu);
    quiesce();
}

// ---- t a trace read whole beside a stamping handler --------------------------------
void tt_whole() {
    print(serial, "t a trace read whole beside a stamping handler", crlf);
    quiesce();
    race_trace.clear();
    race_seq = 0;
    // 50 kHz: CLK_PER / 50000 = 480 cycles a period at 24 MHz (400 at 20),
    // and the handler's stamp - P::now() under its own mask, the record and
    // three counters - well under it, so no period is lost to the one
    // before and the loop still turns tens of thousands of times a second.
    constexpr uint32_t stamp_hz = 50'000u;
    constexpr uint32_t window_us = 1'000'000u;
    if (!drained_for_window()) {
        quiesce();
        return;
    }
    uint32_t reads = 0;
    uint32_t torn = 0;
    uint32_t backwards = 0;
    uint32_t leaps = 0;
    const uint32_t first = race_trace.count();
    uint32_t last = first;
    const bool started = PeriodicTick<Alarm>::init(clock, stamp_hz);
    // The window's two ends: each store of alarm_mode and its ruler read
    // under one mask, so no entry of the handler falls between them.
    uint32_t t_on;
    {
        P::CriticalSection cs;
        alarm_mode = 4;
        t_on = Ruler::now();
    }
    // THE WINDOW through the shared wait, whose condition never holds: it
    // ends at its budget, a second on the cascade. Nothing prints inside.
    (void)wait_until<Ruler>(
        [&] {
            const TraceRecord r = race_trace.at(0);
            const uint32_t c = race_trace.count();
            ++reads;
            if (r.tag != static_cast<uint8_t>(r.arg)) {
                ++torn;
            }
            // A whole count moves by the marks of one turn of this loop: a
            // turn is some hundreds of cycles and a mark every 480, so a
            // step of a few. A count read across the carry out of a byte
            // is off by a multiple of 256, so it shows as a step backwards
            // or one past 128 - half that, the turn far shorter than the
            // 128 x 480 = 61440 cycles that many marks would take.
            if (c < last) {
                ++backwards;
            } else if (c - last > 128u) {
                ++leaps;
            }
            last = c;
            return false;
        },
        window_us);
    uint32_t t_off;
    {
        P::CriticalSection cs;
        alarm_mode = 0;
        t_off = Ruler::now();
    }
    Alarm::enable_capt_interrupt(false);
    Alarm::disable();
    const uint32_t marks = race_trace.count() - first;
    const uint32_t span = t_off - t_on;
    constexpr uint32_t period = crystal_hz / stamp_hz;   // 480 cycles at 24 MHz, 400 at 20
    print(serial, "  ", marks, " marks stamped in ", span, " cycles (", period, " a period), ", reads,
          " reads: ", torn, " records torn, ", backwards, " counts backwards, ", leaps,
          " counts leaping", crlf);
    verdict("the stamping handler ran", started && marks != 0u);
    // THE BOUND, against the ruler and not against a turn. The ruler and
    // TCB0 count the same CLK_PER, and TCB0's TOP is exactly period - 1
    // (crystal_hz / stamp_hz is whole on every board: 24 and 20 MHz), so
    // the compares fall on a grid of `period` cycles. Name s2 the end of
    // the first masked section and s3 the start of the second: an entry
    // stamps exactly when it begins between them, so the marks are at most
    // the compares in (s2 - L, s3) and at least those in [s2, s3 - L], L
    // the longest a compare waits for its entry. s3 - s2 is at most span
    // (each ruler read lies inside its section) and at least span - M, M
    // the cycles of the two sections outside s2..s3: from the first read's
    // capture strobe to the first OUT, and from the second CLI to its
    // strobe. Counted in the release listing, the same instructions on the
    // DB64 and the AVR64EA48 (AVRxt timings: LDS 3, LD 2, POP 2):
    //   L <= 87 (the loop's longest mask, at()'s copy, CLI to OUT)
    //        + 101 (the RTC PIT tick's handler, a lower vector, so served
    //        first when both wait) + 5 (an instruction under way)
    //        + 5 (the response) = 198 cycles; an entry never waits for the
    //        one before it, since 198 + 201 (the DB64's handler) < 480 and
    //        198 + 192 (the EA48's) < 400;
    //   M <= 36 + 50 = 86 cycles (after the strobe, both captures up by
    //        the first poll - the MSB's one CLK_PER behind, tcb.hpp's
    //        read() - and before it, the strobe's index shift at its
    //        eight steps).
    // An open interval of span + L cycles holds fewer than
    // (span + L) / period + 1 grid points, so with L < period the marks are
    // fewer than span / period + 2; a closed one of span - M - L cycles
    // more than (span - M - L) / period - 1, so with M + L <= 284 < 400 <=
    // period they are more than span / period - 2. Within 2, both ways.
    verdict("the handler stamped at its rate: within 2 marks of the ruler's span / period",
            marks * period < span + 2u * period && span < marks * period + 2u * period);
    // THE POPULATION: a turn of the loop is under 400 cycles of loop code
    // (353 counted in the DB64 listing, 344 in the AVR64EA48's) and the
    // handlers take under half of the CPU (the stamp 201 of 480 cycles,
    // 192 of 400; the tick 101 cycles 1024 times a second, under 0.5 %),
    // so a second holds at least crystal_hz / 2 / 400 turns:
    // crystal_hz / 800, 30 000 at 24 MHz, 25 000 at 20.
    verdict("the reads below judge a population: at least crystal_hz / 800 turns in the second",
            reads >= crystal_hz / 800u);
    verdict("every record read whole: its tag is its number's low byte", torn == 0u);
    verdict("the 32-bit count read whole: never backwards, never a byte's carry ahead",
            backwards == 0u && leaps == 0u);
    quiesce();
}

// ---- v the clock failure body beside the program -------------------------------------
#if defined(CLKCTRL_CFDEN_bm)
/// The detector's vector body: the dynamic clock's failure body, counted.
/// A template so the body is formed only where the board's clock is one a
/// failure body serves (a crystal or an external clock).
template <typename C>
[[gnu::always_inline]] inline void cfd_body() {
    if constexpr (C::source == ClockSource::crystal || C::source == ClockSource::external) {
        if (C::failure_isr()) {
            cfd_entries = static_cast<uint8_t>(cfd_entries + 1u);
        }
    } else {
        ClockFailure::clear();
    }
}
#endif

void tv_failure() {
    print(serial, "v the clock failure body beside the program's reads", crlf);
#if !defined(CLKCTRL_CFDEN_bm)
    skip("this part has no clock failure detector (the DA)");
#else
    if constexpr (DynClock::source != ClockSource::crystal && DynClock::source != ClockSource::external) {
        skip("the board's clock is internal: a failure body has nothing to fail");
    } else if constexpr (DynClock::source_hz == SysClock::cfd_source_hz) {
        skip("the fallback runs at the crystal's rate here: hz() has no two rates to tell apart");
    } else {
        quiesce();
        (void)DynClock::init();
        if (!drained_for_window()) {
            quiesce();
            return;
        }
        // No tick inside a trial: the PIT's handler landing between the
        // alarm's start and its edge would move the entry's place in the
        // loop by its own length. quiesce() at the end starts it again.
        Ticker::pause();
        // The two rates hz() may answer: the crystal's (the boot prescaler
        // is div1) and, after the failure, OSCHF's reset rate over it
        // (12.3.7.1: the main clock moved to OSCHF; /1 is the prescaler's
        // reset value on this part too).
        constexpr uint32_t before_hz = DynClock::source_hz;
        constexpr uint32_t after_hz = SysClock::cfd_source_hz;
        // THE STAGING. A race between the body and the program is visible
        // only at the body's FIRST entry of a trial, the one that changes
        // the state and the rate; a later entry stores what is already
        // there. So each trial forces the failure with the vector off
        // (the flag rises, the main clock moves to OSCHF, nothing runs),
        // and TCB0's handler enables the vector `lead + s` CLK_PER cycles
        // after the alarm starts, s = 0 .. sweep - 1, one value a trial.
        // The flag already up, the body's vector is pending from that
        // write and enters once the handler's RETI ends its level, at an
        // instruction boundary a fixed number of boundaries from the one
        // the alarm's edge interrupted - a place in the loop that moves by
        // one cycle a trial (15.3.2.3: the response finishes the
        // instruction under way, so an edge falling inside a multi-cycle
        // instruction meets the boundary after it). Over `sweep`
        // consecutive cycles, at least one turn of the loop long (judged
        // below), the first entry meets every instruction boundary of the
        // turn: every window of a read-modify-write or a multi-byte read in
        // it is entered on some trial of every run, not by chance. (Without
        // the alarm the first entry came before the loop, a fixed distance
        // after the test bit, and the windows were never visited.)
        // The lead is two sweeps: with the turn no longer than the sweep
        // (judged), at least two whole turns pass before the earliest
        // placement, so every entry lands in the loop's steady turns
        // (judged too, by the turn it ends the wait at).
        constexpr uint16_t sweep = 512;
        constexpr uint16_t lead = 2u * sweep;
        // 12.3.7.2: the condition re-raises the flag every ten OSC32K
        // cycles, 305 us at 32.768 kHz, 339 us at the oscillator's -10 %;
        // the first one, after the forced test, within that (Figure 12-5's
        // sampling and verify, eight reference cycles). 5 ms is fourteen
        // of those periods. Both budgets count CLK_PER at crystal_hz: at
        // the fallback's 4 MHz they last six times longer in real time
        // (five at a 20 MHz crystal), never shorter.
        constexpr uint32_t flag_budget_us = 5'000u;
        // The entry comes lead + sweep - 1 = 1535 cycles after the alarm
        // starts at the latest, plus the alarm's response and handler with
        // its CCP write (some 100 cycles in the DB64 listing: 21 registers
        // pushed and popped), plus one turn (under `sweep`, judged): under
        // 2 300 cycles; the budget is 2 ms, 48 000 cycles at 24 MHz,
        // 40 000 at 20.
        constexpr uint32_t budget_us = 2'000u;
        // The dry trial times the turn: 2 ms of turns with no failure.
        constexpr uint32_t dry_budget_us = 2'000u;
        (void)Alarm::init({.mode = TcbMode::periodic, .clock = TcbClock::div1, .compare = 0xFFFF});
        Alarm::disable();
        uint16_t ran = 0;
        uint16_t armed_trials = 0;
        uint32_t fewest_turns = 0xFFFFFFFFu;
        uint32_t turn_cycles = 0;
        uint32_t reads = 0;
        uint32_t torn = 0;
        uint32_t lost = 0;
        uint32_t other_rate = 0;
        uint32_t turns = 0;
        // One turn of the program: its own write of the clock's state, then
        // the body's count read FIRST, then the state and the rate. The
        // body counts its entry after it has marked the state failed, so a
        // count read non-zero means the mark was made before the state is
        // read; a state read other than failed then means the mark was
        // lost - stored over by run_begins() - with nothing in the trial
        // to clear it.
        const auto turn = [&] {
            DynClock::run_begins();   // the program's own write of the clock's state
            std::atomic_signal_fence(std::memory_order_seq_cst);   // every read below a load
            const uint8_t n = cfd_entries;
            const bool f = DynClock::state() == ClockState::failed;
            const uint32_t hz = DynClock::hz();
            ++turns;
            if (hz != before_hz && hz != after_hz) {
                ++torn;
            }
            if (n != 0u && !f) {
                ++lost;
            }
            return n != 0u;
        };
        // Trial 0 is dry; trials 1 .. sweep each place the entry.
        for (uint16_t k = 0; k <= sweep; ++k) {
            const bool dry = k == 0u;
            bool raised = false;
            cfd_entries = 0;
            if (!dry) {
                ClockFailure::clear();
                ClockFailure::interrupt(false);
                ClockFailure::watch(CfdSource::main);
                ClockFailure::test(true);   // the failure forced; the vector is still off
                raised = wait_until<Ruler>([] { return ClockFailure::failed(); }, flag_budget_us);
                if (raised) {
                    ++armed_trials;
                    alarm_mode = 5;
                    Alarm::count(0);
                    Alarm::compare(static_cast<uint16_t>(lead + k - 1u));
                    Alarm::clear_capt();
                    Alarm::enable_capt_interrupt(true);
                    Alarm::enable();   // the alarm's count starts here
                }
            }
            if (dry || raised) {
                // One call site for both kinds of trial: the turn the dry
                // trial times is the turn the entries are placed in.
                turns = 0;
                const uint32_t c0 = cycles_now();
                const bool entered = wait_until<Ruler>(turn, dry ? dry_budget_us : budget_us);
                const uint32_t c1 = cycles_now();
                if (dry) {
                    // The span holds `turns` turns, the call's own entry and
                    // exit and the stamps: the quotient rounded up is never
                    // under the turn.
                    turn_cycles = turns == 0u ? 0xFFFFFFFFu : (c1 - c0 + turns - 1u) / turns;
                } else if (entered) {
                    ++ran;
                    if (turns < fewest_turns) {
                        fewest_turns = turns;
                    }
                }
            }
            reads += turns;
            if (!dry) {
                alarm_mode = 0;
                Alarm::enable_capt_interrupt(false);
                Alarm::disable();
                ClockFailure::test(false);
                ClockFailure::interrupt(false);
                ClockFailure::stop();
                ClockFailure::clear();
                if (DynClock::hz() != after_hz) {
                    ++other_rate;
                }
                // A start over a failure nobody has followed is refused:
                // the users are told the fallback first, then the crystal
                // comes back.
                (void)DynClock::follow_failure();
                (void)DynClock::init();
            }
        }
        // The console's BAUD for the crystal again, whatever the forced
        // commits left in it: it talks from here.
        Serial::commit(DynClock::hz());
        print(serial, "  ", ran, " of ", sweep, " forced failures entered the body (", armed_trials,
              " raised the flag); the turn ", turn_cycles, " cycles, the entry placed over ", sweep,
              ", at the earliest in turn ", fewest_turns, "; ", reads, " reads: ", torn,
              " rates torn, ", lost, " failure marks lost, ", other_rate,
              " failures answering another rate", crlf);
        verdict("every forced failure ran the failure body from the detector's vector", ran == sweep);
        // THE POPULATION. The placements cover `sweep` consecutive cycles
        // of a loop whose turn is turn_cycles long, so every boundary of a
        // turn is met when turn_cycles <= sweep. The windows judged below
        // are inside that turn - in the DB64 listing of the clock before
        // its state was split into bytes, run_begins() was LDS, ORI, STS
        // on the byte the body sets (a body entering at either of the two
        // boundaries between them is stored over), and hz() four LDS of
        // the word the body rewrote (three boundaries that tear it). The placement holds
        // only in the loop's steady turns: the entry returned the wait at
        // its third turn or later, so it came after the second turn's read
        // of the count.
        verdict("the entry swept a whole turn of the loop: the turn no longer than the sweep",
                turn_cycles <= sweep);
        verdict("every entry came with the loop turning: after its second read of the count",
                ran != 0u && fewest_turns >= 3u);
        verdict("the failure's mark is never lost under run_begins()'s write of the state", lost == 0u);
        verdict("hz() reads the crystal's rate or the fallback's, never a mix of their bytes", torn == 0u);
        verdict("after the body, hz() answers OSCHF's reset rate over the prescaler in force",
                other_rate == 0u);
        verdict("the crystal is back after the last trial", MainClock::source() != MainSource::oschf);
        quiesce();
    }
#endif
}

// ---- h the timebase ------------------------------------------------------------------
void th_timebase() {
    print(serial, "h now() / ticks_per_second, and break_here()", crlf);
    quiesce();
    static_assert(P::ticks_per_second == 1024u && P::ticks_per_second == Ticker::ticks_per_second,
                  "ticks_per_second is the PIT's 1024, the Ticker's own rate");

    // 1024 ticks against the crystal, each wait bounded by spin_until():
    // the tick is what is measured, so a tick that does not run ends the
    // letter with a failed verdict. The second is bounded at 1.5 s (the
    // OSC32K's +-10 % and a margin).
    if (!tick_edge()) {
        verdict("the 1024 Hz tick runs (an edge within 10 ms)", false);
        quiesce();
        return;
    }
    const uint32_t k0 = P::now();
    const uint32_t c0 = cycles_now();
    const bool second = spin_until([k0] { return P::now() - k0 >= 1024u; }, rescue_periods(1500));
    const uint32_t c1 = cycles_now();
    if (!second) {
        verdict("1024 ticks passed within 1.5 s", false);
        quiesce();
        return;
    }
    const uint32_t cycles = c1 - c0;
    const int32_t ppm = static_cast<int32_t>(
        (static_cast<int64_t>(cycles) - crystal_hz) * 1'000'000 / crystal_hz);
    print(serial, "  1024 ticks = ", cycles, " crystal cycles (nominal ", crystal_hz,
          ") -> the timebase is ", -ppm, " ppm fast", crlf);
    verdict("one second within the OSC32K's +-10 % spec",
            near(static_cast<int32_t>(cycles), static_cast<int32_t>(crystal_hz),
                 static_cast<int32_t>(crystal_hz / 10)));

    // Monotonic across the low byte's wrap: the 32-bit counter is read
    // whole under a critical section, so no word may ever interleave.
    uint32_t prev = P::now();
    const uint32_t start = prev;
    uint16_t wraps = 0;
    bool monotonic = true, single_step = true;
    const bool sampled = spin_until(
        [&] {
            const uint32_t cur = P::now();
            const uint32_t d = cur - prev;
            if (cur < prev) monotonic = false;
            if (d > 1u) single_step = false;
            if (d == 1u && (prev & 0xFFu) == 0xFFu) ++wraps;
            prev = cur;
            return prev - start >= 600u;
        },
        rescue_periods(1000));
    print(serial, "  600 ticks sampled, ", wraps, " low-byte wraps crossed", crlf);
    verdict("600 ticks passed within 1 s", sampled);
    verdict("now() never goes backwards", monotonic);
    verdict("it advances one tick at a time", single_step);
    verdict("at least two low-byte wraps were crossed", wraps >= 2);

    // Reaching the next line is all a console can see of break_here()
    // with no debugger attached: printed, not judged. The with-OCD half
    // needs a debug session.
    P::break_here();
    print(serial, "  break_here() returned (a NOP with no debugger attached); its with-OCD "
                  "half needs a debug session and is not verifiable from this console.", crlf);
    quiesce();
}

// ---- w the idle path against an edge placed to the cycle ------------------------------
// TCB0 is the edge: a periodic compare whose counting starts at the
// store that enables it, so its CAPT interrupt is raised a FIXED number
// of cycles after that store plus `pos`. For one edge the compare sits
// at TOP and the counter is preset `pos` short of it; for two, the
// compare is pos + 1, so the second edge comes pos + 2 cycles after the
// first - across the handler, idle()'s tail, the loop's re-check and
// the next sleep entry. The handler parks the compare at TOP at the
// last edge asked for, so no later edge of the alarm can end a sleep
// before the rescue does. TCB3 is the rescue: restarted at every try,
// it fires 30000 cycles in - a try it ends is a wake idle() lost, and
// the loop leaves on it (the one test the kernel's loop has not).
constexpr uint16_t positions = 256;
uint16_t to_loop_at[positions];        ///< edge-to-loop cycles at each position

/// The profile as runs: constant ones (the edge finds the core asleep:
/// what follows it is the same path whatever its position) and ones
/// that fall by a cycle a step (the edge is pending before the sleep:
/// the later it comes, the less of a fixed path is left after it).
void print_profile(const uint16_t* v, uint16_t n) {
    uint16_t a = 0;
    while (a < n) {
        uint16_t b = a;
        if (b + 1u < n) {
            const int32_t step = static_cast<int32_t>(v[b + 1u]) - static_cast<int32_t>(v[b]);
            if (step == 0 || step == -1) {
                while (b + 1u < n &&
                       static_cast<int32_t>(v[b + 1u]) - static_cast<int32_t>(v[b]) == step) {
                    ++b;
                }
            }
        }
        print(serial, "    pos ", a, "..", b, ": ", v[a]);
        if (b != a) print(serial, "..", v[b]);
        print(serial, crlf);
        a = static_cast<uint16_t>(b + 1u);
    }
}

void tw_edge() {
    print(serial, "w the idle path against an edge placed to the cycle", crlf);
    quiesce();
    if (!drained_for_window()) {
        quiesce();
        return;
    }
    Ticker::pause();
    alarm_mode = 3;

    static const char* const path_name[3] = {
        "idle() arming IDLE itself",
        "IDLE armed beforehand (the power manager's branch)",
        "STANDBY armed beforehand, the timers running in standby",
    };
    uint16_t lost[3][2] = {};
    uint16_t asleep_to_loop[3] = {};
    uint16_t slowest[3][2] = {};
    bool profile_ok = true;
    bool no_edge = false;                   // the instrument's own failure
    bool drained = true;                    // the console fell silent before every walk
    uint16_t k_lo[3] = {}, k_hi[3] = {};    // the rescue-to-edge constant, per path
    for (uint8_t path = 0; path < 3; ++path) {
        const bool standby = path == 2;
        (void)Alarm::init({.mode = TcbMode::periodic, .clock = TcbClock::div1,
                           .compare = 0xFFFF, .run_standby = standby});
        Alarm::enable_capt_interrupt(true);
        (void)Rescue::init({.mode = TcbMode::periodic, .clock = TcbClock::div1,
                            .compare = 29'999u, .run_standby = standby});
        Rescue::enable_capt_interrupt(true);
        if (path == 1) Sleep::arm(SleepMode::idle);
        if (path == 2) Sleep::arm(SleepMode::standby);
        for (uint8_t edges = 1; edges <= 2u && drained; ++edges) {
            // Silence first: a byte still going out would wake the core
            // on its DRE interrupt, and in standby the halted USART
            // would garble it. A walk the console would wake is not run.
            if (!console_drain()) {
                drained = false;
                break;
            }
            for (uint16_t pos = 0; pos < positions; ++pos) {
                bool rescued = false;
                uint16_t to_loop = 0;
                uint16_t exit_at = 0;
                {
                    P::CriticalSection cs;
                    edge_hits = 0;
                    edge_stop = edges;
                    const uint8_t r0 = rescue_hits;
                    Rescue::disable();
                    Rescue::count(0);
                    Rescue::clear_capt();
                    Rescue::enable();
                    Alarm::disable();
                    if (edges == 1u) {
                        Alarm::compare(0xFFFFu);
                        Alarm::count(static_cast<uint16_t>(0xFFFFu - pos));
                    } else {
                        Alarm::compare(static_cast<uint16_t>(pos + 1u));
                        Alarm::count(0);
                    }
                    Alarm::clear_capt();
                    Alarm::enable();                // the counting starts here
                    for (;;) {
                        P::CriticalSection turn;    // the kernel's own shape,
                        if (edge_hits >= edges || rescue_hits != r0) {
                            break;                  // and the rescue's way out
                        }
                        P::idle();
                    }
                    // The alarm's counter has run since its LAST edge, the
                    // rescue's since the try began.
                    to_loop = Alarm::count();
                    exit_at = Rescue::count();
                    rescued = rescue_hits != r0;
                    if (rescued && edge_hits == 0u) no_edge = true;
                }
                // One edge: the alarm's count is the edge-to-loop time,
                // and the two counts fix the constant k between the
                // rescue's start and an edge preset `pos` short of TOP.
                // Two edges: a period shorter than the handler's way to
                // its parking store lets edges past the second in, and
                // edges coalesce in one flag, so the alarm's count does
                // not say which edge it ran from - the rescue's does:
                // the second edge comes (pos + 1) + (pos + 2) cycles
                // after where the first would for one edge.
                if (edges == 1u) {
                    const uint16_t k = static_cast<uint16_t>(exit_at - pos - to_loop);
                    if (pos == 0u) k_lo[path] = k_hi[path] = k;
                    if (k < k_lo[path]) k_lo[path] = k;
                    if (k > k_hi[path]) k_hi[path] = k;
                } else if (!rescued) {
                    to_loop = static_cast<uint16_t>(exit_at - k_lo[path] - 2u * pos - 3u);
                }
                to_loop_at[pos] = to_loop;
                if (rescued) ++lost[path][edges - 1u];
                if (to_loop > slowest[path][edges - 1u]) slowest[path][edges - 1u] = to_loop;
            }
            print(serial, "  ", path_name[path], ", ", edges == 1u ? "one edge" : "two edges",
                  ": cycles from the edge waited for to the loop, by position", crlf);
            print_profile(to_loop_at, positions);
            if (edges == 1u) {
                asleep_to_loop[path] = to_loop_at[positions - 1u];
            }
            // The last quarter of the walk finds the core asleep: in IDLE
            // a constant there is the proof the walk reached past the
            // sleep entry (STANDBY's wake drifts by a cycle or two with
            // the sleep's length, and is printed, not judged).
            for (uint16_t pos = positions - positions / 4u; pos < positions; ++pos) {
                if (!standby && to_loop_at[pos] != to_loop_at[positions - 1u]) profile_ok = false;
            }
        }
        Sleep::disarm();
        Alarm::enable_capt_interrupt(false);
        Alarm::disable();
        Rescue::enable_capt_interrupt(false);
        Rescue::disable();
    }
    alarm_mode = 0;
    Ticker::resume();
    verdict("the console drained before every walk", drained);
    if (!drained) {                         // the walks not run judge nothing
        quiesce();
        return;
    }

    for (uint8_t path = 0; path < 3; ++path) {
        print(serial, "  ", path_name[path], ": lost ", lost[path][0], " of ", positions,
              " waiting for one edge, ", lost[path][1], " of ", positions,
              " for two; an edge that finds the core asleep reaches the loop in ",
              asleep_to_loop[path], " cycles; the slowest try ", slowest[path][0], " / ",
              slowest[path][1], "; the rulers' constant ", k_lo[path], "..", k_hi[path], crlf);
    }
    verdict("the alarm raised its edge in every try (the instrument)", !no_edge);
    verdict("the walk reached past the sleep entry (a constant tail in IDLE)", profile_ok);
    verdict("the two rulers agree to the cycle (one constant between them)",
            k_lo[0] == k_hi[0] && k_lo[1] == k_hi[1] && k_lo[2] == k_hi[2]);
    verdict("no edge position loses the wake: idle() arming IDLE itself",
            lost[0][0] == 0u && lost[0][1] == 0u);
    verdict("nor with IDLE armed beforehand (the power manager's branch)",
            lost[1][0] == 0u && lost[1][1] == 0u);
    verdict("nor with STANDBY armed beforehand", lost[2][0] == 0u && lost[2][1] == 0u);
    bool prompt = true;
    for (uint8_t path = 0; path < 3; ++path) {
        if (slowest[path][0] >= 400u || slowest[path][1] >= 400u) prompt = false;
    }
    verdict("no try is late: every edge reaches the loop within 400 cycles", prompt);
    quiesce();
}

// ---- k the kernel's turn: how many per interrupt, and what one costs ------------------
// A pack shaped like a small program's: three AOs, two of them with a
// periodic time event (500 ms and 1000 ms, so none fires in the 100
// ticks this letter idles), none of them ever posted to.
template <uint8_t N>
struct Quiet {
    struct Event { uint8_t n; };
    static inline EventQueue<Event, 2, P> queue;
    static inline TimeEvent<P, Quiet, Event> beat{Event{N}};
    static void init() {
        if constexpr (N != 0u) {
            beat.arm_every(ticks_from_ms<P>(500u * N));
        }
    }
    static void dispatch(const Event&) {}
};
using QuietKernel = Tenuto<P, Quiet<1>, Quiet<2>, Quiet<0>>;

/// One turn of Tenuto::run()'s loop, as it is written there.
[[gnu::always_inline]] inline void kernel_turn() {
    TimeEvents<P>::process();
    if (!QuietKernel::step()) {
        QuietKernel::idle_if_empty();
    }
}

/// TCB0's CAPT flag raised under the mask: the next sei finds an
/// interrupt pending, so an idle() returns as soon as it has taken it.
/// The flag comes sixteen cycles after the preset; the wait is bounded
/// at 100 us on the cascade, which reads with interrupts masked (no
/// handler stamps it in k). False when the flag did not come.
bool raise_alarm() {
    Alarm::count(0xFFF0u);
    return wait_until<Ruler>([] { return Alarm::capt_flag(); }, 100u);
}

void tk_turns() {
    print(serial, "k the kernel's turns: one per interrupt, and what a quiet one costs", crlf);
    quiesce();
    if (!drained_for_window()) {
        quiesce();
        return;
    }
    QuietKernel::init_all();

    // Turns over 100 quiet ticks: the PIT is the only interrupt. Once
    // with idle()'s own IDLE, once with IDLE armed beforehand. Each run
    // starts on a tick's edge, bounded (tick_edge()): a tick that does
    // not run would leave the turns below asleep with nothing to wake
    // them, so it ends the letter first.
    uint32_t turns[2] = {0, 0};
    for (uint8_t armed = 0; armed < 2u; ++armed) {
        if (armed != 0u) Sleep::arm(SleepMode::idle);
        if (!tick_edge()) {
            Sleep::disarm();
            TimeEvents<P>::clear_all();
            verdict("the 1024 Hz tick runs (an edge within 10 ms)", false);
            quiesce();
            return;
        }
        const uint32_t t = P::now();
        uint32_t n = 0;
        while (P::now() - t < 100u) {
            kernel_turn();
            ++n;
        }
        turns[armed] = n;
    }
    Sleep::disarm();

    // A quiet turn whose idle() a pending interrupt returns at once, and
    // that idle() alone the same way: the difference is the turn's own
    // work (the time events' scan, three empty queues, the masked
    // re-check). The PIT is held off so only the raised flag interrupts.
    const uint32_t cost = stamp_cost();
    Ticker::pause();
    alarm_mode = 0;
    (void)Alarm::init({.mode = TcbMode::periodic, .clock = TcbClock::div1, .compare = 0xFFFF});
    Alarm::enable_capt_interrupt(true);
    uint32_t turn_cycles = 0xFFFFFFFFu, idle_cycles = 0xFFFFFFFFu, isr_cycles = 0xFFFFFFFFu;
    bool raised = true;
    for (uint8_t i = 0; i < 16u; ++i) {
        {
            P::CriticalSection cs;          // the same interrupt taken awake
            if (!raise_alarm()) {           // no flag: an idle() below would never wake
                raised = false;
                break;
            }
            const uint32_t c0 = cycles_now();
            sei();
            __asm__ __volatile__("nop");    // SEI's shadow: one instruction first
            cli();
            const uint32_t c1 = cycles_now();
            if (c1 - c0 - cost < isr_cycles) isr_cycles = c1 - c0 - cost;
        }
        {
            P::CriticalSection cs;
            if (!raise_alarm()) {           // no flag: an idle() below would never wake
                raised = false;
                break;
            }
            const uint32_t c0 = cycles_now();
            kernel_turn();
            const uint32_t c1 = cycles_now();
            if (c1 - c0 - cost < turn_cycles) turn_cycles = c1 - c0 - cost;
        }
        {
            P::CriticalSection cs;
            if (!raise_alarm()) {           // no flag: an idle() below would never wake
                raised = false;
                break;
            }
            const uint32_t c0 = cycles_now();
            P::idle();
            const uint32_t c1 = cycles_now();
            cli();
            if (c1 - c0 - cost < idle_cycles) idle_cycles = c1 - c0 - cost;
        }
    }
    Alarm::enable_capt_interrupt(false);
    Alarm::disable();
    Ticker::resume();
    TimeEvents<P>::clear_all();

    print(serial, "  100 quiet ticks: ", turns[0], " kernel turns with idle()'s own IDLE, ",
          turns[1], " with IDLE armed beforehand", crlf);
    print(serial, "  a quiet turn whose idle() a pending interrupt returns at once: ", turn_cycles,
          " cycles; that idle() alone: ", idle_cycles, " cycles; the turn's own work: ",
          static_cast<int32_t>(turn_cycles) - static_cast<int32_t>(idle_cycles), crlf);
    print(serial, "  the same interrupt taken awake (sei, nop, cli): ", isr_cycles,
          " cycles; so idle() itself, its sleep and wake included: ",
          static_cast<int32_t>(idle_cycles) - static_cast<int32_t>(isr_cycles), crlf);
    verdict("TCB0 raised its flag for every costed turn (the instrument)", raised);
    // One turn per tick from an edge: 100. +-1 at the ends - a turn that
    // finds the edge's own tick still pending returns at once, and the
    // last tick may land before or after the count's comparison.
    verdict("the kernel loop turns once per interrupt (100 ticks: 99..101 turns)",
            turns[0] >= 99u && turns[0] <= 101u);
    verdict("and so it does with IDLE armed beforehand", turns[1] >= 99u && turns[1] <= 101u);
    quiesce();
}

// ---- i the breadcrumb across real resets ----------------------------------------------
// This test spans sixteen resets. Its state lives in `token`, a .noinit
// object of this app, and every leg is entered from main() at boot.

void bank(uint8_t phase) {
    token.magic = token_magic;
    token.canary = token_canary;
    token.phase = phase;
    token.in_all = in_all_run ? 1 : 0;
    token.i_pass = passed;
    token.i_fail = failed;
}

void report_boot() {
    print(serial, "  boot: RSTFR=", hex(boot_reset.raw),
          boot_reset.power_on ? " POR" : "",
          boot_reset.brown_out ? " BOR" : "",
          boot_reset.external ? " EXT" : "",
          boot_reset.watchdog ? " WDT" : "",
          boot_reset.software ? " SW" : "",
          boot_reset.updi ? " UPDI" : "",
          boot_record ? "; a panic record was pending" : "; no panic record",
          crlf);
}

/// Phase 1: write the breadcrumb through panic() and let the watchdog
/// take the board down under it.
[[noreturn]] void arm_watchdog_panic() {
    token.code = static_cast<uint8_t>(PanicCode::assert_failed);
    token.context = 0x5A;
    bank(1);
    print(serial, "  arming WDT 8 ms and panicking (the board will reset) ...", crlf);
    (void)console_drain();          // a line cut by the reset costs only its text
    (void)Watchdog::arm(WdtTime::ms8);
    panic<P, HaltReporter>(PanicCode::assert_failed, 0x5A);
}

/// Phases 5 and 6: THE WATCHDOG THROUGH A SLEEP (22.2: it runs in every
/// sleep mode). WDT at 64 ms, then the CPU put to sleep in `m` over and
/// over, the Ticker's PIT (1024 Hz) the only wake source - the CPU awake
/// a few microseconds a tick - and every wake counted in the token. A
/// watchdog that counted only while the CPU runs would need 64 ms of
/// AWAKE time, tens of thousands of ticks; one that counts through the
/// sleep resets the device after its period, 64 cycles of its own
/// 1.024 kHz (OSC32K / 32, the PIT's 1024 Hz from the same oscillator, so
/// the oscillator's error does not move the count), plus the CTRLA write's
/// synchronization: 2..3 WDT cycles (the figure the WDT chapter's
/// Synchronization section gives for the WDR; it gives none for CTRLA),
/// and +-1 tick for the phase between the two dividers: 65..68 ticks.
/// 200 ticks without a reset end the leg in software, and the next boot
/// says so.
[[noreturn]] void wdt_through_sleep(uint8_t phase, SleepMode m, WdtTime period = WdtTime::ms64,
                                    uint16_t bound = 200u) {
    bank(phase);
    token.note = 0;
    token.wakes = 0;
    (void)console_drain();          // a line cut by the reset costs only its text
    (void)Watchdog::arm(period);
    uint16_t wakes = 0;
    while (wakes < bound) {
        cli();
        Sleep::arm(m);
        sei();
        Sleep::sleep();
        Sleep::disarm();
        ++wakes;
        token.wakes = wakes;
    }
    (void)Watchdog::off();
    token.note = 1;
    Reset::software();
}

/// The verdicts of a phase-5/6 boot.
void wdt_sleep_verdicts(const char* mode) {
    print(serial, "  the watchdog through ", mode, ": ", token.wakes, " sleeps woken by "
          "the 1024 Hz tick before the reset (64 ms = 64 ticks, + 2..3 for the "
          "enable's synchronization, +-1 of phase)", token.note ? "; NO RESET came" : "", crlf);
    verdict("the watchdog reset the device out of the sleep, not software",
            token.note == 0 && boot_reset.watchdog && !boot_reset.software);
    verdict("after its period counted THROUGH the sleeps: 65..68 ticks",
            token.wakes >= 65u && token.wakes <= 68u);
}

/// Phase 7: EVERY OTHER PERIOD, timed the same way in STANDBY - one reset
/// each, the token carrying the index across. A period is 8 x 2^(code-1)
/// cycles of the WDT's 1.024 kHz (22.5.1's PERIOD field, 8 ms to 8 s),
/// which the 1024 Hz tick counts one for one; the bound is phases 5/6's:
/// the period, + 2..3 for the enable's synchronization, +-1 of phase -
/// N + 1 .. N + 4 ticks; the software end N + 200.
constexpr WdtTime sweep_periods[] = {WdtTime::ms8,  WdtTime::ms16, WdtTime::ms32, WdtTime::ms125,
                                     WdtTime::ms250, WdtTime::ms500, WdtTime::s1, WdtTime::s2,
                                     WdtTime::s4,   WdtTime::s8};
constexpr uint8_t sweep_count = static_cast<uint8_t>(sizeof sweep_periods / sizeof sweep_periods[0]);
constexpr uint16_t wdt_cycles(WdtTime t) {
    return static_cast<uint16_t>(8u << (static_cast<uint8_t>(t) - 1u));
}
static_assert(wdt_cycles(WdtTime::ms64) == 64u && wdt_cycles(WdtTime::s8) == 8192u,
              "the PERIOD field doubles from 8 cycles");

[[noreturn]] void wdt_period_leg(uint8_t k) {
    token.sweep = k;
    const WdtTime t = sweep_periods[k];
    print(serial, "  arming WDT at ", wdt_cycles(t), " cycles and sleeping in STANDBY on the tick ...", crlf);
    wdt_through_sleep(7, SleepMode::standby, t, static_cast<uint16_t>(wdt_cycles(t) + 200u));
}

void wdt_period_verdict(uint8_t k) {
    const uint16_t n = wdt_cycles(sweep_periods[k]);
    print(serial, "  the watchdog at ", n, " cycles: ", token.wakes, " ticks to the reset (exp ", n + 1u,
          "..", n + 4u, ")", token.note ? "; NO RESET came" : "", crlf);
    verdict("the watchdog's period counted through STANDBY: N + 1 .. N + 4 ticks, a reset",
            token.note == 0 && boot_reset.watchdog && token.wakes >= n + 1u && token.wakes <= n + 4u);
}

void ti_reset() {
    print(serial, "i the panic breadcrumb across real resets", crlf);
    report_boot();
    verdict("this boot names a reset source", boot_reset.any());
    verdict("no panic record is pending on a clean start", !boot_record);
    verdict("the WDT is unlocked (WDTCFG fuse OFF)", !Watchdog::locked());
    verdict("the WDT starts disabled", !Watchdog::enabled());
    if (Watchdog::locked() || Watchdog::enabled()) {
        skip("the reset legs: the watchdog is not ours to drive on this board "
             "(locked or enabled by its fuse)");
        return;
    }
    verdict("arm(8 ms) accepted", Watchdog::arm(WdtTime::ms8));
    verdict("PERIOD and WINDOW read back",
            Watchdog::period() == WdtTime::ms8 && Watchdog::window() == WdtTime::off);
    static_assert(wdt_time_us(WdtTime::ms8) == 7812u, "wdt_time_us(ms8) is the data sheet's 7812 us");
    verdict("arm(8 s, window 8 ms) accepted",
            Watchdog::arm(WdtTime::s8, WdtTime::ms8));
    verdict("both fields read back",
            Watchdog::period() == WdtTime::s8 && Watchdog::window() == WdtTime::ms8);
    verdict("off() disables it again", Watchdog::off() && !Watchdog::enabled());
    arm_watchdog_panic();
}

/// Everything after a reset: called from main() instead of the banner.
void ti_resume() {
    passed = token.i_pass;
    failed = token.i_fail;
    in_all_run = token.in_all != 0;
    const uint8_t phase = token.phase;
    if (phase == 7) {
        print(serial, crlf, "i (continued after reset 7 of 7: the watchdog's period ", token.sweep + 1u,
              " of ", sweep_count, ")", crlf);
    } else {
        print(serial, crlf, "i (continued after reset ", phase, " of 7)", crlf);
    }
    report_boot();

    if (phase == 1) {
        verdict("RSTFR names a WATCHDOG reset", boot_reset.watchdog);
        verdict("and no other source", boot_reset.raw == 0x08u);
        verdict("the breadcrumb survived the reset", boot_record.has_value());
        verdict("its magic is panic_magic",
                boot_record && boot_record->magic == panic_magic);
        verdict("its code is the one panic() was given",
                boot_record && boot_record->code == token.code);
        verdict("its context byte came through untouched",
                boot_record && boot_record->context == token.context);
        verdict("a second take_panic_record() returns nothing", !boot_record_twice);

        // Phase 2: a WINDOW violation. PERIOD 8 s would take forever;
        // the closed window makes the WDR itself the reset.
        bank(2);
        token.note = 0;
        print(serial, "  arming WDT PERIOD=8 s WINDOW=64 ms, one WDR to activate the "
                      "window and a second one inside it ...", crlf);
        (void)console_drain();      // a line cut by the reset costs only its text
        (void)Watchdog::arm(WdtTime::s8, WdtTime::ms64);
        (void)Watchdog::sync();            // the window is in force only now
        Watchdog::clear();                 // activates the window (22.3.3.2)
        delay_us(clock, 5'000u);           // let that WDR synchronize
        Watchdog::clear();                 // 5 ms into a 62.5 ms closed window
        delay_us(clock, 200'000u);         // window mode did not act
        token.note = 1;
        (void)Watchdog::off();
        Reset::software();
    }

    if (phase == 2) {
        verdict("a WDR inside the closed window reset the device", token.note == 0);
        if (token.note == 0) {
            verdict("RSTFR names a WATCHDOG reset, not a software one",
                    boot_reset.watchdog && !boot_reset.software);
        }
        verdict("a fresh boot after a clean take reports NO pending record",
                !boot_record.has_value());

        // Phase 3: the same breadcrumb, ended by a SOFTWARE reset from
        // inside the reporter.
        token.code = static_cast<uint8_t>(PanicCode::kernel_fault);
        token.context = 0xA5;
        bank(3);
        print(serial, "  panicking into a reporter that resets in software ...", crlf);
        (void)console_drain();      // a line cut by the reset costs only its text
        panic<P, ResetReporter>(PanicCode::kernel_fault, 0xA5);
    }

    if (phase == 3) {
        verdict("RSTFR names a SOFTWARE reset", boot_reset.software);
        verdict("and no watchdog reset", !boot_reset.watchdog);
        verdict("the breadcrumb survived a software reset too",
                boot_record.has_value());
        verdict("code and context are the reporter run's",
                boot_record && boot_record->code == token.code &&
                    boot_record->context == token.context);
        verdict("a second take_panic_record() returns nothing", !boot_record_twice);

        // Phase 4: the watchdog lock, then a plain software reset with
        // no panic at all.
        verdict("the WDT is unlocked again after a reset", !Watchdog::locked());
        verdict("and disabled", Watchdog::off() && !Watchdog::enabled());
        Watchdog::lock();
        verdict("LOCK reads back", Watchdog::locked());
        verdict("arm() refuses while CTRLA is locked", !Watchdog::arm(WdtTime::ms8));
        verdict("and nothing was written", !Watchdog::enabled());
        bank(4);
        print(serial, "  resetting in software with no panic at all ...", crlf);
        (void)console_drain();      // a line cut by the reset costs only its text
        Reset::software();
    }

    if (phase == 4) {
        verdict("RSTFR names a SOFTWARE reset", boot_reset.software);
        verdict("the reset released the watchdog lock", !Watchdog::locked());
        verdict("a plain reset leaves no panic record", !boot_record.has_value());
        print(serial, "  arming WDT 64 ms and sleeping in STANDBY on the tick ...", crlf);
        wdt_through_sleep(5, SleepMode::standby);
    }

    if (phase == 5) {
        wdt_sleep_verdicts("STANDBY");
        print(serial, "  arming WDT 64 ms and sleeping in POWER-DOWN on the tick ...", crlf);
        wdt_through_sleep(6, SleepMode::power_down);
    }

    if (phase == 6) {
        wdt_sleep_verdicts("POWER-DOWN");
        wdt_period_leg(0);
    }

    // phase 7: one boot per period of the sweep, then the last boot.
    if (token.sweep < sweep_count) {
        wdt_period_verdict(token.sweep);
    }
    if (token.sweep + 1u < sweep_count) {
        wdt_period_leg(static_cast<uint8_t>(token.sweep + 1u));
    }
    verdict("the .noinit token crossed every reset intact",
            token.canary == token_canary);
    token.magic = 0;
    token.phase = 0;
    // Letter i skips only before its first reset, so a resumed boot has
    // no skips of its own; the run's are the ones banked before i.
    tally("  -> ", passed, failed, 0u);
    print(serial, crlf);
    if (in_all_run) {
        tally("ALL: ", static_cast<uint16_t>(token.all_pass + passed),
              static_cast<uint16_t>(token.all_fail + failed), token.all_skip);
    }
}

// ---- the menu -----------------------------------------------------------------------

using TestFn = void (*)();
struct Test { char key; TestFn fn; };
constexpr Test tests[] = {
    {'a', ta_folded}, {'b', tb_runtime}, {'c', tc_rebase}, {'d', td_cycles},
    {'e', te_critical}, {'f', tf_idle}, {'g', tg_ring}, {'h', th_timebase},
    {'k', tk_turns}, {'t', tt_whole}, {'v', tv_failure}, {'w', tw_edge}, {'i', ti_reset},
};
constexpr char all_keys[] = "abcdefghktvwi";

void run(TestFn fn) {
    passed = failed = 0;
    skipped = 0;
    fn();
    tally("  -> ", passed, failed, skipped);
    print(serial, crlf);
}

void run_set(const char* keys) {
    uint16_t tp = 0, tf = 0;
    uint16_t ts = 0;
    in_all_run = true;
    for (const char* k = keys; *k != 0; ++k) {
        for (const Test& t : tests) {
            if (t.key != *k) continue;
            token.all_pass = tp;          // banked before the test that may reset
            token.all_fail = tf;
            token.all_skip = ts;
            run(t.fn);
            tp += passed;
            tf += failed;
            ts = static_cast<uint16_t>(ts + skipped);
        }
    }
    in_all_run = false;
    tally("ALL: ", tp, tf, ts);
}

void help() {
    print(serial, "test_avr_platform: a delay_us folded | b delay_us runtime | "
                  "c delay across a rebase | d delay_cycles | e critical section | "
                  "f idle | g ring and queue | h timebase | k the kernel's turns | "
                  "t a trace read whole | v the clock failure beside the program | w the idle path against a placed edge | i panic breadcrumb "
                  "across sixteen REAL resets (the watchdog's periods among them)    -> z = all (i last)", crlf);
}

} // namespace

ISR(USART2_RXC_vect) { (void)Serial::rxc(); }
ISR(USART2_DRE_vect) { Serial::dre(); }
ISR(RTC_PIT_vect)    { Ticker::pit(); }
#if defined(CLKCTRL_CFDEN_bm)
ISR(CLKCTRL_CFD_vect) { cfd_body<DynClock>(); }
#endif

ISR(TCB0_INT_vect) {
    if (alarm_mode == 3) {
        // The flag is taken before the edge is counted, so no edge is
        // swallowed uncounted; once the last edge asked for is counted
        // the compare parks and the flag is taken again - an edge
        // between the two is past the last one, and a handler run for it
        // would only lengthen the try.
        (void)Alarm::take_flags();
        const uint8_t hits = static_cast<uint8_t>(edge_hits + 1u);
        edge_hits = hits;
        if (hits >= edge_stop) {
            Alarm::compare(0xFFFFu);       // no later edge before the rescue
            (void)Alarm::take_flags();
        }
        return;
    }
    (void)Alarm::take_flags();
#if defined(CLKCTRL_CFDEN_bm)
    if (alarm_mode == 5) {
        // v's placement: one edge, then the detector's vector, whose flag
        // is already up, enters after this handler's RETI.
        alarm_mode = 0;
        Alarm::disable();
        ClockFailure::interrupt(true, /*nmi=*/false);
        return;
    }
#endif
    if (alarm_mode == 1) {
        alarm_stamp = cycles_now();
        alarm_ran = true;
    } else if (alarm_mode == 4) {
        const uint16_t n = static_cast<uint16_t>(race_seq + 1u);
        race_seq = n;
        race_trace.stamp(static_cast<uint8_t>(n), n);
    } else if (alarm_mode == 2) {
        for (uint8_t k = 0; k < 4; ++k) {
            const uint16_t next = produce_seq;
            if (next >= produce_limit) {
                break;
            }
            if (ring.push(next)) {
                produce_seq = static_cast<uint16_t>(next + 1);
            } else {
                // Refused, not lost: the same value goes again next tick.
                produce_rejects = static_cast<uint16_t>(produce_rejects + 1);
                break;
            }
        }
    }
}

ISR(TCB3_INT_vect) {
    (void)Rescue::take_flags();
    rescue_hits = static_cast<uint8_t>(rescue_hits + 1u);
}

int main() {
    // FIRST: the two things a later line would destroy. RSTFR
    // accumulates until someone clears it, and the breadcrumb is a
    // fetch-and-clear.
    boot_reset = Reset::take_flags();
    boot_record = take_panic_record<P>();
    boot_record_twice = take_panic_record<P>().has_value();

    const bool xtal = SysClock::init();
    Serial::init(clock, 460800);
    Ticker::init();
    stopwatch_init();
    sei();

    // A leg resumes only on the reset it asked for - a software or a
    // watchdog reset, RSTFR.SWRF or WDRF - never on the programmer's UPDI
    // reset, which raises UPDIRF instead (DS40002247B 14.5.1) and which a
    // token left by a hang and a reflash would otherwise meet: that token
    // is dropped. avrdude cannot end a declared leg in the RAM before its
    // closing reset (cli/bench/flash.py), so the cause is this path's
    // gate; each phase's verdict names the one of the two it asked for,
    // which the gate leaves open.
    if (token.magic == token_magic && token.phase != 0 &&
        (boot_reset.software || boot_reset.watchdog)) {
        ti_resume();
    } else {
        token.magic = 0;
        auto board = board_id();
        if (board.empty()) board = "?";
        if constexpr (at24) {
            print(serial, crlf, "test_avr_platform - platform test suite (board ", board,
                  ", clk=", xtal ? "XTAL" : "OSCHF",
                  " 24 MHz, silicon rev ", hex(SYSCFG.REVID), ")", crlf);
        } else {
            print(serial, crlf, "test_avr_platform - platform test suite (board ", board,
                  ", clk=", xtal ? "XTAL" : "OSCHF", " ", mhz,
                  " MHz, silicon rev ", hex(SYSCFG.REVID), ")", crlf);
        }
        report_boot();
        help();
    }
    print(serial, "> ");
    for (;;) {
        uint8_t c;
        if (!Serial::read_byte(c)) continue;
        if (c == '\r' || c == '\n') continue;
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') { help(); }
        else if (c == 'z' || c == 'Z') { run_set(all_keys); }
        else {
            bool found = false;
            for (const Test& t : tests) if (t.key == c) { run(t.fn); found = true; }
            if (!found) print(serial, "unknown letter (? for the menu)", crlf);
        }
        print(serial, "> ");
    }
}
