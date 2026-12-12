// test_rp2040_platform - the reference bench suite for the RP2040's
// PLATFORM: the running half (the PRIMASK critical section, the idle
// hook, the SysTick timebase, delay_us, the reset controller, the
// atomic register aliases, the system timer that is this chip's
// microsecond ruler) and the failing half - rp2040/reset.hpp (the
// causes, the software reset, the panic breadcrumb across real
// resets) and rp2040/watchdog.hpp (the tick, the countdown with
// erratum E1's double decrement, the forced reset, the scratch
// registers).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The console is the Debug Probe's UART bridge on GP0
// (TX) / GP1 (RX) = UART0, and every clock this suite measures is
// inside the chip.
//
// THE RULER IS THE SYSTEM TIMER (rp2040/timer.hpp): 64 bits of
// microseconds on the watchdog tick from clk_ref, which is the crystal
// undivided - independent of clk_sys, so it judges SysTick, delay_us
// and the PLL's ratio; it shares the crystal with them, so the
// crystal's own accuracy is nobody's verdict here.
//
// What is exercised, letter by letter:
//   a  the boot story: the chip id, VTOR where the second stage left
//      it, core 0, the causes of this boot read twice, what the reset
//      controller holds released, the tick, no breadcrumb pending
//   b  the critical section: PRIMASK saved and restored, nesting, a
//      masked window seen by the ruler, and the idle hook returning on
//      the tick
//   c  the SysTick timebase: reload, ticks/millis/secs/now coherence,
//      200 ticks against the ruler (the PLL's ratio), and the VAL-delta
//      accumulation delay.hpp is built on
//   d  delay_us on the SysTick counter, bracketed by the ruler: at
//      least, never early (the series read on its second, warm pass), the
//      cap, the no-counter refusal
//   e  the reset controller: a block held and released, RESET_DONE's
//      latency, cycle()
//   f  the atomic aliases (set, clear, xor, masked write) on a scratch
//      register, every one read back
//   g  the panic breadcrumb WITHOUT a reset: written, taken once, gone
//   h  WFI idle over 200 ticks: the awake fraction on the ruler
//   j  the system timer itself: the 64-bit read against the latched
//      one, monotonic, an alarm 2 ms ahead and its interrupt latency,
//      disarm, the raised flag, the force bit
//   w  THE IDLE PATH AGAINST AN INTERRUPT'S EDGE, PLACED TO THE CYCLE:
//      an edge put D cycles after its placement, D walking 400 cycles,
//      then a fixed lead of bus reads and the kernel's own shape - a
//      masked check, idle(), until one edge was served (and, a second pass, two: the sleep entered right
//      after a handler) - so the edge crosses every instruction of the
//      idle path and of the loop around it, the sleep entry included.
//      Two edges: the tick's own (SysTick, a core exception, placed by a
//      reload of D) and a peripheral line's (PWM slice 0 counting clk_sys
//      to its wrap, placed by a counter write); each in the rungs the
//      idle path has without a hook, light (SLEEPDEEP clear) and standby
//      (set, through the sleep site) - every gate open, then the
//      SLEEP_EN set PRUNED to the core's, the PWM's and the console's. The system timer times each try
//      and alarm 1 RESCUES it 50 ms out: a try that takes the rescue is
//      a wake idle() lost for good, one that ends half a period past the
//      edge it waited for is a wake deferred to the next edge. The SysTick
//      reloads shorten the ticks they land in, so kernel time runs fast
//      during the letter. Prints, per edge and rung, the cycles from an
//      edge that finds the core asleep to the handler and to the caller's
//      loop, the D from which the edge finds it asleep, and how far
//      before the sleep the earliest edge lands
//   k  THE KERNEL'S TURN: a Tenuto pack of three quiet AOs, two with a
//      periodic time event, turned as Tenuto::run() turns it over 100
//      ticks with the tick the only interrupt - one turn per tick, a
//      turn more or fewer allowed at the window's ends - and what a turn
//      costs: idle() with a line already pending (the WFI falls through,
//      the unmask takes the line), and a quiet turn whose idle() finds
//      one, on SysTick's counter
//
//   i  (by name only) FIVE REAL RESETS. This letter reboots the board
//      once per leg and resumes from a token in the watchdog's scratch
//      registers (which survive every reset but RUN and the supply),
//      so it is NOT in `z`: `z` has to be one console session a tool
//      can judge from a single capture. Run it with
//          brio run <board> i --app test_rp2040_platform
//                  --expect="all five legs done" --timeout 120
//      (a marker ending in "> " would stop the capture at the first
//      tally arrow: bin/brio waits for the prompt after the marker)
//      Legs: Reset::core() (SYSRESETREQ: this core alone through the
//      bootrom), Reset::software() (the chip: the watchdog's trigger,
//      REASON.FORCE), a watchdog time-out at 100 ms, a panic through
//      ResetReporter, a HardFault through fault_reset(). Each leg
//      also reports whether a .noinit word survived the reset - a
//      fact this chip promises nowhere - and compares the causes word
//      with the one it banked: the word is a HISTORY (HAD_POR since the
//      power-on, REASON the last watchdog event) that a core reset
//      leaves untouched and a chip reboot marks FORCE.
//   t  the runtime's seven functions (rt/rt.cpp) over every alignment,
//      length and overlap: rt/selftest.hpp's cases, the host suite's own,
//      against the symbols this image links - in `z`
//
// build: boards = pico,weact2040
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "kernel/event_queue.hpp"
#include "kernel/panic.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "rp2040/clock.hpp"
#include "rp2040/delay.hpp"
#include "rp2040/nvic.hpp"
#include "rp2040/pin.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/pwm.hpp"
#include "rp2040/reset.hpp"
#include "rp2040/resets.hpp"
#include "rp2040/sleep.hpp"
#include "rp2040/sysinfo.hpp"
#include "rp2040/ticker.hpp"
#include "rp2040/timer.hpp"
#include "rp2040/uart.hpp"
#include "rp2040/watchdog.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "rt/selftest.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 125'000'000>;
constexpr SysClock clock;
using P = brio::Rp2040Platform<>;

// A word in .noinit, to learn whether SRAM survives each kind of reset
// (the linker script keeps the section NOLOAD, the crt never touches
// it). Inline, because gcc gives an inline variable with a section
// attribute a COMDAT group like the platform's own panic_record_, and a
// plain one would clash.
[[gnu::section(".noinit")]] inline volatile uint32_t noinit_canary;
inline constexpr uint32_t canary_value = 0xC3A5F00Du;

namespace {

using namespace brio;

constexpr UartPins console_pins{
    .tx = {0, PinFunction::uart},
    .rx = {1, PinFunction::uart},
};
using Serial = Uart<0, console_pins>;
constexpr Serial serial;


TestBench<Serial> bench;

// What this boot was told, sampled once in main() before anything can
// disturb it.
uint32_t boot_causes = 0;
std::optional<PanicRecord> boot_record;
bool boot_canary_alive = false;

// ---- the token letter i lives in: the watchdog's SCRATCH0..3 --------------
//
// SCRATCH0 = magic (high half) | leg (low byte); SCRATCH1 = the tally;
// SCRATCH2 = the panic code and context a leg expects at the next boot;
// SCRATCH3 = the causes word standing when the leg started.
// These survive a watchdog reset and a software reset by the chapter's
// own promise (4.7.4), which is why the token is here and the .noinit
// word is only a witness.
inline constexpr uint32_t token_magic = 0x5A12'0000u;

uint8_t token_leg() {
    const uint32_t w = Scratch<0>::read();
    return (w & 0xFFFF'0000u) == token_magic ? static_cast<uint8_t>(w & 0xFFu) : 0u;
}
void token_set(uint8_t leg, uint8_t code = 0, uint8_t context = 0) {
    Scratch<1>::write((static_cast<uint32_t>(bench.passed()) << 16) | bench.failed());
    Scratch<2>::write((static_cast<uint32_t>(code) << 8) | context);
    Scratch<3>::write(boot_causes);
    Scratch<0>::write(token_magic | leg);
}
void token_clear() { Scratch<0>::write(0); }

/// The ruler every wait and span here is read on (util/test_wait.hpp):
/// the system timer's microsecond count (rp2040/timer.hpp): one bus read,
/// legal in any context, which a clk_sys change does not move.
struct Ruler {
    static uint32_t now() { return Timer::now_low(); }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
static_assert(brio::CycleRuler<Ruler>);

/// Let the console's own transmitter fall silent before a timed window:
/// its interrupt would otherwise wake an idle() or lengthen a span. A
/// console still busy after the shared budget (200 ms, util/test_wait.hpp)
/// is a failed verdict, and the caller skips the window it guarded.
bool console_drain() {
    if (brio::console_drain<Ruler, Serial>()) {
        return true;
    }
    bench.verdict("the console fell silent before the timed window", false);
    return false;
}

/// Wait for the kernel tick to move on from `from`: true at the first
/// tick after it, false when five tick periods pass without one - a
/// stopped timebase reported, never hung on. One poll turn is a read of
/// the tick count and one of the ruler.
[[gnu::always_inline]] inline bool tick_after(uint32_t from) {
    return brio::wait_until<Ruler>([from] { return Ticker::ticks() != from; }, 5'000u);
}

/// Wait until `n` kernel ticks have passed since `from`: false when twice
/// their nominal length passes first.
[[gnu::always_inline]] inline bool ticks_since(uint32_t from, uint32_t n) {
    return brio::wait_until<Ruler>([from, n] { return Ticker::ticks() - from >= n; }, n * 2'000u);
}

void print_causes(uint32_t c) {
    if (c == 0u) {
        print(serial, "none (a software reset or a debugger's)");
        return;
    }
    if (c & ResetCause::power_on) print(serial, "POR ");
    if (c & ResetCause::run_pin) print(serial, "RUN ");
    if (c & ResetCause::rescue) print(serial, "PSM_RESTART ");
    if (c & ResetCause::watchdog_timer) print(serial, "WATCHDOG_TIMER ");
    if (c & ResetCause::watchdog_force) print(serial, "WATCHDOG_FORCE ");
}

void report_boot() {
    print(serial, "  causes: ");
    print_causes(boot_causes);
    print(serial, "; .noinit canary ", boot_canary_alive ? "SURVIVED" : "gone",
          "; breadcrumb ");
    if (boot_record) {
        print(serial, "code ", boot_record->code, " context ", hex(boot_record->context));
    } else {
        print(serial, "none");
    }
    print(serial, crlf);
}

// =============================================================================
// a - the boot story
// =============================================================================
void ta_boot() {
    const ChipId id = ChipId::read();
    print(serial, "  chip: manufacturer ", hex(id.manufacturer), " part ", hex(id.part),
          " revision B", id.revision, " gitref ", hex(ChipId::gitref()), crlf);
    bench.verdict("SYSINFO names Raspberry Pi's RP2040",
                  id.manufacturer == ChipId::raspberry_pi && id.part == ChipId::rp2040);

    const uint32_t vtor = SCB->VTOR;
    print(serial, "  VTOR=", hex(vtor), " core ", P::core_id(), crlf);
    bench.verdict("VTOR is the vector table at flash offset 0x100, where the "
                  "second stage left it",
                  vtor == 0x10000100u);
    bench.verdict("this is core 0", P::core_id() == 0u);

    report_boot();
    const uint32_t c1 = Reset::causes();
    const uint32_t c2 = Reset::causes();
    bench.verdict("the causes are unchanged by reading them",
                  c1 == c2 && c1 == boot_causes);

    const uint32_t done = RESETS->RESET_DONE;
    print(serial, "  RESET_DONE=", hex(done), " (the blocks out of reset now)", crlf);
    bench.verdict("the timer, the IO and pad banks and UART0 are out of reset, "
                  "released by the drivers this suite started",
                  Resets::released(ResetBlock::timer | ResetBlock::io_bank0 |
                                   ResetBlock::pads_bank0 | ResetBlock::uart0));
    bench.verdict("the watchdog tick runs at the crystal's megahertz",
                  WatchdogTick::running() && WatchdogTick::cycles() == SysClock::xtal_hz / 1'000'000u);
    bench.verdict("no breadcrumb is pending on a clean start", !boot_record);
}

// =============================================================================
// b - the critical section and the idle hook
// =============================================================================
void tb_critical() {
    bench.verdict("interrupts are enabled when a letter runs", P::interrupts_enabled());

    bool inside = true, nested = true, after_inner = false, after_outer = false;
    {
        P::CriticalSection cs;
        inside = P::interrupts_enabled();
        {
            P::CriticalSection inner;
            nested = P::interrupts_enabled();
        }
        after_inner = P::interrupts_enabled();
    }
    after_outer = P::interrupts_enabled();
    bench.verdict("a critical section masks", !inside);
    bench.verdict("a nested one is still masked", !nested);
    bench.verdict("leaving the INNER scope does not unmask (PRIMASK is saved "
                  "and restored, not cleared)",
                  !after_inner);
    bench.verdict("leaving the outer scope unmasks", after_outer);

    // A masked window: the tick's interrupt is held pending, once, and the
    // RULER sees the window's true length.
    const uint32_t t0 = Ticker::ticks();
    const uint32_t u0 = Ruler::now();
    {
        P::CriticalSection cs;
        brio::spin_us<Ruler>(5000);
    }
    const uint32_t window_us = Ruler::now() - u0;
    const uint32_t through_mask = Ticker::ticks() - t0;
    print(serial, "  ", window_us, " us with interrupts masked advanced the tick by ",
          through_mask, " ms", crlf);
    // The bound: SysTick's interrupt is a pending bit, so the window's five
    // ticks coalesce into the one served at the unmask - 1, or 2 when a
    // tick lands between the read of t0 and the mask. A tick that counted
    // through the mask would read 5 or 6 and fail.
    bench.verdict("a masked window LOSES ticks (SysTick's interrupt is a pending "
                  "bit, not a counter - one tick is delivered, the rest coalesce)",
                  window_us >= 5000u && through_mask >= 1u && through_mask <= 2u);

    // idle(): WFI, then unmask. Any enabled interrupt wakes it, so the
    // console has to be silent first.
    if (!console_drain()) {
        return;
    }
    const uint32_t t1 = Ticker::ticks();
    const uint32_t u1 = Ruler::now();
    uint8_t calls = 0;
    while (Ticker::ticks() == t1 && calls < 20u) {
        P::idle();
        ++calls;
    }
    const uint32_t idle_us = Ruler::now() - u1;
    print(serial, "  with the console silent, ", calls, " idle() call(s) covered the ",
          idle_us, " us to the next tick", crlf);
    bench.verdict("idle() sleeps and the tick is what brings it back, inside one "
                  "tick period",
                  calls >= 1u && calls < 20u && idle_us <= 2000u);
    bench.verdict("and it comes back with interrupts enabled", P::interrupts_enabled());
}

// =============================================================================
// c - the SysTick timebase
// =============================================================================
void tc_ticker() {
    const uint32_t reload = SysTick->LOAD;
    print(serial, "  SysTick CTRL=", hex(SysTick->CTRL), " LOAD=", reload, " (",
          SysClock::hz / Ticker::ticks_per_second - 1u, " expected)", crlf);
    bench.verdict("the reload is Clock::hz / tps - 1",
                  reload == SysClock::hz / Ticker::ticks_per_second - 1u);
    bench.verdict("the counter runs on the processor clock with its interrupt armed",
                  (SysTick->CTRL & (SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                                    SysTick_CTRL_ENABLE_Msk)) ==
                      (SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                       SysTick_CTRL_ENABLE_Msk));

    const uint32_t ticks = Ticker::ticks();
    const uint32_t ms = Ticker::millis();
    const uint32_t secs = Ticker::secs();
    TimeStamp stamp{};
    Ticker::now(stamp);
    print(serial, "  ticks=", ticks, " millis=", ms, " secs=", secs, " now=", stamp, crlf);
    bench.verdict("millis() is ticks() at 1000 Hz (no correction, no drift)",
                  ms >= ticks && ms - ticks <= 2u);
    bench.verdict("secs() is the whole-second part of the same counter",
                  secs == ticks / 1000u || secs == (ticks + 2u) / 1000u);
    bench.verdict("now() agrees with both counters",
                  stamp.seconds == secs || stamp.seconds == secs + 1u);

    // THE RATIO. Two hundred SysTick periods on clk_sys against the
    // ruler on clk_ref: both derive from the crystal, so the error is
    // the PLL's ratio and the reload's rounding, and a microsecond or
    // two of phase at each end.
    const uint32_t target = 200;
    if (!tick_after(Ticker::ticks())) {
        bench.verdict("the kernel tick advances (five periods waited)", false);
        return;
    }
    const uint32_t t0 = Ticker::ticks();
    const uint32_t u0 = Ruler::now();
    const bool counted = ticks_since(t0, target);
    const uint32_t span = Ruler::now() - u0;
    if (!counted) {
        bench.verdict("200 ticks came within 400 ms of the ruler", false);
        return;
    }
    const uint32_t expected_us = target * 1000u;
    const uint32_t err = span > expected_us ? span - expected_us : expected_us - span;
    print(serial, "  200 ticks = ", span, " us on the ruler, error ", err, " us (",
          err * 1000000ULL / expected_us, " ppm)", crlf);
    bench.verdict("200 ticks of SysTick are 200 ms of the microsecond ruler within "
                  "20 us: the PLL's ratio and the reload are exact",
                  err <= 20u);

    // The VAL-delta accumulation delay.hpp is built on, against the
    // interrupt count over 200 wraps.
    const uint32_t period = reload + 1u;
    // The accumulation is the wait's condition, sampled every turn, until
    // 200 ticks have passed - bounded at 400 ms of the ruler. A turn
    // (a VAL read, the tick count, the ruler) is far under the period, the
    // one requirement of a delta that folds one reload.
    uint32_t last = SysTick->VAL;
    uint32_t accumulated = 0;
    const uint32_t t1 = Ticker::ticks();
    const bool wrapped = brio::wait_until<Ruler>([&] {
        const uint32_t now = SysTick->VAL;
        accumulated += (last >= now) ? (last - now) : (last + period - now);
        last = now;
        return Ticker::ticks() - t1 >= target;
    }, 2u * target * 1000u);
    if (!wrapped) {
        bench.verdict("200 ticks came within 400 ms of the ruler", false);
        return;
    }
    const uint32_t expected = target * period;
    const uint32_t cerr = accumulated > expected ? accumulated - expected
                                                 : expected - accumulated;
    print(serial, "  200 ticks = ", accumulated, " cycles by VAL deltas, ", expected,
          " expected, error ", cerr, " cycles", crlf);
    bench.verdict("the VAL-delta accumulation tracks the interrupt count over "
                  "200 wraps to under a period's worth of error",
                  cerr < period);
}

// =============================================================================
// d - delay_us (rp2040/delay.hpp) on the ruler
// =============================================================================
void td_delay() {
    uint32_t zero_max = 0;
    for (uint8_t k = 0; k < 8; ++k) {
        const uint32_t t0 = Ruler::now();
        const uint32_t b = Ruler::now() - t0;
        if (b > zero_max) zero_max = b;
    }
    print(serial, "  empty measurement bracket: up to ", zero_max, " us of its own", crlf);

    // THE COLD CALL, measured apart: the first delay_us of the program
    // runs its loop out of the flash through an XIP cache that has
    // never seen it, and pays the QSPI fetches - a cost of this chip's
    // memory system, not of the wait, and one a program pays once per
    // eviction. The series below runs warm.
    const uint32_t c0 = Ruler::now();
    (void)delay_us(clock, 5u);
    const uint32_t cold = Ruler::now() - c0;
    const uint32_t w0 = Ruler::now();
    (void)delay_us(clock, 5u);
    const uint32_t warm = Ruler::now() - w0;
    print(serial, "  first delay_us(5) of the program: ", cold, " us (the XIP cache filling); "
          "the second: ", warm, " us", crlf);
    bench.verdict("the cold first call costs the cache fill and the warm one does not: "
                  "the cold call under 40 us, the warm one within 10 us of its span",
                  cold >= 5u && cold <= 40u && warm >= 5u && warm <= 15u);

    // THE BOUND, derived. The wait counts SysTick at clk_sys, 125 cycles
    // a microsecond exactly (cortexm/delay.hpp's ceil adds nothing at
    // 125 MHz), and ends at the first poll past its count: a poll is a few
    // cycles, the call's entry and return a few dozen - under 1 us, ALL
    // WARM. Warm is arranged, not assumed: the series runs twice and only
    // the second pass is read. The first pass fills the XIP cache with the
    // bracket's own instructions - this loop's, which neither call above
    // ran - and with delay_us, and nothing runs between the two passes or
    // between two spans of a pass but the loop: the console is drained once
    // before both and printed to after them, so no UART entry lands in a
    // span and no print evicts a line. Run once, with a print between two
    // spans, the first span read 8 us for 5 on a fresh boot and 5 or 6 once
    // the loop was cached: the cold loop's 2 to 3 us. A kernel tick may still land in a span (one a millisecond,
    // the 500 and 900 us spans may meet one): SysTick's handler is 17
    // instructions on its common path in the release listing, some 30
    // cycles, and the core's entry and return some 30 more - under 60
    // cycles, half a microsecond at 125 MHz, warm in the XIP cache since it
    // runs every millisecond. The ruler reads whole microseconds, its empty
    // bracket measured as zero_max. So a span lasts at most spans[i] + 1 +
    // 1 us, read as at most that plus zero_max.
    constexpr uint32_t late_us = 2u;
    static const uint32_t spans[] = {5, 30, 100, 500, 900};
    constexpr uint8_t span_count = sizeof(spans) / sizeof(spans[0]);
    uint32_t span_took[span_count] = {};
    bool served[span_count] = {};
    if (!console_drain()) {
        return;
    }
    for (uint8_t pass = 0; pass < 2u; ++pass) {
        for (uint8_t i = 0; i < span_count; ++i) {
            const uint32_t t0 = Ruler::now();
            served[i] = delay_us(clock, spans[i]);
            span_took[i] = Ruler::now() - t0;
        }
    }
    bool all_exact = true;
    for (uint8_t i = 0; i < span_count; ++i) {
        print(serial, "  delay_us(", spans[i], ") -> ", span_took[i], " us measured", crlf);
        if (!served[i] || span_took[i] < spans[i] || span_took[i] > spans[i] + zero_max + late_us) {
            all_exact = false;
        }
    }
    bench.verdict("delay_us serves 5..900 us AT LEAST and within the bracket's "
                  "zero plus 2 us (late_us, derived), on the ruler, the console drained",
                  all_exact);

    uint32_t min_took = 0xFFFFFFFFu;
    uint32_t max_took = 0;
    for (uint16_t k = 0; k < 200; ++k) {
        const uint32_t t0 = Ruler::now();
        (void)delay_us(clock, 50u);
        const uint32_t took = Ruler::now() - t0;
        if (took < min_took) min_took = took;
        if (took > max_took) max_took = took;
    }
    print(serial, "  200 x delay_us(50): min ", min_took, " max ", max_took, " us", crlf);
    bench.verdict("two hundred 50 us waits: NOT ONE EARLY, whatever the counter phase",
                  min_took >= 50u);

    const uint32_t t0 = Ticker::ticks();
    for (uint16_t k = 0; k < 1000; ++k) {
        (void)delay_us(clock, 100u);
    }
    const uint32_t bulk_ms = Ticker::ticks() - t0;
    print(serial, "  1000 x delay_us(100) = ", bulk_ms, " ms of kernel tick (100 due)", crlf);
    bench.verdict("a thousand 100 us waits are 100 ms of kernel time, never less, "
                  "and the per-call overhead costs under 10%",
                  bulk_ms >= 100u && bulk_ms <= 110u);

    uint32_t refusal_us = 0xFFFFFFFFu;
    bool refused = true;
    for (uint8_t k = 0; k < 4; ++k) {
        const uint32_t t0r = Ruler::now();
        refused = refused && !delay_us(clock, 1000u);
        const uint32_t r = Ruler::now() - t0r;
        if (r < refusal_us) refusal_us = r;
    }
    const bool served_999 = delay_us(clock, 999u);
    print(serial, "  delay_us(1000) refused=", refused, " in ", refusal_us,
          " us (min of 4); delay_us(999) served=", served_999, crlf);
    bench.verdict("the CAP is real: a whole tick is REFUSED spending nothing - "
                  "TimeEvent territory - while 999 us is served",
                  refused && refusal_us <= zero_max + 2u && served_999);

    SysTick->CTRL = SysTick->CTRL & ~SysTick_CTRL_ENABLE_Msk;
    uint32_t stopped_us = 0xFFFFFFFFu;
    bool refused_stopped = true;
    for (uint8_t k = 0; k < 4; ++k) {
        const uint32_t t1 = Ruler::now();
        refused_stopped = refused_stopped && !delay_us(clock, 100u);
        const uint32_t r = Ruler::now() - t1;
        if (r < stopped_us) stopped_us = r;
    }
    SysTick->CTRL = SysTick->CTRL | SysTick_CTRL_ENABLE_Msk;
    print(serial, "  SysTick stopped: refused=", refused_stopped, " in ", stopped_us,
          " us (min of 4)", crlf);
    bench.verdict("with SysTick not running delay_us answers false and spends "
                  "nothing (a program with no Ticker has no clock to count on)",
                  refused_stopped && stopped_us <= zero_max + 2u);
}

// =============================================================================
// e - the reset controller
// =============================================================================
void te_resets() {
    // The PWM block: nothing in this suite uses it, and it is held in
    // reset at power-up (2.14.1) - unless a previous life released it.
    const bool before = Resets::released(ResetBlock::pwm);
    const bool adc_before = Resets::released(ResetBlock::adc);
    print(serial, "  PWM at entry: ", before ? "released" : "held", crlf);

    Resets::hold(ResetBlock::pwm);
    bench.verdict("hold(): the block's RESET bit is set and its RESET_DONE clears",
                  Resets::held(ResetBlock::pwm) && !Resets::released(ResetBlock::pwm));

    // THE BOUND, derived. release() is one store through the clear alias
    // and a poll of RESET_DONE, which rises within a handful of clk_sys
    // cycles (rp2040/resets.hpp): with the poll's bus reads, under 1 us
    // at 125 MHz once the path is warm - so it is run once untimed first,
    // filling the XIP cache, and the block held again. The console is
    // drained, so no UART entry lands in the window; a kernel tick may,
    // SysTick's handler under 60 cycles (counted above, in letter d's
    // derivation). The ruler reads whole microseconds, a difference of two
    // reads over by under one: at most 1 + 1 + 1 us.
    constexpr uint32_t release_bound_us = 3u;
    const bool warmed = Resets::release(ResetBlock::pwm);
    Resets::hold(ResetBlock::pwm);
    if (!console_drain()) {
        return;
    }
    const uint32_t t0 = Ruler::now();
    const bool released = Resets::release(ResetBlock::pwm);
    const uint32_t took = Ruler::now() - t0;
    print(serial, "  release(): RESET_DONE within ", took, " us (warm, the console drained)", crlf);
    bench.verdict("release() reports the block ready within 3 us (release_bound_us, derived)",
                  warmed && released && took <= release_bound_us);
    bench.verdict("RESET_DONE stands and RESET is clear",
                  Resets::released(ResetBlock::pwm) && !Resets::held(ResetBlock::pwm));

    bench.verdict("cycle() takes a released block through reset and back",
                  Resets::cycle(ResetBlock::pwm) && Resets::released(ResetBlock::pwm));
    bench.verdict("a block that was never touched stays as it was: the ADC",
                  Resets::released(ResetBlock::adc) == adc_before);
    // Left released: a chapter to come will find it ready.
}

// =============================================================================
// f - the atomic aliases on a scratch register
// =============================================================================
void tf_aliases() {
    volatile uint32_t& s = Scratch<3>::reg();
    const uint32_t keep = s;
    s = 0xF0F0F0F0u;
    hw_set(s, 0x0000000Fu);
    const uint32_t after_set = s;
    hw_clear(s, 0xF0000000u);
    const uint32_t after_clear = s;
    hw_xor(s, 0x000000FFu);
    const uint32_t after_xor = s;
    hw_write_masked(s, 0x12340000u, 0x0FFF0000u);
    const uint32_t after_masked = s;
    s = keep;
    print(serial, "  set -> ", hex(after_set), " clear -> ", hex(after_clear), " xor -> ",
          hex(after_xor), " masked -> ", hex(after_masked), crlf);
    bench.verdict("the SET alias ORs the written bits in", after_set == 0xF0F0F0FFu);
    bench.verdict("the CLR alias clears them", after_clear == 0x00F0F0FFu);
    bench.verdict("the XOR alias flips them", after_xor == 0x00F0F000u);
    bench.verdict("a masked write changes only its mask", after_masked == 0x0234F000u);
}

// =============================================================================
// g - the panic breadcrumb, without a reset
// =============================================================================
void tg_breadcrumb() {
    print(serial, "  panic record at ", hex(reinterpret_cast<uintptr_t>(&P::panic_record())),
          ", the .noinit canary at ", hex(reinterpret_cast<uintptr_t>(&noinit_canary)), crlf);
    bench.verdict("the .noinit section sits in the main SRAM above .bss",
                  reinterpret_cast<uintptr_t>(&noinit_canary) >= 0x20000000u &&
                      reinterpret_cast<uintptr_t>(&noinit_canary) < 0x20040000u);
    bench.verdict("nothing is pending", !take_panic_record<P>());
    record_panic<P>(PanicCode::assert_failed, 0x42);
    const auto taken = take_panic_record<P>();
    bench.verdict("a written record is taken with its code and context",
                  taken && taken->code == static_cast<uint8_t>(PanicCode::assert_failed) &&
                      taken->context == 0x42);
    bench.verdict("and taken only once", !take_panic_record<P>());
}

// =============================================================================
// h - WFI idle over 200 ticks
// =============================================================================
void th_idle() {
    if (!console_drain()) {
        return;
    }
    const uint32_t t0 = Ticker::ticks();
    const uint32_t u0 = Ruler::now();
    uint32_t slept = 0;
    uint32_t calls = 0;
    // A loop that does work (it idles), bounded on the ruler as well as on
    // the tick: 400 ms, twice the window, read from the stamp each turn
    // already takes, so the bound adds no read to the figure. A stopped
    // tick that leaves nothing else to wake idle() is not caught here; the
    // console's line is the only other interrupt.
    while (Ticker::ticks() - t0 < 200u) {
        const uint32_t a = Ruler::now();
        if (a - u0 >= 400'000u) {
            break;
        }
        P::idle();
        slept += Ruler::now() - a;
        ++calls;
    }
    const uint32_t span = Ruler::now() - u0;
    const uint32_t awake = span - slept;
    if (Ticker::ticks() - t0 < 200u) {
        bench.verdict("200 ticks came within 400 ms of the ruler", false);
        return;
    }
    print(serial, "  200 ticks: ", calls, " idle() calls, ", span, " us span, ", awake,
          " us awake (", awake * 1000u / span, " permille)", crlf);
    bench.verdict("one idle() per tick, give or take the console's last byte",
                  calls >= 195u && calls <= 210u);
    bench.verdict("the loop is awake under 2 % of the time with nothing to do",
                  awake * 50u < span);
    bench.verdict("200 ticks are 200 ms on the ruler within a millisecond",
                  span >= 199'000u && span <= 201'500u);
}

// =============================================================================
// j - the system timer
// =============================================================================
volatile uint32_t alarm_entry_us = 0;
volatile uint8_t alarm_fires = 0;

void tj_timer() {
    const uint64_t a = Timer::now();
    const uint64_t b = Timer::now_latched();
    const uint64_t c = Timer::now();
    print(serial, "  now() ", static_cast<uint32_t>(a), " latched ", static_cast<uint32_t>(b),
          " now() ", static_cast<uint32_t>(c), " us; high half ", static_cast<uint32_t>(a >> 32),
          crlf);
    bench.verdict("the raw-pair read and the latched read agree within 50 us",
                  b >= a && b - a <= 50u && c >= b && c - b <= 50u);
    bool monotonic = true;
    uint64_t last = Timer::now();
    for (uint16_t k = 0; k < 2000; ++k) {
        const uint64_t n = Timer::now();
        if (n < last) monotonic = false;
        last = n;
    }
    bench.verdict("2000 raw-pair reads never go backwards", monotonic);

    // An alarm two milliseconds ahead: the handler stamps its entry.
    alarm_fires = 0;
    Timer::clear(0);
    Timer::interrupt(0, true);
    Nvic::enable(Timer::irq(0));
    const uint32_t target = Ruler::now() + 2000u;
    Timer::alarm(0, target);
    const bool was_armed = Timer::armed(0);
    const bool fired = brio::wait_until<Ruler>([] { return alarm_fires != 0u; }, 10'000u);
    const uint32_t latency = alarm_entry_us - target;
    print(serial, "  alarm 0 at +2000 us: fired ", alarm_fires, " time(s), handler entry ",
          latency, " us after the target", crlf);
    bench.verdict("writing ALARM0 arms it", was_armed);
    bench.verdict("it fires once, and the handler enters within 20 us of the match",
                  fired && alarm_fires == 1u && latency <= 20u);
    bench.verdict("ARMED clears when it fires", !Timer::armed(0));
    bench.verdict("the handler's write-1 cleared the raised flag", !Timer::raised(0));

    // A disarmed alarm does not fire.
    Timer::alarm_in(0, 2000u);
    Timer::disarm(0);
    brio::spin_us<Ruler>(4000);
    bench.verdict("an alarm disarmed before its time never fires", alarm_fires == 1u);

    // INTF forces the line without the counter's say.
    Nvic::disable(Timer::irq(0));
    Timer::force(0, true);
    const bool forced = Timer::pending(0);
    Timer::force(0, false);
    bench.verdict("INTF forces the masked status and clearing it takes it back",
                  forced && !Timer::pending(0));
    Timer::interrupt(0, false);
    Nvic::clear_pending(Timer::irq(0));
}

// =============================================================================
// w - the idle path against an interrupt's edge, placed to the cycle
// =============================================================================
// THE RESCUE: alarm 1 of the system timer, armed 50 ms after a try
// begins. A try that takes it is a wake idle() lost for good.
constexpr uint8_t rescue_alarm = 1;
constexpr uint32_t rescue_us = 50'000u;
volatile uint32_t rescue_fires = 0;

// What the SysTick handler read of the counter on entry (the glue).
volatile uint32_t tick_entry_val = 0;

// The line's edge: slice 0's wrap. Its handler stamps the counter.
using EdgeSlice = PwmSlice<0>;
volatile uint32_t line_hits = 0;
volatile uint32_t line_entry = 0;

constexpr uint32_t tick_period = SysClock::hz / Ticker::ticks_per_second;

/// A sweep's sync: wait for the edge source's count to move on, at most
/// 5 ms - both sources are periodic within a millisecond (the tick, a PWM
/// wrap of 65536 cycles). False when it did not move: the try is then
/// counted as a lost wake. Not inside the timed part of a try - the edge
/// is placed by an absolute write after it - so the poll's turn (one count
/// read, one ruler read) moves no figure.
template <typename F>
[[gnu::always_inline]] inline bool count_moves(F count) {
    const uint32_t s = count();
    return brio::wait_until<Ruler>([&] { return count() != s; }, 5'000u);
}

/// The kernel's own interrupt: SysTick, its edge placed by a reload. A
/// write to VAL clears the counter and the next cycle reloads it from
/// LOAD (ARMv6-M B3.3), so LOAD = d, VAL written, LOAD back to the
/// period puts the 1-to-0 transition that pends the exception d cycles
/// after the reload - and the period after it is a whole one again.
struct TickEdge {
    static constexpr const char* name = "the tick (SysTick, a core exception)";
    static constexpr uint32_t first_d = 8;   // the LOAD restore lands before the reload
    static constexpr uint32_t period_us = 1000;
    static void begin() {}
    static void end() {}
    /// Just after a tick: a whole period before the next natural edge.
    static bool sync() { return count_moves(count); }
    static uint32_t count() { return Ticker::ticks(); }
    [[gnu::always_inline]] static void place(uint32_t d) {
        SysTick->LOAD = d;
        SysTick->VAL = 0;
        SysTick->LOAD = tick_period - 1u;
    }
    static uint32_t since_edge() { return tick_period - 1u - SysTick->VAL; }
    static uint32_t entry() { return tick_period - 1u - tick_entry_val; }
};

/// A peripheral line through the NVIC: PWM slice 0 counting clk_sys
/// undivided to TOP 65535 (4.5.2), its wrap the edge. CTR is writable
/// while the slice runs, so CTR = TOP - d puts the wrap d + 1 counts
/// out; after it the counter reads the cycles since the wrap. The
/// ticker is paused across the pass, so the wrap and the rescue are the
/// only interrupts.
struct LineEdge {
    static constexpr const char* name = "a peripheral line (PWM wrap, through the NVIC)";
    static constexpr uint32_t first_d = 2;
    static constexpr uint32_t period_us = 65536u / (SysClock::hz / 1'000'000u);
    static void begin() {
        (void)Pwm::reset();
        (void)EdgeSlice::configure(PwmSliceConfig{});
        Pwm::clear_pending(EdgeSlice::bit);
        Pwm::interrupts(EdgeSlice::bit, true);
        Nvic::clear_pending(Pwm::irq());
        Nvic::enable(Pwm::irq());
        EdgeSlice::enable(true);
        Ticker::pause();
    }
    static void end() {
        Ticker::resume();
        EdgeSlice::enable(false);
        Pwm::interrupts(EdgeSlice::bit, false);
        Nvic::disable(Pwm::irq());
        Pwm::clear_pending(EdgeSlice::bit);
        Nvic::clear_pending(Pwm::irq());
    }
    static bool sync() { return count_moves(count); }
    static uint32_t count() { return line_hits; }
    [[gnu::always_inline]] static void place(uint32_t d) { EdgeSlice::ctr() = 0xFFFFu - d; }
    static uint32_t since_edge() { return EdgeSlice::ctr(); }
    static uint32_t entry() { return line_entry; }
};

struct TryResult {
    uint32_t took_us;
    uint32_t to_loop;    ///< cycles from the edge to the caller's loop, past the last edge
    uint32_t entry;      ///< cycles from the edge to the handler's first statement
    bool rescued;
};

/// One try: the edge placed d cycles out, then the kernel's own shape - a
/// masked check, idle(), until `edges` edges were served - timed on the
/// system timer, with the rescue armed.
template <typename Edge>
TryResult walk_try(uint32_t d, uint32_t edges) {
    TryResult r{};
    if (!Edge::sync()) {
        r.rescued = true;   // no edge to sync on: the source is silent
        return r;
    }
    P::CriticalSection cs;
    const uint32_t r0 = rescue_fires;
    Timer::alarm_in(rescue_alarm, rescue_us);
    // The edge first, then THE LEAD - a fixed run of bus reads - and the
    // try's own reads, so the earliest positions pend before the loop's
    // first masked check even through a line's own lag from its edge to
    // the core (no handler can move the count meanwhile: the mask is up).
    Edge::place(d);
    for (uint8_t k = 0; k < 12u; ++k) {
        (void)Ruler::now();
    }
    const uint32_t n0 = Edge::count();
    const uint32_t u0 = Ruler::now();
    for (;;) {
        P::CriticalSection turn;   // the kernel's own shape
        if (Edge::count() - n0 >= edges) {
            break;
        }
        P::idle();
    }
    r.to_loop = Edge::since_edge();
    r.entry = Edge::entry();
    r.took_us = Ruler::now() - u0;
    Timer::disarm(rescue_alarm);
    Timer::clear(rescue_alarm);
    Nvic::clear_pending(Timer::irq(rescue_alarm));
    r.rescued = rescue_fires != r0;
    return r;
}

constexpr uint32_t walk_positions = 400;
uint16_t walk_to_loop[walk_positions];

using SleepSite = Rp2040SleepSite<SysClock>;

/// What one sweep found: one rung, one or two edges.
struct Sweep {
    uint32_t lost;
    uint32_t late;
    uint32_t first_bad;
    uint32_t slowest_us;
    uint32_t crossed;        ///< the first D the edge finds the core asleep (one edge)
    uint32_t asleep_entry;   ///< cycles from such an edge to the handler
    uint32_t asleep_loop;    ///< and to the caller's loop
    uint32_t earliest_loop;  ///< the first position's, to the caller's loop
};

/// The standby rung's third form: the SLEEP state with a PRUNED gate set -
/// the core's (the fabric, the memories, SIO, the timer and its watchdog
/// tick: the rescue's clocks), the PWM's (the line edge's source) and the
/// console's UART - every other block unclocked while the core sleeps.
constexpr SleepClocks pruned_gates = sleep_clocks_core | sleep_clocks_pwm | sleep_clocks_uart0;
constexpr uint8_t walk_rungs = 3;
const char* const rung_names[walk_rungs] = {"light  ", "standby", "pruned "};

/// Every position, one edge and two, in the rungs the idle path has
/// without a hook (light: SLEEPDEEP clear; standby: set, through the sleep
/// site, every gate open; and standby with the gates pruned to the set
/// above). Swept with the console silent, printed after.
template <typename Edge>
void walk_edge() {
    Sweep sweeps[walk_rungs][2]{};
    Edge::begin();
    for (uint8_t rung = 0; rung < walk_rungs; ++rung) {
        Clocks::sleep_enables(rung == 2u ? pruned_gates : sleep_clocks_all);
        (void)SleepSite::arm(rung == 0u ? SleepDepth::light : SleepDepth::standby);
        for (uint32_t edges = 1; edges <= 2u; ++edges) {
            Sweep& s = sweeps[rung][edges - 1u];
            // One try discarded first: the code runs from flash, and the
            // first pass through it is the XIP cache's fill, not the idle
            // path's.
            (void)walk_try<Edge>(Edge::first_d + walk_positions - 1u, edges);
            for (uint32_t i = 0; i < walk_positions; ++i) {
                const uint32_t d = Edge::first_d + i;
                const TryResult r = walk_try<Edge>(d, edges);
                if (r.took_us > s.slowest_us) {
                    s.slowest_us = r.took_us;
                }
                // A wake lost for good waits for the rescue; one lost until
                // the edge AFTER (a handler run past its own edge's wake)
                // ends a whole period late. The bound sits half a period
                // past the edge awaited.
                const bool is_late = !r.rescued &&
                                     r.took_us > (edges - 1u) * Edge::period_us + Edge::period_us / 2u;
                if (r.rescued || is_late) {
                    if (s.lost + s.late == 0u) {
                        s.first_bad = d;
                    }
                    if (r.rescued) {
                        ++s.lost;
                    } else {
                        ++s.late;
                    }
                }
                if (edges == 1u) {
                    walk_to_loop[i] = static_cast<uint16_t>(r.to_loop > 0xFFFFu ? 0xFFFFu : r.to_loop);
                    s.asleep_entry = r.entry;
                }
            }
            if (edges == 1u) {
                // The plateau: an edge that finds the core asleep costs the
                // same at every later position, and one that finds it awake
                // costs a cycle more per cycle earlier - so the first D of
                // three in a row on the plateau is where the edge crossed
                // the sleep entry. (A lone try off the plateau further on
                // is an XIP cache refill: the code runs from flash.)
                const uint16_t plateau = walk_to_loop[walk_positions - 1u];
                const auto on_plateau = [plateau](uint32_t k) {
                    const uint16_t v = walk_to_loop[k];
                    return v + 1u >= plateau && v <= plateau + 1u;
                };
                uint32_t crossed = 0;
                while (crossed + 2u < walk_positions &&
                       !(on_plateau(crossed) && on_plateau(crossed + 1u) && on_plateau(crossed + 2u))) {
                    ++crossed;
                }
                s.crossed = Edge::first_d + crossed;
                s.asleep_loop = plateau;
                s.earliest_loop = walk_to_loop[0];
            }
        }
    }
    SleepSite::disarm();
    Clocks::sleep_enables(sleep_clocks_all);
    Edge::end();

    print(serial, "  ", Edge::name, ", D = ", Edge::first_d, "..", Edge::first_d + walk_positions - 1u,
          " cycles after the placement:", crlf);
    bool clean = true;
    for (uint8_t rung = 0; rung < walk_rungs; ++rung) {
        for (uint32_t edges = 1; edges <= 2u; ++edges) {
            const Sweep& s = sweeps[rung][edges - 1u];
            print(serial, "    ", rung_names[rung], " waiting for ", edges,
                  edges == 1u ? " edge:  " : " edges: ", s.lost, " lost, ", s.late, " late");
            if (s.lost + s.late != 0u) {
                print(serial, " (first at D=", s.first_bad, ")");
            }
            print(serial, ", the slowest try ", s.slowest_us, " us", crlf);
            if (edges == 1u) {
                print(serial, "      an edge that finds the core asleep (D >= ", s.crossed, "): ",
                      s.asleep_entry, " cycles to the handler, ", s.asleep_loop, " to the caller's loop; the "
                      "earliest edge (D=", Edge::first_d, ") ", s.earliest_loop, " to the loop, ",
                      s.earliest_loop - s.asleep_loop, " before the sleep took it", crlf);
            }
            clean = clean && s.lost == 0u && s.late == 0u;
        }
        // The next rung is printed and not timed; tw_edge() drains, and
        // acts on the answer, before every sweep.
        (void)brio::console_drain<Ruler, Serial>();
    }
    bench.verdict("no edge position loses the wake or defers it a period, one edge or two, light, "
                  "standby, or standby with the sleep gates pruned to the core's, the PWM's and the console's",
                  clean);
}

void tw_edge() {
    if (!console_drain()) {
        return;
    }
    rescue_fires = 0;
    Timer::clear(rescue_alarm);
    Timer::interrupt(rescue_alarm, true);
    Nvic::clear_pending(Timer::irq(rescue_alarm));
    Nvic::enable(Timer::irq(rescue_alarm));

    walk_edge<TickEdge>();
    if (console_drain()) {
        walk_edge<LineEdge>();
    }

    Timer::interrupt(rescue_alarm, false);
    Nvic::disable(Timer::irq(rescue_alarm));
    print(serial, "  the rescue fired ", rescue_fires, " time(s) in all", crlf);
}

// =============================================================================
// k - the kernel's turn: how many per interrupt, and what one costs
// =============================================================================
// A pack shaped like a small program's: three AOs, two of them with a
// periodic time event (500 ms and 1000 ms, so none fires in the 100 ms
// this letter idles), none of them ever posted to.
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

// The line a quiet turn's idle() finds pending: a spare one (table 2.3.2's
// 26, wired to nothing), raised in software.
constexpr IRQn_Type spare_line = SPARE_IRQ_0_IRQn;
volatile uint32_t spare_hits = 0;

/// SysTick's counter: clk_sys cycles, counting DOWN within one period.
uint32_t systick_now() { return SysTick->VAL; }

void tk_turns() {
    if (!console_drain()) {
        return;
    }
    spare_hits = 0;
    QuietKernel::init_all();

    // Turns over 100 quiet ticks: the tick is the only interrupt.
    constexpr uint32_t window = 100;
    const uint32_t t = Ticker::ticks();
    uint32_t turns = 0;
    while (Ticker::ticks() - t < window) {
        kernel_turn();
        ++turns;
    }

    // What a turn costs, read on SysTick's counter between two reads that
    // fall inside one period (a pair the reload splits is discarded):
    // idle() with a line already pending - the WFI falls through, the
    // unmask takes the line's handler - and a quiet turn whose idle() does
    // the same. The difference is the loop's own: the time events'
    // process(), the empty step(), the masked check.
    Nvic::clear_pending(spare_line);
    Nvic::enable(spare_line);
    uint32_t idle_cycles = 0xFFFF'FFFFu;
    uint32_t turn_cycles = 0xFFFF'FFFFu;
    for (int i = 0; i < 16; ++i) {
        TickEdge::sync();
        uint32_t c0 = 0;
        uint32_t c1 = 0;
        {
            P::CriticalSection cs;
            Nvic::set_pending(spare_line);
            c0 = systick_now();
            P::idle();
            c1 = systick_now();
        }
        if (c0 > c1 && c0 - c1 < idle_cycles) {
            idle_cycles = c0 - c1;
        }
        {
            // The whole turn entered masked, as the loop enters
            // idle_if_empty(): the line stays pending until the idle()'s
            // own unmask, and every guard on the way nests.
            P::CriticalSection cs;
            Nvic::set_pending(spare_line);
            c0 = systick_now();
            kernel_turn();
            c1 = systick_now();
        }
        if (c0 > c1 && c0 - c1 < turn_cycles) {
            turn_cycles = c0 - c1;
        }
    }
    Nvic::disable(spare_line);
    TimeEvents<P>::clear_all();

    print(serial, "  ", window, " quiet ticks: ", turns, " kernel turns", crlf);
    print(serial, "  idle() with a line pending: ", idle_cycles, " cycles; a quiet turn whose idle() "
          "finds one: ", turn_cycles, " (the loop's own ", turn_cycles - idle_cycles,
          "); two counter reads in each", crlf);
    bench.verdict("the kernel loop turns once per interrupt: 100 ticks, 100 turns (one more or "
                  "one fewer at the window's ends)",
                  turns + 1u >= window && turns <= window + 1u);
    bench.verdict("the spare line ran once per pend", spare_hits == 32u);
}

// =============================================================================
// i - five real resets (by name only)
// =============================================================================
/// Bank a leg: what the next boot resumes it with. The letter record that
/// declare() marks lives in the SRAM every leg's reset keeps (each leg's
/// verdict on the .noinit word says so).
void bank(uint8_t leg, uint8_t code = 0, uint8_t context = 0) {
    noinit_canary = canary_value;
    token_set(leg, code, context);
}

/// Let a leg's line leave before its reset. The answer is dropped: the
/// tally is banked already, nothing is timed, and a verdict printed here
/// would not cross the reset.
void drain_before_reset() { (void)brio::console_drain<Ruler, Serial>(); }

/// Declare the leg's reset (TestBench::deliberate_leg()) and drain the
/// console so that the line leaves before the reset: the last act before
/// the reset is triggered, so that nothing the leg does before it is
/// covered by the declaration and a hang there is reported as one. The
/// next boot resumes the leg only after this declaration
/// (TestBench::resumes()); a flash ends it (cmake/end_legs.tcl).
void declare() {
    bench.deliberate_leg("the leg's reset");
    drain_before_reset();
}

/// A leg whose reset did not come: after 3 s, the watchdog stopped, the
/// token cleared (no later boot resumes this run), a failed verdict and
/// the letter closed - the console back at its prompt, never a hang.
void await_reset(const char* what) {
    drain_before_reset();
    brio::spin_us<Ruler>(3'000'000u);
    Watchdog::stop();
    token_clear();
    print(serial, "  ...3 s and still running ", what, crlf);
    bench.verdict("the leg's reset came within 3 s", false);
    bench.end_letter();
}

[[noreturn]] void leg_software() {
    bank(1);
    print(serial, "  leg 1: Reset::core() - SYSRESETREQ, this core alone ...", crlf);
    declare();
    Reset::core();
}
[[noreturn]] void leg_force() {
    bank(2);
    print(serial, "  leg 2: Reset::software() - the chip through the watchdog's trigger ...", crlf);
    declare();
    Watchdog::force_reset();
}
void leg_timeout() {
    bank(3);
    print(serial, "  leg 3: the watchdog started at 100 ms and never kicked ...", crlf);
    declare();
    Watchdog::start(100'000u);
    await_reset("(the watchdog did not fire)");
}
[[noreturn]] void leg_panic() {
    bank(4, static_cast<uint8_t>(PanicCode::queue_overflow), 0x33);
    print(serial, "  leg 4: panic<P, ResetReporter>(queue_overflow, 0x33) ...", crlf);
    declare();
    panic<P, ResetReporter>(PanicCode::queue_overflow, 0x33);
}
void leg_fault() {
    bank(5, static_cast<uint8_t>(PanicCode::kernel_fault), 0x77);
    print(serial, "  leg 5: UDF, HardFault, fault_reset() ...", crlf);
    declare();
    __asm__ volatile("udf #0");
    await_reset("(the undefined instruction did not fault)");
}

void ti_resets() {
    report_boot();
    bench.verdict("no breadcrumb is pending on a clean start", !boot_record);
    leg_software();
}

/// Everything after a reset: called from main() instead of the banner,
/// it either starts the next leg (a leg whose reset never comes closes
/// the letter itself and returns) or closes the letter.
void ti_resume() {
    const uint8_t leg = token_leg();
    const uint32_t tally = Scratch<1>::read();
    const uint32_t expect = Scratch<2>::read();
    const uint32_t before = Scratch<3>::read();
    constexpr uint32_t chip_level = ResetCause::power_on | ResetCause::run_pin | ResetCause::rescue;
    bench.resume_letter('i', static_cast<uint16_t>(tally >> 16), static_cast<uint16_t>(tally & 0xFFFFu));
    print(serial, crlf, "i (continued after reset ", leg, " of 5)", crlf);
    report_boot();
    // main() calls this only when the token's magic is there, so what can
    // fail is the leg it names: one of the five, or a garbled word.
    bench.verdict("the scratch token survived the reset and names one of the five legs",
                  leg >= 1u && leg <= 5u);

    // THE CAUSES ARE A HISTORY, NOT A CAUSE: CHIP_RESET's HAD_* bits
    // stand since the last chip-level event and WATCHDOG.REASON holds
    // the LAST watchdog event, and a software reset neither sets nor
    // clears any of them - so every leg compares the word with the one
    // it banked, and only the watchdog legs expect a change.
    if (leg == 1) {
        bench.verdict("a core reset leaves the causes word EXACTLY as it was: SYSRESETREQ "
                      "sets no flag and clears none",
                      boot_causes == before);
        // That the .noinit word survived is no verdict here: this boot
        // resumed on the letter record, which lives in the same SRAM, so
        // the check could not fail. The judge's rule on a leg no boot
        // resumed - the run fails - is that check.
        leg_force();
    }
    if (leg == 2) {
        bench.verdict("Watchdog::force_reset() names itself: REASON.FORCE",
                      (boot_causes & ResetCause::watchdog_force) != 0u);
        bench.verdict("REASON holds the LAST watchdog event: TIMER, if it stood, is gone",
                      (boot_causes & ResetCause::watchdog_timer) == 0u);
        bench.verdict("the chip-level flags stand as they were (HAD_POR is the "
                      "power-on's, for the life of the supply)",
                      (boot_causes & chip_level) == (before & chip_level));
        // That the .noinit word survived is no verdict here: this boot
        // resumed on the letter record, which lives in the same SRAM, so
        // the check could not fail. The judge's rule on a leg no boot
        // resumed - the run fails - is that check.
        leg_timeout();
    }
    if (leg == 3) {
        bench.verdict("a watchdog time-out names itself: REASON.TIMER, FORCE gone",
                      (boot_causes & ResetCause::watchdog_timer) != 0u &&
                          (boot_causes & ResetCause::watchdog_force) == 0u);
        // That the .noinit word survived is no verdict here: this boot
        // resumed on the letter record, which lives in the same SRAM, so
        // the check could not fail. The judge's rule on a leg no boot
        // resumed - the run fails - is that check.
        leg_panic();
    }
    if (leg == 4) {
        bench.verdict("the breadcrumb of a panic through ResetReporter is read at the "
                      "next boot with its code and context",
                      boot_record && boot_record->code == (expect >> 8) &&
                          boot_record->context == (expect & 0xFFu));
        bench.verdict("its reset was the chip's reboot (Reset::software() = the watchdog's "
                      "trigger): REASON.FORCE, the chip-level flags as before",
                      (boot_causes & ResetCause::watchdog_force) != 0u &&
                          (boot_causes & chip_level) == (before & chip_level));
        leg_fault();
    }
    if (leg == 5) {
        bench.verdict("a HardFault through fault_reset() leaves a kernel_fault breadcrumb "
                      "with the context it was given",
                      boot_record && boot_record->code == (expect >> 8) &&
                          boot_record->context == (expect & 0xFFu));
        bench.verdict("and its reset was the chip's reboot too: REASON.FORCE",
                      (boot_causes & ResetCause::watchdog_force) != 0u &&
                          (boot_causes & chip_level) == (before & chip_level));
        token_clear();
        boot_record.reset();  // consumed: a second 'i' in this boot starts clean
        print(serial, "  all five legs done", crlf);
        bench.end_letter();
    }
    if (leg == 0u || leg > 5u) {
        token_clear();   // a garbled token: the run ends here, its verdict failed above
        bench.end_letter();
    }
}

void banner() {
    print(serial, crlf, "test_rp2040_platform - the RP2040 platform, timer, watchdog and "
          "reset (datasheet 2.3, 2.14, 4.6, 4.7), clk=", SysClock::hz, " Hz", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void isr_uart0() { (void)Serial::isr(); }
extern "C" void isr_systick() {
    tick_entry_val = SysTick->VAL;   // letter w: where the period stood on entry
    brio::Ticker::tick();
}
extern "C" void isr_timer_0() {
    alarm_entry_us = brio::Timer::now_low();
    brio::Timer::clear(0);
    alarm_fires = alarm_fires + 1;
}
/// Letter w's rescue.
extern "C" void isr_timer_1() {
    brio::Timer::clear(rescue_alarm);
    rescue_fires = rescue_fires + 1u;
}
/// Letter w's line: the counter first, which is the cycles since the wrap.
extern "C" void isr_pwm_wrap() {
    line_entry = EdgeSlice::ctr();
    brio::Pwm::clear_pending(EdgeSlice::bit);
    line_hits = line_hits + 1u;
}
/// Letter k's pending line (a software pend clears itself on entry).
extern "C" void isr_spare_0() { spare_hits = spare_hits + 1u; }
extern "C" void isr_hardfault() { brio::fault_reset<P>(0x77); }

namespace {

/// t: the runtime's seven functions (rt/rt.cpp) over every alignment,
/// length and overlap - rt/selftest.hpp's cases, the ones the host suite
/// runs, against the symbols this image really links.
void tt_runtime() {
    brio::rt_selftest_all(brio::rt_linked_functions(),
                          [](const char* name, const brio::RtSelftestResult& r) {
        print(serial, "  ", r.cases, " cases", crlf);
        if (r.failures != 0u) {
            print(serial, "  ", r.failures, " failed, the first: ", r.first_what, " ",
                  r.first_a, " ", r.first_b, crlf);
        }
        bench.verdict(name, r.failures == 0u);
    });
}

}  // namespace

int main() {
    boot_causes = brio::Reset::causes();
    boot_record = brio::take_panic_record<P>();
    boot_canary_alive = noinit_canary == canary_value;
    noinit_canary = 0;

    const bool clock_ok = SysClock::init();
    const bool timer_ok = brio::Timer::init(clock);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the boot story", ta_boot);
    bench.letter('b', "the critical section and the idle hook", tb_critical);
    bench.letter('c', "the SysTick timebase against the ruler", tc_ticker);
    bench.letter('d', "delay_us on the SysTick counter", td_delay);
    bench.letter('e', "the reset controller", te_resets);
    bench.letter('f', "the atomic register aliases", tf_aliases);
    bench.letter('g', "the panic breadcrumb, no reset", tg_breadcrumb);
    bench.letter('h', "WFI idle over 200 ticks", th_idle);
    bench.letter('j', "the system timer and an alarm", tj_timer);
    bench.letter('w', "the idle path against an interrupt's edge, placed to the cycle", tw_edge);
    bench.letter('k', "the kernel's turn: how many per interrupt, what one costs", tk_turns);
    bench.letter('i', "FIVE REAL RESETS (reboots the board)", ti_resets, false);
    bench.letter('t', "the runtime's seven functions at every alignment (rt/rt.cpp)", tt_runtime);

    // Letter i resumes only after the reset its leg declared, on the
    // letter record alone (a flash ends a declared leg, cmake/
    // end_legs.tcl); a token found after a hang and any other reset is
    // dropped, and the first letter run reports the hang. The record lives
    // in the .noinit SRAM, so a resumed half's verdict on that SRAM could
    // not fail and is not given: the judge's rule on a leg no boot resumed
    // - the run fails - is that check.
    if (token_leg() != 0u && !bench.resumes('i')) {
        token_clear();
    }
    if (serial_ok && token_leg() != 0u) {
        ti_resume();
        bench.prompt();
    } else if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL125" : "FAILED",
                    " timer=", timer_ok ? "1us" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
