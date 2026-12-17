// test_stm32_platform - the reference bench suite for the STM32G0's
// PLATFORM: the running half (the PRIMASK critical section, the idle
// hook, the SysTick timebase) and the failing half - stm32g0/reset.hpp
// (the RCC's reset flags, the independent watchdog, the system window
// watchdog, the panic breadcrumb across a real reset) and
// stm32g0/delay.hpp (the microsecond busy-wait).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The console is the Nucleo's own ST-LINK virtual COM
// port (USART2, PA2/PA3, AF1) and every clock this suite measures is
// inside the chip.
//
// What is exercised, letter by letter:
//   a  the boot story: the reset flags read as the ACCUMULATING history
//      they are, PINRSTF seen for what it is (a catch-all), and the two
//      watchdogs' power-on state
//   b  the critical section: PRIMASK saved and restored, nesting, and
//      the idle hook returning on the tick
//   c  the SysTick timebase: ticks/millis/secs/now coherence, and the
//      VAL-delta accumulation that delay.hpp is built on checked
//      against the interrupt count
//   d  delay_us: at least, never early, the cap, the no-Ticker refusal
//   e  the IWDG WITHOUT EVER STARTING IT - the keyed registers, the
//      three update bits crossing into the LSI domain, and LSI weighed
//      by the time those updates take
//   f  the WWDG WITHOUT EVER ACTIVATING IT - the free-running counter,
//      EWIF at 0x40 and the early-wakeup interrupt, all with WDGA clear
//   w  THE IDLE HOOK AGAINST AN INTERRUPT'S EDGE, PLACED TO THE CYCLE:
//      SysTick's next edge put D cycles after a write, D = 1..400 (LOAD
//      set to D around the VAL write that reloads it, then back), then
//      the kernel's own shape - a masked check, idle(), until one tick
//      (and, a second pass, two) - so the edge walks across every
//      instruction of the idle path and of the loop around it, the WFI's
//      entry included; a third pass places the edge of an NVIC LINE
//      (TIM14's compare on HCLK) the same way with the tick's interrupt
//      held off. TIM2 at 1 MHz is the clock of each try and its RESCUE:
//      a try that takes its 50 ms period is a wake idle() lost for good,
//      one that ends a whole tick late a wake lost until the next tick.
//      The placements shorten the ticks they land in, so kernel time
//      runs fast during the letter. Prints the cycles from an edge that
//      finds the core asleep to the handler and to the caller's loop
//      (the tick handler stamps VAL at its first and last statements),
//      and what an idle() costs when a pending line returns it at once.
//   k  THE KERNEL'S TURN: a Tenuto pack of three quiet AOs, two with a
//      periodic time event, turned as Tenuto::run() turns it over 100
//      ticks with the tick the only interrupt - one turn per tick - and
//      what one quiet turn costs when a pending line makes its idle()
//      return at once, against that idle() alone.
//
//   n  the NVIC's priorities: the field's four levels and the refusal of
//      a fifth, two software-pended lines served by level and then by
//      number, and a more urgent line pended inside a handler preempting
//      it where one at the same level waits
//
//   i  (by name only) SIX REAL RESETS. This letter reboots the board
//      once per leg and resumes from a .noinit token, so it is NOT in
//      `z`: `z` has to be one console session a tool can judge from a
//      single capture. Run it with
//          brio run <board> i --app test_stm32_platform
//                  --expect="->" --timeout 120
//      Legs: a software reset, an IWDG time-out (which measures the
//      real one and with it LSI), a WWDG window violation, a panic
//      through ResetReporter, a deliberate HardFault through
//      hard_fault_reset(), and a WWDG time-out.
//   j  (by name only) SIX MORE REAL RESETS, in the same .noinit token
//      and run the same way (`brio run <board> j --app
//      test_stm32_platform --expect="->" --timeout 40`): arm() with a
//      short reload on a stopped watchdog, timed (the reload must count
//      from arm()'s own reload, not from the start); Iwdg::force_reset()
//      on a watchdog running at /256 and on a stopped one, each timed;
//      the IWDG's LIVE WINDOW - legal refreshes, a re-timing of the
//      running watchdog by configure(), a refresh above the window;
//      Wwdg::force_reset() timed; and the WWDG's early warning as a
//      RECOVERY, refreshing it five times before the sixth is let go.
//   l  (by name only) THREE MORE RESETS: a clock source that never comes,
//      waited for under a running watchdog - the LSE in bypass with nothing
//      driving OSC32_IN, RtcDomain::lse_wait_ready() at its default bound -
//      under the IWDG without a window (served through the wait, the reset
//      after it), under a windowed WWDG (not refreshed, the wait ended at
//      half the counter's way to 0x40, the program's own refresh after it)
//      and under a windowed IWDG (the wait answering at once):
//          brio run <board> l --app test_stm32_platform --expect="->" --timeout 60
//   t  the runtime's seven functions (rt/rt.cpp) over every alignment,
//      length and overlap: rt/selftest.hpp's cases, the host suite's own,
//      against the symbols this image links - in `z`
//
// NOTHING IN THIS SUITE FEEDS A WATCHDOG, and that is a measurement
// rather than an oversight. Starting either watchdog is one-way in
// software (RM0444 28.3.1, 29.3.2), so no letter of `z` starts one at
// all - the whole of chapter 29's timing is reachable with WDGA clear,
// and chapter 28's keyed registers with the start key never written.
// Letters i and j do start both, on legs that are about to be reset by
// them, and i's second leg is where "the IWDG cannot be stopped EXCEPT UPON A
// RESET" is proven literal: the boot after an IWDG reset sits for a
// second and a half with nobody refreshing anything and lives.
//
// build: boards = g0b1re,g071rb,g031k8,g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "stm32g0/clock.hpp"
#include "stm32g0/delay.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/reset.hpp"
#include "stm32g0/rtc.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/tim.hpp"
#include "stm32g0/usart.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "rt/selftest.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;

// ---------------------------------------------------------------------------
// The token letter i lives in
//
// INLINE, and in .noinit, for the two reasons the other two strata's
// suites give: the section must survive the crt (the linker script
// marks .noinit NOLOAD and startup neither loads nor zeroes it), and
// gcc gives an inline variable with a section attribute a COMDAT group
// where a plain one gets none - the platform's own panic_record_ is a
// static inline member, so this must be inline too or the link fails
// with a section type conflict.
//
// Its magic word is not decoration: RM0444 promises nothing about SRAM
// across a reset, so every read of this object is guarded.
//
// VOLATILE, because its reader is the next boot, which the compiler does
// not see: a leg's last stores lie on a path that never returns, or are
// overwritten before anything this boot reads them, and gcc may delete
// such stores to a plain object as dead. A volatile object makes every
// store happen, in program order (kernel/platform.hpp, panic_record()).
// ---------------------------------------------------------------------------
inline constexpr uint16_t token_magic = 0x5A12;
inline constexpr uint16_t token_canary = 0xC3A5;

struct Token {
    uint16_t magic;
    uint16_t canary;
    uint8_t leg;        ///< which reset we are waiting for (0 = none pending)
    uint8_t code;       ///< the PanicCode written before the reset
    uint8_t context;    ///< its context byte
    uint16_t pass;      ///< letter i's tally so far
    uint16_t fail;
    uint32_t flags_before;   ///< the flags standing when the leg started
    uint32_t elapsed_ms;     ///< the IWDG leg's own stopwatch
    uint8_t ewi_seen;        ///< leg 6: did the early warning fire?
    uint8_t ewi_counter;     ///< and what the counter read inside its handler
    uint8_t armed_ok;        ///< legs 2 and 7..8, 10: what Iwdg::arm() answered
    uint8_t returned;        ///< legs 7..10: the call under test came back
    uint8_t fell_back;       ///< legs 8..9: no reset came, Reset::software() did
    uint8_t retimed_ok;      ///< leg 10: what configure() answered on a running watchdog
    uint8_t refreshes;       ///< leg 10: legal refreshes made; leg 12: the handler's
    uint8_t lsi_ready;       ///< leg 7: LSIRDY at the call
    uint32_t returned_cycles;  ///< legs 7..10: from the call to its return
    uint32_t elapsed_cycles;   ///< legs 7..11: from the call to the reset
    uint8_t quiet;             ///< leg 2's sit-still: 1 while it runs, 2 once it survived
    uint8_t wait_done;         ///< letter l: the LSE's wait returned before the reset
    uint8_t wait_answer;       ///< letter l: what it answered (1 = ready)
    uint8_t stage_ok;          ///< letter l: the watchdog armed and the LSE bypassed
    uint8_t wwdg_t0;           ///< leg 21: the counter as the wait was entered
    uint8_t wwdg_t_after;      ///< leg 21: the counter as the wait returned
    uint8_t wwdg_served;       ///< leg 21: the program's own refresh, inside its window, taken
    uint32_t wait_us;          ///< letter l: the wait's length on the ruler
};
[[gnu::section(".noinit")]] inline volatile Token token;


namespace {

using namespace brio;

// The console pads: USART2_TX on PA2, USART2_RX on PA3, both AF1
// (DS13560 table 13), which is the ST-LINK's virtual COM port.
constexpr UartPins console_pins{
    .tx = {'A', 2, PinFunction::af1},
    .rx = {'A', 3, PinFunction::af1},
};
using Serial = Uart<2, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

// What this boot was told, sampled once in main() before anything can
// disturb it.
uint32_t boot_flags = 0;
std::optional<PanicRecord> boot_record;
bool boot_lsi_forced = false;   ///< LSIRDY standing with LSION clear


/// Set by the WWDG handler; read by letter f.
volatile uint32_t ewi_cycles = 0;
volatile uint16_t ewi_count = 0;

// ---------------------------------------------------------------------------
// The ruler: a cycle-resolution stopwatch, the kernel ticker's own cycles() -
// the tick count and the counter's position composed right across the
// reload (util/cycle_count.hpp). Interrupts must be enabled while it is
// polled.
// ---------------------------------------------------------------------------
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000UL;
uint32_t cycles_to_us(uint32_t cycles) { return cycles / cycles_per_us; }

/// Wait for the console to be physically empty. Called before anything
/// that reboots the board: a ring that still holds bytes loses them, and
/// a suite that loses its own last line is unreadable.
/// A wedged console (false after 200 ms) loses only the line before the
/// reset or the measurement, so the answer is dropped.
void console_drain() {
    (void)brio::console_drain<Ruler, Serial>();
}

void print_flags(uint32_t f) {
    print(serial, hex(f));
    if (f & ResetFlag::low_power) print(serial, " LPWR");
    if (f & ResetFlag::window_watchdog) print(serial, " WWDG");
    if (f & ResetFlag::independent_watchdog) print(serial, " IWDG");
    if (f & ResetFlag::software) print(serial, " SFT");
    if (f & ResetFlag::power) print(serial, " PWR");
    if (f & ResetFlag::pin) print(serial, " PIN");
    if (f & ResetFlag::option_loader) print(serial, " OBL");
    if ((f & ResetFlag::all) == 0u) print(serial, " (none)");
}

void report_boot() {
    print(serial, "  boot: RCC_CSR flags=");
    print_flags(boot_flags);
    print(serial, boot_record ? "; a panic record was pending" : "; no panic record",
          crlf);
}

// =============================================================================
// a - the boot story
// =============================================================================
void ta_boot() {
    report_boot();

    // A reset always leaves a trace: whatever brought the program here,
    // at least one of the seven bits stands. (An ST-LINK "reset run"
    // ends in SYSRESETREQ, so a freshly flashed board shows SFT too.)
    bench.verdict("this boot names at least one reset source",
                  (boot_flags & ResetFlag::all) != 0u);

    // PINRSTF IS A CATCH-ALL, 5.4.24: it is set "when a reset from the
    // PF2-NRST pin occurs or when a system reset is triggered by any
    // other source". So it is present on every boot of this board, and
    // it means "the pin" only when it stands ALONE.
    bench.verdict("PINRSTF stands (it is a catch-all, not just the pin)",
                  (boot_flags & ResetFlag::pin) != 0u);

    // READING IS NOT CLEARING. Nothing but RMVF (or a power reset) takes
    // these bits down - this is an ACCUMULATING history and not one
    // exclusive cause - so two reads in a row give the same answer, and so does
    // the sample main() took at boot. THIS LETTER NEVER WRITES RMVF: it
    // would be a one-way loss of the boot's own evidence, and letter i
    // proves the clearing on real resets (legs 2 and 3) where the flags
    // are made again a moment later.
    const uint32_t r1 = Reset::flags();
    const uint32_t r2 = Reset::flags();
    bench.verdict("the flags are unchanged by reading them", r1 == r2);
    bench.verdict("and they still hold what main() sampled at boot",
                  r1 == boot_flags);
    bench.verdict("nothing left RMVF standing", (RCC->CSR & RCC_CSR_RMVF) == 0u);

    // The WWDG's bus clock is CLEAR at reset (5.2.17) unless the
    // WWDG_SW option byte selected a HARDWARE window watchdog, in which
    // case the RCC sets the bit itself - so this is also a reading of
    // that option byte, from the one side this stratum is allowed to
    // read it from.
    print(serial, "  WWDG : bus clock ", Wwdg::bus_clock() ? "ON" : "off",
          " (a hardware watchdog would have set it), WDGA=", Wwdg::enabled(),
          crlf);
    bench.verdict("the WWDG is not a hardware watchdog on this board (one "
                  "would already be feeding-or-dying)",
                  !Wwdg::enabled());

    // THE LSI WITNESS, AND WHY IT IS NOT ONE. 5.4.24 says LSIRDY may
    // stand with LSION clear when the IWDG, the RTC or the CSS on LSE
    // asks for the oscillator - and a board whose RTC domain holds RTCEN
    // with RTCSEL = LSI has exactly that (the domain is not reset by a
    // system reset, so the bits outlive every boot). The claim is the
    // EQUIVALENCE, which is what makes it a claim about the silicon and
    // not about one desk: LSIRDY stands with LSION clear exactly where
    // the domain is asking. Both readings are printed, so a board whose
    // domain holds neither reads as plainly as one whose domain holds
    // both, and the running-IWDG question is answered from a .noinit
    // mark instead either way.
    const bool rtc_asks_lsi =
        (RCC->BDCR & RCC_BDCR_RTCEN) != 0u &&
        ((RCC->BDCR & RCC_BDCR_RTCSEL_Msk) >> RCC_BDCR_RTCSEL_Pos) == 2u;
    print(serial, "  LSI  : LSION=", Rcc::lsi_enabled(), " LSIRDY=",
          Rcc::lsi_ready(), " RCC_BDCR=", hex(RCC->BDCR), " (the RTC domain ",
          rtc_asks_lsi ? "IS" : "is NOT", " asking for LSI)", crlf);
    bench.verdict("LSIRDY follows the RTC's standing request and not LSION - "
                  "it stands with LSION clear exactly where RCC_BDCR, which a "
                  "system reset does not touch, holds RTCEN with RTCSEL = LSI, "
                  "so this bit is no watchdog witness on either kind of board",
                  boot_lsi_forced == (rtc_asks_lsi && !Rcc::lsi_enabled()));
}

// =============================================================================
// b - the critical section and the idle hook
// =============================================================================
void tb_critical() {
    bench.verdict("interrupts are enabled when a letter runs",
                  Stm32g0Platform<>::interrupts_enabled());

    bool inside = true, nested = true, after_inner = false, after_outer = false;
    {
        Stm32g0Platform<>::CriticalSection cs;
        inside = Stm32g0Platform<>::interrupts_enabled();
        {
            Stm32g0Platform<>::CriticalSection inner;
            nested = Stm32g0Platform<>::interrupts_enabled();
        }
        // THE NESTING TEST, and it is the whole reason the guard saves
        // PRIMASK instead of just clearing it: the inner scope's exit
        // must NOT unmask, because the outer scope is still holding.
        after_inner = Stm32g0Platform<>::interrupts_enabled();
    }
    after_outer = Stm32g0Platform<>::interrupts_enabled();

    bench.verdict("a critical section masks", !inside);
    bench.verdict("a nested one is still masked", !nested);
    bench.verdict("leaving the INNER scope does not unmask (PRIMASK is "
                  "saved and restored, not cleared)",
                  !after_inner);
    bench.verdict("leaving the outer scope unmasks", after_outer);

    // The tick keeps counting through a masked window - the interrupt is
    // pending, not lost - which is what makes idle() safe below. The 5 ms
    // are counted as SysTick's own down-count, delta by delta, each read
    // within one period of the last: under a mask the tick stands still
    // and Ticker::cycles() loses every period past the first (one pending
    // bit), so no composed count can time a masked window.
    const uint32_t t0 = Ticker::ticks();
    {
        Stm32g0Platform<>::CriticalSection cs;
        const uint32_t period = SysTick->LOAD + 1u;
        uint32_t last = SysTick->VAL;
        uint32_t spun = 0;
        while (spun < SysClock::hz / 200u) {   // 5 ms masked
            const uint32_t now = SysTick->VAL;
            spun += last >= now ? last - now : last + period - now;
            last = now;
        }
    }
    const uint32_t through_mask = Ticker::ticks() - t0;
    print(serial, "  5 ms with interrupts masked advanced the tick by ",
          through_mask, " ms", crlf);
    // A SysTick that lost nothing would advance 5 here. With one pending
    // bit: the tick delivered at the unmask, plus at most one landing in
    // the few cycles between t0's read and the mask - so 1 or 2.
    bench.verdict("a masked window LOSES ticks (SysTick's interrupt is a "
                  "pending bit, not a counter - one tick is delivered, the "
                  "rest are coalesced)",
                  through_mask >= 1u && through_mask <= 2u);

    // idle(): WFI, then unmask. ANY enabled interrupt wakes it, so the
    // console has to be silent first or the USART's own transmit
    // interrupt returns it in microseconds - which is what the first
    // version of this letter measured (85 us, zero ticks) and reported
    // as a failure of the hook rather than of the test.
    console_drain();
    const uint32_t t1 = Ticker::ticks();
    const uint32_t c1 = Ruler::now();
    uint8_t calls = 0;
    while (Ticker::ticks() == t1 && calls < 20u) {
        Stm32g0Platform<>::idle();
        ++calls;
    }
    const uint32_t idle_us = cycles_to_us(Ruler::now() - c1);
    print(serial, "  with the console silent, ", calls,
          " idle() call(s) covered the ", idle_us, " us to the next tick",
          crlf);
    bench.verdict("idle() sleeps and the tick is what brings it back, inside "
                  "one tick period",
                  calls >= 1u && calls < 20u && idle_us <= 2000u);
    bench.verdict("and it comes back with interrupts enabled",
                  Stm32g0Platform<>::interrupts_enabled());
}

// =============================================================================
// w - the idle hook against an interrupt's edge, placed to the cycle
// =============================================================================
using P = Stm32g0Platform<>;

/// The clock of each try and its RESCUE: 1 MHz, a 50 ms period.
using Rescue = Tim<2>;
/// The NVIC line whose edge is placed: TIM14 on TIMPCLK, which is HCLK
/// (Clock<> pins the APB prescaler at 1 - tim_clock_hz()), so a compare
/// lands to the core's cycle. TIM14 is on every part of the family.
using Edge = Tim<14>;

volatile uint32_t rescue_periods = 0;
volatile uint32_t edge_hits = 0;
volatile uint32_t edge_entry = 0;   ///< Edge's count at its handler's first statement
volatile uint32_t tick_entry = 0;   ///< SysTick VAL at the tick handler's first statement
volatile uint32_t tick_exit = 0;    ///< and at its last

/// Cycles since SysTick's 1 -> 0 edge, from a VAL read in the period that
/// edge's reload began: the reload lands one cycle after the edge.
uint32_t since_tick_edge(uint32_t val) { return SysTick->LOAD + 1u - val; }

/// SysTick's next edge `d` cycles from now (d >= 1): a write to VAL clears
/// it and the counter reloads from LOAD at the next clock, the exception
/// pending at its 1 -> 0 transition (the ARMv6-M ARM, B3.3); LOAD goes back
/// at once so the reload AT the edge is the program's period again. False
/// when the placement missed: the counter above d and no tick pending.
bool place_tick_edge(uint32_t d, uint32_t reload) {
    SysTick->LOAD = d;
    SysTick->VAL = 0;
    SysTick->LOAD = reload;
    const uint32_t v = SysTick->VAL;
    return v <= d || (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u;
}

constexpr uint32_t walk_positions = 400;

struct EdgeWalk {
    uint32_t lost = 0;          ///< rescued (the rescue's period) or a tick late
    uint32_t first_lost = 0;    ///< the first position that was
    uint32_t misplaced = 0;     ///< tries whose edge was not where it was asked
    uint32_t slowest_us = 0;
    uint32_t asleep_to_loop = 0;     ///< edge -> the caller's loop, the core asleep (least)
    uint32_t asleep_to_loop_hi = 0;  ///< and most, over the far half of the walk
    uint32_t asleep_entry = 0;       ///< edge -> the handler's first statement
    uint32_t asleep_handler_end = 0; ///< edge -> the handler's last statement
    /// The nearest position whose edge still found the core asleep: the
    /// walk runs from D = 400 down, the far half's edge-to-loop figures
    /// (all of them asleep) giving the band, and the first try whose
    /// figure leaves the band by more than two cycles is an edge that
    /// came before the WFI.
    uint32_t asleep_from = 0;
};

/// Positions are walked from the far end down, so the first try is the
/// asleep reference the nearer ones are compared with - after one more
/// try beyond the far end, which warms the caches and the prefetch on
/// the handler's and the loop's code and is judged but not measured.
void note_position(EdgeWalk& w, uint32_t d, uint32_t to_loop) {
    if (d > walk_positions) {
        return;   // the warm-up try: its figures carry the caches' misses
    }
    if (d == walk_positions) {
        w.asleep_to_loop = to_loop;
        w.asleep_to_loop_hi = to_loop;
    }
    if (d > walk_positions / 2u) {
        if (to_loop < w.asleep_to_loop) {
            w.asleep_to_loop = to_loop;
        }
        if (to_loop > w.asleep_to_loop_hi) {
            w.asleep_to_loop_hi = to_loop;
        }
        w.asleep_from = d;
        return;
    }
    if (w.asleep_from == d + 1u && to_loop + 2u >= w.asleep_to_loop &&
        to_loop <= w.asleep_to_loop_hi + 2u) {
        w.asleep_from = d;
    }
}

/// The kernel's own shape against SysTick's edge: a masked check, idle(),
/// until `edges` ticks have been taken. The first edge walks across every
/// cycle from the placement to D = 400; with two, the second comes a
/// whole period later and finds the sleep entered after a tick was taken.
EdgeWalk walk_tick(uint32_t edges) {
    EdgeWalk w;
    const uint32_t reload = SysTick->LOAD;
    for (uint32_t d = walk_positions + 1u; d >= 1u; --d) {
        uint32_t to_loop = 0;
        bool rescued = false;
        bool placed = false;
        uint32_t took_us = 0;
        {
            P::CriticalSection cs;
            const uint32_t r0 = rescue_periods;
            Rescue::set_count(0);
            const uint32_t t = Ticker::ticks();
            placed = place_tick_edge(d, reload);
            for (;;) {
                P::CriticalSection turn;   // the kernel's own shape
                if (Ticker::ticks() - t >= edges) {
                    break;
                }
                P::idle();
            }
            to_loop = SysTick->VAL;
            took_us = Rescue::count();
            rescued = rescue_periods != r0;
        }
        if (!placed) {
            ++w.misplaced;
        }
        if (took_us > w.slowest_us) {
            w.slowest_us = took_us;
        }
        // A wake lost for good waits for the rescue; one lost until the
        // NEXT tick ends a whole period late. The edges asked for land
        // within 10 us of the period they need: the bound sits a quarter
        // period past that.
        if (rescued || took_us > edges * 1000u - 750u) {
            if (w.lost == 0u) {
                w.first_lost = d;
            }
            ++w.lost;
        }
        note_position(w, d, since_tick_edge(to_loop));
        if (d == walk_positions) {
            w.asleep_entry = since_tick_edge(tick_entry);
            w.asleep_handler_end = since_tick_edge(tick_exit);
        }
    }
    return w;
}

/// The same shape against an NVIC LINE's edge - TIM14's compare, D counts
/// of HCLK after its counter starts - with the tick's interrupt held off
/// (TICKINT clear) so that nothing but the line and the rescue can wake
/// the core: a lost wake here is lost for good.
EdgeWalk walk_line() {
    EdgeWalk w;
    SysTick->CTRL = SysTick->CTRL & ~SysTick_CTRL_TICKINT_Msk;
    for (uint32_t d = walk_positions + 1u; d >= 1u; --d) {
        uint32_t to_loop = 0;
        bool rescued = false;
        uint32_t took_us = 0;
        {
            P::CriticalSection cs;
            const uint32_t r0 = rescue_periods;
            const uint32_t h0 = edge_hits;
            Edge::enable(false);
            Edge::set_count(0);
            Edge::clear_flags(Edge::compare_flag(0));
            (void)Edge::set_compare(0, d);
            Edge::interrupts(Edge::compare_interrupt(0), true);
            Rescue::set_count(0);
            Edge::enable(true);
            // A read of the block waits for the enable's store to land, so
            // the count starts HERE in the core's stream and not wherever
            // the write buffer delivers it - the DSB of idle() would
            // otherwise hold the core until it lands, and no edge would
            // ever come before the WFI.
            (void)Edge::count();
            for (;;) {
                P::CriticalSection turn;
                if (edge_hits != h0) {
                    break;
                }
                P::idle();
            }
            to_loop = Edge::count();
            took_us = Rescue::count();
            rescued = rescue_periods != r0;
        }
        if (took_us > w.slowest_us) {
            w.slowest_us = took_us;
        }
        if (rescued || took_us > 100u) {
            if (w.lost == 0u) {
                w.first_lost = d;
            }
            ++w.lost;
        }
        note_position(w, d, to_loop - d);
        if (d == walk_positions) {
            w.asleep_entry = edge_entry - d;
        }
    }
    Edge::enable(false);
    SysTick->CTRL = SysTick->CTRL | SysTick_CTRL_TICKINT_Msk;
    return w;
}

/// The same edges finding the core AWAKE - spinning unmasked on the count
/// the handler moves - for the entry the sleep is weighed against: the
/// least of 8 each.
struct AwakeEntry {
    uint32_t tick_entry = 0xFFFF'FFFFu;
    uint32_t tick_to_loop = 0xFFFF'FFFFu;
    uint32_t line_entry = 0xFFFF'FFFFu;
    uint32_t line_to_loop = 0xFFFF'FFFFu;
};

AwakeEntry awake_entry() {
    AwakeEntry a;
    const uint32_t reload = SysTick->LOAD;
    for (int i = 0; i < 8; ++i) {
        const uint32_t t = Ticker::ticks();
        (void)place_tick_edge(200u, reload);
        while (Ticker::ticks() == t) {
        }
        const uint32_t to_loop = since_tick_edge(SysTick->VAL);
        const uint32_t entry = since_tick_edge(tick_entry);
        if (entry < a.tick_entry) {
            a.tick_entry = entry;
        }
        if (to_loop < a.tick_to_loop) {
            a.tick_to_loop = to_loop;
        }
    }
    SysTick->CTRL = SysTick->CTRL & ~SysTick_CTRL_TICKINT_Msk;
    for (int i = 0; i < 8; ++i) {
        const uint32_t h0 = edge_hits;
        Edge::enable(false);
        Edge::set_count(0);
        Edge::clear_flags(Edge::compare_flag(0));
        (void)Edge::set_compare(0, 200u);
        Edge::interrupts(Edge::compare_interrupt(0), true);
        Edge::enable(true);
        while (edge_hits == h0) {
        }
        const uint32_t to_loop = Edge::count() - 200u;
        const uint32_t entry = edge_entry - 200u;
        if (entry < a.line_entry) {
            a.line_entry = entry;
        }
        if (to_loop < a.line_to_loop) {
            a.line_to_loop = to_loop;
        }
    }
    Edge::enable(false);
    SysTick->CTRL = SysTick->CTRL | SysTick_CTRL_TICKINT_Msk;
    return a;
}

/// An idle() a pending line makes return at once - the whole cost, the
/// line's handler round trip and the two VAL reads included - the least
/// of 16.
uint32_t idle_at_once_cycles() {
    const uint32_t period = SysTick->LOAD + 1u;
    uint32_t best = 0xFFFF'FFFFu;
    for (int i = 0; i < 16; ++i) {
        P::CriticalSection cs;
        Nvic::set_pending(Edge::irq());
        const uint32_t v0 = SysTick->VAL;
        P::idle();
        const uint32_t v1 = SysTick->VAL;
        disable_interrupts();
        const uint32_t c = v0 >= v1 ? v0 - v1 : v0 + period - v1;
        if (c < best) {
            best = c;
        }
    }
    return best;
}

void rescue_up() {
    Rescue::init();
    (void)Rescue::configure(TimConfig{
        .prescaler = static_cast<uint16_t>(tim_clock_hz(clock) / 1'000'000u - 1u),
        .period = 49'999u});
    Rescue::clear_flags(Rescue::update_flag);
    Rescue::interrupts(Rescue::update_interrupt, true);
    Nvic::enable(Rescue::irq());
    Rescue::enable(true);
    Edge::init();
    (void)Edge::configure(TimConfig{.prescaler = 0, .period = 0xFFFFu});
    Nvic::enable(Edge::irq());
}

void rescue_down() {
    Nvic::disable(Edge::irq());
    Edge::release();
    Rescue::enable(false);
    Rescue::interrupts(Rescue::update_interrupt, false);
    Nvic::disable(Rescue::irq());
    Rescue::release();
}

void tw_edge() {
    rescue_up();
    console_drain();

    const EdgeWalk one = walk_tick(1);
    const EdgeWalk two = walk_tick(2);
    const EdgeWalk line = walk_line();
    const uint32_t at_once = idle_at_once_cycles();
    const AwakeEntry awake = awake_entry();
    rescue_down();

    print(serial, "  ", walk_positions, " edge positions: lost waiting for one tick ", one.lost,
          " (first at D=", one.first_lost, "), for two ", two.lost, " (first at D=", two.first_lost,
          "), for TIM14's line ", line.lost, " (first at D=", line.first_lost, ")", crlf);
    print(serial, "  misplaced tick edges ", one.misplaced + two.misplaced, "; the slowest try: ",
          one.slowest_us, " us for one tick, ", two.slowest_us, " us for two, ", line.slowest_us,
          " us for the line", crlf);
    print(serial, "  the edge found the core asleep from D=", one.asleep_from, " (the tick) and D=",
          line.asleep_from, " (the line) on; nearer, it came before the WFI", crlf);
    print(serial, "  a tick edge that finds the core asleep: handler entered at ", one.asleep_entry,
          ", its last statement at ", one.asleep_handler_end, ", the caller's loop at ",
          one.asleep_to_loop, "..", one.asleep_to_loop_hi, " cycles", crlf);
    print(serial, "  a line edge that finds the core asleep: handler entered at ", line.asleep_entry,
          ", the caller's loop at ", line.asleep_to_loop, "..",
          line.asleep_to_loop_hi, " cycles", crlf);
    print(serial, "  the same edges finding the core awake (spinning unmasked): the tick's handler "
          "entered at ", awake.tick_entry, ", the spin out at ", awake.tick_to_loop,
          "; the line's handler at ", awake.line_entry, ", the spin out at ", awake.line_to_loop,
          " cycles", crlf);
    print(serial, "  an idle() a pending line returns at once: ", at_once,
          " cycles (the line's handler and two VAL reads included)", crlf);
    bench.verdict("every tick edge was placed where it was asked", one.misplaced + two.misplaced == 0u);
    bench.verdict("and the walk crossed the sleep's entry: the nearest edges came before the WFI",
                  one.asleep_from > 1u && line.asleep_from > 1u);
    bench.verdict("no edge position loses the wake, waiting for one tick", one.lost == 0u);
    bench.verdict("nor waiting for two (the sleep after a tick was taken)", two.lost == 0u);
    bench.verdict("nor on an NVIC line, the tick held off", line.lost == 0u);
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

void tk_turns() {
    Edge::init();
    Nvic::enable(Edge::irq());
    console_drain();
    QuietKernel::init_all();

    // Turns over 100 quiet ticks: the tick is the only interrupt.
    const uint32_t t = Ticker::ticks();
    uint32_t turns = 0;
    while (Ticker::ticks() - t < 100u) {
        kernel_turn();
        ++turns;
    }

    // A quiet turn whose idle() a pending line returns at once, against
    // that idle() alone: the difference is the turn's own work.
    const uint32_t period = SysTick->LOAD + 1u;
    uint32_t turn_cycles = 0xFFFF'FFFFu;
    for (int i = 0; i < 16; ++i) {
        disable_interrupts();
        Nvic::set_pending(Edge::irq());
        const uint32_t c0 = SysTick->VAL;
        kernel_turn();   // its idle() wakes at once and takes the line
        const uint32_t c1 = SysTick->VAL;
        enable_interrupts();
        const uint32_t c = c0 >= c1 ? c0 - c1 : c0 + period - c1;
        if (c < turn_cycles) {
            turn_cycles = c;
        }
    }
    const uint32_t at_once = idle_at_once_cycles();
    TimeEvents<P>::clear_all();
    Nvic::disable(Edge::irq());
    Edge::release();

    print(serial, "  100 quiet ticks: ", turns, " kernel turns", crlf);
    print(serial, "  a quiet turn whose idle() a pending line returns at once: ", turn_cycles,
          " cycles; that idle() alone ", at_once, "; the turn's own work ",
          turn_cycles > at_once ? turn_cycles - at_once : 0u, " cycles", crlf);
    bench.verdict("the kernel loop turns once per interrupt (100 ticks, 100 turns, one more "
                  "allowed at each end of the window)",
                  turns >= 99u && turns <= 102u);
}

// =============================================================================
// c - the SysTick timebase
// =============================================================================
void tc_ticker() {
    // The reload the ticker programmed, against the rate the clock type
    // claims: this is the one number every measurement below rests on.
    const uint32_t reload = SysTick->LOAD;
    print(serial, "  SysTick CTRL=", hex(SysTick->CTRL), " LOAD=", reload,
          " (", SysClock::hz / Ticker::ticks_per_second - 1u, " expected)", crlf);
    bench.verdict("the reload is Clock::hz / tps - 1",
                  reload == SysClock::hz / Ticker::ticks_per_second - 1u);
    bench.verdict("the counter runs on the processor clock with its "
                  "interrupt armed",
                  (SysTick->CTRL & (SysTick_CTRL_CLKSOURCE_Msk |
                                    SysTick_CTRL_TICKINT_Msk |
                                    SysTick_CTRL_ENABLE_Msk)) ==
                      (SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                       SysTick_CTRL_ENABLE_Msk));

    // millis() is exact at 1000 Hz: one tick, one millisecond.
    const uint32_t ticks = Ticker::ticks();
    const uint32_t ms = Ticker::millis();
    const uint32_t secs = Ticker::secs();
    TimeStamp stamp{};
    Ticker::now(stamp);
    print(serial, "  ticks=", ticks, " millis=", ms, " secs=", secs,
          " now=", stamp, crlf);
    bench.verdict("millis() is ticks() at 1000 Hz (no correction, no drift)",
                  ms >= ticks && ms - ticks <= 2u);
    bench.verdict("secs() is the whole-second part of the same counter",
                  secs == ticks / 1000u || secs == (ticks + 2u) / 1000u);
    bench.verdict("now() agrees with both counters",
                  stamp.seconds == secs || stamp.seconds == secs + 1u);

    // THE MEASUREMENT THIS LETTER EXISTS FOR. delay.hpp counts time by
    // accumulating VAL DELTAS with the reload folded in across a wrap;
    // the ticker counts INTERRUPTS. The two are independent readings of
    // the same counter, so summing the deltas over a known number of
    // ticks is what proves the wrap arithmetic - an error there is one
    // whole period, not a rounding.
    const uint32_t target = 200;
    const uint32_t period = reload + 1u;
    uint32_t last = SysTick->VAL;
    uint32_t accumulated = 0;
    const uint32_t t0 = Ticker::ticks();
    while (Ticker::ticks() - t0 < target) {
        const uint32_t now = SysTick->VAL;
        accumulated += (last >= now) ? (last - now) : (last + period - now);
        last = now;
    }
    const uint32_t expected = target * period;
    const uint32_t err = accumulated > expected ? accumulated - expected
                                                : expected - accumulated;
    print(serial, "  200 ticks = ", accumulated, " cycles by VAL deltas, ",
          expected, " expected, error ", err, " cycles (",
          err * 1000000ULL / expected, " ppm)", crlf);
    bench.verdict("the VAL-delta accumulation delay.hpp is built on tracks "
                  "the interrupt count over 200 wraps to under a period's "
                  "worth of error",
                  err < period);
}

// =============================================================================
// d - delay_us (stm32g0/delay.hpp)
// =============================================================================
void td_delay() {
    // THE BRACKET'S OWN ZERO, measured first: two back-to-back
    // Ruler::now() readings are not free, and charging their cost to
    // the delay would put the whole bracket inside the measurement.
    uint32_t zero_min = 0xFFFFFFFFu;
    uint32_t zero_max = 0;
    for (uint8_t k = 0; k < 8; ++k) {
        const uint32_t t0 = Ruler::now();
        const uint32_t b = cycles_to_us(Ruler::now() - t0);
        if (b < zero_min) zero_min = b;
        if (b > zero_max) zero_max = b;
    }
    print(serial, "  empty measurement bracket: ", zero_min, "..", zero_max,
          " us of its own", crlf);

    // Measured first and printed after, behind a drain: a console line
    // going out during a wait puts its transmit interrupt in the figure.
    static const uint32_t spans[] = {5, 30, 100, 500, 900};
    constexpr uint8_t span_count = sizeof(spans) / sizeof(spans[0]);
    uint32_t took[span_count] = {};
    bool served[span_count] = {};
    console_drain();
    for (uint8_t i = 0; i < span_count; ++i) {
        const uint32_t t0 = Ruler::now();
        served[i] = delay_us(clock, spans[i]);
        took[i] = cycles_to_us(Ruler::now() - t0);
    }
    bool all_exact = true;
    for (uint8_t i = 0; i < span_count; ++i) {
        print(serial, "  delay_us(", spans[i], ") -> ", took[i], " us measured", crlf);
        if (!served[i] || took[i] < spans[i] || took[i] > spans[i] + zero_max + 10u) {
            all_exact = false;
        }
    }
    bench.verdict("delay_us serves 5..900 us AT LEAST and within the "
                  "bracket's zero plus 10 us",
                  all_exact);

    // Never early, statistically: two hundred waits landing at whatever
    // SysTick phase the loop reaches them in, so the wrap path is walked
    // many times over.
    uint32_t min_took = 0xFFFFFFFFu;
    uint32_t max_took = 0;
    for (uint16_t k = 0; k < 200; ++k) {
        const uint32_t t0 = Ruler::now();
        (void)delay_us(clock, 50u);
        const uint32_t took = cycles_to_us(Ruler::now() - t0);
        if (took < min_took) min_took = took;
        if (took > max_took) max_took = took;
    }
    print(serial, "  200 x delay_us(50): min ", min_took, " max ", max_took,
          " us", crlf);
    bench.verdict("two hundred 50 us waits: NOT ONE EARLY, whatever the "
                  "counter phase",
                  min_took >= 50u);

    // A THOUSAND WAITS AGAINST A DIFFERENT COUNTER. The kernel tick is
    // the interrupt's count, not VAL's, so this is the accuracy check
    // that does not share its mechanism with the thing under test.
    const uint32_t t0 = Ticker::ticks();
    for (uint16_t k = 0; k < 1000; ++k) {
        (void)delay_us(clock, 100u);
    }
    const uint32_t bulk_ms = Ticker::ticks() - t0;
    print(serial, "  1000 x delay_us(100) = ", bulk_ms,
          " ms of kernel tick (100 due)", crlf);
    bench.verdict("a thousand 100 us waits are 100 ms of kernel time, never "
                  "less, and the per-call overhead costs under 10%",
                  bulk_ms >= 100u && bulk_ms <= 110u);

    // The cap: one tick period or more is refused, and refusing costs
    // nothing measurable. MIN OVER FOUR against the bracket's own MIN -
    // a tick interrupt landing inside any single bracket inflates it,
    // and a refusal is side-effect free, so repeating it is free.
    uint32_t refusal_us = 0xFFFFFFFFu;
    bool refused = true;
    for (uint8_t k = 0; k < 4; ++k) {
        const uint32_t t0r = Ruler::now();
        refused = refused && !delay_us(clock, 1000u);
        const uint32_t r = cycles_to_us(Ruler::now() - t0r);
        if (r < refusal_us) refusal_us = r;
    }
    const bool served_999 = delay_us(clock, 999u);
    print(serial, "  delay_us(1000) refused=", refused, " in ", refusal_us,
          " us (min of 4); delay_us(999) served=", served_999, crlf);
    bench.verdict("the CAP is real: a whole tick is REFUSED spending nothing "
                  "beyond the bracket's own zero - TimeEvent territory - "
                  "while 999 us is served",
                  refused && refusal_us <= zero_min + 3u && served_999);

    // No Ticker, no time. The counter holds its VAL across the pause, so
    // the tick slips by only the microseconds of this leg.
    SysTick->CTRL = SysTick->CTRL & ~SysTick_CTRL_ENABLE_Msk;
    uint32_t stopped_us = 0xFFFFFFFFu;
    bool refused_stopped = true;
    for (uint8_t k = 0; k < 4; ++k) {
        const uint32_t t1 = SysTick->VAL;
        refused_stopped = refused_stopped && !delay_us(clock, 100u);
        const uint32_t t2 = SysTick->VAL;
        const uint32_t r = cycles_to_us(t1 >= t2 ? t1 - t2 : 0u);
        if (r < stopped_us) stopped_us = r;
    }
    SysTick->CTRL = SysTick->CTRL | SysTick_CTRL_ENABLE_Msk;
    print(serial, "  SysTick stopped: refused=", refused_stopped, " in ",
          stopped_us, " us (min of 4)", crlf);
    bench.verdict("with SysTick not running delay_us answers false and "
                  "spends nothing (a program with no Ticker has no clock to "
                  "count on)",
                  refused_stopped && stopped_us <= 3u);
}

// =============================================================================
// e - the IWDG's keyed registers, and the clock they wait for
// =============================================================================
//
// 28.3.4's write protection has nothing to do with 28.3.1's start key,
// so PR, RLR and WINR can be written by a program that has no intention
// of arming anything - and this letter does exactly that, which is what
// keeps a one-way switch out of `z`.
//
// WHAT IT FOUND, and no chapter says it: with the watchdog STOPPED the
// writes are accepted and each raises its own update bit, and THE
// UPDATE NEVER COMPLETES - the bit stands for ever and the register
// keeps reporting its old value. 5.2.14 is where the reason hides: "if
// the IWDG is started ... the LSI oscillator is forced ON ... after the
// LSI oscillator temporization, THE CLOCK IS PROVIDED TO THE IWDG". So
// LSION buys nothing: the logic that performs the update has no clock
// until the start key is written. That is why every configuration
// sequence in 28.3.2 begins with 0xCCCC, and why this driver's arm()
// starts before it configures - the completing half is proven in letter
// i, whose second leg arms a NON-DEFAULT setting and is reset by it at
// exactly the time that setting predicts.
//
// THE UPDATE BITS ARE SINGLE-USE PER BOOT here, since nothing can clear
// them while the watchdog is stopped: this letter therefore writes RLR
// and nothing else, and uses the still-clear PVU as the witness for the
// key discipline, so that a second run in the same power cycle judges
// exactly the same things.
void te_iwdg() {
    // LSI on, so that the one thing missing below is the start key and
    // not the oscillator.
    Rcc::lsi_enable(true);
    bench.verdict("LSI is running (LSION set and ready)", Rcc::lsi_wait_ready());

    // ---- the key is required ---------------------------------------------
    // 28.3.4: PR, RLR and WINR are writable only after 0xAAAA... no:
    // after 0x5555, and any other key value closes the window again -
    // the 0xAAAA refresh included. A refresh, then a bare store, then
    // the register's own update bit as the witness that nothing moved.
    Iwdg::refresh();
    const uint32_t sr_before = Iwdg::status();
    IWDG->PR = 5u;                      // no unlock: this must land nowhere
    const uint32_t sr_locked = Iwdg::status();
    print(serial, "  a bare PR store after a refresh: SR ", hex(sr_before),
          " -> ", hex(sr_locked), " (PVU must stay clear)", crlf);
    bench.verdict("a protected write made without the 0x5555 key raises no "
                  "update at all - the refresh re-locked the window (28.3.4)",
                  sr_locked == sr_before &&
                      (sr_locked & IWDG_SR_PVU_Msk) == 0u);

    // ---- one keyed write, timed from both ends ---------------------------
    // RVU clears only when the update completes in the watchdog's own
    // domain, which with the watchdog stopped it never does (the finding
    // below): after one run of this letter the bit stands until a reset,
    // and a later run cannot see the store raise it. So it is read first.
    const bool rvu_before = (IWDG->SR & IWDG_SR_RVU_Msk) != 0u;
    Iwdg::unlock();
    IWDG->RLR = 0x0ABCu;
    const std::optional<uint32_t> set_cycles =
        brio::cycles_until<Ruler>([] { return (IWDG->SR & IWDG_SR_RVU_Msk) != 0u; }, 2'000);
    const uint32_t set_us = set_cycles ? cycles_to_us(*set_cycles) : 2'000u;
    const bool bit_appeared = (IWDG->SR & IWDG_SR_RVU_Msk) != 0u;
    const uint32_t c1 = Ruler::now();
    const bool completed = Iwdg::sync(IWDG_SR_RVU_Msk);
    const uint32_t waited_ms = cycles_to_us(Ruler::now() - c1) / 1000u;

    print(serial, "  a keyed RLR write raised RVU after ", set_us,
          " us and it ", completed ? "cleared" : "was STILL STANDING",
          " after ", waited_ms, " ms of bounded wait", crlf);
    if (rvu_before) {
        bench.skip("RVU already stood before the keyed write (an earlier update this boot "
                   "never completed): the store's own rise cannot be seen until a reset");
    } else {
        bench.verdict("a keyed write raises its own update bit in IWDG_SR",
                      bit_appeared);
        // MEASURED, and the opposite of what a domain crossing invites one
        // to expect: the bit is raised BY THE STORE, so the read right after
        // it already sees the bit. Only the CLEARING waits for a clock.
        bench.verdict("and it raises it at once - the read right after the store "
                      "already sees it, so only the CLEARING waits for a clock",
                      set_us <= 2u);
    }
    // THE FINDING.
    bench.verdict("the update NEVER completes while the watchdog is stopped: "
                  "LSI running is not enough, because the clock reaches the "
                  "IWDG only at the start key (5.2.14)",
                  !completed);
    bench.verdict("and configure() says so in bounded time instead of hanging",
                  waited_ms < 3000u && !Iwdg::configure(IwdgConfig{}));

    // 28.4.3's Note: the value read comes from the VDD domain and is
    // valid only once RVU is down - so a stopped watchdog keeps
    // reporting whatever it last loaded, which here is the reset value.
    print(serial, "  RLR reads back ", hex(Iwdg::reload()),
          " (0xABC written), SR=", hex(Iwdg::status()), crlf);
    bench.verdict("and the register keeps reporting its OLD value, since the "
                  "read comes from the VDD domain (28.4.3's Note)",
                  Iwdg::reload() == 0x0FFFu);

    // ---- what is refused --------------------------------------------------
    bench.verdict("a window of zero is refused (no refresh could ever be "
                  "legal - Iwdg::force_reset() is the deliberate spelling)",
                  !Iwdg::configure(IwdgConfig{.window = 0}));
    bench.verdict("a reload wider than twelve bits is refused",
                  !Iwdg::configure(IwdgConfig{.reload = 0x1000}));

    // ---- the debug freeze bit ---------------------------------------------
    // It only answers with RCC_APBENR1.DBGEN on, which main() turned on:
    // a peripheral without its bus clock does not take a store (5.2.17).
    const bool freeze_was = Iwdg::debug_freeze();
    Iwdg::debug_freeze(!freeze_was);
    const bool toggled = Iwdg::debug_freeze() != freeze_was;
    Iwdg::debug_freeze(freeze_was);
    print(serial, "  DBG_APB_FZ1.DBG_IWDG_STOP was ", freeze_was,
          " at entry and is restored to it (40.10.3: zero after a POWER-ON "
          "reset and not reset by a system one, so it holds whatever touched "
          "it last)", crlf);
    bench.verdict("the debug freeze bit is writable and restored", toggled);

    Rcc::lsi_enable(false);
}

// =============================================================================
// f - the WWDG, never activated
// =============================================================================
//
// 29.3.3 says the down-counter is free-running "even if the watchdog is
// disabled", and 29.5.3 says EWIF is set at 0x40 "also if the interrupt
// is not enabled". Taken together they make the whole timing path of
// this chapter measurable with WDGA never written - which is what this
// letter does, so that a reference suite carries no one-way switch.
void tf_wwdg() {
    // The closed gate first: 5.2.17 says a peripheral without its bus
    // clock does not answer. Printed, not judged: a claim the silicon
    // may honour by luck is no verdict.
    Wwdg::bus_clock(false);
    const uint32_t dark_cr = WWDG->CR;
    Wwdg::bus_clock(true);
    print(serial, "  CR through a closed clock gate: ", hex(dark_cr),
          ", with the gate open: ", hex(Wwdg::cr()), crlf);
    bench.verdict("the bus clock enables and reads back", Wwdg::bus_clock());
    bench.verdict("WDGA is clear: this letter never activates the watchdog",
                  !Wwdg::enabled());

    // CFR readback. Nothing here is enable-protected and nothing
    // synchronizes: both registers are on PCLK.
    constexpr WwdgConfig cfg{
        .prescaler = WwdgPrescaler::div8,
        .window = 0x5A,
        .early_wakeup = false,
    };
    bench.verdict("configure() accepts a legal window", Wwdg::configure(cfg));
    print(serial, "  CFR=", hex(Wwdg::cfr()), " WDGTB=",
          static_cast<uint32_t>(Wwdg::prescaler()), " W=", hex(Wwdg::window()),
          " EWI=", Wwdg::early_wakeup_enabled(), crlf);
    bench.verdict("WDGTB and W read back",
                  Wwdg::prescaler() == WwdgPrescaler::div8 &&
                      Wwdg::window() == 0x5Au);
    bench.verdict("a window below 0x40 is refused (no refresh could ever be "
                  "legal - Wwdg::force_reset() is the deliberate spelling)",
                  !Wwdg::configure(WwdgConfig{.window = 0x3F}));
    bench.verdict("and a window wider than seven bits is refused",
                  !Wwdg::configure(WwdgConfig{.window = 0x80}));

    // THE FREE-RUNNING COUNTER. At /8 a step is 4096 x 8 / 64 MHz =
    // 512 us, so a few milliseconds of watching must see it move - with
    // WDGA clear throughout.
    Wwdg::refresh(0x7F);
    const uint8_t c_start = Wwdg::counter();
    brio::spin_us<Ruler>(4'000);
    const uint8_t c_later = Wwdg::counter();
    print(serial, "  T went ", hex(c_start), " -> ", hex(c_later),
          " in 4 ms with WDGA CLEAR", crlf);
    bench.verdict("the down-counter free-runs with the watchdog disabled "
                  "(29.3.3), which is what makes this letter safe",
                  c_later < c_start);

    // EWIF AT 0x40, TIMED, at two prescalers. From 0x7F the flag is due
    // 63 steps later; the prediction is the chapter's own formula.
    const auto time_ewif = [](WwdgPrescaler p) -> uint32_t {
        (void)Wwdg::configure(WwdgConfig{.prescaler = p, .window = 0x7F});
        Wwdg::clear_flag();
        Wwdg::refresh(0x7F);
        // One second: give up (the flag is due within a few milliseconds).
        const std::optional<uint32_t> took =
            brio::cycles_until<Ruler>([] { return Wwdg::flag(); }, 1'000'000);
        if (!took) {
            return 0;
        }
        Wwdg::clear_flag();
        return cycles_to_us(*took);
    };
    const uint32_t ewif8 = time_ewif(WwdgPrescaler::div8);
    const uint32_t ewif64 = time_ewif(WwdgPrescaler::div64);
    const uint32_t step8 = wwdg_step_cycles(WwdgPrescaler::div8) / cycles_per_us;
    const uint32_t step64 = wwdg_step_cycles(WwdgPrescaler::div64) / cycles_per_us;
    const uint32_t due8 = step8 * 63u;
    const uint32_t due64 = step64 * 63u;
    print(serial, "  EWIF from 0x7F: ", ewif8, " us at /8 (", due8,
          " due), ", ewif64, " us at /64 (", due64, " due); one step is ",
          step8, " and ", step64, " us", crlf);
    bench.verdict("EWIF is raised at 0x40 with WDGA CLEAR and the interrupt "
                  "disabled (29.5.3), 63 steps after a refresh",
                  ewif8 != 0u && ewif64 != 0u);
    // THE BAND IS 62 TO 63 STEPS, and the missing step is the chapter's
    // own: 29.3.3 says the timing "varies between a minimum and a
    // maximum value, due to the unknown status of the prescaler when
    // writing to the WWDG_CR register" - the write lands mid-step, so
    // the first decrement comes early by whatever is left of it.
    bench.verdict("and it lands between 62 and 63 steps at both prescalers - "
                  "the missing step is 29.3.3's own unknown prescaler phase",
                  ewif8 >= due8 - step8 && ewif8 <= due8 + 200u &&
                      ewif64 >= due64 - step64 && ewif64 <= due64 + 200u);

    // rc_w0: the flag is cleared by writing ZERO, which is the opposite
    // discipline to every write-one-to-clear register in the other two
    // strata. Writing one must NOT clear it.
    Wwdg::refresh(0x41);   // one step from the warning
    // One step at most, under a millisecond; a second is the time-out.
    const bool flag_up = brio::wait_until<Ruler>([] { return Wwdg::flag(); }, 1'000'000);
    WWDG->SR = WWDG_SR_EWIF;                 // writing ONE has no effect
    const bool survived_one = Wwdg::flag();
    Wwdg::clear_flag();                      // writing ZERO clears it
    const bool cleared_zero = !Wwdg::flag();
    bench.verdict("EWIF stands after a write of ONE (29.5.3: rc_w0, and "
                  "writing 1 has no effect)",
                  flag_up && survived_one);
    bench.verdict("and it is cleared by a write of ZERO", cleared_zero);

    // THE INTERRUPT ITSELF, still with WDGA clear. 29.2's feature list
    // says the early wake-up is "triggered (if enabled and the watchdog
    // activated)" while 29.5.2's bit description says only "when set, an
    // interrupt occurs whenever the counter reaches 0x40" - two readings
    // of the same silicon, and the bench decides which.
    ewi_count = 0;
    Wwdg::clear_flag();
    Nvic::clear_pending(Wwdg::irq());
    Nvic::enable(Wwdg::irq());
    (void)Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div8,
                                     .window = 0x7F,
                                     .early_wakeup = true});
    Wwdg::refresh(0x7F);
    // A window of 250 ms in which the handler must NOT run: the wait's
    // running out is the expected outcome, so its answer is not acted on.
    (void)brio::wait_until<Ruler>([] { return ewi_count != 0u; }, 250'000);
    const uint16_t fired = ewi_count;
    const bool flag_after = Wwdg::flag();

    print(serial, "  EWI enabled, WDGA still clear: the handler ran ", fired,
          " time(s) in 250 ms; EWIF=", flag_after, crlf);
    // THE ANSWER, AND IT IS 29.2's. The feature list says the early
    // wake-up is "triggered (if enabled and the watchdog activated)"
    // while 29.5.2's bit description says only "when set, an interrupt
    // occurs whenever the counter reaches 0x40". Measured: the FLAG
    // rises (the letter timed it twice above) and NO REQUEST is made -
    // so the activation gates the interrupt, not the flag, and 29.5.2's
    // sentence is the incomplete one.
    bench.verdict("the early-wakeup INTERRUPT does NOT fire while WDGA is "
                  "clear, though EWIF does rise - 29.2's parenthetical is "
                  "right and 29.5.2's bit description is incomplete",
                  fired == 0u && flag_after);

    // The vector and the ISR body are still exercised, by pending the
    // line by hand over a flag the counter really raised: what the
    // handler does with it is the same code either way, and letter i's
    // sixth leg is where the hardware request itself is proven (with the
    // watchdog activated, on the reset it was going to cause anyway).
    Nvic::set_pending(Wwdg::irq());
    // The pended line is taken at once; 10 ms is the time-out, and the
    // verdict below reads ewi_count itself.
    (void)brio::wait_until<Ruler>([] { return ewi_count != 0u; }, 10'000);
    bench.verdict("pending the line by hand runs the bound handler",
                  ewi_count != 0u);
    bench.verdict("and the ISR body acknowledged the flag (EWIF is down)",
                  !Wwdg::flag());
    Nvic::disable(Wwdg::irq());
    Nvic::clear_pending(Wwdg::irq());

    bench.verdict("EWI is one-way: a configuration that asks for it off "
                  "cannot take it back (29.5.2, set by software and cleared "
                  "by hardware after a reset)",
                  (Wwdg::configure(WwdgConfig{.window = 0x7F}),
                   Wwdg::early_wakeup_enabled()));

    // The debug freeze twin.
    const bool freeze_was = Wwdg::debug_freeze();
    Wwdg::debug_freeze(!freeze_was);
    const bool toggled = Wwdg::debug_freeze() != freeze_was;
    Wwdg::debug_freeze(freeze_was);
    print(serial, "  DBG_APB_FZ1.DBG_WWDG_STOP was ", freeze_was,
          " at entry and is restored to it", crlf);
    bench.verdict("the debug freeze bit is writable and restored", toggled);

    // Park it slow, so the free-running counter's flag costs as little
    // as possible for the rest of the session.
    (void)Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div128,
                                     .window = 0x7F});
    Wwdg::clear_flag();
    bench.verdict("the board is left with WDGA still clear", !Wwdg::enabled());
}

// =============================================================================
// n - the NVIC's priorities: order and preemption
// =============================================================================
//
// Two lines nothing else in this suite raises, FLASH (position 3) and
// I2C1 (position 23), pended by software with their handlers bound
// below; each handler appends to a log, the FLASH one an entry and an
// exit mark, and on request pends I2C1 from inside itself.

volatile uint8_t prio_log[8];
volatile uint8_t prio_n = 0;
volatile bool flash_pends_i2c = false;

constexpr uint8_t log_flash_in = 3;
constexpr uint8_t log_flash_out = 0x83;
constexpr uint8_t log_i2c = 23;

void prio_note(uint8_t v) {
    if (prio_n < sizeof(prio_log)) {
        prio_log[prio_n] = v;
        prio_n = static_cast<uint8_t>(prio_n + 1u);
    }
}

/// Pend `first` (and `second` when given) in one masked window, release
/// the mask, and give both handlers time to run.
void prio_round(uint8_t flash_level, uint8_t i2c_level, bool both, bool nest) {
    (void)Nvic::priority(FLASH_IRQn, flash_level);
    (void)Nvic::priority(I2C1_IRQn, i2c_level);
    prio_n = 0;
    flash_pends_i2c = nest;
    {
        Stm32g0Platform<>::CriticalSection cs;
        Nvic::set_pending(FLASH_IRQn);
        if (both) {
            Nvic::set_pending(I2C1_IRQn);
        }
    }
    (void)delay_us(clock, 50);
    flash_pends_i2c = false;
}

bool prio_is(uint8_t a, uint8_t b, uint8_t c) {
    return prio_n == 3u && prio_log[0] == a && prio_log[1] == b && prio_log[2] == c;
}

void print_prio_log() {
    print(serial, "[");
    for (uint8_t i = 0; i < prio_n; ++i) {
        print(serial, i != 0u ? " " : "", prio_log[i] == log_flash_in ? "FLASH"
                                          : prio_log[i] == log_flash_out ? "/FLASH"
                                                                         : "I2C1");
    }
    print(serial, "]");
}

void tn_priorities() {
    Nvic::clear_pending(FLASH_IRQn);
    Nvic::clear_pending(I2C1_IRQn);
    Nvic::enable(FLASH_IRQn);
    Nvic::enable(I2C1_IRQn);

    // The field: two implemented bits (__NVIC_PRIO_BITS), four levels.
    const bool set3 = Nvic::priority(I2C1_IRQn, 3);
    const uint8_t read3 = Nvic::priority(I2C1_IRQn);
    const bool set4 = Nvic::priority(I2C1_IRQn, 4);
    const uint8_t after4 = Nvic::priority(I2C1_IRQn);
    print(serial, "  ", irq_priority_levels, " levels; level 3 set ",
          set3 ? "true" : "false", ", read back ", read3, "; level 4 ",
          set4 ? "ACCEPTED" : "refused", ", the line still at ", after4, crlf);
    bench.verdict("the priority field holds the four levels the core has, and a "
                  "fifth is refused with the level standing unchanged",
                  irq_priority_levels == 4u && set3 && read3 == 3u && !set4 &&
                      after4 == 3u);

    prio_round(0, 0, true, false);
    print(serial, "  both pending at one level: ");
    print_prio_log();
    print(serial, crlf);
    bench.verdict("at ONE level the lower exception number is served first, and "
                  "each handler runs to its end before the next",
                  prio_is(log_flash_in, log_flash_out, log_i2c));

    prio_round(3, 0, true, false);
    print(serial, "  both pending, I2C1 more urgent: ");
    print_prio_log();
    print(serial, crlf);
    bench.verdict("with I2C1 the more urgent, I2C1 is served first although its "
                  "number is higher",
                  prio_is(log_i2c, log_flash_in, log_flash_out));

    prio_round(2, 1, false, true);
    print(serial, "  I2C1 (level 1) pended from inside FLASH's handler (level 2): ");
    print_prio_log();
    print(serial, crlf);
    bench.verdict("a MORE URGENT line pended inside a handler PREEMPTS it - the "
                  "nesting the kernel's flat model never asks for",
                  prio_is(log_flash_in, log_i2c, log_flash_out));

    prio_round(1, 1, false, true);
    print(serial, "  the same at one level: ");
    print_prio_log();
    print(serial, crlf);
    bench.verdict("at one level it waits for the handler to return - what every "
                  "brio program runs with, every line at its reset level 0",
                  prio_is(log_flash_in, log_flash_out, log_i2c));

    Nvic::disable(FLASH_IRQn);
    Nvic::disable(I2C1_IRQn);
    Nvic::clear_pending(FLASH_IRQn);
    Nvic::clear_pending(I2C1_IRQn);
    (void)Nvic::priority(FLASH_IRQn, 0);
    (void)Nvic::priority(I2C1_IRQn, 0);
    bench.verdict("both lines are left at level 0, disabled",
                  Nvic::priority(FLASH_IRQn) == 0u && Nvic::priority(I2C1_IRQn) == 0u &&
                      !Nvic::enabled(FLASH_IRQn) && !Nvic::enabled(I2C1_IRQn));
}

// =============================================================================
// i - six real resets (outside z: it reboots the board)
// =============================================================================

/// Bank a leg: what the next boot resumes it with.
void bank(uint8_t leg) {
    token.quiet = 0u;
    token.magic = token_magic;
    token.canary = token_canary;
    token.leg = leg;
    token.pass = bench.passed();
    token.fail = bench.failed();
    token.flags_before = Reset::flags();
}

/// Declare the leg's reset (TestBench::deliberate_leg()) and drain the
/// console so that the line leaves before the reset: the last act before
/// the reset is triggered, so that nothing the leg does before it is
/// covered by the declaration and a hang there is reported as one. The
/// next boot resumes the leg only after this declaration
/// (TestBench::resumes()); a flash ends it (cmake/end_legs.tcl).
void declare() {
    bench.deliberate_leg("the leg's reset");
    console_drain();
}

/// Announce a leg, get the words out, and never come back.
[[noreturn]] void await_reset(const char* what) {
    print(serial, "  ", what, crlf);
    console_drain();
    for (;;) {
    }
}

/// Leg 1: the CPU's own SYSRESETREQ, with the flags cleared first so the
/// next boot sees exactly what this reset raises and nothing else.
[[noreturn]] void leg_software() {
    bank(1);
    print(serial, "  leg 1: Reset::software() with the flags cleared first ...",
          crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    Reset::software();
}

/// Leg 2: an IWDG time-out, MEASURED.
///
/// THE SETTING IS DELIBERATELY NOT THE RESET ONE - /8 with a reload of
/// 0x0EEE instead of /4 with 0x0FFF - so that the time-out itself says
/// whether the configuration landed: 955 ms nominal against the 512 ms
/// an unconfigured watchdog would take. Together with what arm()
/// answered, that is the other half of letter e's finding: an update
/// completes once the watchdog has been started.
///
/// The flags are deliberately NOT cleared, so the next boot is also
/// where the accumulation question is settled; and the elapsed
/// milliseconds banked in .noinit turn a reboot into a measurement of
/// LSI.
[[noreturn]] void leg_iwdg() {
    bank(2);
    print(serial, "  leg 2: the IWDG at /8 with reload 0xEEE (955 ms "
          "nominal, against 512 unconfigured), flags left standing ...", crlf);
    declare();

    token.elapsed_ms = 0;
    token.armed_ok = Iwdg::arm(IwdgConfig{
        .prescaler = IwdgPrescaler::div8,
        .reload = 0x0EEE,
        .window = 0x0FFF,
    }) ? 1u : 0u;
    const uint32_t t0 = Ticker::ticks();
    for (;;) {
        token.elapsed_ms = Ticker::ticks() - t0;
    }
}

/// Leg 3: a WWDG WINDOW VIOLATION - a refresh made while the counter is
/// above the window - with the flags cleared first, so the next boot
/// also proves RMVF really took the previous ones down.
[[noreturn]] void leg_wwdg_window() {
    bank(3);
    print(serial, "  leg 3: the WWDG refreshed ABOVE its window, flags "
          "cleared first ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;

    Wwdg::bus_clock(true);
    (void)Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div1,
                                     .window = 0x40});
    Wwdg::start(0x7F);    // 0x7F is above W: the refresh below is illegal
    Wwdg::refresh(0x7F);
    await_reset("(waiting for the violation to land)");
}

/// Leg 4: panic() with the reporter that resets, so the breadcrumb has
/// to survive a system reset to be read at all.
[[noreturn]] void leg_panic() {
    token.code = static_cast<uint8_t>(PanicCode::assert_failed);
    token.context = 0x5A;
    bank(4);
    print(serial, "  leg 4: panic() through ResetReporter, flags cleared "
          "first ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    panic<Stm32g0Platform<>, ResetReporter>(PanicCode::assert_failed, 0x5A);
}

/// Leg 5: a deliberate HardFault, caught by hard_fault_reset().
///
/// UDF, and it has to be UDF. The obvious candidate - an unaligned
/// volatile word load, which ARMv6-M cannot perform - does NOT fault:
/// gcc knows the constant's misalignment and emits byte loads with
/// shifts instead. The permanently-undefined instruction is the one
/// thing no compiler can turn into something legal.
[[noreturn]] void leg_fault() {
    token.code = static_cast<uint8_t>(PanicCode::kernel_fault);
    token.context = 0x77;
    bank(5);
    print(serial, "  leg 5: UDF -> HardFault -> hard_fault_reset() ...", crlf);
    declare();
    __asm__ volatile("udf #0");
    await_reset("(the undefined instruction did not fault)");
}

/// Leg 6: the WWDG left to run down to 0x3F with nothing refreshing it.
[[noreturn]] void leg_wwdg_timeout() {
    bank(6);
    token.ewi_seen = 0;
    token.ewi_counter = 0;
    print(serial, "  leg 6: the WWDG activated, its EARLY WARNING armed, and "
          "never refreshed ...", crlf);
    declare();
    Wwdg::bus_clock(true);
    Wwdg::clear_flag();
    Nvic::clear_pending(Wwdg::irq());
    Nvic::enable(Wwdg::irq());
    // THE ONE PLACE THE HARDWARE EWI REQUEST CAN BE PROVEN WITHOUT
    // COSTING ANYTHING. Activating the WWDG is one-way (29.3.2), so no
    // letter of `z` may do it - but this leg is about to be reset by
    // that very watchdog, so the activation costs nothing here. The
    // handler banks what it saw in .noinit and does NOT refresh: the
    // reset follows one step later, which is the point.
    (void)Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div128,
                                     .window = 0x7F,
                                     .early_wakeup = true});
    Wwdg::start(0x7F);
    await_reset("(waiting for the warning, then the counter reaching 0x3F)");
}

void ti_resets() {
    report_boot();
    bench.verdict("this boot names a reset source",
                  (boot_flags & ResetFlag::all) != 0u);
    bench.verdict("no panic record is pending on a clean start", !boot_record);
    print(serial, "  NOTE: leg 2 starts the IWDG, and nothing in software "
          "can stop it (RM0444 28.3.1) - the reset it causes is what does, "
          "which is the leg's own last verdict", crlf);
    leg_software();
}

/// Everything after a reset. Called from main() instead of the banner,
/// and it either starts the next leg (never returning) or closes the
/// letter.
void ti_resume() {
    bench.resume_letter('i', token.pass, token.fail);

    const uint8_t leg = token.leg;
    print(serial, crlf, "i (continued after reset ", leg, " of 6)", crlf);
    report_boot();

    if (leg == 1) {
        bench.verdict("Reset::software() resets the device and raises SFTRSTF",
                      (boot_flags & ResetFlag::software) != 0u);
        // THE CATCH-ALL, CAUGHT. 5.4.24 bit 26 says PINRSTF is set by a
        // system reset "from any other source" as well as by the pin,
        // and this is the leg that shows it with nothing else standing.
        print(serial, "  a software reset raised: ");
        print_flags(boot_flags);
        print(serial, crlf);
        bench.verdict("PINRSTF is raised BY THE SOFTWARE RESET TOO - it is a "
                      "catch-all and names the pin only when it stands alone",
                      (boot_flags & ResetFlag::pin) != 0u);
        bench.verdict("and nothing else came with them",
                      (boot_flags & ~(ResetFlag::software | ResetFlag::pin)) == 0u);
        leg_iwdg();
    }

    if (leg == 2) {
        // THE MEASUREMENT. RL + 1 = 3823 counts at LSI/8, so the elapsed
        // milliseconds ARE LSI: f = 3823 x 8 / T.
        const uint32_t ms = token.elapsed_ms;
        const uint32_t lsi = ms != 0u ? 30'584'000UL / ms : 0u;
        print(serial, "  the IWDG bit after ", ms, " ms of kernel tick (",
              iwdg_nominal_ms(IwdgPrescaler::div8, 0x0EEE),
              " nominal, 512 if nothing had landed); arm() answered ",
              token.armed_ok != 0u ? "true" : "false", "; LSI = ", lsi, " Hz",
              crlf);
        bench.verdict("an IWDG time-out resets the device",
                      (boot_flags & ResetFlag::independent_watchdog) != 0u);
        // THE OTHER HALF OF LETTER e's FINDING: once the watchdog has
        // been started the updates DO complete, so arm() came back true
        // and the time-out is the one the configuration asked for - not
        // the 512 ms of the reset values.
        bench.verdict("arm() reported the configuration landed - the updates "
                      "complete once the START key has been written (5.2.14)",
                      token.armed_ok != 0u);
        bench.verdict("and the time-out proves it on the wall clock: it is "
                      "the configured 955 ms nominal and not the 512 ms an "
                      "unconfigured watchdog would take",
                      ms >= 860u && ms <= 1050u);
        bench.verdict("the LSI it implies is inside the datasheet's "
                      "29.5..34 kHz (DS13560 table 46)",
                      lsi >= 29'500u && lsi <= 34'000u);

        // THE OTHER READING OF 28.3.1, and this suite exists to settle
        // it: "Once running, the IWDG cannot be stopped" is followed, in
        // the Stop-mode sections, by "except upon a reset". If the first
        // half were the whole truth this board would now be rebooting
        // every 955 ms with nothing refreshing anything, which is what
        // the widespread STM32 lore expects. It is not.
        //
        // The sit-still is STAGED in the token: a watchdog still running
        // would reset the board inside it, and the boot after would come
        // back here with the stage still at 1 - which is the failure this
        // verdict exists to see, judged there instead of re-running.
        bool bitten = token.quiet == 1u;
        if (!bitten) {
            token.quiet = 1u;
            brio::spin_us<Ruler>(1'500'000);
            token.quiet = 2u;
            print(serial, "  1500 ms have passed with NOTHING refreshing the "
                  "watchdog, and this line is being printed", crlf);
        } else {
            print(serial, "  the board was reset INSIDE the 1500 ms sit-still", crlf);
        }
        token.quiet = 0u;
        bench.verdict("THE RESET STOPPED IT: 28.3.1's 'except upon a reset' "
                      "is literal on this family - a boot after an IWDG reset "
                      "outlives its own time-out with nobody feeding it",
                      !bitten);

        // THE ACCUMULATION QUESTION, ANSWERED. This leg did not clear
        // the flags, so leg 1's SFTRSTF must still be standing beside
        // the new IWDGRSTF.
        print(serial, "  flags standing when the leg started: ");
        print_flags(token.flags_before);
        print(serial, crlf);
        bench.verdict("THE FLAGS ACCUMULATE: leg 1's SFTRSTF is still here "
                      "beside the new IWDGRSTF, because nothing wrote RMVF "
                      "in between (5.4.24 - a history, not a cause)",
                      (boot_flags & ResetFlag::software) != 0u &&
                          (boot_flags & ResetFlag::independent_watchdog) != 0u);

        // ...and the other half of fact 3: the IWDG is STILL RUNNING.
        leg_wwdg_window();
    }

    if (leg == 3) {
        bench.verdict("a WWDG refresh above the window resets the device",
                      (boot_flags & ResetFlag::window_watchdog) != 0u);
        bench.verdict("RMVF really took the earlier flags down: neither "
                      "SFTRSTF nor IWDGRSTF is standing",
                      (boot_flags & (ResetFlag::software |
                                     ResetFlag::independent_watchdog)) == 0u);
        bench.verdict("the WWDG came back DISABLED (WDGA is cleared by the "
                      "reset - 29.5.1 - unlike the IWDG)",
                      !Wwdg::enabled());
        leg_panic();
    }

    if (leg == 4) {
        // NOTE what had to happen for this to work at all: panic() ends
        // in break_here(), which is BKPT, and with no debugger attached
        // that escalates into HardFault_Handler - so the reset here may
        // have come from ResetReporter or from hard_fault_reset(), and
        // either way the RECORD must still say what panic() reported.
        // That is why the fault body refuses to overwrite a valid one.
        bench.verdict("a panic through ResetReporter resets the device",
                      (boot_flags & ResetFlag::software) != 0u);
        bench.verdict("the breadcrumb survived the reset (SRAM is promised "
                      "nowhere, so this is a measurement)",
                      boot_record.has_value());
        bench.verdict("its code is the one panic() was given",
                      boot_record && boot_record->code == token.code);
        bench.verdict("its context byte came through untouched",
                      boot_record && boot_record->context == token.context);
        bench.verdict("a software reset and a watchdog reset are "
                      "DISTINGUISHABLE at the next boot",
                      (boot_flags & ResetFlag::watchdog) == 0u);
        leg_fault();
    }

    if (leg == 5) {
        bench.verdict("a HardFault reaches hard_fault_reset() and resets",
                      (boot_flags & ResetFlag::software) != 0u);
        bench.verdict("the record it left says kernel_fault",
                      boot_record && boot_record->code == token.code);
        bench.verdict("with the context byte the body was given",
                      boot_record && boot_record->context == token.context);
        leg_wwdg_timeout();
    }

    // leg 6: the last boot.
    bench.verdict("a WWDG counter reaching 0x3F resets the device",
                  (boot_flags & ResetFlag::window_watchdog) != 0u);
    print(serial, "  the early warning ",
          token.ewi_seen ? "FIRED" : "did not fire",
          " on the way down; the counter read ", hex(token.ewi_counter),
          " inside its handler", crlf);
    bench.verdict("with the watchdog ACTIVATED the early-wakeup interrupt "
                  "really is requested - the half letter f cannot stage, "
                  "paid for by a reset that was going to happen anyway",
                  token.ewi_seen != 0u);
    bench.verdict("and it fired at the warning value: the counter it saw was "
                  "0x40 or the 0x3F it was about to become",
                  token.ewi_counter == 0x40u || token.ewi_counter == 0x3Fu);
    bench.verdict("the token crossed all six resets intact",
                  token.magic == token_magic && token.canary == token_canary);

    token.leg = 0;
    token.magic = 0;
    bench.end_letter();
}

// =============================================================================
// j - six more real resets: the deliberate ones and the live window
// =============================================================================

/// The flags of a reset caused by `f`: f itself and the PINRSTF every
/// system reset raises (5.4.24 bit 26, letter i's leg 1), nothing else.
bool alone(uint32_t f) {
    return (boot_flags & ResetFlag::all) == (f | ResetFlag::pin);
}

/// Two seconds of core cycles: every deliberate reset here lands in a
/// few milliseconds, every time-out the legs could fall into is longer.
constexpr uint32_t fallback_cycles = 2u * SysClock::hz;

/// Stamp the elapsed cycles into the token until the reset ends the
/// loop and, past `fallback_cycles`, say so and reset by software, so
/// that a verb that did NOT reset still ends the leg and is judged by the
/// next boot.
[[noreturn]] void stamp_until_reset(uint32_t t0) {
    for (;;) {
        const uint32_t e = Ruler::now() - t0;
        token.elapsed_cycles = e;
        if (e > fallback_cycles) {
            token.fell_back = 1;
            Reset::software();
        }
    }
}

/// Clear what the legs of j bank, before each one.
void bank_j(uint8_t leg) {
    bank(leg);
    token.armed_ok = 0;
    token.returned = 0;
    token.fell_back = 0;
    token.retimed_ok = 0;
    token.refreshes = 0;
    token.returned_cycles = 0;
    token.elapsed_cycles = 0;
}

/// Leg 7: arm() with a SHORT reload, on a watchdog the last reset
/// stopped, LSI off at the call (letter a reads LSION and LSIRDY clear
/// with the RTC domain on LSE): the start key, PR and RLR all wait for
/// the oscillator's first edges, and a reload that crossed before the
/// start's own count began would be counted from the start instead of
/// from the reload arm() performs - which is what the STM32F446's IWDG
/// did with PR and RLR written back to back (docs/stm32f4/reset.md).
///
/// THE RELOAD IS 7 AT /4, 8 counts of 117.6..135.6 us (DS13560 table
/// 46's 29.5..34 kHz): 0.94..1.09 ms. Counted from the start, that
/// reset lands inside arm(), whose crossings (PR and RLR, then WINR)
/// take 1.67 ms after the call at this die's 32.5 kHz. Counted from
/// arm()'s own reload, it lands after arm() has returned true.
[[noreturn]] void leg_iwdg_short() {
    bank_j(7);
    print(serial, "  leg 7: Iwdg::arm() at /4 with a reload of 7, the LSI "
          "stopped, flags cleared first ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    token.lsi_ready = Rcc::lsi_ready() ? 1u : 0u;
    const uint32_t t0 = Ruler::now();
    token.armed_ok = Iwdg::arm(IwdgConfig{.prescaler = IwdgPrescaler::div4,
                                          .reload = 7,
                                          .window = 0x0FFF})
                         ? 1u : 0u;
    token.returned_cycles = Ruler::now() - t0;
    token.returned = 1;
    stamp_until_reset(t0);
}

/// Leg 8: force_reset() on a RUNNING watchdog at the SLOWEST prescaler,
/// where a register's crossing takes the longest (RVU and WVU: five
/// prescaled cycles, 28.4.4 - 39 ms at /256).
[[noreturn]] void leg_iwdg_force_running() {
    bank_j(8);
    print(serial, "  leg 8: Iwdg::force_reset() on a watchdog running at "
          "/256 (a 32 s time-out), flags cleared first ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    token.armed_ok = Iwdg::arm(IwdgConfig{.prescaler = IwdgPrescaler::div256,
                                          .reload = 0x0FFF,
                                          .window = 0x0FFF})
                         ? 1u : 0u;
    const uint32_t t0 = Ruler::now();
    Iwdg::force_reset();
    token.returned_cycles = Ruler::now() - t0;
    token.returned = 1;
    stamp_until_reset(t0);
}

/// Leg 9: force_reset() on a watchdog the last reset stopped.
[[noreturn]] void leg_iwdg_force_stopped() {
    bank_j(9);
    print(serial, "  leg 9: Iwdg::force_reset() on a STOPPED watchdog, "
          "flags cleared first ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    const uint32_t t0 = Ruler::now();
    Iwdg::force_reset();
    token.returned_cycles = Ruler::now() - t0;
    token.returned = 1;
    stamp_until_reset(t0);
}

/// Busy-wait `ms` kernel ticks from `t0`; the tick is the only clock the
/// windows below are planned on.
void until_ms(uint32_t t0, uint32_t ms) {
    while (Ticker::ticks() - t0 < ms) {
    }
}

/// Leg 10: the IWDG's LIVE WINDOW - three legal refreshes, a re-timing
/// of the running watchdog by configure(), a fourth refresh legal only
/// under the NEW timing, and then a refresh made too early.
///
/// THE PLAN, against DS13560 table 46's LSI (29.5..34 kHz: a period of
/// 29.4..33.9 us). arm() writes WINR last, and that write reloads the
/// counter (28.3.2), so each window is counted from the verb's return
/// (the crossing it waits for is the reload). A refresh is a reset
/// while the counter is ABOVE the window, i.e. before RL - WIN counts.
/// - /32, RL 999, WIN 499: a count is 0.941..1.085 ms, the window opens
///   500 counts in (470..542 ms), the time-out is 1000 counts in
///   (941..1085 ms). A refresh 700 ms after the last is legal at every
///   LSI the part may have: 158 ms from the window's slowest opening,
///   241 ms from the fastest time-out.
/// - configure() to /16, RL 999, WIN 499: a count is 0.471..0.542 ms,
///   the window opens at 235..271 ms, the time-out is at 471..542 ms.
///   A refresh 350 ms after configure() returned is legal (79 ms after
///   the slowest opening, 121 ms before the fastest time-out) - and
///   under the OLD timing it would be a reset (its window opens at 470
///   ms at the earliest), so the refresh proves the re-timing landed.
/// - 20 ms after that refresh the counter is at 999 - 37 or above (37
///   counts at the fastest LSI), far above 499: the refresh is a
///   window violation.
[[noreturn]] void leg_iwdg_window() {
    bank_j(10);
    print(serial, "  leg 10: the IWDG with a live window (/32, RL 999, WIN "
          "499), refreshed three times at 700 ms, re-timed to /16 on the "
          "run, refreshed at 350 ms, then at 20 ms ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    token.armed_ok = Iwdg::arm(IwdgConfig{.prescaler = IwdgPrescaler::div32,
                                          .reload = 999,
                                          .window = 499})
                         ? 1u : 0u;
    uint32_t t = Ticker::ticks();
    for (uint8_t k = 0; k < 3u; ++k) {
        until_ms(t, 700u);
        Iwdg::refresh();
        t = Ticker::ticks();
        token.refreshes = static_cast<uint8_t>(token.refreshes + 1u);
    }
    token.retimed_ok = Iwdg::configure(IwdgConfig{.prescaler = IwdgPrescaler::div16,
                                                  .reload = 999,
                                                  .window = 499})
                           ? 1u : 0u;
    t = Ticker::ticks();
    until_ms(t, 350u);
    Iwdg::refresh();
    t = Ticker::ticks();
    token.refreshes = static_cast<uint8_t>(token.refreshes + 1u);
    until_ms(t, 20u);
    const uint32_t t0 = Ruler::now();
    Iwdg::refresh();
    token.returned = 1;
    stamp_until_reset(t0);
}

/// Leg 11: Wwdg::force_reset() - WDGA with T6 clear, 29.3.3's own note -
/// timed from the write.
[[noreturn]] void leg_wwdg_force() {
    bank_j(11);
    print(serial, "  leg 11: Wwdg::force_reset(), flags cleared first ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    Wwdg::bus_clock(true);   // the write lands nowhere with the gate shut
    const uint32_t t0 = Ruler::now();
    Wwdg::force_reset();
    stamp_until_reset(t0);
}

/// Leg 12: the WWDG's early warning as a RECOVERY (29.4's second use):
/// the handler refreshes the counter `ewi_recoveries` times, then lets
/// the next warning run down into the reset.
constexpr uint8_t ewi_recoveries = 5;

[[noreturn]] void leg_wwdg_recovery() {
    bank_j(12);
    token.ewi_seen = 0;
    token.ewi_counter = 0;
    print(serial, "  leg 12: the WWDG activated, its early warning REFRESHING "
          "it five times, then not ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    Wwdg::bus_clock(true);
    Wwdg::clear_flag();
    Nvic::clear_pending(Wwdg::irq());
    Nvic::enable(Wwdg::irq());
    (void)Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div8,
                                     .window = 0x7F,
                                     .early_wakeup = true});
    Wwdg::start(0x7F);
    await_reset("(waiting for five recoveries, then the counter reaching 0x3F)");
}

void tj_resets() {
    report_boot();
    bench.verdict("no panic record is pending on a clean start", !boot_record);
    leg_iwdg_short();
}

/// The boots of letter j, as ti_resume() is letter i's.
void tj_resume() {
    bench.resume_letter('j', token.pass, token.fail);

    const uint8_t leg = token.leg;
    print(serial, crlf, "j (continued after reset ", leg - 6u, " of 6)", crlf);
    report_boot();
    const uint32_t ret_us = cycles_to_us(token.returned_cycles);
    const uint32_t us = cycles_to_us(token.elapsed_cycles);

    if (leg == 7) {
        print(serial, "  LSIRDY was ", token.lsi_ready, " at the call", crlf);
        print(serial, "  arm() ", token.returned != 0u ? "returned " : "never returned",
              token.returned != 0u ? (token.armed_ok != 0u ? "true" : "false") : "",
              " after ", ret_us, " us; the reset came ", us, " us after the call", crlf);
        bench.verdict("the short arm() resets the device through the IWDG, "
                      "and through nothing else",
                      alone(ResetFlag::independent_watchdog));
        bench.verdict("arm() came back, and true, before its own time-out: the "
                      "reload was not in force before the start's count",
                      token.returned != 0u && token.armed_ok != 0u);
        bench.verdict("and the reset came after it returned",
                      token.elapsed_cycles > token.returned_cycles);
        // THE BOUND. Measured at this die's 32.5 kHz (letter i's leg 2):
        // 3.14 ms from the call - the IWDG's clock, PR and RLR crossing
        // (0.93 ms), WINR's crossing (0.73 ms), the closing refresh's
        // (about 4 prescaled cycles) and the 8 counts. Every term is a
        // count of LSI cycles bar the start, so at the slowest LSI the
        // part may have (29.5 kHz) the chain is 3.14 x 32.5 / 29.5 = 3.46
        // ms; 4 ms is that and the polling's slack, and the 512 ms of the
        // reset setting is a hundred times further.
        bench.verdict("and it lands inside the 4 ms the slowest LSI allows, "
                      "not the 512 ms of the reset setting",
                      token.elapsed_cycles != 0u && us < 4000u);
        leg_iwdg_force_running();
    }

    if (leg == 8) {
        print(serial, "  arm() answered ", token.armed_ok != 0u ? "true" : "false",
              "; force_reset() returned after ", ret_us, " us; the reset came ",
              us, " us after the call",
              token.fell_back != 0u ? " - BY THE FALLBACK, not the watchdog" : "",
              crlf);
        bench.verdict("arm() at /256 reported its configuration landed",
                      token.armed_ok != 0u);
        bench.verdict("force_reset() on a running watchdog resets the device "
                      "through the IWDG, and through nothing else",
                      alone(ResetFlag::independent_watchdog) && token.fell_back == 0u);
        // THE BOUND at /256 and the slowest LSI: WINR's crossing, five
        // prescaled cycles (28.4.4: 5 x 256 x 33.9 us = 43.4 ms), the
        // refresh's own crossing and comparison (one prescaled cycle
        // more, 8.7 ms) - 52 ms; 60 ms against the 32 s time-out.
        bench.verdict("and lands inside the 60 ms the slowest LSI allows at "
                      "/256, not the 32 s time-out",
                      token.elapsed_cycles != 0u && us < 60'000u);
        leg_iwdg_force_stopped();
    }

    if (leg == 9) {
        print(serial, "  force_reset() returned after ", ret_us,
              " us; the reset came ", us, " us after the call",
              token.fell_back != 0u ? " - BY THE FALLBACK, not the watchdog" : "",
              crlf);
        bench.verdict("force_reset() on a STOPPED watchdog resets the device "
                      "through the IWDG, and through nothing else",
                      alone(ResetFlag::independent_watchdog) && token.fell_back == 0u);
        // THE BOUND, the reset setting's /4 at the slowest LSI: the start
        // (130 us), WINR's crossing (5 prescaled cycles, 678 us), the
        // refresh's (one prescaled cycle more, 136 us) - 0.94 ms; 2 ms
        // against the 512 ms time-out of the reset setting.
        bench.verdict("and lands inside the 2 ms the slowest LSI allows, not "
                      "the 512 ms time-out of the reset setting",
                      token.elapsed_cycles != 0u && us < 2000u);
        leg_iwdg_window();
    }

    if (leg == 10) {
        print(serial, "  arm() answered ", token.armed_ok != 0u ? "true" : "false",
              ", configure() on the running watchdog ",
              token.retimed_ok != 0u ? "true" : "false", "; ", token.refreshes,
              " legal refreshes; the early refresh reset the device ", us,
              " us after it", crlf);
        bench.verdict("arm() with a live window reported its configuration landed",
                      token.armed_ok != 0u);
        bench.verdict("three refreshes inside the window and one under the new "
                      "timing were legal: none of them reset the device",
                      token.refreshes == 4u);
        bench.verdict("configure() re-timed the RUNNING watchdog, and true "
                      "(the fourth refresh, at 350 ms, is a reset under the old "
                      "timing)",
                      token.retimed_ok != 0u);
        bench.verdict("the refresh made ABOVE the window resets the device "
                      "through the IWDG, and through nothing else",
                      token.returned != 0u && alone(ResetFlag::independent_watchdog));
        // THE BOUND: the key's crossing (no figure in 28.4; the
        // registers' five prescaled cycles taken for it, 5 x 16 x 33.9 us
        // = 2.71 ms at the slowest LSI) and one prescaled cycle for the
        // comparison (0.54 ms) - 3.25 ms; 4 ms, against the 450 ms the
        // time-out would still take.
        bench.verdict("and at once - inside the 4 ms the slowest LSI allows, not "
                      "the time-out",
                      token.elapsed_cycles != 0u && us < 4000u);
        leg_wwdg_force();
    }

    if (leg == 11) {
        const uint32_t cyc = token.elapsed_cycles;
        // One step of the counter at /1 is 4096 PCLK cycles; PCLK is the
        // core clock here (APB at /1), so 4096 core cycles.
        constexpr uint32_t step_cycles = 4096u;
        print(serial, "  the WWDG reset came ", cyc, " core cycles after the write",
              cyc == 0u ? " (before the first store of the loop after it)" : "",
              "; one counter step at /1 is ", step_cycles, crlf);
        bench.verdict("Wwdg::force_reset() resets the device through the WWDG, "
                      "and through nothing else",
                      alone(ResetFlag::window_watchdog));
        bench.verdict("and at once - inside one counter step, so the reset is "
                      "T6 written clear (29.3.3) and not a count running down",
                      cyc < step_cycles);
        leg_wwdg_recovery();
    }

    // leg 12: the last boot.
    print(serial, "  the early warning refreshed the counter ", token.refreshes,
          " times; the last warning saw ", hex(token.ewi_counter), crlf);
    bench.verdict("a WWDG left to run down after its recoveries resets the device "
                  "through the WWDG, and through nothing else",
                  alone(ResetFlag::window_watchdog));
    bench.verdict("THE EARLY WARNING RECOVERED IT: five refreshes from the "
                  "handler kept the device running (29.4), and the sixth "
                  "warning, left alone, ended it",
                  token.refreshes == ewi_recoveries && token.ewi_seen != 0u);
    bench.verdict("the token crossed all six resets intact",
                  token.magic == token_magic && token.canary == token_canary);

    token.leg = 0;
    token.magic = 0;
    bench.end_letter();
}

// =============================================================================
// The menu
// =============================================================================
// =============================================================================
// l - a dead clock source waited for under a running watchdog (by name)
// =============================================================================
//
// THE STAGE: the LSE stopped and put in bypass (LSEBYP, written with the
// oscillator off, 5.4.23) with nothing driving OSC32_IN - a crystal on the
// pin drives no digital clock, so LSERDY never rises - then
// RtcDomain::lse_wait_ready() at its default bound, 2 000 000 polls. A poll
// is a load of RCC_BDCR, the call into the watchdog's serve() with its IWDG
// key store, and the loop's compare and branch: six cycles at the fewest on
// the Cortex-M0+, so the polls alone last 2e6 x 6 / 64 MHz = 187 ms or more.
// Leg 20: the IWDG at /4, RL 79, no window: 80 periods of LSI / 4, 9.4 to
// 10.9 ms over DS13560 table 46's 29.5..34 kHz. The wait, timed on the
// ruler, outlasting 10.9 ms - its longest period - was served; it answers
// not ready, and the watchdog, which nothing in software stops (RM0444
// 28.3.1), resets the part after it.
// Leg 21: the WWDG at /8, W = 0x50, started at T = 0x7F: a step is 4096 x 8
// PCLK cycles, 512 us at 64 MHz, so 0x7F to 0x3F is 64 steps, 32.8 ms, under
// the polls' 187 ms. The windowed WWDG is not refreshed: the wait ends once
// T has fallen half the way to 0x40 - 0x5F from 0x7F, 32 steps, 16.4 ms,
// inside the polls' time - and the program then refreshes inside its window
// before leaving it to bite.
// Leg 22: the IWDG armed WITH A WINDOW (/4, RL 0x7FF, WIN 0x400; its update
// waited for so that WINR reads what was written): no refresh can be
// placed, so the wait asks its source once and answers not ready at once -
// judged under 200 us, the constructor's few register reads, against the
// polls' 187 ms - and the IWDG resets the part 0x800 periods after its arm
// (278 ms at the LSI's floor), never refreshed.
// Without stm32g0/watchdog_wait.hpp legs 20 and 21 reset inside the wait (no
// wait_done) and leg 22's wait lasts the polls out. Each leg banks what the
// wait did in the token before the reset; the next boot judges. Every resume
// puts the LSE back on its crystal, bypass off.

constexpr uint8_t source_leg_first = 20;
constexpr uint8_t source_leg_last = 22;
constexpr IwdgConfig source_iwdg{.prescaler = IwdgPrescaler::div4, .reload = 79};
constexpr uint32_t source_iwdg_longest_us = 10'900;   // 80 x 4 / 29.5 kHz
constexpr IwdgConfig source_iwdg_window{.prescaler = IwdgPrescaler::div4, .reload = 0x7FF, .window = 0x400};

/// The LSE taken off its crystal and put in bypass with nothing on the pin.
/// False when the stage did not take.
bool lse_bypassed_dead() {
    RtcDomain::unlock(true);
    RtcDomain::lse_enable(false);
    const bool fell = brio::wait_until<Ruler>([] { return !RtcDomain::lse_ready(); }, 10'000);
    const bool bypass = fell && RtcDomain::lse_bypass(true);
    RtcDomain::lse_enable(true);
    return bypass && !RtcDomain::lse_ready();
}

/// The LSE back on its crystal, bypass off.
void lse_restore() {
    RtcDomain::unlock(true);
    RtcDomain::lse_enable(false);
    (void)brio::wait_until<Ruler>([] { return !RtcDomain::lse_ready(); }, 10'000);
    (void)RtcDomain::lse_bypass(false);
    RtcDomain::lse_enable(true);
}

void timed_lse_wait() {
    token.wait_done = 0;
    token.wait_answer = 0;
    token.wait_us = 0;
    const uint32_t t0 = Ruler::now();
    const bool ready = RtcDomain::lse_wait_ready();
    token.wait_us = cycles_to_us(Ruler::now() - t0);
    token.wait_answer = ready ? 1u : 0u;
    token.wait_done = 1u;
}

[[noreturn]] void leg_source_iwdg() {
    bank(20);
    print(serial, "  leg 20: the IWDG at /4, RL 79 (9.4..10.9 ms), then the LSE's wait with nothing on "
          "OSC32_IN ...", crlf);
    declare();
    Reset::clear_flags();
    const bool dead = lse_bypassed_dead();
    const bool armed = Iwdg::arm(source_iwdg);
    token.stage_ok = dead && armed ? 1u : 0u;
    timed_lse_wait();
    for (;;) {
        // nothing refreshes it from here: its reset is the leg's
    }
}

[[noreturn]] void leg_source_wwdg() {
    bank(21);
    token.wwdg_served = 0;
    print(serial, "  leg 21: the WWDG at /8, W = 0x50, from 0x7F (32.8 ms), then the LSE's wait with "
          "nothing on OSC32_IN ...", crlf);
    declare();
    Reset::clear_flags();
    const bool dead = lse_bypassed_dead();
    Wwdg::bus_clock(true);
    const bool configured = Wwdg::configure(WwdgConfig{.prescaler = WwdgPrescaler::div8, .window = 0x50});
    Wwdg::start(0x7F);
    token.stage_ok = dead && configured ? 1u : 0u;
    token.wwdg_t0 = Wwdg::counter();
    timed_lse_wait();
    token.wwdg_t_after = Wwdg::counter();
    // The program's own refresh, inside its window: T at or below 0x50,
    // 15 steps (7.7 ms) after the mark at the most.
    if (brio::wait_until<Ruler>([] { return Wwdg::counter() <= 0x50u; }, 20'000)) {
        Wwdg::refresh(0x7F);
        token.wwdg_served = Wwdg::counter() > 0x70u ? 1u : 0u;
    }
    for (;;) {
        // nothing refreshes it from here: its reset is the leg's
    }
}

[[noreturn]] void leg_source_iwdg_window() {
    bank(22);
    print(serial, "  leg 22: the IWDG at /4, RL 0x7FF, WIN 0x400, then the LSE's wait with nothing on "
          "OSC32_IN ...", crlf);
    declare();
    Reset::clear_flags();
    const bool dead = lse_bypassed_dead();
    const bool armed = Iwdg::arm(source_iwdg_window);
    // WINR and RLR read what was written once their update has crossed into
    // the LSI's domain: a few LSI periods, 1 ms is ample.
    const bool updated = brio::wait_until<Ruler>([] { return !Iwdg::busy(); }, 1'000);
    token.stage_ok = dead && armed && updated ? 1u : 0u;
    timed_lse_wait();
    for (;;) {
        // nothing refreshes it from here: its reset is the leg's
    }
}

void tl_sources() {
    report_boot();
    bench.verdict("this boot names a reset source", (boot_flags & ResetFlag::all) != 0u);
    leg_source_iwdg();
}

/// Letter l after each of its resets.
void tl_resume() {
    bench.resume_letter('l', token.pass, token.fail);
    const uint8_t leg = token.leg;
    print(serial, crlf, "l (continued after reset ", static_cast<uint8_t>(leg - 19u), " of 3)", crlf);
    report_boot();
    lse_restore();
    bench.verdict("the token crossed the reset intact", token.canary == token_canary);
    bench.verdict("the stage: the watchdog armed and the LSE put in bypass with no clock", token.stage_ok != 0u);
    print(serial, "  the wait ", token.wait_done != 0u ? "returned" : "DID NOT RETURN", ", answering ",
          token.wait_answer != 0u ? "ready" : "not ready", ", after ", token.wait_us, " us", crlf);
    if (leg == 20) {
        bench.verdict("THE LSE'S WAIT RETURNED UNDER A RUNNING IWDG: the watchdog was served through a wait "
                      "longer than its longest period (10.9 ms), the reset came after",
                      token.wait_done != 0u && token.wait_us > source_iwdg_longest_us &&
                          (boot_flags & ResetFlag::independent_watchdog) != 0u);
        bench.verdict("and the wait answered not ready: the fallback is the caller's",
                      token.wait_done != 0u && token.wait_answer == 0u);
        leg_source_wwdg();
    }
    if (leg == 21) {
        // The mark the wait ends at is computed from the counter it read on
        // entry: token.wwdg_t0 or the step after it (a step is 32768 cycles;
        // the two reads are cycles apart). T0 0x7F gives 0x5F, 0x7E gives
        // 0x5F. The return is seen at the mark or a step under it: a poll
        // takes tens of cycles.
        const auto mark_of = [](uint8_t t) { return static_cast<uint8_t>(0x40u + (t - 0x40u) / 2u); };
        const uint8_t hi = mark_of(token.wwdg_t0);
        const uint8_t lo = static_cast<uint8_t>(mark_of(static_cast<uint8_t>(token.wwdg_t0 - 1u)) - 1u);
        print(serial, "  the wait returned at T = ", hex(token.wwdg_t_after), " (entered at ", hex(token.wwdg_t0),
              "; the mark ", hex(hi), "), the program's refresh ", token.wwdg_served != 0u ? "made" : "NOT made",
              crlf);
        bench.verdict("THE LSE'S WAIT RETURNED UNDER A WINDOWED WWDG, refreshing nothing: it ended at half the "
                      "counter's way to 0x40",
                      token.wait_done != 0u && token.wait_answer == 0u && token.wwdg_t_after <= hi &&
                          token.wwdg_t_after >= lo);
        bench.verdict("and the program served its own window after it; the reset came when it stopped",
                      token.wwdg_served != 0u && (boot_flags & ResetFlag::window_watchdog) != 0u);
        leg_source_iwdg_window();
    }
    if (leg == 22) {
        bench.verdict("THE LSE'S WAIT UNDER A WINDOWED IWDG answered not ready at once (under 200 us): no "
                      "refresh can be placed, so none was tried",
                      token.wait_done != 0u && token.wait_answer == 0u && token.wait_us < 200u);
        bench.verdict("and the IWDG, never refreshed, reset the part after it",
                      (boot_flags & ResetFlag::independent_watchdog) != 0u);
        token.leg = 0;
        token.magic = 0;
        bench.end_letter();
    }
}

void banner() {
    print(serial, crlf, "test_stm32_platform - the G0 platform + reset "
          "(RM0444 5.1/5.4.24, ch. 28, ch. 29), clk=", SysClock::hz, " Hz",
          crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
//
// An unbound vector here is a SILENT death - the crt's default handler
// is a spin loop - so every line this suite can raise is bound.
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Serial::isr(); }

/// The tick, with two stamps of SysTick's VAL - letter w's split of an
/// edge's way back to the loop into entry, body and exit. Each is one
/// load and one store; every other letter only sees them as time.
extern "C" void SysTick_Handler() {
    tick_entry = SysTick->VAL;
    brio::Ticker::tick();
    tick_exit = SysTick->VAL;
}

/// Letter w's rescue and clock: TIM2's update, counted.
extern "C" void TIM2_IRQHandler() {
    Rescue::clear_flags(Rescue::update_flag);
    rescue_periods = rescue_periods + 1u;
}

/// Letter w's placed edge and letter k's pending line: TIM14, its count
/// stamped first, the compare's interrupt closed so that one edge is one
/// entry (a pend from the NVIC alone takes the same path).
extern "C" void TIM14_IRQHandler() {
    edge_entry = Edge::count();
    Edge::interrupts(Edge::compare_interrupt(0), false);
    Edge::clear_flags(Edge::compare_flag(0));
    edge_hits = edge_hits + 1u;
}

extern "C" void WWDG_IRQHandler() {
    const uint8_t t = brio::Wwdg::counter();
    if (brio::Wwdg::isr()) {
        ewi_cycles = Ruler::now();
        ewi_count = static_cast<uint16_t>(ewi_count + 1);
        if (token.magic == token_magic && token.leg == 6) {
            token.ewi_seen = 1;
            token.ewi_counter = t;
        }
        // Letter j's twelfth leg: the warning as a recovery (29.4) -
        // refreshed inside the window (W = 0x7F, the counter at 0x40)
        // five times, then left to run down.
        if (token.magic == token_magic && token.leg == 12) {
            token.ewi_seen = 1;
            token.ewi_counter = t;
            if (token.refreshes < ewi_recoveries) {
                brio::Wwdg::refresh();
                token.refreshes = static_cast<uint8_t>(token.refreshes + 1u);
            }
        }
    }
}

/// Letter n's two lines: FLASH logs its entry and exit and, on request,
/// pends I2C1 from inside itself and gives it time to preempt.
extern "C" void FLASH_IRQHandler() {
    prio_note(log_flash_in);
    if (flash_pends_i2c) {
        brio::Nvic::set_pending(I2C1_IRQn);
        for (volatile uint8_t i = 0; i < 20u; i = static_cast<uint8_t>(i + 1u)) {
        }
    }
    prio_note(log_flash_out);
}
extern "C" void I2C1_IRQHandler() { prio_note(log_i2c); }

/// The whole point of stm32g0/reset.hpp's fault body: a crash becomes a
/// note the next boot can read, instead of a spin nobody sees.
extern "C" void HardFault_Handler() {
    brio::hard_fault_reset<brio::Stm32g0Platform<>>(token.context);
}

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
    // Sampled FIRST: the flags are not cleared by reading, but the panic
    // record is fetch-and-clear and must be taken exactly once.
    boot_flags = brio::Reset::flags();
    boot_record = brio::take_panic_record<brio::Stm32g0Platform<>>();

    // NOTHING FEEDS ANYTHING HERE, and that is a MEASUREMENT and not an
    // oversight: RM0444 28.3.1 says the IWDG "cannot be stopped except
    // upon a reset", and letter i's second leg is where this suite
    // proves the last four words literal - the reset it causes stops
    // it. (The widespread STM32 lore would have this board
    // reboot-looping from then on.)
    boot_lsi_forced = brio::Rcc::lsi_ready() && !brio::Rcc::lsi_enabled();

    const bool clock_ok = SysClock::init();
    // The DBGMCU is an APB peripheral with an enable bit of its own, and
    // it is CLEAR AT RESET: without it the two watchdogs' freeze bits do
    // not take a store (5.2.17): without this line letters e and f
    // measure a peripheral that never heard them.
    brio::Rcc::apb1_clock(RCC_APBENR1_DBGEN, true);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);

    brio::enable_interrupts();

    bench.letter('a', "the boot story: the flags as the history they are",
                 ta_boot);
    bench.letter('b', "the critical section and the idle hook", tb_critical);
    bench.letter('c', "the SysTick timebase and its VAL arithmetic", tc_ticker);
    bench.letter('d', "delay_us on the SysTick counter", td_delay);
    bench.letter('e', "the IWDG, never started", te_iwdg);
    bench.letter('f', "the WWDG, never activated", tf_wwdg);
    bench.letter('w', "the idle hook against an interrupt's edge, placed to the cycle", tw_edge);
    bench.letter('k', "the kernel's turn: how many per interrupt, what one costs", tk_turns);
    bench.letter('n', "the NVIC's priorities: order and preemption", tn_priorities);
    bench.letter('i', "SIX REAL RESETS (reboots the board)", ti_resets, false);
    bench.letter('j', "SIX MORE REAL RESETS: the deliberate ones, the IWDG's "
                 "window (reboots the board)", tj_resets, false);
    bench.letter('l', "THREE MORE REAL RESETS: a dead LSE waited for under the IWDG, a windowed WWDG and a "
                 "windowed IWDG (reboots the board)", tl_sources, false);
    bench.letter('t', "the runtime's seven functions at every alignment (rt/rt.cpp)", tt_runtime);

    // A pending token means a leg of letter i or j is waiting to be
    // judged: resume it instead of printing a banner nobody asked for -
    // only after the reset the leg declared; a token found after a hang
    // and a reflash that kept the RAM is dropped, and the first letter
    // run reports the hang.
    const bool source_leg = token.leg >= source_leg_first && token.leg <= source_leg_last;
    if (token.magic == token_magic && token.leg != 0 &&
        !bench.resumes(source_leg ? 'l' : token.leg >= 7u ? 'j' : 'i')) {
        token.magic = 0;
        token.leg = 0;
    }
    if (serial_ok && token.magic == token_magic && token.leg != 0) {
        if (source_leg) {
            tl_resume();
        } else if (token.leg >= 7u) {
            tj_resume();
        } else {
            ti_resume();
        }
        bench.prompt();
    } else if (serial_ok) {
        const auto idcode = brio::DeviceIdcode::read();
        brio::print(serial, brio::crlf, "part DEV_ID ", brio::hex(idcode.dev_id),
              " REV_ID ", brio::hex(idcode.rev_id), brio::crlf);
        brio::print(serial, brio::crlf, "boot: clk=",
                    clock_ok ? "PLL64" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", " flags=",
                    brio::hex(boot_flags), crlf);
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
