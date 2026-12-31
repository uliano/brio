// test_stm32_platform - the reference bench suite for the STM32G0's
// PLATFORM: the running half (the PRIMASK critical section, the idle
// hook, the SysTick timebase) and the failing half - stm32g0/reset.hpp
// (the RCC's reset flags, the panic breadcrumb across a real reset, the
// waits that serve a running watchdog) and stm32g0/delay.hpp (the
// microsecond busy-wait). The two watchdogs themselves are judged by
// test_st_iwdg_v1 and test_st_wwdg_v1.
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
//      they are, PINRSTF seen for what it is (a catch-all), and whether
//      the oscillator stands forced
//   b  the critical section: PRIMASK saved and restored, nesting, and
//      the idle hook returning on the tick
//   c  the SysTick timebase: ticks/millis/secs/now coherence, and the
//      VAL-delta accumulation that delay.hpp is built on checked
//      against the interrupt count
//   d  delay_us: at least, never early, the cap, the no-Ticker refusal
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
//   i  (by name only) FIVE REAL RESETS. This letter reboots the board
//      once per leg and resumes from a .noinit token, so it is NOT in
//      `z`: `z` has to be one console session a tool can judge from a
//      single capture. Run it with
//          brio run <board> i --app test_stm32_platform
//                  --expect="->" --timeout 120
//      Legs: a software reset; the IWDG's reset with the flags left
//      standing, so that they accumulate; the WWDG's with the flags
//      cleared first, so that they do not; a panic through
//      ResetReporter; and a deliberate HardFault through
//      hard_fault_reset().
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
// NOTHING IN `z` STARTS A WATCHDOG: starting either is one-way in software
// (RM0444 28.3.1, 29.3.2). Letters i and l start them on legs that are about
// to be reset by them.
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
// i - five real resets (outside z: it reboots the board)
// =============================================================================

/// Bank a leg: what the next boot resumes it with.
void bank(uint8_t leg) {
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

/// Leg 2: the IWDG's reset, the flags deliberately NOT cleared, so the
/// next boot is where the accumulation question is settled.
[[noreturn]] void leg_iwdg() {
    bank(2);
    print(serial, "  leg 2: Iwdg::force_reset(), flags left standing ...", crlf);
    declare();
    (void)Iwdg::force_reset();
    await_reset("(waiting for the watchdog)");
}

/// Leg 3: the WWDG's reset, with the flags cleared first, so the next
/// boot also proves RMVF really took the previous ones down.
[[noreturn]] void leg_wwdg() {
    bank(3);
    print(serial, "  leg 3: Wwdg::force_reset(), flags cleared first ...", crlf);
    declare();
    Reset::clear_flags();
    token.flags_before = 0;
    Wwdg::bus_clock(true);
    Wwdg::force_reset();
    await_reset("(waiting for the watchdog)");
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

void ti_resets() {
    report_boot();
    bench.verdict("this boot names a reset source",
                  (boot_flags & ResetFlag::all) != 0u);
    bench.verdict("no panic record is pending on a clean start", !boot_record);
    leg_software();
}

/// Everything after a reset. Called from main() instead of the banner,
/// and it either starts the next leg (never returning) or closes the
/// letter.
void ti_resume() {
    bench.resume_letter('i', token.pass, token.fail);

    const uint8_t leg = token.leg;
    print(serial, crlf, "i (continued after reset ", leg, " of 5)", crlf);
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
        bench.verdict("Iwdg::force_reset() raises IWDGRSTF",
                      (boot_flags & ResetFlag::independent_watchdog) != 0u);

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
        leg_wwdg();
    }

    if (leg == 3) {
        bench.verdict("Wwdg::force_reset() raises WWDGRSTF",
                      (boot_flags & ResetFlag::window_watchdog) != 0u);
        bench.verdict("RMVF really took the earlier flags down: neither "
                      "SFTRSTF nor IWDGRSTF is standing",
                      (boot_flags & (ResetFlag::software |
                                     ResetFlag::independent_watchdog)) == 0u);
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
    }

    bench.verdict("the token crossed all five resets intact",
                  token.magic == token_magic && token.canary == token_canary);

    token.leg = 0;
    token.magic = 0;
    bench.end_letter();
}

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
          "(RM0444 5.1/5.4.24), clk=", SysClock::hz, " Hz",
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

    boot_lsi_forced = brio::Rcc::lsi_ready() && !brio::Rcc::lsi_enabled();

    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);

    brio::enable_interrupts();

    bench.letter('a', "the boot story: the flags as the history they are",
                 ta_boot);
    bench.letter('b', "the critical section and the idle hook", tb_critical);
    bench.letter('c', "the SysTick timebase and its VAL arithmetic", tc_ticker);
    bench.letter('d', "delay_us on the SysTick counter", td_delay);
    bench.letter('w', "the idle hook against an interrupt's edge, placed to the cycle", tw_edge);
    bench.letter('k', "the kernel's turn: how many per interrupt, what one costs", tk_turns);
    bench.letter('n', "the NVIC's priorities: order and preemption", tn_priorities);
    bench.letter('i', "FIVE REAL RESETS (reboots the board)", ti_resets, false);
    bench.letter('l', "THREE MORE REAL RESETS: a dead LSE waited for under the IWDG, a windowed WWDG and a "
                 "windowed IWDG (reboots the board)", tl_sources, false);
    bench.letter('t', "the runtime's seven functions at every alignment (rt/rt.cpp)", tt_runtime);

    // A pending token means a leg of letter i or l is waiting to be
    // judged: resume it instead of printing a banner nobody asked for -
    // only after the reset the leg declared; a token found after a hang
    // and a reflash that kept the RAM is dropped, and the first letter
    // run reports the hang.
    const bool source_leg = token.leg >= source_leg_first && token.leg <= source_leg_last;
    if (token.magic == token_magic && token.leg != 0 &&
        !bench.resumes(source_leg ? 'l' : 'i')) {
        token.magic = 0;
        token.leg = 0;
    }
    if (serial_ok && token.magic == token_magic && token.leg != 0) {
        if (source_leg) {
            tl_resume();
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
