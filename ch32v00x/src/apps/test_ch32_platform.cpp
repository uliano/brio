// test_ch32_platform - the reference bench suite for the CH32V00x's
// PLATFORM: the running half (the mstatus.MIE critical section, the
// WFE-shaped idle hook, the STK timebase, delay_us on its counter, the
// interrupt round trip and what the hardware prologue buys it) and the
// failing half - ch32v00x/reset.hpp (the reset flags as the history they
// are, the software reset, the panic breadcrumb across a real reset,
// the fault vector's own record).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The console is the WCH-Link's own serial (USART1 on
// PD5/PD6) and every clock this suite measures is inside the chip. The
// LED on PC0 is left undriven, so it stays dark.
//
// What is exercised, letter by letter:
//   a  the boot story: RCC_RSTSCKR read as the ACCUMULATING history it
//      is, PINRSTF naming the pin alone (this family's flag is NOT the
//      STM32's catch-all: a software reset leaves SFTRSTF standing
//      without it), and take_flags() leaving the register clean
//   b  the critical section: mstatus.MIE saved and restored, nesting,
//      and the idle hook - a WFE, not a WFI, on this core - returning on
//      the tick with interrupts enabled
//   c  the STK timebase: ticks/millis/secs/now coherence, the compare
//      the ticker programmed, and the CNT-delta accumulation delay.hpp
//      is built on checked against the interrupt count over 200 wraps
//   d  delay_us: at least, never early, the cap, the refusal
//   e  THE INTERRUPT ROUND TRIP, in HCLK cycles on the STK counter: a
//      line raised by hand (the software interrupt, PFIC IPSR) with the
//      cycle count read at the raise, at the handler's first and last
//      statements, and when the raiser sees the handler done. Entry,
//      body, exit and the whole trip are what the hardware
//      prologue/epilogue is worth: the image says which way it was
//      built (CH32V00X_HPE), and the same letter on both builds is the
//      measurement the project's default rests on.
//
//   w  THE IDLE HOOK AGAINST THE TICK'S EDGE, PLACED TO THE CYCLE: with
//      the STK running as the timebase, its CNT written so the compare
//      comes D cycles later, D = 0..399, then the kernel's own shape - a
//      masked check, idle(), until one tick (and, a second pass, two) -
//      with the core's event latch set and clear by hand before each
//      try. The edge so walks across every instruction of the idle path
//      and of the loop around it, the sleep entry included. TIM2 at
//      1 MHz is the clock of each try and its RESCUE: a try that takes
//      its 50 ms period is a wake idle() lost for good, and one that
//      ends a whole tick period late is a wake lost until the next tick
//      (the bound: 250 us for one tick, 1250 us for two). The writes to
//      CNT shorten
//      the ticks they land in, so kernel time runs fast during the
//      letter. Prints the cycles from the edge to the caller's loop for
//      an edge that finds the core asleep, and what an idle() costs
//      when the latch makes it return at once. THE NET: the letter arms
//      the IWDG (about 256 ms) and the tick's handler feeds it from then
//      on, so a sleep entry that WEDGES the core - which the rescue
//      cannot end, measured on the CH32V003's V2A (docs/ch32v00x/
//      platform.md) - reboots the board instead of needing a hand; the
//      letter then never prints its tally, and the boot's flags say
//      IWDGRSTF.
//   k  THE KERNEL'S TURN: a Tenuto pack of three quiet AOs, two with a
//      periodic time event, turned as Tenuto::run() turns it over 100
//      ticks with the tick the only interrupt - one turn per tick when
//      idle() consumes the latch its wake left, two when it does not -
//      and what one quiet turn costs when the latch makes its idle()
//      return at once: the turn an interrupt would cost twice over.
//   i  (by name only) THREE REAL RESETS. This letter reboots the board
//      once per leg and resumes from a .noinit token, so it is NOT in
//      `z`: `z` has to be one console session a tool can judge from a
//      single capture. Run it with
//          brio run <board> i --app test_ch32_platform --expect="->" --timeout 60
//      Legs: a software reset (SFTRSTF at the next boot), a panic through
//      ResetReporter (the breadcrumb read back), and a deliberate fault
//      through ebreak with no debugger attached (the fault vector's
//      own record, kernel_fault).
//   u  THE CONSOLE'S USART HANDLER'S ROUND TRIP, the larger case of
//      letter e: its vector - the transport's isr() between two stamps -
//      raised by hand with nothing for it to do; the same letter on both
//      builds is what the hardware prologue buys a handler a program keeps
//   t  the runtime's seven functions (rt/rt.cpp) over every alignment,
//      length and overlap: rt/selftest.hpp's cases, the host suite's own,
//      against the symbols this image links - in `z`
//
// build: boards = v006k8,v006f8,v003f4
// build: groups = abcdeiw,ktu
// (on the CH32V003 the suite is two images, test_ch32_platform-1 and -2:
// whole it is over the part's 15 KB; `i` runs as
// `--app test_ch32_platform-1` there)
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "ch32v00x/clock.hpp"
#include "ch32v00x/delay.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "ch32v00x/platform.hpp"
#include "ch32v00x/reset.hpp"
#include "ch32v00x/ticker.hpp"
#include "ch32v00x/tim.hpp"
#include "ch32v00x/usart.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/panic.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"
#include "util/test_wait.hpp"
#include "rt/selftest.hpp"

using P = brio::Ch32v00xPlatform<>;
using SysClock = brio::Clock<brio::ClockSource::pll, 48'000'000>;
constexpr SysClock clock;

// ---------------------------------------------------------------------------
// The token letter i lives in: .noinit, so the crt neither loads nor
// zeroes it, and inline because the platform's own breadcrumb is a
// static inline member in the same section (gcc gives both a COMDAT
// group; a plain definition next to them fails the link with a section
// type conflict). Its magic word is not decoration: nothing promises
// SRAM across a reset, so every read of this object is guarded.
// ---------------------------------------------------------------------------
inline constexpr uint16_t token_magic = 0x5A06;

struct Token {
    uint16_t magic;
    uint8_t leg;        ///< which reset we are waiting for (0 = none pending)
    uint8_t code;       ///< the PanicCode written before the reset
    uint8_t context;    ///< its context byte
    uint16_t pass;      ///< letter i's tally so far
    uint16_t fail;
    uint32_t flags_before;
};
[[gnu::section(".noinit")]] inline volatile Token token;

namespace {

using namespace brio;

using Serial = Uart<1, P>;
constexpr Serial serial;

TestBench<Serial> bench;

// What this boot was told, sampled once in main() before anything can
// disturb it.
uint32_t boot_flags = 0;
std::optional<PanicRecord> boot_record;
// True when this boot is the one letter i's last leg ended in: the fault
// vector's record is then pending at it by design, for every run of `z`
// until the next reset.
bool boot_after_fault_leg = false;

// The STK counter as a cycle counter: it runs at HCLK and reloads every
// tick, so two readings less than a tick apart are a cycle count with
// the reload folded in. It is these letters' instrument, not a wait: a
// single load, cheap enough to stamp inside a handler and to sit in the
// measured cycles of e, u, k and w, and it keeps counting under a mask,
// where the tick count - and Ruler below - stops (b's masked window).
uint32_t cycles_now() { return stk()->CNT; }
uint32_t cycles_between(uint32_t from, uint32_t to) {
    const uint32_t period = stk()->CMP + 1u;
    return to >= from ? to - from : to + period - from;
}

// The ruler of the suite's time-outs (util/test_wait.hpp): the ticker's
// composed cycle count, valid while the tick runs.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

/// Every console byte off the wire, bounded (util/test_wait.hpp);
/// false when the console did not go idle within 200 ms.
bool console_drain() { return brio::console_drain<Ruler, Serial>(); }

// ---------------------------------------------------------------------------
// a - the boot story
// ---------------------------------------------------------------------------
void ta_boot() {
    print(serial, "  RSTSCKR flags at boot: ", hex(boot_flags), crlf);
    print(serial, "    power=", (boot_flags & ResetFlag::power) != 0u,
          " pin=", (boot_flags & ResetFlag::pin) != 0u,
          " software=", (boot_flags & ResetFlag::software) != 0u,
          " iwdg=", (boot_flags & ResetFlag::independent_watchdog) != 0u,
          " wwdg=", (boot_flags & ResetFlag::window_watchdog) != 0u, crlf);
    bench.verdict("some reset flag is standing at boot (they accumulate "
                  "until RMVF, and a power-on sets PORRSTF)",
                  boot_flags != 0u);
    // The board arrives here from the probe's post-programming reset,
    // which is a system reset: SFTRSTF stands, and PINRSTF does not.
    bench.verdict("PINRSTF names the pin alone: a software reset does not "
                  "raise it (unlike the STM32's catch-all)",
                  (boot_flags & ResetFlag::software) == 0u ||
                      (boot_flags & ResetFlag::pin) == 0u);

    // Two reads, then the take: what stands here is the boot's flags on
    // the first run of this letter and nothing on every later one (the
    // take before it cleared the register), so the reads are judged
    // against each other, not against the boot's value - as the sibling
    // suites judge it - and `z` is green on every run after a reset, not
    // on the first alone.
    const uint32_t before = Reset::flags();
    const uint32_t again = Reset::flags();
    const uint32_t taken = Reset::take_flags();
    const uint32_t after = Reset::flags();
    print(serial, "  flags()=", hex(before), " again=", hex(again), " take_flags()=", hex(taken),
          " after=", hex(after), crlf);
    bench.verdict("flags() is non-destructive: two reads agree", before == again);
    bench.verdict("take_flags() returns what stood", taken == before);
    bench.verdict("and leaves the register clean", after == 0u);
    bench.verdict("RMVF is back at zero afterwards (a plain bit, not a strobe)",
                  (rcc()->RSTSCKR & rstsckr_rmvf) == 0u);
    if (boot_after_fault_leg) {
        bench.verdict("the record pending at this boot is the one letter i's "
                      "last leg left (kernel_fault, context 0x51)",
                      boot_record.has_value() &&
                          boot_record->code == static_cast<uint8_t>(PanicCode::kernel_fault) &&
                          boot_record->context == 0x51u);
    } else {
        bench.verdict("no panic record was pending at this boot (letter i "
                      "is the one that leaves one)",
                      !boot_record.has_value());
    }
}

// ---------------------------------------------------------------------------
// b - the critical section and the idle hook
// ---------------------------------------------------------------------------
void tb_critical() {
    bench.verdict("interrupts are enabled when a letter runs",
                  P::interrupts_enabled());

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
    bench.verdict("leaving the INNER scope does not unmask (MIE is read and "
                  "cleared in one csrrci, and only what was set is restored)",
                  !after_inner);
    bench.verdict("leaving the outer scope unmasks", after_outer);

    // The tick keeps counting through a masked window - the STK interrupt
    // stays pending, it is not lost - and the pending bit coalesces.
    const uint32_t t0 = Ticker::ticks();
    {
        P::CriticalSection cs;
        const uint32_t spin0 = cycles_now();
        uint32_t spun = 0;
        uint32_t last = spin0;
        while (spun < SysClock::hz / 200u) {   // 5 ms masked
            const uint32_t now = cycles_now();
            spun += cycles_between(last, now);
            last = now;
        }
    }
    // The pending tick is taken some instructions AFTER the csrsi that
    // unmasks it, not before the next one (measured: read at once, the
    // count has not moved yet), so wait for it - bounded - and say how long.
    const uint32_t unmasked = cycles_now();
    while (Ticker::ticks() == t0 && cycles_between(unmasked, cycles_now()) < 1000u) {
    }
    const uint32_t settle = cycles_between(unmasked, cycles_now());
    const uint32_t through_mask = Ticker::ticks() - t0;
    print(serial, "  5 ms with interrupts masked advanced the tick by ",
          through_mask, " ms, the tick in within ", settle, " cycles of the unmask", crlf);
    // A tick that lost nothing would advance 5 here. With one pending
    // bit: the tick delivered at the unmask, plus at most one landing in
    // the few cycles between t0's read and the mask - so 1 or 2.
    bench.verdict("a masked window LOSES ticks (the STK interrupt is a "
                  "pending bit: one tick is delivered, the rest coalesce)",
                  through_mask >= 1u && through_mask <= 2u);

    // idle(): a WFE on this core, then unmask. Any enabled interrupt
    // wakes it, so the console must be silent first or the USART's own
    // transmit interrupt returns it in microseconds.
    console_drain();
    const uint32_t t1 = Ticker::ticks();
    const uint32_t c1 = cycles_now();
    uint8_t calls = 0;
    while (Ticker::ticks() == t1 && calls < 20u) {
        {
            P::CriticalSection cs;   // the kernel calls idle() masked
            P::idle();
        }
        ++calls;
    }
    const uint32_t idle_cycles = cycles_between(c1, cycles_now());
    print(serial, "  with the console silent, ", calls,
          " idle() call(s) covered the ", idle_cycles / (SysClock::hz / 1'000'000u),
          " us to the next tick", crlf);
    bench.verdict("idle() sleeps and the tick is what brings it back, inside "
                  "one tick period",
                  calls >= 1u && calls < 20u);
    bench.verdict("and it comes back with interrupts enabled",
                  P::interrupts_enabled());
}

// ---------------------------------------------------------------------------
// w - the idle hook against the tick's edge, placed to the cycle
// ---------------------------------------------------------------------------
using Rescue = Tim<2>;
volatile uint32_t rescue_periods = 0;
volatile bool net_armed = false;   ///< letter w's IWDG, fed by the tick from its arming on

/// Clear the core's event latch (SETEVENT, then a wfi that it ends at
/// once) and set it again if `latched`: the two states an idle() can be
/// entered in. Masked.
void event_latch(bool latched) {
    pfic_sctlr() = pfic_sctlr() | sctlr_wfitowfe | sctlr_sevonpend | sctlr_setevent;
    const uint32_t settled = pfic_sctlr();
    (void)settled;
    __asm__ volatile("wfi" ::: "memory");
    if (latched) {
        pfic_sctlr() = pfic_sctlr() | sctlr_setevent;
    }
}

void tw_edge() {
    if (!net_armed) {
        // /32 and a reload of 999: 256 ms at the 125 kHz this part's LSI
        // runs at (sleep.md), five rescue periods. Never stopped again.
        (void)Iwdg::arm(IwdgConfig{.prescaler = IwdgPrescaler::div32, .reload = 999});
        net_armed = true;
    }
    Rescue::init();
    (void)Rescue::configure(TimConfig{.prescaler = static_cast<uint16_t>(SysClock::hz / 1'000'000u - 1u),
                                      .period = 49'999u});
    Rescue::interrupts(Rescue::update_interrupt, true);
    Pfic::enable(Irq::tim2);
    Rescue::enable(true);
    console_drain();

    constexpr uint32_t positions = 400;
    uint32_t lost[2] = {0, 0};
    uint32_t first_lost[2] = {0, 0};
    uint32_t slowest[2] = {0, 0};
    uint32_t asleep_to_loop = 0;
    for (uint32_t edges = 1; edges <= 2u; ++edges) {
        for (uint32_t latched = 0; latched < 2u; ++latched) {
            for (uint32_t d = 0; d < positions; ++d) {
                uint32_t to_loop = 0;
                bool rescued = false;
                uint32_t took_us = 0;
                {
                    P::CriticalSection cs;
                    event_latch(latched != 0u);
                    const uint32_t r0 = rescue_periods;
                    Rescue::set_count(0);
                    const uint32_t t = Ticker::ticks();
                    stk()->CNT = stk()->CMP - d;
                    for (;;) {
                        P::CriticalSection turn;   // the kernel's own shape
                        if (Ticker::ticks() - t >= edges) {
                            break;
                        }
                        P::idle();
                    }
                    to_loop = stk()->CNT;
                    took_us = Rescue::count();
                    rescued = rescue_periods != r0;
                }
                // A wake lost for good waits for the rescue; one lost
                // until the NEXT tick (a handler run after its edge's
                // latch was consumed, say) ends a whole period late. The
                // edges asked for land within 10 us of the period they
                // need, so the bound sits a quarter period past that.
                if (took_us > slowest[edges - 1u]) {
                    slowest[edges - 1u] = took_us;
                }
                if (rescued || took_us > edges * 1000u - 750u) {
                    if (lost[edges - 1u] == 0u) {
                        first_lost[edges - 1u] = d;
                    }
                    ++lost[edges - 1u];
                }
                if (edges == 1u && latched == 0u && d == positions - 1u) {
                    asleep_to_loop = to_loop;
                }
            }
        }
    }

    // An idle() the latch makes return at once: its whole cost, the two
    // CNT reads around it included.
    uint32_t at_once = 0xFFFF'FFFFu;
    for (int i = 0; i < 16; ++i) {
        P::CriticalSection cs;
        event_latch(true);
        const uint32_t c0 = cycles_now();
        P::idle();
        const uint32_t c1 = cycles_now();
        disable_interrupts();
        if (c1 > c0 && c1 - c0 < at_once) {
            at_once = c1 - c0;
        }
    }

    Rescue::enable(false);
    Rescue::interrupts(Rescue::update_interrupt, false);
    Pfic::disable(Irq::tim2);
    Rescue::release();

    print(serial, "  ", positions, " edge positions x 2 latch states: lost waiting for one tick ", lost[0],
          " (first at D=", first_lost[0], "), for two ", lost[1], " (first at D=", first_lost[1], ")", crlf);
    print(serial, "  the slowest try: ", slowest[0], " us for one tick, ", slowest[1], " us for two", crlf);
    print(serial, "  an edge that finds the core asleep: ", asleep_to_loop,
          " cycles to the caller's loop; an idle() the latch returns at once: ", at_once,
          " cycles (two CNT reads included)", crlf);
    bench.verdict("no edge position loses the wake, waiting for one tick", lost[0] == 0u);
    bench.verdict("nor waiting for two (the sleep after a tick was taken)", lost[1] == 0u);
}

// ---------------------------------------------------------------------------
// k - the kernel's turn: how many per interrupt, and what one costs
// ---------------------------------------------------------------------------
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
    console_drain();
    QuietKernel::init_all();

    // Turns over 100 quiet ticks: the tick is the only interrupt.
    const uint32_t t = Ticker::ticks();
    uint32_t turns = 0;
    while (Ticker::ticks() - t < 100u) {
        kernel_turn();
        ++turns;
    }

    // A quiet turn whose idle() the event latch returns at once - the
    // turn an interrupt costs on top of the one that serves it when the
    // waking edge is left latched - the two CNT reads included.
    uint32_t turn_cycles = 0xFFFF'FFFFu;
    for (int i = 0; i < 16; ++i) {
        {
            P::CriticalSection cs;
            event_latch(true);
        }
        const uint32_t c0 = cycles_now();
        kernel_turn();
        const uint32_t c1 = cycles_now();
        if (c1 > c0 && c1 - c0 < turn_cycles) {
            turn_cycles = c1 - c0;
        }
    }
    TimeEvents<P>::clear_all();

    print(serial, "  100 quiet ticks: ", turns, " kernel turns; a quiet turn whose idle() returns at once: ",
          turn_cycles, " cycles (two CNT reads included)", crlf);
    bench.verdict("the kernel loop turns once per interrupt, not twice (the waking edge's latch "
                  "is consumed)",
                  turns >= 100u && turns <= 105u);
}

// ---------------------------------------------------------------------------
// c - the STK timebase
// ---------------------------------------------------------------------------
void tc_ticker() {
    const uint32_t cmp = stk()->CMP;
    print(serial, "  STK CTLR=", hex(stk()->CTLR), " CMP=", cmp,
          " (", SysClock::hz / Ticker::ticks_per_second - 1u, " expected)", crlf);
    bench.verdict("the compare is Clock::hz / tps - 1",
                  cmp == SysClock::hz / Ticker::ticks_per_second - 1u);
    bench.verdict("the counter runs on HCLK, reloading, with its interrupt armed",
                  (stk()->CTLR & (stk_ste | stk_stie | stk_stclk | stk_stre)) ==
                      (stk_ste | stk_stie | stk_stclk | stk_stre));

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

    // The CNT-delta accumulation delay.hpp rests on, against the
    // interrupt count over 200 wraps: an error there is a whole period,
    // not a rounding.
    const uint32_t target = 200;
    const uint32_t period = cmp + 1u;
    uint32_t last = cycles_now();
    uint32_t accumulated = 0;
    const uint32_t t0 = Ticker::ticks();
    while (Ticker::ticks() - t0 < target) {
        const uint32_t now = cycles_now();
        accumulated += cycles_between(last, now);
        last = now;
    }
    const uint32_t expected = target * period;
    const uint32_t err = accumulated > expected ? accumulated - expected
                                                : expected - accumulated;
    print(serial, "  200 ticks = ", accumulated, " cycles by CNT deltas, ",
          expected, " expected, error ", err, " cycles", crlf);
    bench.verdict("the CNT-delta accumulation tracks the interrupt count over "
                  "200 reloads to under a period's worth of error",
                  err < period);
}

// ---------------------------------------------------------------------------
// d - delay_us
// ---------------------------------------------------------------------------
void td_delay() {
    // 500 us twenty times is 10 ms: at least ten ticks, never fewer.
    const uint32_t t0 = Ticker::ticks();
    bool served = true;
    for (uint8_t i = 0; i < 20u; ++i) {
        served = delay_us(clock, 500) && served;
    }
    const uint32_t took = Ticker::ticks() - t0;
    print(serial, "  20 x delay_us(500) took ", took, " ticks", crlf);
    bench.verdict("every 500 us wait was served", served);
    // delay_us() promises at least its time, never how late (ch32v00x's
    // delay: late, never early), and the tick counts the same HCLK: ten
    // milliseconds of waits span at least ten tick edges whatever the
    // phase of the first read. How late each wait runs - its entry, its
    // last poll, a tick handler landing inside - is no written figure: the
    // count above is printed for it.
    bench.verdict("twenty of them are at least 10 ms", took >= 10u);

    const uint32_t c0 = cycles_now();
    const bool one = delay_us(clock, 100);
    const uint32_t spent = cycles_between(c0, cycles_now());
    print(serial, "  delay_us(100) spent ", spent, " cycles (4800 asked)", crlf);
    // The lower bound is the contract (CNT counts HCLK, the ruler's
    // clock); the cycles over it are printed, for the same reason.
    bench.verdict("100 us is at least 4800 cycles at 48 MHz", one && spent >= 4800u);

    bench.verdict("a wait of one tick period (1000 us) is refused",
                  !delay_us(clock, 1000));
    bench.verdict("and so is anything longer", !delay_us(clock, 50'000));
    bench.verdict("a zero wait is served in no time", delay_us(clock, 0));
}

// ---------------------------------------------------------------------------
// e - the interrupt round trip
// ---------------------------------------------------------------------------
volatile uint32_t sw_entry_cycles = 0;
volatile uint32_t sw_exit_cycles = 0;
volatile uint32_t sw_hits = 0;

/// The console's USART vector, stamped when letter u asks (its first and
/// last statements around the transport's isr()).
volatile bool u1_stamping = false;
volatile uint32_t u1_entry_cycles = 0;
volatile uint32_t u1_exit_cycles = 0;
volatile uint32_t u1_hits = 0;

void print_build() {
#if defined(BRIO_CH32_HPE) && BRIO_CH32_HPE
    print(serial, "  built with the hardware prologue/epilogue (CH32V00X_HPE=ON)", crlf);
#else
    print(serial, "  built with gcc's own prologue/epilogue (CH32V00X_HPE=OFF)", crlf);
#endif
}

/// One interrupt line's round trip, 64 rounds: the line pended by hand
/// through the PFIC with the cycle count read at the raise, its handler
/// stamping its first and last statements, and the count read when the
/// raiser sees the handler done. Each round starts on a fresh tick, so a
/// whole millisecond of quiet holds it.
struct Trip {
    uint32_t seen = 0;
    uint32_t best_entry = 0xFFFF'FFFFu, worst_entry = 0;
    uint32_t best_body = 0xFFFF'FFFFu;
    uint32_t best_exit = 0xFFFF'FFFFu;
    uint32_t best_trip = 0xFFFF'FFFFu, worst_trip = 0;
};
constexpr uint32_t trip_rounds = 64;

Trip round_trip(Irq line, const volatile uint32_t& hits, volatile uint32_t& entry_at,
                volatile uint32_t& exit_at) {
    Trip t{};
    Pfic::enable(line);
    for (uint32_t r = 0; r < trip_rounds; ++r) {
        console_drain();
        const uint32_t before = hits;
        entry_at = 0;
        exit_at = 0;
        const uint32_t tick = Ticker::ticks();
        // A fresh tick: one period, 1 ms, and a period of margin. A tick
        // that never comes leaves the round unseen, which the letter's
        // "every raise taken" verdict counts.
        if (!brio::wait_until<Ruler>([&] { return Ticker::ticks() != tick; }, 2'000)) {
            continue;
        }
        const uint32_t c0 = cycles_now();
        Pfic::set_pending(line);
        // The pending write is posted and the core runs on until the line
        // is taken: the raiser WAITS for the handler - bounded by a
        // thousand turns, far beyond the few hundred cycles a trip is -
        // and the reading after the wait carries one spin iteration. The
        // loop is part of the measured exit, so it stays the bare compare
        // and not a ruler wait, whose turn (a composed cycles() read)
        // would land in the figure the letter judges.
        for (uint32_t k = 0; k < 1000u && hits == before; ++k) {
        }
        const uint32_t c1 = cycles_now();
        if (hits == before) {
            continue;
        }
        ++t.seen;
        const uint32_t entry = cycles_between(c0, entry_at);
        const uint32_t body = cycles_between(entry_at, exit_at);
        const uint32_t exit = cycles_between(exit_at, c1);
        const uint32_t trip = cycles_between(c0, c1);
        if (entry < t.best_entry) { t.best_entry = entry; }
        if (entry > t.worst_entry) { t.worst_entry = entry; }
        if (body < t.best_body) { t.best_body = body; }
        if (exit < t.best_exit) { t.best_exit = exit; }
        if (trip < t.best_trip) { t.best_trip = trip; }
        if (trip > t.worst_trip) { t.worst_trip = trip; }
    }
    return t;
}

void print_trip(const Trip& t) {
    print(serial, "  ", t.seen, " of ", trip_rounds, " raises were taken", crlf);
    print(serial, "  entry (raise -> the handler's first statement): ", t.best_entry, "..", t.worst_entry,
          " cycles", crlf);
    print(serial, "  body  (first -> last statement of the handler): ", t.best_body, " cycles", crlf);
    print(serial, "  exit  (last statement -> the raiser sees it done): ", t.best_exit,
          " cycles, one spin iteration included", crlf);
    print(serial, "  whole trip (raise -> the raiser sees it done): ", t.best_trip, "..", t.worst_trip, " cycles",
          crlf);
}

void te_latency() {
    print_build();
    const Trip t = round_trip(Irq::software, sw_hits, sw_entry_cycles, sw_exit_cycles);
    Pfic::disable(Irq::software);
    print_trip(t);
    bench.verdict("every raise of the software interrupt was taken", t.seen == trip_rounds);
    // The entry and the trip are this core's costs, which neither the
    // QingKe V2 manual nor the datasheet states in cycles: PRINTED above
    // (the page's table carries them), no bound by eye.
}

// ---------------------------------------------------------------------------
// u - the console's USART handler, a round trip
// ---------------------------------------------------------------------------
/// The handler a program keeps: the console's vector around the transport's
/// isr(), its register use the transport's, raised by hand with nothing for
/// it to do - the ring empty, TXEIE down, no byte in - so the trip is the
/// entry, the isr()'s status read and decisions, and the exit. The same
/// letter in an image built with CH32V00X_HPE=OFF is the other half.
void tu_usart_trip() {
    print_build();
    u1_stamping = true;
    const Trip t = round_trip(Irq::usart1, u1_hits, u1_entry_cycles, u1_exit_cycles);
    u1_stamping = false;   // the line stays enabled: it is the console's
    print_trip(t);
    bench.verdict("every raise of the console's USART line was taken, and the console's own work went on",
                  t.seen == trip_rounds);
    // The trip is a cost no document states in cycles: printed above, as
    // letter e's are.
}

// ---------------------------------------------------------------------------
// i - three real resets
// ---------------------------------------------------------------------------
/// Bank a leg and declare its reset (TestBench::deliberate_leg()), the
/// console drained so that the line leaves first: called right before
/// the trigger, the declaration its last act. The next boot resumes the
/// leg only after this declaration (TestBench::resumes()); a flash ends
/// it (cmake/end_legs.tcl).
void ti_leg_start(uint8_t leg) {
    token.magic = token_magic;
    token.leg = leg;
    token.flags_before = boot_flags;
    bench.deliberate_leg("the leg's reset");
    console_drain();
}

void ti_resets() {
    token.pass = 0;
    token.fail = 0;
    print(serial, "  leg 1: a software reset -> SFTRSTF at the next boot", crlf);
    Reset::clear_flags();
    ti_leg_start(1);
    Reset::software();
}

void ti_judge(const char* what, bool ok) {
    bench.verdict(what, ok);
    if (ok) {
        token.pass = static_cast<uint16_t>(token.pass + 1u);
    } else {
        token.fail = static_cast<uint16_t>(token.fail + 1u);
    }
}

void ti_resume() {
    const uint8_t leg = token.leg;
    token.leg = 0;
    bench.resume_letter('i', token.pass, token.fail);
    print(serial, crlf, "-> back from leg ", leg, ": flags=", hex(boot_flags), crlf);

    switch (leg) {
        case 1:
            ti_judge("leg 1: SFTRSTF stands after Reset::software()",
                     (boot_flags & ResetFlag::software) != 0u);
            ti_judge("leg 1: and PINRSTF is NOT raised by it (the pin flag "
                     "names the pin alone on this family)",
                     (boot_flags & ResetFlag::pin) == 0u);
            ti_judge("leg 1: no breadcrumb - a plain reset writes none",
                     !boot_record.has_value());
            print(serial, "  leg 2: panic<ResetReporter>(queue_overflow, 7) -> the "
                          "breadcrumb at the next boot", crlf);
            Reset::clear_flags();
            ti_leg_start(2);
            panic<P, ResetReporter>(PanicCode::queue_overflow, 7);
        case 2:
            ti_judge("leg 2: the reporter reset the board (SFTRSTF)",
                     (boot_flags & ResetFlag::software) != 0u);
            ti_judge("leg 2: the breadcrumb crossed the reset",
                     boot_record.has_value());
            ti_judge("leg 2: with the code and context panic() was given",
                     boot_record.has_value() &&
                         boot_record->code == static_cast<uint8_t>(PanicCode::queue_overflow) &&
                         boot_record->context == 7u);
            print(serial, "  leg 3: ebreak with no debugger -> the fault vector's "
                          "record (kernel_fault, context 0x51)", crlf);
            Reset::clear_flags();
            token.context = 0x51;
            ti_leg_start(3);
            P::break_here();
            for (;;) {
            }
        case 3:
            ti_judge("leg 3: the fault body reset the board (SFTRSTF)",
                     (boot_flags & ResetFlag::software) != 0u);
            ti_judge("leg 3: the fault vector wrote its own record",
                     boot_record.has_value() &&
                         boot_record->code == static_cast<uint8_t>(PanicCode::kernel_fault));
            ti_judge("leg 3: with the context the app handed the body",
                     boot_record.has_value() && boot_record->context == 0x51u);
            bench.end_letter();
            break;
        default:
            print(serial, "  unknown leg ", leg, crlf);
            break;
    }
}

void banner() {
    print(serial, crlf, "test_ch32_platform - ", device::part_name, " (clk=48 MHz PLL, tick=STK 1000 Hz)",
          crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
BRIO_CH32_VECTOR(systick_handler) {
    brio::Ticker::tick();
    if (net_armed) {
        brio::Iwdg::refresh();
    }
}

/// The console's vector; letter u stamps its first and last statements.
BRIO_CH32_VECTOR(usart1_handler) {
    const uint32_t in = brio::stk()->CNT;
    (void)Serial::isr();
    if (u1_stamping) {
        u1_entry_cycles = in;
        u1_exit_cycles = brio::stk()->CNT;
        u1_hits = u1_hits + 1u;
    }
}

/// Letter w's rescue and clock: TIM2's update, counted.
BRIO_CH32_VECTOR(tim2_handler) {
    Rescue::clear_flags(Rescue::update_flag);
    rescue_periods = rescue_periods + 1u;
}

/// The software interrupt: the first thing it does is read the cycle
/// counter, which is letter e's whole measurement.
BRIO_CH32_VECTOR(software_handler) {
    sw_entry_cycles = brio::stk()->CNT;
    brio::Pfic::clear_pending(brio::Irq::software);
    sw_hits = sw_hits + 1u;
    sw_exit_cycles = brio::stk()->CNT;
}

/// A crash becomes a note the next boot can read (letter i, leg 3).
BRIO_CH32_VECTOR(fault_handler) {
    brio::fault_reset<P>(token.magic == token_magic ? token.context : 0u);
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
    boot_record = brio::take_panic_record<P>();
    // A leg resumes only after the reset it declared: a token found after
    // a hang and a reflash that kept the RAM is dropped, and the first
    // letter run reports the hang.
    if (token.magic == token_magic && !bench.resumes('i')) {
        token.magic = 0;
    }
    boot_after_fault_leg = token.magic == token_magic && token.leg == 3u;

    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the boot story: the flags as the history they are", ta_boot);
    bench.letter('b', "the critical section and the idle hook", tb_critical);
    bench.letter('c', "the STK timebase and its CNT arithmetic", tc_ticker);
    bench.letter('d', "delay_us on the STK counter", td_delay);
    bench.letter('e', "the interrupt round trip, in cycles", te_latency);
    bench.letter('w', "the idle hook against the tick's edge, placed to the cycle", tw_edge);
    bench.letter('k', "the kernel's turn: how many per interrupt, what one costs", tk_turns);
    bench.letter('i', "THREE REAL RESETS (reboots the board)", ti_resets, false);
    bench.letter('t', "the runtime's seven functions at every alignment (rt/rt.cpp)", tt_runtime);
    bench.letter('u', "the console's USART handler: its round trip, in cycles", tu_usart_trip);

    if (serial_ok && token.magic == token_magic && token.leg != 0) {
        ti_resume();
        bench.prompt();
    } else if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=",
                    clock_ok ? "PLL48" : "FAILED", " tick=",
                    tick_ok ? "STK" : "FAILED", " flags=",
                    brio::hex(boot_flags), brio::crlf);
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
        brio::print(serial, "  stack: ", brio::stack_untouched(), " B never touched", brio::crlf);
        bench.prompt();
    }
}
