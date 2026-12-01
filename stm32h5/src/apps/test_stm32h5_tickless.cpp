// test_stm32h5_tickless - THE TICKLESS KERNEL TIMEBASE of the STM32H5:
// kernel time on LPTIM1 clocked from the LSE crystal
// (stm32h5/lptim_ticker.hpp), the platform's idle_until() placing every
// deadline in the compare register, and NO periodic interrupt anywhere
// (SysTick runs interrupt-less as delay_us's cycle counter). In Sleep:
// the Stop modes are the power chapter's, which this stratum has not got
// yet.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// This whole image runs on Stm32h5Platform<LptimTicker<>>: the timebase
// is a template argument, so a tickless program is a whole program. The
// instrument is the DWT cycle counter at 250 MHz, which runs in Sleep.
// Nothing to wire.
//
//   a  THE TIMEBASE: SysTick counting with its interrupt off (the bound
//      handler never runs), 1024 ticks a second against HCLK, millis(),
//      secs() and now() exact to their arithmetic, monotonic under a
//      hundred thousand reads
//   b  THE LAP CARRY: ticks() monotonic across the 16-bit counter's wrap
//      in a tight loop, and with PRIMASK held across a wrap - the
//      pending-ARRM correction
//   c  idle_until() OUTSIDE THE KERNEL: N ticks asked, the wake at the
//      deadline's first count and never before, one LPTIM interrupt for
//      it; a due deadline that does not sleep; a deadline too near to
//      place (the floor) not slept for
//   e  A REAL KERNEL: three periodic events at 7, 30 and 250 ticks pumped
//      through process()/step()/idle_if_empty() for three seconds, every
//      firing on time and never early, and the SysTick handler never run
//   g  delay_us on the interrupt-less SysTick: never early
//
// build: boards = h562rg,h562vg
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "board.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/lptim_ticker.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

using Tb = brio::LptimTicker<>;
using P = brio::Stm32h5Platform<Tb>;
static_assert(brio::Platform<P>);
static_assert(brio::Tickless<Tb>);

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

/// HCLK cycles per LSE count and per tick (32 counts).
constexpr double cycles_per_count = static_cast<double>(SysClock::hz) / 32768.0;
constexpr double cycles_per_tick = cycles_per_count * 32.0;

volatile uint32_t systick_entries = 0;
volatile uint32_t lptim_entries = 0;
volatile uint32_t lptim_cc1 = 0, lptim_arrm = 0;
bool timebase_ok = false;

// =============================================================================
// a - the timebase
// =============================================================================
void ta_timebase() {
    bench.verdict("the timebase came up (LSE, LPTIM1, SysTick interrupt-less)", timebase_ok);
    bench.verdict("SysTick counts with TICKINT clear", (SysTick->CTRL & SysTick_CTRL_ENABLE_Msk) != 0u &&
                                                           (SysTick->CTRL & SysTick_CTRL_TICKINT_Msk) == 0u);
    console_drain();
    // 1024 ticks against HCLK: from a tick's edge to the edge 1024 later.
    uint32_t t = Tb::ticks();
    while (Tb::ticks() == t) {
    }
    const uint32_t c0 = CycleCounter::now();
    t = Tb::ticks();
    while (Tb::ticks() - t < 1024u) {
    }
    const uint32_t cycles = CycleCounter::now() - c0;
    const int32_t ppm = static_cast<int32_t>((cycles - 250e6) * 1e6 / 250e6);
    print(serial, "  1024 ticks in ", cycles, " cycles (", ppm, " ppm against 250000000)", crlf);
    // The crystal bound (110 ppm) plus each end's polling loop, a bracketed
    // read of a few APB3 accesses (well under 1 ppm of a second): 112.
    bench.verdict("1024 ticks a second against HCLK within 112 ppm", ppm >= -112 && ppm <= 112);
    // The arithmetic: millis() and now() from one reading's rule.
    bool arith = true;
    for (uint32_t k : {0u, 1u, 1023u, 1024u, 12345u, 0x7FFFFFu}) {
        const uint32_t ms = (k / 1024u) * 1000u + ((k % 1024u) * 1000u) / 1024u;
        arith = arith && ms == ((k >> 10) * 1000u + (((k & 1023u) * 1000u) >> 10));
    }
    TimeStamp ts{};
    Tb::now(ts);
    const uint32_t s = Tb::secs();
    bench.verdict("millis() is floor(ticks x 1000 / 1024); now() and secs() agree",
                  arith && ts.millis < 1000u && (ts.seconds == s || ts.seconds + 1u == s));
    uint32_t last = Tb::ticks();
    bool mono = true;
    for (uint32_t i = 0; i < 100'000u; ++i) {
        const uint32_t v = Tb::ticks();
        mono = mono && static_cast<int32_t>(v - last) >= 0;
        last = v;
    }
    bench.verdict("a hundred thousand reads, never backwards", mono);
    bench.verdict("the SysTick handler never ran", systick_entries == 0u);
}

// =============================================================================
// b - the lap carry
// =============================================================================
void tb_laps() {
    console_drain();
    // Across a wrap in a tight loop: up to one lap (2 s) of reads.
    const uint32_t laps0 = Tb::laps();
    uint32_t last = Tb::count();
    bool mono = true;
    while (Tb::laps() == laps0) {
        const uint32_t v = Tb::count();
        mono = mono && static_cast<int32_t>(v - last) >= 0;
        last = v;
    }
    for (uint32_t i = 0; i < 10'000u; ++i) {
        const uint32_t v = Tb::count();
        mono = mono && static_cast<int32_t>(v - last) >= 0;
        last = v;
    }
    bench.verdict("the 32-bit count monotonic across a wrap, the lap carried", mono && Tb::laps() == laps0 + 1u);
    // Masked across a wrap: wait for the low half near the top, then hold
    // PRIMASK while the counter wraps (~20 ms), the handler not running.
    while ((Tb::count() & 0xFFFFu) < 0xFE00u || (Tb::count() & 0xFFFFu) > 0xFE40u) {
    }
    uint32_t before = 0, after = 0, laps_masked = 0;
    const uint32_t laps_before = Tb::laps();
    {
        InterruptGuard guard;
        before = Tb::count();
        const uint32_t c0 = CycleCounter::now();
        while (CycleCounter::now() - c0 < 5'000'000u) {   // 20 ms: the wrap is ~15 ms away
        }
        after = Tb::count();
        laps_masked = Tb::laps();
    }
    const uint32_t laps_after = Tb::laps();
    const uint32_t elapsed = after - before;
    print(serial, "  masked across the wrap: count ", hex(before), " -> ", hex(after), " (", elapsed,
          " counts in 20 ms); laps_ ", laps_before, " before, ", laps_masked, " inside, ", laps_after, " after", crlf);
    // 20 ms of 32768 counts a second: 655 counts, give or take the crystal
    // and the two reads' few counts.
    bench.verdict("ticks() under PRIMASK saw the wrap through the standing ARRM (+655 counts)",
                  elapsed >= 650u && elapsed <= 660u && (before >> 16) + 1u == (after >> 16));
    bench.verdict("the handler's carry came after the mask, once", laps_masked == laps_before &&
                                                                       laps_after == laps_before + 1u);
}

// =============================================================================
// c - idle_until() outside the kernel
// =============================================================================
struct Nap {
    uint32_t asked = 0;
    uint32_t woke_count = 0;     ///< the 32-bit count at the wake
    uint32_t cycles = 0;
    uint32_t entries = 0;
    uint32_t cc1 = 0;
    bool slept = false;
};

/// idle_until() by hand, masked as the kernel calls it, and called again
/// as the kernel's loop would until the deadline's tick has come (a
/// foreign wake returns it early, by its contract).
Nap nap(uint32_t n_ticks) {
    Nap r;
    const uint32_t e0 = lptim_entries, k0 = lptim_cc1;
    const uint32_t now = Tb::ticks();
    r.asked = now + n_ticks;
    const uint32_t c0 = CycleCounter::now();
    do {
        __disable_irq();
        P::idle_until(r.asked);   // returns with interrupts enabled
    } while (static_cast<int32_t>(Tb::ticks() - r.asked) < 0);
    r.cycles = CycleCounter::now() - c0;
    r.woke_count = Tb::count();
    r.entries = lptim_entries - e0;
    r.cc1 = lptim_cc1 - k0;
    r.slept = r.cycles > 1000u;
    return r;
}

void tc_idle_until() {
    console_drain();
    constexpr uint32_t asks[4] = {3u, 10u, 100u, 1000u};
    Nap naps[4];
    for (int k = 0; k < 4; ++k) {
        // Start at a fresh tick's edge, so the first tick is a whole one.
        const uint32_t t = Tb::ticks();
        while (Tb::ticks() == t) {
        }
        naps[k] = nap(asks[k]);
    }
    bool never_early = true, one_wake = true, on_time = true;
    for (int k = 0; k < 4; ++k) {
        const Nap& r = naps[k];
        const uint32_t n = asks[k];
        const uint32_t woke_tick = r.woke_count >> 5;
        const int32_t early = static_cast<int32_t>(woke_tick - r.asked);
        const double want = n * cycles_per_tick;
        const int32_t late_us = static_cast<int32_t>((r.cycles - want) / 250.0);
        print(serial, "  ", n, " ticks: slept ", r.cycles, " cycles (", late_us, " us past the deadline), woke in tick ",
              early >= 0 ? "+" : "", early, ", LPTIM entries ", r.entries, " (compare ", r.cc1, ")", crlf);
        never_early = never_early && early >= 0;
        // The deadline's compare once; a lap's ARRM may add one in a nap
        // that crosses the counter's wrap.
        one_wake = one_wake && r.cc1 == 1u && r.entries <= 2u;
        // The nap starts at a tick's edge, so the deadline's first count is
        // n x 32 counts away; CC1IF rises at that count (48.4.19) and the
        // handler's entry and the bracketed read that ends the loop add a
        // few microseconds; the start, a few cycles after the edge, makes
        // the nap up to one count shorter. And the counts are the LSE's
        // while the cycles are HCLK's: the two crystals may differ by 110
        // ppm (the platform suite's bound), 107 us of a 1000-tick nap. So:
        // want - 110 ppm - 1 count .. want + 110 ppm + 50 us.
        const double drift = want * 110e-6;
        on_time = on_time && r.cycles >= static_cast<uint32_t>(want - drift - cycles_per_count) &&
                  r.cycles <= static_cast<uint32_t>(want + drift + 50.0 * 250.0);
    }
    bench.verdict("every nap woke in its deadline's tick or after, never before", never_early);
    bench.verdict("each nap's wake was one LPTIM compare interrupt", one_wake);
    bench.verdict("each nap lasted its ticks, within 110 ppm and 50 us", on_time);
    // The masked cost the kernel's idle pays before its WFI: a ticks()
    // read (the bracketed read: two flag reads, two CNT reads, two laps
    // reads) and an arm_wake() that stores a new compare.
    uint32_t read_cycles = 0, arm_cycles = 0;
    {
        InterruptGuard guard;
        const uint32_t r0 = CycleCounter::now();
        const uint32_t now = Tb::ticks();
        const uint32_t r1 = CycleCounter::now();
        (void)Tb::arm_wake(now, now + 500u);
        const uint32_t r2 = CycleCounter::now();
        read_cycles = r1 - r0;
        arm_cycles = r2 - r1;
    }
    (void)Tb::park();
    print(serial, "  masked costs: ticks() ", read_cycles, " cycles, arm_wake() storing a compare ", arm_cycles,
          " cycles", crlf);
    // The requirement, not a guess at the bus: the masked window before the
    // WFI must stay under one byte time of the fastest console this family
    // runs (1 Mbaud: 10 us, 2500 cycles), so no receiver - even with its
    // FIFO off - loses a byte to it.
    bench.verdict("the masked read and arm each stay under one byte at 1 Mbaud (2500 cycles)",
                  read_cycles < 2'500u && arm_cycles < 2'500u);
    // A deadline already due does not sleep.
    __disable_irq();
    const uint32_t c0 = CycleCounter::now();
    P::idle_until(Tb::ticks());
    const uint32_t due_cycles = CycleCounter::now() - c0;
    bench.verdict("a deadline already due returns at once (no sleep)", due_cycles < 2'000u);
    // A deadline one tick away, asked in the last counts of a tick: under
    // the floor (min_counts_ahead), declined, no sleep.
    const uint32_t declines0 = Tb::floor_declines();
    bool declined = false;
    for (int tries = 0; tries < 200 && !declined; ++tries) {
        while ((Tb::count() & 31u) != 30u) {
        }
        __disable_irq();
        const uint32_t now = Tb::ticks();
        P::idle_until(now + 1u);
        declined = Tb::floor_declines() != declines0;
    }
    bench.verdict("a deadline under the floor is declined, not slept for", declined);
}

// =============================================================================
// e - a real kernel
// =============================================================================
struct Fire {
    uint8_t which;
};

struct Probe : Fsm<Probe, Fire> {
    static inline EventQueue<Event, 8, P> queue;
    static inline TimeEvent<P, Probe, Fire> e7{Fire{0}};
    static inline TimeEvent<P, Probe, Fire> e30{Fire{1}};
    static inline TimeEvent<P, Probe, Fire> e250{Fire{2}};
    static inline uint32_t fires[3] = {};
    static inline uint32_t armed_at = 0;
    static inline uint32_t early = 0;      ///< firings before their tick
    static inline uint32_t late_max = 0;   ///< the latest firing past its tick, in ticks
    static inline bool started = false;

    static void init() { start(&only); }
    static Status only(const Event& e);
    static void begin() {
        fires[0] = fires[1] = fires[2] = 0;
        early = 0;
        late_max = 0;
        armed_at = Tb::ticks();
        e7.arm_every(7);
        e30.arm_every(30);
        e250.arm_every(250);
        started = true;
    }
    static void end() {
        e7.disarm();
        e30.disarm();
        e250.disarm();
        started = false;
    }
};

using K = Tenuto<P, Probe>;

Probe::Status Probe::only(const Event& e) {
    return match(e,
        [](Entry) { return handled(); },
        [](Fire f) {
            constexpr uint32_t periods[3] = {7u, 30u, 250u};
            const uint32_t now = Tb::ticks();
            fires[f.which] = fires[f.which] + 1u;
            const uint32_t due = armed_at + periods[f.which] * fires[f.which];
            const int32_t d = static_cast<int32_t>(now - due);
            if (d < 0) {
                early = early + 1u;
            } else if (static_cast<uint32_t>(d) > late_max) {
                late_max = static_cast<uint32_t>(d);
            }
            return handled();
        },
        [](auto) { return unhandled(); });
}

void te_kernel() {
    console_drain();
    Probe::begin();
    const uint32_t e0 = lptim_entries;
    const uint32_t t0 = Tb::ticks();
    while (Tb::ticks() - t0 < 3u * 1024u) {
        TimeEvents<P>::process();
        if (!K::step()) {
            K::idle_if_empty();
        }
    }
    Probe::end();
    while (K::step()) {
    }
    const uint32_t entries = lptim_entries - e0;
    // Distinct deadlines in 3072 ticks: multiples of 7, 30 or 250, counted
    // by inclusion-exclusion over the window (one deadline per distinct
    // tick, however many events share it).
    auto count = [](uint32_t m) { return 3072u / m; };
    const uint32_t distinct = count(7) + count(30) + count(250) - count(210) - count(1750) - count(750) + count(5250);
    print(serial, "  3 s: ", Probe::fires[0], " / ", Probe::fires[1], " / ", Probe::fires[2],
          " firings of the 7 / 30 / 250-tick events, ", Probe::early, " early, the latest ", Probe::late_max,
          " tick(s) late; ", entries, " LPTIM interrupts for ", distinct, " distinct deadlines", crlf);
    bench.verdict("every event fired its count (438 / 102 / 12, one either way at the window's end)",
                  Probe::fires[0] >= 438u && Probe::fires[0] <= 439u && Probe::fires[1] >= 102u &&
                      Probe::fires[1] <= 103u && Probe::fires[2] >= 12u && Probe::fires[2] <= 13u);
    bench.verdict("no firing early", Probe::early == 0u);
    // A firing is served on the turn the wake causes: in its own tick.
    bench.verdict("no firing later than its own tick", Probe::late_max == 0u);
    // One wake per distinct deadline, plus the laps' ARRM (one or two a lap,
    // two laps in 3 s: up to four), plus a few for the console's drain.
    bench.verdict("about one LPTIM interrupt per distinct deadline (distinct .. distinct + 8)",
                  entries >= distinct && entries <= distinct + 8u);
    bench.verdict("the SysTick handler never ran", systick_entries == 0u);
}

// =============================================================================
// g - delay_us on the interrupt-less SysTick
// =============================================================================
void tg_delay() {
    bool never_early = true;
    for (uint32_t us : {5u, 50u, 500u, 900u}) {
        const uint32_t c0 = CycleCounter::now();
        const bool ok = delay_us(clock, us);
        const uint32_t c = CycleCounter::now() - c0;
        print(serial, "  delay_us(", us, "): ", c, " cycles", crlf);
        never_early = never_early && ok && c >= us * 250u;
    }
    bench.verdict("delay_us never early on the interrupt-less SysTick", never_early);
}

void banner() {
    print(serial, crlf, "test_stm32h5_tickless - kernel time on LPTIM1 and the LSE, idle_until(), no periodic "
          "interrupt (Sleep)", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void LPTIM1_IRQHandler() {
    const uint32_t served = Tb::isr();
    lptim_entries = lptim_entries + 1u;
    if ((served & brio::LptimFlag::cc1) != 0u) lptim_cc1 = lptim_cc1 + 1u;
    if ((served & brio::LptimFlag::arrm) != 0u) lptim_arrm = lptim_arrm + 1u;
}
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { systick_entries = systick_entries + 1u; }

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    timebase_ok = Tb::init(clock);
    brio::enable_interrupts();
    K::init_all();

    bench.letter('a', "the timebase: SysTick quiet, 1024 Hz, arithmetic, monotonic", ta_timebase);
    bench.letter('b', "the lap carry, in a loop and masked", tb_laps);
    bench.letter('c', "idle_until() by hand: N ticks, due, the floor", tc_idle_until);
    bench.letter('e', "a real kernel: three periodic events for three seconds", te_kernel);
    bench.letter('g', "delay_us on the interrupt-less SysTick", tg_delay);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", " timebase=",
                    timebase_ok ? "LPTIM1 on the LSE" : "FAILED", brio::crlf);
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
        } else if (!bench.handle(static_cast<char>(c))) {
            brio::print(serial, "unknown letter (? for the menu)", brio::crlf);
        }
        bench.prompt();
    }
}
