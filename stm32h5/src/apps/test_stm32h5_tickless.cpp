// test_stm32h5_tickless - THE TICKLESS KERNEL TIMEBASE of the STM32H5:
// kernel time on LPTIM1 clocked from the LSE crystal
// (stm32h5/lptim_ticker.hpp), the platform's idle_until() placing every
// deadline in the compare register, and NO periodic interrupt anywhere
// (SysTick runs interrupt-less as delay_us's cycle counter), in Sleep and
// through Stop (stm32h5/sleep.hpp's plain site arming it).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// This whole image runs on Stm32h5Platform<LptimTicker<>>: the timebase
// is a template argument, so a tickless program is a whole program. The
// instrument is the DWT cycle counter at 250 MHz, which runs in Sleep; in
// Stop it stops with the core, and the letters there judge by the LPTIM's
// own count, which is the subject and the crystal's. Nothing to wire.
// Letters d and f leave Run: the precondition is a board no debug session
// has touched since its flash (stm32h5/pwr.hpp, fact 8), and the way back
// from a Stop nothing wakes is `brio flash`.
//
// THE SECOND IMAGE, test_stm32h5_tickless_lsi, is this suite built with
// TICKLESS_SUITE_LSI: LptimTicker on LPTIM2 clocked by the LSI at the
// stated 33600 Hz (DS14258 table 47's ceiling, the ticker's default), 1050
// ticks a second. No header knows that clock's true rate, so main()
// weighs it against HCLK over one second before any letter, and every
// bound below that converts counts into cycles takes the weighed rate
// with a wander of 1 % (table 47 gives no short-term figure); letter a
// judges the weighing itself - the true rate inside table 47's band and
// not above the stated one, the premise of the ticker's never-early rule.
// On the LSE every such bound is the crystal's 32768 within 110 ppm.
//
//   a  THE TIMEBASE: SysTick counting with its interrupt off (the bound
//      handler never runs), a second of ticks (1024 on the LSE) against
//      HCLK, millis(), secs() and now() exact to their arithmetic,
//      monotonic under a hundred thousand reads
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
//   d  idle_until() THROUGH STOP, by hand: the plain site's standby rung
//      (SVOS3) and deep rung (SVOS3, the flash in low-power mode) armed,
//      naps of 3, 10, 100 and 1000 ticks, each woken by one LPTIM compare
//      in its deadline's tick, never before; STOPF set; the store that
//      must land before a Stop counted (lptim_ticker.hpp's rule 3)
//   f  A REAL KERNEL THROUGH STOP: the three periodic events of e for three
//      seconds with the deep rung armed, every firing on time and never
//      early; then one round of the power manager, the clock put back by
//      its disarm
//
// build: boards = h562rg,h562vg,h523ce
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
#include "stm32h5/pwr.hpp"
#include "stm32h5/sleep.hpp"
#include "stm32h5/usart.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

#if defined(TICKLESS_SUITE_LSI)
constexpr brio::LptimTickerConfig tb_cfg{
    .instance = 2, .shift = 5, .source = brio::LptimTickerSource::lsi, .lsi_hz = 33'600};
#else
constexpr brio::LptimTickerConfig tb_cfg{};
#endif
using Tb = brio::LptimTicker<tb_cfg>;
using P = brio::Managed<brio::Stm32h5Platform<Tb>>;   // managed: a power manager runs here, every vote commits
static_assert(brio::Platform<P>);
static_assert(brio::Tickless<Tb>);
using Site = brio::Stm32h5SleepSite<SysClock, Tb>;
static_assert(brio::SleepSite<Site>);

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

/// Ticks a second, counts a tick, and the shift between them.
constexpr uint32_t tps = Tb::ticks_per_second;
constexpr uint32_t cpt = Tb::counts_per_tick;
constexpr uint8_t shift = Tb::shift;
/// What a count is worth: the LSE's 32768 Hz, or the LSI as main() weighed
/// it against HCLK (the header). The relative error a bound allows for the
/// counter's clock against HCLK: the two crystals' 110 ppm, or the LSI's
/// 1 % of wander.
double count_hz = 32768.0;
constexpr double clock_error = Tb::on_crystal ? 110e-6 : 0.01;
double cycles_per_count = static_cast<double>(SysClock::hz) / 32768.0;
double cycles_per_tick = cycles_per_count * cpt;
const char* const timebase_name = Tb::on_crystal ? "LPTIM1 on the LSE" : "LPTIM2 on the LSI (stated 33600 Hz)";

/// The counter's rate against HCLK: counts from one count edge to the
/// first edge a second of cycles later, in Hz; 0 when a count edge did not
/// come within 1 ms (a count is 34 us at table 47's floor). Main context,
/// before any letter; one second.
double weigh_counter() {
    uint32_t c = Tb::count();
    if (!wait_until<Ruler>([&c] { return Tb::count() != c; }, 1'000u)) {
        return 0.0;
    }
    const uint32_t k0 = Tb::count();
    const uint32_t d0 = CycleCounter::now();
    while (CycleCounter::now() - d0 < SysClock::hz) {
    }
    c = Tb::count();
    if (!wait_until<Ruler>([&c] { return Tb::count() != c; }, 1'000u)) {
        return 0.0;
    }
    const uint32_t k1 = Tb::count();
    const uint32_t d1 = CycleCounter::now();
    return static_cast<double>(k1 - k0) * SysClock::hz / static_cast<double>(d1 - d0);
}

volatile uint32_t systick_entries = 0;
volatile uint32_t lptim_entries = 0;
volatile uint32_t lptim_cc1 = 0, lptim_arrm = 0;
bool timebase_ok = false;
bool weigh_failed = false;

// =============================================================================
// a - the timebase
// =============================================================================
void ta_timebase() {
    bench.verdict("the timebase came up (its LPTIM and clock, SysTick interrupt-less)", timebase_ok);
    bench.verdict("SysTick counts with TICKINT clear", (SysTick->CTRL & SysTick_CTRL_ENABLE_Msk) != 0u &&
                                                           (SysTick->CTRL & SysTick_CTRL_TICKINT_Msk) == 0u);
    console_drain();
    // A second's worth of ticks against HCLK: from a tick's edge to the
    // edge tps later.
    uint32_t t = Tb::ticks();
    while (Tb::ticks() == t) {
    }
    const uint32_t c0 = CycleCounter::now();
    t = Tb::ticks();
    while (Tb::ticks() - t < tps) {
    }
    const uint32_t cycles = CycleCounter::now() - c0;
    const int32_t ppm = static_cast<int32_t>((static_cast<double>(cycles) - SysClock::hz) * 1e6 / SysClock::hz);
    print(serial, "  ", tps, " ticks in ", cycles, " cycles (", ppm, " ppm against ", SysClock::hz,
          "); the counter weighed at ", static_cast<uint32_t>(count_hz), " Hz", crlf);
    if constexpr (Tb::on_crystal) {
        // The crystal bound (110 ppm) plus each end's polling loop, a
        // bracketed read of a few APB3 accesses (well under 1 ppm of a
        // second): 112.
        bench.verdict("1024 ticks a second against HCLK within 112 ppm", ppm >= -112 && ppm <= 112);
    } else {
        // The stated rate is table 47's ceiling: the true one is at most
        // that (a tick never shorter than stated, never early) and at
        // least the table's floor, 29760 Hz - a second of ticks lasts 1 to
        // 33600 / 29760 = 1.129 s (129 032 ppm long), and the method's ends
        // and the crystal 112 ppm either way.
        bench.within("the LSI weighed inside table 47's band, not above the stated 33600 Hz",
                     static_cast<uint32_t>(count_hz), 29'760u, 33'600u, "Hz");
        bench.within("a second's worth of ticks never shorter than a second (ppm against HCLK)", ppm, -112,
                     129'144, "ppm");
    }
    // The arithmetic: millis() between the floors of two tick readings
    // around it, and now() and secs() agreeing.
    const uint32_t ta = Tb::ticks();
    const uint32_t ms = Tb::millis();
    const uint32_t tb = Tb::ticks();
    const auto floor_ms = [](uint32_t k) {
        return static_cast<uint32_t>((static_cast<uint64_t>(k) * 1000u) / tps);
    };
    TimeStamp ts{};
    Tb::now(ts);
    const uint32_t s = Tb::secs();
    bench.verdict("millis() is floor(ticks x 1000 / tps); now() and secs() agree",
                  ms >= floor_ms(ta) && ms <= floor_ms(tb) && ts.millis < 1000u &&
                      (ts.seconds == s || ts.seconds + 1u == s));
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
    // 20 ms of counts at the counter's rate (655 on the LSE), within its
    // error against HCLK, and the two reads' few counts: +-5 more.
    const double expect20 = count_hz * 0.02;
    const uint32_t lo20 = static_cast<uint32_t>(expect20 * (1.0 - clock_error)) - 5u;
    const uint32_t hi20 = static_cast<uint32_t>(expect20 * (1.0 + clock_error)) + 5u;
    bench.verdict("ticks() under PRIMASK saw the wrap through the standing ARRM (20 ms of counts)",
                  elapsed >= lo20 && elapsed <= hi20 && (before >> 16) + 1u == (after >> 16));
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
        const uint32_t woke_tick = r.woke_count >> shift;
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
        // the nap up to one count shorter. And the counts are the
        // counter's clock while the cycles are HCLK's: the two crystals may
        // differ by 110 ppm (the platform suite's bound), 107 us of a
        // 1000-tick nap; the LSI by its 1 % of wander from the weighing.
        // So: want - error - 1 count .. want + error + 50 us.
        const double drift = want * clock_error;
        on_time = on_time && r.cycles >= static_cast<uint32_t>(want - drift - cycles_per_count) &&
                  r.cycles <= static_cast<uint32_t>(want + drift + 50.0 * 250.0);
    }
    bench.verdict("every nap woke in its deadline's tick or after, never before", never_early);
    bench.verdict("each nap's wake was one LPTIM compare interrupt", one_wake);
    bench.verdict("each nap lasted its ticks, within the clock's error and 50 us", on_time);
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
        while ((Tb::count() & (cpt - 1u)) != cpt - 2u) {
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

/// The kernel letters' window: three seconds of ticks (3072 on the LSE).
constexpr uint32_t window_ticks = 3u * tps;

/// The ticks the window serves: begin() arms every event at tick A and the
/// loop runs while ticks() - t0 < window_ticks, t0 read a few instructions
/// after A (t0 - A is 0, or 1 when a tick edge falls between the reads),
/// so it serves the deadlines A + 1 .. t0 + window_ticks - 1, offsets 1 ..
/// window_ticks - 1 (+1). A deadline at the window's own end is not
/// served - which counts when the period divides the window: 3150 ticks
/// (the LSI build's 1050 a second) are 450 periods of 7 and 105 of 30, of
/// which the last is the end's; 3072 (the LSE's) divides by none.
constexpr uint32_t served_offsets = window_ticks - 1u;

/// Distinct deadlines in the window: multiples of 7, 30 or 250 among the
/// offsets served, counted by inclusion-exclusion (one deadline per
/// distinct tick, however many events share it).
constexpr uint32_t distinct_deadlines() {
    auto count = [](uint32_t m) { return served_offsets / m; };
    return count(7) + count(30) + count(250) - count(210) - count(1750) - count(750) + count(5250);
}

/// Each event fired (window - 1) / period times, or once more when t0
/// lagged A by a tick (438 / 102 / 12 on the LSE's 3072 ticks, 449 / 104 /
/// 12 on the LSI build's 3150).
bool fires_ok() {
    constexpr uint32_t periods[3] = {7u, 30u, 250u};
    bool ok = true;
    for (int k = 0; k < 3; ++k) {
        const uint32_t lo = served_offsets / periods[k];
        ok = ok && Probe::fires[k] >= lo && Probe::fires[k] <= lo + 1u;
    }
    return ok;
}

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
    while (Tb::ticks() - t0 < window_ticks) {
        TimeEvents<P>::process();
        if (!K::step()) {
            K::idle_if_empty();
        }
    }
    Probe::end();
    while (K::step()) {
    }
    const uint32_t entries = lptim_entries - e0;
    const uint32_t distinct = distinct_deadlines();
    print(serial, "  3 s: ", Probe::fires[0], " / ", Probe::fires[1], " / ", Probe::fires[2],
          " firings of the 7 / 30 / 250-tick events, ", Probe::early, " early, the latest ", Probe::late_max,
          " tick(s) late; ", entries, " LPTIM interrupts for ", distinct, " distinct deadlines", crlf);
    bench.verdict("every event fired its count ((window - 1) / period, one more when the start lagged a tick)",
                  fires_ok());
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

// =============================================================================
// d - idle_until() through Stop, by hand
// =============================================================================
struct StopNap {
    uint32_t asked = 0;          ///< the deadline tick
    uint32_t start_count = 0;    ///< the 32-bit count at the start
    uint32_t woke_count = 0;     ///< the count when the loop saw the deadline
    uint32_t cc1 = 0;
    uint32_t entries = 0;
    bool stopf = false;
    SysclkSource sws = SysclkSource::pll1;
};

/// A nap by hand with a deep rung armed: idle_until() masked, again until
/// the deadline's tick, as the kernel's loop does; the clock read before
/// the site's disarm() puts it back.
StopNap stop_nap(SleepDepth depth, uint32_t n_ticks) {
    StopNap r;
    console_drain();
    const uint32_t t = Tb::ticks();
    while (Tb::ticks() == t) {
    }
    (void)Site::arm(depth);
    Pwr::clear_mode_flags();
    const uint32_t e0 = lptim_entries, k0 = lptim_cc1;
    r.start_count = Tb::count();
    r.asked = (r.start_count >> shift) + n_ticks;
    do {
        __disable_irq();
        P::idle_until(r.asked);
    } while (static_cast<int32_t>(Tb::ticks() - r.asked) < 0);
    r.woke_count = Tb::count();
    r.sws = Rcc::sysclk_status();
    r.stopf = Pwr::stop_flag();
    r.entries = lptim_entries - e0;
    r.cc1 = lptim_cc1 - k0;
    Site::disarm();
    return r;
}

void td_stop_naps() {
    bench.verdict("THE PRECONDITION: DBG_STOP and DBG_STANDBY clear", !Pwr::debug_in_stop() && !Pwr::debug_in_standby());
    constexpr uint32_t asks[4] = {3u, 10u, 100u, 1000u};
    for (SleepDepth d : {SleepDepth::standby, SleepDepth::deep}) {
        const char* rung = d == SleepDepth::standby ? "standby (SVOS3)" : "deep (SVOS3, flash low-power)";
        bool never_early = true, one_wake = true, stopped = true, on_hsi = true, tight = true;
        const uint32_t waits0 = Tb::stop_waits();
        for (uint32_t n : asks) {
            const StopNap r = stop_nap(d, n);
            const int32_t early = static_cast<int32_t>((r.woke_count >> shift) - r.asked);
            // The deadline's first count is n x 32 counts after the tick edge
            // the nap starts on; the excess is the wake (a Stop's latency, 4
            // to 9 us at SVOS3 on the HSI, a fraction of a count) and the
            // loop's last turn at 32 MHz: at most one count past it.
            const uint32_t target = (r.asked << shift);
            const uint32_t excess = r.woke_count - target;
            print(serial, "  ", rung, ", ", n, " ticks: woke in tick ", early >= 0 ? "+" : "", early, ", ", excess,
                  " count(s) past the deadline's first; compare ", r.cc1, ", LPTIM entries ", r.entries, "; STOPF ",
                  r.stopf, ", woke on ", r.sws == SysclkSource::hsi ? "the HSI" : "?", crlf);
            never_early = never_early && early >= 0;
            one_wake = one_wake && r.cc1 == 1u && r.entries <= 2u;
            stopped = stopped && r.stopf;
            on_hsi = on_hsi && r.sws == SysclkSource::hsi;
            tight = tight && excess <= 1u;
        }
        const uint32_t waits = Tb::stop_waits() - waits0;
        bench.verdict(rung, ": every nap woke in its deadline's tick or after, never before", never_early);
        bench.verdict(rung, ": each nap's wake was one LPTIM compare interrupt", one_wake);
        bench.verdict(rung, ": each nap was a Stop (STOPF), and woke on the HSI (RM0481 10.8.5)", stopped && on_hsi);
        bench.verdict(rung, ": each woke within one count of its deadline's first count", tight);
        // Every nap stores a new compare with SLEEPDEEP set: rule 3 declines
        // the turn that stores it, once per nap.
        bench.verdict(rung, ": the store before each Stop was let land first (rule 3, once a nap)", waits == 4u);
    }
    bench.verdict("the site's disarm put PLL1 back", Rcc::sysclk_status() == SysclkSource::pll1);
}

// =============================================================================
// f - a real kernel through Stop
// =============================================================================
struct Done {};

struct Sleeper : Fsm<Sleeper, SleepVote, PrepareSleep, Resume, Done> {
    static inline EventQueue<Event, 6, P> queue;
    static inline uint16_t votes = 0;
    static inline uint16_t wakes = 0;
    static inline bool last_ok = false;
    static inline SleepDepth last_report = SleepDepth::none;
    static void init() { start(&only); }
    static Status only(const Event& e);
};

using Pm = PowerManager<P, Site, PowerConfig{}, Sleeper>;
using KS = Tenuto<P, Probe, Sleeper, Pm>;

Sleeper::Status Sleeper::only(const Event& e) {
    return match(e,
        [](Entry) { return handled(); },
        [](SleepVote v) {
            ++votes;
            last_ok = v.ok;
            return handled();
        },
        [](const PrepareSleep& p) {
            p.reply.send(SleepVote{true});
            return handled();
        },
        [](Resume w) {
            ++wakes;
            last_report = w.was;
            return handled();
        },
        [](Done) {
            // The wake path's convention: awake, no new request.
            post<Pm>(SleepRequested{SleepDepth::none, reply_to<Sleeper, SleepVote>()});
            return handled();
        },
        [](auto) { return unhandled(); });
}

void tf_kernel_stop() {
    KS::init_all();
    Sleeper::votes = 0;
    Sleeper::wakes = 0;
    Sleeper::last_ok = false;
    Sleeper::last_report = SleepDepth::none;
    console_drain();
    // The deep rung armed through the manager, then three seconds of the
    // three periodic events with the loop idling into Stop between them.
    post<Pm>(SleepRequested{SleepDepth::deep, reply_to<Sleeper, SleepVote>()});
    while (KS::step()) {
    }
    const bool armed = Site::armed() == SleepDepth::deep;
    Pwr::clear_mode_flags();
    Probe::begin();
    const uint32_t e0 = lptim_entries;
    const uint32_t t0 = Tb::ticks();
    while (Tb::ticks() - t0 < window_ticks) {
        TimeEvents<P>::process();
        if (!KS::step()) {
            KS::idle_if_empty();
        }
    }
    Probe::end();
    const bool stopf = Pwr::stop_flag();
    const SysclkSource during = Rcc::sysclk_status();
    // The wake path's convention closes the round: the manager disarms and
    // the clock comes back.
    post<Sleeper>(Done{});
    while (KS::step()) {
    }
    const uint32_t entries = lptim_entries - e0;
    const uint32_t distinct = distinct_deadlines();
    print(serial, "  3 s through Stop: ", Probe::fires[0], " / ", Probe::fires[1], " / ", Probe::fires[2],
          " firings, ", Probe::early, " early, the latest ", Probe::late_max, " tick(s) late; ", entries,
          " LPTIM interrupts for ", distinct, " distinct deadlines; the round: ", Sleeper::votes, " reply(ies), ",
          Sleeper::wakes, " Resume(s) at depth ", static_cast<uint32_t>(Sleeper::last_report), crlf);
    bench.verdict("the manager armed the deep rung", armed && Sleeper::last_ok);
    bench.verdict("the loop's idles were Stops (STOPF) on the wake clock (the HSI until the disarm)",
                  stopf && during == SysclkSource::hsi);
    bench.verdict("every event fired its count ((window - 1) / period, one more when the start lagged a tick)",
                  fires_ok());
    bench.verdict("no firing early, none later than its own tick", Probe::early == 0u && Probe::late_max == 0u);
    bench.verdict("about one LPTIM interrupt per distinct deadline (distinct .. distinct + 8)",
                  entries >= distinct && entries <= distinct + 8u);
    bench.verdict("SleepRequested{none} closed the round: Resume deep, nothing armed, PLL1 back",
                  Sleeper::wakes == 1u && Sleeper::last_report == SleepDepth::deep &&
                      Site::armed() == SleepDepth::none && Rcc::sysclk_status() == SysclkSource::pll1);
    bench.verdict("the SysTick handler never ran", systick_entries == 0u);
}

void banner() {
    print(serial, crlf, "test_stm32h5_tickless - kernel time on ", timebase_name, ", idle_until(), no periodic "
          "interrupt, in Sleep and through Stop", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
#if defined(TICKLESS_SUITE_LSI)
extern "C" void LPTIM2_IRQHandler() {
#else
extern "C" void LPTIM1_IRQHandler() {
#endif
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
    if constexpr (!Tb::on_crystal) {
        if (timebase_ok) {
            const double w = weigh_counter();
            if (w > 0.0) {
                count_hz = w;
                cycles_per_count = SysClock::hz / count_hz;
                cycles_per_tick = cycles_per_count * cpt;
            } else {
                timebase_ok = false;
                weigh_failed = true;
            }
        }
    }

    bench.letter('a', "the timebase: SysTick quiet, a second of ticks, arithmetic, monotonic", ta_timebase);
    bench.letter('b', "the lap carry, in a loop and masked", tb_laps);
    bench.letter('c', "idle_until() by hand: N ticks, due, the floor", tc_idle_until);
    bench.letter('e', "a real kernel: three periodic events for three seconds", te_kernel);
    bench.letter('g', "delay_us on the interrupt-less SysTick", tg_delay);
    bench.letter('d', "idle_until() through Stop by hand: both deep rungs, N ticks", td_stop_naps);
    bench.letter('f', "a real kernel through Stop, and one round of the manager", tf_kernel_stop);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", " timebase=",
                    timebase_ok ? timebase_name : "FAILED", brio::crlf);
        if (weigh_failed) {
            brio::print(serial, "boot: the LSI counter did not count (no count edge within 1 ms): not weighed, "
                                "the timebase FAILED (letter a)", brio::crlf);
        }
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
