// test_stm32f4_power - the reference bench suite for the STM32F4's
// STOPPING half: stm32f4/pwr.hpp (RM0390 ch. 5 on the bench part, RM0090
// ch. 5 and RM0383 ch. 5 on its siblings, the whole of it),
// stm32f4/sleep.hpp (util/power.hpp's depth ladder on this silicon, and
// the RTC-backed timebase that lifts its restriction) and the DYNAMIC
// CLOCK the way down needs (stm32f4/clock.hpp's Rates<> + DynamicClock).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The RTC's wake-up timer is the alarm, its calendar is
// the wall clock, the console is the board's own ST-LINK virtual COM
// port, and no flash is written and no option byte touched.
//
// THE WALL CLOCK IS THE RTC, AND IT HAS TO BE. Every TIM of this family
// lives in the 1.2 V domain and stops in Stop; SysTick rides HCLK and
// stops with it; the RTC does not. So this suite runs the calendar with
// the prescalers split the OTHER way from the chapter's advice -
// PREDIV_A 0 and PREDIV_S 32767, which puts ck_apre at the root's full
// rate and makes the sub-second counter a 30.5 us stopwatch that keeps
// counting with every clock in the chip stopped. The kernel's own
// millis() is the SUBJECT of half these letters and never the judge.
//
// THE CLOCK IS DYNAMIC, and that is a subject too: the suite's SysClock
// is a DynamicClock over a pack of rates from the board's own root down
// to the 16 MHz HSI, with the kernel ticker and the console among the
// users it commits. Letter f walks it; letter d USES it, dropping to the
// HSI so that a Stop's wake can be weighed without the PLL's restart
// buried in the same number.
//
// THE BACKSTOP IS THE IWDG, armed once in main() at about 32 seconds and
// refreshed at the top of every letter and inside every long loop. It
// cannot be turned off again (RM0390 21.3), which is the point: a sleep
// with no wake behind it costs one reboot and a banner instead of a
// board that has to be re-flashed.
//
// What is exercised, letter by letter:
//   a  the block and the ladder: SLEEPDEEP and PDDS as the two-register
//      pair they are, the Stop's four price bits and their refusals,
//      `armed()` as a read of the silicon, and the four rungs of the
//      mapping this target chose - with Standby ENFORCED off the ladder
//   b  Sleep, the shallow rung: the tick keeps running and the idle hook
//      comes back on it
//   c  STOP: kernel time stands still for the whole sleep, measured on
//      the RTC - and the system clock comes back as the HSI with the PLL,
//      the HSE and over-drive gone, which the site's resume_clock() puts
//      right
//   d  the wake-up cost of each regulator variant, weighed at 16 MHz on
//      the HSI where no PLL restart hides inside it, against DS10693
//      table 36
//   e  the SYSCLK restore: how long it takes to get from a Stop's HSI
//      back to the board's top rate, and that it works with the
//      peripheral clocks the manual's boot recipe would have had off
//   f  the DynamicClock ladder walked up and down, every rate weighed
//      against the LSE and the console re-based at each step
//   g  a Stop through a REAL KERNEL: the vote round, a standing lock,
//      the deadline guard, the first-event-after-wake contract, and the
//      PLAIN site's honest restriction (an armed time event matures LATE
//      by the sleep)
//   h  THE TIMED SITE: the same deadline met on the wall, never early,
//      with the frozen span handed back to the ticker
//   i  the surface nothing on this board can stage: the PVD at every
//      threshold and its EXTI line, the wake-up pins and the one flag
//      they share, the backup regulator, and the DBGMCU bits AS FOUND
//   j  a crystal's fall inside a delay_us() in progress, staged by hand
//      from the tick's interrupt - SYSCLK to the HSI, the PLL and the
//      crystal off, the failure body run through its flag's seam - from
//      the board's top rate (a fall to a slower clock) and from the
//      crystal undivided (8 MHz, to a FASTER one; 25 MHz on the STM32F411,
//      slower again), the wait timed on the RTC's wall
//   k  a wait asked from a handler inside a switch is refused, and served
//      outside one: the handler (TIM11's vector, made pending by a clock
//      user listed after the tick) calls delay_us(20) inside commit() and
//      from main context with no switch (util/test_rate.hpp's
//      switch_refusal_letter)
//   l  a wait asked from the handler that wakes the chip from a Stop the
//      sleep site armed at the top rate is refused; served once that
//      handler's restore() has put the rate back, the Stop still armed;
//      refused again in the wake of a second Stop under the same arm; and
//      served once disarm() has put the rate back (util/test_rate.hpp's
//      stop_refusal_verdicts)
//   w  THE WFE PATH, Pwr::enter(sleep, true), with PRIMASK set: an event
//      waiting ends it at once; emptied, the masked tick does not and the
//      RTC's EXTI line in event mode does; with SEVONPEND the masked tick's
//      pend does
//
//   s  (by name only) STANDBY. The 1.2 V domain is powered off and the
//      wake comes back THROUGH THE RESET VECTOR, so this letter reboots
//      the board and resumes from an RTC backup register - which is what
//      a program without SRAM has to do. Not in `z`. Run it with
//          brio run <board> s --app test_stm32f4_power
//                  --expect="pass," --timeout 60
//
// build: boards = f429zi,f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time_event.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/delay.hpp"
#include "stm32f4/dwt.hpp"
#include "stm32f4/exti.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/pwr.hpp"
#include "stm32f4/reset.hpp"
#include "stm32f4/rtc.hpp"
#include "stm32f4/sleep.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/tim.hpp"
#include "stm32f4/usart.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_rate.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using P = brio::Managed<brio::Stm32f4Platform<>>;   // managed: a power manager runs here, every vote commits

#if defined(STM32F429xx)
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr uint8_t console_instance = 1;
#elif defined(STM32F469xx)
constexpr UartPins console_pins{.tx = {'B', 10, PinFunction::af7}, .rx = {'B', 11, PinFunction::af7}};
constexpr uint8_t console_instance = 3;
#elif defined(STM32F411xE)
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr uint8_t console_instance = 1;
#else
constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
constexpr uint8_t console_instance = 2;
#endif

using Serial = Uart<console_instance, console_pins>;
constexpr Serial serial;

// ---------------------------------------------------------------------------
// The rate pack: the board's top rate first (the boot rate), the 16 MHz
// HSI last. Every rate is a TUPLE - root, PLL ratio, regulator scale,
// over-drive, flash latency, both APB prescalers - and naming the rate
// names all six.
// ---------------------------------------------------------------------------
#if defined(STM32F411xE)
// Three rungs beside the crystal's PLL: 92 MHz from the PLL FED BY THE HSI
// (in scale 1, above scale 2's 84 MHz ceiling; 92 and not 96 because the
// rung carries the RC's tolerance, and DS10314 table 39's +4.5 % over -40 to
// 105 C makes 92 MHz 96.1, inside the part's 100 MHz and PCLK1's 50, where
// 96 would reach 100.3), 84 MHz, the one rate of the
// pack in regulator scale 2's band (RM0383 5.1.3 and the reserve's ladder:
// scale 3 to 64 MHz, scale 2 to 84, scale 1 to 100), and the 25 MHz crystal
// UNDIVIDED, Clock<hse> with no PLL - the root no board's boot rate uses.
using R0 = Clock<ClockSource::pll_hse, 100'000'000, 25'000'000>;
using R2a = Clock<ClockSource::pll_hsi, 92'000'000>;
using R1 = Clock<ClockSource::pll_hse, 84'000'000, 25'000'000>;
using R2 = Clock<ClockSource::pll_hse, 48'000'000, 25'000'000>;
using Rh = Clock<ClockSource::hse, 25'000'000, 25'000'000>;
using R3 = Clock<ClockSource::hsi, 16'000'000>;
using RatePack = Rates<R0, R2a, R1, R2, Rh, R3>;
using Rb = Rh;   // letter j's second fall starts at the crystal undivided: 25 MHz, ABOVE the HSI's 16
#define POWER_SCALE2_AND_PLL_HSI 1
#define POWER_HSE_UNDIVIDED 1
#elif defined(STM32F429xx) || defined(STM32F469xx)
using R0 = Clock<ClockSource::pll_hse, 180'000'000, 8'000'000>;
using R1 = Clock<ClockSource::pll_hse, 168'000'000, 8'000'000>;
using R2 = Clock<ClockSource::pll_hse, 120'000'000, 8'000'000>;
using R3 = Clock<ClockSource::pll_hse, 84'000'000, 8'000'000>;
using R4 = Clock<ClockSource::pll_hse, 48'000'000, 8'000'000>;
// The 8 MHz crystal UNDIVIDED, the one rate of the pack under the HSI's 16:
// letter j's fall to a faster clock starts here.
using Rb = Clock<ClockSource::hse, 8'000'000, 8'000'000>;
using R5 = Clock<ClockSource::hsi, 16'000'000>;
using RatePack = Rates<R0, R1, R2, R3, R4, Rb, R5>;
#else
// Two rungs the STM32F429 and STM32F469 packs have not: 144 MHz, the one rate of the pack
// in regulator scale 2's band (RM0390 3.4.1 note: scale 3 to 120 MHz, scale 2
// to 144), and 96 MHz from the PLL FED BY THE HSI - the root no board's
// boot rate uses.
using R0 = Clock<ClockSource::pll_hse, 180'000'000, 8'000'000, HseMode::bypass>;
using R1 = Clock<ClockSource::pll_hse, 168'000'000, 8'000'000, HseMode::bypass>;
using R1a = Clock<ClockSource::pll_hse, 144'000'000, 8'000'000, HseMode::bypass>;
using R2 = Clock<ClockSource::pll_hse, 120'000'000, 8'000'000, HseMode::bypass>;
using R2a = Clock<ClockSource::pll_hsi, 96'000'000>;
using R3 = Clock<ClockSource::pll_hse, 84'000'000, 8'000'000, HseMode::bypass>;
using R4 = Clock<ClockSource::pll_hse, 48'000'000, 8'000'000, HseMode::bypass>;
// The ST-LINK's 8 MHz UNDIVIDED, the one rate of the pack under the HSI's
// 16: letter j's fall to a faster clock starts here.
using Rb = Clock<ClockSource::hse, 8'000'000, 8'000'000, HseMode::bypass>;
using R5 = Clock<ClockSource::hsi, 16'000'000>;
using RatePack = Rates<R0, R1, R1a, R2, R2a, R3, R4, Rb, R5>;
#define POWER_SCALE2_AND_PLL_HSI 1
#endif

/// Letters k and l's handler pended: TIM11's vector (shared with TIM1's
/// trigger and commutation; nothing here starts either timer), pending
/// until the core takes it - which, with interrupts enabled, is before
/// set_pending_now() returns.
struct PendTim11 {
    static void pend() { Nvic::set_pending_now(Tim<11>::irq()); }
};
/// Letter k's probe (WaitCheck: the suite's Probe is an object of letter g), listed after the tick: its handler runs inside
/// commit() once the tick has restarted at the new rate.
using WaitCheck = WaitProbe<PendTim11>;

using SysClock = DynamicClock<RatePack, Ticker, Serial, WaitCheck>;

using SysClockRounds = brio::RateRound<brio::Managed<brio::Stm32f4Platform<>, SysClock>>;   // its one switch: a clock round
constexpr SysClock clock;

constexpr uint8_t hsi_rate_index = SysClock::rate_count - 1u;

/// The ruler of the suite's time-outs: the DWT's cycle counter, started in
/// main(), converted at the TOP rate of the ladder (R0). At a lower rung a
/// budget lasts longer in wall time - harmless for a time-out, and no wait
/// here times a span on it. The counter runs through a Sleep and stops in
/// a Stop (stm32f4/dwt.hpp), so no wait on it spans a Stop.
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return R0::hz; }
};
static_assert(CycleRuler<Ruler>);

// ---------------------------------------------------------------------------
// The RTC as the wall clock and as the alarm
// ---------------------------------------------------------------------------
//
// The board with a crystal runs the calendar on it; the one without runs
// it on the LSI, an RC oscillator the datasheet only bounds - so the
// STATED rate there is deliberately the top of that bound, which is the
// direction the timed site's contract wants (late, never early) and the
// direction that makes every microsecond printed here a lower bound.

#if defined(STM32F429xx)
constexpr RtcClockSource rtc_source = RtcClockSource::lsi;
constexpr uint32_t stated_rtcclk_hz = 47'000;   // DS10693's LSI upper bound
#else
constexpr RtcClockSource rtc_source = RtcClockSource::lse;
constexpr uint32_t stated_rtcclk_hz = 32'768;
#endif

constexpr TimedSleepConfig timed_cfg{.rtcclk_hz = stated_rtcclk_hz,
                                     .source = rtc_source,
                                     .wipe_domain = true,
                                     .fast_clock = RtcWakeupClock::div16};

using Site = Stm32f4SleepSite<SysClock>;
using TimedSite = Stm32f4TimedSleepSite<P, SysClock, timed_cfg>;

TestBench<Serial> bench;

/// True while the RTC_WKUP vector belongs to the timed site; false while
/// a letter drives the wake-up timer itself.
volatile bool site_owns_wakeup = false;
volatile uint16_t wakeup_count = 0;

/// What RTCCLK really is, in hertz - WEIGHED, not stated: the crystal is
/// 32768 within its tens of ppm, but the LSI is an RC oscillator the
/// datasheet only bounds (17..47 kHz), and a wall read in its ticks is
/// worth nothing until the ticks have been counted against the core's
/// own clock. weigh_wall() does that once, the first time a letter asks
/// whether the wall is up; until then the stated rate stands (the site's
/// contract keeps the STATED rate on purpose: late, never early).
uint32_t rtcclk_hz = stated_rtcclk_hz;
bool wall_weighed = false;
/// A crystal is trusted at its stated rate (tens of ppm, below what a
/// millisecond ruler can add); the LSI is weighed.
constexpr bool wall_is_crystal = rtc_source == RtcClockSource::lse;

/// How many sub-second ticks make one CALENDAR second: PREDIV_S + 1,
/// whatever split is in force (the timed site owns the split, and a
/// helper that had baked it in would report nonsense after letter h).
uint32_t wall_ticks_per_second() {
    return static_cast<uint32_t>(Rtc::prescalers().sync) + 1u;
}
uint32_t wall_modulus() { return 60u * wall_ticks_per_second(); }

/// What one sub-second tick is worth in real time: ck_apre, which is
/// RTCCLK over PREDIV_A + 1.
uint32_t wall_hz() {
    return rtcclk_hz / (static_cast<uint32_t>(Rtc::prescalers().async) + 1u);
}

/// Sub-second ticks since the top of the minute, or 0xFFFFFFFF when the
/// calendar could not be read coherently.
uint32_t wall() {
    RtcReading r{};
    if (!Rtc::read(r)) {
        return 0xFFFFFFFFu;
    }
    const uint32_t per = wall_ticks_per_second();
    return static_cast<uint32_t>(r.time.second) * per + (per - 1u - r.subsecond);
}

uint32_t wall_delta(uint32_t from, uint32_t to) {
    return (to >= from) ? (to - from) : (wall_modulus() - from + to);
}
uint32_t wall_us(uint32_t ticks) {
    return static_cast<uint32_t>((static_cast<uint64_t>(ticks) * 1'000'000ULL) / wall_hz());
}
uint32_t wall_ms(uint32_t ticks) { return wall_us(ticks) / 1000u; }

/// Count the sub-second ticks over a quarter of a second of kernel tick
/// (the ticker rides the core clock, HSE-derived: the ruler) and derive
/// RTCCLK from them through the prescaler in force.
void weigh_wall() {
    if (wall_is_crystal) {
        wall_weighed = true;
        return;
    }
    // Both ends on a sub-second tick EDGE, so the wall's own granularity
    // (one ck_apre tick, 4 ms at the reset prescalers) drops out and what
    // remains is the millisecond ruler's edge over two seconds: 500 ppm.
    auto edge = [] {
        const uint32_t w = wall();
        // A sub-second tick is 4 ms at the reset prescalers; 50 ms is the
        // time-out, and a wall that does not move fails the weighing below.
        (void)brio::wait_until<Ruler>([&] { return wall() != w; }, 50'000);
        return wall();
    };
    const uint32_t w0 = edge();
    const uint32_t k0 = Ticker::millis();
    if (!brio::wait_until<Ruler>([&] { return Ticker::millis() - k0 >= 2000u; }, 4'000'000)) {
        return;   // the tick stopped: the wall stays unweighed
    }
    const uint32_t w1 = edge();
    const uint32_t k1 = Ticker::millis();
    if (w0 == 0xFFFFFFFFu || w1 == 0xFFFFFFFFu || k1 == k0) {
        return;
    }
    const uint32_t apre_hz =
        static_cast<uint32_t>((static_cast<uint64_t>(wall_delta(w0, w1)) * 1000ULL) / (k1 - k0));
    rtcclk_hz = apre_hz * (static_cast<uint32_t>(Rtc::prescalers().async) + 1u);
    wall_weighed = true;
    print(serial, "  RTCCLK weighed against the core: ", rtcclk_hz, " Hz (", stated_rtcclk_hz,
          " stated - the LSI's bound, which the timed site keeps on purpose)", crlf);
}

/// True when the wall can be read at all - every measuring letter asks
/// first rather than printing a number taken from a stopped counter - and
/// the first time it can, it is weighed.
bool wall_up() {
    if (wall() == 0xFFFFFFFFu) {
        return false;
    }
    if (!wall_weighed) {
        weigh_wall();
    }
    return true;
}

bool within(uint32_t v, uint32_t lo, uint32_t hi) { return v >= lo && v <= hi; }

/// Spin to the next kernel-tick boundary. A deadline of N ticks matures
/// at the N-th BOUNDARY after it is armed, so arming it mid-tick makes
/// the wall span up to one millisecond short of N - a property of a
/// 1 kHz tick and not of any sleep. Every wall-judged deadline in this
/// suite is armed from a boundary, which takes that millisecond out of
/// the measurement instead of out of the verdict.
void at_tick_edge() {
    const uint32_t t = Ticker::ticks();
    // A tick is 1 ms; a stopped tick leaves the deadline unaligned, which
    // the wall-judged verdicts after it show.
    (void)brio::wait_until<Ruler>([&] { return Ticker::ticks() != t; }, 5'000);
}

// ---------------------------------------------------------------------------
// The watchdog backstop and the console
// ---------------------------------------------------------------------------
bool feed_iwdg = false;
void feed() {
    if (feed_iwdg) {
        Iwdg::refresh();
    }
}

/// Wait for the console to be physically empty. Called before anything
/// that is measured on the wall: a line of verdict is four milliseconds
/// at 115200, and a drain placed inside a measurement is the measurement.
///
/// AND THE RING BEING EMPTY IS NOT THE WIRE BEING EMPTY: the last
/// character is still in the shift register when the ring empties, and a
/// Stop taken at that instant kills PCLK1 in the middle of it - measured,
/// the line's own CRLF lost and the host resynchronizing several bytes
/// into the next line. `tx_idle()` is the wire's (the ring empty and TC
/// set, stm32f4/usart.hpp).
/// A wedged console (false after 200 ms of the top rate's cycles) shows
/// in the wall-judged verdicts after it, so the answer is dropped here.
void console_drain() {
    (void)brio::console_drain<Ruler, Serial>();
}

/// The three DBGMCU bits at the very first instruction of main(), before
/// anything took them down. A probe leaves them set and they survive
/// every reset but a power-on, so what a Stop does on this board depends
/// on what somebody else left there.
bool dbg_sleep_at_boot = false;
bool dbg_stop_at_boot = false;
bool dbg_standby_at_boot = false;
/// And PWR_CSR's two flags, likewise: SBF and WUF outlive a system reset.
bool sbf_at_boot = false;
bool wuf_at_boot = false;
uint32_t reset_flags_at_boot = 0;
/// The calendar's place in its day at the first lines of main(), before
/// TimedSite::init() touches the domain (standby_day_ticks()): letter s's
/// stopwatch across a Standby.
uint32_t day_ticks_at_boot = 0xFFFFFFFFu;

/// True while a Tenuto is the thing being pumped: the RTC handler posts
/// the wake into it only then (letters g and h), and never while a letter
/// is driving the wake-up timer by hand.
volatile bool kernel_running = false;

// =============================================================================
// a - the block and the ladder
// =============================================================================
void ta_block() {
    feed();
    print(serial, "  PWR_CR ", hex(Pwr::cr()), "  PWR_CSR ", hex(Pwr::csr()),
          "  VOS scale ", static_cast<uint32_t>(Pwr::scale()),
          Pwr::scale_ready() ? " (ready)" : " (not ready)",
          Pwr::over_drive_active() ? ", over-drive ACTIVE" : ", no over-drive", crlf);
    bench.verdict("the block answers through its APB1 gate", Pwr::bus_clock());

    // ---- SLEEPDEEP and PDDS as one pair ------------------------------------
    (void)Pwr::arm(PwrMode::sleep);
    bench.verdict("arm(sleep) is SLEEPDEEP clear, whatever PDDS holds",
                  !Pwr::deep_sleep() && Pwr::mode() == PwrMode::sleep);
    (void)Pwr::arm(PwrMode::stop);
    bench.verdict("arm(stop) is SLEEPDEEP set and PDDS clear",
                  Pwr::deep_sleep() && !Pwr::power_down_deep_sleep() &&
                      Pwr::mode() == PwrMode::stop);
    (void)Pwr::arm(PwrMode::standby);
    bench.verdict("arm(standby) is both", Pwr::deep_sleep() &&
                                              Pwr::power_down_deep_sleep() &&
                                              Pwr::mode() == PwrMode::standby);
    Pwr::power_down_deep_sleep(false);
    (void)Pwr::arm(PwrMode::sleep);
    bench.verdict("and mode() is a pure read of the two registers, not a mirror",
                  Pwr::mode() == PwrMode::sleep);

    // ---- the four price bits ------------------------------------------------
    bench.verdict("the plain Stop configuration is written and read back",
                  Pwr::stop_config(StopConfig{}) &&
                      Pwr::stop_config().regulator == StopRegulator::main &&
                      !Pwr::stop_config().flash_power_down);
    const StopConfig lp{StopRegulator::low_power, true, false, false};
    bench.verdict("the low-power regulator with the flash in power-down too",
                  Pwr::stop_config(lp) &&
                      Pwr::stop_config().regulator == StopRegulator::low_power &&
                      Pwr::stop_config().flash_power_down);
    const StopConfig lv{StopRegulator::low_power, true, true, false};
    const bool lv_ok = Pwr::stop_config(lv);
    print(serial, "  this part ", pwr_has_low_voltage_stop() ? "has" : "has NO",
          " the low-voltage pair and ", pwr_has_under_drive() ? "has" : "has NO",
          " the under-drive field; the FISSR/FMSSR pair is ",
          Pwr::has_flash_stop_while_run ? "present" : "absent", crlf);
    bench.verdict("the low-voltage mode is taken where the part has it and "
                  "refused where it has not",
                  lv_ok == pwr_has_low_voltage_stop() &&
                      (!lv_ok || Pwr::stop_config().low_voltage));
    bench.verdict("under-drive without the low-voltage mode it modifies is "
                  "refused everywhere (RM0390 table 17)",
                  !Pwr::stop_config(StopConfig{StopRegulator::main, true, false, true}));
    const StopConfig ud{StopRegulator::low_power, true, true, true};
    bench.verdict("and under-drive ON TOP of it is taken exactly where the "
                  "field exists",
                  Pwr::stop_config(ud) == pwr_has_under_drive());
    (void)Pwr::stop_config(StopConfig{});

    // ---- the site's mapping -------------------------------------------------
    bench.verdict("none maps to Sleep, and armed() says so",
                  Site::arm(SleepDepth::none) && Site::armed() == SleepDepth::none);
    bench.verdict("light maps to the SAME mode - between Sleep and Stop this "
                  "family has nothing",
                  Site::arm(SleepDepth::light) && Site::armed() == SleepDepth::none &&
                      Pwr::mode() == PwrMode::sleep);
    bench.verdict("standby maps to a Stop on the main regulator",
                  Site::arm(SleepDepth::standby) && Site::armed() == SleepDepth::standby &&
                      Pwr::mode() == PwrMode::stop &&
                      Pwr::stop_config().regulator == StopRegulator::main);
    bench.verdict("deep maps to a Stop on the low-power regulator with the "
                  "flash in power-down",
                  Site::arm(SleepDepth::deep) && Site::armed() == SleepDepth::deep &&
                      Pwr::mode() == PwrMode::stop &&
                      Pwr::stop_config().regulator == StopRegulator::low_power &&
                      Pwr::stop_config().flash_power_down);

    // ---- Standby is off the ladder, and the site takes PDDS down -----------
    Pwr::power_down_deep_sleep(true);
    const bool pdds_before = Pwr::power_down_deep_sleep();
    const bool armed_deep = Site::arm(SleepDepth::deep);
    bench.verdict("no rung reaches Standby: a PDDS left standing by anything "
                  "else is CLEARED by the next arm()",
                  pdds_before && armed_deep && !Pwr::power_down_deep_sleep());
    Site::disarm();
    bench.verdict("disarm() puts the shallow mode back", Site::armed() == SleepDepth::none &&
                                                             Pwr::mode() == PwrMode::sleep);

    // ---- the wake-up pins ---------------------------------------------------
    print(serial, "  wake-up pins bonded: ", static_cast<uint32_t>(Pwr::wakeup_pin_count));
    for (uint8_t n = 1; n <= 3u; ++n) {
        const PwrWakeupPad pad = Pwr::wakeup_pad(n);
        if (pad.known) {
            print(serial, "  WKUP", static_cast<uint32_t>(n), " = P",
                  static_cast<char>(pad.port), static_cast<uint32_t>(pad.pin));
        }
    }
    print(serial, crlf);
    bench.verdict("WKUP1 is PA0 and pin 1 exists on every part",
                  Pwr::wakeup_pin_present(1) && Pwr::wakeup_pad(1).known &&
                      Pwr::wakeup_pad(1).port == 'A' && Pwr::wakeup_pad(1).pin == 0);
    bench.verdict("a pin this part does not bond is refused, not written",
                  Pwr::wakeup_pin_present(4) == false && !Pwr::wakeup_pin(4, true));
}

// =============================================================================
// b - Sleep, the shallow rung
// =============================================================================
void tb_sleep() {
    feed();
    if (!wall_up()) {
        bench.verdict("the wall clock reads", false);
        return;
    }
    site_owns_wakeup = false;

    // The tick is the only wake: nothing else is armed, so a WFI here
    // lasts at most one millisecond.
    (void)Site::arm(SleepDepth::light);
    console_drain();
    const uint32_t k0 = Ticker::millis();
    const uint32_t w0 = wall();
    for (uint16_t i = 0; i < 100u; ++i) {
        Pwr::wait_for_interrupt();
    }
    const uint32_t w1 = wall();
    const uint32_t k1 = Ticker::millis();
    // Read while the site is still armed: disarm() itself arms the
    // shallow mode, so a read after it would judge disarm()'s store.
    const bool deep_while_armed = Pwr::deep_sleep();
    Site::disarm();

    const uint32_t wall_span = wall_ms(wall_delta(w0, w1));
    print(serial, "  100 WFIs in Sleep: ", k1 - k0, " ms of kernel tick, ", wall_span,
          " ms of wall", crlf);
    bench.verdict("Sleep keeps HCLK and SysTick: the tick counted the sleep",
                  within(k1 - k0, 95u, 110u));
    bench.verdict("and the wall agrees with it - nothing stood still",
                  within(wall_span, 95u, 110u));
    bench.verdict("the mode really was Sleep: SLEEPDEEP was clear while the site was armed",
                  !deep_while_armed);

    // The wake cost, differenced against a control that does not sleep.
    (void)Site::arm(SleepDepth::light);
    console_drain();
    const uint32_t a0 = wall();
    for (uint16_t i = 0; i < 200u; ++i) {
        Pwr::wait_for_interrupt();
    }
    const uint32_t a1 = wall();
    Site::disarm();
    print(serial, "  200 tick-woken sleeps took ", wall_us(wall_delta(a0, a1)),
          " us of wall (200 kernel ticks is 200000 us; the excess is the "
          "wake and the loop)", crlf);
    bench.verdict("a Sleep's wake is far below one tick - the sleeps did not "
                  "cost a tick between them",
                  within(wall_ms(wall_delta(a0, a1)), 195u, 215u));
}

// =============================================================================
// c - a Stop, the frozen tick and the clock that comes back
// =============================================================================
void tc_stop() {
    feed();
    if (!wall_up()) {
        bench.verdict("the wall clock reads", false);
        return;
    }
    site_owns_wakeup = false;
    wakeup_count = 0;
    Nvic::enable(Rtc::wakeup_irq());

    // 200 ms on the fast clock: RTCCLK / 16 counts. THE ALARM IS
    // PROGRAMMED AFTER THE WALL IS STAMPED, because the wake-up timer
    // starts counting the moment WUTE goes up - a console drain between
    // the two would be time the alarm had already spent (measured: five
    // milliseconds of it).
    const uint32_t fast_hz = rtcclk_hz / 16u;
    const uint32_t reload = (200u * fast_hz) / 1000u - 1u;

    console_drain();
    const uint32_t k0 = Ticker::millis();
    const uint32_t w0 = wall();
    const bool alarm = Rtc::set_wakeup(RtcWakeupClock::div16, reload, true);
    (void)Site::arm(SleepDepth::standby);   // a Stop on the main regulator
    Pwr::wait_for_interrupt();
    // NOTHING MAY BE PRINTED HERE: the core is on the HSI with the
    // console's divisor meant for the top rate. Everything is captured
    // and judged after the restore.
    const uint32_t w1 = wall();
    const SysclkSource after = Rcc::sysclk_status();
    const VoltageScale scale_after = Pwr::scale();
    const bool vosrdy_after = Pwr::scale_ready();
    const bool od_after = Pwr::over_drive_active();
    const bool pll_after = Rcc::pll_ready();
    const bool hse_after = Rcc::hse_ready();
    const uint32_t r0 = wall();
    Site::disarm();   // resume_clock() lives here
    const uint32_t r1 = wall();
    const uint32_t k1 = Ticker::millis();

    Rtc::clear_wakeup();
    Nvic::disable(Rtc::wakeup_irq());

    const uint32_t slept_ms = wall_ms(wall_delta(w0, w1));
    const uint32_t restore_us = wall_us(wall_delta(r0, r1));
    print(serial, "  the alarm was placed at reload ", reload, " on RTCCLK/16 (",
          fast_hz, " Hz); the Stop lasted ", slept_ms, " ms of wall and the kernel "
          "tick moved ", k1 - k0, " ms", crlf);
    print(serial, "  at the first instruction after the wake: SYSCLK ",
          after == SysclkSource::hsi ? "HSI" : (after == SysclkSource::pll ? "PLL" : "HSE"),
          ", the VOS field still reads scale ", static_cast<uint32_t>(scale_after),
          " (VOSRDY ", vosrdy_after ? "up" : "down", "), over-drive ", od_after ? "on" : "off",
          ", PLL ", pll_after ? "locked" : "off", ", HSE ", hse_after ? "ready" : "off",
          "; the restore took ", restore_us, " us", crlf);
    print(serial, "  DBG_STOP was ", dbg_stop_at_boot ? "SET" : "clear", " at boot and is ",
          Pwr::debug_in_stop() ? "SET" : "clear",
          " now - set, it would have kept HCLK alive through the Stop above", crlf);

    bench.verdict("the alarm was programmed", alarm);
    bench.verdict("the wake really came from the RTC", wakeup_count >= 1u);
    bench.verdict("the Stop lasted what the alarm asked for, on the wall",
                  within(slept_ms, 195u, 215u));
    bench.verdict("KERNEL TIME STOOD STILL for the whole of it - SysTick rides "
                  "HCLK and HCLK stopped",
                  (k1 - k0) < 10u);
    bench.verdict("the core came back ON THE HSI, as 5.3.5 says", after == SysclkSource::hsi);
    bench.verdict("with the PLL and the HSE off", !pll_after && !hse_after);
    bench.verdict("over-drive is CLEARED BY HARDWARE on the way out (5.4.1: "
                  "ODEN and ODSWEN are 'cleared automatically by hardware after "
                  "exiting from Stop mode')",
                  !od_after);
    bench.verdict("but the VOS FIELD is not touched: 5.1.3 forces the "
                  "regulator's ACTIVE scale to 3 while the PLL is off and "
                  "leaves the programmed value where it was",
                  scale_after == SysClock::rate_regime(SysClock::rate_index()).scale);
    bench.verdict("the site's disarm() put the whole tree back",
                  Rcc::sysclk_status() == SysClock::rate_source(SysClock::rate_index()));
}

// =============================================================================
// d - the regulator variants, weighed where no PLL restart hides
// =============================================================================
struct Variant {
    const char* name;
    StopConfig cfg;
    bool present;
    uint32_t typ_us;   ///< DS10693 table 36's typical, for comparison only
};

void td_variants() {
    feed();
    if (!wall_up()) {
        bench.verdict("the wall clock reads", false);
        return;
    }
    site_owns_wakeup = false;
    Nvic::enable(Rtc::wakeup_irq());

    // THE MEASUREMENT IS MADE AT 16 MHz ON THE HSI, which is what makes
    // it a measurement of the WAKE and not of the PLL: after a Stop the
    // core is on the HSI already, so resume_clock() has nothing to do and
    // the only thing between two laps is the alarm, the wake and a
    // handful of instructions.
    const uint8_t was = SysClock::rate_index();
    console_drain();   // the console is a user: a byte in flight answers busy
    const bool down = SysClockRounds::set_index(hsi_rate_index) == RateChange::done;
    console_drain();

    const uint32_t fast_hz = rtcclk_hz / 16u;
    const uint32_t reload = (4u * fast_hz) / 1000u;   // about 4 ms a lap
    constexpr uint16_t laps = 32;

    const Variant variants[] = {
        {"MR", StopConfig{StopRegulator::main, false, false, false}, true, 13},
        {"LP", StopConfig{StopRegulator::low_power, false, false, false}, true, 21},
        {"MR + FPDS", StopConfig{StopRegulator::main, true, false, false}, true, 105},
        {"LP + FPDS", StopConfig{StopRegulator::low_power, true, false, false}, true, 113},
        {"LP + FPDS + low voltage",
         StopConfig{StopRegulator::low_power, true, true, false}, pwr_has_low_voltage_stop(), 0},
        {"LP + FPDS + under-drive",
         StopConfig{StopRegulator::low_power, true, true, true}, pwr_has_under_drive(), 114},
    };
    uint32_t lap_us[6] = {};
    bool measured[6] = {};

    for (uint8_t v = 0; v < 6u; ++v) {
        if (!variants[v].present) {
            continue;
        }
        feed();
        if (!Pwr::arm(PwrMode::stop, variants[v].cfg)) {
            continue;
        }
        Ticker::pause();
        const uint32_t w0 = wall();
        for (uint16_t i = 0; i < laps; ++i) {
            (void)Rtc::set_wakeup(RtcWakeupClock::div16, reload, true);
            Pwr::wait_for_interrupt();
        }
        const uint32_t w1 = wall();
        Ticker::resume();
        Rtc::clear_wakeup();
        (void)Pwr::arm(PwrMode::sleep);
        lap_us[v] = wall_us(wall_delta(w0, w1)) / laps;
        measured[v] = true;
    }

    console_drain();
    const bool back = SysClockRounds::set_index(was) == RateChange::done;
    Nvic::disable(Rtc::wakeup_irq());

    const uint32_t alarm_us = ((reload + 1u) * 1'000'000u) / fast_hz;
    print(serial, "  ", laps, " Stops a variant at 16 MHz on the HSI, the alarm ",
          alarm_us, " us apart; each lap is that plus the wake and the "
          "arming code", crlf);
    for (uint8_t v = 0; v < 6u; ++v) {
        if (!measured[v]) {
            print(serial, "  ", variants[v].name, ": absent on this part", crlf);
            continue;
        }
        print(serial, "  ", variants[v].name, ": ", lap_us[v], " us a lap, ",
              lap_us[v] > lap_us[0] ? lap_us[v] - lap_us[0] : 0u,
              " us more than the main regulator");
        if (variants[v].typ_us != 0u) {
            print(serial, " (DS10693 table 36 puts the two ",
                  variants[v].typ_us > variants[0].typ_us
                      ? variants[v].typ_us - variants[0].typ_us
                      : 0u,
                  " us apart, typical)");
        }
        print(serial, crlf);
    }

    bench.verdict("the ladder walked down to the HSI and back for the "
                  "measurement",
                  down && back && SysClock::rate_index() == was);
    bench.verdict("every variant this part has took a real Stop",
                  measured[0] && measured[1] && measured[2] && measured[3]);
    // DS10693 table 36 puts the low-power regulator eight microseconds
    // above the main one, TYPICAL - and eight microseconds is the one
    // step of this table that did not show above the HSI's own startup
    // here (the numbers are printed; the doc says what was seen). So the
    // verdict is the direction and not the size: a deeper variant is
    // never CHEAPER to leave.
    // The direction is judged to the measurement's own resolution: a lap
    // is a wall span over `laps` laps whose two ends are each read to one
    // sub-second tick (wall_us(1), 30.5 us at this suite's PREDIV_A 0 on a
    // 32768 Hz root) and whose division floors, so one lap is known to
    // within wall_us(1) / laps + 1 us either way (under 2 us here), and two
    // laps compared to twice that (4 us here). Where two variants cost the
    // same (MR and LP on the STM32F446RE: 4545 and 4546 us; the STM32F411
    // shows no step at all) the sign of the difference is that
    // resolution's.
    const uint32_t lap_slack = 2u * ((wall_us(1) + laps - 1u) / laps + 1u);
    bench.verdict("the low-power regulator is never cheaper to leave than the "
                  "main one",
                  lap_us[1] + lap_slack >= lap_us[0]);
    // The flash's own wake is the big step on one part (92 us measured
    // against DS10693's 92 typical on the STM32F446) and no step at all on
    // another (the STM32F411 leaves every variant at the same lap) - a fact
    // of the part, printed above and judged only in its direction.
    print(serial, "  the flash in power-down costs ", lap_us[2] - lap_us[1],
          " us more than the regulator alone on this part", crlf);
    // The same resolution, lap_slack above: the LP + FPDS family on the
    // STM32F446RE reads 4637 and 4638 us.
    bench.verdict("and the flash in power-down is never cheaper to leave than the "
                  "regulator alone",
                  lap_us[2] + lap_slack >= lap_us[1] && lap_us[3] + lap_slack >= lap_us[1]);
    if (measured[5]) {
        bench.verdict("under-drive is the deepest and the slowest to leave",
                      lap_us[5] + lap_slack >= lap_us[3]);
        bench.verdict("and PWR_CSR.UDRDY records that the device really entered it",
                      Pwr::under_drive_flag());
        Pwr::clear_under_drive_flag();
    }
}

// =============================================================================
// e - the SYSCLK restore
// =============================================================================
void te_restore() {
    feed();
    if (!wall_up()) {
        bench.verdict("the wall clock reads", false);
        return;
    }
    site_owns_wakeup = false;
    Nvic::enable(Rtc::wakeup_irq());

    const uint32_t fast_hz = rtcclk_hz / 16u;
    const uint32_t reload = (4u * fast_hz) / 1000u;
    constexpr uint16_t laps = 16;

    // Each lap: a real Stop (which parks the tree on the HSI, stops the
    // PLL and the HSE and drops the regulator to scale 3), then the
    // restore, bracketed on the wall. The two wall reads happen at
    // 16 MHz and cost a few microseconds of the number printed.
    (void)Site::arm(SleepDepth::standby);
    Ticker::pause();
    console_drain();
    uint32_t total = 0;
    uint32_t worst = 0;
    uint16_t restored = 0;
    for (uint16_t i = 0; i < laps; ++i) {
        (void)Rtc::set_wakeup(RtcWakeupClock::div16, reload, true);
        Pwr::wait_for_interrupt();
        const uint32_t a = wall();
        if (Site::resume_clock()) {
            ++restored;
        }
        const uint32_t b = wall();
        const uint32_t us = wall_us(wall_delta(a, b));
        total += us;
        if (us > worst) {
            worst = us;
        }
        (void)Pwr::arm(PwrMode::stop, StopConfig{});
    }
    Ticker::resume();
    Rtc::clear_wakeup();
    Site::disarm();
    Nvic::disable(Rtc::wakeup_irq());

    print(serial, "  ", laps, " restores from a real Stop back to ", SysClock::hz(),
          " Hz: ", total / laps, " us each on average, ", worst, " us at worst", crlf);
    print(serial, "  the tree is now SYSCLK ", SysClock::hz(), " Hz, PCLK1 ",
          SysClock::pclk1_hz(), " Hz, PCLK2 ", SysClock::pclk2_hz(), " Hz, scale ",
          static_cast<uint32_t>(Pwr::scale()), ", over-drive ",
          Pwr::over_drive_active() ? "on" : "off", ", ",
          static_cast<uint32_t>(FlashWaitStates::get()), " wait states", crlf);

    bench.verdict("the restore put the root back", Rcc::sysclk_status() ==
                                                       SysClock::rate_source(SysClock::rate_index()));
    bench.verdict("with the regulator at the scale the rate needs and its "
                  "VOSRDY up",
                  Pwr::scale() == SysClock::rate_regime(SysClock::rate_index()).scale &&
                      Pwr::scale_ready());
    bench.verdict("and over-drive where the rate needs it",
                  Pwr::over_drive_active() ==
                      SysClock::rate_regime(SysClock::rate_index()).over_drive);
    bench.verdict("the flash latency is the rate's own",
                  FlashWaitStates::get() ==
                      SysClock::rate_wait_states(SysClock::rate_index()));
    // The manual's boot recipe wants no peripheral clock enabled during
    // the over-drive switch (5.1.4's note: "during the Over-drive switch
    // activation, no peripheral clocks should be enabled"). A restore
    // cannot honour that - the console, the RTC and the PWR block are all
    // clocked when it runs - so sixteen of them in a row, each reporting
    // its own success, is what says the note is a boot recipe and not a
    // condition of the switch.
    bench.verdict("every one of the restores reported success, WITH the "
                  "peripheral clocks the manual's boot recipe would have had "
                  "off - the console among them",
                  restored == laps && total > 0u && worst < 100'000u);
}

// =============================================================================
// f - the DynamicClock ladder, up and down
// =============================================================================
uint32_t weigh_rate() {
    // 100 kernel ticks against the wall. The reload is hz / 1000 exactly
    // for every rate in the pack, so 100 ticks IS 100 ms if HCLK is what
    // the rate says - and the LSE is what says otherwise.
    const uint32_t k0 = Ticker::ticks();
    if (!brio::wait_until<Ruler>([&] { return Ticker::ticks() != k0; }, 5'000)) {
        return 0;   // the tick stopped: no figure, and the letter's bands fail it
    }
    const uint32_t w0 = wall();
    const uint32_t k1 = Ticker::ticks();
    if (!brio::wait_until<Ruler>([&] { return Ticker::ticks() - k1 >= 100u; }, 2'000'000)) {
        return 0;
    }
    const uint32_t w1 = wall();
    return wall_us(wall_delta(w0, w1));
}

void tf_ladder() {
    feed();
    if (!wall_up()) {
        bench.verdict("the wall clock reads", false);
        return;
    }
    const uint8_t start = SysClock::rate_index();
    bool every_rate_ran = true;
    bool every_bus_in_range = true;
    bool worst_ppm_ok = true;
    uint32_t up_us = 0;
    uint32_t down_us = 0;

    constexpr SysclkLadder ladder = sysclk_ladder();
#if defined(POWER_SCALE2_AND_PLL_HSI)
    uint8_t scale_at[16] = {};
    uint32_t ppm_at[16] = {};
    bool slow_at[16] = {};
#endif
#if defined(POWER_HSE_UNDIVIDED)
    SysclkSource sws_at[16] = {};
#endif

    // Down the pack (the pack is ordered top rate first), then up again.
    for (uint8_t i = 0; i < SysClock::rate_count; ++i) {
        feed();
        console_drain();
        const uint32_t s0 = wall();
        const bool ok = SysClockRounds::set_index(i) == RateChange::done;
        const uint32_t s1 = wall();
        down_us += wall_us(wall_delta(s0, s1));
        const uint32_t measured = weigh_rate();
        const uint32_t want = 100'000u;
        const int32_t err = static_cast<int32_t>(measured) - static_cast<int32_t>(want);
        const uint32_t ppm = static_cast<uint32_t>(err < 0 ? -err : err) * 10u;
#if defined(POWER_SCALE2_AND_PLL_HSI)
        const bool hsi_rooted = SysClock::rate_source(i) == SysclkSource::hsi ||
                                SysClock::rate_hz(i) == R2a::hz;
#else
        const bool hsi_rooted = SysClock::rate_source(i) == SysclkSource::hsi;
#endif
#if defined(POWER_SCALE2_AND_PLL_HSI)
        scale_at[i] = static_cast<uint8_t>(Pwr::scale());
        ppm_at[i] = ppm;
        slow_at[i] = err > 0;
#endif
#if defined(POWER_HSE_UNDIVIDED)
        sws_at[i] = Rcc::sysclk_status();
#endif
        print(serial, "  rate ", static_cast<uint32_t>(i), ": ", SysClock::hz(),
              " Hz (PCLK1 ", SysClock::pclk1_hz(), ", PCLK2 ", SysClock::pclk2_hz(),
              ", ", static_cast<uint32_t>(FlashWaitStates::get()), " WS, scale ",
              static_cast<uint32_t>(Pwr::scale()), Pwr::over_drive_active() ? " +OD" : "",
              ") - 100 ticks measured ", measured, " us on the wall, ", ppm,
              " ppm ", err < 0 ? "fast" : "slow", crlf);
        if (!ok || SysClock::rate_index() != i || SysClock::hz() != SysClock::rate_hz(i)) {
            every_rate_ran = false;
        }
        if (ladder.known && (SysClock::pclk1_hz() > ladder.apb1_max_hz ||
                             SysClock::pclk2_hz() > ladder.apb2_max_hz)) {
            every_bus_in_range = false;
        }
        // The bands catch a rate that is WRONG (a missed PLL, a stale
        // prescaler: an error of a factor) and say nothing about an
        // oscillator's own accuracy. What a right rate may spend: one step
        // of the wall at each end (ck_apre is RTCCLK itself under
        // PREDIV_A 0: 30.5 us on the LSE, at most 59 us on the F429's LSI
        // at its 17 kHz floor, DocID024030 table 42 - so 610 to 1180 ppm
        // of the 100 ms), the LSI's weighing against the core where it is
        // the wall (500 ppm, weigh_wall()) and the crystals' own
        // tolerance, tens of ppm: under 1800, inside the 5000 of an
        // HSE-rooted rate. An HSI-rooted one adds the RC's
        // factory-calibrated accuracy over -40 to 105 C, -8 to +4.5 % on
        // all four parts (DS10314 table 39, DS10693 table 41, DocID024030
        // table 41, DS11189 table 39): an HSI 8 % slow stretches 100 ms by
        // 1/0.92 - 1 = 86957 ppm, one 4.5 % fast shortens it by
        // 1 - 1/1.045 = 43063 ppm, each with the wall's 1800 on top. The
        // test cannot know the die's temperature, so that row is the
        // bound (DS10314 adds -8 to +5.5 % to 125 C for the F411s graded
        // so); the 25 C row (+-1 %) is a finding to print, not a verdict.
        constexpr uint32_t hse_band_ppm = 5'000u;
        constexpr uint32_t hsi_slow_ppm = 86'957u + 1'800u;
        constexpr uint32_t hsi_fast_ppm = 43'063u + 1'800u;
        const uint32_t band = !hsi_rooted ? hse_band_ppm : (err > 0 ? hsi_slow_ppm : hsi_fast_ppm);
        if (ppm > band) {
            worst_ppm_ok = false;
        }
    }
    for (uint8_t i = SysClock::rate_count; i > 0u; --i) {
        feed();
        console_drain();
        const uint32_t s0 = wall();
        const bool ok = SysClockRounds::set_index(static_cast<uint8_t>(i - 1u)) == RateChange::done;
        const uint32_t s1 = wall();
        up_us += wall_us(wall_delta(s0, s1));
        if (!ok) {
            every_rate_ran = false;
        }
    }
    (void)brio::drained_switch<Ruler, Serial>([&] { return SysClockRounds::set_index(start); });
    console_drain();

    print(serial, "  ", static_cast<uint32_t>(SysClock::rate_count),
          " rates walked down and up: ", down_us / SysClock::rate_count,
          " us a switch downward, ", up_us / SysClock::rate_count,
          " us upward (both include the park on the HSI, which every switch "
          "of this family makes)", crlf);

    bench.verdict("every rate of the pack came up and reported itself",
                  every_rate_ran);
    bench.verdict("every rate's tick agreed with the wall - the PLL, the "
                  "prescalers and the ticker's reload all followed",
                  worst_ppm_ok);
    bench.verdict("and no APB was ever left above its ceiling",
                  every_bus_in_range);
    bench.verdict("the console and the ticker are among the users the pack "
                  "rebases - which is why these lines are legible at every "
                  "rate, and why a driver forgotten in the list would not "
                  "compile",
                  clock_follows<SysClock, Serial>() && clock_follows<SysClock, Ticker>());
    bench.verdict("the ladder ended where it started",
                  SysClock::rate_index() == start && SysClock::hz() == SysClock::rate_hz(start));
#if defined(POWER_SCALE2_AND_PLL_HSI)
    // The rungs only these packs have, by their index in each. The scale-2
    // rate sits between a scale-1 rate above it and a scale-3 rate below.
#if defined(STM32F411xE)
    constexpr uint8_t i_scale2 = 2;   // 84 MHz
    constexpr uint8_t i96 = 1;       // the HSI's PLL, 92 MHz here
    constexpr uint32_t scale2_hz = 84'000'000u;
    constexpr uint32_t pll_hsi_hz = 92'000'000u;
    // The HSI's accuracy the bound takes: DS10314 table 39's -8 to +4.5 %
    // over -40 to 105 C (this board's HSI runs some 4 % slow, outside the
    // -10 to 85 C row's +-4 %: docs/stm32f4/clock.md), with the wall's
    // 1800 ppm - the bands the loop above gives an HSI-rooted rate, slow
    // and fast.
    constexpr uint32_t pll_hsi_slow_ppm = 86'957u + 1'800u;
    constexpr uint32_t pll_hsi_fast_ppm = 43'063u + 1'800u;
    constexpr const char* pll_hsi_sheet = "DS10314 table 39: -8 to +4.5 % from -40 to 105 C";
#else
    constexpr uint8_t i_scale2 = 2;   // 144 MHz
    constexpr uint8_t i96 = 4;
    constexpr uint32_t scale2_hz = 144'000'000u;
    constexpr uint32_t pll_hsi_hz = 96'000'000u;
    constexpr uint32_t pll_hsi_slow_ppm = 40'000u;
    constexpr uint32_t pll_hsi_fast_ppm = 40'000u;
    constexpr const char* pll_hsi_sheet = "DS10693 table 41: 4 % from -10 to 85 C";
#endif
    static_assert(SysClock::rate_hz(i_scale2) == scale2_hz && SysClock::rate_hz(i96) == pll_hsi_hz &&
                  SysClock::rate_regime(i_scale2).scale == VoltageScale::scale2);
    const uint32_t pll_hsi_band_ppm = slow_at[i96] ? pll_hsi_slow_ppm : pll_hsi_fast_ppm;
    print(serial, "  ", scale2_hz / 1'000'000u, " MHz ran at scale ", scale_at[i_scale2], " (", ppm_at[i_scale2],
          " ppm); ", pll_hsi_hz / 1'000'000u, " MHz from the HSI-fed PLL at scale ", scale_at[i96], " (", ppm_at[i96],
          slow_at[i96] ? " slow" : " fast",
          " ppm against the crystal's wall, bound ", pll_hsi_band_ppm, " from ", pll_hsi_sheet, ")", crlf);
    bench.verdict("REGULATOR SCALE 2 is what the pack's scale-2 rate runs at - the one rate of the pack in "
                  "its band - between scale 1 above it and scale 3 below",
                  scale_at[i_scale2] == 2u && scale_at[i_scale2 - 1u] == 1u && scale_at[i_scale2 + 1u] == 3u);
    bench.verdict("THE PLL FED BY THE HSI runs the core, within the HSI's "
                  "own accuracy on the side it errs (the part's sheet, printed above)",
                  ppm_at[i96] <= pll_hsi_band_ppm && SysClock::rate_source(i96) == SysclkSource::pll);
#endif
#if defined(POWER_HSE_UNDIVIDED)
    // Clock<hse>: the crystal as SYSCLK with no PLL, by its index.
    constexpr uint8_t i_hse = 4;
    static_assert(SysClock::rate_hz(i_hse) == 25'000'000u && SysClock::rate_source(i_hse) == SysclkSource::hse);
    print(serial, "  the 25 MHz crystal undivided: SWS ", static_cast<uint32_t>(sws_at[i_hse]), " (HSE is ",
          static_cast<uint32_t>(SysclkSource::hse), "), ", ppm_at[i_hse], " ppm against the wall", crlf);
    bench.verdict("CLOCK<HSE> UNDIVIDED runs the core: SWS reads the HSE at its rung, and its tick agrees with the "
                  "wall within the HSE-rooted band (5000 ppm, above)",
                  sws_at[i_hse] == SysclkSource::hse && ppm_at[i_hse] <= 5'000u);
#endif

    // The rate a program NAMES rather than indexes.
    console_drain();
    bench.verdict("set(hz) finds a rate by its number",
                  SysClockRounds::set(SysClock::rate_hz(start)) == RateChange::done &&
                      SysClock::rate_index() == start);
    bench.verdict("and a rate the pack does not name is refused with nothing "
                  "changed",
                  SysClockRounds::set(37u) == RateChange::refused && SysClock::rate_index() == start);
}

// =============================================================================
// g and h - a Stop through a real kernel
// =============================================================================
struct Blip {};
struct Woke {};   ///< posted by the RTC handler on a plain-site wake

bool timed_round = false;

struct Probe : Fsm<Probe, SleepVote, PrepareSleep, Resume, Blip, Woke> {
    static inline EventQueue<Event, 8, P> queue;
    static inline TimeEvent<P, Probe, Blip> deadline{Blip{}};

    static inline uint16_t blips = 0;
    static inline uint16_t woke = 0;
    static inline uint16_t wakes = 0;
    static inline uint16_t votes = 0;
    static inline uint16_t asked = 0;
    static inline bool last_ok = false;
    static inline bool refuse = false;
    static inline uint32_t blip_wall = 0;
    static inline SleepDepth last_report = SleepDepth::none;
    static inline SleepDepth last_asked = SleepDepth::none;

    static void clear() {
        blips = woke = wakes = votes = asked = 0;
        last_ok = false;
        refuse = false;
        blip_wall = 0;
        last_report = SleepDepth::none;
        last_asked = SleepDepth::none;
    }

    static void init() { start(&only); }
    static Status only(const Event& e);
};

using PlainManager = PowerManager<P, Site, PowerConfig{}, Probe>;
using TimedManager = PowerManager<P, TimedSite, PowerConfig{}, Probe>;
using PlainKernel = Tenuto<P, Probe, PlainManager>;
using TimedKernel = Tenuto<P, Probe, TimedManager>;

void answer_manager() {
    if (timed_round) {
        post<TimedManager>(SleepRequested{SleepDepth::none, reply_to<Probe, SleepVote>()});
    } else {
        post<PlainManager>(SleepRequested{SleepDepth::none, reply_to<Probe, SleepVote>()});
    }
}

Probe::Status Probe::only(const Event& e) {
    return match(e,
        [](Entry) { return handled(); },
        [](Exit) { return handled(); },
        [](SleepVote v) {
            ++votes;
            last_ok = v.ok;
            return handled();
        },
        [](const PrepareSleep& p) {
            ++asked;
            last_asked = p.depth;
            p.reply.send(SleepVote{!refuse});
            return handled();
        },
        [](Resume w) {
            ++wakes;
            last_report = w.was;
            return handled();
        },
        [](Woke) {
            // THE MODEL'S CONVENTION, and with a Stop it is LOAD-BEARING:
            // a wake path with nothing to say says it with
            // SleepRequested{none}. Without it the manager never learns
            // the machine came back, the site is never disarmed, and on
            // this target that means the clock stays at 16 MHz and the
            // KERNEL'S TICK STAYS PAUSED - so nothing matures, ever.
            ++woke;
            answer_manager();
            return handled();
        },
        [](Blip) {
            ++blips;
            blip_wall = wall();
            answer_manager();
            return handled();
        });
}

template <class K>
void pump_until_blip(uint32_t guard_ms) {
    const uint32_t t0 = wall();
    while (Probe::blips == 0u && wall_ms(wall_delta(t0, wall())) < guard_ms) {
        feed();
        TimeEvents<P>::process();
        if (!K::step()) {
            K::idle_if_empty();
        }
    }
    while (K::step()) {
    }
}

void tg_kernel_stop() {
    feed();
    if (!wall_up()) {
        bench.verdict("the wall clock reads", false);
        return;
    }
    site_owns_wakeup = false;
    timed_round = false;
    PlainKernel::init_all();
    Probe::clear();

    // ---- the vote, refused ---------------------------------------------------
    Probe::refuse = true;
    post<PlainManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    for (uint8_t i = 0; i < 8u && PlainKernel::step(); ++i) {
    }
    const bool refused = Probe::asked == 1u && Probe::votes == 1u && !Probe::last_ok &&
                         Site::armed() == SleepDepth::none;
    bench.verdict("ONE not-ok ends the round: the site is not armed and the "
                  "requester is told",
                  refused);

    // ---- a standing lock clamps the depth -----------------------------------
    Probe::clear();
    {
        PowerLock lock = PlainManager::restrict(SleepDepth::light);
        post<PlainManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
        for (uint8_t i = 0; i < 8u && PlainKernel::step(); ++i) {
        }
        bench.verdict("a standing lock clamps a deep request to the rung it "
                      "names - the shallow rung, armed with no vote",
                      Probe::asked == 0u && Probe::last_ok &&
                          Site::armed() == SleepDepth::none);
    }
    bench.verdict("and the ceiling is back when the lock dies",
                  PlainManager::ceiling() == SleepDepth::deep);

    // ---- the deadline guard --------------------------------------------------
    Probe::clear();
    PlainKernel::init_all();
    Probe::deadline.arm(1u);
    post<PlainManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    for (uint8_t i = 0; i < 8u && PlainKernel::step(); ++i) {
    }
    const bool guarded = Probe::asked == 0u && !Probe::last_ok;
    Probe::deadline.disarm();
    bench.verdict("a deadline nearer than min_deep_ticks refuses a deep round "
                  "BEFORE anyone is asked",
                  guarded);

    // ---- the round, through a real Stop -------------------------------------
    PlainKernel::init_all();
    Probe::clear();
    kernel_running = true;
    Nvic::enable(Rtc::wakeup_irq());
    // The wake is the RTC's own, 250 ms out: the manager knows nothing
    // about it, which is the point - a deep sleep's wake source is the
    // application's business and the model never asks.
    const uint32_t fast_hz = rtcclk_hz / 16u;
    (void)Rtc::set_wakeup(RtcWakeupClock::div16, (250u * fast_hz) / 1000u - 1u, true);

    console_drain();
    const uint32_t w0 = wall();
    const uint32_t k0 = Ticker::millis();
    Probe::deadline.arm(500u);
    post<PlainManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    pump_until_blip<PlainKernel>(3000u);
    kernel_running = false;
    Rtc::clear_wakeup();
    Nvic::disable(Rtc::wakeup_irq());

    const uint32_t to_blip = wall_ms(wall_delta(w0, Probe::blip_wall));
    const uint32_t kernel_ms = Ticker::millis() - k0;
    print(serial, "  the round: ", Probe::votes, " vote(s), ", Probe::wakes,
          " Resume(s) at depth ", static_cast<uint32_t>(Probe::last_report),
          "; a 500 ms event matured after ", to_blip, " ms of WALL and ", kernel_ms,
          " ms of kernel tick", crlf);

    bench.verdict("the vote round ran and the site was armed at the depth the "
                  "target really took",
                  Probe::votes >= 1u && Probe::last_ok && Probe::last_report == SleepDepth::deep);
    bench.verdict("the first event after the wake ended the round - nothing "
                  "polled, and the manager disarmed on its own",
                  Probe::woke >= 1u && Probe::wakes >= 1u && Site::armed() == SleepDepth::none);
    bench.verdict("the clock was put back by the same disarm: the console is "
                  "legible and the rate is the program's",
                  Rcc::sysclk_status() == SysClock::rate_source(SysClock::rate_index()));
    bench.verdict("the deadline was met in KERNEL time, which is all the "
                  "kernel promises",
                  Probe::blips == 1u && kernel_ms >= 500u);
    bench.verdict("BUT NOT ON THE WALL - with the plain site the sleep is time "
                  "the tick never counted, so the event matured LATE by about "
                  "the length of the Stop",
                  to_blip > 700u);
}

// =============================================================================
// h - the timed site: the same deadline, on the wall
// =============================================================================
void th_timed_site() {
    feed();
    if (!wall_up()) {
        bench.verdict("the wall clock reads", false);
        return;
    }
    site_owns_wakeup = true;
    timed_round = true;
    kernel_running = true;
    const bool up = TimedSite::ready() || TimedSite::init();
    print(serial, "  the timed site ", up ? "is up" : "REFUSED",
          "; its prescalers are A ", TimedSite::prescalers.async, " / S ",
          TimedSite::prescalers.sync, ", its fast alarm clock ", TimedSite::fast_hz,
          " Hz, and it reaches ", TimedSite::fast_span_ticks, " ticks on it", crlf);
    bench.verdict("the timed site comes up on the root this board runs the RTC on", up);
    if (!up) {
        kernel_running = false;
        site_owns_wakeup = false;
        timed_round = false;
        return;
    }
    // THE NVIC LINE IS THE SITE'S WAY OUT OF THE STOP, and 5.3.5 is
    // explicit that a WFI-entered Stop is left only by "all EXTI lines
    // configured in Interrupt mode (the corresponding EXTI Interrupt
    // vector must be enabled in the NVIC)". main() leaves the line
    // disabled so the letters that drive the timer by hand own it;
    // measured, a round entered without this line open never comes back
    // and the watchdog reboots the board.
    Nvic::enable(Rtc::wakeup_irq());
    print(serial, "  the site states ", timed_cfg.rtcclk_hz, " Hz for RTCCLK; the wall "
          "above is read on the same number, so a rate stated too high shows "
          "up as a wall that runs slow and never as an early event", crlf);

    // The alarm's arithmetic, checked before any sleep.
    TimedKernel::init_all();
    Probe::clear();
    Probe::deadline.arm(500u);
    const bool armed = TimedSite::arm(SleepDepth::deep);
    const uint32_t reload = TimedSite::last_reload();
    const bool fast = TimedSite::last_alarm_was_fast();
    TimedSite::disarm();
    Probe::deadline.disarm();
    const uint32_t want =
        (500u * TimedSite::fast_hz + P::ticks_per_second - 1u) / P::ticks_per_second - 1u;
    print(serial, "  a 500 ms deadline placed the alarm at reload ", reload, " on the ",
          fast ? "fast" : "one-second", " clock; the arithmetic says ", want, crlf);
    bench.verdict("the alarm lands where the stated arithmetic puts it",
                  armed && fast && reload == want);

    // NOTHING MAY BE PRINTED BETWEEN arm() AND disarm(). arm() pauses the
    // kernel's tick for a deep rung, so the frozen span the resync hands
    // back is the WHOLE armed window - and a verdict line is four
    // milliseconds of console.
    const bool no_deadline_armed = TimedSite::arm(SleepDepth::deep);
    const bool no_alarm = !TimedSite::alarm_armed();
    TimedSite::disarm();
    const uint32_t napless = TimedSite::last_advance();
    bench.verdict("a deadline-less round places no alarm at all",
                  no_deadline_armed && no_alarm);
    bench.verdict("and a round that never slept advances at most a tick", napless <= 1u);

    // ---- the round trip ------------------------------------------------------
    TimedKernel::init_all();
    Probe::clear();
    console_drain();
    at_tick_edge();
    const uint32_t w0 = wall();
    const uint32_t k0 = Ticker::millis();
    Probe::deadline.arm(500u);
    post<TimedManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    pump_until_blip<TimedKernel>(3000u);
    const uint32_t to_blip = wall_ms(wall_delta(w0, Probe::blip_wall));
    const uint32_t kernel_ms = Ticker::millis() - k0;
    print(serial, "  a 500 ms event through a Stop matured after ", to_blip,
          " ms of wall (", kernel_ms, " ms of kernel tick); the resync put back ",
          TimedSite::last_advance(), " ticks", crlf);
    // On a crystal the band is 500..580 ms; on the LSI the site states the
    // oscillator's UPPER bound, so its alarm lands late by the LSI's own
    // margin (printed above) and the band is the contract's alone: late,
    // never early.
    bench.verdict(wall_is_crystal ? "THE EVENT MATURED THROUGH A STOP, on the wall"
                                  : "THE EVENT MATURED THROUGH A STOP (on the LSI's stated bound, late by its margin)",
                  Probe::blips == 1u && (wall_is_crystal ? within(to_blip, 500u, 580u) : to_blip >= 500u));
    bench.verdict("and NEVER EARLY - the lower bound is the kernel's own promise",
                  to_blip >= 500u);
    bench.verdict("the sleep was real: the resync handed back a frozen span of "
                  "hundreds of ticks",
                  TimedSite::last_advance() > 350u && TimedSite::last_advance() < 540u);
    bench.verdict("and the round closed by the convention",
                  Probe::wakes >= 1u && TimedSite::armed() == SleepDepth::none);

    // ---- never early, repeated ------------------------------------------------
    constexpr uint16_t repeats = 6;
    constexpr uint32_t nominal = 150;
    uint16_t on_time = 0;
    uint32_t worst_lo = 0xFFFFFFFFu;
    uint32_t worst_hi = 0;
    for (uint16_t i = 0; i < repeats; ++i) {
        feed();
        TimedKernel::init_all();
        Probe::clear();
        console_drain();
        at_tick_edge();
        const uint32_t a = wall();
        Probe::deadline.arm(nominal);
        post<TimedManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
        pump_until_blip<TimedKernel>(1000u);
        if (Probe::blips != 1u) {
            continue;
        }
        const uint32_t ms = wall_ms(wall_delta(a, Probe::blip_wall));
        if (ms < worst_lo) {
            worst_lo = ms;
        }
        if (ms > worst_hi) {
            worst_hi = ms;
        }
        if (wall_is_crystal ? within(ms, nominal, nominal + 30u) : ms >= nominal) {
            ++on_time;
        }
    }
    print(serial, "  ", repeats, " rounds of ", nominal, " ms through a Stop: wall spans ",
          worst_lo, "..", worst_hi, " ms", crlf);
    bench.verdict(wall_is_crystal ? "every one of six shorter rounds matured inside the band"
                                  : "every one of six shorter rounds matured, none early (the LSI's stated bound sets the lateness)",
                  on_time == repeats);
    bench.verdict("and not one of them was early", worst_lo >= nominal);

    kernel_running = false;
    site_owns_wakeup = false;
    timed_round = false;
    Nvic::disable(Rtc::wakeup_irq());
    (void)Site::arm(SleepDepth::none);
    Ticker::resume();
}

// =============================================================================
// w - THE WFE PATH: Pwr::enter(mode, use_wfe = true)
// =============================================================================
//
// What WFE waits for is not an interrupt but the EVENT REGISTER, one bit
// (PM0214's WFE and SEV, and the SCR's SEVONPEND): an event raised before the WFE -
// by SEV, by an EXTI line in event mode - is waiting in it, and the WFE then
// clears it and does not sleep at all. Asleep, it wakes on an event: an EXTI line in event mode
// (RM0383 10.2.3, "wakeup event management"), an interrupt that would preempt
// what runs, or with SEVONPEND any interrupt entering the pending state, masked
// or not. The letter runs the Sleep rung with PRIMASK set throughout, so the
// kernel's tick becomes pending every millisecond and is taken by nobody:
//   1. SEV, then enter(sleep, true): the event waiting, the WFE returns at once;
//   2. the register emptied (SEV then WFE), the RTC's wake-up timer armed with
//      WUTIE on - RM0383 5.3.6 asks the wake-up interrupt enabled in RTC_CR
//      for a wake through EXTI line 22 in interrupt or event mode, and
//      13.4.20 says the same of that signal - and its EXTI line then moved to
//      EVENT mode alone (the interrupt mask closed, the event mask opened, the
//      NVIC's RTC_WKUP line disabled), then enter(sleep, true): the masked
//      ticks do not end it, the RTC's event does - 41 counts of RTCCLK/16,
//      20.02 ms. Should the event never come, nothing ends this WFE but the
//      suite's independent watchdog (some 32 s, main()): the letter's
//      time-out is that reset;
//   3. the tick left pending by stage 2 taken (the guard lifted, the tick
//      count waited to move), the core then put on the NEXT tick's edge
//      (at_tick_edge(), once more), the register emptied, SEVONPEND set,
//      enter(sleep, true): the next tick ENTERING its pending state ends it,
//      about one tick period after that edge - and SysTick's pending bit read
//      after the wake says it was the tick. Its time-out: the wake-up timer in
//      event mode again, armed some 50 ms out before the two edges.
// Every span is the DWT's cycle count, which runs through a Sleep, at the rate
// the letter runs at.
//
// THE BOUNDS, DERIVED. 1: a WFE that finds the event register set completes
// at once; with Pwr::enter()'s two calls (arm() and the bus clock), the DSB
// and the two counter loads around, some 65 cycles by the listing, 0.65 us
// at 100 MHz - 2 us is a bound no sleep can meet (the next event is a tick or
// more away). 2: the wake-up timer counts WUT + 1 = 41 periods of RTCCLK/16
// (2048 Hz on the 32 768 Hz crystal, 488.3 us), 20.02 ms, from WUTE's store,
// with the prescaler's phase at that store putting the first count up to one
// period early, and RM0383 17.3.5's note - a change of RTC_CR taken into
// account after one to two RTCCLK periods, 30.5 to 61 us - putting the start
// that much late: 20 019.5 - 488.3 + 30.5 = 19 561.7 us at the least, 20 019.5
// + 61 = 20 080.5 us at the most, plus the wake's few cycles and the ruler's
// crystal (the HSE, within 250 ppm: 5 us): 19.5 to 20.1 ms. 3: the stage
// starts within some microseconds of a tick's edge (the tick handler, the
// return of at_tick_edge()'s poll, the guard, SEV, WFE and the SCR store -
// tens of cycles each, well under 100 us at the slowest rate of the pack), and
// the next tick pends one period after that edge: the sleep lasts 900 to
// 1 050 us, the 50 us above for the wake and the loads. A WFE that returned at
// once fails the floor. The board whose RTC runs on the LSI (the
// STM32F429I-DISC1) has no crystal to time the second stage by: there it is
// printed, not judged.

using RtcEvent = ExtiLine<Rtc::wakeup_exti_line>;

uint32_t cycles_to_us_now(uint32_t cycles) { return cycles / (SysClock::hz() / 1'000'000u); }

void tw_wfe() {
    feed();
    if (!wall_up()) {
        bench.verdict("the wall clock reads", false);
        return;
    }
    console_drain();
    const ExtiSense sense_before = RtcEvent::sense();
    const bool armed_before = RtcEvent::armed();
    uint32_t at_once = 0;
    uint32_t on_event = 0;
    uint32_t on_pend = 0;
    bool alarm = false;
    bool rtc_flag = false;
    bool ticks_pended = false;
    {
        InterruptGuard guard;
        // 1. The event waiting.
        __SEV();
        uint32_t t0 = Ruler::now();
        Pwr::enter(PwrMode::sleep, true);
        at_once = Ruler::now() - t0;

        // 2. The register emptied, the RTC's event the only wake. WUTIE on
        // (set_wakeup()'s third argument, which also opens the line's interrupt
        // mask), then the line moved to its event mask alone; the first flag is
        // 20 ms away, the NVIC's line disabled throughout.
        Nvic::disable(Rtc::wakeup_irq());
        alarm = Rtc::set_wakeup(RtcWakeupClock::div16, 40u, true);
        (void)RtcEvent::configure(ExtiSense::rising);
        (void)RtcEvent::arm(false);
        (void)RtcEvent::event(true);
        __SEV();
        __WFE();
        t0 = Ruler::now();
        if (alarm) {   // with no alarm armed nothing could end this WFE
            Pwr::enter(PwrMode::sleep, true);
        }
        on_event = Ruler::now() - t0;
        rtc_flag = Rtc::flag(RtcFlag::wakeup);
        ticks_pended = (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u;
        Rtc::clear_wakeup();
        (void)RtcEvent::event(false);
        (void)RtcEvent::clear();
    }
    // 3. The tick stage 2 left pending taken (the count moves), then the
    // next tick's edge; then the register emptied and SEVONPEND set. Its
    // time-out: the wake-up timer armed again in event mode at 103 counts of
    // RTCCLK/16, some 50 ms, so a SEVONPEND that did not wake the core ends
    // in a red verdict (some 48 ms against the 1.05 ms judged), not a reset.
    // It is armed BEFORE the two edges, whose waits it outlasts (2 ms at
    // most), so that its synchronizing waits stay out of the stage's start.
    Nvic::disable(Rtc::wakeup_irq());
    const bool backstop = Rtc::set_wakeup(RtcWakeupClock::div16, 102u, true);
    (void)RtcEvent::configure(ExtiSense::rising);
    (void)RtcEvent::arm(false);
    (void)RtcEvent::event(true);
    at_tick_edge();
    at_tick_edge();
    bool pended_at_wake = false;
    {
        InterruptGuard guard;
        __SEV();
        __WFE();
        Pwr::event_on_pending(true);
        const uint32_t t0 = Ruler::now();
        if (backstop) {
            Pwr::enter(PwrMode::sleep, true);
        }
        on_pend = Ruler::now() - t0;
        pended_at_wake = (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u;
        Pwr::event_on_pending(false);
        Rtc::clear_wakeup();
        (void)RtcEvent::event(false);
        (void)RtcEvent::clear();
    }
    (void)RtcEvent::configure(sense_before);
    (void)RtcEvent::arm(armed_before);
    const uint32_t at_once_ns = static_cast<uint32_t>(static_cast<uint64_t>(at_once) * 1000u /
                                                      (SysClock::hz() / 1'000'000u));
    const uint32_t event_us = cycles_to_us_now(on_event);
    const uint32_t pend_us = cycles_to_us_now(on_pend);
    print(serial, "  WFE with the event waiting: ", at_once, " cycles (", at_once_ns, " ns); with it emptied and "
          "PRIMASK set: woken by the RTC's EXTI event after ", event_us, " us (the masked tick ",
          ticks_pended ? "pending" : "NOT pending", ", WUTF ", rtc_flag ? "set" : "clear", "); with SEVONPEND: "
          "woken after ", pend_us, " us (the tick ", pended_at_wake ? "pending" : "NOT pending", " at the wake)",
          crlf);
    bench.verdict("AN EVENT WAITING ENDS THE WFE AT ONCE: after SEV, enter(sleep, true) returns within 2 us",
                  at_once_ns <= 2'000u);
    bench.verdict("the wake-up timer was armed and its flag stood at the wake", alarm && rtc_flag);
    if (wall_is_crystal) {
        bench.verdict("WITH THE REGISTER EMPTIED, A MASKED INTERRUPT DOES NOT END IT and the RTC's EXTI line in event "
                      "mode does: 19.5 to 20.1 ms, the masked tick left pending",
                      event_us >= 19'500u && event_us <= 20'100u && ticks_pended);
    } else {
        print(serial, "  (the RTC runs on the LSI here: the second stage is printed, not judged)", crlf);
        bench.verdict("WITH THE REGISTER EMPTIED, A MASKED INTERRUPT DOES NOT END IT: the masked tick left pending, "
                      "the sleep longer than a tick",
                      ticks_pended && event_us > 1'050u);
    }
    bench.verdict("SEVONPEND: the tick entering its pending state, masked, ends the WFE one period after the "
                  "edge the stage started on (900 to 1050 us), the tick pending at the wake",
                  pend_us >= 900u && pend_us <= 1'050u && pended_at_wake);
}

// =============================================================================
// i - the surface nothing on this board can stage
// =============================================================================
void ti_surface() {
    feed();
    // ---- the debugger's three bits, AS FOUND ---------------------------------
    print(serial, "  the debugger's bits at boot: DBG_SLEEP ",
          dbg_sleep_at_boot ? "SET" : "clear", ", DBG_STOP ",
          dbg_stop_at_boot ? "SET" : "clear", ", DBG_STANDBY ",
          dbg_standby_at_boot ? "SET" : "clear",
          " - the register survives every reset but a power-on, and a probe "
          "writes all three", crlf);
    const bool sleep_found = Pwr::debug_in_sleep();
    Pwr::debug_low_power(true);
    const bool s1 = Pwr::debug_in_sleep();
    const bool t1 = Pwr::debug_in_stop();
    const bool b1 = Pwr::debug_in_standby();
    Pwr::debug_low_power(false);
    const bool s0 = Pwr::debug_in_sleep();
    const bool t0 = Pwr::debug_in_stop();
    const bool b0 = Pwr::debug_in_standby();
    Pwr::debug_in_sleep(sleep_found);   // put back: main()'s reason
    const DeviceIdcode id = DeviceIdcode::read();
    print(serial, "  written as a set they read back ", s1 ? "1" : "0", t1 ? "1" : "0",
          b1 ? "1" : "0", " and cleared again ", s0 ? "1" : "0", t0 ? "1" : "0",
          b0 ? "1" : "0", " (SLEEP/STOP/STANDBY); DBGMCU_IDCODE beside them reads DEV ",
          hex(id.dev_id), " REV ", hex(id.rev_id), crlf);
    // WHAT THIS SUITE NEEDS is only that the three bits are DOWN while a
    // sleep is weighed - letter c's frozen tick is the proof that they were.
    // Whether a write here puts them back or takes them down again is a
    // property of the debug power domain and of the probe attached (a
    // detached ST-LINK/V2 leaves later writes dead, an attached STLINK-V3
    // lets a set through and holds a clear), so it is printed, not judged.
    print(serial, "  after the clear the bits read ", (s0 || t0 || b0) ? "SET" : "clear",
          " - the sleeps below say whether the clocks stopped", crlf);

    // ---- the PVD -------------------------------------------------------------
    print(serial, "  the PVD's thresholds ", Pwr::pvd_levels_known ? "are known" : "are NOT known",
          " on this part class:");
    for (uint8_t code = 0; code < 8u; ++code) {
        print(serial, " ", Pwr::pvd_level_mv(code));
    }
    print(serial, " mV", crlf);
    bool any_below = false;
    for (uint8_t code = 0; code < 8u; ++code) {
        (void)Pwr::pvd_level(code);
        Pwr::pvd_enable(true);
        brio::spin_us<Ruler>(100);   // the comparator's settling, well under 100 us
        if (Pwr::pvd_below()) {
            any_below = true;
        }
    }
    bench.verdict("the detector takes every one of its eight codes back",
                  Pwr::pvd_level(7) && Pwr::pvd_level() == 7u && !Pwr::pvd_level(8));
    bench.verdict("and at this board's supply it never reports VDD below a "
                  "threshold - the highest is 2.9 V",
                  !any_below);
    Pwr::pvd_enable(false);
    bench.verdict("PVDO is only valid while PVDE stands (5.4.2)", !Pwr::pvd_enabled());

    // The PVD's line is a CONFIGURABLE EXTI line, so it can be proved
    // without a supply change: the software trigger is the wire this
    // board has not got.
    const uint8_t line = Pwr::pvd_exti_line;
    bench.verdict("the PVD's line exists on this part", Exti::implemented(line));
    (void)Exti::sense(line, ExtiSense::rising);
    (void)Exti::interrupt(line, true);
    (void)Exti::clear(line);
    const bool quiet = !Exti::pending(line);
    (void)Exti::trigger(line);
    const bool fired = Exti::pending(line);
    (void)Exti::clear(line);
    (void)Exti::interrupt(line, false);
    bench.verdict("and it takes the software trigger, which is how the wake "
                  "path is proved with no supply to move",
                  quiet && fired && !Exti::pending(line));

    // ---- the wake-up pins ----------------------------------------------------
    Pwr::clear_wakeup_flag();
    const bool quiet_flag = !Pwr::wakeup_flag();
    uint8_t high_pins = 0;
    bool every_armed = true;
    bool every_disarmed = true;
    for (uint8_t n = 1; n <= Pwr::wakeup_pin_count; ++n) {
        Pwr::clear_wakeup_flag();
        (void)Pwr::wakeup_pin(n, true);
        every_armed = every_armed && Pwr::wakeup_pin_enabled(n);
        brio::spin_us<Ruler>(100);   // a high pad's event, if any, is in by then
        const PwrWakeupPad pad = Pwr::wakeup_pad(n);
        const bool raised = Pwr::wakeup_flag();
        if (raised) {
            ++high_pins;
        }
        print(serial, "  WKUP", static_cast<uint32_t>(n));
        if (pad.known) {
            print(serial, " (P", static_cast<char>(pad.port), static_cast<uint32_t>(pad.pin), ")");
        }
        print(serial, " armed: enabled ", Pwr::wakeup_pin_enabled(n) ? "yes" : "NO",
              ", WUF ", raised ? "SET - the pad is already high, and 5.4.2 says "
                                 "an enable on a high pad is itself an event"
                               : "clear",
              crlf);
        (void)Pwr::wakeup_pin(n, false);
        every_disarmed = every_disarmed && !Pwr::wakeup_pin_enabled(n);
    }
    Pwr::clear_wakeup_flag();
    print(serial, "  ", static_cast<uint32_t>(high_pins), " of ",
          static_cast<uint32_t>(Pwr::wakeup_pin_count), " pin(s) raised WUF when armed", crlf);
    bench.verdict("the one wake-up flag this family has is clearable and stays "
                  "down with nothing armed",
                  quiet_flag && !Pwr::wakeup_flag());
    bench.verdict("every bonded pin arms and disarms", every_armed && every_disarmed);
    // The erratum's own sequence, run for its own sake: it must leave
    // every pin as it found it and the flags down.
    (void)Pwr::wakeup_pin(1, true);
    Pwr::prepare_standby();
    const bool kept = Pwr::wakeup_pin_enabled(1);
    (void)Pwr::wakeup_pin(1, false);
    Pwr::clear_wakeup_flags();
    bench.verdict("ES0298 2.2.4's sequence disables, clears and RE-ENABLES - "
                  "an armed pin survives it",
                  kept);

    // ---- the backup regulator ------------------------------------------------
    const bool unlocked = RtcDomain::unlock(true);
    const bool bre = Pwr::backup_regulator(true);
    print(serial, "  the backup regulator: BRE ", Pwr::backup_regulator() ? "set" : "clear",
          ", BRR ", Pwr::backup_regulator_ready() ? "ready" : "not ready",
          "; this part ", Pwr::has_backup_sram ? "has" : "has NO", " backup SRAM behind it",
          crlf);
    bench.verdict("the backup regulator comes up and reports ready", unlocked && bre &&
                                                                        Pwr::backup_regulator_ready());
    (void)Pwr::backup_regulator(false);
    bench.verdict("and goes down again", !Pwr::backup_regulator());
    if constexpr (Pwr::has_backup_sram) {
        bench.verdict("its array's own AHB1 gate opens and closes",
                      Pwr::backup_sram_clock(true) && Pwr::backup_sram_clock());
        (void)Pwr::backup_sram_clock(false);
    }

    // ---- what is offered and never used --------------------------------------
    print(serial, "  offered and never set here: FISSR/FMSSR ",
          Pwr::has_flash_stop_while_run ? "present" : "absent",
          " (5.4.1: they cannot be set while executing from the flash itself), "
          "ADCDC1 ", Pwr::has_adc_dc1 ? "present" : "absent",
          " (AN4073's), SLEEPONEXIT and SEVONPEND ", Pwr::sleep_on_exit() ? "SET" : "clear",
          "/", Pwr::event_on_pending() ? "SET" : "clear", crlf);
    bench.verdict("the Cortex's two other sleep bits are clear, as brio's idle "
                  "path needs them",
                  !Pwr::sleep_on_exit() && !Pwr::event_on_pending());
    print(serial, "  at boot: SBF ",
          sbf_at_boot ? "SET (the last boot came out of Standby)" : "clear", ", WUF ",
          wuf_at_boot ? "SET" : "clear", ", the reset flags ", hex(reset_flags_at_boot), crlf);
}

// =============================================================================
// s - STANDBY, by name only: the wake is a reboot
// =============================================================================
constexpr uint32_t standby_token = 0x5B0DDBEEu;
constexpr uint8_t standby_slot = 3;
/// The backup register holding the calendar's place at the entry.
constexpr uint8_t standby_entry_slot = 4;

/// The calendar's place in its day, in sub-second ticks (PREDIV_S + 1 to
/// a calendar second), or 0xFFFFFFFF when it could not be read
/// coherently. The calendar lives in the backup domain, which neither a
/// Standby nor its exit resets (RM0090 6.1.2 "except the Backup domain",
/// 26.3.7: the calendar counters, RTC_CR and RTC_PRER are not affected
/// by a system reset), and the suite runs it with BYPSHAD set
/// (TimedSite::init()), so at the boot a Standby ended the counters read
/// live, with no wait for a shadow synchronization.
uint32_t standby_day_ticks() {
    RtcReading r{};
    if (!Rtc::read(r)) {
        return 0xFFFFFFFFu;
    }
    const uint32_t per = wall_ticks_per_second();
    const uint32_t second = (static_cast<uint32_t>(r.time.hour) * 60u + r.time.minute) * 60u +
                            r.time.second;
    return second * per + (per - 1u - r.subsecond);
}

/// Letter s's resumed half: the Standby's length on the calendar, from the
/// reading just before the wake-up timer was armed to the boot's first
/// lines, in thousandths of a calendar second; UINT32_MAX when either
/// reading failed. One calendar second is one ck_spre period whatever
/// RTCCLK really runs at, and so is one count of the wake-up timer this
/// letter arms (WUCKSEL = ck_spre): the length is counted in the timer's
/// own unit.
uint32_t standby_length_ms() {
    const uint32_t entry = Rtc::backup(standby_entry_slot);
    if (entry == 0xFFFFFFFFu || day_ticks_at_boot == 0xFFFFFFFFu) {
        return 0xFFFFFFFFu;
    }
    const uint32_t per = wall_ticks_per_second();
    const uint32_t day = 86'400u * per;   // at most 86400 x 32768, under 2^32
    const uint32_t ticks = day_ticks_at_boot >= entry ? day_ticks_at_boot - entry
                                                      : day - entry + day_ticks_at_boot;
    return static_cast<uint32_t>((static_cast<uint64_t>(ticks) * 1000ULL) / per);
}

void ts_standby() {
    feed();
    if (!RtcDomain::unlock(true)) {
        bench.verdict("the domain unlocks so the token can be left", false);
        return;
    }
    print(serial, "  writing the token, arming the RTC 2 s out and entering "
                  "STANDBY: the 1.2 V domain goes off and the wake is a RESET. "
                  "The banner after it is the answer.", crlf);
    (void)Rtc::backup(standby_slot, standby_token);
    // The reset flags down, so that IWDGRSTF at the boot after can only be
    // this Standby's (RM0090 6.3.21: set by an IWDG reset, cleared by RMVF).
    Reset::clear_flags();
    // 5.3.7's safe sequence, and ES0298 2.2.4's on top of it: the RTC's
    // own flag down and its interrupt re-enabled around the PWR flag's
    // clear, then every wake-up source re-armed, then the entry.
    Rtc::clear_wakeup();
    Pwr::clear_wakeup_flags();
    // The calendar's place the last thing before the timer starts: what
    // the resumed half measures from.
    (void)Rtc::backup(standby_entry_slot, standby_day_ticks());
    (void)Rtc::set_wakeup(RtcWakeupClock::ck_spre, 1u, true);
    Nvic::enable(Rtc::wakeup_irq());
    // The declaration the last act before the entry, the console drained
    // after it so the line leaves.
    bench.deliberate_leg("a Standby whose wake is a boot");
    console_drain();
    Pwr::enter(PwrMode::standby);

    // Only reached when the entry did not happen (fact 3 of pwr.hpp: a
    // standing flag makes it a no-op).
    Rtc::clear_wakeup();
    bench.verdict("STANDBY was entered", false);
    print(serial, "  the entry fell through - PWR_CSR ", hex(Pwr::csr()),
          ", RTC ISR ", hex(Rtc::status()), crlf);
}

// =============================================================================
// j - a crystal's fall inside a delay_us() in progress
// =============================================================================
//
// No letter can stop the crystal, so the fall is staged by hand from an
// interrupt that lands inside a delay_us(clock, 500) of main context: the
// tick's own, at the first SysTick wrap after the wait began. Its handler
// does to the chip what the clock security system does (RM0390 6.2.7,
// RM0090 7.2.7, RM0383 6.2.7, RM0386 6.2.7: SYSCLK to the HSI, the HSE off
// and the PLL it fed off; the scale, over-drive, the prescalers and the
// latency kept) and runs the failure body whole through its flag's seam
// (SysClock::failure_isr<StagedCss>(), a flag that stands and a clear that
// clears nothing). The body records the fall - the HSI's 16 MHz - and
// restarts the tick there: a new SysTick LOAD and VAL cleared, under the
// wait. The wait must see it (cortexm/delay.hpp: the clock's
// rate_changes() moved) and start again in full at 16 cycles a
// microsecond.
//
// Two falls: from the board's top rate (to a slower clock) and from the
// crystal undivided - 8 MHz, a fall to a clock twice FASTER, on the
// STM32F429, F446 and F469; 25 MHz on the STM32F411, whose pack has no
// rate under the HSI's 16 MHz, so both its falls are to a slower clock.
// The wait starts when SysTick's VAL is 100 to 200 us before the wrap, so
// the handler lands that far in.
//
// THE RULER is the RTC's wall (wall(), the sub-second counter at ck_apre,
// 30.5 us a step on the LSE and the F429's weighed LSI's 21 to 59 us),
// which no change of HCLK moves: four reads - t0 before the call, h0 and
// h1 at the handler's entry and exit, t1 after the return. A read is the
// count of whole steps up to a moment at most two RTCCLK periods - two
// steps, ck_apre being RTCCLK here - before the read (the shadow
// registers are copied every two RTCCLK periods), so it stands for a time
// up to three steps before the read, never after it. A span read as w
// microseconds is then a time T with |w - T| < 3 q, q one step, plus
// wall_us()'s rounding down, 1 us: the margin m = 3 q + 1.
//
// THE BOUNDS, DERIVED.
//  - The whole wait, t0 to t1, AT LEAST the 500 us asked: w > 500 - m.
//    The repaired wait lasts the 100 to 200 us before the fall, the
//    handler, and 8000 HSI cycles after it, at least
//    8000 / (16 MHz x 1.045) = 478.5 us at the HSI's fastest (letter f's
//    +4.5 %, the four parts' sheets over -40 to 105 C): T > 578 us. The
//    wait of the tree before the repair read the cleared VAL as a period
//    gone by and answered at its next poll: T = 100 to 200 us and the
//    handler, some tens of us, under 250 us, read under 250 + 3 q. Where
//    the wall is the LSE (q = 30.5 us, m = 95) that is under 342 against
//    the 405 the verdict asks: it fails. On the STM32F429, whose wall is
//    the LSI (q up to 59 us, m up to 181), it may pass; the next bound
//    is the one that fails that tree on every part.
//  - The wait after the fall alone, h1 to t1, started again IN FULL: the
//    8000 cycles, 478.5 us at the HSI's fastest and 543.5 us at its
//    slowest (-8 %), and around them what the release listing runs
//    outside the counted cycles: the interrupted turn's rest (at most 17
//    instructions), the restart (7), the last turn past the deadline
//    (14), the loop's exit and the return (11, the ldmia among them) and
//    the caller's few up to the call that reads t1 - under 55
//    instructions at 4 cycles, the ldmia's 12 and the exception's return,
//    30: 260 cycles, 17.7 us at the slowest HSI's 14.72 MHz (the wall's
//    read itself is inside its step, the margin's business): 478.5 - m <
//    w < 561.2 + m. One that
//    ended at once, the tree before the repair, reads under 3 q - at most
//    177 us against 478 - m, at least 297: it fails.
//  - After the body: the record the HSI's rate (its index, 16 MHz, the
//    state `failed`) and SysTick's reload 15999; then follow_failure()
//    done, and the round back to the rate the letter found done.
// The span before the fall (t0 to h0) and the handler's own (h0 to h1)
// are printed, not judged.
struct StagedCss {
    static bool css_failed() { return true; }
    static void clear_css() {}
};

// The request, and the whole wait's floor: the contract's "at least",
// T >= 500 us, read as w > 500 - m with m = 3 q + 1 (above).
constexpr uint32_t fall_asked_us = 500u;
constexpr uint32_t fall_lead_us = 200u;   // the wait begins 100 to 200 us before the wrap
constexpr uint32_t fall_after_min_us = 478u;   // 8000 / (16 MHz x 1.045) = 478.5
constexpr uint32_t fall_after_max_us = 562u;   // 8000 / (16 MHz x 0.92) + 260 / 14.72 MHz = 561.2

volatile bool fall_armed = false;
volatile bool fall_staged = false;
volatile bool fall_body = false;
volatile bool fall_in_wait = false;   // main is between its ruler's read and the call's return
volatile bool fall_inside = false;    // the handler found main there
volatile uint32_t fall_h0 = 0;
volatile uint32_t fall_h1 = 0;

/// What the clock security system leaves: SYSCLK on the HSI, the PLL and
/// the HSE off. False when a bounded wait ran out.
bool stage_fall() {
    Rcc::hsi_enable(true);
    bool ok = Rcc::hsi_wait_ready();
    Rcc::sysclk_select(SysclkSource::hsi);
    ok = Rcc::sysclk_wait(SysclkSource::hsi) && ok;
    Rcc::pll_enable(false);
    ok = Rcc::pll_wait(false) && ok;
    Rcc::hse_enable(false, false);
    return ok && Rcc::sysclk_status() == SysclkSource::hsi;
}

/// The tick's handler, and the staged fall when a letter armed it.
void on_tick() {
    Ticker::tick();
    if (fall_armed) {
        fall_armed = false;
        fall_inside = fall_in_wait;
        fall_h0 = wall();
        fall_staged = stage_fall();
        fall_body = SysClock::failure_isr<StagedCss>();
        fall_h1 = wall();
    }
}

struct FallRun {
    bool from_done = false;
    bool phased = false;
    bool inside = false;
    bool served = false;
    bool staged = false;
    bool body = false;
    bool record = false;
    bool followed = false;
    bool back = false;
    bool read = false;
    uint32_t before_us = 0;
    uint32_t handler_us = 0;
    uint32_t after_us = 0;
    uint32_t whole_us = 0;
};

FallRun fall_from(uint8_t from, uint8_t start) {
    FallRun f{};
    feed();
    console_drain();
    f.from_done = SysClockRounds::set_index(from) == RateChange::done;
    const uint32_t lead = fall_lead_us * (SysClock::rate_hz(from) / 1'000'000u);
    fall_staged = false;
    fall_body = false;
    fall_inside = false;
    // The wait begins inside the window: VAL from 200 us to 100 us before
    // the wrap (a poll is far shorter than the window's 100 us, and the
    // ruler's read before the call far shorter than the 100 us left).
    f.phased = brio::wait_until<Ruler>(
        [&] {
            const uint32_t v = SysTick->VAL;
            return v <= lead && v >= lead / 2u;
        },
        10'000u);
    fall_armed = true;
    const uint32_t t0 = wall();
    fall_in_wait = true;
    f.served = delay_us(clock, fall_asked_us);
    fall_in_wait = false;
    const uint32_t t1 = wall();
    fall_armed = false;
    f.inside = fall_inside;
    f.staged = fall_staged;
    f.body = fall_body;
    // The record the handler wrote is volatile words of the clock's, so
    // each read below is a load of the word as it stands, whatever the
    // wait before it did.
    f.record = SysClock::state() == ClockState::failed && SysClock::rate_index() == hsi_rate_index &&
               SysClock::hz() == 16'000'000u && SysTick->LOAD == 16'000u - 1u;
    f.read = t0 != 0xFFFFFFFFu && t1 != 0xFFFFFFFFu && fall_h0 != 0xFFFFFFFFu && fall_h1 != 0xFFFFFFFFu;
    f.before_us = wall_us(wall_delta(t0, fall_h0));
    f.handler_us = wall_us(wall_delta(fall_h0, fall_h1));
    f.after_us = wall_us(wall_delta(fall_h1, t1));
    f.whole_us = wall_us(wall_delta(t0, t1));
    f.followed = SysClock::follow_failure() == RateChange::done;
    console_drain();
    f.back = SysClockRounds::set_index(start) == RateChange::done && SysClock::rate_index() == start;
    print(serial, "  from ", SysClock::rate_hz(from), " Hz: delay_us(", fall_asked_us, ") ",
          f.served ? "served" : "REFUSED", " in ", f.whole_us, " us of wall: ", f.before_us, " before the fall, ",
          f.handler_us, " in the handler, ", f.after_us, " after it", f.staged ? "" : ", STAGING FAILED",
          f.body ? "" : ", THE BODY ANSWERED FALSE", f.record ? "" : ", THE RECORD WRONG",
          f.phased ? "" : ", NOT PHASED", f.inside ? "" : ", THE FALL OUTSIDE THE WAIT", f.read ? "" : ", THE WALL UNREAD", crlf);
    return f;
}

void tj_fall_in_delay() {
    feed();
    if (!wall_up()) {
        bench.verdict("the wall clock reads", false);
        return;
    }
    const uint8_t start = SysClock::rate_index();
    const FallRun slower = fall_from(0u, start);
    const FallRun bare = fall_from(SysClock::index_of<Rb>(), start);
    // The margin of a span on the wall: three steps and the rounding
    // (above); wall_us(1) rounds a step down, so each step counts one more.
    const uint32_t m = 3u * (wall_us(1u) + 1u) + 1u;
    print(serial, "  the wall's margin ", m, " us; the wait after the fall within ", fall_after_min_us, " .. ",
          fall_after_max_us, " us, the margin each side", crlf);
    auto setup = [](const FallRun& f) {
        return f.from_done && f.phased && f.inside && f.staged && f.body && f.record && f.followed && f.back && f.read;
    };
    auto whole = [&](const FallRun& f) { return f.served && f.whole_us + m > fall_asked_us; };
    auto after = [&](const FallRun& f) {
        return f.after_us + m > fall_after_min_us && f.after_us < fall_after_max_us + m;
    };
    bench.verdict("each fall staged inside the wait: the rate left reached, the wait phased, the fall inside it, SYSCLK on the HSI with "
                  "the PLL and the crystal off, the body true, the record the HSI's 16 MHz with SysTick's reload "
                  "15999, follow_failure() done, the round back done",
                  setup(slower) && setup(bare));
    bench.verdict("a fall from the top rate to a slower clock: the wait served, at least 500 us on the wall",
                  whole(slower));
    bench.verdict(Rb::hz < 16'000'000u
                      ? "a fall from the crystal's 8 MHz to a FASTER clock: the wait served, at least 500 us on the wall"
                      : "a fall from the crystal's 25 MHz undivided: the wait served, at least 500 us on the wall",
                  whole(bare));
    bench.verdict("both falls: the wait after the fall alone started again in full, 478 .. 562 us on the wall",
                  after(slower) && after(bare));
}

// =============================================================================
// k - a wait inside a switch
// =============================================================================
// From the top rate to R2, both on the PLL: the handler lands inside
// commit() after the tick's restart at R2.
void tk_switch_refusal() {
    switch_refusal_letter<SysClockRounds, WaitCheck, Serial>(bench, 0u, SysClock::index_of<R2>());
}

// =============================================================================
// l - a wait in a Stop's wake window
// =============================================================================
// A Stop armed through the site's arm(deep) at the top rate - which tells
// the clock (stop_armed()) and pauses the tick's interrupt, SysTick still
// counting - and ended by the RTC's wake-up timer, periodic at 20 ms,
// interrupts enabled throughout: the wake's handler runs before anything
// puts the rate back, with SYSCLK on the HSI (RM0390 5.3.5) and SysTick's
// reload the top rate's. Its delay_us(20) must be refused; then it calls
// the clock's restore(), as a program that wants its rate before the
// first AO runs does, with the Stop still armed. TIM11's handler, pended
// from main there, must be served; a second WFI enters the same armed
// Stop, and the second wake's handler, SYSCLK off the record again, must
// be refused. Then disarm() restores the rate and the pended handler must
// be served.
volatile uint8_t wake_stage = 0;   ///< 1: the first wake probes, then restores; 2: the second wake probes

void tl_stop_refusal() {
    feed();
    if (!wall_up()) {
        bench.verdict("the wall clock reads", false);
        return;
    }
    const bool at_top = SysClockRounds::set_index(0u) == RateChange::done;
    site_owns_wakeup = false;
    wakeup_count = 0;
    Nvic::enable(Rtc::wakeup_irq());
    const uint32_t reload = (20u * (rtcclk_hz / 16u)) / 1000u - 1u;   // 20 ms of RTCCLK/16
    console_drain();
    WaitCheck::reset();
    StopWakes w{};
    bool two = false;
    wake_stage = 1u;
    const bool alarm = Rtc::set_wakeup(RtcWakeupClock::div16, reload, true);
    const bool armed = Site::arm(SleepDepth::deep);
    if (alarm && armed) {
        Pwr::wait_for_interrupt();
        w.first = probe_reading<WaitCheck>();
        WaitCheck::reset();
        w.put_back = Rcc::sysclk_status() == SysClock::rate_source(SysClock::rate_index());
        w.between = probe_outside<WaitCheck>();
        const uint16_t wakes = wakeup_count;
        wake_stage = 2u;
        Pwr::wait_for_interrupt();   // the same arm: SLEEPDEEP still set
        w.second = probe_reading<WaitCheck>();
        two = wakes >= 1u && wakeup_count > wakes;
    }
    wake_stage = 0u;
    WaitCheck::reset();
    Site::disarm();
    const bool restored = SysClock::rate_index() == 0u &&
                          Rcc::sysclk_status() == SysClock::rate_source(0u);
    Rtc::clear_wakeup();
    Nvic::disable(Rtc::wakeup_irq());
    w.staged = at_top && alarm && armed && two;
    stop_refusal_verdicts<WaitCheck, Serial>(bench, w, restored);
}

void banner() {
    print(serial, crlf, "test_stm32f4_power - PWR, the sleep sites and the dynamic clock",
          crlf);
    bench.menu();
}

}   // namespace

// ---- target glue ------------------------------------------------------------
#if defined(STM32F446xx)
extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Serial::isr(); }
#else
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
#endif
extern "C" void SysTick_Handler() { on_tick(); }

extern "C" void RTC_WKUP_IRQHandler() {
    // Letter l's probe first, while the letter stages it: the window is
    // SYSCLK off the source the clock's record names. The first wake's
    // handler then puts the rate back, the Stop still armed.
    if (const uint8_t stage = wake_stage; stage != 0u) {
        wake_stage = 0u;
        WaitCheck::answer<SysClock>(brio::Rcc::sysclk_status() != SysClock::rate_source(SysClock::rate_index()),
                                [] { return brio::delay_us(clock, WaitCheck::wait_us); });
        if (stage == 1u) {
            (void)SysClock::restore();
        }
    }
    if (site_owns_wakeup) {
        TimedSite::isr();
        if (kernel_running) {
            brio::post<Probe>(Woke{});
        }
        return;
    }
    // THE MANUAL PATH DOES NOT RESTORE THE CLOCK, on purpose: letter c
    // reads SWS at the first instruction after the wake and would find
    // the PLL back if this body had put it there.
    const uint32_t served = brio::Rtc::wakeup_isr();
    if (served != 0u) {
        wakeup_count = static_cast<uint16_t>(wakeup_count + 1u);
        if (kernel_running) {
            brio::post<Probe>(Woke{});
        }
    }
}

extern "C" void TIM1_TRG_COM_TIM11_IRQHandler() {
    WaitCheck::answer<SysClock>(WaitCheck::in_commit, [] { return brio::delay_us(clock, WaitCheck::wait_us); });
}

/// u: the console's baud change, judged by the reader at the far end
/// (util/test_rate.hpp's console_baud_letter): busy under a 64-byte line,
/// done on the idle wire. `hz` is SYSCLK, set_baud()'s argument here.
static void tu_baud_change() {
    print(serial, "u set_baud() under the console's own line, then on the idle wire", crlf);
    brio::console_baud_letter<Ruler, Serial>(bench, SysClock::hz(), 115'200u);
}

/// v: the dynamic clock refused while the console - one of its users -
/// has a line on its way out, done once it has not, and back
/// (util/test_rate.hpp's busy_switch_letter), the pack's boot rate to its
/// HSI rate.
static void tv_busy_switch() {
    print(serial, "v DynamicClock::set() under the console's line, then on an idle console", crlf);
    brio::busy_switch_letter<Ruler, SysClockRounds, Serial>(bench, 0u,
                                                      hsi_rate_index);
}

int main() {
    dbg_sleep_at_boot = brio::Pwr::debug_in_sleep();
    dbg_stop_at_boot = brio::Pwr::debug_in_stop();
    dbg_standby_at_boot = brio::Pwr::debug_in_standby();
    reset_flags_at_boot = brio::Reset::flags();
    brio::Pwr::bus_clock(true);
    sbf_at_boot = brio::Pwr::standby_flag();
    wuf_at_boot = brio::Pwr::wakeup_flag();
    // Before the clock and the timed site: the calendar as a Standby left
    // it (letter s), read at the HSI's 16 MHz.
    day_ticks_at_boot = standby_day_ticks();

    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // every Cortex-M4F here implements CYCCNT (DWT_CTRL.NOCYCCNT reads 0)
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::Nvic::enable(brio::Tim<11>::irq());
    brio::enable_interrupts();

    // The Stop and Standby debug bits come down before anything is
    // measured: what a probe left there would keep HCLK alive through a
    // Stop and fake every number in this suite (pwr.hpp fact 6, ES0298
    // 2.2.1). DBG_SLEEP is left as found: no letter's Sleep is weighed
    // against HCLK, and with it clear the image's idle WFI stops HCLK, so
    // a probe with no NRST could not reach this image for the next flash.
    brio::Pwr::debug_in_stop(false);
    brio::Pwr::debug_in_standby(false);

    // The RTC, as the wall clock AND as the timed site's instrument: one
    // init for both, because the site owns the whole peripheral.
    const bool rtc_ok = TimedSite::init();
    brio::Nvic::disable(brio::Rtc::wakeup_irq());

    // The backstop: about 32 s at the nominal LSI, and no way off.
    feed_iwdg = brio::Iwdg::arm({brio::IwdgPrescaler::div256, 0x0FFFu});

    bench.letter('a', "the block and the ladder", ta_block);
    bench.letter('b', "Sleep: the tick runs through it", tb_sleep);
    bench.letter('c', "a Stop: the frozen tick and the clock that comes back", tc_stop);
    bench.letter('d', "the regulator variants weighed", td_variants);
    bench.letter('e', "the SYSCLK restore", te_restore);
    bench.letter('f', "the DynamicClock ladder, up and down", tf_ladder);
    bench.letter('g', "a Stop through a real kernel", tg_kernel_stop);
    bench.letter('h', "the timed site: the deadline met on the wall", th_timed_site);
    bench.letter('i', "the surface nothing here can stage", ti_surface);
    bench.letter('j', "a crystal's fall staged inside a delay_us(): from the top rate and the crystal undivided",
                 tj_fall_in_delay);
    bench.letter('k', "a handler's delay_us() inside a switch refused, outside one served", tk_switch_refusal);
    bench.letter('l', "a handler's delay_us() in two Stops' wake windows under one arm refused, outside them served",
                 tl_stop_refusal);
    bench.letter('w', "the WFE path: an event waiting, the RTC's EXTI event, SEVONPEND", tw_wfe);
    bench.letter('u', "a baud change never waits: the console under a line, then idle", tu_baud_change);
    bench.letter('v', "a dynamic clock's switch never waits: busy under the console's line, then done",
                 tv_busy_switch);
    bench.letter('s', "STANDBY: the wake is a reboot", ts_standby, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL" : "FAILED", " ",
                    SysClock::hz(), " Hz tick=", tick_ok ? "SysTick" : "FAILED",
                    " rtc=", rtc_ok ? "up" : "FAILED",
                    " wdt=", feed_iwdg ? "IWDG" : "FAILED", brio::crlf);
        // Letter s resumes on the wake the manual documents: PWR_CSR.SBF,
        // "set by hardware and cleared only by a POR/PDR or by setting the
        // CSBF bit" (RM0090 and RM0383 5.4.2, RM0390 5.4.2, RM0386 5.6.2),
        // which every boot clears here - so it stands only after a Standby
        // entered since, which no programmer's reset enters. WUF is
        // printed and not asked: its own description has it "cleared ...
        // by a system reset", the exit from Standby is a power reset
        // (RM0090 6.1.2), and no section says whether WUF outlives one. A
        // Standby ended by NRST rather than the alarm is a wake from
        // Standby all the same (5.3.7's exits), and what the verdict below
        // claims holds of it. That gate is why SBF itself is no verdict:
        // the judge's rule on a leg no boot resumed - the run fails - is
        // that check.
        //
        // The gate admits every exit table 31 lists, and the suite's IWDG
        // (32.8 s nominal) runs through the Standby: its reset is an exit
        // too, and the one that ends a Standby whose RTC wake never came.
        // So the resumed half judges which exit it was, twice:
        //  - the Standby's length on the calendar, counted in the wake-up
        //    timer's own unit (standby_length_ms()). WUT = 1 sets WUTF
        //    "every (WUT + 1) ck_wut cycles" (RM0090 26.6.6, RM0390
        //    22.6.6, RM0383 17.6.6, RM0386 28.6.6), the first period after
        //    the enable partial: at most 2000 thousandths after the
        //    entry's reading. Then the exit: tWUSTDBY at most 412 us (the
        //    F429's table 36, the largest of the four datasheets: F446
        //    400, F411 407, F469 371), the crt's copy and zeroing over at
        //    most the largest part's 384 KB of SRAM (the F469's) at one
        //    word per eight cycles of the 16 MHz HSI, 49.2 ms, the first
        //    lines of main() before the reading (a few register reads),
        //    and the two readings' quantization, one sub-second tick each,
        //    under 0.1 ms: 49.7 ms, a calendar second being one real
        //    second or longer (the crystal, or the F429's LSI at or under
        //    its stated 47 kHz). Bound 2000 + 50 = 2050. The
        //    IWDG's reset comes 4096 x 256 LSI periods after the feed
        //    that opens the letter, at least 22.3 s at the LSI's 47 kHz
        //    ceiling (DS fLSI 17 .. 47 kHz) - and on the F429, whose
        //    calendar runs on that same LSI split for 47 kHz, exactly
        //    1048576 / 47000 = 22.3 calendar seconds whatever the LSI
        //    does: ten times the bound on every part.
        //  - RCC_CSR.IWDGRSTF, "set by hardware when an independent
        //    watchdog reset from VDD domain occurs", cleared by RMVF
        //    (RM0090 6.3.21, RM0390 6.3.21, RM0383 6.3.18, RM0386 6.3.21),
        //    which letter s sets before the entry: standing now, it is this
        //    Standby's watchdog. No section says whether the flags outlive
        //    the power reset a Standby exit is (6.1.2; RCC_CSR's flags are
        //    "reset by power reset only"), so this verdict alone cannot
        //    hold the exit to the RTC's - the length above does - and it
        //    cannot fail a wake the RTC ended.
        if (sbf_at_boot) {
            // Letter s's verdict, judged at the boot its Standby caused and
            // tallied like a letter's, so `brio run` reads it.
            const uint32_t token = brio::Rtc::backup(standby_slot);
            brio::print(serial, "standby: SBF was set at boot and the backup "
                                "register reads ",
                        brio::hex(token), ", the reset flags ",
                        brio::hex(reset_flags_at_boot), brio::crlf);
            bench.resume_letter('s', 0, 0);
            bench.verdict("THE WAKE FROM STANDBY IS A RESET, and the token in the "
                          "backup register survived it",
                          token == standby_token);
            (void)bench.at_most("the RTC's wake ended it: the Standby's length on the "
                                "calendar, the entry to this boot",
                                standby_length_ms(), 2050u, "ms");
            bench.verdict("and the independent watchdog's reset did not (IWDGRSTF clear)",
                          (reset_flags_at_boot & brio::ResetFlag::independent_watchdog) == 0u);
            bench.end_letter();
            brio::Pwr::clear_standby_flag();
            brio::Pwr::clear_wakeup_flag();
            (void)brio::Rtc::backup(standby_slot, 0u);
            (void)brio::Rtc::backup(standby_entry_slot, 0xFFFFFFFFu);
        }
        banner();
        bench.prompt();
    }

    for (;;) {
        feed();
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
