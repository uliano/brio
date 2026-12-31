// test_stm32_sleep - the reference bench suite for the STM32G0's
// STOPPING half: stm32g0/pwr.hpp (RM0444 ch. 4, the whole of it),
// stm32g0/sleep.hpp (util/power.hpp's depth ladder on this silicon, and
// the RTC-backed and LPTIM-backed timebases that lift its restriction)
// and what a Stop does to the LPTIM.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE, but for letter k, which is not in `z`: one jumper from
// PB0 to PA10. The RTC is the wake-up source and the wall clock, the
// console is the Nucleo's own ST-LINK virtual COM port, and no flash is
// written and no option byte touched.
//
// THE WALL CLOCK IS THE RTC, AND IT HAS TO BE. Every TIM of this family
// lives in the VCORE domain and stops in Stop; SysTick rides HCLK and
// stops with it; the RTC does not. So this suite runs the calendar on
// whichever 32 kHz-ish root the board HAS, with the prescalers split the
// OTHER way from the usual - PREDIV_A 0 and PREDIV_S 32767, which puts
// ck_apre at the root's full rate and makes the sub-second counter a
// ~30 us stopwatch that keeps counting with every clock in the chip
// stopped. The kernel's own millis() is the SUBJECT of half these
// letters and never the judge.
//
// THE ROOT IS THE CRYSTAL WHERE THERE IS ONE AND LSI WHERE THERE IS NOT,
// and the difference is not a detail: LSE is 32768 Hz by construction
// and LSI is an RC oscillator the datasheet only bounds (table 46:
// 29.5..34 kHz). So a board without a crystal MEASURES its own LSI at
// boot, on TIM16's capture channel against PCLK, and every microsecond
// this suite prints is converted with that reading rather than with a
// nominal rate. The band a wake-up cost is judged against is the same
// either way; what changes is the scale the wall is read on.
//
// THE BACKSTOP IS THE IWDG, armed once in main() at about 32 seconds and
// refreshed at the top of every letter and inside every long loop. It
// cannot be turned off again (28.3.1), which is the point: a sleep with
// no wake behind it costs one reboot and a banner instead of a board
// that has to be re-flashed.
//
// What is exercised, letter by letter:
//   a  the block and the ladder: SLEEPDEEP and LPMS as the two-register
//      pair they are, the Reserved code refused, `armed()` as a pure
//      read, and the four rungs of the mapping this target chose
//   b  Sleep, the shallow rung: the tick keeps running and the idle
//      hook comes back on it
//   c  STOP: kernel time stands still for the whole sleep, measured on
//      the RTC - and the system clock comes back as HSISYS, which the
//      site's resume_clock() puts right
//   d  the wake-up cost of each rung, differenced against a control
//   e  a Stop through a REAL KERNEL: the vote round, the
//      first-event-after-wake contract, and the PLAIN site's honest
//      restriction (an armed time event matures LATE by the sleep)
//   f  THE TIMED SITE: the same deadline met on the wall, never early,
//      with the frozen span handed back to the ticker
//   g  ES0548 2.2.4 staged, and the entry preconditions that make a
//      Stop silently not happen
//   h  the register surface nothing on the board can stage, and what
//      it says
//   i  LPTIM1 THROUGH A STOP: which of its four kernel clocks keep it
//      counting (table 145), what a compare match is, and the match as
//      the wake from Stop 0 and Stop 1 through EXTI line 29
//   j  THE LPTIM SITE (Stm32g0LptimTimedSleepSite): the same deadlines
//      met on the wall with the RTC left to the application, and the
//      compare a disarm leaves behind
//      Neither drives a pad: LPTIM1's input and output stay unrouted.
//
//   k  (by name only) A USART AS THE WAKE (RM0444 33.5.21): a character
//      ends a Stop 0 and is received whole, on the LSE and on HSI16. The
//      character is one low pulse of LPTIM1, which runs through the Stop.
//      WIRE: PB0 (LPTIM1_OUT, AF5) to PA10 (USART1 RX, AF1), one jumper;
//      PA9 (USART1 TX) idles high and stays unconnected. The console is on
//      PA2 and PA3 on every board of this suite. Where PA9 and PA10 reach
//      another board (the STM32G0B1CB's pair), that one is held in reset.
//      It needs the crystal and skips without it, or without the jumper.
//
//   s  (by name only) STANDBY. The VCORE domain is powered off and the
//      wake comes back THROUGH THE RESET VECTOR, so this letter reboots
//      the board and resumes from a TAMP backup register - which is
//      what a program without SRAM has to do. Not in `z`.
//   u  (by name only) SHUTDOWN, the same one rung deeper.
//      Run either with
//          brio run <board> s --app test_stm32_sleep
//                  --expect="pass," --timeout 200
//
// build: boards = g0b1re,g071rb,g031k8,g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "kernel/tenuto.hpp"
#include "kernel/post.hpp"
#include "kernel/time_event.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/delay.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/lptim.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/pwr.hpp"
#include "stm32g0/reset.hpp"
#include "stm32g0/rtc.hpp"
#include "stm32g0/sleep.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/tim.hpp"
#include "stm32g0/usart.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

using P = brio::Managed<brio::Stm32g0Platform<>>;   // managed: a power manager runs here, every vote commits

/// The ruler every wait of this suite is timed on (util/test_wait.hpp):
/// the kernel's SysTick ticker composed across its reload. It needs
/// interrupts enabled and the tick running, so no wait below sits inside
/// a masked section or between Ticker::pause() and Ticker::resume().
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

constexpr UartPins console_pins{
    .tx = {'A', 2, PinFunction::af1},
    .rx = {'A', 3, PinFunction::af1},
};
using Serial = Uart<2, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

// ---------------------------------------------------------------------------
// The wall clock: the RTC's sub-second counter, 30.5 us per tick
// ---------------------------------------------------------------------------
//
// PREDIV_A 0 / PREDIV_S 32767 from a 32768 Hz crystal: ck_apre is the
// crystal itself and ck_spre is still exactly 1 Hz, so the calendar is a
// calendar AND the sub-second counter is a stopwatch. The reading is
// taken modulo the MINUTE, which is longer than any sleep this suite
// takes and keeps the arithmetic in 32 bits.

constexpr RtcPrescalers wall_prescalers{.async = 0, .sync = 32767};
/// The chapter's own low-power split (30.3.4), which letter j puts the
/// calendar on for a while.
constexpr RtcPrescalers lowpower_prescalers{.async = 127, .sync = 255};

bool wall_ready = false;

/// What RTCCLK really is, in hertz: the crystal's 32768 where the LSE
/// runs, and the LSI's MEASURED rate where it does not. Set once in
/// main(), before any letter, and used by every conversion below - a
/// nominal rate here would put a per-cent-sized error on every
/// microsecond this suite prints.
uint32_t rtcclk_hz = 32768;
bool wall_on_lse = false;
/// Whether the boot measurement really happened: false on a board that
/// runs the crystal (nothing to weigh) and false where LSI's edges never
/// reached the meter, which the banner then says out loud rather than
/// quoting a rate nobody watched.
bool lsi_weighed = false;

/// The wall's tick rate, READ FROM THE SILICON and not assumed: the
/// sub-second counter reloads from PREDIV_S once per ck_spre period, and
/// ck_spre is one hertz by construction, so PREDIV_S + 1 ticks make a
/// second whatever split is in force. Letter f hands the RTC to the
/// TIMED SITE, which owns different prescalers, and a helper that had
/// baked the split in would have reported nonsense there - it did, once,
/// which is why it reads the register now.
/// How many sub-second ticks make one CALENDAR second: PREDIV_S + 1,
/// whatever split is in force.
uint32_t wall_ticks_per_second() {
    return static_cast<uint32_t>(Rtc::prescalers().sync) + 1u;
}
uint32_t wall_modulus() { return 60u * wall_ticks_per_second(); }

/// How many sub-second ticks make one REAL second: ck_apre, which is
/// RTCCLK divided by PREDIV_A + 1 - and the two are NOT the same number
/// when a caller's stated RTCCLK rate is a deliberate over-estimate.
/// The timed site states a rate ABOVE the root it runs on, so its
/// calendar second is long; converting with the ROOT'S OWN measured rate
/// is what keeps this instrument honest about a site that is honest
/// about being slow. (It cost one verdict: a 500 ms deadline read 499 ms
/// of "wall" that was really 500 ms of world.)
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
    const uint32_t per_second = wall_ticks_per_second();
    return static_cast<uint32_t>(r.time.second) * per_second +
           (per_second - 1u - r.subsecond);
}

uint32_t wall_delta(uint32_t from, uint32_t to) {
    return (to >= from) ? (to - from) : (wall_modulus() - from + to);
}

uint32_t wall_us(uint32_t ticks) {
    return static_cast<uint32_t>((static_cast<uint64_t>(ticks) * 1'000'000ULL) /
                                 wall_hz());
}
uint32_t wall_ms(uint32_t ticks) {
    return static_cast<uint32_t>((static_cast<uint64_t>(ticks) * 1000ULL) /
                                 wall_hz());
}

// ---------------------------------------------------------------------------
// The LSI meter: what the wall runs on when there is no crystal
// ---------------------------------------------------------------------------
//
// TIM16's capture channel with TISEL pointing at LSI (25.6.18's code 1),
// against a counter clocked from PCLK - the technique test_stm32_rtc's
// letter c owns and states the reason for: an UNFILTERED capture of an
// internal clock line errs in BOTH directions (a missed edge lengthens
// an interval, an over-capture shortens one), so the estimator is the
// MEDIAN of a batch, which both tails have to outnumber before they can
// move it. The input filter is on as well, which is the other half of
// that letter's finding.
//
// The prescaler is 15, so one timer tick is 250 ns and an LSI period of
// about 32 us is ~128 ticks: far inside a 16-bit counter and far above
// the capture's own resolution.

using LsiMeter = TimIntervalMeter<Tim<16>, 0>;
constexpr uint16_t lsi_meter_prescaler = 15;

/// The LSI's rate in hertz, or 0 when its edges never arrived. Bounded:
/// a board that cannot measure gets an honest zero and the caller says
/// so, rather than a number nobody watched.
uint32_t measure_lsi_hz() {
    Rcc::lsi_enable(true);
    if (!Rcc::lsi_wait_ready()) {
        return 0;
    }
    Tim<16>::bus_clock(true);
    Tim<16>::enable(false);
    if (!LsiMeter::setup(lsi_meter_prescaler, 8)) {
        return 0;
    }
    if (!Tim<16>::input_select(0, Rcc::lsi_tim16_ti1_code)) {
        return 0;
    }
    (void)Tim<16>::isr();
    LsiMeter::restart();

    static uint32_t samples[33];
    constexpr uint16_t want = 33;
    uint16_t got = 0;
    // THE WAIT IS BOUNDED ON THE METER'S OWN COUNTER, which runs from
    // setup() at PCLK / 16: this runs at boot, with interrupts masked and
    // no tick started, so the SysTick ruler cannot run yet. Thirty-four
    // edges of an LSI inside table 46's band (29.5 kHz at the slowest)
    // take at most 1.2 ms; the budget is 20 ms. The counter is 16 bits
    // wide and wraps every 16 ms, so it is read every turn and the 16-bit
    // differences are summed.
    constexpr uint32_t budget_counts =
        20'000u * (SysClock::hz / (lsi_meter_prescaler + 1u) / 1'000'000u);
    uint32_t elapsed = 0;
    uint16_t last = static_cast<uint16_t>(Tim<16>::count());
    while (got < want && elapsed < budget_counts) {
        const uint16_t now = static_cast<uint16_t>(Tim<16>::count());
        elapsed += static_cast<uint16_t>(now - last);
        last = now;
        if ((Tim<16>::flags() & LsiMeter::capture_flag) == 0u) {
            continue;
        }
        Tim<16>::clear_flags(LsiMeter::capture_flag);
        const std::optional<uint32_t> d = LsiMeter::interval();
        if (d.has_value()) {
            samples[got++] = *d;
        }
    }
    Tim<16>::release();
    if (got != want) {
        return 0;
    }
    for (uint16_t i = 1; i < want; ++i) {
        const uint32_t key = samples[i];
        uint16_t j = i;
        while (j != 0u && samples[j - 1u] > key) {
            samples[j] = samples[j - 1u];
            --j;
        }
        samples[j] = key;
    }
    const uint32_t median = samples[want / 2u];
    if (median == 0u) {
        return 0;
    }
    return (SysClock::hz / (lsi_meter_prescaler + 1u)) / median;
}

// ---------------------------------------------------------------------------
// The backstop
// ---------------------------------------------------------------------------
//
// 28.3.1: once started, nothing this program writes stops it again. So it
// is armed ONCE, generously, and fed - which is the shape a real
// application's watchdog has anyway.

void feed() { Iwdg::refresh(); }

bool arm_backstop() {
    // /256 with the full reload: about 32 s at this die's LSI.
    return Iwdg::arm(IwdgConfig{.prescaler = IwdgPrescaler::div256,
                                .reload = 0x0FFF,
                                .window = 0x0FFF});
}

// ---------------------------------------------------------------------------
// Shared state
// ---------------------------------------------------------------------------

uint32_t boot_flags = 0;
uint32_t boot_sr1 = 0;
bool lse_ok = false;

/// Counted by the RTC handler so that "the wake was the alarm" is a fact
/// on the console and not an assumption.
volatile uint32_t rtc_wakes = 0;

/// Which body the shared RTC vector runs: the timed site's four acts, or
/// a bare acknowledgement. Both are compiled and only one is right at a
/// time, so every letter that drives the RTC by hand says so.
bool timed_round = false;

/// Whether a kernel is running at all: the bare-metal letters share the
/// same vector and must not post into a queue nobody pumps.
bool kernel_live = false;

using Site = Stm32g0SleepSite<SysClock>;

/// The timed site runs on the same root the wall does, and states a rate
/// NOT BELOW it - late, never early, which is the direction the
/// contract wants. THE STATEMENT IS A COMPILE-TIME CONFIGURATION and the
/// root is a BOARD fact: every board of this desk runs its crystal, so
/// the site takes the LSE and states 32800 against a crystal that runs
/// at 32768, an over-estimate of about a per mille. Letter f then checks
/// the statement against the rate this boot MEASURED rather than
/// trusting it, and declines its timing verdicts if a die is ever found
/// running faster than the number stated for it.
constexpr TimedSleepConfig timed_cfg{.rtcclk_hz = 32800,
                                     .source = RtcClockSource::lse};
using TimedSite = Stm32g0TimedSleepSite<P, SysClock, timed_cfg>;

/// The LPTIM site of letter j. The source is a compile-time configuration
/// and the root is a board fact: every board this suite is built for fits
/// a crystal, so the site takes the LSE, whose stated rate is its true one.
constexpr LptimTimedSleepConfig lptim_cfg{.instance = 1,
                                          .source = LptimClock::lse,
                                          .rate_hz = 32'768,
                                          .prescaler = LptimPrescaler::div32};
using LptimSite = Stm32g0LptimTimedSleepSite<P, SysClock, lptim_cfg>;

/// Whether the LPTIM site's kernel runs: which manager the probe speaks
/// to, and which body LPTIM1's vector runs - the site's, or letter i's.
volatile bool lptim_round = false;

bool within(uint32_t v, uint32_t lo, uint32_t hi) { return v >= lo && v <= hi; }

/// A measurement window a transmit interrupt walks through is not a
/// measurement. The answer is dropped here: a wedged console only
/// lengthens what follows, and the one window a derived bound judges
/// (letter d) asks brio::console_drain() itself and acts on it.
void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

bool wall_split(const RtcPrescalers& p) {
    if (Rtc::prescalers().sync == p.sync && Rtc::prescalers().async == p.async) {
        return true;
    }
    return Rtc::init(p,
                     RtcDateTime{.hour = 0, .minute = 0, .second = 0,
                                 .day = 1, .month = 1, .year = 24,
                                 .weekday = 1});
}
/// Put the RTC back on this suite's own stopwatch split after a letter
/// that changed it (the timed site owns different prescalers).
bool wall_up() { return wall_split(wall_prescalers); }

/// One bare sleep: arm the RTC's wake-up timer `counts` ticks of
/// RTCCLK/16 ahead, arm `mode`, stop, and report how long the wall says
/// it took. The NVIC line is the wake; the handler acknowledges.
///
/// THE TICK IS PAUSED AROUND A DEEP SLEEP, and that is not tidiness.
/// 4.3.3: a WFI enters a low-power mode "only if no interrupt is
/// pending", and this kernel's SysTick raises one every millisecond;
/// once the Stop is taken HCLK stops and SysTick with it, so on a bare
/// board the window is one instruction wide - but under a debugger's
/// DBGMCU_CR.DBG_STOP the debug logic keeps HCLK running inside the
/// Stop and the next tick ends it (letter c measures both). Pausing
/// costs nothing at all, because kernel time stops in a Stop anyway
/// (that is what the timed site exists to repair), and it makes the
/// entry deterministic in both states.
SysclkSource woke_source = SysclkSource::pllrclk;
SysclkSource resumed_source = SysclkSource::pllrclk;
bool resumed_clock = false;

uint32_t one_sleep(PwrMode mode, uint32_t counts, bool pause_tick = true) {
    // THE VECTOR IS SHARED and its behaviour is a variable, so a
    // bare-metal sleep says which body it wants. Letter f leaves
    // `timed_round` set, and a later letter that inherited it would find
    // its clock ALREADY RESTORED by the timed site's own act zero before
    // it could look - which is a true statement about a wake that never
    // happened the way the letter thought. (It cost this suite a warm-run
    // failure that a cold run never showed.)
    timed_round = false;
    Nvic::clear_pending(Rtc::irq());
    Nvic::enable(Rtc::irq());
    if (!Rtc::set_wakeup(RtcWakeupClock::div16, counts, true)) {
        return 0;
    }
    // A NVIC line left pending by an earlier assertion is a pending
    // interrupt like any other, and 4.3.3 aborts a Stop entry on one -
    // so the line is swept AFTER the timer is armed as well as before.
    Nvic::clear_pending(Rtc::irq());
    if (pause_tick) {
        Ticker::pause();
    }
    const uint32_t t0 = wall();
    (void)Pwr::arm(mode);
    __DSB();
    __WFI();
    // WHAT SYSCLK IS AT THE INSTANT OF WAKING, sampled before anything
    // puts it back: 4.3.6's "the system clock, when exiting Stop 0 or
    // Stop 1 mode, is the HSISYS clock". It is captured HERE rather
    // than in a second sleep of its own, because a second sleep is a
    // second chance to be aborted by a pending line and this one has
    // already proved it slept.
    woke_source = Rcc::sysclk_status();
    resumed_clock = Site::resume_clock();
    resumed_source = Rcc::sysclk_status();
    const uint32_t t1 = wall();
    if (pause_tick) {
        Ticker::resume();
    }
    (void)Pwr::arm(PwrMode::sleep);
    Rtc::clear_wakeup();
    Nvic::disable(Rtc::irq());
    return wall_delta(t0, t1);
}

// =============================================================================
// a - the block and the ladder
// =============================================================================
void ta_ladder() {
    feed();
    print(serial, "  PWR: CR1=", hex(Pwr::cr1()), " CR3=", hex(Pwr::cr3()),
          " SR1=", hex(Pwr::sr1()), " SR2=", hex(Pwr::sr2()),
          " range=", Pwr::range(), crlf);

    bench.verdict("the PWR block answers, which means its bus clock is open "
                  "(5.2.17)",
                  Pwr::bus_clock() && (Pwr::range() == 1u || Pwr::range() == 2u));
    bench.verdict("this program runs in Range 1, the only range the flash "
                  "latency table in clock.hpp is written for",
                  Pwr::range() == 1u);

    // THE MODE IS TWO REGISTERS IN TWO PLACES, and neither is the
    // other's. With SLEEPDEEP clear, LPMS says nothing at all.
    Pwr::deep_sleep(false);
    bench.verdict("with SLEEPDEEP clear the armed mode is Sleep, whatever "
                  "LPMS holds",
                  Pwr::mode() == PwrMode::sleep);
    bench.verdict("and a Reserved LPMS code is refused before it reaches "
                  "PWR_CR1 (4.4.1 marks 010 Reserved)",
                  !Pwr::arm(static_cast<PwrMode>(2)));

    // THE LADDER THIS TARGET CHOSE. Each rung armed, then read back off
    // the silicon - there is no shadow variable anywhere in this
    // stratum, so armed() IS the state.
    struct Leg {
        const char* name;
        SleepDepth depth;
        PwrMode mode;
        SleepDepth reported;
    };
    const Leg legs[] = {
        // NB the names carry no " -> " and no "ALL:": both are
        // brio's own markers, and a verdict line that contains
        // one truncates the capture. (It did: the arrow in this table
        // and a "WALL:" three letters down between them made every z run
        // stop early, and the suite looked broken when it was not.)
        {"none maps to Sleep", SleepDepth::none, PwrMode::sleep,
         SleepDepth::none},
        {"light maps to Sleep too (nothing lives between Sleep and Stop "
         "here)",
         SleepDepth::light, PwrMode::sleep, SleepDepth::none},
        {"standby maps to Stop 0 (main regulator, the fastest deep wake)",
         SleepDepth::standby, PwrMode::stop0, SleepDepth::standby},
        {"deep maps to Stop 1 (low-power regulator, the deepest RESUMABLE "
         "mode this family has)",
         SleepDepth::deep, PwrMode::stop1, SleepDepth::deep},
    };
    for (const Leg& leg : legs) {
        const bool armed = Site::arm(leg.depth);
        const bool right_mode = Pwr::mode() == leg.mode;
        const bool right_report = Site::armed() == leg.reported;
        bench.verdict(leg.name, armed && right_mode && right_report);
    }
    Site::disarm();
    bench.verdict("disarm() puts the machine back to the kernel's own idle",
                  Site::armed() == SleepDepth::none &&
                      Pwr::mode() == PwrMode::sleep);

    // THE TWO MODES DELIBERATELY OFF THE LADDER. They are reachable, and
    // saying so is the point: sleep.hpp's header explains why no rung
    // maps there (a program does not RESUME from them, so the model's
    // first-event-after-wake contract has nothing to happen in).
    bench.verdict("Standby and Shutdown are still ARMABLE by hand through "
                  "Pwr - off the ladder is not out of reach",
                  Pwr::arm(PwrMode::standby) &&
                      Pwr::mode() == PwrMode::standby &&
                      Pwr::arm(PwrMode::shutdown) &&
                      Pwr::mode() == PwrMode::shutdown);
    (void)Pwr::arm(PwrMode::sleep);
    bench.verdict("and the site reports the deepest rung for either, never "
                  "something shallower than what is really armed",
                  (Pwr::arm(PwrMode::standby), Site::armed()) == SleepDepth::deep);
    (void)Pwr::arm(PwrMode::sleep);

    // The per-part geometry, from the reserve.
    print(serial, "  wake-up pins bonded here:");
    for (uint8_t i = 1; i <= 6u; ++i) {
        if (Pwr::wakeup_pin_present(i)) {
            print(serial, " WKUP", i);
        }
    }
    print(serial, " (", pwr_wakeup_pin_count(), " of six)", crlf);
    // EVERY pin, not one sample of it: a part's roster is whatever the
    // header's own EWUPn bits say, and the claim is that the driver
    // takes exactly those and refuses the rest. That is one census on a
    // part with six and the same census on a part with four, which is
    // why nothing here is a magic minimum.
    bool roster_ok = !Pwr::wakeup_pin(7, true);   // there is no seventh
    for (uint8_t i = 1; i <= 6u; ++i) {
        const bool present = Pwr::wakeup_pin_present(i);
        if (Pwr::wakeup_pin(i, true) != present ||
            Pwr::wakeup_pin(i, false) != present) {
            roster_ok = false;
        }
    }
    Pwr::clear_wakeup_flags();
    bench.verdict("this part bonds the wake-up pins the reserve reads off "
                  "PWR_CR3's own EWUPn bits, and a pin it has not got is "
                  "REFUSED rather than written - every one of the six asked "
                  "for in turn, and a seventh that no G0 has",
                  roster_ok && pwr_wakeup_pin_count() >= 4u);
    bench.verdict("the Standby pull registers follow the GPIO bonding: port "
                  "A has one, port G is nowhere",
                  Pwr::standby_pull('A', 0, false, false) &&
                      !Pwr::standby_pull('G', 0, false, false));
    bench.verdict("and asking for a pull-up and a pull-down at once is a "
                  "contradiction, not a resolution (4.4.8)",
                  !Pwr::standby_pull('A', 0, true, true));
}

// =============================================================================
// b - Sleep, the shallow rung
// =============================================================================
void tb_sleep() {
    feed();
    // The kernel's own idle path, with nothing armed: HCLK, SysTick and
    // every peripheral keep running (5.3), so the tick brings it back.
    Site::disarm();
    console_drain();
    const uint32_t k0 = Ticker::millis();
    const uint32_t w0 = wall();
    for (uint16_t i = 0; i < 32u; ++i) {
        P::idle();
    }
    const uint32_t kernel_ms = Ticker::millis() - k0;
    const uint32_t wall_span = wall_ms(wall_delta(w0, wall()));
    print(serial, "  32 idle() calls: ", kernel_ms, " ms of kernel tick over ",
          wall_span, " ms of wall", crlf);
    bench.verdict("Sleep does not stop the timebase: the kernel tick tracks "
                  "the wall through 32 sleeps",
                  kernel_ms >= 25u && kernel_ms <= wall_span + 3u &&
                      wall_span <= kernel_ms + 8u);
    bench.verdict("and idle() returns with interrupts enabled",
                  P::interrupts_enabled());
    bench.verdict("nothing deeper was armed while it did so",
                  Pwr::mode() == PwrMode::sleep);
}

// =============================================================================
// c - Stop: kernel time stands still, and the clock comes back changed
// =============================================================================
void tc_stop_freezes() {
    feed();
    // ~250 ms on RTCCLK/16: 2048 counts of a 2048 Hz clock.
    constexpr uint32_t counts = 512;   // (512 + 1) / 2048 s
    console_drain();

    // FIRST, THE CONTROL: the same sleep with the kernel's tick still
    // armed. 4.3.3's "only if no interrupt is pending" is what this
    // measures - AND WHAT A DEBUGGER LEFT BEHIND DECIDES THE ANSWER.
    // DBGMCU_CR.DBG_STOP keeps HCLK running inside a Stop so that a
    // probe can still talk to the core; with it set SysTick keeps
    // firing and the next tick ends the sleep, with it clear HCLK
    // stops with the WFI and the sleep lasts. The bit outlives every
    // reset but a power-on and OpenOCD sets it at every connection
    // that finds the DBGMCU's clock gate open, so this letter READS
    // the bit and judges the state it finds rather than assuming one:
    // "the sleep does not last" is true of the probe's setting and not
    // of the silicon.
    const uint32_t with_tick_ticks = one_sleep(PwrMode::stop1, counts, false);
    const uint32_t with_tick = wall_ms(with_tick_ticks);
    const uint32_t k0 = Ticker::millis();
    const uint32_t rtc0 = rtc_wakes;   // the count is cumulative: this sleep's own
    const uint32_t slept = one_sleep(PwrMode::stop1, counts);
    const uint32_t kernel_ms = Ticker::millis() - k0;
    const uint32_t rtc_ended = rtc_wakes - rtc0;
    const uint32_t slept_ms = wall_ms(slept);
    const bool dbg_stop = Pwr::debug_in_stop();
    // THE BAND, DERIVED, in the wall's own ticks: the wake-up timer and
    // the calendar count the same RTCCLK, so no oscillator's error enters
    // (the milliseconds printed convert with the root's rate). 30.6.6: the
    // first WUTF comes between WUT and WUT + 1 periods of RTCCLK/16 after
    // WUTE, 8192..8208 RTCCLK cycles. one_sleep()'s first reading follows
    // WUTE by a few register accesses, under a cycle of RTCCLK; its last
    // follows the wake by the Stop 1 exit (DS13560 table 37: 11.2 us from
    // flash), the RTC's handler and at most one kernel tick handler at
    // HSISYS's 16 MHz (under 300 cycles each, 37.5 us), the PLL's relock
    // (table 47's tLOCK, 40 us) and the reading itself: under 100 us, four
    // RTCCLK cycles. Each reading is a live counter (BYPSHAD set), so the
    // difference of two is off the time between them by under one tick.
    // In ticks of RTCCLK / (PREDIV_A + 1), div = PREDIV_A + 1: more than
    // 8192 / div - 2, so at least 8192 / div - 1; under 8208 / div +
    // 4 / div + 1, so at most their ceilings' sum. This suite's wall has
    // div = 1: 8191..8212.
    const uint32_t div = static_cast<uint32_t>(Rtc::prescalers().async) + 1u;
    const uint32_t stop_lo = (counts * 16u) / div - 1u;
    const uint32_t stop_hi = ((counts + 1u) * 16u + div - 1u) / div + (4u + div - 1u) / div;
    print(serial, "  a 250 ms Stop 1 with the kernel tick STILL ARMED lasted ",
          with_tick, " ms; with it paused, ", slept_ms,
          " (DBGMCU_CR.DBG_STOP = ", dbg_stop, "); in wall ticks ", with_tick_ticks,
          " and ", slept, ", the band ", stop_lo, "..", stop_hi, crlf);
    if (dbg_stop) {
        bench.verdict("UNDER A DEBUGGER'S DBG_STOP the debug logic keeps HCLK "
                      "and SysTick running inside a Stop, and a Stop entered "
                      "with the tick armed is ended by the next tick",
                      with_tick < 100u);
    } else {
        bench.verdict("A STOP ENTERED WITH THE TICK ARMED LASTS on a board no "
                      "debugger has touched: 4.3.3's pending-interrupt window "
                      "is one instruction wide, and HCLK stops with the WFI",
                      within(with_tick_ticks, stop_lo, stop_hi));
    }
    print(serial, "  a Stop 1 of ", slept_ms,
          " ms of wall advanced the kernel tick by ", kernel_ms, " ms", crlf);
    bench.verdict("the sleep really happened, and the RTC saw all of it: the wake-up "
                  "timer's first period in the wall's own ticks (the band derived)",
                  within(slept, stop_lo, stop_hi));
    bench.verdict("KERNEL TIME STANDS STILL ACROSS A STOP - SysTick rides "
                  "HCLK and HCLK is one of the clocks that stopped (5.3)",
                  kernel_ms < 20u);
    bench.verdict("and the RTC's own vector is what ended it",
                  rtc_ended > 0u);

    // WHAT COMES BACK IS HSISYS (4.3.6), and the reading was taken
    // inside the very sleep judged above - see one_sleep().
    print(serial, "  SYSCLK at the instant of waking: ",
          static_cast<uint32_t>(woke_source),
          " (0 = HSISYS, 2 = PLLRCLK); after resume_clock(): ",
          static_cast<uint32_t>(resumed_source), crlf);
    bench.verdict("a Stop drops SYSCLK to HSISYS and stops the PLL (4.3.6) - "
                  "a program at 64 MHz wakes at 16",
                  woke_source == SysclkSource::hsisys);
    bench.verdict("and the site's resume_clock() puts the clock task back "
                  "where it promised to be",
                  resumed_clock && resumed_source == SysclkSource::pllrclk);
    // NOTHING MAY BE PRINTED BETWEEN THE WFI AND THAT RESTORE - the
    // console's divisor was computed for 64 MHz and the USART is fed a
    // quarter of it in between - which is why every reading above is
    // taken into a variable and reported afterwards. There is no
    // verdict for that: it is a property of how this letter is written,
    // and a verdict that cannot fail is noise.
}

// =============================================================================
// d - what each rung costs to leave
// =============================================================================
void td_wake_cost() {
    feed();
    // WHAT THIS DESK CAN AND CANNOT SAY, stated before the numbers.
    // DS13560 table 37 puts the wake from Stop 0 at 5.6 us typical and
    // from Stop 1 at 9.0 - and the finest clock that survives a Stop on
    // this chip is the RTC's own sub-second counter at 30.5 us a tick.
    // Every TIM lives in the VCORE domain and stops; SysTick rides HCLK
    // and stops with it; there is nothing else. So what follows is a
    // BOUND and a shape, not a latency, and the ordering the ladder
    // rests on is DECLINED rather than guessed at.
    //
    // The loop is N whole rounds of arm-sleep-wake against the same N
    // rounds of the shallowest rung, with the alarm RE-ARMED every round
    // - and even so it locks to RTCCLK: a sub-tick overhead is
    // quantized away by the very clock that paces the loop.
    constexpr uint16_t rounds = 32;
    constexpr uint32_t counts = 15;   // (15 + 1) / 2048 s ~ 7.8 ms

    struct Leg {
        const char* name;
        PwrMode mode;
        bool flash_down;
    };
    const Leg legs[] = {
        {"Sleep", PwrMode::sleep, false},
        {"Stop 0", PwrMode::stop0, false},
        {"Stop 1", PwrMode::stop1, false},
        {"Stop 1, flash powered down", PwrMode::stop1, true},
    };
    uint32_t per_round[4] = {0, 0, 0, 0};
    uint8_t n = 0;
    bool drained = true;
    for (const Leg& leg : legs) {
        feed();
        Pwr::flash_power_down_stop(leg.flash_down);
        // A line leaving the console during the rounds is an interrupt
        // inside them, and the spread below is judged to two wall ticks.
        drained = brio::console_drain<Ruler, Serial>();
        if (!drained) {
            break;
        }
        const uint32_t t0 = wall();
        for (uint16_t i = 0; i < rounds; ++i) {
            (void)one_sleep(leg.mode, counts);
        }
        const uint32_t span = wall_delta(t0, wall());
        per_round[n++] = wall_us(span) / rounds;
    }
    Pwr::flash_power_down_stop(false);
    if (!drained) {
        bench.skip("the console did not drain: the timed rounds would carry its interrupt");
        return;
    }

    for (uint8_t i = 0; i < n; ++i) {
        print(serial, "  ", legs[i].name, ": ", per_round[i],
              " us per arm-sleep-wake round", crlf);
    }
    const uint32_t tick_us = wall_us(1);
    const uint32_t stop0 = per_round[1] > per_round[0]
                               ? per_round[1] - per_round[0] : 0u;
    const uint32_t stop1 = per_round[2] > per_round[0]
                               ? per_round[2] - per_round[0] : 0u;
    print(serial, "  the wall's own tick is ", tick_us,
          " us, and DS13560 table 37 puts these wakes at 5.6 us (Stop 0) "
          "and 9.0 (Stop 1) - so the differences below are AT the "
          "instrument's resolution and are a bound, not a latency", crlf);
    print(serial, "  Stop 0 - Sleep = ", stop0, " us, Stop 1 - Sleep = ",
          stop1, " us, per round", crlf);

    // THE BOUNDS, DERIVED. A round is a whole number of wall ticks: the
    // wake-up timer counts the wall's own root and is re-armed on its
    // edges, so a cost that crosses a tick edge costs the whole tick, and
    // a cost of c microseconds adds at most ceil(c / 30.5) ticks. What a
    // Stop adds to a Sleep's round is its wake - at most 11.2 us, DS13560
    // table 37's Stop 1 from a powered-down flash, the dearest row - and
    // the PLL's relock in resume_clock(), at most 40 us (table 47's
    // tLOCK): 51.2 us, two ticks. Each figure is one wall span over 32
    // rounds truncated twice (to whole microseconds, then per round), so
    // a difference of two figures is off by under 2 us. Hence:
    //   any leg minus another   <= wall_us(2) + 2   (61 + 2 on the crystal)
    //   flash down minus flash on <= wall_us(1) + 2  (11.2 us is under a tick)
    const uint32_t two_ticks = wall_us(2u) + 2u;
    const uint32_t one_tick = wall_us(1u) + 2u;
    print(serial, "  the bounds: legs within ", two_ticks, " us of each other, the "
          "flash's power-down within ", one_tick, " us", crlf);
    uint32_t round_lo = 0xFFFFFFFFu;
    uint32_t round_hi = 0;
    for (uint8_t i = 0; i < n; ++i) {
        if (per_round[i] < round_lo) {
            round_lo = per_round[i];
        }
        if (per_round[i] > round_hi) {
            round_hi = per_round[i];
        }
    }
    bench.verdict("every rung wakes: no round was lost, and the four legs "
                  "took the same time to within two wall ticks per round",
                  n == 4u && round_lo != 0u && round_hi - round_lo <= two_ticks);
    bench.verdict("A STOP COSTS AT MOST TWO WALL TICKS MORE TO LEAVE THAN "
                  "A SLEEP - its wake and the PLL's relock, quantized to the "
                  "wall's ticks - which is the whole of what this desk can say, "
                  "and it agrees with the datasheet's 5.6..11.2 us",
                  stop0 <= two_ticks && stop1 <= two_ticks);
    // THE ORDERING IS DECLINED, and saying so is the point: the mapping
    // of `standby` to Stop 0 and `deep` to Stop 1 rests on 4.1.3's
    // regulator argument and on table 37, not on a measurement this
    // bench can make.
    print(serial, "  Stop 0 against Stop 1: ",
          per_round[1] == per_round[2]
              ? "indistinguishable on this instrument"
              : "different by less than the resolution", crlf);
    bench.skip("the ordering of Stop 0 and Stop 1: every counter fine enough "
               "to resolve it stops in Stop, so the ladder's ordering rests on "
               "4.1.3 and DS13560 table 37 and is not claimed as measured");
    bench.verdict("and powering the flash down over a Stop costs at most the one "
                  "wall tick its wake can cross (table 37 prices it at about 4 us)",
                  per_round[3] <= per_round[2] + one_tick);
}

// =============================================================================
// e - a Stop through a real kernel, and the plain site's restriction
// =============================================================================

struct Blip {};
struct Woke {};   ///< posted by the RTC handler on a plain-site wake

struct Probe : Fsm<Probe, SleepVote, PrepareSleep, Resume, Blip, Woke> {
    static inline EventQueue<Event, 8, P> queue;
    static inline TimeEvent<P, Probe, Blip> deadline{Blip{}};

    static inline uint16_t blips = 0;
    static inline uint16_t woke = 0;
    static inline uint16_t wakes = 0;
    static inline uint16_t votes = 0;
    static inline bool last_ok = false;
    static inline uint32_t blip_wall = 0;
    static inline SleepDepth last_report = SleepDepth::none;

    static void clear() {
        blips = woke = wakes = votes = 0;
        last_ok = false;
        blip_wall = 0;
        last_report = SleepDepth::none;
    }

    static void init() { start(&only); }
    static Status only(const Event& e);
};

using PlainManager = PowerManager<P, Site, PowerConfig{}, Probe>;
using TimedManager = PowerManager<P, TimedSite, PowerConfig{}, Probe>;
using PlainKernel = Tenuto<P, Probe, PlainManager>;
using TimedKernel = Tenuto<P, Probe, TimedManager>;
using LptimManager = PowerManager<P, LptimSite, PowerConfig{}, Probe>;
using LptimKernel = Tenuto<P, Probe, LptimManager>;

/// "Nothing more to do", to the manager of the round under way.
void ask_none() {
    const SleepRequested none{SleepDepth::none, reply_to<Probe, SleepVote>()};
    if (lptim_round) {
        post<LptimManager>(none);
    } else if (timed_round) {
        post<TimedManager>(none);
    } else {
        post<PlainManager>(none);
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
            p.reply.send(SleepVote{true});
            return handled();
        },
        [](Resume w) {
            ++wakes;
            last_report = w.was;
            return handled();
        },
        [](Woke) {
            // THE MODEL'S CONVENTION, and with a Stop it is
            // LOAD-BEARING: a wake path with nothing to say says it
            // with SleepRequested{none}. Without it the manager never
            // learns the machine came back, the site is never
            // disarmed, and on this target that means the clock stays
            // at 16 MHz and the KERNEL'S TICK STAYS PAUSED - so
            // nothing matures, ever.
            ++woke;
            ask_none();
            return handled();
        },
        [](Blip) {
            ++blips;
            blip_wall = wall();
            // THE CONVENTION (util/power.hpp): after a wake, speak to
            // the manager - here, nothing more to do, so say none.
            ask_none();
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

void te_kernel_stop() {
    feed();
    (void)wall_up();
    PlainKernel::init_all();
    Probe::clear();
    timed_round = false;
    kernel_live = true;

    Nvic::enable(Rtc::irq());
    // The wake is the RTC's own, 250 ms out: the manager knows nothing
    // about it, which is the point - a deep sleep's wake source is the
    // application's business and the model never asks.
    (void)Rtc::set_wakeup(RtcWakeupClock::div16, 512, true);

    console_drain();
    const uint32_t w0 = wall();
    const uint32_t k0 = Ticker::millis();
    Probe::deadline.arm(500u);
    post<PlainManager>(SleepRequested{SleepDepth::deep,
                                      reply_to<Probe, SleepVote>()});
    pump_until_blip<PlainKernel>(3000u);
    Rtc::clear_wakeup();
    Nvic::disable(Rtc::irq());
    kernel_live = false;

    const uint32_t to_blip = wall_ms(wall_delta(w0, Probe::blip_wall));
    const uint32_t kernel_ms = Ticker::millis() - k0;
    print(serial, "  the round: ", Probe::votes, " vote(s), ", Probe::wakes,
          " Resume(s) at depth ",
          static_cast<uint32_t>(Probe::last_report), "; a 500 ms event "
          "matured after ", to_blip, " ms of WALL and ", kernel_ms,
          " ms of kernel tick", crlf);

    bench.verdict("the vote round ran and the site was armed at the depth "
                  "the target really took",
                  Probe::votes >= 1u && Probe::last_ok &&
                      Probe::last_report == SleepDepth::deep);
    bench.verdict("the first event after the wake ended the round - nothing "
                  "polled, and the manager disarmed on its own",
                  Probe::woke >= 1u && Probe::wakes >= 1u &&
                      Site::armed() == SleepDepth::none);
    bench.verdict("the deadline was met in KERNEL time, which is all the "
                  "kernel promises",
                  Probe::blips == 1u && kernel_ms >= 500u);
    bench.verdict("BUT NOT ON THE WALL - with the plain site the sleep is "
                  "time the tick never counted, so the event matured LATE "
                  "by about the length of the Stop",
                  to_blip > 700u);
}

// =============================================================================
// f - the timed site: the same deadline, on the wall
// =============================================================================
void tf_timed_site() {
    feed();
    const bool up = TimedSite::init();
    print(serial, "  the timed site ", up ? "initialized" : "REFUSED",
          "; its prescalers are A ", TimedSite::prescalers.async, " / S ",
          TimedSite::prescalers.sync, ", its fast alarm clock ",
          TimedSite::fast_hz, " Hz, and it reaches ",
          TimedSite::fast_span_ticks, " ticks on it", crlf);
    bench.verdict("the timed site comes up on the root this board runs the "
                  "RTC on", up);
    if (!up) {
        return;
    }

    // THE SITE'S OWN CONTRACT, in the open: it converts with a STATED
    // rate, and every promise it makes ("late, never early") holds only
    // while that statement is at or above the true rate. On a crystal
    // the statement is a per mille high by construction; on an LSI it is
    // a compile-time number against a rate this boot measured, and the
    // two are printed side by side so the "not one early" verdicts below
    // can be READ rather than merely believed - a die found running
    // faster than the number stated for it would show up here first and
    // in those verdicts second.
    print(serial, "  the site states ", timed_cfg.rtcclk_hz,
          " Hz for RTCCLK against the ", rtcclk_hz,
          wall_on_lse ? " Hz of the crystal" : " Hz this boot measured on LSI",
          timed_cfg.rtcclk_hz >= rtcclk_hz ? " - at or above it, which is the "
                                             "direction the contract wants"
                                           : " - BELOW IT, which is the one "
                                             "direction that can mature an "
                                             "event early",
          crlf);

    // The alarm's arithmetic, checked before any sleep: ceil of the
    // deadline in ck_wut counts.
    TimedKernel::init_all();
    Probe::clear();
    timed_round = true;
    kernel_live = true;
    Probe::deadline.arm(500u);
    const bool armed = TimedSite::arm(SleepDepth::deep);
    const uint32_t reload = TimedSite::last_reload();
    const bool fast = TimedSite::last_alarm_was_fast();
    TimedSite::disarm();
    Probe::deadline.disarm();
    const uint32_t want = (500u * TimedSite::fast_hz + P::ticks_per_second - 1u) /
                          P::ticks_per_second;
    print(serial, "  a 500 ms deadline placed the alarm at reload ", reload,
          " on the ", fast ? "fast" : "one-second",
          " clock; the arithmetic says ", want, crlf);
    bench.verdict("the alarm lands where the stated arithmetic puts it",
                  armed && fast && reload == want);
    // NOTHING MAY BE PRINTED BETWEEN arm() AND disarm(). arm() pauses
    // the kernel's tick for a deep rung, so the frozen span the resync
    // hands back is the WHOLE armed window - and a verdict line is four
    // milliseconds of console. The two calls therefore go back to back
    // and the judging happens afterwards.
    const bool no_deadline_armed = TimedSite::arm(SleepDepth::deep);
    const bool no_alarm = !TimedSite::alarm_armed();
    TimedSite::disarm();
    const uint32_t napless = TimedSite::last_advance();
    bench.verdict("a deadline-less round places no alarm at all",
                  no_deadline_armed && no_alarm);
    bench.verdict("and a round that never slept advances at most a tick",
                  napless <= 1u);

    // THE ROUND TRIP.
    TimedKernel::init_all();
    Probe::clear();
    // THE CONSOLE IS DRAINED BEFORE THE CLOCK IS STARTED, not after.
    // The lines printed above take tens of milliseconds to leave at
    // 115200, and a drain placed between arming the deadline and
    // stamping the wall would put all of them INSIDE the measurement,
    // and the verdict that must never be wrong here - "the event did
    // not mature early" - is exactly the one such a window breaks.
    console_drain();
    const uint32_t w0 = wall();
    const uint32_t k0 = Ticker::millis();
    Probe::deadline.arm(500u);
    post<TimedManager>(SleepRequested{SleepDepth::deep,
                                      reply_to<Probe, SleepVote>()});
    pump_until_blip<TimedKernel>(3000u);
    const uint32_t to_blip = wall_ms(wall_delta(w0, Probe::blip_wall));
    const uint32_t kernel_ms = Ticker::millis() - k0;
    print(serial, "  a 500 ms event through a Stop matured after ", to_blip,
          " ms of wall (", kernel_ms, " ms of kernel tick); the resync put "
          "back ", TimedSite::last_advance(), " ticks", crlf);
    bench.verdict("THE EVENT MATURED THROUGH A STOP, on the wall",
                  Probe::blips == 1u && within(to_blip, 500u, 560u));
    bench.verdict("and NEVER EARLY - the lower bound is the kernel's own "
                  "promise",
                  to_blip >= 500u);
    bench.verdict("the sleep was real: the resync handed back a frozen span "
                  "of hundreds of ticks",
                  TimedSite::last_advance() > 350u &&
                      TimedSite::last_advance() < 520u);
    bench.verdict("and the round closed by the convention",
                  Probe::wakes >= 1u && TimedSite::armed() == SleepDepth::none);

    // NEVER EARLY, REPEATED - six shorter rounds, each judged on the
    // wall, because one round proves an arrangement and six prove a
    // rule.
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
        const uint32_t a = wall();
        Probe::deadline.arm(nominal);
        post<TimedManager>(SleepRequested{SleepDepth::deep,
                                          reply_to<Probe, SleepVote>()});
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
        if (within(ms, nominal, nominal + 20u)) {
            ++on_time;
        }
    }
    kernel_live = false;
    timed_round = false;
    print(serial, "  ", repeats, " rounds of ", nominal,
          " ms through a Stop: wall spans ", worst_lo, "..", worst_hi,
          " ms", crlf);
    bench.verdict("every one of six shorter rounds matured inside the band",
                  on_time == repeats);
    bench.verdict("and not one of them was early", worst_lo >= nominal);

    (void)wall_up();
}

// =============================================================================
// g - the entry preconditions, and ES0548 2.2.4
// =============================================================================
void tg_entry() {
    feed();
    timed_round = false;
    (void)wall_up();

    // A STOP THAT DOES NOT HAPPEN IS NOT AN ERROR ANYWHERE IN THE
    // SILICON. Table 31: with a wake-up flag standing, "the Stop mode
    // entry procedure is ignored and program execution continues" - and
    // 4.3.3 makes a WFI a no-op with any interrupt pending. So the only
    // honest way to judge a sleep is by TIME ELAPSED, which is what
    // every letter here does, and this is the demonstration.
    //
    // STAGING A PENDING INTERRUPT TAKES A MASK. Setting an enabled NVIC
    // line pending with interrupts on does not leave it pending - the
    // handler runs at once and clears it - so the pending bit is raised
    // INSIDE a critical section, where the core can see it and the
    // handler cannot run. On this core WFI still refuses to sleep on a
    // pending-but-masked interrupt, which is exactly the fact under
    // test.
    Nvic::clear_pending(Rtc::irq());
    Nvic::enable(Rtc::irq());
    (void)Rtc::set_wakeup(RtcWakeupClock::div16, 512, true);
    Nvic::clear_pending(Rtc::irq());
    console_drain();
    Ticker::pause();
    uint32_t fell_through = 0;
    {
        P::CriticalSection cs;
        Nvic::set_pending(Rtc::irq());
        const uint32_t t0 = wall();
        (void)Pwr::arm(PwrMode::stop1);
        __DSB();
        __WFI();
        fell_through = wall_delta(t0, wall());
    }
    (void)Site::resume_clock();
    Ticker::resume();
    (void)Pwr::arm(PwrMode::sleep);
    Rtc::clear_wakeup();
    Nvic::disable(Rtc::irq());
    Nvic::clear_pending(Rtc::irq());
    print(serial, "  a WFI with the wake already pending spent ",
          wall_us(fell_through), " us where 250000 was armed - the Stop did "
          "not happen at all", crlf);
    bench.verdict("a pending interrupt makes a Stop FALL THROUGH in "
                  "microseconds, silently and by design (4.3.3, table 31)",
                  wall_us(fell_through) < 20'000u);

    // ES0548 2.2.4, STAGED. "With HSIDIV[2:0] set to a value different
    // from 000, peripherals with clock request capability fail to wake
    // the device up from Stop modes." The RTC is NOT one of them - it
    // wakes through the internal wake-up line and EXTI 19, and asks for
    // no HSI16 - so the prediction is that a divided clock changes
    // nothing here, and the erratum's reach is the USARTs and the I2Cs.
    const bool quiet_at_zero = !Pwr::stop_hsidiv_hazard();

    // NOTHING MAY BE PRINTED WHILE THE CLOCK IS DIVIDED: the console's
    // divisor was computed for 64 MHz and a USART fed a quarter of that
    // sends a quarter of the baud rate. The ring is emptied first, every
    // reading is kept in a variable, and the whole leg reports itself
    // once the clock is back.
    console_drain();
    Rcc::sysclk_select(SysclkSource::hsisys);
    (void)Rcc::sysclk_wait(SysclkSource::hsisys);
    Rcc::hsi_div(2);   // HSISYS = 4 MHz
    const bool noisy_when_divided = Pwr::stop_hsidiv_hazard();
    Nvic::clear_pending(Rtc::irq());
    Nvic::enable(Rtc::irq());
    const bool armed = Rtc::set_wakeup(RtcWakeupClock::div16, 512, true);
    Nvic::clear_pending(Rtc::irq());
    Ticker::pause();
    const uint32_t t1 = wall();
    (void)Pwr::arm(PwrMode::stop1);
    __DSB();
    __WFI();
    const uint32_t divided = wall_delta(t1, wall());
    Ticker::resume();
    (void)Pwr::arm(PwrMode::sleep);
    Rtc::clear_wakeup();
    Nvic::disable(Rtc::irq());
    Rcc::hsi_div(0);
    (void)SysClock::init();
    (void)Serial::init(clock, 115200);

    print(serial, "  with HSIDIV = /4 (SYSCLK 4 MHz), a Stop woken by the "
                  "RTC lasted ", wall_ms(divided), " ms - 250 was asked for",
          crlf);
    bench.verdict("the hazard predicate is quiet with HSIDIV at zero and "
                  "says so as soon as the divider moves",
                  quiet_at_zero && noisy_when_divided);
    bench.verdict("ES0548 2.2.4 DOES NOT REACH AN RTC WAKE: the erratum is "
                  "about peripherals that REQUEST HSI16 while stopped, and "
                  "the RTC asks for nothing - it wakes through the internal "
                  "line and EXTI 19",
                  armed && within(wall_ms(divided), 230u, 320u));
}

// =============================================================================
// h - the surface this desk cannot stage, and what it can still say
// =============================================================================
void th_declared() {
    feed();
    // THE PVD IS NOT STAGEABLE HERE and saying so is the honest half of
    // covering the chapter: VDD on this board is the ST-LINK's 3.3 V
    // regulator, there is no way to move it from inside the chip, and
    // every threshold this detector has sits BELOW it. What can be
    // measured is that the detector agrees with that.
    Pwr::pvd_enable(false);
    bench.verdict("the PVD's thresholds are refused when the hysteresis is "
                  "the wrong way round (4.2.2)",
                  !Pwr::pvd_config({.rising = PvdRising::v2_1,
                                    .falling = PvdFalling::v2_9}) &&
                      Pwr::pvd_config(PvdConfig{}));
    Pwr::pvd_enable(true);
    (void)delay_us(clock, 200);
    const bool below = Pwr::pvd_below();
    print(serial, "  PVD at 2.9/2.8 V: VDD reads ", below ? "BELOW" : "above",
          " the threshold (this board runs at 3.3 V from the ST-LINK, so "
          "'above' is the only answer the desk can produce)", crlf);
    bench.verdict("the detector says VDD is above its highest fixed "
                  "threshold, which is the only reading this supply can "
                  "give - the crossing itself is NOT stageable here",
                  !below);
    Pwr::pvd_enable(false);
    bench.verdict("and its EXTI line is a CONFIGURABLE one, so a sense has "
                  "to be chosen before anything is pending (table 65)",
                  Exti::configurable(Pwr::pvd_exti_line));

    // THE WAKE-UP PINS NEED A WIRE. What is reachable with none is the
    // register discipline: enabling one and the erratum's own
    // workaround, which this driver applies so a caller cannot meet it.
    Pwr::clear_wakeup_flags();
    const bool armed = Pwr::wakeup_pin(1, true, false);
    const bool flag_clean = !Pwr::wakeup_flag(1);
    (void)Pwr::wakeup_pin(1, false);
    print(serial, "  WKUP1 armed and disarmed; its flag after the "
                  "configuration was ", flag_clean ? "clear" : "SET", crlf);
    bench.verdict("a wake-up pin arms, and ES0548 2.2.2's spurious flag "
                  "cannot reach a caller: wakeup_pin() clears WUFx as part "
                  "of the configuration",
                  armed && flag_clean);
    bench.verdict("the internal wake-up line is enabled out of reset, which "
                  "is why an RTC alarm out of Standby needs nothing set "
                  "here (PWR_CR3 resets to 0x8000)",
                  Pwr::internal_wakeup());

    // The regulator's own bits, read but not driven: Low-power run is a
    // whole-program decision (4.3.2 wants the system clock below 2 MHz
    // first), and this suite runs at 64.
    print(serial, "  regulator: REGLPF=", Pwr::on_low_power_regulator(),
          " REGLPS=", Pwr::low_power_regulator_ready(), " LPR=",
          Pwr::low_power_run(), " FLASH_RDY=", Pwr::flash_ready(), crlf);
    bench.verdict("the core is supplied from the MAIN regulator, as a "
                  "64 MHz program must be",
                  !Pwr::on_low_power_regulator() && !Pwr::low_power_run());
    bench.verdict("and the flash is awake", Pwr::flash_ready());
}

// =============================================================================
// i - LPTIM1 through a Stop, and its compare match as the wake
// =============================================================================

using L1 = Lptim<1>;

/// The 32 kHz root this board's wall runs on, which LPTIM1 takes too: its
/// rate is `rtcclk_hz`, and its name for the lines that say so.
LptimClock slow_clock() { return wall_on_lse ? LptimClock::lse : LptimClock::lsi; }
const char* slow_name() { return wall_on_lse ? "LSE" : "LSI"; }

/// HSI16 at most 1.85 % slow: DS13560 table 44's 15.88 MHz at 3.0 V and
/// 30 C with its -1 % over 0..85 C and -0.1 % over VDD, 15.705 MHz,
/// rounded outward. The lowest a rate of `nominal` made from it can be.
constexpr uint32_t hsi_low(uint32_t nominal) {
    return static_cast<uint32_t>((static_cast<uint64_t>(nominal) * (10'000u - 185u)) / 10'000u);
}

volatile uint32_t lptim_irqs = 0;
volatile uint32_t lptim_served0 = 0;
volatile uint32_t lptim_served1 = 0;
/// LPTIM_ISR read in the handler IMMEDIATELY AFTER the ICR store - the
/// witness of whether a flag clear crosses into the kernel clock domain
/// before the handler can return.
volatile uint32_t lptim_isr_after0 = 0;
volatile uint32_t lptim_wall = 0;
/// The LPTIM site's vector entries (letter j's stale-compare leg reads them).
volatile uint32_t site_isrs = 0;

/// LPTIM1 as a reset leaves it, its line closed, its bus clock off. The
/// NVIC line first: a later letter must not find the site's handler armed.
void quiet_lptim() {
    Nvic::disable(L1::irq());
    Nvic::clear_pending(L1::irq());
    (void)L1::wake_line(false);
    L1::init();
    L1::release();
}

/// Bring LPTIM1 up on `src` with `p`, running continuously at ARR =
/// 0xFFFF with no interrupt at all - the plain free-running counter
/// letter i takes through a Stop.
bool free_run(LptimClock src, LptimPrescaler p) {
    L1::init();
    L1::kernel_clock(src);
    if (!L1::configure({.prescaler = p})) {
        return false;
    }
    L1::enable();
    if (!L1::set_arr(0xFFFFu) || !L1::wait_arr_ok()) {
        return false;
    }
    (void)L1::clear_flags(LptimFlag::all);
    return L1::start_continuous();
}

/// The counter by the double read of 26.7.8, or by a single one where it
/// moves too fast for two reads to agree.
uint16_t counter_now() {
    const std::optional<uint16_t> v = L1::count();
    return v.value_or(L1::count_raw());
}

void ti_lptim_stop() {
    feed();
    quiet_lptim();
    (void)wall_up();
    lptim_round = false;
    timed_round = false;

    // Each kernel clock in turn: the counter runs free, the machine
    // takes a real 250 ms Stop 1 woken by the RTC, and the counts made
    // across it are weighed against the wall. THIS IS THE HALF OF THE
    // SUITE THAT CANNOT USE THE CPU AS ITS RULER - the core is stopped -
    // so a board whose RTC domain has no clock has neither the wake nor
    // the witness, and both Stop legs below say so and claim nothing.
    if (!wall_ready) {
        bench.skip("a Stop is left by the RTC's wake-up timer here and measured "
                   "on the RTC's own sub-second counter, and this board's RTC "
                   "domain has no clock this suite could open it with (the boot "
                   "line says which; RTCSEL is one-way and this suite never "
                   "resets the domain). Table 145's own claim - which kernel "
                   "clocks a Stop leaves running - is the one thing on this page "
                   "that needs a clock outside the VCORE domain to judge.");
    } else {
        struct Leg {
            const char* name;
            LptimClock code;
            LptimPrescaler presc;
            uint32_t nominal;   // counts per second
            bool expect_running;
        };
        // The LSI's rate as this die has it now: what its row is printed
        // against (zero where the meter saw no edge), never its bound.
        const uint32_t lsi_nominal = measure_lsi_hz();
        const Leg legs[] = {
            {"LSE", LptimClock::lse, LptimPrescaler::div1, 32'768, true},
            {"LSI", LptimClock::lsi, LptimPrescaler::div1, lsi_nominal, true},
            {"HSI16/128", LptimClock::hsi16, LptimPrescaler::div128, 125'000,
             false},
            {"PCLK/128", LptimClock::pclk, LptimPrescaler::div128, 500'000,
             false},
        };
        Rcc::lsi_enable(true);
        (void)Rcc::lsi_wait_ready();
        bool stop_ok = true;
        bool hsi_ran = false;
        for (const Leg& leg : legs) {
            feed();
            if (leg.code == LptimClock::lse && !wall_on_lse) {
                bench.skip("the LSE row of table 145 needs a crystal, and none "
                           "starts on this board. The LSI row below is the other "
                           "clock that table names as unaffected by a Stop, and it "
                           "is the one this board runs its wall on.");
                continue;
            }
            if (!free_run(leg.code, leg.presc)) {
                stop_ok = false;
                continue;
            }
            Nvic::clear_pending(Rtc::irq());
            Nvic::enable(Rtc::irq());
            (void)Rtc::set_wakeup(RtcWakeupClock::div16, 512, true);   // 250 ms
            Nvic::clear_pending(Rtc::irq());
            console_drain();
            Ticker::pause();
            // The double read (26.7.8) at both ends: on a 32 kHz root a
            // single read of a moving counter can be incoherent.
            const uint16_t c0 = counter_now();
            const uint32_t w0 = wall();
            (void)Pwr::arm(PwrMode::stop1);
            __DSB();
            __WFI();
            (void)Site::resume_clock();
            const uint16_t c1 = counter_now();
            const uint32_t span = wall_ms(wall_delta(w0, wall()));
            Ticker::resume();
            (void)Pwr::arm(PwrMode::sleep);
            Rtc::clear_wakeup();
            Nvic::disable(Rtc::irq());
            const uint32_t counts = static_cast<uint32_t>((c1 - c0) & 0xFFFFu);
            const uint32_t expected =
                span * leg.nominal / 1000u;
            const uint32_t got_hz = span == 0u ? 0u : counts * 1000u / span;
            // THE BANDS, DERIVED. The counter is read just before the first
            // wall reading and just before the last, each under a wall tick
            // from it, and the span is the wall's ticks truncated to whole
            // milliseconds: the counts cover more than span - 0.1 ms and
            // less than span + 1.1 ms, and quantize by one. A clock that
            // ran through the Stop at a rate in lo..hi counts
            //   span x lo - 5 <= counts <= (span + 1.1) x hi + 2   (lo, hi in kHz)
            // with lo = hi = 32.768 for the LSE on the LSE's own wall, and
            // table 46's 29.5..34 kHz for the LSI (its rate measured at boot
            // is printed, and not a bound: the LSI may move since). A clock
            // that stopped counts only the awake moments either side of
            // the Stop, which no table gives: it is judged as stopped when
            // it counts under a tenth of the least a running one would.
            const uint32_t run_lo_hz = leg.code == LptimClock::lse   ? 32'768u
                                       : leg.code == LptimClock::lsi ? 29'500u
                                       : leg.code == LptimClock::pclk
                                           ? hsi_low(500'000u)
                                           : hsi_low(125'000u);
            const uint32_t run_hi_hz = leg.code == LptimClock::lse ? 32'768u : 34'000u;
            const uint32_t least = span > 0u ? (span * run_lo_hz) / 1000u - 5u : 0u;
            const uint32_t most = static_cast<uint32_t>(
                ((static_cast<uint64_t>(span) * 10u + 11u) * run_hi_hz + 9999u) / 10000u + 1u);
            print(serial, "  ", leg.name, ": ", counts, " counts across a ",
                  span, " ms Stop 1 - ", got_hz, " counts a second against ",
                  leg.nominal, " running (expected ", expected, "; ",
                  leg.expect_running ? "the band " : "stopped under ",
                  leg.expect_running ? least : least / 10u);
            if (leg.expect_running) {
                print(serial, "..", most);
            }
            print(serial, ")", crlf);
            if (leg.expect_running) {
                stop_ok = stop_ok && span > 0u && within(counts, least, most);
            } else if (leg.code == LptimClock::pclk) {
                stop_ok = stop_ok && counts < least / 10u;
            } else {
                hsi_ran = counts >= least / 10u;
            }
        }
        bench.verdict("26.5's table 145 is exact: on the 32 kHz roots this "
                      "board has, the counter is UNAFFECTED by a Stop and "
                      "counts the whole of it, while on PCLK it stops dead "
                      "with the rest of the VCORE domain",
                      stop_ok);
        print(serial, "  HSI16 through a Stop 1: the counter ",
              hsi_ran ? "KEPT RUNNING" : "STOPPED", crlf);
        bench.verdict("AND HSI16 IS NOT A STOP CLOCK FOR A FREE-RUNNING "
                      "COUNTER: 5.3 lists the LPTIMs among the peripherals "
                      "that can REQUEST HSI16 in Stop, and a counter that "
                      "merely COUNTS makes no such request - it stops with "
                      "PCLK. Only LSE and LSI, which table 145 names, keep it "
                      "running; and ES0548 2.2.4 breaks clock requests on a "
                      "divided HSI anyway",
                      !hsi_ran);
    }

    // WHAT A COMPARE MATCH IS, measured before anything rests on it -
    // and it is not a one-shot. 26.7.1 says CMPM "is set by hardware to
    // inform application that LPTIM_CNT register value reached the
    // LPTIM_CMP register's value", which with a counter that reloads is
    // ONCE PER LAP, for ever. Both kernel clocks are run AWAKE, with no
    // Stop anywhere near them, and the count of handler entries is
    // weighed against the number of laps the window holds.
    struct MatchLeg {
        const char* name;
        LptimClock src;
        LptimPrescaler presc;
        uint32_t counter_hz;
        uint32_t window_ms;
    };
    const MatchLeg match_legs[] = {
        {slow_name(), slow_clock(), LptimPrescaler::div1, rtcclk_hz, 300},
        {"PCLK/128", LptimClock::pclk, LptimPrescaler::div128, 500'000, 100},
    };
    bool per_lap_ok = true;
    bool clear_lands = true;
    for (const MatchLeg& leg : match_legs) {
        feed();
        L1::init();
        L1::kernel_clock(leg.src);
        (void)L1::configure({.prescaler = leg.presc,
                             .interrupts = LptimFlag::cmpm});
        L1::enable();
        (void)L1::set_arr(999);
        (void)L1::wait_arr_ok();
        (void)L1::set_cmp(200);
        // Two to three kernel clocks land the store (about 100 us on the
        // 32 kHz root): 5 ms of budget, and the verdict needs it landed.
        const bool cmp_landed = brio::wait_until<Ruler>([] { return L1::cmp_ok(); }, 5'000);
        lptim_irqs = 0;
        lptim_served0 = 0;
        lptim_served1 = 0;
        lptim_isr_after0 = 0;
        Nvic::clear_pending(L1::irq());
        Nvic::enable(L1::irq());
        console_drain();
        (void)L1::start_continuous();
        brio::spin_us<Ruler>(leg.window_ms * 1000u);
        Nvic::disable(L1::irq());
        const uint32_t laps =
            leg.window_ms * leg.counter_hz / 1000u / 1000u;
        print(serial, "  awake on ", leg.name, ": in ", leg.window_ms,
              " ms the counter made about ", laps,
              " laps of ARR = 999 and the handler ran ", lptim_irqs,
              " time(s), each serving ", hex(lptim_served0),
              "; LPTIM_ISR read ", hex(lptim_isr_after0),
              " IMMEDIATELY AFTER the ICR store", crlf);
        per_lap_ok = per_lap_ok && cmp_landed && lptim_irqs + 1u >= laps &&
                     lptim_irqs <= laps + 1u &&
                     lptim_served0 == LptimFlag::cmpm;
        clear_lands = clear_lands && (lptim_isr_after0 & LptimFlag::cmpm) == 0u;
        L1::init();
    }
    bench.verdict("A COMPARE MATCH IS A PER-LAP EVENT AND NOT A ONE-SHOT: the "
                  "handler runs once for every time the counter passes CMP, on "
                  "both kernel clocks and to within one lap of the window's "
                  "own edges - which is why a compare left standing keeps "
                  "waking a device for ever",
                  per_lap_ok);
    bench.verdict("and the flag clear LANDS AT ONCE even on a 32 kHz kernel "
                  "clock: LPTIM_ISR already reads it gone in the instruction "
                  "after the ICR store, so a handler is entered once per event "
                  "and not once per event plus a spurious re-entry",
                  clear_lands);

    // THE COMPARE WAKE, through EXTI line 29, from both deep rungs. The
    // wall is the witness here too - the core is stopped, so nothing
    // inside it can time the wake - and a board without one skips.
    for (uint8_t leg = 0; leg < 2u && wall_ready; ++leg) {
        feed();
        const PwrMode mode = leg == 0u ? PwrMode::stop0 : PwrMode::stop1;
        const char* name = leg == 0u ? "Stop 0" : "Stop 1";
        L1::init();
        L1::kernel_clock(slow_clock());
        (void)L1::configure({.prescaler = LptimPrescaler::div32,
                             .interrupts = LptimFlag::cmpm});
        L1::enable();
        (void)L1::set_arr(0xFFFFu);
        (void)L1::wait_arr_ok();
        // THE COMPARE IS PLACED BEFORE THE COUNTER IS STARTED, and that
        // order is not tidiness: CMP comes out of reset at ZERO, so a
        // counter started first matches it on its very first tick and
        // spends the interrupt before the sleep. (It did, and the wake
        // measurement then reported a wall span of nearly a minute -
        // the stamp belonging to a match that happened before the
        // window opened.)
        // Half a second of the root: 512 counts at 32768/32, and the
        // same half second whatever an RC root measures, because the
        // prediction below is made with THIS BOARD'S rate.
        const uint16_t compare = static_cast<uint16_t>(rtcclk_hz / 64u);
        (void)L1::set_cmp(compare);
        // With CMPMIE armed only the handler may clear a flag (ES0548
        // 2.8.2), so the completion is waited for as a flag READ: two to
        // three counts of the /32 counter, about 3 ms at the slowest -
        // 20 ms of budget, and the first verdict below needs it landed.
        const bool wake_cmp_landed =
            brio::wait_until<Ruler>([] { return L1::cmp_ok(); }, 20'000);
        (void)L1::wake_line(true);
        lptim_irqs = 0;
        lptim_served0 = 0;
        lptim_served1 = 0;
        Nvic::clear_pending(L1::irq());
        Nvic::enable(L1::irq());
        console_drain();
        Ticker::pause();
        (void)L1::start_continuous();
        const uint16_t at_sleep = 0;
        const uint32_t w0 = wall();
        (void)Pwr::arm(mode);
        __DSB();
        __WFI();
        (void)Site::resume_clock();
        const uint32_t woke_at = lptim_wall;
        const uint32_t span = wall_us(wall_delta(w0, woke_at));
        Ticker::resume();
        (void)Pwr::arm(PwrMode::sleep);
        Nvic::disable(L1::irq());
        const uint32_t distance =
            static_cast<uint32_t>((compare - at_sleep) & 0xFFFFu);
        // The counter is the root divided by 32 - 1024 counts a second
        // on a crystal - and the wall runs on that same root, so this
        // prediction is exact whatever the root's absolute rate is.
        const uint32_t want_us = distance * 1'000'000UL / (rtcclk_hz / 32u);
        print(serial, "  ", name, ": the compare was ", distance,
              " counts ahead when the core stopped, and the match woke it "
              "after ", span, " us of wall against ", want_us,
              " predicted, with ", lptim_irqs, " interrupt(s) - the first "
              "served ", hex(lptim_served0), " and the second ",
              hex(lptim_served1), crlf);
        bench.verdict(name, " is left by an LPTIM compare match through EXTI "
                            "line 29 - a DIRECT line whose pending state is "
                            "the peripheral's own flag - and it lands where "
                            "the counter said it would",
                      wake_cmp_landed && lptim_irqs >= 1u &&
                          lptim_served0 == LptimFlag::cmpm &&
                          span + 8'000u >= want_us && span <= want_us + 8'000u);
        bench.verdict(name, ": and ONE match is one handler run - the "
                            "compare was placed before the counter started, "
                            "so no unrequested match at count zero spent the "
                            "interrupt before the sleep",
                      lptim_irqs == 1u && lptim_served1 == 0u);
        L1::init();
    }
    if (!wall_ready) {
        bench.skip("the compare wake from Stop 0 and Stop 1 is measured on the "
                   "RTC's sub-second counter, which is the only clock left "
                   "running while the core is stopped, and this board's RTC "
                   "domain has none this suite could open. Both rungs are "
                   "skipped together: what they claim is WHERE the wake lands, "
                   "and there is no instrument here to say.");
    }

    quiet_lptim();
}

// =============================================================================
// k - a USART as the wake
// =============================================================================

constexpr UartPins wake_pins{
    .tx = {'A', 9, PinFunction::af1},
    .rx = {'A', 10, PinFunction::af1},
};
constexpr PinSel pulse_pad{'B', 0, PinFunction::af5};   // LPTIM1_OUT

/// USART1 on a kernel clock a Stop leaves to it, woken by a start bit.
template <UsartClock source>
using WakePort = Uart<1, wake_pins, 32, 32, NoDmaEngine, NoDmaEngine,
                      UartOptions{.kernel_clock = source, .wake_from_stop = UsartWakeSource::start_bit}>;

/// What USART1's vector runs, and the wall at its first entry: the sleep's end.
void (*volatile wake_body)() = nullptr;
volatile uint32_t wake_entries = 0;
volatile uint32_t wake_wall = 0;

struct Woken {
    bool up = false;           ///< the port and the pulse were ready
    bool usart = false;        ///< USART1's vector ended the Stop, not the RTC's
    uint32_t ticks = 0;        ///< the Stop's length on the wall
    uint32_t wakes = 0;
    uint32_t received = 0;
    uint8_t byte = 0;
    uint32_t errors = 0;
};

/// How far ahead the pulse is placed and the RTC's wake behind it, in
/// periods of the crystal: half a second and a second and a half.
constexpr uint32_t pulse_ahead = 16'384;
constexpr uint32_t backstop_ahead = 49'152;

/// One Stop 0 with the port listening and a low pulse `width` crystal periods
/// long on its way to it. `hsidiv` divides HSISYS first (ES0548 2.2.4).
template <UsartClock source>
Woken sleep_for_a_character(uint32_t baud, uint16_t width, uint8_t hsidiv) {
    using Port = WakePort<source>;
    Woken w{};
    feed();
    // The timer first, its output resting high: high until CNT passes CMP, low
    // to the ARR match, once (26.4.10).
    L1::init();
    L1::kernel_clock(LptimClock::lse);
    const bool timer = lptim_v1b_bring_up<L1>({.output_inverted = true}, static_cast<uint16_t>(pulse_ahead + width),
                                              static_cast<uint16_t>(pulse_ahead));
    LptimPad<pulse_pad>::claim();
    wake_body = [] { (void)Port::isr(); };
    w.up = timer && Port::init(clock, baud);
    // 33.5.21 wants the receiver acknowledged (REACK) and no transfer under way
    // before the Stop. The transmitter's preamble is a frame: twenty bits.
    w.up = w.up && brio::wait_until<Ruler>([] { return Usart<1>::flag(UsartFlag::reack) && Port::tx_idle(); },
                                          20'000'000u / baud + 1000u);
    uint8_t b = 0;
    while (Port::read_byte(b)) {
    }
    Port::clear_errors();
    const uint8_t before = static_cast<uint8_t>(Port::wakes());
    timed_round = false;
    Nvic::clear_pending(Rtc::irq());
    Nvic::enable(Rtc::irq());
    w.up = w.up && Rtc::set_wakeup(RtcWakeupClock::div16, backstop_ahead / 16u, true);
    Nvic::clear_pending(Rtc::irq());
    console_drain();
    if (hsidiv != 0u) {
        Rcc::sysclk_select(SysclkSource::hsisys);
        (void)Rcc::sysclk_wait(SysclkSource::hsisys);
        Rcc::hsi_div(hsidiv);
    }
    if (w.up) {
        Ticker::pause();
        wake_entries = 0;
        const uint32_t rtc_before = rtc_wakes;
        const uint32_t from = wall();
        (void)L1::start_single();
        (void)Pwr::arm(PwrMode::stop0);
        __DSB();
        __WFI();
        const uint32_t by_rtc = rtc_wakes - rtc_before;
        const uint32_t back = wall();
        w.usart = wake_entries != 0u && by_rtc == 0u;
        w.ticks = wall_delta(from, w.usart ? wake_wall : back);
        (void)Pwr::arm(PwrMode::sleep);
    }
    if (hsidiv != 0u) {
        Rcc::hsi_div(0);
        (void)SysClock::init();
    } else {
        (void)Site::resume_clock();
    }
    if (w.up) {
        Ticker::resume();
        // The rest of the character, and the time-out that ends its burst (ten
        // bits more), twice over.
        (void)brio::wait_until<Ruler>([] { return Port::rx_pending() != 0u; }, 40'000'000u / baud + 1000u);
    }
    Rtc::clear_wakeup();
    Nvic::disable(Rtc::irq());
    w.wakes = static_cast<uint8_t>(Port::wakes() - before);
    w.received = Port::rx_pending();
    (void)Port::read_byte(w.byte);
    w.errors = Port::frame_errors() + Port::noise_errors() + Port::hw_overruns();
    Port::release();
    wake_body = nullptr;
    LptimPad<pulse_pad>::release();
    quiet_lptim();
    return w;
}

void show(const char* name, const Woken& w) {
    print(serial, "  ", name, ": the Stop lasted ", w.ticks, " periods of the crystal, ended by ",
          w.usart ? "USART1" : "the RTC", "; wakes ", w.wakes, ", ", w.received, " byte(s), the first ", hex(w.byte),
          ", errors ", w.errors, crlf);
}

/// Whether a Stop ended with the character: at the pulse and not at the
/// backstop, the wake counted once, the character whole.
///
/// The pulse falls pulse_ahead periods after the start, and up to 4 more for
/// the start to cross into the crystal's domain and the comparison to reach the
/// pad; the wall is read a few microseconds before the start, to a period, and
/// at the wake to another. WUF is the start bit's: it rises by the time the bit
/// is confirmed, 10/16 of `bit` (33.5.6). A character's end would be nine bits
/// and a half after the fall. The oscillator, the regulator and the vector's
/// entry take some tens of microseconds, 4 periods at most.
bool ended_by_the_character(const Woken& w, uint32_t bit) {
    return w.up && w.usart && w.ticks + 2u >= pulse_ahead && w.ticks <= pulse_ahead + 10u + bit && w.wakes == 1u &&
           w.received == 1u && w.byte == 0xF0u && w.errors == 0u;
}

void tk_usart_wake() {
    (void)wall_up();
    if (!wall_ready || !wall_on_lse) {
        bench.skip("the pulse and the wall both run on the crystal, and none starts on this board");
        return;
    }
    // The jumper: PA10 follows PB0 against its own pull, both ways.
    using From = Pin<'B', 0>;
    using To = Pin<'A', 10>;
    To::input(PinPull::up);
    From::output(false);
    brio::spin_us<Ruler>(20);
    const bool low = !To::read();
    To::input(PinPull::down);
    From::output(true);
    brio::spin_us<Ruler>(20);
    const bool high = To::read();
    From::release();
    To::release();
    if (!low || !high) {
        bench.skip("PB0 does not reach PA10: the letter wants that jumper");
        return;
    }
    // THE CHARACTER IS A PULSE: a start bit and four zeros low, then ones to
    // the stop bit, 0xF0 least significant bit first. On the LSE at 2048 baud a
    // bit is 16 periods of the crystal and the pulse 80 of them.
    const Woken slow = sleep_for_a_character<UsartClock::lse>(2048, 80, 0);
    show("LSE, 2048 baud", slow);
    bench.verdict("a start bit ends the Stop, on the LSE, and its character is received whole",
                  ended_by_the_character(slow, 16));
    // At 9600 baud a bit is 3.41 periods: 17 of them are five bits less 0.4 %,
    // and a period either way still leaves the fifth and the sixth bit's
    // samples, 4.5 and 5.5 bits in (15.4 and 18.8), on their own sides.
    const Woken quick = sleep_for_a_character<UsartClock::hsi16>(9600, 17, 0);
    show("HSI16, 9600 baud", quick);
    bench.verdict("and on HSI16, which the block asks for in the Stop", ended_by_the_character(quick, 4));
    // ES0548 2.2.4: with HSIDIV not zero a block that has to ask for HSI16 does
    // not wake the part. An erratum is printed and not judged.
    const Woken divided = sleep_for_a_character<UsartClock::hsi16>(9600, 17, 2);
    show("HSI16 with HSISYS divided by 4 (ES0548 2.2.4: no wake)", divided);
}

// =============================================================================
// j - the LPTIM site
// =============================================================================

/// The WALL span a deadline of `ms` kernel milliseconds is expected to
/// take. The site places its alarm with the STATED rate and the wall
/// reads on the root's REAL one, so a statement above the truth - the
/// contract's own direction - makes every nap proportionally long in the
/// world while staying right in kernel ticks. On a crystal the two rates
/// are the same number and this is the identity, which is why letter j's
/// bands below are literally the ones written there.
uint32_t site_span_ms(uint32_t ms) {
    return static_cast<uint32_t>((static_cast<uint64_t>(ms) * LptimSite::rate_hz) /
                                 rtcclk_hz);
}

/// Wait for the very next SysTick edge, and THIS IS A METROLOGY VERB,
/// not tidiness. A TimeEvent armed for N ticks matures at the (now + N)
/// tick EDGE, and the arming happens at an unknown phase inside the
/// current tick - so without this the deadline is anywhere from N - 1 to
/// N milliseconds of real time away and a wall reading of N - 1 would be
/// perfectly honest. Synchronizing first puts the phase at a few
/// microseconds, which is what lets "never early" be judged against the
/// nominal instead of against the nominal minus a tick.
void sync_to_tick() {
    const uint32_t t = Ticker::ticks();
    // A wait on the tick itself, which the ruler is built on: its bound
    // stays a loop count (two million turns, a fraction of a second).
    uint32_t guard = 2'000'000u;
    while (Ticker::ticks() == t && guard-- != 0u) {
    }
}

/// THE COMPARE A DISARM LEAVES BEHIND (stm32g0/sleep.hpp, the LPTIM
/// site's consequence 1): a round places its compare and is disarmed
/// before it matches - what the manager's first event after a foreign
/// wake does - and the next round arms a Stop with NOTHING waiting. The
/// compare cannot be cleared, so the counter still meets it; the vector
/// must serve that match as a lap and leave the Stop armed, where a site
/// that took it for the round's alarm would consume the round's baseline
/// and put the machine back on Sleep. Staged AWAKE: the Stop armed and
/// never entered, the tick the deep arm paused resumed by the letter so
/// that the HCLK ruler runs - which changes nothing the vector decides.
constexpr uint32_t stale_deadline_ms = 200;
/// The wait past the old compare: 200 ms of deadline in whole counts plus
/// the one the site adds (consequence 4), the 2 to 3 counts a compare
/// lands late on this block, one more for the vector - under 206 ms at
/// the default 1024 Hz - with the HSI-rooted HCLK's 1 % and a margin of
/// more than a third: 300 ms on the ruler.
constexpr uint32_t stale_wait_us = 300'000;

void tj_stale_compare() {
    Probe::deadline.arm(stale_deadline_ms);
    const bool first = LptimSite::arm(SleepDepth::deep) && LptimSite::alarm_armed();
    const uint32_t placed = LptimSite::last_counts();
    LptimSite::disarm();
    Probe::deadline.disarm();
    const bool second = LptimSite::arm(SleepDepth::deep) && !LptimSite::alarm_armed();
    P::Timebase::resume();   // the HCLK ruler again; the site's mode stays as armed
    const uint32_t isrs0 = site_isrs;
    brio::spin_us<Ruler>(stale_wait_us);
    const uint32_t isrs = site_isrs - isrs0;
    const SleepDepth still = LptimSite::armed();
    LptimSite::disarm();
    print(serial, "  the compare a disarm leaves behind: ", placed, " counts placed and disarmed, a Stop "
          "armed with nothing waiting; ", stale_wait_us / 1000u, " ms later the vector had run ", isrs,
          " time(s) and the site was armed at depth ", static_cast<uint32_t>(still), crlf);
    bench.verdict("the round placed its compare and the next one, with no deadline, placed none",
                  first && placed != 0u && second);
    bench.verdict("THE COMPARE A DISARM LEAVES BEHIND IS SERVED AS A LAP: the counter met it inside the "
                  "window (the vector ran) and the Stop armed after it is still a Stop, where a site "
                  "that took it for the round's alarm would have put it back to a Sleep",
                  isrs >= 1u && still == SleepDepth::deep);
}

void tj_lptim_site() {
    feed();
    quiet_lptim();
    // THE SITE NEEDS NO RTC - that is its whole point - BUT THIS LETTER
    // DOES: every claim below is about where a deadline lands in the
    // world, and while the core is stopped the RTC is the only clock
    // left to say. A board whose domain holds no clock this suite can
    // open therefore skips the letter whole rather than judging a site
    // it cannot watch.
    if (!wall_ready) {
        bench.skip("the third site places its alarm on the LPTIM and needs "
                   "nothing else, but every verdict here is a WALL reading taken "
                   "across a Stop - and this board's RTC domain has no clock this "
                   "suite could open it with (the boot line says which; RTCSEL is "
                   "one-way and this suite never resets the domain). The site's "
                   "arithmetic is the same on any part; what is missing is the "
                   "witness.");
        return;
    }
    (void)wall_up();
    lptim_round = true;

    const bool up = LptimSite::init();
    print(serial, "  the LPTIM site ", up ? "initialized" : "REFUSED",
          " on LPTIM", static_cast<uint32_t>(lptim_cfg.instance),
          ": stated rate ", LptimSite::rate_hz, " Hz, counter ", LptimSite::counter_hz,
          " Hz, one lap is ", LptimSite::span_ticks, " kernel ticks", crlf);
    bench.verdict("the third site comes up on the root this board runs its "
                  "wall on, with the RTC untouched", up);
    if (!up) {
        lptim_round = false;
        return;
    }

    // THE SITE'S OWN CONTRACT, in the open: it converts with a STATED
    // rate, and every promise it makes - late, never early - holds only
    // while that statement is at or above the true rate. On a crystal
    // the two are the same number by construction; on an RC root the
    // statement is a compile-time number and the rate is what this boot
    // MEASURED, so the two are printed side by side and the wall bands
    // below are scaled by the ratio. A die found running FASTER than the
    // number stated for it would show up here first and in the "not one
    // was early" verdict second.
    print(serial, "  the site states ", LptimSite::rate_hz, " Hz against the ",
          rtcclk_hz, wall_on_lse ? " Hz of the crystal" : " Hz measured on LSI",
          LptimSite::rate_hz >= rtcclk_hz
              ? " - at or above it, which is the direction the contract wants; "
                "a nap is that much long on the wall and exact in ticks"
              : " - BELOW IT, which is the one direction that can mature an "
                "event early",
          crlf);

    // The alarm's arithmetic, checked before any sleep.
    LptimKernel::init_all();
    Probe::clear();
    Probe::deadline.arm(500u);
    const bool armed = LptimSite::arm(SleepDepth::deep);
    const uint32_t counts = LptimSite::last_counts();
    LptimSite::disarm();
    Probe::deadline.disarm();
    const uint32_t want =
        (500u * LptimSite::counter_hz + P::ticks_per_second - 1u) / P::ticks_per_second +
        1u;
    print(serial, "  a 500 ms deadline placed the compare ", counts,
          " counts ahead; the arithmetic says ", want,
          " (ceil, plus the one count that pays for the phase of the "
          "reading it is measured from)", crlf);
    bench.verdict("the alarm lands where the stated arithmetic puts it",
                  armed && counts == want);

    // NOTHING MAY BE PRINTED BETWEEN arm() AND disarm(): arm() pauses
    // the kernel's tick for a deep rung, so the frozen span the resync
    // hands back is the WHOLE armed window, and a verdict line is four
    // milliseconds of console.
    const bool no_deadline = LptimSite::arm(SleepDepth::deep);
    const bool no_alarm = !LptimSite::alarm_armed();
    LptimSite::disarm();
    const uint32_t napless = LptimSite::last_advance();
    bench.verdict("a deadline-less round places no alarm at all", no_deadline && no_alarm);
    bench.verdict("and a round that never slept advances at most a tick",
                  napless <= 1u);

    tj_stale_compare();

    // THE ROUND TRIP.
    LptimKernel::init_all();
    Probe::clear();
    console_drain();
    sync_to_tick();
    const uint32_t w0 = wall();
    const uint32_t k0 = Ticker::millis();
    Probe::deadline.arm(500u);
    post<LptimManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    pump_until_blip<LptimKernel>(3000u);
    const uint32_t to_blip = wall_ms(wall_delta(w0, Probe::blip_wall));
    const uint32_t kernel_ms = Ticker::millis() - k0;
    // THE BAND, DERIVED. Never early is the kernel's promise. Late: the
    // alarm counts ceil(ms x 1024 / 1000) + 1 of the site's 1024 Hz
    // counter from a reading taken somewhere inside a count, so it fires
    // under one count (0.98 ms) after the deadline, on the stated rate
    // (site_span_ms() scales it to the wall's). The wake is under 11.2 us
    // (DS13560 table 37, Stop 1 to Run from flash) and the PLL's relock
    // under 40 us (table 47's tLOCK); the dispatch after the resync may
    // wait one kernel tick in idle_if_empty() (1 ms); the wall's two
    // readings are each a 30.5 us tick, and wall_ms() truncates. Each term
    // rounded up to a whole millisecond: site_span_ms(ms) + 3.
    print(serial, "  a 500 ms event through a Stop matured after ", to_blip,
          " ms of wall (", kernel_ms, " ms of kernel tick; the band 500..",
          site_span_ms(500u) + 3u, "); the resync put back ", LptimSite::last_advance(), " ticks",
          crlf);
    bench.verdict("THE EVENT MATURED THROUGH A STOP, on the wall, with the "
                  "LPTIM as both the alarm and the witness",
                  Probe::blips == 1u &&
                      within(to_blip, 500u, site_span_ms(500u) + 3u));
    bench.verdict("and NEVER EARLY - the lower bound is the kernel's own "
                  "promise", to_blip >= 500u);
    // THE ADVANCE, DERIVED from the site's own arithmetic (sleep.hpp's
    // place_alarm() and resync()), in kernel ticks and so free of any
    // clock's error. The deadline is 500 ticks from k0 and the site arms
    // e ticks later, e at most 1 (three dispatches with no wait between
    // the time event's arm and the site's, microseconds after a tick
    // edge), so the alarm is placed for n = 500 - e ticks: c =
    // ceil(1.024 n) + 1 counts. It fires with the counter c counts past
    // the reading place_alarm() took, which follows arm()'s own baseline
    // reading by 0 or 1 count; the ISR reads the counter in the matching
    // count or the next (its wake and relock, about 50 us, are far
    // under a 977 us count). So elapsed is c .. c + 2, resync() converts
    // elapsed - 1 counts rounding down - n .. n + 1 ticks for n = 499 or
    // 500 - and subtracts what SysTick counted between arm() and the
    // pause, 0 or 1: 498..501.
    bench.verdict("the sleep was real: the resync handed back the frozen span the "
                  "site's arithmetic gives a 500 ms deadline, 498..501 ticks (derived)",
                  LptimSite::last_advance() >= 498u && LptimSite::last_advance() <= 501u);
    bench.verdict("and the round closed by the convention",
                  Probe::wakes >= 1u && LptimSite::armed() == SleepDepth::none);

    // NEVER EARLY, REPEATED.
    constexpr uint16_t repeats = 6;
    constexpr uint32_t nominal = 150;
    uint16_t on_time = 0;
    uint32_t worst_lo = 0xFFFFFFFFu;
    uint32_t worst_hi = 0;
    for (uint16_t i = 0; i < repeats; ++i) {
        feed();
        LptimKernel::init_all();
        Probe::clear();
        console_drain();
        sync_to_tick();
        const uint32_t a = wall();
        Probe::deadline.arm(nominal);
        post<LptimManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
        pump_until_blip<LptimKernel>(1000u);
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
        // The band of the 500 ms round, derived there.
        if (within(ms, nominal, site_span_ms(nominal) + 3u)) {
            ++on_time;
        }
    }
    print(serial, "  ", repeats, " rounds of ", nominal,
          " ms through a Stop: wall spans ", worst_lo, "..", worst_hi, " ms (the band ",
          nominal, "..", site_span_ms(nominal) + 3u, ")", crlf);
    bench.verdict("every one of six shorter rounds matured inside the band",
                  on_time == repeats);
    bench.verdict("and not one of them was early", worst_lo >= nominal);

    // THE POINT OF THIS SITE: the RTC is the APPLICATION'S. The calendar
    // is put on the chapter's own low-power split (30.3.4's PREDIV_A
    // 127) and an alarm of the application's own is armed - and the site
    // still meets its deadline through a Stop.
    feed();
    const bool split_moved = wall_split(lowpower_prescalers);
    const bool alarm_mine = Rtc::set_alarm(RtcAlarmId::a, RtcAlarm{}, false);
    LptimKernel::init_all();
    Probe::clear();
    console_drain();
    sync_to_tick();
    const uint32_t lw0 = wall();
    Probe::deadline.arm(300u);
    post<LptimManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    pump_until_blip<LptimKernel>(3000u);
    const uint32_t low_span = wall_ms(wall_delta(lw0, Probe::blip_wall));
    const uint32_t low_wall_hz = wall_hz();
    const uint32_t low_advance = LptimSite::last_advance();
    const bool alarm_survived = Rtc::alarm_enabled(RtcAlarmId::a);
    const RtcPrescalers left = Rtc::prescalers();
    Rtc::clear_alarm(RtcAlarmId::a);
    // THE JUDGE IS COARSE HERE AND THE VERDICT SAYS SO: at PREDIV_A 127
    // one sub-second tick is 1/256 s, so this wall reads in steps of
    // about 4 ms and a maturity exactly on the deadline can print as
    // 296. The lower bound is therefore the nominal LESS ONE QUANTUM,
    // and it is the instrument that is being allowed for, not the site -
    // the fine-split rounds above are where "never early" is judged. The
    // upper bound is the fine rounds' (site_span_ms() + 3) plus the same
    // quantum, which the two readings can add.
    const uint32_t quantum_ms = (1000u + low_wall_hz - 1u) / low_wall_hz;
    print(serial, "  with the RTC at the chapter's own split (PREDIV_A ",
          left.async, " / PREDIV_S ", left.sync,
          ") and ALARM A armed for the application, a 300 ms deadline matured "
          "after ", low_span, " ms of wall; the resync put back ", low_advance,
          " ticks - and this wall's own quantum is ", quantum_ms, " ms", crlf);
    bench.verdict("THE SITE DOES NOT NEED THE RTC: the same deadline is met "
                  "with the calendar at 30.3.4's low-power split - a "
                  "resolution the RTC-backed site refuses at compile time - "
                  "and with an application alarm standing untouched",
                  split_moved && alarm_mine && Probe::blips == 1u &&
                      low_span + quantum_ms >= 300u &&
                      low_span <= site_span_ms(300u) + 3u + quantum_ms && alarm_survived &&
                      left.async == 127u && left.sync == 255u);

    (void)wall_up();
    lptim_round = false;
    quiet_lptim();
}

// =============================================================================
// s / u - Standby and Shutdown (outside z: they come back through reset)
// =============================================================================
//
// THE RESUME CANNOT USE .noinit. Standby powers the VCORE domain off and
// SRAM with it (unless RRS is set, and Shutdown loses it either way), so
// the token has to live where the RTC does: a TAMP backup register,
// which is the only storage on this chip that survives both.

constexpr uint32_t token_magic = 0x51EE0000u;
constexpr uint8_t token_reg = 4;      ///< BKP4R: leg + tally
constexpr uint8_t token_reg2 = 3;     ///< BKP3R: the wall stamp at entry

/// Whether this boot is the wake of a deep leg - the reset cause the leg
/// asked for, which no programmer's reset raises: PWR_SR1.SBF standing
/// with no reset flag in RCC_CSR, or PWRRSTF (the two dies of the family
/// leave one or the other: the verdicts below). A programmer's reset
/// raises SFTRSTF or PINRSTF alone, so a token found after one - a deep
/// leg whose wake never came, then a reflash - is dropped, not resumed.
bool deep_wake() {
    const uint32_t named = boot_flags & ResetFlag::all;
    return ((boot_sr1 & PWR_SR1_SBF) != 0u && named == 0u) ||
           (named & ResetFlag::power) != 0u;
}


void deep_leg(PwrMode mode, const char* name, uint8_t leg_id) {
    feed();
    timed_round = false;
    lptim_round = false;
    const uint32_t token = Tamp::backup(token_reg);
    if ((token & 0xFFFF0000u) == token_magic &&
        static_cast<uint8_t>(token >> 8) == leg_id) {
        // SECOND HALF: this is the boot that followed the sleep.
        (void)Tamp::backup(token_reg, 0);
        bench.resume_letter(leg_id == 1u ? 's' : 'u', static_cast<uint16_t>(token & 0xFFu), 0);
        print(serial, "  came back from ", name, "; RCC_CSR flags=",
              hex(boot_flags), " PWR_SR1 at boot=", hex(boot_sr1), crlf);
        // 4.3.8: "program execution restarts in the same way as after a
        // reset". So the evidence is not a return address - it is the
        // flags, and the calendar that never stopped.
        const bool sbf = (boot_sr1 & PWR_SR1_SBF) != 0u;
        // A description and not a verdict: this half runs only because
        // the boot found the token, so it cannot come out otherwise.
        print(serial, "  the machine came back THROUGH THE RESET VECTOR - which "
                      "is exactly why no rung of the ladder maps here", crlf);
        // WHAT THE TWO MODES LOOK LIKE FROM THE OTHER SIDE, and the
        // answer is the same for both - which is not what chapter 4
        // invites a reader to expect.
        //
        // 4.4.5 makes PWR_SR1.SBF "set by hardware when the device
        // enters Standby mode", and 4.3.9 says a POWER-ON RESET occurs
        // on leaving Shutdown with "all registers ... reset". Measured
        // on this silicon: SBF STANDS AFTER BOTH, and RCC_CSR carries
        // NO RESET FLAG AT ALL after either - not PWRRSTF, not even the
        // catch-all PINRSTF that every ordinary reset of this board
        // raises. So neither register tells the two apart, and a
        // program that has to know must leave itself a note (this
        // letter's own backup register is that note).
        const uint32_t named = boot_flags & ResetFlag::all;
        print(serial, "  the evidence this boot was left: PWR_SR1.SBF ",
              sbf ? "STANDS" : "clear", ", RCC_CSR reset flags ", hex(named),
              " (power=", (named & ResetFlag::power) != 0u,
              " pin=", (named & ResetFlag::pin) != 0u, ")", crlf);
        // That the boot can tell a deep-mode wake from a plain reset -
        // SBF, which 4.4.5 promises, or the reset RCC_CSR names - is no
        // verdict here: this half runs only on that evidence (deep_wake()),
        // so the check could not fail. The judge's rule on a leg no boot
        // resumed - the run fails - is that check.
        // AND THE TWO DIES OF THIS FAMILY LEAVE DIFFERENT EVIDENCE, which
        // is why this is an EXCLUSIVE OR and not two claims. One leaves
        // SBF standing with RCC_CSR empty - so a deep wake is invisible
        // to the reset chapter's own register; the other performs
        // 4.3.9's power-on reset literally, raising PWRRSTF (with the
        // catch-all PINRSTF beside it) and clearing SBF with everything
        // else. Neither register alone tells Standby from Shutdown on
        // either of them, which is why a program that has to know leaves
        // itself a note - this letter's own backup register is that note.
        bench.verdict("and the two are ALTERNATIVES and not a pair: exactly "
                      "one of them appears, so a boot that reads only SBF is "
                      "reading the wrong register on half this family",
                      sbf != (named != 0u));
        const uint32_t stamp = Tamp::backup(token_reg2);
        const uint32_t now = wall();
        const uint32_t slept = wall_delta(stamp, now);
        print(serial, "  the RTC never stopped: ", wall_ms(slept),
              " ms of wall between the sleep and this line", crlf);
        bench.verdict("THE RTC DOMAIN OUTLIVED THE SLEEP - the calendar "
                      "kept counting with the VCORE domain powered off",
                      Rtc::calendar_set() && RtcDomain::enabled() &&
                          within(wall_ms(slept), 200u, 4000u));
        // Likewise a description: the token this half was entered by IS
        // the backup register that carried the resume across.
        print(serial, "  the backup registers carried the resume across, which "
                      "is what a program without SRAM has to lean on", crlf);
        Pwr::clear_wakeup_flags();
        bench.end_letter();
        return;
    }

    // FIRST HALF.
    if (!wall_up()) {
        bench.verdict("the wall clock is up", false);
        return;
    }
    // AND THE ONE ENTRY THAT MUST NOT BE MADE. Shutdown powers the LSI
    // down - DS12992 3.7.4 and DS13560 3.7.4 name it in the same breath
    // as the PLL, HSI16 and HSE, where the Standby paragraph beside it
    // does not - so "the RTC can remain active" in Shutdown means an RTC
    // ON THE CRYSTAL. A board without one has no clock left to end the
    // sleep with: measured here, a wake-up timer armed for one ck_spre
    // period did not return in four minutes, and only NRST brought the
    // board back. The leg is skipped rather than entered, because
    // entering it is a board that answers nothing until a hand or a
    // flasher resets it.
    if (mode == PwrMode::shutdown && !wall_on_lse) {
        bench.skip("Shutdown powers the LSI down (DS12992 3.7.4 - the Standby "
                   "paragraph beside it does not), so an RTC running on LSI has "
                   "no clock to wake with and this board has no crystal. The "
                   "wake sources left are NRST, a WKUP pin and a TAMP event, "
                   "none of which this suite can raise on itself. Letter s - "
                   "Standby, where the LSI DOES survive - is the rung this "
                   "board can still measure.");
        return;
    }
    // NO ENTRY WITHOUT THE WAKE: a deep mode with no wake-up timer behind
    // it comes back only through NRST, and the reboot would lose this
    // verdict's fail from the tally the token carries.
    const bool wake_set = Rtc::set_wakeup(RtcWakeupClock::ck_spre, 1, true);
    bench.verdict("the RTC wake-up timer is set for the return trip", wake_set);
    if (!wake_set) {
        return;
    }
    Nvic::enable(Rtc::irq());
    (void)Tamp::backup(token_reg2, wall());
    (void)Tamp::backup(token_reg,
                       token_magic | (static_cast<uint32_t>(leg_id) << 8) |
                           (bench.passed() & 0xFFu));
    print(serial, "  entering ", name,
          " now; the RTC wakes it, and the board reboots into the second "
          "half", crlf);
    bench.deliberate_leg("a deep sleep whose wake is a boot");
    console_drain();
    // The chapter's own preconditions (tables 33 and 34): the wake-up
    // flags clear, and the RTC flag that will do the waking clear too.
    Rtc::clear_flags(RtcFlag::wakeup);
    Pwr::enter(mode);
    // Falling through means the entry conditions were not met - which is
    // silent in the silicon and must not be silent here.
    print(serial, "  the entry did NOT happen (a flag was standing)", crlf);
    bench.verdict("the machine entered the mode", false);
    (void)Tamp::backup(token_reg, 0);
}

void ts_standby() { deep_leg(PwrMode::standby, "Standby", 1); }
void tu_shutdown() { deep_leg(PwrMode::shutdown, "Shutdown", 2); }

// ---------------------------------------------------------------------------
// The menu
// ---------------------------------------------------------------------------

void banner() {
    print(serial, crlf,
          "test_stm32_sleep - PWR and the three sleep sites (no wires, but letter k's)",
          crlf);
    bench.menu();
    print(serial, "  z  run them all", crlf);
}

}   // namespace

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Serial::isr(); }
extern "C" void USART1_IRQHandler() {
    if (wake_entries == 0u) {
        wake_wall = wall();
    }
    wake_entries = wake_entries + 1u;
    if (wake_body != nullptr) {
        wake_body();
    }
}
extern "C" void RTC_TAMP_IRQHandler() {
    rtc_wakes = rtc_wakes + 1u;
    if (timed_round) {
        // The four-act body: restore the clock, acknowledge, resync,
        // and hand the machine back to a ticking sleep.
        TimedSite::isr();
    } else {
        (void)brio::Rtc::isr();
        if (kernel_live) {
            brio::post<Probe>(Woke{});
        }
    }
}

/// LPTIM1's vector, shared with TIM6 and the DAC where the part has them
/// (table 61); neither runs here.
extern "C" void BRIO_STM32G0_LPTIM1_HANDLER() {
    if (lptim_round) {
        LptimSite::isr();
        site_isrs = site_isrs + 1u;
        return;
    }
    const uint32_t n = lptim_irqs;
    if (n == 0u) {
        lptim_wall = wall();
    }
    const uint32_t served = brio::Lptim<1>::isr();
    if (n == 0u) {
        lptim_served0 = served;
        lptim_isr_after0 = brio::Lptim<1>::status();
    } else if (n == 1u) {
        lptim_served1 = served;
    }
    lptim_irqs = n + 1u;
}

int main() {
    const bool clock_ok = SysClock::init();
    boot_flags = brio::Reset::take_flags();
    brio::Pwr::bus_clock(true);
    boot_sr1 = brio::Pwr::sr1();
    brio::Pwr::rtc_domain_unlock(true);
    brio::RtcDomain::apb_clock(true);

    // THE RTC DOMAIN, ONCE, BEFORE ANY LETTER. RTCSEL is one-way, so
    // what the domain ALREADY holds decides: a domain running on a root
    // this suite can use is KEPT - the two deep letters' token lives in
    // a backup register and a BDRST would wipe it every boot - and only
    // a domain holding nothing usable is wiped. A fresh domain takes the
    // crystal if it starts and LSI if it does not, which is what a board
    // with no X2 has.
    const brio::RtcClockSource had = brio::RtcDomain::selected();
    if (had == brio::RtcClockSource::lse) {
        lse_ok = true;
        wall_on_lse = true;
    } else if (had == brio::RtcClockSource::lsi) {
        lse_ok = false;
        wall_on_lse = false;
    } else {
        brio::RtcDomain::reset();
        brio::RtcDomain::lse_enable(true);
        lse_ok = brio::RtcDomain::lse_wait_ready(4'000'000UL);
        wall_on_lse = lse_ok;
        if (!lse_ok) {
            brio::RtcDomain::lse_enable(false);
        }
    }
    if (wall_on_lse) {
        (void)brio::RtcDomain::open(brio::RtcClockSource::lse);
    } else {
        (void)brio::RtcDomain::open(brio::RtcClockSource::lsi);
    }
    // THE SCALE. A crystal is 32768 Hz by construction; an LSI is only
    // bounded, so it is weighed here, before anything is timed on it.
    if (!wall_on_lse) {
        const uint32_t measured = measure_lsi_hz();
        if (measured != 0u) {
            rtcclk_hz = measured;
            lsi_weighed = true;
        }
    }
    brio::Rtc::bypass_shadow(true);
    wall_ready = wall_up();

    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    const bool wd = arm_backstop();
    brio::enable_interrupts();

    bench.letter('a', "the block and the ladder this target chose", ta_ladder);
    bench.letter('b', "Sleep: the timebase keeps running", tb_sleep);
    bench.letter('c', "STOP: kernel time stands still, and SYSCLK changes",
                 tc_stop_freezes);
    bench.letter('d', "what each rung costs to leave", td_wake_cost);
    bench.letter('e', "a Stop through a real kernel, and the v1 restriction",
                 te_kernel_stop);
    bench.letter('f', "THE TIMED SITE: the deadline met on the wall",
                 tf_timed_site);
    bench.letter('g', "the entry preconditions, and ES0548 2.2.4",
                 tg_entry);
    bench.letter('h', "what this desk cannot stage, and what it still says",
                 th_declared);
    bench.letter('i', "LPTIM1 through a Stop: the count, and the compare as the wake",
                 ti_lptim_stop);
    bench.letter('j', "THE LPTIM SITE: the deadline met with the RTC left alone",
                 tj_lptim_site);
    bench.letter('k', "a USART's start bit ends a Stop 0 (jumper PB0 to PA10)",
                 tk_usart_wake, false);
    bench.letter('s', "STANDBY: off the ladder, back through the reset vector",
                 ts_standby, false);
    bench.letter('u', "SHUTDOWN: the same, one rung deeper", tu_shutdown,
                 false);

    // A boot that follows one of the two deep legs finishes it and stops
    // - only after the wake the leg asked for, on the token in the TAMP
    // register both modes keep and on the wake's own evidence
    // (deep_wake()); the letter record lives in an SRAM the two modes do
    // not keep, and is not asked. A token found after any other reset is
    // dropped.
    uint32_t token = brio::Tamp::backup(token_reg);
    if ((token & 0xFFFF0000u) == token_magic && !deep_wake()) {
        (void)brio::Tamp::backup(token_reg, 0);
        token = 0;
        if (serial_ok) {
            print(serial, crlf, "boot: a deep leg's token after a reset that was no wake "
                  "from it (flags ", hex(boot_flags), "): dropped", crlf);
        }
    }
    const bool resuming = (token & 0xFFFF0000u) == token_magic;
    if (resuming && serial_ok) {
        print(serial, crlf, "boot: resuming a deep-sleep letter", crlf);
        const uint8_t leg = static_cast<uint8_t>(token >> 8);
        if (leg == 1u) {
            ts_standby();
        } else {
            tu_shutdown();
        }
        bench.prompt();
    } else if (serial_ok) {
        const auto idcode = brio::DeviceIdcode::read();
        print(serial, crlf, "part DEV_ID ", hex(idcode.dev_id),
              " REV_ID ", hex(idcode.rev_id), crlf);
        print(serial, crlf, "boot: clk=", clock_ok ? "PLL 64 MHz" : "FAILED",
              " tick=", tick_ok ? "SysTick" : "FAILED",
              " wall=", wall_ready ? (wall_on_lse ? "RTC on LSE" : "RTC on LSI")
                                   : "NO RTC",
              " RTCCLK=", rtcclk_hz,
              wall_on_lse ? " Hz (the crystal)"
                          : (lsi_weighed ? " Hz (LSI, measured on TIM16)"
                                         : " Hz (LSI NOT WEIGHED - nominal)"),
              " backstop=", wd ? "IWDG 32 s" : "FAILED", crlf);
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
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
