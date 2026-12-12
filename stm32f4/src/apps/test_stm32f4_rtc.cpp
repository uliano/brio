// test_stm32f4_rtc - the reference bench suite for the STM32F4's RTC and
// the backup domain it lives in: stm32f4/rtc.hpp (RM0383 ch. 17 on the
// bench part, RM0090 ch. 26 and RM0390 ch. 22 on its siblings) and, with
// it, the RCC_BDCR half of the clock chapter that only this domain can
// reach.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE, AND THE RULER IS THE CORE'S OWN SYSTICK. Every
// frequency here is a ratio against HCLK, which comes from the board's
// HSE crystal through the PLL, so a crystal weighs a crystal; the core's
// own absolute error is stated where it matters and cancels out of every
// comparison that is a difference. The instrument is RTC_SSR: it counts
// down at ck_apre and RELOADS at each calendar update, so a polling loop
// catches the 1 Hz edge to within its own iteration - a few hundred
// nanoseconds at 100 MHz, well under a part per million over a
// two-second window. The suite therefore runs with BYPSHAD = 1 (a shadow
// copy is refreshed only every two RTCCLK cycles, which would put 30 ppm
// of jitter on every edge); letter e is where the shadow path is
// exercised, and it restores the bypass on its way out.
//
// NO FLASH IS WRITTEN and no option byte is touched.
//
// WHAT IT COSTS THE BOARD, said once: letter c RESETS THE BACKUP DOMAIN
// (RCC_BDCR.BDRST) twice, because RTCSEL is one-way and weighing the LSI
// means selecting it - and a domain reset wipes the calendar, the
// prescalers, the alarms and THE TWENTY BACKUP REGISTERS. Letter l and
// the reboot letter v are written to be run after that, not before, and
// z runs them in that order.
//
// THE PAD. RTC_AF1 is PC13 on every part of this family: the tamper
// input, the timestamp input and RTC_OUT (the calibration output and the
// alarm output) are all that one pin. It carries the LED on the black
// pill (lit when low), the user button on a Nucleo-64, and toggling it is
// ES0287 2.2.10 ("PC13 signal transitions disturb LSE") - so letter m
// weighs the crystal before and after driving it, and letters w and x,
// which leave the pad in the RTC's hands, sit outside z.
//
// What is exercised, letter by letter:
//   a  the domain: the two locks (PWR_CR.DBP and the RTC's own WPR keys),
//      what each of them covers, RTCSEL as a ONE-WAY choice, RTCEN
//   b  LSE: how long this board's crystal takes to start, what it
//      measures against the core clock, and the two register rules
//   c  LSI weighed the same way - which costs two domain resets
//   d  the calendar: BCD both ways, INITS, and four boundaries crossed
//      one second at a time
//   e  the shadow registers against BYPSHAD: RSF, the read cost, the
//      coherence rule and ES0287 2.8.2's re-read
//   f  both alarms: the match, the LATENCY from the match to the
//      handler, the sub-second comparison, and the chapter's own
//      caution about a seconds match under a narrow PREDIV_S
//   g  the wake-up timer on three of its clocks, each period weighed,
//      plus the write window and the two refusals
//   h  ES0287 2.8.4 STAGED: consecutive initialization-mode entries with
//      and without the driver's workaround
//   i  smooth calibration MEASURED, not asserted: CALP and CALM at both
//      ends, each weighed as the length of the calendar's second
//   j  coarse calibration: the register, the three refusals, and the
//      interlock between the two calibrators
//   k  the sub-second register and RTC_SHIFTR: a shift seen as the
//      LENGTH of the one second it lands in
//   l  the twenty backup registers, and which lock covers them
//   m  the RTC_OUT pad: the calibration output COUNTED on PC13's own
//      input register, the alarm output, and the crystal weighed again
//      afterwards (ES0287 2.2.10)
//   n  the timestamp on RTC_AF1, and what this board can and cannot
//      stage on that pad with no wire
//   o  the 8- and 16-second calibration cycles weighed, alarm A's hour,
//      date and weekday matches (the calendar set three seconds short of
//      each), and the alarm output inverted and in open drain
//
//   v  (by name only) THE SURVIVAL LETTER. Writes a token into the backup
//      registers, and on its next run - after a system reset, which a
//      re-flash of the same image ends with - checks that it came back.
//      Run it twice with the flash in between:
//          brio run <board> v --app test_stm32f4_rtc
//          brio flash <board> test_stm32f4_rtc
//          brio run <board> v --app test_stm32f4_rtc
//   w  (by name only) THE ERASE. Arms a real tamper on RTC_AF1 - which
//      this board can do with no wire, and which SPENDS the twenty backup
//      registers - and takes the timestamp the tamper writes.
//   x  (by name only) the 1 Hz calibration output LEFT ON, for a human to
//      watch on the LED. It outlives a reset - RTC_CR is not in a system
//      reset's scope - so main() takes the pad back at every boot.
//
// build: boards = f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "stm32f4/clock.hpp"
#include "stm32f4/dwt.hpp"
#include "stm32f4/delay.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/pwr.hpp"
#include "stm32f4/rtc.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#if defined(STM32F411xE)
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 100'000'000, 25'000'000>;
#elif defined(STM32F429xx) || defined(STM32F469xx)
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000>;
#else
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000, brio::HseMode::bypass>;
#endif
constexpr SysClock clock;

namespace {

using namespace brio;

using P = Stm32f4Platform<>;

#if defined(STM32F429xx)
using Led = Pin<'G', 13>;
constexpr bool led_lit_low = false;
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr uint8_t console_instance = 1;
#elif defined(STM32F469xx)
using Led = Pin<'G', 6>;   // LD1, lit when low
constexpr bool led_lit_low = true;
constexpr UartPins console_pins{.tx = {'B', 10, PinFunction::af7}, .rx = {'B', 11, PinFunction::af7}};
constexpr uint8_t console_instance = 3;
#elif defined(STM32F411xE)
using Led = Pin<'C', 13>;  // lit when low
constexpr bool led_lit_low = true;
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr uint8_t console_instance = 1;
#else
using Led = Pin<'A', 5>;
constexpr bool led_lit_low = false;
constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
constexpr uint8_t console_instance = 2;
#endif

/// RTC_AF1: the one pad this whole chapter's inputs and outputs share.
using RtcPad = Pin<rtc_af1_port, rtc_af1_pin>;

/// Whether the board pulls RTC_AF1 up to a level the input reads high:
/// the Nucleo's button pad carries a real pull-up; the black pill hangs
/// only its LED on PC13 (from 3.3 V, docs/boards/blackpill-f411ce.md),
/// whose drop lifted a released pad past the input threshold once in
/// 18..29 ms and never on other runs (letter n), and PUPDR does not reach
/// the pad while the RTC owns it (measured, letter n). Letter o's open
/// drain asks this.
#if defined(STM32F411xE)
constexpr bool rtc_pad_pulled_up = false;
#else
constexpr bool rtc_pad_pulled_up = true;
#endif

using Serial = Uart<console_instance, console_pins>;
constexpr Serial serial;

TestBench<Serial, 20> bench;

// The nominal crystal: the board file's fact, not the driver's.
constexpr uint32_t lse_nominal_hz = 32768;

// ---------------------------------------------------------------------------
// The rulers: the DWT's cycle counter (started in main()) for the fixed
// spans and time-outs, and for the seconds-long weighings a 64-bit SysTick
// stamp, whole milliseconds from the kernel tick and the rest from VAL.
// ---------------------------------------------------------------------------

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

uint32_t systick_period() { return SysTick->LOAD + 1u; }

/// A monotonic cycle count. THE PENDING BIT IS THE RACE: SysTick can wrap
/// between the VAL read and the tick read, and the handler that would
/// advance the tick has not run yet - so ICSR's PENDSTSET is consulted
/// and the tick corrected by hand. Interrupts are masked for the handful
/// of cycles the read takes, which delays the tick and never loses it.
uint64_t cycles_now() {
    const uint32_t period = systick_period();
    P::CriticalSection cs;
    uint32_t v = SysTick->VAL;
    uint32_t t = Ticker::ticks();
    if ((SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u) {
        t += 1u;
        v = SysTick->VAL;
    }
    return static_cast<uint64_t>(t) * period + (period - 1u - v);
}

/// Parts per million by which `cycles` differs from `expected`, positive
/// when there are FEWER cycles than expected - i.e. when whatever was
/// being weighed ran FAST.
int32_t ppm_of(uint64_t cycles, uint64_t expected) {
    if (expected == 0u || cycles == 0u) {
        return 0;
    }
    const int64_t delta = static_cast<int64_t>(expected) - static_cast<int64_t>(cycles);
    return static_cast<int32_t>((delta * 1'000'000LL) / static_cast<int64_t>(expected));
}

/// Print a whole number of hertz with three decimals, from a count of
/// millihertz.
void print_hz(uint64_t millihertz) {
    print(serial, static_cast<uint32_t>(millihertz / 1000u), ".");
    const uint32_t frac = static_cast<uint32_t>(millihertz % 1000u);
    if (frac < 100u) {
        print(serial, "0");
    }
    if (frac < 10u) {
        print(serial, "0");
    }
    print(serial, frac, " Hz");
}

/// Catch the RTC_SSR reload that opens a second and the one that closes
/// the n-th, and return the cycles between them. False when the RTC is
/// not counting.
bool measure_seconds(uint8_t n, uint32_t& cycles) {
    const uint32_t started = Ticker::ticks();
    const uint32_t budget = 1500u * (static_cast<uint32_t>(n) + 2u);
    uint16_t prev = Rtc::subsecond();
    uint64_t first = 0;
    uint8_t seen = 0;
    while (Ticker::ticks() - started < budget) {
        const uint16_t now = Rtc::subsecond();
        if (now > prev) {   // the counter counts DOWN: a rise is a reload
            const uint64_t at = cycles_now();
            if (seen == 0u) {
                first = at;
            }
            ++seen;
            if (seen == static_cast<uint8_t>(n + 1u)) {
                cycles = static_cast<uint32_t>(at - first);
                return true;
            }
        }
        prev = now;
    }
    return false;
}

/// Wait, on the kernel tick (1 ms), for one of the RTC's event flags to
/// stand.
bool wait_flag(uint32_t mask, uint32_t budget_ms) {
    return brio::wait_ticks<P>([mask] { return Rtc::flag(mask); }, budget_ms);
}

/// Wait for the CALENDAR's seconds field to change and stamp it. Slower
/// to read than RTC_SSR (a whole coherent reading, some 180 cycles) and
/// immune to what a shift does to the sub-second counter, which a
/// reload-watcher reads as a second of its own.
bool wait_calendar_second(uint64_t& at, uint32_t budget_ms = 2500) {
    RtcReading r{};
    if (!Rtc::read(r)) {
        return false;
    }
    const uint8_t from = r.time.second;
    const uint32_t started = Ticker::ticks();
    while (Ticker::ticks() - started < budget_ms) {
        if (Rtc::read(r) && r.time.second != from) {
            at = cycles_now();
            return true;
        }
    }
    return false;
}

/// Wait for the next RTC_SSR reload and stamp it.
bool wait_second_edge(uint64_t& at, uint32_t budget_ms = 1500) {
    const uint32_t started = Ticker::ticks();
    uint16_t prev = Rtc::subsecond();
    while (Ticker::ticks() - started < budget_ms) {
        const uint16_t now = Rtc::subsecond();
        if (now > prev) {
            at = cycles_now();
            return true;
        }
        prev = now;
    }
    return false;
}

// ---------------------------------------------------------------------------
// The domain, brought up on LSE - what main() does and what letter c has
// to undo after it has been on the LSI.
// ---------------------------------------------------------------------------

constexpr RtcDateTime boot_time{12, 0, 0, 1, 6, 24, 6};   // Saturday 1 June 2024, noon

/// Cycles the crystal took from LSEON to LSERDY at the last bring-up, and
/// whether it was already running when the program found it - which it is
/// after every reset that is not a power-on, the domain being outside the
/// system reset's scope.
uint32_t lse_start_cycles = 0;
bool lse_was_running = false;

bool bring_up(RtcClockSource source) {
    RtcDomain::pwr_bus_clock(true);
    if (!RtcDomain::unlock(true)) {
        return false;
    }
    if (RtcDomain::selected() != source) {
        RtcDomain::reset();
    }
    lse_was_running = RtcDomain::lse_ready();
    const uint64_t t0 = cycles_now();
    if (source == RtcClockSource::lse) {
        RtcDomain::lse_enable(true);
        if (!RtcDomain::lse_wait_ready()) {
            return false;
        }
    } else {
        Rcc::lsi_enable(true);
        if (!Rcc::lsi_wait_ready()) {
            return false;
        }
    }
    lse_start_cycles = static_cast<uint32_t>(cycles_now() - t0);
    if (!RtcDomain::select(source) || !RtcDomain::open(source)) {
        return false;
    }
    Rtc::bypass_shadow(true);
    // TAKE RTC_AF1 BACK. RTC_CR is not reset by a system reset, so a
    // calibration or alarm output left on the pad by letter x is still
    // there at the next boot - and a pad toggling at 512 Hz is ES0287
    // 2.2.10's own hazard to the crystal every other letter weighs.
    (void)Rtc::calibration_output(false);
    Rtc::alarm_output(RtcOutput::off);
    if (!Rtc::calendar_set() && !Rtc::init(RtcPrescalers{}, boot_time)) {
        return false;
    }
    return Rtc::wait_sync();
}

// ---------------------------------------------------------------------------
// What the three handlers leave behind
// ---------------------------------------------------------------------------

volatile uint32_t alarm_served = 0;
volatile uint32_t alarm_count = 0;
volatile uint64_t alarm_at = 0;
volatile uint32_t wakeup_served = 0;
volatile uint32_t wakeup_count = 0;
volatile uint64_t wakeup_at = 0;
volatile uint32_t stamp_served = 0;
volatile uint32_t stamp_count = 0;
volatile uint64_t stamp_at = 0;
RtcReading stamp_reading{};

void arm_vectors() {
    Nvic::enable(Rtc::alarm_irq());
    Nvic::enable(Rtc::wakeup_irq());
    Nvic::enable(Rtc::tamper_stamp_irq());
}

// =============================================================================
// a - the domain and its two locks
// =============================================================================
void ta_domain() {
    print(serial, "  BDCR ", hex(RtcDomain::bdcr()), " PWR_CR ", hex(PWR->CR), " ISR ",
          hex(Rtc::isr()), " PRER ", hex(Rtc::prer()), crlf);

    bench.verdict("the PWR block's bus clock is open", RtcDomain::pwr_bus_clock());
    bench.verdict("RTCSEL is the LSE and RTCEN is set",
                  RtcDomain::selected() == RtcClockSource::lse && RtcDomain::enabled());
    bench.verdict("re-selecting the source already in force is a no-op and true",
                  RtcDomain::select(RtcClockSource::lse));
    bench.verdict("selecting a DIFFERENT source is refused: RTCSEL is one-way",
                  !RtcDomain::select(RtcClockSource::lsi));

    // DBP: the domain's own lock, over RCC_BDCR and the backup registers.
    const uint32_t keep = Rtc::backup(0);
    bench.verdict("DBP is open", RtcDomain::unlocked());
    (void)RtcDomain::unlock(false);
    bench.verdict("and it closes", !RtcDomain::unlocked());
    (void)Rtc::backup(0, 0xDEADBEEFu);
    const bool locked_out = Rtc::backup(0) != 0xDEADBEEFu;
    (void)RtcDomain::unlock(true);
    (void)Rtc::backup(0, 0xDEADBEEFu);
    const bool let_in = Rtc::backup(0) == 0xDEADBEEFu;
    (void)Rtc::backup(0, keep);
    bench.verdict("a backup-register write with DBP CLOSED does not land", locked_out);
    bench.verdict("the same write with DBP open does", let_in);

    // The RTC's own key, over RTC_CR and its neighbours - proven on CALR,
    // the one register a wrong value cannot hurt.
    const uint32_t calr_was = Rtc::calr();
    Rtc::lock();
    Rtc::calr_unprotected(0x0000'0100u);
    const bool key_holds = Rtc::calr() == calr_was;
    Rtc::unlock();
    Rtc::calr_unprotected(0x0000'0100u);
    const bool key_opens = Rtc::calr() == 0x0000'0100u;
    const bool blocked_after = Rtc::recalibration_pending();
    Rtc::lock();
    bench.verdict("a store into RTC_CALR with the key LOCKED is dropped", key_holds);
    bench.verdict("the same store after 0xCA then 0x53 lands", key_opens);
    // 17.6.4: the store opens a recalibration window in which the
    // register "is blocked" - which is why calibrate() waits RECALPF out
    // and calr_unprotected(), the bench's own back door, does not.
    bench.verdict("and it leaves RECALPF standing, so the next raw store would be lost",
                  blocked_after);
    bench.verdict("the driver's calibrate() waits that window out and puts the register back",
                  Rtc::calibrate(RtcCalibration{}) && Rtc::calr() == 0u);

    // RTC_TAFCR sits outside the key (17.3.5's exception list).
    const bool tamp_ts_was = Rtc::timestamp_on_tamper();
    Rtc::lock();
    Rtc::timestamp_on_tamper(!tamp_ts_was);
    const bool tafcr_open = Rtc::timestamp_on_tamper() == !tamp_ts_was;
    Rtc::timestamp_on_tamper(tamp_ts_was);
    bench.verdict("RTC_TAFCR is OUTSIDE the key: a write lands with it locked", tafcr_open);

    // And so does the flag half of RTC_ISR.
    Rtc::clear_flags(RtcFlag::all);
    bench.verdict("no event flag stands after a clear with the key locked",
                  (Rtc::status() & RtcFlag::all) == 0u);
}

// =============================================================================
// b - the LSE crystal: how long it takes and what it is worth
// =============================================================================
void tb_lse() {
    const uint32_t cycles_per_ms = SysClock::hz / 1000u;
    if (lse_was_running) {
        print(serial, "  at boot the crystal was ALREADY running: the backup domain is outside "
                      "a system reset's scope", crlf);
    } else {
        print(serial, "  at boot LSERDY came ", lse_start_cycles / cycles_per_ms,
              " ms after LSEON", crlf);
    }

    // The two register rules, checked while the oscillator runs.
    bench.verdict("LSEBYP is refused while the oscillator is on", !RtcDomain::lse_bypass(true));
    if constexpr (RtcDomain::has_lse_mode()) {
        bench.verdict("LSEMOD is refused while the oscillator is on",
                      !RtcDomain::lse_mode(LseMode::high_drive));
    } else {
        bench.verdict("this part's RCC_BDCR has no LSEMOD, and the verb says so",
                      !RtcDomain::lse_mode(LseMode::high_drive));
    }

    // Stop it and start it again, with the ruler running.
    RtcDomain::lse_enable(false);
    uint32_t spins = 0;
    while (RtcDomain::lse_ready() && spins < RtcDomain::ready_spins) {
        ++spins;
    }
    const bool stopped = !RtcDomain::lse_ready();
    bench.verdict("LSEON clear brings LSERDY down", stopped);
    bench.verdict("with the oscillator stopped, LSEBYP is writable",
                  RtcDomain::lse_bypass(true) && RtcDomain::lse_bypass());
    (void)RtcDomain::lse_bypass(false);
    bench.verdict("and writable back", !RtcDomain::lse_bypass());

    const uint64_t t0 = cycles_now();
    RtcDomain::lse_enable(true);
    const bool back = RtcDomain::lse_wait_ready();
    const uint32_t start_cycles = static_cast<uint32_t>(cycles_now() - t0);
    print(serial, "  a cold start took ", start_cycles / cycles_per_ms, " ms (",
          start_cycles / (SysClock::hz / 1'000'000u), " us)", crlf);
    bench.verdict("the crystal starts again", back);
    bench.verdict("and it takes between a millisecond and four seconds",
                  start_cycles > cycles_per_ms && start_cycles < 4u * SysClock::hz);

    (void)Rtc::wait_sync();

    // The crystal, weighed against the core's own clock over two seconds.
    uint32_t cycles = 0;
    const bool measured = measure_seconds(2, cycles);
    bench.verdict("two calendar seconds can be caught on RTC_SSR's reload", measured);
    if (!measured) {
        return;
    }
    const uint32_t per_second = rtc_cycles_per_second(Rtc::prescalers());
    const uint64_t millihertz =
        (static_cast<uint64_t>(per_second) * 2ULL * SysClock::hz * 1000ULL) / cycles;
    const int32_t ppm = ppm_of(cycles, 2ULL * SysClock::hz);
    print(serial, "  two seconds = ", cycles, " core cycles; RTCCLK = ");
    print_hz(millihertz);
    print(serial, ", ", ppm, " ppm fast against the core clock", crlf);
    // Printed, not judged: the ruler is the HSE, and the Nucleo-F446RE's HSE is
    // the ST-LINK's MCO, whose crystal's tolerance UM1724 does not state (nor
    // does any board page here state the black pill's or the DISCOVERY's), so
    // no written figure bounds the difference between the two crystals.
}

// =============================================================================
// c - the LSI on the same ruler, and what it costs
// =============================================================================
void tc_lsi() {
    print(serial, "  this letter resets the backup domain twice: the calendar, "
                  "the alarms and the twenty backup registers are spent", crlf);

    // A word staged in the first backup register first, so the wipe is
    // seen and not assumed.
    const bool staged = Rtc::backup(0, 0x5EED'5EEDu) && Rtc::backup(0) == 0x5EED'5EEDu;
    const bool to_lsi = bring_up(RtcClockSource::lsi);
    bench.verdict("a domain reset lets RTCSEL move, and the LSI is selected",
                  to_lsi && RtcDomain::selected() == RtcClockSource::lsi);
    bench.verdict("the domain reset wiped the backup registers (a word staged before it)",
                  staged && Rtc::backup(0) == 0u);

    uint32_t cycles = 0;
    if (to_lsi && measure_seconds(2, cycles)) {
        const uint32_t per_second = rtc_cycles_per_second(Rtc::prescalers());
        const uint64_t millihertz =
            (static_cast<uint64_t>(per_second) * 2ULL * SysClock::hz * 1000ULL) / cycles;
        const int32_t off = static_cast<int32_t>(
            ((static_cast<int64_t>(millihertz) - 1000LL * lse_nominal_hz) * 1'000'000LL) /
            (1000LL * lse_nominal_hz));
        print(serial, "  the LSI measures ");
        print_hz(millihertz);
        print(serial, ", ", off, " ppm off 32768 (RM0383 says 32 kHz nominal, 17..47 kHz "
                      "over the range)", crlf);
        bench.verdict("the LSI is inside its own datasheet window",
                      millihertz > 17'000'000ULL && millihertz < 47'000'000ULL);
        bench.verdict("and it is no crystal: more than a thousand ppm off nominal",
                      off > 1000 || off < -1000);
    } else {
        bench.verdict("two calendar seconds on the LSI", false);
        bench.verdict("the LSI is inside its own datasheet window", false);
    }

    const bool back = bring_up(RtcClockSource::lse);
    bench.verdict("and the domain goes back to the crystal",
                  back && RtcDomain::selected() == RtcClockSource::lse);
    bench.verdict("with a calendar running again", Rtc::calendar_set());
}

// =============================================================================
// d - the calendar, BCD both ways and four boundaries
// =============================================================================
bool set_and_wait(const RtcDateTime& from, RtcDateTime& landed) {
    if (!Rtc::init(Rtc::prescalers(), from)) {
        return false;
    }
    uint64_t at = 0;
    if (!wait_second_edge(at, 2000)) {
        return false;
    }
    (void)delay_us(clock, 500);   // let the shadow settle behind the reload
    RtcReading r{};
    if (!Rtc::read(r)) {
        return false;
    }
    landed = r.time;
    return true;
}

void td_calendar() {
    const RtcDateTime want{13, 45, 7, 29, 2, 24, 4};
    bench.verdict("the calendar takes a setting in initialization mode",
                  Rtc::init(Rtc::prescalers(), want));
    RtcReading r{};
    const bool got = Rtc::read(r);
    print(serial, "  read back ", r.time.year, "-", r.time.month, "-", r.time.day, " ",
          r.time.hour, ":", r.time.minute, ":", r.time.second, " weekday ", r.time.weekday,
          " ss ", r.subsecond, crlf);
    bench.verdict("and gives it back through the BCD registers unchanged",
                  got && r.time.hour == 13 && r.time.minute == 45 && r.time.day == 29 &&
                      r.time.month == 2 && r.time.year == 24 && r.time.weekday == 4);
    bench.verdict("INITS says the calendar has been set", Rtc::calendar_set());
    bench.verdict("a calendar write outside initialization mode is refused",
                  !Rtc::set_calendar(want));
    bench.verdict("and an impossible date is refused inside it too",
                  !Rtc::init(Rtc::prescalers(), RtcDateTime{0, 0, 0, 31, 2, 24, 1}));

    RtcDateTime landed{};
    bench.verdict("23:59:59 rolls into midnight and the next day",
                  set_and_wait(RtcDateTime{23, 59, 59, 1, 6, 24, 6}, landed) &&
                      landed.hour == 0 && landed.minute == 0 && landed.second == 0 &&
                      landed.day == 2 && landed.month == 6);
    bench.verdict("28 February of a leap year is followed by the 29th",
                  set_and_wait(RtcDateTime{23, 59, 59, 28, 2, 24, 3}, landed) &&
                      landed.day == 29 && landed.month == 2 && landed.weekday == 4);
    bench.verdict("28 February of an ordinary year is followed by 1 March",
                  set_and_wait(RtcDateTime{23, 59, 59, 28, 2, 25, 5}, landed) &&
                      landed.day == 1 && landed.month == 3);
    bench.verdict("31 December carries the year",
                  set_and_wait(RtcDateTime{23, 59, 59, 31, 12, 24, 2}, landed) &&
                      landed.day == 1 && landed.month == 1 && landed.year == 25);
}

// =============================================================================
// e - the shadow registers against BYPSHAD
// =============================================================================
void te_shadow() {
    bench.verdict("this program's PCLK1 clears 17.3.6's seven-times rule",
                  rtc_shadow_read_allowed(SysClock::pclk1_hz, lse_nominal_hz));

    // The bypass path first - the one the rest of this suite reads in.
    bench.verdict("BYPSHAD is set", Rtc::bypass_shadow());
    const uint64_t b0 = cycles_now();
    RtcReading r{};
    bool ok = true;
    for (uint8_t i = 0; i < 16u; ++i) {
        ok = ok && Rtc::read(r);
    }
    const uint32_t bypass_cost = static_cast<uint32_t>((cycles_now() - b0) / 16u);
    bench.verdict("sixteen coherent readings come back with the shadows bypassed", ok);

    // And the shadow path.
    Rtc::bypass_shadow(false);
    bench.verdict("wait_sync clears RSF and waits for the next copy", Rtc::wait_sync());
    bench.verdict("RSF stands after it", Rtc::synchronized());
    const uint64_t s0 = cycles_now();
    ok = true;
    for (uint8_t i = 0; i < 16u; ++i) {
        ok = ok && Rtc::read(r);
    }
    const uint32_t shadow_cost = static_cast<uint32_t>((cycles_now() - s0) / 16u);
    bench.verdict("and sixteen through the shadows, with ES0287 2.8.2's re-read", ok);
    print(serial, "  a coherent read costs ", shadow_cost,
          " cycles through the shadows (SSR, TR, DR and SSR again) and ", bypass_cost,
          " with them bypassed (the whole triple twice)", crlf);

    // Coherence: the second never goes backwards across a reading, and the
    // sub-second agrees with the second it came with.
    uint8_t last = r.time.second;
    bool monotonic = true;
    const uint32_t started = Ticker::ticks();
    while (Ticker::ticks() - started < 1200u) {
        if (!Rtc::read(r)) {
            monotonic = false;
            break;
        }
        const uint8_t now = r.time.second;
        if (now != last && now != static_cast<uint8_t>((last + 1u) % 60u)) {
            monotonic = false;
            break;
        }
        last = now;
    }
    bench.verdict("over a second of shadow reads the calendar never jumps", monotonic);
    bench.verdict("and the sub-second stays inside PREDIV_S",
                  r.subsecond <= Rtc::prescalers().sync);

    Rtc::bypass_shadow(true);
    bench.verdict("the bypass is restored for the rest of the suite", Rtc::bypass_shadow());
}

// =============================================================================
// f - both alarms
// =============================================================================
void tf_alarms() {
    Rtc::clear_alarm(RtcAlarmId::a);
    Rtc::clear_alarm(RtcAlarmId::b);
    bench.verdict("with an alarm disabled its write flag rises",
                  (Rtc::isr() & RTC_ISR_ALRAWF) != 0u);

    // Alarm A on a stated second, with the seconds field compared.
    RtcReading now{};
    bench.verdict("the calendar can be read", Rtc::read(now));
    const uint8_t target = static_cast<uint8_t>((now.time.second + 3u) % 60u);
    alarm_count = 0;
    alarm_served = 0;
    RtcAlarm a{};
    a.second = target;
    a.mask_seconds = false;
    bench.verdict("alarm A takes a seconds-only match", Rtc::set_alarm(RtcAlarmId::a, a));
    bench.verdict("its EXTI line is open", Rtc::wake_line_is_open(Rtc::alarm_exti_line));

    // Follow the second edges until the handler fires: the last edge
    // before it IS the match, so the difference is the flag's latency.
    uint64_t last_edge = 0;
    const uint32_t started = Ticker::ticks();
    while (alarm_count == 0u && Ticker::ticks() - started < 5000u) {
        uint64_t at = 0;
        if (wait_second_edge(at, 1500)) {
            if (alarm_count == 0u) {
                last_edge = at;
            }
        }
    }
    const bool fired = alarm_count != 0u;
    bench.verdict("and it fires", fired);
    if (fired) {
        const uint32_t latency = static_cast<uint32_t>(alarm_at - last_edge);
        print(serial, "  alarm A landed ", latency, " core cycles (",
              latency / (SysClock::hz / 1'000'000u), " us) after the second's edge", crlf);
        bench.verdict("the handler served alarm A and nothing else",
                      alarm_served == RtcFlag::alarm_a);
        bench.verdict("and the latency is under a millisecond", latency < SysClock::hz / 1000u);
        bench.verdict("the flag is down again", !Rtc::flag(RtcFlag::alarm_a));
    } else {
        bench.verdict("the handler served alarm A and nothing else", false);
        bench.verdict("and the latency is under a millisecond", false);
        bench.verdict("the flag is down again", false);
    }
    Rtc::clear_alarm(RtcAlarmId::a);

    // Alarm B with the SUB-SECOND field: half a second into every second.
    // The calendar's own second is weighed first in core cycles, so the
    // offset below is read in the RTC's time and neither crystal's
    // tolerance enters it.
    uint32_t sec_cycles = 0;
    const bool sec_ok = measure_seconds(1, sec_cycles) && sec_cycles != 0u;
    const uint16_t half = static_cast<uint16_t>((Rtc::prescalers().sync + 1u) / 2u);
    RtcAlarm b{};
    b.subsecond_mask = 15;
    b.subsecond = half;
    bench.verdict("alarm B takes a sub-second match every second",
                  Rtc::set_alarm(RtcAlarmId::b, b));
    uint64_t edge = 0;
    const bool got_edge = wait_second_edge(edge, 1500);
    // The count is zeroed AFTER the edge: the alarm fires every second,
    // and a firing that preceded the edge would measure a negative offset.
    alarm_count = 0;
    const uint32_t waited = Ticker::ticks();
    while (alarm_count == 0u && Ticker::ticks() - waited < 1500u) {
    }
    // WHEN IT IS DUE, derived: RTC_SSR reloads to PREDIV_S at the
    // second's edge and counts down at ck_apre, so it reads `half` after
    // PREDIV_S - half ticks: 127 of the 256 in a second at the reset
    // prescalers, 496.1 ms, not 500. The offset is read in calendar
    // seconds (sec_cycles above), so no crystal enters. Around the due
    // time: the flag cannot precede the match, and the edge's stamp is
    // late by at most a polling turn of RTC_SSR (under a microsecond,
    // with the conversion's floor 2 us in all); the flag's way to the
    // handler is held under a millisecond by the latency verdict above
    // (alarm A's, the same path).
    const RtcPrescalers pre = Rtc::prescalers();
    const uint32_t due_us = static_cast<uint32_t>(
        static_cast<uint64_t>(pre.sync - half) * 1'000'000ULL / (pre.sync + 1u));
    if (sec_ok && got_edge && alarm_count != 0u) {
        const uint32_t offset = static_cast<uint32_t>(alarm_at - edge);
        const uint32_t offset_us =
            static_cast<uint32_t>(static_cast<uint64_t>(offset) * 1'000'000ULL / sec_cycles);
        print(serial, "  alarm B landed ", offset_us, " us into the second (", due_us,
              " due, the second weighed at ", sec_cycles, " core cycles)", crlf);
        bench.verdict("and it lands where the sub-second count puts the match, to the "
                      "handler's latency",
                      offset_us + 2u >= due_us && offset_us <= due_us + 1000u);
        bench.verdict("the handler served alarm B", (alarm_served & RtcFlag::alarm_b) != 0u);
    } else {
        bench.verdict("and it lands where the sub-second count puts the match, to the "
                      "handler's latency", false);
        bench.verdict("the handler served alarm B", false);
    }
    Rtc::clear_alarm(RtcAlarmId::b);
    bench.verdict("both alarms are off", !Rtc::alarm_enabled(RtcAlarmId::a) &&
                                             !Rtc::alarm_enabled(RtcAlarmId::b));

    // The chapter's caution, as a refusal: a seconds match wants
    // PREDIV_S >= 2.
    const RtcPrescalers keep = Rtc::prescalers();
    RtcReading save{};
    (void)Rtc::read(save);
    const bool narrowed = Rtc::init(RtcPrescalers{127, 1}, save.time);
    const bool refused = !Rtc::set_alarm(RtcAlarmId::a, a);
    (void)Rtc::init(keep, save.time);
    bench.verdict("a seconds match under PREDIV_S = 1 is refused (17.3.3's caution)",
                  narrowed && refused);
    bench.verdict("and the prescalers are back", Rtc::prescalers().sync == keep.sync);
}

// =============================================================================
// g - the wake-up timer
// =============================================================================
bool weigh_wakeup(RtcWakeupClock c, uint32_t reload, uint8_t periods, uint32_t& cycles) {
    wakeup_count = 0;
    if (!Rtc::set_wakeup(c, reload)) {
        return false;
    }
    uint64_t first = 0;
    uint32_t seen = 0;
    const uint32_t started = Ticker::ticks();
    while (Ticker::ticks() - started < 1500u * (periods + 2u)) {
        const uint32_t n = wakeup_count;
        if (n != seen) {
            seen = n;
            if (seen == 1u) {
                first = wakeup_at;
            } else if (seen == static_cast<uint32_t>(periods) + 1u) {
                cycles = static_cast<uint32_t>(wakeup_at - first);
                return true;
            }
        }
    }
    return false;
}

void report_wakeup(const char* name, RtcWakeupClock c, uint32_t reload, uint8_t periods,
                   uint32_t expected_rtcclk_per_period) {
    uint32_t cycles = 0;
    if (!weigh_wakeup(c, reload, periods, cycles)) {
        bench.verdict(name, false);
        return;
    }
    const uint64_t expected = (static_cast<uint64_t>(expected_rtcclk_per_period) * periods *
                               SysClock::hz) /
                              lse_nominal_hz;
    const int32_t ppm = ppm_of(cycles, expected);
    print(serial, "  ", name, ": ", periods, " periods = ", cycles, " cycles, ",
          static_cast<uint32_t>(expected), " due, ", ppm, " ppm fast", crlf);
    bench.verdict(name, ppm > -300 && ppm < 300);
}

void tg_wakeup() {
    Rtc::clear_wakeup();
    bench.verdict("with the timer disabled WUTWF rises", Rtc::wakeup_write_allowed());
    bench.verdict("a reload past the 16-bit field is refused",
                  !Rtc::set_wakeup(RtcWakeupClock::div16, 0x10000u));
    bench.verdict("and RTCCLK/2 with a reload of zero is refused (17.6.6)",
                  !Rtc::set_wakeup(RtcWakeupClock::div2, 0u));

    report_wakeup("RTCCLK/16, 2048 ticks = one second", RtcWakeupClock::div16, 2047, 2, 32768);
    report_wakeup("RTCCLK/2, 16384 ticks = one second", RtcWakeupClock::div2, 16383, 2, 32768);
    report_wakeup("ck_spre, one tick = one second", RtcWakeupClock::ck_spre, 0, 2, 32768);

    bench.verdict("the wake-up EXTI line is open", Rtc::wake_line_is_open(Rtc::wakeup_exti_line));
    bench.verdict("the handler served the wake-up flag and nothing else",
                  wakeup_served == RtcFlag::wakeup);
    Rtc::clear_wakeup();
    bench.verdict("and the timer stops", !Rtc::wakeup_enabled());
}

// =============================================================================
// h - ES0287 2.8.4 staged
// =============================================================================
uint8_t hammer_init(bool with_workaround, uint8_t rounds) {
    uint8_t corrupted = 0;
    const RtcDateTime first{1, 2, 3, 4, 5, 6, 7};
    const RtcDateTime second{11, 22, 33, 14, 11, 21, 1};
    for (uint8_t i = 0; i < rounds; ++i) {
        if (!Rtc::enter_init()) {
            return 0xFF;
        }
        (void)Rtc::set_calendar(first);
        if (with_workaround) {
            (void)Rtc::exit_init();
        } else {
            Rtc::exit_init_raw();
        }
        // Straight back in: the erratum's window is one to two RTCCLK
        // cycles wide, which is where this lands with no workaround.
        if (!Rtc::enter_init()) {
            return 0xFF;
        }
        (void)Rtc::set_calendar(second);
        (void)Rtc::exit_init();
        RtcReading r{};
        if (!Rtc::read(r) || r.time.hour != second.hour || r.time.minute != second.minute ||
            r.time.second != second.second || r.time.day != second.day ||
            r.time.month != second.month || r.time.year != second.year) {
            ++corrupted;
        }
    }
    return corrupted;
}

void th_init_erratum() {
    constexpr uint8_t rounds = 200;
    const uint8_t bare = hammer_init(false, rounds);
    const uint8_t fixed_ = hammer_init(true, rounds);
    print(serial, "  ", rounds, " consecutive initialization pairs: ", bare,
          " corrupted with the bare exit, ", fixed_, " with ES0287 2.8.4's workaround", crlf);
    bench.verdict("the initialization mode is reachable at all", bare != 0xFF && fixed_ != 0xFF);
    bench.verdict("with the workaround, no calendar is corrupted", fixed_ == 0);

    RtcReading r{};
    (void)Rtc::read(r);
    (void)Rtc::init(Rtc::prescalers(), boot_time);
    bench.verdict("and the calendar can be set again afterwards", Rtc::calendar_set());
}

// =============================================================================
// i - smooth calibration, measured
// =============================================================================
/// The reset prescalers (PREDIV_A 127, PREDIV_S 255) back in the domain,
/// the time kept: letters that need them - the CALP calibration (17.3.11:
/// not with PREDIV_A under 3) and the two calibration outputs - set them
/// rather than inherit whatever a program before them left in a domain
/// no reset touches. MEASURED: a domain found at PREDIV_A 0 failed letter
/// i's CALP leg and letter m's two outputs.
bool default_prescalers() {
    const RtcPrescalers p = Rtc::prescalers();
    if (p.async == 127u && p.sync == 255u) {
        return true;
    }
    RtcReading now{};
    return Rtc::read(now) && Rtc::init(RtcPrescalers{}, now.time);
}

int32_t weigh_calibration(const RtcCalibration& c, uint8_t seconds) {
    if (!Rtc::calibrate(c)) {
        return INT32_MIN;
    }
    // Let the setting take: 17.3.11 gives it three ck_apre cycles, and the
    // masked pulses are spread over the whole window.
    brio::spin_us<Ruler>(50'000);
    uint32_t cycles = 0;
    if (!measure_seconds(seconds, cycles)) {
        return INT32_MIN;
    }
    return ppm_of(cycles, static_cast<uint64_t>(seconds) * SysClock::hz);
}

void ti_calibration() {
    bench.verdict("the domain runs the reset prescalers (set if found otherwise)",
                  default_prescalers());
    const int32_t base = weigh_calibration(RtcCalibration{}, 2);
    const int32_t plus = weigh_calibration(RtcCalibration{.plus = true}, 2);
    const int32_t half = weigh_calibration(RtcCalibration{.minus = 256}, 2);
    const int32_t minus = weigh_calibration(RtcCalibration{.minus = 511}, 2);
    (void)Rtc::calibrate(RtcCalibration{});

    print(serial, "  the calendar's second, in ppm against the core clock: ", base,
          " uncalibrated, ", plus, " with CALP, ", half, " with CALM 256, ", minus,
          " with CALM 511", crlf);
    print(serial, "  the arithmetic says ", rtc_calibration_ppb(RtcCalibration{.plus = true}) / 1000,
          ", ", rtc_calibration_ppb(RtcCalibration{.minus = 256}) / 1000, " and ",
          rtc_calibration_ppb(RtcCalibration{.minus = 511}) / 1000, " ppm", crlf);

    bench.verdict("all four windows can be weighed",
                  base != INT32_MIN && plus != INT32_MIN && half != INT32_MIN &&
                      minus != INT32_MIN);
    bench.verdict("CALP speeds the calendar by 488 ppm, to within 30",
                  plus - base > 458 && plus - base < 518);
    bench.verdict("CALM 256 slows it by 244 ppm, to within 30",
                  base - half > 214 && base - half < 274);
    bench.verdict("CALM 511 slows it by 487 ppm, to within 30",
                  base - minus > 457 && base - minus < 517);
    bench.verdict("and the register is back at zero", Rtc::calr() == 0u);
    bench.verdict("the 16-second window's stuck bit is refused",
                  !Rtc::calibrate(RtcCalibration{.minus = 1,
                                                 .window = RtcCalibrationWindow::seconds16}));
    bench.verdict("the 8-second window's two are refused",
                  !Rtc::calibrate(RtcCalibration{.minus = 2,
                                                 .window = RtcCalibrationWindow::seconds8}));
    bench.verdict("a legal 8-second setting is not",
                  Rtc::calibrate(RtcCalibration{.minus = 4,
                                                .window = RtcCalibrationWindow::seconds8}));
    (void)Rtc::calibrate(RtcCalibration{});
}

// =============================================================================
// j - coarse calibration and the interlock
// =============================================================================
/// Wait RECALPF out on the kernel tick - up to three ck_apre periods
/// (about twelve milliseconds at 32768 Hz) after a write to RTC_CALR.
bool wait_recalibration(uint32_t budget_ms = 100) {
    const uint32_t started = Ticker::ticks();
    while (Rtc::recalibration_pending() && Ticker::ticks() - started < budget_ms) {
    }
    return !Rtc::recalibration_pending();
}

void tj_coarse() {
    bench.verdict("coarse calibration is refused outside initialization mode",
                  !Rtc::coarse_calibrate(true, RtcCoarseCalibration{false, 4}));

    RtcReading r{};
    (void)Rtc::read(r);
    bench.verdict("a smooth setting goes in with the calendar running",
                  Rtc::calibrate(RtcCalibration{.minus = 8}));
    bench.verdict("and RECALPF clears within three ck_apre periods", wait_recalibration());

    bench.verdict("initialization mode opens", Rtc::enter_init());
    bench.verdict("with RTC_CALR non-zero the coarse calibrator is refused",
                  !Rtc::coarse_calibrate(true, RtcCoarseCalibration{false, 4}));
    // THE CALENDAR IS STOPPED IN HERE, and ck_apre with it, so the flag a
    // CALR write raises never falls: the smooth calibrator cannot be
    // written twice in initialization mode. Measured, not deduced.
    const bool wrote_in_init = Rtc::calibrate(RtcCalibration{});
    const bool cleared_in_init = wait_recalibration(200);
    const bool cleared_running = Rtc::exit_init() && wait_recalibration(200);
    bench.verdict("a smooth setting can be written with the calendar stopped", wrote_in_init);
    bench.verdict("and RECALPF falls once the calendar runs again", cleared_running);
    bench.verdict("initialization mode opens again", Rtc::enter_init());
    bench.verdict("with the smooth one at zero it is accepted",
                  Rtc::coarse_calibrate(true, RtcCoarseCalibration{true, 7}));
    bench.verdict("DCE is set and RTC_CALIBR holds the setting",
                  Rtc::coarse_calibration_enabled() && Rtc::coarse_calibration().negative &&
                      Rtc::coarse_calibration().steps == 7);
    bench.verdict("and now the SMOOTH one is refused", !Rtc::calibrate(RtcCalibration{}));
    print(serial, "  DC 7 negative is ", rtc_coarse_calibration_ppb(RtcCoarseCalibration{true, 7}),
          " ppb, DC 31 positive is ",
          rtc_coarse_calibration_ppb(RtcCoarseCalibration{false, 31}), " ppb", crlf);
    print(serial, "  RECALPF after an RTC_CALR write with the calendar STOPPED: ",
          cleared_in_init ? "clears" : "stands", "; with it running: ",
          cleared_running ? "clears" : "stands", crlf);

    // The PREDIV_A caution, staged by narrowing the asynchronous prescaler.
    bench.verdict("the coarse calibrator is turned off", Rtc::coarse_calibrate(false));
    (void)Rtc::set_prescalers(RtcPrescalers{3, 8191});
    bench.verdict("under PREDIV_A = 3 it is refused (17.3.10's caution)",
                  !Rtc::coarse_calibrate(true, RtcCoarseCalibration{false, 4}));
    (void)Rtc::set_prescalers(RtcPrescalers{});
    bench.verdict("initialization mode closes", Rtc::exit_init());
    bench.verdict("the smooth calibrator is writable again", Rtc::calibrate(RtcCalibration{}));
    (void)Rtc::init(RtcPrescalers{}, r.time);
}

// =============================================================================
// k - the sub-second register and a shift
// =============================================================================
/// Time `changes` transitions of the calendar's seconds field across a
/// shift issued right after the one that opens the window.
///
/// ONE FOR A DELAY AND TWO FOR AN ADVANCE, and the asymmetry is the
/// register's: SUBFS only pushes the next update back, while ADD1S bumps
/// the calendar THE INSTANT the shift lands and then pushes the update
/// back as well. So a delayed clock shows one long second and an advanced
/// one shows two seconds inside one and a half.
int32_t weigh_shift(bool add1s, uint16_t subfs, uint8_t changes) {
    uint64_t before = 0;
    if (!wait_calendar_second(before)) {
        return INT32_MIN;
    }
    if (!Rtc::shift(add1s, subfs)) {
        return INT32_MIN;
    }
    uint64_t after = 0;
    for (uint8_t i = 0; i < changes; ++i) {
        if (!wait_calendar_second(after)) {
            return INT32_MIN;
        }
    }
    // The shift takes up to a second of RTCCLK to land; SHPF is the
    // completion, and the second it lands in is the one just measured.
    const uint32_t started = Ticker::ticks();
    while (Rtc::shift_pending() && Ticker::ticks() - started < 2000u) {
    }
    return static_cast<int32_t>((after - before) / (SysClock::hz / 1000u));
}

void tk_shift() {
    const uint16_t sync = Rtc::prescalers().sync;
    const uint16_t s0 = Rtc::subsecond();
    brio::spin_us<Ruler>(20'000);
    const uint16_t s1 = Rtc::subsecond();
    print(serial, "  RTC_SSR read ", s0, " then ", s1, " twenty milliseconds later (PREDIV_S ",
          sync, ")", crlf);
    bench.verdict("the sub-second counter counts DOWN and stays inside PREDIV_S",
                  s0 <= sync && s1 <= sync && s1 != s0);
    bench.verdict("no shift is pending", !Rtc::shift_pending());

    const uint16_t half = static_cast<uint16_t>((sync + 1u) / 2u);
    const int32_t delayed = weigh_shift(false, half, 1);
    const int32_t advanced = weigh_shift(true, half, 2);
    print(serial, "  SUBFS alone: one calendar second took ", delayed,
          " ms. ADD1S with it: two took ", advanced, " ms", crlf);
    bench.verdict("SUBFS alone DELAYS the clock by half a second: the second it lands "
                  "in is 1500 ms long",
                  delayed > 1420 && delayed < 1580);
    bench.verdict("ADD1S with the same SUBFS ADVANCES it by half: two seconds inside 1500 ms",
                  advanced > 1420 && advanced < 1580);
    bench.verdict("a SUBFS past the fifteen-bit field is refused", !Rtc::shift(false, 0x8000u));
    bench.verdict("and the shift has completed", !Rtc::shift_pending());
}

// =============================================================================
// l - the twenty backup registers
// =============================================================================
void tl_backup() {
    print(serial, "  this part has ", Rtc::backup_count, " backup registers", crlf);
    bench.verdict("the header's own count is twenty", Rtc::backup_count == 20);

    bool all_back = true;
    for (uint8_t i = 0; i < Rtc::backup_count; ++i) {
        all_back = all_back && Rtc::backup(i, 0xA5000000u | i);
    }
    for (uint8_t i = 0; i < Rtc::backup_count; ++i) {
        all_back = all_back && Rtc::backup(i) == (0xA5000000u | i);
    }
    bench.verdict("every one of them holds a word of its own", all_back);
    bench.verdict("an index past the end is refused, both ways",
                  !Rtc::backup(Rtc::backup_count, 0u) && Rtc::backup(Rtc::backup_count) == 0u);

    // The key does not cover them; DBP does.
    Rtc::lock();
    const bool key_free = Rtc::backup(1, 0x11223344u) && Rtc::backup(1) == 0x11223344u;
    bench.verdict("the RTC's own key does NOT cover the backup registers", key_free);
    (void)RtcDomain::unlock(false);
    (void)Rtc::backup(1, 0x55667788u);
    const bool dbp_covers = Rtc::backup(1) == 0x11223344u;
    (void)RtcDomain::unlock(true);
    bench.verdict("but DBP does", dbp_covers);
    (void)Rtc::backup(1, 0xA5000001u);
    bench.verdict("and the word is what it was", Rtc::backup(1) == 0xA5000001u);
}

// =============================================================================
// o - the short calibration windows, the alarm masks, the output's two options
// =============================================================================

/// Set the calendar to `start`, arm alarm A as `a`, and say whether it
/// fired within `ms` - the handler's own count, its flag cleared after.
bool alarm_fires(const RtcDateTime& start, const RtcAlarm& a, uint32_t ms) {
    Rtc::clear_alarm(RtcAlarmId::a);
    if (!Rtc::init(Rtc::prescalers(), start)) {
        return false;
    }
    alarm_count = 0;
    if (!Rtc::set_alarm(RtcAlarmId::a, a)) {
        return false;
    }
    const uint32_t t0 = Ticker::ticks();
    while (alarm_count == 0u && Ticker::ticks() - t0 < ms) {
    }
    const bool fired = alarm_count != 0u;
    Rtc::clear_alarm(RtcAlarmId::a);
    return fired;
}

/// Ticks from now until RTC_AF1 reads `level`, at most `budget` cycles.
uint32_t pad_reaches(bool level, uint32_t budget) {
    const uint32_t c0 = Ticker::cycles();
    while (RtcPad::read() != level) {
        if (Ticker::cycles() - c0 > budget) {
            return budget;
        }
    }
    return Ticker::cycles() - c0;
}

void to_windows_masks_output() {
    bench.verdict("the domain runs the reset prescalers (set if found otherwise)",
                  default_prescalers());
    // --- THE 8- AND 16-SECOND CALIBRATION CYCLES (17.3.11: CALW8 and
    // CALW16 shorten the cycle and stick CALM's low bits at zero), each
    // weighed over one cycle of its own length against the core clock.
    const int32_t base = weigh_calibration(RtcCalibration{}, 2);
    const int32_t m8 = weigh_calibration(
        RtcCalibration{.minus = 256, .window = RtcCalibrationWindow::seconds8}, 8);
    const int32_t p8 = weigh_calibration(
        RtcCalibration{.plus = true, .window = RtcCalibrationWindow::seconds8}, 8);
    const int32_t m16 = weigh_calibration(
        RtcCalibration{.minus = 256, .window = RtcCalibrationWindow::seconds16}, 16);
    const int32_t p16 = weigh_calibration(
        RtcCalibration{.plus = true, .window = RtcCalibrationWindow::seconds16}, 16);
    (void)Rtc::calibrate(RtcCalibration{});
    print(serial, "  the calendar's second in ppm: ", base, " uncalibrated; the 8-second "
          "cycle with CALM 256 ", m8, ", with CALP ", p8, "; the 16-second cycle ", m16,
          " and ", p16, crlf);
    // 17.3.11's formula in the 32-second cycle: CALM 256 is -244 ppm, CALP
    // +488 (letter i measures both). A shorter cycle with the same register
    // value: the bound is letter i's, 30 ppm either way of that figure, so
    // the verdict says whether the short cycles keep the 32-second scale.
    bench.verdict("THE SHORT CYCLES KEEP THE SCALE: CALM 256 is -244 ppm and CALP +488 "
                  "ppm in the 8- and the 16-second cycle too, each weighed over one cycle",
                  base - m8 > 214 && base - m8 < 274 && p8 - base > 458 && p8 - base < 518 &&
                      base - m16 > 214 && base - m16 < 274 && p16 - base > 458 &&
                      p16 - base < 518);

    // --- CALP REFUSED UNDER PREDIV_A 3 (17.3.11): the prescalers moved to
    // PREDIV_A 2 (PREDIV_S 10922: still a second, 3 x 10923 = 32769) for
    // the question, then back.
    RtcReading kept{};
    const bool narrowed = Rtc::read(kept) && Rtc::init(RtcPrescalers{2, 10922}, kept.time);
    const bool calp_refused = !Rtc::calibrate(RtcCalibration{.plus = true});
    const bool calm_taken = Rtc::calibrate(RtcCalibration{.minus = 8});
    (void)Rtc::calibrate(RtcCalibration{});
    const bool restored = default_prescalers();
    bench.verdict("CALP IS REFUSED while PREDIV_A is under 3 - the bit the silicon "
                  "would drop in silence - and CALM is not",
                  narrowed && calp_refused && calm_taken && restored);

    // --- THE ALARM MASKS a seconds-only match leaves untried, each staged
    // by setting the calendar three seconds short of its match, with a
    // control one unit away that must stay silent: the hour, the date and
    // the weekday (WDSEL).
    RtcAlarm hour{};
    hour.hour = 10;
    hour.mask_hours = false;
    hour.mask_minutes = false;
    hour.mask_seconds = false;
    RtcAlarm hour_no = hour;
    hour_no.hour = 11;
    const RtcDateTime before_ten{9, 59, 57, 14, 10, 26, 3};
    const bool h_yes = alarm_fires(before_ten, hour, 4500);
    const bool h_no = alarm_fires(before_ten, hour_no, 4500);

    RtcAlarm date{};
    date.day = 15;
    date.mask_date = false;
    date.mask_hours = false;
    date.mask_minutes = false;
    date.mask_seconds = false;
    RtcAlarm date_no = date;
    date_no.day = 16;
    const RtcDateTime before_midnight{23, 59, 57, 14, 10, 26, 3};
    const bool d_yes = alarm_fires(before_midnight, date, 4500);
    const bool d_no = alarm_fires(before_midnight, date_no, 4500);

    RtcAlarm wday = date;
    wday.weekday_select = true;
    wday.day = 4;
    RtcAlarm wday_no = wday;
    wday_no.day = 5;
    const bool w_yes = alarm_fires(before_midnight, wday, 4500);
    const bool w_no = alarm_fires(before_midnight, wday_no, 4500);
    print(serial, "  alarm A three seconds short of its match: the hour ", h_yes ? "fired" : "SILENT",
          " (the next hour ", h_no ? "FIRED" : "silent", "), the date ", d_yes ? "fired" : "SILENT",
          " (the next date ", d_no ? "FIRED" : "silent", "), the weekday ",
          w_yes ? "fired" : "SILENT", " (the next weekday ", w_no ? "FIRED" : "silent", ")",
          crlf);
    bench.verdict("THE HOUR, DATE AND WEEKDAY MATCHES: each fires on its own match and "
                  "not on its neighbour's",
                  h_yes && !h_no && d_yes && !d_no && w_yes && !w_no);

    // --- THE ALARM OUTPUT'S POLARITY AND TYPE, on the wake-up flag as
    // letter m does: POL = 1 inverts it, and in open drain the high level
    // is the BOARD's - the pad rises only as fast as what pulls it.
    RtcPad::input();   // the pad's input buffer, which the reads below need
    (void)Rtc::set_wakeup(RtcWakeupClock::ck_spre, 0, false);
    Rtc::alarm_output(RtcOutput::wakeup, true, true);
    brio::spin_us<Ruler>(50'000);
    Rtc::clear_flags(RtcFlag::wakeup);
    brio::spin_us<Ruler>(20'000);
    const bool inv_high_clear = RtcPad::read();
    const bool inv_came = wait_flag(RtcFlag::wakeup, 1500);
    brio::spin_us<Ruler>(1'000);
    const bool inv_low_set = inv_came && !RtcPad::read();
    // Push-pull and open drain, POL = 0, the rise timed from the flag over a
    // 10 ms window (pad_reaches() answers the window when the pad never read
    // high inside it).
    uint32_t rise[2] = {};
    bool came[2] = {};
    for (uint8_t k = 0; k < 2u; ++k) {
        const bool push_pull = k == 0u;
        Rtc::alarm_output(RtcOutput::wakeup, false, push_pull);
        Rtc::clear_flags(RtcFlag::wakeup);
        brio::spin_us<Ruler>(20'000);
        came[k] = wait_flag(RtcFlag::wakeup, 1500);
        rise[k] = came[k] ? pad_reaches(true, SysClock::hz / 100u) : SysClock::hz / 100u;
    }
    Rtc::alarm_output(RtcOutput::off);
    Rtc::clear_wakeup();
    constexpr uint32_t cyc_us = SysClock::hz / 1'000'000u;
    print(serial, "  POL = 1: the pad ", inv_high_clear ? "high" : "low", " with WUTF clear, ",
          inv_low_set ? "low" : "high", " with it set; POL = 0, the pad high ",
          rise[0] / cyc_us, " us after the flag in push-pull and ", rise[1] / cyc_us,
          " us in open drain", crlf);
    bench.verdict("POL = 1 inverts the alarm output", inv_high_clear && inv_low_set);
    // THE BOUNDS. Push-pull drives the pad: high within 5 us of the flag
    // (the flag's poll and the pad's poll, a few hundred cycles). Open drain
    // drives it low only, so after the flag it is high no sooner than what
    // pulls it lifts it: later than ten push-pull rises and 20 us - a driven
    // pad would read high as fast as push-pull's and fail here. Where the
    // board pulls the pad up (rtc_pad_pulled_up) the rise must also come
    // inside the 10 ms window; on the black pill nothing pulls it high
    // enough, and the window running out is the reading.
    const bool not_driven = came[0] && came[1] && rise[0] < 5u * cyc_us && rise[1] > 10u * rise[0] + 20u * cyc_us;
    if constexpr (rtc_pad_pulled_up) {
        bench.verdict("OPEN DRAIN: the high level is not driven - the pad rises at the pace "
                      "of the board's pull-up, where push-pull is high at once",
                      not_driven && rise[1] < SysClock::hz / 100u);
    } else {
        print(serial, "  (this board hangs only its LED on the pad: the open-drain high ",
              rise[1] < SysClock::hz / 100u ? "came" : "did not come", " within the 10 ms window)", crlf);
        bench.verdict("OPEN DRAIN: the high level is not driven - with nothing pulling the pad up, it is "
                      "not high within ten push-pull rises and 20 us, where push-pull is high at once",
                      not_driven);
    }
}

// =============================================================================
// m - the RTC_OUT pad
// =============================================================================
/// Count rising edges on RTC_AF1's own input register over `ms`, and give
/// back the cycles the window really lasted.
uint32_t count_pad_edges(uint32_t ms, uint32_t& cycles) {
    uint32_t edges = 0;
    bool last = RtcPad::read();
    const uint64_t t0 = cycles_now();
    const uint32_t started = Ticker::ticks();
    while (Ticker::ticks() - started < ms) {
        const bool now = RtcPad::read();
        if (now && !last) {
            ++edges;
        }
        last = now;
    }
    cycles = static_cast<uint32_t>(cycles_now() - t0);
    return edges;
}

/// Count rising edges on RTC_AF1 between two RTC_SSR reloads - one
/// calendar second. False when no second closed inside 2.5 s.
bool count_pad_edges_in_second(uint32_t& edges) {
    edges = 0;
    const uint32_t started = Ticker::ticks();
    uint16_t prev = Rtc::subsecond();
    bool last = RtcPad::read();
    bool open = false;
    while (Ticker::ticks() - started < 2500u) {
        const uint16_t ss = Rtc::subsecond();
        const bool now = RtcPad::read();
        if (ss > prev) {   // a reload: the counter counts DOWN
            if (open) {
                return true;
            }
            open = true;
        } else if (open && now && !last) {
            ++edges;
        }
        prev = ss;
        last = now;
    }
    return false;
}

void tm_output() {
    bench.verdict("the domain runs the reset prescalers (set if found otherwise)",
                  default_prescalers());
    // The crystal, before the pad is asked to do anything (ES0287 2.2.10).
    uint32_t quiet_cycles = 0;
    const bool quiet = measure_seconds(2, quiet_cycles);
    const int32_t quiet_ppm = quiet ? ppm_of(quiet_cycles, 2ULL * SysClock::hz) : 0;

    RtcPad::input();
    print(serial, "  RTC_AF1 through the GPIO's input register reads ", RtcPad::read() ? 1u : 0u,
          crlf);

    // The refusal at any other PREDIV_A is the driver's own check and is
    // not staged here: the domain runs the reset prescalers.
    bench.verdict("the 512 Hz output is taken with PREDIV_A at 127",
                  Rtc::prescalers().async == 127u &&
                      Rtc::calibration_output(true, RtcCalibOutput::hz512));
    uint32_t window = 0;
    const uint32_t fast = count_pad_edges(1000, window);
    const uint32_t fast_hz = static_cast<uint32_t>(
        (static_cast<uint64_t>(fast) * SysClock::hz) / (window == 0u ? 1u : window));
    // The rate against the core is printed: it carries the two crystals,
    // and the ST-LINK's has no stated tolerance. What is judged is the
    // count in one CALENDAR second, derived: the output is RTCCLK / 64 at
    // PREDIV_A 0x7F (RM0390 22.3.14) and the second is RTCCLK / 32768,
    // so a second holds exactly 512 of its periods; each end of the
    // second is seen within a polling turn of RTC_SSR (under a
    // microsecond against a 1953 us period), which can add or lose the
    // one edge that falls inside it: 511..513. Rising edges, as that
    // section advises (the falling ones jitter).
    print(serial, "  RTC_CALIB counted ", fast, " rising edges in ", window, " cycles = ", fast_hz,
          " Hz against the core (512 due)", crlf);
    uint32_t in_second = 0;
    const bool second_seen = count_pad_edges_in_second(in_second);
    print(serial, "  and ", in_second, " rising edges in one calendar second (511..513 due)",
          crlf);
    bench.verdict("and it is 512 Hz on the pad: 512 rising edges in a calendar second, to "
                  "the one edge a polling turn can catch at either end",
                  second_seen && in_second >= 511u && in_second <= 513u);

    bench.verdict("the 1 Hz output takes PREDIV_S ending in 0xFF",
                  Rtc::calibration_output(true, RtcCalibOutput::hz1));
    // The window opens on a rising edge, so it holds the edges at 1, 2, 3
    // and 4 s and closes 0.2 s before the fifth: four, whatever the phase
    // the output had (the crystal and the 1 ms tick move the edges by
    // microseconds against 200 ms). Opened anywhere, 4.2 s holds four or
    // five.
    bool level = RtcPad::read();
    const bool edge_seen = brio::wait_ticks<P>(
        [&] {
            const bool now = RtcPad::read();
            const bool rose = now && !level;
            level = now;
            return rose;
        },
        1500);
    const uint32_t slow = edge_seen ? count_pad_edges(4200, window) : 0u;
    print(serial, "  and at COSEL = 1, ", slow, " edges in the 4.2 s after a rising edge (4 due)",
          crlf);
    bench.verdict("which is the calendar's own second on a pin", slow == 4u);

    bench.verdict("the output turns off", Rtc::calibration_output(false) &&
                                              !Rtc::calibration_output());

    // The alarm output: the pad follows the wake-up flag.
    Rtc::alarm_output(RtcOutput::wakeup, false, true);
    bench.verdict("OSEL reads back as the wake-up output",
                  Rtc::alarm_output() == RtcOutput::wakeup);
    (void)Rtc::set_wakeup(RtcWakeupClock::ck_spre, 0, false);
    brio::spin_us<Ruler>(50'000);
    Rtc::clear_flags(RtcFlag::wakeup);
    brio::spin_us<Ruler>(20'000);
    const bool low_while_clear = !RtcPad::read();
    const bool flag_came = wait_flag(RtcFlag::wakeup, 1500);
    brio::spin_us<Ruler>(1'000);
    const bool high_while_set = flag_came && RtcPad::read();
    print(serial, "  RTC_ALARM on the pad: ", low_while_clear ? "low" : "high",
          " with WUTF clear, ", high_while_set ? "high" : "low", " with it set", crlf);
    bench.verdict("the alarm output follows the flag it was pointed at",
                  low_while_clear && high_while_set);
    Rtc::alarm_output(RtcOutput::off);
    Rtc::clear_wakeup();
    bench.verdict("and it goes back off", Rtc::alarm_output() == RtcOutput::off);

    // The crystal again, after all that toggling.
    uint32_t noisy_cycles = 0;
    const bool noisy = measure_seconds(2, noisy_cycles);
    const int32_t noisy_ppm = noisy ? ppm_of(noisy_cycles, 2ULL * SysClock::hz) : 0;
    print(serial, "  the crystal weighed ", quiet_ppm, " ppm before the pad moved and ", noisy_ppm,
          " ppm after (ES0287 2.2.10)", crlf);
    bench.verdict("the crystal still runs after RTC_AF1 has been driven",
                  quiet && noisy && noisy_ppm > -200 && noisy_ppm < 200);

    Led::output(led_lit_low);   // dark: on the black pill this pad is the LED
}

// =============================================================================
// n - the timestamp on RTC_AF1
// =============================================================================
/// Make a rising edge on RTC_AF1 with nothing attached to it. The pad is
/// driven low while the timestamp is OFF - the one state in which the
/// core certainly owns it - and then released into the RTC, so the edge
/// comes either from the core's own store or from the board's pull-up,
/// whichever owns the pad by then.
void make_pad_edge() {
    Rtc::timestamp_enable(false);
    RtcPad::output(false);
    brio::spin_us<Ruler>(5'000);
    Rtc::timestamp_enable(true, false);   // rising edge
    RtcPad::set();
}

void tn_timestamp() {
    Rtc::clear_flags(RtcFlag::timestamp | RtcFlag::timestamp_overflow);
    Rtc::timestamp_interrupt(false);
    Rtc::timestamp_enable(false);
    bench.verdict("the timestamp is off to start with", !Rtc::timestamp_enabled());

    // Who owns the pad, with the timestamp off and with it on: RM0383's
    // table 25 gives the RTC "TIMESTAMP input floating", and this is what
    // that costs a program that wanted to drive the pin.
    RtcPad::output(false);
    brio::spin_us<Ruler>(2'000);
    const bool core_owns_it_off = !RtcPad::read();
    RtcPad::set();
    brio::spin_us<Ruler>(2'000);
    const bool core_drives_high = RtcPad::read();
    Rtc::timestamp_enable(true, false);
    RtcPad::clear();
    brio::spin_us<Ruler>(20'000);
    const bool core_owns_it_on = !RtcPad::read();
    print(serial, "  with the timestamp off the core drives RTC_AF1 ",
          core_owns_it_off && core_drives_high ? "both ways" : "not at all",
          "; with it on the pad reads ", core_owns_it_on ? "what the core writes" : "HIGH ANYWAY",
          crlf);
    bench.verdict("with no RTC input enabled, RTC_AF1 is an ordinary GPIO",
                  core_owns_it_off && core_drives_high);
    bench.verdict("and with the timestamp enabled the RTC takes the pad (table 25)",
                  !core_owns_it_on);

    // The polled path: with no interrupt, TSF stands and the timestamp
    // registers stay frozen for the reader.
    Rtc::clear_flags(RtcFlag::timestamp | RtcFlag::timestamp_overflow);
    uint64_t made = 0;
    // THE STIMULUS IS THE BOARD'S: with the timestamp on the RTC holds the
    // pad and the GPIO's driver AND pulls no longer reach it (measured: a
    // pull-up set in PUPDR leaves the input reading low), so the only
    // thing that can lift a pad driven low before the enable is what the
    // board hangs on it - a real pull-up on the Nucleo's button pad, a
    // diode's forward drop from the rail through the black pill's LED,
    // which crossed the threshold in 18..29 ms once and never on other
    // runs. So the edge is REPORTED, and the data path judged only when
    // the board made one.
    made = cycles_now();
    make_pad_edge();
    const bool took = wait_flag(RtcFlag::timestamp, 500);
    print(serial, "  the board's pull on RTC_AF1 ", took ? "made the edge" :
          "did NOT lift the pad within 500 ms - this board hangs only its LED on it, and the "
          "data path below is not judged", crlf);
    if (took) {
        bench.verdict("an edge on RTC_AF1 raises TSF with no wire on the board", took);
        const uint32_t latency = static_cast<uint32_t>(cycles_now() - made);
        const RtcReading ts = Rtc::timestamp();
        RtcReading now{};
        (void)Rtc::read(now);
        print(serial, "  the timestamp reads ", ts.time.hour, ":", ts.time.minute, ":",
              ts.time.second, " ss ", ts.subsecond, ", the calendar ", now.time.hour, ":",
              now.time.minute, ":", now.time.second, "; the flag came ",
              latency / (SysClock::hz / 1000u), " ms after the pad was released", crlf);
        bench.verdict("the frozen registers carry the calendar the event happened at",
                      ts.time.second == now.time.second ||
                          ts.time.second == static_cast<uint8_t>((now.time.second + 59u) % 60u));
        bench.verdict("and its sub-second is inside PREDIV_S",
                      ts.subsecond <= Rtc::prescalers().sync);
    }

    // A second event while TSF stands is an overflow.
    if (took) {
        make_pad_edge();
        const bool overflowed = wait_flag(RtcFlag::timestamp_overflow, 500);
        bench.verdict("a second event while TSF stands raises TSOVF", overflowed);
    }

    // And the interrupt path, where the flag is cleared for you: the
    // handler has to take the reading BEFORE the ISR body runs.
    Rtc::clear_flags(RtcFlag::timestamp | RtcFlag::timestamp_overflow);
    stamp_count = 0;
    Rtc::timestamp_interrupt(true);
    bench.verdict("TSIE is on and the shared EXTI line is open",
                  Rtc::wake_line_is_open(Rtc::tamper_stamp_exti_line));
    make_pad_edge();
    const uint32_t started = Ticker::ticks();
    while (stamp_count == 0u && Ticker::ticks() - started < 500u) {
    }
    const bool served = stamp_count != 0u;
    const RtcReading kept = stamp_reading;
    const RtcReading after = Rtc::timestamp();
    if (took) {
        bench.verdict("the handler serves the timestamp", served &&
                                                              (stamp_served & RtcFlag::timestamp) != 0u);
        print(serial, "  the handler kept ", kept.time.hour, ":", kept.time.minute, ":",
              kept.time.second, "; the registers read ", after.time.hour, ":", after.time.minute,
              ":", after.time.second, " once the flag was cleared", crlf);
        bench.verdict("what it read before clearing the flag is a time", served && kept.time.month >= 1u);
    }
    bench.verdict("and the registers are EMPTY after the clear: TSF is what freezes them",
                  after.time.hour == 0u && after.time.minute == 0u && after.time.second == 0u &&
                      after.subsecond == 0u);

    Rtc::timestamp_interrupt(false);
    Rtc::timestamp_enable(false);
    Rtc::clear_flags(RtcFlag::timestamp | RtcFlag::timestamp_overflow);
    bench.verdict("the timestamp goes off and its flags with it",
                  !Rtc::timestamp_enabled() && !Rtc::flag(RtcFlag::timestamp) &&
                      !Rtc::flag(RtcFlag::timestamp_overflow));
    Led::output(led_lit_low);   // dark
}

// =============================================================================
// v - the backup registers across a reset (outside z)
// =============================================================================
constexpr uint32_t token_magic = 0x5F4B4231u;

void tv_survival() {
    const uint32_t magic = Rtc::backup(0);
    if (magic != token_magic) {
        for (uint8_t i = 0; i < Rtc::backup_count; ++i) {
            (void)Rtc::backup(i, 0x0BADC0DEu + i);
        }
        (void)Rtc::backup(0, token_magic);
        print(serial, "  leg 1: the token is written. Re-flash this same image and run v "
                      "again - the flash ends in a system reset, which the backup domain "
                      "does not see.", crlf);
        bench.verdict("the token went in", Rtc::backup(0) == token_magic);
        return;
    }
    bool intact = true;
    for (uint8_t i = 1; i < Rtc::backup_count; ++i) {
        intact = intact && Rtc::backup(i) == 0x0BADC0DEu + i;
    }
    print(serial, "  leg 2: the token survived, and so did ", Rtc::backup_count - 1u,
          " words behind it", crlf);
    bench.verdict("the backup registers came through a system reset intact", intact);
    bench.verdict("and the calendar with them", Rtc::calendar_set());
    (void)Rtc::backup(0, 0u);
    print(serial, "  the token is cleared: the next v starts leg 1 again", crlf);
}

// =============================================================================
// w - the erase: a real tamper (outside z)
// =============================================================================
void tw_tamper() {
    print(serial, "  this letter SPENDS the twenty backup registers", crlf);
    for (uint8_t i = 0; i < Rtc::backup_count; ++i) {
        (void)Rtc::backup(i, 0xC0FFEE00u + i);
    }
    bench.verdict("the registers carry a token to lose", Rtc::backup(3) == 0xC0FFEE03u);

    RtcPad::input();
    print(serial, "  RTC_AF1 floats ", RtcPad::read() ? "high" : "low", " on this board", crlf);

    Rtc::clear_flags(RtcFlag::tamper);
    (void)Rtc::tamper_disarm(1);
    bench.verdict("the block's mode is writable while nothing is armed",
                  Rtc::tamper_config(TamperConfig{TamperFilter::samples2, TamperSampling::div256,
                                                  TamperPrecharge::cycles8, true}));
    Rtc::timestamp_on_tamper(true);
    Rtc::tamper_interrupt(true);
    stamp_count = 0;

    // The filtered detector precharges the pad through the internal
    // pull-up and samples it at TAMPFREQ, so "staying high" fires after
    // two samples with nothing attached at all.
    const uint64_t armed_at = cycles_now();
    bench.verdict("tamper 1 arms", Rtc::tamper_arm(TamperInput{
                                       1, TamperTrigger::high_level_or_falling_edge}));
    bench.verdict("and the mode is refused while it is armed",
                  !Rtc::tamper_config(TamperConfig{}));
    const bool fired = wait_flag(RtcFlag::tamper1, 2000) || stamp_count != 0u;
    if (fired) {
        const uint32_t latency = static_cast<uint32_t>(stamp_at - armed_at);
        print(serial, "  the tamper fired ", latency / (SysClock::hz / 1000u),
              " ms after arming (two samples at 128 Hz is 16 ms)", crlf);
    }
    bench.verdict("a filtered high level fires the tamper with nothing on the pad", fired);
    bench.verdict("and the twenty backup registers are gone",
                  Rtc::backup(0) == 0u && Rtc::backup(19) == 0u);
    bench.verdict("TAMPTS filled the timestamp registers", Rtc::flag(RtcFlag::timestamp));
    const RtcReading ts = Rtc::timestamp();
    print(serial, "  the tamper's timestamp reads ", ts.time.hour, ":", ts.time.minute, ":",
          ts.time.second, crlf);

    Rtc::tamper_interrupt(false);
    Rtc::timestamp_on_tamper(false);
    bench.verdict("the input disarms", Rtc::tamper_disarm(1));
    Rtc::clear_flags(RtcFlag::all);
    bench.verdict("and every flag is down", (Rtc::status() & RtcFlag::all) == 0u);
    Led::output(led_lit_low);   // dark
}

// =============================================================================
// x - the 1 Hz left on the pad, for a human (outside z)
// =============================================================================
void tx_show() {
    RtcPad::input();
    const bool on = Rtc::calibration_output(true, RtcCalibOutput::hz1);
    print(serial, "  RTC_CALIB is on at 1 Hz on RTC_AF1 - the LED on a black pill. "
                  "Any other letter takes the pad back.", crlf);
    bench.verdict("the 1 Hz output is on", on && Rtc::calibration_output());
}

void banner() {
    print(serial, crlf,
          "test_stm32f4_rtc - the RTC and the backup domain, weighed on SysTick", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
#if defined(STM32F446xx)
extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Serial::isr(); }
#else
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

extern "C" void RTC_Alarm_IRQHandler() {
    const uint32_t served = brio::Rtc::alarm_isr();
    if (served != 0u) {
        alarm_at = cycles_now();
        alarm_served = served;
        alarm_count = alarm_count + 1u;
    }
}
extern "C" void RTC_WKUP_IRQHandler() {
    const uint32_t served = brio::Rtc::wakeup_isr();
    if (served != 0u) {
        wakeup_at = cycles_now();
        wakeup_served = served;
        wakeup_count = wakeup_count + 1u;
    }
}
extern "C" void TAMP_STAMP_IRQHandler() {
    // THE TIMESTAMP REGISTERS ARE FROZEN ONLY WHILE TSF STANDS (17.6.13:
    // "it is cleared when TSF bit is reset"), and the ISR body's first
    // act is to clear the flags it serves - so a handler that means to
    // keep the reading takes it FIRST. Measured: read afterwards, it is
    // all zeros.
    const brio::RtcReading ts = brio::Rtc::timestamp();
    const uint32_t served = brio::Rtc::tamper_stamp_isr();
    if (served != 0u) {
        stamp_at = cycles_now();
        stamp_served = served;
        stamp_reading = ts;
        stamp_count = stamp_count + 1u;
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // every Cortex-M4F here implements CYCCNT (DWT_CTRL.NOCYCCNT reads 0)
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    Led::output(led_lit_low);   // dark
    brio::enable_interrupts();

    const bool domain_ok = bring_up(brio::RtcClockSource::lse);
    arm_vectors();

    bench.letter('a', "the domain and its two locks", ta_domain);
    bench.letter('b', "the LSE crystal: the start-up and the frequency", tb_lse);
    bench.letter('c', "the LSI weighed (and two domain resets)", tc_lsi);
    bench.letter('d', "the calendar, BCD both ways and four boundaries", td_calendar);
    bench.letter('e', "the shadow registers against BYPSHAD", te_shadow);
    bench.letter('f', "both alarms, the latency and the sub-second match", tf_alarms);
    bench.letter('g', "the wake-up timer on three clocks", tg_wakeup);
    bench.letter('h', "ES0287 2.8.4 staged: consecutive initializations", th_init_erratum);
    bench.letter('i', "smooth calibration, measured", ti_calibration);
    bench.letter('j', "coarse calibration and the interlock", tj_coarse);
    bench.letter('k', "the sub-second register and a shift", tk_shift);
    bench.letter('l', "the twenty backup registers", tl_backup);
    bench.letter('m', "the RTC_OUT pad: the outputs counted", tm_output);
    bench.letter('n', "the timestamp on RTC_AF1", tn_timestamp);
    bench.letter('o', "the short calibration cycles, the alarm masks, the output's options",
                 to_windows_masks_output);
    bench.letter('v', "the backup registers across a reset", tv_survival, false);
    bench.letter('w', "THE ERASE: a real tamper", tw_tamper, false);
    bench.letter('x', "the 1 Hz left on the pad", tx_show, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL" : "FAILED",
                    " tick=", tick_ok ? "SysTick" : "FAILED",
                    " rtc=", domain_ok ? "LSE" : "FAILED", brio::crlf);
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
