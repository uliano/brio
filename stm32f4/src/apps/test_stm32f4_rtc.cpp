// test_stm32f4_rtc - the reference bench suite of the STM32F4's BACKUP
// DOMAIN: RtcDomain of stm32f4/rtc.hpp, which is PWR_CR.DBP, RCC_BDCR and
// the 32.768 kHz crystal behind them. The RTC that lives in the domain is
// a block of its own version and has a suite of its own, test_st_rtc_v2.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. Every frequency here is a ratio against HCLK, which
// comes from the board's HSE through the PLL. The instrument is RTC_SSR:
// it counts down at ck_apre and reloads at each calendar update, so a
// polling loop catches the 1 Hz edge to within its own iteration. The
// calendar therefore runs with BYPSHAD = 1: a shadow copy is refreshed
// only every two RTCCLK cycles.
//
// NO FLASH IS WRITTEN and no option byte is touched.
//
// WHAT IT COSTS THE BOARD: letter c resets the backup domain
// (RCC_BDCR.BDRST) twice, because RTCSEL is one-way and weighing the LSI
// means selecting it. A domain reset wipes the calendar, the prescalers,
// the alarms and the twenty backup registers.
//
// What is exercised, letter by letter:
//   a  the domain: its lock (PWR_CR.DBP) over the backup registers, RTCSEL
//      as a one-way choice, RTCEN
//   b  LSE: how long this board's crystal takes to start, what it
//      measures against the core clock, and the two register rules
//   c  LSI weighed the same way, which costs two domain resets
//
//   v  (by name only) THE SURVIVAL LETTER. Writes a token into the backup
//      registers, and on its next run - after a system reset, which a
//      re-flash of the same image ends with - checks that it came back.
//      Run it twice with the flash in between:
//          brio run <board> v --app test_stm32f4_rtc
//          brio flash <board> test_stm32f4_rtc
//          brio run <board> v --app test_stm32f4_rtc
//
// build: boards = f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "stm32f4/clock.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/pwr.hpp"
#include "stm32f4/rtc.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/usart.hpp"
#include "util/print.hpp"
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

using Serial = Uart<console_instance, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

// The nominal crystal: the board file's fact, not the driver's.
constexpr uint32_t lse_nominal_hz = 32768;

// ---------------------------------------------------------------------------
// The ruler: a 64-bit SysTick stamp, whole milliseconds from the kernel
// tick and the rest from VAL.
// ---------------------------------------------------------------------------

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
    // RTC_CR is outside a system reset: an output left on RTC_AF1 by the
    // program before this one is still there, and a toggling PC13 disturbs
    // the LSE this suite weighs (ES0287 2.2.10).
    (void)Rtc::calibration_output(false);
    (void)Rtc::alarm_output(RtcOutput::off);
    if (!Rtc::calendar_set() && !Rtc::init(RtcPrescalers{}, boot_time)) {
        return false;
    }
    return Rtc::wait_sync();
}

// =============================================================================
// a - the domain and its lock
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

    // DBP: the domain's lock, over RCC_BDCR and the backup registers.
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

void banner() {
    print(serial, crlf,
          "test_stm32f4_rtc - the backup domain, weighed on SysTick", crlf);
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

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    Led::output(led_lit_low);   // dark
    brio::enable_interrupts();

    const bool domain_ok = bring_up(brio::RtcClockSource::lse);

    bench.letter('a', "the domain and its lock", ta_domain);
    bench.letter('b', "the LSE crystal: the start-up and the frequency", tb_lse);
    bench.letter('c', "the LSI weighed (and two domain resets)", tc_lsi);
    bench.letter('v', "the backup registers across a reset", tv_survival, false);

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
