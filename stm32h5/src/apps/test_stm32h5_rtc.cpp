// test_stm32h5_rtc - the reference bench suite for the STM32H5's REAL-TIME
// CLOCK, its TAMP block and the backup SRAM (stm32h5/rtc.hpp): the backup
// domain and the LSE, the calendar in its three counting modes, the
// sub-seconds and the shift, both alarms, the wake-up timer, the smooth
// calibration, the calibration output, the timestamp, the write
// protection, the backup registers and the backup SRAM, the domain reset.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The console is USART1 on PA9/PA10. Every time is read
// on the DWT's cycle counter at the board file's 250 MHz from the 8 MHz
// HSE crystal, and every RTC rate comes from the 32.768 kHz LSE crystal: a
// bound on a rate is the two crystals' tolerances, 50 ppm each (the widest
// a commodity crystal's data sheet states over its temperature range; the
// WeAct schematic gives neither), plus the measurement's own ends, stated
// letter by letter. Do not touch PC13 - the user key on the H562 boards,
// the LED on the H523's: on these packages a toggling PC13 disturbs the
// LSE (ES0565 2.2.1, ES0621 2.2.1), and no letter drives the LED. Letter o
// drives PB2 (the H562 boards' LED pad, a free pad on the H523's) with the
// calibration output for a few seconds and leaves it as it found it.
//
// What is exercised, letter by letter:
//   a  the boot story: the domain as this boot found it (RCC_BDCR, RTCSEL,
//      the LSE, INITS, the mode, TAMP's state, the debug freeze bit, the
//      ICSR bits the header calls ALRAWF/ALRBWF), nothing armed that blocks
//      the backup registers
//   l  the LSE: running at the suite's drive, the refusals of
//      Rcc::lse_enable() (another drive, a cast-in 00, the bypass over a
//      running crystal), and its rate against the HSE-PLL core clock over
//      32768 periods (stm32h5/clock.hpp's LseRuler)
//   c  the BCD calendar: set and read through the shadows, a leap day, a
//      month and a year rolling over, the 1 Hz edge's period, the costs of
//      a read and of entering and leaving initialization mode
//   b  the binary and mixed modes: the 32-bit counter from 0xFFFFFFFF, its
//      rate, a binary alarm's period, SSCLR's programmable period, the
//      mixed calendar's second every 2^15 ticks, a binary shift
//   s  the BCD sub-seconds: the shift delaying and advancing the clock and
//      its refusals, ADD1H/SUB1H, the BKP bit, REFCKON's refusals
//   r  both alarms with sub-second masks, interrupt-stamped against the
//      DWT (A once a second at SS 128, B every 250 ms), an alarm on the
//      seconds field, the flag's automatic clear
//   w  the wake-up timer: RTCCLK/16 periods and the first period's
//      latency, interrupt-stamped; WUTWF's delay; the one-second clock;
//      WUTOCLR's automatic clear; the forbidden setting refused
//   k  the smooth calibration's effect: the RTC's rate over 32768 ticks of
//      8192 Hz with CALR at 0, CALP, and CALM 256 in the 8-second window,
//      the differences against 51.3.16's formula; CALP refused under
//      PREDIV_A < 3
//   o  the calibration output on RTC_OUT2 at PB2, read back through the
//      pad's own input: 512 Hz and 1 Hz against the DWT
//   t  the timestamp on a tamper: internal tamper 5 (the calendar's
//      overflow at 31 December 99 23:59:59) in potential mode, the
//      timestamp it takes, the backup registers blocked while its flag
//      stands and back when cleared, the backup SRAM not blocked; the
//      tamper interrupt
//   p  the write protection: RTC_WPR's keys on CALR and NOT on the alarm
//      registers or TAMP (RM0481 51.3.11's lists), DBP refusing every
//      domain write, everything landing again
//   g  the backup storage without a reset: the 32 registers, the backup
//      SRAM (4 Kbytes on the H562, 2 on the H523), its retention regulator, the monotonic counter,
//      BKBLOCK with and without RPCFG0
//   d  the domain reset, the LSE's clock-security system armed before it
//      (no detection over the healthy crystal, no disarm without one, the
//      reset its way out); RtcDomain::reset() wipes the domain and, DBP set
//      for the pulse, SRAM2 with it (ES0565 2.2.14), returning once the
//      erase is over (the erratum's step 3: SRAMBUSY clear, the verb's
//      length the erase's, a store after it kept); reset_raw(), 2.2.20's
//      sequence, the same; the LSE restarted after
//
//   e  (by name only) the ERASE command, BKERASE: the backup registers
//      erased, the backup SRAM kept while it is not a protected secret.
//      Not in `z`: it also erases SRAM2, the instruction cache's content and
//      the CRC's registers (RM0481 table 569).
//   v  (by name only) A REAL RESET. The letter writes the backup registers
//      and the backup SRAM, notes the calendar and resets the board through
//      Reset::software(); the next boot finds its token in TAMP_BKP0R and
//      judges what survived. Not in `z`: `z` is one console session a tool
//      judges from a single capture. Run it with
//          brio run <board> v --app test_stm32h5_rtc --timeout 30
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <type_traits>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/reset.hpp"
#include "stm32h5/rtc.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

extern "C" uint32_t __bss_end[];   // the linker script's end of .bss

namespace {

using namespace brio;

using P = Stm32h5Platform<>;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

/// The ruler of every span and time-out: the DWT's cycle counter at HCLK.
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

constexpr uint32_t lse_hz = board::lse_hz;
constexpr uint32_t hz = SysClock::hz;

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

/// Cycles of HCLK in `n` periods of the LSE.
constexpr uint32_t rtcclk_cycles(uint32_t n) {
    return static_cast<uint32_t>(static_cast<uint64_t>(n) * hz / lse_hz);
}

/// THE BOUND ON A SPAN MEASURED AGAINST THE LSE, in cycles: the two
/// crystals' 50 ppm each (100 ppm of the span), plus `ends` cycles for the
/// way each end is found. Two kinds of ends below:
///  - a POLLING loop (an RTC register read until it changes): one turn of
///    the loop, a few APB reads, under 100 cycles - 200 for both ends;
///  - an INTERRUPT stamp (the DWT read first thing in the vector): the
///    core's entry latency is fixed, and what varies is the handler of
///    another line at the same priority that may run first (the kernel
///    tick's body, under 64 cycles by test_stm32h5_platform's letter m,
///    plus its entry and exit, about 30) and the flag's crossing from the
///    RTC's clock to the bus's (two PCLK cycles): 200 a stamp, 400 for both.
constexpr uint32_t poll_ends = 200u;
constexpr uint32_t isr_ends = 400u;
constexpr uint32_t span_bound(uint32_t span_cycles, uint32_t ends) {
    return static_cast<uint32_t>(static_cast<uint64_t>(span_cycles) * 100u / 1'000'000u) + ends;
}
bool within(uint32_t measured, uint32_t expected, uint32_t bound) {
    const uint32_t d = measured > expected ? measured - expected : expected - measured;
    return d <= bound;
}

// ---- the vectors' records ---------------------------------------------------

/// The DWT at the entry of each RTC interrupt, per flag, and the body's
/// cost; TAMP's entries and what they served.
struct Series {
    volatile uint32_t t[24];
    volatile uint8_t n;
    void clear() { n = 0; }
};
Series ser_a, ser_b, ser_w;
volatile uint32_t ss_at_a = 0;
volatile uint32_t rtc_isr_entries = 0;
volatile uint32_t rtc_isr_body_max = 0;
volatile uint32_t tamp_isr_entries = 0;
volatile uint32_t tamp_served = 0;

void stamp(Series& s, uint32_t t) {
    const uint8_t n = s.n;
    if (n < 24u) {
        s.t[n] = t;
        s.n = static_cast<uint8_t>(n + 1u);
    }
}

/// Every interval of a series against `expected` cycles within `bound`;
/// prints the extremes. False when fewer than `need` stamps came.
bool judge_series(const char* what, const Series& s, uint8_t need, uint32_t expected, uint32_t bound) {
    const uint8_t n = s.n;
    if (n < need) {
        print(serial, "  ", what, ": ", n, " events, ", need, " needed", crlf);
        return false;
    }
    uint32_t lo = 0xFFFFFFFFu, hi = 0;
    bool ok = true;
    for (uint8_t i = 1; i < n; ++i) {
        const uint32_t d = s.t[i] - s.t[i - 1];
        lo = d < lo ? d : lo;
        hi = d > hi ? d : hi;
        ok = ok && within(d, expected, bound);
    }
    print(serial, "  ", what, ": ", n - 1, " intervals ", lo, "..", hi, " cycles, ", expected, " expected, bound +-",
          bound, crlf);
    return ok;
}

// ---- the domain -------------------------------------------------------------

bool boot_dbp = false;
bool boot_lse_ready = false;
uint32_t boot_bdcr = 0;
uint32_t boot_flags = 0;

/// The suite's domain: DBP, the bank's clock, the backup SRAM's clock, the
/// LSE at the suite's drive, RTCSEL on the LSE (the domain reset first if
/// another source stands), RTCEN. Waits up to 4 s for the crystal.
bool domain_ready() {
    RtcDomain::unlock(true);
    RtcDomain::apb_clock(true);
    BackupSram::clock(true);
    if (RtcDomain::selected() != RtcClockSource::lse && RtcDomain::selected() != RtcClockSource::none &&
        !RtcDomain::reset()) {
        return false;
    }
    if (!Rcc::lse_enable(LseDrive::medium_high)) {
        return false;
    }
    if (!brio::wait_until<Ruler>([] { return Rcc::lse_ready(); }, 4'000'000)) {
        return false;
    }
    if (!RtcDomain::select(RtcClockSource::lse)) {
        return false;
    }
    RtcDomain::enable(true);
    return RtcDomain::enabled();
}

/// Everything a letter may have armed, off: alarms, the wake-up timer, the
/// timestamp, the outputs, the calibration, the internal tampers, the
/// flags; the shadows back on.
void rtc_quiet() {
    Rtc::clear_alarm(RtcAlarmId::a);
    Rtc::clear_alarm(RtcAlarmId::b);
    Rtc::clear_wakeup();
    (void)Rtc::timestamp_enable(false);
    Rtc::timestamp_interrupt(false);
    Rtc::timestamp_on_tamper(false);
    Rtc::timestamp_internal(false);
    Rtc::ssr_underflow_interrupt(false);
    Rtc::alarm_output(RtcAlarmOutput::off);
    (void)Rtc::calibration_output(false);
    (void)Rtc::output2(false);
    if (Rtc::calr() != 0u) {
        (void)Rtc::calibrate(RtcCalibration{});
    }
    for (uint8_t y = 1; y <= 16u; ++y) {
        (void)Tamp::internal_tamper(y, false);
    }
    Tamp::block(false);
    Tamp::clear_flags(TampFlag::all);
    Rtc::clear_flags(RtcFlag::all);
    if constexpr (rtc_shadow_read_sound) {
        Rtc::bypass_shadow(false);
    } else {
        Rtc::bypass_shadow(true);   // ES0621 2.12.2: the shadows are refused here
    }
    ser_a.clear();
    ser_b.clear();
    ser_w.clear();
}

/// The opening of every letter but a and v: the domain ready and quiet, or
/// a failed verdict and false.
bool open_letter() {
    if (!domain_ready()) {
        bench.verdict("the backup domain opens on the LSE crystal (DBP, RTCAPBEN, LSERDY within 4 s, "
                      "RTCSEL, RTCEN)",
                      false);
        return false;
    }
    rtc_quiet();
    return true;
}

constexpr RtcSetup bcd_reset_setup{};   // 127 / 255: 256 Hz ck_apre, 1 Hz
constexpr RtcDateTime noon{.hour = 12, .minute = 0, .second = 0, .day = 1, .month = 6, .year = 26, .weekday = 1};

/// The calendar position in ck_apre ticks within the day: seconds of the day
/// x (PREDIV_S + 1) + (PREDIV_S - SS), signed (SS above PREDIV_S after a
/// shift means "one second less", 51.6.3).
int32_t bcd_position(const RtcReading& r, uint16_t prediv_s) {
    const int32_t secs = static_cast<int32_t>(r.time.hour) * 3600 + static_cast<int32_t>(r.time.minute) * 60 +
                         static_cast<int32_t>(r.time.second);
    return secs * (static_cast<int32_t>(prediv_s) + 1) + static_cast<int32_t>(prediv_s) -
           static_cast<int32_t>(r.subsecond);
}

/// Wait (bypassed shadows, so a tight poll is legal) for the next change of
/// RTC_SSR, and return the DWT and the reading at it.
struct Edge {
    bool ok;
    uint32_t t;
    RtcReading r;
};
Edge next_edge(uint32_t budget_us) {
    Edge e{};
    RtcReading r0{};
    if (!Rtc::read(r0)) {
        return e;
    }
    e.ok = brio::wait_until<Ruler>([&] { return Rtc::read(e.r) && e.r.subsecond != r0.subsecond; }, budget_us);
    e.t = CycleCounter::now();
    return e;
}

void print_time(const RtcDateTime& d) {
    print(serial, d.year, "-", d.month, "-", d.day, " (wd ", d.weekday, ") ", d.hour, ":", d.minute, ":",
          d.second);
}

// =============================================================================
// a - the boot story
// =============================================================================
void ta_boot() {
    RtcDomain::apb_clock(true);
    print(serial, "  at boot: RCC_BDCR ", hex(boot_bdcr), " DBP ", boot_dbp ? 1 : 0, " LSERDY ",
          boot_lse_ready ? 1 : 0, " reset flags ", hex(boot_flags), crlf);
    print(serial, "  now: RTCSEL ", static_cast<uint8_t>(RtcDomain::selected()), " RTCEN ",
          RtcDomain::enabled() ? 1 : 0, " LSEDRV ", Rcc::lse_drive_code(), " ICSR ", hex(Rtc::icsr()), " CR ",
          hex(Rtc::cr()), " PRER ", hex(Rtc::prer()), " CALR ", hex(Rtc::calr()), crlf);
    print(serial, "  TAMP CR1 ", hex(Tamp::config1()), " CR2 ", hex(Tamp::config2()), " CR3 ",
          hex(Tamp::config3()), " SR ", hex(Tamp::status()), " counter ", Tamp::counter(), "; debug freeze ",
          Rtc::debug_freeze() ? 1 : 0, "; backup SRAM ", BackupSram::bytes, " bytes, retained ",
          BackupSram::retained() ? 1 : 0, crlf);
    bench.verdict("a system reset leaves DBP clear (RM0481 10.11.8: the domain is write-protected after "
                  "a reset)",
                  !boot_dbp);
    bench.verdict("no tamper pin is armed (this driver arms none)", !Tamp::any_armed());
    bench.verdict("no tamper flag stands (one would hold the backup registers at 0, 52.7.19)",
                  (Tamp::status() & TampFlag::all) == 0u);
    bench.verdict("the backup register count is the header's 32", Tamp::backup_count == 32u);
    bench.verdict("the LSE's drive is not the forbidden 00 when it runs (ES0565 2.2.17)",
                  !Rcc::lse_enabled() || Rcc::lse_drive_code() != 0u);
    // The ICSR bits the device header calls ALRAWF and ALRBWF, which RM0481
    // 51.6.4 shows reserved: read with both alarms off, printed, not judged.
    if (domain_ready()) {
        Rtc::clear_alarm(RtcAlarmId::a);
        Rtc::clear_alarm(RtcAlarmId::b);
        brio::spin_us<Ruler>(200);   // two RTCCLK cycles and more (51.3.11's note)
        print(serial, "  ICSR bits 1:0 with both alarms off: ", Rtc::icsr() & 3u,
              " (the header's ALRBWF/ALRAWF, reserved in RM0481)", crlf);
    }
}

// =============================================================================
// l - the LSE
// =============================================================================
void tl_lse() {
    if (!open_letter()) {
        return;
    }
    print(serial, "  the LSE was ", boot_lse_ready ? "already running" : "not running", " at this boot; drive ",
          Rcc::lse_drive_code(), ", ", Rcc::lse_mode() == LseMode::crystal ? "crystal" : "bypass", crlf);
    bench.verdict("the LSE runs as a crystal at medium-high drive (code 2)",
                  Rcc::lse_ready() && Rcc::lse_mode() == LseMode::crystal && Rcc::lse_drive_code() == 2u);
    bench.verdict("lse_enable() at the drive in force answers true", Rcc::lse_enable(LseDrive::medium_high));
    bench.verdict("lse_enable() at another drive over a running LSE is refused (11.8.45: written only "
                  "while it is off)",
                  !Rcc::lse_enable(LseDrive::high));
    bench.verdict("a drive code of 0 cast into LseDrive is refused (ES0565 2.2.17)",
                  !Rcc::lse_enable(static_cast<LseDrive>(0)));
    bench.verdict("the digital bypass over a running crystal is refused", !Rcc::lse_enable_bypass());
    bench.verdict("and the LSE still runs at drive 2 after the refusals",
                  Rcc::lse_ready() && Rcc::lse_drive_code() == 2u);
    bench.verdict("the clock-security system cannot be disarmed when it never fired (11.8.45)",
                  !RtcDomain::lse_css(false));

    // 32768 LSE periods (1 s) counted in HCLK cycles, interrupts masked for
    // the span (the kernel's time put back after).
    console_drain();
    const uint32_t cycles = LseRuler::cycles_over(lse_hz);
    Ticker::advance(1000u);
    const uint32_t err = cycles > hz ? cycles - hz : hz - cycles;
    const uint32_t ppm = static_cast<uint32_t>(static_cast<uint64_t>(err) * 1'000'000u / hz);
    print(serial, "  32768 LSE periods = ", cycles, " cycles at ", hz, " Hz nominal: ", cycles >= hz ? "+" : "-",
          ppm, " ppm (the core against the LSE)", crlf);
    // Bound: the two crystals' 50 ppm each; each end found by a polling loop
    // of a few cycles (LseRuler), under 20 cycles together against 250
    // million (0.1 ppm): 101 ppm.
    bench.verdict("the core clock against the LSE: within 101 ppm (two crystals of 50 ppm, the ends' "
                  "polls)",
                  cycles != 0u && ppm <= 101u);
}

// =============================================================================
// c - the BCD calendar
// =============================================================================
void tc_calendar() {
    if (!open_letter()) {
        return;
    }
    // Entering initialization mode, timed: "around 2 RTCCLK cycles"
    // (51.3.11). Bound: the write lands at any phase of RTCCLK, so the two
    // synchronizing edges come 1..2 periods later, plus one period for the
    // flag's way back and one for "around": 1..4 periods.
    console_drain();
    const uint32_t e0 = CycleCounter::now();
    const bool entered = Rtc::enter_init();
    const uint32_t e1 = CycleCounter::now();
    const bool prescaled = Rtc::set_prescalers(bcd_reset_setup.prescalers) && Rtc::set_mode(RtcMode::bcd);
    const RtcDateTime leap_eve{.hour = 23, .minute = 59, .second = 58, .day = 28, .month = 2, .year = 24,
                               .weekday = 3};
    const bool written = Rtc::set_calendar(leap_eve);
    // Leaving, with the wait for RSF: "the counting restarts after 4 RTCCLK
    // clock cycles" and the first copy lands at the next RTCCLK edge after
    // it, plus the phase of the write and the flag's way back: 4..7 periods,
    // one more for the counter's first edge being a copy edge too: <= 8.
    const uint32_t x0 = CycleCounter::now();
    const bool left = Rtc::exit_init();
    const uint32_t x1 = CycleCounter::now();
    print(serial, "  enter_init ", e1 - e0, " cycles (", (e1 - e0) / rtcclk_cycles(1), " RTCCLK), exit_init with RSF ",
          x1 - x0, " cycles; one RTCCLK is ", rtcclk_cycles(1), crlf);
    bench.verdict("initialization mode entered, the prescalers, the mode and the calendar written, left",
                  entered && prescaled && written && left);
    bench.verdict("INITF came within 1..4 RTCCLK periods (51.3.11: around 2)",
                  e1 - e0 >= rtcclk_cycles(1) - poll_ends && e1 - e0 <= rtcclk_cycles(4) + poll_ends);
    if constexpr (rtc_shadow_read_sound) {
        // The bound, from the exit's comment above: 4 + 3 = 7 periods, and
        // one for the counter's first edge, 8.
        bench.verdict("RSF came within 8 RTCCLK periods of leaving", x1 - x0 <= rtcclk_cycles(8) + poll_ends);
        bench.verdict("INITS says the calendar is set, the shadows synchronized, the mode BCD, PRER 127/255",
                      Rtc::calendar_set() && Rtc::synchronized() && Rtc::mode() == RtcMode::bcd &&
                          Rtc::prescalers().async == 127u && Rtc::prescalers().sync == 255u);
    } else {
        // ES0621 2.12.2: the bypass stands, RSF is held clear (51.3.12) and
        // exit_init() does not wait for it. Its bound: the store and the
        // test of BYPSHAD, well under one RTCCLK period (7629 cycles).
        bench.verdict("with the bypass, leaving does not wait for RSF (under one RTCCLK)",
                      x1 - x0 < rtcclk_cycles(1));
        bench.verdict("INITS says the calendar is set, the shadows bypassed, the mode BCD, PRER 127/255",
                      Rtc::calendar_set() && Rtc::bypass_shadow() && Rtc::mode() == RtcMode::bcd &&
                          Rtc::prescalers().async == 127u && Rtc::prescalers().sync == 255u);
    }
    RtcReading r{};
    const bool read_ok = Rtc::read(r);
    print(serial, "  read right after: ");
    print_time(r.time);
    print(serial, " SS ", r.subsecond, crlf);
    bench.verdict(rtc_shadow_read_sound ? "the shadows read back the time just written"
                                        : "the bypassed reading reads back the time just written",
                  read_ok && r.time.hour == 23 && r.time.minute == 59 && r.time.second == 58 && r.time.day == 28 &&
                      r.time.month == 2);
    if constexpr (!rtc_shadow_read_sound) {
        // The refusal: bypass_shadow(false) writes nothing, BYPSHAD still
        // set. (read() with BYPSHAD clear, the domain reset's state, is
        // judged in letter d.)
        Rtc::bypass_shadow(false);
        const bool refused = Rtc::bypass_shadow();
        print(serial, "  shadows (ES0621 2.12.2): bypass_shadow(false) ", refused ? "refused" : "TAKEN", crlf);
        bench.verdict("ES0621 2.12.2: clearing the bypass is refused, BYPSHAD still set", refused);
    }
    bench.verdict("a calendar write outside initialization mode is refused", !Rtc::set_calendar(noon));
    bench.verdict("an impossible date is refused at run time and leaves the calendar running",
                  !Rtc::init(bcd_reset_setup, RtcDateTime{.day = 30, .month = 2, .year = 24}) &&
                      Rtc::calendar_set());

    // The leap day: 2.2 s later, 29 February 24, Thursday, 00:00:00 or :01.
    brio::spin_us<Ruler>(2'200'000);
    const bool synced = Rtc::wait_sync();
    (void)Rtc::read(r);
    print(serial, "  2.2 s later: ");
    print_time(r.time);
    print(serial, crlf);
    bench.verdict("28 Feb 24 23:59:58 rolls to 29 Feb 24, a Thursday (a year divisible by four)",
                  synced && r.time.day == 29 && r.time.month == 2 && r.time.weekday == 4 && r.time.hour == 0 &&
                      r.time.minute == 0 && r.time.second <= 1u);

    const bool init25 = Rtc::init(bcd_reset_setup, RtcDateTime{.hour = 23, .minute = 59, .second = 59, .day = 28,
                                                               .month = 2, .year = 25, .weekday = 5});
    brio::spin_us<Ruler>(1'200'000);
    (void)Rtc::wait_sync();
    (void)Rtc::read(r);
    bench.verdict("28 Feb 25 23:59:59 rolls to 1 Mar 25, a Saturday", init25 && r.time.day == 1 &&
                                                                          r.time.month == 3 && r.time.weekday == 6 &&
                                                                          r.time.year == 25);
    const bool init_ny = Rtc::init(bcd_reset_setup, RtcDateTime{.hour = 23, .minute = 59, .second = 59, .day = 31,
                                                                .month = 12, .year = 24, .weekday = 2});
    brio::spin_us<Ruler>(1'200'000);
    (void)Rtc::wait_sync();
    (void)Rtc::read(r);
    bench.verdict("31 Dec 24 23:59:59 rolls to 1 Jan 25, a Wednesday", init_ny && r.time.day == 1 &&
                                                                           r.time.month == 1 && r.time.year == 25 &&
                                                                           r.time.weekday == 3);

    // The 1 Hz edge: SS reloads from 0 to PREDIV_S at every calendar update;
    // three such edges, two periods of 32768 RTCCLK, polled with the
    // shadows bypassed. Bound: span_bound(1 s, polling ends).
    Rtc::bypass_shadow(true);
    uint32_t edges[3] = {};
    uint8_t found = 0;
    uint32_t last = Rtc::subsecond();
    const bool timed = brio::wait_until<Ruler>(
        [&] {
            const uint32_t s = Rtc::subsecond();
            if (s > last) {
                edges[found++] = CycleCounter::now();
            }
            last = s;
            return found == 3u;
        },
        3'500'000);
    const uint32_t one_s = rtcclk_cycles(lse_hz);
    const uint32_t b1 = span_bound(one_s, poll_ends);
    print(serial, "  1 Hz periods: ", edges[1] - edges[0], " and ", edges[2] - edges[1], " cycles, ", one_s,
          " expected, bound +-", b1, crlf);
    bench.verdict("the calendar's second is 32768 LSE periods (two periods, each within the bound)",
                  timed && within(edges[1] - edges[0], one_s, b1) && within(edges[2] - edges[1], one_s, b1));

    // The costs of a reading, best of 16 with interrupts masked.
    uint32_t c_shadow = 0xFFFFFFFFu, c_bypass = 0xFFFFFFFFu, c_ss = 0xFFFFFFFFu;
    for (uint8_t k = 0; k < 16; ++k) {
        P::CriticalSection cs;
        uint32_t t0 = 0;
        uint32_t t1 = 0;
        if constexpr (rtc_shadow_read_sound) {   // no shadow read on the STM32H523/H533 (ES0621 2.12.2)
            Rtc::bypass_shadow(false);
            brio::spin_us<Ruler>(100);   // a fresh copy (RSF) before the shadow read
            t0 = CycleCounter::now();
            const bool fresh = Rtc::read(r);   // false (RSF not yet up) would time the early return
            t1 = CycleCounter::now();
            if (fresh) {
                c_shadow = (t1 - t0) < c_shadow ? t1 - t0 : c_shadow;
            }
        }
        Rtc::bypass_shadow(true);
        t0 = CycleCounter::now();
        (void)Rtc::read(r);
        t1 = CycleCounter::now();
        c_bypass = (t1 - t0) < c_bypass ? t1 - t0 : c_bypass;
        t0 = CycleCounter::now();
        (void)Rtc::subsecond();
        t1 = CycleCounter::now();
        c_ss = (t1 - t0) < c_ss ? t1 - t0 : c_ss;
    }
    Rtc::bypass_shadow(false);
    if constexpr (rtc_shadow_read_sound) {
        print(serial, "  costs at ", hz / 1'000'000u, " MHz: read() through the shadows ", c_shadow,
              " cycles, read() bypassed (two triples) ", c_bypass, ", subsecond() bypassed ", c_ss, crlf);
    } else {
        print(serial, "  costs at ", hz / 1'000'000u, " MHz: read() bypassed (two triples) ", c_bypass,
              " cycles, subsecond() bypassed ", c_ss, "; no shadow read on this part", crlf);
    }
    bench.verdict("a shadow read is allowed at this clock (PCLK3 >= 7 x RTCCLK, 51.3.12)",
                  rtc_shadow_read_allowed(SysClock::pclk3_hz, lse_hz));
}

// =============================================================================
// b - the binary and mixed modes
// =============================================================================
void tb_binary() {
    if (!open_letter()) {
        return;
    }
    constexpr RtcSetup fine = rtc_binary_setup_for(32768, RtcMode::binary, true);   // ck_apre 32768 Hz
    static_assert(fine.prescalers.async == 0 && fine.bcdu == 7);
    Rtc::bypass_shadow(true);
    const bool init_ok = Rtc::init(fine);
    const uint32_t s_first = Rtc::subsecond();
    print(serial, "  binary mode, PREDIV_A 0: SSR right after init ", hex(s_first), crlf);
    bench.verdict("binary mode set: BIN 01, BCDU 7", init_ok && Rtc::mode() == RtcMode::binary && Rtc::bcdu() == 7u);
    // From leaving initialization to the read: the restart's 4 RTCCLK and a
    // few hundred cycles - under 64 ticks of 32768 Hz.
    bench.verdict("the counter starts from 0xFFFFFFFF (51.3.11): within 64 ticks of it",
                  s_first >= 0xFFFFFFFFu - 64u);
    bench.verdict("a calendar write is refused in binary mode", !Rtc::set_calendar(noon));

    // The rate: edge to edge over about 0.5 s.
    const Edge a = next_edge(10'000);
    brio::spin_us<Ruler>(500'000);
    const Edge b = next_edge(10'000);
    const uint32_t ticks = a.r.subsecond - b.r.subsecond;
    const uint32_t span = b.t - a.t;
    const uint32_t expect = rtcclk_cycles(ticks);
    const uint32_t bound = span_bound(span, poll_ends);
    print(serial, "  ", ticks, " ticks in ", span, " cycles, ", expect, " expected, bound +-", bound, crlf);
    bench.verdict("the 32-bit counter counts ck_apre = RTCCLK (edge to edge, within the bound)",
                  a.ok && b.ok && within(span, expect, bound));

    // A binary alarm: MASKSS 12, SS 0 - every 4096 ticks, 125 ms.
    console_drain();
    ser_a.clear();
    const bool armed = Rtc::set_alarm(RtcAlarmId::a, RtcAlarm{.subsecond_mask = 12, .subsecond = 0});
    const bool got = brio::wait_until<Ruler>([] { return ser_a.n >= 6u; }, 1'000'000);
    Rtc::clear_alarm(RtcAlarmId::a);
    const uint32_t p4096 = rtcclk_cycles(4096);
    bench.verdict("alarm A in binary mode, MASKSS 12: armed, and its period is 4096 ticks",
                  armed && got && judge_series("binary alarm A", ser_a, 6, p4096, span_bound(p4096, isr_ends)));
    bench.verdict("a binary alarm comparing a calendar field is refused",
                  !Rtc::set_alarm(RtcAlarmId::a, RtcAlarm{.mask_seconds = false}));

    // SSCLR: the counter runs from 0xFFFFFFFF down to the alarm's value and
    // reloads one tick later - a 3277-tick period - and never goes below it.
    // The counter is restarted first: from where the legs above left it, it
    // is already below the floor and would not meet it for 36 hours.
    constexpr uint32_t floor_value = 0xFFFFFFFFu - 3276u;
    ser_b.clear();
    const bool restarted = Rtc::init(fine);
    const bool ssclr = restarted && Rtc::set_alarm(
        RtcAlarmId::b, RtcAlarm{.subsecond_mask = 32, .subsecond = floor_value, .reload_counter = true});
    uint32_t lowest = 0xFFFFFFFFu;
    const bool got_b = brio::wait_until<Ruler>(
        [&] {
            const uint32_t s = Rtc::subsecond();
            lowest = s < lowest ? s : lowest;
            return ser_b.n >= 6u;
        },
        1'000'000);
    Rtc::clear_alarm(RtcAlarmId::b);
    const uint32_t p3277 = rtcclk_cycles(3277);
    print(serial, "  SSCLR: the lowest count seen ", hex(lowest), ", the floor ", hex(floor_value), crlf);
    bench.verdict("SSCLR on alarm B: the period is 3277 ticks, and the counter never passes the floor",
                  ssclr && got_b && lowest >= floor_value &&
                      judge_series("SSCLR alarm B", ser_b, 6, p3277, span_bound(p3277, isr_ends)));

    // A binary shift: SUBFS added to the counter; ADD1S refused.
    bench.verdict("ADD1S is refused in binary mode (51.3.14: no effect)", !Rtc::shift(true, 0));
    const Edge s0 = next_edge(10'000);
    const bool shifted = Rtc::shift(false, 1000);
    const bool done = brio::wait_until<Ruler>([] { return !Rtc::shift_pending(); }, 1'100'000);
    const Edge s1 = next_edge(10'000);
    // Predicted: the count at the first edge less the ticks the DWT saw, plus
    // the 1000 the shift added. Bound: the elapsed ticks from cycles round to
    // the tick (one), the crystals over a few ms (none), the second edge's
    // own tick (one): 2.
    const uint32_t elapsed = static_cast<uint32_t>(static_cast<uint64_t>(s1.t - s0.t) * lse_hz / hz);
    const uint32_t predicted = s0.r.subsecond - elapsed + 1000u;
    print(serial, "  shift by 1000: ", hex(s1.r.subsecond), " read, ", hex(predicted), " predicted", crlf);
    bench.verdict("a binary shift adds SUBFS to the counter (within 2 ticks)",
                  shifted && done && s0.ok && s1.ok && within(s1.r.subsecond, predicted, 2u));

    // Mixed mode: BCDU 7 makes the second 2^15 ticks; the calendar's seconds
    // are (elapsed + 1) >> 15 from 0xFFFFFFFF (the first increment when
    // SS[14:0] reaches 0, after 32767 ticks).
    constexpr RtcSetup mixed{RtcMode::mixed, RtcPrescalers{0, 0x00FF}, 7};
    const bool mixed_ok = Rtc::init(mixed, noon);
    brio::spin_us<Ruler>(1'300'000);
    RtcReading m{};
    const bool m_read = Rtc::read(m);
    const uint32_t m_elapsed = 0xFFFFFFFFu - m.subsecond;
    print(serial, "  mixed mode after 1.3 s: ");
    print_time(m.time);
    print(serial, " SSR ", hex(m.subsecond), " (", m_elapsed, " ticks)", crlf);
    bench.verdict("mixed mode: the calendar's second is every 2^(8+BCDU) = 32768 ticks of the counter",
                  mixed_ok && m_read && Rtc::mode() == RtcMode::mixed && m.time.hour == 12 &&
                      m.time.second == ((m_elapsed + 1u) >> 15));
    Rtc::bypass_shadow(false);
    (void)Rtc::init(bcd_reset_setup, noon);
}

// =============================================================================
// s - the BCD sub-seconds and the shift
// =============================================================================
void ts_shift() {
    if (!open_letter()) {
        return;
    }
    Rtc::bypass_shadow(true);
    const bool init_ok = Rtc::init(bcd_reset_setup, RtcDateTime{.hour = 10, .minute = 20, .second = 30, .day = 1,
                                                                .month = 6, .year = 26, .weekday = 1});
    bench.verdict("the calendar set at 10:20:30, PRER 127/255", init_ok);
    // Delay by 64 ticks (a quarter second), then advance by 1 s - 192 ticks
    // (+64). Each judged on the position in ticks against the DWT's
    // prediction. Bound: the DWT's elapsed time rounds to the tick (one), the
    // edge reading's tick (one): 2 ticks.
    const auto leg = [&](bool add1s, uint16_t subfs, int32_t moved, const char* what) {
        const Edge e0 = next_edge(10'000);
        const bool started = Rtc::shift(add1s, subfs);
        const bool done = brio::wait_until<Ruler>([] { return !Rtc::shift_pending(); }, 1'100'000);
        const Edge e1 = next_edge(10'000);
        const int32_t elapsed = static_cast<int32_t>(static_cast<uint64_t>(e1.t - e0.t) * 256u / hz);
        const int32_t predicted = bcd_position(e0.r, 255) + elapsed + moved;
        const int32_t got = bcd_position(e1.r, 255);
        const int32_t d = got > predicted ? got - predicted : predicted - got;
        print(serial, "  ", what, ": position ", got, " ticks, ", predicted, " predicted (SS ", e1.r.subsecond, ")",
              crlf);
        bench.verdict(what, started && done && e0.ok && e1.ok && d <= 2);
    };
    leg(false, 64, -64, "SUBFS 64 delays the clock by 64/256 s (within 2 ticks)");
    leg(true, 192, 64, "ADD1S with SUBFS 192 advances it by 1 - 192/256 s (within 2 ticks)");
    bench.verdict("SUBFS past 15 bits is refused", !Rtc::shift(false, 0x8000));
    const bool first = Rtc::shift(false, 1);
    const bool second = Rtc::shift(false, 1);
    (void)brio::wait_until<Ruler>([] { return !Rtc::shift_pending(); }, 1'100'000);
    bench.verdict("a second shift while one is pending is refused (SHPF, 51.6.12)", first && !second);

    // ADD1H and SUB1H, "effective in the next second" (51.6.7).
    RtcReading r{};
    Rtc::shift_hour(true);
    brio::spin_us<Ruler>(1'100'000);
    (void)Rtc::read(r);
    const uint8_t up = r.time.hour;
    Rtc::shift_hour(false);
    brio::spin_us<Ruler>(1'100'000);
    (void)Rtc::read(r);
    print(serial, "  ADD1H: hour ", up, ", then SUB1H: hour ", r.time.hour, crlf);
    bench.verdict("ADD1H adds an hour and SUB1H takes it back", up == 11u && r.time.hour == 10u);
    Rtc::daylight_flag(true);
    const bool bkp_on = Rtc::daylight_flag();
    Rtc::daylight_flag(false);
    bench.verdict("the BKP bit holds what is written", bkp_on && !Rtc::daylight_flag());

    // REFCKON: refused outside initialization mode and under other
    // prescalers; accepted under 127/255 in BCD mode, then taken off.
    bench.verdict("REFCKON outside initialization mode is refused", !Rtc::reference_clock(true));
    const bool in = Rtc::enter_init();
    const bool on = Rtc::reference_clock(true);
    const bool reads_on = Rtc::reference_clock();
    const bool shift_refused = !Rtc::shift(false, 1);
    const bool off = Rtc::reference_clock(false);
    const bool fine_set = Rtc::set_prescalers(RtcPrescalers{0, 32767});
    const bool refused = !Rtc::reference_clock(true);
    (void)Rtc::set_prescalers(bcd_reset_setup.prescalers);
    const bool out = Rtc::exit_init();
    bench.verdict("REFCKON is accepted under 127/255 in BCD mode, and a shift is refused while it stands "
                  "(51.3.14)",
                  in && on && reads_on && shift_refused && off && out);
    bench.verdict("REFCKON is refused under any other prescalers (51.3.15)", fine_set && refused);
    Rtc::bypass_shadow(false);
}

// =============================================================================
// r - the alarms
// =============================================================================
void tr_alarms() {
    if (!open_letter()) {
        return;
    }
    Rtc::bypass_shadow(true);
    const bool init_ok = Rtc::init(bcd_reset_setup, noon);
    // A: every calendar field masked, MASKSS 8, SS 128 - once a second at SS
    // 128. B: MASKSS 6, SS 0 - SS[5:0] = 0 four times a second, 250 ms.
    console_drain();
    const bool a = Rtc::set_alarm(RtcAlarmId::a, RtcAlarm{.subsecond_mask = 8, .subsecond = 128});
    const bool b = Rtc::set_alarm(RtcAlarmId::b, RtcAlarm{.subsecond_mask = 6, .subsecond = 0});
    const bool got = brio::wait_until<Ruler>([] { return ser_a.n >= 3u && ser_b.n >= 9u; }, 3'500'000);
    Rtc::clear_alarm(RtcAlarmId::a);
    Rtc::clear_alarm(RtcAlarmId::b);
    bench.verdict("the calendar set and both alarms armed with their interrupts", init_ok && a && b && got);
    const uint32_t one_s = rtcclk_cycles(lse_hz);
    const uint32_t quarter = rtcclk_cycles(lse_hz / 4u);
    bench.verdict("alarm A, MASKSS 8: once a second (each interval within the bound)",
                  judge_series("alarm A", ser_a, 3, one_s, span_bound(one_s, isr_ends)));
    bench.verdict("alarm B, MASKSS 6: every 250 ms (each interval within the bound)",
                  judge_series("alarm B", ser_b, 9, quarter, span_bound(quarter, isr_ends)));
    print(serial, "  SS read in A's interrupt: ", ss_at_a, "; the interrupt body's longest ", rtc_isr_body_max,
          " cycles", crlf);
    // The match holds SS at 128 for a whole ck_apre (3.9 ms) and the vector
    // reads it microseconds later: 128 (127 if the flag is raised as the
    // match ends).
    bench.verdict("A's interrupt finds SS at the matched value (128, or 127)", ss_at_a == 128u || ss_at_a == 127u);

    // An alarm on the seconds field, MASKSS 0: it lands as the seconds unit
    // becomes the target, so SS reads PREDIV_S (255, or 254 a tick later).
    RtcReading r{};
    (void)Rtc::read(r);
    const uint8_t target = static_cast<uint8_t>((r.time.second + 2u) % 60u);
    const bool sec = Rtc::set_alarm(RtcAlarmId::a, RtcAlarm{.second = target, .mask_seconds = false}, false);
    const bool fired = brio::wait_until<Ruler>([] { return Rtc::flag(RtcFlag::alarm_a); }, 3'100'000);
    RtcReading at{};
    (void)Rtc::read(at);
    Rtc::clear_alarm(RtcAlarmId::a);
    print(serial, "  seconds alarm for :", target, " flagged at :", at.time.second, " SS ", at.subsecond, crlf);
    bench.verdict("an alarm on the seconds field lands as the seconds unit reaches it",
                  sec && fired && at.time.second == target && (at.subsecond == 255u || at.subsecond == 254u));

    // ALRAFCLR: the flag clears itself one ck_apre after the event.
    const bool auto_armed =
        Rtc::set_alarm(RtcAlarmId::a, RtcAlarm{.subsecond_mask = 8, .subsecond = 64, .auto_clear = true}, false);
    const bool rose = brio::wait_until<Ruler>([] { return Rtc::flag(RtcFlag::alarm_a); }, 1'100'000);
    // One ck_apre (3.9 ms) to fall, one more for the edge's phase: 8 ms.
    const bool fell = brio::wait_until<Ruler>([] { return !Rtc::flag(RtcFlag::alarm_a); }, 8'000);
    Rtc::clear_alarm(RtcAlarmId::a);
    bench.verdict("ALRAFCLR: the flag rises and clears itself within two ck_apre", auto_armed && rose && fell);
    bench.verdict("MASKSS 8 comparing SS 0x8000 in BCD mode is refused (15 bits)",
                  !Rtc::set_alarm(RtcAlarmId::b, RtcAlarm{.subsecond_mask = 8, .subsecond = 0x8000}));
    Rtc::bypass_shadow(false);
}

// =============================================================================
// w - the wake-up timer
// =============================================================================
void tw_wakeup() {
    if (!open_letter()) {
        return;
    }
    const bool init_ok = Rtc::init(bcd_reset_setup, noon);
    // WUTWF after WUTE is cleared: "around 1 ck_wut + 1 RTCCLK" (51.3.11),
    // RTCCLK/16 here. Bound: one more ck_wut for the phase of the clear
    // against ck_wut, one more RTCCLK for the flag's way back: 2 x 16 + 2.
    (void)Rtc::set_wakeup(RtcWakeupClock::div16, 0xFFFF, false);
    brio::spin_us<Ruler>(1000);
    const uint32_t c0 = CycleCounter::now();
    Rtc::clear_wakeup();
    const bool wf = brio::wait_until<Ruler>([] { return Rtc::wakeup_write_allowed(); }, 10'000);
    const uint32_t c1 = CycleCounter::now();
    print(serial, "  WUTWF ", c1 - c0, " cycles after WUTE cleared (", rtcclk_cycles(17), " is 1 ck_wut + 1 RTCCLK)",
          crlf);
    bench.verdict("WUTWF rises within 2 ck_wut + 2 RTCCLK of the clear", init_ok && wf &&
                                                                             c1 - c0 <= rtcclk_cycles(34) + poll_ends);

    // RTCCLK/16 with WUT 204: a flag every 205 x 16 = 3280 RTCCLK
    // (100.098 ms), interrupt-stamped, ten intervals.
    console_drain();
    ser_w.clear();
    const uint32_t armed_at = CycleCounter::now();
    const bool armed = Rtc::set_wakeup(RtcWakeupClock::div16, 204, true);
    const bool got = brio::wait_until<Ruler>([] { return ser_w.n >= 11u; }, 1'500'000);
    Rtc::clear_wakeup();
    const uint32_t period = rtcclk_cycles(205u * 16u);
    bench.verdict("RTCCLK/16, WUT 204: every 3280 RTCCLK periods (each interval within the bound)",
                  armed && got && judge_series("wake-up", ser_w, 11, period, span_bound(period, isr_ends)));
    // The first flag "between WUT and (WUT + 2) ck_wut cycles after WUTE is
    // set" (51.6.6), and WUTE itself takes effect around 2 RTCCLK after the
    // write (51.3.11's note). The silicon goes past 51.6.6's upper end: with
    // the letter's start at a random phase of ck_wut (the host's command
    // timing randomizes it), the first flag came 205.56 .. 206.49 ck_wut
    // after set_wakeup() began, WUTE set within microseconds of it (WUTWF
    // already up), over ten runs on the STM32H562VGT6 - a one-ck_wut band
    // starting at WUT + 1.5. The bound keeps 51.6.6's lower end and takes
    // one more ck_wut at the top: 204 x 16 .. 207 x 16 + 3 RTCCLK, plus the
    // crystals and the stamp's end.
    const uint32_t first = ser_w.t[0] - armed_at;
    const uint32_t lo = rtcclk_cycles(204u * 16u);
    const uint32_t hi = rtcclk_cycles(207u * 16u + 3u);
    print(serial, "  first flag ", first, " cycles after set_wakeup() began (", lo, "..", hi, ")", crlf);
    bench.verdict("the first flag comes WUT..WUT+3 ck_wut after WUTE (51.6.6 says WUT+2; see the comment)",
                  got && first + span_bound(lo, isr_ends) >= lo && first <= hi + span_bound(hi, isr_ends));
    print(serial, "  the interrupt body's longest: ", rtc_isr_body_max, " cycles", crlf);

    // The one-second clock, WUT 0: one second per flag, one interval.
    ser_w.clear();
    const bool spre = Rtc::set_wakeup(RtcWakeupClock::ck_spre, 0, true);
    const bool got2 = brio::wait_until<Ruler>([] { return ser_w.n >= 2u; }, 3'500'000);
    Rtc::clear_wakeup();
    const uint32_t one_s = rtcclk_cycles(lse_hz);
    bench.verdict("the one-second clock, WUT 0: one second per flag",
                  spre && got2 && judge_series("ck_spre wake-up", ser_w, 2, one_s, span_bound(one_s, isr_ends)));

    // WUTOCLR 102 over WUT 204, no interrupt: the flag rises at 0 and the
    // hardware clears it when the counter reaches 102 - one tick to reload,
    // 102 down to 102: 103 ck_wut, judged 102..104 for the phase.
    const bool auto_armed = Rtc::set_wakeup(RtcWakeupClock::div16, 204, false, 102);
    const bool rose = brio::wait_until<Ruler>([] { return Rtc::flag(RtcFlag::wakeup); }, 200'000);
    const uint32_t r0 = CycleCounter::now();
    const bool fell = brio::wait_until<Ruler>([] { return !Rtc::flag(RtcFlag::wakeup); }, 100'000);
    const uint32_t r1 = CycleCounter::now();
    Rtc::clear_wakeup();
    print(serial, "  WUTOCLR: the flag stood ", r1 - r0, " cycles (", rtcclk_cycles(103u * 16u), " is 103 ck_wut)",
          crlf);
    bench.verdict("WUTOCLR clears the flag by itself 102..104 ck_wut after it rose",
                  auto_armed && rose && fell && r1 - r0 + poll_ends >= rtcclk_cycles(102u * 16u) &&
                      r1 - r0 <= rtcclk_cycles(104u * 16u) + poll_ends);
    bench.verdict("RTCCLK/2 with WUT 0 is refused at run time (51.6.6)",
                  !Rtc::set_wakeup(RtcWakeupClock::div2, 0, false));
}

// =============================================================================
// k - the smooth calibration
// =============================================================================
/// Cycles for 32768 ticks of ck_apre (8192 Hz: 4 s), edge to edge, the
/// shadows bypassed; 0 when an edge did not come.
uint32_t cycles_for_32768_ticks() {
    const Edge a = next_edge(10'000);
    if (!a.ok) {
        return 0u;
    }
    const int32_t start = bcd_position(a.r, 8191);
    int32_t now = start;
    RtcReading r{};
    const bool done = brio::wait_until<Ruler>(
        [&] {
            if (Rtc::read(r)) {
                now = bcd_position(r, 8191);
            }
            return now - start >= 32768;
        },
        5'000'000);
    const uint32_t t = CycleCounter::now();
    return done && now - start == 32768 ? t - a.t : 0u;
}

void tk_calibration() {
    if (!open_letter()) {
        return;
    }
    // CALP is refused under PREDIV_A < 3 (51.3.16).
    const bool fine_ok = Rtc::init(RtcSetup{RtcMode::bcd, RtcPrescalers{0, 32767}, 0}, noon);
    bench.verdict("CALP under PREDIV_A 0 is refused, CALR untouched",
                  fine_ok && !Rtc::calibrate(RtcCalibration{.plus = true}) && Rtc::calr() == 0u);

    // PREDIV_A 3 (the least CALP allows), PREDIV_S 8191: ck_apre 8192 Hz, 1 Hz.
    Rtc::bypass_shadow(true);
    const bool init_ok = Rtc::init(RtcSetup{RtcMode::bcd, RtcPrescalers{3, 8191}, 0}, noon);
    console_drain();
    const uint32_t c0 = cycles_for_32768_ticks();
    const bool plus = Rtc::calibrate(RtcCalibration{.plus = true, .window = RtcCalibrationWindow::seconds8});
    (void)brio::wait_until<Ruler>([] { return !Rtc::recalibration_pending(); }, 10'000);
    const uint32_t cp = cycles_for_32768_ticks();
    const bool minus = Rtc::calibrate(RtcCalibration{.minus = 256, .window = RtcCalibrationWindow::seconds8});
    (void)brio::wait_until<Ruler>([] { return !Rtc::recalibration_pending(); }, 10'000);
    const uint32_t cm = cycles_for_32768_ticks();
    (void)Rtc::calibrate(RtcCalibration{});
    // f is inversely the cycles for a fixed tick count: f1/f0 - 1 =
    // (c0 - c1) / c1, in parts per billion.
    const auto ppb = [](uint32_t base, uint32_t c) -> int32_t {
        return c == 0u ? 0
                       : static_cast<int32_t>((static_cast<int64_t>(base) - static_cast<int64_t>(c)) *
                                              1'000'000'000LL / static_cast<int64_t>(c));
    };
    const int32_t dp = ppb(c0, cp);
    const int32_t dm = ppb(c0, cm);
    const int32_t want_p = rtc_calibration_ppb({.plus = true});
    const int32_t want_m = rtc_calibration_ppb({.minus = 256});
    print(serial, "  32768 ticks: ", c0, " cycles uncalibrated, ", cp, " with CALP, ", cm, " with CALM 256", crlf);
    print(serial, "  CALP moved the rate ", dp, " ppb (", want_p, " by 51.3.16's formula), CALM 256 ", dm, " ppb (",
          want_m, ")", crlf);
    // Bound, per difference: each 4 s window holds 131072 RTCCLK pulses and
    // 51.3.16 allows "a measurement error of up to 2 RTCCLK clock cycles"
    // over a window not aligned with the calibration cycle (15.3 ppm); the
    // ends are polled (under 200 cycles of 10^9, 0.2 ppm); the crystals'
    // drift across the 12 s of the three windows, under 1 ppm: 17 ppm.
    constexpr int32_t bound_ppb = 17'000;
    bench.verdict("the calendar at PREDIV_A 3 / PREDIV_S 8191 and three windows measured",
                  init_ok && plus && minus && c0 != 0u && cp != 0u && cm != 0u);
    bench.verdict("CALP speeds the RTC by 488.5 ppm (within 17 ppm)",
                  cp != 0u && dp >= want_p - bound_ppb && dp <= want_p + bound_ppb);
    bench.verdict("CALM 256 in the 8-second window slows it by 244.1 ppm (within 17 ppm)",
                  cm != 0u && dm >= want_m - bound_ppb && dm <= want_m + bound_ppb);
    Rtc::bypass_shadow(false);
    (void)Rtc::init(bcd_reset_setup, noon);
}

// =============================================================================
// o - the calibration output on PB2
// =============================================================================
/// RTC_OUT2's AF0 pad (DS14258 table 15, DS14540 table 14); the LED's pad
/// on the H562 boards, a free pad on the H523's.
using Out2 = Pin<'B', 2>;
/// The first change to 1 Hz after a reset leaves the pad undriven until the
/// output's first rising edge, up to a second later, the GPIO's pulls without
/// effect (docs/stm32h5/rtc.md, "Bench findings"). The H562 boards' LED and its 10
/// kOhm hold the pad low then; on a bare one the letter lets that second
/// pass, or it counts noise.
constexpr bool out2_bare = !std::is_same_v<board::Led, Out2>;

void to_output() {
    if (!open_letter()) {
        return;
    }
    const bool init_ok = Rtc::init(bcd_reset_setup, noon);
    const bool cal = Rtc::calibration_output(true, false);
    const bool out2 = Rtc::output2(true, true);
    Out2::function(PinFunction::af0);
    // 512 Hz: rising edges, counted over 64 periods (125 ms) by polling the
    // pad's input, first to last. Expected 64 x 64 RTCCLK; bound: the
    // crystals plus the polling ends.
    console_drain();
    bool level = Out2::read();
    uint32_t first = 0, last = 0;
    uint16_t rises = 0;
    const bool counted = brio::wait_until<Ruler>(
        [&] {
            const bool l = Out2::read();
            if (l && !level) {
                const uint32_t t = CycleCounter::now();
                if (rises == 0u) {
                    first = t;
                }
                last = t;
                ++rises;
            }
            level = l;
            return rises == 65u;
        },
        500'000);
    const uint32_t span512 = rtcclk_cycles(64u * 64u);
    print(serial, "  512 Hz on PB2: 64 periods in ", last - first, " cycles, ", span512, " expected", crlf);
    bench.verdict("COE with COSEL 0 under PREDIV_A 127, routed to RTC_OUT2 on PB2: accepted",
                  init_ok && cal && out2);
    bench.verdict("the pad reads RTCCLK / 64: 64 periods within the bound",
                  counted && within(last - first, span512, span_bound(span512, poll_ends)));
    // 1 Hz (COSEL 1, PREDIV_S[7:0] = 0xFF): one period, rising to rising.
    const bool one = Rtc::calibration_output(true, true);
    if constexpr (out2_bare) {
        const uint32_t t0 = CycleCounter::now();
        (void)brio::wait_until<Ruler>([&] { return CycleCounter::now() - t0 >= rtcclk_cycles(lse_hz + lse_hz / 8u); },
                                      1'500'000);   // 1.125 s, past the first rising edge
    }
    level = Out2::read();
    rises = 0;
    const bool counted1 = brio::wait_until<Ruler>(
        [&] {
            const bool l = Out2::read();
            if (l && !level) {
                const uint32_t t = CycleCounter::now();
                if (rises == 0u) {
                    first = t;
                }
                last = t;
                ++rises;
            }
            level = l;
            return rises == 3u;
        },
        6'000'000);
    // Two periods, first rise to third: the first rise after COSEL is set
    // can be more than a period away (a window of two periods missed it).
    const uint32_t two_s = rtcclk_cycles(2u * lse_hz);
    print(serial, "  1 Hz on PB2: two periods ", last - first, " cycles, ", two_s, " expected (", rises,
          " rising edges seen)", crlf);
    bench.verdict("COSEL 1: two 1 Hz periods within the bound",
                  one && counted1 && within(last - first, two_s, span_bound(two_s, poll_ends)));
    (void)Rtc::calibration_output(false);
    (void)Rtc::output2(false);
    if constexpr (std::is_same_v<board::Led, Out2>) {
        Out2::output(!board::led_active_high);   // dark
    } else {
        Out2::release();
    }
    bench.verdict("the 512 Hz output under PREDIV_A < 0x20 is refused (51.3.18)",
                  Rtc::init(RtcSetup{RtcMode::bcd, RtcPrescalers{0, 32767}, 0}, noon) &&
                      !Rtc::calibration_output(true, false));
    (void)Rtc::init(bcd_reset_setup, noon);
}

// =============================================================================
// t - the timestamp on a tamper
// =============================================================================
void tt_timestamp() {
    if (!open_letter()) {
        return;
    }
    Rtc::bypass_shadow(true);
    constexpr RtcDateTime eve_of_end{.hour = 23, .minute = 59, .second = 58, .day = 31, .month = 12, .year = 99,
                                     .weekday = 5};
    constexpr uint32_t kept = 0x5A5A1234u;
    (void)Tamp::backup(5, kept);
    (void)BackupSram::word(5, 0xC3C3A5A5u);
    Tamp::backup_sram_protected(false);
    const bool init_ok = Rtc::init(bcd_reset_setup, eve_of_end);
    Rtc::timestamp_on_tamper(true);
    const bool armed = Tamp::internal_tamper(5, true, false, true);   // potential mode, no interrupt
    // TSF, not the tamper flag, is what is polled: reading the tamper flag in
    // the 3 ck_apre after the event keeps TSF from being set (51.6.20).
    const bool ts = brio::wait_until<Ruler>([] { return Rtc::flag(RtcFlag::timestamp); }, 2'500'000);
    const bool itamp = Tamp::flag(internal_tamper_flag(5));
    const RtcReading stamp_r = Rtc::timestamp();
    const uint32_t blocked_read = Tamp::backup(5);
    (void)Tamp::backup(5, 0x11111111u);
    const uint32_t blocked_write = Tamp::backup(5);
    const uint32_t sram_word = BackupSram::word(5);
    print(serial, "  timestamp: ");
    print_time(stamp_r.time);
    print(serial, " SS ", stamp_r.subsecond, "; RTC SR ", hex(Rtc::status()), " TAMP SR ", hex(Tamp::status()), crlf);
    bench.verdict("the calendar set at 99-12-31 23:59:58, TAMPTS and ITAMP5 (potential mode) armed",
                  init_ok && armed);
    bench.verdict("the calendar's overflow raised ITAMP5F and took a timestamp (TSF)", ts && itamp);
    // RTC_TSDR keeps the weekday, the month and the day, no year (51.6.14).
    bench.verdict("the timestamp holds 12-31 (weekday 5) 23:59:59, the overflow's instant",
                  stamp_r.time.weekday == 5 && stamp_r.time.month == 12 && stamp_r.time.day == 31 &&
                      stamp_r.time.hour == 23 && stamp_r.time.minute == 59 && stamp_r.time.second == 59);
    bench.verdict("it is not an internal (VBAT) timestamp: ITSF clear", !Rtc::flag(RtcFlag::internal_timestamp));
    bench.verdict("while the flag stands the backup registers read 0 and ignore writes (52.7.19)",
                  blocked_read == 0u && blocked_write == 0u);
    bench.verdict("the backup SRAM, not a protected secret (RPCFG0 0), still reads", sram_word == 0xC3C3A5A5u);
    RtcReading r{};
    brio::spin_us<Ruler>(1'100'000);
    (void)Rtc::read(r);
    bench.verdict("the calendar is frozen at its maximum (51.3.2: it cannot overflow)",
                  r.time.year == 99 && r.time.month == 12 && r.time.day == 31 && r.time.second == 59);
    (void)Tamp::internal_tamper(5, false);
    Rtc::timestamp_on_tamper(false);
    Rtc::clear_flags(RtcFlag::timestamp | RtcFlag::timestamp_overflow);
    Tamp::clear_flags(internal_tamper_flag(5));
    brio::spin_us<Ruler>(100);
    bench.verdict("the flag cleared, the backup register is back, not erased (potential mode)",
                  !Tamp::flag(internal_tamper_flag(5)) && Tamp::backup(5) == kept);

    // The interrupt path: the same event with ITAMP5IE, served by Tamp::isr().
    console_drain();
    tamp_isr_entries = 0;
    tamp_served = 0;
    const bool again = Rtc::init(bcd_reset_setup, eve_of_end);
    const bool armed2 = Tamp::internal_tamper(5, true, true, true);
    const bool entered = brio::wait_until<Ruler>([] { return tamp_isr_entries != 0u; }, 2'500'000);
    (void)Tamp::internal_tamper(5, false);
    Tamp::clear_flags(internal_tamper_flag(5));
    print(serial, "  TAMP interrupt: ", tamp_isr_entries, " entries, served ", hex(tamp_served), crlf);
    bench.verdict("the tamper interrupt came, Tamp::isr() served ITAMP5F and the register is intact",
                  again && armed2 && entered && (tamp_served & internal_tamper_flag(5)) != 0u &&
                      Tamp::backup(5) == kept);
    Rtc::bypass_shadow(false);
    (void)Rtc::init(bcd_reset_setup, noon);
}

// =============================================================================
// p - the write protection
// =============================================================================
void tp_protection() {
    if (!open_letter()) {
        return;
    }
    const bool init_ok = Rtc::init(bcd_reset_setup, noon);
    Rtc::lock();
    Rtc::calr_unprotected(0x100u);
    const bool key_holds = Rtc::calr() == 0u;
    const bool keyed = Rtc::calibrate(RtcCalibration{.minus = 0x100});
    (void)brio::wait_until<Ruler>([] { return !Rtc::recalibration_pending(); }, 10'000);
    const bool landed = Rtc::calr() == 0x100u;
    (void)Rtc::calibrate(RtcCalibration{});
    (void)brio::wait_until<Ruler>([] { return !Rtc::recalibration_pending(); }, 10'000);
    bench.verdict("RTC_CALR ignores a store without the keys (51.3.11's calibration group)", init_ok && key_holds);
    bench.verdict("and takes it with them", keyed && landed);
    Rtc::lock();
    const bool alarm_free = Rtc::set_alarm(RtcAlarmId::a, RtcAlarm{.subsecond_mask = 3, .subsecond = 5}, false);
    Rtc::clear_alarm(RtcAlarmId::a);
    bench.verdict("the alarm registers take a store with the key closed (they are behind DBP alone)", alarm_free);
    Rtc::lock();
    (void)Tamp::backup(7, 0x77777777u);
    (void)BackupSram::word(7, 0x0BADF00Du);
    bench.verdict("a backup register takes a store with the key closed (TAMP has no key, 52.4.4)",
                  Tamp::backup(7) == 0x77777777u);

    // DBP clear: every domain write dropped.
    RtcDomain::unlock(false);
    const bool cal_call = Rtc::calibrate(RtcCalibration{.minus = 0x80});
    const bool cal_dropped = Rtc::calr() == 0u;
    (void)Tamp::backup(7, 0x12121212u);
    const bool bkp_dropped = Tamp::backup(7) == 0x77777777u;
    // A raw store here is a bus error (the driver's word() says so); the
    // verb refuses it with DBP clear and writes nothing.
    const bool sram_refused = !BackupSram::word(7, 0x34343434u);
    const bool sram_dropped = sram_refused && BackupSram::word(7) == 0x0BADF00Du;
    const bool alarm_dropped = !Rtc::set_alarm(RtcAlarmId::a, RtcAlarm{.subsecond_mask = 3, .subsecond = 9}, false);
    RtcDomain::enable(false);
    const bool rtcen_kept = RtcDomain::enabled();
    RtcDomain::unlock(true);
    RtcDomain::enable(true);   // in case the clear landed: the letters after need the RTC's clock
    print(serial, "  with DBP clear: CALR ", hex(Rtc::calr()), ", BKP7R ", hex(Tamp::backup(7)), ", backup SRAM ",
          hex(BackupSram::word(7)), crlf);
    bench.verdict("DBP clear: the keyed CALR store is dropped (the domain's lock is under the key), and "
                  "calibrate() answers false (its readback)",
                  !cal_call && cal_dropped);
    bench.verdict("DBP clear: a backup register store is dropped", bkp_dropped);
    bench.verdict("DBP clear: BackupSram::word() refuses the store (the silicon's answer is a bus error)",
                  sram_dropped);
    bench.verdict("DBP clear: set_alarm() answers false (its readback)", alarm_dropped);
    bench.verdict("DBP clear: RCC_BDCR's RTCEN ignores the clear", rtcen_kept);
    (void)Tamp::backup(7, 0x56565656u);
    bench.verdict("DBP set again: the stores land", Tamp::backup(7) == 0x56565656u && RtcDomain::enabled());
    Rtc::clear_alarm(RtcAlarmId::a);
}

// =============================================================================
// g - the backup storage, no reset
// =============================================================================
uint32_t pattern(uint32_t i) { return (i * 0x01010101u) ^ 0xA5C3965Au; }

void tg_storage() {
    if (!open_letter()) {
        return;
    }
    bool regs = true;
    for (uint8_t n = 0; n < Tamp::backup_count; ++n) {
        regs = Tamp::backup(n, pattern(n)) && regs;
    }
    for (uint8_t n = 0; n < Tamp::backup_count; ++n) {
        regs = regs && Tamp::backup(n) == pattern(n);
    }
    for (uint8_t n = 0; n < Tamp::backup_count; ++n) {
        (void)Tamp::backup(n, ~pattern(n));
    }
    for (uint8_t n = 0; n < Tamp::backup_count; ++n) {
        regs = regs && Tamp::backup(n) == ~pattern(n);
    }
    bench.verdict("all 32 backup registers hold a pattern and its complement", regs);
    bench.verdict("an index past the end is refused", !Tamp::backup(32, 1u) && Tamp::backup(32) == 0u);

    bool sram = true;
    for (uint32_t i = 0; i < BackupSram::words; ++i) {
        (void)BackupSram::word(i, pattern(i));
    }
    for (uint32_t i = 0; i < BackupSram::words; ++i) {
        sram = sram && BackupSram::word(i) == pattern(i);
    }
    // The size the data sheet states, against the one the driver takes
    // from the device header: 4 Kbytes on the H562/H563 (DS14258 3.5),
    // 2 Kbytes on the H523 (DS14540 3.5).
    constexpr uint32_t sheet_words = board::is("h523ce") ? 512u : 1024u;
    bench.verdict(board::is("h523ce") ? "the backup SRAM's 512 words hold a pattern"
                                      : "the backup SRAM's 1024 words hold a pattern",
                  sram && BackupSram::words == sheet_words);
    const uint32_t r0 = CycleCounter::now();
    const bool ret = BackupSram::retention(true);
    const uint32_t r1 = CycleCounter::now();
    print(serial, "  BREN set: BRRDY after ", r1 - r0, " cycles", crlf);
    bench.verdict("the retention regulator reports ready (BRRDY)", ret && BackupSram::retained());
    bench.verdict("and switches off", BackupSram::retention(false) && !BackupSram::retained());

    const uint32_t c0 = Tamp::counter();
    Tamp::counter_increment();
    Tamp::counter_increment();
    Tamp::counter_increment();
    const uint32_t c1 = Tamp::counter();
    print(serial, "  monotonic counter ", c0, " -> ", c1, crlf);
    bench.verdict("the monotonic counter counts writes, whatever is written (52.7.16)",
                  c1 == c0 + 3u || c0 == 0xFFFFFFFFu);

    Tamp::block(true);
    const bool blocked = Tamp::blocked() && Tamp::backup(3) == 0u;
    const bool sram_free = BackupSram::word(3) == pattern(3);
    Tamp::backup_sram_protected(true);
    const bool sram_blocked_after = BackupSram::word(3) == 0u;
    Tamp::block(false);
    // The other order: RPCFG0 first, then BKBLOCK.
    Tamp::block(true);
    const bool sram_blocked = BackupSram::word(3) == 0u;
    print(serial, "  RPCFG0 set under BKBLOCK: SRAM ", sram_blocked_after ? "blocked" : "readable",
          "; BKBLOCK set under RPCFG0: SRAM ", sram_blocked ? "blocked" : "readable", crlf);
    Tamp::backup_sram_protected(false);
    Tamp::block(false);
    print(serial, "  BKBLOCK: BKP3R ", hex(Tamp::backup(3)), " after; the backup SRAM blocked with RPCFG0: ",
          sram_blocked ? 1 : 0, crlf);
    bench.verdict("BKBLOCK holds the backup registers at 0", blocked);
    bench.verdict("and leaves the backup SRAM alone while RPCFG0 is clear", sram_free);
    // RPCFG0 names the backup SRAM a secret a confirmed tamper erases
    // (52.7.18); BKBLOCK does not take it, in either order (measured).
    bench.verdict("BKBLOCK leaves the backup SRAM readable with RPCFG0 set too, either order",
                  !sram_blocked && !sram_blocked_after);
    bench.verdict("BKBLOCK cleared: the registers are back, unerased", Tamp::backup(3) == ~pattern(3));
}

// =============================================================================
// d - the domain reset
// =============================================================================
/// Eight words at the top of SRAM2 (its base and size the device header's,
/// stm32h5/device_tables.hpp), which this image's .bss stops far below
/// (checked) and its stack, at the top of SRAM3, never reaches.
volatile uint32_t* const sram2_probe = reinterpret_cast<volatile uint32_t*>(sram2_base + sram2_bytes - 0x100u);

void td_domain() {
    if (!open_letter()) {
        return;
    }
    const bool sram2_free = reinterpret_cast<uintptr_t>(__bss_end) <= sram2_base;
    bench.verdict("the image's .bss ends below SRAM2 (the probe words are free)", sram2_free);
    if (!sram2_free) {
        return;
    }
    for (uint32_t i = 0; i < 8u; ++i) {
        sram2_probe[i] = pattern(i);
    }
    // The LSE's clock-security system ARMED (11.4.10): one-way until a
    // failure or a domain reset, so it is armed here, right before the
    // reset that is its way out. 200 ms armed over the healthy crystal: no
    // detection (LSECSSD clear), the RTC still counting on the LSE.
    const bool css_armed = RtcDomain::lse_css(true) && RtcDomain::lse_css();
    const uint32_t ss0 = Rtc::subsecond();
    brio::spin_us<Ruler>(200'000);
    const bool css_quiet = !RtcDomain::lse_css_failed() && Rcc::lse_ready() && Rtc::subsecond() != ss0;
    const bool css_kept = RtcDomain::lse_css();
    const bool css_refused_off = !RtcDomain::lse_css(false);
    print(serial, "  the LSE's CSS armed ", css_armed ? 1 : 0, "; 200 ms later LSECSSD ", RtcDomain::lse_css_failed(),
          ", LSECSSON ", css_kept ? 1 : 0, crlf);
    bench.verdict("lse_css(true) arms the clock-security system over the running LSE (LSECSSON reads 1)", css_armed);
    bench.verdict("200 ms armed over the healthy crystal: no detection, the LSE ready, the RTC counting", css_quiet);
    bench.verdict("armed, it cannot be disarmed without a detection (11.8.45): lse_css(false) refused, still on",
                  css_kept && css_refused_off && RtcDomain::lse_css());
    (void)Tamp::backup(9, 0x99999999u);
    (void)BackupSram::word(9, 0x9A9A9A9Au);
    const bool dbp_before = RtcDomain::unlocked();
    // RAMCFG's bus clock held open around the verb, so its SRAMBUSY can be
    // read after it (reset() puts the clock back as it found it).
    Rcc::ahb1_clock(RCC_AHB1ENR_RAMCFGEN, true);
    const uint32_t r0 = CycleCounter::now();
    const bool reset_ok = RtcDomain::reset();
    const uint32_t r1 = CycleCounter::now();
    const bool busy_after = RtcDomain::sram2_erasing();
    sram2_probe[1] = 0x5A5A5A5Au;   // a store the erase would take if it still ran
    const bool sram_gone = brio::wait_until<Ruler>([] { return BackupSram::word(9) == 0u; }, 50'000);
    bool sram2_kept = true;
    for (uint32_t i = 2; i < 8u; ++i) {
        sram2_kept = sram2_kept && sram2_probe[i] == pattern(i);
    }
    const uint32_t reset_cycles = r1 - r0;
    print(serial, "  after reset(): RCC_BDCR ", hex(RtcDomain::bdcr()), " BKP9R ", hex(Tamp::backup(9)),
          " backup SRAM ", hex(BackupSram::word(9)), " SRAM2 probe ", hex(sram2_probe[0]), "; reset() took ",
          reset_cycles, " cycles", crlf);
    bench.verdict("reset(): RTCSEL none, RTCEN off, the LSE off", RtcDomain::selected() == RtcClockSource::none &&
                                                                      !RtcDomain::enabled() && !Rcc::lse_enabled());
    bench.verdict("reset(): the LSE's clock-security system disarmed (LSECSSON 0)", !RtcDomain::lse_css());
    if constexpr (!rtc_shadow_read_sound) {
        // The reset clears RTC_CR, BYPSHAD with it: before an init() sets it
        // again, read() refuses a reading through the shadows (ES0621 2.12.2).
        RtcReading shadow{};
        const bool shadow_read = Rtc::read(shadow);
        bench.verdict("ES0621 2.12.2: BYPSHAD cleared by the reset, read() refuses the shadows",
                      !Rtc::bypass_shadow() && !shadow_read);
    }
    bench.verdict("reset(): the backup register wiped", Tamp::backup(9) == 0u);
    bench.verdict("reset(): the backup SRAM wiped (6.3.1 table 43)", sram_gone);
    bench.verdict("reset() ERASES SRAM2 - DBP is set for the pulse (ES0565 2.2.14)", !sram2_kept);
    // ES0565 2.2.14's step 3: reset() returns once the erase is over. The
    // erase is one AHB clock per word of SRAM2 (RM0481 6.3.4): 65536 / 4 =
    // 16384 cycles on the H562/H563's SRAM2, 81920 / 4 = 20480 on the
    // H523's, begun by the VSWRST store inside the verb. So the verb lasts at
    // least that, less 64 cycles for the skew of the two DWT reads around
    // it, and at most 1024 more for the pulse's four RCC accesses, the
    // gates and one poll of RAMCFG (about 24 cycles while the erase runs).
    constexpr uint32_t erase_cycles = SRAM2_SIZE / 4u;
    bench.verdict("reset() answers true and returns with SRAMBUSY clear (ES0565 2.2.14's step 3)",
                  reset_ok && !busy_after);
#if SRAM2_SIZE == 0x10000
    bench.verdict("reset() lasted the erase: 16384 AHB clocks (RM0481 6.3.4), -64 / +1024",
                  reset_cycles >= erase_cycles - 64u && reset_cycles <= erase_cycles + 1024u);
#else
    bench.verdict("reset() lasted the erase: 20480 AHB clocks (RM0481 6.3.4), -64 / +1024",
                  reset_cycles >= erase_cycles - 64u && reset_cycles <= erase_cycles + 1024u);
#endif
    // A store right after the return outlives the time an erase would have
    // taken: the erase is not still running behind the verb.
    brio::spin_us<Ruler>(2u * erase_cycles / (SysClock::hz / 1'000'000u) + 1u);   // two erases
    bench.verdict("a store into SRAM2 right after reset() is kept", sram2_probe[1] == 0x5A5A5A5Au);
    bench.verdict("reset(): DBP put back as it was", RtcDomain::unlocked() == dbp_before);

    // ES0565 2.2.20's literal sequence.
    for (uint32_t i = 0; i < 8u; ++i) {
        sram2_probe[i] = pattern(i);
    }
    const uint32_t s0 = CycleCounter::now();
    const bool raw_ok = RtcDomain::reset_raw();
    const uint32_t s1 = CycleCounter::now();
    const bool raw_busy = RtcDomain::sram2_erasing();
    sram2_probe[1] = 0xA5A5A5A5u;
    bool erased = true;
    for (uint32_t i = 2; i < 8u; ++i) {
        erased = erased && sram2_probe[i] == 0u;
    }
    brio::spin_us<Ruler>(2u * erase_cycles / (SysClock::hz / 1'000'000u) + 1u);   // two erases
    print(serial, "  after reset_raw() with DBP set: SRAM2 probe ", hex(sram2_probe[0]), " (", s1 - s0,
          " cycles in the verb)", crlf);
    bench.verdict("reset_raw(), 2.2.20's literal sequence, erases SRAM2 as well", erased);
    bench.verdict("reset_raw() waits for the erase too: true, SRAMBUSY clear, the store after it kept",
                  raw_ok && !raw_busy && sram2_probe[1] == 0xA5A5A5A5u);
    Rcc::ahb1_clock(RCC_AHB1ENR_RAMCFGEN, false);

    // Back to the suite's domain: the LSE from cold, about 2 s.
    const uint32_t l0 = CycleCounter::now();
    const bool back = domain_ready();
    const uint32_t l1 = CycleCounter::now();
    print(serial, "  the LSE ready again ", (l1 - l0) / (hz / 1000u), " ms after its restart", crlf);
    bench.verdict("the domain opens again on the LSE (within 4 s)", back);
    bench.verdict("and the calendar starts again", back && Rtc::init(bcd_reset_setup, noon) && Rtc::calendar_set());
}

// =============================================================================
// e - the erase command (by name)
// =============================================================================
void te_erase() {
    if (!open_letter()) {
        return;
    }
    (void)Tamp::backup(4, 0x44444444u);
    (void)BackupSram::word(4, 0x45454545u);
    Tamp::backup_sram_protected(false);
    Tamp::erase();
    const bool regs_gone = brio::wait_until<Ruler>([] { return Tamp::backup(4) == 0u; }, 50'000);
    print(serial, "  after BKERASE: BKP4R ", hex(Tamp::backup(4)), " backup SRAM ", hex(BackupSram::word(4)), crlf);
    bench.verdict("BKERASE erases the backup registers", regs_gone);
    bench.verdict("and leaves the backup SRAM while RPCFG0 is clear", BackupSram::word(4) == 0x45454545u);
    (void)Tamp::backup(4, 0x46464646u);
    bench.verdict("the registers take stores again after the erase", Tamp::backup(4) == 0x46464646u);
}

// =============================================================================
// v - a real reset (by name)
// =============================================================================
constexpr uint32_t token_magic = 0xB10C0000u;
constexpr uint32_t token_mask = 0xFFFF0000u;
constexpr RtcDateTime before_reset{.hour = 12, .minute = 34, .second = 56, .day = 1, .month = 6, .year = 26,
                                   .weekday = 1};

void tv_reset() {
    if (!open_letter()) {
        return;
    }
    const bool init_ok = Rtc::init(bcd_reset_setup, before_reset);
    for (uint8_t n = 2; n < Tamp::backup_count; ++n) {
        (void)Tamp::backup(n, pattern(n));
    }
    for (uint32_t i = 0; i < BackupSram::words; ++i) {
        (void)BackupSram::word(i, ~pattern(i));
    }
    bench.verdict("the calendar set at 12:34:56, the backup registers and SRAM written", init_ok);
    (void)Tamp::backup(1, (static_cast<uint32_t>(bench.passed()) << 16) | bench.failed());
    (void)Tamp::backup(0, token_magic | 1u);
    print(serial, "  resetting through Reset::software() ...", crlf);
    // The reset declared (TestBench::deliberate_leg()): the next boot
    // resumes only after it (TestBench::resumes()); the record lives in
    // SRAM, which a software reset keeps.
    bench.deliberate_leg("a software reset");
    console_drain();
    Reset::software();
}

/// After the reset: called from main() instead of the banner.
void tv_resume() {
    const uint32_t tally = Tamp::backup(1);
    bench.resume_letter('v', static_cast<uint16_t>(tally >> 16), static_cast<uint16_t>(tally & 0xFFFFu));
    print(serial, crlf, "v (continued after the reset)", crlf);
    print(serial, "  at this boot: RCC_BDCR ", hex(boot_bdcr), " DBP ", boot_dbp ? 1 : 0, " LSERDY ",
          boot_lse_ready ? 1 : 0, " reset flags ", hex(boot_flags), crlf);
    bench.verdict("the reset was the software's (SFTRSTF)", (boot_flags & ResetFlag::software) != 0u);
    bench.verdict("DBP came back clear", !boot_dbp);
    bench.verdict("the LSE was running at boot, nobody having started it (the domain is outside the reset)",
                  boot_lse_ready);
    bench.verdict("RTCSEL and RTCEN kept", (boot_bdcr & RCC_BDCR_RTCSEL_Msk) == (1u << RCC_BDCR_RTCSEL_Pos) &&
                                               (boot_bdcr & RCC_BDCR_RTCEN) != 0u);
    const bool synced = Rtc::wait_sync();
    RtcReading r{};
    const bool read_ok = Rtc::read(r);
    print(serial, "  the calendar: ");
    print_time(r.time);
    print(serial, crlf);
    // The letter set 12:34:56 and reset within a few milliseconds of it; the
    // boot to this line is under a second at 250 MHz: 12:34:56..12:34:58.
    bench.verdict("the calendar kept running through the reset (INITS, 12:34:56..58 on 1 June 26)",
                  synced && read_ok && Rtc::calendar_set() && r.time.hour == 12 && r.time.minute == 34 &&
                      r.time.second >= 56u && r.time.second <= 58u && r.time.day == 1 && r.time.month == 6);
    bool regs = true;
    for (uint8_t n = 2; n < Tamp::backup_count; ++n) {
        regs = regs && Tamp::backup(n) == pattern(n);
    }
    bench.verdict("all 30 patterned backup registers survived", regs);
    BackupSram::clock(true);
    bool sram = true;
    for (uint32_t i = 0; i < BackupSram::words; ++i) {
        sram = sram && BackupSram::word(i) == ~pattern(i);
    }
    bench.verdict(board::is("h523ce") ? "the backup SRAM's 512 words survived"
                                      : "the backup SRAM's 1024 words survived",
                  sram);
    RtcDomain::unlock(true);
    (void)Tamp::backup(0, 0u);
    bench.end_letter();
}

void banner() {
    print(serial, crlf, "test_stm32h5_rtc - the RTC, TAMP and the backup SRAM: the domain, the calendar in three "
          "modes, alarms, wake-up, calibration, timestamp, protection, storage", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void RTC_IRQHandler() {
    const uint32_t t0 = brio::CycleCounter::now();
    const uint32_t flags = brio::Rtc::isr();
    const uint32_t body = brio::CycleCounter::now() - t0;
    if (body > rtc_isr_body_max) {
        rtc_isr_body_max = body;
    }
    rtc_isr_entries = rtc_isr_entries + 1u;
    if ((flags & brio::RtcFlag::alarm_a) != 0u) {
        stamp(ser_a, t0);
        ss_at_a = brio::Rtc::subsecond();
    }
    if ((flags & brio::RtcFlag::alarm_b) != 0u) {
        stamp(ser_b, t0);
    }
    if ((flags & brio::RtcFlag::wakeup) != 0u) {
        stamp(ser_w, t0);
    }
}

/// TAMP's vector: what it served, and internal tamper 5 disarmed at once -
/// whether the calendar's overflow is a pulse or a level that would raise
/// the flag again as soon as it is cleared is not stated (table 569), and a
/// level would keep this vector pending and the main loop starved.
extern "C" void TAMP_IRQHandler() {
    const uint32_t served = brio::Tamp::isr();
    if ((served & brio::internal_tamper_flag(5)) != 0u) {
        (void)brio::Tamp::internal_tamper(5, false);
    }
    tamp_served = tamp_served | served;
    tamp_isr_entries = tamp_isr_entries + 1u;
}

extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    // Sampled before anything opens the domain: DBP and the LSE as the reset
    // left them (the bank's clock is not in the domain and opens nothing).
    boot_flags = brio::Reset::flags();
    boot_dbp = brio::RtcDomain::unlocked();
    boot_bdcr = brio::RtcDomain::bdcr();
    boot_lse_ready = brio::Rcc::lse_ready();
    brio::RtcDomain::apb_clock(true);

    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // the M33 implements CYCCNT (stm32h5/dwt.hpp)
    const bool lse = brio::Rcc::lse_enable(brio::LseDrive::medium_high);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::Nvic::enable(brio::Rtc::irq());
    brio::Nvic::enable(brio::Tamp::irq());
    brio::enable_interrupts();

    bench.letter('a', "the boot story: the backup domain as this boot found it", ta_boot);
    bench.letter('l', "the LSE: its drive, the refusals, its rate against the core", tl_lse);
    bench.letter('c', "the BCD calendar: set, read, roll over, the 1 Hz period, the costs", tc_calendar);
    bench.letter('b', "the binary and mixed modes: the 32-bit counter, its alarms, SSCLR, the shift", tb_binary);
    bench.letter('s', "the BCD sub-seconds: the shift, ADD1H/SUB1H, BKP, REFCKON", ts_shift);
    bench.letter('r', "both alarms with sub-second masks, timed; the seconds alarm; ALRAFCLR", tr_alarms);
    bench.letter('w', "the wake-up timer: periods, latency, WUTWF, ck_spre, WUTOCLR", tw_wakeup);
    bench.letter('k', "the smooth calibration's effect: CALP and CALM against the formula", tk_calibration);
    bench.letter('o', "the calibration output on RTC_OUT2 at PB2, read back on the pad", to_output);
    bench.letter('t', "the timestamp on a tamper: the calendar overflow, ITAMP5 in potential mode", tt_timestamp);
    bench.letter('p', "the write protection: the keys, DBP", tp_protection);
    bench.letter('g', "the backup registers, the backup SRAM, the counter, BKBLOCK", tg_storage);
    bench.letter('d', "the domain reset: the domain and SRAM2 wiped (ES0565 2.2.14); the LSE restarted", td_domain);
    bench.letter('e', "the erase command BKERASE (erases SRAM2 too; by name)", te_erase, false);
    bench.letter('v', "A REAL RESET: what survives it (reboots the board; by name)", tv_reset, false);

    // A pending token means letter v reset the board: resume it - only
    // after the reset it declared; a token found after a hang and a
    // programmer's reset is dropped, and the first letter run reports the
    // hang.
    if ((brio::Tamp::backup(0) & token_mask) == token_magic && !bench.resumes('v')) {
        brio::RtcDomain::unlock(true);
        (void)brio::Tamp::backup(0, 0u);
    }
    const bool pending = (brio::Tamp::backup(0) & token_mask) == token_magic;
    if (serial_ok && pending) {
        tv_resume();
        bench.prompt();
    } else if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", " lse=", lse ? "starting" : "REFUSED", brio::crlf);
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
