// test_avr_clock - the CLKCTRL test SUITE for the AVR DA/DB target:
// every clock source, the prescaler, the OSCHF tune, the 32 kHz main
// clock, the clock failure detector - exercised with CLK_PER on the
// CLKOUT pin (PA7) for an oscilloscope where the board leaves PA7 free
// (board.hpp's board::clkout), and the console reporting what to
// expect and what the status bits say. Reference test of avrxt/clock.hpp (docs/avrxt/clkctrl.md): keep
// it passing.
//
// Bench diagnostic, NOT a kernel app (sequential, blocking). Console
// at 9600 baud on purpose: the USART needs CLK_PER >= 16 x baud, so at
// 9600 it keeps talking down to 153.6 kHz - every OSCHF rate, every
// prescaler (375 kHz included), and the tune sweep (the console is
// retuned to the EXPECTED tuned rate, within ~1 %). Only the 32 kHz
// main clock is silent: 1200 baud would fit arithmetically, but the
// OSC32K is +-10 % and a UART tolerates ~4 %. The RTC-based Ticker
// times the holds (it does not depend on the main clock); at 32 kHz it
// is paused (a 1024 Hz ISR cannot be served in 32 cycles).
//
// THE BENCH BOARDS differ where this suite looks, and the board file
// decides at compile time (board.hpp's board::xosc32k, board::clkout):
//   - the AVR128DB48 board: the 24 MHz crystal on XOSCHF (PA0/PA1), no
//     32.768 kHz crystal;
//   - the AVR128DA48 board: a 24 MHz quartz oscillator into EXTCLK (PA0)
//     and a 32.768 kHz crystal on PF0/PF1, which letters 8 and 9 measure;
//   - the AVR128DB64 board: the 24 MHz crystal on XOSCHF and a
//     32.768 kHz crystal on PF0/PF1, so letters 8 and 9 run there too,
//     their "external clock" the crystal - the TCD's EXTCLK is "External
//     Clock or external crystal oscillator" on the DB (DS40002247
//     25.5.1, CTRLA.CLKSEL), which is also what MCLKCTRLA reads while it
//     is CLK_PER (12.5.1, CLKSEL EXTCLK).
// PA7 is free on all three: CLKOUT runs there from boot. The AVR EA has
// letters of its own (r, 1..8, below the DA/DB ones), timed on the
// 32.768 kHz crystal; a board whose crystal is fitted but does not run
// (board.hpp's board::xosc32k_runs false, the AVR64EA48 board) declines
// every verdict timed on it, with the reason, and runs the rest.
//
// Wiring: scope on PA7 (CLKOUT). Nothing else.
// Commands: ? | 1 OSCHF sweep | 2 prescalers | 3 tune | 4 crystal vs
// OSCHF | 5 32 kHz main clock | 6 clock failure | 7 PLL + status
// | 8 auto-tune | 9 the 32 kHz crystal as the main clock
// | c a failure inside a start or a round | a all
// | s step mode (each hold waits for a key: read the scope at leisure)
//
// Tests:
//   1  OSCHF at 24/20/16/12/8/4/3/2/1 MHz as the main clock: CLKOUT
//      shows each (accuracy +-2..5 % calibrated >= 4 MHz, +-6..10 %
//      below), the console follows all of them;
//   2  the twelve prescalers from the 24 MHz source: 24 .. 0.375 MHz,
//      the console follows all of them;
//   3  OSCHF manual tune at 16 MHz: -32, -16, 0, +16, +31 steps of
//      nominal 0.4 %; measured on rev A5 with a scope: 14.56 / 15.22 /
//      15.97 / ~17.0 / 17.96 MHz - about 0.28 %/step downward and
//      0.4 %/step upward; the console is retuned to the MEASURED rate
//      at each step and keeps talking;
//   4  the 24 MHz source (the DB's crystal, the DA's external clock) vs
//      OSCHF at 24 MHz: same nominal, the scope tells the accuracy apart
//      (crystal ppm, OSCHF %);
//   5  OSC32K as the main clock: CLKOUT at ~32 kHz (+-10 %) for two
//      seconds, silent; then XOSC32K is started forced on: it must come
//      up on the board that fits the crystal and must not on the other;
//   6  the clock failure detector (DB only: the DA has none) watching the
//      main clock, forced by the test bit: the main clock falls back to
//      OSCHF 4 MHz, CLKOUT is disabled by hardware (scope flat), the CFD
//      flag and the regular interrupt fire; then recovery: flag cleared,
//      clock re-initialised, CLKOUT back; on a board whose 32 kHz crystal
//      runs, the detector watching XOSC32K, forced: flag and interrupt,
//      the main clock untouched, quiet once the test bit is cleared;
//   7  PLL x2 from OSCHF: PLLS stays 0 without a requester (the TCD) -
//      informative; all MCLKSTATUS bits (OSCHFS reads 0 while OSCHF is
//      idle even with RUNSTDBY: the status follows the request) and the
//      OSCHF tune/RUNSTDBY registers read back;
//   8  auto-tune (the board with the 32.768 kHz crystal), on two rulers:
//      A - CLK_PER the external clock, OSCHF clocking the TCD whose
//      32768-cycle period on WOA (PA4) a TCB times: a TUNE sweep around
//      24 MHz (printed: at the nearest step OSCHF runs at the external
//      clock's own rate, docs/avrxt/clkctrl.md), and the auto-tune with no
//      crystal running, which must leave OSCHF where TUNE put it; B -
//      CLK_PER OSCHF itself, timed by a TCB cascade against the RTC
//      counting the crystal: detuned by -16 steps, then AUTOTUNE must
//      bring it within one tune step, keep it there with the external
//      clock requested by a TCD, and leave it there once cleared;
//   9  Clock<xosc32k> as the main clock (the same board): the init must
//      report the crystal, and CLK_PER is timed against the 24 MHz
//      external clock through the TCD (EXTCLK, 1048576 cycles a period on
//      WOA) and a TCB counting CLK_PER - the ratio within the two
//      crystals' tolerance, where OSC32K would be per cent off; then the
//      same init under a 1 s watchdog the program arms, shorter than the
//      crystal's start (8 ms, 16 ms and 1 s in Normal mode: the init serves
//      it and takes the crystal; 1 s windowed: it kicks nothing and cuts
//      its wait to half the open period, timed, refusing the crystal), and
//      the high-frequency path's wait under 8, 16, 32 ms and a window - the
//      part reset in none.
//   c  a crystal's failure landing inside DynamicClock::init(), init(hz) and
//      a clock round, at every step (the DB: the DA has no detector): the
//      detector's own where it reaches the step, placed by TCB0 elsewhere;
//      each call must end on OSCHF at 4 MHz with the record saying so.
// Not testable here: an external clock on the DB's PA0 (its crystal sits
// there), the NMI form of the CFD interrupt (locks the configuration
// until reset: run once, on purpose, not in a suite). The PLL running is
// test_avr_tcd's letter f, where the TCD requests it.

// build: boards = db48,db64,da48,ea48
// build: monitor_speed = 9600

#include <avr/interrupt.h>
#include <stdint.h>

#include "avrxt/clock.hpp"
#include "avrxt/delay.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/pin.hpp"
#include "avrxt/platform.hpp"
#include "avrxt/reset.hpp"
#include "avrxt/rtc.hpp"
#include "avrxt/tcb.hpp"
#include "avrxt/tcd.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/usart.hpp"
#include "avrxt/userrow.hpp"
#include "kernel/time.hpp"
#include "util/test_rate.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"

#include "board.hpp"

using SysClock = board::Clock;   // the board's HF source (board.hpp)
constexpr SysClock clock;

namespace {

using namespace brio;

using P = AvrPlatform;
using Serial = Uart<2, Route::alt1>;
constexpr Serial serial;
constexpr uint32_t baud = 9600;

// The board's facts (board::clkout, board::xosc32k, board::pa7_free) are
// the board file's (board.hpp).

uint8_t passed = 0, failed = 0, skipped = 0;
void verdict(const char* name, bool ok) {
    if (ok) ++passed; else ++failed;
    print(serial, "  ", ok ? "PASS" : "FAIL", "  ", name, crlf);
}
/// A check this board cannot run, counted apart from passes and failures
/// in TestBench's grammar (util/testbench.hpp, "SKIP  <reason>"); the
/// reason may come in two parts.
void skip(const char* reason, const char* more = "") {
    if (skipped != 0xFFu) ++skipped;
    print(serial, "  SKIP  ", reason, more, crlf);
}
/// A tally line: "N pass, M fail", then ", K skipped" when K is not zero.
void tally(const char* head, uint16_t p, uint16_t f, uint16_t s) {
    print(serial, head, p, " pass, ", f, " fail");
    if (s != 0u) print(serial, ", ", s, " skipped");
    print(serial, crlf);
}

/// Every queued console byte off the wire, bounded on the kernel tick:
/// the Ticker's PIT runs on CLK_RTC whatever CLK_PER does, and every
/// drain here runs while it is not paused (the TCBs belong to the
/// letters). 300 ms: a full 256-byte ring at 9600 baud, ten bits a byte,
/// is 267 ms. False on a wedged console.
bool console_drain() {
    return wait_ticks<P>([] { return Serial::tx_idle(); }, ticks_from_ms<P>(300));
}

/// The drain before the console goes silent at a rate it cannot follow,
/// acted on: a console still busy after the drain's budget fails a
/// verdict, and the caller does not move the clock.
bool drained_for_window() {
    if (console_drain()) return true;
    verdict("the console drained before the clock moved", false);
    return false;
}

// The console retuned for a rate the letter sets by hand: what it queued
// drained first - it was meant for the old rate - then the divisor for the
// next (Uart::commit(), which waits for nothing).
void retune(uint32_t hz) {
    (void)console_drain();
    Serial::commit(hz);
}

#if defined(CLKCTRL_FRQSEL_gm)   // the AVR DA/DB: OSCHF's rate a register field, the PLL, the TCD

// ---- running at another rate for a while ------------------------------------
// The console can follow a rate only if the USART can make the baud.
bool console_ok(uint32_t hz) { return Serial::can_baud(hz, baud); }

// Step mode ('s' toggles): every hold waits for a key ('n' or any
// other) instead of a fixed time, so the scope can be read and noted
// at leisure - when the console can talk at the current rate; 60 s
// fallback. Timed otherwise.
bool step_mode = false;
uint32_t current_hz = SysClock::hz;      // what the console is tuned for right now

// Hold using the RTC-based Ticker (independent of CLK_PER).
void hold_ms(uint32_t ms) {
    const uint32_t t0 = Ticker::millis();
    if (step_mode && console_ok(current_hz)) {
        print(serial, "     [n] next", crlf);
        uint8_t c;
        while (Ticker::millis() - t0 < 60000) {
            if (Serial::read_byte(c)) return;
        }
        return;
    }
    while (Ticker::millis() - t0 < ms) {}
}


// Announce the next rate, retune the console for it (drains TX first),
// then the caller switches. If the console cannot follow, say so
// before going silent.
void before_switch(uint32_t next_hz, const char* what) {
    if constexpr (board::clkout) {
        print(serial, "  -> ", what, " = ", next_hz, " Hz on PA7",
              console_ok(next_hz) ? "" : " (console silent)", crlf);
    } else {
        print(serial, "  -> ", what, " = ", next_hz, " Hz",
              console_ok(next_hz) ? "" : " (console silent)", crlf);
    }
    retune(next_hz);                 // drains TX, then BAUD for the next rate
    current_hz = next_hz;
}

// Back on the boot clock: the 24 MHz source, console retuned.
void back_to_boot() {
    retune(SysClock::hz);
    (void)SysClock::init();
    if constexpr (board::clkout) MainClock::clkout(true);
    retune(SysClock::hz);
    current_hz = SysClock::hz;
}

// ---- 1: OSCHF sweep -------------------------------------------------------------
void t1_oschf() {
    if constexpr (board::clkout) {
        print(serial, "1 OSCHF as main clock: 24,20,16,12,8,4,3,2,1 MHz, 2 s each (scope PA7)", crlf);
    } else {
        print(serial, "1 OSCHF as main clock: 24,20,16,12,8,4,3,2,1 MHz, 2 s each", crlf);
    }
    constexpr uint32_t rates[] = {24'000'000, 20'000'000, 16'000'000, 12'000'000, 8'000'000,
                                  4'000'000, 3'000'000, 2'000'000, 1'000'000};
    // move to OSCHF at 24 MHz first (same rate as the crystal)
    Oschf::set_hz(24'000'000);
    (void)MainClock::select(MainSource::oschf);
    for (uint32_t hz : rates) {
        before_switch(hz, "OSCHF");
        Oschf::set_hz(hz);
        hold_ms(2000);
        if (console_ok(hz)) print(serial, "     running ", hz, " stable=", Oschf::stable(), crlf);
    }
    retune(24'000'000);
    Oschf::set_hz(24'000'000);
    back_to_boot();
    verdict("OSCHF sweep completed and boot clock restored (check the scope)", MainClock::source() == MainSource::extclk);
}

// ---- 2: prescalers --------------------------------------------------------------
void t2_prescalers() {
    if constexpr (has_xoschf) {
        print(serial, "2 main prescaler from the 24 MHz crystal: the twelve dividers, 2 s each", crlf);
    } else {
        print(serial, "2 main prescaler from the 24 MHz external clock: the twelve dividers, 2 s each", crlf);
    }
    constexpr ClockDiv divs[] = {ClockDiv::div1, ClockDiv::div2, ClockDiv::div4, ClockDiv::div6,
                                 ClockDiv::div8, ClockDiv::div10, ClockDiv::div12, ClockDiv::div16,
                                 ClockDiv::div24, ClockDiv::div32, ClockDiv::div48, ClockDiv::div64};
    for (ClockDiv d : divs) {
        const uint32_t hz = SysClock::source_hz / clock_divisor(d);
        before_switch(hz, "24 MHz / prescaler");
        MainClock::prescale(d);
        hold_ms(2000);
        if (console_ok(hz)) print(serial, "     running ", hz, crlf);
    }
    retune(SysClock::hz);
    MainClock::prescale(ClockDiv::div1);
    back_to_boot();
    verdict("prescaler sweep completed: back at /1 on the boot clock (check the scope)",
            MainClock::source() == MainSource::extclk && CLKCTRL.MCLKCTRLB == 0);
}

// ---- 3: tune ----------------------------------------------------------------------
void t3_tune() {
    print(serial, "3 OSCHF manual tune at 16 MHz: steps -32 -16 0 +16 +31 (~0.4 %/step), 2 s each", crlf);
    if constexpr (board::clkout) {
        print(serial, "  bench (A5): 14.56, 15.22, 15.97, ~17.0, 17.96 MHz on PA7 - asymmetric, not 0.4 %/step", crlf);
    } else {
        print(serial, "  bench (DB A5): 14.56, 15.22, 15.97, ~17.0, 17.96 MHz - asymmetric, not 0.4 %/step", crlf);
    }
    retune(16'000'000);
    current_hz = 16'000'000;
    Oschf::set_hz(16'000'000);
    (void)MainClock::select(MainSource::oschf);
    // The console is retuned to the rate each step REALLY gives on this
    // part (bench, rev A5, scope): the curve is not 0.4 %/step - about
    // 0.28 %/step downward, 0.4 %/step upward. The data sheet's linear
    // 0.4 % is printed next to it for reference.
    struct Step { int8_t steps; uint32_t measured_hz; };
    constexpr Step table[] = {{-32, 14'560'000}, {-16, 15'220'000}, {0, 15'970'000},
                              {16, 17'020'000}, {31, 17'960'000}};
    for (const Step& st : table) {
        const int8_t s = st.steps;
        const uint32_t linear = static_cast<uint32_t>(16'000'000LL + 64'000LL * s);
        const uint32_t expected = st.measured_hz;
        print(serial, "  tune ", static_cast<int16_t>(s), " -> bench ~", expected, " Hz (0.4 %/step would be ",
              linear, ")", crlf);
        retune(expected);
        current_hz = expected;
        Oschf::tune(s);
        hold_ms(2000);
        print(serial, "     (console alive at the tuned rate)", crlf);
    }
    retune(16'000'000);
    Oschf::tune(0);
    const int8_t back = Oschf::tune();
    retune(24'000'000);
    Oschf::set_hz(24'000'000);
    back_to_boot();
    print(serial, "  tune register reads back ", static_cast<int16_t>(back), " after reset to 0", crlf);
    verdict("tune register round-trips (read back 0)", back == 0);
    // Past both ends, so the clamp is what is judged (a six-bit signed
    // field: -40 and +40 would wrap to +24 and -24 unclamped).
    Oschf::tune(-40);
    const int8_t m = Oschf::tune();
    Oschf::tune(40);
    const int8_t p = Oschf::tune();
    Oschf::tune(0);
    verdict("tune clamps -40 / +40 and reads back -32 / +31", m == -32 && p == 31);
}

// ---- 4: crystal vs OSCHF -----------------------------------------------------------
void t4_crystal_vs_oschf() {
    if constexpr (has_xoschf) {
        print(serial, "4 24 MHz: crystal (now) for 3 s, then OSCHF for 3 s - compare on the scope", crlf);
    } else {
        print(serial, "4 24 MHz: external clock (now) for 3 s, then OSCHF for 3 s", crlf);
    }
    hold_ms(3000);
    print(serial, "  switching to OSCHF 24 MHz (same baud)", crlf);
    retune(24'000'000);
    Oschf::set_hz(24'000'000);
    (void)MainClock::select(MainSource::oschf);
    hold_ms(3000);
    if constexpr (has_xoschf) {
        print(serial, "  OSCHF: stable=", Oschf::stable(), "  back to the crystal", crlf);
    } else {
        print(serial, "  OSCHF: stable=", Oschf::stable(), "  back to the external clock", crlf);
    }
    back_to_boot();
    verdict(has_xoschf ? "crystal re-selected after OSCHF" : "external clock re-selected after OSCHF",
            MainClock::source() == MainSource::extclk);
    if constexpr (board::clkout) {
        print(serial, "  (the scope's frequency readout: crystal within ppm, OSCHF within a few %)", crlf);
    }
}

// ---- 5: 32 kHz main clock ------------------------------------------------------------
void t5_32k() {
    if constexpr (board::clkout) {
        print(serial, "5 OSC32K as the main clock for 2 s (silent): ~32.768 kHz on PA7 (+-10 %)", crlf);
    } else {
        print(serial, "5 OSC32K as the main clock for 2 s (silent): ~32.768 kHz (+-10 %)", crlf);
    }
    retune(32'768);                 // cannot make the baud there: drains TX, BAUD the arithmetic's refusal
    current_hz = 32'768;                    // hold() stays timed: the console cannot talk
    Osc32k::run_standby(true);
    // At 32 kHz a 1024 Hz tick interrupt would never return (32 cycles
    // per tick): pause it, wait in raw cycles, resume after the return.
    Ticker::pause();
    (void)MainClock::select(MainSource::osc32k);
    delay_cycles(2u * 32768u);              // 2 s at 32.768 kHz
    retune(24'000'000);
    (void)SysClock::init();
    Ticker::resume();
    back_to_boot();
    verdict("back from the 32 kHz main clock", MainClock::source() == MainSource::extclk);
    if constexpr (board::xosc32k) {
        print(serial, "  XOSC32K: starting the crystal oscillator on PF0/PF1 (fitted here)...", crlf);
    } else {
        print(serial, "  XOSC32K: starting the crystal oscillator on PF0/PF1 (none fitted here)...", crlf);
    }
    // Forced on: unrequested, a fitted crystal would never read stable
    // either, and the verdict below could not tell the two boards apart.
    Xosc32k::start_crystal(Xosc32kStartup::cycles1k, false, true);
    const bool st = wait_ticks<P>([] { return Xosc32k::stable(); }, ticks_from_ms<P>(1500));
    Xosc32k::stop();
    if constexpr (board::xosc32k && board::xosc32k_runs) {
        print(serial, "  XOSC32K stable within 1.5 s: ", st ? "yes" : "no", crlf);
        verdict("XOSC32K result consistent with the board (fitted -> stable)", st);
    } else if constexpr (board::xosc32k) {
        print(serial, "  XOSC32K stable within 1.5 s: ", st ? "yes" : "no", crlf);
        skip("XOSC32K's start: the board says its crystal does not run "
             "(board.hpp's board::xosc32k_runs)");
    } else {
        print(serial, "  XOSC32K stable within 1.5 s: ", st ? "yes" : "no (not fitted, as expected)", crlf);
        verdict("XOSC32K result consistent with the board (not fitted -> not stable)", !st);
    }
}

// ---- 6: clock failure detection ----------------------------------------------------------
// The detector exists on the DB only; clock.hpp compiles the block out
// on the DA (no CLKCTRL_CFDEN_bm in its header) and so does this letter.
#if defined(CLKCTRL_CFDEN_bm)
volatile uint16_t cfd_hits = 0;
volatile uint8_t cfd_source_seen = 0xFF;

void t6_cfd() {
    print(serial, "6 clock failure detector on the main clock, forced by CFDTST:", crlf,
          "  expect: CLKOUT flat (hardware disables it), main clock -> OSCHF 4 MHz, flag + interrupt", crlf);
    cfd_hits = 0;
    ClockFailure::clear();
    ClockFailure::interrupt(true, /*nmi=*/false);
    ClockFailure::watch(CfdSource::main);
    // The data sheet says the fallback is OSCHF "changed back to its Reset
    // frequency" (4 MHz). Bench question: does FRQSEL really move? Capture
    // OSCHFCTRLA right after the event; the console is retuned for 4 MHz
    // on the data sheet's word, and this hold is TIMED (no key) because
    // we cannot know the rate until we read the register back.
    retune(4'000'000);
    ClockFailure::test(true);               // force the failure
    const bool saved_step = step_mode;
    step_mode = false;
    hold_ms(500);
    step_mode = saved_step;
    const MainSource after = MainClock::source();
    const bool flagged = ClockFailure::failed();
    const uint16_t hits = brio::whole<P>(cfd_hits);   // two bytes the re-triggering vector writes
    const uint8_t a = CLKCTRL.MCLKCTRLA;
    const uint8_t oschf_after = CLKCTRL.OSCHFCTRLA;    // FRQSEL bits 5:2: 0x3 = 4 MHz, 0x9 = 24 MHz
    // recovery
    ClockFailure::test(false);
    ClockFailure::interrupt(false);
    ClockFailure::stop();
    ClockFailure::clear();
    retune(24'000'000);
    back_to_boot();
    print(serial, "  after the forced failure: source=", hex(static_cast<uint8_t>(after)),
          " (OSCHF=0)  CLKOUT bit=", (a & CLKCTRL_CLKOUT_bm) ? 1 : 0, "  flag=", flagged,
          "  isr hits=", hits, "  source seen by isr=", hex(cfd_source_seen), crlf);
    const uint8_t frqsel = static_cast<uint8_t>((oschf_after >> 2) & 0x0F);
    print(serial, "  OSCHF FRQSEL after the event: ", hex(frqsel),
          " (0x3 = 4 MHz = the data sheet's reset frequency, 0x9 = 24 MHz = unchanged)", crlf);
    verdict("main clock switched to OSCHF", after == MainSource::oschf);
    verdict("CLKOUT disabled by the CFD event", (a & CLKCTRL_CLKOUT_bm) == 0);
    verdict("CFD interrupt ran at least once", hits >= 1);
    verdict("recovered: crystal re-selected, CLKOUT on", MainClock::source() == MainSource::extclk &&
            (CLKCTRL.MCLKCTRLA & CLKCTRL_CLKOUT_bm));
    print(serial, "  (interrupts re-trigger every 10 OSC32K cycles while the condition holds: hits >> 1 is normal)", crlf);

    // The detector watching XOSC32K, printed and not judged (the finding
    // below), on a board whose 32 kHz crystal runs:
    // the crystal started, the failure forced as 12.3.7.3.1's run-time test
    // prescribes (the test bit written with the enable, one store) - the
    // flag polled, the main clock (the HF crystal) left where it is, the
    // detector watching another source; then its interrupt, which
    // re-triggers every 10 OSC32K cycles (0.3 ms) while the condition
    // holds, so at least one entry in 20 ms; then the test bit cleared with
    // the crystal running: no entry in the next 20 ms. Last, the crystal itself stopped under
    // the watch - whether that raises the flag is printed, a finding (the
    // chapter gives the detection no time for this source).
    if constexpr (board::xosc32k && board::xosc32k_runs) {
        const bool saved_step6 = step_mode;   // the holds below are timed, never a key
        step_mode = false;
        Xosc32k::start_crystal(Xosc32kStartup::cycles1k, false, true);
        const bool xup = wait_ticks<P>([] { return Xosc32k::stable(); }, ticks_from_ms<P>(1500));
        // 12.3.7.3.1's run-time test, its steps as the section numbers them:
        // the detector off, the source chosen, the flag cleared (1, 2),
        // CFDTST and CFDEN in one store (3), the flag awaited (4) - polled,
        // the interrupt off, so the flag is judged apart from its vector.
        ClockFailure::interrupt(false);
        ClockFailure::stop();
        ClockFailure::clear();
        ClockFailure::watch(CfdSource::xosc32k, /*forced=*/true);
        hold_ms(20);
        const bool flagged = ClockFailure::failed();
        const MainSource during = MainClock::source();
        // The condition holds while CFDTST does: with the interrupt on, it
        // re-triggers every ten OSC32K cycles (12.3.7.2), some sixty
        // entries in 20 ms - at least one.
        cli(); cfd_hits = 0; sei();
        ClockFailure::clear();
        ClockFailure::interrupt(true, /*nmi=*/false);
        hold_ms(20);
        const uint16_t forced_hits = brio::whole<P>(cfd_hits);
        // Steps 5 and 6 for this source: the detector off, the test bit
        // cleared, the detector on again watching the running crystal.
        ClockFailure::stop();
        ClockFailure::clear();
        ClockFailure::watch(CfdSource::xosc32k);
        hold_ms(2);                          // an entry already raised taken
        const uint16_t settled = brio::whole<P>(cfd_hits);
        hold_ms(20);
        const uint16_t quiet_hits = static_cast<uint16_t>(brio::whole<P>(cfd_hits) - settled);
        Xosc32k::stop();
        hold_ms(20);
        const uint16_t stop_hits = static_cast<uint16_t>(brio::whole<P>(cfd_hits) - settled - quiet_hits);
        ClockFailure::interrupt(false);
        ClockFailure::stop();
        ClockFailure::clear();
        step_mode = saved_step6;
        // A FINDING, not a verdict: on the AVR128DB64 (rev A5) the flag
        // never rose on this source in either order (docs/avrxt/clkctrl.md),
        // while the main-clock legs above pass; what settles it is
        // Microchip's answer or another die's run.
        print(serial, "  finding - the detector on XOSC32K (CFDSRC 0x2, the crystal stable ",
              xup ? "yes" : "NO", "), 12.3.7.3.1's order (CFDEN off, flag cleared, CFDTST with CFDEN in "
              "one store), the flag polled after 20 ms: ", flagged ? "set" : "CLEAR", ", main source ",
              hex(static_cast<uint8_t>(during)), "; the interrupt then on: ", forced_hits,
              " entries in 20 ms forced, ", quiet_hits, " unforced on the running crystal; the crystal "
              "stopped: ", stop_hits, " entries in 20 ms", crlf);
        skip("the detector on XOSC32K: a finding on this die (printed above), not judged");
    } else {
        skip("the detector on XOSC32K: no running 32 kHz crystal on this board");
    }
}
#else
void t6_cfd() {
    print(serial, "6 clock failure detector", crlf);
    skip("this part has none (CLKCTRL.MCLKCTRLC and the CFD flag are AVR DB only)");
}
#endif

// ---- 7: PLL and status ---------------------------------------------------------------------
void t7_pll_status() {
    print(serial, "7 PLL x2 from OSCHF 24 MHz (no requester: PLLS expected 0 - needs the TCD), status bits", crlf);
    Oschf::set_hz(24'000'000);              // OSCHF is not the main clock now: free to use as PLL input
    (void)Pll::start(PllSource::oschf, PllMultiplier::x2);
    hold_ms(5);
    const bool locked = Pll::locked();
    Pll::stop();
    print(serial, "  PLLS=", locked, " (informative)", crlf);
    const uint8_t st = CLKCTRL.MCLKSTATUS;
    print(serial, "  MCLKSTATUS=", hex(st), ": PLLS=", (st >> 5) & 1, " EXTS=", (st >> 4) & 1,
          " XOSC32KS=", (st >> 3) & 1, " OSC32KS=", (st >> 2) & 1, " OSCHFS=", (st >> 1) & 1,
          " SOSC=", st & 1, crlf);
    verdict(has_xoschf ? "EXTS set (crystal running)" : "EXTS set (external clock running)",
            (st & CLKCTRL_EXTS_bm) != 0);
    // MEASURED: OSCHFS reads 0 while OSCHF is not the main clock and
    // nobody requests it, RUNSTDBY notwithstanding - the status follows
    // the REQUEST, exactly as the register note says of the signal; it
    // reads 1 whenever OSCHF is the main clock (test 4).
    print(serial, "  OSCHFS=", (st >> 1) & 1, " with OSCHF idle and RUNSTDBY on (finding: status follows the request)", crlf);
    verdict("not switching", (st & CLKCTRL_SOSC_bm) == 0);
    Oschf::run_standby(false);
    const bool off = (CLKCTRL.OSCHFCTRLA & CLKCTRL_RUNSTDBY_bm) == 0;
    Oschf::run_standby(true);
    verdict("OSCHF RUNSTDBY writable through CCP", off && (CLKCTRL.OSCHFCTRLA & CLKCTRL_RUNSTDBY_bm));
}


// ---- 8, 9: the 32.768 kHz crystal (the board that fits one) ------------------------
// The ruler of both letters: a TCD period on WOA (PA4, the DEFAULT route,
// half duty) read back as a pin event by a TCB counting CLK_PER. The TCD
// counts a known number of cycles of ITS clock per period and the TCB
// counts CLK_PER across the same period, so the reading IS the ratio of
// the two clocks. In frequency mode the TCB restarts at each edge, so the
// sum of consecutive captures telescopes: n periods summed carry the
// quantization of one capture (two ticks), not of n.
using Ruler = Tcd<0>;
using RulerPin = Pin<'A', 4>;
using ChRuler = EventChannel<0>;          // PORTA pin events: channels 0-1
using MeterTcb = Tcb<0>;
using Meter = FrequencyMeter<MeterTcb>;

/// The TCD in one ramp, 4096 counter ticks a period, WOA high for half.
bool ruler_start(TcdClock src, TcdSyncPrescaler sp, TcdCountPrescaler cp) {
    TcdConfig c{};
    c.route = TcdRoute::def;
    c.clock = src;
    c.sync_prescaler = sp;
    c.count_prescaler = cp;
    c.waveform = TcdWaveform::one_ramp;
    c.compare_a_set = 100;
    c.compare_a_clear = 2147;
    c.compare_b_set = 2148;
    c.compare_b_clear = 4095;
    c.enable_woa = true;
    if (!Ruler::init(c)) return false;
    ChRuler::source(EvPin<RulerPin>{});
    // The meter's init turns its CAPT interrupt on and no TCB vector is
    // bound here: armed and closed again with interrupts off.
    cli();
    Meter::init(clock, ChRuler{});
    MeterTcb::enable_capt_interrupt(false);
    sei();
    return true;
}

void ruler_stop() {
    (void)Ruler::release();
    MeterTcb::disable();
    ChRuler::off();
}

/// A wait at a 32 kHz CLK_PER, where the Ticker is paused (its 1024 Hz
/// interrupt cannot be served in 32 cycles): the PIT keeps counting with
/// its interrupt off, so its flag is polled and its periods counted, at
/// most `periods` of them. A turn of the poll slower than a PIT period
/// misses periods, which makes the bound longer, never shorter. True when
/// done() held, asked once more after the last period.
template <typename F>
bool wait_pit_periods(F done, uint16_t periods) {
    Pit::clear_flag();
    uint16_t seen = 0;
    while (!done()) {
        if (Pit::flag()) {
            Pit::clear_flag();
            if (++seen >= periods) return done();
        }
    }
    return true;
}

/// The sum of `n` consecutive periods in CLK_PER ticks, after `discard`
/// captures (the first closes a period begun before the meter was
/// armed); 0 when the signal stopped. Each capture is waited for at most
/// `ticks` periods of the kernel tick - on the tick itself, or, with the
/// Ticker paused (a 32 kHz CLK_PER), on the PIT's periods, the same
/// period counted by wait_pit_periods().
uint32_t ruler_sum(uint8_t n, uint8_t discard, uint16_t ticks, bool ticker_paused) {
    MeterTcb::clear_capt();
    uint32_t sum = 0;
    const auto capt = [] { return MeterTcb::capt_flag(); };
    for (uint8_t i = 0; i < static_cast<uint8_t>(n + discard); ++i) {
        const bool came = ticker_paused ? wait_pit_periods(capt, ticks) : wait_ticks<P>(capt, ticks);
        if (!came) return 0;
        const uint16_t t = Meter::period_ticks();
        if (i >= discard) sum += t;
    }
    return sum;
}

/// The clock under test against CLK_PER in parts per million: a reading
/// of `ticks` where the nominal rate would have read `nominal / 1e6`
/// (positive: the clock under test runs fast).
int32_t ppm_of(uint32_t ticks, uint64_t nominal_ticks_x1e6) {
    if (ticks == 0) return INT32_MIN;
    const int64_t num = static_cast<int64_t>(nominal_ticks_x1e6) -
                        static_cast<int64_t>(ticks) * 1'000'000LL;
    return static_cast<int32_t>(num / static_cast<int64_t>(ticks));
}

/// XOSC32K started forced on (nothing requests it yet) and waited for,
/// at most 1.5 s on the kernel tick; stopped again when it does not come
/// up, so a failed start leaves nothing enabled.
bool xosc32k_up() {
    Xosc32k::start_crystal(Xosc32kStartup::cycles1k, false, true);
    if (wait_ticks<P>([] { return Xosc32k::stable(); }, ticks_from_ms<P>(1500))) return true;
    Xosc32k::stop();
    return false;
}

// One tune step of OSCHF is 0.4 % (DS40002183A table 37-10, %CAL), and the
// auto-tune corrects by one step whenever its 1 MHz versus 1.024 kHz check
// sees an error (11.3.5): a tuned OSCHF sits within one step of the
// target. The two crystals add their tolerances - a 32.768 kHz tuning
// fork and the board's 24 MHz oscillator, neither part number on record,
// 100 ppm each allowed - and the reading's quantization is two ticks in
// 32 x 32768 (0.06 ppm).
constexpr int32_t one_step_ppm = 4000;
constexpr int32_t crystals_ppm = 200;

// The second ruler of letter 8: the RTC counting the 32.768 kHz crystal,
// its overflow every 32768 cycles latching a TCB cascade at CLK_PER - so
// CLK_PER itself (OSCHF, as the main clock) is what is timed, against the
// crystal the auto-tune uses, with no other clock requested.
using WideLo = Tcb<1>;
using WideHi = Tcb<2>;
using Wide = CascadedCounter<WideLo, WideHi>;
using ChCarry = EventChannel<2>;
using ChSnap = EventChannel<3>;

/// The cascade read as CLK_PER cycles, at the rate letter 8 B runs it
/// (OSCHF tuned near 24 MHz): the ruler of the wait that times the TUNE
/// copy. A software snapshot shares the channel with the RTC's overflow,
/// so it is read only between two windows.
struct WideRuler {
    static uint32_t now() { return Wide::read(); }
    static constexpr uint32_t hz() { return 24'000'000u; }
};

/// CLK_PER ticks across `n` overflows of a 32768-cycle RTC period; 0 when
/// a stamp did not come. Each stamp, one second apart, is waited for at
/// most 2 s on the kernel tick (its PIT counts the same crystal, its
/// interrupt on: letter 8 B never pauses it).
uint32_t xtal_window(uint8_t n) {
    auto stamp = [](uint32_t& out) {
        WideLo::clear_capt();
        WideHi::clear_capt();
        if (!wait_ticks<P>([] { return WideLo::capt_flag() && WideHi::capt_flag(); },
                           ticks_from_ms<P>(2000))) {
            return false;
        }
        out = Wide::captured();
        return true;
    };
    uint32_t first = 0, last = 0;
    if (!stamp(first)) return 0;
    for (uint8_t i = 0; i < n; ++i) {
        if (!stamp(last)) return 0;
    }
    return last - first;
}

/// OSCHF (the main clock) against the crystal in ppm, over `n` seconds.
int32_t oschf_vs_xtal(uint8_t n) {
    const uint32_t t = xtal_window(n);
    if (t == 0) return INT32_MIN;
    const int64_t want = static_cast<int64_t>(n) * 24'000'000LL;
    return static_cast<int32_t>((static_cast<int64_t>(t) - want) * 1'000'000LL / want);
}

void t8_autotune() {
    print(serial, "8 OSCHF auto-tune against the 32.768 kHz crystal", crlf);
    if constexpr (!board::xosc32k_runs) {
        skip("the auto-tune: the board's 32.768 kHz crystal is fitted but does not run "
             "(board.hpp's board::xosc32k_runs)");
        return;
    }
    Xosc32k::stop();
    (void)Oschf::set_hz(24'000'000);
    Oschf::autotune(false);
    Oschf::tune(0);

    // A: CLK_PER = the external clock, the TCD on OSCHF. The TUNE sweep is
    // printed, not judged: at the step nearest 24 MHz OSCHF runs at the
    // external clock's rate exactly on this board (clkctrl.md: it locks to
    // EXTCLK while EXTCLK is CLK_PER) - a fact of the die's calibration
    // and the coupling, with no bound of record to judge it by.
    constexpr uint8_t n = 8;
    constexpr uint64_t nominal = static_cast<uint64_t>(n) * 32768u * 1'000'000u;
    const bool ruler = ruler_start(TcdClock::oschf, TcdSyncPrescaler::div8, TcdCountPrescaler::div1);
    verdict("the TCD ruler runs (TCD on OSCHF, TCB at CLK_PER)", ruler);
    // A period of the ruler is 32768 OSCHF cycles, 1.37 ms: each capture
    // waited for at most 10 ms.
    constexpr uint16_t capt_ticks = static_cast<uint16_t>(ticks_from_ms<P>(10));
    int32_t sweep[13];
    for (int8_t t = -6; t <= 6; ++t) {
        Oschf::tune(t);
        delay_us(clock, 2000);
        sweep[t + 6] = ppm_of(ruler_sum(n, 2, capt_ticks, false), nominal);
    }
    // The auto-tune with no crystal running: 11.5.5 says the crystal must
    // be enabled for it to work - so OSCHF stays where TUNE -16 put it.
    Oschf::tune(-16);
    delay_us(clock, 2000);
    const int32_t a_detuned = ppm_of(ruler_sum(n, 2, capt_ticks, false), nominal);
    Oschf::autotune(true);
    hold_ms(1000);
    const int32_t a_no_xtal = ppm_of(ruler_sum(n, 2, capt_ticks, false), nominal);
    Oschf::autotune(false);
    Oschf::tune(0);
    ruler_stop();
    print(serial, "  A: OSCHF on the TCD against the external clock as CLK_PER, ppm by TUNE:",
          crlf, "   ");
    for (int8_t t = -6; t <= 6; ++t) print(serial, " ", static_cast<int16_t>(t), ":", sweep[t + 6]);
    print(serial, crlf, "     TUNE -16 ", a_detuned, "; AUTOTUNE on with no 32k crystal running ",
          a_no_xtal, crlf);
    verdict("without a running crystal the auto-tune leaves OSCHF where TUNE put it "
            "(within one step)",
            a_detuned != INT32_MIN && a_no_xtal != INT32_MIN &&
                a_no_xtal - a_detuned > -one_step_ppm && a_no_xtal - a_detuned < one_step_ppm);

    // B: CLK_PER = OSCHF, timed against the crystal through the RTC; the
    // external clock requested by a TCD only where a leg says so. Nothing
    // is printed until B ends: TUNE -16 is beyond the console's tolerance.
    const bool xosc = xosc32k_up();
    verdict("XOSC32K runs (started forced on, stable within 1.5 s)", xosc);
    if (!xosc) {
        return;
    }
    // The console falls silent before OSCHF becomes CLK_PER below; nothing
    // prints between here and the end of B.
    if (!drained_for_window()) {
        Xosc32k::stop();
        Ticker::init();
        return;
    }
    RtcClock::select(RtcSource::xosc32k);
    (void)Rtc::init({.prescaler = RtcPrescaler::div1, .period = 32767});
    Wide::init(TcbClock::div1, ChCarry{}, ChSnap{});
    ChSnap::source(Rtc::OvfEvent{});
    Wide::reset();
    TcdConfig ext{};
    ext.clock = TcdClock::extclk;
    ext.compare_b_clear = 4095;
    auto request_extclk = [&ext](bool on) {
        if (on) (void)Ruler::init(ext);
        else (void)Ruler::release();
    };
    (void)MainClock::select(MainSource::oschf);
    const int32_t b_free = oschf_vs_xtal(2);
    request_extclk(true);
    const int32_t b_free_ext = oschf_vs_xtal(2);
    request_extclk(false);
    Oschf::tune(-16);
    const int32_t b_detuned = oschf_vs_xtal(2);
    Oschf::autotune(true);
    hold_ms(1500);
    const int32_t b_tuned = oschf_vs_xtal(2);
    request_extclk(true);
    const int32_t b_tuned_ext = oschf_vs_xtal(2);
    request_extclk(false);
    // AUTOTUNE cleared: TUNE takes the auto-tune's last value (11.5.6) -
    // but not at once. Timed here on the cascade: from the clear to the
    // first read that differs from the -16 written before, half a second
    // at most.
    // The RTC's overflow is taken off the snapshot channel for the wait, so
    // every read of the ruler is a software snapshot alone, and put back
    // for the window that follows.
    const int8_t before = Oschf::tune();
    ChSnap::off();
    Oschf::autotune(false);
    int8_t settled = before;
    const std::optional<uint32_t> copy_cycles = cycles_until<WideRuler>(
        [&settled, before] {
            settled = Oschf::tune();
            return settled != before;
        },
        500'000u);
    ChSnap::source(Rtc::OvfEvent{});
    const uint32_t copy_us = copy_cycles ? *copy_cycles / 24u : 500'000u;
    const int32_t b_held = oschf_vs_xtal(2);
    const int8_t settled_later = Oschf::tune();
    Oschf::tune(0);
    (void)SysClock::init();                            // the external clock again
    Rtc::disable();
    WideLo::disable();
    WideHi::disable();
    ChSnap::off();
    ChCarry::off();
    // Back to the internal oscillator through Ticker::init() alone: XOSC32KS
    // still reads 1 for a while after the stop, and preferred() names
    // OSC32K all the same because the oscillator is no longer enabled
    // (rtc.hpp) - the sequence that froze every later Ticker hold of this
    // letter while preferred() asked the status alone.
    Xosc32k::stop();
    Ticker::init();

    // The driver's clear waits the copy out (clock.hpp's autotune()): a
    // TUNE written at once after it must stay written. Eight tries, each a
    // value the auto-tune's own (near 0 here) is not.
    uint8_t kept = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        Oschf::autotune(true);
        delay_us(clock, 10'000);
        Oschf::autotune(false);
        Oschf::tune(5);
        delay_us(clock, 10'000);
        if (Oschf::tune() == 5) ++kept;
        Oschf::tune(0);
    }
    print(serial, "  B: OSCHF as CLK_PER against the crystal (RTC), ppm: TUNE 0 ", b_free,
          " (a TCD requesting the external clock: ", b_free_ext, "); TUNE -16 ", b_detuned,
          "; AUTOTUNE on ", b_tuned, " (the TCD on the external clock: ", b_tuned_ext,
          "); AUTOTUNE off ", b_held, crlf,
          "     TUNE after AUTOTUNE off: ", static_cast<int16_t>(before), " until ",
          copy_us, copy_cycles ? " us later, then " : " us (no change seen), then ",
          static_cast<int16_t>(settled),
          "; two seconds on: ", static_cast<int16_t>(settled_later), crlf,
          "     a TUNE of 5 written at once after the clear, then read 10 ms on: kept ", kept,
          " of 8", crlf);
    verdict("every reading came back",
            b_free != INT32_MIN && b_free_ext != INT32_MIN && b_detuned != INT32_MIN &&
                b_tuned != INT32_MIN && b_tuned_ext != INT32_MIN && b_held != INT32_MIN);
    // 16 steps of at least the DB's measured 0.28 %/step downward: 4.5 %,
    // less a factory error of a few tenths of a per cent.
    verdict("TUNE -16 takes OSCHF more than 2 % below the crystal", b_detuned < -20'000);
    verdict("the auto-tune brings it back within one tune step of the crystal (4000 ppm)",
            b_tuned > -one_step_ppm && b_tuned < one_step_ppm);
    verdict("and holds it there with a TCD requesting the external clock",
            b_tuned_ext > -one_step_ppm && b_tuned_ext < one_step_ppm);
    verdict("AUTOTUNE cleared, OSCHF keeps the tuned rate (within one step)",
            b_held > -one_step_ppm && b_held < one_step_ppm);
    // The auto-tune's value is the step nearest 24 MHz: within the
    // factory calibration's few per cent of 0, 8 steps either way.
    verdict("TUNE reads the auto-tune's value once the clear has returned",
            settled == settled_later && settled > -8 && settled < 8);
    verdict("a TUNE written right after the clear is kept (the driver waits the copy out)",
            kept == 8);
}

/// Letter 9's watchdog legs: the clock source waits under a watchdog the
/// program arms (Watchdog::arm(): CTRLA reads as the fuse would make it,
/// 22.3.1, and the program's can be switched off again), synchronized first
/// (sync(), 22.3.6) except in the leg that stages the synchronization. "No
/// reset" is the letter going on to its verdicts: a reset restarts the
/// suite at its banner instead.
///
/// THE 32 kHz PATH, Clock<xosc32k>::init() with the board's crystal, whose
/// CSUT alone is 64K cycles, 2 s:
///  - Normal mode at 8 ms, 16 ms and 1 s: the wait gives a WDR at its
///    construction, one right after the switch and one at every poll, the
///    crystal is taken, no reset. Under 8 ms the longest stretch between two
///    WDRs is 1.53 watchdog cycles and the switch's own length below 0.56
///    of one, 5.47 cycles left (the arithmetic beside xosc32k_start_polls in
///    avrxt/clock.hpp). A WDR right after init() and the watchdog off,
///    before the init's own tail can outlast 8 ms.
///  - Window mode, 1 s closed and 1 s open: no WDR; the wait is cut to what
///    is left of half the open period - 512 watchdog cycles, 16384 CPU
///    cycles of OSC32K (the watchdog's clock is OSC32K / 32, 22.1, 26.2) -
///    once the 129 cycles outside the polls are deducted:
///    (16384 - 129) / 9 = 1806 polls; the crystal refused, OSC32K the
///    fallback, no reset. Timed by TCB0 counting CLK_PER from the arm to
///    init()'s return, counted in the release listing at LDS three cycles:
///    at most 1030 counts at 24 MHz before the switch (init's entry, the
///    crystal's start, the SourceWait's construction with its division, 906,
///    and select()'s write), then on OSC32K the 129, the polls at 9 cycles,
///    16254, init()'s return on the refusal (39) and the read (4) - 17456 -
///    and 32 for the switch, which the chapter does not time (12.3.2): one
///    watchdog cycle of OSC32K, a switch longer than that a finding. At
///    least the polls at 8 cycles, 14448: a wait asked once or cut short
///    fails it. TCB0 counts 16 bits in its periodic mode to a TOP of 0xFFFF,
///    so a wait past 65535 counts would alias: CAPT, which the TOP match
///    sets in that mode (avrxt/tcb.hpp's TcbMode::periodic), is cleared at
///    the start and judged clear.
///  - A CTRLA write still synchronizing (STATUS.SYNCBUSY): Watchdog::off()
///    and, at once, a SourceWait of 1000 polls - its constructor waits the
///    synchronization out and takes the configuration in force, the
///    watchdog off, so the whole budget is left and nothing is kicked; then
///    Watchdog::arm() to 16 ms Normal mode and at once the same: the budget
///    whole, kicked at every poll. SYNCBUSY read set before each
///    construction (the stage happened) and clear after it.
/// THE HIGH-FREQUENCY PATH, Clock::init()'s budget for XOSCHF or the DA's
/// external clock, staged with a mask nothing raises:
/// SourceWait(0xFFFF, SysClock::wdt_cycles, source_wait_own_cycles)
/// .clkctrl(0), 65535 polls of 9 to 10 cycles at 24 MHz, 24.6 to 27.3 ms:
///  - Normal mode at 8, 16 and 32 ms: no reset, the wait runs out (false);
///    an unserved wait of that length resets the part under 8 and 16 ms
///    (8 and 16 watchdog cycles at the 1.024 kHz 10 % fast are 7.1 and
///    14.2 ms); under 32 ms (28.4 ms at the fastest) it may not, so that
///    leg judges only that the served wait runs out with no reset. Each
///    wait's length judged on the kernel's tick, the PIT's 1024 Hz from
///    OSC32K or the 32 kHz crystal, at most 10 % slow: 24.6 ms at the
///    fewest cycles, x 0.9216 = 22.6 ticks, less one of quantization - at
///    least 21 ticks, where a wait asked once reads 0.
///  - Window mode, 16 ms closed and 16 ms open: the wait cut to half the
///    open period, 8 watchdog cycles at the fewest CPU cycles a watchdog
///    cycle lasts (oschf_cycles_per_wdt(): 19176), 153408 cycles, less the
///    1400 outside the polls - 16889 polls - and timed on the kernel's
///    tick: the wait lasts at most the 153408 cycles, 6.4 ms at 24 MHz from
///    the crystal, 7.2 ticks of a PIT up to 10 % fast, and one tick of
///    quantization: at most 9 ticks; at least 16889 polls of 8 cycles,
///    5.63 ms, x 0.9216 less one, 4 ticks.
void t9_watchdog() {
    print(serial, "  the same init under a watchdog: Normal mode at 8 ms, 16 ms, 1 s, then "
                  "Window mode - silent for about 8 s", crlf);
    using Xtal32 = Clock<ClockSource::xosc32k, 32768>;
    const auto normal_leg = [](WdtTime t, bool& ok, MainSource& src) {
        Xosc32k::stop();
        retune(32'768);
        Ticker::pause();
        const bool armed = Watchdog::arm(t) && Watchdog::sync();
        ok = Xtal32::init();
        Watchdog::clear();
        src = MainClock::source();
        const bool off = Watchdog::off() && Watchdog::sync();
        retune(24'000'000);
        (void)SysClock::init();
        Ticker::resume();
        back_to_boot();
        Xosc32k::stop();
        return armed && off;
    };
    bool ok8 = false, ok16 = false, ok1s = false;
    MainSource src8{}, src16{}, src1s{};
    const bool ctl8 = normal_leg(WdtTime::ms8, ok8, src8);
    const bool ctl16 = normal_leg(WdtTime::ms16, ok16, src16);
    const bool ctl1s = normal_leg(WdtTime::s1, ok1s, src1s);

    // Window mode on the 32 kHz path.
    Xosc32k::stop();
    retune(32'768);
    Ticker::pause();
    (void)MeterTcb::init({.mode = TcbMode::periodic, .clock = TcbClock::div1, .compare = 0xFFFF});
    MeterTcb::count(0);
    const bool armed_w = Watchdog::arm(WdtTime::s1, WdtTime::s1) && Watchdog::sync();
    MeterTcb::count(0);
    MeterTcb::clear_capt();
    const bool window_ok = Xtal32::init();
    const uint16_t window_cycles = MeterTcb::count();
    const bool window_wrapped = MeterTcb::capt_flag();
    const MainSource window_src = MainClock::source();
    const bool window_off = Watchdog::off() && Watchdog::sync();
    MeterTcb::disable();
    retune(24'000'000);
    (void)SysClock::init();
    Ticker::resume();
    back_to_boot();
    Xosc32k::stop();

    // A CTRLA write still synchronizing: the constructor waits it out and
    // decides from the configuration in force.
    const auto sync_leg = [](bool arm, bool& staged, bool& synced, uint32_t& left, bool& kicks) {
        const bool wrote = arm ? Watchdog::arm(WdtTime::ms16) : Watchdog::off();
        staged = Watchdog::busy();
        SourceWait w(1000u, SysClock::wdt_cycles, source_wait_own_cycles);
        synced = !Watchdog::busy();
        left = w.left();
        kicks = w.kicks();
        const bool off = Watchdog::off() && Watchdog::sync();
        return wrote && off;
    };
    bool st_off = false, sy_off = false, k_off = true, st_on = false, sy_on = false, k_on = false;
    uint32_t left_off = 0, left_on = 0;
    const bool ctl_off = Watchdog::arm(WdtTime::ms16) && Watchdog::sync() &&
                         sync_leg(false, st_off, sy_off, left_off, k_off);
    const bool ctl_on = sync_leg(true, st_on, sy_on, left_on, k_on);

    // The high-frequency path's budget, a mask nothing raises.
    const auto hf_leg = [](WdtTime period, WdtTime window, uint32_t& ticks) {
        const bool armed = Watchdog::arm(period, window) && Watchdog::sync();
        const uint32_t t0 = P::now();
        SourceWait w(0xFFFFu, SysClock::wdt_cycles, source_wait_own_cycles);
        const bool seen = w.clkctrl(0u);
        ticks = P::now() - t0;
        if (window == WdtTime::off) {
            Watchdog::clear();   // Normal mode: a WDR is safe whenever it comes
        }
        const bool off = Watchdog::off() && Watchdog::sync();
        return armed && off && !seen;
    };
    uint32_t t8 = 0, t16 = 0, t32 = 0, tw = 0;
    const bool hf8 = hf_leg(WdtTime::ms8, WdtTime::off, t8);
    const bool hf16 = hf_leg(WdtTime::ms16, WdtTime::off, t16);
    const bool hf32 = hf_leg(WdtTime::ms32, WdtTime::off, t32);
    const bool hfw = hf_leg(WdtTime::ms16, WdtTime::ms16, tw);

    print(serial, "  32 kHz path, Normal mode: 8 ms ", ok8 ? "taken" : "REFUSED", ", 16 ms ",
          ok16 ? "taken" : "REFUSED", ", 1 s ", ok1s ? "taken" : "REFUSED", "; Window mode: init ",
          window_ok ? "true" : "false", ", source ", hex(static_cast<uint8_t>(window_src)), " after ",
          window_cycles, " CLK_PER cycles", crlf);
    print(serial, "  high-frequency path: the wait ran ", t8, ", ", t16, ", ", t32,
          " ticks under 8, 16, 32 ms; ", tw, " under the 16 ms window", crlf);
    verdict("the watchdog armed, synchronized and switched off around each leg",
            ctl8 && ctl16 && ctl1s && armed_w && window_off);
    verdict("NORMAL MODE ON THE 32 kHz PATH: THE INIT SERVES 8 ms, 16 ms AND 1 s WATCHDOGS through the "
            "crystal's 2 s start - the crystal taken each time, the part not reset",
            ok8 && ok16 && ok1s && src8 == MainSource::xosc32k && src16 == MainSource::xosc32k &&
                src1s == MainSource::xosc32k);
    // The Window leg's bounds (the comment above): 1806 polls, at most 1030
    // counts before the switch, 129 + 39 + 4 around the polls after it and
    // 32 for the switch; at least the polls at 8 cycles.
    constexpr uint16_t w32_polls = (16384u - xosc32k_outside_cycles) / source_poll_cycles_most;
    static_assert(w32_polls == 1806u, "the cut of the 1 s window's half");
    constexpr uint16_t w32_most = static_cast<uint16_t>(1030u + xosc32k_outside_cycles +
                                                        w32_polls * source_poll_cycles_most + 39u + 4u + 32u);
    constexpr uint16_t w32_least = static_cast<uint16_t>(w32_polls * source_poll_cycles_least);
    static_assert(w32_most == 17488u && w32_least == 14448u, "the arithmetic above");
    print(serial, "  a CTRLA write still synchronizing: off ", st_off ? "staged" : "NOT STAGED", ", ",
          left_off, " polls left, ", k_off ? "KICKED" : "not kicked", "; Normal ",
          st_on ? "staged" : "NOT STAGED", ", ", left_on, " polls left, ",
          k_on ? "kicked" : "NOT KICKED", crlf);
    verdict("WINDOW MODE ON THE 32 kHz PATH: NO WDR, the wait cut to what is left of half the open "
            "period (1806 polls), the crystal refused, OSC32K the fallback, the part not reset - "
            "14448 to 17488 CLK_PER counts from the arm to init()'s return",
            !window_ok && window_src == MainSource::osc32k && !window_wrapped &&
                window_cycles >= w32_least && window_cycles <= w32_most);
    verdict("A CTRLA WRITE STILL SYNCHRONIZING IS WAITED OUT, NOT REFUSED: after Watchdog::off() the "
            "whole budget and no WDR, after arm(16 ms) the whole budget and a WDR at every poll "
            "(SYNCBUSY set before each construction, clear after)",
            ctl_off && ctl_on && st_off && sy_off && st_on && sy_on && left_off == 1000u && !k_off &&
                left_on == 1000u && k_on);
    verdict("NORMAL MODE ON THE HIGH-FREQUENCY PATH: 65535 polls (24.6 to 27.3 ms) served under 8, 16 "
            "and 32 ms watchdogs - the wait ran out, at least 21 ticks each, the part not reset",
            hf8 && hf16 && hf32 && t8 >= 21u && t16 >= 21u && t32 >= 21u);
    verdict("WINDOW MODE ON THE HIGH-FREQUENCY PATH: the wait ended within half the open period, 8 "
            "watchdog cycles - 4 to 9 ticks of the PIT",
            hfw && tw >= 4u && tw <= 9u);
    verdict("back on the external clock", MainClock::source() == MainSource::extclk);
}

void t9_xosc32k_main() {
    print(serial, "9 Clock<xosc32k> as the main clock: CLK_PER timed against the 24 MHz external "
                  "clock (TCD on EXTCLK, 1048576 cycles a period on PA4) - silent for about 4 s",
          crlf);
    if constexpr (!board::xosc32k_runs) {
        skip("XOSC32K as the main clock: the board's 32.768 kHz crystal is fitted but does "
             "not run (board.hpp's board::xosc32k_runs)");
        return;
    }
    Xosc32k::stop();                        // the init starts it from scratch
    const bool ruler = ruler_start(TcdClock::extclk, TcdSyncPrescaler::div8, TcdCountPrescaler::div32);
    verdict("the ruler runs (TCD on EXTCLK, TCB at CLK_PER)", ruler);
    if (!ruler) return;

    using Xtal32 = Clock<ClockSource::xosc32k, 32768>;
    constexpr uint8_t n = 32;
    retune(32'768);                 // cannot make the baud there: drains TX, BAUD the arithmetic's refusal
    current_hz = 32'768;
    Ticker::pause();                        // a 1024 Hz tick cannot be served at 32 kHz
    const bool init_ok = Xtal32::init();
    const MainSource src = MainClock::source();
    // A period of the ruler is 1048576 external-clock cycles, 43.7 ms
    // (1432 CLK_PER cycles at 32768 Hz): each capture waited for at most
    // 200 ms of PIT periods, the Ticker paused. Two captures straddle the
    // switch and are dropped.
    const uint32_t sum = ruler_sum(n, 2, static_cast<uint16_t>(ticks_from_ms<P>(200)), true);
    const bool stable = Xosc32k::stable();
    retune(24'000'000);
    (void)SysClock::init();
    Ticker::resume();
    back_to_boot();
    ruler_stop();
    Xosc32k::stop();

    // f_PER = sum x 24 MHz / (n x 1048576): its error against 32768 Hz.
    const int64_t want = static_cast<int64_t>(n) * 1'048'576LL * 32'768LL;   // sum x 24e6 at nominal
    const int64_t got = static_cast<int64_t>(sum) * 24'000'000LL;
    const int32_t ppm = sum ? static_cast<int32_t>((got - want) * 1'000'000LL / want) : INT32_MIN;
    print(serial, "  init ", init_ok ? "true" : "false", ", source ",
          hex(static_cast<uint8_t>(src)), " (XOSC32K = ", hex(static_cast<uint8_t>(MainSource::xosc32k)),
          "), XOSC32KS ", stable, "; ", n, " periods = ", sum, " CLK_PER ticks (nominal 45813): ",
          ppm, " ppm", crlf);
    verdict("Clock<xosc32k>::init() reports the crystal", init_ok);
    verdict("the main clock read XOSC32K while it ran", src == MainSource::xosc32k && stable);
    // Bound: the two crystals' 200 ppm (letter 8) plus two ticks of
    // quantization in 45813 (44 ppm) - where OSC32K is +-10 %.
    verdict("CLK_PER is 32768 Hz against the external clock (within 250 ppm)",
            sum != 0 && ppm > -250 && ppm < 250);
    verdict("back on the external clock", MainClock::source() == MainSource::extclk);

    t9_watchdog();
}

// ---- c: a crystal's failure inside a start or a round --------------------------------
// DynamicClock::init(), init(hz) and a clock round go on after the failure
// body has returned, so each is called many times with the failure landing a
// little later each time, and what it leaves is judged: the answer (a start
// false, a round `failed`), and the record against the silicon's own
// registers - the main clock OSCHF at 4 MHz, hz() that rate over the
// prescaler MCLKCTRLB holds, rate_index() that prescaler's, the state
// `failed`. No wire.
//
// EVERY FAILURE IS THE DETECTOR'S OWN: CFDTST forced over the main clock
// (12.3.7.3.2), which moves it to OSCHF, returns the prescaler to its reset
// value and raises the flag. Four stagings.
//  - REAL: forced from main context at a lead in microseconds. The strike
//    comes 12 OSC32K cycles after the bit is set where the main clock is
//    OSCHF by then, 62 where it is the crystal (both counted on the RTC): too
//    coarse for a step of a few instructions, good for the crystal's start,
//    4096 of its cycles long (171 us). A round's two long steps, its users
//    asked and its users told, are reached every time: the user's own
//    prepare() or commit() forces the failure and waits for the body.
//  - PLACED: TCB0's handler, at a chosen count, forces it and waits for the
//    flag: the sequence stands still meanwhile, so the failure lands between
//    two of its instructions, and the body enters from its own vector right
//    behind. On every other lead the handler then puts the prescaler at /6,
//    the AVR EA's reset value, and not this part's. A start is walked from
//    the crystal's EXTS to its return: TCB0's handler, entered every 256
//    cycles, holds it while the crystal comes up and counts the lead from
//    there, so the crystal's own time is in no lead. A round is walked from
//    its prepare() to the end of its commit(), MainClock::clkout() whole.
//  - SILENT: placed, the vector left off: what a start before sei() meets.
//  - COVERED: main context stores CLKSEL behind the silicon's move, before
//    the vector enters: the crystal is selected again over a failure that
//    stands. A start's own selection does it to a failure raised while it
//    still waited for the crystal; a store of an older value does it to one
//    of the running crystal, live or really stopped.
//
// OVER OSCHF. Until a start selects the crystal the main clock is OSCHF, and
// the test bit strikes there too, which no crystal's failure can: the
// detector watches the main clock. Such a strike moves OSCHF to its reset
// rate and raises the flag, so it is a failure to the clock type, and the
// start owes it the same: false, on the fallback. Those that find the crystal
// not ready, so certainly not selected, are counted apart; of the others
// inside a start nothing the vector can read tells which clock they struck.
// Beside them, a delay_us() the failure lands in, and the flag left standing
// while the failure is followed without its vector (late_flags(), below).
// None of them is the NMI, whose lock stands until a reset (12.5.3): the
// body and the sequences are the same code, and the only steps it could
// enter that a regular interrupt cannot are those of a masked section,
// which no sequence here has (the CCP window holds the NMI too, 7.4.6).
#if defined(CLKCTRL_CFDEN_bm)
using FallAlarm = Tcb<0>;

/// The user of the clock whose starts are walked: the rate it was told last.
struct Told {
    static inline uint32_t hz = 0;
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void commit(uint32_t rate) { hz = rate; }
};

namespace fall {
enum class Step : uint8_t {
    off,
    crystal,   ///< TCB0 looks for XOSCHF's start
    settled,   ///< the start polls EXTS by now: TCB0 holds it until it is set
    placed,    ///< TCB0's next compare forces the failure
    held,      ///< TCB0 looks for the crystal selected, then forces it
    covered,   ///< forced already: TCB0 looks for the crystal selected, then turns the vector on
};
enum class Force : uint8_t { none, asked, told };   ///< where a round's user forces a real one

volatile bool on = false;            ///< the detector's vector is this letter's
volatile bool in_round = false;      ///< the round's clock is the one that fails, not the starts'
volatile Step step = Step::off;
volatile uint16_t lead = 0;          ///< cycles from the origin, 0: only time the call
volatile bool silent = false;
volatile bool placed = false;        ///< TCB0 forces the failure, and says where
volatile bool div6 = false;          ///< a placed fall leaves the AVR EA's /6, not this part's reset value
volatile uint8_t found = 0xFF;       ///< MCLKCTRLB as the vector found it, ahead of the body
volatile bool kill_crystal = false;  ///< TCB0 stops the crystal as it starts: it never comes up
volatile bool hold = false;          ///< behind EXTS a held failure, not a placed one
volatile bool cover = false;         ///< forced at EXTS, its vector kept off until the crystal is selected
volatile bool stores = false;        ///< main context stores CLKSEL in what is staged
volatile uint16_t moved = 0;         ///< failures of a main clock on the crystal: the vector found it moved
volatile uint16_t unmoved = 0;       ///< the same, the vector found it still there
volatile bool over = false;          ///< struck over OSCHF for certain: the crystal not ready, or selected behind the strike
volatile bool covered = false;       ///< the vector found the crystal selected over the failure
volatile bool open = false;          ///< inside the stretch walked
volatile bool made = false;          ///< the failure was made
volatile bool inside = false;        ///< while `open`
volatile uint8_t bodies = 0;         ///< failure_isr() answered true
Force force = Force::none;
uint16_t round_lead = 0;

void arm(Step s, uint16_t count) {
    FallAlarm::disable();
    FallAlarm::count(0);
    FallAlarm::compare(static_cast<uint16_t>(count - 1u));
    FallAlarm::clear_capt();
    step = s;
    FallAlarm::enable_capt_interrupt(s != Step::off);
    FallAlarm::enable();
}

void stand_down() {
    FallAlarm::enable_capt_interrupt(false);
    FallAlarm::disable();
    step = Step::off;
    ClockFailure::interrupt(false);
    ClockFailure::stop();
    ClockFailure::clear();
}

/// A real failure from where it is called, and its body awaited: at most
/// 62 OSC32K cycles, 2.1 ms where it is 10 % slow, in 20 ms.
bool forced_here() {
    ClockFailure::clear();
    ClockFailure::interrupt(true, /*nmi=*/false);
    ClockFailure::watch(CfdSource::main);
    ClockFailure::test(true);
    return wait_ticks<P>([] { return bodies != 0u; }, ticks_from_ms<P>(20));
}
}   // namespace fall

/// The round's one user: asked, it starts the walk's count or forces the
/// real failure; told, it forces it or ends the walk.
struct FallingUser {
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) {
        if (fall::force == fall::Force::asked) {
            fall::open = true;
            (void)fall::forced_here();
        } else if (fall::force == fall::Force::none) {
            fall::open = true;
            fall::arm(fall::round_lead == 0u ? fall::Step::off : fall::Step::placed, fall::round_lead);
        }
        return ClockReady::ready;
    }
    static void commit(uint32_t) {
        if (fall::force == fall::Force::told) {
            fall::open = true;
            (void)fall::forced_here();
        }
        if (fall::round_lead == 0u) {
            timed = FallAlarm::count();
        }
        fall::open = false;
    }
    /// The forced commit after a failure is no part of a round: nothing.
    static bool fail_over(uint32_t) { return true; }
    static inline uint16_t timed = 0;
};

using StartClock = DynamicClock<SysClock, Told>;
using RoundClock = DynamicClock<SysClock, FallingUser>;
using FallRounds = RateRound<Managed<AvrPlatform, RoundClock>>;

/// The flag raised by the detector forced over the main clock and left
/// standing, the detector on as a program's is (a flag asks for its interrupt
/// only while it is), waiting in polls alone: for a handler, or with
/// interrupts masked. 0xFFFF polls of 8 cycles at the least are 21 ms
/// at 24 MHz, ten times the detector's 2.1 ms.
bool flag_forced() {
    ClockFailure::clear();
    ClockFailure::watch(CfdSource::main);
    ClockFailure::test(true);
    for (uint16_t n = 0xFFFFu; n != 0u && !ClockFailure::failed(); --n) {
    }
    ClockFailure::test(false);
    return ClockFailure::failed();
}

/// The detector's vector: one failure, and the body of the clock it struck.
void fall_body() {
    ClockFailure::test(false);
    const bool selected = MainClock::source() == MainSource::extclk;
    if (fall::stores || (fall::open && !fall::in_round)) {
        // A start or a store under it: the main clock was on either.
        if (!fall::made) {
            fall::covered = selected;
            fall::over = selected || !Xoschf::stable();
        }
    } else if (!fall::made) {
        if (selected) {
            fall::unmoved = fall::unmoved + 1u;
        } else {
            fall::moved = fall::moved + 1u;
        }
    }
    fall::found = CLKCTRL.MCLKCTRLB;
    if (!fall::made) {
        // Placed: where TCB0 forced it, an instruction ahead of here.
        if (!fall::placed) {
            fall::inside = fall::open;
        }
        fall::made = true;
    }
    if (fall::in_round ? RoundClock::failure_isr() : StartClock::failure_isr()) {
        fall::bodies = static_cast<uint8_t>(fall::bodies + 1u);
    }
}

/// TCB0's vector.
void fall_alarm() {
    FallAlarm::clear_capt();
    if (fall::step == fall::Step::crystal) {
        if (!Xoschf::enabled()) {
            return;                        // not started yet: looked at again in 256 cycles
        }
        if (fall::kill_crystal) {
            Xoschf::stop();
            fall::arm(fall::Step::off, 1u);
            return;
        }
        // 1024 cycles on, the start is in its poll of EXTS: from the enable
        // it builds the wait and enters it in some 170 cycles of the release
        // listing. The crystal's start has 3000 cycles more to go.
        fall::arm(fall::Step::settled, 1024u);
        return;
    }
    if (fall::step == fall::Step::settled) {
        // 0xFFFF polls of 8 cycles at the least, 21 ms: the crystal's 4096
        // cycles many times over. One that does not come leaves the start
        // to its own bounded wait.
        for (uint16_t n = 0xFFFFu; n != 0u && !Xoschf::stable(); --n) {
        }
        if (fall::cover) {
            (void)flag_forced();           // over OSCHF, the vector off
            fall::inside = fall::open;
            fall::arm(fall::Step::covered, 32u);
        } else if (fall::hold) {
            // 32 cycles are fewer than this handler takes: the start advances
            // by an instruction between two looks, and stands at the first one
            // behind the switch when it is found made.
            fall::arm(fall::Step::held, 32u);
        } else {
            fall::arm(fall::lead == 0u ? fall::Step::off : fall::Step::placed, fall::lead);
        }
        return;
    }
    if (fall::step == fall::Step::held) {
        if (MainClock::source() != MainSource::extclk || MainClock::switching()) {
            return;
        }
        fall::step = fall::Step::off;
        FallAlarm::disable();
        (void)flag_forced();
        fall::inside = fall::open;
        fall::made = true;
        return;
    }
    if (fall::step == fall::Step::covered) {
        if (MainClock::source() == MainSource::extclk) {
            fall::step = fall::Step::off;
            FallAlarm::disable();
            ClockFailure::interrupt(true, /*nmi=*/false);   // the flag stands: the body right behind
        }
        return;
    }
    if (fall::step != fall::Step::placed) {
        return;
    }
    fall::step = fall::Step::off;
    FallAlarm::disable();
    fall::inside = fall::open;
    (void)flag_forced();
    if (fall::div6) {
        MainClock::prescale(ClockDiv::div6);
    }
    if (fall::silent) {
        fall::made = true;                 // else the vector says so, right behind
    }
}

/// What a call leaves, the silicon's registers beside the clock's record.
struct FallEnd {
    bool answer = false;
    MainSource source = MainSource::extclk;
    uint32_t oschf_hz = 0;
    ClockDiv div = ClockDiv::div1;
    uint32_t hz = 0;
    uint8_t index = 0;
    bool owed = false;      ///< state() failed, or (a round) followed by its manager already
};
template <typename C>
FallEnd fall_end(bool answer) {
    FallEnd e;
    e.answer = answer;
    e.source = MainClock::source();
    e.oschf_hz = Oschf::running_hz();
    e.div = MainClock::prescaler();
    e.hz = C::hz();
    e.index = C::rate_index();
    e.owed = C::state() == ClockState::failed || (fall::in_round && C::fallen());
    return e;
}
bool on_fallback(const FallEnd& e) {
    return e.source == MainSource::oschf && e.oschf_hz == SysClock::cfd_source_hz &&
           e.hz == SysClock::cfd_source_hz / clock_divisor(e.div) && e.index == clock_div_index(e.div) && e.owed;
}
void print_end(const FallEnd& e) {
    print(serial, "    the last wrong one: answered ", e.answer ? "true/done" : "false/failed", ", main source ",
          hex(static_cast<uint8_t>(e.source)), ", OSCHF at ", e.oschf_hz, ", MCLKCTRLB ",
          hex(static_cast<uint8_t>(e.div)), "; on record ", e.hz, " Hz, index ", e.index,
          e.owed ? "" : ", NO FAILURE OWED", crlf);
}

struct FallWalk {
    uint16_t length = 0;     ///< cycles from the origin to the end of the stretch, no failure in it
    uint16_t step = 0;       ///< cycles between two leads
    uint16_t inside = 0;     ///< failures that landed in the stretch
    uint16_t late = 0;       ///< the record right and the answer already given
    uint16_t wrong = 0;
    uint8_t broke = 0;       ///< steps of the letter's own that were not done
    bool bracketed = false;  ///< the last lead landed outside
    FallEnd last{};
};

// THE LEADS OF A PLACED WALK. 256 of them, so that the last lies at 1.25
// times the length or past it (which is checked: it lands outside, so the
// walk spans the stretch): the step is 1.25 L / 256 rounded up, a cycle or
// two for a start of a few hundred. Every lead under L lands inside but for
// the cycles the timed call counted that a failing one does not, counted in
// the release listing: 18 from `open`'s clear to the count's read; one turn
// of the poll of EXTS the start is held in, 10; one turn of select()'s poll
// of the switch, 16, whose end falls anywhere in it; the instruction under
// way when TCB0 strikes, 4. That is 48, and 64 allows 16 more. Nothing ahead
// of the hold is in a length: the count starts behind EXTS. The length is
// the least of three, since a kernel tick's handler in the timed call would
// lengthen it.
constexpr uint16_t fall_tries = 256;
uint16_t fall_step(uint16_t length) {
    return static_cast<uint16_t>((static_cast<uint32_t>(length) * 5u / 4u) / fall_tries + 1u);
}
bool spanned(const FallWalk& w) {
    return w.broke == 0u && w.bracketed && w.length > 64u && w.inside >= (w.length - 64u) / w.step;
}
// THE LATE ONES. A failure between the start's last question and the store
// that ends the stretch finds the answer true already: 25 cycles of the
// release listing for init() and for init(hz) alike. From behind the test of the
// detector's flag, since the body enters an instruction after TCB0's handler
// returns: the read of the record's mark and its branch, the pops, the
// return, the store. 40 allows for another register saved or two, and the place the
// main context has at a given lead moves by one poll of EXTS, 10 cycles. A
// question asked too early leaves hundreds: the store of a rate, a division.
constexpr uint16_t late_cycles = 40;
bool as_stated(const FallWalk& w) { return w.inside != 0u && w.wrong == 0u && w.late <= (late_cycles + 10u) / w.step + 1u; }

void bump(uint8_t& n) { if (n != 0xFFu) ++n; }

/// The failure, if any, followed; every walk leaves the clock this way.
template <typename C>
bool fall_followed() {
    return C::state() != ClockState::failed || C::follow_failure() == RateChange::done;
}

/// The crystal off and its status down, whatever clock type left the core on
/// it: the main clock goes to OSCHF first, or the core would stop with it. An
/// EXTS still up would have the next start select a crystal being stopped.
bool crystal_off() {
    const bool away = MainClock::select(MainSource::oschf);
    if (away) Xoschf::stop();
    (void)wait_ticks<P>([] { return false; }, 2u);      // EXTS falls within a millisecond
    return away && !Xoschf::stable();
}

/// One start, `call`, from the crystal off: the StartClock in `boot`, or,
/// where `fallen`, after a failure already followed. The detector on, as a
/// program's is, its vector on but where `silent`.
template <typename Call>
bool start_once(uint16_t lead, bool fallen, Call call, bool& sound) {
    sound = (fallen || StartClock::init()) && StartClock::fallen() == fallen;
    sound = crystal_off() && sound;
    fall::lead = lead;
    fall::placed = true;
    fall::made = false;
    fall::inside = false;
    fall::bodies = 0;
    ClockFailure::clear();
    ClockFailure::interrupt(!fall::silent && !fall::cover, /*nmi=*/false);
    ClockFailure::watch(CfdSource::main);
    fall::arm(fall::Step::crystal, 256u);
    fall::open = true;
    const bool answer = call();
    fall::open = false;
    return answer;
}

template <typename Call>
FallWalk walk_start(bool silent, Call call) {
    FallWalk w;
    fall::in_round = false;
    fall::silent = silent;
    w.length = 0xFFFFu;
    for (uint8_t i = 0; i < 3u; ++i) {
        bool sound;
        const bool ok = start_once(0u, false, call, sound);
        const uint16_t t = FallAlarm::count();
        fall::stand_down();
        if (!ok || !sound) bump(w.broke);
        if (t < w.length) w.length = t;
    }
    w.step = fall_step(w.length);
    for (uint16_t i = 1; i <= fall_tries; ++i) {
        // Silent, a late one leaves a clock that knows of no failure: there
        // every call starts from `boot`.
        const bool fallen = !silent && (i & 1u) == 0u && StartClock::fallen();
        fall::div6 = (i & 2u) != 0u;
        bool sound;
        const bool answer = start_once(static_cast<uint16_t>(i * w.step), fallen, call, sound);
        const FallEnd e = fall_end<StartClock>(answer);
        const bool made = wait_ticks<P>([] { return fall::made; }, ticks_from_ms<P>(20));
        const bool entered = silent || wait_ticks<P>([] { return fall::bodies != 0u; }, 2u);
        fall::stand_down();
        w.bracketed = !fall::inside;
        if (fall::inside) {
            ++w.inside;
            if (!answer && on_fallback(e)) {
                // as stated
            } else if (answer && (silent ? e.source == MainSource::oschf : on_fallback(e))) {
                ++w.late;
                w.last = e;
            } else {
                ++w.wrong;
                w.last = e;
            }
        }
        if (!sound || !made || !entered || !fall_followed<StartClock>()) bump(w.broke);
    }
    fall::div6 = false;
    fall::silent = false;
    fall::placed = false;
    return w;
}

/// One round to half the rate, from the crystal's.
bool round_once(uint16_t lead, bool& sound) {
    sound = fall_followed<RoundClock>() && RoundClock::init();
    fall::round_lead = lead;
    fall::placed = fall::force == fall::Force::none;
    fall::made = false;
    fall::inside = false;
    fall::open = false;
    fall::bodies = 0;
    ClockFailure::clear();
    ClockFailure::interrupt(true, /*nmi=*/false);
    ClockFailure::watch(CfdSource::main);
    return FallRounds::set(SysClock::hz / 2u) == RateChange::done;
}

FallWalk walk_round() {
    FallWalk w;
    fall::in_round = true;
    fall::force = fall::Force::none;
    w.length = 0xFFFFu;
    for (uint8_t i = 0; i < 3u; ++i) {
        bool sound;
        const bool ok = round_once(0u, sound);
        fall::stand_down();
        if (!ok || !sound) bump(w.broke);
        if (FallingUser::timed < w.length) w.length = FallingUser::timed;
    }
    w.step = fall_step(w.length);
    for (uint16_t i = 1; i <= fall_tries; ++i) {
        fall::div6 = (i & 1u) != 0u;
        bool sound;
        const bool done = round_once(static_cast<uint16_t>(i * w.step), sound);
        const FallEnd e = fall_end<RoundClock>(done);
        const bool made = wait_ticks<P>([] { return fall::made; }, ticks_from_ms<P>(20)) &&
                          wait_ticks<P>([] { return fall::bodies != 0u; }, 2u);
        fall::stand_down();
        w.bracketed = !fall::inside;
        if (fall::inside) {
            ++w.inside;
            // No late ones: the stretch ends with the last user told, ahead
            // of the round's last question.
            if (done || !on_fallback(e)) {
                ++w.wrong;
                w.last = e;
            }
        }
        if (!sound || !made || !fall_followed<RoundClock>()) bump(w.broke);
    }
    fall::div6 = false;
    fall::placed = false;
    return w;
}

void print_walk(const char* name, const FallWalk& w) {
    print(serial, "  ", name, ": ", w.length, " cycles, a failure every ", w.step, ": ", w.inside, " of ", fall_tries,
          " inside, ", w.wrong, " ended wrong, ", w.late, " behind the answer");
    if (w.broke != 0u) print(serial, ", ", w.broke, " STEPS OF THE LETTER FAILED");
    print(serial, w.bracketed ? "" : ", NOT BRACKETED", crlf);
    if (w.wrong != 0u) print_end(w.last);
}

// THE REAL ONES INSIDE A START: forced 4 us further ahead of the call each
// time, 96 times, 0 to 380 us. The call moves the main clock to OSCHF at
// once and lasts 171 us at the least (the crystal's 4096 cycles), and a
// strike over OSCHF comes 12 OSC32K cycles after the bit: 366 us, 333 to 407
// within its 10 %. None was seen in a call's first 65 us. So the leads that
// strike inside are from the delay less 171 us to the delay less 65 or the
// 380 us of the last: 26 of them at 366 us, 26 at either end. Six is the
// floor, for a walk shortened by whatever lengthens a lead. The crystal is
// not ready for the first 171 us of the call less what is left of the last
// poll, so a strike over OSCHF comes to every walk. Those behind the last
// question (above) strike a window of 25 cycles, about 1 us at a 4 us step,
// each by chance: 0.22 a walk of init() and 0.45 of init(hz) over sixty
// walks, three the most in one, as a Poisson count of those means gives. At
// 0.45 five or more come once in ten thousand letters: four is the most
// allowed.
constexpr uint8_t real_tries = 96;
constexpr uint8_t real_least = 6;
constexpr uint8_t real_late_most = 4;
struct RealFalls {
    uint8_t ahead = 0, inside = 0, behind = 0, wrong = 0, late = 0, broke = 0;
    uint8_t over = 0, covered = 0, over_wrong = 0;   ///< of those inside: over OSCHF, and under the selection
    uint8_t found = 0, left = 0;   ///< MCLKCTRLB behind a start at half rate: as the vector found it, and after the body
    uint8_t rungs = 0;             ///< failures that found the reset value and left the rung
    FallEnd last{};
};
template <typename Call>
void real_starts(RealFalls& r, Call call, bool half) {
    fall::in_round = false;
    for (uint8_t i = 0; i < real_tries; ++i) {
        bool sound = StartClock::init() && !StartClock::fallen();
        fall::made = false;
        fall::inside = false;
        fall::over = false;
        fall::covered = false;
        fall::bodies = 0;
        ClockFailure::clear();
        ClockFailure::interrupt(true, /*nmi=*/false);
        // The main clock watched: the test bit over XOSCHF by its own name
        // raises the flag and moves nothing (12.3.7.3.1).
        ClockFailure::watch(CfdSource::main);
        ClockFailure::test(true);
        delay_us(clock, static_cast<uint32_t>(i) * 4u);
        fall::open = true;
        const bool early = fall::made;
        const bool answer = call();
        fall::open = false;
        const FallEnd e = fall_end<StartClock>(answer);
        sound = wait_ticks<P>([] { return fall::bodies != 0u; }, ticks_from_ms<P>(20)) && sound;
        if (early || fall::inside) {
            if (early) ++r.ahead; else ++r.inside;
            if (!early && fall::covered) ++r.covered;
            if (!early && fall::over) {
                ++r.over;
                if (answer || !on_fallback(e)) {
                    ++r.over_wrong;
                    r.last = e;
                }
            } else if (!on_fallback(e) || (early && answer)) {
                ++r.wrong;
                r.last = e;
            } else if (answer) {
                ++r.late;
            }
        } else {
            ++r.behind;
            if (half) {
                r.found = fall::found;
                r.left = CLKCTRL.MCLKCTRLB;
                if (r.found == static_cast<uint8_t>(ClockDiv::div1) && r.left == static_cast<uint8_t>(ClockDiv::div2)) {
                    ++r.rungs;
                }
            }
        }
        fall::stand_down();
        if (!sound || !fall_followed<StartClock>()) bump(r.broke);
    }
}
void print_real(const char* name, const RealFalls& r) {
    print(serial, "  ", name, ", ", real_tries, " forced failures: ", r.ahead, " ahead of the call, ", r.inside,
          " inside, ", r.behind, " behind it; ", r.wrong, " ended wrong, ", r.late, " behind the answer; over OSCHF ", r.over,
          ", ", r.covered, " of them under the crystal's selection, ", r.over_wrong, " ended wrong");
    if (r.broke != 0u) print(serial, ", ", r.broke, " STEPS OF THE LETTER FAILED");
    print(serial, crlf);
    if (r.wrong != 0u || r.over_wrong != 0u) print_end(r.last);
}

// THE FLAG OLDER THAN THE ROOT. Interrupts masked, the failure real, inside a
// start (held) or ahead of it; followed, the crystal brought back, the
// program's drivers given its rate; then sei(), over a core that runs its
// source. Whether the vector then enters is the clock type's business: what
// is judged is that nothing is recorded. Eight of each.
struct LateFlag {
    uint8_t refused = 0;     ///< held: the start the failure struck answered false
    uint8_t staged = 0;      ///< the flag stood, no body run, and the crystal came back
    uint8_t recorded = 0;    ///< a failure recorded all the same
    uint8_t agree = 0;       ///< hz(), the index and the users' rate are the core's
    uint32_t hz = 0, told = 0, runs = 0;   ///< of the last
};
constexpr uint8_t late_tries = 8;
void late_flags(LateFlag& l, bool held) {
    fall::in_round = false;
    for (uint8_t i = 0; i < late_tries; ++i) {
        bool sound = StartClock::init() && !StartClock::fallen();
        fall::made = false;
        fall::inside = false;
        fall::bodies = 0;
        fall::stores = true;
        if (held) {
            sound = crystal_off() && sound;
            fall::hold = true;
            fall::arm(fall::Step::crystal, 256u);
            fall::open = true;
            const bool answer = StartClock::init();
            fall::open = false;
            fall::hold = false;
            if (!answer && fall::inside) ++l.refused;
            cli();
            ClockFailure::interrupt(true, /*nmi=*/false);
        } else {
            cli();
            ClockFailure::interrupt(true, /*nmi=*/false);
            sound = flag_forced() && sound;
        }
        const bool standing = ClockFailure::failed() && fall::bodies == 0u;
        (void)StartClock::follow_failure();
        const bool back = StartClock::init();
        Told::commit(StartClock::hz());
        sei();
        (void)wait_ticks<P>([] { return fall::bodies != 0u; }, 2u);
        if (sound && back && standing) ++l.staged;
        if (StartClock::state() == ClockState::failed) {
            ++l.recorded;
            (void)StartClock::follow_failure();          // as a program's handler of it does
        }
        l.hz = StartClock::hz();
        l.told = Told::hz;
        l.runs = (MainClock::source() == MainSource::extclk ? SysClock::hz : Oschf::running_hz()) /
                 clock_divisor(MainClock::prescaler());
        if (l.hz == l.runs && l.told == l.runs && StartClock::rate_index() == clock_div_index(MainClock::prescaler())) {
            ++l.agree;
        }
        fall::stand_down();
        fall::stores = false;
    }
}
void print_late(const char* name, const LateFlag& l) {
    print(serial, "  ", name, ": ", l.staged, " of ", late_tries, " had the flag standing as it was followed, the crystal brought back, ",
          l.recorded, " recorded a failure; the last: the core at ", l.runs, " Hz, on record ", l.hz, ", the users at ",
          l.told, crlf);
}

// THE COVERED FALL. The silicon has moved the main clock, the flag stands, and
// a store of main context's selects the crystal again before the vector
// enters. By a start: the failure forced while it polls EXTS, the vector on
// once it has selected the crystal. By a store of an older CLKSEL, which is
// what MainClock::clkout() makes where the silicon moves between its read and
// its store: main context does both by hand, interrupts masked, the crystal
// live (the core is back on it, the prescaler at its reset value) or stopped:
// PA0 made a clock's input with no clock on it, enabled and without an edge.
// (Stopped under the core it would be no failure: the detector does not
// cover an XOSCHF disabled while it is the main clock, the core stands until
// a reset.) Owed by all three: the failure recorded and hz() the rate CLK_PER
// counts. By the first two, OSCHF selected. Over the stopped one the switch
// waits for an edge and takes no other selection (12.3.2): the core stays on
// OSCHF with the crystal's CLKSEL, until a start brings the crystal up.
struct Covered {
    uint8_t staged = 0;      ///< the vector entered over the crystal selected
    uint8_t right = 0;       ///< OSCHF selected (stopped: the switch waiting), on record and owed; a start: false
    uint8_t counted = 0;     ///< CLK_PER over two ticks is hz()
    uint8_t pending = 0;     ///< the switch to the crystal still waited as the vector was let in
    uint8_t restated = 0;    ///< OSCHF's rate stored over behind the body: follow_failure() put it back
    uint8_t back = 0;        ///< followed, the next start brought the crystal back
    uint16_t two_ticks = 0;
    FallEnd last{};
};
constexpr uint8_t covered_tries = 8;
uint16_t cycles_in_two_ticks();
bool two_ticks_are(uint16_t counted, uint32_t hz);

/// The crystal selected and no edge of it yet: the core on OSCHF.
bool switch_waits() { return MainClock::source() == MainSource::extclk && MainClock::switching(); }

void covered_end(Covered& c, bool sound, bool answer, bool stopped) {
    c.last = fall_end<StartClock>(answer);
    c.two_ticks = cycles_in_two_ticks();
    if (sound && fall::covered && fall::bodies != 0u) ++c.staged;
    if (stopped) {
        // All of on_fallback() but the selection, which the switch holds.
        FallEnd e = c.last;
        if (switch_waits() && e.source == MainSource::extclk) e.source = MainSource::oschf;
        if (!answer && on_fallback(e)) ++c.right;
    } else if (!answer && on_fallback(c.last)) {
        ++c.right;
    }
    if (two_ticks_are(c.two_ticks, c.last.hz)) ++c.counted;
    fall::stand_down();
    fall::cover = false;
    fall::stores = false;
    // What Oschf::run_standby() leaves where the failure lands between its
    // read and its store: FRQSEL as it was.
    (void)Oschf::set_hz(SysClock::hz);
    const bool followed = fall_followed<StartClock>();
    if (followed && Oschf::running_hz() == SysClock::cfd_source_hz &&
        (stopped ? switch_waits() : MainClock::source() == MainSource::oschf)) {
        ++c.restated;
    }
    if (followed && StartClock::init() && MainClock::source() == MainSource::extclk &&
        !MainClock::switching()) {
        ++c.back;
    }
}
void covered_by_start(Covered& c) {
    fall::in_round = false;
    for (uint8_t i = 0; i < covered_tries; ++i) {
        fall::cover = true;
        fall::covered = false;
        fall::stores = true;
        bool sound;
        const bool answer = start_once(0u, false, [] { return StartClock::init(SysClock::hz / 2u); }, sound);
        fall::placed = false;
        covered_end(c, sound, answer, false);
    }
}
void covered_by_store(Covered& c, bool stopped) {
    fall::in_round = false;
    for (uint8_t i = 0; i < covered_tries; ++i) {
        bool sound = StartClock::init(SysClock::hz / 2u);
        fall::made = false;
        fall::covered = false;
        fall::bodies = 0;
        fall::stores = true;
        cli();
        ClockFailure::interrupt(true, /*nmi=*/false);
        sound = flag_forced() && sound;
        if (stopped) {
            // The crystal off, and PA0 taken for a clock's input: enabled,
            // and no edge on it.
            Xoschf::start_external(SysClock::hz);
        }
        sound = MainClock::source() == MainSource::oschf && sound;
        (void)MainClock::select(MainSource::extclk, 64u);   // the store, and 64 polls of the switch
        if (switch_waits()) ++c.pending;
        sei();
        (void)wait_ticks<P>([] { return fall::bodies != 0u; }, 2u);
        covered_end(c, sound, false, stopped);
    }
}
void print_covered(const char* name, const Covered& c) {
    print(serial, "  ", name, ": ", c.staged, " of ", covered_tries, " entered over the crystal selected, ", c.pending,
          " with the switch waiting; ", c.right, " on the fallback, recorded; ", c.two_ticks, " cycles over two ticks, hz() ",
          c.last.hz, "; OSCHF's rate, stored over, said again by follow_failure() ", c.restated, "; ", c.back, " brought back by the next start", crlf);
    if (c.right != covered_tries) print_end(c.last);
}
bool covered_held(const Covered& c) {
    return c.staged == covered_tries && c.right == covered_tries && c.counted == covered_tries &&
           c.restated == covered_tries && c.back == covered_tries;
}

/// MainClock::clkout(true) walked: the failure forced at every cycle from the
/// arm to behind its return. Owed by each: the fallback, on record. The
/// register written by it is the one the silicon overwrites.
constexpr uint8_t clkout_leads = 80;
struct ClkoutWalk { uint8_t inside = 0, wrong = 0, broke = 0; bool bracketed = false; FallEnd last{}; };
ClkoutWalk walk_clkout() {
    ClkoutWalk w;
    fall::in_round = false;
    // From 2: a compare of 0, a lead of 1, never strikes.
    for (uint8_t i = 2; i < clkout_leads + 2u; ++i) {
        const bool sound = StartClock::init();
        fall::placed = true;
        fall::stores = true;
        fall::made = false;
        fall::inside = false;
        fall::bodies = 0;
        ClockFailure::clear();
        ClockFailure::interrupt(true, /*nmi=*/false);
        ClockFailure::watch(CfdSource::main);
        fall::open = true;
        fall::arm(fall::Step::placed, i);
        MainClock::clkout(true);
        fall::open = false;
        const bool entered = wait_ticks<P>([] { return fall::bodies != 0u; }, 2u);
        const FallEnd e = fall_end<StartClock>(false);
        if (!on_fallback(e)) {
            ++w.wrong;
            w.last = e;
        }
        if (fall::inside) ++w.inside;
        w.bracketed = !fall::inside;
        fall::stand_down();
        fall::placed = false;
        fall::stores = false;
        if (!sound || !entered || !fall_followed<StartClock>()) ++w.broke;
    }
    return w;
}

/// A delay_us() of 20 ms at the crystal over 16, 1.5 MHz, the failure forced
/// as it starts: how many ticks it took, 0 where the failure did not come.
constexpr uint32_t fall_delay_us = 20'000;
uint32_t delay_through_a_fall() {
    fall::in_round = false;
    const bool set = StartClock::init(SysClock::hz / 16u);
    fall::bodies = 0;
    ClockFailure::clear();
    ClockFailure::interrupt(true, /*nmi=*/false);
    (void)wait_ticks<P>([] { return false; }, 1u);      // to an edge of the tick
    const uint32_t t0 = P::now();
    ClockFailure::watch(CfdSource::main);
    ClockFailure::test(true);
    delay_us(StartClock{}, fall_delay_us);
    const uint32_t took = P::now() - t0;
    const bool fell = fall::bodies != 0u;
    fall::stand_down();
    return set && fell && fall_followed<StartClock>() ? took : 0u;
}

/// CLK_PER counted by TCB0 over two ticks of the kernel's PIT.
uint16_t cycles_in_two_ticks() {
    FallAlarm::disable();
    FallAlarm::count(0);
    FallAlarm::compare(0xFFFFu);
    FallAlarm::enable();
    (void)wait_ticks<P>([] { return false; }, 1u);      // to an edge of the tick
    const uint16_t c0 = FallAlarm::count();
    (void)wait_ticks<P>([] { return false; }, 1u);      // two periods on
    const uint16_t c1 = FallAlarm::count();
    FallAlarm::disable();
    return static_cast<uint16_t>(c1 - c0);
}

// The bound. Two periods of the PIT are 64 cycles of CLK_RTC at 32768 Hz,
// so 2 hz / 1024 counts; OSCHF within 5 % (4 MHz, 39.10), CLK_RTC OSC32K
// within 10 % or a crystal inside that. Low 95 / 110 of it, high 105 / 90;
// and at either end one turn of the wait and the tick's handler, under 400
// cycles together. 4 MHz: 6347 to 9514 of 7812; the crystal would count
// 46875, OSCHF at the crystal's rate as many. 2 MHz: 2973 to 4957 of 3906,
// and the crystal at its rate or at half 46875 or 23437.
bool two_ticks_are(uint16_t counted, uint32_t hz) {
    const uint32_t nominal = hz / (P::ticks_per_second / 2u);
    return counted >= nominal * 95u / 110u - 400u && counted <= nominal * 105u / 90u + 400u;
}

void tc_fall_inside() {
    print(serial, "c a crystal's failure inside init(), init(hz) and a clock round - silent for a few seconds", crlf);
    if (!drained_for_window()) return;
    (void)FallAlarm::init({.mode = TcbMode::periodic, .clock = TcbClock::div1, .compare = 0xFFFF});
    FallAlarm::disable();
    fall::on = true;
    fall::moved = 0;
    fall::unmoved = 0;
    const auto start = [] { return StartClock::init(); };
    const auto start_half = [] { return StartClock::init(SysClock::hz / 2u); };

    RealFalls real_init, real_half;
    real_starts(real_init, start, false);
    real_starts(real_half, start_half, true);
    const FallWalk init_walk = walk_start(false, start);
    const FallWalk silent_walk = walk_start(true, start);
    const FallWalk half_walk = walk_start(false, start_half);

    // A start over a failure nobody has followed: nothing done. Then the
    // rate the silicon really runs under that record, against the PIT.
    const bool base_ok = StartClock::init();
    fall::bodies = 0;
    const bool fell = fall::forced_here();
    fall::stand_down();
    const bool over = StartClock::init();
    const bool over_half = StartClock::init(SysClock::hz / 2u);
    const FallEnd unfollowed = fall_end<StartClock>(over || over_half);
    const uint32_t unfollowed_hz = StartClock::hz();
    const uint16_t two_ticks = cycles_in_two_ticks();
    const bool over_followed = fall_followed<StartClock>();

    // A start at half the rate after a failure, the crystal dead: TCB0 stops
    // it as it starts, the start's own wait runs out.
    Told::hz = 0;
    const bool dead_down = crystal_off();
    fall::kill_crystal = true;
    fall::arm(fall::Step::crystal, 256u);
    const bool dead = StartClock::init(SysClock::hz / 2u);
    fall::kill_crystal = false;
    fall::stand_down();
    const uint32_t dead_runs = Oschf::running_hz() / clock_divisor(MainClock::prescaler());
    const MainSource dead_source = MainClock::source();
    const uint32_t dead_hz = StartClock::hz();
    const uint32_t dead_told = Told::hz;
    const bool dead_fallen = StartClock::fallen();

    const uint32_t delay_ticks = delay_through_a_fall();

    LateFlag late_held, late_ahead;
    late_flags(late_held, true);
    late_flags(late_ahead, false);

    Covered by_start, by_live, by_dead;
    covered_by_start(by_start);
    covered_by_store(by_live, false);
    ClkoutWalk clkout_walk;
    if constexpr (board::clkout) clkout_walk = walk_clkout();

    // The round: the failure made by its own user, asked and told, eight
    // times each; then walked.
    uint8_t asked_right = 0, told_right = 0;
    FallEnd round_last{};
    fall::in_round = true;
    for (uint8_t i = 0; i < 16u; ++i) {
        fall::force = i < 8u ? fall::Force::asked : fall::Force::told;
        bool sound;
        const bool done = round_once(0u, sound);
        const FallEnd e = fall_end<RoundClock>(done);
        const bool entered = fall::inside && fall::bodies != 0u;
        fall::stand_down();
        if (sound && entered && !done && on_fallback(e)) {
            if (i < 8u) ++asked_right; else ++told_right;
        } else {
            round_last = e;
        }
        (void)fall_followed<RoundClock>();
    }
    const FallWalk round_walk = walk_round();
    covered_by_store(by_dead, true);      // last: were the crystal not to come back, nothing follows

    fall::stand_down();
    fall::on = false;
    back_to_boot();

    print_real("init()", real_init);
    print_real("init(hz)", real_half);
    print(serial, "  a fall at half the rate: the vector found MCLKCTRLB ", hex(real_half.found), ", the body left ",
          hex(real_half.left), " (0x0 = its reset value, ", hex(static_cast<uint8_t>(ClockDiv::div2)),
          " = the rung); so ", real_half.rungs, " of ", real_half.behind, crlf);
    verdict("the silicon's fall resets the main prescaler, and the body writes the rung on record back, every time",
            real_half.behind != 0u && real_half.rungs == real_half.behind);
    // The bound. 20 ms are 20.48 ticks of 1024 a second, counted from an
    // edge, so 20 at the least; the tick's clock is OSC32K within 10 % or a
    // crystal inside that: 18. A core left at 4 MHz spins the 1.5 MHz wait
    // in 7.5 ms, and 0.34 at the most ahead of the fall: 9 ticks.
    constexpr uint32_t delay_least = fall_delay_us * P::ticks_per_second / 1'000'000u * 90u / 100u;
    print(serial, "  a delay_us() of 20 ms at 1.5 MHz, the crystal failing as it starts: ", delay_ticks, " ticks, ",
          delay_least, " at the least", crlf);
    verdict("a delay a failure lands in is never shorter than asked, from a rung below the fallback's rate",
            delay_ticks >= delay_least);
    // Those behind a start and inside a round: the main clock was on the
    // crystal for certain. Inside a start it may have been OSCHF.
    print(serial, "  of a main clock on the crystal, the vector found it moved ", fall::moved, " times, still there ",
          fall::unmoved, crlf);
    verdict("where the main clock was on the crystal the silicon has moved it by the time the vector enters",
            fall::moved != 0u && fall::unmoved == 0u);
    verdict("a strike over OSCHF, ahead of the crystal's selection or under it: false, on the fallback, on record",
            real_init.over != 0u && real_half.over != 0u && real_init.over_wrong == 0u && real_half.over_wrong == 0u);
    // Six of 96 at the least, four behind the question at the most: the
    // arithmetic beside real_tries.
    verdict("the detector's own failures inside init() and init(hz), six of each or more, every step done",
            real_init.inside >= real_least && real_half.inside >= real_least && real_init.broke == 0u &&
                real_half.broke == 0u);
    verdict("one inside init(), or ahead of it and not followed: false, OSCHF at 4 MHz, the record its own",
            real_init.wrong == 0u && real_init.late <= real_late_most);
    verdict("the same of init(hz)", real_half.wrong == 0u && real_half.late <= real_late_most);
    print_walk("init() from the crystal's EXTS", init_walk);
    print_walk("the same with the vector masked", silent_walk);
    print_walk("init(hz) from the crystal's EXTS", half_walk);
    print_walk("a round, its users asked to its users told", round_walk);
    verdict("the placed failures span the end of both starts and the round",
            spanned(init_walk) && spanned(silent_walk) && spanned(half_walk) && spanned(round_walk));
    verdict("a failure placed inside init(): false, on the fallback, the record its own", as_stated(init_walk));
    verdict("the same with the vector masked: the start reads the detector's flag", as_stated(silent_walk));
    verdict("a failure placed inside init(hz): false, on the fallback, the record its own", as_stated(half_walk));
    if (asked_right != 8u || told_right != 8u) print_end(round_last);
    print(serial, "  a round whose user was asked as the crystal failed: ", asked_right, " of 8 as stated; told: ",
          told_right, " of 8", crlf);
    verdict("a real failure while a round's users are asked: failed, the record the fallback's", asked_right == 8u);
    verdict("a real failure while a round's users are told: failed, the record the fallback's", told_right == 8u);
    verdict("a failure placed anywhere in a round's switch: failed, the record the fallback's", as_stated(round_walk));
    verdict("a start over a failure nobody followed: false, nothing moved, the failure still owed",
            base_ok && fell && !over && !over_half && on_fallback(unfollowed) && over_followed);
    const uint32_t nominal = unfollowed_hz / (P::ticks_per_second / 2u);
    print(serial, "  CLK_PER over two ticks after a failure: ", two_ticks, " cycles, ", nominal, " for hz()", crlf);
    verdict("hz() is the rate the core runs at, counted on the kernel tick",
            two_ticks_are(two_ticks, unfollowed_hz));
    print(serial, "  init(hz) over a crystal still dead: ", dead ? "true" : "false", ", OSCHF runs ", dead_runs,
          " Hz, on record ", dead_hz, ", the users told ", dead_told, crlf);
    verdict("init(hz) over a crystal still dead: false, and the rate the core runs is hz() and what the users were told",
            dead_down && !dead && dead_fallen && dead_source == MainSource::oschf && dead_hz == dead_runs && dead_told == dead_runs);
    print_late("a start masked, the crystal failing inside it", late_held);
    print_late("a failure masked, ahead of the start", late_ahead);
    verdict("the masked start the crystal fails inside answers false, eight of eight", late_held.refused == late_tries);
    verdict("the flag stood, no body run, as the failure was followed and the crystal brought back, eight of eight each",
            late_held.staged == late_tries && late_ahead.staged == late_tries);
    verdict("and records nothing: hz(), the index and the users' rate are the core's",
            late_held.recorded == 0u && late_ahead.recorded == 0u && late_held.agree == late_tries &&
                late_ahead.agree == late_tries);
    print_covered("a failure over OSCHF, the start's selection over it", by_start);
    print_covered("the crystal's, a store of an older CLKSEL over it", by_live);
    print_covered("the same, the crystal stopped", by_dead);
    verdict("a failure the start's own selection covers: false, on the fallback, hz() what CLK_PER counts", covered_held(by_start));
    verdict("a failure a store of an older CLKSEL covers is recorded, and the core put on the fallback", covered_held(by_live));
    verdict("the same with the crystal stopped: recorded, the switch to it waiting, the core on OSCHF, the next start good", covered_held(by_dead) && by_dead.pending == covered_tries);
    if constexpr (board::clkout) {
        print(serial, "  MainClock::clkout(), a failure every cycle: ", clkout_walk.inside, " of ", clkout_leads, " ahead of its return, ",
              clkout_walk.wrong, " left the crystal selected or the record wrong, ", clkout_walk.broke, " steps of the letter failed",
              crlf);
        if (clkout_walk.wrong != 0u) print_end(clkout_walk.last);
        verdict("a failure anywhere beside MainClock::clkout() leaves the fallback selected, on record and owed",
                clkout_walk.bracketed && clkout_walk.inside != 0u && clkout_walk.wrong == 0u && clkout_walk.broke == 0u);
    }
    verdict("back on the crystal", MainClock::source() == MainSource::extclk);
}
#else
void tc_fall_inside() {
    print(serial, "c a crystal's failure inside a start or a round", crlf);
    skip("this part has no clock failure detector");
}
#endif

using TestFn = void (*)();
struct Test { char key; TestFn fn; };
constexpr Test tests[] = {
    {'1', t1_oschf}, {'2', t2_prescalers}, {'3', t3_tune}, {'4', t4_crystal_vs_oschf},
    {'5', t5_32k}, {'6', t6_cfd}, {'7', t7_pll_status}, {'c', tc_fall_inside},
};

void run(TestFn fn) {
    passed = failed = 0;
    skipped = 0;
    fn();
    tally("  -> ", passed, failed, skipped);
    print(serial, crlf);
}

void help() {
    if constexpr (board::xosc32k) {
        print(serial, "test_avr_clock: 1 OSCHF sweep | 2 prescalers | 3 tune | 4 external clock vs "
                      "OSCHF | 5 32 kHz main | 6 clock failure | 7 PLL+status | 8 auto-tune | "
                      "9 XOSC32K main | c failure inside a start or a round | a all | s step mode", crlf);
    } else {
        print(serial, "test_avr_clock: 1 OSCHF sweep | 2 prescalers | 3 tune | 4 crystal vs OSCHF | "
                      "5 32 kHz main | 6 clock failure | 7 PLL+status | c failure inside a start or "
                      "a round | a all | s step mode   (scope on PA7)", crlf);
    }
}

} // namespace

ISR(USART2_RXC_vect) { (void)Serial::rxc(); }
ISR(USART2_DRE_vect) { Serial::dre(); }
ISR(RTC_PIT_vect)    { Ticker::pit(); }
#if defined(CLKCTRL_CFDEN_bm)
ISR(CLKCTRL_CFD_vect) {
    if (fall::on) {
        fall_body();
        return;
    }
    cfd_source_seen = static_cast<uint8_t>(ClockFailure::cfd());   // clears the flag
    if (cfd_hits != 0xFFFF) cfd_hits = cfd_hits + 1;
}
ISR(TCB0_INT_vect) { fall_alarm(); }
#endif

int main() {
    const bool xtal = SysClock::init();
    Serial::init(clock, baud);
    Ticker::init();
    if constexpr (board::clkout) MainClock::clkout(true);   // CLK_PER on PA7
    sei();
    auto board = board_id();
    if (board.empty()) board = "?";
    if constexpr (board::clkout) {
        print(serial, crlf, "test_avr_clock - CLKCTRL test suite (board ", board,
              ", boot clk=", xtal ? (has_xoschf ? "XTAL" : "EXTCLK") : "OSCHF",
              " 24 MHz, silicon rev ", hex(SYSCFG.REVID), ", CLKOUT on PA7)", crlf);
    } else {
        print(serial, crlf, "test_avr_clock - CLKCTRL test suite (board ", board,
              ", boot clk=", xtal ? (has_xoschf ? "XTAL" : "EXTCLK") : "OSCHF",
              " 24 MHz, silicon rev ", hex(SYSCFG.REVID), ", CLKOUT off: PA7 not free)",
              crlf);
    }
    help();
    print(serial, "> ");
    for (;;) {
        uint8_t c;
        if (!Serial::read_byte(c)) continue;
        if (c == '\r' || c == '\n') continue;
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') { help(); }
        else if (c == 's' || c == 'S') {
            step_mode = !step_mode;
            print(serial, "step mode ", step_mode ? "ON: each hold waits for a key" : "OFF: timed holds", crlf);
        }
        else if (c == 'a' || c == 'A') {
            uint16_t tp = 0, tf = 0, ts = 0;
            for (const Test& t : tests) { run(t.fn); tp += passed; tf += failed; ts += skipped; }
            if constexpr (board::xosc32k) {
                run(t8_autotune); tp += passed; tf += failed; ts += skipped;
                run(t9_xosc32k_main); tp += passed; tf += failed; ts += skipped;
            }
            tally("ALL: ", tp, tf, ts);
        } else {
            bool found = false;
            for (const Test& t : tests) if (t.key == c) { run(t.fn); found = true; }
            if constexpr (board::xosc32k) {
                if (c == '8') { run(t8_autotune); found = true; }
                if (c == '9') { run(t9_xosc32k_main); found = true; }
            }
            if (!found) print(serial, "unknown letter (? for the menu)", crlf);
        }
        print(serial, "> ");
    }
}

#else  // the AVR EA: OSCHF at the OSCCFG fuse's one rate, no PLL, no TCD

// ---- the EA letters (DS40002443A ch. 12) -------------------------------------------
// CLK_PER runs on PA7 (CLKOUT) from boot where the board leaves PA7 free
// (board::clkout), for an oscilloscope, as on the DA/DB; letter 6 B then
// sees the hardware clear it, and puts it back.
//
// THE RULER of every timed letter is "ruler B": the RTC counting the
// 32.768 kHz crystal, its overflow every 32768 cycles (one second) latching
// a TCB cascade that counts CLK_PER - so CLK_PER itself, whatever drives
// it, is timed against the crystal, and the Ticker runs on that crystal
// too (it holds no matter what CLK_PER does). Bound of every ppm verdict
// on it: the two crystals' tolerances, no part number on record, 100 ppm
// each allowed (200), plus the cascade's quantization - one tick at each
// end of the window, 2 / (n x CLK_PER) - which is under 7 ppm for the
// slowest rate timed here (312.5 kHz over one second): 250 ppm.
constexpr uint32_t board_hz = SysClock::hz;          // 20 MHz: the crystal, CLK_PER at boot
constexpr int32_t ruler_ppm = 250;

/// Ruler B exists only where the board's 32.768 kHz crystal is fitted AND
/// oscillates - two facts of the board file (board::xosc32k,
/// board::xosc32k_runs). Where it does not run, every verdict timed on it
/// is declined with the reason (no_ruler()) and the verdicts that need no
/// ruler still run: letter 1's TIMEBASE and refusals, letter 3's TUNE
/// clamp, letter 5's OSC32K init and TIMEBASE, letter 6's main clock left
/// alone by test A and the untimed half of test B. Test A's test bit
/// needs the crystal running too: the detector watches XOSC32K only once
/// it runs (letter 6).
constexpr bool xtal_ruler = board::xosc32k && board::xosc32k_runs;

void no_ruler(const char* what) {
    skip(what, board::xosc32k ? ": the board's 32.768 kHz crystal is fitted but does not run "
                                "(board.hpp's board::xosc32k_runs)"
                              : ": the board's 32.768 kHz crystal is not fitted "
                                "(board.hpp's board::xosc32k)");
}

using WideLo = Tcb<1>;
using WideHi = Tcb<2>;
using Wide = CascadedCounter<WideLo, WideHi>;
using ChCarry = EventChannel<2>;
using ChSnap = EventChannel<3>;

/// The cascade read as CLK_PER cycles at the board's 20 MHz: the ruler of
/// letter 8's start-up wait (CLK_PER is OSCHF there, untuned, within 3 %
/// of it). Read by software snapshot, so never inside a window whose
/// snapshot channel carries the RTC's overflow.
struct WideRuler {
    static uint32_t now() { return Wide::read(); }
    static constexpr uint32_t hz() { return board_hz; }
};

/// What the registers read before SysClock::init() touched them (main()).
uint8_t boot_mclkctrla = 0, boot_mclkctrlb = 0, boot_oschfctrla = 0, boot_timebase = 0,
        boot_osccfg = 0;
bool boot_matches = false, boot_xtal = false;

/// XOSC32K started forced on (nothing requests it yet) and waited for,
/// at most 1.5 s on the kernel tick (the Ticker runs on OSC32K until
/// ruler_up() moves it onto the running crystal); stopped again when it
/// does not come up, so a failed start leaves nothing enabled.
bool xosc32k_up() {
    if (Xosc32k::enabled() && Xosc32k::stable()) return true;
    Xosc32k::start_crystal(Xosc32kStartup::cycles1k, false, true);
    if (wait_ticks<P>([] { return Xosc32k::stable(); }, ticks_from_ms<P>(1500))) return true;
    Xosc32k::stop();
    return false;
}

/// Ruler B up: the crystal, the Ticker moved onto it, the RTC counter's
/// overflow on the snapshot channel, the cascade at CLK_PER.
bool ruler_up() {
    if constexpr (!xtal_ruler) return false;
    if (!xosc32k_up()) return false;
    if (RtcClock::selected() != RtcSource::xosc32k) {
        Ticker::init();                     // preferred(): the running crystal
    }
    (void)Rtc::init({.prescaler = RtcPrescaler::div1, .period = 32767});
    Wide::init(TcbClock::div1, ChCarry{}, ChSnap{});
    ChSnap::source(Rtc::OvfEvent{});
    Wide::reset();
    return RtcClock::selected() == RtcSource::xosc32k;
}

/// CLK_PER ticks across `n` overflows of the 32768-cycle RTC period; 0
/// when a stamp did not come. The bound of each stamp is the RTC's own
/// period, counted on its overflow flag (no handler takes it here): a
/// stamp is the overflow's event, so a second overflow seen with no
/// capture means the route is broken - between one and two seconds,
/// whatever CLK_PER is. Not the tick, which letter 5 pauses at a 32 kHz
/// CLK_PER; not the cascade, whose snapshot channel carries the RTC's
/// event; not a loop count, whose length would follow CLK_PER (a count
/// of seconds at 20 MHz is half an hour at 32 kHz). The RTC stopping
/// with its crystal stops the bound with it: xosc32k_up() saw the
/// crystal stable before the window opened.
uint32_t xtal_window(uint8_t n) {
    auto stamp = [](uint32_t& out) {
        WideLo::clear_capt();
        WideHi::clear_capt();
        Rtc::clear_ovf();
        uint8_t overflows = 0;
        for (;;) {
            if (WideLo::capt_flag() && WideHi::capt_flag()) {
                out = Wide::captured();
                return true;
            }
            if (Rtc::ovf_flag()) {
                Rtc::clear_ovf();
                if (++overflows >= 2u) {
                    // The capture lands a few CLK_PER after the event: one
                    // look more before giving up.
                    if (WideLo::capt_flag() && WideHi::capt_flag()) {
                        out = Wide::captured();
                        return true;
                    }
                    return false;
                }
            }
        }
    };
    uint32_t first = 0, last = 0;
    if (!stamp(first)) return 0;
    for (uint8_t i = 0; i < n; ++i) {
        if (!stamp(last)) return 0;
    }
    return last - first;
}

/// CLK_PER against the crystal over `n` seconds, in ppm of the ticks the
/// nominal rate would count (`expected_ticks` = n x the rate); INT32_MIN
/// when the ruler did not answer.
int32_t per_vs_xtal(uint8_t n, uint64_t expected_ticks) {
    const uint32_t t = xtal_window(n);
    if (t == 0) return INT32_MIN;
    return static_cast<int32_t>((static_cast<int64_t>(t) - static_cast<int64_t>(expected_ticks)) *
                                1'000'000LL / static_cast<int64_t>(expected_ticks));
}

bool within(int32_t ppm, int32_t bound) {
    return ppm != INT32_MIN && ppm > -bound && ppm < bound;
}

// ---- r: the reset state and the fuse ------------------------------------------------
// Read in main() before the Clock init: the EA starts on OSCHF at the
// fuse's rate behind the prescaler at /6 (12.3.3; MCLKCTRLB resets to
// 0x11, 12.5.2), TIMEBASE at 0 (12.5.7), OSCHFCTRLA at 0x0C with bits 3:2
// undocumented (12.5.8). The init then claims the fuse's rate (matches_fuse,
// one read of FUSE.OSCCFG) and leaves TIMEBASE at ceil(20 MHz / 1 MHz).
void tr_reset() {
    print(serial, "r the reset state (read before the init) and the OSCCFG fuse", crlf);
    print(serial, "  at reset: MCLKCTRLA ", hex(boot_mclkctrla), " MCLKCTRLB ", hex(boot_mclkctrlb),
          " OSCHFCTRLA ", hex(boot_oschfctrla), " TIMEBASE ", boot_timebase, "; FUSE.OSCCFG ",
          hex(boot_osccfg), " (OSCHF ", (boot_osccfg & FUSE_OSCHFFRQ_bm) ? 16 : 20, " MHz)", crlf);
    verdict("CLKSEL at reset is OSCHF", (boot_mclkctrla & CLKCTRL_CLKSEL_gm) == 0);
    verdict("MCLKCTRLB at reset is 0x11 (PEN, DIV6: 12.5.2)", boot_mclkctrlb == 0x11);
    verdict("TIMEBASE at reset is 0 (12.5.7)", boot_timebase == 0);
    // 12.5.8 gives the reset value 0x0C with bits 3:2 undocumented; what
    // a die reads there is printed above, not judged (nothing depends on
    // those two bits, and one die is no contract).
    verdict("the Clock type's claim matches the fuse (20 MHz)", boot_matches);
    verdict("the init started the crystal", boot_xtal);
    const uint8_t tb = ClockTimebase::read();
    const uint8_t b = CLKCTRL.MCLKCTRLB;
    const uint8_t o = CLKCTRL.OSCHFCTRLA;
    print(serial, "  after the init: MCLKCTRLB ", hex(b), " TIMEBASE ", tb, " OSCHFCTRLA ", hex(o), crlf);
    verdict("TIMEBASE = ceil(CLK_PER / 1 MHz) = 20 after the init", tb == 20);
    verdict("the prescaler off (CLK_PER = the crystal's 20 MHz)", b == 0);
    // A write that keeps bits 3:2 and one that clears them look the same
    // when they read 0 at reset: judged only where the part sets them.
    if ((boot_oschfctrla & 0x0C) != 0u) {
        verdict("OSCHFCTRLA's bits 3:2 survive the init's read-modify-write",
                (o & 0x0C) == (boot_oschfctrla & 0x0C));
    } else {
        skip("OSCHFCTRLA's bits 3:2 through the init: they read 0 at reset on this part, "
             "so keeping them cannot be told from clearing them");
    }
}

// ---- 1: the twelve prescalers from the crystal, timed -------------------------------
// Each rate of the ladder is CLK_PER timed against the 32 kHz crystal:
// 20 MHz over the divider exactly (the six-, twelve-, 24- and 48-fold
// ones fractional), within the two crystals. The rates a DynamicClock can
// reach (whole-Hz divisions of 20 MHz) go through DynRounds::set(), which must
// leave TIMEBASE at ceil(rate / 1 MHz) on every switch; the four
// fractional ones DynRounds::set() must refuse, and they are reached with the
// prescaler alone.
// No user listed: the console is retuned by hand (retune()) on every rung,
// so the ladder walks the rungs it cannot follow too (a listed console
// would refuse them, its prepare() answering cannot).
using Dyn = DynamicClock<SysClock>;
using DynRounds = brio::RateRound<brio::Managed<brio::AvrPlatform, Dyn>>;   // its one switch: a clock round

void t1_ladder() {
    print(serial, "1 the twelve prescalers from the 20 MHz crystal, CLK_PER timed on the 32 kHz crystal", crlf);
    // Without the ruler the ladder still runs: TIMEBASE and the refusals
    // are judged, the rates are not (a refused leg is skipped, not judged).
    const bool ruler = ruler_up();
    if constexpr (!xtal_ruler) {
        no_ruler("the rates");
    } else if (!ruler) {
        print(serial, "  no 32 kHz crystal running: the rates are not timed", crlf);
    }
    (void)Dyn::init();
    constexpr ClockDiv divs[] = {ClockDiv::div1, ClockDiv::div2, ClockDiv::div4, ClockDiv::div6,
                                 ClockDiv::div8, ClockDiv::div10, ClockDiv::div12, ClockDiv::div16,
                                 ClockDiv::div24, ClockDiv::div32, ClockDiv::div48, ClockDiv::div64};
    bool all_close = true, tb_right = true, refusals_right = true;
    for (ClockDiv d : divs) {
        const uint32_t div = clock_divisor(d);
        const uint32_t hz = board_hz / div;                 // truncated for a fractional rate
        const bool whole = board_hz % div == 0;
        print(serial, "  /", div, ": ", hz, " Hz", whole ? "" : " (fractional)", crlf);
        retune(hz);
        if (whole) {
            if (DynRounds::set(hz) != RateChange::done) refusals_right = false;
        } else {
            if (DynRounds::set(hz) != RateChange::refused) refusals_right = false;   // must refuse, write nothing
            MainClock::prescale(d);
            ClockTimebase::write(clock_timebase_for(hz + 1u));  // ceil of the true rate
        }
        int32_t ppm = 0;
        if (ruler) {
            (void)xtal_window(1);                            // a window wholly at the new rate
            const uint64_t want = (2ull * board_hz) / div;   // two seconds' ticks, exact for whole rates
            ppm = per_vs_xtal(2, want);
        } else {
            delay_us(clock, 2000);                           // a hold at the rate, untimed
        }
        const uint8_t tb = ClockTimebase::read();
        const uint8_t tb_want = whole ? clock_timebase_for(hz) : clock_timebase_for(hz + 1u);
        if (!within(ppm, ruler_ppm + (whole ? 0 : 1))) all_close = false;
        if (tb != tb_want) tb_right = false;
        print(serial, "    ");
        if (ruler) print(serial, " ", ppm, " ppm against the crystal;");
        print(serial, " TIMEBASE ", tb, " (want ", tb_want, ")", crlf);
    }
    retune(board_hz);
    (void)DynRounds::set(board_hz);
    if (ruler) {
        verdict("every rate is 20 MHz over its divider, within 250 ppm of the crystal", all_close);
    }
    verdict("TIMEBASE = ceil(CLK_PER / 1 MHz) after every switch", tb_right);
    verdict("DynRounds::set() reaches the whole-Hz rates and refuses the fractional ones", refusals_right);
    verdict("back at 20 MHz, TIMEBASE 20", ClockTimebase::read() == 20 && CLKCTRL.MCLKCTRLB == 0);
}

// ---- 2: OSCHF at the fuse's rate against the crystal ---------------------------------
// OSCHF as CLK_PER, untuned, against the 32 kHz crystal: its calibrated
// accuracy at 20 MHz, 5 V and room temperature (35.10.1 gives <1 % at
// 25 C / 3 V and <3 % over the full range - typicals, untested): judged
// against the full-range 3 %.
void t2_oschf() {
    print(serial, "2 OSCHF at the fuse's 20 MHz as CLK_PER, against the 32 kHz crystal", crlf);
    if constexpr (!xtal_ruler) {
        no_ruler("OSCHF's rate");
        return;
    }
    const bool ruler = ruler_up();
    verdict("ruler B runs", ruler);
    if (!ruler) return;
    Oschf::autotune(false);
    Oschf::tune(0);
    (void)MainClock::select(MainSource::oschf);
    (void)xtal_window(1);
    const int32_t ppm = per_vs_xtal(2, 2ull * board_hz);
    const bool stable = Oschf::stable();
    (void)SysClock::init();                  // back to the crystal
    print(serial, "  OSCHF, TUNE 0: ", ppm, " ppm against the crystal (OSCHFS ", stable, ")", crlf);
    verdict("OSCHF within 3 % of 20 MHz (35.10.1, full range)", within(ppm, 30'000));
    verdict("back on the crystal", MainClock::source() == MainSource::extclk);
}

// ---- 3: the manual tune -------------------------------------------------------------
/// TUNE written past both ends reads back clamped to -32 / +31 (12.5.9:
/// a six-bit signed field), and 0 once written back. No clock is timed.
bool tune_clamps() {
    Oschf::tune(-40);
    const int8_t m = Oschf::tune();
    Oschf::tune(40);
    const int8_t p = Oschf::tune();
    Oschf::tune(0);
    return m == -32 && p == 31 && Oschf::tune() == 0;
}

// TUNE swept -32..+31 in steps of 8 with OSCHF as CLK_PER, each step timed
// on the crystal (console silent: +-6 % is beyond a UART's tolerance).
// 35.10.1 gives 0.2 % a step, typical, and no bound: the verdicts are the
// shape (a rising curve, both ends beyond the middle), the step printed.
void t3_tune() {
    print(serial, "3 OSCHF manual tune at 20 MHz: TUNE -32..+31, CLK_PER timed on the crystal "
                  "(silent for ~20 s)", crlf);
    if constexpr (!xtal_ruler) {
        no_ruler("the tune curve");
        verdict("TUNE reads back 0 and clamps at -32 / +31", tune_clamps());
        return;
    }
    const bool ruler = ruler_up();
    verdict("ruler B runs", ruler);
    if (!ruler) return;
    constexpr int8_t steps[] = {-32, -24, -16, -8, 0, 8, 16, 24, 31};
    int32_t ppm[9];
    if (!drained_for_window()) return;
    Oschf::autotune(false);
    Oschf::tune(0);
    (void)MainClock::select(MainSource::oschf);
    for (uint8_t i = 0; i < 9; ++i) {
        Oschf::tune(steps[i]);
        (void)xtal_window(1);
        ppm[i] = per_vs_xtal(1, board_hz);
    }
    Oschf::tune(0);
    (void)SysClock::init();
    bool rising = true;
    print(serial, "  ppm by TUNE:");
    for (uint8_t i = 0; i < 9; ++i) {
        print(serial, " ", static_cast<int16_t>(steps[i]), ":", ppm[i]);
        if (ppm[i] == INT32_MIN || (i > 0 && ppm[i] <= ppm[i - 1])) rising = false;
    }
    const int32_t down = (ppm[4] - ppm[0]) / 32;         // ppm per step, downward half
    const int32_t up = (ppm[8] - ppm[4]) / 31;           // upward half
    print(serial, crlf, "  mean step: ", down, " ppm downward, ", up,
          " ppm upward (35.10.1: 2000 ppm typical)", crlf);
    verdict("every step timed and the curve rises with TUNE", rising);
    verdict("TUNE reads back 0 and clamps at -32 / +31", tune_clamps());
}

// ---- 4: the auto-tune ---------------------------------------------------------------
// OSCHF as CLK_PER detuned by -16 steps, then AUTOTUNE against the 32 kHz
// crystal (12.3.7): it must come back within one tune step of 20 MHz -
// the step measured here, at the tuned value, not the data sheet's
// typical - plus the crystals' 250 ppm, and stay there once cleared. The
// field's code (XOSC32K = 1) reads back with bit 1 clear (12.5.8). The
// TUNE copy after a clear lands within 0.75 us + 3 CLK_MAIN (12.5.9): a
// TUNE written right after the driver's clear must stay written.
void t4_autotune() {
    print(serial, "4 OSCHF auto-tune against the 32 kHz crystal (silent for ~12 s)", crlf);
    if constexpr (!xtal_ruler) {
        no_ruler("the auto-tune (it tunes against the crystal)");
        return;
    }
    const bool ruler = ruler_up();
    verdict("ruler B runs", ruler);
    if (!ruler) return;
    if (!drained_for_window()) return;
    Oschf::autotune(false);
    Oschf::tune(0);
    (void)MainClock::select(MainSource::oschf);
    Oschf::tune(-16);
    (void)xtal_window(1);
    const int32_t detuned = per_vs_xtal(1, board_hz);
    Oschf::autotune(true);
    const uint8_t field = static_cast<uint8_t>(CLKCTRL.OSCHFCTRLA & oschf_autotune_field);
    (void)xtal_window(2);                        // two seconds to converge
    const int32_t tuned = per_vs_xtal(2, 2ull * board_hz);
    Oschf::autotune(false);
    const int8_t at = Oschf::tune();
    (void)xtal_window(1);
    const int32_t held = per_vs_xtal(2, 2ull * board_hz);
    // One step at the tuned value: TUNE + 1 against TUNE.
    Oschf::tune(static_cast<int8_t>(at + 1));
    (void)xtal_window(1);
    const int32_t plus1 = per_vs_xtal(1, board_hz);
    Oschf::tune(at);
    (void)xtal_window(1);
    const int32_t at0 = per_vs_xtal(1, board_hz);
    const int32_t step = plus1 - at0;
    uint8_t kept = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        Oschf::autotune(true);
        delay_us(clock, 10'000);
        Oschf::autotune(false);
        Oschf::tune(5);
        delay_us(clock, 10'000);
        if (Oschf::tune() == 5) ++kept;
    }
    Oschf::tune(0);
    (void)SysClock::init();
    print(serial, "  TUNE -16: ", detuned, " ppm; AUTOTUNE on (field ", hex(field), "): ", tuned,
          " ppm; off, TUNE ", static_cast<int16_t>(at), ": ", held, " ppm; one step there ", step,
          " ppm; a TUNE of 5 after the clear kept ", kept, " of 8", crlf);
    const int32_t bound = (step > 0 ? step : -step) + ruler_ppm;
    verdict("AUTOTUNE's field reads back the XOSC32K code alone", field == oschf_autotune_on);
    verdict("TUNE -16 takes OSCHF below 20 MHz by more than 1 %", detuned != INT32_MIN && detuned < -10'000);
    verdict("the auto-tune brings it within one measured step (+250 ppm) of the crystal",
            step > 0 && within(tuned, bound));
    verdict("cleared, OSCHF keeps the tuned rate (within one step)", step > 0 && within(held, bound));
    verdict("a TUNE written right after the clear is kept (the driver waits the copy out)", kept == 8);
}

// ---- 5: the 32 kHz main clocks ------------------------------------------------------
// OSC32K, then the 32 kHz crystal, as CLK_PER (silent; the Ticker paused:
// a 1024 Hz tick cannot be served at 32 kHz), each timed on the crystal:
// OSC32K within its 10 % (35.10.1, full range), the crystal exactly 32768
// ticks a period (the two ends of the window are the same clock: +-2
// ticks).
void t5_32k() {
    print(serial, "5 OSC32K and the 32 kHz crystal as the main clock (silent for ~8 s)", crlf);
    if constexpr (!xtal_ruler) {
        // OSC32K as CLK_PER untimed: its init, TIMEBASE at 32 kHz, the way
        // back. The crystal as the main clock is not tried.
        if (!drained_for_window()) return;
        retune(32'768);
        Ticker::pause();
        const bool osc_ok = Clock<ClockSource::osc32k, 32'768>::init();
        const MainSource src = MainClock::source();
        const uint8_t tb = ClockTimebase::read();
        retune(board_hz);
        (void)SysClock::init();
        Ticker::resume();
        print(serial, "  OSC32K: source ", hex(static_cast<uint8_t>(src)), ", TIMEBASE ", tb, crlf);
        no_ruler("OSC32K's rate and the crystal as CLK_PER");
        verdict("Clock<osc32k> init", osc_ok && src == MainSource::osc32k);
        verdict("TIMEBASE 1 at 32 kHz (ceil)", tb == 1);
        verdict("back on the 20 MHz crystal", MainClock::source() == MainSource::extclk);
        return;
    }
    const bool ruler = ruler_up();
    verdict("ruler B runs", ruler);
    if (!ruler) return;
    retune(32'768);                  // cannot make the baud there: drains TX, BAUD the arithmetic's refusal
    Ticker::pause();
    const bool osc_ok = Clock<ClockSource::osc32k, 32'768>::init();
    (void)xtal_window(1);
    const uint32_t osc = xtal_window(2);
    const bool x_ok = Clock<ClockSource::xosc32k, 32'768>::init();
    const MainSource src = MainClock::source();
    (void)xtal_window(1);
    const uint32_t x = xtal_window(2);
    const uint8_t tb = ClockTimebase::read();
    retune(board_hz);
    (void)SysClock::init();
    Ticker::resume();
    const int32_t osc_ppm = osc ? static_cast<int32_t>((static_cast<int64_t>(osc) - 65'536LL) *
                                                       1'000'000LL / 65'536LL) : INT32_MIN;
    print(serial, "  OSC32K: ", osc, " ticks in 2 s (", osc_ppm, " ppm); the crystal: ", x,
          " ticks in 2 s (nominal 65536), source ", hex(static_cast<uint8_t>(src)),
          ", TIMEBASE ", tb, crlf);
    verdict("Clock<osc32k> and Clock<xosc32k> init", osc_ok && x_ok);
    verdict("OSC32K within 10 % (35.10.1, full range)", within(osc_ppm, 100'000));
    verdict("the crystal as CLK_PER: 65536 ticks in two of its own seconds (+-2)",
            src == MainSource::xosc32k && x >= 65'534u && x <= 65'538u);
    verdict("TIMEBASE 1 at 32 kHz (ceil)", tb == 1);
    verdict("back on the 20 MHz crystal", MainClock::source() == MainSource::extclk);
}

// ---- 6: the clock failure detector --------------------------------------------------
// A (12.3.5.3.1): CFDSRC = XOSC32K and CFDTST - the flag and the interrupt,
// the main clock untouched. B (12.3.5.3.2): CFDSRC = the main clock and
// CFDTST - the main clock falls back to the start-up source "at its reset
// frequency" with CLKOUT cleared: what the prescaler does then is not
// said, so MCLKCTRLB is read and CLK_PER timed on the crystal; the flag
// re-fires every ten OSC32K cycles while the condition holds (12.3.5.2):
// counted over 20 ms - 65.6 expected at 305 us, OSC32K's 10 % and one
// edge either end: 58..74.
volatile uint16_t cfd_hits = 0;
volatile uint8_t cfd_source_seen = 0xFF;

void t6_cfd() {
    print(serial, "6 the clock failure detector: A on the 32 kHz crystal (test bit), B on the main clock", crlf);
    // A's test bit needs the crystal running (below); B needs it only for
    // its rate, timed on the ruler where there is one.
    bool ruler = false;
    if constexpr (xtal_ruler) {
        ruler = ruler_up();
        verdict("ruler B runs", ruler);
        if (!ruler) return;
    }
    // A. The detector watches only an active source (12.3.5.1). With no
    // ruler the oscillator is still started forced on, enabled while A
    // runs, and the interrupts are counted without the test bit and with
    // it - printed, not judged: on the AVR64EA48 board, whose crystal is
    // enabled and never oscillates, both counts read 0 (the detector does
    // not watch a source that never started, neither its real failure nor
    // the test bit), so the test bit is judged only on a running crystal.
    uint16_t control_hits = 0;
    if (!ruler) {
        Xosc32k::start_crystal(Xosc32kStartup::cycles1k, false, true);
        cfd_hits = 0;
        ClockFailure::clear();
        ClockFailure::interrupt(true, /*nmi=*/false);
        ClockFailure::watch(CfdSource::xosc32k);
        delay_us(clock, 20'000);
        control_hits = brio::whole<P>(cfd_hits);
        ClockFailure::stop();
        delay_us(clock, 2'000);
    }
    // 12.3.5.3.1's run-time test of a source other than the main clock, in
    // its order: the detector off, the flag cleared, then CFDTST written
    // with CFDEN in one store (watch(src, true)).
    cfd_hits = 0;
    ClockFailure::stop();
    ClockFailure::clear();
    ClockFailure::interrupt(true, /*nmi=*/false);
    ClockFailure::watch(CfdSource::xosc32k, /*forced=*/true);
    delay_us(clock, 20'000);
    const uint16_t a_hits = brio::whole<P>(cfd_hits);
    const MainSource a_src = MainClock::source();
    ClockFailure::test(false);
    ClockFailure::stop();
    delay_us(clock, 2'000);
    ClockFailure::clear();
    cfd_hits = 0;
    if (!ruler) Xosc32k::stop();
    if (!ruler) {
        print(serial, "  A: interrupts in 20 ms without the test bit (XOSC32K enabled, not "
                      "oscillating) ", control_hits, crlf);
    }
    print(serial, "  A: interrupts in 20 ms ", a_hits, ", main clock ", hex(static_cast<uint8_t>(a_src)),
          " (EXTCLK = 3)", crlf);
    if (ruler) {
        verdict("A: the test bit on XOSC32K raises the interrupt, repeatedly (58..74 in 20 ms)",
                a_hits >= 58 && a_hits <= 74);
    } else {
        no_ruler("A's test bit (the detector watches XOSC32K only once it runs)");
    }
    verdict("A: the main clock untouched", a_src == MainSource::extclk);
    // B: the console cannot know the fallback rate until it is read back.
    if (!drained_for_window()) {
        ClockFailure::interrupt(false);
        return;
    }
    ClockFailure::watch(CfdSource::main);
    ClockFailure::test(true);
    delay_us(clock, 2'000);                  // at most 2 ms, possibly 12 at a /6 fallback
    const uint8_t a = CLKCTRL.MCLKCTRLA;
    const uint8_t b = CLKCTRL.MCLKCTRLB;
    const MainSource b_src = MainClock::source();
    const uint32_t div = (b & CLKCTRL_PEN_bm) ? clock_divisor(static_cast<ClockDiv>(b)) : 1u;
    int32_t b_ppm = INT32_MIN;
    if (ruler) {
        (void)xtal_window(1);
        b_ppm = per_vs_xtal(1, board_hz / div);
    }
    ClockFailure::test(false);
    ClockFailure::interrupt(false);
    ClockFailure::stop();
    ClockFailure::clear();
    const uint16_t b_hits = brio::whole<P>(cfd_hits);
    (void)SysClock::init();
    if constexpr (board::clkout) MainClock::clkout(true);
    retune(board_hz);
    print(serial, "  B: after the forced failure: MCLKCTRLA ", hex(a), " MCLKCTRLB ", hex(b),
          " -> CLK_PER = OSCHF / ", div);
    if (ruler) print(serial, ": ", b_ppm, " ppm of that against the crystal");
    print(serial, "; interrupts ", b_hits, crlf);
    // CLKOUT was set before the failure where the board allows it
    // (main()), so the bit's clear is the hardware's (12.3.5.3.2).
    verdict("B: the main clock fell back to OSCHF, CLKOUT cleared", b_src == MainSource::oschf &&
            (a & CLKCTRL_CLKOUT_bm) == 0);
    if (ruler) {
        verdict("B: CLK_PER is OSCHF at the fuse's rate over the prescaler read back (within 3 %)",
                within(b_ppm, 30'000));
    } else {
        no_ruler("B's fallback rate");
    }
    verdict("B: the interrupt ran", b_hits >= 1);
    verdict(board::clkout ? "recovered: the crystal re-selected, CLKOUT on"
                         : "recovered: the crystal re-selected",
            MainClock::source() == MainSource::extclk &&
                (!board::clkout || (CLKCTRL.MCLKCTRLA & CLKCTRL_CLKOUT_bm) != 0));
}

// ---- 7: the status bits, the request, the read-modify-write ------------------------
// MCLKSTATUS with the crystal as the main clock; OSCHFS with OSCHF idle
// and RUNSTDBY on (on the DB the status follows the REQUEST: printed);
// Oschf::run_standby() never writes OSCHFCTRLA's undocumented bits 3:2.
void t7_status() {
    print(serial, "7 MCLKSTATUS, OSCHFCTRLA's read-modify-write, TIMEBASE", crlf);
    const uint8_t st = CLKCTRL.MCLKSTATUS;
    print(serial, "  MCLKSTATUS=", hex(st), ": EXTS=", (st >> 4) & 1, " XOSC32KS=", (st >> 3) & 1,
          " OSC32KS=", (st >> 2) & 1, " OSCHFS=", (st >> 1) & 1, " SOSC=", st & 1, crlf);
    verdict("EXTS set (the crystal running)", (st & CLKCTRL_EXTS_bm) != 0);
    verdict("not switching", (st & CLKCTRL_SOSC_bm) == 0);
    const uint8_t before = CLKCTRL.OSCHFCTRLA;
    Oschf::run_standby(false);
    const uint8_t off = CLKCTRL.OSCHFCTRLA;
    const uint8_t st_off = CLKCTRL.MCLKSTATUS;
    Oschf::run_standby(true);
    const uint8_t on = CLKCTRL.OSCHFCTRLA;
    print(serial, "  OSCHFCTRLA ", hex(before), " -> RUNSTDBY off ", hex(off), " (OSCHFS ",
          (st_off >> 1) & 1, ") -> on ", hex(on), crlf);
    verdict("RUNSTDBY writable through CCP", (off & CLKCTRL_RUNSTDBY_bm) == 0 &&
            (on & CLKCTRL_RUNSTDBY_bm) != 0);
    // As in letter r: kept and cleared look the same when the bits read 0.
    if ((before & 0x0C) != 0u) {
        verdict("bits 3:2 kept by both writes",
                (off & 0x0C) == (before & 0x0C) && (on & 0x0C) == (before & 0x0C));
    } else {
        skip("OSCHFCTRLA's bits 3:2 through RUNSTDBY's writes: they read 0 here, so keeping "
             "them cannot be told from clearing them");
    }
    verdict("TIMEBASE 20 at 20 MHz", ClockTimebase::read() == 20);
    verdict("the fuse still matches the claim", SysClock::matches_fuse());
}

// ---- 8: the crystal's start-up --------------------------------------------------------
/// The last run's start-up times and the driver's wait, kept where a
/// debugger reads them as well as the console.
volatile uint32_t startup_us[3] = {0, 0, 0};
volatile uint32_t wait_bound_us = 0;
volatile uint8_t exts_before_start = 0;   ///< bit i: EXTS still read 1 a millisecond after the stop
volatile uint8_t t8_failed = 0;           ///< bit i: verdict i of the letter failed

// With the main clock on OSCHF (20 MHz), XOSCHF is stopped and started
// again forced on (RUNSTDBY) with each CSUTHF (256 / 1k / 4k cycles,
// 12.5.12); the cascade counts CLK_PER from the start to EXTS. 35.10.3
// leaves the start-up blank: the times are printed, judged only against
// the floor (the counted cycles at 20 MHz: 12.8 / 51.2 / 204.8 us) and
// init()'s wait for the crystal (a SourceWait of 0xFFFF polls, timed here
// with a mask nothing sets), which must outlast every one. The
// times are read on OSCHF (untuned, within 3 %): the floor is the counted
// cycles less that 3 %.
void t8_xtal_startup() {
    print(serial, "8 XOSCHF start-up with CSUTHF 256 / 1k / 4k cycles", crlf);
    // The snapshot channel cleared of the RTC's overflow an earlier letter
    // may have left on it: every read here is a software snapshot alone.
    Wide::init(TcbClock::div1, ChCarry{}, ChSnap{});
    ChSnap::off();
    Wide::reset();
    if (!drained_for_window()) return;
    (void)MainClock::select(MainSource::oschf);
    constexpr XoschfStartup suts[] = {XoschfStartup::cycles256, XoschfStartup::cycles1k,
                                      XoschfStartup::cycles4k};
    constexpr uint32_t floors_cycles[] = {256, 1024, 4096};
    volatile uint32_t (&us)[3] = startup_us;
    bool came = true, above = true;
    exts_before_start = 0;
    for (uint8_t i = 0; i < 3; ++i) {
        Xoschf::stop();
        delay_us(clock, 1000);
        if (Xoschf::stable()) exts_before_start = static_cast<uint8_t>(exts_before_start | (1u << i));
        // The start-up waited for at most a second on the cascade (CLK_PER
        // = OSCHF at 20 MHz, within its 3 %); t1 is read at the first turn
        // that saw EXTS, a turn late at most - one load and a snapshot.
        const uint32_t t0 = Wide::read();
        Xoschf::start_crystal(board_hz, suts[i], true);
        const bool up = wait_until<WideRuler>([] { return Xoschf::stable(); }, 1'000'000u);
        const uint32_t t1 = Wide::read();
        if (!up) came = false;
        us[i] = (t1 - t0) / (board_hz / 1'000'000u);
        // CLK_PER is OSCHF at 20 MHz here, the crystal's own nominal
        // rate, untuned: up to 3 % off over the full range (35.10.1). So
        // the counted crystal cycles are at least 97 % of as many CLK_PER
        // ticks (4096 -> 3973); the two clocks agree no better than that.
        if (t1 - t0 < floors_cycles[i] * 97u / 100u) above = false;
    }
    // init()'s bound for the crystal: 0xFFFF polls of SourceWait's loop
    // (avrxt/clock.hpp), timed whole with a mask nothing sets.
    const uint32_t s0 = Wide::read();
    SourceWait bound(0xFFFFu, SysClock::wdt_cycles, source_wait_own_cycles);   // init()'s own budget
    (void)bound.clkctrl(0u);                           // a mask nothing sets: the full bound
    const uint32_t spin_cycles = Wide::read() - s0;
    wait_bound_us = spin_cycles / (board_hz / 1'000'000u);
    (void)SysClock::init();
    WideLo::disable();
    WideHi::disable();
    print(serial, "  start-up to EXTS: ", us[0], " / ", us[1], " / ", us[2],
          " us; init()'s wait of 0xFFFF polls spins for ", spin_cycles / (board_hz / 1'000'000u),
          " us at 20 MHz", crlf);
    const bool outlasts = came && spin_cycles / (board_hz / 1'000'000u) > us[2];
    const bool back = MainClock::source() == MainSource::extclk;
    t8_failed = static_cast<uint8_t>((came ? 0 : 1) | (above ? 0 : 2) | (outlasts ? 0 : 4) | (back ? 0 : 8));
    verdict("the crystal came up with every CSUTHF", came);
    verdict("each start-up at least its counted cycles (less OSCHF's 3 %)", above);
    verdict("init()'s wait outlasts the slowest start-up seen", outlasts);
    verdict("back on the crystal", back);
}

using TestFn = void (*)();
struct Test { char key; TestFn fn; };
constexpr Test tests[] = {
    {'r', tr_reset}, {'1', t1_ladder}, {'2', t2_oschf}, {'3', t3_tune}, {'4', t4_autotune},
    {'5', t5_32k}, {'6', t6_cfd}, {'7', t7_status}, {'8', t8_xtal_startup},
};

void run(TestFn fn) {
    passed = failed = 0;
    skipped = 0;
    fn();
    tally("  -> ", passed, failed, skipped);
    print(serial, crlf);
}

void help() {
    print(serial, "test_avr_clock (AVR EA): r reset state + fuse | 1 prescaler ladder | 2 OSCHF | "
                  "3 tune | 4 auto-tune | 5 32 kHz main | 6 clock failure | 7 status | "
                  "8 crystal start-up | a all", crlf);
}

} // namespace

ISR(USART2_RXC_vect) { (void)Serial::rxc(); }
ISR(USART2_DRE_vect) { Serial::dre(); }
ISR(RTC_PIT_vect)    { Ticker::pit(); }
ISR(CLKCTRL_CFD_vect) {
    cfd_source_seen = static_cast<uint8_t>(ClockFailure::cfd());   // clears the flag
    if (cfd_hits != 0xFFFF) cfd_hits = cfd_hits + 1;
}

int main() {
    // FIRST: the reset state, before the init writes any of it.
    boot_mclkctrla = CLKCTRL.MCLKCTRLA;
    boot_mclkctrlb = CLKCTRL.MCLKCTRLB;
    boot_oschfctrla = CLKCTRL.OSCHFCTRLA;
    boot_timebase = ClockTimebase::read();
    boot_osccfg = FUSE.OSCCFG;
    boot_matches = SysClock::matches_fuse();
    boot_xtal = SysClock::init();
    Serial::init(clock, baud);
    Ticker::init();
    if constexpr (board::clkout) MainClock::clkout(true);   // CLK_PER on PA7
    sei();
    auto board = board_id();
    if (board.empty()) board = "?";
    print(serial, crlf, "test_avr_clock - CLKCTRL test suite (board ", board,
          ", boot clk=", boot_xtal ? "XTAL" : "OSCHF", " ", board_hz / 1'000'000u,
          " MHz, silicon rev ", hex(SYSCFG.REVID),
          board::clkout ? ", CLKOUT on PA7)" : ", CLKOUT off: PA7 not free)", crlf);
    help();
    print(serial, "> ");
    for (;;) {
        uint8_t c;
        if (!Serial::read_byte(c)) continue;
        if (c == '\r' || c == '\n') continue;
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') { help(); }
        else if (c == 'a' || c == 'A') {
            uint16_t tp = 0, tf = 0, ts = 0;
            for (const Test& t : tests) { run(t.fn); tp += passed; tf += failed; ts += skipped; }
            tally("ALL: ", tp, tf, ts);
        } else {
            bool found = false;
            for (const Test& t : tests) if (t.key == c) { run(t.fn); found = true; }
            if (!found) print(serial, "unknown letter (? for the menu)", crlf);
        }
        print(serial, "> ");
    }
}

#endif  // CLKCTRL_FRQSEL_gm
