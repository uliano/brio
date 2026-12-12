// test_samc_rtc - the reference bench suite for samc21/rtc.hpp.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the driver
// under it.
//
// NOTHING TO WIRE. Every clock the RTC can run on is on the die, and
// every witness this suite uses is on the die too.
//
// THE INSTRUMENTS, and why there are three of them:
//   - a TC PAIR (TC0+TC1) free-running as a 32-bit counter at 3 MHz is
//     the STOPWATCH, and it is clocked FROM THE BOARD'S 24 MHz CRYSTAL
//     through generator 2 - not from GCLK0. That matters: GCLK0 is
//     OSC48M, an RC that is 5100 ppm slow and wanders while it runs
//     (docs/samc21/clock.md), and letter d is trying to see a 129 ppm
//     effect. If the crystal does not start, everything falls back to
//     OSC48M and the boot banner says so.
//   - samc21/freqm.hpp measures the 32 kHz oscillator the RTC is running
//     on against that same crystal, so the frequencies printed here are
//     ABSOLUTE and not RC-scaled - and the RTC's own rate, counted on
//     the same ruler, can be compared to them directly.
//   - samc21/evsys.hpp + TC4 are the event witness: TC4 in COUNT16 with
//     EVACT = COUNT (35.6.2.5.3), so its counter advances on an incoming
//     event and on nothing else, and the number it holds is the number
//     of RTC events that arrived.
//
// THE SCALE, said once so no number below needs a footnote: everything
// is weighed against the crystal. What is NOT crystal-stable is the RTC
// SOURCE - all four selects available on this board are internal RCs,
// and their own short-term wander is the floor under every rate verdict
// here. The letters print that wander rather than assuming it away.
//
// What is exercised, letter by letter:
//   a  the block: the three modes, the two protections, the refusals,
//      and the register the software reset does not touch
//   b  THE COUNTER COUNTS ITS SOURCE, proven scale-free against FREQM,
//      on all four of the 32 kHz clock selects this board can reach
//   c  the prescaler ratios, and the OFF code that divides by one while
//      silencing every periodic event
//   d  FREQCORR measured: the digital trim's sign, its size and its
//      linearity, against a stopwatch
//   e  events and interrupts: a compare event counted once, the
//      periodic event counted exactly over a window, and MATCHCLR
//      raising two flags at once
//   f  what the read synchronization costs and what it hides
//   g  mode 1: PER as TOP, two compares, and the period formula
//   h  mode 2: the calendar's boundaries, the chapter's own leap rule,
//      the top-of-range wrap and the masked alarm
//   i  the OVERFLOW event counted through EVSYS, the alarm's mask ladder
//      rung by rung (each matching exactly the fields it names), the
//      12-hour clock across midnight and noon, and release()
//   r  (by name only: it reboots the board) the COUNT across a system
//      reset, Reset::warm() asked at the next boot
//
// NOTE for anyone adding a letter: a printed line must NEVER contain the
// two characters "->", because bin/brio looks for that arrow to
// find a letter's tally line and truncates the capture on a stray one.
//
// build: boards = c21j
// build: monitor_speed = 115200

#include <stdint.h>

#include "samc21/clock.hpp"
#include "samc21/evsys.hpp"
#include "samc21/freqm.hpp"
#include "samc21/nvic.hpp"
#include "samc21/osc32kctrl.hpp"
#include "samc21/pin.hpp"
#include "samc21/platform.hpp"
#include "samc21/reset.hpp"
#include "samc21/rtc.hpp"
#include "samc21/sercom.hpp"
#include "samc21/tc.hpp"
#include "samc21/ticker.hpp"
#include "kernel/time.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
constexpr SysClock clock;

/// Letter r's leg across the reset (the letter says what it holds). Inline
/// and in .noinit: the section survives the crt, and gcc gives an inline
/// variable with a section attribute the COMDAT group the platform's own
/// .noinit record has (test_samc_platform's token says more).
struct RtcTokenStore {
    uint32_t magic;
    uint32_t count;
    uint16_t pass;
    uint16_t fail;
};
[[gnu::section(".noinit")]] inline volatile RtcTokenStore rtc_token_store;

namespace {

using namespace brio;

constexpr UartPads console_pads{
    .tx = SercomPad::pad0,
    .rx = SercomPad::pad1,
    .tx_pin = {'B', 30, PinFunction::d},
    .rx_pin = {'B', 31, PinFunction::d},
};
using Serial = Uart<5, console_pads>;
constexpr Serial serial;

TestBench<Serial> bench;

/// The SysTick ticker read as CPU cycles: the ruler of this suite's
/// time-outs and fixed pauses (util/test_wait.hpp). Every RATE below is
/// timed on the crystal stopwatch instead; this ruler only bounds waits.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

using P = SamPlatform;

/// A fixed pause of `ms` milliseconds on the ruler.
void pause_ms(uint32_t ms) { brio::spin_us<Ruler>(ms * 1000u); }

using brio::crlf;
using brio::print;

// ---------------------------------------------------------------------------
// The stopwatch: TC0 + TC1 as one 32-bit counter, and THE RULER IS THE
// BOARD'S CRYSTAL.
//
// The obvious source would be GCLK0, which is OSC48M - and OSC48M is an
// RC that measures 5100 ppm slow with a wander of its own
// (docs/samc21/clock.md). Every rate in this suite would then be reported
// on a scale nobody can trust, and letter d's 129 ppm trim would be
// buried under the ruler's own movement. So generator 2 is pointed at
// the 24 MHz crystal on PA14/PA15 and both the stopwatch AND the
// frequency meter's reference are taken from there. If the crystal does
// not start, everything falls back to OSC48M and the banner says so.
// ---------------------------------------------------------------------------
using Stopwatch = Tc<0>;
constexpr uint32_t crystal_hz = 24'000'000UL;
constexpr uint8_t gen_crystal = 2;

uint32_t stopwatch_hz = SysClock::hz / 8u;
uint32_t ruler_hz = SysClock::hz;    ///< what the FREQM measures against
uint8_t ruler_gen = 0;
bool on_crystal = false;

bool stopwatch_start() {
    on_crystal = Xosc::init(XoscConfig{.hz = crystal_hz, .startup = 4}) &&
                 Gclk<gen_crystal>::configure(
                     GclkConfig{.source = GclkSource::xosc});
    if (on_crystal) {
        ruler_gen = gen_crystal;
        ruler_hz = crystal_hz;
        stopwatch_hz = crystal_hz / 8u;
    }
    if (!Stopwatch::init(ruler_gen)) {
        return false;
    }
    if (!Stopwatch::configure(TcConfig{.mode = TcMode::count32,
                                       .prescaler = TcPrescaler::div8})) {
        return false;
    }
    return Stopwatch::enable(true);
}

uint32_t ticks_now() { return Stopwatch::count32(); }


// ---------------------------------------------------------------------------
// The event witness: TC4 counting events, which is EVSYS user 27 (TC4 EVU,
// table 29-3, all three paths). The stopwatch holds TC0 and TC1; TC4 has
// its generic clock channel to itself (35.5.3), so arming and releasing
// it touches neither.
// ---------------------------------------------------------------------------
using Witness = Tc<4>;
constexpr uint8_t user_witness = Witness::event_user;
constexpr uint8_t ev_ch = 0;

// COUNT16 on the normal-frequency waveform: the count action is refused
// beside a PWM waveform (35.6.2.5.3), and nothing here drives a pad.
constexpr TcConfig witness_cfg{.mode = TcMode::count16,
                               .waveform = TcWaveform::normal_frequency};
constexpr TcEventConfig witness_events{.action = TcEventAction::count,
                                       .input_enable = true};
static_assert(tc_event_config_valid(witness_cfg, witness_events),
              "the witness counts events, which a PWM waveform would refuse");

/// Arm the witness from zero: the software reset inside init() clears
/// COUNT, and EVCTRL is written before the enable because it is
/// enable-protected (35.6.2.1). GCLK_TC from generator 0 clocks the
/// counter's own domain; the events are what it counts.
bool witness_arm() {
    return Witness::init(0) && Witness::configure(witness_cfg) &&
           Witness::event_config(witness_cfg, witness_events) &&
           Witness::enable(true);
}

/// How many events the witness has counted - a READSYNC read (35.6.8).
uint16_t witnessed() { return Witness::count16(); }

/// The RTC counter's phase, modulo `period`, at which the witness counts
/// a periodic event: the counter is read, then the witness, so the event
/// fell between the previous witness read and this one. Bounded by the
/// stopwatch; nothing when no event arrives inside 50 ms.
std::optional<uint32_t> periodic_phase(uint32_t period) {
    const uint16_t n = witnessed();
    const uint32_t t0 = ticks_now();
    while (ticks_now() - t0 < stopwatch_hz / 20u) {
        const uint32_t c = Rtc::count32();
        if (witnessed() != n) {
            return c % period;
        }
    }
    return std::nullopt;
}

/// Spin until the RTC counter sits within four ticks after phase `q` of
/// `period`, and answer the counter there. Bounded by the stopwatch.
std::optional<uint32_t> rtc_at_phase(uint32_t q, uint32_t period) {
    const uint32_t t0 = ticks_now();
    while (ticks_now() - t0 < stopwatch_hz / 20u) {
        const uint32_t c = Rtc::count32();
        if ((c + period - q) % period < 4u) {
            return c;
        }
    }
    return std::nullopt;
}

// ---------------------------------------------------------------------------
// The frequency meter: whatever generator 5 is sourced from, measured
// against OSC48M.
// ---------------------------------------------------------------------------
constexpr uint8_t gen_slow = 5;
using GenSlow = Gclk<gen_slow>;

/// Time for a generator switch to settle before the meter reads it:
/// 30 ms, about a thousand periods of a 32 kHz root, where the switch
/// takes a few periods of the slower clock (16.6.2.6).
void settle() { pause_ms(30u); }

bool route_slow(GclkSource src_sel) {
    if (!GenSlow::configure(GclkConfig{.source = src_sel})) {
        return false;
    }
    settle();
    return GenSlow::enabled();
}

/// Eight measurements averaged, and the spread reported through
/// `spread_ppm`. One FREQM measurement of a 32 kHz clock at REFNUM 255
/// averages over eight milliseconds, where the RTC window below averages
/// over a second; the two instruments therefore see different slices of
/// the same RC's short-term wander, and that difference is the floor
/// under every comparison in letter b. Averaging shrinks it; the printed
/// spread is what says by how much.
std::optional<uint32_t> measure_slow_hz(uint32_t* spread_ppm = nullptr) {
    const uint8_t refnum = Freqm::refnum_for(ruler_hz / 32768u);
    if (!Freqm::init(FreqmConfig{.measured_generator = ruler_gen,
                                 .reference_generator = gen_slow,
                                 .refnum = refnum})) {
        return std::nullopt;
    }
    uint64_t sum = 0;
    uint32_t lo = 0xFFFFFFFFUL;
    uint32_t hi = 0;
    for (uint8_t i = 0; i < 8u; ++i) {
        const auto count = Freqm::measure();
        if (!count || *count == 0u) {
            Freqm::release();
            return std::nullopt;
        }
        // count = REFNUM x f_ruler / f_slow
        const uint32_t hz = static_cast<uint32_t>(
            (static_cast<uint64_t>(refnum) * ruler_hz) / *count);
        sum += hz;
        lo = hz < lo ? hz : lo;
        hi = hz > hi ? hz : hi;
    }
    Freqm::release();
    const uint32_t mean = static_cast<uint32_t>(sum / 8u);
    if (spread_ppm != nullptr) {
        *spread_ppm = mean == 0u ? 0u
                                 : static_cast<uint32_t>(
                                       (static_cast<uint64_t>(hi - lo) *
                                        1'000'000ULL) / mean);
    }
    return mean;
}

// ---------------------------------------------------------------------------
// The RTC's clock, which lives in ANOTHER driver
//
// OSC32KCTRL.RTCCTRL is samc21/osc32kctrl.hpp's register, and samc21/rtc.hpp
// never writes it (see that header's fact 1). 21.6.7 asks for the RTC to
// be disabled first, so the order below is the one the doc shows.
// ---------------------------------------------------------------------------
bool select_rtc_clock(RtcClock which) {
    (void)Rtc::enable(false);
    Osc32kctrl::rtc_clock(which);
    return Osc32kctrl::rtc_clock() == which;
}

/// Bring the RTC up on `which` in `cfg`, from whatever state it is in.
bool rtc_up(RtcClock which, const RtcConfig& cfg) {
    if (!Rtc::init()) {
        return false;
    }
    if (!select_rtc_clock(which)) {
        return false;
    }
    if (!Rtc::init()) {   // reset again, now on the clock that will drive it
        return false;
    }
    return Rtc::configure(cfg) && Rtc::enable(true);
}

/// The wait for COUNT's next change, bounded on the kernel tick: 100 ms
/// is three periods of the slowest counter measured here (32 Hz, DIV1024
/// on a 32 kHz root). Its turn is one raw COUNT read and one load of the
/// tick count, so the change is seen within a few cycles - the edge
/// alignment below depends on that, and a ruler read in every turn
/// (about 70 cycles) would loosen it. False when COUNT never moved.
bool next_count_edge() {
    const uint32_t v = Rtc::count32_raw();
    return brio::wait_ticks<P>([v] { return Rtc::count32_raw() != v; },
                               brio::ticks_from_ms<P>(100));
}

/// The counter's rate, in hertz on the stopwatch's scale, over a window
/// of at least `window_ticks` stopwatch ticks; zero when the counter
/// does not move.
///
/// BOTH ENDS ARE EDGE-ALIGNED - the window opens and closes on a change
/// of COUNT - so the count is a whole number by construction and the
/// +-1 that would otherwise dominate a 32 Hz measurement is gone. The
/// read path's own latency is the same at both ends and cancels.
/// The answer is in MILLIHERTZ, and that is not fussiness: at DIV1024 a
/// 32 kHz source drives the counter at 32.4 Hz, and an integer-hertz
/// answer would throw away 13000 ppm - more than any effect this suite
/// is trying to see - before the arithmetic even starts.
uint32_t count_rate_mhz(uint32_t window_ticks) {
    if (!next_count_edge()) {
        return 0u;
    }
    const uint32_t c0 = Rtc::count32_raw();
    const uint32_t t0 = ticks_now();
    while ((ticks_now() - t0) < window_ticks) {
    }
    if (!next_count_edge()) {
        return 0u;
    }
    const uint32_t c1 = Rtc::count32_raw();
    const uint32_t elapsed = ticks_now() - t0;
    return static_cast<uint32_t>(
        (static_cast<uint64_t>(c1 - c0) * stopwatch_hz * 1000ULL) / elapsed);
}

/// How many stopwatch ticks `counts` counter ticks take, EDGE-ALIGNED at
/// both ends: the window starts and ends on a change of COUNT, so the
/// read path's own latency is common to both and cancels exactly. That
/// is what makes a 129 ppm trim measurable at all. Zero when the counter
/// does not move, or does not cover `counts` within 2 s - four times the
/// half second every caller's window lasts. The run's wait is on the
/// kernel tick for the reason next_count_edge() gives.
uint32_t span_ticks(uint32_t counts) {
    if (!next_count_edge()) {
        return 0u;
    }
    const uint32_t start = Rtc::count32_raw();
    const uint32_t t0 = ticks_now();
    const uint32_t target = start + counts;
    if (!brio::wait_ticks<P>(
            [target] { return static_cast<int32_t>(Rtc::count32_raw() - target) >= 0; },
            brio::ticks_from_ms<P>(2000))) {
        return 0u;
    }
    return ticks_now() - t0;
}

uint32_t abs_diff(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }

/// |a - b| as parts per million of b.
uint32_t ppm_of(uint32_t a, uint32_t b) {
    if (b == 0u) {
        return 0xFFFFFFFFUL;
    }
    return static_cast<uint32_t>((static_cast<uint64_t>(abs_diff(a, b)) *
                                  1'000'000ULL) / b);
}

void print_clock(const RtcClockValue& v) {
    print(serial, "year+", v.year, " ", v.month, "/", v.day, " ", v.hour, ":",
          v.minute, ":", v.second, v.pm ? " PM" : "");
}

/// The interrupt witness for letter e.
volatile uint16_t rtc_irq_seen = 0;
volatile uint32_t rtc_irq_count = 0;

// =============================================================================
// a - the block, its two protections and its refusals
// =============================================================================
void ta_block() {
    bench.verdict("the RTC claims its APB clock and resets", Rtc::init());
    bench.verdict("and comes out of the reset disabled, in mode 0, with the "
                  "prescaler OFF and the read synchronization OFF",
                  !Rtc::enabled() && Rtc::mode() == RtcMode::count32 &&
                      Rtc::prescaler() == RtcPrescaler::off && !Rtc::read_sync());

    // DBGCTRL IS THE ONE REGISTER SWRST DOES NOT TOUCH (24.8.6), which is
    // a claim worth checking rather than repeating.
    Rtc::debug_run(true);
    bench.verdict("DBGCTRL takes the debug-run bit", Rtc::debug_run());
    bench.verdict("the RTC resets again", Rtc::reset());
    bench.verdict("and DBGCTRL SURVIVES the software reset - the one register "
                  "24.8.6 exempts",
                  Rtc::debug_run());
    Rtc::debug_run(false);

    // THE CLOCK IS ANOTHER DRIVER'S. This is the whole division of
    // labour in three lines: the select is written through
    // samc21/osc32kctrl.hpp, and samc21/rtc.hpp has no verb for it at all.
    bench.verdict("the RTC's clock is chosen through OSC32KCTRL, with the RTC "
                  "disabled first (21.6.7)",
                  select_rtc_clock(RtcClock::ulp_32k));
    bench.verdict("and reads back from that driver",
                  Osc32kctrl::rtc_clock() == RtcClock::ulp_32k);

    // Enable-protection, observed rather than assumed.
    constexpr RtcConfig cfg{.mode = RtcMode::count32,
                            .prescaler = RtcPrescaler::div1};
    bench.verdict("a configuration lands while the RTC is disabled",
                  Rtc::configure(cfg));
    bench.verdict("with mode, prescaler and the read synchronization all "
                  "reading back",
                  Rtc::mode() == RtcMode::count32 &&
                      Rtc::prescaler() == RtcPrescaler::div1 && Rtc::read_sync());
    bench.verdict("the RTC enables", Rtc::enable(true));
    bench.verdict("and now the driver REFUSES a configuration - CTRLA's fields "
                  "are enable-protected (24.6.2.1)",
                  !Rtc::configure(RtcConfig{.prescaler = RtcPrescaler::div1024}));
    bench.verdict("the driver refuses EVCTRL too, which is enable-protected as a "
                  "whole",
                  !Rtc::event_config(cfg, RtcEventConfig{.overflow_out = true}));
    // The driver refuses before it writes, so the silicon's own protection
    // is asked with a raw store: ENABLE kept, PRESCALER changed to DIV1024.
    // An enable-protected field ignores the write (24.6.2.1); the store
    // still synchronizes ENABLE, which is waited for.
    const uint16_t ctrla_before = RTC_REGS->MODE0.RTC_CTRLA;
    RTC_REGS->MODE0.RTC_CTRLA = static_cast<uint16_t>(
        (ctrla_before & ~RTC_MODE0_CTRLA_PRESCALER_Msk) |
        RTC_MODE0_CTRLA_PRESCALER(RTC_MODE0_CTRLA_PRESCALER_DIV1024_Val));
    const bool raw_synced = Rtc::sync_wait(RTC_MODE0_SYNCBUSY_ENABLE_Msk);
    print(serial, "  a raw store of DIV1024 into a running RTC's CTRLA leaves the "
          "prescaler ", Rtc::prescaler() == RtcPrescaler::div1 ? "at DIV1" : "CHANGED",
          crlf);
    bench.verdict("and the SILICON ignores a raw store to the prescaler of a "
                  "running RTC - the protection is the chip's, not only the driver's",
                  raw_synced && Rtc::prescaler() == RtcPrescaler::div1 && Rtc::enabled());

    // COUNTSYNC is the exception: write-synchronized, NOT enable-protected.
    bench.verdict("but COUNTSYNC moves under a RUNNING counter - it is the one "
                  "CTRLA bit 24.8.1 exempts from the protection",
                  Rtc::read_sync(false) && !Rtc::read_sync());
    bench.verdict("and back again", Rtc::read_sync(true) && Rtc::read_sync());

    // FREQCORR needs a prescaler (24.6.8.2), and the driver reads the
    // field rather than trusting the caller.
    bench.verdict("FREQCORR is refused at DIV1 - there is no prescaler count "
                  "to add or skip (24.6.8.2)",
                  !Rtc::set_frequency_correction(false, 10));
    (void)Rtc::enable(false);
    bench.verdict("with the prescaler at DIV2 it is accepted",
                  Rtc::configure(RtcConfig{.prescaler = RtcPrescaler::div2}) &&
                      Rtc::set_frequency_correction(true, 127));
    bench.verdict("and the sign and value read back",
                  Rtc::correction_negative() && Rtc::correction_value() == 127u);
    bench.verdict("FREQCORR is refused again once the prescaler goes OFF",
                  Rtc::configure(RtcConfig{.prescaler = RtcPrescaler::off}) &&
                      !Rtc::set_frequency_correction(false, 1));
    (void)Rtc::configure(RtcConfig{.prescaler = RtcPrescaler::div2});
    (void)Rtc::set_frequency_correction(false, 0);

    // The refusals that are decided in constant expressions, checked here
    // too so the suite names them where a reader will meet them.
    bench.verdict("MATCHCLR outside modes 0 and 2 is refused",
                  !Rtc::config_valid(
                      RtcConfig{.mode = RtcMode::count16, .match_clear = true}));
    bench.verdict("CLKREP outside mode 2 is refused",
                  !Rtc::config_valid(RtcConfig{.twelve_hour = true}));
    bench.verdict("a Reserved prescaler code is refused",
                  !Rtc::config_valid(
                      RtcConfig{.prescaler = static_cast<RtcPrescaler>(0xD)}));
    bench.verdict("a compare event past the mode's channel count is refused",
                  !rtc_event_config_valid(RtcConfig{},
                                          RtcEventConfig{.compare_out = 0x2}));
    bench.verdict("a periodic event with the prescaler OFF is refused - it "
                  "would be written and never honoured (24.6.8.1)",
                  !rtc_event_config_valid(
                      RtcConfig{.prescaler = RtcPrescaler::off},
                      RtcEventConfig{.periodic_out = 0x01}));
    bench.verdict("the Reserved alarm mask is refused",
                  !Rtc::set_alarm_mask(static_cast<RtcAlarmMask>(7)));
    bench.verdict("a second compare in mode 1's register file exists, a third "
                  "does not",
                  Rtc::set_comp16(1, 0) && !Rtc::set_comp16(2, 0));
    bench.verdict("an impossible date is refused before it reaches CLOCK",
                  !RtcClockValue{.day = 31, .month = 4}.valid());

    // THE ARITHMETIC RULE MODE 2 DEPENDS ON, and chapter 24 never states.
    print(serial, "  a 32768 Hz source cannot reach 1 Hz (max prescaler /1024); "
                  "a 1024 Hz one does at DIV1024", crlf);
    bench.verdict("and rtc_prescaler_for_hz says exactly that",
                  !rtc_prescaler_for_hz(32768, 1).has_value() &&
                      rtc_prescaler_for_hz(1024, 1) == RtcPrescaler::div1024);

    print(serial, "  EVSYS generators: CMP0/ALARM0=", Rtc::compare_generator(0),
          " CMP1=", Rtc::compare_generator(1), " OVF=", Rtc::overflow_generator,
          " PER0..7=", Rtc::periodic_generator(0), "..",
          Rtc::periodic_generator(7), crlf);
    print(serial, "  SYNCBUSY=", hex(Rtc::sync_flags()),
          " CTRLA=", hex(Rtc::ctrla()), crlf);
}

// =============================================================================
// b - the counter counts its source, and the proof is scale-free
// =============================================================================
//
// The strong claim of this letter is NOT a frequency. It is that the RTC
// counter advances once per source cycle, and that claim is made by
// dividing two measurements taken against the SAME reference: FREQM
// measures the oscillator against the ruler's generator, and the
// stopwatch counts the RTC on that same generator - the 24 MHz crystal,
// or OSC48M when the crystal did not start. Whatever the reference is
// really doing cancels.
void tb_counts_its_source() {
    struct Case {
        RtcClock sel;
        GclkSource gclk;
        uint32_t divisor;   ///< the 1 kHz outputs are the 32 kHz one over 32
        const char* name;
    };
    static const Case cases[] = {
        {RtcClock::ulp_32k, GclkSource::osculp32k, 1, "OSCULP32K 32k"},
        {RtcClock::ulp_1k, GclkSource::osculp32k, 32, "OSCULP32K 1k"},
        {RtcClock::osc_32k, GclkSource::osc32k, 1, "OSC32K 32k"},
        {RtcClock::osc_1k, GclkSource::osc32k, 32, "OSC32K 1k"},
    };

    // OSC32K needs its production trim before it means anything (21.5.9;
    // untrimmed it runs 44% fast).
    bench.verdict("OSC32K starts with its factory trim and both outputs on",
                  Osc32k::init(Osc32kConfig{.calib = Osc32k::factory_calib(),
                                            .enable_32k = true,
                                            .enable_1k = true}));

    for (const Case& c : cases) {
        bench.verdict("the generator takes the oscillator under test",
                      route_slow(c.gclk));
        uint32_t spread = 0;
        const auto measured = measure_slow_hz(&spread);
        bench.verdict("and FREQM measures it", measured.has_value());

        bench.verdict("the RTC comes up on that clock in mode 0 at DIV1",
                      rtc_up(c.sel, RtcConfig{.mode = RtcMode::count32,
                                              .prescaler = RtcPrescaler::div1}));
        const uint32_t rate = count_rate_mhz(stopwatch_hz);   // one second
        if (!measured) {
            continue;
        }
        // The comparison is made at the OSCILLATOR's rate, not the
        // counter's: multiplying the counted rate back up by the divisor
        // puts both numbers on the same scale before anything is
        // rounded.
        const uint32_t implied = rate * c.divisor;
        const uint32_t off = ppm_of(implied, *measured * 1000u);
        print(serial, "  ", c.name, ": oscillator ", *measured,
              " Hz (8 FREQM readings spread over ", spread,
              " ppm), RTC counter ", rate / 1000u, " Hz, implying a source of ",
              implied / 1000u, " Hz, off by ", off,
              " ppm; both against the crystal, so the numbers are absolute "
              "and the comparison is scale-free either way", crlf);

        // What the verdict tells apart is the divisor: a counter dividing
        // by anything other than what CTRLA says is a factor of two away
        // at least (+100 % or -50 %), so a quarter (250000 ppm) separates
        // every wrong divisor with margin. Below that the figure printed
        // above is the RC's own wander and nothing else - both windows
        // are edge-aligned, the count exact and the time resolved to
        // 167 ns, but FREQM averages the oscillator over eight
        // milliseconds and this window over a second, at different
        // instants - and no document bounds that wander (the spread
        // printed above has read past 2000 ppm), so it is printed, not
        // judged.
        bench.verdict("THE COUNTER COUNTS ITS SOURCE, tick for tick, on a "
                      "comparison from which the reference cancels (the divisor "
                      "within a quarter, the wander printed)",
                      off < 250'000u);
    }

    // Leave the generator on something that is certainly running, and the
    // RTC on the always-available root. 16.6.2.6: a generator cannot be
    // moved off a STOPPED source, so this order is not tidiness.
    bench.verdict("the generator goes back to OSCULP32K",
                  route_slow(GclkSource::osculp32k));
    bench.verdict("and the RTC to its reset default",
                  select_rtc_clock(RtcClock::ulp_32k));
}

// =============================================================================
// c - the prescaler, and the difference between OFF and DIV1
// =============================================================================
void tc_prescaler() {
    bench.verdict("the RTC comes up on OSCULP32K at DIV1",
                  rtc_up(RtcClock::ulp_32k,
                         RtcConfig{.mode = RtcMode::count32,
                                   .prescaler = RtcPrescaler::div1}));
    const uint32_t base = count_rate_mhz(stopwatch_hz / 2u);
    print(serial, "  DIV1 counts ", base / 1000u,
          " Hz - the implied source rate", crlf);
    bench.verdict("and it counts", base > 1'000'000u);

    static const RtcPrescaler codes[] = {RtcPrescaler::div2, RtcPrescaler::div32,
                                         RtcPrescaler::div1024};
    for (RtcPrescaler p : codes) {
        const uint16_t d = rtc_prescaler_divisor(p);
        bench.verdict("the prescaler is reconfigured with the RTC disabled",
                      Rtc::enable(false) &&
                          Rtc::configure(RtcConfig{.mode = RtcMode::count32,
                                                   .prescaler = p}) &&
                          Rtc::enable(true));
        // The slowest code gets a longer window: at /1024 the counter
        // runs at 32 Hz, so a half second holds sixteen counts and two
        // seconds sixty-four.
        const uint32_t window =
            d >= 1024u ? (stopwatch_hz * 2u) : (stopwatch_hz / 2u);
        const uint32_t rate = count_rate_mhz(window);
        const uint32_t implied = rate * d;
        print(serial, "  DIV", d, " counts ", rate / 1000u,
              " Hz, implying a source of ", implied / 1000u, " Hz, ",
              ppm_of(implied, base), " ppm from the DIV1 reading", crlf);
        bench.verdict("the divisor is exactly what CTRLA says",
                      ppm_of(implied, base) < 3'000u);
    }

    // THE ONE DIFFERENCE BETWEEN OFF AND DIV1 (24.8.1): both divide by
    // one, and only one of them keeps the periodic events alive. PER0
    // taps prescaler bit 2, so at 32 kHz it flags at 4 kHz - hundreds of
    // times inside the window below.
    bench.verdict("back to DIV1",
                  Rtc::enable(false) &&
                      Rtc::configure(RtcConfig{.mode = RtcMode::count32,
                                               .prescaler = RtcPrescaler::div1}) &&
                      Rtc::enable(true));
    Rtc::clear_flags();
    pause_ms(50u);
    const bool per_at_div1 = (Rtc::flags() & RtcFlag::periodic(0)) != 0u;
    bench.verdict("at DIV1 the periodic interval flag PER0 is raised",
                  per_at_div1);

    bench.verdict("the prescaler goes OFF",
                  Rtc::enable(false) &&
                      Rtc::configure(RtcConfig{.mode = RtcMode::count32,
                                               .prescaler = RtcPrescaler::off}) &&
                      Rtc::enable(true));
    const uint32_t off_rate = count_rate_mhz(stopwatch_hz / 2u);
    Rtc::clear_flags();
    pause_ms(50u);
    const bool per_at_off = (Rtc::flags() & RtcFlag::periodic(0)) != 0u;
    print(serial, "  OFF counts ", off_rate / 1000u, " Hz - the same rate as DIV1, and "
                  "PER0 is ", per_at_off ? "SET" : "silent", crlf);
    bench.verdict("OFF divides by one, exactly like DIV1",
                  ppm_of(off_rate, base) < 3'000u);
    bench.verdict("but OFF SILENCES the periodic intervals - 24.8.1's sentence, "
                  "and the reason both codes are named",
                  !per_at_off);
}

/// The median of a small sample, by insertion sort in place. The
/// frequency-correction measurement needs it rather than a mean: one
/// block in six lands on a stretch where the RC wandered, and a single
/// such block moves a mean of six by a hundred ppm while it moves the
/// median by nothing.
int32_t median_of(int32_t* v, uint8_t n) {
    for (uint8_t i = 1; i < n; ++i) {
        const int32_t key = v[i];
        uint8_t j = i;
        while (j > 0u && v[j - 1u] > key) {
            v[j] = v[j - 1u];
            --j;
        }
        v[j] = key;
    }
    return v[n / 2u];
}

/// One ABBA block of the frequency-correction measurement: the trim is
/// switched + - - + across four windows and the estimator
/// (t1 + t4)/2 - (t2 + t3)/2 cancels any drift linear across them.
/// The answer is the FULL SWING between SIGN positive and SIGN negative,
/// in parts per million.
int32_t abba_swing_ppm(uint32_t window_counts, uint8_t value) {
    (void)Rtc::set_frequency_correction(false, value);
    const uint32_t t1 = span_ticks(window_counts);
    (void)Rtc::set_frequency_correction(true, value);
    const uint32_t t2 = span_ticks(window_counts);
    const uint32_t t3 = span_ticks(window_counts);
    (void)Rtc::set_frequency_correction(false, value);
    const uint32_t t4 = span_ticks(window_counts);
    const int64_t plus = static_cast<int64_t>(t1) + static_cast<int64_t>(t4);
    const int64_t minus = static_cast<int64_t>(t2) + static_cast<int64_t>(t3);
    const int64_t mean = (plus + minus) / 4;
    if (t1 == 0u || t2 == 0u || t3 == 0u || t4 == 0u) {
        return 0;   // a window that never closed: no swing, and the sign verdict fails
    }
    return static_cast<int32_t>(((plus - minus) * 1'000'000LL) / (2 * mean));
}

// =============================================================================
// d - FREQCORR, the digital trim
// =============================================================================
//
// 24.6.8.2: the correction adds or skips one prescaler count every 4096
// source cycles, VALUE times over 240 such periods - VALUE / 983040,
// which is 1.017 ppm a step and 129 ppm at the end of the range.
//
// THE PROBLEM THIS LETTER HAD TO SOLVE, and it is worth stating because
// it is the reason for the shape below: THE WHOLE RANGE OF THE TRIM IS
// SMALLER THAN THE SHORT-TERM WANDER OF EVERY CLOCK THIS BOARD CAN GIVE
// THE RTC. Both 32 kHz roots here are internal RCs, and a repeated
// untrimmed measurement of either moves by a couple of hundred ppm from
// one second to the next - measured, and printed below. FREQCORR is a
// crystal's instrument; on an RC its full 129 ppm is inside the noise.
//
// So the measurement is built the way a lock-in is:
//   - the ruler is the 24 MHz CRYSTAL, not OSC48M, so at least one side
//     of the comparison is stable;
//   - the window is EDGE-ALIGNED at both ends, and is 32768 source
//     cycles - eight whole correction periods, so the adjustment is
//     applied a whole number of times;
//   - the trim is SWITCHED between +127 and -127 in an ABBA sequence
//     (+ - - +), whose estimator cancels any drift that is LINEAR
//     across the four windows exactly;
//   - four such blocks are averaged, and their spread is printed as the
//     error bar rather than hidden.
//
// What that CANNOT do is separate VALUE 64 from VALUE 96, and this
// letter says so instead of pretending: a monotonic sweep was tried,
// and its readings were the wander and not the trim.
void td_frequency_correction() {
    // Both windows below are 32768 SOURCE cycles - eight whole
    // correction periods - whatever the prescaler is, so the two
    // measurements differ in nothing but the prescaler.
    constexpr uint32_t source_cycles = 16384;

    (void)Osc32k::init(Osc32kConfig{.calib = Osc32k::factory_calib(),
                                    .enable_32k = true, .enable_1k = true});
    bench.verdict("the RTC comes up on OSC32K at DIV2 - the slowest prescaler "
                  "FREQCORR will work with, on the steadier of the two RCs",
                  rtc_up(RtcClock::osc_32k,
                         RtcConfig{.mode = RtcMode::count32,
                                   .prescaler = RtcPrescaler::div2}));
    bench.verdict("the correction is off to begin with",
                  Rtc::set_frequency_correction(false, 0) &&
                      Rtc::correction_value() == 0u);

    // The floor: two untrimmed windows back to back, so the reader sees
    // what the source alone does over the same second.
    const uint32_t idle_a = span_ticks(source_cycles / 2u);
    const uint32_t idle_b = span_ticks(source_cycles / 2u);
    const uint32_t idle_ppm = ppm_of(idle_a, idle_b);

    constexpr uint8_t blocks2 = 7;
    constexpr uint8_t blocks16 = 3;
    int32_t div2[blocks2] = {};
    int32_t lo2 = 0;
    int32_t hi2 = 0;
    for (uint8_t b = 0; b < blocks2; ++b) {
        div2[b] = abba_swing_ppm(source_cycles / 2u, 127);
        lo2 = (b == 0u || div2[b] < lo2) ? div2[b] : lo2;
        hi2 = (b == 0u || div2[b] > hi2) ? div2[b] : hi2;
    }
    (void)Rtc::set_frequency_correction(false, 0);
    const int32_t swing2 = median_of(div2, blocks2);

    // THE SAME MEASUREMENT AT DIV16. The intention was to settle what
    // one "count in the prescaler" is worth - the same reading at both
    // prescalers would mean one SOURCE cycle, an eightfold one would
    // mean one COUNTER tick. IT DID NOT SETTLE IT: the DIV16 answer
    // moves with the WINDOW LENGTH as well as with the prescaler (about
    // 500 ppm over a 32768-cycle window, under 100 ppm over a 16384-cycle
    // one), which no reading of the sentence explains and which points
    // at the adjustments being distributed unevenly inside the 240-period
    // correction cycle. So the number is PRINTED and not judged, and
    // docs/samc21/rtc.md carries it as an open question.
    bench.verdict("the prescaler is changed to DIV16 with the same window in "
                  "SOURCE cycles",
                  Rtc::enable(false) &&
                      Rtc::configure(RtcConfig{.mode = RtcMode::count32,
                                               .prescaler = RtcPrescaler::div16}) &&
                      Rtc::enable(true));
    int32_t div16[blocks16] = {};
    for (uint8_t b = 0; b < blocks16; ++b) {
        div16[b] = abba_swing_ppm(source_cycles / 16u, 127);
    }
    (void)Rtc::set_frequency_correction(false, 0);
    const int32_t swing16 = median_of(div16, blocks16);

    const uint32_t predicted = 2u * (rtc_correction_ppb(127) / 1000u);
    print(serial, "  the untrimmed source alone moves ", idle_ppm,
          " ppm between two back-to-back windows - the floor under all of this",
          crlf);
    print(serial, "  full swing at DIV2 ", swing2, " ppm (median of ", blocks2,
          " ABBA blocks spanning ", lo2, " to ", hi2, "), at DIV16 ", swing16,
          " ppm (median of ", blocks16, "); 24.6.8.2's formula predicts ",
          predicted, " ppm at every prescaler", crlf);

    // THE SIGN, judged on the DIV2 median alone. The DIV16 figure is a
    // median of three blocks of a much smaller effect and it changes
    // sign between sessions; it is printed and not judged, for the
    // reason given above.
    bench.verdict("the +127 windows are longer than the -127 ones - the sign "
                  "is 24.8.8's, under its double negative: a POSITIVE "
                  "correction slows the counter down",
                  swing2 > 0);
    // THE NOISE GATE, because this verdict can lose a run to RC
    // weather: the floor (the source's own movement between two idle
    // windows) is itself a single sample of the RC's wander, and on a
    // windy afternoon it can exceed the trim's whole swing - measured
    // once at 547 ppm against a 401 ppm swing, with the same firmware
    // passing minutes earlier. When the floor is calm the comparison is
    // real; when the floor alone rivals the swing, no single run can
    // separate trim from noise, so the comparison is SKIPPED and
    // says so - the tally stays stable whatever the weather.
    const bool floor_calm = idle_ppm < 300u;
    if (floor_calm) {
        bench.verdict("and it is well clear of the source's own movement over the "
                      "same window",
                      swing2 > static_cast<int32_t>(idle_ppm));
    } else {
        print(serial, "  the source alone moved ", idle_ppm,
              " ppm between idle windows this run", crlf);
        bench.skip("the trim against the floor: the source alone moved too far "
                   "between idle windows to separate trim from noise");
    }

    // THE MAGNITUDE, AND IT IS NOT THE CHAPTER'S. Five separate bench
    // sessions put the median full swing between 415 and 620 ppm where
    // 2 x VALUE / 983040 predicts 258 - consistently larger, by about
    // 1.6 to 2.4 times. PRINTED, not judged: a band those sessions
    // support is one board's figure, and the chapter's formula - which
    // the driver's rtc_correction_ppb() still states - is the only figure
    // on record; docs/samc21/rtc.md records the discrepancy.
    print(serial, "  the full swing is ",
          predicted != 0u ? (static_cast<uint32_t>(swing2 > 0 ? swing2 : 0) * 100u) / predicted
                          : 0u,
          " per cent of 24.6.8.2's prediction - NOT JUDGED: one board's figure", crlf);

    print(serial, "  DIV16 over DIV2 is ",
          swing2 > 0 ? (static_cast<uint32_t>(swing16) * 100u /
                        static_cast<uint32_t>(swing2))
                     : 0u,
          " per cent - NOT JUDGED: this ratio also moves with the window "
          "length, so it settles nothing about what one prescaler count is "
          "worth", crlf);

    // WHAT THIS LETTER DECLINES TO JUDGE, and why. A sweep over VALUE
    // 32, 64, 96, 127 was written first and thrown away: its readings
    // were the source's wander with the trim underneath, non-monotonic
    // from run to run, and asserting a shape on them would have made a
    // coin toss into a verdict. Separating one 1 ppm step from the next
    // needs a crystal on the RTC's own clock select, which this board
    // does not have.
    print(serial, "  the per-step linearity is NOT judged here: one step is "
                  "1.017 ppm and the source moves by hundreds between windows",
          crlf);

    // The register surface, which is exact whatever the physics.
    bench.verdict("FREQCORR round-trips through its sign and its field",
                  Rtc::set_frequency_correction(true, 0x55) &&
                      Rtc::correction_negative() &&
                      Rtc::correction_value() == 0x55u);
    bench.verdict("and a value past the seven-bit field is refused",
                  !Rtc::set_frequency_correction(false, 0x80));
    (void)Rtc::set_frequency_correction(false, 0);
}

// =============================================================================
// e - events and interrupts
// =============================================================================
void te_events() {
    Evsys::bus_clock(true);
    Evsys::reset();

    constexpr RtcConfig cfg{.mode = RtcMode::count32,
                            .prescaler = RtcPrescaler::div1};
    bench.verdict("the RTC comes up on OSCULP32K at DIV1",
                  Rtc::init() && select_rtc_clock(RtcClock::ulp_32k) &&
                      Rtc::init() && Rtc::configure(cfg));
    // Both event outputs armed at once; which one reaches the witness
    // is decided by the EVSYS channel's generator, one at a time.
    bench.verdict("EVCTRL takes the compare and the periodic outputs together",
                  Rtc::event_config(cfg, RtcEventConfig{.periodic_out = 0x08,
                                                        .compare_out = 0x01,
                                                        .overflow_out = true}));
    bench.verdict("the RTC enables", Rtc::enable(true));

    // ---- the compare event -------------------------------------------------
    bench.verdict("the witness arms: TC4 counts events and nothing else",
                  witness_arm());
    bench.verdict("TC4's event user listens to the RTC's COMP0 generator on "
                  "an asynchronous channel",
                  Evsys::connect(user_witness, ev_ch,
                                 EventChannelConfig{
                                     .generator = Rtc::compare_generator(0),
                                     .path = EventPath::asynchronous}));
    bench.verdict("nothing has been counted yet", witnessed() == 0u);
    Rtc::clear_flags();
    bench.verdict("a compare is armed a few counter ticks ahead",
                  Rtc::set_comp32(Rtc::count32() + 64u));
    pause_ms(50u);   // about 1600 ticks
    const uint16_t compares = witnessed();
    print(serial, "  one compare match: counted ", compares, crlf);
    bench.verdict("THE COMPARE EVENT WAS COUNTED, EXACTLY ONCE - no CPU in "
                  "the path",
                  compares == 1u);
    bench.verdict("with the compare flag raised as well",
                  (Rtc::flags() & RtcFlag::compare0) != 0u);

    // ---- the periodic event ------------------------------------------------
    //
    // PEREO3 taps prescaler bit 5, so it fires once every 64 source
    // cycles (24.6.8.1) - about 512 Hz on a 32 kHz source. Over a window
    // whose two ends are read at the SAME phase of that 64-tick period,
    // the number of events is exactly the elapsed count over 64, and
    // that holds whatever the RC's rate. The phase is not assumed: it is
    // found by watching the witness tick, and both ends are read half a
    // period away from it, where no event can fall between the RTC read
    // and the witness read.
    constexpr uint32_t per = 64;
    bench.verdict("the channel is pointed at the PERIODIC generator instead",
                  witness_arm() &&
                      Evsys::connect(user_witness, ev_ch,
                                     EventChannelConfig{
                                         .generator = Rtc::periodic_generator(3),
                                         .path = EventPath::asynchronous}));
    const auto phase = periodic_phase(per);
    bench.verdict("the periodic event arrives, and its phase in the 64-tick "
                  "period is found",
                  phase.has_value());
    const uint32_t quiet = ((phase ? *phase : 0u) + per / 2u) % per;
    const auto c0 = rtc_at_phase(quiet, per);
    const uint16_t n0 = witnessed();
    pause_ms(100u);   // about 51 periods
    const auto c1 = rtc_at_phase(quiet, per);
    const uint16_t n1 = witnessed();
    const uint32_t elapsed = (c0 && c1) ? *c1 - *c0 : 0u;
    const uint32_t expected = (elapsed + per / 2u) / per;
    const uint16_t periodic = static_cast<uint16_t>(n1 - n0);
    print(serial, "  periodic PER3: ", elapsed, " RTC ticks between two reads "
          "at phase ", quiet, " of 64, so ", expected, " periods; counted ",
          periodic, crlf);
    bench.verdict("THE PERIODIC EVENT IS COUNTED EXACTLY - one count per 64 "
                  "source cycles, none lost and none extra",
                  c0.has_value() && c1.has_value() && expected != 0u &&
                      periodic == expected);
    Evsys::disconnect(user_witness);
    Evsys::release_channel(ev_ch);
    Witness::release();

    // ---- the interrupt -----------------------------------------------------
    rtc_irq_seen = 0;
    rtc_irq_count = 0;
    Rtc::clear_flags();
    Rtc::arm(RtcFlag::compare0);
    Nvic::enable(Rtc::irq());
    bench.verdict("a compare is armed again, this time as an interrupt",
                  Rtc::set_comp32(Rtc::count32() + 64u));
    pause_ms(50u);
    Rtc::disarm();
    Nvic::disable(Rtc::irq());
    print(serial, "  the handler ran ", rtc_irq_count, " times, acknowledging ",
          hex(rtc_irq_seen), crlf);
    bench.verdict("the one interrupt vector carried the compare",
                  rtc_irq_count != 0u &&
                      (rtc_irq_seen & RtcFlag::compare0) != 0u);

    // ---- MATCHCLR, and the two flags it raises together --------------------
    //
    // 24.6.2.3: "when CTRLA.MATCHCLR is 1, INTFLAG.CMP0 and INTFLAG.OVF
    // will both be set simultaneously on a compare match with COMP0" -
    // which is a claim about a counter that never reaches its top.
    constexpr RtcConfig clr_cfg{.mode = RtcMode::count32,
                                .prescaler = RtcPrescaler::div1,
                                .match_clear = true};
    bench.verdict("the RTC is reconfigured with MATCHCLR",
                  Rtc::enable(false) && Rtc::configure(clr_cfg) &&
                      Rtc::match_clear());
    bench.verdict("COMP0 is set to a small value and the counter to zero",
                  Rtc::set_comp32(1024) && Rtc::set_count32(0) &&
                      Rtc::enable(true));
    Rtc::clear_flags();
    pause_ms(200u);   // several match periods
    const uint16_t f = Rtc::flags();
    const uint32_t held = Rtc::count32();
    print(serial, "  with MATCHCLR the counter sits at ", held,
          " (top would be 4294967295) and INTFLAG reads ", hex(f), crlf);
    bench.verdict("the counter is CLEARED on the match and never approaches "
                  "its own top",
                  held <= 1024u);
    bench.verdict("and the compare and OVERFLOW flags are raised together, "
                  "which is 24.6.2.3's note",
                  (f & RtcFlag::compare0) != 0u && (f & RtcFlag::overflow) != 0u);

    (void)Rtc::enable(false);
    (void)Rtc::configure(cfg);
    (void)Rtc::enable(true);
}

// =============================================================================
// f - what the read synchronization costs, and what it hides
// =============================================================================
void tf_read_sync() {
    bench.verdict("the RTC comes up on OSCULP32K at DIV1 with the read "
                  "synchronization ON",
                  rtc_up(RtcClock::ulp_32k,
                         RtcConfig{.mode = RtcMode::count32,
                                   .prescaler = RtcPrescaler::div1,
                                   .read_sync = true}));

    const uint32_t a0 = Rtc::count32();
    pause_ms(10u);   // about 328 ticks
    const uint32_t a1 = Rtc::count32();
    bench.verdict("with COUNTSYNC set the counter can be read and it advances",
                  a1 != a0);
    // The source's own rate, needed below to judge a COUNT reading
    // against the wall clock rather than against another COUNT reading.
    const uint32_t source_mhz = count_rate_mhz(stopwatch_hz / 4u);

    // WHAT A READ COSTS. If the synchronization were a per-read handshake
    // into a 32 kHz domain, one read would cost tens of microseconds; if
    // COUNT is continuously synchronized, it costs an APB access. The
    // measurement decides which.
    constexpr uint32_t reads = 2000;
    uint32_t t = ticks_now();
    for (uint32_t i = 0; i < reads; ++i) {
        (void)Rtc::count32();
    }
    const uint32_t sync_cost = ticks_now() - t;
    t = ticks_now();
    for (uint32_t i = 0; i < reads; ++i) {
        (void)Rtc::count32_raw();
    }
    const uint32_t raw_cost = ticks_now() - t;
    const uint32_t ns_sync =
        static_cast<uint32_t>((static_cast<uint64_t>(sync_cost) *
                               1'000'000'000ULL) / (stopwatch_hz * 1ULL) / reads);
    const uint32_t ns_raw =
        static_cast<uint32_t>((static_cast<uint64_t>(raw_cost) *
                               1'000'000'000ULL) / (stopwatch_hz * 1ULL) / reads);
    print(serial, "  one synchronized COUNT read costs ", ns_sync,
          " ns, a raw one ", ns_raw, " ns (one source period is 30500 ns)", crlf);
    bench.verdict("a synchronized read is NOT a per-read handshake into the "
                  "32 kHz domain - it costs far less than one source period",
                  ns_sync < 30'000u);

    // HOW STALE IS THE VALUE? INTFLAG is not in the synchronization list
    // at all, so the flag is the closest thing to the counter's own
    // instant that the APB side has. Set a compare, poll the flag, and
    // read COUNT at the moment it appears: the difference is how far the
    // readable value trails the flag, in counter ticks.
    int32_t lag_min = 127;
    int32_t lag_max = -127;
    bool every_flag = true;
    for (uint8_t i = 0; i < 8u; ++i) {
        const uint32_t target = Rtc::count32() + 32u;
        Rtc::clear_flags(RtcFlag::compare0);
        (void)Rtc::set_comp32(target);
        // 10 ms: ten times the 32 counts (about 1 ms) the match is ahead.
        if (!brio::wait_until<Ruler>(
                [] { return (Rtc::flags() & RtcFlag::compare0) != 0u; }, 10'000u)) {
            every_flag = false;
            break;
        }
        const int32_t lag =
            static_cast<int32_t>(Rtc::count32_raw()) - static_cast<int32_t>(target);
        if (lag < lag_min) {
            lag_min = lag;
        }
        if (lag > lag_max) {
            lag_max = lag;
        }
    }
    print(serial, "  at the instant INTFLAG.CMP0 appears, the readable COUNT is "
                  "the compare value plus ", lag_min, " to ", lag_max,
          " ticks; the flag is itself set one tick after the match, so the "
          "readable value trails the counter by that plus one", crlf);
    // THE ANSWER THE CHAPTER DOES NOT GIVE. What matters is not that
    // there is a lag - a value crossing two clock domains must have one -
    // but that it is the SAME every time, which is what makes it
    // correctable and what a jittery synchronizer would not give.
    bench.verdict("the compare flag rose on all eight repetitions", every_flag);
    bench.verdict("the lag is IDENTICAL on all eight repetitions - the "
                  "staleness of a synchronized read is a constant, not a "
                  "jitter",
                  every_flag && lag_min == lag_max);
    bench.verdict("and it is a handful of source ticks, not a period of the "
                  "bus clock or a hundred of them",
                  lag_min >= -10 && lag_max <= 2);

    // ERRATUM 1.16.2, WHICH IS NOT THIS SILICON (E/G/J revisions B..E;
    // the marks under F and H belong to the N-family row). Its symptom is
    // that the FIRST COUNT read after enabling COUNTSYNC is wrong, so
    // eight reads taken straight after the enable must form a sane
    // sequence: never going backwards and never jumping.
    const uint32_t before_off = Rtc::count32_raw();
    const uint32_t t_off = ticks_now();
    bench.verdict("the read synchronization is switched off and on again",
                  Rtc::read_sync(false) && Rtc::read_sync(true));
    const uint32_t first = Rtc::count32_raw();
    const uint32_t t_on = ticks_now();

    // ERRATUM 1.16.2's symptom is that this FIRST value is wrong. The
    // item is marked for E/G/J revisions B..E; the marks under F and H
    // belong to the N-FAMILY ROW, which this chip is not. The test is
    // not "does it look plausible" but "does it match the wall clock":
    // the toggle takes real time, and the counter must have advanced by
    // exactly that much.
    const uint32_t expected = static_cast<uint32_t>(
        (static_cast<uint64_t>(t_on - t_off) * source_mhz) /
        (static_cast<uint64_t>(stopwatch_hz) * 1000ULL));
    const uint32_t advanced = first - before_off;
    print(serial, "  toggling COUNTSYNC off and on took ",
          (t_on - t_off) / (stopwatch_hz / 1000u),
          " ms, in which COUNT advanced ", advanced,
          " ticks against ", expected, " the source rate accounts for", crlf);
    bench.verdict("and the FIRST value after enabling COUNTSYNC is the counter "
                  "the wall clock says it should be - erratum 1.16.2 is a "
                  "B..E item and this die does not show it",
                  abs_diff(advanced, expected) <= 8u);

    // WHAT THE BIT ACTUALLY GATES. 24.8.1 says disabling the
    // synchronization "will prevent reading valid values from the COUNT
    // register", without saying what one sees instead. This is the
    // measurement that answers it.
    bench.verdict("COUNTSYNC goes off under the running counter",
                  Rtc::read_sync(false) && !Rtc::read_sync());
    const uint32_t frozen0 = Rtc::count32_raw();
    pause_ms(50u);   // about 1600 source ticks
    const uint32_t frozen1 = Rtc::count32_raw();
    print(serial, "  with COUNTSYNC clear, COUNT read ", frozen0, " and then ",
          frozen1, " fifty milliseconds later", crlf);
    bench.verdict("with the synchronization off the readable COUNT does not "
                  "follow the counter - 24.8.1's warning, made concrete",
                  abs_diff(frozen1, frozen0) < 100u);
    bench.verdict("and the counter itself never stopped: the value moves again "
                  "the moment the synchronization comes back",
                  Rtc::read_sync(true) && Rtc::count32() != frozen1);
}

// =============================================================================
// g - mode 1: PER is the top, and there are two compares
// =============================================================================
void tg_mode1() {
    constexpr uint16_t per = 999;

    // The source rate is MEASURED first, in mode 0, so the period test
    // below compares two numbers from the same oscillator on the same
    // ruler rather than trusting a nominal 32768 that this RC misses by
    // more than a per cent.
    bench.verdict("the RTC comes up on OSCULP32K in mode 0 to weigh its "
                  "source",
                  rtc_up(RtcClock::ulp_32k,
                         RtcConfig{.mode = RtcMode::count32,
                                   .prescaler = RtcPrescaler::div1}));
    const uint32_t source_mhz = count_rate_mhz(stopwatch_hz / 2u);

    bench.verdict("and then comes up in mode 1",
                  Rtc::enable(false) &&
                      Rtc::configure(RtcConfig{.mode = RtcMode::count16,
                                               .prescaler = RtcPrescaler::div1}) &&
                      Rtc::enable(true));
    bench.verdict("the mode reads back", Rtc::mode() == RtcMode::count16);
    bench.verdict("PER takes the period", Rtc::set_period16(per) &&
                                              Rtc::period16() == per);
    // AND THE COUNTER HAS TO START BELOW IT. A mode change does not
    // clear COUNT, so the value mode 0 left behind is still there - and
    // a 16-bit counter that starts ABOVE PER never meets it, running to
    // 0xFFFF instead.
    //
    // The write is also where the READ path shows its own delay: the
    // synchronized shadow keeps returning the OLD value for a while
    // after COUNT is written, so the wait below is measured rather than
    // assumed.
    const uint32_t t_write = ticks_now();
    const bool wrote = Rtc::set_count16(0);
    uint32_t catch_up = 0;
    while (Rtc::count16_raw() > per && catch_up < (stopwatch_hz / 10u)) {
        catch_up = ticks_now() - t_write;
    }
    print(serial, "  after COUNT was written the synchronized read still "
                  "showed the old value for ",
          (catch_up * 1000000ULL) / stopwatch_hz, " us", crlf);
    bench.verdict("and the counter is put back below PER - a mode change does "
                  "not clear COUNT, and a counter starting above PER never "
                  "meets it",
                  wrote && Rtc::count16_raw() <= per);
    bench.verdict("and both compares take their values",
                  Rtc::set_comp16(0, 200) && Rtc::set_comp16(1, 600) &&
                      Rtc::comp16(0) == 200u && Rtc::comp16(1) == 600u);
    bench.verdict("a third compare does not exist", !Rtc::set_comp16(2, 1));

    Rtc::clear_flags();
    // THE PERIOD, TIMED EDGE TO EDGE. 24.6.2.4: the counter increments
    // "until it reaches the PER value, and then wraps" - a period of
    // PER + 1 ticks, which a count of overflows in a window cannot tell
    // from PER: about 33 a second, a quantization of 3 %. So the first
    // overflow edge starts the stopwatch and the 32nd after it stops it:
    // the period is that span over 32, on the crystal, and in source
    // ticks through the source rate measured above on the same ruler.
    //
    // The bound, derived: PER and PER + 2 are each a whole tick (1000
    // milli-ticks) from PER + 1, so the verdict takes half a tick. Inside
    // that: the source's wander between its rate measurement and this
    // window, under 300 ppm (the floor letter d gates on) - 0.3 tick of
    // 1000; the stopwatch's tick (about 333 ns on the crystal) and the
    // poll turn that sees each edge (a flag read, a COUNT read and a
    // stopwatch read, a few microseconds) at both ends of a span near a
    // second - under 0.01 tick. The flag's own latency after the wrap is
    // the same at both edges and cancels.
    constexpr uint16_t periods = 32;
    uint16_t edges = 0;
    uint16_t seen_top = 0;
    uint32_t t_first = 0;
    uint32_t t_last = 0;
    const uint32_t t0 = ticks_now();
    // Bounded at two seconds: 33 periods at 32.8 kHz take about one.
    while (edges <= periods && (ticks_now() - t0) < 2u * stopwatch_hz) {
        if ((Rtc::flags() & RtcFlag::overflow) != 0u) {
            const uint32_t t = ticks_now();
            Rtc::clear_flags(RtcFlag::overflow);
            if (edges == 0u) {
                t_first = t;
            }
            t_last = t;
            ++edges;
        }
        const uint16_t c = Rtc::count16_raw();
        if (c > seen_top) {
            seen_top = c;
        }
    }
    const uint16_t flags_seen = Rtc::flags();
    const bool timed = edges > periods;
    // source ticks per period, in thousandths: f_source (mHz) x span /
    // (periods x stopwatch rate); the ruler cancels between the two.
    const uint32_t mticks_per_period =
        !timed ? 0u
               : static_cast<uint32_t>(
                     (static_cast<uint64_t>(source_mhz) * (t_last - t_first)) /
                     (static_cast<uint64_t>(periods) * stopwatch_hz));
    print(serial, "  the source measures ", source_mhz / 1000u, " Hz; ", periods,
          " periods timed edge to edge give ", mticks_per_period / 1000u, ".",
          mticks_per_period % 1000u, " source ticks a period against PER + 1 = ",
          per + 1u, "; the counter never seen above ", seen_top, crlf);

    bench.verdict("the counter never exceeds PER - the 16-bit mode's top is "
                  "the register and not the width",
                  seen_top <= per);
    bench.verdict("and the period is PER + 1 source ticks, not PER - timed edge to "
                  "edge, to within half a tick",
                  timed && abs_diff(mticks_per_period, (per + 1u) * 1000u) < 500u);
    bench.verdict("both compare flags were raised inside the window",
                  (flags_seen & RtcFlag::compare0) != 0u &&
                      (flags_seen & RtcFlag::compare1) != 0u);

    // COUNT in this mode is SIXTEEN bits wide, and erratum 1.16.3 makes
    // the width of the ACCESS load-bearing: the driver has no verb that
    // writes it in pieces, and this is the round trip.
    // The value is a live counter, so the round trip is judged as a
    // WINDOW: the written value must appear and the counter must go on
    // from there, which is what a partial write would not give.
    constexpr uint16_t written = 500;
    const bool wrote2 = Rtc::set_count16(written);
    uint16_t back = Rtc::count16_raw();
    // 5 ms: over twenty times the read's 190 us catch-up after a COUNT
    // write, and short of the 6 ms the counter takes to run from 500
    // past 700. A time-out leaves `back` out of the window.
    (void)brio::wait_until<Ruler>(
        [&back] {
            back = Rtc::count16_raw();
            return back >= written && back <= written + 200u;
        },
        5'000u);
    print(serial, "  COUNT written as 500 came back as ", back, crlf);
    bench.verdict("COUNT round-trips through a full-width write - the only "
                  "kind erratum 1.16.3 leaves standing",
                  wrote2 && back >= written && back <= written + 200u);

    // BOTH COMPARE EVENT OUTPUTS, and this one is a driver trap made
    // visible: the device header's CMPEO group mask is ONE bit in the
    // mode 0 view and TWO in the mode 1 view, at the same position, so a
    // driver writing the shared control surface through the mode 0 macro
    // drops CMPEO1 without a word. It did, until this verdict.
    constexpr RtcConfig cfg1{.mode = RtcMode::count16,
                             .prescaler = RtcPrescaler::div1};
    bench.verdict("mode 1's TWO compare event outputs both land in EVCTRL",
                  Rtc::enable(false) &&
                      Rtc::event_config(cfg1,
                                        RtcEventConfig{.compare_out = 0x3}) &&
                      (Rtc::evctrl() & 0x300u) == 0x300u);
    (void)Rtc::enable(true);
}

// =============================================================================
// h - mode 2: the calendar
// =============================================================================
//
// THE PRESCALER CANNOT REACH 1 Hz FROM 32768 Hz, so the calendar runs on
// one of the 1.024 kHz outputs at DIV1024. That is the constraint
// chapter 24 leaves the reader to discover, and it is why this letter
// selects ULP1K where every other letter selects ULP32K.
void th_calendar() {
    constexpr RtcConfig cfg{.mode = RtcMode::clock,
                            .prescaler = RtcPrescaler::div1024};
    bench.verdict("a 1024 Hz source at DIV1024 is the only way to 1 Hz",
                  rtc_prescaler_for_hz(1024, 1) == RtcPrescaler::div1024 &&
                      !rtc_prescaler_for_hz(32768, 1).has_value());
    bench.verdict("the RTC comes up on ULP1K in mode 2",
                  rtc_up(RtcClock::ulp_1k, cfg));
    bench.verdict("the mode reads back and the hours are 24-hour",
                  Rtc::mode() == RtcMode::clock && !Rtc::twelve_hour());

    // A helper as a lambda so it can see `bench`: write a time, then wait
    // for the seconds field to change - deterministic, and about one
    // second rather than the several a fixed delay would need.
    const auto roll = [](const RtcClockValue& from) -> RtcClockValue {
        (void)Rtc::set_clock(from);
        const uint8_t s = from.second;
        RtcClockValue v = Rtc::clock_value();
        // 3 s: three periods of the 1 Hz clock. A time-out returns the
        // unrolled value, which the caller's verdict then fails.
        (void)brio::wait_until<Ruler>(
            [&v, s] {
                v = Rtc::clock_value();
                return v.second != s;
            },
            3'000'000u);
        return v;
    };

    // ---- second, minute, hour, day, month and YEAR, all in one tick ----
    const RtcClockValue newyear =
        roll(RtcClockValue{.second = 59, .minute = 59, .hour = 23,
                           .day = 31, .month = 12, .year = 0});
    print(serial, "  31/12 of year+0 at 23:59:59 became ");
    print_clock(newyear);
    print(serial, crlf);
    bench.verdict("one second carries the seconds, minutes, hours, the day, "
                  "the month AND the year at once",
                  newyear.second == 0u && newyear.minute == 0u &&
                      newyear.hour == 0u && newyear.day == 1u &&
                      newyear.month == 1u && newyear.year == 1u);

    // ---- the leap-year rule, both ways ----
    const RtcClockValue leap =
        roll(RtcClockValue{.second = 59, .minute = 59, .hour = 23,
                           .day = 28, .month = 2, .year = 0});
    print(serial, "  28/2 of year+0 (a leap year by YEAR[1:0]==0) became ");
    print_clock(leap);
    print(serial, crlf);
    bench.verdict("a leap year gets its 29 February", leap.day == 29u &&
                                                          leap.month == 2u);

    const RtcClockValue common =
        roll(RtcClockValue{.second = 59, .minute = 59, .hour = 23,
                           .day = 28, .month = 2, .year = 1});
    print(serial, "  28/2 of year+1 became ");
    print_clock(common);
    print(serial, crlf);
    bench.verdict("and a common year goes straight to 1 March",
                  common.day == 1u && common.month == 3u);
    bench.verdict("which is the chapter's own rule and not the Gregorian one",
                  rtc_is_leap(0) && !rtc_is_leap(1) &&
                      rtc_days_in_month(2, 0) == 29u &&
                      rtc_days_in_month(2, 1) == 28u);

    // ---- the top of the range, the overflow, and the alarm ----
    //
    // 24.6.2.5: the counter runs to 23:59:59 on 31 December of year 63
    // and then wraps to 00:00:00 on 1 January of year 0, setting OVF. The
    // alarm is armed on exactly that wrapped value with every field
    // masked in, so one tick proves both.
    bench.verdict("the alarm is armed on the wrapped date, every field masked "
                  "in",
                  Rtc::set_alarm(RtcClockValue{.second = 0, .minute = 0,
                                               .hour = 0, .day = 1, .month = 1,
                                               .year = 0}) &&
                      Rtc::set_alarm_mask(RtcAlarmMask::year_and_below));
    bench.verdict("and the mask reads back",
                  Rtc::alarm_mask() == RtcAlarmMask::year_and_below);
    Rtc::clear_flags();
    const RtcClockValue wrapped =
        roll(RtcClockValue{.second = 59, .minute = 59, .hour = 23,
                           .day = 31, .month = 12, .year = 63});
    const uint16_t f = Rtc::flags();
    print(serial, "  31/12 of year+63 at 23:59:59 became ");
    print_clock(wrapped);
    print(serial, ", INTFLAG ", hex(f), crlf);
    bench.verdict("the calendar wraps to 1 January of year 0",
                  wrapped.second == 0u && wrapped.day == 1u &&
                      wrapped.month == 1u && wrapped.year == 0u);
    bench.verdict("raising the overflow flag on the way",
                  (f & RtcFlag::overflow) != 0u);

    // THE ALARM IS A WHOLE SECOND LATE, and 24.6.2.5 says so in a
    // sentence easy to read past: the flag "is set on the next 0-to-1
    // transition of CLK_RTC_CNT... for a 1 Hz clock counter, it means
    // the Alarm 0 Interrupt flag is set with a delay of 1s after the
    // occurrence of alarm match". So the flags read at the instant of
    // the match do NOT carry it yet, and a letter that read them there
    // would report a working alarm as broken.
    const uint32_t t_alarm = ticks_now();
    uint32_t alarm_wait = 0;
    while ((Rtc::flags() & RtcFlag::alarm0) == 0u &&
           alarm_wait < (stopwatch_hz * 3u)) {
        alarm_wait = ticks_now() - t_alarm;
    }
    const bool alarm_fired = (Rtc::flags() & RtcFlag::alarm0) != 0u;
    print(serial, "  the alarm flag appeared ", alarm_wait / (stopwatch_hz / 1000u),
          " ms after the match, where the overflow was already there", crlf);
    bench.verdict("AND THE MASKED ALARM MATCHED that exact date - a whole "
                  "counter period after the match, exactly as 24.6.2.5 warns",
                  alarm_fired && alarm_wait > (stopwatch_hz / 2u));

    // An alarm that is masked OFF must not fire, which is what makes
    // MASK.SEL a disarm rather than a decoration. The wait is the same
    // one the positive case needed, so the two are comparable.
    bench.verdict("the alarm is masked off", Rtc::set_alarm_mask(RtcAlarmMask::off));
    Rtc::clear_flags();
    (void)roll(RtcClockValue{.second = 59, .minute = 59, .hour = 23,
                             .day = 31, .month = 12, .year = 63});
    pause_ms(2000u);
    bench.verdict("and now the same match does NOT raise it, two whole seconds "
                  "later",
                  (Rtc::flags() & RtcFlag::alarm0) == 0u);
    bench.verdict("while the overflow still does",
                  (Rtc::flags() & RtcFlag::overflow) != 0u);

    // ---- the 12-hour representation, at the register level ----
    //
    // No waiting needed: what CLKREP changes is what HOUR MEANS, and the
    // same bits read two ways is the whole fact.
    constexpr RtcConfig ampm{.mode = RtcMode::clock,
                             .prescaler = RtcPrescaler::div1024,
                             .twelve_hour = true};
    bench.verdict("CLKREP is enable-protected like the rest of CTRLA",
                  Rtc::enable(false) && Rtc::configure(ampm) &&
                      Rtc::twelve_hour() && Rtc::enable(true));
    const RtcClockValue pm{.second = 30, .minute = 15, .hour = 11,
                           .day = 4, .month = 7, .year = 2, .pm = true};
    bench.verdict("a PM time is written and read back as one",
                  Rtc::set_clock(pm) && Rtc::clock_value().pm &&
                      Rtc::clock_value().hour == 11u);
    print(serial, "  the same CLOCK word read as 24-hour would be hour ",
          RtcClockValue::from_register(Rtc::clock_register()).hour,
          " - HOUR[4] is part of the number there and the AM/PM flag here",
          crlf);
    bench.verdict("hour 0 is nonsense in the 12-hour representation and hour 24 "
                  "in the other",
                  !RtcClockValue{.hour = 0, .day = 1, .month = 1}.valid(true) &&
                      !RtcClockValue{.hour = 24, .day = 1, .month = 1}.valid());

    // Leave the RTC on the always-available root, back in 24-hour mode.
    (void)Rtc::enable(false);
    (void)Rtc::configure(cfg);
    (void)select_rtc_clock(RtcClock::ulp_32k);
}

// =============================================================================
// i - the overflow event, the alarm's whole mask ladder, the 12-hour
//     rollover, and release()
// =============================================================================

/// Mode 2 at 1 Hz: write `from` and wait (bounded, 3 s) for the seconds
/// to change - the clock is then one second on.
RtcClockValue roll_from(const RtcClockValue& from) {
    (void)Rtc::set_clock(from);
    RtcClockValue v = Rtc::clock_value();
    // A time-out returns the unrolled value, which the caller's verdict
    // then fails.
    (void)brio::wait_until<Ruler>(
        [&v, &from] {
            v = Rtc::clock_value();
            return v.second != from.second;
        },
        3'000'000u);
    return v;
}

/// Did ALARM0 rise within `ms` (24.6.2.5: a whole 1 Hz period after the
/// match it flags)?
bool alarm_within(uint32_t ms) {
    return brio::wait_until<Ruler>([] { return (Rtc::flags() & RtcFlag::alarm0) != 0u; },
                                   ms * 1000u);
}

void ti_more() {
    // ---- the OVERFLOW event through EVSYS --------------------------------
    //
    // Count32 at DIV1 on OSCULP32K, the counter set 64 ticks short of its
    // top: the wrap comes 2 ms later, and the witness counts the event.
    Evsys::bus_clock(true);
    Evsys::reset();
    constexpr RtcConfig cfg{.mode = RtcMode::count32,
                            .prescaler = RtcPrescaler::div1};
    bench.verdict("the RTC comes up on OSCULP32K at DIV1, OVFEO set",
                  Rtc::init() && select_rtc_clock(RtcClock::ulp_32k) &&
                      Rtc::init() && Rtc::configure(cfg) &&
                      Rtc::event_config(cfg, RtcEventConfig{.overflow_out = true}) &&
                      Rtc::enable(true));
    bench.verdict("TC4 counts the RTC's OVERFLOW generator",
                  witness_arm() &&
                      Evsys::connect(user_witness, ev_ch,
                                     EventChannelConfig{
                                         .generator = Rtc::overflow_generator,
                                         .path = EventPath::asynchronous}));
    pause_ms(20u);
    const uint16_t before = witnessed();
    bench.verdict("the counter is set 64 ticks short of its top",
                  Rtc::set_count32(0xFFFFFFFFUL - 63u));
    pause_ms(50u);   // 1600 ticks, one wrap
    const uint16_t after = witnessed();
    print(serial, "  overflow events counted: ", before, " before the wrap, ", after,
          " after it; the counter now ", Rtc::count32(), crlf);
    bench.verdict("nothing before the wrap, EXACTLY ONE overflow event after it",
                  before == 0u && after == 1u);
    Evsys::disconnect(user_witness);
    Evsys::release_channel(ev_ch);
    Witness::release();

    // ---- the alarm's mask, rung by rung ----------------------------------
    //
    // The clock rolls 23:59:59 on 30/11 of year+5 into 00:00:00 on 1/12.
    // Rung L's alarm matches the rolled value in every field up to L and
    // differs in the field just above it: at rung L it FIRES (that field
    // is masked out), at rung L+1 it does NOT (now it is compared). Each
    // judged a whole second after the match, as 24.6.2.5 says - 2 s of
    // wait. The two ends of the ladder (year_and_below and off) are
    // letter h's.
    constexpr RtcConfig cal{.mode = RtcMode::clock, .prescaler = RtcPrescaler::div1024};
    bench.verdict("mode 2 at 1 Hz on ULP1K", rtc_up(RtcClock::ulp_1k, cal));
    constexpr RtcClockValue before_roll{.second = 59, .minute = 59, .hour = 23,
                                        .day = 30, .month = 11, .year = 5};
    struct Rung {
        RtcAlarmMask mask;
        RtcAlarmMask next;
        RtcClockValue alarm;
        const char* name;
    };
    const Rung rungs[] = {
        {RtcAlarmMask::second, RtcAlarmMask::minute_second,
         {.second = 0, .minute = 33, .hour = 7, .day = 9, .month = 3, .year = 9}, "SS"},
        {RtcAlarmMask::minute_second, RtcAlarmMask::hour_minute_second,
         {.second = 0, .minute = 0, .hour = 7, .day = 9, .month = 3, .year = 9}, "MMSS"},
        {RtcAlarmMask::hour_minute_second, RtcAlarmMask::day_and_below,
         {.second = 0, .minute = 0, .hour = 0, .day = 9, .month = 3, .year = 9}, "HHMMSS"},
        {RtcAlarmMask::day_and_below, RtcAlarmMask::month_and_below,
         {.second = 0, .minute = 0, .hour = 0, .day = 1, .month = 3, .year = 9}, "DDHHMMSS"},
        {RtcAlarmMask::month_and_below, RtcAlarmMask::year_and_below,
         {.second = 0, .minute = 0, .hour = 0, .day = 1, .month = 12, .year = 9},
         "MMDDHHMMSS"},
    };
    bool all_fire = true, none_beyond = true;
    for (const Rung& r : rungs) {
        bool fired = false, beyond = true;
        if (Rtc::set_alarm(r.alarm) && Rtc::set_alarm_mask(r.mask)) {
            Rtc::clear_flags();
            (void)roll_from(before_roll);
            fired = alarm_within(2000);
        }
        if (Rtc::set_alarm_mask(r.next)) {
            Rtc::clear_flags();
            (void)roll_from(before_roll);
            beyond = alarm_within(2000);
        }
        print(serial, "  mask ", r.name, ": the alarm ", fired ? "fired" : "did NOT fire",
              "; one rung up, with the next field wrong, it ", beyond ? "FIRED" : "did not",
              crlf);
        all_fire = all_fire && fired;
        none_beyond = none_beyond && !beyond;
    }
    bench.verdict("every rung from SS to MMDDHHMMSS matches exactly the fields it names",
                  all_fire);
    bench.verdict("and compares the next field once one rung up", none_beyond);
    (void)Rtc::set_alarm_mask(RtcAlarmMask::off);

    // ---- the 12-hour clock across its two noons -------------------------
    constexpr RtcConfig ampm{.mode = RtcMode::clock, .prescaler = RtcPrescaler::div1024,
                             .twelve_hour = true};
    bench.verdict("CLKREP set for the 12-hour clock",
                  Rtc::enable(false) && Rtc::configure(ampm) && Rtc::enable(true));
    const RtcClockValue midnight = roll_from(RtcClockValue{
        .second = 59, .minute = 59, .hour = 11, .day = 4, .month = 7, .year = 2, .pm = true});
    const RtcClockValue noon = roll_from(RtcClockValue{
        .second = 59, .minute = 59, .hour = 11, .day = 4, .month = 7, .year = 2, .pm = false});
    print(serial, "  11:59:59 PM of 4/7 became ");
    print_clock(midnight);
    print(serial, " on day ", midnight.day, "; 11:59:59 AM became ");
    print_clock(noon);
    print(serial, crlf);
    bench.verdict("11:59:59 PM rolls to 12:00:00 AM of the NEXT day",
                  midnight.hour == 12u && !midnight.pm && midnight.minute == 0u &&
                      midnight.second == 0u && midnight.day == 5u);
    bench.verdict("11:59:59 AM rolls to 12:00:00 PM of the same day",
                  noon.hour == 12u && noon.pm && noon.minute == 0u && noon.day == 4u);

    // ---- release() --------------------------------------------------------
    //
    // It resets the block and takes its bus clock away. Nothing of the
    // RTC is touched while it is gone; init() is what brings it back, and
    // the block comes back in its reset state (CTRLA zero, the counter
    // stopped and not counting) and configurable again.
    Rtc::release();
    bench.verdict("release(): the block is reset and its APB clock is off",
                  (MCLK_REGS->MCLK_APBAMASK & MCLK_APBAMASK_RTC_Msk) == 0u);
    bench.verdict("init() brings it back in its reset state",
                  Rtc::init() && !Rtc::enabled() && Rtc::mode() == RtcMode::count32);
    bench.verdict("and it configures and runs again",
                  select_rtc_clock(RtcClock::ulp_32k) && Rtc::init() &&
                      Rtc::configure(cfg) && Rtc::enable(true) &&
                      count_rate_mhz(stopwatch_hz / 20u) > 30'000'000u);

    (void)Rtc::enable(false);
    (void)Rtc::configure(cal);
    (void)select_rtc_clock(RtcClock::ulp_32k);
}

// =============================================================================
// r - the count across a user reset: Reset::warm() as a decision
//     (outside z: it reboots the board)
// =============================================================================
//
// Table 18-1: a user reset - external, watchdog, system - leaves the RTC
// and OSC32KCTRL alone, and samc21/reset.hpp's Reset::warm() is the
// question a program asks before trusting a running RTC. The leg: the RTC
// in mode 0 on OSCULP32K's 32 kHz select, COUNT moved up to 2^30 so that a
// counter the reset cleared would read far below it, the count banked in
// .noinit once the synchronized read has caught up with the write, a
// system reset through SYSRESETREQ. The resumed half: the cause a
// system request, warm() true and power_supply_reset() false, the RTC still
// enabled in mode 0, and COUNT past the banked value by less than ten
// seconds of 32768 Hz - the reset, the boot and one console line take tens
// of milliseconds, and OSCULP32K stays within its 25 C range (table 45-56),
// so the bound refuses only a counter that stopped, restarted or ran
// elsewhere.
//
// Run it with `brio run <board> r --expect="->"`.

/// The banked leg; its magic is checked before any field is trusted.
volatile RtcTokenStore& rtc_token() { return rtc_token_store; }
inline constexpr uint32_t rtc_token_magic = 0x52544321u;   // "RTC!"
constexpr uint32_t rtc_moved_to = 1u << 30;
constexpr uint32_t rtc_ten_seconds = 10u * 32768u;

void tr_warm() {
    const bool up = rtc_up(RtcClock::ulp_32k,
                           RtcConfig{.mode = RtcMode::count32, .prescaler = RtcPrescaler::div1}) &&
                    Rtc::set_count32(rtc_moved_to);
    // THE READ AFTER A WRITE SHOWS THE PAST: the synchronized COUNT keeps the
    // old value for about six source periods, some 190 us, after a write
    // (docs/samc21/rtc.md, mode 0's findings) - a read taken at once banked
    // the count from before the move. So the bank waits for the read to
    // reach the moved value: 10 ms, fifty times the lag measured.
    const bool caught_up =
        up && brio::wait_until<Ruler>([] { return Rtc::count32() - rtc_moved_to < 0x8000'0000u; }, 10'000u);
    bench.verdict("the RTC runs in mode 0 on OSCULP32K, COUNT moved to 2^30 and read back past it",
                  up && caught_up);
    if (!up || !caught_up) {
        return;
    }
    rtc_token().count = Rtc::count32();
    rtc_token().pass = bench.passed();
    rtc_token().fail = bench.failed();
    rtc_token().magic = rtc_token_magic;
    print(serial, "  COUNT ", rtc_token().count, " banked; a system reset ...", crlf);
    bench.deliberate_leg("a system reset, the RTC left running");
    (void)brio::console_drain<Ruler, Serial>();   // a wedged console loses the line; the leg runs regardless
    Reset::software();
}

void tr_resume() {
    bench.resume_letter('r', rtc_token().pass, rtc_token().fail);
    print(serial, crlf, "r (continued after the system reset)", crlf);
    const uint32_t banked = rtc_token().count;
    rtc_token().magic = 0;
    // The bus clock only (MCLK is reset by a user reset, 18-1): no init(),
    // whose software reset would end what is being looked at.
    Rtc::bus_clock(true);
    const bool enabled = Rtc::enabled();
    const bool mode0 = Rtc::mode() == RtcMode::count32;
    const uint32_t now = Rtc::count32();
    print(serial, "  cause ", static_cast<uint32_t>(Reset::cause()), ", warm() ", Reset::warm() ? 1u : 0u,
          ", the RTC ", enabled ? "enabled" : "DISABLED", mode0 ? " in mode 0" : " NOT IN MODE 0", ", COUNT ",
          now, ", ", now - banked, " past the banked ", banked, crlf);
    bench.verdict("the board came back from a system reset request",
                  Reset::cause() == ResetCause::system_request);
    bench.verdict("Reset::warm() says so: a user reset, not a power-supply one",
                  Reset::warm() && !Reset::power_supply_reset());
    bench.verdict("THE RTC SURVIVED IT (table 18-1): still enabled, still in mode 0", enabled && mode0);
    bench.verdict("and its COUNT ran on from the banked value: past it, by less than ten seconds",
                  enabled && now > banked && now - banked < rtc_ten_seconds);
    Rtc::release();
    bench.end_letter();
}

void banner() {
    print(serial, crlf, "test_samc_rtc - SAMC21J18A RTC (ch. 24), stopwatch "
          "TC0+TC1 at ", stopwatch_hz, " Hz off ",
          on_crystal ? "the 24 MHz CRYSTAL" : "OSC48M (crystal did not start)",
          ", clk=", SysClock::hz, " Hz", crlf);
    bench.menu();
}

} // namespace

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void SERCOM5_Handler() { (void)Serial::isr(); }

/// The RTC's single vector. The driver's ISR body masks INTFLAG with
/// INTENSET and acknowledges what it found; the witness here is only
/// that it ran and what it acknowledged.
extern "C" void RTC_Handler() {
    rtc_irq_seen = static_cast<uint16_t>(rtc_irq_seen | brio::Rtc::isr());
    rtc_irq_count = rtc_irq_count + 1u;
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);

    const bool watch_ok = stopwatch_start();
    brio::enable_interrupts();

    bench.letter('a', "the block, its protections and its refusals", ta_block);
    bench.letter('b', "the counter counts its source, proven scale-free",
                 tb_counts_its_source);
    bench.letter('c', "the prescaler, and OFF against DIV1", tc_prescaler);
    bench.letter('d', "FREQCORR: the digital trim, measured",
                 td_frequency_correction);
    bench.letter('e', "events and the one interrupt vector", te_events);
    bench.letter('f', "what the read synchronization costs and hides",
                 tf_read_sync);
    bench.letter('g', "mode 1: PER as the top, and two compares", tg_mode1);
    bench.letter('h', "mode 2: the calendar, its boundaries and its alarm",
                 th_calendar);
    bench.letter('i', "the overflow event, the alarm's mask ladder, the 12-hour "
                 "rollover, release()", ti_more);
    bench.letter('r', "THE COUNT ACROSS A USER RESET: Reset::warm() (reboots the board)", tr_warm,
                 false);

    // A banked leg of letter r resumes only after the reset it declared; a
    // token found otherwise (a hang, a reflash that kept the RAM) is dropped.
    const bool resume_r = rtc_token_store.magic == rtc_token_magic && bench.resumes('r');
    if (!resume_r) {
        rtc_token_store.magic = 0;
    }
    if (serial_ok && resume_r) {
        tr_resume();
        bench.prompt();
    }

    if (serial_ok && !resume_r) {
        print(serial, crlf, "boot: clk=", clock_ok ? "OSC48M" : "FAILED",
              " tick=", tick_ok ? "SysTick" : "FAILED",
              " stopwatch=", watch_ok ? "up" : "FAILED", crlf);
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
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
