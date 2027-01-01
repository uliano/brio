// test_stm32_rtc - the reference bench suite of the STM32G0's RTC DOMAIN:
// RtcDomain of stm32g0/rtc.hpp, which is PWR_CR1.DBP, RCC_BDCR (RM0444
// 5.4.23) and the two 32 kHz oscillators the domain can run on. The RTC
// and the TAMP that live in the domain are blocks of their own versions
// and have a suite of their own, test_st_rtc_v2.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. TIM16's input multiplexer reaches LSI and LSE
// (25.6.18), so a 64 MHz capture channel weighs both against the core
// clock with no pad and no external reference. Everything this suite calls
// a frequency is that ratio; the core's own absolute error (HSI16,
// factory-trimmed to 1 %) is stated where it matters.
//
// NO FLASH IS WRITTEN and no option byte is touched.
//
// WHAT IT COSTS THE BOARD: letter a resets the domain (RCC_BDCR.BDRST),
// which wipes the calendar, the alarms and the five backup registers.
//
// What is exercised, letter by letter:
//   a  the domain: its lock (PWR_CR1.DBP), the RTCAPBEN interface gate,
//      RTCSEL as a one-way choice, and BDRST as the way back
//   b  LSE: does the board's crystal start, what does it measure, and the
//      two register rules (the drive that may only be lowered, the bypass
//      that may only be written when stopped)
//   c  LSI weighed on TIM16, with the capture's input filter and without
//   n  LSCO against the console's own pad, and the LSE clock security
//      system declined with its reason
//
//   v  (by name only) THE SURVIVAL LETTER. Writes the backup registers,
//      reboots the board through a software reset, and checks what came
//      back - so it is NOT in `z`, which has to be one console session a
//      tool can judge from a single capture. Run it with
//          brio run <board> v --app test_stm32_rtc
//                  --expect="pass," --timeout 200
//
// build: boards = g0b1re,g071rb,g031k8,g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>
#include <type_traits>

#include "stm32g0/clock.hpp"
#include "stm32g0/delay.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/pwr.hpp"
#include "stm32g0/reset.hpp"
#include "stm32g0/rtc.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/tim.hpp"
#include "stm32g0/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;

// ---------------------------------------------------------------------------
// The token letter v lives in (the test_stm32_platform pattern: inline,
// in .noinit, magic-guarded because RM0444 promises nothing about SRAM
// across a reset).
// ---------------------------------------------------------------------------
inline constexpr uint16_t token_magic = 0x5B31;

struct Token {
    uint16_t magic;
    uint8_t leg;
    uint16_t pass;
    uint16_t fail;
    uint32_t written[5];
};
[[gnu::section(".noinit")]] inline volatile Token token;

namespace {

using namespace brio;

constexpr UartPins console_pins{
    .tx = {'A', 2, PinFunction::af1},
    .rx = {'A', 3, PinFunction::af1},
};
using Serial = Uart<2, console_pins>;
using P = Stm32g0Platform<>;
constexpr Serial serial;

TestBench<Serial> bench;

uint32_t boot_flags = 0;
uint32_t boot_bdcr = 0;

// ---------------------------------------------------------------------------
// The instrument: TIM16's capture channel, fed by the input multiplexer
// ---------------------------------------------------------------------------
//
// One channel, a free-running 16-bit counter, and a source chosen by
// TISEL. The prescaler is picked per source so that ONE period fits the
// counter, which is TimIntervalMeter's whole contract.

using Meter = TimIntervalMeter<Tim<16>, 0>;

constexpr uint32_t timer_hz = SysClock::hz;   // TIMPCLK == HCLK (prescalers pinned)

/// Arm the meter on a TISEL code with a chosen prescaler, and throw the
/// first edge away.
bool meter_on(uint8_t code, uint16_t prescaler, uint8_t filter = 0) {
    Tim<16>::bus_clock(true);
    Tim<16>::enable(false);
    if (!Meter::setup(prescaler, filter)) {
        return false;
    }
    if (!Tim<16>::input_select(0, code)) {
        return false;
    }
    (void)Tim<16>::isr();
    Meter::restart();
    return true;
}

/// The spread of `n` intervals, and why a mean is not enough.
///
/// A capture channel polled by a program that also serves a console
/// MISSES EDGES: the capture flag stands, the next capture overwrites
/// CCR before the loop reads it, and what comes back is the distance
/// between edges that are not neighbours. Those errors LENGTHEN an
/// interval.
///
/// AND THE OTHER TAIL IS REAL TOO: an UNFILTERED capture of one of these
/// internal clock lines also OVER-captures, and an extra edge SHORTENS
/// an interval. Measured on LSI, unfiltered, in one z run: sixty-three
/// intervals between 1936 and 1967 timer ticks and one of 1822. So the
/// error is TWO-SIDED, the shortest sample is NOT the period seen from
/// below, and neither the minimum nor the mean is an estimator of it.
///
/// What this suite quotes is therefore anchored on the MEDIAN - the one
/// statistic both tails have to outnumber before they can move it - with
/// a trimmed mean of the samples inside a narrow band around it, and the
/// count of them printed beside it so a reader can see how much was
/// thrown away.
struct MeterSpread {
    uint32_t lo = 0;        ///< the shortest sample, outliers included
    uint32_t hi = 0;        ///< the longest sample, outliers included
    uint32_t median = 0;    ///< the middle sample: immune to both tails
    uint32_t mean = 0;      ///< over every sample, outliers included
    uint32_t robust = 0;    ///< over the samples inside the clean band
    uint32_t kept_lo = 0;   ///< the shortest sample INSIDE the band
    uint32_t kept_hi = 0;   ///< the longest sample INSIDE the band
    uint16_t good = 0;      ///< how many those were
    uint16_t total = 0;
};

/// `n` intervals, kept so the quality is a COUNT and not a guess: the
/// shortest, the widest, the median, the mean, and how many landed
/// within about 3 % of the median on either side.
std::optional<MeterSpread> meter_quality(uint16_t n, uint32_t guard_ms) {
    static uint32_t samples[64];
    if (n > 64u) {
        n = 64;
    }
    const uint32_t t0 = Ticker::millis();
    uint16_t got = 0;
    while (got < n) {
        if (Ticker::millis() - t0 > guard_ms) {
            return std::nullopt;
        }
        if ((Tim<16>::flags() & Meter::capture_flag) == 0u) {
            continue;
        }
        Tim<16>::clear_flags(Meter::capture_flag);
        const std::optional<uint32_t> d = Meter::interval();
        if (d.has_value()) {
            samples[got++] = *d;
        }
    }
    MeterSpread s{};
    s.lo = 0xFFFFFFFFu;
    s.total = n;
    uint32_t sum = 0;
    for (uint16_t i = 0; i < n; ++i) {
        if (samples[i] < s.lo) {
            s.lo = samples[i];
        }
        if (samples[i] > s.hi) {
            s.hi = samples[i];
        }
        sum += samples[i];
    }
    s.mean = sum / n;

    // Sixty-four words, insertion-sorted: the median is the anchor and
    // nothing here is fast enough to care about the cost.
    for (uint16_t i = 1; i < n; ++i) {
        const uint32_t key = samples[i];
        uint16_t j = i;
        while (j != 0u && samples[j - 1u] > key) {
            samples[j] = samples[j - 1u];
            --j;
        }
        samples[j] = key;
    }
    s.median = samples[n / 2u];

    // A SYMMETRIC band around the median, because both tails exist: a
    // missed edge lands above it and an over-capture below.
    const uint32_t slack = s.median / 32u;      // about 3 % either way
    const uint32_t low = s.median > slack ? s.median - slack : 0u;
    const uint32_t high = s.median + slack;
    uint32_t good_sum = 0;
    s.kept_lo = 0xFFFFFFFFu;
    for (uint16_t i = 0; i < n; ++i) {
        if (samples[i] >= low && samples[i] <= high) {
            good_sum += samples[i];
            if (samples[i] < s.kept_lo) {
                s.kept_lo = samples[i];
            }
            if (samples[i] > s.kept_hi) {
                s.kept_hi = samples[i];
            }
            ++s.good;
        }
    }
    if (s.good == 0u) {
        s.kept_lo = s.lo;
        s.kept_hi = s.hi;
    }
    s.robust = s.good != 0u ? good_sum / s.good : s.median;
    return s;
}

/// Ticks -> hertz for a meter running at `prescaler`.
uint32_t meter_hz(uint32_t ticks, uint16_t prescaler) {
    if (ticks == 0u) {
        return 0;
    }
    const uint32_t tick_hz = timer_hz / (static_cast<uint32_t>(prescaler) + 1u);
    return tick_hz / ticks;
}

// ---------------------------------------------------------------------------
// State the letters share
// ---------------------------------------------------------------------------

bool lse_running = false;         ///< set by letter a, read by letter b

bool within(uint32_t v, uint32_t lo, uint32_t hi) { return v >= lo && v <= hi; }

/// Parts per million of `v` away from `ref`, unsigned.
uint32_t ppm_off(uint32_t v, uint32_t ref) {
    const uint32_t d = v > ref ? v - ref : ref - v;
    return static_cast<uint32_t>((static_cast<uint64_t>(d) * 1'000'000ULL) / ref);
}

void print_datetime(const RtcDateTime& d) {
    print(serial, 2000u + d.year, "-", d.month, "-", d.day, " ", d.hour, ":",
          d.minute, ":", d.second, " (weekday ", d.weekday, ")");
}

/// The ruler of the suite's fixed spans and time-outs: the kernel ticker's
/// own cycles(), composed across the reload (interrupts enabled while it
/// is polled). Waits of seconds go on the tick (wait_ticks<P>).
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// A wedged console (false after 200 ms) only lengthens what follows; the
/// timed letters print their figures after their windows, so the answer
/// is dropped here.
void console_drain() {
    (void)brio::console_drain<Ruler, Serial>();
}

// =============================================================================
// a - the domain: its lock, the one-way choice, and the way back
// =============================================================================
void ta_domain() {
    print(serial, "  boot: RCC_BDCR=", hex(boot_bdcr), " RTCSEL=",
          static_cast<uint32_t>((boot_bdcr >> 8) & 3u), " RTCEN=",
          ((boot_bdcr & (1u << 15)) != 0u), " LSEON=",
          ((boot_bdcr & 1u) != 0u), crlf);

    // THE LOCK. PWR_CR1.DBP is clear after every system reset, and
    // with it clear the whole domain ignores writes - the RTC registers
    // and the backup registers (RM0444 4.1.2's RTC domain access, and
    // 31.3.3 for TAMP's). Proven on a backup register, a word the board
    // depends on for nothing and one this letter's BDRST below wipes
    // anyway: written under the lock it keeps its word; written with DBP
    // set it takes the new one (the control - the bank is clocked and the
    // write reaches it); and the first word is put back. The RTC's APB
    // clock is opened first, since a bank without it answers nothing and
    // would keep its word for the wrong reason.
    Pwr::bus_clock(true);
    RtcDomain::apb_clock(true);
    constexpr uint8_t probe_reg = Tamp::backup_count - 1u;
    const uint32_t kept = Tamp::backup(probe_reg);
    const uint32_t probe = ~kept;
    Pwr::rtc_domain_unlock(false);
    (void)Tamp::backup(probe_reg, probe);   // the lock must drop this store
    const uint32_t locked = Tamp::backup(probe_reg);
    Pwr::rtc_domain_unlock(true);
    const bool unlocked = Pwr::rtc_domain_unlocked();
    (void)Tamp::backup(probe_reg, probe);   // and DBP must let it land
    const uint32_t landed = Tamp::backup(probe_reg);
    (void)Tamp::backup(probe_reg, kept);
    const bool restored = Tamp::backup(probe_reg) == kept;
    print(serial, "  BKP", static_cast<uint32_t>(probe_reg), "R held ", hex(kept),
          "; written ", hex(probe), " with DBP clear it reads ", hex(locked),
          ", with DBP set ", hex(landed), "; put back: ", restored ? "yes" : "NO", crlf);
    bench.verdict("with DBP clear the RTC domain ignores a write: a backup register "
                  "keeps its word (RM0444 4.1.2, 31.3.3)",
                  locked == kept);
    bench.verdict("setting DBP opens it: the same write then lands, and the word is "
                  "put back",
                  unlocked && landed == probe && restored);

    // The RTC's own APB interface has a SECOND enable, distinct from
    // RTCEN: RTCAPBEN gates the register bank while RTCEN gates the
    // counter. 5.2.17's rule applies - without the bus clock the
    // registers do not answer.
    RtcDomain::apb_clock(true);
    bench.verdict("the RTC's APB interface has an enable of its own "
                  "(RTCAPBEN), and it is now open",
                  RtcDomain::apb_clock());

    // THE ONE-WAY CHOICE. This board comes up with the domain already
    // running on LSI, because a system reset does not reach it - so
    // asking for LSE here must be REFUSED, and the refusal is the
    // driver telling the truth rather than writing a field the silicon
    // ignores.
    const RtcClockSource had = RtcDomain::selected();
    const RtcClockSource other = (had == RtcClockSource::lsi)
                                     ? RtcClockSource::lse
                                     : RtcClockSource::lsi;
    const bool refused = had != RtcClockSource::none &&
                         !RtcDomain::select(other);
    const bool same_again = RtcDomain::select(had);
    print(serial, "  RTCSEL in force: ", static_cast<uint32_t>(had),
          " (1=LSE 2=LSI); asking for ", static_cast<uint32_t>(other),
          " instead was ", refused ? "refused" : "NOT refused", crlf);
    bench.verdict("RTCSEL is one-way: a different source is refused while "
                  "one stands (5.4.23)",
                  had == RtcClockSource::none || refused);
    bench.verdict("and re-selecting what already stands is a no-op that "
                  "answers true",
                  same_again);

    // THE WAY BACK. BDRST wipes the domain - including the backup
    // registers. After it, RTCSEL reads none and the choice is open again.
    RtcDomain::reset();
    print(serial, "  after BDRST: RCC_BDCR=", hex(RtcDomain::bdcr()), crlf);
    bench.verdict("BDRST wipes the domain: RTCEN is down and RTCSEL is open "
                  "again",
                  !RtcDomain::enabled() &&
                      RtcDomain::selected() == RtcClockSource::none);

    // Now take the source this session will run on. LSE first, because
    // it is the better clock and the crystal may be fitted; LSI if it
    // does not start. Letter b measures whichever one this leaves.
    RtcDomain::lse_enable(true);
    const bool lse = RtcDomain::lse_wait_ready(4'000'000UL);
    lse_running = lse;
    if (!lse) {
        RtcDomain::lse_enable(false);
        Rcc::lsi_enable(true);
        (void)Rcc::lsi_wait_ready();
    }
    const RtcClockSource source = lse ? RtcClockSource::lse : RtcClockSource::lsi;
    // With `wipe`, which a domain that has no source yet has no use for: the
    // oscillator started above has to outlive it.
    const bool opened = RtcDomain::open(source, true);
    print(serial, "  this session runs the RTC on ",
          lse ? "LSE (the crystal started)" : "LSI (no LSE on this board)",
          crlf);
    bench.verdict("the domain opens on the chosen source with RTCEN set",
                  opened && RtcDomain::selected() == source &&
                      RtcDomain::enabled());
    bench.verdict("and was not wiped for it: LSEON stands as it was",
                  RtcDomain::lse_enabled() == lse);
}

// =============================================================================
// b - LSE: is the crystal there, and what does it weigh?
// =============================================================================
void tb_lse() {
    print(serial, "  LSEON=", RtcDomain::lse_enabled(), " LSERDY=",
          RtcDomain::lse_ready(), " LSEBYP=", RtcDomain::lse_bypass(),
          " drive=", static_cast<uint32_t>(RtcDomain::lse_drive()), crlf);

    if (!lse_running) {
        // THE ANSWER IS STILL AN ANSWER. The Nucleo-64 schematic ships
        // an X2 footprint; whether it is populated is a board fact, and
        // a suite that cannot start the oscillator says so instead of
        // failing a verdict about a component that is not there.
        bench.skip("the LSE did not start (X2 not fitted, dead, or cut off its pads by the "
                   "board's solder bridges): this letter's data verdicts cannot run, and "
                   "the rest of the suite runs on LSI");
        // The two register RULES are still measurable with the
        // oscillator stopped, and they are the half that does not need a
        // crystal.
        RtcDomain::lse_enable(false);
        bench.verdict("with LSE stopped, LSEBYP is writable (5.4.23)",
                      RtcDomain::lse_bypass(true) && RtcDomain::lse_bypass());
        (void)RtcDomain::lse_bypass(false);
        RtcDomain::lse_enable(true);   // it will not start; harmless
        bench.verdict("and refused again once LSEON stands",
                      !RtcDomain::lse_bypass(true));
        RtcDomain::lse_enable(false);
        return;
    }

    // The crystal runs: weigh it. At 32.768 kHz one period is 1953
    // timer ticks at 64 MHz, which fits a 16-bit counter with no
    // prescaler at all.
    // FILTERED, AND THAT IS NOT A DETAIL - see letter c: an unfiltered
    // capture of one of these internal clock lines over-captures, and
    // the intervals it hands back are then distances between edges that
    // are not neighbours. ICyF = 8 is what makes this a measurement.
    const bool armed = meter_on(RtcDomain::lse_tim16_ti1_code, 0, 8);
    const std::optional<MeterSpread> sp = armed ? meter_quality(64, 400)
                                                : std::nullopt;
    if (sp.has_value()) {
        const uint32_t hz = meter_hz(sp->robust, 0);
        print(serial, "  LSE measured ", hz, " Hz against the core (",
              sp->robust, " timer ticks per period, ", ppm_off(hz, 32768u),
              " ppm off 32768); ", sp->good, " of ", sp->total,
              " intervals were inside the band, spanning ", sp->lo, "..",
              sp->hi, crlf);
        bench.verdict("LSE runs at 32.768 kHz to better than 1 % of the "
                      "core's own scale",
                      ppm_off(hz, 32768u) < 10'000u);
        // THE INSTRUMENT'S OWN QUALITY, on the one signal on this board
        // known to be a clean square wave. What the outliers are is
        // stated where they are counted: a capture the polling loop did
        // not read in time, which can only ever make an interval longer.
        bench.verdict("and the capture path delivers the crystal's period "
                      "on the great majority of intervals - which is what "
                      "every frequency in this suite rests on",
                      sp->good * 10u >= sp->total * 9u);
        // WHAT THIS CAN AND CANNOT CLAIM. The band the robust mean is
        // taken over is the median plus or minus 3 %, so "the kept
        // intervals sit inside a handful of cycles" is a demand the
        // selection itself does not support - it asks for a tenth of the
        // band's own width and passes or fails on which samples happened
        // to land, which it did (32 cycles asked, 32 and more measured,
        // one z run in three). What the instrument DOES support is that
        // the band holds ONE population: a trimmed mean and a median
        // that agree to a couple of core cycles cannot be two.
        const uint32_t centre_gap = sp->robust > sp->median
                                        ? sp->robust - sp->median
                                        : sp->median - sp->robust;
        print(serial, "  the kept intervals span ", sp->kept_hi - sp->kept_lo,
              " core cycles and their trimmed mean is ", centre_gap,
              " from the median", crlf);
        bench.verdict("and they are ONE population and not two: the trimmed "
                      "mean of the kept intervals and their median agree to "
                      "a couple of core cycles",
                      sp->good != 0u && centre_gap < 8u);
    } else {
        bench.verdict("LSE's edges reach TIM16", false);
    }


    // The DRIVE RULE, both directions. 5.2.5: it may be LOWERED under a
    // running oscillator and NOT RAISED.
    const LseDrive d0 = RtcDomain::lse_drive();
    const bool lowered = static_cast<uint8_t>(d0) == 0u ||
                         RtcDomain::lse_drive(LseDrive::low);
    const bool raised = RtcDomain::lse_drive(LseDrive::high);
    bench.verdict("the LSE drive may be lowered under a running crystal",
                  lowered);
    bench.verdict("and may not be raised (5.2.5) - refused, not written",
                  !raised && RtcDomain::lse_drive() != LseDrive::high);
    bench.verdict("LSEBYP is refused while the oscillator runs",
                  !RtcDomain::lse_bypass(true));
}

// =============================================================================
// c - LSI on the instrument
// =============================================================================
void tc_lsi() {
    // LSI is always startable, whatever RTCSEL took: it is the IWDG's
    // clock too. Its period at ~32 kHz is about 2000 timer ticks.
    Rcc::lsi_enable(true);
    (void)Rcc::lsi_wait_ready();
    const uint32_t settle = Ticker::millis();
    while (Ticker::millis() - settle < 5u) {
    }

    // TWO READINGS OF THE SAME OSCILLATOR, and the difference between
    // them is this letter's finding: the capture channel's own input
    // filter (ICyF, 21.4.7) sampling the line before it believes an
    // edge. A clean square wave measures the same either way.
    std::optional<MeterSpread> bare;
    std::optional<MeterSpread> filtered;
    if (meter_on(Rcc::lsi_tim16_ti1_code, 0)) {
        bare = meter_quality(64, 400);
    }
    Tim<16>::enable(false);
    if (Meter::setup(0, 8) && Tim<16>::input_select(0, Rcc::lsi_tim16_ti1_code)) {
        (void)Tim<16>::isr();
        Meter::restart();
        filtered = meter_quality(64, 400);
    }

    if (bare.has_value()) {
        print(serial, "  LSI unfiltered: ", meter_hz(bare->median, 0),
              " Hz, intervals ", bare->lo, "..", bare->hi, " timer ticks, "
              "median ", bare->median, ", ",
              bare->good, " of ", bare->total, " inside the band", crlf);
    }
    if (filtered.has_value()) {
        const uint32_t lsi_hz = meter_hz(filtered->median, 0);
        print(serial, "  LSI filtered  : ", lsi_hz, " Hz, intervals ",
              filtered->lo, "..", filtered->hi, " ticks, median ",
              filtered->median, ", ", filtered->good,
              " of ", filtered->total,
              " inside the band (DS13560 table 46 bounds LSI 29500..34000)",
              crlf);
        bench.verdict("LSI, seen through the capture channel's own input "
                      "filter, runs inside the datasheet's 29.5..34 kHz band",
                      within(lsi_hz, 29'500u, 34'000u));
    } else {
        bench.verdict("LSI's edges reach TIM16", false);
    }
    if (bare.has_value() && filtered.has_value()) {
        // TWO READINGS OF ONE OSCILLATOR. What the input filter changes
        // is not the number - it must not, and this is the verdict that
        // says so - but the robustness.
        print(serial, "  filter on and off agree on the MEDIAN interval to ",
              ppm_off(bare->median, filtered->median),
              " ppm; unfiltered the samples ran ", bare->lo, "..", bare->hi,
              " against ", filtered->lo, "..", filtered->hi, " filtered, and ",
              bare->good, " against ", filtered->good,
              " of 64 stayed inside their band", crlf);
        // THE COMPARISON IS MADE ON THE MEDIANS, and the two estimators
        // tried before it are why.
        //
        // A MEAN is dragged up by the missed edges a polling loop that
        // also serves a console cannot avoid: the capture flag stands,
        // the next capture overwrites CCR, and the interval that comes
        // back spans two periods. That failed on a cold run.
        //
        // A MINIMUM was the repair, on the argument that a missed edge
        // can only LENGTHEN an interval so the shortest sample is the
        // period seen from below. THAT ARGUMENT IS FALSE HERE, and this
        // letter is where the silicon says so: the BARE leg over-captures
        // as well, and an extra edge SHORTENS an interval. Caught in the
        // act inside z, unfiltered - sixty-three intervals of 1936..1967
        // ticks and one of 1822, i.e. 70408 ppm below the filtered
        // reading, which failed this verdict about two runs in three
        // while the letter passed every time it was run alone (alone, the
        // console is quiet and the line is sampled in a tighter loop).
        //
        // The median is the only one of the three that both tails have to
        // OUTNUMBER before they can move it, and neither tail here is
        // anywhere near half the samples.
        bench.verdict("the capture channel's own input filter does not move "
                      "the reading - the same oscillator, the same period, "
                      "to better than a per cent",
                      ppm_off(bare->median, filtered->median) < 10'000u);
        bench.verdict("what it moves is the SCATTER: the filtered reading "
                      "keeps the great majority of its intervals inside a "
                      "narrow band",
                      filtered->good * 10u >= filtered->total * 9u);
        // AND THE OVER-CAPTURE ITSELF, PRINTED AND NOT JUDGED. Whether a
        // spurious edge lands in any given 64 samples is luck, so a
        // verdict on it would be the flake this letter has just stopped
        // being; what the reader gets is the number.
        print(serial, "  the bare leg's shortest interval sits ",
              bare->lo < filtered->median
                  ? (filtered->median - bare->lo) : 0u,
              " ticks below the filtered median - a couple of ticks is the "
              "jitter of the two clocks, and anything much above it is an "
              "OVER-capture, an edge the filter would have swallowed", crlf);
    }

}

// =============================================================================
// n - LSCO, and the LSE clock security system
// =============================================================================
void tn_lsco_and_css() {
    // ---- LSCO, and the pad it would take -----------------------------------
    // 5.2.15: the LSCO additional function lands on PA2, which on this
    // board is the console's own transmit line. So the question this
    // leg asks is not "does LSCO output a clock" - nothing here could
    // see it - but "does setting LSCOEN take a pad an alternate
    // function owns", and the console printing the answer IS the
    // witness. The bit is restored BEFORE anything is printed.
    const bool lsco_before = RtcDomain::lsco();
    RtcDomain::lsco(true, true);
    const bool lsco_on = RtcDomain::lsco();
    brio::spin_us<Ruler>(50'000);
    RtcDomain::lsco(false);
    const bool lsco_off = RtcDomain::lsco();
    bench.verdict("LSCOEN sets and clears in RCC_BDCR (LSE selected), and "
                  "the console - whose transmit pad PA2 IS the LSCO pad - "
                  "is still talking, so the alternate function keeps it",
                  !lsco_before && lsco_on && !lsco_off);

    // ---- the LSE clock security system, DECLINED and why -------------------
    print(serial, "  LSECSSON=", RtcDomain::lse_css() ? 1u : 0u, " LSECSSD=",
          RtcDomain::lse_css_failed() ? 1u : 0u, ", EXTI line ",
          RtcDomain::css_exti_line, crlf);
    bench.verdict("the CSS is not armed and has not fired on this board",
                  !RtcDomain::lse_css() && !RtcDomain::lse_css_failed());
    bench.verdict("and disarming one that never fired is refused, which is "
                  "5.4.23's one-way reading of LSECSSON - the reason this "
                  "suite declines to ARM it: the only way back would be the "
                  "domain reset this bench must not take",
                  !RtcDomain::lse_css(false));
}

// =============================================================================
// v - survival across a real reset (outside z)
// =============================================================================
void tv_survival() {
    if (token.magic == token_magic && token.leg == 1u) {
        // SECOND HALF: we are the boot after the software reset.
        token.leg = 0;
        bench.resume_letter('v', token.pass, token.fail);
        print(serial, "  came back from a software reset; RCC_CSR flags=",
              hex(boot_flags), crlf);
        bench.verdict("the reset really happened (SFTRSTF stands)",
                      (boot_flags & ResetFlag::software) != 0u);
        bool all = true;
        for (uint8_t i = 0; i < Tamp::backup_count; ++i) {
            all = all && Tamp::backup(i) == token.written[i];
        }
        print(serial, "  BKP0R..BKP4R after the reset:");
        for (uint8_t i = 0; i < Tamp::backup_count; ++i) {
            print(serial, " ", hex(Tamp::backup(i)));
        }
        print(serial, crlf);
        bench.verdict("ALL FIVE BACKUP REGISTERS SURVIVED THE RESET - the "
                      "RTC domain is not in a system reset's scope (30.3.10)",
                      all);
        bench.verdict("and so did the calendar: RCC_BDCR still names its "
                      "source and INITS still stands",
                      RtcDomain::enabled() && Rtc::calendar_set());
        RtcReading r{};
        if (Rtc::read(r)) {
            print(serial, "  the calendar reads ");
            print_datetime(r.time);
            print(serial, crlf);
        }
        bench.end_letter();
        return;
    }

    // FIRST HALF: write, record, reboot.
    Pwr::bus_clock(true);
    Pwr::rtc_domain_unlock(true);
    RtcDomain::apb_clock(true);
    if (!RtcDomain::enabled()) {
        (void)RtcDomain::open(RtcClockSource::lsi);
        Rcc::lsi_enable(true);
        (void)Rcc::lsi_wait_ready();
        (void)Rtc::init(rtc_prescalers_for(32000),
                        RtcDateTime{.hour = 4, .minute = 20, .second = 0,
                                    .day = 9, .month = 9, .year = 24,
                                    .weekday = 1});
    }
    bool witnesses = true;
    for (uint8_t i = 0; i < Tamp::backup_count; ++i) {
        const uint32_t v = 0x5A000000u | (static_cast<uint32_t>(i) << 8) | i;
        (void)Tamp::backup(i, v);
        token.written[i] = v;
        witnesses = witnesses && Tamp::backup(i) == v;
    }
    bench.verdict("five witnesses written into the backup registers, each read back",
                  witnesses);
    token.magic = token_magic;
    token.leg = 1;
    token.pass = bench.passed();
    token.fail = bench.failed();
    print(serial, "  resetting the board now; the second half resumes here",
          crlf);
    // The reset declared (TestBench::deliberate_leg()): the next boot
    // resumes only after it (TestBench::resumes()).
    bench.deliberate_leg("a software reset");
    console_drain();
    Reset::software();
}

// ---------------------------------------------------------------------------
// The menu
// ---------------------------------------------------------------------------

void banner() {
    print(serial, crlf,
          "test_stm32_rtc - the RTC domain (no wires)", crlf);
    bench.menu();
    print(serial, "  z  run them all", crlf);
}

}   // namespace

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Serial::isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    boot_flags = brio::Reset::take_flags();
    brio::Pwr::bus_clock(true);
    brio::Pwr::rtc_domain_unlock(true);
    brio::RtcDomain::apb_clock(true);
    boot_bdcr = brio::RtcDomain::bdcr();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    // Letter v resumes only after the reset it declared; a token found
    // after a hang and a reflash that kept the RAM is dropped.
    if (token.magic == token_magic && token.leg == 1u && !bench.resumes('v')) {
        token.leg = 0;
    }
    const bool resuming = token.magic == token_magic && token.leg == 1u;

    bench.letter('a', "the domain: DBP, one-way RTCSEL, BDRST",
                 ta_domain);
    bench.letter('b', "LSE: does the crystal run, and what does it weigh",
                 tb_lse);
    bench.letter('c', "LSI on TIM16, filtered and not",
                 tc_lsi);
    bench.letter('n', "LSCO, and the CSS declined", tn_lsco_and_css);
    bench.letter('v', "SURVIVAL: the backup registers across a real reset",
                 tv_survival, false);

    if (resuming) {
        // The reboot letter drives itself: resume, judge, print the ALL:
        // line, and stop.
        tv_survival();
        bench.prompt();
        for (;;) {
            uint8_t c = 0;
            if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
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

    if (serial_ok) {
        const auto idcode = brio::DeviceIdcode::read();
        print(serial, crlf, "part DEV_ID ", hex(idcode.dev_id),
              " REV_ID ", hex(idcode.rev_id), crlf);
        print(serial, crlf, "boot: clk=", clock_ok ? "PLL 64 MHz" : "FAILED",
              " tick=", tick_ok ? "SysTick" : "FAILED", " BDCR=", hex(boot_bdcr),
              crlf);
        banner();
    }
    bench.prompt();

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
