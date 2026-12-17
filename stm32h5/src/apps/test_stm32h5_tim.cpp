// test_stm32h5_tim - the reference bench suite for the STM32H5's TIMERS
// (RM0481 ch. 43 to 47): the reserve against the silicon, the LSE and
// the LSI weighed through the input multiplexer, a PWM read back through
// another timer's view of its pad, the internal triggers, dithering, the
// encoder and its index, the complementary pair's asymmetric dead time,
// the break, a one-shot pulse and a periodic interrupt with its cost.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE: the internal triggers, TISEL's internal sources (the
// LSE, the LSI, another timer's channel-1 pad), another timer's ETR pad on
// TIM2's ETR, timers driving their own pads, a pad walked by its pull, and EXTI lines timestamping those pads
// (stm32h5/exti.hpp's latency, a constant 27 cycles on this board,
// cancels in every difference taken here).
//
// THE PADS, free on both WeAct boards:
//   PA0 TIM2_CH1 (AF1)   PA1 TIM2_CH2 (AF1)   PA4 TIM5_ETR (AF2), pull-walked
//   PA6 TIM3_CH1 (AF2)   PA7 TIM3_CH2 (AF2), then TIM1_CH1N (AF1)
//   PA8 TIM1_CH1 (AF1)
// Every letter releases its pads and timers.
//
// THE CLOCK: the board's 250 MHz; every timer counts HCLK (fact 5 of
// stm32h5/tim.hpp), so one count of a prescaler-0 timer is one DWT cycle.
//
// What is exercised, letter by letter:
//   a  the reserve against the silicon: counter widths, the refusals, the
//      clock assumption
//   b  THE LSE THROUGH TISEL: TIM16's TI1 and TIM15's TI1 each capture the
//      crystal, eight periods per capture, 512 periods summed: HCLK against
//      the LSE twice, a second witness for the platform suite's rates; the
//      LSI read the same way
//   c  a PWM on PA0 read back by TIM15 through TISEL's TIM2_CH1 input:
//      period and width in counts
//   d  the internal triggers: TIM3 counting TIM2's updates, TIM5 gated by
//      TIM2's OC1REF
//   e  DITHERING: a duty of 300 + 5/16 counts, its sixteenths found in the
//      gated count over 1600 periods
//   f  the encoder: TIM3 driven by its own forced outputs on PA6/PA7, x4
//      counts both ways and the direction; what a GPIO output on the same
//      pads does
//   g  the encoder's INDEX: TIM2's forced quadrature, the index on ETR
//      from the TIM5_ETR pad (PA4) walked by its pull, the counter reset
//      at the transition into the state IPOS names and not elsewhere
//   h  the complementary pair: TIM1 CH1/CH1N on PA8/PA7, the asymmetric
//      dead time (DTR2) measured on both edges; a software break clears
//      MOE
//   o  one pulse: TIM2's delay and width timed on PA0
//   p  a periodic interrupt: TIM6 at 10 kHz, the count over 100 ms and the
//      cost of its handler; then the same on TIM4, TIM7, TIM8, TIM12,
//      TIM13, TIM14 and TIM17, the timers no other letter drives
//
// THE STM32H523 has no TIM13, TIM14, TIM16 or TIM17 (DS14540): letter b
// reads the LSE through TIM15 alone and not the LSI, letter p's three
// timers are compiled out, each with a printed line. Its PA0 is the board's
// key, to ground through 330 Ohm: letters c and o drive PA0 with the key
// untouched.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/exti.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/tim.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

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
void settle_us(uint32_t us) { (void)delay_us(clock, us); }   // short waits, far below the cap

constexpr PinSel tim2_ch1{'A', 0, PinFunction::af1};
constexpr PinSel tim2_ch2{'A', 1, PinFunction::af1};
constexpr PinSel tim3_ch1{'A', 6, PinFunction::af2};
constexpr PinSel tim3_ch2{'A', 7, PinFunction::af2};
constexpr PinSel tim1_ch1{'A', 8, PinFunction::af1};
constexpr PinSel tim1_ch1n{'A', 7, PinFunction::af1};

using T1 = Tim<1>;
using T2 = Tim<2>;
using T3 = Tim<3>;
using T5 = Tim<5>;
using T6 = Tim<6>;
using T15 = Tim<15>;
#if defined(TIM16_BASE)
using T16 = Tim<16>;
#endif

static_assert(tim_trigger_index_for(3, 2) == static_cast<uint8_t>(TimTrigger::itr1));
static_assert(tim_trigger_index_for(5, 2) == static_cast<uint8_t>(TimTrigger::itr1));

// EXTI timestamps for letters h and o: both edges of lines 0, 7 and 8,
// appended by the handlers to one log, read once the edges are over.
using Line0 = ExtInt<Pin<'A', 0>>;
using Line7 = ExtInt<Pin<'A', 7>>;
using Line8 = ExtInt<Pin<'A', 8>>;
struct Edge {
    uint32_t t;
    uint8_t line;
    bool rising;
};
constexpr uint32_t edge_log_size = 32;
Edge edge_log[edge_log_size];
volatile uint32_t edge_count = 0;

void log_edges(uint32_t t, uint8_t line, const ExtiPending& p) {
    uint32_t n = edge_count;
    if (p.rising != 0u && n < edge_log_size) {
        edge_log[n++] = {t, line, true};
    }
    if (p.falling != 0u && n < edge_log_size) {
        edge_log[n++] = {t, line, false};
    }
    edge_count = n;
}

/// Spin for `cycles` on runs of NOPs, so that the instruction an edge's
/// interrupt lands in is a single-cycle one and every handler's entry
/// takes the same time (test_stm32h5_exti's letter l: 27 cycles).
void spin_nops(uint32_t cycles) {
    const uint32_t t0 = CycleCounter::now();
    while (CycleCounter::now() - t0 < cycles) {
        __asm volatile(".rept 64\n\tnop\n\t.endr" ::: "memory");
    }
}

/// The stamp of the first logged edge of `line` and direction at or after
/// `from` (the log's index), and its index; nothing when there is none.
std::optional<uint32_t> find_edge(uint8_t line, bool rising, uint32_t& from) {
    for (uint32_t i = from; i < edge_count; ++i) {
        if (edge_log[i].line == line && edge_log[i].rising == rising) {
            from = i;
            return edge_log[i].t;
        }
    }
    return std::nullopt;
}

// TIM6's vector: its entries and the cycles of its body.
volatile uint32_t t6_entries = 0;
volatile uint32_t t6_cycles = 0;

bool lsi_started = false;

void stamp_lines(bool on) {
    constexpr IRQn_Type lines[3] = {Line0::irq(), Line7::irq(), Line8::irq()};
    for (IRQn_Type v : lines) {
        if (on) {
            Nvic::clear_pending(v);
            Nvic::enable(v);
        } else {
            Nvic::disable(v);
        }
    }
}

template <class L>
void stamp_line(bool on) {
    (void)L::select();
    (void)L::configure(on ? ExtiSense::both : ExtiSense::none);
    (void)L::clear();
    (void)L::arm(on);
}

// =============================================================================
// a - the reserve against the silicon
// =============================================================================
void ta_reserve() {
    T2::init();
    T3::init();
    T2::regs().CNT = 0xFFFFFFFFu;
    T3::regs().CNT = 0xFFFFFFFFu;
    const uint32_t c2 = T2::regs().CNT, c3 = T3::regs().CNT;
    T3::regs().ARR = 0xFFFFFFFFu;
    const uint32_t a3 = T3::regs().ARR;
    print(serial, "  CNT written 0xFFFFFFFF reads TIM2 ", hex(c2), ", TIM3 ", hex(c3), "; TIM3's ARR reads ", hex(a3), crlf);
    bench.verdict("TIM2 counts 32 bits, TIM3 16 (table 473)", c2 == 0xFFFFFFFFu && c3 == 0xFFFFu);
    // 44.5.15: a 16-bit timer's ARR holds 20 bits, the dithering format's
    // integer part in 19:4 and its sixteenths in 3:0.
    bench.verdict("TIM3's ARR holds 20 bits (44.5.15: the dithering format)", a3 == 0xFFFFFu);
    bench.verdict("the timers count HCLK: every prescaler at 1, TIMPRE clear", T2::clock_ok());
    bench.verdict("TIM3 has no break unit: break_dead_time and main_output refuse",
                  !T3::break_dead_time({}) && !T3::main_output(true));
    bench.verdict("TIM2 refuses ITR12, the USB SOF (ES0565 2.10.2)",
                  !T2::slave({.mode = TimSlaveMode::reset, .trigger = TimTrigger::itr12}));
    bench.verdict("TIM3 refuses ITR2, its own entry (table 480: reserved)",
                  !T3::slave({.mode = TimSlaveMode::external_clock1, .trigger = TimTrigger::itr2}));
    bench.verdict("TIM3 refuses the pulse generator's mode on channel 1 (channels 3, 4 only)",
                  !T3::output_channel(0, {.mode = TimOutputMode::pulse_on_compare}));
    if constexpr (!tim_ocref_clr_in_combined_modes) {
        // ES0621 2.9.2: ocref_clr in the combined and asymmetric PWM modes
        // may toggle the output unexpectedly, no workaround. A channel with
        // OCyCE in PWM mode 1 is taken; the three modes are refused, both
        // configured whole and switched to under the set OCyCE, the mode
        // left as it was.
        const bool plain = T3::output_channel(0, {.mode = TimOutputMode::pwm1, .clear_on_ocref_clr = true,
                                                  .enable = false});
        bool whole_refused = true;
        bool switch_refused = true;
        for (const TimOutputMode m :
             {TimOutputMode::combined_pwm1, TimOutputMode::asymmetric_pwm1, TimOutputMode::asymmetric_pwm2}) {
            whole_refused = whole_refused &&
                            !T3::output_channel(1, {.mode = m, .clear_on_ocref_clr = true, .enable = false});
            switch_refused = switch_refused && !T3::output_mode(0, m);
        }
        const bool kept = T3::output_mode(0) == TimOutputMode::pwm1;
        const bool without = T3::output_channel(1, {.mode = TimOutputMode::combined_pwm1, .enable = false});
        bench.verdict("ES0621 2.9.2: OCyCE refused with the combined and asymmetric PWM modes, configured or "
                      "switched to; taken with PWM mode 1, and the combined mode without OCyCE",
                      plain && whole_refused && switch_refused && kept && without);
    }
    bench.verdict("a period of zero is refused", !T3::configure({.period = 0}));
    bench.verdict("a dithered period past 0xFFFEF is refused on TIM3",
                  !T3::configure({.period = 0xFFFF0u, .dithering = true}));
    T2::release();
    T3::release();
}

// =============================================================================
// b - the LSE and the LSI through TISEL
// =============================================================================

/// Sum `n` intervals of a capture channel already set up (each interval
/// the TIM's every8 or every4 captures), the first capture discarded.
template <class M>
uint64_t sum_intervals(uint32_t n, bool& ok) {
    uint64_t sum = 0;
    uint32_t got = 0;
    M::restart();
    ok = true;
    const uint32_t t0 = CycleCounter::now();
    while (got < n) {
        if ((CycleCounter::now() - t0) > 250'000'000u) {   // 1 s: a source that never ticks
            ok = false;
            break;
        }
        using T = typename M::timer;
        if (!T::flag(M::capture_flag)) {
            continue;
        }
        if (const auto d = M::interval()) {
            sum += *d;
            ++got;
        }
    }
    return sum;
}

template <class T>
struct Meter : TimIntervalMeter<T, 0> {
    using timer = T;
};

/// The ppm of HCLK against the LSE from a sum of `periods` LSE periods.
int32_t ppm_of(uint64_t counts, uint32_t periods) {
    const uint64_t want = static_cast<uint64_t>(SysClock::hz) * periods / board::lse_hz;
    const int64_t err = static_cast<int64_t>(counts) - static_cast<int64_t>(want);
    return static_cast<int32_t>(err * 1'000'000 / static_cast<int64_t>(want));
}

void tb_lse() {
    if (!wait_until<Ruler>([] { return Rcc::lse_ready(); }, 3'000'000)) {   // tSU(LSE): about 2 s from main()
        bench.verdict("the LSE runs", false);
        return;
    }
    console_drain();
#if defined(TIM16_BASE)
    // TIM16's TI1 = the LSE (table 512, code 2) and TIM15's TI1 = the LSE
    // (code 4), both capturing every eighth rising edge AT THE SAME TIME:
    // 64 intervals each, 512 LSE periods, 15.6 ms.
    T16::init();
    T15::init();
    (void)T16::input_select(0, TimInput::tim16_lse);
    (void)T15::input_select(0, TimInput::tim15_lse);
    const bool s16 = Meter<T16>::setup(0, 0, TimCapturePolarity::rising, TimCapturePrescaler::every8);
    const bool s15 = Meter<T15>::setup(0, 0, TimCapturePolarity::rising, TimCapturePrescaler::every8);
    Meter<T16>::restart();
    Meter<T15>::restart();
    uint64_t c16 = 0, c15 = 0;
    uint32_t n16 = 0, n15 = 0;
    // Each witness's shortest and longest interval of eight periods: their
    // spread is the run's own measure of the edges' jitter and the
    // captures' quantization together (the agreement bound below).
    uint32_t lo16 = ~0u, hi16 = 0, lo15 = ~0u, hi15 = 0;
    const uint32_t t0 = CycleCounter::now();
    while ((n16 < 64u || n15 < 64u) && CycleCounter::now() - t0 < 250'000'000u) {
        if (n16 < 64u && T16::flag(Meter<T16>::capture_flag)) {
            if (const auto d = Meter<T16>::interval()) {
                c16 += *d;
                ++n16;
                lo16 = *d < lo16 ? *d : lo16;
                hi16 = *d > hi16 ? *d : hi16;
            }
        }
        if (n15 < 64u && T15::flag(Meter<T15>::capture_flag)) {
            if (const auto d = Meter<T15>::interval()) {
                c15 += *d;
                ++n15;
                lo15 = *d < lo15 ? *d : lo15;
                hi15 = *d > hi15 ? *d : hi15;
            }
        }
    }
    const bool over = T16::flag(T16::overcapture_flag(0)) || T15::flag(T15::overcapture_flag(0));
    T16::release();
    T15::release();
    const int32_t p16 = ppm_of(c16, 512), p15 = ppm_of(c15, 512);
    const int32_t dc = static_cast<int32_t>(c16) - static_cast<int32_t>(c15);
    print(serial, "  512 LSE periods: TIM16 ", static_cast<uint32_t>(c16), " counts (", p16, " ppm), TIM15 ",
          static_cast<uint32_t>(c15), " counts (", p15, " ppm) against 3906250; difference ", dc, " counts", crlf);
    bench.verdict("both captures ran to 64 intervals", s16 && s15 && n16 == 64u && n15 == 64u);
    bench.verdict("no capture overran (CC1OF clear)", !over);
    // The bound: the platform suite's for a crystal root - two crystals'
    // 50 ppm each - plus the count's ends: each capture is quantized to
    // one count, and a sum of intervals telescopes to its first and last,
    // two counts of 3.9 million (0.5 ppm); 110 ppm.
    bench.verdict("HCLK against the LSE through TIM16 within 110 ppm", p16 >= -110 && p16 <= 110);
    bench.verdict("HCLK against the LSE through TIM15 within 110 ppm", p15 >= -110 && p15 <= 110);
    // THE AGREEMENT BOUND, from the run itself. Each sum telescopes to its
    // last capture less its first, so dc = (end16 - end15) - (start16 -
    // start15): two terms, each the distance between the edges the two
    // witnesses ended (or began) on. Their windows can lie up to seven LSE
    // periods apart (each prescaler counts from its own enable; 512 is a
    // multiple of 8, so the offset is the same k <= 7 at both ends), and each
    // term is then k periods measured between two captured edges - the same
    // kind of quantity as one of the run's intervals of eight periods, with
    // fewer periods for the crystal's phase to wander over. So each term
    // departs from its expected k periods by no more than an interval
    // departs from the mean, at most the larger witness's spread S (longest
    // less shortest interval), which holds both captures' quantization and
    // both edges' jitter; the two expected values cancel. |dc| <= 2 S, plus
    // one count for the crystal's period drifting over the 15.6 ms (a
    // tenth of a ppm would be 0.4 counts). The edge-to-edge jitter of a
    // 32 kHz oscillator is several ns, one count is 4 ns: it is measured,
    // not assumed.
    const uint32_t spread = (hi16 - lo16) > (hi15 - lo15) ? (hi16 - lo16) : (hi15 - lo15);
    const int32_t agree = static_cast<int32_t>(2u * spread + 1u);
    print(serial, "  the intervals' spread: TIM16 ", hi16 - lo16, ", TIM15 ", hi15 - lo15, " counts; the agreement bound ",
          agree, " counts", crlf);
    bench.verdict("the two witnesses agree within twice the run's spread of an interval and a count",
                  n16 == 64u && n15 == 64u && dc >= -agree && dc <= agree);

    // The LSI through TIM16's TI1 code 1: four periods per capture (eight
    // would overflow 16 bits below 30.5 kHz), 64 intervals.
    if (lsi_started && wait_until<Ruler>([] { return Rcc::lsi_ready(); }, 1'000)) {   // tSU(LSI) 130 us at most
        T16::init();
        (void)T16::input_select(0, TimInput::tim16_lsi);
        (void)Meter<T16>::setup(0, 0, TimCapturePolarity::rising, TimCapturePrescaler::every4);
        bool okl = false;
        const uint64_t cl = sum_intervals<Meter<T16>>(64, okl);
        T16::release();
        const uint32_t lsi_hz = cl == 0u ? 0u : static_cast<uint32_t>(static_cast<uint64_t>(SysClock::hz) * 256u / cl);
        print(serial, "  the LSI: 256 periods in ", static_cast<uint32_t>(cl), " counts, ", lsi_hz, " Hz", crlf);
        // DS14258 table 47: 29.76 .. 33.6 kHz over the temperature and supply range.
        bench.verdict("the LSI inside DS14258's 29.76 .. 33.6 kHz", okl && lsi_hz >= 29'760u && lsi_hz <= 33'600u);
    } else {
        bench.skip("the LSI did not start");
    }
#else
    // No TIM16 on this part (DS14540): TIM15's TI1 = the LSE (code 4) is the
    // one witness, every eighth rising edge, 64 intervals, 512 LSE periods;
    // the bound is the two-witness run's (below, there).
    T15::init();
    (void)T15::input_select(0, TimInput::tim15_lse);
    const bool s15 = Meter<T15>::setup(0, 0, TimCapturePolarity::rising, TimCapturePrescaler::every8);
    bool ok15 = false;
    const uint64_t c15 = sum_intervals<Meter<T15>>(64, ok15);
    const bool over = T15::flag(T15::overcapture_flag(0));
    T15::release();
    const int32_t p15 = ppm_of(c15, 512);
    print(serial, "  512 LSE periods: TIM15 ", static_cast<uint32_t>(c15), " counts (", p15,
          " ppm) against 3906250; TIM16 and the LSI's reading: compiled out, no TIM16 on this part", crlf);
    bench.verdict("the capture ran to 64 intervals", s15 && ok15);
    bench.verdict("no capture overran (CC1OF clear)", !over);
    // The two-witness run's bound: the two crystals at 50 ppm each,
    // 2 x 50 = 100 ppm, plus the count's two ends, 2 / 3906250 = 0.5 ppm;
    // 110 ppm, as there.
    bench.verdict("HCLK against the LSE through TIM15 within 110 ppm", p15 >= -110 && p15 <= 110);
#endif
}

// =============================================================================
// c - a PWM read back through another timer's view of its pad
// =============================================================================
void tc_pwm_readback() {
    T2::init();
    T15::init();
    TimPad<tim2_ch1>::claim();
    using Wave = TimPwm<T2, 0, 999>;
    const bool w = Wave::setup(0);
    Wave::duty(250);
    (void)T15::input_select(0, TimInput::tim15_tim2_ch1);
    const bool m = TimPeriodMeter<T15>::setup(0);
    settle_us(50);   // a dozen periods of 4 us
    T15::clear_flags(TimPeriodMeter<T15>::period_flag | TimPeriodMeter<T15>::width_flag);
    (void)wait_until<Ruler>([] { return T15::flag(TimPeriodMeter<T15>::width_flag); }, 20);   // five periods of 4 us
    const uint32_t period = TimPeriodMeter<T15>::period_ticks();
    const uint32_t width = TimPeriodMeter<T15>::width_ticks();
    print(serial, "  TIM2's PWM on PA0 (ARR 999, CCR 250) through TIM15's TI1 = TIM2_CH1: period ", period,
          ", width ", width, " counts", crlf);
    bench.verdict("both timers set up", w && m);
    // Both timers count the same HCLK, so the counts are whole. The
    // slave controller's reset reaches the counter through TI1's
    // resynchronizer (43.3.30, reset mode: "the delay between the rising
    // edge on TI1 and the actual reset of the counter is due to the
    // resynchronization circuit"), two timer clocks at a prescaler of 0, and
    // every capture is counted from that late reset: both readings 2 short,
    // one count of edge phase allowed.
    bench.verdict("period 1000 - 2 counts (+-1)", period >= 997u && period <= 999u);
    bench.verdict("width 250 - 2 counts (+-1)", width >= 247u && width <= 249u);
    T15::release();
    T2::release();
    TimPad<tim2_ch1>::release();
}

// =============================================================================
// d - the internal triggers
// =============================================================================
void td_triggers() {
    console_drain();
    T2::init();
    T3::init();
    T5::init();
    // TIM3 counts TIM2's updates (ITR1, TRGO = update); TIM5, 32 bits,
    // counts HCLK while TIM2's OC1REF is high (ITR1, gated) - one TRGO, so
    // the two halves run one after the other. The slave first: 43.6.2's
    // note, its clock running before the master sends.
    const bool ec = TimEventCounter<T3>::setup(TimTrigger::itr1);
    (void)T2::configure({.prescaler = 0, .period = 999});
    (void)T2::master(TimMasterMode::update);
    const uint32_t t0 = CycleCounter::now();
    T2::enable(true);
    while (CycleCounter::now() - t0 < 1'000'000u) {
    }
    T2::enable(false);
    const uint32_t updates = TimEventCounter<T3>::count();
    (void)T2::configure({.prescaler = 0, .period = 999});
    (void)T2::output_channel(0, {.mode = TimOutputMode::pwm1, .compare = 250, .enable = false});
    T2::update();   // the preloaded compare into its shadow before the first period
    (void)T2::master(TimMasterMode::oc1ref);
    const bool gc = TimGatedCounter<T5>::setup(TimTrigger::itr1);
    const uint32_t g0 = CycleCounter::now();
    T2::enable(true);
    while (CycleCounter::now() - g0 < 1'000'000u) {
    }
    T2::enable(false);
    T5::enable(false);
    const uint32_t high = TimGatedCounter<T5>::count();
    print(serial, "  over 1,000,000 cycles: TIM3 counted ", updates, " TIM2 updates; TIM5 counted ", high,
          " cycles of TIM2's OC1REF high (CCR 250 of 1000)", crlf);
    bench.verdict("both slaves set up", ec && gc);
    // A window of exactly 1000 periods, opened and closed at any phase: one
    // update more or less.
    bench.verdict("TIM3 counted 1000 updates (+-1)", updates >= 999u && updates <= 1001u);
    // 1000 periods of 250 high counts, the window's end cutting at most one
    // high time, and TIM5 stopped a few cycles after TIM2 (OC1REF holds its
    // level when TIM2 stops): 250000 -250 .. +250.
    bench.verdict("TIM5 counted 250000 high cycles (+-250)", high >= 249'750u && high <= 250'250u);
    T5::release();
    T3::release();
    T2::release();
}

// =============================================================================
// e - dithering
// =============================================================================

/// The gated count of TIM2's OC1REF high over `periods` TIM2 periods. PWM
/// mode 2: OC1REF is high from CNT = CCR to the end of the period and LOW
/// right after an update, where the poll stops the counter - so the count
/// ends on a low level and is exact.
uint32_t gated_high_over(uint32_t periods) {
    T5::set_count(0);
    T2::set_count(0);
    T2::clear_flags(T2::update_flag);
    uint32_t seen = 0;
    T2::enable(true);
    while (seen < periods) {
        if (T2::flag(T2::update_flag)) {
            T2::clear_flags(T2::update_flag);
            ++seen;
        }
    }
    T2::enable(false);
    return TimGatedCounter<T5>::count();
}

void te_dither() {
    console_drain();
    T2::init();
    T5::init();
    // ARR 999 + 0/16 (period 1000 counts), CCR 300 + f/16 in PWM mode 2:
    // OC1REF high while CNT >= CCR, 700 counts a period less f/16 on
    // average over sixteen periods (43.3.13, "Dithering mode": the compare
    // is one count later in f of every sixteen periods).
    const bool cfg = T2::configure({.prescaler = 0, .period = 999u << 4, .dithering = true});
    (void)T2::output_channel(0, {.mode = TimOutputMode::pwm2, .compare = (300u << 4) | 0u, .enable = false});
    T2::update();   // the compare's shadow loaded before the first period
    (void)T2::master(TimMasterMode::oc1ref);
    (void)TimGatedCounter<T5>::setup(TimTrigger::itr1);
    uint32_t plain = 0, dithered = 0;
    {
        InterruptGuard guard;   // the poll must see every update: 1000 cycles apart
        plain = gated_high_over(1600);
        (void)T2::set_compare(0, (300u << 4) | 5u);
        T2::update();
        dithered = gated_high_over(1600);
    }
    T5::release();
    T2::release();
    print(serial, "  1600 periods, PWM mode 2: CCR 300+0/16 high ", plain, " cycles, CCR 300+5/16 high ", dithered,
          " cycles", crlf);
    bench.verdict("the dithered configuration is accepted", cfg);
    // 1600 periods are 100 whole patterns of sixteen: 700 counts high each,
    // 1120000; 5/16 fewer each, 500 fewer. Each high pulse reaches TIM5
    // through the ITR's resynchronizer at both of its edges alike, and the
    // count starts and ends on a low level: exact but for one count of
    // phase at each end, +-2.
    bench.verdict("no fraction: 1120000 high cycles (+-2)", plain >= 1'119'998u && plain <= 1'120'002u);
    bench.verdict("five sixteenths: 1119500 high cycles (+-2)", dithered >= 1'119'498u && dithered <= 1'119'502u);
}

// =============================================================================
// f - the encoder
// =============================================================================

/// One quadrature step on a timer whose channels 1 and 2 are forced
/// outputs: (a, b) the new levels.
template <class T>
void drive_ab(bool a, bool b) {
    (void)T::output_mode(0, a ? TimOutputMode::force_active : TimOutputMode::force_inactive);
    (void)T::output_mode(1, b ? TimOutputMode::force_active : TimOutputMode::force_inactive);
    settle_us(2);
}

/// `cycles` quadrature cycles from AB = 00, forward (A leads: 00, 10, 11,
/// 01, 00) or back (00, 01, 11, 10, 00).
template <class T>
void quadrature(uint32_t cycles, bool forward) {
    constexpr bool a_of[4] = {false, true, true, false};
    constexpr bool b_of[4] = {false, false, true, true};
    for (uint32_t c = 0; c < cycles; ++c) {
        for (uint32_t s = 1; s <= 4u; ++s) {
            const uint32_t k = forward ? (s % 4u) : ((4u - s) % 4u);
            drive_ab<T>(a_of[k], b_of[k]);
        }
    }
}

void tf_encoder() {
    T3::init();
    TimPad<tim3_ch1>::claim();
    TimPad<tim3_ch2>::claim();
    const bool enc = TimEncoder<T3>::setup({.mode = TimSlaveMode::encoder3});
    // First, a GPIO output on the same pads: MODER output, the AF nibble
    // still 2.
    Pin<'A', 6>::output(false);
    Pin<'A', 7>::output(false);
    T3::set_count(1000);
    for (int i = 0; i < 4; ++i) {
        Pin<'A', 6>::set();
        settle_us(2);
        Pin<'A', 7>::set();
        settle_us(2);
        Pin<'A', 6>::clear();
        settle_us(2);
        Pin<'A', 7>::clear();
        settle_us(2);
    }
    const uint32_t gpio_count = T3::count();
    print(serial, "  four quadrature cycles from GPIO outputs on PA6/PA7: the count moved from 1000 to ", gpio_count,
          crlf);
    // Then the timer's own forced outputs on the pads, in alternate mode.
    TimPad<tim3_ch1>::claim();
    TimPad<tim3_ch2>::claim();
    (void)T3::output_channel(0, {.mode = TimOutputMode::force_inactive, .preload = false});
    (void)T3::output_channel(1, {.mode = TimOutputMode::force_inactive, .preload = false});
    settle_us(2);
    T3::set_count(1000);
    T3::clear_flags(T3::direction_flag);
    quadrature<T3>(10, true);
    const uint32_t fwd = T3::count();
    const bool reversing_fwd = TimEncoder<T3>::reversing();
    quadrature<T3>(10, false);
    const uint32_t back = T3::count();
    const bool reversing_back = TimEncoder<T3>::reversing();
    const bool dirf = T3::flag(T3::direction_flag);
    print(serial, "  ten cycles forward: 1000 -> ", fwd, ", ten back: -> ", back, crlf);
    bench.verdict("encoder mode 3 set up", enc);
    bench.verdict("forward: 40 counts (x4), one way", fwd == 1040u || fwd == 960u);
    bench.verdict("back: the same 40 the other way, home again", back == 1000u);
    bench.verdict("DIR follows the motion, and DIRF saw the change", reversing_fwd != reversing_back && dirf);
    T3::release();
    TimPad<tim3_ch1>::release();
    TimPad<tim3_ch2>::release();
}

// =============================================================================
// g - the encoder's index
// =============================================================================
/// Step a forced-output encoder on T from quadrature state `from` to
/// `to` going forward (states 0: AB = 00, 1: 10, 2: 11, 3: 01).
template <class T>
uint8_t step_to(uint8_t from, uint8_t to) {
    constexpr bool a_of[4] = {false, true, true, false};
    constexpr bool b_of[4] = {false, false, true, true};
    while (from != to) {
        from = static_cast<uint8_t>((from + 1u) % 4u);
        drive_ab<T>(a_of[from], b_of[from]);
    }
    return from;
}

void tg_index() {
    using Index = Pin<'A', 4>;   // TIM5_ETR (AF2), read by TIM2 through ETRSEL code 11
    T2::init();
    TimPad<tim2_ch1>::claim();
    TimPad<tim2_ch2>::claim();
    const bool enc = TimEncoder<T2>::setup({.mode = TimSlaveMode::encoder3});
    (void)T2::output_channel(0, {.mode = TimOutputMode::force_inactive, .preload = false});
    (void)T2::output_channel(1, {.mode = TimOutputMode::force_inactive, .preload = false});
    // The index is ETRF; ETR is the TIM5_ETR pad, an input in AF2 walked
    // between the rails by its own pull (a GPIO output does not reach a
    // timer's input, letter f).
    Index::function(PinFunction::af2, {.pull = PinPull::down});
    const bool etr = T2::external_trigger_select(TimEtrSource::tim2_tim5_etr) && T2::external_trigger({});
    settle_us(10);
    uint8_t state = 0;   // AB = 00 after the forced outputs
    // The index acts at the encoder's transition INTO the state IPOS names
    // (43.3.25, figures 474..476): up-counting, the counter is reset there.
    (void)T2::index({.position = 0});
    state = step_to<T2>(state, 3);   // AB = 01, one step before 00
    T2::set_count(1234);
    T2::clear_flags(T2::index_flag);
    Index::pull(PinPull::up);
    settle_us(10);
    state = step_to<T2>(state, 0);   // into AB = 00 with the index high
    const uint32_t at00 = T2::count();
    const bool idx = T2::flag(T2::index_flag);
    Index::pull(PinPull::down);
    settle_us(10);
    // A whole cycle with the index low: no reset, four counts.
    T2::set_count(1234);
    state = step_to<T2>(state, 3);
    state = step_to<T2>(state, 0);
    const uint32_t cycle_low = T2::count();
    // IPOS = 11 and the index high on the way into 00: not its state.
    (void)T2::index({.position = 3});
    state = step_to<T2>(state, 3);
    T2::set_count(1234);
    Index::pull(PinPull::up);
    settle_us(10);
    state = step_to<T2>(state, 0);
    const uint32_t at00_ipos11 = T2::count();
    // ... and on the way into 11, its state.
    state = step_to<T2>(state, 1);
    T2::set_count(1234);
    state = step_to<T2>(state, 2);
    const uint32_t at11_ipos11 = T2::count();
    Index::pull(PinPull::down);
    print(serial, "  IPOS 00, index high into AB = 00: 1234 -> ", at00, " (IDXF ", idx ? "set" : "clear",
          "); a cycle with the index low: 1234 -> ", cycle_low, crlf);
    print(serial, "  IPOS 11, index high into AB = 00: 1234 -> ", at00_ipos11, "; into AB = 11: 1234 -> ", at11_ipos11,
          crlf);
    bench.verdict("encoder and index set up", enc && etr);
    bench.verdict("the index resets the counter entering the state IPOS names, IDXF set", at00 == 0u && idx);
    bench.verdict("with the index low a cycle counts its four edges", cycle_low == 1238u);
    bench.verdict("IPOS 11: no reset entering 00, the step counted", at00_ipos11 == 1235u);
    bench.verdict("IPOS 11: the reset entering 11", at11_ipos11 == 0u);
    T2::release();
    TimPad<tim2_ch1>::release();
    TimPad<tim2_ch2>::release();
    Index::release();
}

// =============================================================================
// h - the complementary pair and its asymmetric dead time; the break
// =============================================================================
void th_deadtime() {
    console_drain();
    T1::init();
    TimPad<tim1_ch1>::claim(PinSpeed::high);
    TimPad<tim1_ch1n>::claim(PinSpeed::high);
    stamp_line<Line7>(true);
    stamp_line<Line8>(true);
    stamp_lines(true);
    // tDTS = 4 timer clocks (CKD /4): 125 ticks rising (code 125, 500
    // cycles), 375 ticks falling (code 0xCF = (32 + 15) x 8 = 376 ticks,
    // 1504 cycles). The PWM: a 1 MHz count, 1000 counts a period, half high.
    const uint8_t rise_code = tim_dead_time_code(125);
    const uint8_t fall_code = tim_dead_time_code(375);
    using Pair = TimPairPwm<T1, 0, 999>;
    const bool ok = Pair::setup(249, rise_code, fall_code, TimClockDivision::div4);
    Pair::duty(500);
    spin_nops(500'000);   // two periods to settle
    edge_count = 0;
    spin_nops(750'000);   // three periods of edges logged
    stamp_lines(false);
    // In each period: CH1N falls at the reference's rise and CH1 rises the
    // rising dead time later; CH1 falls at the reference's fall and CH1N
    // rises the falling dead time later.
    uint32_t i = 0;
    uint32_t dt_rise = 0, dt_fall = 0;
    const auto f7 = find_edge(7, false, i);
    const auto r8 = find_edge(8, true, i);
    const auto f8 = find_edge(8, false, i);
    const auto r7 = find_edge(7, true, i);
    if (f7 && r8 && f8 && r7) {
        dt_rise = *r8 - *f7;
        dt_fall = *r7 - *f8;
    }
    print(serial, "  dead time codes ", hex(rise_code), "/", hex(fall_code), " (", tim_dead_time_ticks(rise_code),
          "/", tim_dead_time_ticks(fall_code), " ticks of 4 cycles): measured rising ", dt_rise, ", falling ", dt_fall,
          " cycles", crlf);
    bench.verdict("the pair set up with an asymmetric dead time (DTR2.DTAE)",
                  ok && T1::dead_time_falling_code() == fall_code);
    // Both edges timestamped by EXTI handlers of the same shape, entered
    // from a NOP every time, whose entry is a constant 27 cycles
    // (test_stm32h5_exti's letter l): the difference is the dead time to
    // within the edges' synchronization, 4 cycles.
    bench.verdict("rising dead time 500 cycles (+-4)", dt_rise >= 496u && dt_rise <= 504u);
    bench.verdict("falling dead time 1504 cycles (+-4)", dt_fall >= 1500u && dt_fall <= 1508u);
    T1::clear_flags(T1::break_flag);
    const bool sw = T1::break_event();
    settle_us(1);
    bench.verdict("a software break clears MOE and raises BIF", sw && !T1::main_output() && T1::flag(T1::break_flag));
    stamp_line<Line7>(false);
    stamp_line<Line8>(false);
    T1::release();
    TimPad<tim1_ch1>::release();
    TimPad<tim1_ch1n>::release();
}

// =============================================================================
// o - one pulse
// =============================================================================
void to_one_pulse() {
    console_drain();
    T2::init();
    TimPad<tim2_ch1>::claim(PinSpeed::high);
    stamp_line<Line0>(true);
    stamp_lines(true);
    using Shot = TimOnePulse<T2, 0>;
    const bool ok = Shot::setup(0, 2'500, 5'000);
    // One software edge first: the handler's path into the instruction
    // cache, so the measured edges find it warm (a cold handler enters up
    // to 8 cycles later - one line refilled from the flash at 5 wait
    // states - which test_stm32h5_exti's letter l sees on its first edge).
    (void)Line0::trigger();
    spin_nops(1'000);
    // One pulse first, its edges discarded: fire()'s own lines into the
    // instruction cache, so the measured call finds them warm (a cold line
    // costs up to 8 cycles, the line above).
    Shot::fire();
    spin_nops(20'000);
    const bool warmed = !Shot::busy();
    edge_count = 0;
    const uint32_t t0 = CycleCounter::now();
    Shot::fire();
    spin_nops(20'000);   // 80 us: the 30 us pulse and its edges
    const bool stopped = !Shot::busy();
    stamp_lines(false);
    stamp_line<Line0>(false);
    uint32_t i = 0;
    const auto rise = find_edge(0, true, i);
    const auto fall = find_edge(0, false, i);
    const uint32_t edges = edge_count;
    const uint32_t delay = rise ? *rise - t0 : 0u;
    const uint32_t width = (rise && fall) ? *fall - *rise : 0u;
    print(serial, "  fire() to the rising edge ", delay, " cycles (27 of them the EXTI's entry), width ", width,
          " cycles", crlf);
    bench.verdict("the pulse armed, two edges, and the counter stopped itself", ok && warmed && stopped && edges == 2u);
    // The width: rise at CNT = 2500, fall at the update after CNT = 7499,
    // 5000 counts; both edges stamped the same way: +-2.
    bench.verdict("width 5000 cycles (+-2)", width >= 4'998u && width <= 5'002u);
    // The delay. At least the 2500 counts of a counter on the 250 MHz PCLK1
    // that cannot start before CEN is stored, and the EXTI handler's entry,
    // a constant 27 cycles from a NOP (test_stm32h5_exti's letter l): 2527.
    // At most that, plus the counter starting one clock after CEN (43.6.1),
    // plus fire() from the cycle counter's read to CEN's store - warm, as
    // stm32h5/usb.hpp's cost model counts a path: at most eight
    // instructions (the counter's read, two base addresses, CNT's store,
    // CR1's load, the OR, CR1's store and one more) at two cycles each, 16,
    // two literal loads at two more, 4, and three accesses to TIM2 at four
    // HCLK and two PCLK1 cycles each, 18 (every bus at the system clock,
    // stm32h5/clock.hpp) - 38 - plus the edge's synchronization into the
    // EXTI, 4 cycles (letter h's edges): 2527 + 1 + 38 + 4 = 2570.
    bench.verdict("delay 2500 counts plus the entry (2527 .. 2570 cycles)", delay >= 2'527u && delay <= 2'570u);
    T2::release();
    TimPad<tim2_ch1>::release();
}

// =============================================================================
// p - a periodic interrupt and its cost
// =============================================================================
/// Letter p on timer T: 10 kHz for 100 ms, the entries and the cycles of the
/// handler's body. `name` suffixes the verdicts (empty for TIM6).
template <class T>
void periodic_on(const char* label, const char* name) {
    console_drain();
    T::init();
    t6_entries = 0;
    t6_cycles = 0;
    Nvic::clear_pending(T::irq());
    Nvic::enable(T::irq());
    // 250 MHz / 250 = 1 MHz, 100 counts: 10 kHz.
    const bool ok = TimPeriodicTick<T>::setup(249, 99);
    const uint32_t t0 = CycleCounter::now();
    while (CycleCounter::now() - t0 < 25'000'000u) {
    }
    TimPeriodicTick<T>::stop();
    Nvic::disable(T::irq());
    const uint32_t n = t6_entries;
    const uint32_t per = n == 0u ? 0u : t6_cycles / n;
    T::release();
    print(serial, "  ", label, " at 10 kHz: ", n, " interrupts in 100 ms, ", per, " cycles in the handler's body each",
          crlf);
    bench.verdict("the timer set up", name, ok);
    // A 100 ms window at any phase of a 100 us period: 1000 +-1.
    bench.verdict("1000 interrupts in 100 ms (+-1)", name, n >= 999u && n <= 1001u);
    // isr(): DIER and SR loaded, SR stored - three peripheral accesses on
    // the timer's APB (APB1 or APB2, both at the core's clock) and a few
    // instructions; the timing stamps add their own two DWT reads. Under 40
    // cycles.
    bench.verdict("the handler's body is a few accesses (< 40 cycles)", name, per != 0u && per < 40u);
}

void tp_periodic() {
    periodic_on<T6>("TIM6", "");
    // The timers no other letter drives, the same tick each: their gates,
    // resets, base addresses and interrupt lines (TIM8's update line) on the
    // silicon. Every one counts HCLK (fact 5), so the arithmetic is TIM6's.
    periodic_on<Tim<4>>("TIM4", " (TIM4)");
    periodic_on<Tim<7>>("TIM7", " (TIM7)");
    periodic_on<Tim<8>>("TIM8", " (TIM8)");
    periodic_on<Tim<12>>("TIM12", " (TIM12)");
#if defined(TIM13_BASE)
    periodic_on<Tim<13>>("TIM13", " (TIM13)");
    periodic_on<Tim<14>>("TIM14", " (TIM14)");
    periodic_on<Tim<17>>("TIM17", " (TIM17)");
#else
    print(serial, "  TIM13, TIM14 and TIM17: compiled out, not on this part", crlf);
#endif
}

void banner() {
    print(serial, crlf, "test_stm32h5_tim - the STM32H5's timers: the reserve, the LSE through TISEL, a PWM read "
          "back, internal triggers, dithering, the encoder and its index, dead time, one pulse, a periodic tick", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void EXTI0_IRQHandler() {
    const uint32_t t = brio::CycleCounter::now();
    log_edges(t, 0, brio::Exti::isr(Line0::mask));
}
extern "C" void EXTI7_IRQHandler() {
    const uint32_t t = brio::CycleCounter::now();
    log_edges(t, 7, brio::Exti::isr(Line7::mask));
}
extern "C" void EXTI8_IRQHandler() {
    const uint32_t t = brio::CycleCounter::now();
    log_edges(t, 8, brio::Exti::isr(Line8::mask));
}
/// Letter p's vector body on timer T: the timer's isr() timed and counted.
template <class T>
[[gnu::always_inline]] inline void periodic_glue() {
    const uint32_t t0 = brio::CycleCounter::now();
    (void)T::isr();
    t6_cycles = t6_cycles + (brio::CycleCounter::now() - t0);
    t6_entries = t6_entries + 1u;
}
extern "C" void TIM6_IRQHandler() { periodic_glue<T6>(); }
extern "C" void TIM4_IRQHandler() { periodic_glue<brio::Tim<4>>(); }
extern "C" void TIM7_IRQHandler() { periodic_glue<brio::Tim<7>>(); }
extern "C" void TIM8_UP_IRQHandler() { periodic_glue<brio::Tim<8>>(); }
extern "C" void TIM12_IRQHandler() { periodic_glue<brio::Tim<12>>(); }
#if defined(TIM13_BASE)
extern "C" void TIM13_IRQHandler() { periodic_glue<brio::Tim<13>>(); }
extern "C" void TIM14_IRQHandler() { periodic_glue<brio::Tim<14>>(); }
extern "C" void TIM17_IRQHandler() { periodic_glue<brio::Tim<17>>(); }
#endif
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool lse = brio::Rcc::lse_enable(brio::LseDrive::medium_high);
    brio::Rcc::lsi_enable(true);
    lsi_started = true;
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the reserve against the silicon", ta_reserve);
    bench.letter('b', "the LSE and the LSI through TISEL", tb_lse);
    bench.letter('c', "a PWM on PA0 read back through TIM15's view of the pad", tc_pwm_readback);
    bench.letter('d', "the internal triggers: an event counter and a gated counter", td_triggers);
    bench.letter('e', "dithering: sixteenths of a count found in a gated count", te_dither);
    bench.letter('f', "the encoder on its own forced outputs", tf_encoder);
    bench.letter('g', "the encoder's index on a pull-walked ETR pad", tg_index);
    bench.letter('h', "the complementary pair: asymmetric dead time, the break", th_deadtime);
    bench.letter('o', "one pulse: delay and width", to_one_pulse);
    bench.letter('p', "a periodic interrupt: count and cost", tp_periodic);

    if (serial_ok) {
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
