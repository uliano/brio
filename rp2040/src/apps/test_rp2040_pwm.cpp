// test_rp2040_pwm - the reference bench suite for the RP2040's PWM
// block (rp2040/pwm.hpp over datasheet 4.5): the slices wireless (the
// arithmetic, the lockstep start, the phase nudges, the wrap as a tick
// and as a DMA pace), and on two wires between the chip's own slices
// (an output of one slice into the B input of another: the frequency
// and the duty measured by the block itself), the pair with its dead
// time, the divider ladder, util/rgb_lamp.hpp over three outputs.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// TWO WIRES BETWEEN THE CHIP'S OWN PADS, which this desk does NOT
// carry: the board is wired to its desk partner (docs/boards/
// weact-rp2040.md) and every self-link is retired, so letters c..h run
// BY NAME ONLY, outside z, and decline with that reason when the wire is
// missing. Fitted, the wires are
//
//   GP13 (slice 6 B, an output)  ->  GP15 (slice 7 B, an INPUT)
//   GP17 (slice 0 B, an output)  ->  GP9  (slice 4 B, an INPUT)
//
// - no pad the pair uses. Only a B pin is a PWM input (table 515), which
// is why both wires end on an odd GPIO. The measuring slice counts the
// edges of the wire (the frequency) or the divided clock while the wire
// is high (the duty) over a window the system timer times.
//
// THE RULER IS THE SYSTEM TIMER (rp2040/timer.hpp).
//
// What is exercised, letter by letter:
//   a  the block, WIRELESS: table 515 as the driver states it, the
//      period arithmetic and the chooser, the reset state, a
//      configuration read back, the counter running and stopped, two
//      slices started in lockstep by the global enable, the phase
//      nudged one count forward and back, the forced interrupt
//   b  THE WRAP AS A TICK, wireless: a slice's wrap interrupt counted
//      against the timer at 1 kHz and 100 kHz; THE DMA PACED BY THE
//      WRAP: a 64-word level table streamed into CC, one per period
//   c  THE WIRE 6B -> 7B: the frequency at 1 kHz, 100 kHz and 1 MHz
//      counted by edges; the duty at 0, 25, 50, 75 and 100 % counted by
//      level - the two ends glitch-free
//   d  phase-correct mode halving the frequency, the inverted output
//      complementing the duty, a level change taken at the wrap
//   e  THE PAIR: 6A and 6B with a dead time of 100 counts, B measured
//      on the wire in both modes
//   f  THE SECOND WIRE 0B -> 4B: another slice measured, and the two
//      outputs started in lockstep
//   g  THE DIVIDER LADDER on the wire: one, two and a half, ten, the
//      top of the range and 256, each frequency within one per cent
//   h  THE LAMP: util/rgb_lamp.hpp over three outputs, two of them
//      measured on the wires
//   i  WIRELESS, three solved or counted paths: PwmPeriodicTick at
//      1 kHz past 65536 counts (the divider solved for TOP 0xFFFF, 984
//      Hz) counted on its wrap against the timer; PwmOutput::setup_hz
//      PHASE-CORRECT at 1 kHz, its edges counted on its own pad's input
//      and its wraps; PwmEdgeCounter rising and FALLING on a B pad whose
//      level the pad's own output override walks (no wire: the pad's
//      input buffer reads what the override drives)
//   y  (outside z) THE INSTRUMENTS: the pad sampled through a period
//      for the polarity, the level counter on the same signals, the
//      edges counted against the wraps, the counter read at a growing
//      delay after a start, a nudge and a plain write, a level written
//      mid-period followed on the pad
//
// build: boards = pico,weact2040
// build: monitor_speed = 115200

#include <stdint.h>

#include "rp2040/clock.hpp"
#include "rp2040/dma.hpp"
#include "rp2040/nvic.hpp"
#include "rp2040/pin.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/pwm.hpp"
#include "rp2040/ticker.hpp"
#include "rp2040/timer.hpp"
#include "rp2040/uart.hpp"
#include "util/print.hpp"
#include "util/rgb_lamp.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using SysClock = Clock<ClockSource::pll, 125'000'000>;
constexpr SysClock clock;

constexpr UartPins console_pins{
    .tx = {0, PinFunction::uart},
    .rx = {1, PinFunction::uart},
};
using Serial = Uart<0, console_pins>;
constexpr Serial serial;

TestBench<Serial, 16> bench;

// The outputs under test and the inputs that measure them.
using Out6B = PwmOutput<13, 999>;      // slice 6 B on GP13 -> GP15
using Out0B = PwmOutput<17, 1249>;     // slice 0 B on GP17 -> GP9
using Edges7 = PwmEdgeCounter<15>;     // slice 7 counting GP15's edges
using Level7 = PwmLevelCounter<15>;    // slice 7 counting while GP15 is high
using Edges4 = PwmEdgeCounter<9>;      // slice 4 on GP9
using Level4 = PwmLevelCounter<9>;
using Pair6 = PwmPair<12, 13, 999>;    // slice 6 A on GP12, B on GP13
using Tick3 = PwmPeriodicTick<3>;
using Stream = DmaTxEngine<6, uint32_t>;
// The channel's owner, slice 3's wrap: the DREQ is handed at arm(), so the suite
// makes the claim (docs/design/dma.md, "The ownership rule").
static_assert(dma_claim<DmaSlotId<0, 6>, DmaOwner<DmaPeriph::pwm, 3, DmaSignal::update>>);

volatile uint32_t wraps[8];
volatile uint32_t wrap_entries = 0;
volatile bool stream_done = false;

/// The ruler every wait and span here is read on (util/test_wait.hpp):
/// the system timer's microsecond count (rp2040/timer.hpp): one bus read,
/// legal in any context, which a clk_sys change does not move.
struct Ruler {
    static uint32_t now() { return Timer::now_low(); }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
static_assert(brio::CycleRuler<Ruler>);
void clear_wraps() {
    for (uint8_t i = 0; i < 8u; ++i) {
        wraps[i] = 0;
    }
    wrap_entries = 0;
}

/// The level counter's full-scale over a window: clk_sys / 256 cycles
/// per microsecond, times the window.
constexpr uint32_t level_window_us = 100'000;
constexpr PwmDivider level_div{0, 0};   // 256
constexpr uint32_t level_full = static_cast<uint32_t>((static_cast<uint64_t>(SysClock::hz) / 256u) * level_window_us / 1'000'000u);

/// Edges on `Counter` over `us`: the frequency in Hz.
template <typename Counter>
uint32_t measure_hz(uint32_t us) {
    Counter::restart();
    Counter::run(true);
    brio::spin_us<Ruler>(us);
    Counter::run(false);
    return static_cast<uint32_t>(static_cast<uint64_t>(Counter::count()) * 1'000'000u / us);
}
/// The high fraction on `Counter` over the level window, in per mille.
template <typename Counter>
uint32_t measure_duty_pm() {
    Counter::restart();
    Counter::run(true);
    brio::spin_us<Ruler>(level_window_us);
    Counter::run(false);
    return static_cast<uint32_t>(static_cast<uint64_t>(Counter::count()) * 1000u / level_full);
}
bool within(uint32_t got, uint32_t want, uint32_t per_mille) {
    const uint32_t tol = static_cast<uint32_t>(static_cast<uint64_t>(want) * per_mille / 1000u);
    return got + tol >= want && got <= want + tol;
}

/// Whether a wire is fitted: the output pin driven both ways as a GPIO,
/// the input pin following.
template <uint8_t out_pin, uint8_t in_pin>
bool wire_present() {
    Pin<in_pin>::input(PinPull::none);
    Pin<out_pin>::output(false);
    brio::spin_us<Ruler>(20);
    const bool low = !Pin<in_pin>::read();
    Pin<out_pin>::set();
    brio::spin_us<Ruler>(20);
    const bool high = Pin<in_pin>::read();
    Pin<out_pin>::release();
    Pin<in_pin>::release();
    return low && high;
}
bool wire_6b_7b() {
    if (wire_present<13, 15>()) {
        return true;
    }
    bench.skip("GP13 -> GP15 is not wired - the pair desk carries no self-link (fit the jumper to run this letter)");
    return false;
}
bool wire_0b_4b() {
    if (wire_present<17, 9>()) {
        return true;
    }
    bench.skip("GP17 -> GP9 is not wired - the pair desk carries no self-link (fit the jumper to run this letter)");
    return false;
}

void all_off() {
    Pwm::interrupts(0xFF, false);
    Pwm::stop(0xFF);
    Out6B::release();
    Out0B::release();
    Pin<12>::release();
    Pin<15>::release();
    Pin<9>::release();
}

// =============================================================================
// i - the solved divider, phase-correct, the falling edge (wireless)
// =============================================================================
using OutPc = PwmOutput<12, 999>;   // slice 6 A on GP12, no wire: its own pad read back

/// Rising edges of pin 12's pad input over `us`, the loop polling it.
uint32_t pad_rises(uint32_t us) {
    uint32_t rises = 0;
    bool last = Pin<12>::read();
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < us) {
        const bool now = Pin<12>::read();
        if (now && !last) {
            ++rises;
        }
        last = now;
    }
    return rises;
}

/// GP15 (slice 7 B) as an edge counter's input, its level walked by the
/// pad's own output override: from low, `pulses` high-low pulses, then
/// high - `pulses` + 1 rising edges and `pulses` falling ones. Each
/// level held 2 us (250 clk_sys cycles, far past the input's two-cycle
/// synchronizer).
uint16_t walk_edges(bool falling, uint16_t pulses) {
    (void)Edges7::setup(falling);
    Gpio::out_override(15, PinOverride::low);
    Gpio::oe_override(15, PinOeOverride::enable);
    brio::spin_us<Ruler>(5);
    Edges7::restart();
    Edges7::run(true);
    for (uint16_t i = 0; i < pulses; ++i) {
        Gpio::out_override(15, PinOverride::high);
        brio::spin_us<Ruler>(2);
        Gpio::out_override(15, PinOverride::low);
        brio::spin_us<Ruler>(2);
    }
    Gpio::out_override(15, PinOverride::high);
    brio::spin_us<Ruler>(5);
    Edges7::run(false);
    const uint16_t n = Edges7::count();
    Gpio::oe_override(15, PinOeOverride::pass);
    Gpio::out_override(15, PinOverride::pass);
    Edges7::release();
    return n;
}

void ti_solved() {
    all_off();
    // The solved divider: 1 kHz needs 125 000 counts, past TOP's 65536,
    // so setup_hz solves the divider for TOP 0xFFFF - 31/16, 984.4 Hz
    // (the static_asserts pin the arithmetic). Over 500 ms: 492.2 wraps,
    // the window's quantization one either way.
    clear_wraps();
    const bool tick_ok = Tick3::setup_hz(clock, 1000);
    const uint32_t t0 = Ruler::now();
    brio::spin_us<Ruler>(500'000);
    const uint32_t n = wraps[3];
    const uint32_t took = Ruler::now() - t0;
    Tick3::stop();
    print(serial, "  setup_hz(1000) on a tick: TOP ", Tick3::Slice::top(), ", divider ", Tick3::Slice::config().divider.sixteenths(),
          "/16; ", n, " wraps in ", took, " us (984.4 Hz: 492.2 expected)", crlf);
    bench.verdict("PwmPeriodicTick::setup_hz past 65536 counts: TOP 0xFFFF, the divider solved to 31/16, 491..493 wraps in "
                  "500 ms (984.4 Hz, one either way)",
                  tick_ok && Tick3::Slice::top() == 0xFFFFu && Tick3::Slice::config().divider.sixteenths() == 31u && n >= 491u &&
                      n <= 493u);

    // Phase-correct at the solved divider: 1 kHz on TOP 999 wants 2000
    // counts a period, the divider 62.5 (1000/16). Its pad read back:
    // 200 rising edges in 200 ms, one either way; its wraps the same
    // (in phase-correct the wrap is once a period, 4.5.2.1).
    const bool pc_ok = OutPc::setup_hz(clock, 1000, true);
    OutPc::duty(500);
    PwmSlice<6>::clear_pending();
    PwmSlice<6>::interrupt(true);
    clear_wraps();
    const uint32_t rises = pad_rises(200'000);
    const uint32_t pc_wraps = wraps[6];
    PwmSlice<6>::interrupt(false);
    const PwmSliceConfig pc = PwmSlice<6>::config();
    OutPc::release();
    Pin<12>::release();
    print(serial, "  setup_hz(1000) phase-correct on TOP 999: divider ", pc.divider.sixteenths(), "/16, phase_correct ",
          pc.phase_correct, "; the pad's own input: ", rises, " rising edges in 200 ms, ", pc_wraps, " wraps", crlf);
    bench.verdict("pwm_config_for phase-correct: the divider solved to 62.5 for TOP 999, the pad toggling at 1 kHz (199..201 "
                  "rises in 200 ms) and the slice wrapping once a period",
                  pc_ok && pc.phase_correct && pc.divider.sixteenths() == 1000u && rises >= 199u && rises <= 201u &&
                      pc_wraps >= 199u && pc_wraps <= 201u);

    // The two edge modes on one walked signal.
    const uint16_t up = walk_edges(false, 100);
    const uint16_t down = walk_edges(true, 100);
    print(serial, "  a level walked by the override, from low: 100 pulses then high - rising mode ", up, ", falling mode ",
          down, crlf);
    bench.verdict("PwmEdgeCounter: 101 rising edges counted in rising mode and 100 falling ones in falling mode, exact",
                  up == 101u && down == 100u);
    all_off();
}

// =============================================================================
// a - the block, wireless
// =============================================================================
void ta_block() {
    bench.verdict("table 515 as the driver states it: GPIO 0 is 0A, 1 is 0B, 13 is 6B, 15 is 7B, 16 is 0A "
                  "again, 29 is 6B; only an odd GPIO is an input",
                  pwm_slice_of(0) == 0u && !pwm_pin_is_b(0) && pwm_pin_is_b(1) && pwm_slice_of(13) == 6u &&
                      pwm_pin_is_b(13) && pwm_slice_of(15) == 7u && pwm_slice_of(16) == 0u && pwm_slice_of(29) == 6u &&
                      pwm_pin_is_b(29));
    const auto khz1 = pwm_config_for(SysClock::hz, 1000);
    const auto hz1 = pwm_config_for(SysClock::hz, 1);
    print(serial, "  at ", SysClock::hz / 1'000'000u, " MHz: TOP 124 at one is ", pwm_output_hz(SysClock::hz, {.top = 124}),
          " Hz; 1 kHz at TOP 65534 wants ", khz1 ? khz1->divider.sixteenths() : 0u, " sixteenths -> ",
          khz1 ? pwm_output_hz(SysClock::hz, *khz1) : 0u, " Hz; the floor is ",
          pwm_output_hz(SysClock::hz, {.divider = {0, 0}}), " Hz; 1 Hz is ", hz1 ? "reachable" : "refused", crlf);
    bench.verdict("the period arithmetic: TOP 124 at one is 1 MHz, 500 kHz phase-correct; 1 kHz at the finest "
                  "TOP is 984 Hz at the nearest divider; the floor is 7 Hz; 1 Hz is refused",
                  pwm_output_hz(SysClock::hz, {.top = 124}) == 1'000'000u &&
                      pwm_output_hz(SysClock::hz, {.top = 124, .phase_correct = true}) == 500'000u && khz1 &&
                      pwm_output_hz(SysClock::hz, *khz1) == 984u && pwm_output_hz(SysClock::hz, {.divider = {0, 0}}) == 7u &&
                      !hz1);
    using S = PwmSlice<3>;
    const bool reset_ok = Pwm::reset();
    print(serial, "  slice 3 after reset: CSR=", hex(S::csr()), " DIV=", hex(S::div()), " TOP=", hex(S::top()), " CC=",
          hex(S::cc()), " CTR=", S::counter(), " EN=", hex(Pwm::running()), crlf);
    bench.verdict("the block's reset state: every slice disabled, the divider at one, TOP 0xFFFF, the levels "
                  "and the counter at zero",
                  reset_ok && S::csr() == 0u && S::div() == 0x10u && S::top() == 0xFFFFu && S::cc() == 0u &&
                      S::counter() == 0u && Pwm::running() == 0u);
    const bool cfg = S::configure({.mode = PwmDivMode::level_high, .divider = {3, 4}, .top = 999, .phase_correct = true,
                                   .invert_b = true});
    const PwmSliceConfig back = S::config();
    S::levels(100, 200);
    bench.verdict("a configuration reads back field by field (level mode, 3 and 4/16, TOP 999, phase-correct, "
                  "B inverted, the levels), and an invalid divider is refused",
                  cfg && back.mode == PwmDivMode::level_high && back.divider == PwmDivider{3, 4} && back.top == 999u &&
                      back.phase_correct && !back.invert_a && back.invert_b && S::level(0) == 100u && S::level(1) == 200u &&
                      !S::configure({.divider = {1, 16}}));
    (void)S::configure({.divider = {2, 0}, .top = 0xFFFF});
    S::counter(0);
    S::enable(true);
    brio::spin_us<Ruler>(100);
    const uint16_t c1 = S::counter();
    S::enable(false);
    const uint16_t c2 = S::counter();
    brio::spin_us<Ruler>(100);
    const uint16_t c3 = S::counter();
    print(serial, "  the counter at divider 2: ", c1, " after 100 us running, then ", c2, " and ", c3, " stopped", crlf);
    bench.verdict("the counter runs when enabled (about 6250 counts in 100 us at divider 2) and stands when "
                  "disabled",
                  within(c1, 6250, 100) && c2 == c3);
    // Lockstep: two slices with equal configuration started by the
    // global enable read equal counters.
    using T = PwmSlice<5>;
    (void)T::configure({.divider = {2, 0}, .top = 0xFFFF});
    S::counter(0);
    T::counter(0);
    Pwm::start(S::bit | T::bit);
    brio::spin_us<Ruler>(50);
    // The lag between the two counters, free of the read's own delay:
    // two pairs in either order, averaged.
    auto lag_now = [] {
        const uint16_t a1 = S::counter();
        const uint16_t b1 = T::counter();
        const uint16_t b2 = T::counter();
        const uint16_t a2 = S::counter();
        return (static_cast<int32_t>(b1) - static_cast<int32_t>(a1) + static_cast<int32_t>(b2) - static_cast<int32_t>(a2)) / 2;
    };
    const int32_t lag = lag_now();
    print(serial, "  slices 3 and 5 started together: lag ", lag, " counts after 50 us", crlf);
    bench.verdict("two slices started by the global enable run in lockstep: their counters agree within a count",
                  Pwm::running() == (S::bit | T::bit) && lag >= -1 && lag <= 1);
    // A warming pair: the first read after the first nudge of a run
    // answers late by some 45 counts (measured), the ones after are
    // current.
    (void)S::advance_phase();
    (void)S::retard_phase();
    brio::spin_us<Ruler>(100);
    const int32_t lag0 = lag_now();
    const bool adv = S::advance_phase();
    brio::spin_us<Ruler>(100);
    const int32_t lag1 = lag_now();
    const bool ret = S::retard_phase();
    brio::spin_us<Ruler>(100);
    const int32_t lag2 = lag_now();
    print(serial, "  lag ", lag0, "; after one advance ", lag1, "; after one retard ", lag2, crlf);
    bench.verdict("a phase advance puts slice 3 one count ahead of slice 5, a retard brings it back",
                  adv && ret && lag1 == lag0 - 1 && lag2 == lag0);
    Pwm::stop(0xFF);
    Pwm::clear_pending(0xFF);
    // INTF forces the LINE (INTS = INTR & INTE | INTF), not the raw
    // flag: the handler would re-enter without end, so the NVIC line
    // is closed for the check.
    Nvic::disable(Pwm::irq());
    Pwm::force(S::bit, true);
    const bool forced = S::pending() && !S::raw_pending();
    Pwm::force(S::bit, false);
    const bool gone = !S::pending();
    Nvic::enable(Pwm::irq());
    bench.verdict("the forced interrupt appears in the status with no raw flag and leaves with the force",
                  forced && gone && !S::raw_pending());
}

// =============================================================================
// b - the wrap as a tick, and as a DMA pace
// =============================================================================
void tb_wrap() {
    Pwm::stop(0xFF);
    clear_wraps();
    (void)Tick3::setup(PwmDivider{2, 0}, 62499);   // exactly 1 kHz
    const uint32_t t0 = Ruler::now();
    brio::spin_us<Ruler>(200'000);
    const uint32_t n1 = wraps[3];
    const uint32_t took = Ruler::now() - t0;
    Tick3::stop();
    print(serial, "  1 kHz wrap: ", n1, " interrupts in ", took, " us (TOP ", Tick3::Slice::top(), ", divider ",
          Tick3::Slice::config().divider.sixteenths(), "/16)", crlf);
    bench.verdict("a slice's wrap at 1 kHz counted for 200 ms on the timer: 200 interrupts, one either way",
                  n1 >= 199u && n1 <= 201u);
    clear_wraps();
    (void)Tick3::setup(PwmDivider{1, 0}, 1249);    // exactly 100 kHz
    brio::spin_us<Ruler>(10'000);
    const uint32_t n2 = wraps[3];
    Tick3::stop();
    print(serial, "  100 kHz wrap: ", n2, " interrupts in 10 ms", crlf);
    bench.verdict("at 100 kHz, 1000 interrupts in 10 ms, two either way", n2 >= 998u && n2 <= 1002u);
    // The DMA paced by the wrap: 64 levels into CC, one per period.
    using S = PwmSlice<3>;
    static uint32_t table[64];
    for (uint32_t i = 0; i < 64u; ++i) {
        table[i] = (i * 100u) & 0xFFFFu;   // A rises 100 per period
    }
    (void)S::configure({.divider = {1, 0}, .top = 12499});   // 10 kHz
    S::levels(0, 0);
    S::counter(0);
    S::clear_pending();
    Stream::arm(S::cc_address(), S::dreq);
    stream_done = false;
    clear_wraps();
    S::interrupt(true);
    const bool started = Stream::start(table, 64);
    // The span opens before the slice starts and closes at the read after
    // the wait, as around the hand-written loop; a time-out leaves
    // stream_done false, which the verdict judges.
    const uint32_t t1 = Ruler::now();
    S::enable(true);
    (void)brio::wait_until<Ruler>([] { return stream_done; }, 20'000u);
    const uint32_t took2 = Ruler::now() - t1;
    brio::spin_us<Ruler>(200);
    const uint32_t wraps_seen = wraps[3];
    S::enable(false);
    S::interrupt(false);
    const uint16_t last = S::level(0);
    print(serial, "  64 levels streamed on the wrap request at 10 kHz: ", stream_done ? "done" : "NOT done", " in ", took2,
          " us, wraps ", wraps_seen, ", the last level ", last, " (expected ", table[63] & 0xFFFFu, ")", crlf);
    bench.verdict("a 64-word level table streamed into CC by a DMA channel paced by the wrap: one word per "
                  "period, 6.4 ms, the last level in place",
                  started && stream_done && within(took2, 6400, 30) && last == (table[63] & 0xFFFFu) && wraps_seen >= 63u &&
                      wraps_seen <= 66u);
    Stream::stop();
}

// =============================================================================
// c - the wire: the frequency and the duty
// =============================================================================
void tc_wire() {
    if (!wire_6b_7b()) {
        return;
    }
    Pwm::stop(0xFF);
    uint8_t ok = 0;
    const uint32_t rates[] = {1000, 100'000, 1'000'000};
    for (uint8_t k = 0; k < 3u; ++k) {
        // TOP by rate so the divider lands on a whole number: 62499 at
        // 1 kHz (divider 2), 1249 at 100 kHz (1), 124 at 1 MHz (1).
        bool up = false;
        if (k == 0u) { up = PwmOutput<13, 62499>::setup_hz(clock, 1000); PwmOutput<13, 62499>::duty(31250); }
        if (k == 1u) { up = PwmOutput<13, 1249>::setup_hz(clock, 100'000); PwmOutput<13, 1249>::duty(625); }
        if (k == 2u) { up = PwmOutput<13, 124>::setup_hz(clock, 1'000'000); PwmOutput<13, 124>::duty(62); }
        (void)Edges7::setup();
        const uint32_t window = k == 0u ? 500'000u : 50'000u;
        const uint32_t hz = measure_hz<Edges7>(window);
        const bool good = up && within(hz, rates[k], 10);
        print(serial, "  ", rates[k], " Hz asked: ", hz, " Hz counted on GP15 over ", window / 1000u, " ms", good ? "" : "  OUT",
              crlf);
        if (good) {
            ++ok;
        }
        Edges7::release();
    }
    bench.verdict("the frequency counted by edges on the wire at 1 kHz, 100 kHz and 1 MHz, each within one per cent",
                  ok == 3u);
    (void)Out6B::setup_hz(clock, 10'000);
    (void)Level7::setup(level_div);
    const uint16_t levels[] = {0, 250, 500, 750, 1000};
    uint8_t exact = 0;
    for (uint8_t k = 0; k < 5u; ++k) {
        Out6B::duty(levels[k]);
        brio::spin_us<Ruler>(300);
        const uint32_t pm = measure_duty_pm<Level7>();
        const uint32_t want = levels[k];   // per mille of 1000
        const bool good = (want == 0u && pm == 0u) || (want == 1000u && pm >= 999u) || (want != 0u && want != 1000u && within(pm, want, 10));
        print(serial, "  level ", levels[k], " of 1000: ", pm, " per mille high on GP15", good ? "" : "  OUT", crlf);
        if (good) {
            ++exact;
        }
    }
    bench.verdict("the duty counted by level on the wire at 0, 25, 50, 75 and 100 %: each within one per cent, "
                  "the two ends exactly 0 and full (glitch-free, 4.5.2.2)",
                  exact == 5u);
    Level7::release();
    all_off();
}

// =============================================================================
// d - phase-correct, inversion, the buffered level
// =============================================================================
void td_modes() {
    if (!wire_6b_7b()) {
        return;
    }
    Pwm::stop(0xFF);
    const auto ten_k = pwm_config_for(SysClock::hz, 10'000, 999);   // 12 and 8/16
    (void)Out6B::setup(ten_k->divider, true);
    Out6B::duty(500);
    (void)Edges7::setup();
    const uint32_t hz_pc = measure_hz<Edges7>(50'000);
    Edges7::release();
    print(serial, "  phase-correct at the 10 kHz divider: ", hz_pc, " Hz on the wire", crlf);
    bench.verdict("phase-correct mode halves the frequency of the same TOP and divider: 5 kHz",
                  within(hz_pc, 5000, 10));
    (void)Level7::setup(level_div);
    Out6B::duty(250);
    brio::spin_us<Ruler>(300);
    const uint32_t pm_pc = measure_duty_pm<Level7>();
    bench.verdict("... and its duty is the level's fraction still: 25 %", within(pm_pc, 250, 10));
    (void)Out6B::setup_hz(clock, 10'000, false, true);
    Out6B::duty(250);
    brio::spin_us<Ruler>(300);
    const uint32_t pm_inv = measure_duty_pm<Level7>();
    print(serial, "  inverted at level 250: ", pm_inv, " per mille high", crlf);
    bench.verdict("the inverted output complements the duty: level 250 reads 75 % high", within(pm_inv, 750, 10));
    // The buffered level: a change written mid-period lands at the
    // wrap - the pad shows the OLD duty until then. Eight trials.
    (void)Out6B::setup(PwmDivider{0, 0});   // TOP 999 at 256: 2 ms periods, 2 us a count
    using S = PwmSlice<6>;
    uint8_t buffered = 0;
    for (uint8_t trial = 0; trial < 8u; ++trial) {
        Out6B::duty(100);
        brio::spin_us<Ruler>(5'000);
        const uint16_t soft = S::level(1);
        // ONE read per iteration: two reads straddling the wrap (999,
        // then 0) would satisfy a two-read condition at once. Each wait
        // has 5 ms, two and a half periods; a wait that runs out (a slice
        // not counting) fails the trial. A poll turn - a counter read and
        // a timer read - is far under one count's 2 us.
        uint16_t at = 0;
        const bool in_window = brio::wait_until<Ruler>(
            [&at] {
                at = S::counter();
                return at >= 200u && at <= 300u;
            },
            5'000u);
        const bool pre = Pin<15>::read();
        Out6B::duty(900);
        const bool post = Pin<15>::read();
        const bool reached = brio::wait_until<Ruler>([] { return S::counter() >= 400u; }, 5'000u);
        const bool mid = Pin<15>::read();
        const bool wrapped = brio::wait_until<Ruler>([] { return S::counter() <= 100u; }, 5'000u);   // the wrap
        brio::spin_us<Ruler>(210);   // count ~105, inside the new level
        const bool after = Pin<15>::read();
        const bool counted = in_window && reached && wrapped;
        const bool ok = counted && !pre && !post && !mid && after;
        if (ok) {
            ++buffered;
        } else {
            print(serial, "  trial ", trial, ": software copy ", soft, ", at count ", at, " the pad ", pre ? "HIGH" : "low",
                  " before the write and ", post ? "HIGH" : "low", " after, ", mid ? "HIGH" : "low", " at 400, ",
                  after ? "high" : "LOW", " past the wrap", counted ? "" : " (A WAIT ON THE COUNTER RAN OUT)", crlf);
        }
    }
    print(serial, "  a level written mid-period (old 100, new 900): ", buffered, " of 8 trials showed the old duty until the wrap",
          crlf);
    bench.verdict("a level written mid-period is taken at the wrap and not before (the double buffer), eight of eight",
                  buffered == 8u);
    Level7::release();
    all_off();
}

// =============================================================================
// e - the pair
// =============================================================================
void te_pair() {
    if (!wire_6b_7b()) {
        return;
    }
    Pwm::stop(0xFF);
    const auto cfg = pwm_config_for(SysClock::hz, 10'000, 999);
    bool ok = cfg && Pair6::setup(cfg->divider, 100);
    Pair6::duty(400);
    (void)Level7::setup(level_div);
    brio::spin_us<Ruler>(300);
    const uint32_t pm_b = measure_duty_pm<Level7>();
    const uint16_t lb = Pair6::Slice::level(1);
    print(serial, "  the pair at level 400 with 100 counts of dead time: B's level ", lb, ", B high ", pm_b, " per mille", crlf);
    bench.verdict("the pair: A at 400 of 1000, B inverted at 400 + 100, so B is high 50 % of the period - the "
                  "dead time by arithmetic",
                  ok && lb == 500u && within(pm_b, 500, 10));
    Pair6::duty(1000);
    brio::spin_us<Ruler>(300);
    const uint32_t pm_full = measure_duty_pm<Level7>();
    bench.verdict("at the full level B never rises (its level clamped at TOP + 1)", pm_full == 0u);
    ok = cfg && Pair6::setup(cfg->divider, 100, true);
    Pair6::duty(400);
    brio::spin_us<Ruler>(300);
    const uint32_t pm_pc = measure_duty_pm<Level7>();
    print(serial, "  phase-correct: B high ", pm_pc, " per mille", crlf);
    bench.verdict("phase-correct: the same fractions, the dead time now at both transitions", ok && within(pm_pc, 500, 10));
    Level7::release();
    Pair6::release();
    all_off();
}

// =============================================================================
// f - the second wire, and two outputs in lockstep
// =============================================================================
void tf_second_wire() {
    if (!wire_0b_4b()) {
        return;
    }
    Pwm::stop(0xFF);
    (void)Out0B::setup_hz(clock, 1000);   // TOP 1249, divider 100
    Out0B::duty(625);
    (void)Edges4::setup();
    const uint32_t hz = measure_hz<Edges4>(500'000);
    Edges4::release();
    (void)Level4::setup(level_div);
    const uint32_t pm = measure_duty_pm<Level4>();
    Level4::release();
    print(serial, "  slice 0 B on GP17 -> GP9: ", hz, " Hz, ", pm, " per mille high", crlf);
    bench.verdict("the second wire: slice 0's B output at 1 kHz and 50 % measured by slice 4", within(hz, 1000, 10) && within(pm, 500, 10));
    if (wire_present<13, 15>()) {
        // Both outputs at 1 kHz from equal configurations, started
        // together: their counters agree.
        (void)PwmOutput<13, 1249>::setup(PwmDivider{100, 0});
        (void)Out0B::setup(PwmDivider{100, 0});
        Pwm::stop(0xFF);
        PwmSlice<6>::counter(0);
        PwmSlice<0>::counter(0);
        Pwm::start(PwmSlice<6>::bit | PwmSlice<0>::bit);
        // The relationship is FIXED, not zero: each divider keeps its
        // own phase across a stop and a start (measured: two counts
        // apart at divider 100, and the same two counts a second later).
        int32_t lags[3];
        for (uint8_t k = 0; k < 3u; ++k) {
            brio::spin_us<Ruler>(100'000);
            // Read in both orders: the read's own delay cancels.
            const uint16_t a1 = PwmSlice<6>::counter();
            const uint16_t b1 = PwmSlice<0>::counter();
            const uint16_t b2 = PwmSlice<0>::counter();
            const uint16_t a2 = PwmSlice<6>::counter();
            lags[k] = (static_cast<int32_t>(b1) - static_cast<int32_t>(a1) + static_cast<int32_t>(b2) - static_cast<int32_t>(a2)) / 2;
        }
        print(serial, "  slices 6 and 0 started together at divider 100: lag ", lags[0], ", ", lags[1], ", ", lags[2],
              " counts at 100, 200 and 300 ms", crlf);
        int32_t lo = lags[0];
        int32_t hi = lags[0];
        for (uint8_t k = 1; k < 3u; ++k) {
            lo = lags[k] < lo ? lags[k] : lo;
            hi = lags[k] > hi ? lags[k] : hi;
        }
        bench.verdict("two outputs started by the global enable keep a fixed phase relationship, within two counts, "
                      "unchanged over 300 ms",
                      hi - lo <= 1 && lo >= -2 && hi <= 2);
    }
    all_off();
}

// =============================================================================
// g - the divider ladder
// =============================================================================
void tg_ladder() {
    if (!wire_6b_7b()) {
        return;
    }
    Pwm::stop(0xFF);
    const PwmDivider ladder[] = {{1, 0}, {2, 8}, {10, 0}, {255, 15}, {0, 0}};
    uint8_t ok = 0;
    for (uint8_t k = 0; k < 5u; ++k) {
        (void)PwmOutput<13, 199>::setup(ladder[k]);
        PwmOutput<13, 199>::duty(100);
        (void)Edges7::setup();
        const uint32_t window = ladder[k].sixteenths() >= 160u ? 400'000u : 40'000u;
        const uint32_t hz = measure_hz<Edges7>(window);
        const uint32_t want = pwm_output_hz(SysClock::hz, {.divider = ladder[k], .top = 199});
        const bool good = within(hz, want, 10);
        print(serial, "  divider ", ladder[k].sixteenths() / 16u, " + ", ladder[k].sixteenths() % 16u, "/16: ", hz, " Hz counted, ",
              want, " computed", good ? "" : "  OUT", crlf);
        if (good) {
            ++ok;
        }
        Edges7::release();
    }
    bench.verdict("the divider ladder on the wire at TOP 199 - one, two and a half, ten, 255 and 15/16, 256 - "
                  "each frequency within one per cent of the arithmetic (the fractional divider averages)",
                  ok == 5u);
    all_off();
}

// =============================================================================
// h - the lamp
// =============================================================================
void th_lamp() {
    if (!wire_6b_7b() || !wire_0b_4b()) {
        return;
    }
    Pwm::stop(0xFF);
    using R = PwmOutput<12, 999>;
    using G = PwmOutput<13, 999>;
    using B = PwmOutput<17, 999>;
    using Lamp = RgbLamp<R, G, B>;
    (void)R::setup_hz(clock, 10'000);
    G::attach();
    (void)B::setup_hz(clock, 10'000);
    Lamp::show({255, 128, 64});
    (void)Level7::setup(level_div);
    (void)Level4::setup(level_div);
    brio::spin_us<Ruler>(300);
    const uint32_t g_pm = measure_duty_pm<Level7>();
    const uint32_t b_pm = measure_duty_pm<Level4>();
    print(serial, "  RgbLamp{255, 128, 64} over three outputs: G (GP13) ", g_pm, " per mille, B (GP17) ", b_pm, " per mille, R's level ",
          R::duty(), crlf);
    bench.verdict("util/rgb_lamp.hpp over three PwmOutputs: 128 of 255 reads 50 %, 64 reads 25 %, 255 sets the full level",
                  within(g_pm, 502, 10) && within(b_pm, 251, 12) && R::duty() == 1000u);
    Lamp::off();
    brio::spin_us<Ruler>(300);
    bench.verdict("... and off() is 0 % on both wires", measure_duty_pm<Level7>() == 0u && measure_duty_pm<Level4>() == 0u);
    Level7::release();
    Level4::release();
    all_off();
}

// =============================================================================
// y - polarity, edges against wraps, the settle (diagnostics, outside z)
// =============================================================================
void ty_probe() {
    // The readings are figures for a person to read; that the slice
    // counted - the premise of each reading - is judged: every wait on its
    // counter below gives 5 ms to a value the counter passes once a period
    // of 1000 counts at the /256 divider, about 2 ms, and holds for one
    // count of about 2 us, far longer than a turn of the poll.
    uint8_t stalls = 0;
    using S6 = PwmSlice<6>;
    Pwm::stop(0xFF);
    // (1) The polarity: GP15 sampled through a period at 2 us a count.
    struct Case { const char* name; bool invert; uint16_t level; };
    const Case cases[] = {{"plain 250", false, 250}, {"inverted 250", true, 250}, {"plain 100", false, 100}, {"inverted 0", true, 0}};
    for (const Case& c : cases) {
        (void)Out6B::setup(PwmDivider{0, 0}, false, c.invert);
        Out6B::duty(c.level);
        Pin<15>::input(PinPull::none);
        brio::spin_us<Ruler>(5000);
        uint32_t high = 0;
        uint32_t total = 0;
        uint16_t first_low_at = 0xFFFF;
        uint16_t first_high_at = 0xFFFF;
        // The period's start; a slice not counting is printed, counted for
        // the verdict at the end, and the case left.
        if (!brio::wait_until<Ruler>([] { return S6::counter() == 0u; }, 5'000u)) {
            print(serial, "  ", c.name, ": the counter never read 0 in 5 ms", crlf);
            stalls = static_cast<uint8_t>(stalls + 1u);
            continue;
        }
        for (;;) {
            const uint16_t ctr = S6::counter();
            const bool h = Pin<15>::read();
            if (h) { ++high; if (first_high_at == 0xFFFFu) { first_high_at = ctr; } }
            else if (first_low_at == 0xFFFFu) { first_low_at = ctr; }
            ++total;
            if (ctr >= 990u) { break; }
        }
        print(serial, "  ", c.name, ": CSR=", hex(S6::csr()), " CC=", hex(S6::cc()), " high ", high * 1000u / total,
              " per mille of ", total, " samples; first high at count ", first_high_at, ", first low at ", first_low_at, crlf);
    }
    Out6B::release();
    Pin<15>::release();
    // (1b) The level counter on the same signals, the count read twice.
    for (const Case& c : cases) {
        (void)Out6B::setup(PwmDivider{12, 8}, false, c.invert);   // 10 kHz
        Out6B::duty(c.level);
        (void)Level7::setup(level_div);
        brio::spin_us<Ruler>(500);
        Level7::restart();
        Level7::run(true);
        brio::spin_us<Ruler>(level_window_us);
        Level7::run(false);
        const uint16_t n1 = Level7::count();
        brio::spin_us<Ruler>(10);
        const uint16_t n2 = Level7::count();
        print(serial, "  level counter on ", c.name, ": ", n1, " then ", n2, " of ", level_full, "; slice 7 CSR=", hex(PwmSlice<7>::csr()),
              " DIV=", hex(PwmSlice<7>::div()), " CTR=", PwmSlice<7>::counter(), crlf);
        Level7::release();
    }
    Out6B::release();
    // (2) Edges counted against wraps counted, 40 ms.
    const PwmDivider divs[] = {{1, 0}, {1, 0}, {2, 8}};
    const uint16_t tops[] = {199, 1249, 199};
    for (uint8_t k = 0; k < 3u; ++k) {
        Pwm::stop(0xFF);
        (void)S6::configure({.divider = divs[k], .top = tops[k]});
        S6::levels(0, static_cast<uint16_t>((tops[k] + 1u) / 2u));
        Pin<13>::function(PinFunction::pwm);
        (void)Edges7::setup();
        S6::counter(0);
        S6::clear_pending();
        clear_wraps();
        S6::interrupt(true);
        Edges7::restart();
        Pwm::start(S6::bit | PwmSlice<7>::bit);
        brio::spin_us<Ruler>(40'000);
        Pwm::stop(S6::bit | PwmSlice<7>::bit);
        S6::interrupt(false);
        brio::spin_us<Ruler>(10);
        print(serial, "  TOP ", tops[k], " div ", divs[k].sixteenths(), "/16: wraps ", wraps[6], ", edges ", Edges7::count(),
              " (", pwm_output_hz(SysClock::hz, {.divider = divs[k], .top = tops[k]}) * 40u / 1000u, " expected in 40 ms)", crlf);
        Edges7::release();
    }
    Pin<13>::release();
    // (3) One read at a growing delay after a fresh nudge, and after a
    // fresh start: stale on the first read, or stale for a while?
    using S = PwmSlice<3>;
    using T = PwmSlice<5>;
    Pwm::stop(0xFF);
    (void)S::configure({.divider = {2, 0}, .top = 0xFFFF});
    (void)T::configure({.divider = {2, 0}, .top = 0xFFFF});
    S::counter(0);
    T::counter(0);
    Pwm::start(S::bit | T::bit);
    brio::spin_us<Ruler>(2000);
    const uint32_t delays[] = {0, 1, 2, 5, 10, 50, 100, 1000};
    print(serial, "  one read after an advance, at +us: ");
    for (uint32_t d : delays) {
        (void)S::advance_phase();
        (void)S::retard_phase();   // net zero: the lag should read 2
        brio::spin_us<Ruler>(d);
        const uint16_t a = S::counter();
        const uint16_t b = T::counter();
        print(serial, d, ":", static_cast<int32_t>(b) - static_cast<int32_t>(a), " ");
        brio::spin_us<Ruler>(2000);
    }
    print(serial, crlf, "  two reads after a nudge, the second: ");
    for (uint8_t i = 0; i < 4u; ++i) {
        (void)S::advance_phase();
        (void)S::retard_phase();
        (void)S::counter();
        const uint16_t a = S::counter();
        const uint16_t b = T::counter();
        print(serial, static_cast<int32_t>(b) - static_cast<int32_t>(a), " ");
        brio::spin_us<Ruler>(2000);
    }
    print(serial, crlf, "  one read after a start, at +us: ");
    for (uint32_t d : delays) {
        Pwm::stop(S::bit | T::bit);
        S::counter(0);
        T::counter(0);
        Pwm::start(S::bit | T::bit);
        brio::spin_us<Ruler>(d);
        const uint16_t a = S::counter();
        const uint16_t b = T::counter();
        print(serial, d, ":", static_cast<int32_t>(b) - static_cast<int32_t>(a), " ");
    }
    print(serial, crlf, "  one read after a plain write to TOP (the same value), at +us: ");
    for (uint32_t d : delays) {
        S::top(0xFFFF);
        brio::spin_us<Ruler>(d);
        const uint16_t a = S::counter();
        const uint16_t b = T::counter();
        print(serial, d, ":", static_cast<int32_t>(b) - static_cast<int32_t>(a), " ");
        brio::spin_us<Ruler>(2000);
    }
    print(serial, crlf);
    Pwm::stop(0xFF);
    // (4) Letter g's own sequence with the wraps counted alongside.
    for (uint8_t k = 0; k < 2u; ++k) {
        Pwm::stop(0xFF);
        (void)PwmOutput<13, 199>::setup(k == 0u ? PwmDivider{1, 0} : PwmDivider{2, 8});
        PwmOutput<13, 199>::duty(100);
        (void)Edges7::setup();
        clear_wraps();
        S6::clear_pending();
        S6::interrupt(true);
        Edges7::restart();
        Edges7::run(true);
        brio::spin_us<Ruler>(40'000);
        Edges7::run(false);
        S6::interrupt(false);
        const uint16_t e1 = Edges7::count();
        brio::spin_us<Ruler>(10);
        const uint16_t e2 = Edges7::count();
        print(serial, "  g's sequence, divider ", k == 0u ? 1u : 2u, ": wraps ", wraps[6], ", edges ", e1, " then ", e2, crlf);
        Edges7::release();
        PwmOutput<13, 199>::release();
    }
    // (5) The level written mid-period, the pad sampled through.
    Pwm::stop(0xFF);
    (void)Out6B::setup(PwmDivider{0, 0});   // 2 us a count
    Out6B::duty(100);
    Pin<15>::input(PinPull::none);
    brio::spin_us<Ruler>(5000);
    if (!brio::wait_until<Ruler>(
            [] {
                const uint16_t c = S6::counter();
                return c >= 200u && c <= 300u;
            },
            5'000u)) {
        print(serial, "  the counter never stood in 200..300 in 5 ms", crlf);
        stalls = static_cast<uint8_t>(stalls + 1u);
    }
    const uint16_t at_write = S6::counter();
    const bool before = Pin<15>::read();
    Out6B::duty(900);
    const bool after = Pin<15>::read();
    uint16_t rose_at = 0xFFFF;
    uint16_t fell_at = 0xFFFF;
    bool last = after;
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < 4000u) {
        const uint16_t ctr = S6::counter();
        const bool h = Pin<15>::read();
        if (h && !last && rose_at == 0xFFFFu) { rose_at = ctr; }
        if (!h && last && fell_at == 0xFFFFu) { fell_at = ctr; }
        last = h;
    }
    print(serial, "  level 100 -> 900 written at count ", at_write, ": the pad ", before ? "high" : "low", " before, ",
          after ? "high" : "low", " after; then rose at count ", rose_at, ", fell at ", fell_at, "; CC=", hex(S6::cc()), crlf);
    Out6B::release();
    Pin<15>::release();
    Pwm::stop(0xFF);
    (void)bench.equals("waits on the slice's counter that ran out, of 5", stalls, 0, "waits");
}

// r - A RELEASED REQUESTER, THE SAME OWNER AGAIN (the release contract,
// docs/design/dma.md; no wire). Slice 3's wrap owns channel 6 for the whole image. A
// slice's release is a stop, the block's reset being every slice's, so nothing is
// pulsed at an init() and what is asked is what a stopped slice and a stopped
// channel leave the same owner. The staging: the slice running at 100 kHz with the
// channel bound on its wrap, untriggered, so that the wrap's pulses bank credits on
// the channel; then the channel stopped and the slice stopped.
//
//   contract  the channel bound again and a run of eight started with the slice still
//             stopped: nothing moves, whatever stood banked (printed), the trigger
//             dropping it; the slice started, exactly eight at one a period;
//   control   the slice left running: the same run moves at once, the detector seeing
//             a live request.
//
// Bounds: a period is 10 us, so the 100 us of banking are ten pulses, and 20 us is two
// wraps where a stale credit would move in under a microsecond; the run takes 80 us on
// a wall of 70 to 100 (one period's phase either way, and the ruler's microsecond).
void tr_released_requester() {
    using S = PwmSlice<3>;
    static uint32_t run[8];
    uint8_t contract = 0;
    uint8_t live = 0;
    uint32_t banked_seen = 0;
    const PwmSliceConfig ten_us{.divider = {1, 0}, .top = 1249};
    for (uint8_t i = 0; i < 4u; ++i) {
        for (uint8_t k = 0; k < 8u; ++k) {
            run[k] = static_cast<uint32_t>(k) * 100u;
        }
        (void)S::configure(ten_us);
        S::levels(0, 0);
        S::counter(0);
        S::enable(true);
        Stream::arm(S::cc_address(), S::dreq, false, DmaReport::errors);
        brio::spin_us<Ruler>(100);
        const uint32_t banked = DmaChannel<Stream::channel>::debug_credits();
        Stream::stop();
        S::enable(false);
        Stream::arm(S::cc_address(), S::dreq, false, DmaReport::errors);
        (void)Stream::start(run, 8u);
        brio::spin_us<Ruler>(20);
        const uint32_t moved_stopped = 8u - DmaChannel<Stream::channel>::count();
        // The span opens before the slice starts and closes at the read
        // after the wait, as around the hand-written loop; a time-out
        // leaves the run short of eight, which the round judges.
        const uint32_t t0 = Ruler::now();
        S::enable(true);
        (void)brio::wait_until<Ruler>([] { return !DmaChannel<Stream::channel>::busy(); }, 2000u);
        const uint32_t took = Ruler::now() - t0;
        const uint32_t moved_running = 8u - DmaChannel<Stream::channel>::count();
        (void)Stream::complete();
        Stream::stop();
        // The control: the slice still running under a fresh bind.
        Stream::arm(S::cc_address(), S::dreq, false, DmaReport::errors);
        (void)Stream::start(run, 8u);
        brio::spin_us<Ruler>(20);
        const uint32_t moved_live = 8u - DmaChannel<Stream::channel>::count();
        (void)Stream::complete();
        Stream::stop();
        S::enable(false);
        S::levels(0, 0);
        print(serial, "  banked ", banked, " credits on the bound channel; stopped, then bound again: ", moved_stopped,
              " of 8 moved; the slice started: ", moved_running, " of 8 in ", took, " us; the control, running: ", moved_live,
              " moved", crlf);
        banked_seen = banked_seen > banked ? banked_seen : banked;
        contract = static_cast<uint8_t>(contract + (moved_stopped == 0u && moved_running == 8u && took >= 70u && took <= 100u ? 1u : 0u));
        live = static_cast<uint8_t>(live + (moved_live >= 1u ? 1u : 0u));
    }
    bench.verdict("A STOPPED SLICE AND A STOPPED CHANNEL LEAVE THE SAME OWNER NOTHING: credits banked and left, the trigger "
                  "drops them - no item moves until the slice runs, then exactly its run at one a period, four of four",
                  banked_seen >= 1u && contract == 4u);
    bench.verdict("THE CONTROL: with the slice running the same run moves at once, four of four - the detector sees a request",
                  live == 4u);
}

void banner() {
    print(serial, crlf, "test_rp2040_pwm - the RP2040 PWM (datasheet 4.5): slice 6 B on GP13 -> GP15 (slice 7 B), "
          "slice 0 B on GP17 -> GP9 (slice 4 B); clk_sys=", SysClock::hz, " Hz", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void isr_uart0() { (void)Serial::isr(); }
extern "C" void isr_systick() { brio::Ticker::tick(); }
extern "C" void isr_pwm_wrap() {
    wrap_entries = wrap_entries + 1u;
    const uint8_t up = brio::Pwm::isr();
    for (uint8_t i = 0; i < 8u; ++i) {
        if ((up & (1u << i)) != 0u) {
            wraps[i] = wraps[i] + 1u;
        }
    }
}
extern "C" void isr_dma_0() {
    const uint8_t f = Stream::service();
    if ((f & Stream::flag_complete) != 0u) {
        (void)Stream::complete();
        stream_done = true;
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool timer_ok = brio::Timer::init(clock);
    const bool dma_ok = brio::Dma::init();
    const bool pwm_ok = brio::Pwm::reset();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::Nvic::enable(brio::Pwm::irq());
    brio::enable_interrupts();

    bench.letter('a', "the block, wireless", ta_block);
    bench.letter('r', "a released requester: the same owner initialized again", tr_released_requester);
    bench.letter('b', "the wrap as a tick and as a DMA pace", tb_wrap);
    bench.letter('c', "the wire: frequency and duty", tc_wire, false);
    bench.letter('d', "phase-correct, inversion, the buffered level", td_modes, false);
    bench.letter('e', "the pair with its dead time", te_pair, false);
    bench.letter('f', "the second wire, lockstep", tf_second_wire, false);
    bench.letter('g', "the divider ladder", tg_ladder, false);
    bench.letter('h', "the lamp over three outputs", th_lamp, false);
    bench.letter('i', "the solved divider, phase-correct, the falling edge (wireless)", ti_solved);
    bench.letter('y', "polarity, edges against wraps, the settle (diagnostics, outside z)", ty_probe, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL125" : "FAILED", " timer=", timer_ok ? "1us" : "FAILED",
                    " dma=", dma_ok ? "released" : "FAILED", " pwm=", pwm_ok ? "released" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", brio::crlf);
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
        } else if (!bench.handle(static_cast<char>(c))) {
            brio::print(serial, "unknown letter (? for the menu)", brio::crlf);
        }
        bench.prompt();
    }
}
