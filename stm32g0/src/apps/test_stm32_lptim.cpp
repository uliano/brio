// test_stm32_lptim - the reference bench suite for the STM32G0's
// LOW-POWER TIMERS: stm32g0/lptim.hpp (RM0444 ch. 26, the whole of it)
// and, over it, the THIRD sleep site of stm32g0/sleep.hpp - the one that
// gives util/power.hpp's timed lift without owning the RTC.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. Four pads of port B carry LPTIM1's four signals on
// AF5 (DS13560 table 15, DS12992 tables 13-17 - PB0, PB5, PB6 and PB7
// are the same four rows on every package this suite runs on) and three
// more carry LPTIM2's IN1, ETR and OUT: PC0, PC3 and PD6 at AF2 on the
// 64-pin parts (tables 17 and 18), PB1, PA5 and PA4 at AF5 on the
// LQFP32 and the LQFP48, whose bonding has neither PD6 nor port C's low
// pads. Every
// one of them is walked by ITS OWN INTERNAL PULL, which letter a proves
// for the first four and letter j for the last three before anything
// rests on them. The other stimuli are internal: the RTC's alarm A,
// COMP1's output where the part has a comparator, and the DMAMUX request
// generator, which takes LPTIM1_OUT as trigger input 20 and LPTIM2_OUT
// as 21 (table 56) and so counts either timer's own output edges with no
// pad and no CPU in the path.
//
// THE WALL CLOCK IS THE RTC, and it has to be: every TIM of this family
// stops in Stop and so does SysTick. The calendar runs on whichever
// 32 kHz-ish root THIS BOARD HAS with PREDIV_A 0 / PREDIV_S 32767 - the
// split the other way from the usual, which makes the sub-second
// counter a ~30 us stopwatch that keeps counting with
// every clock in the chip stopped. THE DOMAIN IS NEVER RESET: RTCSEL is
// left where it is and the backup registers other suites wrote are not
// touched, so a board whose domain is already committed to a crystal it
// has not got simply has no wall, and the letters that need one skip.
//
// AND THE ROOT IS A BOARD FACT WITH A SCALE ATTACHED. An LSE crystal is
// 32768 Hz by construction; an LSI is an RC oscillator DS12992 table 46
// only BOUNDS at 29.5..34 kHz, so a board without a crystal WEIGHS its
// own LSI at boot (TIM16's capture channel against PCLK, the median of a
// batch, because an unfiltered capture of an internal clock line errs
// in BOTH directions) and every microsecond printed
// here is converted with that reading. The same board reads its awake
// windows on the CPU's cycle counter rather than on the RC wall: what is
// inside such a window is PCLK-derived, so the ratio is exact, and the
// wall is left for the one thing only it can do - measuring across a
// Stop.
//
// THE BACKSTOP IS THE IWDG, armed once in main() at about 32 seconds and
// refreshed at the top of every letter and inside every long loop. It
// cannot be turned off again (28.3.1), which is the point: a sleep with
// no wake behind it costs one reboot and a banner instead of a board
// that has to be re-flashed.
//
// What is exercised, letter by letter:
//   a  the block: the reset walk, the pads proven free, the FOUR kernel
//      clocks weighed against the crystal, the enable and start
//      latencies, the CMP/ARR write handshake in CPU cycles, what a
//      forbidden write really does, and how often two CNT reads disagree
//   b  counting: the eight prescaler ratios, continuous against
//      one-shot and the switch both ways on the fly, COUNTRST's
//      synchronization cost counted, RSTARE, and PRELOAD measured as a
//      period that changes now or at the end
//   c  the waveform on LPTIM1_OUT: the arithmetic 26.4.10 never prints,
//      the three shapes, WAVPOL, the LptimPwm task's duty ladder off the
//      pad, and the output rate claim through the DMAMUX generator
//   d  counter mode: a pull-walked input sampled by the internal clock,
//      the input AS the clock with 26.4.12's lost first edges COUNTED,
//      the glitch filter as a real threshold, and a comparator's output
//      counted with no pad on the timer's side at all
//   e  triggers: an RTC alarm and the comparators starting the counter,
//      the ETR pad's trigger latency in kernel clocks, a trigger ignored
//      while running, a later trigger in set-once mode, and the timeout
//      function
//   f  encoder mode on LPTIM1: quadrature walked by two pulls, the three
//      sub-modes of table 144, the direction flags, and LPTIM2 refused
//   g  THROUGH STOP: the counter on each of the four kernel clocks
//      across a real Stop 1, and the compare wake from Stop 0 and Stop 1
//   h  THE THIRD SLEEP SITE in a real kernel: the compare a disarm leaves
//      behind served as a lap, the Stop after it still armed; a deadline met on the wall
//      and never early - and the RTC left at the chapter's own low-power
//      split while it happens
//   i  the two errata, as code and as measurement
//   j  LPTIM2, THE SECOND INSTANCE, on the three pads this package
//      bonds for it: what the manual says it is not, its own CCIPR
//      field, its waveform, its input both ways, the input code only it
//      has, TRGFLT as a threshold - and one vector with two owners,
//      LPTIM2 and TIM7 speaking on the same line where the part has a
//      TIM7 to speak with
//
// ON THE STM32G0B1CB the letters that drive PB5, LPTIM1_IN1 (the one IN1
// pad the LQFP48 bonds, DS13560 tables 12, 15 and 17), drive a wire of the
// board's pair (SPI1's MOSI), as on the Nucleos: they run with the far
// board dark (halted or held in reset, its pads analog).
//
// build: boards = g0b1re,g071rb,g031k8,g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "kernel/tenuto.hpp"
#include "kernel/post.hpp"
#include "kernel/time_event.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/comp.hpp"
#include "stm32g0/delay.hpp"
#include "stm32g0/dma.hpp"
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
#include "util/pwm_channel.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

using P = brio::Managed<brio::Stm32g0Platform<>>;   // managed: a power manager runs here, every vote commits

constexpr UartPins console_pins{
    .tx = {'A', 2, PinFunction::af1},
    .rx = {'A', 3, PinFunction::af1},
};
using Serial = Uart<2, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

using L1 = Lptim<1>;
using L2 = Lptim<2>;

// LPTIM1's four signals, all on port B at AF5 (DS13560 table 15). The
// numbers are the DATASHEET'S and nothing in the device header can check
// them - letter a is the only check there is.
constexpr PinSel out_sel{'B', 0, PinFunction::af5};   // LPTIM1_OUT
constexpr PinSel in1_sel{'B', 5, PinFunction::af5};   // LPTIM1_IN1
constexpr PinSel etr_sel{'B', 6, PinFunction::af5};   // LPTIM1_ETR
constexpr PinSel in2_sel{'B', 7, PinFunction::af5};   // LPTIM1_IN2
using OutPad = LptimPad<out_sel>;
using In1Pad = LptimPad<in1_sel>;
using EtrPad = LptimPad<etr_sel>;
using In2Pad = LptimPad<in2_sel>;
using OutPin = Pin<'B', 0>;
using In1Pin = Pin<'B', 5>;
using EtrPin = Pin<'B', 6>;
using In2Pin = Pin<'B', 7>;

// LPTIM2's THREE signals - it has no input channel 2 (figure 271's own
// footnote) - and WHICH PADS CARRY THEM IS A PACKAGE QUESTION, the one
// question a driver cannot answer for an app: the alternate-function
// tables give a signal several pads and the BONDING decides which of
// them exists. On the 64-pin parts they are taken on PC0, PC3 and PD6 at
// AF2 (DS13560 tables 17 and 18) because no other suite on those boards
// moves them; on the LQFP32 neither port D nor port C's low pads are
// bonded at all (DS12992 table 12 - PA0..PA15, PB0..PB9, PC6, PC14,
// PC15, PF2 and nothing else), so the same three signals are taken where
// that package really has them: PB1, PA5 and PA4 at AF5 (DS12992 tables
// 13-17). The LQFP48 of the STM32G0B1CB bonds of port C's low pads and
// port D only PD0..PD3 (DS13560 table 12), so it takes the same three
// rows at the same AF5 (DS13560 tables 13 and 15): the package the build
// names (stm32g0/device_tables.hpp) chooses. Letter j pull-walks all three before anything rests on them,
// exactly as letter a does for LPTIM1, so a pad chosen wrongly is a
// printed FACT and not a wrong verdict.
constexpr bool lptim2_on_low_pads = package == Package::lqfp32 || package == Package::lqfp48;
constexpr PinSel out2_sel = lptim2_on_low_pads ? PinSel{'A', 4, PinFunction::af5}    // LPTIM2_OUT
                                               : PinSel{'D', 6, PinFunction::af2};
constexpr PinSel in1_2_sel = lptim2_on_low_pads ? PinSel{'B', 1, PinFunction::af5}   // LPTIM2_IN1
                                                : PinSel{'C', 0, PinFunction::af2};
constexpr PinSel etr2_sel = lptim2_on_low_pads ? PinSel{'A', 5, PinFunction::af5}    // LPTIM2_ETR
                                               : PinSel{'C', 3, PinFunction::af2};
using Out2Pad = LptimPad<out2_sel>;
using In1Pad2 = LptimPad<in1_2_sel>;
using Etr2Pad = LptimPad<etr2_sel>;
using Out2Pin = Pin<out2_sel.port, out2_sel.pin>;
using In1Pin2 = Pin<in1_2_sel.port, in1_2_sel.pin>;
using Etr2Pin = Pin<etr2_sel.port, etr2_sel.pin>;

/// TIM7, brought up for ONE leg of letter j: it is the other owner of
/// LPTIM2's vector (table 61), and a shared line is only shown to be
/// shared by two owners speaking on it - ON A PART THAT HAS A TIM7. The
/// G031/G041 class has neither TIM6 nor TIM7 and gives each LPTIM a
/// vector of its own, so the timer this suite must not SPELL there is
/// reached through an alias whose NUMBER depends on the reserve fact
/// that gates every branch naming it: `if constexpr` inside a plain
/// function still instantiates the branch it discards, and a
/// NON-DEPENDENT `Tim<7>` inside a template body is looked up when the
/// template is DEFINED. TIM16 is the stand-in because every G0 has one.
template <bool present>
using Tim7 = Tim<present ? uint8_t{7} : uint8_t{16}>;

/// COMP1's plus input is PA1 (its code `input2`), a pad nothing in this
/// suite drives except through the precharge helper that flips the
/// comparator. THE COMPARATOR ITSELF IS NOT ON EVERY PART: the
/// G031/G041 class has none at all (18.1), so `Comp` cannot even be
/// NAMED there - no template can reach a type that does not exist, and
/// `#if defined(COMP1_BASE)` is the right and only tool for the four
/// legs that need one.
using PadA1 = Pin<'A', 1>;
#if defined(COMP1_BASE)
using C1 = Comp<1>;
#endif

using Dma1 = Dma<1>;
using EdgeCh = DmaChannel<1, 1>;
/// The channel this suite programs by hand: its tag owns it
/// (util/dma_owner.hpp, one tag a slot).
struct EdgeHand {};
static_assert(dma_claim<DmaSlotId<1, 1>, EdgeHand>);
using Gen0 = DmaMuxGenerator<0>;

// ---------------------------------------------------------------------------
// The wall clock: the RTC's sub-second counter
// ---------------------------------------------------------------------------
//
// PREDIV_A 0 / PREDIV_S 32767 from a 32 kHz-ish root: ck_apre is the
// root itself, ck_spre is one hertz where the root is a crystal, so the
// calendar is a calendar AND the sub-second counter is a ~30 us
// stopwatch that keeps counting through a Stop. Letter h moves the split
// to the chapter's own low-power one for a while, so every reader of
// this instrument asks the SILICON what the split is instead of
// assuming. What the instrument's SCALE is - `slow_hz` below - is asked
// of the board once, in main().

constexpr RtcPrescalers wall_prescalers{.async = 0, .sync = 32767};
constexpr RtcPrescalers lowpower_prescalers{.async = 127, .sync = 255};

bool wall_ready = false;

/// THE 32 kHz ROOT THIS BOARD HAS, and it is one fact wearing two hats:
/// the RTC runs the wall on it AND the LPTIM takes it as the kernel
/// clock of every leg that wants a slow, Stop-surviving counter. A
/// crystal where there is one, LSI where there is not.
LptimClock slow_clock = LptimClock::lse;
/// Its name, for the lines that print which root a leg ran on.
const char* slow_name() {
    return slow_clock == LptimClock::lse ? "LSE" : "LSI";
}
/// Its rate in hertz: 32768 by construction on a crystal, and on an LSI
/// the rate this boot MEASURED (table 46 only bounds that oscillator at
/// 29.5..34 kHz, so a nominal here would put per-cent-sized errors on
/// every microsecond this suite prints).
uint32_t slow_hz = 32768;
bool wall_on_lse = true;
/// Whether the boot measurement really happened: false where the LSI's
/// edges never reached the meter, which the banner then says out loud
/// rather than quoting a rate nobody watched.
bool lsi_weighed = false;
/// The LSI's rate as this boot measured it, on every board: what the LSI
/// rows of letters a, g and j are printed (and letter g's judged)
/// against. Zero where the meter saw no edge, and letter g then judges
/// against table 46's band instead - never against one die's constant.
uint32_t lsi_nominal = 0;

/// WHICH CLOCK RULES AN AWAKE WINDOW, and it is a board fact rather than
/// a taste. Where the wall is a crystal it is the wall: an instrument
/// accurate by construction, and the numbers every letter of this suite
/// has ever printed are on that scale. Where the wall runs on the LSI it
/// is the CPU's own cycle counter instead - what is inside these windows
/// is PCLK-derived (the eight prescaler ratios, a 64 kHz waveform, a
/// 500 kHz counter), so a PCLK ruler makes them EXACT RATIO tests immune
/// to both the RC's drift and HSI16's trim, and it leaves the RC wall
/// for the one thing only it can do: measuring across a Stop. Every
/// board of this desk runs its crystal, so the wall rules; a board
/// without one would say so here.
constexpr bool cpu_ruler = false;

uint32_t wall_ticks_per_second() {
    return static_cast<uint32_t>(Rtc::prescalers().sync) + 1u;
}
uint32_t wall_modulus() { return 60u * wall_ticks_per_second(); }

/// How many sub-second ticks make one REAL second: ck_apre, the root
/// divided by PREDIV_A + 1.
uint32_t wall_hz() {
    return slow_hz / (static_cast<uint32_t>(Rtc::prescalers().async) + 1u);
}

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

bool wall_split(const RtcPrescalers& p) {
    if (Rtc::prescalers().sync == p.sync && Rtc::prescalers().async == p.async) {
        return true;
    }
    return Rtc::init(p, RtcDateTime{.hour = 0, .minute = 0, .second = 0,
                                    .day = 1, .month = 1, .year = 24,
                                    .weekday = 1});
}
bool wall_up() { return wall_split(wall_prescalers); }

// ---------------------------------------------------------------------------
// Instruments
// ---------------------------------------------------------------------------

/// The ruler every wait and every CPU-timed span of this suite reads
/// (util/test_wait.hpp): the kernel ticker's own cycles(), the tick count
/// and the counter's position composed right across the reload
/// (util/cycle_count.hpp); it wraps at 2^32, so only differences are used.
/// It needs interrupts enabled and the tick running: nothing is timed on
/// it between Ticker::pause() and Ticker::resume().
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);
constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000UL;

void feed() { Iwdg::refresh(); }

/// AN AWAKE INTERVAL, on whichever ruler this board's `cpu_ruler` names.
/// One type for the two shapes every letter here uses - "hold this
/// window open for N milliseconds" and "how long did that take" - so the
/// choice of ruler is made ONCE and no letter repeats it. On a crystal
/// board both members are the wall arithmetic, to the operation; on a
/// board with none they are the cycle counter,
/// and NO WALL READ HAPPENS AT ALL, which is what lets these letters run
/// on a board whose RTC domain has no clock to give them.
class Span {
  public:
    Span() {
        if constexpr (cpu_ruler) {
            start_ = Ruler::now();
        } else {
            start_ = wall();
        }
    }

    bool within(uint32_t ms) const {
        if constexpr (cpu_ruler) {
            return (Ruler::now() - start_) < ms * (SysClock::hz / 1000u);
        } else {
            return wall_ms(wall_delta(start_, wall())) < ms;
        }
    }

    uint32_t ms() const {
        if constexpr (cpu_ruler) {
            return (Ruler::now() - start_) / (SysClock::hz / 1000u);
        } else {
            return wall_ms(wall_delta(start_, wall()));
        }
    }

  private:
    uint32_t start_ = 0;
};

// ---------------------------------------------------------------------------
// The LSI meter: what the wall and the slow legs run on where there is no
// crystal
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
// THE TIMER PRESCALER IS ZERO, which is where this meter differs from
// the sleep suite's: one tick is 15.6 ns, so an LSI period of about
// 32 us is some two thousand ticks and the quantization of a single
// reading is a twentieth of a per mille. Letter c judges a 1 kHz
// waveform inside half a per cent, and a wall weighed any coarser than
// that would be the thing under test.

using LsiMeter = TimIntervalMeter<Tim<16>, 0>;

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
    if (!LsiMeter::setup(0, 8)) {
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
    // setup() at PCLK: this runs at boot, with interrupts masked and no
    // tick started, so the ruler cannot serve yet. Thirty-four edges of
    // an LSI inside table 46's band (29.5 kHz at the slowest) take at most
    // 1.2 ms; the budget is 20 ms. The counter is 16 bits wide and wraps
    // every 1 ms, so it is read every turn and the 16-bit differences are
    // summed.
    constexpr uint32_t budget_counts = 20'000u * (SysClock::hz / 1'000'000u);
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
    return SysClock::hz / median;
}

/// A measurement window a transmit interrupt walks through is not a
/// measurement. The answer is dropped here: a wedged console only
/// lengthens what follows, and the window a derived bound judges (letter
/// c's period) asks brio::console_drain() itself and acts on it.
void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

bool within(uint32_t v, uint32_t lo, uint32_t hi) { return v >= lo && v <= hi; }

/// Percent difference of `v` from `want`, x10 (so 15 means 1.5 %).
uint32_t permille_off(uint32_t v, uint32_t want) {
    if (want == 0u) {
        return 0xFFFFFFFFu;
    }
    const uint32_t d = v > want ? v - want : want - v;
    return static_cast<uint32_t>((static_cast<uint64_t>(d) * 1000ULL) / want);
}

/// THE PRECONDITION OF EVERY PULL-WALKED LETTER: an input pad with
/// nothing attached goes where its own pull sends it - and the question
/// this chapter adds is whether it still does so WITH THE PAD HANDED TO
/// THE PERIPHERAL.
template <class Pin>
bool pull_walks(bool in_af, PinFunction fn) {
    if (in_af) {
        Pin::function(fn, {.pull = PinPull::up});
    } else {
        Pin::input(PinPull::up);
    }
    brio::spin_us<Ruler>(300);
    const bool high = Pin::read();
    Pin::pull(PinPull::down);
    brio::spin_us<Ruler>(300);
    const bool low = Pin::read();
    Pin::pull(PinPull::up);
    brio::spin_us<Ruler>(300);
    return high && !low;
}

/// Whether PB5 - LPTIM1_IN1, and on the desk the SPI MOSI wire to the
/// paired board (its SPI1's PB5) - follows its own pull, so that a
/// pull-walk on it means what it says. Free only while the paired board
/// leaves its end high-impedance; asked by every letter that walks it.
bool in1_free() { return pull_walks<In1Pin>(false, PinFunction::af5); }

/// Move a pull-walked pad and leave it there.
template <class Pin>
void walk(bool high, uint32_t settle_us = 60) {
    Pin::pull(high ? PinPull::up : PinPull::down);
    brio::spin_us<Ruler>(settle_us);
}

/// Bring LPTIM1 up on `src` with `p`, running continuously at ARR =
/// 0xFFFF with no interrupt at all - the plain free-running counter
/// every rate measurement here uses.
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

/// Counts made over `ms` milliseconds of this board's own ruler, modulo
/// the lap. The double read is used where it can settle and a single read
/// where it cannot - which on a counter running at one count per CPU
/// cycle is never (letter a measures exactly that).
uint16_t counter_now() {
    const std::optional<uint16_t> v = L1::count();
    return v.value_or(L1::count_raw());
}
///
/// THE COUNTER MUST BE MOVING BEFORE THE FIRST READ. A counter started a
/// moment ago has not moved yet - 26.4.7 puts three kernel clocks between
/// CNTSTRT and the first count, and letter a measures four on the 32 kHz
/// root (122 us) - so a first read taken at once is a count of zero
/// followed by a late start, and the span comes out four counts short
/// (0.9 per mille on 100 ms of LSE, every run). The wait is one kernel
/// clock on a running counter, and a counter that never moves within 10 ms
/// answers nothing.
std::optional<uint32_t> counts_over(uint32_t ms) {
    const uint16_t z = L1::count_raw();
    if (!brio::wait_until<Ruler>([z] { return L1::count_raw() != z; }, 10'000)) {
        return std::nullopt;
    }
    const uint16_t a = counter_now();
    const Span w;
    while (w.within(ms)) {
    }
    const uint16_t b = counter_now();
    return static_cast<uint32_t>((static_cast<uint32_t>(b) - a) & 0xFFFFu);
}

// ---- THE BANDS A COUNTED RATE IS JUDGED IN ---------------------------------
//
// Every PCLK-derived rate here is HSI16's (SYSCLK is the PLL over HSI16),
// and HSI16 is a rate DS13560 table 44 bounds: 15.88..16.08 MHz at 3.0 V
// and 30 C, drift -1..+1 % over 0..85 C and -0.1..+0.05 % over VDD -
// 15.705..16.249 MHz, -1.85 % .. +1.56 % (rounded outward, parts per ten
// thousand below). The LSI is table 46's 29.5..34 kHz.
constexpr uint32_t e4 = 10'000u;
constexpr uint32_t hsi_slow_e4 = 185;   ///< HSI16 at most 1.85 % slow (table 44)
constexpr uint32_t hsi_fast_e4 = 156;   ///< HSI16 at most 1.56 % fast (table 44)
/// A rate of `nominal` on an HSI16-derived clock: its lowest and highest.
constexpr uint32_t hsi_low(uint32_t nominal) {
    return static_cast<uint32_t>((static_cast<uint64_t>(nominal) * (e4 - hsi_slow_e4)) / e4);
}
constexpr uint32_t hsi_high(uint32_t nominal) {
    return static_cast<uint32_t>(
        (static_cast<uint64_t>(nominal) * (e4 + hsi_fast_e4) + e4 - 1u) / e4);
}

struct Band {
    uint32_t lo;
    uint32_t hi;
};
/// What a count over `ms` of the wall reads, scaled to a second, for a
/// clock whose true rate lies in rate_lo..rate_hi - derived. The window
/// opens on one wall reading and closes on the first reading at or past
/// `ms` - `need` ticks, 3277 of 1/32768 s for 100 ms on the crystal - so
/// it is more than need - 1 ticks long and, with the closing poll turn
/// and the two counter reads outside it each under a tick, less than
/// need + 4. The count quantizes by one either way. A clock on the wall's
/// own root (`same_root`) carries nothing more; any other clock on the
/// crystal wall carries nothing more either; on an LSI wall the real
/// length of a tick also carries the LSI's move since its boot
/// measurement inside table 46's band and the median's one count in 2000:
/// a factor of 29.5/34 x (1 - 1/2000) = 0.8672 to 34/29.5 x (1 + 1/2000)
/// = 1.1532. On the crystal, 100 ms of the LSE reads 32750..32830 Hz.
Band counted_band(uint32_t rate_lo, uint32_t rate_hi, uint32_t ms = 100,
                  bool same_root = false) {
    const uint32_t hz = wall_hz();
    const uint32_t need = (hz * ms + 999u) / 1000u;
    const uint32_t scale = 1000u / ms;
    const bool exact = wall_on_lse || same_root;
    const uint64_t lo_e4 = exact ? e4 : 8672u;
    const uint64_t hi_e4 = exact ? e4 : 11532u;
    const uint64_t den = static_cast<uint64_t>(hz) * e4;
    const uint32_t lo_n =
        static_cast<uint32_t>((static_cast<uint64_t>(rate_lo) * (need - 1u) * lo_e4) / den);
    const uint32_t hi_n =
        static_cast<uint32_t>((static_cast<uint64_t>(rate_hi) * (need + 4u) * hi_e4) / den);
    return Band{lo_n > 0u ? (lo_n - 1u) * scale : 0u, (hi_n + 2u) * scale};
}

/// Whether TIM7 - the other owner of LPTIM2's vector - is up. The shared
/// handler asks before it calls that body: a timer whose bus clock is
/// closed does not answer register reads (5.2.17), and a handler is not
/// the place to find out what it answers instead.
volatile bool tim7_live = false;

/// TIM7 put back where there is one, and nothing where there is not -
/// the gated leg's own release, since `quiet_everything()` is a plain
/// function and may not SPELL an absent instance.
template <bool present = tim_present(7)>
void quiet_tim7() {
    if constexpr (present) {
        Tim7<present>::release();
    }
}

/// The comparator off, on a part that has one. PA1 is put back to analog
/// either way: it is a pad this suite drives whether or not anything
/// reads it.
void quiet_comparator() {
#if defined(COMP1_BASE)
    (void)C1::enable(false);
#endif
    PadA1::analog();
}

/// Everything this suite ever claims, put back: pads to analog, both
/// timers reset, the comparator off, the DMA quiet.
void quiet_everything() {
    // THE NVIC LINE FIRST, and it is not tidiness: letter h leaves the
    // sleep site's handler armed, and a later letter that configured an
    // interrupt would find its flags SWEPT by that handler before it
    // could look at them. (It did - letter i measured a flag as already
    // clear and called the driver's refusal a failure.)
    Nvic::disable(L1::irq());
    Nvic::disable(L2::irq());
    Nvic::clear_pending(L1::irq());
    Nvic::clear_pending(L2::irq());
    (void)L1::wake_line(false);
    (void)L2::wake_line(false);
    OutPad::release();
    In1Pad::release();
    EtrPad::release();
    In2Pad::release();
    Out2Pad::release();
    In1Pad2::release();
    Etr2Pad::release();
    tim7_live = false;
    quiet_tim7();
    L1::init();
    L1::release();
    L2::init();
    L2::release();
    quiet_comparator();
    Gen0::release();
    EdgeCh::stop();
}

// ---------------------------------------------------------------------------
// Shared ISR state
// ---------------------------------------------------------------------------

/// Which body the shared TIM6/DAC/LPTIM1 vector runs. Both are compiled
/// and only one is right at a time, so every letter that drives LPTIM1
/// by hand says so: a letter that inherits the previous one's handler
/// measures a wake that never happened the way it thought.
volatile bool site_round = false;
/// The site's vector entries (letter h's stale-compare leg reads them).
volatile uint32_t site_isrs = 0;
volatile bool kernel_live = false;
volatile uint32_t lptim_irqs = 0;
volatile uint32_t lptim_served0 = 0;
volatile uint32_t lptim_served1 = 0;
/// LPTIM_ISR read in the handler IMMEDIATELY AFTER the ICR store - the
/// witness of whether a flag clear crosses into the kernel clock domain
/// before the handler can return.
volatile uint32_t lptim_isr_after0 = 0;
volatile uint32_t lptim_wall = 0;

/// Letter j's half of the shared TIM7/LPTIM2 vector.
volatile uint32_t l2_irqs = 0;
volatile uint32_t l2_served = 0;
volatile uint32_t t7_irqs = 0;
volatile uint32_t t7_served = 0;

// ---------------------------------------------------------------------------
// The kernel half (letter h)
// ---------------------------------------------------------------------------

struct Blip {};
struct Woke {};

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

/// THE SITE'S SOURCE IS A COMPILE-TIME CONFIGURATION AND THE ROOT IS A
/// BOARD FACT (`slow_clock` answers it at run time for everything else):
/// every board this suite is built for fits a crystal, so the site takes
/// the LSE.
/// The site converts with a STATED rate, and every promise it makes -
/// late, never early - holds only while that statement is at or ABOVE
/// the true rate; a board on LSI would state the crystal's 32768 (some
/// per cent above any die of table 46) and letter h would scale its WALL
/// bands by the measured ratio, which it still does - on a crystal the
/// ratio is one and the bands are literally the ones below.
constexpr LptimTimedSleepConfig site_cfg{.instance = 1,
                                         .source = LptimClock::lse,
                                         .rate_hz = 32'768,
                                         .prescaler = LptimPrescaler::div32};
using Site = Stm32g0LptimTimedSleepSite<P, SysClock, site_cfg>;
using PlainSite = Stm32g0SleepSite<SysClock>;
using Manager = PowerManager<P, Site, PowerConfig{}, Probe>;
using K = Tenuto<P, Probe, Manager>;

/// The WALL span a deadline of `ms` kernel milliseconds is expected to
/// take. The site places its alarm with the STATED rate and the wall
/// reads on the root's REAL one, so a statement above the truth - the
/// contract's own direction - makes every nap proportionally long in the
/// world while staying right in kernel ticks. On a crystal the two rates
/// are the same number and this is the identity, which is why letter h's
/// bands below are literally the ones written there.
uint32_t site_span_ms(uint32_t ms) {
    return static_cast<uint32_t>((static_cast<uint64_t>(ms) * Site::rate_hz) /
                                 slow_hz);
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
            // util/power.hpp's convention, and with a Stop it is
            // LOAD-BEARING: a wake path with nothing to say says it with
            // SleepRequested{none}. Without it the site is never
            // disarmed, the clock stays at 16 MHz and the kernel's tick
            // stays paused - so nothing matures, ever.
            ++woke;
            post<Manager>(SleepRequested{SleepDepth::none,
                                         reply_to<Probe, SleepVote>()});
            return handled();
        },
        [](Blip) {
            ++blips;
            blip_wall = wall();
            post<Manager>(SleepRequested{SleepDepth::none,
                                         reply_to<Probe, SleepVote>()});
            return handled();
        });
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

// =============================================================================
// a - the block
// =============================================================================
void ta_block() {
    feed();
    quiet_everything();
    (void)wall_up();

    // THE GATE. 5.2.17: a peripheral whose bus clock is off does not
    // answer register reads. What it answers instead is a fact about
    // this bus, printed rather than assumed.
    L1::bus_clock(false);
    const uint32_t closed = L1::regs().ARR;
    L1::init();
    const uint32_t isr = L1::regs().ISR;
    const uint32_t ier = L1::regs().IER;
    const uint32_t cfgr = L1::regs().CFGR;
    const uint32_t cr = L1::regs().CR;
    const uint32_t cmp = L1::regs().CMP;
    const uint32_t arr = L1::regs().ARR;
    const uint32_t cnt = L1::regs().CNT;
    const uint32_t cfgr2 = L1::regs().CFGR2;
    print(serial, "  ARR through the CLOSED bus gate reads ", hex(closed),
          "; open and RCC-reset: ISR=", hex(isr), " IER=", hex(ier), " CFGR=",
          hex(cfgr), " CR=", hex(cr), " CMP=", hex(cmp), " ARR=", hex(arr),
          " CNT=", hex(cnt), " CFGR2=", hex(cfgr2), crlf);
    bench.verdict("out of its RCC reset every register reads table 147's own "
                  "value - and ARR's is ONE, the only nonzero reset value in "
                  "the block",
                  isr == 0u && ier == 0u && cfgr == 0u && cr == 0u &&
                      cmp == 0u && arr == 1u && cnt == 0u && cfgr2 == 0u);

    // CFGR2's two fields: the header draws them FOUR bits wide where
    // 26.7.9 draws them two. Which is right is a question only the
    // silicon answers.
    L1::regs().CFGR2 = 0xFFFFFFFFu;
    const uint32_t cfgr2_all = L1::regs().CFGR2;
    L1::regs().CFGR2 = 0;
    print(serial, "  CFGR2 written all ones reads back ", hex(cfgr2_all),
          " (26.7.9 draws IN1SEL[1:0] and IN2SEL[1:0]; the device header "
          "declares FOUR bits each)", crlf);
    bench.verdict("A DOCUMENTARY DISPUTE SETTLED BY EXPERIMENT: CFGR2 keeps "
                  "EIGHT bits, so IN1SEL and IN2SEL are four bits wide as the "
                  "device header declares them and NOT the two bits 26.7.9 "
                  "draws - the two upper codes of each are simply unnamed",
                  cfgr2_all == 0xFFu);

    // THE PADS, before anything rests on them. The question: does a pad
    // handed to a peripheral INPUT still follow its own pull?
    Rcc::io_clock('B', true);
    const bool out_plain = pull_walks<OutPin>(false, PinFunction::af5);
    const bool in1_plain = pull_walks<In1Pin>(false, PinFunction::af5);
    const bool etr_plain = pull_walks<EtrPin>(false, PinFunction::af5);
    const bool in2_plain = pull_walks<In2Pin>(false, PinFunction::af5);
    const bool in1_af = pull_walks<In1Pin>(true, PinFunction::af5);
    const bool etr_af = pull_walks<EtrPin>(true, PinFunction::af5);
    const bool in2_af = pull_walks<In2Pin>(true, PinFunction::af5);
    In1Pin::analog();
    EtrPin::analog();
    In2Pin::analog();
    OutPin::analog();
    print(serial, "  pull-walk as plain inputs: PB0 ", out_plain, " PB5 ",
          in1_plain, " PB6 ", etr_plain, " PB7 ", in2_plain,
          "; under AF5 (the LPTIM's own function): PB5 ", in1_af, " PB6 ",
          etr_af, " PB7 ", in2_af, crlf);
    // PB5 IS ALSO THE DESK'S SPI MOSI WIRE (in1_free()): a held PB5 is
    // printed and skipped, here and in letters d and f, and the other
    // three pads are judged alone.
    if (!in1_plain) {
        print(serial, "  PB5 does not follow its own pull: something outside holds it", crlf);
        bench.skip("PB5 is held from outside (the desk's SPI wire): its pull-walk, here "
                   "and in letters d and f, needs it free");
    }
    bench.verdict(in1_plain ? "all four LPTIM1 pads are free on this board: each follows "
                              "its own internal pull between the rails"
                            : "the three LPTIM1 pads off the desk's SPI wire are free: "
                              "each follows its own internal pull between the rails",
                  out_plain && etr_plain && in2_plain);
    bench.verdict("AND THE PULL SURVIVES THE HANDOVER: a pad given to an LPTIM "
                  "INPUT function still walks between the rails, which is what "
                  "makes every stimulus of this suite wireless",
                  (in1_af || !in1_plain) && etr_af && in2_af);

    // THE FOUR KERNEL CLOCKS, each weighed on this board's own ruler -
    // the crystal wall where there is one, the CPU's cycle counter where
    // there is not.
    // Each row's band is the true rate its document allows, read through
    // counted_band()'s window arithmetic.
    struct Src {
        const char* name;
        LptimClock code;
        LptimPrescaler presc;
        uint32_t nominal;   // the counter's expected rate
        uint32_t rate_lo;   // the lowest true rate its document allows
        uint32_t rate_hi;   // and the highest
    };
    const Src sources[] = {
        // LSE against a wall that IS the LSE: this measures the
        // arithmetic and the prescaler, not the crystal - the band is the
        // window's alone.
        {"LSE", LptimClock::lse, LptimPrescaler::div1, 32'768, 32'768, 32'768},
        // LSI: DS13560 table 46 bounds it at 29.5..34 kHz.
        {"LSI", LptimClock::lsi, LptimPrescaler::div1, lsi_nominal, 29'500,
         34'000},
        // HSI16 divided by 128: 125 kHz, inside table 44's band.
        {"HSI16/128", LptimClock::hsi16, LptimPrescaler::div128, 125'000,
         hsi_low(125'000), hsi_high(125'000)},
        // PCLK is SYSCLK here, 64 MHz on the PLL over HSI16, divided by
        // 128 = 500 kHz: the same oscillator, so the same band.
        {"PCLK/128", LptimClock::pclk, LptimPrescaler::div128, 500'000,
         hsi_low(500'000), hsi_high(500'000)},
    };
    Rcc::lsi_enable(true);
    (void)Rcc::lsi_wait_ready();
    bool rates_ok = true;
    for (const Src& s : sources) {
        feed();
        // THE ONE ROW A BOARD CAN LACK. LSE is a crystal, not a
        // peripheral: where none starts, the row is not a failure of the
        // multiplexer but an absence of a signal, and the leg says so
        // instead of counting a counter that never moves.
        if (s.code == LptimClock::lse && !wall_on_lse) {
            bench.skip("the LSE row needs a crystal, and LSERDY never rose on this "
                       "board (the boot line says so) - the other three rows below "
                       "are the ones this board can put a signal on");
            continue;
        }
        if (!free_run(s.code, s.presc)) {
            rates_ok = false;
            continue;
        }
        const std::optional<uint32_t> n = counts_over(100);
        const uint32_t hz = n.has_value() ? *n * 10u : 0u;
        const Band b = counted_band(s.rate_lo, s.rate_hi, 100u, s.code == slow_clock);
        print(serial, "  kernel clock ", s.name, ": ", hz,
              " counts a second (nominal ", s.nominal, ", off by ",
              permille_off(hz, s.nominal), " per mille; the band ", b.lo, "..", b.hi, ")",
              crlf);
        rates_ok = rates_ok && within(hz, b.lo, b.hi);
    }
    bench.verdict("every kernel clock of RCC_CCIPR.LPTIM1SEL this board can "
                  "supply a root for drives the counter, and each lands inside "
                  "its own document's band - all four where a crystal is "
                  "fitted, and the LSE row named and skipped where none is",
                  rates_ok);

    // THE ENABLE AND START LATENCIES, on the 32 kHz root where they are
    // tens of microseconds and at PCLK where they are nothing. 26.4.13
    // says two counter clocks after ENABLE; 26.4.7 says three kernel
    // clocks between CNTSTRT and the counter really moving.
    uint32_t arr_us_at[2] = {0, 0};
    uint32_t move_us_at[2] = {0, 0};
    bool counters_moved = true;
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        feed();
        const LptimClock src = leg == 0u ? slow_clock : LptimClock::pclk;
        const char* name = leg == 0u ? slow_name() : "PCLK";
        const uint32_t kernel_hz = leg == 0u ? slow_hz : SysClock::hz;
        L1::init();
        L1::kernel_clock(src);
        (void)L1::configure({.prescaler = LptimPrescaler::div1});
        console_drain();
        const uint32_t t0 = Ruler::now();
        L1::enable();
        (void)L1::set_arr(0xFFFFu);
        (void)L1::wait_arr_ok();
        const uint32_t t_arr = Ruler::now();
        (void)L1::start_continuous();
        // Three kernel clocks by 26.4.7, about 100 us on the 32 kHz root:
        // 10 ms of budget, and the verdict needs the counter to move.
        const bool moved = brio::wait_until<Ruler>([] { return L1::count_raw() != 0u; }, 10'000);
        const uint32_t t_move = Ruler::now();
        counters_moved = counters_moved && moved;
        arr_us_at[leg] = (t_arr - t0) / cycles_per_us;
        move_us_at[leg] = (t_move - t_arr) / cycles_per_us;
        const uint32_t kernel_ns = 1'000'000'000UL / kernel_hz;
        print(serial, "  ", name, ": enable + the first ARR write to ARROK ",
              arr_us_at[leg], " us; CNTSTRT to the counter moving ",
              move_us_at[leg], " us (one kernel clock is ", kernel_ns, " ns)",
              crlf);
    }
    // THE VERDICT JUDGES THE COMPARISON ITS OWN SENTENCE MAKES. "Tens of
    // microseconds" is read as at least ten, and "instant on PCLK" as
    // under ten - one period of a 32 kHz root being some 30 us and one
    // PCLK period 15 ns, the two legs cannot land in the same decade
    // unless the latency is the APB's, which is the thing being denied.
    bench.verdict("the enable and the software start both cost REAL KERNEL "
                  "CLOCKS, not APB ones: on the 32 kHz root the same two steps "
                  "that are instant on PCLK take tens of microseconds",
                  counters_moved && arr_us_at[0] >= 10u && move_us_at[0] >= 10u &&
                      arr_us_at[1] < 10u && move_us_at[1] < 10u);

    // THE WRITE HANDSHAKE, in CPU cycles. The chapter gives no number.
    uint32_t cmp_cycles_at[2] = {0, 0};
    uint32_t arr_cycles_at[2] = {0, 0};
    bool handshakes_landed = true;
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        feed();
        const LptimClock src = leg == 0u ? slow_clock : LptimClock::pclk;
        const char* name = leg == 0u ? slow_name() : "PCLK";
        (void)free_run(src, LptimPrescaler::div1);
        console_drain();
        (void)L1::clear_flags(LptimFlag::cmpok | LptimFlag::arrok);
        const uint32_t c0 = Ruler::now();
        (void)L1::set_cmp(1234);
        const bool ok_cmp = L1::wait_cmp_ok();
        const uint32_t c1 = Ruler::now();
        (void)L1::clear_flags(LptimFlag::cmpok);
        const uint32_t a0 = Ruler::now();
        (void)L1::set_arr(0xFFF0u);
        const bool ok_arr = L1::wait_arr_ok();
        const uint32_t a1 = Ruler::now();
        (void)L1::clear_flags(LptimFlag::arrok);
        cmp_cycles_at[leg] = c1 - c0;
        arr_cycles_at[leg] = a1 - a0;
        handshakes_landed = handshakes_landed && ok_cmp && ok_arr;
        print(serial, "  ", name, ": CMP write to CMPOK ", cmp_cycles_at[leg],
              " cycles, ARR write to ARROK ", arr_cycles_at[leg], " cycles",
              ok_cmp && ok_arr ? "" : " (A FLAG NEVER ROSE)", crlf);
    }
    // Again the sentence is the predicate: "thousands" on the 32 kHz
    // clock, "a handful" on PCLK. Both flags must also really have
    // risen, or the numbers are the bound of a poll that gave up.
    bench.verdict("26.4.11's latency is real and is the KERNEL clock's: the "
                  "same write costs thousands of CPU cycles on a 32 kHz clock "
                  "and a handful on PCLK",
                  handshakes_landed && cmp_cycles_at[0] >= 1000u &&
                      arr_cycles_at[0] >= 1000u && cmp_cycles_at[1] < 1000u &&
                      arr_cycles_at[1] < 1000u);

    // A FORBIDDEN WRITE IS NOT ONE THING ON THIS FAMILY. 26.7.4 says
    // CFGR is disabled-only; whether the silicon drops such a store or
    // takes it is measured.
    (void)free_run(LptimClock::pclk, LptimPrescaler::div1);
    const uint32_t cfgr_before = L1::regs().CFGR;
    L1::regs().CFGR = cfgr_before | (7u << LPTIM_CFGR_PRESC_Pos);
    const uint32_t cfgr_after = L1::regs().CFGR;
    const bool refused = !L1::configure({.prescaler = LptimPrescaler::div8});
    print(serial, "  CFGR while ENABLED: ", hex(cfgr_before), " -> wrote ",
          hex(cfgr_before | (7u << LPTIM_CFGR_PRESC_Pos)), " -> reads ",
          hex(cfgr_after), crlf);
    bench.verdict("A FORBIDDEN WRITE IS NOT ONE THING ON THIS FAMILY: 26.7.4 says CFGR "
                  "must only be modified while the LPTIM is disabled, and the "
                  "store LANDS anyway - the register takes it, and what the "
                  "chapter forbids is what the COUNTER then does with it",
                  cfgr_after != cfgr_before);
    bench.verdict("so the refusal has to be the driver's: configure() returns "
                  "false and writes nothing while the block is enabled",
                  refused);

    // 26.4.7's other note: a start written while DISABLED is discarded.
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    (void)L1::configure({});
    const bool start_refused = !L1::start_continuous();
    L1::regs().CR = LPTIM_CR_CNTSTRT;     // by hand, past the refusal
    const uint32_t cr_after = L1::regs().CR;
    L1::enable();
    brio::spin_us<Ruler>(200);
    const uint16_t after_enable = L1::count_raw();
    print(serial, "  CNTSTRT written while disabled: CR reads ", hex(cr_after),
          " and after ENABLE the counter is at ", after_enable, crlf);
    bench.verdict("a start written while the timer is disabled is DISCARDED BY "
                  "HARDWARE (26.4.7), so enabling afterwards does not start a "
                  "count - and the driver refuses the write in the first place",
                  start_refused && cr_after == 0u && after_enable == 0u);

    // THE DOUBLE-READ RULE, counted rather than claimed - and the
    // finding is that 26.7.8's rule has TWO reasons behind it, only one
    // of which the chapter names.
    struct ReadLeg {
        const char* name;
        LptimClock src;
        LptimPrescaler presc;
    };
    const ReadLeg read_legs[] = {
        {"the 32 kHz root /1 (asynchronous, ~30 us a count)", slow_clock,
         LptimPrescaler::div1},
        {"PCLK /128 (synchronous, 2 us a count)", LptimClock::pclk,
         LptimPrescaler::div128},
        {"PCLK /1 (synchronous, ONE CYCLE a count)", LptimClock::pclk,
         LptimPrescaler::div1},
    };
    uint32_t disagreements[3] = {0, 0, 0};
    bool has_value[3] = {false, false, false};
    uint8_t idx = 0;
    for (const ReadLeg& leg : read_legs) {
        feed();
        (void)free_run(leg.src, leg.presc);
        console_drain();
        constexpr uint32_t samples = 2000;
        for (uint32_t i = 0; i < samples; ++i) {
            const uint16_t a = L1::count_raw();
            const uint16_t b = L1::count_raw();
            if (a != b) {
                ++disagreements[idx];
            }
        }
        has_value[idx] = L1::count().has_value();
        print(serial, "  ", leg.name, ": two consecutive CNT reads disagreed ",
              disagreements[idx], " times in ", samples, "; count() ",
              has_value[idx] ? "answered" : "GAVE NOTHING", crlf);
        ++idx;
    }
    // HOW MANY of the 2000 pairs disagree on the 32 kHz root is printed,
    // not judged: it is the number of asynchronous edges (and incoherent
    // reads) that land between the two reads of a pair, which depends on a
    // loop period and an incoherence rate no document states. What count()
    // must do with a moving asynchronous counter - hand back a value the
    // two reads agree on - is the verdict.
    bench.verdict("26.7.8's double read on an asynchronous kernel clock: on the "
                  "32 kHz root some raw pairs disagree (the count printed) and "
                  "count() still hands back a value two reads agree on",
                  has_value[0]);
    bench.verdict("BUT THE RULE HAS A SECOND REASON THE CHAPTER DOES NOT NAME: "
                  "with the counter clocked at ONE COUNT PER CPU CYCLE the two "
                  "reads NEVER agree - not because the value is incoherent but "
                  "because it has moved - so count() gives nothing there and "
                  "count_raw() is the only reader that means anything on a "
                  "fast synchronous clock",
                  disagreements[2] == 2000u && !has_value[2] &&
                      disagreements[1] < 2000u && has_value[1]);

    quiet_everything();
}

// =============================================================================
// b - counting
// =============================================================================
void tb_counting() {
    feed();
    quiet_everything();

    // THE EIGHT PRESCALER RATIOS. The kernel clock is PCLK and the ruler
    // is the CPU's own cycle counter, so each window is sized to give
    // about four thousand counts whatever the divider is.
    bool ratios_ok = true;
    for (uint8_t p = 0; p < 8u; ++p) {
        feed();
        const LptimPrescaler presc = static_cast<LptimPrescaler>(p);
        if (!free_run(LptimClock::pclk, presc)) {
            ratios_ok = false;
            continue;
        }
        const uint32_t window = 4096u * lptim_prescaler_divider(presc);
        console_drain();
        // Each count read is followed at once by a cycle read, so the two
        // pairs carry the same skew and the window MEASURED between them is
        // the one the counts span - the polling loop overshoots the nominal
        // window by its own granularity, which a nominal comparison would
        // charge to the prescaler.
        const uint16_t a = L1::count_raw();
        const uint32_t t0 = Ruler::now();
        while (Ruler::now() - t0 < window) {
        }
        const uint16_t b = L1::count_raw();
        const uint32_t spanned = Ruler::now() - t0;
        const uint32_t counts = static_cast<uint32_t>((b - a) & 0xFFFFu);
        const uint32_t want = spanned / lptim_prescaler_divider(presc);
        const uint32_t off = permille_off(counts, want);
        print(serial, "  /", lptim_prescaler_divider(presc), ": ", counts,
              " counts in ", spanned, " cycles (want ", want, ", off ", off,
              " per mille)", crlf);
        // What is left is the few cycles between a count and its cycle
        // read, a count at /1 and nothing at /128.
        ratios_ok = ratios_ok && off < (p == 0u ? 40u : 20u);
    }
    bench.verdict("table 143's eight dividing factors are exact: the same "
                  "window gives the same count at every one of them",
                  ratios_ok);

    // CONTINUOUS AGAINST ONE-SHOT, and the two on-the-fly switches
    // 26.4.8 promises.
    feed();
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    (void)L1::configure({.prescaler = LptimPrescaler::div128});
    L1::enable();
    (void)L1::set_arr(999);
    (void)L1::wait_arr_ok();
    (void)L1::clear_flags(LptimFlag::all);
    (void)L1::start_single();
    brio::spin_us<Ruler>(6000);   // 1000 counts at 500 kHz is 2 ms; three of them
    const uint16_t single_1 = L1::count_raw();
    brio::spin_us<Ruler>(4000);
    const uint16_t single_2 = L1::count_raw();
    const bool arrm_once = (L1::status() & LptimFlag::arrm) != 0u;
    print(serial, "  one-shot at ARR = 999: the counter reads ", single_1,
          " and, four milliseconds later, ", single_2, crlf);
    bench.verdict("SNGSTRT stops the counter at the ARR match and it stays "
                  "stopped - one pass and no more (26.4.8)",
                  single_1 == single_2 && arrm_once);

    (void)L1::start_continuous();
    brio::spin_us<Ruler>(6000);
    const uint16_t cont_1 = L1::count_raw();
    brio::spin_us<Ruler>(2000);
    const uint16_t cont_2 = L1::count_raw();
    bench.verdict("...and a CNTSTRT written into that stopped one-shot "
                  "restarts it in Continuous mode, on the fly",
                  cont_1 != cont_2 || cont_2 != single_2);

    (void)L1::start_single();
    brio::spin_us<Ruler>(8000);
    const uint16_t back_1 = L1::count_raw();
    brio::spin_us<Ruler>(4000);
    const uint16_t back_2 = L1::count_raw();
    print(serial, "  the switch back: continuous read ", cont_1, "/", cont_2,
          ", then SNGSTRT stopped it at ", back_1, "/", back_2, crlf);
    bench.verdict("and a SNGSTRT written into a RUNNING continuous count "
                  "stops it at the next ARR match - both of 26.4.8's switch "
                  "sentences, measured",
                  back_1 == back_2);

    // COUNTRST's synchronization cost, counted on the 32 kHz root where
    // a kernel clock is some 30 us and the reads themselves cost nothing.
    feed();
    (void)free_run(slow_clock, LptimPrescaler::div1);
    brio::spin_us<Ruler>(2000);
    console_drain();
    const uint16_t before = counter_now();
    const bool reset_ok = L1::reset_count();
    uint16_t peak = before;
    // The reset lands three kernel clocks after the write (26.4.14), about
    // 100 us on the 32 kHz root: 5 ms of budget, and the verdict needs it
    // to have landed. Every read is the double read (26.7.8): a single
    // read of the asynchronous counter can be incoherent, and one such
    // read would end the wait or raise the peak by itself.
    const bool reset_landed = brio::wait_until<Ruler>(
        [&] {
            const uint16_t c = counter_now();
            if (c < before) {
                return true;
            }
            if (c > peak) {
                peak = c;
            }
            return false;
        },
        5'000);
    const uint32_t extra = static_cast<uint32_t>(peak - before);
    const bool second_refused = !(L1::count_reset_pending() && L1::reset_count());
    // THE BAND, DERIVED: the reset lands three kernel clocks after the
    // write (26.4.14), so the counter takes at least one more edge and at
    // most three; the call between the first read and the write is a few
    // microseconds against a 30 us kernel clock, room for one edge more:
    // 1..4.
    print(serial, "  COUNTRST at ", before, ": the counter reached ", peak,
          " before the reset landed - ", extra,
          " extra pulses (26.4.14 says three kernel clocks; the band 1..4)", crlf);
    bench.verdict("COUNTRST really is synchronous: the counter takes a few "
                  "more pulses before the reset lands, which is 26.4.14's own "
                  "sentence with a number on it",
                  reset_ok && reset_landed && extra >= 1u && extra <= 4u);
    bench.verdict("and a second COUNTRST while the first still stands is "
                  "refused (26.7.5's Caution, which no hardware enforces)",
                  second_refused);

    // RSTARE: the read IS the reset.
    feed();
    (void)free_run(slow_clock, LptimPrescaler::div1);
    brio::spin_us<Ruler>(2000);
    const bool rstare_ok = L1::reset_on_read(true);
    const uint16_t r1 = L1::count_raw();
    brio::spin_us<Ruler>(200);
    const uint16_t r2 = L1::count_raw();
    (void)L1::reset_on_read(false);
    print(serial, "  RSTARE on: two reads 200 us apart gave ", r1, " and ", r2,
          crlf);
    bench.verdict("RSTARE makes every read of CNT reset it, which is why "
                  "count()'s double read is IMPOSSIBLE in that mode and "
                  "count_raw() is the only legal reader (26.4.14)",
                  rstare_ok && r1 > 8u && r2 < 16u);

    // PRELOAD, measured as WHEN a new period takes effect. The witness
    // is the ARRM flag's own timing on this board's ruler - AND THE
    // PERIOD IS SIZED FROM THE ROOT'S MEASURED RATE rather than written
    // as a constant, so "100 ms" is a hundred milliseconds on a crystal
    // and on an RC alike. (On the crystal the arithmetic gives back 3275
    // and 1637, to the count.)
    const uint16_t tenth_arr = static_cast<uint16_t>(slow_hz / 10u - 1u);
    const uint16_t half_arr = static_cast<uint16_t>(slow_hz / 20u - 1u);
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        feed();
        const bool preload = leg == 1u;
        L1::init();
        L1::kernel_clock(slow_clock);
        (void)L1::configure({.prescaler = LptimPrescaler::div1,
                             .preload = preload});
        L1::enable();
        (void)L1::set_arr(tenth_arr);      // one tenth of a second
        (void)L1::wait_arr_ok();
        (void)L1::clear_flags(LptimFlag::all);
        (void)L1::start_continuous();
        // Each wait below is for one period, 100 ms at the longest (110 on
        // an LSI at table 46's floor): 300 ms of budget each, and the
        // verdict needs all three flags.
        const auto arrm_up = [] { return (L1::status() & LptimFlag::arrm) != 0u; };
        // Land on a period boundary first.
        const bool boundary = brio::wait_until<Ruler>(arrm_up, 300'000);
        (void)L1::clear_flags(LptimFlag::arrm | LptimFlag::arrok);
        (void)L1::set_arr(half_arr);       // half the period
        const Span s0;
        const bool next_seen = brio::wait_until<Ruler>(arrm_up, 300'000);
        const uint32_t first = s0.ms();
        (void)L1::clear_flags(LptimFlag::arrm);
        const Span s1;
        const bool after_seen = brio::wait_until<Ruler>(arrm_up, 300'000);
        const uint32_t second = s1.ms();
        const bool flags_seen = boundary && next_seen && after_seen;
        print(serial, "  PRELOAD ", preload ? "1" : "0",
              ": after halving ARR the next period was ", first,
              " ms and the one after ", second, " ms", crlf);
        if (!preload) {
            bench.verdict("with PRELOAD clear an ARR write is taken AT ONCE - "
                          "the very next period is already the new one",
                          flags_seen && within(first, 45u, 55u) &&
                              within(second, 45u, 55u));
        } else {
            bench.verdict("with PRELOAD set it is taken AT THE END OF THE "
                          "CURRENT PERIOD (26.4.11) - the next period is still "
                          "the old one and only the one after is new",
                          flags_seen && within(first, 95u, 105u) &&
                              within(second, 45u, 55u));
        }
    }

    quiet_everything();
}

// =============================================================================
// c - the waveform
// =============================================================================

/// Sample LPTIM1_OUT through GPIOB's IDR - the pad's input buffer stays
/// live in alternate mode (7.3.1), so a driven waveform is readable.
/// THE LOOP MUST NOT BRANCH on what it reads: a branch makes its
/// duration depend on the level and biases the answer.
///
/// WHAT THE SAMPLER RESOLVES, derived. The loop is six instructions in
/// the release listing (an IOPORT load, four single-cycle operations, a
/// taken branch; seven in pad_out2_permille(), which shifts the pin down):
/// L cycles a sample, 7 to 9 from the cache and under 21 even if every
/// fetch waited on the flash. A 64 kHz waveform here is 1000 cycles, so the phases the
/// samples land on are gcd(L, 1000) cycles apart - at most 20 for any L
/// under 21 - and a duty read on that lattice is off by at most half a
/// step, 10 per mille. The kernel tick's handler (under 200 cycles, the
/// figure letter c's period states) takes the CPU for at most 200 of the
/// tick's 64000 cycles, and since a tick is exactly 64 periods of the
/// waveform it always lands on the same phase: the samples it removes
/// bias the reading by at most 3 per mille. The rounding and the edge an
/// input sample can catch half-way add 1. So a reading is within 14 per
/// mille of the true duty - enough to tell 250 from 750 or 0 from a
/// quarter, and not one tick in a thousand from the next.
constexpr uint32_t sampler_permille = 14;

uint32_t pad_permille(uint32_t samples) {
    uint32_t high = 0;
    for (uint32_t i = 0; i < samples; ++i) {
        high += (Port<'B'>::in() >> 0) & 1u;   // PB0 = LPTIM1_OUT
    }
    return (high * 1000u + samples / 2u) / samples;
}

/// Bring LPTIM1 up as a 64 kHz PWM on PB0 - the rate the pad sampler
/// wants. THE WAVEFORM HAS TO BE FAST: the sampling loop is a fixed-rate
/// sampler, so it must cross HUNDREDS of periods for the aliasing
/// between the two rates to average out: a 1 kHz waveform sampled over
/// three periods reads a 500 per mille duty as 552.
bool pwm_64k(uint16_t compare, bool inverted = false) {
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    if (!L1::configure({.prescaler = LptimPrescaler::div1,
                        .output_inverted = inverted})) {
        return false;
    }
    L1::enable();
    if (!L1::set_arr(999) || !L1::wait_arr_ok()) {
        return false;
    }
    (void)L1::clear_flags(LptimFlag::all);
    if (!L1::set_cmp(compare) || !L1::wait_cmp_ok()) {
        return false;
    }
    (void)L1::clear_flags(LptimFlag::cmpok);
    return L1::start_continuous();
}

void tc_waveform() {
    feed();
    quiet_everything();
    OutPad::claim();

    // The arithmetic 26.4.10 describes in words. PCLK/128 = 500 kHz,
    // ARR = 499, so a period is 1 kHz if a period is ARR + 1 ticks.
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    (void)L1::configure({.prescaler = LptimPrescaler::div128});
    L1::enable();
    (void)L1::set_arr(499);
    (void)L1::wait_arr_ok();
    (void)L1::clear_flags(LptimFlag::all);
    (void)L1::set_cmp(249);
    (void)L1::wait_cmp_ok();
    (void)L1::clear_flags(LptimFlag::cmpok);
    (void)L1::start_continuous();

    // THE PERIOD, AS A RATIO TO THE COUNTER'S OWN CLOCK. The counter runs
    // on PCLK / 128 and the ruler counts PCLK itself, so a period in
    // cycles is exact whatever HSI16's trim: ARR + 1 ticks is 500 x 128 =
    // 64000 cycles and ARR ticks 63872, 128 apart. Two hundred periods are
    // timed between two ARRM edges, and each of the two stamps is late by
    // at most one turn of the poll (a status read and a ruler read, under
    // 100 cycles) and one tick handler landing in it (under 200 more): the
    // per-period figure is within 3 cycles, and the band is half the
    // distance to the other candidate, 64 cycles each way. A console line
    // in flight could put its handler at a stamp too, so the window opens
    // on a drained console or not at all.
    constexpr uint32_t n_periods = 200;
    const auto arrm_up = [] { return (L1::status() & LptimFlag::arrm) != 0u; };
    const bool quiet = brio::console_drain<Ruler, Serial>();
    (void)L1::clear_flags(LptimFlag::arrm);
    bool seen = quiet && brio::wait_until<Ruler>(arrm_up, 5'000);   // a period is 1 ms
    const uint32_t p0 = Ruler::now();
    (void)L1::clear_flags(LptimFlag::arrm);
    uint32_t p1 = p0;
    for (uint32_t i = 0; seen && i < n_periods; ++i) {
        seen = brio::wait_until<Ruler>(arrm_up, 5'000);
        p1 = Ruler::now();
        (void)L1::clear_flags(LptimFlag::arrm);
    }
    const uint32_t per_period = seen ? (p1 - p0) / n_periods : 0u;
    print(serial, "  ARR = 499 on PCLK/128: ", n_periods, " periods in ", p1 - p0,
          " cycles = ", per_period, " cycles a period (ARR + 1 ticks would be 64000, "
          "ARR ticks 63872)", crlf);
    if (!quiet) {
        bench.skip("the console did not drain: the period's two stamps could carry its "
                   "interrupt");
    } else {
        bench.verdict("A PERIOD IS ARR + 1 COUNTER TICKS - the counter runs 0..ARR "
                      "inclusive, which 26.4.10 never prints",
                      seen && within(per_period, 64000u - 64u, 64000u + 64u));
    }

    // THE HIGH TIME, from the pad, on a 64 kHz waveform. 26.4.10
    // describes the shape in words and prints no formula; the two
    // candidates that read out of its sentences are ARR - CMP ticks and
    // ARR - CMP + 1, one tick apart in a thousand. The pad sampler reads a
    // duty to 14 per mille (pad_permille()), which cannot tell the two
    // apart, so the readings are PRINTED beside both formulas and judged
    // only as a duty that follows CMP, inside the sampler's band of the
    // ARR - CMP + 1 figure.
    struct Duty {
        uint16_t cmp;
        uint32_t want;   // per mille, (ARR - CMP + 1) / (ARR + 1)
    };
    const Duty duties[] = {{0, 1000}, {249, 751}, {499, 501}, {749, 251},
                           {899, 101}};
    bool duty_ok = true;
    for (const Duty& d : duties) {
        feed();
        if (!pwm_64k(d.cmp)) {
            duty_ok = false;
            continue;
        }
        brio::spin_us<Ruler>(2000);
        const uint32_t got = pad_permille(60000);
        print(serial, "  ARR 999, CMP ", d.cmp, ": pad high ", got,
              " per mille, (ARR - CMP + 1)/(ARR + 1) = ", d.want, ", (ARR - CMP)/(ARR + 1) = ",
              d.want - 1u, crlf);
        duty_ok = duty_ok && got + sampler_permille >= d.want &&
                  got <= d.want + sampler_permille;
    }
    bench.verdict("and the HIGH TIME FOLLOWS CMP as ARR - CMP + 1 ticks of ARR + 1, to "
                  "the pad sampler's 14 per mille - which does not resolve the one tick "
                  "between that and ARR - CMP (both printed)",
                  duty_ok);

    // The two values 26.4.10 forbids ("ARR must be strictly greater than
    // CMP"), which is a rule with no hardware behind it.
    (void)pwm_64k(999);          // CMP == ARR
    brio::spin_us<Ruler>(2000);
    const uint32_t at_arr = pad_permille(60000);
    (void)pwm_64k(1200);         // CMP > ARR
    brio::spin_us<Ruler>(2000);
    const uint32_t past_arr = pad_permille(60000);
    print(serial, "  the forbidden pair: CMP = ARR gives ", at_arr,
          " per mille, CMP > ARR gives ", past_arr, crlf);
    bench.verdict("26.4.10's \"ARR must be strictly greater than CMP\" is a "
                  "rule with no hardware behind it, and what the silicon "
                  "really does with the two illegal settings is a LOW "
                  "output - zero duty to the sampler's 14 per mille, not a "
                  "fault (whether one tick of it is high, as the arithmetic "
                  "above would extrapolate for CMP = ARR, is below what the "
                  "sampler resolves; the readings are printed)",
                  at_arr <= sampler_permille && past_arr <= sampler_permille);

    // WAVPOL. The compare is deliberately NOT the half-way one: a 50 %
    // waveform inverted is still 50 %, so a symmetric duty would let a
    // polarity bit that does nothing pass unnoticed.
    (void)pwm_64k(749);                       // 250 per mille
    brio::spin_us<Ruler>(2000);
    const uint32_t straight = pad_permille(60000);
    (void)pwm_64k(749, true);
    brio::spin_us<Ruler>(2000);
    const uint32_t inverted = pad_permille(60000);
    print(serial, "  CMP = 749: WAVPOL 0 gives ", straight,
          " per mille and WAVPOL 1 gives ", inverted, crlf);
    // 251 and 749 per mille by ARR - CMP + 1, each to the sampler's 14.
    bench.verdict("WAVPOL inverts the waveform and nothing else",
                  within(straight, 251u - sampler_permille, 251u + sampler_permille) &&
                      within(inverted, 749u - sampler_permille, 749u + sampler_permille));

    // ONE-PULSE (WAVE = 0 with SNGSTRT) and SET-ONCE (WAVE = 1).
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        feed();
        const bool set_once = leg == 1u;
        L1::init();
        L1::kernel_clock(LptimClock::pclk);
        (void)L1::configure({.prescaler = LptimPrescaler::div128,
                             .waveform = set_once ? LptimWaveform::set_once
                                                  : LptimWaveform::pwm_or_pulse});
        L1::enable();
        (void)L1::set_arr(999);
        (void)L1::wait_arr_ok();
        (void)L1::set_cmp(499);
        (void)L1::wait_cmp_ok();
        (void)L1::clear_flags(LptimFlag::all);
        (void)L1::start_single();
        // The pulse is 500 ticks at 500 kHz = 1 ms, inside a 2 ms period.
        brio::spin_us<Ruler>(1500);
        const bool during = OutPin::read();
        brio::spin_us<Ruler>(4000);
        const bool after = OutPin::read();
        print(serial, "  ", set_once ? "set-once" : "one-pulse",
              ": the pad reads ", during, " inside the pulse and ", after,
              " long after it", crlf);
        if (!set_once) {
            bench.verdict("one-pulse: the output is reset permanently after "
                          "the single pulse (26.4.10)",
                          during && !after);
        } else {
            bench.verdict("set-once: the output KEEPS its last level instead, "
                          "which is the whole difference between the two",
                          during && after);
        }
    }

    // THE TASK: util/pwm_channel.hpp's PwmChannel on its FOURTH
    // implementation, driven through the duty ladder every PWM letter of
    // this project uses.
    feed();
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    using Lamp = LptimPwm<L1, 999>;
    static_assert(PwmChannel<Lamp>);
    const bool lamp_up = Lamp::setup(LptimPrescaler::div1);
    bool ladder_ok = lamp_up;
    const uint16_t ladder[] = {0, 250, 500, 750, 999};
    for (uint16_t v : ladder) {
        feed();
        Lamp::duty(v);
        brio::spin_us<Ruler>(2000);
        const uint32_t got = pad_permille(60000);
        // The task's mapping is CMP = max - v, so the measured duty is
        // (v + 1) / (max + 1) per unit - except at v = 0, where CMP
        // lands on ARR and the output is the flat LOW measured above.
        // BOTH ENDPOINTS ARE THEREFORE EXACT, by two different routes.
        const uint32_t want = v == 0u ? 0u
                                      : (static_cast<uint32_t>(v) + 1u) * 1000u /
                                            (999u + 1u);
        print(serial, "  LptimPwm duty ", v, "/999: pad ", got,
              " per mille (the mapping says ", want, ")", crlf);
        ladder_ok = ladder_ok && (got + sampler_permille >= want) &&
                    (got <= want + sampler_permille);
    }
    bench.verdict("LptimPwm is a PwmChannel: the duty ladder lands where the "
                  "task's stated mapping puts it, both endpoints included, to the "
                  "pad sampler's 14 per mille",
                  ladder_ok);
    bench.verdict("and the task's own readback agrees with what was asked",
                  Lamp::duty() == 999u);

    // THE OUTPUT RATE CLAIM ("signals with frequencies up to the LPTIM
    // clock frequency divided by 2"), through the DMAMUX REQUEST
    // GENERATOR: LPTIM1_OUT is table 56's trigger input 20, so a DMA
    // channel with no peripheral counts this timer's edges with no pad
    // and no CPU in the path.
    feed();
    Dma1::bus_clock(true);
    Dma1::reset();
    L1::init();
    L1::kernel_clock(slow_clock);
    (void)L1::configure({.prescaler = LptimPrescaler::div1});
    L1::enable();
    (void)L1::set_arr(1);        // period 2 ticks: the fastest waveform
    (void)L1::wait_arr_ok();
    (void)L1::set_cmp(0);
    (void)L1::wait_cmp_ok();
    (void)L1::start_continuous();

    static uint32_t sink = 0;
    static const uint32_t source_word = 0x5A5A5A5Au;
    (void)Gen0::configure(L1::dmamux_generator_input, DmaMuxEdge::rising, 1);
    (void)EdgeCh::prepare(DmaTransfer{
        .peripheral = const_cast<uint32_t*>(&source_word),
        .memory = &sink,
        .count = 20000,
        .config = {.direction = DmaDirection::peripheral_to_memory,
                   .peripheral_increment = false,
                   .memory_increment = false,
                   .peripheral_width = DmaWidth::word,
                   .memory_width = DmaWidth::word}});
    DmaMux::request(EdgeCh::mux_channel, Gen0::request_id);
    (void)EdgeCh::enable(true);
    Gen0::enable(true);
    console_drain();
    // The first count before the window opens and the last after it
    // closes, as counted_band() assumes.
    const uint16_t g0 = EdgeCh::count();
    const Span gen_window;
    while (gen_window.within(200u)) {
    }
    const uint16_t g1 = EdgeCh::count();
    Gen0::enable(false);
    EdgeCh::stop();
    const uint32_t edges = static_cast<uint32_t>(g0 - g1);
    const uint32_t edge_hz = edges * 5u;
    // THE BAND: the waveform runs on the wall's own root, so the count is
    // the window's arithmetic alone (counted_band(), same root): 16375..
    // 16405 Hz on the crystal.
    const uint32_t want_hz = slow_hz / 2u;
    const Band edge_band = counted_band(want_hz, want_hz, 200u, true);
    const uint32_t edge_lo = edge_band.lo;
    const uint32_t edge_hi = edge_band.hi;
    print(serial, "  ARR = 1 on the ", slow_hz, " Hz ", slow_name(),
          ": the DMAMUX generator counted ", edges,
          " rising edges in 200 ms = ", edge_hz,
          " Hz, against the kernel clock's half, ", want_hz, " (the band ", edge_lo,
          "..", edge_hi, ")", crlf);
    bench.verdict("26.4.10's \"up to the LPTIM clock frequency divided by 2\" "
                  "is exact, measured by a DMA channel with no peripheral, no "
                  "pad and no CPU in the loop",
                  within(edge_hz, edge_lo, edge_hi));
    bench.skip("the same claim at the PCLK extreme (32 MHz of output): no counter "
               "this board can spare resolves it, and the DMA itself cannot serve "
               "requests that fast");

    Dma1::reset();
    Dma1::bus_clock(false);
    quiet_everything();
}

// =============================================================================
// d - counter mode
// =============================================================================

/// N pull-walked edges on IN1, slow enough for any filter setting under
/// test to pass them.
void walk_in1(uint32_t edges, uint32_t half_us) {
    for (uint32_t i = 0; i < edges; ++i) {
        walk<In1Pin>(true, half_us);
        walk<In1Pin>(false, half_us);
    }
}

/// Letter d's legs on PB5, the pull-walked input: the sampled count, the
/// input as the clock with its lost first edges, and the glitch filter.
void td_pad_legs() {
    // COUNTMODE = 1: the INTERNAL clock samples the input, so nothing is
    // lost at the start and the prescaler must be /1 (26.4.12).
    In1Pad::claim_input(PinPull::down);
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    const bool sampled_up = L1::configure({.count_external = true,
                                           .input1 = LptimInput1::pad});
    L1::enable();
    (void)L1::set_arr(0xFFFFu);
    (void)L1::wait_arr_ok();
    (void)L1::start_continuous();
    brio::spin_us<Ruler>(500);
    const uint16_t s0 = L1::count_raw();
    walk_in1(20, 60);
    const uint16_t s1 = L1::count_raw();
    const uint32_t sampled = static_cast<uint32_t>((s1 - s0) & 0xFFFFu);
    print(serial, "  COUNTMODE = 1, 20 pull-walked rising edges on PB5: the "
                  "counter moved by ", sampled, crlf);
    bench.verdict("the internal clock SAMPLING a pull-walked input counts "
                  "every edge, losing none - which is the difference between "
                  "COUNTMODE = 1 and CKSEL = 1",
                  sampled_up && sampled == 20u);

    // A CONTROL: with the pad left alone nothing counts.
    const uint16_t q0 = L1::count_raw();
    brio::spin_us<Ruler>(20000);
    const uint16_t q1 = L1::count_raw();
    bench.verdict("and with the pad left alone the counter does not move at "
                  "all - the input really is the only thing driving it",
                  q0 == q1);

    // CKSEL = 1: THE INPUT IS THE CLOCK. 26.4.12's own sentence is that
    // "the first five active edges on the LPTIM external Input1 (after
    // LPTIM is enable) are lost" - which is a number, so it is counted.
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        feed();
        const bool falling = leg == 1u;
        L1::init();
        L1::kernel_clock(LptimClock::pclk);
        (void)L1::configure({.clock = LptimClockSource::external_input1,
                             .clock_polarity = falling
                                                   ? LptimClockPolarity::falling
                                                   : LptimClockPolarity::rising,
                             .input1 = LptimInput1::pad});
        L1::enable();
        (void)L1::set_arr(0xFFFFu);
        (void)L1::wait_arr_ok();
        (void)L1::start_continuous();
        walk<In1Pin>(false, 200);
        constexpr uint32_t applied = 20;
        walk_in1(applied, 60);
        const uint16_t got = L1::count_raw();
        print(serial, "  CKSEL = 1, ", falling ? "falling" : "rising",
              " edges: ", applied, " applied, ", got, " counted - ",
              applied - got, " lost at the start", crlf);
        bench.verdict(falling ? "the input IS the clock on the FALLING edge, "
                                "and exactly the five edges 26.4.12 names are lost "
                                "at the start"
                              : "the input IS the clock on the RISING edge, "
                                "and exactly the five edges 26.4.12 names are lost "
                                "at the start",
                      got == applied - 5u);
    }

    bench.verdict("both polarities work and BOTH EDGES AT ONCE is refused - "
                  "26.4.12 gives an externally clocked counter one edge or the "
                  "other, never both",
                  !L1::configure({.clock = LptimClockSource::external_input1,
                                  .clock_polarity = LptimClockPolarity::both}) &&
                      !lptim_config_valid(
                          1, LptimConfig{.clock = LptimClockSource::external_input1,
                                         .clock_polarity = LptimClockPolarity::both}));

    // THE GLITCH FILTER as a real threshold. The kernel clock is the
    // 32 kHz root, so one sample is some 30 us and CKFLT = 8 samples is
    // some 250: a 60 us blip should be rejected and a 1 ms one counted -
    // and the two stimuli are four times and thirty times the sample
    // period, so the conclusion is the same whichever end of table 46's
    // range an RC root sits at. (26.4.5 makes an internal clock
    // mandatory for the filters, which is why this leg runs on
    // COUNTMODE = 1 and not on CKSEL = 1.)
    feed();
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        const bool filtered = leg == 1u;
        L1::init();
        L1::kernel_clock(slow_clock);
        (void)L1::configure({.count_external = true,
                             .clock_filter = filtered ? LptimFilter::samples8
                                                      : LptimFilter::none,
                             .input1 = LptimInput1::pad});
        L1::enable();
        (void)L1::set_arr(0xFFFFu);
        (void)L1::wait_arr_ok();
        (void)L1::start_continuous();
        walk<In1Pin>(false, 2000);
        const uint16_t f0 = L1::count_raw();
        for (uint32_t i = 0; i < 10u; ++i) {
            walk<In1Pin>(true, 60);      // a 60 us blip
            walk<In1Pin>(false, 2000);
        }
        const uint16_t f1 = L1::count_raw();
        for (uint32_t i = 0; i < 10u; ++i) {
            walk<In1Pin>(true, 2000);    // 2 ms, well past 8 samples
            walk<In1Pin>(false, 2000);
        }
        const uint16_t f2 = L1::count_raw();
        const uint32_t blips = static_cast<uint32_t>((f1 - f0) & 0xFFFFu);
        const uint32_t longs = static_cast<uint32_t>((f2 - f1) & 0xFFFFu);
        print(serial, "  CKFLT ", filtered ? "8 samples" : "off", " on a ",
              slow_hz, " Hz clock: ten 60 us blips counted ", blips,
              ", ten 2 ms pulses counted ", longs, crlf);
        if (!filtered) {
            bench.verdict("with the filter off a short blip is a transition "
                          "like any other",
                          blips >= 8u && longs >= 8u);
        } else {
            bench.verdict("and CKFLT = 8 samples is a REAL THRESHOLD: at one "
                          "sample per ~30 us a 60 us blip is rejected and a "
                          "2 ms pulse passes",
                          blips <= 2u && longs >= 8u);
        }
    }
}

void td_counter_mode() {
    feed();
    quiet_everything();

    if (in1_free()) {
        td_pad_legs();
    } else {
        print(serial, "  PB5 does not follow its own pull: something outside holds it", crlf);
        bench.skip("PB5 is held from outside (the desk's SPI wire): the pull-walked "
                   "counter legs need it free");
    }

    // IN1SEL = COMP1_OUT: the timer's input with NO PAD ON THE TIMER'S
    // SIDE AT ALL. The comparator is flipped by precharging its own plus
    // input, with no wire anywhere - AND IT NEEDS A COMPARATOR.
    // The G031/G041 class has none (18.1), so `Comp` is not
    // a type there at all and no template can reach it: this is one of
    // the four places in this file where only the preprocessor can ask.
    feed();
    In1Pad::release();
#if defined(COMP1_BASE)
    C1::init();
    constexpr CompConfig comp_cfg{.positive = CompPositive::input2,   // PA1
                                  .negative = CompNegative::vrefint_half};
    const bool comp_up =
        C1::claim_inputs(comp_cfg) && C1::configure(comp_cfg) && C1::enable(true);
    brio::spin_us<Ruler>(500);
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    const bool internal_route = L1::configure({.count_external = true,
                                               .input1 = LptimInput1::comp1_out});
    L1::enable();
    (void)L1::set_arr(0xFFFFu);
    (void)L1::wait_arr_ok();
    (void)L1::start_continuous();
    PadA1::output(false);
    brio::spin_us<Ruler>(300);
    PadA1::analog();
    brio::spin_us<Ruler>(300);
    const uint16_t c0 = L1::count_raw();
    constexpr uint32_t flips = 12;
    for (uint32_t i = 0; i < flips; ++i) {
        PadA1::output(true);
        brio::spin_us<Ruler>(300);
        PadA1::analog();
        brio::spin_us<Ruler>(300);
        PadA1::output(false);
        brio::spin_us<Ruler>(300);
        PadA1::analog();
        brio::spin_us<Ruler>(300);
    }
    const uint16_t c1 = L1::count_raw();
    const uint32_t counted = static_cast<uint32_t>((c1 - c0) & 0xFFFFu);
    print(serial, "  IN1SEL = COMP1_OUT: ", flips,
          " comparator flips counted as ", counted,
          " (the comparator's own input is a precharged PA1; the TIMER sees "
          "no pad at all)", crlf);
    bench.verdict("table 140's mux1 is real: the LPTIM counts a comparator's "
                  "output over an internal route, with no pad on the timer's "
                  "side",
                  comp_up && internal_route && counted == flips);
#else
    bench.skip("table 140's mux1 routes COMP1_OUT into IN1, and this part has NO "
               "COMPARATOR AT ALL (18.1 - the reserve's comp_present(1) is false "
               "and the header declares no COMP1_BASE, so brio::Comp is not a "
               "type here). The route is a compile-time refusal instead, which "
               "letter j's mux census checks for both instances.");
#endif

    quiet_everything();
}

/// ROWS 5 AND 7, the other two comparators as triggers: the COMP1 leg's
/// precharge stimulus on the comparator's own plus pad (the pad driven
/// low, left floating, then driven high and left floating - its own
/// capacitance holds the level against half of VREFINT), and LPTIM1
/// counting from the trigger's edge. Returns what the leg judged.
template <class C, class Pad>
bool comp_trigger_row(CompPositive positive, LptimTrigger trigger, uint8_t row) {
    C::init();
    const CompConfig cfg{.positive = positive, .negative = CompNegative::vrefint_half};
    const bool up = C::claim_inputs(cfg) && C::configure(cfg) && C::enable(true);
    Pad::output(false);
    brio::spin_us<Ruler>(300);
    Pad::analog();
    brio::spin_us<Ruler>(300);
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    const bool cfg_ok = L1::configure({.prescaler = LptimPrescaler::div128,
                                       .trigger = trigger,
                                       .trigger_edge = LptimTriggerEdge::rising});
    L1::enable();
    (void)L1::set_arr(0xFFFFu);
    (void)L1::wait_arr_ok();
    (void)L1::clear_flags(LptimFlag::all);
    (void)L1::start_continuous();
    brio::spin_us<Ruler>(1000);
    const uint16_t before = L1::count_raw();
    Pad::output(true);
    brio::spin_us<Ruler>(300);
    Pad::analog();
    brio::spin_us<Ruler>(2000);
    const uint16_t after = L1::count_raw();
    const bool trig = (L1::status() & LptimFlag::exttrig) != 0u;
    print(serial, "  row ", row, ", a comparator's output as the trigger: the "
          "counter went from ", before, " to ", after, ", EXTTRIG ",
          trig ? "set" : "CLEAR", crlf);
    (void)C::enable(false);
    Pad::analog();
    L1::init();
    L1::release();
    return up && cfg_ok && before == 0u && after != 0u && trig;
}

// =============================================================================
// e - triggers
// =============================================================================
void te_triggers() {
    feed();
    quiet_everything();
    (void)wall_up();

    // ROW 0: the ETR PAD, pull-walked. The counter is armed and does not
    // move until the edge arrives - which also puts a number on
    // 26.4.7's "two-counter-clock period latency".
    EtrPad::claim_input(PinPull::down);
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    const bool etr_cfg = L1::configure({.prescaler = LptimPrescaler::div1,
                                        .trigger = LptimTrigger::etr_pad,
                                        .trigger_edge = LptimTriggerEdge::rising});
    L1::enable();
    (void)L1::set_arr(0xFFFFu);
    (void)L1::wait_arr_ok();
    (void)L1::clear_flags(LptimFlag::all);
    (void)L1::start_continuous();
    brio::spin_us<Ruler>(500);
    const uint16_t armed_at = L1::count_raw();
    const bool no_trig_yet = (L1::status() & LptimFlag::exttrig) == 0u;
    console_drain();
    const uint32_t t0 = Ruler::now();
    EtrPin::pull(PinPull::up);
    // The pull moves the pad in tens of microseconds and the trigger
    // follows in two kernel clocks: 10 ms of budget, and the verdict
    // needs the count to have moved.
    const bool etr_moved =
        brio::wait_until<Ruler>([armed_at] { return L1::count_raw() != armed_at; }, 10'000);
    const uint32_t latency = Ruler::now() - t0;
    const bool trig_flag = (L1::status() & LptimFlag::exttrig) != 0u;
    print(serial, "  ETR on PB6: armed at ", armed_at,
          " and still there until the edge; edge to first count ", latency,
          " CPU cycles (a kernel clock here is 1 cycle; 26.4.7 promises two "
          "for the synchronization)", crlf);
    bench.verdict("TRIGEN != 00 really arms rather than starts: the counter "
                  "does not move until an edge arrives on the trigger the "
                  "config named, and EXTTRIG marks it",
                  etr_cfg && armed_at == 0u && no_trig_yet && etr_moved && trig_flag);

    // A SECOND TRIGGER WHILE RUNNING IS IGNORED, and 26.7.1 says the
    // flag is not even set for it.
    (void)L1::clear_flags(LptimFlag::exttrig);
    const uint16_t running = L1::count_raw();
    EtrPin::pull(PinPull::down);
    brio::spin_us<Ruler>(200);
    EtrPin::pull(PinPull::up);
    brio::spin_us<Ruler>(200);
    const bool ignored = (L1::status() & LptimFlag::exttrig) == 0u;
    const uint16_t still_running = L1::count_raw();
    print(serial, "  a second ETR edge while the counter runs: EXTTRIG ",
          ignored ? "stayed clear" : "ROSE", ", the counter went from ",
          running, " to ", still_running, crlf);
    bench.verdict("a trigger arriving while the timer already runs is ignored "
                  "AND ITS FLAG IS NOT SET - 26.7.1's easily-missed sentence, "
                  "measured",
                  ignored && still_running != running);

    // SET-ONCE AND A LATER TRIGGER (26.4.8, figure 274: "the counter is
    // only started once following the first trigger, and any subsequent
    // trigger event is discarded"), against one-pulse mode, where a
    // trigger after the stop is a new cycle. Both legs single-shot, armed
    // on the ETR pad: 500 ticks at 500 kHz (1 ms), the first edge, 2 ms
    // for the cycle to end, then a second edge - the counter read 300 us
    // after it, ARRM and EXTTRIG 2 ms after it.
    bool once_same = true;
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        feed();
        const bool set_once = leg == 1u;
        EtrPin::pull(PinPull::down);
        brio::spin_us<Ruler>(200);
        L1::init();
        L1::kernel_clock(LptimClock::pclk);
        const bool cfg = L1::configure({.prescaler = LptimPrescaler::div128,
                                        .trigger = LptimTrigger::etr_pad,
                                        .trigger_edge = LptimTriggerEdge::rising,
                                        .waveform = set_once ? LptimWaveform::set_once
                                                             : LptimWaveform::pwm_or_pulse});
        L1::enable();
        (void)L1::set_arr(499);
        (void)L1::wait_arr_ok();
        (void)L1::set_cmp(249);
        (void)L1::wait_cmp_ok();
        (void)L1::clear_flags(LptimFlag::all);
        (void)L1::start_single();
        brio::spin_us<Ruler>(500);
        const bool idle_armed = (L1::status() & LptimFlag::arrm) == 0u &&
                                L1::count_raw() == 0u;
        EtrPin::pull(PinPull::up);
        brio::spin_us<Ruler>(2000);
        const bool first = (L1::status() & LptimFlag::arrm) != 0u;
        const uint16_t stopped = L1::count_raw();
        (void)L1::clear_flags(LptimFlag::all);
        EtrPin::pull(PinPull::down);
        brio::spin_us<Ruler>(200);
        EtrPin::pull(PinPull::up);
        brio::spin_us<Ruler>(300);
        const uint16_t counting = L1::count_raw();
        brio::spin_us<Ruler>(2000);
        const uint32_t st = L1::status();
        const bool second = (st & LptimFlag::arrm) != 0u;
        const bool second_trig = (st & LptimFlag::exttrig) != 0u;
        print(serial, "  ", set_once ? "set-once" : "one-pulse",
              ", single-shot on ETR: the first edge ran a cycle ", first ? "yes" : "NO",
              " (stopped at ", stopped, "); a second edge after the stop: the "
              "counter at ", counting, " 300 us later, ARRM ", second ? "set" : "clear",
              ", EXTTRIG ", second_trig ? "set" : "clear", crlf);
        once_same = once_same && cfg && idle_armed && first && stopped == 0u &&
                    counting != 0u && second && second_trig;
    }
    bench.verdict("A LATER TRIGGER IS NOT DISCARDED IN SET-ONCE MODE on this "
                  "silicon: after the single-shot cycle has stopped, a second "
                  "edge starts the counter again exactly as in one-pulse mode "
                  "(EXTTRIG set, ARRM reached) - 26.4.8's 'started only once' "
                  "does not hold for the counter; what WAVE keeps is the "
                  "output's level (letter d)",
                  once_same);
    EtrPad::release();

    // THE TIMEOUT FUNCTION (26.4.9): the same trigger now RESETS the
    // counter, so a compare match means "no trigger arrived in time".
    feed();
    EtrPad::claim_input(PinPull::down);
    using Timeout = LptimTimeout<L1>;
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    // 500 kHz counter, CMP = 5000 -> a 10 ms timeout.
    const bool to_up = Timeout::setup(LptimTrigger::etr_pad,
                                      LptimTriggerEdge::rising, 5000,
                                      LptimPrescaler::div128);
    (void)L1::clear_flags(LptimFlag::all);
    EtrPin::pull(PinPull::up);
    brio::spin_us<Ruler>(200);
    // FED: an edge every 3 ms, six times - the compare is never reached.
    bool fed_clean = true;
    for (uint8_t i = 0; i < 6u; ++i) {
        EtrPin::pull(PinPull::down);
        brio::spin_us<Ruler>(1500);
        EtrPin::pull(PinPull::up);
        brio::spin_us<Ruler>(1500);
        if (Timeout::expired()) {
            fed_clean = false;
        }
    }
    // STARVED: nothing for 30 ms.
    brio::spin_us<Ruler>(30000);
    const bool starved = Timeout::expired();
    print(serial, "  timeout at 10 ms: fed every 3 ms it ",
          fed_clean ? "never expired" : "EXPIRED", "; starved for 30 ms it ",
          starved ? "expired" : "DID NOT", crlf);
    bench.verdict("26.4.9's timeout function: a trigger RESTARTS the counter, "
                  "so a compare match is the statement that no trigger arrived "
                  "in time",
                  to_up && fed_clean && starved);
    EtrPad::release();

    // ROW 1: THE RTC'S ALARM A, with no interrupt of its own - the
    // alarm is the trigger and nothing else. It needs a CALENDAR, which
    // needs a clock in the RTC domain: a board whose domain holds
    // nothing this suite can run on has no alarm to be triggered by, and
    // the row says so instead of watching a counter that cannot move.
    feed();
    if (!wall_ready) {
        bench.skip("table 138's row 1 is the RTC's alarm A, and this board's RTC "
                   "domain has no clock this suite could open it with (the boot "
                   "line says which - RTCSEL is one-way, and this suite never "
                   "resets the domain because the backup registers are other "
                   "suites'). The trigger MULTIPLEXER is exercised by the ETR row "
                   "above either way.");
    } else {
        L1::init();
        L1::kernel_clock(LptimClock::pclk);
        const bool rtc_cfg =
            L1::configure({.prescaler = LptimPrescaler::div128,
                           .trigger = LptimTrigger::rtc_alarm_a,
                           .trigger_edge = LptimTriggerEdge::rising});
        L1::enable();
        (void)L1::set_arr(0xFFFFu);
        (void)L1::wait_arr_ok();
        (void)L1::clear_flags(LptimFlag::all);
        (void)L1::start_continuous();
        RtcReading now{};
        (void)Rtc::read(now);
        // Every second, on the seconds boundary: masked everything but the
        // seconds field is not needed - the default alarm fires once a
        // second, which is all this needs.
        const bool alarm_set = Rtc::set_alarm(RtcAlarmId::a, RtcAlarm{}, false);
        const uint16_t before_alarm = L1::count_raw();
        // The alarm fires once a second: 2.5 s of budget, and the verdict
        // needs the count to have moved.
        const bool alarm_moved = brio::wait_until<Ruler>(
            [before_alarm] { return L1::count_raw() != before_alarm; }, 2'500'000);
        const uint16_t after_alarm = L1::count_raw();
        const bool alarm_trig = (L1::status() & LptimFlag::exttrig) != 0u;
        Rtc::clear_alarm(RtcAlarmId::a);
        print(serial, "  RTC alarm A as the trigger: the counter went from ",
              before_alarm, " to ", after_alarm, " and EXTTRIG ",
              alarm_trig ? "rose" : "STAYED CLEAR", crlf);
        bench.verdict("table 138's row 1 is real: the RTC's alarm A starts an "
                      "LPTIM with no pad, no wire and no interrupt anywhere",
                      rtc_cfg && alarm_set && alarm_moved &&
                          after_alarm != before_alarm && alarm_trig);
    }

    // ROW 6: COMP1_OUT. The same precharge stimulus letter d uses - and
    // the same absence on a part with no comparator at all.
    feed();
#if defined(COMP1_BASE)
    C1::init();
    constexpr CompConfig comp_cfg{.positive = CompPositive::input2,
                                  .negative = CompNegative::vrefint_half};
    const bool comp_up =
        C1::claim_inputs(comp_cfg) && C1::configure(comp_cfg) && C1::enable(true);
    PadA1::output(false);
    brio::spin_us<Ruler>(300);
    PadA1::analog();
    brio::spin_us<Ruler>(300);
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    const bool comp_cfg_ok =
        L1::configure({.prescaler = LptimPrescaler::div128,
                       .trigger = LptimTrigger::comp1_out,
                       .trigger_edge = LptimTriggerEdge::rising});
    L1::enable();
    (void)L1::set_arr(0xFFFFu);
    (void)L1::wait_arr_ok();
    (void)L1::clear_flags(LptimFlag::all);
    (void)L1::start_continuous();
    brio::spin_us<Ruler>(1000);
    const uint16_t comp_before = L1::count_raw();
    PadA1::output(true);
    brio::spin_us<Ruler>(300);
    PadA1::analog();
    brio::spin_us<Ruler>(2000);
    const uint16_t comp_after = L1::count_raw();
    const bool comp_trig = (L1::status() & LptimFlag::exttrig) != 0u;
    print(serial, "  COMP1_OUT as the trigger: the counter went from ",
          comp_before, " to ", comp_after, ", EXTTRIG ",
          comp_trig ? "set" : "CLEAR", crlf);
    bench.verdict("and table 138's row 6 too: a comparator's output starts the "
                  "counter over an internal route",
                  comp_up && comp_cfg_ok && comp_before == 0u &&
                      comp_after != 0u && comp_trig);
#else
    bench.skip("table 138's row 6 is COMP1_OUT, and this part has no comparator "
               "at all (18.1). Its rows 0 and 1 above are the two internal "
               "trigger sources this board can raise; the reserve refuses the "
               "comparator rows at compile time, which letter j's trigger census "
               "checks.");
#endif

    // ROW 7, COMP2_OUT, on COMP2's own plus pad PB6 (INPSEL 1), and ROW 5,
    // COMP3_OUT (LPTIM1's alone), on COMP3's PB0 (INPSEL 0) - each
    // comparator present on fewer parts than the last (18.1: none on the
    // G031/G041, two on the G05x..G08x, three on the G0B1/G0C1).
    feed();
#if defined(COMP2_BASE)
    bench.verdict("table 138's row 7: COMP2's output starts the counter",
                  comp_trigger_row<Comp<2>, Pin<'B', 6>>(CompPositive::input1,
                                                         LptimTrigger::comp2_out, 7));
#endif
#if defined(COMP3_BASE)
    bench.verdict("and row 5: COMP3's output starts LPTIM1",
                  comp_trigger_row<Comp<3>, Pin<'B', 0>>(CompPositive::input0,
                                                         LptimTrigger::comp3_out, 5));
#else
    bench.skip("table 138's row 5: COMP3 is the G0B1/G0C1's alone (18.1)");
#endif

    quiet_everything();
}

// =============================================================================
// f - encoder mode
// =============================================================================

/// The quadrature walker: two pulls stepping round the Gray code
/// 00 -> 10 -> 11 -> 01 -> 00, one TRANSITION at a time. Counting
/// transitions rather than "cycles" is what makes the expected counts
/// arithmetic instead of a guess: over any whole number of FOUR
/// transitions exactly half of them are rising edges of one input or the
/// other, whatever phase the walk starts in.
uint8_t quad_pos = 0;

void quad_apply(uint32_t hold_us = 200) {
    const bool a = (quad_pos == 1u || quad_pos == 2u);
    const bool b = (quad_pos == 2u || quad_pos == 3u);
    In1Pin::pull(a ? PinPull::up : PinPull::down);
    In2Pin::pull(b ? PinPull::up : PinPull::down);
    brio::spin_us<Ruler>(hold_us);
}

void quad_home() {
    quad_pos = 0;
    quad_apply(1000);
}

void quad_turn(bool forward, uint32_t steps) {
    for (uint32_t i = 0; i < steps; ++i) {
        quad_pos = static_cast<uint8_t>((quad_pos + (forward ? 1u : 3u)) & 3u);
        quad_apply();
    }
}

/// Letter f's encoder leg: the quadrature pair walked by the pulls of PB5
/// and PB7, through table 144's three sub-modes.
void tf_encoder_leg() {
    In1Pad::claim_input(PinPull::down);
    In2Pad::claim_input(PinPull::down);
    using Enc = LptimEncoder<L1>;

    struct Mode {
        const char* name;
        LptimClockPolarity sub;
        uint32_t per_four;   // counts table 144 gives per four transitions
    };
    const Mode modes[] = {
        // Table 144, read a column at a time. In sub-mode 1 the ACTIVE
        // edge is a rising one on EITHER input, and a quadrature cycle
        // has exactly two of those; in sub-mode 2 the two falling ones;
        // in sub-mode 3 all four transitions count.
        {"sub-mode 1 (rising edges)", LptimClockPolarity::rising, 2},
        {"sub-mode 2 (falling edges)", LptimClockPolarity::falling, 2},
        {"sub-mode 3 (both edges)", LptimClockPolarity::both, 4},
    };
    constexpr uint32_t steps = 32;   // eight whole quadrature cycles
    bool encoder_ok = true;
    for (const Mode& m : modes) {
        feed();
        L1::init();
        L1::kernel_clock(LptimClock::pclk);
        quad_home();
        const bool up = Enc::setup(0xFFFFu, m.sub, LptimInput1::pad,
                                   LptimInput2::pad, false);
        (void)L1::clear_flags(LptimFlag::all);
        brio::spin_us<Ruler>(1000);
        const uint16_t p0 = Enc::position().value_or(0xFFFFu);
        quad_turn(true, steps);
        const uint16_t p1 = Enc::position().value_or(0xFFFFu);
        quad_turn(false, steps);
        const uint16_t p2 = Enc::position().value_or(0xFFFFu);
        const bool down_flag = Enc::went_down();
        (void)L1::clear_flags(LptimFlag::encoder_only);
        quad_turn(true, steps);
        const uint16_t p3 = Enc::position().value_or(0xFFFFu);
        const bool up_flag = Enc::went_up();
        const uint32_t forward = static_cast<uint32_t>((p1 - p0) & 0xFFFFu);
        const uint32_t back = static_cast<uint32_t>((p1 - p2) & 0xFFFFu);
        const uint32_t again = static_cast<uint32_t>((p3 - p2) & 0xFFFFu);
        const uint32_t want = m.per_four * (steps / 4u);
        print(serial, "  ", m.name, ": ", steps, " transitions forward moved ",
              forward, ", back moved ", back, ", forward again ", again,
              " (table 144 says ", want, " each way); DOWN ", down_flag,
              " then UP ", up_flag, crlf);
        encoder_ok = encoder_ok && up && forward == want && back == want &&
                     again == want && up_flag && down_flag;
    }
    bench.verdict("all three of table 144's encoder sub-modes count a "
                  "quadrature pair walked by two internal pulls, EXACTLY as "
                  "the table says - and the flags mark each CHANGE of "
                  "direction, which is not the same thing as a direction",
                  encoder_ok);
}

void tf_encoder() {
    feed();
    quiet_everything();

    if (in1_free()) {
        tf_encoder_leg();
    } else {
        print(serial, "  PB5 does not follow its own pull: something outside holds it", crlf);
        bench.skip("PB5 is held from outside (the desk's SPI wire): the walked "
                   "quadrature pair needs it free");
    }

    // The instance rule, both ways.
    bench.verdict("LPTIM2 has no encoder mode (table 135), so a runtime "
                  "configuration asking for it is refused - and the "
                  "compile-time twin is the family negative "
                  "lptim_encoder_on_lptim2.cpp",
                  !L2::configure({.encoder = true}) &&
                      !lptim_config_valid(2, LptimConfig{.encoder = true}) &&
                      !L2::has_encoder && !L2::has_input2);
    bench.verdict("and the chapter's own Caution is enforced: encoder mode "
                  "wants an internal clock and a prescaler of one (26.4.15)",
                  !L1::configure({.prescaler = LptimPrescaler::div4,
                                  .encoder = true}) &&
                      !L1::configure({.clock = LptimClockSource::external_input1,
                                      .encoder = true}));

    quiet_everything();
}

// =============================================================================
// g - through a Stop
// =============================================================================
void tg_through_stop() {
    feed();
    quiet_everything();
    (void)wall_up();
    site_round = false;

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
            (void)PlainSite::resume_clock();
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
        {slow_name(), slow_clock, LptimPrescaler::div1, slow_hz, 300},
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
        L1::kernel_clock(slow_clock);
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
        const uint16_t compare = static_cast<uint16_t>(slow_hz / 64u);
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
        (void)PlainSite::resume_clock();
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
        const uint32_t want_us = distance * 1'000'000UL / (slow_hz / 32u);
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

    quiet_everything();
}

// =============================================================================
// h - the third sleep site
// =============================================================================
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

void th_stale_compare() {
    Probe::deadline.arm(stale_deadline_ms);
    const bool first = Site::arm(SleepDepth::deep) && Site::alarm_armed();
    const uint32_t placed = Site::last_counts();
    Site::disarm();
    Probe::deadline.disarm();
    const bool second = Site::arm(SleepDepth::deep) && !Site::alarm_armed();
    P::Timebase::resume();   // the HCLK ruler again; the site's mode stays as armed
    const uint32_t isrs0 = site_isrs;
    brio::spin_us<Ruler>(stale_wait_us);
    const uint32_t isrs = site_isrs - isrs0;
    const SleepDepth still = Site::armed();
    Site::disarm();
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

void th_site() {
    feed();
    quiet_everything();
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
    site_round = true;

    const bool up = Site::init();
    print(serial, "  the LPTIM site ", up ? "initialized" : "REFUSED",
          " on LPTIM", static_cast<uint32_t>(site_cfg.instance),
          ": stated rate ", Site::rate_hz, " Hz, counter ", Site::counter_hz,
          " Hz, one lap is ", Site::span_ticks, " kernel ticks", crlf);
    bench.verdict("the third site comes up on the root this board runs its "
                  "wall on, with the RTC untouched", up);
    if (!up) {
        site_round = false;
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
    print(serial, "  the site states ", Site::rate_hz, " Hz against the ",
          slow_hz, wall_on_lse ? " Hz of the crystal" : " Hz measured on LSI",
          Site::rate_hz >= slow_hz
              ? " - at or above it, which is the direction the contract wants; "
                "a nap is that much long on the wall and exact in ticks"
              : " - BELOW IT, which is the one direction that can mature an "
                "event early",
          crlf);

    // The alarm's arithmetic, checked before any sleep.
    K::init_all();
    Probe::clear();
    kernel_live = true;
    Probe::deadline.arm(500u);
    const bool armed = Site::arm(SleepDepth::deep);
    const uint32_t counts = Site::last_counts();
    Site::disarm();
    Probe::deadline.disarm();
    const uint32_t want =
        (500u * Site::counter_hz + P::ticks_per_second - 1u) / P::ticks_per_second +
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
    const bool no_deadline = Site::arm(SleepDepth::deep);
    const bool no_alarm = !Site::alarm_armed();
    Site::disarm();
    const uint32_t napless = Site::last_advance();
    bench.verdict("a deadline-less round places no alarm at all", no_deadline && no_alarm);
    bench.verdict("and a round that never slept advances at most a tick",
                  napless <= 1u);

    th_stale_compare();

    // THE ROUND TRIP.
    K::init_all();
    Probe::clear();
    console_drain();
    sync_to_tick();
    const uint32_t w0 = wall();
    const uint32_t k0 = Ticker::millis();
    Probe::deadline.arm(500u);
    post<Manager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    pump_until_blip(3000u);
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
          site_span_ms(500u) + 3u, "); the resync put back ", Site::last_advance(), " ticks",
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
                  Site::last_advance() >= 498u && Site::last_advance() <= 501u);
    bench.verdict("and the round closed by the convention",
                  Probe::wakes >= 1u && Site::armed() == SleepDepth::none);

    // NEVER EARLY, REPEATED.
    constexpr uint16_t repeats = 6;
    constexpr uint32_t nominal = 150;
    uint16_t on_time = 0;
    uint32_t worst_lo = 0xFFFFFFFFu;
    uint32_t worst_hi = 0;
    for (uint16_t i = 0; i < repeats; ++i) {
        feed();
        K::init_all();
        Probe::clear();
        console_drain();
        sync_to_tick();
        const uint32_t a = wall();
        Probe::deadline.arm(nominal);
        post<Manager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
        pump_until_blip(1000u);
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
    K::init_all();
    Probe::clear();
    console_drain();
    sync_to_tick();
    const uint32_t lw0 = wall();
    Probe::deadline.arm(300u);
    post<Manager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    pump_until_blip(3000u);
    const uint32_t low_span = wall_ms(wall_delta(lw0, Probe::blip_wall));
    const uint32_t low_wall_hz = wall_hz();
    const uint32_t low_advance = Site::last_advance();
    const bool alarm_survived = Rtc::alarm_enabled(RtcAlarmId::a);
    const RtcPrescalers left = Rtc::prescalers();
    Rtc::clear_alarm(RtcAlarmId::a);
    kernel_live = false;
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
    site_round = false;
    quiet_everything();
}

// =============================================================================
// i - the errata
// =============================================================================
void ti_errata() {
    feed();
    quiet_everything();

    // 2.8.2, THE STRUCTURAL HALF. With any interrupt enabled, a flag may
    // be cleared only inside the interrupt routine - so clear_flags()
    // refuses in thread mode and does not when IER is clear.
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    (void)L1::configure({.prescaler = LptimPrescaler::div128});
    L1::enable();
    (void)L1::set_arr(99);
    (void)L1::wait_arr_ok();
    (void)L1::start_continuous();
    brio::spin_us<Ruler>(2000);
    const bool clear_allowed = L1::clear_flags(LptimFlag::arrm);
    const bool cleared = (L1::status() & LptimFlag::arrm) == 0u;

    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    (void)L1::configure({.prescaler = LptimPrescaler::div128,
                         .interrupts = LptimFlag::cmpm});
    L1::enable();
    (void)L1::set_arr(99);
    (void)L1::wait_arr_ok();
    (void)L1::start_continuous();
    brio::spin_us<Ruler>(2000);
    const bool clear_refused = !L1::clear_flags(LptimFlag::arrm);
    const bool still_set = (L1::status() & LptimFlag::arrm) != 0u;
    print(serial, "  clear_flags() with IER = 0: ",
          clear_allowed ? "allowed" : "REFUSED", ", flag ",
          cleared ? "cleared" : "STANDING", "; with CMPMIE set: ",
          clear_refused ? "refused" : "ALLOWED", ", flag ",
          still_set ? "left standing" : "CLEARED", crlf);
    bench.verdict("ES0548 2.8.2 IS CODE: with an interrupt enabled a flag "
                  "clear from thread mode is refused and nothing is written, "
                  "while with IER clear - the erratum's own precondition "
                  "absent - it is an ordinary W1C register again",
                  clear_allowed && cleared && clear_refused && still_set);

    // And the ORDER, which is the other half of the workaround. The ISR
    // body clears the disabled-interrupt flags first and the enabled
    // ones second; what a caller can check is that it SERVED only the
    // enabled ones and swept both.
    const uint32_t before = L1::status();
    const uint32_t served = L1::isr();
    const uint32_t after = L1::status();
    print(serial, "  the ISR body over ISR = ", hex(before), " with IER = ",
          hex(L1::interrupts()), ": served ", hex(served), ", left ",
          hex(after), crlf);
    bench.verdict("...and the ISR body implements the erratum's ORDER: it "
                  "sweeps the flags whose interrupt is disabled FIRST and the "
                  "enabled ones second, and returns only the second group - "
                  "which is what a shared vector answers with",
                  (before & LptimFlag::all) != 0u &&
                      (served & ~L1::interrupts()) == 0u &&
                      (after & before & LptimFlag::all) == 0u);

    // 2.8.1, THE STRUCTURAL HALF: no verb in this driver clears ENABLE,
    // and disable() is the RCC reset the erratum's workaround demands.
    // What a bench CAN show is that the two are distinguishable: an
    // ENABLE clear would leave the configuration standing, and this does
    // not.
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    (void)L1::configure({.prescaler = LptimPrescaler::div64,
                         .output_inverted = true});
    L1::enable();
    (void)L1::set_arr(1234);
    (void)L1::wait_arr_ok();
    (void)L1::start_continuous();
    const uint32_t cfgr_live = L1::regs().CFGR;
    const uint32_t arr_live = L1::regs().ARR;
    L1::disable();
    const uint32_t cfgr_dead = L1::regs().CFGR;
    const uint32_t arr_dead = L1::regs().ARR;
    const bool still_enabled = L1::enabled();
    print(serial, "  before disable(): CFGR=", hex(cfgr_live), " ARR=",
          arr_live, "; after: CFGR=", hex(cfgr_dead), " ARR=", arr_dead,
          " ENABLE=", still_enabled, crlf);
    bench.verdict("ES0548 2.8.1's workaround IS the disable: disable() takes "
                  "the whole block through RCC_APBRSTR1, so the configuration "
                  "goes with it - which a CR.ENABLE clear, the thing the "
                  "erratum forbids, would not have done",
                  cfgr_live != 0u && arr_live == 1234u && cfgr_dead == 0u &&
                      arr_dead == 1u && !still_enabled);

    bench.skip("ES0548 2.8.1 itself is not staged: reproducing it needs the very "
               "ENABLE clear this driver has no verb for, its own description "
               "calls the occurrence \"very low\", and the failure mode - a "
               "wake-up signal frozen active - would leave the board unable to "
               "enter Stop at all");

    quiet_everything();
}

// =============================================================================
// j - LPTIM2: the second instance on its own pads
// =============================================================================
//
// Everything above this line is LPTIM1's. LPTIM2 is the SAME
// LPTIM_TypeDef at another address, and the manual's own tables say it
// is not the same peripheral: no encoder, no input channel 2, a
// different fifth trigger row, two input codes LPTIM1 has not, another
// EXTI line, another DMAMUX trigger input and a vector it shares with
// TIM7 instead of TIM6 and the DAC - on the parts that HAVE a TIM7 and a
// TIM6, the G031/G041 class having neither and giving each LPTIM a line
// of its own. This letter puts it through what letters a, c, d and e
// measure on LPTIM1, on ITS OWN THREE PADS (the package's own - see
// out2_sel and its neighbours) and adds the two things only a second
// instance can show: the asymmetries as refusals, and one vector with
// two owners.

/// LPTIM2's counter, read the way the chapter allows (26.7.8's double
/// read where it can settle, one read where it cannot).
uint16_t counter2_now() {
    const std::optional<uint16_t> v = L2::count();
    return v.value_or(L2::count_raw());
}

/// The counter moving first, as counts_over() says why.
std::optional<uint32_t> counts2_over(uint32_t ms) {
    const uint16_t z = L2::count_raw();
    if (!brio::wait_until<Ruler>([z] { return L2::count_raw() != z; }, 10'000)) {
        return std::nullopt;
    }
    const uint16_t a = counter2_now();
    const Span w;
    while (w.within(ms)) {
    }
    const uint16_t b = counter2_now();
    return static_cast<uint32_t>((static_cast<uint32_t>(b) - a) & 0xFFFFu);
}

bool free_run2(LptimClock src, LptimPrescaler p) {
    L2::init();
    L2::kernel_clock(src);
    if (!L2::configure({.prescaler = p})) {
        return false;
    }
    L2::enable();
    if (!L2::set_arr(0xFFFFu) || !L2::wait_arr_ok()) {
        return false;
    }
    (void)L2::clear_flags(LptimFlag::all);
    return L2::start_continuous();
}

/// LPTIM2_OUT's own pad, sampled through its port's IDR - PORT D on the
/// 64-pin parts, the only place in this stratum that reads it, and port
/// A on the LQFP32. Same rule as every other pad sampler here: the loop
/// must not branch on what it reads.
uint32_t pad_out2_permille(uint32_t samples) {
    uint32_t high = 0;
    for (uint32_t i = 0; i < samples; ++i) {
        high += (Port<out2_sel.port>::in() >> out2_sel.pin) & 1u;
    }
    return (high * 1000u + samples / 2u) / samples;
}

/// The 64 kHz waveform the pad sampler wants, on LPTIM2.
bool pwm2_64k(uint16_t compare, bool inverted = false) {
    L2::init();
    L2::kernel_clock(LptimClock::pclk);
    if (!L2::configure({.prescaler = LptimPrescaler::div1,
                        .output_inverted = inverted})) {
        return false;
    }
    L2::enable();
    if (!L2::set_arr(999) || !L2::wait_arr_ok()) {
        return false;
    }
    (void)L2::clear_flags(LptimFlag::all);
    if (!L2::set_cmp(compare) || !L2::wait_cmp_ok()) {
        return false;
    }
    (void)L2::clear_flags(LptimFlag::cmpok);
    return L2::start_continuous();
}

/// N pull-walked edges on LPTIM2's own IN1 pad.
void walk_in1_2(uint32_t edges, uint32_t half_us) {
    for (uint32_t i = 0; i < edges; ++i) {
        walk<In1Pin2>(true, half_us);
        walk<In1Pin2>(false, half_us);
    }
}

// The two asymmetries as COMPILE-TIME facts, so the verdicts below can
// say "at compile time and at run time alike" and mean it literally:
// `lptim_config_valid()` is the constexpr checker `configure<cfg>()`
// static_asserts on, and these are the same calls in the same place a
// static_assert makes them.
// AND ON A PART WITH NO COMP3 THE ROW IS A SIGNAL THAT DOES NOT EXIST:
// lptim.hpp's fifth row asks comp_present(3), so lptim_ext_trig5 is
// refused on BOTH instances there. The claim is written as the reserve's
// own fact so it holds either way.
static_assert(lptim_config_valid(1, LptimConfig{
                  .trigger = LptimTrigger::comp3_out,
                  .trigger_edge = LptimTriggerEdge::rising}) == comp_present(3));
static_assert(!lptim_config_valid(2, LptimConfig{
                  .trigger = LptimTrigger::comp3_out,
                  .trigger_edge = LptimTriggerEdge::rising}));
static_assert(lptim_config_valid(2, LptimConfig{
                  .trigger = LptimTrigger::tamp_trg3,
                  .trigger_edge = LptimTriggerEdge::rising}));
static_assert(!lptim_config_valid(1, LptimConfig{
                  .trigger = LptimTrigger::tamp_trg3,
                  .trigger_edge = LptimTriggerEdge::rising}));
// AND THE SAME GOES FOR THE INPUT MULTIPLEXER'S TWO EXTRA CODES: what
// makes them LPTIM2's is the instance, but what makes them EXIST is a
// comparator, so each claim is written against the reserve's own
// presence fact and holds on a part with two comparators, on one with
// three, and on one with none.
static_assert(
    lptim_config_valid(2, LptimConfig{.input1 = LptimInput1::comp2_out}) ==
    comp_present(2));
static_assert(
    lptim_config_valid(2, LptimConfig{.input1 = LptimInput1::comp1_or_comp2}) ==
    (comp_present(1) && comp_present(2)));
static_assert(
    !lptim_config_valid(1, LptimConfig{.input1 = LptimInput1::comp2_out}));
static_assert(
    !lptim_config_valid(1, LptimConfig{.input1 = LptimInput1::comp1_or_comp2}));

/// ONE VECTOR, TWO OWNERS - where the part has a second owner to put on
/// it. Everything the leg touches beyond LPTIM2 is TIM7's, so the whole
/// leg is the gated one and the letter's other verdicts are untouched.
template <bool present = tim_present(7)>
void tj_shared_line() {
    if constexpr (present) {
        using T7 = Tim7<present>;
        l2_irqs = 0;
        l2_served = 0;
        t7_irqs = 0;
        t7_served = 0;
        L2::init();
        L2::kernel_clock(LptimClock::pclk);
        (void)L2::configure({.prescaler = LptimPrescaler::div128,
                             .interrupts = LptimFlag::arrm});
        L2::enable();
        (void)L2::set_arr(499);          // 500 kHz / 500 = 1 kHz of ARRM
        (void)L2::wait_arr_ok();
        (void)L2::clear_flags_raw(LptimFlag::all);
        T7::init();
        const bool t7_cfg = T7::configure({.prescaler = 63, .period = 999});
        T7::interrupts(T7::update_interrupt, true);
        tim7_live = true;
        Nvic::clear_pending(L2::irq());
        Nvic::enable(L2::irq());
        (void)L2::start_continuous();
        T7::enable(true);
        brio::spin_us<Ruler>(20000);
        T7::enable(false);
        Nvic::disable(L2::irq());
        tim7_live = false;
        const uint32_t l2n = l2_irqs;
        const uint32_t t7n = t7_irqs;
        const uint32_t l2s = l2_served;
        const uint32_t t7s = t7_served;
        print(serial, "  20 ms on the shared line: LPTIM2 served ", l2n,
              " times (flags ", hex(l2s), "), TIM7 ", t7n, " times (flags ",
              hex(t7s), ") - one vector, NVIC line ",
              static_cast<int32_t>(L2::irq()), crlf);
        bench.verdict("LPTIM2's interrupt reaches the handler the reserve "
                      "names for its line and TIM7's reaches the SAME handler "
                      "in the same window - one vector, two owners, each body "
                      "returning exactly the flags its own enable asked for, "
                      "and each CLEARING them (a flag left standing would have "
                      "re-entered the handler for ever instead of twenty times "
                      "in twenty milliseconds)",
                      t7_cfg && l2n >= 15u && t7n >= 15u &&
                          l2s == LptimFlag::arrm && t7s == T7::update_flag);
        T7::release();
    } else {
        bench.skip("two owners answering on ONE vector needs a TIM7 to share "
                   "LPTIM2's line, and this part has neither TIM6 nor TIM7 "
                   "(tim_present(7) is false - the reserve finds no TIM7_BASE, "
                   "and so names this line LPTIM2's own, LPTIM2_IRQn, exactly as "
                   "it names LPTIM1's LPTIM1_IRQn). That the two LPTIMs are on "
                   "DIFFERENT lines here is claimed by this letter's first "
                   "verdict, which reads the derivation both ways.");
    }
}

void tj_lptim2() {
    feed();
    quiet_everything();
    (void)wall_up();

    // WHAT LPTIM2 IS, out of the reserve - and none of it is readable in
    // any register: the device header declares one struct for both
    // instances, so every difference below is the MANUAL'S, stated in
    // device_tables.hpp with its citation.
    print(serial, "  LPTIM2: encoder=", L2::has_encoder, " input2=",
          L2::has_input2, " EXTI line ", L2::exti_line, " DMAMUX trigger ",
          L2::dmamux_generator_input, "; LPTIM1: encoder=", L1::has_encoder,
          " input2=", L1::has_input2, " EXTI line ", L1::exti_line,
          " DMAMUX trigger ", L1::dmamux_generator_input, crlf);
    print(serial, "  the two vectors: LPTIM1 on NVIC line ",
          static_cast<int32_t>(L1::irq()), ", LPTIM2 on ",
          static_cast<int32_t>(L2::irq()),
          tim_present(7) ? " - shared with TIM7, which this part has"
                         : " - its own, this part having no TIM7 to share it "
                           "with",
          crlf);
    // THE VECTOR HALF IS WRITTEN AS THE RESERVE'S OWN DERIVATION and not
    // as one part's enumerator: a line is LPTIM2's alone where there is
    // no TIM7 and shared where there is, and the claim below is the same
    // sentence either way.
    bench.verdict("the reserve's LPTIM2 is the manual's: no encoder (table "
                  "135), no input channel 2 (figure 271's footnote), EXTI "
                  "line 30 and DMAMUX trigger input 21 where LPTIM1 has 29 "
                  "and 20 - and a vector that is NEVER LPTIM1's, shared with "
                  "TIM7 exactly where the part has one",
                  !L2::has_encoder && !L2::has_input2 && L2::exti_line == 30u &&
                      L2::dmamux_generator_input == 21u &&
                      L1::exti_line == 29u && L1::dmamux_generator_input == 20u &&
                      L2::irq() == lptim_irq(2) && L1::irq() != L2::irq() &&
                      (!tim_present(7) || tim_irq(7) == lptim_irq(2)));

    // THE FIFTH TRIGGER ROW IS NOT THE SAME SIGNAL ON THE TWO INSTANCES
    // (tables 138 and 139), which is why the enum names the SIGNAL and
    // the checker takes the instance. Each row is legal on one and
    // refused on the other, both ways round.
    const bool rows_ok =
        lptim_config_valid(1, LptimConfig{.trigger = LptimTrigger::comp3_out,
                                          .trigger_edge = LptimTriggerEdge::rising}) ==
            comp_present(3) &&
        !lptim_config_valid(2, LptimConfig{.trigger = LptimTrigger::comp3_out,
                                           .trigger_edge = LptimTriggerEdge::rising}) &&
        lptim_config_valid(2, LptimConfig{.trigger = LptimTrigger::tamp_trg3,
                                          .trigger_edge = LptimTriggerEdge::rising}) &&
        !lptim_config_valid(1, LptimConfig{.trigger = LptimTrigger::tamp_trg3,
                                           .trigger_edge = LptimTriggerEdge::rising});
    print(serial, "  lptim_ext_trig5 on LPTIM1 (COMP3_OUT): ",
          comp_present(3) ? "legal" : "refused, this part has no COMP3", crlf);
    bench.verdict("and table 139's fifth trigger row is NOT table 138's: "
                  "COMP3_OUT is LPTIM1's alone and refused on LPTIM2 - and "
                  "refused on LPTIM1 too where the part has no third "
                  "comparator - while TAMP_TRG3 is legal on LPTIM2 and "
                  "refused on LPTIM1: the same TRIGSEL code, two different "
                  "signals",
                  rows_ok);

    // AND THE INPUT MULTIPLEXER DISAGREES MORE (tables 140 and 142):
    // LPTIM2's IN1 reaches COMP2_OUT and the OR of the two comparators,
    // codes LPTIM1's mux leaves unconnected. Both are TWO facts at once -
    // the instance's and the comparator's - and a part with no
    // comparator refuses them on BOTH instances, which is the same
    // sentence with one of its two reasons spent.
    const bool mux_ok =
        (lptim_config_valid(2, LptimConfig{.input1 = LptimInput1::comp2_out}) ==
         comp_present(2)) &&
        (lptim_config_valid(
             2, LptimConfig{.input1 = LptimInput1::comp1_or_comp2}) ==
         (comp_present(1) && comp_present(2))) &&
        !lptim_config_valid(1, LptimConfig{.input1 = LptimInput1::comp2_out}) &&
        !lptim_config_valid(1, LptimConfig{.input1 = LptimInput1::comp1_or_comp2}) &&
        !L1::configure({.input1 = LptimInput1::comp2_out});
    print(serial, "  IN1SEL's two extra codes on LPTIM2: ",
          comp_present(2) ? "legal"
                          : "refused, this part has no comparator at all",
          crlf);
    bench.verdict("table 142 gives LPTIM2 two input-1 codes table 140 leaves "
                  "unconnected on LPTIM1 - COMP2_OUT and the OR of both "
                  "comparators - each accepted on LPTIM2 where the part has "
                  "the comparators behind it, refused on LPTIM1 always, and "
                  "refused on both where the part has none: at compile time "
                  "and at run time alike",
                  mux_ok);

    // THE PADS, before anything rests on them. Same two questions letter
    // a asks of LPTIM1's four: does each follow its own pull as a plain
    // input, and does it still do so with the pad handed to the LPTIM?
    Rcc::io_clock(out2_sel.port, true);
    Rcc::io_clock(in1_2_sel.port, true);
    Rcc::io_clock(etr2_sel.port, true);
    const bool out2_plain = pull_walks<Out2Pin>(false, out2_sel.function);
    const bool in1_plain = pull_walks<In1Pin2>(false, in1_2_sel.function);
    const bool etr_plain = pull_walks<Etr2Pin>(false, etr2_sel.function);
    const bool in1_af = pull_walks<In1Pin2>(true, in1_2_sel.function);
    const bool etr_af = pull_walks<Etr2Pin>(true, etr2_sel.function);
    Out2Pin::analog();
    In1Pin2::analog();
    Etr2Pin::analog();
    print(serial, "  pull-walk as plain inputs: OUT on P",
          static_cast<char>(out2_sel.port), static_cast<uint32_t>(out2_sel.pin),
          " ", out2_plain, ", IN1 on P", static_cast<char>(in1_2_sel.port),
          static_cast<uint32_t>(in1_2_sel.pin), " ", in1_plain, ", ETR on P",
          static_cast<char>(etr2_sel.port), static_cast<uint32_t>(etr2_sel.pin),
          " ", etr_plain, "; under LPTIM2's own alternate function: IN1 ",
          in1_af, " ETR ", etr_af, crlf);
    bench.verdict("LPTIM2's three pads are free on this board - the OUT, IN1 "
                  "and ETR rows the package really bonds each follow their own "
                  "internal pull between the rails",
                  out2_plain && in1_plain && etr_plain);
    bench.verdict("and the pull survives the handover on THIS function too: a "
                  "pad given to an LPTIM2 input still walks, which is what "
                  "makes the second instance as wireless as the first",
                  in1_af && etr_af);

    // THE FOUR KERNEL CLOCKS, through RCC_CCIPR's OTHER field. LPTIM2SEL
    // is a different field of the same register, and nothing but a bench
    // says the reserve's position for it is right.
    // The bands as letter a derives them (counted_band()).
    struct Src {
        const char* name;
        LptimClock code;
        LptimPrescaler presc;
        uint32_t nominal;
        uint32_t rate_lo;
        uint32_t rate_hi;
    };
    const Src sources[] = {
        {"LSE", LptimClock::lse, LptimPrescaler::div1, 32'768, 32'768, 32'768},
        {"LSI", LptimClock::lsi, LptimPrescaler::div1, lsi_nominal, 29'500,
         34'000},
        {"HSI16/128", LptimClock::hsi16, LptimPrescaler::div128, 125'000,
         hsi_low(125'000), hsi_high(125'000)},
        {"PCLK/128", LptimClock::pclk, LptimPrescaler::div128, 500'000,
         hsi_low(500'000), hsi_high(500'000)},
    };
    Rcc::lsi_enable(true);
    (void)Rcc::lsi_wait_ready();
    bool rates_ok = true;
    for (const Src& s : sources) {
        feed();
        if (s.code == LptimClock::lse && !wall_on_lse) {
            bench.skip("LPTIM2SEL's LSE code needs a crystal, and none starts on "
                       "this board - the other three codes of the same field are "
                       "below");
            continue;
        }
        if (!free_run2(s.code, s.presc)) {
            rates_ok = false;
            continue;
        }
        const std::optional<uint32_t> n = counts2_over(100);
        const uint32_t hz = n.has_value() ? *n * 10u : 0u;
        const Band b = counted_band(s.rate_lo, s.rate_hi, 100u, s.code == slow_clock);
        print(serial, "  LPTIM2 kernel clock ", s.name, ": ", hz,
              " counts a second (nominal ", s.nominal, ", off by ",
              permille_off(hz, s.nominal), " per mille; the band ", b.lo, "..", b.hi, ")",
              crlf);
        rates_ok = rates_ok && within(hz, b.lo, b.hi);
    }
    bench.verdict("every code of RCC_CCIPR.LPTIM2SEL this board can supply a "
                  "root for drives the second counter, each inside its own "
                  "document's band - so the reserve's field position for "
                  "LPTIM2 is right",
                  rates_ok);

    // THE WAVEFORM ON LPTIM2_OUT, off whichever pad this package gives
    // it. Same arithmetic as letter c measured on PB0, on another pad of
    // another instance.
    feed();
    Out2Pad::claim();
    struct Duty {
        uint16_t cmp;
        uint32_t want;
    };
    const Duty duties[] = {{0, 1000}, {249, 751}, {499, 501}, {749, 251},
                           {899, 101}};
    bool duty_ok = true;
    for (const Duty& d : duties) {
        feed();
        if (!pwm2_64k(d.cmp)) {
            duty_ok = false;
            continue;
        }
        brio::spin_us<Ruler>(2000);
        const uint32_t got = pad_out2_permille(60000);
        print(serial, "  LPTIM2 ARR 999, CMP ", d.cmp, ": P",
              static_cast<char>(out2_sel.port),
              static_cast<uint32_t>(out2_sel.pin), " high ", got,
              " per mille, (ARR - CMP + 1)/(ARR + 1) = ", d.want, crlf);
        duty_ok = duty_ok && got + sampler_permille >= d.want &&
                  got <= d.want + sampler_permille;
    }
    bench.verdict("LPTIM2's output follows CMP as letter c measured on LPTIM1 - a "
                  "high time of ARR - CMP + 1 ticks of ARR + 1 to the pad sampler's "
                  "14 per mille - on the second instance's own pad, whatever port "
                  "and alternate function the package puts it on",
                  duty_ok);

    (void)pwm2_64k(749);
    brio::spin_us<Ruler>(2000);
    const uint32_t straight = pad_out2_permille(60000);
    (void)pwm2_64k(749, true);
    brio::spin_us<Ruler>(2000);
    const uint32_t inverted = pad_out2_permille(60000);
    print(serial, "  CMP = 749 on P", static_cast<char>(out2_sel.port),
          static_cast<uint32_t>(out2_sel.pin), ": WAVPOL 0 gives ", straight,
          " per mille and WAVPOL 1 gives ", inverted, crlf);
    bench.verdict("and WAVPOL inverts LPTIM2's waveform and nothing else",
                  within(straight, 251u - sampler_permille, 251u + sampler_permille) &&
                      within(inverted, 749u - sampler_permille, 749u + sampler_permille));

    // THE DMAMUX TRIGGER INPUT, which is the reserve's OTHER number: 21
    // for LPTIM2_OUT where LPTIM1_OUT is 20. A request generator on that
    // input counts this timer's own edges with no pad and no CPU.
    feed();
    Dma1::bus_clock(true);
    Dma1::reset();
    L2::init();
    L2::kernel_clock(slow_clock);
    (void)L2::configure({.prescaler = LptimPrescaler::div1});
    L2::enable();
    (void)L2::set_arr(1);
    (void)L2::wait_arr_ok();
    (void)L2::set_cmp(0);
    (void)L2::wait_cmp_ok();
    (void)L2::start_continuous();

    static uint32_t sink2 = 0;
    static const uint32_t source_word2 = 0xA5A5A5A5u;
    (void)Gen0::configure(L2::dmamux_generator_input, DmaMuxEdge::rising, 1);
    (void)EdgeCh::prepare(DmaTransfer{
        .peripheral = const_cast<uint32_t*>(&source_word2),
        .memory = &sink2,
        .count = 20000,
        .config = {.direction = DmaDirection::peripheral_to_memory,
                   .peripheral_increment = false,
                   .memory_increment = false,
                   .peripheral_width = DmaWidth::word,
                   .memory_width = DmaWidth::word}});
    DmaMux::request(EdgeCh::mux_channel, Gen0::request_id);
    (void)EdgeCh::enable(true);
    Gen0::enable(true);
    console_drain();
    const uint16_t g0 = EdgeCh::count();
    const Span gen2_window;
    while (gen2_window.within(200u)) {
    }
    const uint16_t g1 = EdgeCh::count();
    Gen0::enable(false);
    EdgeCh::stop();
    const uint32_t edge_hz = static_cast<uint32_t>(g0 - g1) * 5u;
    // The band as letter c's (counted_band(), same root).
    const uint32_t want2_hz = slow_hz / 2u;
    const Band edge2_band = counted_band(want2_hz, want2_hz, 200u, true);
    const uint32_t edge2_lo = edge2_band.lo;
    const uint32_t edge2_hi = edge2_band.hi;
    print(serial, "  LPTIM2_OUT at ARR = 1 on the ", slow_name(),
          ": the DMAMUX generator on trigger input ",
          L2::dmamux_generator_input, " counted ", edge_hz,
          " rising edges a second, against ", want2_hz, " (the band ", edge2_lo, "..",
          edge2_hi, ")", crlf);
    bench.verdict("table 56's trigger input 21 IS LPTIM2_OUT: a DMA channel "
                  "with no peripheral counts the second timer's output at "
                  "half its kernel clock, with no pad and no CPU in the loop",
                  within(edge_hz, edge2_lo, edge2_hi));
    Dma1::reset();
    Dma1::bus_clock(false);
    Out2Pad::release();

    // COUNTER MODE ON LPTIM2'S OWN INPUT. Both arrangements of 26.4.12,
    // and the five lost edges counted again on the other instance.
    feed();
    In1Pad2::claim_input(PinPull::down);
    L2::init();
    L2::kernel_clock(LptimClock::pclk);
    const bool sampled_up = L2::configure({.count_external = true,
                                           .input1 = LptimInput1::pad});
    L2::enable();
    (void)L2::set_arr(0xFFFFu);
    (void)L2::wait_arr_ok();
    (void)L2::start_continuous();
    brio::spin_us<Ruler>(500);
    const uint16_t s0 = L2::count_raw();
    walk_in1_2(20, 60);
    const uint32_t sampled = static_cast<uint32_t>((L2::count_raw() - s0) & 0xFFFFu);

    L2::init();
    L2::kernel_clock(LptimClock::pclk);
    const bool clocked_up =
        L2::configure({.clock = LptimClockSource::external_input1,
                       .clock_polarity = LptimClockPolarity::rising,
                       .input1 = LptimInput1::pad});
    L2::enable();
    (void)L2::set_arr(0xFFFFu);
    (void)L2::wait_arr_ok();
    (void)L2::start_continuous();
    walk<In1Pin2>(false, 200);
    walk_in1_2(20, 60);
    const uint32_t clocked = L2::count_raw();
    print(serial, "  P", static_cast<char>(in1_2_sel.port),
          static_cast<uint32_t>(in1_2_sel.pin),
          " as LPTIM2_IN1: COUNTMODE = 1 counted ", sampled,
          " of 20 applied edges; CKSEL = 1 counted ", clocked, " of 20 - ",
          20u - clocked, " lost at the start", crlf);
    bench.verdict("LPTIM2's own input counts both of 26.4.12's ways: sampled "
                  "by the internal clock it loses nothing, and AS the clock "
                  "it loses the same five edges at the start that LPTIM1 does "
                  "(26.4.12's number)",
                  sampled_up && clocked_up && sampled == 20u && clocked == 15u);
    In1Pad2::release();

    // THE ROUTE THAT EXISTS ON THIS INSTANCE ALONE: IN1SEL = 3, the OR of
    // the two comparators, which table 140 leaves unconnected on LPTIM1.
    // COMP1 is the one this board can flip (a precharged PA1), and it is
    // one of the two the code ORs together - ON A PART THAT HAS
    // COMPARATORS AT ALL, the code being a refusal rather than a route
    // where there are none (the census above judges exactly that).
    feed();
#if defined(COMP1_BASE)
    C1::init();
    constexpr CompConfig comp_cfg{.positive = CompPositive::input2,   // PA1
                                  .negative = CompNegative::vrefint_half};
    const bool comp_up =
        C1::claim_inputs(comp_cfg) && C1::configure(comp_cfg) && C1::enable(true);
    brio::spin_us<Ruler>(500);
    L2::init();
    L2::kernel_clock(LptimClock::pclk);
    const bool or_route = L2::configure({.count_external = true,
                                         .input1 = LptimInput1::comp1_or_comp2});
    L2::enable();
    (void)L2::set_arr(0xFFFFu);
    (void)L2::wait_arr_ok();
    (void)L2::start_continuous();
    PadA1::output(false);
    brio::spin_us<Ruler>(300);
    PadA1::analog();
    brio::spin_us<Ruler>(300);
    const uint16_t c0 = L2::count_raw();
    constexpr uint32_t flips = 12;
    for (uint32_t i = 0; i < flips; ++i) {
        PadA1::output(true);
        brio::spin_us<Ruler>(300);
        PadA1::analog();
        brio::spin_us<Ruler>(300);
        PadA1::output(false);
        brio::spin_us<Ruler>(300);
        PadA1::analog();
        brio::spin_us<Ruler>(300);
    }
    const uint32_t counted = static_cast<uint32_t>((L2::count_raw() - c0) & 0xFFFFu);
    (void)C1::enable(false);
    PadA1::analog();
    print(serial, "  IN1SEL = 3 (COMP1_OUT or COMP2_OUT, LPTIM2's alone): ",
          flips, " COMP1 flips counted as ", counted, crlf);
    bench.verdict("and the mux code table 142 gives LPTIM2 alone really "
                  "routes: with COMP2 quiet, the OR of the two carries COMP1's "
                  "flips into the second counter with no pad on either side",
                  comp_up && or_route && counted == flips);
#else
    bench.skip("IN1SEL = 3 is the OR of the two comparators, and this part has "
               "no comparator at all (18.1) - there is no signal to route and "
               "brio::Comp is not a type here. What the code IS on this part is "
               "a compile-time refusal, which the mux census above claims for "
               "both instances.");
#endif

    // THE TRIGGER, on LPTIM2's own ETR pad - and with it TRGFLT, the one
    // field of 26.4.5 this suite had measured only through its twin.
    // The kernel clock is the 32 kHz root, so one filter sample is some
    // 30 us and eight are some 250: a 60 us pulse must not trigger and a
    // 2 ms one must, four times and thirty times the sample period being
    // the same answer at either end of table 46's range.
    feed();
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        feed();
        const bool filtered = leg == 1u;
        Etr2Pad::claim_input(PinPull::down);
        L2::init();
        L2::kernel_clock(slow_clock);
        const bool cfg_ok = L2::configure({
            .prescaler = LptimPrescaler::div1,
            .trigger_filter = filtered ? LptimFilter::samples8 : LptimFilter::none,
            .trigger = LptimTrigger::etr_pad,
            .trigger_edge = LptimTriggerEdge::rising});
        L2::enable();
        (void)L2::set_arr(0xFFFFu);
        (void)L2::wait_arr_ok();
        (void)L2::clear_flags(LptimFlag::all);
        (void)L2::start_continuous();
        brio::spin_us<Ruler>(1000);
        const uint16_t armed_at = L2::count_raw();
        // Ten 60 us blips: shorter than eight samples of the root.
        for (uint32_t i = 0; i < 10u; ++i) {
            walk<Etr2Pin>(true, 60);
            walk<Etr2Pin>(false, 2000);
        }
        brio::spin_us<Ruler>(3000);
        const uint16_t after_blips = L2::count_raw();
        const bool blip_trig = (L2::status() & LptimFlag::exttrig) != 0u;
        // And one 2 ms pulse, well past the filter's window.
        walk<Etr2Pin>(true, 3000);
        brio::spin_us<Ruler>(3000);
        const uint16_t after_long = L2::count_raw();
        const bool long_trig = (L2::status() & LptimFlag::exttrig) != 0u;
        walk<Etr2Pin>(false, 200);
        Etr2Pad::release();
        print(serial, "  ETR on P", static_cast<char>(etr2_sel.port),
              static_cast<uint32_t>(etr2_sel.pin), ", TRGFLT ",
              filtered ? "8 samples" : "off", ": armed at ", armed_at,
              ", after ten 60 us blips ", after_blips, " (EXTTRIG ",
              blip_trig, "), after one 2 ms pulse ", after_long, " (EXTTRIG ",
              long_trig, ")", crlf);
        if (!filtered) {
            bench.verdict("LPTIM2's ETR pad arms the counter rather than "
                          "starting it, and with TRGFLT off the FIRST 60 us "
                          "blip is a trigger like any other",
                          cfg_ok && armed_at == 0u && after_blips != 0u &&
                              blip_trig);
        } else {
            bench.verdict("and TRGFLT IS A REAL THRESHOLD, measured here for "
                          "the first time on its own rather than through "
                          "CKFLT's twin: at one sample per ~30 us eight "
                          "samples reject ten 60 us blips outright - counter "
                          "still at zero, EXTTRIG never set - and pass a 2 ms "
                          "pulse",
                          cfg_ok && armed_at == 0u && after_blips == 0u &&
                              !blip_trig && after_long != 0u && long_trig);
        }
    }

    // ONE VECTOR, TWO OWNERS. Table 61 puts LPTIM2 and TIM7 on the same
    // line, and the only way to show a line is shared is to make both
    // owners speak on it and have each body answer for its own flags -
    // WHICH NEEDS A SECOND OWNER. The G031/G041 class has no TIM7 (and
    // no TIM6), so there the line is LPTIM2's alone and the leg is a
    // claim with no subject: `tim_present(7)` gates it, the timer being
    // reached through the dependent alias because a plain function may
    // not spell an absent instance at all.
    feed();
    tj_shared_line();

    quiet_everything();
}

// ---------------------------------------------------------------------------
// The menu
// ---------------------------------------------------------------------------

void banner() {
    print(serial, crlf,
          "test_stm32_lptim - the low-power timers and the third sleep site "
          "(no wires)", crlf);
    bench.menu();
    print(serial, "  z  run them all", crlf);
}

/// TIM7's half of the shared handler, and NOTHING on a part with no
/// TIM7: a handler is a plain function and may not spell an absent
/// instance, so the body that would is a template gated on the same
/// reserve fact letter j's leg is.
template <bool present = tim_present(7)>
[[gnu::always_inline]] inline void service_tim7() {
    if constexpr (present) {
        if (tim7_live) {
            const uint32_t from_tim = Tim7<present>::isr();
            if (from_tim != 0u) {
                t7_served = from_tim;
                t7_irqs = t7_irqs + 1u;
            }
        }
    }
}

}   // namespace

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Serial::isr(); }

/// LPTIM1's vector, shared with TIM6 and the DAC where the part has
/// them and its own where it has not - the NAME derived by the reserve
/// from the presence of the timer it would share with, because an
/// enumerator is not something the preprocessor can probe.
extern "C" void BRIO_STM32G0_LPTIM1_HANDLER() {
    if (site_round) {
        Site::isr();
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

/// LPTIM2's vector, shared with TIM7 where the part has one (table 61)
/// and its own where it has not. Letter j makes BOTH owners speak on it
/// where there are two, which is the only way a shared line can be shown
/// to be one: each body clears and returns exactly the flags its own
/// enable asked for, and TIM7's is called only while the letter says its
/// bus clock is open.
extern "C" void BRIO_STM32G0_LPTIM2_HANDLER() {
    const uint32_t from_lptim = brio::Lptim<2>::isr();
    if (from_lptim != 0u) {
        l2_served = from_lptim;
        l2_irqs = l2_irqs + 1u;
    }
    service_tim7();
}

extern "C" void RTC_TAMP_IRQHandler() { (void)brio::Rtc::isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    brio::Pwr::bus_clock(true);
    brio::Pwr::rtc_domain_unlock(true);
    brio::RtcDomain::apb_clock(true);

    // THE RTC DOMAIN IS NEVER RESET HERE, and that is a standing rule of
    // this suite and not an accident: RTCSEL is one-way, so a wall would
    // sometimes want a BDRST - and a BDRST costs the backup registers
    // other suites own. What this boot does instead is TAKE WHAT IT
    // FINDS. A domain already on a root is kept; an EMPTY one is claimed
    // for the crystal if the crystal starts and for LSI if it does not,
    // which is what a board with no X2 fitted has. A domain committed to
    // a crystal that does not run leaves this suite with no wall at all,
    // and the letters that need one skip by name.
    const brio::RtcClockSource had = brio::RtcDomain::selected();
    brio::RtcClockSource take = had;
    if (had == brio::RtcClockSource::lse) {
        brio::RtcDomain::lse_enable(true);
        wall_on_lse = brio::RtcDomain::lse_wait_ready(4'000'000UL);
    } else if (had == brio::RtcClockSource::lsi) {
        wall_on_lse = false;
        brio::Rcc::lsi_enable(true);
        (void)brio::Rcc::lsi_wait_ready();
    } else {
        brio::RtcDomain::lse_enable(true);
        wall_on_lse = brio::RtcDomain::lse_wait_ready(4'000'000UL);
        if (wall_on_lse) {
            take = brio::RtcClockSource::lse;
        } else {
            brio::RtcDomain::lse_enable(false);
            brio::Rcc::lsi_enable(true);
            take = brio::Rcc::lsi_wait_ready() ? brio::RtcClockSource::lsi
                                               : brio::RtcClockSource::none;
        }
    }
    slow_clock = wall_on_lse ? brio::LptimClock::lse : brio::LptimClock::lsi;
    // THE SCALE, before anything is timed on it. A crystal is 32768 Hz
    // by construction; an LSI is only bounded (table 46), so it is
    // WEIGHED - on every board: it is the wall's scale where no crystal
    // runs, and everywhere the rate the LSI rows of letters a, g and j
    // are read against, a die fact rather than one die's constant.
    const uint32_t measured = measure_lsi_hz();
    if (measured != 0u) {
        lsi_nominal = measured;
        lsi_weighed = true;
        if (!wall_on_lse) {
            slow_hz = measured;
        }
    }
    if (take != brio::RtcClockSource::none &&
        (had == take || had == brio::RtcClockSource::none)) {
        if (brio::RtcDomain::open(take)) {
            brio::Rtc::bypass_shadow(true);
            wall_ready = wall_up();
        }
    }

    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    const bool wd = brio::Iwdg::arm(brio::IwdgConfig{
        .prescaler = brio::IwdgPrescaler::div256,
        .reload = 0x0FFF,
        .window = 0x0FFF});
    brio::enable_interrupts();

    bench.letter('a', "the block, the pads and the four kernel clocks", ta_block);
    bench.letter('b', "counting: prescalers, modes, the two resets, PRELOAD",
                 tb_counting);
    bench.letter('c', "the waveform and its arithmetic, off the pad", tc_waveform);
    bench.letter('d', "counter mode: sampled, clocked, filtered, internal",
                 td_counter_mode);
    bench.letter('e', "triggers: a pad, an RTC alarm, a comparator, a timeout",
                 te_triggers);
    bench.letter('f', "encoder mode on LPTIM1, and LPTIM2 refused", tf_encoder);
    bench.letter('g', "THROUGH STOP: which clocks survive, and the wake",
                 tg_through_stop);
    bench.letter('h', "THE THIRD SLEEP SITE, with the RTC left alone", th_site);
    bench.letter('i', "the two errata, as code and as measurement", ti_errata);
    bench.letter('j', "LPTIM2 on its own pads: the asymmetries, TRGFLT, one "
                      "vector with two owners",
                 tj_lptim2);

    if (serial_ok) {
        const auto idcode = brio::DeviceIdcode::read();
        print(serial, crlf, "part DEV_ID ", hex(idcode.dev_id),
              " REV_ID ", hex(idcode.rev_id), crlf);
        print(serial, crlf, "boot: clk=", clock_ok ? "PLL 64 MHz" : "FAILED",
              " tick=", tick_ok ? "SysTick" : "FAILED",
              " wall=", wall_ready ? (wall_on_lse ? "RTC on LSE" : "RTC on LSI")
                                   : "NO RTC (letters e, g, h skip)",
              " root=", slow_hz,
              wall_on_lse ? " Hz (the crystal)"
                          : (lsi_weighed ? " Hz (LSI, weighed on TIM16)"
                                         : " Hz (LSI NOT WEIGHED - nominal)"),
              " LSI=", lsi_nominal, lsi_weighed ? " Hz (weighed)" : " (NOT WEIGHED)",
              " ruler=", cpu_ruler ? "PCLK" : "the wall",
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
