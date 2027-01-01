// test_x035_tim - the bench suite of what the CH32X035's TIM1 and TIM2 have
// and the general timer has not (ch32x035/tim.hpp): CTLR1's reserved bit 13,
// the outputs of a counter that does not run, and the chip's table as the
// silicon shows it - the gates, the addresses, the vectors, the two internal
// triggers, figure 9-1's DMA requests, the remap columns. What the two share
// with every timer of the version is the version's suite's
// (test/st/timer_v1_suite.hpp), which wants more timers than this part has.
// NO WIRE.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// THE PADS. TIM1 under its code 001 (8.3.2.1) puts its complementary output
// C2N on PB0: on the desk that is a UART wire to the CH32V006, so the suite
// runs with that board DARK (its console, or its usart_peer searching: both
// leave the pad a floating input there). Letter b checks it before it drives
// the pad - it must keep a charge of either level - and declines when it does
// not. A pad driven by its alternate function reads its own level on INDR,
// which is the instrument.
//
// What is exercised, letter by letter:
//   a  the block: every register's reset value on both timers - CTLR1
//      bar its "reserved" bit 13, which this die reads set (printed), and
//      DMAADR (the burst's window onto CTLR1) with it - bit 13 kept by
//      configure() as it reads, the remap field written and refused beyond
//      its codes
//   b  the levels: a timer that never ran driving its output low, the HOLD
//      while the counter is stopped, MOE letting the output go (floating)
//      and - bit 13 cleared - driving the idle level OIS2N
//   d  THE TABLE'S LINKS AND LINES: TIM2 counting TIM1's update on ITR0,
//      TIM1 counting TIM2's on ITR1, each master's update counted by its
//      own vector over the same window
//   e  the DMA requests: CCxDE on each channel of both timers and UDE,
//      each match or update moving one item on the channel figure 9-1
//      names, and a software update raising the update's request
//   g  TIM2'S OUTPUTS ON A PAD: C2N on PB12 - a header pin and nothing
//      else - under TIM2_RM 101 and 110, forced levels read off the pad.
//      Both codes put channel 1's CH1 and C1N on the debug port (PC19,
//      PC18): the letter never enables channel 1 and never claims those pads
//
// THE SUPPLY at boot: the voltage detector at 3.0 V (pwr.hpp); an image
// that drives a link pad from a sagging rail refuses every letter.
//
// build: boards = x035f8
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "ch32x035/afio.hpp"
#include "ch32x035/clock.hpp"
#include "ch32x035/delay.hpp"
#include "ch32x035/dma.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/pin.hpp"
#include "ch32x035/platform.hpp"
#include "ch32x035/pwr.hpp"
#include "ch32x035/ticker.hpp"
#include "ch32x035/tim.hpp"
#include "ch32x035/usart.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"
#include "util/test_wait.hpp"

using P = brio::Ch32x035Platform<>;
using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

using Serial = Uart<2, P>;
constexpr Serial serial;

TestBench<Serial, 8> bench;
volatile uint32_t t1_updates = 0;
volatile uint32_t t2_updates = 0;
bool supply_ok = true;

using T1 = Tim<1>;
using T2 = Tim<2>;
constexpr uint8_t code = 1;   ///< TIM1_RM 001: C2N on PB0
using C2nPad = TimPad<afio_tim1_pads(code).ch2n>;
static_assert(C2nPad::selection == Pad{'B', 0});
constexpr uint32_t pb0 = 1UL << 0;

bool pad(uint32_t mask) { return (Port<'B'>::in() & mask) != 0u; }

/// A timer given back with its reset line pulsed by the suite: release() does
/// not pulse it, and this suite walks figure 9-1's rows, so the next timer's
/// letter on a channel must not meet a request the last one left held there
/// (docs/ch32x035/dma.md, "A released requester").
template <typename T>
void down() {
    T::reset();
    T::release();
}

/// Everything back: both timers reset and gated off, both remap fields at
/// their default, the pads floating inputs.
void all_off() {
    down<T1>();
    down<T2>();
    (void)T1::remap(0);
    (void)T2::remap(0);
    C2nPad::release();
    Pin<'B', 12>::release();
    t1_updates = 0;
    t2_updates = 0;
}

void settle() { (void)delay_us(clock, 5); }

/// Whether PB0 floats, the far board dark (the file header): the pad charged
/// to a level through its GPIO output, let go, and read 20 us later - its own
/// capacitance holds a floating pad's charge (letter b's MOE verdict rests on
/// the same), while a pad the far board drives or pulls is back at that
/// board's level. Either level is tried, since this pad has no pull-down to
/// try a level with (RM ch. 8's opening).
bool link_pad_floats() {
    bool floating = true;
    for (const bool level : {false, true}) {
        Pin<'B', 0>::output(level);
        settle();
        Pin<'B', 0>::release();
        (void)delay_us(clock, 20);
        floating = floating && pad(pb0) == level;
    }
    return floating;
}

/// The suite's ruler (util/test_wait.hpp): the kernel ticker's own
/// cycles(), the tick count and the counter's position composed right
/// across the reload, valid while the tick runs - with interrupts enabled.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

/// The counter running at PSC 47, far from any compare: the state in which
/// a forced level reaches the pad (the outputs hold while it is stopped).
void run_far() {
    (void)T1::configure({.prescaler = 47, .period = 0xFFFF});
    T1::enable(true);
}

// ---------------------------------------------------------------------------
// a - the block
// ---------------------------------------------------------------------------
template <typename T>
bool reset_values() {
    T::init();
    auto& r = T::regs();
    const bool zero = r.CR2 == 0u && r.SMCR == 0u && r.DIER == 0u && r.SR == 0u && r.CCMR1 == 0u &&
                      r.CCMR2 == 0u && r.CCER == 0u && r.CNT == 0u && r.PSC == 0u && r.RCR == 0u &&
                      r.CCR[0] == 0u && r.CCR[1] == 0u && r.CCR[2] == 0u && r.CCR[3] == 0u &&
                      r.BDTR == 0u && r.DCR == 0u && r.OR == 0u;   // OR: SPEC's place
    print(serial, "  TIM", T::instance, " after its reset: CTLR1 ", hex(r.CR1), " ATRLR ", hex(r.ARR), crlf);
    // DMAADR is the burst's window onto the register DBA names - CTLR1 at
    // DBA's reset value - so it reads what CTLR1 reads. CTLR1's own value
    // is printed above and not judged: 12.4.1's table says zero, and what
    // this die reads in its reserved bit 13 is the silicon's.
    return zero && r.ARR == 0xFFFFu && (r.CR1 & ~tim_ctlr1_reserved13) == 0u && r.DMAR == r.CR1;
}

void ta_block() {
    all_off();
    // CTLR1 reads 0x2000 out of reset on this die, where 12.4.1 calls bit
    // 13 reserved and its table says zero: printed by reset_values(), the
    // rest of CTLR1 judged.
    bench.verdict("TIM1 at its reset: every register the table's, CTLR1 bar its reserved bit 13, and DMAADR, the "
                  "burst's window, reading what CTLR1 reads",
                  reset_values<T1>());
    bench.verdict("TIM2 the same", reset_values<T2>());
    T1::regs().CR1 = 0;
    const uint32_t cleared = T1::regs().CR1;
    T1::regs().CR1 = tim_ctlr1_reserved13;
    const uint32_t set = T1::regs().CR1;
    (void)T1::configure({.prescaler = 3});
    const uint32_t kept = T1::regs().CR1;
    // Whether the reserved bit takes a write is the silicon's (printed);
    // configure() keeping it as it reads is the driver's, judged.
    print(serial, "  bit 13 written 0 reads ", hex(cleared), ", written 1 reads ", hex(set),
          "; after configure() ", hex(kept), crlf);
    bench.verdict("configure() keeps bit 13 as it reads",
                  (kept & tim_ctlr1_reserved13) == (set & tim_ctlr1_reserved13));

    // The remap field.
    const bool wrote = T1::remap(code) && T1::remap() == code && Afio::remap_code(Remap::tim1) == code;
    const bool refused = !T1::remap(8) && T1::remap() == code;
    const bool tim2 = T2::remap(2) && T2::remap() == 2u && T2::remap(0);
    bench.verdict("TIM1_RM written 001 reads 001; a code beyond the field is refused and writes nothing",
                  wrote && refused);
    bench.verdict("TIM2_RM written and read back", tim2);
    all_off();
}

// ---------------------------------------------------------------------------
// b - the levels
// ---------------------------------------------------------------------------
void tb_levels() {
    all_off();
    if (!link_pad_floats()) {
        bench.skip("PB0 does not keep a charge: something outside holds it - the far board is not dark");
        return;
    }
    T1::init();
    (void)T1::remap(code);
    // THE NEVER-RUN TIMER: CH2 forced active, C2NE alone, MOE, the pad
    // pre-charged HIGH as a GPIO first - the counter never started.
    (void)T1::output_channel(1, {.mode = TimOutputMode::force_active, .preload = false, .enable = false,
                                 .complementary_enable = true});
    T1::main_output(true);
    Pin<'B', 0>::output(true);
    settle();
    const bool claimed = C2nPad::claim();
    settle();
    const bool never_run = pad(pb0);
    print(serial, "  C2N forced active, the counter never started, the pad pre-charged high: PB0 ",
          never_run ? "HIGH" : "LOW", crlf);
    bench.verdict("a timer that never ran DRIVES its output low: a forced level waits for the counter",
                  claimed && !never_run);
    run_far();
    settle();
    const bool running_high = pad(pb0);
    (void)T1::output_mode(1, TimOutputMode::force_inactive);
    settle();
    const bool running_low = !pad(pb0);
    bench.verdict("the counter running, the pad follows: forced active high, forced inactive low",
                  running_high && running_low);
    // THE HOLD: high, the counter stopped, a forced low written meanwhile.
    (void)T1::output_mode(1, TimOutputMode::force_active);
    settle();
    T1::enable(false);
    (void)delay_us(clock, 500);
    const bool held = pad(pb0);
    (void)T1::output_mode(1, TimOutputMode::force_inactive);
    settle();
    const bool held_through = pad(pb0);
    T1::enable(true);
    settle();
    const bool taken = !pad(pb0);
    bench.verdict("the counter stopped, the output HOLDS its level - 500 us, and through a forced level written "
                  "meanwhile, which the running counter then takes", held && held_through && taken);
    // MOE, the gate, on a running counter: cleared, the output is LET GO -
    // a level charged onto the pad through the GPIO stays there, either
    // way - and set, OCxREF is back. Then CTLR1's bit 13 (reserved in
    // 12.4.1, one out of reset) cleared: MOE clear DRIVES the idle level
    // OIS2N, written into CTLR2 by hand (a verb would write the channel).
    auto charged = [](bool level) {
        Pin<'B', 0>::output(level);
        (void)delay_us(clock, 20);
        (void)C2nPad::claim();
        (void)delay_us(clock, 20);
        return pad(pb0);
    };
    run_far();
    (void)T1::output_channel(1, {.mode = TimOutputMode::force_active, .preload = false, .enable = false,
                                 .complementary_enable = true});
    settle();
    const bool gate_open = pad(pb0);
    T1::main_output(false);
    settle();
    const bool float_low = !charged(false);
    const bool float_high = charged(true);
    T1::main_output(true);
    settle();
    const bool reopened = pad(pb0);
    print(serial, "  MOE clear: C2N keeps a charge of either level (", float_low && float_high ? "floats" : "DRIVEN",
          "); set: ", reopened ? "high" : "low", " again", crlf);
    bench.verdict("MOE clear lets C2N go - the pad floats - and MOE set gives OCxREF back", gate_open && float_low &&
                                                                                           float_high && reopened);
    bool drives = true;
    for (const bool ois : {true, false}) {
        T1::regs().CR1 = T1::regs().CR1 & ~tim_ctlr1_reserved13;
        T1::regs().CR2 = ois ? (2u << 10) : 0u;   // OIS2N
        T1::main_output(false);
        settle();
        drives = drives && charged(!ois) == ois;
        T1::main_output(true);
    }
    T1::regs().CR1 = T1::regs().CR1 | tim_ctlr1_reserved13;
    T1::regs().CR2 = 0;
    bench.verdict("CTLR1's bit 13 cleared: MOE clear DRIVES C2N at its idle level OIS2N, against a charge of the "
                  "other level, both ways", drives);
    T1::enable(false);
    all_off();
}

// ---------------------------------------------------------------------------
// d - the table's links and lines
// ---------------------------------------------------------------------------
void td_cross() {
    all_off();
    // TIM1 updates at 10 kHz (PSC 47, ATRLR 99) on TRGO; TIM2 counts them,
    // and TIM1's own vector counts the same updates. The window is 100 ms on
    // the core's counter: 1000 updates, one more or less for where the window
    // cuts and one for the enable's and the stop's own instructions.
    (void)T1::configure({.prescaler = 47, .period = 99});
    (void)T1::master(TimMasterMode::update);
    (void)TimEventCounter<T2>::setup(TimTrigger::itr0);
    T1::interrupts(T1::update_interrupt, true);
    Pfic::enable(T1::update_irq());
    T1::enable(true);
    brio::spin_us<Ruler>(100'000);
    T1::enable(false);
    Pfic::disable(T1::update_irq());
    const uint32_t counted = TimEventCounter<T2>::count();
    print(serial, "  TIM1's updates in 100 ms: ", counted, " on TIM2's ITR0, ", t1_updates,
          " in tim1_up_handler (1000 expected)", crlf);
    bench.verdict("TIM2 counts TIM1's updates on ITR0", counted >= 998u && counted <= 1002u);
    bench.verdict("and TIM1's update vector counts the same", t1_updates >= 998u && t1_updates <= 1002u);

    // The other way: TIM2 updates at 5 kHz, TIM1 counts on ITR1.
    all_off();
    (void)T2::configure({.prescaler = 47, .period = 199});
    (void)T2::master(TimMasterMode::update);
    (void)TimEventCounter<T1>::setup(TimTrigger::itr1);
    T2::interrupts(T2::update_interrupt, true);
    Pfic::enable(T2::update_irq());
    T2::enable(true);
    brio::spin_us<Ruler>(100'000);
    T2::enable(false);
    Pfic::disable(T2::update_irq());
    const uint32_t counted2 = TimEventCounter<T1>::count();
    print(serial, "  TIM2's updates in 100 ms: ", counted2, " on TIM1's ITR1, ", t2_updates,
          " in tim2_up_handler (500 expected)", crlf);
    bench.verdict("TIM1 counts TIM2's updates on ITR1", counted2 >= 498u && counted2 <= 502u);
    bench.verdict("and TIM2's vector counts the same", t2_updates >= 498u && t2_updates <= 502u);
    all_off();
}

// ---------------------------------------------------------------------------
// e - the DMA requests
// ---------------------------------------------------------------------------
/// One row of figure 9-1: CCxDE (or UDE when ch is 4) on timer n, the
/// counter at PSC 0 over a period of 100 counts with the compare at 50 -
/// a match and an update each period - and three items on the table's
/// channel, none moved before the request is enabled.
template <uint8_t n, uint8_t ch>
bool dma_row() {
    using T = Tim<n>;
    constexpr uint8_t dch = ch < 4u ? T::compare_dma_channel(ch) : T::update_dma_channel;
    using E = DmaTxEngine<dch, uint32_t>;
    constexpr uint8_t target = ch < 4u ? ch : 3u;
    T::init();
    (void)T::configure({.prescaler = 0, .period = 99});
    (void)T::output_channel(target, {.mode = TimOutputMode::frozen, .compare = 50, .preload = false, .enable = false});
    E::arm(T::ccr_address(target), 0u, DmaPriority::high);
    static const uint32_t values[3] = {50, 50, 50};
    const bool started = E::start(std::span<const uint32_t>(values));
    T::enable(true);
    (void)delay_us(clock, 20);
    const uint16_t idle_left = DmaChannel<dch>::count();
    T::interrupts(ch < 4u ? T::compare_dma(ch) : T::update_dma, true);
    (void)delay_us(clock, 20);
    const uint16_t left = DmaChannel<dch>::count();
    T::interrupts(ch < 4u ? T::compare_dma(ch) : T::update_dma, false);
    T::enable(false);
    (void)E::abandon();
    down<T>();
    const bool ok = started && idle_left == 3u && left == 0u;
    print(serial, "    TIM", n);
    if (ch < 4u) {
        print(serial, " CH", static_cast<uint8_t>(ch + 1u));
    } else {
        print(serial, " UP");
    }
    print(serial, " on DMA channel ", dch, ": ", 3u - idle_left, " moved before the enable, ", idle_left - left,
          " in the next 20 periods", crlf);
    return ok;
}

/// UG with UDE: does the software update raise the update's request?
template <uint8_t n>
uint16_t ug_moves() {
    using T = Tim<n>;
    constexpr uint8_t dch = T::update_dma_channel;
    using E = DmaTxEngine<dch, uint32_t>;
    T::init();
    (void)T::configure({.prescaler = 0, .period = 0xFFFF});
    E::arm(T::ccr_address(3), 0u, DmaPriority::high);
    static const uint32_t values[3] = {1, 2, 3};
    (void)E::start(std::span<const uint32_t>(values));
    T::interrupts(T::update_dma, true);
    for (uint8_t k = 0; k < 3u; ++k) {
        T::update();
        (void)delay_us(clock, 2);
    }
    const uint16_t left = DmaChannel<dch>::count();
    T::interrupts(T::update_dma, false);
    (void)E::abandon();
    down<T>();
    return static_cast<uint16_t>(3u - left);
}

void te_dma() {
    all_off();
    Dma::open();
    bool t1 = dma_row<1, 0>();
    t1 = dma_row<1, 1>() && t1;
    t1 = dma_row<1, 2>() && t1;
    t1 = dma_row<1, 3>() && t1;
    t1 = dma_row<1, 4>() && t1;
    bench.verdict("TIM1: CC1..CC4 on DMA channels 2, 3, 6, 4 and the update on 5, three items for three matches",
                  t1);
    bool t2 = dma_row<2, 0>();
    t2 = dma_row<2, 1>() && t2;
    t2 = dma_row<2, 2>() && t2;
    t2 = dma_row<2, 3>() && t2;
    t2 = dma_row<2, 4>() && t2;
    bench.verdict("TIM2: CC1..CC4 on DMA channels 5, 7, 1, 7 and the update on 2, the same", t2);
    const uint16_t ug1 = ug_moves<1>();
    const uint16_t ug2 = ug_moves<2>();
    print(serial, "  three software updates (UG) with UDE moved ", ug1, " items on TIM1's channel, ", ug2,
          " on TIM2's", crlf);
    bench.verdict("a software update raises the update's DMA request: one item for each UG, both timers",
                  ug1 == 3u && ug2 == 3u);
    all_off();
}

// ---------------------------------------------------------------------------
// g - TIM2's outputs on a pad: C2N on PB12
// ---------------------------------------------------------------------------
using T2C2n5 = TimPad<afio_tim2_pads(5).ch2n>;
using T2C2n6 = TimPad<afio_tim2_pads(6).ch2n>;
static_assert(T2C2n5::selection == Pad{'B', 12} && T2C2n6::selection == Pad{'B', 12},
              "TIM2_RM 101 and 11x put C2N on PB12");
constexpr uint32_t pb12 = 1UL << 12;

/// TIM2's C2N under one code: forced active and inactive on a running
/// counter read off PB12. Channel 1 - whose CH1 and C1N these codes put
/// on the debug port's PC19 and PC18 - is never enabled, and its pads are
/// never claimed (TimPad refuses them while the port is the probe's).
template <typename Pad2>
bool tim2_c2n(uint8_t code) {
    T2::init();
    const bool remapped = T2::remap(code);
    (void)T2::configure({.prescaler = 47, .period = 0xFFFF});
    (void)T2::output_channel(1, {.mode = TimOutputMode::force_active, .preload = false, .enable = false,
                                 .complementary_enable = true});
    T2::main_output(true);
    T2::enable(true);
    const bool claimed = Pad2::claim();
    settle();
    const bool high = pad(pb12);
    (void)T2::output_mode(1, TimOutputMode::force_inactive);
    settle();
    const bool low = !pad(pb12);
    const bool ch1_off = !T2::channel_enabled(0) && !T2::complementary_enabled(0);
    print(serial, "  TIM2_RM ", code, ": C2N on PB12 forced active ", high ? "high" : "LOW", ", inactive ",
          low ? "low" : "HIGH", crlf);
    Pad2::release();
    down<T2>();
    (void)T2::remap(0);
    return remapped && claimed && high && low && ch1_off;
}

void tg_tim2_pad() {
    all_off();
    const bool code5 = tim2_c2n<T2C2n5>(5);
    bench.verdict("TIM2_RM 101: C2N reaches PB12 - forced active high, inactive low", code5);
    const bool code6 = tim2_c2n<T2C2n6>(6);
    bench.verdict("TIM2_RM 110: the same on the same pad", code6);
    bench.verdict("and the remap field back at 000, the debug port the probe's",
                  T2::remap() == 0u && Afio::debug_port_enabled());
    all_off();
}

void banner() {
    print(serial, crlf, "test_x035_tim on ", device::part_name, " - the advanced-control timers", crlf, crlf);
    print(serial, "  supply at boot: ", supply_ok ? "above 3.0 V" : "UNDER 3.0 V, every letter refused",
          " (the voltage detector at PLS 10); PB0 is a link wire: the far board dark", crlf, crlf);
    bench.menu();
    print(serial, crlf);
}

}  // namespace

BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

BRIO_CH32_VECTOR(tim1_up_handler) {
    if ((T1::isr() & T1::update_flag) != 0u) {
        t1_updates = t1_updates + 1u;
    }
}
BRIO_CH32_VECTOR(tim2_up_handler) {
    if ((T2::isr() & T2::update_flag) != 0u) {
        t2_updates = t2_updates + 1u;
    }
}

BRIO_CH32_VECTOR(usart2_handler) { (void)Serial::isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    brio::Pwr::pvd(brio::PvdLevel::v3_0);
    (void)brio::delay_us(clock, 200);
    supply_ok = !brio::Pwr::supply_low();

    bench.letter('a', "the block: reset values, the reserved bit, the remap", ta_block);
    bench.letter('b', "the levels: never run, stopped, MOE and the idle level", tb_levels);
    bench.letter('d', "the table's links and lines: ITR both ways, each update vector", td_cross);
    bench.letter('e', "the DMA requests of both timers, figure 9-1", te_dma);
    bench.letter('g', "TIM2's outputs on a pad: C2N on PB12", tg_tim2_pad);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "HSI48" : "FAILED", " tick=",
                    tick_ok ? "STK" : "FAILED", " supply=", supply_ok ? "above 3.0 V" : "LOW", brio::crlf);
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
        } else if (!supply_ok) {
            brio::print(serial, "refused: the supply is under 3.0 V", brio::crlf);
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        brio::print(serial, "  stack: ", brio::stack_untouched(), " B never touched", brio::crlf);
        bench.prompt();
    }
}
