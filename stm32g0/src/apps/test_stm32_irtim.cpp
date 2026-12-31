// test_stm32_irtim - the reference bench suite for the STM32G0's infrared
// interface: stm32g0/irtim.hpp (RM0444 ch. 27, the whole of it).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The suite drives PB9, IR_OUT on AF0, and counts its
// rising edges on EXTI line 9: an input still reads the pad an alternate
// function drives, and 38000 edges a second are one interrupt every 1684
// cycles of the 64 MHz clock. The console is drained before each count, so
// its interrupts are not among them. TIM16 and TIM17 make the envelope and
// the carrier, USART1 the second envelope: none of the three takes a pad.
//
// What is exercised, letter by letter:
//   a  the interface's bits: the clock gate, the envelope multiplexer with
//      its Reserved code, IR_POL on the resting pad, PB9's high-sink bit
//   b  the product: a 38 kHz carrier under a 1 kHz envelope, counted
//   c  a USART's transmit line as the envelope, counted: the gate is shut
//      while the line idles and open for the nine low bits of a zero
//
// build: boards = g0b1re,g071rb,g031k8,g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include "stm32g0/clock.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/irtim.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/tim.hpp"
#include "stm32g0/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPins console_pins{
    .tx = {'A', 2, PinFunction::af1},
    .rx = {'A', 3, PinFunction::af1},
};
using Serial = Uart<2, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

using IrPin = Pin<'B', 9>;
constexpr PinSel ir_out{'B', 9, PinFunction::af0};
constexpr uint8_t ir_line = 9;
using U1 = Usart<1>;

/// The ruler of the waits: the kernel ticker's cycle count. Interrupts are
/// enabled while it is polled.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

bool within(uint32_t v, uint32_t lo, uint32_t hi) { return v >= lo && v <= hi; }

// ---------------------------------------------------------------------------
// The edge counter: EXTI line 9, one interrupt a rising edge
// ---------------------------------------------------------------------------

volatile uint32_t edges = 0;

void counter_up() {
    edges = 0;
    (void)Exti::select(ir_line, 'B');
    (void)Exti::sense(ir_line, ExtiSense::rising);
    (void)Exti::clear(ir_line);
    (void)Exti::interrupt(ir_line, true);
    Nvic::clear_pending(EXTI4_15_IRQn);
    Nvic::enable(EXTI4_15_IRQn);
}

void counter_down() {
    Nvic::disable(EXTI4_15_IRQn);
    (void)Exti::release(ir_line);
}

// ---------------------------------------------------------------------------
// The two timers: TIM17's channel 1 is always the carrier, TIM16's the
// envelope (figure 278). Neither needs a pad.
// ---------------------------------------------------------------------------

constexpr uint32_t carrier_hz = 38000;
constexpr uint16_t carrier_top = static_cast<uint16_t>(SysClock::pclk_hz / carrier_hz - 1u);
constexpr uint16_t envelope_top = static_cast<uint16_t>(SysClock::pclk_hz / 64u / 1000u - 1u);

template <uint8_t n>
void pwm(uint16_t prescaler, uint16_t top) {
    Tim<n>::init();
    (void)Tim<n>::configure({.prescaler = prescaler, .period = top});
    (void)Tim<n>::output_channel(0, {.mode = TimOutputMode::pwm1,
                                     .compare = static_cast<uint32_t>(top / 2u)});
    (void)Tim<n>::channel_enable(0, true);
    (void)Tim<n>::main_output(true);
    Tim<n>::update();
}

void all_down() {
    Tim<17>::enable(false);
    Tim<16>::enable(false);
    Tim<17>::release();
    Tim<16>::release();
    Irtim::release();
    IrtimPad<ir_out>::release();
}

/// Whether a push-pull output can own the pad: it follows its own pull, or
/// an external pull-up holds it (a wired I2C bus hangs one there) and it
/// sinks when driven low.
bool pad_is_drivable() {
    IrPin::input(PinPull::up);
    spin_us<Ruler>(300);
    const bool high = IrPin::read();
    IrPin::input(PinPull::down);
    spin_us<Ruler>(300);
    const bool held_up = IrPin::read();
    IrPin::output(false);
    spin_us<Ruler>(300);
    const bool sinks = !IrPin::read();
    IrPin::input(PinPull::none);
    return high && (!held_up || sinks);
}

// ---------------------------------------------------------------------------
// a: the interface's bits
// ---------------------------------------------------------------------------

void ta_bits() {
    bench.verdict("PB9 is free for IR_OUT: it follows its own pull, or sinks against an external one",
                  pad_is_drivable());
    Irtim::init();
    bench.verdict("the clock gate of SYSCFG, where the interface's bits live, is open",
                  Irtim::bus_clock());

    const bool first = Irtim::envelope(IrtimEnvelope::tim16);
    const bool usart = Irtim::envelope(IrtimEnvelope::usart1);
    const bool second = Irtim::envelope(IrtimEnvelope::second_usart);
    const bool refused = !Irtim::envelope(static_cast<IrtimEnvelope>(3));
    print(serial, "  IR_MOD = 10 selects USART", Irtim::second_usart_index, " on this part", crlf);
    bench.verdict("the envelope multiplexer takes its three codes and refuses the Reserved one",
                  first && usart && second && refused);
    bench.verdict("code 10 is USART4 where the part has one and USART2 where it has not",
                  Irtim::second_usart_index == (usart_present(4) ? 4u : 2u));

    // With both timers configured and stopped the pad carries the product of
    // two resting levels, and IR_POL inverts it.
    pwm<17>(0, carrier_top);
    pwm<16>(63, envelope_top);
    (void)Irtim::envelope(IrtimEnvelope::tim16);
    Irtim::polarity(false);
    IrtimPad<ir_out>::claim();
    spin_us<Ruler>(500);
    const bool normal = IrPin::read();
    Irtim::polarity(true);
    spin_us<Ruler>(500);
    const bool inverted = IrPin::read();
    Irtim::polarity(false);
    print(serial, "  the resting pad is ", normal ? "high" : "low", ", and ",
          inverted ? "high" : "low", " with IR_POL", crlf);
    bench.verdict("IR_POL inverts the output", normal != inverted);

    Irtim::pb9_high_sink(true);
    const bool on = Irtim::pb9_high_sink();
    Irtim::pb9_high_sink(false);
    bench.verdict("PB9's high-sink bit sticks and clears", on && !Irtim::pb9_high_sink());
    all_down();
}

// ---------------------------------------------------------------------------
// b: the product
// ---------------------------------------------------------------------------

void tb_product() {
    Irtim::init();
    pwm<17>(0, carrier_top);
    pwm<16>(63, envelope_top);
    (void)Irtim::envelope(IrtimEnvelope::tim16);
    Irtim::polarity(false);
    IrtimPad<ir_out>::claim();
    Tim<17>::enable(true);
    Tim<16>::enable(true);

    bench.verdict("the console drains before the count", console_drain<Ruler, Serial>());
    counter_up();
    const uint32_t before = edges;
    spin_us<Ruler>(100'000);
    const uint32_t counted = edges - before;
    counter_down();
    // The carrier's period is 1684 cycles (26.31 us), high for 841; the
    // envelope's 1000 us, high for 499; one clock for both and for the
    // window. An envelope high holds 499 / 26.31 = 18.96 carrier periods:
    // 18 or 19 carrier rises inside it, plus one rise at the envelope's own
    // edge when the carrier is high there - 19 or 20 a period by the
    // carrier's phase at the envelope's rise. So 100 periods give 1900 to
    // 2000; the window's two ends add or drop one rise where the phase has
    // moved, and its end, read an interrupt late, one more: 1899 to 2002.
    print(serial, "  ", counted, " rising edges in 100 ms", crlf);
    bench.verdict("the pad carries the product of carrier and envelope: 1899 to 2002 rises",
                  within(counted, 1899u, 2002u));
    all_down();
}

// ---------------------------------------------------------------------------
// c: a USART as the envelope
// ---------------------------------------------------------------------------

void tc_usart() {
    constexpr uint32_t baud = 1200;
    constexpr uint8_t frames = 20;
    constexpr uint32_t frame_us = 10u * 1'000'000u / baud;
    Irtim::init();
    pwm<17>(0, carrier_top);
    U1::bus_clock(true);
    U1::reset();
    bench.verdict("USART1 takes 8N1 at 1200 baud",
                  U1::configure({}, usart_brr(SysClock::pclk_hz, baud).value()));
    U1::enable(true);
    (void)Irtim::envelope(IrtimEnvelope::usart1);
    Irtim::polarity(false);
    IrtimPad<ir_out>::claim();
    Tim<17>::enable(true);

    bench.verdict("the console drains before the count", console_drain<Ruler, Serial>());
    // The idle frame that follows UE and TE is the line at rest too.
    spin_us<Ruler>(2u * frame_us);
    counter_up();
    spin_us<Ruler>(20'000);
    const uint32_t idle = edges;
    const auto flag = [](uint32_t mask) { return [mask] { return (U1::status() & mask) != 0u; }; };
    bool sent = true;
    for (uint8_t i = 0; i < frames; ++i) {
        sent = wait_until<Ruler>(flag(UsartFlag::txe), 4u * frame_us) && sent;
        U1::write_word(0x00);
    }
    // Every frame the FIFO and the shift register still hold, and one more.
    sent = wait_until<Ruler>(flag(UsartFlag::tc), (frames + 1u) * frame_us) && sent;
    const uint32_t gated = edges - idle;
    counter_down();
    // An idle line is high and shuts the gate: no rise at all. A zero holds
    // the line low for nine bits, 9 x 53333 cycles (BRR 53333) = 7500 us =
    // 285.03 carrier periods: 285 or 286 rises inside, plus one at the
    // gate's opening when the carrier is high there - 285 to 287 a frame,
    // 5700 to 5740 for the twenty.
    print(serial, "  ", idle, " rises in 20 ms of an idle line, ", gated,
          " under twenty zeros at 1200 baud", crlf);
    bench.verdict("the twenty frames go out", sent);
    bench.verdict("the gate is shut while the line idles", idle == 0u);
    bench.verdict("and open for the nine low bits of each zero: 5700 to 5740 rises",
                  within(gated, 5700u, 5740u));
    U1::enable(false);
    U1::reset();
    U1::bus_clock(false);
    all_down();
}

void banner() {
    print(serial, crlf, "test_stm32_irtim - the infrared interface (no wires)", crlf);
    bench.menu();
    print(serial, "  z  run them all", crlf);
}

}   // namespace

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Serial::isr(); }
extern "C" void EXTI4_15_IRQHandler() {
    const brio::ExtiPending p = brio::Exti::isr(brio::Exti::vector_lines(EXTI4_15_IRQn));
    if ((p.rising & (1ul << ir_line)) != 0u) {
        edges = edges + 1u;
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the interface's bits, and IR_POL on the resting pad", ta_bits);
    bench.letter('b', "a 38 kHz carrier under a 1 kHz envelope, counted", tb_product);
    bench.letter('c', "a USART's transmit line as the envelope, counted", tc_usart);

    if (serial_ok) {
        print(serial, crlf, "boot: clk=", clock_ok ? "PLL 64 MHz" : "FAILED",
              " tick=", tick_ok ? "SysTick" : "FAILED", crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
            continue;
        }
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));
        }
        bench.prompt();
    }
}
