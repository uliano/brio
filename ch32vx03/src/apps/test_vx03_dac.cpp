// test_vx03_dac - the reference bench suite for the CH32V303's
// digital-to-analog converter: ch32vx03/dac.hpp over RM ch. 17, read
// back by the converter of ch32vx03/adc.hpp on the pads the two blocks
// share, and fed by the second DMA controller of ch32vx03/dma.hpp.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. DAC1's output is PA4 and DAC2's is PA5, and those two
// pads are also the converter's inputs 4 and 5 on every package: the ADC
// reads each channel through the bond pad they share. Every trigger this
// suite uses comes from inside the chip - the software trigger, a timer's
// TRGO - or from a pad the CPU toggles itself (PB9, EXTI line 9).
//
// THE CLOCK. The converter that judges the DAC is rated at 14 MHz and
// ADCCLK is PCLK2 divided by at most eight, so this suite runs the PLL on
// the HSI at 96 MHz exactly as test_vx03_adc does: ADCCLK 12 MHz.
//
// THE JUDGE IS RATIOMETRIC. The DAC's output is VDDA x DOR / 4096 (17.2.3)
// and the ADC's count is 4096 x VIN / VDDA, both against the same VREF+,
// so a code and the count it reads back are compared directly: the supply
// cancels, and the millivolts printed beside them - from the VDDA that
// VREFINT implies - are for the reader.
//
// THE PADS. PA4 and PA5 (the two outputs, in analog mode throughout) and
// PB9 (letter c's EXTI line 9). NEVER TOUCHED: PA9/PA10 (the console),
// PA13/PA14 (the debug port), PA11/PA12 (the USB pads), PC14/PC15 and
// PD0/PD1 (the crystals) - and PB2, left undriven, as in every suite of
// this target.
//
// What is exercised, letter by letter:
//   a  THE HOLDING REGISTERS: the gate, a configuration read back, the
//      configurations the chapter forbids refused, and the three
//      placements and three dual ones written, read back and reaching DOR
//      with no trigger selected
//   b  THE PADS, READ BY THE CONVERTER: seven codes on each channel,
//      buffered and not, against table 4-45's offset, gain and rails, the
//      unbuffered pad read as the median of seven with their spread
//   c  THE TRIGGERS: the software one (each channel's, and both at once
//      from one store), the TRGO of every timer table 17-1
//      names that this build drives, and EXTI line 9 through each of its
//      two enables - each time the datum held until the trigger comes
//   d  THE NOISE GENERATOR, on both channels: the preload on the first
//      trigger and the whole sequence against figure 17-5's register,
//      masked at three widths
//   e  THE TRIANGLE, on both channels: the counter walking up and down
//      one step a trigger, between the holding register and the
//      amplitude MAMP selects
//   f  THE STREAM: DmaLoopEngine on DMA2's channel 3 playing a table into
//      DAC1 at the pace of the pacer's TRGO (TIM6, or TIM2 on a part
//      without it), the laps counted by the channel's handler and every
//      level found on the pad by the converter - then the same into DAC2
//      on its own request, DMA2's channel 4
//   g  THE DUAL STREAM: one engine on DAC1's request feeding both channels
//      through the dual holding register, one word a pacer update
//   h  BOTH CHANNELS AT ONCE: each pad following its own channel's
//      configuration - RM V2.3's 17.4.1 closed with a note that both would
//      follow channel 1's, and RM V2.5 deleted it
//   s  THE SAME OWNER OVER THE REQUEST ITS RELEASE LEFT STANDING
//      (docs/design/dma.md's release contract): DAC1's triggers' requests
//      left unanswered with the channel stopped, released, initialized again:
//      nothing moved before the pace, the stream's two laps exact
//
// build: boards = v303cb,v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include "ch32vx03/adc.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/dac.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/exti.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/tim.hpp"
#include "ch32vx03/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using P = Ch32vx03Platform<>;
using Serial = Uart<1, P>;
constexpr Serial serial;

/// The one tree of this suite: the PLL on the HSI, ADCCLK 12 MHz.
using SysClock = Clock<ClockSource::pll, 96'000'000>;
constexpr SysClock clock;
static_assert(SysClock::adc_in_spec);

TestBench<Serial> bench;

using Out1 = DacOut<1>;           ///< PA4, the converter's input 4
using Out2 = DacOut<2>;           ///< PA5, the converter's input 5
using ExtiPin = Pin<'B', 9>;      ///< the pad that raises EXTI line 9
constexpr uint8_t exti_line = dac_exti_line;
static_assert(Out1::adc_channel == 4u && Out2::adc_channel == 5u);

/// The engines of letters f and g, on DAC1's request - named through the
/// request and not by its number (table 11-3: DMA2's channel 3).
using Row1 = DmaRequestOf<DmaRequest::dac1>;
using Player = DmaLoopEngine<Row1::controller, Row1::channel, uint16_t>;
using DualPlayer = DmaLoopEngine<Row1::controller, Row1::channel, uint32_t>;
static_assert(Row1::controller == 2u && Row1::channel == 3u);
/// Letter f's second leg: DAC2's OWN request (table 11-3: DMA2's
/// channel 4), named the same way.
using Row2 = DmaRequestOf<DmaRequest::dac2>;
using Player2 = DmaLoopEngine<Row2::controller, Row2::channel, uint16_t>;
static_assert(Row2::controller == 2u && Row2::channel == 4u);

/// The timer that paces letters f, g and h: TIM6, code 0 of table 17-1 -
/// the basic timer whose one job is this TRGO - where the part has it (the
/// CH32V303RC and VC), and TIM2, the general-purpose timer table 17-1
/// names on every part, where it has not (the CH32V303CB and RB).
constexpr uint8_t pacer_n = tim_present(6) ? 6u : 2u;
using Pacer = Tim<pacer_n>;
constexpr DacTrigger pacer_trigger = pacer_n == 6u ? DacTrigger::tim6_trgo : DacTrigger::tim2_trgo;
static_assert(dac_trigger_timer(pacer_trigger) == Pacer::instance && dac_trigger_valid(pacer_trigger));

constexpr uint32_t ticks_per_us = SysClock::hz / 1'000'000u;

/// The suite's ruler: the ticker's cycle count, the kernel tick and STK's
/// position composed (util/test_wait.hpp). Right while the tick handler
/// runs at least once a period: no span below is measured with interrupts
/// masked for longer than a tick, or with the tick paused.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

// ---------------------------------------------------------------------------
// The judge, and the state the handlers share
// ---------------------------------------------------------------------------

/// What DMA2's channel 3 serves in the letter that is running.
enum class Role : uint8_t { none, player, dual, player2 };
volatile Role role = Role::none;
volatile uint16_t exti_calls = 0;

/// The board's supply, measured from VREFINT whenever the converter comes
/// up - for the millivolts printed, not for the verdicts.
uint16_t vdda_mv = 3300;

void converter_up() {
    (void)Adc<1>::init(clock, AdcConfig{.internal_sources = true});
    Adc<1>::sample_time_all(adc_sample_longest);
    Adc<1>::select(AdcInput::vrefint);
    vdda_mv = Adc<1>::vdda_mv(Adc<1>::read_settled(4));
}

/// One settled conversion of a DAC channel's pad, in counts.
uint16_t pad_counts(uint8_t ch) {
    Adc<1>::select_channel(dac_adc_channel(ch));
    (void)Adc<1>::read();
    return Adc<1>::read_settled(4);
}

/// The MEDIAN of seven conversions of a DAC channel's pad, the first after the
/// channel switch thrown away, and the spread of the seven (most less least) -
/// letter b's reading of an UNBUFFERED pad, whose node is the resistor string
/// itself: an impulse coupled into it moves one conversion, which a mean of four
/// carries a quarter of and a median drops.
uint16_t pad_median(uint8_t ch, uint16_t& spread) {
    Adc<1>::select_channel(dac_adc_channel(ch));
    (void)Adc<1>::read();
    uint16_t v[7];
    for (uint16_t& x : v) {
        x = Adc<1>::read();
    }
    for (uint8_t i = 1; i < 7u; ++i) {   // insertion sort, seven items
        const uint16_t x = v[i];
        uint8_t j = i;
        while (j > 0u && v[j - 1u] > x) {
            v[j] = v[j - 1u];
            --j;
        }
        v[j] = x;
    }
    spread = static_cast<uint16_t>(v[6] - v[0]);
    return v[3];
}

/// The quicker read of letters f and g: one conversion, no settling.
uint16_t pad_once(uint8_t ch) {
    Adc<1>::select_channel(dac_adc_channel(ch));
    return Adc<1>::read();
}

uint16_t distance(uint16_t a, uint16_t b) {
    return a > b ? static_cast<uint16_t>(a - b) : static_cast<uint16_t>(b - a);
}

/// Everything this suite can have running, back to a known state.
void all_off() {
    Pfic::disable(dma_channel_irq(Row1::controller, Row1::channel));
    Pfic::clear_pending(dma_channel_irq(Row1::controller, Row1::channel));
    Pfic::disable(dma_channel_irq(Row2::controller, Row2::channel));
    Pfic::clear_pending(dma_channel_irq(Row2::controller, Row2::channel));
    Player2::stop();
    Pfic::disable(Irq::exti9_5);
    Pfic::clear_pending(Irq::exti9_5);
    Player::stop();
    DualPlayer::stop();
    Dma<2>::open();
    Dma<2>::stop_all();
    role = Role::none;
    Dac::release();
    Pacer::release();
    (void)Exti::interrupt(exti_line, false);
    (void)Exti::event(exti_line, false);
    (void)Exti::sense(exti_line, ExtiSense::none);
    (void)Exti::clear(exti_line);
    ExtiPin::release();
    Adc<1>::release();
    exti_calls = 0;
}

/// The block up with both pads in analog mode - 17.2.2.1 asks for that
/// BEFORE a channel is enabled.
void dac_up() {
    Dac::init();
    Out1::claim();
    Out2::claim();
}

// ===========================================================================
// a - the holding registers
// ===========================================================================
void ta_registers() {
    all_off();
    Dac::init();
    const bool gate = Dac::bus_clock();
    Out1::claim();
    Out2::claim();

    // One configuration of every field, read back, and the other channel's
    // sixteen bits left alone.
    const DacChannelConfig asked{.buffered = false,
                                 .triggered = true,
                                 .trigger = DacTrigger::tim4_trgo,
                                 .wave = DacWave::triangle,
                                 .amplitude = 7,
                                 .dma = true};
    const bool taken = Dac::configure(1, asked);
    const DacChannelConfig back = Dac::configuration(1);
    const bool read_back = back.buffered == asked.buffered && back.triggered &&
                           back.trigger == asked.trigger && back.wave == asked.wave &&
                           back.amplitude == asked.amplitude && back.dma;
    const bool other_alone = (Dac::regs().CTLR >> 16) == 0u;
    print(serial, "  DAC_CTLR with channel 1 configured: ", hex(Dac::regs().CTLR), crlf);
    bench.verdict("the block's gate opens with init()", gate);
    bench.verdict("a configuration of every field is written and read back, the buffer's "
                  "inverted bit and all, and channel 2's half of the register is untouched",
                  taken && read_back && other_alone);

    // What the chapter forbids is refused and nothing is written.
    const uint32_t before = Dac::regs().CTLR;
    const bool no_wave_untriggered = !Dac::configure(1, DacChannelConfig{.wave = DacWave::noise});
    const bool no_dma_on_software = !Dac::configure(
        1, DacChannelConfig{.triggered = true, .trigger = DacTrigger::software, .dma = true});
    const bool no_wide_amplitude = !Dac::configure(1, DacChannelConfig{.amplitude = 16});
    const bool untouched = Dac::regs().CTLR == before;
    bench.verdict("a generator with no trigger, a DMA on the software trigger and a five-bit "
                  "amplitude are refused, and the register is untouched",
                  no_wave_untriggered && no_dma_on_software && no_wide_amplitude && untouched);

    // The placements, with no trigger selected: each datum reaches DOR
    // one PB1 cycle after it is held (17.2.2.5), which is before the core
    // can read it back.
    (void)Dac::configure(1, DacChannelConfig{});
    (void)Dac::configure(2, DacChannelConfig{});
    (void)Dac::enable(1, true);
    (void)Dac::enable(2, true);
    spin_us<Ruler>(20);
    uint8_t right = 0;

    (void)Dac::write(1, 0x123);
    (void)Dac::write(2, 0x456);
    if (Dac::code(1) == 0x123u && Dac::code(2) == 0x456u && Dac::output(1) == 0x123u &&
        Dac::output(2) == 0x456u) {
        ++right;
    }
    (void)Dac::write_left(1, 0xABCD);
    (void)Dac::write_left(2, 0x789F);
    const uint16_t left1 = Dac::code(1);
    const uint16_t left2 = Dac::code(2);
    if (left1 == 0xABCu && left2 == 0x789u && Dac::output(1) == 0xABCu &&
        Dac::output(2) == 0x789u) {
        ++right;
    }
    (void)Dac::write8(1, 0x5A);
    (void)Dac::write8(2, 0xC3);
    const uint16_t byte1 = Dac::code(1);
    const uint16_t byte2 = Dac::code(2);
    if (byte1 == 0x5A0u && byte2 == 0xC30u && Dac::output(1) == 0x5A0u &&
        Dac::output(2) == 0xC30u) {
        ++right;
    }
    Dac::write_dual(0x111, 0x222);
    if (Dac::code(1) == 0x111u && Dac::code(2) == 0x222u && Dac::output(1) == 0x111u &&
        Dac::output(2) == 0x222u) {
        ++right;
    }
    Dac::write_dual_left(0x3330, 0x4440);
    const uint16_t dual_left1 = Dac::code(1);
    const uint16_t dual_left2 = Dac::code(2);
    if (dual_left1 == 0x333u && dual_left2 == 0x444u && Dac::output(1) == 0x333u &&
        Dac::output(2) == 0x444u) {
        ++right;
    }
    Dac::write_dual8(0x55, 0x66);
    const uint16_t dual_byte1 = Dac::code(1);
    const uint16_t dual_byte2 = Dac::code(2);
    if (dual_byte1 == 0x550u && dual_byte2 == 0x660u && Dac::output(1) == 0x550u &&
        Dac::output(2) == 0x660u) {
        ++right;
    }
    print(serial, "  left-aligned 0xABCD/0x789F read back as ", hex(left1), "/", hex(left2),
          "; 8-bit 0x5A/0xC3 as ", hex(byte1), "/", hex(byte2), crlf);
    print(serial, "  dual left 0x3330/0x4440 as ", hex(dual_left1), "/", hex(dual_left2),
          "; dual 8-bit 0x55/0x66 as ", hex(dual_byte1), "/", hex(dual_byte2), crlf);
    bench.verdict("all six placements land in the one twelve-bit holding register of each "
                  "channel - the left-aligned ones from bits 15:4 and 31:20, the 8-bit ones "
                  "in 11:4 - and reach DOR with no trigger selected",
                  right == 6u);
    all_off();
}

// ===========================================================================
// b - the pads, read by the converter
// ===========================================================================
void tb_pads() {
    all_off();
    converter_up();
    dac_up();
    constexpr uint8_t count = 7;
    constexpr uint16_t codes[count] = {0, 512, 1024, 2048, 3072, 3584, 4095};

    // [0] buffered, [1] not: the worst mid-scale distance on either pad,
    // and the two rails.
    uint16_t worst[2] = {};
    uint16_t bottom[2] = {};
    uint16_t top[2] = {};
    for (uint8_t b = 0; b < 2u; ++b) {
        const bool buffered = b == 0u;
        (void)Dac::configure(1, DacChannelConfig{.buffered = buffered});
        (void)Dac::configure(2, DacChannelConfig{.buffered = buffered});
        (void)Dac::enable(1, true);
        (void)Dac::enable(2, true);
        spin_us<Ruler>(20);   // tWAKEUP, 10 us at most (table 4-45)
        print(serial, buffered ? "  buffered:" : "  unbuffered:", crlf);
        for (uint8_t i = 0; i < count; ++i) {
            (void)Dac::write(1, codes[i]);
            (void)Dac::write(2, codes[i]);
            spin_us<Ruler>(50);   // tSETTLING, 4 us at most
            uint16_t s1 = 0;
            uint16_t s2 = 0;
            const uint16_t c1 = buffered ? pad_counts(1) : pad_median(1, s1);
            const uint16_t c2 = buffered ? pad_counts(2) : pad_median(2, s2);
            print(serial, "    code ", codes[i], ": PA4 ", c1, " counts = ",
                  Adc<1>::millivolts(c1, vdda_mv), " mV, PA5 ", c2, " counts = ",
                  Adc<1>::millivolts(c2, vdda_mv), " mV; distance ", distance(c1, codes[i]), " and ",
                  distance(c2, codes[i]));
            if (!buffered) {
                print(serial, ", spread of the seven ", s1, " and ", s2);
            }
            print(serial, crlf);
            if (i == 0u) {
                bottom[b] = c1 > c2 ? c1 : c2;
            } else if (i == count - 1u) {
                top[b] = c1 < c2 ? c1 : c2;
            } else {
                const uint16_t d = distance(c1, codes[i]) > distance(c2, codes[i])
                                       ? distance(c1, codes[i])
                                       : distance(c2, codes[i]);
                if (d > worst[b]) {
                    worst[b] = d;
                }
            }
        }
    }
    print(serial, "  the worst mid-scale distance, code to count: ", worst[0], " buffered, ",
          worst[1], " not; the supply ", vdda_mv, " mV by VREFINT", crlf);
    bench.verdict("buffered, every mid-scale code reads back within 48 counts of itself on "
                  "both pads (table 4-45: offset 12 mV, gain 0.4 %, INL 4 LSB)",
                  worst[0] <= 48u);
    bench.verdict("buffered, code 0 reads within 40 counts of ground and code 4095 within 60 "
                  "of full scale (table 4-45: 0 to 8 mV, and 3.29 V of 3.3)",
                  bottom[0] <= 40u && top[0] >= 4035u);
    // THE UNBUFFERED BOUND. The pad is the string's own node, its output
    // resistance not stated by table 4-45 (a load of 15 kOhm at least), and the
    // converter's sampling is its only load: C_ADC, 8 pF, charged through that
    // resistance and R_ADC (1 kOhm at most, table 4-41) for the longest sampling
    // time, 239.5 cycles of a 12 MHz ADCCLK, 20 us. For any source up to table
    // 4-41's R_AIN ceiling of 50 kOhm, tau = 51 kOhm x 8 pF = 0.41 us, 49 tau in 20
    // us, a residue of e^-49 of the step - nothing of a count. So settling adds
    // nothing countable and the bound is the same DAC and converter errors as the
    // buffered verdict's, 48 counts. An impulse
    // coupled into the high-impedance node moves single conversions: the median
    // of seven is judged and the spread printed beside it.
    bench.verdict("unbuffered, every mid-scale code's median of seven reads back within 48 counts of itself - "
                  "the converter's own sampling is the only load, settled to under a count (the arithmetic "
                  "above the verdict)",
                  worst[1] <= 48u);
    bench.verdict("unbuffered, both rails are reached closer still (table 4-45: 0 to 3 mV, "
                  "and 3.295 V of 3.3)",
                  bottom[1] <= 24u && top[1] >= 4050u);
    all_off();
}

// ===========================================================================
// c - the triggers
// ===========================================================================
/// A timer's TRGO as channel 1's trigger: the datum written after a first
/// trigger is HELD until the next update, then taken. A template on the
/// timer, so a timer this build's timer driver does not reach is a
/// discarded branch and a line that says so.
template <uint8_t n, DacTrigger t>
void timer_trigger(uint8_t& passed, uint8_t& tried) {
    static_assert(dac_trigger_timer(t) == n);
    if constexpr (tim_present(n) && dac_trigger_valid(t)) {
        using T = Tim<n>;
        ++tried;
        T::init();
        (void)T::configure(TimConfig{
            .prescaler = static_cast<uint16_t>(T::clock_hz(clock) / 1'000'000u - 1u),
            .period = 999});   // an update a millisecond
        const bool master = T::master(TimMasterMode::update);
        (void)Dac::configure(1, DacChannelConfig{.triggered = true, .trigger = t});
        (void)Dac::enable(1, true);
        (void)Dac::write(1, 0x100);
        T::enable(true);
        spin_us<Ruler>(2500);   // two updates: 0x100 is in DOR
        const uint16_t base = Dac::output(1);
        (void)Dac::write(1, 0xE00);
        const uint16_t held = Dac::output(1);
        // 3 ms: three updates of the millisecond timer.
        const auto came = cycles_until<Ruler>([] { return Dac::output(1) == 0xE00u; }, 3000u);
        const bool moved = came.has_value();
        const uint32_t took = came.value_or(us_cycles<Ruler>(3000u)) / ticks_per_us;
        T::enable(false);
        T::release();
        print(serial, "  TIM", n, "'s TRGO (code ", static_cast<uint8_t>(t), "): DOR ", hex(base),
              ", still ", hex(held), " after the write, taken ", took, " us later", crlf);
        if (master && base == 0x100u && held == 0x100u && moved && took <= 1100UL) {
            ++passed;
        }
    } else {
        print(serial, "  TIM", n, " (code ", static_cast<uint8_t>(t),
              "): this build's timer driver does not reach it, so its trigger is not "
              "driven here",
              crlf);
    }
}

/// One rising edge on the EXTI pad with a fresh datum waiting: was it
/// taken?
bool edge_takes(uint16_t value) {
    (void)Dac::write(1, value);
    const bool held = Dac::output(1) != value;
    ExtiPin::set();
    spin_us<Ruler>(50);
    ExtiPin::clear();
    spin_us<Ruler>(50);
    return held && Dac::output(1) == value;
}

void tc_triggers() {
    all_off();
    dac_up();

    // THE SOFTWARE TRIGGER: TEN set and TSEL 111, the datum waiting in the
    // holding register until SWTRIG.
    (void)Dac::configure(1, DacChannelConfig{.triggered = true, .trigger = DacTrigger::software});
    (void)Dac::enable(1, true);
    (void)Dac::write(1, 0x0F0);
    (void)Dac::software_trigger(1);
    spin_us<Ruler>(5);
    const uint16_t base = Dac::output(1);
    (void)Dac::write(1, 0x0E1);
    spin_us<Ruler>(5);
    const uint16_t held = Dac::output(1);
    (void)Dac::software_trigger(1);
    const uint16_t taken = Dac::output(1);
    print(serial, "  software: DOR ", hex(base), ", still ", hex(held),
          " five microseconds after the write, ", hex(taken), " right after SWTRIG1", crlf);
    bench.verdict("with the software trigger selected a datum waits in the holding register "
                  "until SWTRIG, and reaches DOR one PB1 cycle after it - before the core can "
                  "look",
                  base == 0x0F0u && held == 0x0F0u && taken == 0x0E1u);

    // CHANNEL 2's OWN, and THE SIMULTANEOUS ONE: SWTRIG2 alone moves
    // DOR2 and leaves DOR1; both bits in one store move both.
    (void)Dac::configure(2, DacChannelConfig{.triggered = true, .trigger = DacTrigger::software});
    (void)Dac::enable(2, true);
    (void)Dac::write(2, 0x0A5);
    (void)Dac::software_trigger(2);
    const uint16_t two_base = Dac::output(2);
    (void)Dac::write(1, 0x1B6);
    (void)Dac::write(2, 0x2C7);
    spin_us<Ruler>(5);
    const uint16_t two_held = Dac::output(2);
    (void)Dac::software_trigger(2);
    const uint16_t two_taken = Dac::output(2);
    const uint16_t one_left = Dac::output(1);
    (void)Dac::write(2, 0x3D8);
    Dac::software_trigger_both();
    const uint16_t both1 = Dac::output(1);
    const uint16_t both2 = Dac::output(2);
    print(serial, "  channel 2: DOR2 ", hex(two_base), ", still ", hex(two_held),
          " after the write, ", hex(two_taken), " right after SWTRIG2 with DOR1 left at ",
          hex(one_left), "; both bits in one store: DOR1 ", hex(both1), ", DOR2 ", hex(both2),
          crlf);
    bench.verdict("channel 2's software trigger is SWTRIG2: its datum waits until it and "
                  "DOR1 is left alone",
                  two_base == 0x0A5u && two_held == 0x0A5u && two_taken == 0x2C7u &&
                      one_left == 0x0E1u);
    bench.verdict("and both bits in one store trigger both channels at once",
                  both1 == 0x1B6u && both2 == 0x3D8u);

    // EVERY TIMER table 17-1 names that this build drives.
    uint8_t passed = 0;
    uint8_t tried = 0;
    timer_trigger<2, DacTrigger::tim2_trgo>(passed, tried);
    timer_trigger<4, DacTrigger::tim4_trgo>(passed, tried);
    timer_trigger<5, DacTrigger::tim5_trgo>(passed, tried);
    timer_trigger<6, DacTrigger::tim6_trgo>(passed, tried);
    timer_trigger<7, DacTrigger::tim7_trgo>(passed, tried);
    timer_trigger<8, DacTrigger::tim8_trgo>(passed, tried);
    bench.verdict("every timer TRGO driven here moves the datum on the timer's update and not "
                  "before - the held value read back after the write, the new one within a "
                  "period",
                  tried >= 2u && passed == tried);

    // EXTI LINE 9, the one hardware trigger that is not a timer, raised by
    // a pad of our own - through each of the line's two enables in turn.
    (void)Dac::configure(1, DacChannelConfig{.triggered = true, .trigger = DacTrigger::exti9});
    (void)Dac::enable(1, true);
    ExtiPin::output(false);
    const bool selected = Exti::select(exti_line, 'B');
    (void)Exti::sense(exti_line, ExtiSense::rising);
    const bool sensed_only = edge_takes(0x210);
    (void)Exti::event(exti_line, true);
    const bool by_event = edge_takes(0x321);
    (void)Exti::event(exti_line, false);
    Pfic::enable(Irq::exti9_5);
    (void)Exti::interrupt(exti_line, true);
    exti_calls = 0;
    const bool by_interrupt = edge_takes(0x432);
    (void)Exti::interrupt(exti_line, false);
    print(serial, "  EXTI line 9 from PB9: an edge on the line only sensed ",
          sensed_only ? "WAS" : "was not", " taken; with the EVENT enable it ",
          by_event ? "was" : "was not", "; with the INTERRUPT enable it ",
          by_interrupt ? "was" : "was not", " (", exti_calls, " line interrupts taken)", crlf);
    bench.verdict("the line is selected onto PB9's port", selected);
    bench.verdict("an edge on a line that is only SENSED moves nothing", !sensed_only);
    // Whether the line's INTERRUPT enable also reaches the converter is
    // stated in neither chapter 9 nor 17 and the dies measured answer
    // differently (not on the CH32V303VCT6, yes on the CH32V303CBT6, as
    // test_vx03_adc's letter g finds of the ADC's line). Nothing in brio
    // depends on it: the driver selects the trigger and the program arms
    // the line's EVENT. Printed, not judged.
    print(serial, "  FINDING: the line's INTERRUPT enable ", by_interrupt ? "ALSO moves" : "does NOT move",
          " the datum", crlf);
    bench.verdict("and the line reaches the converter through its EVENT enable - the path the "
                  "ADC's EXTI trigger takes too - while the line's own handler runs under its "
                  "interrupt enable; whether that enable moves the datum as well is the finding "
                  "above, not a verdict: the dies measured differ",
                  by_event && exti_calls != 0u);
    all_off();
}

// ===========================================================================
// d - the noise generator
// ===========================================================================
/// Figure 17-5 as arithmetic: the register shifts RIGHT, bit 11 takes the
/// XOR of bits 6, 4, 1 and 0 with the NOR of all twelve - the anti-lock
/// that injects a one into a register at zero.
constexpr uint16_t lfsr_step(uint16_t v) {
    const uint16_t b = static_cast<uint16_t>(v & 0x0FFFu);
    const uint16_t lock = b == 0u ? uint16_t{1} : uint16_t{0};
    const uint16_t fb =
        static_cast<uint16_t>(((b >> 6) ^ (b >> 4) ^ (b >> 1) ^ b ^ lock) & 1u);
    return static_cast<uint16_t>((b >> 1) | (fb << 11));
}
static_assert(lfsr_step(0) == 0x800u);        // the anti-lock
static_assert(lfsr_step(0x0AAA) == 0x0D55u);   // bits 6, 4, 1, 0 of 0xAAA: 0, 0, 1, 0

/// `count` software triggers on a noise channel over `base`, each DOR
/// compared with the model. Returns how many matched; the first value and
/// the first eight are handed back for the report.
uint8_t noise_run(uint8_t ch, uint8_t mamp, uint16_t base, uint8_t count, uint16_t& first,
                  uint16_t (&head)[8]) {
    (void)Dac::configure(ch, DacChannelConfig{.triggered = true,
                                              .trigger = DacTrigger::software,
                                              .wave = DacWave::noise,
                                              .amplitude = mamp});
    (void)Dac::write(ch, base);
    (void)Dac::enable(ch, true);
    spin_us<Ruler>(20);
    const uint16_t mask = dac_wave_amplitude(mamp);
    uint16_t model = dac_lfsr_preload;
    uint8_t matched = 0;
    for (uint8_t i = 0; i < count; ++i) {
        (void)Dac::software_trigger(ch);
        spin_us<Ruler>(2);
        const uint16_t got = Dac::output(ch);
        const uint16_t want = static_cast<uint16_t>((base + (model & mask)) & 0x0FFFu);
        if (i == 0u) {
            first = got;
        }
        if (i < 8u) {
            head[i] = got;
        }
        if (got == want) {
            ++matched;
        }
        model = lfsr_step(model);
    }
    // WAVE back to 00 resets the generator (17.2.5), and the enable
    // drops with the next configure().
    (void)Dac::wave(ch, DacWave::none);
    return matched;
}

void noise_channel(uint8_t ch) {
    all_off();
    dac_up();
    constexpr uint8_t runs = 64;
    uint16_t head[8] = {};
    uint16_t first4 = 0;
    uint16_t first8 = 0;
    uint16_t first12 = 0;
    const uint8_t m4 = noise_run(ch, 3, 0, runs, first4, head);
    const uint8_t m8 = noise_run(ch, 7, 0x800, runs, first8, head);
    const uint8_t m12 = noise_run(ch, 11, 0, runs, first12, head);
    print(serial, "  CHANNEL ", ch, crlf);
    print(serial, "  first values: ", hex(first4), " (mask 0x00F), ", hex(first8),
          " (0x800 + mask 0x0FF), ", hex(first12), " (mask 0xFFF); the preload is 0xAAA", crlf);
    print(serial, "  the twelve-bit run begins ", hex(head[0]), " ", hex(head[1]), " ",
          hex(head[2]), " ", hex(head[3]), " ", hex(head[4]), " ", hex(head[5]), " ",
          hex(head[6]), " ", hex(head[7]), crlf);
    print(serial, "  of ", runs, " triggers the model of figure 17-5 predicted ", m4, ", ", m8,
          " and ", m12, crlf);
    bench.verdict("the first trigger adds the LFSR's preload 0xAAA, masked by MAMP, to the "
                  "holding register (17.2.5)",
                  first4 == 0x00Au && first8 == 0x8AAu && first12 == 0xAAAu);
    bench.verdict("and every value after it is figure 17-5's register - a right shift, bit 11 "
                  "fed by bits 6, 4, 1 and 0 - masked at all three widths",
                  m4 == runs && m8 == runs && m12 == runs);
    all_off();
}

/// Both channels' generators: channel 2's bits sit sixteen places above
/// channel 1's in CTLR, and run against the same figure.
void td_noise() {
    noise_channel(1);
    noise_channel(2);
}

// ===========================================================================
// e - the triangle
// ===========================================================================
void triangle_channel(uint8_t ch) {
    all_off();
    dac_up();
    constexpr uint8_t mamp = 2;
    constexpr uint16_t amplitude = dac_wave_amplitude(mamp);   // 7
    constexpr uint16_t base = 0x400;
    constexpr uint8_t count = 40;
    (void)Dac::configure(ch, DacChannelConfig{.triggered = true,
                                              .trigger = DacTrigger::software,
                                              .wave = DacWave::triangle,
                                              .amplitude = mamp});
    (void)Dac::write(ch, base);
    (void)Dac::enable(ch, true);
    spin_us<Ruler>(20);
    uint16_t seen[count] = {};
    for (uint8_t i = 0; i < count; ++i) {
        (void)Dac::software_trigger(ch);
        spin_us<Ruler>(2);
        seen[i] = Dac::output(ch);
    }
    bool in_band = true;
    bool single_steps = true;
    uint8_t tops = 0;
    uint8_t bottoms = 0;
    for (uint8_t i = 0; i < count; ++i) {
        if (seen[i] < base || seen[i] > base + amplitude) {
            in_band = false;
        }
        if (i != 0u && distance(seen[i], seen[i - 1u]) > 1u) {
            single_steps = false;
        }
        if (seen[i] == base + amplitude) {
            ++tops;
        }
        if (i != 0u && seen[i] == base) {
            ++bottoms;
        }
    }
    print(serial, "  CHANNEL ", ch, ": MAMP ", mamp, " over ", hex(base), ": ", seen[0] - base, " ", seen[1] - base,
          " ", seen[2] - base, " ", seen[3] - base, " ", seen[4] - base, " ", seen[5] - base,
          " ", seen[6] - base, " ", seen[7] - base, " ", seen[8] - base, " ", seen[9] - base, " ",
          seen[10] - base, " ", seen[11] - base, " ", seen[12] - base, " ", seen[13] - base, " ",
          seen[14] - base, " ", seen[15] - base, " ...", crlf);
    (void)Dac::wave(ch, DacWave::none);
    bench.verdict("the first trigger adds the counter's starting zero (17.3.3: the counter is "
                  "added, THEN updated)",
                  seen[0] == base);
    bench.verdict("every trigger moves DOR by at most one step, and never outside the holding "
                  "register plus the amplitude MAMP selects (2^(MAMP+1) - 1)",
                  in_band && single_steps);
    bench.verdict("and the walk turns at both ends: forty triggers reach the top and come "
                  "back to the holding register more than once",
                  tops >= 2u && bottoms >= 2u);
    all_off();
}

void te_triangle() {
    triangle_channel(1);
    triangle_channel(2);
}

// ===========================================================================
// f - the stream: DMA2's channel 3 playing a table into DAC1
// ===========================================================================
constexpr uint8_t levels = 8;
constexpr uint16_t table[levels] = {256, 768, 1280, 1792, 2304, 2816, 3328, 3840};

/// The table entry a count is closest to, or `levels` when it is near none.
uint8_t level_of(uint16_t counts) {
    for (uint8_t i = 0; i < levels; ++i) {
        if (distance(counts, table[i]) <= 64u) {
            return i;
        }
    }
    return levels;
}

void pace_at_1khz() {
    Pacer::init();
    (void)Pacer::configure(TimConfig{
        .prescaler = static_cast<uint16_t>(Pacer::clock_hz(clock) / 1'000'000u - 1u),
        .period = 999});
    (void)Pacer::master(TimMasterMode::update);
}

void tf_stream() {
    all_off();
    converter_up();
    Adc<1>::sample_time_all(AdcSampleTime::cycles28_5);
    dac_up();
    pace_at_1khz();
    Dac::configure<1, DacChannelConfig{.triggered = true,
                                       .trigger = pacer_trigger,
                                       .dma = true}>();
    role = Role::player;
    Dac::claim_stream<1, Player>();
    const bool started = Player::start(table, levels);
    (void)Dac::enable(1, true);
    Pacer::enable(true);

    // Twenty milliseconds of the pad, read as fast as the converter goes:
    // two and a half laps of an eight-step table at a step a millisecond.
    uint16_t samples = 0;
    uint16_t on_level = 0;
    uint16_t levels_seen = 0;
    Stopwatch<Ruler> w;
    w.start();
    while (w.elapsed() < us_cycles<Ruler>(20'000UL)) {
        const uint8_t l = level_of(pad_once(1));
        ++samples;
        if (l < levels) {
            ++on_level;
            levels_seen = static_cast<uint16_t>(levels_seen | (1u << l));
        }
    }
    Pacer::enable(false);
    const uint32_t laps = Player::laps();
    const uint32_t faults = Player::faults();
    Player::stop();
    (void)Dac::dma(1, false);
    print(serial, "  ", samples, " conversions of PA4 in 20 ms: ", on_level,
          " on a table level, levels seen ", hex(levels_seen), "; the engine counted ", laps,
          " laps and ", faults, " faults", crlf);
    bench.verdict("the loop engine starts on the channel DAC1's request is wired to (DMA2's "
                  "channel 3, table 11-3)",
                  started);
    // THE LAPS. The pacer's first update comes 1000 us after CEN and one
    // every 1000 us after; the window opens after CEN and closes at least
    // 20000 us later, under a millisecond late (a turn is one conversion),
    // so it holds 20 triggers: 20 entries poured, a lap ending at the
    // eighth and the sixteenth and the third not before the
    // twenty-fourth. Two laps exactly.
    bench.verdict("each TRGO raises the request that pours the next table entry into the "
                  "holding register: the channel's own handler counted the two laps a timer "
                  "at 1 kHz makes of eight entries in 20 ms",
                  laps == 2u && faults == 0u);
    // How many samples sit on a level is printed above, not judged. DOR's
    // reset zero before the first trigger takes a twentieth of the window,
    // and the DAC's settling (tSETTLING, 4 us at most, table 4-45) at most
    // three conversions a step at this rate; the desk finds about seven a
    // step off a level, and the rest - the converter's acquisition of a
    // moving pad at 28.5 cycles - has no figure written here to bound it.
    bench.verdict("and the pad carries every level of the table, each found by the converter",
                  levels_seen == 0xFFu);
    all_off();

    // DAC2's OWN REQUEST: the same table into channel 2 through DMA2's
    // channel 4 (table 11-3), PA5 read by the converter.
    converter_up();
    Adc<1>::sample_time_all(AdcSampleTime::cycles28_5);
    dac_up();
    pace_at_1khz();
    Dac::configure<2, DacChannelConfig{.triggered = true,
                                       .trigger = pacer_trigger,
                                       .dma = true}>();
    role = Role::player2;
    Dac::claim_stream<2, Player2>();
    const bool started2 = Player2::start(table, levels);
    const bool only_dac2 = Dac::dma(2) && !Dac::dma(1);
    (void)Dac::enable(2, true);
    Pacer::enable(true);
    uint16_t samples2 = 0;
    uint16_t on_level2 = 0;
    uint16_t levels_seen2 = 0;
    Stopwatch<Ruler> w2;
    w2.start();
    while (w2.elapsed() < us_cycles<Ruler>(20'000UL)) {
        const uint8_t l = level_of(pad_once(2));
        ++samples2;
        if (l < levels) {
            ++on_level2;
            levels_seen2 = static_cast<uint16_t>(levels_seen2 | (1u << l));
        }
    }
    Pacer::enable(false);
    const uint32_t laps2 = Player2::laps();
    const uint32_t faults2 = Player2::faults();
    Player2::stop();
    (void)Dac::dma(2, false);
    print(serial, "  channel 2: ", samples2, " conversions of PA5 in 20 ms: ", on_level2,
          " on a table level, levels seen ", hex(levels_seen2), "; the engine on DMA2's channel "
          "4 counted ", laps2, " laps and ", faults2, " faults", crlf);
    // The laps as channel 1's: 20 triggers, two laps exactly; the fraction
    // on a level printed, not judged, for the same reason.
    bench.verdict("DAC2 raises its OWN request on DMA2's channel 4: DMAEN2 alone, the engine "
                  "counting the two laps of eight entries at 1 kHz in 20 ms",
                  started2 && only_dac2 && laps2 == 2u && faults2 == 0u);
    bench.verdict("and PA5 carries every level of the table, each found by the converter",
                  levels_seen2 == 0xFFu);
    all_off();
}

// ===========================================================================
// g - the dual stream: one request, both channels
// ===========================================================================
constexpr uint32_t pack(uint16_t one, uint16_t two) {
    return (static_cast<uint32_t>(two) << 16) | one;
}
constexpr uint8_t pairs = 4;
/// Every pair sums to 4096: an invariant a converter can check from two
/// back-to-back reads without knowing which pair it caught.
constexpr uint32_t dual_table[pairs] = {pack(512, 3584), pack(1536, 2560), pack(2560, 1536),
                                        pack(3584, 512)};

void tg_dual() {
    all_off();
    converter_up();
    Adc<1>::sample_time_all(AdcSampleTime::cycles28_5);
    dac_up();
    pace_at_1khz();
    (void)Dac::configure(1, DacChannelConfig{.triggered = true, .trigger = pacer_trigger});
    (void)Dac::configure(2, DacChannelConfig{.triggered = true, .trigger = pacer_trigger});
    role = Role::dual;
    Dac::claim_dual_stream<DualPlayer, DacFormat::right12>();
    const bool only_dac1 = Dac::dma(1) && !Dac::dma(2);
    const bool started = DualPlayer::start(dual_table, pairs);
    (void)Dac::enable(1, true);
    (void)Dac::enable(2, true);
    Pacer::enable(true);
    spin_us<Ruler>(3000);

    // The registers: DOR1 and DOR2 read back to back, a pair of the table
    // unless an update fell between the two reads.
    uint16_t reads = 0;
    uint16_t consistent = 0;
    uint16_t sums_right = 0;
    uint16_t conversions = 0;
    Stopwatch<Ruler> w;
    w.start();
    while (w.elapsed() < us_cycles<Ruler>(10'000UL)) {
        const uint16_t d1 = Dac::output(1);
        const uint16_t d2 = Dac::output(2);
        ++reads;
        for (uint8_t i = 0; i < pairs; ++i) {
            if (pack(d1, d2) == dual_table[i]) {
                ++consistent;
                break;
            }
        }
        const uint16_t a1 = pad_once(1);
        const uint16_t a2 = pad_once(2);
        ++conversions;
        if (distance(static_cast<uint16_t>(a1 + a2), 4096u) <= 96u) {
            ++sums_right;
        }
    }
    Pacer::enable(false);
    const uint32_t laps = DualPlayer::laps();
    DualPlayer::stop();
    print(serial, "  ", reads, " register pairs read, ", consistent,
          " of them a pair of the table; ", conversions, " pad pairs, ", sums_right,
          " summing to full scale; ", laps, " laps", crlf);
    bench.verdict("one stream on DAC1's request feeds both channels: DMAEN1 set and DMAEN2 "
                  "clear, the engine started on DMA2's channel 3",
                  only_dac1 && started);
    // THE BOUNDS. Both DORs move on one trigger, so a pair read back to
    // back is torn only when a trigger falls between its two loads - at
    // most one pair a trigger, the triggers a millisecond apart and a
    // pair's two loads microseconds apart at most, a handler between them
    // included. The 10 ms window holds 10 triggers, 11 with its ragged
    // ends: at most 11 torn pairs. The laps: the pacer's updates every
    // 1000 us from CEN, the window closing 13 ms after it and under a
    // millisecond late, so 13 triggers - laps at the fourth, eighth and
    // twelfth entries, the fourth lap not before the sixteenth: three.
    bench.verdict("each word of the table lands in both DORs on one trigger - every register "
                  "pair read is a pair of the table but those a trigger tore, one a trigger "
                  "at most - and the engine counted the three laps of 13 triggers",
                  static_cast<uint16_t>(reads - consistent) <= 11u && laps == 3u);
    // How many pad pairs sum to full scale within 96 counts is printed
    // above, not judged: a pair spoiled by a step depends on the
    // converter's acquisition of a moving pad, which has no figure written
    // here (letter f's fraction, the same unknown).
    all_off();
}

// ===========================================================================
// h - both channels at once
// ===========================================================================
void th_both() {
    all_off();
    converter_up();
    dac_up();

    // Channel 1: a triangle of amplitude 1023 over 512, stepped by the
    // software trigger. Channel 2: a fixed 3072, no trigger, no wave.
    (void)Dac::configure(1, DacChannelConfig{.triggered = true,
                                             .trigger = DacTrigger::software,
                                             .wave = DacWave::triangle,
                                             .amplitude = 9});
    (void)Dac::write(1, 512);
    (void)Dac::configure(2, DacChannelConfig{});
    (void)Dac::write(2, 3072);
    (void)Dac::enable(1, true);
    (void)Dac::enable(2, true);
    spin_us<Ruler>(20);
    for (uint16_t i = 0; i < 700u; ++i) {
        (void)Dac::software_trigger(1);
    }
    spin_us<Ruler>(50);
    const uint16_t dor1 = Dac::output(1);
    const uint16_t dor2 = Dac::output(2);
    const uint16_t pa4 = pad_counts(1);
    const uint16_t pa5 = pad_counts(2);

    // Each channel alone.
    (void)Dac::enable(1, false);
    spin_us<Ruler>(50);
    const uint16_t pa5_alone = pad_counts(2);
    (void)Dac::enable(2, false);
    (void)Dac::enable(1, true);
    spin_us<Ruler>(50);
    const uint16_t pa4_alone = pad_counts(1);
    (void)Dac::wave(1, DacWave::none);

    print(serial, "  both enabled: DOR1 ", dor1, " and PA4 reads ", pa4, "; DOR2 ", dor2,
          " and PA5 reads ", pa5, crlf);
    print(serial, "  alone: PA5 ", pa5_alone, " with channel 1 off, PA4 ", pa4_alone,
          " with channel 2 off", crlf);
    bench.verdict("with both channels enabled each pad follows its OWN channel: PA4 the "
                  "triangle's DOR1, PA5 channel 2's fixed code - not channel 1's configuration "
                  "on both, as RM V2.3's note had it",
                  distance(pa4, dor1) <= 48u && distance(pa5, 3072u) <= 48u && dor2 == 3072u);
    bench.verdict("and each channel alone drives its own pad the same way",
                  distance(pa5_alone, 3072u) <= 48u && distance(pa4_alone, dor1) <= 48u);
    all_off();
}

// ===========================================================================
// The menu
// ===========================================================================
void banner() {
    print(serial, crlf, "test_vx03_dac - the DAC of RM ch. 17, read by the ADC on PA4/PA5",
          crlf, "  no wires: the two outputs are the converter's inputs 4 and 5", crlf);
    bench.menu();
}

}  // namespace

// DMA2's channel 3 carries DAC1's request: the player of letter f or the
// dual one of letter g.
BRIO_CH32_VECTOR(dma2_channel3_handler) {
    if (role == Role::player) {
        const uint8_t f = Player::service();
        if ((f & Player::flag_error) != 0u) {
            Player::fail();
        } else if ((f & Player::flag_complete) != 0u) {
            Player::lap();
        }
    } else if (role == Role::dual) {
        const uint8_t f = DualPlayer::service();
        if ((f & DualPlayer::flag_error) != 0u) {
            DualPlayer::fail();
        } else if ((f & DualPlayer::flag_complete) != 0u) {
            DualPlayer::lap();
        }
    } else {
        (void)brio::DmaChannel<2, 3>::isr();
    }
}

// DMA2's channel 4 carries DAC2's request: letter f's second leg.
BRIO_CH32_VECTOR(dma2_channel4_handler) {
    if (role == Role::player2) {
        const uint8_t f = Player2::service();
        if ((f & Player2::flag_error) != 0u) {
            Player2::fail();
        } else if ((f & Player2::flag_complete) != 0u) {
            Player2::lap();
        }
    } else {
        (void)brio::DmaChannel<2, 4>::isr();
    }
}

BRIO_CH32_LEAF_VECTOR(exti9_5_handler) {
    const uint32_t up = brio::Exti::isr(brio::Exti::vector_lines(brio::Irq::exti9_5));
    if (up != 0u) {
        exti_calls = static_cast<uint16_t>(exti_calls + 1u);
    }
}

BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_LEAF_VECTOR(usart1_handler) { (void)Serial::isr(); }

// ===========================================================================
// s - the same owner over the request its release left standing
// ===========================================================================
//
// docs/design/dma.md's release contract on the DAC: release() clears CTLR and
// closes the gate with no reset pulse, so a request DAC1 raised that no channel
// took could stay frozen on DMA2's channel 3 behind the gate; the channel being
// that request's alone for the whole image, the one that can meet it is DAC1's
// next stream, and init() pulses the block's reset first. Staged: channel 1 on
// the pacer's TRGO with DMAEN1, the engine stopped, three triggers at 1 kHz (3.5
// ms) - each a request nothing answers - then release(). Then the same owner
// again: init(), the configuration, claim_stream() and the engine started, the
// pacer still stopped: the channel must move NOTHING in the 200 us before the
// pace (a held request would pour one entry at the channel's enable), and the
// stream behind it is letter f's - 20 triggers in 20 ms, two laps exactly (the
// arithmetic at letter f), no fault.
void ts_same_owner() {
    using Ch = DmaChannel<Row1::controller, Row1::channel>;
    all_off();
    dac_up();
    pace_at_1khz();
    Dac::configure<1, DacChannelConfig{.triggered = true, .trigger = pacer_trigger, .dma = true}>();
    (void)Dac::dma(1, true);
    (void)Dac::enable(1, true);
    Pacer::enable(true);
    spin_us<Ruler>(3'500);
    Pacer::enable(false);
    const bool staged = Dac::dma(1);
    Dac::release();
    Pacer::release();

    dac_up();
    pace_at_1khz();
    Dac::configure<1, DacChannelConfig{.triggered = true, .trigger = pacer_trigger, .dma = true}>();
    role = Role::player;
    Dac::claim_stream<1, Player>();
    const bool started = Player::start(table, levels);
    (void)Dac::enable(1, true);
    spin_us<Ruler>(200);
    const uint16_t early = static_cast<uint16_t>(levels - Ch::remaining());
    Pacer::enable(true);
    spin_us<Ruler>(20'000);
    Pacer::enable(false);
    const uint32_t laps = Player::laps();
    const uint32_t faults = Player::faults();
    Player::stop();
    (void)Dac::dma(1, false);
    print(serial, "  DAC1 released with three triggers' requests unanswered (DMAEN1 ", staged ? "set" : "CLEAR",
          "), brought up again: ", early, " entry moved before the pace; then ", laps, " laps and ", faults,
          " faults in 20 ms at 1 kHz", crlf);
    bench.verdict("THE SAME OWNER OVER ITS OWN HELD REQUEST, DAC1's: released with its triggers' requests "
                  "unanswered, initialized again - its reset first - its stream moves nothing before the pace "
                  "and makes the two laps of twenty triggers, no fault",
                  staged && started && early == 0u && laps == 2u && faults == 0u);
    all_off();
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the holding registers: six placements, the configuration read back",
                 ta_registers);
    bench.letter('b', "the pads, read by the converter, buffered and not", tb_pads);
    bench.letter('c', "the triggers: software, the timers' TRGO, EXTI line 9", tc_triggers);
    bench.letter('d', "the noise generator against figure 17-5", td_noise);
    bench.letter('e', "the triangle generator", te_triangle);
    bench.letter('f', "the stream: DMA2's channel 3 playing a table into DAC1", tf_stream);
    bench.letter('g', "the dual stream: one request, both channels", tg_dual);
    bench.letter('h', "both channels at once, each on its own configuration", th_both);
    bench.letter('s', "the same owner over the request its release left standing", ts_same_owner);

    if (serial_ok) {
        print(serial, crlf, "boot: clk=", clock_ok ? "PLL96" : "FAILED",
              " tick=", tick_ok ? "STK" : "FAILED", crlf);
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
        print(serial, "  stack: ", brio::stack_untouched(), " B never touched", crlf);
        bench.prompt();
    }
}
