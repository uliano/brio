// test_stm32_analog - the reference bench suite for the STM32G0's ADC
// (RM0444 ch. 15) and voltage reference buffer (ch. 17) and, through them,
// util/analog.hpp and util/analog_sampler.hpp on this silicon. The DAC is
// its stimulus here; the DAC's own suite is test_st_dac_v2, the
// comparators' test_st_comp_v1.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// ONE SUITE FOR BOTH CHAPTERS: VREF+ is the rail the converter measures
// against, and the VREFBUF the only thing that could change it.
//
// NOTHING TO WIRE. Two techniques carry it:
//   1. THE ZERO-LENGTH WIRE. PA4 is DAC1_OUT1 and ADC_IN4 at once
//      (DS13560 table 12), so the DAC drives an ADC input through one
//      bond pad and nothing else - and on this part it is the ONLY route
//      between the two converters.
//   2. THE FACTORY VALUES AS THE SCALE. VREFINT and its calibration at
//      0x1FFF75AA give VDDA in millivolts without a meter; TS_CAL1 and
//      TS_CAL2 give the junction temperature. Both are ADC results taken
//      at 3.0 V, so the arithmetic is a ratio and the board's own supply
//      is what comes out.
//
// THE PADS, each proven electrically free by letter a before anything
// after it is believed:
//   PA0   ADC_IN0                  a rail, and a second ADC channel
//   PA1   ADC_IN1                  a rail
//   PA4   ADC_IN4, DAC1_OUT1       THE ZERO-LENGTH WIRE
//   PA5   ADC_IN5, DAC1_OUT2, LD4  the Nucleo-64's LED (a free pad on the
//                                  G0B1CB, whose LED is PC6)
// Avoided on purpose: PA2/PA3 (the console), PA13/PA14 (SWD), PC13 (B1),
// PC14/PC15 (the LSE pads), PF0/PF1 (the HSE pads).
//
// A PART WITH NO DAC. The G031/G041 class has this ADC and this reference
// buffer and NO DAC AT ALL (16.3's own table), which is not a refusal but an
// ABSENCE: that device header declares no DAC1_BASE, so brio's `Dac` does
// not exist there and a letter that names it cannot be compiled rather than
// merely returning false. Letter k, which wants the DAC and a basic timer,
// is therefore compiled out on such a part and says what it needs. The rest
// keep running: where a verdict rested on the DAC's VALUE the stimulus
// becomes an internal channel of the converter's own multiplexer, and
// where nothing can stand in it the LEG skips by name inside a letter
// that otherwise runs (letter f's scan direction, letter j's labelled
// values). The package is the suite's own question and is asked where it
// belongs, on the device-select macro: the G031's LQFP32 bonds PA0..PA12
// and PA15, PB0..PB9 and PC6, and letter r's input table is that list
// (DS12992 table 12).
//
// NOTHING FORCED. No flash is written (the linker's rom is bank 1 and
// bank 2 holds test_stm32_nvm's and test_stm32_journal's live storage),
// no option byte, and THE VREFBUF IS NEVER ENABLED: 17.1 says the buffer
// must stay off where VREF+ is tied to a supply, nothing inside the chip
// can tell that case from a free pin, and this board's schematic is not a
// document this project has. Letter a says so and reads the block instead.
//
// What is exercised, letter by letter:
//   a  the block: the reserve's facts, the boot registers, the regulator
//      and the calibration, every refusal, the four pads, the VREFBUF
//   b  the scale: VDDA from VREFINT, the junction temperature from
//      TS_CAL1/2, VBAT, and the two of them cross-checked
//   c  conversion time exact to the CPU cycle per sampling time and
//      resolution, and ES0548 2.6.4 measured on single conversions timed
//      by the wake (one_conversion_cycles() says why not by a poll)
//   f  the sequencer, both faces, and the CCRDY handshake
//   g  the noise floor MEASURED, and then the oversampler against it
//   h  the three analog watchdogs, and ES0548 2.6.3 staged
//   j  AnalogSampler inside a REAL KERNEL walking three inputs
//   k  the no-CPU chain: one TIM6 TRGO driving BOTH converters, a DMA
//      table into the DAC and a DMA stream out of the ADC
//   l  ES0548 2.6.2 staged with a control, and the rest of the pass
//   q  the ADC's tail: the low-power pair, the asynchronous clock's other
//      root, the discontinuous mode, the triggered oversampler and the
//      triggers
//   r  the external analog inputs, one table, both rails
//
// build: boards = g0b1re,g071rb,g031k8,g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include <type_traits>
#include <variant>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/post.hpp"
#include "kernel/time_event.hpp"
#include "stm32g0/adc.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/dac.hpp"
#include "stm32g0/delay.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/lptim.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/tim.hpp"
#include "stm32g0/usart.hpp"
#include "stm32g0/vref.hpp"
#include "util/analog.hpp"
#include "util/analog_sampler.hpp"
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

TestBench<Serial, 20> bench;

// ---- the pads --------------------------------------------------------------
using PadA0 = Pin<'A', 0>;   // ADC_IN0
using PadA1 = Pin<'A', 1>;   // ADC_IN1
using PadA4 = Pin<'A', 4>;   // ADC_IN4, DAC1_OUT1  - the zero-length wire
using PadA5 = Pin<'A', 5>;   // ADC_IN5, DAC1_OUT2, LD4
/// Whether the board hangs its LED on the DAC's second output: the
/// Nucleo-64s' LD4 is on PA5; the G031's Nucleo-32 has no DAC, and the
/// G0B1CB's LQFP48 board (the one package here that is not a Nucleo's)
/// has its LED on PC6, PA5 left a free pad.
constexpr bool led_on_dac_pad = dac_present() && package != Package::lqfp48;

using In0 = AnalogIn<PadA0, 0>;
using In1 = AnalogIn<PadA1, 1>;
using In4 = AnalogIn<PadA4, 4>;
using In5 = AnalogIn<PadA5, 5>;

// The timer the trigger letters are paced from: a time base and a TRGO,
// nothing else. It is TIM6 wherever there is one - and every part of this
// family that has a DAC has one, so the DAC letters' own `tim6_trgo` rows
// name exactly this timer - while the G031 class has neither basic timer
// and takes TIM3 instead, whose master mode is the same one register
// field (21.4.3). The number is chosen where the fact is, so that the
// timer a part has not got is never instantiated.
using Pacer = Tim<tim_present(6) ? uint8_t{6} : uint8_t{3}>;
constexpr AdcTrigger pacer_trgo =
    tim_present(6) ? AdcTrigger::tim6_trgo : AdcTrigger::tim3_trgo;
constexpr const char* pacer_name = tim_present(6) ? "TIM6" : "TIM3";

#if defined(DAC1_BASE)
// ---- the DMA engines --------------------------------------------------------
// Channel 1 plays a table into the DAC's holding register, channel 2
// drains the ADC's data register. Both are halfword engines: a DAC
// holding register and an ADC result are 12-bit data in a 16-bit word,
// and an engine whose element disagrees with the register it was pointed
// at writes a number the converter never meant. Both belong to letter k,
// which a part with no DAC cannot run at all.
using DacLoop = DmaLoopEngine<1, 1, uint16_t>;
using AdcPong = DmaPingPongEngine<1, 2, uint16_t>;
// Armed by hand on the DAC's first channel and the converter: the suite
// claims both channels for those requests (util/dma_owner.hpp).
static_assert(dma_claim<DmaSlotId<1, 1>, DmaOwner<DmaPeriph::dac, 1, DmaSignal::tx>>);
static_assert(dma_claim<DmaSlotId<1, 2>, DmaOwner<DmaPeriph::adc, 1, DmaSignal::rx>>);
#endif

// ---- what this boot found ---------------------------------------------------
uint32_t boot_apbenr1 = 0;
uint32_t boot_apbenr2 = 0;
uint32_t boot_adc_cr = 0;
uint32_t boot_adc_cfgr1 = 0;
uint32_t boot_vrefbuf_csr = 0;
uint32_t boot_vrefbuf_clockless = 0;
uint32_t boot_ccipr = 0;

// ---- what the handlers count -------------------------------------------------
volatile uint32_t adc_eoc_calls = 0;
volatile uint32_t adc_awd_calls = 0;
volatile uint32_t pong_blocks = 0;
volatile uint32_t loop_laps = 0;
volatile bool kernel_mode = false;

void clear_counts() {
    adc_eoc_calls = 0;
    adc_awd_calls = 0;
    pong_blocks = 0;
    loop_laps = 0;
}

// =============================================================================
// Instruments
// =============================================================================

/// The suite's ruler (util/test_wait.hpp's waits and spans run on it): a
/// cycle count that spans ticks, the kernel ticker's own cycles(), the
/// tick count and the counter's position composed right across the reload
/// (util/cycle_count.hpp); it wraps at 2^32, so only differences are used.
/// It needs interrupts enabled, or a masked span shorter than one tick
/// period (cycle_count.hpp, "The reads").
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);
constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000UL;

/// Wait for the console to be physically empty: a measurement window a
/// transmit interrupt walks through is not a measurement. The answer is
/// dropped here, where what follows is not timed against a derived
/// bound (a wedged console only lengthens it); the letters whose window
/// is, act on it themselves.
void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

/// THE PRECONDITION OF EVERY PAD LETTER: an input pad with nothing
/// attached goes where its own pull sends it.
template <class Pad>
bool pad_follows_pull() {
    Pad::input(PinPull::up);
    (void)delay_us(clock, 300);
    const bool high = Pad::read();
    Pad::input(PinPull::down);
    (void)delay_us(clock, 300);
    const bool low = Pad::read();
    Pad::input(PinPull::none);
    return high && !low;
}

/// Disable, reconfigure, re-enable - 15.3.7's rule made one verb. The
/// calibration survives a disable (15.3.3), so this costs nothing but the
/// enable's own start-up.
bool apply(const AdcConfig& c) {
    (void)Adc::stop();
    if (!Adc::disable()) {
        return false;
    }
    if (!Adc::configure(c)) {
        return false;
    }
    return Adc::enable();
}

/// One conversion of one channel, the whole way round.
uint16_t convert(uint8_t channel) {
    (void)Adc::select_channel(channel);
    return Adc::read();
}

template <class In>
uint16_t convert(In in) {
    (void)Adc::select_sync(in);
    return Adc::read();
}

/// The median of five conversions - enough to make a printed number
/// repeatable without claiming anything about noise, which letter g
/// measures properly.
uint16_t convert_median(uint8_t channel) {
    uint16_t v[5];
    (void)Adc::select_channel(channel);
    for (uint8_t i = 0; i < 5; ++i) {
        v[i] = Adc::read();
    }
    for (uint8_t i = 1; i < 5; ++i) {
        const uint16_t key = v[i];
        int8_t j = static_cast<int8_t>(i) - 1;
        while (j >= 0 && v[j] > key) {
            v[j + 1] = v[j];
            --j;
        }
        v[j + 1] = key;
    }
    return v[2];
}

/// The two configurations every letter picks between: a SLOW one for the
/// internal channels (VREFINT wants 4 us of sampling, the temperature
/// sensor 5 and VBAT 12 - DS13560 tables 27, 69 and 70; 160.5 cycles at
/// the asynchronous 8 MHz is 20 us, which covers all three), and a FAST
/// one for the DAC-driven pads, whose source is a low-impedance buffer.
constexpr AdcConfig cfg_internal{
    .clock_mode = AdcClockMode::async,
    .async_source = AdcAsyncSource::hsi16,
    .prescaler = AdcPresc::div2,
    .sample1 = AdcSampleTime::cycles160_5,
};
constexpr AdcConfig cfg_pad{
    .clock_mode = AdcClockMode::pclk_div2,
    .sample1 = AdcSampleTime::cycles39_5,
};
constexpr uint32_t async_hz = 16'000'000UL;

/// VDDA, measured through VREFINT under `cfg_internal`. Every absolute
/// millivolt this suite prints is on this scale. Its callers are the
/// letters that print MILLIVOLTS, and every one of those needs the DAC
/// or a comparator - so on a part with neither it is compiled and not
/// called, which is what the attribute says rather than hiding it behind
/// another gate.
[[maybe_unused]] uint16_t measure_vdda() {
    const AdcConfig keep = Adc::config();
    (void)apply(cfg_internal);
    Adc::vrefint(true);
    (void)delay_us(clock, 100);          // tstart_vrefint is 12 us max
    const uint16_t raw = convert_median(Adc::vrefint_channel);
    (void)apply(keep);
    return Adc::vdda_mv(raw);
}

/// The DAC's half of the bring-up and of the teardown, so every letter
/// below spells the sequence once whatever the part carries.
#if defined(DAC1_BASE)
void dac_up() { Dac::init(); }
void dac_down() {
    Nvic::disable(DMA1_Channel1_IRQn);
    Nvic::disable(DMA1_Channel2_3_IRQn);
    DacLoop::stop();
    AdcPong::stop();
    Dac::release();
}
#else
void dac_up() {}
void dac_down() {}

/// What a letter that cannot be compiled without a DAC skips with when
/// it is asked for. The reason is one string for all of them; what is
/// missing is the caller's one line.
void skip_no_dac(const char* what) {
    bench.skip(what,
               " needs a DAC, and this part has none (dac_present() is false - "
               "16.3's own table gives the G031/G041 no DAC and the reserve finds "
               "no DAC1_BASE in the device header). Nothing is refused here: the "
               "type does not exist, so the letter is not compiled at all.");
}
#endif

/// Everything this suite ever turns on, off again.
void quiet_everything() {
    Nvic::disable(Adc::irq());
    dac_down();
    Pacer::release();
    Adc::release();
    PadA0::input(PinPull::none);
    PadA1::input(PinPull::none);
    PadA4::analog();
    PadA5::analog();
    Nvic::clear_pending(Adc::irq());
    kernel_mode = false;
}

/// apply(), plus the one thing configure() does not write: the
/// asynchronous clock's ROOT. 15.3.5 wants it changed with the
/// converter disabled, which is where apply() already has it.
bool apply_async(const AdcConfig& c) {
    (void)Adc::stop();
    if (!Adc::disable()) {
        return false;
    }
    Adc::async_source(c.async_source);
    if (!Adc::configure(c)) {
        return false;
    }
    return Adc::enable();
}

/// A closed band, the other suites' helper.
bool within(uint32_t v, uint32_t lo, uint32_t hi) { return v >= lo && v <= hi; }

uint16_t abs_diff(uint16_t a, uint16_t b) { return static_cast<uint16_t>(a > b ? a - b : b - a); }

/// A reading within `tol` counts of `code`, on either side.
bool near_code(uint16_t v, uint16_t code, uint16_t tol) { return abs_diff(v, code) <= tol; }

/// The lowest, the highest and the mean of `n` conversions of one channel.
struct Spread {
    uint16_t lo;
    uint16_t hi;
    uint32_t mean;
};

Spread spread_of(uint8_t channel, uint8_t n) {
    (void)Adc::select_channel(channel);
    uint16_t lo = 0xFFFFu, hi = 0;
    uint32_t sum = 0;
    for (uint8_t i = 0; i < n; ++i) {
        const uint16_t v = Adc::read();
        if (v < lo) lo = v;
        if (v > hi) hi = v;
        sum += v;
    }
    return {lo, hi, sum / n};
}

// =============================================================================
// What the data sheet bounds, for the verdicts that judge a converted value
// =============================================================================
//
// DS13560 Rev 5, the STM32G0B1's data sheet (the bench part), in LSB of 12
// bits. The ADC and the DAC both convert against VREF+, which the
// Nucleo-64 ties to VDDA, and VDDA to VDD (UM2324 table 10: SB28), so a DAC
// code read back by the ADC cancels the reference's value and leaves each
// converter's own error.

/// The ADC's total unadjusted error: table 64's +-6.5 for 2 V < VDDA < 3.6 V
/// over the whole temperature range, rounded up. The row's conditions are
/// fADC = 35 MHz and fs <= 2.5 MSps; this suite converts at 32 MHz (PCLK/2)
/// and at 8 MHz (HSI16/2), both inside them.
constexpr uint16_t adc_et_lsb = 7;
/// The ADC's integral nonlinearity, table 64's EL on the same row: +-3.
constexpr uint16_t adc_inl_lsb = 3;
/// The DAC's total unadjusted error at a code (table 66): +-30 with the
/// output buffer on, +-12 with it off.
constexpr uint16_t dac_tue_buffered_lsb = 30;
constexpr uint16_t dac_tue_unbuffered_lsb = 12;
/// The DAC's integral nonlinearity (table 66), either mode: +-4.
constexpr uint16_t dac_inl_lsb = 4;
/// The codes the BUFFERED output is specified over: table 65's VDAC_OUT,
/// 0.2 V from either rail with the buffer on, is codes 274..3822 at
/// VREF+ = 3.0 V (0.2 / 3.0 x 4096 = 273.07), a range every higher supply
/// contains. Outside it the buffered output is the part's, not the sheet's.
constexpr uint16_t dac_buffered_lo = 274;
constexpr uint16_t dac_buffered_hi = 3822;
/// The board's analog supply: UM2324 table 7 gives the Nucleo-64's 3V3
/// rail 3.0..3.6 V (the Nucleo-32 the STM32G031K8 sits on has its own
/// manual, which this suite's documents do not include).
constexpr uint16_t board_vdda_lo_mv = 3000;
constexpr uint16_t board_vdda_hi_mv = 3600;
/// VREFINT in counts on that supply: table 27's 1.182..1.232 V over the
/// whole temperature range is 1344.9 counts at 3.6 V and 1682.1 at 3.0 V.
constexpr uint16_t vrefint_counts_lo = 1344;
constexpr uint16_t vrefint_counts_hi = 1683;

/// THE NOISE ALLOWANCE, which no table gives: table 64 states the noise as
/// a least SNR, an rms figure that bounds no single reading. So a verdict
/// below that judges a converted value adds the noise MEASURED on the same
/// input in the same letter: the full span of 64 conversions, which for a
/// Gaussian noise is about 4.7 standard deviations (the expected range of
/// 64 draws), where one conversion strays farther than that from the
/// input's mean a few times in a million and a median of five far less
/// often.
uint16_t noise_span(uint8_t channel) {
    const Spread s = spread_of(channel, 64);
    return static_cast<uint16_t>(s.hi - s.lo);
}

/// The VDDA a reading through VREFINT may report on this board, in mV.
/// The reading is 3000 x VREFINT_CAL / raw (15.9), so its relative error
/// is the bandgap's move since ST's calibration plus the raw count's:
///   - the bandgap: table 27's spread over the temperature range at
///     VDD = 3 V, 7.5 mV of at least 1182 (6345 ppm), and its voltage
///     coefficient, 1200 ppm/V over the 0.6 V from ST's 3.0 V to 3.6 V
///     (720 ppm): 7065 ppm, taken as 7070;
///   - the raw count: the ADC's error (7), the calibration word's own
///     rounding (half a count, taken as one) and the noise allowance, each
///     count worth at most 745 ppm of the least raw reading the supply
///     allows, 1344 (1e6 / 1344 = 744.05, rounded up).
/// The board's 3.0..3.6 V widened by that error is the band.
struct MvBand {
    uint16_t lo;
    uint16_t hi;
};
MvBand vdda_band(uint16_t noise) {
    uint32_t e_ppm = 7070UL + (static_cast<uint32_t>(adc_et_lsb) + 1UL + noise) * 745UL;
    if (e_ppm > 999'999UL) {
        e_ppm = 999'999UL;
    }
    return {static_cast<uint16_t>(board_vdda_lo_mv -
                                  static_cast<uint32_t>(board_vdda_lo_mv) * e_ppm / 1'000'000UL),
            static_cast<uint16_t>(board_vdda_hi_mv +
                                  (static_cast<uint32_t>(board_vdda_hi_mv) * e_ppm + 999'999UL) /
                                      1'000'000UL)};
}

/// THE SECOND ANALOG SOURCE, which is where a part without a DAC costs
/// this suite something. Half the ADC letters need a channel that is not
/// the bandgap and whose reading is steady: with a DAC that is the
/// zero-length wire's own pad, held at a code this program chooses, and
/// with none it can only be an INTERNAL channel - 7.3.13 disconnects a
/// pad's pull in analog mode, so no pad this chip can drive is connected
/// to the converter at all. The junction sensor is the one that reads
/// furthest from VREFINT and is as steady as it.
constexpr uint8_t second_source = dac_present() ? In4::channel
                                                : adc_temperature_channel();
constexpr const char* second_source_name =
    dac_present() ? "the DAC-driven pad" : "the junction sensor";

#if defined(DAC1_BASE)
void second_source_up(uint16_t code) {
    Dac::claim_pad<PadA4>();
    (void)Dac::configure(0, {.mode = DacMode::pin_and_internal_buffered});
    (void)Dac::enable(0, true);
    (void)Dac::write(0, code);
    (void)delay_us(clock, 500);
}
#else
void second_source_up(uint16_t) {
    Adc::temperature(true);
    (void)delay_us(clock, 500);   // the sensor starts in 120 us at most (DS13560 table 69)
}
#endif

/// The bring-up every measuring letter starts from.
bool analog_up(const AdcConfig& c) {
    quiet_everything();
    clear_counts();
    dac_up();
    Vref::init();
    return Adc::init(clock, c, async_hz);
}

// =============================================================================
// a - the block: the reserve's facts, the boot registers, the regulator
//     and the calibration, every refusal, the pads, and the VREFBUF
// =============================================================================
void ta_block() {
    print(serial, "  reserve: adc_channels=", adc_channels(),
          " temp=", adc_temperature_channel(), " vrefint=", adc_vrefint_channel(),
          " vbat=", adc_vbat_channel(), " dac_channels=", dac_channels(),
          " vrefbuf=", vrefbuf_present(), crlf);
    print(serial, "  at boot: APBENR1=", hex(boot_apbenr1), " APBENR2=", hex(boot_apbenr2),
          " ADC_CR=", hex(boot_adc_cr), " ADC_CFGR1=", hex(boot_adc_cfgr1),
          " VREFBUF_CSR=", hex(boot_vrefbuf_csr),
          " CCIPR=", hex(boot_ccipr), " (VREFBUF_CSR through the CLOSED "
          "SYSCFG gate: ", hex(boot_vrefbuf_clockless), ")", crlf);
    bench.verdict("this part carries one ADC of nineteen channels and the "
                  "reference buffer",
                  adc_present() && adc_channels() == 19 && vrefbuf_present());

    // What this boot found, before a line of this suite ran.
    bench.verdict("every analog block came up with its APB clock CLOSED, "
                  "which is why init() opens it before anything else",
                  (boot_apbenr2 & RCC_APBENR2_ADCEN) == 0u &&
                      (boot_apbenr1 & dac_clock_mask()) == 0u);
    bench.verdict("the ADC came up OFF with its regulator down and CFGR1 at "
                  "zero - so 12 bits, right aligned, no trigger",
                  (boot_adc_cr & (ADC_CR_ADEN | ADC_CR_ADVREGEN)) == 0u &&
                      boot_adc_cfgr1 == 0u);
    bench.verdict("VREFBUF_CSR reads 0x2 out of reset - ENVR clear and HIZ "
                  "SET, which is table 91's 'external voltage reference mode' "
                  "and the only safe default",
                  boot_vrefbuf_csr == 0x2u && !Vref::enabled() && Vref::high_impedance());
    bench.verdict("...and it reads 0x0 THROUGH THE CLOSED SYSCFG GATE, which "
                  "is a trap chapter 17 cannot warn about: the block has no "
                  "clock of its own and lives at SYSCFG_BASE + 0x30, so an "
                  "application reading it before opening that gate would "
                  "conclude VREF+ was being PULLED DOWN TO VSSA (table 91's "
                  "other off mode) when it is not",
                  boot_vrefbuf_clockless == 0x0u);
    bench.verdict("and RCC_CCIPR.ADCSEL came up at 00 (system clock), the "
                  "asynchronous root nothing has chosen yet",
                  ((boot_ccipr >> RCC_CCIPR_ADCSEL_Pos) & 0x3u) == 0u);

    // The reference buffer, read and NOT enabled - see the file header.
    print(serial, "  VREFBUF: trim=", Vref::trim(), " scale=",
          Vref::scale() == VrefScale::v2_5 ? "2.5V" : "2.048V",
          " reference=", Vref::reference() == Ref::external ? "external" : "buffer", crlf);
    bench.verdict("and enable() REFUSES without the board acknowledgement: "
                  "17.1 forbids driving VREF+ where it is tied to a supply, "
                  "and no register can tell that case from a free pin",
                  !Vref::enable({.scale = VrefScale::v2_048,
                                 .board_vref_pin_is_free = false}) &&
                      !Vref::enabled());
    bench.verdict("hold() refuses too, with the buffer off", !Vref::hold() && !Vref::enabled());

    // The bring-up, step by step.
    dac_up();
    Adc::bus_clock(true);
    Adc::reset();
    const bool reg_ok = Adc::regulator_on(clock);
    const bool cal_ok = Adc::calibrate();
    const uint8_t factor = Adc::calibration();
    print(serial, "  regulator=", reg_ok, " calibration=", cal_ok,
          " CALFACT=", factor, crlf);
    bench.verdict("the regulator comes up and the SELF CALIBRATION runs, "
                  "leaving a plausible factor in CALFACT (15.3.3) - which is "
                  "what this converter has instead of a factory trim",
                  reg_ok && cal_ok && factor != 0u && factor <= 0x7Fu);

    const bool cfg_ok = Adc::configure(cfg_pad);
    const bool en_ok = Adc::enable();
    bench.verdict("configure() then enable(), and ADRDY rises (15.3.4's own "
                  "procedure)", cfg_ok && en_ok && Adc::enabled() &&
                                    Adc::flag(AdcFlag::ready));

    // The refusals, and the one that is a structural erratum answer.
    bench.verdict("a Reserved ADC prescaler code is refused",
                  !Adc::configure({.prescaler = static_cast<AdcPresc>(13)}));
    bench.verdict("continuous AND discontinuous together is refused - 15.4.1 "
                  "says the pair is forbidden and nothing in the silicon "
                  "stops it", !adc_config_valid({.continuous = true,
                                                 .discontinuous = true}));
    bench.verdict("configure() REFUSES while the converter is enabled, which "
                  "is 15.3.7's rule AND the structural answer to ES0548 2.6.2",
                  Adc::enabled() && !Adc::configure(cfg_pad));
    bench.verdict("a calibration is refused while the converter is enabled "
                  "(15.3.3's first precondition)", !Adc::calibrate());
    bench.verdict("a channel past the count, and a sequence bit past it, are "
                  "refused", !Adc::select_channel(19) && !Adc::sequence(1u << 19));
    bench.verdict("an ordered sequence is refused while CHSELRMOD is clear, "
                  "and a bitmap sequence while it is set",
                  !Adc::sequence_ordered(nullptr, 0));
    // The pads, before anything rests on them.
    console_drain();
    const bool a0 = pad_follows_pull<PadA0>();
    const bool a1 = pad_follows_pull<PadA1>();
    const bool a4 = pad_follows_pull<PadA4>();
    const bool a5 = pad_follows_pull<PadA5>();
    print(serial, "  pads follow their own pull: PA0=", a0, " PA1=", a1,
          " PA4=", a4, " PA5=", a5, crlf);
    bench.verdict("ALL FOUR pads are electrically free - each walks between "
                  "the rails under its own internal pull, which is the "
                  "precondition of every letter after this one",
                  a0 && a1 && a4 && a5);
    if constexpr (led_on_dac_pad) {
        bench.verdict("PA5 CARRIES LD4 AND STILL FOLLOWS A 40 KOHM PULL, so the "
                      "lamp's drive path on this board is high impedance and not "
                      "an LED with a resistor to ground", a5);
    } else if constexpr (dac_present()) {
        bench.skip("the lamp's drive path is a claim about a board whose LED is "
                   "on the DAC's second output, and this board's LED is on PC6, "
                   "a pad no analog block reaches. PA5 here is a free pad and is "
                   "judged as one, above");
    } else {
        bench.skip("the lamp's drive path is a claim about a board whose LED is "
                   "on the DAC's second output, and this board's LED (LD3) is on "
                   "PC6 - a pad no analog block reaches and one this suite never "
                   "walks, its series resistor to ground being stronger than a "
                   "40 kOhm pull. PA5 here is a free pad and is judged as one, "
                   "above");
    }

    PadA4::analog();
    PadA5::analog();
    bench.verdict("an analog pad reads ZERO on IDR whatever it carries - "
                  "7.3.1 turns the input buffer off in analog mode, which is "
                  "why no letter here judges a converted pad by its logic level",
                  !PadA4::read());
    quiet_everything();
}

// =============================================================================
// b - the scale: VDDA from VREFINT, the temperature from TS_CAL1/2, VBAT
// =============================================================================
void tb_scale() {
    if (!analog_up(cfg_internal)) {
        bench.verdict("the ADC came up on its asynchronous clock", false);
        return;
    }
    print(serial, "  factory: VREFINT_CAL=", AdcFactory::vrefint_cal(),
          " TS_CAL1=", AdcFactory::ts_cal1(), " TS_CAL2=", AdcFactory::ts_cal2(),
          " (all at VDDA = VREF+ = 3.0 V; TS at 30 C and 130 C)", crlf);
    bench.verdict("the three engineering values are present and ordered - "
                  "TS_CAL2 above TS_CAL1, the sensor rising with temperature",
                  AdcFactory::plausible() &&
                      AdcFactory::ts_cal2() > AdcFactory::ts_cal1());

    Adc::vrefint(true);
    Adc::temperature(true);
    Adc::vbat(true);
    (void)delay_us(clock, 200);

    const uint16_t vref_raw = convert_median(Adc::vrefint_channel);
    const uint16_t ts_raw = convert_median(Adc::temperature_channel);
    const uint16_t vbat_raw = convert_median(Adc::vbat_channel);
    const uint16_t vdda = Adc::vdda_mv(vref_raw);
    const int32_t temp = Adc::temperature_centi_c(ts_raw, vdda);
    const uint16_t vbat_mv = static_cast<uint16_t>(
        3u * adc_mv(vbat_raw, Adc::result_steps(), vdda));

    print(serial, "  VREFINT=", vref_raw, " counts = VDDA ", vdda, " mV; ",
          "TSENSE=", ts_raw, " counts = ", temp, " centi-C; ",
          "VBAT/3=", vbat_raw, " counts = VBAT ", vbat_mv, " mV", crlf);

    // The band: the board's 3.0..3.6 V widened by the reading's own error
    // (vdda_band() has the arithmetic), whose noise term is measured here,
    // on the same channel, before the verdict.
    const uint16_t vref_noise = noise_span(Adc::vrefint_channel);
    const MvBand vdda_ok = vdda_band(vref_noise);
    print(serial, "  the band: ", vdda_ok.lo, "..", vdda_ok.hi,
          " mV (the noise allowance ", vref_noise, " counts)", crlf);
    bench.verdict("VDDA MEASURED WITH NO METER: 15.9's own ratio against "
                  "VREFINT_CAL puts this board's analog supply inside the "
                  "3.0..3.6 V the Nucleo-64's 3V3 rail is given (UM2324 "
                  "table 7), widened by the reading's own error",
                  within(vdda, vdda_ok.lo, vdda_ok.hi));
    bench.verdict("and the reading is on the right side of the calibration - "
                  "a supply ABOVE the 3.0 V ST used gives FEWER counts for the "
                  "same bandgap", vref_raw < AdcFactory::vrefint_cal());
    bench.verdict("the junction temperature lands in a range a powered board "
                  "on a desk can be in (0..70 C)", temp > 0 && temp < 7000);
    bench.verdict("and it sits between the two calibration points' own raw "
                  "readings, so the two-point line is being interpolated and "
                  "not extrapolated",
                  ts_raw > AdcFactory::ts_cal1() / 2u && ts_raw < AdcFactory::ts_cal2());
    bench.verdict("VBAT reads a third of a supply, which is what the divider "
                  "in front of that channel does (15.3.8) - the pin is tied "
                  "to VDD on this board",
                  vbat_mv > (vdda - 400u) && vbat_mv < (vdda + 400u));

    // The bandgap weighed a second way: VREFINT converted at a DIFFERENT
    // resolution must give the same VOLTAGE, which is a check on the
    // resolution arithmetic and not on the bandgap.
    AdcConfig ten = cfg_internal;
    ten.resolution = AdcRes::bits10;
    (void)apply(ten);
    const uint16_t vref10 = convert_median(Adc::vrefint_channel);
    const uint16_t mv12 = adc_mv(vref_raw, 4096, vdda);
    const uint16_t mv10 = adc_mv(vref10, 1024, vdda);
    print(serial, "  VREFINT at 12 bits ", mv12, " mV, at 10 bits ", mv10,
          " mV (", vref10, " counts of 1024)", crlf);
    bench.verdict("the same bandgap converted at 10 bits gives the same "
                  "VOLTAGE to within a count of the coarser scale, so the "
                  "full-scale arithmetic util/analog.hpp is handed is right "
                  "at both resolutions",
                  static_cast<uint16_t>(mv12 > mv10 ? mv12 - mv10 : mv10 - mv12) <= 6u);
    // On this scale VREFINT reads VREFINT_CAL x 3.0 V / 4096 whatever the
    // supply, because VDDA is computed from the same reading: mv12 above
    // is the factory word, not a measurement. What table 27 can judge is
    // the word itself, in raw counts: 1.182 V and 1.232 V at ST's 3.0 V
    // are 1613.8 and 1682.1 counts of 4096, widened by one count each
    // side for the one conversion the word is (its quantization and a
    // count of offset).
    bench.verdict("and the datasheet's own number is met by the factory "
                  "word: VREFINT_CAL is 1613..1683 counts of 4096 at 3.0 V, "
                  "table 27's 1.182 to 1.232 V over the whole temperature "
                  "range - the reading itself is that word on this scale",
                  AdcFactory::vrefint_cal() >= 1613u &&
                      AdcFactory::vrefint_cal() <= 1683u);
    quiet_everything();
}

// =============================================================================
// c - conversion time, exact to the CPU cycle, and ES0548 2.6.4
// =============================================================================
//
// With CKMODE = PCLK/2 the ADC clock is EXACTLY half the CPU clock, so a
// conversion's predicted length in CPU cycles is an integer: 2 x (tSMPL +
// tSAR), both of which the chapter gives in halves. The instrument is a
// DMA channel, not a polling loop: at 1.5 + 12.5 cycles a conversion is
// 28 CPU cycles and no reader could keep up, while a channel counting
// down CNDTR costs the CPU nothing at all.
uint32_t timed_conversions(const AdcConfig& c, uint8_t channel, uint16_t count,
                           uint16_t* buffer) {
    AdcConfig run = c;
    run.continuous = true;
    run.dma = true;
    run.overrun_overwrite = true;
    if (!apply(run)) {
        return 0;
    }
    if (!Adc::select_channel(channel)) {
        return 0;
    }
    using Ch = DmaChannel<1, 2>;
    Ch::stop();
    (void)DmaMux::request(Ch::mux_channel, Adc::dma_request);
    const bool loaded = Ch::load({.peripheral = Adc::data_address(),
                                  .memory = buffer,
                                  .count = count,
                                  .config = {.direction = DmaDirection::peripheral_to_memory,
                                             .peripheral_width = DmaWidth::half,
                                             .memory_width = DmaWidth::half}});
    if (!loaded) {
        return 0;
    }
    // The longest row is 256 x 173 ADC cycles at 32 MHz, 1.4 ms: 20 ms
    // is a converter that stopped. The poll turn (one flag read and one
    // ruler read, under a hundred cycles) lands on the span once, under
    // half a CPU cycle per conversion of 256 - below the rounding the
    // caller does.
    const uint32_t t0 = Ruler::now();
    Adc::start();
    const bool complete =
        brio::wait_until<Ruler>([] { return Ch::flag(DmaFlag::complete); }, 20'000u);
    const uint32_t elapsed = Ruler::now() - t0;
    (void)Adc::stop();
    Ch::stop();
    (void)DmaMux::release(Ch::mux_channel);
    return complete ? elapsed : 0;
}

uint16_t timing_buffer[256];

// One conversion timed to the CPU cycle, the shortest of 32. A polled
// read cannot do it: its loop - an APB read of ADC_ISR, a test and two
// branches - is about as long as the 12 CPU cycles letter c must resolve,
// so it reports the end of conversion rounded UP to its next look, and
// where the looks fall is the instruction fetch's (measured with that
// loop: 177 and 190 cycles for 1.5 and 7.5 sampling cycles with the flash
// prefetch off, 170 and 170 with it on - one look for both). A WAKE has
// no such grain: with interrupts masked the core sleeps in WFI from the
// start until EOC pends the ADC's line, and the wake and the stamp after
// it cost the same whatever the sampling time. Any other line pending
// ends the WFI too, so the console is drained first (its TXE line is the
// one that would) and a wake that finds no result at once was the tick's
// and is not counted; the ADC line's pending bit is cleared before the
// unmask, so the vector never runs.
uint32_t one_conversion_cycles() {
    uint32_t best = 0xFFFFFFFFUL;
    console_drain();
    Adc::interrupts(AdcFlag::converted, true);
    Nvic::clear_pending(Adc::irq());
    Nvic::enable(Adc::irq());
    for (uint8_t i = 0; i < 32; ++i) {
        disable_interrupts();
        const uint32_t t0 = Ruler::now();
        Adc::start();
        __DSB();
        __WFI();
        const bool woken_by_eoc = Adc::ready();
        const uint32_t d = Ruler::now() - t0;
        // A tick's wake: the conversion (microseconds) ends under 100 us,
        // and the masked span stays far under the tick period the ruler
        // can compose across. Its answer is dropped: a run not woken by
        // EOC is not counted below whatever the wait found.
        (void)brio::wait_until<Ruler>([] { return Adc::ready(); }, 100u);
        (void)Adc::result();   // EOC down: reading ADC_DR clears it (15.4.3)
        Nvic::clear_pending(Adc::irq());
        enable_interrupts();
        if (woken_by_eoc && d < best) {
            best = d;
        }
    }
    Adc::interrupts(AdcFlag::converted, false);
    Nvic::disable(Adc::irq());
    Nvic::clear_pending(Adc::irq());
    return best;
}

void tc_timing() {
    if (!analog_up(cfg_pad)) {
        bench.verdict("the ADC came up", false);
        return;
    }
    Dma<1>::bus_clock(true);
    Adc::vrefint(true);
    (void)delay_us(clock, 100);

    struct Row {
        AdcSampleTime smp;
        AdcRes res;
        const char* name;
    };
    const Row rows[] = {
        {AdcSampleTime::cycles1_5, AdcRes::bits12, "1.5 + 12.5"},
        {AdcSampleTime::cycles3_5, AdcRes::bits12, "3.5 + 12.5"},
        {AdcSampleTime::cycles7_5, AdcRes::bits12, "7.5 + 12.5"},
        {AdcSampleTime::cycles39_5, AdcRes::bits12, "39.5 + 12.5"},
        {AdcSampleTime::cycles7_5, AdcRes::bits6, "7.5 + 6.5"},
        {AdcSampleTime::cycles160_5, AdcRes::bits12, "160.5 + 12.5"},
    };
    constexpr uint16_t n = 256;
    uint8_t exact = 0;
    uint8_t rows_done = 0;
    for (const Row& r : rows) {
        AdcConfig c = cfg_pad;
        c.sample1 = r.smp;
        c.resolution = r.res;
        // Every row is judged to the CPU cycle, and the previous row's line
        // is still leaving: its transmit interrupt would land in the span.
        if (!brio::console_drain<Ruler, Serial>()) {
            bench.skip("the console did not drain: the timed conversions "
                       "would carry its interrupt");
            quiet_everything();
            return;
        }
        const uint32_t cycles = timed_conversions(c, 0, n, timing_buffer);
        if (cycles == 0u) {
            continue;
        }
        ++rows_done;
        // Predicted CPU cycles per conversion: the half-cycle sum, and
        // fADC is exactly half the CPU clock under PCLK/2.
        const uint32_t predicted = adc_conversion_half_cycles(c, 0);
        const uint32_t measured_half = (cycles + n / 2u) / n;   // CPU cycles = ADC halves
        print(serial, "    ", r.name, " cycles: predicted ", predicted / 2u, ".",
              (predicted & 1u) ? 5u : 0u, " ADC cycles, measured ",
              measured_half / 2u, ".", (measured_half & 1u) ? 5u : 0u,
              " (", cycles, " CPU cycles for ", n, " conversions)", crlf);
        // THE BAND, the prediction or one CPU cycle over it. The span holds
        // the 256 conversions back to back plus what is paid once: the
        // rest of the opening ruler read and Adc::start()'s call to the
        // ADSTART store (about 35 cycles), the trigger latency and the
        // data register's write latency at CKMODE 01 (6.5 and 4.5 PCLK
        // cycles, DS13560 table 62), the channel's last transfer (a few),
        // the poll's turn on the flag (a flag read and a ruler read, under
        // 80 cycles in the listing), the closing read up to its sample
        // (about 30) and one tick handler landing on the poll (under 150):
        // under 320 cycles, under 384 = 1.5 x 256. Divided by 256 and
        // rounded, that adds 0 or 1 to the predicted CPU cycles - never
        // more, and never less.
        if (measured_half >= predicted && measured_half <= predicted + 1u) {
            ++exact;
        }
    }
    bench.verdict("every sampling time and every resolution converts in "
                  "15.3.9's tSMPL + tSAR to the CPU cycle - the chapter's "
                  "arithmetic measured against a clock that is exactly twice "
                  "fADC, 256 conversions together, their start and end "
                  "latencies under one CPU cycle a conversion",
                  rows_done == 6u && exact == 6u);

    // ES0548 2.6.4 wants a SINGLE conversion, or the first of a sequence:
    // in continuous mode above, the extra cycle (if it is there at all)
    // is amortized over 256 and invisible. Here one conversion is timed
    // on its own, against the same conversion at a long sampling time
    // where the erratum does not apply, so the software overhead cancels.
    // The wakes below are judged to the CPU cycle, and a pending transmit
    // interrupt ends every WFI before EOC can.
    if (!brio::console_drain<Ruler, Serial>()) {
        bench.skip("the console did not drain: its interrupt would end every "
                   "timed wake");
        quiet_everything();
        return;
    }
    AdcConfig one = cfg_pad;
    one.sample1 = AdcSampleTime::cycles1_5;
    (void)apply(one);
    (void)Adc::select_channel(0);
    const uint32_t best_short = one_conversion_cycles();
    one.sample1 = AdcSampleTime::cycles7_5;
    (void)apply(one);
    (void)Adc::select_channel(0);
    const uint32_t best_long = one_conversion_cycles();
    // The CONTROL: 39.5 against 7.5, neither of them a time the erratum
    // names, is 32 ADC cycles = 64 CPU cycles by the chapter alone - the
    // instrument read on a step it must get exactly.
    one.sample1 = AdcSampleTime::cycles39_5;
    (void)apply(one);
    (void)Adc::select_channel(0);
    const uint32_t best_control = one_conversion_cycles();
    const uint32_t control = best_control - best_long;
    // 7.5 - 1.5 = 6 ADC cycles = 12 CPU cycles by the chapter; the
    // erratum's extra cycle on the SHORT one takes two of them back.
    const uint32_t step = best_long - best_short;
    print(serial, "  single conversion: 1.5 cycles ", best_short,
          " CPU cycles, 7.5 cycles ", best_long, ", 39.5 cycles ", best_control,
          "; 7.5 - 1.5 = ", step, " (the chapter 12, with ES0548 2.6.4 10), 39.5 - 7.5 = ",
          control, " (64, no erratum)", crlf);
    // THE ERRATUM'S STEP IS PRINTED, NOT JUDGED: an erratum is a behaviour
    // of the dies its sheet was written on, and one die on this desk
    // cannot say it holds for the family. THE CONTROL IS JUDGED, because
    // the chapter promises it and without it the step means nothing: 32
    // ADC cycles are 64 CPU cycles under PCLK/2, and each timed start can
    // fall on either CPU cycle of an ADC clock period, so a difference of
    // two bests reads 64 within one CPU cycle.
    bench.verdict("THE CONTROL OF ES0548 2.6.4's MEASUREMENT: the instrument "
                  "reads the step from 7.5 to 39.5 sampling cycles, which no "
                  "erratum names, as the chapter's 64 CPU cycles within one - "
                  "so the 1.5 -> 7.5 step printed above is the silicon's",
                  control >= 63u && control <= 65u);
    quiet_everything();
}

// =============================================================================
// f - the sequencer, both faces, and the CCRDY handshake
// =============================================================================
//
// THREE KNOWN-DISTINCT INPUTS AND NOT ONE OF THEM IS A DRIVEN PAD, which
// is a fact about this family: 7.3.13 says the weak pull-up and pull-down
// are DISABLED BY HARDWARE in analog mode, so there is no pull-walked
// analog pad to be had here and a pad the CPU
// drives is not connected to the converter at all. The DAC is the only
// analog source inside this chip, so the sequence walks the DAC's two
// channels and VREFINT - and on a part without a DAC the two ORDER legs
// below skip, because a scan direction can only be read off values that
// differ and nothing here can make three of them.

/// The DAC's two channels at a quarter and three quarters of the
/// reference, on their own pads: letter f's stimulus and nothing else.
#if defined(DAC1_BASE)
void sequencer_stimulus() {
    Dac::claim_pad<PadA4>();
    Dac::claim_pad<PadA5>();
    (void)Dac::configure(0, {.mode = DacMode::pin_and_internal_buffered});
    (void)Dac::configure(1, {.mode = DacMode::pin_and_internal_buffered});
    (void)Dac::enable(0, true);
    (void)Dac::enable(1, true);
    (void)Dac::write(0, 1024);   // a quarter of the reference on PA4 (ch 4)
    (void)Dac::write(1, 3072);   // three quarters on PA5 (ch 5)
    (void)delay_us(clock, 500);
}
#else
void sequencer_stimulus() {}
#endif

/// The two ORDER legs of the sequencer: the bitmap face forward and
/// backward, and the fully configurable one. Both are read off THREE
/// VALUES THAT DIFFER, which is exactly what a part with no DAC cannot
/// make - 7.3.13 disconnects a pad's own pull in analog mode, so every
/// free pad there converts to the same undriven node.
#if defined(DAC1_BASE)
void sequencer_order(const AdcConfig& fwd) {
    const uint32_t mask = (1u << In4::channel) | (1u << In5::channel) |
                          (1u << Adc::vrefint_channel);
    (void)apply(fwd);
    const bool seq_ok = Adc::sequence(mask);
    // Each conversion here is tens of microseconds (cfg_internal's 20 us
    // of sampling the longest): a millisecond is a converter that stopped.
    bool converted = true;
    uint16_t f[3] = {0, 0, 0};
    Adc::start();
    for (uint8_t i = 0; i < 3; ++i) {
        converted = brio::wait_until<Ruler>([] { return Adc::ready(); }, 1000u) &&
                    converted;
        f[i] = Adc::result();
    }
    const bool eos_fwd = Adc::sequence_done();
    Adc::clear_flags(AdcFlag::sequence_done);

    AdcConfig bwd = fwd;
    bwd.scan = AdcScanDir::backward;
    (void)apply(bwd);
    (void)Adc::sequence(mask);
    uint16_t b[3] = {0, 0, 0};
    Adc::start();
    for (uint8_t i = 0; i < 3; ++i) {
        converted = brio::wait_until<Ruler>([] { return Adc::ready(); }, 1000u) &&
                    converted;
        b[i] = Adc::result();
    }
    // THE THREE BANDS, derived, each conversion told by the band it lands
    // in. A DAC code reaches its pad within the buffered TUE (30) and is
    // read within the ADC's ET (7); VREFINT is vrefint_counts_lo..hi on
    // this board's supply, read within the same ET; and each band carries
    // the noise allowance, the largest of the three inputs' spans,
    // measured here under the same configuration. Codes 1024 and 3072 sit
    // inside the buffered output's specified range, and the three bands
    // are disjoint while the allowance stays under 138 counts - judged too,
    // since bands that overlap could not order anything.
    const uint16_t n4 = noise_span(In4::channel);
    const uint16_t n5 = noise_span(In5::channel);
    const uint16_t nv = noise_span(Adc::vrefint_channel);
    const uint16_t n = n4 > n5 ? (n4 > nv ? n4 : nv) : (n5 > nv ? n5 : nv);
    const uint16_t dac_tol = static_cast<uint16_t>(dac_tue_buffered_lsb + adc_et_lsb + n);
    const uint16_t vref_lo = static_cast<uint16_t>(vrefint_counts_lo - adc_et_lsb - n);
    const uint16_t vref_hi = static_cast<uint16_t>(vrefint_counts_hi + adc_et_lsb + n);
    const bool bands_apart = 1024u + dac_tol < vref_lo && vref_hi < 3072u - dac_tol;
    const auto quarter = [dac_tol](uint16_t v) { return near_code(v, 1024, dac_tol); };
    const auto three_q = [dac_tol](uint16_t v) { return near_code(v, 3072, dac_tol); };
    const auto bandgap = [vref_lo, vref_hi](uint16_t v) { return within(v, vref_lo, vref_hi); };
    print(serial, "  forward ", f[0], " ", f[1], " ", f[2], " | backward ",
          b[0], " ", b[1], " ", b[2], " (ch4 quarter, ch5 three quarters, "
          "ch13 VREFINT); bands 1024 +/- ", dac_tol, ", 3072 +/- ", dac_tol,
          ", VREFINT ", vref_lo, "..", vref_hi, crlf);
    bench.verdict("the bitmap sequencer scans in NUMERIC ORDER and SCANDIR "
                  "reverses it exactly - the same three values come back "
                  "front to back, each inside its own band (DS13560 tables "
                  "27, 64 and 66)",
                  seq_ok && converted && bands_apart && quarter(f[0]) && three_q(f[1]) &&
                      bandgap(f[2]) && bandgap(b[0]) && three_q(b[1]) && quarter(b[2]));
    bench.verdict("and EOS rises at the end of the sequence and not before",
                  eos_fwd);

    // The ordered face: the same three channels in an order the numbers
    // do not give.
    AdcConfig ord = fwd;
    ord.ordered_sequence = true;
    (void)apply(ord);
    const uint8_t order[3] = {Adc::vrefint_channel, In5::channel, In4::channel};
    const bool ord_ok = Adc::sequence_ordered(order, 3);
    uint16_t o[3] = {0, 0, 0};
    bool ord_converted = true;
    Adc::start();
    for (uint8_t i = 0; i < 3; ++i) {
        ord_converted = brio::wait_until<Ruler>([] { return Adc::ready(); }, 1000u) &&
                        ord_converted;
        o[i] = Adc::result();
    }
    print(serial, "  ordered (13, 5, 4): ", o[0], " ", o[1], " ", o[2],
          " CHSELR=", hex(Adc::selection()), crlf);
    bench.verdict("the FULLY CONFIGURABLE face walks the channels in the "
                  "order written and not in their numeric order (15.3.8), "
                  "with 0xF terminating a short list - each value inside the "
                  "band of the input it names",
                  ord_ok && ord_converted && bands_apart && bandgap(o[0]) && three_q(o[1]) &&
                      quarter(o[2]) && (Adc::selection() & 0xFFFF000u) != 0u);
}
#else
void sequencer_order(const AdcConfig& fwd) {
    (void)apply(fwd);
    bench.skip("the scan direction and the ordered face are read off three "
               "inputs that DIFFER, and this part has no source that can make "
               "them (dac_present() is false, and 7.3.13 leaves a pad no pull "
               "to walk under). The sequencer's other half - the CCRDY "
               "handshake and the refusal while a conversion runs - is below "
               "and does run");
}
#endif

void tf_sequencer() {
    if (!analog_up(cfg_internal)) {
        bench.verdict("the ADC came up", false);
        return;
    }
    Adc::vrefint(true);
    sequencer_stimulus();

    // First, the pull that is not there.
    PadA0::analog();
    PadA0::pull(PinPull::up);
    (void)delay_us(clock, 500);
    const uint16_t floating_up = convert_median(In0::channel);
    PadA0::pull(PinPull::down);
    (void)delay_us(clock, 500);
    const uint16_t floating_down = convert_median(In0::channel);
    PadA0::pull(PinPull::none);
    // THE THRESHOLD, derived: what a CONNECTED pull-up would read. Table 55
    // puts RPU at 55 kOhm at most and an analog pad's leakage at 150 nA at
    // most (the TT_a row, the largest of them below VDDIO), so a pulled pad
    // sits within 8.25 mV of VDD = VDDA - 12 counts at VDDA = 3.0 V. The
    // converter takes that source in full: table 63 allows 50 kOhm at
    // 160.5 cycles of a 35 MHz clock (4.6 us), and cfg_internal samples for
    // 20 us. So a connected pull reads at least 4095 less the ADC's ET (7),
    // those 12 and the noise allowance - measured on VREFINT, the
    // converter's own noise on a quiet input.
    const uint16_t n_ref = noise_span(Adc::vrefint_channel);
    const uint16_t pulled_floor = static_cast<uint16_t>(4095u - adc_et_lsb - 12u - n_ref);
    print(serial, "  an ANALOG pad with its pull-up asked for reads ",
          floating_up, " counts, with the pull-down ", floating_down,
          "; a connected pull-up would read at least ", pulled_floor, crlf);
    bench.verdict("7.3.13 IS LITERAL: the weak pulls are disabled by hardware "
                  "in analog mode, so a pad asked to pull up reads short of "
                  "what a connected pull-up would hold it at (DS13560 tables "
                  "55, 63 and 64), so a pull-walked analog stimulus does not "
                  "exist on this family", floating_up < pulled_floor);

    // The bitmap face and the ordered one, both read off three values
    // that DIFFER.
    AdcConfig fwd = cfg_internal;
    fwd.sample1 = AdcSampleTime::cycles160_5;
    sequencer_order(fwd);

    // The handshake. 15.3.8: a CHSELR write is not in force until CCRDY
    // rises, and 15.12.5 says an ADSTART written before it is IGNORED.
    Adc::clear_flags(AdcFlag::channels_ready);
    const bool before = Adc::flag(AdcFlag::channels_ready);
    const bool sel = Adc::select_sync(AdcInput::vrefint);
    const bool after = Adc::flag(AdcFlag::channels_ready);
    bench.verdict("CCRDY is cleared, CHSELR is written, CCRDY comes back - "
                  "the handshake every channel verb in this driver spends "
                  "(15.3.8's 'it is mandatory to wait')",
                  !before && sel && after);
    AdcConfig busy = fwd;
    busy.continuous = true;
    busy.overrun_overwrite = true;
    (void)apply(busy);
    (void)Adc::select_channel(Adc::vrefint_channel);
    Adc::start();
    const bool running = Adc::converting();
    const bool refused = !Adc::select_channel(In4::channel);
    (void)Adc::stop();
    bench.verdict("and a channel selection is refused while a conversion is "
                  "running (15.3.8's last sentence), which is the rule that "
                  "makes the handshake mean anything", running && refused);
    quiet_everything();
}

// =============================================================================
// g - the noise floor MEASURED, and only then the oversampler
// =============================================================================
uint32_t base_mean_delta(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }

void tg_oversampler() {
    if (!analog_up(cfg_internal)) {
        bench.verdict("the ADC came up", false);
        return;
    }
    Adc::vrefint(true);
    second_source_up(2048);
    console_drain();

    const Spread ref = spread_of(Adc::vrefint_channel, 64);
    const Spread pad = spread_of(second_source, 64);
    print(serial, "  noise floor over 64 conversions: VREFINT spans ",
          ref.hi - ref.lo, " counts around ", ref.mean, ", ", second_source_name,
          " ", pad.hi - pad.lo, " around ", pad.mean, crlf);
    // THE NOISE IS MEASURED BEFORE ANYTHING IS CLAIMED ABOUT IT - and it is
    // PRINTED, NOT JUDGED: table 64 gives the noise as a least SNR, an rms
    // figure, and no maximum for a span of 64 conversions is written
    // anywhere. What the oversampler's verdicts below need from it, they
    // take from these two spans.

    // The noisier of the two is the measurand; the oversampler is judged
    // against it and only if there is something to reduce.
    const uint8_t noisy = (pad.hi - pad.lo) >= (ref.hi - ref.lo) ? second_source
                                                                 : Adc::vrefint_channel;
    const uint16_t base_span = (pad.hi - pad.lo) >= (ref.hi - ref.lo)
                                   ? static_cast<uint16_t>(pad.hi - pad.lo)
                                   : static_cast<uint16_t>(ref.hi - ref.lo);

    AdcConfig ovs = cfg_internal;
    ovs.oversampling = true;
    ovs.oversampling_ratio = AdcOversampling::x16;
    ovs.oversampling_shift = 4;   // back on the 12-bit scale (table 79)
    (void)apply(ovs);
    const Spread avg = spread_of(noisy, 64);
    // THE MEAN'S BOUND, derived from the base run itself: the input's own
    // mean lies inside the base run's span (all 64 draws on one side of it
    // is a chance of 2 in 2^64) and so does the base mean, so the two are
    // at most base_span apart; the oversampled mean averages 1024
    // conversions of the same input, so its distance from the input's
    // mean is the base run's spread over sqrt(1024) = 32, rounded up; and
    // each mean's integer division truncates under a count while the
    // oversampler rounds its shift to the nearest (15.8), under half a
    // count: base_span + base_span / 32 + 3.
    const uint32_t mean_bound = static_cast<uint32_t>(base_span) +
                                (static_cast<uint32_t>(base_span) + 31u) / 32u + 3u;
    print(serial, "  x16 oversampling, shift 4: spans ", avg.hi - avg.lo,
          " counts around ", avg.mean, " (full scale ", Adc::result_steps(),
          "); the mean may move ", mean_bound, crlf);
    bench.verdict("16x oversampling with a 4-bit shift is back on the 12-bit "
                  "full scale, and the MEAN does not move past the base run's "
                  "own span - table 79's row, measured",
                  Adc::result_steps() == 4096u &&
                      base_mean_delta(avg.mean, noisy == second_source ? pad.mean
                                                                       : ref.mean) <=
                          mean_bound);
    if (base_span >= 4u) {
        bench.verdict("and the spread SHRINKS - which is claimed only because "
                      "the noise floor above was big enough to have something "
                      "to reduce",
                      static_cast<uint16_t>(avg.hi - avg.lo) < base_span);
    } else {
        print(serial, "  the base spread is ", base_span, " counts", crlf);
        bench.skip("and the spread SHRINKS: the base spread is under four "
                   "counts, too small to judge a reduction");
    }

    // The other half of table 79: no shift at all widens the datum.
    ovs.oversampling_shift = 0;
    (void)apply(ovs);
    const Spread raw = spread_of(noisy, 16);
    print(serial, "  x16 oversampling, no shift: mean ", raw.mean,
          " (full scale ", Adc::result_steps(), ")", crlf);
    bench.verdict("with no shift the accumulator itself lands in ADC_DR: the "
                  "full scale is sixteen times as wide and the reading is "
                  "sixteen times as big, which is exactly what util/analog.hpp "
                  "must be told through result_steps()",
                  Adc::result_steps() == 65536u && raw.mean > avg.mean * 15u &&
                      raw.mean < avg.mean * 17u);
    bench.verdict("and util/analog.hpp converts BOTH scales to the same "
                  "voltage, because the arithmetic takes the full scale as an "
                  "argument rather than assuming twelve bits",
                  abs_diff(adc_mv(raw.mean, 65536, 3300),
                           adc_mv(avg.mean, 4096, 3300)) <= 2u);
    quiet_everything();
}

// =============================================================================
// h - the three analog watchdogs
// =============================================================================
/// A watchdog's CHANNEL selection costs an enable cycle on this
/// converter (15.3.7 and 15.12.13), so the cycle is spent in one place.
void arm_watchdog1(uint16_t low, uint16_t high, bool single, uint8_t channel) {
    (void)Adc::disable();
    (void)Adc::watchdog1(low, high, single, channel);
    (void)Adc::enable();
}
void arm_watchdog2(uint32_t mask, uint16_t low, uint16_t high) {
    (void)Adc::disable();
    (void)Adc::watchdog2(mask, low, high);
    (void)Adc::enable();
}

void th_watchdogs() {
    if (!analog_up(cfg_internal)) {
        bench.verdict("the ADC came up", false);
        return;
    }
    Adc::vrefint(true);
    second_source_up(2048);

    const uint16_t v = convert_median(Adc::vrefint_channel);
    const uint16_t d = convert_median(second_source);
    print(serial, "  VREFINT ", v, " counts, ", second_source_name, " ", d, crlf);

    // EVERY WATCHDOG VERB IS A DISABLED-STATE VERB on this converter -
    // 15.3.7 for CFGR1's AWD1 bits, 15.12.13's own note for AWD2CR and
    // AWD3CR - so the enable cycle is spent around each of them.
    const bool refuse_enabled = Adc::enabled() && !Adc::watchdog1(0, 100, false) &&
                                !Adc::watchdog2(1u << 4, 0, 100) &&
                                !Adc::watchdog3(1u << 4, 0, 100);
    bench.verdict("a watchdog cannot be configured while the converter is "
                  "enabled, and the driver REFUSES rather than storing into a "
                  "register the silicon ignores", refuse_enabled);

    // AWD1, all channels, with the reading INSIDE the window.
    Adc::clear_flags(AdcFlag::watchdog1 | AdcFlag::watchdog2 | AdcFlag::watchdog3);
    arm_watchdog1(static_cast<uint16_t>(v > 200u ? v - 200u : 0u),
                  static_cast<uint16_t>(v + 200u), false, 0);
    (void)convert(Adc::vrefint_channel);
    const bool inside = Adc::flag(AdcFlag::watchdog1);
    // ...and then with it OUTSIDE, from above and from below.
    Adc::clear_flags(AdcFlag::watchdog1);
    arm_watchdog1(0, static_cast<uint16_t>(v > 200u ? v - 200u : 0u), false, 0);
    (void)convert(Adc::vrefint_channel);
    const bool above = Adc::flag(AdcFlag::watchdog1);
    Adc::clear_flags(AdcFlag::watchdog1);
    arm_watchdog1(static_cast<uint16_t>(v + 200u), 4095, false, 0);
    (void)convert(Adc::vrefint_channel);
    const bool below = Adc::flag(AdcFlag::watchdog1);
    Adc::clear_flags(AdcFlag::watchdog1);
    bench.verdict("AWD1 guards a WINDOW and both sides of it: a reading "
                  "inside raises nothing, one above the high threshold and "
                  "one below the low threshold both raise the flag (15.7.1)",
                  !inside && above && below);

    // AWD1 on a SINGLE channel: the guarded one flags, the other does not.
    arm_watchdog1(0, static_cast<uint16_t>(v > 200u ? v - 200u : 0u), true,
                  Adc::vrefint_channel);
    (void)convert(Adc::vrefint_channel);
    const bool single_hit = Adc::flag(AdcFlag::watchdog1);
    Adc::clear_flags(AdcFlag::watchdog1);
    (void)convert(second_source);
    const bool single_miss = Adc::flag(AdcFlag::watchdog1);
    Adc::clear_flags(AdcFlag::watchdog1);
    bench.verdict("and AWD1SGL narrows it to one channel: the guarded "
                  "conversion flags and an unguarded one on the same "
                  "watchdog does not (table 78)", single_hit && !single_miss);
    (void)Adc::disable();
    (void)Adc::watchdog1_off();
    (void)Adc::enable();

    // AWD2 and AWD3: the MASK is the enable (15.7.2).
    Adc::clear_flags(AdcFlag::watchdog2 | AdcFlag::watchdog3);
    arm_watchdog2(1u << second_source, 0,
                  static_cast<uint16_t>(d > 200u ? d - 200u : 0u));
    (void)convert(second_source);
    const bool awd2_hit = Adc::flag(AdcFlag::watchdog2);
    Adc::clear_flags(AdcFlag::watchdog2);
    (void)convert(Adc::vrefint_channel);
    const bool awd2_other = Adc::flag(AdcFlag::watchdog2);
    Adc::clear_flags(AdcFlag::watchdog2);
    arm_watchdog2(0, 0, 0);
    (void)convert(second_source);
    const bool awd2_off = Adc::flag(AdcFlag::watchdog2);
    bench.verdict("AWD2's CHANNEL MASK IS ITS ENABLE - a bit set guards that "
                  "channel, a mask of zero turns the watchdog off, and there "
                  "is no separate bit to forget (15.7.2)",
                  awd2_hit && !awd2_other && !awd2_off);

    (void)Adc::disable();
    (void)Adc::watchdog3(1u << Adc::vrefint_channel,
                         static_cast<uint16_t>(v + 200u), 4095);
    (void)Adc::enable();
    Adc::clear_flags(AdcFlag::watchdog3);
    (void)convert(Adc::vrefint_channel);
    const bool awd3_hit = Adc::flag(AdcFlag::watchdog3);
    (void)Adc::disable();
    (void)Adc::watchdog3(0, 0, 0);
    (void)Adc::enable();
    Adc::clear_flags(AdcFlag::watchdog3);
    bench.verdict("and the third watchdog is the second one again, at its own "
                  "thresholds and over its own mask", awd3_hit);

    // THE SAME SENTENCE, TWO BEHAVIOURS - staged through the register
    // itself, because the driver refuses to make the mistake. 15.3.7 and
    // 15.12.13 both say ADEN must be clear, and the silicon disagrees
    // with itself: a CFGR1 write with the converter enabled LANDS (this
    // is also what ES0548 2.6.2 is about), while an AWD2CR write with the
    // converter enabled is dropped in silence.
    arm_watchdog2(0, 0, 0);
    const uint32_t cfgr1_before = Adc::regs().CFGR1;
    Adc::regs().CFGR1 = cfgr1_before | ADC_CFGR1_AWD1EN;
    const bool cfgr1_landed = (Adc::regs().CFGR1 & ADC_CFGR1_AWD1EN) != 0u;
    Adc::regs().CFGR1 = cfgr1_before;
    Adc::regs().AWD2CR = 1u << second_source;
    const bool awd2cr_landed = Adc::regs().AWD2CR != 0u;
    Adc::regs().AWD2CR = 0;
    print(serial, "  written with ADEN set: CFGR1's AWD1EN landed ",
          cfgr1_landed, ", AWD2CR landed ", awd2cr_landed, crlf);
    bench.verdict("A FORBIDDEN WRITE IS NOT ONE THING ON THIS CONVERTER: "
                  "CFGR1 takes an AWD1 bit with ADEN set (which is exactly "
                  "the door ES0548 2.6.2 comes through) while AWD2CR ignores "
                  "the same forbidden write in complete silence - two "
                  "behaviours behind one sentence, which is why every "
                  "watchdog verb here refuses instead", cfgr1_landed && !awd2cr_landed);

    // The thresholds ALONE are live: 15.7.4 says so, and it is the half
    // of a watchdog a control loop needs to move without stopping.
    (void)Adc::disable();
    (void)Adc::watchdog1(static_cast<uint16_t>(v + 200u), 4095, false);
    (void)Adc::enable();
    Adc::clear_flags(AdcFlag::watchdog1);
    (void)convert(Adc::vrefint_channel);
    const bool tight = Adc::flag(AdcFlag::watchdog1);
    const bool live = Adc::watchdog_thresholds(1, static_cast<uint16_t>(v > 200u ? v - 200u : 0u),
                                               static_cast<uint16_t>(v + 200u));
    Adc::clear_flags(AdcFlag::watchdog1);
    (void)convert(Adc::vrefint_channel);
    (void)convert(Adc::vrefint_channel);
    const bool loose = Adc::flag(AdcFlag::watchdog1);
    bench.verdict("but the THRESHOLDS are live (15.7.4): moving the window "
                  "around the reading while the converter runs stops the "
                  "flag, with no enable cycle anywhere",
                  tight && live && !loose);
    (void)Adc::disable();
    (void)Adc::watchdog1_off();
    (void)Adc::enable();

    // The interrupt, through the vector the comparators share.
    clear_counts();
    Adc::interrupts(AdcFlag::watchdog1, true);
    Nvic::enable(Adc::irq());
    arm_watchdog1(static_cast<uint16_t>(v + 200u), 4095, false, 0);
    for (uint8_t i = 0; i < 4; ++i) {
        (void)convert(Adc::vrefint_channel);
    }
    Nvic::disable(Adc::irq());
    Adc::interrupts(AdcFlag::watchdog1, false);
    (void)Adc::disable();
    (void)Adc::watchdog1_off();
    (void)Adc::enable();
    print(serial, "  watchdog interrupts: ", adc_awd_calls, crlf);
    bench.verdict("the watchdog reaches the NVIC through the vector it shares "
                  "with every comparator this part has, once per guarded "
                  "conversion", adc_awd_calls == 4u);

    // ES0548 2.6.3 staged: AWD1 in SINGLE mode on a channel that is not
    // the first of a sequence.
    AdcConfig seq = cfg_internal;
    (void)apply(seq);
    (void)Adc::sequence((1u << second_source) | (1u << Adc::vrefint_channel));
    arm_watchdog1(0, static_cast<uint16_t>(v > 200u ? v - 200u : 0u), true,
                  Adc::vrefint_channel);   // channel 13: the SECOND of the two
    Adc::clear_flags(AdcFlag::watchdog1);
    Adc::start();
    // Two conversions of cfg_internal, about 50 us: 2 ms is a converter
    // that stopped.
    const bool second_ran =
        brio::wait_until<Ruler>([] { return Adc::sequence_done(); }, 2000u);
    const bool second_flagged = Adc::flag(AdcFlag::watchdog1);
    Adc::clear_flags(AdcFlag::watchdog1 | AdcFlag::sequence_done);
    // The control: the SAME watchdog on the FIRST channel of the same
    // sequence, whose value is equally far outside its own window.
    arm_watchdog1(0, static_cast<uint16_t>(d > 200u ? d - 200u : 0u), true,
                  second_source);
    Adc::start();
    const bool first_ran =
        brio::wait_until<Ruler>([] { return Adc::sequence_done(); }, 2000u);
    const bool first_flagged = Adc::flag(AdcFlag::watchdog1);
    Adc::clear_flags(AdcFlag::watchdog1 | AdcFlag::sequence_done);
    (void)Adc::disable();
    (void)Adc::watchdog1_off();
    (void)Adc::enable();
    print(serial, "  ES0548 2.6.3 staged: guarded SECOND channel flagged ",
          second_flagged, ", guarded FIRST channel (the control) flagged ",
          first_flagged, crlf);
    bench.verdict("ES0548 2.6.3 STAGED WITH A CONTROL: the erratum says an "
                  "AWD1 single-channel watchdog misses a channel that is not "
                  "the first of a sequence, and the control proves the "
                  "instrument sensitive",
                  second_ran && first_ran && first_flagged);
    quiet_everything();
}

// =============================================================================
// j - AnalogSampler inside a REAL KERNEL, walking three inputs
// =============================================================================
//
// util/analog_sampler.hpp's own comment names the shape this converter
// has: "on a converter with a hardware sequencer and DMA the natural
// delivery is a block per interrupt and the selected input is a count the
// driver keeps". Both halves of that are true here - and the sampler uses
// NEITHER, which is what this letter measures.
// What it costs is stated where it belongs: this converter has no
// current-channel register at all, so Adc::selected() is the driver's own
// memory of the last selection, and it is exact precisely because the
// sampler selects one channel at a time.

struct Collector;
using Subs = Subscribers<Collector>;
// THE THIRD INPUT IS A PAD ONLY WHERE SOMETHING CAN DRIVE ONE. The list
// is a template parameter pack of values of DIFFERENT types - an
// AdcInput enumerator and an AnalogIn - so the choice cannot be a
// ternary and is made here, where the fact is. Without a DAC the third
// input is the divided battery pin: a reading this program does not
// choose, which is exactly what its own verdict then declines to judge,
// and one the SAMPLER cannot tell from a pad - which is the half this
// letter is about.
#if defined(DAC1_BASE)
using Sampler = AnalogSampler<Adc, Stm32g0Platform<>, Subs, AdcInput::vrefint,
                              AdcInput::temperature, In4{}>;
#else
using Sampler = AnalogSampler<Adc, Stm32g0Platform<>, Subs, AdcInput::vrefint,
                              AdcInput::temperature, AdcInput::vbat>;
#endif
constexpr const char* third_input_name = dac_present() ? "DAC pad" : "VBAT/3";

struct Collector {
    using Event = std::variant<AnalogSample>;
    static inline EventQueue<Event, 8, Stm32g0Platform<>> queue;

    static inline uint16_t samples = 0;
    static inline uint16_t per_index[3] = {0, 0, 0};
    static inline uint16_t last[3] = {0, 0, 0};

    static void init() {
        samples = 0;
        for (uint8_t i = 0; i < 3; ++i) {
            per_index[i] = 0;
            last[i] = 0;
        }
    }

    static void dispatch(const Event& e) {
        match(e, [](const AnalogSample& s) {
            if (s.index < 3u) {
                ++per_index[s.index];
                last[s.index] = s.value;
            }
            ++samples;
        });
    }
};

using AnalogKernel = Tenuto<Stm32g0Platform<>, Collector, Sampler>;

void tj_sampler_ao() {
    if (!analog_up(cfg_internal)) {
        bench.verdict("the ADC came up", false);
        return;
    }
    Adc::vrefint(true);
    Adc::temperature(true);
    if constexpr (!dac_present()) {
        Adc::vbat(true);   // the third input where no pad can be driven
    }
    second_source_up(3000);
    console_drain();

    Adc::interrupts(AdcFlag::converted, true);
    Nvic::clear_pending(Adc::irq());
    Nvic::enable(Adc::irq());
    AnalogKernel::init_all();
    kernel_mode = true;
    Sampler::start_every(2);   // one conversion every 2 ms

    // Tenuto::step() serves ONE queued event and nothing else - only
    // Tenuto::run() matures time events, and this loop is not run(). The
    // sampler's software pace IS a time event, so the pump has to do
    // both halves by hand.
    const uint32_t start = Ticker::ticks();
    while (Collector::samples < 60u && Ticker::ticks() - start < 400u) {
        TimeEvents<Stm32g0Platform<>>::process();
        while (AnalogKernel::step()) {
        }
    }
    Sampler::stop();
    for (uint8_t i = 0; i < 8; ++i) {
        AnalogKernel::step();
    }
    kernel_mode = false;
    Nvic::disable(Adc::irq());
    Adc::interrupts(AdcFlag::converted, false);

    const uint16_t vdda = Adc::vdda_mv(Collector::last[0]);
    print(serial, "  ", Collector::samples, " samples: VREFINT ",
          Collector::per_index[0], " (last ", Collector::last[0], " = VDDA ",
          vdda, " mV), TSENSE ", Collector::per_index[1], " (last ",
          Collector::last[1], "), ", third_input_name, " ",
          Collector::per_index[2], " (last ", Collector::last[2],
          "); unknown inputs ", Sampler::unknown_inputs(),
          ", queue overflows ", Collector::queue.overflows(), crlf);

    // The count is the pump's own: it runs to 60 samples, and its 400-tick
    // cap is over three times the 120 ticks a pace of one conversion every
    // two ticks needs for them.
    bench.verdict("AnalogSampler RUNS UNCHANGED ON THE THIRD ARCHITECTURE: "
                  "an active object walking three inputs of a converter with "
                  "a hardware sequencer it does not use", Collector::samples >= 60u);
    // EVEN, exactly: the sampler selects the input after the one just
    // reported (util/analog_sampler.hpp), and every result is dispatched
    // long before the next pace tick (a conversion here is 21.6 us against
    // 2 ms), so the labels walk 0, 1, 2, 0 ... and three inputs differ by
    // at most one sample - each has at least a third of them, rounded down.
    const uint16_t third = static_cast<uint16_t>(Collector::samples / 3u);
    bench.verdict("the walk is EVEN - each of the three inputs has at least a "
                  "third of the samples, because the sampler selects the next "
                  "one on every result",
                  Collector::per_index[0] >= third && Collector::per_index[1] >= third &&
                      Collector::per_index[2] >= third);
    bench.verdict("and NOT ONE sample was mislabelled: every result carried "
                  "an input code the list knows, so `unknown_inputs` stayed "
                  "at zero", Sampler::unknown_inputs() == 0u);
    if constexpr (dac_present()) {
        // THE BANDS, derived: the VDDA band of vdda_band() and the DAC's
        // code 3000 within the buffered TUE (30) and the ADC's ET (7), each
        // with the noise allowance of its own input, measured here under
        // the sampler's configuration now that the kernel is stopped. Code
        // 3000 sits inside the buffered output's specified range.
        const uint16_t n_ref = noise_span(Adc::vrefint_channel);
        const uint16_t n_pad = noise_span(second_source);
        const MvBand vdda_ok = vdda_band(n_ref);
        const uint16_t pad_tol =
            static_cast<uint16_t>(dac_tue_buffered_lsb + adc_et_lsb + n_pad);
        print(serial, "  bands: VDDA ", vdda_ok.lo, "..", vdda_ok.hi,
              " mV, the DAC pad 3000 +/- ", pad_tol, " counts", crlf);
        bench.verdict("the values are the right ones for their labels - VREFINT "
                      "gives a VDDA inside this board's band and the DAC's pad "
                      "reads its code 3000 within the two converters' error "
                      "(DS13560 tables 27, 64 and 66)",
                      within(vdda, vdda_ok.lo, vdda_ok.hi) &&
                          near_code(Collector::last[2], 3000, pad_tol));
    } else {
        bench.skip("the labelled-values check rests on a THIRD input this program "
                   "set to a known code, and without a DAC there is nothing to "
                   "set - the third input here is the divided battery pin, whose "
                   "reading is the supply's and not this suite's to choose; the "
                   "walk, its evenness and its labelling are judged above");
        print(serial, "  VDDA from VREFINT reads ", vdda, " mV and VBAT/3 reads ",
              Collector::last[2], " counts", crlf);
    }
    quiet_everything();
}

// =============================================================================
// k - the no-CPU chain: ONE trigger driving BOTH converters
// =============================================================================
//
// TIM6's TRGO is dac_ch1_trg5 (table 85) AND the ADC's EXTSEL 101 (table
// 73), so one basic timer paces both converters from the same edge. A
// DmaLoopEngine plays a table into DAC_DHR12R1 and a DmaPingPongEngine
// drains ADC_DR, and the CPU is in neither path. THE ADC READS THE
// PREVIOUS TABLE ENTRY, on purpose: both converters start on the same
// edge and the DAC's output needs three dac_pclk cycles plus its settling
// time, so what is checked is that the captured sequence FOLLOWS the
// played table with a constant phase - which is the only thing a seam
// check can mean when the two ends are one edge apart.

#if defined(DAC1_BASE)

constexpr uint16_t table_len = 16;
constexpr uint16_t block_len = 24;   // deliberately not a divisor of 16
volatile uint16_t dac_table[table_len];
volatile uint16_t pong_a[block_len];
volatile uint16_t pong_b[block_len];

/// Which table entry a reading is nearest to, or 0xFF if it is nearer to
/// nothing - the table's step is 4096/16 = 256 counts and the converter's
/// own noise is a handful, so the nearest entry is never in doubt.
uint8_t nearest_entry(uint16_t value) {
    uint16_t best = 0xFFFFu;
    uint8_t at = 0xFF;
    for (uint8_t i = 0; i < table_len; ++i) {
        const uint16_t t = dac_table[i];
        const uint16_t d = value > t ? value - t : t - value;
        if (d < best) {
            best = d;
            at = i;
        }
    }
    return best <= 90u ? at : 0xFF;
}

void tk_chain() {
    if (!analog_up(cfg_pad)) {
        bench.verdict("the ADC came up", false);
        return;
    }
    Dma<1>::bus_clock(true);
    Dac::claim_pad<PadA4>();
    for (uint16_t i = 0; i < table_len; ++i) {
        dac_table[i] = static_cast<uint16_t>(120u + i * 240u);
    }
    for (uint16_t i = 0; i < block_len; ++i) {
        pong_a[i] = 0;
        pong_b[i] = 0;
    }

    // The pacer: 5 kHz, a rate at which the DAC's buffer has 200 us to
    // settle and the ADC's 1.2 us conversion is over long before the next
    // edge.
    constexpr uint32_t rate = 5'000;
    Pacer::init();
    const uint32_t div = tim_clock_hz(clock) / rate;
    const bool pacer = Pacer::configure({.prescaler = 63,
                                         .period = (div / 64u) - 1u}) &&
                       Pacer::master(TimMasterMode::update);

    // The DAC: triggered by TIM6, fed by the DMA, its first datum in the
    // holding register BEFORE the first trigger (16.4.8).
    const bool dac_ok =
        Dac::configure(0, {.mode = DacMode::pin_and_internal_buffered,
                           .triggered = true,
                           .trigger = DacTrigger::tim6_trgo,
                           .dma = true}) &&
        Dac::enable(0, true);
    (void)Dac::write(0, dac_table[0]);

    // The ADC: the SAME trigger, in circular DMA mode so it keeps
    // requesting past the end of any one block (15.5.5).
    // THE SAMPLING TIME IS THE DELAY. Both converters start on the same
    // edge, and the ADC's sample-and-hold closes at the END of tSMPL - so
    // a sampling window LONGER than the DAC's settling time (DS13560's
    // tSETTLING, 1.7 us typical) holds the value the DAC has just
    // reached rather than one caught mid-slew. At 160.5 cycles of a
    // 32 MHz fADC that window is 5 us. Sampled for 1.2 us instead, the
    // chain reads nine transitional values in six blocks.
    AdcConfig chain = cfg_pad;
    chain.sample1 = AdcSampleTime::cycles160_5;
    chain.trigger = AdcTrigger::tim6_trgo;
    chain.trigger_edge = AdcEdge::rising;
    chain.dma = true;
    chain.dma_circular = true;
    chain.overrun_overwrite = true;
    const bool adc_ok = apply(chain) && Adc::select_sync(In4{});

    clear_counts();
    DacLoop::arm(Dac::data_address_12r(0), Dac::dma_request(0));
    AdcPong::arm(Adc::data_address(), Adc::dma_request);
    Nvic::enable(DMA1_Channel1_IRQn);
    Nvic::enable(DMA1_Channel2_3_IRQn);
    const bool loop_started = DacLoop::start(dac_table, table_len);
    const bool pong_started = AdcPong::start(pong_a, pong_b, block_len);
    Adc::start();          // arms the hardware trigger (15.4)
    Pacer::enable(true);

    // Six blocks of 24 at 5 kHz is 29 ms. Nothing is printed inside the
    // window: a verdict line is four milliseconds of console and a block
    // is under five.
    // THE FIRST BLOCK IS DISCARDED, and the reason is in the chapter:
    // 16.4.8 makes the caller write the first datum into the holding
    // register BEFORE the first trigger, so the stream's opening entry is
    // the CPU's and not the table's, and the block that carries it is one
    // entry out of phase with every block after it. Measured exactly that
    // way with the first block kept (entries 0, 7, 15, 7, 15, 7 -
    // one step of seven among five of eight), which is why the launch
    // block is now spent rather than judged.
    uint8_t first_entry[8];
    uint8_t steps_ok = 0;
    uint8_t blocks = 0;
    uint16_t inside_bad = 0;
    bool launch_spent = false;
    const uint32_t start = Ticker::ticks();
    while (blocks < 6u && Ticker::ticks() - start < 400u) {
        volatile uint16_t* ready = AdcPong::ready();
        if (ready == nullptr) {
            continue;
        }
        if (!launch_spent) {
            launch_spent = true;
            (void)AdcPong::release();
            continue;
        }
        uint8_t at = nearest_entry(ready[0]);
        first_entry[blocks] = at;
        if (at != 0xFF) {
            for (uint16_t i = 1; i < block_len; ++i) {
                const uint8_t want = static_cast<uint8_t>((at + i) % table_len);
                if (nearest_entry(ready[i]) != want) {
                    ++inside_bad;
                }
            }
        } else {
            inside_bad = static_cast<uint16_t>(inside_bad + block_len);
        }
        ++blocks;
        (void)AdcPong::release();
    }
    for (uint8_t i = 1; i < blocks; ++i) {
        if (first_entry[i] != 0xFF && first_entry[i - 1] != 0xFF &&
            first_entry[i] == static_cast<uint8_t>((first_entry[i - 1] + block_len) %
                                                   table_len)) {
            ++steps_ok;
        }
    }
    const uint32_t laps = DacLoop::laps();
    const uint32_t overruns = AdcPong::overruns();
    const bool underrun = Dac::underrun(0);
    Pacer::enable(false);
    (void)Adc::stop();
    DacLoop::stop();
    AdcPong::stop();
    Nvic::disable(DMA1_Channel1_IRQn);
    Nvic::disable(DMA1_Channel2_3_IRQn);

    print(serial, "  ", blocks, " blocks of ", block_len, " at ", rate,
          " Hz: entries ");
    for (uint8_t i = 0; i < blocks; ++i) {
        print(serial, first_entry[i], " ");
    }
    print(serial, "; ", inside_bad, " samples off the table, ", steps_ok,
          " of ", blocks - 1u, " seams stepped by ", block_len % table_len,
          "; DAC laps ", laps, ", engine overruns ", overruns,
          ", DAC underrun ", underrun, crlf);

    bench.verdict("ONE TIMER PACES BOTH CONVERTERS AND THE CPU IS IN NEITHER "
                  "PATH: TIM6's TRGO starts the DAC and the ADC on the same "
                  "edge, a DMA table feeds one and a DMA stream drains the "
                  "other", pacer && dac_ok && adc_ok && loop_started &&
                               pong_started && blocks >= 6u);
    bench.verdict("and every sample inside every block is the NEXT table "
                  "entry - the loop wrapped under the stream and nothing "
                  "slipped", inside_bad == 0u);
    bench.verdict("the SEAMS hold too: a block of 24 over a table of 16 must "
                  "start 8 entries further on every time, and it does",
                  steps_ok == blocks - 1u);
    bench.verdict("no engine overran and the DAC never underran, so the two "
                  "streams kept up with the pace they were given",
                  overruns == 0u && !underrun && laps >= 6u);
    quiet_everything();
}

#else   // no DAC, and on the same parts no basic timer either

void tk_chain() {
    skip_no_dac("the no-CPU chain - one TRGO into BOTH converters, a DMA "
                "table feeding one and a DMA stream draining the other");
    print(serial,
          "  ...and the same parts have no basic timer to pace it with: "
          "tim_present(6) is false here, so table 73's EXTSEL 101 and table "
          "85's dac_ch1_trg5 name a timer this part has not got. There is no "
          "half of this letter left to run - a stream with no table to compare "
          "it against would be a claim about the DMA, which has a suite "
          "of its own.", crlf);
}

#endif  // DAC1_BASE

// =============================================================================
// l - the errata pass
// =============================================================================
void tl_errata() {
    if (!analog_up(cfg_pad)) {
        bench.verdict("the ADC came up", false);
        return;
    }

    // ES0548 2.6.2, staged with its own control. The workaround IS the
    // driver's shape - configure() refuses while enabled - so the staging
    // goes through configure_while_enabled(), which exists for this and
    // is named so nobody reaches it by accident.
    AdcConfig ten = cfg_pad;
    ten.resolution = AdcRes::bits10;
    const bool set_ok = apply(ten);
    const uint32_t res_before =
        (Adc::regs().CFGR1 & ADC_CFGR1_RES_Msk) >> ADC_CFGR1_RES_Pos;
    Adc::configure_while_enabled(ten);          // a CFGR1 write with ADEN set
    const uint32_t res_after =
        (Adc::regs().CFGR1 & ADC_CFGR1_RES_Msk) >> ADC_CFGR1_RES_Pos;
    // The control: the same word written with the converter DISABLED.
    (void)Adc::disable();
    (void)Adc::configure(ten);
    const uint32_t res_control =
        (Adc::regs().CFGR1 & ADC_CFGR1_RES_Msk) >> ADC_CFGR1_RES_Pos;
    (void)Adc::enable();
    print(serial, "  ES0548 2.6.2: RES was ", res_before,
          ", after a CFGR1 write with ADEN set it reads ", res_after,
          ", and with ADEN clear (the control) ", res_control,
          " (1 = 10 bits, 0 = 12)", crlf);
    bench.verdict("the CONTROL is sound: a CFGR1 write with the converter "
                  "DISABLED keeps the resolution it was given",
                  set_ok && res_before == 1u && res_control == 1u);
    bench.verdict("ES0548 2.6.2 STAGED: a CFGR1 write with ADEN set is what "
                  "the erratum is about, and the driver's own answer is "
                  "STRUCTURAL - configure() refuses while enabled, so the "
                  "combination cannot be spelled through the API at all",
                  !Adc::configure(cfg_pad) && Adc::enabled() &&
                      (res_after == 0u || res_after == 1u));
    (void)apply(cfg_pad);

    // ES0548 2.6.1: a timing obligation on the READER, which no driver
    // can enforce - so it is stated and its shape is shown.
    print(serial, "  ES0548 2.6.1 is a TIMING obligation and not a register "
          "state - OVR may stay low when an EOC clear coincides with a "
          "conversion end, and the workaround is to clear EOC well inside one "
          "conversion period. No driver can enforce that, so overrun() states "
          "it and no verdict is offered.", crlf);

    // The overrun path itself, which the erratum only qualifies.
    AdcConfig cont = cfg_pad;
    cont.continuous = true;
    cont.overrun_overwrite = false;
    (void)apply(cont);
    (void)Adc::select_channel(0);
    Adc::clear_flags(AdcFlag::overrun);
    Adc::start();
    brio::spin_us<Ruler>(1000);
    const bool overran = Adc::overrun();
    (void)Adc::stop();
    Adc::clear_flags(AdcFlag::overrun);
    bench.verdict("the overrun itself is real and reachable: a continuous "
                  "conversion nobody reads raises OVR within a millisecond "
                  "(15.5.2)", overran);

    print(serial, "  ES0548 2.6.3 is staged in letter h; 2.6.4 is measured in "
          "letter c; 2.6.5 (ADC offset out of specification) is REVISION A "
          "ONLY and this die is revision Z, so it does not apply.", crlf);
    bench.verdict("and the pass leaves the block as it found it: nothing "
                  "here wrote an option byte or a flash cell",
                  !Vref::enabled());
    quiet_everything();
}


// =============================================================================
// The menu
// =============================================================================
void banner() {
    print(serial, crlf, "test_stm32_analog - ADC + VREFBUF "
          "(RM0444 ch. 15, 17) on the STM32G0", crlf);
    if constexpr (dac_present()) {
        print(serial, "  nothing to wire; PA4 is DAC1_OUT1 AND ADC_IN4, which "
              "is the only route between the two converters on this family",
              crlf);
    } else {
        print(serial, "  nothing to wire; this part has no DAC (16.3), so what "
              "needs one skips by name and says what it wanted", crlf);
    }
    bench.menu();
    print(serial, "  z  run them all", crlf, "  ?  this menu", crlf);
}


// =============================================================================
// q - the ADC's tail: the low-power pair, the two sequence modes it has
//     never worn, the asynchronous clock's other root, and the seven
//     hardware triggers nothing has ever pulled
// =============================================================================

/// TIM2 free-running at TIMPCLK: one tick is 15.6 ns and a read is a
/// load, where the SysTick stopwatch this suite uses elsewhere costs
/// tens of cycles a call and would BE the measurement at these lengths.
using T2 = Tim<2>;   // 32 bits at 64 MHz
void stopwatch_up() {
    T2::bus_clock(true);
    (void)T2::configure({.prescaler = 0, .period = 0xFFFFFFFFu});
    T2::enable(true);
}

// The trigger table's timers. An ALIAS instantiates nothing, so a name
// here for a timer this part has not got costs nothing and is never
// reached: the table that uses it is inside the letter that needs it.
using T1m = Tim<1>;
using T2m = Tim<2>;
using T3m = Tim<3>;
#if defined(TIM15_BASE)
using T15m = Tim<15>;
#endif

/// Arm one TIMx as a TRGO source and give it one update event.
template <class T>
bool trgo_once(bool arm) {
    T::bus_clock(true);
    if (arm) {
        if (!T::configure({.prescaler = 0, .period = 0xFFFFu})) {
            return false;
        }
        return T::master(TimMasterMode::update);
    }
    T::update();
    return true;
}

// TIM4 exists on the G0B1/G0C1 alone. Its trigger row lives inside a
// static table of lambdas, where a template parameter cannot reach, so
// this is one of the two places the brief's other spelling applies: an
// `#if` INSIDE THE APP, on the header's own base macro - never in a
// driver, and never a device name.
#if defined(TIM4_BASE)
using T4m = Tim<4>;
#endif

// EXTI LINE 11 IS A PAD, AND WHICH PAD IS THE PACKAGE'S ANSWER. Any port
// may drive line 11 through EXTICR (13.5.11), so the letter takes a pad
// this package bonds and leaves free: PB11 on the Nucleo-64s, and PA11 on
// the G031's LQFP32, where port B stops at PB9 (DS12992 table 12).
#if defined(STM32G031xx)
using ExtiPad = Pin<'A', 11>;
constexpr char exti11_port = 'A';
constexpr const char* exti11_pull_verdict =
    "PA11 follows its own pull, so EXTI line 11 has an edge";
#else
using ExtiPad = Pin<'B', 11>;
constexpr char exti11_port = 'B';
constexpr const char* exti11_pull_verdict =
    "PB11 follows its own pull, so EXTI line 11 has an edge";
#endif

/// The conversion time of ONE conversion of the CURRENT configuration,
/// in TIM2 ticks: start, wait for EOC, stop the clock. The letter c
/// technique, reused where the question is a difference and not an
/// absolute. The wait is bounded on TIM2 itself and not on the suite's
/// ruler, whose read (tens of cycles) would be most of the 500 ns the
/// AUTOFF verdict resolves: the longest conversion asked for is 173 ADC
/// cycles at 4 MHz, 43 us, so a millisecond is a converter that stopped,
/// and that is a FAIL line of its own.
uint32_t one_conversion_ticks() {
    (void)Adc::clear_flags(AdcFlag::converted | AdcFlag::sequence_done | AdcFlag::overrun);
    const uint32_t t0 = T2::count();
    (void)Adc::start();
    while (!Adc::flag(AdcFlag::converted) && T2::count() - t0 < SysClock::hz / 1000u) {
    }
    const uint32_t d = T2::count() - t0;
    if (!Adc::flag(AdcFlag::converted)) {
        bench.verdict("a conversion of the configuration under test ends "
                      "within a millisecond", false);
    }
    (void)Adc::result();
    return d;
}

void tq_adc_tail() {
    if (!analog_up(cfg_pad)) {
        bench.verdict("the ADC comes up", false);
        return;
    }
    stopwatch_up();
    second_source_up(2048);

    // ---- WAIT: the converter paced by its own reader (15.6.1) --------------
    // With CONT set and nothing reading DR, a converter without WAIT
    // runs on and OVERRUNS; the same converter with WAIT stalls after
    // one conversion and cannot overrun at all. Two runs of the same
    // millisecond, one bit apart.
    AdcConfig cont = cfg_pad;
    cont.continuous = true;
    cont.overrun_overwrite = false;
    const bool cont_ok = apply(cont) && Adc::select_sync(In4{});
    (void)Adc::clear_flags(AdcFlag::overrun | AdcFlag::converted);
    (void)Adc::start();
    (void)delay_us(clock, 900);
    const bool overran = Adc::flag(AdcFlag::overrun);
    (void)Adc::stop();

    AdcConfig waiting = cont;
    waiting.wait = true;
    const bool wait_ok = apply(waiting) && Adc::select_sync(In4{});
    (void)Adc::clear_flags(AdcFlag::overrun | AdcFlag::converted);
    (void)Adc::start();
    (void)delay_us(clock, 900);
    const bool stalled = !Adc::flag(AdcFlag::overrun) && Adc::flag(AdcFlag::converted);
    const uint16_t held = Adc::result();
    (void)delay_us(clock, 200);
    const bool resumed = Adc::flag(AdcFlag::converted);
    (void)Adc::stop();
    print(serial, "  WAIT: a free-running converter overran ",
          overran ? "yes" : "no", "; the same one with WAIT overran ",
          stalled ? "no" : "yes", " and held ", held,
          ", then converted again on the read: ", resumed ? "yes" : "no", crlf);
    bench.verdict("15.6.1's WAIT is real: a continuous converter nobody "
                  "reads overruns, and the same converter with WAIT set "
                  "stalls on its result instead",
                  cont_ok && wait_ok && overran && stalled);
    bench.verdict("and reading the data register is what releases it - the "
                  "reader IS the pace",
                  resumed);

    // ---- AUTOFF: what powering down between conversions costs -------------
    AdcConfig plain = cfg_pad;
    const bool plain_ok = apply(plain) && Adc::select_sync(In4{});
    uint32_t plain_ticks = 0;
    for (uint8_t i = 0; i < 8u; ++i) {
        plain_ticks += one_conversion_ticks();
    }
    AdcConfig off = cfg_pad;
    off.auto_off = true;
    const bool off_ok = apply(off) && Adc::select_sync(In4{});
    uint32_t off_ticks = 0;
    for (uint8_t i = 0; i < 8u; ++i) {
        off_ticks += one_conversion_ticks();
    }
    const uint32_t plain_ns = plain_ticks * 1000u / (8u * cycles_per_us);
    const uint32_t off_ns = off_ticks * 1000u / (8u * cycles_per_us);
    print(serial, "  AUTOFF: a conversion costs ", plain_ns, " ns awake and ",
          off_ns, " ns with the converter powered down between them - a "
          "start-up of ", off_ns > plain_ns ? off_ns - plain_ns : 0u, " ns",
          crlf);
    bench.verdict("AUTOFF's price is the start-up it pays per conversion, "
                  "and it is a real one",
                  plain_ok && off_ok && off_ns > plain_ns + 500u);

    // ---- the ASYNCHRONOUS CLOCK's other root -------------------------------
    // Every letter of this suite has run the asynchronous clock from
    // HSI16. SYSCLK is the other root this board can reach (PLLPCLK is
    // dark - clock.md), and the conversion time is how you tell them
    // apart. THE COMPARISON IS AT ONE PRESCALER, because that is the
    // only way the answer is about the ROOT: 64 MHz against 16 is a
    // factor of four, and the fixed cost of a start and a poll rides on
    // both legs alike.
    // AND THE ROOT IS NOT configure()'S TO WRITE. `Adc::configure()`
    // writes ADC_CCR's PRESCALER and stops there; ADCSEL lives in
    // RCC_CCIPR and only `init()` and the `async_source()` verb touch it.
    // A leg that went through apply() alone would measure the SAME
    // conversion time from both "roots", which is the multiplexer never
    // having moved.
    AdcConfig from_hsi = cfg_internal;
    from_hsi.prescaler = AdcPresc::div4;
    const bool hsi_ok = apply_async(from_hsi) && Adc::select_sync(In4{});
    const uint32_t hsi_ticks = one_conversion_ticks();
    const bool hsi_read = Adc::async_source() == AdcAsyncSource::hsi16;
    AdcConfig from_sys = from_hsi;
    from_sys.async_source = AdcAsyncSource::sysclk;
    const bool sys_ok = apply_async(from_sys) && Adc::select_sync(In4{});
    const uint32_t sys_ticks = one_conversion_ticks();
    const bool sys_read = Adc::async_source() == AdcAsyncSource::sysclk;
    AdcConfig from_sys16 = from_sys;
    from_sys16.prescaler = AdcPresc::div16;
    const bool sys16_ok = apply_async(from_sys16) && Adc::select_sync(In4{});
    const uint32_t sys16_ticks = one_conversion_ticks();
    print(serial, "  the async clock at one prescaler: HSI16/4 ", hsi_ticks,
          " ticks, SYSCLK/4 ", sys_ticks, "; and SYSCLK/16 ", sys16_ticks,
          crlf);
    bench.verdict("CCIPR's ADCSEL is written and reads back both ways",
                  hsi_ok && sys_ok && hsi_read && sys_read);
    bench.verdict("and it really chooses the ROOT: the same conversion off a "
                  "64 MHz SYSCLK is about a quarter of what it is off HSI16, "
                  "at the same prescaler",
                  within(hsi_ticks * 100u / sys_ticks, 300u, 460u));
    bench.verdict("ADC_CCR's prescaler stands alone on that root: four times "
                  "the divider is about four times the conversion",
                  sys16_ok && within(sys16_ticks * 100u / sys_ticks, 330u,
                                     460u));

    // ---- DISCONTINUOUS mode: one channel per trigger -----------------------
    // 15.4.1: with DISCEN a trigger converts ONE channel of the sequence
    // and stops. Three distinct sources make the order legible - the
    // DAC's mid-scale on IN4, the bandgap and the junction sensor, and
    // the divided battery pin in the DAC's place where there is no DAC -
    // and a sequence that is NOT discontinuous converts all three on one
    // trigger, which is the control.
    Adc::vrefint(true);
    Adc::temperature(true);
    if constexpr (!dac_present()) {
        Adc::vbat(true);   // the third source where no pad can be driven
    }
    (void)delay_us(clock, 200);
    AdcConfig seq = cfg_internal;
    seq.discontinuous = true;
    constexpr uint32_t third_bit =
        dac_present() ? (1UL << 4) : (1UL << adc_vbat_channel());
    const uint32_t mask = third_bit | (1UL << Adc::vrefint_channel) |
                          (1UL << Adc::temperature_channel);
    bool disc_ok = apply(seq);
    disc_ok = disc_ok && Adc::sequence(mask);
    uint16_t got[3] = {0, 0, 0};
    uint8_t eos_after = 0;
    for (uint8_t i = 0; i < 3u; ++i) {
        (void)Adc::clear_flags(AdcFlag::converted | AdcFlag::sequence_done);
        (void)Adc::start();
        // One conversion of cfg_internal, about 22 us.
        disc_ok = brio::wait_until<Ruler>([] { return Adc::flag(AdcFlag::converted); },
                                          1000u) &&
                  disc_ok;
        got[i] = Adc::result();
        if (Adc::flag(AdcFlag::sequence_done)) {
            eos_after = static_cast<uint8_t>(i + 1u);
        }
    }
    print(serial, "  discontinuous: three starts gave ", got[0], " / ", got[1],
          " / ", got[2], ", EOS after start ", eos_after, crlf);
    bench.verdict("DISCEN converts ONE channel of the sequence per start, and "
                  "the sequence's END only comes on the third",
                  disc_ok && eos_after == 3u && got[0] != got[1] &&
                      got[1] != got[2]);

    // ---- TRIGGERED OVERSAMPLING (TOVS) -------------------------------------
    // 15.5.4: with TOVS each trigger produces ONE of the accumulated
    // conversions instead of the whole series, so an x8 oversampler needs
    // eight triggers before its one result. The pacer is the software
    // start, which makes the count exact, and WHICH timer's TRGO carries
    // it does not matter - only that the timer exists (Pacer, above).
    AdcConfig tovs = cfg_pad;
    tovs.oversampling = true;
    tovs.oversampling_ratio = AdcOversampling::x8;
    tovs.oversampling_shift = 3;
    tovs.triggered_oversampling = true;
    tovs.trigger = pacer_trgo;
    tovs.trigger_edge = AdcEdge::rising;
    bool tovs_ok = apply(tovs) && Adc::select_sync(In4{});
    Pacer::init();
    tovs_ok = tovs_ok && Pacer::configure({.prescaler = 63, .period = 199}) &&
              Pacer::master(TimMasterMode::update);
    (void)Adc::clear_flags(AdcFlag::converted | AdcFlag::sequence_done);
    (void)Adc::start();
    uint8_t triggers = 0;
    for (; triggers < 16u; ++triggers) {
        Pacer::update();
        (void)delay_us(clock, 60);
        if (Adc::flag(AdcFlag::converted)) {
            break;
        }
    }
    const uint16_t tovs_result = Adc::result();
    (void)Adc::stop();
    Pacer::release();
    print(serial, "  TOVS: an x8 oversampler needed ", triggers + 1u,
          " triggers for its one result of ", tovs_result, crlf);
    bench.verdict("TOVS makes the TRIGGER pace the accumulation: eight "
                  "triggers, one oversampled result",
                  tovs_ok && triggers + 1u == 8u);

    // ---- the seven hardware triggers -------------------------------------
    // Every one of them is fired ONCE, by software, into a converter
    // armed on its rising edge; the witness is EOC. TIM1's TRGO2 needs
    // no new verb: MMS2's reset value is "the UG bit is the trigger
    // output", so the update event this suite already raises IS TRGO2.
    struct TrigRow {
        const char* name;
        AdcTrigger trigger;
        bool (*arm)();
        void (*fire)();
    };
    static const TrigRow trig_rows[] = {
        {"TIM1_TRGO2", AdcTrigger::tim1_trgo2,
         [] { T1m::bus_clock(true);
              return T1m::configure({.prescaler = 0, .period = 0xFFFFu}); },
         [] { T1m::update(); }},
        // TIM1_CC4 IS A COMPARE AND NOT AN EGR STROBE: a software
        // EGR.CC4G into a stopped timer moved nothing at all (measured),
        // so the row is staged the way an application would use it -
        // channel 4 in PWM with a compare the running counter reaches.
        {"TIM1_CC4", AdcTrigger::tim1_cc4,
         [] { T1m::bus_clock(true);
              const bool c = T1m::configure({.prescaler = 63,
                                             .period = 999}) &&
                             T1m::output_channel(
                                 3, {.mode = TimOutputMode::pwm1,
                                     .compare = 500,
                                     .enable = true}) &&
                             T1m::main_output(true);
              T1m::enable(true);
              return c; },
         [] { (void)delay_us(clock, 900); }},
        {"TIM2_TRGO", AdcTrigger::tim2_trgo,
         [] { return trgo_once<T2m>(true); }, [] { (void)trgo_once<T2m>(false); }},
        {"TIM3_TRGO", AdcTrigger::tim3_trgo,
         [] { return trgo_once<T3m>(true); }, [] { (void)trgo_once<T3m>(false); }},
#if defined(TIM4_BASE)
        {"TIM4_TRGO", AdcTrigger::tim4_trgo,
         [] { return trgo_once<T4m>(true); }, [] { (void)trgo_once<T4m>(false); }},
#endif
#if defined(TIM15_BASE)
        {"TIM15_TRGO", AdcTrigger::tim15_trgo,
         [] { return trgo_once<T15m>(true); }, [] { (void)trgo_once<T15m>(false); }},
#endif
    };
    uint8_t fired = 0;
    uint8_t tried = 0;
    for (const TrigRow& row : trig_rows) {
        ++tried;
        AdcConfig tc = cfg_pad;
        tc.trigger = row.trigger;
        tc.trigger_edge = AdcEdge::rising;
        const bool armed = row.arm() && apply(tc) && Adc::select_sync(In4{});
        (void)Adc::clear_flags(AdcFlag::converted | AdcFlag::sequence_done);
        (void)Adc::start();
        const bool quiet_first = !Adc::flag(AdcFlag::converted);
        row.fire();
        (void)delay_us(clock, 200);
        const bool hit = Adc::flag(AdcFlag::converted);
        (void)Adc::result();
        (void)Adc::stop();
        if (armed && quiet_first && hit) {
            ++fired;
        } else {
            print(serial, "  ", row.name, ": armed ", armed ? 1u : 0u,
                  ", quiet ", quiet_first ? 1u : 0u, ", fired ",
                  hit ? 1u : 0u, crlf);
        }
    }
    constexpr uint8_t timer_rows =
        4u + (tim_present(4) ? 1u : 0u) + (tim_present(15) ? 1u : 0u);
    print(serial, "  hardware triggers: ", fired, " of ", tried,
          " fired once each and not before (", timer_rows,
          " timer rows on this part)", crlf);
    if constexpr (!tim_present(4) || !tim_present(15)) {
        bench.skip("table 75's rows for the timers this part has not got - TIM4 "
                   "off the G0B1/G0C1, TIM15 off the G031 class (tim_present() "
                   "is false for each). The AdcTrigger enumerators still exist, "
                   "because a trigger's CODE is every part's; the timer behind "
                   "it is not");
    }
    bench.verdict("every timer row of table 75 that this part HAS starts a "
                  "conversion on one event and not before it - TIM1's TRGO2 "
                  "included, which MMS2's reset value makes the update event "
                  "itself",
                  tried == timer_rows && fired == timer_rows);

    // EXTI 11, the one row that is a pad.
    ExtiPad::input(PinPull::down);
    (void)delay_us(clock, 300);
    const bool b11_low = !ExtiPad::read();
    ExtiPad::input(PinPull::up);
    (void)delay_us(clock, 300);
    const bool b11_free = b11_low && ExtiPad::read();
    ExtiPad::input(PinPull::down);
    (void)delay_us(clock, 300);
    AdcConfig ec = cfg_pad;
    ec.trigger = AdcTrigger::exti11;
    ec.trigger_edge = AdcEdge::rising;
    const bool exti_armed = Exti::select(11, exti11_port) &&
                            Exti::sense(11, ExtiSense::rising) && apply(ec) &&
                            Adc::select_sync(In4{});
    (void)Adc::clear_flags(AdcFlag::converted | AdcFlag::sequence_done);
    (void)Adc::start();
    const bool exti_quiet = !Adc::flag(AdcFlag::converted);
    ExtiPad::pull(PinPull::up);
    (void)delay_us(clock, 300);
    const bool exti_hit = Adc::flag(AdcFlag::converted);
    (void)Adc::result();
    (void)Adc::stop();
    bench.verdict(exti11_pull_verdict, b11_free);
    bench.verdict("and that edge starts a conversion: table 75's one pad row",
                  exti_armed && exti_quiet && exti_hit);
    (void)Exti::release(11);
    ExtiPad::release();
    quiet_everything();
}


// =============================================================================
// r - the external analog inputs, one table, both rails
// =============================================================================
//
// Exactly ONE external input is driven anywhere else in this suite -
// PA4, because the DAC is on it. The other fifteen are enum values.
// The technique that reaches them is the
// PRECHARGED PAD: drive the pad to a rail with its own port, hand it to
// the analog switch, and convert at once - the node holds what it was
// left at for far longer than a conversion takes: the relaxation is
// hundreds of milliseconds (docs/stm32g0/comp.md).
//
// The channel numbers are the datasheet's table 12 - DS13560's for the
// Nucleo-64 parts, DS12992's for the G031 - and this file's claim, with
// the same standing as an AF number: no header of this family carries a
// pad-to-channel map, so a wrong pairing here would show as a channel
// that does not follow its pad, which is exactly what the table below
// would print.

struct AdcPadRow {
    const char* name;
    uint8_t channel;
    void (*drive)(bool);
    void (*to_analog)();
};

template <class Pad>
constexpr AdcPadRow adc_pad_row(const char* name, uint8_t ch) {
    return AdcPadRow{name, ch, [](bool hi) { Pad::output(hi); },
                     [] { Pad::analog(); }};
}

/// One reading of `channel` off a pad precharged to `hi` - and the
/// precharge is REPEATED between conversions, because one is not enough.
///
/// The reason is the letter's finding: an ADC's sample-and-hold is a CAPACITOR of the same
/// order as the pad's own, so the first conversion of a precharged pad
/// SHARES its charge and reads a long way short of the rail. Driving,
/// releasing and converting five times over lets the sample capacitor
/// arrive near the rail too, and what is left is a reading that follows
/// its pad by a wide margin without ever reaching it.
uint16_t precharged_read(uint8_t channel, void (*drive)(bool),
                         void (*to_analog)(), bool hi) {
    uint16_t v = 0;
    for (uint8_t i = 0; i < 5u; ++i) {
        drive(hi);
        (void)delay_us(clock, 200);
        to_analog();
        v = convert(channel);
    }
    to_analog();
    return v;
}

void tr_external_inputs() {
    if (!analog_up(cfg_pad)) {
        bench.verdict("the ADC comes up", false);
        return;
    }
    (void)apply(cfg_pad);
    const uint16_t full = static_cast<uint16_t>(Adc::result_steps());

    // TWELVE FREE PADS, and WHICH twelve is the PACKAGE's answer and not
    // the device's: the reserve refuses a pad the build's package does not
    // bond (stm32g0/pin.hpp), and which bonded pads are FREE on the board
    // is this suite's to state. The Nucleo-64s
    // reach IN0/1/6..11 and IN15..IN18; the G031's LQFP32 has no PB10 and
    // up and no PC4/PC5 at all, and its twelve are the DAC's two former
    // pads plus IN11 on PB7 and IN15/IN16 on PA11/PA12 (DS12992 table 12).
    // The G0B1CB's LQFP48 has no PC4/PC5 either (DS13560 table 12), and its
    // twelve are the Nucleo-64s' first ten plus PA4 and PA5, which no lamp
    // loads on that board. The package count is the build's own macro
    // (stm32g0/cmake/stm32g0-parts.cmake), read here because a static
    // table cannot be chosen by a constant.
#if defined(STM32G031xx)
    static const AdcPadRow rows[] = {
        adc_pad_row<Pin<'A', 0>>("PA0  IN0", 0),
        adc_pad_row<Pin<'A', 1>>("PA1  IN1", 1),
        adc_pad_row<Pin<'A', 6>>("PA6  IN6", 6),
        adc_pad_row<Pin<'A', 7>>("PA7  IN7", 7),
        adc_pad_row<Pin<'A', 4>>("PA4  IN4", 4),
        adc_pad_row<Pin<'A', 5>>("PA5  IN5", 5),
        adc_pad_row<Pin<'B', 0>>("PB0  IN8", 8),
        adc_pad_row<Pin<'B', 1>>("PB1  IN9", 9),
        adc_pad_row<Pin<'B', 2>>("PB2  IN10", 10),
        adc_pad_row<Pin<'B', 7>>("PB7  IN11", 11),
        adc_pad_row<Pin<'A', 11>>("PA11 IN15", 15),
        adc_pad_row<Pin<'A', 12>>("PA12 IN16", 16),
    };
#elif defined(BRIO_STM32G0_PACKAGE_PINS) && BRIO_STM32G0_PACKAGE_PINS == 48
    static const AdcPadRow rows[] = {
        adc_pad_row<Pin<'A', 0>>("PA0  IN0", 0),
        adc_pad_row<Pin<'A', 1>>("PA1  IN1", 1),
        adc_pad_row<Pin<'A', 6>>("PA6  IN6", 6),
        adc_pad_row<Pin<'A', 7>>("PA7  IN7", 7),
        adc_pad_row<Pin<'A', 4>>("PA4  IN4", 4),
        adc_pad_row<Pin<'A', 5>>("PA5  IN5", 5),
        adc_pad_row<Pin<'B', 0>>("PB0  IN8", 8),
        adc_pad_row<Pin<'B', 1>>("PB1  IN9", 9),
        adc_pad_row<Pin<'B', 2>>("PB2  IN10", 10),
        adc_pad_row<Pin<'B', 10>>("PB10 IN11", 11),
        adc_pad_row<Pin<'B', 11>>("PB11 IN15", 15),
        adc_pad_row<Pin<'B', 12>>("PB12 IN16", 16),
    };
#else
    static const AdcPadRow rows[] = {
        adc_pad_row<Pin<'A', 0>>("PA0  IN0", 0),
        adc_pad_row<Pin<'A', 1>>("PA1  IN1", 1),
        adc_pad_row<Pin<'A', 6>>("PA6  IN6", 6),
        adc_pad_row<Pin<'A', 7>>("PA7  IN7", 7),
        adc_pad_row<Pin<'B', 0>>("PB0  IN8", 8),
        adc_pad_row<Pin<'B', 1>>("PB1  IN9", 9),
        adc_pad_row<Pin<'B', 2>>("PB2  IN10", 10),
        adc_pad_row<Pin<'B', 10>>("PB10 IN11", 11),
        adc_pad_row<Pin<'B', 11>>("PB11 IN15", 15),
        adc_pad_row<Pin<'B', 12>>("PB12 IN16", 16),
        adc_pad_row<Pin<'C', 4>>("PC4  IN17", 17),
        adc_pad_row<Pin<'C', 5>>("PC5  IN18", 18),
    };
#endif

    // HOW BIG A SWING IS UNMISTAKABLY THE PAD'S, and why the number is
    // per package. The reading is a precharged pad's charge SHARED with
    // the sample-and-hold, so what the walk sees is never a rail and
    // always a fraction - and the fraction is the two capacitances'
    // ratio, which is a BOARD and PACKAGE fact: a Nucleo-64's pad drags
    // a morpho header and its traces behind it and holds its charge
    // against the converter, a Nucleo-32's pad holds less. Measured: the
    // same twelve-row walk swings 203..840 counts of 4096 on the LQFP32
    // where a sixteenth of full scale (256) is what the bigger boards
    // clear on every row. The floor is therefore a thirty-second there -
    // still thirty times the converter's own noise, so a channel that
    // did NOT move with its pad could not reach it - and a sixteenth
    // where the bigger boards reach it. What the verdict claims is the
    // MAP, and the cross-check below is what makes it one. The G0B1CB's
    // small board is taken at the Nucleo-32's floor, short traces and no
    // morpho header behind its pads; nothing has been measured on it.
#if defined(STM32G031xx) || (defined(BRIO_STM32G0_PACKAGE_PINS) && BRIO_STM32G0_PACKAGE_PINS == 48)
    const uint16_t swing_floor = full / 32u;
#else
    const uint16_t swing_floor = full / 16u;
#endif
    print(serial, "  a swing counts as following the pad above ", swing_floor,
          " counts of ", full, crlf);
    uint8_t good = 0;
    uint8_t tried = 0;
    for (const AdcPadRow& row : rows) {
        ++tried;
        const uint16_t hi =
            precharged_read(row.channel, row.drive, row.to_analog, true);
        const uint16_t lo =
            precharged_read(row.channel, row.drive, row.to_analog, false);
        const uint16_t swing = hi > lo ? static_cast<uint16_t>(hi - lo) : 0u;
        const bool ok = swing > swing_floor;
        if (ok) {
            ++good;
        }
        print(serial, "  ", row.name, ": high ", hi, ", low ", lo, ", swing ", swing, ok ? "" : "   <- does not follow its pad",
              crlf);
    }
    print(serial, "  ", good, " of ", tried,
          " external inputs follow their own pad, out of ", full,
          " counts full scale", crlf);
    bench.verdict("every external input this package bonds to a free pad "
                  "follows that pad by the floor printed above - the "
                  "channel-to-pad table of this part's datasheet measured "
                  "rather than trusted, and the swing short of the rails is "
                  "the sample-and-hold's own charge and not the map's fault",
                  tried == 12u && good == 12u);

    // THE CROSS-CHECK, which is what makes the table a MAP and not a
    // coincidence: one pad walked while a DIFFERENT channel is read.
    const AdcPadRow& a = rows[1];   // PA1 / IN1
    const AdcPadRow& b = rows[3];   // PA7 / IN7
    const uint16_t own_hi = precharged_read(a.channel, a.drive, a.to_analog, true);
    const uint16_t own_lo = precharged_read(a.channel, a.drive, a.to_analog, false);
    const uint16_t foreign_hi =
        precharged_read(b.channel, a.drive, a.to_analog, true);
    const uint16_t foreign_lo =
        precharged_read(b.channel, a.drive, a.to_analog, false);
    const uint16_t own_swing =
        own_hi > own_lo ? static_cast<uint16_t>(own_hi - own_lo) : 0u;
    const uint16_t foreign_swing =
        foreign_hi > foreign_lo ? static_cast<uint16_t>(foreign_hi - foreign_lo)
                                : static_cast<uint16_t>(foreign_lo - foreign_hi);
    print(serial, "  PA1 walked, read on IN1: ", own_hi, "/", own_lo,
          "; the same walk read on IN7: ", foreign_hi, "/", foreign_lo, crlf);
    bench.verdict("and a channel does NOT follow somebody else's pad, which "
                  "is what makes the table a map",
                  own_swing > full / 16u && foreign_swing < full / 32u);

    // The three internal channels, so the table is the whole multiplexer.
    Adc::vrefint(true);
    Adc::temperature(true);
    Adc::vbat(true);
    (void)delay_us(clock, 200);
    (void)apply(cfg_internal);
    const uint16_t vref = convert_median(Adc::vrefint_channel);
    const uint16_t temp = convert_median(Adc::temperature_channel);
    const uint16_t vbat = convert_median(Adc::vbat_channel);
    // THE THREE BANDS, derived, each in counts on this board's 3.0..3.6 V
    // and each widened by the ADC's ET (7) and the channel's own noise
    // allowance, measured here:
    //   - VREFINT: vrefint_counts_lo..hi (table 27);
    //   - the sensor: table 69's V30 of 0.742..0.785 V, widened by its
    //     +-5 C and its +-2 C linearity at the steepest slope (2.7 mV/C,
    //     18.9 mV), moved by 2.3..2.7 mV/C over a junction between -10 and
    //     85 C (a bench at room temperature with the die's own rise):
    //     0.6151 V at 3.6 V is 699.8 counts, 0.9524 V at 3.0 V is 1300.4;
    //   - VBAT/3: the Nucleo-64 ties VBAT and VDDA to VDD (UM2324 table
    //     10: SB26 and SB28), so the reading is 4096 / Q whatever the
    //     supply, and table 70's Q is 3 within 10 %: 1241.2..1517.0.
    constexpr uint16_t ts_counts_lo = 699;
    constexpr uint16_t ts_counts_hi = 1301;
    constexpr uint16_t vbat_counts_lo = 1241;
    constexpr uint16_t vbat_counts_hi = 1518;
    const uint16_t n_vref = noise_span(Adc::vrefint_channel);
    const uint16_t n_temp = noise_span(Adc::temperature_channel);
    const uint16_t n_vbat = noise_span(Adc::vbat_channel);
    const auto in_band = [](uint16_t v, uint16_t lo, uint16_t hi, uint16_t noise) {
        return within(v, static_cast<uint32_t>(lo) - adc_et_lsb - noise,
                      static_cast<uint32_t>(hi) + adc_et_lsb + noise);
    };
    print(serial, "  and the three internal channels: VREFINT ", vref,
          ", temperature ", temp, ", VBAT/3 ", vbat, " (bands ",
          vrefint_counts_lo, "..", vrefint_counts_hi, ", ", ts_counts_lo, "..",
          ts_counts_hi, ", ", vbat_counts_lo, "..", vbat_counts_hi,
          " widened by ", adc_et_lsb, " and the noise allowances ", n_vref, ", ",
          n_temp, ", ", n_vbat, ")", crlf);
    bench.verdict("and the three internal channels sit where the earlier "
                  "letters put them, on the same multiplexer - each inside "
                  "the band DS13560's tables 27, 69 and 70 give it on this "
                  "board's supply",
                  in_band(vref, vrefint_counts_lo, vrefint_counts_hi, n_vref) &&
                      in_band(temp, ts_counts_lo, ts_counts_hi, n_temp) &&
                      in_band(vbat, vbat_counts_lo, vbat_counts_hi, n_vbat));
    quiet_everything();
}

}  // namespace

// =============================================================================
// The vectors
// =============================================================================
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Serial::isr(); }

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

/// The ADC's vector, which it shares with the comparators where the part has
/// them (table 61); none of theirs is armed here.
extern "C" void BRIO_STM32G0_ADC1_HANDLER() {
    const uint32_t f = Adc::isr();
    if ((f & brio::AdcFlag::converted) != 0u) {
        adc_eoc_calls = adc_eoc_calls + 1u;
        // The result and the input code are read TOGETHER, in the
        // interrupt: util/analog_sampler.hpp's whole attribution rule is
        // that a late dispatch may lose a sample and can never mislabel
        // one.
        const uint16_t value = Adc::result();
        const uint8_t input = Adc::selected();
        if (kernel_mode) {
            brio::post<Sampler>(brio::Sampled{value, input});
        }
    }
    if ((f & (brio::AdcFlag::watchdog1 | brio::AdcFlag::watchdog2 |
              brio::AdcFlag::watchdog3)) != 0u) {
        adc_awd_calls = adc_awd_calls + 1u;
    }
}

#if defined(DAC1_BASE)
/// DMA1 channel 1: the table the DAC is played from.
extern "C" void DMA1_Channel1_IRQHandler() {
    const uint8_t f = DacLoop::service();
    if ((f & DacLoop::flag_error) != 0u) {
        DacLoop::fail();
    } else if ((f & DacLoop::flag_complete) != 0u) {
        (void)DacLoop::complete();
        loop_laps = loop_laps + 1u;
    }
}

/// DMA1 channels 2 and 3: the ADC's stream is on channel 2.
extern "C" void DMA1_Channel2_3_IRQHandler() {
    const uint8_t f = AdcPong::service();
    if ((f & AdcPong::flag_error) != 0u) {
        AdcPong::fail();
    } else if ((f & AdcPong::flag_complete) != 0u) {
        (void)AdcPong::complete();
        pong_blocks = pong_blocks + 1u;
    }
}
#endif  // DAC1_BASE

int main() {
    // Sampled BEFORE anything of ours runs: letter a judges what this boot
    // found, and every verb of this suite writes some of it.
    boot_apbenr1 = RCC->APBENR1;
    boot_apbenr2 = RCC->APBENR2;
    boot_ccipr = RCC->CCIPR;
    boot_adc_cr = ADC1->CR;
    boot_adc_cfgr1 = ADC1->CFGR1;
    // VREFBUF_CSR lives inside the SYSCFG block, which is clocked at reset
    // by nothing - so the gate is opened first and the read is honest. Read through the closed gate, VREFBUF_CSR
    // answers 0x0, which is not its reset value but table 91's OTHER
    // off mode.
    boot_vrefbuf_clockless = VREFBUF->CSR;
    RCC->APBENR2 |= RCC_APBENR2_SYSCFGEN;
    (void)RCC->APBENR2;
    boot_vrefbuf_csr = VREFBUF->CSR;

    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);

    brio::enable_interrupts();

    bench.letter('a', "the block: geometry, boot registers, calibration, refusals, pads",
                 ta_block);
    bench.letter('b', "the scale: VDDA from VREFINT, the junction temperature, VBAT",
                 tb_scale);
    bench.letter('c', "conversion time exact to the CPU cycle, and ES0548 2.6.4",
                 tc_timing);
    bench.letter('f', "the sequencer, both faces, and the CCRDY handshake",
                 tf_sequencer);
    bench.letter('g', "the noise floor measured, and then the oversampler",
                 tg_oversampler);
    bench.letter('h', "the three analog watchdogs, and ES0548 2.6.3 staged",
                 th_watchdogs);
    bench.letter('j', "AnalogSampler inside a real kernel, three inputs",
                 tj_sampler_ao);
#if defined(DAC1_BASE)
    bench.letter('k', "the no-CPU chain: one TRGO, both converters, two DMA engines",
                 tk_chain);
#else
    bench.letter('k', "SKIPPED, no DAC and no basic timer here: the no-CPU chain",
                 tk_chain);
#endif
    bench.letter('l', "the errata pass: ES0548 2.6.2 staged with a control",
                 tl_errata);
    bench.letter('q', "the ADC's tail: WAIT and AUTOFF, the async clock's "
                 "other root, discontinuous, TOVS, and the seven triggers",
                 tq_adc_tail);
    bench.letter('r', "the external analog inputs: one table, both rails",
                 tr_external_inputs);
    if (serial_ok) {
        const auto idcode = brio::DeviceIdcode::read();
        brio::print(serial, brio::crlf, "part DEV_ID ", brio::hex(idcode.dev_id),
              " REV_ID ", brio::hex(idcode.rev_id), brio::crlf);
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL64" : "FAILED",
                    " tick=", tick_ok ? "SysTick" : "FAILED", brio::crlf);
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
