// test_stm32h5_analog - the reference bench suite for the STM32H5's analog
// chapters: the ADCs (stm32h5/adc.hpp, RM0481 ch. 28), the DAC
// (stm32h5/dac.hpp, ch. 30) and VREFBUF (stm32h5/vref.hpp, ch. 31), with
// the GPDMA's ring and player under them (stm32h5/dma.hpp).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The loop is inside one board: DAC1_OUT1 and DAC1_OUT2
// share PA4 and PA5 with ADC1/ADC2's channels 18 and 19 (DS14258's map),
// so the DAC drives the pad and the ADC reads it back; channel 18 in
// differential mode is PA4 against PA5 (INN18 is PA5). Both pads are
// unconnected on both boards. When the two boards are wired pad to pad
// (PA4..PA7 straight across), the OTHER board must hold PA4 and PA5 in
// analog mode - the console image leaves them at reset, analog - or it
// loads the loop.
//
// VREF+ is VDDA on both boards (the LQFP64 bonds them, the 100-pin board
// feeds VREF+ from VDDA through 47 Ohm): VREFBUF is never enabled here;
// letter l tests what is safe - the reset state, the scale's selection
// with the buffer off, the factory trims it loads.
//
// What is exercised, letter by letter:
//   a  power and calibration: the reset state, the regulator, both
//      calibrations and their factors written back, the enable; the
//      factory words; the clock's two roads timed (HCLK / 4 and the HSI
//      kernel clock through PRESC); a second converter refused on another
//      clock configuration of the same rate; the HSI kernel road refused
//      while a DAC channel runs (ES0565 2.2.31)
//   b  the internal channels: VREFINT to VDDA, the temperature, VBAT/4,
//      VDDCORE
//   c  the loop: DAC to ADC through PA4 and PA5, buffered and unbuffered,
//      DHR against DOR; dac.md's smallest use called twice
//   d  the differential input: channel 18 = PA4 - PA5, its own calibration,
//      the shadowed channel 19 refused on both converters, and channel 18
//      refused differential while either converter's sequence holds 19 (28.4.7)
//   e  the oversampler: the sum, the shift, the spread
//   f  the offsets: signed, saturated, positive
//   g  the watchdogs: AWD1 single channel with its filter, AWD2's mask and
//      8-bit window, a live threshold change
//   h  the injected group over a running regular group; VREFINT in both
//      groups with the DAC off and on (the DAC's load on VREF+)
//   i  the stream: TIM2 paces the DAC (a ramp played for ever by the loop
//      engine) and the ADC (its OC2 falling edge), the ADC's data in a
//      GPDMA ring; every sample in order, the interrupts a lap, the cycles,
//      the instruction cache's hit and miss monitors over the window
//      (printed); then the DAC in double-data mode, two samples a request
//   j  (item 7b) letter i under fourteen copy engines on every other
//      channel of both controllers; then the ring and the player ranked
//      below them (printed), and the stream alone after it
//   k  the DAC's own: the triangle and the noise, the signed format, the
//      other holding registers (12-bit left, 8-bit, the dual write) read
//      back in DOR, the user trimming, sample and hold on the LSE
//   l  VREFBUF, what is safe: the reset state, the three scales selected
//      with the buffer off and the factory trims they load
//   m  the dual regular simultaneous mode, ADC1 on PA4 and ADC2 on PA5,
//      one start, both data in ADC_CDR
//   n  the overrun's recovery: letter i's stream, its ring channel
//      suspended 100 us so the converter overruns, then adc.md's recovery
//      (restart_stream() and the view cleared) as a program runs it and,
//      as the instrument, with TIM2 stopped across it (nothing converted
//      before it may reach the restarted ring); 4096 samples from its first
//      judged against the ramp; the channel resumed before the recovery,
//      and still suspended at it
//   u  THE DAC'S UNDERRUN INTERRUPT: the player alone with DMAUDRIE1, its
//      channel suspended 100 us - DAC1's vector entered once a trigger but
//      the first, DMAUDR1 handed back and cleared, DOR holding old data -
//      the walk going on after the hold; a second hold with the vector
//      closed leaving the flag standing; then the program's recovery
//   o  a ONE-SHOT DMA BLOCK: letter i's stream with the converter's DMA
//      one-shot (DMACFG = 0) and the engine's one-shot run of 1000
//      samples: filled in order, the channel idle after it, and 500 more
//      triggers raising no request, no overrun, nothing past the block
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>
#include <span>
#include <utility>

#include "board.hpp"
#include "stm32h5/adc.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dac.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/icache.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/tim.hpp"
#include "stm32h5/usart.hpp"
#include "stm32h5/vref.hpp"
#include "util/analog.hpp"
#include "util/print.hpp"
#include "util/ring.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "copy_load_h5.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;
TestBench<Serial> bench;

bool drain_console() { return console_drain<Ruler, Serial>(); }

using A1 = Adc<1>;
using A2 = Adc<2>;
using C12 = AdcCommon<1>;

// The DAC's pads are channel 18 (PA4) and 19 (PA5) on both converters.
using Out1 = AnalogIn<Pin<'A', 4>>;
using Out2 = AnalogIn<Pin<'A', 5>>;
static_assert(Out1::channel == 18u && Out2::channel == 19u);
constexpr uint8_t ch_out1 = Out1::channel;
constexpr uint8_t ch_out2 = Out2::channel;

uint32_t iabs(int32_t v) { return static_cast<uint32_t>(v < 0 ? -v : v); }

// ---- the bounds, derived ------------------------------------------------------------------
// The ADC's noise: ENOB 10.8 bits single-ended and 11.5 differential
// (DS14258 table 97, typical) is 2^(12 - ENOB) times the ideal quantization
// noise q / sqrt(12) = 0.29 LSB: 0.66 LSB rms single-ended, 0.41
// differential; five sigma, 3.3 and 2.0 LSB. Table 97's figures are
// characterized on BGA packages ("the values for LQFP package can differ",
// its note 1): both bench chips are LQFP, so every bound below borrows them.
//
// A DAC code read back by the ADC through the pad, both against the same
// VREF+: the DAC's total unadjusted error, buffered, +-30 LSB at most
// (table 99's TUE), the ADC's +-12 single-ended (table 97's ET), the noise's
// 3.3: 45.3, so 46.
constexpr uint32_t loop_bound = 46;
// Unbuffered: the DAC's TUE +-12 (table 99), the ADC's +-12, the pad's
// leakage through the output impedance (table 58's Ileak, +-200 nA, into
// table 98's RO, 16 kOhm at most: 3.2 mV, 4 LSB at 0.81 mV a count), the
// noise's 3.3: 31.3, so 32.
constexpr uint32_t loop_bound_unbuffered = 32;
// One input converted twice, single-ended, with nothing changed between:
// the difference of two readings is sqrt(2) x 0.66 = 0.94 LSB rms, 4.7 at
// five sigma, so 5.
constexpr uint32_t repeat_bound = 5;

/// The board's VDDA in millivolts, measured through VREFINT on ADC1 (letter
/// b's reading), for the conversions to millivolts the letters print.
uint16_t vdda = 3300;

// ---- the converters' bring-up --------------------------------------------------------------

constexpr AdcConfig plain_cfg{.sample = AdcSampleTime::c47_5};

bool bring_up(const AdcConfig& c1 = plain_cfg, const AdcConfig& c2 = plain_cfg) {
    (void)A1::disable();
    (void)A2::disable();
    const bool i1 = A1::init(clock, c1);
    const bool i2 = A2::init(clock, c2);
    if (!(i1 && i2)) {
        print(serial, "  bring-up failed: init ", i1 ? 1 : 0, i2 ? 1 : 0, " CR1=", hex(A1::regs().CR), " CR2=", hex(A2::regs().CR),
              " ISR1=", hex(A1::regs().ISR), " CCR=", hex(C12::regs().CCR), " hz=", C12::adc_hz(), crlf);
    }
    return i1 && i2;
}

bool dac_up(DacMode mode = DacMode::pad_buffered) {
    Dac::release();
    if (!Dac::init(clock)) {
        return false;
    }
    Dac::claim_pad(0);
    Dac::claim_pad(1);
    return Dac::configure(0, {.mode = mode}) && Dac::configure(1, {.mode = mode}) && Dac::enable(0, true) &&
           Dac::enable(1, true);
}

/// docs/stm32h5/dac.md's smallest use as the page prints it: the setup
/// once, then a level per call - letter c calls set_level() twice.
bool dac_setup() {
    if (!brio::Dac::init(clock)) {                    // the gate and HFSEL; false: ES0565 2.2.31's clock
        return false;
    }
    brio::Dac::claim_pad(0);                          // PA4 to analog mode
    // the pad, buffered: a load of 5 kOhm or more, 0.2 V .. VDDA - 0.2 V
    return brio::Dac::configure(0, {}) && brio::Dac::enable(0, true);   // enable() waits DAC1RDY, bounded
}
bool set_level(uint16_t mv, uint16_t vdda_mv) {
    return brio::Dac::write(0, brio::dac_code(mv, brio::Dac::steps, vdda_mv));   // one store
}

/// The DAC's output settled, then one conversion of the pad (the
/// buffered output settles a full-scale step in 3 us, table 98's
/// tSETTLING; 20 us is waited).
uint16_t loop_read(uint8_t dac_ch, uint16_t code) {
    (void)Dac::write(dac_ch, code);
    (void)delay_us(clock, 20);
    return dac_ch == 0u ? A1::read_settled(2) : A2::read_settled(2);
}

// =============================================================================
// a - power and calibration
// =============================================================================
void ta_power() {
    A1::release();
    A2::release();
    A1::bus_clock(true);
    A1::reset();
    const uint32_t cr0 = A1::regs().CR;
    const uint32_t cfgr0 = A1::regs().CFGR;
    const uint32_t isr0 = A1::regs().ISR;
    print(serial, "  after the reset pulse: CR=", hex(cr0), " CFGR=", hex(cfgr0), " ISR=", hex(isr0), crlf);
    bench.verdict("the reset state: Deep-power-down (CR 0x20000000), the queue disabled (CFGR 0x80000000)",
                  cr0 == ADC_CR_DEEPPWD && cfgr0 == ADC_CFGR_JQDIS && isr0 == 0u);

    // The bring-up step by step, timed on the cycle counter.
    const bool clock_ok = C12::clock(clock, AdcClockConfig{});
    const uint32_t t0 = CycleCounter::now();
    const bool reg = A1::regulator_on(clock);
    const uint32_t t1 = CycleCounter::now();
    const bool cal_s = A1::calibrate(false);
    const uint32_t t2 = CycleCounter::now();
    const bool cal_d = A1::calibrate(true);
    const uint32_t t3 = CycleCounter::now();
    const bool en = A1::enable();
    const uint32_t t4 = CycleCounter::now();
    const uint8_t fs = A1::calibration_single();
    const uint8_t fd = A1::calibration_differential();
    const uint32_t adc_hz = C12::adc_hz();
    // ADC cycles from core cycles: c * fadc / HCLK.
    const uint32_t cal_s_adc = static_cast<uint32_t>((static_cast<uint64_t>(t2 - t1) * adc_hz) / SysClock::hz);
    const uint32_t cal_d_adc = static_cast<uint32_t>((static_cast<uint64_t>(t3 - t2) * adc_hz) / SysClock::hz);
    print(serial, "  fadc ", adc_hz, " Hz; regulator ", t1 - t0, " cycles; calibrations ", t2 - t1, " and ", t3 - t2,
          " cycles (", cal_s_adc, " and ", cal_d_adc, " ADC cycles); enable ", t4 - t3, " cycles", crlf);
    print(serial, "  CALFACT_S=", hex(fs), " CALFACT_D=", hex(fd), crlf);
    bench.verdict("HCLK / 4 is 62.5 MHz, inside table 95's 1.5..75 MHz", clock_ok && adc_hz == 62'500'000u);
    bench.verdict("the regulator's start-up waited (10 us = 2500 cycles at least)", reg && t1 - t0 >= 2500u);
    bench.verdict("both calibrations end and write a factor", cal_s && cal_d && (fs != 0u || fd != 0u));
    bench.verdict("the enable handshake ends (ADRDY)", en && A1::enabled());
    const bool re = A1::set_calibration(fs ^ 0x01u, fd);
    const uint8_t back = A1::calibration_single();
    const bool restored = A1::set_calibration(fs, fd) && A1::calibration_single() == fs;
    bench.verdict("a factor written back with the converter enabled reads back (28.4.8's second procedure)",
                  re && back == (fs ^ 0x01u) && restored);
    (void)A1::disable();
    bench.verdict("a factor is refused with the converter disabled", !A1::set_calibration(fs, fd));

    // The factory's measurements, in the read-only area (the MPU region
    // Icache::enable() made).
    print(serial, "  VREFINT_CAL=", AdcFactory::vrefint_cal(), " TS_CAL1=", AdcFactory::ts_cal1(),
          " TS_CAL2=", AdcFactory::ts_cal2(), crlf);
    bench.verdict("the factory words are readable and plausible", AdcFactory::readable() && AdcFactory::plausible());

    // The clock's two roads, timed: one conversion at 640.5 cycles of
    // sampling is 653 ADC cycles; at HCLK / 4 (62.5 MHz) that is 2612 core
    // cycles, on the HSI's 32 MHz through PRESC / 1, 5102. Each span adds
    // the trigger latency (tLATR, at most 3.5 ADC cycles, table 95) and the
    // poll (a few dozen core cycles): the window is -20 core cycles (the
    // span starts at the ruler's first read, after the start's store) to
    // +5 ADC cycles plus 120 core cycles.
    struct Road {
        uint32_t span;
        bool ok;
        uint32_t cal;   ///< a single-ended calibration, in core cycles
    };
    auto timed = [](uint32_t hz) -> Road {
        if (!A1::init(clock, AdcConfig{.sample = AdcSampleTime::c640_5},
                      hz == 62'500'000u ? AdcClockConfig{}
                                        : AdcClockConfig{.mode = AdcClockMode::kernel,
                                                         .source = AdcKernelClock::hsi,
                                                         .prescaler = AdcPresc::div1})) {
            return {0u, false, 0u};
        }
        (void)A1::disable();
        const uint32_t c0 = CycleCounter::now();
        const bool calibrated = A1::calibrate(false);
        const uint32_t cal = CycleCounter::now() - c0;
        if (!calibrated || !A1::enable()) {
            return {0u, false, 0u};
        }
        (void)A1::select_channel(ch_out1);
        A1::start();
        const std::optional<uint32_t> took = cycles_until<Ruler>([] { return A1::ready(); }, 100u);
        const uint32_t span = took ? *took : 0u;
        (void)A1::result();
        const uint32_t expect = static_cast<uint32_t>((653ull * SysClock::hz) / hz);
        const uint32_t slack = static_cast<uint32_t>((5ull * SysClock::hz) / hz) + 120u;
        return {span, span + 20u >= expect && span <= expect + slack, cal};
    };
    A2::release();
    (void)A1::disable();
    const auto sync = timed(62'500'000u);
    // ADC1 runs on HCLK / 4: ADC2 may join only on that configuration, and
    // the kernel road through HCLK / 4 - the same 62.5 MHz, another clock -
    // is refused.
    const bool same_rate_refused =
        !A2::init(clock, plain_cfg,
                  AdcClockConfig{.mode = AdcClockMode::kernel, .source = AdcKernelClock::hclk,
                                 .prescaler = AdcPresc::div4});
    A2::release();
    (void)A1::disable();
    // ES0565 2.2.31 from the ADC's side: with a DAC channel enabled the
    // HSI kernel road is refused and ADCDACSEL stays on HCLK.
    Dac::release();
    const bool dac_on = Dac::init(clock) && Dac::configure(0, {}) && Dac::enable(0, true);
    const bool hsi_refused = !C12::clock(clock, AdcClockConfig{.mode = AdcClockMode::kernel,
                                                               .source = AdcKernelClock::hsi,
                                                               .prescaler = AdcPresc::div1});
    const uint32_t sel_kept = Rcc::kernel_clock(5, RCC_CCIPR5_ADCDACSEL_Pos, 3);
    Dac::release();
    const auto kern = timed(32'000'000u);
    const uint32_t sel = Rcc::kernel_clock(5, RCC_CCIPR5_ADCDACSEL_Pos, 3);
    (void)A1::disable();
    // Back to HCLK for the DAC (ES0565 2.2.31: its kernel clock is HCLK or
    // SYSCLK; the field is shared).
    (void)Rcc::kernel_clock(5, RCC_CCIPR5_ADCDACSEL_Pos, 3, 0);
    print(serial, "  one conversion (653 ADC cycles): ", sync.span, " core cycles at HCLK/4, ", kern.span,
          " on the HSI kernel clock (ADCDACSEL read ", sel, ")", crlf);
    // The calibration's length in ADC cycles, at either clock: core cycles
    // x fadc / HCLK. DS14258 table 95 gives tOFF_CAL 1335 (typical, no
    // limits, its unit cell blank): printed beside it, and judged only to
    // be counted in ADC cycles - the same count, within a tenth, at 62.5
    // and at 32 MHz.
    const uint32_t cal_sync = static_cast<uint32_t>((static_cast<uint64_t>(sync.cal) * 62'500'000u) / SysClock::hz);
    const uint32_t cal_kern = static_cast<uint32_t>((static_cast<uint64_t>(kern.cal) * 32'000'000u) / SysClock::hz);
    print(serial, "  a single-ended calibration: ", sync.cal, " core cycles at 62.5 MHz (", cal_sync,
          " ADC cycles), ", kern.cal, " at 32 MHz (", cal_kern, "); table 95's tOFF_CAL 1335", crlf);
    bench.verdict("the synchronous road: 653 ADC cycles of 4 core cycles each, plus the latency", sync.ok);
    bench.verdict("the kernel road: ADCDACSEL = HSI, PRESC / 1, 32 MHz", kern.ok && sel == 4u);
    bench.verdict("a second converter is refused on another clock configuration of the same rate",
                  same_rate_refused);
    bench.verdict("with a DAC channel enabled the HSI kernel road is refused, ADCDACSEL kept on HCLK (2.2.31)",
                  dac_on && hsi_refused && sel_kept == 0u);
    bench.verdict("the calibration runs on the ADC clock: the same ADC cycles within a tenth at both rates",
                  cal_sync != 0u && cal_kern * 10u >= cal_sync * 9u && cal_kern * 10u <= cal_sync * 11u);
    A1::release();
    bench.verdict("released: back in Deep-power-down", A1::deep_power_down() && !A1::regulator());
}

// =============================================================================
// b - the internal channels
// =============================================================================
void tb_internal() {
    const AdcConfig slow{.sample = AdcSampleTime::c640_5};   // 10.2 us, past every source's minimum
    if (!bring_up(slow, slow)) {
        bench.verdict("both converters up", false);
        return;
    }
    (void)C12::internal(AdcInput::vrefint, true);
    (void)C12::internal(AdcInput::temperature, true);
    (void)C12::internal(AdcInput::vbat, true);
    (void)C12::internal(AdcInput::vddcore, true);
    (void)delay_us(clock, 30);   // the sensor's 25.2 us start-up (table 100), VREFINT's 4.4 us
    A1::select(AdcInput::vrefint);
    const uint16_t vref_data = A1::read_settled(4);
    vdda = A1::vdda_mv(vref_data);
    A1::select(AdcInput::temperature);
    const uint16_t ts_data = A1::read_settled(4);
    const int32_t centi = A1::temperature_centi_c(ts_data, vdda);
    A2::select(AdcInput::vbat);
    const uint16_t vbat_data = A2::read_settled(4);
    A2::select(AdcInput::vddcore);
    const uint16_t core_data = A2::read_settled(4);
    (void)C12::internal(AdcInput::vbat, false);
    const uint32_t vbat_mv = 4u * adc_mv(vbat_data, 4096, vdda);
    const uint32_t core_mv = adc_mv(core_data, 4096, vdda);
    print(serial, "  VREFINT ", vref_data, " -> VDDA ", vdda, " mV; VSENSE ", ts_data, " -> ", centi / 100, ".",
          iabs(centi % 100) < 10u ? "0" : "", iabs(centi % 100), " C; VBAT/4 ", vbat_data, " -> VBAT ", vbat_mv, " mV (printed); VDDCORE ", core_data,
          " -> ", core_mv, " mV", crlf);
    // VDDA: the board's 3.3 V regulator, +-5 %: a regulator's few percent
    // and the measurement's 1 % (VREFINT_CAL's 3.3 V +-10 mV, 70 ppm/C over
    // a few tens of degrees, the ADC's +-12 LSB on some 1500 counts).
    bench.verdict("VDDA through VREFINT and VREFINT_CAL is 3.3 V +-5 % (3135..3465 mV)",
                  vdda >= 3135u && vdda <= 3465u);
    // The temperature, plausible only: a desk at 15..35 C, the die a few
    // degrees above it at 250 MHz; the sensor's linearity +-3 C (table
    // 100); the ADC's +-12 LSB at 2 mV/C and 0.8 mV/LSB is +-5 C: 0..60 C.
    bench.verdict("the junction temperature from TS_CAL1/TS_CAL2 is plausible (0..60 C)",
                  centi >= 0 && centi <= 6000);
    // VDDCORE at VOS0: 1.30..1.40 V (DS14258 table 20's regulator), the
    // ADC's +-12 LSB (10 mV) either side.
    bench.verdict("VDDCORE on ADC2 (its OR.OP0) is VOS0's 1.30..1.40 V +-10 mV",
                  core_mv >= 1290u && core_mv <= 1410u);
    bench.verdict("ADC1 has no VBAT channel: select_sync refuses it", !A1::select_sync(AdcInput::vbat));
    (void)C12::internal(AdcInput::vddcore, false);
    (void)C12::internal(AdcInput::temperature, false);
}

// =============================================================================
// c - the loop
// =============================================================================
void tc_loop() {
    if (!bring_up() || !dac_up()) {
        bench.verdict("the converters and the DAC up", false);
        return;
    }
    Out1::claim();
    Out2::claim();
    A1::select(Out1{});
    A2::select(Out2{});
    // DHR against DOR (fact 3 of dac.hpp): no trigger, DOR follows a cycle on.
    (void)Dac::write(0, 1234);
    const uint16_t dhr = Dac::code(0);
    const uint16_t dor = Dac::output(0);
    bench.verdict("with no trigger DOR follows DHR at once", dhr == 1234u && dor == 1234u);
    uint32_t worst1 = 0;
    uint32_t worst2 = 0;
    for (uint16_t code = 300; code <= 3800; code = static_cast<uint16_t>(code + 250u)) {
        const uint32_t e1 = iabs(static_cast<int32_t>(loop_read(0, code)) - code);
        const uint32_t e2 = iabs(static_cast<int32_t>(loop_read(1, code)) - code);
        worst1 = e1 > worst1 ? e1 : worst1;
        worst2 = e2 > worst2 ? e2 : worst2;
    }
    print(serial, "  buffered, codes 300..3800: worst |ADC - code| ", worst1, " (PA4, ADC1 ch18) and ", worst2,
          " (PA5, ADC2 ch19) LSB", crlf);
    bench.verdict("buffered: every code read back within 46 LSB on both pads (the derived bound)",
                  worst1 <= loop_bound && worst2 <= loop_bound);
    // Unbuffered: rail to rail through 13 kOhm; the ADC samples 640.5
    // cycles (10.2 us, 80 time constants of 16 kOhm into some 8 pF).
    if (!dac_up(DacMode::pad_unbuffered)) {
        bench.verdict("the DAC unbuffered", false);
        return;
    }
    (void)A1::sample_time(ch_out1, AdcSampleTime::c640_5);
    (void)A2::sample_time(ch_out2, AdcSampleTime::c640_5);
    worst1 = 0;
    worst2 = 0;
    for (uint16_t code = 64; code <= 4032; code = static_cast<uint16_t>(code + 248u)) {
        const uint32_t e1 = iabs(static_cast<int32_t>(loop_read(0, code)) - code);
        const uint32_t e2 = iabs(static_cast<int32_t>(loop_read(1, code)) - code);
        worst1 = e1 > worst1 ? e1 : worst1;
        worst2 = e2 > worst2 ? e2 : worst2;
    }
    print(serial, "  unbuffered, codes 64..4032: worst ", worst1, " and ", worst2, " LSB", crlf);
    bench.verdict("unbuffered: every code read back within 32 LSB on both pads", worst1 <= loop_bound_unbuffered &&
                                                                                   worst2 <= loop_bound_unbuffered);
    // dac.md's smallest use: the setup once, then two levels - the second
    // call must change the code, which a setup repeated per level could not
    // (configure() refuses an enabled channel).
    Dac::release();
    const bool setup = dac_setup();
    const bool l1 = set_level(1000, vdda);
    const uint16_t c1 = Dac::code(0);
    const bool l2 = set_level(2000, vdda);
    const uint16_t c2 = Dac::code(0);
    const bool again = Dac::configure(0, {});
    print(serial, "  dac.md's smallest use: 1000 mV -> code ", c1, ", 2000 mV -> code ", c2, " (VDDA ", vdda, " mV)",
          crlf);
    bench.verdict("dac.md's smallest use: the setup once, then two levels, each code the page's arithmetic",
                  setup && l1 && l2 && c1 == dac_code(1000, Dac::steps, vdda) && c2 == dac_code(2000, Dac::steps, vdda));
    bench.verdict("configure() refuses the enabled channel (the setup is not repeated per level)", !again);
    Dac::release();
}

// =============================================================================
// d - the differential input
// =============================================================================
void td_differential() {
    const AdcConfig dif{.sample = AdcSampleTime::c47_5, .differential = 1u << ch_out1};
    (void)A1::disable();
    (void)A2::disable();
    // 28.4.7's caution across the converters, the DIFSEL side first. PA5 is
    // INN18 and INP19 on both converters (DS14258's map): while ADC2's
    // regular or injected sequence holds channel 19, ADC1's channel 18 may
    // not be made differential, by init() or by configure() - a refusal
    // writes nothing, so ADC1's DIFSEL reads what it read before. ADC2's
    // channel 18 (PA4, INP18) is no negative input and moves ADC2 off PA5.
    const uint8_t on19[1] = {ch_out2};
    const uint8_t on18[1] = {ch_out1};
    const bool a2_up = A2::init(clock, plain_cfg) && A2::select_channel(ch_out2);
    const uint32_t difsel_before = A1::regs().DIFSEL;
    const bool init_refused = !A1::init(clock, dif);
    const bool configure_refused = !A1::configure(dif);
    const bool difsel_kept = A1::regs().DIFSEL == difsel_before;
    const bool moved = A2::select_channel(ch_out1) && A2::injected_sequence(on19, 1);
    const bool injected_refused = !A1::configure(dif);
    const bool moved_injected = A2::injected_sequence(on18, 1);
    print(serial, "  ADC2 holding channel 19: ADC1's 18 differential refused by init ", init_refused ? 1 : 0,
          ", configure ", configure_refused ? 1 : 0, " (DIFSEL kept: ", difsel_kept ? 1 : 0,
          "); ADC2's injected 19: refused ", injected_refused ? 1 : 0, crlf);
    bench.verdict("ADC1's channel 18 made differential is refused while ADC2's sequence holds 19, regular or injected",
                  a2_up && init_refused && configure_refused && difsel_kept && moved && injected_refused &&
                      moved_injected);
    if (!A1::init(clock, dif) || !dac_up()) {
        bench.verdict("ADC1 up with channel 18 differential, the DAC up", false);
        return;
    }
    const uint8_t cal_d = A1::calibration_differential();
    AnalogDiff<Pin<'A', 4>, Pin<'A', 5>>::claim();
    A1::select(AnalogDiff<Pin<'A', 4>, Pin<'A', 5>>{});
    // Both pads about VREF+/2 (table 95's common mode, VREF/2 +- 10 %):
    // DAC1 = 2048 + d, DAC2 = 2048 - d, so VINP - VINN = 2d LSB of 4096,
    // and 28.4.7's transfer function gives 2048 x (1 + 2d/4096) = 2048 + d.
    // The bound: each DAC's TUE (+-30) moves the difference by up to 60
    // single-ended LSB, which 28.4.7's 2048 x (VINP - VINN) / VREF+ makes
    // 30 differential counts; the ADC's differential ET +-7.5 (table 97)
    // and its noise's five sigma, 2.0: 39.5, so 40.
    uint32_t worst = 0;
    int32_t at_minus = 0;
    int32_t at_plus = 0;
    for (int32_t d = -1000; d <= 1000; d += 250) {
        (void)Dac::write(0, static_cast<uint16_t>(2048 + d));
        (void)Dac::write(1, static_cast<uint16_t>(2048 - d));
        (void)delay_us(clock, 20);
        const int32_t v = A1::read_settled(2);
        const uint32_t e = iabs(v - (2048 + d));
        worst = e > worst ? e : worst;
        if (d == -1000) at_minus = v;
        if (d == 1000) at_plus = v;
    }
    print(serial, "  CALFACT_D=", hex(cal_d), "; d = -1000 read ", at_minus, ", d = +1000 read ", at_plus,
          "; worst |ADC - (2048 + d)| ", worst, " LSB", crlf);
    bench.verdict("channel 18 differential reads 2048 + d within 40 LSB from d = -1000 to +1000", worst <= 40u);
    bench.verdict("channel 19, whose pad is INN18, is refused while 18 is differential (28.4.7's caution)",
                  !A1::select_channel(ch_out2));
    // The sequence side: ADC2's channel 19 refused by every sequence verb
    // while ADC1's DIFSEL names 18 - enabled, then disabled (a DIFSEL bit
    // stays until a configure() or a release() clears it) - with ADC2's
    // selection kept on 18 (a refusal writes nothing); accepted once
    // ADC1's release() has cleared DIFSEL.
    const uint8_t pair[2] = {ch_out1, ch_out2};
    const bool a2_refused = !A2::select_channel(ch_out2) && !A2::sequence(pair, 2) &&
                            !A2::injected_sequence(on19, 1) && !A2::select_sync(Out2{});
    const bool a2_kept = A2::selected() == ch_out1;
    (void)A1::disable();
    const bool a2_refused_disabled = !A2::select_channel(ch_out2);
    A1::release();
    const bool a2_after = A2::select_channel(ch_out2) && A2::selected() == ch_out2;
    print(serial, "  ADC1's 18 differential: ADC2's 19 refused ", a2_refused ? 1 : 0, ", ADC1 disabled ",
          a2_refused_disabled ? 1 : 0, "; after ADC1's release accepted ", a2_after ? 1 : 0, crlf);
    bench.verdict("ADC2's channel 19 is refused while ADC1's 18 is differential, enabled or disabled, nothing written",
                  a2_refused && a2_kept && a2_refused_disabled);
    bench.verdict("ADC1's release() clears DIFSEL: ADC2's channel 19 accepted after it", a2_after);
    // The DIFSEL side on one converter: ADC1's own sequence holding 19
    // refuses ADC1's channel 18 differential just the same - ADC2 moved off
    // PA5 first, so the refusal can only be ADC1's own; DIFSEL stays 0.
    const bool own_set = A2::select_channel(ch_out1) && A1::init(clock, plain_cfg) && A1::select_channel(ch_out2);
    (void)A1::disable();
    const bool own_refused = !A1::configure(dif) && A1::regs().DIFSEL == 0u;
    A1::release();
    bench.verdict("ADC1's channel 18 made differential is refused while ADC1's own sequence holds 19",
                  own_set && own_refused);
    (void)A2::disable();
    Dac::release();
}

// =============================================================================
// e - the oversampler
// =============================================================================
struct Spread {
    uint32_t mean;
    uint32_t span;
    uint32_t sum;
};
Spread spread(uint16_t count) {
    uint32_t sum = 0;
    uint32_t lo = 0xFFFFFFFFu;
    uint32_t hi = 0;
    for (uint16_t i = 0; i < count; ++i) {
        const uint32_t v = A1::read();
        sum += v;
        lo = v < lo ? v : lo;
        hi = v > hi ? v : hi;
    }
    return {(sum + count / 2u) / count, hi - lo, sum};
}

void te_oversampler() {
    if (!bring_up() || !dac_up()) {
        bench.verdict("the converters and the DAC up", false);
        return;
    }
    (void)Dac::write(0, 2000);
    A1::select(Out1{});
    (void)delay_us(clock, 20);
    const Spread plain = spread(64);
    (void)A1::stop();
    const bool c16 = A1::configure(AdcConfig{.sample = AdcSampleTime::c47_5, .oversample = true,
                                             .ratio = AdcOversampling::x16, .shift = 0});
    const Spread sum16 = spread(64);
    const uint32_t steps16 = A1::result_steps();
    const bool c16s = A1::configure(AdcConfig{.sample = AdcSampleTime::c47_5, .oversample = true,
                                              .ratio = AdcOversampling::x16, .shift = 4});
    const Spread avg16 = spread(64);
    const bool c256 = A1::configure(AdcConfig{.sample = AdcSampleTime::c47_5, .oversample = true,
                                              .ratio = AdcOversampling::x256, .shift = 8});
    const Spread avg256 = spread(16);
    print(serial, "  plain: mean ", plain.mean, " spread ", plain.span, "; x16 no shift: mean ", sum16.mean,
          " (steps ", steps16, ") spread ", sum16.span, "; x16 >> 4: mean ", avg16.mean, " spread ", avg16.span,
          "; x256 >> 8: mean ", avg256.mean, " spread ", avg256.span, crlf);
    // The sum of sixteen is sixteen times the plain mean, taken unrounded
    // from the 64 plain conversions' sum (16 x sum / 64 = sum / 4). The
    // noise: sixteen times a mean of 64 is 16 x 0.66 / 8 = 1.32 counts rms,
    // the mean of 64 sums of sixteen 4 x 0.66 / 8 = 0.33, together 1.36,
    // 6.8 at five sigma; the two roundings 0.5 each: 7.8, so 8.
    const uint32_t sixteen_plain = (plain.sum + 2u) / 4u;
    print(serial, "  x16 mean ", sum16.mean, " against 16 x the plain mean ", sixteen_plain, crlf);
    bench.verdict("x16 unshifted is the 16-bit sum: 16 x the plain mean within 8, result_steps 65536",
                  c16 && steps16 == 65536u &&
                      iabs(static_cast<int32_t>(sum16.mean) - static_cast<int32_t>(sixteen_plain)) <= 8u);
    // Shifted back to 12 bits (rounded to nearest, 28.4.29): the plain
    // mean's rounding 0.5, the shifted mean's 0.5, the shift's own rounding
    // of each conversion 0.5 at most, the plain mean's noise 0.66 / 8 at
    // five sigma 0.41: 1.91, so 2.
    bench.verdict("x16 shifted by 4 and x256 by 8 give the plain mean within 2 LSB",
                  c16s && c256 && iabs(static_cast<int32_t>(avg16.mean) - static_cast<int32_t>(plain.mean)) <= 2u &&
                      iabs(static_cast<int32_t>(avg256.mean) - static_cast<int32_t>(plain.mean)) <= 2u);
    // Averaging sixteen uncorrelated samples divides the noise by four:
    // the averaged spread no wider than the plain one.
    bench.verdict("the averaged spread is no wider than the plain one", avg16.span <= plain.span);
    bench.verdict("an offset is refused while oversampling", !A1::offset(0, ch_out1, 0x100));
    (void)A1::disable();
    Dac::release();
}

// =============================================================================
// f - the offsets
// =============================================================================
void tf_offsets() {
    if (!bring_up() || !dac_up()) {
        bench.verdict("the converters and the DAC up", false);
        return;
    }
    A1::select(Out1{});
    // Signed: 2048 subtracted - 1000 reads near -1048, 3000 near +952.
    const bool o1 = A1::offset(0, ch_out1, 2048);
    const int32_t lo = static_cast<int16_t>(loop_read(0, 1000));
    const int32_t hi = static_cast<int16_t>(loop_read(0, 3000));
    // Saturated: below 2048 reads 0.
    const bool o2 = A1::offset(0, ch_out1, 2048, false, true);
    const uint16_t sat_lo = loop_read(0, 1000);
    // Positive and saturated: 1000 added - 3500 reads 4095.
    const bool o3 = A1::offset(0, ch_out1, 1000, true, true);
    const uint16_t sat_hi = loop_read(0, 3500);
    const uint16_t pos = loop_read(0, 2000);
    const bool dup = A1::offset(1, ch_out1, 100);   // a second offset on the same channel
    (void)A1::offset_off(0);
    print(serial, "  -2048: 1000 -> ", lo, ", 3000 -> ", hi, "; saturated: 1000 -> ", sat_lo, "; +1000 saturated: 3500 -> ",
          sat_hi, ", 2000 -> ", pos, crlf);
    bench.verdict("a negative offset makes the datum signed (1000 - 2048, 3000 - 2048, within 46)",
                  o1 && iabs(lo + 1048) <= loop_bound && iabs(hi - 952) <= loop_bound);
    bench.verdict("saturated, below the offset reads 0; positive and saturated, above full scale reads 4095",
                  o2 && o3 && sat_lo == 0u && sat_hi == 4095u && iabs(static_cast<int32_t>(pos) - 3000) <= loop_bound);
    bench.verdict("a second enabled offset on the same channel is refused (28.6.17)", !dup);
    (void)A1::disable();
    Dac::release();
}

// =============================================================================
// g - the watchdogs
// =============================================================================
void tg_watchdogs() {
    if (!bring_up() || !dac_up()) {
        bench.verdict("the converters and the DAC up", false);
        return;
    }
    A1::select(Out1{});
    const bool w1 = A1::watchdog1(1500, 2500, true, false, true, ch_out1, 1);
    A1::clear_flags(AdcFlag::watchdog1);
    (void)loop_read(0, 2000);
    const bool inside = A1::flag(AdcFlag::watchdog1);
    (void)loop_read(0, 3000);
    const bool outside = A1::flag(AdcFlag::watchdog1);
    // The filter: four consecutive detections before the flag, counted
    // from conversions inside the window.
    (void)A1::watchdog1(1500, 2500, true, false, true, ch_out1, 4);
    (void)loop_read(0, 2000);
    (void)Dac::write(0, 3000);
    (void)delay_us(clock, 20);
    A1::clear_flags(AdcFlag::watchdog1);
    uint8_t first = 0;
    for (uint8_t i = 1; i <= 6u && first == 0u; ++i) {
        (void)A1::read();
        if (A1::flag(AdcFlag::watchdog1)) {
            first = i;
        }
    }
    // A live threshold change: the window moved over 3000.
    (void)A1::watchdog1(1500, 2500, true, false, true, ch_out1, 1);
    (void)A1::watchdog_thresholds(1, 2600, 3400);
    A1::clear_flags(AdcFlag::watchdog1);
    (void)A1::read_settled(2);
    const bool moved = !A1::flag(AdcFlag::watchdog1);
    (void)A1::watchdog1_off();
    // AWD2: a channel mask and 8-bit thresholds on the datum's top bits.
    const bool w2 = A1::watchdog2(1u << ch_out1, 0x60, 0xA0);   // 1536..2575
    A1::clear_flags(AdcFlag::watchdog2);
    (void)loop_read(0, 2000);
    const bool in2 = A1::flag(AdcFlag::watchdog2);
    (void)loop_read(0, 1000);
    const bool out2 = A1::flag(AdcFlag::watchdog2);
    (void)A1::watchdog2(0, 0, 0xFF);
    print(serial, "  AWD1 filter 4: the flag at conversion ", first, crlf);
    bench.verdict("AWD1 on channel 18: quiet inside [1500, 2500], set at 3000", w1 && !inside && outside);
    bench.verdict("AWD1's filter of 4: the flag on the fourth out-of-window conversion", first == 4u);
    bench.verdict("a live threshold change takes 3000 inside the new window", moved);
    bench.verdict("AWD2's mask and 8-bit window: quiet at 2000, set at 1000", w2 && !in2 && out2);
    (void)A1::disable();
    Dac::release();
}

// =============================================================================
// h - the injected group
// =============================================================================
/// The regular group's next datum after the FIFO is drained: a conversion
/// that ends after this call (with OVRMOD = 0 the FIFO keeps its three
/// oldest data, so the first read after an injected sequence may be one
/// taken before it).
std::optional<uint16_t> regular_fresh() {
    A1::clear_flags(AdcFlag::overrun);
    for (uint8_t i = 0; i < 4u && A1::ready(); ++i) {
        (void)A1::result();
    }
    if (!wait_until<Ruler>([] { return A1::ready(); }, 1000u)) {
        return std::nullopt;
    }
    return A1::result();
}

struct VrefPair {
    int32_t injected;
    int32_t regular;
    bool ok;
};
/// VREFINT converted by the injected group over a regular group that
/// converts VREFINT for ever, then the regular group's next datum: one
/// input, one sampling time, one load on VREF+, both groups.
VrefPair vrefint_both_groups() {
    const uint8_t only[1] = {17};
    A1::select(AdcInput::vrefint);
    A1::start();
    const bool js = A1::injected_sequence(only, 1);
    A1::clear_flags(AdcFlag::injected_done | AdcFlag::injected_converted);
    A1::start_injected();
    const bool jd = wait_until<Ruler>([] { return A1::injected_done(); }, 1000u);
    const int32_t inj = A1::injected_result(0);
    const std::optional<uint16_t> reg = regular_fresh();
    (void)A1::stop();
    return {inj, reg ? static_cast<int32_t>(*reg) : 0, js && jd && reg.has_value()};
}

void th_injected() {
    // Every channel at 640.5 cycles (10.2 us), past VREFINT's 4.3 us
    // minimum (DS14258 table 26), so the converter's pace is the same
    // whichever channel the regular group converts.
    if (!bring_up(AdcConfig{.continuous = true, .sample = AdcSampleTime::c640_5}) || !dac_up()) {
        bench.verdict("the converters and the DAC up", false);
        return;
    }
    (void)Dac::write(0, 1000);
    (void)C12::internal(AdcInput::vrefint, true);
    (void)delay_us(clock, 20);   // VREFINT's buffer starts in 4.4 us (table 26)
    A1::select(Out1{});
    A1::start();   // the regular group converts PA4 for ever
    const uint8_t inj[2] = {17, ch_out1};
    const bool js = A1::injected_sequence(inj, 2);
    A1::start_injected();
    const bool jdone = wait_until<Ruler>([] { return A1::injected_done(); }, 1000u);
    const int32_t j1 = A1::injected_result(0);
    const int32_t j2 = A1::injected_result(1);
    // The regular group runs on after the injected one.
    const std::optional<uint16_t> reg = regular_fresh();
    const bool still = A1::converting();
    (void)A1::stop();
    // VREFINT in both groups, the DAC's two channels enabled (as above),
    // then disabled. Each channel draws about 170 uA from VREF+ buffered,
    // as here (table 98's IDDV(DAC), typical); where the board feeds VREF+ through a resistor
    // the reference sags by that current times the resistor, and VREFINT's
    // count rises by the same ratio. After each change 500 us are waited:
    // seven time constants of the 100-pin board's 47 Ohm into 1.5 uF, the
    // largest VREF+ capacitor DS14258 table 108 names (the bench boards'
    // own capacitor is not on this page).
    (void)delay_us(clock, 500);
    const VrefPair on = vrefint_both_groups();
    Dac::release();
    (void)delay_us(clock, 500);
    const VrefPair off = vrefint_both_groups();
    const uint16_t vref_on = A1::vdda_mv(static_cast<uint16_t>(on.regular));
    const uint16_t vref_off = A1::vdda_mv(static_cast<uint16_t>(off.regular));
    print(serial, "  injected over PA4: VREFINT ", j1, ", PA4 ", j2, "; regular after it ", reg ? *reg : 0u, crlf);
    print(serial, "  VREFINT injected / regular: DAC on ", on.injected, " / ", on.regular, ", DAC off ", off.injected, " / ",
          off.regular, "; VREF+ ", vref_on, " mV with the DAC on, ", vref_off, " mV off (printed)", crlf);
    bench.verdict("the injected sequence over a running regular group: VREFINT in JDR1 (as the regular group "
                  "reads it, within 5) and PA4 in JDR2",
                  js && jdone && on.ok && iabs(j1 - on.regular) <= repeat_bound &&
                      iabs(j2 - 1000) <= loop_bound);
    bench.verdict("the regular group resumes after it (28.4.19)",
                  still && reg.has_value() && iabs(static_cast<int32_t>(*reg) - 1000) <= loop_bound);
    bench.verdict("VREFINT reads the same in both groups within 5, with the DAC on and off",
                  on.ok && off.ok && iabs(on.injected - on.regular) <= repeat_bound &&
                      iabs(off.injected - off.regular) <= repeat_bound);
    (void)C12::internal(AdcInput::vrefint, false);
    (void)A1::disable();
    Dac::release();
}

// =============================================================================
// i, j - the stream
// =============================================================================
// The ramp the DAC plays: 26 levels 128 codes apart, inside the buffered
// output's 0.2 V .. VDDA - 0.2 V (248..3848 codes at 3.3 V). 128 is more
// than twice the loop's bound, so a sample within 46 of one level cannot be
// within 46 of its neighbour: a gap or a repeat cannot pass for the next.
constexpr uint32_t ramp_len = 26;
constexpr uint32_t ramp_step = 128;
constexpr uint32_t ramp_base = 400;
alignas(4) uint32_t ramp[ramp_len];   // filled in main(): ramp_base + ramp_step x k
/// The same ramp packed two samples a word for the double-data mode
/// (30.4.9): DHR low, DHRB high.
alignas(4) uint32_t ramp_pairs[ramp_len / 2u];

// TIM2 at 250 MHz, 500 counts a period: 500 ksps. Its update (TRGO) moves
// the DAC to the next level; its OC2REF falls at count 375, 1.5 us after,
// and that edge starts a conversion (24.5 + 12.5 ADC cycles, 592 ns).
constexpr uint32_t tim_period = 500;
constexpr uint32_t tim_adc_at = 375;

using Player = DmaLoopEngine<1, 0, uint32_t>;
using AdcRing = DmaRxEngine<1, 1, uint16_t>;
constexpr uint32_t ring_len = 512;
alignas(4) uint16_t adc_ring[ring_len];
using AdcView = HardwareRing<adc_ring, AdcRing>;

struct IsrTally {
    volatile uint32_t entries;
    volatile uint32_t cycles;
    void reset() {
        entries = 0;
        cycles = 0;
    }
};
IsrTally ring_tally{};
IsrTally player_tally{};
volatile bool streaming = false;

// ---- the copy load: fourteen copy engines --------------------------------------------------

/// The copy load (copy_load_h5.hpp): its settle bounded once for every suite.
template <uint8_t n, uint8_t ch>
using Load = h5load::Load<Ruler, n, ch>;
using h5load::LoadSet;

using Copies = LoadSet<Load<1, 2>, Load<1, 3>, Load<1, 4>, Load<1, 5>, Load<1, 6>, Load<1, 7>, Load<2, 0>, Load<2, 1>,
                       Load<2, 2>, Load<2, 3>, Load<2, 4>, Load<2, 5>, Load<2, 6>, Load<2, 7>>;
static_assert(Copies::count == 14u);

struct StreamResult {
    uint32_t samples;
    uint32_t bad;          ///< samples off every level by more than the bound
    uint32_t breaks;       ///< samples not the level after the previous one
    uint32_t first_break;  ///< the index of the first break, or 0xFFFFFFFF
    uint32_t laps;
    uint32_t player_laps;
    uint32_t overruns;     ///< the consumer's view: laps it did not keep up with
    uint32_t span;         ///< core cycles from the first trigger to the last sample
    bool adc_overrun;
    bool dac_underrun;
    uint32_t ring_faults;
    uint32_t player_faults;
    uint32_t copies;
    bool copies_ok;
    uint32_t head[6];
    uint16_t icache_misses;   ///< the instruction cache's miss monitor over the window (saturates at 65535)
    uint32_t icache_hits;
};

/// The level a sample is nearest, and how far from it.
uint32_t level_of(uint16_t s, uint32_t& off) {
    const int32_t k = (static_cast<int32_t>(s) - static_cast<int32_t>(ramp_base) + static_cast<int32_t>(ramp_step / 2u)) /
                      static_cast<int32_t>(ramp_step);
    const uint32_t lk = k < 0 ? 0u : (k >= static_cast<int32_t>(ramp_len) ? ramp_len - 1u : static_cast<uint32_t>(k));
    off = iabs(static_cast<int32_t>(s) - static_cast<int32_t>(ramp[lk]));
    return lk;
}

/// How a stream run is set up: the double-data mode, and the levels of
/// the ring, the player and the copies.
struct StreamSetup {
    bool doubled = false;
    DmaPriority ring = DmaPriority::high;
    DmaPriority player = DmaPriority::low_weight_high;
    DmaPriority copies = DmaPriority::low_weight_low;
};

using T2 = Tim<2>;

/// The stream's parts as letter i runs them, nothing started: TIM2 pacing
/// the DAC and the ADC, the DAC's player bound over the ramp, ADC1 on PA4
/// bound to its ring, the flags cleared. False when a part refused.
bool stream_parts(const StreamSetup& setup) {
    T2::init();
    (void)T2::configure({.prescaler = 0, .period = tim_period - 1u});
    (void)T2::output_channel(1, {.mode = TimOutputMode::pwm1, .compare = tim_adc_at, .preload = true});
    (void)T2::master(TimMasterMode::update);

    Dac::release();
    (void)Dac::init(clock);
    Dac::claim_pad(0);
    const bool dc = Dac::configure(
        0, {.trigger_enable = true, .trigger = DacTrigger::tim2_trgo, .dma = true, .dma_double = setup.doubled});
    const bool ds = setup.doubled ? Dac::claim_stream<0, Player>(ramp_pairs, setup.player)
                                  : Dac::claim_stream<0, Player>(ramp, setup.player);
    const bool de = Dac::enable(0, true);
    Dac::clear_underrun(0);

    (void)A1::disable();
    const bool ai = A1::init(clock, AdcConfig{.trigger = AdcTrigger::tim2_oc2, .edge = AdcEdge::falling,
                                              .sample = AdcSampleTime::c24_5});
    Out1::claim();
    (void)A1::select_channel(ch_out1);
    const bool as = A1::claim_stream<AdcRing>(adc_ring, setup.ring);
    A1::clear_flags(AdcFlag::all);
    return dc && ds && de && ai && as;
}

template <bool load>
StreamResult run_stream(uint32_t n, const StreamSetup& setup = {}) {
    StreamResult r{};
    r.first_break = 0xFFFFFFFFu;
    if (!stream_parts(setup)) {
        return r;
    }
    if constexpr (load) {
        Copies::prime();
        Copies::arm(setup.copies);
    }
    ring_tally.reset();
    player_tally.reset();
    const uint32_t ring_faults0 = AdcRing::faults();
    const uint32_t player_faults0 = Player::faults();
    AdcView::clear();
    AdcView::clear_overruns();
    streaming = true;
    Icache::monitors_start();
    const bool ps = setup.doubled ? Player::start(ramp_pairs) : Player::start(ramp);
    const bool rs = AdcRing::start();
    A1::start();
    const uint32_t t0 = CycleCounter::now();
    T2::enable(true);

    uint32_t expect = 0xFFFFFFFFu;
    // Room for every sample at the pace, twice over, before giving up.
    const uint32_t budget = 2u * n * tim_period + SysClock::hz / 100u;
    while (r.samples < n && CycleCounter::now() - t0 < budget) {
        const std::span<const uint16_t> run = AdcView::read_span();
        for (const uint16_t s : run) {
            if (r.samples < 6u) {
                r.head[r.samples] = s;
            }
            uint32_t off = 0;
            const uint32_t lk = level_of(s, off);
            if (off > loop_bound) {
                r.bad = r.bad + 1u;
            }
            // The first three samples are the start's: the first conversion
            // may come before the first update reached the DAC (OC2 falls in
            // the first period, TRGO ends it), then the level preloaded.
            if (r.samples >= 3u && expect != 0xFFFFFFFFu && lk != expect) {
                r.breaks = r.breaks + 1u;
                if (r.first_break == 0xFFFFFFFFu) {
                    r.first_break = r.samples;
                }
            }
            expect = (lk + 1u) % ramp_len;
            r.samples = r.samples + 1u;
        }
        if (!run.empty() && !AdcView::consume(static_cast<uint32_t>(run.size()))) {
            r.overruns = r.overruns + 1u;
        }
        if constexpr (load) {
            Copies::pump();
        }
    }
    r.span = CycleCounter::now() - t0;
    Icache::monitors_stop();
    r.icache_misses = Icache::misses();
    r.icache_hits = Icache::hits();
    T2::enable(false);
    (void)A1::stop();
    r.adc_overrun = A1::overrun();
    r.dac_underrun = Dac::underrun(0);
    AdcRing::stop();
    Dac::release();   // DMAEN cleared before the channel stops
    Player::stop();
    streaming = false;
    r.laps = AdcRing::laps();
    r.player_laps = Player::laps();
    r.overruns = r.overruns + AdcView::overruns();
    r.ring_faults = AdcRing::faults() - ring_faults0;
    r.player_faults = Player::faults() - player_faults0;
    if constexpr (load) {
        r.copies = Copies::blocks();
        r.copies_ok = Copies::settle_and_check();
    }
    T2::release();
    (void)A1::disable();
    (void)ps;
    (void)rs;
    return r;
}

void print_stream(const StreamResult& r) {
    print(serial, "  samples ", r.samples, " (head ", r.head[0], " ", r.head[1], " ", r.head[2], " ", r.head[3], " ",
          r.head[4], " ", r.head[5], "), off the levels ", r.bad, ", out of order ", r.breaks);
    if (r.first_break != 0xFFFFFFFFu) {
        print(serial, " (first at ", r.first_break, ")");
    }
    print(serial, crlf);
    print(serial, "  ring laps ", r.laps, ", its vector ", ring_tally.entries, " entries, ", ring_tally.cycles,
          " cycles (", ring_tally.entries != 0u ? ring_tally.cycles / ring_tally.entries : 0u, " an entry); player laps ",
          r.player_laps, ", its vector ", player_tally.entries, " entries, ", player_tally.cycles, " cycles", crlf);
    print(serial, "  span ", r.span, " cycles (", r.samples != 0u ? r.span / r.samples : 0u,
          " a sample); view overruns ", r.overruns, ", OVR ", r.adc_overrun ? 1 : 0, ", DMAUDR1 ",
          r.dac_underrun ? 1 : 0, ", faults ", r.ring_faults, "/", r.player_faults, crlf);
    // The instruction cache's monitors across the window (8.4.12), printed
    // to be compared image against image: whether the vectors' lines are
    // evicted between laps (adc.md and dac.md, the cost that moves with
    // the layout).
    print(serial, "  instruction cache over the window: ", r.icache_misses, " misses, ", r.icache_hits, " hits",
          crlf);
}

bool stream_whole(const StreamResult& r, uint32_t n) {
    return r.samples == n && r.bad == 0u && r.breaks == 0u && r.overruns == 0u && !r.adc_overrun && !r.dac_underrun &&
           r.ring_faults == 0u && r.player_faults == 0u;
}

void ti_stream() {
    constexpr uint32_t n = 16384;
    if (!drain_console()) {
        bench.verdict("the console drained before the window", false);
        return;
    }
    const StreamResult r = run_stream<false>(n);
    print_stream(r);
    bench.verdict("every sample of 16384 is the ramp's next level, none off a level, no overrun or underrun",
                  stream_whole(r, n));
    // The ring interrupts at its half and at its end, the player at each
    // lap: 16384 samples are 32 laps of 512 (the ring was read at the last
    // sample, the conversions stopped there: 32 laps, the last perhaps not
    // yet counted, +1 for a lap begun), and n + 3 triggers over 26 levels.
    bench.verdict("two ring interrupts a lap, laps = samples / 512 (+1 begun)",
                  (r.laps == n / ring_len || r.laps == n / ring_len + 1u) &&
                      (ring_tally.entries == 2u * r.laps || ring_tally.entries == 2u * r.laps + 1u));
    bench.verdict("one player interrupt a lap, laps = triggers / 26",
                  player_tally.entries == r.player_laps && r.player_laps >= n / ramp_len - 1u &&
                      r.player_laps <= n / ramp_len + 2u);
    // The double-data mode: the same ramp, two samples a word, one DMA
    // request every second trigger (30.4.9) - the player's laps are still
    // a lap of the ramp, thirteen words.
    if (!drain_console()) {
        return;
    }
    const StreamResult d = run_stream<false>(n, {.doubled = true});
    print(serial, "  double-data mode:", crlf);
    print_stream(d);
    bench.verdict("double-data mode: every sample of 16384 is the ramp's next level, half the requests",
                  stream_whole(d, n) && player_tally.entries == d.player_laps &&
                      d.player_laps >= n / ramp_len - 1u && d.player_laps <= n / ramp_len + 2u);
}

void tj_contention() {
    constexpr uint32_t n = 16384;
    if (!drain_console()) {
        bench.verdict("the console drained before the window", false);
        return;
    }
    const StreamResult r = run_stream<true>(n);
    print_stream(r);
    print(serial, "  copies: ", r.copies, " blocks of 2 Kbytes while the stream ran", crlf);
    bench.verdict("under fourteen copies every sample of 16384 is the ramp's next level, no overrun or underrun",
                  stream_whole(r, n));
    bench.verdict("two ring interrupts a lap and one player interrupt a lap, under the load",
                  (ring_tally.entries == 2u * r.laps || ring_tally.entries == 2u * r.laps + 1u) &&
                      player_tally.entries == r.player_laps);
    // The load is real. The floor is what the copies move during the
    // stream (16384 samples at 500 ksps: 32.8 ms, 8.19 M cycles) at the
    // slowest word-beat rate test_stm32h5_dma's letter e measured for one
    // copy engine - 1.33 bytes a cycle, a channel with an 8-byte FIFO, as
    // six of the fourteen are (channels 0..3 of each controller, RM0481
    // table 140) - times 0.87, the share a copy kept
    // when the core's polling loop took turns with it at the bus matrix
    // (2.41 against 2.76 bytes a cycle, the same letter): 8.19 M x 1.33 x
    // 0.87 / 2048 = 4630 blocks, so 4600. Fourteen engines keep the bus at
    // least as busy as one, so the floor holds while they run throughout,
    // and fails for a load that stopped before about three fifths of the
    // window at the 1.85 bytes a cycle the copies reach here. Each engine
    // copies one source over one destination again and again: its last
    // block is checked, with no transfer error counted.
    bench.verdict("the copies ran throughout (more than 4600 blocks), each engine's last block exact, no fault",
                  r.copies > 4600u && r.copies_ok);
    // The knob turned down: the ring and the player at low_weight_low, the
    // copies at high (printed, not judged), then the stream alone again.
    if (!drain_console()) {
        return;
    }
    const StreamResult lo = run_stream<true>(4096u, {.ring = DmaPriority::low_weight_low,
                                                     .player = DmaPriority::low_weight_low,
                                                     .copies = DmaPriority::high});
    print(serial, "  ring and player at low_weight_low, copies at high (the knob turned down; printed, not judged):",
          crlf);
    print_stream(lo);
    const StreamResult after = run_stream<false>(4096u);
    print(serial, "  the stream alone after it:", crlf);
    print_stream(after);
    bench.verdict("after it the stream, set up again, is whole", stream_whole(after, 4096u) && lo.copies_ok);
}

// =============================================================================
// n - the overrun's recovery: restart_stream()
// =============================================================================

/// Samples read from the stream's view and judged as letter i judges them:
/// each against the nearest level, and each the level after the one before
/// it from the sample `skip` on.
struct Judged {
    uint32_t samples = 0;
    uint32_t bad = 0;
    uint32_t breaks = 0;
    uint32_t first_break = 0xFFFFFFFFu;
    uint32_t overruns = 0;
    uint32_t expect = 0xFFFFFFFFu;
    uint32_t head[6] = {};
};

/// Read `n` more samples into `j` from the view, at most letter i's budget
/// for them (twice the pace, and 10 ms).
void read_judged(Judged& j, uint32_t n, uint32_t skip) {
    const uint32_t want = j.samples + n;
    const uint32_t t0 = CycleCounter::now();
    const uint32_t budget = 2u * n * tim_period + SysClock::hz / 100u;
    while (j.samples < want && CycleCounter::now() - t0 < budget) {
        const std::span<const uint16_t> run = AdcView::read_span();
        uint32_t used = 0;
        for (const uint16_t s : run) {
            if (j.samples >= want) {
                break;
            }
            if (j.samples < 6u) {
                j.head[j.samples] = s;
            }
            uint32_t off = 0;
            const uint32_t lk = level_of(s, off);
            if (off > loop_bound) {
                j.bad = j.bad + 1u;
            }
            if (j.samples >= skip && j.expect != 0xFFFFFFFFu && lk != j.expect) {
                j.breaks = j.breaks + 1u;
                if (j.first_break == 0xFFFFFFFFu) {
                    j.first_break = j.samples;
                }
            }
            j.expect = (lk + 1u) % ramp_len;
            j.samples = j.samples + 1u;
            used = used + 1u;
        }
        if (used != 0u && !AdcView::consume(used)) {
            j.overruns = j.overruns + 1u;
        }
    }
}

/// One staged overrun and its recovery.
struct Restart {
    bool parts;         ///< the stream's parts set up
    bool before_ok;     ///< the 256 samples before the hold whole
    bool held;          ///< SUSPF read while the hold stood
    bool overran;       ///< OVR standing at the hold's end
    bool restarted;     ///< restart_stream() answered true
    bool ovr_down;      ///< OVR clear after it
    uint32_t stale;     ///< elements in the ring before any trigger after the restart
    Judged after;       ///< the 4096 samples from the restart's first
    bool ovr_end;       ///< OVR at the end of the 4096
    uint32_t faults;    ///< the ring's transfer errors over the run
};

/// The stream of letter i alone; 256 samples read; then the ring's channel
/// (GPDMA1 channel 1) suspended for 100 us (CxCR.SUSP, 16.4.4): 50
/// conversions at 500 ksps against the converter's three-stage FIFO
/// (28.4.26) and the channel's own FIFO of 8 bytes (four samples), so OVR
/// rises, and with OVRMOD = 0 the three oldest unserved conversions stay in
/// the FIFO with the requests blocked until OVR is cleared (28.4.26). With
/// `resume`, the channel runs again before the recovery (a starvation that
/// ended); without, it is still suspended when the recovery begins (one that
/// lasts). Then adc.md's recovery runs as the page prints it:
/// restart_stream<Ring>(), then View::clear(), and 4096 samples are judged
/// from the first. With `freeze` - the instrument's, not a program's step -
/// TIM2 is stopped across the recovery, so no conversion follows it until
/// TIM2 runs again, and what the ring holds before then can only be data
/// converted before the recovery: counted exactly. Without it the trigger
/// runs on, as in a program, and stale data would show as a sample out of
/// the ramp's order at the head (one chance in 26 of landing on the right
/// level, which the frozen case does not leave).
Restart restart_once(bool resume, bool freeze) {
    Restart o{};
    o.parts = stream_parts({});
    if (!o.parts) {
        return o;
    }
    const uint32_t faults0 = AdcRing::faults();
    ring_tally.reset();
    player_tally.reset();
    AdcView::clear();
    AdcView::clear_overruns();
    streaming = true;
    (void)Player::start(ramp);
    (void)AdcRing::start();
    A1::start();
    T2::enable(true);
    Judged before{};
    // The first three samples are the cold start's (letter i's reason).
    read_judged(before, 256u, 3u);
    o.before_ok = before.samples == 256u && before.bad == 0u && before.breaks == 0u && before.overruns == 0u;

    // SUSP written with EN clear, as DmaChannel::reset() writes it (a write
    // of EN = 0 is ignored on a running channel, 16.8.9).
    DMA_Channel_TypeDef& ch = DmaChannel<1, 1>::regs();
    const uint32_t cr = ch.CCR;
    ch.CCR = (cr & ~DMA_CCR_EN) | DMA_CCR_SUSP;
    spin_us<Ruler>(100);
    o.held = (ch.CSR & DMA_CSR_SUSPF) != 0u;
    o.overran = A1::overrun();
    if (resume) {
        ch.CCR = cr & ~(DMA_CCR_EN | DMA_CCR_SUSP);
        ch.CFCR = DMA_CFCR_SUSPF;
        spin_us<Ruler>(10);
    }
    if (freeze) {
        // No trigger from here: a conversion begun at the last edge ends
        // within its 37 ADC cycles at 62.5 MHz (592 ns); 2 us are waited.
        T2::enable(false);
        spin_us<Ruler>(2);
    }
    o.restarted = A1::restart_stream<AdcRing>();
    AdcView::clear();
    AdcView::clear_overruns();
    o.ovr_down = !A1::overrun();
    if (freeze) {
        // 20 us with TIM2 stopped: anything the ring holds now was converted
        // before the recovery.
        spin_us<Ruler>(20);
        o.stale = AdcView::count();
        T2::enable(true);
    }
    // Judged from the first: TIM2 runs, or only paused, so its updates (the
    // DAC's next level) and its OC2 edges (a conversion) go on alternating,
    // and every sample after the first is the level after the one before
    // it - no sample after the restart is exempt.
    read_judged(o.after, 4096u, 0u);

    T2::enable(false);
    (void)A1::stop();
    o.ovr_end = A1::overrun();
    AdcRing::stop();
    Dac::release();   // DMAEN cleared before the channel stops
    Player::stop();
    streaming = false;
    o.after.overruns = o.after.overruns + AdcView::overruns();
    o.faults = AdcRing::faults() - faults0;
    T2::release();
    (void)A1::disable();
    return o;
}

void print_restart(const char* name, const Restart& o) {
    print(serial, "  ", name, ": parts ", o.parts ? 1 : 0, ", the 256 before ", o.before_ok ? "whole" : "NOT whole",
          "; SUSPF ", o.held ? 1 : 0, ", OVR ", o.overran ? 1 : 0, "; restart_stream() ", o.restarted ? 1 : 0,
          ", OVR after it ", o.ovr_down ? 0 : 1, "; in the ring before any trigger ", o.stale, crlf);
    print(serial, "    after: samples ", o.after.samples, " (head ", o.after.head[0], " ", o.after.head[1], " ",
          o.after.head[2], " ", o.after.head[3], " ", o.after.head[4], " ", o.after.head[5], "), off the levels ",
          o.after.bad, ", out of order ", o.after.breaks);
    if (o.after.first_break != 0xFFFFFFFFu) {
        print(serial, " (first at ", o.after.first_break, ")");
    }
    print(serial, ", view overruns ", o.after.overruns, ", OVR at the end ", o.ovr_end ? 1 : 0, ", faults ", o.faults,
          crlf);
}

void tn_restart() {
    if (!drain_console()) {
        bench.verdict("the console drained before the window", false);
        return;
    }
    const Restart a = restart_once(true, true);
    print_restart("TIM2 stopped, the channel resumed before the recovery", a);
    if (!drain_console()) {
        return;
    }
    const Restart b = restart_once(false, true);
    print_restart("TIM2 stopped, the channel still suspended at the recovery", b);
    if (!drain_console()) {
        return;
    }
    const Restart c = restart_once(true, false);
    print_restart("as a program runs it, the channel resumed before the recovery", c);
    if (!drain_console()) {
        return;
    }
    const Restart d = restart_once(false, false);
    print_restart("as a program runs it, the channel still suspended at the recovery", d);
    const auto staged = [](const Restart& o) { return o.parts && o.before_ok && o.held && o.overran; };
    bench.verdict("the stage: the stream whole for 256 samples, then 100 us of a suspended ring channel (SUSPF) "
                  "overruns the converter (OVR), all four cases",
                  staged(a) && staged(b) && staged(c) && staged(d));
    bench.verdict("restart_stream() answers true and leaves OVR clear, all four cases",
                  a.restarted && b.restarted && c.restarted && d.restarted && a.ovr_down && b.ovr_down &&
                      c.ovr_down && d.ovr_down);
    bench.verdict("nothing converted before the recovery reaches the restarted ring: with TIM2 stopped it holds no "
                  "element before the first trigger after the restart, both cases",
                  a.stale == 0u && b.stale == 0u);
    constexpr uint32_t n = 4096;
    const auto whole = [](const Restart& o) {
        return o.after.samples == n && o.after.bad == 0u && o.after.breaks == 0u && o.after.overruns == 0u &&
               !o.ovr_end && o.faults == 0u;
    };
    bench.verdict("the 4096 samples from the restart's first are the ramp's levels in order, none off a level, no "
                  "overrun or transfer error, all four cases (two as a program runs the recovery, TIM2 running)",
                  whole(a) && whole(b) && whole(c) && whole(d));
}

// =============================================================================
// o - a one-shot DMA block (DMACFG = 0)
// =============================================================================
// The stream of letter i with the converter's DMA in its ONE-SHOT mode
// (AdcConfig::dma = one_shot, 28.4.26) and the ring's engine on its one-shot
// shape (DmaRxEngine::arm() without storage, then start(run)): a block of a
// fixed count, then nothing. 28.4.26: once the channel's last transfer is
// made the converter issues no request, freezes ADC_DR and aborts any
// conversion - "this avoids generating an overrun error if there are still
// conversions which are started". So after the block TIM2 runs on for
// 1 ms (500 more triggers): no OVR, nothing written past the block.
constexpr uint32_t block_len = 1000;
constexpr uint16_t canary = 0xA5A5;
alignas(4) uint16_t block[block_len + 4u];

void to_oneshot() {
    if (!drain_console()) {
        bench.verdict("the console drained before the window", false);
        return;
    }
    for (uint16_t& v : block) {
        v = canary;
    }
    // Letter i's parts, the converter's DMA one-shot.
    T2::init();
    (void)T2::configure({.prescaler = 0, .period = tim_period - 1u});
    (void)T2::output_channel(1, {.mode = TimOutputMode::pwm1, .compare = tim_adc_at, .preload = true});
    (void)T2::master(TimMasterMode::update);
    Dac::release();
    (void)Dac::init(clock);
    Dac::claim_pad(0);
    const bool dc = Dac::configure(0, {.trigger_enable = true, .trigger = DacTrigger::tim2_trgo, .dma = true});
    const bool ds = Dac::claim_stream<0, Player>(ramp, DmaPriority::low_weight_high);
    const bool de = Dac::enable(0, true);
    Dac::clear_underrun(0);
    (void)A1::disable();
    const bool ai = A1::init(clock, AdcConfig{.trigger = AdcTrigger::tim2_oc2, .edge = AdcEdge::falling,
                                              .dma = AdcDma::one_shot, .sample = AdcSampleTime::c24_5});
    Out1::claim();
    (void)A1::select_channel(ch_out1);
    A1::clear_flags(AdcFlag::all);
    AdcRing::arm(A1::data_address(), A1::dma_request, DmaPriority::high);
    const uint32_t faults0 = AdcRing::faults();
    const bool bs = AdcRing::start(std::span<uint16_t>(block, block_len));
    ring_tally.reset();
    player_tally.reset();
    streaming = true;
    (void)Player::start(ramp);
    A1::start();
    const uint32_t t0 = CycleCounter::now();
    T2::enable(true);
    // 1000 conversions at 500 ksps: 2 ms; twice that and 10 ms more.
    const bool filled = wait_until<Ruler>([] { return AdcRing::idle(); }, 2u * 2'000u + 10'000u);
    const uint32_t fill_cycles = CycleCounter::now() - t0;
    spin_us<Ruler>(1'000);
    const bool ovr = A1::overrun();
    const bool converting_after = A1::converting();
    T2::enable(false);
    (void)A1::stop();
    Dac::release();
    Player::stop();
    streaming = false;
    const uint32_t faults = AdcRing::faults() - faults0;
    T2::release();
    (void)A1::disable();
    // The block judged as letter i judges the ring: every sample within the
    // loop's bound of a level, each the level after the one before it from
    // the fourth (the first three are the cold start's).
    uint32_t bad = 0, breaks = 0, expect = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < block_len; ++i) {
        uint32_t off = 0;
        const uint32_t lk = level_of(block[i], off);
        bad += off > loop_bound ? 1u : 0u;
        if (i >= 3u && expect != 0xFFFFFFFFu && lk != expect) {
            ++breaks;
        }
        expect = (lk + 1u) % ramp_len;
    }
    const bool canaries = block[block_len] == canary && block[block_len + 1u] == canary &&
                          block[block_len + 2u] == canary && block[block_len + 3u] == canary;
    print(serial, "  one-shot block of ", block_len, ": filled ", filled ? 1 : 0, " in ", fill_cycles,
          " cycles, off the levels ", bad, ", out of order ", breaks, "; its vector ", ring_tally.entries,
          " entries; 1 ms after it OVR ", ovr ? 1 : 0, ", ADSTART ", converting_after ? 1 : 0, ", past the block ",
          canaries ? "untouched" : "WRITTEN", ", faults ", faults, crlf);
    bench.verdict("the parts set up: the player, the converter's DMA one-shot, the engine's one-shot run",
                  dc && ds && de && ai && bs);
    // 1000 triggers at 500 cycles each, the first at most a period late:
    // 500 000 .. 501 000 cycles and the engine's last beat, a few hundred.
    bench.verdict("the block filled once and the channel stopped by itself (idle), in 1000 trigger periods",
                  filled && fill_cycles >= 499'000u && fill_cycles <= 502'000u);
    bench.verdict("every sample of the block is the ramp's next level, none off a level",
                  bad == 0u && breaks == 0u);
    bench.verdict("after the block no request and no overrun (28.4.26): 500 more triggers, OVR clear, nothing "
                  "written past the block, no transfer error",
                  !ovr && canaries && faults == 0u);
}

// =============================================================================
// u - the DAC's underrun interrupt
// =============================================================================
// Letter i's player alone (the DAC paced by TIM2, a request a trigger) with
// DMAUDRIE1 set, then its channel (GPDMA1 channel 0) suspended for 100 us
// (CxCR.SUSP, 16.4.4). RM0481 30.4.9, "DMA underrun": the DAC's request is
// not queued - a trigger that comes before the previous request was
// acknowledged issues no new one and sets DMAUDR1, and the channel
// "continues to convert old data"; with DMAUDRIE1 each setting is an
// interrupt. So across the hold: the first trigger moves the DHR the
// channel loaded last into DOR and raises the request nobody answers, and
// every trigger after it is an underrun - DOR takes at most two values,
// and DAC1's vector (Dac::isr(), which clears the flag) is entered once a
// trigger but the first. When the channel resumes it answers the request
// still standing, and the next trigger issues a new one: the walk goes on
// (with the hold's levels lost - why 30.4.9 tells the program to set both
// sides up again). A second hold with the vector closed leaves DMAUDR1
// standing to be read, and what the channel does after it with the flag
// still set is printed (the chapter says nothing of it). Then the
// program's recovery as 30.4.9 and dac.md give it: release(),
// claim_stream(), enable(), the engine's start(), the trigger stopped
// across it.
volatile uint32_t dac_entries = 0;
volatile uint32_t dac_flags = 0;

/// Distinct DOR values seen over `us` microseconds, up to 26 (the ramp's
/// levels); one when the channel holds its old data.
uint32_t dor_levels(uint32_t us) {
    uint32_t seen = 0;
    uint32_t mask = 0;
    const uint32_t t0 = CycleCounter::now();
    while (CycleCounter::now() - t0 < us * (SysClock::hz / 1'000'000u)) {
        const uint16_t v = Dac::output(0);
        if (v >= ramp_base && (v - ramp_base) % ramp_step == 0u) {
            const uint32_t k = (v - ramp_base) / ramp_step;
            if (k < ramp_len && (mask & (1u << k)) == 0u) {
                mask |= 1u << k;
                ++seen;
            }
        } else if ((mask & (1u << 31)) == 0u) {
            mask |= 1u << 31;
            ++seen;
        }
    }
    return seen;
}

bool player_up(bool underrun_irq) {
    Dac::release();
    (void)Dac::init(clock);
    Dac::claim_pad(0);
    const bool dc = Dac::configure(0, {.trigger_enable = true, .trigger = DacTrigger::tim2_trgo, .dma = true,
                                       .underrun_interrupt = underrun_irq});
    const bool ds = Dac::claim_stream<0, Player>(ramp, DmaPriority::low_weight_high);
    const bool de = Dac::enable(0, true);
    Dac::clear_underrun(0);
    return dc && ds && de && Player::start(ramp);
}

/// One hold of the player's channel: SUSP for 100 us (CxCR.SUSP written
/// with EN clear, letter n's way), the distinct DOR values read across it,
/// SUSPF read at its end, then the channel resumed.
struct Hold {
    uint32_t levels;
    bool held;
};
Hold hold_player() {
    DMA_Channel_TypeDef& ch = DmaChannel<1, 0>::regs();
    const uint32_t cr = ch.CCR;
    ch.CCR = (cr & ~DMA_CCR_EN) | DMA_CCR_SUSP;
    Hold h{};
    h.levels = dor_levels(100u);
    h.held = (ch.CSR & DMA_CSR_SUSPF) != 0u;
    ch.CCR = cr & ~(DMA_CCR_EN | DMA_CCR_SUSP);
    ch.CFCR = DMA_CFCR_SUSPF;
    return h;
}

void tu_underrun() {
    if (!drain_console()) {
        bench.verdict("the console drained before the window", false);
        return;
    }
    T2::init();
    (void)T2::configure({.prescaler = 0, .period = tim_period - 1u});
    (void)T2::master(TimMasterMode::update);
    streaming = true;
    const bool up = player_up(true);
    dac_entries = 0;
    dac_flags = 0;
    Nvic::clear_pending(Dac::irq());
    Nvic::enable(Dac::irq());
    T2::enable(true);
    // 1 ms of the ramp (500 triggers, 19 laps), DOR walking it.
    const uint32_t before = dor_levels(1'000u);
    const uint32_t entries_before = dac_entries;
    // The hold with the vector open.
    const Hold h1 = hold_player();
    const uint32_t entries_hold = dac_entries - entries_before;
    const uint32_t flags_hold = dac_flags;
    const bool cleared = !Dac::underrun(0);
    // 10 us for the standing request to be answered, then 1 ms of walk.
    spin_us<Ruler>(10);
    const uint32_t mark = dac_entries;
    const uint32_t resumed = dor_levels(1'000u);
    const uint32_t entries_resumed = dac_entries - mark;
    // The hold with the vector closed: the flag stands at its end.
    Nvic::disable(Dac::irq());
    const uint32_t mark_closed = dac_entries;
    const Hold h2 = hold_player();
    const bool standing = Dac::underrun(0);
    spin_us<Ruler>(10);
    const uint32_t with_flag = dor_levels(1'000u);
    Dac::clear_underrun(0);
    Nvic::clear_pending(Dac::irq());
    const uint32_t entries_closed = dac_entries - mark_closed;
    Nvic::enable(Dac::irq());
    // The program's recovery, the trigger stopped across it (a trigger
    // between the channel's enable and the engine's start would be an
    // underrun of its own).
    T2::enable(false);
    Player::stop();
    const bool back = player_up(true);
    const uint32_t mark2 = dac_entries;
    T2::enable(true);
    const uint32_t after = dor_levels(1'000u);
    const uint32_t entries_after = dac_entries - mark2;
    T2::enable(false);
    Nvic::disable(Dac::irq());
    Dac::release();
    Player::stop();
    streaming = false;
    T2::release();
    print(serial, "  DOR levels: ", before, " in 1 ms before the holds; ", h1.levels, " across the first hold (SUSPF ",
          h1.held ? 1 : 0, "), DAC1's vector ", entries_hold, " entries in it (", entries_before, " before), flags ",
          hex(flags_hold), "; ", resumed, " in 1 ms after it, ", entries_resumed, " entries", crlf);
    print(serial, "  the hold with the vector closed: ", h2.levels, " levels (SUSPF ", h2.held ? 1 : 0,
          "), DMAUDR1 standing at its end ", standing ? 1 : 0, "; with the flag still set, ", with_flag,
          " levels in 1 ms after it (printed); the recovery: ", after, " levels in 1 ms, ", entries_after, " entries",
          crlf);
    bench.verdict("the stage: the player walks the ramp (26 levels in 1 ms), then two 100 us holds of its "
                  "channel (SUSPF)",
                  up && before == ramp_len && h1.held && h2.held);
    // The triggers in the 100 us window: one every 500 cycles (2 us), 50,
    // one more or less with the window's phase - 49 .. 51; the first of
    // them, or the first two if the channel finished a beat already begun
    // when SUSP landed (16.4.4), issue the request nobody answers instead
    // of an underrun: 47 .. 50 entries.
    bench.within("an underrun a trigger across the hold but the first: DAC1's vector (DMAUDRIE1) entries",
                 entries_hold, 47u, 50u, "entries");
    bench.verdict("none before the hold; isr() handed back DMAUDR1 and cleared it",
                  entries_before == 0u && (flags_hold & DacFlag::underrun(0)) != 0u && cleared);
    bench.at_most("DOR across the hold: the level the channel loaded last, then old data (30.4.9)", h1.levels, 2u,
                  "levels");
    bench.verdict("after the hold the standing request is answered and the walk goes on: 26 levels in 1 ms, no "
                  "underrun",
                  resumed == ramp_len && entries_resumed == 0u);
    bench.verdict("with the vector closed DMAUDR1 stands at the hold's end, DOR at most two levels across it, no "
                  "entry",
                  standing && h2.levels <= 2u && entries_closed == 0u);
    bench.verdict("the program's recovery (release, claim_stream, enable, start) walks the ramp, no underrun after "
                  "it",
                  back && after == ramp_len && entries_after == 0u);
}

// =============================================================================
// k - the DAC's own
// =============================================================================
void tk_dac() {
    if (!bring_up()) {
        bench.verdict("the converters up", false);
        return;
    }
    Dac::release();
    (void)Dac::init(clock);
    Dac::claim_pad(0);
    // The triangle (30.4.11): the counter added to DHR, stepped at every
    // trigger, up to MAMP's 31 and back.
    (void)Dac::configure(0, {.trigger_enable = true, .trigger = DacTrigger::software, .wave = DacWave::triangle,
                             .amplitude = 4});
    (void)Dac::enable(0, true);
    (void)Dac::write(0, 1000);
    bool tri = true;
    int32_t prev = -1;
    uint8_t ups = 0;
    uint8_t downs = 0;
    for (uint8_t i = 0; i < 70u; ++i) {
        (void)Dac::trigger(0);
        spin_us<Ruler>(1);
        const int32_t t = static_cast<int32_t>(Dac::output(0)) - 1000;
        if (t < 0 || t > 31 || (prev >= 0 && iabs(t - prev) != 1u)) {
            tri = false;
        }
        if (prev >= 0) {
            (t > prev ? ups : downs) += 1u;
        }
        prev = t;
    }
    (void)Dac::enable(0, false);
    // The noise (30.4.10): the LFSR preloaded with 0xAAA, DHR 0, every bit
    // unmasked - figure 319's 0xAAA then 0xD55.
    (void)Dac::configure(0, {.trigger_enable = true, .trigger = DacTrigger::software, .wave = DacWave::noise,
                             .amplitude = 11});
    (void)Dac::enable(0, true);
    (void)Dac::write(0, 0);
    (void)Dac::trigger(0);
    spin_us<Ruler>(1);
    const uint16_t n1 = Dac::output(0);
    (void)Dac::trigger(0);
    spin_us<Ruler>(1);
    const uint16_t n2 = Dac::output(0);
    (void)Dac::enable(0, false);
    // The signed format (table 307): 0x7FF -> 0xFFF, 0x800 -> 0x000.
    (void)Dac::configure(0, {.signed_format = true});
    (void)Dac::enable(0, true);
    (void)Dac::write(0, 0x7FF);
    spin_us<Ruler>(1);
    const uint16_t s1 = Dac::output(0);
    (void)Dac::write(0, 0x800);
    spin_us<Ruler>(1);
    const uint16_t s2 = Dac::output(0);
    (void)Dac::enable(0, false);
    print(serial, "  triangle: ", ups, " steps up, ", downs, " down; noise ", hex(n1), " ", hex(n2),
          "; signed 0x7FF -> ", hex(s1), ", 0x800 -> ", hex(s2), crlf);
    bench.verdict("the triangle walks 0..31 over DHR by single steps, both ways", tri && ups > 30u && downs > 30u);
    bench.verdict("the noise starts from the LFSR's 0xAAA, then 0xD55 (figure 319)", n1 == 0xAAAu && n2 == 0xD55u);
    bench.verdict("the signed format inverts the MSB (table 307)", s1 == 0xFFFu && s2 == 0x000u);

    // The other holding registers (30.4.4, table 306), no trigger: DOR takes
    // DHR one APB clock after the store (30.4.5), so 1 us is waited. The
    // 12-bit left-aligned register keeps bits 15:4; the 8-bit one fills
    // DHR's top eight; DHR12RD writes both channels in one store.
    (void)Dac::configure(0, {});
    Dac::claim_pad(1);
    (void)Dac::configure(1, {});
    (void)Dac::enable(0, true);
    (void)Dac::enable(1, true);
    (void)Dac::write_left(0, 0xABC0u);
    spin_us<Ruler>(1);
    const uint16_t l1 = Dac::output(0);
    (void)Dac::write_left(0, 0x123Fu);
    spin_us<Ruler>(1);
    const uint16_t l2 = Dac::output(0);
    (void)Dac::write8(0, 0xA5u);
    spin_us<Ruler>(1);
    const uint16_t e1 = Dac::output(0);
    (void)Dac::write8(1, 0x3Cu);
    spin_us<Ruler>(1);
    const uint16_t e2 = Dac::output(1);
    (void)Dac::write_dual(0x321u, 0xCDEu);
    spin_us<Ruler>(1);
    const uint16_t d1 = Dac::output(0);
    const uint16_t d2 = Dac::output(1);
    const bool dual_refused = !Dac::write_dual(0x1000u, 0u);
    (void)Dac::enable(0, false);
    (void)Dac::enable(1, false);
    print(serial, "  DHR12L 0xABC0 -> ", hex(l1), ", 0x123F -> ", hex(l2), "; DHR8 0xA5 -> ", hex(e1), " (OUT1), 0x3C -> ",
          hex(e2), " (OUT2); DHR12RD 0x321/0xCDE -> ", hex(d1), "/", hex(d2), crlf);
    bench.verdict("DHR12L: DOR takes bits 15:4, the low four ignored", l1 == 0xABCu && l2 == 0x123u);
    bench.verdict("DHR8: DOR takes the byte as its top eight bits, on both channels", e1 == 0xA50u && e2 == 0x3C0u);
    bench.verdict("DHR12RD: one store sets both channels; a code past 4095 refused", d1 == 0x321u && d2 == 0xCDEu &&
                                                                                       dual_refused);

    // The user trimming (30.4.13) against the factory's code.
    (void)Dac::configure(0, {});
    const uint8_t factory = Dac::trim(0);
    const std::optional<uint8_t> found = Dac::calibrate(clock, 0);
    print(serial, "  OTRIM1: factory ", factory, ", user trimming ", found ? *found : 0xFFu, crlf);
    // The sweep stops at the first code whose CAL_FLAG reads 1: a
    // threshold inside 0..30 (31 is the sweep's end, no threshold met);
    // the factory trimmed near the same threshold at its own conditions.
    bench.verdict("the user trimming finds a threshold below code 31, within 4 codes of the factory's",
                  found.has_value() && *found < 31u && iabs(static_cast<int32_t>(*found) - factory) <= 4u);
    (void)Dac::set_trim(0, factory);

    // Sample and hold on the LSE (30.4.12): buffered, sample 20 periods,
    // hold 50, refresh 5; read back through ADC1 (printed: the pad's own
    // few pF hold the level between refreshes, and the ADC's sampling
    // loads it).
    if (!Rcc::lse_ready()) {
        (void)Rcc::lse_enable(LseDrive::medium_high);
        (void)wait_until<Ruler>([] { return Rcc::lse_ready(); }, 3'000'000u);   // tSU(LSE) about 2 s
    }
    if (!Rcc::lse_ready()) {
        bench.skip("the LSE did not start: no sample and hold");
    } else {
        Dac::hold_clock(DacHoldClock::lse);
        const bool cf = Dac::configure(0, {.mode = DacMode::sample_hold_buffered});
        const bool sh = Dac::sample_hold(0, 20, 50, 5);
        const bool en = Dac::enable(0, true);
        // BWST1 synchronizes to the LSE in about three periods (30.7.14):
        // 92 us; 10 ms is waited.
        const bool bw = wait_until<Ruler>([] { return (Dac::flags() & DacFlag::sample_time_busy(0)) == 0u; }, 10'000u);
        (void)Dac::write(0, 2500);
        (void)delay_us(clock, 900);   // 20 + 5 LSE periods are 763 us
        A1::select(Out1{});
        const uint16_t held = A1::read();
        print(serial, "  sample and hold: 2500 read back as ", held, " (printed)", crlf);
        bench.verdict("sample and hold: configured, timed, enabled, BWST1 back to 0", cf && sh && en && bw);
    }
    Dac::release();
    Dac::reset();
    (void)A1::disable();
}

// =============================================================================
// l - VREFBUF, what is safe
// =============================================================================
void tl_vrefbuf() {
    Vref::init();
    const uint32_t csr = Vref::regs().CSR;
    const uint8_t t0 = Vref::trim();
    print(serial, "  VREFBUF_CSR=", hex(csr), " TRIM=", t0, crlf);
    bench.verdict("the reset state: external mode (CSR 0x00000002: ENVR 0, HIZ 1), VRR 0, reference external",
                  csr == VREFBUF_CSR_HIZ && Vref::external() && !Vref::ready() && Vref::reference() == Ref::external);
    // The scales with the buffer off: each loads its factory trim (31.4),
    // HIZ kept, the pad untouched.
    const bool s1 = Vref::select_scale(VrefScale::v2_048);
    const uint8_t t1 = Vref::trim();
    const bool r1 = Vref::scale() == VrefScale::v2_048 && Vref::high_impedance();
    const bool s2 = Vref::select_scale(VrefScale::v1_8);
    const uint8_t t2 = Vref::trim();
    const bool r2 = Vref::scale() == VrefScale::v1_8 && Vref::high_impedance();
    const bool s0 = Vref::select_scale(VrefScale::v2_5);
    const uint8_t t3 = Vref::trim();
    const uint32_t after = Vref::regs().CSR;
    print(serial, "  factory trims: 2.5 V ", t0, ", 2.048 V ", t1, ", 1.8 V ", t2, "; 2.5 V again ", t3, "; CSR ",
          hex(after), crlf);
    // Each scale is accepted and read back with HIZ still set; TRIM is
    // whatever the factory stored for it (31.4) - printed, and judged only
    // to come back to the reset value with the reset scale.
    bench.verdict("each scale selected with the buffer off reads back, HIZ kept, and 2.5 V's trim comes back",
                  s1 && s2 && s0 && r1 && r2 && t3 == t0);
    bench.verdict("through it all the block stayed external (ENVR 0, HIZ 1)",
                  after == VREFBUF_CSR_HIZ && Vref::external());
    bench.verdict("the board says VREF+ is tied to VDDA (its board file): no buffer mode compiles here",
                  board::vref_plus == VrefPlus::tied_to_vdda);
}

// =============================================================================
// m - the dual regular simultaneous mode
// =============================================================================
void tm_dual() {
    const AdcConfig ow{.overrun_overwrite = true, .sample = AdcSampleTime::c47_5};
    (void)A1::disable();
    (void)A2::disable();
    if (!A1::init(clock, ow) || !A2::init(clock, ow) || !dac_up()) {
        bench.verdict("both converters and the DAC up", false);
        return;
    }
    // Written only with both converters disabled.
    const bool while_enabled = C12::dual(AdcDual::regular_simultaneous);
    (void)A1::disable();
    (void)A2::disable();
    // One DMA request for both (MDMA) in a regular simultaneous mode wants
    // both converters overwriting on overrun (ES0565 2.7.6): refused with
    // ADC2 at OVRMOD = 0, accepted with both at 1.
    (void)A2::configure(plain_cfg);
    const bool mdma_refused = !C12::dual(AdcDual::regular_simultaneous, AdcDualDma::half_words);
    (void)A2::configure(ow);
    const bool mdma_ok = C12::dual(AdcDual::regular_simultaneous, AdcDualDma::half_words);
    const bool d = C12::dual(AdcDual::regular_simultaneous);
    const bool e = A1::enable() && A2::enable();
    (void)A1::select_channel(ch_out1);
    (void)A2::select_channel(ch_out2);
    (void)Dac::write(0, 1100);
    (void)Dac::write(1, 2900);
    (void)delay_us(clock, 20);
    uint32_t cdr = 0;
    for (uint8_t i = 0; i < 3u; ++i) {
        A1::clear_flags(AdcFlag::converted);
        A2::clear_flags(AdcFlag::converted);
        A1::start();   // the master's start starts both
        (void)wait_until<Ruler>([] { return A1::ready() && A2::ready(); }, 1000u);
        cdr = C12::data();
        (void)A1::result();
        (void)A2::result();
    }
    const int32_t m = static_cast<int32_t>(cdr & 0xFFFFu);
    const int32_t s = static_cast<int32_t>(cdr >> 16);
    (void)A1::disable();
    (void)A2::disable();
    const bool back = C12::dual(AdcDual::independent);
    print(serial, "  ADC_CDR=", hex(cdr), ": master (PA4) ", m, ", slave (PA5) ", s, crlf);
    bench.verdict("one start on the master converts both: CDR holds PA4's 1100 low and PA5's 2900 high (within 46)",
                  d && e && iabs(m - 1100) <= loop_bound && iabs(s - 2900) <= loop_bound);
    bench.verdict("the mode is refused with the converters enabled, written disabled, and back to independent",
                  !while_enabled && back);
    bench.verdict("one DMA request for both is refused unless both overwrite on overrun (ES0565 2.7.6)",
                  mdma_refused && mdma_ok);
    Dac::release();
}

void banner() {
    print(serial, crlf,
          "test_stm32h5_analog - the ADCs, the DAC and VREFBUF: the loop through PA4/PA5, the stream under "
          "contention",
          crlf);
    bench.menu();
}

} // namespace

template <typename Fn>
[[gnu::always_inline]] inline void tallied(IsrTally& t, Fn&& fn) {
    const uint32_t t0 = brio::CycleCounter::now();
    fn();
    t.cycles = t.cycles + (brio::CycleCounter::now() - t0);
    t.entries = t.entries + 1u;
}
extern "C" void GPDMA1_Channel0_IRQHandler() {
    tallied(player_tally, [] {
        const uint8_t f = Player::service();
        if ((f & Player::flag_error) != 0u) {
            (void)Player::abandon();
        } else if ((f & Player::flag_complete) != 0u) {
            (void)Player::complete();
        }
    });
}
extern "C" void GPDMA1_Channel1_IRQHandler() {
    tallied(ring_tally, [] {
        const uint8_t f = AdcRing::service();
        if ((f & AdcRing::flag_error) != 0u) {
            (void)AdcRing::abandon();
        } else {
            AdcRing::count_marks(f);
        }
    });
}
extern "C" void DAC1_IRQHandler() {
    dac_flags = dac_flags | brio::Dac::isr();
    dac_entries = dac_entries + 1u;
}
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();
    for (uint32_t k = 0; k < ramp_len; ++k) {
        ramp[k] = ramp_base + ramp_step * k;
    }
    for (uint32_t k = 0; k < ramp_len / 2u; ++k) {
        ramp_pairs[k] = ramp[2u * k] | (ramp[2u * k + 1u] << 16);
    }

    bench.letter('a', "power and calibration, the factory words, the clock's two roads", ta_power);
    bench.letter('b', "the internal channels", tb_internal);
    bench.letter('c', "the loop through PA4 and PA5", tc_loop);
    bench.letter('d', "the differential input", td_differential);
    bench.letter('e', "the oversampler", te_oversampler);
    bench.letter('f', "the offsets", tf_offsets);
    bench.letter('g', "the watchdogs", tg_watchdogs);
    bench.letter('h', "the injected group", th_injected);
    bench.letter('i', "the stream: DAC ramp to ADC ring", ti_stream);
    bench.letter('j', "the stream under fourteen copies (7b)", tj_contention);
    bench.letter('k', "the DAC's own: waves, signed format, trimming, sample and hold", tk_dac);
    bench.letter('l', "VREFBUF, what is safe", tl_vrefbuf);
    bench.letter('m', "the dual regular simultaneous mode", tm_dual);
    bench.letter('n', "the overrun's recovery through restart_stream()", tn_restart);
    bench.letter('o', "a one-shot DMA block (DMACFG = 0) of 1000 samples", to_oneshot);
    bench.letter('u', "the DAC's underrun interrupt, staged, and the program's recovery", tu_underrun);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", brio::crlf);
        banner();
        bench.prompt();
    }
    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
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
