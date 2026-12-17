/*
 * adc.hpp
 *
 * The STM32H5's analog-to-digital converters (RM0481 ch. 28): what a
 * program uses to measure a voltage - a pad, a pair of pads as one
 * differential input, the supply through the internal reference, the
 * die's temperature, the backup battery, the core's own supply - one
 * conversion at a time, a sequence of them, or a stream into a ring by
 * the GPDMA. It is also what util/analog_sampler.hpp's sampler runs over
 * on this target. Four types, in this stratum's two faces:
 *
 *   Adc<n>            the resource: converter n, 12 bits, a regular
 *                     group of sixteen ranks and an injected group of
 *                     four, three analog watchdogs, four offsets, an
 *                     oversampler; ADC1 and ADC2 on every RM0481 class,
 *                     ADC3 on the H543/553 (table 279).
 *   AdcCommon<n>      what the converters of one block share (28.7): the
 *                     clock, the internal sources' enables, the dual mode
 *                     and its data register. ADC1 and ADC2 share one,
 *                     ADC3 has its own.
 *   AnalogIn<P, ch>   a pad handed to a channel; the channel defaults to
 *                     the data sheet's map on the STM32H562 and H563
 *                     (DS14258) and the STM32H523 (DS14540, the same
 *                     map; stm32h5/device_tables.hpp's adc_pads) and is
 *                     the caller's to state elsewhere.
 *   AnalogDiff<P,N,ch> two pads as one differential channel: P its
 *                     positive input (INPx), N its negative (INNx).
 *
 * The smallest use - the supply measured through VREFINT, then a pad in
 * millivolts - is docs/stm32h5/adc.md's first listing:
 * AdcCommon<1>::internal(AdcInput::vrefint, true), Adc<1>::init(clock,
 * cfg), the pad's claim(), then read() on each input, vdda_mv() and
 * adc_mv() (util/analog.hpp).
 *
 * Which context may call what. init(), release(), configure(),
 * calibrate(), enable(), disable(), the common block's clock() and
 * dual(), and every sequence, sample-time, offset and watchdog verb are
 * SETUP verbs: main(), or one active object's handler (an active object
 * is a brio task the kernel serves one event at a time, so two of its
 * handlers never overlap). They are read-modify-writes of the
 * converter's registers with no guard of their own, the driver keeps the
 * configuration in static state, and several wait, bounded: the
 * regulator's start-up (delay_us, so SysTick must be counting -
 * Ticker::init() or SysTickCounter::start()), the calibration, the
 * enable and disable handshakes, the stop of a conversion. select()
 * stops a running group first, bounded. Nothing in this file masks
 * interrupts. What is one access and legal from an interrupt handler:
 * start(), start_injected(), result() (which also clears EOC),
 * injected_result(), flags(), clear_flags(), selected(), the thresholds
 * of watchdogs 2 and 3, and isr(), the body of the converter's vector;
 * watchdog 1's thresholds are a read-modify-write that keeps its filter,
 * legal from a handler while watchdog1() does not run in another context
 * (watchdog_thresholds()). A result is
 * a value returned; with a stream armed the ring is the program's,
 * lent to the channel until it stops.
 *
 * Seven facts of this silicon shape the file.
 *
 * 1. Power is a procedure. Out of reset the converter is in Deep-power-
 *    down (CR.DEEPPWD = 1): leaving it, raising ADVREGEN and waiting
 *    tADCVREG_STUP (DS14258 table 95: 10 us at most) come before anything
 *    else (28.4.6); then a self-calibration that removes the offset
 *    "which may vary from chip to chip" (28.4.8; DS14258 table 95 gives
 *    tOFF_CAL as 1335, the bench measures 125..133 ADC cycles,
 *    docs/stm32h5/adc.md), one for single-ended inputs and another for
 *    differential ones, each a 7-bit factor kept in ADC_CALFACT; then the enable
 *    handshake (ADEN, ADRDY). ADEN "cannot be set ... during four ADC
 *    clock cycles after the ADCAL bit is cleared" (28.4.9's caution):
 *    enable() sets ADEN again while it reads clear, until ADRDY, which is
 *    what the vendor's library does too.
 *
 * 2. Every write has a state it is legal in, and the silicon does not
 *    protect itself (28.4.10's note: "no hardware protection ... ADC
 *    behavior may become in an unknown state"). DIFSEL, ADCAL, ADVREGEN,
 *    DEEPPWD and the common clock, dual mode and delay only with the
 *    converter disabled; the regular configuration (CFGR, SMPRx, SQRx,
 *    OFRy) only with ADSTART clear, the injected one with JADSTART clear;
 *    CALFACT only with the converter ENABLED and idle. Every verb here
 *    checks its state and refuses with false, writing nothing.
 *
 * 3. Two groups, one converter. The regular group (sixteen ranks, one
 *    data register behind a three-stage FIFO, the DMA request) and the
 *    injected group (four ranks, four data registers, no DMA) share the
 *    analog part: an injected trigger stops the regular conversion in
 *    flight and the regular sequence resumes after (28.4.19). The
 *    injected group's queue of contexts (JQDIS = 0) is not offered: JQDIS
 *    stays at its reset value 1, ES0565 2.7.1 and 2.7.2 bite the queue,
 *    and no program here wants it (docs/stm32h5/adc.md).
 *
 * 4. The clock is two roads (28.4.3). CKMODE = 01, 10, 11 divide HCLK by
 *    1, 2 or 4, synchronous, "no jitter in the delay from a timer trigger
 *    to the start of a conversion"; CKMODE = 00 takes the kernel clock
 *    RCC_CCIPR5.ADCDACSEL selects (a field the DAC shares) through the
 *    common PRESC. The converter's ceiling is 75 MHz and its floor
 *    1.5 MHz (DS14258 table 95's fadc_ker_ck), and below that the voltage
 *    scale's: 125, 100, 75 and 50 MHz at VOS0..VOS3 (table 21, whose note
 *    defers to table 95's 75). init() judges the rate against all three,
 *    the scale read from the clock task (`Clock::regime`): at 250 MHz HCLK
 *    (VOS0) CKMODE = 11 gives 62.5 MHz, the default; a clock task at
 *    100 MHz or less runs at VOS3, where the converter may not exceed
 *    50 MHz.
 *
 * 5. The oversampler changes the full scale. Up to 256 conversions summed
 *    and shifted right by up to 8 (28.4.29); a sum past 16 bits is
 *    TRUNCATED, without saturation (table 290's grey cells), so a ratio
 *    and shift that can overflow are refused (adc_config_valid()), and
 *    result_steps() is what util/analog.hpp's adc_mv() must be given.
 *    Alignment and offsets are ignored while oversampling (28.4.26's
 *    notes): a configuration asking for either is refused rather than
 *    silently ignored.
 *
 * 6. The map from pads to channels is the data sheet's, and it has
 *    holes. Channels 0..5 are fast, 6..19 slow (table 95's sampling rates
 *    and table 96's minimum sampling times differ); channel 0 needs
 *    ADC1_OR.OP0, "the INP0/INN1 GPIO switch", for both ADC1 and ADC2
 *    (28.6.23), which select() and sequence() set whenever channel 0, or
 *    channel 1 differential, is named. A differential channel's negative
 *    input is another channel's pad, which must then never be converted
 *    (28.4.7's caution), on that converter or on the other one the map
 *    lists on the pad: PA5 is INN18 and INP19 on ADC1 and ADC2 alike. Where
 *    the map was read, the caution is judged at the two writes that can
 *    break it, in both orders: sequence(), select() and
 *    injected_sequence() refuse a channel whose pad is the negative input
 *    of a channel either converter's DIFSEL names; configure() and init()
 *    refuse a DIFSEL whose differential channel has its negative input on
 *    the pad of a channel the sequence verbs left in either converter's
 *    groups. What the verbs never wrote is not judged: out of reset, and
 *    after release(), each group's rank 1 names channel 0 (PA0, INN1), and
 *    a group started before a verb set it converts PA0 - the program's to
 *    keep off while channel 1 is differential on either converter.
 *
 * 7. VDDA is VREF+ on both bench boards, and the factory values are
 *    measurements taken at 3.3 V: VREFINT_CAL at 0x08FFF810, TS_CAL1 and
 *    TS_CAL2 at 0x08FFF814 and 0x08FFF818 (DS14258 tables 27 and 101), in
 *    the read-only area the instruction cache must not cache
 *    (stm32h5/icache.hpp: Icache::enable() gives it an MPU region of its
 *    own). AdcFactory reads them only where that holds; vdda_mv() and
 *    temperature_centi_c() are their arithmetic.
 *
 * Errata, ES0565 Rev 9 (revisions A, Z, X and W), the ADC's six:
 *  - 2.7.1 and 2.7.2: the queue of contexts (JQDIS = 0) - not offered.
 *  - 2.7.3: an unexpected regular conversion after two injected ones in
 *    a dual interleaved mode - stated on AdcCommon::dual().
 *  - 2.7.4: ADC_AWDy_OUT, the watchdog's signal to the timers, reset by a
 *    conversion of an unguarded channel - stated on the watchdog verbs.
 *  - 2.7.5: JADSTP at the very end of an injected sequence, with HCLK
 *    above ten times the ADC clock, lands the data in ADC_JDR1 - stop()
 *    waits (bounded) for JEOS before setting JADSTP, the workaround.
 *  - 2.7.6: in the dual regular simultaneous mode with one DMA channel
 *    and OVRMOD = 0 the slave's data may shift - dual() refuses MDMA in a
 *    regular simultaneous mode unless both converters overwrite on
 *    overrun (OVRMOD = 1), the first workaround.
 * And the system's 2.2.31 (the DAC's output wrong on a kernel clock other
 * than HCLK or SYSCLK): ADCDACSEL is shared, so it is guarded from both
 * sides - AdcCommon::clock() refuses PLL2's R output, the HSE, the HSI or
 * the CSI while a DAC channel is enabled, and stm32h5/dac.hpp's init() refuses while the field
 * names one of them.
 *
 * Security and privilege attributes are out of this stratum (TrustZone
 * off), and the H503 (RM0492) and the H5Ex/H5Fx, whose manuals were not
 * read, refuse every type here by name.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <span>
#include <type_traits>

#include "stm32h5xx.h"

#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dma_engine.hpp"
#include "stm32h5/icache.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "util/analog.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// CFGR.RES (28.6.4): the data stay right- or left-aligned in a 16-bit
/// register; what changes is tSAR (table 285) and the number of steps.
enum class AdcRes : uint8_t { bits12 = 0, bits10 = 1, bits8 = 2, bits6 = 3 };

/// One conversion's full scale at a resolution: util/analog.hpp's `steps`
/// before any oversampling.
constexpr uint32_t adc_sample_steps(AdcRes r) { return 4096u >> (2u * static_cast<uint32_t>(r)); }

/// tSAR in half ADC cycles (table 285: 12.5, 10.5, 8.5, 6.5).
constexpr uint16_t adc_sar_half_cycles(AdcRes r) {
    return static_cast<uint16_t>(25u - 4u * static_cast<uint32_t>(r));
}

/// SMPRx.SMPy (28.6.6): the sampling time in ADC cycles.
enum class AdcSampleTime : uint8_t {
    c2_5 = 0, c6_5 = 1, c12_5 = 2, c24_5 = 3, c47_5 = 4, c92_5 = 5, c247_5 = 6, c640_5 = 7,
};

/// The sampling time in half cycles; with SMPR1.SMPPLUS the 2.5-cycle
/// code becomes 3.5 (28.6.6).
constexpr uint16_t adc_sample_half_cycles(AdcSampleTime s, bool plus = false) {
    constexpr uint16_t halves[8] = {5, 13, 25, 49, 95, 185, 495, 1281};
    return (s == AdcSampleTime::c2_5 && plus) ? uint16_t{7} : halves[static_cast<uint8_t>(s) & 7u];
}

/// ADC_CCR.CKMODE (28.7.2): the kernel clock through PRESC, or HCLK
/// divided by 1, 2 or 4 (synchronous).
enum class AdcClockMode : uint8_t { kernel = 0, hclk_div1 = 1, hclk_div2 = 2, hclk_div4 = 3 };

/// ADC_CCR.PRESC: the kernel clock's divider, twelve codes (28.7.2).
enum class AdcPresc : uint8_t {
    div1 = 0, div2 = 1, div4 = 2, div6 = 3, div8 = 4, div10 = 5,
    div12 = 6, div16 = 7, div32 = 8, div64 = 9, div128 = 10, div256 = 11,
};

constexpr uint16_t adc_presc_divisor(AdcPresc p) {
    constexpr uint16_t div[12] = {1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256};
    return static_cast<uint8_t>(p) < 12u ? div[static_cast<uint8_t>(p)] : uint16_t{0};
}

/// RCC_CCIPR5.ADCDACSEL (11.8.44): the kernel clock of the ADCs AND the
/// DAC. pll2_r runs where the program's Clock type asks for PLL2's R
/// output (PllOutputs, stm32h5/clock.hpp) and is refused elsewhere, and
/// the DAC wants hclk or sysclk (ES0565 2.2.31).
enum class AdcKernelClock : uint8_t { hclk = 0, sysclk = 1, pll2_r = 2, hse = 3, hsi = 4, csi = 5 };

/// The converters' clock, a fact of the common block.
struct AdcClockConfig {
    AdcClockMode mode = AdcClockMode::hclk_div4;
    AdcKernelClock source = AdcKernelClock::hclk;   ///< CKMODE = kernel only
    AdcPresc prescaler = AdcPresc::div4;            ///< CKMODE = kernel only
};

/// DS14258 table 95: fadc_ker_ck from 1.5 to 75 MHz.
inline constexpr uint32_t adc_min_hz = 1'500'000u;
inline constexpr uint32_t adc_max_hz = 75'000'000u;

/// DS14258 table 21: the converter's clock at most 125, 100, 75 or 50 MHz
/// at VOS0, VOS1, VOS2 or VOS3 (its note 3: table 95's 75 MHz still
/// applies). The kernel clock's input before PRESC (table 21's
/// fadc_ker_ck_input, 250..100 MHz) needs no check of its own: every source
/// adc_kernel_source_hz() names runs at HCLK, SYSCLK, an oscillator of
/// 64 MHz at most, or PLL2's R output, which the Clock type holds to table
/// 48's ceiling at its scale - the same figures.
constexpr uint32_t adc_scale_max_hz(VoltageScale s) {
    switch (s) {
        case VoltageScale::vos0: return 125'000'000u;
        case VoltageScale::vos1: return 100'000'000u;
        case VoltageScale::vos2: return 75'000'000u;
        default: return 50'000'000u;
    }
}

/// The kernel clock's rate before PRESC, under clock task `Clock`: 0 for a
/// source the task does not run (PLL2's R output the type does not ask
/// for, the HSE nothing in it uses).
template <typename Clock>
constexpr uint32_t adc_kernel_source_hz(AdcKernelClock s) {
    switch (s) {
        case AdcKernelClock::hclk: return Clock::hclk_hz;
        case AdcKernelClock::sysclk: return Clock::hz;
        case AdcKernelClock::pll2_r: return Clock::pll2_r_hz;
        case AdcKernelClock::hse: return Clock::hse_clock_hz;
        case AdcKernelClock::hsi: return hsi_undivided_hz >> Clock::hsidiv;
        case AdcKernelClock::csi: return csi_hz;
        default: return 0u;
    }
}

/// The converters' clock (fadc) under clock task `Clock`; 0 when the
/// configuration names no rate.
template <typename Clock>
constexpr uint32_t adc_clock_hz(const AdcClockConfig& c) {
    switch (c.mode) {
        case AdcClockMode::hclk_div1: return Clock::hclk_hz;
        case AdcClockMode::hclk_div2: return Clock::hclk_hz / 2u;
        case AdcClockMode::hclk_div4: return Clock::hclk_hz / 4u;
        default: {
            const uint16_t d = adc_presc_divisor(c.prescaler);
            return d == 0u ? 0u : adc_kernel_source_hz<Clock>(c.source) / d;
        }
    }
}

/// Whether a clock configuration is legal under `Clock`: a rate inside
/// table 95's band and under table 21's ceiling for the clock task's
/// voltage scale, and HCLK at least a quarter of it (28.4.3's ratio for
/// injected conversions at 12 and 10 bits, kept always: a program does not
/// know at init() whether an injected group comes later).
template <typename Clock>
constexpr bool adc_clock_valid(const AdcClockConfig& c) {
    const uint32_t hz = adc_clock_hz<Clock>(c);
    return hz >= adc_min_hz && hz <= adc_max_hz && hz <= adc_scale_max_hz(Clock::regime.scale) &&
           Clock::hclk_hz >= hz / 4u &&
           static_cast<uint8_t>(c.mode) <= 3u && static_cast<uint8_t>(c.source) <= 5u;
}

/// CFGR.EXTSEL (table 282): the regular group's hardware triggers by the
/// code that selects them. 17 and 21..31 are reserved; 20 (PLAY) exists on
/// the H543/553 alone.
enum class AdcTrigger : uint8_t {
    tim1_oc1 = 0, tim1_oc2 = 1, tim1_oc3 = 2, tim2_oc2 = 3, tim3_trgo = 4, tim4_oc4 = 5,
    exti11 = 6, tim8_trgo = 7, tim8_trgo2 = 8, tim1_trgo = 9, tim1_trgo2 = 10, tim2_trgo = 11,
    tim4_trgo = 12, tim6_trgo = 13, tim15_trgo = 14, tim3_oc4 = 15, exti15 = 16,
    lptim1_ch1 = 18, lptim2_ch1 = 19, play_out7 = 20,
};

/// JSQR.JEXTSEL (table 282): the injected group's triggers.
enum class AdcInjectedTrigger : uint8_t {
    tim1_trgo = 0, tim1_oc4 = 1, tim2_trgo = 2, tim2_oc1 = 3, tim3_oc4 = 4, tim4_trgo = 5,
    exti15 = 6, tim8_oc4 = 7, tim1_trgo2 = 8, tim8_trgo = 9, tim8_trgo2 = 10, tim3_oc3 = 11,
    tim3_trgo = 12, tim3_oc1 = 13, tim6_trgo = 14, tim15_trgo = 15,
    lptim1_ch1 = 18, lptim2_ch1 = 19, play_out9 = 20,
};

/// Table 282's regular codes: 17 and 21..31 reserved, 20 PLAY's.
constexpr bool adc_trigger_code_valid(uint8_t code) {
    return code <= 16u || code == 18u || code == 19u || (code == 20u && play_triggers);
}
/// Table 282's injected codes: 16, 17 and 21..31 reserved, 20 PLAY's.
constexpr bool adc_injected_trigger_code_valid(uint8_t code) {
    return code <= 15u || code == 18u || code == 19u || (code == 20u && play_triggers);
}

/// EXTEN / JEXTEN: `none` is the software trigger (ADSTART, JADSTART).
enum class AdcEdge : uint8_t { none = 0, rising = 1, falling = 2, both = 3 };

/// CFGR.DMAEN and DMACFG (28.4.26): no request; a request per conversion
/// that stops at the channel's last transfer (one shot); or a request per
/// conversion for ever, for a ring (circular).
enum class AdcDma : uint8_t { off = 0, one_shot = 1, circular = 3 };

/// CFGR2.BULB and SMPTRIG (28.4.12): sampling from the trigger after the
/// programmed time (normal); from the end of the previous conversion
/// (bulb); or for as long as the trigger is high (trigger_controlled, on
/// a hardware trigger's rising edge only: its software form is CFGR2's
/// SWTRIG, which this driver does not offer, so adc_config_valid() refuses
/// it with the software trigger).
enum class AdcSampling : uint8_t { normal = 0, bulb = 1, trigger_controlled = 2 };

/// CFGR2.OVSR: the oversampler's ratio, 2x .. 256x.
enum class AdcOversampling : uint8_t { x2 = 0, x4 = 1, x8 = 2, x16 = 3, x32 = 4, x64 = 5, x128 = 6, x256 = 7 };

constexpr uint16_t adc_oversampling_ratio(AdcOversampling r) {
    return static_cast<uint16_t>(2u << static_cast<uint8_t>(r));
}

/// ADC_ISR's flags (28.6.1), write-one-to-clear; ADC_IER's enables sit at
/// the same positions.
struct AdcFlag {
    static constexpr uint32_t ready = ADC_ISR_ADRDY;
    static constexpr uint32_t sampled = ADC_ISR_EOSMP;
    static constexpr uint32_t converted = ADC_ISR_EOC;
    static constexpr uint32_t sequence_done = ADC_ISR_EOS;
    static constexpr uint32_t overrun = ADC_ISR_OVR;
    static constexpr uint32_t injected_converted = ADC_ISR_JEOC;
    static constexpr uint32_t injected_done = ADC_ISR_JEOS;
    static constexpr uint32_t watchdog1 = ADC_ISR_AWD1;
    static constexpr uint32_t watchdog2 = ADC_ISR_AWD2;
    static constexpr uint32_t watchdog3 = ADC_ISR_AWD3;
    static constexpr uint32_t queue_overflow = ADC_ISR_JQOVF;
    static constexpr uint32_t all = 0x7FFu;
};
static_assert(ADC_IER_EOCIE == ADC_ISR_EOC && ADC_IER_AWD3IE == ADC_ISR_AWD3 && ADC_IER_OVRIE == ADC_ISR_OVR,
              "28.6.2: an enable sits at its flag's position");

/// The converter's configuration, one instance's (the clock is the common
/// block's, AdcClockConfig). Every field is a register field of
/// 28.6.4/28.6.5/28.6.6; adc_config_valid() is the arithmetic the chapter
/// asks of a combination.
struct AdcConfig {
    AdcRes resolution = AdcRes::bits12;
    bool left_aligned = false;                    ///< ALIGN; refused while oversampling
    bool continuous = false;                      ///< CONT
    uint8_t discontinuous = 0;                    ///< DISCEN, DISCNUM: 0 off, 1..8 ranks a trigger
    bool auto_delay = false;                      ///< AUTDLY
    bool overrun_overwrite = false;               ///< OVRMOD
    AdcTrigger trigger = AdcTrigger::tim1_oc1;    ///< EXTSEL, read only when `edge` is not none
    AdcEdge edge = AdcEdge::none;                 ///< EXTEN
    AdcDma dma = AdcDma::off;                     ///< DMAEN, DMACFG
    AdcSampleTime sample = AdcSampleTime::c24_5;  ///< every channel's SMP; sample_time() per channel after
    bool sample_plus = false;                     ///< SMPPLUS: 2.5 cycles become 3.5
    AdcSampling sampling = AdcSampling::normal;   ///< BULB, SMPTRIG
    bool oversample = false;                      ///< ROVSE, the regular group
    bool oversample_injected = false;             ///< JOVSE
    AdcOversampling ratio = AdcOversampling::x2;  ///< OVSR
    uint8_t shift = 0;                            ///< OVSS, 0..8
    bool triggered_oversampling = false;          ///< TROVS
    bool resumed_oversampling = false;            ///< ROVSM
    bool injected_auto = false;                   ///< JAUTO
    bool injected_discontinuous = false;          ///< JDISCEN
    uint32_t differential = 0;                    ///< DIFSEL: one bit a channel, written while disabled
};

/// The largest value the configuration delivers, before any offset: the
/// full scale less one, times the ratio, shifted.
constexpr uint32_t adc_result_max(const AdcConfig& c) {
    const uint32_t one = adc_sample_steps(c.resolution) - 1u;
    if (!(c.oversample || c.oversample_injected)) {
        return one;
    }
    return (one * adc_oversampling_ratio(c.ratio)) >> c.shift;
}

/// util/analog.hpp's `steps` for what result() returns as configured: one
/// conversion's full scale, times the oversampler's ratio and shifted.
constexpr uint32_t adc_result_steps(const AdcConfig& c) {
    if (!(c.oversample || c.oversample_injected)) {
        return adc_sample_steps(c.resolution);
    }
    return (adc_sample_steps(c.resolution) * adc_oversampling_ratio(c.ratio)) >> c.shift;
}

/// The combination rules of 28.4.12, 28.4.14, 28.4.19, 28.4.20, 28.4.26 and
/// table 291, as arithmetic.
constexpr bool adc_config_valid(const AdcConfig& c) {
    if (static_cast<uint8_t>(c.resolution) > 3u || c.discontinuous > 8u || c.shift > 8u ||
        static_cast<uint8_t>(c.sample) > 7u || static_cast<uint8_t>(c.sampling) > 2u ||
        static_cast<uint8_t>(c.ratio) > 7u || static_cast<uint8_t>(c.edge) > 3u) {
        return false;
    }
    if (c.dma != AdcDma::off && c.dma != AdcDma::one_shot && c.dma != AdcDma::circular) {
        return false;
    }
    if (c.edge != AdcEdge::none && !adc_trigger_code_valid(static_cast<uint8_t>(c.trigger))) {
        return false;
    }
    if (c.continuous && c.discontinuous != 0u) {
        return false;   // "forbidden to set both DISCEN = 1 and CONT = 1"
    }
    if (c.injected_auto && (c.discontinuous != 0u || c.injected_discontinuous)) {
        return false;   // 28.4.20: auto-injected and discontinuous exclude each other
    }
    if (c.sampling != AdcSampling::normal && (c.continuous || c.injected_auto)) {
        return false;   // bulb and trigger-controlled sampling: neither continuous nor injected
    }
    if (c.sampling == AdcSampling::trigger_controlled && c.edge != AdcEdge::rising) {
        // SMPTRIG: "EXTEN bit should be set to 01"; with EXTEN = 00 the
        // sampling is SWTRIG's to start and end (28.6.5), and no verb here
        // drives SWTRIG - ADSTART alone would never convert.
        return false;
    }
    const bool ovs = c.oversample || c.oversample_injected;
    if (ovs && c.left_aligned) {
        return false;   // ALIGN is ignored while oversampling (28.4.26's note)
    }
    if (c.oversample && !c.oversample_injected && !c.resumed_oversampling && c.triggered_oversampling) {
        return false;   // table 291: continued and triggered, not supported
    }
    if (c.oversample && c.oversample_injected && (!c.resumed_oversampling || c.triggered_oversampling)) {
        return false;   // table 291: both groups only in resumed, untriggered mode
    }
    if (ovs && adc_result_max(c) > 0xFFFFu) {
        return false;   // table 290: a sum past 16 bits is truncated, not saturated
    }
    if ((c.differential & ~0x000FFFFFu) != 0u || (c.differential & 1u) != 0u ||
        (c.differential & ((1u << 16) | (1u << 17))) != 0u) {
        return false;   // DIFSEL[0] is read-only; the internal channels are single-ended
    }
    return true;
}

/// The conversion time of channel `ch` sampled for `s`, in half ADC
/// cycles: sampling plus tSAR (28.4.12's TCONV).
constexpr uint32_t adc_conversion_half_cycles(AdcSampleTime s, bool plus, AdcRes r) {
    return static_cast<uint32_t>(adc_sample_half_cycles(s, plus)) + adc_sar_half_cycles(r);
}

/// ADC_CCR.DUAL (28.7.2): the dual modes of ADC1 (master) and ADC2.
enum class AdcDual : uint8_t {
    independent = 0,
    regular_injected_simultaneous = 1,
    regular_simultaneous_alternate = 2,
    interleaved_injected_simultaneous = 3,
    injected_simultaneous = 5,
    regular_simultaneous = 6,
    interleaved = 7,
    alternate_trigger = 9,
};

constexpr bool adc_dual_valid(AdcDual d) {
    const uint8_t v = static_cast<uint8_t>(d);
    return v <= 3u || (v >= 5u && v <= 7u) || v == 9u;
}

/// ADC_CCR.MDMA: one DMA request for both converters' data in ADC_CDR,
/// two half-words (12 and 10 bits) or two bytes (8 and 6 bits).
enum class AdcDualDma : uint8_t { off = 0, half_words = 2, bytes = 3 };

// =============================================================================
// The factory's measurements (DS14258 tables 27 and 101)
// =============================================================================

/// VREFINT_CAL, TS_CAL1 and TS_CAL2: raw 12-bit conversions ST took at
/// VDDA = VREF+ = 3.3 V, the first and second at 30 C, the third at
/// 130 C. Read-only, in the flash's read-only area.
struct AdcFactory {
    AdcFactory() = delete;

    static constexpr uint16_t characterization_mv = 3300;
    static constexpr int16_t ts_cal1_celsius = 30;
    static constexpr int16_t ts_cal2_celsius = 130;
    static constexpr uint32_t vrefint_cal_address = 0x08FFF810u;
    static constexpr uint32_t ts_cal1_address = 0x08FFF814u;
    static constexpr uint32_t ts_cal2_address = 0x08FFF818u;

    /// Whether a load from the read-only area is safe now: with the
    /// instruction cache on it faults unless the MPU makes the area
    /// non-cacheable (stm32h5/icache.hpp), which Icache::enable() does.
    static bool readable() { return !Icache::enabled() || Icache::read_only_area_protected(); }

    /// The three words, 0 where readable() is false.
    static uint16_t vrefint_cal() { return read(vrefint_cal_address); }
    static uint16_t ts_cal1() { return read(ts_cal1_address); }
    static uint16_t ts_cal2() { return read(ts_cal2_address); }

    /// Whether the words look like measurements: VREFINT_CAL inside the
    /// band DS14258 table 26's VREFINT (1.180..1.255 V) gives at 3.3 V
    /// (1464..1558 counts), and TS_CAL2 above TS_CAL1 (the sensor's slope is
    /// positive, table 100).
    static bool plausible() {
        const uint16_t v = vrefint_cal();
        return v >= 1464u && v <= 1558u && ts_cal2() > ts_cal1() && ts_cal1() != 0u;
    }

private:
    static uint16_t read(uint32_t address) {
        if (!readable()) {
            return 0;
        }
        return *reinterpret_cast<const volatile uint16_t*>(address);
    }
};

// =============================================================================
// Inputs
// =============================================================================

/// The channel a pad has on the converters, from the reserve's map: ADC1's
/// first, else ADC2's; 0xFF where the map does not have it.
template <class P>
constexpr uint8_t adc_default_channel() {
    const uint8_t a = adc_pad_channel(1, P::port_letter, P::pin_number);
    return a != 0xFFu ? a : adc_pad_channel(2, P::port_letter, P::pin_number);
}

/**
 * AnalogIn<P, ch>: pad P handed to channel ch (its INPx). Where the
 * reserve has read the map (the STM32H562 and H563), `ch` defaults to it
 * and a different number is refused; elsewhere the caller states it. A
 * pad bonded nowhere in the build's package does not compile
 * (stm32h5/pin.hpp). claim() puts the pad in analog mode - its digital
 * input off, so a select is the sequence store alone.
 */
template <class P, uint8_t ch = adc_default_channel<P>()>
struct AnalogIn {
    static_assert(ch <= 19u && ch != 16u && ch != 17u,
                  "brio AnalogIn: no pad on this channel (0..15, 18, 19 are the external ones, table 282 "
                  "and figures 239..241) - on a part whose map was not read, state the channel");
    static_assert(!adc_pad_map_read || adc_default_channel<P>() == ch,
                  "brio AnalogIn: the data sheet's map (DS14258, DS14540) gives this pad another channel (stm32h5/device_tables.hpp's "
                  "adc_pads), or none");
    using pin = P;
    static constexpr uint8_t channel = ch;
    static void claim() { P::analog(); }
    static void release() { P::analog(); }
};

/**
 * AnalogDiff<Pos, Neg, ch>: two pads as differential channel ch, Pos its
 * INPx and Neg its INNx (28.4.7). The pair is the data sheet's, checked
 * where the map was read; the channel must be set in AdcConfig.differential
 * (DIFSEL, written while the converter is disabled), and then the channel
 * whose INP is Neg must never be converted, on this converter or on the
 * other one that reaches the pad (28.4.7's caution, judged by the sequence
 * verbs and the DIFSEL writes of both, fact 6). Both inputs should sit near
 * VREF+/2, the common mode table 95 states (VCMIV, VREF/2 +- 10 %).
 */
template <class Pos, class Neg, uint8_t ch = adc_default_channel<Pos>()>
struct AnalogDiff {
    static_assert(ch >= 1u && ch <= 19u && ch != 16u && ch != 17u,
                  "brio AnalogDiff: channel 0 cannot be differential (DIFSEL[0] is read-only, 28.6.21), nor "
                  "can an internal channel");
    static_assert(!adc_pad_map_read || (adc_default_channel<Pos>() == ch &&
                                        (adc_pad_negative_of(1, Neg::port_letter, Neg::pin_number) == ch ||
                                         adc_pad_negative_of(2, Neg::port_letter, Neg::pin_number) == ch)),
                  "brio AnalogDiff: the data sheet's map (DS14258, DS14540) does not pair these pads (Pos must be INPx and Neg INNx of "
                  "one channel: PA4/PA5 on 18, PC1/PC2 on 11, PA1/PA0 on 1, ...)");
    using positive = Pos;
    using negative = Neg;
    static constexpr uint8_t channel = ch;
    static void claim() {
        Pos::analog();
        Neg::analog();
    }
    static void release() { claim(); }
};

// =============================================================================
// The common block
// =============================================================================

template <uint8_t n>
class Adc;

namespace adc_detail {
/// The common block converter n is in: 1 for ADC1 and ADC2, 3 for ADC3.
constexpr uint8_t block_of(uint8_t n) { return n == 3u ? uint8_t{3} : uint8_t{1}; }
/// What the driver remembers of a block, kept per BLOCK so that
/// AdcCommon<1> and AdcCommon<2>, one block, share it.
template <uint8_t block>
struct CommonState {
    static inline uint32_t hz = 0;
    static inline bool slow = false;
    static inline AdcClockMode mode = AdcClockMode::hclk_div4;
    static inline AdcKernelClock source = AdcKernelClock::hclk;
    static inline AdcPresc prescaler = AdcPresc::div4;
};
/// The channels converter n's sequence verbs last wrote, one bit a channel:
/// the regular group's and the injected group's, cleared by release() and
/// reset(). A DIFSEL write is judged against them (28.4.7's caution), its
/// own converter's and its partner's, so they live outside Adc<n>, where
/// both converters reach them.
template <uint8_t n>
struct HeldChannels {
    static inline uint32_t regular = 0;
    static inline uint32_t injected = 0;
    static uint32_t both() { return regular | injected; }
    static void clear() {
        regular = 0u;
        injected = 0u;
    }
};
} // namespace adc_detail

/**
 * AdcCommon<n>: the common registers converter n shares (28.7) - ADC1's and
 * ADC2's one block, ADC3's its own. The clock, the dual mode and the delay
 * are written only with every converter of the block disabled, and
 * clock() refuses otherwise.
 */
template <uint8_t n>
class AdcCommon {
    static_assert(adc_present(n), "brio AdcCommon: the device header declares no such ADC");
    static_assert(analog_known,
                  "brio AdcCommon: this part's ADC is not RM0481's (the H503's RM0492, the H5Ex/H5Fx's): "
                  "not read, so refused");

public:
    AdcCommon() = delete;

    /// The register block, as a type that depends on `n`: the H503's
    /// header declares a common block with CCR alone, and a refused part's
    /// body is not parsed against it.
    using Regs = std::conditional_t<(n > 0u), ADC_Common_TypeDef, void>;
    static Regs& regs() { return *reinterpret_cast<Regs*>(adc_common_base(n)); }

    /// The converters this block serves, as numbers: 1 and 2, or 3.
    static constexpr uint8_t first = n == 3u ? uint8_t{3} : uint8_t{1};
    static constexpr uint8_t last = n == 3u ? uint8_t{3} : (adc_present(2) ? uint8_t{2} : uint8_t{1});

    /// Whether every converter of the block is disabled (ADEN clear) - the
    /// state clock(), dual() and the delay are written in.
    static bool all_disabled() {
        for (uint8_t i = first; i <= last; ++i) {
            if ((reinterpret_cast<ADC_TypeDef*>(adc_base(i))->CR & ADC_CR_ADEN) != 0u) {
                return false;
            }
        }
        return true;
    }

    /// The clock: RCC_CCIPR5.ADCDACSEL for the kernel road (shared with the
    /// DAC), then CKMODE and PRESC. False, nothing written, while a
    /// converter of the block is enabled, for a configuration
    /// adc_clock_valid() refuses (a PLL2 R output the Clock type does not
    /// run among them), for a kernel source not running (HSIRDY, CSIRDY,
    /// HSERDY, PLL2RDY read), or for PLL2's R, the HSE, the HSI or the CSI
    /// while a DAC channel is enabled (ES0565 2.2.31: the DAC's output is wrong on a kernel
    /// clock other than HCLK or SYSCLK, and ADCDACSEL is its field too).
    /// Remembers the configuration and its rate (adc_hz()).
    template <typename Clock>
    static bool clock(Clock, const AdcClockConfig& c) {
        static_assert(Clock::is_static,
                      "brio Adc: a DynamicClock is refused - the converter's clock is HCLK or SYSCLK divided "
                      "(adc_hz()), and its sampling times and conversion rate are figures of one rate; "
                      "the ADCs take a static clock");
        gate();
        if (!adc_clock_valid<Clock>(c) || !all_disabled()) {
            return false;
        }
        if (c.mode == AdcClockMode::kernel) {
            if (!source_running(c.source)) {
                return false;
            }
            if (c.source != AdcKernelClock::hclk && c.source != AdcKernelClock::sysclk && dac_running()) {
                return false;
            }
            (void)Rcc::kernel_clock(5, RCC_CCIPR5_ADCDACSEL_Pos, 3, static_cast<uint32_t>(c.source));
        }
        ADC_Common_TypeDef& r = regs();
        r.CCR = (r.CCR & ~(ADC_CCR_CKMODE | ADC_CCR_PRESC)) |
                (static_cast<uint32_t>(c.mode) << ADC_CCR_CKMODE_Pos) |
                (c.mode == AdcClockMode::kernel ? static_cast<uint32_t>(c.prescaler) << ADC_CCR_PRESC_Pos : 0u);
        State::hz = adc_clock_hz<Clock>(c);
        State::slow = Clock::hclk_hz > 10u * State::hz;
        State::mode = c.mode;
        State::source = c.source;
        State::prescaler = c.prescaler;
        return true;
    }

    /// The converters' clock as clock() last set it, 0 before.
    static uint32_t adc_hz() { return State::hz; }
    /// Whether `c` is the configuration clock() last set: the same road
    /// and, on the kernel road, the same source and divider.
    static bool runs(const AdcClockConfig& c) {
        return State::hz != 0u && c.mode == State::mode &&
               (c.mode != AdcClockMode::kernel || (c.source == State::source && c.prescaler == State::prescaler));
    }
    /// Whether a DAC channel is enabled (DAC_CR's EN1 or EN2, its gate
    /// open): the state in which ES0565 2.2.31 forbids ADCDACSEL's other
    /// sources. One load of the gate and one of DAC_CR.
    static bool dac_running() {
        if constexpr (dac_present()) {
            return Rcc::ahb2_clock(RCC_AHB2ENR_DAC1EN) &&
                   (reinterpret_cast<const DAC_TypeDef*>(dac_base())->CR & (DAC_CR_EN1 | DAC_CR_EN2)) != 0u;
        } else {
            return false;
        }
    }
    /// Whether HCLK runs above ten times that clock (ES0565 2.7.5's ratio).
    static bool hclk_over_ten() { return State::slow; }

    /// Wake an internal source (28.4.31..34): VREFINT, VSENSE and VBAT/4
    /// through ADC_CCR's VREFEN, TSEN and VBATEN; VDDCORE through ADC2's
    /// OR.OP0 ("VDDCORE channel enabled, for both ADC2 and ADC3",
    /// 28.6.23). The DAC's outputs on ADC3 need no enable. A source wakes
    /// with a start-up of its own - VREFINT's buffer 4.4 us
    /// (tstart_vrefint), the sensor's 25.2 us (tstart_run), DS14258 tables
    /// 26 and 100 - which the caller leaves before its first conversion;
    /// VBATEN loads the battery through 4 x 26 kOhm while set (table 104),
    /// so it is set for a conversion and cleared after. False for a source
    /// no converter of this block sees.
    static bool internal(AdcInput s, bool on) {
        bool seen = false;
        for (uint8_t i = first; i <= last; ++i) {
            seen = seen || adc_input_channel(i, s) != 0xFFu;
        }
        if (!seen) {
            return false;
        }
        gate();
        switch (s) {
            case AdcInput::vrefint: ccr_bit(ADC_CCR_VREFEN, on); return true;
            case AdcInput::temperature: ccr_bit(ADC_CCR_TSEN, on); return true;
            case AdcInput::vbat: ccr_bit(ADC_CCR_VBATEN, on); return true;
            case AdcInput::vddcore:
                if constexpr (adc_present(2)) {
                    ADC_TypeDef& a2 = *reinterpret_cast<ADC_TypeDef*>(adc_base(2));
                    a2.OR = on ? (a2.OR | ADC_OR_OP0) : (a2.OR & ~ADC_OR_OP0);
                    return true;
                } else {
                    return false;
                }
            default: return true;   // the DAC's outputs on ADC3
        }
    }
    static bool internal(AdcInput s) {
        switch (s) {
            case AdcInput::vrefint: return (regs().CCR & ADC_CCR_VREFEN) != 0u;
            case AdcInput::temperature: return (regs().CCR & ADC_CCR_TSEN) != 0u;
            case AdcInput::vbat: return (regs().CCR & ADC_CCR_VBATEN) != 0u;
            case AdcInput::vddcore:
                if constexpr (adc_present(2)) {
                    return (reinterpret_cast<ADC_TypeDef*>(adc_base(2))->OR & ADC_OR_OP0) != 0u;
                } else {
                    return false;
                }
            default: return true;
        }
    }

    /**
     * The dual mode of ADC1 (master) and ADC2 (28.4.30): DUAL and DELAY with
     * both converters disabled, MDMA and DMACFG with their regular groups
     * idle. In a dual mode the slave's CONT, AUTDLY, DISCEN, DISCNUM,
     * JDISCEN, JQM and JAUTO follow the master's, and only the master's
     * triggers and ADSTART/ADSTP count. False, nothing written, on a block
     * with no pair (ADC3), for a reserved mode or a delay past 15, while a
     * converter is enabled, and for one DMA request in a regular
     * simultaneous mode unless both converters overwrite on overrun
     * (ES0565 2.7.6's first workaround: OVRMOD = 0 there may shift the
     * slave's data). In the interleaved modes two injected conversions
     * back to back may start a regular one nobody triggered (ES0565 2.7.3):
     * keep the injected triggers further apart than an injected conversion.
     */
    static bool dual(AdcDual mode, AdcDualDma dma = AdcDualDma::off, bool circular = false, uint8_t delay = 0) {
        if constexpr (!adc_in_pair(n)) {
            (void)mode;
            (void)dma;
            (void)circular;
            (void)delay;
            return false;
        } else {
            if (!adc_dual_valid(mode) || delay > 15u || !all_disabled() ||
                (static_cast<uint8_t>(dma) != 0u && static_cast<uint8_t>(dma) != 2u &&
                 static_cast<uint8_t>(dma) != 3u)) {
                return false;
            }
            const bool regular_simultaneous = mode == AdcDual::regular_simultaneous ||
                                              mode == AdcDual::regular_injected_simultaneous ||
                                              mode == AdcDual::regular_simultaneous_alternate;
            if (dma != AdcDualDma::off && regular_simultaneous) {
                const bool m = (reinterpret_cast<ADC_TypeDef*>(adc_base(1))->CFGR & ADC_CFGR_OVRMOD) != 0u;
                const bool s = (reinterpret_cast<ADC_TypeDef*>(adc_base(2))->CFGR & ADC_CFGR_OVRMOD) != 0u;
                if (!m || !s) {
                    return false;
                }
            }
            ADC_Common_TypeDef& r = regs();
            r.CCR = (r.CCR & ~(ADC_CCR_DUAL | ADC_CCR_DELAY | ADC_CCR_MDMA | ADC_CCR_DMACFG)) |
                    static_cast<uint32_t>(mode) | (static_cast<uint32_t>(delay) << ADC_CCR_DELAY_Pos) |
                    (static_cast<uint32_t>(dma) << ADC_CCR_MDMA_Pos) | (circular ? ADC_CCR_DMACFG : 0u);
            return true;
        }
    }
    static AdcDual dual_mode() { return static_cast<AdcDual>(regs().CCR & ADC_CCR_DUAL); }

    /// ADC_CSR: the image of both converters' flags (master low, slave from
    /// bit 16); read-only, a flag is cleared in its own ADC_ISR.
    static uint32_t status() { return regs().CSR; }
    /// ADC_CDR: the master's regular datum low, the slave's high (or, with
    /// MDMA = bytes, both bytes in the low half).
    static uint32_t data() { return regs().CDR; }
    static volatile void* data_address() { return &regs().CDR; }

private:
    static void ccr_bit(uint32_t mask, bool on) {
        regs().CCR = on ? (regs().CCR | mask) : (regs().CCR & ~mask);
    }

    /// The block's gate (RCC_AHB2ENR.ADCEN, or ADC3EN), opened if closed:
    /// with it closed every register reads 0 and ignores a write.
    static void gate() {
        if (!Rcc::ahb2_clock(adc_clock_mask(n))) {
            Rcc::ahb2_clock(adc_clock_mask(n), true);
        }
    }

    static bool source_running(AdcKernelClock s) {
        switch (s) {
            case AdcKernelClock::hclk:
            case AdcKernelClock::sysclk: return true;
            case AdcKernelClock::hse: return Rcc::hse_ready();
            case AdcKernelClock::hsi: return Rcc::hsi_ready();
            case AdcKernelClock::csi: return Rcc::csi_ready();
            case AdcKernelClock::pll2_r: return Rcc::pll_ready(2);
            default: return false;
        }
    }

    using State = adc_detail::CommonState<adc_detail::block_of(n)>;
};

// =============================================================================
// The converter
// =============================================================================

template <uint8_t n>
class Adc {
    static_assert(adc_present(n), "brio Adc: the device header declares no such ADC (ADC3 is the H543/553's)");
    static_assert(analog_known,
                  "brio Adc: this part's ADC is not RM0481's (the H503's RM0492, the H5Ex/H5Fx's): not "
                  "read, so refused");

public:
    Adc() = delete;

    using Common = AdcCommon<n>;

    /// The external channels 0..19 (16 and 17 internal on ADC1 and ADC2).
    static constexpr uint8_t channels = 20;
    static constexpr IRQn_Type irq() { return adc_irq(n); }
    static ADC_TypeDef& regs() { return *reinterpret_cast<ADC_TypeDef*>(adc_base(n)); }

    /// Whether 28.4.7's caution is judged here (fact 6): where the pad map
    /// was read, on ADC1 and ADC2; the check compiles out elsewhere.
    static constexpr bool judged = adc_pad_map_read && n <= 2u;
    /// The other converter of the pair (ADC2 for ADC1, ADC1 for ADC2),
    /// read only where adc_in_pair(n).
    static constexpr uint8_t partner = n == 1u ? uint8_t{2} : uint8_t{1};

    /// Table 142's request and the regular data register, for a stream.
    static constexpr uint8_t dma_request = gpdma_adc_request(n);
    static volatile void* data_address() { return &regs().DR; }

    // ---- the gate ---------------------------------------------------------------

    /// RCC_AHB2ENR.ADCEN, ADC1's and ADC2's one gate (ADC3EN on the
    /// H543/553): opened by init(), never closed by one converter.
    static void bus_clock(bool on) { Rcc::ahb2_clock(adc_clock_mask(n), on); }
    static bool bus_clock() { return Rcc::ahb2_clock(adc_clock_mask(n)); }
    /// The RCC's reset pulse: every converter behind the gate, and their
    /// common block, back to reset (Deep-power-down) - a setup verb for a
    /// program that owns them all.
    static void reset() {
        Rcc::ahb2_reset(adc_reset_mask(n));
        if constexpr (judged) {   // the sequences back to their reset value, held by no verb
            Held::clear();
            if constexpr (adc_in_pair(n)) {
                adc_detail::HeldChannels<partner>::clear();
            }
        }
    }

    // ---- power and calibration (fact 1) ---------------------------------------------

    static bool enabled() { return (regs().CR & ADC_CR_ADEN) != 0u; }
    static bool regulator() { return (regs().CR & ADC_CR_ADVREGEN) != 0u; }
    static bool deep_power_down() { return (regs().CR & ADC_CR_DEEPPWD) != 0u; }

    /// Leave Deep-power-down, raise the regulator and wait tADCVREG_STUP
    /// (10 us at most, DS14258 table 95) - delay_us, so SysTick must be
    /// counting. False on an enabled converter or a delay that cannot run.
    template <typename Clock>
    static bool regulator_on(Clock clock) {
        if (enabled()) {
            return false;
        }
        if (regulator()) {
            return true;
        }
        regs().CR = 0u;                  // DEEPPWD cleared, every command clear
        regs().CR = ADC_CR_ADVREGEN;
        return delay_us(clock, 10);
    }

    /// Back to Deep-power-down (28.4.6), the calibration lost: writing
    /// DEEPPWD clears ADVREGEN itself. False on an enabled converter.
    static bool power_down() {
        if (enabled()) {
            return false;
        }
        regs().CR = ADC_CR_DEEPPWD;
        return true;
    }

    /// The self-calibration (28.4.8's procedure): single-ended, or
    /// differential with `differential` true; the factor lands in
    /// ADC_CALFACT. Waits for ADCAL to clear, at most `spins` reads - sized
    /// for the data sheet's tOFF_CAL, 1335 ADC cycles, 890 us at the 1.5 MHz
    /// floor (the bench measures some 130 cycles). False on an enabled
    /// converter, one with its regulator off, or a calibration that never
    /// ends.
    static bool calibrate(bool differential = false, uint32_t spins = 0x200000u) {
        ADC_TypeDef& r = regs();
        if (enabled() || !regulator()) {
            return false;
        }
        const uint32_t base = ADC_CR_ADVREGEN | (differential ? ADC_CR_ADCALDIF : 0u);
        r.CR = base;
        r.CR = base | ADC_CR_ADCAL;
        for (uint32_t i = 0; i < spins; ++i) {
            if ((r.CR & ADC_CR_ADCAL) == 0u) {
                r.CR = ADC_CR_ADVREGEN;   // ADCALDIF back to 0: the command words keep it there
                return true;
            }
        }
        return false;
    }

    /// ADC_CALFACT whole: CALFACT_S in bits 6:0, CALFACT_D in 22:16.
    static uint32_t calibration() { return regs().CALFACT; }
    static uint8_t calibration_single() { return static_cast<uint8_t>(regs().CALFACT & ADC_CALFACT_CALFACT_S); }
    static uint8_t calibration_differential() {
        return static_cast<uint8_t>((regs().CALFACT & ADC_CALFACT_CALFACT_D) >> ADC_CALFACT_CALFACT_D_Pos);
    }

    /// Write saved factors back (28.4.8's second procedure, after a
    /// Standby or a Deep-power-down lost them): legal only with the
    /// converter ENABLED and idle, injected into the analog part at the next
    /// conversion. False otherwise, or for a factor past 7 bits.
    static bool set_calibration(uint8_t single, uint8_t differential) {
        if (!enabled() || converting() || converting_injected() || single > 0x7Fu || differential > 0x7Fu) {
            return false;
        }
        regs().CALFACT = static_cast<uint32_t>(single) | (static_cast<uint32_t>(differential) << ADC_CALFACT_CALFACT_D_Pos);
        return true;
    }

    /// The enable handshake (28.4.9): ADRDY cleared, ADEN set - and set
    /// again while it reads clear, for the four ADC cycles after a
    /// calibration in which ADEN "cannot be set" - until ADRDY, at most
    /// `spins` reads. tSTAB is one conversion cycle (table 95). False with
    /// the regulator off or ADRDY never rising.
    static bool enable(uint32_t spins = 0x100000u) {
        ADC_TypeDef& r = regs();
        if (!regulator()) {
            return false;
        }
        if (enabled() && (r.ISR & ADC_ISR_ADRDY) != 0u) {
            return true;
        }
        r.ISR = ADC_ISR_ADRDY;
        for (uint32_t i = 0; i < spins; ++i) {
            if ((r.CR & ADC_CR_ADEN) == 0u) {
                r.CR = ADC_CR_ADVREGEN | ADC_CR_ADEN;
            }
            if ((r.ISR & ADC_ISR_ADRDY) != 0u) {
                return true;
            }
        }
        return false;
    }

    /// Stop both groups (stop()), then ADDIS and wait for ADEN to fall
    /// (28.4.9's procedure), each wait at most `spins` reads. True on a
    /// converter already disabled.
    static bool disable(uint32_t spins = 0x100000u) {
        ADC_TypeDef& r = regs();
        if (!enabled()) {
            return true;
        }
        if (!stop(spins)) {
            return false;
        }
        r.CR = ADC_CR_ADVREGEN | ADC_CR_ADDIS;
        for (uint32_t i = 0; i < spins; ++i) {
            if ((r.CR & ADC_CR_ADEN) == 0u) {
                return true;
            }
        }
        return false;
    }

    // ---- configuration (fact 2) -----------------------------------------------------

    static constexpr bool config_valid(const AdcConfig& c) { return adc_config_valid(c); }

    /// CFGR, CFGR2 and both SMPRs from `c`, every channel at `c.sample`
    /// (sample_time() changes one after). Legal with both groups idle:
    /// false, nothing written, otherwise, or for a configuration
    /// adc_config_valid() refuses, or one whose DIFSEL differs from what
    /// the converter holds while it is enabled (DIFSEL is written disabled:
    /// disable(), configure(), enable()), or - disabled - a differential
    /// channel whose negative input is the pad of a channel a sequence verb
    /// left in this converter's sequences or its partner's (fact 6). The
    /// watchdog-1 fields of CFGR are kept; JQDIS stays set (fact 3).
    static bool configure(const AdcConfig& c) {
        ADC_TypeDef& r = regs();
        if (!adc_config_valid(c) || converting() || converting_injected() || !differential_ok(c.differential)) {
            return false;
        }
        if (enabled()) {
            if (r.DIFSEL != c.differential) {
                return false;
            }
        } else {
            if (!difsel_clear(c.differential)) {
                return false;
            }
            r.DIFSEL = c.differential;
        }
        constexpr uint32_t awd = ADC_CFGR_AWD1CH | ADC_CFGR_AWD1EN | ADC_CFGR_JAWD1EN | ADC_CFGR_AWD1SGL;
        r.CFGR = (r.CFGR & awd) | cfgr_word(c);
        r.CFGR2 = cfgr2_word(c);
        const uint32_t smp = static_cast<uint32_t>(c.sample) & 7u;
        uint32_t all = 0;
        for (uint32_t i = 0; i < 10u; ++i) {
            all |= smp << (3u * i);
        }
        r.SMPR1 = all | (c.sample_plus ? ADC_SMPR1_SMPPLUS : 0u);
        r.SMPR2 = all;
        if ((c.differential & (1u << 1)) != 0u) {
            channel0_switch();
        }
        cfg_ = c;
        return true;
    }
    static const AdcConfig& config() { return cfg_; }

    /**
     * The whole bring-up, once, from setup: the gate, the common clock
     * (when no converter of the block is enabled yet; otherwise `ck` must be
     * the configuration the block already runs, AdcCommon::runs()), the
     * regulator, DIFSEL, the calibrations (single-ended, and differential
     * where `c.differential` names a channel), the enable handshake, then
     * configure(). False at the first step that fails, the converter left
     * disabled; nothing is said about which. It spends real microseconds -
     * the regulator's 10, a calibration of some 130 ADC cycles (two with a
     * differential channel; DS14258 table 95 prints tOFF_CAL as 1335 with no
     * unit, docs/stm32h5/adc.md), the enable - each wait bounded.
     */
    template <typename Clock>
    static bool init(Clock clock, const AdcConfig& c, const AdcClockConfig& ck = {}) {
        static_assert(Clock::is_static,
                      "brio Adc: a DynamicClock is refused - the converter's clock is HCLK or SYSCLK divided "
                      "(adc_hz()), and its sampling times and conversion rate are figures of one rate; "
                      "the ADCs take a static clock");
        if (!adc_config_valid(c) || !adc_clock_valid<Clock>(ck)) {
            return false;
        }
        if (!bus_clock()) {
            bus_clock(true);
        }
        if (!disable()) {
            return false;
        }
        if (Common::all_disabled()) {
            if (!Common::clock(clock, ck)) {
                return false;
            }
        } else if (!Common::runs(ck)) {
            return false;
        }
        if (!regulator_on(clock) || !differential_ok(c.differential) || !difsel_clear(c.differential)) {
            return false;
        }
        regs().DIFSEL = c.differential;
        if (!calibrate(false)) {
            return false;
        }
        if (c.differential != 0u && !calibrate(true)) {
            return false;
        }
        if (!enable()) {
            return false;
        }
        return configure(c);
    }

    /// Put the converter away: both groups stopped, disabled, back to
    /// Deep-power-down, its interrupts and DMA request off; DIFSEL and both
    /// sequences back to their reset values, so that a released converter
    /// holds no pad from its partner (fact 6). The gate stays open (its
    /// partner may run).
    static void release() {
        ADC_TypeDef& r = regs();
        r.IER = 0u;
        const bool off = disable();
        r.CFGR = ADC_CFGR_JQDIS;
        if (off) {   // DIFSEL is written disabled, the sequences with both groups idle (fact 2)
            r.DIFSEL = 0u;
            r.SQR1 = 0u;
            r.SQR2 = 0u;
            r.SQR3 = 0u;
            r.SQR4 = 0u;
            r.JSQR = 0u;
            if constexpr (judged) {
                Held::clear();
            }
        }
        (void)power_down();
    }

    /// The converters' clock this converter runs on (AdcCommon::adc_hz()).
    static uint32_t adc_hz() { return Common::adc_hz(); }

    /// One channel's sampling time, both groups idle. False otherwise or
    /// for a channel past 19.
    static bool sample_time(uint8_t ch, AdcSampleTime s) {
        if (ch >= channels || converting() || converting_injected()) {
            return false;
        }
        volatile uint32_t& smpr = ch < 10u ? regs().SMPR1 : regs().SMPR2;
        const uint32_t pos = 3u * (ch < 10u ? ch : ch - 10u);
        smpr = (smpr & ~(7u << pos)) | (static_cast<uint32_t>(s) << pos);
        return true;
    }
    static AdcSampleTime sample_time(uint8_t ch) {
        const uint32_t smpr = ch < 10u ? regs().SMPR1 : regs().SMPR2;
        const uint32_t pos = 3u * (ch < 10u ? ch : ch - 10u);
        return static_cast<AdcSampleTime>((smpr >> pos) & 7u);
    }

    /// Channel ch's conversion in half ADC cycles as configured.
    static uint32_t conversion_half_cycles(uint8_t ch) {
        return adc_conversion_half_cycles(sample_time(ch), (regs().SMPR1 & ADC_SMPR1_SMPPLUS) != 0u,
                                          cfg_.resolution);
    }

    // ---- inputs and the regular sequence ----------------------------------------------

    template <class P, uint8_t ch>
    static constexpr uint8_t input_code(AnalogIn<P, ch>) {
        static_assert(!adc_pad_map_read || adc_pad(n, P::port_letter, P::pin_number) != nullptr,
                      "brio Adc: this converter does not reach that pad (DS14258, DS14540: PF11/PF12 are ADC1's alone, "
                      "PF13/PF14 ADC2's)");
        return ch;
    }
    template <class Pos, class Neg, uint8_t ch>
    static constexpr uint8_t input_code(AnalogDiff<Pos, Neg, ch>) {
        static_assert(!adc_pad_map_read || adc_pad(n, Pos::port_letter, Pos::pin_number) != nullptr,
                      "brio Adc: this converter does not reach that pad");
        return ch;
    }
    /// An internal source's channel on this converter (table 282). An
    /// input this converter does not see fails a constant evaluation - the
    /// sampler's list and every constexpr use refuse it at compile time; at
    /// run time it answers 0xFF and select() refuses it.
    static constexpr uint8_t input_code(AdcInput in) {
        const uint8_t c = adc_input_channel(n, in);
        if (c == 0xFFu) {
            input_not_on_this_converter();
        }
        return c;
    }

    template <class P, uint8_t ch>
    static void claim(AnalogIn<P, ch> in) { decltype(in)::claim(); }
    template <class Pos, class Neg, uint8_t ch>
    static void claim(AnalogDiff<Pos, Neg, ch> in) { decltype(in)::claim(); }
    static void claim(AdcInput) {}

    /// Select one input as the whole regular sequence (L = 0, SQ1), for a
    /// single conversion or the sampler's walk. A running regular group is
    /// stopped first (ADSTP, waited, bounded) and restarted after, so under
    /// a hardware pace one trigger may go unanswered and no result is
    /// labelled with the wrong input. void, as util/analog_sampler.hpp
    /// wants; select_sync() answers.
    template <class P, uint8_t ch>
    static void select(AnalogIn<P, ch> in) { (void)select_channel(input_code(in)); }
    template <class Pos, class Neg, uint8_t ch>
    static void select(AnalogDiff<Pos, Neg, ch> in) { (void)select_channel(input_code(in)); }
    static void select(AdcInput in) { (void)select_channel(adc_input_channel(n, in)); }
    template <typename In>
    static bool select_sync(In in) {
        if constexpr (std::is_same_v<In, AdcInput>) {
            return select_channel(adc_input_channel(n, in));
        } else {
            return select_channel(input_code(in));
        }
    }

    /// The channel-number form, false for a channel past 19 or a stop that
    /// does not end.
    static bool select_channel(uint8_t ch, uint32_t spins = 0x100000u) {
        return sequence(&ch, 1, spins);
    }

    /**
     * The regular sequence: `count` channels (1..16) converted in the
     * order given, SQR1..SQR4 and L (28.6.11..14). A running regular group
     * is stopped first and restarted after (as select()). False, nothing
     * written, for a count outside 1..16, a channel past 19, a channel
     * whose pad is the negative input of a channel differential on this
     * converter or on its partner (28.4.7's caution, fact 6), or a stop
     * that does not end.
     */
    static bool sequence(const uint8_t* order, uint8_t count, uint32_t spins = 0x100000u) {
        if (order == nullptr || count == 0u || count > 16u) {
            return false;
        }
        uint32_t named = 0;
        for (uint8_t i = 0; i < count; ++i) {
            if (order[i] >= channels) {
                return false;
            }
            named |= 1u << order[i];
        }
        if ((named & shadowed()) != 0u) {
            return false;
        }
        const bool zero = (named & 1u) != 0u;
        ADC_TypeDef& r = regs();
        const bool running = converting();
        if (running && !stop_regular(spins)) {
            return false;
        }
        if (zero) {
            channel0_switch();
        }
        uint32_t sq[4] = {static_cast<uint32_t>(count - 1u), 0u, 0u, 0u};
        for (uint8_t i = 0; i < count; ++i) {
            const uint8_t slot = static_cast<uint8_t>(i + 1u);   // SQ1 sits after L in SQR1
            sq[slot / 5u] |= static_cast<uint32_t>(order[i]) << (6u * (slot % 5u));
        }
        r.SQR1 = sq[0];
        r.SQR2 = sq[1];
        r.SQR3 = sq[2];
        r.SQR4 = sq[3];
        if constexpr (judged) {
            Held::regular = named;
        }
        if (running) {
            start();
        }
        return true;
    }

    static uint8_t sequence_length() { return static_cast<uint8_t>((regs().SQR1 & ADC_SQR1_L) + 1u); }
    static uint8_t sequence_channel(uint8_t rank) {
        const uint8_t slot = static_cast<uint8_t>(rank + 1u);
        const volatile uint32_t* sqr = &regs().SQR1;
        return static_cast<uint8_t>((sqr[slot / 5u] >> (6u * (slot % 5u))) & 0x1Fu);
    }

    /// The input code in effect for the sampler: the first rank's channel,
    /// one load of SQR1 - the silicon's answer, not a kept copy.
    static uint8_t selected() { return static_cast<uint8_t>((regs().SQR1 >> ADC_SQR1_SQ1_Pos) & 0x1Fu); }

    // ---- conversions ------------------------------------------------------------------

    static bool converting() { return (regs().CR & ADC_CR_ADSTART) != 0u; }
    static bool converting_injected() { return (regs().CR & ADC_CR_JADSTART) != 0u; }

    /// ADSTART: a software-triggered sequence starts now, a hardware-
    /// triggered one at its next edge (28.4.15). One store - the command
    /// bits written as 0 do nothing (rs), the regulator kept.
    static void start() { regs().CR = ADC_CR_ADVREGEN | ADC_CR_ADSTART; }

    /// Stop both groups (28.4.17): ADSTP and JADSTP where each runs, then
    /// wait for ADSTART and JADSTART to fall, at most `spins` reads each.
    /// With HCLK above ten times the ADC clock the injected group's stop
    /// waits first (bounded) for JEOS - ES0565 2.7.5's workaround. In auto-injection (JAUTO) ADSTP stops both.
    static bool stop(uint32_t spins = 0x100000u) {
        if (!cfg_.injected_auto && converting_injected()) {
            ADC_TypeDef& r = regs();
            if (Common::hclk_over_ten()) {
                for (uint32_t i = 0; i < spins && (r.ISR & ADC_ISR_JEOS) == 0u; ++i) {
                }
            }
            r.CR = ADC_CR_ADVREGEN | ADC_CR_JADSTP;
            for (uint32_t i = 0; converting_injected(); ++i) {
                if (i >= spins) {
                    return false;
                }
            }
        }
        return stop_regular(spins);
    }

    static bool ready() { return (regs().ISR & ADC_ISR_EOC) != 0u; }
    static bool sequence_done() { return (regs().ISR & ADC_ISR_EOS) != 0u; }
    static bool overrun() { return (regs().ISR & ADC_ISR_OVR) != 0u; }

    /// ADC_DR: the regular group's oldest datum (a three-stage FIFO stands
    /// behind it with OVRMOD = 0). Reading it clears EOC. Signed - two's
    /// complement in 16 bits - when an offset is enabled for the channel.
    static uint16_t result() { return static_cast<uint16_t>(regs().DR); }

    /// One conversion of the selected sequence's first rank: start(), then
    /// EOC polled at most `spins` times. False on a timeout, the converter
    /// disabled, or a hardware trigger configured.
    static bool read(uint16_t& out, uint32_t spins = 0x100000u) {
        if (!enabled() || cfg_.edge != AdcEdge::none) {
            return false;
        }
        start();
        for (uint32_t i = 0; i < spins; ++i) {
            if (ready()) {
                out = result();
                return true;
            }
        }
        return false;
    }
    /// The same, 0 on any failure.
    static uint16_t read(uint32_t spins = 0x100000u) {
        uint16_t v = 0;
        return read(v, spins) ? v : uint16_t{0};
    }
    /// `count` conversions, the last returned: the earlier ones settle a
    /// source that a change of channel disturbed.
    static uint16_t read_settled(uint8_t count, uint32_t spins = 0x100000u) {
        uint16_t v = 0;
        for (uint8_t i = 0; i < count; ++i) {
            v = read(spins);
        }
        return v;
    }

    /// util/analog.hpp's `steps` for result() as configured (fact 5).
    static uint32_t result_steps() { return adc_result_steps(cfg_); }
    static uint32_t sample_steps() { return adc_sample_steps(cfg_.resolution); }

    // ---- the injected group -----------------------------------------------------------

    /**
     * The injected sequence: `count` channels (1..4), the trigger and its
     * edge (none = JADSTART), in JSQR (28.6.16), with the injected group
     * idle. The queue of contexts stays disabled (fact 3), so a write is
     * the whole context. False otherwise, for a reserved trigger, or for a
     * channel sequence() would refuse (fact 6).
     */
    static bool injected_sequence(const uint8_t* order, uint8_t count,
                                  AdcInjectedTrigger trigger = AdcInjectedTrigger::tim1_trgo,
                                  AdcEdge edge = AdcEdge::none) {
        if (order == nullptr || count == 0u || count > 4u || converting_injected() ||
            (edge != AdcEdge::none && !adc_injected_trigger_code_valid(static_cast<uint8_t>(trigger)))) {
            return false;
        }
        uint32_t w = static_cast<uint32_t>(count - 1u);
        uint32_t named = 0;
        for (uint8_t i = 0; i < count; ++i) {
            if (order[i] >= channels) {
                return false;
            }
            named |= 1u << order[i];
            w |= static_cast<uint32_t>(order[i]) << (ADC_JSQR_JSQ1_Pos + 6u * i);
        }
        if ((named & shadowed()) != 0u) {
            return false;
        }
        if ((named & 1u) != 0u) {
            channel0_switch();
        }
        w |= static_cast<uint32_t>(edge) << ADC_JSQR_JEXTEN_Pos;
        if (edge != AdcEdge::none) {
            w |= static_cast<uint32_t>(trigger) << ADC_JSQR_JEXTSEL_Pos;
        }
        regs().JSQR = w;
        if constexpr (judged) {
            Held::injected = named;
        }
        return true;
    }

    /// JADSTART (28.4.15). Not with JAUTO set, where ADSTART starts both.
    static void start_injected() { regs().CR = ADC_CR_ADVREGEN | ADC_CR_JADSTART; }
    static bool injected_done() { return (regs().ISR & ADC_ISR_JEOS) != 0u; }

    /// ADC_JDRk (k = 0..3, the sequence's rank): the datum, signed when an
    /// offset applies. Reading it clears JEOC.
    static int16_t injected_result(uint8_t k) {
        const volatile uint32_t* jdr = &regs().JDR1;
        return static_cast<int16_t>(jdr[k & 3u] & 0xFFFFu);
    }

    // ---- offsets ------------------------------------------------------------------------

    /**
     * Offset k (0..3, ADC_OFR1..4): `value` subtracted from channel `ch`'s
     * conversions - added with `positive` - with the result signed, or
     * saturated at 0 and full scale with `saturate` (28.4.26). Both groups
     * idle. False otherwise, for a value past 12 bits or with low bits the
     * resolution leaves out (table 286), a channel another enabled offset
     * already names (28.6.17's rule), or while the oversampler is on
     * (offsets are ignored there).
     */
    static bool offset(uint8_t k, uint8_t ch, uint16_t value, bool positive = false, bool saturate = false) {
        if (k > 3u || ch >= channels || value > 0xFFFu || converting() || converting_injected() ||
            cfg_.oversample || cfg_.oversample_injected) {
            return false;
        }
        const uint16_t low = static_cast<uint16_t>((1u << (2u * static_cast<uint32_t>(cfg_.resolution))) - 1u);
        if ((value & low) != 0u) {
            return false;
        }
        volatile uint32_t* ofr = &regs().OFR1;
        for (uint8_t j = 0; j < 4u; ++j) {
            const uint32_t o = ofr[j];
            if (j != k && (o & ADC_OFR1_OFFSET1_EN) != 0u &&
                ((o & ADC_OFR1_OFFSET1_CH) >> ADC_OFR1_OFFSET1_CH_Pos) == ch) {
                return false;
            }
        }
        ofr[k] = ADC_OFR1_OFFSET1_EN | (static_cast<uint32_t>(ch) << ADC_OFR1_OFFSET1_CH_Pos) |
                 (positive ? ADC_OFR1_OFFSETPOS : 0u) | (saturate ? ADC_OFR1_SATEN : 0u) | value;
        return true;
    }
    static bool offset_off(uint8_t k) {
        if (k > 3u || converting() || converting_injected()) {
            return false;
        }
        (&regs().OFR1)[k] = 0u;
        return true;
    }

    // ---- the analog watchdogs (28.4.28) ---------------------------------------------------

    /**
     * Watchdog 1: a window of 12-bit thresholds over every channel or one
     * (`channel` with `single`), on the regular group, the injected one or
     * both, with a filter of 1..8 consecutive detections (AWDFILT, valid
     * only with one channel converted, 28.4.28). Both groups idle. Its
     * thresholds compare the raw 12-bit datum before alignment and offset;
     * at a lower resolution their low bits must be zero (table 288), and
     * oversampled, the top 12 bits of the 16 (28.4.29). Its signal to the
     * timers (ADC_AWD1_OUT) is also reset by an unguarded channel's
     * conversion (ES0565 2.7.4): take only its rising edge then. False
     * otherwise.
     */
    static bool watchdog1(uint16_t low, uint16_t high, bool regular = true, bool injected = false,
                          bool single = false, uint8_t channel = 0, uint8_t filter = 1) {
        if (low > 0xFFFu || high > 0xFFFu || channel >= channels || filter < 1u || filter > 8u ||
            converting() || converting_injected() || !thresholds_aligned(low, high)) {
            return false;
        }
        ADC_TypeDef& r = regs();
        r.TR1 = (static_cast<uint32_t>(high) << ADC_TR1_HT1_Pos) |
                (static_cast<uint32_t>(filter - 1u) << ADC_TR1_AWDFILT_Pos) | low;
        constexpr uint32_t mask = ADC_CFGR_AWD1CH | ADC_CFGR_AWD1EN | ADC_CFGR_JAWD1EN | ADC_CFGR_AWD1SGL;
        r.CFGR = (r.CFGR & ~mask) | (static_cast<uint32_t>(channel) << ADC_CFGR_AWD1CH_Pos) |
                 (regular ? ADC_CFGR_AWD1EN : 0u) | (injected ? ADC_CFGR_JAWD1EN : 0u) |
                 (single ? ADC_CFGR_AWD1SGL : 0u);
        return true;
    }
    static bool watchdog1_off() {
        if (converting() || converting_injected()) {
            return false;
        }
        regs().CFGR = regs().CFGR & ~(ADC_CFGR_AWD1EN | ADC_CFGR_JAWD1EN | ADC_CFGR_AWD1SGL | ADC_CFGR_AWD1CH);
        return true;
    }

    /// Watchdogs 2 and 3: a channel mask each (AWDxCH, the mask is also the
    /// enable - zero turns one off) and 8-bit thresholds, compared with
    /// the datum's top 8 bits (table 289). Both groups idle. False
    /// otherwise.
    static bool watchdog2(uint32_t mask, uint8_t low, uint8_t high) { return watchdog_23(false, mask, low, high); }
    static bool watchdog3(uint32_t mask, uint8_t low, uint8_t high) { return watchdog_23(true, mask, low, high); }

    /// The thresholds alone, live (28.4.28: the guarded conversion in
    /// flight is masked, the new window in force from the next). Watchdogs 2
    /// and 3 take 8 bits in one store, any context. Watchdog 1 takes 12 bits
    /// in a read-modify-write of ADC_TR1 that keeps its filter (AWDFILT):
    /// legal from an interrupt handler too, as long as watchdog1() does not
    /// run in another context at the same time. False for a watchdog outside
    /// 1..3 or a threshold too wide.
    static bool watchdog_thresholds(uint8_t watchdog, uint16_t low, uint16_t high) {
        ADC_TypeDef& r = regs();
        switch (watchdog) {
            case 1:
                if (low > 0xFFFu || high > 0xFFFu) {
                    return false;
                }
                r.TR1 = (r.TR1 & ADC_TR1_AWDFILT) | (static_cast<uint32_t>(high) << ADC_TR1_HT1_Pos) | low;
                return true;
            case 2:
            case 3:
                if (low > 0xFFu || high > 0xFFu) {
                    return false;
                }
                (watchdog == 2 ? r.TR2 : r.TR3) = (static_cast<uint32_t>(high) << 16) | low;
                return true;
            default: return false;
        }
    }

    // ---- flags, interrupts, the vector body -------------------------------------------------

    static uint32_t flags() { return regs().ISR; }
    static bool flag(uint32_t mask) { return (regs().ISR & mask) != 0u; }
    /// ADC_ISR is write-one-to-clear (28.6.1).
    static void clear_flags(uint32_t mask) { regs().ISR = mask & AdcFlag::all; }
    /// ADC_IER, a read-modify-write: one context at a time.
    static void interrupts(uint32_t mask, bool on) {
        regs().IER = on ? (regs().IER | (mask & AdcFlag::all)) : (regs().IER & ~mask);
    }
    static uint32_t interrupts() { return regs().IER; }

    /// The ISR body for the converter's own vector: the armed flags it
    /// finds, cleared, handed back - two loads and one store. It does not
    /// read ADC_DR (that is the handler's, and clears EOC itself).
    [[gnu::always_inline]] static uint32_t isr() {
        ADC_TypeDef& r = regs();
        const uint32_t hit = r.ISR & r.IER;
        if (hit != 0u) {
            r.ISR = hit & ~ADC_ISR_EOC;
        }
        return hit;
    }

    // ---- the arithmetic of fact 7 ----------------------------------------------------------

    /// VDDA (= VREF+ on the bench boards) in millivolts from a VREFINT
    /// conversion (28.4.33): 3300 x VREFINT_CAL / data, with `data` scaled
    /// to 12 bits from what result() returns as configured. 0 where the
    /// factory word cannot be read or `data` is 0.
    static uint16_t vdda_mv(uint16_t vrefint_data) {
        const uint32_t cal = AdcFactory::vrefint_cal();
        const uint32_t d12 = scale_to_12(vrefint_data);
        if (cal == 0u || d12 == 0u) {
            return 0;
        }
        return static_cast<uint16_t>((static_cast<uint32_t>(AdcFactory::characterization_mv) * cal + d12 / 2u) / d12);
    }

    /**
     * The junction temperature in hundredths of a degree from a VSENSE
     * conversion and the VDDA it was taken at (28.4.31's formula, the datum
     * first brought to the 3.3 V the factory measured at): TS_CAL1 at 30 C,
     * TS_CAL2 at 130 C. INT32_MIN where the factory words cannot be read.
     */
    static int32_t temperature_centi_c(uint16_t ts_data, uint16_t vdda) {
        const int32_t c1 = AdcFactory::ts_cal1();
        const int32_t c2 = AdcFactory::ts_cal2();
        if (c1 == 0 || c2 <= c1 || vdda == 0u) {
            return INT32_MIN;
        }
        const int32_t at_cal = static_cast<int32_t>(
            (static_cast<uint32_t>(scale_to_12(ts_data)) * vdda + AdcFactory::characterization_mv / 2u) /
            AdcFactory::characterization_mv);
        const int32_t span = 100 * (AdcFactory::ts_cal2_celsius - AdcFactory::ts_cal1_celsius);
        return (at_cal - c1) * span / (c2 - c1) + 100 * AdcFactory::ts_cal1_celsius;
    }

    // ---- the stream -----------------------------------------------------------------------

    /**
     * Give this converter's regular data to a GPDMA receive engine's RING,
     * for good: the engine's claim of its channel for adc<n>'s request
     * (util/dma_owner.hpp), the circular binding over `ring` at `priority`
     * - `high` by default, a converter that overruns when starved
     * (DmaPriority's rule: a request the GPDMA does not serve before the
     * three-stage FIFO fills stops the requests, 28.4.26) - and DMAEN with
     * DMACFG circular set here. The
     * engine's start() then runs the ring and start() the conversions;
     * util/ring.hpp's HardwareRing<ring, Engine> reads it. False, nothing
     * changed, with the regular group running. An overrun (OVR) stops the
     * requests until the flag is cleared: restart_stream() is the recovery.
     */
    template <typename Engine, typename T, size_t N>
    static bool claim_stream(T (&ring)[N], DmaPriority priority = DmaPriority::high) {
        static_assert(Engine::present, "brio Adc: an empty engine slot cannot carry a stream");
        static_assert(sizeof(T) == 2u || sizeof(T) == 4u,
                      "brio Adc: ADC_DR's datum is 16 bits - a ring of half-words, or of words");
        // The slot is this converter's request's for the whole image
        // (docs/design/dma.md, "The ownership rule").
        static_assert(dma_engine_claim<Engine, DmaOwner<DmaPeriph::adc, n, DmaSignal::rx>>());
        if (converting()) {
            return false;
        }
        Engine::arm(data_address(), dma_request, ring, priority);
        ADC_TypeDef& r = regs();
        r.CFGR = (r.CFGR & ~(ADC_CFGR_DMAEN | ADC_CFGR_DMACFG)) | ADC_CFGR_DMAEN | ADC_CFGR_DMACFG;
        cfg_.dma = AdcDma::circular;
        return true;
    }

    /// After an overrun, which stopped the requests (28.4.26): the regular
    /// group stopped, OVR cleared, the engine's ring started again at its
    /// first element, the conversions restarted. The consumer's view is
    /// cleared by its owner (HardwareRing::clear()). False where a stop
    /// fails or the engine does not start.
    template <typename Engine>
    static bool restart_stream() {
        if (!stop_regular(0x100000u)) {
            return false;
        }
        regs().ISR = ADC_ISR_OVR | ADC_ISR_EOC | ADC_ISR_EOS;
        if (!Engine::start()) {
            return false;
        }
        start();
        return true;
    }

private:
    /// Reached only by a constant evaluation that must fail (input_code()).
    static uint8_t input_not_on_this_converter() { return 0xFFu; }

    using Held = adc_detail::HeldChannels<n>;

    /// The partner's registers, behind the same gate (RCC_AHB2ENR.ADCEN is
    /// the block's, so a converter whose own registers answer has a partner
    /// whose registers answer too).
    static ADC_TypeDef& partner_regs() { return *reinterpret_cast<ADC_TypeDef*>(adc_base(partner)); }

    /*
     * 28.4.7's caution, judged at the two writes that can break it (fact 6).
     *
     * shadowed(): the channels no sequence of this converter may name - each
     * channel whose pad is the negative input of a channel differential on
     * this converter, or on its partner where the map lists both converters
     * on the pad. One load of each DIFSEL, at any state of the partner: a
     * DIFSEL bit stays from the configure() or init() that wrote it until
     * the next one or a release(), which clears it. The pad map is walked
     * only for a DIFSEL that is not 0.
     *
     * difsel_clear(dif): whether a DIFSEL of `dif` leaves clear every
     * channel the sequence verbs left in this converter's two groups and in
     * its partner's - the kept masks, no register read. Not the sequence
     * registers: every value of them names a channel, and out of reset (or
     * after a release()) each group's rank 1 names channel 0, PA0, the
     * negative input of channel 1, so judging the registers would refuse
     * channel 1 differential beside, or on, a converter whose sequences no
     * program has set yet - init() enables before any verb can set them.
     *
     * The caution's one exception, "interleaved mode for ADC master and the
     * slave", needs no branch: AdcDual's two interleaved modes convert one
     * channel on both converters, and with it differential on both, each
     * converts the shared INN pad as that channel's negative input. Neither
     * check refuses a channel for its own differential twin on the partner,
     * only a channel whose positive input is the other's negative one.
     */
    static uint32_t shadowed() {
        if constexpr (!judged) {
            return 0u;
        } else if constexpr (adc_in_pair(n)) {
            return adc_shadowed_channels(n, n, regs().DIFSEL) |
                   adc_shadowed_channels(partner, n, partner_regs().DIFSEL);
        } else {
            return adc_shadowed_channels(n, n, regs().DIFSEL);
        }
    }
    static bool difsel_clear(uint32_t dif) {
        if constexpr (!judged) {
            (void)dif;
            return true;
        } else {
            uint32_t clash = adc_shadowed_channels(n, n, dif) & Held::both();
            if constexpr (adc_in_pair(n)) {
                clash |= adc_shadowed_channels(n, partner, dif) & adc_detail::HeldChannels<partner>::both();
            }
            return clash == 0u;
        }
    }

    /// Whether every DIFSEL bit names a channel that may be differential
    /// on this converter (adc_channel_differential()).
    static constexpr bool differential_ok(uint32_t dif) {
        for (uint8_t ch = 0; ch < 20u; ++ch) {
            if ((dif & (1u << ch)) != 0u && !adc_channel_differential(n, ch)) {
                return false;
            }
        }
        return (dif >> 20) == 0u;
    }

    /// ADC1_OR.OP0, the INP0/INN1 switch for ADC1 and ADC2 (28.6.23), or
    /// ADC3's own OP0 on ADC3.
    static void channel0_switch() {
        ADC_TypeDef& a = *reinterpret_cast<ADC_TypeDef*>(adc_base(n == 3u ? 3u : 1u));
        a.OR = a.OR | ADC_OR_OP0;
    }

    static bool stop_regular(uint32_t spins) {
        ADC_TypeDef& r = regs();
        if (!converting()) {
            return true;
        }
        r.CR = ADC_CR_ADVREGEN | ADC_CR_ADSTP;
        for (uint32_t i = 0; converting(); ++i) {
            if (i >= spins) {
                return false;
            }
        }
        return true;
    }

    static bool watchdog_23(bool third, uint32_t mask, uint8_t low, uint8_t high) {
        if ((mask >> channels) != 0u || converting() || converting_injected()) {
            return false;
        }
        if (cfg_.resolution == AdcRes::bits6 && ((low | high) & 3u) != 0u) {
            return false;   // table 289: at 6 bits LTx[1:0] and HTx[1:0] stay 00
        }
        ADC_TypeDef& r = regs();
        const uint32_t tr = (static_cast<uint32_t>(high) << 16) | low;
        if (third) {
            r.TR3 = tr;
            r.AWD3CR = mask;
        } else {
            r.TR2 = tr;
            r.AWD2CR = mask;
        }
        return true;
    }

    /// Table 288: below 12 bits the thresholds' low bits must be zero.
    static bool thresholds_aligned(uint16_t low, uint16_t high) {
        if (cfg_.oversample || cfg_.oversample_injected) {
            return true;
        }
        const uint16_t m = static_cast<uint16_t>((1u << (2u * static_cast<uint32_t>(cfg_.resolution))) - 1u);
        return ((low | high) & m) == 0u;
    }

    /// A datum as configured, brought to the 12-bit scale the factory words
    /// are in: a left-aligned one shifted down (16-bit aligned, the 6-bit
    /// form byte-aligned, figure 270), a right-aligned one scaled from its
    /// full scale (result_steps()).
    static uint32_t scale_to_12(uint16_t data) {
        if (cfg_.left_aligned) {
            return cfg_.resolution == AdcRes::bits6 ? static_cast<uint32_t>(data) << 4
                                                    : static_cast<uint32_t>(data) >> 4;
        }
        const uint32_t steps = adc_result_steps(cfg_);
        return steps == 4096u ? data : (static_cast<uint32_t>(data) * 4096u + steps / 2u) / steps;
    }

    static constexpr uint32_t cfgr_word(const AdcConfig& c) {
        uint32_t w = ADC_CFGR_JQDIS;
        if (c.dma != AdcDma::off) {
            w |= ADC_CFGR_DMAEN;
        }
        if (c.dma == AdcDma::circular) {
            w |= ADC_CFGR_DMACFG;
        }
        w |= static_cast<uint32_t>(c.resolution) << ADC_CFGR_RES_Pos;
        if (c.edge != AdcEdge::none) {
            w |= static_cast<uint32_t>(c.trigger) << ADC_CFGR_EXTSEL_Pos;
            w |= static_cast<uint32_t>(c.edge) << ADC_CFGR_EXTEN_Pos;
        }
        if (c.overrun_overwrite) w |= ADC_CFGR_OVRMOD;
        if (c.continuous) w |= ADC_CFGR_CONT;
        if (c.auto_delay) w |= ADC_CFGR_AUTDLY;
        if (c.left_aligned) w |= ADC_CFGR_ALIGN;
        if (c.discontinuous != 0u) {
            w |= ADC_CFGR_DISCEN | (static_cast<uint32_t>(c.discontinuous - 1u) << ADC_CFGR_DISCNUM_Pos);
        }
        if (c.injected_discontinuous) w |= ADC_CFGR_JDISCEN;
        if (c.injected_auto) w |= ADC_CFGR_JAUTO;
        return w;
    }

    static constexpr uint32_t cfgr2_word(const AdcConfig& c) {
        uint32_t w = 0;
        if (c.oversample) w |= ADC_CFGR2_ROVSE;
        if (c.oversample_injected) w |= ADC_CFGR2_JOVSE;
        if (c.oversample || c.oversample_injected) {
            w |= static_cast<uint32_t>(c.ratio) << ADC_CFGR2_OVSR_Pos;
            w |= static_cast<uint32_t>(c.shift) << ADC_CFGR2_OVSS_Pos;
            if (c.triggered_oversampling) w |= ADC_CFGR2_TROVS;
            if (c.resumed_oversampling) w |= ADC_CFGR2_ROVSM;
        }
        if (c.sampling == AdcSampling::bulb) w |= ADC_CFGR2_BULB;
        if (c.sampling == AdcSampling::trigger_controlled) w |= ADC_CFGR2_SMPTRIG;
        return w;
    }

    inline static AdcConfig cfg_{};
};

} // namespace brio
