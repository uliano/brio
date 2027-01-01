/*
 * adc_v3.hpp
 *
 * ST's analog-to-digital converter, version 3, written once for every chip
 * that carries it (the STM32G4 and the STM32H5): what a program uses to
 * measure a voltage - a pad, a pair of pads as one differential input, the
 * supply through the internal reference, the die's temperature, the backup
 * battery - one conversion at a time, a sequence of them, or a stream into
 * a ring by the DMA. It is also what util/analog_sampler.hpp's sampler runs
 * over on those families. A program includes its family's header
 * (stm32h5/adc.hpp, stm32g4/adc.hpp), which binds these types to the chip's
 * table and gives them the names below:
 *
 *   Adc<n>            the resource: converter n, 12 bits, a regular
 *                     group of sixteen ranks and an injected group of
 *                     four, three analog watchdogs, four offsets, an
 *                     oversampler (AdcV3).
 *   AdcCommon<n>      what the converters of one block share (28.7): the
 *                     clock, the internal sources' switches, the dual mode
 *                     and its data register (AdcCommonV3).
 *   AnalogIn<P, ch>   a pad handed to a channel; the channel defaults to
 *                     the data sheet's map where the family has read it
 *                     (AdcV3In).
 *   AnalogDiff<P,N,ch> two pads as one differential channel: P its
 *                     positive input (INPx), N its negative (INNx)
 *                     (AdcV3Diff).
 *
 * The smallest use - the supply measured through VREFINT, then a pad in
 * millivolts - is docs/st/adc_v3.md's first listing:
 * AdcCommon<1>::internal(AdcInput::vrefint, true), Adc<1>::init(clock,
 * cfg), the pad's claim(), then read() on each input, vdda_mv() and
 * adc_mv() (util/analog.hpp).
 *
 * The registers are described in st/regs/adc_v3.hpp and
 * st/regs/adc_common_v3.hpp; section numbers are RM0481 Rev 5's (the
 * STM32H5's manual), whose chapter 28 is RM0440's chapter 21 but for what
 * the descriptions say and for two behaviours the chip's table states: how
 * many regular data wait to be read, and on which side of the offset the
 * watchdogs compare.
 *
 * Which context may call what. init(), release(), configure(),
 * calibrate(), enable(), disable(), the common block's clock() and
 * dual(), and every sequence, sample-time, offset and watchdog verb are
 * SETUP verbs: main(), or one active object's handler (an active object
 * is a brio task the kernel serves one event at a time, so two of its
 * handlers never overlap). They are read-modify-writes of the
 * converter's registers with no guard of their own, the driver keeps the
 * configuration in static state, and several wait, bounded: the
 * regulator's start-up (a busy wait on SysTick, which must be counting -
 * Ticker::init() or SysTickCounter::start()), the calibration, the
 * enable and disable handshakes, the stop of a conversion. select()
 * stops a running group first, bounded. Nothing in this file masks
 * interrupts. What is one access and legal from an interrupt handler:
 * start() (after discard(), which is one load more or, where three results
 * wait, a loop of at least seven), start_injected(), result() (which also clears EOC),
 * injected_result(), flags(), clear_flags(), selected(), the thresholds
 * of watchdogs 2 and 3, and isr(), the body of the converter's vector,
 * which waits only where it ends a stream that overran;
 * watchdog 1's thresholds are a read-modify-write that keeps its filter,
 * legal from a handler while watchdog1() does not run in another context
 * (watchdog_thresholds()). A result is
 * a value returned; with a stream armed the ring is the program's,
 * lent to the channel until it stops.
 *
 * Seven facts of this hardware shape the file.
 *
 * 1. Power is a procedure. Out of reset the converter is in Deep-power-
 *    down (CR.DEEPPWD = 1): leaving it, raising ADVREGEN and waiting for
 *    the regulator (tADCVREG_STUP, the data sheet's) come before anything
 *    else (28.4.6); then a self-calibration that removes the offset
 *    "which may vary from chip to chip" (28.4.8), one for single-ended
 *    inputs and another for differential ones, each a 7-bit factor kept in
 *    CALFACT; then the enable handshake (ADEN, ADRDY). ADEN "cannot be set
 *    ... during four ADC clock cycles after the ADCAL bit is cleared"
 *    (28.4.9's caution): enable() sets ADEN again while it reads clear,
 *    until ADRDY.
 *
 * 2. Every write has a state it is legal in, and the silicon does not
 *    protect itself (28.4.10's note: "no hardware protection ... ADC
 *    behavior may become in an unknown state"). DIFSEL, ADCAL, ADVREGEN,
 *    DEEPPWD and the common clock, dual mode and delay only with the
 *    converter disabled; the regular configuration (CFGR, SMPRx, SQRx,
 *    OFRy) only with ADSTART clear, the injected one with JADSTART clear;
 *    CALFACT only with the converter ENABLED and idle. The verbs here check
 *    their state and refuse with false, writing nothing; interrupts() is
 *    the exception, and says so.
 *
 * 3. Two groups, one converter. The regular group (sixteen ranks, one
 *    data register, the DMA request) and the
 *    injected group (four ranks, four data registers, no DMA) share the
 *    analog part: an injected trigger stops the regular conversion in
 *    flight and the regular sequence resumes after (28.4.19). The
 *    injected group's queue of contexts (JQDIS = 0) is not offered: JQDIS
 *    stays at its reset value 1. How many regular results may wait unread
 *    is the chip's (data_stages: three on the STM32H5, RM0481 28.4.26; one
 *    on the STM32G4, RM0440 21.4.26), and start() throws away what an
 *    earlier sequence left there, a standing overrun with it: while OVR is
 *    up every later result is lost. Where three wait, a datum's flags wait
 *    with it: EOS comes up, and ADSTART falls, when the sequence's last
 *    datum reaches ADC_DR (sequence_done(), converting()), and each datum
 *    takes some twelve bus cycles to get there (ready()).
 *
 * 4. The clock is two roads (28.4.3). CKMODE = 01, 10, 11 divide HCLK by
 *    1, 2 or 4, synchronous, "no jitter in the delay from a timer trigger
 *    to the start of a conversion"; CKMODE = 00 takes the kernel clock
 *    the RCC selects through the common PRESC. The floor and the ceiling
 *    are the data sheet's and the chip's table knows them: init() judges
 *    the rate.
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
 *    holes. Channels 0..5 are fast, the rest slow; channel 0 may need a
 *    switch of its own (28.6.23, the STM32H5's), which select() and
 *    sequence() close whenever channel 0, or channel 1 differential, is
 *    named. A differential channel's negative input is another channel's
 *    pad, which must then never be converted (28.4.7's caution), on that
 *    converter or on another the map lists on the pad. Where the map was
 *    read, the caution is judged between the converters of one block, at
 *    the two writes that can break it, in both orders: sequence(), select()
 *    and injected_sequence() refuse a channel whose pad is the negative
 *    input of a channel a DIFSEL of the block names; configure() and init()
 *    refuse a DIFSEL whose differential channel has its negative input on
 *    the pad of a channel the sequence verbs left in a group of the block.
 *    What the verbs never wrote is not judged: out of reset, and after
 *    release(), each group's rank 1 names channel 0, and a group started
 *    before a verb set it converts channel 0.
 *
 * 7. The factory's values are measurements taken at one supply, the
 *    table's (AdcFactory): VREFINT_CAL, TS_CAL1 and TS_CAL2; vdda_mv() and
 *    temperature_centi_c() are their arithmetic. What they give is VREF+,
 *    which is VDDA where the board or the package ties the two.
 *
 * What the errata sheets of the STM32H5 (ES0565 Rev 9) say of the block is
 * applied to it wherever it is; the STM32G4's was not read:
 *  - 2.7.1 and 2.7.2: the queue of contexts (JQDIS = 0) - not offered.
 *  - 2.7.3: an unexpected regular conversion after two injected ones in
 *    a dual interleaved mode - stated on AdcCommon::dual().
 *  - 2.7.4: ADC_AWDy_OUT, the watchdog's signal to the timers, reset by a
 *    conversion of an unguarded channel - stated on the watchdog verbs.
 *  - 2.7.5: JADSTP at the very end of an injected sequence, with HCLK
 *    above ten times the ADC clock, lands the data in JDR1 - stop()
 *    waits for the sequence's end, no longer than one can last, before it
 *    sets JADSTP: the workaround, bounded.
 *  - 2.7.6: in the dual regular simultaneous mode with one DMA channel
 *    and OVRMOD = 0 the slave's data may shift - dual() refuses MDMA in a
 *    regular simultaneous mode unless both converters overwrite on
 *    overrun (OVRMOD = 1), the first workaround.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <concepts>
#include <type_traits>

#include "st/chip.hpp"
#include "st/regs/adc_common_v3.hpp"
#include "st/regs/adc_v3.hpp"
#include "util/analog.hpp"
#include "util/register.hpp"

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

/// ISR's flags (28.6.1), write-one-to-clear; IER's enables sit at the same
/// positions.
struct AdcFlag {
    static constexpr uint32_t ready = AdcV3Regs::Isr::adrdy;
    static constexpr uint32_t sampled = AdcV3Regs::Isr::eosmp;
    static constexpr uint32_t converted = AdcV3Regs::Isr::eoc;
    static constexpr uint32_t sequence_done = AdcV3Regs::Isr::eos;
    static constexpr uint32_t overrun = AdcV3Regs::Isr::ovr;
    static constexpr uint32_t injected_converted = AdcV3Regs::Isr::jeoc;
    static constexpr uint32_t injected_done = AdcV3Regs::Isr::jeos;
    static constexpr uint32_t watchdog1 = AdcV3Regs::Isr::awd1;
    static constexpr uint32_t watchdog2 = AdcV3Regs::Isr::awd2;
    static constexpr uint32_t watchdog3 = AdcV3Regs::Isr::awd3;
    static constexpr uint32_t queue_overflow = AdcV3Regs::Isr::jqovf;
    static constexpr uint32_t all = AdcV3Regs::Isr::reg.defined();
};
static_assert(AdcV3Regs::Ier::eocie.mask == AdcV3Regs::Isr::eoc && AdcV3Regs::Ier::awd3ie.mask == AdcV3Regs::Isr::awd3 &&
                  AdcV3Regs::Ier::ovrie.mask == AdcV3Regs::Isr::ovr,
              "28.6.2: an enable sits at its flag's position");

// =============================================================================
// What the driver asks of the chip
// =============================================================================

/// How an internal input is woken: by one of the common block's three
/// switches, by the option register of a converter, or by nothing.
enum class AdcWake : uint8_t { none, vrefint, temperature, battery, option };
struct AdcWakeBy {
    AdcWake how = AdcWake::none;
    uint8_t converter = 0;    ///< whose option register, for AdcWake::option
};

/**
 * The part of a chip's table this driver reads beside StChip
 * (st/chip.hpp): the converters, the blocks they share, the map from pads
 * and internal sources to channels, and the clock. A converter is a number
 * from 1; most members take it as an argument, and where it is a constant
 * they cost nothing.
 */
template <typename C>
concept AdcV3Chip =
    StChip<C> &&
    requires(uint8_t n, uint8_t ch, char port, uint8_t pin, uint32_t mask, bool on, typename C::Trigger t,
             typename C::InjectedTrigger j, typename C::KernelClock k, typename C::Input in) {
        /// The converter: is it there, its registers, its interrupt line, its
        /// DMA request, how many channels its registers number (20 or 19).
        { C::present(n) } -> std::same_as<bool>;
        { C::regs(n) } -> std::same_as<AdcV3Regs::Block<typename C::Word>&>;
        { C::irq(n) } -> std::same_as<typename C::Irq>;
        { C::dma_request(n) } -> std::convertible_to<uint8_t>;
        { C::channels } -> std::convertible_to<uint8_t>;
        /// The block it shares a clock and a common register block with: the
        /// first and the last converter of it, numbered without a hole; the
        /// gate and the reset pulse, which are the block's too.
        { C::block_first(n) } -> std::convertible_to<uint8_t>;
        { C::block_last(n) } -> std::convertible_to<uint8_t>;
        { C::common_regs(n) } -> std::same_as<AdcCommonV3Regs::Block<typename C::Word>&>;
        C::bus_clock(n, on);
        { C::bus_clock(n) } -> std::same_as<bool>;
        C::reset(n);
        /// How many regular data wait behind ADC_DR before one is lost
        /// (OVRMOD = 0), and whether the watchdogs compare a datum with its
        /// offset applied or before it: the two things the block does otherwise
        /// from one family to the next, with the same registers.
        { C::data_stages } -> std::convertible_to<uint8_t>;
        { C::watchdog_after_offset } -> std::convertible_to<bool>;
        /// The master of the dual pair the converter is in, its slave being the
        /// next number; 0 for a converter that is in none.
        { C::pair_master(n) } -> std::convertible_to<uint8_t>;
        /// The triggers by name, and the code that selects one on a converter:
        /// 0xFF where it does not reach it. The default is only what a
        /// configuration holds until a program names another.
        { C::trigger_code(n, t) } -> std::convertible_to<uint8_t>;
        { C::injected_trigger_code(n, j) } -> std::convertible_to<uint8_t>;
        { C::trigger_known(t) } -> std::same_as<bool>;
        { C::trigger_default } -> std::convertible_to<typename C::Trigger>;
        { C::injected_trigger_default } -> std::convertible_to<typename C::InjectedTrigger>;
        /// The kernel clock: the family's sources; whether one can be turned
        /// to now (it runs, and nothing else that hangs on the selector
        /// forbids it); the selector's write.
        { C::kernel_default } -> std::convertible_to<typename C::KernelClock>;
        { C::kernel_known(k) } -> std::same_as<bool>;
        { C::kernel_allowed(k) } -> std::same_as<bool>;
        C::kernel_select(n, k);
        /// The regulator's start-up time, at its longest.
        { C::regulator_us } -> std::convertible_to<uint32_t>;
        /// The pads. Whether the map was read for a converter; the channel a pad
        /// is there, and the channel whose NEGATIVE input it is (0xFF: none);
        /// the channel it is on the first converter that reaches it; whether
        /// any converter puts it on `ch`; whether `ch` is a pad's at all; the
        /// channels that may be differential, on any converter and on one; the
        /// channels converter n must leave alone while another of its block
        /// holds `mask` differential.
        { C::pad_map_read(n) } -> std::same_as<bool>;
        { C::pad_channel(n, port, pin) } -> std::convertible_to<uint8_t>;
        { C::pad_negative_of(n, port, pin) } -> std::convertible_to<uint8_t>;
        { C::pad_default_channel(port, pin) } -> std::convertible_to<uint8_t>;
        { C::pad_takes(port, pin, ch) } -> std::same_as<bool>;
        { C::pad_pairs(port, pin, ch) } -> std::same_as<bool>;
        { C::channel_external(ch) } -> std::same_as<bool>;
        { C::differential_channels } -> std::convertible_to<uint32_t>;
        { C::channel_differential(n, ch) } -> std::same_as<bool>;
        { C::shadowed(n, n, mask) } -> std::convertible_to<uint32_t>;
        /// The converter whose option register closes the switch of channel 0's
        /// pad for converter n; 0 where the channel needs none.
        { C::channel0_switch(n) } -> std::convertible_to<uint8_t>;
        /// The internal inputs: an input's channel on a converter (0xFF: not
        /// there), and what wakes it.
        { C::input_channel(n, in) } -> std::convertible_to<uint8_t>;
        { C::input_wake(in) } -> std::same_as<AdcWakeBy>;
        /// The factory's measurements (AdcFactory of the family).
        { C::Factory::vrefint_cal() } -> std::convertible_to<uint16_t>;
        { C::Factory::ts_cal1() } -> std::convertible_to<uint16_t>;
        { C::Factory::ts_cal2() } -> std::convertible_to<uint16_t>;
        { C::Factory::characterization_mv } -> std::convertible_to<uint16_t>;
        { C::Factory::ts_cal1_celsius } -> std::convertible_to<int16_t>;
        { C::Factory::ts_cal2_celsius } -> std::convertible_to<int16_t>;
    };
// Two more, checked where a clock and an engine are in hand:
//     C::template hclk_hz<Clock>, C::template kernel_hz<Clock>(source) and
//     C::template rate_valid<Clock>(hz): the AHB's rate, a kernel source's
//     (0: the clock task does not run it), and whether the data sheet lets a
//     converter run at `hz` under this clock task;
//     C::template arm_ring<Engine>(data, request, ring, level): a receive
//     engine bound for good to a data register and a ring.

// =============================================================================
// The configurations
// =============================================================================

/// The converters' clock, a fact of the common block.
template <typename C>
struct AdcV3ClockConfig {
    AdcClockMode mode = AdcClockMode::hclk_div4;
    typename C::KernelClock source = C::kernel_default;   ///< CKMODE = kernel only
    AdcPresc prescaler = AdcPresc::div4;                  ///< CKMODE = kernel only
};

/// The converters' clock under clock task `Clock`; 0 when the
/// configuration names no rate.
template <typename Clock, typename C>
constexpr uint32_t adc_clock_hz(const AdcV3ClockConfig<C>& c) {
    switch (c.mode) {
        case AdcClockMode::hclk_div1: return C::template hclk_hz<Clock>;
        case AdcClockMode::hclk_div2: return C::template hclk_hz<Clock> / 2u;
        case AdcClockMode::hclk_div4: return C::template hclk_hz<Clock> / 4u;
        default: {
            const uint16_t d = adc_presc_divisor(c.prescaler);
            return d == 0u ? 0u : C::template kernel_hz<Clock>(c.source) / d;
        }
    }
}

/// Whether a clock configuration is legal under `Clock`: a rate the data
/// sheet gives the converter there, and HCLK at least a quarter of it
/// (28.4.3's ratio for injected conversions at 12 and 10 bits, kept always:
/// a program does not know at init() whether an injected group comes
/// later).
template <typename Clock, typename C>
constexpr bool adc_clock_valid(const AdcV3ClockConfig<C>& c) {
    const uint32_t hz = adc_clock_hz<Clock>(c);
    return C::template rate_valid<Clock>(hz) && C::template hclk_hz<Clock> >= hz / 4u &&
           static_cast<uint8_t>(c.mode) <= 3u && (c.mode != AdcClockMode::kernel || C::kernel_known(c.source));
}

/// The converter's configuration, one instance's (the clock is the common
/// block's, AdcV3ClockConfig). Every field is a register field of
/// 28.6.4/28.6.5/28.6.6; adc_config_valid() is the arithmetic the chapter
/// asks of a combination.
template <typename C>
struct AdcV3Config {
    AdcRes resolution = AdcRes::bits12;
    bool left_aligned = false;                    ///< ALIGN; refused while oversampling
    bool continuous = false;                      ///< CONT
    uint8_t discontinuous = 0;                    ///< DISCEN, DISCNUM: 0 off, 1..8 ranks a trigger
    bool auto_delay = false;                      ///< AUTDLY
    bool overrun_overwrite = false;               ///< OVRMOD
    typename C::Trigger trigger = C::trigger_default;   ///< EXTSEL, read only when `edge` is not none
    AdcEdge edge = AdcEdge::none;                 ///< EXTEN
    AdcDma dma = AdcDma::off;                     ///< DMAEN, DMACFG
    AdcSampleTime sample = AdcSampleTime::c24_5;  ///< every channel's SMP; sample_time() per channel after
    bool sample_plus = false;                     ///< SMPPLUS: 2.5 cycles become 3.5
    AdcSampling sampling = AdcSampling::normal;   ///< BULB, SMPTRIG
    bool oversample = false;                      ///< ROVSE, the regular group
    bool oversample_injected = false;             ///< JOVSE
    AdcOversampling ratio = AdcOversampling::x2;  ///< OVSR
    uint8_t shift = 0;                            ///< OVSS, 0..8
    bool triggered_oversampling = false;          ///< TROVS: a conversion a trigger; on a hardware edge alone
    bool resumed_oversampling = false;            ///< ROVSM
    bool injected_auto = false;                   ///< JAUTO
    bool injected_discontinuous = false;          ///< JDISCEN
    uint32_t differential = 0;                    ///< DIFSEL: one bit a channel, written while disabled
};

/// The largest value the configuration delivers, before any offset: the
/// full scale less one, times the ratio, shifted.
template <typename C>
constexpr uint32_t adc_result_max(const AdcV3Config<C>& c) {
    const uint32_t one = adc_sample_steps(c.resolution) - 1u;
    if (!(c.oversample || c.oversample_injected)) {
        return one;
    }
    return (one * adc_oversampling_ratio(c.ratio)) >> c.shift;
}

/// util/analog.hpp's `steps` for what result() returns as configured: one
/// conversion's full scale, times the oversampler's ratio and shifted.
template <typename C>
constexpr uint32_t adc_result_steps(const AdcV3Config<C>& c) {
    if (!(c.oversample || c.oversample_injected)) {
        return adc_sample_steps(c.resolution);
    }
    return (adc_sample_steps(c.resolution) * adc_oversampling_ratio(c.ratio)) >> c.shift;
}

/// The combination rules of 28.4.12, 28.4.14, 28.4.19, 28.4.20, 28.4.26 and
/// table 291, as arithmetic.
template <typename C>
constexpr bool adc_config_valid(const AdcV3Config<C>& c) {
    if (static_cast<uint8_t>(c.resolution) > 3u || c.discontinuous > 8u || c.shift > 8u ||
        static_cast<uint8_t>(c.sample) > 7u || static_cast<uint8_t>(c.sampling) > 2u ||
        static_cast<uint8_t>(c.ratio) > 7u || static_cast<uint8_t>(c.edge) > 3u) {
        return false;
    }
    if (c.dma != AdcDma::off && c.dma != AdcDma::one_shot && c.dma != AdcDma::circular) {
        return false;
    }
    if (c.edge != AdcEdge::none && !C::trigger_known(c.trigger)) {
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
    if (c.triggered_oversampling && c.edge == AdcEdge::none) {
        // ADSTART falls with EOS, which comes with the sum's last conversion:
        // it stays up after the first, no second write of it is a trigger, and
        // the sum never ends (measured on an STM32H562RG).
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
    if ((c.differential & ~C::differential_channels) != 0u) {
        return false;   // DIFSEL[0] is read-only; the internal channels are single-ended
    }
    return true;
}

/// The conversion time of channel `ch` sampled for `s`, in half ADC
/// cycles: sampling plus tSAR (28.4.12's TCONV).
constexpr uint32_t adc_conversion_half_cycles(AdcSampleTime s, bool plus, AdcRes r) {
    return static_cast<uint32_t>(adc_sample_half_cycles(s, plus)) + adc_sar_half_cycles(r);
}

/// ADC_CCR.DUAL (28.7.2): the dual modes of a pair, whose first
/// converter is the master.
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
// Inputs
// =============================================================================

/**
 * AdcV3In<C, P, ch>, a program's AnalogIn<P, ch>: pad P handed to channel
 * ch (its INPx). Where the chip's table has the map, `ch` defaults to it
 * and a number no converter gives the pad is refused; a pad that is one
 * channel here and another there (the STM32G4's PB0) takes, on each
 * converter, the channel it has there. Elsewhere the caller states it. A pad
 * bonded nowhere in the build's package does not compile. claim() puts the
 * pad in analog mode - its digital input off, so a select is the sequence
 * store alone.
 */
template <typename C, class P, uint8_t ch = C::pad_default_channel(P::port_letter, P::pin_number)>
struct AdcV3In {
    static_assert(C::channel_external(ch),
                  "brio AnalogIn: no pad on this channel - on a part whose map was not read, state the channel");
    static_assert(!C::pad_map_read(1) || C::pad_takes(P::port_letter, P::pin_number, ch),
                  "brio AnalogIn: the data sheet's map gives this pad another channel, or none");
    using pin = P;
    static constexpr uint8_t channel = ch;
    static void claim() { P::analog(); }
    static void release() { P::analog(); }
};

/**
 * AdcV3Diff<C, Pos, Neg, ch>, a program's AnalogDiff<Pos, Neg, ch>: two
 * pads as differential channel ch, Pos its INPx and Neg its INNx (28.4.7).
 * The pair is the data sheet's, checked where the map was read; the channel
 * must be set in the configuration's `differential` (DIFSEL, written while
 * the converter is disabled), and then the channel whose INP is Neg must
 * never be converted, on this converter or on another that reaches the pad
 * (28.4.7's caution, judged by the sequence verbs and the DIFSEL writes
 * within a block, fact 6). Both inputs should sit near VREF+/2: the data
 * sheet states the common mode.
 */
template <typename C, class Pos, class Neg, uint8_t ch = C::pad_default_channel(Pos::port_letter, Pos::pin_number)>
struct AdcV3Diff {
    static_assert(ch < 32u && ((C::differential_channels >> (ch & 31u)) & 1u) != 0u,
                  "brio AnalogDiff: channel 0 cannot be differential (DIFSEL[0] is read-only, 28.6.21), nor "
                  "can an internal channel");
    static_assert(!C::pad_map_read(1) || (C::pad_takes(Pos::port_letter, Pos::pin_number, ch) &&
                                         C::pad_pairs(Neg::port_letter, Neg::pin_number, ch)),
                  "brio AnalogDiff: the data sheet's map does not pair these pads (Pos must be INPx and Neg "
                  "INNx of one channel)");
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

namespace adc_v3_detail {
/// What the driver remembers of a block, kept per BLOCK (its first
/// converter's number), so that the types of its converters share it.
template <typename C, uint8_t block>
struct CommonState {
    static inline uint32_t hz = 0;
    static inline uint32_t hclk_cycles = 0;   ///< of one ADC cycle, rounded up
    static inline bool slow = false;
    static inline AdcV3ClockConfig<C> config{};
};
/// The channels each converter's sequence verbs last wrote, one bit a
/// channel: the regular group's and the injected group's, cleared by
/// release() and reset(). A DIFSEL write is judged against them (28.4.7's
/// caution), its own converter's and its neighbours', so they live outside
/// the converter's type, where every converter of the block reaches them.
template <typename C, uint8_t block>
struct HeldChannels {
    static constexpr uint8_t count = static_cast<uint8_t>(C::block_last(block) - block + 1u);
    static inline uint32_t regular[count] = {};
    static inline uint32_t injected[count] = {};
};
} // namespace adc_v3_detail

/**
 * AdcCommonV3<C, n>, a program's AdcCommon<n>: the common registers
 * converter n shares with the others of its block (28.7). The clock, the
 * dual mode and the delay are written only with every converter of the
 * block disabled, and clock() refuses otherwise.
 */
template <AdcV3Chip C, uint8_t n>
class AdcCommonV3 {
    static_assert(C::present(n), "brio AdcCommon: this part has no such converter, or its manual was not read");

    using Ccr = AdcCommonV3Regs::Ccr;
    using Cr = AdcV3Regs::Cr;
    using Cfgr = AdcV3Regs::Cfgr;
    using Or = AdcV3Regs::Or;

public:
    AdcCommonV3() = delete;

    using Regs = AdcCommonV3Regs::Block<typename C::Word>;
    using ClockConfig = AdcV3ClockConfig<C>;
    using Input = typename C::Input;
    static Regs& regs() { return C::common_regs(n); }

    /// The converters this block serves, as numbers.
    static constexpr uint8_t first = C::block_first(n);
    static constexpr uint8_t last = C::block_last(n);

    /// Whether every converter of the block is disabled (ADEN clear) - the
    /// state clock(), dual() and the delay are written in.
    static bool all_disabled() {
        for (uint8_t i = first; i <= last; ++i) {
            if ((C::regs(i).CR & Cr::aden) != 0u) {
                return false;
            }
        }
        return true;
    }

    /// The clock: the kernel road's selector in the RCC, then CKMODE and
    /// PRESC. False, nothing written, while a converter of the block is
    /// enabled, for a configuration adc_clock_valid() refuses, or for a
    /// kernel source that does not run or that something else on the same
    /// selector forbids (the family's page says what). Remembers the
    /// configuration and its rate (adc_hz()).
    template <typename Clock>
    static bool clock(Clock, const ClockConfig& c) {
        static_assert(Clock::is_static,
                      "brio Adc: a DynamicClock is refused - the converter's clock is HCLK or SYSCLK divided "
                      "(adc_hz()), and its sampling times and conversion rate are figures of one rate; "
                      "the ADCs take a static clock");
        gate();
        if (!adc_clock_valid<Clock>(c) || !all_disabled()) {
            return false;
        }
        if (c.mode == AdcClockMode::kernel) {
            if (!C::kernel_allowed(c.source)) {
                return false;
            }
            C::kernel_select(n, c.source);
        }
        Regs& r = regs();
        r.CCR = (r.CCR & ~(Ccr::ckmode | Ccr::presc)) | Ccr::ckmode.of(static_cast<uint32_t>(c.mode)) |
                (c.mode == AdcClockMode::kernel ? Ccr::presc.of(static_cast<uint32_t>(c.prescaler)) : 0u);
        State::hz = adc_clock_hz<Clock>(c);
        State::hclk_cycles = (C::template hclk_hz<Clock> + State::hz - 1u) / State::hz;
        State::slow = C::template hclk_hz<Clock> > 10u * State::hz;
        State::config = c;
        return true;
    }

    /// The converters' clock as clock() last set it, 0 before.
    static uint32_t adc_hz() { return State::hz; }
    /// Whether `c` is the configuration clock() last set: the same road
    /// and, on the kernel road, the same source and divider.
    static bool runs(const ClockConfig& c) {
        return State::hz != 0u && c.mode == State::config.mode &&
               (c.mode != AdcClockMode::kernel ||
                (c.source == State::config.source && c.prescaler == State::config.prescaler));
    }
    /// Whether HCLK runs above ten times that clock (stop()'s wait).
    static bool hclk_over_ten() { return State::slow; }
    /// HCLK cycles in one of that clock's, rounded up; 0 before clock().
    static uint32_t hclk_cycles() { return State::hclk_cycles; }

    /// Wake an internal source (28.4.31 to 28.4.34), or let it sleep: the
    /// reference, the sensor and the battery's divider through CCR, what the
    /// chip hangs on a converter's option register through that. A source
    /// wakes with a start-up of its own, in the data sheet, which the caller
    /// leaves before its first conversion; the battery's divider loads the
    /// battery while it is on, so it is set for a conversion and cleared
    /// after. False for a source no converter of this block sees.
    static bool internal(Input s, bool on) {
        if (!seen(s)) {
            return false;
        }
        gate();
        const AdcWakeBy wake = C::input_wake(s);
        if (wake.how == AdcWake::option) {
            Converter& o = C::regs(wake.converter);
            o.OR = on ? (o.OR | Or::op0) : (o.OR & ~static_cast<uint32_t>(Or::op0));
        } else if (const uint32_t bit = ccr_switch(wake.how); bit != 0u) {
            Regs& r = regs();
            r.CCR = on ? (r.CCR | bit) : (r.CCR & ~bit);
        }
        return true;
    }
    /// Whether it is awake: true for a source that needs no waking.
    static bool internal(Input s) {
        const AdcWakeBy wake = C::input_wake(s);
        if (wake.how == AdcWake::option) {
            return (C::regs(wake.converter).OR & Or::op0) != 0u;
        }
        const uint32_t bit = ccr_switch(wake.how);
        return bit == 0u || (regs().CCR & bit) != 0u;
    }

    /**
     * The dual mode of converter n's pair (28.4.30), whose first converter
     * is the master: DUAL and DELAY with every converter of the block
     * disabled, MDMA and DMACFG with their regular groups idle. In a dual
     * mode the slave's CONT, AUTDLY, DISCEN, DISCNUM, JDISCEN, JQM and JAUTO
     * follow the master's, and only the master's triggers and ADSTART and
     * ADSTP count. False, nothing written, for a converter in no pair, for a
     * reserved mode or a delay past 15, while a converter is enabled, and
     * for one DMA request in a regular simultaneous mode unless both
     * converters overwrite on overrun: with OVRMOD = 0 the slave's data may
     * shift there (ES0565 2.7.6, an STM32H5's; the STM32G4's errata sheet
     * was not read, and the block is the same). In the interleaved modes two
     * injected conversions back to back may start a regular one nobody
     * triggered (ES0565 2.7.3): keep the injected triggers further apart
     * than an injected conversion. There the master's result waits for the
     * slave's: both EOC come up together, at the end of the slave's
     * conversion (measured on an STM32H562RG).
     */
    static bool dual(AdcDual mode, AdcDualDma dma = AdcDualDma::off, bool circular = false, uint8_t delay = 0) {
        constexpr uint8_t master = C::pair_master(n);
        if constexpr (master == 0u) {
            (void)mode;
            (void)dma;
            (void)circular;
            (void)delay;
            return false;
        } else {
            if (!adc_dual_valid(mode) || delay > 15u || !all_disabled() ||
                (dma != AdcDualDma::off && dma != AdcDualDma::half_words && dma != AdcDualDma::bytes)) {
                return false;
            }
            const bool regular_simultaneous = mode == AdcDual::regular_simultaneous ||
                                              mode == AdcDual::regular_injected_simultaneous ||
                                              mode == AdcDual::regular_simultaneous_alternate;
            if (dma != AdcDualDma::off && regular_simultaneous &&
                (C::regs(master).CFGR & C::regs(master + 1u).CFGR & Cfgr::ovrmod) == 0u) {
                return false;
            }
            Regs& r = regs();
            r.CCR = (r.CCR & ~(Ccr::dual | Ccr::delay | Ccr::mdma | Ccr::dmacfg)) |
                    Ccr::dual.of(static_cast<uint32_t>(mode)) | Ccr::delay.of(delay) |
                    Ccr::mdma.of(static_cast<uint32_t>(dma)) | (circular ? Ccr::dmacfg : 0u);
            return true;
        }
    }
    static AdcDual dual_mode() { return static_cast<AdcDual>(Ccr::dual.in(regs().CCR)); }

    /// ADC_CSR: the image of both converters' flags (master low, slave from
    /// bit 16); read-only, a flag is cleared in its own ADC_ISR.
    static uint32_t status() { return regs().CSR; }
    /// ADC_CDR: the master's regular datum low, the slave's high (or, with
    /// MDMA = bytes, both bytes in the low half).
    static uint32_t data() { return regs().CDR; }
    static auto* data_address() { return &regs().CDR; }

private:
    using Converter = AdcV3Regs::Block<typename C::Word>;
    using State = adc_v3_detail::CommonState<C, first>;

    static constexpr bool seen(Input s) {
        for (uint8_t i = first; i <= last; ++i) {
            if (C::input_channel(i, s) != 0xFFu) {
                return true;
            }
        }
        return false;
    }
    static constexpr uint32_t ccr_switch(AdcWake how) {
        switch (how) {
            case AdcWake::vrefint: return Ccr::vrefen;
            case AdcWake::temperature: return Ccr::tsen;
            case AdcWake::battery: return Ccr::vbaten;
            default: return 0u;
        }
    }

    /// The block's gate, opened if closed: with it closed every register
    /// reads 0 and ignores a write.
    static void gate() {
        if (!C::bus_clock(n)) {
            C::bus_clock(n, true);
        }
    }
};

// =============================================================================
// The converter
// =============================================================================

/// A program's Adc<n>: converter n.
template <AdcV3Chip C, uint8_t n>
class AdcV3 {
    static_assert(C::present(n), "brio Adc: this part has no such converter, or its manual was not read");

    using Isr = AdcV3Regs::Isr;
    using Cr = AdcV3Regs::Cr;
    using Cfgr = AdcV3Regs::Cfgr;
    using Cfgr2 = AdcV3Regs::Cfgr2;
    using Smpr1 = AdcV3Regs::Smpr1;
    using Tr1 = AdcV3Regs::Tr1;
    using Tr2 = AdcV3Regs::Tr2;
    using Sqr1 = AdcV3Regs::Sqr1;
    using Jsqr = AdcV3Regs::Jsqr;
    using Ofr = AdcV3Regs::Ofr;
    using Calfact = AdcV3Regs::Calfact;
    using Or = AdcV3Regs::Or;
    using Word = typename C::Word;

public:
    AdcV3() = delete;

    using Common = AdcCommonV3<C, n>;
    using Regs = AdcV3Regs::Block<Word>;
    using Config = AdcV3Config<C>;
    using ClockConfig = AdcV3ClockConfig<C>;
    using Input = typename C::Input;
    using InjectedTrigger = typename C::InjectedTrigger;
    using Factory = typename C::Factory;

    /// The channels the registers number, internal ones among them.
    static constexpr uint8_t channels = C::channels;
    static constexpr typename C::Irq irq() { return C::irq(n); }
    [[gnu::always_inline]] static Regs& regs() { return C::regs(n); }

    /// Whether 28.4.7's caution is judged here (fact 6): where the pad map
    /// was read; the check compiles out elsewhere.
    static constexpr bool judged = C::pad_map_read(n);

    /// The converter's DMA request and the regular data register, for a
    /// stream.
    static constexpr uint8_t dma_request = C::dma_request(n);
    static auto* data_address() { return &regs().DR; }

    // ---- the gate ---------------------------------------------------------------

    /// The clock gate, one for every converter of the block: opened by
    /// init(), never closed by one converter.
    static void bus_clock(bool on) { C::bus_clock(n, on); }
    static bool bus_clock() { return C::bus_clock(n); }
    /// The RCC's reset pulse: every converter behind the gate, and their
    /// common block, back to reset (Deep-power-down) - a setup verb for a
    /// program that owns them all.
    static void reset() {
        C::reset(n);
        if constexpr (judged) {   // the sequences back to their reset value, held by no verb
            for (uint8_t i = 0; i < Held::count; ++i) {
                Held::regular[i] = 0u;
                Held::injected[i] = 0u;
            }
        }
    }

    // ---- power and calibration (fact 1) ---------------------------------------------

    static bool enabled() { return (regs().CR & Cr::aden) != 0u; }
    static bool regulator() { return (regs().CR & Cr::advregen) != 0u; }
    static bool deep_power_down() { return (regs().CR & Cr::deeppwd) != 0u; }

    /// Leave Deep-power-down, raise the regulator and wait tADCVREG_STUP
    /// (the data sheet's longest) - a busy wait on SysTick, which must be
    /// counting. False on an enabled converter or a delay that cannot run.
    template <typename Clock>
    static bool regulator_on(Clock) {
        if (enabled()) {
            return false;
        }
        if (regulator()) {
            return true;
        }
        regs().CR = 0u;                  // DEEPPWD cleared, every command clear
        regs().CR = Cr::advregen;
        return (C::template delay_bound<Clock>)(C::regulator_us, true);
    }

    /// Back to Deep-power-down (28.4.6), the calibration lost: writing
    /// DEEPPWD clears ADVREGEN itself. False on an enabled converter.
    static bool power_down() {
        if (enabled()) {
            return false;
        }
        regs().CR = Cr::deeppwd;
        return true;
    }

    /// The self-calibration (28.4.8's procedure): single-ended, or
    /// differential with `differential` true; the factor lands in
    /// ADC_CALFACT. Waits for ADCAL to clear, at most `spins` reads - sized
    /// for the longest figure a data sheet gives, 1335 ADC cycles (DS14258
    /// table 95), 890 us at that part's 1.5 MHz floor. False on an enabled
    /// converter, one with its regulator off, or a calibration that never
    /// ends.
    static bool calibrate(bool differential = false, uint32_t spins = 0x200000u) {
        Regs& r = regs();
        if (enabled() || !regulator()) {
            return false;
        }
        const uint32_t base = Cr::advregen | (differential ? Cr::adcaldif : 0u);
        r.CR = base;
        r.CR = base | Cr::adcal;
        for (uint32_t i = 0; i < spins; ++i) {
            if ((r.CR & Cr::adcal) == 0u) {
                r.CR = Cr::advregen;   // ADCALDIF back to 0: the command words keep it there
                return true;
            }
        }
        return false;
    }

    /// ADC_CALFACT whole: CALFACT_S in bits 6:0, CALFACT_D in 22:16.
    static uint32_t calibration() { return regs().CALFACT; }
    static uint8_t calibration_single() { return static_cast<uint8_t>(regs().CALFACT & Calfact::calfact_s); }
    static uint8_t calibration_differential() {
        return static_cast<uint8_t>(Calfact::calfact_d.in(regs().CALFACT));
    }

    /// Write saved factors back (28.4.8's second procedure, after a
    /// Standby or a Deep-power-down lost them): legal only with the
    /// converter ENABLED and idle, injected into the analog part at the next
    /// conversion. False otherwise, or for a factor past 7 bits.
    static bool set_calibration(uint8_t single, uint8_t differential) {
        if (!enabled() || converting() || converting_injected() || single > 0x7Fu || differential > 0x7Fu) {
            return false;
        }
        regs().CALFACT = static_cast<uint32_t>(single) | (Calfact::calfact_d.of(static_cast<uint32_t>(differential)));
        return true;
    }

    /// The enable handshake (28.4.9): ADRDY cleared, ADEN set - and set
    /// again while it reads clear, for the four ADC cycles after a
    /// calibration in which ADEN "cannot be set" - until ADRDY, at most
    /// `spins` reads. False with the regulator off or ADRDY never rising;
    /// true at once on a converter found enabled, whose ADRDY the program or
    /// isr() may have cleared since. Call it with the ready interrupt off:
    /// the handler would take the flag this waits for.
    static bool enable(uint32_t spins = 0x100000u) {
        Regs& r = regs();
        if (!regulator()) {
            return false;
        }
        if (enabled()) {
            return true;
        }
        r.ISR = Isr::adrdy;
        for (uint32_t i = 0; i < spins; ++i) {
            if ((r.CR & Cr::aden) == 0u) {
                r.CR = Cr::advregen | Cr::aden;
            }
            if ((r.ISR & Isr::adrdy) != 0u) {
                return true;
            }
        }
        return false;
    }

    /// Stop both groups (stop()), then ADDIS and wait for ADEN to fall
    /// (28.4.9's procedure), each wait at most `spins` reads. True on a
    /// converter already disabled.
    static bool disable(uint32_t spins = 0x100000u) {
        Regs& r = regs();
        if (!enabled()) {
            return true;
        }
        if (!stop(spins)) {
            return false;
        }
        r.CR = Cr::advregen | Cr::addis;
        for (uint32_t i = 0; i < spins; ++i) {
            if ((r.CR & Cr::aden) == 0u) {
                return true;
            }
        }
        return false;
    }

    // ---- configuration (fact 2) -----------------------------------------------------

    static constexpr bool config_valid(const Config& c) {
        return adc_config_valid(c) && (c.edge == AdcEdge::none || C::trigger_code(n, c.trigger) != 0xFFu);
    }

    /// CFGR, CFGR2 and both SMPRs from `c`, every channel at `c.sample`
    /// (sample_time() changes one after). Legal with both groups idle:
    /// false, nothing written, otherwise, or for a configuration
    /// config_valid() refuses (adc_config_valid()'s rules, and a trigger
    /// this converter reaches), or one whose DIFSEL differs from what
    /// the converter holds while it is enabled (DIFSEL is written disabled:
    /// disable(), configure(), enable()), or - disabled - a differential
    /// channel whose negative input is the pad of a channel a sequence verb
    /// left in a sequence of this converter or of its neighbours (fact 6). The
    /// watchdog-1 fields of CFGR are kept; JQDIS stays set (fact 3). The two
    /// kinds of input are calibrated apart (28.4.8), and init() does the
    /// differential one only when its configuration names a differential
    /// channel: a converter that gets its first one here needs
    /// calibrate(true) between disable() and enable().
    static bool configure(const Config& c) {
        Regs& r = regs();
        if (!config_valid(c) || converting() || converting_injected() || !differential_ok(c.differential)) {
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
        constexpr uint32_t awd = Cfgr::awd1ch | Cfgr::awd1en | Cfgr::jawd1en | Cfgr::awd1sgl;
        r.CFGR = (r.CFGR & awd) | cfgr_word(c);
        r.CFGR2 = cfgr2_word(c);
        const uint32_t all = 0x0924'9249u * (static_cast<uint32_t>(c.sample) & 7u);   // ten times three bits
        r.SMPR1 = all | (c.sample_plus ? Smpr1::smpplus : 0u);
        r.SMPR2 = all & ((1u << (3u * (channels - 10u))) - 1u);
        if ((c.differential & (1u << 1)) != 0u) {
            channel0_switch();
        }
        cfg_ = c;
        return true;
    }
    static const Config& config() { return cfg_; }

    /**
     * The whole bring-up, once, from setup: the gate, the common clock
     * (when no converter of the block is enabled yet; otherwise `ck` must be
     * the configuration the block already runs, AdcCommon::runs()), the
     * regulator, DIFSEL, the calibrations (single-ended, and differential
     * where `c.differential` names a channel), the enable handshake, then
     * configure(). False at the first step that fails, the converter left
     * disabled; nothing is said about which. It spends real microseconds -
     * the regulator's, a calibration of a hundred ADC cycles and more (two
     * with a differential channel), the enable - each wait bounded.
     */
    template <typename Clock>
    static bool init(Clock clock, const Config& c, const ClockConfig& ck = {}) {
        static_assert(Clock::is_static,
                      "brio Adc: a DynamicClock is refused - the converter's clock is HCLK or SYSCLK divided "
                      "(adc_hz()), and its sampling times and conversion rate are figures of one rate; "
                      "the ADCs take a static clock");
        if (!config_valid(c) || !adc_clock_valid<Clock>(ck)) {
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
    /// holds no pad from its neighbours (fact 6). The gate stays open (they
    /// may run). Every one of those registers is written with the groups
    /// idle or the converter disabled (fact 2): if a group does not stop,
    /// within disable()'s bound, nothing is written and the answer is
    /// false. The slave of a pair is released after its master is stopped:
    /// its own ADSTP does nothing while the master runs (28.4.30), and the
    /// answer would be false.
    static bool release() {
        if (!disable()) {
            return false;
        }
        Regs& r = regs();
        r.IER = 0u;
        overrun_armed_ = false;
        r.CFGR = Cfgr::jqdis;
        r.DIFSEL = 0u;
        r.SQR1 = 0u;
        r.SQR2 = 0u;
        r.SQR3 = 0u;
        r.SQR4 = 0u;
        r.JSQR = 0u;
        if constexpr (judged) {
            Held::regular[slot] = 0u;
            Held::injected[slot] = 0u;
        }
        return power_down();
    }

    /// The converters' clock this converter runs on (AdcCommon::adc_hz()).
    static uint32_t adc_hz() { return Common::adc_hz(); }

    /// One channel's sampling time, both groups idle. False otherwise or
    /// for a channel the converter does not number.
    static bool sample_time(uint8_t ch, AdcSampleTime s) {
        if (ch >= channels || converting() || converting_injected()) {
            return false;
        }
        Word& smpr = ch < 10u ? regs().SMPR1 : regs().SMPR2;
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
        return adc_conversion_half_cycles(sample_time(ch), (regs().SMPR1 & Smpr1::smpplus) != 0u,
                                          cfg_.resolution);
    }

    // ---- inputs and the regular sequence ----------------------------------------------

    /// A pad's channel on this converter: the map's where it was read, else
    /// the one the program stated.
    template <class P, uint8_t ch>
    static constexpr uint8_t input_code(AdcV3In<C, P, ch>) {
        constexpr uint8_t here = C::pad_channel(n, P::port_letter, P::pin_number);
        static_assert(!judged || here != 0xFFu,
                      "brio Adc: this converter does not reach that pad (the data sheet's pinout)");
        return judged ? here : ch;
    }
    template <class Pos, class Neg, uint8_t ch>
    static constexpr uint8_t input_code(AdcV3Diff<C, Pos, Neg, ch>) {
        constexpr uint8_t here = C::pad_channel(n, Pos::port_letter, Pos::pin_number);
        static_assert(!judged ||
                          (here != 0xFFu && C::pad_negative_of(n, Neg::port_letter, Neg::pin_number) == here),
                      "brio Adc: this converter does not reach that pair of pads");
        return judged ? here : ch;
    }
    /// An internal source's channel on this converter. An input this
    /// converter does not see fails a constant evaluation - the sampler's
    /// list and every constexpr use refuse it at compile time; at run time
    /// it answers 0xFF and select() refuses it.
    static constexpr uint8_t input_code(Input in) {
        const uint8_t c = C::input_channel(n, in);
        if (c == 0xFFu) {
            input_not_on_this_converter();
        }
        return c;
    }

    template <class P, uint8_t ch>
    static void claim(AdcV3In<C, P, ch> in) { decltype(in)::claim(); }
    template <class Pos, class Neg, uint8_t ch>
    static void claim(AdcV3Diff<C, Pos, Neg, ch> in) { decltype(in)::claim(); }
    static void claim(Input) {}

    /// Select one input as the whole regular sequence (L = 0, SQ1), for a
    /// single conversion or the sampler's walk. A running regular group is
    /// stopped first (ADSTP, waited, bounded) and restarted after, so under
    /// a hardware pace one trigger may go unanswered and no result is
    /// labelled with the wrong input. void, as util/analog_sampler.hpp
    /// wants; select_sync() answers.
    template <class P, uint8_t ch>
    static void select(AdcV3In<C, P, ch> in) { (void)select_channel(input_code(in)); }
    template <class Pos, class Neg, uint8_t ch>
    static void select(AdcV3Diff<C, Pos, Neg, ch> in) { (void)select_channel(input_code(in)); }
    static void select(Input in) { (void)select_channel(C::input_channel(n, in)); }
    template <typename In>
    static bool select_sync(In in) {
        if constexpr (std::is_same_v<In, Input>) {
            return select_channel(C::input_channel(n, in));
        } else {
            return select_channel(input_code(in));
        }
    }

    /// The channel-number form, false for a channel the converter does not
    /// number or a stop that does not end.
    static bool select_channel(uint8_t ch, uint32_t spins = 0x100000u) {
        return sequence(&ch, 1, spins);
    }

    /**
     * The regular sequence: `count` channels (1..16) converted in the
     * order given, SQR1..SQR4 and L (28.6.11..14). A running regular group
     * is stopped first and restarted after (as select()). A sequence started
     * by software that is over and was not read is no running one: its results
     * are thrown away, and nothing is started. False, nothing
     * written, for a count outside 1..16, a channel the converter does
     * not number, a channel whose pad is the negative input of a channel
     * differential on this converter or on a neighbour (28.4.7's caution,
     * fact 6), or a stop that does not end.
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
        Regs& r = regs();
        bool running = converting();
        if constexpr (data_stages > 1u) {
            // Unread results alone may hold ADSTART up (converting()).
            if (running && cfg_.dma == AdcDma::off && cfg_.edge == AdcEdge::none && !cfg_.continuous) {
                discard();
                running = converting();
            }
        }
        if (running && !stop_regular(spins)) {
            return false;
        }
        if (zero) {
            channel0_switch();
        }
        uint32_t sq[4] = {static_cast<uint32_t>(count - 1u), 0u, 0u, 0u};
        for (uint8_t i = 0; i < count; ++i) {
            const uint8_t place = static_cast<uint8_t>(i + 1u);   // SQ1 sits after L in SQR1
            sq[place / 5u] |= static_cast<uint32_t>(order[i]) << (6u * (place % 5u));
        }
        r.SQR1 = sq[0];
        r.SQR2 = sq[1];
        r.SQR3 = sq[2];
        r.SQR4 = sq[3];
        if constexpr (judged) {
            Held::regular[slot] = named;
        }
        if (running) {
            start();
        }
        return true;
    }

    static uint8_t sequence_length() { return static_cast<uint8_t>(Sqr1::l.in(regs().SQR1) + 1u); }
    static uint8_t sequence_channel(uint8_t rank) {
        const uint8_t place = static_cast<uint8_t>((rank & 15u) + 1u);
        Word* sqr = &regs().SQR1;
        return static_cast<uint8_t>((sqr[place / 5u] >> (6u * (place % 5u))) & 0x1Fu);
    }

    /// The input code in effect for the sampler: the first rank's channel,
    /// one load of SQR1 - the silicon's answer, not a kept copy.
    static uint8_t selected() { return static_cast<uint8_t>(Sqr1::sq1.in(regs().SQR1)); }

    // ---- conversions ------------------------------------------------------------------

    /// ADSTART. A sequence started by software holds it up until its last
    /// datum is in ADC_DR: where more than one waits (data_stages), two or
    /// three results nobody read keep this true, and the verbs that want the
    /// group at rest refuse, until they are read, discard() or stop() (measured
    /// on an STM32H562RG).
    static bool converting() { return (regs().CR & Cr::adstart) != 0u; }
    static bool converting_injected() { return (regs().CR & Cr::jadstart) != 0u; }

    /// ADSTART: a software-triggered sequence starts now, a hardware-
    /// triggered one at its next edge (28.4.15). The group is stopped or its
    /// sequence over. What an earlier one left unread is thrown away first,
    /// discard(): "ADSTART bit should not be set if the EOC flag is still
    /// high" (28.4.15's note), and a datum left behind would be handed out as
    /// this sequence's. The start itself is one store - the command bits
    /// written as 0 do nothing (rs), the regulator kept.
    ///
    /// With the DMA requests on (AdcConfig::dma, claim_stream()) nothing is
    /// thrown away: the reader is the DMA, and a datum taken from under it
    /// would shift the ring for good. A program that starts each sequence by
    /// software then waits, before the next, until the DMA has taken the last
    /// datum: converting() false, then ready() false. An overrun is left
    /// standing too, for restart_stream(). The one request of a pair
    /// (AdcDualDma) is not seen from here: there the same wait keeps the
    /// master's datum.
    [[gnu::always_inline]] static void start() {
        if (cfg_.dma == AdcDma::off) {
            discard();
        }
        regs().CR = Cr::advregen | Cr::adstart;
    }

    /// How many results may wait to be read with OVRMOD = 0. One more is an
    /// overrun, and then only the first of them is left: the others, the new
    /// one and every later one until OVR is cleared are lost (measured on an
    /// STM32H562RG, where RM0481 28.4.26 keeps all three).
    static constexpr uint8_t data_stages = C::data_stages;
    /// Throw away the regular group's unread data, EOC with them, and the
    /// overrun. OVR goes because "if OVR remains at 1, any further conversions
    /// occur but the result data is also discarded" (RM0440 21.4.26); an
    /// STM32H562RG does the same, empty register or not, and hands out the old
    /// datum under a new EOC. It goes first because while it stands every read
    /// returns that one datum. A program that counts overruns asks overrun()
    /// before. Where more than one waits, the reads may bring EOS up, when
    /// the last datum of a sequence nobody read comes by (sequence_done()),
    /// and ADSTART down with it.
    [[gnu::always_inline]] static void discard() {
        if constexpr (data_stages == 1u) {
            regs().ISR = Isr::ovr;
            touch(regs().DR);
        } else {
            drain();
        }
    }

    /// Stop both groups (28.4.17): ADSTP and JADSTP where each runs, then
    /// wait for ADSTART and JADSTART to fall, at most `spins` reads each.
    /// In auto-injection (JAUTO) ADSTP stops both.
    ///
    /// With HCLK above ten times the ADC clock an injected sequence under way
    /// is let end first - ES0565 2.7.5's workaround: JEOS is cleared, one
    /// left from an earlier sequence saying nothing of this one, and waited
    /// for. A group that waits for an edge raises none, so the wait is no
    /// longer than one sequence can last (injected_looks(), and `spins`).
    /// JADSTP is set only if JADSTART is still up (28.6.3): a sequence
    /// started by software has cleared it at its end. Below that ratio the
    /// sequence is cut short; one that ends between the look and the store
    /// meets a late JADSTP, as a regular one meets a late ADSTP.
    static bool stop(uint32_t spins = 0x100000u) {
        if (!cfg_.injected_auto && converting_injected()) {
            Regs& r = regs();
            if (Common::hclk_over_ten()) {
                r.ISR = Isr::jeos;
                const uint32_t most = injected_looks();
                for (uint32_t i = 0; i < most && i < spins && (r.ISR & Isr::jeos) == 0u && converting_injected(); ++i) {
                }
            }
            if (converting_injected()) {
                r.CR = Cr::advregen | Cr::jadstp;
            }
            for (uint32_t i = 0; converting_injected(); ++i) {
                if (i >= spins) {
                    return false;
                }
            }
        }
        return stop_regular(spins);
    }

    /// EOC: a result is in ADC_DR. Where more than one waits (data_stages) it
    /// falls at every read and comes back for the next result some twelve bus
    /// cycles later, so a loop that reads while ready() stops short: wait for
    /// as many results as the sequence has ranks.
    static bool ready() { return (regs().ISR & Isr::eoc) != 0u; }
    /// EOS. Where more than one datum waits (data_stages) with OVRMOD = 0 it
    /// comes up when the sequence's last datum reaches ADC_DR, so after the
    /// reads of those before it: a wait for it in a sequence of two or three
    /// ranks that nobody reads never ends, and its interrupt does not come
    /// (measured on an STM32H562RG). Nothing tells the end of the conversions
    /// themselves then, for converting() falls at the same moment. And a
    /// sequence left unread tells its end when its data are thrown away: where
    /// that matters, discard(), clear_flags(AdcFlag::sequence_done), start().
    static bool sequence_done() { return (regs().ISR & Isr::eos) != 0u; }
    static bool overrun() { return (regs().ISR & Isr::ovr) != 0u; }

    /// ADC_DR: the regular group's oldest datum (data_stages of them may wait
    /// with OVRMOD = 0). Reading it clears EOC. Each read wants its own
    /// ready() before it: one made before EOC is back returns the next datum
    /// and leaves it there, to be read again. Signed - two's complement in 16
    /// bits - when an offset is enabled for the channel.
    static uint16_t result() { return static_cast<uint16_t>(regs().DR); }

    /// One conversion of the selected sequence's first rank: start(), then
    /// EOC polled at most `spins` times. The ranks behind it go on after the
    /// return; a sequence still under way at the call, that or another, is
    /// stopped, and its results are lost. In continuous mode a group already
    /// running is not stopped, and the answer is the next result to come,
    /// whichever rank's; in discontinuous mode it is the next rank's, or, with
    /// more than one rank a start and the last start's not all made, the next
    /// result of those. Not with the DMA on, whose datum it would take. False
    /// on a timeout, the converter disabled, or a hardware trigger configured.
    /// The default bound is shorter than the slowest conversions the driver
    /// accepts: a million looks of some 8 cycles are 33 ms at 250 MHz and 50 ms
    /// at 170, while 256 conversions of 653 ADC cycles, 167 168, take 111 ms at
    /// 1.5 MHz and 1.2 s at 0.14. `spins` is the program's to choose there.
    static bool read(uint16_t& out, uint32_t spins = 0x100000u) {
        const uint32_t cr = regs().CR;
        if ((cr & Cr::aden) == 0u || cfg_.edge != AdcEdge::none) {
            return false;
        }
        if ((cr & Cr::adstart) != 0u && !cfg_.continuous && cfg_.discontinuous == 0u) {
            discard();   // ADSTART may stand for unread results alone (converting())
            if (!stop_regular(spins)) {
                return false;
            }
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
                                  InjectedTrigger trigger = C::injected_trigger_default,
                                  AdcEdge edge = AdcEdge::none) {
        if (order == nullptr || count == 0u || count > 4u || converting_injected() ||
            (edge != AdcEdge::none && C::injected_trigger_code(n, trigger) == 0xFFu)) {
            return false;
        }
        uint32_t w = static_cast<uint32_t>(count - 1u);
        uint32_t named = 0;
        for (uint8_t i = 0; i < count; ++i) {
            if (order[i] >= channels) {
                return false;
            }
            named |= 1u << order[i];
            w |= static_cast<uint32_t>(order[i]) << (Jsqr::jsq1.pos + 6u * i);
        }
        if ((named & shadowed()) != 0u) {
            return false;
        }
        if ((named & 1u) != 0u) {
            channel0_switch();
        }
        w |= Jsqr::jexten.of(static_cast<uint32_t>(edge));
        if (edge != AdcEdge::none) {
            w |= Jsqr::jextsel.of(C::injected_trigger_code(n, trigger));
        }
        regs().JSQR = w;
        if constexpr (judged) {
            Held::injected[slot] = named;
        }
        return true;
    }

    /// JADSTART (28.4.15). Not with JAUTO set, where ADSTART starts both.
    static void start_injected() { regs().CR = Cr::advregen | Cr::jadstart; }
    static bool injected_done() { return (regs().ISR & Isr::jeos) != 0u; }

    /// ADC_JDRk (k = 0..3, the sequence's rank): the datum, signed when an
    /// offset applies. Reading it clears JEOC.
    static int16_t injected_result(uint8_t k) {
        return static_cast<int16_t>(regs().JDR[k & 3u] & 0xFFFFu);
    }

    // ---- offsets ------------------------------------------------------------------------

    /**
     * Offset k (0..3, OFR1..4): `value` subtracted from channel `ch`'s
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
        Word* ofr = regs().OFR;
        for (uint8_t j = 0; j < 4u; ++j) {
            const uint32_t o = ofr[j];
            if (j != k && (o & Ofr::offset_en) != 0u &&
                Ofr::offset_ch.in(o) == ch) {
                return false;
            }
        }
        ofr[k] = Ofr::offset_en | (Ofr::offset_ch.of(static_cast<uint32_t>(ch))) |
                 (positive ? Ofr::offsetpos : 0u) | (saturate ? Ofr::saten : 0u) | value;
        return true;
    }
    static bool offset_off(uint8_t k) {
        if (k > 3u || converting() || converting_injected()) {
            return false;
        }
        regs().OFR[k] = 0u;
        return true;
    }

    // ---- the analog watchdogs (28.4.28) ---------------------------------------------------

    /// Which datum the watchdogs compare on this chip: the one its offset has
    /// already moved, or the one the converter gave.
    static constexpr bool watchdog_after_offset = C::watchdog_after_offset;

    /**
     * Watchdog 1: a window of 12-bit thresholds over every channel or one
     * (`channel` with `single`), on the regular group, the injected one or
     * both, with a filter of 1..8 consecutive detections (AWDFILT, valid
     * only with one channel converted, 28.4.28). Nothing here puts the
     * filter's count back: only a conversion inside the window does, so after
     * conversions outside it, guarded by the configuration before, the flag may
     * rise at the first (measured on an STM32H562RG). Both groups idle. Its
     * thresholds compare the 12-bit datum before alignment, and before the
     * channel's offset or after it as the chip has it
     * (watchdog_after_offset; after it, the offset must saturate for the
     * comparison to be right, RM0440 21.4.26); at a lower resolution their
     * low bits must be zero (table 288), and oversampled they compare the
     * top 12 bits of the 16 (28.4.29). Its signal to the timers
     * (ADC_AWD1_OUT) is also reset by an unguarded channel's conversion
     * (ES0565 2.7.4): take only its rising edge then. False otherwise.
     */
    static bool watchdog1(uint16_t low, uint16_t high, bool regular = true, bool injected = false,
                          bool single = false, uint8_t channel = 0, uint8_t filter = 1) {
        if (low > 0xFFFu || high > 0xFFFu || channel >= channels || filter < 1u || filter > 8u ||
            converting() || converting_injected() || !thresholds_aligned(low, high)) {
            return false;
        }
        Regs& r = regs();
        r.TR1 = (Tr1::ht1.of(static_cast<uint32_t>(high))) |
                (Tr1::awdfilt.of(static_cast<uint32_t>(filter - 1u))) | low;
        constexpr uint32_t mask = Cfgr::awd1ch | Cfgr::awd1en | Cfgr::jawd1en | Cfgr::awd1sgl;
        r.CFGR = (r.CFGR & ~mask) | (Cfgr::awd1ch.of(static_cast<uint32_t>(channel))) |
                 (regular ? Cfgr::awd1en : 0u) | (injected ? Cfgr::jawd1en : 0u) |
                 (single ? Cfgr::awd1sgl : 0u);
        return true;
    }
    static bool watchdog1_off() {
        if (converting() || converting_injected()) {
            return false;
        }
        regs().CFGR = regs().CFGR & ~(Cfgr::awd1en | Cfgr::jawd1en | Cfgr::awd1sgl | Cfgr::awd1ch);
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
        Regs& r = regs();
        switch (watchdog) {
            case 1:
                if (low > 0xFFFu || high > 0xFFFu) {
                    return false;
                }
                r.TR1 = (r.TR1 & Tr1::awdfilt) | (Tr1::ht1.of(static_cast<uint32_t>(high))) | low;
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
        if ((mask & AdcFlag::overrun) != 0u) {
            overrun_armed_ = false;   // the program's word, and restart_stream() has none to give back
        }
        regs().IER = on ? (regs().IER | (mask & AdcFlag::all)) : (regs().IER & ~mask);
    }
    static uint32_t interrupts() { return regs().IER; }

    /// The ISR body for the converter's own vector: the armed flags it
    /// finds, cleared and handed back - two loads and one store. EOC alone
    /// it leaves up: the handler's read of ADC_DR, result(), clears it.
    ///
    /// Where the DMA takes the data (this converter's own request, or its
    /// pair's one) it leaves OVR up as well, stops the regular group and
    /// lowers the overrun's enable. "The DMA transfer requests are blocked
    /// until the software clears the OVR bit" (28.4.26): cleared here, they
    /// would go on with a datum missing, and every sample after it would stand
    /// under another rank. So the buffer keeps what is good and overrun() stays
    /// true until restart_stream(), which gives the enable back; without it the
    /// program does, by interrupts(). That one entry waits for the stop, a few
    /// ADC clock cycles; in a pair's regular modes it stops both converters.
    [[gnu::always_inline]] static uint32_t isr() {
        Regs& r = regs();
        const uint32_t hit = r.ISR & r.IER;
        if (hit != 0u) {
            uint32_t done = hit & ~Isr::eoc;
            if ((hit & Isr::ovr) != 0u && dma_takes()) [[unlikely]] {
                end_stream();
                done &= ~Isr::ovr;
            }
            r.ISR = done;
        }
        return hit;
    }

    // ---- the arithmetic of fact 7 ----------------------------------------------------------

    /// VREF+ (VDDA where the board or the package ties them) in millivolts
    /// from a VREFINT conversion (28.4.33): the supply of the factory's
    /// measurement times VREFINT_CAL over the datum, the datum scaled to 12
    /// bits from what result() returns as configured. 0 where the
    /// factory word cannot be read or `data` is 0.
    static uint16_t vdda_mv(uint16_t vrefint_data) {
        const uint32_t cal = Factory::vrefint_cal();
        const uint32_t d12 = scale_to_12(vrefint_data);
        if (cal == 0u || d12 == 0u) {
            return 0;
        }
        return static_cast<uint16_t>((static_cast<uint32_t>(Factory::characterization_mv) * cal + d12 / 2u) / d12);
    }

    /**
     * The junction temperature in hundredths of a degree from a VSENSE
     * conversion and the VDDA it was taken at (28.4.31's formula, the datum
     * first brought to the supply the factory measured at) through TS_CAL1
     * and TS_CAL2. INT32_MIN where the factory words cannot be read.
     */
    static int32_t temperature_centi_c(uint16_t ts_data, uint16_t vdda) {
        const int32_t c1 = Factory::ts_cal1();
        const int32_t c2 = Factory::ts_cal2();
        if (c1 == 0 || c2 <= c1 || vdda == 0u) {
            return INT32_MIN;
        }
        const int32_t at_cal = static_cast<int32_t>(
            (static_cast<uint32_t>(scale_to_12(ts_data)) * vdda + Factory::characterization_mv / 2u) /
            Factory::characterization_mv);
        const int32_t span = 100 * (Factory::ts_cal2_celsius - Factory::ts_cal1_celsius);
        return (at_cal - c1) * span / (c2 - c1) + 100 * Factory::ts_cal1_celsius;
    }

    // ---- the stream -----------------------------------------------------------------------

    /**
     * Give this converter's regular data to a DMA receive engine's RING,
     * for good: the engine's claim of its channel for adc<n>'s request
     * (util/dma_owner.hpp), the circular binding over `ring` at `priority`
     * - by default the level of a peripheral that loses data when starved: a
     * request not served before data_stages more data wait stops the
     * requests, 28.4.26 - and DMAEN with DMACFG circular set here. The
     * engine's start() then runs the ring and start() the conversions;
     * util/ring.hpp's HardwareRing<ring, Engine> reads it. False, nothing
     * changed, with the regular group running. An overrun (OVR) stops the
     * requests until the flag is cleared: restart_stream() is the recovery,
     * and isr() leaves the flag to it.
     */
    template <typename Engine, typename T, size_t N>
    static bool claim_stream(T (&ring)[N], typename C::DmaPriority priority = C::dma_level_loses) {
        static_assert(Engine::present, "brio Adc: an empty engine slot cannot carry a stream");
        static_assert(sizeof(T) == 2u || sizeof(T) == 4u,
                      "brio Adc: ADC_DR's datum is 16 bits - a ring of half-words, or of words");
        // The slot is this converter's request's for the whole image
        // (docs/design/dma.md, "The ownership rule").
        static_assert(C::template engine_claimed<Engine, DmaOwner<DmaPeriph::adc, n, DmaSignal::rx>>());
        if (converting()) {
            return false;
        }
        C::template arm_ring<Engine>(data_address(), dma_request, ring, priority);
        Regs& r = regs();
        r.CFGR = (r.CFGR & ~(Cfgr::dmaen | Cfgr::dmacfg)) | Cfgr::dmaen | Cfgr::dmacfg;
        cfg_.dma = AdcDma::circular;
        return true;
    }

    /// After an overrun, which stopped the requests (28.4.26): the regular
    /// group stopped, its unread data and OVR cleared, the engine's ring
    /// started again at its first element, the overrun's interrupt enabled
    /// again where isr() lowered it, the conversions restarted. The consumer's
    /// view is cleared by its owner (HardwareRing::clear()). False where a stop
    /// fails or the engine does not start.
    template <typename Engine>
    static bool restart_stream() {
        if (!stop_regular(0x100000u)) {
            return false;
        }
        discard();
        regs().ISR = Isr::eos;   // after the reads, which may have brought it up
        if (!Engine::start()) {
            return false;
        }
        if (overrun_armed_) {
            interrupts(AdcFlag::overrun, true);
        }
        regs().CR = Cr::advregen | Cr::adstart;
        return true;
    }

private:
    /// Reached only by a constant evaluation that must fail (input_code()).
    static uint8_t input_not_on_this_converter() { return 0xFFu; }

    using Held = adc_v3_detail::HeldChannels<C, C::block_first(n)>;
    static constexpr uint8_t slot = static_cast<uint8_t>(n - C::block_first(n));

    /*
     * 28.4.7's caution, judged at the two writes that can break it (fact 6).
     *
     * shadowed(): the channels no sequence of this converter may name - each
     * channel whose pad is the negative input of a channel differential on
     * this converter, or on a neighbour of its block where the map lists both
     * converters on the pad. One load of each DIFSEL, at any state of the
     * neighbour, whose registers answer behind the same gate: a DIFSEL bit
     * stays from the configure() or init() that wrote it until the next one
     * or a release(), which clears it. The pad map is walked only for a
     * DIFSEL that is not 0. A converter of ANOTHER block is not looked at:
     * its gate may be closed.
     *
     * difsel_clear(dif): whether a DIFSEL of `dif` leaves clear every
     * channel the sequence verbs left in the two groups of every converter of
     * the block - the kept masks, no register read. Not the sequence
     * registers: every value of them names a channel, and out of reset (or
     * after a release()) each group's rank 1 names channel 0, so judging the
     * registers would refuse the channel whose negative input is channel 0's
     * pad beside a converter whose sequences no program has set yet - init()
     * enables before any verb can set them.
     *
     * The caution's one exception, "interleaved mode for ADC master and the
     * slave", needs no branch: AdcDual's two interleaved modes convert one
     * channel on both converters, and with it differential on both, each
     * converts the shared INN pad as that channel's negative input. Neither
     * check refuses a channel for its own differential twin on the partner,
     * only a channel whose positive input is the other's negative one.
     */
    static uint32_t shadowed() {
        uint32_t m = 0;
        if constexpr (judged) {
            for (uint8_t i = Common::first; i <= Common::last; ++i) {
                m |= C::shadowed(i, n, C::regs(i).DIFSEL);
            }
        }
        return m;
    }
    static bool difsel_clear(uint32_t dif) {
        uint32_t clash = 0;
        if constexpr (judged) {
            for (uint8_t i = 0; i < Held::count; ++i) {
                clash |= C::shadowed(n, static_cast<uint8_t>(Common::first + i), dif) &
                         (Held::regular[i] | Held::injected[i]);
            }
        }
        return clash == 0u;
    }

    /// Whether every DIFSEL bit names a channel that may be differential on
    /// this converter.
    static constexpr bool differential_ok(uint32_t dif) {
        for (uint8_t ch = 0; ch < channels; ++ch) {
            if ((dif & (1u << ch)) != 0u && !C::channel_differential(n, ch)) {
                return false;
            }
        }
        return (dif >> channels) == 0u;
    }

    /// The switch of channel 0's pad (28.6.23), where the chip has one.
    static void channel0_switch() {
        constexpr uint8_t by = C::channel0_switch(n);
        if constexpr (by != 0u) {
            Regs& a = C::regs(by);
            a.OR = a.OR | Or::op0;
        }
    }

    /// How many turns of stop()'s wait one injected sequence can last: the
    /// conversions of JSQR's ranks, the oversampler's repetitions, eight ADC
    /// cycles for the start's latency, in HCLK cycles, over two - a turn is
    /// two loads from the bus and never takes less, on any core. What it does
    /// take is the core's: on an STM32H562RG 21 cycles, two loads of five and
    /// the loop around them, so there the wait for an edge that does not come
    /// is ten sequences long and a half. At the largest ratio, four ranks of
    /// 1306 half cycles and 1215 HCLK cycles to an ADC one (170 MHz over
    /// 0.14) the product is 1.6e9, inside 32 bits.
    static uint32_t injected_looks() {
        const uint32_t jsqr = regs().JSQR;
        uint32_t half_cycles = 0;
        for (uint8_t k = 0; k <= Jsqr::jl.in(jsqr); ++k) {
            half_cycles += conversion_half_cycles(static_cast<uint8_t>((jsqr >> (Jsqr::jsq1.pos + 6u * k)) & 0x1Fu));
        }
        if (cfg_.oversample_injected) {
            half_cycles *= adc_oversampling_ratio(cfg_.ratio);
        }
        return (half_cycles + 16u) * Common::hclk_cycles() / 4u;
    }

    /// Whether a DMA request carries the regular data: this converter's, or
    /// its pair's one (MDMA).
    [[gnu::always_inline]] static bool dma_takes() {
        if constexpr (C::pair_master(n) != 0u) {
            if ((Common::regs().CCR & AdcCommonV3Regs::Ccr::mdma) != 0u) {
                return true;
            }
        }
        return cfg_.dma != AdcDma::off;
    }
    /// isr()'s end of a stream that overran: the regular group stopped, and
    /// then OVRIE lowered, which 28.6.2 allows "only when ADSTART = 0". Lowered
    /// even if the stop does not end: OVR stays up, and the line with it.
    /// 28.4.30: in a pair's regular modes a slave's ADSTP "has no effect", and
    /// the master's stops both. The steps are written out: a call would have
    /// every entry of isr() save the registers for it.
    [[gnu::always_inline]] static void end_stream() {
        constexpr uint8_t master = C::pair_master(n);
        uint8_t stopped = n;
        if constexpr (master != 0u && n != master) {
            const AdcDual mode = Common::dual_mode();
            if (mode != AdcDual::independent && mode != AdcDual::injected_simultaneous &&
                mode != AdcDual::alternate_trigger) {
                stopped = master;
            }
        }
        Regs& s = C::regs(stopped);
        if ((s.CR & Cr::adstart) != 0u) {
            s.CR = Cr::advregen | Cr::adstp;
            for (uint32_t i = 0; (s.CR & Cr::adstart) != 0u && i < 0x100000u; ++i) {
            }
        }
        overrun_armed_ = true;
        regs().IER = regs().IER & ~AdcV3Regs::Ier::ovrie;
    }

    /// How many looks at EOC tell an empty register from one whose next datum
    /// is on its way. On an STM32H562RG at 250 MHz EOC was back at the third
    /// look in a row, 8 to 12 cycles after the read, at every prescaler alike:
    /// twice as many, 30 cycles at the least, for a load alone is 5 there.
    static constexpr uint8_t advance_looks = 6;

    /// discard() where more than one datum waits. A read made while the next
    /// datum is on its way takes nothing, so after each one EOC is waited for,
    /// and the register is empty when it stays down. The read comes before the
    /// look, for the program may have cleared EOC over a datum. As many
    /// reads as places are enough though the first may take nothing: that one
    /// comes right after a read of the program's, which took a datum. The
    /// looks are also the time ADSTART needs to fall behind the last datum:
    /// written before, it would start nothing.
    [[gnu::noinline]] static void drain() {
        Regs& r = regs();
        r.ISR = Isr::ovr;
        for (uint8_t i = 0; i < data_stages; ++i) {
            touch(r.DR);
            uint8_t looks = advance_looks;
            while ((r.ISR & Isr::eoc) == 0u) {
                if (--looks == 0u) {
                    return;
                }
            }
        }
    }

    static bool stop_regular(uint32_t spins) {
        Regs& r = regs();
        if (!converting()) {
            return true;
        }
        r.CR = Cr::advregen | Cr::adstp;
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
        Regs& r = regs();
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

    static constexpr uint32_t cfgr_word(const Config& c) {
        uint32_t w = Cfgr::jqdis;
        if (c.dma != AdcDma::off) {
            w |= Cfgr::dmaen;
        }
        if (c.dma == AdcDma::circular) {
            w |= Cfgr::dmacfg;
        }
        w |= Cfgr::res.of(static_cast<uint32_t>(c.resolution));
        if (c.edge != AdcEdge::none) {
            w |= Cfgr::extsel.of(C::trigger_code(n, c.trigger));
            w |= Cfgr::exten.of(static_cast<uint32_t>(c.edge));
        }
        if (c.overrun_overwrite) w |= Cfgr::ovrmod;
        if (c.continuous) w |= Cfgr::cont;
        if (c.auto_delay) w |= Cfgr::autdly;
        if (c.left_aligned) w |= Cfgr::align;
        if (c.discontinuous != 0u) {
            w |= Cfgr::discen | (Cfgr::discnum.of(static_cast<uint32_t>(c.discontinuous - 1u)));
        }
        if (c.injected_discontinuous) w |= Cfgr::jdiscen;
        if (c.injected_auto) w |= Cfgr::jauto;
        return w;
    }

    static constexpr uint32_t cfgr2_word(const Config& c) {
        uint32_t w = 0;
        if (c.oversample) w |= Cfgr2::rovse;
        if (c.oversample_injected) w |= Cfgr2::jovse;
        if (c.oversample || c.oversample_injected) {
            w |= Cfgr2::ovsr.of(static_cast<uint32_t>(c.ratio));
            w |= Cfgr2::ovss.of(static_cast<uint32_t>(c.shift));
            if (c.triggered_oversampling) w |= Cfgr2::trovs;
            if (c.resumed_oversampling) w |= Cfgr2::rovsm;
        }
        if (c.sampling == AdcSampling::bulb) w |= Cfgr2::bulb;
        if (c.sampling == AdcSampling::trigger_controlled) w |= Cfgr2::smptrig;
        return w;
    }

    inline static Config cfg_{};
    inline static bool overrun_armed_ = false;   ///< isr() lowered OVRIE, and restart_stream() raises it
};

} // namespace brio
