/*
 * adc_v2.hpp
 *
 * ST's analog-to-digital converter, version 2, written once for the chips
 * that carry it (the STM32G0): what a program uses to measure a voltage - a
 * pad, the supply through the internal reference, the die's temperature,
 * the backup battery - one conversion at a time, a sequence of them, or a
 * stream the DMA takes. It is also what util/analog_sampler.hpp's sampler
 * runs over on that family. A program includes its family's header
 * (stm32g0/adc.hpp), which binds these types to the chip's table and gives
 * them the names below:
 *
 *   Adc               the resource: the one converter such a part has, so a
 *                     monostate (static members only, nothing to
 *                     instantiate): 12 bits, one sequence, three analog
 *                     watchdogs, an oversampler (AdcV2).
 *   AnalogIn<P, ch>   a pad handed to a channel (AdcV2In).
 *
 * The smallest use - the supply measured through VREFINT, then a pad in
 * millivolts - is docs/st/adc_v2.md's first listing: Adc::init(clock, cfg),
 * Adc::vrefint(true), the pad's claim(), then select() and read() on each
 * input, vdda_mv() and adc_mv() (util/analog.hpp).
 *
 * The registers are described in st/regs/adc_v2.hpp; section numbers are
 * RM0444 Rev 6's.
 *
 * Which context may call what. init(), release(), configure(),
 * calibrate(), enable(), disable(), stop(), the channel verbs, the
 * watchdogs' verbs, the internal sources' and commit() are SETUP verbs:
 * main(), or one active object's handler (an active object is a brio task
 * the kernel serves one event at a time, so two of its handlers never
 * overlap). They are read-modify-writes with no guard of their own, the
 * driver keeps the configuration and the selected channel in static state,
 * and several wait, bounded: the regulator's start-up (a busy wait on
 * SysTick, which must be counting), the calibration, the enable and disable
 * handshakes, the stop of a conversion, CCRDY after a write of the channels.
 * read() waits a whole conversion. Nothing in this file masks interrupts.
 * What is a few accesses and legal from an interrupt handler: start(),
 * discard(), result() (which also clears EOC), flags(), clear_flags(),
 * selected(), watchdog_thresholds() and isr(), the body of the converter's
 * vector, which waits only where it ends a stream that overran. A result is a value returned; with the DMA requests on the buffer
 * is the engine's caller's.
 *
 * Six facts of this hardware shape the file.
 *
 * 1. Power is a procedure. ADVREGEN is raised and the regulator's start-up
 *    waited for before anything else (15.3.2); a self-calibration then
 *    finds the offset "which may vary from chip to chip" (15.3.3), and what
 *    it leaves in CALFACT is that factor LESS ONE: the manual's procedure
 *    adds the one and writes it back, which only an enabled converter takes.
 *    init() does; its last step, the average of eight calibrations, is
 *    optional and left out. The enable handshake (ADEN, ADRDY) is between
 *    the two.
 *
 * 2. Every write has a state it is legal in, and there is "no hardware
 *    protection" (15.3.7's note: the converter "may enter an undefined
 *    state"). CFGR1, CFGR2, the prescaler and the watchdogs' channels are
 *    written with the converter DISABLED - the thresholds alone may move
 *    while it runs -, SMPR, CHSELR, IER and the internal sources' switches
 *    with no conversion under way. The verbs check their state and refuse
 *    with false, writing nothing; interrupts() is the exception, and says
 *    so.
 *
 * 3. The sequencer has two faces and a handshake (15.3.8). CHSELR is a bit
 *    a channel, scanned in numeric order one way or the other, or a list of
 *    up to eight channels, 0 to 14, in the order written. Either way what
 *    is written holds from the moment CCRDY rises, and an ADSTART before it
 *    "is ignored": every verb that writes the channels, or the bits of CFGR1
 *    that say how to read them, clears CCRDY, writes and waits for it.
 *
 * 4. The clock is two roads (15.3.5). CKMODE divides PCLK by 1, 2 or 4, "no
 *    jitter in the delay from a timer trigger to the start of a
 *    conversion"; or it takes the clock the RCC selects, through PRESC,
 *    which reaches the top rate whatever the bus runs at and adds jitter.
 *    The floor and the ceiling are the data sheet's and the chip's table
 *    knows them: init() and configure() judge the rate. When a dynamic clock
 *    moves, commit() keeps it under the ceiling, and prepare() refuses a
 *    rate that no division would bring inside the two.
 *
 * 5. One result waits to be read. A conversion that ends with EOC still up
 *    is an overrun, and with OVRMOD = 0, "if OVR remains at 1, further
 *    conversions can be performed but the resulting data is discarded"
 *    (15.5.2): start() clears what an earlier sequence left.
 *
 * 6. The oversampler changes the full scale. Up to 256 conversions summed
 *    and shifted right by up to 8 (15.8); a sum past 16 bits is truncated
 *    (table 79's grey cells), so a ratio and shift that can overflow are
 *    refused (adc_config_valid()), and result_steps() is what
 *    util/analog.hpp's adc_mv() must be given. Alignment is ignored while
 *    oversampling: a configuration asking for both is refused.
 *
 * The errata of the STM32G0B1 (ES0548 Rev 3), the STM32G071 (ES0418) and
 * the STM32G031 (ES0487), item numbers ES0548's:
 *  - 2.6.1: OVR may stay low when EOC falls as a new conversion ends -
 *    stated on result(); no driver can prevent it.
 *  - 2.6.2 (and ES0418's twin on CFGR2): a write with ADEN set resets RES
 *    (CKMODE) - no verb here writes either register with ADEN set.
 *  - 2.6.3: watchdog 1 on a single channel misses a channel that is not the
 *    first of its sequence - stated on watchdog1().
 *  - 2.6.4: sampling for 1.5 or 3.5 cycles takes one more in a single
 *    conversion and in the first of a sequence -
 *    adc_conversion_half_cycles() gives the manual's figure.
 *  - 2.6.5, revision A: below 3.0 V the calibration may end at 0x00 or 0x7F
 *    with an offset left. After init() those read 0x01 and 0x7F.
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <type_traits>

#include "st/chip.hpp"
#include "st/regs/adc_v2.hpp"
#include "util/analog.hpp"
#include "util/clock.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// CFGR2.CKMODE (15.12.5): the clock the RCC selects, through PRESC, or PCLK
/// divided by 2, 4 or 1.
enum class AdcClockMode : uint8_t { async = 0, pclk_div2 = 1, pclk_div4 = 2, pclk_div1 = 3 };

/// CCR.PRESC (15.12.16): the asynchronous clock's divider, twelve codes.
enum class AdcPresc : uint8_t {
    div1 = 0, div2 = 1, div4 = 2, div6 = 3, div8 = 4, div10 = 5,
    div12 = 6, div16 = 7, div32 = 8, div64 = 9, div128 = 10, div256 = 11,
};

/// 0 for a reserved code.
constexpr uint16_t adc_presc_divisor(AdcPresc p) {
    constexpr uint16_t div[12] = {1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256};
    return static_cast<uint8_t>(p) < 12u ? div[static_cast<uint8_t>(p)] : uint16_t{0};
}

/// CFGR1.RES (15.4.2): what changes is tSAR (table 76) and the number of
/// steps.
enum class AdcRes : uint8_t { bits12 = 0, bits10 = 1, bits8 = 2, bits6 = 3 };

/// One conversion's full scale at a resolution: util/analog.hpp's `steps`
/// before any oversampling. 0 for a value outside the four.
constexpr uint32_t adc_sample_steps(AdcRes r) {
    return static_cast<uint8_t>(r) > 3u ? 0u : 4096u >> (2u * static_cast<uint32_t>(r));
}

/// tSAR in half ADC cycles (table 76: 12.5, 10.5, 8.5, 6.5).
constexpr uint16_t adc_sar_half_cycles(AdcRes r) {
    return static_cast<uint8_t>(r) > 3u ? uint16_t{0} : static_cast<uint16_t>(25u - 4u * static_cast<uint32_t>(r));
}

/// SMPR's two sampling times (15.12.6), in ADC cycles. Every channel takes
/// one of the two, so that a slow internal source and a fast pad share a
/// sequence.
enum class AdcSampleTime : uint8_t {
    cycles1_5 = 0, cycles3_5 = 1, cycles7_5 = 2, cycles12_5 = 3,
    cycles19_5 = 4, cycles39_5 = 5, cycles79_5 = 6, cycles160_5 = 7,
};

constexpr uint16_t adc_sample_half_cycles(AdcSampleTime s) {
    constexpr uint16_t halves[8] = {3, 7, 15, 25, 39, 79, 159, 321};
    return static_cast<uint8_t>(s) < 8u ? halves[static_cast<uint8_t>(s)] : uint16_t{0};
}

/// CFGR1.EXTEN (table 75): `none` is the software trigger, ADSTART itself.
enum class AdcEdge : uint8_t { none = 0, rising = 1, falling = 2, both = 3 };

/// CFGR1.SCANDIR: which way the bit-a-channel sequence is scanned (15.3.8).
enum class AdcScanDir : uint8_t { forward = 0, backward = 1 };

/// CFGR2.OVSR: the oversampler's ratio, 2x to 256x (15.8).
enum class AdcOversampling : uint8_t { x2 = 0, x4 = 1, x8 = 2, x16 = 3, x32 = 4, x64 = 5, x128 = 6, x256 = 7 };

constexpr uint16_t adc_oversampling_ratio(AdcOversampling r) {
    return static_cast<uint16_t>(2u << static_cast<uint8_t>(r));
}

/// ISR's flags (15.12.1), write-one-to-clear; IER's enables sit at the same
/// positions.
struct AdcFlag {
    static constexpr uint32_t ready = AdcV2Regs::Isr::adrdy;
    static constexpr uint32_t sampled = AdcV2Regs::Isr::eosmp;
    static constexpr uint32_t converted = AdcV2Regs::Isr::eoc;
    static constexpr uint32_t sequence_done = AdcV2Regs::Isr::eos;
    static constexpr uint32_t overrun = AdcV2Regs::Isr::ovr;
    static constexpr uint32_t watchdog1 = AdcV2Regs::Isr::awd1;
    static constexpr uint32_t watchdog2 = AdcV2Regs::Isr::awd2;
    static constexpr uint32_t watchdog3 = AdcV2Regs::Isr::awd3;
    static constexpr uint32_t calibrated = AdcV2Regs::Isr::eocal;
    static constexpr uint32_t channels_ready = AdcV2Regs::Isr::ccrdy;
    static constexpr uint32_t all = AdcV2Regs::Isr::reg.defined();
};
static_assert(AdcV2Regs::Ier::reg.defined() == AdcFlag::all, "15.12.2: an enable sits at its flag's position");

// =============================================================================
// What the driver asks of the chip
// =============================================================================

/**
 * The part of a chip's table this driver reads beside StChip (st/chip.hpp):
 * where the one converter is, its triggers, its asynchronous clock, its
 * internal inputs and the data sheet's figures.
 */
template <typename C>
concept AdcV2Chip =
    StChip<C> && requires(bool on, uint8_t ch, typename C::Trigger t, typename C::AsyncSource s,
                          typename C::Input in, uint32_t hz) {
        /// The converter: is it there, its registers, its interrupt line, its
        /// DMA request, how many channels its registers number, and which of
        /// those are pads.
        { C::present() } -> std::same_as<bool>;
        { C::regs() } -> std::same_as<AdcV2Regs::Block<typename C::Word>&>;
        { C::irq() } -> std::same_as<typename C::Irq>;
        { C::dma_request } -> std::convertible_to<uint8_t>;
        { C::channels } -> std::convertible_to<uint8_t>;
        { C::channel_external(ch) } -> std::same_as<bool>;
        /// Its clock gate and its reset pulse.
        C::bus_clock(on);
        { C::bus_clock() } -> std::same_as<bool>;
        C::reset();
        /// A trigger's code in EXTSEL, 0xFF where the part has not the timer
        /// it comes from. The default is only what a configuration holds until
        /// a program names another.
        { C::trigger_code(t) } -> std::convertible_to<uint8_t>;
        { C::trigger_default } -> std::convertible_to<typename C::Trigger>;
        /// The asynchronous clock: the RCC's selector, whether a source runs
        /// now, whether one is the core's own clock, and its rate - from the
        /// core's, or the one the program stated where the table cannot know.
        { C::async_default } -> std::convertible_to<typename C::AsyncSource>;
        { C::async_known(s) } -> std::same_as<bool>;
        { C::async_running(s) } -> std::same_as<bool>;
        { C::async_is_core(s) } -> std::same_as<bool>;
        { C::async_hz(s, hz, hz) } -> std::same_as<uint32_t>;
        C::async_select(s);
        { C::async_selected() } -> std::same_as<typename C::AsyncSource>;
        /// Whether PCLK undivided has the duty cycle the converter wants: the
        /// AHB's and the APB's prescalers in bypass (15.3.5).
        { C::pclk_duty_ok() } -> std::same_as<bool>;
        /// The data sheet's range of the converter's clock, and the longest its
        /// regulator takes to start.
        { C::min_hz } -> std::convertible_to<uint32_t>;
        { C::max_hz } -> std::convertible_to<uint32_t>;
        { C::regulator_us } -> std::convertible_to<uint32_t>;
        /// The internal inputs' channels, 0xFF where the part lacks one.
        { C::input_channel(in) } -> std::convertible_to<uint8_t>;
        /// The factory's measurements (AdcFactory of the family), 0 where a
        /// word is blank.
        { C::Factory::vrefint_cal() } -> std::convertible_to<uint16_t>;
        { C::Factory::ts_cal1() } -> std::convertible_to<uint16_t>;
        { C::Factory::ts_cal2() } -> std::convertible_to<uint16_t>;
        { C::Factory::characterization_mv } -> std::convertible_to<uint16_t>;
        { C::Factory::ts_cal1_celsius } -> std::convertible_to<int16_t>;
        { C::Factory::ts_cal2_celsius } -> std::convertible_to<int16_t>;
    };

// =============================================================================
// The configuration
// =============================================================================

/// A program's AdcConfig, one value for the whole converter. The defaults are
/// one 12-bit conversion when the program asks for it. adc_config_valid() is
/// the arithmetic the chapter asks of a combination.
template <typename C>
struct AdcV2Config {
    AdcClockMode clock_mode = AdcClockMode::pclk_div2;          ///< CKMODE
    typename C::AsyncSource async_source = C::async_default;    ///< the RCC's selector, `async` only
    AdcPresc prescaler = AdcPresc::div1;                        ///< PRESC, `async` only

    AdcRes resolution = AdcRes::bits12;
    bool left_aligned = false;                                  ///< ALIGN; refused while oversampling

    /// The two sampling times, and which channels take the second: bit k of
    /// `sample2_channels` is SMPSELk.
    AdcSampleTime sample1 = AdcSampleTime::cycles1_5;
    AdcSampleTime sample2 = AdcSampleTime::cycles160_5;
    uint32_t sample2_channels = 0;

    bool ordered_sequence = false;                              ///< CHSELRMOD: the list of eight, else a bit a channel
    AdcScanDir scan = AdcScanDir::forward;                      ///< SCANDIR, of the bit-a-channel sequence

    bool continuous = false;                                    ///< CONT
    bool discontinuous = false;                                 ///< DISCEN: one conversion a trigger; not with CONT
    bool wait = false;                                          ///< WAIT: a conversion waits until the last result is read
    bool auto_off = false;                                      ///< AUTOFF: powered down between conversions
    bool overrun_overwrite = false;                             ///< OVRMOD: the newest result stays, else the oldest

    bool dma = false;                                           ///< DMAEN: a request a result
    bool dma_circular = false;                                  ///< DMACFG: for ever, else until the channel's last transfer

    typename C::Trigger trigger = C::trigger_default;           ///< EXTSEL, read only when the edge is not none
    AdcEdge trigger_edge = AdcEdge::none;                       ///< EXTEN
    /// LFTRIG: for conversions further apart than the data sheet's tIDLE,
    /// 100 us; each then starts one ADC cycle later.
    bool low_frequency_trigger = false;

    bool oversampling = false;                                  ///< OVSE
    AdcOversampling oversampling_ratio = AdcOversampling::x2;   ///< OVSR
    uint8_t oversampling_shift = 0;                             ///< OVSS, 0..8
    /// TOVS: a trigger for each conversion summed, not for each sum. DISCEN
    /// then counts as set (15.8.3), so not with CONT.
    bool triggered_oversampling = false;
};

/// The largest value the configuration delivers: the full scale less one,
/// times the ratio, shifted, rounded to the nearest.
template <typename C>
constexpr uint32_t adc_result_max(const AdcV2Config<C>& c) {
    const uint32_t one = adc_sample_steps(c.resolution) - 1u;
    if (!c.oversampling) {
        return one;
    }
    const uint32_t half = c.oversampling_shift == 0u ? 0u : 1u << (c.oversampling_shift - 1u);
    return (one * adc_oversampling_ratio(c.oversampling_ratio) + half) >> c.oversampling_shift;
}

/// util/analog.hpp's `steps` for what result() returns as configured, right
/// aligned: one conversion's full scale, times the oversampler's ratio,
/// shifted.
template <typename C>
constexpr uint32_t adc_result_steps(const AdcV2Config<C>& c) {
    const uint32_t one = adc_sample_steps(c.resolution);
    return c.oversampling ? (one * adc_oversampling_ratio(c.oversampling_ratio)) >> c.oversampling_shift : one;
}

/// Everything the chapter refuses, and nothing it does not.
template <typename C>
constexpr bool adc_config_valid(const AdcV2Config<C>& c) {
    if (static_cast<uint8_t>(c.clock_mode) > 3u || adc_presc_divisor(c.prescaler) == 0u ||
        !C::async_known(c.async_source) || static_cast<uint8_t>(c.resolution) > 3u ||
        static_cast<uint8_t>(c.sample1) > 7u || static_cast<uint8_t>(c.sample2) > 7u ||
        static_cast<uint8_t>(c.trigger_edge) > 3u || static_cast<uint8_t>(c.oversampling_ratio) > 7u ||
        c.oversampling_shift > 8u) {
        return false;   // a code the register reserves
    }
    if ((c.sample2_channels >> C::channels) != 0u) {
        return false;   // a channel the converter does not number
    }
    if (c.trigger_edge != AdcEdge::none && C::trigger_code(c.trigger) == 0xFFu) {
        return false;   // a timer this part lacks: the converter would wait for ever
    }
    if (c.continuous && (c.discontinuous || c.triggered_oversampling)) {
        return false;   // "forbidden to set both bits DISCEN = 1 and CONT = 1" (15.4.1); TOVS counts as DISCEN
    }
    if (c.dma_circular && !c.dma) {
        return false;
    }
    if (!c.oversampling) {
        return !c.triggered_oversampling;
    }
    if (c.left_aligned) {
        return false;   // ALIGN is ignored while oversampling (15.8.1)
    }
    return adc_result_max(c) <= 0xFFFFu;   // 15.12.5: "mandatory to use OVSS" from 32x on
}

/// The sampling time of channel `ch` under this configuration.
template <typename C>
constexpr AdcSampleTime adc_sample_time_of(const AdcV2Config<C>& c, uint8_t ch) {
    return ((c.sample2_channels >> ch) & 1u) != 0u ? c.sample2 : c.sample1;
}

/// One conversion of channel `ch` in half ADC cycles, sampling plus tSAR
/// (15.3.13), the oversampler's repetitions not counted. ES0548 2.6.4 adds
/// one cycle to a single conversion, or to the first of a sequence, sampled
/// for 1.5 or 3.5 cycles; this is the manual's figure, without it.
template <typename C>
constexpr uint32_t adc_conversion_half_cycles(const AdcV2Config<C>& c, uint8_t ch) {
    return static_cast<uint32_t>(adc_sample_half_cycles(adc_sample_time_of(c, ch))) +
           adc_sar_half_cycles(c.resolution);
}

/// The converter's clock under this configuration: PCLK at `pclk_hz`, and
/// `async_hz` for an asynchronous source whose rate the chip's table does
/// not know. 0 for a reserved code.
template <typename C>
constexpr uint32_t adc_clock_hz(uint32_t pclk_hz, uint32_t async_hz, const AdcV2Config<C>& c) {
    switch (c.clock_mode) {
        case AdcClockMode::pclk_div1: return pclk_hz;
        case AdcClockMode::pclk_div2: return pclk_hz / 2u;
        case AdcClockMode::pclk_div4: return pclk_hz / 4u;
        case AdcClockMode::async: {
            const uint16_t d = adc_presc_divisor(c.prescaler);
            return d == 0u ? 0u : C::async_hz(c.async_source, pclk_hz, async_hz) / d;
        }
        default: return 0;
    }
}

// =============================================================================
// A pad on a channel
// =============================================================================

/**
 * AdcV2In<C, P, ch>, a program's AnalogIn<P, ch>: pad P handed to channel
 * ch. Which channel a pad is comes from the part's data sheet, the caller
 * states it and nothing checks it: a wrong number reads another pad. A
 * channel no pad is on does not compile, nor does a pad bonded nowhere in
 * the build's package. claim() puts the pad in analog mode - its digital
 * input off, so that a select is the channel's write alone.
 */
template <typename C, class P, uint8_t ch>
struct AdcV2In {
    static_assert(ch < C::channels, "brio AnalogIn: no such ADC channel on this device");
    static_assert(ch >= C::channels || C::channel_external(ch),
                  "brio AnalogIn: this channel is an internal source's (AdcInput), no pad is on it");
    using pin = P;
    static constexpr uint8_t channel = ch;
    static void claim() { P::analog(); }
    static void release() { P::analog(); }
};

// =============================================================================
// The converter
// =============================================================================

/// A program's Adc.
template <AdcV2Chip C>
class AdcV2 {
    static_assert(C::present(), "brio Adc: this device declares no ADC");

    using Isr = AdcV2Regs::Isr;
    using Cr = AdcV2Regs::Cr;
    using Cfgr1 = AdcV2Regs::Cfgr1;
    using Cfgr2 = AdcV2Regs::Cfgr2;
    using Smpr = AdcV2Regs::Smpr;
    using Ccr = AdcV2Regs::Ccr;
    using Calfact = AdcV2Regs::Calfact;
    using List = AdcV2Regs::ChselrList;

public:
    AdcV2() = delete;

    using Regs = AdcV2Regs::Block<typename C::Word>;
    using Config = AdcV2Config<C>;
    using Input = typename C::Input;
    using AsyncSource = typename C::AsyncSource;
    using Factory = typename C::Factory;

    /// The channels the registers number, internal ones among them.
    static constexpr uint8_t channels = C::channels;
    static constexpr typename C::Irq irq() { return C::irq(); }
    [[gnu::always_inline]] static Regs& regs() { return C::regs(); }

    /// The converter's DMA request, and the data register an engine reads.
    static constexpr uint8_t dma_request = C::dma_request;
    /// The internal inputs' channels, 0xFF where the part has not the input.
    static constexpr uint8_t temperature_channel = C::input_channel(Input::temperature);
    static constexpr uint8_t vrefint_channel = C::input_channel(Input::vrefint);
    static constexpr uint8_t vbat_channel = C::input_channel(Input::vbat);
    static auto* data_address() { return &regs().DR; }

    // ---- the gate and the clock ----------------------------------------------------

    static void bus_clock(bool on) { C::bus_clock(on); }
    static bool bus_clock() { return C::bus_clock(); }
    /// The RCC's reset pulse: every register back to its reset value, the
    /// regulator off, the calibration lost, no channel selected.
    static void reset() {
        C::reset();
        selected_ = 0u;
    }

    /// The RCC's selector of the asynchronous clock. configure() writes it
    /// with the configuration's source; alone it is for a converter that is
    /// disabled.
    static void async_source(AsyncSource s) { C::async_select(s); }
    static AsyncSource async_source() { return C::async_selected(); }

    /// Whether PCLK undivided is fit for the converter now: 15.3.5 asks for
    /// the AHB's and the APB's prescalers in bypass.
    static bool clock_ok() { return C::pclk_duty_ok(); }

    /// CKMODE as the register holds it: the configuration's, or the larger
    /// division commit() moved it to.
    static AdcClockMode clock_mode() { return static_cast<AdcClockMode>(Cfgr2::ckmode.in(regs().CFGR2)); }

    /// The converter's clock now, from PCLK's rate (or `async_hz` for a
    /// source whose rate the chip's table does not know), through the division
    /// in force.
    static uint32_t adc_hz(uint32_t pclk_hz, uint32_t async_hz = 16'000'000u) {
        Config c = cfg_;
        c.clock_mode = clock_mode();
        return adc_clock_hz(pclk_hz, async_hz, c);
    }

    // ---- power and calibration (fact 1) ---------------------------------------------

    static bool enabled() { return (regs().CR & Cr::aden) != 0u; }
    static bool regulator() { return (regs().CR & Cr::advregen) != 0u; }

    /// Raise the regulator and wait its start-up, the data sheet's longest -
    /// a busy wait on SysTick, which must be counting. True at once where it
    /// is up; false on a delay that cannot run.
    template <typename Clock>
    static bool regulator_on(Clock) {
        if (regulator()) {
            return true;
        }
        regs().CR = Cr::advregen;
        return (C::template delay_bound<Clock>)(C::regulator_us, true);
    }

    /// Drop it, before a low-power mode (15.3.2); the calibration survives.
    /// False on a converter that is not disabled.
    static bool regulator_off() {
        if (!idle_and_off()) {
            return false;
        }
        regs().CR = 0u;
        return true;
    }

    /// The self-calibration (15.3.3), 82 ADC cycles, waited for, at most
    /// `spins` reads. The factor it leaves in ADC_CALFACT is less one: once
    /// the converter is enabled, set_calibration(calibration() + 1) gives it
    /// back, as init() does. False with the converter enabled, its regulator
    /// off, AUTOFF or DMAEN set (the procedure's four conditions), or a
    /// calibration that never ends.
    static bool calibrate(uint32_t spins = 0x100000u) {
        Regs& r = regs();
        if (!idle_and_off() || !regulator() || (r.CFGR1 & (Cfgr1::autoff | Cfgr1::dmaen)) != 0u) {
            return false;
        }
        r.CR = Cr::advregen | Cr::adcal;
        for (uint32_t i = 0; i < spins; ++i) {
            if ((r.CR & Cr::adcal) == 0u) {
                return true;
            }
        }
        return false;
    }

    /// ADC_CALFACT, seven bits.
    static uint8_t calibration() { return static_cast<uint8_t>(regs().CALFACT & Calfact::calfact); }
    /// Write a factor: legal with the converter ENABLED and idle, injected
    /// into the analog part at the next conversion. How a saved one comes back
    /// without a new sweep. False otherwise, or past 7 bits.
    static bool set_calibration(uint8_t factor) {
        if (!enabled() || converting() || factor > 0x7Fu) {
            return false;
        }
        regs().CALFACT = factor;
        return true;
    }

    /// The enable handshake (15.3.4): ADRDY cleared, ADEN set - again while
    /// it reads clear, a store the converter did not take being lost - until
    /// ADRDY, at most `spins` reads. In auto-off "the ADRDY flag is not set"
    /// and ADEN alone is waited for: there the program lets ten ADC cycles
    /// pass before a disable() (15.3.4's note). False with the regulator off
    /// or a flag that never rises; true at once on a converter found enabled.
    /// Call it with the ready interrupt off: the handler would take the flag
    /// this waits for.
    static bool enable(uint32_t spins = 0x100000u) {
        Regs& r = regs();
        if (enabled()) {
            return true;
        }
        if (!regulator()) {
            return false;
        }
        const bool automatic = (r.CFGR1 & Cfgr1::autoff) != 0u;
        r.ISR = Isr::adrdy;
        for (uint32_t i = 0; i < spins; ++i) {
            if ((r.CR & Cr::aden) == 0u) {
                r.CR = Cr::advregen | Cr::aden;
            } else if (automatic) {
                return true;
            }
            if ((r.ISR & Isr::adrdy) != 0u) {
                return true;
            }
        }
        return false;
    }

    /// Stop a conversion under way (stop()), then ADDIS and wait for ADEN to
    /// fall (15.3.4's procedure), each wait at most `spins` reads. True on a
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
                r.ISR = Isr::adrdy;
                return true;
            }
        }
        return false;
    }

    // ---- configuration (fact 2) -----------------------------------------------------

    static constexpr bool config_valid(const Config& c) { return adc_config_valid(c); }

    /**
     * The whole configuration, on a DISABLED converter: the RCC's selector
     * (where the clock is the asynchronous one), PRESC, CFGR2, SMPR and
     * CFGR1, whose watchdog fields are kept. False, nothing written, on a
     * converter that is not disabled, for a configuration config_valid()
     * refuses, or for a clock init() would refuse at the rate the core runs at
     * now. Where the sequence's face or its direction changes the channels
     * must be acknowledged (fact 3), and false is also the answer where CCRDY
     * does not rise within `spins` reads; what CHSELR held is then read the
     * new way, so the program selects its channels again.
     */
    static bool configure(const Config& c, uint32_t spins = 0x10000u) {
        if (!config_valid(c) || !idle_and_off() || (core_hz_ != 0u && !clock_fits(c, core_hz_, async_hz_))) {
            return false;
        }
        write_clock(c);
        Regs& r = regs();
        r.CFGR2 = cfgr2_word(c);
        r.SMPR = smpr_word(c);
        constexpr uint32_t awd = Cfgr1::awd1ch | Cfgr1::awd1en | Cfgr1::awd1sgl;
        constexpr uint32_t reading = Cfgr1::chselrmod | Cfgr1::scandir;
        const uint32_t before = r.CFGR1;
        const uint32_t word = (before & awd) | cfgr1_word(c);
        cfg_ = c;
        if (((before ^ word) & reading) == 0u) {
            r.CFGR1 = word;
            return true;
        }
        r.ISR = Isr::ccrdy;
        r.CFGR1 = word;
        return channels_taken(spins);
    }
    static const Config& config() { return cfg_; }

    /**
     * The whole bring-up, once, from setup: the gate, a reset pulse, the
     * clock, the regulator and its start-up, the calibration, the
     * configuration, the enable handshake, and the calibration's factor plus
     * one written back. False at the first step that fails, or for a clock
     * the data sheet does not give the converter, PCLK undivided behind a
     * divided bus (15.3.5), or an asynchronous source that does not run;
     * nothing is said about which.
     *
     * `async_hz` is the rate of an asynchronous source the chip's table
     * does not know, the caller's to state. It spends real microseconds: the
     * regulator's, the calibration's 82 ADC cycles, the enable, each bounded.
     * The reset pulse takes the internal sources' switches with it: vrefint(),
     * temperature() and vbat() come after.
     */
    template <typename Clock>
    static bool init(Clock clock, const Config& c, uint32_t async_hz = 16'000'000u) {
        static_assert(clock_follows<Clock, AdcV2>(),
                      "brio Adc: initialized with a DynamicClock that does not list "
                      "it among its Users - its clock division would not follow");
        const uint32_t hz = clock_hz(clock);
        if (!config_valid(c) || !clock_fits(c, hz, async_hz)) {
            return false;
        }
        bus_clock(true);
        reset();
        core_hz_ = hz;
        async_hz_ = async_hz;
        // The clock first: the calibration runs on it, and out of reset
        // CKMODE is the asynchronous source undivided.
        write_clock(c);
        regs().CFGR2 = cfgr2_word(c);
        if (!regulator_on(clock) || !calibrate() || !configure(c) || !enable()) {
            return false;
        }
        const uint8_t factor = calibration();
        return set_calibration(factor < 0x7Fu ? static_cast<uint8_t>(factor + 1u) : factor);   // 15.3.3, step 4
    }

    /// Put the converter away: a conversion under way stopped, the interrupts
    /// off, the converter disabled, the internal sources and the regulator
    /// off, the gate closed. A DMA request left standing goes with the reset
    /// init() starts from. If a stop does not end within its bound nothing
    /// more is written and the answer is false.
    static bool release() {
        if (!disable()) {
            return false;
        }
        Regs& r = regs();
        r.IER = 0u;
        r.CCR = r.CCR & ~(Ccr::vrefen | Ccr::tsen | Ccr::vbaten);
        r.CR = 0u;
        bus_clock(false);
        core_hz_ = 0u;
        return true;
    }

    // ---- a clock that changes (util/clock.hpp's ClockUser) ----------------------------

    /// The division of PCLK a configuration's mode becomes at `pclk_hz`: its
    /// own while the converter stays under the ceiling, the next larger one
    /// otherwise - a function of the two alone, so that a rate walked down and
    /// back up lands on the same mode.
    static constexpr AdcClockMode effective_clock_mode(AdcClockMode m, uint32_t pclk_hz) {
        if (m == AdcClockMode::pclk_div1 && pclk_hz > C::max_hz) {
            m = AdcClockMode::pclk_div2;
        }
        if (m == AdcClockMode::pclk_div2 && pclk_hz / 2u > C::max_hz) {
            m = AdcClockMode::pclk_div4;
        }
        return m;
    }

    /**
     * commit(): PCLK runs at `hz` now. The converter's clock is kept under
     * the ceiling: the configuration's own division while it fits, else the
     * next that does, written the only way CKMODE can be, with the converter
     * disabled, and the enable put back if it was on - bounded waits of some
     * ADC cycles, the ones the register forces. Nothing to do in the
     * asynchronous mode. The calibration is not redone: 15.3.3 ties the
     * offset to the supply and the temperature. The conversion time in seconds
     * follows the clock.
     *
     * prepare(): busy while ADSTART is up - a sequence, a stream, a converter
     * armed for a trigger is its owner's to stop first; `cannot` where the
     * converter's clock follows the core's and would be outside its limits at
     * `hz`: under the floor, or over the ceiling through the fixed divider of
     * the asynchronous road. A program that wants such a rate calls release()
     * first. serves() cannot know a configuration and answers true.
     */
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t hz) {
        if (core_hz_ != 0u && (cfg_.clock_mode != AdcClockMode::async || C::async_is_core(cfg_.async_source))) {
            Config c = cfg_;
            c.clock_mode = effective_clock_mode(cfg_.clock_mode, hz);
            const uint32_t f = adc_clock_hz(hz, async_hz_, c);
            if (f < C::min_hz || f > C::max_hz) {
                return ClockReady::cannot;
            }
        }
        return converting() ? ClockReady::busy : ClockReady::ready;
    }
    static void commit(uint32_t hz) {
        if (core_hz_ != 0u) {
            core_hz_ = hz;
        }
        const AdcClockMode m = effective_clock_mode(cfg_.clock_mode, hz);
        if (m == AdcClockMode::async || m == clock_mode()) {
            return;
        }
        const bool was_enabled = enabled();
        if (!disable()) {
            return;
        }
        regs().CFGR2 = (regs().CFGR2 & ~Cfgr2::ckmode) | Cfgr2::ckmode.of(static_cast<uint32_t>(m));
        if (was_enabled) {
            (void)enable();
        }
    }

    // ---- the internal sources (15.9, 15.10) --------------------------------------------

    /// Each source's switch. A source takes the data sheet's start-up time
    /// after it, and wants its minimum sampling time; the family's page has
    /// both. Off before a low-power mode, and the battery's divider whenever
    /// it is not being read: it loads the battery. False, nothing written,
    /// while a conversion is under way.
    static bool vrefint(bool on) { return ccr_switch(Ccr::vrefen, on); }
    static bool vrefint() { return (regs().CCR & Ccr::vrefen) != 0u; }
    static bool temperature(bool on) { return ccr_switch(Ccr::tsen, on); }
    static bool temperature() { return (regs().CCR & Ccr::tsen) != 0u; }
    static bool vbat(bool on) { return ccr_switch(Ccr::vbaten, on); }
    static bool vbat() { return (regs().CCR & Ccr::vbaten) != 0u; }

    // ---- the channels (fact 3) ------------------------------------------------------------

    /// The channel number of an input, what selected() reports.
    template <class P, uint8_t ch>
    static constexpr uint8_t input_code(AdcV2In<C, P, ch>) { return ch; }
    static constexpr uint8_t input_code(Input in) { return C::input_channel(in); }

    /// The sampler's claim of an input, once: the pad in analog mode.
    template <class P, uint8_t ch>
    static void claim(AdcV2In<C, P, ch> in) { decltype(in)::claim(); }
    static void claim(Input) {}

    /// Select one input as the whole sequence, for a single conversion or the
    /// sampler's walk. A sequence under way, or armed for a trigger, is
    /// stopped first and started again after, both waits bounded: under a
    /// hardware pace one trigger may go unanswered and no result is labelled
    /// with the wrong input. void, as util/analog_sampler.hpp wants;
    /// select_sync() answers.
    template <class P, uint8_t ch>
    static void select(AdcV2In<C, P, ch>) { (void)select_channel(ch); }
    static void select(Input in) { (void)select_channel(input_code(in)); }
    template <typename In>
    static bool select_sync(In in, uint32_t spins = 0x10000u) { return select_channel(input_code(in), spins); }

    /// The channel-number form, on either face of the sequencer. False for a
    /// channel the converter does not number (past 14, for the list), a stop
    /// that does not end, or a CCRDY that does not rise within `spins`.
    static bool select_channel(uint8_t ch, uint32_t spins = 0x10000u) {
        if (cfg_.ordered_sequence) {
            return sequence_ordered(&ch, 1, spins);
        }
        return ch < channels && write_channels(1u << ch, spins);
    }

    /// The bit-a-channel sequence: `mask`'s channels, scanned from the lowest
    /// or, with `scan` backward, from the highest. One under way is stopped
    /// and started again, as select()'s. False on a converter configured for
    /// the list, for an empty mask or one past the last channel, and as
    /// select_channel().
    static bool sequence(uint32_t mask, uint32_t spins = 0x10000u) {
        if (cfg_.ordered_sequence || mask == 0u || (mask >> channels) != 0u) {
            return false;
        }
        return write_channels(mask, spins);
    }

    /// The list: `count` channels, 1 to 8, each 0 to 14, converted in the
    /// order given; it is read during the call and not kept. False on a
    /// converter not configured for it (`ordered_sequence`), for a count or a
    /// channel outside those, and as select_channel().
    static bool sequence_ordered(const uint8_t* order, uint8_t count, uint32_t spins = 0x10000u) {
        if (!cfg_.ordered_sequence || order == nullptr || count == 0u || count > List::slots) {
            return false;
        }
        uint32_t word = 0xFFFF'FFFFu;   // the end of the list in every place
        for (uint8_t i = 0; i < count; ++i) {
            if (order[i] >= List::end) {
                return false;
            }
            word ^= (List::end ^ order[i]) << (4u * i);
        }
        return write_channels(word, spins);
    }

    /// CHSELR as it stands: the mask, or the packed list.
    static uint32_t selection() { return regs().CHSELR; }

    /// The channel a single-channel selection converts, what the sampler
    /// labels a result with. No register reports a result's channel: this is
    /// the driver's memory of the last selection, the first channel of a
    /// longer sequence, whose results a program labels by their order.
    static uint8_t selected() { return selected_; }

    // ---- conversions ------------------------------------------------------------------------

    /// ADSTART: a conversion under way, or the converter armed for a trigger.
    static bool converting() { return (regs().CR & Cr::adstart) != 0u; }

    /// ADSTART: a software-triggered sequence starts now, a hardware-triggered
    /// one at its next edge (15.3.12). What an earlier one left unread is
    /// thrown away first, discard(): a datum left behind would be handed out
    /// as this sequence's, or become its overrun (fact 5). Three stores and
    /// loads. The command bits written as 0 do nothing, the regulator is kept.
    ///
    /// With the DMA requests on nothing is thrown away: the reader is the
    /// DMA, and a datum taken from under it would shift the buffer. An
    /// overrun is left standing too, and blocks the requests until the program
    /// clears it (15.5.5).
    [[gnu::always_inline]] static void start() {
        if (!cfg_.dma) {
            discard();
        }
        regs().CR = Cr::advregen | Cr::adstart;
    }

    /// Throw away an unread result, and EOC and OVR with it.
    [[gnu::always_inline]] static void discard() {
        touch(regs().DR);
        regs().ISR = Isr::ovr;
    }

    /// ADSTP (15.3.14): the conversion under way aborted, its result
    /// discarded, the sequence back to its first channel. Waits for ADSTART
    /// to fall, at most `spins` reads. True at once with none under way.
    static bool stop(uint32_t spins = 0x100000u) {
        Regs& r = regs();
        if (!converting()) {
            return true;
        }
        r.CR = Cr::advregen | Cr::adstp;
        for (uint32_t i = 0; i < spins; ++i) {
            if (!converting()) {
                return true;
            }
        }
        return false;
    }

    static bool ready() { return (regs().ISR & Isr::eoc) != 0u; }
    static bool sequence_done() { return (regs().ISR & Isr::eos) != 0u; }
    static bool overrun() { return (regs().ISR & Isr::ovr) != 0u; }

    /// ADC_DR, one load, which also clears EOC. A load in the bus cycle in
    /// which a new result lands loses one of the two and may leave OVR low
    /// (ES0548 2.6.1): read well inside one conversion's time.
    static uint16_t result() { return static_cast<uint16_t>(regs().DR); }

    /// One conversion, started and polled for, at most `spins` looks: the next
    /// of the sequence in discontinuous mode, else its first. The others of a
    /// longer sequence go on after the return; one still under way at the call,
    /// that or another, is stopped, and its results are lost. In continuous
    /// mode a converter already running is not stopped: the answer is the next
    /// result to come, whichever channel's. Not with the DMA on, whose datum it
    /// would take. False on a timeout, the converter disabled, or one that
    /// waits for more than this start: a hardware trigger, a trigger a summed
    /// conversion (triggered_oversampling). The slowest conversions the driver accepts,
    /// 256 of 173 cycles at 0.14 MHz, take 316 ms, longer than the default
    /// bound's million looks at 64 MHz: `spins` is the program's to choose
    /// there.
    static bool read(uint16_t& out, uint32_t spins = 0x100000u) {
        const uint32_t cr = regs().CR;
        if ((cr & Cr::aden) == 0u || cfg_.trigger_edge != AdcEdge::none || cfg_.triggered_oversampling) {
            return false;
        }
        if ((cr & Cr::adstart) != 0u && !cfg_.continuous && !cfg_.discontinuous) {
            discard();   // and stop() looks at ADSTART again: a sequence that ended meanwhile is not aborted
            if (!stop(spins)) {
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

    /// util/analog.hpp's `steps` for result() as configured (fact 6).
    static uint32_t result_steps() { return adc_result_steps(cfg_); }
    static uint32_t sample_steps() { return adc_sample_steps(cfg_.resolution); }
    /// Channel ch's conversion in half ADC cycles as configured.
    static uint32_t conversion_half_cycles(uint8_t ch) { return adc_conversion_half_cycles(cfg_, ch); }

    // ---- the arithmetic of the factory's words (15.9) ------------------------------------------

    /// VREF+ (VDDA where the board or the package ties them) in millivolts
    /// from a VREFINT conversion: the supply of the factory's measurement
    /// times VREFINT_CAL over the datum, the datum brought to 12 bits from
    /// what result() returns as configured. 0 where the factory's word is
    /// blank or the datum is 0.
    static uint16_t vdda_mv(uint16_t vrefint_data) {
        const uint32_t cal = Factory::vrefint_cal();
        const uint32_t d12 = scale_to_12(vrefint_data);
        if (cal == 0u || d12 == 0u) {
            return 0;
        }
        return static_cast<uint16_t>((static_cast<uint32_t>(Factory::characterization_mv) * cal + d12 / 2u) / d12);
    }

    /// The junction temperature in hundredths of a degree from a conversion
    /// of the sensor and the VDDA it was taken at, through TS_CAL1 and
    /// TS_CAL2. The factory measured at its own supply, so the datum is
    /// brought to it first, the step 15.9's formula leaves to the reader.
    /// INT32_MIN where a word is blank.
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

    // ---- the analog watchdogs (15.7) -------------------------------------------------------------

    /**
     * Watchdog 1: a window of 12-bit thresholds over every channel converted,
     * or over one (`single`, `channel`). On a DISABLED converter: its channel
     * is in CFGR1. The comparison is on the datum before alignment, left
     * aligned to 12 bits: at a lower resolution the thresholds' low bits must
     * be zero (table 77), and oversampled it is on the top 12 bits of the 16
     * (15.8.2). On one channel it misses one that is not the first of its
     * sequence (ES0548 2.6.3): make it the first, or use watchdog 2 or 3.
     * configure() keeps it. False otherwise, nothing written.
     */
    static bool watchdog1(uint16_t low, uint16_t high, bool single, uint8_t channel = 0) {
        if (!idle_and_off() || !thresholds_ok(low, high) || (single && channel >= channels)) {
            return false;
        }
        Regs& r = regs();
        r.AWD1TR = thresholds(low, high);
        r.CFGR1 = (r.CFGR1 & ~(Cfgr1::awd1sgl | Cfgr1::awd1ch)) | Cfgr1::awd1en |
                  (single ? Cfgr1::awd1sgl | Cfgr1::awd1ch.of(channel) : 0u);
        return true;
    }
    static bool watchdog1_off() {
        if (!idle_and_off()) {
            return false;
        }
        regs().CFGR1 = regs().CFGR1 & ~(Cfgr1::awd1en | Cfgr1::awd1sgl | Cfgr1::awd1ch);
        return true;
    }

    /// Watchdogs 2 and 3: a mask of channels each, which is also the enable -
    /// zero turns one off (15.7.2) - and the same thresholds. On a DISABLED
    /// converter. False otherwise, nothing written.
    static bool watchdog2(uint32_t channel_mask, uint16_t low, uint16_t high) {
        return watchdog_23(false, channel_mask, low, high);
    }
    static bool watchdog3(uint32_t channel_mask, uint16_t low, uint16_t high) {
        return watchdog_23(true, channel_mask, low, high);
    }
    static uint32_t watchdog2_channels() { return regs().AWD2CR; }
    static uint32_t watchdog3_channels() { return regs().AWD3CR; }

    /// The thresholds alone, live: 15.7.4 masks the comparison of the
    /// conversion under way, and the new window holds from the next. One
    /// store. False for a watchdog outside 1..3 or thresholds the verbs above
    /// refuse.
    static bool watchdog_thresholds(uint8_t watchdog, uint16_t low, uint16_t high) {
        if (!thresholds_ok(low, high)) {
            return false;
        }
        Regs& r = regs();
        switch (watchdog) {
            case 1: r.AWD1TR = thresholds(low, high); return true;
            case 2: r.AWD2TR = thresholds(low, high); return true;
            case 3: r.AWD3TR = thresholds(low, high); return true;
            default: return false;
        }
    }

    // ---- flags, interrupts, the vector body ---------------------------------------------------------

    static uint32_t flags() { return regs().ISR; }
    static bool flag(uint32_t mask) { return (regs().ISR & mask) != 0u; }
    /// ADC_ISR is write-one-to-clear (15.12.1).
    static void clear_flags(uint32_t mask) { regs().ISR = mask & AdcFlag::all; }
    /// ADC_IER, a read-modify-write: one context at a time, and with no
    /// conversion under way (15.12.2), which is not checked.
    static void interrupts(uint32_t mask, bool on) {
        regs().IER = on ? (regs().IER | (mask & AdcFlag::all)) : (regs().IER & ~mask);
    }
    static uint32_t interrupts() { return regs().IER; }

    /// The body of the converter's vector: the armed flags it finds, cleared
    /// and handed back, 0 where none stood (the line may be shared) - two
    /// loads and one store. EOC alone it leaves up: the handler's read of
    /// ADC_DR, result(), clears it, so that a result not yet read is still an
    /// overrun, and in wait mode still holds the next conversion.
    ///
    /// With the DMA requests on it leaves OVR up as well, stops the converter
    /// and lowers the overrun's enable. "The DMA transfer requests are blocked
    /// until the software clears the OVR bit" (15.5.5): cleared here, they
    /// would go on with a datum missing, and every sample after it would stand
    /// under another channel. So the buffer keeps what is good and overrun()
    /// stays true, until the program starts the stream again: stop() and the
    /// engine's, discard(), interrupts(AdcFlag::overrun, true), the two starts.
    /// That one entry waits for the stop, a few ADC clock cycles.
    [[gnu::always_inline]] static uint32_t isr() {
        Regs& r = regs();
        const uint32_t hit = r.ISR & r.IER;
        if (hit != 0u) {
            uint32_t done = hit & ~Isr::eoc;
            if ((hit & Isr::ovr) != 0u && cfg_.dma) [[unlikely]] {
                end_stream();
                done &= ~Isr::ovr;
            }
            r.ISR = done;
        }
        return hit;
    }

private:
    /// The converter stopped, and then OVRIE lowered, which 15.12.2 allows
    /// "only when ADSTART bit is cleared". Lowered even if the stop does not end:
    /// OVR stays up, and the line with it. stop()'s steps, written out: a call
    /// would have every entry of isr() save the registers for it.
    [[gnu::always_inline]] static void end_stream() {
        Regs& r = regs();
        if (converting()) {
            r.CR = Cr::advregen | Cr::adstp;
            for (uint32_t i = 0; converting() && i < 0x100000u; ++i) {
            }
        }
        r.IER = r.IER & ~AdcV2Regs::Ier::ovrie;
    }

    /// ADEN and every command clear: 15.12's "the ADC is disabled".
    static bool idle_and_off() { return (regs().CR & Cr::commands) == 0u; }

    /// Whether the converter may run on `c`'s clock with the core at
    /// `core_hz`: the rate, the duty cycle, a source that runs.
    static bool clock_fits(const Config& c, uint32_t core_hz, uint32_t async_hz) {
        const uint32_t f = adc_clock_hz(core_hz, async_hz, c);
        if (f < C::min_hz || f > C::max_hz) {
            return false;
        }
        if (c.clock_mode == AdcClockMode::async) {
            return C::async_running(c.async_source);
        }
        return c.clock_mode != AdcClockMode::pclk_div1 || C::pclk_duty_ok();
    }

    /// The asynchronous road: the RCC's selector and the prescaler. CKMODE is
    /// CFGR2's.
    static void write_clock(const Config& c) {
        if (c.clock_mode == AdcClockMode::async) {
            C::async_select(c.async_source);
        }
        regs().CCR = (regs().CCR & ~Ccr::presc) | Ccr::presc.of(static_cast<uint32_t>(c.prescaler));
    }

    static bool ccr_switch(uint32_t mask, bool on) {
        if (converting()) {
            return false;
        }
        regs().CCR = on ? (regs().CCR | mask) : (regs().CCR & ~mask);
        return true;
    }

    /// CCRDY, at most `spins` looks.
    static bool channels_taken(uint32_t spins) {
        for (uint32_t i = 0; i < spins; ++i) {
            if ((regs().ISR & Isr::ccrdy) != 0u) {
                return true;
            }
        }
        return false;
    }

    /// CHSELR and its handshake (fact 3), a sequence under way stopped before
    /// and started after. Without CCRDY it is not started again.
    static bool write_channels(uint32_t word, uint32_t spins) {
        Regs& r = regs();
        const bool running = converting();
        if (running && !stop()) {
            return false;
        }
        r.ISR = Isr::ccrdy;
        r.CHSELR = word;
        selected_ = first_channel(word);
        if (!channels_taken(spins)) {
            return false;
        }
        if (running) {
            start();
        }
        return true;
    }

    /// The channel a CHSELR word converts first.
    static uint8_t first_channel(uint32_t word) {
        if (cfg_.ordered_sequence) {
            return static_cast<uint8_t>(List::sq1.in(word));
        }
        const bool backward = cfg_.scan == AdcScanDir::backward;
        uint8_t first = 0;
        for (uint8_t ch = 0; ch < channels; ++ch) {
            if (((word >> ch) & 1u) != 0u) {
                first = ch;
                if (!backward) {
                    break;
                }
            }
        }
        return first;
    }

    static constexpr uint32_t thresholds(uint16_t low, uint16_t high) {
        return AdcV2Regs::Awd1tr::ht.of(high) | low;   // the three registers are alike
    }
    /// Twelve bits each, and table 77: below 12 bits of resolution the low
    /// ones zero. Oversampled, the resolution is ignored (15.8.2).
    static bool thresholds_ok(uint16_t low, uint16_t high) {
        const uint32_t drop = cfg_.oversampling ? 0u : 2u * static_cast<uint32_t>(cfg_.resolution);
        return low <= 0xFFFu && high <= 0xFFFu && ((low | high) & ((1u << drop) - 1u)) == 0u;
    }

    static bool watchdog_23(bool third, uint32_t mask, uint16_t low, uint16_t high) {
        if (!idle_and_off() || !thresholds_ok(low, high) || (mask >> channels) != 0u) {
            return false;
        }
        Regs& r = regs();
        (third ? r.AWD3TR : r.AWD2TR) = thresholds(low, high);
        (third ? r.AWD3CR : r.AWD2CR) = mask;
        return true;
    }

    /// A datum as configured, brought to the 12-bit scale the factory's words
    /// are in: a left-aligned one shifted down (16-bit aligned, the 6-bit form
    /// byte-aligned, figure 44), a right-aligned one scaled from its full
    /// scale.
    static uint32_t scale_to_12(uint16_t data) {
        if (cfg_.left_aligned) {
            return cfg_.resolution == AdcRes::bits6 ? static_cast<uint32_t>(data) << 4
                                                    : static_cast<uint32_t>(data) >> 4;
        }
        const uint32_t steps = adc_result_steps(cfg_);
        return steps == 4096u ? data : (static_cast<uint32_t>(data) * 4096u + steps / 2u) / steps;
    }

    static constexpr uint32_t cfgr1_word(const Config& c) {
        uint32_t w = Cfgr1::res.of(static_cast<uint32_t>(c.resolution));
        if (c.dma) w |= Cfgr1::dmaen;
        if (c.dma_circular) w |= Cfgr1::dmacfg;
        if (c.scan == AdcScanDir::backward) w |= Cfgr1::scandir;
        if (c.left_aligned) w |= Cfgr1::align;
        if (c.trigger_edge != AdcEdge::none) {
            w |= Cfgr1::extsel.of(C::trigger_code(c.trigger));
            w |= Cfgr1::exten.of(static_cast<uint32_t>(c.trigger_edge));
        }
        if (c.overrun_overwrite) w |= Cfgr1::ovrmod;
        if (c.continuous) w |= Cfgr1::cont;
        if (c.wait) w |= Cfgr1::wait;
        if (c.auto_off) w |= Cfgr1::autoff;
        if (c.discontinuous) w |= Cfgr1::discen;
        if (c.ordered_sequence) w |= Cfgr1::chselrmod;
        return w;
    }

    static constexpr uint32_t cfgr2_word(const Config& c) {
        uint32_t w = Cfgr2::ckmode.of(static_cast<uint32_t>(c.clock_mode));
        if (c.low_frequency_trigger) w |= Cfgr2::lftrig;
        if (c.oversampling) {
            w |= Cfgr2::ovse;
            w |= Cfgr2::ovsr.of(static_cast<uint32_t>(c.oversampling_ratio));
            w |= Cfgr2::ovss.of(static_cast<uint32_t>(c.oversampling_shift));
            if (c.triggered_oversampling) w |= Cfgr2::tovs;
        }
        return w;
    }

    static constexpr uint32_t smpr_word(const Config& c) {
        return Smpr::smp1.of(static_cast<uint32_t>(c.sample1)) | Smpr::smp2.of(static_cast<uint32_t>(c.sample2)) |
               Smpr::smpsel.of(c.sample2_channels);
    }

    inline static Config cfg_{};
    inline static uint32_t core_hz_ = 0;    ///< PCLK's rate, 0 until init()
    inline static uint32_t async_hz_ = 0;   ///< what init() was told
    inline static uint8_t selected_ = 0;
};

} // namespace brio
