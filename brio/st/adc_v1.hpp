/*
 * adc_v1.hpp (st)
 *
 * ST's analog-to-digital converter, version 1: what a program uses to
 * measure a voltage on a pad, the supply through VREFINT, the die's
 * temperature or the backup battery, one conversion at a time, a sequence,
 * or a stream into a ring in RAM. The STM32F4 carries this block, up to
 * three converters a chip. This driver is a template over the chip's TABLE
 * (AdcV1Chip below); a program includes its family's header
 * (stm32f4/adc.hpp), which binds the two, and writes the names that header
 * gives:
 *
 *     using Adc1 = brio::Adc<1>;
 *     using Sense = brio::AnalogIn<brio::Pin<'A', 4>>;   // channel 4
 *     Sense::claim();                                    // the pad to analog mode
 *     Adc1::init(clock, {});                             // after the clock and Ticker::init()
 *     Adc1::sample_time(Sense::channel, brio::AdcSampleTime::cycles480);
 *     Adc1::select(Sense{});
 *     uint16_t counts;
 *     if (Adc1::read(counts)) { ... }
 *
 * The page is docs/st/adc_v1.md; the registers are regs/adc_v1.hpp and
 * regs/adc_common_v1.hpp. Section numbers are RM0090's chapter 13 (RM0390
 * has the same numbers, RM0383 the chapter as its 11).
 *
 * The faces:
 *
 *   AdcCommonV1<C>   what the converters of the chip share: the clock's
 *                    divider, the switches of the internal inputs, the dual
 *                    and triple modes with their own DMA modes, the common
 *                    status and data, and the one reset line.
 *   AdcV1<C, n>      one converter. ADC1 is the master: the internal inputs
 *                    are its alone and every dual or triple mode starts
 *                    from its trigger.
 *   AdcV1In<C,P,ch>  a pad handed to a channel.
 *
 * WHO CALLS WHAT, AND FROM WHERE. init(), configure(), sample_time(), the
 * sequence verbs, the watchdog, interrupts(), stop() and the stream's verbs
 * are setup calls or one active object's (an active object is a brio task
 * the kernel serves one event at a time): several are read-modify-writes of
 * CR1 and CR2, and nothing here masks interrupts. start() and
 * start_injected() are read-modify-writes of CR2 too, so one context calls
 * both, and it is the context that calls the setup verbs or one that never
 * interrupts them. result(), injected_result(), the flags and isr() are
 * callable from any context.
 *
 * WHAT WAITS. init() and power_on() spend the converter's stabilization
 * through the family's delay_us(), some microseconds. power_off() spends as
 * much in counted looks, stop() and the stream's verbs twice as much. read(),
 * read_settled() and read_injected() poll one group's end for at most
 * `spins` looks. start() and start_injected(), called within a few ADCCLK
 * cycles of each other, wait for the first of the two to be taken. Nothing
 * else waits.
 *
 * Six facts that shape this file.
 *
 * 1. THE CONVERTER HAS NO BUSY BIT, and the driver has to know whether a
 *    group runs. A sequence register written during a conversion resets that
 *    conversion (13.3.3), and after a software start nothing starts it again
 *    (the errata: ES0206 2.5.1, ES0298 2.6.1, ES0287 2.4.1). STRT says that a
 *    group HAS started and falls to software alone; EOC falls to the read of
 *    the datum. So start() counts what the group will deliver and result()
 *    counts it down: converting() is true until the last datum is taken, for
 *    ever in continuous mode, or until an overrun has ended the group. "A
 *    conversion" is either group's, so the sequence verbs refuse while the
 *    regular group or the injected one runs. stop() ends whatever runs.
 *
 * 2. stop() IS ADON. "You can stop conversion and put the ADC in power down
 *    mode by clearing the ADON bit" (13.3.1) is the one stop the chapter
 *    gives; clearing CONT lets the group run to its end, with no flag that
 *    tells a stop from the next conversion. So stop() clears ADON and the
 *    triggers, waits, sets ADON and waits for the stabilization. That the
 *    next group begins at its first rank the chapter does not say. While
 *    ADON is clear the driver therefore writes the sequence registers anew
 *    too: a modified one "resets" the conversion (13.3.3).
 *
 * 3. AN OVERRUN BLOCKS THE CONVERTER. With OVR up, further regular triggers
 *    are ignored (13.8.1, 13.8.2). It is detected only with DMA = 1 or
 *    EOCS = 1. start() therefore clears it, and drops the datum nobody
 *    read, so that the first result after a start is always the new one.
 *    Where a sequence of several ranks goes on from after an overrun the
 *    chapter does not say: stop() before start(), and fact 2. The clear of
 *    OVR, by isr() or by clear_flags(), takes STRT and the count with it:
 *    the group is over.
 *    With the DMA on it touches neither: the reader is the DMA, and its
 *    recovery is restart_stream()'s or request_block()'s.
 *
 * 4. THE FLAGS ARE CLEARED BY WRITING ZERO (rc_w0, 13.13.1), so
 *    clear_flags(mask) stores ones in the other flags, which keep, and zeros
 *    in the reserved bits. A read-modify-write would clear a flag that rose
 *    between the two.
 *
 * 5. THE INJECTED SEQUENCE IS FILLED FROM ITS END (13.13.12's note: with
 *    JL = 0 the converter runs JSQ4 alone). injected_sequence() places the
 *    list; the k-th conversion is injected_result(k) whatever the length.
 *
 * 6. DDS DECIDES WHAT FOLLOWS A BLOCK. Clear, the converter asks no more
 *    after the DMA's last transfer until the DMA bit is written 0 and then 1
 *    (13.8.1): the one-shot block, renewed by request_block(). Set, it asks
 *    for ever: claim_stream()'s ring. A request once raised stands until the
 *    DMA serves it or the DMA bit falls, and an engine started meanwhile
 *    takes it: after a block given up, stop() comes before the next engine.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <concepts>

#include "st/chip.hpp"
#include "st/regs/adc_common_v1.hpp"
#include "st/regs/adc_v1.hpp"
#include "util/delay_rate.hpp"
#include "util/dma_owner.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// CR1.RES (13.13.2): how many bits a result has, and how long the
/// conversion after the sampling takes.
enum class AdcRes : uint8_t { bits12 = 0, bits10 = 1, bits8 = 2, bits6 = 3 };

/// The full scale of one conversion at this resolution - util/analog.hpp's
/// `steps`. 0 for a value that names none.
constexpr uint32_t adc_sample_steps(AdcRes r) {
    const uint8_t code = static_cast<uint8_t>(r);
    return code > 3u ? 0u : 4096u >> (2u * code);
}

/// The conversion after the sampling, in ADCCLK cycles: one a bit (13.7).
constexpr uint8_t adc_sar_cycles(AdcRes r) {
    const uint8_t code = static_cast<uint8_t>(r);
    return code > 3u ? uint8_t{0} : static_cast<uint8_t>(12u - 2u * code);
}

/// SMPx (13.13.4, 13.13.5): how long a channel is sampled, each its own.
enum class AdcSampleTime : uint8_t {
    cycles3 = 0, cycles15 = 1, cycles28 = 2, cycles56 = 3,
    cycles84 = 4, cycles112 = 5, cycles144 = 6, cycles480 = 7,
};

constexpr uint16_t adc_sample_cycles(AdcSampleTime s) {
    constexpr uint16_t cycles[8] = {3, 15, 28, 56, 84, 112, 144, 480};
    const uint8_t code = static_cast<uint8_t>(s);
    return code > 7u ? uint16_t{0} : cycles[code];
}

/// One conversion in ADCCLK cycles: the sampling and the rest (13.5, 13.7).
constexpr uint16_t adc_conversion_cycles(AdcRes r, AdcSampleTime s) {
    return static_cast<uint16_t>(adc_sample_cycles(s) + adc_sar_cycles(r));
}

/// CCR.ADCPRE (13.13.16): PCLK2 divided, for every converter at once.
enum class AdcPrescaler : uint8_t { div2 = 0, div4 = 1, div6 = 2, div8 = 3 };

constexpr uint8_t adc_prescaler_divisor(AdcPrescaler p) {
    return static_cast<uint8_t>(2u * (static_cast<uint8_t>(p) + 1u));
}

constexpr uint32_t adc_clock_hz(uint32_t pclk2_hz, AdcPrescaler p) {
    return pclk2_hz / adc_prescaler_divisor(p);
}

/// The smallest divider that keeps PCLK2 at or below `ceiling`; div8 where
/// none does, which init() then refuses.
constexpr AdcPrescaler adc_prescaler_for(uint32_t pclk2_hz, uint32_t ceiling) {
    for (uint8_t code = 0; code < 3u; ++code) {
        const AdcPrescaler p = static_cast<AdcPrescaler>(code);
        // The product, not the quotient: a rate a fraction above the ceiling
        // does not round down to it.
        if (pclk2_hz <= static_cast<uint64_t>(ceiling) * adc_prescaler_divisor(p)) {
            return p;
        }
    }
    return AdcPrescaler::div8;
}

/// EXTEN and JEXTEN (table 67): `none` leaves the software start alone.
enum class AdcEdge : uint8_t { none = 0, rising = 1, falling = 2, both = 3 };

/// SR's flags (13.13.1): one set of masks for flags(), clear_flags() and
/// interrupts(), whose enables sit elsewhere in CR1.
struct AdcFlag {
    static constexpr uint32_t watchdog = AdcV1Regs::Sr::awd;
    static constexpr uint32_t converted = AdcV1Regs::Sr::eoc;
    static constexpr uint32_t injected_converted = AdcV1Regs::Sr::jeoc;
    static constexpr uint32_t injected_started = AdcV1Regs::Sr::jstrt;
    static constexpr uint32_t started = AdcV1Regs::Sr::strt;
    static constexpr uint32_t overrun = AdcV1Regs::Sr::ovr;
    /// The four that can interrupt (13.12); STRT and JSTRT cannot.
    static constexpr uint32_t interrupting = watchdog | converted | injected_converted | overrun;
    static constexpr uint32_t all = interrupting | injected_started | started;
};

/// CCR.MULTI (13.13.16): the dual codes join ADC1 and ADC2 and leave ADC3
/// alone, the triple ones join the three. Every other code is reserved.
enum class AdcMulti : uint8_t {
    independent = 0x00,
    dual_regular_injected = 0x01,
    dual_regular_alternate = 0x02,
    dual_injected = 0x05,
    dual_regular = 0x06,
    dual_interleaved = 0x07,
    dual_alternate = 0x09,
    triple_regular_injected = 0x11,
    triple_regular_alternate = 0x12,
    triple_injected = 0x15,
    triple_regular = 0x16,
    triple_interleaved = 0x17,
    triple_alternate = 0x19,
};

/// How many converters a mode joins.
constexpr uint8_t adc_multi_converters(AdcMulti m) {
    const uint8_t code = static_cast<uint8_t>(m);
    return code == 0u ? uint8_t{1} : ((code & 0x10u) != 0u ? uint8_t{3} : uint8_t{2});
}

/// Whether a mode exists on a chip of `converters` converters.
constexpr bool adc_multi_valid(AdcMulti m, uint8_t converters) {
    const uint8_t code = static_cast<uint8_t>(m);
    if (code == 0u) {
        return true;
    }
    const uint8_t mode = code & 0x0Fu;
    const bool named = (code & 0xE0u) == 0u && (mode == 1u || mode == 2u || mode == 5u || mode == 6u ||
                                                mode == 7u || mode == 9u);
    return named && adc_multi_converters(m) <= converters;
}

/// CCR.DMA (13.9): what one request moves out of CDR. mode1 is one
/// converter's half-word, mode2 two half-words, mode3 two bytes.
enum class AdcMultiDma : uint8_t { off = 0, mode1 = 1, mode2 = 2, mode3 = 3 };

/// Which transfer mode serves which conversion mode (13.9): mode 1 "is used
/// in regular simultaneous triple mode only", mode 2 "in interleaved mode
/// and in regular simultaneous mode (for Dual ADC mode only)", mode 3 "in
/// interleaved mode in 6-bit and 8-bit resolutions".
constexpr bool adc_multi_dma_valid(AdcMulti m, AdcMultiDma d) {
    const uint8_t code = static_cast<uint8_t>(m);
    const uint8_t mode = code & 0x0Fu;
    const bool triple = (code & 0x10u) != 0u;
    const bool simultaneous = mode == 1u || mode == 2u || mode == 6u;
    switch (d) {
        case AdcMultiDma::off: return true;
        case AdcMultiDma::mode1: return triple && simultaneous;
        case AdcMultiDma::mode2: return mode == 7u || (!triple && simultaneous);
        case AdcMultiDma::mode3: return mode == 7u;
        default: return false;
    }
}

// =============================================================================
// The chip's table
// =============================================================================

/**
 * What this driver asks of a chip beside StChip: the block's instances and
 * the facts of the data sheet around them.
 */
template <typename C>
concept AdcV1Chip =
    StChip<C> &&
    requires(uint8_t n, bool on, typename C::Trigger t, typename C::InjectedTrigger j, typename C::Input in, char port,
             uint8_t pin) {
        /// How many converters: 1, or 3 (two is no part's, and would work).
        { C::converters } -> std::convertible_to<uint8_t>;
        { C::present(n) } -> std::same_as<bool>;
        { C::regs(n) } -> std::same_as<AdcV1Regs::Block<typename C::Word>&>;
        { C::common_regs() } -> std::same_as<AdcCommonV1Regs::Block<typename C::Word>&>;
        /// The interrupt line, one for every converter; the number of the DMA
        /// request where the controller wants one.
        { C::adc_line } -> std::convertible_to<typename C::Irq>;
        { C::dma_request(n) } -> std::convertible_to<uint8_t>;
        /// Each converter's clock gate, and the one reset line of all.
        C::bus_clock(n, on);
        { C::bus_clock(n) } -> std::same_as<bool>;
        C::reset_all();
        /// The data sheet's limits of ADCCLK, and tSTAB rounded up.
        { C::max_hz } -> std::convertible_to<uint32_t>;
        { C::min_hz } -> std::convertible_to<uint32_t>;
        { C::stabilization_us } -> std::convertible_to<uint32_t>;
        /// The triggers: enumerators whose value is the code of EXTSEL or
        /// JEXTSEL, and whether this chip has what a code names.
        { C::trigger_valid(t) } -> std::same_as<bool>;
        { C::trigger_valid(j) } -> std::same_as<bool>;
        /// The pads: a pad's channel on converter n (0xFF: none), and the
        /// number a program that states no channel means.
        { C::pad_channel(n, port, pin) } -> std::convertible_to<uint8_t>;
        { C::pad_default_channel(port, pin) } -> std::convertible_to<uint8_t>;
        /// The internal inputs, ADC1's: an input's channel, 0xFF where the
        /// chip's manual was not read; what the battery is divided by, and
        /// whether its channel is the sensor's too.
        { C::input_channel(in) } -> std::convertible_to<uint8_t>;
        { C::vbat_divider } -> std::convertible_to<uint8_t>;
        { C::sensor_shares_vbat } -> std::convertible_to<bool>;
        /// The factory's measurements (AdcFactory of the family).
        { C::Factory::plausible() } -> std::same_as<bool>;
        { C::Factory::vrefint_cal() } -> std::convertible_to<uint16_t>;
        { C::Factory::ts_cal1() } -> std::convertible_to<uint16_t>;
        { C::Factory::ts_cal2() } -> std::convertible_to<uint16_t>;
        { C::Factory::characterization_mv } -> std::convertible_to<uint16_t>;
        { C::Factory::ts_cal1_celsius } -> std::convertible_to<int16_t>;
        { C::Factory::ts_cal2_celsius } -> std::convertible_to<int16_t>;
        { C::Factory::typical_v25_mv } -> std::convertible_to<uint16_t>;
        { C::Factory::typical_slope_uv_per_c } -> std::convertible_to<uint16_t>;
    };
// Three more, checked where a clock and an engine are in hand:
//     C::template bus_hz<Clock>: PCLK2 under this clock task;
//     C::template engine_placed<Engine>(n): whether the engine's channel
//     carries converter n's request;
//     C::template arm_ring<Engine>(data, request, ring, level): a receive
//     engine bound to a data register and a ring and set running, false
//     where it refuses the ring;

/// The channel numbers the fields hold, 0 to 18: "other values reserved"
/// (13.13.2).
inline constexpr uint8_t adc_v1_channels = 19;

// =============================================================================
// The configuration
// =============================================================================

/// What one converter is configured with. The defaults are one 12-bit
/// conversion of one channel each time the program asks.
template <typename C>
struct AdcV1Config {
    AdcRes resolution = AdcRes::bits12;
    /// CR2.ALIGN: a result in the high bits, a 6-bit one in the high bits of
    /// the low byte (13.4).
    bool left_aligned = false;

    /// CR1.SCAN: convert every rank of a sequence and not its first alone.
    /// The sequence verbs refuse a longer list without it.
    bool scan = false;
    bool continuous = false;           ///< CR2.CONT
    /// CR2.EOCS: EOC, and overrun detection, at every conversion instead of
    /// EOC at the sequence's end.
    bool eoc_per_conversion = true;

    bool discontinuous = false;        ///< CR1.DISCEN: a trigger converts a few ranks
    uint8_t discontinuous_count = 1;   ///< DISCNUM + 1: how many, 1 to 8
    bool injected_discontinuous = false;   ///< CR1.JDISCEN: a trigger converts one injected rank
    /// CR1.JAUTO: the injected group follows the regular one by itself.
    bool auto_injected = false;

    bool dma = false;                  ///< CR2.DMA: a request for every regular datum
    bool dma_continuous_requests = false;  ///< CR2.DDS: past the DMA's last transfer too

    typename C::Trigger trigger{};
    AdcEdge trigger_edge = AdcEdge::none;
    typename C::InjectedTrigger injected_trigger{};
    AdcEdge injected_trigger_edge = AdcEdge::none;
};

/// The chapter's rules on the combinations, as arithmetic.
template <typename C>
constexpr bool adc_config_valid(const AdcV1Config<C>& c) {
    if (adc_sample_steps(c.resolution) == 0u || c.discontinuous_count == 0u || c.discontinuous_count > 8u ||
        static_cast<uint8_t>(c.trigger_edge) > 3u || static_cast<uint8_t>(c.injected_trigger_edge) > 3u) {
        return false;
    }
    if (c.discontinuous && c.injected_discontinuous) {
        return false;   // 13.3.10: not "for regular and injected groups at the same time"
    }
    if (c.auto_injected && (c.discontinuous || c.injected_discontinuous)) {
        return false;   // 13.3.9 and 13.3.10: not both auto-injected and discontinuous
    }
    if (c.auto_injected && c.injected_trigger_edge != AdcEdge::none) {
        return false;   // 13.3.9: "external trigger on injected channels must be disabled"
    }
    if (c.trigger_edge != AdcEdge::none && !C::trigger_valid(c.trigger)) {
        return false;
    }
    if (c.injected_trigger_edge != AdcEdge::none && !C::trigger_valid(c.injected_trigger)) {
        return false;
    }
    return c.dma || !c.dma_continuous_requests;
}

/// The full scale of a right-aligned result under this configuration:
/// util/analog.hpp's `steps`.
template <typename C>
constexpr uint32_t adc_result_steps(const AdcV1Config<C>& c) {
    return adc_sample_steps(c.resolution);
}

// =============================================================================
// A pad on a channel
// =============================================================================

/**
 * AdcV1In<C, P, ch>, a program's AnalogIn<P, ch>: pad P handed to channel ch.
 * The channel defaults to the data sheet's for ADC1 and ADC2; a pad that is
 * another converter's alone, or that a package bonds differently, states it.
 * claim() puts the pad in analog mode, which it is not in after a reset on
 * an STM32F4; its digital input then reads 0.
 */
template <typename C, class P, uint8_t ch = C::pad_default_channel(P::port_letter, P::pin_number)>
struct AdcV1In {
    static_assert(ch != 0xFFu,
                  "brio AnalogIn: this pad is no input of ADC1 or ADC2, so no channel follows from it - state the "
                  "channel (the inputs ADC3 alone has are the case that needs it)");
    static_assert(ch < adc_v1_channels, "brio AnalogIn: no such ADC channel - the block has 0 to 18");

    using pin = P;
    static constexpr uint8_t channel = ch;

    static void claim() { P::analog(); }
    static void release() { P::analog(); }
};

// =============================================================================
// The common block
// =============================================================================

/**
 * AdcCommonV1<C>, a program's AdcCommon: the one block every converter of
 * the chip shares, 0x300 above ADC1 (13.13.18). Every verb is a
 * read-modify-write of CCR but the reads: setup calls, one context.
 */
template <AdcV1Chip C>
class AdcCommonV1 {
    using Ccr = AdcCommonV1Regs::Ccr;

public:
    AdcCommonV1() = delete;

    using Regs = AdcCommonV1Regs::Block<typename C::Word>;
    static Regs& regs() { return C::common_regs(); }

    static constexpr uint8_t instances = C::converters;

    /// The one reset line: every converter and this block, whatever they
    /// are doing. Each converter then wants its init() again.
    static void reset() { C::reset_all(); }

    // ---- the shared clock ----------------------------------------------------

    /// Every converter's clock at once: written while none converts.
    static void prescaler(AdcPrescaler p) { field(Ccr::adcpre, Ccr::adcpre.of(static_cast<uint32_t>(p))); }
    static AdcPrescaler prescaler() { return static_cast<AdcPrescaler>(Ccr::adcpre.in(regs().CCR)); }

    /// ADCCLK as the register has it, from the PCLK2 the caller states.
    static uint32_t adc_hz(uint32_t pclk2_hz) { return adc_clock_hz(pclk2_hz, prescaler()); }

    // ---- the internal inputs (13.10, 13.11) ----------------------------------

    /// TSVREFE: one bit wakes the temperature sensor and VREFINT together.
    /// Each has a start-up time, the data sheet's, which the caller leaves
    /// before the first conversion.
    static void internal_sources(bool on) { field(Ccr::tsvrefe, on ? Ccr::tsvrefe.mask : 0u); }
    static bool internal_sources() { return (regs().CCR & Ccr::tsvrefe) != 0u; }

    /**
     * VBATE: the battery's divider, on for a measurement and off after, for
     * it loads the battery. Where the battery and the sensor are one channel
     * (sensor_shares_vbat()) "only the VBAT conversion is performed" with
     * both switches on (13.11), and 13.13.16 asks for VBATE off while TSVREFE
     * is on. The two are left to the program: VREFINT hangs on TSVREFE as
     * the sensor does, so a program that measures the battery against VDDA
     * sets both, and does not convert the sensor until VBATE is off again.
     */
    static void vbat(bool on) { field(Ccr::vbate, on ? Ccr::vbate.mask : 0u); }
    static bool vbat() { return (regs().CCR & Ccr::vbate) != 0u; }

    static constexpr bool sensor_shares_vbat() { return C::sensor_shares_vbat; }
    /// What the battery is divided by; 0 where the chip's manual was not read.
    static constexpr uint8_t vbat_divider() { return C::vbat_divider; }

    // ---- converters working together (13.9) ----------------------------------

    static constexpr bool multi_valid(AdcMulti m) { return adc_multi_valid(m, C::converters); }

    /**
     * A dual or a triple mode. False, nothing written, for a reserved code, a
     * mode with more converters than the chip has, or one the transfer mode
     * in force does not serve. "A change of channel configuration generates
     * an abort" in these modes (13.13.16): go back to `independent` before a
     * sequence or a configuration is changed, and with the converters idle.
     * The slaves' own triggers must be off (13.9).
     */
    static bool multi(AdcMulti m) {
        if (!multi_valid(m) || !adc_multi_dma_valid(m, multi_dma())) {
            return false;
        }
        field(Ccr::multi, Ccr::multi.of(static_cast<uint32_t>(m)));
        return true;
    }
    static AdcMulti multi() { return static_cast<AdcMulti>(Ccr::multi.in(regs().CCR)); }

    /// The transfer mode of the common data and whether its requests go on
    /// past the DMA's last transfer: fields of their own beside each
    /// converter's DMA and DDS, which stay clear. After multi(): false, nothing
    /// written, for a transfer mode the conversion mode does not use (13.9).
    static bool multi_dma(AdcMultiDma mode, bool continuous_requests) {
        if (!adc_multi_dma_valid(multi(), mode)) {
            return false;
        }
        field(Ccr::dma | Ccr::dds,
              Ccr::dma.of(static_cast<uint32_t>(mode)) | (continuous_requests ? Ccr::dds.mask : 0u));
        return true;
    }
    static AdcMultiDma multi_dma() { return static_cast<AdcMultiDma>(Ccr::dma.in(regs().CCR)); }

    /// The least distance between two samplings of an interleaved mode, 5
    /// to 20 ADCCLK cycles; false outside. The hardware stretches it to the
    /// sampling time plus two while the other converter samples (13.9.3).
    static bool interleave_delay(uint8_t cycles) {
        if (cycles < 5u || cycles > 20u || C::converters < 2u) {
            return false;
        }
        field(Ccr::delay, Ccr::delay.of(cycles - 5u));
        return true;
    }
    static uint8_t interleave_delay() { return static_cast<uint8_t>(Ccr::delay.in(regs().CCR) + 5u); }

    // ---- the common status and data ------------------------------------------

    /// The converters' status registers in one word, eight bits apart
    /// (13.13.15). A flag is cleared in its converter's own.
    static uint32_t status() { return regs().CSR; }
    /// Converter `instance`'s six flags, as AdcFlag names them.
    static uint32_t status(uint8_t instance) {
        if (instance < 1u || instance > C::converters) {
            return 0;
        }
        return (regs().CSR >> (8u * (instance - 1u))) & AdcFlag::all;
    }

    /// ADC_CDR (13.13.17): the common data, two results a word. It is what
    /// the DMA reads, and the requests are what fills it (docs/st/adc_v1.md).
    static uint32_t data() { return regs().CDR; }
    static uint16_t data_low() { return static_cast<uint16_t>(regs().CDR); }
    static uint16_t data_high() { return static_cast<uint16_t>(regs().CDR >> 16); }
    static volatile void* data_address() { return &regs().CDR; }

    /// The register at its reset value: independent converters, the internal
    /// inputs off, the smallest divider.
    static void release() { regs().CCR = Ccr::reg.reset; }

private:
    static void field(uint32_t mask, uint32_t value) {
        Regs& r = regs();
        r.CCR = (r.CCR & ~mask) | value;
    }
};

// =============================================================================
// One converter
// =============================================================================

/**
 * AdcV1<C, n>, a program's Adc<n>: one converter, as a type with static
 * members. The file's opening comment says who calls what and what waits.
 */
template <AdcV1Chip C, uint8_t n>
class AdcV1 {
    static_assert(n >= 1u && n <= 3u, "brio Adc: this block numbers its converters 1 to 3");
    static_assert(n < 1u || n > 3u || C::present(n),
                  "brio Adc: this device does not have that converter - its header declares no such base address");

    using Sr = AdcV1Regs::Sr;
    using Cr1 = AdcV1Regs::Cr1;
    using Cr2 = AdcV1Regs::Cr2;
    using Sqr1 = AdcV1Regs::Sqr1;
    using Jsqr = AdcV1Regs::Jsqr;
    using Factory = typename C::Factory;
    using Common = AdcCommonV1<C>;

public:
    AdcV1() = delete;

    using Regs = AdcV1Regs::Block<typename C::Word>;
    using Config = AdcV1Config<C>;
    using Input = typename C::Input;

    static constexpr uint8_t instance = n;
    /// ADC1 alone sees the internal inputs (13.3.3's note) and starts the
    /// dual and triple modes.
    static constexpr bool is_master = n == 1u;
    static constexpr uint8_t channels = adc_v1_channels;

    /// The interrupt line, every converter's: its handler asks each isr().
    static constexpr typename C::Irq irq() { return C::adc_line; }

    static Regs& regs() { return C::regs(n); }

    /// Where the DMA reads this converter's regular data.
    static volatile void* data_address() { return &regs().DR; }

    /// Whether an engine's channel carries this converter's request: what a
    /// program that arms an engine itself asserts, and what claim_stream()
    /// does. True for the empty engine.
    template <typename Engine>
    static constexpr bool engine_placed() {
        if constexpr (!Engine::present) {
            return true;
        } else {
            return C::template engine_placed<Engine>(n);
        }
    }

    // ---- the bus clock and the power (13.3.1) ----------------------------------

    static void bus_clock(bool on) { C::bus_clock(n, on); }
    static bool bus_clock() { return C::bus_clock(n); }

    static bool powered() { return (regs().CR2 & Cr2::adon) != 0u; }

    /// ADON, and the stabilization "before it starts converting accurately"
    /// (13.3.6), spent here. True at once on a converter already on; false
    /// when delay_us() refuses the wait, with ADON set.
    template <typename Clock>
    static bool power_on(Clock) {
        static_assert(Clock::is_static, "brio Adc: power_on() refuses a DynamicClock - its wait, and stop()'s after it, are "
                                        "counted here for this rate; run the converters under a static Clock");
        // A look of settle() is a load, a decrement and a branch: more than
        // half of the turn poll_turn_cycles counts, on any core.
        settle_looks_ = 1u + 2u * C::stabilization_us * delay_rate(Clock::hz).cycles_per_us / C::poll_turn_cycles;
        Regs& r = regs();
        if ((r.CR2 & Cr2::adon) != 0u) {
            return true;
        }
        r.CR2 = r.CR2 | Cr2::adon;
        return C::template delay_bound<Clock>(C::stabilization_us, true);
    }

    /// ADON clear: any conversion stopped, its flags, its datum and its DMA
    /// request gone, the triggers off until configure(config()), the converter
    /// in power-down.
    static void power_off() {
        const uint32_t control = regs().CR2;
        left_ = 0;
        if ((control & Cr2::adon) != 0u) {
            halt(control);
        }
    }

    // ---- configuration ---------------------------------------------------------

    static constexpr bool config_valid(const Config& c) { return adc_config_valid(c); }

    /**
     * CR1 and CR2 from `c`, but for what other verbs own: the watchdog, the
     * interrupts and ADON stay. False, nothing written, for a combination the
     * chapter forbids. Written while no conversion runs; under a hardware
     * trigger the edges count from here on, so the sequence comes before it
     * or the trigger is given last: configure(config()) arms it again after a
     * stop().
     */
    static bool configure(const Config& c) {
        if (!adc_config_valid(c)) {
            return false;
        }
        cfg_ = c;
        plan();
        Regs& r = regs();
        const uint32_t power = r.CR2 & Cr2::adon;
        r.CR2 = power;   // no edge between the two words of one configuration
        r.CR1 = cr1_word(c) | (r.CR1 & cr1_kept);
        r.CR2 = cr2_word(c) | power;
        return true;
    }
    static const Config& config() { return cfg_; }

    /**
     * The whole bring-up: the clock gate, the block's divider for this clock,
     * the configuration, ADON and its stabilization. False, with nothing
     * touched, for a configuration the chapter forbids or a PCLK2 that no
     * divider brings between the data sheet's minimum and `ceiling`; false
     * too when delay_us() refuses the wait (SysTick not counting).
     *
     * The divider is every converter's: one `ceiling` for all of them. The
     * reset line is not pulsed, for it is every converter's too. CR2 and CR1
     * are cleared instead, so a conversion under way ends, a DMA request left
     * standing falls and the interrupts and the watchdog are off.
     *
     * The hardware triggers of `c` are armed last, on a stabilized converter,
     * and count from there; where the wait is refused they stay off. A program
     * whose timer already runs gives no trigger here: the sequence first, then
     * configure() with it.
     */
    template <typename Clock>
    static bool init(Clock clock, const Config& c, uint32_t ceiling = C::max_hz) {
        static_assert(Clock::is_static,
                      "brio Adc: a DynamicClock is refused - the common divider is chosen once here for this PCLK2, "
                      "and this driver has no clock-user verbs (serves, prepare, commit) to choose it again after a "
                      "clock round; run the converters under a static Clock");
        if (!adc_config_valid(c)) {
            return false;
        }
        constexpr uint32_t pclk2 = C::template bus_hz<Clock>;
        const AdcPrescaler p = adc_prescaler_for(pclk2, ceiling);
        const uint32_t divisor = adc_prescaler_divisor(p);
        if (pclk2 > static_cast<uint64_t>(ceiling) * divisor || pclk2 < static_cast<uint64_t>(C::min_hz) * divisor) {
            return false;
        }
        bus_clock(true);
        Regs& r = regs();
        const bool was_on = (r.CR2 & Cr2::adon) != 0u;
        r.CR2 = 0u;
        r.CR1 = 0u;
        if (was_on) {
            settle();
        }
        touch(r.DR);
        r.SR = 0u;
        rewind();
        left_ = 0;
        Common::prescaler(p);
        length_ = sequence_length();   // the registers', after a reset as after a sequence verb
        selected_ = sequence_channel(1);
        Config still = c;
        still.trigger_edge = AdcEdge::none;
        still.injected_trigger_edge = AdcEdge::none;
        return configure(still) && power_on(clock) && configure(c);
    }

    /// Everything this converter turned on, off again, and its clock gate
    /// closed. The common block, the siblings' too, is left alone.
    static void release() {
        Regs& r = regs();
        r.CR1 = 0u;
        r.CR2 = 0u;
        touch(r.DR);
        r.SR = 0u;
        left_ = 0;
        bus_clock(false);
    }

    // ---- sampling times (13.5) ----------------------------------------------------

    /// How long `channel` is sampled; false for a channel past the last.
    /// Written while that channel is not being sampled (13.13.4).
    static bool sample_time(uint8_t channel, AdcSampleTime s) {
        if (channel >= channels || static_cast<uint8_t>(s) > 7u) {
            return false;
        }
        Regs& r = regs();
        typename C::Word& word = channel < 10u ? r.SMPR2 : r.SMPR1;
        const uint32_t shift = 3u * (channel < 10u ? channel : channel - 10u);
        word = (word & ~(0x7u << shift)) | (static_cast<uint32_t>(s) << shift);
        return true;
    }
    static AdcSampleTime sample_time(uint8_t channel) {
        if (channel >= channels) {
            return AdcSampleTime::cycles3;
        }
        Regs& r = regs();
        const uint32_t word = channel < 10u ? r.SMPR2 : r.SMPR1;
        return static_cast<AdcSampleTime>((word >> (3u * (channel < 10u ? channel : channel - 10u))) & 0x7u);
    }
    /// The same for every channel, in two stores.
    static void sample_time_all(AdcSampleTime s) {
        const uint32_t every = 0x0924'9249u * (static_cast<uint32_t>(s) & 0x7u);   // bit 0 of nine or ten threes
        Regs& r = regs();
        r.SMPR2 = every & 0x3FFF'FFFFu;
        r.SMPR1 = every & 0x07FF'FFFFu;
    }

    /// One conversion of `channel` in ADCCLK cycles, as configured.
    static uint16_t conversion_cycles(uint8_t channel) {
        return adc_conversion_cycles(cfg_.resolution, sample_time(channel));
    }

    // ---- the regular sequence (13.3.3) ----------------------------------------------

    /// The code selected() reports for an input: its channel. An internal
    /// input a slave does not see, or whose channel the chip's table does not
    /// know, is 0xFF.
    template <class P, uint8_t ch>
    static constexpr uint8_t input_code(AdcV1In<C, P, ch>) {
        static_assert(pad_fits(P::port_letter, P::pin_number, ch),
                      "brio Adc: this pad is not that channel of this converter - the inputs of ADC3 are not those "
                      "of ADC1 and ADC2");
        return ch;
    }
    static constexpr uint8_t input_code(Input in) { return is_master ? C::input_channel(in) : uint8_t{0xFF}; }

    /// One input, a sequence of one. select() answers nothing, the form
    /// util/analog_sampler.hpp calls; select_sync() is the same and says
    /// whether it took.
    template <class P, uint8_t ch>
    static void select(AdcV1In<C, P, ch> in) { (void)select_channel(input_code(in)); }
    static void select(Input in) { (void)select_channel(input_code(in)); }
    template <class P, uint8_t ch>
    static bool select_sync(AdcV1In<C, P, ch> in) { return select_channel(input_code(in)); }
    static bool select_sync(Input in) { return select_channel(input_code(in)); }

    static bool select_channel(uint8_t channel) { return regular_sequence(&channel, 1); }

    /**
     * The regular sequence: up to sixteen channels, converted in this order.
     * False, nothing written, while either group converts (converting(),
     * converting_injected(): the register's write would reset the conversion
     * and nothing would restart it), for a channel past the last, and for more than one rank without
     * AdcConfig::scan, for the converter would convert the first alone. Under
     * a hardware trigger whether a group converts is a matter of the moment:
     * stop(), write, configure(config()).
     */
    static bool regular_sequence(const uint8_t* order, uint8_t count) {
        return !converting() && !converting_injected() && regular_sequence_unchecked(order, count);
    }
    /// The same without the look at the two groups: what stages the erratum.
    static bool regular_sequence_unchecked(const uint8_t* order, uint8_t count) {
        if (!list_valid(order, count, 16u)) {
            return false;
        }
        uint32_t sqr[3] = {0, 0, 0};   // SQR3, SQR2, SQR1: six ranks a register, five bits each
        for (uint8_t i = 0; i < count; ++i) {
            sqr[i / 6u] |= static_cast<uint32_t>(order[i]) << (5u * (i % 6u));
        }
        Regs& r = regs();
        r.SQR3 = sqr[0];
        r.SQR2 = sqr[1];
        r.SQR1 = sqr[2] | Sqr1::l.of(count - 1u);
        selected_ = order[0];
        length_ = count;
        plan();
        return true;
    }

    static uint8_t sequence_length() { return static_cast<uint8_t>(Sqr1::l.in(regs().SQR1) + 1u); }
    /// The channel of rank `rank`, 1 to 16; 0xFF outside.
    static uint8_t sequence_channel(uint8_t rank) {
        if (rank < 1u || rank > 16u) {
            return 0xFFu;
        }
        const uint8_t i = static_cast<uint8_t>(rank - 1u);
        Regs& r = regs();
        const uint32_t word = i < 6u ? r.SQR3 : (i < 12u ? r.SQR2 : r.SQR1);
        return static_cast<uint8_t>((word >> (5u * (i % 6u))) & 0x1Fu);
    }

    /// The first channel of the last sequence written: the channel of every
    /// result after a select(), which is how util/analog_sampler.hpp labels
    /// a sample. The hardware reports no channel; a longer sequence is
    /// labelled by position.
    static uint8_t selected() { return selected_; }

    // ---- the injected group (13.3.9) --------------------------------------------------

    /// The injected sequence: up to four channels in this order, written to
    /// the end of JSQR (fact 5). Refused as regular_sequence() is, while
    /// either group converts.
    static bool injected_sequence(const uint8_t* order, uint8_t count) {
        return !converting() && !converting_injected() && injected_sequence_unchecked(order, count);
    }
    static bool injected_sequence_unchecked(const uint8_t* order, uint8_t count) {
        if (!list_valid(order, count, 4u)) {
            return false;
        }
        uint32_t w = Jsqr::jl.of(count - 1u);
        for (uint8_t i = 0; i < count; ++i) {
            w |= static_cast<uint32_t>(order[i]) << (5u * (4u - count + i));
        }
        regs().JSQR = w;
        return true;
    }
    static uint8_t injected_length() { return static_cast<uint8_t>(Jsqr::jl.in(regs().JSQR) + 1u); }
    /// The channel in field JSQ`slot`, 1 to 4, as the register has it: not
    /// the order of conversion.
    static uint8_t injected_slot_channel(uint8_t slot) {
        if (slot < 1u || slot > 4u) {
            return 0xFFu;
        }
        return static_cast<uint8_t>((regs().JSQR >> (5u * (slot - 1u))) & 0x1Fu);
    }

    /// What is subtracted from the k-th injected conversion, 1 to 4, 12 bits.
    static bool injected_offset(uint8_t k, uint16_t offset) {
        if (k < 1u || k > 4u || offset > 0x0FFFu) {
            return false;
        }
        regs().JOFR[k - 1u] = offset;
        return true;
    }
    static uint16_t injected_offset(uint8_t k) {
        return k < 1u || k > 4u ? uint16_t{0} : static_cast<uint16_t>(regs().JOFR[k - 1u] & 0x0FFFu);
    }

    /// The k-th injected result, 1 to 4: signed, for the offset may take it
    /// below zero (13.4). The read clears no flag.
    static int16_t injected_result(uint8_t k) {
        return k < 1u || k > 4u ? int16_t{0} : static_cast<int16_t>(static_cast<uint16_t>(regs().JDR[k - 1u]));
    }

    /// The injected group's software start: over a regular conversion, which
    /// is resumed after. Clears the last group's flags first, so
    /// injected_ready() is this one's. Not with AdcConfig::auto_injected
    /// ("the JAUTO bit must be cleared", 13.3.9).
    static void start_injected() {
        Regs& r = regs();
        const uint32_t control = control_after(Cr2::swstart);
        r.SR = keep(AdcFlag::injected_converted | AdcFlag::injected_started);
        r.CR2 = control | Cr2::jswstart;
    }
    /// The whole injected group converted.
    static bool injected_ready() { return (regs().SR & Sr::jeoc) != 0u; }

    /// One injected group, polled, and its first result. False, `out` left,
    /// after `spins` looks.
    static bool read_injected(int16_t& out, uint32_t spins = default_spins) {
        start_injected();
        for (uint32_t i = 0; i < spins; ++i) {
            if (injected_ready()) {
                out = injected_result(1);
                clear_flags(AdcFlag::injected_converted | AdcFlag::injected_started);
                return true;
            }
        }
        return false;
    }

    // ---- conversions --------------------------------------------------------------------

    /**
     * Whether a regular group runs (fact 1). After start() it is true until
     * result() has taken the group's last datum, or until that datum waits;
     * true for ever in continuous mode; false from an overrun on, which aborts
     * the group, whoever clears the flag. Under a hardware trigger it is what the flags say: a group
     * has started and its datum is not there yet - of a sequence read datum by
     * datum, that a group has started. With the DMA on nobody counts:
     * stop(), or clear_flags(AdcFlag::started) once the DMA has the block.
     */
    static bool converting() {
        const uint8_t left = left_;
        const uint32_t sr = regs().SR;
        if ((sr & Sr::ovr) != 0u) {
            return false;
        }
        if (left > 1u && left != triggered_many) {
            return true;
        }
        if (left == 1u) {
            return (sr & Sr::eoc) == 0u;
        }
        return (sr & Sr::strt) != 0u && (left == triggered_many || (sr & Sr::eoc) == 0u);
    }

    /// The same for the injected group: asked for and not begun, or begun and
    /// not over. With AdcConfig::auto_injected it begins with the regular
    /// group's last datum, and injected_ready() is the round's end. JSWSTART falls when the conversion starts, which is when
    /// JSTRT rises, so CR2 is read first.
    static bool converting_injected() {
        Regs& r = regs();
        if ((r.CR2 & Cr2::jswstart) != 0u) {
            return true;
        }
        return (r.SR & (Sr::jstrt | Sr::jeoc)) == Sr::jstrt;
    }

    /**
     * The regular group's software start. A hardware trigger does not
     * exclude it. Without the DMA it first drops a datum nobody read and
     * clears EOC and OVR (fact 3): a program that counts overruns asks
     * overrun() before. With AdcConfig::auto_injected it clears the injected
     * group's flags too, which are the round before's. The converter must be on, and the group idle: what a
     * second start does to a group that runs, the chapter does not say.
     */
    static void start() {
        Regs& r = regs();
        const uint32_t control = control_after(Cr2::jswstart);
        if ((control & Cr2::dma) == 0u) {
            touch(r.DR);   // EOC falls with it
            r.SR = start_keeps_;
        } else {
            r.SR = start_keeps_ | AdcFlag::overrun | AdcFlag::started;
        }
        left_ = group_;
        r.CR2 = control | Cr2::swstart;
    }

    /// A datum waits: the last conversion's, or the sequence's last with
    /// AdcConfig::eoc_per_conversion off.
    static bool ready() { return (regs().SR & Sr::eoc) != 0u; }
    static bool started() { return (regs().SR & Sr::strt) != 0u; }
    static bool overrun() { return (regs().SR & Sr::ovr) != 0u; }

    /// The datum. The read clears EOC (13.13.1); after a group's last datum
    /// STRT is cleared too, which nothing but software does.
    static uint16_t result() {
        Regs& r = regs();
        const uint16_t v = static_cast<uint16_t>(r.DR);
        const uint8_t left = left_;
        if (left <= 1u) {
            left_ = idle_;
            r.SR = keep(AdcFlag::started);
        } else if (left < triggered_many) {
            left_ = static_cast<uint8_t>(left - 1u);
        }
        return v;
    }

    /// One conversion, polled: start, wait, read. False, `out` left, after
    /// `spins` looks. With AdcConfig::eoc_per_conversion off it is a whole
    /// sequence and its last datum. Not with the DMA on.
    static bool read(uint16_t& out, uint32_t spins = default_spins) {
        start();
        for (uint32_t i = 0; i < spins; ++i) {
            if (ready()) {
                out = result();
                return true;
            }
        }
        return false;
    }
    /// The same, 0 when nothing came - which a real input can read as well.
    static uint16_t read(uint32_t spins = default_spins) {
        uint16_t v = 0;
        (void)read(v, spins);
        return v;
    }
    /// `count` conversions, the last returned: the earlier ones let a source
    /// disturbed by the change of channel settle.
    static uint16_t read_settled(uint8_t count, uint32_t spins = default_spins) {
        uint16_t v = 0;
        for (uint8_t i = 0; i < count; ++i) {
            v = read(spins);
        }
        return v;
    }

    /**
     * Whatever runs, stopped (fact 2): both groups, the software starts still
     * pending and the hardware triggers, which stay off until
     * configure(config()). The converter comes back on, stabilized, its
     * flags clear and its datum dropped; the rest of the configuration
     * stands, so start() goes on as before. It waits twice the stabilization
     * time, whatever ran; nothing to do, and no wait, on a converter that is
     * off. In a dual or triple mode each converter is stopped by itself, the
     * master first, once the mode is `independent` again.
     */
    static void stop() {
        Regs& r = regs();
        const uint32_t control = r.CR2;
        left_ = 0;
        if ((control & Cr2::adon) == 0u) {
            return;
        }
        halt(control);
        r.CR2 = quiet(control) | Cr2::adon;
        settle();
    }

    // ---- the arithmetic (13.10, and the data sheet's factory values) ------------------------

    static uint32_t result_steps() { return adc_result_steps(cfg_); }

    /// VREF+, which is VDDA where the board ties them, in millivolts: the
    /// factory measured VREFINT at characterization_mv and got vrefint_cal.
    /// `vrefint_data` is a right-aligned 12-bit reading. 0 where a word is
    /// missing.
    static uint16_t vdda_mv(uint16_t vrefint_data) {
        if (vrefint_data == 0u || !Factory::plausible()) {
            return 0;
        }
        const uint32_t scaled = static_cast<uint32_t>(Factory::characterization_mv) * Factory::vrefint_cal();
        return static_cast<uint16_t>((scaled + vrefint_data / 2u) / vrefint_data);
    }

    /// The die's temperature in hundredths of a degree, through the
    /// factory's two points, which were taken at characterization_mv: the
    /// 12-bit reading is first brought from `vdda` to it. 0 where a word is
    /// missing.
    static int32_t temperature_centi_c(uint16_t ts_data, uint16_t vdda) {
        if (vdda == 0u || !Factory::plausible()) {
            return 0;
        }
        const int32_t cal1 = static_cast<int32_t>(Factory::ts_cal1());
        const int32_t cal2 = static_cast<int32_t>(Factory::ts_cal2());
        const int32_t scaled = static_cast<int32_t>(
            (static_cast<uint32_t>(ts_data) * vdda + Factory::characterization_mv / 2u) / Factory::characterization_mv);
        const int32_t span = (Factory::ts_cal2_celsius - Factory::ts_cal1_celsius) * 100;
        return ((scaled - cal1) * span) / (cal2 - cal1) + Factory::ts_cal1_celsius * 100;
    }

    /// 13.10's own formula, (VSENSE - V25) / slope + 25, with the data
    /// sheet's typical figures: what is left where the factory's words are
    /// not known. The offset varies by tens of degrees between two dies.
    static int32_t temperature_centi_c_typical(uint16_t ts_mv) {
        const int32_t uv = (static_cast<int32_t>(ts_mv) - static_cast<int32_t>(Factory::typical_v25_mv)) * 1000;
        return (uv * 100) / static_cast<int32_t>(Factory::typical_slope_uv_per_c) + 2500;
    }

    // ---- the watchdog (13.3.7) ---------------------------------------------------------------

    /**
     * AWD rises when a conversion falls outside [low, high]: of the regular
     * group, the injected one or both, on every channel or on `channel`
     * alone (table 66). 12-bit thresholds, compared before the alignment.
     * False, nothing written, for a threshold or a channel past the last, or
     * for no group (watchdog_off()).
     */
    static bool watchdog(uint16_t low, uint16_t high, bool regular, bool injected, bool single, uint8_t channel = 0) {
        if ((!regular && !injected) || (single && channel >= channels) || !watchdog_thresholds(low, high)) {
            return false;
        }
        Regs& r = regs();
        r.CR1 = (r.CR1 & ~watchdog_bits) | (regular ? Cr1::awden.mask : 0u) | (injected ? Cr1::jawden.mask : 0u) |
                (single ? Cr1::awdsgl.mask | Cr1::awdch.of(channel) : 0u);
        return true;
    }
    static void watchdog_off() {
        Regs& r = regs();
        r.CR1 = r.CR1 & ~watchdog_bits;
    }
    /// The thresholds alone, two stores while the converter runs: "effective
    /// when the next conversion is complete", after a delay of the write
    /// (13.13.7) - so the first conversion after it may still be judged by the
    /// old ones, of watchdog() too, and its flag is not to be trusted.
    static bool watchdog_thresholds(uint16_t low, uint16_t high) {
        if (low > 0x0FFFu || high > 0x0FFFu) {
            return false;
        }
        Regs& r = regs();
        r.HTR = high;
        r.LTR = low;
        return true;
    }
    static uint16_t watchdog_high() { return static_cast<uint16_t>(regs().HTR & 0x0FFFu); }
    static uint16_t watchdog_low() { return static_cast<uint16_t>(regs().LTR & 0x0FFFu); }
    static uint8_t watchdog_channel() { return static_cast<uint8_t>(Cr1::awdch.in(regs().CR1)); }

    // ---- flags and interrupts (13.12) -----------------------------------------------------------

    static uint32_t flags() { return regs().SR; }
    static bool flag(uint32_t mask) { return (regs().SR & mask) != 0u; }
    /// One store (fact 4). AdcFlag::started tells the driver as well that the
    /// regular group is over: the word of a program whose DMA took the data.
    /// So does AdcFlag::overrun when the flag is up; one that rises after the
    /// look is left standing, to be seen.
    static void clear_flags(uint32_t mask) {
        if ((mask & AdcFlag::overrun) != 0u) {
            mask = overrun() ? mask | AdcFlag::started : mask & ~AdcFlag::overrun;
        }
        regs().SR = keep(mask);
        if ((mask & AdcFlag::started) != 0u) {
            left_ = idle_;
        }
    }

    /// Enables by flag: AdcFlag::interrupting's four, whose bits in CR1 are
    /// elsewhere. The line itself is irq()'s, the program's to enable.
    static void interrupts(uint32_t mask, bool on) {
        const uint32_t bits = ((mask & Sr::awd) << awd_up) | ((mask & Sr::eoc) << eoc_up) |
                              ((mask & Sr::jeoc) << jeoc_up) | ((mask & Sr::ovr) << ovr_up);
        Regs& r = regs();
        r.CR1 = on ? (r.CR1 | bits) : (r.CR1 & ~bits);
    }
    /// The flags whose interrupts are enabled.
    [[gnu::always_inline]] static uint32_t armed() {
        const uint32_t c = regs().CR1;
        return ((c >> awd_up) & Sr::awd) | ((c >> eoc_up) & Sr::eoc) | ((c >> jeoc_up) & Sr::jeoc) |
               ((c >> ovr_up) & Sr::ovr);
    }

    /// The body of the vector: this converter's armed flags, cleared and
    /// handed back, 0 when another one raised the line. EOC's datum is the
    /// handler's to take with result(): not taken, it counts as unread and
    /// the next conversion as an overrun. An overrun handed back is the end of
    /// its group: a sequence of several ranks wants stop() before the next.
    [[gnu::always_inline]] static uint32_t isr() {
        Regs& r = regs();
        const uint32_t hit = r.SR & armed();
        if (hit != 0u) {
            uint32_t over = hit | ((hit & Sr::jeoc) << 1);   // JSTRT, the bit above, falls with JEOC
            if ((hit & Sr::ovr) != 0u) [[unlikely]] {        // the group is over
                over |= Sr::strt;
                left_ = idle_;
            }
            r.SR = keep(over);
        }
        return hit;
    }

    // ---- the DMA (13.8.1) ---------------------------------------------------------------------------

    /**
     * This converter's regular data into a receive engine's RING, for good.
     * The engine's channel is claimed for the converter in the whole image
     * (util/dma_owner.hpp) and must carry its request; whatever ran is
     * stopped; the ring runs from its first element; then the requests are
     * on, past every lap, and the hardware trigger of the configuration is
     * armed. With the software trigger, start() follows. The consumer reads
     * the ring through util/ring.hpp's HardwareRing. False, the converter
     * stopped, where the engine refuses the ring. The level is by default
     * that of a peripheral that loses data when it waits.
     */
    template <typename Engine, typename T, size_t N>
    static bool claim_stream(T (&ring)[N], typename C::DmaPriority priority = C::dma_level_loses) {
        static_assert(Engine::present, "brio Adc: an empty engine slot cannot carry a stream");
        static_assert(sizeof(T) == 2u || sizeof(T) == 4u,
                      "brio Adc: ADC_DR's datum is 16 bits - a ring of half-words, or of words");
        static_assert(engine_placed<Engine>(),
                      "brio Adc: this converter's DMA request is not on that engine's channel");
        static_assert(C::template engine_claimed<Engine, DmaOwner<DmaPeriph::adc, n, DmaSignal::rx>>());
        cfg_.dma = false;
        requests_off();
        if (!C::template arm_ring<Engine>(data_address(), C::dma_request(n), ring, priority)) {
            return false;
        }
        cfg_.dma = true;
        cfg_.dma_continuous_requests = true;
        requests_on();
        return true;
    }

    /**
     * After an overrun, which ends the requests: the converter stopped, the
     * ring of claim_stream() started again at its first element, then the
     * hardware trigger armed or, with none, the group started. The
     * consumer's view is cleared by its owner (HardwareRing::clear()). False,
     * the converter stopped, where the engine refuses.
     */
    template <typename Engine, typename T, size_t N>
    static bool restart_stream(T (&ring)[N], typename C::DmaPriority priority = C::dma_level_loses) {
        if (!claim_stream<Engine>(ring, priority)) {
            return false;
        }
        if (cfg_.trigger_edge == AdcEdge::none) {
            start();
        }
        return true;
    }

    /**
     * For a configuration with AdcConfig::dma and one block at a time
     * (dma_continuous_requests off): the requests of the next block, which
     * the converter withholds after the DMA's last transfer until the DMA bit
     * is written 0 and then 1. The engine first, armed and started on the
     * block; then this, which stops the converter, drops what nobody took,
     * clears an overrun, turns the requests on and arms the hardware trigger;
     * then, with the software trigger, start(). False, nothing done, without
     * AdcConfig::dma.
     *
     * After a block that did not complete - its engine stopped, or an
     * overrun - stop() comes first of all, then the engine, then this: the
     * request of a datum nobody took still stands, and an engine started
     * before it falls would put that datum at the new block's head.
     */
    static bool request_block() {
        if (!cfg_.dma) {
            return false;
        }
        requests_off();
        requests_on();
        return true;
    }

private:
    static constexpr uint32_t default_spins = 0x10'0000u;

    // left_, the results a regular group still owes: 0 none, or nobody
    // counts; `endless` a continuous group; `triggered_many` a group that a
    // hardware trigger starts and that delivers several.
    static constexpr uint8_t endless = 0xFFu;
    static constexpr uint8_t triggered_many = 0xFEu;

    /// CR2 once the other group's software start, `taken`, has fallen. The
    /// hardware clears that bit "as soon as the conversion starts" (13.13.3),
    /// and a one written back over it a moment later would be a second start.
    /// Nothing pending, it is one load; otherwise the wait is the few cycles
    /// of ADCCLK from a start to its conversion.
    [[gnu::always_inline]] static uint32_t control_after(uint32_t taken) {
        Regs& r = regs();
        uint32_t control = r.CR2;
        for (uint32_t i = settle_looks_; (control & taken) != 0u && i != 0u; --i) {
            control = r.CR2;
        }
        return control & ~taken;
    }

    /// The word that clears `mask` in SR and nothing else.
    static constexpr uint32_t keep(uint32_t mask) { return AdcFlag::all & ~mask; }

    static constexpr uint32_t watchdog_bits = Cr1::awden | Cr1::jawden | Cr1::awdsgl | Cr1::awdch;
    static constexpr uint32_t interrupt_bits = Cr1::awdie | Cr1::eocie | Cr1::jeocie | Cr1::ovrie;
    /// What configure() leaves of CR1.
    static constexpr uint32_t cr1_kept = watchdog_bits | interrupt_bits;

    /// How far each enable of CR1 sits above its flag of SR.
    static constexpr uint32_t awd_up = Cr1::awdie.pos - Sr::awd.pos;
    static constexpr uint32_t eoc_up = Cr1::eocie.pos - Sr::eoc.pos;
    static constexpr uint32_t jeoc_up = Cr1::jeocie.pos - Sr::jeoc.pos;
    static constexpr uint32_t ovr_up = Cr1::ovrie.pos - Sr::ovr.pos;
    static_assert(Sr::jstrt.pos == Sr::jeoc.pos + 1u);

    /// Whether the pad is channel `ch` of this converter: the table's word
    /// where it knows the pad, the program's where no converter has it there.
    static constexpr bool pad_fits(char port, uint8_t pin, uint8_t ch) {
        if (C::pad_channel(n, port, pin) == ch) {
            return true;
        }
        for (uint8_t i = 1; i <= 3u; ++i) {
            if (C::pad_channel(i, port, pin) != 0xFFu) {
                return false;
            }
        }
        return true;
    }

    static bool list_valid(const uint8_t* order, uint8_t count, uint8_t most) {
        if (order == nullptr || count == 0u || count > most || (count > 1u && !cfg_.scan)) {
            return false;
        }
        for (uint8_t i = 0; i < count; ++i) {
            if (order[i] >= channels) {
                return false;
            }
        }
        return true;
    }

    /// group_, start_keeps_ and idle_, worked out when the configuration or the sequence is
    /// written. A group cut in pieces is counted by the
    /// longest: the count of its shorter last piece stays above 1 until the
    /// next start() or a stop().
    static void plan() {
        uint8_t results = 1;
        if (cfg_.continuous) {
            results = endless;
        } else if (cfg_.eoc_per_conversion) {
            const uint8_t ranks = cfg_.scan ? length_ : uint8_t{1};
            results = cfg_.discontinuous && cfg_.discontinuous_count < ranks ? cfg_.discontinuous_count : ranks;
        }
        group_ = results;
        start_keeps_ = keep(AdcFlag::overrun | AdcFlag::started |
                            (cfg_.auto_injected ? AdcFlag::injected_converted | AdcFlag::injected_started : 0u));
        idle_ = cfg_.trigger_edge != AdcEdge::none && results != 1u ? triggered_many : uint8_t{0};
        const uint8_t left = left_;
        if (left == 0u || left == triggered_many) {   // a group start() began keeps its count
            left_ = idle_;
        }
    }

    /// CR2 with nothing to start a conversion, and the converter off.
    static constexpr uint32_t quiet(uint32_t control) {
        return control & ~static_cast<uint32_t>(Cr2::adon | Cr2::swstart | Cr2::jswstart | Cr2::exten | Cr2::jexten);
    }
    /// The converter off long enough for any clock it has to see it, and
    /// nothing left of what it did: the DMA bit falls before the datum is
    /// dropped, for a request it raised falls with nothing else, and comes
    /// back as `control` has it.
    static void halt(uint32_t control) {
        Regs& r = regs();
        r.CR2 = quiet(control) & ~static_cast<uint32_t>(Cr2::dma);
        settle();
        touch(r.DR);
        r.SR = 0u;
        rewind();
        r.CR2 = quiet(control);
    }
    /// Each group back to its first rank, ADON clear (fact 2): the register
    /// that holds its length, written 0 and then as it was. A sequence that
    /// this does not modify has one rank and nothing to go back from.
    static void rewind() {
        Regs& r = regs();
        const uint32_t regular = r.SQR1;
        r.SQR1 = 0u;
        r.SQR1 = regular;
        const uint32_t injected = r.JSQR;
        r.JSQR = 0u;
        r.JSQR = injected;
    }
    /// The stabilization time in looks: no clock's counter, so no refusal.
    static void settle() {
        Regs& r = regs();
        for (uint32_t i = settle_looks_; i != 0u; --i) {
            touch(r.CR2);
        }
    }

    static void requests_off() {
        left_ = 0;
        halt(regs().CR2 & ~static_cast<uint32_t>(Cr2::dma | Cr2::dds));
    }
    /// ADON first, and only then the edges and the requests.
    static void requests_on() {
        Regs& r = regs();
        r.CR2 = r.CR2 | Cr2::adon;
        settle();
        left_ = idle_;
        r.CR2 = cr2_word(cfg_) | Cr2::adon;
    }

    static constexpr uint32_t cr1_word(const Config& c) {
        return Cr1::res.of(static_cast<uint32_t>(c.resolution)) | (c.scan ? Cr1::scan.mask : 0u) |
               (c.discontinuous ? Cr1::discen.mask | Cr1::discnum.of(c.discontinuous_count - 1u) : 0u) |
               (c.injected_discontinuous ? Cr1::jdiscen.mask : 0u) | (c.auto_injected ? Cr1::jauto.mask : 0u);
    }
    static constexpr uint32_t cr2_word(const Config& c) {
        return (c.left_aligned ? Cr2::align.mask : 0u) | (c.eoc_per_conversion ? Cr2::eocs.mask : 0u) |
               (c.dma ? Cr2::dma.mask : 0u) | (c.dma_continuous_requests ? Cr2::dds.mask : 0u) |
               (c.continuous ? Cr2::cont.mask : 0u) | Cr2::extsel.of(static_cast<uint32_t>(c.trigger)) |
               Cr2::exten.of(static_cast<uint32_t>(c.trigger_edge)) |
               Cr2::jextsel.of(static_cast<uint32_t>(c.injected_trigger)) |
               Cr2::jexten.of(static_cast<uint32_t>(c.injected_trigger_edge));
    }

    static inline Config cfg_{};
    static inline uint32_t settle_looks_ = 0;
    static inline uint8_t selected_ = 0;
    static inline uint8_t length_ = 1;
    static inline uint8_t group_ = 1;   ///< what start() loads into left_
    static inline uint8_t idle_ = 0;    ///< left_ with no software group running
    static inline uint32_t start_keeps_ =
        AdcFlag::all & ~(AdcFlag::overrun | AdcFlag::started);   ///< start()'s word for SR
    static inline volatile uint8_t left_ = 0;   ///< start()'s and result()'s, in two contexts
};

} // namespace brio
