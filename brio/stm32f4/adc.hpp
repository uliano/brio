/*
 * adc.hpp (stm32f4)
 *
 * The STM32F4's analog-to-digital converters: the names a program uses, and
 * what this family decides around the block. The block itself is version 1
 * of ST's ADC and its driver is brio/st/adc_v1.hpp, whose opening comment
 * says who calls what, from which context and what waits; how to use it is
 * docs/st/adc_v1.md, and what the STM32F4 decides docs/stm32f4/adc.md. The
 * smallest use, one conversion of a pad:
 *
 *     using Adc1 = brio::Adc<1>;
 *     using In4 = brio::AnalogIn<brio::Pin<'A', 4>>;   // channel 4
 *     In4::claim();                                    // analog mode
 *     Adc1::init(clock, brio::AdcConfig{});            // after the clock and Ticker::init()
 *     Adc1::sample_time(In4::channel, brio::AdcSampleTime::cycles480);
 *     Adc1::select(In4{});
 *     uint16_t counts;
 *     if (Adc1::read(counts)) { ... }
 *
 * The names: Adc<n>, one converter; AdcCommon, what they share; AnalogIn<Pin,
 * channel>, a pad; AdcConfig, AdcTrigger, AdcInjectedTrigger, AdcInput and
 * AdcFactory. Everything written here is a type, a constant or a constant
 * expression, but for the factory's words (a load each) and the verbs of
 * the table, Stm32f4Adc, which the driver calls and a program does not.
 *
 * What is this family's:
 *
 *  - ONE CONVERTER OR THREE. The F401, F410, F411, F412 and F413/F423 have
 *    ADC1 alone; the F405 class, the F42x/F43x, the F446 and the F469/F479
 *    have three. The device header says it. One reset line and one
 *    interrupt vector serve them all, ADC_IRQHandler: it asks each
 *    converter's isr().
 *  - THE CLOCK is PCLK2 divided by 2, 4, 6 or 8, at most 36 MHz from 2.4 V
 *    and 18 MHz below (the data sheets' table of ADC characteristics):
 *    init()'s third argument is the ceiling, and a program on a low supply
 *    gives adc_max_hz_low_supply.
 *  - THE REFERENCE is a pad: no buffer, no selector. VREF+ is VDDA on every
 *    board of this tree, and Adc<1>::vdda_mv() measures it.
 *  - A DMA REQUEST IS A CELL of the controller's mapping table and not a
 *    number: ADC1 is DMA2's stream 0 or 4 on channel 0, ADC2 stream 2 or 3 on
 *    channel 1, ADC3 stream 0 or 1 on channel 2.
 *
 * Errata: "ADC sequencer modification during conversion" (ES0206 2.5.1,
 * ES0298 2.6.1, ES0287 2.4.1) is answered by the driver, whose sequence
 * verbs refuse while a group converts. "Internal noise impacting the ADC
 * accuracy" (2.2.8 in the three) asks for the flash prefetch off, both caches
 * on and an average: stm32f4/flash.hpp owns those bits and the application
 * decides; what each choice costs is measured in docs/stm32f4/adc.md.
 */

#pragma once

#include <stdint.h>

#include <span>

#include "stm32f4xx.h"

#include "st/adc_v1.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/delay.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "util/analog.hpp"
#include "util/clock.hpp"

namespace brio {

// ---- the reference -----------------------------------------------------------------

/// VREF+ is a pad and nothing selects it: one enumerator, so that the
/// vocabulary of util/analog.hpp has the shape it has on every target.
enum class Ref : uint8_t { vref_pin };

/// What the pad carries is the board's. `Adc<1>::vdda_mv()` measures it.
constexpr uint16_t ref_mv(Ref, uint16_t vref_pin_mv = 3300) { return vref_pin_mv; }

// ---- the clock's limits --------------------------------------------------------------

/// The data sheets' fADC (DS10693 table 74, and the same table of the
/// STM32F429's and the STM32F411's): from 2.4 V, below it, and the least.
inline constexpr uint32_t adc_max_hz = 36'000'000u;
inline constexpr uint32_t adc_max_hz_low_supply = 18'000'000u;
inline constexpr uint32_t adc_min_hz = 600'000u;

/// The divider init() takes at the higher supply.
constexpr AdcPrescaler adc_prescaler_for(uint32_t pclk2_hz) { return adc_prescaler_for(pclk2_hz, adc_max_hz); }

/// Whether this device has the converters a mode joins.
constexpr bool adc_multi_valid(AdcMulti m) { return adc_multi_valid(m, adc_instances()); }

// ---- the triggers ----------------------------------------------------------------------

/// CR2.EXTSEL, RM0090 table 68: the sixteen regular triggers. Fifteen are a
/// timer's capture/compare or TRGO output and the last is a pad's EXTI
/// line; which of them carry a signal is a per-part question the TIMERS
/// answer (`adc_trigger_valid()`).
enum class AdcTrigger : uint8_t {
    tim1_cc1 = 0, tim1_cc2 = 1, tim1_cc3 = 2, tim2_cc2 = 3,
    tim2_cc3 = 4, tim2_cc4 = 5, tim2_trgo = 6, tim3_cc1 = 7,
    tim3_trgo = 8, tim4_cc4 = 9, tim5_cc1 = 10, tim5_cc2 = 11,
    tim5_cc3 = 12, tim8_cc1 = 13, tim8_trgo = 14, exti11 = 15,
};

/// CR2.JEXTSEL, RM0090 table 69: the sixteen injected triggers, other
/// events of the same timers and EXTI line 15.
enum class AdcInjectedTrigger : uint8_t {
    tim1_cc4 = 0, tim1_trgo = 1, tim2_cc1 = 2, tim2_trgo = 3,
    tim3_cc2 = 4, tim3_cc4 = 5, tim4_cc1 = 6, tim4_cc2 = 7,
    tim4_cc3 = 8, tim4_trgo = 9, tim5_cc4 = 10, tim5_trgo = 11,
    tim8_cc2 = 12, tim8_cc3 = 13, tim8_cc4 = 14, exti15 = 15,
};

/// The EXTI lines the last code of each table names - stated here so that
/// an application arming one never spells the number itself.
inline constexpr uint8_t adc_regular_exti_line = 11;
inline constexpr uint8_t adc_injected_exti_line = 15;

/// Which timer a regular trigger code names, 0 for the EXTI one.
constexpr uint8_t adc_trigger_timer(AdcTrigger t) {
    switch (t) {
        case AdcTrigger::tim1_cc1:
        case AdcTrigger::tim1_cc2:
        case AdcTrigger::tim1_cc3: return 1;
        case AdcTrigger::tim2_cc2:
        case AdcTrigger::tim2_cc3:
        case AdcTrigger::tim2_cc4:
        case AdcTrigger::tim2_trgo: return 2;
        case AdcTrigger::tim3_cc1:
        case AdcTrigger::tim3_trgo: return 3;
        case AdcTrigger::tim4_cc4: return 4;
        case AdcTrigger::tim5_cc1:
        case AdcTrigger::tim5_cc2:
        case AdcTrigger::tim5_cc3: return 5;
        case AdcTrigger::tim8_cc1:
        case AdcTrigger::tim8_trgo: return 8;
        default: return 0;
    }
}

constexpr uint8_t adc_trigger_timer(AdcInjectedTrigger t) {
    switch (t) {
        case AdcInjectedTrigger::tim1_cc4:
        case AdcInjectedTrigger::tim1_trgo: return 1;
        case AdcInjectedTrigger::tim2_cc1:
        case AdcInjectedTrigger::tim2_trgo: return 2;
        case AdcInjectedTrigger::tim3_cc2:
        case AdcInjectedTrigger::tim3_cc4: return 3;
        case AdcInjectedTrigger::tim4_cc1:
        case AdcInjectedTrigger::tim4_cc2:
        case AdcInjectedTrigger::tim4_cc3:
        case AdcInjectedTrigger::tim4_trgo: return 4;
        case AdcInjectedTrigger::tim5_cc4:
        case AdcInjectedTrigger::tim5_trgo: return 5;
        case AdcInjectedTrigger::tim8_cc2:
        case AdcInjectedTrigger::tim8_cc3:
        case AdcInjectedTrigger::tim8_cc4: return 8;
        default: return 0;
    }
}

/// Whether this device has what a trigger code names. RM0383 table 42
/// spells the F411's two TIM8 codes "Reserved" and the F410 loses most of
/// the table - and the reserve reads that off the TIMERS' own base
/// macros rather than off a per-part list. The EXTI codes are every
/// part's.
constexpr bool adc_trigger_valid(AdcTrigger t) {
    const uint8_t tim = adc_trigger_timer(t);
    return tim == 0u || tim_present(tim);
}

constexpr bool adc_trigger_valid(AdcInjectedTrigger t) {
    const uint8_t tim = adc_trigger_timer(t);
    return tim == 0u || tim_present(tim);
}

// ---- the inputs ----------------------------------------------------------------------------

/// The three sources that are not pads, as TAGS and not as channel
/// numbers: the temperature sensor sits on channel 16 in one part class
/// and on 18 in the others (RM0090 13.3.3), so a numeric enumerator would
/// be a per-part lie. `adc_input_channel()` is the reserve's answer.
enum class AdcInput : uint8_t { temperature, vrefint, vbat };

/// The channel `in` reaches on THIS part, 0xFF where the reserve does not
/// know the class (see stm32f4/device_tables.hpp: the manual is the only
/// authority and only four classes' are on the desk).
constexpr uint8_t adc_input_channel(AdcInput in) {
    constexpr AdcInternalFacts f = adc_internal_facts();
    switch (in) {
        case AdcInput::temperature: return f.temperature_channel;
        case AdcInput::vrefint: return f.vrefint_channel;
        case AdcInput::vbat: return f.vbat_channel;
        default: return 0xFFu;
    }
}

constexpr bool adc_input_valid(AdcInput in) { return adc_input_channel(in) < adc_channel_count; }

/**
 * The ADC1/ADC2 pad map, and it is a DATASHEET table with no header
 * symbol: DS10693 table 11, the F429 datasheet's table 12 and DS10314's
 * table 9 all give the same sixteen - PA0..PA7 are IN0..IN7, PB0 and PB1
 * are IN8 and IN9, PC0..PC5 are IN10..IN15 - and the first four are
 * ADC3's too. Anything else (ADC3's IN4..IN9, IN14 and IN15, which live
 * on port F) is stated by the caller, exactly as stm32f4/pin.hpp's AF
 * numbers are: the device header carries no analog pin table at all, so
 * the bench is the check.
 *
 * 0xFF for a pad that is not one of the sixteen.
 */
constexpr uint8_t adc12_channel_of(char port, uint8_t pin) {
    if (port == 'A' && pin <= 7u) {
        return pin;
    }
    if (port == 'B' && pin <= 1u) {
        return static_cast<uint8_t>(8u + pin);
    }
    if (port == 'C' && pin <= 5u) {
        return static_cast<uint8_t>(10u + pin);
    }
    return 0xFFu;
}

/// ADC3's own map (the same three datasheets, which agree): IN0..IN3 on
/// PA0..PA3 and IN10..IN13 on PC0..PC3 as for the other two, and IN4..IN9
/// plus IN14/IN15 on port F, which only the big packages bond.
constexpr uint8_t adc3_channel_of(char port, uint8_t pin) {
    if (port == 'A' && pin <= 3u) {
        return pin;
    }
    if (port == 'C' && pin <= 3u) {
        return static_cast<uint8_t>(10u + pin);
    }
    if (port == 'F') {
        switch (pin) {
            case 3: return 9;
            case 4: return 14;
            case 5: return 15;
            case 6: return 4;
            case 7: return 5;
            case 8: return 6;
            case 9: return 7;
            case 10: return 8;
            default: return 0xFFu;
        }
    }
    return 0xFFu;
}

// ---- the factory's measurements --------------------------------------------------------------

/**
 * The three numbers ST measured on this die and left in the system
 * memory: DS10693 tables 81 and 84, the F429 datasheet's and DS10314's
 * twins - all three at the SAME addresses and the SAME conditions, which
 * is why one struct serves the family.
 *
 * They are ADC RESULTS at VDDA = VREF+ = 3.3 V (note the difference from
 * the STM32G0, whose points are taken at 3.0 V), the temperature ones at
 * 30 and 110 degrees. Nothing is written back anywhere: they are the
 * arithmetic's input, and `Adc<1>::vdda_mv()` / `temperature_centi_c()`
 * are the whole of their purpose.
 *
 * No device header of this pack declares the addresses, which is why they
 * are spelled here - the peripheral that uses a number owns it.
 */
struct AdcFactory {
    static constexpr uint16_t characterization_mv = 3300;
    static constexpr int16_t ts_cal1_celsius = 30;
    static constexpr int16_t ts_cal2_celsius = 110;

    static constexpr uint32_t vrefint_cal_address = 0x1FFF7A2AUL;
    static constexpr uint32_t ts_cal1_address = 0x1FFF7A2CUL;
    static constexpr uint32_t ts_cal2_address = 0x1FFF7A2EUL;

    static uint16_t vrefint_cal() { return read(vrefint_cal_address); }
    static uint16_t ts_cal1() { return read(ts_cal1_address); }
    static uint16_t ts_cal2() { return read(ts_cal2_address); }

    /// A blank or erased pair reads 0xFFFF and a zero would divide by
    /// nothing, so every consumer asks first - and so does a part class
    /// whose manual nobody read, where the channels themselves are a
    /// guess (stm32f4/device_tables.hpp).
    static bool plausible() {
        if (!adc_internal_facts().known) {
            return false;
        }
        const uint16_t v = vrefint_cal();
        const uint16_t a = ts_cal1();
        const uint16_t b = ts_cal2();
        return v != 0u && v != 0xFFFFu && a != 0u && a != 0xFFFFu && b != 0u && b != 0xFFFFu &&
               a != b;
    }

    /// The datasheet's OTHER answer for the temperature - the typical
    /// slope and the voltage at 25 degrees (the temperature sensor
    /// characteristics table: 2.5 mV/C, 760 mV) - kept beside the
    /// calibration because it is what a part with no calibration values
    /// would have to use, and because the two disagreeing is a finding.
    static constexpr uint16_t typical_v25_mv = 760;
    static constexpr uint16_t typical_slope_uv_per_c = 2500;

private:
    static uint16_t read(uint32_t address) {
        return *reinterpret_cast<const volatile uint16_t*>(address);
    }
};

// ---- the chip's table ---------------------------------------------------------------------

/// The STM32F4's answers to AdcV1Chip (brio/st/adc_v1.hpp).
struct Stm32f4Adc : Stm32f4Chip {
    using Trigger = AdcTrigger;
    using InjectedTrigger = AdcInjectedTrigger;
    using Input = AdcInput;
    using Factory = AdcFactory;

    static constexpr uint8_t converters = adc_instances();
    static constexpr bool present(uint8_t n) { return adc_present(n); }
    static AdcV1Regs::Block<Word>& regs(uint8_t n) { return block_at<AdcV1Regs::Block<Word>>(adc_base(n)); }
    static AdcCommonV1Regs::Block<Word>& common_regs() {
        return block_at<AdcCommonV1Regs::Block<Word>>(adc_common_base());
    }

    static constexpr Irq adc_line = adc_irq();
    /// The request is in the engine's type here (Stm32f4Chip::arm_engine).
    static constexpr uint8_t dma_request(uint8_t) { return 0; }

    static void bus_clock(uint8_t n, bool on) { Rcc::apb2_clock(adc_clock_mask(n), on); }
    static bool bus_clock(uint8_t n) { return Rcc::apb2_clock(adc_clock_mask(n)); }
    static void reset_all() { Rcc::apb2_reset(adc_reset_mask); }

    static constexpr uint32_t max_hz = adc_max_hz;
    static constexpr uint32_t min_hz = adc_min_hz;
    /// tSTAB is 3 us at most, the sensor's and VREFINT's start-up 10 us
    /// (DS10693 tables 74, 80 and 83): the converter's alone is spent.
    static constexpr uint32_t stabilization_us = 4;

    static constexpr bool trigger_valid(AdcTrigger t) { return adc_trigger_valid(t); }
    static constexpr bool trigger_valid(AdcInjectedTrigger t) { return adc_trigger_valid(t); }

    static constexpr uint8_t pad_channel(uint8_t n, char port, uint8_t pin) {
        return n == 3u ? adc3_channel_of(port, pin) : adc12_channel_of(port, pin);
    }
    static constexpr uint8_t pad_default_channel(char port, uint8_t pin) { return adc12_channel_of(port, pin); }

    static constexpr uint8_t input_channel(AdcInput in) { return adc_input_channel(in); }
    static constexpr uint8_t vbat_divider = adc_internal_facts().vbat_divider;
    static constexpr bool sensor_shares_vbat = adc_internal_facts().sensor_shares_vbat;

    template <typename Clock>
    static constexpr uint32_t bus_hz = apb_hz(Clock{}, true);

    template <typename Engine>
    static constexpr bool engine_placed(uint8_t n) {
        return adc_dma_placement_valid(n, Engine::controller, Engine::stream, Engine::channel);
    }
    /// The circular binding of stm32f4/dma.hpp's receive engine, which is
    /// its start too.
    template <typename Engine, typename T, size_t N>
    static bool arm_ring(volatile void* data, uint8_t, T (&ring)[N], DmaPriority level) {
        return Engine::arm(data, std::span<T>(ring), level);
    }
};

static_assert(AdcV1Chip<Stm32f4Adc>);

// ---- the names a program uses ----------------------------------------------------------------

using AdcConfig = AdcV1Config<Stm32f4Adc>;
using AdcCommon = AdcCommonV1<Stm32f4Adc>;
template <uint8_t n>
using Adc = AdcV1<Stm32f4Adc, n>;
template <class P, uint8_t channel = adc12_channel_of(P::port_letter, P::pin_number)>
using AnalogIn = AdcV1In<Stm32f4Adc, P, channel>;

} // namespace brio
