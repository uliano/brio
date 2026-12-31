/*
 * adc.hpp (stm32g4)
 *
 * The STM32G4's analog-to-digital converters (RM0440 ch. 21). The block is
 * version 3 of ST's design and its driver is brio/st/adc_v3.hpp, which the
 * STM32H5 shares: read its opening comment for the types, the smallest use
 * and every rule of calling. This file states what the STM32G4 decides
 * around the block and gives the driver's types the names a program uses:
 *
 *   Adc<n>             converter n: ADC1 and ADC2 on every part, ADC3 on the
 *                      G471, G491 and G4A1 too, ADC3 to ADC5 on the G473,
 *                      G474, G483 and G484
 *   AdcCommon<n>       the common block: ADC1 and ADC2 share one, the others
 *                      the second
 *   AdcConfig, AdcClockConfig, AdcTrigger, AdcInjectedTrigger,
 *   AdcKernelClock, AdcInput
 *   AnalogIn<P, ch>    a pad; the channel defaults to the data sheet's map on
 *                      the STM32G474 (DS12288 table 12, adc_pads in
 *                      stm32g4/device_tables.hpp) and is the caller's to
 *                      state elsewhere
 *   AnalogDiff<P,N,ch> two pads as one differential channel
 *   AdcFactory         the factory's measurements
 *
 * The family's facts (docs/stm32g4/adc.md):
 *
 *  - The clock: 0.14 to 60 MHz in range 1 and 26 MHz at most in range 2
 *    (DS12288 table 66). 60 MHz is for ONE converter working: with all of
 *    them the table gives 52 MHz single-ended above 2.7 V, 42 MHz below it,
 *    56 MHz differential. init() holds a rate to 60 and 26 and knows
 *    neither the supply nor who else converts. At 170 MHz the default, HCLK
 *    / 4, gives 42.5 MHz.
 *  - The kernel road takes SYSCLK. The PLL's P output is not offered: the
 *    clock task leaves it off.
 *  - A pad can be one channel on one converter and another on the next (PB0
 *    is ADC1's 15 and ADC3's 12): AnalogIn<P> gives each converter its own.
 *  - The negative input of channel i is the pad of channel i + 1, where
 *    figures 84 to 88 give it one.
 *  - No pad is on channel 0, and no channel needs a switch of its own.
 *  - ADC1 and ADC2 share one interrupt vector (ADC1_2_IRQn): it runs both
 *    bodies.
 *  - The internal sources wake in 12 us (VREFINT's buffer, tstart_vrefint,
 *    table 20) and 120 us (the sensor, tSTART_CONT, table 81), and want 4
 *    and 5 us of sampling. Their factory values were taken at 3.0 V:
 *    VREFINT_CAL at 0x1FFF75AA, TS_CAL1 and TS_CAL2 at 0x1FFF75A8 and
 *    0x1FFF75CA (tables 5 and 6).
 *  - A stream's engine is a receive engine of stm32g4/dma.hpp, on either
 *    controller's any channel: the DMAMUX routes adc_dma_request() to it
 *    (table 93).
 *  - This stratum has no OPAMP driver, so the amplifiers' internal outputs are
 *    no AdcInput.
 *
 * The figures are DS12288 Rev 6's (the STM32G474); DS12589 Rev 6 (the G431)
 * and DS13122 Rev 4 (the G491) print the same clocks, start-up time and
 * factory addresses. The G411 and the G414, whose manual is not RM0440,
 * refuse every type here by name.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/adc_v3.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/dma_engine.hpp"
#include "stm32g4/flash.hpp"
#include "stm32g4/pin.hpp"

namespace brio {

/// RCC_CCIPR's ADC12SEL and ADC345SEL (7.4.26), one selector a block: 0
/// gives the converters no kernel clock, 1 the PLL's P output, which the
/// clock task leaves off.
enum class AdcKernelClock : uint8_t { sysclk = 2 };

/// The internal sources and what each needs (21.4.31 to 21.4.33).
enum class AdcInput : uint8_t { temperature, vrefint, vbat };

/// The regular group's triggers by name (tables 166 and 168). The two blocks
/// number them differently and do not reach the same ones, so a value holds
/// both codes: the low byte is EXTSEL's on ADC1 and ADC2, the high byte its
/// on ADC3 to ADC5, 0xFF where that block does not reach the trigger - and a
/// configuration that names it there is refused. A timer the part lacks
/// never triggers.
enum class AdcTrigger : uint16_t {
    tim1_oc1 = 0xFF00, tim1_oc2 = 0xFF01, tim1_oc3 = 0x0202, tim2_oc2 = 0xFF03, tim3_trgo = 0x0404,
    tim4_oc4 = 0xFF05, exti11 = 0xFF06, tim8_trgo = 0x0707, tim8_trgo2 = 0x0808, tim1_trgo = 0x0909,
    tim1_trgo2 = 0x0A0A, tim2_trgo = 0x0B0B, tim4_trgo = 0x0C0C, tim6_trgo = 0x0D0D, tim15_trgo = 0x0E0E,
    tim3_oc4 = 0xFF0F, tim20_trgo = 0x1010, tim20_trgo2 = 0x1111, tim20_oc1 = 0x1212, tim20_oc2 = 0xFF13,
    tim20_oc3 = 0xFF14, hrtim_adc_trg1 = 0x1515, hrtim_adc_trg3 = 0x1616, hrtim_adc_trg5 = 0x1717,
    hrtim_adc_trg6 = 0x1818, hrtim_adc_trg7 = 0x1919, hrtim_adc_trg8 = 0x1A1A, hrtim_adc_trg9 = 0x1B1B,
    hrtim_adc_trg10 = 0x1C1C, lptim_out = 0x1D1D, tim7_trgo = 0x1E1E, tim3_oc1 = 0x00FF, tim2_oc3 = 0x01FF,
    tim8_oc1 = 0x03FF, exti2 = 0x05FF, tim4_oc1 = 0x06FF, tim2_oc1 = 0x0FFF, hrtim_adc_trg2 = 0x13FF,
    hrtim_adc_trg4 = 0x14FF,
};

/// The injected group's (tables 167 and 169), in the same form for JEXTSEL.
enum class AdcInjectedTrigger : uint16_t {
    tim1_trgo = 0x0000, tim1_oc4 = 0x0101, tim2_trgo = 0x0202, tim2_oc1 = 0xFF03, tim3_oc4 = 0xFF04,
    tim4_trgo = 0x0505, exti15 = 0xFF06, tim8_oc4 = 0x0707, tim1_trgo2 = 0x0808, tim8_trgo = 0x0909,
    tim8_trgo2 = 0x0A0A, tim3_oc3 = 0xFF0B, tim3_trgo = 0x0C0C, tim3_oc1 = 0xFF0D, tim6_trgo = 0x0E0E,
    tim15_trgo = 0x0F0F, tim20_trgo = 0x1010, tim20_trgo2 = 0x1111, tim20_oc4 = 0xFF12,
    hrtim_adc_trg2 = 0x1313, hrtim_adc_trg4 = 0x1414, hrtim_adc_trg5 = 0x1515, hrtim_adc_trg6 = 0x1616,
    hrtim_adc_trg7 = 0x1717, hrtim_adc_trg8 = 0x1818, hrtim_adc_trg9 = 0x1919, hrtim_adc_trg10 = 0x1A1A,
    tim16_oc1 = 0xFF1B, lptim_out = 0x1D1D, tim7_trgo = 0x1E1E, tim8_oc2 = 0x03FF, tim4_oc3 = 0x04FF,
    tim4_oc4 = 0x06FF, tim1_oc3 = 0x0BFF, exti3 = 0x0DFF, tim20_oc2 = 0x12FF, hrtim_adc_trg1 = 0x1BFF,
    hrtim_adc_trg3 = 0x1CFF,
};

/// DS12288 table 66: fADC from 0.14 MHz to 60 MHz in range 1, one
/// converter working, and to 26 MHz in range 2.
inline constexpr uint32_t adc_min_hz = 140'000u;
inline constexpr uint32_t adc_max_hz = 60'000'000u;
inline constexpr uint32_t adc_max_range2_hz = 26'000'000u;

/// VREFINT_CAL, TS_CAL1 and TS_CAL2 (DS12288 tables 5 and 6): raw 12-bit
/// conversions ST took at VDDA = VREF+ = 3.0 V, the first two at 30 C, the
/// third at 130 C.
struct AdcFactory {
    AdcFactory() = delete;

    static constexpr uint16_t characterization_mv = 3000;
    static constexpr int16_t ts_cal1_celsius = 30;
    static constexpr int16_t ts_cal2_celsius = 130;
    static constexpr uint32_t vrefint_cal_address = 0x1FFF75AAu;
    static constexpr uint32_t ts_cal1_address = 0x1FFF75A8u;
    static constexpr uint32_t ts_cal2_address = 0x1FFF75CAu;

    static uint16_t vrefint_cal() { return read(vrefint_cal_address); }
    static uint16_t ts_cal1() { return read(ts_cal1_address); }
    static uint16_t ts_cal2() { return read(ts_cal2_address); }

    /// Whether the words look like measurements: VREFINT_CAL inside the band
    /// table 20's VREFINT (1.182 to 1.232 V) gives at 3.0 V (1613 to 1683
    /// counts, table 6's 10 mV of supply widening it to 1608 and 1688), and
    /// TS_CAL2 above TS_CAL1 (the sensor's slope is positive, table 81).
    static bool plausible() {
        const uint16_t v = vrefint_cal();
        return v >= 1608u && v <= 1688u && ts_cal2() > ts_cal1() && ts_cal1() != 0u;
    }

private:
    static uint16_t read(uint32_t address) { return *reinterpret_cast<const volatile uint16_t*>(address); }
};

/// The STM32G4's converters (AdcV3Chip).
struct Stm32g4Adc : Stm32g4Chip {
    using Trigger = AdcTrigger;
    using InjectedTrigger = AdcInjectedTrigger;
    using KernelClock = AdcKernelClock;
    using Input = AdcInput;
    using Factory = AdcFactory;

    /// Channels 0 to 18: RM0440 21.7.7 ends at SMP18.
    static constexpr uint8_t channels = 19;

    static constexpr bool present(uint8_t n) { return rm0440_part && adc_present(n); }
    [[gnu::always_inline]] static AdcV3Regs::Block<Word>& regs(uint8_t n) {
        return block_at<AdcV3Regs::Block<Word>>(adc_base(n));
    }
    [[gnu::always_inline]] static AdcCommonV3Regs::Block<Word>& common_regs(uint8_t n) {
        return block_at<AdcCommonV3Regs::Block<Word>>(adc_common_base(n));
    }
    static constexpr IRQn_Type irq(uint8_t n) { return adc_irq(n); }
    static constexpr uint8_t dma_request(uint8_t n) { return adc_dma_request(n); }

    static constexpr uint8_t block_first(uint8_t n) { return n <= 2u ? uint8_t{1} : uint8_t{3}; }
    static constexpr uint8_t block_last(uint8_t n) {
        return n <= 2u ? uint8_t{2} : (adc_present(5) ? uint8_t{5} : uint8_t{3});
    }
    /// RM0440 21.4.26: OVR is set "if the EOC flag is still 1 at the time when
    /// a new conversion completes", and the watchdogs compare "after offset and
    /// gain compensation".
    static constexpr uint8_t data_stages = 1;
    static constexpr bool watchdog_after_offset = true;
    /// ADC1 with ADC2, ADC3 with ADC4 (table 161); ADC5 is in no pair.
    static constexpr uint8_t pair_master(uint8_t n) {
        return n <= 2u ? uint8_t{1} : (n <= 4u && adc_present(4) ? uint8_t{3} : uint8_t{0});
    }

    static void bus_clock(uint8_t n, bool on) { Rcc::ahb2_clock(adc_clock_mask(n), on); }
    static bool bus_clock(uint8_t n) { return Rcc::ahb2_clock(adc_clock_mask(n)); }
    static void reset(uint8_t n) { Rcc::ahb2_reset(adc_reset_mask(n)); }

    static constexpr AdcTrigger trigger_default = AdcTrigger::tim1_trgo;
    static constexpr AdcInjectedTrigger injected_trigger_default = AdcInjectedTrigger::tim1_trgo;
    static constexpr uint8_t trigger_code(uint8_t n, AdcTrigger t) { return code(n, static_cast<uint16_t>(t)); }
    static constexpr uint8_t injected_trigger_code(uint8_t n, AdcInjectedTrigger t) {
        return code(n, static_cast<uint16_t>(t));
    }
    static constexpr bool trigger_known(AdcTrigger t) {
        return trigger_code(1, t) != 0xFFu || trigger_code(3, t) != 0xFFu;
    }

    /// The clock task runs HCLK at SYSCLK.
    template <typename Clock>
    static constexpr uint32_t hclk_hz = Clock::hz;
    template <typename Clock>
    static constexpr uint32_t kernel_hz(AdcKernelClock s) {
        return s == AdcKernelClock::sysclk ? Clock::hz : 0u;
    }
    template <typename Clock>
    static constexpr bool rate_valid(uint32_t hz) {
        return hz >= adc_min_hz && hz <= (Clock::regime == PowerRegime::range2 ? adc_max_range2_hz : adc_max_hz);
    }
    static constexpr AdcKernelClock kernel_default = AdcKernelClock::sysclk;
    static constexpr bool kernel_known(AdcKernelClock s) { return s == AdcKernelClock::sysclk; }
    static bool kernel_allowed(AdcKernelClock s) { return kernel_known(s); }
    static void kernel_select(uint8_t n, AdcKernelClock s) {
        Rcc::kernel_clock(adc_clock_select_pos(n), static_cast<uint32_t>(s));
    }

    /// tADCVREG_STUP, 20 us at most (DS12288 table 66).
    static constexpr uint32_t regulator_us = 20;

    static constexpr bool pad_map_read(uint8_t) { return adc_pad_map_read; }
    static constexpr uint8_t pad_channel(uint8_t n, char port, uint8_t pin) { return adc_pad_channel(n, port, pin); }
    static constexpr uint8_t pad_negative_of(uint8_t n, char port, uint8_t pin) {
        return adc_pad_negative_of(n, port, pin);
    }
    static constexpr uint8_t pad_default_channel(char port, uint8_t pin) {
        for (uint8_t n = 1; n <= 5u; ++n) {
            if (const uint8_t ch = adc_pad_channel(n, port, pin); ch != 0xFFu) {
                return ch;
            }
        }
        return 0xFFu;
    }
    static constexpr bool pad_takes(char port, uint8_t pin, uint8_t ch) {
        for (uint8_t n = 1; n <= 5u; ++n) {
            if (ch != 0xFFu && adc_pad_channel(n, port, pin) == ch) {
                return true;
            }
        }
        return false;
    }
    static constexpr bool pad_pairs(char port, uint8_t pin, uint8_t ch) {
        for (uint8_t n = 1; n <= 5u; ++n) {
            if (ch != 0xFFu && adc_pad_negative_of(n, port, pin) == ch) {
                return true;
            }
        }
        return false;
    }
    /// Pads are on 1 to 17; 18 is an internal source's on every converter
    /// (figures 84 to 88).
    static constexpr bool channel_external(uint8_t ch) { return ch >= 1u && ch <= 17u; }
    static constexpr uint32_t differential_channels = 0x0'FFFEu;   // 1 to 15, on one converter or another
    static constexpr bool channel_differential(uint8_t n, uint8_t ch) {
        return ch < channels && (adc_differential_channels(n) & (1u << ch)) != 0u;
    }
    static constexpr uint32_t shadowed(uint8_t owner, uint8_t seer, uint32_t dif) {
        return adc_shadowed_channels(owner, seer, dif);
    }
    static constexpr uint8_t channel0_switch(uint8_t) { return 0; }

    /// Figures 84 to 88: the sensor on ADC1 and ADC5, VBAT/3 on ADC1, ADC5
    /// and - on a category 3 part - ADC3, VREFINT on all but ADC2.
    static constexpr uint8_t input_channel(uint8_t n, AdcInput in) {
        if (!adc_present(n)) {
            return 0xFFu;
        }
        switch (in) {
            case AdcInput::temperature: return n == 1u ? uint8_t{16} : (n == 5u ? uint8_t{4} : uint8_t{0xFF});
            case AdcInput::vbat:
                return n == 1u || n == 5u || (n == 3u && rm0440_category == 3u) ? uint8_t{17} : uint8_t{0xFF};
            case AdcInput::vrefint: return n != 2u ? uint8_t{18} : uint8_t{0xFF};
            default: return 0xFFu;
        }
    }
    static constexpr AdcWakeBy input_wake(AdcInput in) {
        switch (in) {
            case AdcInput::vrefint: return {AdcWake::vrefint};
            case AdcInput::temperature: return {AdcWake::temperature};
            case AdcInput::vbat: return {AdcWake::battery};
            default: return {};
        }
    }

    template <typename Engine, typename Ring>
    static void arm_ring(volatile void* data, uint8_t request, Ring& ring, DmaPriority level) {
        Engine::arm(data, request, ring, level);
    }

private:
    /// One block's half of a trigger: 31 is reserved in all four tables.
    static constexpr uint8_t code(uint8_t n, uint16_t both) {
        const uint8_t c = static_cast<uint8_t>(n <= 2u ? both : both >> 8);
        return c <= 30u ? c : uint8_t{0xFF};
    }
};

static_assert(AdcV3Chip<Stm32g4Adc>);

// ---- the names a program uses ------------------------------------------------------

using AdcConfig = AdcV3Config<Stm32g4Adc>;
using AdcClockConfig = AdcV3ClockConfig<Stm32g4Adc>;

template <uint8_t n>
using AdcCommon = AdcCommonV3<Stm32g4Adc, n>;
template <uint8_t n>
using Adc = AdcV3<Stm32g4Adc, n>;

template <class P, uint8_t ch = Stm32g4Adc::pad_default_channel(P::port_letter, P::pin_number)>
using AnalogIn = AdcV3In<Stm32g4Adc, P, ch>;
template <class Pos, class Neg, uint8_t ch = Stm32g4Adc::pad_default_channel(Pos::port_letter, Pos::pin_number)>
using AnalogDiff = AdcV3Diff<Stm32g4Adc, Pos, Neg, ch>;

} // namespace brio
