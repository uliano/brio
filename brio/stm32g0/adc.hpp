/*
 * adc.hpp (stm32g0)
 *
 * The STM32G0's analog-to-digital converter (RM0444 ch. 15): one on every
 * part of the family. The block is version 2 of ST's design and its driver
 * is brio/st/adc_v2.hpp: read its opening comment for the types, the smallest
 * use and every rule of calling. This file states what the STM32G0 decides
 * around the block and gives the driver's types the names a program uses:
 *
 *   Adc               the converter, a monostate
 *   AdcConfig, AdcTrigger, AdcAsyncSource, AdcInput
 *   AnalogIn<P, ch>   a pad handed to a channel; no device header carries the
 *                     number, so the caller states the data sheet's (DS13560
 *                     table 12, "additional functions")
 *   AdcFactory        the factory's measurements
 *
 * The family's facts (docs/stm32g0/adc.md):
 *
 *  - The clock: 0.14 to 35 MHz (DS13560 table 62; 16 MHz at most in voltage
 *    range 2, which no clock of a range 2 bus passes). At 64 MHz the default,
 *    PCLK / 2, gives 32 MHz.
 *  - The converter's vector is the comparators' too where the part has them:
 *    a program binds BRIO_STM32G0_ADC1_HANDLER, whatever its part calls it.
 *  - Channels 12, 13 and 14 are the sensor, VREFINT and VBAT / 3; the others
 *    are pads, and which are bonded is the package's.
 *  - The STM32G030, G050, G070 and G0B0 data sheets give no TS_CAL2: there
 *    temperature_centi_c() may have nothing to work from.
 *
 * VREF+, the rail the converter measures against, is stm32g0/vref.hpp's.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/adc_v2.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/vref.hpp"

namespace brio {

/// RCC_CCIPR.ADCSEL (5.4.21): the asynchronous clock's source. The PLL's P
/// output is not one the clock task raises: a configuration naming it is
/// refused while it is off, and its rate is the program's to state.
enum class AdcAsyncSource : uint8_t { sysclk = 0, pllp = 1, hsi16 = 2 };

/// CFGR1.EXTSEL (table 73). A configuration naming a timer the part lacks is
/// refused.
enum class AdcTrigger : uint8_t {
    tim1_trgo2 = 0, tim1_cc4 = 1, tim2_trgo = 2, tim3_trgo = 3,
    tim15_trgo = 4, tim6_trgo = 5, tim4_trgo = 6, exti11 = 7,
};

/// The three channels that are not pads (15.3.8), by number.
enum class AdcInput : uint8_t {
    temperature = 12,
    vrefint = 13,
    vbat = 14,
};

constexpr bool adc_input_valid(AdcInput in) {
    switch (in) {
        case AdcInput::temperature: return adc_temperature_channel() != 0xFF;
        case AdcInput::vrefint: return adc_vrefint_channel() != 0xFF;
        case AdcInput::vbat: return adc_vbat_channel() != 0xFF;
        default: return false;
    }
}

/// DS13560 table 62: fADC in voltage range 1, and the ceiling in range 2.
inline constexpr uint32_t adc_min_hz = 140'000u;
inline constexpr uint32_t adc_max_hz = 35'000'000u;
inline constexpr uint32_t adc_max_hz_range2 = 16'000'000u;

/// VREFINT_CAL, TS_CAL1 and TS_CAL2 (DS13560 tables 5 and 6): raw 12-bit
/// conversions ST took on this die at VDDA = VREF+ = 3.0 V, the first two at
/// 30 C, the third at 130 C. A blank word reads 0 here. Plain loads, legal
/// from any context.
struct AdcFactory {
    AdcFactory() = delete;

    static constexpr uint16_t characterization_mv = 3000;
    static constexpr int16_t ts_cal1_celsius = 30;
    static constexpr int16_t ts_cal2_celsius = 130;

    static uint16_t vrefint_cal() { return read(0x1FFF75AAu); }
    static uint16_t ts_cal1() { return read(0x1FFF75A8u); }
    static uint16_t ts_cal2() { return read(0x1FFF75CAu); }

    /// Whether all three were written, TS_CAL2 above TS_CAL1 (the sensor's
    /// slope is positive). vdda_mv() needs the first alone.
    static bool plausible() { return vrefint_cal() != 0u && ts_cal1() != 0u && ts_cal2() > ts_cal1(); }

private:
    static uint16_t read(uint32_t address) {
        const uint16_t v = *reinterpret_cast<const volatile uint16_t*>(address);
        return v == 0xFFFFu ? uint16_t{0} : v;
    }
};

/// The STM32G0's converter (AdcV2Chip).
struct Stm32g0Adc : Stm32g0Chip {
    using Trigger = AdcTrigger;
    using AsyncSource = AdcAsyncSource;
    using Input = AdcInput;
    using Factory = AdcFactory;

    static constexpr uint8_t channels = adc_channels();
    /// Table 55: request 5 of the DMAMUX.
    static constexpr uint8_t dma_request = 5;

    static constexpr bool present() { return adc_present(); }
    [[gnu::always_inline]] static AdcV2Regs::Block<Word>& regs() {
        return block_at<AdcV2Regs::Block<Word>>(adc_base());
    }
    static constexpr IRQn_Type irq() { return adc_irq(); }
    static constexpr bool channel_external(uint8_t ch) {
        return ch < channels && ch != adc_temperature_channel() && ch != adc_vrefint_channel() &&
               ch != adc_vbat_channel();
    }

    static void bus_clock(bool on) { Rcc::apb2_clock(adc_clock_mask(), on); }
    static bool bus_clock() { return Rcc::apb2_clock(adc_clock_mask()); }
    static void reset() { Rcc::apb2_reset(adc_reset_mask()); }

    static constexpr AdcTrigger trigger_default = AdcTrigger::tim1_trgo2;
    static constexpr uint8_t trigger_code(AdcTrigger t) {
        switch (t) {
            case AdcTrigger::tim1_trgo2:
            case AdcTrigger::tim1_cc4: return on_timer(1, t);
            case AdcTrigger::tim2_trgo: return on_timer(2, t);
            case AdcTrigger::tim3_trgo: return on_timer(3, t);
            case AdcTrigger::tim15_trgo: return on_timer(15, t);
            case AdcTrigger::tim6_trgo: return on_timer(6, t);
            case AdcTrigger::tim4_trgo: return on_timer(4, t);
            case AdcTrigger::exti11: return static_cast<uint8_t>(t);
            default: return 0xFFu;
        }
    }

    static constexpr AdcAsyncSource async_default = AdcAsyncSource::hsi16;
    static constexpr bool async_known(AdcAsyncSource s) { return static_cast<uint8_t>(s) <= 2u; }
    static bool async_running(AdcAsyncSource s) {
        switch (s) {
            case AdcAsyncSource::sysclk: return true;
            case AdcAsyncSource::pllp:
                return (RCC->CR & RCC_CR_PLLRDY) != 0u && (RCC->PLLCFGR & RCC_PLLCFGR_PLLPEN) != 0u;
            case AdcAsyncSource::hsi16: return Rcc::hsi_ready();
            default: return false;
        }
    }
    /// The clock task runs the core and the bus at SYSCLK.
    static constexpr bool async_is_core(AdcAsyncSource s) { return s == AdcAsyncSource::sysclk; }
    static constexpr uint32_t async_hz(AdcAsyncSource s, uint32_t core_hz, uint32_t stated) {
        return s == AdcAsyncSource::sysclk ? core_hz : (s == AdcAsyncSource::hsi16 ? 16'000'000u : stated);
    }
    static void async_select(AdcAsyncSource s) {
        Rcc::kernel_clock(RCC_CCIPR_ADCSEL_Pos, static_cast<uint8_t>(s));
    }
    static AdcAsyncSource async_selected() {
        return static_cast<AdcAsyncSource>(Rcc::kernel_clock(RCC_CCIPR_ADCSEL_Pos));
    }
    static bool pclk_duty_ok() { return Rcc::bus_prescalers_are_unity(); }

    static constexpr uint32_t min_hz = adc_min_hz;
    static constexpr uint32_t max_hz = adc_max_hz;
    /// tADCVREG_STUP, 20 us at most (DS13560 table 62).
    static constexpr uint32_t regulator_us = 20;

    static constexpr uint8_t input_channel(AdcInput in) {
        return adc_input_valid(in) ? static_cast<uint8_t>(in) : uint8_t{0xFF};
    }

private:
    static constexpr uint8_t on_timer(uint8_t n, AdcTrigger t) {
        return tim_present(n) ? static_cast<uint8_t>(t) : uint8_t{0xFF};
    }
};

static_assert(AdcV2Chip<Stm32g0Adc>);

// ---- the names a program uses ------------------------------------------------------

using AdcConfig = AdcV2Config<Stm32g0Adc>;
using Adc = AdcV2<Stm32g0Adc>;
template <class P, uint8_t ch>
using AnalogIn = AdcV2In<Stm32g0Adc, P, ch>;

} // namespace brio
