/*
 * adc.hpp (stm32h5)
 *
 * The STM32H5's analog-to-digital converters (RM0481 ch. 28). The block is
 * version 3 of ST's design and its driver is brio/st/adc_v3.hpp, which the
 * STM32G4 shares: read its opening comment for the types, the smallest use
 * and every rule of calling. This file states what the STM32H5 decides
 * around the block and gives the driver's types the names a program uses:
 *
 *   Adc<n>             converter n: ADC1 and ADC2 on every RM0481 class, ADC3
 *                      on the H543/553 (table 279)
 *   AdcCommon<n>       the common block: ADC1 and ADC2 share one, ADC3 has
 *                      its own
 *   AdcConfig, AdcClockConfig, AdcTrigger, AdcInjectedTrigger,
 *   AdcKernelClock, AdcInput
 *   AnalogIn<P, ch>    a pad; the channel defaults to the data sheet's map on
 *                      the STM32H562 and H563 (DS14258) and the STM32H523
 *                      (DS14540, the same map; stm32h5/device_tables.hpp's
 *                      adc_pads) and is the caller's to state elsewhere
 *   AnalogDiff<P,N,ch> two pads as one differential channel
 *   AdcFactory         the factory's measurements
 *
 * The family's facts (docs/stm32h5/adc.md):
 *
 *  - The clock: 1.5 to 75 MHz (DS14258 table 95's fadc_ker_ck), and below
 *    that the voltage scale's 125, 100, 75 and 50 MHz at VOS0..VOS3 (table
 *    21, whose note defers to table 95's 75). At 250 MHz HCLK (VOS0) the
 *    default, HCLK / 4, gives 62.5 MHz; a clock task at 100 MHz or less runs
 *    at VOS3, where the converter may not exceed 50 MHz.
 *  - The kernel clock's selector, RCC_CCIPR5.ADCDACSEL, is the DAC's too,
 *    and the DAC's output is wrong on a kernel clock other than HCLK or
 *    SYSCLK (ES0565 2.2.31). It is guarded from both sides: clock() refuses
 *    PLL2's R output, the HSE, the HSI and the CSI while a DAC channel is
 *    enabled, and stm32h5/dac.hpp's init() refuses while the field names one
 *    of them.
 *  - Channel 0 needs ADC1_OR.OP0, "the INP0/INN1 GPIO switch", for both ADC1
 *    and ADC2 (28.6.23); VDDCORE's channel needs ADC2_OR.OP0. The driver
 *    sets both.
 *  - PA5 is INN18 and INP19 on ADC1 and ADC2 alike: channel 18 differential
 *    on either takes channel 19 from both.
 *  - The internal sources wake in 4.4 us (VREFINT's buffer, tstart_vrefint),
 *    25.2 us (the sensor, tstart_run), DS14258 tables 26 and 100. VBATEN
 *    loads the battery through 4 x 26 kOhm while set (table 104).
 *  - The factory's values were taken at 3.3 V: VREFINT_CAL at 0x08FFF810,
 *    TS_CAL1 and TS_CAL2 at 0x08FFF814 and 0x08FFF818 (DS14258 tables 27 and
 *    101), in the read-only area the instruction cache must not cache
 *    (stm32h5/icache.hpp: Icache::enable() gives it an MPU region of its
 *    own).
 *
 * Security and privilege attributes are out of this stratum (TrustZone
 * off), and the H503 (RM0492) and the H5Ex/H5Fx, whose manuals were not
 * read, refuse every type here by name.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/adc_v3.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dma_engine.hpp"
#include "stm32h5/icache.hpp"
#include "stm32h5/pin.hpp"

namespace brio {

/// RCC_CCIPR5.ADCDACSEL (11.8.44): the kernel clock of the ADCs AND the
/// DAC. pll2_r runs where the program's Clock type asks for PLL2's R
/// output (PllOutputs, stm32h5/clock.hpp) and is refused elsewhere, and
/// the DAC wants hclk or sysclk (ES0565 2.2.31).
enum class AdcKernelClock : uint8_t { hclk = 0, sysclk = 1, pll2_r = 2, hse = 3, hsi = 4, csi = 5 };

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

/// The STM32H5's converters (AdcV3Chip).
struct Stm32h5Adc : Stm32h5Chip {
    using Trigger = AdcTrigger;
    using InjectedTrigger = AdcInjectedTrigger;
    using KernelClock = AdcKernelClock;
    using Input = AdcInput;
    using Factory = AdcFactory;

    static constexpr uint8_t channels = 20;

    static constexpr bool present(uint8_t n) { return analog_known && adc_present(n); }
    [[gnu::always_inline]] static AdcV3Regs::Block<Word>& regs(uint8_t n) {
        return block_at<AdcV3Regs::Block<Word>>(adc_base(n));
    }
    [[gnu::always_inline]] static AdcCommonV3Regs::Block<Word>& common_regs(uint8_t n) {
        return block_at<AdcCommonV3Regs::Block<Word>>(adc_common_base(n));
    }
    static constexpr IRQn_Type irq(uint8_t n) { return adc_irq(n); }
    static constexpr uint8_t dma_request(uint8_t n) { return gpdma_adc_request(n); }

    /// ADC1 and ADC2 one block, ADC3 its own (table 279).
    static constexpr uint8_t block_first(uint8_t n) { return n == 3u ? uint8_t{3} : uint8_t{1}; }
    static constexpr uint8_t block_last(uint8_t n) {
        return n == 3u ? uint8_t{3} : (adc_present(2) ? uint8_t{2} : uint8_t{1});
    }
    /// RM0481 28.4.26: ADC_DR has "three stages", and "the analog watchdog
    /// comparison is performed before the offset compensation". An overrun
    /// leaves one of the three, the first (measured on an STM32H562RG).
    static constexpr uint8_t data_stages = 3;
    static constexpr bool watchdog_after_offset = false;
    static constexpr uint8_t pair_master(uint8_t n) { return adc_in_pair(n) ? uint8_t{1} : uint8_t{0}; }

    /// RCC_AHB2ENR.ADCEN, ADC1's and ADC2's one gate; ADC3EN the H543/553's
    /// third converter's.
    static void bus_clock(uint8_t n, bool on) { Rcc::ahb2_clock(adc_clock_mask(n), on); }
    static bool bus_clock(uint8_t n) { return Rcc::ahb2_clock(adc_clock_mask(n)); }
    static void reset(uint8_t n) { Rcc::ahb2_reset(adc_reset_mask(n)); }

    static constexpr AdcTrigger trigger_default = AdcTrigger::tim1_oc1;
    static constexpr AdcInjectedTrigger injected_trigger_default = AdcInjectedTrigger::tim1_trgo;
    static constexpr bool trigger_known(AdcTrigger t) { return adc_trigger_code_valid(static_cast<uint8_t>(t)); }
    static constexpr uint8_t trigger_code(uint8_t, AdcTrigger t) {
        return trigger_known(t) ? static_cast<uint8_t>(t) : uint8_t{0xFF};
    }
    static constexpr uint8_t injected_trigger_code(uint8_t, AdcInjectedTrigger t) {
        const uint8_t code = static_cast<uint8_t>(t);
        return adc_injected_trigger_code_valid(code) ? code : uint8_t{0xFF};
    }

    template <typename Clock>
    static constexpr uint32_t hclk_hz = Clock::hclk_hz;
    template <typename Clock>
    static constexpr uint32_t kernel_hz(AdcKernelClock s) {
        return adc_kernel_source_hz<Clock>(s);
    }
    template <typename Clock>
    static constexpr bool rate_valid(uint32_t hz) {
        return hz >= adc_min_hz && hz <= adc_max_hz && hz <= adc_scale_max_hz(Clock::regime.scale);
    }
    static constexpr AdcKernelClock kernel_default = AdcKernelClock::hclk;
    static constexpr bool kernel_known(AdcKernelClock s) { return static_cast<uint8_t>(s) <= 5u; }
    /// Whether the source runs (HSIRDY, CSIRDY, HSERDY, PLL2RDY read), and
    /// whether the DAC, on the same selector, lets it be chosen (ES0565
    /// 2.2.31).
    static bool kernel_allowed(AdcKernelClock s) {
        switch (s) {
            case AdcKernelClock::hclk:
            case AdcKernelClock::sysclk: return true;
            case AdcKernelClock::hse: return Rcc::hse_ready() && !dac_running();
            case AdcKernelClock::hsi: return Rcc::hsi_ready() && !dac_running();
            case AdcKernelClock::csi: return Rcc::csi_ready() && !dac_running();
            case AdcKernelClock::pll2_r: return Rcc::pll_ready(2) && !dac_running();
            default: return false;
        }
    }
    static void kernel_select(uint8_t, AdcKernelClock s) {
        (void)Rcc::kernel_clock(5, RCC_CCIPR5_ADCDACSEL_Pos, 3, static_cast<uint32_t>(s));
    }
    /// Whether a DAC channel is enabled (DAC_CR's EN1 or EN2, its gate
    /// open): one load of the gate and one of DAC_CR.
    static bool dac_running() {
        return dac_present() && Rcc::ahb2_clock(RCC_AHB2ENR_DAC1EN) &&
               (reinterpret_cast<const DAC_TypeDef*>(dac_base())->CR & (DAC_CR_EN1 | DAC_CR_EN2)) != 0u;
    }

    /// tADCVREG_STUP, 10 us at most (DS14258 table 95).
    static constexpr uint32_t regulator_us = 10;

    /// The map is ADC1's and ADC2's; ADC3 is on parts whose pinout was not
    /// read.
    static constexpr bool pad_map_read(uint8_t n) { return adc_pad_map_read && n <= 2u; }
    static constexpr uint8_t pad_channel(uint8_t n, char port, uint8_t pin) { return adc_pad_channel(n, port, pin); }
    static constexpr uint8_t pad_negative_of(uint8_t n, char port, uint8_t pin) {
        return adc_pad_negative_of(n, port, pin);
    }
    static constexpr uint8_t pad_default_channel(char port, uint8_t pin) {
        const uint8_t a = adc_pad_channel(1, port, pin);
        return a != 0xFFu ? a : adc_pad_channel(2, port, pin);
    }
    static constexpr bool pad_takes(char port, uint8_t pin, uint8_t ch) {
        return ch != 0xFFu && (adc_pad_channel(1, port, pin) == ch || adc_pad_channel(2, port, pin) == ch);
    }
    static constexpr bool pad_pairs(char port, uint8_t pin, uint8_t ch) {
        return ch != 0xFFu && (adc_pad_negative_of(1, port, pin) == ch || adc_pad_negative_of(2, port, pin) == ch);
    }
    /// 16 and 17 are the internal sources' on ADC1 and ADC2 (table 282 and
    /// figures 239 to 241).
    static constexpr bool channel_external(uint8_t ch) { return ch <= 19u && ch != 16u && ch != 17u; }
    static constexpr uint32_t differential_channels = 0x000C'FFFEu;
    static constexpr bool channel_differential(uint8_t n, uint8_t ch) { return adc_channel_differential(n, ch); }
    static constexpr uint32_t shadowed(uint8_t owner, uint8_t seer, uint32_t dif) {
        return adc_shadowed_channels(owner, seer, dif);
    }

    /// ADC1_OR.OP0 for ADC1 and ADC2, ADC3's own on ADC3 (28.6.23).
    static constexpr uint8_t channel0_switch(uint8_t n) { return n == 3u ? uint8_t{3} : uint8_t{1}; }

    static constexpr uint8_t input_channel(uint8_t n, AdcInput in) { return adc_input_channel(n, in); }
    /// VDDCORE through ADC2's option bit, "for both ADC2 and ADC3" (28.6.23);
    /// the DAC's outputs on ADC3 need nothing.
    static constexpr AdcWakeBy input_wake(AdcInput in) {
        switch (in) {
            case AdcInput::vrefint: return {AdcWake::vrefint};
            case AdcInput::temperature: return {AdcWake::temperature};
            case AdcInput::vbat: return {AdcWake::battery};
            case AdcInput::vddcore: return {AdcWake::option, 2};
            default: return {};
        }
    }

    template <typename Engine, typename Ring>
    static void arm_ring(volatile void* data, uint8_t request, Ring& ring, DmaPriority level) {
        Engine::arm(data, request, ring, level);
    }
};

static_assert(AdcV3Chip<Stm32h5Adc>);

// ---- the names a program uses ------------------------------------------------------

using AdcConfig = AdcV3Config<Stm32h5Adc>;
using AdcClockConfig = AdcV3ClockConfig<Stm32h5Adc>;

template <uint8_t n>
using AdcCommon = AdcCommonV3<Stm32h5Adc, n>;
template <uint8_t n>
using Adc = AdcV3<Stm32h5Adc, n>;

template <class P, uint8_t ch = Stm32h5Adc::pad_default_channel(P::port_letter, P::pin_number)>
using AnalogIn = AdcV3In<Stm32h5Adc, P, ch>;
template <class Pos, class Neg, uint8_t ch = Stm32h5Adc::pad_default_channel(Pos::port_letter, Pos::pin_number)>
using AnalogDiff = AdcV3Diff<Stm32h5Adc, Pos, Neg, ch>;

} // namespace brio
