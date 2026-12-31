/*
 * comp.hpp (stm32g4)
 *
 * The STM32G4's analog comparators (RM0440 ch. 24). The block is version 2
 * of ST's design and its driver is brio/st/comp_v1.hpp, which the STM32G0
 * shares: read its opening comment for the smallest use and every rule of
 * calling. This file states what the STM32G4 decides around the block and
 * gives the driver's types the names a program uses:
 *
 *   Comp<n>       comparator n, 1 to 7
 *   CompConfig    its setting, with CompPositive, CompNegative,
 *                 CompHysteresis, CompBlank
 *
 *     using Limit = brio::Comp<1>;
 *     constexpr brio::CompConfig cfg{.positive = brio::CompPositive::input0,      // PA1
 *                                    .negative = brio::CompNegative::vrefint_half};
 *     Limit::init();
 *     if (!Limit::claim_inputs(cfg) || !Limit::configure(cfg)) { ... }
 *     (void)Limit::enable(true);
 *
 * The family's facts (docs/stm32g4/comp.md):
 *
 *  - Seven comparators on the STM32G473, G474, G483 and G484, four on the
 *    G431, G441, G471, G491 and G4A1. The G411's, G414's and GBK1's are
 *    refused: their manual was not read.
 *  - Each comparator has its own pads and its own two DAC channels
 *    (tables 199 and 200): positive_pin(), negative_pin() and
 *    comp_dac_input() give them. A pad the build's package does not bring
 *    out is refused.
 *  - One blanking signal at a time, and each comparator has its own list of
 *    seven (table 201): configure() refuses one that is not on it.
 *  - COMP1 to COMP3 share a vector, COMP4 to COMP6 another, COMP7 has its
 *    own.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/comp_v1.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/pin.hpp"
#include "util/register.hpp"

namespace brio {

/// The timer's signal that blanks an output (table 201).
enum class CompBlank : uint8_t {
    none = 0,
    tim1_oc5, tim2_oc3, tim2_oc4, tim3_oc3, tim3_oc4, tim4_oc3, tim8_oc5, tim15_oc1, tim15_oc2, tim20_oc5,
};

using CompPositive = CompV2Positive;
using CompNegative = CompV2Negative;
using CompHysteresis = CompV2Hysteresis;
using CompConfig = CompV2Config<CompBlank>;

/// A DAC's channel: the converter 1 to 4, the channel from 0 as Dac<n>
/// counts them. `valid` is false for a choice that is no DAC, or one the
/// part has not.
struct CompDacInput {
    uint8_t dac = 0;
    uint8_t channel = 0;
    bool valid = false;
};

namespace detail {
/// A pad of the tables, if the build's part and package bring it out.
constexpr CompPad comp_bonded(char port, uint8_t pin) {
    if (!gpio_port_present(port) || ((package_port_pads(port) >> pin) & 1u) == 0u) {
        return {};
    }
    return {port, pin, true};
}

/// Table 201: what BLANKSEL's codes 1 to 7 mean on each comparator.
inline constexpr CompBlank comp_blanking[7][7] = {
    {CompBlank::tim1_oc5, CompBlank::tim2_oc3, CompBlank::tim3_oc3, CompBlank::tim8_oc5, CompBlank::tim20_oc5,
     CompBlank::tim15_oc1, CompBlank::tim4_oc3},
    {CompBlank::tim1_oc5, CompBlank::tim2_oc3, CompBlank::tim3_oc3, CompBlank::tim8_oc5, CompBlank::tim20_oc5,
     CompBlank::tim15_oc1, CompBlank::tim4_oc3},
    {CompBlank::tim1_oc5, CompBlank::tim3_oc3, CompBlank::tim2_oc4, CompBlank::tim8_oc5, CompBlank::tim20_oc5,
     CompBlank::tim15_oc1, CompBlank::tim4_oc3},
    {CompBlank::tim3_oc4, CompBlank::tim8_oc5, CompBlank::tim15_oc1, CompBlank::tim1_oc5, CompBlank::tim20_oc5,
     CompBlank::tim15_oc1, CompBlank::tim4_oc3},
    {CompBlank::tim2_oc3, CompBlank::tim8_oc5, CompBlank::tim3_oc3, CompBlank::tim1_oc5, CompBlank::tim20_oc5,
     CompBlank::tim15_oc1, CompBlank::tim4_oc3},
    {CompBlank::tim8_oc5, CompBlank::tim2_oc4, CompBlank::tim15_oc2, CompBlank::tim1_oc5, CompBlank::tim20_oc5,
     CompBlank::tim15_oc1, CompBlank::tim4_oc3},
    {CompBlank::tim1_oc5, CompBlank::tim8_oc5, CompBlank::tim3_oc3, CompBlank::tim15_oc2, CompBlank::tim20_oc5,
     CompBlank::tim15_oc1, CompBlank::tim4_oc3},
};
} // namespace detail

/// The plus input's pad (table 199).
constexpr CompPad comp_positive_pin(uint8_t n, CompPositive sel) {
    constexpr CompPad pad[7][2] = {
        {{'A', 1}, {'B', 1}},   {{'A', 7}, {'A', 3}},   {{'A', 0}, {'C', 1}},   {{'B', 0}, {'E', 7}},
        {{'B', 13}, {'D', 12}}, {{'B', 11}, {'D', 11}}, {{'B', 14}, {'D', 14}},
    };
    const uint8_t i = static_cast<uint8_t>(sel);
    if (n < 1u || n > 7u || i > 1u) {
        return {};
    }
    return detail::comp_bonded(pad[n - 1u][i].port, pad[n - 1u][i].pin);
}

/// The minus input's pad (table 200); invalid for a source inside the chip.
constexpr CompPad comp_negative_pin(uint8_t n, CompNegative sel) {
    constexpr CompPad pad[7][2] = {
        {{'A', 4}, {'A', 0}},   {{'A', 5}, {'A', 2}},   {{'F', 1}, {'C', 0}},   {{'E', 8}, {'B', 2}},
        {{'B', 10}, {'D', 13}}, {{'D', 10}, {'B', 15}}, {{'D', 15}, {'B', 12}},
    };
    const uint8_t i = static_cast<uint8_t>(sel);
    if (n < 1u || n > 7u || i < 6u || i > 7u) {
        return {};
    }
    return detail::comp_bonded(pad[n - 1u][i - 6u].port, pad[n - 1u][i - 6u].pin);
}

/// The DAC channel behind `fast_dac` and `slow_dac` (table 200).
constexpr CompDacInput comp_dac_input(uint8_t n, CompNegative sel) {
    constexpr CompDacInput fast[7] = {{3, 0}, {3, 1}, {3, 0}, {3, 1}, {4, 0}, {4, 1}, {4, 0}};
    constexpr CompDacInput slow[7] = {{1, 0}, {1, 1}, {1, 0}, {1, 0}, {1, 1}, {2, 0}, {2, 0}};
    if (n < 1u || n > 7u || (sel != CompNegative::fast_dac && sel != CompNegative::slow_dac)) {
        return {};
    }
    CompDacInput d = sel == CompNegative::fast_dac ? fast[n - 1u] : slow[n - 1u];
    d.valid = dac_present(d.dac);
    return d;
}

/// Whether an input pad of any comparator carries a Type-C dead-battery
/// pull-down (PB4, PB6), which analog_pad() below would leave in place. The
/// static_assert proves none does.
constexpr bool comp_input_on_dead_battery_pad() {
    for (uint8_t n = 1u; n <= 7u; ++n) {
        for (uint8_t i = 0u; i <= 7u; ++i) {
            const CompPad p = comp_positive_pin(n, static_cast<CompPositive>(i));
            const CompPad m = comp_negative_pin(n, static_cast<CompNegative>(i));
            if ((p.valid && ucpd_dead_battery_pad(p.port, p.pin)) ||
                (m.valid && ucpd_dead_battery_pad(m.port, m.pin))) {
                return true;
            }
        }
    }
    return false;
}
static_assert(!comp_input_on_dead_battery_pad());

/// The STM32G4's comparator n as the driver's table (CompV1Chip).
template <uint8_t n>
struct Stm32g4Comp : Stm32g4Chip {
    static_assert(n >= 1u && n <= 7u, "brio Comp: the STM32G4 has comparators 1 to 7");

    using Regs = CompV2Regs;
    using Blanking = CompBlank;

    static constexpr uint8_t instance = n;
    static constexpr bool present() { return comp_present(n); }
    static constexpr bool known() { return rm0440_part; }

    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(comp_base(n)); }
    static void bus_clock(bool on) { Rcc::apb2_clock(RCC_APB2ENR_SYSCFGEN, on); }
    static bool bus_clock() { return Rcc::apb2_clock(RCC_APB2ENR_SYSCFGEN); }
    static constexpr Irq irq() { return comp_irq(n); }
    static constexpr uint8_t exti_line = comp_exti_line(n);

    static constexpr CompPad positive_pin(CompPositive s) { return comp_positive_pin(n, s); }
    static constexpr CompPad negative_pin(CompNegative s) { return comp_negative_pin(n, s); }
    static constexpr bool negative_present(CompNegative s) {
        switch (s) {
            case CompNegative::input6:
            case CompNegative::input7: return negative_pin(s).valid;
            case CompNegative::fast_dac:
            case CompNegative::slow_dac: return comp_dac_input(n, s).valid;
            default: return true;
        }
    }

    static constexpr bool blanking_valid(CompBlank b) { return b == CompBlank::none || blanking_code(b) != 0u; }
    static constexpr uint32_t blanking_code(CompBlank b) {
        for (uint32_t code = 1; code <= 7u; ++code) {
            if (detail::comp_blanking[n - 1u][code - 1u] == b) {
                return code;
            }
        }
        return 0;
    }
    static constexpr CompBlank blanking_from(uint32_t code) {
        return code == 0u || code > 7u ? CompBlank::none : detail::comp_blanking[n - 1u][code - 1u];
    }

    /// The input tables are data, and a Pin is a type, so the pad is reached
    /// by its port's address: 9.3.12's analog mode, no pull.
    static void analog_pad(const CompPad& p) {
        Rcc::ahb2_clock(gpio_port_clock_mask(p.port), true);
        GPIO_TypeDef& g = *reinterpret_cast<GPIO_TypeDef*>(gpio_port_base(p.port));
        const uint32_t both = 0x3UL << (2u * p.pin);
        g.MODER = g.MODER | both;
        g.PUPDR = g.PUPDR & ~both;
    }

    /// DS12288 table 79: 5 us, and 200 us for the reference's divider.
    static constexpr uint32_t start_us = 5;
    static constexpr uint32_t scaler_start_us = 200;
};
static_assert(CompV1Chip<Stm32g4Comp<1>> && CompV1Chip<Stm32g4Comp<4>> && CompV1Chip<Stm32g4Comp<7>>);

constexpr bool comp_config_valid(uint8_t n, const CompConfig& c) {
    switch (n) {
        case 1: return comp_v1_config_valid<Stm32g4Comp<1>>(c);
        case 2: return comp_v1_config_valid<Stm32g4Comp<2>>(c);
        case 3: return comp_v1_config_valid<Stm32g4Comp<3>>(c);
        case 4: return comp_v1_config_valid<Stm32g4Comp<4>>(c);
        case 5: return comp_v1_config_valid<Stm32g4Comp<5>>(c);
        case 6: return comp_v1_config_valid<Stm32g4Comp<6>>(c);
        case 7: return comp_v1_config_valid<Stm32g4Comp<7>>(c);
        default: return false;
    }
}

template <uint8_t n>
using Comp = CompV1<Stm32g4Comp<n>>;

} // namespace brio
