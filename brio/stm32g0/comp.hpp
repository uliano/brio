/*
 * comp.hpp (stm32g0)
 *
 * The STM32G0's analog comparators (RM0444 ch. 18). The block is version 1
 * of ST's design and its driver is brio/st/comp_v1.hpp: read its opening
 * comment for the smallest use and every rule of calling. This file states
 * what the STM32G0 decides around the block and gives the driver's types the
 * names a program uses:
 *
 *   Comp<n>       comparator n, 1 to 3
 *   CompConfig    its setting, with CompPositive, CompNegative,
 *                 CompHysteresis, CompPower, CompBlank
 *
 *     using Limit = brio::Comp<1>;
 *     constexpr brio::CompConfig cfg{.positive = brio::CompPositive::input2,      // PA1
 *                                    .negative = brio::CompNegative::vrefint_half};
 *     Limit::init();
 *     if (!Limit::claim_inputs(cfg) || !Limit::configure(cfg)) { ... }
 *     (void)Limit::enable(true);
 *
 * The family's facts (docs/stm32g0/comp.md):
 *
 *  - Three comparators on the STM32G0B1 and G0C1, two on the G071 class,
 *    none on the G031's and on the value line: `Comp<3>` on a G071 does not
 *    compile, and neither does `Comp<1>` on a G031.
 *  - The pads of each comparator's inputs follow no pattern (18.3.2's
 *    tables): positive_pin() and negative_pin() give them, and a pad the
 *    build's package does not bring out is refused.
 *  - The window's partner follows none either: COMP1 borrows COMP2's plus
 *    input, COMP2 COMP1's, COMP3 COMP2's (18.6.1 to 18.6.3).
 *  - A blanking signal is a bit each, and several may be on together.
 *  - EXTI lines 17, 18 and 20, all on the ADC's vector.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/comp_v1.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "util/register.hpp"

namespace brio {

/// The timers' signals that blank an output, to be put together with `|`
/// (BLANKSEL, 18.6.1).
struct CompBlank {
    static constexpr uint8_t none = 0;
    static constexpr uint8_t tim1_oc4 = 1u << 0;
    static constexpr uint8_t tim1_oc5 = 1u << 1;
    static constexpr uint8_t tim2_oc3 = 1u << 2;
    static constexpr uint8_t tim3_oc3 = 1u << 3;
    static constexpr uint8_t tim15_oc2 = 1u << 4;
    static constexpr uint8_t all = 0x1F;
};

using CompPositive = CompV1Positive;
using CompNegative = CompV1Negative;
using CompHysteresis = CompV1Hysteresis;
using CompPower = CompV1Power;
using CompConfig = CompV1Config<uint8_t>;

namespace detail {
/// A pad of the tables, if the build's part and package bring it out.
constexpr CompPad comp_bonded(char port, uint8_t pin) {
    if (!gpio_port_present(port) || ((package_port_pads(port) >> pin) & 1u) == 0u) {
        return {};
    }
    return {port, pin, true};
}
} // namespace detail

/// The plus input's pad (tables 93, 95 and 97); invalid for `open`.
constexpr CompPad comp_positive_pin(uint8_t n, CompPositive sel) {
    constexpr CompPad pad[3][3] = {
        {{'C', 5}, {'B', 2}, {'A', 1}},
        {{'B', 4}, {'B', 6}, {'A', 3}},
        {{'B', 0}, {'C', 1}, {'E', 7}},
    };
    const uint8_t i = static_cast<uint8_t>(sel);
    if (n < 1u || n > 3u || i > 2u) {
        return {};
    }
    return detail::comp_bonded(pad[n - 1u][i].port, pad[n - 1u][i].pin);
}

/// The minus input's pad (tables 94, 96 and 98); invalid for a source inside
/// the chip.
constexpr CompPad comp_negative_pin(uint8_t n, CompNegative sel) {
    constexpr CompPad pad[3][3] = {
        {{'B', 1}, {'C', 4}, {'A', 0}},
        {{'B', 3}, {'B', 7}, {'A', 2}},
        {{'B', 2}, {'C', 0}, {'E', 8}},
    };
    const uint8_t i = static_cast<uint8_t>(sel);
    if (n < 1u || n > 3u || i < 6u || i > 8u) {
        return {};
    }
    return detail::comp_bonded(pad[n - 1u][i - 6u].port, pad[n - 1u][i - 6u].pin);
}

/// Whether an input pad of any comparator carries a Type-C dead-battery
/// pull-down on this part (stm32g0/device_tables.hpp), which analog_pad()
/// below would leave in place. The static_assert proves none does.
constexpr bool comp_input_on_dead_battery_pad() {
    for (uint8_t n = 1u; n <= 3u; ++n) {
        for (uint8_t i = 0u; i <= 8u; ++i) {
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

/// Whose plus input COMPn borrows under window_input (18.6.1 to 18.6.3); 0
/// where the part has not the pair.
constexpr uint8_t comp_window_partner(uint8_t n) {
    const uint8_t partner = n == 2u ? 1u : 2u;
    return n >= 1u && n <= 3u && comp_present(n) && comp_present(partner) ? partner : 0u;
}

/// The STM32G0's comparator n as the driver's table (CompV1Chip).
template <uint8_t n>
struct Stm32g0Comp : Stm32g0Chip {
    using Regs = CompV1Regs;
    /// A mask of CompBlank's bits.
    using Blanking = uint8_t;

    static constexpr uint8_t instance = n;
    static constexpr bool present() { return comp_present(n); }
    static constexpr bool known() { return true; }

    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(comp_base(n)); }
    static void bus_clock(bool on) { Rcc::apb2_clock(RCC_APBENR2_SYSCFGEN, on); }
    static bool bus_clock() { return Rcc::apb2_clock(RCC_APBENR2_SYSCFGEN); }
    static constexpr Irq irq() { return comp_irq(); }
    static constexpr uint8_t exti_line = comp_exti_line(n);
    static constexpr uint8_t window_partner = comp_window_partner(n);

    static constexpr CompPad positive_pin(CompPositive s) { return comp_positive_pin(n, s); }
    static constexpr CompPad negative_pin(CompNegative s) { return comp_negative_pin(n, s); }
    static constexpr bool negative_present(CompNegative s) {
        switch (s) {
            case CompNegative::input6:
            case CompNegative::input7:
            case CompNegative::input8: return negative_pin(s).valid;
            case CompNegative::dac_channel1:
            case CompNegative::dac_channel2: return dac_present();
            default: return true;
        }
    }

    static constexpr bool blanking_valid(uint8_t b) { return (b & ~static_cast<uint32_t>(CompBlank::all)) == 0u; }
    static constexpr uint32_t blanking_code(uint8_t b) { return b; }
    static constexpr uint8_t blanking_from(uint32_t code) { return static_cast<uint8_t>(code); }

    /// The input tables are data, and a Pin is a type, so the pad is reached
    /// by its port's address: 7.3.13's analog mode, no pull.
    static void analog_pad(const CompPad& p) {
        Rcc::io_clock(p.port, true);
        GPIO_TypeDef& g = *reinterpret_cast<GPIO_TypeDef*>(gpio_port_base(p.port));
        const uint32_t both = 0x3UL << (2u * p.pin);
        g.MODER = g.MODER | both;
        g.PUPDR = g.PUPDR & ~both;
    }

    /// DS13560 table 68: 15 us in the medium speed, 5 in the high one; 200 us
    /// for the reference's divider.
    static constexpr uint32_t start_us = 15;
    static constexpr uint32_t scaler_start_us = 200;
};
static_assert(CompV1Chip<Stm32g0Comp<1>> && CompV1Chip<Stm32g0Comp<2>> && CompV1Chip<Stm32g0Comp<3>>);

constexpr bool comp_config_valid(uint8_t n, const CompConfig& c) {
    switch (n) {
        case 1: return comp_v1_config_valid<Stm32g0Comp<1>>(c);
        case 2: return comp_v1_config_valid<Stm32g0Comp<2>>(c);
        case 3: return comp_v1_config_valid<Stm32g0Comp<3>>(c);
        default: return false;
    }
}

template <uint8_t n>
using Comp = CompV1<Stm32g0Comp<n>>;

} // namespace brio
