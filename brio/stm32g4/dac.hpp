/*
 * dac.hpp (stm32g4)
 *
 * The STM32G4's digital-to-analog converters (RM0440 ch. 22). The block is
 * version 7 of ST's design and its driver is brio/st/dac_v2.hpp, which the
 * STM32F4, the STM32G0 and the STM32H5 share: read its opening comment for
 * the smallest use and every rule of calling. This file states what the
 * STM32G4 decides around the block and gives the driver's types the names a
 * program uses:
 *
 *   Dac<n>               converter n, 1 to 4
 *   DacChannelConfig<n>  one channel's setting, with DacMode, DacTrigger,
 *                        DacWave
 *   DacSawtooth<n>       the ramp's, with DacStepTrigger
 *   DacFlag              the status flags by channel
 *
 *     using Dac = brio::Dac<1>;                     // PA4 and PA5
 *     if (!Dac::init(clock)) { ... }
 *     Dac::claim_pad(0);
 *     (void)Dac::write(0, 0);                       // a code before the mode
 *     if (!Dac::configure(0, {}) || !Dac::enable(0, true)) { ... }
 *     (void)Dac::write(0, brio::dac_code(1650, Dac::steps, 3300));
 *
 * The family's facts (docs/stm32g4/dac.md):
 *
 *  - DAC1 and DAC3 are on every part, DAC2 and DAC4 on the STM32G473, G474,
 *    G483 and G484 (table 183). DAC2 has one channel.
 *  - DAC1 reaches PA4 and PA5, DAC2 PA6. DAC3 and DAC4, the fast ones, have
 *    no pad and no output buffer: they feed the comparators and the
 *    operational amplifiers. Asking for their pad, or for a mode that drives
 *    one, is refused: claim_pad() and Out1 do not compile, configure()
 *    answers false.
 *  - The trigger of code 1 is TIM8's on DAC1, DAC2 and DAC4 and TIM1's on
 *    DAC3, and the high-resolution timer's own signal differs by converter
 *    (tables 186 to 189): each has its name here, and configure() refuses
 *    the one the converter has not.
 *  - DAC1's and DAC3's vector is TIM6's too, DAC2's and DAC4's TIM7's.
 *  - The converters run on HCLK. Sample-and-hold runs on the LSI, which the
 *    program starts.
 */

#pragma once

#include <stdint.h>

#include <type_traits>

#include "stm32g4xx.h"

#include "st/dac_v2.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/pin.hpp"
#include "util/analog.hpp"
#include "util/register.hpp"

namespace brio {

/// What moves a triggered channel (tables 186 to 189). The low four bits are
/// the block's code; the upper ones tell apart the signals that share a code
/// on different converters.
enum class DacTrigger : uint8_t {
    software = 0,
    tim8_trgo = 0x01,        ///< DAC1, DAC2, DAC4
    tim1_trgo = 0x11,        ///< DAC3
    tim7_trgo = 2, tim15_trgo = 3, tim2_trgo = 4, tim4_trgo = 5, exti9 = 6, tim6_trgo = 7, tim3_trgo = 8,
    hrtim_reset1 = 9, hrtim_reset2 = 10, hrtim_reset3 = 11, hrtim_reset4 = 12, hrtim_reset5 = 13,
    hrtim_reset6 = 14,
    hrtim_trg1 = 0x0F,       ///< DAC1, DAC4
    hrtim_trg2 = 0x1F,       ///< DAC2
    hrtim_trg3 = 0x2F,       ///< DAC3
};

/// What moves a sawtooth one step: a list of its own, by the same rule.
enum class DacStepTrigger : uint8_t {
    software = 0,
    tim8_trgo = 0x01,        ///< DAC1, DAC2, DAC4
    tim1_trgo = 0x11,        ///< DAC3
    tim7_trgo = 2, tim15_trgo = 3, tim2_trgo = 4, tim4_trgo = 5, exti10 = 6, tim6_trgo = 7, tim3_trgo = 8,
    hrtim_step1 = 9, hrtim_step2 = 10, hrtim_step3 = 11, hrtim_step4 = 12, hrtim_step5 = 13, hrtim_step6 = 14,
};

/// Whether converter n of this part has the trigger.
constexpr bool dac_trigger_valid(uint8_t n, DacTrigger t) {
    switch (t) {
        case DacTrigger::tim8_trgo: return n != 3u;
        case DacTrigger::tim1_trgo: return n == 3u;
        case DacTrigger::hrtim_trg1: return hrtim_present && (n == 1u || n == 4u);
        case DacTrigger::hrtim_trg2: return hrtim_present && n == 2u;
        case DacTrigger::hrtim_trg3: return hrtim_present && n == 3u;
        default: {
            const uint8_t code = static_cast<uint8_t>(t);
            return code <= 8u || (code <= 14u && hrtim_present);
        }
    }
}
constexpr bool dac_step_trigger_valid(uint8_t n, DacStepTrigger t) {
    switch (t) {
        case DacStepTrigger::tim8_trgo: return n != 3u;
        case DacStepTrigger::tim1_trgo: return n == 3u;
        default: {
            const uint8_t code = static_cast<uint8_t>(t);
            return code <= 8u || (code <= 14u && hrtim_present);
        }
    }
}

/// The STM32G4's converter n as the driver's table (DacV2Chip).
template <uint8_t n>
struct Stm32g4Dac : Stm32g4Chip {
    using Regs = DacV7Regs;
    using Trigger = DacTrigger;
    using StepTrigger = DacStepTrigger;
    using Out1 = std::conditional_t<n == 1u, Pin<'A', 4>,
                                    std::conditional_t<n == 2u, Pin<'A', 6>, DacChannelHasNoPad>>;
    using Out2 = std::conditional_t<n == 1u, Pin<'A', 5>, DacChannelHasNoPad>;

    static constexpr uint8_t instance = n;
    static constexpr uint8_t channels = dac_channels(n);
    static constexpr uint8_t pads = n == 1u ? 2u : n == 2u ? 1u : 0u;
    /// The output buffer comes with the pads (table 183).
    static constexpr bool buffer = pads != 0u;
    static constexpr bool present() { return dac_present(n); }
    static constexpr bool known() { return rm0440_part; }

    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(dac_base(n)); }
    static constexpr Irq irq() { return dac_irq(n); }
    static void bus_clock(bool on) { Rcc::ahb2_clock(dac_clock_mask(n), on); }
    static bool bus_clock() { return Rcc::ahb2_clock(dac_clock_mask(n)); }
    static void reset() { Rcc::ahb2_reset(dac_clock_mask(n)); }

    static constexpr bool trigger_valid(Trigger t) { return dac_trigger_valid(n, t); }
    static constexpr uint32_t trigger_code(Trigger t) { return static_cast<uint32_t>(t) & 0xFu; }
    static constexpr Trigger trigger_from(uint32_t code) {
        if (code == 1u && n == 3u) {
            return Trigger::tim1_trgo;
        }
        if (code == 15u && n != 1u && n != 4u) {
            return n == 2u ? Trigger::hrtim_trg2 : Trigger::hrtim_trg3;
        }
        return static_cast<Trigger>(code);
    }
    static constexpr bool step_trigger_valid(StepTrigger t) { return dac_step_trigger_valid(n, t); }
    static constexpr uint32_t step_trigger_code(StepTrigger t) { return static_cast<uint32_t>(t) & 0xFu; }
    static constexpr StepTrigger step_trigger_from(uint32_t code) {
        return code == 1u && n == 3u ? StepTrigger::tim1_trgo : static_cast<StepTrigger>(code);
    }

    /// The converters are fed HCLK, and nothing selects another clock.
    static constexpr bool kernel_clock_ok() { return true; }

    /// tTRIM, 50 us at least (DS12288 table 74).
    static constexpr uint32_t trim_settle_us = 50;

    static constexpr uint8_t dma_request(uint8_t ch) { return dac_dma_request(n, ch); }
    /// A stream's level unless the program names one: a beat that comes after
    /// the next trigger is an underrun, so above the copies and the
    /// transmitters, below the receivers.
    static constexpr DmaPriority stream_level = DmaPriority::high;
    template <typename Engine>
    static void arm_stream(volatile void* data, uint8_t request, DmaPriority level) {
        Engine::arm(data, request, level);
    }
};
static_assert(DacV2Chip<Stm32g4Dac<1>> && DacV2Chip<Stm32g4Dac<2>> && DacV2Chip<Stm32g4Dac<3>> &&
              DacV2Chip<Stm32g4Dac<4>>);

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
using Dac = DacV2<Stm32g4Dac<n>>;
template <uint8_t n>
using DacChannelConfig = typename detail::DacWords<Stm32g4Dac<n>>::Config;
template <uint8_t n>
using DacSawtooth = typename detail::DacWords<Stm32g4Dac<n>>::Sawtooth;
using DacMode = DacV4Mode;
using DacWave = DacV7Wave;
using DacFlag = DacV2Flag<DacV7Regs>;

template <uint8_t n>
constexpr bool dac_channel_config_valid(const DacChannelConfig<n>& c) {
    return dac_v2_config_valid<Stm32g4Dac<n>>(c);
}

} // namespace brio
