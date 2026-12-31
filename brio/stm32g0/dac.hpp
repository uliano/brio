/*
 * dac.hpp (stm32g0)
 *
 * The STM32G0's digital-to-analog converter (RM0444 ch. 16). The block is
 * version 4 of ST's design and its driver is brio/st/dac_v2.hpp, which the
 * STM32F4, the STM32G4 and the STM32H5 share: read its opening comment for
 * the smallest use and every rule of calling. This file states what the
 * STM32G0 decides around the block and gives the driver's types the names a
 * program uses:
 *
 *   Dac               the converter, DAC1, two channels
 *   DacChannelConfig  one channel's setting, with DacMode, DacTrigger, DacWave
 *   DacFlag           the status flags by channel
 *
 * The family's facts (docs/stm32g0/dac.md):
 *
 *  - The STM32G031, the STM32G041 and the value-line parts have no DAC
 *    (16.3); `Dac` does not compile there, the vocabulary does.
 *  - Channel 0 is DAC1_OUT1 on PA4, channel 1 DAC1_OUT2 on PA5. The path
 *    inside the chip leads to the comparators alone (stm32g0/comp.hpp): the
 *    ADC reads the converter through the pad, ADC_IN4 and ADC_IN5.
 *  - The slow clock of sample-and-hold is the LSI (table 85), which the
 *    program starts: without it the mode works as plain output and no flag
 *    says so.
 *  - The vector is TIM6's and LPTIM1's too (table 61).
 *  - On the STM32G071 and STM32G081, ES0418 2.7.1: a mode other than
 *    `pin_buffered` set before the first data write leaves the output
 *    invalid. Write a code first, write(ch, code), then configure().
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/dac_v2.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/dma_engine.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/vref.hpp"
#include "util/analog.hpp"
#include "util/register.hpp"

namespace brio {

/// What moves a triggered channel (table 85), by the block's code. 4, 7, 9,
/// 10, 14 and 15 carry nothing.
enum class DacTrigger : uint8_t {
    software = 0,
    tim1_trgo = 1, tim2_trgo = 2, tim3_trgo = 3, tim6_trgo = 5, tim7_trgo = 6, tim15_trgo = 8,
    lptim1_out = 11, lptim2_out = 12, exti9 = 13,
};

constexpr bool dac_trigger_valid(DacTrigger t) {
    const uint8_t v = static_cast<uint8_t>(t);
    return v <= 3u || v == 5u || v == 6u || v == 8u || (v >= 11u && v <= 13u);
}

/// The STM32G0's DAC1 as the driver's table (DacV2Chip).
struct Stm32g0Dac : Stm32g0Chip {
    using Regs = DacV4Regs;
    using Trigger = DacTrigger;
    using Out1 = Pin<'A', 4>;
    using Out2 = Pin<'A', 5>;

    static constexpr uint8_t instance = 1;
    static constexpr uint8_t channels = dac_channels();
    static constexpr uint8_t pads = channels;
    static constexpr bool buffer = true;
    static constexpr bool present() { return dac_present(); }
    static constexpr bool known() { return true; }

    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(dac_base()); }
    static constexpr Irq irq() { return dac_irq(); }
    static void bus_clock(bool on) { Rcc::apb1_clock(dac_clock_mask(), on); }
    static bool bus_clock() { return Rcc::apb1_clock(dac_clock_mask()); }
    static void reset() { Rcc::apb1_reset(dac_reset_mask()); }

    static constexpr bool trigger_valid(Trigger t) { return dac_trigger_valid(t); }
    static constexpr uint32_t trigger_code(Trigger t) { return static_cast<uint32_t>(t); }
    static constexpr Trigger trigger_from(uint32_t code) { return static_cast<Trigger>(code); }

    /// tTRIM, 50 us at least (DS13560 table 65).
    static constexpr uint32_t trim_settle_us = 50;

    /// DMAMUX requests 8 and 9 (table 55).
    static constexpr uint8_t dma_request(uint8_t ch) { return ch == 0u ? 8u : ch == 1u ? 9u : 0u; }
    /// A stream's level unless the program names one: a beat that comes after
    /// the next trigger is an underrun, so above the copies and the
    /// transmitters, below the receivers.
    static constexpr DmaPriority stream_level = DmaPriority::high;
    template <typename Engine>
    static void arm_stream(volatile void* data, uint8_t request, DmaPriority level) {
        Engine::arm(data, request, level);
    }
};
static_assert(DacV2Chip<Stm32g0Dac>);

// ---- the names a program uses ------------------------------------------------------

using Dac = DacV2<Stm32g0Dac>;
using DacChannelConfig = DacV4Config<DacTrigger>;
using DacMode = DacV4Mode;
using DacWave = DacV2Wave;
using DacFlag = DacV2Flag<DacV4Regs>;

constexpr bool dac_channel_config_valid(const DacChannelConfig& c) { return dac_v2_config_valid<Stm32g0Dac>(c); }

} // namespace brio
