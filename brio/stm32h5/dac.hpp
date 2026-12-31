/*
 * dac.hpp (stm32h5)
 *
 * The STM32H5's digital-to-analog converter (RM0481 ch. 30). The block is
 * version 6 of ST's design and its driver is brio/st/dac_v2.hpp, which the
 * STM32F4, the STM32G0 and the STM32G4 share: read its opening comment for
 * the smallest use and every rule of calling. This file states what the
 * STM32H5 decides around the block and gives the driver's types the names a
 * program uses:
 *
 *   Dac               the converter, DAC1, two channels
 *   DacChannelConfig  one channel's setting, with DacMode, DacTrigger, DacWave
 *   DacFlag           the status flags by channel
 *
 * The family's facts (docs/stm32h5/dac.md):
 *
 *  - Channel 0 is DAC1_OUT1 on PA4, channel 1 DAC1_OUT2 on PA5 (table 303),
 *    and the pad is the only way out: the mode codes that lead the output
 *    inside the chip are reserved here (30.7.16).
 *  - The converter runs on HCLK or SYSCLK and on nothing else: with another
 *    kernel clock its voltage "might be incorrect" (ES0565 2.2.31). The
 *    selector is the ADCs' too (RCC_CCIPR5, ADCDACSEL). init() refuses
 *    while it names another source, and stm32h5/adc.hpp refuses to move it
 *    while a channel is on.
 *  - The slow clock of sample-and-hold is the LSE or the LSI, chosen with
 *    hold_clock(); the program keeps it running.
 *  - The H503, the H5Ex and the H5Fx have a DAC of another manual, not read:
 *    `Dac` is refused there.
 *
 * On an STM32H562 each enabled channel draws about 170 uA from VREF+ with
 * the buffer and 160 without (DS14258 table 98, typical): on a board that
 * feeds VREF+ through a resistor, the reference the ADC measures against
 * moves when a channel is turned on.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/dac_v2.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dma_engine.hpp"
#include "stm32h5/pin.hpp"
#include "util/register.hpp"

namespace brio {

/// What moves a triggered channel (table 306), by the block's code. 9 and 10
/// carry nothing; 14 and 15, the programmable logic, are on the H543 and the
/// H553 alone.
enum class DacTrigger : uint8_t {
    software = 0,
    tim1_trgo = 1, tim2_trgo = 2, tim4_trgo = 3, tim5_trgo = 4, tim6_trgo = 5, tim7_trgo = 6,
    tim8_trgo = 7, tim15_trgo = 8, lptim1_ch1 = 11, lptim2_ch1 = 12, exti9 = 13,
    play_out11 = 14, play_out12 = 15,
};

constexpr bool dac_trigger_valid(DacTrigger t) {
    const uint8_t v = static_cast<uint8_t>(t);
    return v <= 8u || (v >= 11u && v <= 13u) || ((v == 14u || v == 15u) && play_triggers);
}

/// The slow clock of sample-and-hold (RCC_CCIPR5, DACSEL, 11.8.44).
enum class DacHoldClock : uint8_t { lse = 0, lsi = 1 };

/// The STM32H5's DAC1 as the driver's table (DacV2Chip).
struct Stm32h5Dac : Stm32h5Chip {
    using Regs = DacV6Regs;
    using Trigger = DacTrigger;
    using HoldClock = DacHoldClock;
    using Out1 = Pin<'A', 4>;
    using Out2 = Pin<'A', 5>;

    static constexpr uint8_t instance = 1;
    static constexpr uint8_t channels = 2;
    static constexpr uint8_t pads = 2;
    static constexpr bool buffer = true;
    static constexpr bool present() { return dac_present(); }
    static constexpr bool known() { return analog_known; }

    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(dac_base()); }
    static constexpr Irq irq() { return DAC1_IRQn; }
    static void bus_clock(bool on) { Rcc::ahb2_clock(RCC_AHB2ENR_DAC1EN, on); }
    static bool bus_clock() { return Rcc::ahb2_clock(RCC_AHB2ENR_DAC1EN); }
    static void reset() { Rcc::ahb2_reset(RCC_AHB2RSTR_DAC1RST); }

    static constexpr bool trigger_valid(Trigger t) { return dac_trigger_valid(t); }
    static constexpr uint32_t trigger_code(Trigger t) { return static_cast<uint32_t>(t); }
    static constexpr Trigger trigger_from(uint32_t code) { return static_cast<Trigger>(code); }

    /// ADCDACSEL's codes 0 and 1 are HCLK and SYSCLK (11.8.44).
    static bool kernel_clock_ok() { return Rcc::kernel_clock(5, RCC_CCIPR5_ADCDACSEL_Pos, 3) <= 1u; }
    static void hold_clock(HoldClock c) {
        (void)Rcc::kernel_clock(5, RCC_CCIPR5_DACSEL_Pos, 1, static_cast<uint32_t>(c));
    }

    /// tTRIM, 50 us at least (DS14258 table 98 on the H562).
    static constexpr uint32_t trim_settle_us = 50;

    /// GPDMA requests 2 and 3 (table 142).
    static constexpr uint8_t dma_request(uint8_t ch) { return gpdma_dac_request(ch); }
    /// A stream's level unless the program names one: above the copies,
    /// below the receivers.
    static constexpr DmaPriority stream_level = DmaPriority::low_weight_high;
    template <typename Engine>
    static void arm_stream(volatile void* data, uint8_t request, DmaPriority level) {
        Engine::arm(data, request, level);
    }
};
static_assert(DacV2Chip<Stm32h5Dac>);

// ---- the names a program uses ------------------------------------------------------

using Dac = DacV2<Stm32h5Dac>;
using DacChannelConfig = DacV6Config<DacTrigger>;
using DacMode = DacV6Mode;
using DacWave = DacV2Wave;
using DacFlag = DacV2Flag<DacV6Regs>;

constexpr bool dac_channel_config_valid(const DacChannelConfig& c) { return dac_v2_config_valid<Stm32h5Dac>(c); }

} // namespace brio
