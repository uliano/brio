/*
 * dac.hpp (stm32f4)
 *
 * The STM32F4's digital-to-analog converter (RM0090 ch. 14, RM0390 ch. 14,
 * RM0386 ch. 15). The block is version 2 of ST's design and its driver is
 * brio/st/dac_v2.hpp, which the STM32G0, the STM32G4 and the STM32H5 share:
 * read its opening comment for the smallest use and every rule of calling.
 * This file states what the STM32F4 decides around the block and gives the
 * driver's types the names a program uses:
 *
 *   Dac               the converter, one channel or two
 *   DacChannelConfig  one channel's setting, with DacTrigger and DacWave
 *   DacFlag           the status flags by channel
 *
 * The family's facts (docs/stm32f4/dac.md):
 *
 *  - The STM32F401, STM32F411 and STM32F412 have no DAC; `Dac` does not
 *    compile there, the vocabulary does.
 *  - Channel 0 is DAC_OUT1 on PA4, channel 1 DAC_OUT2 on PA5, and the pad is
 *    the only way out: the output is connected as soon as the channel is on
 *    (14.3). A pad's reset state here is not analog, so claim_pad() comes
 *    before enable().
 *  - The converter sits on APB1. The vector is TIM6's too.
 *  - Each channel's DMA request is wired to one place, channel 7 of DMA1's
 *    stream 5 or 6: engine_placed() checks an engine against it. The
 *    family's engines play a block and end, so there is no claim_stream():
 *    a program arms its engine on data_address_12r(ch) with words.
 *  - ES0206 2.6.1, ES0298 2.7.1, ES0321 2.7.1: clearing DMAEN does not take
 *    back a request already raised, and an engine armed anew would answer it
 *    before the first trigger. The way back from an underrun is their
 *    sequence: stop_dma(ch), the stream stopped, release(), which closes the
 *    clock gate, init(), then the converter, the DMA and the trigger set up
 *    as the first time.
 *  - ES0206 2.6.2, ES0298 2.7.2, ES0321 2.7.2: where software and hardware
 *    triggers are used together, a trigger in the very cycle of the DMA's
 *    acknowledge loses its underrun flag.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/dac_v2.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "util/analog.hpp"
#include "util/register.hpp"

namespace brio {

/// What moves a triggered channel (RM0090 table 94), by the block's code.
/// Every code carries something; a part may lack the timer behind it.
enum class DacTrigger : uint8_t {
    tim6_trgo = 0, tim8_trgo = 1, tim7_trgo = 2, tim5_trgo = 3, tim2_trgo = 4, tim4_trgo = 5,
    exti9 = 6, software = 7,
};

/// The timer behind a trigger, 0 for the two that have none.
constexpr uint8_t dac_trigger_timer(DacTrigger t) {
    constexpr uint8_t timers[] = {6, 8, 7, 5, 2, 4};
    const uint8_t code = static_cast<uint8_t>(t);
    return code < 6u ? timers[code] : uint8_t{0};
}

constexpr bool dac_trigger_valid(DacTrigger t) {
    const uint8_t tim = dac_trigger_timer(t);
    return t <= DacTrigger::software && (tim == 0u || tim_present(tim));
}

/// The EXTI line behind DacTrigger::exti9.
inline constexpr uint8_t dac_exti_line = 9;

/// The pads of the two channels, on every part (14.3).
constexpr char dac_pad_port(uint8_t ch) { return ch < 2u ? 'A' : 0; }
constexpr uint8_t dac_pad_pin(uint8_t ch) { return ch == 0u ? 4u : ch == 1u ? 5u : 0xFFu; }

/// The STM32F4's DAC as the driver's table (DacV2Chip).
struct Stm32f4Dac : Stm32f4Chip {
    using Regs = DacV2Regs;
    using Trigger = DacTrigger;
    using Out1 = Pin<'A', 4>;
    using Out2 = Pin<'A', 5>;

    static constexpr uint8_t instance = 1;
    /// The reference manual's number: the device header declares both
    /// channels everywhere. One on a part whose manual was not read.
    static constexpr uint8_t channels = dac_channel_facts().channels;
    static constexpr uint8_t pads = channels;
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

    /// The request's place in the controller (RM0090 table 43): false on a
    /// part whose table was not read. An empty slot sits anywhere.
    template <typename Engine>
    static constexpr bool engine_placed(uint8_t ch) {
        if constexpr (!Engine::present) {
            return true;
        } else {
            return dac_dma_placement_valid(ch, Engine::controller, Engine::stream, Engine::channel);
        }
    }
    static constexpr DmaPlacements dma_placements(uint8_t ch) { return dac_dma_placements(ch); }
};
static_assert(DacV2Chip<Stm32f4Dac>);

// ---- the names a program uses ------------------------------------------------------

using Dac = DacV2<Stm32f4Dac>;
using DacChannelConfig = DacV2Config<DacTrigger>;
using DacWave = DacV2Wave;
using DacFlag = DacV2Flag<DacV2Regs>;

constexpr bool dac_channel_config_valid(const DacChannelConfig& c) { return dac_v2_config_valid<Stm32f4Dac>(c); }

} // namespace brio
