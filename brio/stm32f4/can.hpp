/*
 * can.hpp (stm32f4)
 *
 * The STM32F4's controller area network (RM0090 ch. 32, RM0390 ch. 30). The
 * block is ST's bxCAN and its driver is brio/st/bxcan.hpp: read its opening
 * comment for the types, the smallest use and every rule of calling. This
 * file states what the STM32F4 decides around the block and gives the
 * driver's types the names a program uses:
 *
 *   Can<1>, Can<2>, Can<3>   the instances
 *   CanPins                  the two pads of a node
 *
 * The bit-timing search, the filter words and the frame depend on no
 * instance and are there on every part.
 *
 * The family's facts (docs/stm32f4/can.md):
 *
 *  - CAN1 and CAN2 come as a pair, the F413 and F423 add a third, and the
 *    F401, F410 and F411 have none. The bit time is counted in PCLK1
 *    periods.
 *  - CAN1 holds the 28 filter banks of the pair, so a program that filters
 *    on CAN2 opens CAN1's clock too (filter_clock()). CAN3 has banks of its
 *    own; how many is in RM0430, which was not read, and every filter verb
 *    on Can<3> refuses.
 *  - Four interrupt lines an instance, shared with nothing.
 *  - The time-triggered mode does not work: options() refuses it on every
 *    part class whose errata sheet was read.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/bxcan.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/pin.hpp"

namespace brio {

/// The STM32F4's instances of the block (BxcanChip).
struct Stm32f4Can : Stm32f4Chip {
    using PinPull = brio::PinPull;

    template <uint8_t n>
    static constexpr bool present() {
        return can_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static BxcanRegs::Block<Word>& regs() {
        return block_at<BxcanRegs::Block<Word>>(can_base(n));
    }

    template <uint8_t n>
    static constexpr IRQn_Type tx_irq() {
        return can_tx_irq(n);
    }
    template <uint8_t n>
    static constexpr IRQn_Type rx_irq(uint8_t fifo) {
        return can_rx_irq(n, fifo);
    }
    template <uint8_t n>
    static constexpr IRQn_Type sce_irq() {
        return can_sce_irq(n);
    }

    /// RCC_APB1ENR and RCC_APB1RSTR, a bit an instance.
    template <uint8_t n>
    static void can_clock(bool on) {
        Rcc::apb1_clock(can_clock_mask(n), on);
    }
    template <uint8_t n>
    static bool can_clock() {
        return Rcc::apb1_clock(can_clock_mask(n));
    }
    template <uint8_t n>
    static void can_reset() {
        Rcc::apb1_reset(can_reset_mask(n));
    }

    template <uint8_t n>
    static constexpr BxcanFilterBlock filters() {
        return {can_filter_master(n), can_filter_banks(n), n != 3u && can_dual()};
    }

    static constexpr bool time_triggered_works = !can_ttcm_erratum();
    static constexpr PinSpeed can_tx_speed = PinSpeed::high;
};

static_assert(BxcanChip<Stm32f4Can>);

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
using Can = Bxcan<Stm32f4Can, n>;

using CanPins = BxcanPins<PinSel>;

} // namespace brio
