/*
 * dma.hpp (stm32g4)
 *
 * The STM32G4's DMA controllers (RM0440 ch. 12) and the request multiplexer
 * in front of them (ch. 13). The blocks are version 1 of ST's basic DMA and
 * version 1 of its DMAMUX, and their drivers are brio/st/bdma_v1.hpp and
 * brio/st/dmamux_v1.hpp, which the STM32G0 shares: read their opening
 * comments for the types, the smallest uses and every rule of calling. This
 * file states what the STM32G4 decides around the blocks and gives the
 * drivers' types the names a program uses:
 *
 *   Dma<n>, DmaChannel<n, ch>     a controller and one of its channels
 *   DmaTxEngine, DmaRxEngine      a transport's two engines, a run each way
 *                                 or, receiving, a ring for ever
 *   DmaLoopEngine                 one table played for ever
 *   DmaPingPongEngine             two buffers filled in turn
 *   DmaCopyEngine                 memory to memory
 *   DmaMux, DmaMuxGenerator<x>    the multiplexer and its request generators
 *
 * The family's facts (docs/stm32g4/dma.md):
 *
 *  - Two controllers on every part, of eight channels each, or six on the
 *    category 2 parts (table 87).
 *  - Every channel has an interrupt line of its own, and so have the
 *    multiplexer's overruns (table 100).
 *  - The multiplexer's channels are DMA1's and then DMA2's (13.3.2). It has a
 *    clock gate and a reset bit of its own (7.4.14, 7.4.8): Dma<n>::bus_clock()
 *    opens its gate with the controller's and closes it with the last one's,
 *    and Dma<n>::reset() leaves it alone.
 *
 * The request numbers are the peripherals' (table 93): no device header
 * declares one, so each driver publishes its own (Usart<n>::dma_rx_request(),
 * Spi<n>::dma_tx_request() and their kin).
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/bdma_v1.hpp"
#include "st/dmamux_v1.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/dma_engine.hpp"

namespace brio {

/// The STM32G4's instances of the two blocks (BdmaV1Chip, DmamuxV1Chip).
struct Stm32g4Dma : Stm32g4Chip, BdmaV1Book {
    template <uint8_t n>
    static constexpr uint8_t dma_channels() {
        return brio::dma_channels(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static BdmaV1Regs::Block<Word>& dma_regs() {
        return block_at<BdmaV1Regs::Block<Word>>(dma_base(n));
    }
    /// The multiplexer's gate stands while either controller's does.
    template <uint8_t n>
    static void dma_clock(bool on) {
        if (on) {
            Rcc::ahb1_clock(dma_clock_mask(n) | dmamux_clock_mask, true);
            return;
        }
        Rcc::ahb1_clock(dma_clock_mask(n), false);
        if (!Rcc::ahb1_clock(dma_clock_mask(n == 1u ? 2 : 1))) {
            Rcc::ahb1_clock(dmamux_clock_mask, false);
        }
    }
    template <uint8_t n>
    static bool dma_clock() {
        return Rcc::ahb1_clock(dma_clock_mask(n) | dmamux_clock_mask);
    }
    template <uint8_t n>
    static void dma_reset() {
        Rcc::ahb1_reset(dma_reset_mask(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type dma_irq(uint8_t ch) {
        return dma_channel_irq(n, ch);
    }
    template <uint8_t n, uint8_t ch>
    static void dma_route(uint8_t request) {
        (void)DmamuxV1<Stm32g4Dma>::request(dmamux_channel_of(n, ch), request);
    }
    static uint32_t dma_address(const volatile void* at) { return reinterpret_cast<uint32_t>(at); }

    [[gnu::always_inline]] static DmamuxV1Regs::Block<Word>& dmamux_regs() {
        return block_at<DmamuxV1Regs::Block<Word>>(DMAMUX1_BASE);
    }
    static constexpr uint8_t dmamux_channel_count = dmamux_channels();
    /// Tables 94 and 95: inputs 0 to 20.
    static constexpr uint8_t dmamux_input_count = 21;
    static constexpr uint8_t dmamux_register(uint8_t channel) { return dmamux_register_of(channel); }
};

static_assert(BdmaV1Chip<Stm32g4Dma> && DmamuxV1Chip<Stm32g4Dma>);

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
using Dma = BdmaV1<Stm32g4Dma, n>;

using DmaChannelConfig = BdmaV1Config<DmaPriority>;
using DmaTransfer = BdmaV1Transfer<DmaPriority>;
constexpr bool dma_channel_config_valid(const DmaChannelConfig& c) { return bdma_v1_config_valid(c); }
constexpr bool dma_transfer_valid(const DmaTransfer& t) { return bdma_v1_transfer_valid(t); }
constexpr uint32_t dma_ccr_config(const DmaChannelConfig& c, uint32_t v = 0) { return bdma_v1_ccr(c, v); }

template <uint8_t n, uint8_t ch>
struct DmaChannel : BdmaV1Channel<Stm32g4Dma, n, ch> {
    /// The multiplexer's channel wired to this one (13.3.2).
    static constexpr uint8_t mux_channel = dmamux_channel_of(n, ch);
};

template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
using DmaTxEngine = BdmaV1TxEngine<Stm32g4Dma, n, ch, Elem>;
template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
using DmaRxEngine = BdmaV1RxEngine<Stm32g4Dma, n, ch, Elem>;
template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
using DmaLoopEngine = BdmaV1LoopEngine<Stm32g4Dma, n, ch, Elem>;
template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
using DmaPingPongEngine = BdmaV1PingPongEngine<Stm32g4Dma, n, ch, Elem>;
template <uint8_t n, uint8_t ch>
using DmaCopyEngine = BdmaV1CopyEngine<Stm32g4Dma, n, ch>;

using DmaMux = DmamuxV1<Stm32g4Dma>;
template <uint8_t x>
using DmaMuxGenerator = DmamuxV1Generator<Stm32g4Dma, x>;
constexpr bool dmamux_sync_valid(const DmaMuxSync& s) { return DmaMux::sync_valid(s); }

/// The multiplexer's trigger and synchronization inputs 0 to 15 are the EXTI's
/// lines 0 to 15, one for one (tables 94 and 95).
constexpr uint8_t dmamux_trigger_exti(uint8_t line) { return line; }

} // namespace brio
