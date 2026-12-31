/*
 * dma.hpp (stm32g0)
 *
 * The STM32G0's DMA controllers (RM0444 ch. 10) and the request
 * multiplexer in front of them (ch. 11). The blocks are version 1 of ST's
 * basic DMA and version 1 of its DMAMUX, and their drivers are
 * brio/st/bdma_v1.hpp and brio/st/dmamux_v1.hpp, which the STM32G4 shares:
 * read their opening comments for the types, the smallest uses and every
 * rule of calling. This file states what the STM32G0 decides around the
 * blocks and gives the drivers' types the names a program uses:
 *
 *   Dma<n>, DmaChannel<n, ch>     a controller and one of its channels
 *   DmaTxEngine, DmaRxEngine      a transport's two engines, a run each way
 *                                 or, receiving, a ring for ever
 *   DmaLoopEngine                 one table played for ever
 *   DmaPingPongEngine             two buffers filled in turn
 *   DmaCopyEngine                 memory to memory
 *   DmaMux, DmaMuxGenerator<x>    the multiplexer and its request generators
 *
 * The family's facts (docs/stm32g0/dma.md):
 *
 *  - DMA1 with seven channels, five on the G03x and G04x; DMA2 with five
 *    more on the G0B1 and G0C1 alone (table 49).
 *  - Three interrupt lines serve every channel: channel 1 alone, channels 2
 *    and 3, and one for DMA1's channels from 4, all of DMA2's and the
 *    multiplexer's overruns (table 61), so a handler calls the body of each
 *    engine it owns there.
 *  - The multiplexer's channels 0 to 6 are DMA1's 1 to 7, 7 to 11 are DMA2's
 *    (11.3.2). It has no clock gate and no reset bit of its own: it is
 *    clocked while a controller is, and RESETTING EITHER CONTROLLER RESETS
 *    IT, under every channel of both (5.4.10, 5.4.14).
 *
 * The request numbers are the peripherals' (table 55, "assignment of
 * multiplexer inputs to resources"): no device header declares one, so each
 * driver publishes its own (Usart<n>::dma_rx_request(),
 * Tim<n>::dma_update_request() and their kin).
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/bdma_v1.hpp"
#include "st/dmamux_v1.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/dma_engine.hpp"

namespace brio {

/// The STM32G0's instances of the two blocks (BdmaV1Chip, DmamuxV1Chip).
struct Stm32g0Dma : Stm32g0Chip, BdmaV1Book {
    template <uint8_t n>
    static constexpr uint8_t dma_channels() {
        return dma_present(n) ? brio::dma_channels(n) : uint8_t{0};
    }
    template <uint8_t n>
    [[gnu::always_inline]] static BdmaV1Regs::Block<Word>& dma_regs() {
        return block_at<BdmaV1Regs::Block<Word>>(dma_base(n));
    }
    template <uint8_t n>
    static void dma_clock(bool on) {
        Rcc::ahb_clock(dma_clock_mask(n), on);
    }
    template <uint8_t n>
    static bool dma_clock() {
        return Rcc::ahb_clock(dma_clock_mask(n));
    }
    /// The multiplexer with it.
    template <uint8_t n>
    static void dma_reset() {
        Rcc::ahb_reset(dma_reset_mask(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type dma_irq(uint8_t ch) {
        return dma_channel_irq(n, ch);
    }
    template <uint8_t n, uint8_t ch>
    static void dma_route(uint8_t request) {
        (void)DmamuxV1<Stm32g0Dma>::request(dmamux_channel_of(n, ch), request);
    }
    static uint32_t dma_address(const volatile void* at) { return reinterpret_cast<uint32_t>(at); }

    [[gnu::always_inline]] static DmamuxV1Regs::Block<Word>& dmamux_regs() {
        return block_at<DmamuxV1Regs::Block<Word>>(dmamux_channel_base(0));
    }
    static constexpr uint8_t dmamux_channel_count = dmamux_channels();
    /// Tables 56 and 57: inputs 0 to 22.
    static constexpr uint8_t dmamux_input_count = 23;
    static constexpr uint8_t dmamux_register(uint8_t channel) { return channel; }
};

static_assert(BdmaV1Chip<Stm32g0Dma> && DmamuxV1Chip<Stm32g0Dma>);

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
using Dma = BdmaV1<Stm32g0Dma, n>;

using DmaChannelConfig = BdmaV1Config<DmaPriority>;
using DmaTransfer = BdmaV1Transfer<DmaPriority>;
constexpr bool dma_channel_config_valid(const DmaChannelConfig& c) { return bdma_v1_config_valid(c); }
constexpr bool dma_transfer_valid(const DmaTransfer& t) { return bdma_v1_transfer_valid(t); }
constexpr uint32_t dma_ccr_config(const DmaChannelConfig& c, uint32_t v = 0) { return bdma_v1_ccr(c, v); }

template <uint8_t n, uint8_t ch>
struct DmaChannel : BdmaV1Channel<Stm32g0Dma, n, ch> {
    /// The multiplexer's channel wired to this one (11.3.2).
    static constexpr uint8_t mux_channel = dmamux_channel_of(n, ch);
};

template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
using DmaTxEngine = BdmaV1TxEngine<Stm32g0Dma, n, ch, Elem>;
template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
using DmaRxEngine = BdmaV1RxEngine<Stm32g0Dma, n, ch, Elem>;
template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
using DmaLoopEngine = BdmaV1LoopEngine<Stm32g0Dma, n, ch, Elem>;
template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
using DmaPingPongEngine = BdmaV1PingPongEngine<Stm32g0Dma, n, ch, Elem>;
template <uint8_t n, uint8_t ch>
using DmaCopyEngine = BdmaV1CopyEngine<Stm32g0Dma, n, ch>;

using DmaMux = DmamuxV1<Stm32g0Dma>;
template <uint8_t x>
using DmaMuxGenerator = DmamuxV1Generator<Stm32g0Dma, x>;
constexpr bool dmamux_sync_valid(const DmaMuxSync& s) { return DmaMux::sync_valid(s); }

/// The multiplexer's trigger and synchronization inputs 0 to 15 are the EXTI's
/// lines 0 to 15, one for one (tables 56 and 57). The EXTI's SWIER raises one
/// from software, which is how a generator runs with no wire.
constexpr uint8_t dmamux_trigger_exti(uint8_t line) { return line; }

} // namespace brio
