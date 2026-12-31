/*
 * dma.hpp (stm32f4)
 *
 * The STM32F4's two DMA controllers (RM0090 ch. 10; ch. 9 of RM0368, RM0383,
 * RM0386 and RM0390). The block is version 2 of ST's DMA controller, and its
 * driver is brio/st/dma_v2.hpp: read its opening comment for the types, the
 * smallest use and every rule of calling. This file states what the STM32F4
 * decides around the block and gives the driver's types the names a program
 * uses:
 *
 *   Dma<n>, DmaStream<n, s>       a controller and one of its eight streams
 *   DmaTxEngine, DmaRxEngine      a transport's two engines, a run each way
 *                                 or, receiving, a ring for ever
 *   DmaCopyEngine                 memory to memory, on a stream of DMA2
 *
 * The family's facts (docs/stm32f4/dma.md):
 *
 *  - Two controllers on every part, and only DMA2 can move memory to memory:
 *    DMA1's peripheral port, the source of such a block, is not connected to
 *    the bus matrix (figures 33 and 34, note 1).
 *  - Every stream has an interrupt line of its own (table 61).
 *  - Which peripheral drives which channel of which stream is wired, and
 *    differs by part (tables 43 and 44). No device header carries the map, so
 *    stm32f4/device_tables.hpp states the cells of the parts whose manual was
 *    read, and each peripheral's driver checks an engine's stream and channel
 *    against them when the program compiles.
 *
 * Two errata reach this file:
 *
 *  - A register written right after its clock was enabled may miss the write
 *    (ES0206 2.2.7, ES0298 2.2.7): stm32f4/clock.hpp's Rcc::ahb1_clock()
 *    reads the enable register back, the workaround, for every caller.
 *  - On the STM32F411 a transfer of DMA2 that reaches a GPIO register through
 *    the PERIPHERAL port while an APB2 request is served can be performed
 *    several times (ES0287 2.2.11). The workaround is to put such a
 *    destination on the memory port, which a program can express and this
 *    driver cannot choose: only the program knows what its addresses are.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/dma_v2.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/dma_engine.hpp"

namespace brio {

/// The STM32F4's instances of the block (DmaV2Chip).
struct Stm32f4Dma : Stm32f4Chip {
    template <uint8_t n>
    static constexpr bool dma_present() {
        return brio::dma_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static DmaV2Regs::Block<Word>& dma_regs() {
        return block_at<DmaV2Regs::Block<Word>>(dma_base(n));
    }
    template <uint8_t n>
    static void dma_clock(bool on) {
        Rcc::ahb1_clock(dma_clock_mask(n), on);
    }
    template <uint8_t n>
    static bool dma_clock() {
        return Rcc::ahb1_clock(dma_clock_mask(n));
    }
    template <uint8_t n>
    static void dma_reset() {
        Rcc::ahb1_reset(dma_reset_mask(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type dma_irq(uint8_t s) {
        return dma_stream_irq(n, s);
    }
    template <uint8_t n>
    static constexpr bool dma_memory_to_memory() {
        return dma_memory_to_memory_capable(n);
    }
    [[gnu::always_inline]] static uint32_t dma_address(const volatile void* at) {
        return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(at));
    }
};

static_assert(DmaV2Chip<Stm32f4Dma>);
static_assert(dma_streams == DmaV2Regs::stream_count && dma_channels == dma_v2_channels &&
                  dma_fifo_words * 4u == dma_v2_fifo_bytes && dma_max_items == DmaV2Regs::Ndtr::ndt,
              "what the reserve and dma_engine.hpp say of the block is what the block is");

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
using Dma = DmaV2<Stm32f4Dma, n>;
template <uint8_t n, uint8_t s>
using DmaStream = DmaV2Stream<Stm32f4Dma, n, s>;

using DmaStreamConfig = DmaV2Config<DmaPriority>;
using DmaTransfer = DmaV2Transfer<DmaPriority>;
constexpr bool dma_stream_config_valid(const DmaStreamConfig& c, uint8_t controller) {
    return dma_v2_config_valid(c, dma_memory_to_memory_capable(controller));
}
inline bool dma_transfer_valid(const DmaTransfer& t, uint8_t controller) {
    return dma_v2_transfer_valid<Stm32f4Dma>(t, dma_memory_to_memory_capable(controller));
}
constexpr uint32_t dma_control_word(const DmaStreamConfig& c) { return dma_v2_control_word(c); }
constexpr uint32_t dma_fifo_word(const DmaStreamConfig& c) { return dma_v2_fifo_word(c); }
/// The DmaFlag bits an engine armed with `i` hands back from service(), and
/// the SxCR enables behind them.
constexpr uint32_t dma_interrupt_flags(DmaInterrupts i) { return dma_v2_detail::flags<Stm32f4Dma>(i); }
constexpr uint32_t dma_interrupt_enables(DmaInterrupts i) { return dma_v2_detail::enables<Stm32f4Dma>(i); }

template <uint8_t n, uint8_t s, uint8_t ch, typename Elem = uint8_t>
using DmaTxEngine = DmaV2TxEngine<Stm32f4Dma, n, s, ch, Elem>;
template <uint8_t n, uint8_t s, uint8_t ch, typename Elem = uint8_t>
using DmaRxEngine = DmaV2RxEngine<Stm32f4Dma, n, s, ch, Elem>;
template <uint8_t n, uint8_t s>
using DmaCopyEngine = DmaV2CopyEngine<Stm32f4Dma, n, s>;

} // namespace brio
