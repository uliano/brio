/*
 * dma.hpp (stm32h5)
 *
 * The STM32H5's two DMA controllers, GPDMA1 and GPDMA2 (RM0481 ch. 16). The
 * block is version 1 of ST's GPDMA and its driver is brio/st/gpdma_v1.hpp:
 * read its opening comment for the types, the smallest use and every rule of
 * calling. This file states what the STM32H5 decides around the block and
 * gives the driver's types the names a program uses:
 *
 *   Dma<n>              the controller, n = 1 or 2
 *   DmaChannel<n, ch>   one channel, ch = 0 to 7, and DmaBlock, a block a
 *                       program writes field by field
 *   DmaTxEngine<..>     a run of memory into a peripheral
 *   DmaRxEngine<..>     a run, or a ring, filled from one
 *   DmaLoopEngine<..>   a table played into a peripheral for ever
 *   DmaCopyEngine<..>   memory to memory
 *
 * The words an engine is armed with (DmaPriority, DmaIrq) and the empty
 * engine slot are stm32h5/dma_engine.hpp's, which a driver with an optional
 * engine includes in place of this file.
 *
 * The family's facts (docs/stm32h5/dma.md):
 *
 *  - Both controllers sit on AHB1 (RCC_AHB1ENR, RCC_AHB1RSTR), and have "the
 *    same channel-based implementation and [are] connected to the same
 *    requests and triggers" (16.3.1): any request on any of the sixteen
 *    channels, each with an interrupt line of its own.
 *  - Channels 0 to 3 have a FIFO of 8 bytes, 4 to 7 one of 32; 6 and 7 add
 *    the second dimension (table 140).
 *  - The STM32H503's controllers are in another manual (RM0492) and the
 *    STM32H5Ex and H5Fx's have more channels: this file refuses both.
 *
 * Errata: ES0565 (revisions A, Z, X and W) lists one GPDMA item, 2.2.2 - the
 * trigger named rtc_wut_trg is the RTC's wake-up INTERRUPT - and it bears
 * on triggers, which no engine here uses. The USART's 2.16.2 and 2.17.1
 * (DMAT cleared and set again stops the requests) are the USART driver's to keep,
 * and it never clears DMAT on a running transport.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/gpdma_v1.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dma_engine.hpp"

namespace brio {

/// The STM32H5's controllers (GpdmaV1Chip).
struct Stm32h5Gpdma : Stm32h5Chip {
    /// Declared by the device header, and described by RM0481.
    template <uint8_t n>
    static constexpr bool present() {
        return gpdma_known && gpdma_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static GpdmaV1Regs::Block<Word>& regs() {
        return block_at<GpdmaV1Regs::Block<Word>>(gpdma_base(n));
    }
    template <uint8_t n, uint8_t ch>
    static constexpr IRQn_Type irq() {
        return gpdma_irq(n, ch);
    }

    /// The gate. The enable reads the register back (stm32h5/clock.hpp's
    /// Rcc: two bus clocks before the controller's registers answer).
    template <uint8_t n>
    static void bus_clock(bool on) {
        Rcc::ahb1_clock(gpdma_clock_mask(n), on);
    }
    template <uint8_t n>
    static bool bus_clock() {
        return Rcc::ahb1_clock(gpdma_clock_mask(n));
    }
    template <uint8_t n>
    static void reset() {
        Rcc::ahb1_reset(gpdma_clock_mask(n));
    }

    /// Table 140, the same for both controllers (16.3.1).
    template <uint8_t, uint8_t ch>
    static constexpr uint8_t fifo_bytes() {
        return gpdma_fifo_bytes(ch);
    }
    template <uint8_t, uint8_t ch>
    static constexpr bool two_d() {
        return gpdma_two_d(ch);
    }

    /// The controllers' masters see the memory map the core sees.
    [[gnu::always_inline]] static uint32_t address(const volatile void* at) {
        return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(at));
    }

    /**
     * Are two addresses on one slave of the bus matrix, as far as a copy's
     * port choice cares: SRAM1, SRAM2 and SRAM3 apart (each its own slave,
     * RM0481 2.1 table 2 and figure 1; they follow one another under one top
     * byte, so two addresses are in one of them when neither boundary falls
     * between them), anything else by its top byte (the flash, AHB1, the APB
     * bridges). Measured (docs/st/gpdma_v1.md): a word copy within one SRAM
     * runs at 1.99 bytes a cycle over one port and at 1.77 split over the
     * two, the ports then queuing at one slave; between two SRAMs it runs at
     * 2.89 split and 1.59 over one port.
     */
    [[gnu::always_inline]] static constexpr bool one_slave(uint32_t a, uint32_t b) {
        const uint32_t sides = ((a - sram2_base) ^ (b - sram2_base)) | ((a - sram3_base) ^ (b - sram3_base));
        return (((a ^ b) >> 24) | (sides >> 31)) == 0u;
    }
};

static_assert(GpdmaV1Chip<Stm32h5Gpdma>);
static_assert(dma_max_bytes == gpdma_max_bytes,
              "the longest block of stm32h5/dma_engine.hpp and of the controller are one figure");

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
using Dma = GpdmaV1<Stm32h5Gpdma, n>;

using DmaBlock = GpdmaV1Block<DmaPriority>;

template <uint8_t n, uint8_t ch>
using DmaChannel = GpdmaV1Channel<Stm32h5Gpdma, n, ch>;

template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
using DmaTxEngine = GpdmaV1TxEngine<Stm32h5Gpdma, n, ch, Elem>;

template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
using DmaRxEngine = GpdmaV1RxEngine<Stm32h5Gpdma, n, ch, Elem>;

template <uint8_t n, uint8_t ch, typename Elem = uint32_t>
using DmaLoopEngine = GpdmaV1LoopEngine<Stm32h5Gpdma, n, ch, Elem>;

template <uint8_t n, uint8_t ch>
using DmaCopyEngine = GpdmaV1CopyEngine<Stm32h5Gpdma, n, ch>;

} // namespace brio
