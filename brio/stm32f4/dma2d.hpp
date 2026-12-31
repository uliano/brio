/*
 * dma2d.hpp
 *
 * The STM32F4's Chrom-Art accelerator (RM0090 ch. 11): the engine that
 * fills, copies, converts and blends rectangles of pixels without the CPU.
 * The block is version 1 of ST's DMA2D and its driver is the version's
 * (brio/st/dma2d_v1.hpp, docs/st/dma2d_v1.md); this file is what the
 * STM32F4 decides around it, and the name a program uses:
 *
 *   #include "stm32f4/dma2d.hpp"
 *
 *   brio::Dma2d::init();
 *   (void)brio::Dma2d::fill(frame, 0xFFFF'0000u, {.pixels = 64, .lines = 32});
 *   (void)brio::Dma2d::wait();
 *
 * Dma2dSource, Dma2dOutput, Dma2dArea and the other words of a description
 * come with it, and compile on every part. `Dma2d` itself is refused, when a
 * program uses it, on a part without the block: it is on the STM32F42x,
 * F43x, F469 and F479, two of which (the F427 and the F437) have no display
 * controller beside it.
 *
 * One block, on AHB1 (its gate and its reset are bit 23 of RCC_AHB1ENR and
 * RCC_AHB1RSTR, 6.3.10 and 6.3.5) at HCLK, with an interrupt line of its
 * own. Its bus reaches the internal SRAM, the flash and the external
 * memories, and not the core-coupled RAM at 0x1000'0000 (2.1.9, 2.3.1).
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/dma2d_v1.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"

namespace brio {

struct Stm32f4Dma2d : Stm32f4Chip {
    static constexpr bool present = dma2d_present();
    [[gnu::always_inline]] static Dma2dV1Regs::Block<Word>& regs() {
        return block_at<Dma2dV1Regs::Block<Word>>(dma2d_base());
    }

    static constexpr IRQn_Type irq() { return dma2d_irq(); }

    /// RCC_AHB1ENR.DMA2DEN, clear at reset.
    static void clock(bool on) { Rcc::ahb1_clock(dma2d_clock_mask(), on); }
    static bool clock() { return Rcc::ahb1_clock(dma2d_clock_mask()); }
    static void reset() {
        clock(true);
        Rcc::ahb1_reset(dma2d_reset_mask());
    }
};

static_assert(Dma2dV1Chip<Stm32f4Dma2d>);

/// The name a program uses.
using Dma2d = Dma2dV1<Stm32f4Dma2d>;

} // namespace brio
