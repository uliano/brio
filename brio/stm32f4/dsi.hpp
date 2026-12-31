/*
 * dsi.hpp
 *
 * The STM32F4's DSI Host (RM0386 ch. 18): a display driven over MIPI DSI,
 * the LTDC's frame turned into packets and the panel's own commands beside
 * it. The block is version 1 of ST's DSI Host and its driver is the
 * version's (brio/st/dsi_v1.hpp, docs/st/dsi_v1.md); this file is what the
 * STM32F4 decides around it and the names a program uses:
 *
 *   #include "stm32f4/dsi.hpp"
 *
 *   (void)brio::Dsi::init<link, 8'000'000u>();      // the HSE's rate
 *   (void)brio::Dsi::colour(brio::DsiColor::rgb888, panel);
 *   (void)brio::Dsi::command_mode(800);
 *   brio::Dsi::enable();
 *
 * The vocabulary - DsiConfig and its parts, the PLL's solver, the lanes'
 * times, the frame's conversion - comes with it and compiles on every part.
 * `Dsi` is refused, when a program uses it, on a part without the block: it
 * is on the STM32F469 and F479 alone, in front of their LTDC
 * (stm32f4/ltdc.hpp).
 *
 * One block, on APB2 (its gate and its reset are bit 27 of RCC_APB2ENR and
 * RCC_APB2RSTR), with one interrupt line. Its PLL takes the HSE and nothing
 * else.
 *
 * THE LANE BYTE CLOCK HAS A SECOND SOURCE, the main PLL's R output, chosen
 * by RCC_DCKCFGR.DSISEL for a program that keeps the DSI's own PLL off. The
 * clock task fixes PLLR at 2, whose output is above the lane byte clock's
 * 62.5 MHz at every rate it runs, so the selector is read here and never
 * written.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/dsi_v1.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/ltdc.hpp"

namespace brio {

struct Stm32f4Dsi : Stm32f4Chip {
    static constexpr bool present = dsi_present();
    [[gnu::always_inline]] static DsiV1Regs::Block<Word>& regs() {
        return block_at<DsiV1Regs::Block<Word>>(dsi_base());
    }

    static constexpr IRQn_Type irq() { return dsi_irq(); }

    /// RCC_APB2ENR.DSIEN, clear at reset.
    static void clock(bool on) { Rcc::apb2_clock(dsi_clock_mask(), on); }
    static bool clock() { return Rcc::apb2_clock(dsi_clock_mask()); }
    /// RCC_APB2RSTR.DSIRST: the wrapper and the host together.
    static void reset() {
        clock(true);
        Rcc::apb2_reset(dsi_reset_mask());
    }
};

static_assert(DsiV1Chip<Stm32f4Dsi>);

/// The version's driver and this family's clock selector.
template <typename C>
struct Stm32f4DsiBlock : DsiV1<C> {
    /// RCC_DCKCFGR.DSISEL: whether the lane byte clock comes from the main
    /// PLL's R output instead of the D-PHY.
    static bool byte_clock_from_pllr() { return dsi_byte_clock_from_pllr(); }
};

/// The name a program uses.
using Dsi = Stm32f4DsiBlock<Stm32f4Dsi>;

} // namespace brio
