/*
 * ltdc.hpp
 *
 * The STM32F4's LCD-TFT display controller (RM0090 ch. 16): a rectangle of
 * memory shown on a parallel RGB panel. The block is version 1 of ST's LTDC
 * and its driver is the version's (brio/st/ltdc_v1.hpp,
 * docs/st/ltdc_v1.md); this file is what the STM32F4 decides around it, the
 * pixel clock above all, and the names a program uses:
 *
 *   #include "stm32f4/ltdc.hpp"
 *
 *   (void)brio::Ltdc::pixel_clock(pll);         // this family's own verb
 *   (void)brio::Ltdc::timing(panel);
 *   (void)brio::LtdcLayer<1>::configure(layer, panel);
 *
 * LtdcTiming, LtdcLayerConfig, LtdcFramebuffer and the pixel packers come
 * with it, and compile on every part. `Ltdc` and `LtdcLayer` are refused,
 * when a program uses them, on a part without the block: it is on the
 * STM32F429, F439, F469 and F479.
 *
 * One block, on APB2 (its gate and its reset are bit 26 of RCC_APB2ENR and
 * RCC_APB2RSTR, 6.3.14 and 6.3.9), with two interrupt lines.
 *
 * THE PIXEL CLOCK IS A PLL OF ITS OWN. LCD_CLK comes off PLLSAI's R output
 * through RCC_DCKCFGR's PLLSAIDIVR (16.3.2, 6.3.25): `Rcc`'s pllsai verbs
 * and `lcd_clock_config_for()` (stm32f4/clock.hpp) are the arithmetic,
 * `Ltdc::pixel_clock()` runs it. It is a setup verb: it waits for PLLSAI to
 * stop and to lock, each wait Rcc::ready_spins polls at most, and answers
 * false rather than hanging.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/ltdc_v1.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"

namespace brio {

struct Stm32f4Ltdc : Stm32f4Chip {
    static constexpr bool present = ltdc_present();
    [[gnu::always_inline]] static LtdcV1Regs::Block<Word>& regs() {
        return block_at<LtdcV1Regs::Block<Word>>(ltdc_base());
    }

    static constexpr IRQn_Type irq() { return ltdc_irq(); }
    static constexpr IRQn_Type error_irq() { return ltdc_error_irq(); }

    /// RCC_APB2ENR.LTDCEN, clear at reset.
    static void clock(bool on) { Rcc::apb2_clock(ltdc_clock_mask(), on); }
    static bool clock() { return Rcc::apb2_clock(ltdc_clock_mask()); }
    static void reset() {
        clock(true);
        Rcc::apb2_reset(ltdc_reset_mask());
    }
};

static_assert(LtdcV1Chip<Stm32f4Ltdc>);

/// The version's driver and this family's pixel clock.
template <typename C>
struct Stm32f4LtdcBlock : LtdcV1<C> {
    /// Bring LCD_CLK up at `lcd_hz` off the root the main PLL is using,
    /// through PLLSAI's R output and RCC_DCKCFGR's divider: the PLL
    /// stopped, the triple written, the PLL started and waited for (each
    /// wait Rcc::ready_spins polls at most). A setup verb, main context.
    /// False - with the PLL left off - when the rate is not exactly
    /// reachable, when the part's PLL has no R output, or when the PLL
    /// does not lock.
    ///
    /// `root_hz` is HSE's rate for a system clock off HSE and the HSI's
    /// 16 MHz otherwise: this PLL shares PLLCFGR.PLLSRC and PLLM with
    /// the main one, so it is the SYSTEM's choice of root and divider
    /// that fixes the VCO input here.
    static bool pixel_clock(uint32_t root_hz, uint32_t lcd_hz) {
        const LcdClockConfig c = lcd_clock_config_for(root_hz, lcd_hz, Rcc::pll_m());
        if (c.pll.n == 0u) {
            return false;
        }
        return pixel_clock(c);
    }

    /// The same from a triple solved at compile time, which is what an
    /// application with one panel does: `lcd_clock_config_for()` is
    /// constexpr and its result can be a static_assert away from being
    /// wrong.
    static bool pixel_clock(const LcdClockConfig& c) {
        if (c.pll.n == 0u || !pllsai_has_r() || !pllsai_has_lcd_divider()) {
            return false;
        }
        Rcc::pllsai_enable(false);
        if (!Rcc::pllsai_wait(false)) {
            return false;
        }
        if (!Rcc::lcd_clock_divider(c.divider) || !Rcc::pllsai_configure(c.pll)) {
            return false;
        }
        Rcc::pllsai_enable(true);
        return Rcc::pllsai_wait(true);
    }

    /// LCD_CLK as the registers now hold it, given the root the PLLs
    /// share. Zero when the PLL is off or the part has no R output.
    static uint32_t pixel_clock(uint32_t root_hz) {
        if (!Rcc::pllsai_ready()) {
            return 0u;
        }
        return lcd_clock_hz(pllsai_r_hz(root_hz, Rcc::pllsai_config(), Rcc::pll_m()),
                            Rcc::lcd_clock_divider());
    }
};

/// The names a program uses.
using Ltdc = Stm32f4LtdcBlock<Stm32f4Ltdc>;
template <uint8_t layer>
using LtdcLayer = LtdcV1Layer<Stm32f4Ltdc, layer>;

} // namespace brio
