/*
 * rng.hpp (stm32g0)
 *
 * The true random number generator of the STM32G0 parts with cryptography,
 * the STM32G041, G061, G081 and G0C1 (RM0444 ch. 19). The block is version 1
 * of ST's design, in its later form, and its driver is brio/st/rng_v1.hpp:
 * read its opening comment for the smallest use and every rule of calling.
 * This file states what the STM32G0 decides around the block and gives the
 * driver the name a program uses, Rng.
 *
 * The family's facts (docs/stm32g0/rng.md):
 *
 *  - The other parts carry no generator and declare no RNG_BASE; there the
 *    name Rng is not declared, so a program that uses it does not compile.
 *  - The RNG clock is SYSCLK divided by two, at every rate of the program's
 *    clock: RCC_CCIPR's RNGSEL offers the HSI16 over 8, 2 MHz, which is not
 *    above the monitor's f(HCLK)/32 at 64 MHz, SYSCLK, and the PLL's Q output,
 *    which this family's clock leaves off (5.2, 5.4.21). HCLK is SYSCLK here,
 *    so half of it clears the monitor's bar whatever the rate, and stays under
 *    the 48 MHz ST tested the generator at (19.6.2).
 *  - The interrupt line is shared with the AES unit.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/rng_v1.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"

namespace brio {

/// The clock monitor's divisor on this family (19.3.6).
inline constexpr uint32_t rng_clock_divisor = 32;

/// Whether the RNG clock clears the monitor's bar.
constexpr bool rng_clock_ratio_ok(uint32_t rng_clk_hz, uint32_t hclk_hz) {
    return rng_clock_ratio_ok(rng_clk_hz, hclk_hz, rng_clock_divisor);
}

#if defined(RNG_BASE)

/// The STM32G0's generator (RngV1Chip).
struct Stm32g0Rng : Stm32g0Chip {
    [[gnu::always_inline]] static RngV1Regs::Block<Word>& regs() { return block_at<RngV1Regs::Block<Word>>(RNG_BASE); }

    static constexpr bool conditions = true;
    static constexpr Irq line = AES_RNG_IRQn;

    /// RCC_AHBENR.RNGEN and RCC_AHBRSTR.RNGRST (5.4.14, 5.4.10).
    static void bus_clock(bool on) { Rcc::ahb_clock(RCC_AHBENR_RNGEN, on); }
    static bool bus_clock() { return Rcc::ahb_clock(RCC_AHBENR_RNGEN); }
    static void reset() { Rcc::ahb_reset(RCC_AHBRSTR_RNGRST); }

    /// SYSCLK over two (5.4.21), whatever the clock: the opening comment has
    /// the arithmetic.
    template <typename Clock>
    static bool start_clock() {
        Rcc::kernel_clock(RCC_CCIPR_RNGDIV_Pos, 1);
        Rcc::kernel_clock(RCC_CCIPR_RNGSEL_Pos, 2);
        return true;
    }
};

static_assert(RngV1Chip<Stm32g0Rng>);

using Rng = RngV1<Stm32g0Rng>;

#endif // RNG_BASE

} // namespace brio
