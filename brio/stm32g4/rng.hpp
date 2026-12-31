/*
 * rng.hpp (stm32g4)
 *
 * The STM32G4's true random number generator (RM0440 ch. 26). The block is
 * version 1 of ST's design, in its later form, and its driver is
 * brio/st/rng_v1.hpp: read its opening comment for the smallest use and every
 * rule of calling. This file states what the STM32G4 decides around the block
 * and gives the driver the name a program uses, Rng.
 *
 * The family's facts (docs/stm32g4/rng.md):
 *
 *  - Every part has one generator, on AHB2, with a vector of its own.
 *  - The RNG clock is the 48 MHz domain it shares with the USB, and init()
 *    puts the HSI48 there and starts it (RCC_CCIPR.CLK48SEL, 7.4.26): the
 *    PLL's Q output is off under this family's clock. The HSI48 does not move
 *    with the core's rate, so a DynamicClock is served as a static one.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/rng_v1.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"

namespace brio {

/// The clock monitor's divisor on this family (26.3.6).
inline constexpr uint32_t rng_clock_divisor = 32;

/// Whether the RNG clock clears the monitor's bar.
constexpr bool rng_clock_ratio_ok(uint32_t rng_clk_hz, uint32_t hclk_hz) {
    return rng_clock_ratio_ok(rng_clk_hz, hclk_hz, rng_clock_divisor);
}

/// The STM32G4's generator (RngV1Chip).
struct Stm32g4Rng : Stm32g4Chip {
    [[gnu::always_inline]] static RngV1Regs::Block<Word>& regs() { return block_at<RngV1Regs::Block<Word>>(RNG_BASE); }

    static constexpr bool conditions = true;
    static constexpr Irq line = RNG_IRQn;

    /// RCC_AHB2ENR.RNGEN and RCC_AHB2RSTR.RNGRST (7.4.15, 7.4.9).
    static void bus_clock(bool on) { Rcc::ahb2_clock(RCC_AHB2ENR_RNGEN, on); }
    static bool bus_clock() { return Rcc::ahb2_clock(RCC_AHB2ENR_RNGEN); }
    static void reset() { Rcc::ahb2_reset(RCC_AHB2RSTR_RNGRST); }

    /// The HSI48 on, awaited and selected. The program's clock is read at
    /// compile time only, every rate of a DynamicClock's pack
    /// (clock_every_rate); the HSI48 does not move with it.
    template <typename Clock>
    static bool start_clock() {
        static_assert(clock_every_rate<Clock>([]<typename R>() { return rng_clock_ratio_ok(hsi48_hz, R::hz); }),
                      "brio Rng: the HSI48 must run above HCLK / 32 for the clock monitor (RM0440 26.3.6)");
        Rcc::hsi48_enable(true);
        if (!Rcc::hsi48_wait_ready()) {
            return false;
        }
        Rcc::kernel_clock(RCC_CCIPR_CLK48SEL_Pos, 0);
        return true;
    }
};

static_assert(RngV1Chip<Stm32g4Rng>);

using Rng = RngV1<Stm32g4Rng>;

} // namespace brio
