/*
 * rng.hpp (stm32f4)
 *
 * The STM32F4's true random number generator (RM0090 ch. 24, which "applies
 * to the whole STM32F4xx family"). The block is version 1 of ST's design, in
 * its older form, and its driver is brio/st/rng_v1.hpp: read its opening
 * comment for the smallest use and every rule of calling. This file states
 * what the STM32F4 decides around the block and gives the driver the name a
 * program uses:
 *
 *   Rng                       the generator, on the parts that carry one
 *   rng_clock_ratio_ok(r, h)  the clock monitor's rule, f(RNG) >= f(HCLK)/16
 *
 * The family's facts (docs/stm32f4/rng.md):
 *
 *  - The F401, the F411 and the F446 carry no generator, and their device
 *    header says so by declaring no RNG_BASE; there the name Rng is not
 *    declared, so a program that uses it does not compile.
 *  - The RNG clock is the main PLL's Q output, the 48 MHz domain the USB OTG
 *    FS and the SDIO share (`Clock::usb_hz`). init() refuses at compile time a
 *    rate without the PLL, one under the monitor's bar, and a DynamicClock,
 *    whose every switch stops the main PLL.
 *  - The clock gate is bit 6 of RCC_AHB2ENR everywhere but on the F410, which
 *    has no AHB2 and puts it in RCC_AHB1ENR, at bit 31.
 *  - The vector has two names, HASH_RNG_IRQn on the large parts, whose line is
 *    shared with the hash processor, and RNG_IRQn on the small ones.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/rng_v1.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"

namespace brio {

/// The clock monitor's divisor on this family (24.4.2).
inline constexpr uint32_t rng_clock_divisor = 16;

/// Whether the RNG clock clears the monitor's bar.
constexpr bool rng_clock_ratio_ok(uint32_t rng_clk_hz, uint32_t hclk_hz) {
    return rng_clock_ratio_ok(rng_clk_hz, hclk_hz, rng_clock_divisor);
}

/// What the clock tree is built to put on the domain (RM0090 6.2.5's "48 MHz
/// clock"). Stated because it is the design point, not enforced: the chapter's
/// constraint is the ratio above.
inline constexpr uint32_t rng_nominal_clock_hz = 48'000'000;

/// The most a word takes (24.2, 24.4.3): forty RNG clock periods, 833 ns at
/// 48 MHz.
inline constexpr uint32_t rng_clocks_per_word = 40;

#if defined(RNG_BASE)

/// The STM32F4's generator (RngV1Chip).
struct Stm32f4Rng : Stm32f4Chip {
    [[gnu::always_inline]] static RngV1Regs::Block<Word>& regs() { return block_at<RngV1Regs::Block<Word>>(RNG_BASE); }

    static constexpr bool conditions = false;
    static constexpr Irq line = rng_irq();

    /// RNGEN and RNGRST, on AHB1 (the F410, whose header has no AHB2
    /// register to name) or AHB2.
    static void bus_clock(bool on) {
#if defined(RCC_AHB1ENR_RNGEN)
        Rcc::ahb1_clock(rng_clock_mask(), on);
#else
        Rcc::ahb2_clock(rng_clock_mask(), on);
#endif
    }
    static bool bus_clock() {
#if defined(RCC_AHB1ENR_RNGEN)
        return Rcc::ahb1_clock(rng_clock_mask());
#else
        return Rcc::ahb2_clock(rng_clock_mask());
#endif
    }
    static void reset() {
#if defined(RCC_AHB1ENR_RNGEN)
        Rcc::ahb1_reset(rng_reset_mask());
#else
        Rcc::ahb2_reset(rng_reset_mask());
#endif
    }

    /// The PLL's Q output runs since the clock task's init(): nothing to
    /// start, everything to check.
    template <typename Clock>
    static bool start_clock() {
        static_assert(Clock::is_static,
                      "brio Rng: a DynamicClock is refused - the generator runs on the main PLL's "
                      "Q output, which every clock round stops (the switch parks SYSCLK on the HSI "
                      "with the PLL off) and a rate without the PLL does not restart; run the "
                      "generator under a static Clock");
        if constexpr (Clock::is_static) {   // one message for a dynamic clock, the one above
            static_assert(Clock::usb_hz != 0u,
                          "brio Rng: this rate gives the 48 MHz domain no clock at all (there is "
                          "no PLL in it), and the generator has nothing to run on");
            static_assert(rng_clock_ratio_ok(Clock::usb_hz, Clock::hz),
                          "brio Rng: RM0090 24.4.2 - the clock monitor raises CECS below "
                          "f(HCLK)/16, and this rate's PLL Q output is under that bar");
        }
        return true;
    }
};

static_assert(RngV1Chip<Stm32f4Rng>);

using Rng = RngV1<Stm32f4Rng>;

#endif // RNG_BASE

} // namespace brio
