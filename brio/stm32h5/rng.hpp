/*
 * rng.hpp (stm32h5)
 *
 * The STM32H5's true random number generator (RM0481 ch. 36). The block is
 * version 3 of ST's design, and its driver is brio/st/rng_v3.hpp: read its
 * opening comment for the smallest use and every rule of calling. This file
 * states what the STM32H5 decides around the block and gives the driver the
 * name a program uses:
 *
 *   Rng                       the generator, on the parts whose generator this is
 *   RngClock                  the clocks its noise can be sampled on
 *   rng_registers(c)          a configuration's register images on this part
 *
 * The family's facts (docs/stm32h5/rng.md):
 *
 *  - Chapter 36 is the generator of the H523/533, H562/563 and H573 (its
 *    first line says so). The H543/553 carry chapter 37's, another register
 *    description (health-test status registers, a noise-source mask, four
 *    health-test words, a BUSY flag), and the H503's and the H5Ex/H5Fx's
 *    manuals were not read: on those parts a use of `Rng` refuses to
 *    compile, by name (the reserve's rng_chapter, stm32h5/device_tables.hpp).
 *  - The sampling clock is RCC_CCIPR5.RNGSEL's choice (11.8.44): the HSI48
 *    (the reset value), PLL1's Q output, the LSE or the LSI. init() starts
 *    and selects the HSI48 by default; init<RngClock::pll1_q>() selects
 *    PLL1's Q output instead, which the program's Clock type must run
 *    (PllOutputs, stm32h5/clock.hpp) at 48 MHz or less and above HCLK / 32,
 *    both checked at compile time. 48 MHz is the one rate ST validated the
 *    generator at: a Q output below it passes the checks and leaves that
 *    validation; a faster one needs a sampling divider (CLKDIV) that init()
 *    does not compute, and is refused. The LSE and the LSI trip the clock
 *    check at any HCLK above 1 MHz: kernel_clock() writes them, for the
 *    error path.
 *  - A Stop turns the HSI48 off and nothing puts it back (11.4.9): after one,
 *    init() is called again.
 *  - Configuration A's values are the device header's, RNG_CR_NIST_VALUE and
 *    its two companions; on the H523/533 they equal configuration C.
 *
 * Errata: ES0565 Rev 9 has no item that touches the RNG.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/rng_v3.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"

namespace brio {

/// RCC_CCIPR5.RNGSEL (11.8.44): the noise source's sampling clock.
enum class RngClock : uint8_t {
    hsi48 = 0,
    pll1_q = 1,
    lse = 2,
    lsi = 3,
};

/// The register images of a configuration on this part.
constexpr RngRegisters rng_registers(RngConfig c) {
    return rng_registers(c, RngRegisters{rng_nist_cr, rng_nist_nscr, rng_nist_htcr});
}

inline constexpr uint32_t rng_hsi48_hz = 48'000'000u;
/// Table 360 note 3: the noise source's sampling at 48 MHz or less after
/// CLKDIV; the vendor's configurations are loaded with CLKDIV 0, so here the
/// kernel clock itself (DS14258 table 21's frng_clk ceiling, 50 MHz, is the
/// looser of the two).
inline constexpr uint32_t rng_clock_max_hz = 48'000'000u;

/// The STM32H5's generator (RngV3Chip).
struct Stm32h5Rng : Stm32h5Chip {
    [[gnu::always_inline]] static RngV3Regs::Block<Word>& regs() { return block_at<RngV3Regs::Block<Word>>(RNG_BASE); }

    static constexpr Irq line = RNG_IRQn;

    /// RCC_AHB2ENR.RNGEN and RCC_AHB2RSTR.RNGRST (11.8.27, 11.8.20).
    static void bus_clock(bool on) { Rcc::ahb2_clock(RCC_AHB2ENR_RNGEN, on); }
    static bool bus_clock() { return Rcc::ahb2_clock(RCC_AHB2ENR_RNGEN); }
    static void reset() { Rcc::ahb2_reset(RCC_AHB2RSTR_RNGRST); }

    using Source = RngClock;
    static constexpr RngClock default_source = RngClock::hsi48;
    static bool kernel_clock(RngClock c) {
        return Rcc::kernel_clock(5, RCC_CCIPR5_RNGSEL_Pos, 2, static_cast<uint32_t>(c));
    }
    static RngClock kernel_clock() {
        return static_cast<RngClock>(Rcc::kernel_clock(5, RCC_CCIPR5_RNGSEL_Pos, 2));
    }

    static constexpr RngRegisters nist() { return rng_registers(RngConfig::nist); }

    /// The HSI48 started, awaited and selected, or PLL1's Q output, which the
    /// clock task already runs, selected. Every rate the clock runs at - a
    /// static Clock's, each of a DynamicClock's pack - is checked against the
    /// ratio; PLL1's Q output never serves under a DynamicClock, whose switch
    /// stops PLL1. The rates are read at compile time only (clock_every_rate).
    template <RngClock source, typename Clock>
    static bool start_source() {
        static_assert(source == RngClock::hsi48 || source == RngClock::pll1_q,
                      "brio Rng: init() runs the generator on the HSI48 or on PLL1's Q output; the LSE and the "
                      "LSI trip the clock check at any HCLK above 1 MHz - select them with kernel_clock()");
        if constexpr (source == RngClock::pll1_q) {
            static_assert(Clock::pll1_q_hz != 0u,
                          "brio Rng: the Clock type does not run PLL1's Q output - name its rate in the Clock's "
                          "PllOutputs (stm32h5/clock.hpp)");
            static_assert(Clock::pll1_q_hz == 0u || Clock::pll1_q_hz <= rng_clock_max_hz,
                          "brio Rng: PLL1's Q output is above 48 MHz, and the noise source is sampled at 48 MHz or "
                          "less (RM0481 table 360 note 3): init() loads the vendor's configurations with CLKDIV 0 "
                          "and computes no divider - ask 48 MHz of PLL1's Q, the rate 36.6.2 validates");
            static_assert(clock_every_rate<Clock>([]<typename R>() {
                              return R::pll1_q_hz == 0u || rng_clock_ratio_ok(R::pll1_q_hz, R::hz);
                          }),
                          "brio Rng: PLL1's Q output must run above HCLK / 32 for the clock check (RM0481 36.3.6)");
            return kernel_clock(RngClock::pll1_q);
        } else {
            static_assert(clock_every_rate<Clock>([]<typename R>() { return rng_clock_ratio_ok(rng_hsi48_hz, R::hz); }),
                          "brio Rng: the HSI48 must run above HCLK / 32 for the clock check "
                          "(RM0481 36.3.6) - true at every rate this family reaches");
            Rcc::hsi48_enable(true);
            if (!Rcc::hsi48_wait_ready()) {
                return false;
            }
            return kernel_clock(RngClock::hsi48);
        }
    }
};

static_assert(RngV3Chip<Stm32h5Rng>);

/**
 * The generator. A class template over the reserve's chapter number so
 * that the refusal fires where `Rng` is USED on a part whose generator is
 * not chapter 36's, not where this header is merely included; `Rng` below
 * is the name programs write.
 */
template <uint8_t chapter = rng_chapter>
struct RngOn : RngV3<Stm32h5Rng> {
    RngOn() = delete;

    static_assert(chapter == 36u,
                  "brio Rng: the STM32H5 RNG of RM0481 chapter 36 is written (the H523/533, "
                  "H562/563 and H573); the H543/553 carry chapter 37's register description, "
                  "and the H503's and the H5Ex/H5Fx's manuals were not read "
                  "(stm32h5/device_tables.hpp, rng_chapter)");
};

/// The generator of this part.
using Rng = RngOn<>;

} // namespace brio
