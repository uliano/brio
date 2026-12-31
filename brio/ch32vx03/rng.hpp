/*
 * rng.hpp (ch32vx03)
 *
 * The random number generator of the CH32V303RC and the CH32V303VC
 * (CH32FV2x_V3xRM ch. 29). The block is version 1 of ST's design, in its
 * older form, and its driver is brio/st/rng_v1.hpp: read its opening comment
 * for the smallest use and every rule of calling. This file states what the
 * family decides around the block and gives the driver the name a program
 * uses:
 *
 *   Rng     the generator, on the two parts that carry one
 *
 * THE WORDS ARE NOT TO BE TAKEN AS RANDOM BITS. Measured on the
 * CH32V303VCT6 (docs/ch32vx03/rng.md has the numbers): they come from a small
 * set, some two hundred and twenty distinct in 256 read ten milliseconds
 * apart, and fail a chi-square and FIPS PUB 140-2's poker and runs tests at
 * every rate and pace tried, with both monitors silent. The driver does not
 * condition them: a program that needs randomness decides how many words make
 * one it can use.
 *
 * The family's facts, measured on the same part:
 *
 *  - The CH32V303RC and VC alone carry a generator (the CH32V303 data sheet's
 *    table 2-1-1; the CH32V203's table 2-1 has no such row). Elsewhere naming
 *    Rng is a compile error that says so.
 *  - SYSCLK runs it, and no rate is refused. Chapter 29 names a dedicated
 *    PLL48CLK; the class's clock tree (figure 3-3) draws SYSCLK to the
 *    generator, and the time from one word to the next is the same number of
 *    core cycles at 144, 96 and 48 MHz and on the bare HSI, whatever USBPRE
 *    divides by. So init(clock) accepts every clock, a dynamic one too.
 *  - It has no reset line: bits [11:0] of RCC_AHBRSTR are reserved (3.4.11).
 *    RNGEN cleared freezes the block, and the word standing then can still be
 *    read after the next enable.
 *  - The first word after an enable that follows a disable is 0x00000000, some
 *    sixty core cycles after it. A restart that threw away that word alone
 *    handed a zero out once in some thirteen thousand, so two are thrown away.
 *  - DRDY rises again over an unchanged word, up to one read in seven at
 *    DRDY's own pace: read()'s `repeated` is an ordinary answer here.
 */

#pragma once

#include <stdint.h>

#include <type_traits>

#include "ch32vx03/chip.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/device.hpp"
#include "st/rng_v1.hpp"
#include "util/register.hpp"

namespace brio {

/// The CH32V303RC's and VC's generator (RngV1Chip).
struct Ch32vx03Rng : Ch32vx03Chip {
    [[gnu::always_inline]] static RngV1Regs::Block<Word>& regs() { return block_at<RngV1Regs::Block<Word>>(rng_base); }

    /// 29.2: a seed shifted into a linear feedback register, and no
    /// conditioning stage behind it.
    static constexpr bool conditions = false;
    /// The block's own vector, rng_handler.
    static constexpr Irq line = Irq::rng;

    /// The zero after an enable, and the word that follows it (the file
    /// header).
    static constexpr uint8_t first_words = 2;

    /// FIPS PUB 140-2's poker test gave 100 to 117 against its bound of 46.17,
    /// and the runs lay outside their intervals (CH32V303VCT6, the file
    /// header). Chapter 29 promises no statistics.
    static constexpr bool random_words = false;

    /// RCC_HBPCENR.RNGEN, bit 9, clear at reset (3.4.6).
    static void bus_clock(bool on) {
        if (on) {
            Rcc::enable(Bus::hb, rcc_hb_rng);
        } else {
            Rcc::disable(Bus::hb, rcc_hb_rng);
        }
    }
    static bool bus_clock() { return Rcc::enabled(Bus::hb, rcc_hb_rng); }

    /// SYSCLK is the generator's clock: always running, at any rate.
    template <typename Clock>
    static bool start_clock() {
        return true;
    }
};

static_assert(RngV1Chip<Ch32vx03Rng>);

namespace detail {
/// What Rng names on a part without a generator: a type whose every use is
/// the error below, where the header alone is none.
template <uint8_t n>
struct RngAbsent {
    static_assert(n == 0u,
                  "brio Rng: this part has no random number generator - the CH32V303 "
                  "datasheet's table 2-1-1 gives one to the CH32V303RC and VC alone, and the "
                  "CH32V203 series has none (device::has_rng, parts/<part>.hpp)");
};
} // namespace detail

using Rng = std::conditional_t<device::has_rng, RngV1<Ch32vx03Rng>, detail::RngAbsent<1>>;

} // namespace brio
