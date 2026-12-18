// rate_bounds.hpp - the bounds a measured rate is judged by on the WeAct
// STM32G474 board, shared by every suite that counts a rate against the
// board's LSE crystal (test_stm32g4_platform's letter f, test_stm32g4_clock's
// letters a and c): one derivation, written once.
//
// THE COUNT: stm32g4/clock.hpp's LseRuler over 8192 LSE periods, 250 ms by
// the crystal - 42.5 million cycles at 170 MHz, inside the 32-bit sum the
// ruler keeps; the rate is cycles x 32768 / 8192.
//
// THE BOUNDS, in parts per million, of each kind of root against the LSE,
// derived for the bench's conditions: the die and the crystals between 15
// and 35 degrees C, VDD 3.3 V from the board's regulator. The measured
// ratio's error is the root's error less the LSE's.
//  - THE LSE (NDK NX3215SA, the schematic's part, no variant suffix; NDK's
//    catalog page 2003D_NX3215SA_e): +-20 ppm at 25 +- 3 degrees, a
//    turnover at 25 +- 5 degrees and at most -0.04 ppm per degree squared,
//    so from 15 to 35 degrees at most -0.04 x (35 - 20)^2 = -9 ppm more;
//    the load the board gives it (C3 = C4 = 12 pF: 6 pF in series, plus the
//    pads' and traces' stray capacitance, not on the schematic) against the
//    variant's CL (6, 9 or 12.5 pF) pulls it by an amount the catalog does
//    not let us compute (no motional capacitance).
//  - THE HSE (the schematic's XTAL3225, 8 MHz, +-10 ppm, CL 10 pF, on C5 =
//    C6 = 10 pF): 10 ppm at 25 degrees.
//  - THE THREE UNKNOWNS, each ASSUMED, each with what would close it:
//     - lse_pull_ppm, 12: the LSE's pulling by its load. Closed by NDK's
//       full data sheet for the variant fitted (its CL and C1, which give
//       the pulling from the load), or by the LSE measured on its own -
//       out on LSCO (RM0440 7.2.15) against a disciplined counter or the
//       bench's reference peer.
//     - hse_pull_ppm, 6: the HSE's pulling, its 5 pF in series plus the
//       stray against CL 10 pF - closer to its CL than the LSE's, so half.
//       Closed by the HSE's maker and part (the schematic names a package,
//       not a part) or by the HSE on MCO against the same reference.
//     - hse_temp_ppm, 3: the HSE's stability from 15 to 35 degrees, which
//       the schematic does not give. Closed by the part's temperature
//       curve.
//    Both pullings push the reading FAST where the load exceeds the LSE's
//    CL (a 6 pF variant: the LSE slow) and falls short of the HSE's (the
//    HSE fast); a reading fast by more than the two tolerances' 30 ppm
//    would point at them. The three cannot be told apart by this count
//    alone, which compares two crystals: it takes a third reference.
//    The LSE: -20 - 9 - 12 = -41 ppm .. +20 + 12 = +32 ppm; the HSE:
//    10 + 6 + 3 = 19 ppm.
//  - THE COUNT's two ends: each a hardware capture whose input
//    resynchronisation is worth one timer clock, two counts against the 2
//    million of the slowest rate measured (8 MHz over 250 ms): 1 ppm.
//    So a crystal root reads within 19 + 41 + 1 = 61 ppm (the lower side,
//    19 + 32 + 1 = 52, is inside it): 61, of which 12 + 6 + 3 = 21 are the
//    three assumed unknowns.
//  - THE HSI16: DS12288 table 43 guarantees 15.88..16.08 MHz at 3.0 V and
//    30 degrees (-0.75 % .. +0.5 %); its drift over 1.62..3.6 V is -0.1 % ..
//    +0.05 %; figure 23's characterised envelope widens from 30 degrees to
//    15 degrees (the bench's coolest) by 0.045 MHz below (-0.28 %) and
//    0.034 MHz above (+0.21 %). So -0.75 - 0.1 - 0.28 = -1.13 % and +0.5 +
//    0.05 + 0.21 = +0.76 %, and the LSE's -50 .. +41 ppm moves the reading
//    the other way: -11300 - 32 = -11332 ppm .. +7600 + 41 = +7641 ppm. A
//    PLL ratio off by one step of N (at least 1 / 127 = 0.79 %, 7874 ppm) is
//    outside it above; the trim's coarse step (4 %) either way.
//
// A bench header, not a driver's: it names this board's parts.

#pragma once

#include <stdint.h>

namespace rate_bounds {

/// The count, in LSE periods: 250 ms.
inline constexpr uint32_t lse_periods = 8192u;
/// The three assumed unknowns (above): the LSE's pulling, the HSE's, the
/// HSE's stability over the bench's temperatures.
inline constexpr uint32_t lse_pull_ppm = 12u;
inline constexpr uint32_t hse_pull_ppm = 6u;
inline constexpr uint32_t hse_temp_ppm = 3u;
/// A crystal root, either side: the HSE's tolerance and unknowns, the
/// LSE's tolerance, turnover and pulling, the count's two ends.
inline constexpr uint32_t crystal_ppm = (10u + hse_pull_ppm + hse_temp_ppm) + (20u + 9u + lse_pull_ppm) + 1u;
static_assert(crystal_ppm == 61u, "the figure written above");
/// The HSI16, below and above.
inline constexpr uint32_t hsi_below_ppm = 11'332u;
inline constexpr uint32_t hsi_above_ppm = 7'641u;

/// A measured rate against the rate asked: whether it is above, and by how
/// many parts per million.
struct Offset {
    bool fast;
    uint32_t ppm;
};
constexpr Offset offset(uint32_t got, uint32_t want) {
    const bool fast = got >= want;
    const uint32_t err = fast ? got - want : want - got;
    return {fast, static_cast<uint32_t>(static_cast<uint64_t>(err) * 1'000'000u / want)};
}

/// Whether a measured rate is inside its root's bounds: the crystal's
/// either side, or the HSI16's two.
constexpr bool inside(const Offset& o, bool from_crystal) {
    if (from_crystal) {
        return o.ppm <= crystal_ppm;
    }
    return o.ppm <= (o.fast ? hsi_above_ppm : hsi_below_ppm);
}

}  // namespace rate_bounds
