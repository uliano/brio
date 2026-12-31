/*
 * rng_statistics.hpp
 *
 * The four statistical tests of FIPS PUB 140-2 section 4.9.1 over 20000 bits,
 * for the suites of ST's random number generators
 * (test/st/rng_v1_suite.hpp, test/st/rng_v3_suite.hpp). A smoke and not a
 * proof: it says that the words are not stuck, not biased and not a pattern.
 * The bounds are the standard's own; a true source fails each of the tests
 * about once in ten thousand runs.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <span>

namespace brio {

struct RngStatistics {
    static constexpr size_t words = 625;   // 20000 bits

    uint32_t ones = 0;
    int32_t poker = 0;       ///< 5000 times the standard's X
    uint32_t longest = 0;    ///< the longest run of one value
    bool runs = true;        ///< every count of runs inside its interval

    constexpr bool monobit_ok() const { return ones > 9'725u && ones < 10'275u; }
    constexpr bool poker_ok() const { return poker > 10'800 && poker < 230'850; }   // 2.16 < X < 46.17
    constexpr bool long_run_ok() const { return longest < 26u; }

    explicit RngStatistics(std::span<const uint32_t, words> from) {
        std::array<uint32_t, 16> nibble{};
        std::array<std::array<uint32_t, 7>, 2> count{};
        uint32_t run = 0;
        uint32_t last = 2;
        const auto close = [&] {
            if (last < 2u) {
                ++count[last][run < 6u ? run : 6u];
                longest = run > longest ? run : longest;
            }
        };
        for (const uint32_t w : from) {
            for (uint8_t k = 0; k < 32u; k += 4u) {
                ++nibble[(w >> k) & 0xFu];
            }
            for (uint8_t b = 32; b-- != 0u;) {
                const uint32_t bit = (w >> b) & 1u;
                ones += bit;
                if (bit == last) {
                    ++run;
                    continue;
                }
                close();
                last = bit;
                run = 1;
            }
        }
        close();
        uint32_t squares = 0;   // at most 5000^2
        for (const uint32_t n : nibble) {
            squares += n * n;
        }
        poker = static_cast<int32_t>(static_cast<int64_t>(squares) * 16 - 25'000'000);   // X = 16/5000 sum - 5000
        constexpr std::array<uint32_t, 7> least{0, 2315, 1114, 527, 240, 103, 103};
        constexpr std::array<uint32_t, 7> most{0, 2685, 1386, 723, 384, 209, 209};
        for (const auto& value : count) {
            for (uint8_t length = 1; length <= 6u; ++length) {
                runs = runs && value[length] >= least[length] && value[length] <= most[length];
            }
        }
    }
};

} // namespace brio
