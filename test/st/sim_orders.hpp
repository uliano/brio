/*
 * sim_orders.hpp
 *
 * The letters of a suite one after another on a model that is powered on once,
 * as a person at a board's console types them: all of them twice, all of them
 * twice backwards, and every ordered pair. What a letter leaves behind (a
 * pending interrupt, a gate, a mode) must not fail the next one.
 *
 *     CHECK(letter_orders(Desk::bench, [] { SimRng::power({.access = 8}); }) == "");
 *
 * `power` puts the machine at time zero, handlers included. The answer is
 * empty, or what the first letter that failed in each order printed, and the
 * rules it broke. A third argument names the keys to leave out, letters that
 * reset the board and so have no place in a row.
 */

#pragma once

#include <stddef.h>

#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "sim_bench.hpp"

namespace brio {

template <typename Power>
std::string letter_orders(SimBench& bench, Power power, const std::string& without = "") {
    std::vector<SimLetter> letters = bench.letters();
    std::erase_if(letters, [&without](const SimLetter& l) { return without.find(l.key) != std::string::npos; });
    std::vector<std::vector<SimLetter>> orders(2);
    for (size_t twice = 0; twice < 2u; ++twice) {
        orders[0].insert(orders[0].end(), letters.begin(), letters.end());
        orders[1].insert(orders[1].end(), letters.rbegin(), letters.rend());
    }
    for (const SimLetter& first : letters) {
        for (const SimLetter& second : letters) {
            orders.push_back({first, second});
        }
    }
    std::string wrong;
    for (const auto& order : orders) {
        power();
        (void)SimBus::take_breaches();
        std::string typed;
        for (const SimLetter& l : order) {
            typed += l.key;
            const SimScore s = bench.run(l);
            const auto broken = SimBus::take_breaches();
            if (s.fail != 0u || !broken.empty()) {
                wrong += "after " + typed + ":\n" + s.text;
                for (const std::string& b : broken) {
                    wrong += "  breach: " + b + "\n";
                }
                break;
            }
        }
    }
    return wrong;
}

} // namespace brio
