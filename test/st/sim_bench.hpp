/*
 * sim_bench.hpp
 *
 * The bench a version's suite talks to on a PC: the verdicts' verbs of
 * TestBench (brio/util/testbench.hpp) and nothing of its console, its menu
 * or its record across a reset, which a PC has no use for. A suite of
 * test/st/ is a template over its bench, so its letters run here and on a
 * board as they are written.
 *
 *     static inline brio::SimBench bench;
 *     ...
 *     Suite::letters();                              // the suite registers what it has
 *     for (const auto& l : bench.letters()) {
 *         const brio::SimScore s = bench.run(l);     // one letter, on a machine just reset
 *         CHECK_MESSAGE(s.fail == 0, s.text);        // the text a board's console would show
 *     }
 *
 * What a letter prints goes to SimConsole, a sink of util/print.hpp that
 * keeps the text.
 */

#pragma once

#include <stdint.h>

#include <string>
#include <utility>
#include <vector>

#include "util/print.hpp"

namespace brio {

struct SimConsole {
    static inline std::string text{};
    static bool write_byte(uint8_t b) {
        text += static_cast<char>(b);
        return true;
    }
};

struct SimLetter {
    char key;
    const char* title;
    void (*fn)();
};

/// What a letter gave, and what it printed.
struct SimScore {
    unsigned pass = 0;
    unsigned fail = 0;
    unsigned skipped = 0;
    std::string text{};
};

class SimBench {
public:
    bool letter(char key, const char* title, void (*fn)(), bool = true) {
        letters_.push_back({key, title, fn});
        return true;
    }
    const std::vector<SimLetter>& letters() const { return letters_; }

    SimScore run(const SimLetter& l) {
        score_ = {};
        SimConsole::text.clear();
        l.fn();
        score_.text = std::exchange(SimConsole::text, {});
        return score_;
    }

    // ---- the verbs of a letter ------------------------------------------------------

    void verdict(const char* name, bool ok) { verdict(name, "", ok); }
    void verdict(const char* name, const char* suffix, bool ok) {
        count(ok);
        print(SimConsole{}, ok ? "  PASS  " : "  FAIL  ", name, suffix, crlf);
    }
    template <typename V, typename L, typename U>
    bool within(const char* name, V value, L lo, U hi, const char* unit = "") {
        const bool ok = !std::cmp_less(value, lo) && !std::cmp_greater(value, hi);
        count(ok);
        print(SimConsole{}, ok ? "  PASS  " : "  FAIL  ", name, " = ", value, " ", unit, ", bound [", lo, ", ", hi, "]",
              crlf);
        return ok;
    }
    template <typename V, typename L>
    bool at_least(const char* name, V value, L lo, const char* unit = "") {
        const bool ok = std::cmp_greater_equal(value, lo);
        count(ok);
        print(SimConsole{}, ok ? "  PASS  " : "  FAIL  ", name, " = ", value, " ", unit, ", bound >= ", lo, crlf);
        return ok;
    }
    template <typename V, typename U>
    bool at_most(const char* name, V value, U hi, const char* unit = "") {
        const bool ok = std::cmp_less_equal(value, hi);
        count(ok);
        print(SimConsole{}, ok ? "  PASS  " : "  FAIL  ", name, " = ", value, " ", unit, ", bound <= ", hi, crlf);
        return ok;
    }
    template <typename V, typename E>
    bool equals(const char* name, V value, E expected, const char* unit = "") {
        const bool ok = std::cmp_equal(value, expected);
        count(ok);
        print(SimConsole{}, ok ? "  PASS  " : "  FAIL  ", name, " = ", value, " ", unit, ", bound == ", expected, crlf);
        return ok;
    }
    void skip(const char* reason) {
        ++score_.skipped;
        print(SimConsole{}, "  SKIP  ", reason, crlf);
    }
    void skip_rest(const char* reason) { skip(reason); }

private:
    void count(bool ok) { ++(ok ? score_.pass : score_.fail); }

    std::vector<SimLetter> letters_{};
    SimScore score_{};
};

} // namespace brio
