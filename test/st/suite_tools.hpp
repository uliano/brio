/*
 * suite_tools.hpp
 *
 * What every version's suite (test/st/<version>_suite.hpp) needs from its
 * desk in the same way: a line of explanation on the console, waits counted
 * by the desk's own counter, and test data in which every bit tells. A suite
 * takes it as a private base:
 *
 *     template <typename Desk>
 *     class CrcV3Suite : SuiteTools<Desk> {
 *         using Tools = SuiteTools<Desk>;
 *         using Tools::say, Tools::wait, Tools::settle;
 *
 * It asks four things of the desk: `Clock` with its `hz`, `cycles()`, a
 * counter at that rate which interrupts masked for long do not stop,
 * `idle()`, one turn of a wait with no register in it, and `Console`, where
 * print() goes. Everything here is called from a letter, in the main context.
 */

#pragma once

#include <stdint.h>

#include "util/print.hpp"

namespace brio {

template <typename Desk>
struct SuiteTools {
    /// A line under the verdicts, for a figure or a reason: it judges nothing.
    template <typename... A>
    static void say(const A&... args) {
        print(typename Desk::Console{}, "    ", args..., crlf);
    }

    static constexpr uint32_t us(uint32_t n) { return n * (Desk::Clock::hz / 1'000'000UL); }

    /// Wait for `cond`, at most `cycles` of the desk's counter: whether it came.
    /// The condition is asked once more after the time has gone, so a handler
    /// that held this loop past its end cannot make a false answer.
    template <typename Cond>
    static bool wait(Cond cond, uint32_t cycles) {
        const uint32_t t0 = Desk::cycles();
        while (!cond()) {
            if (Desk::cycles() - t0 > cycles) {
                return cond();
            }
            Desk::idle();
        }
        return true;
    }
    static void pause(uint32_t cycles) {
        (void)wait([] { return false; }, cycles);
    }

    /// The time a pull takes to move a wire, and more than any flag needs to
    /// reach the interrupt controller: 55 kOhm at most against some 40 pF is
    /// 2.2 us, and this is nine of them.
    static void settle() { pause(us(20)); }

    /// Word `i` of a fixed sequence: from one to the next about half of the
    /// bits move, so a word lost, repeated or shifted reads wrong.
    static constexpr uint32_t word(uint32_t i) {
        uint32_t x = (i + 1u) * 0x9E37'79B9UL;
        x ^= x >> 15;
        x *= 0x85EB'CA6BUL;
        x ^= x >> 13;
        return x;
    }
};

} // namespace brio
