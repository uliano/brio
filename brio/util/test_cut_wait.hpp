/*
 * test_cut_wait.hpp
 *
 * A busy-wait cut by a move of the core's rate, as a suite's letter stages
 * it and judges it, written once for the families whose delay_us() starts
 * again under such a move: the span read on a timer the core's own clock
 * feeds, in two pieces, each at the rate the core ran it at, and the
 * verdicts with the arithmetic of their bounds.
 *
 * THE RULER. A timer clocked by the core's rate over a fixed prescaler
 * changes pace with the move, so it cannot time the wait in one reading;
 * read at the mover's entry and at its end, it gives two spans whose rates
 * are known: `before`, from the wait's call to the mover's first statement,
 * at the rate left, and `after`, from the mover's last statement to the
 * wait's return, at the rate reached. What the mover itself spent is in
 * neither. A mover is a handler that stages a crystal's fall, or a clock
 * round of a higher-priority dispatch; the letter owns both.
 *
 * Who calls what: a letter, in main context or in the dispatch that runs
 * it, once the wait it staged has returned; nothing here waits, masks or
 * touches a register.
 */

#pragma once

#include <stdint.h>

#include "util/print.hpp"

namespace brio {

/// One wait and the move that cut it, in counts of the letter's timer.
struct CutWait {
    bool staged = false;    ///< the rate left reached, the wait phased, the move made and followed
    bool inside = false;    ///< the mover found the wait in progress
    bool served = false;    ///< the wait's answer (or its driver's)
    uint16_t before = 0;    ///< the call to the mover's entry
    uint16_t after = 0;     ///< the mover's end to the return
};

/// What the two spans are judged with.
struct CutWaitBounds {
    uint32_t asked_us;       ///< the request
    uint32_t from_hz;        ///< HCLK as the wait began
    uint32_t to_hz;          ///< HCLK the move left, its nominal figure
    uint32_t factor;         ///< the cycles a microsecond the wait counts after the move
    uint32_t divider;        ///< HCLK cycles to a count of the timer
    uint32_t extra_cycles;   ///< what runs between `after`'s two readings besides the counted wait
    uint32_t fast_permille;  ///< the rate reached over its nominal figure, at its fastest, in thousandths
};

/// The wait after the move alone, in counts, at the least and at the most.
///
/// AT LEAST: the mover's end is read before the wait polls again, and the
/// wait that starts again counts asked_us x factor cycles whole, so
/// `after` spans T >= asked_us x factor cycles; two readings T cycles apart
/// differ by at least floor(T / divider) counts.
///
/// AT MOST: the same cycles plus extra_cycles - the mover's way out, the
/// interrupted turn, the restart, the last turn and the return, and the
/// handlers of one tick a millisecond of it - and one count for the two
/// readings' quantization.
constexpr uint32_t cut_after_min(const CutWaitBounds& b) { return (b.asked_us * b.factor) / b.divider; }
constexpr uint32_t cut_after_max(const CutWaitBounds& b) {
    return (b.asked_us * b.factor + b.extra_cycles) / b.divider + 1u;
}

/// The whole wait's floor in microseconds of real time: each span less one
/// count (two readings n counts apart are more than n - 1 counts apart),
/// `before` at the rate left, `after` at the rate reached taken at its
/// fastest, each division rounded down; the mover's own time left out, so
/// the true wait is longer still.
constexpr uint32_t cut_floor_us(const CutWait& w, const CutWaitBounds& b) {
    const uint32_t from_mhz = b.from_hz / 1'000'000u;
    const uint32_t to_khz = (b.to_hz / 1'000u) * b.fast_permille / 1'000u;
    const uint32_t before = w.before == 0u ? 0u : w.before - 1u;
    const uint32_t after = w.after == 0u ? 0u : w.after - 1u;
    return (before * b.divider) / from_mhz +
           static_cast<uint32_t>(static_cast<uint64_t>(after) * b.divider * 1'000u / to_khz);
}

template <typename Console>
void print_cut_wait(const char* what, const CutWait& w, const CutWaitBounds& b) {
    print(Console{}, "  ", what, ", ", b.from_hz / 1'000'000u, " -> ", b.to_hz / 1'000'000u, " MHz: ", b.asked_us,
          " us asked, ", w.served ? "served" : "REFUSED", " in ", cut_floor_us(w, b), " us at the least: ",
          (static_cast<uint32_t>(w.before) * b.divider) / (b.from_hz / 1'000'000u), " before the move, then ", w.after,
          " counts of ", b.divider, " cycles (", cut_after_min(b), " .. ", cut_after_max(b), ")",
          w.staged ? "" : ", NOT STAGED", w.inside ? "" : ", THE MOVE OUTSIDE THE WAIT", crlf);
}

/// The three claims of a cut wait, for a letter's verdicts.
constexpr bool cut_staged(const CutWait& w) { return w.staged && w.inside; }
/// Never early: the whole wait lasted at least the time asked.
constexpr bool cut_never_early(const CutWait& w, const CutWaitBounds& b) {
    return w.served && cut_floor_us(w, b) >= b.asked_us;
}
/// The wait after the move is the whole request again, and only once.
constexpr bool cut_started_again(const CutWait& w, const CutWaitBounds& b) {
    return w.after >= cut_after_min(b) && w.after <= cut_after_max(b);
}

}  // namespace brio
