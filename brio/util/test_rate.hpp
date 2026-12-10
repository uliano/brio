/*
 * test_rate.hpp
 *
 * Three letters every family's suites run the same way, written once: a
 * baud change refused while a run is on its way out and made once the
 * wire is idle - on a port looped onto itself, or on the console with the
 * bench's reader at the far end - (docs/design/serial.md, "A baud change never waits"), and
 * a dynamic clock's switch refused while a listed user has a byte in
 * flight and made once it has not (docs/design/clock.md, "A rate change
 * asks, then tells"). A suite calls one from a letter of its own, naming
 * its ruler, its port or its clock and its bench; the verdicts and their
 * bounds are here, beside the arithmetic they rest on.
 *
 * Who calls what: a letter, in main context, with interrupts enabled (the
 * transports' handlers move the bytes); nothing here masks. The waits go
 * through util/test_wait.hpp, each with its budget derived below.
 */

#pragma once

#include <stdint.h>
#include <span>

#include "util/bench.hpp"
#include "util/clock.hpp"
#include "util/stream.hpp"
#include "util/test_wait.hpp"

namespace brio {

/**
 * The baud change on a port that loops its own transmitter into its own
 * receiver (a single wire, a jumper, a loop-back), up at `low` baud on a
 * clock of `hz` (set_baud()'s first argument, the family's): N bytes
 * numbered 1..N queued whole, set_baud(hz, high) asked at once - `busy`,
 * nothing written - then the ring watched until it runs dry (tx_room() the
 * whole ring, the moment the transmit edge is raised), the tail timed to
 * tx_idle(), the N bytes read back whole and in order at the OLD rate -
 * the content proof that nothing moved under them - set_baud() asked again
 * - `done` - and N more bytes round the loop at the new rate. The port is
 * left at `high`. Nine verdicts. Both rings must hold N bytes.
 *
 * The bounds:
 *  - the ring's drain: N frames, at most 13 bits each (util/stream.hpp's
 *    tx_tail_us()), twice over for the generator's error and the poll -
 *    tx_tail_us(N, low) x 2;
 *  - the tail from the dry ring to tx_idle(): tx_tail_frames frames
 *    behind the edge, each of 10 bits at 8N1 and a generator within 3 %
 *    of `low`, bounded by tx_tail_us(tx_tail_frames, low) with 13-bit
 *    frames - 30 % of headroom over the 10-bit frames, which covers the
 *    3 % and the poll's turn (a ready() and an R::now(), microseconds);
 *  - the read-back: the whole run's wire time at the slower rate, twice:
 *    tx_tail_us(N, low) x 2 again.
 */
template <CycleRuler R, typename Loop, uint8_t N = 64, typename Bench>
void baud_change_letter(Bench& bench, uint32_t hz, uint32_t low, uint32_t high) {
    static_assert(N >= 8u && N <= 200u, "brio baud_change_letter: a run of 8 to 200 bytes");
    uint8_t junk = 0;
    while (Loop::read_byte(junk)) {
    }
    uint8_t run[N];
    for (uint8_t i = 0; i < N; ++i) {
        run[i] = static_cast<uint8_t>(i + 1u);
    }
    const auto queued = Loop::write_bulk(std::span<const uint8_t>(run, N));
    bench.verdict("the run queued whole", static_cast<uint32_t>(queued) == N);
    const BaudChange busy = Loop::set_baud(hz, high);
    bench.verdict("set_baud() with the run on its way out answers busy, and writes nothing",
                  busy == BaudChange::busy);

    // The bytes come back as they go: read them on the way.
    uint8_t got[N];
    uint8_t n = 0;
    auto take = [&] {
        uint8_t b = 0;
        while (n < N && Loop::read_byte(b)) {
            got[n] = b;
            n = static_cast<uint8_t>(n + 1u);
        }
    };
    const uint32_t run_us = tx_tail_us(N, low) * 2u;
    const bool dry = wait_until<R>([&] {
        take();
        return Loop::tx_room() == Loop::tx_capacity();
    }, run_us);
    bench.verdict("the ring ran dry (the transmit edge's moment) within twice the run's wire time", dry);
    const uint32_t tail_bound_us = tx_tail_us(Loop::tx_tail_frames, low);
    const auto tail_cycles = cycles_until<R>([&] {
        take();
        return Loop::tx_idle();
    }, tail_bound_us * 4u);
    const uint32_t tail_us = tail_cycles ? *tail_cycles / (R::hz() / 1'000'000u) : tail_bound_us * 4u;
    bench.at_most("from the dry ring to tx_idle() (the derived tail)", tail_us, tail_bound_us, "us");
    (void)wait_until<R>([&] {
        take();
        return n == N;
    }, run_us);
    bool in_order = n == N;
    for (uint8_t i = 0; i < n; ++i) {
        in_order = in_order && got[i] == static_cast<uint8_t>(i + 1u);
    }
    bench.verdict("every byte came back whole and in order at the old rate: the refusal moved nothing",
                  in_order);

    const BaudChange done = Loop::set_baud(hz, high);
    bench.verdict("set_baud() on an idle wire answers done", done == BaudChange::done);

    for (uint8_t i = 0; i < N; ++i) {
        run[i] = static_cast<uint8_t>(0x80u + i);
    }
    n = 0;
    const auto queued2 = Loop::write_bulk(std::span<const uint8_t>(run, N));
    bench.verdict("a second run queued whole at the new rate", static_cast<uint32_t>(queued2) == N);
    (void)wait_until<R>([&] {
        take();
        return n == N && Loop::tx_idle();
    }, tx_tail_us(N, high) * 2u + tail_bound_us);
    bool second = n == N;
    for (uint8_t i = 0; i < n; ++i) {
        second = second && got[i] == static_cast<uint8_t>(0x80u + i);
    }
    bench.verdict("and it came round the loop whole and in order at the new rate", second);
    bench.verdict("the wire idle after it", Loop::tx_idle());
}

/**
 * The baud change on the console itself, the far end - the bench's own
 * reader - judging by content: a line of 64 characters queued at the
 * console's `baud`, set_baud(hz, 2 x baud) asked at once - `busy`, nothing
 * written - the ring watched until it runs dry, the tail timed to
 * tx_idle(), then set_baud(hz, baud) asked on the idle wire - `done`, the
 * rate the far end listens at. Had the refusal written the doubled rate,
 * the rest of the line and every line after it would reach the far end
 * as noise and the run would end without its total: the reader is the
 * content proof. Six verdicts. The console's ring must hold the line. The
 * bounds are baud_change_letter()'s: the ring's drain tx_tail_us(64, baud)
 * x 2, the tail tx_tail_us(tx_tail_frames, baud).
 */
template <CycleRuler R, typename Console, typename Bench>
void console_baud_letter(Bench& bench, uint32_t hz, uint32_t baud) {
    static constexpr char line[] =
        "  64 bytes on the wire while set_baud() is asked: 0123456789AB\r\n";
    static_assert(sizeof line - 1u == 64u, "the line is 64 bytes");
    (void)console_drain<R, Console>();
    const auto queued = Console::write_bulk(
        std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(line), sizeof line - 1u));
    const BaudChange busy = Console::set_baud(hz, 2u * baud);
    const bool dry = wait_until<R>([] { return Console::tx_room() == Console::tx_capacity(); },
                                   tx_tail_us(64, baud) * 2u);
    const uint32_t tail_bound_us = tx_tail_us(Console::tx_tail_frames, baud);
    const auto tail_cycles = cycles_until<R>([] { return Console::tx_idle(); }, tail_bound_us * 4u);
    const uint32_t tail_us = tail_cycles ? *tail_cycles / (R::hz() / 1'000'000u) : tail_bound_us * 4u;
    const BaudChange done = Console::set_baud(hz, baud);
    const BaudChange unreachable = Console::set_baud(hz, hz);   // asked before anything prints
    bench.verdict("the line queued whole", static_cast<uint32_t>(queued) == sizeof line - 1u);
    bench.verdict("set_baud() with the line on its way out answers busy, and writes nothing (this "
                  "line reached the reader at the console's rate)",
                  busy == BaudChange::busy);
    bench.verdict("the ring ran dry (the transmit edge's moment) within twice the line's wire time", dry);
    bench.at_most("from the dry ring to tx_idle() (the derived tail)", tail_us, tail_bound_us, "us");
    bench.verdict("set_baud() on the idle wire answers done", done == BaudChange::done);
    bench.verdict("a rate no divisor makes answers unreachable, nothing written",
                  unreachable == BaudChange::unreachable);
}

/**
 * A dynamic clock's switch refused while a listed user has a byte in
 * flight: Console, a port the clock lists, given a line of its own text,
 * Clock::set(to_hz) asked at once - `busy`, the rate unchanged - the
 * console drained (util/test_wait.hpp's console_drain()), the switch asked
 * again - `done`, the rate `to_hz` - then back to `from_hz` the same way.
 * Five verdicts. The line is the console's own text, so it reaches the far
 * end at the old rate whatever happens: a switch made under it would
 * garble it, which the far end's reader would show.
 */
template <CycleRuler R, typename Clock, typename Console, typename Bench>
void busy_switch_letter(Bench& bench, uint32_t from_hz, uint32_t to_hz) {
    static constexpr char line[] = "  a line on its way out while the clock is asked to move\r\n";
    (void)console_drain<R, Console>();
    const auto queued = Console::write_bulk(
        std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(line), sizeof line - 1u));
    const RateChange busy = Clock::set(to_hz);
    const uint32_t still = Clock::hz();
    // Every switch is taken before anything prints: a verdict's line puts
    // bytes back on the console, and a switch asked under them answers busy.
    const RateChange done = drained_set<R, Console, Clock>(to_hz);
    const uint32_t now = Clock::hz();
    bench.verdict("a line queued on the console", static_cast<uint32_t>(queued) == sizeof line - 1u);
    bench.verdict("set() with the console's line on its way out answers busy, and nothing moves",
                  busy == RateChange::busy && still == from_hz);
    bench.verdict("set() once the console is idle answers done, at the rate asked",
                  done == RateChange::done && now == to_hz);
    const RateChange back = drained_set<R, Console, Clock>(from_hz);
    bench.verdict("and back the same way", back == RateChange::done && Clock::hz() == from_hz);
    bench.verdict("the clock was in boot all along (no kernel said it runs)",
                  Clock::state() == ClockState::boot);
}

}  // namespace brio
