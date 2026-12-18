/*
 * test_rate.hpp
 *
 * Three letters every family's suites run the same way, and the round a
 * suite switches its dynamic clock through, written once: a baud change
 * refused while a run is on its way out and made once the wire is idle -
 * on a port looped onto itself, or on the console with the bench's reader
 * at the far end - (docs/design/serial.md, "A baud change never waits");
 * RateRound, a power manager's clock round driven from a letter, the one
 * switch a dynamic clock offers (docs/design/clock.md, "Three
 * situations"); and that round asked while a listed user has a byte in
 * flight, which waits for it. A suite calls one from a letter of its own,
 * naming its ruler, its port or its clock and its bench; the verdicts and
 * their bounds are here, beside the arithmetic they rest on.
 *
 * Who calls what: a letter, in main context, with interrupts enabled (the
 * transports' handlers move the bytes); nothing here masks. The waits go
 * through util/test_wait.hpp, each with its budget derived below.
 */

#pragma once

#include <stdint.h>
#include <span>

#include "kernel/active_object.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/bench.hpp"
#include "util/clock.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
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
 * A dynamic clock's switch from a suite's letter, outside any kernel: a
 * RateRequested to a power manager, which runs its clock round. DP is a
 * managed platform type naming the clock (util/power.hpp's Managed; its
 * DeclaredClock is the one switched). RateRound keeps a pack of its own -
 * a requester and the manager, no voter: the letters drive their drivers
 * themselves - and drives it inside set() until the round answers. Its
 * first set() runs the pack's init_all(), which puts the clock in its
 * `running` situation. It is a bench verb, not a program's: a program
 * whose kernel runs posts RateRequested to the manager of its own pack,
 * and set() refuses - `refused`, nothing done - when it is called inside a
 * dispatch on DP's base platform or on DP, the one place a letter's code
 * meets a running kernel.
 *
 * Its bound is R, a cycle ruler (util/bench.hpp's CycleRuler) the suite
 * names, or, by default (void), the kernel's tick, which the suite must
 * then run: at most deadline_ms and two ticks, through util/test_wait.hpp,
 * a busy user asked again at every turn of the wait. A run-out answers
 * `busy` and starts the pack again, so the round it left is gone.
 *
 * The answer, as a RateChange: `done`; `refused` (not a rate of the set, a
 * user cannot follow it, or a dispatch in progress); `failed` (the
 * hardware did not reach the rate); `busy` when the round ended at its
 * deadline, a user still busy (a console whose line outlasts
 * deadline_ms), or the bound ran out. A user with a byte in flight no
 * longer answers busy at once, as a direct switch did: the round waits for
 * it.
 *
 * Main context, outside every dispatch, interrupts enabled; waits, at most
 * the bound.
 */
template <Platform DP, typename R = void, typename Site = NoSleepSite, uint32_t deadline_ms = 250>
struct RateRound {
    using Clock = typename DP::DeclaredClock;
    static constexpr uint32_t deadline_ticks = ticks_from_ms<DP>(deadline_ms);

    struct Asker : Fsm<Asker, RateOutcome> {
        using Base = Fsm<Asker, RateOutcome>;
        using Event = typename Base::Event;
        using Status = typename Base::Status;
        static inline EventQueue<Event, 2, DP> queue;
        static inline uint8_t answers = 0;
        static inline RateResult last = RateResult::busy;
        static void init() { Base::start(&only); }
        static void dispatch(const Event& e) { Base::dispatch(e); }
        static Status only(const Event& e) {
            return match(e,
                [](Entry) { return Base::handled(); },
                [](Exit) { return Base::handled(); },
                [](RateOutcome o) {
                    last = o.result;
                    answers = static_cast<uint8_t>(answers + 1u);
                    return Base::handled();
                });
        }
    };
    using Pm = PowerManager<DP, Site, PowerConfig{.rate_deadline_ticks = deadline_ticks}>;
    using K = Tenuto<DP, Asker, Pm>;

    /// Switch to the rate `hz` names in the clock's set (refused when it
    /// names none): of a crystal's rate and its RC twin, the crystal's
    /// (docs/design/clock.md, "A rate named by its frequency"). A clock
    /// whose set holds two rates fed alike at one figure has no such form:
    /// set_index() names the rate exactly.
    static RateChange set(uint32_t hz) {
        static_assert(detail::rates_by_hz<Clock>(),
                      "brio RateRound: set(hz) names no single rate of this clock. Two rates of "
                      "its Rates pack run at one frequency from the same kind of source - two fed "
                      "by the crystal, or two by an internal RC oscillator - so a frequency cannot "
                      "choose between them (a crystal's rate beside its RC twin would resolve by "
                      "itself, to the crystal's). Name the rate exactly: "
                      "set_index(Clock::index_of<TheRate>())");
        return round(RateRequested{hz, reply_to<Asker, RateOutcome>()});
    }

private:
    template <typename Request>
    static RateChange round(const Request& request) {
        if (dispatching<typename DP::BasePlatform> != no_dispatch || dispatching<DP> != no_dispatch) {
            return RateChange::refused;   // a kernel is dispatching: the program's round is its manager's
        }
        if (!started_) {
            K::init_all();
            started_ = true;
        }
        const uint8_t before = Asker::answers;
        if (!post<Pm>(request)) {
            return RateChange::busy;
        }
        auto turn = [before] {
            (void)TimeEvents<DP>::process();
            while (K::step()) {
            }
            if (Asker::answers == before && Pm::queue.empty()) {
                // A busy user is tried again at every turn of this wait,
                // not only at the manager's tick.
                (void)post<Pm>(RoundRetry{});
            }
            return Asker::answers != before;
        };
        bool answered;
        if constexpr (std::same_as<R, void>) {
            answered = wait_ticks<DP>(turn, deadline_ticks + 2u);
        } else {
            answered = wait_until<R>(turn, deadline_ms * 1000u + 2000u);
        }
        if (!answered) {
            K::init_all();   // the round it left is gone: the next set() starts clean
            return RateChange::busy;
        }
        switch (Asker::last) {
        case RateResult::done:
            return RateChange::done;
        case RateResult::refused:
            return RateChange::refused;
        case RateResult::failed:
            return RateChange::failed;
        case RateResult::busy:
        case RateResult::deadline:
            break;
        }
        return RateChange::busy;
    }
public:
    template <uint32_t hz>
    static RateChange set() {
        static_assert(Clock::can_run_at(hz), "brio RateRound: this frequency names no rate of the "
                                             "clock's set (none at it, or twins fed alike)");
        return set(hz);
    }
    /// Switch to the rate at index `i` of the clock's set, named exactly.
    static RateChange set_index(uint8_t i) {
        if (i >= Clock::rate_count) {
            return RateChange::refused;
        }
        if constexpr (detail::rates_unique<Clock>()) {
            return round(RateRequested{Clock::rate_hz(i), reply_to<Asker, RateOutcome>()});
        } else {
            return round(RateIndexRequested{i, reply_to<Asker, RateOutcome>()});
        }
    }
    template <uint8_t i>
    static RateChange set_index() {
        static_assert(i < Clock::rate_count, "brio RateRound: the clock's set has no such index");
        return set_index(i);
    }

private:
    static inline bool started_ = false;
};

/**
 * A dynamic clock's switch while a listed user has a byte in flight:
 * Console, a port the clock lists, given a line of its own text, a clock
 * round (Round, a RateRound) asked at once - the round waits for the line
 * and ends `done` at the rate of index `to` - then back to the rate of
 * index `from` the same way (indices: a pack may hold two rates at one
 * hertz figure).
 * Four verdicts. The line is the console's own text, so it reaches the far
 * end at the old rate whatever happens: a switch made under it would
 * garble it, which the far end's reader would show.
 */
template <CycleRuler R, typename Round, typename Console, typename Bench>
void busy_switch_letter(Bench& bench, uint8_t from, uint8_t to) {
    using Clock = typename Round::Clock;
    static constexpr char line[] = "  a line on its way out while the clock is asked to move\r\n";
    (void)console_drain<R, Console>();
    const auto queued = Console::write_bulk(
        std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(line), sizeof line - 1u));
    const bool busy = !Console::tx_idle();
    // Every switch is taken before anything prints: a verdict's line puts
    // bytes back on the console, which a round would then wait for.
    const RateChange done = Round::set_index(to);
    const uint8_t now = Clock::rate_index();
    const RateChange back = Round::set_index(from);
    const uint8_t back_at = Clock::rate_index();
    const ClockState state = Clock::state();
    bench.verdict("a line queued on the console, still on its way out when the round was asked",
                  static_cast<uint32_t>(queued) == sizeof line - 1u && busy);
    bench.verdict("the round waited for the line and switched: done, at the rate asked",
                  done == RateChange::done && now == to);
    bench.verdict("and back the same way", back == RateChange::done && back_at == from);
    bench.verdict("the clock is running: its switch is the manager's round alone",
                  state == ClockState::running);
}

/**
 * A wait asked where the clock's rate is not settled, and the same wait
 * asked where it is: what a handler sees. A dynamic clock that counts its
 * rate's changes answers rate_settled() false from a switch's first store
 * to its return and, while a Stop its sleep site armed stands, whenever
 * SYSCLK is off the record's root (every wake under the arm), and
 * cortexm/delay.hpp's wait refuses to begin while it does
 * (docs/design/clock.md, "Three situations"). A letter stages a handler in
 * each window and once outside it; WaitProbe keeps what the handler found.
 *
 * It is also a clock user (util/clock.hpp's ClockUser) that follows every
 * rate and does nothing at a commit but this: when armed, it makes its
 * handler pending - Pend::pend(), the suite's, which sets a vector's
 * pending bit and returns once the core has taken it - so the handler
 * runs INSIDE the switch's commit(), after every user listed before the
 * probe has followed the new rate. A suite lists it after its tick (a
 * BasicTicker, a SysTickCounter), so the tick has already restarted at
 * the new rate's reload when the handler runs: a wait that did not ask
 * rate_settled() would be served there, and the letter can tell the two
 * apart (switch_refusal_letter()).
 *
 * The handler calls answer() with its own wait - a call of the family's
 * delay_us() - and whether it stands in the window the letter staged; the
 * letter reads the four words afterwards. Main context arms and reads;
 * one handler writes.
 */
template <typename Pend>
struct WaitProbe {
    WaitProbe() = delete;

    /// The wait the handler asks: 20 us, under every rate's SysTick
    /// period (one millisecond), so the cap never answers for the window.
    static constexpr uint32_t wait_us = 20u;

    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void pend_outside() { Pend::pend(); }
    static void commit(uint32_t) {
        if (armed) {
            armed = false;
            in_commit = true;
            Pend::pend();
            in_commit = false;
        }
    }

    /// The handler's record, cleared by reset().
    static void reset() {
        armed = false;
        ran = false;
        inside = false;
        settled = false;
        served = false;
    }
    /// The handler's whole body: `window` whether it stands where the
    /// letter staged it, `wait` its delay_us() call. The rate's state is
    /// read before the wait asks it.
    template <typename Clock, typename Wait>
    static void answer(bool window, Wait wait) {
        ran = true;
        inside = window;
        settled = Clock::rate_settled();
        served = wait();
    }

    static inline volatile bool armed = false;       ///< the next commit pends the handler
    static inline volatile bool in_commit = false;   ///< the pend is inside commit()
    static inline volatile bool ran = false;
    static inline volatile bool inside = false;
    static inline volatile bool settled = false;
    static inline volatile bool served = false;
};

/// What a WaitProbe's handler found, read by the letter once it ran.
struct ProbeReading {
    bool ran;
    bool inside;
    bool settled;
    bool served;
};
template <typename Probe>
ProbeReading probe_reading() {
    return ProbeReading{Probe::ran, Probe::inside, Probe::settled, Probe::served};
}

/// The handler made pending from main context where no switch runs and no
/// Stop is armed: what it found.
template <typename Probe>
ProbeReading probe_outside() {
    Probe::reset();
    Probe::pend_outside();
    const ProbeReading r = probe_reading<Probe>();
    Probe::reset();
    return r;
}

template <typename Console>
void print_probe(const char* where, const ProbeReading& r, uint32_t us) {
    print(Console{}, "  ", where, ": the handler ", r.ran ? "ran" : "DID NOT RUN", r.inside ? " in the window" : " outside it",
          ", the rate ", r.settled ? "settled" : "unsettled", ", delay_us(", us, ") ", r.served ? "served" : "refused",
          crlf);
}

/**
 * The refusal inside a switch, staged: Probe, a WaitProbe the clock lists
 * after its tick, its handler calling answer() with `Probe::in_commit` as
 * the window. First the rate of index `from` reached and the handler made
 * pending from main context, outside any switch: it must find the rate
 * settled and its wait served. Then a round to the rate of index `to` with
 * the probe armed: the handler runs inside commit() and must find the rate
 * unsettled and its wait refused, and the round must end done at `to`.
 * Then back to `from`. Console is the port the answers print on. Three
 * verdicts; nothing here is timed, so no bound. Probe::pend_outside() is
 * Pend::pend() where no switch runs.
 */
template <typename Round, typename Probe, typename Console, typename Bench>
void switch_refusal_letter(Bench& bench, uint8_t from, uint8_t to) {
    using Clock = typename Round::Clock;
    const bool at_from = Round::set_index(from) == RateChange::done && Clock::rate_index() == from;
    const ProbeReading out = probe_outside<Probe>();
    Probe::armed = true;
    const RateChange done = Round::set_index(to);
    const uint8_t now = Clock::rate_index();
    const ProbeReading in = probe_reading<Probe>();
    Probe::reset();
    const bool back = Round::set_index(from) == RateChange::done && Clock::rate_index() == from;
    print_probe<Console>("outside a switch", out, Probe::wait_us);
    print_probe<Console>("inside commit()", in, Probe::wait_us);
    bench.verdict("outside a switch: a handler's delay_us(20) finds the rate settled and is served",
                  at_from && out.ran && !out.inside && out.settled && out.served);
    bench.verdict("inside a switch's commit(), the tick already restarted at the new rate: the handler's "
                  "delay_us(20) finds the rate unsettled and is REFUSED",
                  in.ran && in.inside && !in.settled && !in.served);
    bench.verdict("the round done at the rate asked, and back", done == RateChange::done && now == to && back);
}

/// What a Stop letter staged, for stop_refusal_verdicts(): TWO Stops under
/// one arm of the sleep site. The first wake's handler asks its wait and
/// then calls the clock's restore(); a handler made pending from main
/// context between the two Stops asks its wait with the rate put back and
/// the Stop still armed; the second wake's handler asks its wait before
/// anything restores the rate again.
struct StopWakes {
    bool staged = false;      ///< armed through the site at a rate the wake does not keep, two Stops entered
    ProbeReading first{};     ///< the first wake's handler
    bool put_back = false;    ///< that handler's restore() left SYSCLK on the record's root
    ProbeReading between{};   ///< the handler pended from main between the two Stops
    ProbeReading second{};    ///< the second wake's handler
};

/**
 * The refusal in a Stop's wake window, judged over the history a handler's
 * restore() makes possible: the kernel may idle into the same armed Stop
 * again after a wake whose handler put the rate back, and the second
 * wake leaves SYSCLK off the record as the first did. A wake's window is
 * "SYSCLK is not on the source the clock's record names" (the wake left it
 * on the internal oscillator). `restored` is the rate back after the
 * suite's disarm(), and the handler is made pending once more from main
 * context there. Five verdicts; nothing timed.
 */
template <typename Probe, typename Console, typename Bench>
void stop_refusal_verdicts(Bench& bench, const StopWakes& w, bool restored) {
    const ProbeReading out = probe_outside<Probe>();
    print_probe<Console>("the first wake's handler", w.first, Probe::wait_us);
    print_probe<Console>("between the Stops, the rate put back", w.between, Probe::wait_us);
    print_probe<Console>("the second wake's handler", w.second, Probe::wait_us);
    print_probe<Console>("after disarm()", out, Probe::wait_us);
    bench.verdict("two Stops under one arm of the sleep site at a rate the wake does not keep, both entered, and "
                  "the rate restored at disarm()",
                  w.staged && restored);
    bench.verdict("the handler that woke the chip, SYSCLK still off the recorded rate: its delay_us(20) finds the "
                  "rate unsettled and is REFUSED",
                  w.first.ran && w.first.inside && !w.first.settled && !w.first.served);
    bench.verdict("between the two Stops, the first wake's handler having called restore() with the Stop still "
                  "armed: SYSCLK on the record, and a handler's delay_us(20) finds the rate settled and is served",
                  w.put_back && w.between.ran && !w.between.inside && w.between.settled && w.between.served);
    bench.verdict("THE SECOND STOP UNDER THE SAME ARM: its wake leaves SYSCLK off the record again, and the handler's "
                  "delay_us(20) finds the rate unsettled and is REFUSED",
                  w.second.ran && w.second.inside && !w.second.settled && !w.second.served);
    bench.verdict("after disarm(): the same handler's delay_us(20) finds the rate settled and is served",
                  out.ran && !out.inside && out.settled && out.served);
}
}  // namespace brio
