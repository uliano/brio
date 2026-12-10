/*
 * test_round.hpp
 *
 * The letters every family's suites run on the commitment, written once
 * (docs/design/power.md, "A vote is a commitment"): a power manager's
 * clock round with a busy console, a bus request arriving in a clock
 * round, the clock round's deadline, and a sleep round with new work
 * arriving, both while the votes are counted and once the site is armed.
 * A suite whose platform type is managed (util/power.hpp's Managed)
 * builds a small kernel pack from the
 * pieces below - RoundRequester, RoundProbe, a BusMaster over RoundEngine,
 * its PowerManager - lists RoundWitness among its dynamic clock's users
 * (after the console), and calls one of the letters from a letter of its
 * own. The verdicts and their bounds are here, beside the arithmetic they
 * rest on.
 *
 * The bus under test runs on RoundEngine, an engine made of a flag: its
 * transfer is "in flight" from start() until the letter's own drive loop
 * posts the completion `engine_ticks` later. What the letters judge is
 * the arbitration - who holds, who is released, in which order, with the
 * real clock, console, tick and site of the chip - not a wire, so no peer
 * is needed; each family's bus suites judge the engines. Two things only
 * the chip can show are judged on it: the console's bytes across a clock
 * switch, by content, at the far end (the clock letter writes a numbered
 * stream of marked lines that `brio run`'s judge reads whole and by
 * content: cli/bench/console.py's marked_lines()), and a real deep sleep,
 * entered by the kernel's own idle with the site armed and ended by the
 * suite's timed site at a time event the letter arms.
 *
 * Who calls what: a letter, in main context, with interrupts enabled (the
 * console's handlers move the bytes, the tick moves the kernel's time);
 * nothing here masks. The kernel pack is driven by the letter itself -
 * the matured time events, every queue drained, the engine's completion -
 * inside util/test_wait.hpp's wait_ticks(), each budget derived below.
 * The pack's init_all() runs the platform's start call, so the declared
 * clock is `running` from the first letter on, and every switch is a
 * round (a dynamic clock has no other).
 */

#pragma once

#include <stdint.h>
#include <span>

#include "kernel/post.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/bus_master.hpp"
#include "util/clock.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"

namespace brio {

/// The order of the facts the letters judge: each witness takes the next
/// stamp when its fact happens (a switch, a release, an engine's start).
struct RoundTrace {
    RoundTrace() = delete;
    static inline uint8_t seq = 0;
    static uint8_t next() {
        seq = static_cast<uint8_t>(seq + 1u);
        return seq;
    }
};

/// A clock user that writes nothing and remembers the switch: listed after
/// the console among the dynamic clock's users, its commit() runs right
/// after the console's, with the rate reached, and records whether the
/// console's transmitter was idle then (the round waited for the ring).
template <typename Console>
struct RoundWitness {
    static inline uint32_t hz = 0;
    static inline bool tx_idle_at_switch = false;
    static inline uint8_t stamp = 0;
    static inline uint8_t switches = 0;
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void commit(uint32_t rate) {
        hz = rate;
        tx_idle_at_switch = Console::tx_idle();
        stamp = RoundTrace::next();
        switches = static_cast<uint8_t>(switches + 1u);
    }
};

/// The bus engine of the letters (the file header): start() takes the
/// transfer and leaves it in flight; the letter's drive loop completes it
/// `engine_ticks` later. The stamp and the site's depth at the start are
/// what the letters judge the order by.
template <Platform P, typename Site>
struct RoundEngine {
    struct Request {
        uint8_t id;
        ReplyTo<BusDone> reply;
    };
    static constexpr uint32_t engine_ticks = 2;
    static inline bool in_flight = false;
    static inline uint32_t started_tick = 0;
    static inline uint8_t starts = 0;
    static inline uint8_t stamp = 0;
    static inline SleepDepth site_at_start = SleepDepth::none;

    static bool start(const Request&) {
        in_flight = true;
        started_tick = P::now();
        starts = static_cast<uint8_t>(starts + 1u);
        stamp = RoundTrace::next();
        site_at_start = Site::armed();
        return false;
    }
    static uint8_t status() { return bus_ok; }
    static void reset() {
        in_flight = false;
        starts = 0;
        stamp = 0;
        site_at_start = SleepDepth::none;
    }
};

/// The time event a sleep letter arms: the wake that brings new work.
struct RoundWake {};

/// Whoever asks: keeps the last answer of each kind, and on the RoundWake
/// time event posts a request to the bus - the new work a real wake brings.
template <Platform P, typename Bus, typename Engine>
struct RoundRequester : Fsm<RoundRequester<P, Bus, Engine>, RateOutcome, SleepVote, BusDone, RoundWake> {
    using Base = Fsm<RoundRequester<P, Bus, Engine>, RateOutcome, SleepVote, BusDone, RoundWake>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline EventQueue<Event, 4, P> queue;
    static inline TimeEvent<P, RoundRequester, RoundWake> wake{RoundWake{}};
    static inline uint8_t woke = 0;
    static inline uint8_t rates = 0;
    static inline RateResult rate = RateResult::busy;
    static inline uint8_t sleeps = 0;
    static inline bool slept_ok = false;
    static inline uint8_t dones = 0;
    static inline uint8_t done = 0xFF;
    static void init() {
        rates = 0;
        sleeps = 0;
        dones = 0;
        done = 0xFF;
        woke = 0;
        wake.disarm();
        Base::start(&only);
    }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static Status only(const Event& e) {
        return match(e,
            [](Entry) { return Base::handled(); },
            [](Exit) { return Base::handled(); },
            [](RateOutcome o) {
                rate = o.result;
                rates = static_cast<uint8_t>(rates + 1u);
                return Base::handled();
            },
            [](SleepVote v) {
                slept_ok = v.ok;
                sleeps = static_cast<uint8_t>(sleeps + 1u);
                return Base::handled();
            },
            [](BusDone d) {
                done = d.status;
                dones = static_cast<uint8_t>(dones + 1u);
                return Base::handled();
            },
            [](RoundWake) {
                woke = static_cast<uint8_t>(woke + 1u);
                (void)post<Bus>(typename Engine::Request{3, reply_to<RoundRequester, BusDone>()});
                return Base::handled();
            });
    }
};

/// A voter of the letters' own: answers at once, or withholds its answer
/// until the letter calls answer_now(); counts its Resumes and stamps the
/// last.
template <Platform P>
struct RoundProbe : Fsm<RoundProbe<P>, PrepareSleep, PrepareRate, Resume> {
    using Base = Fsm<RoundProbe<P>, PrepareSleep, PrepareRate, Resume>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline EventQueue<Event, 4, P> queue;
    static inline bool withhold = false;
    static inline ReplyTo<SleepVote> kept{};
    static inline uint8_t asked = 0;
    static inline uint8_t resumes = 0;
    static inline uint8_t resume_stamp = 0;
    static void init() {
        withhold = false;
        kept = ReplyTo<SleepVote>{};
        asked = 0;
        resumes = 0;
        resume_stamp = 0;
        Base::start(&only);
    }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static void take(ReplyTo<SleepVote> r) {
        asked = static_cast<uint8_t>(asked + 1u);
        if (withhold) {
            kept = r;
        } else {
            (void)r.send(SleepVote{true});
        }
    }
    static Status only(const Event& e) {
        return match(e,
            [](Entry) { return Base::handled(); },
            [](Exit) { return Base::handled(); },
            [](const PrepareSleep& p) {
                take(p.reply);
                return Base::handled();
            },
            [](const PrepareRate& p) {
                take(p.reply);
                return Base::handled();
            },
            [](Resume) {
                resumes = static_cast<uint8_t>(resumes + 1u);
                resume_stamp = RoundTrace::next();
                return Base::handled();
            });
    }
    static void answer_now() {
        withhold = false;
        (void)kept.send(SleepVote{true});
        kept = ReplyTo<SleepVote>{};
    }
};

/**
 * The letters, over the suite's kernel pack K (RoundRequester, RoundProbe,
 * Bus, Pm), its declared Clock, its Site, its Console and its bench. The
 * waits are wait_ticks() on the kernel's tick, so every budget below is a
 * count of ticks with its arithmetic beside it: `deadline` is the
 * manager's PowerConfig::rate_deadline_ticks.
 */
template <Platform P, typename K, typename Pm, typename Bus, typename Engine, typename Clock,
          typename Site, typename Console, uint32_t deadline>
struct RoundLetters {
    using Req = RoundRequester<P, Bus, Engine>;
    using Probe = RoundProbe<P>;
    using Witness = RoundWitness<Console>;

    /// One turn: the matured time events posted, every queue drained, the
    /// engine's transfer completed once its ticks have passed.
    static void drive() {
        (void)TimeEvents<P>::process();
        while (K::step()) {
        }
        if (Engine::in_flight && P::now() - Engine::started_tick >= Engine::engine_ticks) {
            Engine::in_flight = false;
            (void)post<Bus>(TransferDone{bus_ok});
            while (K::step()) {
            }
        }
    }

    /// Drive until `done()` or `ticks` ticks (wait_ticks: at least `ticks`,
    /// at most `ticks` + 1 periods).
    template <typename F>
    static bool drive_until(F done, uint32_t ticks) {
        return wait_ticks<P>([&] {
            drive();
            return done();
        }, ticks);
    }

    static void fresh() {
        RoundTrace::seq = 0;
        Engine::reset();
        K::init_all();
        drive();
    }

    /// A round's whole budget: the deadline, plus the tick the request may
    /// wait for its dispatch, plus wait_ticks()'s own period.
    static constexpr uint32_t round_budget = deadline + 2u;

    static bool ask_rate(uint8_t index) {
        const uint8_t before = Req::rates;
        if (!post<Pm>(RateRequested{Clock::rate_hz(index), reply_to<Req, RateOutcome>()})) {
            return false;
        }
        return drive_until([before] { return Req::rates != before; }, round_budget);
    }

    /// Back to the rate at `index` through a round, for the next letter.
    template <typename Bench>
    static void back_to(Bench& bench, uint8_t index) {
        const bool answered = ask_rate(index);
        bench.verdict("and back through a round, done", answered && Req::rate == RateResult::done &&
                                                            Clock::hz() == Clock::rate_hz(index));
    }

    /// One line of the numbered stream, marked for the bench's judge
    /// (the bench judge's marked lines, tag S): "#<S nnn PATTERN :S>#",
    /// the sequence number in three digits and 40 letters that number
    /// decides, 'A' + (seq * 7 + i) % 26. `brio run` reads every such line
    /// whole and by content (cli/bench/console.py's marked_lines()).
    static void stream_line(uint16_t seq) {
        char line[55];
        line[0] = '#';
        line[1] = '<';
        line[2] = 'S';
        line[3] = ' ';
        line[4] = static_cast<char>('0' + (seq / 100u) % 10u);
        line[5] = static_cast<char>('0' + (seq / 10u) % 10u);
        line[6] = static_cast<char>('0' + seq % 10u);
        line[7] = ' ';
        for (uint8_t i = 0; i < 40u; ++i) {
            line[8 + i] = static_cast<char>('A' + (seq * 7u + i) % 26u);
        }
        line[48] = ' ';
        line[49] = ':';
        line[50] = 'S';
        line[51] = '>';
        line[52] = '#';
        line[53] = '\r';
        line[54] = '\n';
        // Whole, waiting for room (util/print.hpp's write_blocking()): one
        // write_bulk() takes only what the ring has room for, and after a
        // banner that left a 64-byte ring full that is a byte or none.
        write_blocking(Console{},
                       std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(line), sizeof line));
    }
    static void stream(uint16_t from, uint16_t to) {
        for (uint16_t seq = from; seq < to; ++seq) {
            stream_line(seq);
        }
    }

    /**
     * A clock round with a busy console: ten lines of the numbered stream
     * queued (the ring holds their tail when the round is asked), the round
     * asked at once; the voters hold, the switch waits for the ring and the
     * tail, then one Resume each; ten lines more at the new rate, the round
     * back, ten lines more. The bytes across the two switches are judged at
     * the far end, by content: thirty marked lines, 000 to 029, each whole,
     * in order, every byte the number decides - by `brio run`, whose judge
     * fails a garbled, lost or repeated line. Here: four verdicts.
     */
    template <typename Bench>
    static void clock_busy_console(Bench& bench, uint8_t to) {
        const uint8_t from = Clock::rate_index();
        fresh();
        static constexpr char announce[] = "#count 30\r\n";   // the judge counts the stream whole
        write_blocking(Console{}, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(announce),
                                                         sizeof announce - 1u));
        stream(0, 10);
        const bool busy = !Console::tx_idle();
        const uint8_t switches = Witness::switches;
        const bool answered = ask_rate(to);
        const bool there = Clock::hz() == Clock::rate_hz(to);
        const bool released = Probe::resumes == 1u && Probe::resume_stamp > Witness::stamp;
        stream(10, 20);
        const bool back = ask_rate(from) && Req::rate == RateResult::done;
        stream(20, 30);
        bench.verdict("the stream's tail was still on its way out when the round was asked", busy);
        bench.verdict("the round answered within its deadline, done, one switch, to the rate asked",
                      answered && Witness::switches == switches + 2u && there);
        bench.verdict("the voter was released once, after the switch", released);
        bench.verdict("and back through a round, done", back && Clock::hz() == Clock::rate_hz(from));
    }

    /**
     * A bus request arriving in a clock round: the voter withholds its
     * answer, so the round stays open; the bus, idle, has said ok and
     * holds; a request posted to it waits. The voter answers, the switch is
     * made, the Resume releases the bus and the request starts. Five
     * verdicts and the way back.
     */
    template <typename Bench>
    static void bus_in_round(Bench& bench, uint8_t to) {
        const uint8_t from = Clock::rate_index();
        fresh();
        Probe::withhold = true;
        const uint8_t rates = Req::rates;
        const bool posted = post<Pm>(RateRequested{Clock::rate_hz(to), reply_to<Req, RateOutcome>()});
        const bool asked = drive_until([] { return Probe::asked != 0u; }, 2u);
        const bool request = post<Bus>(typename Engine::Request{1, reply_to<Req, BusDone>()});
        // Two ticks: the request's dispatch and the bus's look at it, each
        // in the turn after its post; the budget is generous by a tick.
        (void)drive_until([] { return Engine::starts != 0u; }, 3u);   // expected to run out: the bus holds
        const uint8_t starts_held = Engine::starts;
        Probe::answer_now();
        const bool answered = drive_until([rates] { return Req::rates != rates; }, round_budget);
        // The engine's transfer: engine_ticks, plus the period wait_ticks
        // may start inside, plus one for the completion's dispatch.
        const bool done = drive_until([] { return Req::dones != 0u; }, Engine::engine_ticks + 2u);
        bench.verdict("the round and the request were taken, the voter asked",
                      posted && request && asked);
        bench.verdict("the request waited while the round was open (the bus held it)",
                      starts_held == 0u);
        bench.verdict("the round ended done", answered && Req::rate == RateResult::done);
        bench.verdict("the request started after the switch, released by the bus's Resume",
                      Engine::starts == 1u && Engine::stamp > Witness::stamp);
        bench.verdict("its requester was answered bus_ok", done && Req::done == bus_ok);
        back_to(bench, from);
    }

    /**
     * The clock round's deadline: the voter withholds its answer; the round
     * ends `deadline` ticks after its dispatch with RateResult::deadline,
     * every voter released, the rate unmoved. The late answer then closes
     * the round's accounts and the next round is done. No verdict times
     * the deadline: read on the tick it is armed on, a figure would only
     * repeat the timer's own arithmetic (the host suite judges the count).
     */
    template <typename Bench>
    static void deadline_ends(Bench& bench, uint8_t to) {
        const uint8_t from = Clock::rate_index();
        fresh();
        Probe::withhold = true;
        const uint8_t rates = Req::rates;
        const bool posted = post<Pm>(RateRequested{Clock::rate_hz(to), reply_to<Req, RateOutcome>()});
        const bool answered = drive_until([rates] { return Req::rates != rates; }, deadline + 4u);
        bench.verdict("the round was taken and answered within its deadline and four ticks",
                      posted && answered);
        bench.verdict("it ended at the deadline", Req::rate == RateResult::deadline);
        bench.verdict("the voter was released, the rate unmoved",
                      Probe::resumes == 1u && Clock::rate_index() == from);
        Probe::answer_now();   // the answer still owed: counted only to close the accounts
        drive();
        const bool next = ask_rate(to);
        bench.verdict("the next round, once the late answer closed the accounts, is done",
                      next && Req::rate == RateResult::done);
        back_to(bench, from);
    }

    /// The wake's distance in ticks: long enough that the loop, asleep,
    /// turns a handful of times where awake it would turn thousands.
    static constexpr uint32_t wake_ticks = 50;

    /**
     * A sleep round with new work arriving. While the votes are counted:
     * the voter withholds, the bus (idle) has said ok and holds; a request
     * reaching it ends the round through the reply it kept - refused, the
     * site never armed, the request started after its Resume. Then a real
     * sleep: a RoundWake time event armed `wake_ticks` out, a standby round
     * (every vote yes), and the loop a program runs - matured time events,
     * one dispatch, the kernel's idle when every queue is empty - which
     * sleeps in the armed rung until the suite's timed site wakes it at the
     * time event; the requester then posts a request to the holding bus,
     * the kept reply is the wake, and the site is disarmed and every voter
     * released before the request starts. Seven verdicts.
     */
    template <typename Bench>
    static void sleep_new_work(Bench& bench) {
        fresh();
        Probe::withhold = true;
        const bool posted = post<Pm>(SleepRequested{SleepDepth::standby, reply_to<Req, SleepVote>()});
        const bool asked = drive_until([] { return Probe::asked != 0u; }, 2u);
        const bool request = post<Bus>(typename Engine::Request{2, reply_to<Req, BusDone>()});
        const bool refused = drive_until([] { return Req::sleeps != 0u; }, 3u);
        const bool started = drive_until([] { return Engine::starts != 0u; }, 3u);
        bench.verdict("during the count: the round and the request taken, the voter asked",
                      posted && request && asked);
        bench.verdict("new work at the holding bus ended the round refused, the site never armed",
                      refused && !Req::slept_ok && Engine::site_at_start == SleepDepth::none);
        bench.verdict("the request started, released by the bus's Resume", started);
        Probe::answer_now();
        const bool done = drive_until([] { return Req::dones != 0u; }, Engine::engine_ticks + 2u);
        bench.verdict("the request answered, the voter released once",
                      done && Req::done == bus_ok && Probe::resumes == 1u);

        // The real sleep. The console drained first: its transmitter's
        // interrupt would end the sleep it is meant to watch.
        (void)wait_ticks<P>([] { return Console::tx_idle(); }, ticks_from_ms<P>(200));
        const uint8_t starts = Engine::starts;
        Req::wake.arm(wake_ticks);
        const bool posted2 = post<Pm>(SleepRequested{SleepDepth::standby, reply_to<Req, SleepVote>()});
        SleepDepth depth_at_idle = SleepDepth::none;
        uint32_t idles = 0;
        // The loop a program runs, one turn per call, bounded by
        // util/test_wait.hpp's wait_ticks() on the kernel's tick: the one
        // ruler a deep rung leaves running in kernel time, the timed site
        // handing the frozen span back to it at the wake (a cycle counter
        // stops with the core). Four times the wake's distance, then a
        // run-out the verdicts below report.
        const bool woke_in_time = wait_ticks<P>([&] {
            const uint32_t seen = TimeEvents<P>::process();
            if (!K::step()) {
                if (idles == 0u) {
                    depth_at_idle = Site::armed();
                }
                ++idles;
                K::idle_if_empty(seen);
            }
            return Engine::starts != starts;
        }, 4u * wake_ticks);
        while (K::step()) {
        }
        // Asleep, the loop turns once per interrupt that ends the sleep: the
        // tick where the rung keeps it (at most one a tick, wake_ticks of
        // them), the alarm, and the turn that finds the wake's events. Awake
        // with nothing to do, it would turn thousands of times a tick.
        bench.verdict("a standby round armed a deep rung, and the kernel's idle took it",
                      posted2 && Req::slept_ok && is_deep_mode(depth_at_idle));
        (void)bench.at_most("idle turns across the sleep (asleep: one per wake)", idles,
                            wake_ticks + 4u, "turns");
        bench.verdict("the wake brought new work to the holding bus, and the site was disarmed and "
                      "the voter released before it started",
                      woke_in_time && Req::woke == 1u && Engine::starts == starts + 1u &&
                          Engine::site_at_start == SleepDepth::none && Site::armed() == SleepDepth::none &&
                          Probe::resumes == 2u);
        (void)drive_until([] { return Req::dones >= 2u; }, Engine::engine_ticks + 2u);
    }
};

}  // namespace brio
