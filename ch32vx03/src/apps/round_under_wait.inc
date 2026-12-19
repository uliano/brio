// round_under_wait.inc - the pack and the one letter test_vx03_rubato_clock
// and test_x035_rubato_clock share: a clock round of the power manager under
// a lower dispatch's delay_us(), on the preemptive kernel. Included inside
// the suite's unnamed namespace, after it has named Base (its Rubato
// platform), P (Base managed over SysClock), SysClock and `clock`, Serial
// and `serial`, Watch (a Tim on HCLK, its first compare free) and
// watch_divider, r_fast and r_slow. The suite binds the vectors: the
// console's, the tick's, the kernel's two and Watch's compare, whose body is
// on_edge().

uint16_t watch() { return static_cast<uint16_t>(Watch::count()); }

bool watch_up() {
    Watch::init();
    const bool ok = Watch::configure(TimConfig{.prescaler = watch_divider - 1u, .period = 0xFFFFu});
    Watch::update();   // the prescaler is loaded by an update event
    Watch::enable(true);
    return ok;
}

/// The suite's time-outs: the tick's composed cycles, converted at the
/// faster rate. At the slower one a budget lasts longer in wall time,
/// harmless for a time-out; no span is measured on it.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::rate_hz(r_fast); }
};
static_assert(CycleRuler<Ruler>);

TestBench<Serial> bench;

using Pm = RateManager<P>;

/// The round's reply: the result, counted, and the timer at its arrival -
/// the first statement after the round, the Asker being the next object
/// down from the manager.
struct Asker : Fsm<Asker, RateOutcome> {
    using Parent = Fsm<Asker, RateOutcome>;
    using Event = typename Parent::Event;
    using Status = typename Parent::Status;
    static inline EventQueue<Event, 2, P> queue;
    static inline volatile uint8_t answers = 0;
    static inline volatile RateResult last = RateResult::busy;
    static inline volatile uint16_t stamp = 0;
    static inline volatile bool in_wait = false;   ///< the Console was inside its delay_us() at the reply
    static inline volatile bool waiting = false;   ///< written by the Console around its delay_us()
    static void init() { Parent::start(&only); }
    static void dispatch(const Event& e) { Parent::dispatch(e); }
    static Status only(const Event& e) {
        return match(
            e, [](Entry) { return Parent::handled(); }, [](Exit) { return Parent::handled(); },
            [](RateOutcome o) {
                stamp = watch();
                in_wait = waiting;
                last = o.result;
                answers = static_cast<uint8_t>(answers + 1u);
                return Parent::handled();
            });
    }
};

struct ConsoleEvent {
    uint8_t kind;
};
constexpr uint8_t console_rx = 0;

void console_banner();
void console_turn();

/// The lowest object: the UART's owner and the letters' runner.
struct Console {
    using Event = ConsoleEvent;
    static inline EventQueue<Event, 4, P> queue;
    static void init() {
        console_banner();
        bench.prompt();
    }
    static void dispatch(const Event& e) {
        if (e.kind == console_rx) {
            console_turn();
        }
    }
};

using K = Rubato<P, Pm, Asker, Console>;

bool clock_ok = false;
bool tick_ok = false;
bool watch_ok = false;

/// The round Watch's compare posts, and the timer at that compare.
volatile uint8_t edge_to = 0;
volatile uint16_t edge_stamp = 0;
volatile bool edge_fired = false;

/// Watch's compare: the edge disarmed, the timer read, the round posted to
/// the manager, which runs as this handler returns, over the Console's wait.
[[gnu::always_inline]] inline void on_edge() {
    edge_stamp = watch();
    Watch::interrupts(Watch::compare_interrupt(0), false);
    Watch::clear_flags(Watch::compare_flag(0));
    edge_fired = true;
    (void)post<Pm>(RateRequested{SysClock::rate_hz(edge_to), reply_to<Asker, RateOutcome>()});
}

/// A round asked from the Console's dispatch: the post runs the manager and
/// then the Asker before it returns; the answer is awaited all the same, a
/// 100 ms budget at most.
RateResult ask(uint8_t to) {
    const uint8_t before = Asker::answers;
    if (!post<Pm>(RateRequested{SysClock::rate_hz(to), reply_to<Asker, RateOutcome>()})) {
        return RateResult::busy;
    }
    if (!wait_until<Ruler>([&] { return Asker::answers != before; }, 100'000u)) {
        return RateResult::busy;
    }
    return Asker::last;
}

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

// THE BOUNDS, DERIVED (util/test_cut_wait.hpp holds their shape).
//  - The wait begins with the tick's count between 20 and 300 us into its
//    millisecond and the round lands 100 us after it, so the count the
//    round's commit zeroes stands at 400 us or less and a few: a wait that
//    read the zeroed count as a restart at the compare would credit itself
//    the 600 us and more left of the period, above the 500 it still owed,
//    and end at once - `after` under round_extra / 8 counts.
//  - After the round, from the Asker's stamp: the 600 us whole at the rate
//    reached.
//  - round_extra, what runs between that stamp and the wait's return
//    besides them - the Asker's tail, the scheduler's way back into the
//    Console's dispatch, the interrupted turn, the restart, the last turn
//    and the return - the figure each suite names. No tick is in it: the
//    round's commit zeroes the count and what is left is 600 us.
//  - One oscillator feeds both rates and the timer: no tolerance.
constexpr uint32_t asked_us = 600u;
constexpr uint32_t lead_us = 100u;
constexpr uint32_t phase_lo_us = 20u;
constexpr uint32_t phase_hi_us = 300u;

constexpr CutWaitBounds bounds(uint8_t from, uint8_t to) {
    return {.asked_us = asked_us, .from_hz = SysClock::rate_hz(from), .to_hz = SysClock::rate_hz(to),
            .factor = SysClock::rate_hz(to) / 1'000'000u, .divider = watch_divider, .extra_cycles = round_extra,
            .fast_permille = 1'000u};
}

CutWait round_under_wait(uint8_t from, uint8_t to) {
    CutWait w{};
    console_drain();
    const bool at_from = ask(from) == RateResult::done && SysClock::rate_index() == from;
    console_drain();   // the round below must not wait for the console's line
    const uint32_t mhz = SysClock::rate_hz(from) / 1'000'000u;
    const uint32_t period = mhz * 1'000u;
    const bool phased = wait_until<Ruler>(
        [period, mhz] {
            // The count itself, its compare less what is left to it: cycles()
            // wraps at 2^32, no multiple of a period, so its remainder drifts.
            const uint32_t at_count = period - 1u - Ticker::cycles_to_tick();
            return at_count >= phase_lo_us * mhz && at_count <= phase_hi_us * mhz;
        },
        10'000u);
    edge_to = to;
    edge_fired = false;
    const uint8_t before_answers = Asker::answers;
    Asker::waiting = true;
    const uint16_t t0 = watch();
    (void)Watch::set_compare(0, static_cast<uint16_t>(t0 + lead_us * mhz / watch_divider));
    Watch::clear_flags(Watch::compare_flag(0));
    Watch::interrupts(Watch::compare_interrupt(0), true);
    w.served = delay_us(clock, asked_us);
    const uint16_t t1 = watch();
    Asker::waiting = false;
    Watch::interrupts(Watch::compare_interrupt(0), false);
    w.before = static_cast<uint16_t>(edge_stamp - t0);
    w.after = static_cast<uint16_t>(t1 - Asker::stamp);
    w.inside = Asker::in_wait;
    w.staged = at_from && phased && edge_fired && Asker::answers != before_answers &&
               Asker::last == RateResult::done && SysClock::rate_index() == to;
    return w;
}

void ta_round_under_wait() {
    const CutWait slower = round_under_wait(r_fast, r_slow);
    const CutWait faster = round_under_wait(r_slow, r_fast);
    console_drain();
    (void)ask(r_fast);
    constexpr CutWaitBounds down = bounds(r_fast, r_slow);
    constexpr CutWaitBounds up = bounds(r_slow, r_fast);
    print_cut_wait<Serial>("a round", slower, down);
    print_cut_wait<Serial>("a round", faster, up);
    bench.verdict("each round staged inside the wait: the compare posted it, the manager preempted the wait and "
                  "switched, done, at the rate asked",
                  cut_staged(slower) && cut_staged(faster));
    bench.verdict("a round to a slower clock: delay_us(600) lasted at least 600 us", cut_never_early(slower, down));
    bench.verdict("a round to a FASTER clock: delay_us(600) lasted at least 600 us", cut_never_early(faster, up));
    bench.verdict("after each round the wait started again in full, 600 us of the new rate's cycles, once",
                  cut_started_again(slower, down) && cut_started_again(faster, up));
}

void console_banner() {
    print(serial, crlf, "boot: clk=", clock_ok ? "up" : "FAILED", " ", SysClock::hz(), " Hz tick=",
          tick_ok ? "STK" : "FAILED", " watch=", watch_ok ? "TIM2" : "FAILED", crlf);
    print(serial, "a clock round under a wait, preempting it, on ", device::part_name, crlf);
    bench.menu();
}

void console_turn() {
    uint8_t c = 0;
    while (Serial::read_byte(c)) {
        if (c == '\r' || c == '\n') {
            continue;
        }
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            console_banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
