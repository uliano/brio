// clock_ladder_stm32 - the body of an STM32's clock_ladder.cpp: the commands,
// the states they hold and the loop. See README.md for the experiment. What
// each command does is in experiments/energy/stm32h5/clock_ladder.cpp, which
// is whole by itself and does not include this.
//
// NOT A HEADER OF ITS OWN: a target's file includes brio, opens an anonymous
// namespace with the names below, and then includes this, once. After it the
// file binds its three vectors to on_console_interrupt(), Ticker::tick() and
// on_period().
//
//   SysClock, Serial, P, Pm, Site, Stop   the clock with its pack of rates,
//                        the console, the platform, the rate manager, the
//                        timed sleep site and its plain half
//   clock, serial, console_baud, full_hz, mega, wake_hz, periods_per_second
//   board_name, rates_refusal             two texts
//   shallow_stop, deep_stop               the numbers STOP takes
//   sleep_clocks(bool)   the clocks of what is not the core, on in Sleep
//   cycles_init(), cycles_of(f)           a ruler for one round
//   boot_after_standby() the flag read, then cleared
//   wake_every(counts), wake_isr()        the RTC's wake-up timer, an interrupt
//                        every `counts` of wake_hz, and its flag cleared
//   enter_standby()      returns only when the entry is refused
//   debug_in_stop()      a probe keeps the clocks on in a Stop

namespace {

// ---- the work ---------------------------------------------------------------

uint8_t work_buf[1024];
volatile uint16_t work_sink;   // keeps the rounds from being optimized away

/// One round: the CRC-16 of 1024 bytes of SRAM. The unit of every load.
[[gnu::noinline]] void work_round() { work_sink = brio::crc16(work_buf, sizeof(work_buf)); }

void work(uint32_t rounds) {
    for (uint32_t i = 0; i < rounds; ++i) {
        work_round();
    }
}

// ---- the period -------------------------------------------------------------

volatile uint32_t edges;   // written by the RTC's vector alone
uint32_t wakes;            // the WFIs left since the run began

bool start_periods() {
    return wake_every(wake_hz / periods_per_second);
}

/// Asleep in whatever mode is armed until the period after `seen` begins.
/// The test is made with interrupts masked, so an edge between it and the
/// WFI wakes the WFI instead of being slept through.
void idle_past(uint32_t seen) {
    for (;;) {
        brio::disable_interrupts();
        if (edges != seen) {
            brio::enable_interrupts();
            return;
        }
        P::idle();   // returns with interrupts enabled
        ++wakes;
    }
}

void stop_past(uint32_t seen, brio::SleepDepth depth) {
    (void)Stop::arm(depth);
    idle_past(seen);
    Stop::disarm();   // the rate in force put back, the tick running again
}

// ---- the clock --------------------------------------------------------------

struct Rate : brio::Fsm<Rate, brio::RateOutcome> {
    static inline brio::EventQueue<Event, 2, P> queue;
    static inline uint8_t answers = 0;
    static inline brio::RateResult last = brio::RateResult::busy;
    static void init() { start(&only); }
    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return handled(); },
            [](brio::Exit) { return handled(); },
            [](brio::RateOutcome o) {
                last = o.result;
                answers = static_cast<uint8_t>(answers + 1u);
                return handled();
            });
    }
};

void serve_once();   // one turn of the program's loop (main(), below)

/// A clock round, waited for: the request to the manager, then the loop
/// served until it answers, half a second at most. Called from the loop
/// itself, never from a dispatch. False when the round did not switch.
bool switch_rate(uint32_t hz) {
    if (SysClock::hz() == hz) {
        return true;
    }
    const uint8_t before = Rate::answers;
    if (!brio::post<Pm>(brio::RateRequested{hz, brio::reply_to<Rate, brio::RateOutcome>()})) {
        return false;
    }
    const uint32_t t0 = brio::Ticker::ticks();
    while (Rate::answers == before && brio::Ticker::ticks() - t0 < 500u) {
        serve_once();
    }
    return Rate::answers != before && Rate::last == brio::RateResult::done;
}

// ---- the runs ---------------------------------------------------------------

enum class Run : uint8_t { none, active, sleep, stop, standby, duty };

struct Request {
    Run run = Run::none;
    brio::SleepDepth depth = brio::SleepDepth::deep;
    uint32_t light_hz = full_hz;
    uint32_t heavy_hz = full_hz;
    uint32_t rest_hz = 0;   // 0: a Stop
    uint32_t light = 0;
    uint32_t heavy = 0;
    uint32_t every = 0;
    uint32_t seconds = 0;
};
Request pending;

struct Tally {
    uint32_t rounds = 0;
    uint32_t periods = 0;
    uint32_t late = 0;
    uint32_t refused = 0;
};

void run_active(uint32_t span, Tally& t) {
    const uint32_t first = edges;
    while (edges - first < span) {
        work_round();
        ++t.rounds;
    }
    t.periods = edges - first;
}

void run_sleep(uint32_t span, Tally& t) {
    for (; t.periods < span; ++t.periods) {
        idle_past(edges);
    }
}

/// One Stop for the whole time: the wake-up timer set to its end.
bool run_stop(const Request& r, Tally& t) {
    if (!wake_every(r.seconds * wake_hz)) {
        return false;
    }
    const uint32_t seen = edges;
    stop_past(seen, r.depth);
    t.periods = edges - seen;
    return start_periods();
}

/// No return when the Standby is taken: its wake is a boot.
bool run_standby(const Request& r) {
    if (!wake_every(r.seconds * wake_hz)) {
        return false;
    }
    brio::Ticker::pause();        // a tick pended before the mask would refuse the entry
    brio::disable_interrupts();
    enter_standby();
    brio::enable_interrupts();
    brio::Ticker::resume();
    (void)start_periods();
    return false;
}

void run_duty(const Request& r, uint32_t span, Tally& t) {
    idle_past(edges);   // in step with a period's edge
    uint32_t now = edges;
    uint32_t to_heavy = r.every;
    while (t.periods < span) {
        const bool heavy = to_heavy == 1u;
        to_heavy = heavy ? r.every : to_heavy - (to_heavy != 0u ? 1u : 0u);
        if (!switch_rate(heavy ? r.heavy_hz : r.light_hz)) {
            ++t.refused;
        }
        const uint32_t rounds = heavy ? r.heavy : r.light;
        work(rounds);
        t.rounds += rounds;
        ++t.periods;
        if (edges != now) {
            ++t.late;
            now = edges;
            continue;
        }
        if (r.rest_hz == 0u) {
            stop_past(now, brio::SleepDepth::deep);
        } else {
            if (!switch_rate(r.rest_hz)) {
                ++t.refused;
            }
            idle_past(now);
        }
        now = now + 1u;
        if (edges != now) {   // the rest itself outlived a period
            ++t.late;
            now = edges;
        }
    }
}

/// The run a command left: from the loop, between dispatches, because its
/// rate switches wait for the manager's rounds.
void run_pending() {
    const Request r = pending;
    pending.run = Run::none;
    while (!Serial::tx_idle()) {   // the acknowledgement off the wire first
    }
    Tally t{};
    wakes = 0;
    const uint32_t span = r.seconds * periods_per_second;
    bool ok = switch_rate(r.light_hz);
    if (ok) {
        switch (r.run) {
        case Run::active: run_active(span, t); break;
        case Run::sleep: run_sleep(span, t); break;
        case Run::stop: ok = run_stop(r, t); break;
        case Run::standby: ok = run_standby(r); break;
        case Run::duty: run_duty(r, span, t); break;
        case Run::none: break;
        }
    }
    ok = switch_rate(full_hz) && ok;
    brio::print(serial, "done: rounds=", t.rounds, " periods=", t.periods, " late=", t.late,
                " refused=", t.refused, " wakes=", wakes, ok ? "" : " FAILED", brio::crlf, "> ");
}

// ---- the console ------------------------------------------------------------

struct Console : brio::Fsm<Console, brio::LineReceived> {
    static inline brio::EventQueue<Event, 2, P> queue;

    using Parser = brio::ConsoleCommandParser<8>;
    using Router = brio::CommandRouter<Serial, 8>;
    using Cmd = Router::CommandType;

    static void init() { start(&running); }

    static Status running(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return handled(); },
            [](brio::LineReceived l) {
                handle_line(l.line.get());
                return handled();
            },
            [](auto) { return unhandled(); });
    }

private:
    static void handle_line(char* line) {
        Cmd cmd;
        if (Parser::parse(line, cmd) && !Router::dispatch(cmd, routes, route_count, serial)) {
            brio::print(serial, "unknown command (try HELP)", brio::crlf);
        }
        if (pending.run == Run::none) {
            brio::print(serial, "> ");   // a run prints its own when it is done
        }
    }

    /// Argument `i` as a decimal number, `fallback` where it is missing
    /// or not one.
    static uint32_t number(const Cmd& cmd, uint8_t i, uint32_t fallback) {
        if (cmd.argument_count <= i || *cmd.arguments[i] == '\0') {
            return fallback;
        }
        uint32_t v = 0;
        for (const char* p = cmd.arguments[i]; *p != '\0'; ++p) {
            if (*p < '0' || *p > '9' || v > 100'000u) {
                return fallback;
            }
            v = v * 10u + static_cast<uint32_t>(*p - '0');
        }
        return v;
    }

    static void take(Serial s, const Request& r) {
        if (!SysClock::can_run_at(r.light_hz) || !SysClock::can_run_at(r.heavy_hz) ||
            (r.rest_hz != 0u && !SysClock::can_run_at(r.rest_hz))) {
            brio::print(s, rates_refusal, brio::crlf);
            return;
        }
        if (r.seconds == 0u || r.seconds > 30u) {   // 32 s is the wake-up timer's reach
            brio::print(s, "refused: 1 to 30 seconds", brio::crlf);
            return;
        }
        brio::print(s, "holding ", r.seconds, " s", brio::crlf);
        pending = r;
    }

    static uint32_t mhz(const Cmd& c, uint8_t i, uint32_t fallback) {
        const uint32_t v = number(c, i, fallback);
        return v > 1000u ? 1u : v * mega;   // 1 Hz: no rate, refused by take()
    }

    static void cmd_run(const Cmd& c, Serial s) {
        take(s, {.run = Run::active, .light_hz = mhz(c, 0, full_hz / mega), .seconds = number(c, 1, 12)});
    }
    static void cmd_sleep(const Cmd& c, Serial s) {
        take(s, {.run = Run::sleep, .light_hz = mhz(c, 0, full_hz / mega), .seconds = number(c, 1, 12)});
    }
    static void cmd_stop(const Cmd& c, Serial s) {
        take(s, {.run = Run::stop,
                 .depth = number(c, 0, deep_stop) == shallow_stop ? brio::SleepDepth::standby : brio::SleepDepth::deep,
                 .seconds = number(c, 1, 12)});
    }
    static void cmd_standby(const Cmd& c, Serial s) {
        take(s, {.run = Run::standby, .seconds = number(c, 0, 12)});
    }
    static void cmd_duty(const Cmd& c, Serial s) {
        if (c.argument_count < 6u) {
            brio::print(s, "refused: six numbers at least", brio::crlf);
            return;
        }
        take(s, {.run = Run::duty, .light_hz = mhz(c, 0, 0), .heavy_hz = mhz(c, 1, 0),
                 .rest_hz = mhz(c, 2, 0), .light = number(c, 3, 0), .heavy = number(c, 4, 0),
                 .every = number(c, 5, 0), .seconds = number(c, 6, 12)});
    }
    /// The low-power enables say which clocks stay on in Sleep; they change
    /// nothing in Run. Written here and not by a driver: this measures an
    /// offer of the silicon brio does not take.
    static void cmd_gate(const Cmd& c, Serial s) {
        const bool gated = number(c, 0, 0) != 0u;
        sleep_clocks(!gated);
        brio::print(s, "gate=", gated ? 1u : 0u, brio::crlf);
    }
    /// The cycles one round takes at the boot rate, the cache warm.
    static void cmd_round(const Cmd&, Serial s) {
        work(2);
        const uint32_t cycles = cycles_of(work_round);
        brio::print(s, "round=", cycles, " cycles at ", SysClock::hz(), brio::crlf);
    }
    static void cmd_help(const Cmd&, Serial s) {
        brio::print(s, "RUN [mhz] [s] | SLEEP [mhz] [s] | STOP [n] [s] | STANDBY [s] | ROUND | GATE <0|1>",
                    brio::crlf,
                    "DUTY <light_mhz> <heavy_mhz> <rest_mhz, 0 Stop> <light> <heavy> <every> [s]",
                    brio::crlf);
    }

    static constexpr Router::Route routes[] = {
        {"HELP", cmd_help}, {"RUN", cmd_run},         {"SLEEP", cmd_sleep}, {"STOP", cmd_stop},
        {"DUTY", cmd_duty}, {"STANDBY", cmd_standby}, {"ROUND", cmd_round},
        {"GATE", cmd_gate},
    };
    static constexpr uint8_t route_count = sizeof(routes) / sizeof(routes[0]);
};

using SerialLines = brio::LineReader<Serial, P, Console, 80>;
using K = brio::Tenuto<P, Console, SerialLines, Rate, Pm>;

void serve_once() {
    const uint32_t seen = brio::TimeEvents<P>::process();
    if (!K::step()) {
        K::idle_if_empty(seen);
    }
}

/// The console's vector, whole.
[[gnu::always_inline]] inline void on_console_interrupt() {
    if (Serial::isr()) {
        brio::post<SerialLines>(brio::RxActivity{});
    }
}

/// The RTC's vector, whole: a period has begun.
[[gnu::always_inline]] inline void on_period() {
    wake_isr();
    edges = edges + 1u;
}

}  // namespace

int main() {
    const bool from_standby = boot_after_standby();
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, console_baud);
    const bool tick_ok = brio::Ticker::init(clock);
    const bool rtc_ok = Site::init() && start_periods();
    cycles_init();
    for (uint32_t i = 0; i < sizeof(work_buf); ++i) {
        work_buf[i] = static_cast<uint8_t>(i * 37u + 11u);
    }
    brio::enable_interrupts();
    if (serial_ok) {
        brio::print(serial, brio::crlf, "clock_ladder on ", board_name, ": clock ",
                    clock_ok ? "ok" : "FAILED", ", tick ", tick_ok ? "ok" : "FAILED", ", rtc ",
                    rtc_ok ? "ok" : "FAILED", ", debug in Stop ",
                    debug_in_stop() ? "ON, A STOP IS NOT MEASURABLE" : "off",
                    from_standby ? ", from Standby" : "", brio::crlf, "> ");
    }

    // Tenuto::run()'s loop with one step more: a run the console took is
    // served here, between dispatches (run_pending(), above).
    K::init_all();
    for (;;) {
        if (pending.run != Run::none) {
            run_pending();
            continue;
        }
        serve_once();
    }
}
