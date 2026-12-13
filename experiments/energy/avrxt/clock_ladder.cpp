// clock_ladder - the supply current of an AVR against its clock, read
// with nothing but an ammeter (see ../README.md for the experiment
// this belongs to; the SAM instrument is not needed here).
//
// Each command holds ONE state for a number of seconds with the console
// silent, so a meter in the VDD shunt position reads a steady figure,
// then prints what the program did meanwhile (the work it got through,
// the periods it missed): the current is the meter's, the work is the
// program's, and the energy per unit of work is their quotient.
//
// STEADY STATES - the ladder:
//   ACTIVE [hz] [s]    CRC-16 rounds without a pause at CLK_PER = hz
//   IDLE [hz] [s]      IDLE sleep at hz, woken by each tick (1024 Hz)
//   STANDBY [osc] [s]  STANDBY, one wake a second; osc 1 keeps OSCHF
//                      running unrequested (its RUNSTDBY, what
//                      Clock::init() sets), osc 0 lets it stop
//   PDOWN [s]          POWER-DOWN, one wake a second
//
// THE SAME WORK EVERY 125 ms, PACED FIVE WAYS - the question itself:
//   DUTY <strategy> [rounds] [low_hz] [s]
//     0  full rate, then STANDBY until the next period
//     1  full rate, then IDLE at the full rate
//     2  full rate, then the clock down to low_hz and IDLE there, and up
//        again for the next period: the variable clock
//     3  low_hz throughout: the work, then IDLE
//     4  low_hz throughout: the work, then STANDBY
//   A period whose work is not over when the next begins is counted as
//   late: that strategy does not qualify at that load.
//
// HELD CONSTANT, so the differences are the clock's: the main clock is
// OSCHF, never the crystal, at 24 MHz on the AVR DB and at the fuse's
// 20 MHz on the AVR EA; every rate is that oscillator over the main
// prescaler (brio's DynamicClock moves nothing else, and the EA has no
// other way, DS40002443A 12.3.4.1.1), so OSCHF itself runs at one rate;
// every digital input buffer is off but the console's; in ACTIVE, IDLE
// and DUTY the 1024 Hz tick wakes the core in every strategy alike, and
// in STANDBY DUTY lets OSCHF stop between ticks.
//
// SUPPLY. The AVR DB's 24 MHz carries no supply condition over its 1.8
// to 5.5 V (DS40002247B 39.10.6): any voltage of a lithium cell will do. The
// AVR EA runs at 20 MHz only from 4.5 V, at 10 MHz from 2.7 V
// (DS40002443A 35.10.5): below 4.5 V its image is out of specification
// from the clock's init() on. On the DB, VDDIO2 is fed from the VDD side
// of the shunt, or the current of PORTC's pads escapes the meter.
//
// The console is at 9600 baud: the slowest rate here, 312500 Hz on the
// EA, still carries it (a USART needs CLK_PER >= 16 x baud).
//
// build: boards = ea48,db64
// build: monitor_speed = 9600

#include <avr/interrupt.h>
#include <stdint.h>
#include <variant>

#include "avrxt/clock.hpp"
#include "avrxt/pin.hpp"
#include "avrxt/platform.hpp"
#include "avrxt/rtc.hpp"
#include "avrxt/sleep.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/usart.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/crc.hpp"
#include "util/line_reader.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"

using Boot = brio::Clock<brio::ClockSource::internal,
                         brio::avr_die == brio::AvrDie::avr64ea ? 20'000'000 : 24'000'000>;
using Serial = brio::Uart<2, brio::Route::alt1>;   // PF4/PF5, the isolated bridge
using SysClock = brio::DynamicClock<Boot, Serial>;
constexpr SysClock clock;
using P = brio::Managed<brio::AvrPlatform, SysClock>;
constexpr Serial serial;
constexpr uint32_t console_baud = 9600;
constexpr uint32_t full_hz = SysClock::source_hz;
constexpr uint8_t period_ticks = 128;   // 125 ms of the 1024 Hz tick

namespace {

/// The pads only a 64-pin package has. A template, so that a port the
/// part lacks is never named on it.
template <uint8_t pins>
void quiet_pins_64(const brio::PinConfig& quiet) {
    if constexpr (pins == 64) {
        brio::Port<'B'>::configure_mask(0xC0, quiet);
        brio::Port<'E'>::configure_mask(0xF0, quiet);
        brio::Port<pins == 64 ? 'G' : 'A'>::configure_mask(0xFF, quiet);
    }
}

/// Every input buffer off (a floating CMOS input draws through both its
/// transistors) except the console pair PF4/PF5 and the reset pin PF6.
void quiet_pins() {
    constexpr brio::PinConfig quiet{.sense = brio::PinSense::input_disable};
    brio::Port<'A'>::configure_mask(0xFF, quiet);
    brio::Port<'B'>::configure_mask(0x3F, quiet);
    brio::Port<'C'>::configure_mask(0xFF, quiet);
    brio::Port<'D'>::configure_mask(0xFF, quiet);
    brio::Port<'E'>::configure_mask(0x0F, quiet);
    brio::Port<'F'>::configure_mask(0x0F, quiet);
    quiet_pins_64<brio::package_pins>(quiet);
}

// ---- the work ---------------------------------------------------------------

uint8_t work_buf[64];
volatile uint16_t work_sink;   // keeps the rounds from being optimized away

/// One round: the CRC-16 of 64 bytes. The unit every figure is per.
void work_round() { work_sink = brio::crc16(work_buf, sizeof(work_buf)); }

// ---- the clock --------------------------------------------------------------

using Pm = brio::RateManager<P>;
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
/// served until it answers, 500 ticks at most. Called from the loop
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

enum class Run : uint8_t { none, active, idle, standby, power_down, duty };

struct Request {
    Run run = Run::none;
    uint8_t strategy = 0;
    bool keep_osc = false;
    uint16_t rounds = 0;
    uint32_t hz = full_hz;
    uint16_t seconds = 0;
};
Request pending;

struct Tally {
    uint32_t rounds = 0;
    uint16_t periods = 0;
    uint16_t late = 0;
    uint16_t refused = 0;
    uint32_t ticks = 0;
};

void run_active(uint32_t ticks, Tally& t) {
    const uint32_t t0 = brio::Ticker::ticks();
    while (brio::Ticker::ticks() - t0 < ticks) {
        work_round();
        ++t.rounds;
    }
    t.ticks = brio::Ticker::ticks() - t0;
}

void run_idle(uint32_t ticks, Tally& t) {
    const uint32_t t0 = brio::Ticker::ticks();
    while (brio::Ticker::ticks() - t0 < ticks) {
        brio::Sleep::enter(brio::SleepMode::idle);
    }
    t.ticks = brio::Ticker::ticks() - t0;
}

/// A deep mode with the PIT slowed to one interrupt a second, the tick's
/// own period put back after: kernel time stands still meanwhile, and no
/// time event is armed in this program.
void run_deep(brio::SleepMode mode, uint16_t seconds, Tally& t) {
    brio::Pit::period(brio::PitPeriod::cyc32768);
    for (uint16_t i = 0; i <= seconds; ++i) {   // the first wake's phase is unknown: one more
        brio::Sleep::enter(mode);
        ++t.periods;
    }
    brio::Pit::period(brio::PitPeriod::cyc32);
}

void run_duty(const Request& r, uint32_t ticks, Tally& t) {
    const bool paced = r.strategy == 2u;
    const brio::SleepMode rest = (r.strategy == 0u || r.strategy == 4u)
                                     ? brio::SleepMode::standby
                                     : brio::SleepMode::idle;
    const uint32_t t0 = brio::Ticker::ticks();
    uint32_t next = t0;
    while (brio::Ticker::ticks() - t0 < ticks) {
        next += period_ticks;
        if (paced && !switch_rate(full_hz)) {
            ++t.refused;
        }
        for (uint16_t i = 0; i < r.rounds; ++i) {
            work_round();
        }
        t.rounds += r.rounds;
        ++t.periods;
        if (paced && !switch_rate(r.hz)) {
            ++t.refused;
        }
        if (static_cast<int32_t>(brio::Ticker::ticks() - next) >= 0) {
            ++t.late;
            next = brio::Ticker::ticks();
            continue;
        }
        while (static_cast<int32_t>(brio::Ticker::ticks() - next) < 0) {
            brio::Sleep::enter(rest);
        }
    }
    t.ticks = brio::Ticker::ticks() - t0;
}

/// The run a command left: from the loop, between dispatches, because its
/// rate switches wait for the manager's rounds.
void run_pending() {
    const Request r = pending;
    pending.run = Run::none;
    while (!Serial::tx_idle()) {   // the acknowledgement off the wire first
    }
    Tally t{};
    const uint32_t ticks = static_cast<uint32_t>(r.seconds) * brio::Ticker::ticks_per_second;
    const bool low_throughout =
        r.run == Run::active || r.run == Run::idle || (r.run == Run::duty && r.strategy >= 3u);
    bool ok = !low_throughout || switch_rate(r.hz);
    brio::Oschf::run_standby(r.run == Run::standby && r.keep_osc);
    if (ok) {
        switch (r.run) {
        case Run::active: run_active(ticks, t); break;
        case Run::idle: run_idle(ticks, t); break;
        case Run::standby: run_deep(brio::SleepMode::standby, r.seconds, t); break;
        case Run::power_down: run_deep(brio::SleepMode::power_down, r.seconds, t); break;
        case Run::duty: run_duty(r, ticks, t); break;
        case Run::none: break;
        }
    }
    brio::Oschf::run_standby(true);
    ok = switch_rate(full_hz) && ok;
    brio::print(serial, "done: rounds=", t.rounds, " ticks=", t.ticks, " periods=", t.periods,
                " late=", t.late, " refused=", t.refused, ok ? "" : " RATE NOT REACHED",
                brio::crlf, "> ");
}

// ---- the console ------------------------------------------------------------

struct Console : brio::Fsm<Console, brio::LineReceived> {
    static inline brio::EventQueue<Event, 2, P> queue;

    using Parser = brio::ConsoleCommandParser<5>;
    using Router = brio::CommandRouter<Serial, 5>;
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
            if (*p < '0' || *p > '9') {
                return fallback;
            }
            v = v * 10u + static_cast<uint32_t>(*p - '0');
        }
        return v;
    }

    static void take(Serial s, const Request& r) {
        if (!SysClock::can_run_at(r.hz) || !Serial::can_baud(r.hz, console_baud)) {
            brio::print(s, "refused: ", r.hz, " Hz is not a rate of this clock", brio::crlf);
            return;
        }
        if (r.seconds == 0u || r.seconds > 600u) {
            brio::print(s, "refused: 1 to 600 seconds", brio::crlf);
            return;
        }
        brio::print(s, "holding ", r.seconds, " s", brio::crlf);
        pending = r;
    }

    static uint16_t seconds(const Cmd& cmd, uint8_t i) {
        const uint32_t v = number(cmd, i, 15);
        return v > 601u ? uint16_t{601} : static_cast<uint16_t>(v);   // 601: refused by take()
    }

    static void cmd_active(const Cmd& c, Serial s) {
        take(s, {.run = Run::active, .hz = number(c, 0, full_hz), .seconds = seconds(c, 1)});
    }
    static void cmd_idle(const Cmd& c, Serial s) {
        take(s, {.run = Run::idle, .hz = number(c, 0, full_hz), .seconds = seconds(c, 1)});
    }
    static void cmd_standby(const Cmd& c, Serial s) {
        take(s, {.run = Run::standby, .keep_osc = number(c, 0, 0) != 0u, .seconds = seconds(c, 1)});
    }
    static void cmd_pdown(const Cmd& c, Serial s) {
        take(s, {.run = Run::power_down, .seconds = seconds(c, 0)});
    }
    static void cmd_duty(const Cmd& c, Serial s) {
        const uint32_t strategy = number(c, 0, 99);
        const uint32_t rounds = number(c, 1, 20);
        if (strategy > 4u || rounds > 2000u) {
            brio::print(s, "refused: strategy 0..4, rounds 0..2000", brio::crlf);
            return;
        }
        take(s, {.run = Run::duty, .strategy = static_cast<uint8_t>(strategy),
                 .rounds = static_cast<uint16_t>(rounds), .hz = number(c, 2, full_hz / 8u),
                 .seconds = seconds(c, 3)});
    }
    static void cmd_help(const Cmd&, Serial s) {
        brio::print(s, "ACTIVE [hz] [s] | IDLE [hz] [s] | STANDBY [osc] [s] | PDOWN [s]", brio::crlf,
                    "DUTY <strategy> [rounds] [low_hz] [s], every 125 ms:", brio::crlf,
                    " 0 full+standby 1 full+idle 2 variable 3 low+idle 4 low+standby", brio::crlf);
    }

    static constexpr Router::Route routes[] = {
        {"HELP", cmd_help},       {"ACTIVE", cmd_active}, {"IDLE", cmd_idle},
        {"STANDBY", cmd_standby}, {"PDOWN", cmd_pdown},   {"DUTY", cmd_duty},
    };
    static constexpr uint8_t route_count = sizeof(routes) / sizeof(routes[0]);
};

using SerialLines = brio::LineReader<Serial, P, Console, 48>;
using K = brio::Tenuto<P, Console, SerialLines, Rate, Pm>;

void serve_once() {
    const uint32_t seen = brio::TimeEvents<P>::process();
    if (!K::step()) {
        K::idle_if_empty(seen);
    }
}

}  // namespace

ISR(RTC_PIT_vect) { brio::Ticker::pit(); }
ISR(USART2_RXC_vect) {
    if (Serial::rxc()) {
        brio::post<SerialLines>(brio::RxActivity{});
    }
}
ISR(USART2_DRE_vect) { Serial::dre(); }

int main() {
    quiet_pins();
    const bool fuse_ok = SysClock::init();
    Serial::init(clock, console_baud);
    brio::Ticker::init(brio::RtcSource::osc32k);
    for (uint8_t i = 0; i < sizeof(work_buf); ++i) {
        work_buf[i] = static_cast<uint8_t>(i * 37u + 11u);
    }
    sei();
    brio::print(serial, brio::crlf, "clock_ladder (OSCHF ", SysClock::hz(), " Hz",
                fuse_ok ? "" : ", CLOCK INIT FAILED", "), type HELP", brio::crlf, "> ");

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
