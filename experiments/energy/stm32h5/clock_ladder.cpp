// clock_ladder - the supply current of an STM32H562 against its clock,
// the chip alone on its board and fed by a source-measure unit (see
// ../README.md for the experiment this belongs to; ../ladder_smu.py is the
// host's half, which sends the commands and reads the current).
//
// Each command holds ONE state for a number of seconds with the console
// silent, so the meter reads that state and nothing else, then prints what
// the program did meanwhile (the work it got through, the periods it
// missed): the current is the meter's, the work is the program's.
//
// STEADY STATES:
//   RUN [mhz] [s]      CRC-16 rounds without a pause
//   SLEEP [mhz] [s]    the kernel's own idle, woken by each 1 ms tick
//   STOP [3|5] [s]     one Stop for the whole time, at SVOS3 with the flash
//                      in normal mode or at SVOS5 with it in low power
//   STANDBY [s]        one Standby; the wake is a boot, and the banner the
//                      answer. The chip takes a few microamperes: what the
//                      meter reads is the board's own share
//   GATE <0|1|2|3>     what else stops in Sleep, until the next GATE or a
//                      reset. 0: nothing, the reset state and brio's
//                      default. 1: the clocks of the flash, the SRAMs, the
//                      buses and every peripheral but APB2's (the console).
//                      2 and 3: Rcc::sleep_gate()'s two choices, the flash
//                      alone, the flash and the SRAMs
//
// THE SAME WORK EVERY 125 ms - the question itself:
//   DUTY <light_mhz> <heavy_mhz> <rest_mhz> <light> <heavy> <every> [s]
//     `light` rounds a period at light_mhz, and in one period of `every`
//     (0: in none) `heavy` rounds at heavy_mhz instead; then, until the next
//     period, a Stop at SVOS5 (rest_mhz 0) or Sleep at rest_mhz. One command
//     states every strategy: a fixed clock is one rate named three times,
//     or twice with a Stop. A period whose work is not over when the next
//     begins is counted as late: that strategy does not qualify.
//
// HELD CONSTANT, so the differences are the clock's: the period is the
// RTC's wake-up timer on the LSE crystal in every state, so a strategy that
// stops the core keeps the same time as one that does not; the 1 ms tick
// runs in Run and Sleep and is paused in a Stop, as the sleep sites of brio
// do; the instruction cache is on; every pad but the console's and the debug
// port's stays in the analog mode it has out of reset.
//
// The rates, over the regulator's four Run scales (RunScales::four,
// docs/stm32h5/clock.md): 250 and 202 MHz at VOS0, 200 and 152 at VOS1, 150
// and 102 at VOS2, 100 and below at VOS3. The pairs a step apart (202 and
// 200, 152 and 150, 102 and 100) do the same work a second within 2 % at two
// voltages: what a scale is worth, read directly. A silicon revision that
// may not run at VOS1 or VOS2 (ES0565 2.2.18) refuses those four rates, and
// the run says FAILED.
//
// build: boards = h562rg,h562vg
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/rtc.hpp"
#include "stm32h5/sleep.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/crc.hpp"
#include "util/line_reader.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"

namespace {

template <uint32_t hz>
using Pll = brio::Clock<brio::ClockSource::pll_hse, hz, board::hse_hz>;

template <uint32_t hz>
using PllFour = brio::FourScaleClock<brio::ClockSource::pll_hse, hz, board::hse_hz>;

/// The console's two wires cross between the probe and the board's header,
/// the probe's output on PA10. A hand-made lead that joins them straight,
/// as one with no 3.3 V wire may, is served by the USART exchanging its two
/// pads: true for such a lead, and nothing else changes.
constexpr bool console_lead_straight = false;

using Serial = brio::Uart<board::console_usart,
                          brio::UartPins{.tx = board::console_tx, .rx = board::console_rx}, 64, 256,
                          brio::NoDmaEngine, brio::NoDmaEngine,
                          brio::UartOptions{.swap = console_lead_straight}>;
using SysClock = brio::DynamicClock<
    brio::Rates<board::Clock, PllFour<202'000'000>, PllFour<200'000'000>, PllFour<152'000'000>,
                PllFour<150'000'000>, PllFour<102'000'000>, Pll<100'000'000>, Pll<60'000'000>,
                brio::Clock<brio::ClockSource::hsi, 32'000'000>, Pll<25'000'000>,
                brio::Clock<brio::ClockSource::hse, 8'000'000, board::hse_hz>,
                brio::Clock<brio::ClockSource::csi, 4'000'000>>,
    brio::Ticker, Serial>;
using P = brio::Managed<brio::Stm32h5Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
using Site = brio::Stm32h5TimedSleepSite<P, SysClock>;   // its init() sets the RTC up
using Stop = Site::Plain;                                // and its plain half stops the chip

constexpr SysClock clock;
constexpr Serial serial;
constexpr uint32_t console_baud = 115200;
constexpr uint32_t full_hz = board::Clock::hz;
constexpr uint32_t mega = 1'000'000u;
constexpr uint32_t wake_hz = 2048u;         // the LSE over 16, the wake-up timer's clock
constexpr uint32_t periods_per_second = 8u;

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
    return brio::Rtc::set_wakeup(brio::RtcWakeupClock::div16, wake_hz / periods_per_second - 1u);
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
    if (!brio::Rtc::set_wakeup(brio::RtcWakeupClock::div16, r.seconds * wake_hz - 1u)) {
        return false;
    }
    const uint32_t seen = edges;
    stop_past(seen, r.depth);
    t.periods = edges - seen;
    return start_periods();
}

/// No return when the Standby is taken: its wake is a boot.
bool run_standby(const Request& r) {
    if (!brio::Rtc::set_wakeup(brio::RtcWakeupClock::div16, r.seconds * wake_hz - 1u)) {
        return false;
    }
    brio::Ticker::pause();        // a tick pended before the mask would refuse the entry
    brio::disable_interrupts();
    brio::Pwr::enter(brio::PwrMode::standby);
    (void)brio::Pwr::arm(brio::PwrMode::sleep);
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
            brio::print(s, "refused: the rates are 250, 202, 200, 152, 150, 102, 100, 60, 32, 25, 8 and 4 MHz", brio::crlf);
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
        take(s, {.run = Run::active, .light_hz = mhz(c, 0, 250), .seconds = number(c, 1, 12)});
    }
    static void cmd_sleep(const Cmd& c, Serial s) {
        take(s, {.run = Run::sleep, .light_hz = mhz(c, 0, 250), .seconds = number(c, 1, 12)});
    }
    static void cmd_stop(const Cmd& c, Serial s) {
        take(s, {.run = Run::stop,
                 .depth = number(c, 0, 5) == 3u ? brio::SleepDepth::standby : brio::SleepDepth::deep,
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
    /// nothing in Run. Written here and not by a driver: brio's
    /// Rcc::sleep_gate() offers the memories' alone, and this clears the
    /// peripherals' too.
    static void cmd_gate(const Cmd& c, Serial s) {
        const uint32_t choice = number(c, 0, 0);
        const uint32_t on = choice != 1u ? 0xffff'ffffu : 0u;   // all ones out of reset
        RCC->AHB1LPENR = on;
        RCC->AHB2LPENR = on;
        RCC->AHB4LPENR = on;
        RCC->APB1LLPENR = on;
        RCC->APB1HLPENR = on;
        RCC->APB3LPENR = on;
        if (choice == 2u || choice == 3u) {
            brio::Rcc::sleep_gate(choice == 2u ? brio::SleepGate::flash : brio::SleepGate::memories);
        }
        brio::print(s, "gate=", choice <= 3u ? choice : 0u, brio::crlf);
    }
    /// The cycles one round takes at the boot rate, the cache warm.
    static void cmd_round(const Cmd&, Serial s) {
        work(2);
        brio::disable_interrupts();
        const uint32_t t0 = brio::CycleCounter::now();
        work_round();
        const uint32_t cycles = brio::CycleCounter::now() - t0;
        brio::enable_interrupts();
        brio::print(s, "round=", cycles, " cycles at ", SysClock::hz(), brio::crlf);
    }
    static void cmd_help(const Cmd&, Serial s) {
        brio::print(s, "RUN [mhz] [s] | SLEEP [mhz] [s] | STOP [3|5] [s] | STANDBY [s] | ROUND | GATE <0|1|2|3>",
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

}  // namespace

extern "C" void USART1_IRQHandler() {
    if (Serial::isr()) {
        brio::post<SerialLines>(brio::RxActivity{});
    }
}
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void RTC_IRQHandler() {
    (void)brio::Rtc::isr();
    edges = edges + 1u;
}

int main() {
    const bool from_standby = brio::Pwr::standby_flag();
    brio::Pwr::clear_mode_flags();
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, console_baud);
    const bool tick_ok = brio::Ticker::init(clock);
    const bool rtc_ok = Site::init() && start_periods();
    (void)brio::CycleCounter::init();
    for (uint32_t i = 0; i < sizeof(work_buf); ++i) {
        work_buf[i] = static_cast<uint8_t>(i * 37u + 11u);
    }
    brio::enable_interrupts();
    if (serial_ok) {
        brio::print(serial, brio::crlf, "clock_ladder on ", board::type.data(), ": clock ",
                    clock_ok ? "ok" : "FAILED", ", tick ", tick_ok ? "ok" : "FAILED", ", rtc ",
                    rtc_ok ? "ok" : "FAILED", ", debug in Stop ",
                    brio::Pwr::debug_in_stop() ? "ON, A STOP IS NOT MEASURABLE" : "off",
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
