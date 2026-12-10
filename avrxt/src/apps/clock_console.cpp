// clock_console - the console app on a RUNTIME-VARIABLE clock: the
// bench test of brio::DynamicClock. Type CLOCK <div> and CLK_PER changes
// under the running program; if the console keeps talking, the switch
// did its job (Serial let its reply out at the old rate, then took a new
// BAUD after the switch), and if UPTIME keeps counting true
// seconds the kernel timebase (RTC/PIT, time events) did not even
// notice.
//
//   SysClock = DynamicClock<Boot, Serial>: Boot is the static 24 MHz
//   crystal configuration; Serial is the one clocked user here (a Twi
//   or Spi engine would be listed too). The platform type declares the
//   clock (util/power.hpp's Managed), so its one switch is the
//   power manager's clock round: CLOCK posts a RateRequested, and the
//   round asks the users, reprograms the main prescaler once the console
//   is quiet, then tells them. The app speaks Hz; which prescaler
//   produces them is the clock's detail.
//
// build: boards = db48,db64
// build: monitor_speed = 115200
//
// Console @ 115200 (not 460800: the USART needs CLK_PER >= 16 x baud,
// so 115200 works down to 2 MHz; 460800 would stop at 8 MHz). CLOCK
// refuses a rate the clock cannot reach or the USART cannot follow.
//
// Commands: HELP | UPTIME | ERR | CLOCK [<hz>|<n>M|<n>k]
// CLOCK alone prints the current rate; CLOCK 4M, CLOCK 500k, CLOCK
// 24000000 switch. Reachable rates are 24 MHz / {1,2,4,6,8,10,12,16,
// 24,32,48,64}; the console needs >= 2 MHz at 115200 (see below).
//
// A rate change is a clock round, not a call: the reply is printed first
// (so it goes out at the old rate), the round waits for it to leave the
// wire and switches, and the console prints the outcome and the prompt
// when the manager answers. Bytes received during the switch may be
// garbled - type after the prompt comes back.
//
// The answer follows the bench's console protocol (cli/bench/console.py):
// the line is echoed on a line of its own right after the "> " prompt it
// arrived at, then comes the reply, then a fresh "> " alone on its line,
// so `brio run <board> $'HELP\n' --expect commands:` drives it.
//
// It drives no pad but the console's own TX (PF4): no LED, so PF2/PF3,
// the board's standard I2C bus, are never touched.

#include <avr/interrupt.h>
#include <stdint.h>
#include <variant>

#include "avrxt/clock.hpp"
#include "avrxt/platform.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/usart.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "util/line_reader.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"

// The clock, runtime regime: Boot names the source (24 MHz crystal on
// PA0/PA1, OSCHF fallback), DynamicClock lists the users to ask and tell on
// every change. Declared after Serial below - it must know the type.
using Boot = brio::Clock<brio::ClockSource::crystal, 24'000'000>;

namespace {

using Serial = brio::Uart<2, brio::Route::alt1>;  // rings 64/256 (defaults)
constexpr Serial serial;                          // tag for print(serial, ...)

using SysClock = brio::DynamicClock<Boot, Serial>;   // Serial asked and told at each switch
constexpr SysClock clock;
constexpr uint32_t baud = 115200;

/// The platform declares the clock: its one switch is the manager's round.
using P = brio::Managed<brio::AvrPlatform, SysClock>;
using Pm = brio::RateManager<P>;

// ---- the console: parses lines, replies ------------------------------------
struct Console : brio::Fsm<Console, brio::LineReceived, brio::RateOutcome> {
    static inline brio::EventQueue<Event, 2, P> queue;

    using Parser = brio::ConsoleCommandParser<4>;
    using Router = brio::CommandRouter<Serial, 4>;
    using Cmd = Router::CommandType;

    static void init() { start(&running); }

    static Status running(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return handled(); },
            [](brio::LineReceived l) {
                handle_line(l.line.get());
                return handled();
            },
            [](brio::RateOutcome o) {
                if (o.result == brio::RateResult::done) {
                    brio::print(serial, "now at ", SysClock::hz(), " Hz", brio::crlf);
                } else {
                    brio::print(serial, "not switched (", static_cast<uint8_t>(o.result),
                                "): the round did not end done", brio::crlf);
                }
                brio::print(serial, "> ");
                return handled();
            },
            [](auto) { return unhandled(); }
        );
    }

private:
    static void handle_line(char* line) {
        // The echo first: the parser cuts the line into its words in place.
        brio::print(serial, line, brio::crlf);
        Cmd cmd;
        prompt_later_ = false;
        if (Parser::parse(line, cmd)) {
            if (!Router::dispatch(cmd, routes, route_count, serial)) {
                brio::print(serial, "unknown command (try HELP)", brio::crlf);
            }
        }
        if (!prompt_later_) {
            brio::print(serial, "> ");   // a round prints its own, with its outcome
        }
    }
    static inline bool prompt_later_ = false;

    static void cmd_help(const Cmd&, Serial s) {
        brio::print(s, "commands: HELP | UPTIME | ERR | "
                       "CLOCK [<hz>|<n>M|<n>k]", brio::crlf);
    }

    // CLOCK: print the rate; CLOCK <rate>: switch CLK_PER to it. The
    // rate is Hz, or a number with M/k suffix (4M, 500k). The clock
    // itself decides whether it can reach it (source / a prescaler);
    // the app only checks the USART can keep the baud.
    static void cmd_clock(const Cmd& cmd, Serial s) {
        if (cmd.argument_count == 0) {
            brio::print(s, "CLK_PER = ", SysClock::hz(), " Hz", brio::crlf);
            return;
        }
        uint32_t next = 0;
        if (!parse_rate(cmd.arguments[0], next)) {
            brio::print(s, "usage: CLOCK [<hz>|<n>M|<n>k]  e.g. CLOCK 4M", brio::crlf);
            return;
        }
        if (!SysClock::can_run_at(next)) {
            brio::print(s, "refused: ", next, " Hz is not ", SysClock::source_hz,
                        " / an available prescaler", brio::crlf);
            return;
        }
        if (!Serial::can_baud(next, baud)) {
            brio::print(s, "refused: ", next, " Hz cannot do ", baud,
                        " baud (needs >= ", Serial::min_hz_for(baud), ")",
                        brio::crlf);
            return;
        }
        brio::print(s, "switching to ", next, " Hz", brio::crlf);
        // The reply is queued at the old rate; the round waits for it to
        // leave the wire (Serial::prepare() answers busy until then) and
        // switches once, and the outcome comes back as a RateOutcome.
        if (!brio::post<Pm>(brio::RateRequested{next, brio::reply_to<Console, brio::RateOutcome>()})) {
            brio::print(s, "not switched: the manager's queue is full", brio::crlf);
            return;
        }
        prompt_later_ = true;
    }

    // "24000000", "24M", "500k" -> Hz. False on anything else.
    static bool parse_rate(const char* text, uint32_t& hz) {
        uint32_t v = 0;
        const char* p = text;
        if (*p < '0' || *p > '9') {
            return false;
        }
        while (*p >= '0' && *p <= '9') {
            v = v * 10u + static_cast<uint32_t>(*p - '0');
            ++p;
        }
        if (*p == 'M' || *p == 'm') { v *= 1'000'000u; ++p; }
        else if (*p == 'K' || *p == 'k') { v *= 1'000u; ++p; }
        if (*p != '\0') {
            return false;
        }
        hz = v;
        return true;
    }

    static void cmd_uptime(const Cmd&, Serial s) {
        brio::TimeStamp ts;
        brio::Ticker::now(ts);
        brio::print(s, "uptime: ", ts, brio::crlf);
    }

    static void cmd_err(const Cmd&, Serial s);   // needs SerialLines below

    static constexpr Router::Route routes[] = {
        {"HELP", cmd_help},
        {"UPTIME", cmd_uptime},
        {"ERR", cmd_err},
        {"CLOCK", cmd_clock},
    };
    static constexpr uint8_t route_count =
        sizeof(routes) / sizeof(routes[0]);
};

// ---- the serial line producer ----------------------------------------------
using SerialLines = brio::LineReader<Serial, P, Console, 80>;

void Console::cmd_err(const Cmd&, Serial s) {
    brio::print(s,
                "rx_overruns=", Serial::rx_overruns(),
                " frame=", Serial::frame_errors(),
                " parity=", Serial::parity_errors(),
                " hw_overruns=", Serial::hw_overruns(),
                " line_overflows=", SerialLines::line_overflows(),
                " q_drops=", SerialLines::queue.overflows(),
                brio::crlf);
}

} // namespace

// ---- target glue ------------------------------------------------------------
// FLATTEN: post() is out of line wherever it has a second call site, and
// a call in an AVR vector makes it save the whole call-clobbered set;
// flattened, the post is inlined into this vector alone and the vector
// saves the registers it uses (docs/avrxt/usart.md, the receive cost).
ISR(USART2_RXC_vect, ISR_FLATTEN) {
    if (Serial::rxc()) {                       // empty -> non-empty edge
        brio::post<SerialLines>(brio::RxActivity{});
    }
}
ISR(USART2_DRE_vect) { Serial::dre(); }
ISR(RTC_PIT_vect)    { brio::Ticker::pit(); }

int main() {
    const bool xtal = SysClock::init();
    Serial::init(clock, baud);
    brio::Ticker::init();
    sei();

    brio::print(serial, brio::crlf, "AVR128DB48 brio clock console (src=",
                xtal ? "XTAL" : "OSCHF", ", ", SysClock::hz(), " Hz), type HELP", brio::crlf, "> ");

    // Pack order = priority AND correctness: the line CONSUMER (Console)
    // must precede the PRODUCER (SerialLines) - scheduling contract.
    brio::Tenuto<P, Console, SerialLines, Pm>::run();
}
