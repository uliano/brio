// console - a line console on the brio kernel: two active objects and
// no polling loop anywhere.
//
//   LineReader   turns RX bytes into LineReceived events (ping-pong line
//              buffers, backpressure on the ring - see util/line_reader.hpp)
//   Console  echoes each line, parses and routes it, replies via blocking
//              print (bounded, ~us at 460800), then prints the prompt
//
// It drives no pad but the console's own TX (PF4): no LED, no button, so
// the board stays dark whatever it is sent, and PF2/PF3 - the board's
// standard I2C bus (board.hpp) - are never touched.
//
// Tenuto pack order is a CONTRACT here: Console (line consumer) must
// precede LineReader (line producer) so the ping-pong buffers are always
// free when LineReader runs - see the scheduling contract in line_reader.hpp.
//
// Connect at 460800 8N1 (`brio console <board>` names the
// device, any serial monitor - incl. VSCode's built-in one - works) and type
// a line ended by LF (a CR before it is ignored):
//   HELP | UPTIME | ERR
//
// The answer follows the bench's console protocol (cli/bench/console.py):
// the line is echoed on a line of its own right after the "> " prompt it
// arrived at, then comes the reply, then a fresh "> " alone on its line.
// So `brio run <board> $'UPTIME\n' --expect uptime:` sends a command and
// reads its answer, the echo opening the run.
//
// Between keystrokes the CPU sleeps in IDLE, woken by the PIT tick or
// the USART interrupts. No polling anywhere.

// build: boards = db48,db64,da48,ea48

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
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"

#include "board.hpp"

using P = brio::AvrPlatform;

// The clock: the ONE truth about CLK_PER for every driver of this
// target (avrxt/clock.hpp): the board's HF source at its rate (the DB
// board's 24 MHz crystal, the DA board's 24 MHz external clock, the EA
// board's 20 MHz crystal - board.hpp), OSCHF fallback at the same
// CLK_PER; `clock` is an empty tag passed to driver inits.
using SysClock = board::Clock;   // the board's HF source (board.hpp)
constexpr SysClock clock;

namespace {

// The board's console (board.hpp); the vectors bound below are
// USART2's, which the static_assert keeps honest.
using Serial = brio::Uart<board::console_usart, board::console_route>;  // rings 64/256 (defaults)
static_assert(board::console_usart == 2, "console.cpp binds USART2's vectors");
constexpr Serial serial;                          // tag for print(serial, ...)

// ---- the console: echoes and parses lines, replies -------------------------
struct Console : brio::Fsm<Console, brio::LineReceived> {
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
            [](auto) { return unhandled(); }
        );
    }

private:
    static void handle_line(char* line) {
        // The echo first: the parser cuts the line into its words in place.
        brio::print(serial, line, brio::crlf);
        Cmd cmd;
        if (Parser::parse(line, cmd)) {
            if (!Router::dispatch(cmd, routes, route_count, serial)) {
                brio::print(serial, "unknown command (try HELP)", brio::crlf);
            }
        }
        brio::print(serial, "> ");
    }

    static void cmd_help(const Cmd&, Serial s) {
        brio::print(s, "commands: HELP | UPTIME | ERR",
                    brio::crlf);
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
                " torn=", SerialLines::torn_lines(),
                " skips=", Serial::rx_skips(),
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
    Serial::init(clock, 460800);
    brio::Ticker::init();
    sei();

    // The part's name from the build: the die's series, then the package's
    // pin count (avrxt/device_tables.hpp).
    constexpr const char* series = brio::avr_die == brio::AvrDie::avr64ea   ? "AVR64EA"
                                 : brio::avr_die == brio::AvrDie::avr128db ? "AVR128DB"
                                                                           : "AVR128DA";
    if constexpr (brio::avr_die == brio::AvrDie::avr64ea) {
        brio::print(serial, brio::crlf, series, brio::package_pins, " brio console (clk=",
                    xtal ? "XTAL" : "OSCHF", ", silicon rev ", brio::hex(SYSCFG.REVID),
                    "), type HELP", brio::crlf, "> ");
    } else {
        brio::print(serial, brio::crlf, series, brio::package_pins, " brio console (clk=",
                    xtal ? (brio::has_xoschf ? "XTAL" : "EXTCLK") : "OSCHF", "), type HELP",
                    brio::crlf, "> ");
    }

    // Pack order = priority AND correctness: the line CONSUMER (Console)
    // must precede the PRODUCER (SerialLines) - scheduling contract.
    brio::Tenuto<P, Console, SerialLines>::run();
}
