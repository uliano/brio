// console - the brio kernel console: three active objects over USART1.
//
//   LineReader   turns RX bytes into LineReceived events (ping-pong line
//              buffers, backpressure on the ring - see util/line_reader.hpp)
//   Console  parses and routes each line, replies via blocking print
//              (bounded by the wire rate), drives the lamp BY POSTING
//   Lamp     owns the LED, dark from boot: the LED ON|OFF|TOG
//              commands arrive as posted SetLed events
//
// Everything above the target glue is portable: the three AOs, their
// events, their queues and every kernel and util header below them.
// Only the glue lines are this target's - the platform, the transport and
// the vector binding - and the board's: the clock, the LED and the
// console's pads come from the board file (boards/h562rg/board.hpp,
// boards/h562vg/board.hpp). No heartbeat: the LED is dark until a command
// lights it, so a board left running this program ends dark.
//
// Tenuto pack order is a CONTRACT here: Console (line consumer) must
// precede LineReader (line producer) so the ping-pong buffers are always
// free when LineReader runs - see the scheduling contract in line_reader.hpp.
//
// Wiring: none - the console is USART1 on PA9 (TX) / PA10 (RX), AF7, the
// WeAct MiniDebug's own virtual COM port. Connect at 115200 8N1 and type:
//   HELP | LED ON|OFF|TOG | UPTIME | ERR
//
// Between keystrokes the CPU sleeps in WFI, woken by the SysTick tick or
// the USART interrupt. No polling anywhere.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/line_reader.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"

using P = brio::Stm32h5Platform<>;

// The clock: the board's, PLL1 from the 8 MHz crystal to 250 MHz, the ONE
// truth about SYSCLK (stm32h5/clock.hpp); every bus at HCLK, and the
// USART's kernel clock is its bus clock.
using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using Led = board::Led;
/// The LED lit or dark, whichever level lights it (board::led_active_high).
void lit(bool on) {
    if (on == board::led_active_high) {
        Led::set();
    } else {
        Led::clear();
    }
}

constexpr brio::UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};

using Serial = brio::Uart<board::console_usart, console_pins>;  // rings 64/256 (defaults)
constexpr Serial serial;                                        // tag for print(serial, ...)

constexpr uint32_t console_baud = 115200;

// ---- events -----------------------------------------------------------------
struct SetLed { enum class Mode : uint8_t { on, off, tog } mode; };

// ---- the lamp: owns the LED, dark until a command lights it -----------------
struct Lamp : brio::Fsm<Lamp, SetLed> {
    static inline brio::EventQueue<Event, 2, P> queue;

    static void init() {
        Led::output(!board::led_active_high);   // dark from boot
        start(&steady);
    }

    static Status steady(const Event& e) {
        return brio::match(e,
            [](SetLed s) { apply(s); return handled(); },
            [](auto)     { return unhandled(); }
        );
    }

private:
    static void apply(SetLed s) {
        switch (s.mode) {
            case SetLed::Mode::on:  lit(true); break;
            case SetLed::Mode::off: lit(false); break;
            case SetLed::Mode::tog: Led::toggle(); break;
        }
    }
};

// ---- the console: parses lines, replies, commands the lamp ------------------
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
        Cmd cmd;
        if (Parser::parse(line, cmd)) {
            if (!Router::dispatch(cmd, routes, route_count, serial)) {
                brio::print(serial, "unknown command (try HELP)", brio::crlf);
            }
        }
        brio::print(serial, "> ");
    }

    static void cmd_help(const Cmd&, Serial s) {
        brio::print(s, "commands: HELP | LED ON|OFF|TOG | UPTIME | ERR",
                    brio::crlf);
    }

    static void cmd_led(const Cmd& cmd, Serial s) {
        SetLed::Mode mode;
        const char* arg = (cmd.argument_count == 1) ? cmd.arguments[0] : "";
        if (brio::command_equals(arg, "ON")) {
            mode = SetLed::Mode::on;
        } else if (brio::command_equals(arg, "OFF")) {
            mode = SetLed::Mode::off;
        } else if (brio::command_equals(arg, "TOG")) {
            mode = SetLed::Mode::tog;
        } else {
            brio::print(s, "usage: LED ON|OFF|TOG", brio::crlf);
            return;
        }
        brio::post<Lamp>(SetLed{mode});
        brio::print(s, "OK", brio::crlf);
    }

    static void cmd_uptime(const Cmd&, Serial s) {
        brio::TimeStamp ts;
        brio::Ticker::now(ts);
        brio::print(s, "uptime: ", ts, brio::crlf);
    }

    static void cmd_err(const Cmd&, Serial s);   // needs SerialLines below

    static constexpr Router::Route routes[] = {
        {"HELP", cmd_help},
        {"LED", cmd_led},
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
                " noise=", Serial::noise_errors(),
                " hw_overruns=", Serial::hw_overruns(),
                " line_overflows=", SerialLines::line_overflows(),
                " q_drops=", SerialLines::queue.overflows(),
                " baud=", Serial::actual_baud(SysClock::pclk2_hz),
                brio::crlf);
}

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void USART1_IRQHandler() {
    if (Serial::isr()) {
        brio::post<SerialLines>(brio::RxActivity{});
    }
}
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main()
{
    const bool clock_ok = SysClock::init();       // HSE -> PLL1 -> 250 MHz
    const bool serial_ok = Serial::init(clock, console_baud);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    // Guarded: print() BLOCKS until the transport accepts each byte, so
    // printing into a UART that failed to come up would never return -
    // a console that stays silent is then the diagnosis.
    if (serial_ok) {
        brio::print(serial, brio::crlf, "STM32H562 brio console on ", board::type.data(), " (clk=",
                    clock_ok ? "PLL1 250 MHz" : "FAILED", ", tick=",
                    tick_ok ? "SysTick" : "FAILED",
                    "), type HELP", brio::crlf, "> ");
    }

    brio::Tenuto<P, Console, SerialLines, Lamp>::run();
}
