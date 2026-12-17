// console - the brio kernel console: three active objects over USART2.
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
// Only the glue lines are this target's - the clock type, the pin, the
// transport, and the vector binding.
//
// ONE VECTOR, SHARED. USART2 raises everything on one NVIC line that it
// shares with LPUART2 on the G0B1 (RM0444 table 61), so the handler
// name is USART2_LPUART2_IRQHandler there and USART2_IRQHandler on the
// G071/G031 - the reserve's BRIO_STM32G0_USART2_HANDLER spells whichever
// the header implies - and Uart::isr() sorts out what is pending; an app
// using LPUART2 as well would ask that one next.
//
// Tenuto pack order is a CONTRACT here: Console (line consumer) must
// precede LineReader (line producer) so the ping-pong buffers are always
// free when LineReader runs - see the scheduling contract in line_reader.hpp.
//
// Wiring: none - the console is the Nucleo's own ST-LINK virtual COM
// port on PA2 (TX) / PA3 (RX) = USART2 AF1 (DS13560 table 13); on WeAct's
// G0B1CB, which has no ST-LINK, the same two pads reach a USB-serial
// adapter (docs/boards/weact-g0b1cb.md). Connect at 115200 8N1 and type:
//   HELP | LED ON|OFF|TOG | UPTIME | ERR
//
// Between keystrokes the CPU sleeps in WFI, woken by the SysTick tick or
// the USART interrupt. No polling anywhere.
//
// build: boards = g0b1re,g071rb,g031k8,g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/usart.hpp"
#include "util/line_reader.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"

using P = brio::Stm32g0Platform<>;

// The clock: HSI16 through the PLL to 64 MHz, the ONE truth about SYSCLK
// (stm32g0/clock.hpp); PCLK == SYSCLK (both prescalers at 1), and the
// USART's kernel clock is PCLK.
using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;

namespace {

// The LED is the board's: LD4 on PA5 on the Nucleo-64s, PC6 on WeAct's
// G0B1CB, the one board here with 48 pins.
#if BRIO_STM32G0_PACKAGE_PINS == 48
using Led = brio::Pin<'C', 6>;  // PC6 = the G0B1CB's LED
#else
using Led = brio::Pin<'A', 5>;  // PA5 = LD4
#endif

// The console pads: USART2_TX on PA2 and USART2_RX on PA3, both at AF1
// (DS13560 table 13 - the datasheet is the authority; the device header
// carries no pin table to static_assert against).
constexpr brio::UartPins console_pins{
    .tx = {'A', 2, brio::PinFunction::af1},
    .rx = {'A', 3, brio::PinFunction::af1},
};

using Serial = brio::Uart<2, console_pins>;  // rings 64/256 (defaults)
constexpr Serial serial;                     // tag for print(serial, ...)

constexpr uint32_t console_baud = 115200;

// One board carries one part (stm32g0/CMakeLists.txt's own rule: the
// board type an app's "// build: boards =" line names is the part
// number's last six characters), so the banner reads the part off the
// DEVICE-SELECT define and, between the two G0B1 parts, the package's
// pin count the build defines, rather than stating one board's name on
// four. The whole head is one literal per part, so the print takes one
// argument. Which device header is compiled is the one question only
// the preprocessor can ask.
#if defined(STM32G0B1xx) && BRIO_STM32G0_PACKAGE_PINS == 48
constexpr const char* banner_head = "STM32G0B1CB brio console (clk=";
#elif defined(STM32G0B1xx)
constexpr const char* banner_head = "STM32G0B1RE brio console (clk=";
#elif defined(STM32G071xx)
constexpr const char* banner_head = "STM32G071RB brio console (clk=";
#elif defined(STM32G031xx)
constexpr const char* banner_head = "STM32G031K8 brio console (clk=";
#else
constexpr const char* banner_head = "STM32G0 brio console (clk=";
#endif

// ---- events -----------------------------------------------------------------
struct SetLed { enum class Mode : uint8_t { on, off, tog } mode; };

// ---- the lamp: owns the LED, dark until a command lights it -----------------
struct Lamp : brio::Fsm<Lamp, SetLed> {
    static inline brio::EventQueue<Event, 2, P> queue;

    static void init() {
        Led::output();      // low: LD4 dark (PA5 drives no LED on the G031K8)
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
            case SetLed::Mode::on:  Led::set(); break;
            case SetLed::Mode::off: Led::clear(); break;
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
                " baud=", Serial::actual_baud(SysClock::pclk_hz),
                brio::crlf);
}

} // namespace

// ---- target glue ------------------------------------------------------------
// USART2's line is USART2_LPUART2_IRQHandler on the G0B1 and
// USART2_IRQHandler on the G071/G031 (no LPUART2 to share it): the name
// the reserve derives from the header's presence macros is what an app
// on three boards binds.
extern "C" void BRIO_STM32G0_USART2_HANDLER() {
    if (Serial::isr()) {
        brio::post<SerialLines>(brio::RxActivity{});
    }
}
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main()
{
    const bool clock_ok = SysClock::init();       // HSI16 -> PLL -> 64 MHz
    const bool serial_ok = Serial::init(clock, console_baud);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    // Guarded: print() BLOCKS until the transport accepts each byte, so
    // printing into a UART that failed to come up would never return -
    // a console that stays silent is then the diagnosis.
    if (serial_ok) {
        brio::print(serial, brio::crlf, banner_head,
                    clock_ok ? "PLL64" : "FAILED", ", tick=",
                    tick_ok ? "SysTick" : "FAILED",
                    "), type HELP", brio::crlf, "> ");
    }

    brio::Tenuto<P, Console, SerialLines, Lamp>::run();
}
