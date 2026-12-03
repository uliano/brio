// console_usb - the brio kernel console over the chip's own USB: the
// same three active objects as the console app (LineReader, Console,
// Lamp), the transport a CDC ACM port on the STM32H5's USB block instead
// of a UART - nothing above the transport changed. The host sees a serial
// port (/dev/ttyACM* on Linux, no driver to install; the by-id name
// carries the chip's unique ID, so two boards are told apart) and types
// the same commands:
//   HELP | LED ON|OFF|TOG | UPTIME | ERR | USB
// USB reports the device's state, address, the line coding the host set,
// DTR and the frame.
//
// The line coding is reported, not obeyed: a virtual port has no baud
// rate. Between keystrokes the CPU sleeps in WFI, woken by the tick or
// the block's interrupt - the USB block and the CRS run in Sleep (their
// clocks are gated in Sleep only when RCC_APB2LPENR.USBLPEN and
// RCC_APB1LLPENR.CRSLPEN are cleared, and nothing clears them). The
// identity is the pid.codes test pair 1209:0001, meant for exactly this.
// No heartbeat: the LED is dark until a command lights it.
//
// THE CLOCK IS THE BOARD'S RATE, 250 MHz from the crystal, with PLL3's Q
// output at 48 MHz from the same crystal for the block: a Clock type that
// runs the HSE feeds the USB from a PLL (stm32h5/usb.hpp). The bulk OUT is endpoint 2 and the bulk
// IN endpoint 3, so the controller double-buffers the OUT. Nothing on the
// board is driven but PA11/PA12 (the USB-C connector) and the LED.
//
// build: boards = h562rg,h562vg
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
#include "stm32h5/usb.hpp"
#include "util/line_reader.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"
#include "util/usb/cdc.hpp"
#include "util/usb/device.hpp"

using P = brio::Stm32h5Platform<>;
using SysClock = brio::Clock<brio::ClockSource::pll_hse, board::Clock::hz, board::hse_hz, brio::HseMode::crystal,
                             brio::PllOutputs{.pll3_q = 48'000'000}>;
constexpr SysClock clock;

namespace {

using Led = board::Led;
using Usb = brio::Usb;

// interface 0, notification IN 1, bulk OUT 2, bulk IN 3
using Serial = brio::UsbCdcAcm<Usb, P, 0, 1, 2, 256, 256, 3>;
constexpr Serial serial;

/// The serial-number string: the chip's 96-bit unique ID in hex.
uint8_t serial_string[2 + 2 * 24];

struct Descriptors {
    static constexpr auto device =
        brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Serial::descriptor_bytes, Serial::interface_count), Serial::descriptors);
    static constexpr auto language = brio::usb_language_descriptor();
    static constexpr auto manufacturer = brio::usb_string_descriptor("brio");
    static constexpr auto product = brio::usb_string_descriptor("brio console");
    static std::span<const uint8_t> string(uint8_t index) {
        switch (index) {
        case 0: return language;
        case 1: return manufacturer;
        case 2: return product;
        case 3: return serial_string;
        default: return {};
        }
    }
};
using Device = brio::UsbDevice<Usb, Descriptors, Serial>;

void build_serial_string() {
    constexpr char digits[] = "0123456789ABCDEF";
    serial_string[0] = sizeof serial_string;
    serial_string[1] = brio::UsbDescriptorType::string;
    for (uint8_t w = 0; w < 3u; ++w) {
        const uint32_t word = reinterpret_cast<const volatile uint32_t*>(UID_BASE)[w];
        for (uint8_t i = 0; i < 8u; ++i) {
            const uint8_t at = static_cast<uint8_t>(2u + 2u * (8u * w + i));
            serial_string[at] = static_cast<uint8_t>(digits[(word >> (28u - 4u * i)) & 0xFu]);
            serial_string[at + 1u] = 0;
        }
    }
}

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
            case SetLed::Mode::on:  Led::set(); break;
            case SetLed::Mode::off: Led::clear(); break;
            case SetLed::Mode::tog: Led::toggle(); break;
        }
    }
};

// ---- the console --------------------------------------------------------------
struct Console : brio::Fsm<Console, brio::LineReceived> {
    static inline brio::EventQueue<Event, 2, P> queue;

    using Parser = brio::ConsoleCommandParser<4>;
    using Router = brio::CommandRouter<Serial, 4>;
    using Cmd = Router::CommandType;

    static void init() { start(&running); }

    static Status running(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return handled(); },
            [](brio::LineReceived l) { handle_line(l.line.get()); return handled(); },
            [](auto) { return unhandled(); });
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
        brio::print(s, "commands: HELP | LED ON|OFF|TOG | UPTIME | ERR | USB", brio::crlf);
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

    static void cmd_usb(const Cmd&, Serial s) {
        const brio::UsbLineCoding c = Serial::line_coding();
        brio::print(s, "state=", static_cast<uint8_t>(Device::state()), " address=", Device::address(),
                    " resets=", Device::resets(), " setups=", Device::setups(), " stalls=", Device::stalls(),
                    " suspends=", Device::suspends(), " line=", c.baud, "/", c.data_bits, "/", c.parity, "/",
                    c.stop_bits, " dtr=", Serial::dtr(), " rts=", Serial::rts(), " frame=", Usb::frame(),
                    brio::crlf);
    }

    static void cmd_err(const Cmd&, Serial s);

    static constexpr Router::Route routes[] = {
        {"HELP", cmd_help}, {"LED", cmd_led}, {"UPTIME", cmd_uptime}, {"ERR", cmd_err}, {"USB", cmd_usb},
    };
    static constexpr uint8_t route_count = sizeof(routes) / sizeof(routes[0]);
};

using SerialLines = brio::LineReader<Serial, P, Console, 80>;

void Console::cmd_err(const Cmd&, Serial s) {
    brio::print(s, "rx_overruns=", Serial::rx_overruns(), " rx_bytes=", Serial::rx_bytes(),
                " tx_bytes=", Serial::tx_bytes(), " line_overflows=", SerialLines::line_overflows(),
                " q_drops=", SerialLines::queue.overflows(), " bus_errors=", Usb::errors(),
                " pma_overruns=", Usb::overruns(), brio::crlf);
}

}  // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void USB_DRD_FS_IRQHandler() {
    Device::isr();
    if (Serial::take_rx_edge()) {
        brio::post<SerialLines>(brio::RxActivity{});
    }
}
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    (void)SysClock::init();
    build_serial_string();
    const bool usb_ok = Usb::init<Descriptors>(clock);
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();
    if (usb_ok) {
        Device::start();   // the pull-up: the host enumerates from here
    }
    // The banner waits for a terminal: the first line goes out once the
    // host has configured the port and raised DTR.
    while (!Serial::configured() || !Serial::dtr()) {
        P::CriticalSection cs;
        P::idle();
    }
    brio::print(serial, brio::crlf, "STM32H562 brio console over USB on ", board::type.data(), " (clk=", SysClock::hz,
                " Hz, usb=", usb_ok ? "PLL3 Q" : "FAILED", "), type HELP", brio::crlf, "> ");
    brio::Tenuto<P, Console, SerialLines, Lamp>::run();
}
