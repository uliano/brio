// console_usb - the brio kernel console over the chip's own USB: the
// same three active objects as the console app (LineReader, Console,
// Lamp), the transport a CDC port on the RP2040's controller instead of
// a UART, and the USB device itself an active object, first in the
// kernel's list. The host sees a serial port (/dev/ttyACM* on Linux, no
// driver to install) and types the same commands:
//   HELP | LED ON|OFF|TOG | UPTIME | ERR | USB
// USB reports the device's state, address, the line coding the host
// set, the control lines and the device's longest answer.
//
// The console asks the device for the bus in its initial transition and
// greets whoever opens the terminal: a look every 100 ms at DTR, which a
// host raises when a program opens the port, prints the banner on its
// rise. Nothing is printed before - the port is closed until the host
// configures it, and a print onto it then writes nothing and returns.
// The line coding is reported, not obeyed: a virtual port has no baud
// rate. Between keystrokes the CPU sleeps in WFI, woken by the tick or
// the controller's interrupt. The identity is the pid.codes test pair
// 1209:0001, meant for exactly this.
//
// build: boards = pico,weact2040
// build: monitor_speed = 115200

#include <stdint.h>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "rp2040/clock.hpp"
#include "rp2040/nvic.hpp"
#include "rp2040/pin.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/sysinfo.hpp"
#include "rp2040/ticker.hpp"
#include "rp2040/usb.hpp"
#include "util/line_reader.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using P = brio::Rp2040Platform<>;
using SysClock = brio::Clock<brio::ClockSource::pll, 125'000'000>;
constexpr SysClock clock;

namespace {

using Led = brio::Pin<25>;

using Serial = brio::UsbCdcPort<brio::Usb, P>;   // interface 0, endpoints 1 (notification) and 2 (bulk)
constexpr Serial serial;

struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        brio::usb_concat(brio::usb_configuration_head(9 + Serial::descriptor_bytes, Serial::interface_count), Serial::descriptors);
    static constexpr auto language = brio::usb_language_descriptor();
    static constexpr auto manufacturer = brio::usb_string_descriptor("brio");
    static constexpr auto product = brio::usb_string_descriptor("brio console");
    static constexpr auto serial_number = brio::usb_string_descriptor("rp2040");
    static std::span<const uint8_t> string(uint8_t index) {
        switch (index) {
        case 0: return language;
        case 1: return manufacturer;
        case 2: return product;
        case 3: return serial_number;
        default: return {};
        }
    }
};
using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Serial>;

// ---- events -----------------------------------------------------------------
struct SetLed { enum class Mode : uint8_t { on, off, tog } mode; };
struct Look {};   // the console's own tick: is the terminal open?

// ---- the lamp: owns the LED, dark until a command lights it -----------------
struct Lamp : brio::Fsm<Lamp, SetLed> {
    static inline brio::EventQueue<Event, 2, P> queue;

    static void init() {
        Led::output();      // low: GP25's LED dark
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
struct Console : brio::Fsm<Console, brio::LineReceived, brio::UsbAttachReply, Look> {
    static inline brio::EventQueue<Event, 4, P> queue;

    using Parser = brio::ConsoleCommandParser<4>;
    using Router = brio::CommandRouter<Serial, 4>;
    using Cmd = Router::CommandType;

    static void init() { start(&running); }

    static Status running(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                // Ask for the bus: the device's queue is empty when the kernel
                // starts, so this post is not refused.
                (void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
                look_.arm_every(brio::ticks_from_ms<P>(100));
                return handled();
            },
            [](brio::UsbAttachReply r) { attach_ = r.result; return handled(); },
            [](Look) { look(); return handled(); },
            [](brio::LineReceived l) { handle_line(l.line.get()); return handled(); },
            [](auto) { return unhandled(); });
    }

private:
    static inline brio::TimeEvent<P, Console, Look> look_{Look{}};
    static inline bool dtr_ = false;
    static inline brio::UsbAttachResult attach_ = brio::UsbAttachResult::attaching;

    /// The banner on DTR's rise: a program on the host has opened the port.
    static void look() {
        const bool dtr = Serial::line_state().dtr;
        if (dtr && !dtr_) {
            const brio::ChipId id = brio::ChipId::read();
            brio::print(serial, brio::crlf, "RP2040 rev B", id.revision,
                        " brio console over USB (clk=PLL125, usb=48MHz), type HELP", brio::crlf, "> ");
        }
        dtr_ = dtr;
    }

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
        const brio::UsbLineState line = Serial::line_state();
        const brio::UsbDeviceTallies t = Device::tallies();
        brio::print(s, "state=", static_cast<uint8_t>(Device::state().state), " suspended=", Device::state().suspended,
                    " address=", Device::address(), " attach=", static_cast<uint8_t>(attach_), " resets=", t.resets.n,
                    " setups=", t.setups.n, " stalls=", t.stalls.n, " suspends=", t.suspends.n,
                    " worst_answer_ticks=", t.worst_answer_ticks, brio::crlf);
        brio::print(s, "line=", c.baud, "/", c.data_bits, "/", c.parity, "/", c.stop_bits, " dtr=", line.dtr,
                    " rts=", line.rts, " frame=", brio::Usb::frame(), brio::crlf);
    }

    static void cmd_err(const Cmd&, Serial s);

    static constexpr Router::Route routes[] = {
        {"HELP", cmd_help}, {"LED", cmd_led}, {"UPTIME", cmd_uptime}, {"ERR", cmd_err}, {"USB", cmd_usb},
    };
    static constexpr uint8_t route_count = sizeof(routes) / sizeof(routes[0]);
};

using SerialLines = brio::LineReader<Serial, P, Console, 80>;

void Console::cmd_err(const Cmd&, Serial s) {
    const brio::UsbCdcTallies t = Serial::tallies();
    brio::print(s, "overruns=", t.overruns.n, " lost=", t.lost.n, " print_drops=", t.print_drops.n,
                " rx_bytes=", t.rx_bytes, " tx_bytes=", t.tx_bytes, " line_overflows=", SerialLines::line_overflows(),
                " torn_lines=", SerialLines::torn_lines(), " q_drops=", SerialLines::queue.overflows(),
                " sie_errors=", brio::hex(brio::Usb::sie_errors()), brio::crlf);
}

}  // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void isr_usbctrl() {
    if (Device::isr().of<Serial>().rx) {
        brio::post<SerialLines>(brio::RxActivity{});
    }
}
extern "C" void isr_systick() { brio::Ticker::tick(); }

int main() {
    (void)SysClock::init();
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();
    brio::Tenuto<P, Device, Console, SerialLines, Lamp>::run();   // the device first
}
