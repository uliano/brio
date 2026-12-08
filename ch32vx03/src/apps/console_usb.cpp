// console_usb - the brio kernel console over the chip's own USB: the same
// three active objects as the console app (LineReader, Console, Lamp), the
// transport a CDC ACM port of the active-object device instead of a UART -
// nothing above the transport changed. THE CONTROLLER IS THE PART'S: the
// CH32V203's USB device controller (ch32vx03/usb.hpp, RM ch. 21) where the
// part has one, and the host/device controller in device mode
// (ch32vx03/usbfs.hpp, RM ch. 23) on the CH32V303, which has no other -
// chosen by the part table's has_usbd, the one type alias below. The device
// (util/usb/usb_device.hpp) is an active object listed first in the kernel;
// the Console asks it for the bus at its start. The host sees a serial port
// (/dev/ttyACM* on Linux, no driver to install) and types the commands:
//   HELP | LED ON|OFF|TOG | UPTIME | ERR | USB
// USB reports the device's state, address, the attach's answer, its
// counters and the line coding the host set and DTR.
//
// The line coding is reported, not obeyed: a virtual port has no baud rate.
// The identity is the pid.codes test pair 1209:0001, meant for exactly this.
//
// THE LOOP DOES NOT SLEEP WHILE THE DEVICE IS ATTACHED - a fact of the
// machine, not a rule this program keeps: with the core stopped neither
// controller is served whole on this family, so an attached controller
// counts itself a bus master and the platform's idle path does not sleep
// while the count stands (ch32vx03/bus_activity.hpp).
//
// Wiring: on a WeAct CH32V203C8T6 core board the USB-C connector is on
// PA11/PA12, the USBD block's pair; the WeAct CH32V303CBT6 board has the
// same connector on the same two pads, and on WCH's CH32V303 evaluation
// board it is the connector P14, on PA11/PA12 too - which the CH32V303 gives
// its host/device controller. The clock is 48 MHz from the board's crystal,
// which the USB divider takes whole. The LED is the board's on PB2 (active
// high on the WeAct boards, low on WCH's).
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include <type_traits>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/usb.hpp"
#include "ch32vx03/usbfs.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/line_reader.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using P = brio::Ch32vx03Platform<>;
// The PLL fed by the board's 8 MHz CRYSTAL: full-speed USB wants its 48 MHz
// within 2500 ppm and an internal RC is not that accurate. x6 = 48 MHz,
// which the USB divider then takes whole.
using SysClock = brio::Clock<brio::ClockSource::pll, 48'000'000, 8'000'000>;
constexpr SysClock clock;

namespace {

using Led = brio::Pin<'B', 2>;
/// THE LED'S POLARITY IS THE BOARD'S: the CH32V303VC is benched on WCH's
/// evaluation board, whose LED lights with the pad low
/// (docs/boards/ch32v303-evt.md); every other part on a WeAct core board,
/// whose LED lights with it high. So the part's number names the board here.
constexpr bool same_name(const char* a, const char* b) {
    for (; *a != '\0' && *a == *b; ++a, ++b) {
    }
    return *a == *b;
}
constexpr bool led_lit_low = same_name(brio::device::part_name, "CH32V303VC");

// The device controller with its CAN-safe 384 bytes of packet memory where
// the part has one; the host/device controller with a pool for endpoints 1
// to 3 where it has not.
using Usb = std::conditional_t<brio::device::has_usbd, brio::Usbd<>, brio::Usbfs<3>>;
// interface 0, notification IN 1, bulk OUT 2, bulk IN 3
using Serial = brio::UsbCdcPort<Usb, P, 0, 1, 2, 256, 256, 3>;
constexpr Serial serial;

struct Descriptors {
    static constexpr auto device =
        brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Serial::descriptor_bytes, Serial::interface_count), Serial::descriptors);
    static constexpr auto language = brio::usb_language_descriptor();
    static constexpr auto manufacturer = brio::usb_string_descriptor("brio");
    static constexpr auto product = brio::usb_string_descriptor("brio console");
    static constexpr auto serial_number = brio::usb_string_descriptor("ch32vx03");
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
using Device = brio::UsbControlPlane<Usb, P, SysClock, Descriptors, Serial>;

// ---- events -----------------------------------------------------------------
struct SetLed { enum class Mode : uint8_t { on, off, tog } mode; };
struct Look {};   // the console's own tick: is the terminal open?

// ---- the lamp: owns the LED, dark until a command lights it -----------------
struct Lamp : brio::Fsm<Lamp, SetLed> {
    static inline brio::EventQueue<Event, 2, P> queue;

    static void init() {
        Led::output(led_lit_low);   // the dark level first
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
            case SetLed::Mode::on:  led_lit_low ? Led::clear() : Led::set(); break;
            case SetLed::Mode::off: led_lit_low ? Led::set() : Led::clear(); break;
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
            brio::print(serial, brio::crlf, brio::device::part_name, " brio console over USB (clk=", SysClock::hz,
                        " Hz, usb=", brio::device::has_usbd ? "USBD" : "USBFS", "), type HELP", brio::crlf, "> ");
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
                    " rts=", line.rts, " bus_masters=", P::bus_masters_active(), brio::crlf);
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
                " block_overruns=", Usb::tallies().overruns.n, " bus_errors=", Usb::tallies().errors.n, brio::crlf);
}

}  // namespace

// ---- target glue ------------------------------------------------------------
BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }

// WHICH VECTOR IS THE PREPROCESSOR'S QUESTION, the one place this program
// asks it: a handler is a symbol the image defines or does not, and the two
// controllers raise two different lines, so the part table states has_usbd
// for the preprocessor as well (parts/ch32v203c8.hpp).
#if BRIO_CH32VX03_HAS_USBD
// The controller's low-priority line, which every event of a single-buffered
// device arrives on (interrupt 36, CAN1's receive FIFO 0 beside it).
BRIO_CH32_VECTOR(usb_lp_can1_rx0_handler) {
#else
// The host/device controller's one line.
BRIO_CH32_VECTOR(usbfs_handler) {
#endif
    if (Device::isr().of<Serial>().rx) {
        brio::post<SerialLines>(brio::RxActivity{});
    }
}

int main() {
    (void)SysClock::init();
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();
    brio::Tenuto<P, Device, Console, SerialLines, Lamp>::run();   // the device first
}
