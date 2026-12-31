// partner - the far end of the wires of a board under test: an RP2350B
// fixed to the harness, told by lines of text what to be on ten nets. A UART
// or an SPI or an I2C on either side, a recorder, a clock, an encoder, a
// fault struck at one bit of one frame. The roles, the lines and the watch
// that lets go of everything are test/partner/, the same code the host tests
// judge over a model of the PIO; this file is what they stand on: the clock,
// the USB port to the PC, the serial line to the board's console, the time,
// the supply, the reset line and the lamp. The wiring, the order of powering
// and every command with an example: docs/boards/harness.md.
//
// NO BOARD HAS RUN THIS PROGRAM. It is linked for the Cortex-M33 pair; its
// roles and its engine are judged on the PC.
//
//   GP2..GP11    the nets sck miso mosi nss rdy scl sda tx_rx rx_tx cts_rts
//   GP12, GP13   UART0 to and from the board's console, 115200 8N1, off until
//                `@console on=1`
//   GP14         the board's reset, pulled low or let go of
//   GP25         the lamp: lit while something is armed, dark otherwise
//   GP40         the board's supply through a divider by two
//
// The order of start-up is the safe one: the pads of an RP2350 come out of
// reset as inputs, isolated, and nothing here drives one before a line asks
// for it. A step of the start-up that fails leaves it so: the port never
// appears on the PC. The pull-down each pad has until then is no harm to the
// nets, and on GP14 can hold the board in reset: docs/boards/harness.md,
// "Powering it".
//
// One active object beside the USB device. Its event, Turn, is posted by
// itself: a turn looks at the watch, the lamp and both roads, and the next
// one follows as soon as the device has nothing to do. The kernel never
// sleeps here, on purpose: the watch is then one turn behind what it watches
// and not a tick. A turn is some microseconds and the one command it may
// carry, and the longest of those, `@report` over a recording as long as the
// memory, takes from some milliseconds to about a tenth of a second by how
// much the nets moved (`stuck_us` below has the count). Should a turn never
// end, the chip's own watchdog restarts the chip, whose pads are inputs again.
//
// The identity is the pid.codes test pair 1209:0001.
//
// build: boards = weact2350b,weact2350b-rv
// build: monitor_speed = 115200

#include <stdint.h>

#include <concepts>
#include <optional>
#include <span>
#include <string_view>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "rp2350/adc.hpp"
#include "rp2350/clock.hpp"
#include "rp2350/core.hpp"
#include "rp2350/dma.hpp"
#include "rp2350/pin.hpp"
#include "rp2350/platform.hpp"
#include "rp2350/sysinfo.hpp"
#include "rp2350/ticker.hpp"
#include "rp2350/timer.hpp"
#include "rp2350/uart.hpp"
#include "rp2350/usb.hpp"
#include "rp2350/watchdog.hpp"
#include "util/analog.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

#include "../../../test/partner/partner.hpp"
#include "../../../test/partner/rp2350_chip.hpp"

#include "board.hpp"

using P = brio::Rp2350Platform<>;
using SysClock = brio::Clock<brio::ClockSource::pll, partner::Rp2350::sys_hz>;   // from the crystal
constexpr SysClock clock;

namespace {

using Led = board::Led;
static_assert(board::led_active_high, "the lamp is lit by a high pad");

/// Characters of a line and its two of end.
constexpr uint32_t line_room = partner::line_most + 2u;

// ---- the port to the PC -----------------------------------------------------------
using Serial = brio::UsbCdcPort<brio::Usb, P, 0, 1, 2, 256, 1024>;
static_assert(Serial::tx_capacity() >= line_room);

struct Descriptors {
    static constexpr auto device =
        brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Serial::descriptor_bytes, Serial::interface_count), Serial::descriptors);
    static constexpr auto language = brio::usb_language_descriptor();
    static constexpr auto manufacturer = brio::usb_string_descriptor("brio");
    static constexpr auto product = brio::usb_string_descriptor("brio harness partner");
    static constexpr auto serial = brio::usb_string_descriptor("partner");
    static std::span<const uint8_t> string(uint8_t index) {
        switch (index) {
        case 0: return language;
        case 1: return manufacturer;
        case 2: return product;
        case 3: return serial;
        default: return {};
        }
    }
};
using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Serial>;

// ---- the line to the board's console ----------------------------------------------
constexpr brio::UartPins road_pins{
    .tx = {12, brio::PinFunction::uart},
    .rx = {13, brio::PinFunction::uart},
};
using Road = brio::Uart<0, road_pins, 256, 256>;
constexpr uint32_t road_baud = 115'200;

// ---- what stands around the roles -------------------------------------------------
struct House {
    using Reset = brio::Pin<14>;
    using Supply = brio::AnalogIn<brio::Pin<40>>;
    /// The divider at the pad halves the supply; the converter's full scale
    /// is this board's own 3.3 V.
    static constexpr uint32_t divider = 2;
    static constexpr uint16_t full_scale_mv = 3'300;

    static inline bool road_open = false;

    static bool init() {
        return brio::Timer<0>::init(clock) && brio::Adc::init(clock) && Supply::claim();
    }

    static uint64_t now_us() { return brio::Timer<0>::now(); }
    /// One conversion, two microseconds. One that fails reads as no supply.
    static uint32_t supply_mv() {
        brio::Adc::select(Supply{});
        const std::optional<uint16_t> counts = brio::Adc::read();
        return counts ? uint32_t{brio::adc_mv(*counts, brio::adc_steps, full_scale_mv)} * divider : 0u;
    }
    /// Configured, awake, and DTR up: what a PC does when a program opens the
    /// port, and undoes when the program ends.
    static bool linked() {
        const brio::UsbDeviceStatus s = Device::state();
        return s.state == brio::UsbBusState::configured && !s.suspended && Serial::line_state().dtr;
    }
    /// Low, or let go of: the board's own pull-up raises it.
    static void hold_reset(bool on) {
        if (on) {
            (void)Reset::output(false);
        } else {
            (void)Reset::input();
        }
    }
    static void board_road(bool on) {
        if (on == road_open) {
            return;
        }
        if (on) {
            road_open = Road::init(clock, road_baud);
        } else {
            Road::release();
            road_open = false;
        }
        if (!road_open) {
            quiet();
        }
    }
    /// Of this chip, CHIP_ID.REVISION: 2 on a stepping A2, 3 on an A3, 8 on an
    /// A4 (RP2350 datasheet appendix C).
    static uint8_t revision() { return brio::ChipId::read().revision; }
    /// Both pads inputs without a pull: the board's receive line is the PC's.
    static void quiet() {
        (void)brio::Pin<road_pins.tx.pin>::input();
        (void)brio::Pin<road_pins.rx.pin>::input();
    }
};

using Engine = partner::Partner<partner::Rp2350, House>;

// ---- the loop ---------------------------------------------------------------------
struct Turn {};

struct Harness : brio::Fsm<Harness, Turn, brio::UsbAttachReply> {
    static inline brio::EventQueue<Event, 4, P> queue;

    static void init() { start(&running); }

    static Status running(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                // The device's queue is empty when the kernel starts.
                (void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Harness, brio::UsbAttachReply>()});
                (void)brio::post<Harness>(Turn{});
                return handled();
            },
            [](Turn) {
                turn();
                (void)brio::post<Harness>(Turn{});
                return handled();
            },
            [](auto) { return handled(); });
    }

private:
    static inline partner::LineKeeper from_pc_{};
    static inline partner::LineKeeper from_board_{};
    static inline partner::Answer answer_{};
    static inline bool linked_ = false;

    static void turn() {
        Engine::poll();
        brio::Watchdog::kick();
        if (Engine::armed()) {
            Led::set();
        } else {
            Led::clear();
        }
        const bool linked = House::linked();
        if (linked_ && !linked) {
            Serial::discard();         // the next program on the PC did not ask for these answers
            from_pc_ = {};
        }
        linked_ = linked;
        if (linked) {
            serve<Serial>(from_pc_, false);
            // A recording goes out a line at a time, between the answers.
            if (Serial::tx_room() >= line_room && Engine::more(answer_)) {
                send<Serial>();
            }
        }
        if (House::road_open) {
            serve<Road>(from_board_, true);
        } else {
            from_board_ = {};
        }
    }

    /// At most one command a turn, and none while its answer has no room: the
    /// characters wait in the port, and the PC with them.
    template <typename Port>
    static void serve(partner::LineKeeper& keeper, bool from_board) {
        while (Port::tx_room() >= line_room) {
            const std::optional<uint8_t> c = next<Port>();
            if (!c) {
                return;
            }
            if (Engine::take(keeper, *c, answer_, from_board)) {
                send<Port>();
                return;
            }
        }
    }
    template <typename Port>
    static std::optional<uint8_t> next() {
        if constexpr (std::same_as<Port, Serial>) {
            return Port::read_byte();
        } else {
            uint8_t c = 0;
            return Port::read_byte(c) ? std::optional<uint8_t>{c} : std::nullopt;
        }
    }
    template <typename Port>
    static void send() {
        write<Port>(answer_.text());
        write<Port>("\r\n");
    }
    template <typename Port>
    static void write(std::string_view s) {
        (void)Port::write_bulk({reinterpret_cast<const uint8_t*>(s.data()), s.size()});
    }
};

/// The longest turn, and past it the watchdog's time. The longest command is
/// `@report role=record` with `net`, `from` and `to` over a full recording: one
/// pass over 32768 words. In this program's release image a word without an
/// edge of the nets asked for takes 24 instructions, and each of its three
/// samples that has one 80 at most, so a word never more than 264: 8.7 million
/// instructions, 58 ms at one cycle each, for nets that move at every sample.
/// What a cycle count adds to that, for loads, branches and the flash's
/// cache, nobody has measured; five cycles an instruction, all of them at
/// their worst, are 288 ms. The scan `@vcd` makes for its next line (18
/// instructions a sample, one of them a division, 1.8 million in all) and the
/// ear's story, two readings of 1024 words, are shorter.
constexpr uint32_t stuck_us = 300'000;
constexpr uint64_t word_instructions = 24u + 3u * 80u;
static_assert(uint64_t{Engine::recording_words} * word_instructions * 5u / (partner::Rp2350::sys_hz / 1'000'000u) < stuck_us);

bool start() {
    using Chip = partner::Rp2350;
    return SysClock::init() && brio::Ticker::init(clock) && Chip::Block<0>::reset() && Chip::Block<1>::reset() &&
           Chip::Block<2>::reset() && brio::Dma::init() && House::init() && Led::output() &&
           brio::Watchdog::init(clock);
}

} // namespace

// ---- target glue ------------------------------------------------------------------
extern "C" void isr_usbctrl() { (void)Device::isr(); }
extern "C" void isr_uart0() { (void)Road::isr(); }
extern "C" void isr_systick() { brio::Ticker::tick(); }

int main() {
    if (!start()) {
        for (;;) {
        }
    }
    House::quiet();
    Engine::begin();
    brio::Watchdog::start(stuck_us);
    brio::enable_interrupts();
    brio::Tenuto<P, Device, Harness>::run();   // the device first
}
