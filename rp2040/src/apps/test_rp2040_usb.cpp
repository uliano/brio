// test_rp2040_usb - the reference bench suite for the RP2040's USB
// device controller (rp2040/usb.hpp over datasheet 4.1) under the
// device stack (util/usb/device.hpp) and the CDC ACM class
// (util/usb/cdc.hpp): enumeration against a real host, the port as a
// byte transport, the class requests, the bus reset.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// THE CONSOLE IS THE PROBE'S BRIDGE on UART0; the USB connector goes to
// the host, which is the other end of every measure: Linux enumerates
// the device (the pid.codes test identity 1209:0001), binds cdc-acm,
// and the host letters talk to /dev/ttyACM* with pyserial.
//
// What is exercised, letter by letter:
//   a  the controller and the enumeration, no host action needed: clk_usb
//      counted at 48 MHz, VBUS seen, the pull-up raised, then the host
//      does what a host does - the bus reset, the descriptors, the
//      address, the configuration - and the suite watches the state
//      reach CONFIGURED within a second, the address non-zero, the
//      setups counted, the class's endpoints armed
//
//   y  (HOST-ASSISTED, outside the all-key) ECHO: for ten seconds every
//      byte the host sends on the port comes back; the host end checks
//      the echo byte-exact and the letter reports the counts
//   j  (host-assisted) HALTS AND CLEARS: for twelve seconds every byte the
//      host sends comes back while the host halts and clears the bulk IN
//      and OUT by control requests, with a packet in flight and a queue
//      behind it, the device writing into one halt and reading into
//      another; the host judges the bytes (none lost, repeated or out of
//      order), the device counts them and the halts it saw
//   w  (host-assisted) THE LINE CODING AND DTR: the values as they
//      stand, ten seconds for the host to change them, the values
//      again; the verdict is that they moved
//   v  (host-assisted) THROUGHPUT, once the host has opened the port (DTR
//      up): the program side's masked window (util/usb/cdc_meter.hpp), three
//      seconds of the device pouring a counting pattern into the port as
//      fast as the host takes it, then two seconds counting what the host
//      pours in, the vector's entries and cycles of each phase beside the
//      rates, and the entries of each phase judged against its packets:
//      one a packet at least, a few more at most (the bounds are derived
//      beside the verdicts)
//   x  (host-assisted) TWO PORTS IN ONE DEVICE: the device restarted with a
//      second port on interfaces 2 and 3 (endpoints 3 and 4), enumerated
//      to CONFIGURED; fifteen seconds of port A echoing and port B
//      echoing each byte plus one, the host writing both; then the
//      one-port device back
//   u  A RECONNECT, no host action needed: the pull-up dropped for half
//      a second and raised again - the host's bus reset counted, the
//      device enumerated afresh and configured
//
// build: boards = pico,weact2040
// build: monitor_speed = 115200

#include <stdint.h>
#include <optional>
#include <span>

#include "rp2040/clock.hpp"
#include "rp2040/nvic.hpp"
#include "rp2040/pin.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/ticker.hpp"
#include "rp2040/timer.hpp"
#include "rp2040/uart.hpp"
#include "rp2040/usb.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "util/usb/cdc.hpp"
#include "util/usb/cdc_meter.hpp"
#include "util/usb/device.hpp"

namespace {

using namespace brio;

using P = Rp2040Platform<>;
using SysClock = Clock<ClockSource::pll, 125'000'000>;
constexpr SysClock clock;

constexpr UartPins console_pins{
    .tx = {0, PinFunction::uart},
    .rx = {1, PinFunction::uart},
};
using Serial = Uart<0, console_pins>;
constexpr Serial serial;

TestBench<Serial, 16> bench;

/// The cycle counter letter v's costs are read on: clk_sys, the kernel
/// tick and SysTick's position composed (cortexm/ticker.hpp). Two reads
/// of it are some tens of cycles, inside every figure.
struct CycleRulerSys {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<CycleRulerSys>);

/// The class's platform, its guard timed while letter v measures the
/// program side's masked window (util/usb/cdc_meter.hpp): a load and a
/// branch at each end of a guard otherwise, and nothing in the vector.
using CdcPlatform = MeteredGuard<P, CycleRulerSys>;
/// The vector's cost, letter v's: one meter around the stack's body.
IsrMeter<CycleRulerSys> usb_meter;

using Port = UsbCdcAcm<Usb, CdcPlatform, 0, 1, 2, 2048, 512>;

struct Descriptors {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count), Port::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static constexpr auto manufacturer = usb_string_descriptor("brio");
    static constexpr auto product = usb_string_descriptor("test_rp2040_usb");
    static constexpr auto serial_number = usb_string_descriptor("bench");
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
using Device = UsbDevice<Usb, Descriptors, Port>;

// LETTER x's DEVICE: the same port and a SECOND one on interfaces 2 and 3,
// its notification on endpoint 3 and its bulk pair on endpoint 4 - one
// configuration of four interfaces, the descriptors glued in order. Its
// serial number differs so that the host's by-id names do too.
using PortB = UsbCdcAcm<Usb, P, 2, 3, 4, 512, 512>;
struct Descriptors2 {
    static constexpr auto device = Descriptors::device;
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + Port::descriptor_bytes + PortB::descriptor_bytes,
                                          Port::interface_count + PortB::interface_count),
                   Port::descriptors, PortB::descriptors);
    static constexpr auto serial_number = usb_string_descriptor("bench2");
    static std::span<const uint8_t> string(uint8_t index) {
        return index == 3u ? std::span<const uint8_t>(serial_number) : Descriptors::string(index);
    }
};
using Device2 = UsbDevice<Usb, Descriptors2, Port, PortB>;
/// Which device the vector serves: letter x's two-port one while it runs.
volatile bool two_ports = false;

/// The ruler every wait and span here is read on (util/test_wait.hpp):
/// the system timer's microsecond count (rp2040/timer.hpp): one bus read,
/// legal in any context, which a clk_sys change does not move.
struct Ruler {
    static uint32_t now() { return Timer::now_low(); }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
static_assert(brio::CycleRuler<Ruler>);
bool within(uint32_t got, uint32_t want, uint32_t per_mille) {
    const uint32_t tol = static_cast<uint32_t>(static_cast<uint64_t>(want) * per_mille / 1000u);
    return got + tol >= want && got <= want + tol;
}
const char* state_name(UsbDeviceState s) {
    switch (s) {
    case UsbDeviceState::detached: return "detached";
    case UsbDeviceState::defaulted: return "default";
    case UsbDeviceState::addressed: return "addressed";
    case UsbDeviceState::configured: return "configured";
    }
    return "?";
}

/// The host's port opened: DTR raised by the open (pyserial raises it),
/// waited up to ten seconds, then 100 ms for the host's own start. A letter
/// that pours before the open counts the host's start in its window and
/// understates the device.
bool wait_host_open() {
    if (!wait_until<Ruler>([] { return Port::dtr(); }, 10'000'000u)) {
        return false;
    }
    spin_us<Ruler>(100'000u);
    return true;
}

/// A host letter's clean start: whatever a previous letter left in the
/// rings is dropped (the receive ring drained a byte a turn, the transmit
/// ring waited out), for at most a second, so the counts are this letter's
/// own. False when the port did not fall quiet: a host still streaming
/// into it, which the caller reports as a failed premise.
bool settle_port() {
    uint8_t b = 0;
    return brio::wait_until<Ruler>([&b] { return !Port::read_byte(b) && Port::tx_idle(); }, 1'000'000u);
}

/// Wait for the device to reach CONFIGURED; the microseconds it took, nothing on a time-out.
std::optional<uint32_t> wait_configured(uint32_t budget_us) {
    return brio::cycles_until<Ruler>([] { return Device::configured(); }, budget_us);
}

/// The answer of wait_configured() as the console prints it, 0 for a time-out.
uint32_t shown(const std::optional<uint32_t>& took) { return took ? *took : 0u; }

bool usb_up = false;

// =============================================================================
// a - the controller and the enumeration
// =============================================================================
void ta_enumerate() {
    Device::stop();
    Usb::release();
    const uint32_t t0 = Ruler::now();
    usb_up = Usb::init(clock);
    const uint32_t init_us = Ruler::now() - t0;
    const auto usb_hz = SysClock::count_hz(CountSource::clk_usb);
    print(serial, "  init: ", usb_up ? "ok" : "FAILED", " in ", init_us, " us; clk_usb counted ", usb_hz ? *usb_hz : 0u, " Hz, USB PLL locked=",
          PllUsb::locked(), ", VBUS detected=", Usb::vbus_detected(), ", connected=", Usb::connected(), ", pulled up=", Usb::pulled_up(), crlf);
    bench.verdict("the controller initializes with clk_usb counted at 48 MHz from the USB PLL, VBUS seen (forced: the boards wire no VBUS "
                  "pin), the pull-up still down",
                  usb_up && usb_hz && within(*usb_hz, usb_clk_hz, 1) && Usb::vbus_detected() && !Usb::pulled_up());
    bench.verdict("the descriptors: the device's 18 bytes, the configuration's 67 (two interfaces, three endpoints), four strings",
                  Descriptors::device.size() == 18u && Descriptors::configuration.size() == 67u && Descriptors::configuration[4] == 2u &&
                      Descriptors::string(3).size() == 12u && Descriptors::string(4).empty());

    const uint32_t stalls_before = Device::stalls();
    const uint32_t setups_before = Device::setups();
    Device::start();
    const auto took = wait_configured(1'500'000u);
    print(serial, "  start(): pull-up=", Usb::pulled_up(), "; the host took ", shown(took), " us to configure: state=", state_name(Device::state()),
          " address=", Device::address(), " resets=", Device::resets(), " setups=", Device::setups(), " stalls=", Device::stalls(),
          " last request=", Device::last_request(), " frame=", Usb::frame(), crlf);
    bench.verdict("start() raises the pull-up and the host enumerates the device to CONFIGURED within a second and a half",
                  Usb::pulled_up() && took.has_value() && Device::configured());
    bench.verdict("the host reset the bus at least once and assigned a non-zero address", Device::resets() >= 1u && Device::address() != 0u);
    bench.verdict("enumeration took at least the four requests a host must make, and the stall counter is small (a device qualifier or "
                  "a string the device has not are stalled by the rules)",
                  Device::setups() - setups_before >= 4u && Device::stalls() - stalls_before <= 8u);
    bench.verdict("the port is configured with its bulk OUT armed and nothing in flight",
                  Port::configured() && Port::out_armed() && !Port::in_armed() && Port::tx_idle());
    bench.verdict("the controller handed out the notification's buffer, the bulk OUT's two halves and the bulk IN's past endpoint zero's",
                  Usb::buffers_used() == Usb::buffers_start + 4u * 64u);
    print(serial, "  line coding as found: ", Port::line_coding().baud, "/", Port::line_coding().data_bits, "/", Port::line_coding().parity, "/",
          Port::line_coding().stop_bits, " dtr=", Port::dtr(), " coding changes=", Port::coding_changes(), " frames seen=", Usb::frame(), crlf);
    // Ten milliseconds of frames: the host's start-of-frame counter moves.
    const uint16_t f0 = Usb::frame();
    brio::spin_us<Ruler>(10'000);
    const uint16_t frames = static_cast<uint16_t>((Usb::frame() - f0) & 0x7FFu);
    bench.verdict("the host's start-of-frame counter advances a frame a millisecond", frames >= 9u && frames <= 11u);
    const uint32_t errors = Usb::take_errors();
    print(serial, "  SIE errors during enumeration: ", hex(errors), crlf);
    bench.verdict("no CRC, bit-stuff, overflow, timeout or data-sequence error", errors == 0u);
}

// =============================================================================
// y - echo (host-assisted)
// =============================================================================
void ty_echo() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    if (!settle_port()) {
        bench.verdict("the port falls quiet within a second before the echo starts", false);
        return;
    }
    print(serial, "  echoing every byte for 10 s: send a stream on the port now", crlf);
    const uint32_t rx0 = Port::rx_bytes();
    const uint32_t tx0 = Port::tx_bytes();
    const uint32_t t0 = Ruler::now();
    uint32_t echoed = 0;
    uint8_t buf[64];
    while (Ruler::now() - t0 < 10'000'000u) {
        uint32_t n = 0;
        while (n < sizeof buf && Port::read_byte(buf[n])) {
            ++n;
        }
        // Bounded by the letter's end: a host that stops taking the echo
        // fills the transmit ring, and the bytes not written stay uncounted.
        uint32_t written = 0;
        while (written < n && Ruler::now() - t0 < 11'000'000u) {
            written += Port::write_bulk(std::span<const uint8_t>(buf + written, n - written));
        }
        echoed += written;
    }
    const bool flushed = brio::wait_until<Ruler>([] { return Port::tx_idle(); }, 1'000'000u);
    print(serial, "  echoed ", echoed, " bytes (received ", Port::rx_bytes() - rx0, ", sent ", Port::tx_bytes() - tx0, "), overruns ",
          Port::rx_overruns(), ", SIE errors ", hex(Usb::take_errors()), flushed ? "" : "; the host left the last echo untaken", crlf);
    bench.verdict("every byte received went back, no overrun (the host end judges the bytes)",
                  echoed > 0u && flushed && Port::rx_bytes() - rx0 == echoed && Port::tx_bytes() - tx0 == echoed && Port::rx_overruns() == 0u);
}

// =============================================================================
// j - halts and clears over a running echo (host-assisted)
// =============================================================================
void tj_halts() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    if (!settle_port()) {
        bench.verdict("the port falls quiet within a second before the echo starts", false);
        return;
    }
    print(serial, "  echoing for 12 s while the host halts and clears the bulk pair: start the halt script now", crlf);
    const CdcHaltEcho seen = cdc_halt_echo<Port, Usb, Device, 2, 2, Ruler>(12);
    print_halt_echo(serial, seen);
    bench.verdict("every byte received went back through the halts, both directions were seen halted, and the stack "
                  "stalled no request (the host end judges the bytes)",
                  seen.whole() && Port::rx_overruns() == 0u);
}

// =============================================================================
// w - the line coding and DTR (host-assisted)
// =============================================================================
void tw_line() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    const UsbLineCoding before = Port::line_coding();
    const uint32_t changes = Port::coding_changes();
    const uint32_t states = Port::line_state_changes();
    print(serial, "  now: ", before.baud, "/", before.data_bits, "/", before.parity, "/", before.stop_bits, " dtr=", Port::dtr(),
          "; 10 s for the host to open the port at another rate and raise DTR", crlf);
    brio::spin_us<Ruler>(10'000'000);
    const UsbLineCoding after = Port::line_coding();
    print(serial, "  then: ", after.baud, "/", after.data_bits, "/", after.parity, "/", after.stop_bits, " dtr=", Port::dtr(), " rts=", Port::rts(),
          " coding changes ", changes, " -> ", Port::coding_changes(), ", line state changes ", states, " -> ", Port::line_state_changes(), crlf);
    bench.verdict("the host's SET_LINE_CODING landed through the control data stage and reads back", Port::coding_changes() > changes);
    bench.verdict("the host's SET_CONTROL_LINE_STATE landed: DTR raised", Port::line_state_changes() > states && Port::dtr());
}

// =============================================================================
// v - throughput (host-assisted)
// =============================================================================
void tv_throughput() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    if (!settle_port()) {
        bench.verdict("the port falls quiet within a second before the stream starts", false);
        return;
    }
    print(serial, "  device -> host for 3 s, from the port's open: read it now", crlf);
    if (!wait_host_open()) {
        bench.verdict("the host opens the port (DTR) within ten seconds", false);
        return;
    }
    uint8_t pattern[64];
    uint8_t next = 0;
    const CdcLaunchCosts launch = cdc_launch_costs<Port, CdcPlatform, CycleRulerSys>(next);
    print_launch_costs(serial, launch);
    bench.verdict("every launching write was taken whole; a packet that lies in one run of the ring took one guard, a "
                  "wrapped one two, each as the ring's byte position foretold, and both were met",
                  launch.all_taken && launch.as_placed && launch.in_run.writes != 0u && launch.wrapped.writes == launch.must_wrap &&
                      launch.wrapped.writes != 0u && launch.in_run.writes + launch.wrapped.writes == 32u);
    const uint32_t tx0 = Port::tx_bytes();
    const uint32_t in_entries0 = usb_meter.count();
    const uint32_t in_cycles0 = usb_meter.cycles();
    uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < 3'000'000u) {
        for (uint8_t i = 0; i < 64u; ++i) {
            pattern[i] = next++;
        }
        uint32_t written = 0;
        while (written < 64u && Ruler::now() - t0 < 3'000'000u) {
            written += Port::write_bulk(std::span<const uint8_t>(pattern + written, 64u - written));
        }
    }
    const bool flushed = brio::wait_until<Ruler>([] { return Port::tx_idle(); }, 1'000'000u);
    const uint32_t sent = Port::tx_bytes() - tx0;
    const uint32_t in_entries = usb_meter.count() - in_entries0;
    const uint32_t in_cycles = usb_meter.cycles() - in_cycles0;
    print(serial, "  sent ", sent, " bytes in 3 s: ", sent / 3000u, " KB/s",
          flushed ? "" : "; the host left the last packet untaken", crlf);
    print_vector_cost(serial, sent, in_entries, in_cycles);
    bench.verdict("the device pours more than 200 KB/s into the port", sent > 600'000u && flushed);
    // THE VECTOR'S COUNT OVER THE POUR, against `in_packets`, the
    // (sent + 63) / 64 the line above prints: no packet carries more than
    // 64 bytes, so the pour took that many packets at the least.
    //
    // At least one entry a packet - the bound that matters, which a meter
    // counting nothing fails. The bulk IN is single buffered, and the class
    // hands it its next packet only once take_events() has read and
    // cleared the last completion in BUFF_STATUS (rp2040/usb.hpp) - in the
    // entry that served it, or from the program once the port is idle: no
    // entry can see two completions of it. A 64-byte
    // packet also holds the wire 45.5 us at the least (546 bit times at
    // 12 Mbit/s: sync, PID, 512 data bits, CRC16, end of packet) against
    // the body's 12.0 us (1501 cycles at 125 MHz, the highest mean of a run
    // measured), so in practice no completion even waits behind another.
    // The window opens on an idle port (cdc_launch_costs() waits for it)
    // and is judged only when it closed on tx_idle(), the last completion
    // inside it.
    //
    // At most 6 more. The pour is exactly `in_packets` while the ring holds
    // a packet at every completion but the last, which it does: the
    // program refills it 64 bytes at a time, a write_bulk() of 11.4 to
    // 12.9 us at its least (the launch line's 1425 to 1614 cycles), and
    // that with the body's 12.0 us fits inside a packet's 45.5 us. Then the
    // zero-length packet that closes a pour ending on a full packet (1), a
    // launch packet and its zero-length one still in flight at the start
    // if the host took longer than cdc_launch_costs()'s last wait (2), and
    // one control transfer a host may send unasked: setup, data and
    // status (3).
    const uint32_t in_packets = (sent + 63u) / 64u;
    bench.verdict("the vector entered once for each packet poured, and at most 6 times more",
                  flushed && in_packets != 0u && in_entries >= in_packets && in_entries <= in_packets + 6u);

    print(serial, "  host -> device: write the port now, the two seconds count from the first byte", crlf);
    uint8_t b = 0;
    const bool started = brio::wait_until<Ruler>([&b] { return Port::read_byte(b); }, 5'000'000u);
    // The meter read before the byte count: an entry between the two is
    // counted with no bytes, never bytes with no entry.
    const uint32_t out_entries0 = usb_meter.count();
    const uint32_t out_cycles0 = usb_meter.cycles();
    const uint32_t rx0 = Port::rx_bytes();
    uint32_t drained = 0;
    t0 = Ruler::now();
    while (Ruler::now() - t0 < 2'000'000u) {
        if (Port::read_byte(b)) {
            ++drained;
        }
    }
    const uint32_t got = Port::rx_bytes() - rx0;
    const uint32_t out_entries = usb_meter.count() - out_entries0;
    const uint32_t out_cycles = usb_meter.cycles() - out_cycles0;
    print(serial, "  received ", got, " bytes in 2 s: ", got / 2000u, " KB/s, drained ", drained, ", overruns ", Port::rx_overruns(),
          started ? "" : "; no first byte within 5 s", crlf);
    print_vector_cost(serial, got, out_entries, out_cycles);
    bench.verdict("the device takes more than 200 KB/s from the port with no overrun",
                  started && got > 400'000u && Port::rx_overruns() == 0u);
    // THE VECTOR'S COUNT OVER THE DRAIN, against `out_packets`,
    // (got + 63) / 64, the fewest packets that carry `got`.
    //
    // At least one entry a packet. The bulk OUT is double buffered, but
    // take_events() reports one half a pass - the one the controller
    // filled first, its FULL bit the proof - and when both halves completed
    // the status bit sets itself again for the second (datasheet
    // 4.1.2.8.2), which takes an entry of its own; the body's 8.2 us (1023
    // cycles at 125 MHz) against a packet's 45.5 us leaves no completion
    // waiting in practice. The meter is read before rx_bytes() at the start
    // and after it at the end, so no packet in `got` lacks its entry.
    //
    // At most 7 more: the entries in the gap between the two reads at each
    // end, two at each since two halves stand armed (4), and one control
    // transfer a host may send unasked (3). This upper bound takes the
    // host's packets as whole: the host writes 4096-byte blocks, and every
    // received count of the runs measured is a multiple of 64 with as many
    // entries as packets; a host that sent short packets would raise the
    // count above it.
    const uint32_t out_packets = (got + 63u) / 64u;
    bench.verdict("the vector entered once for each packet drained, and at most 7 times more",
                  started && out_packets != 0u && out_entries >= out_packets && out_entries <= out_packets + 7u);
}

// =============================================================================
// u - a reconnect: the pull-up dropped and raised, the host enumerates again
// =============================================================================
void tu_reconnect() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    const uint32_t resets = Device::resets();
    const uint8_t address = Device::address();
    Device::stop();
    brio::spin_us<Ruler>(500'000);
    print(serial, "  stopped for 500 ms: state=", state_name(Device::state()), "; start() again...", crlf);
    Device::start();
    const auto took = wait_configured(2'000'000u);
    print(serial, "  resets ", resets, " -> ", Device::resets(), ", address ", address, " -> ", Device::address(), ", configured in ", shown(took), " us, state=",
          state_name(Device::state()), crlf);
    bench.verdict("dropping the pull-up detaches the device; raising it again brings the host's bus reset (counted) and a fresh enumeration",
                  Device::resets() > resets && took.has_value());
    bench.verdict("the port is configured again with its bulk OUT armed", Port::configured() && Port::out_armed());
}

// =============================================================================
// x - two ports in one device (host-assisted)
// =============================================================================
void tx_two_ports() {
    // The block is touched only once it is out of reset: brought up here
    // when letter a has not run, the one-port device stopped when it has.
    if (usb_up) {
        // A host letter's clean start, as y and v make theirs: port A is
        // the same port object in both devices, so whatever a previous
        // letter left in its rings (v's host stream outlasts v's count)
        // would be echoed into this letter's count and keep its bulk OUT
        // unarmed behind a full ring.
        if (!settle_port()) {
            bench.verdict("port A falls quiet within a second before the two-port device starts", false);
            return;
        }
        Device::stop();
        Device2::stop();
    } else {
        usb_up = Usb::init(clock);
    }
    brio::spin_us<Ruler>(500'000);
    two_ports = true;
    Device2::start();
    const auto took = brio::cycles_until<Ruler>([] { return Device2::configured(); }, 2'000'000u);
    print(serial, "  the two-port device: configuration ", Descriptors2::configuration.size(), " bytes, ",
          Descriptors2::configuration[4], " interfaces; configured in ", shown(took), " us, address ", Device2::address(),
          "; port A ", Port::configured(), ", port B ", PortB::configured(), crlf);
    bench.verdict("TWO PORTS IN ONE DEVICE: one configuration of four interfaces (125 bytes) enumerates to CONFIGURED "
                  "and both ports are configured with their bulk OUT armed",
                  took.has_value() && Descriptors2::configuration.size() == 125u && Descriptors2::configuration[4] == 4u &&
                      Port::configured() && PortB::configured() && Port::out_armed() && PortB::out_armed());
    print(serial, "  15 s: port A echoes every byte, port B every byte plus one - write both ports now", crlf);
    const uint32_t a0 = Port::rx_bytes();
    const uint32_t b0 = PortB::rx_bytes();
    uint32_t a_echo = 0;
    uint32_t b_echo = 0;
    const uint32_t t2 = Ruler::now();
    uint8_t buf[64];
    // The writes are bounded by the letter's end, a second past the window:
    // a host that stops taking one port's echo fills its transmit ring, and
    // the bytes not written stay uncounted.
    const auto open = [t2] { return Ruler::now() - t2 < 16'000'000u; };
    while (Ruler::now() - t2 < 15'000'000u) {
        uint32_t n = 0;
        while (n < sizeof buf && Port::read_byte(buf[n])) {
            ++n;
        }
        uint32_t w = 0;
        while (w < n && open()) {
            w += Port::write_bulk(std::span<const uint8_t>(buf + w, n - w));
        }
        a_echo += w;
        n = 0;
        while (n < sizeof buf && PortB::read_byte(buf[n])) {
            buf[n] = static_cast<uint8_t>(buf[n] + 1u);
            ++n;
        }
        w = 0;
        while (w < n && open()) {
            w += PortB::write_bulk(std::span<const uint8_t>(buf + w, n - w));
        }
        b_echo += w;
    }
    print(serial, "  port A echoed ", a_echo, " of ", Port::rx_bytes() - a0, ", port B ", b_echo, " of ",
          PortB::rx_bytes() - b0, "; overruns ", Port::rx_overruns(), " / ", PortB::rx_overruns(), ", SIE errors ",
          hex(Usb::take_errors()), crlf);
    bench.verdict("each port carried its own stream: both received and echoed every byte, no overrun (the host end "
                  "judges the bytes - port B's each one more)",
                  a_echo != 0u && b_echo != 0u && Port::rx_bytes() - a0 == a_echo && PortB::rx_bytes() - b0 == b_echo &&
                      Port::rx_overruns() == 0u && PortB::rx_overruns() == 0u);
    Device2::stop();
    brio::spin_us<Ruler>(500'000);
    two_ports = false;
    Device::start();
    const auto back = wait_configured(2'000'000u);
    bench.verdict("and the one-port device enumerates again after it", back.has_value() && Port::configured());
}

void banner() {
    print(serial, crlf, "test_rp2040_usb - the RP2040 USB device controller under the CDC ACM stack; the port on the host is the other end; clk_sys=",
          SysClock::hz, " Hz", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void isr_uart0() { (void)Serial::isr(); }
extern "C" void isr_systick() { brio::Ticker::tick(); }
extern "C" void isr_usbctrl() {
    usb_meter.enter();
    if (two_ports) {
        Device2::isr();
    } else {
        Device::isr();
    }
    usb_meter.leave();
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool timer_ok = brio::Timer::init(clock);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the controller, and the host enumerating the device", ta_enumerate);
    bench.letter('y', "echo for 10 s (host-assisted)", ty_echo, false);
    bench.letter('j', "halts and clears over a running echo (host-assisted)", tj_halts, false);
    bench.letter('w', "the line coding and DTR from the host (host-assisted)", tw_line, false);
    bench.letter('v', "throughput both ways (host-assisted)", tv_throughput, false);
    bench.letter('u', "a reconnect: the pull-up dropped and raised", tu_reconnect);
    bench.letter('x', "two ports in one device, an echo on each (host-assisted)", tx_two_ports, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL125" : "FAILED", " timer=", timer_ok ? "1us" : "FAILED",
                    " tick=", tick_ok ? "SysTick" : "FAILED", brio::crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else if (!bench.handle(static_cast<char>(c))) {
            brio::print(serial, "unknown letter (? for the menu)", brio::crlf);
        }
        bench.prompt();
    }
}
