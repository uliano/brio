// test_vx03_usb - the reference bench suite for the CH32V203's USB
// device controller (ch32vx03/usb.hpp over RM ch. 21) under the device
// stack (util/usb/device.hpp) and the CDC ACM class (util/usb/cdc.hpp):
// the enumeration a real host performs, the port as a byte transport,
// the class requests, a reconnect, and the packet-memory overflow that
// this family's whole power model is built on.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// THE CONSOLE IS THE PROBE'S UART, on USART1's own pads PA9/PA10, and
// THE BOARD'S USB-C IS THE THING UNDER TEST: a device being asked what
// it thinks of its host cannot answer over the connector the question
// is about. The host is the other end of every letter that needs one:
// Linux enumerates the device (the pid.codes test identity 1209:0001),
// binds cdc-acm, and a pyserial script drives /dev/ttyACM* while the
// letter watches this end. A host-assisted letter waits a BOUNDED time
// and then says it was skipped, so the all-key is green with the cable
// in and no script running. THE CABLE ITSELF IS NOT OPTIONAL: letters a
// and u need no host ACTION but they do need a host, and with the
// connector empty they fail and print an enumeration that never
// happened, which is this suite's way of reporting an unplugged cable.
//
// THE CLOCK IS 96 MHz AND THE CRYSTAL IS WHY. Full-speed USB wants its
// 48 MHz within 2500 ppm, and every HSI-rooted tree of this family
// measures four tenths of a per cent fast (the clock chapter) - nearly
// twice the allowance; so the tree is the board's 8 MHz crystal through
// the PLL at x12, whose USBPRE then halves it whole. 96 MHz is also one
// of the three bus rates the controller is measured good at, and it
// leaves PB1 at 48.
//
// THE LOOP IDLES, AND THAT IS WHAT A COUNT BOUGHT. In a sleep of any
// depth on this family no bus master but the core gets a cycle: an
// armed endpoint loses the host's bytes, the packet memory overflows,
// and an enumeration dies in its first control transfer
// (ch32vx03/bus_activity.hpp carries the measurements and the reasons).
// The rule that used to be written in prose - a program that uses USB
// never idles - is now a MECHANISM: an attached controller holds one
// count, and the platform's idle() returns at once while it stands. So
// this suite's loop calls idle() like any other program's loop, and
// letter a is what measures that the call costs nothing here. Letter d
// is the other face of the same fact: a bare wfi under traffic, which
// is the instruction the platform would not have taken, and the
// overflow counter climbing behind it.
//
// THE PADS. PA11 and PA12 (the connector's, which this block reaches
// through port A's clock), PA9/PA10 (the console) and PB2 (the LED,
// left undriven, as in every suite of this target). Nothing
// else is touched, and no wire is needed.
//
// What is exercised, letter by letter:
//   a  THE CONTROLLER AND THE ENUMERATION, no host action needed: the
//      block brought up with its 48 MHz and the pull-up still down,
//      then start() and what a host does with it - the bus reset, the
//      descriptors, the address, the configuration - watched to
//      CONFIGURED, the setups and the stalls counted, the class's
//      endpoints armed, the shared memory they spent, the frame counter
//      advancing, the overflow counter at zero (the bus error counter
//      printed beside it, a measurement of the wire), and THE BUS
//      COUNT at one with a thousand idle() calls costing nothing
//   u  A RECONNECT, no host action needed: the pull-up dropped for half
//      a second and raised again, the host's fresh bus reset counted and
//      the device enumerated anew
//   y  (host-assisted) ECHO: every byte the host sends comes back for
//      ten seconds, the host end judging it byte-exact
//   j  (host-assisted) HALTS AND CLEARS: for twelve seconds every byte the
//      host sends comes back while the host halts and clears the bulk IN
//      and OUT by control requests, with a packet in flight and a queue
//      behind it, the device writing into one halt and reading into
//      another; the host judges the bytes (none lost, repeated or out of
//      order), the device counts them and the halts it saw
//   w  (host-assisted) THE LINE CODING AND DTR: the values as they
//      stand, a window for the host to open the port at another frame,
//      the values again
//   v  (host-assisted) THROUGHPUT both ways, once the host has opened the
//      port (DTR up): the program side's masked window
//      (util/usb/cdc_meter.hpp), the device pouring and then draining as
//      fast as the host will take and give, the vector's entries and
//      cycles of each phase beside the rates, and the entries of each
//      phase judged against its packets: one a packet at least, a few
//      more at most (the bounds are derived beside the verdicts)
//   s  (host-assisted) SUSPEND AND RESUME: the bus idle long enough for
//      the controller to report a suspend (Linux's autosuspend on the
//      port's power/control), and the resume that ends it
//   k  THE USB DIVIDER AT 1, no host action needed: the tree rebuilt with
//      the PLL at 48 MHz on the crystal, USBPRE written /1, the device
//      enumerated on it - then the suite's 96 MHz again
//   h  (host-assisted) THE BULK HALT: the host's SET_FEATURE(ENDPOINT_HALT)
//      on both bulk directions, its CLEAR_FEATURE, the toggles and the
//      armed state after it, and one packet echoed after the clear
//   x  (host-assisted) TWO PORTS IN THE WHOLE 512 BYTES: Usbd<512> under a
//      device of two CDC ports, 464 bytes spent, port B's buffers above
//      the 384 line, both echoing
//   d  THE PACKET-MEMORY OVERFLOW: the counter this driver keeps -
//      which counts from init() and stands still in a healthy run -
//      and, with the host pouring, the finding staged on purpose with
//      a bare wfi, the counter read again, and the receive buffer's
//      own size halfword read out of the packet memory to show what a
//      lost packet leaves there and what the driver writes back
//
// The host end of y, w, v, s, d, h and x is
// private/tools/ch32vx03_usb_host.py, driven by hand one letter at a
// time: START THE LETTER HERE FIRST, then run the script inside the
// window the letter prints. The order matters for the two letters the
// host pours into: a host that is already pouring when the letter
// begins fills the receive ring before the letter is watching, and
// USB's own flow control then holds every byte behind it - the letter
// reports it as a skip.
//
// build: boards = v203c6,v203c8
// build: groups = auywvsd,hkxj
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/usart.hpp"
#include "ch32vx03/usb.hpp"
#include "kernel/time.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "util/usb/cdc.hpp"
#include "util/usb/cdc_meter.hpp"
#include "util/usb/device.hpp"

namespace {

using namespace brio;

using P = Ch32vx03Platform<>;
/// The board's 8 MHz crystal through the PLL: 96 MHz of HCLK, 48 of
/// PB1, and the USB divider halving the PLL whole (the file header).
using SysClock = Clock<ClockSource::pll, 96'000'000, 8'000'000>;
constexpr SysClock clock;

using Serial = Uart<1, P, 64, 128>;
constexpr Serial serial;

TestBench<Serial> bench;

/// The 384-byte budget, which is what is left of the shared memory when
/// the CAN controller takes its filter table (RM 21.2.1).
using Usb = Usbd<>;
/// The suite's ruler: HCLK cycles, the kernel tick and STK's position
/// composed (ch32vx03/ticker.hpp), at the suite's 96 MHz.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// The class's platform, its guard timed while letter v measures the
/// program side's masked window (util/usb/cdc_meter.hpp): a load and a
/// branch at each end of a guard otherwise, and nothing in the vector.
using CdcPlatform = MeteredGuard<P, Ruler>;
/// The vector's cost, letter v's: one meter around the stack's body.
IsrMeter<Ruler> usb_meter;

/// Interface 0, the notification on endpoint 1 and the bulk pair on 2,
/// the default rings.
using Port = UsbCdcAcm<Usb, CdcPlatform>;

struct Descriptors {
    static constexpr auto device =
        usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count),
                   Port::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static constexpr auto manufacturer = usb_string_descriptor("brio");
    static constexpr auto product = usb_string_descriptor("test_vx03_usb");
    static constexpr auto serial_number = usb_string_descriptor("ch32vx03");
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

/// LETTER x's DEVICE: the whole 512 bytes of the shared memory - a program
/// with no CAN may claim them (the file header of usb.hpp) - spent by TWO
/// ports, the second on interfaces 2 and 3 with its notification on
/// endpoint 3 and its bulk pair on 4. The table's 64, endpoint zero's 128
/// and two ports' 136 each are 464 bytes: more than the 384 the default
/// budget leaves, so the second port's buffers lie above that line. Its
/// serial number differs so the host's by-id names do too.
using Usb2 = Usbd<512>;
using Port2A = UsbCdcAcm<Usb2, P>;
using Port2B = UsbCdcAcm<Usb2, P, 2, 3, 4>;
struct Descriptors2 {
    static constexpr auto device = Descriptors::device;
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + Port2A::descriptor_bytes + Port2B::descriptor_bytes,
                                          Port2A::interface_count + Port2B::interface_count),
                   Port2A::descriptors, Port2B::descriptors);
    static constexpr auto serial_number = usb_string_descriptor("bench2");
    static std::span<const uint8_t> string(uint8_t index) {
        return index == 3u ? std::span<const uint8_t>(serial_number) : Descriptors::string(index);
    }
};
using Device2 = UsbDevice<Usb2, Descriptors2, Port2A, Port2B>;
/// Which device the vector serves: letter x's while it runs.
volatile bool two_ports = false;

/// LETTER k's TREE: the PLL at 48 MHz on the crystal, which USBPRE takes
/// whole - code 00, the divider no other letter of this target uses.
using Clock48 = Clock<ClockSource::pll, 48'000'000, 8'000'000>;
static_assert(Clock48::usb_divider == 1u && Clock48::usb_hz == usb_required_hz);
static_assert(SysClock::usb_divider == 2u);

// ---------------------------------------------------------------------------
// The rulers
// ---------------------------------------------------------------------------

/// The same ruler while letter k holds the tree at 48 MHz (the ticker is
/// re-initialized on that tree, so its cycles are 48 MHz cycles there).
struct Ruler48 {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return Clock48::hz; }
};

constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000UL;

/// Every byte of the console off the wire, bounded (a wedged console
/// shows as missing lines).
void console_drain() {
    (void)brio::console_drain<Ruler, Serial>();
}

/// The shared memory a configured CDC port spends: the table's 64 bytes
/// (eight entries of four halfwords), endpoint zero's two buffers of
/// the full-speed maximum, the notification's eight and the bulk pair's
/// two of 64.
constexpr uint16_t pma_configured = 64u + 2u * 64u + 8u + 2u * 64u;

/// The bulk pair's endpoint number - the class's default, which this
/// suite takes. A letter that looks into the packet memory has to name
/// the endpoint the way the hardware knows it, and the buffer table's
/// entry is four halfwords with the receive count the last of them.
constexpr uint8_t data_endpoint = 2;
constexpr uint16_t count_rx_offset = static_cast<uint16_t>(8u * data_endpoint + 6u);
/// The two fields of that halfword: the buffer's SIZE on top, and under
/// it the ten bits the hardware writes the received count into.
constexpr uint16_t count_rx_size = 0xFC00u;

const char* state_name(UsbDeviceState s) {
    switch (s) {
        case UsbDeviceState::detached: return "detached";
        case UsbDeviceState::defaulted: return "default";
        case UsbDeviceState::addressed: return "addressed";
        case UsbDeviceState::configured: return "configured";
    }
    return "?";
}

/// Wait on the kernel tick (a millisecond at both of the suite's rates:
/// the ticker is re-initialized with the tree) until `done` holds; the
/// milliseconds it took, at least one, or zero when the budget ran out.
template <typename F>
uint32_t wait_ms_until(F&& done, uint32_t budget_ms) {
    const uint32_t t0 = Ticker::millis();
    if (!brio::wait_ticks<P>(done, brio::ticks_from_ms<P>(budget_ms))) {
        return 0;
    }
    const uint32_t took = Ticker::millis() - t0;
    return took == 0u ? 1u : took;
}

/// Wait for the host to configure the device; the milliseconds it took,
/// or zero when the budget ran out.
uint32_t wait_configured(uint32_t budget_ms) {
    return wait_ms_until([] { return Device::configured(); }, budget_ms);
}

uint32_t wait_configured2(uint32_t budget_ms) {
    return wait_ms_until([] { return Device2::configured(); }, budget_ms);
}

/// A host letter's clean start: whatever a previous letter left in the
/// rings is dropped, so the counts belong to this letter alone. False
/// when the receive side never went quiet in half a second - a host
/// already pouring - and the letter then skips (the file header: USB's
/// own flow control holds every byte behind a ring filled before the
/// letter watched).
[[nodiscard]] bool settle_port() {
    uint8_t b = 0;
    return brio::wait_ticks<P>([&] { return !Port::read_byte(b) && Port::tx_idle(); },
                               brio::ticks_from_ms<P>(500u));
}

/// The skip a letter takes when settle_port() answered false.
void skip_pouring() {
    bench.skip("the host was already pouring when the letter began: start the letter first, "
               "then the script");
}

/// Is there a host at all? Every host-assisted letter asks first, so an
/// unplugged connector is a NAMED skip and never a hang or a false
/// verdict.
bool need_host() {
    if (Device::configured()) {
        return true;
    }
    bench.skip("the device is not configured, so no host is answering on the connector; plug "
               "the board's USB-C into the host and run letter a first");
    return false;
}

/// Wait for the host to send something on the port, a bounded wait; the
/// bytes it sent, or zero.
uint32_t wait_for_traffic(uint32_t budget_ms) {
    const uint32_t rx0 = Port::rx_bytes();
    if (!brio::wait_ticks<P>([&] { return Port::rx_bytes() != rx0; },
                             brio::ticks_from_ms<P>(budget_ms))) {
        return 0;
    }
    return Port::rx_bytes() - rx0;
}

/// Wait for the host to open the port (DTR up, the class's dtr()), then
/// 50 ms for its own start: a pour begun before the open counts the host's
/// start in its window and understates the device. The milliseconds it
/// took, or zero.
uint32_t wait_for_open(uint32_t budget_ms) {
    const uint32_t took = wait_ms_until([] { return Port::dtr(); }, budget_ms);
    if (took != 0u) {
        brio::spin_us<Ruler>(50'000u);
    }
    return took;
}

/// THE PORT EMPTIED, with the device stopped - the one moment
/// util/usb/cdc.hpp's discard() may run, and the only way its rings ever
/// empty: neither a bus reset nor stop() and start() touches them. A
/// letter that judges a FRESH enumeration starts from them empty, so what
/// an earlier letter's pour left in the receive ring - full, and the bulk
/// OUT left unarmed behind it, USB's own flow control - or in the transmit
/// ring is not judged as this letter's.
void fresh_port() { Port::discard(); }

// =============================================================================
// a - the controller, and the host enumerating the device
// =============================================================================
void ta_enumerate() {
    Device::stop();
    fresh_port();
    Usb::release();
    brio::spin_us<Ruler>(20'000u);

    brio::Stopwatch<Ruler> init_watch;
    init_watch.start();
    const bool up = Usb::init(clock);
    const uint32_t init_us = init_watch.elapsed() / cycles_per_us;
    print(serial, "  init: ", up ? "ok" : "FAILED", " in ", init_us,
          " us; the tree feeds the controller ", SysClock::usb_hz, " Hz with HCLK at ",
          SysClock::hz, "; pulled up=", Usb::pulled_up() ? 1 : 0,
          " bus masters=", P::bus_masters_active(), crlf);
    bench.verdict("the controller comes up on a tree that makes it exactly 48 MHz, with the "
                  "pull-up still down and no bus master counted - the host must not see a "
                  "device before the program can answer it",
                  up && SysClock::usb_hz == usb_required_hz && !Usb::pulled_up() &&
                      P::bus_masters_active() == 0u);
    bench.verdict("the descriptors: the device's 18 bytes, the configuration's 67 over two "
                  "interfaces, and four strings",
                  Descriptors::device.size() == 18u && Descriptors::configuration.size() == 67u &&
                      Descriptors::configuration[4] == 2u && !Descriptors::string(3).empty() &&
                      Descriptors::string(4).empty());

    const uint32_t setups_before = Device::setups();
    const uint32_t stalls_before = Device::stalls();
    Device::start();
    const uint32_t took = wait_configured(1500u);
    print(serial, "  start(): pulled up=", Usb::pulled_up() ? 1 : 0, " bus masters=",
          P::bus_masters_active(), "; the host took ", took, " ms: state=",
          state_name(Device::state()), " address=", Device::address(), " resets=",
          Device::resets(), " setups=", Device::setups(), " stalls=", Device::stalls(),
          " last request=", hex(Device::last_request()), " frame=", Usb::frame(), crlf);
    bench.verdict("start() raises the pull-up and the host enumerates the device to CONFIGURED "
                  "within a second and a half",
                  Usb::pulled_up() && took != 0u && Device::configured());
    bench.verdict("the host reset the bus at least once and assigned a non-zero address",
                  Device::resets() >= 1u && Device::address() != 0u);
    // The stalls are printed, not judged: which requests a host makes,
    // and so how many the rules stall (a device qualifier, a string this
    // device has not), is the host's and no figure bounds it.
    print(serial, "  this enumeration: ", Device::setups() - setups_before, " SETUP(s), ",
          Device::stalls() - stalls_before, " stalled by the rules", crlf);
    bench.verdict("the enumeration took at least the four requests a host must make (the "
                  "device descriptor, SET_ADDRESS, the configuration, SET_CONFIGURATION)",
                  Device::setups() - setups_before >= 4u);
    bench.verdict("the port is configured with its bulk OUT armed and nothing in flight",
                  Port::configured() && Port::out_armed() && !Port::in_armed() && Port::tx_idle());

    print(serial, "  packet memory: ", Usb::buffer_used(), " of ", Usb::buffer_used() +
          Usb::buffer_free(), " bytes spent, ", Usb::buffer_free(), " free", crlf);
    bench.verdict("the table, endpoint zero's two buffers and the class's three came out of the "
                  "384 bytes the CAN filter table leaves",
                  Usb::buffer_used() == pma_configured &&
                      Usb::buffer_used() + Usb::buffer_free() == 384u);

    const uint16_t f0 = Usb::frame();
    brio::spin_us<Ruler>(10'000u);
    const uint16_t frames = static_cast<uint16_t>((Usb::frame() - f0) & 0x07FFu);
    print(serial, "  the host's frame counter advanced ", frames, " in 10 ms; line coding ",
          Port::line_coding().baud, "/", Port::line_coding().data_bits, "/",
          Port::line_coding().parity, "/", Port::line_coding().stop_bits, " dtr=",
          Port::dtr() ? 1 : 0, crlf);
    // THE BOUND: a full-speed host sends a frame every 1.000 ms within
    // 500 ppm (USB 2.0, 7.1.12) and the window is 10 ms on the crystal's
    // ruler (100 ppm) plus a turn, so it spans 9.994 to 10.007 frame
    // periods, and a counter read at both ends moves by the floor or the
    // ceiling of that: 9 to 11.
    bench.verdict("the host's start-of-frame counter advances a frame a millisecond: 9 to 11 "
                  "in 10 ms",
                  frames >= 9u && frames <= 11u);
    // THE BUS ERROR COUNT IS A MEASUREMENT, NOT A VERDICT. ERR counts
    // the packets the block saw arrive damaged (a missing handshake, a
    // CRC, a bit-stuffing or a frame-format error); RM 21.3.2 says a
    // program may ignore them because the block and the host both
    // retransmit, and offers the count as a gauge of the wire's quality.
    // A non-zero count here says what the cable and the host did and
    // nothing of this driver, so it is printed; the overflow - a packet
    // the block took and could not store - stays the verdict.
    print(serial, "  bus errors (a measurement of the wire, RM 21.3.2)=", Usb::errors(),
          " packet-memory overflows=", Usb::overruns(), crlf);
    bench.verdict("no packet-memory overflow through the whole enumeration",
                  Usb::overruns() == 0u);

    // THE COUNT, AND THE IDLE PATH IT GOVERNS. A thousand calls at a
    // count of one are a thousand returns; the same thousand at zero
    // would be a thousand tick periods, because that is when this core
    // is next woken.
    const uint8_t masters = P::bus_masters_active();
    const uint32_t overruns_before = Usb::overruns();
    const uint32_t t0 = Ticker::millis();
    for (uint16_t i = 0; i < 1000u; ++i) {
        P::CriticalSection cs;   // the kernel enters idle() masked
        P::idle();
    }
    const uint32_t idle_ms = Ticker::millis() - t0;
    // The time is printed, not judged: the loop is thirteen instructions
    // a turn in the release listing, two of them CSR accesses, and no
    // cycle figure for those is written where a bound could cite it. The
    // count the idle path reads is what the verdict judges.
    print(serial, "  bus masters=", masters, "; a thousand idle() calls took ", idle_ms,
          " ms (a thousand tick periods is what they would cost at a count of zero)", crlf);
    bench.verdict("the attached controller counts itself one bus master, so the kernel's idle "
                  "path returns at once instead of sleeping - and the port survives a loop "
                  "that idles, which is what the count is for",
                  masters == 1u && Device::configured() && Usb::overruns() == overruns_before);
}

// =============================================================================
// u - a reconnect: the pull-up dropped and raised
// =============================================================================
void tu_reconnect() {
    if (!Device::configured()) {
        bench.skip("the device is not configured, so there is nothing to detach; run letter a "
                   "first");
        return;
    }
    const uint32_t resets = Device::resets();
    const uint8_t address = Device::address();

    Device::stop();
    print(serial, "  stopped: pulled up=", Usb::pulled_up() ? 1 : 0, " state=",
          state_name(Device::state()), " bus masters=", P::bus_masters_active(), crlf);
    bench.verdict("stop() drops the pull-up, which detaches the device and gives its bus-master "
                  "count back - a program with no host attached may sleep again",
                  !Usb::pulled_up() && P::bus_masters_active() == 0u &&
                      Device::state() == UsbDeviceState::detached);

    brio::spin_us<Ruler>(500'000u);
    fresh_port();
    Device::start();
    const uint32_t took = wait_configured(2000u);
    print(serial, "  re-attached: resets ", resets, " -> ", Device::resets(), ", address ",
          address, " -> ", Device::address(), ", configured in ", took, " ms, state=",
          state_name(Device::state()), " bus masters=", P::bus_masters_active(), crlf);
    bench.verdict("raising the pull-up again brings the host's bus reset (counted) and a fresh "
                  "enumeration, and the count is held once more",
                  Device::resets() > resets && took != 0u && P::bus_masters_active() == 1u);
    bench.verdict("the port is configured again with its bulk OUT armed",
                  Port::configured() && Port::out_armed());
}

// =============================================================================
// y - echo (host-assisted)
// =============================================================================
void ty_echo() {
    if (!need_host()) {
        return;
    }
    if (!settle_port()) {
        skip_pouring();
        return;
    }
    print(serial, "  10 s of echo: run the script's y now, or nothing comes and this letter "
                  "says so", crlf);
    const uint32_t rx0 = Port::rx_bytes();
    const uint32_t tx0 = Port::tx_bytes();
    const uint32_t overruns = Port::rx_overruns();
    if (wait_for_traffic(10000u) == 0u) {
        bench.skip("the host sent nothing in ten seconds (the host end is the bench's USB "
                   "script)");
        return;
    }

    // Ten seconds of echo and then a tail: the host's last chunk can
    // still be in the ring when the window closes, and a byte received
    // after the clock ran out is not a byte the port lost.
    uint32_t echoed = 0;
    uint8_t buf[64];
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 10500u) {
        uint32_t n = 0;
        while (n < sizeof buf && Port::read_byte(buf[n])) {
            ++n;
        }
        uint32_t written = 0;
        while (written < n) {
            written += Port::write_bulk(std::span<const uint8_t>(buf + written, n - written));
        }
        echoed += n;
    }
    while (!Port::tx_idle() && Ticker::millis() - t0 < 11500u) {
    }
    print(serial, "  echoed ", echoed, " bytes of the ", Port::rx_bytes() - rx0,
          " received (", Port::tx_bytes() - tx0, " sent), overruns ",
          Port::rx_overruns() - overruns, ", bus errors ", Usb::errors(), ", overflows ",
          Usb::overruns(), crlf);
    bench.verdict("every byte the host sent came back and none was dropped on the way in - the "
                  "host end is what judges the bytes themselves",
                  echoed > 0u && Port::rx_bytes() - rx0 == echoed &&
                      Port::tx_bytes() - tx0 == echoed && Port::rx_overruns() == overruns);
}

// =============================================================================
// j - halts and clears over a running echo (host-assisted)
// =============================================================================
void tj_halts() {
    if (!need_host()) {
        return;
    }
    if (!settle_port()) {
        skip_pouring();
        return;
    }
    print(serial, "  echoing for 12 s while the host halts and clears the bulk pair: run the script's j now", crlf);
    const CdcHaltEcho seen = cdc_halt_echo<Port, Usb, Device, data_endpoint, data_endpoint, Ruler>(12);
    print_halt_echo(serial, seen);
    bench.verdict("every byte received went back through the halts, both directions were seen halted, and the stack "
                  "stalled no request (the host end judges the bytes)",
                  seen.whole() && Port::rx_overruns() == 0u);
}

// =============================================================================
// w - the line coding and DTR (host-assisted)
// =============================================================================
void tw_line() {
    if (!need_host()) {
        return;
    }
    const UsbLineCoding before = Port::line_coding();
    const uint32_t codings = Port::coding_changes();
    const uint32_t states = Port::line_state_changes();
    print(serial, "  now: ", before.baud, "/", before.data_bits, "/", before.parity, "/",
          before.stop_bits, " dtr=", Port::dtr() ? 1 : 0, " rts=", Port::rts() ? 1 : 0,
          "; 15 s for the host to open the port at another frame and raise DTR", crlf);

    (void)wait_ms_until([&] { return Port::coding_changes() != codings &&
                                     Port::line_state_changes() != states; },
                        15000u);   // judged below on the counters themselves
    const UsbLineCoding after = Port::line_coding();
    print(serial, "  then: ", after.baud, "/", after.data_bits, "/", after.parity, "/",
          after.stop_bits, " dtr=", Port::dtr() ? 1 : 0, " rts=", Port::rts() ? 1 : 0,
          "; coding changes ", codings, " -> ", Port::coding_changes(), ", line state changes ",
          states, " -> ", Port::line_state_changes(), crlf);
    if (Port::coding_changes() == codings && Port::line_state_changes() == states) {
        bench.skip("the host neither set a line coding nor moved a control line in fifteen "
                   "seconds");
        return;
    }
    bench.verdict("the host's SET_LINE_CODING arrives through the control endpoint's OUT data "
                  "stage and reads back as the host sent it",
                  Port::coding_changes() > codings);
    bench.verdict("the host's SET_CONTROL_LINE_STATE arrives in the setup packet's value field: "
                  "DTR raised",
                  Port::line_state_changes() > states && Port::dtr());
    print(serial, "  and the coding is REPORTED and not obeyed: a virtual port has no baud "
                  "rate, and this console - a real UART at its own 115200 - is the proof that "
                  "nothing was rebased",
          crlf);
}

// =============================================================================
// v - throughput both ways (host-assisted)
// =============================================================================
void tv_throughput() {
    if (!need_host()) {
        return;
    }
    if (!settle_port()) {
        skip_pouring();
        return;
    }
    print(serial, "  3 s of the device pouring once the host opens the port: run the script's v "
                  "now",
          crlf);
    if (wait_for_open(10000u) == 0u) {
        bench.skip("the host never opened the port");
        return;
    }
    uint8_t pattern[64];
    uint8_t next = 0;
    const CdcLaunchCosts launch = cdc_launch_costs<Port, CdcPlatform, Ruler>(next);
    const uint32_t tx0 = Port::tx_bytes();
    const uint16_t in_errors0 = Usb::errors();
    const uint16_t in_overflows0 = Usb::overruns();
    const uint32_t in_entries0 = usb_meter.count();
    const uint32_t in_cycles0 = usb_meter.cycles();
    uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 3000u) {
        for (uint8_t i = 0; i < 64u; ++i) {
            pattern[i] = next++;
        }
        uint32_t written = 0;
        while (written < 64u && Ticker::millis() - t0 < 3000u) {
            written += Port::write_bulk(std::span<const uint8_t>(pattern + written, 64u - written));
        }
    }
    while (!Port::tx_idle() && Ticker::millis() - t0 < 4000u) {
    }
    const bool flushed = Port::tx_idle();
    const uint32_t sent = Port::tx_bytes() - tx0;
    const uint32_t in_entries = usb_meter.count() - in_entries0;
    const uint32_t in_cycles = usb_meter.cycles() - in_cycles0;
    const uint32_t in_flags = static_cast<uint32_t>(static_cast<uint16_t>(Usb::errors() - in_errors0)) +
                              static_cast<uint32_t>(static_cast<uint16_t>(Usb::overruns() - in_overflows0));
    print(serial, "  the device sent ", sent, " bytes in 3 s = ", sent / 3000u, " KB/s",
          flushed ? "" : "; the host left the last packet untaken", crlf);
    // A host that reads nothing lets one packet out - the one submitted
    // and never collected - and tx_bytes() counts what was handed to the
    // controller (util/usb/cdc.hpp), so more than a packet is a host
    // reading.
    if (sent <= Port::packet) {
        bench.skip("no host read the port: the transmit ring filled and stayed full, which is "
                   "what this count is");
        return;
    }

    print_launch_costs(serial, launch);
    bench.verdict("every launching write was taken whole; a packet that lies in one run of the ring took one guard, a "
                  "wrapped one two, each as the ring's byte position foretold, and both were met",
                  launch.all_taken && launch.as_placed && launch.in_run.writes != 0u && launch.wrapped.writes == launch.must_wrap &&
                      launch.wrapped.writes != 0u && launch.in_run.writes + launch.wrapped.writes == 32u);
    print_vector_cost(serial, sent, in_entries, in_cycles);
    // THE VECTOR'S COUNT OVER THE POUR, against `in_packets`, the
    // (sent + 63) / 64 the line above prints: no packet carries more than
    // 64 bytes, so the pour took that many packets at the least.
    //
    // At least one entry a packet - the bound that matters, which a meter
    // counting nothing fails. take_events() serves the flags in a loop, but
    // the bulk IN is single buffered, the block leaves it at NAK after each
    // completion (RM 21.2.2), and the class arms it with its next packet
    // only once take_events() has returned (ch32vx03/usb.hpp) - in the
    // stack's dispatch that follows it, or from the program once the port
    // is idle: no entry can see two completions of it. A 64-byte packet also holds
    // the wire 45.5 us at the least (546 bit times at 12 Mbit/s: sync, PID,
    // 512 data bits, CRC16, end of packet) against the body's 12.5 us (1201
    // cycles at 96 MHz, the highest mean of a run measured), so in practice
    // no completion even waits behind another. The window opens on an idle
    // port (cdc_launch_costs() waits for it) and is judged only when it
    // closed on tx_idle(), the last completion inside it.
    //
    // At most 6 more, and one for each error or packet-memory overflow
    // flag the window raised (an ERR or a PMAOVR served alone takes an
    // entry; counted). The pour is exactly `in_packets` while the ring
    // holds a packet at every completion but the last, which it does: the
    // program refills it 64 bytes at a time, a write_bulk() whose least is
    // 12.5 us or less (the launch line's 1096 to 1198 cycles), and that
    // with the body's 12.5 us fits inside a packet's 45.5 us. Then the
    // zero-length packet that closes a pour ending on a full packet (1), a
    // launch packet and its zero-length one still in flight at the start
    // if the host took longer than cdc_launch_costs()'s last wait (2), and
    // one control transfer a host may send unasked: setup, data and status
    // (3).
    const uint32_t in_packets = (sent + 63u) / 64u;
    bench.verdict("the vector entered once for each packet poured, and at most 6 times more besides the "
                  "error and overflow flags",
                  flushed && in_packets != 0u && in_entries >= in_packets && in_entries <= in_packets + 6u + in_flags);

    print(serial, "  now the other way: the two seconds count from the host's first byte", crlf);
    if (wait_for_traffic(5000u) == 0u) {
        bench.skip("the host poured nothing back in five seconds: the second half is not "
                   "measured");
        return;
    }
    // The meter read before the byte count: an entry between the two is
    // counted with no bytes, never bytes with no entry.
    const uint16_t out_errors0 = Usb::errors();
    const uint16_t out_overflows0 = Usb::overruns();
    const uint32_t out_entries0 = usb_meter.count();
    const uint32_t out_cycles0 = usb_meter.cycles();
    const uint32_t rx0 = Port::rx_bytes();
    const uint32_t overruns = Port::rx_overruns();
    uint8_t b = 0;
    uint32_t drained = 0;
    t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 2000u) {
        if (Port::read_byte(b)) {
            ++drained;
        }
    }
    const uint32_t got = Port::rx_bytes() - rx0;
    const uint32_t out_entries = usb_meter.count() - out_entries0;
    const uint32_t out_cycles = usb_meter.cycles() - out_cycles0;
    const uint32_t out_flags = static_cast<uint32_t>(static_cast<uint16_t>(Usb::errors() - out_errors0)) +
                               static_cast<uint32_t>(static_cast<uint16_t>(Usb::overruns() - out_overflows0));
    print(serial, "  the device took ", got, " bytes in 2 s = ", got / 2000u, " KB/s, drained ",
          drained, ", overruns ", Port::rx_overruns() - overruns, ", overflows ", Usb::overruns(),
          crlf);
    print_vector_cost(serial, got, out_entries, out_cycles);
    bench.verdict("the device drains what the host pours with no ring overrun - the OUT "
                  "endpoint is re-armed only while a whole packet fits, so USB's own NAK is the "
                  "flow control",
                  got > 0u && Port::rx_overruns() == overruns);
    // THE VECTOR'S COUNT OVER THE DRAIN, against `out_packets`,
    // (got + 63) / 64, the fewest packets that carry `got`.
    //
    // At least one entry a packet: the bulk OUT is single buffered, the
    // block leaves it at NAK after each completion (RM 21.2.2), and the
    // class arms it again only in the stack's dispatch after
    // take_events() has returned, or from the program when the ring has
    // room - so no entry can see two of its completions; the body's 14.3 us
    // (1368 cycles at 96 MHz) against a packet's 45.5 us leaves no packet
    // waiting in practice. The meter is read before rx_bytes() at the
    // start and after it at the end, so no packet in `got` lacks its
    // entry.
    //
    // At most 5 more, and one for each error or packet-memory overflow
    // flag the window raised (counted): the entry in the gap between the
    // two reads at each end, one at each since one buffer stands armed
    // (2), and one control transfer a host may send unasked (3). This
    // upper bound takes the host's packets as whole: the host writes
    // 4096-byte blocks, and every received count of the runs measured is a
    // multiple of 64 with as many entries as packets; a host that sent
    // short packets would raise the count above it.
    const uint32_t out_packets = (got + 63u) / 64u;
    bench.verdict("the vector entered once for each packet drained, and at most 5 times more besides the "
                  "error and overflow flags",
                  out_packets != 0u && out_entries >= out_packets && out_entries <= out_packets + 5u + out_flags);
}

// =============================================================================
// s - suspend and resume (host-assisted)
// =============================================================================
void ts_suspend() {
    if (!need_host()) {
        return;
    }
    const uint32_t suspends = Device::suspends();
    const uint32_t resumes = Device::resumes();
    print(serial, "  suspends=", suspends, " resumes=", resumes,
          "; 20 s for the host to let the port suspend (the script's s asks the kernel for it)",
          crlf);

    if (wait_ms_until([&] { return Device::suspends() != suspends; }, 20000u) == 0u) {
        bench.skip("this host did not let the bus go idle for three milliseconds in twenty "
                   "seconds; what would measure it is a host whose port may autosuspend, or a "
                   "hub whose downstream port can be suspended by hand");
        return;
    }
    const uint8_t masters = P::bus_masters_active();
    print(serial, "  suspended: the controller reported the bus going idle as a suspend event; "
                  "suspends=", Device::suspends(), " bus masters=", masters,
          "; 20 s for the resume", crlf);
    bench.verdict("a suspended controller still holds its bus-master count, which is deliberate: "
                  "the count is held from the pull-up to the detach, and what a suspended "
                  "controller would let the core sleep through is a question for a meter",
                  masters == 1u);

    if (wait_ms_until([&] { return Device::resumes() != resumes; }, 20000u) == 0u) {
        bench.skip("the resume did not come in twenty seconds; the port may need touching at "
                   "the host end");
        return;
    }
    brio::spin_us<Ruler>(200'000u);
    print(serial, "  resumed: resumes=", Device::resumes(), " state=", state_name(Device::state()),
          " frame=", Usb::frame(), " errors=", Usb::errors(), " overflows=", Usb::overruns(), crlf);
    bench.verdict("the resume is reported and the port is carrying frames again, configured as "
                  "it was",
                  Device::resumes() > resumes && Device::configured() && Port::configured());
}

// =============================================================================
// d - the packet-memory overflow counter
// =============================================================================
void td_overflow() {
    // THE COUNTER IS THE ATTACHMENT'S, so what this letter judges is a
    // WINDOW and not the total: an overflow staged here stands in the
    // count until the block is brought up again (letter a does that),
    // and a letter that judged the total would fail on its second run
    // for a reason that is the measurement itself.
    const uint32_t standing = Usb::overruns();
    print(serial, "  overflows=", standing, " bus errors=", Usb::errors(), " resets=",
          Device::resets(), " setups=", Device::setups(), " bus masters=",
          P::bus_masters_active(), crlf);
    print(serial, "  the counter saturates rather than wrapping, because a counter that wrapped "
                  "would report a healthy bus; the driver counts the event and re-arms the "
                  "receiver over a whole buffer, because the overflowed reception leaves its "
                  "COUNT where the buffer's SIZE was; the packet is not acknowledged, so the "
                  "host sends it again, a bulk packet as well as a control one (RM 21.3.2: only "
                  "an isochronous packet is lost) - the counter counts failed attempts, not "
                  "lost bytes",
          crlf);
    brio::spin_us<Ruler>(100'000u);
    bench.verdict("the packet-memory overflow counter does not move on a device the core stays "
                  "awake for",
                  Usb::overruns() == standing);

    if (!Device::configured()) {
        bench.skip("staging an overflow wants a host pouring bytes into a configured port");
        return;
    }
    if (!settle_port()) {
        skip_pouring();
        return;
    }
    print(serial, "  to stage one: run the script's d now (it pours for twenty seconds; this "
                  "letter waits six for the first byte)", crlf);
    if (wait_for_traffic(6000u) == 0u) {
        bench.skip("the host poured nothing in six seconds, so the counter's other side is not "
                   "measured here");
        return;
    }

    // AWAKE FIRST, as the reference: the same span, the same pour, the
    // core draining the ring as fast as the host fills it.
    uint8_t b = 0;
    uint32_t awake = 0;
    uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 50u) {
        if (Port::read_byte(b)) {
            ++awake;
        }
    }
    const uint32_t overruns_before = Usb::overruns();
    const uint32_t repairs_before = Usb::rx_repairs();
    const uint32_t dropped_before = Usb::rx_dropped();
    const uint32_t rx_before = Port::rx_bytes();

    // THEN ASLEEP, WITH THE BARE INSTRUCTION. The platform's idle()
    // would not sleep here at all - the attached controller's count
    // forbids it - which is exactly the mechanism this letter is
    // staging the reason for. So the sleep is written out: a wfi with
    // interrupts ENABLED, woken by the tick and by the controller's own
    // vector and going back to sleep between them. This is an
    // instrument and not an idiom; no driver and no program of this
    // stratum writes it.
    //
    // AND IT IS A TRUE WFI HERE. The platform arms WFITOWFE only on the
    // path that sleeps, and it does not take that path while a bus
    // master is counted - so the bit is clear with the controller
    // attached. If it were set the instruction would return at once,
    // the core would stay awake and the counter would not move: the
    // verdict below would FAIL, which is the safe direction for a bit
    // this program cannot see.
    t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 50u) {
        __asm__ volatile("wfi" ::: "memory");
    }
    const uint32_t overflowed = Usb::overruns() - overruns_before;
    const uint32_t arrived = Port::rx_bytes() - rx_before;
    print(serial, "  50 ms awake took ", awake, " bytes; 50 ms of wfi under the same pour took ",
          arrived, " and counted ", overflowed, " packet-memory overflows", crlf);
    // THE COUNTER IS THE MEASUREMENT AND THE BYTES ARE NOT: nothing
    // drains the receive ring while the core sleeps, so a full ring
    // would stop the bytes too, by flow control and not by loss. What
    // only a lost packet explains is the overflow.
    //
    // Printed, not judged: that the controller cannot reach its packet
    // memory while the core sleeps is what this die does under a bare
    // wfi, and no chapter writes it - the platform's contract is that its
    // idle() does not sleep while the controller is attached, which
    // letter c of test_vx03_sleep judges.
    print(serial, "  FINDING: ", overflowed > 0u ? "A SLEEPING CORE COST THE CONTROLLER ITS "
                  "PACKET MEMORY: the sleeping window counted overflows under the pour the awake "
                  "one carried" : "the sleeping window counted NO overflow under the pour", crlf);

    // WHAT THE OVERFLOW DID TO THE ENDPOINT. The halfword that carries
    // the buffer's size is the one the hardware writes the received
    // count into, and a packet that never completes raises no
    // completion for any layer to answer - so without the driver's
    // repair this endpoint would be armed over a buffer of zero blocks
    // and would lose every packet after the first, for ever.
    const uint16_t count_rx = usbd_pma(count_rx_offset);
    print(serial, "  the bulk OUT buffer's COUNTn_RX reads ", hex(count_rx), ": its size field ",
          hex(static_cast<uint16_t>(count_rx & count_rx_size)), " where a whole ", Port::packet,
          "-byte buffer is ", hex(usbd_count_rx_for(Port::packet)), ", and a count of ",
          count_rx & 0x03FFu, " in the ten bits under it", crlf);
    bench.verdict("the driver writes that size back on every overflow, so the receiver is armed "
                  "over a whole buffer again and not over the zero blocks a lost packet leaves",
                  (count_rx & count_rx_size) == usbd_count_rx_for(Port::packet));

    // AND IT RECOVERS, which is the other half of the answer: the
    // driver counts and carries on, and the port is a port again as
    // soon as the core is awake.
    const uint32_t settled = Usb::overruns();
    uint32_t after = 0;
    t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 200u) {
        if (Port::read_byte(b)) {
            ++after;
        }
    }
    print(serial, "  awake again: ", after, " bytes in 200 ms, overflows ", settled, " -> ",
          Usb::overruns(), ", state=", state_name(Device::state()), crlf);
    // WHICH REPAIR THE RUN REACHED, printed and not judged: how often the
    // sleeping window leaves a wiped size behind is the die's and the
    // host's timing, a rate the runs report. A repair is a receiver whose
    // size field the driver found wiped and wrote back; a drop is a
    // reception that completed over a wiped field and was not handed on.
    print(serial, "  the driver's repairs in the window: ", Usb::rx_repairs() - repairs_before,
          " size fields written back, ", Usb::rx_dropped() - dropped_before,
          " receptions dropped over a wiped size", crlf);
    bench.verdict("the driver counts the overflow and carries on: with the core awake the port "
                  "takes bytes again, still configured, and the counter stops climbing",
                  after > 0u && Usb::overruns() == settled && Device::configured());
}


// =============================================================================
// k - the USB divider at 1: the PLL at 48 MHz
// =============================================================================
void tk_divider() {
    Device::stop();
    fresh_port();
    Usb::release();
    brio::spin_us<Ruler>(20'000u);
    console_drain();   // the console is rebuilt on the new tree below
    const uint8_t code96 = Rcc::usb_prescaler();
    // The whole tree again at 48 MHz, the console and the tick rebuilt on
    // it, the controller brought up under it and the pull-up raised.
    const bool tree = Clock48::init();
    (void)Serial::init(Clock48{}, 115200);
    (void)Ticker::init(Clock48{});
    const uint8_t code48 = Rcc::usb_prescaler();
    const bool up = Usb::init(Clock48{});
    Device::start();
    const uint32_t took = wait_configured(2000u);
    const uint16_t f0 = Usb::frame();
    brio::spin_us<Ruler48>(10'000u);   // the tree is at 48 MHz here
    const uint16_t frames = static_cast<uint16_t>((Usb::frame() - f0) & 0x07FFu);
    const uint32_t errors = Usb::errors();
    const uint32_t overruns = Usb::overruns();
    const bool port_ok = Port::configured() && Port::out_armed();
    print(serial, "  the PLL at 48 MHz: USBPRE code ", code48, " (/",
          usbpre_divider(code48), "; it was ", code96, ", /", usbpre_divider(code96),
          ", at 96), configured in ", took, " ms, ", frames, " frames in 10 ms, bus errors ",
          errors, " (a measurement of the wire, letter a's reason), overflows ", overruns, crlf);
    // And back to the suite's own tree.
    Device::stop();
    Usb::release();
    brio::spin_us<Ruler48>(20'000u);   // still the 48 MHz tree
    (void)brio::console_drain<Ruler48, Serial>();   // a wedged console shows as missing lines
    (void)SysClock::init();
    (void)Serial::init(clock, 115200);
    (void)Ticker::init(clock);
    (void)Usb::init(clock);
    Device::start();
    const uint32_t back = wait_configured(2000u);
    print(serial, "  back at 96 MHz: USBPRE code ", Rcc::usb_prescaler(), ", configured in ", back,
          " ms", crlf);
    bench.verdict("at 96 MHz the divider is /2, and the tree at 48 MHz writes /1 - code 00 - "
                  "before the controller's gate opens",
                  code96 == 1u && tree && code48 == 0u && up);
    // The frames: letter a's bound, 9 to 11 in a 10 ms window.
    bench.verdict("and on /1 the host enumerates the device to CONFIGURED, the port armed, a "
                  "frame a millisecond, no overflow",
                  took != 0u && port_ok && frames >= 9u && frames <= 11u && overruns == 0u);
    bench.verdict("and the suite's own tree is back, enumerated again", back != 0u);
}

// =============================================================================
// h - the bulk halt, from the host (host: h)
// =============================================================================
/// The bulk pair's two STAT fields and two toggles, as the endpoint
/// register holds them.
struct EpView {
    uint8_t stat_rx;
    uint8_t stat_tx;
    bool dtog_rx;
    bool dtog_tx;
};
EpView ep_view() {
    const uint16_t e = Usb::regs().EPR[data_endpoint].R;
    return {static_cast<uint8_t>((e & ep_stat_rx) >> 12), static_cast<uint8_t>((e & ep_stat_tx) >> 4),
            (e & ep_dtog_rx) != 0u, (e & ep_dtog_tx) != 0u};
}
const char* stat_name(uint8_t st) {
    switch (st) {
        case ep_stat_disabled: return "DISABLED";
        case ep_stat_stall: return "STALL";
        case ep_stat_nak: return "NAK";
        default: return "VALID";
    }
}

void th_halt() {
    if (!need_host()) {
        return;
    }
    if (!settle_port()) {
        skip_pouring();
        return;
    }
    constexpr uint8_t out_ep = usb_ep_out(data_endpoint);
    constexpr uint8_t in_ep = usb_ep_in(data_endpoint);
    const EpView before = ep_view();
    print(serial, "  run the script's h now (this letter waits 15 s for the halt); every byte that "
                  "arrives is echoed", crlf);
    uint32_t halted_at = 0;
    uint32_t cleared_at = 0;
    EpView at_halt{};
    EpView at_clear{};
    uint32_t after_clear = 0;
    const uint32_t t0 = Ticker::millis();
    uint8_t buf[64];
    while (Ticker::millis() - t0 < 20'000u) {
        uint32_t n = 0;
        while (n < sizeof buf && Port::read_byte(buf[n])) {
            ++n;
        }
        for (uint32_t w = 0; w < n;) {
            w += Port::write_bulk(std::span<const uint8_t>(buf + w, n - w));
        }
        if (cleared_at != 0u) {
            after_clear += n;
        }
        const bool both = Usb::stalled(out_ep) && Usb::stalled(in_ep);
        if (halted_at == 0u && both) {
            halted_at = Ticker::millis() - t0;
            at_halt = ep_view();
        }
        if (halted_at != 0u && cleared_at == 0u && !Usb::stalled(out_ep) && !Usb::stalled(in_ep)) {
            cleared_at = Ticker::millis() - t0;
            at_clear = ep_view();
        }
        if (cleared_at != 0u && Ticker::millis() - t0 > cleared_at + 3000u) {
            break;
        }
    }
    print(serial, "  before: OUT ", stat_name(before.stat_rx), " IN ", stat_name(before.stat_tx),
          ", toggles RX ", before.dtog_rx ? 1 : 0, " TX ", before.dtog_tx ? 1 : 0, crlf);
    print(serial, "  halted at ", halted_at, " ms: OUT ", stat_name(at_halt.stat_rx), " IN ",
          stat_name(at_halt.stat_tx), ", toggles RX ", at_halt.dtog_rx ? 1 : 0, " TX ",
          at_halt.dtog_tx ? 1 : 0, crlf);
    print(serial, "  cleared at ", cleared_at, " ms: OUT ", stat_name(at_clear.stat_rx), " IN ",
          stat_name(at_clear.stat_tx), ", toggles RX ", at_clear.dtog_rx ? 1 : 0, " TX ",
          at_clear.dtog_tx ? 1 : 0, "; ", after_clear, " bytes arrived after it", crlf);
    if (halted_at == 0u) {
        bench.skip("the host halted nothing - the host end is the bench's USB script, started "
                   "in the window above");
    } else {
        bench.verdict("the host's SET_FEATURE(ENDPOINT_HALT) halts each bulk direction: the "
                      "stack hands it to stall() and both STAT fields read STALL",
                      at_halt.stat_rx == ep_stat_stall && at_halt.stat_tx == ep_stat_stall);
        bench.verdict("its CLEAR_FEATURE takes the halt off and puts BOTH toggles back to DATA0 "
                      "(USB 2.0 9.4.5) - the host's own toggles are reset by the same request",
                      cleared_at != 0u && !at_clear.dtog_rx && !at_clear.dtog_tx);
        bench.verdict("and the OUT endpoint is armed again as it was before the halt: the packet "
                      "the host writes after the clear arrives (the host judges its echo)",
                      at_clear.stat_rx == before.stat_rx && after_clear == 64u);
    }
    // A fresh enumeration for the next letter: the host's driver was
    // detached from this device instance by the script. AND THE TOGGLES
    // IT STARTS WITH: the packet after the clear left RX at DATA1, and a
    // new configuration must start it at DATA0 again (USB 2.0 9.4.5) -
    // this silicon keeps the bits across a bus reset, so configure is
    // what puts them back.
    const EpView left = ep_view();
    Device::stop();
    brio::spin_us<Ruler>(500'000u);
    Device::start();
    const uint32_t back = wait_configured(2000u);
    const EpView fresh = ep_view();
    print(serial, "  reconnected: configured in ", back, " ms; toggles RX ", left.dtog_rx ? 1 : 0,
          " TX ", left.dtog_tx ? 1 : 0, " before it, RX ", fresh.dtog_rx ? 1 : 0, " TX ",
          fresh.dtog_tx ? 1 : 0, " after", crlf);
    bench.verdict("and a reconnect gives the host a fresh device whose configuration starts "
                  "both bulk toggles at DATA0, whatever the last one left",
                  back != 0u && !fresh.dtog_rx && !fresh.dtog_tx);
}

// =============================================================================
// x - two ports in 512 bytes (host: x)
// =============================================================================
void tx_two_ports() {
    Device::stop();
    Usb::release();
    brio::spin_us<Ruler>(500'000u);
    two_ports = true;
    const bool up = Usb2::init(clock);
    // THE BASELINE BEFORE THE PULL-UP: a host may write from the moment
    // the two ports exist, which is before this letter's print - so the
    // counts start here, with the ports' rings emptied (fresh_port()'s
    // reason) and no host able to see the device yet.
    Port2A::discard();
    Port2B::discard();
    const uint32_t a0 = Port2A::rx_bytes();
    const uint32_t b0 = Port2B::rx_bytes();
    Device2::start();
    const uint32_t took = wait_configured2(2000u);
    const uint16_t used = Usb2::buffer_used();
    const uint16_t total = static_cast<uint16_t>(Usb2::buffer_used() + Usb2::buffer_free());
    print(serial, "  the two-port device: ", Descriptors2::configuration.size(),
          " bytes of configuration, ", Descriptors2::configuration[4], " interfaces; configured in ",
          took, " ms; the shared memory ", used, " of ", total, " bytes spent", crlf);
    bench.verdict("TWO PORTS IN ONE DEVICE on the 512-byte budget: four interfaces enumerate to "
                  "CONFIGURED, both ports armed",
                  up && took != 0u && Descriptors2::configuration[4] == 4u &&
                      Port2A::configured() && Port2B::configured() && Port2A::out_armed() &&
                      Port2B::out_armed());
    bench.verdict("and they spend 464 bytes of the 512 - past the 384 the default budget leaves, "
                  "so port B's bulk buffers lie above that line",
                  used == 464u && total == 512u);
    print(serial, "  up to 15 s, ending 1.5 s after the last byte: port A echoes every byte, "
                  "port B every byte plus one - run the script's x now", crlf);
    uint32_t a_echo = 0;
    uint32_t b_echo = 0;
    // A QUIET TAIL closes the window, as letter r of the host/device
    // controller's suite does: the counts are read once the host has
    // been silent for a second and a half after its last chunk, never
    // while a chunk may be in flight - a byte received after a window cut
    // on the clock is not a byte the port lost. The host end writes in
    // lockstep with the echo and waits at most a second for each, so a
    // silence of 1.5 s is its end.
    const uint32_t t0 = Ticker::millis();
    uint32_t idle_since = t0;
    uint8_t buf[64];
    while (Ticker::millis() - t0 < 15'000u) {
        uint32_t n = 0;
        while (n < sizeof buf && Port2A::read_byte(buf[n])) {
            ++n;
        }
        for (uint32_t w = 0; w < n;) {
            w += Port2A::write_bulk(std::span<const uint8_t>(buf + w, n - w));
        }
        a_echo += n;
        const bool a_moved = n != 0u;
        n = 0;
        while (n < sizeof buf && Port2B::read_byte(buf[n])) {
            buf[n] = static_cast<uint8_t>(buf[n] + 1u);
            ++n;
        }
        for (uint32_t w = 0; w < n;) {
            w += Port2B::write_bulk(std::span<const uint8_t>(buf + w, n - w));
        }
        b_echo += n;
        if (n != 0u || a_moved) {
            idle_since = Ticker::millis();
        } else if (a_echo + b_echo != 0u && Ticker::millis() - idle_since > 1500u) {
            break;
        }
    }
    print(serial, "  port A echoed ", a_echo, " of ", Port2A::rx_bytes() - a0, ", port B ", b_echo,
          " of ", Port2B::rx_bytes() - b0, "; ring overruns ", Port2A::rx_overruns(), " / ",
          Port2B::rx_overruns(), ", bus errors ", Usb2::errors(),
          " (a measurement of the wire, letter a's reason), overflows ", Usb2::overruns(), crlf);
    if (a_echo == 0u && b_echo == 0u) {
        bench.skip("the host wrote neither port");
    } else {
        bench.verdict("each port carried its own stream, port B's through the memory above 384: "
                      "every byte received was echoed, no overrun, no overflow (the host judges "
                      "the bytes)",
                      a_echo != 0u && b_echo != 0u && Port2A::rx_bytes() - a0 == a_echo &&
                          Port2B::rx_bytes() - b0 == b_echo && Port2A::rx_overruns() == 0u &&
                          Port2B::rx_overruns() == 0u && Usb2::overruns() == 0u);
    }
    Device2::stop();
    Usb2::release();
    brio::spin_us<Ruler>(500'000u);
    two_ports = false;
    (void)Usb::init(clock);
    Device::start();
    const uint32_t back = wait_configured(2000u);
    bench.verdict("and the one-port device on the default budget enumerates again", back != 0u);
}
// ===========================================================================
// The menu
// ===========================================================================
void banner() {
    print(serial, crlf, "test_vx03_usb - the USB device controller of RM ch. 21 under the CDC "
                        "ACM stack; HCLK ",
          SysClock::hz, " Hz, the controller fed ", SysClock::usb_hz, crlf,
          "  the console is the probe's UART and the board's USB-C is the device: the host at "
          "its other end answers the letters y, w, v, s and d",
          crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }

// The controller's low-priority line, which every event of a
// single-buffered device arrives on; the high-priority one, shared with
// the CAN's transmit, belongs to the double-buffered and isochronous
// endpoints this driver does not use.
BRIO_CH32_VECTOR(usb_lp_can1_rx0_handler) {
    // Letter x's device only in an image that carries letter x: on the
    // 32 KB tier's group images the rest never links it.
    if constexpr (brio::selection_carries(brio::test_letters, 'x')) {
        if (two_ports) {
            Device2::isr();
            return;
        }
    }
    usb_meter.enter();
    Device::isr();
    usb_meter.leave();
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool usb_ok = Usb::init(clock);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();
    if (usb_ok) {
        Device::start();   // the pull-up: the host enumerates from here
    }

    bench.letter('a', "the controller, and the host enumerating the device", ta_enumerate);
    bench.letter('u', "a reconnect: the pull-up dropped and raised", tu_reconnect);
    bench.letter('y', "echo for 10 s (host-assisted)", ty_echo, false);
    bench.letter('j', "halts and clears over a running echo (host-assisted: j)", tj_halts, false);
    bench.letter('w', "the line coding and DTR from the host (host-assisted)", tw_line, false);
    bench.letter('v', "throughput both ways (host-assisted)", tv_throughput, false);
    bench.letter('s', "suspend and resume (host-assisted)", ts_suspend, false);
    bench.letter('d', "the packet-memory overflow counter, and the sleep that fills it",
                 td_overflow);
    bench.letter('k', "the USB divider at 1: the PLL at 48 MHz", tk_divider);
    bench.letter('h', "the bulk halt from the host (host-assisted)", th_halt, false);
    bench.letter('x', "two ports in the whole 512 bytes (host-assisted)", tx_two_ports, false);

    if (serial_ok) {
        print(serial, crlf, "boot: clk=", clock_ok ? "XT96" : "FAILED",
              " usb=", usb_ok ? "48MHz" : "FAILED", " tick=", tick_ok ? "STK" : "FAILED", crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            // THE LOOP IDLES (the file header): with the controller
            // attached the count is not zero and this returns at once,
            // and with it detached the core sleeps until the console or
            // the tick wakes it. The silicon's own state is what
            // decides, not a rule the program keeps.
            P::CriticalSection cs;
            P::idle();
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            banner();
        } else if (!bench.handle(static_cast<char>(c))) {
            print(serial, "unknown letter (? for the menu)", crlf);
        }
        print(serial, "  stack: ", brio::stack_untouched(), " B never touched", crlf);
        bench.prompt();
    }
}
