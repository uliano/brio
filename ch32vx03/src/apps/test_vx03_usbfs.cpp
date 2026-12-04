// test_vx03_usbfs - the reference bench suite for the USB host/device
// controller of RM ch. 23 in device mode (ch32vx03/usbfs.hpp) under the
// device stack (util/usb/device.hpp) and the CDC ACM class
// (util/usb/cdc.hpp): the enumeration a real host performs, the pads the
// block drives, the port as a byte transport, the class requests, a
// reconnect, and what is this block's own - the data toggle kept in the
// endpoint's register and a lost acknowledgement staged against it, the
// one receive-length register filed per endpoint, the automatic pause the
// driver rests on, the bus floor under HCLK, the frame counter the
// vendor's header names, the block with the core asleep in both
// directions, and suspend and resume with the wake-up lines of table 9-3.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// THE CONSOLE IS THE PROBE'S UART, on USART1's own pads PA9/PA10, and THE
// BOARD'S USB CONNECTOR IS THE THING UNDER TEST: on WCH's CH32V303
// evaluation board that is P14, on PA11/PA12. The host is the other end
// of every letter that needs one: Linux enumerates the device (the
// pid.codes test identity 1209:0001), binds cdc-acm, and the bench's host
// script drives /dev/ttyACM* while the letter watches this end - it finds
// the port by that identity. A host-assisted letter waits a
// BOUNDED time and then says it was skipped, so the all-key is green with
// the cable in and no script running. THE CABLE ITSELF IS NOT OPTIONAL:
// the letters in the all-key need no host ACTION but they need a host,
// and with the connector empty they fail and print an enumeration that
// never happened.
//
// THE STREAMS COUNT, both ways. The script's echo (y) and its pours (v, d)
// send bytes that each go one above the last, modulo 256, so a packet
// lost on the way in is a JUMP in what arrives - which is how the letters
// t, b, h and d see a loss without the host's help - and the device's own
// pours (v, n) are the same counting stream, which the script's read
// checks byte by byte on the host's side.
//
// A POUR WAITS FOR THE HOST TO OPEN THE PORT (DTR up). A tty the host has
// not yet put in raw mode ECHOES what it receives back to the device -
// measured: "^C", "^\" and the rest of the control characters' echoes
// arriving on the bulk OUT when the device poured first - so letters v
// and n start pouring only once the open is seen.
//
// THE CLOCK IS 96 MHz AND THE CRYSTAL IS WHY: full-speed USB wants its 48
// MHz within 2500 ppm and the HSI-rooted trees of this family are some
// four tenths of a per cent fast (the clock chapter), so the tree is the
// board's 8 MHz crystal through the PLL at x12 and USBPRE halves it
// whole. Letters h and e divide HCLK under that PLL with HPRE - the one
// shape the clock task cannot express - and rebase the console and the
// tick at every rung, so they speak and time at every rate.
//
// THE LOOP IDLES: an attached controller holds one bus-master count and
// the platform's idle() returns at once while it stands
// (ch32vx03/bus_activity.hpp); letter a measures that the call costs
// nothing, and letter d stages what it prevents with a bare wfi.
//
// THE PADS. PA11/PA12 (the connector), PA9/PA10 (the console), PB2 (the
// LED, left undriven, as in every suite of this target), and PB7
// read once as a contrast in letter p. No wire is needed.
//
// What is exercised, letter by letter:
//   a  THE CONTROLLER AND THE ENUMERATION, no host action: the block up
//      with its 48 MHz and the pull-up still down, then start() and the
//      host's enumeration to CONFIGURED, the setups and the stalls, the
//      class's endpoints armed, the pool they spent (256 bytes: endpoint
//      zero's 64, the notification's 64, the bulk pair's 128 in one
//      piece), what RX_LEN and INT_ST said at a SETUP, what endpoint zero
//      answers at rest, what a buffer register reads back, the counters
//      at zero, and THE BUS COUNT at one with a thousand idle() calls
//      costing nothing
//   p  THE PADS, no host action: D+ read through the port and through the
//      block's own RB_UD_DP_PIN with the pull-up down and up - the pair
//      the part table names is the pair the block drives - and an
//      enumeration with the pads' port clock shut
//   u  A RECONNECT, no host action: the pull-up dropped for half a second
//      - no bus reset reported over the SE0 the detach leaves - and raised
//      again, a fresh bus reset and enumeration
//   e  THE BUS FLOOR, ENUMERATION, no host action: HCLK at 96, 48, 24, 12,
//      6 and 1.5 MHz under the same PLL, a reconnect at each rung
//   f  THE FRAME COUNTER, no host action: the vendor's SOF interrupt
//      (reserved in the manual) counting the host's frames for 100 ms
//   d  (host: d) THE CORE ASLEEP UNDER THE HOST'S POUR: the FIFO overflow
//      counter in a healthy run, then a bare wfi with nobody draining the
//      ring, then a bare wfi with the ring drained at every wake - the
//      block's DMA writing the host's packets with the core asleep
//   n  (host: r) THE CORE ASLEEP THE OTHER WAY: the device pouring with the
//      core in a bare wfi between its packets, the script counting what
//      arrives against the counting stream, and an enumeration with the
//      core in wfi between its interrupts
//   y  (host: y) ECHO: every byte back for ten seconds, the host judging
//   j  (host: j) HALTS AND CLEARS: for twelve seconds every byte the
//      host sends comes back while the host halts and clears the bulk IN
//      and OUT by control requests, with a packet in flight and a queue
//      behind it, the device writing into one halt and reading into
//      another; the host judges the bytes (none lost, repeated or out of
//      order), the device counts them and the halts it saw
//   w  (host: w) THE LINE CODING AND DTR, as the host sets them
//   v  (host: v) THROUGHPUT both ways, with the program side's masked
//      window (util/usb/cdc_meter.hpp) and the vector's entries and cycles
//      of each phase beside the rates, and the entries of each phase
//      judged against its packets: one a packet at least, a few more at
//      most (the bounds are derived beside the verdicts)
//   l  (host: y, after w) THE RECEIVE LENGTH PER ENDPOINT: one RX_LEN
//      register for every endpoint, and the bytes the driver filed under
//      each - the bulk OUT's against what the class took, endpoint zero's
//      against the seven bytes of every line coding (so the script's open
//      must change the coding: w first)
//   t  (host: d) THE TOGGLE UNDER A LOST PACKET: the PID the bulk OUT
//      expects flipped under the pour, one packet dropped by its PID, one
//      jump of one packet in the stream, and the two back in step
//   b  (host: d) THE AUTOMATIC PAUSE: the vector held off with the pause
//      on (the status byte changing once and standing) and then with it
//      off (the block taking packet over packet into an unread buffer) -
//      why the driver sets it
//   h  (host: d) THE BUS FLOOR, DATA: the pour drained at HCLK 96 MHz down
//      to 1.5, bytes, jumps and overflows at each rung
//   s  (host: s) SUSPEND AND RESUME, and which of the two wake-up lines
//      table 9-3 names for this class - 18 and 20 - a resume raises
//   k  THE USB DIVIDER AT 1, no host action: the tree rebuilt with the PLL
//      at 48 MHz on the crystal, USBPRE written /1, the device enumerated
//      on it - then the suite's 96 MHz again
//   g  (host: h) THE BULK HALT: the host's SET_FEATURE(ENDPOINT_HALT) on
//      both bulk directions, its CLEAR_FEATURE, the toggles and the armed
//      state after it, one packet echoed after the clear, and the toggles
//      a reconnect's configuration starts with
//   r  (host: y) THE POOL: claims in an order no class makes - a number's
//      IN half before its OUT half with a claim between, the move refused
//      over an armed half - then a device on Usbfs<256>, which a CDC port
//      fills to the byte, echoing
//   q  (host: q) THE POUR AT 6 MHz, EVERY PACKET NUMBERED: the host's
//      packets carry their own sequence numbers, so a packet that never
//      arrived and one that arrived wrong are told apart - at 96 MHz and
//      at 6
//
// Start the letter here FIRST, then the script's mode inside the window
// the letter prints; a host already pouring when a letter begins fills
// the ring before the letter watches, and the letter says so.
//
// build: boards = v303cb,v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/exti.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/usart.hpp"
#include "ch32vx03/usbfs.hpp"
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
/// The board's 8 MHz crystal through the PLL: 96 MHz of HCLK, 48 of PB1,
/// and the USB divider halving the PLL whole (the file header).
using SysClock = Clock<ClockSource::pll, 96'000'000, 8'000'000>;
constexpr SysClock clock;

using Serial = Uart<1, P, 64, 128>;
constexpr Serial serial;

TestBench<Serial> bench;

/// The pool that never refuses a claim.
using Usb = Usbfs<>;
/// The suite's ruler at its own 96 MHz: HCLK cycles, the kernel tick and
/// STK's position composed (ch32vx03/ticker.hpp). Right at 96 MHz only:
/// letters e, h and q move HCLK under the PLL and letter k rebuilds the
/// tree at 48, and every wait of theirs is on the kernel tick instead,
/// which the ticker's rebase keeps a millisecond long at every rate.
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

/// Interface 0, the notification on endpoint 1 and the bulk pair on 2.
using Port = UsbCdcAcm<Usb, CdcPlatform>;

struct Descriptors {
    static constexpr auto device =
        usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count),
                   Port::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static constexpr auto manufacturer = usb_string_descriptor("brio");
    static constexpr auto product = usb_string_descriptor("test_vx03_usbfs");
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

/// LETTER r's DEVICE: the pool a CDC port fits EXACTLY - endpoint zero's
/// 64, the notification's half, the bulk pair's two - so not one byte of
/// it is left over. The same descriptors: the host sees the same device.
using Usb256 = Usbfs<256>;
using Port256 = UsbCdcAcm<Usb256, P>;
using Device256 = UsbDevice<Usb256, Descriptors, Port256>;
/// Which device the vector serves: letter r's while it runs.
volatile bool small_pool = false;

/// LETTER k's TREE: the PLL at 48 MHz on the crystal, which USBPRE takes
/// whole - code 00, the divider no other letter of this target uses.
using Clock48 = Clock<ClockSource::pll, 48'000'000, 8'000'000>;
static_assert(Clock48::usb_divider == 1u && Clock48::usb_hz == usb_required_hz);
static_assert(SysClock::usb_divider == 2u);

/// The pads the part table names for the controller, and the other pair
/// the datasheet's table also names, read as a contrast in letter p (on
/// this board PB6/PB7 carry the I2C self-link's pull-ups).
using PadDp = Pin<device::usbfs_dp_port, device::usbfs_dp_pin>;
using PadDm = Pin<device::usbfs_dm_port, device::usbfs_dm_pin>;
using OtherDp = Pin<'B', 7>;

/// The bulk pair's endpoint number - the class's default.
constexpr uint8_t data_endpoint = 2;

/// What a configured CDC port spends of the pool: endpoint zero's 64,
/// the notification's half, and the bulk pair's two halves in one piece.
constexpr uint16_t pool_configured = usbfs_ep0_bytes + usbfs_half_bytes + 2u * usbfs_half_bytes;

// ---------------------------------------------------------------------------
// The rulers
// ---------------------------------------------------------------------------

/// The same ruler while letter k holds the tree at 48 MHz.
struct Ruler48 {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return Clock48::hz; }
};

/// Every byte of the console off the wire, bounded (a wedged console
/// shows as missing lines).
void console_drain() {
    (void)brio::console_drain<Ruler, Serial>();
}

/// A pause of `ms` milliseconds on the kernel tick, at any rate of the
/// ladders: between ms - 1 and ms whole tick periods, as a loop on
/// millis() gives (wait_ticks() ends one period after its budget).
void pause_ms(uint32_t ms) {
    const uint32_t ticks = brio::ticks_from_ms<P>(ms);
    // Nothing to wait for: the budget running out is the pause.
    (void)brio::wait_ticks<P>([] { return false; }, ticks == 0u ? 0u : ticks - 1u);
}

/// Wait on the kernel tick until `done` holds; the milliseconds it took,
/// at least one, or zero when the budget ran out.
template <typename F>
uint32_t wait_ms_until(F&& done, uint32_t budget_ms) {
    const uint32_t t0 = Ticker::millis();
    if (!brio::wait_ticks<P>(done, brio::ticks_from_ms<P>(budget_ms))) {
        return 0;
    }
    const uint32_t took = Ticker::millis() - t0;
    return took == 0u ? 1u : took;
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

/// Wait for the host to configure the device; the milliseconds it took,
/// or zero when the budget ran out.
uint32_t wait_configured(uint32_t budget_ms) {
    return wait_ms_until([] { return Device::configured(); }, budget_ms);
}

/// A host letter's clean start: whatever a previous letter left in the
/// rings is dropped, so the counts belong to this letter alone. False
/// when the receive side never went quiet in half a second - a host
/// already pouring - and the letter then skips (the file header).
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

/// Is there a host at all? Every host-assisted letter asks first.
bool need_host() {
    if (Device::configured()) {
        return true;
    }
    bench.skip("the device is not configured, so no host is answering on the connector; plug "
               "P14 into the host and run letter a first");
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

/// Wait for the host to OPEN the port - DTR raised - before the device
/// pours: a tty the host has not yet put in raw mode ECHOES what it
/// receives back to the device (measured: "^C", "^\\" and the rest of the
/// control characters' echoes arriving on the bulk OUT), so a pour that
/// starts before the open fills the other direction with the host's
/// echo. The milliseconds it took, or zero.
uint32_t wait_for_open(uint32_t budget_ms) {
    const uint32_t took = wait_ms_until([] { return Port::dtr(); }, budget_ms);
    if (took != 0u) {
        pause_ms(50);
    }
    return took;
}

/// A host letter that needs the script pouring: the port settled, the
/// mode named, and the first byte waited for. False (a skip, said) when
/// the host never pours.
bool need_pour(const char* mode, uint32_t budget_ms) {
    if (!need_host()) {
        return false;
    }
    if (!settle_port()) {
        skip_pouring();
        return false;
    }
    print(serial, "  run the script's ", mode, " now (this letter waits ", budget_ms / 1000u,
          " s for the first byte)", crlf);
    if (wait_for_traffic(budget_ms) == 0u) {
        bench.skip("the host sent nothing - the host end is the bench's USB script, started in "
                   "the window above");
        return false;
    }
    return true;
}

/// The host's streams count (the file header): a byte that is not one
/// above the last is a JUMP, and the jump's size is what was lost.
struct StreamCheck {
    uint8_t head[16] = {};
    uint32_t bytes = 0;
    uint32_t jumps = 0;
    uint8_t last_jump = 0;
    uint8_t first_jump = 0;
    uint32_t first_jump_at = 0;
    uint8_t next = 0;
    bool started = false;

    void take(uint8_t b) {
        if (started && b != next) {
            if (jumps == 0u) {
                first_jump = static_cast<uint8_t>(b - next);
                first_jump_at = bytes;
            }
            ++jumps;
            last_jump = static_cast<uint8_t>(b - next);
        }
        started = true;
        next = static_cast<uint8_t>(b + 1u);
        if (bytes < sizeof head) {
            head[bytes] = b;
        }
        ++bytes;
    }
};

/// Drain the port for `ms` milliseconds through a stream check; the bytes
/// drained.
uint32_t drain(StreamCheck& check, uint32_t ms) {
    const uint32_t before = check.bytes;
    uint8_t b = 0;
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < ms) {
        if (Port::read_byte(b)) {
            check.take(b);
        }
    }
    return check.bytes - before;
}

/// HCLK moved under the running PLL by HPRE alone - the USB clock, which
/// USBPRE takes from the PLL before HPRE, does not move - with the
/// console and the tick rebased FIRST, at the rate being left, which is
/// the order a dynamic clock keeps. PB1 stays at or under its cap.
void switch_hclk(uint32_t hclk) {
    Serial::rebase(hclk);
    Ticker::rebase(hclk);
    Rcc::prescalers(hpre_for(SysClock::hz, hclk), ppre_for(hclk, pb1_max_hz), 0);
}

constexpr uint32_t ladder[] = {96'000'000UL, 48'000'000UL, 24'000'000UL, 12'000'000UL, 6'000'000UL, 1'500'000UL};
constexpr uint8_t ladder_rungs = sizeof(ladder) / sizeof(ladder[0]);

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
    pause_ms(20);

    const bool up = Usb::init(clock);
    print(serial, "  init: ", up ? "ok" : "FAILED", "; the tree feeds the controller ", SysClock::usb_hz,
          " Hz with HCLK at ", SysClock::hz, "; pulled up=", Usb::pulled_up() ? 1 : 0,
          " bus masters=", P::bus_masters_active(), " pads D+=", device::usbfs_dp_port,
          device::usbfs_dp_pin, " D-=", device::usbfs_dm_port, device::usbfs_dm_pin, crlf);
    bench.verdict("the controller comes up on a tree that makes it exactly 48 MHz, with the "
                  "pull-up still down and no bus master counted - the host must not see a "
                  "device before the program can answer it",
                  up && SysClock::usb_hz == usb_required_hz && !Usb::pulled_up() &&
                      P::bus_masters_active() == 0u);
    bench.verdict("the pause the driver rests on is set, and only endpoint zero's buffer is spent",
                  Usb::auto_pause() && Usb::buffer_used() == usbfs_ep0_bytes);

    const uint32_t setups_before = Device::setups();
    const uint32_t stalls_before = Device::stalls();
    Device::start();
    const uint32_t took = wait_configured(1500u);
    print(serial, "  start(): pulled up=", Usb::pulled_up() ? 1 : 0, " bus masters=",
          P::bus_masters_active(), "; the host took ", took, " ms: state=",
          state_name(Device::state()), " address=", Device::address(), " resets=",
          Device::resets(), " setups=", Device::setups(), " stalls=", Device::stalls(),
          " last request=", hex(Device::last_request()), crlf);
    bench.verdict("start() raises the pull-up and the host enumerates the device to CONFIGURED "
                  "within a second and a half",
                  Usb::pulled_up() && took != 0u && Device::configured());
    bench.verdict("the host reset the bus at least once and assigned a non-zero address that the "
                  "block holds",
                  Device::resets() >= 1u && Device::address() != 0u &&
                      Usb::address() == Device::address());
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

    print(serial, "  pool: ", Usb::buffer_used(), " of ", Usb::pool_size, " bytes spent; RX_LEN "
          "said ", Usb::setup_length(), " at the last SETUP, INT_ST ", hex(Usb::setup_status()),
          "; endpoint zero at rest answers OUT with ", hex(Usb::regs().UEP[0].RX_CTRL),
          " and IN with ", hex(Usb::regs().UEP[0].TX_CTRL), "; the bulk OUT expects DATA",
          Usb::out_toggle(data_endpoint) ? 1 : 0, crlf);
    // WHAT THE BUFFER REGISTER KEEPS: the vendor reads it back as a 16-bit
    // offset (the driver's file header). Read here, never by the driver.
    print(serial, "  endpoint zero's buffer register reads back ", hex(Usb::regs().UEP_DMA[0]),
          " and endpoint 2's ", hex(Usb::regs().UEP_DMA[data_endpoint]), crlf);
    bench.verdict("endpoint zero's buffer, the notification's half and the bulk pair's two halves "
                  "in one piece: 256 bytes",
                  Usb::buffer_used() == pool_configured);
    print(serial, "  errors=", Usb::errors(), " FIFO overflows=", Usb::overruns(),
          " PID mismatches=", Usb::toggle_errors(), crlf);
    bench.verdict("no stray SETUP, no FIFO overflow and no repeated packet through the whole "
                  "enumeration",
                  Usb::errors() == 0u && Usb::overruns() == 0u && Usb::toggle_errors() == 0u);

    // THE COUNT, AND THE IDLE PATH IT GOVERNS: a thousand calls at a count
    // of one are a thousand returns.
    const uint8_t masters = P::bus_masters_active();
    const uint16_t overruns_before = Usb::overruns();
    const uint32_t t0 = Ticker::millis();
    for (uint16_t i = 0; i < 1000u; ++i) {
        P::CriticalSection cs;   // the kernel enters idle() masked
        P::idle();
    }
    const uint32_t idle_ms = Ticker::millis() - t0;
    // The time is printed, not judged: no cycle figure for the loop's CSR
    // accesses is written where a bound could cite it (test_vx03_usb's
    // letter a). The count the idle path reads is what the verdict judges.
    print(serial, "  bus masters=", masters, " attached=", Usb::attached() ? 1 : 0,
          "; a thousand idle() calls took ", idle_ms, " ms", crlf);
    bench.verdict("the attached controller counts itself one bus master, so the kernel's idle "
                  "path returns at once instead of sleeping - and the port survives it",
                  masters == 1u && Usb::attached() && Device::configured() &&
                      Usb::overruns() == overruns_before);
}

// =============================================================================
// p - the pads the block drives
// =============================================================================
void tp_pads() {
    Device::stop();
    pause_ms(50);
    const bool dp_port_down = PadDp::read();
    const bool dp_block_down = Usb::dp_high();
    const bool dm_port_down = PadDm::read();
    const bool other_down = OtherDp::read();

    Device::start();
    pause_ms(5);   // before the host's debounce ends and its bus reset drives SE0
    const bool dp_port_up = PadDp::read();
    const bool dp_block_up = Usb::dp_high();
    const bool dm_port_up = PadDm::read();
    const bool other_up = OtherDp::read();

    print(serial, "  pull-up down: D+ port=", dp_port_down ? 1 : 0, " block=", dp_block_down ? 1 : 0,
          " D- port=", dm_port_down ? 1 : 0, " PB7=", other_down ? 1 : 0, crlf);
    print(serial, "  pull-up up:   D+ port=", dp_port_up ? 1 : 0, " block=", dp_block_up ? 1 : 0,
          " D- port=", dm_port_up ? 1 : 0, " PB7=", other_up ? 1 : 0, crlf);
    // THE BLOCK'S OWN PIN BIT IS THE VERDICT: on this board PB6/PB7 carry
    // the I2C self-link's 4.7 kOhm pull-ups, so a block that drove that
    // pair would read D+ high with its own pull-up down. The port's view
    // of PA11/PA12 is printed beside it - whether a GPIO input still sees
    // a pad the transceiver owns is a finding, not a precondition.
    bench.verdict("with the pull-up down the host's 15 kOhm holds D+ low and with it up D+ reads "
                  "high, as the block sees its own pad - which on this board only the cabled "
                  "pair can do",
                  !dp_block_down && dp_block_up);
    const bool port_follows = !dp_port_down && dp_port_up && !dm_port_down && !dm_port_up;
    print(serial, "  FINDING: the part table's D+ pad, read through its port, ",
          port_follows ? "follows the same two levels while D- stays low"
                       : "does NOT follow the block's two levels (the lines above)",
          crlf);

    const uint32_t took = wait_configured(2000u);
    print(serial, "  re-enumerated in ", took, " ms", crlf);
    bench.verdict("the host enumerates the device again after the pads were read",
                  took != 0u && Device::configured());

    // THE PADS WITH THEIR PORT'S CLOCK SHUT - the device controller of
    // ch. 21 attaches and then fails every packet so (usb.md), and the
    // vendor's sequence for this block never opens the port. The console
    // is silent across the window: USART1's pads are port A's too.
    Device::stop();
    pause_ms(300);
    console_drain();
    Rcc::disable(Bus::pb2, gpio_clock_for(device::usbfs_dp_port));
    const bool shut = !Rcc::enabled(Bus::pb2, gpio_clock_for(device::usbfs_dp_port));
    Device::start();
    const uint32_t took_shut = wait_configured(2000u);
    const uint16_t overflows_shut = Usb::overruns();
    Rcc::enable(Bus::pb2, gpio_clock_for(device::usbfs_dp_port));
    print(serial, "  with port ", device::usbfs_dp_port, "'s clock ", shut ? "SHUT" : "open (?)",
          ": configured in ", took_shut, " ms (0: never), FIFO overflows ", overflows_shut, crlf);
    bench.verdict("THE PADS NEED NO PORT CLOCK HERE: with the gate of the port the two pads "
                  "belong to shut, the host enumerated the device - this block reaches its pads "
                  "without GPIO, where the device controller of ch. 21 cannot",
                  shut && took_shut != 0u);
    if (!Device::configured()) {
        Device::stop();
        pause_ms(300);
        Device::start();
        (void)wait_configured(2000u);
    }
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
    // THE DETACHED BUS IS SE0 - the host's two pull-downs and nobody's
    // pull-up - and a block whose transceiver is still on could take that
    // for a bus reset. Read again after the time a host takes to call an
    // SE0 a disconnect, so a reset reported meanwhile shows.
    pause_ms(100);
    print(serial, "  stopped, 100 ms later: pulled up=", Usb::pulled_up() ? 1 : 0, " state=",
          state_name(Device::state()), " resets ", resets, " -> ", Device::resets(),
          " bus masters=", P::bus_masters_active(), crlf);
    bench.verdict("stop() drops the pull-up, which detaches the device and gives its bus-master "
                  "count back - and the detached block reports no bus reset over the SE0 it leaves",
                  !Usb::pulled_up() && P::bus_masters_active() == 0u &&
                      Device::state() == UsbDeviceState::detached && Device::resets() == resets);

    pause_ms(500);
    fresh_port();
    Device::start();
    const uint32_t took = wait_configured(2000u);
    print(serial, "  re-attached: resets ", resets, " -> ", Device::resets(), ", address ",
          address, " -> ", Device::address(), ", configured in ", took, " ms, bus masters=",
          P::bus_masters_active(), crlf);
    bench.verdict("raising the pull-up again brings the host's bus reset and a fresh enumeration, "
                  "and the count is held once more",
                  Device::resets() > resets && took != 0u && P::bus_masters_active() == 1u);
    bench.verdict("the port is configured again with its bulk OUT armed",
                  Port::configured() && Port::out_armed());
}

// =============================================================================
// e - the bus floor: an enumeration at every rung of HCLK
// =============================================================================
void te_ladder_enumeration() {
    uint32_t took[ladder_rungs] = {};
    uint16_t overflows[ladder_rungs] = {};
    for (uint8_t i = 0; i < ladder_rungs; ++i) {
        switch_hclk(ladder[i]);
        const uint16_t ov0 = Usb::overruns();
        Device::stop();
        pause_ms(300);
        Device::start();
        took[i] = wait_configured(2000u);
        overflows[i] = static_cast<uint16_t>(Usb::overruns() - ov0);
    }
    switch_hclk(SysClock::hz);
    // Printed at the suite's own rate: below 1.84 MHz the console's 115200
    // baud is not a divisor USART1 can make, so the lowest rung is silent.
    for (uint8_t i = 0; i < ladder_rungs; ++i) {
        print(serial, "  HCLK ", ladder[i] / 1000UL, " kHz: configured in ", took[i],
              " ms (0: never), FIFO overflows ", overflows[i], crlf);
    }
    if (!Device::configured()) {
        Device::stop();
        pause_ms(300);
        Device::start();
        (void)wait_configured(2000u);
    }
    print(serial, "  back at ", SysClock::hz / 1'000'000UL, " MHz: state=", state_name(Device::state()),
          "; the driver's floor is ", usbfs_min_hclk_hz / 1000UL, " kHz", crlf);
    bool above = true;
    for (uint8_t i = 0; i < ladder_rungs; ++i) {
        if (ladder[i] >= usbfs_min_hclk_hz) {
            above = above && took[i] != 0u && overflows[i] == 0u;
        }
    }
    bench.verdict("the host enumerates the device at every rung of HCLK from 96 MHz down to the "
                  "floor the driver refuses to go below, with no FIFO overflow",
                  above);
    bench.verdict("and at the lowest rung it does not (the rungs between are printed above and "
                  "judged by the pour, letter h)",
                  took[ladder_rungs - 1u] == 0u);
    bench.verdict("and the device is configured again at the suite's own rate", Device::configured());
}

// =============================================================================
// f - the frame counter the vendor's header names
// =============================================================================
void tf_frames() {
    if (!Device::configured()) {
        bench.skip("with no host there are no frames; run letter a first");
        return;
    }
    const uint32_t f0 = Usb::frames();
    Usb::count_frames(true);
    pause_ms(100);
    Usb::count_frames(false);
    const uint32_t counted = Usb::frames() - f0;
    pause_ms(10);
    const uint32_t after = Usb::frames() - f0;
    print(serial, "  frames counted in 100 ms: ", counted, "; ten more milliseconds with the bit "
          "clear added ", after - counted, crlf);
    // THE BOUND: pause_ms(100) waits 99 to 100 kernel tick periods (a
    // budget of 99 ticks begun inside a period) plus a turn; a full-speed
    // host sends a frame every 1.000 ms within 500 ppm (USB 2.0, 7.1.12)
    // and the tick is the crystal's (100 ppm): 98.9 to 100.1 frame
    // periods, so 98 to 101 frames counted.
    bench.verdict("INT_EN's bit 7 - reserved in the manual, the device SOF interrupt in the "
                  "vendor's header - counts a host frame a millisecond: 98 to 101 in the "
                  "99 to 100 ms window",
                  counted >= 98u && counted <= 101u);
    bench.verdict("and clearing it stops the count", after == counted);
}

// =============================================================================
// d - the FIFO overflow, and the sleep that fills it (host: d)
// =============================================================================
void td_overflow() {
    const uint16_t standing = Usb::overruns();
    print(serial, "  FIFO overflows=", standing, " errors=", Usb::errors(), " bus masters=",
          P::bus_masters_active(), crlf);
    pause_ms(100);
    bench.verdict("the FIFO overflow counter does not move on a device the core stays awake for",
                  Usb::overruns() == standing);

    if (!need_pour("d", 6000u)) {
        return;
    }

    // AWAKE FIRST, as the reference: the same span, the same pour. One
    // stream check runs through all three windows, so a packet the sleep
    // loses is a jump where the drain picks the stream up again.
    StreamCheck check;
    const uint32_t awake = drain(check, 50);
    const uint32_t jumps_awake = check.jumps;
    const uint16_t ov_before = Usb::overruns();
    const uint32_t rx_before = Port::rx_bytes();

    // THEN ASLEEP, WITH THE BARE INSTRUCTION - the one the platform's
    // idle() would not execute with the count standing, written out as an
    // instrument (test_vx03_usb's letter d says why it is a true WFI).
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 50u) {
        __asm__ volatile("wfi" ::: "memory");
    }
    const uint16_t overflowed = static_cast<uint16_t>(Usb::overruns() - ov_before);
    const uint32_t arrived = Port::rx_bytes() - rx_before;

    const uint32_t recovered = drain(check, 200);
    const uint32_t jumps_first = check.jumps - jumps_awake;
    print(serial, "  50 ms awake took ", awake, " bytes with ", jumps_awake, " jumps; 50 ms of wfi "
          "took ", arrived, " and counted ", overflowed, " FIFO overflows; 200 ms awake again "
          "drained ", recovered, " with ", jumps_first, " jumps (the last of ",
          check.last_jump, " bytes: the sleep's loss, if any)", crlf);
    // THE BOUND is the class's own code: it re-arms the bulk OUT only
    // while the ring has room for a whole packet more (util/usb/cdc.hpp),
    // so with nothing draining it the window takes at most the ring,
    // Port::rx_capacity() bytes, and the block answers NAK after that.
    bench.verdict("A SLEEPING CORE THAT DOES NOT DRAIN FILLS THE RING AND THE BLOCK ANSWERS NAK: "
                  "the wfi window carried at most the class's ring",
                  arrived <= Port::rx_capacity());
    // Printed, not judged: whether the packets that did arrive came
    // through whole is the block's DMA working while the core sleeps
    // under a bare wfi - this die's behaviour, written in no chapter;
    // the platform's contract is that its idle() does not sleep while
    // the controller is attached.
    print(serial, "  FINDING: the wfi window lost ", jumps_first == 0u && overflowed == 0u ?
          "nothing (no jump, no overflow)" : "PACKETS (a jump or an overflow above)", crlf);

    // THEN ASLEEP BETWEEN PACKETS, which is the question: the same
    // instruction with the ring drained after every wake, so the class
    // re-arms the endpoint at once and the host's next packet reaches the
    // block while the core sleeps again. Its DMA writes that packet into
    // RAM across the bus matrix - which on this family serves no master
    // but the core in a sleep (bus_activity.hpp) - so a starved DMA
    // shows here as a FIFO overflow or a jump, and a working one as bytes.
    const uint16_t ov_between = Usb::overruns();
    const uint32_t jumps_between = check.jumps;
    uint32_t wakes = 0;
    uint32_t between = 0;
    const uint32_t t1 = Ticker::millis();
    while (Ticker::millis() - t1 < 50u) {
        __asm__ volatile("wfi" ::: "memory");
        ++wakes;
        uint8_t b = 0;
        while (Port::read_byte(b)) {
            check.take(b);
            ++between;
        }
    }
    const uint16_t overflowed_between = static_cast<uint16_t>(Usb::overruns() - ov_between);
    const uint32_t recovered_between = drain(check, 100);
    const uint32_t jumps_sleeping = check.jumps - jumps_between;
    print(serial, "  50 ms of wfi with the ring drained at every wake: ", wakes, " wakes, ",
          between, " bytes, ", overflowed_between, " FIFO overflows, ", jumps_sleeping,
          " jumps (the last of ", check.last_jump, " bytes); 100 ms awake after drained ",
          recovered_between, crlf);
    // Printed, not judged, for the reason above: the DMA's access with
    // the core asleep is the die's, and the platform never sleeps here.
    print(serial, "  FINDING: with the core asleep between packets the block's DMA ",
          between > 0u && overflowed_between == 0u && jumps_sleeping == 0u ?
          "still carried them: bytes arrived with no overflow and no jump" :
          "DID NOT carry them whole: no bytes, an overflow or a jump above", crlf);
    bench.verdict("with the core awake again the port takes bytes, still configured",
                  recovered_between > 0u && Device::configured());
}

// =============================================================================
// y - echo (host: y)
// =============================================================================
void ty_echo() {
    if (!need_host()) {
        return;
    }
    if (!settle_port()) {
        skip_pouring();
        return;
    }
    print(serial, "  10 s of echo: run the script's y now", crlf);
    const uint32_t rx0 = Port::rx_bytes();
    const uint32_t tx0 = Port::tx_bytes();
    const uint8_t overruns = Port::rx_overruns();
    if (wait_for_traffic(10000u) == 0u) {
        bench.skip("the host sent nothing in ten seconds");
        return;
    }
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
    print(serial, "  echoed ", echoed, " bytes of the ", Port::rx_bytes() - rx0, " received (",
          Port::tx_bytes() - tx0, " sent), ring overruns ", Port::rx_overruns() - overruns,
          ", FIFO overflows ", Usb::overruns(), ", PID mismatches ", Usb::toggle_errors(), crlf);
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
// w - the line coding and DTR (host: w)
// =============================================================================
void tw_line() {
    if (!need_host()) {
        return;
    }
    const uint32_t codings = Port::coding_changes();
    const uint32_t states = Port::line_state_changes();
    print(serial, "  15 s for the host to open the port at another frame and raise DTR", crlf);
    (void)wait_ms_until([&] { return Port::coding_changes() != codings &&
                                     Port::line_state_changes() != states; },
                        15000u);   // judged below on the counters themselves
    const UsbLineCoding after = Port::line_coding();
    print(serial, "  then: ", after.baud, "/", after.data_bits, "/", after.parity, "/",
          after.stop_bits, " dtr=", Port::dtr() ? 1 : 0, " rts=", Port::rts() ? 1 : 0, crlf);
    if (Port::coding_changes() == codings && Port::line_state_changes() == states) {
        bench.skip("the host neither set a line coding nor moved a control line in fifteen "
                   "seconds");
        return;
    }
    bench.verdict("the host's SET_LINE_CODING arrives through endpoint zero's OUT data stage - "
                  "its PID matched, its length filed - and reads back as the host sent it",
                  Port::coding_changes() > codings);
    bench.verdict("the host's SET_CONTROL_LINE_STATE arrives in the setup packet: DTR raised",
                  Port::line_state_changes() > states && Port::dtr());
}

// =============================================================================
// n - the core asleep, the controller working (host: v for the second half)
// =============================================================================
/// A bare wfi with interrupts enabled: the core sleeps until one is taken.
/// An instrument, as in letter d - the platform's idle() would not sleep
/// with the controller's bus-master count standing.
void bare_wfi() { __asm__ volatile("wfi" ::: "memory"); }

void tn_asleep() {
    if (!need_host()) {
        return;
    }
    // THE IN DIRECTION, ASLEEP: the device pours IN packets, the class
    // loading each one from its ring in the handler and the core in wfi
    // between them, so the block's DMA reads every packet out of RAM with
    // the core asleep. The host end counts what arrives against the
    // counting stream the device loads.
    if (!settle_port()) {
        skip_pouring();
        return;
    }
    print(serial, "  2 s of the device pouring with the core in wfi between packets, once the "
                  "host opens the port: run the script's r now",
          crlf);
    if (wait_for_open(10000u) == 0u) {
        bench.skip("the host never opened the port");
        return;
    }
    const uint32_t tx0 = Port::tx_bytes();
    uint8_t pattern[64];
    uint8_t next = 0;
    uint32_t in_wakes = 0;
    const uint32_t t1 = Ticker::millis();
    while (Ticker::millis() - t1 < 2000u) {
        for (uint8_t i = 0; i < 64u; ++i) {
            pattern[i] = next++;
        }
        uint32_t written = 0;
        while (written < 64u && Ticker::millis() - t1 < 2000u) {
            const uint32_t n = Port::write_bulk(std::span<const uint8_t>(pattern + written, 64u - written));
            written += n;
            if (n == 0u) {
                bare_wfi();
                ++in_wakes;
            }
        }
    }
    const uint32_t sent = Port::tx_bytes() - tx0;
    print(serial, "  the device sent ", sent, " bytes in 2 s = ", sent / 2000u, " KB/s with ",
          in_wakes, " wakes; what arrived is the host end's to count", crlf);
    // More than the one packet a host that reads nothing lets out is a
    // host reading (letter v's skip says why).
    bench.verdict("the device poured into a reading host with the core in wfi between its "
                  "packets - the host end counts the bytes the block could not read whole out "
                  "of RAM as breaks in the stream",
                  sent > Port::packet && in_wakes > 0u);
    while (!Port::tx_idle() && Ticker::millis() - t1 < 3000u) {
    }
    pause_ms(2500);   // the host end's read, over
    // Whatever the host left in the receive ring is dropped; the
    // enumeration below judges nothing of it, so a ring that stays busy
    // is not a reason to skip.
    (void)settle_port();

    // AN ENUMERATION THE CORE SLEEPS THROUGH: the pull-up dropped and
    // raised, and from the raise on nothing but interrupts wakes the core -
    // every IN stage of the host's control transfers read out of RAM by the
    // block with the core in wfi.
    Device::stop();
    pause_ms(300);
    const uint16_t ov0 = Usb::overruns();
    const uint32_t setups0 = Device::setups();
    uint32_t wakes = 0;
    Device::start();
    const uint32_t t0 = Ticker::millis();
    while (!Device::configured() && Ticker::millis() - t0 < 2000u) {
        bare_wfi();
        ++wakes;
    }
    const uint32_t took = Device::configured() ? Ticker::millis() - t0 : 0u;
    print(serial, "  an enumeration with the core in wfi between interrupts: ",
          took != 0u ? "configured" : "NOT configured", " in ", took, " ms, ", wakes, " wakes, ",
          Device::setups() - setups0, " setups, ", Usb::overruns() - ov0,
          " FIFO overflows; state=", state_name(Device::state()), " address=", Device::address(),
          " last request=", hex(Device::last_request()), crlf);
    // WHETHER IT COMPLETES IS A FINDING, NOT A VERDICT. It is a question
    // of the die: on the CH32V303VCT6 the block's reads out of RAM starve
    // with the core asleep and the enumeration dies at its first IN stage;
    // on the CH32V303CBT6 it completes - the same answer test_vx03_dma's
    // letter c prints for a DMA channel in a Sleep. The chapter states
    // neither, and brio depends on neither: the controller's bus-master
    // count, held from its pull-up to its detach, keeps the kernel's idle
    // path from sleeping on every die. What is judged is that the
    // measurement ran - the host's SETUPs reached the device with the core
    // asleep - and that the port is whole once the core is awake.
    print(serial, "  FINDING: an enumeration with the core asleep between its interrupts ",
          took != 0u ? "COMPLETES on this die - the block's IN stages are read out of RAM in "
                       "the sleep"
                     : "DOES NOT COMPLETE on this die - the SETUPs arrive and the IN stages the "
                       "block reads out of RAM do not",
          crlf);
    bench.verdict("the host's SETUPs reached the device with the core asleep between its "
                  "interrupts - the measurement above ran",
                  Device::setups() != setups0);
    if (took == 0u) {
        Device::stop();
        pause_ms(300);
        Device::start();
        (void)wait_configured(2000u);
    }
    bench.verdict("and the port is configured when the core is awake again", Device::configured());
}

// =============================================================================
// v - throughput both ways (host: v)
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
    const uint16_t in_fifo0 = Usb::overruns();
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
                              static_cast<uint32_t>(static_cast<uint16_t>(Usb::overruns() - in_fifo0));
    print(serial, "  the device sent ", sent, " bytes in 3 s = ", sent / 3000u, " KB/s",
          flushed ? "" : "; the host left the last packet untaken", crlf);
    // A host that reads nothing lets one packet out - the one submitted
    // and never collected - and tx_bytes() counts what was handed to the
    // controller (util/usb/cdc.hpp), so more than a packet is a host
    // reading.
    if (sent <= Port::packet) {
        bench.skip("no host read the port: the transmit ring filled and stayed full");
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
    // counting nothing fails. take_events() serves the transfer flag in a
    // loop, but each completion is a flag of its own: RB_UC_INT_BUSY
    // (23.2.1.1) NAKs every transaction while UIF_TRANSFER stands, service()
    // answers the endpoint NAK before the flag is cleared, and the class
    // arms the bulk IN with its next packet only once take_events() has
    // returned (ch32vx03/usbfs.hpp) - in the stack's dispatch that follows
    // it, or from the program once the port is idle: no entry can see two
    // completions of it. A 64-byte packet also holds the wire
    // 45.5 us at the least (546 bit times at 12 Mbit/s: sync, PID, 512 data
    // bits, CRC16, end of packet) against the body's 11.4 us (1090 cycles
    // at 96 MHz, the highest mean of a run measured), so in practice no
    // completion even waits behind another. The window opens on an idle
    // port (cdc_launch_costs() waits for it) and is judged only when it
    // closed on tx_idle(), the last completion inside it.
    //
    // At most 6 more, and one for each stray completion or FIFO overflow
    // the window counted (either, served alone, takes an entry). The pour
    // is exactly `in_packets` while the ring holds a packet at every
    // completion but the last, which it does: the program refills it 64
    // bytes at a time, a write_bulk() whose least is 11.7 us or less (the
    // launch line's 1021 to 1127 cycles), and that with the body's 11.4 us
    // fits inside a packet's 45.5 us. Then the zero-length packet that
    // closes a pour ending on a full packet (1), a launch packet and its
    // zero-length one still in flight at the start if the host took longer
    // than cdc_launch_costs()'s last wait (2), and one control transfer a
    // host may send unasked: setup, data and status (3).
    const uint32_t in_packets = (sent + 63u) / 64u;
    bench.verdict("the vector entered once for each packet poured, and at most 6 times more besides the "
                  "stray completions and FIFO overflows",
                  flushed && in_packets != 0u && in_entries >= in_packets && in_entries <= in_packets + 6u + in_flags);

    print(serial, "  now the other way: the two seconds count from the host's first byte", crlf);
    if (wait_for_traffic(5000u) == 0u) {
        bench.skip("the host poured nothing back: the second half is not measured");
        return;
    }
    StreamCheck check;
    // The counters and the meter read before the byte count: an entry
    // between the two is counted with no bytes, never bytes with no entry.
    const uint8_t overruns = Port::rx_overruns();
    const uint16_t repeats0 = Usb::toggle_errors();
    const uint16_t errors0 = Usb::errors();
    const uint16_t fifo0 = Usb::overruns();
    const uint32_t out_entries0 = usb_meter.count();
    const uint32_t out_cycles0 = usb_meter.cycles();
    const uint32_t rx0 = Port::rx_bytes();
    (void)drain(check, 2000);
    const uint32_t got = Port::rx_bytes() - rx0;
    const uint32_t out_entries = usb_meter.count() - out_entries0;
    const uint32_t out_cycles = usb_meter.cycles() - out_cycles0;
    print(serial, "  the device took ", got, " bytes in 2 s = ", got / 2000u, " KB/s, ",
          check.jumps, " jumps (the first of ", check.first_jump, " bytes at byte ",
          check.first_jump_at, "), ring overruns ", Port::rx_overruns() - overruns,
          ", packets dropped by their PID ", Usb::toggle_errors() - repeats0, ", stray "
          "completions ", Usb::errors() - errors0, ", FIFO overflows ", Usb::overruns() - fifo0,
          crlf, "  the first bytes:");
    for (const uint8_t h : check.head) {
        print(serial, " ", hex(h));
    }
    print(serial, crlf);
    print_vector_cost(serial, got, out_entries, out_cycles);
    bench.verdict("the device drains what the host pours with no ring overrun and no gap - the OUT "
                  "endpoint is armed only while a whole packet fits, so USB's own NAK is the flow "
                  "control",
                  got > 0u && Port::rx_overruns() == overruns && check.jumps <= 1u);
    // THE VECTOR'S COUNT OVER THE DRAIN, against `out_packets`,
    // (got + 63) / 64, the fewest packets that carry `got`.
    //
    // At least one entry a packet: each completion is a transfer flag of
    // its own, the block NAKing everything while one stands (23.2.1.1),
    // service() answering the bulk OUT NAK before the flag is cleared, and
    // the class arming it again only in the stack's dispatch after
    // take_events() has returned, or from the program when the ring has
    // room - so no entry can see two of its completions; the body's 5.7 us
    // (551 cycles at 96 MHz) against a packet's 45.5 us leaves no packet
    // waiting in practice. The meter is read before rx_bytes() at the
    // start and after it at the end, so no packet in `got` lacks its
    // entry.
    //
    // At most 5 more, and one for each repeat dropped by its PID, stray
    // completion or FIFO overflow the window counted (each a flag that,
    // served alone, takes an entry and brings no bytes): the entry in the
    // gap between the two reads at each end, one at each since one buffer
    // stands armed (2), and one control transfer a host may send unasked
    // (3). This upper bound takes the host's packets as whole: the host
    // writes 4096-byte blocks, and every received count of the runs
    // measured is a multiple of 64 with as many entries as packets; a host
    // that sent short packets would raise the count above it.
    const uint32_t out_flags = static_cast<uint32_t>(static_cast<uint16_t>(Usb::toggle_errors() - repeats0)) +
                               static_cast<uint32_t>(static_cast<uint16_t>(Usb::errors() - errors0)) +
                               static_cast<uint32_t>(static_cast<uint16_t>(Usb::overruns() - fifo0));
    const uint32_t out_packets = (got + 63u) / 64u;
    bench.verdict("the vector entered once for each packet drained, and at most 5 times more besides the "
                  "repeats, stray completions and FIFO overflows",
                  out_packets != 0u && out_entries >= out_packets && out_entries <= out_packets + 5u + out_flags);
}

// =============================================================================
// l - the receive length, filed per endpoint (host: y)
// =============================================================================
void tl_lengths() {
    if (!need_host()) {
        return;
    }
    if (!settle_port()) {
        skip_pouring();
        return;
    }
    print(serial, "  10 s of echo with the lengths counted: run the script's y now (its opening "
                  "of the port sets a line coding too)",
          crlf);
    const uint32_t ep0 = Usb::received(0);
    const uint32_t bulk = Usb::received(data_endpoint);
    const uint32_t port = Port::rx_bytes();
    const uint32_t codings = Port::coding_changes();
    if (wait_for_traffic(10000u) == 0u) {
        bench.skip("the host sent nothing");
        return;
    }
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
    }
    const uint32_t ep0_bytes = Usb::received(0) - ep0;
    const uint32_t bulk_bytes = Usb::received(data_endpoint) - bulk;
    const uint32_t port_bytes = Port::rx_bytes() - port;
    const uint32_t coding_count = Port::coding_changes() - codings;
    print(serial, "  endpoint 0 filed ", ep0_bytes, " bytes over ", coding_count,
          " line codings; endpoint ", data_endpoint, " filed ", bulk_bytes, " where the class "
          "took ", port_bytes, crlf);
    bench.verdict("every byte the class took on the bulk OUT came from a length RX_LEN reported "
                  "for endpoint 2",
                  bulk_bytes > 0u && bulk_bytes == port_bytes);
    bench.verdict("and endpoint zero's OUT data stages filed seven bytes a line coding - the one "
                  "register telling the two endpoints apart by the status beside it",
                  ep0_bytes == 7u * coding_count);
}

// =============================================================================
// t - the toggle under a lost packet (host: d)
// =============================================================================
void tt_toggle() {
    if (!need_pour("d", 6000u)) {
        return;
    }
    StreamCheck check;
    (void)drain(check, 100);
    const uint32_t jumps_before = check.jumps;
    const uint16_t mismatches_before = Usb::toggle_errors();

    // THE STAGED LOSS: the PID the bulk OUT expects, flipped. The host's
    // next packet then carries the other PID - the silicon acknowledges
    // it, the driver drops it as a repeat - and the one after it matches.
    // Read and written under ONE guard: the vector flips the toggle at
    // every packet it takes, and a packet landing between a read outside
    // the guard and the write would make the "flip" write back the value
    // the vector had just set - no mismatch staged at all.
    bool pid = false;
    {
        InterruptGuard guard;
        pid = Usb::out_toggle(data_endpoint);
        (void)Usb::set_out_toggle(data_endpoint, !pid);
    }
    const uint32_t taken = drain(check, 200);
    const uint16_t mismatches = static_cast<uint16_t>(Usb::toggle_errors() - mismatches_before);
    const uint32_t jumps = check.jumps - jumps_before;
    print(serial, "  the bulk OUT expected DATA", pid ? 1 : 0, " and was told DATA", pid ? 0 : 1,
          "; 200 ms took ", taken, " bytes, ", mismatches, " packets dropped by their PID, ", jumps,
          " jumps, the last of ", check.last_jump, " bytes", crlf);
    if (taken == 0u && mismatches > 2u) {
        // THE SILICON DID NOT ACKNOWLEDGE THE MISMATCH: the host is sending
        // the same packet again and again. Put the PID back, and say so.
        (void)Usb::set_out_toggle(data_endpoint, pid);
        print(serial, "  the stream stalled: the block does not acknowledge a mismatched PID, so "
                      "the host repeats it - the PID put back",
              crlf);
    }
    bench.verdict("exactly one packet is dropped by its PID, and it is the one the flip "
                  "mismatched",
                  mismatches == 1u);
    bench.verdict("the stream shows one jump of one packet (at most 64 bytes) and runs on in step "
                  "after it",
                  jumps == 1u && check.last_jump > 0u && check.last_jump <= 64u && taken > 0u);
}

// =============================================================================
// b - the automatic pause (host: d)
// =============================================================================
/// What the block did while nobody served it: the vector held off for
/// `ms` under the pour, INT_ST polled all the while. Every change of that
/// byte is a transaction the block TOOK - and one it took over the last,
/// since the handler that would have read the last is the one held off.
struct Hold {
    uint8_t flags_at_start;
    uint8_t status_at_start;
    uint8_t flags_at_end;
    uint8_t rx_ctrl;
    uint32_t changes;
};

Hold hold_vector(uint32_t ms) {
    Hold h{};
    Pfic::disable(Irq::usbfs);
    h.flags_at_start = Usb::flags();
    h.status_at_start = Usb::status();
    h.rx_ctrl = Usb::regs().UEP[data_endpoint].RX_CTRL;
    uint8_t last = h.status_at_start;
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < ms) {
        const uint8_t now = Usb::status();
        if (now != last) {
            ++h.changes;
            last = now;
        }
    }
    h.flags_at_end = Usb::flags();
    Pfic::enable(Irq::usbfs);
    return h;
}

void tb_pause() {
    if (!need_pour("d", 6000u)) {
        return;
    }
    StreamCheck check;
    (void)drain(check, 50);
    const uint16_t overflows_before = Usb::overruns();
    const uint16_t repeats_on = Usb::toggle_errors();

    // WITH THE PAUSE: the vector held off for 20 ms under the pour, the
    // port drained just before so the bulk OUT is armed.
    const Hold on = hold_vector(20);
    const uint32_t jumps_before = check.jumps;
    (void)drain(check, 200);
    const uint32_t jumps_paused = check.jumps - jumps_before;
    print(serial, "  pause ON, vector held 20 ms: flags ", hex(on.flags_at_start), " then ",
          hex(on.flags_at_end), ", INT_ST ", hex(on.status_at_start), " changing ", on.changes,
          " times, the bulk OUT answering ", hex(on.rx_ctrl), "; afterwards ", jumps_paused,
          " jumps, ", Usb::toggle_errors() - repeats_on, " packets dropped by their PID, FIFO "
          "overflows ", Usb::overruns() - overflows_before, crlf);
    bench.verdict("the first packet after the vector was held raised the completion flag and "
                  "the status byte changed ONCE, for it, and never again in 20 ms - with the "
                  "endpoint's own register still answering ACK: the block holds the bus off by "
                  "itself",
                  (on.flags_at_end & usbfs_uif_transfer) != 0u && on.changes <= 1u &&
                      (on.rx_ctrl & usbfs_uep_res_mask) == usbfs_uep_res_ack);
    bench.verdict("so nothing is lost: no jump, no packet dropped by its PID, no overflow",
                  jumps_paused == 0u && Usb::toggle_errors() == repeats_on &&
                      Usb::overruns() == overflows_before);

    // WITHOUT IT: the same hold, the pause cleared - staged, and put back.
    // The port is drained first, as before the first hold: the print
    // above let the ring fill, and a full ring leaves the OUT endpoint
    // unarmed, which is a hold that could lose nothing.
    (void)drain(check, 50);
    const uint32_t jumps_before_off = check.jumps;
    const uint16_t repeats_off = Usb::toggle_errors();
    Usb::auto_pause(false);
    const Hold off = hold_vector(20);
    Usb::auto_pause(true);
    (void)drain(check, 200);
    const uint32_t jumps_unpaused = check.jumps - jumps_before_off;
    print(serial, "  pause OFF, vector held 20 ms: flags ", hex(off.flags_at_start), " then ",
          hex(off.flags_at_end), ", INT_ST ", hex(off.status_at_start), " changing ", off.changes,
          " times, the bulk OUT answering ", hex(off.rx_ctrl), "; afterwards ", jumps_unpaused,
          " jumps (the last of ", check.last_jump, " bytes), ", Usb::toggle_errors() - repeats_off,
          " packets dropped by their PID; state=", state_name(Device::state()), crlf);
    bench.verdict("WITHOUT THE PAUSE THE BLOCK GOES ON TAKING PACKETS into the buffer nobody has "
                  "read: the status byte changed under the held vector, each change a packet "
                  "over the last - which is why init() sets it",
                  off.changes > 1u);
    bench.verdict("and with it back the port carries on configured", Device::configured() &&
                                                                       Usb::auto_pause());
}

// =============================================================================
// h - the bus floor: the pour drained at every rung of HCLK (host: d)
// =============================================================================
void th_ladder_data() {
    if (!need_pour("d", 6000u)) {
        return;
    }
    uint32_t bytes[ladder_rungs] = {};
    uint32_t jumps[ladder_rungs] = {};
    uint16_t overflows[ladder_rungs] = {};
    for (uint8_t i = 0; i < ladder_rungs; ++i) {
        switch_hclk(ladder[i]);
        StreamCheck check;
        const uint16_t ov0 = Usb::overruns();
        bytes[i] = drain(check, 300);
        jumps[i] = check.jumps;
        overflows[i] = static_cast<uint16_t>(Usb::overruns() - ov0);
    }
    switch_hclk(SysClock::hz);
    for (uint8_t i = 0; i < ladder_rungs; ++i) {
        print(serial, "  HCLK ", ladder[i] / 1000UL, " kHz: ", bytes[i], " bytes in 300 ms, ",
              jumps[i], " jumps, ", overflows[i], " FIFO overflows", crlf);
    }
    bool above = true;
    for (uint8_t i = 0; i < ladder_rungs; ++i) {
        if (ladder[i] >= usbfs_min_hclk_hz) {
            above = above && bytes[i] > 0u && jumps[i] == 0u && overflows[i] == 0u;
        }
    }
    const uint8_t low = ladder_rungs - 1u;
    bench.verdict("the pour is carried with no jump and no overflow at every rung of HCLK from "
                  "96 MHz down to the driver's floor",
                  above);
    bench.verdict("and at the lowest rung it is not carried whole (the rung between the floor and "
                  "it is printed above - bytes lost there in some runs and not in others, which "
                  "is why the floor is where it is)",
                  bytes[low] == 0u || jumps[low] != 0u || overflows[low] != 0u);
    bench.verdict("and the port is configured at the suite's own rate again", Device::configured());
}


// =============================================================================
// k - the USB divider at 1: the PLL at 48 MHz
// =============================================================================
void tk_divider() {
    Device::stop();
    fresh_port();
    Usb::release();
    pause_ms(20);
    console_drain();   // the console is rebuilt on the new tree below
    const uint8_t code96 = Rcc::usb_prescaler();
    const bool tree = Clock48::init();
    (void)Serial::init(Clock48{}, 115200);
    (void)Ticker::init(Clock48{});
    const uint8_t code48 = Rcc::usb_prescaler();
    const bool up = Usb::init(Clock48{});
    Device::start();
    const uint32_t took = wait_configured(2000u);
    const bool port_ok = Port::configured() && Port::out_armed();
    const uint16_t overruns = Usb::overruns();
    print(serial, "  the PLL at 48 MHz: USBPRE code ", code48, " (/", usbpre_divider(code48),
          "; it was ", code96, ", /", usbpre_divider(code96), ", at 96), configured in ", took,
          " ms, FIFO overflows ", overruns, crlf);
    Device::stop();
    Usb::release();
    pause_ms(20);
    (void)brio::console_drain<Ruler48, Serial>();   // at 48 MHz; a wedged console shows as missing lines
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
    bench.verdict("and on /1 the host enumerates the device to CONFIGURED, the port armed, no "
                  "FIFO overflow",
                  took != 0u && port_ok && overruns == 0u);
    bench.verdict("and the suite's own tree is back, enumerated again", back != 0u);
}

// =============================================================================
// h - the bulk halt, from the host (host: h) - letter g in the menu
// =============================================================================
struct EpView {
    uint8_t res_rx;
    uint8_t res_tx;
    bool tog_rx;
    bool tog_tx;
};
EpView ep_view() {
    const uint8_t rx = Usb::regs().UEP[data_endpoint].RX_CTRL;
    const uint8_t tx = Usb::regs().UEP[data_endpoint].TX_CTRL;
    return {static_cast<uint8_t>(rx & usbfs_uep_res_mask), static_cast<uint8_t>(tx & usbfs_uep_res_mask),
            (rx & usbfs_uep_tog) != 0u, (tx & usbfs_uep_tog) != 0u};
}
const char* res_name(uint8_t r) {
    switch (r) {
        case usbfs_uep_res_ack: return "ACK";
        case usbfs_uep_res_none: return "NONE";
        case usbfs_uep_res_nak: return "NAK";
        default: return "STALL";
    }
}

void tg_halt() {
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
        if (halted_at == 0u && Usb::stalled(out_ep) && Usb::stalled(in_ep)) {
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
    print(serial, "  before: OUT ", res_name(before.res_rx), " IN ", res_name(before.res_tx),
          ", toggles RX ", before.tog_rx ? 1 : 0, " TX ", before.tog_tx ? 1 : 0, crlf);
    print(serial, "  halted at ", halted_at, " ms: OUT ", res_name(at_halt.res_rx), " IN ",
          res_name(at_halt.res_tx), ", toggles RX ", at_halt.tog_rx ? 1 : 0, " TX ",
          at_halt.tog_tx ? 1 : 0, crlf);
    print(serial, "  cleared at ", cleared_at, " ms: OUT ", res_name(at_clear.res_rx), " IN ",
          res_name(at_clear.res_tx), ", toggles RX ", at_clear.tog_rx ? 1 : 0, " TX ",
          at_clear.tog_tx ? 1 : 0, "; ", after_clear, " bytes arrived after it", crlf);
    if (halted_at == 0u) {
        bench.skip("the host halted nothing - the host end is the bench's USB script, started "
                   "in the window above");
    } else {
        bench.verdict("the host's SET_FEATURE(ENDPOINT_HALT) halts each bulk direction: the "
                      "stack hands it to stall() and both responses read STALL",
                      at_halt.res_rx == usbfs_uep_res_stall && at_halt.res_tx == usbfs_uep_res_stall);
        bench.verdict("its CLEAR_FEATURE takes the halt off and puts BOTH toggles back to DATA0 "
                      "(USB 2.0 9.4.5) - the host's own toggles are reset by the same request",
                      cleared_at != 0u && !at_clear.tog_rx && !at_clear.tog_tx);
        bench.verdict("and the OUT endpoint is armed again as it was before the halt: the packet "
                      "the host writes after the clear arrives (the host judges its echo)",
                      at_clear.res_rx == before.res_rx && after_clear == 64u);
    }
    const EpView left = ep_view();
    Device::stop();
    pause_ms(500);
    Device::start();
    const uint32_t back = wait_configured(2000u);
    const EpView fresh = ep_view();
    print(serial, "  reconnected: configured in ", back, " ms; toggles RX ", left.tog_rx ? 1 : 0,
          " TX ", left.tog_tx ? 1 : 0, " before it, RX ", fresh.tog_rx ? 1 : 0, " TX ",
          fresh.tog_tx ? 1 : 0, " after", crlf);
    bench.verdict("and a reconnect gives the host a fresh device whose configuration starts "
                  "both bulk toggles at DATA0, whatever the last one left",
                  back != 0u && !fresh.tog_rx && !fresh.tog_tx);
}

// =============================================================================
// r - the pool: one that fits exactly, and a number's halves moved
// =============================================================================
/// A buffer register's place in the pool: its address's low bits, which
/// is all it reads back, against endpoint zero's at the pool's start.
uint16_t slot_of(uint8_t n) {
    return static_cast<uint16_t>((Usb::regs().UEP_DMA[n] - Usb::regs().UEP_DMA[0]) & 0xFFFFu);
}

void tr_pool() {
    // THE CLAIM ORDER, on the default pool with the host away: the
    // pull-up down and every endpoint but zero released, then claims in
    // an order no CDC class makes - an IN half before its OUT half with
    // other claims between, an IN half moved up by its own OUT, and a
    // move refused because the half it would move is armed.
    Device::stop();
    pause_ms(20);
    Usb::deconfigure_endpoints();
    const uint16_t free0 = Usb::buffer_free();
    bool ok = Usb::configure_endpoint(usb_ep_in(2), UsbEndpointType::bulk, 64);   // 2 IN at 64
    ok = Usb::configure_endpoint(usb_ep_out(3), UsbEndpointType::bulk, 64) && ok; // 3 OUT at 128
    const uint16_t two_alone = slot_of(2);
    ok = Usb::configure_endpoint(usb_ep_out(2), UsbEndpointType::bulk, 64) && ok; // 2 moves to 192
    const uint16_t two_moved = slot_of(2);
    ok = Usb::configure_endpoint(usb_ep_in(4), UsbEndpointType::bulk, 64) && ok;  // 4 IN at 320
    ok = Usb::configure_endpoint(usb_ep_out(4), UsbEndpointType::bulk, 64) && ok; // beside: OUT 320, IN 384
    const uint16_t four = slot_of(4);
    ok = Usb::configure_endpoint(usb_ep_out(5), UsbEndpointType::bulk, 64) && ok; // 5 OUT at 448
    ok = Usb::configure_endpoint(usb_ep_in(5), UsbEndpointType::bulk, 64) && ok;  // beside: IN 512
    const uint16_t five = slot_of(5);
    ok = Usb::configure_endpoint(usb_ep_in(6), UsbEndpointType::interrupt, 8) && ok;   // 6 IN at 576
    const uint8_t one = 0x5A;
    const bool armed = Usb::submit_in(6, std::span<const uint8_t>(&one, 1));
    ok = Usb::configure_endpoint(usb_ep_out(7), UsbEndpointType::bulk, 64) && ok; // 7 OUT at 640
    const bool refused = !Usb::configure_endpoint(usb_ep_out(6), UsbEndpointType::bulk, 64);
    const uint16_t six = slot_of(6);
    const uint16_t left = Usb::buffer_free();
    print(serial, "  the default pool, ", free0, " bytes free past endpoint zero: number 2's IN "
                  "half alone at ", two_alone, ", the pair moved to ", two_moved,
          " by its OUT claim; number 4 at ", four, " (its IN half moved up), number 5 at ", five,
          "; number 6's OUT claim ", refused ? "REFUSED" : "taken", " with its IN half armed, "
                                                                   "which stays at ", six,
          "; ", left, " bytes free", crlf);
    bench.verdict("A NUMBER'S HALVES MOVE TOGETHER: an IN half claimed before its OUT half, with "
                  "another claim between, goes with the OUT half to a fresh 128 bytes, the OUT "
                  "half first - the buffer register following it",
                  ok && two_alone == 64u && two_moved == 192u);
    bench.verdict("an IN half claimed LAST before its own OUT half moves up by 64 instead, and an "
                  "OUT half's IN partner lands beside it",
                  four == 320u && five == 448u);
    bench.verdict("and a claim that would move an ARMED half is refused, the armed half staying "
                  "where it is - 256 bytes of the pool left",
                  armed && refused && six == 576u && left == 256u);
    Usb::deconfigure_endpoints();

    // THE POOL THAT FITS EXACTLY: a device of the same descriptors on
    // Usbfs<256>, enumerated, every byte of the pool spent, and an echo.
    Usb::release();
    pause_ms(300);
    small_pool = true;
    const bool up = Usb256::init(clock);
    // The baseline before the pull-up, the port's rings emptied: a host
    // may write from the moment the port exists (fresh_port()'s reason).
    Port256::discard();
    const uint32_t rx0 = Port256::rx_bytes();
    Device256::start();
    const bool conf = wait_ms_until([] { return Device256::configured(); }, 2000u) != 0u;
    print(serial, "  Usbfs<256>: ", conf ? "configured" : "NOT configured", ", ",
          Usb256::buffer_used(), " of ", Usb256::pool_size, " bytes spent; run the script's y "
          "now (an echo for 9 s)", crlf);
    bench.verdict("A POOL OF 256 - endpoint zero's 64 and a CDC port's three halves - enumerates "
                  "with not one byte left",
                  up && conf && Usb256::buffer_free() == 0u && Usb256::buffer_used() == 256u &&
                      Port256::configured() && Port256::out_armed());
    uint32_t echoed = 0;
    uint32_t idle_since = Ticker::millis();
    const uint32_t t1 = Ticker::millis();
    uint8_t buf[64];
    while (Ticker::millis() - t1 < 15'000u) {
        uint32_t n = 0;
        while (n < sizeof buf && Port256::read_byte(buf[n])) {
            ++n;
        }
        for (uint32_t w = 0; w < n;) {
            w += Port256::write_bulk(std::span<const uint8_t>(buf + w, n - w));
        }
        echoed += n;
        if (n != 0u) {
            idle_since = Ticker::millis();
        } else if (echoed != 0u && Ticker::millis() - idle_since > 1500u) {
            break;
        }
    }
    print(serial, "  echoed ", echoed, " of ", Port256::rx_bytes() - rx0, " bytes, ring overruns ",
          Port256::rx_overruns(), ", FIFO overflows ", Usb256::overruns(), crlf);
    if (echoed == 0u) {
        bench.skip("the host sent nothing");
    } else {
        bench.verdict("and it carries the echo: every byte received went back, no overrun, no "
                      "overflow (the host judges the bytes)",
                      Port256::rx_bytes() - rx0 == echoed && Port256::rx_overruns() == 0u &&
                          Usb256::overruns() == 0u);
    }
    Device256::stop();
    Usb256::release();
    pause_ms(300);
    small_pool = false;
    (void)Usb::init(clock);
    Device::start();
    const uint32_t back = wait_configured(2000u);
    bench.verdict("and the device on the default pool enumerates again", back != 0u);
}

// =============================================================================
// q - the pour at 6 MHz, every packet numbered (host: q)
// =============================================================================
/// The host's packets: bytes 0-1 a 16-bit number, bytes 2..63 that number
/// plus their index, modulo 256 - so a whole packet missing is a JUMP in
/// the numbers with every block intact, and a packet written wrong is a
/// block that is not its own number's.
struct SeqCheck {
    uint8_t blk[64] = {};
    uint8_t fill = 0;
    uint16_t expect = 0;
    bool started = false;
    bool syncing = false;
    uint32_t packets = 0;
    uint32_t missing = 0;
    uint32_t jumps = 0;
    uint32_t singles = 0;   ///< jumps of exactly one packet
    uint32_t backward = 0;
    uint32_t corrupt = 0;
    uint32_t skipped = 0;
    /// The first two blocks that were not a packet, each byte classed
    /// against the packet expected there ('n'), the one before it ('p')
    /// or neither ('?') - what tells a packet written late from one
    /// written wrong.
    char shape[2][65] = {};
    uint8_t shapes = 0;

    static bool byte_of(const uint8_t* b, uint8_t j, uint16_t seq) {
        if (j == 0u) {
            return b[0] == static_cast<uint8_t>(seq & 0xFFu);
        }
        if (j == 1u) {
            return b[1] == static_cast<uint8_t>(seq >> 8);
        }
        return b[j] == static_cast<uint8_t>(seq + j);
    }

    bool whole() const {
        const uint16_t seq = static_cast<uint16_t>(blk[0] | (blk[1] << 8));
        for (uint8_t j = 2; j < 64u; ++j) {
            if (blk[j] != static_cast<uint8_t>(seq + j)) {
                return false;
            }
        }
        return true;
    }

    void take(uint8_t b) {
        blk[fill] = b;
        fill = static_cast<uint8_t>(fill + 1u);
        if (fill < 64u) {
            return;
        }
        if (whole()) {
            const uint16_t seq = static_cast<uint16_t>(blk[0] | (blk[1] << 8));
            if (started) {
                const uint16_t gap = static_cast<uint16_t>(seq - expect);
                if (gap != 0u && gap < 0x8000u) {
                    missing += gap;
                    ++jumps;
                    if (gap == 1u) {
                        ++singles;
                    }
                } else if (gap != 0u) {
                    ++backward;
                }
            }
            started = true;
            expect = static_cast<uint16_t>(seq + 1u);
            ++packets;
            fill = 0;
            syncing = false;
            return;
        }
        // Not a packet: counted once, then the window slides a byte at a
        // time until a whole one lines up again. Before the first whole
        // packet the window is only finding the packets' edges - a rung
        // begins wherever the last one stopped reading - and that is not
        // counted.
        if (!syncing && started) {
            ++corrupt;
            syncing = true;
            if (shapes < 2u) {
                for (uint8_t j = 0; j < 64u; ++j) {
                    shape[shapes][j] = byte_of(blk, j, expect)                          ? 'n'
                                       : byte_of(blk, j, static_cast<uint16_t>(expect + 1u)) ? 'x'
                                       : byte_of(blk, j, static_cast<uint16_t>(expect - 1u)) ? 'p'
                                                                                           : '?';
                }
                shape[shapes][64] = '\0';
                ++shapes;
            }
        }
        for (uint8_t j = 0; j < 63u; ++j) {
            blk[j] = blk[j + 1u];
        }
        fill = 63;
        ++skipped;
    }
};

void tq_numbered() {
    if (!need_pour("q", 6000u)) {
        return;
    }
    constexpr uint32_t rungs[3] = {SysClock::hz, usbfs_min_hclk_hz, 6'000'000UL};
    constexpr uint32_t windows_ms[3] = {2000u, 4000u, 5000u};
    SeqCheck checks[3];
    uint16_t overflows[3] = {};
    for (uint8_t i = 0; i < 3u; ++i) {
        switch_hclk(rungs[i]);
        const uint16_t ov0 = Usb::overruns();
        const uint32_t t0 = Ticker::millis();
        uint8_t b = 0;
        while (Ticker::millis() - t0 < windows_ms[i]) {
            if (Port::read_byte(b)) {
                checks[i].take(b);
            }
        }
        overflows[i] = static_cast<uint16_t>(Usb::overruns() - ov0);
    }
    switch_hclk(SysClock::hz);
    for (uint8_t i = 0; i < 3u; ++i) {
        print(serial, "  HCLK ", rungs[i] / 1000UL, " kHz, ", windows_ms[i], " ms: ",
              checks[i].packets, " whole packets, ", checks[i].missing, " missing in ",
              checks[i].jumps, " jumps (", checks[i].singles, " of one packet), ",
              checks[i].backward, " backward, ", checks[i].corrupt,
              " blocks not a packet (", checks[i].skipped, " bytes slid past), ", overflows[i],
              " FIFO overflows", crlf);
        for (uint8_t k = 0; k < checks[i].shapes; ++k) {
            print(serial, "    a block that was not a packet, byte by byte against the one "
                          "expected (n), the one after it (x) and the one before (p): ", checks[i].shape[k], crlf);

        }
    }
    for (uint8_t i = 0; i < 2u; ++i) {
        bench.verdict(i == 0u ? "at the suite's own rate every numbered packet arrives whole "
                                "and in order"
                              : "and at the driver's floor, 12 MHz, the same",
                      checks[i].packets > 0u && checks[i].missing == 0u &&
                          checks[i].corrupt == 0u && checks[i].backward == 0u &&
                          overflows[i] == 0u);
    }
    // AT 6 MHz THE LOSS IS PACKETS WRITTEN WRONG, NOT PACKETS MISSING.
    // A mangled block reads as no packet, and the next whole one is then
    // ONE number ahead: a jump of one is the mangled packet itself. A
    // mangled block that happens to read as an older whole packet (a
    // backward number) makes the jump after it long. So: every block not
    // a packet is matched by a jump (one either way for the window's
    // edges), and every jump longer than one follows a backward number.
    //
    // PRINTED, NOT JUDGED: 6 MHz is below the driver's floor
    // (usbfs_min_hclk_hz, 12 MHz, ch32vx03/usbfs.hpp), where nothing is
    // promised - the rung is the contrast that shows what the floor is
    // for, and its figures are the finding.
    const SeqCheck& low = checks[2];
    const uint32_t longs = low.jumps - low.singles;
    const uint32_t matched = low.corrupt > low.jumps ? low.corrupt - low.jumps
                                                     : low.jumps - low.corrupt;
    print(serial, "  FINDING, below the floor at 6 MHz: ", low.corrupt, " blocks not a packet "
          "against ", low.jumps, " jumps (", matched, " apart), ", longs,
          " jump(s) longer than one against ", low.backward, " backward number(s), ",
          overflows[2], " FIFO overflows", crlf);
    bench.verdict("and no FIFO overflow at the two rungs at or above the floor",
                  overflows[0] == 0u && overflows[1] == 0u);
    bench.verdict("and the port is configured at the suite's own rate again", Device::configured());
}
// =============================================================================
// s - suspend and resume, and the wake-up lines (host: s)
// =============================================================================
/// The wake-up line table 9-3 also names and the driver does not arm - 20
/// on the CH32V303, 18 on the CH32V203 - armed by hand as the contrast.
constexpr uint8_t other_wakeup_line =
    Usb::wakes_on_line18 ? Exti::line_usbfs_wakeup : Exti::line_usbd_wakeup;
constexpr Irq other_wakeup_irq = Usb::wakes_on_line18 ? Irq::usbfs_wakeup : Irq::usb_wakeup;
volatile uint32_t other_hits = 0;

void ts_suspend() {
    if (!need_host()) {
        return;
    }
    // Both lines table 9-3 names for this class's wake-up, each as an
    // interrupt: the driver's own, and the other by hand.
    (void)Usb::arm_wakeup(true);
    (void)Exti::clear(other_wakeup_line);
    (void)Exti::sense(other_wakeup_line, ExtiSense::rising);
    (void)Exti::interrupt(other_wakeup_line, true);
    Pfic::enable(other_wakeup_irq);

    const uint32_t suspends = Device::suspends();
    const uint32_t resumes = Device::resumes();
    const uint32_t wake_own = Usb::wakeups();
    const uint32_t wake_other = other_hits;
    print(serial, "  20 s for the host to let the port suspend (the script's s)", crlf);
    if (wait_ms_until([&] { return Device::suspends() != suspends; }, 20000u) == 0u) {
        bench.skip("this host did not let the bus go idle");
    } else {
        const uint8_t masters = P::bus_masters_active();
        const uint32_t own_at_suspend = Usb::wakeups() - wake_own;
        print(serial, "  suspended: suspends=", Device::suspends(), " state register says ",
              Usb::suspended() ? "suspended" : "awake", ", bus masters=", masters,
              ", the wake-up line fired ", own_at_suspend, " times so far; 20 s for the resume",
              crlf);
        bench.verdict("the controller reports the bus going idle as a suspend, and its state "
                      "register agrees",
                      Usb::suspended());
        bench.verdict("a suspended controller still holds its bus-master count, deliberately",
                      masters == 1u);
        // Judged below on the counter itself.
        (void)wait_ms_until([&] { return Device::resumes() != resumes; }, 20000u);
        pause_ms(200);
        const uint32_t hits_own = Usb::wakeups() - wake_own;
        const uint32_t hits_other = other_hits - wake_other;
        print(serial, "  then: resumes=", Device::resumes(), " resets=", Device::resets(),
              " state=", state_name(Device::state()), "; the driver's wake-up line ",
              Usb::wakeup_line, " fired ", hits_own, " times, line ", other_wakeup_line, " ",
              hits_other, crlf);
        if (Device::resumes() == resumes) {
            bench.skip("the resume did not come in twenty seconds; the port may need touching "
                       "at the host end");
        } else {
            bench.verdict("the resume is reported and the port is configured as it was",
                          Device::configured() && Port::configured());
            bench.verdict("and the host's resume reached the core through the line the driver "
                          "arms - once, at the resume and not at the suspend - and never "
                          "through the other line table 9-3 names",
                          own_at_suspend == 0u && hits_own == 1u && hits_other == 0u);
        }
    }
    Pfic::disable(other_wakeup_irq);
    (void)Exti::release(other_wakeup_line);
    (void)Usb::arm_wakeup(false);
}

// ===========================================================================
// The menu
// ===========================================================================
void banner() {
    print(serial, crlf, "test_vx03_usbfs - ", device::part_name, ", the host/device controller of "
                        "RM ch. 23 in device mode under the CDC ACM stack; HCLK ",
          SysClock::hz, " Hz, the controller fed ", SysClock::usb_hz, crlf,
          "  the console is the probe's UART and P14 is the device: the host at its other end "
          "answers the letters d, n, y, w, v, l, t, b, h and s",
          crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_LEAF_VECTOR(usart1_handler) { (void)Serial::isr(); }

/// The controller's one line: every event of this block in device mode.
BRIO_CH32_VECTOR(usbfs_handler) {
    if (small_pool) {
        Device256::isr();
    } else {
        usb_meter.enter();
        Device::isr();
        usb_meter.leave();
    }
}
/// The two wake-up vectors: the driver's line through its body, the
/// other line counted by hand (letter s).
BRIO_CH32_LEAF_VECTOR(usb_wakeup_handler) {
    if constexpr (Usb::wakes_on_line18) {
        (void)Usb::wakeup_isr();
    } else if (brio::Exti::isr(brio::Exti::vector_lines(brio::Irq::usb_wakeup)) != 0u) {
        other_hits = other_hits + 1u;
    }
}
BRIO_CH32_LEAF_VECTOR(usbfs_wakeup_handler) {
    if constexpr (!Usb::wakes_on_line18) {
        (void)Usb::wakeup_isr();
    } else if (brio::Exti::isr(brio::Exti::vector_lines(brio::Irq::usbfs_wakeup)) != 0u) {
        other_hits = other_hits + 1u;
    }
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
    bench.letter('p', "the pads the block drives", tp_pads);
    bench.letter('u', "a reconnect: the pull-up dropped and raised", tu_reconnect);
    bench.letter('e', "the bus floor: an enumeration at HCLK 96 MHz down to 1.5", te_ladder_enumeration);
    bench.letter('f', "the frame counter the vendor's header names", tf_frames);
    bench.letter('d', "the FIFO overflow, and the sleep that fills it (host: d)", td_overflow);
    bench.letter('n', "the core asleep: the IN pour and an enumeration (host: r)", tn_asleep, false);
    bench.letter('y', "echo for 10 s (host: y)", ty_echo, false);
    bench.letter('j', "halts and clears over a running echo (host-assisted: j)", tj_halts, false);
    bench.letter('w', "the line coding and DTR from the host (host: w)", tw_line, false);
    bench.letter('v', "throughput both ways (host: v)", tv_throughput, false);
    bench.letter('l', "the receive length, filed per endpoint (host: y)", tl_lengths, false);
    bench.letter('t', "the toggle under a lost packet (host: d)", tt_toggle, false);
    bench.letter('b', "the automatic pause, on and off (host: d)", tb_pause, false);
    bench.letter('h', "the bus floor: the pour at HCLK 96 MHz down to 1.5 (host: d)", th_ladder_data, false);
    bench.letter('s', "suspend and resume, and the wake-up lines (host: s)", ts_suspend, false);
    bench.letter('k', "the USB divider at 1: the PLL at 48 MHz", tk_divider);
    bench.letter('g', "the bulk halt from the host (host: h)", tg_halt, false);
    bench.letter('r', "the pool: claims moved, and a pool of 256 (host: y)", tr_pool, false);
    bench.letter('q', "the pour at 6 MHz, every packet numbered (host: q)", tq_numbered, false);

    if (serial_ok) {
        print(serial, crlf, "boot: clk=", clock_ok ? "XT96" : "FAILED", " usb=", usb_ok ? "48MHz" : "FAILED",
              " tick=", tick_ok ? "STK" : "FAILED", crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            // THE LOOP IDLES (the file header): with the controller attached
            // the count is not zero and this returns at once.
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
