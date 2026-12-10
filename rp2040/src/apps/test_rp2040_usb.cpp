// test_rp2040_usb - the reference bench suite for the RP2040's USB
// device controller (rp2040/usb.hpp over datasheet 4.1) under the
// active-object device (util/usb/usb_device.hpp) and its CDC port
// (util/usb/cdc_port.hpp): enumeration against a real host, the port as a
// byte transport that never waits on the host, the class requests, the
// lifecycle the device owns.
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
// THE DEVICE IS AN ACTIVE OBJECT, so the suite runs a kernel: the device
// first in Tenuto's pack, the suite's own Probe (which takes the device's
// replies) after it. The letters are the menu's, run from main(), and
// every wait in them turns the kernel (pump()), and so does the console:
// every line goes through a TurningConsole (util/test_wait.hpp), which
// turns the kernel while the UART's ring is full instead of waiting on
// the wire. The longest a letter goes without turning it is what the
// device's worst answer reads, and judge_worst_answer() derives it.
//
// EVERY LETTER LEAVES THE PORT AS IT FOUND IT: what it poured it discards
// or drains, and every letter that judges the port first takes what the
// previous session left - the received bytes and the gap a session
// boundary marked, the reader's duty under RxRun's after_gap, which
// re-arms the receptions the gap held back - through one helper,
// port_quiet(), whose answer is always a verdict.
//
// TWO CONTROL PLANES OVER ONE CONTROLLER (letter x's second device) are a
// bench construct: nothing claims the controller for one of them, so the
// suite keeps one detached while the other is attached, and gives each
// its own port types (a port binds the panic drain of the device that
// lists it). They share the controller's drop instant and its cold line,
// so neither raises inside the other's minimum detach, after a cold boot
// either.
//
// What is exercised, letter by letter:
//   a  the controller and the enumeration, no host action needed: the
//      device attached (detached first on a re-run, so the minimum detach
//      is waited and the host sees the restart), clk_usb counted at
//      48 MHz, VBUS seen, the pull-up raised, then the host does what a
//      host does - the bus reset, the descriptors, the address, the
//      configuration - and the suite watches the state reach CONFIGURED,
//      the address non-zero, the setups counted, the device not
//      suspended, the port open with its receptions armed, the device's worst answer of the session inside
//      USB 2.0's 50 ms and inside the bound this suite's turns allow
//   u  A RE-ATTACH, no host action needed: a detach and an attach at once
//      - the device waits the minimum detach (100 ms and a tick) between
//      the drop and the raise, so the host always sees it: its bus reset
//      counted, the device enumerated afresh and configured
//   p  PRINT NEVER WAITS ON THE HOST, no host action needed: onto the
//      port detached (closed: nothing written, at once), and onto the
//      port configured with no program on the host reading it (what fits
//      written, the rest dropped, at once); what it poured is discarded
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
//      up): thirty-two writes of a packet from idle, which take no guard,
//      each timed alone with the controller's line held and the pass its
//      pend raises timed apart by the vector's meter when the line is let
//      go (util/usb/cdc_port_meter.hpp), three seconds of the device pouring
//      a counting pattern into the port as fast as the host takes it
//      (the pattern going on from what each write took, the port's count
//      held to the writes'), with the bulk IN's NAK latch read around
//      every entry of the vector (printed, not judged), then two seconds of what the host pours in,
//      judged byte by byte against the host's counting pattern, the vector's
//      entries and cycles of each phase beside the rates, the entries of
//      each phase judged against its packets and the pends the program
//      made (the bounds are derived beside the verdicts), and the
//      device's worst answer of the session again
//   x  (host-assisted) TWO PORTS IN ONE DEVICE: the one-port device
//      detached and a second device attached with a second port on
//      interfaces 2 and 3 (endpoints 3 and 4), enumerated to CONFIGURED;
//      fifteen seconds of port A echoing and port B echoing each byte
//      plus one, the host writing both; then the one-port device back
//   l  (host-assisted) LATE ANSWERS: sixteen rounds of the kernel held 30 ms
//      after a marker, the host's request abandoned at 5 ms and another
//      asked - after the late answer was offered, or inside the hold - its
//      answer judged byte for byte by the host; the setup packets counted,
//      then a re-attach (rp_usb_stage.hpp)
//   r  (host-assisted) A BUS RESET UNDER TRAFFIC: an echo through three host
//      resets, each inside a pour of packets, the resumption judged exact;
//      the numbered stream judged on the host, the resets counted here
//   s  (host-assisted) A SUSPEND UNDER TRAFFIC: an echo through two
//      autosuspends with the echo queued and in flight, each resumed; the
//      stream judged on the host, the suspends and resumes counted here
//
// build: boards = pico,weact2040
// build: monitor_speed = 115200

#include <stdint.h>
#include <optional>
#include <span>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "rp2040/clock.hpp"
#include "rp2040/nvic.hpp"
#include "rp2040/pin.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/ticker.hpp"
#include "rp2040/timer.hpp"
#include "rp2040/uart.hpp"
#include "rp2040/usb.hpp"
#include "kernel/shared.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/cdc_port_meter.hpp"
#include "util/usb/usb_device.hpp"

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

/// One turn of the kernel's loop (below): what every wait of a letter, and
/// the console while its ring is full, calls.
void pump();

/// The console every line goes through: the UART, the kernel turned while
/// its ring is full (util/test_wait.hpp, "A console that turns the
/// kernel").
using Console = TurningConsole<Serial, pump>;
constexpr Console console;

TestBench<Console, 16> bench;

/// The cycle counter letter v's costs are read on: clk_sys, the kernel
/// tick and SysTick's position composed (cortexm/ticker.hpp). Two reads
/// of it are some tens of cycles, inside every figure.
struct CycleRulerSys {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<CycleRulerSys>);

/// The port's platform, its guard counted while letter v writes
/// (util/usb/cdc_port_meter.hpp): the port takes none on a write, and the
/// count says so. A platform derived from P: the device accepts it as P's.
using CdcPlatform = MeteredGuard<P, CycleRulerSys>;
/// The vector's cost, letter v's: one meter around the device's body, the
/// call into the device's pass inside it - that call's frame (the branch,
/// the registers the pass saves and restores, the return) is in every
/// interval; the core's exception entry and exit are not.
IsrMeter<CycleRulerSys> usb_meter;

/// Letter v's NAK watch on the bulk IN (Usb::arm_nak_latch()). While
/// `nak_watch` is set the vector takes the endpoint's latch just before the
/// meter's first stamp and just after its second, outside the metered
/// interval, and counts the entries that found it set: `nak_before`, a NAK
/// answered between the last entry's end and this one's start - with the
/// port pouring, between the host's acknowledgement of a packet and the
/// vector's entry -, and `nak_inside`, one answered during the pass,
/// before it handed the next packet over. The latch holds one bit, so each
/// count is of entries, never of NAKs.
constexpr uint8_t bulk_in = usb_ep_in(2);   // Port's bulk IN: endpoint 2 of its template
SharedOf<P, uint8_t, By::main> nak_watch{0};
SharedOf<P, uint32_t, By::isr> nak_before{0};
SharedOf<P, uint32_t, By::isr> nak_inside{0};

using Port = UsbCdcPort<Usb, CdcPlatform, 0, 1, 2, 2048, 512>;
constexpr Port port;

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
using Device = UsbControlPlane<Usb, P, SysClock, Descriptors, Port>;

// LETTER x's DEVICE: a port on interfaces 0 and 1 (the one-port device's
// layout, a type of its own: two control planes do not share a class) and
// a SECOND one on interfaces 2 and 3, its notification on endpoint 3 and
// its bulk pair on endpoint 4 - one configuration of four interfaces, the
// descriptors glued in order. Its serial number differs so that the
// host's by-id names do too.
using PortA2 = UsbCdcPort<Usb, P, 0, 1, 2, 512, 512>;
using PortB = UsbCdcPort<Usb, P, 2, 3, 4, 512, 512>;
struct Descriptors2 {
    static constexpr auto device = Descriptors::device;
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + PortA2::descriptor_bytes + PortB::descriptor_bytes,
                                          PortA2::interface_count + PortB::interface_count),
                   PortA2::descriptors, PortB::descriptors);
    static constexpr auto serial_number = usb_string_descriptor("bench2");
    static std::span<const uint8_t> string(uint8_t index) {
        return index == 3u ? std::span<const uint8_t>(serial_number) : Descriptors::string(index);
    }
};
using Device2 = UsbControlPlane<Usb, P, SysClock, Descriptors2, PortA2, PortB>;
/// Which device the vector serves: letter x's two-port one while it runs.
/// Main context writes it, the vector reads it.
SharedOf<P, uint8_t, By::main> two_ports{0};

/// The suite's own active object: it takes the devices' replies, which the
/// letters read.
struct Probe : Fsm<Probe, UsbAttachReply, UsbDetached> {
    static inline EventQueue<Event, 4, P> queue;
    static inline volatile uint8_t attach_replies = 0;
    static inline volatile UsbAttachResult last_attach = UsbAttachResult::refused;
    static inline volatile uint8_t detach_replies = 0;
    static void init() { start(&running); }
    static Status running(const Event& e) {
        return brio::match(
            e,
            [](const UsbAttachReply& r) {
                last_attach = r.result;
                attach_replies = static_cast<uint8_t>(attach_replies + 1u);
                return handled();
            },
            [](const UsbDetached&) {
                detach_replies = static_cast<uint8_t>(detach_replies + 1u);
                return handled();
            },
            [](auto) { return unhandled(); });
    }
};

/// The device first: the pack's order is the priority (docs/design/usb.md).
using Kernel = Tenuto<P, Device, Device2, Probe>;

/// One turn of the kernel's loop and every event it can serve: what every
/// wait of a letter calls.
void pump() {
    (void)TimeEvents<P>::process();
    while (Kernel::step()) {
    }
}

/// The ruler every wait and span here is read on (util/test_wait.hpp):
/// the system timer's microsecond count (rp2040/timer.hpp): one bus read,
/// legal in any context, which a clk_sys change does not move.
struct Ruler {
    static uint32_t now() { return Timer::now_low(); }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
static_assert(brio::CycleRuler<Ruler>);

/// A fixed span with the kernel turned throughout.
void pump_us(uint32_t us) {
    (void)wait_until<Ruler>(
        [] {
            pump();
            return false;
        },
        us);
}
/// Wait for `done`, the kernel turned; the microseconds it took, nothing on a time-out.
template <typename F>
std::optional<uint32_t> pump_until(F done, uint32_t budget_us) {
    return cycles_until<Ruler>(
        [&done] {
            pump();
            return done();
        },
        budget_us);
}

bool within(uint32_t got, uint32_t want, uint32_t per_mille) {
    const uint32_t tol = static_cast<uint32_t>(static_cast<uint64_t>(want) * per_mille / 1000u);
    return got + tol >= want && got <= want + tol;
}
const char* state_name(UsbBusState s) {
    switch (s) {
    case UsbBusState::detached: return "detached";
    case UsbBusState::attaching: return "attaching";
    case UsbBusState::powered: return "powered";
    case UsbBusState::defaulted: return "default";
    case UsbBusState::addressed: return "addressed";
    case UsbBusState::configured: return "configured";
    case UsbBusState::dead: return "dead";
    }
    return "?";
}
const char* boot_name(BootCause c) {
    switch (c) {
    case BootCause::power_on: return "power-on";
    case BootCause::brown_out: return "brown-out";
    case BootCause::watchdog: return "watchdog";
    case BootCause::software: return "software";
    case BootCause::debugger: return "debugger";
    case BootCause::pin: return "pin";
    case BootCause::other: return "other";
    }
    return "?";
}

template <typename Dev>
bool configured() {
    return Dev::state().state == UsbBusState::configured && Port::tx_state() != PortState::closed;
}

/// The minimum detach in kernel ticks, and the one tick of the kernel's
/// minimum-wait rule: the least a raise can follow a drop by.
constexpr uint32_t min_detach_ticks = ticks_from_ms<P>(Usb::min_detach_ms) + 1u;

/// The attaches answered `attached` since the boot, by either device: the
/// first after a cold boot raises at once, every later one the minimum
/// after the last drop.
uint32_t attaches = 0;

/// Ask a device for the bus and wait for its answer (the minimum detach
/// included): true when it answered attached.
template <typename Dev>
bool attach(uint32_t budget_us = 1'000'000u) {
    const uint8_t before = Probe::attach_replies;
    (void)post<Dev>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
    const auto took = pump_until([before] { return Probe::attach_replies != before; }, budget_us);
    const bool up = took.has_value() && Probe::last_attach == UsbAttachResult::attached;
    attaches += up ? 1u : 0u;
    return up;
}
/// Ask a device to leave the bus and wait for the reply.
template <typename Dev>
bool detach() {
    const uint8_t before = Probe::detach_replies;
    (void)post<Dev>(UsbDetach{reply_to<Probe, UsbDetached>()});
    return pump_until([before] { return Probe::detach_replies != before; }, 100'000u).has_value();
}

/// The host's port opened: DTR raised by the open (pyserial raises it),
/// waited up to ten seconds, then 100 ms for the host's own start. A letter
/// that pours before the open counts the host's start in its window and
/// understates the device.
bool wait_host_open() {
    if (!pump_until([] { return Port::line_state().dtr; }, 10'000'000u)) {
        return false;
    }
    pump_us(100'000u);
    return true;
}

/// The port as a letter must find it (the file header): every received
/// run read and released - a gap among them, the reader's duty under
/// RxRun's after_gap, whose look pends the vector to arm the receptions
/// the gap held back - and the transmit ring waited out, for at most a
/// second, the kernel turned throughout. False when the port did not fall
/// quiet: a host still streaming into it, or one that does not take what
/// a letter left, which the caller reports as a failed premise.
template <typename Q>
bool port_quiet() {
    return pump_until(
               [] {
                   const RxRun run = Q::read_span();
                   (void)Q::consume(static_cast<uint32_t>(run.bytes.size()));
                   return run.bytes.empty() && !run.after_gap && Q::rx_pending() == 0u && Q::tx_idle();
               },
               1'000'000u)
        .has_value();
}

/// port_quiet() as a verdict, the one way a letter asks it: true when the
/// port fell quiet. `when` says which moment of the letter it was.
template <typename Q = Port>
bool quiet_port(const char* when) {
    const bool quiet = port_quiet<Q>();
    bench.verdict("the port falls quiet within a second - what the last session left read, its gap taken, the "
                  "transmit ring empty: ",
                  when, quiet);
    return quiet;
}

/// The n bytes at `bytes` into port Q, as much as it takes, the kernel
/// turned while it is full (util/test_wait.hpp's wait, no loop written
/// here), until all are taken or the ruler passes `deadline`: the bytes
/// taken. A host that stops reading fills the transmit ring, and what was
/// not taken by the deadline is the caller's to leave uncounted.
template <typename Q>
uint32_t write_all(const uint8_t* bytes, uint32_t n, uint32_t deadline) {
    const uint32_t now = Ruler::now();
    const uint32_t left = static_cast<int32_t>(deadline - now) > 0 ? deadline - now : 0u;
    uint32_t written = 0;
    (void)wait_until<Ruler>(   // run out: `written` says how far it got, which the caller counts
        [&] {
            written += Q::write_bulk(std::span<const uint8_t>(bytes + written, n - written)).n;
            if (written < n) {
                pump();
            }
            return written == n;
        },
        left);
    return written;
}

/// The answer of a timed wait as the console prints it, 0 for a time-out.
uint32_t shown(const std::optional<uint32_t>& took) { return took ? *took : 0u; }

/// The device's worst answer of the session (since the last bus reset; the
/// device keeps it alone), judged twice.
///
/// Against USB 2.0 9.2.6.3 and 9.2.6.4: the device stores `ticks`, a
/// difference of two tick readings, so the wait it stands for was under
/// ticks + 1 periods of the 1 ms tick; the host abandons a request
/// without a data stage, and a status stage after the data, after 50 ms,
/// so ticks + 1 <= 50.
///
/// Against what this suite allows. Every wait of a letter turns the kernel
/// each poll; the console turns it while the UART's ring is full; letter
/// a's frequency count, 32 ms with nothing turned, runs inside the host's
/// attach debounce, at least 100 ms after the raise before the host acts
/// (USB 2.0 7.1.7.3, TATTDB), when no request can come. Between two turns
/// there remains a print's formatting of one value and its copy of one run
/// into the ring, a letter's arithmetic, one pass of the vector and the
/// UART's and the tick's handlers - tens of microseconds, far under one
/// 1 ms period. A wait under one period reads 0 or 1 as a difference of
/// two tick readings: worst <= 1.
void judge_worst_answer() {
    const uint16_t worst = Device::tallies().worst_answer_ticks;
    print(console, "  the device's longest wait this session, from a setup packet or a control write's data to its "
                   "answer: ",
          worst, " ticks of 1 ms (under ", worst + 1u, " ms)", crlf);
    bench.verdict("the device answered every request inside USB 2.0's 50 ms (9.2.6.3, 9.2.6.4): its worst wait plus "
                  "the tick's one period is 50 ms at most",
                  worst + 1u <= 50u);
    bench.verdict("the kernel never went a tick unturned: the session's worst wait reads 1 tick at most",
                  worst <= 1u);
}

// =============================================================================
// a - the controller and the enumeration
// =============================================================================
void ta_enumerate() {
    // A re-run detaches first, so the attach below waits the minimum and
    // the host sees the restart.
    (void)detach<Device2>();
    two_ports.store(0u);
    (void)detach<Device>();
    const UsbDeviceTallies t0 = Device::tallies();
    const uint32_t start = Ruler::now();
    const bool attached = attach<Device>();
    const uint32_t attach_us = Ruler::now() - start;
    // The frequency count holds the kernel for its 32 ms window: here, at
    // once after the raise, the host is still in its attach debounce
    // (100 ms at least, USB 2.0 7.1.7.3) and asks nothing.
    const auto usb_hz = SysClock::count_hz(CountSource::clk_usb);
    const auto took = pump_until([] { return configured<Device>(); }, 1'500'000u);
    print(console, "  attach: ", attached ? "attached" : "NOT attached", " in ", attach_us, " us (boot: ",
          boot_name(Device::boot_cause()), "); the controller's stamps: raised ",
          Device::raised_at() - Device::dropped_at(), " ticks after the last drop (not judged: the stamps are the "
          "code under test, and the host's fresh enumeration below is what judges the detach); clk_usb counted ",
          usb_hz ? *usb_hz : 0u, " Hz, USB PLL locked=", PllUsb::locked(), ", VBUS detected=", Usb::vbus_detected(),
          ", pulled up=", Usb::pulled_up(), crlf);
    bench.verdict("the device attaches: the controller up with clk_usb counted at 48 MHz from the USB PLL, VBUS seen "
                  "(forced: the boards wire no VBUS pin), the pull-up raised",
                  attached && usb_hz && within(*usb_hz, usb_clk_hz, 1) && Usb::vbus_detected() && Usb::pulled_up());
    bench.verdict("the descriptors: the device's 18 bytes, the configuration's 67 (two interfaces, three endpoints), "
                  "four strings",
                  Descriptors::device.size() == 18u && Descriptors::configuration.size() == 67u &&
                      Descriptors::configuration[4] == 2u && Descriptors::string(3).size() == 12u &&
                      Descriptors::string(4).empty());

    const UsbDeviceTallies t1 = Device::tallies();
    print(console, "  the host took ", shown(took), " us to configure: state=", state_name(Device::state().state),
          " address=", Device::address(), " resets=", since(t1.resets, t0.resets), " setups=",
          since(t1.setups, t0.setups), " stalls=", since(t1.stalls, t0.stalls), " frame=", Usb::frame(), crlf);
    bench.verdict("the host enumerates the device to CONFIGURED within a second and a half of the raise",
                  took.has_value());
    bench.verdict("the host saw the attach as a new device: it reset the bus at least once and assigned a non-zero "
                  "address",
                  since(t1.resets, t0.resets) >= 1u && Device::address() != 0u);
    // What the board controls of the host's requests: the device reaches
    // CONFIGURED with a non-zero address only through SET_ADDRESS (from
    // DEFAULT to ADDRESSED) and SET_CONFIGURATION (from ADDRESSED), its
    // own state machine's two edges - so two setup packets at least. How
    // many more the host sends, and which of them the rules stall (a
    // device qualifier, a string the device has not, a vendor's probe), is
    // the host's choice: the stalls are printed above and not judged.
    bench.verdict("the device counted the setup packets of the two requests that alone take it to CONFIGURED at a "
                  "non-zero address (SET_ADDRESS, SET_CONFIGURATION)",
                  since(t1.setups, t0.setups) >= 2u);
    // The bus idle between the raise and the host's first reset reads as a
    // suspend; the bus reset ends it, and a configured device talking to
    // its host is not suspended.
    bench.verdict("after the enumeration the device does not read suspended, and the idle path's look is the "
                  "attached ceiling",
                  !Device::state().suspended && Device::sleep_ceiling() == SleepDepth{Usb::attached_ceiling});
    if (!quiet_port("after the enumeration")) {
        return;
    }
    bench.verdict("the port is open with every reception armed and nothing in flight",
                  Port::tx_state() == PortState::open && Port::armed() == Port::credits && Port::in_flight() == 0u &&
                      Port::tx_idle());
    bench.verdict("the controller handed out the notification's buffer, the bulk OUT's two halves and the bulk IN's "
                  "past endpoint zero's",
                  Usb::buffers_used() == Usb::buffers_start + 4u * 64u);
    const UsbLineCoding coding = Port::line_coding();
    print(console, "  line coding as found: ", coding.baud, "/", coding.data_bits, "/", coding.parity, "/",
          coding.stop_bits, " dtr=", Port::line_state().dtr, " coding changes=", Port::tallies().coding_changes.n,
          crlf);
    // Ten milliseconds of frames: the host's start-of-frame counter moves.
    const uint16_t f0 = Usb::frame();
    pump_us(10'000);
    const uint16_t frames = static_cast<uint16_t>((Usb::frame() - f0) & 0x7FFu);
    bench.verdict("the host's start-of-frame counter advances a frame a millisecond", frames >= 9u && frames <= 11u);
    const uint32_t errors = Usb::sie_errors();
    print(console, "  SIE errors standing since the attach: ", hex(errors), crlf);
    bench.verdict("no CRC, bit-stuff, overflow, timeout or data-sequence error", errors == 0u);
    judge_worst_answer();
}

// =============================================================================
// u - a re-attach: the device waits the minimum, the host always sees it
// =============================================================================
void tu_reattach() {
    if (!configured<Device>()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    const UsbDeviceTallies t0 = Device::tallies();
    const uint8_t address = Device::address();
    const bool down = detach<Device>();
    const bool up = attach<Device>();
    const auto took = pump_until([] { return configured<Device>(); }, 2'000'000u);
    const UsbDeviceTallies t1 = Device::tallies();
    print(console, "  detach then attach at once: the controller's stamps put the pull-up down for ",
          Device::raised_at() - Device::dropped_at(), " ticks (the design's least ", min_detach_ticks,
          "; not judged: the stamps are the code under test); resets +", since(t1.resets, t0.resets), ", address ",
          address, " -> ", Device::address(), ", configured in ", shown(took), " us, state=",
          state_name(Device::state().state), crlf);
    bench.verdict("the detach and the attach are each answered", down && up);
    bench.verdict("the host saw the detach: its bus reset counted and a fresh enumeration to CONFIGURED",
                  since(t1.resets, t0.resets) >= 1u && took.has_value());
    if (!quiet_port("after the re-enumeration")) {
        return;
    }
    bench.verdict("the port is open again with every reception armed",
                  Port::tx_state() == PortState::open && Port::armed() == Port::credits);
}

// =============================================================================
// p - print never waits on the host
// =============================================================================
void tp_print() {
    // The bound of both verdicts: a print of the 64 characters below that
    // waits on nothing is its formatting and one refused or short write -
    // some 20 cycles a character scanned and a few hundred for the calls,
    // under 2 000 cycles, 16 us at 125 MHz - and an interrupt or two that
    // may land inside (the tick's and the UART's, a few microseconds each).
    // 200 us is ten times that, and five times shorter than the shortest
    // wait a host can impose (one 1 ms frame).
    static constexpr char text[] = "0123456789012345678901234567890123456789012345678901234567890123";
    const bool was_up = configured<Device>();
    (void)detach<Device>();
    uint32_t t0 = Ruler::now();
    const PrintOutcome closed = print(port, text);
    const uint32_t closed_us = Ruler::now() - t0;
    print(console, "  detached: print wrote ", closed.written, ", dropped ", closed.dropped, " in ", closed_us,
          " us, state ", static_cast<uint8_t>(closed.state), crlf);
    bench.verdict("onto the port detached, print answers closed with nothing written, within 200 us",
                  closed.state == PortState::closed && closed.written == 0u && closed.dropped == 64u &&
                      closed_us <= 200u);
    if (!attach<Device>() || !pump_until([] { return configured<Device>(); }, 2'000'000u)) {
        bench.verdict("the device configured again (the host enumerates it)", false);
        return;
    }
    if (!quiet_port("before the prints")) {
        return;
    }
    // Configured, and no program on the host holds the port open (the
    // all-key's condition): cdc-acm takes nothing, so the 511-byte ring
    // fills and the rest of twelve prints is dropped.
    uint32_t written = 0;
    uint32_t dropped = 0;
    uint32_t longest = 0;
    PortState last = PortState::open;
    for (int i = 0; i < 12; ++i) {
        t0 = Ruler::now();
        const PrintOutcome o = print(port, text);
        const uint32_t us = Ruler::now() - t0;
        longest = us > longest ? us : longest;
        written += o.written;
        dropped += o.dropped;
        last = o.state;
    }
    print(console, "  configured: twelve prints wrote ", written, ", dropped ", dropped, ", the longest ", longest,
          " us, the last state ", static_cast<uint8_t>(last), crlf);
    bench.verdict("onto the port open, twelve prints of 64 bytes each return within 200 us, every byte written or "
                  "counted dropped",
                  longest <= 200u && written + dropped == 12u * 64u);
    // What this letter poured the host never read: the ring discarded, and
    // the packet already in flight - held by the controller until a host
    // reads it - dropped by a detach, the session boundary's one loss. Then
    // the device as the letter found it: attached and configured again,
    // with nothing of the letter left in the port, or detached.
    Port::discard();
    const bool down = detach<Device>();
    bench.verdict("what the letter poured is gone: the ring discarded, the packet in flight dropped by the detach",
                  down && Port::tx_idle() && Port::in_flight() == 0u);
    if (was_up) {
        if (!attach<Device>() || !pump_until([] { return configured<Device>(); }, 2'000'000u)) {
            bench.verdict("the device configured again, as the letter found it", false);
            return;
        }
        (void)quiet_port("as the letter found it");
    }
}

// =============================================================================
// y - echo (host-assisted)
// =============================================================================
void ty_echo() {
    if (!configured<Device>()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    if (!quiet_port("before the echo starts")) {
        return;
    }
    print(console, "  echoing every byte for 10 s: send a stream on the port now", crlf);
    const UsbCdcTallies p0 = Port::tallies();
    const uint32_t t0 = Ruler::now();
    uint32_t echoed = 0;
    uint8_t buf[64];
    (void)wait_until<Ruler>(   // the window's end is the time-out: the condition is never true
        [&] {
            pump();
            uint32_t n = 0;
            while (n < sizeof buf) {
                const std::optional<uint8_t> b = Port::read_byte();
                if (!b) {
                    break;
                }
                buf[n++] = *b;
            }
            echoed += write_all<Port>(buf, n, t0 + 11'000'000u);
            return false;
        },
        10'000'000u);
    const bool flushed = pump_until([] { return Port::tx_idle(); }, 1'000'000u).has_value();
    const UsbCdcTallies p1 = Port::tallies();
    print(console, "  echoed ", echoed, " bytes (received ", p1.rx_bytes - p0.rx_bytes, ", sent ",
          p1.tx_bytes - p0.tx_bytes, "), overruns ", since(p1.overruns, p0.overruns), ", SIE errors ",
          hex(Usb::sie_errors()), flushed ? "" : "; the host left the last echo untaken", crlf);
    bench.verdict("every byte received went back, no overrun (the host end judges the bytes)",
                  echoed > 0u && flushed && p1.rx_bytes - p0.rx_bytes == echoed && p1.tx_bytes - p0.tx_bytes == echoed &&
                      since(p1.overruns, p0.overruns) == 0u);
}

// =============================================================================
// j - halts and clears over a running echo (host-assisted)
// =============================================================================
void tj_halts() {
    if (!configured<Device>()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    if (!quiet_port("before the echo starts")) {
        return;
    }
    print(console, "  echoing for 12 s while the host halts and clears the bulk pair: start the halt script now", crlf);
    const UsbCdcTallies p0 = Port::tallies();
    const CdcPortHaltEcho seen = cdc_port_halt_echo<Port, Device, 2, 2, Ruler>(12, pump);
    print_port_halt_echo(console, seen);
    bench.verdict("every byte received went back through the halts, both directions were seen halted, and the "
                  "device stalled no request (the host end judges the bytes)",
                  seen.whole() && since(Port::tallies().overruns, p0.overruns) == 0u);
}

// =============================================================================
// w - the line coding and DTR (host-assisted)
// =============================================================================
void tw_line() {
    if (!configured<Device>()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    const UsbLineCoding before = Port::line_coding();
    const UsbCdcTallies t0 = Port::tallies();
    print(console, "  now: ", before.baud, "/", before.data_bits, "/", before.parity, "/", before.stop_bits,
          " dtr=", Port::line_state().dtr, "; 10 s for the host to open the port at another rate and raise DTR", crlf);
    pump_us(10'000'000);
    const UsbLineCoding after = Port::line_coding();
    const UsbCdcTallies t1 = Port::tallies();
    const UsbLineState line = Port::line_state();
    print(console, "  then: ", after.baud, "/", after.data_bits, "/", after.parity, "/", after.stop_bits,
          " dtr=", line.dtr, " rts=", line.rts, " coding changes +", since(t1.coding_changes, t0.coding_changes),
          ", line state changes +", since(t1.line_state_changes, t0.line_state_changes), crlf);
    bench.verdict("the host's SET_LINE_CODING landed through the control data stage and reads back",
                  since(t1.coding_changes, t0.coding_changes) >= 1u);
    bench.verdict("the host's SET_CONTROL_LINE_STATE landed: DTR raised",
                  since(t1.line_state_changes, t0.line_state_changes) >= 1u && line.dtr);
}

// =============================================================================
// v - throughput (host-assisted)
// =============================================================================
void tv_throughput() {
    if (!configured<Device>()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    if (!quiet_port("before the stream starts")) {
        return;
    }
    print(console, "  device -> host for 3 s, from the port's open: read it now", crlf);
    if (!wait_host_open()) {
        bench.verdict("the host opens the port (DTR) within ten seconds", false);
        return;
    }
    uint8_t pattern[64];
    uint8_t next = 0;
    const CdcPortWrites writes =
        cdc_port_write_costs<Port, CdcPlatform, CycleRulerSys, Usb::LineGuard>(next, usb_meter, pump);
    print_port_writes(console, writes);
    bench.verdict("every write from idle was taken whole and took no guard: the port's program side never masks "
                  "interrupts",
                  writes.all_taken && writes.writes == 32u && writes.guards == 0u);
    // THE PASS EACH WRITE'S PEND RAISED, judged so that the split figures
    // above stand on passes that ran. `unpassed` must be 0: each write from
    // idle pends (nothing in flight once tx_idle() held, util/usb/
    // cdc_port.hpp's nudge()), the pend waits behind the LineGuard, and the
    // guard's end takes the vector before the next instruction (the ISER
    // store, a DSB and an ISB: rp2040/usb.hpp's LineGuard), ahead of the
    // meter's two reads. At most 5 entries beyond one a window
    // (`passes` <= writes + 5): the IN completion of the packet a pass hands
    // over needs that packet on the wire, 64 bytes at 12 Mbit/s, over 42 us,
    // while the window closes the few instructions after the pass - later
    // only by the other handlers that run there, which would need over
    // 5000 cycles at 125 MHz to let the completion in - so only an entry the
    // host raises unasked lands in a window: one control transfer, five
    // entries at most (the count over the pour below). And a pass that ran
    // handed the 64 bytes to the controller: at least sixteen word loads
    // from the ring and sixteen word stores into the controller's memory, a
    // cycle each at the least, so `pass_least` >= 32 over the windows that
    // saw exactly one entry - at least 27 of the 32 by the bound just given.
    bench.verdict("every write's pend raised its pass before the window closed, at most 5 entries more, and each "
                  "single pass handed the packet over (32 cycles at least)",
                  writes.writes == 32u && writes.unpassed == 0u && writes.passes <= 32u + 5u &&
                      writes.pass_most != 0u && writes.pass_least >= 32u);
    // THE COUNTING STREAM IS EXACT. The host judges every byte it reads to
    // be its predecessor plus one (mod 256), from the write measure's first
    // packet to the pour's last byte, so the pattern goes on from what each
    // write TOOK and never from what it offered: a write the deadline cuts
    // takes part of its 64 bytes, and wait_until() asks once more after the
    // deadline (util/test_wait.hpp), a write that takes what fits then -
    // neither leaves a hole in the stream. And the port's own count over the
    // pour is held to the writes': with the port idle at the start (nothing
    // queued that the window would count) and at the end (everything taken
    // handed to the controller), the two are equal byte for byte.
    const bool idle_before = Port::tx_idle();
    // THE NAK WATCH (nak_watch above): the latch armed and emptied of what
    // the idle port's polling left in it, then read around every entry of
    // the pour. With one IN packet in flight the endpoint answers NAK from
    // the host's acknowledgement of a packet until the pass hands over the
    // next, whenever the host asks in that time; the counts say at which
    // side of the vector's entry it asked, and how often. The edges count
    // too: the first entry may find what the idle port latched after the
    // emptying, the last finds the ring empty and the endpoint idle again,
    // and so does every entry a write's pend raised (`write_pends`, the
    // ring found empty).
    const bool latch_armed = Usb::arm_nak_latch(bulk_in, true);
    (void)Usb::take_nak_latch(bulk_in);
    nak_before.store(0u);
    nak_inside.store(0u);
    nak_watch.store(1u);
    const UsbCdcTallies p0 = Port::tallies();
    const uint32_t in_entries0 = usb_meter.count();
    const uint32_t in_cycles0 = usb_meter.cycles();
    const uint32_t t0 = Ruler::now();
    uint32_t poured = 0;
    (void)wait_until<Ruler>(   // the window's end is the time-out: the condition is never true
        [&] {
            for (uint8_t i = 0; i < 64u; ++i) {
                pattern[i] = static_cast<uint8_t>(next + i);
            }
            const uint32_t took = write_all<Port>(pattern, 64u, t0 + 3'000'000u);
            next = static_cast<uint8_t>(next + took);
            poured += took;
            return false;
        },
        3'000'000u);
    const bool flushed = pump_until([] { return Port::tx_idle(); }, 1'000'000u).has_value();
    nak_watch.store(0u);
    (void)Usb::arm_nak_latch(bulk_in, false);
    const UsbCdcTallies p1 = Port::tallies();
    const uint32_t sent = p1.tx_bytes - p0.tx_bytes;
    const uint32_t in_entries = usb_meter.count() - in_entries0;
    const uint32_t in_cycles = usb_meter.cycles() - in_cycles0;
    const uint32_t write_pends = since(p1.write_pends, p0.write_pends);
    print(console, "  sent ", sent, " bytes in 3 s (the writes took ", poured, "): ", sent / 3000u,
          " KB/s, the writes pended the vector ", write_pends, " times",
          idle_before ? "" : "; the port was not idle at the start", flushed ? "" : "; the host left the last packet untaken",
          crlf);
    print_vector_cost(console, sent, in_entries, in_cycles);
    print(console, "  the bulk IN's NAK latch", latch_armed ? "" : " NOT ARMED", ": entries that found it set ",
          nak_before.load(), " before the pass and ", nak_inside.load(), " after it, of ", in_entries,
          " entries", crlf);
    bench.verdict("the device pours more than 200 KB/s into the port", sent > 600'000u && flushed);
    bench.verdict("the counting stream is exact on the device's side: the port handed the controller every byte the "
                  "writes took and no other, the pattern going on from what each write took",
                  idle_before && flushed && sent == poured);
    // THE VECTOR'S COUNT OVER THE POUR, against `in_packets`, (sent + 63) /
    // 64, the fewest packets that carry `sent`.
    //
    // At least one entry a packet: the bulk IN is single buffered, and the
    // port hands it its next packet only once take_events() has read and
    // cleared the last completion in BUFF_STATUS (rp2040/usb.hpp), so no
    // entry can see two completions of it. The window opens on an idle
    // port (the write measure waits for it) and is judged only when it
    // closed on tx_idle(), the last completion inside it.
    //
    // At most the packets plus every entry a pend can add plus 8. A write
    // that published bytes with no packet in flight pended the vector once
    // (`write_pends`, counted by the port where it pends); a pend that
    // lands while the line is already pending adds nothing, so the pends
    // add at most their count. Then the zero-length packet that closes a
    // pour ending on a full packet (1), a packet and its zero-length one
    // still in flight at the start if the host took longer than the
    // write measure's last wait (2), and one control transfer a host may
    // send unasked, which under the active-object device costs (5) at
    // most, counted in util/usb/usb_device.hpp's take_bus(),
    // take_completions() and carry_out_answer(): a control write with a
    // data stage enters for the setup packet, for the dispatch's pend that
    // arms the data stage, for
    // the data packet, for the pend that offers the status stage and for
    // the status stage's completion - five; a read four (setup, the pend
    // that offers the data, the data's completion that arms the status,
    // the status's completion); a write without data three.
    const uint32_t in_packets = (sent + 63u) / 64u;
    bench.verdict("the vector entered once for each packet poured at least, and at most once more for each pend "
                  "and 8 more",
                  flushed && in_packets != 0u && in_entries >= in_packets &&
                      in_entries <= in_packets + write_pends + 8u);

    // THE HOST'S STREAM JUDGED BY CONTENT. The host writes its counting
    // pattern in 4096-byte blocks, byte k of what it writes being k mod 256
    // (usb_suite_host.py's out phase), and writes nothing else to the port
    // in this letter: the first byte read here is 0x00 and every byte after
    // it its predecessor plus one. A byte that is not counts a break, and the
    // count goes on from the byte read, so one loss is one break; every gap
    // the port itself reports (rx_skips(): a packet the controller lost, an
    // overrun, a session's end - the file header of util/usb/cdc_port.hpp)
    // is counted apart. A count mod 256 cannot see a loss of a whole
    // multiple of 256 bytes that the port does not see either: every loss
    // the port can make is one of those gaps, so such a loss would be the
    // host's own.
    const uint32_t skips0 = Port::rx_skips();
    print(console, "  host -> device: write the port now, the two seconds count from the first byte", crlf);
    std::optional<uint8_t> first;
    const bool started = pump_until(
                             [&first] {
                                 first = Port::read_byte();
                                 return first.has_value();
                             },
                             5'000'000u)
                             .has_value();
    // The meter read before the byte count: an entry between the two is
    // counted with no bytes, never bytes with no entry.
    const uint32_t out_entries0 = usb_meter.count();
    const uint32_t out_cycles0 = usb_meter.cycles();
    const UsbCdcTallies q0 = Port::tallies();
    uint32_t drained = 0;
    uint8_t expect = static_cast<uint8_t>(first ? *first + 1u : 0u);
    uint32_t breaks = 0;
    uint32_t break_at = 0;   // the first break: the byte's place after the first, what came, what was due
    uint8_t break_got = 0;
    uint8_t break_due = 0;
    (void)wait_until<Ruler>(   // the window's end is the time-out: the condition is never true
        [&] {
            const RxRun run = Port::read_span();
            for (uint32_t i = 0; i < run.bytes.size(); ++i) {
                const uint8_t b = run.bytes[i];
                if (b != expect) {
                    if (breaks == 0u) {
                        break_at = drained + i;
                        break_got = b;
                        break_due = expect;
                    }
                    ++breaks;
                }
                expect = static_cast<uint8_t>(b + 1u);
            }
            drained += static_cast<uint32_t>(run.bytes.size());
            (void)Port::consume(static_cast<uint32_t>(run.bytes.size()));
            pump();
            return false;
        },
        2'000'000u);
    const UsbCdcTallies q1 = Port::tallies();
    const uint32_t got = q1.rx_bytes - q0.rx_bytes;
    const uint32_t out_entries = usb_meter.count() - out_entries0;
    const uint32_t out_cycles = usb_meter.cycles() - out_cycles0;
    const uint32_t read_pends = since(q1.read_pends, q0.read_pends);
    print(console, "  received ", got, " bytes in 2 s: ", got / 2000u, " KB/s, drained ", drained, ", overruns ",
          since(q1.overruns, q0.overruns), ", the reads pended the vector ", read_pends, " times",
          started ? "" : "; no first byte within 5 s", crlf);
    print_vector_cost(console, got, out_entries, out_cycles);
    bench.verdict("the device takes more than 200 KB/s from the port with no overrun",
                  started && got > 400'000u && since(q1.overruns, q0.overruns) == 0u);
    const uint32_t gaps = Port::rx_skips() - skips0;
    print(console, "  the host's stream: first byte ", hex(first ? *first : 0u), ", ", breaks,
          " breaks in the counting stream, ", gaps, " gaps the port reported", crlf);
    if (breaks != 0u) {
        print(console, "  the first break ", break_at, " bytes after the first byte: ", hex(break_got), " where ",
              hex(break_due), " was due", crlf);
    }
    bench.verdict("the host's stream arrives whole and in order, judged by content: the first byte 0x00, every byte "
                  "after it its predecessor plus one, no gap the port reported",
                  started && first && *first == 0u && breaks == 0u && gaps == 0u);
    // THE VECTOR'S COUNT OVER THE DRAIN, against `out_packets`, (got + 63) /
    // 64, the fewest packets that carry `got`.
    //
    // At least one entry a packet. The bulk OUT is double buffered, but
    // take_events() reports one half a pass - the one the controller
    // filled first, its FULL bit the proof - and when both halves completed
    // the status bit sets itself again for the second (datasheet
    // 4.1.2.8.2), which takes an entry of its own. The meter is read
    // before the byte count at the start and after it at the end, so no
    // packet in `got` lacks its entry.
    //
    // At most the packets, plus each pend a read made when it freed a
    // packet's room behind a credit standing unarmed (`read_pends`), plus 9:
    // the entries in the gap between the two reads at each end, two at each
    // since two halves stand armed (4), and one control transfer a host may
    // send unasked, five at most (counted above). The host writes whole
    // packets (4096-byte blocks); a host that sent short packets would
    // raise the count above it.
    const uint32_t out_packets = (got + 63u) / 64u;
    bench.verdict("the vector entered once for each packet drained at least, and at most once more for each pend "
                  "and 9 more",
                  started && out_packets != 0u && out_entries >= out_packets &&
                      out_entries <= out_packets + read_pends + 9u);
    judge_worst_answer();
}

// =============================================================================
// x - two ports in one device (host-assisted)
// =============================================================================
void tx_two_ports() {
    (void)detach<Device>();
    two_ports.store(1u);
    const bool up = attach<Device2>();
    const auto took = pump_until(
        [] { return Device2::state().state == UsbBusState::configured && PortB::tx_state() != PortState::closed; },
        2'000'000u);
    print(console, "  the two-port device: configuration ", Descriptors2::configuration.size(), " bytes, ",
          Descriptors2::configuration[4], " interfaces; configured in ", shown(took), " us, address ",
          Device2::address(), "; port A ", static_cast<uint8_t>(PortA2::tx_state()), ", port B ",
          static_cast<uint8_t>(PortB::tx_state()), crlf);
    bench.verdict("TWO PORTS IN ONE DEVICE: one configuration of four interfaces (125 bytes) enumerates to CONFIGURED",
                  up && took.has_value() && Descriptors2::configuration.size() == 125u &&
                      Descriptors2::configuration[4] == 4u);
    // A host letter's clean start, for each port: a previous run of this
    // letter left its session's bytes and a gap behind.
    if (!quiet_port<PortA2>("port A, before the echo") || !quiet_port<PortB>("port B, before the echo")) {
        return;
    }
    bench.verdict("both ports are open with every reception armed",
                  PortA2::tx_state() == PortState::open && PortB::tx_state() == PortState::open &&
                      PortA2::armed() == PortA2::credits && PortB::armed() == PortB::credits);
    print(console, "  15 s: port A echoes every byte, port B every byte plus one - write both ports now", crlf);
    const uint32_t a0 = PortA2::tallies().rx_bytes;
    const uint32_t b0 = PortB::tallies().rx_bytes;
    const Tally a_overruns0 = PortA2::tallies().overruns;   // never cleared: the letter's difference printed
    const Tally b_overruns0 = PortB::tallies().overruns;
    uint32_t a_echo = 0;
    uint32_t b_echo = 0;
    const uint32_t t2 = Ruler::now();
    uint8_t buf[64];
    // The writes are bounded by the letter's end, a second past the window:
    // a host that stops taking one port's echo fills its transmit ring, and
    // the bytes not written stay uncounted.
    (void)wait_until<Ruler>(   // the window's end is the time-out: the condition is never true
        [&] {
            pump();
            uint32_t n = 0;
            while (n < sizeof buf) {
                const std::optional<uint8_t> b = PortA2::read_byte();
                if (!b) {
                    break;
                }
                buf[n++] = *b;
            }
            a_echo += write_all<PortA2>(buf, n, t2 + 16'000'000u);
            n = 0;
            while (n < sizeof buf) {
                const std::optional<uint8_t> b = PortB::read_byte();
                if (!b) {
                    break;
                }
                buf[n++] = static_cast<uint8_t>(*b + 1u);
            }
            b_echo += write_all<PortB>(buf, n, t2 + 16'000'000u);
            return false;
        },
        15'000'000u);
    const uint32_t a_got = PortA2::tallies().rx_bytes - a0;
    const uint32_t b_got = PortB::tallies().rx_bytes - b0;
    print(console, "  port A echoed ", a_echo, " of ", a_got, ", port B ", b_echo, " of ", b_got, "; overruns ",
          since(PortA2::tallies().overruns, a_overruns0), " / ", since(PortB::tallies().overruns, b_overruns0),
          ", SIE errors ", hex(Usb::sie_errors()),
          crlf);
    bench.verdict("each port carried its own stream: both received and echoed every byte (the host end judges the "
                  "bytes - port B's each one more)",
                  a_echo != 0u && b_echo != 0u && a_got == a_echo && b_got == b_echo);
    (void)detach<Device2>();
    two_ports.store(0u);
    const bool back = attach<Device>();
    const auto again = pump_until([] { return configured<Device>(); }, 2'000'000u);
    bench.verdict("and the one-port device enumerates again after it", back && again.has_value());
}

// =============================================================================
// l, r, s - the recoveries staged by the host (host-assisted)
// =============================================================================
#include "rp_usb_stage.hpp"

void banner() {
    print(console, crlf,
          "test_rp2040_usb - the RP2040 USB device controller under the active-object device and its CDC port; the "
          "port on the host is the other end; clk_sys=",
          SysClock::hz, " Hz", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void isr_uart0() { (void)Serial::isr(); }
extern "C" void isr_systick() { brio::Ticker::tick(); }
extern "C" void isr_usbctrl() {
    const bool watch = nak_watch.load() != 0u;
    if (watch && Usb::take_nak_latch(bulk_in)) {
        nak_before.store(nak_before.load() + 1u);
    }
    usb_meter.enter();
    if (two_ports.load() != 0u) {
        Device2::isr_without_edges();
    } else {
        Device::isr_without_edges();
    }
    usb_meter.leave();
    if (watch && Usb::take_nak_latch(bulk_in)) {
        nak_inside.store(nak_inside.load() + 1u);
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool timer_ok = brio::Timer::init(clock);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();
    Kernel::init_all();

    bench.letter('a', "the controller, and the host enumerating the device", ta_enumerate);
    bench.letter('u', "a re-attach: the minimum detach, and the host's fresh enumeration", tu_reattach);
    bench.letter('p', "print onto the port detached and unread returns at once", tp_print);
    bench.letter('y', "echo for 10 s (host-assisted)", ty_echo, false);
    bench.letter('j', "halts and clears over a running echo (host-assisted)", tj_halts, false);
    bench.letter('w', "the line coding and DTR from the host (host-assisted)", tw_line, false);
    bench.letter('v', "throughput both ways (host-assisted)", tv_throughput, false);
    bench.letter('x', "two ports in one device, an echo on each (host-assisted)", tx_two_ports, false);
    bench.letter('l', "late answers: a request abandoned, the next one answered with its own bytes (host-assisted)",
                 usb_stage::tl_late_answers, false);
    bench.letter('r', "an echo through three bus resets under traffic (host-assisted)", usb_stage::tr_reset_traffic,
                 false);
    bench.letter('s', "an echo through two suspends under traffic (host-assisted)", usb_stage::ts_suspend_traffic,
                 false);

    if (serial_ok) {
        brio::print(console, brio::crlf, "boot: clk=", clock_ok ? "PLL125" : "FAILED", " timer=", timer_ok ? "1us" : "FAILED",
                    " tick=", tick_ok ? "SysTick" : "FAILED", " usb boot cause=", boot_name(Device::boot_cause()),
                    brio::crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        pump();
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        brio::print(console, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
