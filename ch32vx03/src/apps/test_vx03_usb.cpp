// test_vx03_usb - the reference bench suite for the CH32V203's USB device
// controller (ch32vx03/usb.hpp over RM ch. 21) under the active-object
// device (util/usb/usb_device.hpp) and its CDC port (util/usb/cdc_port.hpp):
// the enumeration a real host performs, the lifecycle the device owns, the
// port as a byte transport that never waits on the host, the class
// requests, endpoint zero's hand-over timed against the cost model, and the
// packet-memory overflow this family's power model is built on. The same
// file is test_vx03_usbfs's body (that file defines VX03_USB_SUITE_USBFS
// and includes this one): the host/device controller of RM ch. 23
// (ch32vx03/usbfs.hpp) under the same device and port, with its own letters
// beside the common ones.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over the
// console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// THE CONSOLE IS THE PROBE'S UART, on USART1's own pads PA9/PA10, and THE
// BOARD'S USB CONNECTOR IS THE THING UNDER TEST. Linux enumerates the device
// (the pid.codes test identity 1209:0001), binds cdc-acm, and the bench's
// host script drives /dev/ttyACM* while the letter watches this end: a
// host-assisted letter prints "run the script's <mode> now" and waits a
// bounded time, so the all-key is green with the cable in and no script
// running. THE CABLE ITSELF IS NOT OPTIONAL: the letters in the all-key need
// no host ACTION but they need a host.
//
// THE DEVICE IS AN ACTIVE OBJECT, so the suite runs a kernel: the device
// first in Tenuto's pack, the suite's own Probe (which takes the device's
// replies) after it. The letters run from main(), every wait in them turns
// the kernel (pump()), and every line goes through a TurningConsole
// (util/test_wait.hpp), which turns the kernel while the UART's ring is
// full. The longest a letter goes without turning it is what the device's
// worst answer reads, and judge_worst_answer() derives it.
//
// EVERY LETTER LEAVES THE PORT AS IT FOUND IT: what it poured it discards or
// drains, and every letter that judges the port first takes what the
// previous session left through quiet_port(), whose answer is a verdict.
//
// THE CONTROLLER'S OWN VERBS from main (letter c's timed hand-over, letter
// t's toggle) are the vector's verbs, called with the vector held off - the
// device detached and the block brought up by hand with its line disabled,
// or every interrupt masked - so one context writes the block at a time.
//
// THE CLOCK IS 96 MHz AND THE CRYSTAL IS WHY: full-speed USB wants its 48
// MHz within 2500 ppm and the HSI-rooted trees of this family are some four
// tenths of a per cent fast (the clock chapter), so the tree is the board's
// 8 MHz crystal through the PLL at x12 and USBPRE halves it whole. The
// ruler is the ticker's composed cycle count at 96 MHz (the crystal's
// accuracy); windows of seconds count kernel ticks of 1 ms. Two wrapper
// images run the same letters at 48 MHz, the PLL at x6 and USBPRE at one
// (test_vx03_usb48, test_vx03_usbfs48): the bounds below are in cycles,
// kernel ticks or figures of the bus, and the two in microseconds (letter
// o's 200 us) keep a margin of five at half the rate; what a slower core may
// miss is letter v's throughput floors, a figure of the bus, so a red there
// at 48 MHz is the rate's finding and not the divider's. And one image runs
// the host/device controller's port with its bulk IN on the OUT's number,
// the port's default (test_vx03_usbfs_shared).
//
// THE LOOP DOES NOT SLEEP WHILE THE DEVICE IS ATTACHED, and that is a
// mechanism: in a sleep of any depth on this family no bus master but the
// core gets a cycle (ch32vx03/bus_activity.hpp), so an attached controller
// holds one bus-master count and the platform's idle() returns at once
// while it stands; letters a, u, o and s read the count.
//
// What is exercised, letter by letter (both controllers):
//   a  THE ENUMERATION, no host action: the device detached first, so the
//      attach waits the minimum detach and the host sees the restart; the
//      pull-up raised and the bus count held; the host's reset,
//      descriptors, address and configuration to CONFIGURED, two setup
//      packets at least (the two requests that alone take the device
//      there); not suspended, the idle path's look the attached ceiling;
//      the port open with its credits armed and nothing in flight; the
//      device's worst answer inside USB 2.0's 50 ms and inside the bound
//      this suite's turns allow
//   u  A RE-ATTACH, no host action: a detach and an attach at once - the
//      device waits the minimum detach between the drop and the raise,
//      judged on the ruler where the pull-up's state is read, independently
//      of the device's stamps - and the host's fresh enumeration
//   o  PRINT NEVER WAITS ON THE HOST: onto the port detached (closed:
//      nothing written, at once) - then 200 ms detached, the kernel turned,
//      and the device still detached, no bus reset counted, the block's
//      clock gated - and onto the port configured with no
//      program on the host reading it (what fits written, the rest dropped,
//      at once); what it poured is discarded
//   c  ENDPOINT ZERO'S HAND-OVER, TIMED: the device detached and the block
//      brought up by hand with its line disabled and the pull-up down, the
//      empty packet offered and the stall, 64 runs each, the slowest judged
//      under the cost model's figure for its path (the bound derived from
//      the listing's counts); the window at this clock printed beside the
//      host's gap; the device back on the bus
//   y  (host: y) ECHO for ten seconds, the host judging the bytes
//   j  (host: j) HALTS AND CLEARS over a running echo for twelve seconds
//   w  (host: w) THE LINE CODING AND DTR from the host
//   v  (host: v) THROUGHPUT both ways once the host has opened the port:
//      thirty-two writes of a packet from idle, each timed alone inside the
//      controller's LineGuard and the pass its pend raised timed apart by
//      the vector's meter (util/usb/cdc_port_meter.hpp), judged; three
//      seconds of the device pouring, two of the host pouring, the vector's
//      entries against the packets and the pends (bounds derived beside the
//      verdicts), and the worst answer again
//   s  (host: s) THE HOST'S SUSPEND and its resume, the port closed while
//      suspended; which of the two wake-up lines table 9-3 names - 18 and
//      20 - the resume raises: on the host/device controller the one its
//      driver arms against the other, on the device controller both armed
//      by hand for the letter, line 18 its own
// The CH32V203's device controller (this file alone):
//   h  (host: h) THE BULK HALT from the host: SET_FEATURE(ENDPOINT_HALT) on
//      both bulk directions, CLEAR_FEATURE, the credits after it, one
//      packet echoed after the clear
//   d  (host: m) THE PACKET-MEMORY OVERFLOW: the counters in a healthy run,
//      then the finding staged on purpose with a bare wfi under the host's
//      numbered pour (the bus-master count is what keeps the platform's
//      idle from it), the overflow counted and the receive buffer's own
//      size halfword read out of the packet memory; once the core is awake the buffer
//      table judged against the driver's image, the checks that found it
//      damaged and the receptions dropped printed beside the run's
//      overflows (the rate observed), and every word drained judged against
//      the host's numbering: none behind and none out of step (exact), the
//      packets the port never got, with no gap seen, counted and printed
//   k  (host: k) THE BUFFER TABLE DAMAGED BY HAND, one fault at a time,
//      each met by the one detector that finds it: endpoint zero's ADDR0_RX
//      (the setup packet's own check, the hold tried and ended), the bulk
//      OUT's ADDRn_RX (a chunk's own check, after the mark phase 1 left has
//      taken the chunk before it), the bulk IN's ADDRn_TX (submit_in()'s
//      check, the line going out right); the marks taken, the echo, the
//      table put back and judged laid out
// Both controllers, by name:
//   r  THE BOOT CAUSE AFTER A WATCHDOG AND AFTER A STANDBY (two resets): the
//      device off the wire, the independent watchdog's reset, then a Standby
//      ended by the RTC alarm on the 32 kHz crystal; at each next boot the
//      cause the device read and its line not cold - the first attach owing
//      the minimum detach - and the flags taken afterwards
// The host/device controller's own letters are listed in test_vx03_usbfs.
//
// build: boards = v203c6,v203c8
// build: groups = auoc,ayj,aw,as,ahd,ak,r,av
// build: monitor_speed = 115200

#include <stdint.h>
#include <string.h>

#include <optional>
#include <span>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/exti.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/pwr.hpp"
#include "ch32vx03/reset.hpp"
#include "ch32vx03/rtc.hpp"
#include "ch32vx03/sleep.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/usart.hpp"
#include "ch32vx03/watchdog.hpp"
#if defined(VX03_USB_SUITE_USBFS)
#include "ch32vx03/usbfs.hpp"
#else
#include "ch32vx03/usb.hpp"
#endif
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/shared.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/cdc_port_meter.hpp"
#include "util/usb/usb_device.hpp"

namespace {

using namespace brio;

using P = Ch32vx03Platform<>;
/// The board's 8 MHz crystal through the PLL: 96 MHz of HCLK, and the USB
/// divider halving the PLL whole (the file header). The images that define
/// VX03_USB_SUITE_48MHZ (test_vx03_usb48, test_vx03_usbfs48) run the PLL at
/// 48 MHz with the divider at one instead: the same letters over the other
/// USBPRE code.
#if defined(VX03_USB_SUITE_48MHZ)
constexpr uint32_t suite_hz = 48'000'000;
#else
constexpr uint32_t suite_hz = 96'000'000;
#endif
using SysClock = Clock<ClockSource::pll, suite_hz, 8'000'000>;
static_assert(SysClock::usb_hz == 48'000'000UL, "full speed wants 48 MHz out of the USB divider");
constexpr SysClock clock;

using Serial = Uart<1, P, 64, 128>;

void pump();
using Console = TurningConsole<Serial, pump>;
constexpr Console console;

TestBench<Console, 20> bench;

#if defined(VX03_USB_SUITE_USBFS)
constexpr bool usbfs = true;
#if defined(VX03_USB_SUITE_SHARED_NUMBER)
/// Endpoints 1 and 2: the notification, and the bulk pair on ONE number -
/// the port's default (util/usb/cdc_port.hpp), which leaves the OUT one
/// reception (the block's out_slots_shared: the buffer register places
/// the IN too, so it cannot move while an IN may stand offered).
using UsbBlock = Usbfs<2>;
#else
/// Endpoints 1 to 3: the notification, the bulk OUT with its number to
/// itself (both halves of its slot, so two receptions armed with no copy),
/// the bulk IN.
using UsbBlock = Usbfs<3>;
#endif
constexpr const char* default_suite_name = "test_vx03_usbfs";
#else
constexpr bool usbfs = false;
/// The whole 512 bytes of the packet memory: this program has no CAN.
using UsbBlock = Usbd<512>;
constexpr const char* default_suite_name = "test_vx03_usb";
#endif
/// The image's own name, which a wrapper file states (VX03_USB_SUITE_NAME).
#if defined(VX03_USB_SUITE_NAME)
constexpr const char* suite_name = VX03_USB_SUITE_NAME;
#else
constexpr const char* suite_name = default_suite_name;
#endif

// ---- the rulers -----------------------------------------------------------------
constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000u;

/// HCLK cycles, the kernel tick and STK's position composed
/// (ch32vx03/ticker.hpp), at the suite's 96 MHz. The shared waits take
/// budgets of 8 s at most; the windows of seconds count kernel ticks.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// The port's platform, its guard counted while letter v writes
/// (util/usb/cdc_port_meter.hpp): the port takes none on a write.
using CdcPlatform = MeteredGuard<P, Ruler>;
/// The vector's cost, letter v's: one meter around the device's body.
IsrMeter<Ruler> usb_meter;

#if defined(VX03_USB_SUITE_SHARED_NUMBER)
constexpr bool shared_number = true;
// interface 0, notification IN 1, the bulk pair on 2 (the port's default); rings of 1024 and 512
using CdcPort = UsbCdcPort<UsbBlock, CdcPlatform, 0, 1, 2, 1024, 512>;
constexpr uint8_t ep_in = 2;
#else
constexpr bool shared_number = false;
// interface 0, notification IN 1, bulk OUT 2, bulk IN 3; rings of 1024 and 512
using CdcPort = UsbCdcPort<UsbBlock, CdcPlatform, 0, 1, 2, 1024, 512, 3>;
constexpr uint8_t ep_in = 3;
#endif
constexpr CdcPort port;
constexpr uint8_t ep_out = 2;
/// The receptions the port arms on its bulk OUT: two where the OUT has its
/// number to itself, the block's one where the IN shares it.
constexpr uint8_t bulk_credits = shared_number ? UsbBlock::out_slots_shared : 2u;
static_assert(CdcPort::credits == bulk_credits);

struct Descriptors {
    static constexpr auto device =
        usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + CdcPort::descriptor_bytes, CdcPort::interface_count), CdcPort::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static constexpr auto manufacturer = usb_string_descriptor("brio");
#if defined(VX03_USB_SUITE_USBFS)
    static constexpr auto product = usb_string_descriptor("test_vx03_usbfs");
#else
    static constexpr auto product = usb_string_descriptor("test_vx03_usb");
#endif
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
using Device = UsbControlPlane<UsbBlock, P, SysClock, Descriptors, CdcPort>;

/// The suite's own active object: it takes the device's replies.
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
using Kernel = Tenuto<P, Device, Probe>;

void pump() {
    (void)TimeEvents<P>::process();
    while (Kernel::step()) {
    }
}

/// A fixed span with the kernel turned throughout (8 s at most).
void pump_us(uint32_t us) {
    (void)wait_until<Ruler>(   // the span's end is the time-out: the condition is never true
        [] {
            pump();
            return false;
        },
        us);
}
/// Wait for `done`, the kernel turned; the microseconds it took, nothing on
/// a time-out (8 s at most).
template <typename F>
std::optional<uint32_t> pump_until(F done, uint32_t budget_us) {
    const std::optional<uint32_t> cycles = cycles_until<Ruler>(
        [&done] {
            pump();
            return done();
        },
        budget_us);
    return cycles ? std::optional<uint32_t>(*cycles / cycles_per_us) : std::nullopt;
}
/// A window of whole milliseconds counted on the kernel tick, the kernel
/// turned, `each` called every turn.
template <typename F>
void pump_window_ms(uint32_t ms, F each) {
    (void)wait_ticks<P>(   // the window's end is the time-out: the condition is never true
        [&each] {
            pump();
            each();
            return false;
        },
        ms);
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

bool configured() {
    return Device::state().state == UsbBusState::configured && CdcPort::tx_state() != PortState::closed;
}

/// How long the host is given to configure the device: a budget, not a
/// verdict on speed - the pace is the host's (its debounce, its hubs'
/// polling, its retries); five seconds keeps the slowest seen inside.
constexpr uint32_t configure_budget_us = 5'000'000u;

/// The minimum detach in kernel ticks, and the one tick of the kernel's
/// minimum-wait rule: the least a raise can follow a drop by.
constexpr uint32_t min_detach_ticks = ticks_from_ms<P>(UsbBlock::min_detach_ms) + 1u;

/// Ask the device for the bus and wait for its answer (the minimum detach
/// included): true when it answered attached.
bool attach(uint32_t budget_us = 1'000'000u) {
    const uint8_t before = Probe::attach_replies;
    (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
    const auto took = pump_until([before] { return Probe::attach_replies != before; }, budget_us);
    return took.has_value() && Probe::last_attach == UsbAttachResult::attached;
}
/// Ask the device to leave the bus and wait for the reply.
bool detach() {
    const uint8_t before = Probe::detach_replies;
    (void)post<Device>(UsbDetach{reply_to<Probe, UsbDetached>()});
    return pump_until([before] { return Probe::detach_replies != before; }, 100'000u).has_value();
}
/// The device attached and configured again: the way back of every letter
/// that took it off the bus.
bool back_on_the_bus() { return attach() && pump_until([] { return configured(); }, configure_budget_us).has_value(); }

bool require_configured() {
    if (!configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return false;
    }
    return true;
}

/// The host's port opened: DTR raised by the open (pyserial raises it),
/// waited up to five seconds, then 100 ms for the host's own start.
bool wait_host_open() {
    if (!pump_until([] { return CdcPort::line_state().dtr; }, 5'000'000u)) {
        return false;
    }
    pump_us(100'000u);
    return true;
}

/// The port as a letter must find it (the file header): every received run
/// read and released - a gap among them taken - and the transmit ring
/// waited out, for at most a second, the kernel turned throughout. False
/// when the port did not fall quiet: a host still streaming into it.
bool port_quiet() {
    return pump_until(
               [] {
                   const RxRun run = CdcPort::read_span();
                   (void)CdcPort::consume(static_cast<uint32_t>(run.bytes.size()));
                   return run.bytes.empty() && !run.after_gap && CdcPort::rx_pending() == 0u && CdcPort::tx_idle();
               },
               1'000'000u)
        .has_value();
}
/// port_quiet() as a verdict, the one way a letter asks it.
bool quiet_port(const char* when) {
    const bool quiet = port_quiet();
    bench.verdict("the port falls quiet within a second - what the last session left read, its gap taken, the "
                  "transmit ring empty: ",
                  when, quiet);
    return quiet;
}

/// The n bytes at `bytes` into the port, the kernel turned while it is
/// full, until all are taken or `budget_us` passes: the bytes taken.
uint32_t write_all(const uint8_t* bytes, uint32_t n, uint32_t budget_us) {
    uint32_t written = 0;
    (void)wait_until<Ruler>(   // run out: `written` says how far it got, which the caller counts
        [&] {
            written += CdcPort::write_bulk(std::span<const uint8_t>(bytes + written, n - written)).n;
            if (written < n) {
                pump();
            }
            return written == n;
        },
        budget_us);
    return written;
}

uint32_t shown(const std::optional<uint32_t>& took) { return took ? *took : 0u; }

/// The device's worst answer of the session (since the last bus reset),
/// judged twice.
///
/// Against USB 2.0 9.2.6.3 and 9.2.6.4: the device stores `ticks`, a
/// difference of two tick readings, so the wait it stands for was under
/// ticks + 1 periods of the 1 ms tick; the host abandons a request without a
/// data stage, and a status stage after the data, after 50 ms: ticks + 1 <=
/// 50.
///
/// Against what this suite allows. Every wait of a letter turns the kernel
/// each poll; the console turns it while the UART's ring is full. What holds
/// the kernel longer than a poll: letter c's timed runs (64 runs of a few
/// hundred cycles each, interrupts masked for a run and its warm-up, with
/// the device detached), test_vx03_usbfs's letter b (two windows of 20 ms
/// with the controller's line disabled: a request landing there would
/// wait them out; they lie inside the host's pour, which the script's
/// mode opens before its first byte and closes after twenty seconds, so
/// no request is sent in them - and one that were would fail this
/// verdict, not pass it) and, between two turns, a print's formatting of one
/// value and its copy of one run into the ring, a letter's arithmetic, one
/// pass of the vector and the UART's and the tick's handlers - tens of
/// microseconds at 96 MHz, far under one 1 ms period. A wait under one
/// period reads 0 or 1 as a difference of two tick readings: worst <= 1.
void judge_worst_answer() {
    const uint16_t worst = Device::tallies().worst_answer_ticks;
    print(console, "  the device's longest wait this session, from a setup packet or a control write's data to its "
                   "answer: ",
          worst, " ticks of 1 ms (under ", worst + 1u, " ms)", crlf);
    bench.verdict("the device answered every request inside USB 2.0's 50 ms (9.2.6.3, 9.2.6.4): its worst wait plus "
                  "the tick's one period is 50 ms at most",
                  worst + 1u <= 50u);
    bench.verdict("the kernel never went a tick unturned: the session's worst wait reads 1 tick at most", worst <= 1u);
}

/// A host letter's cue: the bench's drive script starts the host end when
/// it reads "run the script's".
void cue(const char* mode, const char* what) { print(console, "  ", what, ": run the script's ", mode, " now", crlf); }

/// The block's overrun count, whichever controller: the packet-memory
/// overflow on the device controller, the FIFO overflow on the host/device
/// one - each a tally of the vector's.
Tally overruns() { return UsbBlock::tallies().overruns; }

// =============================================================================
// a - the device attached, and the host enumerating it
// =============================================================================
void ta_enumerate() {
    // A re-run detaches first, so the attach below waits the minimum and the
    // host sees the restart.
    (void)detach();
    const UsbDeviceTallies t0 = Device::tallies();
    const Tally o0 = overruns();
    const uint32_t start = Ruler::now();
    const bool attached = attach();
    const uint32_t attach_us = (Ruler::now() - start) / cycles_per_us;
    print(console, "  attach: ", attached ? "attached" : "NOT attached", " in ", attach_us, " us (boot: ",
          boot_name(Device::boot_cause()), "; the minimum detach is in it); pulled up=", UsbBlock::pulled_up(),
          ", bus masters=", P::bus_masters_active(), crlf);
    bench.verdict("the device attaches: the pull-up raised and the controller counted a bus master, which keeps the "
                  "idle path awake while the host may speak",
                  attached && UsbBlock::pulled_up() && P::bus_masters_active() == 1u);
    bench.verdict("the descriptors: the device's 18 bytes and the configuration's 67 over two interfaces",
                  Descriptors::device.size() == 18u && Descriptors::configuration.size() == 67u &&
                      Descriptors::configuration[4] == 2u && Descriptors::string(4).empty());

    const auto took = pump_until([] { return configured(); }, configure_budget_us);
    const UsbDeviceTallies t1 = Device::tallies();
    print(console, "  the host took ", shown(took), " us to configure: state=", state_name(Device::state().state),
          " address=", Device::address(), " resets=", since(t1.resets, t0.resets), " setups=",
          since(t1.setups, t0.setups), " stalls=", since(t1.stalls, t0.stalls), crlf);
    bench.verdict("the host enumerates the device to CONFIGURED within the budget (five seconds)", took.has_value());
    bench.verdict("the host saw the attach as a new device: it reset the bus at least once and assigned a non-zero "
                  "address, which the block reads back",
                  since(t1.resets, t0.resets) >= 1u && Device::address() != 0u &&
                      UsbBlock::address() == Device::address());
    // What the board controls of the host's requests: CONFIGURED at a
    // non-zero address only through SET_ADDRESS and SET_CONFIGURATION - two
    // setup packets at least; the rest, and what the rules stall, is the
    // host's choice, printed above and not judged. On the device controller
    // every setup packet after the first lands with endpoint zero's
    // reception at the NAK the previous request's completion left - which RM
    // 21.2.2 (4) takes and 21.3.6's EPTYPE note says is not answered: this
    // verdict decides it.
    bench.verdict("the device counted the setup packets of the two requests that alone take it to CONFIGURED at a "
                  "non-zero address (SET_ADDRESS, SET_CONFIGURATION)",
                  since(t1.setups, t0.setups) >= 2u);
    bench.verdict("after the enumeration the device does not read suspended, and the idle path's look is the "
                  "attached ceiling",
                  !Device::state().suspended && Device::sleep_ceiling() == SleepDepth{UsbBlock::attached_ceiling});
    if (!quiet_port("after the enumeration")) {
        return;
    }
    print(console, "  bulk OUT ", ep_out, " credits ", UsbBlock::out_armed(ep_out), ", the port's credits ",
          CdcPort::credits, ", armed ", CdcPort::armed(), crlf);
    bench.verdict(shared_number ? "the port open with its one credit armed on the bulk OUT that shares its number "
                                  "with the IN, and nothing in flight"
                                : "the port open with its two credits armed on the bulk OUT and nothing in flight",
                  CdcPort::tx_state() == PortState::open && CdcPort::credits == bulk_credits &&
                      UsbBlock::out_armed(ep_out) == bulk_credits && CdcPort::armed() == CdcPort::credits &&
                      CdcPort::in_flight() == 0u && CdcPort::tx_idle());
#if !defined(VX03_USB_SUITE_USBFS)
    print(console, "  packet memory: ", UsbBlock::buffer_used(), " of 512 bytes spent", crlf);
    // The table's 64, endpoint zero's 128, the notification's 8, the bulk
    // OUT's and IN's 64 each (usbd_fit()'s sum).
    bench.verdict("the table, endpoint zero's two buffers and the port's three came out of the packet memory as "
                  "fits() counts them: 328 bytes",
                  UsbBlock::buffer_used() == 328u);
#elif defined(VX03_USB_SUITE_SHARED_NUMBER)
    bench.verdict("the bulk OUT shares its number with the IN: one half of its slot, the buffer register held "
                  "for the IN",
                  !UsbBlock::two_halves(ep_out));
#else
    bench.verdict("the bulk OUT has its number to itself: both halves of its slot in use",
                  UsbBlock::two_halves(ep_out));
#endif
    // An overrun "must never occur": the packet memory not served in time
    // (RM 21.3.2) or the FIFO overflowing (23.2.1.5) - judged.
    bench.verdict("no overrun during the enumeration", since(overruns(), o0) == 0u);
    judge_worst_answer();
}

// =============================================================================
// u - a re-attach: the device waits the minimum, the host always sees it
// =============================================================================
void tu_reattach() {
    if (!require_configured()) {
        return;
    }
    const UsbDeviceTallies t0 = Device::tallies();
    const uint8_t address = Device::address();
    // THE GAP, read independently of the device's stamps (the code under
    // test). The drop happens inside the detach's dispatch, before its reply,
    // so it lies before `replied`, the ruler read where the reply is seen;
    // the pull-up's state reads off until the raise, so the raise lies after
    // `last_low`, the ruler read at the last poll that saw it off. The line
    // was down for more than last_low - replied.
    const uint8_t before = Probe::detach_replies;
    (void)post<Device>(UsbDetach{reply_to<Probe, UsbDetached>()});
    const bool down = pump_until([before] { return Probe::detach_replies != before; }, 100'000u).has_value();
    const uint32_t replied = Ruler::now();
    const uint8_t attaches = Probe::attach_replies;
    (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
    uint32_t last_low = replied;
    const bool raised = pump_until(
                            [&last_low] {
                                if (UsbBlock::pulled_up()) {
                                    return true;
                                }
                                last_low = Ruler::now();
                                return false;
                            },
                            1'000'000u)
                            .has_value();
    const bool up = pump_until([attaches] { return Probe::attach_replies != attaches; }, 100'000u).has_value() &&
                    Probe::last_attach == UsbAttachResult::attached;
    const uint32_t gap_us = (last_low - replied) / cycles_per_us;
    const auto took = pump_until([] { return configured(); }, configure_budget_us);
    const UsbDeviceTallies t1 = Device::tallies();
    print(console, "  detach then attach at once: the line down for more than ", gap_us,
          " us on the ruler (the device's stamps: ", Device::raised_at() - Device::dropped_at(),
          " ticks, the design's least ", min_detach_ticks, ", printed not judged); resets +",
          since(t1.resets, t0.resets), ", address ", address, " -> ", Device::address(), ", configured in ",
          shown(took), " us, state=", state_name(Device::state().state), crlf);
    bench.verdict("the detach and the attach are each answered", down && raised && up);
    // The bound: the device raises when the kernel tick has moved
    // min_detach_ms + 1 ticks past the drop, which takes more than
    // min_detach_ms (100 ms) of real time. The gap read here is short of the
    // real one by the time from the drop to `replied` (the rest of the
    // detach's dispatch - release(), a few microseconds - and the Probe's
    // dispatch of the reply) and by the time from the raise back to the poll
    // before it (one turn of the kernel and the raise's own dispatch), tens
    // of microseconds each at 96 MHz, under 1 ms together. So the gap read
    // is above 99 ms. The ruler and the tick count the same HCLK, so no rate
    // error enters.
    bench.verdict("the line stayed down at least the minimum detach (100 ms) less a millisecond of reading: over "
                  "99000 us between the detach's reply and the last poll that saw the pull-up off",
                  gap_us >= 99'000u);
    bench.verdict("the host saw the detach: its bus reset counted and a fresh enumeration to CONFIGURED",
                  since(t1.resets, t0.resets) >= 1u && took.has_value());
    bench.verdict("the bus count is one again: the drop gave the controller's back and the raise took it again",
                  P::bus_masters_active() == 1u);
    if (!quiet_port("after the re-enumeration")) {
        return;
    }
    bench.verdict("the port is open again with its bulk OUT's credits armed",
                  CdcPort::tx_state() == PortState::open && UsbBlock::out_armed(ep_out) == bulk_credits &&
                      CdcPort::armed() == CdcPort::credits);
}

// =============================================================================
// o - print never waits on the host
// =============================================================================
/// Letter o's window with the device detached: twice the 100 ms within
/// which the host/device controller was measured to call a detached bus's
/// SE0 a reset (ch32vx03/usbfs.hpp).
constexpr uint32_t detached_window_ms = 200;

void to_print() {
    // The bound of both verdicts: a print of the 64 characters below that
    // waits on nothing is its formatting and one refused or short write -
    // some 20 cycles a character scanned and a few hundred for the calls,
    // under 2 000 cycles, 21 us at 96 MHz - and an interrupt or two that may
    // land inside (the tick's, the UART's, the USB's: a few microseconds
    // each). 200 us is about ten times that, and five times shorter than the
    // shortest wait a host can impose (one 1 ms frame).
    static constexpr char text[] = "0123456789012345678901234567890123456789012345678901234567890123";
    const bool was_up = configured();
    (void)detach();
    uint32_t t0 = Ruler::now();
    const PrintOutcome closed = print(port, text);
    const uint32_t closed_us = (Ruler::now() - t0) / cycles_per_us;
    print(console, "  detached: print wrote ", closed.written, ", dropped ", closed.dropped, " in ", closed_us,
          " us, state ", static_cast<uint8_t>(closed.state), "; bus masters ", P::bus_masters_active(), crlf);
    bench.verdict("onto the port detached, print answers closed with nothing written, within 200 us; the detach "
                  "gave the bus count back",
                  closed.state == PortState::closed && closed.written == 0u && closed.dropped == 64u &&
                      closed_us <= 200u && P::bus_masters_active() == 0u);
    // THE DETACHED DEVICE HEARS NOTHING OF THE BUS. With the pull-up down
    // the bus is SE0 - the host's two pull-downs and nobody's pull-up - and
    // a running transceiver takes that for a bus reset (the host/device
    // controller, measured: one within 100 ms of every detach,
    // ch32vx03/usbfs.hpp). The detach's own dispatch drops the pull-up and
    // releases the block - its line disabled, the block in reset, its clock
    // gated - so no reset can come after the reply; a window of twice that
    // 100 ms, the kernel turned throughout, then the state read.
    const UsbDeviceTallies d0 = Device::tallies();
    pump_window_ms(detached_window_ms, [] {});
    const UsbDeviceTallies d1 = Device::tallies();
    const UsbBusState after = Device::state().state;
    print(console, "  detached for ", detached_window_ms, " ms: state=", state_name(after), ", resets +",
          since(d1.resets, d0.resets), ", pull-up ", UsbBlock::pulled_up() ? "UP" : "down", ", block clock ",
          UsbBlock::clocked() ? "ON" : "gated", crlf);
    bench.verdict("detached for 200 ms with the kernel turned, the device is still detached: no bus reset counted, "
                  "the pull-up down, the block's clock gated",
                  after == UsbBusState::detached && since(d1.resets, d0.resets) == 0u && !UsbBlock::pulled_up() &&
                      !UsbBlock::clocked());
    if (!back_on_the_bus()) {
        bench.verdict("the device configured again (the host enumerates it)", false);
        return;
    }
    if (!quiet_port("before the prints")) {
        return;
    }
    // Configured, and no program on the host holds the port open (the
    // all-key's condition): cdc-acm takes nothing, so the 511-byte ring fills
    // and the rest of twelve prints is dropped.
    uint32_t written = 0;
    uint32_t dropped = 0;
    uint32_t longest = 0;
    for (int i = 0; i < 12; ++i) {
        t0 = Ruler::now();
        const PrintOutcome o = print(port, text);
        const uint32_t us = (Ruler::now() - t0) / cycles_per_us;
        longest = us > longest ? us : longest;
        written += o.written;
        dropped += o.dropped;
    }
    print(console, "  configured: twelve prints wrote ", written, ", dropped ", dropped, ", the longest ", longest,
          " us", crlf);
    bench.verdict("onto the port open, twelve prints of 64 bytes each return within 200 us, every byte written or "
                  "counted dropped",
                  longest <= 200u && written + dropped == 12u * 64u);
    // What this letter poured the host never read: the ring discarded, and
    // the packet already in flight dropped by a detach, the session
    // boundary's one loss.
    CdcPort::discard();
    const bool down = detach();
    bench.verdict("what the letter poured is gone: the ring discarded, the packet in flight dropped by the detach",
                  down && CdcPort::tx_idle() && CdcPort::in_flight() == 0u);
    if (was_up) {
        if (!back_on_the_bus()) {
            bench.verdict("the device configured again, as the letter found it", false);
            return;
        }
        (void)quiet_port("as the letter found it");
    }
}

// =============================================================================
// c - endpoint zero's hand-over, timed
// =============================================================================
/// The fewest and the most cycles of 64 runs of `f`, each timed alone with
/// interrupts masked after an untimed run of `f` inside the same masked
/// section. The ruler's reads are in each figure (the caller takes off the
/// empty run's fewest).
struct Spread {
    uint32_t fewest;
    uint32_t slowest;
};
template <typename F>
Spread timed_runs(F&& f) {
    Spread s{0xFFFF'FFFFu, 0u};
    for (uint8_t i = 0; i < 64u; ++i) {
        InterruptGuard guard;   // a run is tens of cycles; the tick and the USB kept out of it
        f();
        const uint32_t t0 = Ruler::now();
        f();
        const uint32_t d = Ruler::now() - t0;
        s.fewest = d < s.fewest ? d : s.fewest;
        s.slowest = d > s.slowest ? d : s.slowest;
    }
    return s;
}

/// The two paths letter c times, as the release listing of this image
/// (ch32v203c8-release, ch32v303vc-release) counts them between the ruler's
/// two reads: the instructions, the taken branches (calls and returns
/// included) and the accesses to the block - endpoint zero's empty packet
/// offered and its stall, the corrective store excluded (it runs only when a
/// setup packet overtakes the hand-over, which no host can make with the
/// pull-up down). The cost model is the driver's for the device controller
/// (ch32vx03/usb.hpp's usbd_path_cycles()), used for the host/device
/// controller too, whose block sits on the HB bus with no bridge - which
/// only widens the bound there.
struct HandoverPath {
    uint16_t instructions;
    uint16_t taken_branches;
    uint16_t block_accesses;
};
/// The host's least gap before its next token (util/usb/device.hpp).
constexpr uint32_t host_gap_ns = usb_host_gap_ns;
constexpr uint32_t path_bound(HandoverPath p) {
    return 2u * p.instructions + 2u * p.taken_branches + 8u * p.block_accesses;
}
#if defined(VX03_USB_SUITE_USBFS)
// ch32v303vc-release, counted by stepping the release image's instructions
// (the call included): the empty packet through submit_in(0), inlined here,
// into offer_control() - its frame, the hold's end, the length's store, the
// response's read and store, and setup_standing()'s read: an empty packet
// writes no byte and makes no look - 42 instructions, 9 taken branches
// (calls and returns included), 4 accesses; the stall through
// stall_control() - the hold's end, two looks and the two responses read
// and written - 36, 13 and 6.
constexpr HandoverPath offer0_path{42u, 9u, 4u};
constexpr HandoverPath stall0_path{36u, 13u, 6u};
#else
// ch32v203c8-release, the release image's instructions stepped (the call
// included) and the buffer table's guards added as a delta of the listing:
// the empty packet through submit_in(0) - its checks, ADDR0_TX and the
// previous COUNT0_TX read against the table's image, the transmit count's
// image stored, no halfword copied, COUNT0_TX's store, the call into
// hand_over_control(), its look at the hold (hold_control()) and its offer
// path to the return - 91 instructions, 11 taken branches (calls and
// returns included), 6 accesses (ADDR0_TX, COUNT0_TX read, COUNT0_TX
// stored, EPR0 read, store, read); the stall through stall_control() into
// hand_over_control()'s path without the corrective store - 37, 4 and 3.
constexpr HandoverPath offer0_path{91u, 11u, 6u};
constexpr HandoverPath stall0_path{37u, 4u, 3u};
#endif

void tc_cost() {
    if (!require_configured()) {
        return;
    }
    const uint32_t empty = timed_runs([] {}).fewest;
    (void)detach();
    bool up = false;
    {
        InterruptGuard masked;   // the line off before anything can enter
        up = UsbBlock::init<P>(clock);
        Pfic::disable(UsbBlock::irq_line);
    }
    const bool alone = up && !UsbBlock::pulled_up();
    const Spread offer0 = timed_runs([] { (void)UsbBlock::submit_in(0, {}); });
    const Spread stall0 = timed_runs([] { (void)UsbBlock::stall_control(); });
#if defined(VX03_USB_SUITE_USBFS)
    // A hand-over with bytes: 64 into endpoint zero's buffer, the bytes past
    // the eighth first, the look, the first eight, the response and the
    // last look (ch32vx03/usbfs.hpp's offer_control()), printed.
    alignas(4) static uint8_t bytes[64];
    const Spread offer64 = timed_runs([] { (void)UsbBlock::submit_in(0, std::span<const uint8_t>(bytes, 64)); });
#endif
    UsbBlock::release<P>();
    print(console, "  endpoint zero, the pull-up down (fewest to slowest of 64, the ruler's reads taken off): the empty "
                   "packet offered ",
          offer0.fewest - empty, " to ", offer0.slowest - empty, ", the stall ", stall0.fewest - empty, " to ",
          stall0.slowest - empty, " cycles at ", cycles_per_us, " MHz", crlf);
#if defined(VX03_USB_SUITE_USBFS)
    print(console, "  64 bytes offered (the copy, the look, the first eight bytes, the response, the last look): ",
          offer64.fewest - empty, " to ", offer64.slowest - empty, " cycles, ",
          (offer64.slowest - empty) * 1000u / cycles_per_us, " ns at the slowest", crlf);
#else
    print(console, "  the hand-over's window at this clock: ", UsbBlock::handover_window_ns<SysClock>(),
          " ns from the model, against the host's ", host_gap_ns, crlf);
#endif
    // THE VERDICT: the slowest run of each path under the cost model's figure
    // for it, from the counts above. A run over its figure says the model
    // under-counts this chip - and then the window figure, the same model
    // over the longest path, is no bound.
    bench.verdict("endpoint zero's empty packet and stall, timed with the pull-up down, at their slowest of 64 runs "
                  "within the cost model's figure for their paths (bounds from the listing's counts)",
                  alone && offer0.slowest - empty <= path_bound(offer0_path) &&
                      stall0.slowest - empty <= path_bound(stall0_path));
    const bool back = back_on_the_bus();
    bench.verdict("the device attaches and the host configures it again after endpoint zero's runs", back);
    (void)quiet_port("after the re-enumeration");
}

// =============================================================================
// y - echo (host-assisted)
// =============================================================================
void ty_echo() {
    if (!require_configured() || !quiet_port("before the echo starts")) {
        return;
    }
    cue("y", "10 s of echo");
    const UsbCdcTallies p0 = CdcPort::tallies();
    const Tally o0 = overruns();
    const uint32_t in0 = usb_meter.count();
    uint32_t echoed = 0;
    uint8_t buf[64];
    pump_window_ms(10'000u, [&] {
        uint32_t n = 0;
        while (n < sizeof buf) {
            const std::optional<uint8_t> b = CdcPort::read_byte();
            if (!b) {
                break;
            }
            buf[n++] = *b;
        }
        echoed += write_all(buf, n, 1'000'000u);
    });
    const bool flushed = pump_until([] { return CdcPort::tx_idle(); }, 1'000'000u).has_value();
    const UsbCdcTallies p1 = CdcPort::tallies();
    print(console, "  echoed ", echoed, " bytes (received ", p1.rx_bytes - p0.rx_bytes, ", sent ",
          p1.tx_bytes - p0.tx_bytes, "), ring overruns ", since(p1.overruns, p0.overruns), ", block overruns ",
          since(overruns(), o0), "; interrupts ", usb_meter.count() - in0,
          flushed ? "" : "; the host left the last echo untaken", crlf);
    bench.verdict("every byte received went back, no overrun (the host end judges the bytes)",
                  echoed > 0u && flushed && p1.rx_bytes - p0.rx_bytes == echoed &&
                      p1.tx_bytes - p0.tx_bytes == echoed && since(p1.overruns, p0.overruns) == 0u &&
                      since(overruns(), o0) == 0u);
}

// =============================================================================
// j - halts and clears over a running echo (host-assisted)
// =============================================================================
void tj_halts() {
    if (!require_configured() || !quiet_port("before the echo starts")) {
        return;
    }
    cue("j", "echoing for 12 s while the host halts and clears the bulk pair");
    const UsbCdcTallies p0 = CdcPort::tallies();
    const CdcPortHaltEcho seen = cdc_port_halt_echo<CdcPort, Device, ep_out, ep_in, Ruler>(12, pump);
    print_port_halt_echo(console, seen);
    bench.verdict("every byte received went back through the halts, both directions were seen halted, and the "
                  "device stalled no request (the host end judges the bytes)",
                  seen.whole() && since(CdcPort::tallies().overruns, p0.overruns) == 0u);
}

// =============================================================================
// w - the line coding and DTR (host-assisted)
// =============================================================================
void tw_line() {
    if (!require_configured()) {
        return;
    }
    const UsbLineCoding before = CdcPort::line_coding();
    const UsbCdcTallies t0 = CdcPort::tallies();
    print(console, "  now: ", before.baud, "/", before.data_bits, "/", before.parity, "/", before.stop_bits,
          " dtr=", CdcPort::line_state().dtr,
          "; 15 s for the host to open the port at 9600 8N1, then at 19200 7E2 and raise DTR (the script's w)",
          crlf);
    // The window ends the moment what is judged has arrived, while the
    // script still holds the port open (twelve seconds) - DTR falls at its
    // close, cdc-acm lowering it - and the state is read there.
    const auto arrived = pump_until(
        [&t0] {
            const UsbLineCoding c = CdcPort::line_coding();
            return since(CdcPort::tallies().coding_changes, t0.coding_changes) >= 1u && c.baud == 19'200u &&
                   c.data_bits == 7u && c.parity == 2u && c.stop_bits == 2u && CdcPort::line_state().dtr;
        },
        15'000'000u);
    const UsbLineCoding after = CdcPort::line_coding();
    const UsbCdcTallies t1 = CdcPort::tallies();
    const UsbLineState line = CdcPort::line_state();
    print(console, "  arrived after ", shown(arrived), " us of the 15 s", crlf);
    print(console, "  then: ", after.baud, "/", after.data_bits, "/", after.parity, "/", after.stop_bits,
          " dtr=", line.dtr, " rts=", line.rts, " coding changes +", since(t1.coding_changes, t0.coding_changes),
          ", line state changes +", since(t1.line_state_changes, t0.line_state_changes), crlf);
    // The script's w opens at two codings in turn, so at least one
    // SET_LINE_CODING goes whatever coding the host's driver held before
    // (cdc-acm sends one only for a coding unlike the one in force), and
    // the last is 19200 7E2: the verdict rests on what the mode sends,
    // never on what an earlier letter left.
    bench.verdict("the host's SET_LINE_CODING landed through the control data stage: a coding received, and the "
                  "last one the script's 19200 7E2",
                  since(t1.coding_changes, t0.coding_changes) >= 1u && after.baud == 19'200u &&
                      after.data_bits == 7u && after.parity == 2u && after.stop_bits == 2u);
    bench.verdict("the host's SET_CONTROL_LINE_STATE landed: DTR raised",
                  since(t1.line_state_changes, t0.line_state_changes) >= 1u && line.dtr);
    judge_worst_answer();
}

// =============================================================================
// v - throughput (host-assisted)
// =============================================================================
void tv_throughput() {
    if (!require_configured() || !quiet_port("before the stream starts")) {
        return;
    }
    cue("v", "3 s of the device pouring once the host opens the port, then 2 s of the host's");
    if (!wait_host_open()) {
        bench.verdict("the host opens the port (DTR) within five seconds", false);
        return;
    }
    uint8_t pattern[64];
    uint8_t next = 0;
    const CdcPortWrites writes =
        cdc_port_write_costs<CdcPort, CdcPlatform, Ruler, UsbBlock::LineGuard>(next, usb_meter, pump);
    print_port_writes(console, writes);
    bench.verdict("every write from idle was taken whole and took no guard: the port's program side never masks "
                  "interrupts",
                  writes.all_taken && writes.writes == 32u && writes.guards == 0u);
    // THE PASS EACH WRITE'S PEND RAISED, judged so that the split figures
    // stand on passes that ran. `unpassed` must be 0: each write from idle
    // pends (nothing in flight once tx_idle() held), the pend waits behind
    // the LineGuard - every interrupt masked on this core - and the guard's
    // end takes the vector before the next instruction (the `csrsi` and the
    // `fence.i` of qingke/pfic.hpp's ExactInterruptGuard), ahead of the
    // meter's two reads. At most 5 entries beyond one a window (`passes` <=
    // writes + 5): the IN completion of the packet a pass hands over needs
    // that packet on the wire, 64 bytes at 12 Mbit/s, over 42 us, while the
    // window closes the few instructions after the pass - later only by the
    // tick's and the UART's handlers, a few hundred cycles - so only an entry
    // the host raises unasked lands in a window: one control transfer, five
    // entries at most. And a pass that ran handed the 64 bytes to the
    // controller: 32 halfword stores into the packet memory on the device
    // controller, 16 word stores into the pool on the host/device one, a
    // cycle each at the least - `pass_least` >= 16 over the windows that saw
    // exactly one entry, at least 27 of the 32 by the bound just given.
    bench.verdict("every write's pend raised its pass before the window closed, at most 5 entries more, and each "
                  "single pass handed the packet over (16 cycles at least)",
                  writes.writes == 32u && writes.unpassed == 0u && writes.passes <= 32u + 5u &&
                      writes.pass_most != 0u && writes.pass_least >= 16u);

    // THE COUNTING STREAM IS EXACT. The host judges every byte it reads to
    // be its predecessor plus one (mod 256), from the write measure's first
    // packet to the pour's last byte, so the pattern goes on from what each
    // write TOOK and never from what it offered: a write the window's end cuts
    // takes part of its 64 bytes, and wait_until() asks once more after the
    // window (util/test_wait.hpp), a write that takes what fits then - neither
    // leaves a hole in the stream. And the port's own count over the pour is
    // held to the writes': with the port idle at the start (nothing queued that
    // the window would count) and at the end (everything taken handed to the
    // controller), the two are equal byte for byte.
    const bool idle_before = CdcPort::tx_idle();
    const UsbCdcTallies p0 = CdcPort::tallies();
    const uint32_t in_entries0 = usb_meter.count();
    const uint32_t in_cycles0 = usb_meter.cycles();
    uint32_t poured = 0;
    (void)wait_until<Ruler>(   // the window's end is the time-out: the condition is never true
        [&] {
            for (uint8_t i = 0; i < 64u; ++i) {
                pattern[i] = static_cast<uint8_t>(next + i);
            }
            const uint32_t took = write_all(pattern, 64u, 100'000u);
            next = static_cast<uint8_t>(next + took);
            poured += took;
            return false;
        },
        3'000'000u);
    const bool flushed = pump_until([] { return CdcPort::tx_idle(); }, 1'000'000u).has_value();
    const UsbCdcTallies p1 = CdcPort::tallies();
    const uint32_t sent = p1.tx_bytes - p0.tx_bytes;
    const uint32_t in_entries = usb_meter.count() - in_entries0;
    const uint32_t in_cycles = usb_meter.cycles() - in_cycles0;
    const uint32_t write_pends = since(p1.write_pends, p0.write_pends);
    print(console, "  sent ", sent, " bytes in 3 s: ", sent / 3000u, " KB/s, the writes pended the vector ",
          write_pends, " times", flushed ? "" : "; the host left the last packet untaken", crlf);
    print_vector_cost(console, sent, in_entries, in_cycles);
    // A floor at a quarter of the full-speed bus's bulk figure (19 packets of
    // 64 bytes a frame, 1216 KB/s): a liveness floor; the rate is printed.
    bench.verdict("the device pours more than a quarter of the bus's figure (304 KB/s) into the port",
                  sent > 912'000u && flushed);
    print(console, "  the writes took ", poured, " bytes", idle_before ? "" : "; the port was not idle at the start",
          crlf);
    bench.verdict("the counting stream is exact on the device's side: the port handed the controller every byte the "
                  "writes took and no other, the pattern going on from what each write took",
                  idle_before && flushed && sent == poured);
    // THE VECTOR'S COUNT OVER THE POUR, against `in_packets`, the fewest
    // packets that carry `sent`. At least one entry a packet: the bulk IN is
    // single buffered and handed its next packet only from the completion of
    // the last; the next completion needs that packet on the wire, some
    // 45 us, and a pass takes a few. At most the packets plus every entry a
    // pend can add (`write_pends`) plus 8: the zero-length packet closing a
    // pour that ends on a full packet (1), a packet and its zero-length one
    // still in flight at the start (2), and one control transfer a host may
    // send unasked, five entries at most under the active-object device (a
    // control write enters for the setup packet, the pend that arms the data
    // stage, the data packet, the pend that offers the status stage and the
    // status stage's completion). `write_pends` is a 16-bit tally's
    // difference, true under 65536: a write pends only with no packet in
    // flight, so pends <= packets + 1, and 3 s carry at most 3001 frames of
    // 19 packets, 57 020 pends.
    const uint32_t in_packets = (sent + 63u) / 64u;
    bench.verdict("the vector entered once for each packet poured at least, and at most once more for each pend "
                  "and 8 more",
                  flushed && in_packets != 0u && in_entries >= in_packets &&
                      in_entries <= in_packets + write_pends + 8u);

    print(console, "  host -> device: write the port now, the two seconds count from the first byte", crlf);
    const bool started = pump_until([] { return CdcPort::read_byte().has_value(); }, 5'000'000u).has_value();
    const uint32_t out_entries0 = usb_meter.count();
    const uint32_t out_cycles0 = usb_meter.cycles();
    const UsbCdcTallies q0 = CdcPort::tallies();
    const Tally o0 = overruns();
    uint32_t drained = 0;
    (void)wait_until<Ruler>(   // the window's end is the time-out: the condition is never true
        [&] {
            const RxRun run = CdcPort::read_span();
            drained += static_cast<uint32_t>(run.bytes.size());
            (void)CdcPort::consume(static_cast<uint32_t>(run.bytes.size()));
            pump();
            return false;
        },
        2'000'000u);
    const UsbCdcTallies q1 = CdcPort::tallies();
    const uint32_t got = q1.rx_bytes - q0.rx_bytes;
    const uint32_t out_entries = usb_meter.count() - out_entries0;
    const uint32_t out_cycles = usb_meter.cycles() - out_cycles0;
    const uint32_t read_pends = since(q1.read_pends, q0.read_pends);
    print(console, "  received ", got, " bytes in 2 s: ", got / 2000u, " KB/s, drained ", drained, ", ring overruns ",
          since(q1.overruns, q0.overruns), ", block overruns ", since(overruns(), o0), ", the reads pended the vector ",
          read_pends, " times", started ? "" : "; no first byte within 5 s", crlf);
    print_vector_cost(console, got, out_entries, out_cycles);
    bench.verdict("the device takes more than a quarter of the bus's figure (304 KB/s) with no overrun",
                  started && got > 608'000u && since(q1.overruns, q0.overruns) == 0u && since(overruns(), o0) == 0u);
    // THE VECTOR'S COUNT OVER THE DRAIN, against `out_packets`. At least one
    // entry for every two packets: a report carries one completion of an
    // endpoint, and the device takes up to out_slots (2) reports a pass, the
    // second when the controller answers `more` (a completion the first
    // service's re-arm let in). At most the packets, plus each pend a read
    // made (`read_pends`), plus 9: the entries between the two reads at each
    // end, two each since at most two credits stand armed (4), and one
    // unasked control transfer, five at most. `read_pends` is true under 65536 by the
    // pour's arithmetic: 2001 frames of 19 packets, 38 020 pends.
    const uint32_t out_packets = (got + 63u) / 64u;
    bench.verdict("the vector entered at least once for every two packets drained, and at most once for each "
                  "packet, once more for each pend and 9 more",
                  started && out_packets != 0u && 2u * out_entries >= out_packets &&
                      out_entries <= out_packets + read_pends + 9u);
    judge_worst_answer();
}

// =============================================================================
// s - the host's suspend, and its resume (host-assisted)
// =============================================================================
#if defined(VX03_USB_SUITE_USBFS)
/// The wake-up line table 9-3 also names and the driver does not arm - 20
/// on the CH32V303, 18 on the CH32V203 - armed by hand as the contrast.
constexpr uint8_t other_wakeup_line =
    UsbBlock::wakes_on_line18 ? Exti::line_usbfs_wakeup : Exti::line_usbd_wakeup;
constexpr Irq other_wakeup_irq = UsbBlock::wakes_on_line18 ? Irq::usbfs_wakeup : Irq::usb_wakeup;
volatile uint32_t other_hits = 0;

/// Both lines armed as interrupts for the letter's span: the driver's own
/// (arm_wakeup()) and the other by hand; given back at the end.
struct WakeLines {
    uint32_t own0 = 0;
    uint32_t other0 = 0;
    WakeLines() {
        (void)UsbBlock::arm_wakeup(true);
        (void)Exti::clear(other_wakeup_line);
        (void)Exti::sense(other_wakeup_line, ExtiSense::rising);
        (void)Exti::interrupt(other_wakeup_line, true);
        Pfic::enable(other_wakeup_irq);
        own0 = UsbBlock::wakeups();
        other0 = other_hits;
    }
    ~WakeLines() {
        Pfic::disable(other_wakeup_irq);
        (void)Exti::release(other_wakeup_line);
        (void)UsbBlock::arm_wakeup(false);
    }
    uint32_t own() const { return UsbBlock::wakeups() - own0; }
    uint32_t other() const { return other_hits - other0; }
};
#else
/// The device controller's driver arms no wake-up line (it never sleeps:
/// ch32vx03/usb.hpp's SLEEP), so letter s arms both of table 9-3's lines by
/// hand for its span and counts each: 18, the one the table names for this
/// controller, and 20, the host/device controller's, as the contrast.
volatile uint32_t line18_hits = 0;
volatile uint32_t line20_hits = 0;
struct WakeLines {
    uint32_t own0 = 0;
    uint32_t other0 = 0;
    static void arm(uint8_t line, Irq irq, bool on) {
        if (on) {
            (void)Exti::clear(line);
            (void)Exti::sense(line, ExtiSense::rising);
            (void)Exti::interrupt(line, true);
            Pfic::clear_pending(irq);
            Pfic::enable(irq);
        } else {
            Pfic::disable(irq);
            (void)Exti::release(line);
        }
    }
    WakeLines() {
        arm(Exti::line_usbd_wakeup, Irq::usb_wakeup, true);
        arm(Exti::line_usbfs_wakeup, Irq::usbfs_wakeup, true);
        own0 = line18_hits;
        other0 = line20_hits;
    }
    ~WakeLines() {
        arm(Exti::line_usbd_wakeup, Irq::usb_wakeup, false);
        arm(Exti::line_usbfs_wakeup, Irq::usbfs_wakeup, false);
    }
    uint32_t own() const { return line18_hits - own0; }
    uint32_t other() const { return line20_hits - other0; }
};
#endif

void ts_suspend() {
    if (!require_configured()) {
        return;
    }
    const WakeLines lines;
    const UsbDeviceTallies t0 = Device::tallies();
    print(console, "  20 s for the host to let the port suspend (the script's s)", crlf);
    uint32_t suspended_at = 0;
    const uint32_t s0 = P::now();
    (void)wait_ticks<P>(
        [&] {
            pump();
            if (since(Device::tallies().suspends, t0.suspends) != 0u && Device::state().suspended) {
                suspended_at = P::now() - s0;
                return true;
            }
            return false;
        },
        20'000u);
    const bool closed = CdcPort::tx_state() == PortState::closed;
    print(console, "  suspended at ", suspended_at, " ms (0 = never), the port closed ", closed,
          ", the idle path's look ", static_cast<uint8_t>(Device::sleep_ceiling()), ", bus masters ",
          P::bus_masters_active(), crlf);
    bench.verdict("the host's suspend reaches the device: it reads suspended, its port closed, the idle path's look "
                  "the suspended ceiling (no sleep: the controller still counts as a bus master)",
                  suspended_at != 0u && closed &&
                      Device::sleep_ceiling() == SleepDepth{UsbBlock::suspended_ceiling} &&
                      P::bus_masters_active() == 1u);
    if (suspended_at == 0u) {
        return;
    }
    const uint32_t own_at_suspend = lines.own();
    print(console, "  then the host's resume (the script opens the port again)", crlf);
    const auto took = pump_until([] { return !Device::state().suspended && configured(); }, 8'000'000u);
    const UsbDeviceTallies t1 = Device::tallies();
    print(console, "  resumed after ", shown(took), " us; resumes +", since(t1.resumes, t0.resumes), ", resets +",
          since(t1.resets, t0.resets), crlf);
    bench.verdict("the host's resume ends the suspend: the device no longer suspended, configured, the port open "
                  "again",
                  took.has_value() && CdcPort::tx_state() != PortState::closed);
#if defined(VX03_USB_SUITE_USBFS)
    pump_us(200'000u);   // a second edge, if the line gave one, lands before the count is read
    print(console, "  the driver's wake-up line ", UsbBlock::wakeup_line, " fired ", own_at_suspend,
          " times by the suspend and ", lines.own(), " in all; line ", other_wakeup_line, " ", lines.other(), crlf);
    bench.verdict("the host's resume reached the core through the line the driver arms - once, at the resume and "
                  "not at the suspend - and never through the other line table 9-3 names",
                  own_at_suspend == 0u && lines.own() == 1u && lines.other() == 0u);
#else
    pump_us(200'000u);   // a second edge, if the line gave one, lands before the count is read
    print(console, "  line 18 fired ", own_at_suspend, " times by the suspend and ", lines.own(),
          " in all; line 20 ", lines.other(), crlf);
    // At least once and not exactly once: no document says how many edges
    // the device controller's resume detector gives, the count is printed.
    bench.verdict("the host's resume reached the core through line 18, the one table 9-3 names for the device "
                  "controller - at the resume and not at the suspend - and never through line 20",
                  own_at_suspend == 0u && lines.own() >= 1u && lines.other() == 0u);
#endif
}

// =============================================================================
// h (g on the host/device controller) - the bulk halt from the host (host-assisted)
// =============================================================================
void th_halt() {
    if (!require_configured() || !quiet_port("before the halt")) {
        return;
    }
    const UsbDeviceTallies t0 = Device::tallies();
    print(console, "  run the script's h now (this letter waits 15 s for the halt); every byte that comes is "
                   "echoed, and the packet that comes after the clear is judged",
          crlf);
    // The echo runs throughout (the script's packet before the halt and its
    // packet after the clear both come back); a packet counts as the one
    // after the clear only if it arrived once both halts had been seen and
    // then released - a stray packet before or during the halts cannot
    // satisfy the second verdict.
    bool in_seen = false;
    bool out_seen = false;
    bool cleared = false;
    uint32_t after = 0;
    uint32_t after_back = 0;
    uint8_t buf[64];
    (void)pump_until(
        [&] {
            in_seen = in_seen || Device::halted(usb_ep_in(ep_in));
            out_seen = out_seen || Device::halted(usb_ep_out(ep_out));
            if (in_seen && out_seen && !cleared && !Device::halted(usb_ep_in(ep_in)) &&
                !Device::halted(usb_ep_out(ep_out))) {
                cleared = true;
            }
            uint32_t n = 0;
            while (n < sizeof buf) {
                const std::optional<uint8_t> b = CdcPort::read_byte();
                if (!b) {
                    break;
                }
                buf[n++] = *b;
            }
            if (n != 0u) {
                const uint32_t back = write_all(buf, n, 1'000'000u);
                if (cleared) {
                    after += n;
                    after_back += back;
                }
            }
            return cleared && after >= 64u;
        },
        15'000'000u);
    const bool released = !Device::halted(usb_ep_in(ep_in)) && !Device::halted(usb_ep_out(ep_out));
    const UsbDeviceTallies t1 = Device::tallies();
    print(console, "  halts seen IN ", in_seen, " OUT ", out_seen, ", cleared ", cleared, "; setups +",
          since(t1.setups, t0.setups), ", stalls +", since(t1.stalls, t0.stalls), "; the bulk OUT's credits ",
          UsbBlock::out_armed(ep_out), "; after the clear ", after, " bytes came, ", after_back, " went back", crlf);
    bench.verdict("the host's halts reached both bulk directions and its clears released them, the bulk OUT armed "
                  "again with its credits",
                  in_seen && out_seen && released && UsbBlock::out_armed(ep_out) != 0u);
    bench.verdict("after the clear the host's packet comes in and goes back whole (the host judges its bytes)",
                  cleared && after >= 64u && after_back == after);
}

#if !defined(VX03_USB_SUITE_USBFS)
// =============================================================================
// d - the packet-memory overflow, and the sleep that fills it (host-assisted)
// =============================================================================
void td_overflow() {
    if (!require_configured() || !quiet_port("before the pour")) {
        return;
    }
    const UsbdTallies b0 = UsbBlock::tallies();
    pump_us(200'000u);
    const UsbdTallies b1 = UsbBlock::tallies();
    print(console, "  a healthy 200 ms: overruns +", since(b1.overruns, b0.overruns), ", repairs +",
          since(b1.rx_repairs, b0.rx_repairs), ", dropped +", since(b1.rx_dropped, b0.rx_dropped), ", bus errors +",
          since(b1.errors, b0.errors), crlf);
    bench.verdict("with the core awake nothing overflows", since(b1.overruns, b0.overruns) == 0u);
    cue("m", "to stage one (it pours numbered words for twenty seconds; this letter sleeps the core under it)");
    const bool started = pump_until([] { return CdcPort::rx_pending() != 0u; }, 5'000'000u).has_value();
    // A bare wfi - the instruction the platform's idle() does not take while
    // the controller holds its bus-master count - between the tick's wakes,
    // for half a second, the port's reader left alone meanwhile.
    (void)wait_ticks<P>(
        [] {
            __asm__ volatile("wfi");
            pump();   // the kernel turned at every wake: the device's answers keep their bound
            return false;
        },
        500u);
    const UsbdTallies b2 = UsbBlock::tallies();
    const uint16_t count_rx = UsbBlock::count_rx(ep_out);
    // What the ring held at the wake: bytes that came before or during the
    // sleep. Only bytes beyond them came after it, through the repaired
    // endpoint, while the host still pours (twenty seconds).
    const uint32_t held = CdcPort::rx_pending();
    // Then awake, the port drained for two seconds: the repair brings it back.
    // Every word is judged. The host's m mode pours NUMBERED words: 32-bit
    // little-endian, 0, 1, 2, ..., written in blocks of 4096 bytes - whole
    // 64-byte packets, so every packet carries 16 whole words, a packet
    // starts on a word that is a multiple of 16, and a lost or repeated
    // packet moves the count by a multiple of 16 (cdc-acm cuts a write into
    // transfers of whole packets: its write buffer is twenty of them). No
    // wrap inside a run: the bus carries 19 full-speed bulk packets a frame
    // at most, 24.3 MB in the pour's twenty seconds, 6.1 million words,
    // against 2^32. Against `next`, the word the stream owes:
    //  - a word BEHIND it repeats or goes back: a packet handed on twice, or
    //    what a buffer held before - the lie the repair must never let
    //    through. Failed, exact;
    //  - after a gap the port reported, the next word is a packet's first,
    //    anywhere ahead: the gap skips everything queued, and the run before
    //    it may end mid-packet at the ring's end (util/ring.hpp), so `next`
    //    may stand inside a packet and a word inside one cut. Anything else
    //    there - a word inside a packet, or one behind - fails, exact;
    //  - a jump ahead by whole packets with no gap reported is the host's
    //    output the port never got (measured: some 7,400 packets a run, the
    //    whole sleep's pour, one overflow a packet, in one to thirteen pieces -
    //    the core wakes at every tick in the wfi loop and pumps, so a few
    //    packets are stored between the lost stretches - all inside the
    //    bytes the ring held at the wake or at their end,
    //    docs/ch32vx03/usb.md). Judged as the awake path must guarantee:
    //    every such jump lies at or before the first byte after the bytes
    //    held at the wake; one in the bytes drained after it is a silent
    //    drop while awake, and fails. Counted, the first and the last
    //    printed;
    //  - a jump that is not whole packets with no gap: the words lost their
    //    alignment, failed, exact.
    uint32_t drained = 0;
    uint32_t words = 0;
    uint32_t stale = 0;
    uint32_t ragged = 0;
    uint32_t gaps = 0;
    uint32_t losses = 0;
    uint32_t lost_packets = 0;
    uint32_t first_loss_at = 0;
    uint32_t last_loss_at = 0;
    uint32_t first_loss_packets = 0;
    uint32_t first_stale_at = 0;
    uint32_t stale_expected = 0;
    uint32_t stale_seen = 0;
    uint32_t next = 0;   // the host's first word
    bool gap_open = false;
    uint32_t partial = 0;   // the bytes of the word being gathered, 0..3
    uint32_t gathered = 0;
    pump_window_ms(2'000u, [&] {
        const RxRun run = CdcPort::read_span();
        if (run.after_gap) {
            gap_open = true;
            ++gaps;
            partial = 0;   // a word the gap cut: what follows starts a packet
            gathered = 0;
        }
        for (uint32_t i = 0; i < run.bytes.size(); ++i) {
            gathered |= static_cast<uint32_t>(run.bytes[i]) << (8u * partial);
            if (++partial < 4u) {
                continue;
            }
            const uint32_t w = gathered;
            partial = 0;
            gathered = 0;
            ++words;
            const uint32_t at = drained + i - 3u;   // the word's first byte in the drain
            if (w < next || (gap_open && (w % 16u) != 0u)) {
                if (stale == 0u && w < next) {
                    first_stale_at = at;
                    stale_expected = next;
                    stale_seen = w;
                }
                if (w < next) {
                    ++stale;
                } else {
                    ++ragged;
                }
            } else if (w != next && !gap_open) {
                if (((w - next) % 16u) != 0u) {
                    ++ragged;
                } else {
                    if (losses == 0u) {
                        first_loss_at = at;
                        first_loss_packets = (w - next) / 16u;
                    }
                    ++losses;
                    last_loss_at = at;
                    lost_packets += (w - next) / 16u;
                }
            }
            gap_open = false;
            next = w + 1u;
        }
        drained += static_cast<uint32_t>(run.bytes.size());
        (void)CdcPort::consume(static_cast<uint32_t>(run.bytes.size()));
    });
    // The buffer table against the driver's image, the vector held off: it
    // writes the table and the image together (UsbBlock::table_intact()).
    bool intact = false;
    {
        UsbBlock::LineGuard line;
        intact = UsbBlock::table_intact();
    }
    const UsbdTallies b3 = UsbBlock::tallies();
    print(console, "  under the bare wfi: overruns +", since(b2.overruns, b1.overruns), ", the bulk OUT's COUNT_RX ",
          hex(count_rx), "; awake again: ", held, " bytes held at the wake, ", drained,
          " drained, size repairs +", since(b3.rx_repairs, b1.rx_repairs),
          ", receptions dropped +", since(b3.rx_dropped, b1.rx_dropped), crlf);
    print(console, "  the numbered words: ", words, " judged across ", gaps, " reported gaps; repeated or behind ",
          stale, ", out of step ", ragged, "; never got, no gap seen: ", losses, " times, ", lost_packets,
          " packets", crlf);
    if (losses != 0u) {
        print(console, "  the first loss at byte ", first_loss_at, " of the drain (", held, " held at the wake): ",
              first_loss_packets, " packets; ", losses, " jumps, the last at byte ", last_loss_at, crlf);
    }
    if (stale != 0u) {
        print(console, "  the first word behind at byte ", first_stale_at, ": ", hex(stale_expected), " owed, ",
              hex(stale_seen), " seen", crlf);
    }
    // The damage is rare - on the bench once in twelve and once in twenty
    // runs of this letter, some 7,500 overflows a run - so the run prints
    // what it saw beside the overflows it saw it in.
    print(console, "  the buffer table: found damaged and restored +", since(b3.table_repairs, b1.table_repairs),
          " in ", since(b3.overruns, b1.overruns), " overruns, transmitters left unverified +",
          since(b3.in_unvouched, b1.in_unvouched), "; it reads ", intact ? "as laid out" : "not as laid out",
          crlf);
    bench.verdict("the host poured (its first bytes within five seconds)", started);
    bench.verdict("with the core in a bare wfi the controller cannot reach its packet memory: overruns counted",
                  since(b2.overruns, b1.overruns) != 0u);
    bench.verdict("awake again, the buffer table reads as the driver laid it out: every address, transmit count "
                  "and receive size against the driver's image",
                  intact);
    bench.verdict("awake again, the port carries bytes again: more drained than the ring held at the wake",
                  drained > held);
    // Exact, no tolerance (the comment above the drain): a stale or repeated
    // packet always fails; a loss by the silicon is printed, not failed.
    bench.verdict("no word drained repeats or goes back - no packet handed on twice, none stale (exact)",
                  stale == 0u && words != 0u);
    bench.verdict("every jump in the words is whole packets, and after a reported gap the next word starts a packet "
                  "(exact)",
                  ragged == 0u);
    // What the awake path must guarantee: every jump with no gap at or before
    // the first byte after those held at the wake, none in what came after
    // it (a silent drop while awake). Exact.
    bench.verdict("what the port never got came during the sleep alone - every jump with no gap at or before the "
                  "first byte after those held at the wake (exact)",
                  losses == 0u || last_loss_at <= held);
    (void)port_quiet();
}

// =============================================================================
// k - the buffer table damaged by hand, one detector at a time (host-assisted)
// =============================================================================
// Three faults staged one after the other, each met by the traffic that
// finds it with one detector alone - so the check, the drops, endpoint
// zero's stall and hold, and both entries' checks run on every run:
//  1. endpoint zero's ADDR0_RX: the host's GET_STATUS lands elsewhere and
//     its own entry's check finds it; while the hold stands the suite's
//     stall_control() answers `overtaken`; the host's next GET_STATUS is
//     served and ends the hold;
//  2. the bulk OUT's ADDRn_RX: the host's first chunk is dropped by the
//     mark phase 1's check left (no damage counted), then - the fault
//     written and the host cued by a line - its second chunk lands
//     elsewhere and its own entry's check finds it (one damage counted with
//     it, no overflow, no submit in between: no other detector ran);
//  3. the bulk IN's ADDRn_TX: the device's line meets submit_in()'s check,
//     which repairs the entry first, so the line goes from its own buffer.
// Then the host takes the marks the last check left (a sacrificial chunk
// and a request that must stall), and the echo. What this letter does not
// stage: the walk an overflow runs over a damaged table (an overflow needs
// a block starved of its packet memory, letter d's bare wfi, whose timing
// no letter controls) and the bus reset's compare (a bus reset landing
// while a setup packet stands in a damaged buffer is a race of
// microseconds no host program can aim at).
constexpr char k_ready[] = "brio k: the bulk OUT is damaged\r\n";
constexpr char k_line[] = "brio k: the bulk IN from its own buffer\r\n";

/// One halfword of the buffer table written wrong, the vector held off: the
/// halfword it replaced, to put back.
std::optional<uint16_t> k_spoil(uint16_t offset, uint16_t value) {
    UsbBlock::LineGuard line;
    return UsbBlock::inject_table_fault(offset, value);
}
/// The halfword put back, whatever the driver did since: what it replaced
/// was the image's value, which a repair writes too.
void k_put_back(uint16_t offset, std::optional<uint16_t> was) {
    if (was) {
        UsbBlock::LineGuard line;
        (void)UsbBlock::inject_table_fault(offset, *was);
    }
}
/// Wait for `done` with the port's runs read and released, so a gap is
/// seen and the port arms again.
template <typename F>
bool k_until(F done, uint32_t budget_us) {
    return pump_until(
               [&done] {
                   const RxRun run = CdcPort::read_span();
                   (void)CdcPort::consume(static_cast<uint32_t>(run.bytes.size()));
                   return done();
               },
               budget_us)
        .has_value();
}

void tk_table_damage() {
    if (!require_configured() || !quiet_port("before the damage")) {
        return;
    }
    // WHERE THE DAMAGED ADDRESSES POINT: one place, the first byte past the
    // layout, buffer_used() - the table (0..63), endpoint zero's two buffers
    // (64..191), then the claims in order, the notification IN's 8 bytes,
    // the bulk OUT's 64 and the bulk IN's 64. From there to the driver's own
    // budget (pma_budget, the template parameter: 512 here, the suite having
    // no CAN, RM 21.2.2 (4)'s note; 384 for a Usbd<> that leaves the CAN its
    // filter table) no buffer lies, so a packet the block writes there harms
    // nothing in use. One fault stands at a time, so the three share it. The
    // largest staged write is the bulk OUT's 64-byte buffer (the host's
    // chunk is 16 bytes, but the block may fill what COUNTn_RX allows), with
    // two bytes more should the block store the CRC behind the data (not
    // established either way): 66 bytes must lie free, or the letter fails
    // here and writes nothing.
    const uint16_t to = UsbBlock::buffer_used();
    const uint16_t room = UsbBlock::buffer_free();
    print(console, "  the faults point at ", to, ", ", room, " bytes free up to the budget of ", UsbBlock::pma_budget,
          crlf);
    if (room < 66u) {
        // A layout that cannot hold a staged packet: no fault is written.
        bench.verdict("66 bytes free past the layout, inside the driver's budget, for every staged packet", false);
        return;
    }
    const uint16_t at_setup = 4u;                                          // ADDR0_RX
    const uint16_t at_out = static_cast<uint16_t>(8u * ep_out + 4u);       // ADDRn_RX of the bulk OUT
    const uint16_t at_in = static_cast<uint16_t>(8u * ep_in);              // ADDRn_TX of the bulk IN

    // ---- 1: endpoint zero's ADDR0_RX --------------------------------------
    const UsbdTallies t0 = UsbBlock::tallies();
    const UsbDeviceTallies d0 = Device::tallies();
    const std::optional<uint16_t> was0 = k_spoil(at_setup, to);
    cue("k", "ADDR0_RX damaged (a request that must stall, the same answered; the bulk OUT; the bulk IN; the echo)");
    const bool found1 =
        was0 && k_until([&t0] { return since(UsbBlock::tallies().table_repairs, t0.table_repairs) != 0u; },
                        15'000'000u);
    bool held = false;
    UsbSubmit tried = UsbSubmit::refused;
    if (found1) {
        UsbBlock::LineGuard line;   // a vector's verb from main: the vector held off
        held = UsbBlock::control_held();
        tried = UsbBlock::stall_control();
    }
    const UsbdTallies t1 = UsbBlock::tallies();
    const uint8_t marks1 = UsbBlock::drop_marks();
    // Phase 2's baselines from here, before the host's next request. THE
    // RACE THEY CLOSE (measured, the driver right): the host opens the port
    // and writes its first chunk the moment its second GET_STATUS is
    // answered, while this letter is still printing phase 1's lines at
    // 115200 baud, and the mark drops that chunk then - so baselines taken
    // after the prints miss its drop, and phase 2 waits for one that came.
    const UsbCdcTallies c2 = CdcPort::tallies();
    const UsbdTallies t2 = t1;
    const bool cleared =
        found1 && k_until([&d0] { return since(Device::tallies().setups, d0.setups) != 0u && !UsbBlock::control_held(); },
                          5'000'000u);
    print(console, "  1: damages +", since(t1.table_repairs, t0.table_repairs), ", drops +",
          since(t1.rx_dropped, t0.rx_dropped), ", held ", held, ", stall_control() ",
          tried == UsbSubmit::overtaken ? "overtaken" : "NOT overtaken", ", the next setup packet ",
          cleared ? "ended the hold" : "did NOT end the hold", crlf);
    bench.verdict("1: the setup packet over the damaged ADDR0_RX found by its own entry's check - one damage, one drop, "
                  "no overflow, no transmitter counted unverified",
                  found1 && since(t1.table_repairs, t0.table_repairs) == 1u && since(t1.rx_dropped, t0.rx_dropped) == 1u &&
                      since(t1.overruns, t0.overruns) == 0u && since(t1.in_unvouched, t0.in_unvouched) == 0u);
    bench.verdict("1: while the hold stands, endpoint zero's hand-over answers overtaken", held &&
                  tried == UsbSubmit::overtaken);
    bench.verdict("1: the next setup packet served ends the hold", cleared);
    print(console, "  1: the marks the check left ", hex(marks1), " (endpoint zero's taken by its own drop)", crlf);

    // ---- 2: the bulk OUT's ADDRn_RX ---------------------------------------
    const bool first_dropped =
        cleared && k_until([&c2] { return since(CdcPort::tallies().lost, c2.lost) != 0u; }, 10'000'000u);
    const UsbdTallies t2a = UsbBlock::tallies();
    const std::optional<uint16_t> was2 = first_dropped ? k_spoil(at_out, to) : std::nullopt;
    const uint32_t ready_sent =
        was2 ? write_all(reinterpret_cast<const uint8_t*>(k_ready), sizeof k_ready - 1u, 1'000'000u) : 0u;
    const bool second_dropped =
        ready_sent == sizeof k_ready - 1u &&
        k_until([&c2] { return since(CdcPort::tallies().lost, c2.lost) >= 2u; }, 10'000'000u);
    const UsbdTallies t2b = UsbBlock::tallies();
    print(console, "  2: the first chunk: damages +", since(t2a.table_repairs, t2.table_repairs), ", drops +",
          since(t2a.rx_dropped, t2.rx_dropped), "; the second: damages +", since(t2b.table_repairs, t2a.table_repairs),
          ", drops +", since(t2b.rx_dropped, t2a.rx_dropped), ", overruns +", since(t2b.overruns, t2a.overruns), crlf);
    bench.verdict("2: the host's first chunk dropped by the mark phase 1's check left, no damage counted",
                  first_dropped && since(t2a.table_repairs, t2.table_repairs) == 0u &&
                      since(t2a.rx_dropped, t2.rx_dropped) == 1u);
    bench.verdict("2: the chunk over the damaged ADDRn_RX found by its own entry's check - one damage counted with its "
                  "drop, no overflow walk, no transmitter counted unverified",
                  second_dropped && since(t2b.table_repairs, t2a.table_repairs) == 1u &&
                      since(t2b.rx_dropped, t2a.rx_dropped) == 1u && since(t2b.overruns, t2a.overruns) == 0u &&
                      since(t2b.in_unvouched, t2a.in_unvouched) == 0u);

    // ---- 3: the bulk IN's ADDRn_TX ----------------------------------------
    const std::optional<uint16_t> was3 = second_dropped ? k_spoil(at_in, to) : std::nullopt;
    const uint32_t line_sent =
        was3 ? write_all(reinterpret_cast<const uint8_t*>(k_line), sizeof k_line - 1u, 1'000'000u) : 0u;
    const bool line_gone = line_sent != 0u && pump_until([] { return CdcPort::tx_idle(); }, 2'000'000u).has_value();
    const UsbdTallies t3 = UsbBlock::tallies();
    print(console, "  3: the line ", line_sent, " of ", sizeof k_line - 1u, " bytes; damages +",
          since(t3.table_repairs, t2b.table_repairs), ", transmitters left unverified +",
          since(t3.in_unvouched, t2b.in_unvouched), crlf);
    bench.verdict("3: the line over the damaged ADDRn_TX met submit_in()'s check - one damage, the transmitter counted "
                  "once unverified (the packet before it went from what the entry read), the line taken whole (the "
                  "host judges its bytes)",
                  line_gone && line_sent == sizeof k_line - 1u && since(t3.table_repairs, t2b.table_repairs) == 1u &&
                      since(t3.in_unvouched, t2b.in_unvouched) == 1u);

    // ---- the marks taken, the echo -----------------------------------------
    uint32_t echoed = 0;
    uint32_t received = 0;
    if (line_gone) {
        uint8_t buf[64];
        pump_window_ms(8'000u, [&] {
            uint32_t n = 0;
            while (n < sizeof buf) {
                const std::optional<uint8_t> b = CdcPort::read_byte();
                if (!b) {
                    break;
                }
                buf[n++] = *b;
            }
            received += n;
            echoed += write_all(buf, n, 1'000'000u);
        });
    }
    const bool flushed = pump_until([] { return CdcPort::tx_idle(); }, 1'000'000u).has_value();
    // Whatever happened, the table as it was: a host that never came leaves
    // no damage to the next letter.
    k_put_back(at_in, was3);
    k_put_back(at_out, was2);
    k_put_back(at_setup, was0);
    bool intact = false;
    {
        UsbBlock::LineGuard line;
        intact = UsbBlock::table_intact();
    }
    const UsbdTallies t4 = UsbBlock::tallies();
    // The drops counted from before the line (phase 3 drops nothing), so a
    // host quick to send its chunk is counted whatever the order.
    print(console, "  the marks: drops +", since(t4.rx_dropped, t2b.rx_dropped), ", damages +",
          since(t4.table_repairs, t3.table_repairs), "; echoed ", echoed, " of ", received, "; the table reads ",
          intact ? "as laid out" : "not as laid out", crlf);
    bench.verdict("the marks phase 3's check left taken by the host's sacrificial chunk and request, no damage more",
                  line_gone && since(t4.rx_dropped, t2b.rx_dropped) == 2u &&
                      since(t4.table_repairs, t3.table_repairs) == 0u);
    bench.verdict("every byte of the echo received went back (the host judges the bytes)",
                  received != 0u && echoed == received && flushed);
    bench.verdict("at the end the buffer table reads as the driver laid it out, endpoint zero not held",
                  intact && !UsbBlock::control_held());
}
#endif

// =============================================================================
// r - the boot cause after a watchdog and after a Standby (by name, two resets)
// =============================================================================
/// The token the letter's two legs carry across their resets, in .noinit:
/// an independent watchdog's reset keeps the SRAM, and the Standby keeps it
/// as far as the retention bits say, both set before it (RM 2.3.4).
struct BootLegToken {
    uint32_t magic;
    uint8_t leg;
    uint16_t pass;
    uint16_t fail;
    uint8_t skipped;
};
constexpr uint32_t boot_leg_magic = 0x5B7562u;
[[gnu::section(".noinit")]] volatile BootLegToken boot_leg;

/// What the device read at this boot, and SBF as main() found it - the
/// gate of the Standby leg (RM 2.4.2: PWR_CSR is unchanged across a
/// Standby's exit, SBF cleared only by CSBF).
bool boot_sbf = false;

/// The Standby's way back: the RTC alarm two seconds out on the board's
/// 32 kHz crystal at 1024 counts a second, the sleep suite's own setting,
/// so the domain this letter leaves is the one that suite programs anyway.
/// Refused - and nothing entered - when the domain is held by another
/// source (RTCSEL is one-way, ch32vx03/rtc.hpp) or the crystal never
/// reports ready.
bool standby_alarm_placed() {
    Pwr::bus_clock(true);
    if (!RtcDomain::open(RtcClockSource::lse, false)) {
        return false;
    }
    RtcDomain::lse_enable(true);
    if (!RtcDomain::lse_wait_ready() || !Rtc::synchronize() ||
        !Rtc::configure(RtcConfig{.prescaler = 31u})) {
        return false;
    }
    (void)Rtc::interrupts(0);
    Rtc::clear(rtc_alrf);
    (void)Exti::clear(Rtc::wake_line);
    if (!Rtc::arm_wake(true) || !Rtc::arm_wake_event(true) || !Rtc::synchronize()) {
        return false;
    }
    return Rtc::alarm(Rtc::count() + 2u * 1024u);
}

void bank_boot_leg(uint8_t leg) {
    boot_leg.magic = boot_leg_magic;
    boot_leg.leg = leg;
    boot_leg.pass = bench.passed();
    boot_leg.fail = bench.failed();
    boot_leg.skipped = bench.skipped();
}

void tr_boot_causes() {
    print(console, "  leg 1: the device off the wire, then the independent watchdog at its shortest setting "
                   "(17..41 ms on the LSI's 25..60 kHz)", crlf);
    (void)detach();
    // RCC_RSTSCKR's flags accumulate until a power reset or RMVF
    // (ch32vx03/reset.hpp): cleared before each leg, so that the next
    // boot's decode reads this leg's reset and not an older one's.
    Reset::clear_flags();
    bank_boot_leg(1);
    bench.deliberate_leg("the independent watchdog's reset");
    (void)brio::console_drain<Ruler, Serial>();
    // The prescaler /4 and a reload of 255: 256 x 4 / 25 kHz = 41 ms at
    // the LSI's slowest (device::lsi_min_hz, the CH32V203 datasheet's table
    // 4-14, 25 to 60 kHz). A
    // second is twenty-four times that: a chip still here after it was not
    // reset by its watchdog.
    (void)Iwdg::arm({.prescaler = IwdgPrescaler::div4, .reload = 255u});
    (void)wait_ticks<P>([] { return false; }, 1'000u);
    boot_leg.magic = 0;
    bench.verdict("the independent watchdog reset the chip within a second", false);
}

void tr_standby_leg() {
    print(console, "  leg 2: the device off the wire, the RTC alarm two seconds out, the SRAM kept, Standby", crlf);
    (void)detach();
    if (!standby_alarm_placed()) {
        boot_leg.magic = 0;
        bench.skip("the RTC on the 32 kHz crystal could not be set up (a domain on another source, or the crystal "
                   "not ready): no Standby entered");
        return;
    }
    Pwr::retain_ram(true);
    Pwr::retain_upper_ram(true);
    Pwr::clear_flags();
    Reset::clear_flags();   // leg 1's IWDGRSTF would otherwise decode this boot as `watchdog`
    bank_boot_leg(2);
    bench.deliberate_leg("a Standby whose wake is a boot");
    (void)brio::console_drain<Ruler, Serial>();
    // The tick would end the instruction before it began (a pending line
    // aborts the entry): paused, as the sleep suite's Standby letters do,
    // and the instruction taken again until the alarm has fired.
    Ticker::pause();
    Pfic::clear_pending(Irq::systick);
    for (uint8_t turns = 0; !Rtc::alarmed() && turns < 6u; ++turns) {
        Pwr::enter(PwrMode::standby);
    }
    (void)Ch32vx03SleepSite<SysClock>::resume_clock();
    Ticker::resume();
    boot_leg.magic = 0;
    bench.verdict("a Standby ended by the RTC alarm comes back through a reset", false);
}

/// The resumed halves. The device read its boot cause and its line before
/// main() reached here (its init()).
void tr_resume() {
    const uint8_t leg = boot_leg.leg;
    bench.resume_letter('r', boot_leg.pass, boot_leg.fail, boot_leg.skipped);
    print(console, "  back after leg ", leg, ": the device's boot cause ", boot_name(Device::boot_cause()),
          ", the line cold ", UsbBlock::cold_line(), ", SBF at the boot ", boot_sbf, crlf);
    if (leg == 1u) {
        bench.verdict("after the independent watchdog's reset the boot cause is `watchdog` (IWDGRSTF, warm) and the "
                      "line is not cold: the first attach waits the minimum detach",
                      Device::boot_cause() == BootCause::watchdog && !UsbBlock::cold_line());
        tr_standby_leg();
        bench.end_letter();   // reached only when the Standby leg did not reset (its verdicts say why)
        return;
    }
    // RM 3.2.1: a Standby's exit is a power reset, PORRSTF with PINRSTF as
    // a power-on leaves them; SBF tells the two apart (ch32vx03/reset.hpp).
    bench.verdict("after a Standby's exit - a power reset that kept the supply - the boot cause is `other`, warm, "
                  "and the line is not cold",
                  Device::boot_cause() == BootCause::other && !UsbBlock::cold_line());
    bench.verdict("the token in .noinit came through the Standby whole (the retention bits kept the SRAM)",
                  boot_leg.magic == boot_leg_magic);
    // Nothing left for the next boot: the flags taken, the retention bits
    // down, the token spent. The domain keeps its RTC, as the sleep suite
    // leaves it.
    Pwr::clear_flags();
    (void)Reset::take_flags();
    Pwr::retain_ram(false);
    Pwr::retain_upper_ram(false);
    boot_leg.magic = 0;
    bench.end_letter();
}

#if defined(VX03_USB_SUITE_USBFS)
#include "test_vx03_usbfs_letters.inc"
#endif

void banner() {
    print(console, crlf, suite_name, " - the ",
          usbfs ? "host/device controller (RM ch. 23)" : "device controller (RM ch. 21)",
          " under the active-object device and its CDC port; the port on the host is the other end; clk=",
          SysClock::hz, " Hz", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }
#if defined(VX03_USB_SUITE_USBFS)
BRIO_CH32_VECTOR(usbfs_handler) {
#else
// The controller's low-priority line, which every event of a
// single-buffered device arrives on (interrupt 36, CAN1's receive FIFO 0
// beside it; this program has no CAN).
BRIO_CH32_VECTOR(usb_lp_can1_rx0_handler) {
#endif
    usb_meter.enter();
    Device::isr_without_edges();
    usb_meter.leave();
}
#if defined(VX03_USB_SUITE_USBFS)
/// The two wake-up vectors (letter s): the driver's line through its body,
/// the other line counted by hand.
BRIO_CH32_VECTOR(usb_wakeup_handler) {
    if constexpr (UsbBlock::wakes_on_line18) {
        (void)UsbBlock::wakeup_isr();
    } else if (brio::Exti::isr(brio::Exti::vector_lines(brio::Irq::usb_wakeup)) != 0u) {
        other_hits = other_hits + 1u;
    }
}
BRIO_CH32_VECTOR(usbfs_wakeup_handler) {
    if constexpr (!UsbBlock::wakes_on_line18) {
        (void)UsbBlock::wakeup_isr();
    } else if (brio::Exti::isr(brio::Exti::vector_lines(brio::Irq::usbfs_wakeup)) != 0u) {
        other_hits = other_hits + 1u;
    }
}
#else
/// The two wake-up vectors (letter s), each line counted by hand; empty in
/// a group image that does not carry letter s, which never enables them.
BRIO_CH32_VECTOR(usb_wakeup_handler) {
    if constexpr (brio::test_letter_carried('s')) {
        if (brio::Exti::isr(brio::Exti::vector_lines(brio::Irq::usb_wakeup)) != 0u) {
            line18_hits = line18_hits + 1u;
        }
    }
}
BRIO_CH32_VECTOR(usbfs_wakeup_handler) {
    if constexpr (brio::test_letter_carried('s')) {
        if (brio::Exti::isr(brio::Exti::vector_lines(brio::Irq::usbfs_wakeup)) != 0u) {
            line20_hits = line20_hits + 1u;
        }
    }
}
#endif

int main() {
    boot_sbf = brio::Pwr::standby_flag();
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();
    Kernel::init_all();

    bench.letter('a', "the device attached, and the host enumerating it", ta_enumerate);
    bench.letter('u', "a re-attach: the minimum detach, and the host's fresh enumeration", tu_reattach);
    bench.letter('o', "print onto the port detached and unread returns at once", to_print);
    bench.letter('c', "endpoint zero's hand-over, timed against the cost model", tc_cost);
    bench.letter('y', "echo for 10 s (host: y)", ty_echo, false);
    bench.letter('j', "halts and clears over a running echo (host: j)", tj_halts, false);
    bench.letter('w', "the line coding and DTR from the host (host: w)", tw_line, false);
    bench.letter('v', "throughput both ways (host: v)", tv_throughput, false);
    bench.letter('s', "the host's suspend and resume (host: s)", ts_suspend, false);
#if defined(VX03_USB_SUITE_USBFS)
    bench.letter('g', "the bulk halt from the host (host: h)", th_halt, false);
    usbfs_letters();
#else
    bench.letter('h', "the bulk halt from the host (host: h)", th_halt, false);
    bench.letter('d', "the packet-memory overflow under a bare wfi (host: m)", td_overflow, false);
    bench.letter('k', "the buffer table damaged by hand, one detector at a time (host: k)", tk_table_damage, false);
#endif

    bench.letter('r', "the boot cause after the independent watchdog and after a Standby (two resets)",
                 tr_boot_causes, false);

    if (serial_ok) {
        brio::print(console, brio::crlf, "boot: clk=", clock_ok ? (suite_hz == 96'000'000 ? "XT96" : "XT48") : "FAILED", " tick=",
                    tick_ok ? "STK" : "FAILED", " usb boot cause=", boot_name(Device::boot_cause()), brio::crlf);
        // Letter r's legs resume on the reset each asked for: the
        // watchdog's keeps the SRAM, so the letter record says the last
        // boot ended with r's declaration (TestBench::resumes()); the
        // Standby's resumes on its token and on SBF. Any other boot drops
        // the token.
        bool resumed = false;
        if (brio::test_letter_carried('r') && boot_leg.magic == boot_leg_magic) {
            if ((boot_leg.leg == 1u && bench.resumes('r')) || (boot_leg.leg == 2u && boot_sbf)) {
                tr_resume();
                resumed = true;
            } else {
                print(console, "  letter r's token dropped: this boot is not the reset its leg asked for", crlf);
                boot_leg.magic = 0;
            }
        }
        if (!resumed) {
            banner();
        }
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
