// test_stm32f4_usb - the reference bench suite for the STM32F4's USB OTG
// controller in device mode (stm32f4/usb.hpp over RM0383 ch. 22) under the
// active-object device (util/usb/usb_device.hpp) and its CDC port
// (util/usb/cdc_port.hpp): the core's bring-up, the FIFO map, the
// enumeration a real host drives, the port as a byte transport that never
// waits on the host, the lifecycle the device owns.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// THE CONSOLE IS THE PROBE'S UART BRIDGE on USART1 (the black pill) or
// the ST-LINK's virtual COM port on USART3 (the 32F469IDISCOVERY); the
// board's own USB connector - the black pill's USB-C, the Discovery's
// micro-AB CN13 - goes to the host, which is the other end of every
// measure: Linux enumerates the device (the pid.codes test identity
// 1209:0001, the serial string the chip's unique ID in hex), binds
// cdc-acm, and the host letters talk to /dev/ttyACM* with pyserial.
//
// THE DEVICE IS AN ACTIVE OBJECT, so the suite runs a kernel: the device
// first in Tenuto's pack, the suite's own Probe (which takes the device's
// replies) after it. The letters are the menu's, run from main(), and
// every wait in them turns the kernel (pump()), and so does the console:
// every line goes through a TurningConsole (util/test_wait.hpp), which
// turns the kernel while the UART's ring is full instead of waiting on the
// wire. The longest a letter goes without turning it is what the device's
// worst answer reads, and judge_worst_answer() derives it.
//
// EVERY LETTER THAT JUDGES THE PORT FIRST TAKES WHAT THE PREVIOUS SESSION
// LEFT - the received bytes and the gap a session boundary marked, the
// reader's duty under RxRun's after_gap - through one helper,
// quiet_port(), whose answer is always a verdict.
//
// THE CONTROLLER'S OWN VERBS from main (letters b and i: the claims and
// the stall bits) are the vector's verbs, called here with the vector held
// off - the core's line disabled at the NVIC by the controller's
// LineGuard, or every interrupt masked while letter b brings the core up
// by hand - so that one context writes the core at a time, as the contract
// wants. A program calls none of them.
//
// THE CLOCK IS NOT THE PART'S CEILING: the controller wants 48 MHz
// exactly on its own domain, which is the main PLL's Q output, and only
// some rates of a ladder divide to it - 96 MHz and not 100 from the
// black pill's 25 MHz crystal, 168 MHz and not 180 from the Discovery's
// 8 MHz one.
//
// What is exercised, letter by letter:
//   a  the core and the enumeration: the device attached (detached first,
//      so the minimum detach is waited and the host sees the restart), the
//      core identified in device mode with the pull-up raised, the FIFO
//      map; then the host's reset, descriptors, address and configuration,
//      the state reaching CONFIGURED with the setups counted, the port's
//      bulk OUT credits programmed as one transfer, the device's worst
//      answer of the session inside USB 2.0's 50 ms and inside the bound
//      this suite's turns allow
//   b  the FIFO budget and the claims that are refused: endpoint zero, a
//      control or isochronous type, a packet past 64, a number past the
//      core's, a direction claimed twice, every IN slice taken and given
//      back, endpoint zero's protocol stall, and a control answer no IN
//      token takes withdrawn as at a bus reset (no run-out) - with the core
//      brought up by hand, the pull-up down, so the board alone controls
//      every endpoint
//   c  the core's state registers: the mode, the enumerated speed, the
//      session, the address the driver keeps because the field does not
//      read back (ES0287 2.12.6), STUPCNT at rest
//   d  the control endpoint's tally: the last setup packet whole, the
//      descriptors' own sizes, the configuration the host chose
//   e  the start-of-frame counter: a frame a millisecond, within the
//      host's and the crystal's tolerance and a frame of quantization
//   f  A RE-ATTACH: a detach and an attach at once - the device waits the
//      minimum detach between the drop and the raise, judged on the cycle
//      counter where the pull-up's bit is read, independently of the
//      device's stamps - the release under the detach timed against 1 ms,
//      no disabling sequence run out, and the host's fresh enumeration with
//      the driver's bulk OUT transfer programmed again, not only the
//      port's credit
//   g  suspend: the bus idle with the device attached (the window between
//      the pull-up rising and the host noticing it) raises the early
//      suspend and the suspend, and the host's reset ends it
//   h  the clock gating of 22.8: the PHY clock stopped while suspended
//      and the port alive afterwards; then the clocks left gated and the
//      device detached, the release's own ungating read in PCGCCTL
//   o  ENDPOINT ZERO'S HAND-OVER against the host's gap: the core brought
//      up by hand with the pull-up down, the empty packet's offer and the
//      corrective SNAK timed, 64 masked runs each, alone and under four
//      copies on DMA2, their slowest sum judged against 2.41 us
//   i  the stall bits and the data toggle: both directions of the bulk
//      pair stalled and read back, cleared with the IN's toggle at DATA0
//      and the OUT's credits and transfer kept
//   n  PRINT NEVER WAITS ON THE HOST: onto the port detached (closed:
//      nothing written, at once), and onto the port configured with no
//      program on the host reading it (what fits written, the rest
//      dropped, at once); what it poured is discarded
//   q  "CONFIGURED" AGAINST THE HOST'S REQUEST: ten attaches through every
//      letter's way back, endpoint zero's status stage read at its answer;
//      five then wait for the host to take it, five leave the bus at once
//      as letter n does; the host's SET_CONFIGURATION must be over at
//      every answer
//
//   y  (HOST-ASSISTED, outside the all-key) ECHO: for ten seconds every
//      byte the host sends comes back; the host end judges it byte-exact
//   j  (host-assisted) HALTS AND CLEARS: for twelve seconds every byte the
//      host sends comes back while the host halts and clears the bulk IN
//      and OUT by control requests, with a packet in flight and a queue
//      behind it, the device writing into one halt and reading into
//      another; the host judges the bytes (none lost, repeated or out of
//      order), the device counts them and the halts it saw
//   w  (host-assisted) THE LINE CODING AND DTR: the values as they
//      stand, ten seconds for the host to change them, the values again
//   v  (host-assisted) THROUGHPUT both ways once the host has opened the
//      port: thirty-two writes of a packet from idle, which take no guard,
//      each timed alone with the controller's line held and the pass its
//      pend raises timed apart by the vector's meter when the line is let
//      go (util/usb/cdc_port_meter.hpp), three seconds of the device
//      pouring, two of the host pouring, the vector's entries and cycles of
//      each phase beside the rates and judged against the packets and the
//      pends (bounds derived beside the verdicts), and the worst answer;
//      then, the host's port closed, the attach's bring-up timed alone - a
//      detach, the minimum detach run out, an attach - against the 25 ms of
//      forced device mode the core's bring-up spins
//   x  (host-assisted) NAK FLOW CONTROL: the device stops reading for
//      two seconds while the host writes a counting pattern, then drains
//      it and checks every byte followed the last - what the host saw as
//      NAKs cost no byte
//   t  (host-assisted) THE ZERO-LENGTH PACKET after a whole number of
//      full packets, judged on the device: seventeen IN completions for
//      sixteen full packets (the host's read is no evidence: it returns at
//      its 1024th byte with or without the empty packet)
//   r  (host-assisted) THE BUS EVENTS UNDER A RUNNING ECHO: the device leaves
//      the bus and rejoins it, then the host resets the bus, sets the
//      configuration again and suspends and resumes the device, each with the
//      bulk pair armed and bytes in flight; the host judges the echo after
//      each event byte for byte, the device the time its release took, the
//      vector's longest entry and its bulk OUT transfer programmed whenever
//      the port holds receptions armed
//   k  (host-assisted) A CONTROL ANSWER THE HOST STOPPED WAITING FOR: the
//      controller's line masked 10 ms in every 20 while the host sends
//      requests with a 2 ms time-out; every answer after a time-out compared
//      byte for byte with the device's answer before it, the device counting
//      the late answers it dropped and those it withdrew at the next SETUP
//
// build: boards = f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>
#include <span>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/shared.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/delay.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/dwt.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/usart.hpp"
#include "stm32f4/usb.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/cdc_port_meter.hpp"
#include "util/usb/usb_device.hpp"

namespace {

using namespace brio;

using P = Stm32f4Platform<>;
#if defined(STM32F469xx)
// 168 MHz from the 8 MHz crystal: the one rate of the F469's ladder whose
// VCO (336 MHz) divides to 48 MHz exactly (Q = 7); 180 MHz would leave the
// controller 45 MHz, and the reserve refuses it.
using SysClock = Clock<ClockSource::pll_hse, 168'000'000, 8'000'000>;
#else
using SysClock = Clock<ClockSource::pll_hse, 96'000'000, 25'000'000>;
#endif
constexpr SysClock clock;
static_assert(SysClock::usb_hz == otg_clock_hz, "this rate must give the controller 48 MHz");

#if defined(STM32F469xx)
constexpr UartPins console_pins{
    .tx = {'B', 10, PinFunction::af7},   // USART3 on the ST-LINK's VCP (UM1932 4.11)
    .rx = {'B', 11, PinFunction::af7},
};
constexpr uint8_t console_instance = 3;
#else
constexpr UartPins console_pins{
    .tx = {'A', 9, PinFunction::af7},
    .rx = {'A', 10, PinFunction::af7},
};
constexpr uint8_t console_instance = 1;
#endif
using Serial = Uart<console_instance, console_pins>;
using Usb = UsbFs;

/// One turn of the kernel's loop (below): what every wait of a letter, and
/// the console while its ring is full, calls.
void pump();

/// The console every line goes through: the UART, the kernel turned while
/// its ring is full (util/test_wait.hpp, "A console that turns the
/// kernel").
using Console = TurningConsole<Serial, pump>;
constexpr Console console;

/// 20 letters are registered below; main() keeps every registration's
/// answer and names a refused one on the boot line (the bench fails every
/// all-key run for it as well).
TestBench<Console, 24> bench;

constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000u;

/// The DWT's cycle counter, started in main(). Every span is a difference
/// of two readings converted after the subtraction, exact up to the
/// counter's wrap, 2^32 cycles = 44.7 s at 96 MHz and 25.6 s at 168 MHz;
/// the shared waits (util/test_wait.hpp) take budgets of half that at
/// most, so the windows of ten seconds and more count kernel ticks instead
/// (wait_ticks<P>, 1 ms each).
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// The port's platform, its guard counted while letter v writes
/// (util/usb/cdc_port_meter.hpp): the port takes none on a write, and the
/// count says so. A platform derived from P: the device accepts it as P's.
using CdcPlatform = MeteredGuard<P, Ruler>;
/// The vector's cost, letter v's: one meter around the device's body, the
/// call into the device's pass inside it.
IsrMeter<Ruler> usb_meter;
/// The vector's longest entry in ruler cycles, letter r's: what a bus reset
/// or a SET_CONFIGURATION holds every other interrupt off for. Two ruler
/// reads and a compare in the vector, outside the meter's stamps.
volatile uint32_t usb_longest = 0;

// interface 0, notification IN 1, bulk pair 2; rings of 2048 and 512
using CdcPort = UsbCdcPort<Usb, CdcPlatform, 0, 1, 2, 2048, 512>;
constexpr CdcPort port;
constexpr uint8_t ep_data = 2;

/// The serial-number string, the chip's 96-bit unique ID (RM0383 24.1) in
/// hex, built once at boot.
uint8_t serial_string[2 + 2 * 24];

struct Descriptors {
    static constexpr auto device =
        usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + CdcPort::descriptor_bytes, CdcPort::interface_count),
                   CdcPort::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static constexpr auto manufacturer = usb_string_descriptor("brio");
    static constexpr auto product = usb_string_descriptor("test_stm32f4_usb");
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

/// The suite's wrapper of the port, the class the device lists: it counts
/// the IN completions (a load, an add and a store), which is how letter t
/// sees the zero-length packet go.
template <typename K>
struct Counted : K {
    static inline volatile uint32_t in_completions = 0;
    static void in_done(uint8_t number) {
        in_completions = in_completions + 1u;
        K::in_done(number);
    }
};
using Device = UsbControlPlane<Usb, P, SysClock, Descriptors, Counted<CdcPort>>;

/// The suite's own active object: it takes the device's replies, which the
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
using Kernel = Tenuto<P, Device, Probe>;

void pump() {
    (void)TimeEvents<P>::process();
    while (Kernel::step()) {
    }
}

/// A fixed span with the kernel turned throughout (eight seconds at most).
void pump_us(uint32_t us) {
    (void)wait_until<Ruler>(   // the span's end is the time-out: the condition is never true
        [] {
            pump();
            return false;
        },
        us);
}
/// Wait for `done`, the kernel turned; the microseconds it took, nothing on a
/// time-out (eight seconds at most).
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
/// turned, `each` called every turn: what the windows of ten seconds and
/// more use.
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

void build_serial_string() {
    constexpr char digits[] = "0123456789ABCDEF";
    serial_string[0] = sizeof serial_string;
    serial_string[1] = UsbDescriptorType::string;
    for (uint8_t w = 0; w < 3u; ++w) {
        const uint32_t word = reinterpret_cast<const volatile uint32_t*>(UID_BASE)[w];
        for (uint8_t i = 0; i < 8u; ++i) {
            const uint8_t at = static_cast<uint8_t>(2u + 2u * (8u * w + i));
            serial_string[at] = static_cast<uint8_t>(digits[(word >> (28u - 4u * i)) & 0xFu]);
            serial_string[at + 1u] = 0;
        }
    }
}

/// How long the host is given to configure the device: a budget, not a
/// verdict on speed - the pace is the host's (its debounce, its hubs'
/// polling, its retries). Five seconds.
constexpr uint32_t configure_budget_us = 5'000'000u;

/// The minimum detach in kernel ticks, and the one tick of the kernel's
/// minimum-wait rule: the least a raise can follow a drop by.
constexpr uint32_t min_detach_ticks = ticks_from_ms<P>(Usb::min_detach_ms) + 1u;

/// Ask the device for the bus and wait for its answer (the minimum detach
/// and the core's 25 ms of forced device mode included): true when it
/// answered attached.
bool attach(uint32_t budget_us = 1'000'000u) {
    const uint8_t before = Probe::attach_replies;
    (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
    const auto took = pump_until([before] { return Probe::attach_replies != before; }, budget_us);
    return took.has_value() && Probe::last_attach == UsbAttachResult::attached;
}
/// Ask the device to leave the bus and wait for the reply: the microseconds
/// from the post to the reply, nothing on a time-out.
std::optional<uint32_t> detach() {
    const uint8_t before = Probe::detach_replies;
    (void)post<Device>(UsbDetach{reply_to<Probe, UsbDetached>()});
    return pump_until([before] { return Probe::detach_replies != before; }, 100'000u);
}
/// The device attached and configured again: the way back of every letter
/// that took it off the bus.
bool back_on_the_bus() {
    return attach() && pump_until([] { return configured(); }, configure_budget_us).has_value();
}

bool require_configured() {
    if (!configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return false;
    }
    return true;
}

/// The host's port opened: DTR raised by the open (pyserial raises it),
/// waited up to five seconds, then 100 ms for the host's own start. A
/// letter that pours before the open counts the host's start in its window
/// and understates the device.
bool wait_host_open() {
    if (!pump_until([] { return CdcPort::line_state().dtr; }, 5'000'000u)) {
        return false;
    }
    pump_us(100'000u);
    return true;
}

/// The port as a letter must find it (the file header): every received run
/// read and released - a gap among them, the reader's duty under RxRun's
/// after_gap, whose look pends the vector to arm the receptions the gap
/// held back - and the transmit ring waited out, for at most a second, the
/// kernel turned throughout. False when the port did not fall quiet: a host
/// still streaming into it, or one that does not take what a letter left.
bool quiet_port(const char* when) {
    const bool quiet = pump_until(
                           [] {
                               const RxRun run = CdcPort::read_span();
                               (void)CdcPort::consume(static_cast<uint32_t>(run.bytes.size()));
                               return run.bytes.empty() && !run.after_gap && CdcPort::rx_pending() == 0u &&
                                      CdcPort::tx_idle();
                           },
                           1'000'000u)
                           .has_value();
    bench.verdict("the port falls quiet within a second - what the last session left read, its gap taken, the "
                  "transmit ring empty: ",
                  when, quiet);
    return quiet;
}

/// The n bytes at `bytes` into the port, as much as it takes, the kernel
/// turned while it is full, until all are taken or `budget_us` passes: the
/// bytes taken.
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

/// The driver's bulk OUT transfer as the configuration left it. The port
/// arms its credits one call at a time; the driver programs nothing on an
/// idle endpoint until the arming is over and then one transfer for every
/// credit (stm32f4/usb.hpp, the deferred programming), so with no packet
/// received since the configuration the transfer holds exactly the port's
/// credits - a transfer programmed at the arming's first credit would hold
/// one. A packet the host sent since (a modem probe) takes one from the
/// running transfer while the port re-arms its credit for the next, so then
/// only a transfer standing is judged (a zero-length packet would take one
/// and count no byte: no host sends one unasked on a CDC data endpoint).
bool out_programmed_whole(uint32_t received_since_configuration) {
    return received_since_configuration == 0u ? Usb::out_armed(ep_data) == CdcPort::credits
                                              : Usb::out_armed(ep_data) != 0u;
}

/// The device's worst answer of the session (since the last bus reset; the
/// device keeps it alone), judged twice.
///
/// Against USB 2.0 9.2.6.3 and 9.2.6.4: the device stores `ticks`, a
/// difference of two tick readings, so the wait it stands for was under
/// ticks + 1 periods of the 1 ms tick; the host abandons a request without
/// a data stage, and a status stage after the data, after 50 ms, so
/// ticks + 1 <= 50.
///
/// Against what this suite allows. Every wait of a letter turns the kernel
/// each poll; the console turns it while the UART's ring is full. What
/// holds the kernel for longer than a poll: an attach's bring-up (the 25 ms
/// the core's forced device mode asks, inside the device's own dispatch,
/// before the pull-up rises: no request of the session can wait on it),
/// letter b's bring-up with every interrupt masked (the device detached),
/// letter i (the core's line disabled for a few register accesses and a
/// halt's NAK), letter k's masked windows (its session judges no worst
/// answer). Between two turns there remains a print's formatting of one
/// value and its copy of one run into the ring, a letter's arithmetic, one
/// pass of the vector and the UART's and the tick's handlers - tens of
/// microseconds, far under one 1 ms period. A wait under one period reads
/// 0 or 1 as a difference of two tick readings: worst <= 1.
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

/// The core's state at the run-outs of a disabling sequence, printed by
/// letters f and r when one happened: which wait, the endpoint, GINTSTS, the
/// endpoint's control and flag words, DSTS and the receive FIFO's top status
/// word (Usb::release_runouts()).
void print_runouts(const char* which, std::span<const OtgRunOut> list) {
    constexpr const char* waits[] = {"none", "IN NAK (INEPNE)", "IN disable (EPDISD)",
                                     "global OUT NAK (GONAKEFF)", "OUT disable (EPDISD)",
                                     "receive FIFO flush (RXFFLSH)"};
    print(console, "  ", which, " run-outs, in order: ", static_cast<uint32_t>(list.size()), crlf);
    for (const OtgRunOut& r : list) {
        const uint8_t w = static_cast<uint8_t>(r.wait);
        print(console, "    ", w < 6u ? waits[w] : "?", " on endpoint ", r.endpoint, ", GINTSTS ", hex(r.gintsts),
              ", control ", hex(r.ctl), ", flags ", hex(r.flags), ", DSTS ", hex(r.dsts), ", receive FIFO top ",
              hex(r.rx_top), crlf);
    }
}

// =============================================================================
// a - the core, and the host enumerating the device
// =============================================================================
void ta_enumerate() {
    // A re-run detaches first, so the attach below waits the minimum and
    // the host sees the restart.
    (void)detach();
    const UsbDeviceTallies t0 = Device::tallies();
    const uint32_t rx_before = CdcPort::tallies().rx_bytes;
    const uint32_t start = Ruler::now();
    const bool attached = attach();
    const uint32_t attach_us = (Ruler::now() - start) / cycles_per_us;
    print(console, "  attach: ", attached ? "attached" : "NOT attached", " in ", attach_us, " us (boot: ",
          boot_name(Device::boot_cause()), "; the minimum detach and 25 ms of forced device mode are in it); core id ",
          hex(Usb::core_id()), ", device mode=", Usb::in_device_mode(), ", session valid=", Usb::session_valid(),
          ", pulled up=", Usb::pulled_up(), crlf);
    bench.verdict("the device attaches: the core identified in device mode, the session taken as valid (the VBUS pad "
                  "given away), the pull-up raised",
                  attached && Usb::clocked() && Usb::in_device_mode() && Usb::core_id() != 0u && Usb::session_valid() &&
                      Usb::pulled_up());
    print(console, "  FIFO RAM: ", Usb::fifo_words, " words, receive ", Usb::rx_words, ", endpoint zero's transmit ",
          Usb::ep0_tx_words, ", endpoints ", Usb::endpoint_count, ", OUT slots ", Usb::out_slots, crlf);
    bench.verdict("the descriptors: the device's 18 bytes, the configuration's 67 (two interfaces, three endpoints), "
                  "the serial string 50",
                  Descriptors::device.size() == 18u && Descriptors::configuration.size() == 67u &&
                      Descriptors::configuration[4] == 2u && Descriptors::string(3).size() == 50u &&
                      Descriptors::string(4).empty());

    const auto took = pump_until([] { return configured(); }, configure_budget_us);
    const UsbDeviceTallies t1 = Device::tallies();
    print(console, "  the host took ", shown(took), " us to configure: state=", state_name(Device::state().state),
          " address=", Device::address(), " resets=", since(t1.resets, t0.resets), " enumerations=",
          Usb::enumerations(), " setups=", since(t1.setups, t0.setups), " stalls=", since(t1.stalls, t0.stalls),
          " frame=", Usb::frame(), crlf);
    bench.verdict("the host enumerates the device to CONFIGURED within the budget (five seconds)", took.has_value());
    bench.verdict("the host saw the attach as a new device: it reset the bus at least once, the core saw the reset end, "
                  "and a non-zero address was assigned, which the driver keeps",
                  since(t1.resets, t0.resets) >= 1u && Usb::enumerations() >= 1u && Device::address() != 0u &&
                      Usb::address() == Device::address());
    // What the board controls of the host's requests: the device reaches
    // CONFIGURED with a non-zero address only through SET_ADDRESS and
    // SET_CONFIGURATION, its own state machine's two edges - so two setup
    // packets at least. How many more the host sends, and which of them the
    // rules stall, is the host's choice: printed above, not judged.
    bench.verdict("the device counted the setup packets of the two requests that alone take it to CONFIGURED at a "
                  "non-zero address (SET_ADDRESS, SET_CONFIGURATION)",
                  since(t1.setups, t0.setups) >= 2u);
    bench.verdict("after the enumeration the device does not read suspended, and the idle path's look is the "
                  "attached ceiling",
                  !Device::state().suspended && !Usb::suspended() &&
                      Device::sleep_ceiling() == SleepDepth{Usb::attached_ceiling});
    if (!quiet_port("after the enumeration")) {
        return;
    }
    print(console, "  after the class: spoken for ", Usb::fifo_words_used(), " of ", Usb::fifo_words,
          " words; the bulk OUT: the port's credits ", CdcPort::armed(), " of ", CdcPort::credits,
          ", the driver's ", Usb::out_credits(ep_data), ", its transfer programmed for ", Usb::out_armed(ep_data),
          " packets; receive entries ", Usb::rx_entries(), ", FIFO waits ", Usb::fifo_waits(), ", timeouts ",
          Usb::timeouts(), ", mode mismatches ", Usb::mode_mismatches(), crlf);
    // Two IN endpoints (the notification's and the bulk IN), one slice of 16
    // words each (the register's minimum, a 64-byte packet).
    bench.verdict("the port's two IN endpoints took their transmit FIFOs out of the budget, 16 words each",
                  Usb::fifo_words_used() == Usb::rx_words + Usb::ep0_tx_words + 2u * 16u);
    const uint32_t rx_since = CdcPort::tallies().rx_bytes - rx_before;
    bench.verdict("the port is open with every credit armed, the driver's bulk OUT transfer programmed for all of "
                  "them as one (or, after a host packet, standing), and nothing in flight",
                  CdcPort::tx_state() == PortState::open && CdcPort::armed() == CdcPort::credits &&
                      Usb::out_credits(ep_data) == CdcPort::credits && out_programmed_whole(rx_since) &&
                      CdcPort::in_flight() == 0u && CdcPort::tx_idle());
    bench.verdict("no mode mismatch and no control-IN timeout during the enumeration",
                  Usb::mode_mismatches() == 0u && Usb::timeouts() == 0u);
    judge_worst_answer();
}

// =============================================================================
// b - the FIFO budget, and the claims that are refused
// =============================================================================
void tb_budget() {
    // The device off the bus, the core brought up by hand with its line
    // disabled at once, so that no vector runs while the claims below - the
    // vector's verbs - are made from here (the file header). init() spins
    // 25 ms inside the mask: the tick's handler runs late once.
    (void)detach();
    bool up = false;
    {
        InterruptGuard masked;
        up = Usb::init<P>(clock);
        Nvic::disable(Usb::irq_line);
    }
    const uint16_t at_rest = Usb::fifo_words_used();

    const bool zero = !Usb::configure_endpoint(usb_ep_in(0), UsbEndpointType::bulk, 64);
    const bool control = !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::control, 64);
    const bool iso = !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::isochronous, 64);
    const bool wide = !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::bulk, 65);
    const bool empty = !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::bulk, 0);
    const bool past = !Usb::configure_endpoint(usb_ep_in(Usb::endpoint_count), UsbEndpointType::bulk, 64);
    print(console, "  at rest ", at_rest, " words; refusals: endpoint zero=", zero, " control=", control,
          " isochronous=", iso, " 65 bytes=", wide, " 0 bytes=", empty, " past the last endpoint=", past, crlf);
    bench.verdict("a claim on endpoint zero, of a control or isochronous type, of a packet of 0 or past 64 bytes, or "
                  "on an endpoint number this core has not, is refused and spends none of the budget",
                  up && zero && control && iso && wide && empty && past && Usb::fifo_words_used() == at_rest);

    // Every IN endpoint this core has, claimed in turn: each takes its own
    // slice; a second claim of one is refused.
    uint8_t taken = 0;
    for (uint8_t n = 1; n < Usb::endpoint_count; ++n) {
        if (Usb::configure_endpoint(usb_ep_in(n), UsbEndpointType::bulk, 64)) {
            ++taken;
        }
    }
    const bool twice = !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::bulk, 64);
    print(console, "  ", taken, " IN endpoints claimed: ", Usb::fifo_words_used(), " words of ", Usb::fifo_words,
          "; a second claim refused=", twice, crlf);
    bench.verdict("each IN endpoint takes one packet's worth of words - the register's minimum of 16 - out of the "
                  "budget, and a direction already claimed is refused",
                  taken == Usb::endpoint_count - 1u && Usb::fifo_words_used() == at_rest + 16u * taken && twice);
    // Endpoint zero's protocol stall, as the device's STALL answer makes it,
    // on an endpoint zero the board alone controls: the pull-up is down, so
    // no host sends it anything, and STUPCNT stands at the three init() arms
    // - what the hand-over reads it against (stm32f4/usb.hpp).
    const uint8_t stupcnt = Usb::setup_count();
    const UsbSubmit stall = Usb::stall_control();
    const bool ep0 = Usb::stalled(usb_ep_in(0)) && Usb::stalled(usb_ep_out(0));
    print(console, "  endpoint zero's stall: STUPCNT ", stupcnt, ", answer ", static_cast<uint8_t>(stall),
          ", both directions stalled=", ep0, crlf);
    bench.verdict("with STUPCNT at three (no setup packet standing), endpoint zero takes the protocol stall on both "
                  "directions and the hand-over answers offered",
                  stupcnt == 3u && stall == UsbSubmit::offered && ep0);
    // A control answer no IN token will ever take, withdrawn as at a bus
    // reset: the pull-up is down, so no host sends a token and the core set
    // no NAK - the case where a withdraw that waited for INEPNE would spin
    // its bound out. The transfer-stop form (EPDIS, EPDISD) needs none.
    // THE BOUND, DERIVED: the disable is the core's own reaction with no
    // transaction on the wire, then a FIFO flush (eight PHY clocks) - some
    // register accesses, microseconds; a wait that ran its bound out spins
    // 200 000 polls of at least 4 cycles, 8.3 ms at 96 MHz, 4.8 ms at 168.
    // 100 us lies between.
    static constexpr uint8_t answer[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    const UsbSubmit offer = Usb::submit_in(0, std::span<const uint8_t>(answer, sizeof answer));
    const bool enabled = (Usb::in_ep(0).DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0u;
    const uint32_t runouts0 = Usb::disable_runouts();
    const uint32_t stale0 = Usb::stale_answers();
    const uint32_t t_withdraw = Ruler::now();
    Usb::withdraw_control();
    const uint32_t withdraw_us = (Ruler::now() - t_withdraw) / cycles_per_us;
    const bool disabled = (Usb::in_ep(0).DIEPCTL & USB_OTG_DIEPCTL_EPENA) == 0u;
    print(console, "  an untaken control answer (offer ", static_cast<uint8_t>(offer), ", enabled=", enabled,
          ") withdrawn in ", withdraw_us, " us: disabled=", disabled, ", run-outs +",
          Usb::disable_runouts() - runouts0, ", withdrawn +", Usb::stale_answers() - stale0, crlf);
    bench.verdict("a control answer no token takes is withdrawn as at a bus reset: IN endpoint zero disabled within "
                  "100 us, no wait run out, the withdrawal counted",
                  offer == UsbSubmit::offered && enabled && disabled && withdraw_us < 100u &&
                      Usb::disable_runouts() == runouts0 && Usb::stale_answers() == stale0 + 1u);
    Usb::deconfigure_endpoints();
    bench.verdict("deconfigure_endpoints gives every slice back", Usb::fifo_words_used() == at_rest);
    Usb::release<P>();

    const bool back = back_on_the_bus();
    bench.verdict("the device attaches and the host configures it again after the poking", back);
}

// =============================================================================
// o - endpoint zero's hand-over, timed against the host's gap
// =============================================================================
//
// docs/stm32f4/usb.md's OFFER'S WINDOW: a setup packet landing between the
// hand-over's first STUPCNT read and its CNAK store has its NAK cleared by
// that store until the corrective SNAK, and the host's next token comes no
// sooner than 29 bit times after the setup packet's handshake, 2.41 us
// (usb_host_gap_ns). The window is closed when the path from the first read
// to the corrective store is shorter than that. That path is submit_in(0)'s
// - the first read, the transfer-size store, the control register's read and
// store, the second read - and then the corrective SNAK, a read and a store of
// the same register; the push of the packet's bytes lies after the second
// read and is outside it. The corrective store is timed as the letter's own
// copy of the driver's (a read-modify-write of DIEPCTL0 setting SNAK): the
// driver has no verb that makes it alone. The letter times both where the board alone controls
// endpoint zero (letter b's way: the device detached, the core brought up by
// hand with its line disabled and the pull-up down, so no host sends a token):
// submit_in(0) of the empty packet, whose path is the window's own with no
// push, and an SNAK store on DIEPCTL0 as the corrective step does it - each
// with every interrupt masked, 64 runs, the counter's two reads subtracted
// (the fewest of 64 empty runs), alone and under four copies on DMA2 that
// share the SRAM the stack lives in. The stall's path (stall_control()) is
// timed beside them, printed: the stall's window is the bus's span from the
// SETUP token to STUPCNT's move, 11.7 us, not a path of code.
//
// THE BOUND: the host's 2.41 us, at the suite's clock - the slowest offer
// plus the slowest corrective store, each at its slowest of 64, must fit in
// it, alone and under the copies. Both readings include the call's entry and
// return around the window's own accesses, so the sum over-states the window.

using HandoverCopyA = DmaCopyEngine<2, 0>;
using HandoverCopyB = DmaCopyEngine<2, 1>;
using HandoverCopyC = DmaCopyEngine<2, 4>;
using HandoverCopyD = DmaCopyEngine<2, 6>;
alignas(16) uint32_t handover_src[4][256];
alignas(16) uint32_t handover_dst[4][256];

template <typename E>
void handover_keep(uint8_t i) {
    if (!E::busy()) {
        (void)E::copy(handover_dst[i], handover_src[i], 256u);
    }
}
void handover_load() {
    handover_keep<HandoverCopyA>(0);
    handover_keep<HandoverCopyB>(1);
    handover_keep<HandoverCopyC>(2);
    handover_keep<HandoverCopyD>(3);
}

struct Timed {
    uint32_t fewest = 0xFFFF'FFFFu;
    uint32_t slowest = 0;
};

/// 64 masked runs of `f`, each between two counter reads, `between` run
/// before each one (unmasked).
template <typename F, typename G>
Timed timed64(F f, G between) {
    Timed t{};
    for (uint8_t k = 0; k < 64u; ++k) {
        between();
        uint32_t d = 0;
        {
            InterruptGuard masked;
            const uint32_t t0 = Ruler::now();
            f();
            d = Ruler::now() - t0;
        }
        t.fewest = d < t.fewest ? d : t.fewest;
        t.slowest = d > t.slowest ? d : t.slowest;
    }
    return t;
}

uint32_t ns_of(uint32_t cycles) {
    return static_cast<uint32_t>(static_cast<uint64_t>(cycles) * 1'000'000'000ULL / SysClock::hz);
}

void to_handover() {
    (void)detach();
    bool up = false;
    {
        InterruptGuard masked;
        up = Usb::init<P>(clock);
        Nvic::disable(Usb::irq_line);
    }
    const bool alone = up && !Usb::pulled_up();
    const auto nothing = [] {};
    const Timed empty = timed64([] {}, nothing);
    // Every offer must take the window's whole path: answered `offered`,
    // counted (a refusal or an `overtaken` at the first read would time a
    // shorter path).
    static uint8_t offered = 0;
    static UsbSubmit last_answer = UsbSubmit::refused;
    offered = 0;
    // The answer is kept in the timed span, counted outside it (the next
    // run's `between`, and once after the last).
    const auto offer_once = [] { last_answer = Usb::submit_in(0, {}); };
    const auto count_answer = [] {
        if (last_answer == UsbSubmit::offered) {
            offered = static_cast<uint8_t>(offered + 1u);
        }
        last_answer = UsbSubmit::refused;
    };
    const Timed offer = timed64(offer_once, [count_answer] {
        count_answer();
        Usb::withdraw_control();
    });
    count_answer();
    const Timed snak = timed64([] { Usb::in_ep(0).DIEPCTL |= USB_OTG_DIEPCTL_SNAK; }, nothing);
    const Timed stall = timed64([] { (void)Usb::stall_control(); }, nothing);
    Dma<2>::init();
    HandoverCopyA::arm(DmaPriority::very_high);
    HandoverCopyB::arm(DmaPriority::very_high);
    HandoverCopyC::arm(DmaPriority::very_high);
    HandoverCopyD::arm(DmaPriority::very_high);
    const Timed offer_l = timed64(offer_once, [count_answer] {
        count_answer();
        Usb::withdraw_control();
        handover_load();
    });
    count_answer();
    const Timed snak_l = timed64([] { Usb::in_ep(0).DIEPCTL |= USB_OTG_DIEPCTL_SNAK; }, [] { handover_load(); });
    (void)brio::wait_until<Ruler>([] {
        return !HandoverCopyA::busy() && !HandoverCopyB::busy() && !HandoverCopyC::busy() && !HandoverCopyD::busy();
    }, 10'000);
    Usb::withdraw_control();
    Usb::deconfigure_endpoints();
    Usb::release<P>();
    const uint32_t e = empty.fewest;
    const uint32_t window = (offer.slowest - e) + (snak.slowest - e);
    const uint32_t window_l = (offer_l.slowest - e) + (snak_l.slowest - e);
    print(console, "  endpoint zero, the pull-up down (fewest to slowest of 64, cycles at ", SysClock::hz / 1'000'000u,
          " MHz): the empty packet offered ", offer.fewest - e, " to ", offer.slowest - e, ", the corrective SNAK ",
          snak.fewest - e, " to ", snak.slowest - e, ", the stall ", stall.fewest - e, " to ", stall.slowest - e, crlf);
    print(console, "  under four copies: the offer ", offer_l.fewest - e, " to ", offer_l.slowest - e, ", the SNAK ",
          snak_l.fewest - e, " to ", snak_l.slowest - e, crlf);
    print(console, "  the offer's window: ", ns_of(window), " ns alone, ", ns_of(window_l),
          " ns under the copies, against the host's ", usb_host_gap_ns, " ns", crlf);
    const bool back = back_on_the_bus();
    bench.verdict("the core came up by hand with the pull-up down", alone);
    bench.verdict("every one of the 128 timed offers answered offered: each took the window's whole path",
                  offered == 128u);
    bench.verdict("THE OFFER'S WINDOW IS CLOSED AT THIS CLOCK: the slowest offer and the slowest corrective store "
                  "together under the host's 2.41 us, alone and under four copies on DMA2",
                  alone && offered == 128u && ns_of(window) < usb_host_gap_ns && ns_of(window_l) < usb_host_gap_ns);
    bench.verdict("the device attaches and the host configures it again", back);
}

// =============================================================================
// c - the core's state registers
// =============================================================================
void tc_state() {
    if (!require_configured()) {
        return;
    }
    print(console, "  mode=", Usb::in_device_mode() ? "device" : "host", " enumerated speed=", Usb::enumerated_speed(),
          " suspended=", Usb::suspended(), " erratic=", Usb::erratic_error(), " session valid=", Usb::session_valid(),
          " address=", Usb::address(), " (device ", Device::address(), "), STUPCNT ", Usb::setup_count(), crlf);
    bench.verdict("the core is a full-speed device, awake, with no erratic error",
                  Usb::in_device_mode() && Usb::enumerated_speed() == 3u && !Usb::suspended() && !Usb::erratic_error());
    bench.verdict("the VBUS pad is given away, so the core takes a session as valid at all times", Usb::session_valid());
    bench.verdict("the address the driver keeps agrees with the device's - the register's own field is never read, "
                  "because ES0287 2.12.6 says it does not read back",
                  Usb::address() == Device::address() && Usb::address() != 0u);
    // At rest every setup packet has been served and the vector re-armed
    // STUPCNT to three at each (stm32f4/usb.hpp): the reading the hand-overs
    // compare against.
    bench.verdict("STUPCNT reads three at rest: no setup packet stands unserved", Usb::setup_count() == 3u);
    print(console, "  counters: receive entries ", Usb::rx_entries(), ", FIFO waits ", Usb::fifo_waits(), ", stalls ",
          Usb::stalls(), ", timeouts ", Usb::timeouts(), ", setup overruns ", Usb::setup_overruns(),
          ", early suspends ", Usb::early_suspends(), ", sessions ", Usb::sessions(), ", OTG events ",
          Usb::otg_events(), crlf);
    // A setup packet is three receive FIFO words and the setup-done entry
    // one more entry (22.17.6): two entries a setup packet at least.
    bench.verdict("the receive FIFO carried at least two entries per setup packet (its data and its stage-done word)",
                  Usb::rx_entries() >= 2u * Device::tallies().setups.n);
}

// =============================================================================
// d - the control endpoint's tally
// =============================================================================
void td_control() {
    if (!require_configured()) {
        return;
    }
    UsbSetup s{};
    {
        // The setup words are the vector's: read with it held off, so a
        // setup packet cannot land between the two words.
        Usb::LineGuard line;
        s = Usb::setup();
    }
    const UsbDeviceTallies t = Device::tallies();
    print(console, "  the last setup packet: type ", hex(s.request_type), " request ", s.request, " value ",
          hex(s.value), " index ", s.index, " length ", s.length, "; the device: resets ", t.resets.n, " setups ",
          t.setups.n, " stalls ", t.stalls.n, " suspends ", t.suspends.n, " resumes ", t.resumes.n,
          " stale answers ", t.stale_answers.n, crlf);
    // A standard, class or vendor request (bmRequestType bits 6:5 not 3,
    // the reserved type) with a request code a host sends: the eight bytes
    // came out of the receive FIFO as one entry, never two half requests.
    bench.verdict("the last setup packet the core delivered is a whole one: a request type that is not the reserved "
                  "one, a request code below 0x30",
                  t.setups.n > 0u && s.type() != 3u && s.request < 0x30u);
    bench.verdict("the configuration the host chose is the one and only one this device offers",
                  Device::state().state == UsbBusState::configured && Descriptors::configuration[5] == 1u);
    bench.verdict("the device descriptor states one configuration and a 64-byte control endpoint",
                  Descriptors::device[7] == 64u && Descriptors::device[17] == 1u);
}

// =============================================================================
// e - the start-of-frame counter
// =============================================================================
void te_frames() {
    if (!require_configured()) {
        return;
    }
    const uint16_t f0 = Usb::frame();
    const uint32_t t0 = Ruler::now();
    pump_us(100'000);
    const uint32_t span = (Ruler::now() - t0) / cycles_per_us;
    // Eleven bits at full speed: the count passes from 2047 to 0.
    const uint16_t f1 = Usb::frame();
    const uint16_t frames = static_cast<uint16_t>((f1 - f0) & 0x7FFu);
    // THE BOUND, DERIVED. The host starts a frame every 1 ms within 500 ppm
    // (USB 2.0 7.1.12); the ruler counts this chip's crystal, which the
    // device's own 12 Mb/s holds within 2500 ppm (7.1.11). So over the
    // measured span the frames are span / 1000 within 0.3 %, and the two
    // reads of the counter, each anywhere inside its frame, add one frame
    // either way: 98 to 102 over 100 000 us.
    const uint32_t lo = static_cast<uint32_t>((static_cast<uint64_t>(span) * 997u) / 1'000'000u) - 1u;
    const uint32_t hi = static_cast<uint32_t>((static_cast<uint64_t>(span) * 1003u + 999'999u) / 1'000'000u) + 1u;
    print(console, "  ", frames, " frames in ", span, " us (", f0, " -> ", f1, "), ", lo, " to ", hi, " allowed", crlf);
    bench.verdict("the host's start-of-frame counter advances a frame a millisecond, within the two clocks' tolerance "
                  "and a frame of quantization",
                  frames >= lo && frames <= hi);
}

// =============================================================================
// f - a re-attach: the minimum detach, the release, the host's fresh look
// =============================================================================
void tf_reattach() {
    if (!require_configured()) {
        return;
    }
    const UsbDeviceTallies t0 = Device::tallies();
    const uint8_t address = Device::address();
    const uint8_t armed_before = Usb::out_armed(ep_data);
    const uint32_t runouts_before = Usb::disable_runouts();
    // THE GAP, read independently of the device's stamps (the code under
    // test). The drop happens inside the detach's dispatch, before its reply:
    // so it lies before `replied`, the cycle counter read where the reply is
    // seen. The attach's bring-up opens the core's clock, the pull-up's bit
    // then reads 1 (DCTL.SDIS set) until the raise: so the raise lies after
    // `last_low`, the counter read at the last poll that saw it down.
    const auto detach_us = detach();
    const uint32_t replied = Ruler::now();
    const uint32_t rx_before = CdcPort::tallies().rx_bytes;
    const uint8_t attaches = Probe::attach_replies;
    (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
    uint32_t last_low = replied;
    const bool raised = pump_until(
                            [&last_low] {
                                if (Usb::clocked() && Usb::pulled_up()) {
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
    print(console, "  detach (", shown(detach_us), " us from the post to the reply, with ", armed_before,
          " OUT packets armed) then attach at once: the line down for more than ", gap_us,
          " us on the cycle counter (the device's stamps: ", Device::raised_at() - Device::dropped_at(),
          " ticks, the design's least ", min_detach_ticks, ", printed not judged); resets +",
          since(t1.resets, t0.resets), ", address ", address, " -> ", Device::address(), ", configured in ", shown(took),
          " us", crlf);
    bench.verdict("the detach and the attach are each answered", detach_us.has_value() && raised && up);
    // THE BOUND, DERIVED. The device raises when the kernel tick has moved
    // min_detach_ms + 1 ticks past the drop, which takes more than
    // min_detach_ms (100 ms) of real time. The gap read here is short of the
    // real one by the time from the drop to `replied` (the rest of the
    // detach's dispatch - release(), a few microseconds - and the Probe's
    // dispatch of the reply) and by the time from the raise back to the
    // poll before it (one turn of the kernel and the raise's own dispatch),
    // tens of microseconds each, both crystal-timed like the tick: under
    // 1 ms together. So the gap read is above 99 ms.
    bench.verdict("the line stayed down at least the minimum detach (100 ms) less a millisecond of reading: over "
                  "99000 us between the detach's reply and the last poll that saw the pull-up's bit clear",
                  gap_us >= 99'000u);
    // THE BOUND, DERIVED. The detach's dispatch releases the endpoints on the
    // live bus, then drops the pull-up and puts the core in reset
    // (connect(false), release()): each disable waits the core's own
    // reaction, and at most the end of the transaction on the wire, a 64-byte
    // packet and its handshake, about 50 us at 12 Mbit/s - the three IN and
    // three OUT endpoints 0.3 ms; the Probe's dispatch of the reply and the
    // turns around it are microseconds more. A disable that runs its bound
    // out spins flag_spins = 200 000 turns, each at least one AHB register
    // load, a test and a branch (4 cycles at the least): 800 000 cycles,
    // 8.3 ms at 96 MHz, 4.8 ms at 168. 1 ms lies between the two.
    print(console, "  disable run-outs ", runouts_before, " -> ", Usb::disable_runouts(), ", released packets dropped ",
          Usb::released_packets(), crlf);
    if (Usb::disable_runouts() != runouts_before) {
        print_runouts("the last release's", Usb::release_runouts());
    }
    bench.verdict("the detach released the endpoints in under 1 ms and no wait of RM0383 22.17.6's disabling "
                  "sequences ran its bound out (Usb::disable_runouts())",
                  detach_us.has_value() && *detach_us < 1'000u && Usb::disable_runouts() == runouts_before);
    bench.verdict("the host saw the detach: its bus reset counted and a fresh enumeration to CONFIGURED",
                  since(t1.resets, t0.resets) >= 1u && took.has_value());
    if (!quiet_port("after the re-enumeration")) {
        return;
    }
    // The port's armed() is the credit it handed the driver; out_armed() is
    // the transfer the driver actually programmed. An OUT endpoint whose
    // enable never fell takes the credit and programs nothing (rearm_out()
    // refuses while EPENA stands), so the host is NAKed for ever while the
    // port believes it is armed.
    bench.verdict("the port is open again, its credits armed AND the driver's bulk OUT transfer programmed for them "
                  "as one (or, after a host packet, standing)",
                  CdcPort::tx_state() == PortState::open && CdcPort::armed() == CdcPort::credits &&
                      out_programmed_whole(CdcPort::tallies().rx_bytes - rx_before));
}

// =============================================================================
// g - suspend in the window before the host notices the device
// =============================================================================
void tg_suspend() {
    if (!require_configured()) {
        return;
    }
    (void)detach();
    // ATTACHED AND IGNORED: the host takes some hundred milliseconds (its
    // debounce, USB 2.0 7.1.7.3) to notice the pull-up and reset the bus;
    // until it does the lines idle with the device on them, and 3 ms of that
    // raise the early suspend, confirmed 3 ms later by the suspend (22.5.2).
    // The instants are read here: the raise where the pull-up's bit is first
    // seen, the suspend and the wake-up where the device's tallies move.
    const UsbDeviceTallies t0 = Device::tallies();
    const uint32_t early0 = Usb::early_suspends();
    (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
    uint32_t raised_at = 0;
    const bool raised = pump_until(
                            [&raised_at] {
                                if (Usb::clocked() && Usb::pulled_up()) {
                                    raised_at = Ruler::now();
                                    return true;
                                }
                                return false;
                            },
                            1'000'000u)
                            .has_value();
    uint32_t suspended_us = 0;
    uint32_t woke_us = 0;
    bool suspended_flag = false;
    const auto configured_us = pump_until(
        [&] {
            const UsbDeviceTallies t = Device::tallies();
            const uint32_t at = (Ruler::now() - raised_at) / cycles_per_us;
            if (suspended_us == 0u && since(t.suspends, t0.suspends) != 0u) {
                suspended_us = at;
                suspended_flag = Device::state().suspended;
            }
            // The suspend's end as the device reads it: a resume, or - what
            // ends it here - the host's bus reset (util/usb/usb_device.hpp:
            // a bus reset ends a suspend). This core raises no resume at a
            // reset: WKUINT is the resume signalling's (RM0383 22.16.2),
            // and a reset is not one.
            if (suspended_us != 0u && woke_us == 0u && !Device::state().suspended) {
                woke_us = at;
            }
            return configured();
        },
        configure_budget_us);
    const UsbDeviceTallies t1 = Device::tallies();
    print(console, "  attached: the suspend at ", suspended_us, " us after the raise (the device read suspended=",
          suspended_flag, "), its end at ", woke_us, " us, configured ", shown(configured_us),
          " us after it; early suspends +", Usb::early_suspends() - early0, ", suspends ",
          since(t1.suspends, t0.suspends), ", resumes ", since(t1.resumes, t0.resumes), ", resets ",
          since(t1.resets, t0.resets), crlf);
    // THE BOUND, DERIVED. The floor: the early suspend needs 3 ms of idle bus
    // (22.5.2) and the suspend follows it, so no suspend reads under 3 ms
    // after the last activity, the pull-up's rise (read here at the first poll
    // after it, a few microseconds late, which only lengthens the reading).
    // The ceiling: USB 2.0 7.1.7.6 has a device suspended after no more than
    // 10 ms of idle bus. The chapter's 3 + 3 ms lies between; the reading is
    // printed.
    bench.verdict("attached to a bus that is not talking to it, the core reports the early suspend and the suspend "
                  "between 3 and 10 ms after the raise, and the device reads suspended",
                  raised && suspended_us >= 3'000u && suspended_us <= 10'000u && suspended_flag &&
                      Usb::early_suspends() != early0);
    bench.verdict("the host's bus reset ends it before the enumeration ends (a reset counted, the device no longer "
                  "reading suspended), the device configured again, the core awake",
                  woke_us != 0u && since(t1.resets, t0.resets) != 0u && configured_us.has_value() &&
                      !Device::state().suspended && !Usb::suspended());
    (void)quiet_port("after the re-enumeration");
}

// =============================================================================
// h - the clock gating of 22.8
// =============================================================================
void th_gating() {
    if (!require_configured()) {
        return;
    }
    // 22.8 allows the gating while the bus is SUSPENDED, and letter g shows
    // where that state can be had with no host to ask for it: in the window
    // between the pull-up going up and the host noticing it, the device is on
    // an idle bus and the core suspends within milliseconds. The gate goes on
    // there.
    (void)detach();
    const uint8_t before = Probe::attach_replies;
    (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
    (void)pump_until([before] { return Probe::attach_replies != before; }, 1'000'000u);
    // Ten milliseconds of idle bus suspend the core (letter g's ceiling); 100
    // ms is the time-out, and the verdict below judges the state read after.
    (void)pump_until([] { return Usb::suspended(); }, 100'000u);
    const bool suspended = Usb::suspended();
    const bool phy_awake_before = !Usb::phy_suspended();
    Usb::gate_clocks(true);
    const std::optional<uint32_t> asleep = cycles_until<Ruler>([] { return Usb::phy_suspended(); }, 10'000);
    // 0 = never; a PHY that reports at once still reads a microsecond.
    const uint32_t asleep_us = asleep ? *asleep / cycles_per_us + 1u : 0u;
    Usb::gate_clocks(false);
    print(console, "  suspended=", suspended, ", PHY awake before the gate=", phy_awake_before, ", PHY suspended ",
          asleep_us, " us after it (0 = never)", crlf);
    bench.verdict("the PHY clock stopped while the bus is suspended, and the core reports the PHY suspended",
                  suspended && phy_awake_before && asleep_us != 0u);
    pump_us(1'000);
    const bool awake = !Usb::phy_suspended();
    const auto took = pump_until([] { return configured(); }, configure_budget_us);
    print(console, "  ungated: PHY awake=", awake, ", configured in ", shown(took), " us", crlf);
    bench.verdict("the clocks back on and the host enumerates the device through the same window",
                  awake && took.has_value());

    // THE RELEASE'S OWN UNGATING (deconfigure_endpoints(), RM0383 22.8: with
    // the PHY clock stopped and HCLK gated only the register interface runs,
    // so no disable could ever be confirmed). The same window, the clocks
    // gated and LEFT gated, then a detach: PCGCCTL read raw right after it
    // (STOPCLK bit 0, GATECLK bit 1), the run-outs counted before and after.
    // In this window no endpoint but zero is enabled (the host has not
    // configured the device yet), so the release finds nothing to disable:
    // what is judged is that it took the gate down and that the next attach
    // enumerates; the run-out count with endpoints enabled under the gate
    // wants the host's own suspend of a configured device.
    (void)detach();
    const uint8_t before2 = Probe::attach_replies;
    (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
    (void)pump_until([before2] { return Probe::attach_replies != before2; }, 1'000'000u);
    (void)pump_until([] { return Usb::suspended(); }, 100'000u);
    const bool suspended2 = Usb::suspended();
    Usb::gate_clocks(true);
    volatile uint32_t& pcgcctl = *reinterpret_cast<volatile uint32_t*>(USB_OTG_FS_PERIPH_BASE + USB_OTG_PCGCCTL_BASE);
    const uint32_t gated = pcgcctl;
    const uint32_t runouts_before = Usb::disable_runouts();
    const bool left = detach().has_value();
    const uint32_t after_release = pcgcctl;
    const uint32_t runouts_after = Usb::disable_runouts();
    const bool back = back_on_the_bus();
    print(console, "  gated in the window (suspended=", suspended2, "): PCGCCTL ", hex(gated), "; after a detach ",
          hex(after_release), ", disabling run-outs ", runouts_before, " -> ", runouts_after,
          "; the next attach ", back ? "enumerated" : "DID NOT enumerate", crlf);
    constexpr uint32_t gate_bits = USB_OTG_PCGCCTL_STOPCLK | USB_OTG_PCGCCTL_GATECLK;
    bench.verdict("A RELEASE UNGATES: the clocks gated in the window and left so, the detach answered and PCGCCTL "
                  "read with both gate bits clear after it (no endpoint but zero enabled here: the run-out count "
                  "cannot move in this window, and is printed)",
                  suspended2 && (gated & gate_bits) == gate_bits && left && (after_release & gate_bits) == 0u);
    bench.verdict("and the next attach enumerates", back);
    (void)quiet_port("after the re-enumeration");
}

// =============================================================================
// i - the stall bits and the data toggle
// =============================================================================
void ti_stall() {
    if (!require_configured()) {
        return;
    }
    const uint32_t before = Usb::stalls();
    bool in_stalled = false;
    bool out_stalled = false;
    bool cleared = false;
    uint32_t in_ctl = 0;
    uint8_t credits_before = 0;
    uint8_t credits_after = 0;
    uint8_t armed_after = 0;
    {
        // The vector held off: the halt verbs are its own (the file header).
        Usb::LineGuard line;
        credits_before = Usb::out_credits(ep_data);
        Usb::stall(usb_ep_in(ep_data), true);
        Usb::stall(usb_ep_out(ep_data), true);
        in_stalled = Usb::stalled(usb_ep_in(ep_data));
        out_stalled = Usb::stalled(usb_ep_out(ep_data));
        Usb::stall(usb_ep_in(ep_data), false);
        Usb::stall(usb_ep_out(ep_data), false);
        cleared = !Usb::stalled(usb_ep_in(ep_data)) && !Usb::stalled(usb_ep_out(ep_data));
        in_ctl = Usb::in_ep(ep_data).DIEPCTL;
        credits_after = Usb::out_credits(ep_data);
        armed_after = Usb::out_armed(ep_data);
    }
    print(console, "  the bulk pair stalled: IN=", in_stalled, " OUT=", out_stalled, ", counter ", before, " -> ",
          Usb::stalls(), "; cleared=", cleared, ", the IN's DIEPCTL ", hex(in_ctl), "; the OUT's credits ",
          credits_before, " -> ", credits_after, ", its transfer ", armed_after, crlf);
    bench.verdict("a stall stands on both directions of a bulk endpoint and reads back",
                  in_stalled && out_stalled && Usb::stalls() == before + 2u);
    // DIEPCTL.DPID (bit 16) is the data PID of the next packet: DATA0 after
    // the clear's SD0PID (22.16.4).
    bench.verdict("clearing puts both directions back, the IN's data toggle at DATA0, the OUT's credits and its "
                  "programmed transfer kept",
                  cleared && (in_ctl & USB_OTG_DIEPCTL_EONUM_DPID) == 0u && credits_after == credits_before &&
                      armed_after != 0u);
    // The device took no part: the host never saw these halts, and the
    // device's halted() readback is the host's halts alone.
    bench.verdict("the port still answers: open, configured", configured() && CdcPort::tx_state() == PortState::open);
}

// =============================================================================
// n - print never waits on the host
// =============================================================================
void tn_print() {
    // The bound of both verdicts: a print of the 64 characters below that
    // waits on nothing is its formatting and one refused or short write -
    // some 20 cycles a character scanned and a few hundred for the calls,
    // under 2 000 cycles, 21 us at 96 MHz - and an interrupt or two that may
    // land inside (the tick's, the UART's, the USB's: a few microseconds
    // each). 200 us is several times that, and five times shorter than the
    // shortest wait a host can impose (one 1 ms frame).
    static constexpr char text[] = "0123456789012345678901234567890123456789012345678901234567890123";
    const bool was_up = configured();
    (void)detach();
    uint32_t t0 = Ruler::now();
    const PrintOutcome closed = print(port, text);
    const uint32_t closed_us = (Ruler::now() - t0) / cycles_per_us;
    print(console, "  detached: print wrote ", closed.written, ", dropped ", closed.dropped, " in ", closed_us,
          " us, state ", static_cast<uint8_t>(closed.state), crlf);
    bench.verdict("onto the port detached, print answers closed with nothing written, within 200 us",
                  closed.state == PortState::closed && closed.written == 0u && closed.dropped == 64u &&
                      closed_us <= 200u);
    if (!back_on_the_bus()) {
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
    // the packet already in flight - held by the controller until a host
    // reads it - dropped by a detach, the session boundary's one loss.
    CdcPort::discard();
    const bool down = detach().has_value();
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
// q - "configured" against the host's SET_CONFIGURATION
// =============================================================================

/// The status stage endpoint zero offers on IN: the endpoint enabled
/// (DIEPCTL0.EPENA, which the core clears when the host takes the packet,
/// 22.16.4) for one packet of zero bytes (DIEPTSIZ0: PKTCNT 1, XFRSIZ 0).
bool ep0_status_offered() {
    const uint32_t ctl = Usb::in_ep(0).DIEPCTL;
    const uint32_t size = Usb::in_ep(0).DIEPTSIZ;
    return (ctl & USB_OTG_DIEPCTL_EPENA) != 0u && (size & USB_OTG_DIEPTSIZ_XFRSIZ) == 0u &&
           (size & USB_OTG_DIEPTSIZ_PKTCNT) == (1UL << USB_OTG_DIEPTSIZ_PKTCNT_Pos);
}

/// One attach through every letter's way back, the answer judged: whether
/// SET_CONFIGURATION's status stage was still owed when the device read
/// configured. Owed, unambiguously: endpoint zero offering an empty packet
/// with no setup packet counted since the last poll that read the device
/// unconfigured.
struct ConfigAttach {
    bool back;   ///< configured within the budget
    bool owed;   ///< the status stage still owed at the answer
};
ConfigAttach config_attach() {
    (void)detach();
    ConfigAttach a{};
    if (!attach()) {
        return a;
    }
    uint16_t setups_unconfigured = Device::tallies().setups.n;
    a.back = pump_until(
                 [&setups_unconfigured] {
                     if (configured()) {
                         return true;
                     }
                     setups_unconfigured = Device::tallies().setups.n;
                     return false;
                 },
                 configure_budget_us)
                 .has_value();
    a.owed = a.back && ep0_status_offered() && Device::tallies().setups.n == setups_unconfigured;
    return a;
}

/// back_on_the_bus() returns at configured(): the device's state CONFIGURED
/// and its port open. The device reads CONFIGURED once the host has taken
/// SET_CONFIGURATION's status stage (util/usb/usb_device.hpp), so a letter
/// that leaves the bus at once - letter n's detach, in the all-key's order -
/// leaves after the host's request is over, never inside it. Ten attaches
/// the way back makes them, each answer judged; five then wait for the
/// status stage to be taken where it was owed (at most 50 ms: USB 2.0
/// 9.2.6.4's limit), five leave the bus at once.
void tq_config_window() {
    constexpr uint8_t runs = 5;
    uint8_t owed = 0;
    uint8_t back = 0;
    for (uint8_t i = 0; i < runs; ++i) {
        const ConfigAttach a = config_attach();
        back = static_cast<uint8_t>(back + (a.back ? 1u : 0u));
        owed = static_cast<uint8_t>(owed + (a.owed ? 1u : 0u));
        if (a.owed) {
            (void)pump_until([] { return !ep0_status_offered(); }, 50'000u);
        }
    }
    for (uint8_t i = 0; i < runs; ++i) {
        const ConfigAttach a = config_attach();
        (void)detach();   // letter n's first act
        back = static_cast<uint8_t>(back + (a.back ? 1u : 0u));
        owed = static_cast<uint8_t>(owed + (a.owed ? 1u : 0u));
    }
    print(console, "  ", back, " of ", 2u * runs, " attaches configured, SET_CONFIGURATION's status stage still owed "
          "at the answer in ", owed, crlf);
    bench.verdict("every attach configured within the budget", back == 2u * runs);
    bench.verdict("when the device reads configured, the host's SET_CONFIGURATION is over: its status stage owed in "
                  "none of ten attaches",
                  owed == 0u);
    const bool again = back_on_the_bus();
    pump_us(100'000u);
    bench.verdict("the device attached and configured again", again);
    (void)quiet_port("after the attaches");
}

// =============================================================================
// y - echo (host-assisted)
// =============================================================================
void ty_echo() {
    if (!require_configured() || !quiet_port("before the echo starts")) {
        return;
    }
    print(console, "  echoing every byte for 10 s: send a stream on the port now", crlf);
    const UsbCdcTallies p0 = CdcPort::tallies();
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
          p1.tx_bytes - p0.tx_bytes, "), ring overruns ", since(p1.overruns, p0.overruns), ", FIFO waits ",
          Usb::fifo_waits(), "; interrupts ", usb_meter.count() - in0,
          flushed ? "" : "; the host left the last echo untaken", crlf);
    bench.verdict("every byte received went back, no overrun (the host end judges the bytes)",
                  echoed > 0u && flushed && p1.rx_bytes - p0.rx_bytes == echoed &&
                      p1.tx_bytes - p0.tx_bytes == echoed && since(p1.overruns, p0.overruns) == 0u);
}

// =============================================================================
// j - halts and clears over a running echo (host-assisted)
// =============================================================================
void tj_halts() {
    if (!require_configured() || !quiet_port("before the echo starts")) {
        return;
    }
    print(console, "  echoing for 12 s while the host halts and clears the bulk pair: start the halt script now",
          crlf);
    const UsbCdcTallies p0 = CdcPort::tallies();
    const CdcPortHaltEcho seen = cdc_port_halt_echo<CdcPort, Device, ep_data, ep_data, Ruler>(12, pump);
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
          " dtr=", CdcPort::line_state().dtr, "; 10 s for the host to open the port at another rate and raise DTR",
          crlf);
    pump_window_ms(10'000u, [] {});
    const UsbLineCoding after = CdcPort::line_coding();
    const UsbCdcTallies t1 = CdcPort::tallies();
    const UsbLineState line = CdcPort::line_state();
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
    if (!require_configured() || !quiet_port("before the stream starts")) {
        return;
    }
    print(console, "  device -> host for 3 s, from the port's open: read it now", crlf);
    if (!wait_host_open()) {
        bench.verdict("the host opens the port (DTR) within five seconds", false);
        return;
    }
    uint8_t pattern[64];
    uint8_t next = 0;
    const CdcPortWrites writes =
        cdc_port_write_costs<CdcPort, CdcPlatform, Ruler, Usb::LineGuard>(next, usb_meter, pump);
    print_port_writes(console, writes);
    bench.verdict("every write from idle was taken whole and took no guard: the port's program side never masks "
                  "interrupts",
                  writes.all_taken && writes.writes == 32u && writes.guards == 0u);
    // THE PASS EACH WRITE'S PEND RAISED, judged so that the split figures
    // above stand on passes that ran. `unpassed` must be 0: each write from
    // idle pends (nothing in flight once tx_idle() held), the pend waits
    // behind the LineGuard, and the guard's end takes the vector before the
    // next instruction (the ISER store, a DSB and an ISB: stm32f4/usb.hpp's
    // LineGuard), ahead of the meter's two reads. At most 5 entries beyond
    // one a window: the IN completion of the packet a pass hands over needs
    // that packet on the wire, 64 bytes at 12 Mbit/s, over 42 us, while the
    // window closes the few instructions after the pass, so only an entry the
    // host raises unasked lands in a window: one control transfer, five
    // entries at most (the count over the pour below). And a pass that ran
    // handed the 64 bytes to the controller: sixteen word loads from the ring
    // and sixteen word stores into the FIFO window, a cycle each at the
    // least, so `pass_least` >= 32.
    bench.verdict("every write's pend raised its pass before the window closed, at most 5 entries more, and each "
                  "single pass handed the packet over (32 cycles at least)",
                  writes.writes == 32u && writes.unpassed == 0u && writes.passes <= 32u + 5u &&
                      writes.pass_most != 0u && writes.pass_least >= 32u);

    // THE COUNTING STREAM IS EXACT. The host judges every byte it reads to
    // be its predecessor plus one (mod 256), from the write measure's first
    // packet to the pour's last byte, so the pattern goes on from what each
    // write TOOK and never from what it offered. And the port's own count
    // over the pour is held to the writes': with the port idle at the start
    // and at the end, the two are equal byte for byte.
    const bool idle_before = CdcPort::tx_idle();
    const UsbCdcTallies p0 = CdcPort::tallies();
    const uint32_t waits0 = Usb::fifo_waits();
    const uint32_t empty0 = Usb::in_empty_tokens();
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
    const uint32_t waits = Usb::fifo_waits() - waits0;
    print(console, "  sent ", sent, " bytes in 3 s: ", sent / 3000u, " KB/s, the writes pended the vector ",
          write_pends, " times; completions finding an IN token met an empty FIFO (ITTXFE) ",
          Usb::in_empty_tokens() - empty0, " of ", (sent + 63u) / 64u, " packets, FIFO waits ", waits,
          flushed ? "" : "; the host left the last packet untaken", crlf);
    print_vector_cost(console, sent, in_entries, in_cycles);
    // The floor: 100 KB/s, 300 000 bytes in the 3 s - far under the bus's
    // 1216 KB/s, a figure only a device that stalls fails. The rate itself
    // is printed: under this device it is owed to docs/stm32f4/usb.md.
    bench.verdict("the device pours more than 100 KB/s into the port", sent > 300'000u && flushed);
    print(console, "  the writes took ", poured, " bytes", idle_before ? "" : "; the port was not idle at the start",
          crlf);
    bench.verdict("the counting stream is exact on the device's side: the port handed the controller every byte the "
                  "writes took and no other, the pattern going on from what each write took",
                  idle_before && flushed && sent == poured);
    // THE VECTOR'S COUNT OVER THE POUR, against `in_packets`, (sent + 63) /
    // 64, the fewest packets that carry `sent`.
    //
    // At least one entry a packet: submit_in() programs the bulk IN for one
    // packet a transfer, so each packet ends in its own XFRC, and the port
    // hands the endpoint its next packet only from the completion of the last,
    // after take_events() has cleared that XFRC; the next completion needs
    // that packet on the wire, some 45 us, so no entry sees two completions
    // of it.
    //
    // At most the packets plus every entry a pend can add plus 8, and one
    // for each packet held for FIFO room (its FIFO-empty interrupt, which
    // fifo_waits() counts): a write that published bytes with no packet in
    // flight pended the vector once (`write_pends`); the zero-length packet
    // that closes a pour ending on a full packet (1); a packet and its
    // zero-length one still in flight at the start (2); and one control
    // transfer a host may send unasked, five entries at most under the
    // active-object device (the setup packet, the pend that arms the data
    // stage, the data packet, the pend that offers the status stage and the
    // status stage's completion).
    //
    // `write_pends` is the difference of two readings of a 16-bit tally,
    // true while fewer than 65536 pends fall between them. A write pends only
    // with no packet in flight, and the vector it raises puts the bytes just
    // published in flight, so between two pends a packet completes: pends <=
    // packets + 1; 3 s span at most 3001 frames of at most 19 bulk packets:
    // 57 019 packets, 57 020 pends, under 65 536.
    const uint32_t in_packets = (sent + 63u) / 64u;
    bench.verdict("the vector entered once for each packet poured at least, and at most once more for each pend, "
                  "each packet held for FIFO room and 8 more",
                  flushed && in_packets != 0u && in_entries >= in_packets &&
                      in_entries <= in_packets + write_pends + waits + 8u);

    print(console, "  host -> device: write the port now, the two seconds count from the first byte", crlf);
    const bool started = pump_until([] { return CdcPort::read_byte().has_value(); }, 5'000'000u).has_value();
    // The meter read before the byte count: an entry between the two is
    // counted with no bytes, never bytes with no entry.
    const uint32_t out_entries0 = usb_meter.count();
    const uint32_t out_cycles0 = usb_meter.cycles();
    const UsbCdcTallies q0 = CdcPort::tallies();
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
          since(q1.overruns, q0.overruns), ", the reads pended the vector ", read_pends, " times",
          started ? "" : "; no first byte within 5 s", crlf);
    print_vector_cost(console, got, out_entries, out_cycles);
    bench.verdict("the device takes more than 100 KB/s from the port with no overrun",
                  started && got > 200'000u && since(q1.overruns, q0.overruns) == 0u);
    // THE VECTOR'S COUNT OVER THE DRAIN, against `out_packets`, (got + 63) /
    // 64, the fewest packets that carry `got`.
    //
    // At least one entry for every eight packets: a report carries one data
    // packet, and the device takes up to out_slots (8) reports a pass while
    // the receive FIFO says `more`.
    //
    // At most three times the packets, plus twice each pend a read made
    // when it freed a packet's room behind a credit standing unarmed
    // (`read_pends`: the entry its pend raises, and the one the controller
    // pends when that arming finds the endpoint idle, which programs the
    // transfer for every credit handed over - stm32f4/usb.hpp), plus 9. Each transfer of k packets (one or more) ends in its completion
    // word in the FIFO and the endpoint's XFRC, each of which may take an
    // entry of its own when it lands after the pass that took the packets:
    // k + 2 entries, 3 a packet when every transfer is one packet long. Then
    // the entries in the gap between the two reads at each end, a packet, its
    // completion word and its XFRC at each (6), and one control transfer a
    // host may send unasked (3 of its entries are the vector's own, its two
    // pends counted in neither tally). `read_pends`, a 16-bit tally's
    // difference, is true under 65536: a read pends only while a credit
    // stands unarmed, and the vector it raises arms it, so between two pends
    // a packet completes: pends <= packets + 1, and 2 s carry at most 38 019
    // packets.
    const uint32_t out_packets = (got + 63u) / 64u;
    bench.verdict("the vector entered at least once for every eight packets drained, and at most three times for "
                  "each packet, twice more for each pend and 9 more",
                  started && out_packets != 0u && 8u * out_entries >= out_packets &&
                      out_entries <= 3u * out_packets + 2u * read_pends + 9u);
    judge_worst_answer();

    // THE ATTACH'S BRING-UP, timed alone: what the device's dispatch spends
    // bringing the core up, every other active object waiting with it (the
    // spin is in the dispatch: stm32f4/usb.hpp's init()). The host's out
    // phase is over first - its port closed, DTR down, waited up to five
    // seconds: the host writes for 3 s from its first block and this side
    // counted 2 s of them - so the detach breaks no host write. Then the
    // device detached, the minimum detach let run out with two ticks to
    // spare, and only then an attach timed from its post to its reply: the
    // dispatch brings the core up and raises the pull-up at once, the
    // minimum being over (util/usb/usb_device.hpp's attach_when_due()), and
    // replies in the same dispatch. The floor is derived: init() spins
    // Clock::hz / 40 / 8 + 1 turns of eight NOPs, a cycle each on the
    // Cortex-M4 (DDI 0439 table 3-1), so over Clock::hz / 40 cycles - more
    // than 25 000 us, which the conversion's truncation leaves at 25 000 at
    // the least. The rest of the span (the core's reset and flushes, the
    // FIFO map, the kernel's turn that carries the reply) is printed, not
    // judged.
    const bool closed = pump_until([] { return !CdcPort::line_state().dtr; }, 5'000'000u).has_value();
    const bool down = detach().has_value();
    pump_us((Usb::min_detach_ms + 2u) * 1'000u);
    const uint32_t start = Ruler::now();
    const bool up = attach();
    const uint32_t bring_up_us = (Ruler::now() - start) / cycles_per_us;
    print(console, "  the attach's bring-up, the minimum detach over: ", bring_up_us, " us from the post to the reply ",
          up ? "attached" : "NOT attached", " (the device's stamps: the raise ", Device::raised_at() - Device::dropped_at(),
          " ticks after the drop; the host's port ", closed ? "closed" : "still open", ")", crlf);
    bench.verdict("the attach, the minimum detach over, brought the core up through its 25 ms of forced device mode "
                  "(25 000 us at the least) and raised the pull-up",
                  closed && down && up && bring_up_us >= 25'000u);
    const bool again = pump_until([] { return configured(); }, configure_budget_us).has_value();
    bench.verdict("the device configured again, as the letter found it", again);
    (void)quiet_port("after the timed attach");
}

// =============================================================================
// x - NAK flow control (host-assisted)
// =============================================================================
void tx_nak() {
    if (!require_configured() || !quiet_port("before the pour")) {
        return;
    }
    print(console, "  send a counting pattern (0,1,2,... modulo 256) now: the device reads nothing for 2 s, then "
                   "drains for 8 s",
          crlf);
    // Nothing is read for two seconds: the receive ring fills, the port stops
    // arming the endpoint, the driver programs no transfer, and the host is
    // NAKed - USB's own flow control, which costs no byte.
    const uint32_t rx0 = CdcPort::tallies().rx_bytes;
    pump_us(2'000'000);
    const uint8_t armed = Usb::out_armed(ep_data);
    const uint32_t held = CdcPort::tallies().rx_bytes - rx0;
    print(console, "  after the 2 s pause: ", held, " bytes taken in of a ", CdcPort::rx_capacity(),
          "-byte ring, the endpoint's transfer holds ", armed, " packets armed", crlf);
    const Tally overruns0 = CdcPort::tallies().overruns;
    bool first = true;
    uint8_t expected = 0;
    uint32_t got = 0;
    uint32_t breaks = 0;
    uint32_t gaps = 0;
    uint32_t last_byte = P::now();
    bool stopped = false;
    pump_window_ms(8'000u, [&] {
        if (stopped) {
            return;
        }
        const RxRun run = CdcPort::read_span();
        if (run.after_gap) {
            ++gaps;
        }
        if (run.bytes.empty()) {
            // the host has stopped and the ring is empty: a second with nothing
            stopped = got != 0u && P::now() - last_byte > ticks_from_ms<P>(1'000u);
            return;
        }
        last_byte = P::now();
        for (const uint8_t b : run.bytes) {
            if (first) {
                first = false;
            } else if (b != expected) {
                ++breaks;
            }
            expected = static_cast<uint8_t>(b + 1u);
        }
        got += static_cast<uint32_t>(run.bytes.size());
        (void)CdcPort::consume(static_cast<uint32_t>(run.bytes.size()));
    });
    const uint16_t overruns = since(CdcPort::tallies().overruns, overruns0);
    print(console, "  drained ", got, " bytes, ", breaks, " breaks in the counting pattern, ", gaps,
          " gaps, overruns ", overruns, crlf);
    // The port arms a packet only while a whole packet's room stands behind
    // each armed one, eight at most (util/usb/cdc_port.hpp): the ring stops
    // taking between capacity - 8 x 64 and capacity.
    bench.verdict("with nobody reading, the ring took one ringful (capacity - 512 .. capacity) and the endpoint ran "
                  "out of armed packets - the host saw NAKs from there on",
                  armed == 0u && held >= CdcPort::rx_capacity() - 8u * 64u && held <= CdcPort::rx_capacity());
    bench.verdict("every byte followed the last through the NAK window: a NAK costs no byte, and no gap",
                  got > 0u && breaks == 0u && gaps == 0u && overruns == 0u);
}

// =============================================================================
// t - the zero-length packet that closes a run of full ones (host-assisted)
// =============================================================================
void tt_zlp() {
    if (!require_configured() || !quiet_port("before the run")) {
        return;
    }
    constexpr uint32_t run = 1024;   // sixteen whole packets and not a byte more
    static_assert(run % 64u == 0u, "the point of this letter is a whole number of full packets");
    print(console, "  open the port: ", run, " bytes - a whole number of full packets - go once it is open", crlf);
    const bool open = wait_host_open();
    const uint32_t tx0 = CdcPort::tallies().tx_bytes;
    const uint32_t ins0 = Counted<CdcPort>::in_completions;
    uint8_t buf[64];
    uint8_t next = 0;
    const uint32_t t0 = Ruler::now();
    uint32_t sent = 0;
    while (sent < run) {
        const uint32_t want = run - sent < sizeof buf ? run - sent : sizeof buf;
        for (uint32_t i = 0; i < want; ++i) {
            buf[i] = next++;
        }
        const uint32_t written = write_all(buf, want, 3'000'000u);
        sent += written;
        if (written != want) {
            break;   // the host stopped taking: the count below says so
        }
    }
    const bool idle = pump_until([] { return CdcPort::tx_idle(); }, 1'000'000u).has_value();
    const uint32_t took = (Ruler::now() - t0) / cycles_per_us;
    const uint32_t ins = Counted<CdcPort>::in_completions - ins0;
    print(console, "  sent ", CdcPort::tallies().tx_bytes - tx0, " bytes in ", took, " us, ", ins,
          " IN completions, transmitter idle=", idle, crlf);
    // What discriminates the empty packet is on this side: the port offers
    // it when the sixteenth full packet completes with nothing queued, and
    // its own completion is the seventeenth; without it there would be
    // sixteen. The host's read of 1024 bytes returns at its 1024th byte
    // whether or not an empty packet follows, so the host end only reports.
    bench.verdict("the whole run went out as sixteen full packets and the zero-length packet after them: "
                  "seventeen IN completions, then the transmitter idle",
                  open && CdcPort::tallies().tx_bytes - tx0 == run && ins == run / 64u + 1u && idle);
}

// =============================================================================
// r - the bus events under a running echo (host-assisted)
// =============================================================================
//
// What the host can do to a configured device while bytes are moving, each
// staged once a run with the bulk pair armed and an echo in flight: the
// device leaves the bus and rejoins it (a detach and an attach, the
// endpoints released with receptions armed), the host resets the bus (a
// bus reset, the descriptors, the address and the same configuration again,
// the endpoints released inside the vector), the host sets the
// configuration again (released and claimed again inside the vector), and
// the host suspends the device and resumes it. The host's script judges the
// echo after each event byte for byte; the device judges what only it can
// see: the time its own release took, the longest entry of the vector, and
// whether the driver's bulk OUT transfer is programmed whenever the port
// holds receptions armed.

/// When letter r's device leaves the bus, from the host's first byte, and
/// how long it waits at most for the host's script to end. THE END IS THE
/// HOST'S SIGNAL, not a time: after the resume of its last event the script
/// reopens the port (DTR up), echoes and closes it (DTR down), and that last
/// fall of DTR ends the window. The cap is a time-out for a script that
/// never ends, sized for the turn's 60 s on the letter: a second of
/// quiet_port(), ten for the first byte, 40 s here and five for the way
/// back, 56 s. Counted on the kernel tick's milliseconds, not the ruler.
constexpr uint32_t events_cap_ms = 40'000u;
constexpr uint32_t events_detach_at_ms = 2'000u;

void tr_events() {
    if (!require_configured() || !quiet_port("before the echo starts")) {
        return;
    }
    print(console, "  echoing from the host's first byte until its script ends (40 s at most): the device leaves the "
                   "bus at 2 s, then the host resets it, sets its configuration again and suspends it: start the "
                   "events script now",
          crlf);
    uint8_t buf[64];
    uint32_t have = 0;   // bytes read and not yet written back: buf[done, have)
    uint32_t done = 0;
    // Ten seconds for the host's first byte; a host that never writes fails
    // the verdict below and the letter ends.
    const bool started = pump_until(
                             [&buf] {
                                 const std::optional<uint8_t> b = CdcPort::read_byte();
                                 if (b) {
                                     buf[0] = *b;
                                 }
                                 return b.has_value();
                             },
                             10'000'000u)
                             .has_value();
    if (!started) {
        bench.verdict("the host's first byte within ten seconds", false);
        return;
    }
    have = 1;
    const UsbDeviceTallies t0 = Device::tallies();
    const UsbCdcTallies p0 = CdcPort::tallies();
    const uint32_t runouts0 = Usb::disable_runouts();
    usb_longest = 0;

    // The events the device can count (a bus reset, a resume) and the bytes
    // received since the last of them.
    uint32_t events = 0;
    uint16_t seen_resets = t0.resets.n;
    uint16_t seen_resumes = t0.resumes.n;
    uint32_t rx_at_last_event = p0.rx_bytes;
    // The port's receptions armed while the driver's transfer is not: the
    // longest such stretch, in milliseconds.
    bool unprogrammed = false;
    uint32_t unprogrammed_since = 0;
    uint32_t unprogrammed_longest_ms = 0;
    bool detached = false;
    OtgRunOut detach_runouts[8]{};
    uint8_t detach_runout_n = 0;
    // The script's last event told from the device's side: a suspend counted
    // while the device is configured, then a resume, then DTR up and down.
    uint16_t seen_suspends = t0.suspends.n;
    bool suspended_configured = false;
    bool resumed = false;
    uint16_t resumes_at_suspend = t0.resumes.n;
    bool reopened = false;
    bool host_done = false;
    std::optional<uint32_t> detach_us;
    uint8_t armed_at_detach = 0;
    uint32_t echoed = 0;
    const uint32_t ms0 = Ticker::millis();
    while (!host_done && Ticker::millis() - ms0 < events_cap_ms) {
        pump();
        if (done == have) {
            done = 0;
            have = 0;
            while (have < sizeof buf) {
                const std::optional<uint8_t> b = CdcPort::read_byte();
                if (!b) {
                    break;
                }
                buf[have++] = *b;
            }
        }
        if (done < have) {
            const uint32_t w = CdcPort::write_bulk(std::span<const uint8_t>(buf + done, have - done)).n;
            done += w;
            echoed += w;
        }
        if (!detached && Ticker::millis() - ms0 >= events_detach_at_ms) {
            armed_at_detach = Usb::out_armed(ep_data);
            detach_us = detach();
            // The detach's own run-outs, kept before a later release starts a
            // fresh list.
            for (const OtgRunOut& r : Usb::release_runouts()) {
                if (detach_runout_n < 8u) {
                    detach_runouts[detach_runout_n] = r;
                    detach_runout_n = static_cast<uint8_t>(detach_runout_n + 1u);
                }
            }
            pump_us(500'000u);
            (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
            detached = true;
        }
        const UsbDeviceTallies t = Device::tallies();
        if (t.suspends.n != seen_suspends) {
            seen_suspends = t.suspends.n;
            // The device's state and not configured(): a suspend closes the
            // port (util/usb/cdc_port.hpp), so configured() reads false at
            // the very suspend it would tell; the device stays CONFIGURED
            // through a suspend, and reads it only in a session the host
            // configured - the attach window's suspend at the rejoin, before
            // the configuration, does not count.
            if (Device::state().state == UsbBusState::configured && !suspended_configured) {
                suspended_configured = true;
                resumes_at_suspend = t.resumes.n;
            }
        }
        resumed = resumed || (suspended_configured && t.resumes.n != resumes_at_suspend);
        if (resumed) {
            const bool dtr = CdcPort::line_state().dtr;
            reopened = reopened || dtr;
            host_done = reopened && !dtr;
        }
        if (t.resets.n != seen_resets || t.resumes.n != seen_resumes) {
            events += static_cast<uint16_t>(t.resets.n - seen_resets) + static_cast<uint16_t>(t.resumes.n - seen_resumes);
            seen_resets = t.resets.n;
            seen_resumes = t.resumes.n;
            rx_at_last_event = CdcPort::tallies().rx_bytes;
        }
        const uint32_t now = Ticker::millis();
        const bool gap = configured() && CdcPort::armed() != 0u && Usb::out_armed(ep_data) == 0u;
        if (gap && !unprogrammed) {
            unprogrammed = true;
            unprogrammed_since = now;
        }
        if (unprogrammed) {
            const uint32_t span_ms = now - unprogrammed_since;
            if (span_ms > unprogrammed_longest_ms) {
                unprogrammed_longest_ms = span_ms;
            }
            unprogrammed = gap;
        }
    }
    const UsbDeviceTallies t1 = Device::tallies();
    const UsbCdcTallies p1 = CdcPort::tallies();
    const uint32_t after_last = p1.rx_bytes - rx_at_last_event;
    const uint32_t longest_us = usb_longest / cycles_per_us;
    print(console, "  echoed ", echoed, " of ", p1.rx_bytes - p0.rx_bytes, " bytes received; the detach took ",
          shown(detach_us), " us with ", armed_at_detach, " OUT packets armed; resets +", since(t1.resets, t0.resets),
          ", suspends +", since(t1.suspends, t0.suspends), ", resumes +", since(t1.resumes, t0.resumes),
          ", setups +", since(t1.setups, t0.setups), "; events counted ", events, ", bytes after the last ",
          after_last, crlf);
    print(console, "  the vector's longest entry ", usb_longest, " cycles (", longest_us,
          " us); the longest stretch with the port's receptions armed and the driver's transfer unprogrammed ",
          unprogrammed_longest_ms, " ms; now: the port armed ", CdcPort::armed(), ", the driver's transfer holds ",
          Usb::out_armed(ep_data), " packets; ring overruns +", since(p1.overruns, p0.overruns),
          "; disable run-outs ", runouts0, " -> ", Usb::disable_runouts(), ", released packets dropped ",
          Usb::released_packets(), crlf);
    if (Usb::disable_runouts() != runouts0) {
        print_runouts("the detach's", std::span<const OtgRunOut>(detach_runouts, detach_runout_n));
        print_runouts("the last release's", Usb::release_runouts());
    }
    bench.verdict("the host's script came to its end inside the 40 s cap: the port reopened after the resume and "
                  "closed",
                  host_done);
    bench.verdict("the host's events reached the device: at least two bus resets (the device's own rejoin and the "
                  "host's reset), a suspend and a resume",
                  since(t1.resets, t0.resets) >= 2u && since(t1.suspends, t0.suspends) != 0u &&
                      since(t1.resumes, t0.resumes) != 0u);
    // The bound of letter f, derived there.
    bench.verdict("the detach under the echo released the endpoints in under 1 ms, and no wait of the disabling "
                  "sequences ran its bound out in the window (the bus reset's and the SET_CONFIGURATION's releases "
                  "among them)",
                  detached && detach_us.has_value() && *detach_us < 1'000u && Usb::disable_runouts() == runouts0);
    // THE BOUND, DERIVED. The port's credit is taken and the driver's
    // transfer is unprogrammed, legitimately, only between the pop of the
    // transfer's last packet and the service of its XFRC, which programs the
    // next transfer from the credits - the two are one packet's entries of
    // the vector, microseconds apart. 10 ms is two hundred packet times; an
    // endpoint whose enable never fell stays unprogrammed for the rest of the
    // window. Read on the millisecond tick: a legitimate stretch reads 0 or
    // 1, a stuck one seconds.
    bench.verdict("whenever the port held receptions armed, the driver's bulk OUT transfer was programmed within "
                  "10 ms",
                  unprogrammed_longest_ms < 10u);
    bench.verdict("the device took bytes after the last event it counted", events >= 3u && after_last != 0u);
    // THE BOUND, DERIVED. The slowest thing the vector legitimately waits for
    // at a bus reset or a SET_CONFIGURATION is the release of the endpoints:
    // a transmit FIFO flush (eight PHY clocks, microseconds) and six endpoint
    // disables, each at most the end of a transaction on the wire, about
    // 50 us for a 64-byte packet and its handshake - 0.3 ms in all. A disable
    // that runs its bound out holds the vector 4.8 ms at the least (letter
    // f). 1 ms - a frame - lies between.
    bench.verdict("no entry of the vector held the core for 1 ms or more (a bus reset and a SET_CONFIGURATION "
                  "among them)",
                  longest_us < 1'000u);
    bench.verdict("no byte overran the receive ring", since(p1.overruns, p0.overruns) == 0u);
    const bool back = pump_until([] { return configured(); }, configure_budget_us).has_value() || back_on_the_bus();
    bench.verdict("the port comes back after the events", back);
    (void)quiet_port("after the events");
}

// =============================================================================
// k - a control answer the host stopped waiting for (host-assisted)
// =============================================================================
//
// The host gives up on a control transfer when its time-out passes: it sends
// nothing more for it, and its next request begins with a new SETUP. A
// device that answers late - its vector held off past the host's time-out -
// either finds a newer setup packet when its answer comes (the device drops
// it, a stale answer) or has pushed the answer into endpoint zero's
// transmit FIFO and enabled the endpoint, where no IN token will ever take
// it (the controller withdraws it at the next SETUP). The next request's
// answer must still be its own. This letter masks the controller's line at
// the NVIC 10 ms in every 20 for twelve seconds; the host's script sends
// GET_DESCRIPTOR with a 2 ms time-out until one times out, then reads three
// descriptors with a long time-out and compares each, byte for byte, with
// what the device gave before the first time-out. The device's side is
// that the requests reached it and that the late answers went nowhere.

void tk_late_control() {
    if (!require_configured()) {
        return;
    }
    print(console, "  the controller's line masked 10 ms in every 20 for 12 s: start the late-control script now",
          crlf);
    const UsbDeviceTallies t0 = Device::tallies();
    const uint32_t toc0 = Usb::timeouts();
    const uint32_t withdrawn0 = Usb::stale_answers();
    uint32_t windows = 0;
    pump_window_ms(12'000u, [&windows] {
        {
            Usb::LineGuard line;
            spin_us<Ruler>(10'000u);
        }
        pump_us(10'000u);
        ++windows;
    });
    const UsbDeviceTallies t1 = Device::tallies();
    const uint32_t setups = since(t1.setups, t0.setups);
    const uint32_t dropped = since(t1.stale_answers, t0.stale_answers);
    const uint32_t withdrawn = Usb::stale_answers() - withdrawn0;
    print(console, "  ", windows, " masked windows; setups ", setups, ", control-IN time-outs (TOC) ",
          Usb::timeouts() - toc0, ", late answers dropped by the device ", dropped,
          ", withdrawn from FIFO 0 at the next SETUP ", withdrawn, ", stalls ", since(t1.stalls, t0.stalls), crlf);
    // The host's script sends at least ten rounds of one short request and
    // three long ones: 40 setup packets; 20 is half of that.
    bench.verdict("the host's requests reached the device through the masked windows: at least 20 setup packets "
                  "(the host's script judges the answers)",
                  setups >= 20u);
    // The host's script fails unless three of its requests timed out, and
    // each leaves a late answer the device either drops (a newer setup packet
    // came first) or carries out into FIFO 0 for the next SETUP to find: at
    // least one of the two is the least a passing run shows.
    bench.verdict("the answers the host stopped waiting for went nowhere: dropped by the device or withdrawn from "
                  "FIFO 0 at the next SETUP, one at least",
                  dropped + withdrawn >= 1u);
    const bool back = configured() || back_on_the_bus();
    bench.verdict("the port still answers after the late answers", back);
}

void banner() {
    print(console, crlf,
          "test_stm32f4_usb - the STM32F4 OTG FS core under the active-object device and its CDC port; the port on "
          "the host is the other end; clk=",
          SysClock::hz, " Hz, usb=", SysClock::usb_hz, " Hz", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
#if defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Serial::isr(); }
#else
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void OTG_FS_IRQHandler() {
    const uint32_t t0 = Ruler::now();
    usb_meter.enter();
    Device::isr_without_edges();
    usb_meter.leave();
    const uint32_t d = Ruler::now() - t0;
    if (d > usb_longest) {
        usb_longest = d;
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // every Cortex-M4F here implements CYCCNT (DWT_CTRL.NOCYCCNT reads 0)
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    build_serial_string();
    brio::enable_interrupts();
    Kernel::init_all();

    bool registered = true;
    const auto add = [&registered](char key, const char* title, void (*fn)(), bool in_all = true) {
        registered = bench.letter(key, title, fn, in_all) && registered;
    };
    add('a', "the core, and the host enumerating the device", ta_enumerate);
    add('b', "the FIFO budget and the claims that are refused", tb_budget);
    add('c', "the core's state registers", tc_state);
    add('d', "the control endpoint's tally", td_control);
    add('e', "the start-of-frame counter", te_frames);
    add('f', "a re-attach: the minimum detach, the release, the host's fresh enumeration", tf_reattach);
    add('g', "suspend before the host notices the device", tg_suspend);
    add('h', "the PHY clock gated while suspended", th_gating);
    add('o', "endpoint zero's hand-over timed against the host's gap", to_handover);
    add('i', "the stall bits and the data toggle", ti_stall);
    add('n', "print onto the port detached and unread returns at once", tn_print);
    add('q', "configured against the host's SET_CONFIGURATION", tq_config_window);
    add('y', "echo for 10 s (host-assisted)", ty_echo, false);
    add('j', "halts and clears over a running echo (host-assisted)", tj_halts, false);
    add('w', "the line coding and DTR from the host (host-assisted)", tw_line, false);
    add('v', "throughput both ways (host-assisted)", tv_throughput, false);
    add('x', "NAK flow control (host-assisted)", tx_nak, false);
    add('t', "the zero-length packet closing a full run (host-assisted)", tt_zlp, false);
    add('r', "the bus events under a running echo (host-assisted)", tr_events, false);
    add('k', "a control answer the host stopped waiting for (host-assisted)", tk_late_control, false);

    if (serial_ok) {
        brio::print(console, brio::crlf, "boot: clk=", clock_ok ? "PLL" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", " usb boot cause=", boot_name(Device::boot_cause()),
                    registered ? "" : " A LETTER WAS REFUSED AT REGISTRATION", brio::crlf);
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
