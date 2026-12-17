// test_stm32h5_usb - the reference bench suite for the STM32H5's USB
// full-speed block in device mode (stm32h5/usb.hpp over RM0481 ch. 61)
// with the CRS trimming its HSI48 (stm32h5/crs.hpp, ch. 12), under the
// active-object device (util/usb/usb_device.hpp) and its CDC port
// (util/usb/cdc_port.hpp): the block's bring-up, the endpoint registers,
// the enumeration a real host drives, the port as a byte transport that
// never waits on the host, the lifecycle the device owns.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// THE CONSOLE IS USART1 on PA9/PA10, the WeAct MiniDebug's virtual COM
// port; the board's own USB-C connector (PA11/PA12) goes to the host,
// which is the other end of every measure: Linux enumerates the device
// (the pid.codes test identity 1209:0001, the strings "brio" /
// "test_stm32h5_usb" / the chip's unique ID in hex, so two boards
// enumerated at once are told apart by /dev/serial/by-id), binds
// cdc-acm, and the host letters talk to the port with pyserial as the
// host end. Nothing else is driven: no pad of the pair's wires (PA2..PA8,
// PB6/PB7) is touched.
//
// THE DEVICE IS AN ACTIVE OBJECT, so the suite runs a kernel: the device
// first in Tenuto's pack, letter u's and o's second device after it, the
// suite's own Probe (which takes the devices' replies) last. The letters
// are the menu's, run from main(), and every wait in them turns the kernel
// (pump()), and so does the console: every line goes through a
// TurningConsole (util/test_wait.hpp), which turns the kernel while the
// UART's ring is full instead of waiting on the wire. The longest a letter
// goes without turning it is what the device's worst answer reads, and
// judge_worst_answer() derives it.
//
// EVERY LETTER LEAVES THE PORT AS IT FOUND IT: what it poured it discards
// or drains, and every letter that judges the port first takes what the
// previous session left - the received bytes and the gap a session
// boundary marked, the reader's duty under RxRun's after_gap - through one
// helper, quiet_port(), whose answer is always a verdict.
//
// THE CONTROLLER'S OWN VERBS from main (letters b, g and h: the claims,
// the stall bits, the costs) are the vector's verbs, called here with the
// vector held off - the block's line disabled at the NVIC by the
// controller's LineGuard, or every interrupt masked for a timed run - so
// that one context writes the block at a time, as the contract wants. A
// program calls none of them.
//
// TWO CONTROL PLANES OVER ONE CONTROLLER (letters u and o: the bulk pair on
// one number) are a bench construct: nothing claims the controller for one
// of them, so the suite keeps one detached while the other is attached, and
// gives each its own port types (a port binds the panic drain of the device
// that lists it). They share the controller's drop instant and its cold
// line, so neither raises inside the other's minimum detach.
//
// The CDC port's bulk OUT is endpoint 2 and its bulk IN endpoint 3 (the
// port's `ep_data_in`): distinct numbers are what let the controller
// double-buffer the OUT (a double-buffered register is one-way, and two
// registers must not carry one number, RM0481 61.5.3 and 61.6.7).
//
// THE CLOCK: the board's, 250 MHz from the 8 MHz crystal. The block's
// 48 MHz is the HSI48, trimmed to the host's start-of-frame by the CRS;
// SYSCLK owes it nothing. The ruler is the DWT's cycle counter at 250 MHz
// (the crystal's +-10 ppm); windows of a second and more count kernel
// ticks of 1 ms (wait_ticks), the same crystal. The same suite is built
// twice more with the 48 MHz from a PLL on the crystal and the CRS left
// off: test_stm32h5_usb_pll3 (PLL3's Q, the system clock at 250 MHz) and
// test_stm32h5_usb_pll1 (PLL1's Q beside a system clock of 240 MHz, the
// rate nearest 250 that shares a VCO with 48 MHz: 480 MHz, P / 2, Q / 10).
// Each of them defines USB_SUITE_KERNEL before including this file; on
// them letter d judges the CRS off instead of trimming.
//
// What is exercised, letter by letter:
//   a  the block and the enumeration: the device attached (detached first,
//      so the minimum detach is waited and the host sees the restart), the
//      supply, the 48 MHz and the CRS up, the pull-up raised; then the
//      host's reset, descriptors, address and configuration, the state
//      reaching CONFIGURED with the setups counted, the device not
//      suspended, the bulk OUT double-buffered with its credits, the
//      device's worst answer of the session inside USB 2.0's 50 ms and
//      inside the bound this suite's turns allow
//   b  the registers and the claims that are refused: endpoint zero, a
//      control or isochronous type, a packet past 64, a direction claimed
//      twice, the two directions of a number with two types, a claim past
//      the seven registers after endpoint zero's; a bulk OUT alone
//      double-buffered, its IN twin folding it; endpoint zero's stall on
//      both directions; the deconfiguration disabling every register at
//      once and the next claim waiting out the drain before it clears them
//      - all with the block brought up by hand, the pull-up down, so the
//      board alone controls every endpoint
//   c  the frame counter (a frame a millisecond), FNR's lock, the address
//      and the pull-up read back, no packet-memory overrun over the letter
//      (the bus errors, ISTR.ERR, printed and not judged: the host retries
//      them; both tallies count from the image's start and are never
//      cleared, so every letter judges the difference over its own window)
//   d  THE CRS: every SYNC of a hundred within its tolerance, the trim held
//      four steps off by hand and the error measured there (the trimming
//      step, against DS14258's), then given back to the hardware and the
//      frames it takes to come back
//   e  A RE-ATTACH: a detach and an attach at once - the device waits the
//      minimum detach between the drop and the raise, judged on the
//      cycle counter where the pull-up's bit is read, independently of the
//      device's stamps - and the host's fresh enumeration
//   f  suspend: the bus idle with the device attached (the window between
//      the pull-up rising and the host noticing it) raises SUSP 3 ms on,
//      and the host's reset wakes it and ends the suspend
//   g  the stall bits and the data toggle: both directions of the bulk
//      pair stalled and read back, cleared with the toggles at DATA0 and
//      the double buffer's grant restored
//   h  the cost of the block's accesses: a CHEP read, a packet-memory word
//      read and write, the driver's own 64-byte copy each way, submit_in()
//      whole on a spare endpoint and the port's ring, fewest cycles of 64
//      warm runs; then, the device detached and the block brought up by
//      hand with the pull-up down, endpoint zero's empty packet and stall
//      through the hand-over from SRAM, alone and under letter k's sixteen
//      copies; the slowest run of each copy and each hand-over judged under
//      the driver's cost model for its path (the bound derived from the
//      listing's counts), plus, under the copies, the model's contention
//      term; the hand-over's window at this clock printed, alone and under
//      load, beside the host's gap; the port re-enumerated
//   r  release() and the CRS: the driver's own stopped, one the program
//      started (against the LSE) left running - by a release() with nothing
//      to give back, and, on a PLL kernel, by one after a whole bring-up
//   n  PRINT NEVER WAITS ON THE HOST: onto the port detached (closed:
//      nothing written, at once), and onto the port configured with no
//      program on the host reading it (what fits written, the rest
//      dropped, at once); what it poured is discarded
//   q  "CONFIGURED" AGAINST THE HOST'S REQUEST: ten attaches through every
//      letter's way back, endpoint zero's status stage read at its answer;
//      five then wait for the host to take it, five leave the bus at once
//      as letter n does behind letter r; the host's SET_CONFIGURATION must
//      be over at every answer
//
//   p  (outside the all-key, the host attached) A STOP WITH THE DEVICE
//      CONFIGURED: 5 ms, then what the block hears after resume_clock()
//      alone, what it hears with the HSI48 started again, and the device
//      re-attached
//   y  (HOST-ASSISTED, outside the all-key) ECHO: for ten seconds every
//      byte the host sends comes back; the host end judges it byte-exact
//   j  (host-assisted) HALTS AND CLEARS: for twelve seconds every byte the
//      host sends comes back while the host halts and clears the bulk IN
//      and OUT by control requests, with a packet in flight and a queue
//      behind it, the device writing into one halt and reading into
//      another; the host judges the bytes (none lost, repeated or out of
//      order), the device counts them and the halts it saw
//   w  (host-assisted) THE LINE CODING AND DTR from the host
//   v  (host-assisted) THROUGHPUT both ways once the host has opened the
//      port: thirty-two writes of a packet from idle, which take no guard,
//      each timed alone with the controller's line held and the pass its
//      pend raises timed apart by the vector's meter when the line is let
//      go (util/usb/cdc_port_meter.hpp), three seconds of the device pouring,
//      two of the host pouring, the vector's entries and cycles of each
//      phase beside the rates and judged against the packets and the pends
//      (bounds derived beside the verdicts), and the worst answer again
//   x  (host-assisted) NAK FLOW CONTROL: the device stops reading while
//      the host writes a counting pattern; no byte lost
//   t  (host-assisted) THE ZERO-LENGTH PACKET after a whole number of
//      full packets, judged on the device: seventeen IN completions for
//      sixteen full packets (the host's read is no evidence: it returns at
//      its 1024th byte with or without the empty packet)
//   s  (host-assisted) THE HOST'S SUSPEND AND THE DEVICE'S REMOTE WAKE-UP:
//      the host suspends the idle port (runtime autosuspend), the device
//      sees SUSP and its port closes, then drives resume signalling (L2RES,
//      5 ms) and the host resumes the port
//   u  (host-assisted) WHAT THE DOUBLE BUFFER IS WORTH: a second device
//      with the bulk pair on one number (the port's default), so the OUT
//      shares the IN's register single-buffered, the host's writes counted
//      for two seconds, two more with the vector held 20 us before the
//      device runs, two more with the port held 20 us at each packet; then
//      the first device back, double-buffered, counted again unheld and
//      with the two holds; the rates printed, the re-grant judged at the
//      port's entry on every held packet
//   o  (host-assisted) THE SINGLE-BUFFERED OUT'S BYTES: the second device,
//      a counting pattern from the host compared byte by byte for ten
//      seconds with the port held 100 us at each packet, so the next packet
//      completes inside the hold and the port's own re-arm meets it
//      standing unserved (VTRX) - the bytes would break if that re-arm were
//      granted over it
//   k  (host-assisted) ECHO UNDER THE CHIP'S HEAVIEST DMA LOAD: letter y
//      with sixteen copy engines (every channel of both GPDMAs, at the
//      highest priority) running back to back
//   l  (host-assisted) THROUGHPUT UNDER THE SAME LOAD: letter v's two
//      phases with the sixteen copies running
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>
#include <string.h>

#include <optional>
#include <span>
#include <type_traits>

#include "board.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/shared.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/crs.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/sleep.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "stm32h5/usb.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/cdc_port_meter.hpp"
#include "util/usb/usb_device.hpp"

#include "copy_load_h5.hpp"

namespace {

using namespace brio;

using P = Stm32h5Platform<>;

#ifndef USB_SUITE_KERNEL
#define USB_SUITE_KERNEL brio::UsbKernel::hsi48
#endif
/// The block's 48 MHz (the file header), and the controller on it.
constexpr UsbKernel usb_kernel = USB_SUITE_KERNEL;
using UsbBlock = UsbOn<usb_kernel>;
using Pll3Clock = Clock<ClockSource::pll_hse, 250'000'000, board::hse_hz, HseMode::crystal,
                        PllOutputs{.pll3_q = 48'000'000}>;
using Pll1Clock = Clock<ClockSource::pll_hse, 240'000'000, board::hse_hz, HseMode::crystal,
                        PllOutputs{.pll1_q = 48'000'000}>;
using SysClock = std::conditional_t<usb_kernel == UsbKernel::pll3_q, Pll3Clock,
                                    std::conditional_t<usb_kernel == UsbKernel::pll1_q, Pll1Clock, board::Clock>>;
constexpr SysClock clock;
constexpr const char* kernel_name = usb_kernel == UsbKernel::pll3_q   ? "PLL3 Q from the crystal, the CRS off"
                                    : usb_kernel == UsbKernel::pll1_q ? "PLL1 Q from the crystal, the CRS off"
                                                                      : "HSI48 + CRS";

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;

/// One turn of the kernel's loop (below): what every wait of a letter, and
/// the console while its ring is full, calls.
void pump();

/// The console every line goes through: the UART, the kernel turned while
/// its ring is full (util/test_wait.hpp, "A console that turns the
/// kernel").
using Console = TurningConsole<Serial, pump>;
constexpr Console console;

TestBench<Console, 23> bench;

// ---- the rulers -----------------------------------------------------------------
constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000u;
/// The least time a 64-byte bulk data packet occupies a full-speed bus: 68
/// bytes (SYNC, PID, the 64, CRC16) of 8 bits at 12 Mbit/s, 45.3 us.
constexpr uint32_t packet_wire_us = 45;
/// The bus's bulk ceiling at full speed: 19 packets of 64 bytes a 1 ms
/// frame, in KB/s (bytes a millisecond).
constexpr uint32_t bus_bulk_kbs = 19u * 64u;

/// The DWT's cycle counter. Spans are differences of two readings
/// converted after the subtraction, exact up to the counter's wrap, 2^32
/// cycles = 17.2 s at 250 MHz; the shared waits (util/test_wait.hpp) take
/// budgets of half that at most, 2^31 cycles = 8.59 s, so the windows of 8 s
/// and more count kernel ticks instead (wait_ticks<P>, 1 ms each).
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// The port's platform, its guard counted while letters v and l write
/// (util/usb/cdc_port_meter.hpp): the port takes none on a write, and the
/// count says so. A platform derived from P: the device accepts it as P's.
using CdcPlatform = MeteredGuard<P, Ruler>;
/// The vector's cost, letters v and l: one meter around the device's body,
/// the spin of letter u and the call into the device's pass inside it - that
/// call's frame (the branch, the registers the pass saves and restores, the
/// return) is in every interval; the core's exception entry and exit are
/// not.
IsrMeter<Ruler> usb_meter;

// interface 0, notification IN 1, bulk OUT 2, bulk IN 3; rings of 2048 and 512
using CdcPort = UsbCdcPort<UsbBlock, CdcPlatform, 0, 1, 2, 2048, 512, 3>;
constexpr CdcPort port;
constexpr uint8_t ep_out = 2;
constexpr uint8_t ep_in = 3;

/// The serial-number string, the chip's 96-bit unique ID (RM0481 66.2) in
/// hex, built once at boot: two boards on one host get two by-id names.
uint8_t serial_string[2 + 2 * 24];

struct Descriptors {
    static constexpr auto device =
        usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    // Remote wake-up declared, so the host may arm it before a suspend
    // (letter s).
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + CdcPort::descriptor_bytes, CdcPort::interface_count, false, true),
        CdcPort::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static constexpr auto manufacturer = usb_string_descriptor("brio");
    static constexpr auto product = usb_string_descriptor("test_stm32h5_usb");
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

/// The suite's wrapper of a port, the class the device lists. At each OUT
/// packet it holds the port `spin` cycles before the port takes it - the
/// stand-in, in letters u and o, for a class slower to empty a packet than
/// this one - and, when the hold is on, looks whether a completion stands
/// unserved on the endpoint's register when the port is about to re-arm it
/// (letter o). With `spin` zero that is two cycle-counter reads, a load, a
/// subtract, a compare and a branch, some ten cycles a packet. At each IN
/// completion it counts (a load, an add and a store), which is how letter t
/// sees the zero-length packet go.
template <typename K>
struct Delayed : K {
    static inline volatile uint32_t spin = 0;
    static inline volatile uint32_t in_completions = 0;
    static inline volatile uint32_t held = 0;    // packets held (spin non-zero)
    static inline volatile uint32_t stood = 0;   // of them, a completion standing at the re-arm
    // Letter u: while `watch` is set, each packet the port takes reads its
    // OUT register at the port's entry, before the hold - `granted` counts
    // the packets whose next reception the controller had already given
    // the host (a single buffer's STATRX at VALID, a double buffer's SW_BUF
    // apart from DTOGRX), or whose next packet had already landed (VTRX),
    // which only a grant lets in.
    static inline volatile bool watch = false;
    static inline volatile uint32_t watched = 0;
    static inline volatile uint32_t granted = 0;
    static void out_done(uint8_t number, std::span<const uint8_t> data) {
        if (watch) {
            const uint8_t ep = usb_ep_out(number);
            const uint32_t c = UsbBlock::chep(UsbBlock::register_of(ep));
            const bool next_in = (c & usb_chep_vtrx) != 0u;
            const bool open = UsbBlock::double_buffered(ep)
                                  ? ((c & usb_chep_dtogrx) != 0u) != ((c & usb_chep_dtogtx) != 0u)
                                  : (c & usb_chep_statrx) == (usb_stat_valid << 12);
            watched = watched + 1u;
            granted = granted + ((open || next_in) ? 1u : 0u);
        }
        const uint32_t t0 = CycleCounter::now();
        while (CycleCounter::now() - t0 < spin) {
        }
        if (spin != 0u) {
            held = held + 1u;
            if ((UsbBlock::chep(UsbBlock::register_of(usb_ep_out(number))) & usb_chep_vtrx) != 0u) {
                stood = stood + 1u;
            }
        }
        K::out_done(number, data);
    }
    static void in_done(uint8_t number) {
        in_completions = in_completions + 1u;
        K::in_done(number);
    }
};
using Device = UsbControlPlane<UsbBlock, P, SysClock, Descriptors, Delayed<CdcPort>>;

// LETTERS u AND o's DEVICE: the same port with its bulk pair on ONE number,
// the port's default, a type of its own (two control planes do not share a
// class): the controller folds the OUT into a register it shares with the
// IN, single-buffered.
using SharedPort = UsbCdcPort<UsbBlock, P, 0, 1, 2, 2048, 512>;
struct SharedDescriptors {
    static constexpr auto device = Descriptors::device;
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + SharedPort::descriptor_bytes, SharedPort::interface_count), SharedPort::descriptors);
    static std::span<const uint8_t> string(uint8_t index) { return Descriptors::string(index); }
};
using SharedDevice = UsbControlPlane<UsbBlock, P, SysClock, SharedDescriptors, Delayed<SharedPort>>;
/// Which device the vector serves: letters u's and o's while they run.
/// Main context writes it, the vector reads it.
SharedOf<P, uint8_t, By::main> shared_mode{0};
/// Cycles the vector waits before the device runs (letter u); main writes.
volatile uint32_t vector_spin = 0;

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
using Kernel = Tenuto<P, Device, SharedDevice, Probe>;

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
/// Wait for `done`, the kernel turned; the microseconds it took, nothing on a
/// time-out (8 s at most).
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
/// turned, `each` called every turn: what the windows of 8 s and more use.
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

template <typename Dev, typename Q>
bool configured() {
    return Dev::state().state == UsbBusState::configured && Q::tx_state() != PortState::closed;
}
bool configured() { return configured<Device, CdcPort>(); }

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
/// polling, its retries). The longest seen on the bench is 2.7 s, behind
/// one of its two hub models (docs/stm32h5/usb.md); five seconds keeps
/// that inside with room.
constexpr uint32_t configure_budget_us = 5'000'000u;

/// The minimum detach in kernel ticks, and the one tick of the kernel's
/// minimum-wait rule: the least a raise can follow a drop by.
constexpr uint32_t min_detach_ticks = ticks_from_ms<P>(UsbBlock::min_detach_ms) + 1u;

/// Ask a device for the bus and wait for its answer (the minimum detach
/// included): true when it answered attached.
template <typename Dev>
bool attach(uint32_t budget_us = 1'000'000u) {
    const uint8_t before = Probe::attach_replies;
    (void)post<Dev>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
    const auto took = pump_until([before] { return Probe::attach_replies != before; }, budget_us);
    return took.has_value() && Probe::last_attach == UsbAttachResult::attached;
}
/// Ask a device to leave the bus and wait for the reply.
template <typename Dev>
bool detach() {
    const uint8_t before = Probe::detach_replies;
    (void)post<Dev>(UsbDetach{reply_to<Probe, UsbDetached>()});
    return pump_until([before] { return Probe::detach_replies != before; }, 100'000u).has_value();
}
/// The one-port device attached and configured again, the other detached:
/// the way back of every letter that took the device off the bus.
bool back_on_the_bus() {
    (void)detach<SharedDevice>();
    shared_mode.store(0u);
    return attach<Device>() && pump_until([] { return configured(); }, configure_budget_us).has_value();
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
template <typename Q = CdcPort>
bool wait_host_open() {
    if (!pump_until([] { return Q::line_state().dtr; }, 5'000'000u)) {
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
/// port_quiet() as a verdict, the one way a letter asks it.
template <typename Q = CdcPort>
bool quiet_port(const char* when) {
    const bool quiet = port_quiet<Q>();
    bench.verdict("the port falls quiet within a second - what the last session left read, its gap taken, the "
                  "transmit ring empty: ",
                  when, quiet);
    return quiet;
}

/// The n bytes at `bytes` into port Q, as much as it takes, the kernel
/// turned while it is full, until all are taken or `budget_us` passes: the
/// bytes taken. A host that stops reading fills the transmit ring, and what
/// was not taken in time is the caller's to leave uncounted.
template <typename Q>
uint32_t write_all(const uint8_t* bytes, uint32_t n, uint32_t budget_us) {
    uint32_t written = 0;
    (void)wait_until<Ruler>(   // run out: `written` says how far it got, which the caller counts
        [&] {
            written += Q::write_bulk(std::span<const uint8_t>(bytes + written, n - written)).n;
            if (written < n) {
                pump();
            }
            return written == n;
        },
        budget_us);
    return written;
}

uint32_t shown(const std::optional<uint32_t>& took) { return took ? *took : 0u; }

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
/// holds the kernel for longer than a poll: letter h's timed runs (64 runs
/// of a few hundred cycles each, interrupts masked for a run and its warm-up), letters b and g
/// (the block's line disabled for a few register accesses), letter p's Stop
/// (5 ms, the tick paused - and letter p's session judges no worst answer),
/// and the holds of letters u and o (in the vector, 20 and 100 us a packet,
/// which delay the device's turns by those spans, not by a period). Between
/// two turns there remains a print's formatting of one value and its copy
/// of one run into the ring, a letter's arithmetic, one pass of the vector
/// and the UART's and the tick's handlers - tens of microseconds, far under
/// one 1 ms period. A wait under one period reads 0 or 1 as a difference of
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

// ---- the DMA load: the chip's heaviest -------------------------------------------

/// The copy load (copy_load_h5.hpp): its settle bounded once for every suite.
template <uint8_t n, uint8_t ch>
using Load = h5load::Load<Ruler, n, ch>;
using h5load::LoadSet;

// Every channel of both controllers: nothing else in this image uses the
// GPDMA, so the load is all sixteen, at the arbiter's highest level.
using Copies = LoadSet<Load<1, 0>, Load<1, 1>, Load<1, 2>, Load<1, 3>, Load<1, 4>, Load<1, 5>, Load<1, 6>,
                       Load<1, 7>, Load<2, 0>, Load<2, 1>, Load<2, 2>, Load<2, 3>, Load<2, 4>, Load<2, 5>,
                       Load<2, 6>, Load<2, 7>>;
static_assert(Copies::count == 16u);
bool load_on = false;

void pump_load() {
    if (load_on) {
        Copies::pump();
    }
    pump();
}

// =============================================================================
// a - the block, and the host enumerating the device
// =============================================================================
void ta_enumerate() {
    // A re-run detaches first, so the attach below waits the minimum and
    // the host sees the restart.
    (void)detach<SharedDevice>();
    shared_mode.store(0u);
    (void)detach<Device>();
    const UsbDeviceTallies t0 = Device::tallies();
    const UsbBlockTallies b0 = UsbBlock::tallies();
    const uint32_t start = Ruler::now();
    const bool attached = attach<Device>();
    const uint32_t attach_us = (Ruler::now() - start) / cycles_per_us;
    print(console, "  attach: ", attached ? "attached" : "NOT attached", " in ", attach_us, " us (boot: ",
          boot_name(Device::boot_cause()), "; the minimum detach is in it); VDDUSB valid=", Pwr::usb_supply_valid(),
          ", HSI48 ready=", Rcc::hsi48_ready(), ", CRS running=", Crs::running(), " trim ", Crs::trim(),
          ", USBSEL=", Rcc::kernel_clock(4, usb_select_pos, 2), ", pulled up=", UsbBlock::pulled_up(),
          ", erratum wait ", UsbBlock::erratum_cycles(), " cycles", crlf);
    if constexpr (usb_kernel == UsbKernel::hsi48) {
        bench.verdict("the device attaches: the VDDUSB isolation lifted, the HSI48 and the CRS on it running, the "
                      "HSI48 the kernel clock, the pull-up raised",
                      attached && Pwr::usb_supply_valid() && Rcc::hsi48_ready() && Crs::running() &&
                          Rcc::kernel_clock(4, usb_select_pos, 2) == 3u && UsbBlock::pulled_up());
    } else {
        bench.verdict("the device attaches: the VDDUSB isolation lifted, the PLL output the kernel clock (USBSEL 01 "
                      "or 10), the CRS and the HSI48 left off, the pull-up raised",
                      attached && Pwr::usb_supply_valid() && !Rcc::hsi48_ready() && !Crs::running() &&
                          Rcc::kernel_clock(4, usb_select_pos, 2) == static_cast<uint32_t>(usb_kernel) &&
                          SysClock::kernel_plls_running() && UsbBlock::pulled_up());
    }
    // 800 ns at 250 MHz is 200 cycles exactly, at 240 MHz 192 (ES0565 2.20.1).
    constexpr uint32_t erratum_want = SysClock::hz / 1'250'000u;
    bench.verdict("the erratum's wait is 800 ns of the clock: 200 cycles at 250 MHz, 192 at 240",
                  UsbBlock::erratum_cycles() == erratum_want);
    bench.verdict("the descriptors are the device's 18 bytes and the configuration's 67, remote wake-up declared",
                  Descriptors::device.size() == 18u && Descriptors::configuration.size() == 67u &&
                      (Descriptors::configuration[7] & 0x20u) != 0u && Descriptors::string(3).size() == 50u &&
                      Descriptors::string(4).empty());

    const auto took = pump_until([] { return configured(); }, configure_budget_us);
    const UsbDeviceTallies t1 = Device::tallies();
    print(console, "  the host took ", shown(took), " us to configure: state=", state_name(Device::state().state),
          " address=", Device::address(), " resets=", since(t1.resets, t0.resets), " setups=",
          since(t1.setups, t0.setups), " stalls=", since(t1.stalls, t0.stalls), " frame=", UsbBlock::frame(), crlf);
    bench.verdict("the host enumerates the device to CONFIGURED within the budget (five seconds)", took.has_value());
    bench.verdict("the host saw the attach as a new device: it reset the bus at least once and assigned a non-zero "
                  "address, which the block reads back",
                  since(t1.resets, t0.resets) >= 1u && Device::address() != 0u &&
                      UsbBlock::address() == Device::address());
    // What the board controls of the host's requests: the device reaches
    // CONFIGURED with a non-zero address only through SET_ADDRESS (from
    // DEFAULT to ADDRESSED) and SET_CONFIGURATION (from ADDRESSED), its own
    // state machine's two edges - so two setup packets at least. How many
    // more the host sends, and which of them the rules stall (a device
    // qualifier, a string the device has not), is the host's choice: the
    // stalls are printed above and not judged.
    bench.verdict("the device counted the setup packets of the two requests that alone take it to CONFIGURED at a "
                  "non-zero address (SET_ADDRESS, SET_CONFIGURATION)",
                  since(t1.setups, t0.setups) >= 2u);
    // The bus idle between the raise and the host's first reset reads as a
    // suspend (letter f measures it); the bus reset ends it, and a
    // configured device talking to its host is not suspended.
    bench.verdict("after the enumeration the device does not read suspended, and the idle path's look is the "
                  "attached ceiling",
                  !Device::state().suspended && !UsbBlock::suspended() &&
                      Device::sleep_ceiling() == SleepDepth{UsbBlock::attached_ceiling});
    if (!quiet_port("after the enumeration")) {
        return;
    }
    print(console, "  registers used ", UsbBlock::registers_used(), "; bulk OUT 2 double-buffered=",
          UsbBlock::double_buffered(usb_ep_out(ep_out)), " in register ", UsbBlock::register_of(usb_ep_out(ep_out)),
          ", credits ", UsbBlock::out_armed(ep_out), "; bulk IN 3 in register ", UsbBlock::register_of(usb_ep_in(ep_in)),
          "; notification IN 1 in register ", UsbBlock::register_of(usb_ep_in(1)), crlf);
    bench.verdict("the port's three endpoints took three registers, the bulk OUT double-buffered with its two credits, "
                  "the port open with every reception armed and nothing in flight",
                  UsbBlock::registers_used() == 4u && UsbBlock::double_buffered(usb_ep_out(ep_out)) &&
                      !UsbBlock::double_buffered(usb_ep_in(ep_in)) && UsbBlock::out_armed(ep_out) == 2u &&
                      CdcPort::tx_state() == PortState::open && CdcPort::armed() == CdcPort::credits &&
                      CdcPort::in_flight() == 0u && CdcPort::tx_idle());
    // PMAOVR "must never occur during normal operations" (61.6.2): judged.
    // ERR is a CRC, bit-stuffing or framing error the host retries, which
    // the chapter offers "to monitor the quality of transmission": printed,
    // its rate stated in docs/stm32h5/usb.md, not judged.
    const UsbBlockTallies b1 = UsbBlock::tallies();
    print(console, "  bus errors since the attach ", since(b1.errors, b0.errors), ", packet-memory overruns ",
          since(b1.overruns, b0.overruns), crlf);
    bench.verdict("no packet-memory overrun during the enumeration", since(b1.overruns, b0.overruns) == 0u);
    judge_worst_answer();
}

// =============================================================================
// b - the registers, and the claims that are refused
// =============================================================================
void tb_claims() {
    // The device off the bus, the block brought up by hand with its line
    // disabled at once, so that no vector runs while the claims below - the
    // vector's verbs - are made from here (the file header).
    (void)detach<Device>();
    bool up = false;
    {
        InterruptGuard masked;   // init()'s bounded waits, and the line off before anything can enter
        up = UsbBlock::init<P>(clock);
        Nvic::disable(UsbBlock::irq_line);
    }
    const uint8_t at_rest = UsbBlock::registers_used();

    const bool zero = !UsbBlock::configure_endpoint(usb_ep_in(0), UsbEndpointType::bulk, 64);
    const bool control = !UsbBlock::configure_endpoint(usb_ep_in(1), UsbEndpointType::control, 64);
    const bool iso = !UsbBlock::configure_endpoint(usb_ep_in(1), UsbEndpointType::isochronous, 64);
    const bool wide = !UsbBlock::configure_endpoint(usb_ep_in(1), UsbEndpointType::bulk, 65);
    const bool empty = !UsbBlock::configure_endpoint(usb_ep_in(1), UsbEndpointType::bulk, 0);
    print(console, "  refusals: endpoint zero=", zero, " control=", control, " isochronous=", iso,
          " 65 bytes=", wide, " 0 bytes=", empty, "; registers used ", UsbBlock::registers_used(), crlf);
    bench.verdict("a claim on endpoint zero, of a control or isochronous type, or of a packet of 0 or past 64 "
                  "bytes is refused, and takes no register",
                  up && zero && control && iso && wide && empty && UsbBlock::registers_used() == at_rest);

    // A bulk OUT alone: double-buffered. Its IN twin: folded into one.
    const bool out5 = UsbBlock::configure_endpoint(usb_ep_out(5), UsbEndpointType::bulk, 64);
    const bool db5 = UsbBlock::double_buffered(usb_ep_out(5));
    const uint32_t chep_db = UsbBlock::chep(UsbBlock::register_of(usb_ep_out(5)));
    const bool again = !UsbBlock::configure_endpoint(usb_ep_out(5), UsbEndpointType::bulk, 64);
    const bool mixed = !UsbBlock::configure_endpoint(usb_ep_in(5), UsbEndpointType::interrupt, 8);
    const bool in5 = UsbBlock::configure_endpoint(usb_ep_in(5), UsbEndpointType::bulk, 64);
    const bool folded = !UsbBlock::double_buffered(usb_ep_out(5)) &&
                        UsbBlock::register_of(usb_ep_in(5)) == UsbBlock::register_of(usb_ep_out(5));
    const uint32_t chep_fold = UsbBlock::chep(UsbBlock::register_of(usb_ep_out(5)));
    print(console, "  OUT 5 alone: double-buffered=", db5, " CHEP ", hex(chep_db), "; claimed again refused=", again,
          "; IN 5 as interrupt refused=", mixed, "; IN 5 bulk taken=", in5, " folded=", folded, " CHEP ",
          hex(chep_fold), crlf);
    // CHEP: EA 5, UTYPE bulk (00), EPKIND set, STATRX NAK (10), STATTX
    // disabled - 0x2105; after the fold EPKIND clear and STATTX NAK too:
    // 0x2025.
    bench.verdict("a bulk OUT with its number to itself is double-buffered (EPKIND set, receive NAK until "
                  "armed); a second claim of it and a twin of another type are refused",
                  out5 && db5 && (chep_db & 0xFFFFu) == 0x2105u && again && mixed);
    bench.verdict("its IN twin folds the two into one single-buffered register, both directions at NAK",
                  in5 && folded && (chep_fold & 0xFFFFu) == 0x2025u);

    // Every register: six more numbers.
    uint8_t taken = 0;
    for (uint8_t n = 6; n < 12u; ++n) {
        if (UsbBlock::configure_endpoint(usb_ep_in(n), UsbEndpointType::interrupt, 8)) {
            ++taken;
        }
    }
    const bool past = !UsbBlock::configure_endpoint(usb_ep_in(12), UsbEndpointType::bulk, 64);
    print(console, "  ", taken, " more numbers claimed, registers used ", UsbBlock::registers_used(),
          ", a claim past the seven registers refused=", past, crlf);
    bench.verdict("the eight registers are the budget: endpoint zero and seven numbers, a claim past them refused",
                  taken == 6u && UsbBlock::registers_used() == 8u && past);
    // Endpoint zero's protocol stall, as the device's STALL answer makes it
    // (the hand-over, from SRAM), on an endpoint zero the board alone
    // controls: the pull-up is down, so no host sends it anything.
    const bool ep0 = UsbBlock::stall_control() == UsbSubmit::offered && UsbBlock::stalled(usb_ep_in(0)) &&
                     UsbBlock::stalled(usb_ep_out(0));
    bench.verdict("endpoint zero takes the protocol stall on both directions", ep0);
    // The deconfiguration: every register disabled at once, those found
    // enabled - all seven, at NAK - keeping their fields while they drain
    // (stm32h5/usb.hpp, deconfigure_endpoints()); the next claim waits out
    // the drain, which began inside deconfigure_endpoints(), so at least
    // drain_cycles() after `t_start`, and then clears every register but
    // the one it takes: IN 1, interrupt, at NAK - 0x0621.
    const uint32_t t_start = Ruler::now();
    UsbBlock::deconfigure_endpoints();
    bool disabled = true;
    bool kept = true;
    for (uint8_t r = 1; r < usb_registers; ++r) {
        disabled = disabled && (UsbBlock::chep(r) & (usb_chep_statrx | usb_chep_stattx)) == 0u;
        kept = kept && (UsbBlock::chep(r) & usb_chep_ea) != 0u;
    }
    const bool rest = UsbBlock::registers_used() == at_rest;
    const bool claim1 = UsbBlock::configure_endpoint(usb_ep_in(1), UsbEndpointType::interrupt, 8);
    const uint32_t waited = Ruler::now() - t_start;
    bool all_zero = true;
    for (uint8_t r = 2; r < usb_registers; ++r) {
        all_zero = all_zero && UsbBlock::chep(r) == 0u;
    }
    const uint32_t chep1 = UsbBlock::chep(1);
    UsbBlock::deconfigure_endpoints();
    print(console, "  deconfigured: every status disabled=", disabled, ", fields kept while draining=", kept,
          "; the next claim returned ", waited / cycles_per_us, " us after the deconfiguration began (the drain ",
          UsbBlock::drain_cycles() / cycles_per_us, " us), registers 2 to 7 zero=", all_zero, ", register 1 CHEP ",
          hex(chep1), crlf);
    bench.verdict("deconfigure_endpoints disables every register at once and gives them back, the registers found "
                  "enabled keeping their fields while they drain",
                  disabled && kept && rest);
    bench.verdict("the next claim waits out the drain (at least its 62 us from the deconfiguration's start), then "
                  "clears every register it does not take",
                  claim1 && waited >= UsbBlock::drain_cycles() && all_zero && (chep1 & 0xFFFFu) == 0x0621u);
    UsbBlock::release<P>();

    const bool back = back_on_the_bus();
    bench.verdict("the device attaches and the host configures it again after the poking", back);
}

// =============================================================================
// c - the frame counter and the block's state
// =============================================================================
void tc_frames() {
    if (!require_configured()) {
        return;
    }
    // The block's tallies count from the image's start and are never cleared
    // (UsbBlockTallies): the verdict judges what moved over this letter.
    const UsbBlockTallies b0 = UsbBlock::tallies();
    const uint16_t f0 = UsbBlock::frame();
    const uint32_t t0 = Ruler::now();
    pump_us(100'000);
    const uint32_t span = (Ruler::now() - t0) / cycles_per_us;
    const uint16_t f1 = UsbBlock::frame();
    const uint16_t frames = static_cast<uint16_t>((f1 - f0) & 0x7FFu);
    print(console, "  ", frames, " frames in ", span, " us (", f0, " -> ", f1, "), locked=", UsbBlock::locked(),
          ", lines [D+,D-]=", UsbBlock::line_state(), crlf);
    // The window is 100 ms of the crystal (+-10 ppm) plus the last poll; the
    // host's frame is 1 ms +-500 ppm (USB 2.0 7.1.12); a count of frame
    // numbers read at two instants is the frames between them, give or take
    // the one the window cuts: 100 x (1 +- 0.0005) +- 1 -> 99..101.
    bench.verdict("the host's start-of-frame number advances a frame a millisecond (99..101 in 100 ms)",
                  frames >= 99u && frames <= 101u);
    bench.verdict("the frame timer is locked (two consecutive SOFs seen)", UsbBlock::locked());
    const UsbBlockTallies b1 = UsbBlock::tallies();
    print(console, "  address ", UsbBlock::address(), " (device ", Device::address(), "), pulled up=",
          UsbBlock::pulled_up(), ", suspended=", UsbBlock::suspended(), ", bus errors ", since(b1.errors, b0.errors),
          ", packet-memory overruns ", since(b1.overruns, b0.overruns), " over this letter (since the image started: ",
          b1.errors.n, " and ", b1.overruns.n, ")", crlf);
    bench.verdict("the address reads back as the device set it, the pull-up up, the block awake",
                  UsbBlock::address() == Device::address() && UsbBlock::pulled_up() && !UsbBlock::suspended());
    bench.verdict("no packet-memory overrun over this letter (bus errors printed: the host retries them)",
                  since(b1.overruns, b0.overruns) == 0u);
}

// =============================================================================
// d - the CRS trimming the HSI48 to the host's frames
// =============================================================================
struct SyncSample {
    int32_t ticks;   // signed: negative when the oscillator ran slow
    bool ok;
    bool warn;
    bool err;
};

/// The next SYNC's verdict: the flags cleared, then waited for (a frame is
/// 1 ms; 5 ms is the time-out), the kernel turned.
std::optional<SyncSample> next_sync() {
    Crs::clear();
    if (!pump_until(
            [] {
                const CrsStatus s = Crs::status();
                return s.sync_ok || s.sync_warn || s.error;
            },
            5'000)) {
        return std::nullopt;
    }
    const CrsStatus s = Crs::status();
    return SyncSample{s.below ? -static_cast<int32_t>(s.fecap) : static_cast<int32_t>(s.fecap), s.sync_ok,
                      s.sync_warn, s.error};
}

void td_crs() {
    if (!require_configured()) {
        return;
    }
    if constexpr (usb_kernel != UsbKernel::hsi48) {
        print(console, "  the 48 MHz is ", kernel_name, ": CRS running ", Crs::running(), ", HSI48 ready ",
              Rcc::hsi48_ready(), crlf);
        bench.verdict("on a PLL kernel the CRS is not started and the HSI48 not touched, the port configured",
                      !Crs::running() && !Rcc::hsi48_ready() && configured());
        return;
    }
    constexpr int32_t limit = crs_usb_limit_ticks;   // full speed's 0.25 % in ticks, 120
    // A hundred SYNCs under the hardware's trimming.
    uint32_t ok = 0;
    uint32_t warn = 0;
    uint32_t err = 0;
    uint32_t missed = 0;
    int32_t lo = 100000;
    int32_t hi = -100000;
    for (uint32_t i = 0; i < 100u; ++i) {
        const std::optional<SyncSample> s = next_sync();
        if (!s) {
            ++missed;
            continue;
        }
        ok += s->ok ? 1u : 0u;
        warn += s->warn ? 1u : 0u;
        err += s->err ? 1u : 0u;
        lo = s->ticks < lo ? s->ticks : lo;
        hi = s->ticks > hi ? s->ticks : hi;
    }
    const uint8_t home = Crs::trim();
    print(console, "  100 SYNCs: ok ", ok, " warn ", warn, " error ", err, " missed ", missed, "; error ", lo, "..",
          hi, " ticks of 48000 (", lo * 1'000'000 / 48'000, "..", hi * 1'000'000 / 48'000, " ppm); trim ", home,
          crlf);
    // The loop's limit is 90 ticks (crs_usb_felim) and it steps on a SYNC
    // at or past it, so the error the next SYNCs measure stays under the
    // 120 ticks that are 2500 ppm, full speed's own: 30 ticks of room for
    // the one sample taken before the step, the swing of a SYNC.
    bench.verdict("every one of a hundred SYNCs is SYNCOK and the error is under full speed's 2500 ppm (120 "
                  "ticks), none missed",
                  ok == 100u && warn == 0u && err == 0u && missed == 0u && lo > -limit && hi < limit);

    // The step, measured: the trim held by hand four steps above and
    // below where the loop put it, the error averaged over sixteen SYNCs at
    // each (the first two after the change let settle), and the difference
    // over eight steps - the host's own offset cancels in it.
    Crs::autotrim(false);
    int32_t err_up = 0;
    int32_t err_down = 0;
    bool reads = true;
    for (int8_t side : {int8_t{4}, int8_t{-4}}) {
        (void)Crs::set_trim(static_cast<uint8_t>(home + side));
        (void)next_sync();
        (void)next_sync();
        int32_t sum = 0;
        for (uint8_t k = 0; k < 16u; ++k) {
            const std::optional<SyncSample> s = next_sync();
            reads = reads && s.has_value();
            sum += s ? s->ticks : 0;
        }
        (side > 0 ? err_up : err_down) = sum / 16;
    }
    (void)Crs::set_trim(static_cast<uint8_t>(home + 4));
    (void)next_sync();
    // Back to the hardware, four steps high: twelve SYNCs, the first whose
    // error is under the loop's limit counted, and the trim after them.
    Crs::autotrim(true);
    uint32_t under_at = 0;
    for (uint32_t k = 1; k <= 12u; ++k) {
        const std::optional<SyncSample> s = next_sync();
        if (under_at == 0u && s && s->ticks > -static_cast<int32_t>(crs_usb_felim) &&
            s->ticks < static_cast<int32_t>(crs_usb_felim)) {
            under_at = k;
        }
    }
    const uint8_t trim_back = Crs::trim();
    const int32_t step_ppm = (err_up - err_down) * 1'000'000 / 48'000 / 8;
    print(console, "  trim ", home, "+4: ", err_up, " ticks, ", home, "-4: ", err_down, " ticks: a step of ", step_ppm,
          " ppm; given back four steps high, under 90 ticks first at SYNC ", under_at, " and the trim stands at ",
          trim_back, crlf);
    // DS14258 table 44: the step is 0.250 % at most, and 32 steps cover 4.70 %
    // at least, so the mean step is 0.147 % at least: 1469..2500 ppm, widened
    // by the swing of a SYNC: a mean is off by 28 ticks at most (half of the
    // 55 peak to peak of crs.md, taken whole although sixteen are averaged),
    // so the step is off by 2 x 28 / 8 = 7 ticks, 146 ppm -> 1323..2646.
    bench.verdict("the trimming step measured over eight steps is within DS14258's: 1323..2646 ppm",
                  reads && step_ppm >= 1323 && step_ppm <= 2646);
    // Four steps high is at most 4 x 120 = 480 ticks (0.250 %) over where the
    // loop had put the trim, itself within 90 + 28: 598. A SYNC moves one
    // step, 70 ticks at least (0.147 %), or two from 3 x FELIM = 270 on:
    // 598, 458, 318, 178, 108, 38 - under 90 at the sixth, and one more for a
    // swing at the limit: within seven. Both resting places are within 118
    // of zero, so they are 236 / 70 = 3.4 steps apart at most: three.
    bench.verdict("given back to the hardware four steps off, the error is under the limit within seven SYNCs, the trim "
                  "within three steps of where it had been",
                  under_at != 0u && under_at <= 7u && trim_back + 3u >= home && trim_back <= home + 3u);
    bench.verdict("the port is still configured after the excursion", configured());
}

// =============================================================================
// e - a re-attach: the device waits the minimum, the host always sees it
// =============================================================================
void te_reattach() {
    if (!require_configured()) {
        return;
    }
    const UsbDeviceTallies t0 = Device::tallies();
    const uint8_t address = Device::address();
    // THE GAP, read independently of the device's stamps (the code under
    // test). The drop happens inside the detach's dispatch, before its reply:
    // so it lies before `replied`, the cycle counter read where the reply is
    // seen. The attach's bring-up opens the block's clock at once, the
    // pull-up's bit then reads 0 until the raise: so the raise lies after
    // `last_low`, the counter read at the last poll that saw the bit clear.
    // The line was down for more than last_low - replied.
    const uint8_t before = Probe::detach_replies;
    (void)post<Device>(UsbDetach{reply_to<Probe, UsbDetached>()});
    const bool down = pump_until([before] { return Probe::detach_replies != before; }, 100'000u).has_value();
    const uint32_t replied = Ruler::now();
    const uint8_t attaches = Probe::attach_replies;
    (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
    uint32_t last_low = replied;
    const bool raised = pump_until(
                            [&last_low] {
                                if (UsbBlock::clocked() && UsbBlock::pulled_up()) {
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
          " us on the cycle counter (the device's stamps: ", Device::raised_at() - Device::dropped_at(),
          " ticks, the design's least ", min_detach_ticks, ", printed not judged); resets +",
          since(t1.resets, t0.resets), ", address ", address, " -> ", Device::address(), ", configured in ",
          shown(took), " us, state=", state_name(Device::state().state), crlf);
    bench.verdict("the detach and the attach are each answered", down && raised && up);
    // The bound: the device raises when the kernel tick has moved
    // min_detach_ms + 1 ticks past the drop, which takes more than
    // min_detach_ms (100 ms) of real time. The gap read here is short of the
    // real one by the time from the drop to `replied` (the rest of the
    // detach's dispatch - release(), a few microseconds - and the Probe's
    // dispatch of the reply) and by the time from the raise back to the
    // poll before it (one turn of the kernel and the raise's own dispatch),
    // tens of microseconds each, both crystal-timed like the tick: under
    // 1 ms together. So the gap read is above 99 ms. The ruler and the tick
    // run from the same crystal, so no rate error enters.
    bench.verdict("the line stayed down at least the minimum detach (100 ms) less a millisecond of reading: over "
                  "99000 us between the detach's reply and the last poll that saw the pull-up's bit clear",
                  gap_us >= 99'000u);
    bench.verdict("the host saw the detach: its bus reset counted and a fresh enumeration to CONFIGURED",
                  since(t1.resets, t0.resets) >= 1u && took.has_value());
    if (!quiet_port("after the re-enumeration")) {
        return;
    }
    bench.verdict("the port is open again with its bulk OUT's two credits armed",
                  CdcPort::tx_state() == PortState::open && UsbBlock::out_armed(ep_out) == 2u &&
                      CdcPort::armed() == CdcPort::credits);
}

// =============================================================================
// f - suspend in the window before the host notices the device
// =============================================================================
void tf_suspend() {
    if (!require_configured()) {
        return;
    }
    (void)detach<Device>();
    // ATTACHED AND IGNORED: the host takes some hundred milliseconds (its
    // debounce, USB 2.0 7.1.7.3) to notice the pull-up and reset the bus;
    // until it does the lines idle with the device on them, and three
    // milliseconds of that is the suspend condition (61.5.7). The instants
    // are read here: the raise where the pull-up's bit is first seen set,
    // the suspend and the wake-up where the device's tallies move.
    const UsbDeviceTallies t0 = Device::tallies();
    (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
    uint32_t raised_at = 0;
    bool seen_raise = false;
    const bool raised = pump_until(
                            [&] {
                                if (UsbBlock::clocked() && UsbBlock::pulled_up()) {
                                    raised_at = Ruler::now();
                                    seen_raise = true;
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
            if (suspended_us != 0u && woke_us == 0u && since(t.resumes, t0.resumes) != 0u) {
                woke_us = at;
            }
            return configured();
        },
        configure_budget_us);
    const UsbDeviceTallies t1 = Device::tallies();
    print(console, "  attached: SUSP at ", suspended_us, " us after the raise (the device read suspended=",
          suspended_flag, "), wake-up at ", woke_us, " us, configured ", shown(configured_us),
          " us after it; suspends ", since(t1.suspends, t0.suspends), ", resumes ", since(t1.resumes, t0.resumes),
          ", resets ", since(t1.resets, t0.resets), crlf);
    // The suspend timer counts 3 ms on the 48 MHz kernel clock, the HSI48
    // untrimmed between frames (+-1 % at 30 C, -4.5..+4 % over temperature,
    // DS14258 table 44; a PLL's is the crystal's): 3 x (1 -0.045 .. +0.04) =
    // 2.87..3.13 ms after the last activity. The lines' last activity is the
    // pull-up's rise, read here at the first poll after it - one turn of the
    // kernel later, a few microseconds - and the suspend is read at the poll
    // after the vector recorded it, the same few microseconds. So
    // 2850..3200 us, twenty microseconds of reading below and seventy above.
    bench.verdict("attached to a bus that is not talking to it, the block raises SUSP three milliseconds on "
                  "(2850..3200 us) and the device reads suspended",
                  seen_raise && raised && suspended_us >= 2'850u && suspended_us <= 3'200u && suspended_flag);
    bench.verdict("the host's reset wakes it (WKUP) before the enumeration ends, the device configured again and "
                  "no longer reading suspended, the block awake",
                  woke_us != 0u && configured_us.has_value() && !Device::state().suspended && !UsbBlock::suspended());
    (void)quiet_port("after the re-enumeration");
}

// =============================================================================
// g - the stall bits and the data toggle
// =============================================================================
void tg_stall() {
    if (!require_configured()) {
        return;
    }
    const uint8_t r_in = UsbBlock::register_of(usb_ep_in(ep_in));
    const uint8_t r_out = UsbBlock::register_of(usb_ep_out(ep_out));
    uint32_t before_in = 0;
    uint32_t before_out = 0;
    uint32_t st_in = 0;
    uint32_t st_out = 0;
    uint32_t cl_in = 0;
    uint32_t cl_out = 0;
    bool both = false;
    bool cleared = false;
    uint8_t credits = 0;
    {
        // The vector held off: the halt verbs are its own (the file header).
        typename UsbBlock::LineGuard line;
        before_in = UsbBlock::chep(r_in);
        before_out = UsbBlock::chep(r_out);
        UsbBlock::stall(usb_ep_in(ep_in), true);
        UsbBlock::stall(usb_ep_out(ep_out), true);
        both = UsbBlock::stalled(usb_ep_in(ep_in)) && UsbBlock::stalled(usb_ep_out(ep_out));
        st_in = UsbBlock::chep(r_in);
        st_out = UsbBlock::chep(r_out);
        UsbBlock::stall(usb_ep_in(ep_in), false);
        UsbBlock::stall(usb_ep_out(ep_out), false);
        cl_in = UsbBlock::chep(r_in);
        cl_out = UsbBlock::chep(r_out);
        cleared = !UsbBlock::stalled(usb_ep_in(ep_in)) && !UsbBlock::stalled(usb_ep_out(ep_out));
        credits = UsbBlock::out_armed(ep_out);
    }
    print(console, "  before: IN ", hex(before_in), " OUT ", hex(before_out), "; stalled: IN ", hex(st_in), " OUT ",
          hex(st_out), "; cleared: IN ", hex(cl_in), " OUT ", hex(cl_out), "; OUT credits ", credits,
          crlf);
    bench.verdict("a stall stands on both directions of the bulk pair and reads back (STATTX/STATRX = 01)",
                  both && ((st_in >> 4) & 3u) == 1u && ((st_out >> 12) & 3u) == 1u);
    // The IN back to NAK (nothing armed) with DTOGTX at DATA0; the OUT
    // back to VALID (its credits stand) with DTOGRX at DATA0 and SW_BUF
    // opposite it - the grant.
    bench.verdict("clearing puts the IN back to NAK at DATA0 and the double-buffered OUT to VALID at DATA0 with "
                  "its grant (SW_BUF = 1)",
                  cleared && ((cl_in >> 4) & 3u) == 2u && (cl_in & usb_chep_dtogtx) == 0u &&
                      ((cl_out >> 12) & 3u) == 3u && (cl_out & usb_chep_dtogrx) == 0u &&
                      (cl_out & usb_chep_dtogtx) != 0u && credits == 2u);
    // The device took no part: the host never saw these halts, and the
    // device's halted() readback is the host's halts alone.
    bench.verdict("the port still answers: open, configured", configured() && CdcPort::tx_state() == PortState::open);
}

// =============================================================================
// h - the cost of the block's accesses
// =============================================================================
/// The fewest and the most cycles of 64 runs of `f`. Each run is timed
/// alone with interrupts masked, after an untimed run of `f` inside the same
/// masked section: the cost model's figures are for a warm instruction
/// cache (stm32h5/usb.hpp), and the untimed run is what warms it, with no
/// handler between it and the timed one to evict a line. The cycle
/// counter's two reads are in each figure (the caller takes off the empty
/// run's fewest). `between` runs before each masked section, interrupts
/// open: the DMA load's pump, for the runs made under it.
struct Spread {
    uint32_t fewest;
    uint32_t slowest;
};
template <typename F, typename B>
Spread timed_runs(F&& f, B&& between) {
    Spread s{0xFFFF'FFFFu, 0u};
    for (uint8_t i = 0; i < 64u; ++i) {
        between();
        InterruptGuard guard;   // a run is tens of cycles; the tick and the USB kept out of it
        f();
        const uint32_t t0 = CycleCounter::now();
        f();
        const uint32_t d = CycleCounter::now() - t0;
        s.fewest = d < s.fewest ? d : s.fewest;
        s.slowest = d > s.slowest ? d : s.slowest;
    }
    return s;
}
template <typename F>
Spread timed_runs(F&& f) {
    return timed_runs(static_cast<F&&>(f), [] {});
}

/// The paths letter h times, as this image's release listing counts them
/// between the cycle counter's two reads (the empty run's own two reads are
/// what the empty run's fewest takes off), for the cost model's bound
/// (stm32h5/usb.hpp's UsbPath: instructions, taken branches, literal loads,
/// accesses to the block, extra registers of multiple transfers);
/// stm32h562rg-release, the same code on the VG.
///  - a 64-byte copy into the packet memory: the call into pma_write(), its
///    eight instructions of set-up (a push of four registers among them),
///    16 turns of a load, a store into the packet memory, a compare and a
///    branch taken 15 times, three instructions of tail (its test taken
///    past) and the pop of four; 16 packet-memory words, two accesses each;
///  - the copy out of it, inlined: two literals and the same 16 turns, the
///    load from the packet memory;
///  - endpoint zero's empty packet: the lambda's call (its push of four
///    registers and the span's doubleword store and load), submit_in() (its
///    push of eight registers, pma_write() called with no bytes, the
///    descriptor word's store into the packet memory, two accesses), the
///    veneer into SRAM (a literal into pc), the hand-over's offer path to
///    its return (four literals, two CHEP0R reads and a store) and the
///    returns;
///  - endpoint zero's stall: the call into stall_control(), the veneer, the
///    hand-over's stall path without the corrective store (four literals,
///    two reads and a store), the returns.
constexpr UsbPath copy_in_path{77u, 18u, 0u, 32u, 6u};
constexpr UsbPath copy_out_path{66u, 15u, 2u, 32u, 0u};
constexpr UsbPath offer0_path{69u, 17u, 5u, 5u, 27u};
constexpr UsbPath stall0_path{35u, 11u, 5u, 3u, 6u};

/// The load letter h times endpoint zero's hand-over under: the sixteen
/// copies of letters k and l (Copies), every channel of both GPDMAs at the
/// highest priority, copying words - a single word on channels 0 to 3, a
/// burst of four on 4 to 7, half their FIFOs (stm32h5/dma.hpp's
/// DmaCopyEngine) - over any of the four master ports: four masters whose
/// longest transfer holds an SRAM four cycles (stm32h5/usb.hpp,
/// UsbContention).
constexpr UsbContention copies_contention{4u, 4u};

// The suite's clock closes the hand-over's window with the core alone on
// its buses (stm32h5/usb.hpp's threshold, 45 MHz): a fact of the build, not
// a verdict of the run.
static_assert(UsbBlock::handover_closed<SysClock>(), "test_stm32h5_usb runs at a clock that closes the window");

void th_cost() {
    if (!require_configured()) {
        return;
    }
    // Register 7's buffer B: free while the port holds registers 0..3.
    volatile uint32_t* const pma = reinterpret_cast<volatile uint32_t*>(usb_pma_base + usb_buffer_b(7));
    alignas(4) static uint8_t bytes[64];
    static uint32_t words[16];
    const uint32_t empty = timed_runs([] {}).fewest;
    const uint32_t chep = timed_runs([] { (void)UsbBlock::chep(1); }).fewest - empty;
    const uint32_t pma_rd = timed_runs([pma] { (void)pma[0]; }).fewest - empty;
    const uint32_t pma_wr = timed_runs([pma] { pma[0] = 0x5555'AAAAu; }).fewest - empty;
    // The driver's own copies, on that buffer.
    const Spread pma_wr16 = timed_runs([] { UsbBlock::pma_write(usb_buffer_b(7), bytes, 64); });
    const Spread pma_rd16 = timed_runs([] { UsbBlock::pma_read(usb_buffer_b(7), words, 64); });
    // submit_in() whole, on an endpoint the host does not know (IN 5 is in no
    // descriptor, so nothing asks it for the packet), claimed with the
    // vector held off: 64 bytes from a word-aligned source and from one a byte
    // past, and the empty packet, which is the verb without its copy. The
    // port is re-enumerated at the letter's end, which gives the register
    // back.
    bool claimed = false;
    {
        typename UsbBlock::LineGuard line;
        claimed = UsbBlock::configure_endpoint(usb_ep_in(5), UsbEndpointType::bulk, 64);
    }
    static uint8_t odd[65];
    const uint32_t submit64 =
        timed_runs([] { (void)UsbBlock::submit_in(5, std::span<const uint8_t>(bytes, 64)); }).fewest - empty;
    const uint32_t submit64_odd =
        timed_runs([] { (void)UsbBlock::submit_in(5, std::span<const uint8_t>(odd + 1, 64)); }).fewest - empty;
    const uint32_t submit0 = timed_runs([] { (void)UsbBlock::submit_in(5, {}); }).fewest - empty;
    const uint32_t sram_rd = timed_runs([] { (void)*static_cast<volatile uint32_t*>(&words[0]); }).fewest - empty;
    // The port's side of a packet, for the attribution in the document, on a
    // ring of the port's own type (util/ring.hpp): a received one's 64 bytes
    // copied into the free run and published, a sent one's run looked up
    // (the count and the span) and consumed, its bytes left to the
    // controller's copy; and that copy's other case, a packet that wraps,
    // gathered in two pieces of 32.
    static Ring<uint8_t, 2048, P> ring;
    static uint8_t gathered[64];
    const uint32_t run_in = timed_runs([] {
                                const std::span<uint8_t> run = ring.write_span();
                                if (run.size() >= 64u) {
                                    memcpy(run.data(), bytes, 64);
                                    ring.publish(64);
                                }
                                ring.consume(64);
                            }).fewest -
                            empty;
    for (uint32_t i = 0; i < 64u; ++i) {
        (void)ring.push(0);
    }
    const uint32_t run_out = timed_runs([] {
                                 const uint32_t queued = ring.count();
                                 const std::span<const uint8_t> run = ring.read_span();
                                 ring.consume(static_cast<uint16_t>(queued < run.size() ? 0u : run.size() - queued));
                             }).fewest -
                             empty;
    const uint32_t gather = timed_runs([] {
                                memcpy(gathered, words, 32);
                                asm volatile("" ::: "memory");
                                memcpy(gathered + 32, words + 8, 32);
                                asm volatile("" ::: "memory");
                            }).fewest -
                            empty;
    print(console, "  cycles at ", SysClock::hz / 1'000'000u,
          " MHz (fewest of 64, the counter's own two reads taken off): CHEP read ", chep, ", PMA word read ", pma_rd,
          ", PMA word write ", pma_wr, ", an SRAM word read ", sram_rd, "; the erratum's wait ",
          UsbBlock::erratum_cycles(), crlf);
    print(console, "  the driver's 64 bytes into the PMA ", pma_wr16.fewest - empty, " to ", pma_wr16.slowest - empty,
          ", out of it ", pma_rd16.fewest - empty, " to ", pma_rd16.slowest - empty, " (fewest to slowest of 64)",
          crlf);
    print(console, "  the port's rings: a 64-byte packet into the free run and published ", run_in,
          ", a packet's run looked up and consumed ", run_out, ", a packet gathered in two pieces ", gather, crlf);
    print(console, "  submit_in(): 64 bytes from an aligned source ", submit64, ", from one a byte past ", submit64_odd,
          ", the empty packet ", submit0, claimed ? "" : " - ENDPOINT NOT CLAIMED", crlf);

    // ENDPOINT ZERO'S HAND-OVER, timed where the board alone controls endpoint
    // zero: the device detached and the block brought up by hand with its
    // line disabled and the pull-up down (letter b's way), so no host sends
    // it a token and no offer made here can meet one. The device's empty
    // packet (submit_in(0) with no bytes: its descriptor word and the offer's
    // path through the hand-over) and its stall (stall_control(): the
    // longest path's instructions but the corrective store's, which runs only
    // when a setup packet overtakes the hand-over) - first with the core
    // alone on its buses, then under the sixteen copies, which fetch and
    // store in the SRAMs the hand-over is fetched from.
    (void)detach<Device>();
    bool up = false;
    {
        InterruptGuard masked;   // init()'s bounded waits, and the line off before anything can enter
        up = UsbBlock::init<P>(clock);
        Nvic::disable(UsbBlock::irq_line);
    }
    const bool alone = up && !UsbBlock::pulled_up();
    const Spread offer0 = timed_runs([] { (void)UsbBlock::submit_in(0, {}); });
    const Spread stall0 = timed_runs([] { (void)UsbBlock::stall_control(); });
    Copies::arm(DmaPriority::high);
    Copies::prime();
    const Spread offer0_loaded = timed_runs([] { (void)UsbBlock::submit_in(0, {}); }, [] { Copies::pump(); });
    const Spread stall0_loaded = timed_runs([] { (void)UsbBlock::stall_control(); }, [] { Copies::pump(); });
    const uint32_t blocks = Copies::blocks();
    const bool copies_ok = Copies::settle_and_check();
    UsbBlock::release<P>();
    print(console, "  endpoint zero, the pull-up down (fewest to slowest of 64): the empty packet offered ",
          offer0.fewest - empty, " to ", offer0.slowest - empty, ", the stall ", stall0.fewest - empty, " to ",
          stall0.slowest - empty, crlf);
    print(console, "  under sixteen copies (", blocks, " blocks of 2 Kbytes): the empty packet ",
          offer0_loaded.fewest - empty, " to ", offer0_loaded.slowest - empty, ", the stall ",
          stall0_loaded.fewest - empty, " to ", stall0_loaded.slowest - empty, crlf);
    print(console, "  the hand-over's window at this clock: ", UsbBlock::handover_window_ns<SysClock>(),
          " ns alone, ", UsbBlock::handover_window_ns<SysClock>(copies_contention), " ns under these copies, ",
          UsbBlock::handover_window_ns<SysClock>(usb_gpdma_worst), " ns under the GPDMA's worst, against the host's ",
          usb_host_gap_ns, crlf);

    // THE VERDICTS: the slowest run of each timed path under the cost model's
    // figure for that path (stm32h5/usb.hpp's usb_path_cycles()), its
    // instructions counted in this image's release listing on the
    // stm32h562rg-release preset (the same on the VG; the counts beside each
    // path above, and in docs/stm32h5/usb.md); under the copies, the figure
    // plus the contention term for their four masters (usb_contention_cycles()).
    // Every bus of this stratum runs at SysClock::hz (stm32h5/clock.hpp), so
    // the model's HCLK and PCLK2 cycles add. The counter's two reads stay in
    // each run but for the empty run's fewest, which only lengthens what is
    // judged. A run over its figure says the model under-counts this chip -
    // and then the hand-over's window, the same model over the longest path,
    // is no bound.
    static_assert(apb_hz(SysClock{}, ApbBus::apb2) == SysClock::hz);
    constexpr auto bound = [](UsbPath p, UsbContention c) {
        const UsbPathCycles k = usb_path_cycles(p);
        return k.hclk + k.pclk + usb_contention_cycles(p, c);
    };
    bench.verdict("each 64-byte copy into and out of the packet memory, at its slowest of 64 runs, within the cost "
                  "model's figure for its path (bounds derived from the listing's counts)",
                  claimed && pma_wr16.slowest - empty <= bound(copy_in_path, usb_alone) &&
                      pma_rd16.slowest - empty <= bound(copy_out_path, usb_alone));
    bench.verdict("endpoint zero's empty packet and stall, timed with the pull-up down, at their slowest of 64 runs "
                  "within the model's figure for their paths: the hand-over's window figure is a bound at this clock",
                  alone && offer0.slowest - empty <= bound(offer0_path, usb_alone) &&
                      stall0.slowest - empty <= bound(stall0_path, usb_alone));
    bench.verdict("under the sixteen copies, the same paths at their slowest within the figure plus the contention "
                  "term for four masters of four-cycle transfers, and every copy exact",
                  alone && blocks >= Copies::count && copies_ok &&
                      offer0_loaded.slowest - empty <= bound(offer0_path, copies_contention) &&
                      stall0_loaded.slowest - empty <= bound(stall0_path, copies_contention));
    // The spare IN 5 given back, and the device back, by a fresh enumeration.
    const bool back = back_on_the_bus();
    bench.verdict("the device attaches and the host configures it again after the spare endpoint and endpoint "
                  "zero's runs", back);
    (void)quiet_port("after the re-enumeration");
}

// =============================================================================
// n - print never waits on the host
// =============================================================================
void tn_print() {
    // The bound of both verdicts: a print of the 64 characters below that
    // waits on nothing is its formatting and one refused or short write -
    // some 20 cycles a character scanned and a few hundred for the calls,
    // under 2 000 cycles, 8 us at 250 MHz - and an interrupt or two that may
    // land inside (the tick's, the UART's, the USB's: a few microseconds
    // each). 200 us is ten times that, and five times shorter than the
    // shortest wait a host can impose (one 1 ms frame).
    static constexpr char text[] = "0123456789012345678901234567890123456789012345678901234567890123";
    const bool was_up = configured();
    (void)detach<Device>();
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
    PortState last = PortState::open;
    for (int i = 0; i < 12; ++i) {
        t0 = Ruler::now();
        const PrintOutcome o = print(port, text);
        const uint32_t us = (Ruler::now() - t0) / cycles_per_us;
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
    // reads it - dropped by a detach, the session boundary's one loss.
    CdcPort::discard();
    const bool down = detach<Device>();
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
// y and k - echo (host-assisted)
// =============================================================================
void echo(bool load) {
    if (!require_configured() || !quiet_port("before the echo starts")) {
        return;
    }
    if (load) {
        Copies::arm(DmaPriority::high);
        Copies::prime();
    }
    load_on = load;
    print(console, "  echoing every byte for 10 s", load ? " under sixteen copies" : "",
          ": send a stream on the port now", crlf);
    const UsbCdcTallies p0 = CdcPort::tallies();
    const UsbBlockTallies b0 = UsbBlock::tallies();
    const uint32_t in0 = usb_meter.count();
    uint32_t echoed = 0;
    uint8_t buf[64];
    pump_window_ms(10'000u, [&] {
        if (load_on) {
            Copies::pump();
        }
        uint32_t n = 0;
        while (n < sizeof buf) {
            const std::optional<uint8_t> b = CdcPort::read_byte();
            if (!b) {
                break;
            }
            buf[n++] = *b;
        }
        echoed += write_all<CdcPort>(buf, n, 1'000'000u);
    });
    const bool flushed = pump_until([] { return CdcPort::tx_idle(); }, 1'000'000u).has_value();
    load_on = false;
    const uint32_t blocks = load ? Copies::blocks() : 0u;
    const bool copies_ok = !load || Copies::settle_and_check();
    const UsbCdcTallies p1 = CdcPort::tallies();
    const UsbBlockTallies b1 = UsbBlock::tallies();
    print(console, "  echoed ", echoed, " bytes (received ", p1.rx_bytes - p0.rx_bytes, ", sent ",
          p1.tx_bytes - p0.tx_bytes, "), ring overruns ", since(p1.overruns, p0.overruns), ", packet-memory overruns ",
          since(b1.overruns, b0.overruns), ", bus errors ", since(b1.errors, b0.errors), "; interrupts ",
          usb_meter.count() - in0, flushed ? "" : "; the host left the last echo untaken", crlf);
    bench.verdict("every byte received went back, no overrun (the host end judges the bytes)",
                  echoed > 0u && flushed && p1.rx_bytes - p0.rx_bytes == echoed && p1.tx_bytes - p0.tx_bytes == echoed &&
                      since(p1.overruns, p0.overruns) == 0u && since(b1.overruns, b0.overruns) == 0u);
    if (load) {
        print(console, "  copies: ", blocks, " blocks of 2 Kbytes while the port echoed", crlf);
        // Sixteen channels start a block whenever the loop finds them idle;
        // a 2-Kbyte block takes a few microseconds alone, so ten seconds
        // give the sixteen together far more than ten thousand blocks.
        bench.verdict("the copies ran throughout (more than 10000 blocks) and every last block is exact",
                      blocks > 10'000u && copies_ok);
    }
}
void ty_echo() { echo(false); }
void tk_echo_loaded() { echo(true); }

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
          " dtr=", CdcPort::line_state().dtr, "; 10 s for the host to open the port at another rate and raise DTR",
          crlf);
    pump_window_ms(10'000u, [] {});
    const UsbLineCoding after = CdcPort::line_coding();
    const UsbCdcTallies t1 = CdcPort::tallies();
    const UsbLineState line = CdcPort::line_state();
    print(console, "  then: ", after.baud, "/", after.data_bits, "/", after.parity, "/", after.stop_bits,
          " dtr=", line.dtr, " rts=", line.rts, " coding changes +", since(t1.coding_changes, t0.coding_changes),
          ", line state changes +", since(t1.line_state_changes, t0.line_state_changes), crlf);
    bench.verdict("the host's SET_LINE_CODING landed through the control data stage: 19200 7E2 reads back",
                  since(t1.coding_changes, t0.coding_changes) >= 1u && after.baud == 19200u &&
                      after.data_bits == 7u && after.parity == 2u && after.stop_bits == 2u);
    bench.verdict("the host's SET_CONTROL_LINE_STATE landed: DTR raised",
                  since(t1.line_state_changes, t0.line_state_changes) >= 1u && line.dtr);
}

// =============================================================================
// v and l - throughput (host-assisted)
// =============================================================================
void throughput(bool load) {
    if (!require_configured() || !quiet_port("before the stream starts")) {
        return;
    }
    if (load) {
        Copies::arm(DmaPriority::high);
        Copies::prime();
    }
    load_on = load;
    print(console, "  device -> host for 3 s", load ? " under sixteen copies" : "",
          ", from the port's open: read it now", crlf);
    if (!wait_host_open()) {
        load_on = false;
        bench.verdict("the host opens the port (DTR) within five seconds", false);
        return;
    }
    uint8_t pattern[64];
    uint8_t next = 0;
    const CdcPortWrites writes =
        cdc_port_write_costs<CdcPort, CdcPlatform, Ruler, UsbBlock::LineGuard>(next, usb_meter, pump_load);
    print_port_writes(console, writes);
    bench.verdict("every write from idle was taken whole and took no guard: the port's program side never masks "
                  "interrupts",
                  writes.all_taken && writes.writes == 32u && writes.guards == 0u);
    // THE PASS EACH WRITE'S PEND RAISED, judged so that the split figures
    // above stand on passes that ran. `unpassed` must be 0: each write from
    // idle pends (nothing in flight once tx_idle() held, util/usb/
    // cdc_port.hpp's nudge()), the pend waits behind the LineGuard, and the
    // guard's end takes the vector before the next instruction (the ISER
    // store, a DSB and an ISB: stm32h5/usb.hpp's LineGuard), ahead of the
    // meter's two reads. At most 5 entries beyond one a window
    // (`passes` <= writes + 5): the IN completion of the packet a pass hands
    // over needs that packet on the wire, 64 bytes at 12 Mbit/s, over 42 us,
    // while the window closes the few instructions after the pass - later
    // only by the other handlers that run there, which would need over
    // 10 000 cycles at 240 or 250 MHz to let the completion in - so only an
    // entry the host raises unasked lands in a window: one control
    // transfer, five entries at most (the count over the pour below). And a
    // pass that ran handed the 64 bytes to the controller: at least sixteen
    // word loads from the ring and sixteen word stores into the controller's
    // memory, a cycle each at the least, so `pass_least` >= 32 over the
    // windows that saw exactly one entry - at least 27 of the 32 by the bound
    // just given.
    bench.verdict("every write's pend raised its pass before the window closed, at most 5 entries more, and each "
                  "single pass handed the packet over (32 cycles at least)",
                  writes.writes == 32u && writes.unpassed == 0u && writes.passes <= 32u + 5u &&
                      writes.pass_most != 0u && writes.pass_least >= 32u);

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
    const UsbBlockTallies e0 = UsbBlock::tallies();
    const uint32_t in_entries0 = usb_meter.count();
    const uint32_t in_cycles0 = usb_meter.cycles();
    uint32_t poured = 0;
    (void)wait_until<Ruler>(   // the window's end is the time-out: the condition is never true
        [&] {
            for (uint8_t i = 0; i < 64u; ++i) {
                pattern[i] = static_cast<uint8_t>(next + i);
            }
            if (load_on) {
                Copies::pump();
            }
            const uint32_t took = write_all<CdcPort>(pattern, 64u, 100'000u);
            next = static_cast<uint8_t>(next + took);
            poured += took;
            return false;
        },
        3'000'000u);
    const bool flushed = pump_until([] { return CdcPort::tx_idle(); }, 1'000'000u).has_value();
    const UsbCdcTallies p1 = CdcPort::tallies();
    const UsbBlockTallies e1 = UsbBlock::tallies();
    const uint32_t sent = p1.tx_bytes - p0.tx_bytes;
    const uint32_t in_entries = usb_meter.count() - in_entries0;
    const uint32_t in_errors = since(e1.errors, e0.errors);
    const uint32_t in_cycles = usb_meter.cycles() - in_cycles0;
    const uint32_t write_pends = since(p1.write_pends, p0.write_pends);
    print(console, "  sent ", sent, " bytes in 3 s: ", sent / 3000u, " KB/s, the writes pended the vector ",
          write_pends, " times, bus errors ", in_errors, flushed ? "" : "; the host left the last packet untaken",
          crlf);
    print_vector_cost(console, sent, in_entries, in_cycles);
    // THE RATE IS THE HOST'S, so it is printed and not judged: USB 2.0
    // guarantees a bulk endpoint no bandwidth (5.8.4), and the PC's
    // schedule - what else its controller serves - moved this figure from
    // some 960 KB/s to 644 between two runs of one image. What the device
    // decides is whether it keeps up: the vector's cycles a packet, judged
    // against the packet's own time on the wire. A 64-byte data packet is at
    // least 68 bytes on the bus (SYNC, PID, the data, CRC16), 544 bits, 45 us
    // at 12 Mbit/s (packet_wire_us) - the least a packet occupies, token and
    // handshake aside - so a vector under it per packet never paces the bus.
    print(console, "  the rate, the host's: ", sent / 3000u, " KB/s, ", (sent / 3000u) * 100u / bus_bulk_kbs,
          " per cent of the bus's ", bus_bulk_kbs, " KB/s", crlf);
    const uint32_t in_packets_poured = (sent + 63u) / 64u;
    bench.verdict("the host took the pour and its last packet, and the vector's cycles a packet stay under one "
                  "packet's time on the wire (45 us): the device never paced the bus",
                  sent != 0u && flushed && in_cycles / in_packets_poured < packet_wire_us * cycles_per_us);
    print(console, "  the writes took ", poured, " bytes", idle_before ? "" : "; the port was not idle at the start",
          crlf);
    bench.verdict("the counting stream is exact on the device's side: the port handed the controller every byte the "
                  "writes took and no other, the pattern going on from what each write took",
                  idle_before && flushed && sent == poured);
    // THE VECTOR'S COUNT OVER THE POUR, against `in_packets`, (sent + 63) /
    // 64, the fewest packets that carry `sent`.
    //
    // At least one entry a packet: the bulk IN is single buffered, and the
    // port hands it its next packet only from the completion of the last,
    // after take_events() has cleared that completion's VTTX; the next
    // completion needs that packet on the wire, some 45 us, and a pass takes
    // a few, so no entry sees two completions of it.
    //
    // At most the packets plus every entry a pend can add plus 8: a write
    // that published bytes with no packet in flight pended the vector once
    // (`write_pends`; a pend that lands while the line is already pending
    // adds nothing); the zero-length packet that closes a pour ending on a
    // full packet (1); a packet and its zero-length one still in flight at
    // the start (2); and one control transfer a host may send unasked, five
    // entries at most under the active-object device (util/usb/usb_device.hpp's
    // take_bus(), take_completions() and carry_out_answer(): a control write
    // with a data stage enters for the setup packet, the pend that arms the
    // data stage, the data
    // packet, the pend that offers the status stage and the status stage's
    // completion). And one entry for each bus error the block flagged in the
    // window at most (`in_errors`: ISTR.ERR, which CNTR.ERRM unmasks - a
    // packet the host saw with a bad CRC, a bit-stuffing or framing error or
    // no answer, and retried; UsbBlock's error tally counts each time the
    // vector finds the flag, so it is at least the entries the flag caused -
    // 16 bits wide like the pends' and read the same way).
    //
    // `write_pends` is the difference of two readings of a 16-bit tally
    // (kernel/shared.hpp's since(), modulo 65536), true while fewer than
    // 65536 pends fall between them. A write pends only with no packet in
    // flight, and the vector it raises puts the bytes just published in
    // flight, so between two pends a packet completes: pends <= packets + 1.
    // Writes publish only inside the 3 s window - the flush after it writes
    // nothing - and 3 s span at most 3001 frames of at most 19 bulk packets
    // of 64 bytes (the bus's figure above): 57 019 packets, 57 020 pends,
    // under 65 536.
    const uint32_t in_packets = (sent + 63u) / 64u;
    bench.verdict("the vector entered once for each packet poured at least, and at most once more for each pend "
                  "and each bus error and 8 more",
                  flushed && in_packets != 0u && in_entries >= in_packets &&
                      in_entries <= in_packets + write_pends + in_errors + 8u);

    print(console, "  host -> device: write the port now, the two seconds count from the first byte", crlf);
    const bool started = pump_until(
                             [] {
                                 if (load_on) {
                                     Copies::pump();
                                 }
                                 return CdcPort::read_byte().has_value();
                             },
                             5'000'000u)
                             .has_value();
    // The meter read before the byte count: an entry between the two is
    // counted with no bytes, never bytes with no entry.
    const uint32_t out_entries0 = usb_meter.count();
    const uint32_t out_cycles0 = usb_meter.cycles();
    const UsbCdcTallies q0 = CdcPort::tallies();
    const UsbBlockTallies b0 = UsbBlock::tallies();
    uint32_t drained = 0;
    (void)wait_until<Ruler>(   // the window's end is the time-out: the condition is never true
        [&] {
            const RxRun run = CdcPort::read_span();
            drained += static_cast<uint32_t>(run.bytes.size());
            (void)CdcPort::consume(static_cast<uint32_t>(run.bytes.size()));
            pump_load();
            return false;
        },
        2'000'000u);
    const UsbCdcTallies q1 = CdcPort::tallies();
    const UsbBlockTallies b1 = UsbBlock::tallies();
    const uint32_t got = q1.rx_bytes - q0.rx_bytes;
    const uint32_t out_entries = usb_meter.count() - out_entries0;
    const uint32_t out_cycles = usb_meter.cycles() - out_cycles0;
    const uint32_t read_pends = since(q1.read_pends, q0.read_pends);
    load_on = false;
    const uint32_t blocks = load ? Copies::blocks() : 0u;
    const bool copies_ok = !load || Copies::settle_and_check();
    print(console, "  received ", got, " bytes in 2 s: ", got / 2000u, " KB/s, drained ", drained, ", ring overruns ",
          since(q1.overruns, q0.overruns), ", packet-memory overruns ", since(b1.overruns, b0.overruns),
          ", the reads pended the vector ", read_pends, " times", started ? "" : "; no first byte within 5 s", crlf);
    print_vector_cost(console, got, out_entries, out_cycles);
    // The rate is the host's here too, printed; the device decides that no
    // byte is lost and that its vector keeps up, judged as the pour's.
    print(console, "  the rate, the host's: ", got / 2000u, " KB/s, ", (got / 2000u) * 100u / bus_bulk_kbs,
          " per cent of the bus's ", bus_bulk_kbs, " KB/s", crlf);
    const uint32_t out_packets_taken = (got + 63u) / 64u;
    bench.verdict("the device took the host's bytes with no overrun, ring or packet memory, and the vector's "
                  "cycles a packet stay under one packet's time on the wire (45 us)",
                  started && got != 0u && since(q1.overruns, q0.overruns) == 0u &&
                      since(b1.overruns, b0.overruns) == 0u &&
                      out_cycles / out_packets_taken < packet_wire_us * cycles_per_us);
    // THE VECTOR'S COUNT OVER THE DRAIN, against `out_packets`, (got + 63) /
    // 64, the fewest packets that carry `got`.
    //
    // At least one entry for every two packets: the bulk OUT is double
    // buffered, a report carries one completion of its register, and the
    // device takes up to out_slots (2) reports a pass, the second when the
    // controller answers `more` - a second completion that landed during the
    // first's service. So a pass serves two packets at most.
    //
    // At most the packets, plus each pend a read made when it freed a
    // packet's room behind a credit standing unarmed (`read_pends`), plus 9:
    // the entries in the gap between the two reads at each end, two at each
    // since two credits stand armed (4), and one control transfer a host may
    // send unasked, five at most (counted above); and one for each bus error
    // in the window, as above (`out_errors`). The host writes whole
    // packets (4096-byte blocks); a host that sent short packets would raise
    // the count above it.
    //
    // `read_pends`, like `write_pends`, is a 16-bit tally's difference, true
    // under 65536. A read pends only while a credit stands unarmed, and the
    // vector it raises arms it, so between two pends a packet completes and
    // takes a credit: pends <= packets + 1. The window is 2 s, at most 2001
    // frames of at most 19 packets: 38 019 packets, 38 020 pends, under
    // 65 536.
    const uint32_t out_packets = (got + 63u) / 64u;
    const uint32_t out_errors = since(b1.errors, b0.errors);
    print(console, "  bus errors over the drain ", out_errors, crlf);
    bench.verdict("the vector entered at least once for every two packets drained, and at most once for each "
                  "packet, once more for each pend and each bus error and 9 more",
                  started && out_packets != 0u && 2u * out_entries >= out_packets &&
                      out_entries <= out_packets + read_pends + out_errors + 9u);
    if (load) {
        print(console, "  copies: ", blocks, " blocks of 2 Kbytes during the two phases", crlf);
        bench.verdict("the copies ran throughout (more than 5000 blocks) and every last block is exact",
                      blocks > 5'000u && copies_ok);
    }
    judge_worst_answer();
}
void tv_throughput() { throughput(false); }
void tl_throughput_loaded() { throughput(true); }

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
    // Nothing is read for two seconds: the receive ring fills, the port
    // stops arming the endpoint, the double buffer's grant is withheld and
    // the host is NAKed - USB's own flow control, which costs no byte.
    const uint32_t rx0 = CdcPort::tallies().rx_bytes;
    const Tally overruns0 = CdcPort::tallies().overruns;
    pump_us(2'000'000);
    const uint8_t armed = UsbBlock::out_armed(ep_out);
    const uint32_t held = CdcPort::tallies().rx_bytes - rx0;
    print(console, "  after the 2 s pause: ", held, " bytes taken in of a ", CdcPort::rx_capacity(),
          "-byte ring, the endpoint holds ", armed, " credits", crlf);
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
    // each armed one, two at most (util/usb/cdc_port.hpp): the ring stops
    // taking between capacity - 2 x 64 and capacity.
    bench.verdict("with nobody reading, the ring took one ringful (capacity - 128 .. capacity) and the endpoint "
                  "ran out of credits - the host saw NAKs from there on",
                  armed == 0u && held >= CdcPort::rx_capacity() - 128u && held <= CdcPort::rx_capacity());
    bench.verdict("every byte followed the last through the NAK window: a NAK costs no byte, and no gap",
                  got > 0u && breaks == 0u && gaps == 0u);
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
    const uint32_t ins0 = Delayed<CdcPort>::in_completions;
    uint8_t buf[64];
    uint8_t next = 0;
    const uint32_t t0 = Ruler::now();
    uint32_t sent = 0;
    while (sent < run) {
        const uint32_t want = run - sent < sizeof buf ? run - sent : sizeof buf;
        for (uint32_t i = 0; i < want; ++i) {
            buf[i] = next++;
        }
        const uint32_t written = write_all<CdcPort>(buf, want, 3'000'000u);
        sent += written;
        if (written != want) {
            break;   // the host stopped taking: the count below says so
        }
    }
    const bool idle = pump_until([] { return CdcPort::tx_idle(); }, 1'000'000u).has_value();
    const uint32_t took = (Ruler::now() - t0) / cycles_per_us;
    const uint32_t ins = Delayed<CdcPort>::in_completions - ins0;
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
// u - what the double buffer is worth (host-assisted)
// =============================================================================
/// Two seconds of the host's writes counted from its first byte, the vector
/// held `vector_us` before the device runs and the port `port_us` at each
/// packet: the bytes received.
template <typename Q>
uint32_t count_writes(uint32_t vector_us, uint32_t port_us) {
    vector_spin = vector_us * cycles_per_us;
    Delayed<Q>::spin = port_us * cycles_per_us;
    Delayed<Q>::watched = 0;
    Delayed<Q>::granted = 0;
    Delayed<Q>::watch = port_us != 0u;
    // Eight seconds for the host's first byte; a host that never writes
    // leaves the count at zero, which the verdicts judge.
    (void)pump_until([] { return Q::read_byte().has_value(); }, 8'000'000u);
    const uint32_t rx0 = Q::tallies().rx_bytes;
    pump_window_ms(2'000u, [] {
        const RxRun run = Q::read_span();
        (void)Q::consume(static_cast<uint32_t>(run.bytes.size()));
    });
    vector_spin = 0;
    Delayed<Q>::spin = 0;
    Delayed<Q>::watch = false;
    return Q::tallies().rx_bytes - rx0;
}

/// Letters u's and o's device on the bus: the one-port device detached,
/// the vector switched, the second attached and configured.
bool shared_on_the_bus() {
    (void)detach<Device>();
    shared_mode.store(1u);
    return attach<SharedDevice>() &&
           pump_until([] { return configured<SharedDevice, SharedPort>(); }, configure_budget_us).has_value();
}

void tu_shared() {
    const bool up = shared_on_the_bus();
    const bool folded = !UsbBlock::double_buffered(usb_ep_out(2)) &&
                        UsbBlock::register_of(usb_ep_out(2)) == UsbBlock::register_of(usb_ep_in(2));
    print(console, "  the bulk pair on one number: configured=", up, ", OUT 2 double-buffered=",
          UsbBlock::double_buffered(usb_ep_out(2)), ", OUT and IN in register ", UsbBlock::register_of(usb_ep_out(2)),
          "/", UsbBlock::register_of(usb_ep_in(2)), "; write the port for the whole letter", crlf);
    if (up) {
        (void)port_quiet<SharedPort>();   // a previous session's gap taken: the counts are this letter's
    }
    // Every tally counts from the image's start, never cleared, and the
    // device detaches and attaches inside this letter: each verdict judges a
    // difference across that, from snapshots taken here.
    const UsbBlockTallies b0 = UsbBlock::tallies();
    const UsbCdcTallies s0 = SharedPort::tallies();
    const UsbCdcTallies c0 = CdcPort::tallies();
    const uint32_t single = count_writes<SharedPort>(0, 0);
    const uint32_t single_vector = count_writes<SharedPort>(20, 0);
    const uint32_t single_port = count_writes<SharedPort>(0, 20);
    const uint32_t single_watched = Delayed<SharedPort>::watched;
    const uint32_t single_granted = Delayed<SharedPort>::granted;
    const bool shared_clean = since(SharedPort::tallies().overruns, s0.overruns) == 0u;
    const bool back = back_on_the_bus();
    if (back) {
        (void)port_quiet<CdcPort>();
    }
    const uint32_t dbl = count_writes<CdcPort>(0, 0);
    const uint32_t dbl_vector = count_writes<CdcPort>(20, 0);
    const uint32_t dbl_port = count_writes<CdcPort>(0, 20);
    const uint32_t dbl_watched = Delayed<CdcPort>::watched;
    const uint32_t dbl_granted = Delayed<CdcPort>::granted;
    const UsbBlockTallies b1 = UsbBlock::tallies();
    print(console, "  host -> device, KB/s over 2 s each: single-buffered ", single / 2000u, ", the vector held 20 us ",
          single_vector / 2000u, ", the port held 20 us ", single_port / 2000u, "; double-buffered ", dbl / 2000u,
          ", the vector held 20 us ", dbl_vector / 2000u, ", the port held 20 us ", dbl_port / 2000u,
          "; packet-memory overruns ", since(b1.overruns, b0.overruns), crlf);
    bench.verdict("the port's default numbers fold the OUT into the IN's register, single-buffered, and the port "
                  "carries bytes with no overrun",
                  up && folded && single > 0u && shared_clean && since(b1.overruns, b0.overruns) == 0u);
    bench.verdict("the double-buffered port is configured again and carries bytes, unheld and with the vector "
                  "held 20 us",
                  back && dbl > 0u && dbl_vector > 0u && since(CdcPort::tallies().overruns, c0.overruns) == 0u);
    // The mechanism, judged where the device decides it: both re-grant
    // inside the vector's service, before the port runs - the double buffer
    // at the service's first store, the single buffer once its packet is in
    // the driver's copy (the second credit recorded, stm32h5/usb.hpp's file
    // header) - so a port held 20 us at each packet adds nothing to the NAK
    // window of either. Read at the port's entry, before its hold, on every
    // packet of the held runs (Delayed's `granted`): the next reception
    // already given to the host, or the next packet already in, which only
    // a grant lets in. The rates the holds leave are the host's schedule as
    // much as the device's, so they are printed as ratios and not judged.
    print(console, "  held in the port, the rate kept: single ", single == 0u ? 0u : single_port * 100u / single,
          " per cent, double ", dbl == 0u ? 0u : dbl_port * 100u / dbl, " per cent (the host's schedule, printed); "
          "the next reception granted at the port's entry: single ", single_granted, " of ", single_watched,
          ", double ", dbl_granted, " of ", dbl_watched, crlf);
    bench.verdict("held 20 us in the port, every packet the port took found its next reception already granted, "
                  "single and double buffer: both re-grant before the port runs",
                  single_watched != 0u && dbl_watched != 0u && single_granted == single_watched &&
                      dbl_granted == dbl_watched);
}

// =============================================================================
// o - the single-buffered OUT's bytes (host-assisted)
// =============================================================================
void to_single_bytes() {
    const bool up = shared_on_the_bus();
    const uint8_t r = UsbBlock::register_of(usb_ep_out(2));
    const bool single = up && !UsbBlock::double_buffered(usb_ep_out(2)) && r == UsbBlock::register_of(usb_ep_in(2));
    print(console, "  the bulk pair on one number: configured=", up, ", single-buffered=", single,
          "; write a counting pattern (0,1,2,... modulo 256) on the port now: every byte compared for 10 s", crlf);
    if (up) {
        (void)port_quiet<SharedPort>();
    }
    const UsbBlockTallies b0 = UsbBlock::tallies();
    const UsbCdcTallies s0 = SharedPort::tallies();   // never cleared: the letter's difference is judged
    // THE HOLD. The port is held 100 us at each packet, inside the vector,
    // after the controller's service has re-granted the reception (the second
    // credit) and before the port re-arms: the host offers a packet every
    // 67 us or so and one is some 45 us on the wire, so the next packet
    // completes inside most holds, and the port's re-arm then meets its
    // completion standing unserved (VTRX). The controller must record that
    // credit and not grant it (stm32h5/usb.hpp): a grant would let the packet
    // after it land in the same buffer before the service read it, and the
    // counting pattern would break.
    Delayed<SharedPort>::held = 0;
    Delayed<SharedPort>::stood = 0;
    // Eight seconds for the host's open and first byte; a host that never
    // writes leaves the count the verdict judges at zero.
    std::optional<uint8_t> first;
    (void)pump_until(
        [&first] {
            first = SharedPort::read_byte();
            return first.has_value();
        },
        8'000'000u);
    Delayed<SharedPort>::spin = 100u * cycles_per_us;
    uint8_t expected = first ? static_cast<uint8_t>(*first + 1u) : uint8_t{0};
    uint32_t got = first ? 1u : 0u;
    uint32_t breaks = 0;
    uint32_t gaps = 0;
    if (first) {
        pump_window_ms(10'000u, [&] {
            const RxRun run = SharedPort::read_span();
            gaps += run.after_gap ? 1u : 0u;
            for (const uint8_t b : run.bytes) {
                if (b != expected) {
                    ++breaks;
                }
                expected = static_cast<uint8_t>(b + 1u);
            }
            got += static_cast<uint32_t>(run.bytes.size());
            (void)SharedPort::consume(static_cast<uint32_t>(run.bytes.size()));
        });
    }
    Delayed<SharedPort>::spin = 0;
    const uint32_t held = Delayed<SharedPort>::held;
    const uint32_t stood = Delayed<SharedPort>::stood;
    const UsbBlockTallies b1 = UsbBlock::tallies();
    const uint16_t ring_overruns = since(SharedPort::tallies().overruns, s0.overruns);
    const bool clean = ring_overruns == 0u && since(b1.overruns, b0.overruns) == 0u;
    const bool back = back_on_the_bus();
    print(console, "  compared ", got, " bytes (", got / 10'000u, " KB/s), ", breaks,
          " breaks in the counting pattern, ", gaps, " gaps; ", held, " packets held, a completion standing at the "
          "re-arm in ", stood, "; overruns ring ", ring_overruns, " packet memory ",
          since(b1.overruns, b0.overruns), "; the one-port device back=", back, crlf);
    bench.verdict("the port's default numbers give a single-buffered OUT sharing the IN's register", single);
    // No floor on the bytes, which are the host's schedule: the verdict
    // below asks that at least one held packet met the next standing (the
    // case the letter is for), and this one that every byte compared,
    // however many the host sent, followed the last.
    bench.verdict("every byte compared followed the last: no break, no gap, no overrun",
                  got != 0u && breaks == 0u && gaps == 0u && clean);
    bench.verdict("a completion stood unserved at the port's re-arm (the hold did its work) and the bytes say the "
                  "re-arm was never granted over it",
                  stood > 0u && breaks == 0u);
    bench.verdict("the double-buffered port is configured again", back);
}

// =============================================================================
// s - the host's suspend, and the device's remote wake-up (host-assisted)
// =============================================================================
void ts_suspend() {
    if (!require_configured()) {
        return;
    }
    const UsbDeviceTallies t0 = Device::tallies();
    print(console, "  20 s for the host to let the port suspend (runtime autosuspend, the port closed)", crlf);
    uint32_t suspended_at = 0;
    const uint32_t s0 = P::now();
    (void)wait_ticks<P>(
        [&] {
            pump();
            if (since(Device::tallies().suspends, t0.suspends) != 0u && Device::state().suspended &&
                UsbBlock::suspended()) {
                suspended_at = P::now() - s0;
                return true;
            }
            return false;
        },
        20'000u);
    const bool rdy = UsbBlock::suspend_effective();
    const bool closed = CdcPort::tx_state() == PortState::closed;
    const uint16_t frame_frozen = UsbBlock::frame();
    pump_us(500'000);
    const bool frozen = UsbBlock::frame() == frame_frozen && UsbBlock::suspended();
    print(console, "  suspended at ", suspended_at, " ms (0 = never), SUSPRDY ", rdy, ", the port closed ", closed,
          ", the frame number held ", frozen, ", the idle path's look ",
          static_cast<uint8_t>(Device::sleep_ceiling()), crlf);
    bench.verdict("the host's suspend reaches the device: SUSP, SUSPEN set, SUSPRDY confirmed, no frames for "
                  "500 ms, the device reading suspended and its port closed",
                  suspended_at != 0u && rdy && frozen && closed &&
                      Device::sleep_ceiling() == SleepDepth{UsbBlock::suspended_ceiling});
    if (suspended_at == 0u) {
        return;
    }
    // Remote wake-up: L2RES for 5 ms, inside 61.6.1's 1..15 ms.
    UsbBlock::remote_wakeup(true);
    pump_us(5'000);
    UsbBlock::remote_wakeup(false);
    const auto took = pump_until([] { return !UsbBlock::suspended() && UsbBlock::locked(); }, 1'000'000u);
    const bool awake = pump_until([] { return !Device::state().suspended && configured(); }, 100'000u).has_value();
    const UsbDeviceTallies t1 = Device::tallies();
    print(console, "  resume signalled 5 ms: awake=", !UsbBlock::suspended(), " locked=", UsbBlock::locked(),
          " after ", shown(took), " us; resumes +", since(t1.resumes, t0.resumes), ", the device suspended=",
          Device::state().suspended, ", configured=", configured(), crlf);
    bench.verdict("the device's resume signalling wakes the host, which resumes the bus: WKUP, frames again, the "
                  "device no longer suspended, the configuration kept and the port open again",
                  took.has_value() && awake && since(t1.resumes, t0.resumes) != 0u &&
                      CdcPort::tx_state() != PortState::closed);
}

// =============================================================================
// r - release() and a CRS the program started
// =============================================================================
/// The CRS running against the LSE (stm32h5/crs.hpp), as a program does for
/// another user of the HSI48: the oscillator started, then the loop.
bool crs_on_the_lse() {
    Rcc::hsi48_enable(true);
    return Rcc::hsi48_wait_ready() &&
           Crs::start({.sync = CrsSync::lse,
                       .reload = crs_reload_for(board::lse_hz),
                       .felim = crs_felim_for(crs_reload_for(board::lse_hz) + 1u, hsi48_trim_step_ppm)});
}

void tr_release() {
    if (!pump_until([] { return Rcc::lse_ready(); }, 3'000'000u)) {
        bench.verdict("the LSE runs (the CRS's reference here)", false);
        return;
    }
    // The device's detach is release(); then a release() called by hand on
    // the block it gave back (a bench construct: main context, the line
    // disabled, the block's clock gated - its writes land nowhere).
    (void)detach<SharedDevice>();
    shared_mode.store(0u);
    (void)detach<Device>();
    const uint32_t sel_released = Rcc::kernel_clock(4, usb_select_pos, 2);
    const bool crs_after_ours = Crs::running();
    // The program's own CRS, then a release() with nothing to give back.
    const bool mine = crs_on_the_lse();
    UsbBlock::release<P>();
    const bool kept_over_a_second = mine && Crs::running();
    print(console, "  after the detach's release(): USBSEL ", sel_released, ", the CRS ",
          crs_after_ours ? "running" : "stopped", "; a CRS started on the LSE by the program, release() called again: ",
          kept_over_a_second ? "still running" : "STOPPED", crlf);
    bench.verdict("release() leaves USBSEL at no clock and the CRS the driver started stopped, and called again it "
                  "leaves alone a CRS the program started since",
                  sel_released == 0u && !crs_after_ours && kept_over_a_second);
    if constexpr (usb_kernel != UsbKernel::hsi48) {
        // The CRS is the program's, the USB on a PLL: attached, then detached.
        const bool up = attach<Device>();
        const bool beside = Crs::running();
        (void)detach<Device>();
        const CrsStatus s0 = Crs::status();
        Crs::clear();
        pump_us(1'000);
        const CrsStatus s = Crs::status();
        print(console, "  the device attached on a PLL beside it ", up ? "ok" : "FAILED", ", the CRS ",
              beside ? "running" : "STOPPED", "; after its detach ", Crs::running() ? "running" : "STOPPED",
              ", SYNC seen before ", s0.sync_ok || s0.sync_warn, " and after ", s.sync_ok || s.sync_warn, crlf);
        bench.verdict("the USB on a PLL attached and detached leaves the program's CRS running, its SYNCs coming",
                      up && beside && Crs::running() && (s.sync_ok || s.sync_warn));
    }
    Crs::stop();
    Rcc::hsi48_enable(false);
    bench.verdict("the device attaches and the host configures it again", back_on_the_bus());
}

// =============================================================================
// q - "configured" against the host's SET_CONFIGURATION
// =============================================================================

/// The packet endpoint zero offers on IN: STATTX reads VALID (11) from
/// the device's offer until the host's IN token takes it, which sets NAK
/// (RM0481 61.6.7, STATTX), and COUNT_TX in register 0's transmit
/// descriptor, the first word of the packet memory, bits 25:16 (61.6.7's
/// USB_CHEP_TXRXBD_n), is its length.
bool ep0_offered() { return (UsbBlock::chep(0) & usb_chep_stattx) == usb_chep_stattx; }
uint32_t ep0_offered_length() { return (reinterpret_cast<volatile uint32_t*>(usb_pma_base)[0] >> 16) & 0x3FFu; }

/// One attach through every letter's way back, the answer judged: whether
/// SET_CONFIGURATION's status stage was still owed when back_on_the_bus()
/// answered. Owed, unambiguously: endpoint zero offering an empty packet
/// with no setup packet counted since the last poll that read the device
/// unconfigured - an empty packet offered after a later setup packet is
/// that request's status, and a packet with bytes a later request's data,
/// both meaning the host had finished SET_CONFIGURATION.
struct ConfigAttach {
    bool back;     ///< configured within the budget
    bool owed;     ///< the status stage still owed at the answer
};
ConfigAttach config_attach() {
    (void)detach<Device>();
    (void)detach<SharedDevice>();
    shared_mode.store(0u);
    ConfigAttach a{};
    if (!attach<Device>()) {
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
    a.owed = a.back && ep0_offered() && ep0_offered_length() == 0u &&
             Device::tallies().setups.n == setups_unconfigured;
    return a;
}

/// back_on_the_bus() - every letter's way back - returns at configured():
/// the device's state CONFIGURED and its port open. The device reads
/// CONFIGURED once the host has taken SET_CONFIGURATION's status stage
/// (util/usb/usb_device.hpp), so a letter that leaves the bus at once -
/// letter n's detach behind letter r's way back, in the all-key's order -
/// leaves after the host's request is over, never inside it (where the
/// host fails the request: its log reads "can't set config #1"). Ten
/// attaches the way back makes them, each answer judged (config_attach());
/// five then wait for the configuration's status stage to be taken where
/// it was owed (at most 50 ms: USB 2.0 9.2.6.4's limit), five leave the
/// bus at once, as letter n does.
void tq_config_window() {
    constexpr uint8_t runs = 5;
    uint8_t owed = 0;
    uint8_t back = 0;
    for (uint8_t i = 0; i < runs; ++i) {
        const ConfigAttach a = config_attach();
        back = static_cast<uint8_t>(back + (a.back ? 1u : 0u));
        owed = static_cast<uint8_t>(owed + (a.owed ? 1u : 0u));
        if (a.owed) {
            (void)pump_until([] { return !ep0_offered(); }, 50'000u);
        }
    }
    for (uint8_t i = 0; i < runs; ++i) {
        const ConfigAttach a = config_attach();
        (void)detach<Device>();   // letter n's first act
        back = static_cast<uint8_t>(back + (a.back ? 1u : 0u));
        owed = static_cast<uint8_t>(owed + (a.owed ? 1u : 0u));
    }
    print(console, "  ", back, " of ", 2u * runs, " attaches configured, SET_CONFIGURATION's status stage still owed "
          "at the answer in ", owed, " (the host's log names each such attach the five left at once)", crlf);
    bench.verdict("every attach configured within the budget", back == 2u * runs);
    bench.verdict("when back_on_the_bus() answers, the host's SET_CONFIGURATION is over: its status stage owed in none "
                  "of ten attaches",
                  owed == 0u);
    const bool again = back_on_the_bus();
    pump_us(100'000u);
    bench.verdict("the device attached and configured again", again);
    (void)quiet_port("after the attaches");
}

// =============================================================================
// p - a Stop with the device configured
// =============================================================================
void tp_stop() {
    if (!require_configured()) {
        return;
    }
    using Site = Stm32h5SleepSite<SysClock>;
    using Wake = Lptim<2>;
    const UsbDeviceTallies t0 = Device::tallies();
    const UsbBlockTallies b0 = UsbBlock::tallies();
    bool stopped = false;
    bool restored = false;
    bool crs_kept = false;
    uint32_t cr_woke = 0;
    uint8_t tries = 0;
    // A 5 ms Stop at SVOS3, ended by LPTIM2 on the LSE; a USB event pending
    // at the WFI lets it fall through, so it is tried again until STOPF says
    // the chip stopped. The device holds the idle path above Stop while it is
    // attached (its sleep ceiling); this explicit site is the bench's.
    Ticker::pause();
    while (!stopped && tries < 20u) {
        ++tries;
        Wake::init();
        Wake::kernel_clock(LptimClock::lse);
        const bool armed = lptim_bring_up<Wake>({.prescaler = LptimPrescaler::div1}, LptimFlag::arrm, 164u) &&
                           Wake::wake_line(true) && Wake::start_continuous();
        (void)console_drain<Ruler, Serial>();
        Nvic::clear_pending(Wake::irq());
        Nvic::enable(Wake::irq());
        SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
        Pwr::clear_mode_flags();
        __disable_irq();
        (void)Pwr::arm(PwrMode::stop, StopConfig{});
        __DSB();
        __WFI();
        cr_woke = RCC->CR;
        (void)Pwr::arm(PwrMode::sleep);
        restored = Site::resume_clock();
        __enable_irq();
        stopped = armed && Pwr::stop_flag();
        Nvic::disable(Wake::irq());
        Wake::release();
    }
    crs_kept = Crs::running();
    const bool hsi48_off = !Rcc::hsi48_ready();
    const bool still = configured();
    // FNR stands through the Stop and takes the host's number at the next
    // SOF: two milliseconds put the window after that jump. The tick is
    // paused, so these spans are the cycle counter's alone.
    spin_us<Ruler>(2'000);
    const uint16_t f0 = UsbBlock::frame();
    spin_us<Ruler>(20'000);
    const uint16_t frames_off = static_cast<uint16_t>((UsbBlock::frame() - f0) & 0x7FFu);
    if constexpr (usb_kernel == UsbKernel::hsi48) {
        Rcc::hsi48_enable(true);
        (void)Rcc::hsi48_wait_ready();
    }
    spin_us<Ruler>(2'000);
    const uint16_t f1 = UsbBlock::frame();
    spin_us<Ruler>(20'000);
    const uint16_t frames_on = static_cast<uint16_t>((UsbBlock::frame() - f1) & 0x7FFu);
    Ticker::resume();
    Ticker::advance(5u);
    const UsbDeviceTallies t1 = Device::tallies();
    const UsbBlockTallies b1 = UsbBlock::tallies();
    print(console, "  a 5 ms Stop (", tries, " tries): RCC_CR at the wake ", hex(cr_woke), ", resume_clock() ",
          restored, "; the HSI48 ", hsi48_off ? "off" : "on", ", the CRS ", crs_kept ? "running" : "stopped",
          ", the device ", still ? "still configured" : "no longer configured", "; frames in 20 ms ", frames_off,
          usb_kernel == UsbKernel::hsi48 ? ", and with the HSI48 started again " : ", and in the next ones ", frames_on,
          crlf);
    print(console, "  since: resets ", since(t1.resets, t0.resets), ", setups ", since(t1.setups, t0.setups),
          ", resumes ", since(t1.resumes, t0.resumes), ", bus errors ", since(b1.errors, b0.errors), ", state ",
          state_name(Device::state().state), ", suspended ", Device::state().suspended, crlf);
    bench.verdict("the chip stopped and resume_clock() put the tree back", stopped && restored);
    if constexpr (usb_kernel == UsbKernel::hsi48) {
        bench.verdict("the Stop left the HSI48 off and the block deaf (no frame counted) until the HSI48 is started "
                      "again; the CRS's own bits are kept",
                      hsi48_off && frames_off == 0u && crs_kept && frames_on >= 19u && frames_on <= 21u);
    } else {
        bench.verdict("on a PLL output the block hears the frames again with resume_clock() alone",
                      frames_off >= 19u && frames_off <= 21u && frames_on >= 19u && frames_on <= 21u);
    }
    (void)detach<Device>();
    bench.verdict("the way back that always works: the device detached and attached, the host configures it",
                  back_on_the_bus());
}

void banner() {
    print(console, crlf,
          "test_stm32h5_usb - the STM32H5 USB device under the active-object device and its CDC port; the port on "
          "the host is the other end; clk=",
          SysClock::hz, " Hz, usb=", kernel_name, crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void LPTIM2_IRQHandler() { (void)brio::Lptim<2>::isr(); }
extern "C" void USB_DRD_FS_IRQHandler() {
    usb_meter.enter();
    const uint32_t t0 = brio::CycleCounter::now();
    while (brio::CycleCounter::now() - t0 < vector_spin) {
    }
    if (shared_mode.load() != 0u) {
        SharedDevice::isr_without_edges();
    } else {
        Device::isr_without_edges();
    }
    usb_meter.leave();
}

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // the M33 here implements CYCCNT (DWT_CTRL.NOCYCCNT reads 0)
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    build_serial_string();
    (void)brio::Rcc::lse_enable(brio::LseDrive::medium_high);   // letters r and p wait for it
    brio::enable_interrupts();
    Kernel::init_all();

    bench.letter('a', "the block, and the host enumerating the device", ta_enumerate);
    bench.letter('b', "the registers and the claims that are refused", tb_claims);
    bench.letter('c', "the frame counter and the block's state", tc_frames);
    bench.letter('d', "the CRS trimming the HSI48 to the frames", td_crs);
    bench.letter('e', "a re-attach: the minimum detach, and the host's fresh enumeration", te_reattach);
    bench.letter('f', "suspend before the host notices the device", tf_suspend);
    bench.letter('g', "the stall bits and the data toggle", tg_stall);
    bench.letter('h', "the cost of the block's accesses", th_cost);
    bench.letter('r', "release() and a CRS the program started", tr_release);
    bench.letter('n', "print onto the port detached and unread returns at once", tn_print);
    bench.letter('q', "configured against the host's SET_CONFIGURATION", tq_config_window);
    bench.letter('p', "a Stop with the device configured (the host attached, outside the all-key)", tp_stop, false);

    bench.letter('y', "echo for 10 s (host-assisted)", ty_echo, false);
    bench.letter('j', "halts and clears over a running echo (host-assisted)", tj_halts, false);
    bench.letter('w', "the line coding and DTR from the host (host-assisted)", tw_line, false);
    bench.letter('v', "throughput both ways (host-assisted)", tv_throughput, false);
    bench.letter('x', "NAK flow control (host-assisted)", tx_nak, false);
    bench.letter('t', "the zero-length packet closing a full run (host-assisted)", tt_zlp, false);
    bench.letter('s', "the host's suspend and the remote wake-up (host-assisted)", ts_suspend, false);
    bench.letter('u', "the double buffer's worth: one number for the pair (host-assisted)", tu_shared, false);
    bench.letter('o', "the single-buffered OUT's bytes compared (host-assisted)", to_single_bytes, false);
    bench.letter('k', "echo under sixteen copies (host-assisted)", tk_echo_loaded, false);
    bench.letter('l', "throughput under sixteen copies (host-assisted)", tl_throughput_loaded, false);

    if (serial_ok) {
        brio::print(console, brio::crlf, "boot: clk=",
                    clock_ok ? (SysClock::hz == 250'000'000u ? "PLL250" : "PLL240") : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", " usb boot cause=", boot_name(Device::boot_cause()), brio::crlf);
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
