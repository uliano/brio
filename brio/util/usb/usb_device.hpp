/*
 * usb/usb_device.hpp
 *
 * The USB device as an active object: what makes a chip with a USB
 * device controller appear on a host, enumerate and carry its classes (a
 * serial port, util/usb/cdc_port.hpp), with the CONTROL PLANE - the
 * device's lifecycle, chapter 9's requests and the classes' requests - in
 * the dispatch of an active object of the program's kernel, and the DATA
 * PLANE - the bus reset's urgent part, every packet copy, the classes'
 * bulk data - in the controller's interrupt handler. The design is
 * docs/design/usb.md; the controllers that realize this header's
 * contract are the RP2040's, the RP2350's, the STM32F4's, the STM32H5's
 * and the CH32V203's and CH32V303's two (rp2040/usb.hpp, rp2350/usb.hpp,
 * stm32f4/usb.hpp, stm32h5/usb.hpp, ch32vx03/usb.hpp,
 * ch32vx03/usbfs.hpp); chapter 9's vocabulary and the descriptor builders
 * are util/usb/device.hpp's.
 *
 * The smallest use, a serial port on the chip's own connector (the
 * RP2040's names; `Console` is the program's active object that owns
 * the port, `Descriptors` the bytes the host reads about the device, as
 * docs/rp2040/usb.md writes them out):
 *
 *     using Port = brio::UsbCdcPort<brio::Usb, P>;
 *     using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;
 *
 *     extern "C" void isr_usbctrl() {
 *         const auto edges = Device::isr();
 *         if (edges.of<Port>().rx) { brio::post<Lines>(brio::RxActivity{}); }
 *     }
 *     // in Console's initial transition: ask for the bus, the answer comes as an event
 *     brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
 *     brio::Tenuto<P, Device, Console, Lines>::run();   // the device first
 *
 * THE PREREQUISITE THAT DECIDES CORRECTNESS: the device is an active
 * object, listed in the kernel's pack (first: the pack order is the
 * priority), and no dispatch of the program runs anywhere near 50 ms.
 * The host's requests are answered in the device's dispatch, and while
 * one waits there the controller answers the host "not now" (NAK); USB
 * 2.0 gives a device 50 ms for SET_ADDRESS and for a request with no
 * data stage (9.2.6.3, 9.2.6.4), and a request waits for the dispatch
 * that is running. A device left out of the pack never enumerates, and
 * nothing checks the pack. `tallies().worst_answer_ticks` is the longest
 * wait the device saw SINCE THE LAST BUS RESET, in kernel ticks: from a
 * setup packet's arrival in the vector to its answer, and from a control
 * write's data arriving in the vector to the answer that lets its status
 * stage go. The dispatch alone keeps it, so a bench letter reads the
 * worst of the session it enumerated.
 *
 * Who calls what, and from where:
 *  - the program asks with two events and is answered with two:
 *    UsbAttach{reply} -> UsbAttachReply (attached, attaching, refused,
 *    detached; and later, once, dead), UsbDetach{reply} -> UsbDetached.
 *    The device brings the controller up (init()), raises and drops the
 *    pull-up (connect()) and puts the block back in reset (release()),
 *    all in its dispatch; the program calls no controller verb;
 *  - isr() is the body the program binds to the controller's vector, and
 *    nowhere else; it returns the classes' edges (UsbEdges) for the glue
 *    to post, and isr_without_edges() is the same body for a vector that
 *    posts none. Every other controller verb is called from inside them;
 *  - state(), address(), halted(), tallies(), boot_cause(), dropped_at(),
 *    raised_at(): readbacks from main context, plain loads of words the
 *    dispatch, the vector or the controller writes; tallies() is a
 *    snapshot copied with interrupts masked; sleep_ceiling() is the idle
 *    path's look, two loads, asked with interrupts masked. state() reads
 *    CONFIGURED once the host has taken SET_CONFIGURATION's status stage,
 *    or once the next setup packet is a request other than
 *    SET_CONFIGURATION or SET_ADDRESS (the host moved on: its handshake of
 *    the status stage was lost), not when the request is answered; a
 *    repeated SET_CONFIGURATION, a SET_ADDRESS or a bus reset drops it.
 *    The configuration is applied (the classes' endpoints armed, their
 *    ports open) before that status stage, because the host may use the
 *    endpoints the moment it ends, but a program that acts on CONFIGURED -
 *    a detach, a suite's next letter - acts on a request the host has
 *    finished, as SET_ADDRESS's address takes effect at its status stage
 *    (USB 2.0 9.4.6, 9.4.7).
 *
 * Every attach follows a detach the host is sure to see. The instant the
 * pull-up last left the wire is the CONTROLLER's: it stamps it where the
 * line goes down (connect(false), release(), line_down(), the bring-up
 * of a block whose line the device cannot vouch for), in kernel ticks,
 * so two control planes over one controller read one instant. The device
 * raises the pull-up no sooner than the controller's `min_detach_ms`
 * (plus the one tick of the kernel's minimum-wait rule,
 * kernel/time_event.hpp) after that instant, waiting on an ordinary time
 * event that posts UsbRaise to itself, stamped so that a firing a detach
 * disarmed too late is dropped. The first raise after a cold boot raises
 * at once, since USB 2.0 7.1.7.3 gives a bus-powered device under 100 ms
 * from the supply to its attach - and whether the pull-up has risen since
 * that boot is a fact of the wire, so it is the controller's too
 * (`cold_line()`: a cold boot by util/reset_cause.hpp's rule, only a cause
 * that proves the supply went away, and the block found in reset), and a
 * second control plane over the same controller waits the minimum after
 * the first one's drop. After any other boot the pull-up may still be on
 * the wire from before it (a block a core reset left running, an
 * isolation latch holding the pad), so the device's init(), which the
 * kernel runs before the first event, takes the line down at once
 * (line_down(): the block back in reset) and the first attach waits the
 * minimum from that instant: a restart is a disconnect the host sees.
 *
 * The vector tells the device with one event and keeps the facts in
 * words: a reset, a setup packet, a control data packet, a suspend or a
 * resume, the cable's supply, a fault each move a word the vector alone
 * writes (a count, a flag, the setup packet's eight bytes beside its
 * sequence number), and the vector posts UsbNews when none is queued (the
 * doorbell: `rung_` against `heard_`, moved by a post that queued and by
 * the news event's own dispatch, so the queue holds one news event at
 * most). The device, at every dispatch, reads the words and acts on what
 * moved: a fault, a reset, the supply, the setup packet, its data. A news
 * event the queue refused loses nothing: the refusal leaves the doorbell
 * open, the event that did fill the queue brings a dispatch that reads
 * the words, and the next word that moves rings again.
 *
 * The device answers a setup packet in its dispatch with one of SEND,
 * RECEIVE, ACK (carrying what the vector must apply first: the address,
 * the configuration, an endpoint's halt) or STALL, published in words
 * whose last store is a tag naming the setup packet it answers; the
 * vector carries it out at its next pass (the dispatch pends it) only if
 * that setup packet is still the newest and still waits for that answer,
 * so an answer to a request the host has abandoned, or one a bus reset
 * overtook, is dropped and counted. Endpoint zero stays unarmed from the
 * setup packet to its answer: the vector withdraws whatever the abandoned
 * request had offered first thing in the entry that reports the setup
 * packet (or the bus reset), so the controller answers the host NAK; a
 * controller refuses an offer or a stall on endpoint zero while a setup
 * packet the vector has not taken stands (UsbSubmit::overtaken); and at
 * the end of every pass while an offer stands on endpoint zero the vector
 * asks the controller once more (withdraw_if_overtaken()). What remains:
 * a setup packet that the vector reaches later than the host's next token
 * can follow it, 2.41 us (usb_host_gap_ns; a cold path from the last look to the next
 * entry's withdraw, another handler running, interrupts masked), finds
 * the abandoned request's offer standing, and the new request's first IN
 * token can take it - which only a host that abandons a request and sends
 * the next setup packet and its token within those microseconds can meet,
 * a root port's host (docs/design/usb.md, "Endpoint zero between a setup
 * packet and its answer"; each controller's page counts its path). On a
 * controller whose block withdraws endpoint zero itself as it takes a
 * setup packet (st/usb_v4.hpp's and the CH32V203's USBD), or whose driver
 * withdraws it while the block holds the bus for the setup packet's
 * service (the CH32's USBFS, under its automatic pause), no offer outlives
 * the setup packet and its withdraw verbs do nothing (the STM32F4's OTG
 * core NAKs both directions of endpoint zero itself at a setup packet, so
 * its last look does nothing, and its withdraw empties the transmit FIFO
 * the NAK leaves full, stm32f4/usb.hpp); what remains is its
 * hand-over's own race - a store computed from a read the setup packet
 * overtook - which its second read closes only while the hand-over runs
 * in less than the host's 2.41 us (usb_host_gap_ns), a figure of the program's
 * clock: ch32vx03/usb.hpp computes it (handover_window_ns()), and the
 * STM32H5's and the STM32G0's pages give it (docs/stm32h5/usb.md,
 * docs/stm32g0/usb.md); at a slower clock a window of the same kind
 * remains.
 * The vector writes the new address when the controller wants it
 * (`address_before_status`) and applies a configuration (the classes'
 * endpoints claimed and armed) before the status stage, so the classes'
 * data words keep one writer. A controller that wants the address before
 * the status stage has it put back when a setup packet overtakes that
 * status (the hand-over answers `overtaken`): the newer setup packet came
 * at the address the host still uses.
 *
 * Cost: the vector's pass is one call (pass(), shared with the panic
 * drain's polled body), its answer one byte; per pass, one load of
 * `up_`, the controller's report, one test of the report's rare events
 * (UsbReport::rare: a bus event, the supply, a fault), a load of the
 * answer's tag, each class's serve() - one load and a compare when its
 * program side asked for nothing since the pass before -, and while an
 * offer stands on endpoint zero the last look (one register read on the
 * RP pair); per completion, one turn of a walk over the report's set
 * bits and the class's delivery; per packet, the controller's copy. A
 * vector that posts no edge binds isr_without_edges(), which reads no
 * class's edges. The control plane costs per request one news event, one
 * dispatch, one pend and one more vector entry per answer, none of it on
 * the bulk path. Nothing here masks interrupts but
 * tallies()'s copy; connect() runs inside the controller's LineGuard -
 * its line disabled with every other interrupt open, or, on the QingKe
 * cores, every interrupt masked for those few register accesses.
 *
 * One device per controller. Two control planes over one controller
 * compile (a bench suite swaps between two configurations), and share the
 * controller's drop instant and its cold line; nothing claims the controller for one of
 * them, so a program keeps one detached while the other is attached, and
 * gives each its own class types (a class binds the panic drain of the
 * device that lists it).
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <atomic>
#include <bit>
#include <concepts>
#include <optional>
#include <span>
#include <type_traits>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/platform.hpp"
#include "kernel/post.hpp"
#include "kernel/shared.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/power.hpp"
#include "util/reset_cause.hpp"
#include "util/stream.hpp"
#include "util/usb/device.hpp"

namespace brio {

// ---- the controller's contract ------------------------------------------------

/// The events of one report (UsbReport::events), a bit each. `more`: the
/// controller has more to report on this entry (the device asks again);
/// `supply_lost` and `supply_back`: the cable's supply gone and valid
/// again, where the silicon reports it.
enum class UsbEvent : uint8_t {
    reset = 0x01,
    setup = 0x02,
    suspend = 0x04,
    resume = 0x08,
    supply_lost = 0x10,
    supply_back = 0x20,
    more = 0x40,
    fault = 0x80,
};

/// What a controller completed since the last report (take_events()),
/// each event reported once: the bus events, one bit per endpoint and
/// direction for the completions, one bit per OUT endpoint for a packet
/// lost after the host was told it arrived, `more` when another report
/// could be given at once, `fault` when a wait for the silicon ran out
/// and the block is no longer trusted. A report says how many things
/// happened, up to one completion per endpoint and direction, and not in
/// which order (docs/design/usb.md, "What one report can and cannot
/// order").
///
/// The events are bits of one byte, `events`, one UsbEvent each, so the
/// device tests the whole of `rare` - every event but `more` - with one
/// instruction on a pass that carries completions alone, the bulk path.
/// Eight bytes on a word boundary: the `UsbReport ev{};` a controller
/// makes on every entry of the vector costs two word stores at most, none
/// where the compiler keeps the fields in registers, which it can because
/// no controller takes the report's address (each is a local of the
/// device's pass). Eight plain bools beside the three masks made fourteen
/// bytes on a halfword boundary, which GCC at -Os cleared with a call to
/// memset on every entry (the RP2040's listing).
struct alignas(4) UsbReport {
    uint8_t events = 0;         ///< the bus events, one bit each (UsbEvent)
    uint16_t in_done = 0;       ///< bit n: endpoint n's IN packet taken by the host
    uint16_t out_done = 0;      ///< bit n: endpoint n's OUT packet arrived (out_data(n))
    uint16_t out_lost = 0;      ///< bit n: a packet endpoint n acknowledged was then dropped

    /// Every event that is not a completion's: the device's one test
    /// before its branches for them.
    static constexpr uint8_t rare = static_cast<uint8_t>(~static_cast<uint8_t>(UsbEvent::more));

    constexpr bool has(UsbEvent e) const { return (events & static_cast<uint8_t>(e)) != 0u; }
    constexpr void raise(UsbEvent e) { events = static_cast<uint8_t>(events | static_cast<uint8_t>(e)); }
};
static_assert(sizeof(UsbReport) == 8u, "brio UsbReport: two words, cleared by two stores");

/// A submit's answer: `offered` (the controller holds the packet or the
/// buffer for the host; for stall_control(), the stall stands. On
/// endpoint zero a controller may hold an IN packet until it can hand it
/// over safely and offer it at a later entry of its vector, which it
/// arranges itself - the CH32's USBFS, whose endpoint zero buffer both
/// directions share, holds one until the next start of frame,
/// ch32vx03/usbfs.hpp; only a data stage with bytes, which changes no
/// state, is held), `held` (the
/// endpoint is halted: recorded, offered when the host clears the halt),
/// `refused` (not taken: a defect of the controller, since the stack
/// validates first and counts its credits), `overtaken` (endpoint zero
/// only: a setup packet the vector has not taken yet stands in the
/// controller, so nothing is left offered or stalled; the next report
/// carries it).
enum class UsbSubmit : uint8_t { offered, held, refused, overtaken };

/**
 * The endpoint controller a family realizes for UsbControlPlane
 * (docs/design/usb.md, "Why the cut is at the packet"). Endpoints are
 * named by number and direction, the descriptor address only where the
 * host speaks.
 *
 * The device's dispatch calls three verbs, templates on the device's
 * platform P that the concept cannot spell (UsbControlPlane checks them):
 * `init<P>(clock)` (the block up with its line disabled on entry and
 * enabled last on the calling core, the pull-up down; false when it did
 * not come up), `release<P>()` (the line disabled first, the pull-up
 * down, the block back in reset, its clock gated) and `connect<P>(on)`
 * (the pull-up), the last inside a `LineGuard`, an RAII scope inside which
 * the controller's vector cannot run - its line disabled at the core's
 * interrupt controller where that store takes effect at once (the
 * Cortex-M cores, behind the DSB and ISB; Hazard3), every interrupt masked
 * where it does not (the QingKe V4, where a line's disable lets an
 * interrupt already on its way through up to three instructions later) -
 * with both edges exact: the vector kept out from the scope's first
 * instruction, and a vector the scope left pending run before the first
 * instruction after it unless interrupts are masked or another handler
 * runs (each controller's guard says by which barrier its core asks). The
 * device's init(), run by
 * the kernel before any event, calls `line_down<P>(clock)` after a warm
 * boot: the line disabled and the pull-up taken off the wire at once, the
 * block left in reset (false when the controller could not reach the
 * pad: the next init<P>() then stamps the drop itself). The controller
 * keeps THE DROP INSTANT: each of these verbs that takes the line down,
 * or may have (a bring-up that resets a block whose pull-up the
 * controller cannot vouch for), stores P::now() where it happens;
 * `dropped_at()` and `raised_at()` read the stamps, main context.
 * `boot_cause()` forwards the family's reset driver; `cold_line()`,
 * main context, says whether the pull-up has not risen since a cold boot
 * (util/reset_cause.hpp) that left the line provably down, read at its
 * first call (the device's init(), before any bring-up) and ended by
 * connect(true): the first raise after a cold boot needs no minimum,
 * whichever control plane makes it. `pend()` raises the line in software
 * (the core's pending bit, legal in every state of the block) from any
 * main context of the controller's core. Every other verb is the
 * vector's: `quiet()` (the line disabled from inside the vector, after a
 * fault), `withdraw_control()` (endpoint zero's offers and its stall in
 * both directions taken back, the bytes of a reception already made kept:
 * a setup packet, a bus reset), `withdraw_if_overtaken()` (the same, only
 * when a setup packet the vector has not taken stands; true when it
 * withdrew), `stall_control()` (endpoint zero stalled both ways, or
 * `overtaken` with nothing left stalled, as an offer is), the endpoint
 * verbs, the submits and the report. The constants: `out_slots` (receptions an endpoint may hold at
 * once), `out_slots_shared` (the same where the endpoint's number carries an
 * IN too: a controller whose second reception needs a buffer the IN takes
 * on such a number says fewer, and a class arms no more - one at least),
 * `in_slots` (packets to send, one on every controller),
 * `address_before_status` (when the new address is written),
 * `min_detach_ms`, the two sleep ceilings, and `fits()`, a compile-time
 * verdict on the configuration descriptor.
 */
template <typename C>
concept UsbEndpointController =
    requires(uint8_t address, uint8_t number, UsbEndpointType type, uint16_t max, std::span<const uint8_t> data,
             bool on, uint8_t* to, const uint8_t* from, size_t n) {
        typename C::LineGuard;
        { C::boot_cause() } -> std::same_as<BootCause>;
        { C::cold_line() } -> std::same_as<bool>;
        { C::dropped_at() } -> std::same_as<uint32_t>;
        { C::raised_at() } -> std::same_as<uint32_t>;
        { C::pend() } -> std::same_as<void>;
        { C::quiet() } -> std::same_as<void>;
        { C::withdraw_control() } -> std::same_as<void>;
        { C::withdraw_if_overtaken() } -> std::same_as<bool>;
        { C::stall_control() } -> std::same_as<UsbSubmit>;
        { C::set_address(address) } -> std::same_as<void>;
        { C::configure_endpoint(address, type, max) } -> std::same_as<bool>;
        { C::deconfigure_endpoints() } -> std::same_as<void>;
        { C::stall(address, on) } -> std::same_as<void>;
        { C::stalled(address) } -> std::same_as<bool>;
        { C::submit_in(number, data) } -> std::same_as<UsbSubmit>;
        { C::submit_out(number, max) } -> std::same_as<UsbSubmit>;
        { C::out_data(number) } -> std::same_as<std::span<const uint8_t>>;
        { C::copy_out_data(to, from, n) } -> std::same_as<void>;
        { C::setup() } -> std::same_as<UsbSetup>;
        { C::take_events() } -> std::same_as<UsbReport>;
        requires C::out_slots >= 1u;
        requires C::out_slots_shared >= 1u && C::out_slots_shared <= C::out_slots;
        requires C::in_slots == 1u;
        { C::address_before_status } -> std::convertible_to<bool>;
        { C::min_detach_ms } -> std::convertible_to<uint16_t>;
        { C::attached_ceiling } -> std::convertible_to<SleepDepth>;
        { C::suspended_ceiling } -> std::convertible_to<SleepDepth>;
        { C::fits(std::span<const uint8_t>{}) } -> std::same_as<bool>;
    };

/**
 * A class of UsbControlPlane: the interfaces and endpoints it owns and
 * two halves of functions. The control half runs in the device's
 * dispatch: `control(setup)` for a class request aimed at it (an answer
 * of SEND, RECEIVE, ACK or STALL), `control_data(setup, bytes)` for the
 * bytes a RECEIVE brought (ACK or STALL), `control_reset()` (the
 * requests' state dropped: a bus reset, a deconfiguration, the end of a
 * session), `close()` (every port reads closed at once: a detach, a
 * fault). The data half runs in the vector: `configure()` (claim and arm
 * the endpoints; false refuses the configuration), `reset()` (the data
 * side dropped, the endpoints gone, every word of the data half back at
 * rest, a suspend among them: a bus reset and a detach end one),
 * `suspend(on)`, the completions, `out_lost(number)`, and
 * `serve()` (what the program asked for since the last pass). serve() is
 * called on every pass of a session and must cost next to nothing when
 * the program asked for nothing: a class keeps an epoch its program side
 * alone moves, where it pends the vector, and does the work only when the
 * epoch moved since the pass before (util/usb/cdc_port.hpp). What the
 * vector's own events make due - a configuration, a resume, a completion -
 * the data half does at that event, never left for serve(). One
 * hand-over: a detach (and a fault's end) runs `reset()` from the
 * device's dispatch, after release() has disabled the controller's line
 * and put the block in reset, so the vector cannot run while it does - a
 * detached class is at rest, as after a bus reset. Optional:
 * `static PortEdges edges()` for a byte
 * transport, `using Platform = P` (held to the device's platform), and
 * `static void bind_poll(bool (*)())` for the panic drain.
 */
template <typename K>
concept UsbDeviceClass = requires(const UsbSetup& s, uint8_t interface, uint8_t address, uint8_t number,
                                  std::span<const uint8_t> data, bool on) {
    { K::owns_interface(interface) } -> std::same_as<bool>;
    { K::owns_endpoint(address) } -> std::same_as<bool>;
    { K::control(s) } -> std::same_as<UsbControlAnswer>;
    { K::control_data(s, data) } -> std::same_as<UsbControlAnswer>;
    { K::control_reset() } -> std::same_as<void>;
    { K::close() } -> std::same_as<void>;
    { K::configure() } -> std::same_as<bool>;
    { K::reset() } -> std::same_as<void>;
    { K::suspend(on) } -> std::same_as<void>;
    { K::in_done(number) } -> std::same_as<void>;
    { K::out_done(number, data) } -> std::same_as<void>;
    { K::out_lost(number) } -> std::same_as<void>;
    { K::serve() } -> std::same_as<void>;
};

// ---- the program's requests and the device's replies --------------------------

/// The answer to UsbAttach (the header): `attached` the pull-up is up;
/// `attaching` (to a second attach while the first waits for its pull-up);
/// `refused` the controller did not come up, nothing is left on;
/// `detached` a UsbDetach came before the pull-up rose; `dead`, once,
/// after `attached`, when the controller later failed.
enum class UsbAttachResult : uint8_t { attached, attaching, refused, detached, dead };
struct UsbAttachReply {
    UsbAttachResult result;
};
/// The answer to UsbDetach: the pull-up is down, every port closed, the
/// block back in reset.
struct UsbDetached {};
struct UsbAttach {
    ReplyTo<UsbAttachReply> reply{};
};
struct UsbDetach {
    ReplyTo<UsbDetached> reply{};
};
/// The vector's doorbell (the header).
struct UsbNews {};
/// The minimum detach's end, posted by the device's own time event.
struct UsbRaise {
    TimerStamp stamp{};
};

/// The device as its dispatch sees it: chapter 9's states between the
/// lifecycle's ends. `attaching` is the controller up with the pull-up
/// waiting for the minimum detach or the cable's supply; `powered` the
/// pull-up up and no bus reset yet.
enum class UsbBusState : uint8_t { detached, attaching, powered, defaulted, addressed, configured, dead };
struct UsbDeviceStatus {
    UsbBusState state;
    bool suspended;   ///< the host has suspended the bus
};

/// The device's counters, one snapshot (kernel/shared.hpp's Tally: 16
/// bits, one writer each, wrapping, never cleared; a reader keeps its last
/// snapshot and takes differences). `worst_answer_ticks` is not a tally:
/// the longest wait in kernel ticks since the last bus reset (zero at
/// every bus reset and at every attach), from a setup packet's arrival in
/// the vector to its answer in the dispatch, or from a control write's
/// data arriving in the vector to the answer that releases its status
/// stage; one writer, the device's dispatch.
struct UsbDeviceTallies {
    Tally resets, setups, stalls, suspends, resumes, refusals, faults, supply_losses, stale_answers;
    uint16_t worst_answer_ticks;
};

/// The classes' edges from one pass of the vector, one bit per class in
/// template order: of<K>() is class K's PortEdges.
template <typename... Classes>
struct UsbEdges {
    uint8_t rx = 0;
    uint8_t tx_drained = 0;
    uint8_t fault = 0;

    template <typename K>
    constexpr PortEdges of() const {
        constexpr uint8_t bit = static_cast<uint8_t>(1u << index<K>());
        return PortEdges{(rx & bit) != 0u, (tx_drained & bit) != 0u, (fault & bit) != 0u};
    }

    template <typename K>
    static constexpr uint8_t index() {
        uint8_t i = 0;
        uint8_t found = 0xFF;
        (void)((std::same_as<K, Classes> ? (found = i, true) : (++i, false)) || ...);
        return found;
    }
};

namespace detail {
/// The number of the lowest set bit of a non-zero word, for the device's
/// walk over a report's completions (UsbControlPlane::take_completions()).
/// Where the core counts trailing zeros in hardware - rbit and clz on the
/// Cortex-M3 and up, ctz under RISC-V's Zbb (Hazard3), the host's - the
/// compiler's builtin, two instructions or one. Where it does not - the
/// Cortex-M0+ (ARMv6-M has no clz), a RISC-V core without Zbb - the
/// builtin is a call into libgcc's routine (some twenty instructions,
/// once per completion, the RP2040's listing), so the bit is isolated and
/// named by a multiply with a de Bruijn sequence and a 32-byte table:
/// five instructions and a load, the multiply one cycle on the RP2040.
/// Only the preprocessor can ask the compiler which of the two it has;
/// the question is the instruction set's, never a chip's.
[[gnu::always_inline]] inline uint8_t lowest_set_bit(uint32_t x) {
#if (defined(__arm__) && !defined(__ARM_FEATURE_CLZ)) || (defined(__riscv) && !defined(__riscv_zbb))
    static constexpr uint8_t named[32] = {0,  1,  28, 2,  29, 14, 24, 3, 30, 22, 20, 15, 25, 17, 4,  8,
                                          31, 27, 13, 23, 21, 19, 16, 7, 26, 12, 18, 6,  11, 5,  10, 9};
    return named[((x & (0u - x)) * 0x077C'B531u) >> 27];
#else
    return static_cast<uint8_t>(std::countr_zero(x));
#endif
}

/// A class typed on the device's platform, or on one derived from it (a
/// test's metered guard over the same core's platform).
template <typename K, typename P>
constexpr bool usb_class_on() {
    if constexpr (requires { typename K::Platform; }) {
        return std::same_as<typename K::Platform, P> || std::is_base_of_v<P, typename K::Platform>;
    } else {
        return true;
    }
}
}  // namespace detail

/**
 * The device (the header): an active object over Controller, its classes
 * behind it. Everything static, one device per controller.
 */
template <UsbEndpointController Controller, Platform P, typename Clock, UsbDeviceDescriptors Descriptors,
          UsbDeviceClass... Classes>
class UsbControlPlane
    : public Fsm<UsbControlPlane<Controller, P, Clock, Descriptors, Classes...>, UsbAttach, UsbDetach, UsbNews,
                 UsbRaise> {
    using Self = UsbControlPlane<Controller, P, Clock, Descriptors, Classes...>;
    using Base = Fsm<Self, UsbAttach, UsbDetach, UsbNews, UsbRaise>;

    static_assert(sizeof...(Classes) >= 1u && sizeof...(Classes) <= 8u,
                  "brio UsbControlPlane: one to eight classes (a device with none answers enumeration and nothing "
                  "else; the edges are a byte, a bit a class)");
    static_assert((detail::usb_class_on<Classes, P>() && ...),
                  "brio UsbControlPlane: every class on the device's platform - on a chip with two cores the "
                  "guard and the pending bit a class takes are its core's (docs/design/usb.md, \"Two cores\")");
    static_assert(Controller::fits(std::span<const uint8_t>(Descriptors::configuration)),
                  "brio UsbControlPlane: the configuration declares endpoints the controller cannot hold "
                  "(its memory, its endpoint count, an endpoint's type or packet size: the controller's fits())");
    static_assert(
        requires(bool on) {
            { Controller::template init<P>(Clock{}) } -> std::same_as<bool>;
            { Controller::template release<P>() } -> std::same_as<void>;
            { Controller::template connect<P>(on) } -> std::same_as<void>;
            { Controller::template line_down<P>(Clock{}) } -> std::same_as<bool>;
        },
        "brio UsbControlPlane: the controller's lifecycle verbs on the device's platform - init<P>(clock), "
        "release<P>(), connect<P>(on), line_down<P>(clock) - each stamping the drop instant in P's ticks");

public:
    using Event = typename Base::Event;
    using Status = typename Base::Status;

    /// Depth 4: one UsbNews (at most one is queued: the doorbell opens
    /// again only when the news event itself is dispatched), one UsbRaise
    /// (one time event), two program requests.
    static inline EventQueue<Event, 4, P> queue;

    /// The kernel's: every word of the dispatch back to its first value,
    /// the reset's cause read, and unless the controller's line is cold
    /// (the header) the line taken down at once (the controller stamps that
    /// instant, and the first attach waits the minimum from it), the panic
    /// drain's body handed to the classes that drain. A host test calls it
    /// again between cases, the device detached.
    static void init() {
        state_.store(UsbBusState::detached);
        up_.store(0u);
        session_.store(0u);
        address_.store(0u);
        worst_.store(0u);
        heard_.store(rung_.load());
        boot_ = Controller::boot_cause();
        if (!Controller::cold_line()) {
            // Not a line proven down since a cold boot: the pull-up may still
            // be on the wire. A false answer leaves the drop to the attach's
            // bring-up, which the controller then stamps itself (the concept).
            (void)Controller::template line_down<P>(Clock{});
        }
        capsule_ = {};
        awaiting_data_ = false;
        supply_ok_ = true;
        raise_.disarm();
        sync_seen();
        (bind_poll<Classes>(), ...);
        Base::start(&running);
    }

    static void dispatch(const Event& e) { Base::dispatch(e); }

    /// The body the program binds to the controller's vector, and nothing
    /// else (the header); the classes' edges for the glue to post.
    /// The edges are read here, in the vector, after the pass: a vector
    /// that posts none binds isr_without_edges() and pays nothing for them.
    [[gnu::always_inline]] static UsbEdges<Classes...> isr() {
        const uint8_t w = pass();
        UsbEdges<Classes...> e{};
        if ((w & pass_ran) != 0u) {
            (collect<Classes>(e), ...);
            if ((w & pass_faulted) != 0u) {
                e.fault = static_cast<uint8_t>((1u << sizeof...(Classes)) - 1u);
            }
        }
        return e;
    }
    /// The same body for a vector that posts no edge: no class's edges are
    /// read, and they stay latched in the class until a vector that keeps
    /// them reads them, so nothing is lost by switching. What a program
    /// binds when it would discard isr()'s answer.
    [[gnu::always_inline]] static void isr_without_edges() { (void)pass(); }

    // ---- readbacks, main context ------------------------------------------------
    /// The dispatch's view and the vector's suspend flag: two loads.
    /// CONFIGURED from SET_CONFIGURATION's status stage on (the header).
    static UsbDeviceStatus state() { return {state_.load(), suspended_.load() != 0u}; }
    /// The address the dispatch last gave, zero in a new session.
    static uint8_t address() { return address_.load(); }
    /// Whether the host has halted one of the classes' endpoints
    /// (SET_FEATURE(ENDPOINT_HALT), not cleared since), as the vector
    /// applied it: one load of a word the vector writes; none is halted
    /// after a bus reset or a configuration. Main context.
    static bool halted(uint8_t address) { return (halted_.load() & halt_bit(address)) != 0u; }
    /// What init() read of the reset's cause.
    static BootCause boot_cause() { return boot_; }
    /// The kernel tick at which the pull-up last left the wire, and last
    /// rose: the controller's stamps (the header), one load each.
    static uint32_t dropped_at() { return Controller::dropped_at(); }
    static uint32_t raised_at() { return Controller::raised_at(); }
    /// The counters, copied with interrupts masked.
    static UsbDeviceTallies tallies() {
        typename P::CriticalSection cs;
        return UsbDeviceTallies{
            .resets = Tally{t_resets_.load()},
            .setups = Tally{t_setups_.load()},
            .stalls = Tally{t_stalls_.load()},
            .suspends = Tally{t_suspends_.load()},
            .resumes = Tally{t_resumes_.load()},
            .refusals = Tally{t_refusals_.load()},
            .faults = Tally{t_faults_.load()},
            .supply_losses = Tally{t_supply_losses_.load()},
            .stale_answers = Tally{t_stale_.load()},
            .worst_answer_ticks = worst_.load(),
        };
    }
    /// The idle path's look (docs/design/usb.md, "The device and sleep"):
    /// `deep` (no restriction) while detached or dead, the controller's
    /// suspended ceiling while the host has the bus suspended, its
    /// attached ceiling otherwise. Two loads; asked with interrupts masked.
    static SleepDepth sleep_ceiling() {
        const UsbBusState s = state_.load();
        if (s == UsbBusState::detached || s == UsbBusState::dead) {
            return SleepDepth::deep;
        }
        return suspended_.load() != 0u ? SleepDepth{Controller::suspended_ceiling}
                                       : SleepDepth{Controller::attached_ceiling};
    }

private:
    // ---- the answer the dispatch publishes ----------------------------------------
    enum class Kind : uint8_t { none, send, receive, ack, stall };
    enum class Action : uint8_t { none, address, configure, halt_set, halt_clear, endpoint_status };
    struct Answer {
        Kind kind = Kind::stall;
        Action action = Action::none;
        uint8_t value = 0;
        const uint8_t* data = nullptr;
        uint16_t length = 0;
    };
    static constexpr uint8_t phase_setup = 1;
    static constexpr uint8_t phase_data = 2;
    /// The tag's low byte: the phase in its two low bits, the publish's
    /// own count above them (publish()).
    static constexpr uint8_t phase_mask = 3;

    /// Endpoint zero's stages, the vector's alone. `waiting`: a setup
    /// recorded, the dispatch's answer not carried out yet; `data_answer`:
    /// a RECEIVE's bytes handed to the dispatch, its second answer awaited.
    enum class Stage : uint8_t { idle, waiting, in_data, in_zlp, status_out, out_data, data_answer, status_in };

    /// A pass's answer, one byte: `pass_ran`, the device was up and the
    /// pass read the controller (the classes' edges are due to a vector
    /// that keeps them); `pass_took`, a packet completed; `pass_faulted`,
    /// the controller faulted, every class's port closed.
    static constexpr uint8_t pass_ran = 0x01;
    static constexpr uint8_t pass_took = 0x02;
    static constexpr uint8_t pass_faulted = 0x04;

    template <typename T, By by>
    using Word = SharedOf<P, T, by>;

    // ---- the dispatch ---------------------------------------------------------------
    static Status running(const Event& e) {
        return brio::match(
            e,
            [](const UsbAttach& a) {
                read_news();
                on_attach(a);
                return Base::handled();
            },
            [](const UsbDetach& d) {
                read_news();
                on_detach(d);
                return Base::handled();
            },
            [](const UsbRaise& r) {
                read_news();
                if (raise_.current(r) && state_.load() == UsbBusState::attaching && supply_ok_) {
                    raise();
                }
                return Base::handled();
            },
            [](const UsbNews&) {
                // The doorbell opened again by the news event alone, before
                // the words are read: a word the vector moves from here on
                // rings a new event, which then is the only one queued.
                heard_.store(rung_.load());
                read_news();
                return Base::handled();
            },
            [](auto) { return Base::unhandled(); });
    }

    /// The seen copies brought level with the vector's words: at init() and
    /// at every bring-up, so what moved while the device was down is not
    /// news.
    static void sync_seen() {
        resets_seen_ = reset_count_.load();
        setup_done_ = setup_seq_.load();
        faults_seen_ = fault_count_.load();
        lost_seen_ = supply_lost_count_.load();
        back_seen_ = supply_back_count_.load();
        refused_seen_ = config_refused_.load();
        configured_seen_ = configured_count_.load();
        config_owed_ = false;
        awaiting_data_ = false;
    }

    /// Every dispatch, first: the vector's words in the hardware's order
    /// (the header). The doorbell is the news event's own business.
    static void read_news() {
        if (up_.load() == 0u) {
            return;
        }
        if (fault_count_.load() != faults_seen_) {
            faults_seen_ = fault_count_.load();
            go_dead();
            return;
        }
        const uint8_t resets = reset_count_.load();
        if (resets != resets_seen_) {
            resets_seen_ = resets;
            const UsbBusState s = state_.load();
            if (s == UsbBusState::powered || s == UsbBusState::defaulted || s == UsbBusState::addressed ||
                s == UsbBusState::configured) {
                state_.store(UsbBusState::defaulted);
                address_.store(0u);
                (Classes::control_reset(), ...);
            }
            config_owed_ = false;
            awaiting_data_ = false;
            worst_.store(0u);   // a new session: its worst wait starts over
        }
        const uint8_t lost = supply_lost_count_.load();
        if (lost != lost_seen_) {
            lost_seen_ = lost;
            supply_lost();
        }
        const uint8_t back = supply_back_count_.load();
        if (back != back_seen_) {
            back_seen_ = back;
            supply_ok_ = true;
            if (state_.load() == UsbBusState::attaching) {
                attach_when_due();
            }
        }
        const uint8_t refused = config_refused_.load();
        if (refused != refused_seen_) {
            refused_seen_ = refused;
            config_owed_ = false;
            if (state_.load() == UsbBusState::configured) {
                state_.store(UsbBusState::addressed);
                (Classes::control_reset(), ...);
            }
        }
        take_configured();
        const uint8_t s = setup_seq_.load();
        if (s != setup_done_) {
            const uint32_t lo = setup_lo_.load();
            const uint32_t hi = setup_hi_.load();
            const uint32_t at = setup_at_.load();
            const uint8_t epoch = setup_epoch_.load();
            if (setup_seq_.load() == s) {   // not overtaken while read: else the newer one rang
                setup_done_ = s;
                // A bus reset after the setup packet closed its request: the
                // host has abandoned it, and an answer would act on a device
                // the reset put back at address zero.
                if (epoch == reset_count_.load()) {
                    answer_setup(s, unpack(lo, hi), at);
                }
            }
        }
        if (awaiting_data_ && data_seq_.load() == setup_done_) {
            uint8_t bytes[usb_full_speed_packet];
            const uint8_t n = data_len_.load();
            const uint32_t at = data_at_.load();
            std::atomic_signal_fence(std::memory_order_acquire);
            memcpy(bytes, control_buf_, n);
            std::atomic_signal_fence(std::memory_order_seq_cst);
            if (setup_seq_.load() == setup_done_) {
                awaiting_data_ = false;
                answer_data(setup_done_, std::span<const uint8_t>(bytes, n));
                note_wait(at);
            }
        }
    }

    /// SET_CONFIGURATION's status stage taken: the configuration the
    /// dispatch answered is the host's now. A count with no answer owed is
    /// an older request's, which a newer setup packet has overtaken in the
    /// dispatch's view (its own answer clears the debt). From read_news()
    /// and from answer_setup(), after the setup number's load.
    static void take_configured() {
        const uint8_t configured = configured_count_.load();
        if (configured != configured_seen_) {
            configured_seen_ = configured;
            if (config_owed_ && state_.load() == UsbBusState::addressed) {
                state_.store(UsbBusState::configured);
            }
            config_owed_ = false;
        }
    }

    /// The worst wait since the last bus reset (the header): the dispatch's
    /// word, its only writer.
    static void note_wait(uint32_t at) {
        const uint32_t waited = static_cast<uint32_t>(P::now() - at);
        if (waited > worst_.load()) {
            worst_.store(waited > 0xFFFFu ? uint16_t{0xFFFF} : static_cast<uint16_t>(waited));
        }
    }

    static UsbSetup unpack(uint32_t lo, uint32_t hi) {
        return UsbSetup{.request_type = static_cast<uint8_t>(lo),
                        .request = static_cast<uint8_t>(lo >> 8),
                        .value = static_cast<uint16_t>(lo >> 16),
                        .index = static_cast<uint16_t>(hi),
                        .length = static_cast<uint16_t>(hi >> 16)};
    }

    // ---- attach and detach ------------------------------------------------------------
    static void on_attach(const UsbAttach& a) {
        const UsbBusState s = state_.load();
        if (s == UsbBusState::attaching) {
            (void)a.reply.send(UsbAttachReply{UsbAttachResult::attaching});
            return;
        }
        if (s != UsbBusState::detached && s != UsbBusState::dead) {
            (void)a.reply.send(UsbAttachReply{UsbAttachResult::attached});
            return;
        }
        sync_seen();
        worst_.store(0u);
        // up_ before init(): the line is enabled last inside init(), so no
        // entry finds the block up and the word down.
        up_.store(1u);
        if (!Controller::template init<P>(Clock{})) {
            up_.store(0u);
            (void)a.reply.send(UsbAttachReply{UsbAttachResult::refused});
            return;
        }
        capsule_ = a.reply;
        supply_ok_ = true;
        state_.store(UsbBusState::attaching);
        attach_when_due();
    }

    /// The pull-up now, or the time event armed for the minimum's end
    /// (the header): at once on the controller's cold line, else
    /// `min_detach_ms` in ticks, rounded up, plus one tick, counted from the
    /// controller's drop instant - which init() may just have moved, when
    /// it brought up a block whose line it could not vouch for.
    static void attach_when_due() {
        constexpr uint32_t need = ticks_from_ms<P>(Controller::min_detach_ms) + 1u;
        const uint32_t elapsed = static_cast<uint32_t>(P::now() - Controller::dropped_at());
        if (Controller::cold_line() || elapsed >= need) {
            raise();
        } else {
            raise_.arm(need - elapsed);
        }
    }

    static void raise() {
        {
            typename Controller::LineGuard line;
            Controller::template connect<P>(true);
        }
        session_.store(1u);
        state_.store(UsbBusState::powered);
        (void)capsule_.send(UsbAttachReply{UsbAttachResult::attached});
    }

    static void on_detach(const UsbDetach& d) {
        const UsbBusState s = state_.load();
        raise_.disarm();
        if (s == UsbBusState::detached) {
            (void)d.reply.send(UsbDetached{});
            return;
        }
        if (s != UsbBusState::dead) {
            teardown();
        }
        if (s == UsbBusState::attaching) {
            (void)capsule_.send(UsbAttachReply{UsbAttachResult::detached});
        }
        capsule_ = {};
        state_.store(UsbBusState::detached);
        (void)d.reply.send(UsbDetached{});
    }

    /// The session ended in the device's words, every port closed, the
    /// pull-up dropped (the controller keeps the instant), the block
    /// released - and then, with the line disabled and the block in reset
    /// so that the vector cannot run, the vector's half put to rest by
    /// hand: endpoint zero's machine and every class's data side (the
    /// classes' reset(), as at a bus reset). Nothing of the teardown is
    /// left for the vector, and nothing of the old session waits for the
    /// next attach.
    static void teardown() {
        const bool was_up = session_.load() != 0u;
        session_.store(0u);
        (Classes::close(), ...);
        (Classes::control_reset(), ...);
        if (was_up) {
            typename Controller::LineGuard line;
            Controller::template connect<P>(false);
        }
        Controller::template release<P>();
        up_.store(0u);
        rest();
        address_.store(0u);
        awaiting_data_ = false;
        config_owed_ = false;
    }

    /// The vector's words at rest, from the dispatch, the vector off (the
    /// line disabled by release(), the block in reset, up_ down): the one
    /// hand-over of their writer, which the line's disable makes safe. A
    /// detach ends a suspend as a bus reset does: the flag down, and each
    /// class's reset() puts its own suspend at rest (the class contract).
    static void rest() {
        stage_ = Stage::idle;
        early_ = no_early;
        pending_address_ = no_address;
        config_status_owed_ = false;
        ep0_offer_ = false;
        applied_tag_ = ans_tag_.load();   // an answer published and never carried out is not the next session's
        if constexpr (Controller::address_before_status) {
            applied_address_ = 0;   // the block back in reset: address zero
        }
        halted_.store(0u);
        suspended_.store(0u);
        (Classes::reset(), ...);
    }

    static void go_dead() {
        raise_.disarm();
        teardown();
        state_.store(UsbBusState::dead);
        (void)capsule_.send(UsbAttachReply{UsbAttachResult::dead});
        capsule_ = {};
    }

    /// The cable's supply gone, where the silicon reports it: the pull-up
    /// down (a device with its own supply would otherwise drive a line with
    /// no host behind it), the device attaching until the supply is back.
    static void supply_lost() {
        supply_ok_ = false;
        raise_.disarm();
        if (session_.load() != 0u) {
            session_.store(0u);
            typename Controller::LineGuard line;
            Controller::template connect<P>(false);
        }
        (Classes::control_reset(), ...);
        address_.store(0u);
        const UsbBusState s = state_.load();
        if (s != UsbBusState::detached && s != UsbBusState::dead) {
            state_.store(UsbBusState::attaching);
        }
        awaiting_data_ = false;
    }

    // ---- the requests -------------------------------------------------------------------
    static void answer_setup(uint8_t seq, const UsbSetup& s, uint32_t at) {
        pending_setup_ = s;
        // The status stage may have gone just before this setup packet: the
        // vector counts it before it numbers the setup packet, and this
        // look comes after the number's, so it sees the count. A debt still
        // standing was followed by this setup packet: a request that
        // replaces it drops it; any other shows the host moved on past it -
        // the status stage's handshake lost on the way - and makes it the
        // host's.
        take_configured();
        if (config_owed_ && !usb_replaces_configuration(s) && state_.load() == UsbBusState::addressed) {
            state_.store(UsbBusState::configured);
        }
        config_owed_ = false;
        Answer a;
        if (s.type() == UsbSetup::type_standard) {
            a = standard(s);
        } else if (s.recipient() == UsbSetup::to_interface) {
            a = route_interface(s);
        } else if (s.recipient() == UsbSetup::to_endpoint) {
            a = route_endpoint(s);
        }
        awaiting_data_ = a.kind == Kind::receive;
        publish(seq, phase_setup, a);
        note_wait(at);
    }

    static void answer_data(uint8_t seq, std::span<const uint8_t> bytes) {
        Answer a;
        const uint8_t interface = static_cast<uint8_t>(pending_setup_.index);
        (route_data<Classes>(interface, bytes, a) || ...);
        if (a.kind != Kind::ack) {
            a = Answer{};
        }
        publish(seq, phase_data, a);
    }

    /// The answer into its words, the tag last, then the vector pended.
    /// Every store the answer is made of comes before the fence: the
    /// shared words (volatile, so in program order with the tag anyway),
    /// the pointer `ans_data_` and the bytes it lends (`scratch_`, a
    /// class's answer buffer), which are plain stores the compiler could
    /// otherwise sink below the tag's store. The fence is a compiler
    /// barrier and no more: the vector runs on this core, which sees its
    /// own stores in program order.
    static void publish(uint8_t seq, uint8_t phase, const Answer& a) {
        ans_data_ = a.data;
        ans_kind_.store(a.kind);
        ans_action_.store(a.action);
        ans_value_.store(a.value);
        ans_length_.store(a.length);
        std::atomic_signal_fence(std::memory_order_release);   // every word and byte of the answer before its tag
        // The vector carries out a tag unequal to the last one it took. The
        // setup packet's number comes round every 256, and setup packets
        // may go unanswered (a bus reset, a newer one), so the number and
        // the phase alone can repeat the last tag taken; the publish's own
        // count, one more each time, makes every tag differ from the one
        // published before it.
        published_ = static_cast<uint8_t>(published_ + 1u);
        ans_tag_.store(static_cast<uint16_t>((static_cast<uint16_t>(seq) << 8) |
                                             static_cast<uint8_t>(published_ << 2) | phase));
        Controller::pend();
    }

    static Answer send(const uint8_t* data, size_t n, uint16_t asked, Action action = Action::none,
                       uint8_t value = 0) {
        Answer a;
        a.kind = Kind::send;
        a.action = action;
        a.value = value;
        a.data = data;
        a.length = static_cast<uint16_t>(n < asked ? n : asked);
        return a;
    }
    static Answer ack(Action action = Action::none, uint8_t value = 0) {
        Answer a;
        a.kind = Kind::ack;
        a.action = action;
        a.value = value;
        return a;
    }

    /// An endpoint the host may name: zero, in either direction, or one a
    /// class claimed while the device is configured (USB 2.0 9.4.5, 9.4.9).
    static bool endpoint_named_ok(uint8_t address) {
        if (usb_ep_number(address) == 0u) {
            return true;
        }
        return state_.load() == UsbBusState::configured && (Classes::owns_endpoint(address) || ...);
    }

    static Answer standard(const UsbSetup& s) {
        const UsbBusState st = state_.load();
        switch (s.request) {
        case UsbRequest::get_descriptor:
            return descriptor(static_cast<uint8_t>(s.value >> 8), static_cast<uint8_t>(s.value), s.length);
        case UsbRequest::set_address:
            if (s.value > 127u || st == UsbBusState::configured) {
                return Answer{};
            }
            address_.store(static_cast<uint8_t>(s.value));
            state_.store(s.value != 0u ? UsbBusState::addressed : UsbBusState::defaulted);
            return ack(Action::address, static_cast<uint8_t>(s.value));
        case UsbRequest::set_configuration:
            if (s.value == 0u) {
                if (st == UsbBusState::configured) {
                    (Classes::control_reset(), ...);
                }
                state_.store(address_.load() != 0u ? UsbBusState::addressed : UsbBusState::defaulted);
                return ack(Action::configure, 0u);
            }
            if (s.value != 1u || (st != UsbBusState::addressed && st != UsbBusState::configured)) {
                return Answer{};
            }
            if (st == UsbBusState::configured) {
                (Classes::control_reset(), ...);
            }
            // CONFIGURED when the vector reports the status stage taken
            // (read_news()): until then the device stays ADDRESSED.
            state_.store(UsbBusState::addressed);
            config_owed_ = true;
            return ack(Action::configure, 1u);
        case UsbRequest::get_configuration:
            scratch_[0] = st == UsbBusState::configured ? 1u : 0u;
            return send(scratch_, 1u, s.length);
        case UsbRequest::get_status:
            if (s.recipient() == UsbSetup::to_endpoint) {
                const uint8_t address = static_cast<uint8_t>(s.index);
                if (!endpoint_named_ok(address)) {
                    return Answer{};
                }
                return send(nullptr, 2u, s.length, Action::endpoint_status, address);
            }
            scratch_[0] = s.recipient() == UsbSetup::to_device && (Descriptors::configuration[7] & 0x40u) != 0u
                              ? 1u
                              : 0u;   // self powered
            scratch_[1] = 0u;
            return send(scratch_, 2u, s.length);
        case UsbRequest::clear_feature:
        case UsbRequest::set_feature:
            if (s.recipient() == UsbSetup::to_endpoint && s.value == 0u) {   // ENDPOINT_HALT
                const uint8_t address = static_cast<uint8_t>(s.index);
                if (!endpoint_named_ok(address)) {
                    return Answer{};
                }
                return ack(s.request == UsbRequest::set_feature ? Action::halt_set : Action::halt_clear, address);
            }
            if (s.recipient() == UsbSetup::to_device && s.value == 1u) {   // DEVICE_REMOTE_WAKEUP: taken, not acted on
                return ack();
            }
            return Answer{};
        case UsbRequest::get_interface:
            scratch_[0] = 0u;
            return send(scratch_, 1u, s.length);
        case UsbRequest::set_interface:
            return s.value == 0u ? ack() : Answer{};
        default:
            return Answer{};
        }
    }

    static Answer descriptor(uint8_t type, uint8_t index, uint16_t asked) {
        switch (type) {
        case UsbDescriptorType::device:
            return send(Descriptors::device.data(), Descriptors::device.size(), asked);
        case UsbDescriptorType::configuration:
            if (index != 0u) {
                return Answer{};
            }
            return send(Descriptors::configuration.data(), Descriptors::configuration.size(), asked);
        case UsbDescriptorType::string: {
            const std::span<const uint8_t> s = Descriptors::string(index);
            return s.empty() ? Answer{} : send(s.data(), s.size(), asked);
        }
        default:   // a device qualifier: a full-speed-only device stalls it (9.4.3)
            return Answer{};
        }
    }

    /// A class's answer to a request it was routed, validated: a SEND
    /// truncated to wLength, a RECEIVE of one packet at most, for a
    /// host-to-device request that announced at least that many bytes.
    static Answer from_class(const UsbSetup& s, const UsbControlAnswer& c) {
        switch (c.kind) {
        case UsbControlAnswer::Kind::ack:
            return ack();
        case UsbControlAnswer::Kind::send:
            return send(c.data.data(), c.data.size(), s.length);
        case UsbControlAnswer::Kind::receive:
            if (!s.device_to_host() && c.receive_length <= usb_full_speed_packet && c.receive_length <= s.length) {
                Answer a;
                a.kind = Kind::receive;
                a.length = c.receive_length;
                return a;
            }
            return Answer{};
        case UsbControlAnswer::Kind::stall:
        default:
            return Answer{};
        }
    }

    static Answer route_interface(const UsbSetup& s) {
        Answer a;
        const uint8_t interface = static_cast<uint8_t>(s.index);
        (route_to<Classes>(K_interface, interface, s, a) || ...);
        return a;
    }
    static Answer route_endpoint(const UsbSetup& s) {
        Answer a;
        const uint8_t address = static_cast<uint8_t>(s.index);
        if (!endpoint_named_ok(address)) {
            return a;
        }
        (route_to<Classes>(K_endpoint, address, s, a) || ...);
        return a;
    }
    static constexpr bool K_interface = true;
    static constexpr bool K_endpoint = false;
    template <typename K>
    static bool route_to(bool interface, uint8_t which, const UsbSetup& s, Answer& out) {
        if (interface ? !K::owns_interface(which) : !K::owns_endpoint(which)) {
            return false;
        }
        out = from_class(s, K::control(s));
        return true;
    }
    template <typename K>
    static bool route_data(uint8_t interface, std::span<const uint8_t> bytes, Answer& out) {
        if (!K::owns_interface(interface)) {
            return false;
        }
        const UsbControlAnswer c = K::control_data(pending_setup_, bytes);
        out = c.kind == UsbControlAnswer::Kind::ack ? ack() : Answer{};
        return true;
    }

    template <typename K>
    static void bind_poll() {
        if constexpr (requires { K::bind_poll(&polled); }) {
            K::bind_poll(&polled);
        }
    }

    // ---- the vector -----------------------------------------------------------------------
    /// One pass (the header): out of line, shared by isr(), by
    /// isr_without_edges() and by the panic drain's polled body; its answer
    /// one byte (pass_ran), returned in a register.
    ///
    /// The bulk path is short by construction: one test of the report's
    /// rare events (UsbReport::rare) before every branch for them, the
    /// completions walked by their set bits alone, each class's serve() one
    /// comparison when its program side asked for nothing, the answer's tag
    /// one comparison, the doorbell one test of `moved`.
    [[gnu::noinline]] static uint8_t pass() {
        if (up_.load() == 0u) {
            return 0u;   // never attached, or released: no register of the block is touched
        }
        inside_ = true;
        uint8_t out = pass_ran;
        bool moved = false;
        bool faulted = false;
        const bool session = session_.load() != 0u;
        for (uint8_t k = 0; k < Controller::out_slots; ++k) {
            UsbReport r = Controller::take_events();
            if ((r.events & UsbReport::rare) != 0u) [[unlikely]] {
                if (r.has(UsbEvent::fault)) {
                    Controller::quiet();
                    fault_count_.store(static_cast<uint8_t>(fault_count_.load() + 1u));
                    t_faults_.store(static_cast<uint16_t>(t_faults_.load() + 1u));
                    (Classes::reset(), ...);
                    faulted = true;
                    moved = true;
                    break;
                }
                if (r.has(UsbEvent::supply_back)) {
                    supply_back_count_.store(static_cast<uint8_t>(supply_back_count_.load() + 1u));
                    moved = true;
                }
                if (session) {
                    moved = take_bus(r) || moved;
                }
            }
            if (!session) {
                // Outside a session (the pull-up down) the controller's
                // events are no host's: dropped, but for the fault and the
                // supply's return above.
                if (!r.has(UsbEvent::more)) {
                    break;
                }
                continue;
            }
            if (take_completions(r, moved)) {
                out = static_cast<uint8_t>(out | pass_took);
            }
            if (!r.has(UsbEvent::more)) {
                break;
            }
        }
        if (!faulted && session) {
            moved = carry_out_answer() || moved;
            (Classes::serve(), ...);
        }
        // The doorbell: rung only when no news event is queued, and closed
        // only by a post that queued, so a refusal leaves it open (the
        // header: the events that filled the queue read the words).
        if (moved && rung_.load() == heard_.load() && post<Self>(UsbNews{})) {
            rung_.store(static_cast<uint8_t>(rung_.load() + 1u));
        }
        if (faulted) {
            out = static_cast<uint8_t>(out | pass_faulted);
        }
        // The pass's last look, last of all (the header): an offer standing
        // on endpoint zero is withdrawn if a setup packet landed since its
        // hand-over; the next entry reports that setup packet.
        if (ep0_offer_ && session && !faulted && Controller::withdraw_if_overtaken()) {
            ep0_offer_ = false;
        }
        inside_ = false;
        return out;
    }

    /// The panic drain's body (a class's poll_tx()): a pass by hand, false
    /// when it would re-enter a pass the panic interrupted. The edges stay
    /// latched for the vector's next pass.
    static bool polled() {
        if (inside_) {
            return false;
        }
        return (pass() & pass_took) != 0u;
    }

    template <typename K>
    [[gnu::always_inline]] static void collect(UsbEdges<Classes...>& edges) {
        if constexpr (requires { { K::edges() } -> std::same_as<PortEdges>; }) {
            const PortEdges e = K::edges();
            constexpr uint8_t bit = static_cast<uint8_t>(1u << UsbEdges<Classes...>::template index<K>());
            if (e.rx) { edges.rx = static_cast<uint8_t>(edges.rx | bit); }
            if (e.tx_drained) { edges.tx_drained = static_cast<uint8_t>(edges.tx_drained | bit); }
            if (e.fault) { edges.fault = static_cast<uint8_t>(edges.fault | bit); }
        }
    }

    /// A report's bus events, in a session (docs/design/usb.md, "What one
    /// report can and cannot order"): what is not a completion's, the
    /// fault and the supply's return aside (pass()). True when a news word
    /// moved. Inlined into pass(), its one caller, with close_control() and
    /// the controller's take_events(), so the report is a local of the
    /// pass whose address never escapes - its fields in registers - and
    /// never an object returned through memory; nowhere is it cleared by a
    /// call (UsbReport).
    [[gnu::always_inline]] static bool take_bus(UsbReport& r) {
        bool moved = false;
        bool released = false;
        if (r.has(UsbEvent::reset) || r.has(UsbEvent::setup)) {
            // First of all: endpoint zero's offers withdrawn, so the time a
            // standing offer of the abandoned request can be taken ends here
            // (the header). A bus reset clears nothing in the buffers on the
            // controllers in view, and a setup packet only the stall.
            Controller::withdraw_control();
            ep0_offer_ = false;
        }
        if (r.has(UsbEvent::reset)) {
            // A bus reset clears the address register: the endpoints 1 to 15
            // released, and every word of the session at rest - a suspend
            // the bus reset ended among them (the classes' reset() puts
            // theirs at rest).
            Controller::set_address(0);
            if constexpr (Controller::address_before_status) {
                applied_address_ = 0;
            }
            Controller::deconfigure_endpoints();
            (Classes::reset(), ...);
            pending_address_ = no_address;
            config_status_owed_ = false;
            stage_ = Stage::idle;
            early_ = no_early;
            halted_.store(0u);
            suspended_.store(0u);
            reset_count_.store(static_cast<uint8_t>(reset_count_.load() + 1u));
            t_resets_.store(static_cast<uint16_t>(t_resets_.load() + 1u));
            released = true;
            moved = true;
        }
        if (r.has(UsbEvent::setup)) {
            close_control(r);
            // Endpoint zero unarmed until the dispatch answers (withdrawn
            // above): the host is answered NAK; and an address the abandoned
            // request was waiting to apply is dropped (its status stage
            // never went), and so is a configuration's status owed.
            pending_address_ = no_address;
            config_status_owed_ = false;
            const UsbSetup s = Controller::setup();
            setup_lo_.store(static_cast<uint32_t>(s.request_type) | (static_cast<uint32_t>(s.request) << 8) |
                            (static_cast<uint32_t>(s.value) << 16));
            setup_hi_.store(static_cast<uint32_t>(s.index) | (static_cast<uint32_t>(s.length) << 16));
            setup_at_.store(P::now());
            setup_epoch_.store(reset_count_.load());
            const uint8_t seq = static_cast<uint8_t>(setup_seq_.load() + 1u);
            setup_seq_.store(seq);
            // The data the dispatch may take is named by its setup packet's
            // number, and the numbers come round every 256 setup packets: a
            // control write's data number left standing would name a later
            // setup packet's data before any came. Every setup packet moves
            // it to the number farthest from its own, which no setup packet
            // the dispatch can still be answering carries (it would have to
            // lag 128 behind, and the dispatch's overtaken check drops those).
            data_seq_.store(static_cast<uint8_t>(seq ^ 0x80u));
            t_setups_.store(static_cast<uint16_t>(t_setups_.load() + 1u));
            stage_ = Stage::waiting;
            moved = true;
        }
        if (released) {
            r.in_done = static_cast<uint16_t>(r.in_done & 1u);
            r.out_done = static_cast<uint16_t>(r.out_done & 1u);
            r.out_lost = 0u;
        }
        if (r.has(UsbEvent::suspend)) {
            // A bus reset in the same report came after the suspend and
            // ended it: the other order needs 3 ms of idle bus after the
            // reset (USB 2.0 7.1.7.6) with the vector held off all that
            // time, which no device that answers its host can afford.
            if (!released) {
                suspended_.store(1u);
                (Classes::suspend(true), ...);
            }
            t_suspends_.store(static_cast<uint16_t>(t_suspends_.load() + 1u));
            moved = true;
        }
        if (r.has(UsbEvent::resume)) {
            suspended_.store(0u);
            (Classes::suspend(false), ...);
            t_resumes_.store(static_cast<uint16_t>(t_resumes_.load() + 1u));
            moved = true;
        }
        if (r.has(UsbEvent::supply_lost)) {
            suspended_.store(0u);   // the session ended, as at a detach
            (Classes::reset(), ...);
            supply_lost_count_.store(static_cast<uint8_t>(supply_lost_count_.load() + 1u));
            t_supply_losses_.store(static_cast<uint16_t>(t_supply_losses_.load() + 1u));
            moved = true;
        }
        return moved;
    }

    /// A report's completions, in a session: each set bit of the three
    /// masks visited once, lowest endpoint first, named by
    /// detail::lowest_set_bit() (rbit and clz on the Cortex-M33, ctz on
    /// Hazard3, a de Bruijn multiply on the Cortex-M0+), so an endpoint
    /// costs its own work and nothing for the numbers below it. True when a packet completed, either way (a loss
    /// alone is none: the panic drain's progress); `moved` set when a news
    /// word moved (a control write's data handed over). Inlined into
    /// pass(), its one caller.
    [[gnu::always_inline]] static bool take_completions(const UsbReport& r, bool& moved) {
        const uint32_t in = r.in_done;
        const uint32_t done = r.out_done;
        const uint32_t lost = r.out_lost;
        uint32_t left = in | done | lost;
        if (left == 0u) {
            return false;
        }
        do {
            const uint8_t n = detail::lowest_set_bit(left);
            const uint32_t bit = uint32_t{1} << n;
            left &= left - 1u;
            if ((in & bit) != 0u) {
                if (n == 0u) {
                    ep0_offer_ = false;   // taken; ep0_in_done() notes the next offer
                    moved = ep0_in_done() || moved;
                } else {
                    (deliver_in<Classes>(n) || ...);
                }
            }
            if ((done & bit) != 0u) {
                const std::span<const uint8_t> data = Controller::out_data(n);
                if (n == 0u) {
                    ep0_offer_ = false;
                    moved = ep0_out_done(data) || moved;
                } else {
                    (deliver_out<Classes>(n, data) || ...);
                }
            }
            if ((lost & bit) != 0u && n != 0u) {
                (deliver_lost<Classes>(n) || ...);
            }
        } while (left != 0u);
        return (in | done) != 0u;
    }

    /// A setup packet taken: what endpoint zero completed in the same
    /// report settled first. An IN is the previous request's (nothing has
    /// answered the new one): the status an address waited for is settled,
    /// anything else dropped. An empty OUT is the old request's status and
    /// is dropped; an OUT with bytes is the new request's data, kept for
    /// its RECEIVE (a controller may have taken it into a buffer the
    /// abandoned request left offered).
    [[gnu::always_inline]] static void close_control(UsbReport& r) {
        if (stage_ == Stage::status_in && (r.in_done & 1u) != 0u) {
            (void)ep0_in_done();   // a news word it moves rings with the setup packet's
        }
        r.in_done = static_cast<uint16_t>(r.in_done & ~1u);
        early_ = no_early;
        if ((r.out_done & 1u) != 0u) {
            const std::span<const uint8_t> data = Controller::out_data(0);
            if (!data.empty()) {
                const size_t n = data.size() < usb_full_speed_packet ? data.size() : usb_full_speed_packet;
                Controller::copy_out_data(control_buf_, data.data(), n);
                early_ = static_cast<uint8_t>(n);
            }
            r.out_done = static_cast<uint16_t>(r.out_done & ~1u);
        }
    }

    /// The dispatch's answer, if one is new: carried out when it names the
    /// newest setup packet and endpoint zero waits for that phase of it,
    /// dropped and counted otherwise. True when a news word moved.
    [[gnu::always_inline]] static bool carry_out_answer() {
        const uint16_t tag = ans_tag_.load();
        if (tag == applied_tag_) {
            return false;   // the pass's common case: one load and a compare, inline
        }
        return carry_out(tag);
    }
    static bool carry_out(uint16_t tag) {
        applied_tag_ = tag;
        std::atomic_signal_fence(std::memory_order_acquire);   // the words, then the bytes they lend
        const uint8_t phase = static_cast<uint8_t>(tag & phase_mask);
        const bool current = static_cast<uint8_t>(tag >> 8) == setup_seq_.load() &&
                             ((phase == phase_setup && stage_ == Stage::waiting) ||
                              (phase == phase_data && stage_ == Stage::data_answer));
        if (!current) {
            t_stale_.store(static_cast<uint16_t>(t_stale_.load() + 1u));
            return false;
        }
        const Kind kind = ans_kind_.load();
        const Action action = ans_action_.load();
        const uint8_t value = ans_value_.load();
        switch (kind) {
        case Kind::send: {
            const uint8_t* data = ans_data_;
            if (action == Action::endpoint_status) {
                status_[0] = Controller::stalled(value) ? 1u : 0u;
                status_[1] = 0u;
                data = status_;
            }
            tx_ = data;
            tx_length_ = ans_length_.load();
            tx_sent_ = 0;
            const uint16_t asked = static_cast<uint16_t>(setup_hi_.load() >> 16);
            // A zero-length packet closes a data stage shorter than asked
            // that ends on a packet boundary (USB 2.0 8.5.3.2).
            tx_zlp_ = tx_length_ < asked && (tx_length_ % usb_full_speed_packet) == 0u;
            stage_ = Stage::in_data;
            send_chunk();
            return false;
        }
        case Kind::receive:
            rx_expected_ = static_cast<uint8_t>(ans_length_.load());
            rx_got_ = 0;
            if (early_ != no_early) {
                // The data came with the setup packet: handed over now.
                rx_got_ = early_;
                early_ = no_early;
                return data_complete();
            }
            stage_ = Stage::out_data;
            ep0_submitted(Controller::submit_out(0, usb_full_speed_packet));
            return false;
        case Kind::ack:
            switch (action) {
            case Action::address:
                if constexpr (Controller::address_before_status) {
                    // The new address now, before its status stage (the
                    // controller's moment); the one it replaces kept, for an
                    // overtaken status below.
                    restore_address_ = applied_address_;
                    Controller::set_address(value);
                    applied_address_ = value;
                } else {
                    pending_address_ = value;
                }
                break;
            case Action::configure:
                if (!apply_configuration(value)) {
                    return true;
                }
                config_status_owed_ = value != 0u;
                break;
            case Action::halt_set:
            case Action::halt_clear: {
                // Endpoint zero's halt is taken and not acted on: USB 2.0
                // 9.4.5 neither requires nor recommends it for the default
                // pipe, and a stall written there here, outside the
                // controller's overtaken check, could stall a newer
                // request's data stage.
                if (usb_ep_number(value) != 0u) {
                    const bool on = action == Action::halt_set;
                    Controller::stall(value, on);
                    const uint32_t bits = halted_.load();
                    halted_.store(on ? (bits | halt_bit(value)) : (bits & ~halt_bit(value)));
                }
                break;
            }
            default:
                break;
            }
            stage_ = Stage::status_in;
            {
                const UsbSubmit status = Controller::submit_in(0, {});
                if constexpr (Controller::address_before_status) {
                    // A setup packet overtook SET_ADDRESS's status: it came
                    // at the address the host still uses, which the early
                    // write had just replaced - put back, or the device stays
                    // deaf to the host until its next bus reset. A setup
                    // packet sent to the old address after the controller
                    // took the new one is not the device's at all, and the
                    // host's next reset is the way back (the controller's
                    // page counts that window).
                    if (status == UsbSubmit::overtaken && action == Action::address) {
                        Controller::set_address(restore_address_);
                        applied_address_ = restore_address_;
                    }
                }
                ep0_submitted(status);
            }
            return false;
        case Kind::stall:
        case Kind::none:
        default:
            stall_control();
            return false;
        }
    }

    /// A configuration applied before its status stage: endpoints 1 to 15
    /// released and each class's data side dropped, then, for value 1,
    /// each class claims and arms its endpoints. A class that refuses (a
    /// controller defect, fits() having passed) leaves the device
    /// unconfigured and endpoint zero stalled, counted, the dispatch told.
    static bool apply_configuration(uint8_t value) {
        Controller::deconfigure_endpoints();
        (Classes::reset(), ...);
        halted_.store(0u);
        if (value == 0u) {
            return true;
        }
        if ((Classes::configure() && ...)) {
            return true;
        }
        Controller::deconfigure_endpoints();
        (Classes::reset(), ...);
        t_refusals_.store(static_cast<uint16_t>(t_refusals_.load() + 1u));
        config_refused_.store(static_cast<uint8_t>(config_refused_.load() + 1u));
        stall_control();
        return false;
    }

    /// Endpoint zero stalled both ways, through the controller's overtaken
    /// check like every hand-over on endpoint zero: counted a stall when it
    /// stands, a stale answer when a newer setup packet overtook it.
    static void stall_control() {
        if (Controller::stall_control() == UsbSubmit::overtaken) {
            t_stale_.store(static_cast<uint16_t>(t_stale_.load() + 1u));
        } else {
            t_stalls_.store(static_cast<uint16_t>(t_stalls_.load() + 1u));
        }
        stage_ = Stage::idle;
    }

    /// A submit on endpoint zero: an offer noted (the pass's last look,
    /// pass()); a refusal (a controller's defect) counted as one; an
    /// overtaken one (a newer setup packet stands, its report next) counted
    /// with the stale answers.
    static void ep0_submitted(UsbSubmit s) {
        if (s == UsbSubmit::offered) {
            ep0_offer_ = true;
        } else if (s == UsbSubmit::refused) {
            t_refusals_.store(static_cast<uint16_t>(t_refusals_.load() + 1u));
        } else if (s == UsbSubmit::overtaken) {
            t_stale_.store(static_cast<uint16_t>(t_stale_.load() + 1u));
        }
    }

    static void send_chunk() {
        const uint16_t left = static_cast<uint16_t>(tx_length_ - tx_sent_);
        const uint16_t n = left < usb_full_speed_packet ? left : usb_full_speed_packet;
        ep0_submitted(Controller::submit_in(0, std::span<const uint8_t>(tx_ + tx_sent_, n)));
        tx_sent_ = static_cast<uint16_t>(tx_sent_ + n);
    }

    /// An IN completion on endpoint zero, by stage. True when a news word
    /// moved (a configuration's status stage taken).
    static bool ep0_in_done() {
        switch (stage_) {
        case Stage::in_data:
            if (tx_sent_ < tx_length_) {
                send_chunk();
            } else if (tx_zlp_) {
                tx_zlp_ = false;
                stage_ = Stage::in_zlp;
                ep0_submitted(Controller::submit_in(0, {}));
            } else {
                stage_ = Stage::status_out;
                ep0_submitted(Controller::submit_out(0, usb_full_speed_packet));
            }
            return false;
        case Stage::in_zlp:
            stage_ = Stage::status_out;
            ep0_submitted(Controller::submit_out(0, usb_full_speed_packet));
            return false;
        case Stage::status_in:
            // The status of an OUT request went: an address waiting for it
            // takes effect now, at the old address it travelled at, and a
            // configuration waiting for it is reported to the dispatch.
            stage_ = Stage::idle;
            if (pending_address_ != no_address) {
                Controller::set_address(pending_address_);
                pending_address_ = no_address;
            }
            if (config_status_owed_) {
                config_status_owed_ = false;
                configured_count_.store(static_cast<uint8_t>(configured_count_.load() + 1u));
                return true;
            }
            return false;
        default:
            return false;
        }
    }

    /// True when a news word moved (a RECEIVE's data handed over).
    static bool ep0_out_done(std::span<const uint8_t> data) {
        switch (stage_) {
        case Stage::out_data: {
            const size_t room = usb_full_speed_packet - rx_got_;
            const size_t n = data.size() < room ? data.size() : room;
            Controller::copy_out_data(control_buf_ + rx_got_, data.data(), n);
            rx_got_ = static_cast<uint8_t>(rx_got_ + n);
            if (rx_got_ >= rx_expected_ || data.size() < usb_full_speed_packet) {
                return data_complete();
            }
            ep0_submitted(Controller::submit_out(0, usb_full_speed_packet));
            return false;
        }
        case Stage::status_out:
            stage_ = Stage::idle;
            return false;
        case Stage::waiting:
            // A setup packet recorded, its answer not carried out: bytes that
            // came are its data stage's - a reception the controller had
            // already begun when the setup packet's withdraw landed - and are
            // kept for its RECEIVE, as close_control() keeps them. An empty
            // packet is no data stage's and is dropped.
            if (!data.empty()) {
                const size_t n = data.size() < usb_full_speed_packet ? data.size() : usb_full_speed_packet;
                Controller::copy_out_data(control_buf_, data.data(), n);
                early_ = static_cast<uint8_t>(n);
            }
            return false;
        default:
            return false;
        }
    }

    /// A RECEIVE's bytes published for the dispatch: the buffer (plain
    /// stores), its length and the instant it was complete, the fence, then
    /// the sequence number that names them.
    static bool data_complete() {
        data_len_.store(rx_got_);
        data_at_.store(P::now());
        std::atomic_signal_fence(std::memory_order_release);
        data_seq_.store(setup_seq_.load());
        stage_ = Stage::data_answer;
        return true;
    }

    template <typename K>
    static bool deliver_in(uint8_t number) {
        if (!K::owns_endpoint(usb_ep_in(number))) {
            return false;
        }
        K::in_done(number);
        return true;
    }
    template <typename K>
    static bool deliver_out(uint8_t number, std::span<const uint8_t> data) {
        if (!K::owns_endpoint(usb_ep_out(number))) {
            return false;
        }
        K::out_done(number, data);
        return true;
    }
    template <typename K>
    static bool deliver_lost(uint8_t number) {
        if (!K::owns_endpoint(usb_ep_out(number))) {
            return false;
        }
        K::out_lost(number);
        return true;
    }

    static constexpr uint8_t no_address = 0xFF;
    static constexpr uint8_t no_early = 0xFF;

    /// An endpoint's bit in halted_: IN n at n, OUT n at 16 + n.
    static constexpr uint32_t halt_bit(uint8_t address) {
        return uint32_t{1} << (usb_ep_number(address) + (usb_ep_is_in(address) ? 0u : 16u));
    }

    // ---- the dispatch's words (By::main: the device's dispatch writes them) ---------
    static inline Word<UsbBusState, By::main> state_{UsbBusState::detached};
    static inline Word<uint8_t, By::main> up_{0};        // the vector's entry test: the block is up
    static inline Word<uint8_t, By::main> session_{0};   // the pull-up is up: the vector serves the host
    static inline Word<uint8_t, By::main> heard_{0};     // the doorbell's count the news events have heard
    static inline Word<uint8_t, By::main> address_{0};
    static inline Word<uint16_t, By::main> worst_{0};    // since the last bus reset (the header)
    // the answer: every field before the tag
    static inline Word<Kind, By::main> ans_kind_{Kind::none};
    static inline Word<Action, By::main> ans_action_{Action::none};
    static inline Word<uint8_t, By::main> ans_value_{0};
    // the bytes a SEND lends: a plain word (a pointer is wider than the
    // host's atomic width), stored before publish()'s fence with the bytes,
    // read after the tag's acquire fence in the vector
    static inline const uint8_t* ans_data_ = nullptr;
    static inline Word<uint16_t, By::main> ans_length_{0};
    static inline Word<uint16_t, By::main> ans_tag_{0};
    // the dispatch's alone
    static inline uint8_t resets_seen_ = 0;
    static inline uint8_t setup_done_ = 0;
    static inline uint8_t published_ = 0;   // publish()'s count, in every tag
    static inline uint8_t faults_seen_ = 0;
    static inline uint8_t lost_seen_ = 0;
    static inline uint8_t back_seen_ = 0;
    static inline uint8_t refused_seen_ = 0;
    static inline uint8_t configured_seen_ = 0;
    // SET_CONFIGURATION(1) answered, its status stage not yet reported
    static inline bool config_owed_ = false;
    static inline bool awaiting_data_ = false;
    static inline bool supply_ok_ = true;
    static inline BootCause boot_ = BootCause::power_on;
    static inline ReplyTo<UsbAttachReply> capsule_{};
    static inline UsbSetup pending_setup_{};
    static inline uint8_t scratch_[2]{};   // lent to the vector until the transfer closes
    static inline TimeEvent<P, Self, UsbRaise> raise_{UsbRaise{}};

    // ---- the vector's words (By::isr: the controller's vector writes them) ----------
    static inline Word<uint8_t, By::isr> rung_{0};
    static inline Word<uint8_t, By::isr> reset_count_{0};
    static inline Word<uint8_t, By::isr> fault_count_{0};
    static inline Word<uint8_t, By::isr> supply_lost_count_{0};
    static inline Word<uint8_t, By::isr> supply_back_count_{0};
    static inline Word<uint8_t, By::isr> config_refused_{0};
    static inline Word<uint8_t, By::isr> configured_count_{0};   // configurations whose status stage went
    static inline Word<uint8_t, By::isr> suspended_{0};
    static inline Word<uint8_t, By::isr> setup_seq_{0};
    static inline Word<uint32_t, By::isr> setup_lo_{0};
    static inline Word<uint32_t, By::isr> setup_hi_{0};
    static inline Word<uint32_t, By::isr> setup_at_{0};
    static inline Word<uint8_t, By::isr> setup_epoch_{0};   // reset_count_ when the setup packet came
    static inline Word<uint8_t, By::isr> data_seq_{0x80};   // the setup number ^ 0x80 until its data is complete
    static inline Word<uint8_t, By::isr> data_len_{0};
    static inline Word<uint32_t, By::isr> data_at_{0};    // the kernel tick the data was complete
    // the classes' endpoints the host halted, as the vector applied it
    // (halt_bit()); put to rest by the dispatch's rest(), the vector off
    static inline Word<uint32_t, By::isr> halted_{0};
    static inline uint8_t control_buf_[usb_full_speed_packet]{};   // published before data_seq_
    static inline Word<uint16_t, By::isr> t_resets_{0};
    static inline Word<uint16_t, By::isr> t_setups_{0};
    static inline Word<uint16_t, By::isr> t_stalls_{0};
    static inline Word<uint16_t, By::isr> t_suspends_{0};
    static inline Word<uint16_t, By::isr> t_resumes_{0};
    static inline Word<uint16_t, By::isr> t_refusals_{0};
    static inline Word<uint16_t, By::isr> t_faults_{0};
    static inline Word<uint16_t, By::isr> t_supply_losses_{0};
    static inline Word<uint16_t, By::isr> t_stale_{0};
    // the vector's alone: endpoint zero's machine
    static inline Stage stage_ = Stage::idle;
    static inline uint16_t applied_tag_ = 0;
    static inline const uint8_t* tx_ = nullptr;
    static inline uint16_t tx_length_ = 0;
    static inline uint16_t tx_sent_ = 0;
    static inline bool tx_zlp_ = false;
    static inline uint8_t rx_expected_ = 0;
    static inline uint8_t rx_got_ = 0;
    static inline uint8_t early_ = no_early;
    static inline uint8_t pending_address_ = no_address;
    // A controller that takes the address before the status stage: the one
    // it holds, and the one an overtaken SET_ADDRESS puts back (carry_out())
    static inline uint8_t applied_address_ = 0;
    static inline uint8_t restore_address_ = 0;
    static inline bool config_status_owed_ = false;   // a configuration applied, its status stage not yet taken
    static inline bool ep0_offer_ = false;   // an offer stands on endpoint zero, made and not taken or withdrawn
    static inline uint8_t status_[2]{};
    // A pass is running: the vector's, read by polled() with interrupts
    // masked, the only other reader; volatile so that read is made.
    static inline volatile bool inside_ = false;
};

} // namespace brio
