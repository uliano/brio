/*
 * usb_v4.hpp
 *
 * ST's USB full-speed device controller with 32-bit packet memory (USB_DRD
 * in the device headers), version 4 here, in device mode: the endpoint
 * controller under the active-object device of util/usb/usb_device.hpp.
 * `UsbV4` realizes the `UsbEndpointController` contract at the packet, so
 * the device (`UsbControlPlane`) answers a host's enumeration over it and
 * util/usb/cdc_port.hpp's `UsbCdcPort` makes the chip a serial port on its
 * own connector. The STM32H5 and the STM32G0B1/G0C1 carry this block; what
 * each decides around it is its table (stm32h5/usb.hpp, stm32g0/usb.hpp),
 * which is also where the names a program uses are: `Usb`, and
 * `UsbOn<UsbKernel::...>` where the 48 MHz has more than one source.
 *
 * A program does not drive it: it names it under the device and a class,
 * lists the device in its kernel, asks the device for the bus with an event
 * and binds the vector. The smallest use, a CDC ACM port (docs/st/usb_v4.md
 * writes out the descriptors and the complete program):
 *
 *     using Port = brio::UsbCdcPort<brio::Usb, P, 0, 1, 2, 256, 256, 3>;   // bulk OUT 2, bulk IN 3
 *     using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;
 *     extern "C" void USB_DRD_FS_IRQHandler() { Device::isr_without_edges(); }   // the STM32H5's name
 *     brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
 *
 * Section numbers here are RM0481's (STM32H5); RM0444's (STM32G0) 37.n is
 * 61.n.
 *
 * WHO CALLS WHAT, AND FROM WHERE. The device's dispatch calls init<P>(),
 * release<P>() and connect<P>(); its init() calls line_down<P>() after a
 * warm boot, before the kernel dispatches anything. init() waits, each wait
 * bounded, for what the table powers (a supply, an oscillator) and for the
 * transceiver's start-up; it writes the vector's own words with the
 * interrupt line off, the one hand-over of those words. connect() runs
 * inside a LineGuard (the line off at the interrupt controller, every other
 * interrupt open). pend() raises the line at the interrupt controller and
 * touches nothing of the block, so it is legal in every state of it,
 * released included. Every other verb of the contract is the vector's,
 * called from inside UsbControlPlane::isr(); none takes a guard. Nothing in
 * them waits but two things: the packet memory's settling, once per received
 * packet (below), and a claim that finds a register draining
 * (deconfigure_endpoints()). Storage: submit_in() copies the caller's packet
 * into the packet memory, so the span is free when it returns; out_data()
 * hands out the driver's own copy of the last packet, in SRAM, valid until
 * the next take_events() that reports a packet on that endpoint. The
 * readbacks are register or table loads that change nothing, but
 * remote_wakeup(), which writes CNTR inside the LineGuard it takes itself.
 *
 * WHAT THE SILICON OFFERS THAT BEARS ON COST, and what is taken
 * (docs/st/usb_v4.md has the inventory as a table):
 *
 *  - DOUBLE-BUFFERED BULK (61.5.3): taken for every bulk OUT endpoint that
 *    has its number to itself. Its register is then one-way and owns both
 *    descriptor words: the hardware fills one buffer while the driver reads
 *    the other, and the data toggle selects which (DTOGRX, with DTOGTX
 *    standing in as SW_BUF, the driver's half). A completion leaves the
 *    endpoint refusing the next packet (DTOGRX equal to SW_BUF, "a buffer
 *    conflict", answered NAK) until SW_BUF is toggled - so the toggle is in
 *    the first store of the completion's service, the one that clears VTRX,
 *    before the settling and the copy, when the class holds a CREDIT beyond
 *    the packet just received (a credit: one submit_out() the driver has not
 *    yet answered with a completion); with none, the grant waits for the
 *    class's next submit_out().
 *  - TWO CREDITS ON A SINGLE-BUFFERED OUT TOO: `out_slots` is 2 for every
 *    bulk OUT, so the class's credit count does not depend on the endpoint
 *    numbering. A single-buffered OUT holds one packet in the hardware and
 *    records the second credit; its service arms the register again (STATRX
 *    to VALID) as soon as the packet is in the driver's own copy, which is
 *    61.5.2's order with "processed" meaning copied out of the packet
 *    memory. A submit_out() that finds a packet armed or a completion
 *    standing unserved (VTRX) records its credit and never grants: VALID
 *    then would give the hardware a buffer whose packet nobody has read.
 *  - A bulk IN stays single-buffered: the stack hands a controller one IN
 *    packet at a time (`in_slots` is one), and with one packet in hand a
 *    second buffer has nothing to hold.
 *  - ENDPOINT NUMBERS FREE OF REGISTER INDICES: a register answers the
 *    endpoint number its EA field names (61.6.7), so registers are handed out
 *    in claim order and any number 1..15 is accepted. Two enabled registers
 *    must not carry the same number - so the two directions of one number
 *    share one register, single-buffered and of one type, and a
 *    double-buffered bulk OUT whose IN twin is claimed after it is folded
 *    back into a shared register at that claim. The CDC class with distinct
 *    bulk numbers (its `ep_data_in`) is what gets the double buffer.
 *  - THE PACKET MEMORY, laid out once and never allocated: the descriptor
 *    table at 0x000 (61.7), then two 64-byte buffers per register, A and B,
 *    at 0x040 + 128 x r; 1088 of the 2048 bytes for every endpoint this block
 *    can have at full speed's 64-byte packets, so no claim can run it out and
 *    the budget is the eight registers, which fits() counts at compile time.
 *  - THE INTERRUPT LINE: one, with CTR, RST_DCON, SUSP, WKUP, ERR and PMAOVR
 *    enabled; SOF and ESOF masked (a thousand interrupts a second for a frame
 *    number FNR holds anyway).
 *  - NO DMA: the block has none; the core copies, 16 word accesses per
 *    64-byte packet.
 *
 * THE PACKET MEMORY SETTLES AFTER THE INTERRUPT. During an OUT transfer the
 * CTR interrupt "is triggered a little before the last USB SRAM accesses
 * have completed", and the manufacturer's workaround is a delay of 800 ns
 * before the packet memory is read (ES0565 2.20.1 for the STM32H562, ES0621
 * 2.19.1 for the STM32H523). The time is the table's (`ctr_settle_ns`), and
 * so is the stopwatch it is counted on: a table whose core has a cycle
 * counter counts from the service's entry, so the store that clears VTRX
 * falls inside the wait; one without waits the whole time over.
 *
 * ENDPOINT ZERO AT A SETUP PACKET, and the window that remains. When the
 * block takes a SETUP on a control endpoint it sets DTOGTX to 1 and DTOGRX
 * to 0 and BOTH STATTX and STATRX to NAK (61.5.2, "Control transfers in
 * Device mode"), whatever they stood at; it takes the SETUP at VALID, NAK or
 * STALL alike, and refuses it with no handshake only while a VTRX of that
 * register stands unserved, when the host must send it again. So the block
 * withdraws endpoint zero's offers and its stall by itself in the instant it
 * takes the setup packet, and a bus reset disables every endpoint register
 * (61.5.2, "USB bus reset"): withdraw_control() has nothing left to do, and
 * withdraw_if_overtaken() answers false. What remains is the toggle field's
 * own race. STATTX and STATRX invert on a written one, so a hand-over is a
 * store computed from a read of CHEP0R: a setup packet that lands between
 * the read and the store has set the status to NAK, and the store, computed
 * for the status before it, inverts NAK into VALID (or STALL) - the
 * abandoned request's answer offered, or its stall standing, over the new
 * one. submit_in(0), submit_out(0) and stall_control() therefore read
 * CHEP0R, answer `overtaken` if a setup packet stands unserved (VTRX and
 * SETUP both set), make the store, read CHEP0R again and, when a setup
 * packet stands now, bring both statuses back to NAK with a store computed
 * from that second read, and answer `overtaken`. No other setup packet can
 * land after the second read, the block refusing one while that VTRX
 * stands; what can still move the status is the host's next token on
 * endpoint zero, which a stale VALID or STALL answers, and the host sends it
 * no sooner than 29 bit times after the setup packet's handshake, 2410 ns
 * (`usb_host_gap_ns`, util/usb/device.hpp). So the race is closed while the
 * WINDOW, from the first read to the corrective store, is shorter than that:
 * two reads and two stores of the block and the few instructions between
 * them, run from SRAM so that a flash bank under erase cannot stall them
 * (the table's from_ram()). The families' pages give the figure at their
 * clocks. A window that is longer - a low clock, a DMA that takes the buses
 * - compiles, and what it leaves is the residual window of docs/design/usb.md
 * ("Endpoint zero between a setup packet and its answer").
 *
 * THE DROP INSTANT (util/usb/usb_device.hpp, the controller's contract): the
 * kernel tick at which the pull-up last left the wire. The pull-up is
 * BCDR.DPPU_DPD, the block's own 1.5 kOhm on D+ (61.6.6), and the pad
 * follows the bit at once. A system reset puts BCDR at its reset value with
 * every other register, so the line drops at the reset itself; after a warm
 * boot the device's init() calls line_down(), which resets the block and
 * stamps that instant - later than the true drop, so the first attach waits
 * at least the minimum. connect(false) and release() stamp where they clear
 * the bit; init() stamps when it resets a block whose line nothing vouched
 * for (at boot, or after connect(true)).
 *
 * THE COLD LINE (cold_line()): whether the pull-up has not risen since a
 * boot that proves it was off the wire for the whole outage, so that the
 * first raise needs no minimum. Read once, at the first call (the device's
 * init(), before anything brings the block up): a cold boot by the table's
 * boot_cause() AND the block's bus clock found closed, its reset value - an
 * image started by a debugger without a reset finds the previous program's
 * block running, and reads warm whatever the record says. connect(true) ends
 * it.
 *
 * THE BLOCK HAS NO VBUS INPUT (table 685), so the report never carries the
 * cable's supply: a cable pulled from a board with its own supply ends no
 * session the device can see, the bus goes idle and the block reports a
 * suspend after 3 ms of it (61.6.2, SUSP), which closes the port.
 *
 * SLEEP. The block needs its 48 MHz and its bus clock to see the host, and a
 * Stop turns both off: the deepest rung that keeps them is Sleep, `light`,
 * the controller's ceiling attached and suspended alike.
 *
 * Not covered yet, each with its reason (docs/st/usb_v4.md): host mode;
 * isochronous endpoints and the 512-byte threshold (no class streams); a
 * double-buffered bulk IN (the stack's one packet per endpoint); LPM (the
 * stack's descriptors declare USB 2.00 with no BOS descriptor, so no host
 * sends an LPM token); battery charging detection; the SOF pulse on a pad;
 * the control endpoint's STATUS_OUT and STALL-ahead of 61.5.2 (the contract
 * does not tell the controller which stage the stack is in); remote wake-up
 * acted on by the stack (remote_wakeup() is a bench verb); a low-power
 * suspend with the system in Stop.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <concepts>
#include <span>

#include "kernel/platform.hpp"
#include "kernel/shared.hpp"
#include "st/chip.hpp"
#include "st/regs/usb_v4.hpp"
#include "util/reset_cause.hpp"
#include "util/usb/usb_device.hpp"

namespace brio {

/**
 * The second layer of a chip's table (brio/st/chip.hpp has the first): the
 * block's one instance and what stands around it.
 */
template <typename C>
concept UsbV4Chip =
    StChip<C> &&
    requires(bool on, uint32_t mark, uint32_t cycles, typename C::Irq line) {
        /// Whether the part has the block and its manual was read: on any
        /// other the driver's verbs refuse to compile.
        { C::present } -> std::convertible_to<bool>;
        { C::regs() } -> std::same_as<UsbV4Regs::Block<typename C::Word>&>;
        /// The packet memory, reached by words alone (61.7).
        { C::pma() } -> std::same_as<UsbV4Regs::Pma<typename C::Word>&>;
        { C::irq } -> std::convertible_to<typename C::Irq>;
        /// The interrupt controller's further verbs on a line:
        /// enable_now() has it taken, if it was pending, before the next
        /// instruction.
        { C::Interrupts::enabled(line) } -> std::same_as<bool>;
        C::Interrupts::enable_now(line);
        C::Interrupts::set_pending(line);
        C::bus_clock(on);
        { C::bus_clock() } -> std::same_as<bool>;
        C::reset();
        /// The two pads handed to the block, or given back.
        C::pads(on);
        /// The sources of the block's 48 MHz (an enumeration), and the undoing
        /// of power_up<kernel, Clock>() below.
        typename C::Kernel;
        C::power_down();
        /// Why the chip last reset (util/reset_cause.hpp).
        { C::boot_cause() } -> std::same_as<BootCause>;
        /// How long after a completed reception's flag the packet memory still
        /// moves, and the transceiver's start-up time (tSTARTUP).
        { C::ctr_settle_ns } -> std::convertible_to<uint32_t>;
        { C::startup_ns } -> std::convertible_to<uint32_t>;
        /// The stopwatch: mark() names an instant, wait_since() returns no
        /// sooner than `cycles` of the core after it.
        { C::mark() } -> std::same_as<uint32_t>;
        C::wait_since(mark, cycles);
        /// Whether the core loads a word from any address, or from a multiple
        /// of four alone.
        { C::unaligned_loads } -> std::convertible_to<bool>;
        /// Three more, templates checked where they are used:
        ///     C::template power_up<kernel, Clock>() -> bool
        /// brings up the transceivers' supply, the 48 MHz and the stopwatch;
        /// false when one never comes, everything it started undone, and a
        /// compile error for a clock that cannot serve;
        ///     C::template bus_hz<Clock> -> uint32_t, the block's bus clock;
        ///     C::template from_ram<Body>(uint8_t) -> UsbSubmit
        /// runs Body::run() with every instruction of it fetched from SRAM.
    };

/// The packet's ceiling at full speed, on every endpoint this driver serves.
inline constexpr uint16_t usb_v4_packet = usb_full_speed_packet;
/// The least bus clock the block works with (61.5.2's note).
inline constexpr uint32_t usb_v4_min_bus_hz = 12'000'000u;

/// The longest transaction full speed carries on a bulk or interrupt
/// endpoint of this block, from its token to its handshake, in bit times:
/// the token (32 bits, at most 4 stuffed - one in six past the SYNC - and
/// the 3 of its end), the longest turn-around (18, USB 2.0 7.1.18), a data
/// packet of 64 bytes (544 bits, at most 90 stuffed, 3), the turn-around
/// again and the handshake (16 bits, 2 stuffed, 3) - 733 bit times, 61.2 us
/// at the slowest data rate full speed allows (7.1.11), used as 62 us.
/// deconfigure_endpoints() waits it out before a register it disabled is
/// laid out again.
inline constexpr uint32_t usb_v4_transaction_ns = 62'000u;
static_assert((39ull + 18u + 637u + 18u + 21u) * 1'000'000'000ull / 11'970'000ull < usb_v4_transaction_ns);

/**
 * What a store into an endpoint register does, and the stores that are not
 * one plain field: pure functions of the value read, so that a check can run
 * them over every value (brio/st/regs/usb_v4.hpp says why the register needs
 * them).
 */
struct UsbV4Chep {
    using Chepr = UsbV4Regs::Chepr;
    using Stat = UsbV4Regs::Stat;

    /// Host mode's flags, cleared by a zero, and its plain fields.
    static constexpr uint32_t host_flags = Chepr::cleared_by_zero & ~(Chepr::vtrx.mask | Chepr::vttx.mask);
    static constexpr uint32_t host_fields = Chepr::devaddr.mask | Chepr::ls_ep.mask;

    /// The store that changes nothing, from the read `chep`, before the one
    /// change a verb ORs in.
    static constexpr uint32_t same(uint32_t chep) { return (chep & Chepr::plain) | Chepr::cleared_by_zero; }

    /// The register after `store` lands on `now`: the hardware's rule.
    static constexpr uint32_t stored(uint32_t now, uint32_t store) {
        return ((now ^ store) & Chepr::inverted_by_one) | (now & store & Chepr::cleared_by_zero) |
               (store & Chepr::plain) | (now & Chepr::setup.mask);
    }

    /// A halt's release on a transmit direction (UsbV4::stall()), one store
    /// from the read `chep`: DTOGTX to DATA0 (USB 2.0 9.4.5), and, from
    /// STALL - which no transaction moves - STATTX to `back`; from any other
    /// status the status's bits are written zero, so a transaction that ends
    /// between the read and the store keeps the NAK it left.
    static constexpr uint32_t release_tx(uint32_t chep, uint32_t back) {
        const bool halted = Chepr::stattx.in(chep) == Stat::stall;
        return same(chep) | (chep & Chepr::dtogtx.mask) |
               (halted ? ((chep & Chepr::stattx.mask) ^ Chepr::stattx.of(back)) : 0u);
    }
    /// The same on a single-buffered receive direction: from STALL, VALID
    /// when the class holds a `credit` and no completion stands unserved
    /// (VTRX, which cannot rise under STALL), NAK otherwise; from any other
    /// status, DTOGRX alone.
    static constexpr uint32_t release_rx(uint32_t chep, bool credit) {
        const bool halted = Chepr::statrx.in(chep) == Stat::stall;
        const uint32_t back = credit && (chep & Chepr::vtrx.mask) == 0u ? Stat::valid : Stat::nak;
        return same(chep) | (chep & Chepr::dtogrx.mask) |
               (halted ? ((chep & Chepr::statrx.mask) ^ Chepr::statrx.of(back)) : 0u);
    }
    /// The same on a double-buffered receive direction (61.5.3): DTOGRX to
    /// DATA0 and SW_BUF (DTOGTX) set opposite it - a grant - or equal to it -
    /// a buffer conflict, nothing taken. From STALL the grant is a `credit`
    /// with no completion standing, and STATRX comes back to VALID with it or
    /// to NAK without. From any other status the grant is the one the read
    /// shows and STATRX's bits are written zero; a read in conflict - every
    /// completion leaves one - is a register no transaction moves.
    static constexpr uint32_t release_double(uint32_t chep, bool credit) {
        const bool halted = Chepr::statrx.in(chep) == Stat::stall;
        const bool grant = halted ? (credit && (chep & Chepr::vtrx.mask) == 0u) : !conflict(chep);
        const uint32_t back = grant ? Stat::valid : Stat::nak;
        return same(chep) | (chep & Chepr::dtogrx.mask) |
               ((chep & Chepr::dtogtx.mask) ^ (grant ? Chepr::dtogtx.mask : 0u)) |
               (halted ? ((chep & Chepr::statrx.mask) ^ Chepr::statrx.of(back)) : 0u);
    }

    /// A double-buffered reception whose two halves of the choice agree:
    /// the block answers NAK until the driver moves SW_BUF (61.5.3).
    static constexpr bool conflict(uint32_t chep) {
        return ((chep & Chepr::dtogrx.mask) != 0u) == ((chep & Chepr::dtogtx.mask) != 0u);
    }
};

// ---- what a configuration asks of the block, judged at compile time ------------------
/// The verdict of usb_fit() on a configuration descriptor.
enum class UsbFit : uint8_t {
    ok,
    endpoint_zero,     ///< an endpoint descriptor names endpoint 0
    isochronous,       ///< an isochronous endpoint (not built)
    control,           ///< a control endpoint other than zero
    packet,            ///< a maximum packet of 0 or past 64
    mixed_types,       ///< the two directions of one number of different types (one register, one UTYPE)
    registers,         ///< more endpoint numbers than the seven registers past endpoint zero
    malformed,         ///< a descriptor whose length runs past the end
};

/// Walk the configuration's endpoint descriptors and say whether this
/// block can carry them: every number in 1..15 a register of its own
/// (both directions of one number share it), seven at most, bulk or
/// interrupt, packets of 64 bytes at most.
constexpr UsbFit usb_fit(std::span<const uint8_t> config) {
    const size_t N = config.size();
    uint16_t numbers = 0;
    uint8_t types[16]{};
    uint8_t seen[16]{};   // bit 0 OUT, bit 1 IN
    size_t at = 0;
    while (at < N) {
        const uint8_t len = config[at];
        if (len < 2u || at + len > N) {
            return UsbFit::malformed;
        }
        if (config[at + 1] == UsbDescriptorType::endpoint && len >= 7u) {
            const uint8_t address = config[at + 2];
            const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
            const uint8_t type = static_cast<uint8_t>(config[at + 3] & 0x03u);
            const uint16_t max = static_cast<uint16_t>(config[at + 4] | (config[at + 5] << 8));
            if (n == 0u) {
                return UsbFit::endpoint_zero;
            }
            if (type == static_cast<uint8_t>(UsbEndpointType::isochronous)) {
                return UsbFit::isochronous;
            }
            if (type == static_cast<uint8_t>(UsbEndpointType::control)) {
                return UsbFit::control;
            }
            if (max == 0u || max > usb_v4_packet) {
                return UsbFit::packet;
            }
            if (seen[n] != 0u && types[n] != type) {
                return UsbFit::mixed_types;
            }
            seen[n] = static_cast<uint8_t>(seen[n] | ((address & 0x80u) != 0u ? 2u : 1u));
            types[n] = type;
            numbers = static_cast<uint16_t>(numbers | (1u << n));
        }
        at += len;
    }
    uint8_t count = 0;
    for (uint8_t n = 1; n < 16u; ++n) {
        if ((numbers & (1u << n)) != 0u) {
            ++count;
        }
    }
    return count <= UsbV4Regs::endpoints - 1u ? UsbFit::ok : UsbFit::registers;
}


/// The block's two counters (Tally: 16 bits, one writer, the vector,
/// wrapping, never cleared): ISTR.ERR, a CRC, bit-stuff, framing or
/// time-out error the host retried, and ISTR.PMAOVR, the packet memory not
/// served in time, which the block answers by not handshaking so that the
/// host retries (61.6.2: no packet is lost, and it "must never occur
/// during normal operations").
struct UsbBlockTallies {
    Tally errors, overruns;
};

/**
 * The device controller (the file header), over a chip's table and the
 * source of its 48 MHz.
 */
template <UsbV4Chip C, typename C::Kernel kernel>
struct UsbV4 {
    UsbV4() = delete;

    using Regs = UsbV4Regs;
    using Chepr = Regs::Chepr;
    using Stat = Regs::Stat;
    using Type = Regs::Type;
    using Cntr = Regs::Cntr;
    using Istr = Regs::Istr;
    using Fnr = Regs::Fnr;
    using Daddr = Regs::Daddr;
    using Bcdr = Regs::Bcdr;
    using Chep = UsbV4Chep;
    using Interrupts = typename C::Interrupts;
    using Line = StLine<typename C::Chip, C::irq>;

    /// Two receptions armed on every bulk OUT, single- or double-buffered
    /// (the file header); one packet to send at a time; the address written
    /// after its status stage (61.5.2: the status travels at the old one);
    /// 100 ms of pull-up down between two attaches (docs/design/usb.md); the
    /// block kept clocked by `light` alone, Sleep, attached or suspended (the
    /// file header).
    static constexpr uint8_t out_slots = 2;
    /// The same on a number that carries an IN too: its register is then
    /// single-buffered, and the second credit stands as on every
    /// single-buffered OUT (the file header).
    static constexpr uint8_t out_slots_shared = 2;
    static constexpr uint8_t in_slots = 1;
    static constexpr bool address_before_status = false;
    static constexpr uint16_t min_detach_ms = 100;
    static constexpr SleepDepth attached_ceiling = SleepDepth::light;
    static constexpr SleepDepth suspended_ceiling = SleepDepth::light;
    static constexpr uint16_t max_packet = usb_v4_packet;
    static constexpr typename C::Irq irq_line = C::irq;

    [[gnu::always_inline]] static Regs::Block<typename C::Word>& regs() { return C::regs(); }

    /// Whether a configuration descriptor's endpoints fit the block
    /// (usb_fit()): every number in 1..15 a register of its own, both
    /// directions of one number sharing it, seven at most, bulk or
    /// interrupt, packets of 64 bytes at most. A compile-time verdict
    /// UsbControlPlane asserts.
    static constexpr bool fits(std::span<const uint8_t> configuration) {
        return usb_fit(configuration) == UsbFit::ok;
    }

    // ---- the dispatch's verbs ---------------------------------------------------------
    /**
     * Bring the block up: what the table powers (the transceivers' supply,
     * the 48 MHz, the stopwatch), the pads, the block's clock and a reset
     * pulse, then 61.5.2's sequence - PDWN cleared, the transceiver's start-up
     * waited, USBRST cleared, ISTR cleared - the descriptor table and
     * endpoint zero laid out, the interrupts enabled at the block and the
     * line taken. The pull-up stays down: the device raises it when it is
     * ready to answer.
     *
     * The device's dispatch calls it; the interrupt line is off for the whole
     * of it, another user's of a shared line too, and stands again at the
     * end. Checked at compile time: the block exists and is known, the
     * source can serve the block (the table's power_up()), the bus clock is
     * 12 MHz or more, the clock does not move. False when what the table
     * powers never came; the block is then left off, and what was turned on
     * for it is turned off again. The reset pulse drops a pull-up nothing
     * vouched for, so the instant is stamped then (the file header). The
     * block's two tallies are not touched: they count from the image's start.
     */
    template <Platform P, typename Clock>
    static bool init(Clock) {
        static_assert(Clock::is_static,
                      "brio Usb: a DynamicClock is refused - init() counts the packet memory's settling, the "
                      "transceiver's start-up and the drain of a transaction in core cycles of one rate; run the "
                      "device under a static Clock");
        static_assert(C::present, "brio Usb: this part has no such block, or its manual was not read");
        static_assert(C::template bus_hz<Clock> >= usb_v4_min_bus_hz,
                      "brio Usb: the block needs a bus clock of 12 MHz at least (RM0481 61.5.2's note, RM0444 37.5.2's)");
        const LineGuard line;
        if (!C::template power_up<kernel, Clock>()) {
            return false;
        }
        settle_cycles_ = cycles_of<Clock>(C::ctr_settle_ns);
        drain_cycles_ = cycles_of<Clock>(usb_v4_transaction_ns);

        C::pads(true);
        C::bus_clock(true);
        C::reset();   // BCDR at its reset value: the pull-up off, the line down
        stamp_drop_unless_safe<P>();

        // 61.5.2: out of reset CNTR holds USBRST and PDWN. The analog part
        // first, its start-up waited, then the core out of reset.
        regs().CNTR = Cntr::usbrst.mask;
        C::wait_since(C::mark(), cycles_of<Clock>(C::startup_ns));
        regs().CNTR = 0u;
        regs().ISTR = 0u;

        // The vector's words, the line off (the file header's hand-over).
        lay_out_endpoint_zero();
        regs().DADDR = Daddr::ef.mask;
        regs().CNTR = Cntr::ctrm.mask | Cntr::rst_dconm.mask | Cntr::suspm.mask | Cntr::wkupm.mask | Cntr::errm.mask |
                      Cntr::pmaovrm.mask;
        Line::take(held_);
        return true;
    }

    /// Give the block back: the line given up first, the pull-up down (the
    /// instant stamped unless it was down already), the block in power-down
    /// and reset with its clock closed, what the table powered given back by
    /// its own rule (power_down()), the pads released. The device's dispatch,
    /// for a block init() brought up.
    template <Platform P>
    static void release() {
        static_assert(C::present, "brio Usb: this part has no such block, or its manual was not read");
        const LineGuard line;
        Line::give(held_);
        regs().BCDR = regs().BCDR & ~Bcdr::dppu_dpd.mask;
        stamp_drop_unless_safe<P>();
        regs().CNTR = Cntr::reg.reset;
        C::bus_clock(false);
        C::power_down();
        C::pads(false);
    }

    /**
     * The line taken down at once, from whatever state the boot found the
     * block in: the block's bus clock opened, a reset pulse (BCDR to its
     * reset value: the pad lets go at once, the file header), the clock closed
     * again; the pads released; the instant stamped. The device's init(),
     * main context, before the kernel dispatches; an interrupt line a
     * previous program left enabled stays off after it. Nothing waits; always
     * true - the block is reset from the RCC, which needs no clock of the
     * block's own.
     */
    template <Platform P, typename Clock>
    static bool line_down(Clock) {
        static_assert(C::present, "brio Usb: this part has no such block, or its manual was not read");
        const LineGuard line;
        C::bus_clock(true);
        C::reset();
        C::bus_clock(false);
        C::pads(false);
        stamp_drop<P>();
        return true;
    }

    /// The embedded 1.5 kOhm pull-up on D+ (BCDR.DPPU, 61.6.6): what tells
    /// the host a full-speed device is there. One read-modify-write of BCDR,
    /// which the vector never writes, and the instant stamped - the pad
    /// follows the bit at once (the file header). The device's dispatch,
    /// inside a LineGuard.
    template <Platform P>
    static void connect(bool on) {
        static_assert(C::present, "brio Usb: this part has no such block, or its manual was not read");
        const uint32_t b = regs().BCDR;
        if (on) {
            (void)cold_line();   // read before it ends: the first call's reading is the boot's
            regs().BCDR = b | Bcdr::dppu_dpd.mask;
            raised_at_.store(P::now());
            line_safe_ = false;
            boot_line_ = BootLine::raised;
        } else {
            regs().BCDR = b & ~Bcdr::dppu_dpd.mask;
            stamp_drop<P>();
        }
    }

    /// The kernel tick at which the pull-up last left the wire, and last
    /// rose (the file header): one load each, main context.
    static uint32_t dropped_at() { return dropped_at_.load(); }
    static uint32_t raised_at() { return raised_at_.load(); }

    /// The interrupt line off for the scope, on again at its end if it was
    /// and a driver still holds it: the vector cannot run inside, every other
    /// interrupt can. Both edges are exact: the interrupt controller's
    /// disable() is complete before the scope's first instruction, and
    /// enable_now() has a vector the scope left pending run before the first
    /// instruction after it, unless interrupts are masked or another handler
    /// runs - code after the scope may read what that pass did.
    class LineGuard {
    public:
        LineGuard() : was_(Interrupts::enabled(C::irq)) { Interrupts::disable(C::irq); }
        ~LineGuard() {
            if (was_ && Line::users() != 0u) {
                Interrupts::enable_now(C::irq);
            }
        }
        LineGuard(const LineGuard&) = delete;
        LineGuard& operator=(const LineGuard&) = delete;

    private:
        bool was_;
    };

    /// The vector raised in software: the interrupt controller's set-pending
    /// register, one store, which touches nothing of the block. A pend while
    /// the line is off stands until it is on. Any main context.
    static void pend() { Interrupts::set_pending(C::irq); }

    /// The vector's hold on its line given up, from inside it (a fault; this
    /// block's verbs have no wait that could run out, so the report never
    /// carries one).
    static void quiet() { Line::give(held_); }

    /// Why the chip last reset (the table's).
    static BootCause boot_cause() { return C::boot_cause(); }

    /// The cold line (the file header): true while the pull-up has not
    /// risen since a cold boot that found the block's bus clock gated. Read
    /// at the first call - the device's init(), before anything brings the
    /// block up - and ended by connect(true). Main context; one load after
    /// the first call, which reads the reset record and the clock gate.
    static bool cold_line() {
        if (boot_line_ == BootLine::unread) {
            boot_line_ = cold(C::boot_cause()) && !C::bus_clock() ? BootLine::cold : BootLine::raised;
        }
        return boot_line_ == BootLine::cold;
    }

    // ---- the vector's verbs ------------------------------------------------------------
    /// Endpoint zero's offers and its stall taken back: the block did it
    /// itself, at the setup packet (both statuses to NAK, 61.5.2) or at the
    /// bus reset (every endpoint register disabled, then endpoint zero laid
    /// out again by take_events()). Nothing remains; the bytes of a
    /// reception already made are the driver's copy and stay.
    static void withdraw_control() {}

    /// Nothing to withdraw at a setup packet the vector has not taken: the
    /// block withdrew everything when it took it (the file header). False,
    /// always; the device's last look costs nothing on this controller.
    static bool withdraw_if_overtaken() { return false; }

    /// Both directions of endpoint zero stalled, inside the hand-over's
    /// window (the file header): `offered` when the stall stands,
    /// `overtaken` - nothing left stalled - when a setup packet stands
    /// unserved before the store or after it.
    static UsbSubmit stall_control() { return hand_over_control(stall_both); }

    static void set_address(uint8_t address) { regs().DADDR = Daddr::ef.mask | (address & Daddr::add.mask); }

    /**
     * Claim one direction of one endpoint number: a register (the one the
     * other direction holds, or the next free one), its type, its status
     * at NAK with the data toggle at DATA0 (USB 2.0 9.4.5) - armed by
     * submit_in or submit_out and not before. A bulk OUT with its number to
     * itself is double-buffered; the IN twin of a double-buffered OUT,
     * claimed after it, folds the two into one single-buffered register.
     *
     * False for endpoint zero, a number past 15, a control or isochronous
     * type, a packet of 0 or past 64, a direction already claimed, a type
     * unlike the other direction's, a fold over an OUT already armed, and
     * a claim past the seven registers; the device validates every
     * configuration with fits() first, so it never meets one.
     */
    static bool configure_endpoint(uint8_t address, UsbEndpointType type, uint16_t max) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        const bool in = (address & 0x80u) != 0u;
        if (n == 0u || max == 0u || max > max_packet || type == UsbEndpointType::control ||
            type == UsbEndpointType::isochronous) {
            return false;
        }
        settle();
        const uint32_t utype = type == UsbEndpointType::bulk ? Chepr::utype.of(Type::bulk) : Chepr::utype.of(Type::interrupt);
        uint8_t& mine = in ? in_reg_[n] : out_reg_[n];
        const uint8_t twin = in ? out_reg_[n] : in_reg_[n];
        if (mine != no_register) {
            return false;
        }
        if (twin != no_register) {
            const uint8_t r = twin;
            if ((regs().CHEPR[r] & Chepr::utype.mask) != utype) {
                return false;
            }
            if (double_out_[r]) {
                // THE FOLD. The OUT was laid out double-buffered when it
                // was claimed alone; its IN twin now needs buffer A, so the
                // OUT keeps B, single-buffered. Safe only while the OUT has
                // never been armed - a class claims every endpoint before it
                // arms any (util/usb/cdc_port.hpp's configure()).
                if (out_credits_[r] != 0u) {
                    return false;
                }
                double_out_[r] = false;
                bd_rx(r) = receiving(buffer_b(r));
                write(r, Chepr::utype.of(Type::bulk) | n, 0u);   // EPKIND cleared: one buffer per direction
            }
            if (in) {
                bd_tx(r) = buffer_a(r);
                set_tx(r, Stat::nak, true);
            } else {
                bd_rx(r) = receiving(buffer_b(r));
                set_rx(r, Stat::nak, true);
            }
            mine = r;
            return true;
        }
        uint8_t r = 1;
        while (r < UsbV4Regs::endpoints && ea_[r] != no_number) {
            ++r;
        }
        if (r == UsbV4Regs::endpoints) {
            return false;
        }
        ea_[r] = n;
        mine = r;
        out_credits_[r] = 0;
        out_len_[r] = 0;
        if (in) {
            bd_tx(r) = buffer_a(r);
            write(r, utype | n, 0u);
            set_tx(r, Stat::nak, true);
        } else if (type == UsbEndpointType::bulk) {
            // Double-buffered: both descriptor words receive (61.5.3),
            // DTOGRX and SW_BUF at 0 - a buffer conflict, so nothing is
            // taken until submit_out() grants the first packet.
            double_out_[r] = true;
            bd_tx(r) = receiving(buffer_a(r));
            bd_rx(r) = receiving(buffer_b(r));
            write(r, Chepr::utype.of(Type::bulk) | Chepr::epkind.mask | n, 0u);
            const uint32_t chep = regs().CHEPR[r];
            regs().CHEPR[r] = Chep::same(chep) | (chep & (Chepr::dtogrx.mask | Chepr::dtogtx.mask)) |
                             ((chep & Chepr::statrx.mask) ^ Chepr::statrx.of(Stat::nak));
        } else {
            bd_rx(r) = receiving(buffer_b(r));
            write(r, utype | n, 0u);
            set_rx(r, Stat::nak, true);
        }
        return true;
    }

    /**
     * Every endpoint but zero released - status disabled, toggles cleared,
     * any completion standing on them dropped - and the registers given
     * back: the device's answer to a bus reset and to a configuration the
     * host takes away or repeats.
     *
     * A TRANSFER IN FLIGHT. Each register is disabled first, its statuses
     * read back until they are (disable_register()). RM0481 does not say
     * what the block does with a transaction it took before that store and
     * ends after it: 61.5.2 asks that an enabled register be left alone
     * until the CTR of its transfer, and 61.6.7 says of host mode alone
     * that a transaction aborted by a disable is "regularly terminated on
     * the USB" with no VTRX. If the device-mode block completes it the
     * same way, it writes NAK and VTRX or VTTX and flips the toggle of a
     * register already disabled (61.5.2): with its EA and UTYPE cleared, a
     * second enabled register on endpoint zero's number, which 61.6.7
     * forbids; laid out again for the next configuration, the old
     * configuration's completion and toggle on the new endpoint. So a
     * register found enabled keeps its fields, the EA among them, and is
     * DRAINING until no transaction it took can still be under way - the
     * longest a full-speed transaction lasts from its token,
     * usb_v4_transaction_ns, after the disable - and only then is it
     * cleared: by the next configure_endpoint(), which waits out the rest
     * of that time first (settle()), or by the service of the late
     * completion itself, after which nothing of that register is in
     * flight. A bus reset ends every transaction and clears the register
     * file (61.5.2): nothing drains past one. A register found disabled is
     * cleared at once. The cost: when a configuration is replaced while its
     * endpoints are enabled - a repeated SET_CONFIGURATION, or one that
     * follows SET_CONFIGURATION(0) within 62 us - the vector waits up to
     * 62 us at the first claim, every other interrupt held off with it.
     */
    static void deconfigure_endpoints() {
        uint8_t found = 0;
        for (uint8_t r = 1; r < UsbV4Regs::endpoints; ++r) {
            if (disable_register(r)) {
                found = static_cast<uint8_t>(found | (1u << r));
            } else if ((draining_ & (1u << r)) == 0u) {
                clear_register(r);
            }
            forget(r);
        }
        if (found != 0u) {
            draining_ = static_cast<uint8_t>(draining_ | found);
            drain_from_ = C::mark();
        }
        for (uint8_t n = 1; n < 16u; ++n) {
            in_reg_[n] = no_register;
            out_reg_[n] = no_register;
            halted_in_[n] = Stat::nak;
        }
    }

    /**
     * The halt of one direction of a data endpoint (the device takes
     * endpoint zero's halt and does not act on it, so n is 1..15 here). The
     * halt keeps what was armed and the release - the host's
     * CLEAR_FEATURE(ENDPOINT_HALT) - offers it again with the data toggle at
     * DATA0, which USB 2.0 9.4.5 asks of every such clear, halted or not
     * (the host resets its own toggle with the same request). An IN keeps
     * the status it replaced; an OUT keeps its credits, and the release
     * grants the first of them unless a completion stands unserved, whose
     * service then grants it. What is submitted while the halt stands is
     * kept the same way, STALL staying in the register until the host
     * clears it.
     *
     * THE STATUS IS WRITTEN ONLY FROM A STATUS NO TRANSACTION MOVES. A store
     * inverts the status and toggle bits it carries (61.6.7), and the
     * hardware moves them between a read and the store by ending a
     * transaction: VALID to NAK and the data toggle flipped (61.5.2). STALL,
     * NAK and DISABLED it never moves on a data endpoint. So:
     *  - the halt's store, computed from VALID, can land on NAK and leave
     *    DISABLED; it is made twice, the second inverting nothing when the
     *    first landed and computed from STALL or DISABLED otherwise. On an IN
     *    a completion standing unserved behind them says that the packet the
     *    halt found armed has gone: NAK is what comes back;
     *  - the release, from STALL, brings the status back and the toggle to
     *    DATA0 in one exact store (Chep::release_tx(), Chep::release_rx(),
     *    Chep::release_double());
     *  - the release of a direction that is not halted - the host clears
     *    the halt of every endpoint it opens, halted or not - writes the
     *    toggle alone, the status's bits zero, so a transaction that ends
     *    between the read and the store keeps the NAK it left: neither the
     *    packet the host has just taken offered again nor VALID granted over
     *    a completion standing unserved. What remains there is the toggle's
     *    own race: a transaction ending in that window flips the toggle the
     *    store resets as it read it, and the endpoint's next packet carries
     *    the wrong one. Only a host that clears the halt of an endpoint while
     *    a transfer on it is under way reaches it; Linux's usb_clear_halt()
     *    asks that none be.
     *
     * A TRANSACTION IN FLIGHT ACROSS THE HALT. A transaction the block took
     * before the halt's store ends after it: the block then writes NAK over
     * STALL (61.5.2, the status set at a correct transfer). The halt is kept
     * in the driver too (the register's `ea_halt_in` and `ea_halt_out`
     * bits, beside its endpoint number in `ea_`), and the service of that
     * completion reports it - its packet went - and writes STALL again, from
     * the NAK no transaction moves; submits made meanwhile are held.
     *
     * A double-buffered OUT released with a completion standing unserved has
     * its DTOGRX brought to DATA0 all the same, and DTOGRX is what names the
     * filled buffer to the service: the release records that buffer first
     * (`standing_`), and the service reads it from there and grants the next
     * packet only after its copy, since with DTOGRX at DATA0 the hardware's
     * next buffer may be the one still holding the packet. The vector's.
     */
    static void stall(uint8_t address, bool on) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        const bool in = (address & 0x80u) != 0u;
        if (n == 0u) {
            return;   // endpoint zero's halt: taken and not acted on (util/usb/usb_device.hpp)
        }
        const uint8_t r = in ? in_reg_[n] : out_reg_[n];
        if (r == no_register) {
            return;
        }
        const uint32_t chep = regs().CHEPR[r];
        if (in) {
            const uint32_t now = Chepr::stattx.in(chep);
            if (on) {
                if (now != Stat::stall) {
                    halted_in_[n] = static_cast<uint8_t>(now);
                }
                ea_[r] = static_cast<uint8_t>(ea_[r] | ea_halt_in);
                set_tx(r, Stat::stall, false);
                set_tx(r, Stat::stall, false);
                if ((regs().CHEPR[r] & Chepr::vttx.mask) != 0u) {
                    halted_in_[n] = Stat::nak;
                }
                return;
            }
            regs().CHEPR[r] = Chep::release_tx(chep, halted_in_[n]);
            halted_in_[n] = Stat::nak;
            ea_[r] = static_cast<uint8_t>(ea_[r] & ~ea_halt_in);
            return;
        }
        if (on) {
            ea_[r] = static_cast<uint8_t>(ea_[r] | ea_halt_out);
            set_rx(r, Stat::stall, false);
            set_rx(r, Stat::stall, false);
            return;
        }
        ea_[r] = static_cast<uint8_t>(ea_[r] & ~ea_halt_out);
        if (!double_out_[r]) {
            regs().CHEPR[r] = Chep::release_rx(chep, out_credits_[r] != 0u);
            return;
        }
        // A completion standing unserved sits in the buffer DTOGRX names
        // now, recorded before the store moves DTOGRX (the comment above);
        // a second release over the same completion keeps the first record.
        // No transaction moves this register while it stands: a completion
        // leaves DTOGRX equal to SW_BUF, the buffer conflict that answers NAK
        // (61.5.3).
        if ((chep & Chepr::vtrx.mask) != 0u && standing_[r] == 0u) {
            standing_[r] = (chep & Chepr::dtogrx.mask) != 0u ? standing_a : standing_b;
        }
        regs().CHEPR[r] = Chep::release_double(chep, out_credits_[r] != 0u);
    }

    /// Whether a direction of an endpoint is halted: STALL in its register,
    /// or the halt the driver keeps while a transaction the block took
    /// before the halt's store has turned the status to NAK (stall()).
    static bool stalled(uint8_t address) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        const bool in = (address & 0x80u) != 0u;
        const uint8_t r = n == 0u ? uint8_t{0} : shared(in ? in_reg_[n] : out_reg_[n]);
        if (r == no_register) {
            return false;
        }
        if (n != 0u && (shared(ea_[r]) & (in ? ea_halt_in : ea_halt_out)) != 0u) {
            return true;
        }
        const uint32_t chep = regs().CHEPR[r];
        return in ? (Chepr::stattx.in(chep)) == Stat::stall
                  : ((chep & Chepr::statrx.mask) >> 12) == Stat::stall;
    }

    /// One packet into the endpoint's buffer A, its count into the
    /// descriptor, then STATTX to VALID - 61.5.2's order: offered. An empty
    /// span is the zero-length packet. On a halted data endpoint the packet
    /// is laid down and STATTX left at STALL, the release arming it: held.
    /// Refused for an endpoint not claimed or a packet past 64 bytes, which
    /// the stack never asks. On endpoint zero the copy and the count come
    /// first and the status inside the hand-over's window (the file header):
    /// `overtaken` when a setup packet stands unserved before the store or
    /// after it, nothing left offered.
    static UsbSubmit submit_in(uint8_t number, std::span<const uint8_t> data) {
        const uint8_t r = number == 0u ? uint8_t{0} : (number < 16u ? in_reg_[number] : no_register);
        if (r == no_register || data.size() > max_packet) {
            return UsbSubmit::refused;
        }
        const uint16_t a = buffer_a(r);
        pma_write(a, data.data(), static_cast<uint32_t>(data.size()));
        bd_tx(r) = a | (static_cast<uint32_t>(data.size()) << 16);
        if (r == 0u) {
            return hand_over_control(offer_tx);
        }
        // Only from NAK, which no transaction moves: the stack hands one IN
        // packet at a time (in_slots), so the last one's completion has set
        // NAK; a halt read in the register or kept by the driver holds it.
        const uint32_t chep = regs().CHEPR[r];
        if ((chep & Chepr::stattx.mask) == Chepr::stattx.of(Stat::stall) || (ea_[r] & ea_halt_in) != 0u) {
            halted_in_[number] = Stat::valid;
            return UsbSubmit::held;
        }
        regs().CHEPR[r] = with_tx(chep, Stat::valid);
        return UsbSubmit::offered;
    }

    /**
     * One reception armed: a credit, two at most on a data endpoint (the
     * file header). The first credit of an idle register is granted at once
     * - a single buffer's STATRX to VALID, a double buffer's SW_BUF toggled
     * to differ from DTOGRX with STATRX at VALID - and answered offered; a
     * credit that finds a packet armed, or a completion standing unserved
     * (VTRX), is recorded for the service to grant once it has copied that
     * packet, and answered offered too: the controller holds it for the
     * host. On a halted endpoint the credit is recorded and STATRX left at
     * STALL, the release granting it: held. Refused past the two credits,
     * which the class's count never asks, and for an endpoint not claimed.
     * Endpoint zero takes no credit: its one reception is armed inside the
     * hand-over's window (the file header), `overtaken` as submit_in()'s.
     */
    static UsbSubmit submit_out(uint8_t number, uint16_t max) {
        const uint8_t r = number == 0u ? uint8_t{0} : (number < 16u ? out_reg_[number] : no_register);
        if (r == no_register || max > max_packet) {
            return UsbSubmit::refused;
        }
        if (r == 0u) {
            return hand_over_control(offer_rx);
        }
        if (out_credits_[r] >= out_slots) {
            return UsbSubmit::refused;
        }
        out_credits_[r] = static_cast<uint8_t>(out_credits_[r] + 1u);
        const uint32_t chep = regs().CHEPR[r];
        if ((chep & Chepr::statrx.mask) == Chepr::statrx.of(Stat::stall) || (ea_[r] & ea_halt_out) != 0u) {
            return UsbSubmit::held;
        }
        // The first credit finds no grant standing: a single buffer at NAK, a
        // double buffer in its conflict - neither moved by any transaction.
        if (out_credits_[r] == 1u && (chep & Chepr::vtrx.mask) == 0u) {
            if (double_out_[r]) {
                grant(r, chep);
            } else {
                regs().CHEPR[r] = Chep::same(chep) |
                                 ((chep & Chepr::statrx.mask) ^ Chepr::statrx.of(Stat::valid));
            }
        }
        return UsbSubmit::offered;
    }

    /// What the last OUT packet on that endpoint carried: the driver's copy,
    /// valid until the next take_events() that reports a packet on that
    /// endpoint (the stack reads it in the same vector body that took the
    /// event).
    static std::span<const uint8_t> out_data(uint8_t number) {
        const uint8_t r = number == 0u ? uint8_t{0} : (number < 16u ? out_reg_[number] : no_register);
        if (r == no_register) {
            return {};
        }
        return {reinterpret_cast<const uint8_t*>(out_buf_[r]), out_len_[r]};
    }

    /// Bytes of a received packet copied on: out_data() lies in the
    /// driver's own buffer, in SRAM, which memcpy reads at any alignment.
    static void copy_out_data(uint8_t* to, const uint8_t* from, size_t n) { memcpy(to, from, n); }

    static UsbSetup setup() { return setup_; }

    /**
     * What happened since the last call, acknowledged: the completions
     * first (CTR, by the register IDN names, as long as one stands), then
     * the bus events. Called by the device's vector body (isr()) and from
     * nowhere else: at most 32 turns, nothing masked, an event still
     * standing after the last turn left in ISTR for the next entry. ONE
     * SERVICE PER REGISTER A CALL: the report carries one completion bit per
     * endpoint and direction and out_data() one copy per register, so a
     * second completion on a register already served in this call - a
     * double-buffered OUT granted at the first's service completes again a
     * packet's time later, some 50 us, which a long call at a low clock can
     * reach - ends the call with `more`, and the device takes it at once,
     * after it has read the first. Never in the report: the cable's supply
     * (no VBUS input, the file header), a packet lost after its handshake
     * (PMAOVR withholds the handshake, 61.6.2: counted in tallies(), the
     * host retries) and a fault (no verb here waits on the silicon).
     * Inlined into the device's pass, its one caller: the report is a
     * local of the pass, and service() - out of line - returns what it
     * adds as one value instead of filling the report through a
     * reference, so the report's address never escapes and its fields stay
     * in registers, never returned through memory or cleared by a call.
     * That is the report alone: a pass that serves completions calls no memset,
     * but the two rare moments that rewrite the driver's tables - a bus
     * reset's lay-out of endpoint zero and a configuration's
     * deconfigure_endpoints() - fill three 16-byte tables each with calls
     * to memset (the release listing), a few dozen cycles apiece.
     */
    [[gnu::always_inline]] static UsbReport take_events() {
        UsbReport ev{};
        uint64_t added = 0u;   // service()'s answers: the completions low, the setup packet high
        uint8_t served = 0;
        for (uint8_t turn = 0; turn < 32u; ++turn) {
            const uint32_t istr = regs().ISTR;
            if ((istr & Istr::ctr.mask) != 0u) {
                const uint8_t r = static_cast<uint8_t>(istr & Istr::idn.mask);
                if ((served & (1u << r)) != 0u) {
                    ev.raise(UsbEvent::more);
                    break;
                }
                served = static_cast<uint8_t>(served | (1u << r));
                added |= service(r);
                continue;
            }
            if ((istr & Istr::rst_dcon.mask) != 0u) {
                clear_istr(Istr::rst_dcon.mask);
                on_bus_reset();
                ev.raise(UsbEvent::reset);
                continue;
            }
            if ((istr & Istr::susp.mask) != 0u) {
                // 61.5.7's procedure: SUSPEN first, which also stops the
                // suspend detector raising SUSP again, then the flag.
                regs().CNTR = regs().CNTR | Cntr::suspen.mask;
                clear_istr(Istr::susp.mask);
                ev.raise(UsbEvent::suspend);
                continue;
            }
            if ((istr & Istr::wkup.mask) != 0u) {
                // The hardware clears SUSPEN with the flag's rise (61.6.1);
                // the resume procedure clears it again, harmlessly.
                regs().CNTR = regs().CNTR & ~Cntr::suspen.mask;
                clear_istr(Istr::wkup.mask);
                ev.raise(UsbEvent::resume);
                continue;
            }
            if ((istr & Istr::err.mask) != 0u) {
                clear_istr(Istr::err.mask);
                errors_.store(static_cast<uint16_t>(errors_.load() + 1u));
                continue;
            }
            if ((istr & Istr::pmaovr.mask) != 0u) {
                clear_istr(Istr::pmaovr.mask);
                overruns_.store(static_cast<uint16_t>(overruns_.load() + 1u));
                continue;
            }
            if ((istr & (Istr::sof.mask | Istr::esof.mask | Istr::l1req.mask)) != 0u) {
                // Masked; cleared so a stray one cannot hold the loop.
                clear_istr(istr & (Istr::sof.mask | Istr::esof.mask | Istr::l1req.mask));
                continue;
            }
            break;
        }
        ev.events = static_cast<uint8_t>(ev.events | static_cast<uint8_t>(added >> 32));
        ev.in_done = static_cast<uint16_t>(added);
        ev.out_done = static_cast<uint16_t>(added >> 16);
        return ev;
    }

    // ---- the bench verb --------------------------------------------------------------
    /// L2RES: the device's resume signalling, which a program drives for 1
    /// to 15 ms and then drops (61.6.1), only while suspended and only when
    /// the host enabled remote wake-up. A bench suite's verb, main context:
    /// CNTR is the vector's register, so the read-modify-write runs inside
    /// the LineGuard it takes. Every duty is the caller's: the timing; the
    /// configuration declaring the attribute (usb_configuration_head's
    /// remote_wakeup argument); and knowing that the host enabled it, which
    /// the device acknowledges without recording (docs/design/usb.md, "Not
    /// covered yet").
    static void remote_wakeup(bool on) {
        LineGuard line;
        const uint32_t c = regs().CNTR;
        regs().CNTR = on ? (c | Cntr::l2res.mask) : (c & ~Cntr::l2res.mask);
    }

    // ---- readbacks, main context -------------------------------------------------------
    static uint16_t frame() { return static_cast<uint16_t>(regs().FNR & Fnr::fn.mask); }
    /// FNR.LCK: two consecutive SOFs seen since the last reset or resume.
    static bool locked() { return (regs().FNR & Fnr::lck.mask) != 0u; }
    /// [RXDP, RXDM] as two bits (table 691): 0b10 the idle J state.
    static uint8_t line_state() {
        const uint32_t f = regs().FNR;
        return static_cast<uint8_t>(((f & Fnr::rxdp.mask) != 0u ? 2u : 0u) | ((f & Fnr::rxdm.mask) != 0u ? 1u : 0u));
    }
    static uint8_t address() { return static_cast<uint8_t>(regs().DADDR & Daddr::add.mask); }
    /// BCDR.DPPU: the pull-up's bit, which the pad follows (the file header).
    static bool pulled_up() { return (regs().BCDR & Bcdr::dppu_dpd.mask) != 0u; }
    static bool suspended() { return (regs().CNTR & Cntr::suspen.mask) != 0u; }
    static bool suspend_effective() { return (regs().CNTR & Cntr::susprdy.mask) != 0u; }
    /// Whether the block's bus clock is open (the table's gate): its
    /// registers read as the block's only while it is.
    static bool clocked() { return C::bus_clock(); }
    /// The register an endpoint direction holds (0xFF none), and whether it
    /// is a double-buffered OUT. The tables these readbacks and stalled()
    /// look at are rewritten by the vector at every configuration and bus
    /// reset, so each read is a load (shared()); the vector's own walks
    /// read them plain.
    static uint8_t register_of(uint8_t address) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        if (n == 0u) {
            return 0;
        }
        return shared((address & 0x80u) != 0u ? in_reg_[n] : out_reg_[n]);
    }
    static bool double_buffered(uint8_t address) {
        const uint8_t r = register_of(address);
        return r != no_register && (address & 0x80u) == 0u && shared(double_out_[r]);
    }
    static uint8_t registers_used() {
        uint8_t k = 1;
        for (uint8_t r = 1; r < UsbV4Regs::endpoints; ++r) {
            if (shared(ea_[r]) != no_number) {
                ++k;
            }
        }
        return k;
    }
    /// The credits a class holds on an OUT endpoint: the submit_out() calls
    /// not yet answered with a completion, granted or recorded.
    static uint8_t out_armed(uint8_t number) {
        const uint8_t r =
            number < 16u ? (number == 0u ? uint8_t{0} : shared(out_reg_[number])) : no_register;
        if (r == no_register) {
            return 0;
        }
        if (r == 0u) {
            return ((regs().CHEPR[0] & Chepr::statrx.mask) >> 12) == Stat::valid ? 1u : 0u;
        }
        return shared(out_credits_[r]);
    }
    static uint32_t chep(uint8_t r) { return regs().CHEPR[r & 7u]; }
    /// The block's two counters, one load each (UsbBlockTallies).
    static UsbBlockTallies tallies() { return UsbBlockTallies{Tally{errors_.load()}, Tally{overruns_.load()}}; }
    /// The packet memory's settling in core cycles, once init() has run.
    static uint32_t settle_cycles() { return settle_cycles_; }
    /// The drain in cycles (usb_v4_transaction_ns at the clock type's
    /// rate): what a claim after a deconfiguration with enabled registers
    /// waits out at most (deconfigure_endpoints()).
    static uint32_t drain_cycles() { return drain_cycles_; }

    // ---- the two copies of a packet, public for the suite that times them --------------
    /// submit_in()'s copy: `n` bytes, 64 at most, into the packet memory at
    /// `offset`, a word's. That memory takes 32-bit accesses only (61.7):
    /// four bytes a store, the tail's high bytes sent as nothing - COUNT_TX,
    /// not the buffer, is the packet's length. The loop walks the two
    /// pointers, compares one of them with the end and tests at the bottom: a
    /// load, a store, a compare and one taken branch a word, where a byte
    /// counter tested at the top compiles to twice as many. A core that
    /// loads words from their own addresses alone takes that loop for an
    /// aligned source and puts four byte loads in it for any other.
    static void pma_write(uint16_t offset, const uint8_t* src, uint32_t n) {
        Word* to = pma(offset);
        const uint8_t* const whole = src + (n & ~3u);
        if (C::unaligned_loads || (reinterpret_cast<uintptr_t>(src) & 3u) == 0u) {
            if (src != whole) {
                do {
                    *to = load_word(src);
                    ++to;
                    src += 4;
                } while (src != whole);
            }
        } else {
            while (src != whole) {
                *to = src[0] | (static_cast<uint32_t>(src[1]) << 8) | (static_cast<uint32_t>(src[2]) << 16) |
                      (static_cast<uint32_t>(src[3]) << 24);
                ++to;
                src += 4;
            }
        }
        uint32_t left = n & 3u;
        if (left != 0u) {
            uint32_t w = 0;
            do {
                --left;
                w = (w << 8) | whole[left];
            } while (left != 0u);
            *to = w;
        }
    }
    /// The reception's copy, take_events()'s: a whole number of words out of
    /// the packet memory into the driver's word-aligned buffer. The bytes
    /// past `n` in the last word are the buffer's leftovers and lie past
    /// out_data()'s length.
    static void pma_read(uint16_t offset, uint32_t* dst, uint32_t n) {
        const Word* from = pma(offset);
        const uint32_t* const end = dst + (n + 3u) / 4u;
        if (dst != end) {
            do {
                *dst = *from;
                ++from;
                ++dst;
            } while (dst != end);
        }
    }

private:
    static constexpr uint8_t no_register = 0xFFu;
    /// ea_[r]: the endpoint number the register answers in the low four
    /// bits, the halts the vector set on its two directions above them
    /// (stall()), kept across a completion that turns a halt's STALL to NAK;
    /// `no_number` a register no claim holds - free, or draining
    /// (deconfigure_endpoints()). One byte, so the service of a completion
    /// learns the number, the halts and whether the register is claimed
    /// from the one load it makes anyway.
    static constexpr uint8_t ea_number = 0x0Fu;
    static constexpr uint8_t ea_halt_in = 0x10u;
    static constexpr uint8_t ea_halt_out = 0x20u;
    static constexpr uint8_t no_number = 0xFFu;

    using Word = typename C::Word;

    // ----- the packet memory, laid out once (61.5.2, 61.7) -----------------
    /// Buffer A of register r: its transmit buffer, or the first of a double
    /// buffer; B, 64 bytes on, its receive buffer or the second.
    static constexpr uint16_t buffer_a(uint8_t r) {
        return static_cast<uint16_t>(Regs::pma_table_bytes + 2u * max_packet * r);
    }
    static constexpr uint16_t buffer_b(uint8_t r) { return static_cast<uint16_t>(buffer_a(r) + max_packet); }
    static_assert(2u * max_packet * Regs::endpoints + Regs::pma_table_bytes <= Regs::pma_bytes,
                  "every register's two 64-byte buffers fit the packet memory above the descriptor table");
    /// A receive descriptor: a buffer of 64 bytes at `offset`.
    static constexpr uint32_t receiving(uint16_t offset) { return Regs::RxBd::room(max_packet) | offset; }

    static Word* pma(uint16_t offset) { return &C::pma().word[offset / 4u]; }
    /// Register r's two descriptor words: the transmit one, or a double
    /// buffer's first; the receive one, or a double buffer's second.
    static Word& bd_tx(uint8_t r) { return C::pma().word[2u * r]; }
    static Word& bd_rx(uint8_t r) { return C::pma().word[2u * r + 1u]; }

    /// Four bytes as one word: from any address where the core can, else
    /// from a multiple of four, which the caller has made sure of.
    [[gnu::always_inline]] static uint32_t load_word(const uint8_t* src) {
        uint32_t w;
        if constexpr (C::unaligned_loads) {
            memcpy(&w, src, 4);
        } else {
            memcpy(&w, __builtin_assume_aligned(src, 4), 4);
        }
        return w;
    }

    /// `ns` in cycles of the clock type, rounded up.
    template <typename Clock>
    static constexpr uint32_t cycles_of(uint32_t ns) {
        return static_cast<uint32_t>((uint64_t{Clock::hz} * ns + 999'999'999u) / 1'000'000'000u);
    }

    /// A plain store of the fields that are ordinary bits, every toggle
    /// left and every flag left - and the toggles reset as asked: `clear`
    /// holds the toggle bits to bring to zero (written as they read).
    static void write(uint8_t r, uint32_t fields, uint32_t clear) {
        const uint32_t chep = regs().CHEPR[r];
        regs().CHEPR[r] = (chep & Chep::host_fields) | fields | Chepr::cleared_by_zero | (chep & clear);
    }

    /// What a store into CHEPnR must carry to bring STATTX from what `chep`
    /// read to `stat`, everything else as it is.
    static uint32_t with_tx(uint32_t chep, uint32_t stat) {
        return Chep::same(chep) | ((chep & Chepr::stattx.mask) ^ Chepr::stattx.of(stat));
    }
    /// STATTX to `stat`, and DTOGTX to DATA0 with `data0`, in one store.
    static void set_tx(uint8_t r, uint32_t stat, bool data0) {
        const uint32_t chep = regs().CHEPR[r];
        regs().CHEPR[r] = with_tx(chep, stat) | (data0 ? (chep & Chepr::dtogtx.mask) : 0u);
    }
    /// STATRX to `stat`, and DTOGRX to DATA0 with `data0`, in one store.
    static void set_rx(uint8_t r, uint32_t stat, bool data0) {
        const uint32_t chep = regs().CHEPR[r];
        regs().CHEPR[r] = Chep::same(chep) | ((chep & Chepr::statrx.mask) ^ Chepr::statrx.of(stat)) |
                         (data0 ? (chep & Chepr::dtogrx.mask) : 0u);
    }

    /// A double-buffered OUT granted one packet: SW_BUF toggled where it
    /// equals DTOGRX (the conflict a completion leaves), STATRX to VALID
    /// where it is not (the first transaction after DBL_BUF ends at NAK as
    /// a single buffer's would, 61.5.3) - one store.
    static void grant(uint8_t r, uint32_t chep) {
        const bool conflict = ((chep & Chepr::dtogrx.mask) != 0u) == ((chep & Chepr::dtogtx.mask) != 0u);
        regs().CHEPR[r] = Chep::same(chep) | (conflict ? Chepr::dtogtx.mask : 0u) |
                         ((chep & Chepr::statrx.mask) ^ Chepr::statrx.of(Stat::valid));
    }

    /// Flags cleared by a 0 and every other left by a 1; the reserved bits
    /// at 0, their reset value.
    static void clear_istr(uint32_t flags) { regs().ISTR = Istr::cleared_by_zero & ~flags; }

    // ----- endpoint zero's window, from SRAM (the file header) -------------
    // The three hand-overs share one body, `what` choosing the store, which
    // the table runs from SRAM: the time from its first read of CHEP0R to its
    // corrective store is its own instructions and the register accesses,
    // never a flash fetch.

    /// What a hand-over stores into CHEP0R.
    enum class Handover : uint8_t { offer_tx, offer_rx, stall_both };
    static constexpr Handover offer_tx = Handover::offer_tx;
    static constexpr Handover offer_rx = Handover::offer_rx;
    static constexpr Handover stall_both = Handover::stall_both;

    /// A setup packet stands unserved on endpoint zero: VTRX with SETUP
    /// (SETUP is frozen while VTRX stands, 61.6.7).
    static constexpr uint32_t setup_standing = Chepr::vtrx.mask | Chepr::setup.mask;

    /// Endpoint zero's hand-over: CHEP0R read, `overtaken` if a setup packet
    /// stands unserved; the store that brings STATTX to VALID, STATRX to
    /// VALID, or both to STALL, computed from that read; CHEP0R read again,
    /// and when a setup packet stands now, both statuses brought back to NAK
    /// from that second read - which no other setup packet can race, the
    /// block refusing one while this VTRX stands (61.5.2) - and `overtaken`.
    struct HandOver {
        [[gnu::always_inline]] static UsbSubmit run(uint8_t what) { return hand_over_body(static_cast<Handover>(what)); }
    };
    static UsbSubmit hand_over_control(Handover what) {
        return C::template from_ram<HandOver>(static_cast<uint8_t>(what));
    }
    [[gnu::always_inline]] static UsbSubmit hand_over_body(Handover what) {
        Word& chep0 = regs().CHEPR[0];
        const uint32_t first = chep0;
        if ((first & setup_standing) == setup_standing) {
            return UsbSubmit::overtaken;
        }
        const uint32_t base = Chep::same(first);
        const uint32_t tx = (first & Chepr::stattx.mask) ^ Chepr::stattx.of(Stat::stall);
        const uint32_t rx = (first & Chepr::statrx.mask) ^ Chepr::statrx.of(Stat::stall);
        chep0 = what == Handover::offer_tx   ? base | ((first & Chepr::stattx.mask) ^ Chepr::stattx.of(Stat::valid))
                : what == Handover::offer_rx ? base | ((first & Chepr::statrx.mask) ^ Chepr::statrx.of(Stat::valid))
                                             : base | tx | rx;
        const uint32_t second = chep0;
        if ((second & setup_standing) == setup_standing) {
            chep0 = Chep::same(second) | ((second & Chepr::stattx.mask) ^ Chepr::stattx.of(Stat::nak)) |
                    ((second & Chepr::statrx.mask) ^ Chepr::statrx.of(Stat::nak));
            return UsbSubmit::overtaken;
        }
        return UsbSubmit::offered;
    }

    /// Endpoint zero, which init() lays out and a bus reset lays out again:
    /// control, transmit in A at NAK, receive in B at VALID; the stale
    /// completions of every register dropped. The reception stands VALID
    /// for no request: the block takes a setup packet at any status
    /// (61.5.2), and an OUT the host sends before a setup is reported and
    /// dropped by the device's machine at rest. Both moments end every
    /// transaction - a block just out of reset, a bus reset (61.5.2) - so
    /// every register is freed at once and nothing is left draining.
    static void lay_out_endpoint_zero() {
        for (uint8_t r = 1; r < UsbV4Regs::endpoints; ++r) {
            forget(r);
        }
        for (uint8_t n = 0; n < 16u; ++n) {
            in_reg_[n] = no_register;
            out_reg_[n] = no_register;
            halted_in_[n] = Stat::nak;
        }
        draining_ = 0;
        ea_[0] = 0;
        out_len_[0] = 0;
        bd_tx(0) = buffer_a(0);
        bd_rx(0) = receiving(buffer_b(0));
        for (uint8_t r = 0; r < UsbV4Regs::endpoints; ++r) {
            free_register(r);
        }
        // Endpoint zero from DISABLED, which nothing moves: one store.
        const uint32_t chep = regs().CHEPR[0];
        regs().CHEPR[0] = Chepr::utype.of(Type::control) | Chepr::cleared_by_zero | ((chep & Chepr::stattx.mask) ^ Chepr::stattx.of(Stat::nak)) |
                         ((chep & Chepr::statrx.mask) ^ Chepr::statrx.of(Stat::valid));
    }

    static void forget(uint8_t r) {
        ea_[r] = no_number;
        double_out_[r] = false;
        out_credits_[r] = 0;
        out_len_[r] = 0;
        standing_[r] = 0;
    }

    /**
     * Register r's statuses brought to DISABLED and read back until they
     * are, every other field left as it is; true when either was enabled.
     *
     * Why a loop. A store inverts the status bits it has read (61.6.7), and
     * the hardware moves them between a read and a store only by ending a
     * transaction: VALID to NAK at a completion, or both of a control
     * register's statuses to NAK at a setup packet (61.5.2). A pass's store
     * computed from VALID that lands on NAK leaves STALL; the next pass
     * reads that and inverts it. STALL and NAK no transaction on a data
     * endpoint moves, a register takes one transaction at a time, and a
     * control register takes no second setup packet while the first one's
     * VTRX stands, so the status moves at most once under the loop and the
     * third pass reads DISABLED. The STALL of that one case stands from a
     * pass's store to the next one's, a few register accesses, against the
     * host's next token on that endpoint after the completion that made it,
     * an inter-packet gap and a token later (usb_host_gap_ns) - the kind of
     * window endpoint zero's hand-over has (the file header).
     */
    static bool disable_register(uint8_t r) {
        bool found = false;
        for (uint8_t pass = 0; pass < 3u; ++pass) {
            const uint32_t c = regs().CHEPR[r];
            const uint32_t stat = c & (Chepr::statrx.mask | Chepr::stattx.mask);
            if (stat == 0u) {
                break;
            }
            found = true;
            regs().CHEPR[r] = Chep::same(c) | stat;
        }
        return found;
    }

    /// Register r's data toggles, completion flags and plain fields (EA,
    /// UTYPE, EP_KIND) cleared: one store from one read, for a register
    /// disabled with no transaction of it in flight (deconfigure_endpoints()),
    /// whose fields nothing then moves.
    static void clear_register(uint8_t r) {
        const uint32_t c = regs().CHEPR[r];
        regs().CHEPR[r] = Chep::host_flags | (c & (Chepr::dtogrx.mask | Chepr::dtogtx.mask));
    }

    /// Register r given back where no transaction of it can be in flight:
    /// disabled, then cleared.
    static void free_register(uint8_t r) {
        (void)disable_register(r);
        clear_register(r);
    }

    /// The draining registers (deconfigure_endpoints()) laid to rest once
    /// none of them can have a transaction under way: the rest of
    /// usb_v4_transaction_ns since they were disabled waited out on the
    /// cycle counter, then each freed - a late completion's NAK disabled,
    /// its flags and toggle cleared with the fields. configure_endpoint()'s
    /// first step; one load and a branch when nothing drains. The counter
    /// wraps in 17 s at 250 MHz: a claim that late may wait the 62 us again,
    /// never less than it must.
    static void settle() {
        if (draining_ == 0u) {
            return;
        }
        C::wait_since(drain_from_, drain_cycles_);
        for (uint8_t r = 1; r < UsbV4Regs::endpoints; ++r) {
            if ((draining_ & (1u << r)) != 0u) {
                free_register(r);
            }
        }
        draining_ = 0;
    }

    /// A bus reset (61.5.2): the hardware has disabled every endpoint
    /// register (VTRX and VTTX aside) and the address; endpoint zero is laid
    /// out again at address zero within the 10 ms the chapter allows. A
    /// reset also ends a suspend.
    static void on_bus_reset() {
        regs().CNTR = regs().CNTR & ~(Cntr::suspen.mask | Cntr::l2res.mask);
        lay_out_endpoint_zero();
        regs().DADDR = Daddr::ef.mask;
    }

    /// One register's completions: the reception first, so a SETUP that
    /// arrives while an IN completes is seen. What it adds to the report
    /// comes back as one value, never through a reference, so the report
    /// stays a local of the pass whose address never escapes: the
    /// completions in the low word (served_in(n), served_out(n)), a setup
    /// packet as UsbEvent::setup in the high word.
    static uint64_t service(uint8_t r) {
        if (r >= UsbV4Regs::endpoints) {
            return 0u;
        }
        const uint8_t ea = ea_[r];   // endpoint zero's register is always claimed: ea_[0] is 0
        if (ea == no_number) {
            // A completion on a register no claim holds: a transaction the
            // block took before deconfigure_endpoints() disabled it, ended
            // now. Nothing of that register is in flight any more: freed,
            // the completion dropped, the drain over for it.
            free_register(r);
            draining_ = static_cast<uint8_t>(draining_ & ~(1u << r));
            return 0u;
        }
        uint64_t added = 0u;
        const uint32_t t0 = C::mark();
        const uint32_t chep = regs().CHEPR[r];
        const uint8_t n = static_cast<uint8_t>(ea & ea_number);
        if ((chep & Chepr::vtrx.mask) != 0u) {
            uint16_t buffer;
            uint32_t count_word;
            bool regrant = false;   // a single buffer re-armed after its copy
            if (r != 0u && out_credits_[r] != 0u) {
                out_credits_[r] = static_cast<uint8_t>(out_credits_[r] - 1u);
            }
            // A halted endpoint stays halted: STALL read, or the halt kept by
            // the driver when this completion's transaction was taken before
            // the halt's store and has written NAK over it (stall()).
            const bool kept = (ea & ea_halt_out) != 0u;
            const bool halted = kept || (chep & Chepr::statrx.mask) == Chepr::statrx.of(Stat::stall);
            bool late_grant = false;   // a double buffer granted after its copy (a released halt's standing packet)
            if (double_out_[r] && standing_[r] != 0u) {
                // A completion a halt's release found standing (stall()): its
                // buffer as recorded there, VTRX cleared alone, the grant
                // after the copy - DTOGRX at DATA0 may name that very buffer
                // as the hardware's next.
                const bool in_a = standing_[r] == standing_a;
                standing_[r] = 0u;
                regs().CHEPR[r] = Chep::same(chep) & ~Chepr::vtrx.mask;
                buffer = in_a ? buffer_a(r) : buffer_b(r);
                C::wait_since(t0, settle_cycles_);
                count_word = in_a ? bd_tx(r) : bd_rx(r);
                late_grant = out_credits_[r] != 0u && !halted;
            } else if (double_out_[r]) {
                // ONE STORE: VTRX cleared, and - when the class holds a
                // credit beyond this packet - the next packet granted, before
                // the wait and the copy (the file header). The filled buffer
                // is the one DTOGRX no longer points at: A (the descriptor's
                // first word, USB_CHEP_TXRXBD) when DTOGRX now reads 1, so
                // DTOGRX = 0 during the reception means the first word. RM0481
                // table 687's receive rows, read by their descriptor names,
                // say the opposite (DTOG 0 with the peripheral on
                // USB_CHEP_RXTXBD, the second word), though the same rows'
                // parenthesized labels name ADDR_RX/COUNT_RX in both columns;
                // ST's HAL reads the first word when DTOG_RX reads 1
                // (HAL_PCD_EP_DB_Receive, v1.7.0, through
                // USB_DRD_GET_CHEP_DBUF0_CNT = the TX count word). The
                // silicon decides for the HAL's reading: every byte-exact
                // echo through this endpoint, in chunks of 1 to 300 bytes,
                // would come back a packet late with the wrong counts if the
                // other word were the filled one (docs/st/usb_v4.md).
                const bool conflict = ((chep & Chepr::dtogrx.mask) != 0u) == ((chep & Chepr::dtogtx.mask) != 0u);
                uint32_t w = Chep::same(chep) & ~Chepr::vtrx.mask;
                if (out_credits_[r] != 0u && !halted) {
                    w |= (conflict ? Chepr::dtogtx.mask : 0u) | ((chep & Chepr::statrx.mask) ^ Chepr::statrx.of(Stat::valid));
                }
                regs().CHEPR[r] = w;
                const bool in_a = (chep & Chepr::dtogrx.mask) != 0u;
                buffer = in_a ? buffer_a(r) : buffer_b(r);
                C::wait_since(t0, settle_cycles_);
                count_word = in_a ? bd_tx(r) : bd_rx(r);
            } else {
                regs().CHEPR[r] = Chep::same(chep) & ~Chepr::vtrx.mask;
                buffer = buffer_b(r);
                C::wait_since(t0, settle_cycles_);
                count_word = bd_rx(r);
                regrant = r != 0u && out_credits_[r] != 0u && !halted;
            }
            uint32_t count = (count_word >> 16) & 0x3FFu;
            if (count > max_packet) {
                count = max_packet;
            }
            pma_read(buffer, out_buf_[r], count);
            out_len_[r] = static_cast<uint8_t>(count);
            if (regrant) {
                // The packet is in the driver's copy: the credit recorded
                // behind it granted (61.5.2's order, the file header). From
                // NAK, which no transaction moves: one store is exact.
                set_rx(r, Stat::valid, false);
            }
            if (late_grant) {
                // In a buffer conflict at NAK, which no transaction moves.
                grant(r, regs().CHEPR[r]);
            }
            if (kept) {
                // The halt written again over the completion's NAK - or a
                // double buffer's conflict, which no transaction moves either.
                const uint32_t c = regs().CHEPR[r];
                if ((c & Chepr::statrx.mask) != Chepr::statrx.of(Stat::stall)) {
                    regs().CHEPR[r] = Chep::same(c) | ((c & Chepr::statrx.mask) ^ Chepr::statrx.of(Stat::stall));
                }
            }
            if (r == 0u && (chep & Chepr::setup.mask) != 0u) {
                // SETUP stays frozen while VTRX stands (61.6.7): read from
                // the value taken before the clear.
                if (count == 8u) {
                    setup_ = parse_setup(reinterpret_cast<const uint8_t*>(out_buf_[0]));
                    added |= uint64_t{static_cast<uint8_t>(UsbEvent::setup)} << 32;
                } else {
                    // No host sends one: both directions stalled until the
                    // next setup packet, which clears them (61.5.2). VTRX was
                    // cleared above, so a newer setup packet may land before
                    // the store: the hand-over's window takes care of it.
                    (void)hand_over_control(stall_both);
                }
            } else {
                added |= served_out(n);
            }
        }
        if ((chep & Chepr::vttx.mask) != 0u) {
            regs().CHEPR[r] = Chep::same(regs().CHEPR[r]) & ~Chepr::vttx.mask;
            if ((ea & ea_halt_in) != 0u) {
                // A packet the block took before the halt's store, gone: the
                // halt comes back with NAK behind it, from the completion's
                // NAK, which no transaction moves (stall()).
                const uint32_t c = regs().CHEPR[r];
                if ((c & Chepr::stattx.mask) != Chepr::stattx.of(Stat::stall)) {
                    halted_in_[n] = Stat::nak;
                    regs().CHEPR[r] = with_tx(c, Stat::stall);
                }
            }
            added |= served_in(n);
        }
        return added;
    }
    static constexpr uint64_t served_in(uint8_t n) { return uint64_t{1} << n; }
    static constexpr uint64_t served_out(uint8_t n) { return uint64_t{1} << (16u + n); }

    static UsbSetup parse_setup(const uint8_t* b) {
        return {b[0], b[1], static_cast<uint16_t>(b[2] | (static_cast<uint16_t>(b[3]) << 8)),
                static_cast<uint16_t>(b[4] | (static_cast<uint16_t>(b[5]) << 8)),
                static_cast<uint16_t>(b[6] | (static_cast<uint16_t>(b[7]) << 8))};
    }

    /// One entry of a table the vector writes, read with a real load.
    template <typename T>
    static T shared(const T& entry) {
        return *static_cast<const volatile T*>(&entry);
    }

    /// The drop instant (the file header), in P's ticks.
    template <Platform P>
    static void stamp_drop() {
        dropped_at_.store(P::now());
        line_safe_ = true;
    }
    template <Platform P>
    static void stamp_drop_unless_safe() {
        if (!line_safe_) {
            stamp_drop<P>();
        }
    }

    // the vector's tables (a configuration, a bus reset; init() with the
    // line disabled), read plain by the vector and through shared() by the
    // readbacks
    static inline uint8_t ea_[UsbV4Regs::endpoints]{0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    static inline uint8_t in_reg_[16]{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                      0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    static inline uint8_t out_reg_[16]{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                       0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    static inline bool double_out_[UsbV4Regs::endpoints]{};
    static inline uint8_t out_credits_[UsbV4Regs::endpoints]{};
    static_assert(Stat::nak == 2u);
    static inline uint8_t halted_in_[16]{2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};
    static inline uint8_t out_len_[UsbV4Regs::endpoints]{};
    // a double-buffered OUT's completion a halt's release found standing:
    // which buffer holds it (stall(), service())
    static constexpr uint8_t standing_a = 1u;
    static constexpr uint8_t standing_b = 2u;
    static inline uint8_t standing_[UsbV4Regs::endpoints]{};
    // the registers disabled while a transaction of theirs may be under way,
    // and the cycle counter's reading when the last of them was
    // (deconfigure_endpoints(), settle())
    static inline uint8_t draining_ = 0;
    static inline uint32_t drain_from_ = 0;
    static inline uint32_t out_buf_[UsbV4Regs::endpoints][usb_v4_packet / 4u]{};
    static inline UsbSetup setup_{};
    // init()'s, with the line disabled; read by the vector
    static inline uint32_t settle_cycles_ = 0;
    static inline uint32_t drain_cycles_ = 0;
    template <typename T, By by>
    using Shared = SharedWord<T, by, 4>;
    // the vector's counters (tallies())
    static inline Shared<uint16_t, By::isr> errors_{0};
    static inline Shared<uint16_t, By::isr> overruns_{0};
    // the drop instant and the raise, in the device's kernel ticks: the
    // dispatch's (and the device's init()), read by any main context
    static inline Shared<uint32_t, By::main> dropped_at_{0};
    static inline Shared<uint32_t, By::main> raised_at_{0};
    // main context alone (the lifecycle verbs): the pull-up is known off the
    // pad since the last stamp; false at boot, which cannot vouch for it
    static inline bool line_safe_ = false;
    // main context alone: this driver's hold on the interrupt line
    static inline bool held_ = false;
    // main context alone: the cold line (the file header), read at the first
    // cold_line(), ended by connect(true)
    enum class BootLine : uint8_t { unread, cold, raised };
    static inline BootLine boot_line_ = BootLine::unread;
};

} // namespace brio
