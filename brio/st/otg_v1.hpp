/*
 * otg_v1.hpp
 *
 * ST's USB OTG core, version 1, in device mode at full speed: the OTG_FS and
 * the OTG_HS on its embedded full-speed PHY, one core in two sizes and two
 * revisions, and one driver over a chip's table (OtgV1Chip, below). It is
 * the endpoint controller the active-object device of
 * util/usb/usb_device.hpp runs on: `OtgV1<Chip>` realizes the
 * `UsbEndpointController` contract at the packet, so the device
 * (`UsbControlPlane`) answers a host's enumeration over it and
 * util/usb/cdc_port.hpp's `UsbCdcPort` makes the chip a serial port on its
 * own connector. It is a monostate (a type with only static members, used
 * without an object). Nothing above the packet is this file's.
 *
 * The manual is ST's reference manual, in three chapters for the first
 * revision (RM0383 ch. 22, RM0090 ch. 34 and 35) and two for the newer
 * (RM0390 ch. 31, RM0386 ch. 35); a section number alone is RM0383's. The
 * registers are described in brio/st/regs/otg_v1.hpp and otg_v1_f446.hpp,
 * which say what the two revisions and the two sizes differ in.
 *
 * A program does not drive it: it includes its family's header, which gives
 * the driver its public name (brio/stm32f4/usb.hpp: `UsbFs`, `UsbHs`), names
 * it under the device and a class, lists the device first in its kernel,
 * asks the device for the bus with an event and binds the vector. The
 * smallest use, a CDC ACM port (docs/st/otg_v1.md writes out the
 * descriptors and the complete program):
 *
 *     using Port = brio::UsbCdcPort<brio::UsbFs, P>;   // interface 0, endpoints 1 and 2
 *     using Device = brio::UsbControlPlane<brio::UsbFs, P, SysClock, Descriptors, Port>;
 *     extern "C" void OTG_FS_IRQHandler() { Device::isr_without_edges(); }   // no edge posted
 *     brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
 *
 * The program's clock must give the core its 48 MHz, which init() checks at
 * compile time through the table (the clock paragraph below).
 *
 * Who calls what, and from where. The device's dispatch calls init<P>(),
 * release<P>() and connect<P>(); its init() calls line_down<P>() after a
 * warm boot, before the kernel dispatches anything. init() disables the
 * core's line first, waits the 25 ms the chapter asks for after device
 * mode is forced (a spin: the kernel's other objects wait with it, at
 * every attach) and each of the core's resets and FIFO flushes for a
 * bounded number of polls, writes the vector's own words with the line
 * disabled, and enables the line at the NVIC last; false means a step did
 * not answer, and the block is then back in reset with its clock closed.
 * release() disables the line first, drops the pull-up and gives the
 * block back. connect() runs inside a LineGuard (the line disabled at the
 * NVIC, every other interrupt open). pend() raises the line at the NVIC
 * and touches nothing of the core, so it is legal in every state of it.
 * Every other verb of the contract is the vector's, called from inside
 * UsbControlPlane::isr() in the handler the program binds to the core's
 * vector; none takes a guard, since every access to the core's registers
 * is the vector's or made with its line disabled. What waits in them,
 * each bounded by flag_spins polls: the disabling sequences of an
 * endpoint release and of a halt, and a transmit FIFO's flush (below).
 * Storage: submit_in() copies the caller's packet into the endpoint's
 * transmit FIFO (or into the driver's own buffer when the FIFO has no
 * room), so the span is free when it returns; out_data() hands out the
 * driver's own copy of the last packet, in SRAM, valid until the next
 * take_events() that reports a packet on that endpoint. The readbacks are
 * register or table loads that change nothing - but gate_clocks() and
 * remote_wakeup(), bench verbs that write the core inside the LineGuard
 * they take themselves.
 *
 * What the block is. A Synopsys DWC2 core with ST's glue: a full-speed
 * PHY on two pins with its DP pull-up, and - the whole of the interface
 * between the core and the CPU - a block of dedicated RAM organized as
 * FIFOs, reached through push and pop registers and never addressed
 * directly: there is no buffer to write a packet into, only a word-wide
 * window per FIFO, and the packet's length travels in a transfer-size
 * register beside it.
 *
 * WHAT THE SILICON OFFERS THAT BEARS ON COST, and what is taken
 * (docs/st/otg_v1.md has the inventory as a table):
 *
 *  - ONE SHARED RECEIVE FIFO for every OUT endpoint (22.11.1), each packet
 *    stacked behind the last with a status entry on top of it, popped
 *    through GRXSTSP and the FIFO window. Taken as it is: one report of
 *    take_events() carries one data packet (the contract's out_data() is
 *    one packet an endpoint), and when the FIFO holds more the report
 *    says `more`, so the device takes the next one in the same entry of
 *    the vector - up to out_slots (eight) reports a pass - instead of the
 *    interrupt coming back for each packet.
 *  - AN OUT TRANSFER OF SEVERAL PACKETS (22.17.6, the transfer-size
 *    register's packet count): taken. The core accepts them back to back
 *    into the shared FIFO with no NAK in between, so `submit_out` counts
 *    credits - the contract's one packet each - and the driver programs a
 *    transfer of as many packets as the class holds armed. A class arms its
 *    credits one call at a time (a configuration's arming, a read that
 *    freed room for several), so a submit_out() that finds the endpoint
 *    idle programs nothing: it marks the endpoint owed and pends the
 *    vector, whose next entry programs one transfer of every credit the
 *    arming handed over - at the cost of that one entry for each arming of
 *    an idle endpoint, so that the first packets after a configuration, or
 *    after a ring that filled, cross back to back like every other. A
 *    credit given while a transfer runs waits for its completion (XFRC),
 *    which programs the next transfer from every credit then held.
 *    `out_slots` and `out_slots_shared` are eight (the IN of the same
 *    number has registers of its own, 22.16.4), and the receive FIFO is
 *    sized to hold that many packets.
 *  - ONE TRANSMIT FIFO PER IN ENDPOINT (22.11.2), each a slice of the same
 *    RAM the application maps by hand (a start address and a depth in
 *    32-bit words). The driver states the budget - 320 words on the FS
 *    core, 1024 on the HS one - and refuses a configuration that does not
 *    fit (fits(), asserted by the device at compile time) rather than
 *    overlapping two FIFOs, which the silicon would accept in silence. An
 *    IN transfer is programmed for exactly one packet: the stack hands one
 *    IN packet at a time (`in_slots`), and with one packet in hand a
 *    transfer of several has nothing to hold.
 *  - THE INTERNAL DMA: the HS core's alone, and this driver drives that
 *    core's embedded full-speed PHY only; the FS core has none. The CPU
 *    copies, 16 word accesses per 64-byte packet each way.
 *  - THE INTERRUPT LINE: one; the start-of-frame interrupt stays masked
 *    (a thousand a second for a frame number DSTS holds anyway).
 *
 * THE ADDRESS GOES IN BEFORE THE STATUS STAGE (`address_before_status`):
 * RM0383 22.17.5, "Endpoint initialization on SetAddress command", writes
 * DCFG with the address and THEN sends the status IN, the other way round
 * from chapter 9's order, and measured: with the address written after
 * the status stage the host is answered by nobody at the new address (on
 * an STM32F411CE, as every measurement this file names). The device
 * writes it in the vector, as it carries out SET_ADDRESS's answer, before
 * the status packet is offered, and puts the old one back when that
 * status hand-over answers `overtaken` (a setup packet the host sent at
 * the old address). What remains: a setup packet the host sends at the
 * old address after DCFG took the new one is not the device's, so a host
 * that abandons SET_ADDRESS between that store and the status it then
 * never takes finds the device deaf until its next bus reset - the window
 * is the offer's few register accesses, and the host abandons only past
 * its own time-out.
 *
 * ENDPOINT ZERO AT A SETUP PACKET (22.17.6, "SETUP transactions"). The
 * core takes a SETUP whatever endpoint zero's NAK, STALL and enable bits
 * say, sets the IN and OUT NAK of endpoint zero itself as it takes it,
 * clears the STALL of each direction at its token (DIEPCTL0, DOEPCTL0),
 * and counts it down in DOEPTSIZ0.STUPCNT; the vector re-arms STUPCNT to
 * three at every SETUP it serves. So an offer standing on endpoint zero
 * when a newer setup packet lands is NAKed by the core and cannot be
 * taken by the new request: withdraw_if_overtaken() answers false. What
 * the NAK does not do is empty transmit FIFO 0: the abandoned request's
 * packet stays in it, enabled, and the next CNAK - the new answer's -
 * would send it first (measured: the device descriptor returned for a
 * string descriptor). So withdraw_control(), at the setup packet's report
 * and at a bus reset, disables IN endpoint zero when it stands enabled
 * (EPDIS, EPDISD waited for) and flushes its FIFO, counted in
 * stale_answers(). The hand-over itself - submit_in(0), submit_out(0),
 * stall_control() - reads STUPCNT before its stores and answers
 * `overtaken` when a setup packet the vector has not served stands; it
 * reads STUPCNT again after them, and an offer a setup packet overtook in
 * between is put back under NAK (SNAK) and answered `overtaken`. The
 * chapter has the core set the NAK and count STUPCNT down as it receives
 * the setup packet (22.17.6, "Internal data flow", steps 1 and 2) and
 * does not say which comes first or whether the NAK lands at the SETUP
 * token, as the STALL's clear does - not measured. Two windows remain. An
 * offer's: a setup packet that landed between the first read and the CNAK
 * store has its NAK cleared until the corrective SNAK; the host's next
 * token comes no sooner than usb_host_gap_ns after the setup packet's
 * handshake (util/usb/device.hpp), so the window closes when the path
 * from the first read to that SNAK is shorter than 2.41 us
 * (docs/st/otg_v1.md, "Endpoint zero at a setup packet", counts it). A
 * stall's: endpoint zero's STALL can be set and never cleared by the
 * application (access rs), and the core clears it at the SETUP token
 * while STUPCNT moves only when the setup packet's data are in the FIFO,
 * some 140 bit times later (the token, the gap, the eight-byte DATA0 and
 * its end of packet, 11.7 us at full speed); a stall carried out inside
 * that span stands over the newer request, whose next transaction the
 * host then sees stalled; and were the NAK set at the token too, an offer
 * made inside the same span would clear it with STUPCNT still at three at
 * both reads, and the abandoned answer would reach the newer request: the
 * offer's window would be the stall's. Only a host that abandons a
 * request and sends the next setup packet as the device's late answer
 * goes in can meet either.
 *
 * RELEASING AN ENDPOINT is the chapter's sequence, not a bare disable
 * (22.17.6). An enabled OUT endpoint is disabled only under the global OUT
 * NAK, which takes effect when the reader pops its pattern from the
 * receive FIFO: deconfigure_endpoints() sets SGONAK, pops the FIFO itself
 * up to the pattern (a SETUP kept for the vector, endpoint zero's data
 * held for its next report, the released endpoints' data dropped and
 * counted), then disables each endpoint and waits for EPDISD; without the
 * NAK the endpoint never disables (measured: EPENA stood after 200 000
 * polls, and the endpoint took nothing again). The global OUT NAK takes
 * effect at the end of the packet under way, so a disconnect releases the
 * endpoints before the pull-up goes down (connect(false)): with it down
 * mid-packet, GONAKEFF never rose (measured). An enabled IN endpoint is
 * disabled by the chapter's transfer-stop form, EPDIS and EPDISD, which
 * waits for no IN token. Every wait is bounded and drains the receive FIFO
 * meanwhile; one that runs out is counted in disable_runouts() and recorded
 * (release_runouts()), and the endpoint it left enabled refuses its next
 * claim, so the device reports the configuration refused and the port
 * stays closed until the program detaches and attaches the device again -
 * the core's reset. A run-out is not reported as a fault: endpoint zero
 * still answers.
 *
 * THE DROP INSTANT (util/usb/usb_device.hpp, the controller's contract):
 * the kernel tick at which the pull-up last left the wire. The pull-up is
 * the PHY's, enabled by the core in device mode while the transceiver is
 * powered (GCCFG.PWRDWN) and the soft disconnect (DCTL.SDIS) is clear
 * (22.3.3, 22.5.2); after a reset SDIS is clear on the first revision and
 * set on the newer, PWRDWN clear on both. A system reset of any source
 * resets every peripheral, GCCFG among them, so the line drops at the
 * reset itself; after a warm boot the device's init() calls line_down(),
 * which resets the block from the RCC and stamps that instant - later
 * than the true drop, so the first attach waits at least the minimum.
 * connect(false) and release() stamp where they set SDIS; init() stamps
 * when it resets a block whose line nothing vouched for (`line_safe_`
 * false: at boot, or after connect(true)). init() sets SDIS before it
 * powers the transceiver, so the bring-up never raises the pull-up
 * itself.
 *
 * THE COLD LINE (cold_line()): whether the pull-up has not risen since a
 * boot that proves it was off the wire for the whole outage, so that the
 * first raise needs no minimum. Read once, at the first call (the
 * device's init(), before anything brings the block up): a cold boot by
 * the table's boot_cause() AND the core's bus clock found gated (its
 * enable bit clear, the reset value) - an image loaded and started by a
 * debugger without a reset finds the previous program's block running,
 * and reads warm whatever the record says. connect(true) ends it.
 *
 * THE SUPPLY. Device mode is forced and the VBUS pad given away
 * (GCCFG.NOVBUSSENS on the first revision; on the newer VBDEN left clear
 * and the B-session said valid by hand, GOTGCTL.BVALOEN and BVALOVAL), so
 * the core takes VBUS as valid at all times and the report never carries
 * the cable's supply: a cable pulled from a board with its own supply
 * looks like a bus that went quiet: the core reports the suspend and the
 * port closes.
 *
 * The errata that are live in device mode, and both are answered here:
 *  - ES0287 2.12.1 (ES0298 2.16.1, ES0206 2.14.1 and 2.15.1): a write
 *    sequence into a transmit FIFO that is interrupted by an access to
 *    an endpoint register corrupts the next data written; the workaround
 *    asks that the sequence not be interrupted by an access to the core's
 *    registers. Every access to the core is the vector's, over which
 *    nothing nests (docs/design/kernel.md section 1), or made with its line
 *    disabled (the lifecycle verbs inside or before the LineGuard, the
 *    bench verbs inside theirs), so no push is interrupted by one.
 *  - ES0287 2.12.6 (ES0298 2.16.6, ES0206 2.14.6): DCFG's DAD and PFIVL
 *    read back wrong just after they are written. `address()` answers
 *    from the value this driver wrote and never reads the field.
 * The other four of that section are host-mode.
 *
 * The clock: the core wants 48 MHz +/- 0.25% on its own domain (22.3.2);
 * where it comes from is the chip's, so the table refuses a clock that
 * cannot give it (clock_serves()). The AHB must also run above 14.2 MHz
 * (22.3.3's caution) and its rate chooses GUSBCFG's turnaround
 * (otg_turnaround_for()).
 *
 * Sleep. The core needs its 48 MHz and its bus clock to see the host, and
 * a Stop turns both off: the deepest rung that keeps them is Sleep,
 * `light`, the controller's ceiling attached and suspended alike (the
 * low-power suspend of 22.8 is a bench verb, gate_clocks(), and a gap).
 *
 * Not covered yet, each with its reason (docs/st/otg_v1.md): host mode
 * and the OTG role switch (brio has no host side, by decision -
 * docs/design/usb.md); the ULPI transceiver of the HS core and its
 * internal DMA (this driver drives that core's embedded full-speed PHY
 * and nothing else); isochronous endpoints (the even/odd frame the
 * silicon wants per transfer has no place in a contract drawn at the
 * packet); VBUS sensing (born with a board that wires the pad); a
 * low-power suspend with the PHY clock stopped (gate_clocks() is a bench
 * verb); remote wake-up acted on by the stack (remote_wakeup() is a bench
 * verb).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <bit>
#include <concepts>
#include <span>

#include "kernel/platform.hpp"
#include "kernel/shared.hpp"
#include "st/chip.hpp"
#include "st/regs/otg_v1.hpp"
#include "st/regs/otg_v1_f446.hpp"
#include "util/power.hpp"
#include "util/reset_cause.hpp"
#include "util/usb/usb_device.hpp"

namespace brio {

/**
 * The second layer of a chip's table (brio/st/chip.hpp has the first): one
 * core of the chip's and what stands around it.
 */
template <typename C>
concept OtgV1Chip =
    StChip<C> &&
    requires(bool on, uint32_t cycles, typename C::Irq line) {
        /// Whether the part has this core: on any other the driver's verbs
        /// refuse to compile.
        { C::present } -> std::convertible_to<bool>;
        /// The core's revision, by its description: OtgV1Regs or
        /// OtgV1F446Regs, over one layout.
        typename C::Regs;
        { C::regs() } -> std::same_as<OtgV1Regs::Block<typename C::Word>&>;
        /// The core's size: OTG_HS, whose PHY is chosen by software and whose
        /// registers have the fields the OTG_FS reserves; the endpoint
        /// numbers, zero counted; the FIFO memory in 32-bit words.
        { C::high_speed_core } -> std::convertible_to<bool>;
        { C::endpoints } -> std::convertible_to<uint8_t>;
        { C::fifo_words } -> std::convertible_to<uint16_t>;
        { C::irq } -> std::convertible_to<typename C::Irq>;
        /// The interrupt controller's further verbs on a line, which is this
        /// core's alone: enable_now() has it taken, if it was pending, before
        /// the next instruction.
        { C::Interrupts::enabled(line) } -> std::same_as<bool>;
        C::Interrupts::enable_now(line);
        C::Interrupts::set_pending(line);
        C::bus_clock(on);
        { C::bus_clock() } -> std::same_as<bool>;
        C::reset();
        /// D- and D+ handed to the core's embedded PHY.
        C::pads();
        /// At least so many cycles of the core, with no timebase of any kind.
        C::spin(cycles);
        /// Why the chip last reset (util/reset_cause.hpp).
        { C::boot_cause() } -> std::same_as<BootCause>;
        /// Two more, templates checked where they are used:
        ///     C::template clock_serves<Clock>() -> bool, a constant: the
        /// clock gives the core its 48 MHz, or a compile error that says why
        /// it cannot;
        ///     C::template bus_hz<Clock> -> uint32_t, the AHB's rate.
    };

/// The rate the core's own domain must run at (22.3.2).
inline constexpr uint32_t otg_clock_hz = 48'000'000;

/// The AHB floor of 22.3.3's caution.
inline constexpr uint32_t otg_min_ahb_hz = 14'200'000;

/// GUSBCFG.TRDT for an AHB rate: the turnaround the core adds so that a slow
/// AHB still answers an IN token in time. 0 below the 14.2 MHz floor, where
/// no value serves.
///
/// Table 132 gives the OTG_FS's least values (RM0090 table 203, RM0390 table
/// 231 and RM0386 table 265 are the same). The OTG_HS has a table of its own,
/// one row, 0x9 from 30 MHz (RM0090 table 213, RM0390 table 232, RM0386
/// table 266), and no manual says whether it is meant for its full-speed PHY
/// too. Both tables are of MINIMA, and a higher value only stretches the
/// answer (the field's text), so the `high_speed_core` takes the greater of
/// the two.
constexpr uint8_t otg_turnaround_for(uint32_t ahb_hz, bool high_speed_core = false) {
    if (high_speed_core && ahb_hz >= 24'000'000u) { return 0x9; }   // below 24 MHz table 132's own are no less
    if (ahb_hz >= 32'000'000u) { return 0x6; }
    if (ahb_hz >= 27'500'000u) { return 0x7; }
    if (ahb_hz >= 24'000'000u) { return 0x8; }
    if (ahb_hz >= 21'800'000u) { return 0x9; }
    if (ahb_hz >= 20'000'000u) { return 0xA; }
    if (ahb_hz >= 18'500'000u) { return 0xB; }
    if (ahb_hz >= 17'200'000u) { return 0xC; }
    if (ahb_hz >= 16'000'000u) { return 0xD; }
    if (ahb_hz >= 15'000'000u) { return 0xE; }
    if (ahb_hz >= 14'200'000u) { return 0xF; }
    return 0;
}

/// The waits of the disabling sequences (22.17.6), for a run-out's record.
enum class OtgWait : uint8_t {
    none = 0,
    in_nak,        ///< INEPNE after SNAK on an IN endpoint: a halt's
    in_disable,    ///< EPDISD after EPDIS on an IN endpoint
    out_nak,       ///< GONAKEFF after SGONAK
    out_disable,   ///< EPDISD after EPDIS on an OUT endpoint
    rx_flush,      ///< RXFFLSH of the transfer-stop sequence
};

/// The core's state when a wait of a disabling sequence ran its bound out.
struct OtgRunOut {
    OtgWait wait = OtgWait::none;
    uint8_t endpoint = 0;
    uint32_t gintsts = 0;   ///< GINTSTS at the run-out
    uint32_t ctl = 0;       ///< the endpoint's DIEPCTL/DOEPCTL (DCTL for out_nak, GRSTCTL for rx_flush)
    uint32_t flags = 0;     ///< the endpoint's DIEPINT/DOEPINT
    uint32_t dsts = 0;      ///< DSTS
    uint32_t rx_top = 0;    ///< GRXSTSR, the receive FIFO's top status word unpopped; 0 when empty
};

/// How many OUT packets a class may hold armed on one endpoint: the
/// transfer the core walks takes them back to back (the file header).
inline constexpr uint8_t otg_out_slots = 8;

/// Endpoint zero's transmit FIFO: the register's own minimum, and one
/// 64-byte packet exactly (22.16.2, DIEPTXF0).
inline constexpr uint16_t otg_ep0_tx_words = 16;

/// The shared receive FIFO for a core of `endpoints` endpoint numbers: the
/// ten words 22.13.1 reserves for three back-to-back SETUP packets, one for
/// the global OUT NAK pattern, one per OUT endpoint for its
/// transfer-complete entry, and one packet's worth of data plus its status
/// entry per armed slot.
constexpr uint16_t otg_rx_words(uint8_t endpoints) {
    return static_cast<uint16_t>(10u + 1u + endpoints + otg_out_slots * (usb_full_speed_packet / 4u + 1u));
}

/// The words one IN endpoint's transmit FIFO takes: its packet, rounded
/// up to words, never below the register's minimum of 16.
constexpr uint16_t otg_tx_words_for(uint16_t packet) {
    const uint16_t w = static_cast<uint16_t>((packet + 3u) / 4u);
    return w < 16u ? 16u : w;
}

/// The verdict of otg_fit() on a configuration descriptor.
enum class OtgFit : uint8_t {
    ok,
    endpoint_zero,   ///< an endpoint descriptor names endpoint 0
    number,          ///< an endpoint number this core has not
    isochronous,     ///< an isochronous endpoint (not built)
    control,         ///< a control endpoint other than zero
    packet,          ///< a maximum packet of 0 or past 64
    twice,           ///< one direction of one number declared twice
    fifo,            ///< the IN endpoints' transmit FIFOs past the RAM the receive FIFO and endpoint zero leave
    malformed,       ///< a descriptor whose length runs past the end
};

/// Walk the configuration's endpoint descriptors and say whether a core
/// of `endpoints` endpoint numbers and `fifo_words` of FIFO RAM can carry
/// them: every number in 1..endpoints - 1, each direction once, bulk or
/// interrupt, packets of 64 bytes at most, and the IN endpoints' transmit
/// FIFOs within what the receive FIFO and endpoint zero's leave.
constexpr OtgFit otg_fit(std::span<const uint8_t> config, uint8_t endpoints, uint16_t fifo_words) {
    const size_t N = config.size();
    uint8_t seen[16]{};   // bit 0 OUT, bit 1 IN
    uint32_t in_words = 0;
    size_t at = 0;
    while (at < N) {
        const uint8_t len = config[at];
        if (len < 2u || at + len > N) {
            return OtgFit::malformed;
        }
        if (config[at + 1] == UsbDescriptorType::endpoint && len >= 7u) {
            const uint8_t address = config[at + 2];
            const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
            const bool in = (address & 0x80u) != 0u;
            const uint8_t type = static_cast<uint8_t>(config[at + 3] & 0x03u);
            const uint16_t max = static_cast<uint16_t>(config[at + 4] | (config[at + 5] << 8));
            if (n == 0u) {
                return OtgFit::endpoint_zero;
            }
            if (n >= endpoints) {
                return OtgFit::number;
            }
            if (type == static_cast<uint8_t>(UsbEndpointType::isochronous)) {
                return OtgFit::isochronous;
            }
            if (type == static_cast<uint8_t>(UsbEndpointType::control)) {
                return OtgFit::control;
            }
            if (max == 0u || max > usb_full_speed_packet) {
                return OtgFit::packet;
            }
            const uint8_t bit = in ? 2u : 1u;
            if ((seen[n] & bit) != 0u) {
                return OtgFit::twice;
            }
            seen[n] = static_cast<uint8_t>(seen[n] | bit);
            if (in) {
                in_words += otg_tx_words_for(max);
            }
        }
        at += len;
    }
    const uint32_t used = static_cast<uint32_t>(otg_rx_words(endpoints)) + otg_ep0_tx_words;
    return used + in_words <= fifo_words ? OtgFit::ok : OtgFit::fifo;
}

/**
 * One OTG core in device mode (the file header), over a chip's table.
 * Everything is static: a chip has one device per core. Programs name the
 * family's aliases.
 */
template <OtgV1Chip C>
struct OtgV1 {
    OtgV1() = delete;

    using Regs = typename C::Regs;
    using Word = typename C::Word;
    using Interrupts = typename C::Interrupts;
    using Gotgctl = typename Regs::Gotgctl;
    using Gahbcfg = typename Regs::Gahbcfg;
    using Gusbcfg = typename Regs::Gusbcfg;
    using Grstctl = typename Regs::Grstctl;
    using Gintsts = typename Regs::Gintsts;
    using Gintmsk = typename Regs::Gintmsk;
    using Grxsts = typename Regs::Grxsts;
    using Pktsts = typename Regs::Pktsts;
    using Dieptxf = typename Regs::Dieptxf;
    using Gccfg = typename Regs::Gccfg;
    using Dcfg = typename Regs::Dcfg;
    using Dctl = typename Regs::Dctl;
    using Dsts = typename Regs::Dsts;
    using Diepmsk = typename Regs::Diepmsk;
    using Doepmsk = typename Regs::Doepmsk;
    using Diepctl = typename Regs::Diepctl;
    using Diepint = typename Regs::Diepint;
    using Dieptsiz = typename Regs::Dieptsiz;
    using Dtxfsts = typename Regs::Dtxfsts;
    using Doepctl = typename Regs::Doepctl;
    using Doepint = typename Regs::Doepint;
    using Doeptsiz0 = typename Regs::Doeptsiz0;
    using Doeptsiz = typename Regs::Doeptsiz;
    using Pcgcctl = typename Regs::Pcgcctl;

    /// Whether the core is of the newer revision, which its description says:
    /// GCCFG has a comparator's enable, VBDEN, where the first revision has
    /// NOVBUSSENS (brio/st/regs/otg_v1_f446.hpp).
    static constexpr bool newer_revision = requires { Regs::Gccfg::vbden; };

    static constexpr uint8_t endpoint_count = C::endpoints;
    static_assert(!C::present || (endpoint_count >= 1u && endpoint_count <= Regs::endpoints_most),
                  "brio UsbOtg: more endpoint numbers than this revision's description has");
    static constexpr uint16_t max_packet = usb_full_speed_packet;
    static constexpr typename C::Irq irq_line = C::irq;

    /// Eight receptions armed on every OUT endpoint, its number shared with
    /// an IN or not (the IN has registers of its own); one packet to send
    /// at a time; the address written before its status stage (22.17.5);
    /// 100 ms of pull-up down between two attaches (docs/design/usb.md);
    /// the core kept clocked by `light` alone, Sleep, attached or suspended
    /// (the file header).
    static constexpr uint8_t out_slots = otg_out_slots;
    static constexpr uint8_t out_slots_shared = otg_out_slots;
    static constexpr uint8_t in_slots = 1;
    static constexpr bool address_before_status = true;
    static constexpr uint16_t min_detach_ms = 100;
    static constexpr SleepDepth attached_ceiling = SleepDepth::light;
    static constexpr SleepDepth suspended_ceiling = SleepDepth::light;

    // ---- the FIFO budget (22.13.1) ------------------------------------------------
    /// The core's whole dedicated RAM, in 32-bit words.
    static constexpr uint16_t fifo_words = C::fifo_words;
    static constexpr uint16_t ep0_tx_words = otg_ep0_tx_words;
    static constexpr uint16_t rx_words = otg_rx_words(endpoint_count);
    static_assert(!C::present || rx_words >= 16u, "brio UsbOtg: GRXFSIZ's minimum is 16 words");
    static_assert(!C::present || rx_words + ep0_tx_words <= fifo_words,
                  "brio UsbOtg: the receive FIFO and endpoint zero's transmit FIFO do not fit "
                  "in this core's dedicated RAM");
    static constexpr uint16_t tx_words_for(uint16_t packet) { return otg_tx_words_for(packet); }

    /// Whether a configuration descriptor's endpoints fit this core
    /// (otg_fit()): every number in 1..endpoint_count - 1, each direction
    /// once, bulk or interrupt, packets of 64 bytes at most, the IN
    /// endpoints' transmit FIFOs within the RAM. A compile-time verdict
    /// UsbControlPlane asserts.
    static constexpr bool fits(std::span<const uint8_t> configuration) {
        return otg_fit(configuration, endpoint_count, fifo_words) == OtgFit::ok;
    }

    [[gnu::always_inline]] static OtgV1Regs::Block<Word>& regs() { return C::regs(); }

    // ---- the dispatch's verbs ---------------------------------------------------------
    /**
     * Bring the core up as a full-speed device: its bus clock opened and a
     * reset pulse from the RCC (the instant stamped unless the line was
     * vouched for: the file header), the two data pads handed to the PHY,
     * the core soft-reset, device mode forced and its 25 ms waited, the
     * soft disconnect set, THEN the transceiver powered with VBUS taken as
     * valid, the FIFO map written, the endpoint registers at rest, the
     * interrupts unmasked at the block and, last, at the NVIC. The pull-up
     * stays down: the device raises it when it is ready to answer.
     *
     * The device's dispatch calls it, the line disabled (released or never
     * enabled; disabled again here first). Checked at compile time: the
     * core exists on the part, the PLL's Q output runs at exactly 48 MHz,
     * the AHB at 14.2 MHz or more. False when the core did not answer (a
     * soft reset that never finished, a FIFO flush that stood): the block
     * is then put back in reset with its clock closed. Spins at least 25 ms
     * (Clock::hz / 40 core cycles, a floor); every other wait is bounded by
     * flag_spins polls.
     */
    template <Platform P, typename Clock>
    static bool init(Clock) {
        static_assert(Clock::is_static,
                      "brio UsbOtg: a DynamicClock is refused - GUSBCFG.TRDT is chosen for one AHB rate (RM0383 "
                      "table 132, RM0090 table 213), and the core's 48 MHz must not stop; run the device under a static Clock");
        static_assert(C::present, "brio UsbOtg: this part has no such OTG core");
        static_assert(C::template clock_serves<Clock>(), "brio UsbOtg: this clock gives the core no 48 MHz");
        static_assert(C::template bus_hz<Clock> >= otg_min_ahb_hz,
                      "brio UsbOtg: RM0383 22.3.3 - the AHB must run above 14.2 MHz for this "
                      "controller to work");
        constexpr uint8_t trdt = otg_turnaround_for(C::template bus_hz<Clock>, C::high_speed_core);
        static_assert(trdt != 0u, "brio UsbOtg: no turnaround value for this AHB rate (table 132)");
        Interrupts::disable(C::irq);

        C::bus_clock(true);
        C::reset();   // GCCFG at its reset value: the transceiver off, the line down
        stamp_drop_unless_safe<P>();
        C::pads();

        // The OTG_HS chooses its PHY, and the choice goes in before the core's
        // own reset; the OTG_FS has one, and the bit is read-only.
        if constexpr (C::high_speed_core) {
            regs().GUSBCFG |= Gusbcfg::physel.mask;
        }
        if (!core_reset()) {
            give_back();
            return false;
        }

        // Device mode, forced: the ID pin is then ignored and its pad
        // free. 22.16.2 asks for 25 ms before the change takes effect.
        regs().GUSBCFG = (regs().GUSBCFG & ~(Gusbcfg::trdt.mask | Gusbcfg::fhmod.mask |
                                                 Gusbcfg::tocal.mask)) |
                           Gusbcfg::fdmod.mask |
                           Gusbcfg::trdt.of(trdt);
        C::spin(Clock::hz / 40u);   // 25 ms of core cycles

        // THE SOFT DISCONNECT BEFORE THE TRANSCEIVER: as a peripheral the PHY
        // connects the DP pull-up as soon as VBUS reads valid (22.3.3), and
        // with the pad given away it reads valid at once; SDIS set first
        // keeps the pull-up off until connect(true).
        regs().DCTL |= Dctl::sdis.mask;
        // GCCFG's low half is reserved with an UNDEFINED reset value (22.16.2
        // states the reset value as 0x0000 XXXX), so what no field names is
        // read and put back rather than written.
        if constexpr (newer_revision) {
            // VBDEN clear, the comparator off, and the session said by hand.
            regs().GCCFG = (regs().GCCFG & ~Gccfg::reg.defined()) | Gccfg::pwrdwn.mask;
            regs().GOTGCTL |= Gotgctl::bvaloen.mask | Gotgctl::bvaloval.mask;
        } else {
            regs().GCCFG = (regs().GCCFG & ~Gccfg::reg.defined()) | Gccfg::pwrdwn.mask | Gccfg::novbussens.mask;
        }
        if (!device_init()) {
            give_back();
            return false;
        }
        Interrupts::enable(C::irq);
        return true;
    }

    /// Give the core back: the line disabled first, the soft disconnect set
    /// (the instant stamped unless the line was down already), every
    /// interrupt masked at the block, the core in reset from the RCC with
    /// its bus clock closed; the pads are left where init() put them, their
    /// driver the PHY's and the PHY reset. The device's dispatch, for a core
    /// init() brought up.
    template <Platform P>
    static void release() {
        static_assert(C::present, "brio UsbOtg: this part has no such OTG core (init())");
        Interrupts::disable(C::irq);
        regs().DCTL |= Dctl::sdis.mask;
        stamp_drop_unless_safe<P>();
        regs().GINTMSK = 0;
        regs().GAHBCFG &= ~Gahbcfg::gintmsk.mask;
        give_back();
    }

    /**
     * The line taken down at once, from whatever state the boot found the
     * core in: the line disabled at the NVIC; the core's bus clock opened, a
     * reset pulse from the RCC (GCCFG at its reset value, the transceiver
     * powered down, the pull-up off: the file header), the clock closed
     * again; the instant stamped. The device's init(), main context, before
     * the kernel dispatches. Nothing waits; always true - the core is reset
     * from the RCC, which needs no clock of the core's own.
     */
    template <Platform P, typename Clock>
    static bool line_down(Clock) {
        static_assert(C::present, "brio UsbOtg: this part has no such OTG core (init())");
        Interrupts::disable(C::irq);
        C::bus_clock(true);
        give_back();
        stamp_drop<P>();
        return true;
    }

    /**
     * The pull-up, through the soft-disconnect bit (22.5.2): clear, the PHY
     * signals a full-speed device; set, the host sees none (table 133's
     * 2.5 us minimum for the host to notice). The device's dispatch,
     * inside a LineGuard; the instant stamped.
     *
     * A DISCONNECT RELEASES THE ENDPOINTS FIRST, with the pull-up still up:
     * the global OUT NAK an OUT endpoint's disable needs takes effect when
     * the core writes its pattern into the receive FIFO, at the end of the
     * packet under way (22.17.6), and with the pull-up down mid-packet that
     * pattern never came - measured: GONAKEFF never rose, the endpoint stood
     * with EPENA and EPDIS set and no EPDISD, the receive FIFO empty. So
     * connect(false) runs deconfigure_endpoints() on the live bus, the
     * vector held off by the caller's LineGuard, and only then sets SDIS.
     */
    template <Platform P>
    static void connect(bool on) {
        static_assert(C::present, "brio UsbOtg: this part has no such OTG core (init())");
        if (on) {
            regs().DCTL &= ~Dctl::sdis.mask;
            raised_at_.store(P::now());
            line_safe_ = false;
            boot_line_ = BootLine::raised;
        } else {
            if (pulled_up()) {
                deconfigure_endpoints();
            }
            regs().DCTL |= Dctl::sdis.mask;
            stamp_drop<P>();
        }
    }

    /// The kernel tick at which the pull-up last left the wire, and last
    /// rose (the file header): one load each, main context.
    static uint32_t dropped_at() { return dropped_at_.load(); }
    static uint32_t raised_at() { return raised_at_.load(); }

    /// The core's line disabled at the NVIC for the scope, enabled again at
    /// its end if it was: the vector cannot run inside it, every other
    /// interrupt can. Both edges are exact, each by the DSB and ISB the
    /// architecture asks of an NVIC write that later code relies on
    /// (cortexm/nvic.hpp): Interrupts::disable() puts them behind the ICER store,
    /// so the line is off from the scope's first instruction, and
    /// Interrupts::enable_now() behind the ISER store, so a vector the scope left
    /// pending runs before the first instruction after it, unless interrupts
    /// are masked or another handler runs.
    class LineGuard {
    public:
        LineGuard() : was_(Interrupts::enabled(C::irq)) { Interrupts::disable(C::irq); }
        ~LineGuard() {
            if (was_) {
                Interrupts::enable_now(C::irq);
            }
        }
        LineGuard(const LineGuard&) = delete;
        LineGuard& operator=(const LineGuard&) = delete;

    private:
        bool was_;
    };

    /// The vector raised in software: the NVIC's set-pending register, one
    /// store, which touches nothing of the core. A pend while the line is
    /// disabled stands until it is enabled. Any main context.
    static void pend() { Interrupts::set_pending(C::irq); }

    /// The vector's own line off, from inside it. The report never carries a
    /// fault (a run-out is a refused configuration, the file header), so the
    /// device never calls it here; the contract's verb all the same.
    static void quiet() { Interrupts::disable(C::irq); }

    /// Why the chip last reset (the table's).
    static BootCause boot_cause() { return C::boot_cause(); }

    /// The cold line (the file header): true while the pull-up has not
    /// risen since a cold boot that found the core's bus clock gated. Read
    /// at the first call - the device's init(), before anything brings the
    /// core up - and ended by connect(true). Main context; one load after
    /// the first call, which reads the reset record and the RCC's gate.
    static bool cold_line() {
        if (boot_line_ == BootLine::unread) {
            boot_line_ = cold(C::boot_cause()) && !C::bus_clock() ? BootLine::cold : BootLine::raised;
        }
        return boot_line_ == BootLine::cold;
    }

    // ---- the vector's verbs ------------------------------------------------------------
    /**
     * Endpoint zero's offers taken back, at a setup packet and at a bus
     * reset (the file header): IN endpoint zero, when it stands enabled
     * with a packet the host never took, disabled by the transfer-stop form
     * (EPDIS with SNAK, EPDISD waited for, bounded, no IN token needed) and
     * its transmit FIFO flushed, counted in stale_answers(); a packet held for FIFO room
     * dropped; OUT endpoint zero put under NAK (the core cleared its enable
     * at the setup packet; the application cannot disable it, DOEPCTL0's
     * EPDIS). The stall needs nothing: the core clears it at the SETUP
     * token. The bytes of a reception already made are the driver's copy
     * and stay. In the common case - the last answer taken - one register
     * read, a load and a store.
     */
    static void withdraw_control() {
        if ((regs().IN[0].CTL & Diepctl::epena.mask) != 0u) {
            withdraw_answer();
        } else if (in_pending_[0] != 0u) {
            in_pending_[0] = 0;
            regs().DIEPEMPMSK &= ~1u;
        }
        regs().OUT[0].CTL |= Doepctl::snak.mask;
    }

    /// Nothing to withdraw at a setup packet the vector has not taken: the
    /// core set endpoint zero's NAK in both directions when it took it, so a
    /// standing offer cannot reach the new request (the file header). False,
    /// always; the device's last look costs nothing on this controller.
    static bool withdraw_if_overtaken() { return false; }

    /// Both directions of endpoint zero stalled, between two reads of
    /// STUPCNT (the file header): `overtaken` when a setup packet the vector
    /// has not served stands before the stores - nothing stalled - or after
    /// them, when the stall cannot be taken back; `offered` when it stands.
    static UsbSubmit stall_control() {
        if (setup_standing()) {
            return UsbSubmit::overtaken;
        }
        regs().IN[0].CTL |= Diepctl::stall.mask;
        regs().OUT[0].CTL |= Doepctl::stall.mask;
        stalls_ = stalls_ + 1u;
        return setup_standing() ? UsbSubmit::overtaken : UsbSubmit::offered;
    }

    /// The device address, effective at once (DCFG.DAD). The device calls
    /// it before SET_ADDRESS's status stage (`address_before_status`,
    /// 22.17.5) and with zero at a bus reset.
    static void set_address(uint8_t address) {
        // PFIVL reads back as wrong as DAD does (ES0287 2.12.6): it is written
        // as the 0 it always is and never put back from the read.
        regs().DCFG = (regs().DCFG & ~(Dcfg::dad.mask | Dcfg::pfivl.mask)) | Dcfg::dad.of(address);
        address_ = address;
    }

    /**
     * One direction of one endpoint claimed, its toggle at DATA0 and its
     * NAK set - armed by submit_in or submit_out and not before. An IN
     * endpoint takes a slice of the FIFO RAM here, numbered as the endpoint
     * is (fits() has counted the slices at compile time).
     *
     * Refused for endpoint zero, a number past this core's, a control or
     * isochronous type, a packet of 0 or past 64, a direction already
     * claimed, a FIFO slice past the RAM - and while the endpoint still
     * stands enabled: a disable that ran its bound out (disable_runouts())
     * leaves EPENA set, which no store of the application clears, and an OUT
     * endpoint claimed over it would take the class's credits while
     * rearm_out() could never program them. The refusal fails the class's
     * configure(), the device stalls SET_CONFIGURATION and counts the
     * refusal, and the port stays closed (the file header).
     */
    static bool configure_endpoint(uint8_t address, UsbEndpointType type, uint16_t max) {
        const uint8_t n = usb_ep_number(address);
        const bool in = usb_ep_is_in(address);
        if (n == 0u || n >= endpoint_count || max == 0u || max > max_packet ||
            type == UsbEndpointType::control || type == UsbEndpointType::isochronous) {
            return false;
        }
        if (in ? in_active_[n] : out_active_[n]) {
            return false;
        }
        const uint32_t standing = in ? regs().IN[n].CTL : regs().OUT[n].CTL;
        if ((standing & Diepctl::epena.mask) != 0u) {
            return false;   // never disabled: a run-out of the last release
        }
        const uint32_t kind = Diepctl::eptyp.of(static_cast<uint32_t>(type));
        if (in) {
            const uint16_t words = tx_words_for(max);
            if (static_cast<uint32_t>(next_fifo_) + words > fifo_words) {
                return false;
            }
            regs().DIEPTXF[n - 1u] = Dieptxf::ineptxfd.of(words) | next_fifo_;
            next_fifo_ = static_cast<uint16_t>(next_fifo_ + words);
            (void)flush_tx(n);
            regs().IN[n].CTL = static_cast<uint32_t>(max) | kind |
                               Diepctl::txfnum.of(n) |
                               Diepctl::usbaep.mask | Diepctl::sd0pid.mask |
                               Diepctl::snak.mask;
            regs().DAINTMSK |= 1u << n;
            in_mps_[n] = max;
            in_pending_[n] = 0;
            in_active_[n] = true;
        } else {
            regs().OUT[n].CTL = static_cast<uint32_t>(max) | kind | Doepctl::usbaep.mask |
                                Doepctl::sd0pid.mask | Doepctl::snak.mask;
            regs().DAINTMSK |= 1u << (16u + n);
            out_mps_[n] = max;
            out_credits_[n] = 0;
            out_armed_[n] = 0;
            out_length_[n] = 0;
            out_active_[n] = true;
        }
        return true;
    }

    /**
     * Every endpoint but zero released, a completion standing on one of
     * them dropped, and the FIFO map back to what init() left: the receive
     * FIFO and endpoint zero's. The enabled ones are disabled by RM0383
     * 22.17.6's sequences (the file header): each IN endpoint by EPDIS and
     * EPDISD, every OUT endpoint under the global OUT NAK. The vector's, at
     * a bus reset and at every configuration; connect(false)'s, inside its
     * LineGuard. Each wait is bounded by flag_spins polls; one that runs out
     * is counted in disable_runouts(). A transaction on the wire ends each
     * wait (a packet, at most some 50 us), so the vector is held that long
     * and for the register accesses.
     */
    static void deconfigure_endpoints() {
        // The core's clocks back first: with HCLK gated or the PHY clock
        // stopped (gate_clocks(), legal while the bus is suspended) only the
        // register interface runs (RM0383 22.8), so no NAK, no NAK pattern and
        // no disable would ever be confirmed and every wait would run out.
        start_clocks();
        // A release with something to disable starts a fresh run-out list
        // (release_runouts()); one that finds every endpoint idle keeps the
        // last.
        bool enabled = false;
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            enabled = enabled || ((regs().IN[n].CTL | regs().OUT[n].CTL) & Diepctl::epena.mask) != 0u;
            in_active_[n] = false;
            out_active_[n] = false;
        }
        if (enabled) {
            release_runout_count_ = 0;
        }
        // With the pull-up down or the bus in reset the chapter's transfer-
        // stop sequence for the OUT side flushes the receive FIFO first; on
        // a live bus (a SET_CONFIGURATION, a disconnect's release before
        // SDIS) what is in it is drained by the waits.
        const bool stopping = !pulled_up() || resetting_;
        resetting_ = false;
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            disable_in(n);
        }
        release_out_endpoints(stopping);
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            regs().DAINTMSK &= ~((1u << n) | (1u << (16u + n)));
            regs().DIEPEMPMSK &= ~(1u << n);
            in_pending_[n] = 0;
            out_credits_[n] = 0;
            out_armed_[n] = 0;
            out_length_[n] = 0;
        }
        owed_ = 0;
        next_fifo_ = static_cast<uint16_t>(rx_words + ep0_tx_words);
        (void)flush_tx(flush_all_fifos);
    }

    /**
     * The halt of one direction of a data endpoint (the device takes
     * endpoint zero's halt and does not act on it, so the number is not
     * zero here). The halt is the STALL bit over a transfer left programmed,
     * and the release drops it with the toggle at DATA0 (USB 2.0 9.4.5): a
     * packet in the transmit FIFO, or the packets an OUT transfer still has
     * room for, go on from there. 22.17.6's stalling sequences disable the
     * endpoint too (EPDIS beside STALL), after which the FIFO is flushed and
     * the packet with it; here the packet is what must last, so the IN
     * endpoint is put in NAK instead (quiet_in()), under which the core stops
     * transmitting "even if there are data available in the TxFIFO"
     * (22.16.4, NAKSTS) while STALL, which takes priority over NAK, answers
     * the tokens. The OUT endpoint needs no NAK of its own: what came lies in
     * the receive FIFO and the credits are kept here. EPENA and EPDIS are
     * written zero, which leaves them (set-only bits), so a transfer that
     * ends meanwhile is not enabled again over an empty count.
     *
     * THE NAK'S WAIT, in the vector with every other handler held off:
     * 22.17.6 has INEPNE answer the SNAK, and 22.16.4 says that it means the
     * core has sampled the bit, not that a NAK was sent. Whether it rises
     * with no IN token on the wire no chip has been asked. Should one want
     * the token, a halt or a release over a packet no host is reading lasts
     * flag_spins polls, over 1 ms; it is then counted in disable_runouts()
     * and last_runout() names it (OtgWait::in_nak), and the halt holds all
     * the same.
     */
    static void stall(uint8_t address, bool on) {
        const uint8_t n = usb_ep_number(address);
        if (n == 0u || n >= endpoint_count) {
            return;   // endpoint zero's halt: taken and not acted on (util/usb/usb_device.hpp)
        }
        if (usb_ep_is_in(address)) {
            if (!quiet_in(n)) {   // STALL takes priority over the NAK all the same
                runout(OtgWait::in_nak, n, regs().IN[n].CTL, regs().IN[n].INT);
            }
            const uint32_t was = regs().IN[n].CTL;
            const uint32_t plain = was & ~(Diepctl::epena.mask | Diepctl::epdis.mask);
            if (on) {
                regs().IN[n].CTL = plain | Diepctl::stall.mask;
                stalls_ = stalls_ + 1u;
            } else {
                // Cleared with the data toggle back to DATA0 - with or
                // without a halt before it - and the NAK lifted over a
                // transfer that still has its packet.
                const bool armed = (was & Diepctl::epena.mask) != 0u;
                regs().IN[n].CTL = (plain & ~Diepctl::stall.mask) | Diepctl::sd0pid.mask |
                                   (armed ? Diepctl::cnak.mask : 0u);
            }
        } else {
            const uint32_t plain = regs().OUT[n].CTL & ~(Doepctl::epena.mask | Doepctl::epdis.mask);
            if (on) {
                regs().OUT[n].CTL = plain | Doepctl::stall.mask;
                stalls_ = stalls_ + 1u;
            } else {
                regs().OUT[n].CTL = (plain & ~Doepctl::stall.mask) | Doepctl::sd0pid.mask;
            }
        }
    }

    /// Whether a direction of an endpoint is halted: its STALL bit.
    static bool stalled(uint8_t address) {
        const uint8_t n = usb_ep_number(address);
        if (n >= endpoint_count) {
            return false;
        }
        return usb_ep_is_in(address) ? (regs().IN[n].CTL & Diepctl::stall.mask) != 0u
                                     : (regs().OUT[n].CTL & Doepctl::stall.mask) != 0u;
    }

    /**
     * ONE packet offered on an IN endpoint: the transfer programmed for
     * exactly one packet, the endpoint enabled with its NAK cleared, and the
     * bytes pushed into its own FIFO - or held in the driver's buffer and
     * pushed by the FIFO-empty interrupt when the FIFO has no room, which is
     * why the contract's "copied before this returns" holds either way. An
     * empty span is the zero-length packet, which needs no FIFO write.
     * `held` on a data endpoint whose STALL stands: the packet laid down
     * under it, the release offering it. Refused for an endpoint not
     * claimed or a packet past its maximum, which the stack never asks. On
     * endpoint zero the stores lie between two reads of STUPCNT and the
     * push after them (the file header): `overtaken` when a setup packet
     * the vector has not served stands before or after, the NAK set back.
     */
    static UsbSubmit submit_in(uint8_t number, std::span<const uint8_t> data) {
        if (number >= endpoint_count || data.size() > in_mps_[number] || (number != 0u && !in_active_[number])) {
            return UsbSubmit::refused;
        }
        const uint32_t size = static_cast<uint32_t>(data.size());
        if (number == 0u) {
            if (setup_standing()) {
                return UsbSubmit::overtaken;
            }
            regs().IN[0].TSIZ = Dieptsiz::pktcnt.of(1) | size;
            regs().IN[0].CTL |= Diepctl::epena.mask | Diepctl::cnak.mask;
            if (setup_standing()) {
                regs().IN[0].CTL |= Diepctl::snak.mask;   // withdraw_control() empties it at the report
                return UsbSubmit::overtaken;
            }
            load(0, data.data(), size);
            return UsbSubmit::offered;
        }
        regs().IN[number].TSIZ = Dieptsiz::pktcnt.of(1) | size;
        regs().IN[number].CTL |= Diepctl::epena.mask | Diepctl::cnak.mask;
        load(number, data.data(), size);
        return (regs().IN[number].CTL & Diepctl::stall.mask) != 0u ? UsbSubmit::held : UsbSubmit::offered;
    }

    /**
     * ONE packet's reception armed. On a data endpoint a credit, eight at
     * most: an idle endpoint is programmed at the vector's next entry for
     * every credit then held, a running one at its transfer's completion, so
     * a run of packets crosses with no NAK in between (the file header);
     * `held` while its STALL stands (the credit kept, the release lifting
     * it). Refused past the eight credits, which the class's
     * count never asks, and for an endpoint not claimed. Endpoint zero takes
     * no credit: its transfer-size register has one packet-count bit and a
     * seven-bit byte count, so one packet is all it can be, STUPCNT
     * re-stated at three in the same store, the stores between two reads of
     * it (the file header): `overtaken` as submit_in()'s. That store blinds
     * the second read to a setup packet landing between the first read and
     * it (its count re-stated over); what the reception then armed can take
     * is the newer request's data, which the device keeps as that request's,
     * or an empty packet it drops - and the core's STUP flag still reports
     * the setup packet at the next entry.
     */
    static UsbSubmit submit_out(uint8_t number, uint16_t max) {
        if (number >= endpoint_count || max > max_packet || (number != 0u && !out_active_[number])) {
            return UsbSubmit::refused;
        }
        if (number == 0u) {
            if (setup_standing()) {
                return UsbSubmit::overtaken;
            }
            regs().OUT[0].TSIZ = Doeptsiz0::stupcnt.of(3) | Doeptsiz0::pktcnt.of(1) | max;
            regs().OUT[0].CTL |= Doepctl::epena.mask | Doepctl::cnak.mask;
            if (setup_standing()) {
                regs().OUT[0].CTL |= Doepctl::snak.mask;
                return UsbSubmit::overtaken;
            }
            return UsbSubmit::offered;
        }
        if (out_credits_[number] >= out_slots) {
            return UsbSubmit::refused;
        }
        out_credits_[number] = static_cast<uint8_t>(out_credits_[number] + 1u);
        if ((regs().OUT[number].CTL & Doepctl::epena.mask) == 0u) {
            // An idle endpoint: its transfer is programmed at the vector's
            // next entry, once every credit of this arming is in (the file
            // header), the entry raised here once for all of them.
            if (owed_ == 0u) {
                Interrupts::set_pending(C::irq);
            }
            owed_ = static_cast<uint16_t>(owed_ | (1u << number));
        }
        return (regs().OUT[number].CTL & Doepctl::stall.mask) != 0u ? UsbSubmit::held : UsbSubmit::offered;
    }

    /// The last packet that came on the endpoint - copied out of the shared
    /// FIFO when it was popped, so it stands until the next report of a
    /// packet on that endpoint.
    static std::span<const uint8_t> out_data(uint8_t number) {
        if (number >= endpoint_count) {
            return {};
        }
        return {out_buf_[number], out_length_[number]};
    }

    /// Bytes of a received packet copied on: out_data() lies in the driver's
    /// own buffer, in SRAM, which memcpy reads at any alignment.
    static void copy_out_data(uint8_t* to, const uint8_t* from, size_t n) { memcpy(to, from, n); }

    /// The last SETUP's eight bytes, as the vector popped them.
    static UsbSetup setup() {
        return UsbSetup{.request_type = static_cast<uint8_t>(setup_words_[0]),
                        .request = static_cast<uint8_t>(setup_words_[0] >> 8),
                        .value = static_cast<uint16_t>(setup_words_[0] >> 16),
                        .index = static_cast<uint16_t>(setup_words_[1]),
                        .length = static_cast<uint16_t>(setup_words_[1] >> 16)};
    }

    /**
     * What happened since the last call, acknowledged: GINTSTS read once and
     * its bus events (the rare ones, tested together) acknowledged, the
     * receive FIFO drained up to and including its first data packet, and
     * the endpoint interrupts served through DAINT, lowest number first.
     * ONE DATA PACKET A REPORT: the report carries one completion bit per
     * endpoint and direction and out_data() one copy per endpoint, so a
     * receive FIFO that still holds an entry after the packet ends the call
     * with `more`, and the device takes the next report at once, after it
     * has read the first (the file header). Never in the report: the cable's
     * supply (the pad given away), a packet lost after its handshake (none
     * is: the core NAKs a packet the FIFO has no room for), and a fault (a
     * run-out is a refused configuration). Called by the device's vector
     * body (isr()) and from nowhere else; nothing masked.
     */
    [[gnu::always_inline]] static UsbReport take_events() {
        UsbReport ev{};
        if (owed_ != 0u) [[unlikely]] {
            program_owed();
        }
        const uint32_t sts = regs().GINTSTS & regs().GINTMSK;
        if ((sts & bus_events) != 0u) [[unlikely]] {
            ev.events = take_bus_events(sts);
        }
        if (ep0_out_held_) {
            // Endpoint zero's packet a release popped (take_entry()): this
            // report's one packet on the endpoint; what stands behind it in
            // the receive FIFO comes in the next report.
            ep0_out_held_ = false;
            ev.out_done = 1u;
            if ((sts & Gintsts::rxflvl.mask) != 0u) {
                ev.raise(UsbEvent::more);
            }
        } else if ((sts & Gintsts::rxflvl.mask) != 0u) {
            const uint8_t n = drain_receive_fifo();
            if (n != no_packet) {
                ev.out_done = static_cast<uint16_t>(1u << n);
                if ((regs().GINTSTS & Gintsts::rxflvl.mask) != 0u) {
                    ev.raise(UsbEvent::more);
                }
            }
        }
        if ((regs().GINTSTS & (Gintsts::iepint.mask | Gintsts::oepint.mask)) != 0u) {
            const uint32_t added = serve_endpoints();
            ev.in_done = static_cast<uint16_t>(added);
            ev.events = static_cast<uint8_t>(ev.events | static_cast<uint8_t>(added >> 16));
        }
        return ev;
    }

    // ---- the bench verbs --------------------------------------------------------------
    /// The PHY clock stopped and HCLK gated inside the core (22.8): legal
    /// only while the bus is suspended or no session is valid. At the host's
    /// resume the core starts both clocks by itself (22.8), and the vector
    /// takes the two bits back, which the register leaves to the application
    /// (22.16.5); the device's own wake-up is signalled with the clocks
    /// running, so the caller takes them back before remote_wakeup(). A
    /// bench suite's verb, main context: PCGCCTL is the core's, so it is
    /// written inside the LineGuard this takes.
    static void gate_clocks(bool on) {
        LineGuard line;
        regs().PCGCCTL = (regs().PCGCCTL & ~clocks_held) | (on ? clocks_held : 0u);
    }
    /// Remote wake-up signalling, raised here and lowered by the caller 1
    /// to 15 ms later (22.16.4, RWUSIG), only while suspended and only when
    /// the host enabled remote wake-up - which the device acknowledges
    /// without recording (docs/design/usb.md, "Not covered yet"). A bench
    /// verb, main context, inside the LineGuard it takes.
    static void remote_wakeup(bool on) {
        LineGuard line;
        if (on) {
            regs().DCTL |= Dctl::rwusig.mask;
        } else {
            regs().DCTL &= ~Dctl::rwusig.mask;
        }
    }

    // ---- readbacks, main context -------------------------------------------------------
    /// The address this driver last wrote - never the field, which does not
    /// read back (ES0287 2.12.6).
    static uint8_t address() { return address_; }
    /// DCTL.SDIS clear: the pull-up offered (the core's bus clock open).
    static bool pulled_up() { return (regs().DCTL & Dctl::sdis.mask) == 0u; }
    /// Whether the core's bus clock is open: its registers read as the
    /// core's only while it is.
    static bool clocked() { return C::bus_clock(); }
    static bool suspended() { return (regs().DSTS & Dsts::suspsts.mask) != 0u; }
    /// The core's erratic-error flag: what turns an early suspend into a
    /// condition only a soft disconnect recovers from (22.16.4).
    static bool erratic_error() { return (regs().DSTS & Dsts::eerr.mask) != 0u; }
    /// DSTS.ENUMSPD, 3 for the full speed this core comes up at.
    static uint8_t enumerated_speed() {
        return static_cast<uint8_t>(Dsts::enumspd.in(regs().DSTS));
    }
    /// The frame number of the last start-of-frame the host sent - one a
    /// millisecond while the bus is awake.
    static uint16_t frame() {
        return static_cast<uint16_t>(Dsts::fnsof.in(regs().DSTS));
    }
    /// Whether the core believes a B-session is valid - with the VBUS pad
    /// given away a forced yes, not a measurement.
    static bool session_valid() {
        return (regs().GOTGCTL & Gotgctl::bsvld.mask) != 0u;
    }
    /// GINTSTS.CMOD: 0 in device mode.
    static bool in_device_mode() { return (regs().GINTSTS & Gintsts::cmod.mask) == 0u; }
    /// The core's product identifier, a plain readback that proves the
    /// block is clocked and out of reset.
    static uint32_t core_id() { return regs().CID; }
    static bool phy_suspended() { return (regs().PCGCCTL & Pcgcctl::physusp.mask) != 0u; }
    /// DOEPTSIZ0.STUPCNT: the setup packets endpoint zero may still take
    /// before the vector re-arms it (three at rest, the file header).
    static uint8_t setup_count() {
        return static_cast<uint8_t>(Doeptsiz0::stupcnt.in(regs().OUT[0].TSIZ));
    }
    /// How much of the FIFO RAM is spoken for: the receive FIFO, endpoint
    /// zero's and every claim configure_endpoint has served.
    static uint16_t fifo_words_used() { return next_fifo_; }
    /// The vector's counters, one writer each (the vector, or a lifecycle
    /// verb with the line disabled), read as snapshots.
    static uint32_t rx_entries() { return rx_entries_; }
    static uint32_t fifo_waits() { return fifo_waits_; }
    static uint32_t stalls() { return stalls_; }
    static uint32_t timeouts() { return timeouts_; }
    static uint32_t setup_overruns() { return setup_overruns_; }
    static uint32_t early_suspends() { return early_suspends_; }
    static uint32_t mode_mismatches() { return mode_mismatches_; }
    static uint32_t sessions() { return sessions_; }
    static uint32_t otg_events() { return otg_events_; }
    /// How many times the core has reported the end of a bus reset - once
    /// per enumeration the host drives.
    static uint32_t enumerations() { return enumerations_; }
    /// Waits of 22.17.6's disabling sequences that ran their bound out (a
    /// NAK, the global OUT NAK or an endpoint's disable the core never
    /// confirmed): zero on a core that answers.
    static uint32_t disable_runouts() { return disable_runouts_; }
    /// The core's state at the last such run-out, all zero while none has
    /// happened. A snapshot, read once the release is over.
    static OtgRunOut last_runout() { return last_runout_; }
    /// Every run-out of the last release that had an endpoint to disable, in
    /// the order they came, the first eight: a core of four endpoint numbers
    /// has eight waits at most in a release, the receive FIFO's flush and the
    /// global OUT NAK among them; the larger ones have more.
    static std::span<const OtgRunOut> release_runouts() { return {release_runouts_, release_runout_count_}; }
    /// OUT packets of released endpoints popped and dropped while their
    /// endpoints were being disabled.
    static uint32_t released_packets() { return released_packets_; }
    /// Control answers the host stopped waiting for, withdrawn from IN
    /// endpoint zero at the next setup packet (withdraw_control()).
    static uint32_t stale_answers() { return stale_answers_; }
    /// IN tokens the host sent to a data endpoint whose transmit FIFO was
    /// empty (ITTXFE, seen at the endpoint's next completion): the times the
    /// host asked before the next packet was there. One flag a completion,
    /// so several such tokens between two completions count once.
    static uint32_t in_empty_tokens() { return in_empty_tokens_; }
    /// How many packets an OUT endpoint's current transfer still holds room
    /// for - the credit the host may spend before the next NAK.
    static uint8_t out_armed(uint8_t number) { return number < endpoint_count ? out_armed_[number] : 0u; }
    /// The credits a class holds on an OUT endpoint: the submit_out() calls
    /// not yet answered with a packet.
    static uint8_t out_credits(uint8_t number) {
        return number < endpoint_count ? *static_cast<const volatile uint8_t*>(&out_credits_[number]) : 0u;
    }

private:
    /// GRSTCTL.TXFNUM's "every transmit FIFO" code (22.16.2).
    static constexpr uint8_t flush_all_fifos = 0x10;
    static constexpr uint8_t no_packet = 0xFF;
    /// The PHY clock stopped and HCLK gated inside the core (PCGCCTL).
    static constexpr uint32_t clocks_held = Pcgcctl::stppclk.mask | Pcgcctl::gatehclk.mask;

    /// The interrupts take_events() acknowledges as bus events, tested
    /// together before any of them is looked at.
    static constexpr uint32_t bus_events = Gintsts::usbrst.mask | Gintsts::enumdne.mask |
                                           Gintsts::esusp.mask | Gintsts::usbsusp.mask |
                                           Gintsts::wkupint.mask | Gintsts::srqint.mask |
                                           Gintsts::otgint.mask | Gintsts::mmis.mask;

    /// A bounded spin on a core flag: at the slowest legal AHB rate the
    /// longest of these (a FIFO flush, eight clocks; a transaction ending on
    /// the wire, some 50 us) is far inside it, so this bound is a hardware
    /// fault and not a slow answer.
    static constexpr uint32_t flag_spins = 200'000u;
    /// Every flag of an IN and of an OUT endpoint that a one clears, but for
    /// those of the core's own DMA, which stay zero without it and are reserved
    /// on the OTG_FS.
    static constexpr uint32_t in_endpoint_flags =
        Diepint::reg.bits(Access::rc_w1) & ~(Diepint::ahberr.mask | Diepint::txfifoudrn.mask);
    static constexpr uint32_t out_endpoint_flags =
        Doepint::xfrc.mask | Doepint::epdisd.mask | Doepint::stup.mask | Doepint::otepdis.mask |
        Doepint::stsphsrx.mask | (C::high_speed_core ? Doepint::b2bstup.mask : 0u) | Doepint::outpkterr.mask |
        Doepint::berr.mask | Doepint::nak.mask;

    /// A setup packet the vector has not served stands: STUPCNT below the
    /// three the vector re-arms at every setup packet it serves (22.17.6:
    /// the core counts it down as it takes one).
    [[gnu::always_inline]] static bool setup_standing() {
        return (regs().OUT[0].TSIZ & Doeptsiz0::stupcnt.mask) != Doeptsiz0::stupcnt.of(3);
    }

    /// The core back in reset and its bus clock closed.
    static void give_back() {
        C::reset();
        C::bus_clock(false);
    }

    static bool wait_ahb_idle() {
        for (uint32_t spins = 0; spins < flag_spins; ++spins) {
            if ((regs().GRSTCTL & Grstctl::ahbidl.mask) != 0u) {
                return true;
            }
        }
        return false;
    }

    /// The core's own soft reset: every state machine and every FIFO
    /// pointer back to the reset state, the CSR bits the AHB domain owns
    /// cleared. The bit clears itself when it is done.
    static bool core_reset() {
        if (!wait_ahb_idle()) {
            return false;
        }
        regs().GRSTCTL |= Grstctl::csrst.mask;
        for (uint32_t spins = 0; spins < flag_spins; ++spins) {
            if ((regs().GRSTCTL & Grstctl::csrst.mask) == 0u) {
                return wait_ahb_idle();
            }
        }
        return false;
    }

    static bool flush_tx(uint8_t fifo_number) {
        if (!wait_ahb_idle()) {
            return false;
        }
        regs().GRSTCTL = Grstctl::txfnum.of(fifo_number) | Grstctl::txfflsh.mask;
        for (uint32_t spins = 0; spins < flag_spins; ++spins) {
            if ((regs().GRSTCTL & Grstctl::txfflsh.mask) == 0u) {
                return true;
            }
        }
        return false;
    }

    static bool flush_rx() {
        if (!wait_ahb_idle()) {
            return false;
        }
        regs().GRSTCTL = Grstctl::rxfflsh.mask;
        for (uint32_t spins = 0; spins < flag_spins; ++spins) {
            if ((regs().GRSTCTL & Grstctl::rxfflsh.mask) == 0u) {
                return true;
            }
        }
        return false;
    }

    /// Everything below the mode: the PHY clock, the FIFO map, the endpoint
    /// registers at rest, the vector's words, the interrupts at the block.
    static bool device_init() {
        // The PHY clock started, whatever a previous program's power saving
        // left in it (22.16.5), and the transmit FIFO map wiped: every
        // DIEPTXFx comes out of reset pointing at a slice of the RAM this
        // driver's own map does not use, and a stale entry is a second FIFO
        // at an address the receive one already owns.
        regs().PCGCCTL &= ~clocks_held;
        for (uint8_t f = 0; f + 1u < endpoint_count; ++f) {
            regs().DIEPTXF[f] = 0;
        }
        // Full speed, address 0, no non-zero-length status handshake; what no
        // field names keeps its reset value.
        regs().DCFG = (regs().DCFG & ~(Dcfg::dspd.mask | Dcfg::nzlsohsk.mask | Dcfg::dad.mask | Dcfg::pfivl.mask)) |
                      Dcfg::dspd.of(Regs::dspd_full_speed_internal_phy);
        address_ = 0;

        if (!flush_tx(flush_all_fifos) || !flush_rx()) {
            return false;
        }
        for (uint8_t n = 0; n < endpoint_count; ++n) {
            regs().IN[n].CTL = 0;
            regs().IN[n].TSIZ = 0;
            regs().IN[n].INT = in_endpoint_flags;
            regs().OUT[n].CTL = 0;
            regs().OUT[n].TSIZ = 0;
            regs().OUT[n].INT = out_endpoint_flags;
            in_active_[n] = false;
            out_active_[n] = false;
            in_pending_[n] = 0;
            out_credits_[n] = 0;
            out_armed_[n] = 0;
            out_length_[n] = 0;
        }
        in_mps_[0] = max_packet;
        out_mps_[0] = max_packet;
        ep0_out_held_ = false;
        resetting_ = false;
        owed_ = 0;
        arm_setup();   // STUPCNT at the three every hand-over reads it against, before the first bus reset too
        regs().DIEPMSK = 0;
        regs().DOEPMSK = 0;
        regs().DAINTMSK = 0;
        regs().DIEPEMPMSK = 0;

        regs().GRXFSIZ = rx_words;
        regs().DIEPTXF0 = Dieptxf::ineptxfd.of(ep0_tx_words) | rx_words;
        next_fifo_ = static_cast<uint16_t>(rx_words + ep0_tx_words);

        // The session the store above began stands: sessions() counts it.
        regs().GINTSTS = Gintsts::reg.bits(Access::rc_w1) &
                         ~(Gintsts::srqint.mask | (C::high_speed_core ? 0u : Gintsts::datafsusp.mask));
        regs().GINTMSK = Gintmsk::usbrst.mask | Gintmsk::enumdnem.mask | Gintmsk::esuspm.mask |
                           Gintmsk::usbsuspm.mask | Gintmsk::wuim.mask | Gintmsk::rxflvlm.mask |
                           Gintmsk::iepint.mask | Gintmsk::oepint.mask | Gintmsk::srqim.mask |
                           Gintmsk::otgint.mask | Gintmsk::mmism.mask;
        // TXFELVL: the empty-level interrupt means COMPLETELY empty, so a
        // whole packet is known to fit when it fires.
        regs().GAHBCFG = Gahbcfg::txfelvl.mask | Gahbcfg::gintmsk.mask;
        return true;
    }

    /// The report's bus events, acknowledged, as UsbEvent bits: the reset
    /// answered as 22.17.5 asks, the enumeration's end, the early suspend,
    /// the suspend and the resume, and the OTG and mode flags counted. Out
    /// of line: the bulk path never enters it.
    [[gnu::noinline]] static uint8_t take_bus_events(uint32_t sts) {
        UsbReport ev{};
        if ((sts & Gintsts::usbrst.mask) != 0u) {
            regs().GINTSTS = Gintsts::usbrst.mask;
            on_bus_reset();
            ev.raise(UsbEvent::reset);
        }
        if ((sts & Gintsts::enumdne.mask) != 0u) {
            regs().GINTSTS = Gintsts::enumdne.mask;
            on_enumeration_done();
        }
        if ((sts & Gintsts::esusp.mask) != 0u) {
            regs().GINTSTS = Gintsts::esusp.mask;
            early_suspends_ = early_suspends_ + 1u;
        }
        if ((sts & Gintsts::usbsusp.mask) != 0u) {
            regs().GINTSTS = Gintsts::usbsusp.mask;
            ev.raise(UsbEvent::suspend);
        }
        if ((sts & Gintsts::wkupint.mask) != 0u) {
            regs().GINTSTS = Gintsts::wkupint.mask;
            start_clocks();   // a stop left standing would act again at the next suspend
            ev.raise(UsbEvent::resume);
        }
        if ((sts & Gintsts::srqint.mask) != 0u) {
            regs().GINTSTS = Gintsts::srqint.mask;
            sessions_ = sessions_ + 1u;
        }
        if ((sts & Gintsts::otgint.mask) != 0u) {
            regs().GOTGINT = static_cast<uint32_t>(regs().GOTGINT);   // rc_w1, every flag at once
            otg_events_ = otg_events_ + 1u;
        }
        if ((sts & Gintsts::mmis.mask) != 0u) {
            regs().GINTSTS = Gintsts::mmis.mask;
            mode_mismatches_ = mode_mismatches_ + 1u;
        }
        return ev.events;
    }

    /// The core's clocks running again after gate_clocks(true), if it was
    /// called: a load and a test when it was not.
    static void start_clocks() {
        if ((regs().PCGCCTL & clocks_held) != 0u) {
            regs().PCGCCTL &= ~clocks_held;
        }
    }

    /// The reset the host drives, answered as 22.17.5's "endpoint
    /// initialization on USB reset" asks: every OUT endpoint NAKing, the
    /// two endpoint-zero interrupts unmasked, the transmit FIFOs flushed and
    /// the setup reception armed. The device follows, in the same pass, with
    /// withdraw_control(), the address zero and deconfigure_endpoints().
    static void on_bus_reset() {
        resetting_ = true;   // the device's release follows in this pass
        regs().DCTL &= ~Dctl::rwusig.mask;
        (void)flush_tx(flush_all_fifos);
        for (uint8_t n = 0; n < endpoint_count; ++n) {
            regs().IN[n].INT = in_endpoint_flags;
            regs().OUT[n].INT = out_endpoint_flags;
            regs().OUT[n].CTL |= Doepctl::snak.mask;
            in_pending_[n] = 0;
            out_credits_[n] = 0;
            out_armed_[n] = 0;
            out_length_[n] = 0;
        }
        ep0_out_held_ = false;
        owed_ = 0;
        regs().DIEPEMPMSK = 0;
        regs().DAINTMSK = (1u << 0) | (1u << 16);
        regs().DOEPMSK =
            Doepmsk::stupm.mask | Doepmsk::xfrcm.mask | Doepmsk::otepdm.mask | Doepmsk::epdm.mask;
        regs().DIEPMSK = Diepmsk::xfrcm.mask | Diepmsk::tom.mask | Diepmsk::epdm.mask;
        set_address(0);
        arm_setup();
    }

    /// The end of the reset: the speed is known and endpoint zero takes its
    /// maximum packet size (22.17.5, "on enumeration completion").
    static void on_enumeration_done() {
        regs().IN[0].CTL &= ~Diepctl::mpsiz.mask;   // code 0 = 64 bytes
        in_mps_[0] = max_packet;
        out_mps_[0] = max_packet;
        arm_setup();
        enumerations_ = enumerations_ + 1u;
    }

    /// Endpoint zero armed for up to three back-to-back SETUP packets. The
    /// endpoint need not be ENABLED for this: with STUPCNT non-zero the core
    /// takes SETUP packets whatever the NAK and enable bits say (22.17.6).
    static void arm_setup() {
        regs().OUT[0].TSIZ = Doeptsiz0::stupcnt.of(3) | Doeptsiz0::pktcnt.of(1) | 24u;
    }

    /// The idle OUT endpoints submit_out() left owed, each programmed for
    /// every credit its arming handed over (the file header): the first
    /// thing of the entry the arming pended. Out of line: the bulk path
    /// pays a load and a test.
    [[gnu::noinline]] static void program_owed() {
        uint16_t owed = owed_;
        owed_ = 0;
        while (owed != 0u) {
            const uint8_t n = static_cast<uint8_t>(std::countr_zero(owed));
            owed = static_cast<uint16_t>(owed & (owed - 1u));
            rearm_out(n);
        }
    }

    /// The transfer an idle OUT endpoint is given: as many packets as stand
    /// armed. Nothing to do while one is running - the core is already
    /// taking packets, and the transfer-size register may not be touched
    /// while EPENA stands. The size counts each packet up to the word's
    /// boundary (22.17.6, the OUT transfers' application requirements).
    static void rearm_out(uint8_t n) {
        if (n == 0u || out_credits_[n] == 0u || (regs().OUT[n].CTL & Doepctl::epena.mask) != 0u) {
            return;
        }
        const uint32_t packets = out_credits_[n];
        regs().OUT[n].TSIZ = Doeptsiz::pktcnt.of(packets) | (packets * ((out_mps_[n] + 3u) & ~3u));
        regs().OUT[n].CTL |= Doepctl::epena.mask | Doepctl::cnak.mask;
        out_armed_[n] = static_cast<uint8_t>(packets);
    }

    /// A packet's bytes into IN endpoint n's FIFO when it has room, held in
    /// the driver's buffer and pushed by the FIFO-empty interrupt when it has
    /// not (the endpoint's FIFO holds one whole packet, and one packet is in
    /// flight at a time, so a fresh packet finds room in practice:
    /// fifo_waits() counts the exceptions).
    static void load(uint8_t n, const uint8_t* src, uint32_t size) {
        if (size == 0u) {
            return;   // a zero-length packet needs no FIFO write at all
        }
        const uint32_t words = (size + 3u) / 4u;
        if ((regs().IN[n].DTXFSTS & Dtxfsts::ineptfsav.mask) >= words) {
            push(n, src, size);
        } else {
            memcpy(in_buf_[n], src, size);
            in_pending_[n] = static_cast<uint16_t>(size);
            regs().DIEPEMPMSK |= 1u << n;
            fifo_waits_ = fifo_waits_ + 1u;
        }
    }

    /// An enabled IN endpoint put in NAK, the packet left in its FIFO, and
    /// the core's word waited for that it sends nothing more (22.17.6: it may
    /// still transmit between SNAK and the INEPNE flag). A transfer that ends
    /// instead clears EPENA, which ends the wait; the bound is flag_spins.
    /// False when the bound ran out; true at once for an endpoint not enabled
    /// or already NAKing (endpoint zero after a setup packet).
    static bool quiet_in(uint8_t n, bool drain = false) {
        Word& ctl = regs().IN[n].CTL;
        const uint32_t was = ctl;
        if ((was & Diepctl::epena.mask) == 0u || (was & Diepctl::naksts.mask) != 0u) {
            return true;
        }
        regs().IN[n].INT = Diepint::inepne.mask;   // one left by an earlier NAK is not this one's answer
        ctl = (was & ~(Diepctl::epena.mask | Diepctl::epdis.mask)) | Diepctl::snak.mask;
        return wait_for(
            [n, &ctl] {
                return (regs().IN[n].INT & Diepint::inepne.mask) != 0u || (ctl & Diepctl::epena.mask) == 0u;
            },
            drain);
    }

    /// Until `done()`, flag_spins polls at most; false when it never came.
    /// With `drain` - a release of the endpoints - every turn that finds the
    /// receive FIFO not empty pops its top entry (take_entry()): whatever the
    /// core waits to have taken before it confirms a NAK or a disable is
    /// taken, a packet that landed after SGONAK and before GONAKEFF (22.17.6
    /// says the core may write one) among them.
    template <typename Done>
    static bool wait_for(Done done, bool drain) {
        for (uint32_t spins = 0; spins < flag_spins; ++spins) {
            if (done()) {
                return true;
            }
            if (drain && (regs().GINTSTS & Gintsts::rxflvl.mask) != 0u) {
                take_entry(regs().GRXSTSP);
            }
        }
        return done();
    }

    /// A wait of a disabling sequence that ran its bound out: counted, and
    /// the core's state at that moment kept for last_runout() - which wait,
    /// which endpoint, GINTSTS, the endpoint's control and flag words, DSTS,
    /// and the receive FIFO's top status word read without popping it
    /// (GRXSTSR, 22.16.2), 0 with the FIFO empty. A halt's, in_nak, belongs
    /// to no release and stays out of release_runouts().
    static void runout(OtgWait wait, uint8_t n, uint32_t ctl, uint32_t flags) {
        disable_runouts_ = disable_runouts_ + 1u;
        const uint32_t sts = regs().GINTSTS;
        last_runout_ = OtgRunOut{.wait = wait, .endpoint = n, .gintsts = sts, .ctl = ctl, .flags = flags,
                                 .dsts = regs().DSTS,
                                 .rx_top = (sts & Gintsts::rxflvl.mask) != 0u ? regs().GRXSTSR : 0u};
        if (wait != OtgWait::in_nak && release_runout_count_ < max_release_runouts) {
            release_runouts_[release_runout_count_] = last_runout_;
            release_runout_count_ = static_cast<uint8_t>(release_runout_count_ + 1u);
        }
    }

    /// An enabled IN endpoint disabled by 22.17.6's "Transfer Stop
    /// Programming for IN endpoints": EPDIS (with SNAK) and EPDISD waited for
    /// - the core clears EPENA with it - the FIFO flushed by the caller. The
    /// chapter's other sequence, "IN endpoint disable", waits first for the
    /// NAK to be effective (INEPNE), which no chip has been seen to answer
    /// without an IN token, and a host not reading the endpoint, or no host
    /// at all, sends none; a release keeps nothing of the endpoint's packet,
    /// so the transfer-stop form, which has no such wait, serves every
    /// release. A wait that runs out is counted and
    /// recorded; the control word is cleared either way.
    static void disable_in(uint8_t n) {
        Word& ctl = regs().IN[n].CTL;
        if ((ctl & Diepctl::epena.mask) != 0u) {
            regs().IN[n].INT = Diepint::epdisd.mask;
            ctl = (ctl & ~(Diepctl::epena.mask | Diepctl::epdis.mask)) | Diepctl::epdis.mask |
                  Diepctl::snak.mask;
            if (!wait_disabled(ctl, regs().IN[n].INT, Diepint::epdisd.mask, true)) {
                runout(OtgWait::in_disable, n, ctl, regs().IN[n].INT);
            }
        }
        regs().IN[n].INT = in_endpoint_flags;
        ctl = 0;
    }

    /// Until the endpoint's EPDISD flag rises or its EPENA falls, flag_spins
    /// polls at most, draining the receive FIFO meanwhile where `drain`
    /// (wait_for()); false when neither happened.
    static bool wait_disabled(Word& ctl, Word& flags, uint32_t epdisd, bool drain) {
        return wait_for([&ctl, &flags, epdisd] { return (flags & epdisd) != 0u || (ctl & Diepctl::epena.mask) == 0u; },
                        drain);
    }

    /// Every enabled OUT endpoint but zero disabled under the global OUT
    /// NAK, 22.17.6's "Disabling an OUT endpoint": SGONAK; GONAKEFF waited
    /// for - it rises when the NAK pattern is popped from the receive FIFO,
    /// so the entries ahead of it are popped here (take_entry()); each
    /// endpoint's EPDIS with SNAK and its EPDISD waited for, the receive FIFO
    /// drained meanwhile; CGONAK. Nothing at all when none is enabled.
    ///
    /// `stopping` - the pull-up down or the bus in reset - is the chapter's
    /// "Transfer Stop Programming for OUT endpoints": the receive FIFO
    /// flushed first (RXFFLSH, its bounded wait), then the same global OUT
    /// NAK and disables; nothing of a released configuration or a detached
    /// host is worth keeping then.
    static void release_out_endpoints(bool stopping) {
        bool any = false;
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            any = any || (regs().OUT[n].CTL & Doepctl::epena.mask) != 0u;
        }
        if (any) {
            if (stopping && !flush_rx()) {
                runout(OtgWait::rx_flush, 0, regs().GRSTCTL, 0);
            }
            regs().DCTL |= Dctl::sgonak.mask;
            if (!wait_for([] { return (regs().GINTSTS & Gintsts::gonakeff.mask) != 0u; }, true)) {
                runout(OtgWait::out_nak, 0, regs().DCTL, 0);
            }
            for (uint8_t n = 1; n < endpoint_count; ++n) {
                Word& ctl = regs().OUT[n].CTL;
                if ((ctl & Doepctl::epena.mask) == 0u) {
                    continue;
                }
                regs().OUT[n].INT = Doepint::epdisd.mask;
                ctl = (ctl & ~(Doepctl::epena.mask | Doepctl::epdis.mask)) | Doepctl::epdis.mask |
                      Doepctl::snak.mask;
                if (!wait_disabled(ctl, regs().OUT[n].INT, Doepint::epdisd.mask, true)) {
                    runout(OtgWait::out_disable, n, ctl, regs().OUT[n].INT);
                }
            }
            regs().DCTL |= Dctl::cgonak.mask;
        }
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            regs().OUT[n].INT = out_endpoint_flags;
            regs().OUT[n].CTL = 0;
        }
    }

    /// A control answer the host stopped waiting for, withdrawn: IN endpoint
    /// zero disabled by 22.17.6's "Transfer Stop Programming for IN
    /// endpoints" - EPDIS (with SNAK) and EPDISD waited for, the sequence the
    /// chapter gives for "an interrupt from the host, typically a reset",
    /// which waits for no IN token - its FIFO flushed, a held packet dropped
    /// (withdraw_control()). Not the "IN endpoint disable" form, whose first
    /// wait (INEPNE) no chip has been seen to answer without an IN token: at
    /// a bus reset no token can come, and should it want one the wait would
    /// run out in the vector. No drain:
    /// the vector is between the report and the device's answer, and the
    /// next entry is the next report's.
    static void withdraw_answer() {
        Word& ctl = regs().IN[0].CTL;
        if ((ctl & Diepctl::epena.mask) != 0u) {
            regs().IN[0].INT = Diepint::epdisd.mask;
            ctl = (ctl & ~(Diepctl::epena.mask | Diepctl::epdis.mask)) | Diepctl::epdis.mask |
                  Diepctl::snak.mask;
            if (!wait_disabled(ctl, regs().IN[0].INT, Diepint::epdisd.mask, false)) {
                runout(OtgWait::in_disable, 0, ctl, regs().IN[0].INT);
            }
        }
        regs().IN[0].INT = Diepint::epdisd.mask | Diepint::inepne.mask | Diepint::xfrc.mask;
        (void)flush_tx(0);
        in_pending_[0] = 0;
        regs().DIEPEMPMSK &= ~1u;
        stale_answers_ = stale_answers_ + 1u;
    }

    /// `len` bytes into an IN endpoint's FIFO, a 32-bit word a store, the
    /// tail's missing bytes sent as zeros - XFRSIZ, not the FIFO, is the
    /// packet's length. The source may be unaligned (a span into a
    /// descriptor, the ring from any byte on): a four-byte memcpy of a
    /// constant length is one load, which the Cortex-M4 does from any
    /// address of normal memory while CCR.UNALIGN_TRP is clear. The whole
    /// words go first and the last one to three bytes after them, and the
    /// loops test at the bottom: one taken branch a word.
    static void push(uint8_t n, const uint8_t* src, uint32_t len) {
        Word* window = &regs().DFIFO[n].DATA;
        C::hold(window);
        const uint8_t* const whole = src + (len & ~3u);
        uint32_t words = len / 4u;
        if (words != 0u) {
            do {
                uint32_t word;
                memcpy(&word, src, 4);
                *window = word;
                src += 4;
                --words;
            } while (words != 0u);
        }
        uint32_t left = len & 3u;
        if (left != 0u) {
            uint32_t word = 0;
            do {
                --left;
                word = (word << 8) | whole[left];
            } while (left != 0u);
            *window = word;
        }
    }

    /// `bytes` popped off the shared receive FIFO, the first `room` of them
    /// kept at `dst` (null with a `room` of 0). The whole packet is always
    /// popped, whatever is kept: a word left behind would put every later
    /// entry out of step.
    static void pop(uint8_t* dst, uint32_t room, uint32_t bytes) {
        Word& window = regs().DFIFO[0].DATA;
        const uint32_t kept = bytes < room ? bytes : room;
        uint32_t dropped = (bytes + 3u) / 4u - (kept + 3u) / 4u;
        const uint8_t* const whole = dst + (kept & ~3u);
        if (dst != whole) {
            do {
                const uint32_t word = window;
                memcpy(dst, &word, 4);
                dst += 4;
            } while (dst != whole);
        }
        uint32_t left = kept & 3u;
        if (left != 0u) {
            uint32_t word = window;
            do {
                *dst = static_cast<uint8_t>(word);
                ++dst;
                word >>= 8;
                --left;
            } while (left != 0u);
        }
        while (dropped != 0u) {
            const uint32_t word = window;
            (void)word;   // popped, and kept nowhere
            --dropped;
        }
    }

    /// The receive FIFO drained UP TO AND INCLUDING its first data packet,
    /// and no further (take_events()): the endpoint whose packet was taken,
    /// or no_packet when the FIFO emptied first. The bound is the FIFO's own
    /// depth in entries: a status word is one word, so no run of entries can
    /// be longer, and reading an empty receive FIFO is what the chapter calls
    /// undefined.
    static uint8_t drain_receive_fifo() {
        for (uint16_t entries = 0; entries < rx_words; ++entries) {
            if ((regs().GINTSTS & Gintsts::rxflvl.mask) == 0u) {
                return no_packet;
            }
            const uint32_t entry = regs().GRXSTSP;
            rx_entries_ = rx_entries_ + 1u;
            const uint8_t n = static_cast<uint8_t>(entry & Grxsts::epnum.mask);
            const uint32_t bytes = Grxsts::bcnt.in(entry);
            const uint32_t kind = Grxsts::pktsts.in(entry);
            if (kind == Pktsts::out_data) {
                if (n < endpoint_count) {
                    pop(out_buf_[n], max_packet, bytes);
                    out_length_[n] = static_cast<uint16_t>(bytes < max_packet ? bytes : max_packet);
                    if (out_credits_[n] != 0u) {
                        out_credits_[n] = static_cast<uint8_t>(out_credits_[n] - 1u);
                    }
                    if (out_armed_[n] != 0u) {
                        out_armed_[n] = static_cast<uint8_t>(out_armed_[n] - 1u);
                    }
                    return n;
                }
                pop(nullptr, 0, bytes);
                continue;
            }
            if (kind == Pktsts::setup_data) {
                // Always eight bytes; the last of a back-to-back run is the
                // one the device answers, and the last one stored is exactly
                // that.
                pop(reinterpret_cast<uint8_t*>(setup_words_), sizeof setup_words_, bytes);
                continue;
            }
            // Global OUT NAK, the setup stage done, the transfer done: no
            // payload, and the endpoint interrupt that follows each is where
            // they are acted on.
            pop(nullptr, 0, bytes);
        }
        return no_packet;
    }

    /// One receive FIFO entry popped by a release of the OUT endpoints
    /// (release_out_endpoints()), before the global OUT NAK pattern: a
    /// SETUP's bytes kept where the vector keeps them (its STUP flag still
    /// stands and the vector reports it), endpoint zero's data kept in its
    /// buffer and reported by the vector's next report (the line pended for
    /// it), a released endpoint's data dropped and counted, an entry with no
    /// payload taken.
    static void take_entry(uint32_t entry) {
        rx_entries_ = rx_entries_ + 1u;
        const uint8_t n = static_cast<uint8_t>(entry & Grxsts::epnum.mask);
        const uint32_t bytes = Grxsts::bcnt.in(entry);
        const uint32_t kind = Grxsts::pktsts.in(entry);
        if (kind == Pktsts::setup_data) {
            pop(reinterpret_cast<uint8_t*>(setup_words_), sizeof setup_words_, bytes);
        } else if (kind == Pktsts::out_data && n == 0u) {
            pop(out_buf_[0], max_packet, bytes);
            out_length_[0] = static_cast<uint16_t>(bytes < max_packet ? bytes : max_packet);
            ep0_out_held_ = true;
            Interrupts::set_pending(C::irq);   // the vector's next pass reports it
        } else {
            pop(nullptr, 0, bytes);
            if (kind == Pktsts::out_data) {
                released_packets_ = released_packets_ + 1u;
            }
        }
    }

    /// The endpoint interrupts through DAINT, each set bit visited once,
    /// lowest first: the IN completions in the low half of the answer, a
    /// setup packet as UsbEvent::setup above them - one value returned, so
    /// the report stays a local of the device's pass whose address never
    /// escapes.
    static uint32_t serve_endpoints() {
        uint32_t pending = regs().DAINT & regs().DAINTMSK;
        uint32_t added = 0;
        while (pending != 0u) {
            const uint8_t bit = static_cast<uint8_t>(std::countr_zero(pending));
            pending &= pending - 1u;
            if (bit < 16u) {
                added |= serve_in(bit);
            } else {
                added |= serve_out(static_cast<uint8_t>(bit - 16u));
            }
        }
        return added;
    }

    static uint32_t serve_in(uint8_t n) {
        if (n >= endpoint_count) {
            return 0u;
        }
        auto* endpoint = &regs().IN[n];
        C::hold(endpoint);
        uint32_t added = 0;
        const uint32_t flags = endpoint->INT;
        if ((flags & Diepint::xfrc.mask) != 0u) {
            endpoint->INT = Diepint::xfrc.mask;
            added = 1u << n;
        }
        if ((flags & Diepint::toc.mask) != 0u) {
            endpoint->INT = Diepint::toc.mask;
            timeouts_ = timeouts_ + 1u;
        }
        if ((flags & Diepint::ittxfe.mask) != 0u) {
            endpoint->INT = Diepint::ittxfe.mask;
            if (n != 0u) {
                in_empty_tokens_ = in_empty_tokens_ + 1u;
            }
        }
        if ((flags & Diepint::epdisd.mask) != 0u) {
            endpoint->INT = Diepint::epdisd.mask;
        }
        // The empty-level interrupt is armed for one endpoint at a time, and
        // only by a submit_in that found no room; it is disarmed the moment
        // the held packet goes.
        if ((flags & Diepint::txfe.mask) != 0u && (regs().DIEPEMPMSK & (1u << n)) != 0u) {
            const uint16_t left = in_pending_[n];
            if (left != 0u && (endpoint->DTXFSTS & Dtxfsts::ineptfsav.mask) >= (left + 3u) / 4u) {
                push(n, in_buf_[n], left);
                in_pending_[n] = 0;
            }
            if (in_pending_[n] == 0u) {
                regs().DIEPEMPMSK &= ~(1u << n);
            }
        }
        return added;
    }

    static uint32_t serve_out(uint8_t n) {
        if (n >= endpoint_count) {
            return 0u;
        }
        auto* endpoint = &regs().OUT[n];
        C::hold(endpoint);
        uint32_t added = 0;
        const uint32_t flags = endpoint->INT;
        if ((flags & Doepint::stup.mask) != 0u) {
            endpoint->INT = Doepint::stup.mask;
            if (n == 0u) {
                // STUPCNT counts DOWN by one per SETUP packet and is not
                // restored by the core: topped up here, at every setup, which
                // is also what setup_standing() reads it against.
                arm_setup();
                added = static_cast<uint32_t>(static_cast<uint8_t>(UsbEvent::setup)) << 16;
            }
        }
        if ((flags & Doepint::b2bstup.mask) != 0u) {
            endpoint->INT = Doepint::b2bstup.mask;
            setup_overruns_ = setup_overruns_ + 1u;
        }
        if ((flags & Doepint::xfrc.mask) != 0u) {
            endpoint->INT = Doepint::xfrc.mask;
            out_armed_[n] = 0;
            rearm_out(n);
        }
        if ((flags & Doepint::otepdis.mask) != 0u) {
            endpoint->INT = Doepint::otepdis.mask;
        }
        if ((flags & Doepint::epdisd.mask) != 0u) {
            endpoint->INT = Doepint::epdisd.mask;
        }
        return added;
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

    // The vector's tables (a configuration, a bus reset; init() with the
    // line disabled). next_fifo_ is read back by fifo_words_used(): volatile,
    // each read a load.
    static inline volatile uint16_t next_fifo_ = static_cast<uint16_t>(rx_words + ep0_tx_words);
    static inline uint32_t setup_words_[2]{};
    // ON WORD BOUNDARIES: the FIFO is moved a word at a time, and a buffer a
    // byte off its word makes every word an unaligned access.
    alignas(4) static inline uint8_t out_buf_[endpoint_count][max_packet]{};
    alignas(4) static inline uint8_t in_buf_[endpoint_count][max_packet]{};
    static inline uint16_t out_length_[endpoint_count]{};
    static inline uint16_t in_pending_[endpoint_count]{};
    static inline uint16_t in_mps_[endpoint_count]{};
    static inline uint16_t out_mps_[endpoint_count]{};
    static inline uint8_t out_credits_[endpoint_count]{};
    static inline volatile uint8_t out_armed_[endpoint_count]{};
    static inline bool in_active_[endpoint_count]{};
    static inline bool out_active_[endpoint_count]{};
    // Written by the vector (or a lifecycle verb with the line disabled),
    // read by the program.
    static inline volatile uint8_t address_ = 0;
    static inline volatile uint32_t rx_entries_ = 0;
    static inline volatile uint32_t fifo_waits_ = 0;
    static inline volatile uint32_t stalls_ = 0;
    static inline volatile uint32_t timeouts_ = 0;
    static inline volatile uint32_t setup_overruns_ = 0;
    static inline volatile uint32_t early_suspends_ = 0;
    static inline volatile uint32_t mode_mismatches_ = 0;
    static inline volatile uint32_t sessions_ = 0;
    static inline volatile uint32_t otg_events_ = 0;
    static inline volatile uint32_t enumerations_ = 0;
    static inline volatile uint32_t disable_runouts_ = 0;
    static inline OtgRunOut last_runout_{};
    static constexpr uint8_t max_release_runouts = 8;
    static inline OtgRunOut release_runouts_[max_release_runouts]{};
    static inline uint8_t release_runout_count_ = 0;
    // Set at a bus reset, taken by the release that follows it in the pass.
    static inline bool resetting_ = false;
    static inline volatile uint32_t released_packets_ = 0;
    static inline volatile uint32_t stale_answers_ = 0;
    static inline volatile uint32_t in_empty_tokens_ = 0;
    // Set by a release that popped endpoint zero's data, taken by the
    // vector's next report.
    static inline volatile bool ep0_out_held_ = false;
    // The OUT endpoints whose transfer submit_out() left for the vector's
    // next entry (program_owed()), a bit each; the vector's alone.
    static inline uint16_t owed_ = 0;
    template <typename T, By by>
    using Shared = SharedWord<T, by, 4>;
    // the drop instant and the raise, in the device's kernel ticks: the
    // dispatch's (and the device's init()), read by any main context
    static inline Shared<uint32_t, By::main> dropped_at_{0};
    static inline Shared<uint32_t, By::main> raised_at_{0};
    // main context alone (the lifecycle verbs): the pull-up is known off the
    // pad since the last stamp; false at boot, which cannot vouch for it
    static inline bool line_safe_ = false;
    // main context alone: the cold line (the file header), read at the first
    // cold_line(), ended by connect(true)
    enum class BootLine : uint8_t { unread, cold, raised };
    static inline BootLine boot_line_ = BootLine::unread;
};

} // namespace brio
