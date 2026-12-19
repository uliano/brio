/*
 * usb.hpp
 *
 * The CH32V203's USB device controller (RM ch. 21, USBD) as the endpoint
 * controller the active-object device of util/usb/usb_device.hpp runs on:
 * `Usbd<pma_bytes>` realizes the `UsbEndpointController` contract at the
 * packet, so the device (`UsbControlPlane`) answers a host's enumeration
 * over it and util/usb/cdc_port.hpp's `UsbCdcPort` makes the chip a serial
 * port on its own connector - a console or a byte transport a Linux host
 * binds to its own cdc-acm driver. `Usbd` is a monostate (a type with only
 * static members, used without an object: the chip has one block); nothing
 * above the packet is this file's. The CH32V303 has no such controller:
 * its one full-speed controller is ch32vx03/usbfs.hpp's.
 *
 * A program does not drive it: it names it under the device and a class,
 * lists the device first in its kernel, asks the device for the bus with an
 * event and binds the vector. The smallest use, a CDC ACM port
 * (docs/ch32vx03/usb.md writes out the descriptors and the program):
 *
 *     using Usb = brio::Usbd<>;                                    // 384 bytes of packet memory, CAN-safe
 *     using Port = brio::UsbCdcPort<Usb, P>;                       // interface 0, endpoints 1 and 2
 *     using Device = brio::UsbControlPlane<Usb, P, SysClock, Descriptors, Port>;
 *     BRIO_CH32_VECTOR(usb_lp_can1_rx0_handler) { Device::isr_without_edges(); }
 *     brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
 *
 * Who calls what, and from where. The device's dispatch calls init<P>(),
 * release<P>() and connect<P>(); its init() calls line_down<P>() after a
 * warm boot, before the kernel dispatches anything. init() disables the
 * line first, writes the vector's own words with it disabled (the one
 * hand-over of those words) and enables it at the PFIC last; release()
 * disables it first. connect() runs inside a LineGuard (every interrupt
 * masked for a few register accesses, the scope's end exact: below). The
 * read-modify-writes of the RCC gates and of EXTEN_CTR, which other
 * drivers share (clock.hpp and pwr.hpp write EXTEN_CTR's regulator trims),
 * are made by those verbs alone, in main context: under Tenuto one
 * dispatch runs at a time. pend() raises the line at the PFIC (its
 * pending-set register) and touches nothing of the block, so it is legal
 * in every state of it, released included. Every other verb of the
 * contract is the vector's, called from inside UsbControlPlane::isr() in
 * the handler the program binds as `usb_lp_can1_rx0_handler` (interrupt
 * 36, which CAN1's receive FIFO 0 shares: a program with both calls both
 * bodies there, and the CAN's must take an entry with nothing to do - a
 * pend raises the line for both); none takes a guard and none waits but
 * the drain of deconfigure_endpoints() (below). Storage: submit_in() copies
 * the caller's packet into the packet memory, so the span is free when it
 * returns; out_data() hands out the driver's own copy of the last packet,
 * in SRAM, valid until the next take_events() that reports a packet on
 * that endpoint.
 *
 * What this block is. Register for register it is the USB device
 * peripheral of the STM32F1 and F0 lines under WCH's names: eight endpoint
 * registers whose status and toggle fields invert on a written one while
 * the two completion flags beside them clear on a written zero (21.3.6), a
 * control and a status register, a device address, and a packet memory the
 * CPU and the engine share, addressed through a table of descriptors the
 * program lays out itself. The STM32H5's block descends from the same
 * design and is not its twin (stm32h5/usb.hpp says how), so no IP stratum
 * holds the two; this engine is written from WCH's chapter 21.
 *
 * WHAT THE SILICON OFFERS THAT BEARS ON COST, and what is taken
 * (docs/ch32vx03/usb.md has the inventory as a table):
 *
 *  - THE PACKET MEMORY: 512 bytes seen through a 32-bit window, each
 *    halfword in a word of the CPU's address space (offset o at
 *    0x40006000 + 2o), so nothing wider than a halfword is stored and a
 *    64-byte packet is 32 halfword accesses each way. It is shared with
 *    the CAN controller, whose filter table takes the top 128 bytes when
 *    CAN is used (21.2.2 (4)'s note), so the budget is the template
 *    parameter: `Usbd<>` gives the USB 384, a program with no CAN says
 *    `Usbd<512>`. The descriptor table takes the first 64 bytes, endpoint
 *    zero the next 128, and each claimed direction its packet size,
 *    handed out in claim order; fits() counts the same sum at compile
 *    time, so a configuration that cannot be laid out does not build.
 *  - DOUBLE-BUFFERED BULK (21.2.3.1, table 21-2): DECLINED. It makes a
 *    register one-way, so the CDC port's bulk pair would need two
 *    numbers, and its second 64-byte buffer takes the port's layout from
 *    328 to 392 bytes, past the 384 that CAN leaves. What is taken
 *    instead is the second credit of a single buffer: `out_slots` is 2,
 *    and the service of an OUT completion grants the class's second
 *    credit (STAT_RX back to VALID) as soon as the packet is in the
 *    driver's copy, so the window in which the host's next OUT meets a NAK
 *    is the service's copy and not the class's work.
 *  - A bulk IN stays single-buffered: the stack hands a controller one IN
 *    packet at a time (`in_slots` is one).
 *  - THE INTERRUPT LINES: three (21.2.1). The low-priority one carries
 *    every event and is the one taken; the high-priority one serves only
 *    double-buffered and isochronous completions (declined above), the
 *    wake-up one only a resume from a suspended module, which the
 *    low-priority line's WKUP carries too. CTR, RESET, SUSP, WKUP, ERR
 *    and PMAOVR are enabled; SOF and ESOF masked (a thousand interrupts a
 *    second for a frame number FNR holds anyway).
 *  - NO DMA: the CPU copies, halfword by halfword. The cost per packet is
 *    counted in the document.
 *
 * ENDPOINT ZERO AT A SETUP PACKET, and the window that remains. When the
 * block receives a SETUP it acknowledges and takes it whatever STAT_RX and
 * DTOG_RX say, then sets both data toggles to DATA1 and BOTH STAT_RX and
 * STAT_TX to NAK (21.2.2 (4)); while the SETUP's CTR_RX stands unserved it
 * discards a second SETUP with no handshake, so the host sends it again.
 * (21.3.6's EPTYPE note says a SETUP finding STAT_RX at NAK is not
 * answered; the function description and the ST lineage say it is, and
 * every request after an enumeration's first lands with STAT_RX at the NAK
 * the previous request's completion left, so every enumeration decides
 * it, docs/ch32vx03/usb.md.) So the block withdraws endpoint zero's offers
 * and its stall by itself in the instant it takes the setup packet, and a
 * bus reset disables every endpoint (21.2.2 (3)): withdraw_control() has
 * nothing to do and withdraw_if_overtaken() answers false. What remains is
 * the toggle fields' own race: a hand-over is a store computed from a read
 * of USBD_EPR0, and a setup packet landing between the read and the store
 * has set the statuses to NAK, which the store, computed for the status
 * before it, inverts into VALID (or STALL) - the abandoned request's offer
 * standing over the new one. submit_in(0), submit_out(0) and
 * stall_control() therefore read EPR0, answer `overtaken` if a setup packet
 * stands unserved (CTR_RX with SETUP), make the store, read EPR0 again and,
 * when a setup packet stands now, bring both statuses back to NAK with a
 * store computed from that second read, and answer `overtaken`. No other
 * setup packet can land after the second read (the block discards one
 * while that CTR_RX stands); what can still move the status is the host's
 * next token, which the block can act on no sooner than 29 bit times after
 * the setup packet's handshake ends, 2410 ns at the fastest rate full
 * speed allows (USB 2.0 7.1.11, 7.1.18.1, 8.4.1; `usb_host_gap_ns`,
 * util/usb/device.hpp). So the hand-over closes the
 * race when its window - first read to corrective store - is shorter than
 * that: `handover_window_ns<Clock>()` computes it at compile time from the
 * longest path's instructions as the release listing counts them
 * (`usbd_handover_longest`, docs/ch32vx03/usb.md, "Endpoint zero at a
 * setup packet") under the cost model usbd_path_cycles() states, and
 * init() refuses at compile time a clock type at which it stays open
 * (`usbd_hclk_floor_hz`). The masks the store applies are chosen by the
 * caller and held in registers before the first read, and the packet's
 * copy and its count come before it too, outside the window; endpoint
 * zero's transmit and receive buffers are apart in the packet memory, so
 * a setup packet never lands over the copy.
 *
 * THE DROP INSTANT (util/usb/usb_device.hpp, the controller's contract):
 * the kernel tick at which the pull-up last left the wire. The pull-up is
 * not this block's: it is EXTEN_CTR.USBDPU, the 1.5 kOhm on D+ (33.2.1),
 * and EXTEN is reset by a system reset and by nothing else (33.1) - every
 * system reset and every power reset drop it, and the pad follows the bit
 * with no latch. After a warm boot the device's init() calls line_down(),
 * which clears the bit, gives the block back to its reset and stamps that
 * instant - later than the true drop, so the first attach waits at least
 * the minimum. connect(false) and release() stamp where they clear the
 * bit; init() stamps when it clears a bit nothing vouched for.
 *
 * THE COLD LINE (cold_line()): whether the pull-up has not risen since a
 * boot that proves it was off the wire for the whole outage, so that the
 * first raise needs no minimum. Read once, at the first call (the device's
 * init(), before anything brings the block up): a cold boot by
 * ch32vx03/reset.hpp's Reset::boot_cause() AND the block's bus clock found
 * gated (RCC_APB1PCENR.USBDEN clear, its reset value) AND USBDPU found
 * clear - an image loaded and started by a debugger without a reset finds
 * the previous program's block running, and reads warm whatever the record
 * says. connect(true) ends it.
 *
 * THE SUPPLY: the block has no VBUS input (ch. 21 names none, and the
 * CH32V203's pads have no VBUS function), so the report never carries the
 * cable's supply: a cable pulled from a board with its own supply ends no
 * session the device can see, the bus goes idle and the block reports a
 * suspend after 3 ms of it (21.2.4), which closes the port.
 *
 * SLEEP: none, attached or suspended. In a sleep of any depth on this
 * family no bus master but the core gets a cycle, and this block cannot
 * reach its packet memory (ch32vx03/bus_activity.hpp has the measurements)
 * - so both ceilings are `none`, and the mechanism that keeps the idle
 * path from sleeping today is the bus-master count, which connect() holds
 * from the pull-up's rise to its drop.
 *
 * AN OVERFLOW IS NOT SOMETHING A RECEIVER SURVIVES BY ITSELF, AND A
 * STARVED BLOCK CAN WRITE OVER ITS OWN BUFFER TABLE (both measured,
 * docs/ch32vx03/usb.md). A lost packet leaves its count in the halfword
 * that carries the buffer's size, COUNTn_RX, with the size field zero and
 * no completion - so an endpoint left alone after one overflow reads as a
 * buffer of zero blocks and loses every packet after it. And a block kept
 * from its packet memory for long (the core in a bare WFI under a host's
 * pour) has, about once in a hundred thousand overflows, written a
 * received packet over the table itself: every address the driver laid
 * out then held the host's bytes, so the next acknowledged reception
 * landed wherever a damaged ADDRn_RX pointed, wrapping at 512 bytes - and
 * an IN, which the block sends from what ADDRn_TX and COUNTn_TX read
 * (21.2.2), would go from wherever they point. So the driver keeps an
 * image of every field of the table it writes, and whenever PMAOVR stands
 * take_events() checks the table against it before it serves any
 * completion (restore_table()): an address or a transmit count that
 * differs is written back; a receive size field read zero with no
 * reception standing is the ordinary overflow, written back; one read
 * nonzero and different is damage, written back too. Damage takes with it
 * what the driver cannot vouch for: the next completion of every claimed
 * receiver is dropped, as `out_lost` on a data endpoint and on endpoint
 * zero with both directions stalled - and every hand-over of endpoint
 * zero refused until the next setup packet, so no answer to the request
 * the stack never heard was abandoned can turn the stall into an offer -
 * and every transmitter whose entry it wrote back, or with a packet armed
 * or completed across the damage, is counted (once a finding, not a
 * packet) and its packet goes as it is. The entries are checked where they are used as well, for
 * damage no walk has seen: service() at a reception (ADDRn_RX and the size
 * field, one halfword read more a reception: one that differs landed
 * elsewhere, dropped) and submit_in() before it lays a packet down
 * (ADDRn_TX and the previous COUNTn_TX, two reads: the packet goes from
 * its own buffer, the one before it counted) - each running the whole
 * check. No program on the platform's idle reaches the
 * starvation (SLEEP above, init()'s clock floor); every repair is counted
 * (tallies()). A re-enumeration - the pull-up dropped - is not the
 * recovery: the verbs that move the pull-up are the dispatch's, and the
 * host would lose the port.
 *
 * Not covered yet, each with its reason (docs/ch32vx03/usb.md): the double
 * buffer (above); isochronous endpoints (no class streams); endpoint
 * numbers 8 to 15 (the register is the number here, and no class asks for
 * one); suspend's low-power half (LPMODE: the bus-master count is the
 * attachment's, and what a suspended module would let the program sleep
 * through is a question for a meter); remote wake-up (CNTR.RESUME: no
 * program asks for it); STATUS_OUT (the contract does not tell the
 * controller which stage the stack is in); the 1-wire mode, low speed.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <optional>
#include <span>

#include "ch32vx03/bus_activity.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/delay.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/reset.hpp"
#include "kernel/platform.hpp"
#include "kernel/shared.hpp"
#include "util/usb/usb_device.hpp"
#include "util/vector_need.hpp"

namespace brio {

// ---- the registers (RM 21.3) ----------------------------------------------
/// Sixteen-bit registers on 32-bit boundaries, the block's own layout.
struct UsbdRegs {
    struct Endpoint {
        volatile uint16_t R;      ///< USBD_EPRx
        uint16_t RESERVED;
    } EPR[8];                     ///< 0x00..0x1c
    uint32_t RESERVED0[8];        ///< 0x20..0x3c
    volatile uint16_t CNTR;   uint16_t RESERVED1;   ///< 0x40 control
    volatile uint16_t ISTR;   uint16_t RESERVED2;   ///< 0x44 interrupt status
    volatile uint16_t FNR;    uint16_t RESERVED3;   ///< 0x48 frame number
    volatile uint16_t DADDR;  uint16_t RESERVED4;   ///< 0x4c device address
    volatile uint16_t BTABLE; uint16_t RESERVED5;   ///< 0x50 the table's offset in the PMA
};

inline UsbdRegs* usbd() { return reinterpret_cast<UsbdRegs*>(pb1_base + 0x5c00); }

/// The shared packet memory. `offset` is a PMA BYTE offset; the window
/// is twice as wide (the file header).
inline constexpr uint32_t usbd_pma_base = pb1_base + 0x6000;
inline volatile uint16_t& usbd_pma(uint16_t offset) {
    return *reinterpret_cast<volatile uint16_t*>(usbd_pma_base + 2u * static_cast<uint32_t>(offset));
}

/// USBD_CNTR (21.3.1)
inline constexpr uint16_t usbd_fres     = 1U << 0;    ///< force the module into reset (set out of reset)
inline constexpr uint16_t usbd_pdwn     = 1U << 1;    ///< the analogue off (set out of reset)
inline constexpr uint16_t usbd_lpmode   = 1U << 2;
inline constexpr uint16_t usbd_fsusp    = 1U << 3;
inline constexpr uint16_t usbd_resume   = 1U << 4;
inline constexpr uint16_t usbd_esofm    = 1U << 8;
inline constexpr uint16_t usbd_sofm     = 1U << 9;
inline constexpr uint16_t usbd_resetm   = 1U << 10;
inline constexpr uint16_t usbd_suspm    = 1U << 11;
inline constexpr uint16_t usbd_wkupm    = 1U << 12;
inline constexpr uint16_t usbd_errm     = 1U << 13;
inline constexpr uint16_t usbd_pmaovrm  = 1U << 14;
inline constexpr uint16_t usbd_ctrm     = 1U << 15;

/// USBD_ISTR (21.3.2). Every flag but CTR is read and write-zero-to-clear:
/// a store with a zero in one bit and ones everywhere else clears exactly
/// it. CTR, DIR and EP_ID are read-only: CTR falls when the endpoint's own
/// CTR_RX/CTR_TX does.
inline constexpr uint16_t istr_ep_mask = 0x000FU;     ///< which endpoint register the CTR belongs to
inline constexpr uint16_t istr_dir     = 1U << 4;     ///< 1: the event is a reception (OUT or SETUP)
inline constexpr uint16_t istr_esof    = 1U << 8;
inline constexpr uint16_t istr_sof     = 1U << 9;
inline constexpr uint16_t istr_reset   = 1U << 10;
inline constexpr uint16_t istr_susp    = 1U << 11;
inline constexpr uint16_t istr_wkup    = 1U << 12;
inline constexpr uint16_t istr_err     = 1U << 13;
inline constexpr uint16_t istr_pmaovr  = 1U << 14;
inline constexpr uint16_t istr_ctr     = 1U << 15;

/// USBD_DADDR (21.3.4)
inline constexpr uint16_t usbd_daddr_mask = 0x007FU;
inline constexpr uint16_t usbd_ef         = 1U << 7;   ///< the endpoint machine enabled

/// USBD_EPRx (21.3.6)
inline constexpr uint16_t ep_ea_mask   = 0x000FU;
inline constexpr uint16_t ep_stat_tx   = 0x0030U;
inline constexpr uint16_t ep_dtog_tx   = 0x0040U;
inline constexpr uint16_t ep_ctr_tx    = 0x0080U;
inline constexpr uint16_t ep_kind      = 0x0100U;
inline constexpr uint16_t ep_type_mask = 0x0600U;
inline constexpr uint16_t ep_setup     = 0x0800U;
inline constexpr uint16_t ep_stat_rx   = 0x3000U;
inline constexpr uint16_t ep_dtog_rx   = 0x4000U;
inline constexpr uint16_t ep_ctr_rx    = 0x8000U;

/// The endpoint types as EPTYPE codes - the chapter's order, which is
/// NOT the descriptor's (bulk is 00 here and 10 on the wire).
inline constexpr uint16_t ep_type_bulk      = 0x0000U;
inline constexpr uint16_t ep_type_control   = 0x0200U;
inline constexpr uint16_t ep_type_interrupt = 0x0600U;

/// The four status codes, at the field's position zero.
inline constexpr uint16_t ep_stat_disabled = 0x0U;
inline constexpr uint16_t ep_stat_stall    = 0x1U;
inline constexpr uint16_t ep_stat_nak      = 0x2U;
inline constexpr uint16_t ep_stat_valid    = 0x3U;

/// THE STORE THAT CHANGES NOTHING. STAT_RX, STAT_TX, DTOG_RX and DTOG_TX
/// invert on a one and stay on a zero; CTR_RX and CTR_TX clear on a zero
/// and stay on a one; EA, EP_KIND and EPTYPE take the value stored; SETUP
/// is read-only (21.3.6). So `(read & usbd_ep_keep) | usbd_ep_invariant`
/// leaves every field as it is, and every verb below is that store with
/// the one change it wants.
inline constexpr uint16_t usbd_ep_keep = ep_ea_mask | ep_kind | ep_type_mask;
inline constexpr uint16_t usbd_ep_invariant = ep_ctr_rx | ep_ctr_tx;

/// What a store does to USBD_EPRx (21.3.6): the toggles invert where the
/// store has a one, the two flags clear where it has a zero, SETUP stays
/// and the rest takes the value stored. The register's own rule, for the
/// checks that a store computed from one read does what it should on
/// whatever the hardware made of the register since
/// (test/family_ch32vx03/usb.cpp).
constexpr uint16_t usbd_ep_stored(uint16_t now, uint16_t store) {
    constexpr uint16_t toggles = ep_stat_rx | ep_stat_tx | ep_dtog_rx | ep_dtog_tx;
    return static_cast<uint16_t>(((now ^ store) & toggles) | (now & store & usbd_ep_invariant) |
                                 (store & usbd_ep_keep) | (now & ep_setup));
}

/// The store that changes nothing, from the read `epr`.
constexpr uint16_t usbd_ep_base(uint16_t epr) {
    return static_cast<uint16_t>((epr & usbd_ep_keep) | usbd_ep_invariant);
}

/// A halt's release on a transmit direction, one store from the read
/// `epr`: DTOG_TX to DATA0 (USB 2.0 9.4.5), and, from STALL - which no
/// transaction moves - STAT_TX to `back`; from any other status the
/// status's bits are written zero, so a transaction that ends between the
/// read and the store keeps the NAK it left (21.3.6: a correct IN sets
/// NAK).
constexpr uint16_t usbd_release_tx(uint16_t epr, uint16_t back) {
    const bool halted = (epr & ep_stat_tx) == (ep_stat_stall << 4);
    return static_cast<uint16_t>(usbd_ep_base(epr) | (epr & ep_dtog_tx) |
                                 (halted ? ((epr & ep_stat_tx) ^ (back << 4)) : 0u));
}
/// The same on a receive direction: from STALL, VALID when the class
/// holds a `credit` and no completion stands unserved (CTR_RX, which
/// cannot rise under STALL), NAK otherwise; from any other status DTOG_RX
/// alone.
constexpr uint16_t usbd_release_rx(uint16_t epr, bool credit) {
    const bool halted = (epr & ep_stat_rx) == (ep_stat_stall << 12);
    const uint16_t back = credit && (epr & ep_ctr_rx) == 0u ? ep_stat_valid : ep_stat_nak;
    return static_cast<uint16_t>(usbd_ep_base(epr) | (epr & ep_dtog_rx) |
                                 (halted ? ((epr & ep_stat_rx) ^ (back << 12)) : 0u));
}

/// THE BUS HAS A FLOOR (measured with the old stack and the vendor's
/// example alike, docs/ch32vx03/usb.md): with the core awake and HCLK
/// divided down this controller enumerates and carries data at 96, at 48
/// and at 24 MHz, and at 12 it fails as a sleeping core makes it fail -
/// the packets lost and the overflow counting up. What it needs of the
/// bus matrix is cycles. init() refuses a slower clock type.
inline constexpr uint32_t usbd_min_hclk_hz = 24'000'000UL;

/// COUNTn_RX carries the buffer's SIZE as blocks, not as bytes: up to 62
/// bytes in blocks of two, 64 and above in blocks of thirty-two
/// (21.3.10). The received count comes back in the low ten bits, under
/// the size field (BL_SIZE and NUM_BLOCK, the top six).
inline constexpr uint16_t usbd_count_rx_size = 0xFC00U;
inline constexpr uint16_t usbd_count_rx_count = 0x03FFU;
constexpr uint16_t usbd_count_rx_for(uint16_t bytes) {
    return bytes <= 62u ? static_cast<uint16_t>((bytes + 1u) / 2u << 10)
                        : static_cast<uint16_t>(0x8000U | (((bytes / 32u) - 1u) << 10));
}

/// The packet memory's fixed part (the file header): the descriptor table,
/// eight entries of four halfwords, then endpoint zero's two buffers.
inline constexpr uint16_t usbd_packet_max = 64u;
inline constexpr uint16_t usbd_buffer_floor = 64u;
inline constexpr uint16_t usbd_fixed_bytes = usbd_buffer_floor + 2u * usbd_packet_max;
/// A direction's buffer: its packet size rounded up to the halfword, the
/// size COUNTn_RX can encode for every size of 1 to 64 bytes.
constexpr uint16_t usbd_buffer_bytes(uint16_t max) { return static_cast<uint16_t>((max + 1u) & ~1u); }

// ---- endpoint zero's hand-over window (the file header) ------------------------
// The host's least gap before its next token is util/usb/device.hpp's
// usb_host_gap_ns, 29 bit times, 2410 ns.

/// A path through the driver's code as the release listing counts it:
/// every instruction, and among them the taken branches (a call and a
/// return included) and the accesses to the block over the PB1 bridge.
struct UsbdPath {
    uint16_t instructions;
    uint16_t taken_branches;
    uint16_t block_accesses;
};

/// The longest path of endpoint zero's hand-over (the file header), from
/// the first read of USBD_EPR0 to the corrective store, both included, as
/// test_vx03_usb's release listing on the ch32v203c8-release preset counts
/// it (docs/ch32vx03/usb.md, "Endpoint zero at a setup packet"): 24
/// instructions, no taken branch, and four EPR0 accesses (two reads, two
/// stores), every constant in a register before the first read - 80
/// cycles in the model below at 96 MHz (834 ns) and 72 below 72 MHz, PCLK1
/// there being HCLK: 2400 ns at 30 MHz, 2483 at 29 - the window closes
/// from 30 MHz up, six above the bus's 24.
inline constexpr UsbdPath usbd_handover_longest{24u, 0u, 4u};

/// THE COST MODEL, an upper bound for a path run from the flash's
/// zero-wait area, with the core on HCLK and the block behind the PB1
/// bridge: two HCLK cycles an instruction (the QingKe V4 issues most in
/// one from the zero-wait area, a load or a store in two), two more a
/// taken branch (the pipeline's refill, the V4 manual 1.2's three-stage
/// pipe), and for each access to the block four HCLK cycles to the bridge
/// and two PCLK1 cycles on the bus behind it, PCLK1 as this stratum's
/// clock types set it at that HCLK (clock.hpp's pclk1_hz_at(): HCLK
/// itself up to 72 MHz, half of it above). docs/ch32vx03/usb.md says how the
/// bench judges the hand-over's slowest run under this model's figure.
constexpr uint32_t usbd_path_cycles(UsbdPath p, uint32_t hclk_hz) {
    const uint32_t pclk1 = pclk1_hz_at(hclk_hz);
    const uint32_t per_access = 4u + 2u * ((hclk_hz + pclk1 - 1u) / pclk1);
    return 2u * p.instructions + 2u * p.taken_branches + per_access * p.block_accesses;
}
/// The same in nanoseconds at `hclk_hz`, rounded up.
constexpr uint32_t usbd_path_ns(UsbdPath p, uint32_t hclk_hz) {
    return static_cast<uint32_t>((uint64_t{usbd_path_cycles(p, hclk_hz)} * 1'000'000'000ull + hclk_hz - 1u) /
                                 hclk_hz);
}
/// Whether the hand-over's window closes at `hclk_hz`: shorter than the
/// host's least gap before its next token.
constexpr bool usbd_window_closed(uint32_t hclk_hz) {
    return usbd_path_ns(usbd_handover_longest, hclk_hz) < usb_host_gap_ns;
}
/// THE CLOCK FLOOR init() holds a clock type to: the bus floor
/// (usbd_min_hclk_hz) and the hand-over's window closed. The window's own
/// least rate, from the listing's count under the model: every whole MHz
/// from it up to the part family's 144 closes the window.
constexpr uint32_t usbd_window_floor_hz() {
    uint32_t floor = 144'000'000u;
    for (uint32_t mhz = 144u; mhz >= 1u && usbd_window_closed(mhz * 1'000'000u); --mhz) {
        floor = mhz * 1'000'000u;
    }
    return floor;
}
inline constexpr uint32_t usbd_hclk_floor_hz =
    usbd_window_floor_hz() > usbd_min_hclk_hz ? usbd_window_floor_hz() : usbd_min_hclk_hz;

/// The longest transaction full speed carries on a bulk or interrupt
/// endpoint, from its token to its handshake: 733 bit times at most (a
/// token, two turn-arounds of 18, a 64-byte data packet and a handshake,
/// each with its worst bit stuffing, USB 2.0 7.1.18), 61.2 us at the
/// slowest data rate full speed allows (7.1.11), used as 62 us.
/// deconfigure_endpoints() waits it out before a register it disabled
/// under traffic is laid out again.
inline constexpr uint32_t usbd_transaction_max_us = 62u;

// ---- what a configuration asks of the block, judged at compile time ------------
/// The verdict of usbd_fit() on a configuration descriptor.
enum class UsbdFit : uint8_t {
    ok,
    endpoint_zero,   ///< an endpoint descriptor names endpoint 0
    number,          ///< a number past 7 (the register is the number here)
    isochronous,     ///< an isochronous endpoint (not built)
    control,         ///< a control endpoint other than zero
    packet,          ///< a maximum packet of 0 or past 64
    mixed_types,     ///< the two directions of one number of different types (one register, one EPTYPE)
    twice,           ///< one direction of a number declared twice
    memory,          ///< the buffers past the packet memory this program gives the USB
    malformed,       ///< a descriptor whose length runs past the end
};

/// Walk the configuration's endpoint descriptors and say whether this
/// block, with `pma_bytes` of its packet memory, can carry them: numbers
/// 1 to 7, bulk or interrupt, packets of 64 bytes at most, one type per
/// number, and the buffers - the table, endpoint zero's two and each
/// direction's packet size rounded to the halfword - inside the budget,
/// counted as configure_endpoint() spends it.
constexpr UsbdFit usbd_fit(std::span<const uint8_t> config, uint16_t pma_bytes) {
    const size_t N = config.size();
    uint8_t types[8]{};
    uint8_t seen[8]{};   // bit 0 OUT, bit 1 IN
    uint32_t used = usbd_fixed_bytes;
    size_t at = 0;
    while (at < N) {
        const uint8_t len = config[at];
        if (len < 2u || at + len > N) {
            return UsbdFit::malformed;
        }
        if (config[at + 1] == UsbDescriptorType::endpoint && len >= 7u) {
            const uint8_t address = config[at + 2];
            const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
            const uint8_t type = static_cast<uint8_t>(config[at + 3] & 0x03u);
            const uint16_t max = static_cast<uint16_t>(config[at + 4] | (config[at + 5] << 8));
            const uint8_t dir = (address & 0x80u) != 0u ? 2u : 1u;
            if (n == 0u) {
                return UsbdFit::endpoint_zero;
            }
            if (n >= 8u) {
                return UsbdFit::number;
            }
            if (type == static_cast<uint8_t>(UsbEndpointType::isochronous)) {
                return UsbdFit::isochronous;
            }
            if (type == static_cast<uint8_t>(UsbEndpointType::control)) {
                return UsbdFit::control;
            }
            if (max == 0u || max > usbd_packet_max) {
                return UsbdFit::packet;
            }
            if ((seen[n] & dir) != 0u) {
                return UsbdFit::twice;
            }
            if (seen[n] != 0u && types[n] != type) {
                return UsbdFit::mixed_types;
            }
            seen[n] = static_cast<uint8_t>(seen[n] | dir);
            types[n] = type;
            used += usbd_buffer_bytes(max);
        }
        at += len;
    }
    return used <= pma_bytes ? UsbdFit::ok : UsbdFit::memory;
}

/// The block's counters (Tally: 16 bits, one writer, the vector, wrapping,
/// never cleared): ISTR.ERR, a CRC, bit-stuff, framing or time-out error
/// the host retried; ISTR.PMAOVR, the packet memory not served in time;
/// the receivers whose wiped size field the repair wrote back (the
/// ordinary overflow); the receptions dropped - completed over a wiped
/// size field, landed outside their buffer, or each claimed receiver's
/// first completion after a damaged table; the damages of the buffer
/// table found (a field other than a wiped size, one count a damage); and
/// the transmitters each such finding left unverified - one count a
/// transmitter a finding, not a packet: its entry written back, or a
/// packet armed, completing or held across the damage (the file header).
struct UsbdTallies {
    Tally errors, overruns, rx_repairs, rx_dropped, table_repairs, in_unvouched;
};

/**
 * The device controller (the file header). `pma_bytes` is how much of the
 * shared 512-byte memory this program gives the USB: 384 by default, what
 * is left when the CAN controller takes its filter table.
 */
template <uint16_t pma_bytes = 384>
struct Usbd {
    static_assert(pma_bytes >= usbd_fixed_bytes && pma_bytes <= 512u && (pma_bytes % 2u) == 0u,
                  "brio Usbd: the shared memory is 512 bytes, the table and endpoint zero take its first 192, and "
                  "the CAN filter table takes the top 128 of it when CAN is used (RM 21.2.2)");

    Usbd() = delete;

    /// Two receptions armed on every OUT (the second granted by the
    /// service once the first is in the driver's copy); one packet to
    /// send at a time; the address written after its status stage (the
    /// status travels at the old one); 100 ms of pull-up down between two
    /// attaches (docs/design/usb.md); no sleep of any depth, attached or
    /// suspended (the file header).
    static constexpr uint8_t out_slots = 2;
    /// The same on a register that carries an IN too: its transmit buffer
    /// is another one, so both credits stand.
    static constexpr uint8_t out_slots_shared = 2;
    static constexpr uint8_t in_slots = 1;
    static constexpr bool address_before_status = false;
    static constexpr uint16_t min_detach_ms = 100;
    static constexpr SleepDepth attached_ceiling = SleepDepth::none;
    static constexpr SleepDepth suspended_ceiling = SleepDepth::none;
    static constexpr uint16_t max_packet = usbd_packet_max;
    static constexpr Irq irq_line = Irq::usb_lp_can1_rx0;

    static UsbdRegs& regs() { return *usbd(); }

    /// Whether a configuration descriptor's endpoints fit the block and
    /// this program's share of its memory (usbd_fit()). A compile-time
    /// verdict UsbControlPlane asserts.
    static constexpr bool fits(std::span<const uint8_t> configuration) {
        return usbd_fit(configuration, pma_bytes) == UsbdFit::ok;
    }

    /// Endpoint zero's hand-over window at the clock type `C` (the file
    /// header): an upper bound in nanoseconds from the cost model.
    template <typename C>
    static constexpr uint32_t handover_window_ns() {
        return usbd_path_ns(usbd_handover_longest, C::hz);
    }
    /// Whether that window is shorter than the host's least gap before its
    /// next token: the clocks at which the hand-over's second read leaves no
    /// stale status a host can meet (docs/ch32vx03/usb.md gives the least).
    template <typename C>
    static constexpr bool handover_closed() {
        return handover_window_ns<C>() < usb_host_gap_ns;
    }

    // ---- the dispatch's verbs ---------------------------------------------
    /**
     * Bring the block up: PA11 and PA12 floating inputs with port A's
     * clock open (the pads reach the transceiver through the port: with
     * its clock shut the host saw a device and every packet failed,
     * measured, and WCH's own sequence opens it), the block's clock and a
     * reset pulse, the pull-up taken down (the instant stamped unless the
     * line was vouched for), then 21.2.2 (2)'s sequence - FRES held with
     * the analogue on, then cleared, the status flags cleared - the
     * descriptor table and endpoint zero laid out, the endpoint machine
     * enabled at address zero, the interrupts enabled at the block and,
     * last, the line at the PFIC. The pull-up stays down: the device
     * raises it when it is ready to answer.
     *
     * The device's dispatch calls it, the line disabled (released or
     * never enabled; disabled again here first). Checked at compile time:
     * the part has the block (the part table's has_usbd: the CH32V203F8's
     * package bonds neither pad, and the CH32V303 has none), the clock
     * type is a static one (a DynamicClock is refused) and feeds it 48 MHz
     * (clock.hpp's USBPRE), and HCLK is at the
     * block's floor or above (usbd_hclk_floor_hz: the bus's measured floor
     * and the rate that closes endpoint zero's hand-over window, the file
     * header). Waits for nothing: the
     * analogue's start is the time between two stores. Always true.
     */
    template <Platform P, typename C>
    static bool init(C) {
        static_assert(device::has_usbd, "brio Usbd: this part has no USB device controller (parts/<part>.hpp)");
        static_assert(C::is_static,
                      "brio Usbd: a DynamicClock cannot feed this driver - init() keeps a delay rate computed for "
                      "the rate it is given and the driver follows no clock round, and a round under a configured "
                      "device would stop the 48 MHz it runs on under live transfers: the controller takes a "
                      "static clock");
        static_assert(C::usb_hz == usb_required_hz,
                      "brio Usbd: this controller must be fed 48 MHz, and only a PLL rate of 48, 96 or 144 MHz "
                      "divides to it (clock.hpp's USBPRE)");
        static_assert(C::hz >= usbd_min_hclk_hz,
                      "brio Usbd: this controller loses packets with HCLK below 24 MHz - measured: what it needs on "
                      "the bus matrix is cycles (96, 48 and 24 MHz carry data, 12 does not)");
        static_assert(handover_closed<C>(),
                      "brio Usbd: at this HCLK endpoint zero's hand-over window is longer than the host's least gap "
                      "before its next token, so a setup packet landing in it could leave the abandoned request's "
                      "offer standing (usbd_handover_longest, usbd_hclk_floor_hz)");
        Pfic::disable(irq_line);
        rate_ = delay_rate(C::hz);

        Port<'A'>::configure(11, pin_nibble(PinMode::input, PinDrive::push_pull, PinSpeed::fast));
        Port<'A'>::configure(12, pin_nibble(PinMode::input, PinDrive::push_pull, PinSpeed::fast));
        Rcc::enable(Bus::pb1, rcc_pb1_usbd);
        Rcc::reset(Bus::pb1, rcc_pb1_usbd);
        pullup(false);
        stamp_drop_unless_safe<P>();

        regs().CNTR = usbd_fres;   // the module held in reset, the analogue on (PDWN cleared)
        regs().CNTR = 0;           // out of reset
        regs().ISTR = 0;           // nothing pending from before
        regs().BTABLE = 0;

        // The vector's words, the line disabled (the file header's hand-over).
        lay_out_endpoint_zero();
        regs().DADDR = usbd_ef;
        regs().CNTR = usbd_ctrm | usbd_resetm | usbd_suspm | usbd_wkupm | usbd_errm | usbd_pmaovrm;
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(irq_line)>
            vector_need{};   // util/vector_need.hpp
        Pfic::enable(irq_line);
        return true;
    }

    /// Give the block back: the line disabled first, the pull-up down (the
    /// instant stamped unless it was down already, the bus-master count
    /// given back), the module in reset with its analogue off and its clock
    /// closed. The pads stay the floating inputs init() made them. The
    /// device's dispatch, for a block init() brought up.
    template <Platform P>
    static void release() {
        static_assert(device::has_usbd, "brio Usbd: this part has no USB device controller (init())");
        Pfic::disable(irq_line);
        pullup(false);
        stamp_drop_unless_safe<P>();
        uncount();
        regs().CNTR = usbd_fres | usbd_pdwn;
        Rcc::disable(Bus::pb1, rcc_pb1_usbd);
    }

    /**
     * The line taken down at once, from whatever state the boot found it
     * in: the line disabled at the PFIC, USBDPU cleared, the block given a
     * reset pulse with its clock closed again, the instant stamped. The
     * device's init(), main context, before the kernel dispatches. Nothing
     * waits; always true - the pull-up is EXTEN's, which needs no clock of
     * the block's.
     */
    template <Platform P, typename C>
    static bool line_down(C) {
        static_assert(device::has_usbd, "brio Usbd: this part has no USB device controller (init())");
        Pfic::disable(irq_line);
        pullup(false);
        Rcc::enable(Bus::pb1, rcc_pb1_usbd);
        Rcc::reset(Bus::pb1, rcc_pb1_usbd);
        Rcc::disable(Bus::pb1, rcc_pb1_usbd);
        stamp_drop<P>();
        return true;
    }

    /**
     * The internal 1.5 kOhm pull-up on D+ (EXTEN_CTR.USBDPU, 33.2.1): what
     * tells the host a full-speed device is there. One read-modify-write
     * of EXTEN_CTR with its write-one-to-clear LKUPRST written zero, the
     * instant stamped, and the bus-master count taken at the rise and
     * given back at the drop (the file header). The device's dispatch,
     * inside a LineGuard.
     */
    template <Platform P>
    static void connect(bool on) {
        static_assert(device::has_usbd, "brio Usbd: this part has no USB device controller (init())");
        if (on) {
            (void)cold_line();   // read before it ends: the first call's reading is the boot's
            pullup(true);
            raised_at_.store(P::now());
            line_safe_ = false;
            boot_line_ = BootLine::raised;
            if (!counted_) {
                counted_ = true;
                BusActivity::entered();
            }
        } else {
            pullup(false);
            stamp_drop<P>();
            uncount();
        }
    }

    /// The kernel tick at which the pull-up last left the wire, and last
    /// rose (the file header): one load each, main context.
    static uint32_t dropped_at() { return dropped_at_.load(); }
    static uint32_t raised_at() { return raised_at_.load(); }

    /// The scope inside which the vector cannot run, and at whose end a
    /// vector left pending runs before the next instruction: every
    /// interrupt masked, not this block's line alone - a store into the
    /// line's PFIC_IRER lets an interrupt already on its way through up to
    /// three instructions later (qingke/pfic.hpp's ExactInterruptGuard has
    /// the measurement and the barrier its end takes). The scopes are a few
    /// register accesses long.
    using LineGuard = ExactInterruptGuard;

    /// The vector raised in software: the PFIC's pending-set register, one
    /// store, which touches nothing of the block. A pend while the line is
    /// disabled stands until it is enabled; the store is posted, so the
    /// vector runs up to three instructions after it (docs/ch32vx03/
    /// platform.md) - nothing of the contract waits for it. Any main
    /// context.
    static void pend() { Pfic::set_pending(irq_line); }

    /// The vector's own line off, from inside it (a fault; this block's
    /// verbs have no wait that can run out, so the report never carries
    /// one).
    static void quiet() { Pfic::disable(irq_line); }

    /// Why the chip last reset (ch32vx03/reset.hpp).
    static BootCause boot_cause() { return Reset::boot_cause(); }

    /// The cold line (the file header): true while the pull-up has not
    /// risen since a cold boot that found the block's bus clock gated and
    /// USBDPU clear. Read at the first call and ended by connect(true).
    /// Main context; one load after the first call.
    static bool cold_line() {
        if (boot_line_ == BootLine::unread) {
            boot_line_ = cold(Reset::boot_cause()) && !Rcc::enabled(Bus::pb1, rcc_pb1_usbd) && !pulled_up()
                             ? BootLine::cold
                             : BootLine::raised;
        }
        return boot_line_ == BootLine::cold;
    }

    // ---- the vector's verbs ------------------------------------------------
    /// Endpoint zero's offers and its stall taken back: the block did it
    /// itself, at the setup packet (both statuses to NAK, 21.2.2 (4)) or at
    /// the bus reset (every endpoint disabled, then endpoint zero laid out
    /// again by take_events()). Nothing remains; the bytes of a reception
    /// already made are the driver's copy and stay.
    static void withdraw_control() {}

    /// Nothing to withdraw at a setup packet the vector has not taken: the
    /// block withdrew everything when it took it. False, always.
    static bool withdraw_if_overtaken() { return false; }

    /// Both directions of endpoint zero stalled, inside the hand-over's
    /// window (the file header): `offered` when the stall stands,
    /// `overtaken` when a setup packet stands unserved before the store or
    /// after it, nothing left stalled.
    static UsbSubmit stall_control() { return hand_over_control(stall_both); }

    static void set_address(uint8_t address) {
        regs().DADDR = static_cast<uint16_t>(usbd_ef | (address & usbd_daddr_mask));
    }

    /**
     * Claim one direction of one endpoint: the register its number names,
     * its type, its buffer in the packet memory (the next free, in claim
     * order), its status at NAK with the data toggle at DATA0 (USB 2.0
     * 9.4.5, which nothing else gives: the toggles survive a bus reset and
     * a configuration on this silicon, measured) - armed by submit_in or
     * submit_out and not before.
     *
     * False for endpoint zero, a number past 7, a control or isochronous
     * type, a packet of 0 or past 64, a direction already claimed, a type
     * unlike the other direction's, and a buffer past the budget; the
     * device validates every configuration with fits() first, so it never
     * meets one. A register disabled under traffic is waited out first
     * (deconfigure_endpoints()).
     */
    static bool configure_endpoint(uint8_t address, UsbEndpointType type, uint16_t max) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        const bool in = (address & 0x80u) != 0u;
        if (n == 0u || n >= 8u || max == 0u || max > max_packet || type == UsbEndpointType::control ||
            type == UsbEndpointType::isochronous) {
            return false;
        }
        settle();
        const uint16_t code = type == UsbEndpointType::bulk ? ep_type_bulk : ep_type_interrupt;
        const uint8_t mine = in ? claim_in : claim_out;
        if ((claims_[n] & mine) != 0u) {
            return false;
        }
        if (claims_[n] != 0u && type_[n] != code) {
            return false;
        }
        const uint16_t size = usbd_buffer_bytes(max);
        if (next_buffer_ + size > pma_bytes) {
            return false;
        }
        const uint16_t buffer = next_buffer_;
        next_buffer_ = static_cast<uint16_t>(next_buffer_ + size);
        type_[n] = code;
        claims_[n] = static_cast<uint8_t>(claims_[n] | mine);

        // EA and EPTYPE as plain fields, this direction's toggle back to
        // DATA0 (a one where it reads one) and its status from DISABLED to
        // NAK - one store, on a direction no transaction moves.
        const uint16_t epr = regs().EPR[n].R;
        if (in) {
            image_[n].tx_addr = buffer;
            image_[n].tx_count = 0;
            pma(entry(n) + 0u) = buffer;
            pma(entry(n) + 2u) = 0;
            regs().EPR[n].R = static_cast<uint16_t>(n | code | usbd_ep_invariant | (epr & ep_dtog_tx) |
                                                    ((epr & ep_stat_tx) ^ (ep_stat_nak << 4)));
        } else {
            image_[n].rx_addr = buffer;
            image_[n].rx_code = usbd_count_rx_for(size);
            out_credits_[n] = 0;
            out_len_[n] = 0;
            suspect_ = static_cast<uint8_t>(suspect_ & ~(1u << n));
            pma(entry(n) + 4u) = buffer;
            pma(entry(n) + 6u) = image_[n].rx_code;
            regs().EPR[n].R = static_cast<uint16_t>(n | code | usbd_ep_invariant | (epr & ep_dtog_rx) |
                                                    ((epr & ep_stat_rx) ^ (ep_stat_nak << 12)));
        }
        return true;
    }

    /**
     * Every endpoint but zero released - its statuses disabled, any
     * completion standing on it dropped, its buffers given back - the
     * device's answer to a bus reset and to a configuration the host takes
     * away or repeats.
     *
     * A TRANSFER IN FLIGHT. Each register is disabled first, its statuses
     * read back until they are (disable_register()). WCH's chapter does not
     * say what the block does with a transaction it took before that store
     * and ends after it: 21.2.2 (4) asks that an enabled endpoint's
     * register be left alone until the CTR of its transfer. If the block
     * completes it, it writes NAK and a CTR and flips the toggle of a
     * register already disabled - laid out again for the next
     * configuration, the old configuration's completion and toggle on the
     * new endpoint. So a register found enabled keeps its fields and is
     * DRAINING until no transaction it took can still be under way - the
     * longest a full-speed transaction lasts, usbd_transaction_max_us,
     * after the disable - and only then is it cleared: by the next
     * configure_endpoint(), which waits that time out first (settle()), or
     * by the service of the late completion itself. A bus reset ends every
     * transaction and resets the endpoint registers (21.2.2 (3)): nothing
     * drains past one. The cost: when a configuration is replaced while
     * its endpoints are enabled - a repeated SET_CONFIGURATION - the vector
     * waits 62 us at the first claim, every other interrupt held off with
     * it.
     */
    static void deconfigure_endpoints() {
        uint8_t found = 0;
        for (uint8_t r = 1; r < 8u; ++r) {
            if (disable_register(r)) {
                found = static_cast<uint8_t>(found | (1u << r));
            } else if ((draining_ & (1u << r)) == 0u) {
                clear_register(r);
            }
            forget(r);
        }
        draining_ = static_cast<uint8_t>(draining_ | found);
        next_buffer_ = usbd_fixed_bytes;
    }

    /**
     * The halt of one direction of a data endpoint (the device takes
     * endpoint zero's halt and does not act on it, so n is 1..7 here). The
     * halt keeps what was armed and the release - the host's
     * CLEAR_FEATURE(ENDPOINT_HALT) - offers it again with the data toggle
     * at DATA0, which USB 2.0 9.4.5 asks of every such clear, halted or not.
     * An IN keeps the status it replaced; an OUT keeps its credits, and the
     * release grants the first of them unless a completion stands
     * unserved, whose service then grants it. What is submitted while the
     * halt stands is kept the same way.
     *
     * THE STATUS IS WRITTEN ONLY FROM A STATUS NO TRANSACTION MOVES. A store
     * inverts the status and toggle bits it carries (21.3.6), and the block
     * moves them between a read and the store by ending a transaction:
     * VALID to NAK and the toggle flipped (21.2.2 (2), (3)). So:
     *  - the halt's store, computed from VALID, can land on NAK and leave
     *    DISABLED; it is made twice, the second inverting nothing when the
     *    first landed. On an IN a completion standing unserved behind them
     *    says that the packet the halt found armed has gone: NAK is what
     *    comes back;
     *  - the release, from STALL, brings the status back and the toggle to
     *    DATA0 in one exact store (usbd_release_tx(), usbd_release_rx());
     *  - the release of a direction that is not halted writes the toggle
     *    alone, the status's bits zero, so a transaction that ends between
     *    the read and the store keeps the NAK it left. What remains there
     *    is the toggle's own race - a transaction ending in that window
     *    flips the toggle the store resets as it read it - which only a
     *    host that clears the halt of an endpoint with a transfer on it
     *    under way reaches; Linux's usb_clear_halt() asks that none be.
     *
     * A TRANSACTION IN FLIGHT ACROSS THE HALT: one the block took before
     * the halt's store ends after it and writes NAK over STALL. The halt is
     * kept in the driver too (`halts_`), and the service of that completion
     * reports it - its packet went - and writes STALL again, from the NAK
     * no transaction moves; submits made meanwhile are held. The vector's.
     */
    static void stall(uint8_t address, bool on) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        const bool in = (address & 0x80u) != 0u;
        if (n == 0u || n >= 8u || (claims_[n] & (in ? claim_in : claim_out)) == 0u) {
            return;   // endpoint zero's halt is taken and not acted on (util/usb/usb_device.hpp)
        }
        const uint16_t epr = regs().EPR[n].R;
        if (in) {
            const uint16_t now = static_cast<uint16_t>((epr & ep_stat_tx) >> 4);
            if (on) {
                if (now != ep_stat_stall) {
                    halted_in_[n] = static_cast<uint8_t>(now);
                }
                halts_[n] = static_cast<uint8_t>(halts_[n] | claim_in);
                set_tx(n, ep_stat_stall);
                set_tx(n, ep_stat_stall);
                if ((regs().EPR[n].R & ep_ctr_tx) != 0u) {
                    halted_in_[n] = static_cast<uint8_t>(ep_stat_nak);
                }
                return;
            }
            regs().EPR[n].R = usbd_release_tx(epr, halted_in_[n]);
            halted_in_[n] = static_cast<uint8_t>(ep_stat_nak);
            halts_[n] = static_cast<uint8_t>(halts_[n] & ~claim_in);
            return;
        }
        if (on) {
            halts_[n] = static_cast<uint8_t>(halts_[n] | claim_out);
            set_rx(n, ep_stat_stall);
            set_rx(n, ep_stat_stall);
            return;
        }
        halts_[n] = static_cast<uint8_t>(halts_[n] & ~claim_out);
        regs().EPR[n].R = usbd_release_rx(epr, out_credits_[n] != 0u);
    }

    /// Whether a direction of an endpoint is halted: STALL in its register,
    /// or the halt the driver keeps while a transaction the block took
    /// before the halt's store has turned the status to NAK (stall()).
    static bool stalled(uint8_t address) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        const bool in = (address & 0x80u) != 0u;
        if (n >= 8u) {
            return false;
        }
        if (n != 0u && (shared(halts_[n]) & (in ? claim_in : claim_out)) != 0u) {
            return true;
        }
        const uint16_t epr = regs().EPR[n].R;
        return in ? ((epr & ep_stat_tx) >> 4) == ep_stat_stall : ((epr & ep_stat_rx) >> 12) == ep_stat_stall;
    }

    /// One packet into the endpoint's buffer, its count into COUNTn_TX,
    /// then STAT_TX to VALID - 21.2.2 (2)'s order: offered. An empty span
    /// is the zero-length packet. On a halted data endpoint the packet is
    /// laid down and STAT_TX left at STALL, the release arming it: held.
    /// Refused for an endpoint not claimed or a packet past 64 bytes, which
    /// the stack never asks. On endpoint zero the copy and the count come
    /// first and the status inside the hand-over's window (the file
    /// header).
    static UsbSubmit submit_in(uint8_t number, std::span<const uint8_t> data) {
        if (number >= 8u || data.size() > max_packet || (number != 0u && (claims_[number] & claim_in) == 0u)) {
            return UsbSubmit::refused;
        }
        // The entry as the last packet left it - ADDRn_TX and the previous
        // COUNTn_TX - against the image before anything is written: a
        // damage no walk has seen goes to the repair, a cold tail call, so
        // the packet goes from its own buffer and the path that finds the
        // entry right keeps no value across a call it does not make.
        const volatile uint16_t* const at = &pma(entry(number));   // COUNTn_TX two halfwords on (the window)
        const Entry& image = image_[number];
        if (((at[0] ^ image.tx_addr) | (at[2] ^ image.tx_count)) != 0u) [[unlikely]] {
            return submit_in_repaired(number, data);
        }
        return lay_in(number, data);
    }

    /**
     * One reception armed: a credit, two at most on a data endpoint (the
     * file header). The first credit of an idle endpoint is granted at once
     * - STAT_RX from NAK to VALID - and answered offered; a credit that
     * finds a packet armed, or a completion standing unserved (CTR_RX), is
     * recorded for the service to grant once it has copied that packet,
     * and answered offered too. On a halted endpoint the credit is recorded
     * and STAT_RX left at STALL, the release granting it: held. Refused
     * past the two credits, which the class's count never asks, and for an
     * endpoint not claimed. COUNTn_RX's size field needs no rewrite here:
     * the service writes it back while the completion's CTR_RX still
     * stands (service()). Endpoint zero takes no credit: its one reception
     * is armed inside the hand-over's window.
     */
    static UsbSubmit submit_out(uint8_t number, uint16_t max) {
        if (number >= 8u || max > max_packet || (number != 0u && (claims_[number] & claim_out) == 0u)) {
            return UsbSubmit::refused;
        }
        if (number == 0u) {
            return hand_over_control(offer_rx);
        }
        if (out_credits_[number] >= out_slots) {
            return UsbSubmit::refused;
        }
        out_credits_[number] = static_cast<uint8_t>(out_credits_[number] + 1u);
        const uint16_t epr = regs().EPR[number].R;
        if ((epr & ep_stat_rx) == (ep_stat_stall << 12) || (halts_[number] & claim_out) != 0u) {
            return UsbSubmit::held;
        }
        // The first credit finds the endpoint at NAK, which no transaction
        // moves: one store is exact.
        if (out_credits_[number] == 1u && (epr & ep_ctr_rx) == 0u) {
            regs().EPR[number].R = with_rx(epr, ep_stat_valid);
        }
        return UsbSubmit::offered;
    }

    /// What the last OUT packet on that endpoint carried: the driver's
    /// copy, valid until the next take_events() that reports a packet on
    /// that endpoint.
    static std::span<const uint8_t> out_data(uint8_t number) {
        if (number >= 8u) {
            return {};
        }
        return {reinterpret_cast<const uint8_t*>(out_buf_[number]), out_len_[number]};
    }

    /// Bytes of a received packet copied on: out_data() lies in the
    /// driver's own buffer, in SRAM, which memcpy reads at any alignment.
    static void copy_out_data(uint8_t* to, const uint8_t* from, size_t n) { memcpy(to, from, n); }

    static UsbSetup setup() { return setup_; }

    /**
     * What happened since the last call, acknowledged: a bus reset first -
     * endpoint zero laid out again, guarded against a setup packet already
     * standing in its buffer - then an overflow's check of the buffer table
     * (restore_table()), BEFORE any completion of the turn is served, so a
     * reception that landed outside its buffer in the overflow that damaged
     * the table is met by the drop and not handed on; then the completions
     * (CTR, by the register EP_ID names, as long as one stands), then
     * suspend, resume and the bus errors. Called by the device's vector body
     * and from nowhere else: at most 32 turns, nothing masked, an event
     * still standing after the last turn left in ISTR for the next entry
     * (a flag standing at the handler's return pends the line again: the
     * PFIC samples the block's request level, 9.1). ONE SERVICE PER
     * REGISTER A CALL: the report carries one completion bit per endpoint
     * and direction and out_data() one copy per endpoint, so a second
     * completion on a register already served in this call - an OUT the
     * service re-granted completes again a packet's time later - ends the
     * call with `more`, and the device takes it at once, after it has read
     * the first. Never in the report: the cable's supply (no VBUS input)
     * and a fault (no verb here can run out). Inlined into the device's
     * pass, its one caller; service() returns what it adds as one value,
     * so the report's address never escapes.
     */
    [[gnu::always_inline]] static UsbReport take_events() {
        UsbReport ev{};
        Served added{};   // service()'s answers
        uint8_t served = 0;
        for (uint8_t turn = 0; turn < 32u; ++turn) {
            const uint16_t istr = regs().ISTR;
            if ((istr & istr_reset) != 0u) {
                clear_istr(istr_reset);
                on_bus_reset();
                served = 0;
                ev.raise(UsbEvent::reset);
                continue;
            }
            // A completion is served only in a turn that finds no overflow
            // standing: the check of the table comes first (one test for
            // both, so the completion's path takes no branch more).
            if ((istr & (istr_ctr | istr_pmaovr)) == istr_ctr) {
                const uint8_t r = static_cast<uint8_t>(istr & istr_ep_mask);
                if ((served & (1u << (r & 7u))) != 0u) {
                    ev.raise(UsbEvent::more);
                    break;
                }
                served = static_cast<uint8_t>(served | (1u << (r & 7u)));
                const Served one = service(static_cast<uint8_t>(r & 7u));
                added.done |= one.done;
                added.other |= one.other;
                continue;
            }
            if ((istr & istr_pmaovr) != 0u) {
                clear_istr(istr_pmaovr);
                (void)restore_table(false);   // what it found is in the tallies and the receivers' drops
                overruns_.store(static_cast<uint16_t>(overruns_.load() + 1u));
                continue;
            }
            if ((istr & istr_susp) != 0u) {
                // THE SUSPEND IS A HANDSHAKE AND NOT A NOTIFICATION (21.2.4):
                // FSUSP set first, which shields the detector - SUSP is the
                // bus STATE and the hardware raises it again while the bus
                // stays idle - and arms the wake-up: measured, a module left
                // running through a host's suspend never reports the resume.
                // LPMODE, the paragraph's low-power half, is not touched.
                force_suspend(true);
                clear_istr(istr_susp);
                ev.raise(UsbEvent::suspend);
                continue;
            }
            if ((istr & istr_wkup) != 0u) {
                // The way back in the manual's order: the detector restarted
                // first, the flag cleared after.
                force_suspend(false);
                clear_istr(istr_wkup);
                ev.raise(UsbEvent::resume);
                continue;
            }
            if ((istr & istr_err) != 0u) {
                clear_istr(istr_err);
                errors_.store(static_cast<uint16_t>(errors_.load() + 1u));
                continue;
            }
            if ((istr & (istr_sof | istr_esof)) != 0u) {
                // Masked; cleared so a stray one cannot hold the loop.
                clear_istr(static_cast<uint16_t>(istr & (istr_sof | istr_esof)));
                continue;
            }
            break;
        }
        ev.events = static_cast<uint8_t>(ev.events | static_cast<uint8_t>(added.other >> 16));
        ev.in_done = static_cast<uint16_t>(added.done);
        ev.out_done = static_cast<uint16_t>(added.done >> 16);
        ev.out_lost = static_cast<uint16_t>(added.other);
        return ev;
    }

    // ---- readbacks, main context -------------------------------------------
    static uint16_t frame() { return static_cast<uint16_t>(regs().FNR & 0x07FFu); }
    static uint8_t address() { return static_cast<uint8_t>(regs().DADDR & usbd_daddr_mask); }
    /// EXTEN_CTR.USBDPU: the pull-up's bit, which the pad follows.
    static bool pulled_up() { return (exten()->CTR & exten_usbd_pullup) != 0u; }
    /// CNTR.FSUSP: the module put in suspend by the vector (take_events()).
    static bool suspended() { return (regs().CNTR & usbd_fsusp) != 0u; }
    /// Whether the block's bus clock is open: its registers read as the
    /// block's only while it is.
    static bool clocked() { return Rcc::enabled(Bus::pb1, rcc_pb1_usbd); }
    /// The packet memory spent and left: a word the vector moves at a
    /// configuration and a bus reset, one load.
    static uint16_t buffer_used() { return shared(next_buffer_); }
    static uint16_t buffer_free() { return static_cast<uint16_t>(pma_bytes - shared(next_buffer_)); }
    /// The credits a class holds on an OUT endpoint: the submit_out() calls
    /// not yet answered with a completion, granted or recorded; endpoint
    /// zero's reception armed (1) or not.
    static uint8_t out_armed(uint8_t number) {
        if (number >= 8u) {
            return 0;
        }
        if (number == 0u) {
            return ((regs().EPR[0].R & ep_stat_rx) >> 12) == ep_stat_valid ? 1u : 0u;
        }
        return shared(out_credits_[number]);
    }
    static uint16_t epr(uint8_t r) { return regs().EPR[r & 7u].R; }
    /// A receiver's COUNTn_RX as it stands in the packet memory: its size
    /// field and the last count (a suite's readback).
    static uint16_t count_rx(uint8_t n) { return pma(entry(static_cast<uint8_t>(n & 7u)) + 6u); }
    /**
     * Whether the buffer table reads as the driver laid it out, right now:
     * every field restore_table() checks - ADDRn_TX and COUNTn_TX of endpoint
     * zero and of every claimed transmitter, ADDRn_RX and the size field of
     * COUNTn_RX of every claimed receiver - compared with the driver's
     * image, nothing written; a size field wiped by an overflow not yet
     * repaired reads as not laid out. A suite's readback, main context; the
     * vector writes the table and the image together, so the answer is
     * exact only with the vector held off (LineGuard), some 30 accesses to
     * the packet memory long.
     */
    static bool table_intact() {
        for (uint8_t n = 0; n < 8u; ++n) {
            const uint16_t at = entry(n);
            if (n == 0u || (shared(claims_[n]) & claim_in) != 0u) {
                if (pma(at + 0u) != shared(image_[n].tx_addr) || pma(at + 2u) != shared(image_[n].tx_count)) {
                    return false;
                }
            }
            const uint16_t code = shared(image_[n].rx_code);
            if (code != 0u && (pma(at + 4u) != shared(image_[n].rx_addr) ||
                               (pma(at + 6u) & usbd_count_rx_size) != (code & usbd_count_rx_size))) {
                return false;
            }
        }
        return true;
    }
    /**
     * A suite's fault: one halfword of the buffer table (`offset`, a packet
     * memory byte offset below 64, even) written with `value`, the image
     * left as it is - what a starved block does, made on purpose so that the
     * check, the drops and endpoint zero's stall run on every run of the
     * letter that calls it. Main context, the vector held off (LineGuard);
     * the halfword it replaced (so that a letter can put it back), nothing
     * written and no value for an offset outside the table. No program calls
     * it.
     */
    static std::optional<uint16_t> inject_table_fault(uint16_t offset, uint16_t value) {
        if (offset >= usbd_buffer_floor || (offset & 1u) != 0u) {
            return std::nullopt;
        }
        const uint16_t was = pma(offset);
        pma(offset) = value;
        return was;
    }
    /// Whether endpoint zero's hand-overs are held (hold_control()): a
    /// suite's readback, one load, main context.
    static bool control_held() { return shared(ep0_held_); }
    /// The receivers whose next completion is dropped (restore_table()'s
    /// marks), one bit a register: a suite's readback, one load, main
    /// context.
    static uint8_t drop_marks() { return shared(suspect_); }
    /// The packet memory this program gives the USB (the template
    /// parameter): the end no buffer, nor a suite's fault, may pass.
    static constexpr uint16_t pma_budget = pma_bytes;
    /// The block's six counters, one load each (UsbdTallies).
    static UsbdTallies tallies() {
        return UsbdTallies{Tally{errors_.load()},     Tally{overruns_.load()},      Tally{rx_repairs_.load()},
                           Tally{rx_dropped_.load()}, Tally{table_repairs_.load()}, Tally{in_unvouched_.load()}};
    }

    // ---- the two copies of a packet, public for the suite that times them ---
    /// submit_in()'s copy: `n` bytes, 64 at most, into the packet memory at
    /// `offset`, a halfword a store through the 32-bit window (the file
    /// header); the odd tail's high byte is not sent - COUNTn_TX, not the
    /// buffer, is the packet's length. The source is read one aligned word
    /// a load whatever its alignment, the QingKe V4 trapping a misaligned
    /// load (its manual's table 2-1, code 4): from a word boundary each word
    /// gives two halfwords; from any other each two consecutive words are
    /// joined in registers by two shifts into the word the packet needs - a
    /// read of an aligned word that holds at least one of the packet's
    /// bytes, so never past the source's memory. The last one to three bytes
    /// go a byte a load. Every loop walks to an end pointer with its test at
    /// the bottom.
    static void pma_write(uint16_t offset, const uint8_t* src, uint32_t n) {
        volatile uint16_t* to = &pma(offset);
        const uint32_t words = n / 4u;
        const uintptr_t at = reinterpret_cast<uintptr_t>(src);
        const uint32_t shift = static_cast<uint32_t>(at & 3u) * 8u;
        if (words != 0u) {
            using Word = uint32_t __attribute__((__may_alias__));   // the source's bytes read as words
            const Word* from = static_cast<const Word*>(
                __builtin_assume_aligned(reinterpret_cast<const void*>(at & ~uintptr_t{3}), 4));
            const Word* const pairs = from + (words & ~1u);
            if (shift == 0u) {
                // Two words a turn: four halfwords for eleven instructions.
                if (words >= 2u) {   // the turn test on the count, the loop's at its foot
                    do {
                        const uint32_t a = from[0];
                        const uint32_t b = from[1];
                        to[0] = static_cast<uint16_t>(a);
                        to[2] = static_cast<uint16_t>(a >> 16);
                        to[4] = static_cast<uint16_t>(b);
                        to[6] = static_cast<uint16_t>(b >> 16);
                        to += 8;
                        from += 2;
                    } while (from != pairs);
                }
                if ((words & 1u) != 0u) {
                    const uint32_t a = *from;
                    to[0] = static_cast<uint16_t>(a);
                    to[2] = static_cast<uint16_t>(a >> 16);
                    to += 4;
                }
            } else {
                // Two words a turn, each joined from the word before and the
                // word it reads by two shifts.
                const uint32_t back = 32u - shift;
                uint32_t cur = *from;
                if (words >= 2u) {   // the turn test on the count, the loop's at its foot
                    do {
                        const uint32_t b = from[1];
                        const uint32_t c = from[2];
                        const uint32_t v = (cur >> shift) | (b << back);
                        const uint32_t w = (b >> shift) | (c << back);
                        to[0] = static_cast<uint16_t>(v);
                        to[2] = static_cast<uint16_t>(v >> 16);
                        to[4] = static_cast<uint16_t>(w);
                        to[6] = static_cast<uint16_t>(w >> 16);
                        to += 8;
                        from += 2;
                        cur = c;
                    } while (from != pairs);
                }
                if ((words & 1u) != 0u) {
                    const uint32_t v = (cur >> shift) | (from[1] << back);
                    to[0] = static_cast<uint16_t>(v);
                    to[2] = static_cast<uint16_t>(v >> 16);
                    to += 4;
                }
            }
            src += 4u * words;
        }
        const uint32_t left = n & 3u;
        if (left >= 2u) {
            *to = static_cast<uint16_t>(src[0] | (static_cast<uint16_t>(src[1]) << 8));
            to += 2;
            src += 2;
        }
        if ((left & 1u) != 0u) {
            *to = src[0];
        }
    }
    /// The reception's copy, the service's: the packet's halfwords out of
    /// the packet memory into the driver's word-aligned buffer, two joined
    /// into each word stored, two words a turn (13 instructions for four
    /// halfwords), then the one to three halfwords left; the byte past an
    /// odd count is the buffer's leftover and lies past out_data()'s
    /// length. Exactly the halfwords the count covers are read.
    static void pma_read(uint16_t offset, uint32_t* dst, uint32_t n) {
        const volatile uint16_t* from = &pma(offset);
        const uint32_t halves = (n + 1u) / 2u;
        uint32_t* const quads = dst + (halves / 4u) * 2u;
        if (dst != quads) {
            do {
                dst[0] = from[0] | (static_cast<uint32_t>(from[2]) << 16);
                dst[1] = from[4] | (static_cast<uint32_t>(from[6]) << 16);
                from += 8;
                dst += 2;
            } while (dst != quads);
        }
        uint32_t left = halves & 3u;
        if (left >= 2u) {
            dst[0] = from[0] | (static_cast<uint32_t>(from[2]) << 16);
            from += 4;
            ++dst;
            left -= 2u;
        }
        if (left != 0u) {
            dst[0] = from[0];
        }
    }

private:
    static constexpr uint8_t claim_out = 0x1u;
    static constexpr uint8_t claim_in = 0x2u;

    /// The buffer description entry of endpoint n, as a PMA offset.
    static constexpr uint16_t entry(uint8_t n) { return static_cast<uint16_t>(8u * n); }
    static volatile uint16_t& pma(uint16_t offset) { return usbd_pma(offset); }

    /// EXTEN_CTR.USBDPU, its write-one-to-clear LKUPRST kept out of the
    /// store (33.2.1): one read-modify-write, main context.
    static void pullup(bool on) {
        const uint32_t ctr = exten()->CTR & ~exten_lkuprst;
        exten()->CTR = on ? (ctr | exten_usbd_pullup) : (ctr & ~exten_usbd_pullup);
    }
    static void uncount() {
        if (counted_) {
            counted_ = false;
            BusActivity::left();
        }
    }

    /// The store bringing STAT_TX (or STAT_RX) from what `epr` read to
    /// `stat`, everything else as it is.
    static uint16_t with_tx(uint16_t epr, uint16_t stat) {
        return static_cast<uint16_t>(usbd_ep_base(epr) | ((epr & ep_stat_tx) ^ (stat << 4)));
    }
    static uint16_t with_rx(uint16_t epr, uint16_t stat) {
        return static_cast<uint16_t>(usbd_ep_base(epr) | ((epr & ep_stat_rx) ^ (stat << 12)));
    }
    static void set_tx(uint8_t n, uint16_t stat) { regs().EPR[n].R = with_tx(regs().EPR[n].R, stat); }
    static void set_rx(uint8_t n, uint16_t stat) { regs().EPR[n].R = with_rx(regs().EPR[n].R, stat); }

    static void clear_istr(uint16_t flag) { regs().ISTR = static_cast<uint16_t>(~flag); }

    /// The module's own suspend, in the control register the interrupt
    /// masks live in - read, changed and written whole; the vector's alone
    /// once init() has run.
    static void force_suspend(bool on) {
        const uint16_t cntr = regs().CNTR;
        regs().CNTR = on ? static_cast<uint16_t>(cntr | usbd_fsusp) : static_cast<uint16_t>(cntr & ~usbd_fsusp);
    }

    /// submit_in()'s packet laid down and offered, the request valid and
    /// the entry checked; inlined into both callers.
    [[gnu::always_inline]] static UsbSubmit lay_in(uint8_t number, std::span<const uint8_t> data) {
        image_[number].tx_count = static_cast<uint16_t>(data.size());   // the table's image first (restore_table())
        pma_write(image_[number].tx_addr, data.data(), static_cast<uint32_t>(data.size()));
        pma(entry(number) + 2u) = static_cast<uint16_t>(data.size());
        if (number == 0u) {
            return hand_over_control(offer_tx);
        }
        // Only from NAK, which no transaction moves: the stack hands one IN
        // packet at a time (in_slots), so the last one's completion has set
        // NAK; a halt read in the register or kept by the driver holds it.
        const uint16_t epr = regs().EPR[number].R;
        if ((epr & ep_stat_tx) == (ep_stat_stall << 4) || (halts_[number] & claim_in) != 0u) {
            halted_in_[number] = static_cast<uint8_t>(ep_stat_valid);
            return UsbSubmit::held;
        }
        regs().EPR[number].R = with_tx(epr, ep_stat_valid);
        return UsbSubmit::offered;
    }

    /// The entry found damaged at a submit (submit_in()): the whole check -
    /// which counts this transmitter in in_unvouched, the packet before
    /// this one having gone from what the entry read then - and the packet
    /// laid down after it. Out of line, being cold.
    [[gnu::noinline]] static UsbSubmit submit_in_repaired(uint8_t number, std::span<const uint8_t> data) {
        (void)restore_table(true);
        return lay_in(number, data);
    }

    // ----- endpoint zero's window (the file header) --------------------------
    /// What a hand-over changes: the status field or fields it moves and
    /// the value it moves them to, chosen by the caller before the window
    /// opens.
    struct Handover {
        uint16_t field;
        uint16_t want;
    };
    static constexpr Handover offer_tx{ep_stat_tx, static_cast<uint16_t>(ep_stat_valid << 4)};
    static constexpr Handover offer_rx{ep_stat_rx, static_cast<uint16_t>(ep_stat_valid << 12)};
    static constexpr Handover stall_both{static_cast<uint16_t>(ep_stat_tx | ep_stat_rx),
                                         static_cast<uint16_t>((ep_stat_stall << 4) | (ep_stat_stall << 12))};

    /// A setup packet stands unserved on endpoint zero: CTR_RX with SETUP
    /// (SETUP is frozen while CTR_RX stands, 21.3.6).
    static constexpr uint16_t setup_standing = ep_ctr_rx | ep_setup;

    /// Endpoint zero's hand-over: EPR0 read, `overtaken` if a setup packet
    /// stands unserved; the store that brings `what.field` to `what.want`,
    /// everything else as it is, computed from that read; EPR0 read again,
    /// and when a setup packet stands now, both statuses brought back to
    /// NAK from that second read - which no other setup packet can race,
    /// the block discarding one while this CTR_RX stands - and `overtaken`.
    /// The masks are the caller's constants, in registers before the first
    /// read, so the window holds only the two reads, the two stores and the
    /// arithmetic between them (usbd_handover_longest). Kept out of line,
    /// so that its listing is one body whatever calls it.
    [[gnu::noinline]] static UsbSubmit hand_over_control(uint16_t field, uint16_t want) {
        if (ep0_held_) {
            return UsbSubmit::overtaken;   // a reception the stack never saw dropped: nothing until a setup packet
        }
        volatile uint16_t& epr0 = regs().EPR[0].R;
        // Every constant of the window in a register before its first read:
        // an empty asm the compiler may not move across the volatile access
        // holds each one there (the window's count, usbd_handover_longest).
        uint32_t standing = setup_standing;
        uint32_t keep = usbd_ep_keep;
        uint32_t invariant = usbd_ep_invariant;
        uint32_t stats = stall_both.field;
        uint32_t back = naks;
        __asm__ volatile("" : "+r"(standing), "+r"(keep), "+r"(invariant), "+r"(stats), "+r"(back));
        const uint32_t first = epr0;
        if ((first & standing) == standing) {
            return UsbSubmit::overtaken;
        }
        epr0 = static_cast<uint16_t>((first & keep) | invariant | ((first & field) ^ want));
        const uint32_t second = epr0;
        if ((second & standing) == standing) {
            epr0 = static_cast<uint16_t>((second & keep) | invariant | ((second & stats) ^ back));
            return UsbSubmit::overtaken;
        }
        return UsbSubmit::offered;
    }
    static UsbSubmit hand_over_control(Handover what) { return hand_over_control(what.field, what.want); }
    static constexpr uint16_t naks = static_cast<uint16_t>((ep_stat_nak << 4) | (ep_stat_nak << 12));

    /// Endpoint zero, which init() lays out and a bus reset lays out again:
    /// the table at offset 0, two 64-byte buffers, control type, transmit
    /// at NAK, receive at VALID for the setup packet; the endpoints 1 to 7
    /// forgotten (a bus reset has disabled them, 21.2.2 (3)). A RECEPTION
    /// ALREADY IN THE BUFFER IS NOT DISTURBED: COUNT0_RX is the size the
    /// program writes and the count the hardware writes back, so laying the
    /// endpoint out again over a setup packet that has arrived and is not
    /// served destroys its length - and the bus reset and the first setup
    /// packet after it can both stand when the handler looks (measured,
    /// with the vector held at a breakpoint). EPR0 is then left as the
    /// reception made it.
    static void lay_out_endpoint_zero() {
        for (uint8_t r = 1; r < 8u; ++r) {
            forget(r);
            clear_register(r);
        }
        draining_ = 0;
        next_buffer_ = usbd_fixed_bytes;
        image_[0].tx_addr = usbd_buffer_floor;
        image_[0].tx_count = 0;
        image_[0].rx_addr = static_cast<uint16_t>(usbd_buffer_floor + usbd_packet_max);
        image_[0].rx_code = usbd_count_rx_for(usbd_packet_max);
        out_len_[0] = 0;
        const uint16_t epr = regs().EPR[0].R;
        const bool standing = (epr & ep_ctr_rx) != 0u;
        // A bus reset ends every transaction (21.2.2 (3)): of the drops a
        // damaged table left (restore_table()), only a reception already
        // standing on endpoint zero can still be one the block wrote
        // elsewhere. Its ADDR0_RX is read before it is written again: one
        // that differs means the reception landed elsewhere, and it is
        // dropped (and the damage counted). Compared, not dropped outright:
        // a bus reset and the first setup packet after it both standing is
        // an ordinary enumeration's race (the comment above), and dropping
        // every such packet would stall that request each time the race is
        // met.
        uint8_t keep = 0;
        if (standing) {
            keep = static_cast<uint8_t>(suspect_ & 1u);
            if (pma(entry(0) + 4u) != image_[0].rx_addr) {
                keep = 1u;
                table_repairs_.store(static_cast<uint16_t>(table_repairs_.load() + 1u));
            }
        }
        suspect_ = keep;
        ep0_held_ = false;   // the reset ends the request the stack was answering
        pma(entry(0) + 0u) = image_[0].tx_addr;
        pma(entry(0) + 2u) = 0;
        pma(entry(0) + 4u) = image_[0].rx_addr;
        if (!standing) {
            pma(entry(0) + 6u) = image_[0].rx_code;
        }
        // Control type at address 0, transmit to NAK, receive to VALID
        // unless a reception stands - one store, CTR_RX written one so a
        // standing reception stays for its service.
        regs().EPR[0].R = static_cast<uint16_t>(
            ep_type_control | usbd_ep_invariant | ((epr & ep_stat_tx) ^ (ep_stat_nak << 4)) |
            (standing ? 0u : ((epr & ep_stat_rx) ^ (ep_stat_valid << 12))));
    }

    static void forget(uint8_t r) {
        claims_[r] = 0;
        type_[r] = 0;
        halts_[r] = 0;
        out_credits_[r] = 0;
        out_len_[r] = 0;
        image_[r].tx_addr = 0;
        image_[r].tx_count = 0;
        image_[r].rx_addr = 0;
        image_[r].rx_code = 0;
        suspect_ = static_cast<uint8_t>(suspect_ & ~(1u << r));
        halted_in_[r] = static_cast<uint8_t>(ep_stat_nak);
    }

    /**
     * Register r's statuses brought to DISABLED and read back until they
     * are, every other field left as it is; true when either was enabled.
     * A store inverts the status bits it has read (21.3.6), and the block
     * moves them between a read and a store only by ending a transaction
     * (VALID to NAK). A pass's store computed from VALID that lands on NAK
     * leaves STALL; the next pass reads that and inverts it. STALL and NAK
     * no transaction on a data endpoint moves, and a register takes one
     * transaction at a time, so the status moves at most once under the
     * loop and the third pass reads DISABLED.
     */
    static bool disable_register(uint8_t r) {
        bool found = false;
        for (uint8_t pass = 0; pass < 3u; ++pass) {
            const uint16_t c = regs().EPR[r].R;
            const uint16_t stat = static_cast<uint16_t>(c & (ep_stat_rx | ep_stat_tx));
            if (stat == 0u) {
                break;
            }
            found = true;
            regs().EPR[r].R = static_cast<uint16_t>(usbd_ep_base(c) | stat);
        }
        return found;
    }

    /// Register r's toggles, completion flags and plain fields (EA,
    /// EPTYPE, EP_KIND) cleared: one store from one read, for a register
    /// disabled with no transaction of it in flight, whose fields nothing
    /// then moves.
    static void clear_register(uint8_t r) {
        const uint16_t c = regs().EPR[r].R;
        regs().EPR[r].R = static_cast<uint16_t>(c & (ep_dtog_rx | ep_dtog_tx | ep_stat_rx | ep_stat_tx));
    }

    /// The draining registers (deconfigure_endpoints()) laid to rest once
    /// none of them can have a transaction under way: usb_transaction_max_us
    /// waited on the STK counter (ch32vx03/delay.hpp, at least the time
    /// asked), and where that refuses - the STK not running, in a program
    /// that dispatches this device without the kernel's tick - by a loop of
    /// register reads, each turn three instructions and so at least three
    /// cycles: a register cleared under a transaction would be written back
    /// by its end, so the wait is never skipped. The rate cannot move under
    /// it: the module's 48 MHz is cut from the PLL, so its clock is a static
    /// one (init() checks it). Then each
    /// disabled again and cleared. configure_endpoint()'s first step; one
    /// load and a branch when nothing drains.
    static void settle() {
        if (draining_ == 0u) {
            return;
        }
        if (!delay_us(rate_, usbd_transaction_max_us)) {
            const uint32_t turns = usbd_transaction_max_us * rate_.cycles_per_us / 3u;
            for (uint32_t i = 0; i < turns; ++i) {
                (void)regs().ISTR;
            }
        }
        for (uint8_t r = 1; r < 8u; ++r) {
            if ((draining_ & (1u << r)) != 0u) {
                (void)disable_register(r);
                clear_register(r);
            }
        }
        draining_ = 0;
    }

    /// A bus reset (21.2.2 (3)): the endpoints disabled and the address
    /// cleared by the hardware; endpoint zero laid out again at address
    /// zero within the 10 ms the chapter allows. A reset also ends a
    /// suspend, and a suspended module takes it as an ordinary one
    /// (21.2.4): the module is put back to work first.
    static void on_bus_reset() {
        force_suspend(false);
        regs().BTABLE = 0;
        lay_out_endpoint_zero();
        regs().DADDR = usbd_ef;
    }

    /**
     * THE CHECK OF THE BUFFER TABLE AFTER AN OVERFLOW (the file header), the
     * vector's: run whenever PMAOVR stands, by service() at a reception
     * that landed outside its buffer, and by submit_in() at an entry found
     * damaged before a packet is laid down. The driver wrote every field of the table it laid out
     * and keeps each in its image (`image_`), and after a starvation it
     * trusts none of them:
     *
     *  - ADDRn_TX and COUNTn_TX of endpoint zero and of every claimed
     *    transmitter, and ADDRn_RX of every claimed receiver, are the
     *    program's fields, which the block only reads (21.3.7 to 21.3.9): any
     *    that differs from the image is damage, and is written back whole.
     *  - COUNTn_RX is the program's size field over the block's count. An
     *    ordinary reception leaves the size standing (0x8440 for a 64-byte
     *    packet in a 64-byte buffer, measured); an overflow leaves it ZERO
     *    and raises no completion (0x0040 read over the debug port on a
     *    wedged endpoint, measured), so a size read zero is the ordinary
     *    overflow - written back and counted in rx_repairs - and a size read
     *    nonzero and unlike the image's is damage, written back. Whatever its
     *    status: endpoint zero takes a setup packet in every state and a
     *    halted endpoint would overflow at its release. THE FIELD IS READ
     *    FIRST, and never written under a reception standing (CTR_RX), whose
     *    halfword is service()'s to read and write; a reception completing
     *    over the field between the look and the store reaches service() over
     *    a written size, as an empty packet, never as bytes the block did not
     *    write.
     *
     * When it found damage, what the driver cannot vouch for. Every claimed
     * receiver has its next completion dropped (`suspect_`, read by
     * service()), whatever its status: one VALID or with CTR_RX standing
     * may hold, or be in the middle of, a packet the block wrote elsewhere,
     * endpoint zero takes a setup packet in every state (21.2.2 (4)), and a
     * halted or NAK receiver may have a transaction in flight that the walk
     * cannot see - the simple rule costs one good packet a receiver after a
     * damage, which only a starvation reaches. Every transmitter whose
     * entry it wrote back (its last packet went from what the entry read,
     * and when the damage came is unknown), VALID now, with a completion
     * standing, or whose halt holds a packet its release will arm
     * (`halted_in_`), may send or have sent bytes the block laid over its
     * buffer or read from a damaged entry, and is counted once in
     * in_unvouched - a transmitter, not a packet: nothing in SRAM holds
     * those bytes to lay them down again. Nor can the driver see a
     * buffer's bytes change: a reception standing unserved whose buffer a
     * misdirected packet of another endpoint overwrites (the vector held
     * off for a packet's time, a damaged address pointing into that
     * buffer) is handed on as it then reads. One ordinary walk over the bench's layout is counted in
     * docs/ch32vx03/usb.md, "The cost"; kept out of line, being cold.
     * `found`: damage already seen by the caller (a reception's own size
     * field, which this walk leaves to the service under the reception
     * standing, may be all there is). One damage counts once: service()
     * does not call it for a receiver a walk has marked whose ADDRn_RX
     * reads right (its size field alone is what that walk counted); one
     * whose ADDRn_RX reads wrong was damaged after the walk, and is walked
     * again. True when there was damage.
     */
    [[gnu::noinline]] static bool restore_table(bool found) {
        bool damaged = found;
        const auto mend = [](uint16_t at, uint16_t want) {
            volatile uint16_t& field = pma(at);
            if (field == want) {
                return false;
            }
            field = want;
            return true;
        };
        uint8_t mended_tx = 0;   // the transmitters whose entry was written back
        for (uint8_t n = 0; n < 8u; ++n) {
            const uint16_t at = entry(n);
            if (n == 0u || (claims_[n] & claim_in) != 0u) {
                const bool tx = mend(at + 0u, image_[n].tx_addr) | mend(at + 2u, image_[n].tx_count);
                if (tx) {
                    mended_tx = static_cast<uint8_t>(mended_tx | (1u << n));
                    damaged = true;
                }
            }
            const uint16_t code = image_[n].rx_code;
            if (code == 0u) {
                continue;
            }
            damaged |= mend(at + 4u, image_[n].rx_addr);
            if ((regs().EPR[n].R & ep_ctr_rx) != 0u) {
                continue;
            }
            volatile uint16_t& count_rx = pma(at + 6u);
            const uint16_t size = static_cast<uint16_t>(count_rx & usbd_count_rx_size);
            if (size == (code & usbd_count_rx_size)) {
                continue;
            }
            count_rx = code;
            if (size == 0u) {
                rx_repairs_.store(static_cast<uint16_t>(rx_repairs_.load() + 1u));
            } else {
                damaged = true;
            }
        }
        if (!damaged) {
            return false;
        }
        uint8_t suspect = 0;
        uint16_t unvouched = 0;
        for (uint8_t n = 0; n < 8u; ++n) {
            if (image_[n].rx_code != 0u) {
                suspect = static_cast<uint8_t>(suspect | (1u << n));
            }
            if (n == 0u || (claims_[n] & claim_in) != 0u) {
                const uint16_t epr = regs().EPR[n].R;
                if ((mended_tx & (1u << n)) != 0u || (epr & ep_stat_tx) == (ep_stat_valid << 4) ||
                    (epr & ep_ctr_tx) != 0u || halted_in_[n] == ep_stat_valid) {
                    ++unvouched;
                }
            }
        }
        suspect_ = suspect;
        in_unvouched_.store(static_cast<uint16_t>(in_unvouched_.load() + unvouched));
        table_repairs_.store(static_cast<uint16_t>(table_repairs_.load() + 1u));
        return true;
    }

    /// What one service adds to the report, two words returned in two
    /// registers (a 64-bit value's shifts would be calls into libgcc on this
    /// 32-bit core, one a packet): `done` in_done in bits 0..15 and out_done
    /// in 16..31, `other` out_lost in 0..15 and the setup packet as
    /// UsbEvent::setup above bit 16.
    struct Served {
        uint32_t done;
        uint32_t other;
    };

    /**
     * One register's completions: the reception first, so a setup packet
     * that arrives while an IN completes is seen. What it adds comes back as
     * one value (Served), never through a reference, so the report stays a
     * local of the pass.
     *
     * A RECEPTION is read in an order that nothing can race: the count and
     * the bytes copied out of the packet memory, THEN the size code written
     * back into COUNTn_RX, THEN CTR_RX cleared - while CTR_RX stands no
     * packet can land in that buffer (a data endpoint's completion leaves
     * STAT_RX at NAK, 21.2.2 (3); on endpoint zero the block discards a
     * setup packet while it stands, 21.2.2 (4)), so the size is never
     * written over the count of a packet that has arrived since. The
     * class's second credit is then granted (STAT_RX from NAK to VALID): the
     * packet is in the driver's copy.
     *
     * A RECEPTION IS DROPPED - its bytes are not the packet's - when it
     * completed over a wiped size field, when restore_table() marked its
     * receiver after finding the table damaged, or when it landed outside
     * its buffer: ADDRn_RX, or a nonzero size field, no longer reads as the
     * driver's image (one halfword read of the table a reception, the size
     * being read anyway), which runs the whole check first unless a walk
     * has marked the receiver already (one damage, one count). A drop is
     * reported lost on a data endpoint (the class marks the gap); on
     * endpoint zero both directions are stalled, as for a setup packet whose
     * count is not 8, so the host's request fails at once, and its
     * hand-overs are held until the next setup packet (hold_control()).
     */
    static Served service(uint8_t r) {
        if (r != 0u && claims_[r] == 0u) {
            // A completion on a register no claim holds: a transaction the
            // block took before deconfigure_endpoints() disabled it, ended
            // now. Nothing of that register is in flight any more: freed,
            // the completion dropped, the drain over for it.
            (void)disable_register(r);
            clear_register(r);
            draining_ = static_cast<uint8_t>(draining_ & ~(1u << r));
            return {};
        }
        Served added{};
        const uint16_t epr = regs().EPR[r].R;
        if ((epr & ep_ctr_rx) != 0u) {
            // The entry through one pointer, the image through one reference:
            // ADDRn_RX and COUNTn_RX are halfwords 4 and 6 of the window.
            volatile uint16_t* const at = &pma(entry(r));
            volatile uint16_t& count_rx = at[6];
            const Entry& image = image_[r];
            // Held as words: every value here a halfword the loads zero-extend.
            // The three looks - the size field as laid out, ADDRn_RX as laid
            // out, no drop marked - folded into one test and one branch.
            const uint32_t word = count_rx;
            const uint32_t code = image.rx_code;
            const uint32_t buffer = image.rx_addr;
            const uint32_t landed = at[4];
            bool dropped = false;
            if ((((word ^ code) & usbd_count_rx_size) | (landed ^ buffer) | ((suspect_ >> r) & 1u)) != 0u) [[unlikely]] {
                const uint32_t size = word & usbd_count_rx_size;
                const bool elsewhere = landed != buffer || (size != 0u && size != (code & usbd_count_rx_size));
                if (landed != buffer || (elsewhere && ((suspect_ >> r) & 1u) == 0u)) {
                    // Damage no walk has seen: the whole check, every
                    // receiver marked, this one among them. Skipped only for
                    // a receiver a walk has marked whose ADDRn_RX reads
                    // right - its size field alone, which the walk leaves to
                    // this service under the reception standing, is what
                    // that walk has counted already; an ADDRn_RX that reads
                    // wrong was damaged after the walk, and is walked again.
                    (void)restore_table(true);
                }
                dropped = elsewhere || size == 0u || ((suspect_ >> r) & 1u) != 0u;
                suspect_ = static_cast<uint8_t>(suspect_ & ~(1u << r));
            }
            if (r != 0u && out_credits_[r] != 0u) {
                out_credits_[r] = static_cast<uint8_t>(out_credits_[r] - 1u);
            }
            const bool kept = (halts_[r] & claim_out) != 0u;
            const bool halted = kept || (epr & ep_stat_rx) == (ep_stat_stall << 12);
            uint16_t count = static_cast<uint16_t>(word & usbd_count_rx_count);
            if (count > max_packet) {
                count = max_packet;
            }
            if (dropped) {
                count = 0;
            } else {
                pma_read(static_cast<uint16_t>(buffer), out_buf_[r], count);
            }
            out_len_[r] = static_cast<uint8_t>(count);
            count_rx = static_cast<uint16_t>(code);
            regs().EPR[r].R = static_cast<uint16_t>(usbd_ep_base(epr) & ~ep_ctr_rx);
            if (dropped) {
                rx_dropped_.store(static_cast<uint16_t>(rx_dropped_.load() + 1u));
                if (r != 0u) {
                    added.other |= uint32_t{1} << r;
                } else {
                    // Neither a setup packet nor a data stage parsed from
                    // bytes the block may not have written: both directions
                    // stalled until the next setup packet (21.2.2 (4)).
                    hold_control();
                }
            } else if (r == 0u && (epr & ep_setup) != 0u) {
                if (count == 8u) {
                    setup_ = parse_setup(reinterpret_cast<const uint8_t*>(out_buf_[0]));
                    ep0_held_ = false;   // a request the stack sees: its answers go through again
                    added.other |= uint32_t{static_cast<uint8_t>(UsbEvent::setup)} << 16;
                } else {
                    // No host sends one: both directions stalled until the
                    // next setup packet, which clears them (21.2.2 (4)).
                    hold_control();
                }
            } else {
                added.done |= uint32_t{1} << (16u + r);
            }
            if (r != 0u && out_credits_[r] != 0u && !halted) {
                // The packet is in the driver's copy: the credit recorded
                // behind it granted, from NAK, which no transaction moves.
                set_rx(r, ep_stat_valid);
            }
            if (kept) {
                // The halt written again over the completion's NAK.
                const uint16_t c = regs().EPR[r].R;
                if ((c & ep_stat_rx) != (ep_stat_stall << 12)) {
                    regs().EPR[r].R = with_rx(c, ep_stat_stall);
                }
            }
        }
        if ((epr & ep_ctr_tx) != 0u) {
            regs().EPR[r].R = static_cast<uint16_t>(usbd_ep_base(regs().EPR[r].R) & ~ep_ctr_tx);
            if (r != 0u && (halts_[r] & claim_in) != 0u) {
                // A packet the block took before the halt's store, gone: the
                // halt comes back with NAK behind it, from the completion's
                // NAK, which no transaction moves (stall()).
                const uint16_t c = regs().EPR[r].R;
                if ((c & ep_stat_tx) != (ep_stat_stall << 4)) {
                    halted_in_[r] = static_cast<uint8_t>(ep_stat_nak);
                    regs().EPR[r].R = with_tx(c, ep_stat_stall);
                }
            }
            added.done |= uint32_t{1} << r;
        }
        return added;
    }

    /// Endpoint zero stalled both ways by the driver on its own - a
    /// reception dropped, or a setup packet whose count is not 8 - which
    /// the stack never hears of: the request it is answering is abandoned,
    /// and an answer it carries out later (submit_in(0), submit_out(0),
    /// stall_control()) would turn this stall into its offer. So every
    /// hand-over answers `overtaken` until a setup packet is served or a
    /// bus reset lays endpoint zero out again (`ep0_held_`); the stall
    /// itself goes through first.
    static void hold_control() {
        ep0_held_ = false;
        (void)hand_over_control(stall_both);
        ep0_held_ = true;
    }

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
    static inline uint8_t claims_[8]{};
    static inline uint16_t type_[8]{};
    static inline uint8_t halts_[8]{};
    static inline uint8_t out_credits_[8]{};
    static_assert(ep_stat_nak == 2u);
    static inline uint8_t halted_in_[8]{2, 2, 2, 2, 2, 2, 2, 2};
    // THE TABLE'S IMAGE: every field of the buffer table the driver writes,
    // as it last wrote it (restore_table()), one entry an endpoint register
    // in the table's own order, so that one index reaches the entry and its
    // image alike
    struct Entry {
        uint16_t tx_addr;    ///< ADDRn_TX
        uint16_t tx_count;   ///< COUNTn_TX
        uint16_t rx_addr;    ///< ADDRn_RX
        /// The receive size as COUNTn_RX encodes it, fixed when the
        /// receiver is claimed: what the service writes back and the repair
        /// restores. Zero: not claimed.
        uint16_t rx_code;
    };
    static inline Entry image_[8]{};
    // the receivers whose next completion is dropped: marked by a check
    // that found the table damaged, cleared by that drop, a claim, a
    // release or a bus reset (restore_table())
    static inline uint8_t suspect_ = 0;
    // endpoint zero's hand-overs refused (hold_control())
    static inline bool ep0_held_ = false;
    static inline uint16_t next_buffer_ = usbd_fixed_bytes;
    // the registers disabled while a transaction of theirs may be under way
    // (deconfigure_endpoints(), settle())
    static inline uint8_t draining_ = 0;
    static inline uint8_t out_len_[8]{};
    static inline uint32_t out_buf_[8][usbd_packet_max / 4u]{};
    static inline UsbSetup setup_{};
    // init()'s, with the line disabled; read by the vector
    static inline DelayRate rate_{};
    template <typename T, By by>
    using Word = SharedWord<T, by, 4>;
    // the vector's counters (tallies())
    static inline Word<uint16_t, By::isr> errors_{0};
    static inline Word<uint16_t, By::isr> overruns_{0};
    static inline Word<uint16_t, By::isr> rx_repairs_{0};
    static inline Word<uint16_t, By::isr> rx_dropped_{0};
    static inline Word<uint16_t, By::isr> table_repairs_{0};
    static inline Word<uint16_t, By::isr> in_unvouched_{0};
    // the drop instant and the raise, in the device's kernel ticks: the
    // dispatch's (and the device's init()), read by any main context
    static inline Word<uint32_t, By::main> dropped_at_{0};
    static inline Word<uint32_t, By::main> raised_at_{0};
    // main context alone (the lifecycle verbs): the pull-up is known off the
    // pad since the last stamp; false at boot, which cannot vouch for it
    static inline bool line_safe_ = false;
    // main context alone: the bus-master count this controller holds
    static inline bool counted_ = false;
    // main context alone: the cold line (the file header)
    enum class BootLine : uint8_t { unread, cold, raised };
    static inline BootLine boot_line_ = BootLine::unread;
};

/// The claim this driver makes - the device's controller contract - checked
/// through a template, because a bare static_assert would instantiate the
/// controller in every translation unit, and the verbs that need the part's
/// block are refused only where they are used: a header of this stratum
/// compiles on every part.
template <bool present>
struct UsbdContract {
    static_assert(!present || UsbEndpointController<Usbd<>>,
                  "brio Usbd: this driver no longer realizes UsbEndpointController");
};
static_assert(sizeof(UsbdContract<true>) > 0);

} // namespace brio
