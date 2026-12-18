/*
 * usb.hpp
 *
 * The STM32H5's USB full-speed block (RM0481 ch. 61) in device mode, as
 * the endpoint controller the active-object device of
 * util/usb/usb_device.hpp runs on: `Usb` realizes the
 * `UsbEndpointController` contract at the packet, so the device
 * (`UsbControlPlane`) answers a host's enumeration over it and
 * util/usb/cdc_port.hpp's `UsbCdcPort` makes the chip a serial port on
 * its own connector - a console or a byte transport that a Linux host
 * binds to its own cdc-acm driver. `Usb` is a monostate (a type with
 * only static members, used without an object; the chip has one block);
 * nothing above the packet is this file's.
 *
 * A program does not drive it: it names it under the device and a
 * class, lists the device in its kernel, asks the device for the bus
 * with an event and binds the vector. The smallest use, a CDC ACM port
 * (docs/stm32h5/usb.md writes out the descriptors and the complete
 * program):
 *
 *     using Port = brio::UsbCdcPort<brio::Usb, P, 0, 1, 2, 256, 256, 3>;   // bulk OUT 2, bulk IN 3
 *     using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;
 *     extern "C" void USB_DRD_FS_IRQHandler() { Device::isr_without_edges(); }   // no edge posted
 *     brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
 *
 * WHERE IT RUNS. The block, with its 2048-byte packet memory, is on every
 * part class RM0481 covers (the H523/H533, H543/H553 and H562/H563/H573;
 * 61.2). Its 48 MHz is the controller's template argument (`UsbKernel`):
 * either the HSI48 trimmed by the CRS (`Usb`, the default), whose tolerance
 * limit is derived from the HSI48's trimming step, a data-sheet figure read
 * for the STM32H562 and H563 (DS14258 table 44) and the STM32H523 (DS14540
 * table 42, the same figures; stm32h5/crs.hpp) - so init() refuses that
 * path on every other part by name - or a PLL output at 48 MHz from the
 * crystal (`UsbOn<UsbKernel::pll3_q>`, `pll1_q`), which compiles on every
 * RM0481 class. Both have run on the STM32H562 and the STM32H523. The
 * pads (PA11/PA12 at AF10) are DS14258 table 16's and DS14540 table 15's.
 *
 * Who calls what, and from where. The device's dispatch calls init<P>(),
 * release<P>() and connect<P>(); its init() calls line_down<P>() after a
 * warm boot, before the kernel dispatches anything. init() waits, each
 * wait bounded, for VDDUSB, the HSI48 and the transceiver's start-up; it
 * disables the line first, writes the vector's own words with it disabled
 * (the one hand-over of those words), and enables it at the NVIC last.
 * release() disables the line first, drops the pull-up and gives the block
 * back. connect() runs inside a LineGuard (the line disabled at the NVIC,
 * every other interrupt open). The read-modify-writes of RCC registers that
 * other drivers' gates share (APB2ENR, CCIPR4, the HSI48's enable) are made
 * by those three verbs alone, in main context: under Tenuto one dispatch
 * runs at a time, and this stratum has no preemptive platform. pend()
 * raises the line at the NVIC (its set-pending register) and touches
 * nothing of the block, so it is legal in every state of it, released
 * included. Every other verb of the contract is the vector's, called from
 * inside UsbControlPlane::isr() in the handler the program binds as
 * USB_DRD_FS_IRQHandler; none takes a guard. Nothing in them waits but the
 * erratum's 800 ns per received packet (below). Storage: submit_in() copies
 * the caller's packet into the packet memory, so the span is free when it
 * returns; out_data() hands out the driver's own copy of the last packet,
 * in SRAM, valid until the next take_events() that reports a packet on
 * that endpoint. The readbacks are register or table loads that change
 * nothing - but remote_wakeup(), a bench verb that writes CNTR inside the
 * LineGuard it takes itself.
 *
 * What this block is, and why it is not ch32vx03/usb.hpp's. The F1-line
 * device peripheral (the CH32V203's Usbd) is its ancestor: endpoint
 * registers whose status fields are toggles, a buffer description table in
 * a packet memory the program lays out. But the register description is
 * not the same: the packet memory here is 2048 bytes addressed by 32-bit
 * words (there, 512 bytes through a halfword window), the descriptor table
 * sits at offset zero with no BTABLE register, the endpoint registers are
 * 32 bits with host-channel fields above the device ones (CHEPnR), the
 * pull-up is a bit of this block (BCDR.DPPU) and not of a neighbour, and
 * there are a host mode, LPM, battery-charging detection and a transceiver
 * supply of its own. An IP stratum is born at the second family whose
 * register description is IDENTICAL, which these two are not - so the
 * engine below is written from RM0481 and nothing of it is the CH32's.
 *
 * WHAT THE SILICON OFFERS THAT BEARS ON COST, and what is taken
 * (docs/stm32h5/usb.md has the inventory as a table):
 *
 *  - DOUBLE-BUFFERED BULK (61.5.3): taken for every bulk OUT endpoint that
 *    has its number to itself. Its register is then one-way and owns both
 *    descriptor words: the hardware fills one buffer while the driver
 *    reads the other, and the data toggle selects which (DTOGRX, with
 *    DTOGTX standing in as SW_BUF, the driver's half). A completion leaves
 *    the endpoint refusing the next packet (DTOG == SW_BUF, "a buffer
 *    conflict", masked as NAK) until SW_BUF is toggled - so the toggle is
 *    the FIRST store of the completion's service, in the same store that
 *    clears VTRX, before the erratum's wait and the copy - when the class
 *    holds a CREDIT beyond the packet just received (a credit: one
 *    submit_out() the driver has not yet answered with a completion);
 *    with none, the grant waits for the class's next submit_out(). The
 *    window in which the host's next OUT token meets a NAK shrinks to the
 *    interrupt entry and two register accesses.
 *  - TWO CREDITS ON A SINGLE-BUFFERED OUT TOO: `out_slots` is 2 for every
 *    bulk OUT, so the class's credit count does not depend on the endpoint
 *    numbering. A single-buffered OUT holds one packet in the hardware and
 *    records the second credit; its service re-arms the register (STATRX to
 *    VALID) as soon as the packet is in the driver's own copy, which is
 *    61.5.2's order (the flag cleared, the count read, the packet processed,
 *    then VALID) with "processed" meaning copied out of the packet memory.
 *    So the NAK window of a single buffer is the service's wait and copy,
 *    not the class's work. A submit_out() that finds a packet armed or a
 *    completion standing unserved (VTRX) records its credit and never
 *    grants: VALID then would give the hardware buffer B over a packet the
 *    service has not read.
 *  - A bulk IN stays single-buffered: the stack hands a controller one IN
 *    packet at a time (`in_slots` is one), and with one packet in hand a
 *    second buffer has nothing to hold.
 *  - ENDPOINT NUMBERS FREE OF REGISTER INDICES: a register answers the
 *    endpoint number its EA field names (61.6.7), so registers are handed
 *    out in claim order and any number 1..15 is accepted. The one rule
 *    (61.6.7): two enabled registers must not carry the same number - so
 *    the two directions of one number share one register, single-buffered
 *    and of one type, and a double-buffered bulk OUT whose IN twin is
 *    claimed after it is folded back into a shared register at that claim.
 *    The CDC class with distinct bulk numbers (its `ep_data_in`) is what
 *    gets the double buffer.
 *  - THE PACKET MEMORY, laid out once and never allocated: the descriptor
 *    table at 0x000 (eight entries of two words, 61.7), then two 64-byte
 *    buffers per register, A and B, at 0x040 + 128 x r; 1088 of the 2048
 *    bytes for every endpoint this block can have at full speed's 64-byte
 *    packets, so no claim can run it out (static_assert below) and the
 *    budget is the eight registers, which fits() counts at compile time.
 *  - THE INTERRUPT LINE: one, with CTR, RST_DCON, SUSP, WKUP, ERR and
 *    PMAOVR enabled; SOF and ESOF masked (a thousand interrupts a second
 *    for a frame number FNR holds anyway).
 *  - NO DMA: the block has none; the CPU copies, 16 word accesses per
 *    64-byte packet. The cost per packet is counted in the document.
 *
 * ENDPOINT ZERO AT A SETUP PACKET, and the window that remains. When the
 * block takes a SETUP on a control endpoint it sets DTOGTX to 1 and DTOGRX
 * to 0 and BOTH STATTX and STATRX to NAK (61.5.2, "Control transfers in
 * Device mode"), whatever they stood at; it takes the SETUP at VALID, NAK
 * or STALL alike, and refuses it with no handshake only while a VTRX of
 * that register stands unserved, when the host must send it again. So the
 * block withdraws endpoint zero's offers and its stall by itself in the
 * same instant it takes the setup packet, and a bus reset disables every
 * endpoint register (61.5.2, "USB bus reset"): withdraw_control() has
 * nothing left to do, and withdraw_if_overtaken() answers false - an
 * offer made before a setup packet is gone the moment it lands. What
 * remains is the toggle field's own race. STATTX and STATRX invert on a
 * written one (61.6.7), so a hand-over is a store computed from a read of
 * CHEP0R: a setup packet that lands between the read and the store has set
 * the status to NAK, and the store, computed for the status before it,
 * inverts NAK into VALID (or STALL) - the abandoned request's answer
 * offered, or its stall standing, over the new one. submit_in(0),
 * submit_out(0) and stall_control() therefore read CHEP0R, answer
 * `overtaken` if a setup packet stands unserved (VTRX and SETUP both set),
 * make the store, read CHEP0R again and, when a setup packet stands now,
 * bring both statuses back to NAK with a store computed from that second
 * read, and answer `overtaken`. No other setup packet can land after the
 * second read, the block refusing one while that VTRX stands; what can
 * still move the status is the host's next token on endpoint zero, which
 * a stale VALID or STALL answers, and the host sends it no sooner than an
 * inter-packet gap and a token's address and endpoint after the setup
 * packet's handshake, 29 bit times, 2410 ns at the fastest rate
 * full speed allows (USB 2.0 7.1.11, 7.1.18.1, 8.4.1; `usb_host_gap_ns`,
 * util/usb/device.hpp). So the hand-over closes the
 * race exactly when its WINDOW - from the first read to the corrective
 * store - is shorter than that, and the window is a figure of the
 * program's clock and of the other bus masters running beside the core:
 * `handover_window_ns<Clock>(contention)` computes it at compile time from
 * the longest path's instructions and accesses as the release listing
 * counts them (`usb_handover_longest`, docs/stm32h5/usb.md, "Endpoint zero
 * at a setup packet") and the cost model usb_path_ns() states. With the
 * core alone on its buses (`usb_alone`) it is 432 ns at 250 MHz, 2401 ns at
 * 45 MHz - 9 ns under the host's gap, the least clock that closes it - and
 * 9.0 us at the 12 MHz init() accepts. Every other master that fetches from
 * the same SRAM or reaches the same bridge adds its longest transfer before
 * each of the core's accesses (UsbContention): under the worst the GPDMA can
 * bring (`usb_gpdma_worst`, its four ports each with a burst of 16 bytes)
 * the window is 19.4 us at 250 MHz, open at every clock. `handover_closed<
 * Clock>(contention)` says whether it is under the host's gap. An open
 * window compiles - a refusal would forbid a low-power program the block's
 * own floor allows, and every program that runs the GPDMA - and what it
 * leaves is the RP controllers' kind of residual window (docs/design/usb.md,
 * "Endpoint zero between a setup packet and its answer"): a host that
 * abandons a request and sends the next setup packet and its token within
 * the window can meet the stale status. Those reads and stores run from
 * SRAM (`.ram_text.brio`, hand_over_control()), never waiting on the flash
 * - a fetch from a bank under erase would stall there for the erase. The
 * packet's copy into buffer A comes before the first read and is outside
 * the window: a setup packet lands in buffer B.
 *
 * THE DROP INSTANT (util/usb/usb_device.hpp, the controller's contract):
 * the kernel tick at which the pull-up last left the wire. The pull-up is
 * BCDR.DPPU, the block's own 1.5 kOhm on D+ (61.6.6), and the pad follows
 * the bit at once: this block has no isolation latch that holds the pad
 * through a reset. A system reset of any source and a Standby's exit put
 * every register of the core domain at its reset value (RM0481 11.3.1,
 * 11.3.2), BCDR among them, so the line drops at the reset itself; after a
 * warm boot the device's init() calls line_down(), which resets the block
 * (APB2RSTR) and stamps that instant - later than the true drop, so the
 * first attach waits at least the minimum. connect(false) and release()
 * stamp where they clear DPPU; init() stamps when it resets a block whose
 * line nothing vouched for (`line_safe_` false: at boot, or after
 * connect(true)).
 *
 * THE COLD LINE (cold_line()): whether the pull-up has not risen since a
 * boot that proves it was off the wire for the whole outage, so that the
 * first raise needs no minimum. Read once, at the first call (the device's
 * init(), before anything brings the block up): a cold boot by
 * stm32h5/reset.hpp's Reset::boot_cause() AND the block's bus clock found
 * gated (APB2ENR.USBEN clear, its reset value) - an image loaded and
 * started by a debugger without a reset finds the previous program's block
 * running, and reads warm whatever the record says. connect(true) ends it.
 *
 * THE SUPPLY. The transceivers are powered from VDDUSB and isolated from
 * the block until PWR_USBSCR.USB33SV says the supply is valid (10.4.6);
 * init() calls Pwr::usb_supply(true), which waits for the level detector.
 * The block has no VBUS input (table 685), so the report never carries the
 * cable's supply: a cable pulled from a board with its own supply ends no
 * session the device can see, the bus goes idle and the block reports a
 * suspend after 3 ms of it (61.6.2, SUSP), which closes the port.
 *
 * ES0565 2.20.1, the one USB erratum of the STM32H562, and ES0621 2.19.1,
 * the same text for the STM32H523: during OUT
 * transfers the CTR interrupt "is triggered a little before the last USB
 * SRAM accesses have completed", and the workaround is "a small delay ...
 * 800 ns in Full Speed mode" before the packet memory is read. The delay
 * is a spin on the DWT cycle counter (CycleCounter::init() in init()),
 * 800 ns of the clock type's rate rounded up - 200 cycles at 250 MHz -
 * counted from the service's entry (the cycle counter read before the
 * endpoint register), so the endpoint register's store that clears VTRX
 * falls inside it and the rest is spun before the count and the bytes are
 * read; counted from the completion's rise the wait is longer still. A
 * counted loop would not do: behind the instruction cache and the flash's
 * wait states it has no lower bound on its time.
 *
 * The clock. The block wants 48 MHz on USB_ker_ck and an APB2 clock of
 * 12 MHz at least (61.5.2's note). The default is the HSI48 (RCC_CCIPR4
 * USBSEL = 11), trimmed to the host's start-of-frame by the CRS
 * (stm32h5/crs.hpp): a crystal-less clock that leaves SYSCLK free; init()
 * starts both. The other is PLL1's or PLL3's Q output (USBSEL 01, 10) at
 * exactly 48 MHz, which the program's Clock type runs (PllOutputs,
 * stm32h5/clock.hpp) from the HSE: full speed allows the data rate 0.25 %
 * (2500 ppm, USB 2.0 7.1.11), and the HSI (0.47 % at 30 C, then a drift of
 * -2..+1 % over -40..130 C, DS14258 table 45, DS14540 table 43) and the CSI
 * (1 % at 30 C, then -11..+7.5 %, tables 46 and 44) cannot promise that
 * with no reference to trim
 * them, so a PLL on either is refused at compile time. On that path the CRS
 * is not started and the HSI48 not touched.
 *
 * Sleep. The block needs its 48 MHz and its bus clock to see the host, and
 * a Stop turns the HSI48 and the PLLs off (RM0481 11.4.9): the deepest rung
 * that keeps them is Sleep, `light`, the controller's ceiling attached and
 * suspended alike (a low-power suspend through Stop is a gap, below).
 *
 * Not covered yet, each with its reason (docs/stm32h5/usb.md): host mode
 * (brio has no host side, by decision); isochronous endpoints and the
 * 512-byte threshold (no class streams); a double-buffered bulk IN (the
 * stack's one packet per endpoint); LPM (the stack's descriptors declare
 * USB 2.00 with no BOS descriptor, so no host sends an LPM token); battery
 * charging detection (born with a program that draws more than a standard
 * port gives); the SOF pulse on a pad (born with its first user, the pad
 * being one other functions want); the control endpoint's STATUS_OUT and
 * STALL-ahead of 61.5.2 (the contract does not tell the controller which
 * stage the stack is in); VBUS sensing (the block has no VBUS input, table
 * 685); remote wake-up acted on by the stack (remote_wakeup() is a bench
 * verb); a low-power suspend with the system in Stop (the CRS freezes and
 * the HSI48 stops there; a meter would measure it).
 */
#pragma once

#include <stdint.h>
#include <string.h>

#include <span>

#include "stm32h5xx.h"

#include "kernel/platform.hpp"
#include "kernel/shared.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/crs.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/reset.hpp"
#include "util/usb/usb_device.hpp"

namespace brio {

// ---- the registers (RM0481 61.6.8) ----------------------------------------------------
/// The block's register file, written here from 61.6.8 because the
/// header's USB_DRD_TypeDef does not exist on every H5 header this file
/// must compile on (the H5Ex/H5Fx); test/family_stm32h5/usb.cpp pins
/// every offset to the vendor's type where it exists.
struct UsbRegs {
    volatile uint32_t CHEP[8];   ///< 0x00..0x1C, CHEPnR
    uint32_t reserved0[8];
    volatile uint32_t CNTR;      ///< 0x40
    volatile uint32_t ISTR;      ///< 0x44
    volatile uint32_t FNR;       ///< 0x48
    volatile uint32_t DADDR;     ///< 0x4C
    uint32_t reserved1;
    volatile uint32_t LPMCSR;    ///< 0x54
    volatile uint32_t BCDR;      ///< 0x58
};

/// USB_CNTR (61.6.1)
inline constexpr uint32_t usb_cntr_usbrst = 1u << 0;
inline constexpr uint32_t usb_cntr_pdwn = 1u << 1;
inline constexpr uint32_t usb_cntr_susprdy = 1u << 2;
inline constexpr uint32_t usb_cntr_suspen = 1u << 3;
inline constexpr uint32_t usb_cntr_l2res = 1u << 4;
inline constexpr uint32_t usb_cntr_esofm = 1u << 8;
inline constexpr uint32_t usb_cntr_sofm = 1u << 9;
inline constexpr uint32_t usb_cntr_rst_dconm = 1u << 10;
inline constexpr uint32_t usb_cntr_suspm = 1u << 11;
inline constexpr uint32_t usb_cntr_wkupm = 1u << 12;
inline constexpr uint32_t usb_cntr_errm = 1u << 13;
inline constexpr uint32_t usb_cntr_pmaovrm = 1u << 14;
inline constexpr uint32_t usb_cntr_ctrm = 1u << 15;
inline constexpr uint32_t usb_cntr_host = 1u << 31;

/// USB_ISTR (61.6.2). Every event flag is rc_w0: cleared by a store with
/// a zero in it and ones everywhere else (a read-modify-write would clear
/// a flag raised between the read and the write, 61.6.2). CTR, DIR and IDN
/// are read-only: CTR falls when the endpoint's own VTRX/VTTX do.
inline constexpr uint32_t usb_istr_idn = 0xFu;
inline constexpr uint32_t usb_istr_dir = 1u << 4;
inline constexpr uint32_t usb_istr_l1req = 1u << 7;
inline constexpr uint32_t usb_istr_esof = 1u << 8;
inline constexpr uint32_t usb_istr_sof = 1u << 9;
inline constexpr uint32_t usb_istr_rst_dcon = 1u << 10;
inline constexpr uint32_t usb_istr_susp = 1u << 11;
inline constexpr uint32_t usb_istr_wkup = 1u << 12;
inline constexpr uint32_t usb_istr_err = 1u << 13;
inline constexpr uint32_t usb_istr_pmaovr = 1u << 14;
inline constexpr uint32_t usb_istr_ctr = 1u << 15;

/// USB_FNR (61.6.3), USB_DADDR (61.6.4), USB_BCDR (61.6.6)
inline constexpr uint32_t usb_fnr_fn = 0x7FFu;
inline constexpr uint32_t usb_fnr_lck = 1u << 13;
inline constexpr uint32_t usb_fnr_rxdm = 1u << 14;
inline constexpr uint32_t usb_fnr_rxdp = 1u << 15;
inline constexpr uint32_t usb_daddr_add = 0x7Fu;
inline constexpr uint32_t usb_daddr_ef = 1u << 7;
inline constexpr uint32_t usb_bcdr_dppu = 1u << 15;

/// USB_CHEPnR (61.6.7), the device half and the host half's flags.
inline constexpr uint32_t usb_chep_ea = 0xFu;
inline constexpr uint32_t usb_chep_stattx = 3u << 4;
inline constexpr uint32_t usb_chep_dtogtx = 1u << 6;
inline constexpr uint32_t usb_chep_vttx = 1u << 7;
inline constexpr uint32_t usb_chep_kind = 1u << 8;
inline constexpr uint32_t usb_chep_utype = 3u << 9;
inline constexpr uint32_t usb_chep_setup = 1u << 11;
inline constexpr uint32_t usb_chep_statrx = 3u << 12;
inline constexpr uint32_t usb_chep_dtogrx = 1u << 14;
inline constexpr uint32_t usb_chep_vtrx = 1u << 15;
/// The host half's flags, rc_w0 like VTRX and VTTX: THREE_ERR_RX[30:29],
/// THREE_ERR_TX[28:27], ERR_RX[26], ERR_TX[25], NAK[23]. The rw fields
/// LS_EP[24] and DEVADDR[22:16] are kept as read.
inline constexpr uint32_t usb_chep_host_flags = (3u << 29) | (3u << 27) | (1u << 26) | (1u << 25) | (1u << 23);
inline constexpr uint32_t usb_chep_host_fields = (1u << 24) | (0x7Fu << 16);

/// THE STORE THAT CHANGES NOTHING. STATRX, STATTX, DTOGRX and DTOGTX
/// invert on a one and stay on a zero; VTRX, VTTX and the host flags clear
/// on a zero and stay on a one; the rest is plain. So a store of
/// `(read & usb_chep_keep) | usb_chep_invariant` leaves every field as it
/// is, and every verb below is that store with the one change it wants.
inline constexpr uint32_t usb_chep_keep = usb_chep_ea | usb_chep_kind | usb_chep_utype | usb_chep_host_fields;
inline constexpr uint32_t usb_chep_invariant = usb_chep_vtrx | usb_chep_vttx | usb_chep_host_flags;

/// UTYPE codes (table 694) - not the descriptor's order: bulk is 00 here
/// and 10 on the wire.
inline constexpr uint32_t usb_utype_bulk = 0u << 9;
inline constexpr uint32_t usb_utype_control = 1u << 9;
inline constexpr uint32_t usb_utype_interrupt = 3u << 9;

/// STATRX/STATTX codes (tables 693, 696), at the field's position zero.
inline constexpr uint32_t usb_stat_disabled = 0u;
inline constexpr uint32_t usb_stat_stall = 1u;
inline constexpr uint32_t usb_stat_nak = 2u;
inline constexpr uint32_t usb_stat_valid = 3u;

/// What a store does to CHEPnR (61.6.7): STATRX, STATTX, DTOGRX and DTOGTX
/// invert where the store has a one, VTRX, VTTX and the host flags clear
/// where it has a zero, SETUP is read-only and the rest takes the value
/// stored. The register's own rule, for the checks that a store computed
/// from one read does what it should on whatever the hardware made of the
/// register since (test/family_stm32h5/usb.cpp).
constexpr uint32_t usb_chep_stored(uint32_t now, uint32_t store) {
    constexpr uint32_t toggles = usb_chep_statrx | usb_chep_stattx | usb_chep_dtogrx | usb_chep_dtogtx;
    return ((now ^ store) & toggles) | (now & store & usb_chep_invariant) | (store & usb_chep_keep) |
           (now & usb_chep_setup);
}

/// The store that changes nothing, from the read `chep`, before the one
/// change a verb ORs in.
constexpr uint32_t usb_chep_base(uint32_t chep) { return (chep & usb_chep_keep) | usb_chep_invariant; }

/// A halt's release on a transmit direction (UsbOn::stall()), one store
/// from the read `chep`: DTOGTX to DATA0 (USB 2.0 9.4.5), and, from STALL -
/// which no transaction moves - STATTX to `back`; from any other status the
/// status's bits are written zero, so a transaction that ends between the
/// read and the store keeps the NAK it left.
constexpr uint32_t usb_release_tx(uint32_t chep, uint32_t back) {
    const bool halted = (chep & usb_chep_stattx) == (usb_stat_stall << 4);
    return usb_chep_base(chep) | (chep & usb_chep_dtogtx) |
           (halted ? ((chep & usb_chep_stattx) ^ (back << 4)) : 0u);
}
/// The same on a single-buffered receive direction: from STALL, VALID when
/// the class holds a `credit` and no completion stands unserved (VTRX,
/// which cannot rise under STALL), NAK otherwise; from any other status,
/// DTOGRX alone.
constexpr uint32_t usb_release_rx(uint32_t chep, bool credit) {
    const bool halted = (chep & usb_chep_statrx) == (usb_stat_stall << 12);
    const uint32_t back = credit && (chep & usb_chep_vtrx) == 0u ? usb_stat_valid : usb_stat_nak;
    return usb_chep_base(chep) | (chep & usb_chep_dtogrx) |
           (halted ? ((chep & usb_chep_statrx) ^ (back << 12)) : 0u);
}
/// The same on a double-buffered receive direction (61.5.3): DTOGRX to
/// DATA0 and SW_BUF (DTOGTX) set opposite it - a grant - or equal to it - a
/// buffer conflict, nothing taken. From STALL the grant is a `credit` with
/// no completion standing, and STATRX comes back to VALID with it or to NAK
/// without. From any other status the grant is the one the read shows
/// (DTOGRX and SW_BUF apart) and STATRX's bits are written zero; a read in
/// conflict - every completion leaves one - is a register no transaction
/// moves.
constexpr uint32_t usb_release_double(uint32_t chep, bool credit) {
    const bool halted = (chep & usb_chep_statrx) == (usb_stat_stall << 12);
    const bool granted = ((chep & usb_chep_dtogrx) != 0u) != ((chep & usb_chep_dtogtx) != 0u);
    const bool grant = halted ? (credit && (chep & usb_chep_vtrx) == 0u) : granted;
    const uint32_t back = grant ? usb_stat_valid : usb_stat_nak;
    return usb_chep_base(chep) | (chep & usb_chep_dtogrx) |
           ((chep & usb_chep_dtogtx) ^ (grant ? usb_chep_dtogtx : 0u)) |
           (halted ? ((chep & usb_chep_statrx) ^ (back << 12)) : 0u);
}

/// The kernel clock and the bus floor (61.4.3, 61.5.2's note).
inline constexpr uint32_t usb_kernel_hz = 48'000'000u;
inline constexpr uint32_t usb_min_pclk_hz = 12'000'000u;

// ---- endpoint zero's hand-over window (the file header) ------------------------------
// The host's least gap before its next token is util/usb/device.hpp's
// usb_host_gap_ns, 29 bit times, 2410 ns.

/// The longest transaction full speed carries on a bulk or interrupt
/// endpoint of this block, from its token to its handshake, in bit times:
/// the token (32 bits, at most 4 stuffed - one in six past the SYNC - and
/// the 3 of its end), the longest turn-around (18, USB 2.0 7.1.18), a data
/// packet of 64 bytes (544 bits, at most 90 stuffed, 3), the turn-around
/// again and the handshake (16 bits, 2 stuffed, 3) - 733 bit times, 61.2 us
/// at the slowest data rate full speed allows (7.1.11), used as 62 us.
/// deconfigure_endpoints() waits it out before a register it disabled is
/// laid out again.
inline constexpr uint32_t usb_transaction_max_ns = 62'000u;
static_assert((39ull + 18u + 637u + 18u + 21u) * 1'000'000'000ull / 11'970'000ull < usb_transaction_max_ns);

/// A path through the driver's code as the release listing counts it -
/// every instruction, and among them the taken branches (a call and a
/// return included), the loads from the literal pool beside the code, the
/// accesses to the block over APB2 (a register; a word of the packet
/// memory counts two, below), and the registers a multiple load or store
/// (push, pop, ldm, stm, ldrd, strd) moves beyond its first - for the cost
/// model below.
struct UsbPath {
    uint16_t instructions;
    uint16_t taken_branches;
    uint16_t literal_loads;
    uint16_t block_accesses;
    uint16_t extra_registers;
};

/// The longest path of endpoint zero's hand-over (the file header), a
/// stall's, from the first read of CHEP0R to the corrective store, both
/// included: 33 instructions, 4 taken branches, 3 literal loads, 4 CHEP0R
/// accesses (two reads, two stores), no multiple transfer -
/// test_stm32h5_usb's release listing on the stm32h562rg-release and
/// stm32h562vg-release presets, the same code on both (docs/stm32h5/usb.md).
inline constexpr UsbPath usb_handover_longest{33u, 4u, 3u, 4u, 0u};

/// A path's cost in the cost model below, split by the clock each part
/// runs on.
struct UsbPathCycles {
    uint32_t hclk;   ///< the core's instructions and the AHB side of each access
    uint32_t pclk;   ///< the APB2 side of each access
};

/// THE COST MODEL, an upper bound for a path run from SRAM or from flash
/// behind a warm instruction cache, with the core on HCLK and the block on
/// PCLK2: two HCLK cycles an instruction (the Cortex-M33 issues most in
/// one, and neither the SRAM nor a cache hit adds a wait state), three
/// more a taken branch (the pipeline's refill), two more a literal load (a
/// data access on the bus the fetch uses), one more for each register a
/// multiple transfer moves beyond its first, and for each access to the
/// block four HCLK cycles on the AHB side of the bridge and two PCLK2
/// cycles on the APB, whose transfer is a setup and an access phase (AMBA
/// APB). A packet-memory word costs two accesses: the block's arbiter
/// gives the CPU priority but reserves half the memory's bandwidth for the
/// USB side (61.4.5), so each CPU access may wait one of the block's.
/// Letter h of test_stm32h5_usb times paths through this code and judges
/// each under this model's figure.
constexpr UsbPathCycles usb_path_cycles(UsbPath p) {
    return {2u * p.instructions + 3u * p.taken_branches + 2u * p.literal_loads + p.extra_registers +
                4u * p.block_accesses,
            2u * p.block_accesses};
}
/// The same in nanoseconds at the two clocks, each part rounded up.
constexpr uint32_t usb_path_ns(UsbPath p, uint32_t hclk_hz, uint32_t pclk_hz) {
    const UsbPathCycles c = usb_path_cycles(p);
    return static_cast<uint32_t>((uint64_t{c.hclk} * 1'000'000'000ull + hclk_hz - 1u) / hclk_hz +
                                 (uint64_t{c.pclk} * 1'000'000'000ull + pclk_hz - 1u) / pclk_hz);
}
static_assert(usb_path_ns(usb_handover_longest, 250'000'000u, 250'000'000u) == 432u);
static_assert(usb_path_ns(usb_handover_longest, usb_min_pclk_hz, usb_min_pclk_hz) == 9'001u);
static_assert(usb_path_ns(usb_handover_longest, 45'000'000u, 45'000'000u) + 9u == usb_host_gap_ns &&
              usb_path_ns(usb_handover_longest, 44'000'000u, 44'000'000u) >= usb_host_gap_ns,
              "the file header's threshold: alone on its buses, the window closes from 45 MHz up, 9 ns to spare");

/// ANOTHER BUS MASTER. The cost model counts the core alone. Each access
/// the core makes to a slave of the bus matrix - an instruction fetch or a
/// literal load from the SRAM the hand-over runs from, a store to the stack,
/// an access to the block behind the AHB1 bridge - can first wait for one
/// transfer of every other master requesting that slave: the matrix
/// arbitrates by round robin (RM0481 2.1.7). The other masters a brio
/// program runs are the two GPDMAs' four master ports (2.1.5). A GPDMA
/// transfer is a single or a burst of at most half its channel's FIFO, 16
/// bytes on channels 4 to 7 (16.4.10): 16 cycles at byte beats on an SRAM,
/// which the matrix serves with no wait state (2.1.3's note), 4 at word
/// beats; a transfer to a peripheral holds the bridge for the 4 HCLK and 2
/// PCLK2 cycles of the core's own access, 6 cycles with every bus of this
/// stratum at the system clock. The core's accesses in a path: for every
/// instruction a fetch (a 32-bit fetch holds one or two) and at most one
/// data transfer (a literal, the stack, the block), two more fetches per
/// taken branch (the target's word, and a word fetched past the branch
/// before it was taken - fetches may be speculative, PM0264 2.3.6, and the
/// core's manuals give no depth, so this one word is the model's
/// assumption, which letter h of test_stm32h5_usb checks under sixteen
/// copies), and every register a multiple transfer moves beyond its first.
/// The SDMMCs and the Ethernet MAC, masters too, have no brio driver and
/// are not counted.
struct UsbContention {
    uint8_t masters;           ///< other masters requesting the same slaves
    uint8_t transfer_cycles;   ///< the longest transfer one of them makes, in system clock cycles
};
/// The core alone on its buses: the cost model as it stands.
inline constexpr UsbContention usb_alone{0u, 0u};
/// The worst brio's own DMA can bring: the four GPDMA ports, each with a
/// 16-beat burst of bytes.
inline constexpr UsbContention usb_gpdma_worst{4u, 16u};

/// The core's accesses to the bus matrix along a path (above).
constexpr uint32_t usb_path_accesses(UsbPath p) {
    return 2u * p.instructions + 2u * p.taken_branches + p.extra_registers;
}
/// What `c` adds to a path at most, in system clock cycles.
constexpr uint32_t usb_contention_cycles(UsbPath p, UsbContention c) {
    return usb_path_accesses(p) * c.masters * c.transfer_cycles;
}
/// A path's figure in nanoseconds with every bus at `hz`, under `c`.
constexpr uint32_t usb_path_ns(UsbPath p, uint32_t hz, UsbContention c) {
    const UsbPathCycles k = usb_path_cycles(p);
    const uint64_t cycles = uint64_t{k.hclk} + k.pclk + usb_contention_cycles(p, c);
    return static_cast<uint32_t>((cycles * 1'000'000'000ull + hz - 1u) / hz);
}
static_assert(usb_path_accesses(usb_handover_longest) == 74u);
static_assert(usb_path_ns(usb_handover_longest, 250'000'000u, usb_gpdma_worst) == 19'376u,
              "the file header: under the GPDMA's worst the window is open at every clock");

/// USB_ker_ck's source, RCC_CCIPR4.USBSEL (11.8.43), the enumerator's value
/// the field's code: the HSI48 trimmed by the CRS, or a PLL output at 48 MHz
/// that the program's Clock type runs from the crystal. Code 10 is PLL3's Q
/// output, and PLL2's on the H543/H553, which have no PLL3 and spell it
/// `usb_pll2_q<>`: that name exists there alone, and does not compile on a
/// part whose code 10 is PLL3's Q.
enum class UsbKernel : uint8_t { pll1_q = 1, pll3_q = 2, hsi48 = 3 };
template <bool here = pll2_stands_for_pll3>
    requires here
inline constexpr UsbKernel usb_pll2_q = UsbKernel::pll3_q;

/// The PLL output behind a PLL kernel on this part (code 10: PLL3's Q, or
/// PLL2's where PLL3 is missing); PLL1's P for the HSI48, which names none.
constexpr PllOutput usb_kernel_pll(UsbKernel k) {
    return k == UsbKernel::pll1_q ? PllOutput::pll1_q
                                  : (k == UsbKernel::pll3_q ? (pll3_present ? PllOutput::pll3_q : PllOutput::pll2_q)
                                                            : PllOutput::pll1_p);
}

// ---- the packet memory, laid out once (61.5.2, 61.7) ---------------------------------
inline constexpr uint16_t usb_pma_bytes = 2048u;
inline constexpr uint16_t usb_packet_max = 64u;
inline constexpr uint8_t usb_registers = 8u;
/// Buffer A of register r: its transmit buffer, or the first of a double
/// buffer; B, 64 bytes on, its receive buffer or the second.
constexpr uint16_t usb_buffer_a(uint8_t r) { return static_cast<uint16_t>(0x40u + 128u * r); }
constexpr uint16_t usb_buffer_b(uint8_t r) { return static_cast<uint16_t>(usb_buffer_a(r) + usb_packet_max); }
static_assert(usb_buffer_a(0) >= 8u * usb_registers, "the buffers start above the descriptor table");
static_assert(usb_buffer_b(usb_registers - 1u) + usb_packet_max <= usb_pma_bytes,
              "every register's two 64-byte buffers fit the 2048-byte packet memory");

/// A receive descriptor word (61.7.2/61.7.3): BLSIZE = 1, NUM_BLOCK = 1 -
/// one 32-byte block more than the first, 64 bytes (table 698) - over the
/// buffer at `offset`. COUNT_RX (bits 25:16) is the hardware's.
constexpr uint32_t usb_rx_descriptor(uint16_t offset) { return (1u << 31) | (1u << 26) | offset; }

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
            if (max == 0u || max > usb_packet_max) {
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
    return count <= usb_registers - 1u ? UsbFit::ok : UsbFit::registers;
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
 * The device controller (the file header). A class template so that its
 * 48 MHz source is a fact of the type the device names, and so that its
 * verbs - RM0481's facts - are refused on use where the block is absent or
 * its manual was not read (device_tables.hpp's usb_known); programs name
 * `Usb` (the HSI48 and the CRS) or `UsbOn<UsbKernel::pll3_q>`.
 */
template <UsbKernel kernel = UsbKernel::hsi48, bool known = usb_known>
struct UsbOn {
    UsbOn() = delete;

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
    static constexpr uint16_t max_packet = usb_packet_max;
    static constexpr IRQn_Type irq_line = usb_irq;

    static UsbRegs& regs() { return *reinterpret_cast<UsbRegs*>(usb_base); }

    /// Whether a configuration descriptor's endpoints fit the block
    /// (usb_fit()): every number in 1..15 a register of its own, both
    /// directions of one number sharing it, seven at most, bulk or
    /// interrupt, packets of 64 bytes at most. A compile-time verdict
    /// UsbControlPlane asserts.
    static constexpr bool fits(std::span<const uint8_t> configuration) {
        return usb_fit(configuration) == UsbFit::ok;
    }

    /// Endpoint zero's hand-over window at the clock type `C` (the file
    /// header): the longest path from the first read of CHEP0R to the
    /// corrective store, an upper bound in nanoseconds from the cost model
    /// at C's clock, with the core alone on its buses or under the other
    /// masters `c` names (UsbContention). A compile-time figure.
    template <typename C>
    static constexpr uint32_t handover_window_ns(UsbContention c = usb_alone) {
        static_assert(apb_hz(C{}, ApbBus::apb2) == C::hz, "brio Usb: the model adds HCLK and PCLK2 cycles");
        return usb_path_ns(usb_handover_longest, C::hz, c);
    }
    /// Whether that window is shorter than the host's least gap before its
    /// next token (usb_host_gap_ns): the clocks, and the bus loads, at which
    /// the hand-over's second read leaves no stale status a host can meet.
    template <typename C>
    static constexpr bool handover_closed(UsbContention c = usb_alone) {
        return handover_window_ns<C>(c) < usb_host_gap_ns;
    }

    // ---- the dispatch's verbs ---------------------------------------------------------
    /**
     * Bring the block up: the transceivers' supply (Pwr::usb_supply), the
     * HSI48 started and the CRS trimming it to the host's frames (on the
     * HSI48 path), USBSEL, PA11 and PA12 at AF10, the block's clock and a
     * reset pulse, then 61.5.2's sequence - PDWN cleared, tSTARTUP waited
     * (1 us, DS14258 table 118, DS14540 table 112), USBRST cleared, ISTR
     * cleared - the descriptor table and endpoint zero laid out, the
     * interrupts enabled at the block and, last, at the NVIC. The pull-up stays down: the device
     * raises it when it is ready to answer.
     *
     * The device's dispatch calls it, the line disabled (released or never
     * enabled; disabled again here first). Checked at compile time: the
     * block exists and is known; on the HSI48 the part is an STM32H562,
     * H563 or H523 (the CRS's tolerance limit, the file header); on a PLL
     * the output runs at exactly 48 MHz from the HSE; the APB2 clock (every bus at
     * `hz`, stm32h5/clock.hpp) is 12 MHz or more. Not refused: a clock whose
     * hand-over window is longer than the host's gap (handover_closed(),
     * the file header). False when VDDUSB never reads ready, the HSI48 does
     * not start, the CRS refuses, or the core has no cycle counter for the
     * erratum's wait; the block is then left off, and what init() had
     * turned on for it is turned off again - the VDDUSB detector and the
     * isolation, and the HSI48 - where it found them off. The reset pulse
     * drops a pull-up nothing vouched for, so the instant is stamped then
     * (the file header). The block's two tallies are not touched: they
     * count from the image's start, never cleared (UsbBlockTallies).
     */
    template <Platform P, typename C>
    static bool init(C) {
        static_assert(C::is_static,
                      "brio Usb: a DynamicClock is refused - init() counts the erratum's wait, tSTARTUP and the "
                      "drain of a transaction in core cycles of one rate, and the hand-over window "
                      "(handover_window_ns) is a figure of one HCLK; run the device under a static Clock");
        static_assert(known, "brio Usb: the USB device is RM0481 ch. 61's; this part has no such block "
                             "(the H5Ex/H5Fx carry an OTG core) or its manual was not read (the H503)");
        static_assert(!known || kernel != UsbKernel::hsi48 || crs_known,
                      "brio Usb: the 48 MHz is the HSI48 trimmed by the CRS, whose tolerance limit is derived from the HSI48's "
                      "trimming step - read only for the STM32H562/H563 (DS14258 table 44) and the STM32H523 "
                      "(DS14540 table 42)");
        static_assert(kernel == UsbKernel::hsi48 || pll_output_hz<C>(usb_kernel_pll(kernel)) == usb_kernel_hz,
                      "brio Usb: the USB's kernel clock is 48 MHz (RM0481 61.4.3) - the Clock type must run this "
                      "PLL output at exactly 48'000'000 Hz (its PllOutputs)");
        static_assert(kernel == UsbKernel::hsi48 || pll_output_root<C>(usb_kernel_pll(kernel)) == PllRoot::hse,
                      "brio Usb: a PLL feeding the USB must run from the HSE - full speed allows 0.25 % (USB 2.0 "
                      "7.1.11) and nothing trims a PLL: the HSI is 0.47 % off at 30 C at most and drifts -2..+1 % over "
                      "-40..130 C (DS14258 table 45), the CSI 1 % and -11..+7.5 % (table 46); "
                      "the HSI48 with the CRS is the crystal-less way");
        static_assert(C::hz >= usb_min_pclk_hz,
                      "brio Usb: the block needs an APB2 clock of 12 MHz at least (RM0481 61.5.2's note)");
        Nvic::disable(usb_irq);

        if (!CycleCounter::init()) {
            return false;
        }
        erratum_cycles_ = static_cast<uint32_t>((static_cast<uint64_t>(C::hz) * 4u + 4'999'999u) / 5'000'000u);
        startup_cycles_ = C::hz / 1'000'000u + 1u;
        drain_cycles_ = static_cast<uint32_t>((uint64_t{C::hz} * usb_transaction_max_ns + 999'999'999u) / 1'000'000'000u);

        // A refusal past this point gives back what init() started, and only
        // that: a supply or an HSI48 found running belongs to someone else
        // (a previous attach's monitor, which release() leaves on; the RNG).
        const bool supply_was = Pwr::usb_supply_valid();
        if (!Pwr::usb_supply(true)) {
            if (!supply_was) {
                (void)Pwr::usb_supply(false);
            }
            return false;
        }
        if constexpr (kernel == UsbKernel::hsi48) {
            const bool hsi48_was = Rcc::hsi48_ready();
            Rcc::hsi48_enable(true);
            if (!Rcc::hsi48_wait_ready() || !Crs::start({})) {   // a refused start leaves the CRS untouched
                if (!hsi48_was) {
                    Rcc::hsi48_enable(false);
                }
                if (!supply_was) {
                    (void)Pwr::usb_supply(false);
                }
                return false;
            }
        }
        (void)Rcc::kernel_clock(4, usb_select_pos, 2, static_cast<uint32_t>(kernel));   // USBSEL (11.8.43)

        Pin<'A', 11>::function(PinFunction::af10);   // USB_DM (DS14258 table 16, DS14540 table 15)
        Pin<'A', 12>::function(PinFunction::af10);   // USB_DP
        Rcc::apb2_clock(usb_enable_bit, true);
        Rcc::apb2_reset(usb_reset_bit);   // BCDR at its reset value: DPPU clear, the line down
        stamp_drop_unless_safe<P>();

        // 61.5.2: out of reset CNTR holds USBRST and PDWN. The analog part
        // first, its start-up waited, then the core out of reset.
        regs().CNTR = usb_cntr_usbrst;
        spin(startup_cycles_);
        regs().CNTR = 0;
        regs().ISTR = 0;
        regs().BCDR = 0;   // the pull-up down, battery-charging detection off

        // The vector's words, the line disabled (the file header's hand-over).
        lay_out_endpoint_zero();
        regs().DADDR = usb_daddr_ef;
        regs().CNTR = usb_cntr_ctrm | usb_cntr_rst_dconm | usb_cntr_suspm | usb_cntr_wkupm | usb_cntr_errm |
                      usb_cntr_pmaovrm;
        Nvic::enable(usb_irq);
        return true;
    }

    /// Give the block back: the line disabled first, the pull-up down (the
    /// instant stamped unless it was down already), the block in power-down
    /// and reset with its clock closed, the CRS stopped where init() had
    /// started it, USBSEL back at "no clock" (its reset value), the pads to
    /// analog. What says init() started the CRS is USBSEL itself: 11, the
    /// HSI48, is the one kernel under which it does, and no other code of
    /// this stratum writes the field; a CRS the program started while the
    /// USB ran on a PLL keeps running. The HSI48 and the VDDUSB monitor are
    /// left as they are: the RNG may run on the first (neither driver's
    /// release() stops it; a program that wants it off calls
    /// Rcc::hsi48_enable(false) with both released), and the second's draw
    /// was not measured. The device's dispatch, for a block init() brought
    /// up.
    template <Platform P>
    static void release() {
        static_assert(known, "brio Usb: the USB device is refused on this part (init())");
        Nvic::disable(usb_irq);
        regs().BCDR = regs().BCDR & ~usb_bcdr_dppu;
        stamp_drop_unless_safe<P>();
        regs().CNTR = usb_cntr_usbrst | usb_cntr_pdwn;
        Rcc::apb2_clock(usb_enable_bit, false);
        if constexpr (crs_known) {
            if (Rcc::kernel_clock(4, usb_select_pos, 2) == static_cast<uint32_t>(UsbKernel::hsi48)) {
                Crs::stop();
            }
        }
        (void)Rcc::kernel_clock(4, usb_select_pos, 2, 0u);   // USBSEL: no clock (11.8.43)
        Pin<'A', 11>::analog();
        Pin<'A', 12>::analog();
    }

    /**
     * The line taken down at once, from whatever state the boot found the
     * block in: the line disabled at the NVIC; the block's bus clock opened,
     * a reset pulse (BCDR to its reset value, DPPU clear: the pad lets go at
     * once, the file header), the clock closed again; the pads to analog;
     * the instant stamped. The device's init(), main context, before the
     * kernel dispatches. Nothing waits; always true - the block is reset
     * from the RCC, which needs no clock of the block's own.
     */
    template <Platform P, typename C>
    static bool line_down(C) {
        static_assert(known, "brio Usb: the USB device is refused on this part (init())");
        Nvic::disable(usb_irq);
        Rcc::apb2_clock(usb_enable_bit, true);
        Rcc::apb2_reset(usb_reset_bit);
        Rcc::apb2_clock(usb_enable_bit, false);
        Pin<'A', 11>::analog();
        Pin<'A', 12>::analog();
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
        static_assert(known, "brio Usb: the USB device is refused on this part (init())");
        const uint32_t b = regs().BCDR;
        if (on) {
            (void)cold_line();   // read before it ends: the first call's reading is the boot's
            regs().BCDR = b | usb_bcdr_dppu;
            raised_at_.store(P::now());
            line_safe_ = false;
            boot_line_ = BootLine::raised;
        } else {
            regs().BCDR = b & ~usb_bcdr_dppu;
            stamp_drop<P>();
        }
    }

    /// The kernel tick at which the pull-up last left the wire, and last
    /// rose (the file header): one load each, main context.
    static uint32_t dropped_at() { return dropped_at_.load(); }
    static uint32_t raised_at() { return raised_at_.load(); }

    /// The block's line disabled at the NVIC for the scope, enabled again at
    /// its end if it was: the vector cannot run inside it, every other
    /// interrupt can. Both edges are exact, each by the DSB and ISB the
    /// architecture asks of an NVIC write that later code relies on
    /// (cortexm/nvic.hpp, after Arm's DAI 0321A 3.3, 4.5 and 4.6):
    /// Nvic::disable() puts them behind the ICER store, so the line is off
    /// from the scope's first instruction, and Nvic::enable_now() behind
    /// the ISER store, so a vector the scope left pending runs before the
    /// first instruction after it, unless interrupts are masked or another
    /// handler runs - code after the scope may read what that pass did.
    class LineGuard {
    public:
        LineGuard() : was_(Nvic::enabled(usb_irq)) { Nvic::disable(usb_irq); }
        ~LineGuard() {
            if (was_) {
                Nvic::enable_now(usb_irq);
            }
        }
        LineGuard(const LineGuard&) = delete;
        LineGuard& operator=(const LineGuard&) = delete;

    private:
        bool was_;
    };

    /// The vector raised in software: the NVIC's set-pending register, one
    /// store, which touches nothing of the block. A pend while the line is
    /// disabled stands until it is enabled. Any main context.
    static void pend() { Nvic::set_pending(usb_irq); }

    /// The vector's own line off, from inside it (a fault; this block's
    /// verbs have no wait that could run out, so the report never carries
    /// one).
    static void quiet() { Nvic::disable(usb_irq); }

    /// Why the chip last reset (stm32h5/reset.hpp).
    static BootCause boot_cause() { return Reset::boot_cause(); }

    /// The cold line (the file header): true while the pull-up has not
    /// risen since a cold boot that found the block's bus clock gated. Read
    /// at the first call - the device's init(), before anything brings the
    /// block up - and ended by connect(true). Main context; one load after
    /// the first call, which reads the reset record and RCC_APB2ENR.
    static bool cold_line() {
        if (boot_line_ == BootLine::unread) {
            boot_line_ = cold(Reset::boot_cause()) && !Rcc::apb2_clock(usb_enable_bit) ? BootLine::cold
                                                                                    : BootLine::raised;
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

    static void set_address(uint8_t address) { regs().DADDR = usb_daddr_ef | (address & usb_daddr_add); }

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
        const uint32_t utype = type == UsbEndpointType::bulk ? usb_utype_bulk : usb_utype_interrupt;
        uint8_t& mine = in ? in_reg_[n] : out_reg_[n];
        const uint8_t twin = in ? out_reg_[n] : in_reg_[n];
        if (mine != no_register) {
            return false;
        }
        if (twin != no_register) {
            const uint8_t r = twin;
            if ((regs().CHEP[r] & usb_chep_utype) != utype) {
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
                bd(r).rx = usb_rx_descriptor(usb_buffer_b(r));
                write(r, usb_utype_bulk | n, 0u);   // EPKIND cleared: one buffer per direction
            }
            if (in) {
                bd(r).tx = usb_buffer_a(r);
                set_tx(r, usb_stat_nak, true);
            } else {
                bd(r).rx = usb_rx_descriptor(usb_buffer_b(r));
                set_rx(r, usb_stat_nak, true);
            }
            mine = r;
            return true;
        }
        uint8_t r = 1;
        while (r < usb_registers && ea_[r] != no_number) {
            ++r;
        }
        if (r == usb_registers) {
            return false;
        }
        ea_[r] = n;
        mine = r;
        out_credits_[r] = 0;
        out_len_[r] = 0;
        if (in) {
            bd(r).tx = usb_buffer_a(r);
            write(r, utype | n, 0u);
            set_tx(r, usb_stat_nak, true);
        } else if (type == UsbEndpointType::bulk) {
            // Double-buffered: both descriptor words receive (61.5.3),
            // DTOGRX and SW_BUF at 0 - a buffer conflict, so nothing is
            // taken until submit_out() grants the first packet.
            double_out_[r] = true;
            bd(r).tx = usb_rx_descriptor(usb_buffer_a(r));
            bd(r).rx = usb_rx_descriptor(usb_buffer_b(r));
            write(r, usb_utype_bulk | usb_chep_kind | n, 0u);
            const uint32_t chep = regs().CHEP[r];
            regs().CHEP[r] = (chep & usb_chep_keep) | usb_chep_invariant | (chep & (usb_chep_dtogrx | usb_chep_dtogtx)) |
                             ((chep & usb_chep_statrx) ^ (usb_stat_nak << 12));
        } else {
            bd(r).rx = usb_rx_descriptor(usb_buffer_b(r));
            write(r, utype | n, 0u);
            set_rx(r, usb_stat_nak, true);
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
     * usb_transaction_max_ns, after the disable - and only then is it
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
        for (uint8_t r = 1; r < usb_registers; ++r) {
            if (disable_register(r)) {
                found = static_cast<uint8_t>(found | (1u << r));
            } else if ((draining_ & (1u << r)) == 0u) {
                clear_register(r);
            }
            forget(r);
        }
        if (found != 0u) {
            draining_ = static_cast<uint8_t>(draining_ | found);
            drain_from_ = CycleCounter::now();
        }
        for (uint8_t n = 1; n < 16u; ++n) {
            in_reg_[n] = no_register;
            out_reg_[n] = no_register;
            halted_in_[n] = usb_stat_nak;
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
     *    DATA0 in one exact store (usb_release_tx(), usb_release_rx(),
     *    usb_release_double());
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
        const uint32_t chep = regs().CHEP[r];
        if (in) {
            const uint32_t now = (chep & usb_chep_stattx) >> 4;
            if (on) {
                if (now != usb_stat_stall) {
                    halted_in_[n] = static_cast<uint8_t>(now);
                }
                ea_[r] = static_cast<uint8_t>(ea_[r] | ea_halt_in);
                set_tx(r, usb_stat_stall, false);
                set_tx(r, usb_stat_stall, false);
                if ((regs().CHEP[r] & usb_chep_vttx) != 0u) {
                    halted_in_[n] = usb_stat_nak;
                }
                return;
            }
            regs().CHEP[r] = usb_release_tx(chep, halted_in_[n]);
            halted_in_[n] = usb_stat_nak;
            ea_[r] = static_cast<uint8_t>(ea_[r] & ~ea_halt_in);
            return;
        }
        if (on) {
            ea_[r] = static_cast<uint8_t>(ea_[r] | ea_halt_out);
            set_rx(r, usb_stat_stall, false);
            set_rx(r, usb_stat_stall, false);
            return;
        }
        ea_[r] = static_cast<uint8_t>(ea_[r] & ~ea_halt_out);
        if (!double_out_[r]) {
            regs().CHEP[r] = usb_release_rx(chep, out_credits_[r] != 0u);
            return;
        }
        // A completion standing unserved sits in the buffer DTOGRX names
        // now, recorded before the store moves DTOGRX (the comment above);
        // a second release over the same completion keeps the first record.
        // No transaction moves this register while it stands: a completion
        // leaves DTOGRX equal to SW_BUF, the buffer conflict that answers NAK
        // (61.5.3).
        if ((chep & usb_chep_vtrx) != 0u && standing_[r] == 0u) {
            standing_[r] = (chep & usb_chep_dtogrx) != 0u ? standing_a : standing_b;
        }
        regs().CHEP[r] = usb_release_double(chep, out_credits_[r] != 0u);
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
        const uint32_t chep = regs().CHEP[r];
        return in ? ((chep & usb_chep_stattx) >> 4) == usb_stat_stall
                  : ((chep & usb_chep_statrx) >> 12) == usb_stat_stall;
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
        const uint16_t a = usb_buffer_a(r);
        pma_write(a, data.data(), static_cast<uint32_t>(data.size()));
        bd(r).tx = a | (static_cast<uint32_t>(data.size()) << 16);
        if (r == 0u) {
            return hand_over_control(offer_tx);
        }
        // Only from NAK, which no transaction moves: the stack hands one IN
        // packet at a time (in_slots), so the last one's completion has set
        // NAK; a halt read in the register or kept by the driver holds it.
        const uint32_t chep = regs().CHEP[r];
        if ((chep & usb_chep_stattx) == (usb_stat_stall << 4) || (ea_[r] & ea_halt_in) != 0u) {
            halted_in_[number] = usb_stat_valid;
            return UsbSubmit::held;
        }
        regs().CHEP[r] = with_tx(chep, usb_stat_valid);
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
        const uint32_t chep = regs().CHEP[r];
        if ((chep & usb_chep_statrx) == (usb_stat_stall << 12) || (ea_[r] & ea_halt_out) != 0u) {
            return UsbSubmit::held;
        }
        // The first credit finds no grant standing: a single buffer at NAK, a
        // double buffer in its conflict - neither moved by any transaction.
        if (out_credits_[r] == 1u && (chep & usb_chep_vtrx) == 0u) {
            if (double_out_[r]) {
                grant(r, chep);
            } else {
                regs().CHEP[r] = (chep & usb_chep_keep) | usb_chep_invariant |
                                 ((chep & usb_chep_statrx) ^ (usb_stat_valid << 12));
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
            if ((istr & usb_istr_ctr) != 0u) {
                const uint8_t r = static_cast<uint8_t>(istr & usb_istr_idn);
                if ((served & (1u << r)) != 0u) {
                    ev.raise(UsbEvent::more);
                    break;
                }
                served = static_cast<uint8_t>(served | (1u << r));
                added |= service(r);
                continue;
            }
            if ((istr & usb_istr_rst_dcon) != 0u) {
                clear_istr(usb_istr_rst_dcon);
                on_bus_reset();
                ev.raise(UsbEvent::reset);
                continue;
            }
            if ((istr & usb_istr_susp) != 0u) {
                // 61.5.7's procedure: SUSPEN first, which also stops the
                // suspend detector raising SUSP again, then the flag.
                regs().CNTR = regs().CNTR | usb_cntr_suspen;
                clear_istr(usb_istr_susp);
                ev.raise(UsbEvent::suspend);
                continue;
            }
            if ((istr & usb_istr_wkup) != 0u) {
                // The hardware clears SUSPEN with the flag's rise (61.6.1);
                // the resume procedure clears it again, harmlessly.
                regs().CNTR = regs().CNTR & ~usb_cntr_suspen;
                clear_istr(usb_istr_wkup);
                ev.raise(UsbEvent::resume);
                continue;
            }
            if ((istr & usb_istr_err) != 0u) {
                clear_istr(usb_istr_err);
                errors_.store(static_cast<uint16_t>(errors_.load() + 1u));
                continue;
            }
            if ((istr & usb_istr_pmaovr) != 0u) {
                clear_istr(usb_istr_pmaovr);
                overruns_.store(static_cast<uint16_t>(overruns_.load() + 1u));
                continue;
            }
            if ((istr & (usb_istr_sof | usb_istr_esof | usb_istr_l1req)) != 0u) {
                // Masked; cleared so a stray one cannot hold the loop.
                clear_istr(istr & (usb_istr_sof | usb_istr_esof | usb_istr_l1req));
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
        regs().CNTR = on ? (c | usb_cntr_l2res) : (c & ~usb_cntr_l2res);
    }

    // ---- readbacks, main context -------------------------------------------------------
    static uint16_t frame() { return static_cast<uint16_t>(regs().FNR & usb_fnr_fn); }
    /// FNR.LCK: two consecutive SOFs seen since the last reset or resume.
    static bool locked() { return (regs().FNR & usb_fnr_lck) != 0u; }
    /// [RXDP, RXDM] as two bits (table 691): 0b10 the idle J state.
    static uint8_t line_state() {
        const uint32_t f = regs().FNR;
        return static_cast<uint8_t>(((f & usb_fnr_rxdp) != 0u ? 2u : 0u) | ((f & usb_fnr_rxdm) != 0u ? 1u : 0u));
    }
    static uint8_t address() { return static_cast<uint8_t>(regs().DADDR & usb_daddr_add); }
    /// BCDR.DPPU: the pull-up's bit, which the pad follows (the file header).
    static bool pulled_up() { return (regs().BCDR & usb_bcdr_dppu) != 0u; }
    static bool suspended() { return (regs().CNTR & usb_cntr_suspen) != 0u; }
    static bool suspend_effective() { return (regs().CNTR & usb_cntr_susprdy) != 0u; }
    /// Whether the block's bus clock is open (RCC_APB2ENR.USBEN): its
    /// registers read as the block's only while it is.
    static bool clocked() { return Rcc::apb2_clock(usb_enable_bit); }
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
        for (uint8_t r = 1; r < usb_registers; ++r) {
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
            return ((regs().CHEP[0] & usb_chep_statrx) >> 12) == usb_stat_valid ? 1u : 0u;
        }
        return shared(out_credits_[r]);
    }
    static uint32_t chep(uint8_t r) { return regs().CHEP[r & 7u]; }
    /// The block's two counters, one load each (UsbBlockTallies).
    static UsbBlockTallies tallies() { return UsbBlockTallies{Tally{errors_.load()}, Tally{overruns_.load()}}; }
    /// The erratum's wait in cycles (800 ns of the clock type's rate).
    static uint32_t erratum_cycles() { return erratum_cycles_; }
    /// The drain in cycles (usb_transaction_max_ns at the clock type's
    /// rate): what a claim after a deconfiguration with enabled registers
    /// waits out at most (deconfigure_endpoints()).
    static uint32_t drain_cycles() { return drain_cycles_; }

    // ---- the two copies of a packet, public for the suite that times them --------------
    /// submit_in()'s copy: `n` bytes, 64 at most, into the packet memory at
    /// `offset`, a word's. That memory takes 32-bit accesses only (61.7):
    /// four bytes a store, the source read with unaligned word loads (the
    /// M33 allows them on normal memory), the tail's high bytes sent as
    /// nothing - COUNT_TX, not the buffer, is the packet's length. The loop
    /// walks the two pointers, compares one of them with the end and tests at
    /// the bottom: a load, a store, a compare and one taken branch a word,
    /// where a byte counter tested at the top compiles to twice as many.
    static void pma_write(uint16_t offset, const uint8_t* src, uint32_t n) {
        volatile uint32_t* to = pma(offset);
        const uint8_t* const whole = src + (n & ~3u);
        if (src != whole) {
            do {
                uint32_t w;
                memcpy(&w, src, 4);
                *to = w;
                ++to;
                src += 4;
            } while (src != whole);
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
        const volatile uint32_t* from = pma(offset);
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

    struct Descriptor {
        volatile uint32_t tx;   ///< USB_CHEP_TXRXBD_n: the transmit word, or a double buffer's first
        volatile uint32_t rx;   ///< USB_CHEP_RXTXBD_n: the receive word, or a double buffer's second
    };
    static Descriptor& bd(uint8_t r) { return reinterpret_cast<Descriptor*>(usb_pma_base)[r]; }
    static volatile uint32_t* pma(uint16_t offset) {
        return reinterpret_cast<volatile uint32_t*>(usb_pma_base + offset);
    }

    /// A plain store of the fields that are ordinary bits, every toggle
    /// left and every flag left - and the toggles reset as asked: `clear`
    /// holds the toggle bits to bring to zero (written as they read).
    static void write(uint8_t r, uint32_t fields, uint32_t clear) {
        const uint32_t chep = regs().CHEP[r];
        regs().CHEP[r] = (chep & usb_chep_host_fields) | fields | usb_chep_invariant | (chep & clear);
    }

    /// What a store into CHEPnR must carry to bring STATTX from what `chep`
    /// read to `stat`, everything else as it is.
    static uint32_t with_tx(uint32_t chep, uint32_t stat) {
        return (chep & usb_chep_keep) | usb_chep_invariant | ((chep & usb_chep_stattx) ^ (stat << 4));
    }
    /// STATTX to `stat`, and DTOGTX to DATA0 with `data0`, in one store.
    static void set_tx(uint8_t r, uint32_t stat, bool data0) {
        const uint32_t chep = regs().CHEP[r];
        regs().CHEP[r] = with_tx(chep, stat) | (data0 ? (chep & usb_chep_dtogtx) : 0u);
    }
    /// STATRX to `stat`, and DTOGRX to DATA0 with `data0`, in one store.
    static void set_rx(uint8_t r, uint32_t stat, bool data0) {
        const uint32_t chep = regs().CHEP[r];
        regs().CHEP[r] = (chep & usb_chep_keep) | usb_chep_invariant | ((chep & usb_chep_statrx) ^ (stat << 12)) |
                         (data0 ? (chep & usb_chep_dtogrx) : 0u);
    }

    /// A double-buffered OUT granted one packet: SW_BUF toggled where it
    /// equals DTOGRX (the conflict a completion leaves), STATRX to VALID
    /// where it is not (the first transaction after DBL_BUF ends at NAK as
    /// a single buffer's would, 61.5.3) - one store.
    static void grant(uint8_t r, uint32_t chep) {
        const bool conflict = ((chep & usb_chep_dtogrx) != 0u) == ((chep & usb_chep_dtogtx) != 0u);
        regs().CHEP[r] = (chep & usb_chep_keep) | usb_chep_invariant | (conflict ? usb_chep_dtogtx : 0u) |
                         ((chep & usb_chep_statrx) ^ (usb_stat_valid << 12));
    }

    static void clear_istr(uint32_t flags) { regs().ISTR = ~flags; }

    static void spin(uint32_t cycles) {
        const uint32_t t0 = CycleCounter::now();
        while (CycleCounter::now() - t0 < cycles) {
        }
    }

    // ----- endpoint zero's window, from SRAM (the file header) -------------
    // hand_over_control() runs from .ram_text, not inlined into a caller in
    // flash and flattened so that nothing it calls is a call into flash: the
    // time from its first read of CHEP0R to its corrective store is its own
    // instructions at the SRAM's pace and the register accesses, never a
    // flash fetch. The section is spelled `.ram_text.brio` and nothing is
    // cloned, for the COMDAT reason stm32h5/pwr.hpp gives for its own
    // sequence (and the memory note on gcc's section attribute); the three
    // hand-overs share the one body, `what` choosing the store.

    /// What a hand-over stores into CHEP0R.
    enum class Handover : uint8_t { offer_tx, offer_rx, stall_both };
    static constexpr Handover offer_tx = Handover::offer_tx;
    static constexpr Handover offer_rx = Handover::offer_rx;
    static constexpr Handover stall_both = Handover::stall_both;

    /// A setup packet stands unserved on endpoint zero: VTRX with SETUP
    /// (SETUP is frozen while VTRX stands, 61.6.7).
    static constexpr uint32_t setup_standing = usb_chep_vtrx | usb_chep_setup;

    /// Endpoint zero's hand-over: CHEP0R read, `overtaken` if a setup packet
    /// stands unserved; the store that brings STATTX to VALID, STATRX to
    /// VALID, or both to STALL, computed from that read; CHEP0R read again,
    /// and when a setup packet stands now, both statuses brought back to NAK
    /// from that second read - which no other setup packet can race, the
    /// block refusing one while this VTRX stands (61.5.2) - and `overtaken`.
    [[gnu::section(".ram_text.brio"), gnu::noinline, gnu::noclone, gnu::flatten]]
    static UsbSubmit hand_over_control(Handover what) {
        volatile uint32_t& chep0 = regs().CHEP[0];
        const uint32_t first = chep0;
        if ((first & setup_standing) == setup_standing) {
            return UsbSubmit::overtaken;
        }
        const uint32_t base = (first & usb_chep_keep) | usb_chep_invariant;
        const uint32_t tx = (first & usb_chep_stattx) ^ (usb_stat_stall << 4);
        const uint32_t rx = (first & usb_chep_statrx) ^ (usb_stat_stall << 12);
        chep0 = what == Handover::offer_tx   ? base | ((first & usb_chep_stattx) ^ (usb_stat_valid << 4))
                : what == Handover::offer_rx ? base | ((first & usb_chep_statrx) ^ (usb_stat_valid << 12))
                                             : base | tx | rx;
        const uint32_t second = chep0;
        if ((second & setup_standing) == setup_standing) {
            chep0 = (second & usb_chep_keep) | usb_chep_invariant | ((second & usb_chep_stattx) ^ (usb_stat_nak << 4)) |
                    ((second & usb_chep_statrx) ^ (usb_stat_nak << 12));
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
        for (uint8_t r = 1; r < usb_registers; ++r) {
            forget(r);
        }
        for (uint8_t n = 0; n < 16u; ++n) {
            in_reg_[n] = no_register;
            out_reg_[n] = no_register;
            halted_in_[n] = usb_stat_nak;
        }
        draining_ = 0;
        ea_[0] = 0;
        out_len_[0] = 0;
        bd(0).tx = usb_buffer_a(0);
        bd(0).rx = usb_rx_descriptor(usb_buffer_b(0));
        for (uint8_t r = 0; r < usb_registers; ++r) {
            free_register(r);
        }
        // Endpoint zero from DISABLED, which nothing moves: one store.
        const uint32_t chep = regs().CHEP[0];
        regs().CHEP[0] = usb_utype_control | usb_chep_invariant | ((chep & usb_chep_stattx) ^ (usb_stat_nak << 4)) |
                         ((chep & usb_chep_statrx) ^ (usb_stat_valid << 12));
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
            const uint32_t c = regs().CHEP[r];
            const uint32_t stat = c & (usb_chep_statrx | usb_chep_stattx);
            if (stat == 0u) {
                break;
            }
            found = true;
            regs().CHEP[r] = usb_chep_base(c) | stat;
        }
        return found;
    }

    /// Register r's data toggles, completion flags and plain fields (EA,
    /// UTYPE, EP_KIND) cleared: one store from one read, for a register
    /// disabled with no transaction of it in flight (deconfigure_endpoints()),
    /// whose fields nothing then moves.
    static void clear_register(uint8_t r) {
        const uint32_t c = regs().CHEP[r];
        regs().CHEP[r] = usb_chep_host_flags | (c & (usb_chep_dtogrx | usb_chep_dtogtx));
    }

    /// Register r given back where no transaction of it can be in flight:
    /// disabled, then cleared.
    static void free_register(uint8_t r) {
        (void)disable_register(r);
        clear_register(r);
    }

    /// The draining registers (deconfigure_endpoints()) laid to rest once
    /// none of them can have a transaction under way: the rest of
    /// usb_transaction_max_ns since they were disabled waited out on the
    /// cycle counter, then each freed - a late completion's NAK disabled,
    /// its flags and toggle cleared with the fields. configure_endpoint()'s
    /// first step; one load and a branch when nothing drains. The counter
    /// wraps in 17 s at 250 MHz: a claim that late may wait the 62 us again,
    /// never less than it must.
    static void settle() {
        if (draining_ == 0u) {
            return;
        }
        while (CycleCounter::now() - drain_from_ < drain_cycles_) {
        }
        for (uint8_t r = 1; r < usb_registers; ++r) {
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
        regs().CNTR = regs().CNTR & ~(usb_cntr_suspen | usb_cntr_l2res);
        lay_out_endpoint_zero();
        regs().DADDR = usb_daddr_ef;
    }

    /// One register's completions: the reception first, so a SETUP that
    /// arrives while an IN completes is seen. What it adds to the report
    /// comes back as one value, never through a reference, so the report
    /// stays a local of the pass whose address never escapes: the
    /// completions in the low word (served_in(n), served_out(n)), a setup
    /// packet as UsbEvent::setup in the high word.
    static uint64_t service(uint8_t r) {
        if (r >= usb_registers) {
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
        const uint32_t t0 = CycleCounter::now();
        const uint32_t chep = regs().CHEP[r];
        const uint8_t n = static_cast<uint8_t>(ea & ea_number);
        if ((chep & usb_chep_vtrx) != 0u) {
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
            const bool halted = kept || (chep & usb_chep_statrx) == (usb_stat_stall << 12);
            bool late_grant = false;   // a double buffer granted after its copy (a released halt's standing packet)
            if (double_out_[r] && standing_[r] != 0u) {
                // A completion a halt's release found standing (stall()): its
                // buffer as recorded there, VTRX cleared alone, the grant
                // after the copy - DTOGRX at DATA0 may name that very buffer
                // as the hardware's next.
                const bool in_a = standing_[r] == standing_a;
                standing_[r] = 0u;
                regs().CHEP[r] = ((chep & usb_chep_keep) | usb_chep_invariant) & ~usb_chep_vtrx;
                buffer = in_a ? usb_buffer_a(r) : usb_buffer_b(r);
                spin_from(t0);
                count_word = in_a ? bd(r).tx : bd(r).rx;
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
                // other word were the filled one (docs/stm32h5/usb.md).
                const bool conflict = ((chep & usb_chep_dtogrx) != 0u) == ((chep & usb_chep_dtogtx) != 0u);
                uint32_t w = ((chep & usb_chep_keep) | usb_chep_invariant) & ~usb_chep_vtrx;
                if (out_credits_[r] != 0u && !halted) {
                    w |= (conflict ? usb_chep_dtogtx : 0u) | ((chep & usb_chep_statrx) ^ (usb_stat_valid << 12));
                }
                regs().CHEP[r] = w;
                const bool in_a = (chep & usb_chep_dtogrx) != 0u;
                buffer = in_a ? usb_buffer_a(r) : usb_buffer_b(r);
                spin_from(t0);
                count_word = in_a ? bd(r).tx : bd(r).rx;
            } else {
                regs().CHEP[r] = ((chep & usb_chep_keep) | usb_chep_invariant) & ~usb_chep_vtrx;
                buffer = usb_buffer_b(r);
                spin_from(t0);
                count_word = bd(r).rx;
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
                set_rx(r, usb_stat_valid, false);
            }
            if (late_grant) {
                // In a buffer conflict at NAK, which no transaction moves.
                grant(r, regs().CHEP[r]);
            }
            if (kept) {
                // The halt written again over the completion's NAK - or a
                // double buffer's conflict, which no transaction moves either.
                const uint32_t c = regs().CHEP[r];
                if ((c & usb_chep_statrx) != (usb_stat_stall << 12)) {
                    regs().CHEP[r] = usb_chep_base(c) | ((c & usb_chep_statrx) ^ (usb_stat_stall << 12));
                }
            }
            if (r == 0u && (chep & usb_chep_setup) != 0u) {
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
        if ((chep & usb_chep_vttx) != 0u) {
            regs().CHEP[r] = ((regs().CHEP[r] & usb_chep_keep) | usb_chep_invariant) & ~usb_chep_vttx;
            if ((ea & ea_halt_in) != 0u) {
                // A packet the block took before the halt's store, gone: the
                // halt comes back with NAK behind it, from the completion's
                // NAK, which no transaction moves (stall()).
                const uint32_t c = regs().CHEP[r];
                if ((c & usb_chep_stattx) != (usb_stat_stall << 4)) {
                    halted_in_[n] = usb_stat_nak;
                    regs().CHEP[r] = with_tx(c, usb_stat_stall);
                }
            }
            added |= served_in(n);
        }
        return added;
    }
    static constexpr uint64_t served_in(uint8_t n) { return uint64_t{1} << n; }
    static constexpr uint64_t served_out(uint8_t n) { return uint64_t{1} << (16u + n); }

    /// The rest of ES0565 2.20.1's 800 ns, counted from `t0`.
    static void spin_from(uint32_t t0) {
        while (CycleCounter::now() - t0 < erratum_cycles_) {
        }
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
    static inline uint8_t ea_[usb_registers]{0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    static inline uint8_t in_reg_[16]{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                      0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    static inline uint8_t out_reg_[16]{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                       0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    static inline bool double_out_[usb_registers]{};
    static inline uint8_t out_credits_[usb_registers]{};
    static_assert(usb_stat_nak == 2u);
    static inline uint8_t halted_in_[16]{2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};
    static inline uint8_t out_len_[usb_registers]{};
    // a double-buffered OUT's completion a halt's release found standing:
    // which buffer holds it (stall(), service())
    static constexpr uint8_t standing_a = 1u;
    static constexpr uint8_t standing_b = 2u;
    static inline uint8_t standing_[usb_registers]{};
    // the registers disabled while a transaction of theirs may be under way,
    // and the cycle counter's reading when the last of them was
    // (deconfigure_endpoints(), settle())
    static inline uint8_t draining_ = 0;
    static inline uint32_t drain_from_ = 0;
    static inline uint32_t out_buf_[usb_registers][usb_packet_max / 4u]{};
    static inline UsbSetup setup_{};
    // init()'s, with the line disabled; read by the vector
    static inline uint32_t erratum_cycles_ = 200;
    static inline uint32_t startup_cycles_ = 251;
    static inline uint32_t drain_cycles_ = 15'500;
    template <typename T, By by>
    using Word = SharedWord<T, by, 4>;
    // the vector's counters (tallies())
    static inline Word<uint16_t, By::isr> errors_{0};
    static inline Word<uint16_t, By::isr> overruns_{0};
    // the drop instant and the raise, in the device's kernel ticks: the
    // dispatch's (and the device's init()), read by any main context
    static inline Word<uint32_t, By::main> dropped_at_{0};
    static inline Word<uint32_t, By::main> raised_at_{0};
    // main context alone (the lifecycle verbs): the pull-up is known off the
    // pad since the last stamp; false at boot, which cannot vouch for it
    static inline bool line_safe_ = false;
    // main context alone: the cold line (the file header), read at the first
    // cold_line(), ended by connect(true)
    enum class BootLine : uint8_t { unread, cold, raised };
    static inline BootLine boot_line_ = BootLine::unread;
};

using Usb = UsbOn<>;

/// The claim this driver makes - the device's controller contract -
/// checked on the declarations alone, which compile on every H5 header.
static_assert(UsbEndpointController<Usb>, "brio Usb: this driver no longer realizes UsbEndpointController");

} // namespace brio
