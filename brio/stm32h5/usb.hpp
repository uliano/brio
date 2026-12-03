/*
 * usb.hpp
 *
 * The STM32H5's USB full-speed block (RM0481 ch. 61) in device mode, as
 * the endpoint controller of brio's USB stack: `Usb` realizes util/usb's
 * UsbController at the packet, so util/usb/device.hpp's UsbDevice answers
 * a host's enumeration over it and util/usb/cdc.hpp's UsbCdcAcm makes the
 * chip a serial port on its own connector - a console or a byte transport
 * that a Linux host binds to its own cdc-acm driver. `Usb` is a monostate
 * (a class of static members standing for the one block); nothing above
 * the packet is this file's.
 *
 * WHERE IT RUNS. The block, with its 2048-byte packet memory, is on every
 * part class RM0481 covers (the H523/H533, H543/H553 and H562/H563/H573;
 * 61.2). Its 48 MHz is either the HSI48 trimmed by the CRS, whose tolerance
 * limit is the HSI48's trimming step, a data-sheet figure read for the
 * STM32H562 and H563 alone (DS14258 table 44, stm32h5/crs.hpp) - so init()
 * refuses that path on every other part by name - or a PLL output at
 * 48 MHz from the crystal, which compiles on every RM0481 class. Both have
 * run on the STM32H562 alone, and the pads (PA11/PA12 at AF10) are
 * DS14258's, read for the H562/H563 alone.
 *
 * The smallest use, an excerpt of docs/stm32h5/usb.md's complete program
 * (the descriptors, and print() over the port, there):
 *
 *     using Port = brio::UsbCdcAcm<brio::Usb, P, 0, 1, 2, 256, 256, 3>;   // bulk OUT 2, bulk IN 3
 *     using Device = brio::UsbDevice<brio::Usb, Descriptors, Port>;
 *     extern "C" void USB_DRD_FS_IRQHandler() { Device::isr(); }
 *     // in main(), after SysClock::init():
 *     if (brio::Usb::init<Descriptors>(clock)) {
 *         brio::enable_interrupts();   // a kernel's run() does it; a bare program does it here
 *         Device::start();             // the pull-up: the host enumerates
 *     }
 *
 * Who calls what, and from where. init() and release() are setup verbs:
 * main(), after the clock task's init(); init() waits a bounded time for
 * VDDUSB and the HSI48 and a microsecond for the transceiver, and opens
 * gates with unguarded read-modify-writes of RCC registers other drivers'
 * gates share. connect() is the stack's (UsbDevice::start() and stop()),
 * one read-modify-write of BCDR. The vector body is the stack's,
 * UsbDevice::isr(), bound by the program to USB_DRD_FS_IRQHandler and
 * called from nothing else; it drains take_events(), a loop bounded at 32
 * turns that masks nothing and spins 800 ns per received packet (ES0565
 * 2.20.1, below). The rest of the contract (set_address,
 * configure_endpoint, stall, submit_in, submit_out, out_data, setup) is
 * called by the stack inside that body, or by a class's program side under
 * the platform's critical section (util/usb/cdc.hpp's write_byte(),
 * write_bulk(), read_byte() and consume()): submit_in() copies up to 64
 * bytes into the packet memory with interrupts masked then, and it is most
 * of what a write that launches a full packet masks - 291 to 412 cycles
 * at 250 MHz in every run measured, 1.65 us at most (docs/stm32h5/usb.md,
 * "The cost"). Storage: submit_in() copies the
 * caller's span before it returns; out_data() hands out the driver's own
 * copy of the last packet, valid until the next take_events() that
 * reports a packet on that endpoint (with two packets armed on a
 * double-buffered OUT that is the next completion's service, not the
 * next submit_out()). The readbacks are single loads.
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
 *    interrupt entry and two register accesses. A single buffer holds the
 *    endpoint at NAK through the wait, the copy and the class's own work
 *    until the class arms it again; measured, a class that takes 20 us a
 *    packet halves a single buffer's rate (to eight packets a millisecond
 *    through the bench's hubs) and leaves a double one's whole
 *    (docs/stm32h5/usb.md, letter u). Nothing grants earlier than the
 *    service: a completion always leaves DTOG equal to SW_BUF. `out_slots`
 *    is 2: the class arms two packets, one received and one in the
 *    hardware.
 *    A bulk IN stays single-buffered: the stack hands a controller one IN
 *    packet at a time (docs/design/usb.md, "Why the cut is at the
 *    packet"), and with one packet in hand a second buffer has nothing to
 *    hold.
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
 *    budget is the eight registers.
 *  - THE INTERRUPT LINES: one, with CTR, RST_DCON, SUSP, WKUP, ERR and
 *    PMAOVR enabled; SOF and ESOF masked (a thousand interrupts a second
 *    for a frame number FNR holds anyway).
 *  - NO DMA: the block has none; the CPU copies, 16 word accesses per
 *    64-byte packet. The cost per packet is counted in the document.
 *
 * ES0565 2.20.1, the one USB erratum of the STM32H562: during OUT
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
 * 12 MHz at least (61.5.2's note). Two sources can feed it (UsbKernel).
 * The program's Clock type decides which one init<Descriptors>() takes:
 * a type that runs the HSE takes a PLL's Q output at 48 MHz from it, and
 * does not compile when it runs none; a type without the HSE takes the
 * HSI48 (usb_default_kernel()). init<Descriptors, kernel>() names the
 * source instead, the HSI48 beside a crystal among them.
 *
 * The HSI48 (RCC_CCIPR4 USBSEL = 11) is trimmed to the host's
 * start-of-frame by the CRS (stm32h5/crs.hpp): a crystal-less clock that
 * leaves SYSCLK free; init() starts both. The other is PLL1's or PLL3's Q
 * output (USBSEL 01, 10) at
 * exactly 48 MHz, which the program's Clock type runs (PllOutputs,
 * stm32h5/clock.hpp) from the HSE: full speed allows the data rate 0.25 %
 * (2500 ppm, USB 2.0 7.1.11), and the HSI (0.47 % at 30 C, then a drift of
 * -2..+1 % over -40..130 C, DS14258 table 45) and the CSI (1 % at 30 C, then
 * -11..+7.5 %, table 46) cannot promise that with no reference to trim
 * them, so a PLL on either is refused at compile time. On that path the CRS
 * is not started and the HSI48 not touched.
 *
 * The supply. The transceivers are powered from VDDUSB and isolated from
 * the block until PWR_USBSCR.USB33SV says the supply is valid (10.4.6);
 * init() calls Pwr::usb_supply(true), which waits for the level detector.
 *
 * Not covered yet, each with its reason (docs/stm32h5/usb.md): host mode
 * (brio has no host side, by decision); isochronous endpoints and the
 * 512-byte threshold (no class streams); a double-buffered bulk IN (the
 * stack's one packet per endpoint); LPM (the stack's descriptors declare
 * USB 2.00 with no BOS descriptor, so no host sends an LPM token); battery
 * charging detection (born with a program that draws more than a standard
 * port gives); the SOF pulse on a pad (born with its first user, the pad
 * being one other functions want); the control endpoint's STATUS_OUT and
 * STALL-ahead robustness of 61.5.2 (the contract does not tell the
 * controller which stage the stack is in); VBUS sensing (the block has
 * no VBUS input, table 685; a board that brings VBUS to a pad through a
 * divider can read it as a GPIO, which this driver does not; what a
 * self-powered board's block reports at an unplug was not measured); a
 * low-power suspend with the system in
 * Stop (the CRS freezes and the HSI48 stops there; a meter would measure
 * it).
 */
#pragma once

#include <stdint.h>
#include <string.h>

#include <span>

#include "stm32h5xx.h"

#include "stm32h5/clock.hpp"
#include "stm32h5/crs.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/pwr.hpp"
#include "util/usb/device.hpp"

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

/// The kernel clock and the bus floor (61.4.3, 61.5.2's note).
inline constexpr uint32_t usb_kernel_hz = 48'000'000u;
inline constexpr uint32_t usb_min_pclk_hz = 12'000'000u;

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

/// The source init<Descriptors>(clock) takes for the Clock type C: without
/// the HSE, the HSI48; with it, PLL3's Q output (PLL2's on the H543/H553)
/// or else PLL1's, the one of them the type runs at 48 MHz from the HSE;
/// and where it runs neither, the HSI48's code, which init() then refuses.
template <typename C>
constexpr UsbKernel usb_default_kernel() {
    if constexpr (C::hse_runs) {
        for (const UsbKernel k : {UsbKernel::pll3_q, UsbKernel::pll1_q}) {
            if (pll_output_hz<C>(usb_kernel_pll(k)) == usb_kernel_hz &&
                pll_output_root<C>(usb_kernel_pll(k)) == PllRoot::hse) {
                return k;
            }
        }
    }
    return UsbKernel::hsi48;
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
template <size_t N>
constexpr UsbFit usb_fit(const std::array<uint8_t, N>& config) {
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

/**
 * The device controller. A class template only so that its verbs -
 * RM0481's facts - are refused on use where the block is absent or its
 * manual was not read (device_tables.hpp's usb_known); programs name it
 * `Usb`.
 */
template <bool known = usb_known>
struct UsbOn {
    UsbOn() = delete;

    /// How many OUT packets a class may hold armed on one endpoint: two, a
    /// double-buffered bulk OUT's (the file header). A single-buffered OUT
    /// takes one and refuses the second submit_out().
    static constexpr uint8_t out_slots = 2;
    static constexpr uint16_t max_packet = usb_packet_max;

    static UsbRegs& regs() { return *reinterpret_cast<UsbRegs*>(usb_base); }

    /**
     * Bring the block up for the configuration `Descriptors` states: the
     * transceivers' supply (Pwr::usb_supply), the HSI48 started and the
     * CRS trimming it to the host's frames, USBSEL on the HSI48, PA11 and
     * PA12 at AF10, the block's clock and reset, then 61.5.2's sequence -
     * PDWN cleared, tSTARTUP waited (1 us, DS14258 table 118), USBRST
     * cleared, ISTR cleared - the descriptor table and endpoint zero laid
     * out, the interrupts at the block and at the NVIC. The pull-up is not
     * raised: connect() is the stack's.
     *
     * `kernel` names the 48 MHz (the file header): the HSI48 and the CRS, or
     * a PLL's Q output the Clock type runs - and then the HSI48 and the CRS
     * are left alone. The form without it takes the Clock type's own answer.
     *
     * Checked at compile time: the block exists and is known; on the HSI48
     * the part is an STM32H562 or H563 (the CRS's tolerance limit, the file
     * header); on a PLL the output runs at exactly 48 MHz from the HSE; the
     * APB2 clock (every bus at `hz`, stm32h5/clock.hpp) is 12 MHz or more,
     * and the configuration fits the block (usb_fit). False when VDDUSB never
     * reads ready, the HSI48 does not start, the CRS refuses, or the core
     * has no cycle counter for the erratum's wait; the block is then left
     * off. Setup verb, main context, after the clock task's init().
     */
    template <typename Descriptors, UsbKernel kernel, typename C>
    static bool init(C clock) {
        static_assert(known, "brio Usb: the USB device is RM0481 ch. 61's; this part has no such block "
                             "(the H5Ex/H5Fx carry an OTG core) or its manual was not read (the H503)");
        static_assert(!known || kernel != UsbKernel::hsi48 || crs_known,
                      "brio Usb: the 48 MHz is the HSI48 trimmed by the CRS, whose tolerance limit is the HSI48's "
                      "trimming step - read only for the STM32H562/H563 (DS14258 table 44)");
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
        constexpr UsbFit fit = usb_fit(Descriptors::configuration);
        static_assert(fit != UsbFit::registers,
                      "brio Usb: the configuration names more endpoint numbers than the block's seven "
                      "registers past endpoint zero (both directions of one number share one)");
        static_assert(fit != UsbFit::packet, "brio Usb: an endpoint's maximum packet is 0 or past 64 bytes");
        static_assert(fit != UsbFit::isochronous, "brio Usb: isochronous endpoints are not built");
        static_assert(fit != UsbFit::mixed_types,
                      "brio Usb: the two directions of one endpoint number share one register and so one "
                      "type; give them distinct numbers");
        static_assert(fit == UsbFit::ok, "brio Usb: the configuration descriptor does not fit the block");
        (void)clock;

        if (!CycleCounter::init()) {
            return false;
        }
        erratum_cycles_ = static_cast<uint32_t>((static_cast<uint64_t>(C::hz) * 4u + 4'999'999u) / 5'000'000u);
        startup_cycles_ = C::hz / 1'000'000u + 1u;

        if (!Pwr::usb_supply(true)) {
            return false;
        }
        if constexpr (kernel == UsbKernel::hsi48) {
            Rcc::hsi48_enable(true);
            if (!Rcc::hsi48_wait_ready() || !Crs::start({})) {
                return false;
            }
        }
        (void)Rcc::kernel_clock(4, usb_select_pos, 2, static_cast<uint32_t>(kernel));   // USBSEL (11.8.43)

        Pin<'A', 11>::function(PinFunction::af10);   // USB_DM (DS14258 table 16)
        Pin<'A', 12>::function(PinFunction::af10);   // USB_DP
        Rcc::apb2_clock(usb_enable_bit, true);
        Rcc::apb2_reset(usb_reset_bit);

        // 61.5.2: out of reset CNTR holds USBRST and PDWN. The analog part
        // first, its start-up waited, then the core out of reset.
        regs().CNTR = usb_cntr_usbrst;
        spin(startup_cycles_);
        regs().CNTR = 0;
        regs().ISTR = 0;
        regs().BCDR = 0;   // the pull-up down, battery-charging detection off

        errors_ = 0;
        overruns_ = 0;
        wakeups_ = 0;
        suspends_ = 0;
        lay_out_endpoint_zero();
        regs().DADDR = usb_daddr_ef;
        regs().CNTR = usb_cntr_ctrm | usb_cntr_rst_dconm | usb_cntr_suspm | usb_cntr_wkupm | usb_cntr_errm |
                      usb_cntr_pmaovrm;
        Nvic::enable(usb_irq);
        return true;
    }

    /// The same, the 48 MHz taken from the Clock type (usb_default_kernel()):
    /// the HSI48 only where the type runs no HSE. A type that runs the HSE
    /// and no 48 MHz output of a PLL on it does not compile here.
    template <typename Descriptors, typename C>
    static bool init(C clock) {
        constexpr UsbKernel kernel = usb_default_kernel<C>();
        static_assert(!C::hse_runs || kernel != UsbKernel::hsi48,
                      "brio Usb: the Clock type runs the HSE, so the USB takes its 48 MHz from a PLL on it: give the "
                      "type brio::PllOutputs{.pll3_q = 48'000'000} (.pll2_q on the H543/H553), or name the "
                      "HSI48: init<Descriptors, brio::UsbKernel::hsi48>(clock)");
        return init<Descriptors, kernel>(clock);
    }

    /// Give the block back: the pull-up down, the interrupts off, the block
    /// in power-down and reset with its clock closed, the CRS stopped where
    /// init() had started it, USBSEL back at "no clock" (its reset value),
    /// the pads to analog. What says init() started the CRS is USBSEL itself:
    /// 11, the HSI48, is the one kernel under which it does, and no other
    /// code of this stratum writes the field; a CRS the program started while
    /// the USB ran on a PLL keeps running. The HSI48 and the VDDUSB monitor
    /// are left as they are: the RNG may run on the first (neither driver's
    /// release() stops it; a program that wants it off calls
    /// Rcc::hsi48_enable(false) with both released), and the second's draw
    /// was not measured.
    static void release() {
        static_assert(known, "brio Usb: the USB device is refused on this part (init())");
        connect(false);
        Nvic::disable(usb_irq);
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

    // ---- the UsbController contract ------------------------------------------------

    /// The embedded 1.5 kOhm pull-up on D+ (BCDR.DPPU, 61.6.6): what tells
    /// the host a full-speed device is there.
    static void connect(bool on) {
        const uint32_t b = regs().BCDR;
        regs().BCDR = on ? (b | usb_bcdr_dppu) : (b & ~usb_bcdr_dppu);
    }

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
     * a claim past the seven registers.
     */
    static bool configure_endpoint(uint8_t address, UsbEndpointType type, uint16_t max) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        const bool in = (address & 0x80u) != 0u;
        if (n == 0u || max == 0u || max > max_packet || type == UsbEndpointType::control ||
            type == UsbEndpointType::isochronous) {
            return false;
        }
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
                // arms any (util/usb/cdc.hpp's configure()).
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

    /// Every endpoint but zero released - status disabled, toggles cleared,
    /// any completion standing on them dropped - and the registers given
    /// back: the stack's answer to a bus reset and to a configuration the
    /// host takes away.
    static void deconfigure_endpoints() {
        for (uint8_t r = 1; r < usb_registers; ++r) {
            const uint32_t chep = regs().CHEP[r];
            // Every toggle written as it reads (a one inverts to zero), the
            // two completion flags cleared, the plain fields zero.
            regs().CHEP[r] = usb_chep_host_flags |
                             (chep & (usb_chep_statrx | usb_chep_stattx | usb_chep_dtogrx | usb_chep_dtogtx));
            forget(r);
        }
        for (uint8_t n = 1; n < 16u; ++n) {
            in_reg_[n] = no_register;
            out_reg_[n] = no_register;
            halted_in_[n] = usb_stat_nak;
            halted_out_[n] = usb_stat_nak;
        }
    }

    /**
     * The halt of one direction. Endpoint zero's is the protocol stall the
     * next SETUP clears in hardware (61.5.2: a SETUP sets both directions
     * to NAK). On a data endpoint the halt keeps the status it replaced
     * and the release - the host's CLEAR_FEATURE(ENDPOINT_HALT) - puts it
     * back with the data toggle at DATA0, which USB 2.0 9.4.5 asks of every
     * such clear (the host resets its own toggle with the same request); a
     * double-buffered OUT comes back with both buffers free and its grant
     * as its credits say. A packet submitted while the halt stands is kept
     * the same way, STALL staying in the register until the host clears it
     * (submit_in(), submit_out(), service()).
     *
     * The halt's store inverts the status bits it has read, and the hardware
     * may take a transaction to its end in between and move VALID to NAK
     * (61.5.2), which would leave neither STALL nor a status to come back
     * to. So the store is made twice, the second inverting nothing when the
     * first landed, and a completion standing unserved behind them says that
     * the packet the halt found armed has gone: NAK is what comes back.
     */
    static void stall(uint8_t address, bool on) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        const bool in = (address & 0x80u) != 0u;
        const uint8_t r = n == 0u ? uint8_t{0} : (in ? in_reg_[n] : out_reg_[n]);
        if (r == no_register) {
            return;
        }
        if (n == 0u) {
            if (in) {
                set_tx(0, on ? usb_stat_stall : usb_stat_nak, false);
            } else {
                set_rx(0, on ? usb_stat_stall : usb_stat_nak, false);
            }
            return;
        }
        const uint32_t chep = regs().CHEP[r];
        const uint32_t now = in ? (chep & usb_chep_stattx) >> 4 : (chep & usb_chep_statrx) >> 12;
        uint8_t& kept = in ? halted_in_[n] : halted_out_[n];
        if (on) {
            if (now != usb_stat_stall) {
                kept = static_cast<uint8_t>(now);
            }
            for (uint8_t store = 0; store < 2u; ++store) {
                if (in) {
                    set_tx(r, usb_stat_stall, false);
                } else {
                    set_rx(r, usb_stat_stall, false);
                }
            }
            if ((regs().CHEP[r] & (in ? usb_chep_vttx : usb_chep_vtrx)) != 0u) {
                kept = usb_stat_nak;
            }
            return;
        }
        uint32_t back = now == usb_stat_stall ? kept : now;
        kept = usb_stat_nak;
        if (in) {
            set_tx(r, back, true);
            return;
        }
        if (double_out_[r]) {
            // Both buffers free, DTOGRX at DATA0; SW_BUF opposite it - a
            // grant - when the class holds a credit, equal to it otherwise.
            const bool grant = out_credits_[r] != 0u;
            back = grant ? usb_stat_valid : usb_stat_nak;
            const uint32_t want_sw = grant ? usb_chep_dtogtx : 0u;
            regs().CHEP[r] = (chep & usb_chep_keep) | usb_chep_invariant | (chep & usb_chep_dtogrx) |
                             ((chep & usb_chep_dtogtx) ^ want_sw) | ((chep & usb_chep_statrx) ^ (back << 12));
            return;
        }
        set_rx(r, back, true);
    }

    static bool stalled(uint8_t address) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        const bool in = (address & 0x80u) != 0u;
        const uint8_t r = n == 0u ? uint8_t{0} : (in ? in_reg_[n] : out_reg_[n]);
        if (r == no_register) {
            return false;
        }
        const uint32_t chep = regs().CHEP[r];
        return in ? ((chep & usb_chep_stattx) >> 4) == usb_stat_stall
                  : ((chep & usb_chep_statrx) >> 12) == usb_stat_stall;
    }

    /// One packet into the endpoint's buffer A, its count into the
    /// descriptor, then STATTX to VALID - 61.5.2's order. An empty span is
    /// the zero-length packet. False for an endpoint not claimed or a
    /// packet past 64 bytes. On a halted data endpoint the packet is laid
    /// down and STATTX left at STALL: the release of the halt arms it.
    static bool submit_in(uint8_t number, std::span<const uint8_t> data) {
        const uint8_t r = number == 0u ? uint8_t{0} : (number < 16u ? in_reg_[number] : no_register);
        if (r == no_register || data.size() > max_packet) {
            return false;
        }
        const uint16_t a = usb_buffer_a(r);
        pma_write(a, data.data(), static_cast<uint32_t>(data.size()));
        bd(r).tx = a | (static_cast<uint32_t>(data.size()) << 16);
        const uint32_t chep = regs().CHEP[r];
        if (r != 0u && (chep & usb_chep_stattx) == (usb_stat_stall << 4)) {
            halted_in_[number] = usb_stat_valid;
            return true;
        }
        regs().CHEP[r] = with_tx(chep, usb_stat_valid);
        return true;
    }

    /**
     * Arm the reception of one packet. A single-buffered OUT (and endpoint
     * zero) goes to VALID and takes one packet. A data endpoint's call is
     * refused while a packet is armed and has not come, and while one has
     * come and its completion stands unserved (VTRX): VALID then would give
     * the hardware buffer B over a packet the service has not read, where
     * 61.5.2 orders the flag cleared, the count read and the packet
     * processed before VALID. The class re-arms from the completion's
     * out_done() (util/usb/cdc.hpp's arm_out()), so a refused call stalls
     * nothing: the completion that refused it is served as soon as the
     * caller's critical section ends. Endpoint zero's arming is the
     * stack's alone, inside the vector body after the service, and is not
     * refused. A double-buffered OUT counts the call as a credit, two at
     * most, and grants the hardware the next packet - SW_BUF toggled to
     * differ from DTOGRX, STATRX to VALID - when the credit is its first
     * and no completion stands unserved (the service grants then). On a
     * halted endpoint the call is recorded - a single buffer's one packet, a
     * double buffer's credit - and STATRX left at STALL: the release arms it.
     */
    static bool submit_out(uint8_t number, uint16_t max) {
        const uint8_t r = number == 0u ? uint8_t{0} : (number < 16u ? out_reg_[number] : no_register);
        if (r == no_register || max > max_packet) {
            return false;
        }
        const uint32_t chep = regs().CHEP[r];
        const bool halted = (chep & usb_chep_statrx) == (usb_stat_stall << 12);
        if (!double_out_[r]) {
            if (r != 0u) {
                const uint32_t stat = halted ? halted_out_[number] : (chep & usb_chep_statrx) >> 12;
                if ((chep & usb_chep_vtrx) != 0u || stat == usb_stat_valid) {
                    return false;
                }
                if (halted) {
                    halted_out_[number] = usb_stat_valid;
                    return true;
                }
            }
            set_rx(r, usb_stat_valid, false);
            return true;
        }
        if (out_credits_[r] >= out_slots) {
            return false;
        }
        out_credits_[r] = static_cast<uint8_t>(out_credits_[r] + 1u);
        if (out_credits_[r] == 1u && (chep & usb_chep_vtrx) == 0u && !halted) {
            grant(r, chep);
        }
        return true;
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

    static UsbSetup setup() { return setup_; }

    /**
     * What happened since the last call, acknowledged: the completions
     * first (CTR, by the endpoint IDN names, as long as one stands), then
     * the bus events. Called by the stack's vector body
     * (UsbDevice::isr()) and from nowhere else: at most 32 turns, nothing
     * masked, an event still standing after the last turn left in ISTR for
     * the next entry. ONE SERVICE PER REGISTER A CALL: UsbEvents carries
     * one completion bit per endpoint and direction and out_data() one
     * copy per register, so a second completion on a register already
     * served in this call - a double-buffered OUT granted at the first's
     * service completes again a packet's time later, some 50 us, which a
     * long call at a low clock can reach - ends the call and is taken at
     * the next entry, after the stack has read the first.
     */
    static UsbEvents take_events() {
        UsbEvents ev;
        uint8_t served = 0;
        for (uint8_t turn = 0; turn < 32u; ++turn) {
            const uint32_t istr = regs().ISTR;
            if ((istr & usb_istr_ctr) != 0u) {
                const uint8_t r = static_cast<uint8_t>(istr & usb_istr_idn);
                if ((served & (1u << r)) != 0u) {
                    break;
                }
                served = static_cast<uint8_t>(served | (1u << r));
                service(r, ev);
                continue;
            }
            if ((istr & usb_istr_rst_dcon) != 0u) {
                clear_istr(usb_istr_rst_dcon);
                on_bus_reset();
                ev.reset = true;
                continue;
            }
            if ((istr & usb_istr_susp) != 0u) {
                // 61.5.7's procedure: SUSPEN first, which also stops the
                // suspend detector raising SUSP again, then the flag.
                regs().CNTR = regs().CNTR | usb_cntr_suspen;
                clear_istr(usb_istr_susp);
                suspends_ = suspends_ + 1u;
                ev.suspend = true;
                continue;
            }
            if ((istr & usb_istr_wkup) != 0u) {
                // The hardware clears SUSPEN with the flag's rise (61.6.1);
                // the resume procedure clears it again, harmlessly.
                regs().CNTR = regs().CNTR & ~usb_cntr_suspen;
                clear_istr(usb_istr_wkup);
                wakeups_ = wakeups_ + 1u;
                ev.resume = true;
                continue;
            }
            if ((istr & usb_istr_err) != 0u) {
                clear_istr(usb_istr_err);
                bump(errors_);
                continue;
            }
            if ((istr & usb_istr_pmaovr) != 0u) {
                clear_istr(usb_istr_pmaovr);
                bump(overruns_);
                continue;
            }
            if ((istr & (usb_istr_sof | usb_istr_esof | usb_istr_l1req)) != 0u) {
                // Masked; cleared so a stray one cannot hold the loop.
                clear_istr(istr & (usb_istr_sof | usb_istr_esof | usb_istr_l1req));
                continue;
            }
            break;
        }
        return ev;
    }

    // ---- the low-power verbs (61.5.7) ---------------------------------------------------

    /// L2RES: the device's resume signalling, which a program drives for 1
    /// to 15 ms and then drops (61.6.1), only while suspended and only when
    /// the host enabled remote wake-up. Every one of those duties is the
    /// caller's: the timing; the configuration declaring the attribute
    /// (usb_configuration_head's remote_wakeup argument); and knowing that
    /// the host enabled it, which the stack acknowledges without recording
    /// (util/usb/device.hpp, SET_FEATURE(DEVICE_REMOTE_WAKEUP)).
    static void remote_wakeup(bool on) {
        const uint32_t c = regs().CNTR;
        regs().CNTR = on ? (c | usb_cntr_l2res) : (c & ~usb_cntr_l2res);
    }

    // ---- introspection --------------------------------------------------------------
    static uint16_t frame() { return static_cast<uint16_t>(regs().FNR & usb_fnr_fn); }
    /// FNR.LCK: two consecutive SOFs seen since the last reset or resume.
    static bool locked() { return (regs().FNR & usb_fnr_lck) != 0u; }
    /// [RXDP, RXDM] as two bits (table 691): 0b10 the idle J state.
    static uint8_t line_state() {
        const uint32_t f = regs().FNR;
        return static_cast<uint8_t>(((f & usb_fnr_rxdp) != 0u ? 2u : 0u) | ((f & usb_fnr_rxdm) != 0u ? 1u : 0u));
    }
    static uint8_t address() { return static_cast<uint8_t>(regs().DADDR & usb_daddr_add); }
    static bool pulled_up() { return (regs().BCDR & usb_bcdr_dppu) != 0u; }
    static bool suspended() { return (regs().CNTR & usb_cntr_suspen) != 0u; }
    static bool suspend_effective() { return (regs().CNTR & usb_cntr_susprdy) != 0u; }
    /// The register an endpoint direction holds (0xFF none), and whether it
    /// is a double-buffered OUT.
    static uint8_t register_of(uint8_t address) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        if (n == 0u) {
            return 0;
        }
        return (address & 0x80u) != 0u ? in_reg_[n] : out_reg_[n];
    }
    static bool double_buffered(uint8_t address) {
        const uint8_t r = register_of(address);
        return r != no_register && (address & 0x80u) == 0u && double_out_[r];
    }
    static uint8_t registers_used() {
        uint8_t k = 1;
        for (uint8_t r = 1; r < usb_registers; ++r) {
            if (ea_[r] != no_number) {
                ++k;
            }
        }
        return k;
    }
    /// The credits a class holds on an OUT endpoint: for a double-buffered
    /// OUT the count of submit_out() calls not yet answered; for a
    /// single-buffered one 1 while it stands VALID.
    static uint8_t out_armed(uint8_t number) {
        const uint8_t r = number < 16u ? (number == 0u ? uint8_t{0} : out_reg_[number]) : no_register;
        if (r == no_register) {
            return 0;
        }
        if (double_out_[r]) {
            return out_credits_[r];
        }
        return ((regs().CHEP[r] & usb_chep_statrx) >> 12) == usb_stat_valid ? 1u : 0u;
    }
    static uint32_t chep(uint8_t r) { return regs().CHEP[r & 7u]; }
    /// Saturating counters since init(): ISTR.ERR (a CRC, bit-stuff,
    /// framing or time-out error the host retried) and ISTR.PMAOVR (the
    /// packet memory not served in time), and the suspends and wake-ups.
    static uint16_t errors() { return errors_; }
    static uint16_t overruns() { return overruns_; }
    static uint32_t suspends() { return suspends_; }
    static uint32_t wakeups() { return wakeups_; }
    /// The erratum's wait in cycles (800 ns of the clock type's rate).
    static uint32_t erratum_cycles() { return erratum_cycles_; }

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

    /// Endpoint zero, which init() lays out and a bus reset lays out again:
    /// control, transmit in A at NAK, receive in B at VALID; the stale
    /// completions of every register dropped.
    static void lay_out_endpoint_zero() {
        for (uint8_t r = 1; r < usb_registers; ++r) {
            forget(r);
        }
        for (uint8_t n = 0; n < 16u; ++n) {
            in_reg_[n] = no_register;
            out_reg_[n] = no_register;
            halted_in_[n] = usb_stat_nak;
            halted_out_[n] = usb_stat_nak;
        }
        ea_[0] = 0;
        out_len_[0] = 0;
        bd(0).tx = usb_buffer_a(0);
        bd(0).rx = usb_rx_descriptor(usb_buffer_b(0));
        for (uint8_t r = 0; r < usb_registers; ++r) {
            const uint32_t chep = regs().CHEP[r];
            regs().CHEP[r] = usb_chep_host_flags |
                             (chep & (usb_chep_statrx | usb_chep_stattx | usb_chep_dtogrx | usb_chep_dtogtx));
        }
        const uint32_t chep = regs().CHEP[0];
        regs().CHEP[0] = usb_utype_control | usb_chep_invariant | ((chep & usb_chep_stattx) ^ (usb_stat_nak << 4)) |
                         ((chep & usb_chep_statrx) ^ (usb_stat_valid << 12));
    }

    static void forget(uint8_t r) {
        ea_[r] = no_number;
        double_out_[r] = false;
        out_credits_[r] = 0;
        out_len_[r] = 0;
    }

    /// A bus reset (61.5.2): the hardware has reset every endpoint register
    /// (but VTRX and VTTX) and the address; endpoint zero is laid out again
    /// at address zero within the 10 ms the chapter allows. A reset also
    /// ends a suspend.
    static void on_bus_reset() {
        regs().CNTR = regs().CNTR & ~(usb_cntr_suspen | usb_cntr_l2res);
        lay_out_endpoint_zero();
        regs().DADDR = usb_daddr_ef;
    }

    /// One register's completions: the reception first, so a SETUP that
    /// arrives while an IN completes is seen.
    static void service(uint8_t r, UsbEvents& ev) {
        if (r >= usb_registers) {
            return;
        }
        const uint32_t t0 = CycleCounter::now();
        const uint32_t chep = regs().CHEP[r];
        const uint8_t n = ea_[r];
        if ((chep & usb_chep_vtrx) != 0u) {
            uint16_t buffer;
            uint32_t count_word;
            if (double_out_[r]) {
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
                const uint8_t left = out_credits_[r] != 0u ? static_cast<uint8_t>(out_credits_[r] - 1u) : uint8_t{0};
                out_credits_[r] = left;
                const bool conflict = ((chep & usb_chep_dtogrx) != 0u) == ((chep & usb_chep_dtogtx) != 0u);
                uint32_t w = ((chep & usb_chep_keep) | usb_chep_invariant) & ~usb_chep_vtrx;
                if (left != 0u && (chep & usb_chep_statrx) != (usb_stat_stall << 12)) {   // a halted endpoint stays halted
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
            }
            uint32_t count = (count_word >> 16) & 0x3FFu;
            if (count > max_packet) {
                count = max_packet;
            }
            pma_read(buffer, out_buf_[r], count);
            out_len_[r] = static_cast<uint8_t>(count);
            if (r == 0u && (chep & usb_chep_setup) != 0u) {
                // SETUP stays frozen while VTRX stands (61.6.7): read from
                // the value taken before the clear.
                if (count == 8u) {
                    setup_ = parse_setup(reinterpret_cast<const uint8_t*>(out_buf_[0]));
                    ev.setup = true;
                } else {
                    set_rx(0, usb_stat_stall, false);
                    set_tx(0, usb_stat_stall, false);
                }
            } else if (n != no_number) {
                ev.out_done = static_cast<uint16_t>(ev.out_done | (1u << n));
            }
        }
        if ((chep & usb_chep_vttx) != 0u) {
            regs().CHEP[r] = ((regs().CHEP[r] & usb_chep_keep) | usb_chep_invariant) & ~usb_chep_vttx;
            if (n != no_number) {
                ev.in_done = static_cast<uint16_t>(ev.in_done | (1u << n));
            }
        }
    }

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

    /// Saturating: a counter that wraps would report a healthy bus.
    static void bump(volatile uint16_t& counter) {
        if (counter != 0xFFFFu) {
            counter = static_cast<uint16_t>(counter + 1u);
        }
    }

    static inline uint8_t ea_[usb_registers]{0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    static inline uint8_t in_reg_[16]{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                      0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    static inline uint8_t out_reg_[16]{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                       0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    static inline bool double_out_[usb_registers]{};
    static inline volatile uint8_t out_credits_[usb_registers]{};
    static_assert(usb_stat_nak == 2u);
    static inline uint8_t halted_in_[16]{2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};
    static inline uint8_t halted_out_[16]{2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};
    static inline uint8_t out_len_[usb_registers]{};
    static inline uint32_t out_buf_[usb_registers][usb_packet_max / 4u]{};
    static inline UsbSetup setup_{};
    static inline uint32_t erratum_cycles_ = 200;
    static inline uint32_t startup_cycles_ = 251;
    static inline volatile uint16_t errors_ = 0;
    static inline volatile uint16_t overruns_ = 0;
    static inline volatile uint32_t suspends_ = 0;
    static inline volatile uint32_t wakeups_ = 0;
};

using Usb = UsbOn<>;

/// The claim this driver makes - util/usb's controller contract - checked
/// on the declarations alone, which compile on every H5 header.
static_assert(UsbController<Usb>, "brio Usb: this driver no longer realizes util/usb's UsbController");

} // namespace brio
