/*
 * usb.hpp
 *
 * The CH32V203's USB device controller (RM ch. 21) as the endpoint
 * controller of brio's USB stack: `Usbd<pma_bytes>` realizes util/usb's
 * UsbController at the packet, so util/usb/device.hpp's UsbDevice
 * answers a host's enumeration over it and util/usb/cdc.hpp's UsbCdcAcm
 * makes the chip a serial port on its own connector - a console or a
 * byte transport a Linux host binds to its own cdc-acm driver. `Usbd` is
 * a monostate (a class with only static members, never instantiated:
 * one block, one set of state); nothing above the packet is this
 * file's. The CH32V303 has no such controller: its one full-speed
 * controller is ch32vx03/usbfs.hpp's.
 *
 * The smallest use, as docs/ch32vx03/usb.md's "How to use it" writes it
 * (with the descriptors, the clock task and print() beside it there):
 *
 *     using Usb = brio::Usbd<>;                                  // 384 bytes, CAN-safe
 *     using Port = brio::UsbCdcAcm<Usb, P>;                      // interface 0, endpoints 1 and 2
 *     using Device = brio::UsbDevice<Usb, Descriptors, Port>;
 *     Usb::init(clock);
 *     Device::start();                                             // the pull-up: the host enumerates from here
 *     BRIO_CH32_VECTOR(usb_lp_can1_rx0_handler) { Device::isr(); }
 *
 * Who calls what, and from where. init() and release() are setup verbs:
 * main(), after the clock task's init(); init() waits for nothing (the
 * analogue's start-up between clearing PDWN and clearing FRES is the
 * time between two stores), and both open or close gates with unguarded
 * read-modify-writes of RCC registers other drivers' gates share.
 * connect() is the stack's (UsbDevice::start() and stop() call it, and
 * the program calls those in main context): a read-modify-write of
 * EXTEN_CTR, unguarded - clock.hpp and pwr.hpp's regulator trims write
 * that register too - and the bus-master count taken or given back
 * under the platform's guard for a few instructions
 * (ch32vx03/bus_activity.hpp). The vector body is the stack's,
 * UsbDevice::isr(), bound by the program to `usb_lp_can1_rx0_handler`
 * (interrupt 36, shared with CAN1's receive FIFO 0) and called from
 * nothing else; it drains take_events(), a loop bounded at 32 turns
 * that masks nothing. The rest of the UsbController contract
 * (set_address, configure_endpoint, stall, submit_in, submit_out,
 * out_data, setup) is called by the stack inside that body, or by a
 * class's program side under the platform's critical section:
 * util/usb/cdc.hpp's write_byte(), write_bulk(), read_byte() and
 * consume() arm a packet so, and submit_in() copies up to 64 bytes into
 * the packet memory with interrupts masked. Storage: submit_in() copies
 * the caller's span before it returns; out_data() hands out the
 * driver's own copy of the last packet, valid until the next one on
 * that endpoint arrives. The readbacks (frame(), address(),
 * pulled_up(), the budget's two and the two counters) are single loads.
 *
 * What this block is. Register for register and bit for bit, it is the
 * USB device peripheral of the STM32F1 and F0 lines: eight endpoint
 * registers whose status fields are toggles, a control and a status
 * register, a device address, and a packet memory the CPU and the
 * engine share, addressed through a table of descriptors the program
 * lays out itself. Nothing here is DWC2 (the STM32F4's core) and
 * nothing here is the RP2040's: this is the third USB device controller
 * shape in this repository, and the first of its shape - which is why
 * it lives in this stratum and not in one of its own. An IP stratum is
 * born at the second family that carries the IP, never at the first.
 *
 * The packet memory is 512 bytes seen through a 32-bit window. Each
 * 16-bit word of it occupies four bytes of the CPU's address space, so
 * the PMA byte offset `o` lives at 0x40006000 + 2*o and nothing wider
 * than a halfword may be stored. Every access here goes through pma().
 *
 * And it is shared with the CAN controller. 21.2.1: when CAN is used,
 * its filter table takes the top 128 bytes and the USB keeps the low
 * 384. That is not a fact this file can check - CAN is another driver's
 * business - so it is a parameter: `Usbd<>` budgets 384 bytes and
 * refuses the endpoint that would not fit, and a program with no CAN
 * can say `Usbd<512>` and get the rest. The budget is spent by
 * configure_endpoint() in order, and a bus reset returns it.
 *
 * The status fields are written by XOR. STAT_RX, STAT_TX, DTOG_RX and
 * DTOG_TX are "write 1 to INVERT, write 0 to leave" (21.3.6), while
 * CTR_RX and CTR_TX in the same register are "write 0 to clear, write 1
 * to leave". So no field of an endpoint register can be written
 * directly: a store computes the XOR that lands on the value it wants
 * and puts ones in the two flags it must not disturb. That is what
 * write_epr(), set_stat_tx() and set_stat_rx() are for, and it is the
 * single sharpest edge of this peripheral.
 *
 * And the program must not sleep while it uses this block. Measured on
 * the bench, and the reference manual says the opposite: 2.4's table
 * gives Sleep as "core clock off, no effect on other clocks" and its
 * prose as "the core stops running and all peripherals are still
 * running" - but with the core in WFI or WFE this controller cannot
 * reach its packet memory. An armed bulk endpoint receives nothing (the
 * host's bytes are lost and the packet-memory overflow counts up, one
 * per attempt), and an enumeration never gets past its first control
 * transfer: the SETUP is taken and answered, the host acknowledges the
 * data, and the status stage dies with an overflow. The same image with
 * a loop that only step()s enumerates, configures and carries bytes with
 * not one overflow. And the vendor's own example (the EVT's SimulateCDC,
 * built with WCH's compiler) fails the same way with one wfi added to
 * its loop and with its own __WFE(), enumeration and bulk OUT alike,
 * while a busy-wait of the same length works - with the core woken
 * every USB frame, so the rule is not about how long a sleep lasts.
 * Nor is it the USB's alone: in Sleep no bus master but the core gets
 * a cycle (a DMA stalls the same way), and no mitigation short of
 * staying awake works - the overflow interrupt wakes the core but the
 * packet is gone, a NAK'd endpoint still overflows; dividing HCLK
 * works down to 24 MHz, and 12 fails like the sleep - which is why
 * init() refuses a tree below `usbd_min_hclk_hz`.
 * So the rule is a mechanism and not an instruction to the
 * programmer: an attached controller counts itself as a bus master
 * (ch32vx03/bus_activity.hpp), idle() does not sleep while it is
 * attached, and a sleep site refuses to arm over it - so a program
 * with USB may drive the kernel any way it likes, the loop included,
 * and what decides is the silicon's own state. `connect()` is where
 * the count is held and released.
 *
 * And an overflow is not something a receiver survives by itself. The
 * lost packet leaves its count in the halfword that carries the
 * buffer's size, and raises no completion - so an endpoint left alone
 * after one overflow reads as a buffer of zero blocks and loses every
 * packet after it, for ever. take_events() therefore writes that
 * encoding back, whenever the flag stands, on every claimed receiver
 * whose size field reads zero and which has no reception standing
 * (restore_rx_buffers), and service() drops a reception that completes
 * over a zero size field - its bytes are not the packet's - and arms the
 * receiver again. The overflow counter still climbs for as long as the
 * cause lasts, both repairs are counted (rx_repairs(), rx_dropped()), and
 * the port carries bytes again the moment the cause stops.
 *
 * What is not covered yet, each with its reason:
 *  - the double buffer (EP_KIND on a bulk endpoint) and the
 *    isochronous endpoints: a CDC console needs neither, and the
 *    double buffer changes the meaning of DTOG on every access - it is
 *    written when a program needs the bandwidth and can measure it.
 *  - suspend's low-power half: the handshake of 21.2.4 is kept as far
 *    as FSUSP, because that is what arms the wake-up (a module left
 *    running through a host's suspend never reports the resume -
 *    measured), but LPMODE and the regulator are not touched. What a
 *    suspended controller would let the program sleep through is a
 *    question for a meter, and the count above is deliberately held
 *    from the pull-up to the detach and not from the first packet to
 *    the suspend.
 *  - the 1-wire mode of CNTR, which the manual gives to another family's
 *    lot numbers. (The host/device controller of ch. 23 is a different
 *    peripheral with its own registers and its own driver,
 *    ch32vx03/usbfs.hpp.)
 *  - remote wake-up (CNTR.RESUME): no program asks for it yet.
 */

#pragma once

#include <stdint.h>

#include <span>

#include "ch32vx03/bus_activity.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "util/usb/device.hpp"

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
/// is twice as wide (see the file header).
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

/// USBD_ISTR (21.3.2). Every flag but CTR is read-and-write-zero: it is
/// cleared by storing a word with a ZERO in it and ones everywhere
/// else. CTR is not clearable here at all - it stands until the
/// endpoint's own CTR_RX/CTR_TX is cleared.
inline constexpr uint16_t istr_ep_mask = 0x000FU;     ///< which endpoint the CTR belongs to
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
inline constexpr uint16_t ep_type_iso       = 0x0400U;
inline constexpr uint16_t ep_type_interrupt = 0x0600U;

/// The four status codes, in the position of STAT_TX (shift for RX).
inline constexpr uint16_t ep_stat_disabled = 0x0U;
inline constexpr uint16_t ep_stat_stall    = 0x1U;
inline constexpr uint16_t ep_stat_nak      = 0x2U;
inline constexpr uint16_t ep_stat_valid    = 0x3U;

/// The bits a plain store must carry through untouched: the address,
/// the kind, the type, the read-only SETUP flag - and NOT the four
/// toggles, which a one would invert.
inline constexpr uint16_t ep_keep = ep_ea_mask | ep_kind | ep_type_mask | ep_setup;

/// THE BUS HAS A FLOOR, AND IT IS THE SLEEP FINDING BY ANOTHER ROUTE.
/// What this controller needs of the bus matrix is CYCLES: with the
/// core awake and HCLK divided down it enumerates and carries its four
/// kilobytes at 96, at 48 and at 24 MHz, and at 12 it fails exactly as
/// a sleeping core makes it fail - the packets lost and the overflow
/// counting up. 24 MHz is therefore the lowest rate this driver will be
/// run at, and init() refuses a slower tree where the rate is a
/// constant.
inline constexpr uint32_t usbd_min_hclk_hz = 24'000'000UL;

/// COUNTn_RX carries the buffer's SIZE as blocks, not as bytes: up to
/// 62 bytes in blocks of two, 64 and above in blocks of thirty-two
/// (21.3.10). The received count comes back in the low ten bits, under
/// the size field (BL_SIZE and NUM_BLOCK, the top six).
inline constexpr uint16_t usbd_count_rx_size = 0xFC00U;
inline constexpr uint16_t usbd_count_rx_count = 0x03FFU;
constexpr uint16_t usbd_count_rx_for(uint16_t bytes) {
    return bytes <= 62u ? static_cast<uint16_t>((bytes + 1u) / 2u << 10)
                        : static_cast<uint16_t>(0x8000U | (((bytes / 32u) - 1u) << 10));
}

/**
 * The device controller.
 *
 * `pma_bytes` is how much of the shared 512-byte memory this program
 * gives the USB (see the file header): 384 by default, which is what is
 * left when the CAN controller takes its filter table.
 */
template <uint16_t pma_bytes = 384>
struct Usbd {
    static_assert(pma_bytes >= 128u && pma_bytes <= 512u && (pma_bytes % 2u) == 0u,
                  "brio Usbd: the shared memory is 512 bytes, and the CAN filter table takes the "
                  "top 128 of them when CAN is used (RM 21.2.1)");
    static_assert(device::has_usbd, "brio Usbd: this part has no USB device controller");

    Usbd() = delete;

    /// The largest packet this driver stages out of the PMA - the
    /// full-speed maximum for control, bulk and interrupt endpoints.
    /// Isochronous endpoints may ask for more and are refused.
    static constexpr uint16_t max_packet = 64;
    /// The buffer description table is the first thing in the memory:
    /// eight entries of four halfwords.
    static constexpr uint16_t btable_offset = 0;
    static constexpr uint16_t buffer_floor = 64;

    static UsbdRegs& regs() { return *usbd(); }

    /**
     * Bring the block up: its clock, then the wake from power-down that
     * 21.2.2 spells out - clear PDWN, let the analogue start, clear
     * FRES, clear the status flags, arm the interrupts, enable the
     * endpoint machine at address zero. The pull-up is not raised here:
     * connect() is the stack's, and the host must not see a device
     * until the program is ready to answer it.
     *
     * A setup verb: main(), after the clock task's init(), once, before
     * UsbDevice::start(). It waits for nothing - the analogue's start
     * is the time between the store that clears PDWN and the one that
     * clears FRES. False only when `pma_bytes` cannot hold the table
     * and endpoint zero's two buffers (under 192 bytes), and then the
     * pads, the gate and the module out of reset are left as they are,
     * the interrupts not armed; the default budget always answers true.
     *
     * The clock is checked at compile time, and twice: this peripheral
     * wants 48 MHz exactly and the tree's USBPRE is what makes it
     * (clock.hpp), so a program whose rate cannot feed it does not
     * build; and the bus has its own floor, measured, so neither does a
     * program that would run the core below usbd_min_hclk_hz while the
     * controller is attached to it. What is checked is the clock type:
     * the clock task's own init() writes USBPRE and starts the PLL, so
     * it runs first.
     */
    template <typename C>
    static bool init(C clock) {
        static_assert(C::usb_hz == usb_required_hz,
                      "brio Usbd: this controller must be fed 48 MHz, and only a PLL rate of 48, "
                      "96 or 144 MHz divides to it (clock.hpp's USBPRE)");
        static_assert(C::hz >= usbd_min_hclk_hz,
                      "brio Usbd: this controller loses packets with HCLK below 24 MHz - "
                      "measured, and the same finding as the sleep: what it needs on the bus "
                      "matrix is cycles (96, 48 and 24 MHz carry data, 12 does not)");
        (void)clock;

        // THE PADS ARE STILL GPIO PADS, AND THIS IS THE STEP THAT IS
        // NOWHERE IN THE CHAPTER. D- and D+ are PA11 and PA12, and the
        // block reaches them THROUGH PORT A: with that port's clock
        // closed - which is how it comes out of reset - the pull-up
        // still works (it lives in EXTEN, not in the port), so the host
        // sees a device attach and starts enumerating, and then every
        // packet fails. Measured that way on this bench: the SETUP
        // counted but its first halfword never stored, sixteen
        // packet-memory overflows in one attempt, the host giving up
        // with a protocol error. WCH's own USB_Port_Set() opens the
        // port's clock and leaves the two pads FLOATING INPUTS before
        // it touches the pull-up, and so does this.
        //
        // The two pads are named through their PORT rather than as
        // Pin<'A', 11> and Pin<'A', 12>, because this is a template
        // whose body is checked where it is written: a Pin naming a pad
        // is formed there, and two packages of this family bond neither
        // of these (parts/ch32v203f8.hpp). What refuses the part is the
        // static_assert on device::has_usbd above, which is the same
        // fact - a part with this controller brings its pads out - and
        // the header still compiles everywhere, as every header of this
        // stratum must.
        Port<'A'>::configure(11, pin_nibble(PinMode::input, PinDrive::push_pull, PinSpeed::fast));
        Port<'A'>::configure(12, pin_nibble(PinMode::input, PinDrive::push_pull, PinSpeed::fast));
        Rcc::enable(Bus::pb1, rcc_pb1_usbd);

        regs().CNTR = usbd_fres;            // hold the module in reset, analogue on
        regs().CNTR = 0;                    // out of reset and out of power-down
        regs().ISTR = 0;                    // nothing pending from before

        next_buffer_ = buffer_floor;
        // The two counters belong to the ATTACHMENT and not to the
        // program: they say what this bring-up of the block has seen,
        // so a program that gives the block back and takes it again
        // reads its own attempt and not the last one's.
        errors_ = 0;
        overruns_ = 0;
        regs().BTABLE = btable_offset;
        if (!claim_control_endpoint()) {
            return false;
        }

        regs().CNTR = usbd_ctrm | usbd_resetm | usbd_suspm | usbd_wkupm | usbd_errm | usbd_pmaovrm;
        regs().DADDR = usbd_ef;

        Pfic::enable(Irq::usb_lp_can1_rx0);
        return true;
    }

    /// Give the block back: the interrupts off, the pull-up down, the
    /// module in reset and its clock closed. A setup verb, main context;
    /// the pull-up's drop gives the bus-master count back (connect()),
    /// and the two pads stay the floating inputs init() made them.
    static void release() {
        connect(false);
        regs().CNTR = usbd_fres | usbd_pdwn;
        Pfic::disable(Irq::usb_lp_can1_rx0);
        Rcc::disable(Bus::pb1, rcc_pb1_usbd);
    }

    // ---- the UsbController contract ---------------------------------------

    /// The internal 1.5k pull-up on D+, which is what tells the host a
    /// full-speed device is there. It lives in EXTEN and not in this
    /// block (RM 33.2.1), so the store masks the lock-up flag out - that
    /// bit is write-one-to-clear and is not this driver's to take.
    ///
    /// And it is where this controller counts itself as a bus master.
    /// From the pull-up to the detach the block reaches its packet
    /// memory whenever the host speaks, and in a sleep of any depth it
    /// cannot (the file header); so an attached controller holds one
    /// count in ch32vx03/bus_activity.hpp, which is what keeps the
    /// kernel's idle path from sleeping and a sleep site from arming.
    ///
    /// The stack's verb (UsbDevice::start() and stop()), main context:
    /// the EXTEN_CTR store is an unguarded read-modify-write, and the
    /// count moves only on a change, under the platform's guard.
    static void connect(bool on) {
        const bool was = pulled_up();
        const uint32_t ctr = exten()->CTR & ~exten_lkuprst;
        exten()->CTR = on ? (ctr | exten_usbd_pullup) : (ctr & ~exten_usbd_pullup);
        if (on != was) {
            if (on) {
                BusActivity::entered();
            } else {
                BusActivity::left();
            }
        }
    }

    static void set_address(uint8_t address) {
        regs().DADDR = static_cast<uint16_t>(usbd_ef | (address & usbd_daddr_mask));
    }

    /**
     * Claim one direction of one endpoint: its type, its buffer in the
     * shared memory, and its status set to NAK - armed by submit_in or
     * submit_out and not before.
     *
     * False when the packet is larger than this driver stages, when the
     * endpoint number is past the eight this block has, or when the
     * memory budget is spent.
     */
    static bool configure_endpoint(uint8_t address, UsbEndpointType type, uint16_t max) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        const bool in = (address & 0x80u) != 0u;
        if (n >= 8u || max == 0u || max > max_packet) {
            return false;
        }
        const uint16_t size = static_cast<uint16_t>((max + 1u) & ~1u);   // the PMA moves halfwords
        if (next_buffer_ + size > pma_bytes) {
            return false;
        }
        const uint16_t buffer = next_buffer_;
        next_buffer_ = static_cast<uint16_t>(next_buffer_ + size);

        // THE DIRECTION'S TOGGLE BACK TO DATA0, which a configuration
        // promises the host (USB 2.0 9.4.5) and which nothing else here
        // gives: the toggle bits survive a bus reset and a new
        // configuration on this silicon - MEASURED, a reconnect after an
        // odd count of packets left DTOG_RX at DATA1 and the host's first
        // packet of the new configuration was ACKed and dropped as a
        // repeat. The bit is written as it reads, which inverts a one.
        const uint16_t epr = regs().EPR[n].R;
        const uint16_t dtog = in ? static_cast<uint16_t>(epr & ep_dtog_tx)
                                 : static_cast<uint16_t>(epr & ep_dtog_rx);
        write_epr(n, static_cast<uint16_t>(n | eptype_code(type) | dtog));
        if (in) {
            tx_addr_[n] = buffer;
            pma(entry(n) + 0u) = buffer;
            pma(entry(n) + 2u) = 0;
            set_stat_tx(n, ep_stat_nak);
        } else {
            rx_addr_[n] = buffer;
            rx_size_[n] = size;
            rx_code_[n] = usbd_count_rx_for(size);
            pma(entry(n) + 4u) = buffer;
            pma(entry(n) + 6u) = rx_code_[n];
            set_stat_rx(n, ep_stat_nak);
        }
        return true;
    }

    /// Every endpoint but zero released, the two completion flags of each
    /// cleared with it (they clear on a zero, 21.3.6, and a later
    /// configuration would take one left standing for its own), and the
    /// memory they held given back - the stack's answer to a bus reset and
    /// to a configuration the host takes away.
    static void deconfigure_endpoints() {
        for (uint8_t n = 1; n < 8u; ++n) {
            set_stat_tx(n, ep_stat_disabled);
            set_stat_rx(n, ep_stat_disabled);
            regs().EPR[n].R = 0;   // a zero in every toggle leaves it, in both flags clears them
            tx_addr_[n] = 0;
            rx_addr_[n] = 0;
            rx_size_[n] = 0;
            rx_code_[n] = 0;
            out_len_[n] = 0;
            halted_tx_[n] = static_cast<uint8_t>(ep_stat_nak);
            halted_rx_[n] = static_cast<uint8_t>(ep_stat_nak);
        }
        next_buffer_ = static_cast<uint16_t>(buffer_floor + 2u * max_packet);   // endpoint zero's two
    }

    /**
     * The halt of one direction. Endpoint zero's is the protocol stall a
     * SETUP clears, and its release is NAK.
     *
     * ON A DATA ENDPOINT THE RELEASE GIVES BACK WHAT THE HALT TOOK, AT
     * DATA0. The halt keeps the status it replaced, and the release - a
     * host's CLEAR_FEATURE(ENDPOINT_HALT) - writes that status back with
     * the toggle at DATA0, which USB 2.0 9.4.5 asks of every such clear
     * (the host resets its own toggle with the same request). MEASURED,
     * and the reason: a release to NAK left an endpoint the class had
     * armed for a reception unarmed for good while the class went on
     * counting it armed - the host's next packet NAKed until a reconnect
     * - and the toggle left where the halt found it (DATA1 after one
     * packet) made the endpoint drop the host's next DATA0 as a repeat.
     * A packet armed for an IN before the halt is offered again, never
     * having been taken. A packet or a reception submitted while the halt
     * stands is recorded and leaves it standing (submit_in(),
     * submit_out()): only the host's clear ends it.
     *
     * The halt's store inverts the status bits it has read, and the block
     * may end a transaction in between and move VALID to NAK (21.3.6), so it
     * is made twice, the second inverting nothing when the first landed, and
     * a completion standing unserved behind them says that the packet the
     * halt found armed has gone: NAK is what comes back.
     */
    static void stall(uint8_t address, bool on) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        if (n >= 8u) {
            return;
        }
        const bool in = (address & 0x80u) != 0u;
        if (n == 0u) {
            const uint16_t stat = on ? ep_stat_stall : ep_stat_nak;
            if (in) {
                set_stat_tx(n, stat);
            } else {
                set_stat_rx(n, stat);
            }
            return;
        }
        const uint16_t epr = regs().EPR[n].R;
        const uint16_t now = in ? static_cast<uint16_t>((epr & ep_stat_tx) >> 4)
                                : static_cast<uint16_t>((epr & ep_stat_rx) >> 12);
        uint8_t& kept = in ? halted_tx_[n] : halted_rx_[n];
        if (on) {
            if (now != ep_stat_stall) {
                kept = static_cast<uint8_t>(now);
            }
            for (uint8_t store = 0; store < 2u; ++store) {
                if (in) {
                    set_stat_tx(n, ep_stat_stall);
                } else {
                    set_stat_rx(n, ep_stat_stall);
                }
            }
            if ((regs().EPR[n].R & (in ? ep_ctr_tx : ep_ctr_rx)) != 0u) {
                kept = static_cast<uint8_t>(ep_stat_nak);
            }
            return;
        }
        const uint16_t back = now == ep_stat_stall ? kept : now;
        kept = static_cast<uint8_t>(ep_stat_nak);
        // The status and the toggle in one store: the toggle's bit is
        // written as it reads, which INVERTS a one to zero and leaves a
        // zero where it is (21.3.6).
        const uint16_t keep = in ? static_cast<uint16_t>(ep_keep | ep_stat_tx | ep_dtog_tx)
                                 : static_cast<uint16_t>(ep_keep | ep_stat_rx | ep_dtog_rx);
        const uint16_t want = in ? static_cast<uint16_t>(back << 4) : static_cast<uint16_t>(back << 12);
        regs().EPR[n].R = static_cast<uint16_t>(((epr & keep) ^ want) | ep_ctr_rx | ep_ctr_tx);
    }

    static bool stalled(uint8_t address) {
        const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
        if (n >= 8u) {
            return false;
        }
        const uint16_t epr = regs().EPR[n].R;
        return (address & 0x80u) != 0u
                   ? ((epr & ep_stat_tx) >> 4) == ep_stat_stall
                   : ((epr & ep_stat_rx) >> 12) == ep_stat_stall;
    }

    /// One packet into the endpoint's buffer, and the endpoint armed to
    /// answer the next IN token with it. An empty span is the
    /// zero-length packet. False for a number past 7, a packet past 64
    /// bytes and an endpoint with no transmit buffer, which is one nothing
    /// has claimed: its offset would be 0, the descriptor table. On a halted
    /// data endpoint the packet is laid down and the halt left standing, the
    /// release arming it.
    static bool submit_in(uint8_t number, std::span<const uint8_t> data) {
        if (number >= 8u || data.size() > max_packet || tx_addr_[number] == 0u) {
            return false;
        }
        pma_write(tx_addr_[number], data);
        pma(entry(number) + 2u) = static_cast<uint16_t>(data.size());
        if (number != 0u && halted(number, ep_stat_tx, 4)) {
            halted_tx_[number] = static_cast<uint8_t>(ep_stat_valid);
            return true;
        }
        set_stat_tx(number, ep_stat_valid);
        return true;
    }

    /// Arm the reception of one packet. The buffer and its size were
    /// fixed by configure_endpoint, the size's encoding with them; what
    /// this rewrites is that encoding, because the hardware overwrites the
    /// halfword with the COUNT of what arrived. On a halted data endpoint the reception is
    /// recorded and the halt left standing, the release arming it. On
    /// endpoint zero, which service() arms again at every reception, a
    /// packet that has come since, or the reception already standing, is
    /// left alone: the size rewritten over the count of a packet that has
    /// arrived would hand the stack an empty one. That this can happen is
    /// counted and not run: 315 instructions from service() to here, 13 us
    /// at the 24 MHz floor, where a seven-byte data stage needs about 11.
    static bool submit_out(uint8_t number, uint16_t max) {
        if (number >= 8u || rx_size_[number] == 0u || max > rx_size_[number]) {
            return false;
        }
        if (number == 0u) {
            const uint16_t epr = regs().EPR[0].R;
            if ((epr & ep_ctr_rx) != 0u ||
                (epr & ep_stat_rx) == static_cast<uint16_t>(ep_stat_valid << 12)) {
                return true;
            }
        }
        pma(entry(number) + 6u) = rx_code_[number];
        arm_rx(number);
        return true;
    }

    /// What the last OUT packet on that endpoint carried. The bytes were
    /// copied out of the shared memory when the packet arrived, so this
    /// span stays valid until the next one does.
    static std::span<const uint8_t> out_data(uint8_t number) {
        if (number >= 8u) {
            return {};
        }
        return {out_buf_[number], out_len_[number]};
    }

    /// Bytes of a received packet copied on: out_data() lies in the
    /// driver's own buffer, in SRAM, which memcpy reads at any alignment.
    static void copy_out_data(uint8_t* to, const uint8_t* from, size_t n) { memcpy(to, from, n); }

    static UsbSetup setup() { return setup_; }

    /**
     * What happened since the last call, acknowledged.
     *
     * The status register is drained in a loop because several events
     * can stand at once and CTR is not clearable in it at all - it
     * falls only when the endpoint's own flag does. The loop is bounded:
     * a block that keeps raising events would otherwise hold the
     * handler for ever.
     *
     * Called by the stack's vector body (UsbDevice::isr()) and from
     * nowhere else: at most 32 turns, ending at the first service of
     * endpoint zero, nothing masked, and an event still standing after
     * the last turn left standing in ISTR.
     */
    static UsbEvents take_events() {
        UsbEvents ev;
        for (uint8_t turn = 0; turn < 32u; ++turn) {
            const uint16_t istr = regs().ISTR;

            if ((istr & istr_reset) != 0u) {
                clear_istr(istr_reset);
                on_bus_reset();
                ev.reset = true;
                continue;
            }
            if ((istr & istr_susp) != 0u) {
                // THE SUSPEND IS A HANDSHAKE AND NOT A NOTIFICATION
                // (21.2.4): the program answers the bus going idle by
                // putting the module in suspend itself, with FSUSP. That
                // is what shields the detector - the flag is the bus
                // STATE and the hardware raises it again while the bus
                // stays idle - and it is also what arms the wake-up:
                // measured, a module left running through a host's
                // suspend never reports the resume, because the
                // condition for WKUP is a wake-up signal reaching a
                // SUSPENDED module. LPMODE, the low-power half of the
                // same paragraph, is not touched here (the file header).
                force_suspend(true);
                clear_istr(istr_susp);
                ev.suspend = true;
                continue;
            }
            if ((istr & istr_wkup) != 0u) {
                // The way back, in the manual's order: the detector
                // restarted first, the flag cleared after.
                force_suspend(false);
                clear_istr(istr_wkup);
                ev.resume = true;
                continue;
            }
            if ((istr & istr_err) != 0u) {
                clear_istr(istr_err);
                bump(errors_);
                continue;
            }
            if ((istr & istr_pmaovr) != 0u) {
                clear_istr(istr_pmaovr);
                restore_rx_buffers();
                bump(overruns_);
                continue;
            }
            if ((istr & istr_sof) != 0u) {
                clear_istr(istr_sof);
                continue;
            }
            if ((istr & istr_esof) != 0u) {
                clear_istr(istr_esof);
                continue;
            }
            if ((istr & istr_ctr) != 0u) {
                const uint8_t n = static_cast<uint8_t>(istr & istr_ep_mask);
                service(n, ev);
                if (n == 0u) {
                    // ENDPOINT ZERO ENDS THE PASS: it rearms itself at each
                    // reception (service()), so the data of the request a
                    // SETUP opens can stand here by the next turn, and the
                    // stack takes a completion of endpoint zero that comes
                    // with a SETUP for the previous request's. What is left
                    // keeps CTR raised; that a flag standing at the return
                    // pends the interrupt again is not stated in WCH's
                    // manual.
                    break;
                }
                continue;
            }
            break;
        }
        return ev;
    }

    // ---- introspection -----------------------------------------------------
    static uint16_t frame() { return static_cast<uint16_t>(regs().FNR & 0x07FFu); }
    static uint8_t address() { return static_cast<uint8_t>(regs().DADDR & usbd_daddr_mask); }
    static bool pulled_up() { return (exten()->CTR & exten_usbd_pullup) != 0u; }
    static uint16_t buffer_used() { return next_buffer_; }
    static uint16_t buffer_free() { return static_cast<uint16_t>(pma_bytes - next_buffer_); }
    /// The counters saturate and count from init(): what THIS bring-up of
    /// the block has seen. Written by the controller's vector, read from
    /// any context. overruns() counts the packet-memory overflows, one per
    /// failed attempt; rx_repairs() the receivers whose wiped size field
    /// the repair wrote back (restore_rx_buffers); rx_dropped() the
    /// receptions that completed over a wiped size field and were dropped,
    /// their bytes not the packet's (service()) - each a packet the host
    /// was told it delivered, lost.
    static uint16_t errors() { return errors_; }
    static uint16_t overruns() { return overruns_; }
    static uint16_t rx_repairs() { return rx_repairs_; }
    static uint16_t rx_dropped() { return rx_dropped_; }

private:
    /// The buffer description entry of endpoint n, as a PMA offset.
    static constexpr uint16_t entry(uint8_t n) {
        return static_cast<uint16_t>(btable_offset + 8u * n);
    }

    static volatile uint16_t& pma(uint16_t offset) { return usbd_pma(offset); }

    static constexpr uint16_t eptype_code(UsbEndpointType type) {
        switch (type) {
            case UsbEndpointType::control:   return ep_type_control;
            case UsbEndpointType::isochronous: return ep_type_iso;
            case UsbEndpointType::interrupt: return ep_type_interrupt;
            default:                         return ep_type_bulk;
        }
    }

    /// A plain store into an endpoint register: the fields that are
    /// ordinary bits, with ZERO in every toggle (which leaves them) and
    /// ONE in the two flags (which leaves them too).
    static void write_epr(uint8_t n, uint16_t value) {
        regs().EPR[n].R = static_cast<uint16_t>(value | ep_ctr_rx | ep_ctr_tx);
    }

    /// The status field at `shift` reads STALL.
    static bool halted(uint8_t n, uint16_t field, uint8_t shift) {
        return (regs().EPR[n].R & field) == static_cast<uint16_t>(ep_stat_stall << shift);
    }

    /// The transmit status, written by XOR (see the file header).
    static void set_stat_tx(uint8_t n, uint16_t stat) {
        const uint16_t current = regs().EPR[n].R;
        const uint16_t want = static_cast<uint16_t>(stat << 4);
        regs().EPR[n].R = static_cast<uint16_t>(((current & (ep_keep | ep_stat_tx)) ^ want) |
                                                ep_ctr_rx | ep_ctr_tx);
    }

    /// The receive status, the same way.
    static void set_stat_rx(uint8_t n, uint16_t stat) {
        const uint16_t current = regs().EPR[n].R;
        const uint16_t want = static_cast<uint16_t>(stat << 12);
        regs().EPR[n].R = static_cast<uint16_t>(((current & (ep_keep | ep_stat_rx)) ^ want) |
                                                ep_ctr_rx | ep_ctr_tx);
    }

    /// A reception armed over the size encoding just written: VALID, or
    /// on a halted data endpoint recorded for the release.
    static void arm_rx(uint8_t n) {
        if (n != 0u && halted(n, ep_stat_rx, 12)) {
            halted_rx_[n] = static_cast<uint8_t>(ep_stat_valid);
            return;
        }
        set_stat_rx(n, ep_stat_valid);
    }

    /// Clear one of the two completion flags: a zero in the one that
    /// goes, a one in the other, zeros in every toggle.
    static void clear_ctr_rx(uint8_t n) {
        regs().EPR[n].R = static_cast<uint16_t>((regs().EPR[n].R & ep_keep) | ep_ctr_tx);
    }
    static void clear_ctr_tx(uint8_t n) {
        regs().EPR[n].R = static_cast<uint16_t>((regs().EPR[n].R & ep_keep) | ep_ctr_rx);
    }

    /// The status register's flags are read-and-write-zero: a store with
    /// a zero in one bit and ones everywhere else clears exactly it.
    static void clear_istr(uint16_t flag) {
        regs().ISTR = static_cast<uint16_t>(~flag);
    }

    /**
     * THE REPAIR AFTER A LOST PACKET, and the same halfword's trap for
     * the third time. An ordinary reception writes its length into the
     * low ten bits of COUNTn_RX and leaves the SIZE above them standing
     * (0x8440 for a 64-byte packet in a 64-byte buffer, measured). An
     * overflow does not: the size field comes back ZERO, the halfword
     * reading as the bare count (0x0040, measured over the debug port
     * on a wedged endpoint) - and because the packet never completed
     * there is no CTR_RX, so no layer above ever arms that endpoint
     * again. It stays VALID over a buffer that now reads as ZERO
     * BLOCKS, and every packet after it overflows too: measured, an
     * endpoint left alone after one overflow takes 64 bytes in 200 ms
     * where a healthy one takes ninety thousand, and the counter climbs
     * for as long as the host keeps sending. A receiver held at NAK was
     * measured over a zero size too, the class holding it there with its
     * ring full, and every OUT the host retries at that NAK raises the
     * overflow again (150 more flags between each of fifteen prints, the
     * endpoint NAK throughout, until the class armed it). How the size got
     * there is inferred, not established: a packet that came before this
     * repair and completed over the zero blocks, or one that completed
     * whole and lost its size to an overflow while CTR_RX stood (RM
     * 21.2.2 has a packet longer than its buffer answered STALL, not
     * completed).
     *
     * So the size encoding is written back on every claimed receiver
     * whose size field reads zero, whatever its status: endpoint zero
     * takes a SETUP in every state (RM 21.2.2 (4)) and the stack holds it
     * at STALL after each request it refuses, and a data endpoint halted
     * over a zero size would overflow at its release. THE FIELD IS READ
     * FIRST and written only when it reads zero. A receiver whose size
     * stands is never written, so a packet that completes between the
     * look and the store - its count landing in this same halfword - is
     * never written over; the store of a bare size there would hand the
     * class an empty packet the host was told it delivered. A receiver
     * with a reception standing is left alone as well: its halfword is
     * service()'s to read, and service() drops one that completed over a
     * zero size. What remains is a store into a field already wiped: a
     * reception completing over that wiped buffer in the instant between
     * the look and the store reaches the class as an empty packet, never
     * as bytes the block did not write.
     */
    static void restore_rx_buffers() {
        for (uint8_t n = 0; n < 8u; ++n) {
            const uint16_t code = rx_code_[n];
            if (code == 0u || (regs().EPR[n].R & ep_ctr_rx) != 0u) {
                continue;
            }
            volatile uint16_t& count_rx = pma(entry(n) + 6u);
            if ((count_rx & usbd_count_rx_size) != 0u) {
                continue;
            }
            count_rx = code;
            bump(rx_repairs_);
        }
    }

    /// The module's own suspend, in the control register the interrupt
    /// masks live in - so it is read, changed and written whole.
    static void force_suspend(bool on) {
        const uint16_t cntr = regs().CNTR;
        regs().CNTR = on ? static_cast<uint16_t>(cntr | usbd_fsusp)
                         : static_cast<uint16_t>(cntr & ~usbd_fsusp);
    }

    // THE COPIES WALK A POINTER. Each halfword of the packet memory sits
    // in a 32-bit slot of the bus (usbd_pma()), so the walk steps two
    // halfwords of address per halfword of packet; the offset is turned
    // into an address once, not rebuilt and zero-extended at every
    // halfword.
    static void pma_write(uint16_t offset, std::span<const uint8_t> data) {
        volatile uint16_t* p = &pma(offset);
        const uint8_t* in = data.data();
        const uint8_t* const pairs_end = in + (data.size() & ~static_cast<size_t>(1u));
        for (; in != pairs_end; in += 2, p += 2) {
            *p = static_cast<uint16_t>(in[0] | (static_cast<uint16_t>(in[1]) << 8));
        }
        if ((data.size() & 1u) != 0u) {
            // The odd tail: the high byte of the halfword is not sent,
            // because COUNTn_TX and not the buffer says how long the
            // packet is.
            *p = in[0];
        }
    }

    static void pma_read(uint16_t offset, uint8_t* out, uint16_t count) {
        const volatile uint16_t* p = &pma(offset);
        uint8_t* const pairs_end = out + (count & ~1u);
        for (; out != pairs_end; out += 2, p += 2) {
            const uint16_t w = *p;
            out[0] = static_cast<uint8_t>(w);
            out[1] = static_cast<uint8_t>(w >> 8);
        }
        if ((count & 1u) != 0u) {
            out[0] = static_cast<uint8_t>(*p);
        }
    }

    /// Endpoint zero, which init() claims and a bus reset re-claims: two
    /// buffers of the full-speed maximum, control type, receiving.
    static bool claim_control_endpoint() {
        if (buffer_floor + 2u * max_packet > pma_bytes) {
            return false;
        }
        tx_addr_[0] = buffer_floor;
        rx_addr_[0] = static_cast<uint16_t>(buffer_floor + max_packet);
        rx_size_[0] = max_packet;
        rx_code_[0] = control_rx_code;
        next_buffer_ = static_cast<uint16_t>(buffer_floor + 2u * max_packet);

        // A RECEPTION ALREADY IN THE BUFFER IS NOT DISTURBED. The
        // halfword that says how big the buffer is is the SAME one the
        // hardware writes the received count into, so laying the
        // endpoint out again over a packet that has arrived but not yet
        // been serviced destroys its length - and a SETUP of length zero
        // is a request the stack can only stall. That is not a corner:
        // the bus reset and the first SETUP after it are microseconds
        // apart and both can be standing when the handler finally looks
        // (measured on this bench, with the ISR held at a breakpoint).
        const bool reception_pending = (regs().EPR[0].R & ep_ctr_rx) != 0u;

        pma(entry(0) + 0u) = tx_addr_[0];
        pma(entry(0) + 2u) = 0;
        pma(entry(0) + 4u) = rx_addr_[0];
        if (!reception_pending) {
            pma(entry(0) + 6u) = control_rx_code;
        }

        write_epr(0, ep_type_control);
        set_stat_tx(0, ep_stat_nak);
        if (!reception_pending) {
            set_stat_rx(0, ep_stat_valid);
        }
        return true;
    }

    /**
     * A bus reset, which this block takes literally: the endpoint
     * registers, the address and the table are back at their reset
     * values, so the control endpoint has to be laid out again before
     * the host's first SETUP - which follows within microseconds.
     */
    static void on_bus_reset() {
        // A RESET ENDS ANY SUSPEND, and a host may drive one straight
        // out of it (21.2.4 asks a suspended device to take the reset
        // as an ordinary one): the module is put back to work before
        // its endpoints are laid out again.
        force_suspend(false);
        for (uint8_t n = 1; n < 8u; ++n) {
            tx_addr_[n] = 0;
            rx_addr_[n] = 0;
            rx_size_[n] = 0;
            rx_code_[n] = 0;
            out_len_[n] = 0;
        }
        regs().BTABLE = btable_offset;
        (void)claim_control_endpoint();
        regs().DADDR = usbd_ef;
    }

    /// One endpoint's completion: the reception first, because a SETUP
    /// that arrives while a transmission completes must be seen.
    static void service(uint8_t n, UsbEvents& ev) {
        if (n >= 8u) {
            return;
        }
        const uint16_t epr = regs().EPR[n].R;

        if ((epr & ep_ctr_rx) != 0u) {
            // A RECEPTION OVER A WIPED SIZE IS DROPPED. A completed
            // reception keeps the size field standing (restore_rx_buffers);
            // one that reads zero there completed over the zero blocks an
            // overflow left, so the buffer holds what the block did NOT
            // write - the previous packet's bytes, handed on they would be
            // a packet duplicated and one lost, with nothing to tell. It
            // is counted and not handed on, the receiver armed again as
            // the layer above left it armed (endpoint zero below, as at
            // every reception). One mask on the halfword already read.
            const uint16_t count_rx = pma(entry(n) + 6u);
            const bool wiped = (count_rx & usbd_count_rx_size) == 0u;
            const bool is_setup = (epr & ep_setup) != 0u;
            if (!wiped) {
                const uint16_t count = static_cast<uint16_t>(count_rx & usbd_count_rx_count);
                const uint16_t len = count > max_packet ? max_packet : count;
                pma_read(rx_addr_[n], out_buf_[n], len);
                out_len_[n] = static_cast<uint8_t>(len);
            }
            clear_ctr_rx(n);
            if (wiped) {
                bump(rx_dropped_);
                if (n != 0u) {
                    pma(entry(n) + 6u) = rx_code_[n];
                    arm_rx(n);
                }
            } else if (is_setup && n == 0u) {
                setup_ = parse_setup(out_buf_[0], out_len_[0]);
                ev.setup = true;
            } else {
                ev.out_done = static_cast<uint16_t>(ev.out_done | (1u << n));
            }
            if (is_setup && n == 0u) {
                // A SETUP BEGINS A NEW TRANSFER, so the transmit side
                // goes back to NAK whatever it was: a control endpoint
                // that answered the previous request with a STALL would
                // otherwise stall the new one's data stage before the
                // stack ever saw it.
                set_stat_tx(0, ep_stat_nak);
            }
            if (n == 0u) {
                // THE CONTROL ENDPOINT RE-ARMS ITSELF, and it must: the
                // host may send the next SETUP at any moment, including
                // one that abandons the transfer in progress, and no
                // layer above knows that in time. The stack's
                // submit_out() arms an OUT DATA stage; this arms the
                // endpoint itself.
                //
                // The size field is rewritten with it, because the
                // hardware puts the RECEIVED COUNT in that same halfword
                // and wipes the block encoding doing so (measured on the
                // bench: an endpoint left as the hardware leaves it
                // acknowledges the next packet and stores NONE of it,
                // the count arriving in an otherwise untouched memory).
                pma(entry(0) + 6u) = control_rx_code;
                set_stat_rx(0, ep_stat_valid);
            }
        }

        if ((epr & ep_ctr_tx) != 0u) {
            clear_ctr_tx(n);
            ev.in_done = static_cast<uint16_t>(ev.in_done | (1u << n));
        }
    }

    static UsbSetup parse_setup(const uint8_t* b, uint8_t len) {
        if (len < 8u) {
            return {};
        }
        return {b[0], b[1],
                static_cast<uint16_t>(b[2] | (static_cast<uint16_t>(b[3]) << 8)),
                static_cast<uint16_t>(b[4] | (static_cast<uint16_t>(b[5]) << 8)),
                static_cast<uint16_t>(b[6] | (static_cast<uint16_t>(b[7]) << 8))};
    }

    /// Saturating: a counter that wraps would report a healthy bus. The
    /// vector is the one writer.
    static void bump(volatile uint16_t& counter) {
        const uint16_t now = counter;
        if (now != 0xFFFFu) {
            counter = static_cast<uint16_t>(now + 1u);
        }
    }

    /// Endpoint zero's receive buffer is always the full-speed maximum.
    static constexpr uint16_t control_rx_code = usbd_count_rx_for(max_packet);

    // Moved by the vector (a configuration, a bus reset), read back by
    // buffer_used() and buffer_free().
    static inline volatile uint16_t next_buffer_ = buffer_floor;
    /// The status each data endpoint's halt replaced (stall() above),
    /// NAK - code 2 - when it holds none.
    static_assert(ep_stat_nak == 2u);
    static inline uint8_t halted_tx_[8]{2, 2, 2, 2, 2, 2, 2, 2};
    static inline uint8_t halted_rx_[8]{2, 2, 2, 2, 2, 2, 2, 2};
    static inline uint16_t tx_addr_[8]{};
    static inline uint16_t rx_addr_[8]{};
    static inline uint16_t rx_size_[8]{};
    /// rx_size_ as COUNTn_RX encodes it, fixed when the receiver is
    /// claimed: what every arming and the repair write. Zero: not claimed.
    static inline uint16_t rx_code_[8]{};
    static inline uint8_t out_len_[8]{};
    static inline uint8_t out_buf_[8][max_packet]{};
    static inline UsbSetup setup_{};
    // Written by the vector, read by the program (errors() and the rest).
    static inline volatile uint16_t errors_ = 0;
    static inline volatile uint16_t overruns_ = 0;
    static inline volatile uint16_t rx_repairs_ = 0;
    static inline volatile uint16_t rx_dropped_ = 0;
};

/// The claim this driver makes - util/usb's controller contract, checked
/// at the part that carries the block. It is made through a template
/// because a bare `static_assert(UsbController<Usbd<>>)` would
/// INSTANTIATE the controller in every translation unit that includes
/// this header, and on a package that has no USBD (the CH32V203F8's
/// TSSOP20) the first thing it would meet is the refusal above - while a
/// header of this stratum has to compile on every part of the family.
template <bool present>
struct UsbdContract {
    static_assert(!present || UsbController<Usbd<>>,
                  "brio Usbd: this driver no longer realizes util/usb's UsbController");
};

static_assert(sizeof(UsbdContract<device::has_usbd>) > 0);

} // namespace brio
