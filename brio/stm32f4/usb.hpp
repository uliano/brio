/*
 * usb.hpp
 *
 * The STM32F4's USB OTG controller in device mode (RM0383 ch. 22,
 * RM0390 ch. 31, RM0090 ch. 34 and 35), for a program that wants the
 * chip to be a USB device - most often a CDC ACM serial port a host sees
 * as a COM port and the program prints to as to a UART. This is the
 * endpoint controller util/usb/device.hpp's stack runs on: `UsbOtg<core>`,
 * realizing the `UsbController` contract at the packet, with `UsbFs` and
 * `UsbHs` the two cores this family may carry. brio's second realization
 * of that contract, after the RP2040's own controller
 * (docs/design/usb.md).
 *
 *   using Usb = brio::UsbFs;                       // the full-speed core
 *   using Port = brio::UsbCdcAcm<Usb, P>;          // util/usb/cdc.hpp
 *   using Device = brio::UsbDevice<Usb, Descriptors, Port>;
 *   Usb::init(clock);                              // after SysClock::init()
 *   Device::start();                               // the pull-up: the host enumerates
 *   extern "C" void OTG_FS_IRQHandler() { Device::isr(); }
 *
 * (docs/stm32f4/usb.md writes the descriptors out and explains each
 * line.) The clock type must give the PLL's Q output 48 MHz, which init()
 * checks at compile time (the clock paragraph below), and the clock task
 * runs first; the vector is bound by the program, because init() unmasks
 * the core's interrupts at the block and at the NVIC.
 *
 * Who calls what. init() and release() are setup verbs, main context;
 * init() waits at least the 25 ms the chapter asks for after device mode
 * is forced, and each of the core's resets and FIFO flushes for a bounded
 * number of polls, false meaning a step did not answer. take_events() is
 * the interrupt body, reached through the stack's isr() from the
 * program's handler and from nowhere else; the stack and the class call
 * the contract's other verbs from that body and, under the platform's
 * critical section, from the main context. submit_in() masks every
 * interrupt itself - an InterruptGuard across its register writes and its
 * push, for ES0287 2.12.1 below - and deconfigure_endpoints() masks the
 * core's own line at the NVIC, and only it, across the disabling sequences
 * of RM0383 22.17.6, which pop the shared receive FIFO the vector pops too
 * (nothing at all from inside a handler, over which nothing nests).
 * submit_in() copies the caller's packet before it returns (into
 * the FIFO, or into the endpoint's own buffer when the FIFO has no room),
 * so the caller's storage is free again on return. out_data() hands out
 * the driver's own copy of the last packet, valid until the next one on
 * that endpoint.
 *
 * What the block is. A Synopsys DWC2 core with ST's glue: a full-speed
 * PHY on two pins with its DP pull-up, and - the whole of the interface
 * between the core and the CPU - a block of dedicated RAM organized as
 * FIFOs, reached through push and pop registers and never addressed
 * directly. That is the opposite economy from the RP2040's dual-port
 * RAM: there is no buffer to write a packet into, only a word-wide
 * window per FIFO, and the packet's length travels in a transfer-size
 * register beside it.
 *
 *   - One shared receive FIFO for every OUT endpoint. Each packet is
 *     stacked behind the last with a status entry on top of it; the
 *     application pops the status (GRXSTSP: which endpoint, how many
 *     bytes, what kind of entry) and then the bytes. A SETUP packet
 *     arrives as two entries - the eight bytes, then a "setup stage
 *     done" - and the endpoint's own SETUP interrupt follows the second.
 *   - One transmit FIFO per IN endpoint, each a slice of the same RAM
 *     the application maps by hand (a start address and a depth in
 *     32-bit words). This driver states the budget - 320 words on the FS
 *     core, 1024 on the HS one - and refuses a configuration that does
 *     not fit rather than overlapping two FIFOs, which the silicon would
 *     accept in silence.
 *   - A transfer, not a packet, is what an endpoint register describes:
 *     a packet count and a byte count that the core walks down. This
 *     driver uses that on the OUT side and only there - see the next
 *     paragraph - and programs exactly one packet per transfer on every
 *     IN endpoint, which is what the contract above it promises.
 *
 * Why the OUT side counts packets. A device that arms one OUT packet at
 * a time NAKs the host between packets, and a NAK behind a hub's
 * transaction translator costs a whole USB frame (measured on the
 * RP2040, docs/rp2040/usb.md, and the reason its bulk OUT endpoint is
 * double buffered). This core has no double buffer to offer, but it has
 * something better: an OUT transfer may be programmed for several
 * packets at once, and the core accepts them back to back into the
 * shared FIFO with no NAK in between. So `submit_out` counts credits -
 * the contract's one packet each - and the driver programs a transfer
 * of as many packets as the class has armed the moment the endpoint is
 * idle. `out_slots` says how many a class may hold armed, and the
 * receive FIFO is sized to hold exactly that many.
 *
 * One packet reported per pass. The receive FIFO is one queue for every
 * endpoint, so a pass that pops two data packets for the same endpoint
 * could report only one of them (the contract's `out_data` is one packet
 * per endpoint). It therefore pops entries until the first data packet,
 * hands that one over and leaves the rest in the FIFO: RXFLVL is a level
 * - the FIFO is not empty - so the interrupt stands and the next pass
 * takes the next packet. Nothing is lost and nothing is copied twice.
 *
 * The address goes in before the status stage, and it is the one place
 * this core and chapter 9 disagree. The specification says the status of
 * SET_ADDRESS travels at the old address and the new one takes effect
 * after it, which is what util/usb/device.hpp implements and what a
 * controller whose address register bites at once needs; RM0383 22.17.5
 * puts the two steps the other way round, and measured: with the address
 * written after the status stage the host is answered by nobody at it.
 * So this driver takes the address out of the SETUP packet as it passes
 * (`take_address_early`, the only chapter-9 knowledge in the file) and
 * the stack's own set_address, a status stage later, writes the same
 * value again.
 *
 * Releasing an endpoint is the chapter's sequence, not a bare disable
 * (22.17.6). An enabled OUT endpoint is disabled only under the global
 * OUT NAK, which takes effect when the vector-side reader pops its pattern
 * from the receive FIFO: deconfigure_endpoints() sets SGONAK, pops the
 * FIFO itself up to the pattern (a SETUP kept for the vector, the
 * released endpoints' data dropped and counted), then disables each
 * endpoint and waits for EPDISD; without the NAK the endpoint never
 * disables (measured: EPENA stood after 200 000 polls, and the endpoint
 * took nothing again). The global OUT NAK takes effect at the end of the
 * packet under way, so a disconnect releases the endpoints before the
 * pull-up goes down (connect(false)): with it down mid-packet, GONAKEFF
 * never rose (measured). An enabled IN endpoint is disabled by the
 * chapter's transfer-stop form, EPDIS and EPDISD, which waits for no IN
 * token. Every wait is bounded and drains the receive FIFO meanwhile; one
 * that runs out is counted in disable_runouts() and recorded
 * (release_runouts()). A control answer the
 * host stopped waiting for is the same disable on IN endpoint zero, at the
 * next SETUP: its packet would otherwise stand in FIFO 0 and answer the
 * next request (measured: the device descriptor returned for a string
 * descriptor), so serve_out() withdraws it and stale_answers() counts it.
 *
 * The errata that are live in device mode, and both are answered here:
 *  - ES0287 2.12.1 (ES0298 2.16.1, ES0206 2.14.1 and 2.15.1): a write
 *    sequence into a transmit FIFO that is interrupted by an access to
 *    an endpoint register corrupts the next data written; the workaround
 *    asks that the sequence not be interrupted by an access to the core's
 *    registers. `submit_in` holds an InterruptGuard across the register
 *    writes and the push, so the sequence is uninterruptible whichever
 *    context called it - by the vector and, under a preemptive kernel, by an
 *    active object that would reach the core's registers too.
 *  - ES0287 2.12.6 (ES0298 2.16.6, ES0206 2.14.6): DCFG's DAD and PFIVL
 *    read back wrong just after they are written. `address()` answers
 *    from the value this driver wrote and never reads the field.
 * The other four of that section are host-mode.
 *
 * The clock: the core wants 48 MHz +/- 0.25% on its own domain, which on
 * this family is the main PLL's Q output - so `init` static_asserts
 * `Clock::usb_hz == 48 MHz` and a program picks a SYSCLK whose ratio
 * yields it (96 or 168 MHz from a 25 or 8 MHz root; 180 MHz gives 45 and
 * is refused). The AHB must also run above 14.2 MHz (RM0383 22.3.3's
 * caution) and its rate chooses GUSBCFG's turnaround, table 132.
 *
 * What is not here: host mode and the OTG role switch (brio has no host
 * side, by decision - docs/design/usb.md), the ULPI transceiver of the
 * HS core (this driver drives that core's embedded full-speed PHY and
 * nothing else), the internal DMA (the HS core's; the FS core has none),
 * and isochronous endpoints, refused by `configure_endpoint` because the
 * even/odd frame the silicon wants per transfer has no place in a
 * contract drawn at the packet.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <span>

#include "stm32f4xx.h"

#include "stm32f4/device_tables.hpp"

#if defined(USB_OTG_FS_PERIPH_BASE) || defined(USB_OTG_HS_PERIPH_BASE)

#include "stm32f4/clock.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "util/usb/device.hpp"

namespace brio {

/// The rate the core's own domain must run at (RM0383 22.3.2).
inline constexpr uint32_t otg_clock_hz = 48'000'000;

/// The AHB floor of RM0383 22.3.3's caution.
inline constexpr uint32_t otg_min_ahb_hz = 14'200'000;

/// The waits of the disabling sequences (22.17.6), for a run-out's record.
enum class OtgWait : uint8_t {
    none = 0,
    in_nak,        ///< INEPNE after SNAK on an IN endpoint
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

/// GRXSTSP's PKTSTS codes in device mode (22.16.2).
struct OtgPacketStatus {
    static constexpr uint8_t global_out_nak = 0x1;
    static constexpr uint8_t out_data = 0x2;
    static constexpr uint8_t out_done = 0x3;
    static constexpr uint8_t setup_done = 0x4;
    static constexpr uint8_t setup_data = 0x6;
};

/**
 * One OTG core in device mode.
 *
 *   using Usb = brio::UsbFs;                       // UsbOtg<OtgCore::fs>
 *   Usb::init(clock);                              // false: a step did not answer
 *   Device::start();                               // the stack raises the pull-up
 *
 * Everything is static: a chip has one device stack, and the core is
 * the template argument rather than a number because the manuals name
 * these two instances and do not number them.
 */
template <OtgCore core>
struct UsbOtg {
    UsbOtg() = delete;

    static constexpr OtgFacts facts = otg_facts(core);
    static constexpr uint8_t endpoint_count = facts.endpoints;
    static constexpr uint16_t max_packet = usb_full_speed_packet;
    static constexpr IRQn_Type irq_line = otg_irq(core);

    /// How many OUT packets a class may hold armed at once. The core
    /// takes them as ONE transfer of that many packets and NAKs nobody
    /// in between; the receive FIFO below is sized for exactly this.
    static constexpr uint8_t out_slots = 8;

    // ---- the FIFO budget (22.13.1) ------------------------------------------------
    /// The core's whole dedicated RAM, in 32-bit words.
    static constexpr uint16_t fifo_words = facts.fifo_words;
    /// Endpoint zero's transmit FIFO: the register's own minimum, and one
    /// 64-byte packet exactly.
    static constexpr uint16_t ep0_tx_words = 16;
    /// The shared receive FIFO: the ten words 22.13.1 reserves for three
    /// back-to-back SETUP packets, one for the global OUT NAK pattern,
    /// one per OUT endpoint for its transfer-complete entry, and one
    /// packet's worth of data plus its status entry per armed slot.
    static constexpr uint16_t rx_words = static_cast<uint16_t>(
        10u + 1u + endpoint_count + out_slots * (max_packet / 4u + 1u));
    static_assert(rx_words >= 16u, "brio UsbOtg: GRXFSIZ's minimum is 16 words");
    static_assert(rx_words + ep0_tx_words <= fifo_words,
                  "brio UsbOtg: the receive FIFO and endpoint zero's transmit FIFO do not fit "
                  "in this core's dedicated RAM");

    /// The words one IN endpoint's transmit FIFO takes: its packet,
    /// rounded up to words, never below the register's minimum of 16.
    static constexpr uint16_t tx_words_for(uint16_t packet) {
        const uint16_t w = static_cast<uint16_t>((packet + 3u) / 4u);
        return w < 16u ? 16u : w;
    }

    // ---- the register blocks ------------------------------------------------------
    static USB_OTG_GlobalTypeDef& global() {
        return *reinterpret_cast<USB_OTG_GlobalTypeDef*>(static_cast<uintptr_t>(facts.base));
    }
    static USB_OTG_DeviceTypeDef& device() {
        return *reinterpret_cast<USB_OTG_DeviceTypeDef*>(
            static_cast<uintptr_t>(facts.base + USB_OTG_DEVICE_BASE));
    }
    static USB_OTG_INEndpointTypeDef& in_ep(uint8_t n) {
        return *reinterpret_cast<USB_OTG_INEndpointTypeDef*>(
            static_cast<uintptr_t>(facts.base + USB_OTG_IN_ENDPOINT_BASE + 0x20u * n));
    }
    static USB_OTG_OUTEndpointTypeDef& out_ep(uint8_t n) {
        return *reinterpret_cast<USB_OTG_OUTEndpointTypeDef*>(
            static_cast<uintptr_t>(facts.base + USB_OTG_OUT_ENDPOINT_BASE + 0x20u * n));
    }
    /// One FIFO's push/pop window. Writing FIFO n pushes into IN endpoint
    /// n's transmit FIFO; reading ANY of them pops the one shared receive
    /// FIFO, and this driver always reads window zero.
    static volatile uint32_t& fifo(uint8_t n) {
        return *reinterpret_cast<volatile uint32_t*>(
            static_cast<uintptr_t>(facts.base + USB_OTG_FIFO_BASE + 0x1000u * n));
    }
    static volatile uint32_t& pcgcctl() {
        return *reinterpret_cast<volatile uint32_t*>(
            static_cast<uintptr_t>(facts.base + USB_OTG_PCGCCTL_BASE));
    }

    /**
     * The core brought up as a full-speed device: its bus clock opened,
     * the two data pads handed to the PHY, the core soft-reset, the
     * transceiver powered and VBUS either sensed or given away, device
     * mode forced, the FIFO map written, the interrupts unmasked at the
     * block and at the NVIC. The pull-up stays down - the stack raises
     * it with connect(true) when it is ready to answer. A setup verb,
     * main context, after the clock task's init() (the 48 MHz is the
     * PLL's) and with the core's vector bound; it waits at least 25 ms.
     *
     * `sense_vbus` false (the default) frees the VBUS pad, which is what
     * a bus-powered device with no VBUS wire wants and what leaves that
     * pad to another peripheral; the core then takes VBUS as valid at
     * all times, so a cable pulled out looks like a bus that went quiet.
     *
     * False when the core did not answer: a soft reset that never
     * finished, a FIFO flush that stood.
     */
    template <typename Clock>
    static bool init(Clock, bool sense_vbus = false) {
        static_assert(facts.present,
                      "brio UsbOtg: this part has no such OTG core (the device header declares "
                      "no base address for it)");
        static_assert(Clock::usb_hz == otg_clock_hz,
                      "brio UsbOtg: the controller needs 48 MHz exactly on its own domain, and on "
                      "this family that is the main PLL's Q output - pick a SYSCLK whose ratio "
                      "yields it (Clock::usb_hz says what a rate gives; 180 MHz gives 45 MHz and "
                      "is not a USB clock)");
        static_assert(Clock::hz >= otg_min_ahb_hz,
                      "brio UsbOtg: RM0383 22.3.3 - the AHB must run above 14.2 MHz for this "
                      "controller to work");
        constexpr uint8_t trdt = otg_turnaround_for(Clock::hz);
        static_assert(trdt != 0u, "brio UsbOtg: no turnaround value for this AHB rate (table 132)");

        open_gate();
        claim_pads();

        global().GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;   // the line masked while the core is rebuilt

        // The HS core's PHY select must be written before the reset; the
        // FS core's is a read-only one.
        if constexpr (facts.phy_select_writable) {
            global().GUSBCFG |= USB_OTG_GUSBCFG_PHYSEL;
        }
        if (!core_reset()) {
            return false;
        }

        // The transceiver, and what the core is to believe about VBUS.
        // GCCFG's low half is reserved with an UNDEFINED reset value
        // (22.16.2 states the reset value as 0x0000 XXXX), so it is read
        // and put back rather than written.
        global().GCCFG = (global().GCCFG & 0xFFFFu) | otg_gccfg_device(sense_vbus);
        if (!sense_vbus && otg_has_session_override()) {
            global().GOTGCTL |= otg_session_override_bits();
        }

        // Device mode, forced: the ID pin is then ignored and its pad
        // free. 22.16.2 asks for 25 ms before the change takes effect.
        global().GUSBCFG = (global().GUSBCFG & ~(USB_OTG_GUSBCFG_TRDT | USB_OTG_GUSBCFG_FHMOD |
                                                 USB_OTG_GUSBCFG_TOCAL)) |
                           USB_OTG_GUSBCFG_FDMOD |
                           (static_cast<uint32_t>(trdt) << USB_OTG_GUSBCFG_TRDT_Pos);
        spin_at_least(Clock::hz / 40u);   // 25 ms of core cycles

        return device_init();
    }

    /// The core back into reset and its bus clock closed; the pads are
    /// left where init() put them.
    static void release() {
        Nvic::disable(irq_line);
        connect(false);
        global().GINTMSK = 0;
        global().GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
        if constexpr (facts.gate_on_ahb1) {
            Rcc::ahb1_reset(facts.reset_mask);
            Rcc::ahb1_clock(facts.clock_mask, false);
        } else {
            Rcc::ahb2_reset(facts.reset_mask);
            Rcc::ahb2_clock(facts.clock_mask, false);
        }
    }

    // ---- the UsbController contract -----------------------------------------------

    /// The DP pull-up, through the soft-disconnect bit: set, the host
    /// sees no device at all (22.5.2, and table 133's 2.5 us minimum for
    /// the host to notice).
    ///
    /// A DISCONNECT RELEASES THE ENDPOINTS FIRST, with the pull-up still up:
    /// the global OUT NAK an OUT endpoint's disable needs takes effect when
    /// the core writes its pattern into the receive FIFO, at the end of the
    /// packet under way (22.17.6), and with the pull-up down mid-packet that
    /// pattern never came - measured: GONAKEFF never rose, the endpoint stood
    /// with EPENA and EPDIS set and no EPDISD, the receive FIFO empty (letter
    /// r, five runs of ten). So connect(false) runs deconfigure_endpoints()
    /// on the live bus and only then sets SDIS; the stack's own release after
    /// it (stop()) finds nothing enabled.
    static void connect(bool on) {
        if (on) {
            device().DCTL &= ~USB_OTG_DCTL_SDIS;
        } else {
            if (pulled_up()) {
                deconfigure_endpoints();
            }
            device().DCTL |= USB_OTG_DCTL_SDIS;
        }
    }

    /// The device address, effective at once. The stack calls this after
    /// the status stage of SET_ADDRESS, as chapter 9 wants; this core
    /// wants it BEFORE, so `take_address_early` below has already
    /// written the same value and this write changes nothing.
    static void set_address(uint8_t address) {
        device().DCFG = (device().DCFG & ~USB_OTG_DCFG_DAD) |
                        ((static_cast<uint32_t>(address) & 0x7Fu) << USB_OTG_DCFG_DAD_Pos);
        address_ = address;   // ES0287 2.12.6: the field does not read back
    }

    /// One direction of one endpoint claimed. An IN endpoint takes a
    /// slice of the FIFO RAM here, numbered as the endpoint is, and the
    /// claim is REFUSED when the budget is spent - the alternative would
    /// be two FIFOs at one address, which the silicon takes in silence.
    ///
    /// REFUSED TOO while the endpoint still stands enabled: a disable that
    /// ran its bound out (disable_runouts()) leaves EPENA set, which no
    /// store of the application clears, and an OUT endpoint claimed over it
    /// would take the class's credits while rearm_out() could never program
    /// them. The refusal fails the class's configure(), the stack stalls the
    /// SET_CONFIGURATION and the port stays closed - what the class and the
    /// host can see. The way back is the core's reset: release() and init()
    /// at the program's next attach.
    static bool configure_endpoint(uint8_t address, UsbEndpointType type, uint16_t max) {
        const uint8_t n = usb_ep_number(address);
        const bool in = usb_ep_is_in(address);
        if (n == 0u || n >= endpoint_count || max == 0u || max > max_packet ||
            type == UsbEndpointType::control || type == UsbEndpointType::isochronous) {
            return false;
        }
        const uint32_t standing = in ? in_ep(n).DIEPCTL : out_ep(n).DOEPCTL;
        if ((standing & USB_OTG_DIEPCTL_EPENA) != 0u) {
            return false;   // never disabled: a run-out of the last release
        }
        const uint32_t kind = static_cast<uint32_t>(type) << USB_OTG_DIEPCTL_EPTYP_Pos;
        if (in) {
            const uint16_t words = tx_words_for(max);
            if (static_cast<uint32_t>(next_fifo_) + words > fifo_words) {
                return false;
            }
            global().DIEPTXF[n - 1u] = (static_cast<uint32_t>(words) << 16) | next_fifo_;
            next_fifo_ = static_cast<uint16_t>(next_fifo_ + words);
            (void)flush_tx(n);
            in_ep(n).DIEPCTL = static_cast<uint32_t>(max) | kind |
                               (static_cast<uint32_t>(n) << USB_OTG_DIEPCTL_TXFNUM_Pos) |
                               USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_SD0PID_SEVNFRM |
                               USB_OTG_DIEPCTL_SNAK;
            device().DAINTMSK |= 1UL << n;
            in_mps_[n] = max;
            in_pending_[n] = 0;
            in_active_[n] = true;
        } else {
            out_ep(n).DOEPCTL = static_cast<uint32_t>(max) | kind | USB_OTG_DOEPCTL_USBAEP |
                                USB_OTG_DOEPCTL_SD0PID_SEVNFRM | USB_OTG_DOEPCTL_SNAK;
            device().DAINTMSK |= 1UL << (16u + n);
            out_mps_[n] = max;
            out_credits_[n] = 0;
            out_armed_[n] = 0;
            out_length_[n] = 0;
            out_active_[n] = true;
        }
        return true;
    }

    /// Every endpoint but zero released, and the FIFO map back to what
    /// init() left: the receive FIFO and endpoint zero's, nothing else.
    /// The enabled ones are disabled by RM0383 22.17.6's sequences (the
    /// file header): each IN endpoint by EPDIS and EPDISD, every OUT
    /// endpoint under the global OUT NAK. The core's line is masked at
    /// the NVIC throughout (a no-op inside the vector): the OUT sequence
    /// pops the shared receive FIFO the vector pops. Each wait is bounded by
    /// flag_spins polls; one that runs out is counted in disable_runouts().
    /// A transaction on the wire ends each wait (a packet, at most some
    /// 50 us), so the masked span is that and the register accesses.
    static void deconfigure_endpoints() {
        LineMask mask;
        // The core's clocks back first: with HCLK gated or the PHY clock
        // stopped (gate_clocks(), legal while the bus is suspended) only the
        // register interface runs (RM0383 22.8), so no NAK, no NAK pattern and
        // no disable would ever be confirmed and every wait would run out. A
        // stop() or a bus reset that finds them gated ungates them, as the
        // application does at a resume (PCGCCTL's GATEHCLK and STPPCLK).
        if ((pcgcctl() & (USB_OTG_PCGCCTL_STOPCLK | USB_OTG_PCGCCTL_GATECLK)) != 0u) {
            pcgcctl() = 0;
        }
        // A release with something to disable starts a fresh run-out list
        // (release_runouts()); one that finds every endpoint idle keeps the
        // last, as stop() does after connect(false) has released them.
        bool enabled = false;
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            enabled = enabled || ((in_ep(n).DIEPCTL | out_ep(n).DOEPCTL) & USB_OTG_DIEPCTL_EPENA) != 0u;
        }
        if (enabled) {
            release_runout_count_ = 0;
        }
        // The endpoints marked inactive FIRST, each under the guard
        // submit_in() and submit_out() test it under: a producer that
        // preempts the release from a higher-priority active object finds
        // them inactive and is refused, never enabling an endpoint the
        // sequence below has just disabled.
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            InterruptGuard guard;
            in_active_[n] = false;
            out_active_[n] = false;
        }
        // With the pull-up down or the bus in reset the chapter's transfer-
        // stop sequence for the OUT side flushes the receive FIFO first;
        // on a live bus (a SET_CONFIGURATION, a disconnect's release before
        // SDIS) what is in it is drained by the waits.
        const bool stopping = !pulled_up() || resetting_;
        resetting_ = false;
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            disable_in(n);
        }
        release_out_endpoints(stopping);
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            device().DAINTMSK &= ~((1UL << n) | (1UL << (16u + n)));
            device().DIEPEMPMSK &= ~(1UL << n);
            in_pending_[n] = 0;
            out_credits_[n] = 0;
            out_armed_[n] = 0;
            out_length_[n] = 0;
        }
        next_fifo_ = static_cast<uint16_t>(rx_words + ep0_tx_words);
        (void)flush_tx(flush_all_fifos);
    }

    /// The halt of one direction. Endpoint zero's is cleared by the
    /// silicon when the next SETUP token arrives, as chapter 9 wants -
    /// so the setup reception is re-armed here, the stall having
    /// disabled the endpoint.
    ///
    /// On a data endpoint the halt is the STALL bit over a transfer left
    /// programmed, and the release drops it with the toggle at DATA0: a
    /// packet in the transmit FIFO, or the packets an OUT transfer still has
    /// room for, go on from there. 22.17.6's stalling sequences disable the
    /// endpoint too (EPDIS beside STALL), after which the FIFO is flushed and
    /// the packet with it; here the packet is what must last, so the IN
    /// endpoint is put in NAK instead (quiet_in()), under which the core
    /// stops transmitting "even if there are data available in the TxFIFO"
    /// (22.16.4, NAKSTS) while STALL, which takes priority over NAK, answers
    /// the tokens. The OUT endpoint needs no NAK of its own: what came lies
    /// in the receive FIFO and the credits are kept here. EPENA and EPDIS are
    /// written zero, which leaves them (read/set bits), so a transfer that
    /// ends meanwhile is not enabled again over an empty count.
    static void stall(uint8_t address, bool on) {
        const uint8_t n = usb_ep_number(address);
        if (n >= endpoint_count) {
            return;
        }
        if (usb_ep_is_in(address)) {
            if (n != 0u) {
                (void)quiet_in(n);   // a NAK not confirmed: STALL takes priority over it all the same
            }
            const uint32_t was = in_ep(n).DIEPCTL;
            const uint32_t plain = was & ~(USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_EPDIS);
            if (on) {
                in_ep(n).DIEPCTL = plain | USB_OTG_DIEPCTL_STALL;
                stalls_ = stalls_ + 1u;
            } else {
                // Cleared with the data toggle back to DATA0, which is what
                // CLEAR_FEATURE(ENDPOINT_HALT) promises the host - with or
                // without a halt before it - and the NAK lifted over a
                // transfer that still has its packet.
                const bool armed = n != 0u && (was & USB_OTG_DIEPCTL_EPENA) != 0u;
                in_ep(n).DIEPCTL = (plain & ~USB_OTG_DIEPCTL_STALL) |
                                   (n != 0u ? USB_OTG_DIEPCTL_SD0PID_SEVNFRM : 0u) |
                                   (armed ? USB_OTG_DIEPCTL_CNAK : 0u);
            }
        } else {
            const uint32_t plain = out_ep(n).DOEPCTL & ~(USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_EPDIS);
            if (on) {
                out_ep(n).DOEPCTL = plain | USB_OTG_DOEPCTL_STALL;
                stalls_ = stalls_ + 1u;
            } else {
                out_ep(n).DOEPCTL = (plain & ~USB_OTG_DOEPCTL_STALL) |
                                    (n != 0u ? USB_OTG_DOEPCTL_SD0PID_SEVNFRM : 0u);
            }
        }
        if (n == 0u && on) {
            arm_setup();
        }
    }

    static bool stalled(uint8_t address) {
        const uint8_t n = usb_ep_number(address);
        if (n >= endpoint_count) {
            return false;
        }
        return usb_ep_is_in(address)
                   ? (in_ep(n).DIEPCTL & USB_OTG_DIEPCTL_STALL) != 0u
                   : (out_ep(n).DOEPCTL & USB_OTG_DOEPCTL_STALL) != 0u;
    }

    /// ONE packet offered on an IN endpoint: the transfer programmed for
    /// exactly one packet, the endpoint enabled, and the bytes pushed
    /// into its own FIFO. When the FIFO has no room the bytes are held
    /// here and pushed by the empty-level interrupt instead - which is
    /// why the contract's "copied before this returns" holds either way.
    ///
    /// The whole sequence runs with interrupts masked: ES0287 2.12.1
    /// corrupts a FIFO write that an access to the core's registers
    /// interrupts, from the vector or from an active object a preemptive
    /// kernel lets in. Called inside the CDC class's own guard
    /// (util/usb/cdc.hpp), the PRIMASK save and restore are a few
    /// instructions of that section.
    static bool submit_in(uint8_t number, std::span<const uint8_t> data) {
        if (number >= endpoint_count || data.size() > in_mps_[number]) {
            return false;
        }
        InterruptGuard guard;
        // Tested under the guard: a release that marked the endpoint
        // inactive is never overtaken between the test and the arming.
        if (number != 0u && !in_active_[number]) {
            return false;
        }
        const uint32_t size = static_cast<uint32_t>(data.size());
        in_ep(number).DIEPTSIZ = (1UL << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | size;
        in_ep(number).DIEPCTL |= USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK;
        if (size == 0u) {
            return true;   // a zero-length packet needs no FIFO write at all
        }
        const uint32_t words = (size + 3u) / 4u;
        if ((in_ep(number).DTXFSTS & USB_OTG_DTXFSTS_INEPTFSAV) >= words) {
            push(number, data.data(), size);
        } else {
            memcpy(in_buf_[number], data.data(), size);
            in_pending_[number] = static_cast<uint16_t>(size);
            device().DIEPEMPMSK |= 1UL << number;
            fifo_waits_ = fifo_waits_ + 1u;
        }
        return true;
    }

    /// ONE packet's reception armed. The credit is what the transfer the
    /// core walks is built from: the endpoint is programmed for as many
    /// packets as stand armed the moment it is idle, so a run of them
    /// crosses with no NAK in between (the file header).
    static bool submit_out(uint8_t number, uint16_t max) {
        if (number >= endpoint_count || max > max_packet ||
            (number != 0u && !out_active_[number])) {
            return false;
        }
        if (number == 0u) {
            // Endpoint zero's transfer-size register has one packet-count
            // bit and a seven-bit byte count, so one packet is all it can
            // ever be - and STUPCNT is re-stated so a SETUP token is
            // still answered while a data stage is armed.
            out_ep(0).DOEPTSIZ = (3UL << USB_OTG_DOEPTSIZ_STUPCNT_Pos) |
                                 (1UL << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | max;
            out_ep(0).DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
            return true;
        }
        // The test of the endpoint's state and the credit taken under one
        // guard, as submit_in() tests it: a release that marked the endpoint
        // inactive (deconfigure_endpoints()) is never overtaken in between.
        InterruptGuard guard;
        if (!out_active_[number] || out_credits_[number] >= out_slots) {
            return false;
        }
        out_credits_[number] = static_cast<uint8_t>(out_credits_[number] + 1u);
        rearm_out(number);
        return true;
    }

    /// The last packet that came on the endpoint - copied out of the
    /// shared FIFO when it was popped, so it stands until the next one.
    static std::span<const uint8_t> out_data(uint8_t number) {
        if (number >= endpoint_count) {
            return {};
        }
        return {out_buf_[number], out_length_[number]};
    }

    /// Bytes of a received packet copied on: out_data() lies in the
    /// driver's own buffer, in SRAM, which memcpy reads at any alignment.
    static void copy_out_data(uint8_t* to, const uint8_t* from, size_t n) { memcpy(to, from, n); }

    /// The last SETUP's eight bytes, as the vector popped them: the stack
    /// reads it in the vector. Read from the program it is two words a
    /// SETUP arriving between them can take from two requests.
    static UsbSetup setup() {
        return UsbSetup{.request_type = static_cast<uint8_t>(setup_words_[0]),
                        .request = static_cast<uint8_t>(setup_words_[0] >> 8),
                        .value = static_cast<uint16_t>(setup_words_[0] >> 16),
                        .index = static_cast<uint16_t>(setup_words_[1]),
                        .length = static_cast<uint16_t>(setup_words_[1] >> 16)};
    }

    /// THE ISR BODY the controller's vector reaches through the stack:
    /// GINTSTS read once, the bus events acknowledged, the receive FIFO
    /// drained to its first data packet, and the endpoint interrupts
    /// scanned through DAINT.
    [[gnu::always_inline]] static UsbEvents take_events() {
        UsbEvents ev{};
        const uint32_t sts = global().GINTSTS & global().GINTMSK;
        if ((sts & USB_OTG_GINTSTS_USBRST) != 0u) {
            global().GINTSTS = USB_OTG_GINTSTS_USBRST;
            on_bus_reset();
            ev.reset = true;
        }
        if ((sts & USB_OTG_GINTSTS_ENUMDNE) != 0u) {
            global().GINTSTS = USB_OTG_GINTSTS_ENUMDNE;
            on_enumeration_done();
        }
        if ((sts & USB_OTG_GINTSTS_ESUSP) != 0u) {
            global().GINTSTS = USB_OTG_GINTSTS_ESUSP;
            early_suspends_ = early_suspends_ + 1u;
        }
        if ((sts & USB_OTG_GINTSTS_USBSUSP) != 0u) {
            global().GINTSTS = USB_OTG_GINTSTS_USBSUSP;
            ev.suspend = true;
        }
        if ((sts & USB_OTG_GINTSTS_WKUINT) != 0u) {
            global().GINTSTS = USB_OTG_GINTSTS_WKUINT;
            ev.resume = true;
        }
        if ((sts & USB_OTG_GINTSTS_SRQINT) != 0u) {
            global().GINTSTS = USB_OTG_GINTSTS_SRQINT;
            sessions_ = sessions_ + 1u;
        }
        if ((sts & USB_OTG_GINTSTS_OTGINT) != 0u) {
            global().GOTGINT = global().GOTGINT;   // rc_w1, every flag at once
            otg_events_ = otg_events_ + 1u;
        }
        if ((sts & USB_OTG_GINTSTS_MMIS) != 0u) {
            global().GINTSTS = USB_OTG_GINTSTS_MMIS;
            mode_mismatches_ = mode_mismatches_ + 1u;
        }
        if (ep0_out_held_) {
            // Endpoint zero's packet a release popped (take_entry()): this
            // pass's one packet on the endpoint; RXFLVL, a level, brings
            // what stands behind it on the next.
            ep0_out_held_ = false;
            ev.out_done |= 1u;
        } else if ((global().GINTSTS & USB_OTG_GINTSTS_RXFLVL) != 0u) {
            drain_receive_fifo(ev);
        }
        if ((global().GINTSTS & (USB_OTG_GINTSTS_IEPINT | USB_OTG_GINTSTS_OEPINT)) != 0u) {
            serve_endpoints(ev);
        }
        return ev;
    }

    // ---- readbacks -----------------------------------------------------------------
    /// The address this driver last wrote - never the field, which does
    /// not read back (ES0287 2.12.6).
    static uint8_t address() { return address_; }
    static bool pulled_up() { return (device().DCTL & USB_OTG_DCTL_SDIS) == 0u; }
    static bool suspended() { return (device().DSTS & USB_OTG_DSTS_SUSPSTS) != 0u; }
    /// The core's erratic-error flag: what turns an early suspend into a
    /// condition only a soft disconnect recovers from (22.16.4).
    static bool erratic_error() { return (device().DSTS & USB_OTG_DSTS_EERR) != 0u; }
    /// DSTS.ENUMSPD, 3 for the full speed this core comes up at.
    static uint8_t enumerated_speed() {
        return static_cast<uint8_t>((device().DSTS & USB_OTG_DSTS_ENUMSPD) >>
                                    USB_OTG_DSTS_ENUMSPD_Pos);
    }
    /// The frame number of the last start-of-frame the host sent - one a
    /// millisecond while the bus is awake.
    static uint16_t frame() {
        return static_cast<uint16_t>((device().DSTS & USB_OTG_DSTS_FNSOF) >>
                                     USB_OTG_DSTS_FNSOF_Pos);
    }
    /// Whether the core believes a B-session is valid - which with the
    /// VBUS pad given away is a forced yes, not a measurement.
    static bool session_valid() {
        return otg_session_valid_bit() != 0u &&
               (global().GOTGCTL & otg_session_valid_bit()) != 0u;
    }
    /// GINTSTS.CMOD: 0 in device mode, and a mode mismatch is what an
    /// access to the other mode's registers would raise.
    static bool in_device_mode() { return (global().GINTSTS & USB_OTG_GINTSTS_CMOD) == 0u; }
    /// The core's product identifier, a plain readback that proves the
    /// block is clocked and out of reset.
    static uint32_t core_id() { return global().CID; }
    /// How much of the FIFO RAM is spoken for: the receive FIFO,
    /// endpoint zero's and every claim configure_endpoint has served.
    static uint16_t fifo_words_used() { return next_fifo_; }
    static uint32_t rx_entries() { return rx_entries_; }
    static uint32_t fifo_waits() { return fifo_waits_; }
    static uint32_t stalls() { return stalls_; }
    static uint32_t timeouts() { return timeouts_; }
    static uint32_t setup_overruns() { return setup_overruns_; }
    static uint32_t early_suspends() { return early_suspends_; }
    static uint32_t mode_mismatches() { return mode_mismatches_; }
    static uint32_t sessions() { return sessions_; }
    static uint32_t otg_events() { return otg_events_; }
    /// How many times the core has reported the end of a bus reset -
    /// once per enumeration the host drives.
    static uint32_t enumerations() { return enumerations_; }
    /// Waits of 22.17.6's disabling sequences that ran their bound out (a
    /// NAK, the global OUT NAK or an endpoint's disable the core never
    /// confirmed): zero on a core that answers.
    static uint32_t disable_runouts() { return disable_runouts_; }
    /// The core's state at the last such run-out (OtgRunOut), for a program
    /// that prints it; all zero while none has happened. A snapshot, read
    /// from the main context once the release is over.
    static OtgRunOut last_runout() { return last_runout_; }
    /// Every run-out of the last release that had an endpoint to disable, in
    /// the order they came (eight at most; one release has seven waits at
    /// most on this core's four endpoints, the receive FIFO's flush among
    /// them).
    static std::span<const OtgRunOut> release_runouts() {
        return {release_runouts_, release_runout_count_};
    }
    /// OUT packets of released endpoints popped and dropped while their
    /// endpoints were being disabled.
    static uint32_t released_packets() { return released_packets_; }
    /// Control answers the host stopped waiting for, withdrawn from IN
    /// endpoint zero at the next SETUP (the file header).
    static uint32_t stale_answers() { return stale_answers_; }
    /// IN tokens the host sent to a data endpoint whose transmit FIFO was
    /// empty (ITTXFE, seen at the endpoint's next completion): the times
    /// the host asked before the next packet was there, what an IN rate
    /// below the bus's is made of. One flag a completion, so several such
    /// tokens between two completions count once.
    static uint32_t in_empty_tokens() { return in_empty_tokens_; }
    /// How many packets an OUT endpoint's current transfer still holds
    /// room for - the credit the host may spend before the next NAK.
    static uint8_t out_armed(uint8_t number) {
        return number < endpoint_count ? out_armed_[number] : 0u;
    }

    // ---- the low-power bits of 22.8 -------------------------------------------------
    /// The PHY clock stopped and HCLK gated inside the core: legal only
    /// while the bus is suspended or no session is valid, and undone by
    /// the resume the core detects on its own.
    static void gate_clocks(bool on) {
        pcgcctl() = on ? (USB_OTG_PCGCCTL_STOPCLK | USB_OTG_PCGCCTL_GATECLK) : 0u;
    }
    static bool phy_suspended() { return (pcgcctl() & USB_OTG_PCGCCTL_PHYSUSP) != 0u; }
    /// Remote wake-up signalling, raised here and lowered by the caller
    /// 1 to 15 ms later (22.5.2); the host is not told the device may do
    /// this unless the configuration descriptor says so.
    static void remote_wakeup(bool on) {
        if (on) {
            device().DCTL |= USB_OTG_DCTL_RWUSIG;
        } else {
            device().DCTL &= ~USB_OTG_DCTL_RWUSIG;
        }
    }

private:
    /// GRSTCTL.TXFNUM's "every transmit FIFO" code (22.16.2).
    static constexpr uint8_t flush_all_fifos = 0x10;

    /// The core's own interrupt line masked at the NVIC for a scope and put
    /// back as it was found (Nvic::disable()'s barriers keep the vector from
    /// starting after the store): deconfigure_endpoints()'s, from stop() in
    /// the main context, which keeps the vector out of the disabling
    /// sequences while every other interrupt runs. In any handler (IPSR not
    /// zero) it does nothing at all: no interrupt nests over another in brio
    /// (docs/design/kernel.md section 1), so the core's vector cannot start
    /// there. Under a preemptive kernel an active object can preempt
    /// stop(): the release marks every endpoint inactive first, under the
    /// guard submit_in() and submit_out() test it under, so such a producer
    /// is refused and reaches no endpoint register while the sequence runs.
    struct LineMask {
        bool was;
        LineMask() : was(__get_IPSR() == 0u && Nvic::enabled(irq_line)) {
            if (was) {
                Nvic::disable(irq_line);
            }
        }
        ~LineMask() {
            if (was) {
                Nvic::enable(irq_line);
            }
        }
        LineMask(const LineMask&) = delete;
        LineMask& operator=(const LineMask&) = delete;
    };
    /// A bounded spin on a core flag: at the slowest legal AHB rate the
    /// longest of these (a FIFO flush, eight clocks) is microseconds, so
    /// this bound is a hardware fault and not a slow answer.
    static constexpr uint32_t flag_spins = 200'000u;
    /// Every write-one-to-clear flag of an IN and of an OUT endpoint,
    /// named one by one rather than as a span of bits: the reserved
    /// positions between them are to be left at their reset value.
    static constexpr uint32_t in_endpoint_flags =
        USB_OTG_DIEPINT_XFRC | USB_OTG_DIEPINT_EPDISD | USB_OTG_DIEPINT_AHBERR |
        USB_OTG_DIEPINT_TOC | USB_OTG_DIEPINT_ITTXFE | USB_OTG_DIEPINT_INEPNM |
        USB_OTG_DIEPINT_INEPNE | USB_OTG_DIEPINT_TXFIFOUDRN | USB_OTG_DIEPINT_BNA |
        USB_OTG_DIEPINT_BERR | USB_OTG_DIEPINT_NAK;
    static constexpr uint32_t out_endpoint_flags =
        USB_OTG_DOEPINT_XFRC | USB_OTG_DOEPINT_EPDISD | USB_OTG_DOEPINT_AHBERR |
        USB_OTG_DOEPINT_STUP | USB_OTG_DOEPINT_OTEPDIS | USB_OTG_DOEPINT_OTEPSPR |
        USB_OTG_DOEPINT_B2BSTUP | USB_OTG_DOEPINT_OUTPKTERR | USB_OTG_DOEPINT_NAK;

    static void open_gate() {
        if constexpr (facts.gate_on_ahb1) {
            Rcc::ahb1_clock(facts.clock_mask, true);
            // The embedded full-speed PHY is not the ULPI one: its clock
            // stays closed, and a gate left open there is current spent
            // on a transceiver nothing drives.
            Rcc::ahb1_clock(facts.ulpi_clock_mask, false);
        } else {
            Rcc::ahb2_clock(facts.clock_mask, true);
        }
    }

    static void claim_pads() {
        constexpr PinConfig pads{.pull = PinPull::none, .open_drain = false,
                                 .speed = PinSpeed::very_high};
        Pin<facts.dm_port, facts.dm_pin>::function(
            static_cast<PinFunction>(facts.pad_function), pads);
        Pin<facts.dp_port, facts.dp_pin>::function(
            static_cast<PinFunction>(facts.pad_function), pads);
    }

    static bool wait_ahb_idle() {
        for (uint32_t spins = 0; spins < flag_spins; ++spins) {
            if ((global().GRSTCTL & USB_OTG_GRSTCTL_AHBIDL) != 0u) {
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
        global().GRSTCTL |= USB_OTG_GRSTCTL_CSRST;
        for (uint32_t spins = 0; spins < flag_spins; ++spins) {
            if ((global().GRSTCTL & USB_OTG_GRSTCTL_CSRST) == 0u) {
                return wait_ahb_idle();
            }
        }
        return false;
    }

    static bool flush_tx(uint8_t fifo_number) {
        if (!wait_ahb_idle()) {
            return false;
        }
        global().GRSTCTL = (static_cast<uint32_t>(fifo_number) << USB_OTG_GRSTCTL_TXFNUM_Pos) |
                           USB_OTG_GRSTCTL_TXFFLSH;
        for (uint32_t spins = 0; spins < flag_spins; ++spins) {
            if ((global().GRSTCTL & USB_OTG_GRSTCTL_TXFFLSH) == 0u) {
                return true;
            }
        }
        return false;
    }

    static bool flush_rx() {
        if (!wait_ahb_idle()) {
            return false;
        }
        global().GRSTCTL = USB_OTG_GRSTCTL_RXFFLSH;
        for (uint32_t spins = 0; spins < flag_spins; ++spins) {
            if ((global().GRSTCTL & USB_OTG_GRSTCTL_RXFFLSH) == 0u) {
                return true;
            }
        }
        return false;
    }

    /// At least `cycles` core cycles with no timebase of any kind: the
    /// body is eight NOPs, so one iteration is at least eight cycles and
    /// the count is a floor. Used once, for the 25 ms the chapter asks
    /// for after the mode is forced.
    static void spin_at_least(uint32_t cycles) {
        for (uint32_t i = cycles / 8u + 1u; i != 0u; --i) {
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
        }
    }

    /// Everything below the mode: the speed, the FIFO map, the endpoint
    /// registers at rest, the interrupts.
    static bool device_init() {
        // The PHY clock started, whatever a previous program's power
        // saving left in it (22.16.5), and the transmit FIFO map wiped:
        // every DIEPTXFx comes out of reset pointing at a slice of the
        // RAM this driver's own map does not use, and a stale entry is a
        // second FIFO at an address the receive one already owns.
        pcgcctl() = 0;
        for (uint8_t f = 0; f < 15u; ++f) {
            global().DIEPTXF[f] = 0;
        }
        device().DCFG = 3u;   // full speed, address 0, no non-zero-length status handshake
        device().DCTL |= USB_OTG_DCTL_SDIS;
        address_ = 0;

        if (!flush_tx(flush_all_fifos) || !flush_rx()) {
            return false;
        }
        for (uint8_t n = 0; n < endpoint_count; ++n) {
            in_ep(n).DIEPCTL = 0;
            in_ep(n).DIEPTSIZ = 0;
            in_ep(n).DIEPINT = in_endpoint_flags;
            out_ep(n).DOEPCTL = 0;
            out_ep(n).DOEPTSIZ = 0;
            out_ep(n).DOEPINT = out_endpoint_flags;
            in_active_[n] = false;
            out_active_[n] = false;
            in_pending_[n] = 0;
            out_credits_[n] = 0;
            out_armed_[n] = 0;
            out_length_[n] = 0;
        }
        in_mps_[0] = max_packet;
        out_mps_[0] = max_packet;
        device().DIEPMSK = 0;
        device().DOEPMSK = 0;
        device().DAINTMSK = 0;
        device().DIEPEMPMSK = 0;

        global().GRXFSIZ = rx_words;
        global().DIEPTXF0_HNPTXFSIZ = (static_cast<uint32_t>(ep0_tx_words) << 16) | rx_words;
        next_fifo_ = static_cast<uint16_t>(rx_words + ep0_tx_words);

        global().GINTSTS = 0xBFFF'FFFFu;   // every write-one flag, the reserved one left alone
        global().GINTMSK = USB_OTG_GINTMSK_USBRST | USB_OTG_GINTMSK_ENUMDNEM |
                           USB_OTG_GINTMSK_ESUSPM | USB_OTG_GINTMSK_USBSUSPM |
                           USB_OTG_GINTMSK_WUIM | USB_OTG_GINTMSK_RXFLVLM |
                           USB_OTG_GINTMSK_IEPINT | USB_OTG_GINTMSK_OEPINT |
                           USB_OTG_GINTMSK_SRQIM | USB_OTG_GINTMSK_OTGINT |
                           USB_OTG_GINTMSK_MMISM;
        // TXFELVL: the empty-level interrupt means COMPLETELY empty, so a
        // whole packet is known to fit when it fires.
        global().GAHBCFG = USB_OTG_GAHBCFG_TXFELVL | USB_OTG_GAHBCFG_GINT;
        Nvic::enable(irq_line);
        return true;
    }

    /// The reset the host drives, answered as 22.17.5's "endpoint
    /// initialization on USB reset" asks: every OUT endpoint NAKing, the
    /// two endpoint-zero interrupts unmasked, the transmit FIFOs flushed
    /// and the setup reception armed. The stack's own on_reset follows
    /// with deconfigure_endpoints() and address zero.
    static void on_bus_reset() {
        resetting_ = true;   // the stack's on_reset releases the endpoints next, in this pass
        device().DCTL &= ~USB_OTG_DCTL_RWUSIG;
        (void)flush_tx(flush_all_fifos);
        for (uint8_t n = 0; n < endpoint_count; ++n) {
            in_ep(n).DIEPINT = in_endpoint_flags;
            out_ep(n).DOEPINT = out_endpoint_flags;
            if (n != 0u) {
                out_ep(n).DOEPCTL |= USB_OTG_DOEPCTL_SNAK;
            }
            in_pending_[n] = 0;
            out_credits_[n] = 0;
            out_armed_[n] = 0;
            out_length_[n] = 0;
        }
        device().DIEPEMPMSK = 0;
        device().DAINTMSK = (1UL << 0) | (1UL << 16);
        device().DOEPMSK = USB_OTG_DOEPMSK_STUPM | USB_OTG_DOEPMSK_XFRCM |
                           USB_OTG_DOEPMSK_OTEPDM | USB_OTG_DOEPMSK_EPDM;
        device().DIEPMSK = USB_OTG_DIEPMSK_XFRCM | USB_OTG_DIEPMSK_TOM | USB_OTG_DIEPMSK_EPDM;
        device().DCFG &= ~USB_OTG_DCFG_DAD;
        address_ = 0;
        arm_setup();
    }

    /// The end of the reset: the speed is known and endpoint zero takes
    /// its maximum packet size (22.17.5, "on enumeration completion").
    static void on_enumeration_done() {
        in_ep(0).DIEPCTL &= ~USB_OTG_DIEPCTL_MPSIZ;   // code 0 = 64 bytes
        in_mps_[0] = max_packet;
        out_mps_[0] = max_packet;
        arm_setup();
        enumerations_ = enumerations_ + 1u;
    }

    /**
     * THE ONE PLACE THIS DRIVER READS A SETUP PACKET, and the reason is
     * the silicon's. RM0383 22.17.5, "endpoint initialization on
     * SetAddress command", puts the two steps in this order: program
     * DCFG with the address, THEN send the status IN. Chapter 9 of the
     * specification puts them the other way round - the status travels
     * at the OLD address - and that is the order util/usb/device.hpp
     * implements, because it is what a controller whose address register
     * takes effect at once needs.
     *
     * MEASURED HERE: with the address written only after the status
     * stage, the host takes the status, sends its next request at the
     * new address, and is answered by nobody - seven bus resets and
     * "device descriptor read/8, error -32" from the kernel, every time.
     * With DCFG written the moment the SETUP packet is popped, the same
     * host enumerates the device in some six hundred milliseconds.
     *
     * So the driver takes the address out of the packet as it passes -
     * a standard OUT request to the device, code 5 - and writes it at
     * once. The stack's own set_address, one status stage later, writes
     * the same value into the same field, which changes nothing.
     */
    static void take_address_early() {
        // bmRequestType (host-to-device, standard, to the device) in the
        // low byte, bRequest in the next; wValue is the address.
        if ((setup_words_[0] & 0xFFFFu) != 0x0500u) {
            return;
        }
        const uint16_t wanted = static_cast<uint16_t>(setup_words_[0] >> 16);
        if (wanted <= 127u) {
            set_address(static_cast<uint8_t>(wanted));
        }
    }

    /// Endpoint zero armed for up to three back-to-back SETUP packets.
    /// The endpoint need not be ENABLED for this: with STUPCNT non-zero
    /// the core takes SETUP packets whatever the NAK and enable bits say
    /// (22.17.6).
    static void arm_setup() {
        out_ep(0).DOEPTSIZ = (3UL << USB_OTG_DOEPTSIZ_STUPCNT_Pos) |
                             (1UL << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | 24u;
    }

    /// The transfer an idle OUT endpoint is given: as many packets as
    /// stand armed. Nothing to do while one is running - the core is
    /// already taking packets, and the transfer-size register may not be
    /// touched while EPENA stands.
    static void rearm_out(uint8_t n) {
        if (n == 0u || out_credits_[n] == 0u ||
            (out_ep(n).DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0u) {
            return;
        }
        const uint32_t packets = out_credits_[n];
        out_ep(n).DOEPTSIZ = (packets << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | (packets * out_mps_[n]);
        out_ep(n).DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
        out_armed_[n] = static_cast<uint8_t>(packets);
    }

    /// An enabled IN endpoint put in NAK, the packet left in its FIFO, and
    /// the core's word waited for that it sends nothing more (22.17.6: it may
    /// still transmit between SNAK and the INEPNE flag). A transfer that ends
    /// instead clears EPENA, which ends the wait; the bound is flag_spins.
    /// Inside isr() at a halt or its release, and at a stale answer's
    /// withdrawal (withdraw_answer()). False when the bound ran
    /// out; true at once for an endpoint not enabled or already NAKing.
    static bool quiet_in(uint8_t n, bool drain = false) {
        volatile uint32_t& ctl = in_ep(n).DIEPCTL;
        const uint32_t was = ctl;
        if ((was & USB_OTG_DIEPCTL_EPENA) == 0u || (was & USB_OTG_DIEPCTL_NAKSTS) != 0u) {
            return true;
        }
        in_ep(n).DIEPINT = USB_OTG_DIEPINT_INEPNE;   // one left by an earlier NAK is not this one's answer
        ctl = (was & ~(USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_EPDIS)) | USB_OTG_DIEPCTL_SNAK;
        return wait_for([n, &ctl] {
            return (in_ep(n).DIEPINT & USB_OTG_DIEPINT_INEPNE) != 0u || (ctl & USB_OTG_DIEPCTL_EPENA) == 0u;
        }, drain);
    }

    /// Until `done()`, flag_spins polls at most; false when it never came.
    /// With `drain` - a release of the endpoints, the core's line masked by
    /// the caller - every turn that finds the receive FIFO not empty pops
    /// its top entry (take_entry()): whatever the core waits to have taken
    /// before it confirms a NAK or a disable is taken, a packet that landed
    /// after SGONAK and before GONAKEFF (22.17.6 says the core may write one)
    /// among them, and none waits behind the wait.
    template <typename Done>
    static bool wait_for(Done done, bool drain) {
        for (uint32_t spins = 0; spins < flag_spins; ++spins) {
            if (done()) {
                return true;
            }
            if (drain && (global().GINTSTS & USB_OTG_GINTSTS_RXFLVL) != 0u) {
                take_entry(global().GRXSTSP);
            }
        }
        return done();
    }

    /// A wait of a disabling sequence that ran its bound out: counted, and
    /// the core's state at that moment kept for last_runout() - which wait,
    /// which endpoint, GINTSTS, the endpoint's control and flag words, DSTS,
    /// and the receive FIFO's top status word read without popping it
    /// (GRXSTSR, 22.16.2), 0 with the FIFO empty.
    static void runout(OtgWait wait, uint8_t n, uint32_t ctl, uint32_t flags) {
        disable_runouts_ = disable_runouts_ + 1u;
        const uint32_t sts = global().GINTSTS;
        last_runout_ = OtgRunOut{.wait = wait, .endpoint = n, .gintsts = sts, .ctl = ctl,
                                 .flags = flags, .dsts = device().DSTS,
                                 .rx_top = (sts & USB_OTG_GINTSTS_RXFLVL) != 0u ? global().GRXSTSR : 0u};
        if (release_runout_count_ < max_release_runouts) {
            release_runouts_[release_runout_count_] = last_runout_;
            release_runout_count_ = static_cast<uint8_t>(release_runout_count_ + 1u);
        }
    }

    /// An enabled IN endpoint disabled by 22.17.6's "Transfer Stop
    /// Programming for IN endpoints": EPDIS (with SNAK) and EPDISD waited
    /// for - the core clears EPENA with it - the FIFO flushed by the caller.
    /// The chapter's other sequence, "IN endpoint disable", waits first for
    /// the NAK to be effective (INEPNE), which the core answers on an IN
    /// token, and a host not reading the endpoint, or no host at all, sends
    /// none; a release keeps nothing of the endpoint's packet, so the
    /// transfer-stop form serves every release. A wait that runs out is
    /// counted and recorded; the control word is cleared either way.
    static void disable_in(uint8_t n) {
        volatile uint32_t& ctl = in_ep(n).DIEPCTL;
        if ((ctl & USB_OTG_DIEPCTL_EPENA) != 0u) {
            in_ep(n).DIEPINT = USB_OTG_DIEPINT_EPDISD;
            ctl = (ctl & ~(USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_EPDIS)) |
                  USB_OTG_DIEPCTL_EPDIS | USB_OTG_DIEPCTL_SNAK;
            if (!wait_disabled(ctl, in_ep(n).DIEPINT, USB_OTG_DIEPINT_EPDISD, true)) {
                runout(OtgWait::in_disable, n, ctl, in_ep(n).DIEPINT);
            }
        }
        in_ep(n).DIEPINT = in_endpoint_flags;
        ctl = 0;
    }

    /// Until the endpoint's EPDISD flag rises or its EPENA falls, flag_spins
    /// polls at most, draining the receive FIFO meanwhile where `drain`
    /// (wait_for()); false when neither happened.
    static bool wait_disabled(volatile uint32_t& ctl, volatile uint32_t& flags, uint32_t epdisd, bool drain) {
        return wait_for([&ctl, &flags, epdisd] {
            return (flags & epdisd) != 0u || (ctl & USB_OTG_DIEPCTL_EPENA) == 0u;
        }, drain);
    }

    /// Every enabled OUT endpoint but zero disabled under the global OUT
    /// NAK, 22.17.6's "Disabling an OUT endpoint": SGONAK; GONAKEFF waited
    /// for - it rises when the NAK pattern is popped from the receive FIFO,
    /// so the entries ahead of it are popped here (take_entry(): a SETUP
    /// kept for the vector, endpoint zero's data held for it, the released
    /// endpoints' data dropped and counted); each endpoint's EPDIS with SNAK
    /// and its EPDISD waited for, the receive FIFO drained meanwhile; CGONAK.
    /// Nothing at all when none is enabled. The caller masks the core's line.
    ///
    /// `stopping` - the pull-up down or the bus in reset - is the chapter's
    /// "Transfer Stop Programming for OUT endpoints": the receive FIFO
    /// flushed first (RXFFLSH, its bounded wait), then the same global OUT
    /// NAK and disables; nothing of a released configuration or a detached
    /// host is worth keeping then.
    static void release_out_endpoints(bool stopping) {
        bool any = false;
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            any = any || (out_ep(n).DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0u;
        }
        if (any) {
            if (stopping && !flush_rx()) {
                runout(OtgWait::rx_flush, 0, global().GRSTCTL, 0);
            }
            device().DCTL |= USB_OTG_DCTL_SGONAK;
            if (!wait_for([] { return (global().GINTSTS & USB_OTG_GINTSTS_BOUTNAKEFF) != 0u; }, true)) {
                runout(OtgWait::out_nak, 0, device().DCTL, 0);
            }
            for (uint8_t n = 1; n < endpoint_count; ++n) {
                volatile uint32_t& ctl = out_ep(n).DOEPCTL;
                if ((ctl & USB_OTG_DOEPCTL_EPENA) == 0u) {
                    continue;
                }
                out_ep(n).DOEPINT = USB_OTG_DOEPINT_EPDISD;
                ctl = (ctl & ~(USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_EPDIS)) |
                      USB_OTG_DOEPCTL_EPDIS | USB_OTG_DOEPCTL_SNAK;
                if (!wait_disabled(ctl, out_ep(n).DOEPINT, USB_OTG_DOEPINT_EPDISD, true)) {
                    runout(OtgWait::out_disable, n, ctl, out_ep(n).DOEPINT);
                }
            }
            device().DCTL |= USB_OTG_DCTL_CGONAK;
        }
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            out_ep(n).DOEPINT = out_endpoint_flags;
            out_ep(n).DOEPCTL = 0;
        }
    }

    /// A control answer the host stopped waiting for, withdrawn: IN
    /// endpoint zero disabled as disable_in() disables a data endpoint, its
    /// FIFO flushed, a held packet dropped. Inside isr(), at a SETUP that
    /// found the endpoint still enabled.
    static void withdraw_answer() {
        // No drain here: the vector is between popping a SETUP and the
        // stack's answer to it, and the next entry is the next pass's.
        volatile uint32_t& ctl = in_ep(0).DIEPCTL;
        if (!quiet_in(0)) {
            runout(OtgWait::in_nak, 0, ctl, in_ep(0).DIEPINT);
        }
        if ((ctl & USB_OTG_DIEPCTL_EPENA) != 0u) {
            in_ep(0).DIEPINT = USB_OTG_DIEPINT_EPDISD;
            ctl = (ctl & ~(USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_EPDIS)) | USB_OTG_DIEPCTL_EPDIS |
                  USB_OTG_DIEPCTL_SNAK;
            if (!wait_disabled(ctl, in_ep(0).DIEPINT, USB_OTG_DIEPINT_EPDISD, false)) {
                runout(OtgWait::in_disable, 0, ctl, in_ep(0).DIEPINT);
            }
        }
        in_ep(0).DIEPINT = USB_OTG_DIEPINT_EPDISD | USB_OTG_DIEPINT_INEPNE | USB_OTG_DIEPINT_XFRC;
        (void)flush_tx(0);
        in_pending_[0] = 0;
        device().DIEPEMPMSK &= ~1UL;
        stale_answers_ = stale_answers_ + 1u;
    }

    /// `len` bytes into an IN endpoint's FIFO, a 32-bit word a store, the
    /// tail's missing bytes sent as zeros - XFRSIZ, not the FIFO, is the
    /// packet's length. The source may be unaligned (a span into a
    /// descriptor, the ring from any byte on): a four-byte memcpy of a
    /// constant length is one load, which the Cortex-M4 does from any
    /// address of normal memory while CCR.UNALIGN_TRP is clear (pop()'s
    /// word stores ask the same). The whole words go first and the last one
    /// to three bytes after them, so no length is worked out a word, and the
    /// loops test at the bottom: one taken branch a word.
    static void push(uint8_t n, const uint8_t* src, uint32_t len) {
        volatile uint32_t& window = fifo(n);
        const uint8_t* const whole = src + (len & ~3u);
        uint32_t words = len / 4u;
        if (words != 0u) {
            do {
                uint32_t word;
                memcpy(&word, src, 4);
                window = word;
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
            window = word;
        }
    }

    /// `bytes` popped off the shared receive FIFO, the first `room` of
    /// them kept at `dst` (null with a `room` of 0). The whole packet is
    /// always popped, whatever is kept: a word left behind would put every
    /// later entry out of step.
    static void pop(uint8_t* dst, uint32_t room, uint32_t bytes) {
        volatile uint32_t& window = fifo(0);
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

    /// The receive FIFO drained UP TO AND INCLUDING its first data
    /// packet, and no further: one packet per endpoint is what the
    /// contract can carry, and RXFLVL is a level that brings the rest
    /// back on the next pass.
    static void drain_receive_fifo(UsbEvents& ev) {
        // The bound is the FIFO's own depth in entries: a status word is
        // one word, so no run of entries can be longer, and reading an
        // empty receive FIFO is what the chapter calls undefined.
        for (uint16_t entries = 0; entries < rx_words; ++entries) {
            if ((global().GINTSTS & USB_OTG_GINTSTS_RXFLVL) == 0u) {
                return;
            }
            const uint32_t entry = global().GRXSTSP;
            rx_entries_ = rx_entries_ + 1u;
            const uint8_t n = static_cast<uint8_t>(entry & USB_OTG_GRXSTSP_EPNUM);
            const uint32_t bytes = (entry & USB_OTG_GRXSTSP_BCNT) >> USB_OTG_GRXSTSP_BCNT_Pos;
            const uint8_t kind =
                static_cast<uint8_t>((entry & USB_OTG_GRXSTSP_PKTSTS) >> USB_OTG_GRXSTSP_PKTSTS_Pos);
            if (kind == OtgPacketStatus::setup_data) {
                // Always eight bytes; the last of a back-to-back run is
                // the one the stack answers, and the last one stored is
                // exactly that.
                pop(reinterpret_cast<uint8_t*>(setup_words_), sizeof setup_words_, bytes);
                take_address_early();
                continue;
            }
            if (kind == OtgPacketStatus::out_data) {
                if (n < endpoint_count) {
                    pop(out_buf_[n], max_packet, bytes);
                    out_length_[n] = static_cast<uint16_t>(bytes < max_packet ? bytes : max_packet);
                    if (out_credits_[n] != 0u) {
                        out_credits_[n] = static_cast<uint8_t>(out_credits_[n] - 1u);
                    }
                    if (out_armed_[n] != 0u) {
                        out_armed_[n] = static_cast<uint8_t>(out_armed_[n] - 1u);
                    }
                    ev.out_done |= static_cast<uint16_t>(1u << n);
                } else {
                    pop(nullptr, 0, bytes);
                }
                return;
            }
            // Global OUT NAK, the setup stage done, the transfer done:
            // no payload, and the endpoint interrupt that follows each is
            // where they are acted on.
            pop(nullptr, 0, bytes);
        }
    }

    /// One receive FIFO entry popped by a release of the OUT endpoints
    /// (release_out_endpoints()), before the global OUT NAK pattern: a
    /// SETUP's bytes kept where the vector keeps them (its STUP flag still
    /// stands and the vector serves it), endpoint zero's data kept in its
    /// buffer and reported by the vector's next pass (the line pended for
    /// it), a released endpoint's
    /// data dropped and counted, an entry with no payload taken. The caller
    /// masks the core's line.
    static void take_entry(uint32_t entry) {
        rx_entries_ = rx_entries_ + 1u;
        const uint8_t n = static_cast<uint8_t>(entry & USB_OTG_GRXSTSP_EPNUM);
        const uint32_t bytes = (entry & USB_OTG_GRXSTSP_BCNT) >> USB_OTG_GRXSTSP_BCNT_Pos;
        const uint8_t kind =
            static_cast<uint8_t>((entry & USB_OTG_GRXSTSP_PKTSTS) >> USB_OTG_GRXSTSP_PKTSTS_Pos);
        if (kind == OtgPacketStatus::setup_data) {
            pop(reinterpret_cast<uint8_t*>(setup_words_), sizeof setup_words_, bytes);
            take_address_early();
        } else if (kind == OtgPacketStatus::out_data && n == 0u) {
            pop(out_buf_[0], max_packet, bytes);
            out_length_[0] = static_cast<uint16_t>(bytes < max_packet ? bytes : max_packet);
            ep0_out_held_ = true;
            Nvic::set_pending(irq_line);   // the vector's next pass reports it
        } else {
            pop(nullptr, 0, bytes);
            if (kind == OtgPacketStatus::out_data) {
                released_packets_ = released_packets_ + 1u;
            }
        }
    }

    static void serve_endpoints(UsbEvents& ev) {
        const uint32_t pending = device().DAINT & device().DAINTMSK;
        for (uint8_t n = 0; n < endpoint_count; ++n) {
            if ((pending & (1UL << n)) != 0u) {
                serve_in(n, ev);
            }
            if ((pending & (1UL << (16u + n))) != 0u) {
                serve_out(n, ev);
            }
        }
    }

    static void serve_in(uint8_t n, UsbEvents& ev) {
        const uint32_t flags = in_ep(n).DIEPINT;
        if ((flags & USB_OTG_DIEPINT_XFRC) != 0u) {
            in_ep(n).DIEPINT = USB_OTG_DIEPINT_XFRC;
            ev.in_done |= static_cast<uint16_t>(1u << n);
        }
        if ((flags & USB_OTG_DIEPINT_TOC) != 0u) {
            in_ep(n).DIEPINT = USB_OTG_DIEPINT_TOC;
            timeouts_ = timeouts_ + 1u;
        }
        if ((flags & USB_OTG_DIEPINT_ITTXFE) != 0u) {
            in_ep(n).DIEPINT = USB_OTG_DIEPINT_ITTXFE;
            if (n != 0u) {
                in_empty_tokens_ = in_empty_tokens_ + 1u;
            }
        }
        if ((flags & USB_OTG_DIEPINT_EPDISD) != 0u) {
            in_ep(n).DIEPINT = USB_OTG_DIEPINT_EPDISD;
        }
        // The empty-level interrupt is armed for one endpoint at a time,
        // and only by a submit_in that found no room; it is disarmed the
        // moment the held packet goes.
        if ((flags & USB_OTG_DIEPINT_TXFE) != 0u && (device().DIEPEMPMSK & (1UL << n)) != 0u) {
            const uint16_t left = in_pending_[n];
            if (left != 0u && (in_ep(n).DTXFSTS & USB_OTG_DTXFSTS_INEPTFSAV) >= (left + 3u) / 4u) {
                push(n, in_buf_[n], left);
                in_pending_[n] = 0;
            }
            if (in_pending_[n] == 0u) {
                device().DIEPEMPMSK &= ~(1UL << n);
            }
        }
    }

    static void serve_out(uint8_t n, UsbEvents& ev) {
        const uint32_t flags = out_ep(n).DOEPINT;
        if ((flags & USB_OTG_DOEPINT_STUP) != 0u) {
            out_ep(n).DOEPINT = USB_OTG_DOEPINT_STUP;
            if (n == 0u) {
                // STUPCNT counts DOWN by one per SETUP packet and is not
                // restored by the core: a control transfer whose whole
                // answer is a status IN never touches DOEPTSIZ0, so
                // after three of those the endpoint would stop taking
                // SETUP packets. Topped up here, at every setup.
                arm_setup();
                // A control answer the host stopped waiting for still
                // stands in FIFO 0, enabled: the new request's answer
                // would go out behind it (the file header).
                if ((in_ep(0).DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0u) {
                    withdraw_answer();
                }
                ev.setup = true;
            }
        }
        if ((flags & USB_OTG_DOEPINT_B2BSTUP) != 0u) {
            out_ep(n).DOEPINT = USB_OTG_DOEPINT_B2BSTUP;
            setup_overruns_ = setup_overruns_ + 1u;
        }
        if ((flags & USB_OTG_DOEPINT_XFRC) != 0u) {
            out_ep(n).DOEPINT = USB_OTG_DOEPINT_XFRC;
            out_armed_[n] = 0;
            rearm_out(n);
        }
        if ((flags & USB_OTG_DOEPINT_OTEPDIS) != 0u) {
            out_ep(n).DOEPINT = USB_OTG_DOEPINT_OTEPDIS;
        }
        if ((flags & USB_OTG_DOEPINT_EPDISD) != 0u) {
            out_ep(n).DOEPINT = USB_OTG_DOEPINT_EPDISD;
        }
    }

    // Moved by the vector (a configuration, a bus reset), read back by
    // fifo_words_used(): volatile, each read a load.
    static inline volatile uint16_t next_fifo_ = static_cast<uint16_t>(rx_words + ep0_tx_words);
    static inline uint32_t setup_words_[2]{};
    // ON WORD BOUNDARIES: the FIFO is moved a word at a time, and a buffer
    // a byte off its word makes every word an unaligned access.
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
    // Read by the program, written by the ISR body.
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
    // vector's next drain.
    static inline volatile bool ep0_out_held_ = false;
};

#if defined(USB_OTG_FS_PERIPH_BASE)
/// The full-speed core, on PA11 and PA12.
using UsbFs = UsbOtg<OtgCore::fs>;
static_assert(UsbController<UsbFs>);
#endif

#if defined(USB_OTG_HS_PERIPH_BASE)
/// The high-speed core driven through its own EMBEDDED full-speed PHY,
/// on PB14 and PB15 - the same programmer's model at another base, and
/// the way out on a part where ES0206 2.2.14 asks for PA12 to be left
/// unconnected.
using UsbHs = UsbOtg<OtgCore::hs>;
static_assert(UsbController<UsbHs>);
#endif

} // namespace brio

#endif   // the part has an OTG core at all (the F410 has neither)
