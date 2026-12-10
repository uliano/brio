/*
 * usb.hpp
 *
 * The RP2040's USB controller in device mode (datasheet 4.1), for a
 * program that shows up on a host through the chip's own connector -
 * a CDC ACM serial port, for one. `Usb` is the endpoint controller the
 * active-object device of util/usb/usb_device.hpp runs on: a monostate (a
 * type whose state and functions are all static; the chip has one
 * controller and one PHY on its own two pins), realizing the
 * `UsbEndpointController` contract at the packet. A program does not
 * call its verbs: it names it under the device and its classes, lists
 * the device in its kernel and asks the device for the bus with an event
 * (docs/rp2040/usb.md, "How to use it"):
 *
 *     using Port = brio::UsbCdcPort<brio::Usb, P>;
 *     using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;
 *     extern "C" void isr_usbctrl() { Device::isr_without_edges(); }   // no edge posted
 *     brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
 *
 * Which context calls what. The device's dispatch calls init<P>(),
 * release<P>() and connect<P>(); init() waits, bounded, for the USB PLL's
 * lock and the block's reset, starts the system timer if nothing has
 * (freeze()'s ruler), enables the controller's line in the calling core's
 * NVIC, last, and in a debug build panics when that core is not P's;
 * release() disables the line first; connect() runs inside a LineGuard
 * (the line disabled at this core's NVIC, every other interrupt open).
 * The device's init() calls line_down<P>() after a warm boot, before the
 * kernel dispatches anything. pend() is the NVIC's set-pending register
 * for the line, legal in every state of the block, which it never
 * touches; a port's program side calls it. Every other verb is the
 * vector's, called from inside UsbControlPlane::isr(), the body the
 * program's `isr_usbctrl` calls. init() writes the vector's own state
 * with the line disabled, so the vector cannot run meanwhile, and enables
 * the line last: the one hand-over of those words. No verb masks
 * interrupts but init()'s one guarded store; none waits beyond the
 * twelve-NOP gap of the two-step offer below but stall() on a data
 * endpoint and withdraw_control(), which wait for a transaction under way
 * (bounded in time on the system timer, freeze() below). submit_in()
 * copies the caller's packet into the controller's RAM, so the caller's
 * bytes are free when it returns; out_data() hands out the controller's
 * own RAM, valid until the next submit_out() lands there, and
 * copy_out_data() copies from it. The readbacks (connected(),
 * sie_errors(), frame() ...) are register reads that change nothing;
 * dropped_at() and raised_at() are loads of the stamps below.
 *
 * The drop instant (util/usb/usb_device.hpp, the controller's contract):
 * the kernel tick at which the pull-up last left the wire, stamped by the
 * verb that takes it off - connect(false), release(), line_down() - and by
 * init() when the line was not known to be down already: after a warm
 * reset the block may still be out of reset with its pull-up on (a core
 * reset, SYSRESETREQ, leave the peripherals as they were), and init()'s
 * reset cycle is then what drops it. This chip has no isolation latch on
 * the PHY, so holding the block in reset is enough to take the pull-up off
 * the wire (SIE_CTRL, PULLUP_EN among it, back to its reset value).
 *
 * The cold line (cold_line()): whether the pull-up has not risen since a
 * boot that proves it was off the wire for the whole outage, so that the
 * first raise needs no minimum detach. Like the drop instant it is a fact
 * of the wire, so it is the controller's, whichever control plane raises
 * first. Read once, at the first call (the device's init(), before
 * anything brings the block up): a cold boot by rp2040/reset.hpp's record
 * AND the block found held in reset - a block a previous program took out
 * of reset and a core reset left running (SYSRESETREQ resets the core
 * alone, 2.4.2) may still hold its pull-up up, and reads warm whatever the
 * record says. connect(true) ends it.
 *
 * Endpoint zero between a setup packet and its answer. A setup packet
 * clears only endpoint zero's stall arm (4.1.2.8.1) and a bus reset
 * nothing in the dual-port RAM; the controller clears AVAILABLE only when
 * it has used the buffer (4.1.2.7.1). So whatever the previous request
 * left offered still stands when the stack takes the setup packet, and
 * withdraw_control() takes it back under EP_ABORT (4.1.4: the buffer
 * control ignored and every access NAKed until the abort is lifted,
 * EP_ABORT_DONE saying when the word is safe to change). And an answer
 * the vector offers on endpoint zero while a newer setup packet stands
 * unreported (SIE_STATUS.SETUP_REC) would go out as that request's data,
 * and a stall would stall it: submit_in(), submit_out() and stall_control()
 * read SETUP_REC, make the hand-over (the AVAILABLE store, or the stall),
 * read SETUP_REC again, take the hand-over back when it rose, and answer
 * `overtaken`. The bound that makes the second read enough: SETUP_REC
 * rises when the device takes the setup packet, and the host's next token
 * on endpoint zero is decoded no sooner than an inter-packet gap and a
 * token's SYNC, PID, address and endpoint later, 29 bit times or
 * 2.41 us at the fastest rate full speed allows (USB 2.0 7.1.18.1, 8.4.1;
 * util/usb/device.hpp's usb_host_gap_ns).
 * A setup packet that landed after the first read is caught by the second
 * if the first read and the take-back lie less than that apart. So the
 * packet's copy into the buffer comes BEFORE the first read (64 bytes of a
 * descriptor in flash may miss the XIP cache eight times, some 400 cycles),
 * and the sequence from the first read to the take-back runs from SRAM
 * (`.ram_text.brio`, hand_over_control()), never waiting on a cache line:
 * a few dozen cycles, well under a microsecond at 125 MHz. A setup packet
 * that lands after the second read finds the hand-over standing; the
 * device re-checks with withdraw_if_overtaken() at the end of every pass
 * while an offer stands on endpoint zero, and withdraws first in the entry
 * that reports the setup packet (docs/rp2040/usb.md, "Endpoint zero's
 * windows", states the time that remains).
 *
 * What the block is. A full-speed PHY on DP/DM with its pull-up, a
 * serial engine each way, and 4 KB of dual-port RAM (4.1.2.7) that is
 * the whole of the interface: the eight-byte setup packet at offset 0,
 * an endpoint control word per endpoint and direction (the type, the
 * buffer's offset, the interrupt per buffer), a buffer control word
 * per endpoint and direction (the length, the data PID, FULL,
 * AVAILABLE, STALL), endpoint zero's 64-byte buffer at 0x100, and
 * 3840 bytes of buffers from 0x180 that this driver hands out 64 at a
 * time in the order the stack claims endpoints. The registers at
 * 0x50110000 hold the address, the muxing onto the PHY, the SIE
 * control and status (the bus reset, the setup received, suspend and
 * resume), the interrupt trio and BUFF_STATUS, one bit per endpoint
 * and direction, that says which buffers completed.
 *
 * The buffer control discipline (4.1.2.7.1): the word is shared with
 * a controller clocked at 48 MHz while the core runs at 125, so the
 * length, the PID and FULL are written first and AVAILABLE (or STALL)
 * in a second write after a short wait, or the controller could take
 * the new AVAILABLE with the old length. Every submit here does that.
 * The data PID alternates per endpoint and direction, starts at DATA0
 * after a configure, and endpoint zero's restarts at DATA1 on every
 * setup packet - the stack does not see PIDs, the controller keeps
 * them.
 *
 * Endpoint zero's stall is armed in EP_STALL_ARM as well as in the
 * buffer control word, and the silicon clears both when a setup packet
 * arrives, as chapter 9 wants; the other endpoints' stall is the
 * buffer control's bit alone, cleared by the stack's CLEAR_FEATURE
 * with the PID back at DATA0 and whatever the halt found armed, or was
 * submitted meanwhile, offered again (stall()).
 *
 * The clock: clk_usb at 48 MHz from the USB PLL, which init() brings
 * up at that rate if it is not already (the converter shares it,
 * rp2040/adc.hpp), and clk_sys above 48 MHz (erratum E16, refused at
 * compile time).
 *
 * The two errata of the device controller (E2, E5) are fixed on the
 * B2 silicon of every board on the bench. For E2, the endpoint abort that
 * never clears on the B0 and B1 steppings, this driver does not use the
 * abort there (freeze() and withdraw_control(), the stepping read by
 * init()): the word is changed without it, and a transaction the
 * controller is making in those few cycles may be lost or offered twice;
 * for E5 it carries no workaround.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <span>

#include "rp2040/clock.hpp"
#include "rp2040/device.hpp"
#include "rp2040/nvic.hpp"
#include "rp2040/reset.hpp"
#include "rp2040/resets.hpp"
#include "rp2040/sysinfo.hpp"
#include "rp2040/timer.hpp"
#include "rp2040/watchdog.hpp"
#include "kernel/panic.hpp"
#include "kernel/shared.hpp"
#include "util/usb/usb_device.hpp"
#include "util/vector_need.hpp"

namespace brio {

/// The controller's two regions (the address map, 2.2).
inline constexpr uint32_t usbctrl_dpram_base = 0x5010'0000u;
inline constexpr uint32_t usbctrl_regs_base = 0x5011'0000u;
inline constexpr uint32_t usb_clk_hz = 48'000'000;

struct Usb {
    Usb() = delete;

    static constexpr uint8_t endpoint_count = 16;
    static constexpr uint16_t max_packet = usb_full_speed_packet;
    static constexpr uint32_t dpram_bytes = 4096;
    static constexpr uint32_t ep0_buffer = 0x100;
    static constexpr uint32_t buffers_start = 0x180;
    static constexpr IRQn_Type irq_line = USBCTRL_IRQ_IRQn;

    // ---- the registers ---------------------------------------------------------------
    static volatile uint32_t& reg(uint32_t offset) { return reg_at(usbctrl_regs_base, offset); }
    static volatile uint32_t& dpram_word(uint32_t offset) {
        return *reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(usbctrl_dpram_base + offset));
    }
    static volatile uint8_t* dpram_bytes_at(uint32_t offset) {
        return reinterpret_cast<volatile uint8_t*>(static_cast<uintptr_t>(usbctrl_dpram_base + offset));
    }
    /// The endpoint control word of endpoint 1..15, one direction.
    static volatile uint32_t& ep_control(uint8_t number, bool in) {
        return dpram_word(0x08u + 8u * (number - 1u) + (in ? 0u : 4u));
    }
    /// The buffer control word of endpoint 0..15, one direction.
    static volatile uint32_t& buf_control(uint8_t number, bool in) {
        return dpram_word(0x80u + 8u * number + (in ? 0u : 4u));
    }

    /**
     * clk_usb from the USB PLL at 48 MHz (brought up if it is not
     * already at that rate), the system timer started if nothing has
     * (freeze()'s microsecond ruler, rp2040/timer.hpp), the block out of
     * reset, its RAM cleared, the PHY muxed in, VBUS detection forced (the
     * boards do not wire VBUS to a pin), device mode, the interrupts of a
     * device (a buffer done, a bus reset, a setup packet, suspend, resume)
     * enabled at the block and, last, at this core's NVIC. The pull-up
     * stays down: the device raises it (connect()). False when the USB
     * PLL did not lock, the timer or the block did not come out of reset.
     * The device's dispatch calls it, with the line disabled (released or
     * never enabled); its waits are bounded. The reset cycle drops a
     * pull-up a warm reset left on, so the drop instant is stamped here
     * when the line was not known down (the file header). In a debug build
     * a call on the core that is not P's panics: the line would be enabled
     * on the wrong NVIC, and P's guard and pend() would not reach it.
     */
    template <Platform P, typename Clock>
    static bool init(Clock) {
        static_assert(Clock::hz > usb_clk_hz, "brio Usb: clk_sys must run above 48 MHz (erratum E16)");
        if constexpr (debug_checks) {
            if (!P::on_own_core()) {
                panic<P>(PanicCode::assert_failed);
            }
        }
        constexpr PllConfig cfg = pll_config_for(Clock::xtal_hz, usb_clk_hz);
        static_assert(cfg.valid(), "brio Usb: no exact USB PLL ratio to 48 MHz from this crystal");
        if (!PllUsb::locked() || !(PllUsb::config() == cfg)) {
            if (!PllUsb::init(cfg)) {
                return false;
            }
        }
        if (!Resets::released(ResetBlock::timer) || !WatchdogTick::running()) {
            if (!Timer::init(Clock{})) {
                return false;
            }
        }
        Clocks::usb_select(UsbAux::pll_usb, 1);
        if (!Resets::cycle(ResetBlock::usbctrl)) {
            return false;
        }
        stamp_drop_unless_safe<P>();
        for (uint32_t off = 0; off < dpram_bytes; off += 4u) {
            dpram_word(off) = 0;
        }
        can_abort_.store(ChipId::read().revision >= 2u ? 1u : 0u);   // erratum E2: fixed by B2
        // The vector's fault flag, cleared while the line is off (the file
        // header's hand-over): one a freeze() left unreported before a
        // detach is not the next session's.
        fault_.store(0u);
        for (uint8_t n = 0; n < endpoint_count; ++n) {
            pid_in_[n] = 0;
            pid_out_[n] = 0;
            out_length_[n] = 0;
            out_buffer_[n] = 0;
            in_buffer_[n] = 0;
            in_held_[n] = false;
            out_held_[n] = 0;
            out_twin_[n] = false;
            out_arm_half_[n] = 0;
            out_done_half_[n] = 0;
            out_data_half_[n] = 0;
        }
        out_buffer_[0] = ep0_buffer;
        in_buffer_[0] = ep0_buffer;
        reg(USB_USB_MUXING_OFFSET) = USB_USB_MUXING_TO_PHY_BITS | USB_USB_MUXING_SOFTCON_BITS;
        reg(USB_USB_PWR_OFFSET) = USB_USB_PWR_VBUS_DETECT_BITS | USB_USB_PWR_VBUS_DETECT_OVERRIDE_EN_BITS;
        reg(USB_MAIN_CTRL_OFFSET) = USB_MAIN_CTRL_CONTROLLER_EN_BITS;
        reg(USB_SIE_CTRL_OFFSET) = USB_SIE_CTRL_EP0_INT_1BUF_BITS;
        reg(USB_INTE_OFFSET) = USB_INTS_BUFF_STATUS_BITS | USB_INTS_BUS_RESET_BITS | USB_INTS_SETUP_REQ_BITS |
                               USB_INTS_DEV_SUSPEND_BITS | USB_INTS_DEV_RESUME_FROM_HOST_BITS;
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(irq_line)>
            vector_need{};   // util/vector_need.hpp
        Nvic::enable(irq_line);
        return true;
    }

    /// The line disabled first, the pull-up down, the block back into
    /// reset; the drop stamped if the line was not down already. The
    /// device's dispatch, after init().
    template <Platform P>
    static void release() {
        Nvic::disable(irq_line);
        __DSB();
        __ISB();
        hw_clear(reg(USB_SIE_CTRL_OFFSET), USB_SIE_CTRL_PULLUP_EN_BITS);
        stamp_drop_unless_safe<P>();
        reg(USB_INTE_OFFSET) = 0;
        Resets::hold(ResetBlock::usbctrl);
    }

    /// The line taken down at once, from whatever state a warm reset left
    /// the block in: the line disabled at this core's NVIC, the block held
    /// in reset (which takes the pull-up off the wire: no clock is needed
    /// to enter reset, and nothing here reads the block), the instant
    /// stamped. Always true on this chip. The device's init(), main
    /// context, before the kernel dispatches; the clock is unused here (the
    /// RP2350's twin needs it).
    template <Platform P, typename Clock>
    static bool line_down(Clock) {
        Nvic::disable(irq_line);
        __DSB();
        __ISB();
        Resets::hold(ResetBlock::usbctrl);
        stamp_drop<P>();
        return true;
    }

    // ---- the UsbEndpointController contract ----------------------------------------
    /// The pull-up on DP: one alias store into SIE_CTRL, and the instant
    /// stamped. The device's dispatch, inside a LineGuard.
    template <Platform P>
    static void connect(bool on) {
        if (on) {
            (void)cold_line();   // read before it ends: the first call's reading is the boot's
            hw_set(reg(USB_SIE_CTRL_OFFSET), USB_SIE_CTRL_PULLUP_EN_BITS);
            raised_at_.store(P::now());
            line_safe_ = false;
            boot_line_ = BootLine::raised;
        } else {
            hw_clear(reg(USB_SIE_CTRL_OFFSET), USB_SIE_CTRL_PULLUP_EN_BITS);
            stamp_drop<P>();
        }
    }

    /// The kernel tick at which the pull-up last left the wire, and last
    /// rose (the file header): one load each, main context.
    static uint32_t dropped_at() { return dropped_at_.load(); }
    static uint32_t raised_at() { return raised_at_.load(); }

    /// The controller's line disabled at this core's NVIC for the scope,
    /// and enabled again at its end if it was: the vector cannot run inside
    /// it, every other interrupt can. Both edges are exact, each by the DSB
    /// and ISB the architecture asks of an NVIC write that later code
    /// relies on (cortexm/nvic.hpp, after Arm's DAI 0321A 3.3, 4.5 and
    /// 4.6): Nvic::disable() puts them behind the ICER store, so the line
    /// is off from the scope's first instruction, and Nvic::enable_now()
    /// behind the ISER store, so a vector the scope left pending runs
    /// before the first instruction after it, unless interrupts are masked
    /// or another handler runs - code after the scope may read what that
    /// pass did.
    class LineGuard {
    public:
        LineGuard() : was_(Nvic::enabled(irq_line)) { Nvic::disable(irq_line); }
        ~LineGuard() {
            if (was_) {
                Nvic::enable_now(irq_line);
            }
        }
        LineGuard(const LineGuard&) = delete;
        LineGuard& operator=(const LineGuard&) = delete;

    private:
        bool was_;
    };

    /// The vector raised in software: the line's bit in this core's NVIC
    /// ISPR, one store. Not INTF: that is a block register, and a store to
    /// a block held in reset is not this verb's to make; the NVIC's bit is
    /// legal in every state, and a pend while the line is disabled stands
    /// until it is enabled. Any main context of the controller's core.
    static void pend() { Nvic::set_pending(irq_line); }

    /// The vector's own line off, from inside it (a fault): one NVIC ICER
    /// store, nothing read.
    static void quiet() { Nvic::disable(irq_line); }

    /// Why the chip last reset (rp2040/reset.hpp).
    static BootCause boot_cause() { return Reset::boot_cause(); }

    /// The cold line (the file header): true while the pull-up has not
    /// risen since a cold boot that found the block held in reset. Read at
    /// the first call - the device's init(), before anything brings the
    /// block up - and ended by connect(true). Main context; one load after
    /// the first call, which reads the reset record and RESETS.
    static bool cold_line() {
        if (boot_line_ == BootLine::unread) {
            boot_line_ = cold(Reset::boot_cause()) && Resets::held(ResetBlock::usbctrl) ? BootLine::cold
                                                                                      : BootLine::raised;
        }
        return boot_line_ == BootLine::cold;
    }

    /// One packet in, one packet to send at a time on each endpoint; the
    /// address written after its status stage; 100 ms of pull-up down
    /// between two attaches (docs/design/usb.md, "Attach, detach and the
    /// session"); the controller kept clocked by `light`, the rung that
    /// keeps clk_usb (rp2040/sleep.hpp), attached or suspended.
    static constexpr uint8_t in_slots = 1;
    static constexpr bool address_before_status = false;
    static constexpr uint16_t min_detach_ms = 100;
    static constexpr SleepDepth attached_ceiling = SleepDepth::light;
    static constexpr SleepDepth suspended_ceiling = SleepDepth::light;

    /// Whether a configuration descriptor's endpoints fit: each a number
    /// of 1..15 with a packet of 64 bytes at most, a bulk OUT taking two
    /// 64-byte halves of the DPRAM and every other endpoint one, all of
    /// them within the 3712 bytes from 0x180 (configure_endpoint()'s own
    /// arithmetic). A compile-time verdict UsbControlPlane asserts.
    static constexpr bool fits(std::span<const uint8_t> configuration) {
        uint32_t bytes = 0;
        size_t at = 0;
        while (at + 1u < configuration.size()) {
            const uint8_t length = configuration[at];
            if (length < 2u || at + length > configuration.size()) {
                return false;
            }
            if (configuration[at + 1u] == UsbDescriptorType::endpoint) {
                if (length < 7u) {
                    return false;
                }
                const uint8_t address = configuration[at + 2u];
                const uint8_t type = static_cast<uint8_t>(configuration[at + 3u] & 0x03u);
                const uint16_t max = static_cast<uint16_t>(configuration[at + 4u] | (configuration[at + 5u] << 8));
                if (usb_ep_number(address) == 0u || max > max_packet || type == 0u) {
                    return false;
                }
                bytes += !usb_ep_is_in(address) && type == static_cast<uint8_t>(UsbEndpointType::bulk) ? 128u : 64u;
            }
            at += length;
        }
        return bytes <= dpram_bytes - buffers_start;
    }

    static void set_address(uint8_t address) { reg(USB_ADDR_ENDP_OFFSET) = address & 0x7Fu; }

    /// A bulk OUT endpoint is double buffered (two 64-byte halves, the
    /// controller flipping between them): a packet lands in one while
    /// the stack empties the other, so the host is never NAKed between
    /// packets - and a NAK costs a whole frame when the device sits
    /// behind a hub's transaction translator. Every other endpoint is
    /// single buffered.
    static bool configure_endpoint(uint8_t address, UsbEndpointType type, uint16_t max) {
        const uint8_t n = usb_ep_number(address);
        const bool in = usb_ep_is_in(address);
        const bool twin = !in && type == UsbEndpointType::bulk;
        const uint32_t bytes = twin ? 128u : 64u;
        const uint32_t buffer = next_buffer_.load();
        if (n == 0u || n >= endpoint_count || max > max_packet || type == UsbEndpointType::control ||
            buffer + bytes > dpram_bytes) {
            return false;
        }
        next_buffer_.store(buffer + bytes);
        (in ? in_buffer_ : out_buffer_)[n] = buffer;
        (in ? pid_in_ : pid_out_)[n] = 0;
        if (!in) {   // the OUT direction's state alone: the IN of the same number is another endpoint
            out_twin_[n] = twin;
            out_arm_half_[n] = 0;
            out_done_half_[n] = 0;
            out_data_half_[n] = 0;
            out_fresh_[n] = twin;
        }
        buf_control(n, in) = 0;
        ep_control(n, in) = (1u << 31) | (1u << 29) | (twin ? (1u << 30) : 0u) | (static_cast<uint32_t>(type) << 26) | buffer;
        return true;
    }

    /// How many OUT packets may be armed at once on a bulk endpoint
    /// (the two halves); a class arms that many while its ring has room.
    static constexpr uint8_t out_slots = 2;
    /// The same on a number that carries an IN too: the IN has buffers of
    /// its own, so the OUT's two halves stand.
    static constexpr uint8_t out_slots_shared = 2;

    /// Every endpoint but zero released, with whatever stood on it: the
    /// stack's answer to a bus reset and to a configuration the host takes
    /// away or repeats.
    static void deconfigure_endpoints() {
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            ep_control(n, true) = 0;
            ep_control(n, false) = 0;
            buf_control(n, true) = 0;
            buf_control(n, false) = 0;
            in_buffer_[n] = 0;
            out_buffer_[n] = 0;
            out_twin_[n] = false;
            in_held_[n] = false;
            out_held_[n] = 0;
        }
        next_buffer_.store(buffers_start);
        // The completions standing on them go too: taken after the next
        // configuration they would be the fresh endpoints'. Twice, because
        // the first clear of a double-buffered endpoint's bit sets it again
        // for the second half (4.1.2.8.2).
        for (uint8_t half = 0; half < 2u; ++half) {
            hw_clear(reg(USB_BUFF_STATUS_OFFSET), ~3u);
        }
    }

    /**
     * The halt of one direction. Endpoint zero's is the protocol stall, the
     * bit in the buffer control and its arm (the file header).
     *
     * On a data endpoint neither the halt nor its release loses a packet.
     * The halt withdraws the buffers the controller still holds (AVAILABLE),
     * remembers them - the packet's bytes stay in its buffer - and leaves
     * STALL alone in the word; a half that came full and waits for its
     * service keeps its FULL bit and its length. What is submitted while the
     * halt stands is remembered the same way (submit_in(), submit_out()). The
     * release - the host's CLEAR_FEATURE(ENDPOINT_HALT), with or without a
     * halt before it - offers the remembered buffers again from DATA0, which
     * USB 2.0 9.4.5 asks of every such clear.
     *
     * The word is the controller's while AVAILABLE stands, so the endpoint is
     * frozen around the change (freeze()).
     */
    static void stall(uint8_t address, bool on) {
        const uint8_t n = usb_ep_number(address);
        const bool in = usb_ep_is_in(address);
        if (n == 0u) {
            const uint32_t arm = in ? USB_EP_STALL_ARM_EP0_IN_BITS : USB_EP_STALL_ARM_EP0_OUT_BITS;
            if (on) {
                hw_set(reg(USB_EP_STALL_ARM_OFFSET), arm);
                buf_control(0, in) = stall_bit;
            } else {
                hw_clear(reg(USB_EP_STALL_ARM_OFFSET), arm);
                buf_control(0, in) = 0;
                (in ? pid_in_ : pid_out_)[0] = 0;
            }
            return;
        }
        if ((in ? in_buffer_ : out_buffer_)[n] == 0u) {
            return;   // nothing claimed it
        }
        freeze(address, true);
        if (in) {
            halt_in(n, on);
        } else {
            halt_out(n, on);
        }
        freeze(address, false);
    }

    static bool stalled(uint8_t address) {
        return (buf_control(usb_ep_number(address), usb_ep_is_in(address)) & USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_STALL_BITS) != 0u;
    }

    /**
     * Endpoint zero's offers taken back, both directions, at a setup packet
     * and at a bus reset (the file header): under EP_ABORT for the two,
     * EP_ABORT_DONE awaited (bounded, abort_wait()), each word cleared only
     * if it still stands AVAILABLE or STALL - a reception the controller
     * completed meanwhile keeps its FULL and its length for the report that
     * comes - and the stall arm cleared (a setup packet clears it,
     * 4.1.2.8.1, a bus reset is not said to), then the abort lifted. On B0
     * and B1 (erratum E2) the words are changed with no abort. The
     * vector's.
     */
    static void withdraw_control() {
        constexpr uint32_t both = USB_EP_ABORT_EP0_IN_BITS | USB_EP_ABORT_EP0_OUT_BITS;
        const bool abort = can_abort_.load() != 0u;
        if (abort) {
            hw_set(reg(USB_EP_ABORT_OFFSET), both);
            (void)abort_wait(both);   // run out: the fault is recorded; the words are cleared all the same
        }
        for (uint8_t in = 0; in < 2u; ++in) {
            volatile uint32_t& control = buf_control(0, in != 0u);
            if ((control & (available_bit | stall_bit)) != 0u) {
                control = 0;
            }
        }
        hw_clear(reg(USB_EP_STALL_ARM_OFFSET), USB_EP_STALL_ARM_EP0_IN_BITS | USB_EP_STALL_ARM_EP0_OUT_BITS);
        if (abort) {
            hw_clear(reg(USB_EP_ABORT_OFFSET), both);
            hw_clear(reg(USB_EP_ABORT_DONE_OFFSET), both);
        }
    }

    /// Endpoint zero's offers taken back when a setup packet the vector has
    /// not taken stands (SETUP_REC): withdraw_control(), true; else
    /// nothing, false. One register read when none stands. The vector's,
    /// at the end of a pass while an offer stands on endpoint zero (the
    /// file header).
    static bool withdraw_if_overtaken() {
        if (!setup_standing()) {
            return false;
        }
        withdraw_control();
        return true;
    }

    /// Both directions of endpoint zero stalled - the arm and the buffer
    /// control's STALL, both of which the controller wants (4.1.2.8.1) -
    /// `offered` when the stall stands; `overtaken`, nothing left stalled,
    /// when a setup packet the vector has not taken stands before the stall
    /// or after it (the file header: the same window as an offer's, from
    /// SRAM). The vector's.
    static UsbSubmit stall_control() { return stall_control_in_ram(); }

    /// One packet copied into the endpoint's buffer and offered: the
    /// controller answers the next IN token with it (offered), or, on a
    /// halted endpoint, remembered for the clear (held). Refused for an
    /// endpoint never claimed or a packet past 64 bytes, which the stack
    /// never asks. On endpoint zero the copy comes first and the offer is
    /// made inside the window of the file header: `overtaken` when a setup
    /// packet the vector has not taken stands before the offer or after it,
    /// nothing left offered.
    static UsbSubmit submit_in(uint8_t number, std::span<const uint8_t> data) {
        if (number >= endpoint_count || data.size() > max_packet || in_buffer_[number] == 0u) {
            return UsbSubmit::refused;
        }
        copy_in(in_buffer_[number], data);
        const uint16_t length = static_cast<uint16_t>(data.size());
        if (number == 0u) {
            return hand_over_control(buf_control(0, true), in_word(0, length), available_bit);
        }
        if ((buf_control(number, true) & stall_bit) != 0u) {
            in_held_[number] = true;
            in_length_[number] = length;
            return UsbSubmit::held;
        }
        offer_in(number, length);
        return UsbSubmit::offered;
    }

    /// The endpoint's buffer offered for one packet of at most `max`: on
    /// a double-buffered endpoint the next half in turn, its 16-bit
    /// control written alone so the other half's stays as it is; on a
    /// halted one counted for the clear (held). Refused past the
    /// endpoint's halves, which the class's credits never ask. On endpoint
    /// zero the offer is made inside the window of the file header, as
    /// submit_in()'s.
    static UsbSubmit submit_out(uint8_t number, uint16_t max) {
        if (number >= endpoint_count || max > max_packet || out_buffer_[number] == 0u) {
            return UsbSubmit::refused;
        }
        if (number == 0u) {
            return hand_over_control(buf_control(0, false), out_word(0, max), available_bit);
        }
        if ((buf_control(number, false) & stall_bit) != 0u) {
            if (out_held_[number] >= (out_twin_[number] ? out_slots : 1u)) {
                return UsbSubmit::refused;
            }
            out_held_[number] = static_cast<uint8_t>(out_held_[number] + 1u);
            return UsbSubmit::held;
        }
        offer_out(number, max);
        return UsbSubmit::offered;
    }

    /// The last packet that came on the endpoint: the bytes in the
    /// controller's RAM (the half that completed), valid until the
    /// next submit_out lands there.
    static std::span<const uint8_t> out_data(uint8_t number) {
        if (number >= endpoint_count || out_buffer_[number] == 0u) {
            return {};
        }
        const uint32_t at = out_buffer_[number] + (out_twin_[number] && out_data_half_[number] != 0u ? 64u : 0u);
        return {const_cast<const uint8_t*>(dpram_bytes_at(at)), out_length_[number]};
    }

    /// Bytes of a received packet copied out of the controller's RAM,
    /// which takes 8-, 16- and 32-bit reads: memcpy, whose copy on
    /// ARMv6-M reads its source as bytes and as words on their own
    /// boundary (brio/rt/rt.cpp), the core faulting on any other.
    static void copy_out_data(uint8_t* to, const uint8_t* from, size_t n) { memcpy(to, from, n); }

    static UsbSetup setup() {
        const uint32_t low = dpram_word(0);
        const uint32_t high = dpram_word(4);
        return UsbSetup{.request_type = static_cast<uint8_t>(low),
                        .request = static_cast<uint8_t>(low >> 8),
                        .value = static_cast<uint16_t>(low >> 16),
                        .index = static_cast<uint16_t>(high),
                        .length = static_cast<uint16_t>(high >> 16)};
    }

    /// What happened since the last call, acknowledged: the SIE flags
    /// cleared, BUFF_STATUS cleared bit by bit with the length of each
    /// completed OUT packet read first. A setup packet restarts
    /// endpoint zero's PIDs at DATA1 both ways. `fault` once when a
    /// freeze() ran out (the block is not trusted after it); `more` is
    /// never set - one read of BUFF_STATUS reports every endpoint, and a
    /// double-buffered endpoint's second half sets its bit again, which
    /// raises the line again; `out_lost` is never set - a buffer is given
    /// to the controller only when it is free, so a packet the host was
    /// told arrived is never dropped; the cable's supply is not reported -
    /// the boards wire no VBUS pin, so VBUS_DETECTED is forced. Inlined
    /// into the device's pass, its one caller, so the report's fields are
    /// locals of the pass - registers and stack slots in the release
    /// listing - and nothing clears them with a call: returned through
    /// memory, the report's clearing was a call to memset on every entry of
    /// the vector.
    [[gnu::always_inline]] static UsbReport take_events() {
        UsbReport ev{};
        if (fault_.load() != 0u) {
            fault_.store(0u);
            ev.raise(UsbEvent::fault);
            return ev;
        }
        const uint32_t status = reg(USB_INTS_OFFSET);
        if ((status & USB_INTS_BUS_RESET_BITS) != 0u) {
            hw_clear(reg(USB_SIE_STATUS_OFFSET), USB_SIE_STATUS_BUS_RESET_BITS);
            ev.raise(UsbEvent::reset);
        }
        if ((status & USB_INTS_SETUP_REQ_BITS) != 0u) {
            hw_clear(reg(USB_SIE_STATUS_OFFSET), USB_SIE_STATUS_SETUP_REC_BITS);
            pid_in_[0] = 1;
            pid_out_[0] = 1;
            ev.raise(UsbEvent::setup);
        }
        if ((status & USB_INTS_DEV_SUSPEND_BITS) != 0u) {
            hw_clear(reg(USB_SIE_STATUS_OFFSET), USB_SIE_STATUS_SUSPENDED_BITS);
            ev.raise(UsbEvent::suspend);
        }
        if ((status & USB_INTS_DEV_RESUME_FROM_HOST_BITS) != 0u) {
            hw_clear(reg(USB_SIE_STATUS_OFFSET), USB_SIE_STATUS_RESUME_BITS);
            ev.raise(UsbEvent::resume);
        }
        if ((status & USB_INTS_BUFF_STATUS_BITS) != 0u) {
            const uint32_t done = reg(USB_BUFF_STATUS_OFFSET);
            // Up to the last endpoint that completed: two status bits each.
            for (uint8_t n = 0; n < endpoint_count && (done >> (2u * n)) != 0u; ++n) {
                const uint32_t in_bit = 1u << (2u * n);
                const uint32_t out_bit = 1u << (2u * n + 1u);
                if ((done & in_bit) != 0u) {
                    ev.in_done |= static_cast<uint16_t>(1u << n);
                }
                if ((done & out_bit) != 0u) {
                    const uint32_t word = buf_control(n, false);
                    if (out_twin_[n]) {
                        // The halves complete in strict alternation, like the
                        // controller's own select: the one expected is the one
                        // handled, its FULL bit the proof - when both halves
                        // completed before this ran, the status bit re-sets
                        // itself for the second and a pass finds it; a pass
                        // that finds the expected half not full has nothing
                        // to report.
                        const uint8_t half = out_done_half_[n];
                        const uint32_t mine = half == 0u ? word : (word >> 16);
                        if ((mine & USB_DEVICE_DPRAM_EP0_OUT_BUFFER_CONTROL_FULL_0_BITS) != 0u) {
                            // Served: the FULL bit off, so that one standing is one
                            // the stack has not seen (halt_out()); a halt stays.
                            buf_control_half(n, false, half) = static_cast<uint16_t>(mine & stall_bit);
                            out_data_half_[n] = half;
                            out_done_half_[n] = half ^ 1u;
                            out_length_[n] = static_cast<uint16_t>(mine & USB_DEVICE_DPRAM_EP0_OUT_BUFFER_CONTROL_LENGTH_0_BITS);
                            ev.out_done |= static_cast<uint16_t>(1u << n);
                        }
                    } else {
                        out_length_[n] = static_cast<uint16_t>(word & USB_DEVICE_DPRAM_EP0_OUT_BUFFER_CONTROL_LENGTH_0_BITS);
                        ev.out_done |= static_cast<uint16_t>(1u << n);
                    }
                }
            }
            hw_clear(reg(USB_BUFF_STATUS_OFFSET), done);
        }
        return ev;
    }

    // ---- readbacks ---------------------------------------------------------------------
    static bool connected() { return (reg(USB_SIE_STATUS_OFFSET) & USB_SIE_STATUS_CONNECTED_BITS) != 0u; }
    static bool suspended() { return (reg(USB_SIE_STATUS_OFFSET) & USB_SIE_STATUS_SUSPENDED_BITS) != 0u; }
    static bool vbus_detected() { return (reg(USB_SIE_STATUS_OFFSET) & USB_SIE_STATUS_VBUS_DETECTED_BITS) != 0u; }
    static bool pulled_up() { return (reg(USB_SIE_CTRL_OFFSET) & USB_SIE_CTRL_PULLUP_EN_BITS) != 0u; }
    static uint8_t address() { return static_cast<uint8_t>(reg(USB_ADDR_ENDP_OFFSET) & 0x7Fu); }
    /// The last start-of-frame number seen (a frame a millisecond while the host is awake).
    static uint16_t frame() { return static_cast<uint16_t>(reg(USB_SOF_RD_OFFSET) & 0x7FFu); }
    static uint32_t sie_status() { return reg(USB_SIE_STATUS_OFFSET); }
    /// The error flags of the SIE (CRC, bit stuff, overflow, timeout,
    /// data sequence) standing since init(): read, never cleared here (a
    /// read changes nothing, and no program-side verb writes the block).
    static uint32_t sie_errors() {
        constexpr uint32_t errors = USB_SIE_STATUS_DATA_SEQ_ERROR_BITS | USB_SIE_STATUS_RX_TIMEOUT_BITS |
                                    USB_SIE_STATUS_RX_OVERFLOW_BITS | USB_SIE_STATUS_BIT_STUFF_ERROR_BITS |
                                    USB_SIE_STATUS_CRC_ERROR_BITS;
        return reg(USB_SIE_STATUS_OFFSET) & errors;
    }
    /// The controller memory claimed so far; the vector moves it (a
    /// configuration, a bus reset): one load of its word.
    static uint32_t buffers_used() { return next_buffer_.load(); }

    // ---- the NAK latch, a bench instrument --------------------------------------------
    /// Arms or disarms the NAK latch of a configured data endpoint: armed,
    /// the controller sets the endpoint's bit in EP_STATUS_STALL_NAK at
    /// every NAK it answers there (bit 16 of the endpoint control word,
    /// 4.1.2.7.3, table 395). INTE leaves EP_STALL_NAK masked, so the bit
    /// raises no interrupt: it records only that the host was answered NAK
    /// at least once since the last take_nak_latch(). Nothing on the
    /// driver's own path reads it. Endpoints 1 to 15 of a configured
    /// session; a configuration rewrites the control word and disarms the
    /// latch. Main context: a read-modify-write of the control word the
    /// vector writes at a configuration, made inside the LineGuard, so the
    /// vector waits out those few instructions. False when the endpoint is
    /// not configured.
    static bool arm_nak_latch(uint8_t address, bool on) {
        constexpr uint32_t nak_bit = USB_DEVICE_DPRAM_EP1_IN_CONTROL_INTERRUPT_ON_NAK_BITS;
        const uint8_t n = usb_ep_number(address);
        const bool in = usb_ep_is_in(address);
        if (n == 0u || n >= endpoint_count) {
            return false;
        }
        LineGuard line;
        const uint32_t word = ep_control(n, in);
        if ((word & USB_DEVICE_DPRAM_EP1_IN_CONTROL_ENABLE_BITS) == 0u) {
            return false;
        }
        ep_control(n, in) = on ? (word | nak_bit) : (word & ~nak_bit);
        return true;
    }
    /// Whether the endpoint's NAK latch was set, cleared when it was: one
    /// load of EP_STATUS_STALL_NAK and, when the bit stood, one store of
    /// that bit alone through the CLEAR alias, as BUFF_STATUS is cleared.
    /// Any context: the driver never touches the register, so a program
    /// may take the latch from its own handler around the device's pass. A
    /// NAK answered between the load and the store finds the bit already
    /// set and is lost to the count: the latch says "at least one".
    [[gnu::always_inline]] static bool take_nak_latch(uint8_t address) {
        const uint32_t bit = 1u << (2u * usb_ep_number(address) + (usb_ep_is_in(address) ? 0u : 1u));
        if ((reg(USB_EP_STATUS_STALL_NAK_OFFSET) & bit) == 0u) {
            return false;
        }
        hw_clear(reg(USB_EP_STATUS_STALL_NAK_OFFSET), bit);
        return true;
    }

private:
    /// The buffer control word's bits the halt works with: one half's are the
    /// low sixteen, the other's the high (4.1.2.7.4); STALL and the buffer
    /// select's reset are the low half's alone.
    static constexpr uint16_t stall_bit = static_cast<uint16_t>(USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_STALL_BITS);
    static constexpr uint16_t available_bit = static_cast<uint16_t>(USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_AVAILABLE_0_BITS);
    static constexpr uint16_t full_bit = static_cast<uint16_t>(USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_FULL_0_BITS);
    static constexpr uint16_t length_bits = static_cast<uint16_t>(USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_LENGTH_0_BITS);
    static constexpr uint16_t reset_bufsel = static_cast<uint16_t>(1u << 12);

    /// The longest an abort waits for EP_ABORT_DONE, on the system timer.
    /// EP_ABORT_DONE rises at once on an idle endpoint and otherwise at the
    /// end of the transaction under way (4.1.4 gives no figure), so the
    /// bound is the longest full-speed transaction, counted in bit times
    /// at 12 Mb/s (USB 2.0 8.4, 7.1.18): a token of 35 bits, a turnaround
    /// of at most 18, a 64-byte data packet of 547 bits plus 89 of worst-
    /// case bit stuffing (one in six of the 536 between SYNC and EOP), a
    /// turnaround of 18 and a 19-bit handshake - 726 bit times, 60.5 us.
    /// The timer counts whole microseconds, so a difference of two reads
    /// is short of the time by less than one: a wait that gives up past
    /// freeze_us lasted more than freeze_us - 1. 200 us is three times the
    /// transaction, the margin for a turnaround a hub stretches.
    static constexpr uint32_t freeze_us = 200u;

    /// Whether a setup packet the vector has not taken stands (SIE_STATUS's
    /// SETUP_REC, cleared by take_events() when it reports it). One load.
    static bool setup_standing() { return (reg(USB_SIE_STATUS_OFFSET) & USB_SIE_STATUS_SETUP_REC_BITS) != 0u; }

    /// EP_ABORT_DONE awaited for every bit of `bits` (EP_ABORT already set),
    /// bounded at freeze_us on the system timer: false when it ran out,
    /// which is a fault the next report carries, the line pended so that it
    /// comes. The vector's.
    static bool abort_wait(uint32_t bits) {
        const uint32_t t0 = Timer::now_low();
        while ((reg(USB_EP_ABORT_DONE_OFFSET) & bits) != bits) {
            if (Timer::now_low() - t0 > freeze_us) {
                fault_.store(1u);
                pend();
                return false;
            }
        }
        return true;
    }

    /// The endpoint kept off the bus while its buffer control word changes
    /// hands: EP_ABORT, under which the controller ignores the word and NAKs,
    /// and EP_ABORT_DONE, which says the endpoint is idle (4.1.4's register
    /// list) - at once, or at the end of a transaction under way, the wait
    /// bounded in time (abort_wait()). Inside isr(), at a halt or its
    /// release alone. Erratum E2 makes EP_ABORT a trap on the B0 and B1
    /// steppings ("do not use"), so there the word is written with no
    /// freeze, and a packet taken in those few cycles may be offered twice
    /// or lost.
    static void freeze(uint8_t address, bool on) {
        if (can_abort_.load() == 0u) {
            return;
        }
        const uint32_t bit = 1u << (2u * usb_ep_number(address) + (usb_ep_is_in(address) ? 0u : 1u));
        if (!on) {
            hw_clear(reg(USB_EP_ABORT_OFFSET), bit);
            hw_clear(reg(USB_EP_ABORT_DONE_OFFSET), bit);
            return;
        }
        hw_set(reg(USB_EP_ABORT_OFFSET), bit);
        (void)abort_wait(bit);   // run out: the fault is recorded and pended
    }

    /**
     * A packet into the endpoint's buffer, which takes 8-, 16- and 32-bit
     * stores (4.1.2.7): whole words while four bytes remain, the rest as
     * bytes. The buffer is 64-byte aligned; the source is wherever the
     * caller's packet lies (a ring's run starts at any byte), so an aligned
     * source is read a word a load and any other a byte a load, the four
     * bytes assembled into the word in a register - the Cortex-M0+ faults
     * on an unaligned word load (ARMv6-M). The stores are volatile, so they
     * stay before the buffer control word's that offers them.
     */
    static void copy_in(uint32_t offset, std::span<const uint8_t> data) {
        volatile uint32_t* to = &dpram_word(offset);
        const uint8_t* from = data.data();
        size_t words = data.size() / 4u;
        const size_t tail = data.size() % 4u;
        if ((reinterpret_cast<uintptr_t>(from) & 3u) == 0u) {
            for (; words != 0u; --words, from += 4) {
                uint32_t w;
                memcpy(&w, __builtin_assume_aligned(from, 4), sizeof w);
                *to++ = w;
            }
        } else {
            for (; words != 0u; --words, from += 4) {
                *to++ = static_cast<uint32_t>(from[0]) | (static_cast<uint32_t>(from[1]) << 8) |
                        (static_cast<uint32_t>(from[2]) << 16) | (static_cast<uint32_t>(from[3]) << 24);
            }
        }
        volatile uint8_t* rest = reinterpret_cast<volatile uint8_t*>(to);
        for (size_t i = 0; i < tail; ++i) {
            rest[i] = from[i];
        }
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

    /// An IN endpoint's halt (the packet the host has not taken remembered,
    /// its bytes left in the buffer) and its release (that packet, or the one
    /// submitted meanwhile, offered at DATA0). Frozen.
    static void halt_in(uint8_t n, bool on) {
        const uint32_t was = buf_control(n, true);
        const bool halted = (was & stall_bit) != 0u;
        if (!halted) {
            in_held_[n] = (was & available_bit) != 0u;
            in_length_[n] = static_cast<uint16_t>(was & length_bits);
        }
        if (on) {
            buf_control(n, true) = stall_bit;
            return;
        }
        const bool held = in_held_[n];
        in_held_[n] = false;
        buf_control(n, true) = 0;
        pid_in_[n] = 0;
        if (held) {
            offer_in(n, in_length_[n]);
        }
    }

    /// An OUT endpoint's halt and release. A half that stands FULL has not
    /// been served (the service clears the bit) and is left as it is; the
    /// empty ones are withdrawn and counted, and offered again at the
    /// release from the half the stack expects next. With nothing standing
    /// full the two sides start over from half 0 and the controller's select
    /// is put there, as after a configuration; a packet served in this same
    /// pass may still lie there unread, and the stack reads it before the
    /// host, which waits for the request's status stage, can send another.
    /// Frozen.
    static void halt_out(uint8_t n, bool on) {
        const uint8_t halves = out_twin_[n] ? 2u : 1u;
        uint8_t full = 0;
        for (uint8_t half = 0; half < halves; ++half) {
            volatile uint16_t& control = buf_control_half(n, false, half);
            uint16_t word = control;
            if ((word & available_bit) != 0u) {
                out_held_[n] = static_cast<uint8_t>(out_held_[n] + 1u);
                word = 0;
            }
            if ((word & full_bit) != 0u) {
                ++full;
            }
            word = static_cast<uint16_t>(word & ~stall_bit);
            control = on && half == 0u ? static_cast<uint16_t>(word | stall_bit) : word;
        }
        if (on) {
            return;
        }
        pid_out_[n] = 0;
        if (out_twin_[n]) {
            if (full == 0u) {
                out_done_half_[n] = 0;
                out_fresh_[n] = true;
            }
            out_arm_half_[n] = static_cast<uint8_t>(out_done_half_[n] ^ (full & 1u));
        }
        const uint8_t held = out_held_[n];
        out_held_[n] = 0;
        for (uint8_t k = 0; k < held; ++k) {
            offer_out(n, max_packet);
        }
    }

    /// An IN buffer's control word without AVAILABLE - the length, FULL,
    /// the PID in turn, which it advances.
    static uint32_t in_word(uint8_t number, uint16_t length) {
        uint32_t word = static_cast<uint32_t>(length) | full_bit;
        if (pid_in_[number] != 0u) {
            word |= USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_PID_0_BITS;
        }
        pid_in_[number] ^= 1u;
        return word;
    }
    /// An OUT buffer's control word without AVAILABLE - the most it takes,
    /// the PID in turn, which it advances.
    static uint16_t out_word(uint8_t number, uint16_t max) {
        uint16_t word = max;
        if (pid_out_[number] != 0u) {
            word |= static_cast<uint16_t>(USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_PID_0_BITS);
        }
        pid_out_[number] ^= 1u;
        return word;
    }

    /// The IN buffer offered with the PID in turn.
    static void offer_in(uint8_t number, uint16_t length) { offer(buf_control(number, true), in_word(number, length)); }

    /// The OUT buffer, or the half in turn, offered for one packet.
    static void offer_out(uint8_t number, uint16_t max) {
        uint16_t word = out_word(number, max);
        if (out_twin_[number]) {
            // One half armed by its own 16-bit control, the other's left
            // to the controller (a whole-word write could re-arm a half
            // that completed a moment ago).
            const uint8_t half = out_arm_half_[number];
            out_arm_half_[number] ^= 1u;
            if (out_fresh_[number]) {
                // The controller's buffer select is internal and keeps its
                // last value across a reconfigure: the first offer after
                // one puts it back on buffer 0 (RESET_BUFSEL, cleared by
                // the transfer).
                out_fresh_[number] = false;
                word |= reset_bufsel;
            }
            offer_half(buf_control_half(number, false, half), word);
        } else {
            offer(buf_control(number, false), word);
        }
    }

    /// The two-step write of 4.1.2.7.1: the word without AVAILABLE, a
    /// few clk_usb periods, then AVAILABLE.
    static void offer(volatile uint32_t& control, uint32_t word) {
        control = word;
        for (uint8_t spins = 0; spins < 12u; ++spins) {
            __NOP();
        }
        control = word | USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_AVAILABLE_0_BITS;
    }

    // ----- endpoint zero's window, from SRAM (the file header) -------------
    // Each function below runs from .ram_text, not inlined into a caller in
    // flash and flattened so that nothing it calls is a call into flash: the
    // time from its first read of SETUP_REC to its take-back is its own
    // instructions at the SRAM's pace, never a cache line's fill. The
    // section is spelled `.ram_text.brio` and nothing is cloned, for the
    // COMDAT reason rp2040/flash.hpp gives for its own engine.

    /// Endpoint zero's hand-over: SETUP_REC read; `word` stored, a few
    /// clk_usb periods, `word | last` (4.1.2.7.1's two steps; `last` is
    /// AVAILABLE); SETUP_REC read again and the word cleared if it rose.
    [[gnu::section(".ram_text.brio"), gnu::noinline, gnu::noclone, gnu::flatten]]
    static UsbSubmit hand_over_control(volatile uint32_t& control, uint32_t word, uint32_t last) {
        if (setup_standing()) {
            return UsbSubmit::overtaken;
        }
        control = word;
        for (uint8_t spins = 0; spins < 12u; ++spins) {
            __NOP();
        }
        control = word | last;
        if (setup_standing()) {
            control = 0;   // no token can have taken it yet (the file header)
            return UsbSubmit::overtaken;
        }
        return UsbSubmit::offered;
    }

    /// stall_control()'s body: SETUP_REC read; the arm and both STALL bits;
    /// SETUP_REC read again and all three cleared if it rose.
    [[gnu::section(".ram_text.brio"), gnu::noinline, gnu::noclone, gnu::flatten]]
    static UsbSubmit stall_control_in_ram() {
        constexpr uint32_t arms = USB_EP_STALL_ARM_EP0_IN_BITS | USB_EP_STALL_ARM_EP0_OUT_BITS;
        if (setup_standing()) {
            return UsbSubmit::overtaken;
        }
        hw_set(reg(USB_EP_STALL_ARM_OFFSET), arms);
        buf_control(0, true) = stall_bit;
        buf_control(0, false) = stall_bit;
        if (setup_standing()) {
            buf_control(0, true) = 0;
            buf_control(0, false) = 0;
            hw_clear(reg(USB_EP_STALL_ARM_OFFSET), arms);
            return UsbSubmit::overtaken;
        }
        return UsbSubmit::offered;
    }

    /// One half of a double-buffered endpoint's control word (the RAM
    /// takes 16-bit accesses, 4.1.2.7).
    static volatile uint16_t& buf_control_half(uint8_t number, bool in, uint8_t half) {
        return *reinterpret_cast<volatile uint16_t*>(
            static_cast<uintptr_t>(usbctrl_dpram_base + 0x80u + 8u * number + (in ? 0u : 4u) + 2u * half));
    }
    static void offer_half(volatile uint16_t& control, uint16_t word) {
        control = word;
        for (uint8_t spins = 0; spins < 12u; ++spins) {
            __NOP();
        }
        control = static_cast<uint16_t>(word | USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_AVAILABLE_0_BITS);
    }

    /// The core's single-copy atomic width, rp2040/platform.hpp's
    /// atomic_width: the width of every shared word here.
    template <typename T, By by>
    using Word = SharedWord<T, by, 4>;
    // the vector's (a configuration, a bus reset), read by buffers_used()
    static inline Word<uint32_t, By::isr> next_buffer_{buffers_start};
    // the dispatch's (init()), read by the vector: the abort is usable
    static inline Word<uint8_t, By::main> can_abort_{0};
    // the vector's (a freeze() ran out: the next report says so), cleared
    // by init() while the line is off (the file header's hand-over)
    static inline Word<uint8_t, By::isr> fault_{0};
    // the drop instant and the raise, in the device's kernel ticks: the
    // dispatch's (and the device's init()), read by any main context
    static inline Word<uint32_t, By::main> dropped_at_{0};
    static inline Word<uint32_t, By::main> raised_at_{0};
    // main context alone (the lifecycle verbs): the pull-up is known off
    // the wire since the last stamp; false at boot, which cannot vouch
    static inline bool line_safe_ = false;
    // main context alone: the cold line (the file header), read at the
    // first cold_line(), ended by connect(true)
    enum class BootLine : uint8_t { unread, cold, raised };
    static inline BootLine boot_line_ = BootLine::unread;
    static inline bool out_twin_[endpoint_count]{};
    static inline bool out_fresh_[endpoint_count]{};
    static inline uint8_t out_arm_half_[endpoint_count]{};
    static inline uint8_t out_done_half_[endpoint_count]{};
    static inline uint8_t out_data_half_[endpoint_count]{};
    static inline uint32_t in_buffer_[endpoint_count]{};
    static inline uint32_t out_buffer_[endpoint_count]{};
    static inline uint16_t out_length_[endpoint_count]{};
    static inline uint16_t in_length_[endpoint_count]{};   // of the packet a halt holds back
    static inline bool in_held_[endpoint_count]{};         // a packet waits for the halt's release
    static inline uint8_t out_held_[endpoint_count]{};     // receptions that wait for it
    static inline uint8_t pid_in_[endpoint_count]{};
    static inline uint8_t pid_out_[endpoint_count]{};
};

static_assert(UsbEndpointController<Usb>);

} // namespace brio
