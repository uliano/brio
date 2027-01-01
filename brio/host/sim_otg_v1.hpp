/*
 * sim_otg_v1.hpp
 *
 * ST's USB OTG core, version 1, in device mode at full speed, made of RAM,
 * on the cable of the simulated host (brio/host/sim_usb_host.hpp): the
 * peripheral that brio/st/otg_v1.hpp drives, enumerated on a PC as it is on
 * a desk. Two things live here:
 *
 *   SimOtgV1    the core: its registers, its FIFOs, its endpoints; one model
 *               for both sizes and both revisions (SimOtgKind);
 *   SimOtg      the chip's table that puts the driver on it.
 *
 *     using Clock = brio::SimClock<96'000'000>;
 *     using Usb = brio::OtgV1<brio::SimOtg<>>;
 *     brio::SimOtgMachine::reset(Clock::hz, brio::sim_otg_fs, {.access = 8});
 *     brio::SimBus::handler(brio::SimOtgMachine::irq, [] { Device::isr_without_edges(); });
 *     ...                                                       // the device attached: the host sees D+ rise
 *     brio::SimOtgMachine::host().out(1, bytes, [](auto& t) { ... });
 *
 * The model is written from the manual (RM0383 Rev 4 chapter 22 unless
 * another is named) over the register descriptions the driver uses.
 *
 * TIME. The wire's is the host's. The core looks at an endpoint 27 bits into
 * the token, writes a received packet's entry at the packet's end and the
 * "transfer completed" entry at the end of its handshake. What software asks
 * and the core carries out by itself takes a time of its own, never none: a
 * flag that an entry's popping raises, a NAK, a disable, a flush.
 *
 * WHERE THE MANUAL IS SILENT, OR A MEASUREMENT ON AN STM32F411CE SAYS MORE
 * (docs/st/otg_v1.md):
 *  - the suspend: three milliseconds of silence to the early suspend and
 *    three more to the suspend (22.5.2, and measured: 6.007 ms), though the
 *    text of USBSUSP says three;
 *  - a bus reset ends a suspend and raises no WKUPINT (measured);
 *  - an OUT endpoint disabled outside the global OUT NAK never is, and the
 *    global OUT NAK never takes effect once the pull-up's fall has cut a
 *    packet short (both measured);
 *  - when the core sets endpoint 0's NAK at a SETUP: with the packet's data,
 *    as it counts STUPCNT down, or `nak_at_token`, with the token, as it
 *    clears the STALL;
 *  - what confirms the NAK of an IN endpoint (INEPNE): the store of SNAK by
 *    itself, or `nak_needs_token`, the next IN token;
 *  - who takes STPPCLK and GATEHCLK back at a resume: the core, which starts
 *    both clocks by itself (22.8), or `gates_stand`, the program, as the
 *    register's text has it (22.16.5), over clocks that run already;
 *  - the host's resume raises WKUPINT whoever asked for it first, as 22.5.2
 *    says of a resume from the host; no bench has seen one that follows the
 *    device's own signalling;
 *  - an address written between a setup packet and its status stage, which is
 *    when 22.17.5 has it written, answers from that stage's end;
 *  - a bus reset leaves EPENA and the address as they are, the worst a
 *    driver can find.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access with the clock gate
 * closed, narrower than a word, to a register or a field this size of the
 * core does not have, or during its soft reset; a device register reached
 * before device mode is in force; the pull-up raised with a turnaround under
 * the manual's least (table 132, and RM0090 table 213 for the OTG_HS) or
 * another speed; the receive FIFO popped when it is
 * empty, or its status read over a packet not yet taken out; a setup packet
 * that finds no room; a transmit FIFO written with no transfer to belong to,
 * past its room or past the transfer, or with another access in the middle
 * of a packet (ES0287 2.12.1, which also spoils the next word); two FIFOs
 * over one another or past the RAM; a transfer enabled with no packet, with
 * a size that is not whole packets, or changed while it runs; a disable the
 * chapter does not allow; the clocks stopped on a bus that is not suspended;
 * a resume driven outside a suspend or for a time the manual does not allow.
 *
 * WHAT IT DOES NOT DO: host mode, the ULPI transceiver, the core's own DMA,
 * isochronous endpoints, LPM.
 *
 * One machine, static; reset() first in every test.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <deque>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "host/sim_usb_host.hpp"
#include "st/otg_v1.hpp"
#include "st/regs/otg_v1.hpp"
#include "st/regs/otg_v1_f446.hpp"
#include "util/usb/device.hpp"

namespace brio {

/// Which core it is: its revision, its size, its endpoint numbers and its
/// RAM in words.
struct SimOtgKind {
    bool newer = false;
    bool high_speed = false;
    uint8_t endpoints = 4;
    uint16_t fifo_words = 320;

    constexpr bool operator==(const SimOtgKind&) const = default;
};
inline constexpr SimOtgKind sim_otg_fs{};
inline constexpr SimOtgKind sim_otg_hs{.newer = false, .high_speed = true, .endpoints = 6, .fifo_words = 1024};
inline constexpr SimOtgKind sim_otg_fs_newer{.newer = true, .high_speed = false, .endpoints = 6, .fifo_words = 320};
inline constexpr SimOtgKind sim_otg_hs_newer{.newer = true, .high_speed = true, .endpoints = 9, .fifo_words = 1024};

// =============================================================================
// The core
// =============================================================================

class SimOtgV1 {
public:
    using Regs = OtgV1Regs;
    using Newer = OtgV1F446Regs;
    using Pktsts = Regs::Pktsts;

    SimOtgV1() : regs_(Regs::block, "OTG") {}
    SimOtgV1(const SimOtgV1&) = delete;
    SimOtgV1& operator=(const SimOtgV1&) = delete;

    /// The registers as the driver sees them.
    Regs::Block<SimWord> block{};

    /// Who hears that D+ or the resume signalling moved: the host.
    void (*moved)(void*) = nullptr;
    void* self = nullptr;

    // ---- what a test may set after power_on() ----------------------------------
    /// Endpoint 0's NAK at the SETUP's token instead of its data's end.
    bool nak_at_token = false;
    /// INEPNE at the next IN token instead of by itself.
    bool nak_needs_token = false;
    /// The two bits of PCGCCTL left standing by the clocks' own start.
    bool gates_stand = false;
    /// A flag of GRSTCTL that never answers: AHBIDL never rises, CSRST,
    /// TXFFLSH or RXFFLSH never falls.
    enum class Stuck : uint8_t { no, idle, core, tx, rx } stuck = Stuck::no;
    /// Cycles from a packet's ACK to its FIFO's room in DTXFSTS and TXFE: the
    /// chapter does not say that XFRC waits for it.
    uint32_t room_late = 0;
    /// A flag of GINTSTS, or of GOTGINT, risen for a reason that is none of
    /// the bus's.
    void event(uint32_t gintsts, uint32_t gotgint = 0) {
        regs_.put(Regs::Gintsts::reg, regs_.get(Regs::Gintsts::reg) | gintsts);
        regs_.put(Regs::Gotgint::reg, regs_.get(Regs::Gotgint::reg) | gotgint);
    }

    /// The processor's Sleep, for a chip whose table left the core with no
    /// clock in it: deaf meanwhile, no token answered and no frame seen.
    void deaf(bool on) { deaf_ = on; }

    void power_on(uint32_t hz, const SimOtgKind& kind) {
        hz_ = hz;
        bit_ = hz / 12'000'000u;
        kind_ = kind;
        regs_ = SimRegisters(kind.newer ? Newer::block : Regs::block, "OTG");
        gate_ = false;
        padded_ = false;
        was_up_ = false;
        nak_at_token = nak_needs_token = gates_stand = woken_ = false;
        stuck = Stuck::no;
        room_late = 0;
        deaf_ = false;
        reset();
    }
    const SimOtgKind& kind() const { return kind_; }
    uint32_t bit() const { return bit_; }
    uint64_t ns(uint32_t n) const { return (uint64_t{hz_} * n + 999'999'999u) / 1'000'000'000u; }

    // ---- the table's hands ----------------------------------------------------

    void bus_clock(bool on) {
        if (gate_ && !on && pulled_up()) {
            breach("the bus clock closed with the pull-up on D+ still up, which nothing can then take down");
        }
        gate_ = on;
    }
    bool bus_clock() const { return gate_; }
    void pads() {
        padded_ = true;
        line_moved();
    }
    bool padded() const { return padded_; }
    /// The RCC's reset.
    void reset() {
        regs_.reset();
        if (!kind_.high_speed) {
            phy_chosen_ = true;
        } else {
            regs_.set(Regs::Gusbcfg::reg, Regs::Gusbcfg::physel, 0);
            regs_.put(Regs::Cid::reg, kind_.newer ? 0x2000u : 0x1100u);
            phy_chosen_ = false;
        }
        forced_at_ = SimBus::never;
        forced_ = false;
        core_reset_at_ = SimBus::never;
        idle_at_ = 0;
        session_ = false;
        se0_ = resuming_ = false;
        wakes_from_ = SimBus::never;
        fresh();
        line_moved();
    }

    // ---- the bus's side -------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!open(offset, bytes, "read")) {
            return 0;
        }
        if (offset >= Regs::Dfifo::reg.offset) {
            return pop_word();
        }
        if (offset == Regs::Grxstsp::reg.offset) {
            return pop_status();
        }
        disturb(offset);
        if (offset == Regs::Grxstsr::reg.offset) {
            return rx_.empty() || owed_ != 0u ? 0u : rx_.front().status;
        }
        refresh(offset);
        uint32_t value = regs_.software_read(offset);
        if (offset == Regs::Gccfg::reg.offset) {
            value |= gccfg_junk;
        }
        if (offset == Regs::Dcfg::reg.offset && SimBus::now() < dcfg_true_at_) {
            value ^= Regs::Dcfg::dad.of(0x55) | Regs::Dcfg::pfivl.of(2);   // ES0287 2.12.6
        }
        return value;
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!open(offset, bytes, "written")) {
            return;
        }
        if (offset >= Regs::Dfifo::reg.offset) {
            push_word(static_cast<uint8_t>((offset - Regs::Dfifo::reg.offset) / 0x1000u), value);
            return;
        }
        disturb(offset);
        if (!kind_.high_speed && ((value ^ reserved_fs(offset).stays) & reserved_fs(offset).mask) != 0u) {
            breach("offset " + std::to_string(offset) + " written with a bit the OTG_FS reserves");
        }
        if (offset == Regs::Gccfg::reg.offset) {
            if (((value ^ gccfg_junk) & 0xFFFFu) != 0u) {
                breach("GCCFG written with its reserved low half not as it was read");
            }
            value &= ~0xFFFFu;
        }
        const uint32_t was = word(offset);
        const uint32_t part = offset & 0x1Fu;
        const bool in = offset >= in_base && offset < in_base + 0x200u;
        const bool out = offset >= out_base && offset < out_base + 0x200u;
        const auto n = static_cast<uint8_t>(((offset - (in ? in_base : out_base)) & 0x1FFu) / 0x20u);
        if ((in || out) && part == 0x10u) {
            size_written(n, in, value);
        }
        if ((in || out) && part == 0u) {
            control_written(n, in, offset, value, was);
            return;
        }
        if (out && part == 0x08u) {
            value |= Regs::Doepint::reg.reset;   // a flag with no name, left as it is by a 0
        }
        regs_.software_write(offset, value, bytes);
        const uint32_t now = word(offset);
        const uint32_t rose = now & ~was;
        if (offset == Regs::Gusbcfg::reg.offset) {
            if (!kind_.high_speed) {
                regs_.set(Regs::Gusbcfg::reg, Regs::Gusbcfg::physel, 1);   // read-only there
            }
            if ((rose & Regs::Gusbcfg::fdmod.mask) != 0u) {
                forced_at_ = SimBus::now() + ns(25'000'000);
            } else if ((was & ~now & Regs::Gusbcfg::fdmod.mask) != 0u) {
                forced_at_ = SimBus::never;
                forced_ = false;
            }
        } else if (offset == Regs::Grstctl::reg.offset) {
            reset_written(was, value);
        } else if (offset == Regs::Gccfg::reg.offset || offset == Regs::Gotgctl::reg.offset) {
            session_moved();
            line_moved();
        } else if (offset == Regs::Dctl::reg.offset) {
            dctl_written(was, value);
        } else if (offset == Regs::Dcfg::reg.offset) {
            dcfg_true_at_ = SimBus::now() + ns(1'000);
            if (!setup_unanswered_) {
                answers_ = static_cast<uint8_t>(regs_.get(Regs::Dcfg::reg, Regs::Dcfg::dad));
            }
        } else if (offset == Regs::Pcgcctl::reg.offset) {
            clocks_written(rose, was & ~now);
        } else if (offset == Regs::Grxfsiz::reg.offset || offset == Regs::Dieptxf0::reg.offset ||
                   (offset >= Regs::Dieptxf::reg.offset && offset < Regs::Dieptxf::reg.offset + 0x40u)) {
            if (value != was && busy()) {
                breach("the FIFO map changed under a transfer that uses it");
            }
        }
    }

    uint64_t next() const {
        uint64_t at = std::min({forced_at_, core_reset_at_, tx_flush_at_, rx_flush_at_, gonak_at_, quiet_at_, phy_at_, enum_at_});
        for (const Later& l : later_) {
            at = std::min(at, l.at);
        }
        for (uint8_t n = 0; n < kind_.endpoints; ++n) {
            at = std::min({at, in_[n].nak_at, in_[n].off_at, out_[n].off_at});
            at = going_[n].until > SimBus::now() ? std::min(at, going_[n].until) : at;
        }
        return at;
    }

    void run() {
        const uint64_t now = SimBus::now();
        if (due(forced_at_, now)) {
            forced_ = true;
        }
        if (due(core_reset_at_, now)) {
            regs_.set(Regs::Grstctl::reg, Regs::Grstctl::csrst, 0);
            idle_at_ = now + 8u;
        }
        if (due(tx_flush_at_, now)) {
            const uint32_t f = regs_.get(Regs::Grstctl::reg, Regs::Grstctl::txfnum);
            for (uint32_t i = 0; i < tx_.size(); ++i) {
                if (f == 0x10u || f == i) {
                    tx_[i].clear();
                    going_[i] = {};
                }
            }
            regs_.set(Regs::Grstctl::reg, Regs::Grstctl::txfflsh, 0);
        }
        if (due(rx_flush_at_, now)) {
            if (owed_ != 0u) {
                breach("the receive FIFO flushed in the middle of a packet being read");
            }
            rx_.clear();
            owed_ = 0;
            regs_.set(Regs::Grstctl::reg, Regs::Grstctl::rxfflsh, 0);
        }
        if (due(gonak_at_, now)) {
            store({.status = Regs::Grxsts::pktsts.of(Pktsts::global_out_nak)});
        }
        if (due(enum_at_, now)) {
            regs_.set(Regs::Gintsts::reg, Regs::Gintsts::enumdne, 1);
            regs_.set(Regs::Dsts::reg, Regs::Dsts::enumspd, 3);
        }
        if (due(phy_at_, now) && suspended()) {
            regs_.set(Regs::Pcgcctl::reg, Regs::Pcgcctl::physusp, 1);
        }
        if (quiet_at_ <= now) {
            if (!early_) {
                early_ = true;
                quiet_at_ += 3u * ms();
                regs_.set(Regs::Gintsts::reg, Regs::Gintsts::esusp, 1);
            } else {
                quiet_at_ = SimBus::never;
                regs_.set(Regs::Gintsts::reg, Regs::Gintsts::usbsusp, 1);
                regs_.set(Regs::Dsts::reg, Regs::Dsts::suspsts, 1);
                woken_ = false;   // a stop that still stands stops them again
                if (regs_.has(Regs::Pcgcctl::reg, Regs::Pcgcctl::stppclk)) {
                    phy_at_ = now + ns(500);
                }
            }
        }
        // The flags popped entries raise, in their order.
        while (!later_.empty() && later_.front().at <= now) {
            const Later l = later_.front();
            later_.pop_front();
            if (l.kind == Pktsts::global_out_nak) {
                gonak_ = true;
                regs_.set(Regs::Dctl::reg, Regs::Dctl::gonsts, 1);
            } else if (l.kind == Pktsts::setup_done) {
                raise_out(l.n, Regs::Doepint::stup);
                enable(l.n, false, false);
            } else {
                raise_out(l.n, Regs::Doepint::xfrc);
                enable(l.n, false, false);
            }
        }
        for (uint8_t n = 0; n < kind_.endpoints; ++n) {
            if (due(in_[n].nak_at, now)) {
                nak_in_force(n);
            }
            if (due(in_[n].off_at, now)) {
                enable(n, true, false);
                in_[n].left = 0;
                raise_in(n, Regs::Diepint::epdisd);
            }
            if (due(out_[n].off_at, now)) {
                enable(n, false, false);
                raise_out(n, Regs::Doepint::epdisd);
            }
        }
    }

    /// The interrupt line: GINTSTS under GINTMSK, and GAHBCFG's gate.
    static bool raised(const void* self) {
        const auto* me = static_cast<const SimOtgV1*>(self);
        return me->gate_ && me->regs_.has(Regs::Gahbcfg::reg, Regs::Gahbcfg::gintmsk) &&
               (me->gintsts() & me->regs_.get(Regs::Gintmsk::reg)) != 0u;
    }

    // ---- the cable's side -----------------------------------------------------

    /// D+ held up by the transceiver: powered, on its pads, a session valid,
    /// the core a device, and no soft disconnect (22.3.3, 22.5.2).
    bool pulled_up() const {
        return padded_ && phy_chosen_ && regs_.has(Regs::Gccfg::reg, Regs::Gccfg::pwrdwn) && session_ &&
               regs_.has(Regs::Gusbcfg::reg, Regs::Gusbcfg::fdmod) && !regs_.has(Regs::Dctl::reg, Regs::Dctl::sdis);
    }
    bool drives_k() const { return pulled_up() && regs_.has(Regs::Dctl::reg, Regs::Dctl::rwusig); }

    void reset_begins() {
        se0_ = true;
        quiet_at_ = SimBus::never;
        clocks_wake();
        regs_.set(Regs::Dsts::reg, Regs::Dsts::suspsts, 0);
    }
    void reset_seen() {
        if (!alive()) {
            return;
        }
        regs_.set(Regs::Gintsts::reg, Regs::Gintsts::usbrst, 1);
        for (uint8_t n = 1; n < kind_.endpoints; ++n) {
            put(n, true, get(n, true) & ~Regs::Diepctl::usbaep.mask);
            put(n, false, get(n, false) & ~Regs::Doepctl::usbaep.mask);
        }
        taken_ = {};
        setup_open_ = false;
        setup_unanswered_ = false;
        since_reset_ = true;
    }
    void reset_ends() {
        se0_ = false;
        if (alive()) {
            enum_at_ = SimBus::now() + ns(5'000);
        }
        activity();
    }
    void resume_begins() {
        resuming_ = true;
        clocks_wake();
        quiet_at_ = SimBus::never;
        if (alive() && (suspended() || regs_.has(Regs::Dctl::reg, Regs::Dctl::rwusig))) {
            regs_.set(Regs::Gintsts::reg, Regs::Gintsts::wkupint, 1);
        }
        regs_.set(Regs::Dsts::reg, Regs::Dsts::suspsts, 0);
    }
    void resume_ends() {
        resuming_ = false;
        activity();
    }
    void sof(uint16_t frame) {
        if (hears()) {
            regs_.set(Regs::Dsts::reg, Regs::Dsts::fnsof, frame);
            regs_.set(Regs::Gintsts::reg, Regs::Gintsts::sof, 1);
        }
    }

    SimUsbAnswer token(SimUsbPid pid, uint8_t address, uint8_t endpoint) {
        taken_ = {};
        if (!hears() || answers_ != address || endpoint >= kind_.endpoints) {
            return SimUsbAnswer::none;
        }
        const uint8_t n = endpoint;
        if (pid == SimUsbPid::setup) {
            if (n != 0u) {
                return SimUsbAnswer::none;
            }
            put(0, true, get(0, true) & ~Regs::Diepctl::stall.mask);
            put(0, false, get(0, false) & ~Regs::Doepctl::stall.mask);
            if (nak_at_token) {
                nak_by_setup();
            }
            setup_token_at_ = SimBus::now();
            taken_ = {.on = true, .setup = true};
            return SimUsbAnswer::ack;
        }
        if (n == 0u && setup_open_) {
            setup_open_ = false;   // the setup stage is over: its entry (22.17.6)
            store({.status = Regs::Grxsts::pktsts.of(Pktsts::setup_done)});
        }
        const bool in = pid == SimUsbPid::in;
        const uint32_t c = get(n, in);
        if (n != 0u && (c & Regs::Diepctl::usbaep.mask) == 0u) {
            return SimUsbAnswer::none;
        }
        if (in && in_[n].nak_asked) {
            nak_in_force(n);   // sampled by the token
        }
        if ((c & Regs::Diepctl::stall.mask) != 0u) {
            return SimUsbAnswer::stall;
        }
        const bool enabled = (c & Regs::Diepctl::epena.mask) != 0u;
        if (naks(n, in) || (in && in_[n].disabling)) {
            return SimUsbAnswer::nak;
        }
        if (in) {
            const uint32_t size = in_size(n);
            if (!enabled || tx_[fifo_of(n)].size() < (size + 3u) / 4u) {
                raise_in(n, Regs::Diepint::ittxfe);
                return SimUsbAnswer::nak;
            }
            taken_ = {.on = true, .in = true, .n = n, .size = size};
            return SimUsbAnswer::data;
        }
        if (gonak_ || gonak_asked_) {
            return SimUsbAnswer::nak;
        }
        if (!enabled) {
            if (n == 0u) {
                raise_out(n, Regs::Doepint::otepdis);
            }
            return SimUsbAnswer::nak;
        }
        taken_ = {.on = true, .n = n};
        return SimUsbAnswer::ack;
    }

    bool in_overrun() { return false; }
    SimUsbPacket in_data() const {
        SimUsbPacket p;
        p.data1 = in_[taken_.n].data1;
        const auto& fifo = tx_[fifo_of(taken_.n)];
        for (uint32_t i = 0; i < taken_.size; ++i) {
            p.bytes.push_back(static_cast<uint8_t>(fifo[i / 4u] >> (8u * (i % 4u))));
        }
        return p;
    }
    void in_ends(bool acked) {
        if (!taken_.on) {
            return;
        }
        const Taken t = std::exchange(taken_, {});
        In& e = in_[t.n];
        if (acked) {
            auto& fifo = tx_[fifo_of(t.n)];
            const uint32_t words = std::min<uint32_t>((t.size + 3u) / 4u, static_cast<uint32_t>(fifo.size()));
            fifo.erase(fifo.begin(), fifo.begin() + words);
            going_[fifo_of(t.n)] = {.words = words, .until = SimBus::now() + room_late};
            e.data1 = !e.data1;
            e.left -= t.size;
            const uint32_t packets = tsiz(t.n, true, Regs::Dieptsiz::pktcnt) - 1u;
            set_tsiz(t.n, true, Regs::Dieptsiz::pktcnt, packets);
            if (t.n == 0u && t.size == 0u) {
                // A status stage: the address written before it holds now.
                setup_unanswered_ = false;
                answers_ = static_cast<uint8_t>(regs_.get(Regs::Dcfg::reg, Regs::Dcfg::dad));
            }
            if (packets == 0u) {
                enable(t.n, true, false);
                raise_in(t.n, Regs::Diepint::xfrc);
            }
        } else if (t.n == 0u) {
            raise_in(0, Regs::Diepint::toc);
        }
        after_transaction();
    }

    SimUsbAnswer out_data(bool data1, const std::vector<uint8_t>& bytes, bool sound) {
        if (!taken_.on || !alive() || !sound) {
            taken_ = {};
            after_transaction();
            return SimUsbAnswer::none;
        }
        const auto count = static_cast<uint32_t>(bytes.size());
        Entry e{.status = Regs::Grxsts::epnum.of(taken_.n) | Regs::Grxsts::bcnt.of(count) |
                          Regs::Grxsts::dpid.of(data1 ? 2u : 0u) |
                          Regs::Grxsts::pktsts.of(taken_.setup ? Pktsts::setup_data : Pktsts::out_data)};
        for (uint32_t i = 0; i < count; ++i) {
            if (i % 4u == 0u) {
                e.words.push_back(0);
            }
            e.words.back() |= uint32_t{bytes[i]} << (8u * (i % 4u));
        }
        const uint32_t room = regs_.get(Regs::Grxfsiz::reg, Regs::Grxfsiz::rxfd) - rx_used();
        if (taken_.setup) {
            if (count != 8u) {
                taken_ = {};
                return SimUsbAnswer::none;
            }
            if (room < 3u) {
                breach("a setup packet finds no room in the receive FIFO");
                taken_ = {};
                return SimUsbAnswer::none;
            }
            store(std::move(e));
            // One more than the count allows is taken all the same (22.17.6),
            // and the OTG_HS tells.
            const uint32_t left = regs_.get(Regs::Doeptsiz0::reg, Regs::Doeptsiz0::stupcnt);
            regs_.set(Regs::Doeptsiz0::reg, Regs::Doeptsiz0::stupcnt, left == 0u ? 0u : left - 1u);
            if (left == 0u && kind_.high_speed) {
                raise_out(0, Regs::Doepint::b2bstup);
            }
            nak_by_setup();
            in_[0].data1 = out_[0].data1 = true;
            setup_open_ = setup_unanswered_ = true;
            since_reset_ = false;
            setup_at_ = SimBus::now();
            return SimUsbAnswer::ack;
        }
        const uint8_t n = taken_.n;
        if (data1 != out_[n].data1) {
            taken_ = {};   // seen before: acknowledged, and nobody told
            after_transaction();
            return SimUsbAnswer::ack;
        }
        // The packet, its status, and the entry that may have to follow it;
        // ten words are kept for setup packets alone (22.17.6).
        if (room < e.words.size() + 2u + 10u) {
            taken_ = {};
            ++full_;
            after_transaction();
            return SimUsbAnswer::nak;
        }
        const uint32_t size = tsiz(n, false, Regs::Doeptsiz::xfrsiz);
        if (count > mps(n, false) || count > size) {
            breach("endpoint " + std::to_string(n) + ": a packet longer than its transfer has room for");
        }
        store(std::move(e));
        out_[n].data1 = !data1;
        set_tsiz(n, false, Regs::Doeptsiz::xfrsiz, size - std::min(count, size));
        const uint32_t packets = tsiz(n, false, Regs::Doeptsiz::pktcnt) - 1u;
        set_tsiz(n, false, Regs::Doeptsiz::pktcnt, packets);
        taken_.last = packets == 0u || count < mps(n, false);
        if (taken_.last) {
            put(n, false, get(n, false) | Regs::Doepctl::naksts.mask);
        }
        return SimUsbAnswer::ack;
    }
    void out_ends() {
        const Taken t = std::exchange(taken_, {});
        if (t.on && t.last && alive()) {
            store({.status = Regs::Grxsts::epnum.of(t.n) | Regs::Grxsts::pktsts.of(Pktsts::out_done)});
        }
        after_transaction();
    }

    // ---- what a test may ask or do --------------------------------------------

    /// A register as it stands, no access made.
    uint32_t look(const Register& r, uint8_t copy = 0) {
        const uint32_t offset = r.offset + uint32_t{copy} * r.repeat.stride;
        refresh(offset);
        return word(offset);
    }
    /// An endpoint's control register.
    uint32_t look_in(uint8_t n) const { return get(n, true); }
    uint32_t look_out(uint8_t n) const { return get(n, false); }
    bool in_flight() const { return taken_.on; }
    size_t tx_words(uint8_t fifo) const { return tx_[fifo].size(); }
    size_t rx_entries() const { return rx_.size(); }
    /// Packets the receive FIFO had no room for.
    unsigned full() const { return full_; }
    bool gonak() const { return gonak_; }
    /// A store of STALL made between a SETUP's token and its data: the
    /// chapter gives no way to know, and none to take it back.
    unsigned blind_stalls() const { return blind_stalls_; }
    /// An offer made in the same span, with `nak_at_token`.
    unsigned blind_offers() const { return blind_offers_; }
    /// The next words of a register's junk, for a test of the read-back.
    static constexpr uint32_t gccfg_junk = 0x5A3Cu;

private:
    static constexpr uint32_t in_base = Regs::Diepctl0::reg.offset;
    static constexpr uint32_t out_base = Regs::Doepctl0::reg.offset;

    struct Entry {
        uint32_t status = 0;
        std::vector<uint32_t> words{};
    };
    struct Later {
        uint64_t at;
        uint32_t kind;
        uint8_t n;
    };
    struct Taken {
        bool on = false;
        bool in = false;
        bool setup = false;
        uint8_t n = 0;
        uint32_t size = 0;
        bool last = false;
    };
    struct In {
        bool data1 = false;
        uint32_t left = 0;        ///< bytes of the transfer the host has not had
        uint32_t unwritten = 0;   ///< bytes of it not yet in the FIFO
        bool nak_asked = false;
        bool disabling = false;
        uint64_t nak_at = SimBus::never;
        uint64_t off_at = SimBus::never;
    };
    struct Out {
        bool data1 = false;
        uint64_t off_at = SimBus::never;
    };
    /// Words gone to the host whose room is not told yet.
    struct Going {
        uint32_t words = 0;
        uint64_t until = 0;
    };
    struct Reserved {
        uint32_t mask;
        uint32_t stays;
    };

    void breach(const std::string& what) const { regs_.breach(what); }
    static bool due(uint64_t& at, uint64_t now) {
        if (at > now) {
            return false;
        }
        at = SimBus::never;
        return true;
    }
    uint64_t ms() const { return hz_ / 1000u; }

    /// Everything a reset of the core leaves, its registers apart.
    void fresh() {
        for (auto& f : tx_) {
            f.clear();
        }
        going_ = {};
        rx_.clear();
        owed_ = 0;
        popping_.clear();
        later_.clear();
        in_ = {};
        out_ = {};
        taken_ = {};
        gonak_ = gonak_asked_ = cut_ = false;
        setup_open_ = setup_unanswered_ = false;
        answers_ = 0;
        since_reset_ = true;
        early_ = false;
        writing_ = none;
        spoil_ = false;
        blind_stalls_ = blind_offers_ = 0;
        full_ = 0;
        setup_token_at_ = setup_at_ = 0;
        dcfg_true_at_ = 0;
        tx_flush_at_ = rx_flush_at_ = gonak_at_ = quiet_at_ = phy_at_ = enum_at_ = SimBus::never;
    }

    // ---- the accesses ---------------------------------------------------------

    bool open(uint32_t offset, uint8_t bytes, const char* how) {
        if (!gate_) {
            breach(std::string("a register ") + how + " with its bus clock off");
            return false;
        }
        const std::string where = "offset " + std::to_string(offset);
        if (bytes != 4u) {
            breach(where + " " + how + " " + std::to_string(bytes) + " bytes wide");
        }
        if (!exists(offset)) {
            breach(where + " " + how + ", which this core does not have");
            return false;
        }
        if (regs_.has(Regs::Grstctl::reg, Regs::Grstctl::csrst) && offset != Regs::Grstctl::reg.offset) {
            breach(where + " " + how + " during the core's soft reset");
        }
        if (offset >= 0x800u && offset < Regs::Pcgcctl::reg.offset && offset != Regs::Dctl::reg.offset && !forced_) {
            breach(where + " " + how + " before device mode is in force");
        }
        return true;
    }
    /// The endpoints and the FIFOs past this size's, and the registers of
    /// the OTG_HS alone.
    bool exists(uint32_t offset) const {
        if (offset >= Regs::Dfifo::reg.offset) {
            return (offset - Regs::Dfifo::reg.offset) / 0x1000u < kind_.endpoints;
        }
        if (offset >= in_base && offset < out_base + 0x200u) {
            return (offset & 0x1FFu) / 0x20u < 16u && ((offset - (offset < out_base ? in_base : out_base)) / 0x20u) < kind_.endpoints;
        }
        if (offset >= Regs::Dieptxf::reg.offset && offset < Regs::Dieptxf::reg.offset + 0x40u) {
            return (offset - Regs::Dieptxf::reg.offset) / 4u + 1u < kind_.endpoints;
        }
        const bool high = offset == Regs::Dthrctl::reg.offset || offset == Regs::Deachint::reg.offset ||
                          offset == Regs::Deachintmsk::reg.offset || offset == Regs::Diepeachmsk1::reg.offset ||
                          offset == Regs::Doepeachmsk1::reg.offset;
        return kind_.high_speed || !high;
    }
    /// The bits 22.16 reserves on the OTG_FS where 35.12 gives the OTG_HS a
    /// field, and what they hold.
    static Reserved reserved_fs(uint32_t offset) {
        using R = Regs;
        if (offset >= in_base && offset < in_base + 0x200u) {
            switch (offset & 0x1Fu) {
                case 0x08: return {R::Diepint::ahberr.mask | R::Diepint::txfifoudrn.mask, 0};
                case 0x10: return {offset == in_base + 0x10u ? 0u : R::Dieptsiz::mcnt.mask, 0};
                case 0x14: return {~0u, 0};
                default: return {0, 0};
            }
        }
        if (offset >= out_base && offset < out_base + 0x200u) {
            switch (offset & 0x1Fu) {
                case 0x08: return {R::Doepint::ahberr.mask | R::Doepint::b2bstup.mask | R::Doepint::nyet.mask, 0};
                case 0x14: return {~0u, 0};
                default: return {0, 0};
            }
        }
        switch (offset) {
            case R::Gahbcfg::reg.offset: return {R::Gahbcfg::hbstlen.mask | R::Gahbcfg::dmaen.mask, 0};
            case R::Gusbcfg::reg.offset:
                return {R::Gusbcfg::phylpcs.mask | R::Gusbcfg::ulpifsls.mask | R::Gusbcfg::ulpiar.mask |
                            R::Gusbcfg::ulpicsm.mask | R::Gusbcfg::ulpievbusd.mask | R::Gusbcfg::ulpievbusi.mask |
                            R::Gusbcfg::tsdps.mask | R::Gusbcfg::pcci.mask | R::Gusbcfg::ptci.mask | R::Gusbcfg::ulpiipd.mask,
                        0};
            case R::Gintmsk::reg.offset: return {R::Gintmsk::fsuspm.mask, 0};
            case R::Gintsts::reg.offset: return {R::Gintsts::datafsusp.mask, 0};
            case R::Gccfg::reg.offset: return {R::Gccfg::i2cpaden.mask, 0};
            case R::Dcfg::reg.offset: return {R::Dcfg::perschivl.mask, R::Dcfg::perschivl.of(2)};
            case R::Diepmsk::reg.offset: return {R::Diepmsk::ahberrm.mask | R::Diepmsk::txfurm.mask, 0};
            case R::Doepmsk::reg.offset:
                return {R::Doepmsk::ahberrm.mask | R::Doepmsk::b2bstupm.mask | R::Doepmsk::nyetmsk.mask, 0};
            default: return {0, 0};
        }
    }
    /// A register by its offset, with no rule applied.
    uint32_t word(uint32_t offset) const { return regs_.get(page[offset >> 10], copy(offset)); }
    void word(uint32_t offset, uint32_t value) { regs_.put(page[offset >> 10], value, copy(offset)); }
    /// The block's words in pages of 256, each a register repeated.
    static constexpr Register page[]{{"", 0x000, 0, Regs::Cid::fields, {255, 4, 0}},
                                     {"", 0x400, 0, Regs::Cid::fields, {255, 4, 0}},
                                     {"", 0x800, 0, Regs::Cid::fields, {255, 4, 0}},
                                     {"", 0xC00, 0, Regs::Cid::fields, {255, 4, 0}}};
    static uint8_t copy(uint32_t offset) { return static_cast<uint8_t>((offset & 0x3FFu) / 4u); }

    /// The status bits brought up to date before a read.
    void refresh(uint32_t offset) {
        if (offset == Regs::Gintsts::reg.offset) {
            regs_.put(Regs::Gintsts::reg, gintsts());
        } else if (offset == Regs::Daint::reg.offset) {
            regs_.put(Regs::Daint::reg, daint());
        } else if (offset == Regs::Grstctl::reg.offset) {
            const bool idle = stuck != Stuck::idle && SimBus::now() >= idle_at_ && !regs_.has(Regs::Grstctl::reg, Regs::Grstctl::csrst);
            regs_.set(Regs::Grstctl::reg, Regs::Grstctl::ahbidl, idle ? 1u : 0u);
        } else if (offset >= in_base && offset < in_base + 0x200u) {
            const auto n = static_cast<uint8_t>((offset - in_base) / 0x20u);
            if ((offset & 0x1Fu) == 0u) {
                show_toggle(n, true);
            } else if ((offset & 0x1Fu) == 0x18u) {
                word(offset, room(fifo_of(n)));
            } else if ((offset & 0x1Fu) == 0x08u) {
                const uint32_t w = word(offset) & ~Regs::Diepint::txfe.mask;
                word(offset, w | (empty(n) ? Regs::Diepint::txfe.mask : 0u));
            }
        } else if (offset >= out_base && offset < out_base + 0x200u && (offset & 0x1Fu) == 0u) {
            show_toggle(static_cast<uint8_t>((offset - out_base) / 0x20u), false);
        }
    }
    /// DPID, the data PID the endpoint's next packet has; endpoint 0's
    /// registers do not show theirs.
    void show_toggle(uint8_t n, bool in) {
        if (n != 0u) {
            const bool data1 = in ? in_[n].data1 : out_[n].data1;
            put(n, in, (get(n, in) & ~Regs::Diepctl::eonum.mask) | Regs::Diepctl::eonum.of(data1 ? 1u : 0u));
        }
    }
    uint32_t gintsts() const {
        using G = Regs::Gintsts;
        uint32_t w = regs_.get(G::reg) & ~(G::cmod.mask | G::otgint.mask | G::rxflvl.mask | G::gonakeff.mask | G::iepint.mask | G::oepint.mask);
        w |= forced_ ? 0u : G::cmod.mask;
        w |= regs_.get(Regs::Gotgint::reg) != 0u ? G::otgint.mask : 0u;
        w |= !rx_.empty() || owed_ != 0u ? G::rxflvl.mask : 0u;
        w |= gonak_ ? G::gonakeff.mask : 0u;
        const uint32_t ends = daint() & regs_.get(Regs::Daintmsk::reg);
        w |= (ends & 0xFFFFu) != 0u ? G::iepint.mask : 0u;
        w |= (ends >> 16) != 0u ? G::oepint.mask : 0u;
        return w;
    }
    uint32_t daint() const {
        uint32_t w = 0;
        for (uint8_t n = 0; n < kind_.endpoints; ++n) {
            const bool in = (regs_.get(Regs::Diepint::reg, n) & ~Regs::Diepint::txfe.mask & regs_.get(Regs::Diepmsk::reg)) != 0u ||
                            (empty(n) && (regs_.get(Regs::Diepempmsk::reg) >> n & 1u) != 0u);
            const bool out = (regs_.get(Regs::Doepint::reg, n) & regs_.get(Regs::Doepmsk::reg)) != 0u;
            w |= (in ? 1u << n : 0u) | (out ? 0x10000u << n : 0u);
        }
        return w;
    }

    // ---- an endpoint's registers ------------------------------------------------

    static uint32_t ctl(uint8_t n, bool in) { return (in ? in_base : out_base) + 0x20u * n; }
    uint32_t get(uint8_t n, bool in) const { return word(ctl(n, in)); }
    void put(uint8_t n, bool in, uint32_t value) { word(ctl(n, in), value); }
    void enable(uint8_t n, bool in, bool on) {
        put(n, in, on ? get(n, in) | Regs::Diepctl::epena.mask : get(n, in) & ~(Regs::Diepctl::epena.mask | Regs::Diepctl::epdis.mask));
        if (in && !on) {
            in_[n].disabling = false;
        }
    }
    bool naks(uint8_t n, bool in) const { return (get(n, in) & Regs::Diepctl::naksts.mask) != 0u; }
    void raise_in(uint8_t n, const Field& f) { regs_.set(Regs::Diepint::reg, f, 1, n); }
    void raise_out(uint8_t n, const Field& f) { regs_.set(Regs::Doepint::reg, f, 1, n); }
    /// Endpoint 0's fields are narrower and stand at the same place.
    uint32_t tsiz(uint8_t n, bool in, const Field& f) const {
        const uint32_t w = word(ctl(n, in) + 0x10u);
        return f.in(n == 0u ? w & (Regs::Doeptsiz0::xfrsiz.mask | (in ? Regs::Dieptsiz0::pktcnt.mask : Regs::Doeptsiz0::pktcnt.mask)) : w);
    }
    void set_tsiz(uint8_t n, bool in, const Field& f, uint32_t value) {
        const uint32_t offset = ctl(n, in) + 0x10u;
        word(offset, (word(offset) & ~f.mask) | f.of(value));
    }
    uint32_t mps(uint8_t n, bool in) const {
        const uint32_t c = get(n, in);
        return n == 0u ? 64u >> (get(0, true) & 3u) : Regs::Diepctl::mpsiz.in(c);
    }
    uint32_t in_size(uint8_t n) const { return std::min(in_[n].left, mps(n, true)); }

    void size_written(uint8_t n, bool in, uint32_t) {
        const bool enabled = (get(n, in) & Regs::Diepctl::epena.mask) != 0u;
        if (enabled && !(n == 0u && !in && since_reset_)) {
            breach(name(n, in) + ": its transfer size written while it is enabled");
        }
    }
    static std::string name(uint8_t n, bool in) { return "endpoint " + std::to_string(n) + (in ? " IN" : " OUT"); }

    void control_written(uint8_t n, bool in, uint32_t offset, uint32_t value, uint32_t was) {
        using C = Regs::Diepctl;
        regs_.software_write(offset, value, 4);
        uint32_t now = word(offset) & ~(C::cnak.mask | C::snak.mask | C::sd0pid.mask | C::soddfrm.mask);
        put(n, in, now);
        const uint32_t fixed = n == 0u ? 0u : C::mpsiz.mask | C::eptyp.mask | C::usbaep.mask | (in ? C::txfnum.mask : 0u);
        if ((was & C::epena.mask) != 0u && ((was ^ now) & fixed) != 0u) {
            breach(name(n, in) + ": its size, type or FIFO changed while it is enabled");
        }
        if ((value & C::cnak.mask) != 0u && (value & C::snak.mask) != 0u) {
            breach(name(n, in) + ": CNAK and SNAK in one store");
        }
        if ((value & C::sd0pid.mask) != 0u) {
            (in ? in_[n].data1 : out_[n].data1) = false;
        }
        if ((value & C::soddfrm.mask) != 0u) {
            (in ? in_[n].data1 : out_[n].data1) = true;
        }
        if (n == 0u && (value & C::stall.mask) != 0u && (was & C::stall.mask) == 0u && in_setup()) {
            ++blind_stalls_;
        }
        if ((value & C::snak.mask) != 0u) {
            if (in) {
                in_[n].nak_asked = true;
                in_[n].nak_at = SimBus::never;
                if (!nak_needs_token && !(taken_.on && taken_.in && taken_.n == n)) {
                    in_[n].nak_at = SimBus::now() + ns(250);
                }
            } else {
                put(n, false, get(n, false) | C::naksts.mask);
            }
        }
        if ((value & C::epena.mask) != 0u && (was & C::epena.mask) == 0u) {
            begins(n, in);
        }
        if ((value & C::cnak.mask) != 0u) {
            if (n == 0u && in_setup() && nak_at_token) {
                ++blind_offers_;
            }
            put(n, in, get(n, in) & ~C::naksts.mask);
            if (in) {
                in_[n].nak_asked = false;
                in_[n].nak_at = SimBus::never;
                regs_.set(Regs::Diepint::reg, Regs::Diepint::inepne, 0, n);
            }
        }
        if ((value & C::epdis.mask) != 0u) {
            disable_asked(n, in, was, value);
        }
    }
    bool in_setup() const { return taken_.on && taken_.setup && setup_token_at_ > setup_at_; }

    /// EPENA set by software: the transfer its size register describes.
    void begins(uint8_t n, bool in) {
        const uint32_t size = tsiz(n, in, Regs::Dieptsiz::xfrsiz);
        const uint32_t packets = tsiz(n, in, Regs::Dieptsiz::pktcnt);
        const uint32_t most = mps(n, in);
        if (packets == 0u) {
            breach(name(n, in) + ": enabled with no packet to carry");
        }
        if (n != 0u && (get(n, in) & Regs::Diepctl::usbaep.mask) == 0u) {
            breach(name(n, in) + ": enabled while it is not active in the configuration");
        }
        if (in) {
            if (size > packets * most || (packets > 1u && size <= (packets - 1u) * most)) {
                breach(name(n, in) + ": a size its packets do not make");
            }
            if (!tx_[fifo_of(n)].empty()) {
                breach(name(n, in) + ": enabled over what another transfer left in its FIFO");
            }
            in_[n].left = in_[n].unwritten = size;
            check_map(fifo_of(n));
        } else if (n != 0u && size != packets * ((most + 3u) & ~3u)) {
            breach(name(n, in) + ": a size that is not its packets', each up to the word's boundary (22.17.6)");
        }
    }
    void disable_asked(uint8_t n, bool in, uint32_t was, uint32_t value) {
        using C = Regs::Diepctl;
        if ((was & C::epena.mask) == 0u) {
            breach(name(n, in) + ": disabled while it is not enabled");
            put(n, in, get(n, in) & ~C::epdis.mask);
            return;
        }
        if (!naks(n, in) && (value & C::snak.mask) == 0u) {
            breach(name(n, in) + ": disabled without its NAK");
        }
        if (in) {
            in_[n].disabling = true;
            if (!(taken_.on && taken_.in && taken_.n == n)) {
                in_[n].off_at = SimBus::now() + ns(500);
            }
        } else if (gonak_ && !held()) {
            out_[n].off_at = SimBus::now() + ns(500);
        } else if (!gonak_) {
            breach(name(n, in) + ": disabled outside the global OUT NAK, which never ends");
        }
    }
    void nak_in_force(uint8_t n) {
        in_[n].nak_asked = false;
        in_[n].nak_at = SimBus::never;
        put(n, true, get(n, true) | Regs::Diepctl::naksts.mask);
        raise_in(n, Regs::Diepint::inepne);
    }
    void nak_by_setup() {
        in_[0].nak_asked = false;
        in_[0].nak_at = SimBus::never;
        put(0, true, get(0, true) | Regs::Diepctl::naksts.mask);
        put(0, false, get(0, false) | Regs::Doepctl::naksts.mask);
    }
    /// What waited for the end of a transaction.
    void after_transaction() {
        settle_in();
        if (gonak_asked_ && gonak_at_ == SimBus::never && !gonak_written_ && !cut_) {
            gonak_written_ = true;
            gonak_at_ = SimBus::now() + ns(200);
        }
        flushes();
    }
    void settle_in() {
        for (uint8_t n = 0; n < kind_.endpoints; ++n) {
            In& e = in_[n];
            if (e.nak_asked && e.nak_at == SimBus::never && !nak_needs_token) {
                e.nak_at = SimBus::now() + ns(100);
            }
            if (e.disabling && e.off_at == SimBus::never) {
                e.off_at = SimBus::now() + ns(500);
            }
        }
    }

    // ---- the FIFOs --------------------------------------------------------------

    uint8_t fifo_of(uint8_t n) const {
        return n == 0u ? uint8_t{0} : static_cast<uint8_t>(Regs::Diepctl::txfnum.in(get(n, true)));
    }
    struct Range {
        uint32_t from;
        uint32_t to;
    };
    Range region(uint8_t f) const {
        const uint32_t w = f == 0u ? regs_.get(Regs::Dieptxf0::reg) : word(Regs::Dieptxf::reg.offset + 4u * (f - 1u));
        return {w & 0xFFFFu, (w & 0xFFFFu) + (w >> 16)};
    }
    uint32_t room(uint8_t f) const {
        const Range r = region(f);
        const uint32_t depth = r.to - r.from;
        return depth - std::min(depth, held_words(f));
    }
    uint32_t held_words(uint8_t f) const {
        return static_cast<uint32_t>(tx_[f].size()) + (SimBus::now() < going_[f].until ? going_[f].words : 0u);
    }
    /// TXFE's level, completely or half empty (GAHBCFG.TXFELVL).
    bool empty(uint8_t n) const {
        const uint8_t f = fifo_of(n);
        const Range r = region(f);
        return regs_.has(Regs::Gahbcfg::reg, Regs::Gahbcfg::txfelvl) ? held_words(f) == 0u : 2u * held_words(f) <= r.to - r.from;
    }
    uint32_t rx_used() const {
        uint32_t words = owed_;
        for (const Entry& e : rx_) {
            words += 1u + static_cast<uint32_t>(e.words.size());
        }
        return words;
    }
    /// The FIFOs in use lie apart from each other and inside the RAM.
    void check_map(uint8_t f) const {
        const Range mine = region(f);
        if (mine.to - mine.from < 16u) {
            breach("transmit FIFO " + std::to_string(f) + " under the sixteen words 22.16.2 asks");
        }
        if (mine.to > kind_.fifo_words) {
            breach("transmit FIFO " + std::to_string(f) + " past the end of the RAM");
        }
        if (mine.from < regs_.get(Regs::Grxfsiz::reg)) {
            breach("transmit FIFO " + std::to_string(f) + " over the receive FIFO");
        }
        for (uint8_t n = 0; n < kind_.endpoints; ++n) {
            const uint8_t o = fifo_of(n);
            const bool used = n == 0u || (get(n, true) & Regs::Diepctl::usbaep.mask) != 0u;
            if (used && o != f) {
                const Range r = region(o);
                if (mine.from < r.to && r.from < mine.to) {
                    breach("transmit FIFOs " + std::to_string(f) + " and " + std::to_string(o) + " over one another");
                }
            }
        }
    }
    void store(Entry e) {
        if (rx_used() + 1u + e.words.size() > regs_.get(Regs::Grxfsiz::reg)) {
            breach("the receive FIFO has no room for an entry of its own");
        }
        rx_.push_back(std::move(e));
    }
    uint32_t pop_status() {
        disturb(Regs::Grxstsp::reg.offset);
        if (owed_ != 0u) {
            breach("the receive status popped with " + std::to_string(owed_) + " words of the last packet still there");
        }
        if (rx_.empty()) {
            breach("the receive status popped from an empty FIFO");
            return 0;
        }
        const Entry e = std::move(rx_.front());
        rx_.pop_front();
        popping_.assign(e.words.begin(), e.words.end());
        owed_ = static_cast<uint32_t>(popping_.size());
        const uint32_t kind = Regs::Grxsts::pktsts.in(e.status);
        if (kind == Pktsts::global_out_nak || kind == Pktsts::out_done || kind == Pktsts::setup_done) {
            later_.push_back({SimBus::now() + 6u, kind, static_cast<uint8_t>(Regs::Grxsts::epnum.in(e.status))});
        }
        return e.status;
    }
    uint32_t pop_word() {
        disturb(Regs::Dfifo::reg.offset);
        if (owed_ == 0u) {
            breach("the receive FIFO read past its packet");
            return 0;
        }
        const uint32_t w = popping_.front();
        popping_.pop_front();
        --owed_;
        return w;
    }
    void push_word(uint8_t n, uint32_t value) {
        if (writing_ != none && writing_ != n) {
            disturb(Regs::Dfifo::reg.offset);
        }
        In& e = in_[n];
        const uint8_t f = fifo_of(n);
        if ((get(n, true) & Regs::Diepctl::epena.mask) == 0u || e.unwritten == 0u) {
            breach(name(n, true) + ": a word for its FIFO that no transfer asks for");
        }
        if (room(f) == 0u) {
            breach(name(n, true) + ": a word more than its FIFO holds");
            return;
        }
        if (spoil_) {
            spoil_ = false;
            value ^= 0xFFFF'FFFFu;   // ES0287 2.12.1: the next word is not what was written
        }
        tx_[f].push_back(value);
        const uint32_t bytes = std::min(4u, e.unwritten);
        e.unwritten -= bytes;
        set_tsiz(n, true, Regs::Dieptsiz::xfrsiz, e.unwritten);
        const uint32_t done = e.left - e.unwritten;
        writing_ = e.unwritten == 0u || done % mps(n, true) == 0u ? none : n;
    }
    /// Any other access while a packet is being written.
    void disturb(uint32_t offset) {
        if (writing_ != none) {
            breach("offset " + std::to_string(offset) + " reached in the middle of a packet written to transmit FIFO " +
                   std::to_string(writing_) + " (ES0287 2.12.1)");
            spoil_ = true;
        }
    }
    bool busy() const {
        for (uint8_t n = 0; n < kind_.endpoints; ++n) {
            if ((get(n, true) & Regs::Diepctl::epena.mask) != 0u && !naks(n, true) && pulled_up() && !se0_ && n != 0u) {
                return true;
            }
        }
        return false;
    }

    // ---- the other stores ---------------------------------------------------------

    void reset_written(uint32_t was, uint32_t value) {
        using R = Regs::Grstctl;
        const bool idle = stuck != Stuck::idle && SimBus::now() >= idle_at_;
        const uint32_t asked = value & (R::csrst.mask | R::rxfflsh.mask | R::txfflsh.mask) & ~was;
        if (asked != 0u && !idle) {
            breach("GRSTCTL: an order given while the AHB master is not idle");
        }
        if ((was & R::txfflsh.mask) != 0u && ((was ^ value) & R::txfnum.mask) != 0u) {
            breach("GRSTCTL.TXFNUM changed under a flush");
        }
        if ((asked & R::csrst.mask) != 0u) {
            // Every register but the PHY's choice, what forces the mode, the
            // transceiver's and the clocks' (22.16.2; the glue is ST's own).
            const uint32_t usb = regs_.get(Regs::Gusbcfg::reg);
            const uint32_t glue = regs_.get(Regs::Gccfg::reg);
            const uint32_t clocks = regs_.get(Regs::Pcgcctl::reg);
            const uint32_t speed = regs_.get(Regs::Dcfg::reg, Regs::Dcfg::dspd);
            const uint32_t id = regs_.get(Regs::Cid::reg);
            regs_.reset();
            regs_.put(Regs::Gusbcfg::reg, usb);
            regs_.put(Regs::Gccfg::reg, glue);
            regs_.put(Regs::Pcgcctl::reg, clocks);
            regs_.set(Regs::Dcfg::reg, Regs::Dcfg::dspd, speed);
            regs_.put(Regs::Cid::reg, id);
            regs_.set(R::reg, R::csrst, 1);
            fresh();
            phy_chosen_ = !kind_.high_speed || (usb & Regs::Gusbcfg::physel.mask) != 0u;
            session_moved();
            core_reset_at_ = stuck == Stuck::core ? SimBus::never : SimBus::now() + ns(1'000);
            line_moved();
            return;
        }
        if ((asked & R::txfflsh.mask) != 0u) {
            // 22.16.2: not while the core may be reading the FIFO, which a
            // NAK in force rules out.
            const uint32_t f = R::txfnum.in(value);
            for (uint8_t n = 0; n < kind_.endpoints; ++n) {
                const bool read = (get(n, true) & Regs::Diepctl::epena.mask) != 0u && !naks(n, true) && alive() && !se0_ &&
                                  (n == 0u ? !since_reset_ : (get(n, true) & Regs::Diepctl::usbaep.mask) != 0u);
                if (read && (f == 0x10u || f == fifo_of(n))) {
                    breach(name(n, true) + ": its FIFO flushed while the core may be sending from it");
                }
            }
        }
        flushes();
    }
    /// Eight clocks of the slower of the two domains, from the end of the
    /// transaction under way.
    void flushes() {
        using R = Regs::Grstctl;
        const uint64_t at = SimBus::now() + 8u * std::max(1u, hz_ / 48'000'000u);
        if (held() || taken_.on) {
            return;
        }
        if (regs_.has(R::reg, R::txfflsh) && tx_flush_at_ == SimBus::never && stuck != Stuck::tx) {
            tx_flush_at_ = at;
        }
        if (regs_.has(R::reg, R::rxfflsh) && rx_flush_at_ == SimBus::never && stuck != Stuck::rx) {
            rx_flush_at_ = at;
        }
    }

    void dctl_written(uint32_t was, uint32_t value) {
        using D = Regs::Dctl;
        const uint32_t now = regs_.get(D::reg);
        regs_.put(D::reg, now & ~(D::sginak.mask | D::cginak.mask | D::sgonak.mask | D::cgonak.mask));
        if ((value & D::sgonak.mask) != 0u) {
            if (gonak_ || gonak_asked_) {
                breach("DCTL.SGONAK set over a global OUT NAK that stands");
            }
            gonak_asked_ = true;
            gonak_written_ = false;
            if (!taken_.on && !held() && !cut_) {
                gonak_written_ = true;
                gonak_at_ = SimBus::now() + ns(200);
            }
        }
        if ((value & D::cgonak.mask) != 0u) {
            gonak_ = gonak_asked_ = false;
            gonak_at_ = SimBus::never;
            regs_.set(D::reg, D::gonsts, 0);
        }
        const uint32_t moved_bits = was ^ now;
        if ((moved_bits & D::rwusig.mask) != 0u) {
            if ((now & D::rwusig.mask) != 0u) {
                if (!suspended()) {
                    breach("the resume signalling driven outside a suspend");
                }
                regs_.set(Regs::Dsts::reg, Regs::Dsts::suspsts, 0);
                wakes_from_ = SimBus::now();
            } else if (wakes_from_ != SimBus::never && !se0_) {
                const uint64_t lasted = SimBus::now() - wakes_from_;
                if (lasted < ms() || lasted > 15u * ms()) {
                    breach("the resume signalling driven for less than 1 ms or more than 15");
                }
                wakes_from_ = SimBus::never;
            }
            line_moved();
        }
        if ((moved_bits & D::sdis.mask) != 0u) {
            line_moved();
        }
    }

    // ---- the line, the suspend, the clocks ------------------------------------------

    bool suspended() const { return regs_.has(Regs::Dsts::reg, Regs::Dsts::suspsts); }
    /// The PHY's clock stopped or HCLK gated: the register interface alone
    /// runs (22.8).
    bool held() const {
        return !woken_ &&
               (regs_.get(Regs::Pcgcctl::reg) & (Regs::Pcgcctl::stppclk.mask | Regs::Pcgcctl::gatehclk.mask)) != 0u;
    }
    bool alive() const {
        return gate_ && forced_ && phy_chosen_ && pulled_up() && !held() && !regs_.has(Regs::Grstctl::reg, Regs::Grstctl::csrst);
    }
    bool hears() {
        if (deaf_) {
            return false;
        }
        activity();
        return alive() && !se0_ && !resuming_;
    }
    void activity() {
        early_ = false;
        quiet_at_ = alive() && !se0_ && !resuming_ ? SimBus::now() + 3u * ms() : SimBus::never;
    }
    void clocks_written(uint32_t rose, uint32_t fell) {
        using P = Regs::Pcgcctl;
        if ((rose & (P::stppclk.mask | P::gatehclk.mask)) != 0u && !suspended() && pulled_up()) {
            breach("the core's clocks stopped on a bus that is not suspended");
        }
        if ((rose & P::stppclk.mask) != 0u) {
            phy_at_ = SimBus::now() + ns(500);
        }
        if ((regs_.get(P::reg) & (P::stppclk.mask | P::gatehclk.mask)) == 0u) {
            woken_ = false;
        }
        if ((fell & P::stppclk.mask) != 0u) {
            phy_at_ = SimBus::never;
            regs_.set(P::reg, P::physusp, 0);
        }
    }
    /// The core starts its clocks again by itself (22.8).
    void clocks_wake() {
        using P = Regs::Pcgcctl;
        phy_at_ = SimBus::never;
        woken_ = gates_stand;
        regs_.put(P::reg, regs_.get(P::reg) &
                              ~(gates_stand ? P::physusp.mask : P::stppclk.mask | P::gatehclk.mask | P::physusp.mask));
    }
    void session_moved() {
        const bool now = kind_.newer
                             ? (regs_.get(Newer::Gotgctl::reg) & (Newer::Gotgctl::bvaloen.mask | Newer::Gotgctl::bvaloval.mask)) ==
                                       (Newer::Gotgctl::bvaloen.mask | Newer::Gotgctl::bvaloval.mask) &&
                                   !regs_.has(Newer::Gccfg::reg, Newer::Gccfg::vbden)
                             : regs_.has(Regs::Gccfg::reg, Regs::Gccfg::novbussens);
        if (now && !session_) {
            regs_.set(Regs::Gintsts::reg, Regs::Gintsts::srqint, 1);
        }
        session_ = now;
        regs_.set(Regs::Gotgctl::reg, Regs::Gotgctl::bsvld, now ? 1u : 0u);
    }
    /// Whether a TRDT is one the manual allows at this HCLK: at least table
    /// 132's, its rows by the rate they start at in tens of kHz; on the OTG_HS
    /// at least table 213's too (RM0090 35.12.2), which has one row, 0x9 from
    /// 30 MHz. Below 14.2 MHz no value is.
    bool turns_in_time(uint32_t trdt) const {
        constexpr uint32_t from[] = {3200, 2750, 2400, 2180, 2000, 1850, 1720, 1600, 1500, 1420};
        if (kind_.high_speed && hz_ >= 30'000'000u && trdt < 0x9u) {
            return false;
        }
        for (uint32_t i = 0; i < 10u; ++i) {
            if (hz_ >= from[i] * 10'000u) {
                return trdt >= 6u + i;
            }
        }
        return false;
    }
    void line_moved() {
        const bool up = pulled_up();
        if (up != was_up_) {
            was_up_ = up;
            if (up) {
                if (!turns_in_time(regs_.get(Regs::Gusbcfg::reg, Regs::Gusbcfg::trdt))) {
                    breach("GUSBCFG.TRDT is under the manual's least for this core and this AHB");
                }
                if (regs_.get(Regs::Dcfg::reg, Regs::Dcfg::dspd) != 3u) {
                    breach("DCFG.DSPD is not full speed on the internal PHY");
                }
                if (!forced_) {
                    breach("the pull-up raised before device mode is in force");
                }
                activity();
            } else {
                quiet_at_ = SimBus::never;
                early_ = false;
                enum_at_ = SimBus::never;
                regs_.set(Regs::Dsts::reg, Regs::Dsts::suspsts, 0);
                if (taken_.on) {
                    // Cut short: the receiving half waits for its end, and
                    // writes no pattern of a global OUT NAK any more.
                    cut_ = cut_ || !taken_.in;
                    taken_ = {};
                    settle_in();
                    flushes();
                }
                se0_ = resuming_ = false;
            }
        }
        if (moved != nullptr) {
            moved(self);
        }
    }

    static constexpr uint8_t none = 0xFF;

    SimOtgKind kind_{};
    SimRegisters regs_;
    std::array<std::deque<uint32_t>, 16> tx_{};
    std::array<Going, 16> going_{};
    std::deque<Entry> rx_{};
    std::deque<uint32_t> popping_{};
    uint32_t owed_ = 0;   ///< words of the packet whose status was popped
    std::deque<Later> later_{};
    std::array<In, 16> in_{};
    std::array<Out, 16> out_{};
    Taken taken_{};
    uint32_t hz_ = 48'000'000;
    uint32_t bit_ = 4;
    bool gate_ = false;
    bool padded_ = false;
    bool phy_chosen_ = true;
    bool forced_ = false;
    bool session_ = false;
    bool was_up_ = false;
    bool se0_ = false;
    bool resuming_ = false;
    bool early_ = false;
    bool deaf_ = false;
    bool gonak_ = false;
    bool gonak_asked_ = false;
    bool gonak_written_ = false;
    bool cut_ = false;            ///< a reception the pull-up's fall cut short
    bool setup_open_ = false;     ///< a setup packet whose stage no token has ended
    bool setup_unanswered_ = false;   ///< a setup packet whose IN status has not gone
    uint8_t answers_ = 0;         ///< the address in effect
    bool since_reset_ = true;     ///< no setup packet since the last bus reset
    bool spoil_ = false;
    uint8_t writing_ = none;      ///< the FIFO a packet is being written to
    unsigned blind_stalls_ = 0;
    unsigned blind_offers_ = 0;
    unsigned full_ = 0;
    uint64_t setup_token_at_ = 0;
    uint64_t setup_at_ = 0;
    uint64_t dcfg_true_at_ = 0;
    uint64_t idle_at_ = 0;
    uint64_t forced_at_ = SimBus::never;
    uint64_t core_reset_at_ = SimBus::never;
    uint64_t tx_flush_at_ = SimBus::never;
    uint64_t rx_flush_at_ = SimBus::never;
    uint64_t gonak_at_ = SimBus::never;
    uint64_t quiet_at_ = SimBus::never;
    uint64_t phy_at_ = SimBus::never;
    bool woken_ = false;   ///< the clocks run over bits that still ask them to stop
    uint64_t enum_at_ = SimBus::never;
    uint64_t wakes_from_ = SimBus::never;
};

/// The host on this core's cable.
using SimOtgHost = SimUsbHostOf<SimOtgV1>;

// =============================================================================
// The chip's table
// =============================================================================

/// The simulated chip's one core with its host, and what a test may order of
/// the chip around it.
struct SimOtgMachine : SimChip {
    static SimOtgV1& model() {
        static SimOtgV1 the{};
        return the;
    }
    static SimOtgHost& host() {
        static SimOtgHost the{model()};
        return the;
    }

    static constexpr uint8_t irq = 67;
    static inline BootCause cause = BootCause::software;

    /// The machine at time zero: the core, the host and its cable on the bus.
    static void reset(uint32_t hz, const SimOtgKind& kind = sim_otg_fs, const SimPace& pace = {}) {
        SimChip::reset(pace);
        cause = BootCause::software;
        model().moved = nullptr;
        model().power_on(hz, kind);
        host().power_on(hz);
        SimBus::attach(model(), &model().block, sizeof model().block);
        SimBus::attach(host());
        SimBus::wire(irq, &SimOtgV1::raised, &model());
    }
};

/// The table. `tag` makes a type of its own, and with it a driver whose
/// static state is fresh, as after a boot.
template <int tag = 0, SimOtgKind kind = sim_otg_fs>
struct SimOtg : SimOtgMachine {
    static constexpr bool present = true;
    static constexpr SimOtgKind core = kind;
    using Regs = std::conditional_t<kind.newer, OtgV1F446Regs, OtgV1Regs>;

    static OtgV1Regs::Block<Word>& regs() { return model().block; }

    static constexpr bool high_speed_core = kind.high_speed;
    static constexpr uint8_t endpoints = kind.endpoints;
    static constexpr uint16_t fifo_words = kind.fifo_words;

    static void bus_clock(bool on) {
        SimBus::idle();
        model().bus_clock(on);
    }
    static bool bus_clock() {
        SimBus::idle();
        return model().bus_clock();
    }
    static void reset() {
        SimBus::idle();
        model().reset();
    }
    static void pads() {
        SimBus::idle();
        model().pads();
    }
    static void spin(uint32_t cycles) { SimBus::advance(cycles); }
    static BootCause boot_cause() { return cause; }

    template <typename Clock>
    static consteval bool clock_serves() {
        return true;
    }
    template <typename Clock>
    static constexpr uint32_t bus_hz = Clock::hz;
};

static_assert(OtgV1Chip<SimOtg<>>);
static_assert(OtgV1Chip<SimOtg<0, sim_otg_hs_newer>>);

} // namespace brio
