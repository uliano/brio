/*
 * sim_wch_usart_v1.hpp
 *
 * The USART of WCH's CH32 parts, version 1, made of RAM: a model of the block
 * written from its manual, on the simulated bus and on simulated wires
 * (brio/host/sim_bus.hpp, sim_pads.hpp). SimWchUsartV1 is one instance;
 * SimWchUsart is the chip's table over three of them, what
 * brio/wch/usart_v1.hpp asks of a family, so the driver runs on it as it
 * stands:
 *
 *     using A = brio::WchUsartV1<brio::SimWchUsart, 1>;   // any verb of the resource
 *     brio::SimWchUsart::reset();                         // the machine at time zero
 *     brio::SimPads::join({'A', 9}, {'A', 10});           // a wire from TX to RX
 *     brio::SimBus::handler(A::irq, [] { (void)Port::isr(); });
 *
 * CH32FV2x_V3xRM chapter 18 is the source, and the section numbers are its.
 * A behaviour taken from a measurement on a chip, or assumed where the manual
 * is silent, says so; where a test may want the other answer it has a switch.
 *
 * TIME is the core's cycle (SimBus). A bit lasts BRR periods of the bus clock
 * (18.3), and need not be a whole number of cycles, so each edge of a frame is
 * counted from the frame's start and not from the edge before. What goes out is
 * levels on a pad; what comes in is the edges the pad saw, and a frame's
 * samples are read out of them.
 *
 * WHAT IS ASSUMED. The manual does not say when a bit is sampled: here three
 * times, at the eighth, the ninth and the tenth of its sixteen steps, the
 * majority deciding and a disagreement being NE; a start bit is one if it still
 * is low there. Nor when a character is told: here at the end of its first stop
 * bit, or `told_late` behind it.
 *
 * What it does: words of 8 and 9 bits with their parity, the four stop codes;
 * one data register each way; every flag with the sequence that clears it,
 * whoever makes the two accesses; break and idle frames; overrun; mute mode,
 * its two wakes; LIN; the synchronous master and its clock; one wire; the
 * smartcard, its NACK, its guard time and its clock; IrDA; RTS and CTS; the two
 * DMA requests; and of the later lots' registers CTLR4, the short words and the
 * receiver's busy flag.
 *
 * What it refuses, as a breach: a field the instance has not got, or one changed
 * under its lock; a mode beside one the manual keeps from it; a divisor below
 * the smallest; the word length, the stop bits or the divisor changed under a
 * frame going out; a character written over one that waits, or with the
 * transmitter off; the block, its transmitter or its clock taken away under a
 * frame; an access of the core's that is not a word, and any with the clock gate
 * closed.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <deque>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dma_wch.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "wch/regs/usart_v1.hpp"
#include "wch/usart_v1.hpp"

namespace brio {

class SimWchUsartV1 {
public:
    using Regs = WchUsartV1Regs;
    using Statr = Regs::Statr;
    using Ctlr1 = Regs::Ctlr1;
    using Ctlr2 = Regs::Ctlr2;
    using Ctlr3 = Regs::Ctlr3;
    using Ctlr4 = Regs::Ctlr4;
    using Gpr = Regs::Gpr;

    SimWchUsartV1(const char* name, const WchUsartV1Features& features) : has(features), regs_(Regs::block, name) {
        tx.name = "TX";
        rx.name = "RX";
        ck.name = "CK";
        rts.name = "RTS";
        cts.name = "CTS";
        tx.self = rx.self = cts.self = rts.self = this;
        tx.moved = rx.moved = [](void* self) { static_cast<SimWchUsartV1*>(self)->pad_moved(); };
        cts.moved = [](void* self) { static_cast<SimWchUsartV1*>(self)->cts_moved(); };
    }
    SimWchUsartV1(const SimWchUsartV1&) = delete;
    SimWchUsartV1& operator=(const SimWchUsartV1&) = delete;

    /// What the instance has.
    const WchUsartV1Features has;

    /// The pads' ends.
    SimSignal tx, rx, ck, rts, cts;

    // ---- where chips differ, or the manual leaves it open -------------------------------

    struct Kind {
        /// "The TX pin and RX pin are connected inside the chip" (18.5). A frame of
        /// its own on the one wire: a CH32V006 does not receive it (measured), nor
        /// does a CH32X035; the manual reads as if it did.
        bool hears_itself = true;
        /// Which flags a read of DATAR clears behind a read of STATR. "Reading the
        /// status register and then reading the data register" (18.10.1) does not
        /// say what becomes of a flag that rose between the two. True: it goes
        /// too (measured on a CH32V203, a CH32V006 and a CH32X035).
        bool clears_standing = true;
        /// On a CH32X035 IDLE alone is the exception: a read of STATR that found
        /// it down does not arm its clear.
        bool idle_as_seen = false;
        /// Measured on a CH32V203: the read that clears IDLE takes away what the
        /// character before it had armed too, so a burst of one frame behind an
        /// idle that was read raises no IDLE of its own.
        bool idle_forgotten = true;
        /// Which TC the read of STATR and the write of DATAR clear: every one, or
        /// the one that was seen. No sentence and no measurement says.
        bool tc_as_seen = false;
        /// LBCL set: the last data bit's clock comes out (measured on a CH32V203,
        /// and what CH32V003RM 12.10.5 says), or does not (18.10.5's words).
        bool lbcl_puts_out = true;
        /// A pad handed to a block whose enable is down is held low. No sentence
        /// says what it does.
        bool rests_low = false;
        /// Whether the die is of a lot with CTLR4, M_EXT and RX_BUSY, where the
        /// table says that the part may be; one that is not keeps none of them.
        bool of_a_later_lot = false;
        /// What CHECK_SEL does to a sender, of which 18.10.8 says "enable MARK
        /// checksum" and no more. False, as measured on a CH32V303CBT6: with parity
        /// on the bit sent is the computed one, and the receiver alone checks the
        /// held level; in a word of nine bits with no parity the ninth goes out at
        /// that level. True: the bit sent with parity on is the held one.
        bool holds_sent_check = false;
        /// Measured on a CH32V203, and in no sentence: behind an SBK break the
        /// transmitter sends the character it sent last once more.
        bool repeats_behind_break = false;
        /// Measured on a CH32V203 with a CH32V303 as the receiver: the codes of half
        /// a stop bit and of one and a half are sent as one and as two. False, as
        /// 18.10.5 has them and as a CH32V006 and a CH32X035 were measured.
        bool whole_stops = false;
        /// What an absent CTLR4 answers: a register's offset, whose mirror it is.
        uint32_t mirrors = no_mirror;
        /// How long after its first stop bit a character is told, in bits. So a
        /// sender's TC and its receiver's RXNE come in no fixed order.
        double told_late = 0.0;
    };
    static constexpr uint32_t no_mirror = ~uint32_t{0};
    static constexpr double latest_told = 1.0 / 16;
    Kind kind{};

    // ---- what a test may ask -----------------------------------------------------------

    struct Counts {
        uint32_t sent = 0;          ///< data frames sent whole
        uint32_t breaks = 0;
        uint32_t preambles = 0;     ///< idle frames a rise of TE sent
        uint32_t unseen = 0;        ///< of them, with no pad to go out on
        uint32_t received = 0;      ///< characters put in DATAR
        uint32_t lost = 0;          ///< characters an overrun threw away
        uint32_t nacks = 0;         ///< NACKs given
        uint32_t empty_reads = 0;   ///< reads of DATAR by the core with RXNE down
        uint32_t status_reads = 0;  ///< of STATR
    };
    const Counts& counts() const { return counts_; }
    /// One bit time, in cycles of the core.
    double bit_cycles() const { return bit_; }
    /// The error flags and IDLE as they stand, with no read of STATR.
    uint32_t standing() const { return sticky_; }
    /// The cycle the character under way out of the shift register ends at.
    double frame_ends() const { return tx_at_; }

    // ---- the RCC's side ------------------------------------------------------------------

    void bus_clock(bool on) {
        gate_ = on;
        if (!on && enabled()) {
            regs_.breach("its clock gate closed with UE set");
        }
        outputs();
    }
    bool bus_clock() const { return gate_; }
    /// The bus clock's period, in cycles of the core.
    void bus_period(double cycles) {
        if (sending()) {
            regs_.breach("its bus clock changed under a frame going out");
        }
        tick_ = cycles;
        rate_moved();
    }
    /// Out of nothing: the clock gate closed, the counts at zero, every switch at
    /// its default.
    void power_on(double period) {
        gate_ = false;
        tick_ = period;
        kind = {};
        reset();
        counts_ = {};
    }
    /// The peripheral's reset line pulsed: the one thing that withdraws a DMA
    /// request.
    void reset() {
        regs_.reset();
        stop_all();
        sticky_ = Statr::tc;
        full_ = false;
        data_ = 0;
        seen_ = 0;
        armed_ = false;
        looked_ = false;
        tc_seen_ = false;
        tx_asked_ = false;
        rx_asked_ = false;
        ck_level_ = false;
        outputs();
    }

    // ---- the lines out --------------------------------------------------------------------

    /// The interrupt output (table 18-1; ORE with RXNEIE, 18.10.1).
    bool raised() const {
        const uint32_t c1 = regs_.get(Ctlr1::reg);
        const uint32_t c3 = regs_.get(Ctlr3::reg);
        const uint32_t s = status();
        const auto both = [](uint32_t enables, uint32_t enable, uint32_t flags, uint32_t flag) {
            return (enables & enable) != 0u && (flags & flag) != 0u;
        };
        return both(c1, Ctlr1::rxneie, s, Statr::rxne | Statr::ore) || both(c1, Ctlr1::txeie, s, Statr::txe) ||
               both(c1, Ctlr1::tcie, s, Statr::tc) || both(c1, Ctlr1::idleie, s, Statr::idle) ||
               both(c1, Ctlr1::peie, s, Statr::pe) || both(regs_.get(Ctlr2::reg), Ctlr2::lbdie, s, Statr::lbd) ||
               both(c3, Ctlr3::ctsie, s, Statr::cts) ||
               // "When this bit is set, and when DMAR is set" (18.10.6, EIE)
               ((c3 & Ctlr3::dmar) != 0u && both(c3, Ctlr3::eie, s, Statr::fe | Statr::ne | Statr::ore)) ||
               both(regs_.get(Ctlr4::reg), Ctlr4::ms_errie, s, Statr::ms_err);
    }
    /// A request once raised is HELD: a channel's answer or the block's reset
    /// takes it down, and nothing else - not DMAT or DMAR cleared, not UE, not
    /// the gate, not the core's own access of DATAR (measured on a CH32V203 and a
    /// CH32V303). A second reason to ask while one is held adds nothing: assumed.
    bool dma_tx() const { return tx_asked_; }
    bool dma_rx() const { return rx_asked_; }

    // ---- the bus's side ---------------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!gate_) {
            // A beat for a request held across a closed gate finds nothing.
            if (SimBus::from_dma()) {
                rx_asked_ = false;
            } else {
                regs_.breach("read with its clock gate closed");
            }
            return 0;
        }
        if (!SimBus::from_dma() && bytes != 4u) {
            regs_.breach("read by the core and not as a word (18.10)");
        }
        if (offset == Statr::reg.offset) {
            const uint32_t s = status();
            ++counts_.status_reads;
            seen_ = s & by_reading;
            armed_ = true;
            looked_ = true;
            tc_seen_ = (s & Statr::tc) != 0u;
            return s;
        }
        if (offset == Regs::Datar::reg.offset) {
            return read_data();
        }
        if (offset == Ctlr4::reg.offset && !has_lot()) {
            return kind.mirrors == no_mirror ? 0u : regs_.software_read(kind.mirrors);
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            if (SimBus::from_dma()) {
                tx_asked_ = false;
            } else {
                regs_.breach("written with its clock gate closed");
            }
            return;
        }
        if (offset == Regs::Datar::reg.offset) {
            write_data(value, bytes);
            return;
        }
        if (offset == Statr::reg.offset) {
            regs_.software_write(offset, value, bytes);   // for its rules; the flags live here
            sticky_ &= value | ~(static_cast<uint32_t>(Statr::tc) | Statr::lbd | Statr::cts);
            full_ = full_ && (value & Statr::rxne) != 0u;
            outputs();
            return;
        }
        if (offset == Ctlr4::reg.offset && !has_lot()) {
            if (!has.lot_registers) {
                regs_.breach("CTLR4 written, which this part has not");
            } else if (kind.mirrors != no_mirror) {
                regs_.software_write(kind.mirrors, value, bytes);
            }
            return;
        }
        const uint32_t c1 = regs_.get(Ctlr1::reg);
        const uint32_t frame = framing();
        value &= ~absent(offset, value);
        if (offset == Ctlr1::reg.offset && regs_.has(Ctlr1::reg, Ctlr1::wake) && full_ &&
            ((value ^ c1) & Ctlr1::rwu) != 0u) {
            regs_.breach("RWU written under the address mark with RXNE set: it takes no write (18.10.4, note 2)");
            value ^= Ctlr1::rwu;
        }
        regs_.software_write(offset, value, bytes);
        if (frame != framing()) {
            if (sending()) {
                regs_.breach("the word, the stop bits or the divisor changed under a frame going out");
            }
            rate_moved();
        }
        if (offset == Ctlr1::reg.offset) {
            control_moved(c1);
        }
        if (enabled()) {
            agree();
        }
        outputs();
        kick();
    }

    uint64_t next() const {
        return std::min({told_due_, tx_due_, rx_due_, nack_due_, release_, idle_due(), ck_due_});
    }
    void run() {
        const uint64_t t = SimBus::now();
        if (release_ <= t) {                    // the infrared decoder's bit is over
            release_ = SimBus::never;
            line_moved(true);
        } else if (told_due_ <= t) {
            tell();
        } else if (rx_due_ <= t) {
            rx_step();
        } else if (nack_due_ <= t) {
            nack_step();
        } else if (idle_due() <= t) {
            idle_line();
        } else if (tx_due_ <= t) {
            tx_step();
        } else if (ck_due_ <= t) {
            ck_level_ = !ck_level_;
            ck_at_ += card_half();
            ck_due_ = cycle(ck_at_);
            outputs();
        }
    }

private:
    /// "This bit can be cleared by reading the status register and then reading
    /// the data register" (18.10.1).
    static constexpr uint32_t by_reading =
        Statr::pe | Statr::fe | Statr::ne | Statr::ore | Statr::idle | Statr::ms_err;

    /// One stretch of what goes out.
    enum class Part : uint8_t { idle, start, bit, stop, break_low, break_stop, guard };
    struct Segment {
        double bits;
        bool level;
        Part part;
        bool clock = false;
    };
    struct Edge {
        uint64_t at;
        bool level;
    };

    // ---- the configuration, read as the engines need it ------------------------------------

    bool enabled() const { return regs_.has(Ctlr1::reg, Ctlr1::ue); }
    bool on() const { return gate_ && enabled(); }
    bool sends() const { return on() && regs_.has(Ctlr1::reg, Ctlr1::te); }
    bool listens() const { return on() && regs_.has(Ctlr1::reg, Ctlr1::re); }
    bool card() const { return regs_.has(Ctlr3::reg, Ctlr3::scen); }
    bool infrared() const { return regs_.has(Ctlr3::reg, Ctlr3::iren); }
    bool lin() const { return regs_.has(Ctlr2::reg, Ctlr2::linen); }
    bool one_wire() const { return regs_.has(Ctlr3::reg, Ctlr3::hdsel); }
    bool synchronous() const { return regs_.has(Ctlr2::reg, Ctlr2::clken) && !card(); }
    bool parity() const { return regs_.has(Ctlr1::reg, Ctlr1::pce); }
    bool muted() const { return regs_.has(Ctlr1::reg, Ctlr1::rwu); }
    void mute(bool on) { regs_.set(Ctlr1::reg, Ctlr1::rwu, on ? 1 : 0); }
    bool has_lot() const { return has.lot_registers && kind.of_a_later_lot; }
    /// CHECK_SEL's two codes that hold the check bit (18.10.8), 0 for neither.
    uint32_t held_check() const {
        const uint32_t code = regs_.get(Ctlr4::reg, Ctlr4::check_sel);
        return parity() && code >= 2u ? code : 0u;
    }

    /// The word's length, the parity bit included (18.2), or M_EXT's.
    uint32_t word_bits() const {
        const uint32_t less = regs_.get(Ctlr1::reg, Ctlr1::m_ext);
        return less != 0u ? 8u - less : regs_.has(Ctlr1::reg, Ctlr1::m) ? 9u : 8u;
    }
    double stop_bits() const {
        constexpr double lengths[] = {1.0, 0.5, 2.0, 1.5};
        return lengths[regs_.get(Ctlr2::reg, Ctlr2::stop)];
    }
    double stop_bits_sent() const { return kind.whole_stops ? std::ceil(stop_bits()) : stop_bits(); }
    double frame_bits() const { return 1.0 + word_bits() + stop_bits(); }
    /// What may not change under a frame, in one word.
    uint32_t framing() const {
        return regs_.get(Regs::Brr::reg) | (regs_.get(Ctlr2::reg, Ctlr2::stop) << 16) | word_bits() << 20;
    }
    void rate_moved() { bit_ = std::max(1.0, regs_.get(Regs::Brr::reg) * tick_); }
    /// Half a period of the card's clock: "frequency division ... double of PSC"
    /// (18.6), of which "the lower 5 bits are valid" (18.10.7).
    double card_half() const { return std::max(1.0, tick_ * (regs_.get(Gpr::reg, Gpr::psc) & 31u)); }

    static uint64_t cycle(double at) { return static_cast<uint64_t>(std::llround(at)); }
    static double now() { return static_cast<double>(SimBus::now()); }

    // ---- a control register written -----------------------------------------------------------

    /// The bits of a write this instance has not got. None sticks, and each is a
    /// breach, but for M_EXT where only the die's lot decides.
    uint32_t absent(uint32_t offset, uint32_t value) const {
        uint32_t missing = 0;
        const auto lacks = [&](bool there, uint32_t mask, const char* what) {
            if (!there && (value & mask) != 0u) {
                regs_.breach(std::string("this instance has no ") + what);
                missing |= value & mask;
            }
        };
        if (offset == Ctlr1::reg.offset) {
            lacks(has.lot_registers, Ctlr1::m_ext, "short words");
            missing |= has_lot() ? 0u : value & Ctlr1::m_ext;
        } else if (offset == Ctlr2::reg.offset) {
            lacks(has.synchronous || has.smartcard, Ctlr2::clken | Ctlr2::cpol | Ctlr2::cpha | Ctlr2::lbcl, "clock output");
        } else if (offset == Ctlr3::reg.offset) {
            lacks(has.smartcard, Ctlr3::scen | Ctlr3::nack, "smartcard mode");
            lacks(has.flow_control, Ctlr3::rtse | Ctlr3::ctse | Ctlr3::ctsie, "flow control");
        } else if (offset == Gpr::reg.offset) {
            lacks(has.smartcard, Gpr::gt, "guard time");
        }
        return missing;
    }

    void control_moved(uint32_t before) {
        const uint32_t rose = regs_.get(Ctlr1::reg) & ~before;
        const uint32_t gone = before & ~regs_.get(Ctlr1::reg);
        if ((gone & Ctlr1::ue) != 0u) {
            // The block stops "after the current byte transmission is completed"
            // (18.10.4, UE); a character that waits is lost, and a program that
            // closes the gate behind this cuts the one under way.
            if (sending() || waits_) {
                regs_.breach("UE cleared before the last frame was out");
            }
            stop_all();
            return;
        }
        if (!enabled()) {
            return;
        }
        const bool started = (rose & Ctlr1::ue) != 0u;
        if (started) {
            rate_moved();
            if (synchronous()) {
                ck_level_ = regs_.has(Ctlr2::reg, Ctlr2::cpol);
            }
            decoded_ = true;
        }
        if ((gone & Ctlr1::te) != 0u) {
            if (sending()) {
                regs_.breach("TE cleared under a frame");
            }
            segments_.clear();
            tx_due_ = SimBus::never;
            free_at_ = 0.0;
            tx_level_ = !infrared();
        }
        if (regs_.has(Ctlr1::reg, Ctlr1::te) && (started || (rose & Ctlr1::te) != 0u)) {
            preamble_ = true;
        }
        if ((gone & Ctlr1::re) != 0u) {
            listen_no_more();
        }
        if (regs_.has(Ctlr1::reg, Ctlr1::re) && (started || (rose & Ctlr1::re) != 0u)) {
            outputs();            // a wire of its own is let go or driven first
            hears_ = heard();
            idle_wanted_ = true;  // measured on a CH32V203: a line at rest from RE on raises IDLE
            high_since_ = now();
        }
    }

    /// What the manual keeps apart, judged at each write with the enable up; each
    /// finding is told once until it is gone.
    void agree() {
        const uint32_t c2 = regs_.get(Ctlr2::reg);
        const uint32_t c3 = regs_.get(Ctlr3::reg);
        uint32_t found = 0;
        uint32_t rule = 0;
        const auto never = [&](bool broken, const char* what) {
            const uint32_t bit = 1u << rule++;
            if (broken) {
                found |= bit;
                if ((broken_ & bit) == 0u) {
                    regs_.breach(std::string("UE set with ") + what);
                }
            }
        };
        const bool clken = (c2 & Ctlr2::clken) != 0u;
        const bool hdsel = (c3 & Ctlr3::hdsel) != 0u;
        const uint32_t psc = regs_.get(Gpr::reg, Gpr::psc);
        never(clken && !card() && (lin() || hdsel || infrared()), "a synchronous clock beside another mode (18.4)");
        never(clken && !card() && !has.synchronous, "a synchronous clock it has not");
        never(hdsel && (lin() || card() || infrared()), "one wire beside another mode (18.5)");
        never(card() && (lin() || infrared()), "a smartcard beside another mode (18.6)");
        never(card() && !(word_bits() == 9u && parity()), "a smartcard without eight bits and parity (18.6)");
        never(card() && clken && (psc & 31u) == 0u, "a card's clock prescaler of 0 (18.10.7)");
        never(infrared() && lin(), "IrDA beside LIN (18.7)");
        never(infrared() && Ctlr2::stop.in(c2) != 0u, "IrDA and STOP not 0 (18.7)");
        never(infrared() && psc == 0u, "IrDA and PSC = 0 (18.10.7)");
        never(infrared() && (c3 & Ctlr3::irlp) == 0u && psc != 1u, "IrDA's normal mode and PSC not 1 (18.10.7)");
        never(regs_.get(Regs::Brr::reg) < 16u, "a USARTDIV below 1");
        broken_ = found;
        if (card() && clken && ck_due_ == SimBus::never) {
            ck_at_ = now() + card_half();
            ck_due_ = cycle(ck_at_);
        } else if (!(card() && clken)) {
            ck_due_ = SimBus::never;
        }
    }

    /// UE = 0: the outputs stop. The flags, DATAR and the requests are left.
    void stop_all() {
        waits_ = false;
        said_ = false;
        again_ = false;
        segments_.clear();
        preamble_ = false;
        free_at_ = 0.0;
        tx_level_ = !infrared();
        tx_due_ = SimBus::never;
        ck_due_ = SimBus::never;
        release_ = SimBus::never;
        broken_ = 0;
        listen_no_more();
    }

    uint32_t status() const {
        uint32_t s = sticky_;
        s |= full_ ? static_cast<uint32_t>(Statr::rxne) : 0u;
        s |= waits_ ? 0u : static_cast<uint32_t>(Statr::txe);
        s |= has_lot() && busy_ ? static_cast<uint32_t>(Statr::rx_busy) : 0u;
        return s;
    }

    // ---- the pads ------------------------------------------------------------------------------

    void outputs() {
        // "When DMA is enabled and the TXE bit is set, DMA writes data" (18.8); the
        // same of RXNE and DMAR.
        tx_asked_ = tx_asked_ || (sends() && regs_.has(Ctlr3::reg, Ctlr3::dmat) && !waits_);
        rx_asked_ = rx_asked_ || (on() && regs_.has(Ctlr3::reg, Ctlr3::dmar) && full_);
        // One wire is let go between frames, whose level is then the pull-up's;
        // so is a card's while its NACK pulls it low.
        const bool held = sends() && (!one_wire() || sending());
        if (nacking_ || (!on() && kind.rests_low)) {
            SimPads::update(tx, true, false);
        } else {
            SimPads::update(tx, held, held && tx_level_);
        }
        SimPads::update(rx, false, false);
        // RTS low says there is room: while DATAR is empty.
        const bool rtse = gate_ && regs_.has(Ctlr3::reg, Ctlr3::rtse);
        SimPads::update(rts, rtse, rtse && full_);
        const bool clock = on() && regs_.has(Ctlr2::reg, Ctlr2::clken);
        SimPads::update(ck, clock, clock && ck_level_);
    }

    /// "If the CTSE bit is set, this bit will be set high by hardware when the
    /// nCTS ... changes" (18.10.1).
    void cts_moved() {
        if (on() && regs_.has(Ctlr3::reg, Ctlr3::ctse)) {
            sticky_ |= Statr::cts;
            kick();
        }
    }

    // ---- the transmitter -------------------------------------------------------------------------

    void write_data(uint32_t value, uint8_t bytes) {
        if (SimBus::from_dma()) {
            tx_asked_ = false;
        } else if (bytes != 4u) {
            regs_.breach("DATAR written by the core and not as a word (18.10)");
        }
        // "The software will read this bit and then write the data register to
        // clear this bit" (18.10.1, TC).
        if (looked_) {
            if (!kind.tc_as_seen || tc_seen_) {
                sticky_ &= ~static_cast<uint32_t>(Statr::tc);
            }
            looked_ = false;
        }
        if (!sends()) {
            regs_.breach("DATAR written with the transmitter off");
            return;
        }
        if (waits_) {
            regs_.breach("DATAR written with TXE clear: the character that waited is lost");
        }
        waits_ = true;
        waiting_word_ = static_cast<uint16_t>(value & 0x1FFu);
        kick();
        outputs();
    }

    /// Something other than an idle frame or a guard time is on the wire.
    bool sending() const {
        return !segments_.empty() && segments_.front().part != Part::idle && segments_.front().part != Part::guard;
    }

    /// Begin what there is to send, if the wire is free. The guard time holds TC
    /// alone (18.10.7, GT).
    void kick() {
        if (!sends() || (!segments_.empty() && segments_.front().part != Part::guard)) {
            return;
        }
        begin(std::max(now(), free_at_));
    }
    /// `at`: the instant the frame before ended, or this one.
    void begin(double at) {
        const bool data = waits_ && !(regs_.has(Ctlr3::reg, Ctlr3::ctse) && cts.seen);
        if (preamble_) {
            preamble_ = false;
            ++counts_.preambles;
            counts_.unseen += tx.pads.empty();
            // "After TE is set, an idle frame is sent ... 10-bit or 11-bit high
            // level, including the stop bit" (18.2).
            segments_.push_back({word_bits() + 2.0, true, Part::idle});
        } else if (regs_.has(Ctlr1::reg, Ctlr1::sbk)) {
            // "A 10-bit or 11-bit low level, followed by a stop bit" (18.2); 13 bits
            // in LIN mode is measured, on a CH32V203 and a CH32V006.
            segments_.clear();
            const uint32_t low = lin() ? 13u : word_bits() + 2u;
            for (uint32_t i = 0; i < low; ++i) {
                push_bit(false, Part::break_low, false);
            }
            segments_.push_back({1.0, true, Part::break_stop});
        } else if (data || again_) {
            segments_.clear();
            if (!again_) {
                word_ = waiting_word_;
                waits_ = false;
            }
            again_ = false;
            said_ = true;
            push_frame();
        } else {
            return;
        }
        tx_at_ = at;
        enter();
    }
    /// One bit of the frame: as levels, as pulses under IrDA, with its clock under
    /// CLKEN.
    void push_bit(bool value, Part part, bool clocked) {
        if (infrared()) {
            // "In the SIR transmit logic, '0' represents high level" (18.7), for
            // 3/16 of the bit, or three periods of the prescaled clock in low
            // power: both measured, on a CH32V203 and a CH32V006.
            const double pulse =
                regs_.has(Ctlr3::reg, Ctlr3::irlp) ? 3.0 * regs_.get(Gpr::reg, Gpr::psc) * tick_ / bit_ : 3.0 / 16;
            segments_.push_back({7.0 / 16, false, part});
            segments_.push_back({pulse, !value && !busy_, part});   // "SIR does not accept USART signal" while it receives
            segments_.push_back({9.0 / 16 - pulse, false, part});
        } else if (synchronous() && part == Part::bit) {
            // The capture is on the clock's first edge or on its second (18.10.5).
            const bool second = regs_.has(Ctlr2::reg, Ctlr2::cpha);
            segments_.push_back({0.5, value, part, clocked && second});
            segments_.push_back({0.5, value, part, clocked && !second});
        } else {
            segments_.push_back({1.0, value, part});
        }
    }
    /// The check bit over `data` bits of a word, as it is sent or as it is due.
    bool check_of(uint32_t word, uint32_t data, bool sent) const {
        if (const uint32_t held = held_check(); held != 0u && (!sent || kind.holds_sent_check)) {
            return held == 2u;                // mark one, space zero (18.10.8)
        }
        const uint32_t ones = static_cast<uint32_t>(std::popcount(word & ((1u << data) - 1u)));
        return ((ones & 1u) != 0u) != regs_.has(Ctlr1::reg, Ctlr1::ps);
    }
    void push_frame() {
        const uint32_t n = word_bits();
        const uint32_t data = parity() ? n - 1u : n;
        const bool last_clock = regs_.has(Ctlr2::reg, Ctlr2::lbcl) == kind.lbcl_puts_out;
        push_bit(false, Part::start, false);
        const uint32_t level = regs_.get(Ctlr4::reg, Ctlr4::check_sel);
        const bool ninth = !parity() && n == 9u && level >= 2u && !kind.holds_sent_check;
        for (uint32_t i = 0; i < data; ++i) {
            const bool one = ninth && i == 8u ? level == 2u : ((word_ >> i) & 1u) != 0u;
            push_bit(one, Part::bit, i + 1u < n || last_clock);
        }
        if (parity()) {                       // "the last bit of the data word is the check bit" (18.2)
            push_bit(check_of(word_, data, true), Part::bit, last_clock);
        }
        segments_.push_back({stop_bits_sent(), !infrared(), Part::stop});
    }
    void enter() {
        const Segment& s = segments_.front();
        const bool rest = !infrared();
        tx_level_ = s.part == Part::idle || s.part == Part::guard || s.part == Part::break_stop ? rest : s.level;
        if (s.part == Part::break_stop) {     // the hardware writes SBK in the break's stop bit (18.10.4)
            regs_.set(Ctlr1::reg, Ctlr1::sbk, 0);
        }
        if (synchronous()) {
            // "The receiver will only sample when outputting the clock" (18.4), on
            // the capture edge, which is half way through the bit.
            if (s.part == Part::bit && segments_.size() % 2u == 0u && listens()) {
                shifted_.push_back(heard());
            }
            ck_level_ = s.clock != regs_.has(Ctlr2::reg, Ctlr2::cpol);
        }
        tx_at_ += s.bits * bit_;
        tx_due_ = cycle(tx_at_);
        outputs();
    }
    void tx_step() {
        const Part done = segments_.front().part;
        segments_.pop_front();
        if (done == Part::bit && synchronous() && (segments_.empty() || segments_.front().part == Part::stop)) {
            clocked_in();
        }
        if (!segments_.empty()) {
            enter();
            return;
        }
        tx_due_ = SimBus::never;
        free_at_ = tx_at_;
        if (done == Part::stop) {
            ++counts_.sent;
            const uint32_t guard = card() ? regs_.get(Gpr::reg, Gpr::gt) : 0u;
            if (!waits_ && guard != 0u) {     // "set after the guard time has passed" (18.10.7)
                segments_.push_back({static_cast<double>(guard), true, Part::guard});
                enter();
                return;
            }
        } else if (done == Part::break_stop) {
            ++counts_.breaks;
            again_ = kind.repeats_behind_break && said_;
        }
        // "When a frame containing data is sent and TXE bit is set" (18.10.1, TC).
        if ((done == Part::stop || done == Part::guard) && !waits_) {
            sticky_ |= Statr::tc;
        }
        begin(tx_at_);
        outputs();
    }

    // ---- the receiver's line ------------------------------------------------------------------------

    /// The pad this end listens to: TX's on one wire and on a card's.
    bool heard() const {
        if (one_wire() && !kind.hears_itself && sending()) {
            return true;
        }
        return one_wire() || card() ? tx.seen : rx.seen;
    }

    void pad_moved() {
        if (!listens()) {
            return;
        }
        const bool level = heard();
        if (level == hears_) {
            return;
        }
        hears_ = level;
        if (!infrared()) {
            line_moved(level);
            return;
        }
        // "In SIR receive logic ... '0' represents low level" (18.7): a low pulse is
        // a zero for one bit time, if it lasted a period of the prescaled clock and
        // this end is not sending. The shortest pulse taken is assumed.
        if (!level) {
            pulse_from_ = now();
        } else if (now() - pulse_from_ >= regs_.get(Gpr::reg, Gpr::psc) * tick_ && !sending()) {
            release_ = cycle(now() + bit_);
            line_moved(false);
        }
    }

    /// The line as the receiver's logic has it: a one at rest.
    void line_moved(bool level) {
        if (level == decoded_ || synchronous()) {
            decoded_ = level;
            return;
        }
        decoded_ = level;
        if (level) {
            delimiter();
            high_since_ = now();
        } else {
            low_since_ = now();
        }
        if (waiting_) {
            if (level) {
                return;
            }
            waiting_ = false;
            edges_.clear();
            started_ = now();
            rx_starting_ = true;
            rx_due_ = cycle(started_ + sampled_by * bit_);
        }
        edges_.push_back({SimBus::now(), level});
    }
    bool level_at(double at) const {
        bool level = true;
        for (const Edge& e : edges_) {
            if (static_cast<double>(e.at) <= at) {
                level = e.level;
            }
        }
        return level;
    }

    // ---- the receiver's frame ---------------------------------------------------------------------------

    /// A bit's three samples, in bits, the last one's instant first.
    static constexpr double sampled_by = 9.5 / 16;
    bool sampled(double bits, bool& noise) const {
        const double from = started_ + bits * bit_;
        uint32_t ones = 0;
        for (uint32_t i = 0; i < 3u; ++i) {
            ones += level_at(from + (7.5 + i) / 16 * bit_);
        }
        noise = noise || ones == 1u || ones == 2u;
        return ones >= 2u;
    }
    /// The bits from a frame's start to its stop bit's judged part and to the end
    /// it is told at: of two stop bits the first.
    double before_stop() const { return 1.0 + word_bits() + (stop_code() == 3u ? 0.5 : 0.0); }
    double frame_told() const { return 1.0 + word_bits() + std::min(stop_bits(), stop_code() == 3u ? 1.5 : 1.0); }
    uint32_t stop_code() const { return regs_.get(Ctlr2::reg, Ctlr2::stop); }

    void rx_step() {
        bool noise = rx_noise_;
        if (rx_starting_) {
            noise = false;
            if (sampled(0.0, noise)) {        // high again: no start bit
                wait_for_start();
                return;
            }
            rx_noise_ = noise;
            rx_starting_ = false;
            busy_ = true;
            rx_due_ = cycle(started_ + (before_stop() + (stop_code() == 1u ? 0.5 : sampled_by)) * bit_);
            if (card()) {
                nack_due_ = cycle(started_ + (1.5 + word_bits()) * bit_);
            }
            return;
        }
        const uint16_t word = word_so_far(noise);
        const bool framed = stop_code() == 1u || sampled(before_stop(), noise);   // half a bit holds no three samples
        coming_ = word;
        coming_errors_ = (framed ? 0u : static_cast<uint32_t>(Statr::fe)) |
                         (noise && !infrared() ? static_cast<uint32_t>(Statr::ne) : 0u);
        told_due_ = cycle(started_ + (frame_told() + kind.told_late) * bit_);
        high_since_ = std::max(high_since_, started_ + frame_bits() * bit_);
        wait_for_start();
        outputs();
    }
    uint16_t word_so_far(bool& noise) const {
        uint32_t word = 0;
        for (uint32_t i = 0; i < word_bits(); ++i) {
            word |= static_cast<uint32_t>(sampled(1.0 + i, noise)) << i;
        }
        return static_cast<uint16_t>(word);
    }
    /// The character that was judged, told.
    void tell() {
        told_due_ = SimBus::never;
        store(coming_, coming_errors_);
        outputs();
    }

    /// A line still low is no start: a falling edge is.
    void wait_for_start() {
        waiting_ = true;
        busy_ = false;
        rx_due_ = SimBus::never;
    }
    void listen_no_more() {
        wait_for_start();
        told_due_ = SimBus::never;
        idle_wanted_ = false;
        nack_due_ = SimBus::never;
        nacking_ = false;
        shifted_.clear();
    }

    bool check_bad(uint16_t word) const {
        const uint32_t data = word_bits() - 1u;
        return parity() && ((word >> data) & 1u) != (check_of(word, data, false) ? 1u : 0u);
    }

    /// A character whole, with the errors of its frame.
    void store(uint16_t word, uint32_t errors) {
        const uint32_t top = word_bits() - (parity() ? 2u : 1u);
        const bool address = regs_.has(Ctlr1::reg, Ctlr1::wake) && ((word >> top) & 1u) != 0u;
        if (address) {
            // "The address flag is used to wake up a certain USART device"
            // (18.10.5, ADD); another's address puts this one to sleep: assumed,
            // and judged by the suite.
            mute((word & 0xFu) != regs_.get(Ctlr2::reg, Ctlr2::add));
        } else if (check_bad(word)) {
            errors |= held_check() != 0u ? static_cast<uint32_t>(Statr::ms_err) : static_cast<uint32_t>(Statr::pe);
        }
        if (muted()) {
            return;
        }
        idle_wanted_ = true;                  // "not be set again until RXNE is set" (18.10.1, IDLE)
        if (full_) {
            sticky_ |= Statr::ore;            // the data register "will not be lost" (18.10.1, ORE)
            ++counts_.lost;
            return;
        }
        full_ = true;
        data_ = word;
        sticky_ |= errors;
        ++counts_.received;
    }

    uint32_t read_data() {
        if (SimBus::from_dma()) {
            rx_asked_ = false;
        } else if (!full_) {
            ++counts_.empty_reads;
        }
        uint32_t cleared = 0;
        if (armed_) {
            cleared = kind.clears_standing ? sticky_ & by_reading : sticky_ & seen_;
            if (kind.idle_as_seen) {
                cleared &= ~(static_cast<uint32_t>(Statr::idle) & ~seen_);
            }
        }
        if ((cleared & Statr::idle) != 0u && kind.idle_forgotten) {
            idle_wanted_ = false;
        }
        sticky_ &= ~cleared;
        armed_ = false;
        seen_ = 0;
        full_ = false;
        outputs();
        return data_;
    }

    /// "It will send a NACK signal at the stop bit, i.e., actively reducing a cycle
    /// of TX during the stop bit" (18.6): here from half a bit into it, for one
    /// bit, which the sender's own sample of its stop bit finds low.
    void nack_step() {
        nack_due_ = SimBus::never;
        if (nacking_) {
            nacking_ = false;
            outputs();
            return;
        }
        bool noise = false;
        if (sending() || !regs_.has(Ctlr3::reg, Ctlr3::nack) || !check_bad(word_so_far(noise))) {
            return;
        }
        ++counts_.nacks;
        nacking_ = true;
        nack_due_ = cycle(started_ + (2.5 + word_bits()) * bit_);
        outputs();
    }

    // ---- silence --------------------------------------------------------------------------------------------

    /// A whole idle frame, told once until another character. That a mute
    /// receiver counts it whether one was told or not is assumed.
    uint64_t idle_due() const {
        if (!listens() || !waiting_ || !decoded_ || synchronous() || told_due_ != SimBus::never) {
            return SimBus::never;
        }
        if (!idle_wanted_ && !(muted() && !regs_.has(Ctlr1::reg, Ctlr1::wake))) {
            return SimBus::never;
        }
        return cycle(high_since_ + frame_bits() * bit_);
    }
    void idle_line() {
        idle_wanted_ = false;
        if (muted()) {
            if (!regs_.has(Ctlr1::reg, Ctlr1::wake)) {
                mute(false);                  // out of mute mode by an idle line (18.10.4, WAKE)
            }
            return;
        }
        sticky_ |= Statr::idle;
    }

    // ---- LIN's break -------------------------------------------------------------------------------------------

    /// The line back up: as many zeros as bits were sampled low (18.10.5, LBDL).
    void delimiter() {
        if (!lin()) {
            return;
        }
        const double zeros = std::floor((now() - low_since_) / bit_ + 0.5 - 1.0 / 16);
        if (zeros >= (regs_.has(Ctlr2::reg, Ctlr2::lbdl) ? 11.0 : 10.0)) {
            sticky_ |= Statr::lbd;
        }
    }

    /// A word a synchronous master clocked in while its own went out.
    void clocked_in() {
        if (shifted_.size() == word_bits()) {
            uint32_t word = 0;
            for (uint32_t i = 0; i < shifted_.size(); ++i) {
                word |= static_cast<uint32_t>(shifted_[i]) << i;
            }
            store(static_cast<uint16_t>(word), 0);
        }
        shifted_.clear();
    }

    SimRegisters regs_;
    bool gate_ = false;
    double tick_ = 1.0;               ///< a period of the bus clock, in cycles of the core
    double bit_ = 16.0;
    uint32_t sticky_ = Statr::tc;     ///< the flags but RXNE and TXE, which are the two registers' state
    uint32_t seen_ = 0;               ///< of them, what the last read of STATR saw
    bool armed_ = false;              ///< STATR read since the last read of DATAR
    bool looked_ = false;             ///< and since the last write of it
    bool tc_seen_ = false;            ///< TC up in that read
    uint32_t broken_ = 0;             ///< the rules of agree() found broken and told
    bool tx_asked_ = false;           ///< the two requests, raised and not answered
    bool rx_asked_ = false;

    // The transmitter.
    bool waits_ = false;              ///< a character in DATAR, TXE down
    uint16_t waiting_word_ = 0;
    std::deque<Segment> segments_{};
    uint16_t word_ = 0;
    bool said_ = false;               ///< a character has gone out, word_
    bool again_ = false;              ///< and is due once more, behind a break
    bool preamble_ = false;
    bool tx_level_ = true;
    double tx_at_ = 0.0;              ///< the end of the segment going out
    double free_at_ = 0.0;            ///< the end of the last frame
    uint64_t tx_due_ = SimBus::never;

    // The receiver.
    bool full_ = false;               ///< RXNE
    uint16_t data_ = 0;
    std::vector<Edge> edges_{};       ///< of the frame coming in
    std::vector<bool> shifted_{};     ///< a synchronous master's
    bool hears_ = true;               ///< the pad
    bool decoded_ = true;             ///< the line after the IrDA decoder
    bool waiting_ = true;             ///< no start bit seen
    bool busy_ = false;
    bool rx_starting_ = false;
    bool rx_noise_ = false;
    double started_ = 0.0;
    double high_since_ = 0.0;
    double low_since_ = 0.0;
    double pulse_from_ = 0.0;
    uint64_t rx_due_ = SimBus::never;
    uint16_t coming_ = 0;             ///< judged and not yet told
    uint32_t coming_errors_ = 0;
    uint64_t told_due_ = SimBus::never;
    uint64_t release_ = SimBus::never;
    bool idle_wanted_ = false;

    // A card's NACK.
    uint64_t nack_due_ = SimBus::never;
    bool nacking_ = false;

    // The clock output.
    bool ck_level_ = false;
    double ck_at_ = 0.0;
    uint64_t ck_due_ = SimBus::never;

    Counts counts_{};
};

// ---- the simulated chip's table --------------------------------------------------------

/**
 * The simulated chip's serial ports (WchUsartV1Chip), between the families that
 * carry the block: 1 a USART with every mode, on a bus at the core's rate; 2 on a
 * bus at half of it, without the synchronous clock and the smartcard, as a
 * CH32V006's; 3 a UART of a part that may be of a later lot, as a CH32V303's
 * UART4. Its DMA is SimWchDmaChip's, large, and each request reaches one channel
 * of the first controller.
 *
 * A remap code chooses a column: 0 and 1 for ports 1 and 2, 0 alone for port 3.
 * A pad handed over that is not of the column in force carries no signal. Port
 * 1's column 1 lies on the debug port's pads while `debug_port` stands.
 */
struct SimWchUsart : SimChip {
    using Dma = SimWchDmaChip<true>;
    using Options = WchUsartV1Options<SimChip>;
    using Kind = SimWchUsartV1::Kind;

    static constexpr uint32_t core_hz = 64'000'000;
    static constexpr uint8_t instances = 3;

    struct Column {
        SimPinSel tx, rx, ck, cts, rts;
    };
    struct Pads {
        SimPinSel tx, rx;
    };

    template <uint8_t n>
    static constexpr bool present() { return n >= 1u && n <= instances; }
    template <uint8_t n>
    static SimWchUsartV1& model() {
        static_assert(present<n>());
        return models_[n - 1u];
    }
    template <uint8_t n>
    static WchUsartV1Regs::Block<SimWord>& regs() { return blocks_[n - 1u]; }
    template <uint8_t n>
    static constexpr uint8_t irq() { return static_cast<uint8_t>(20u + n); }
    template <uint8_t n>
    static constexpr WchUsartV1Features features() { return n == 1u ? full : n == 2u ? plain : uart; }
    template <uint8_t n>
    static void bus_clock(bool on) {
        SimBus::idle();
        model<n>().bus_clock(on);
    }
    template <uint8_t n>
    static bool bus_clock() {
        SimBus::idle();
        return model<n>().bus_clock();
    }
    template <uint8_t n>
    static void reset() {
        SimBus::idle();
        model<n>().reset();
    }

    // --- the pads ---
    template <uint8_t n>
    static constexpr Column column(uint8_t code) { return code < 2u ? columns_[n - 1u][code] : Column{}; }
    template <uint8_t n>
    static constexpr Pads pads(uint8_t code) { return {column<n>(code).tx, column<n>(code).rx}; }
    template <uint8_t n>
    static constexpr bool column_exists(uint8_t code) { return column<n>(code).tx.valid(); }
    static inline bool debug_port = false;
    template <uint8_t n, uint8_t code>
    static bool column_taken() { return n == 1u && code == 1u && debug_port; }
    template <uint8_t n>
    static bool route(uint8_t code) {
        SimBus::idle();
        routed_[n - 1u] = code;
        return true;
    }
    static constexpr bool routes_reset_column = true;
    static constexpr bool drives(PinSel pad) { return pad.valid(); }
    static constexpr bool bonded(PinSel pad) { return pad.valid(); }
    template <PinSel pad>
    static void tx_pad(bool one_wire) {
        // Pulled up from outside, where the wire is shared: the pull is the test's.
        if (routed<pad>()) {
            Pad<pad>::function(SimPinFunction::af7, {.open_drain = one_wire});
        } else {
            Pad<pad>::input();
        }
    }
    template <PinSel pad>
    static void rx_pad() { hand_over<pad>(SimPull::none); }
    template <PinSel pad>
    static void rts_pad() { hand_over<pad>(SimPull::none); }
    template <PinSel pad>
    static void cts_pad() { hand_over<pad>(SimPull::up); }

    // --- the DMA's ---
    template <uint8_t n, bool transmit>
    static constexpr uint8_t channel() { return static_cast<uint8_t>(2u * n - (transmit ? 0u : 1u)); }
    template <typename E, uint8_t n, bool transmit>
    static consteval bool engine_placed() { return E::controller == 1u && E::channel == channel<n, transmit>(); }

    // --- the clocks ---
    /// The bus divider of each port, a power of two as a chip's.
    static constexpr uint32_t divider(uint8_t n) { return n == 1u ? 1u : 2u; }
    template <uint8_t n, typename Clock>
    static constexpr uint32_t bus_hz(Clock) { return Clock::hz / divider(n); }
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hz) { return hz / divider(n); }

    /// No core is measured here: the values only decide which of the two copies a
    /// run takes, and that a placement moves isr() too.
    static constexpr uint32_t copy_crossover = 16;
    static constexpr bool copy_without_engine = true;
    static constexpr bool isr_placed = false;

    /// A test's hand on a request: while held the channel does not see it.
    template <uint8_t n, bool transmit>
    static void withhold(bool on) { held_[2u * (n - 1u) + (transmit ? 1u : 0u)] = on; }

    /// The machine at time zero, the three ports on its bus, its pads, its
    /// interrupt lines and its DMA.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        Dma::reset(pace, dma);
        debug_port = false;
        held_.fill(false);
        routed_.fill(0xFF);
        put_in<1>();
        put_in<2>();
        put_in<3>();
    }

private:
    static constexpr WchUsartV1Features full{.synchronous = true, .smartcard = true, .flow_control = true};
    static constexpr WchUsartV1Features plain{.flow_control = true};
    static constexpr WchUsartV1Features uart{.lot_registers = true};

    static constexpr SimPinFunction af = SimPinFunction::af7;
    static constexpr Column columns_[instances][2] = {
        {{{'A', 9, af}, {'A', 10, af}, {'A', 8, af}, {'A', 11, af}, {'A', 12, af}},
         {{'B', 6, af}, {'B', 7, af}, {'B', 5, af}, {'B', 3, af}, {'B', 4, af}}},
        {{{'A', 2, af}, {'A', 3, af}, {'A', 4, af}, {'A', 0, af}, {'A', 1, af}},
         {{'D', 5, af}, {'D', 6, af}, {'D', 7, af}, {'D', 3, af}, {'D', 4, af}}},
        {{{'C', 10, af}, {'C', 11, af}, {}, {}, {}}, {}},
    };

    /// Whether the column in force carries a signal on this pad.
    template <PinSel pad>
    static bool routed() {
        const auto on = [](const SimPinSel& s) { return s.port == pad.port && s.pin == pad.pin; };
        for (uint8_t i = 0; i < instances; ++i) {
            if (routed_[i] < 2u) {
                const Column& c = columns_[i][routed_[i]];
                if (on(c.tx) || on(c.rx) || on(c.ck) || on(c.cts) || on(c.rts)) {
                    return true;
                }
            }
        }
        return false;
    }
    template <PinSel pad>
    static void hand_over(SimPull pull) {
        if (routed<pad>()) {
            Pad<pad>::function(SimPinFunction::af7, {.pull = pull});
        } else {
            Pad<pad>::input(pull);
        }
    }

    template <uint8_t n>
    static void put_in() {
        SimWchUsartV1& m = model<n>();
        for (const Column& c : columns_[n - 1u]) {
            const auto route = [](const SimPinSel& s, SimSignal& signal) {
                if (s.valid()) {
                    SimPads::route(s.name(), 7, signal);
                }
            };
            route(c.tx, m.tx);
            route(c.rx, m.rx);
            route(c.ck, m.ck);
            route(c.cts, m.cts);
            route(c.rts, m.rts);
        }
        m.power_on(divider(n));
        SimBus::attach(m, &blocks_[n - 1u], sizeof blocks_[n - 1u]);
        SimBus::wire(irq<n>(), [](const void* self) { return static_cast<const SimWchUsartV1*>(self)->raised(); }, &m);
        Dma::wire(channel<n, true>(), [](const void* self) {
            return !held_[2u * (n - 1u) + 1u] && static_cast<const SimWchUsartV1*>(self)->dma_tx();
        }, &m);
        Dma::wire(channel<n, false>(), [](const void* self) {
            return !held_[2u * (n - 1u)] && static_cast<const SimWchUsartV1*>(self)->dma_rx();
        }, &m);
    }

    static inline std::array<bool, 2u * instances> held_{};
    static inline std::array<uint8_t, instances> routed_{};
    static inline std::array<WchUsartV1Regs::Block<SimWord>, instances> blocks_{};
    static inline std::array<SimWchUsartV1, instances> models_{{{"USART1", full}, {"USART2", plain}, {"UART3", uart}}};
};

static_assert(WchUsartV1Chip<SimWchUsart>);

} // namespace brio
