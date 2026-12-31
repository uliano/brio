/*
 * sim_usart_v2.hpp
 *
 * ST's USART, version 2, made of RAM: a model of the block written from its
 * manual, on the simulated bus and on simulated wires (brio/host/sim_bus.hpp,
 * sim_pads.hpp). SimUsartV2 is one instance; SimUsart2 is the chip's table
 * over four of them, what brio/st/usart_v2.hpp asks of a family, so the driver
 * runs on it as it stands:
 *
 *     using A = brio::UsartV2<brio::SimUsart2, 1>;   // any verb of the resource
 *     brio::SimUsart2::reset();                      // the machine at time zero
 *     brio::SimPads::join({'A', 9}, {'A', 3});       // a wire from TX to an RX
 *     brio::SimBus::handler(A::irq, [] { (void)Port::isr(); });
 *
 * RM0390 ch. 25 is the source. A behaviour taken from a measurement and not from
 * the manual says so, and has a switch, so that a test can be run without it.
 *
 * TIME is the core's cycle (SimBus). A bit lasts 16 x USARTDIV periods of the
 * bus clock, or 8 x USARTDIV with OVER8 (25.4.4), and need not be a whole
 * number of cycles, so each edge of a frame is counted from the frame's start
 * and not from the edge before. What goes out is levels on a pad; what comes in
 * is the edges the pad saw, and a frame's samples are read out of them at the
 * instants 25.4.3 gives. So two instances at two rates disagree as two chips
 * would, and a test that moves the wire by hand is a sender like any other.
 *
 * What it does: words of 8 and 9 bits with their parity, 0.5, 1, 1.5 and 2 stop
 * bits, both oversamplings and the one-sample method; one data register each
 * way; every flag with the sequence that clears it, whoever makes the two
 * accesses; break and idle frames; overrun; mute mode, its two wakes; LIN;
 * the synchronous master and its clock; the single wire; the smartcard, its
 * NACK, its guard time and its clock; IrDA; RTS and CTS; the two DMA requests.
 *
 * What it refuses, as a breach: a field the instance has not got, or one
 * changed under its lock; a mode beside one the manual keeps from it; a divisor
 * below the smallest; the word length, the stop bits or the divisor changed
 * under a frame going out; a character written over one that waits; the block,
 * its transmitter or its clock taken away under a frame; RTS showing a sender
 * the way in with the receiver off; the core reading a character a DMA is owed;
 * any access with the clock gate closed.
 *
 * What it does not model: the errata a program cannot stage (an idle frame
 * missed for a deviated clock, TC missed for a break asked under CTS), and the
 * analogue side of a wire.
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
#include "host/sim_dma.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/usart_v2.hpp"
#include "st/usart_v2.hpp"

namespace brio {

class SimUsartV2 {
public:
    using Regs = UsartV2Regs;
    using Sr = Regs::Sr;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Cr3 = Regs::Cr3;
    using Gtpr = Regs::Gtpr;

    SimUsartV2(const char* name, const UsartV2Features& features) : has(features), regs_(Regs::block, name) {
        tx.name = "TX";
        rx.name = "RX";
        ck.name = "CK";
        rts.name = "RTS";
        cts.name = "CTS";
        tx.self = rx.self = cts.self = rts.self = this;
        tx.moved = rx.moved = [](void* self) { static_cast<SimUsartV2*>(self)->pad_moved(); };
        cts.moved = [](void* self) { static_cast<SimUsartV2*>(self)->cts_moved(); };
    }
    SimUsartV2(const SimUsartV2&) = delete;
    SimUsartV2& operator=(const SimUsartV2&) = delete;

    /// What the instance has; a test may take a feature away.
    UsartV2Features has;

    /// The pads' ends.
    SimSignal tx, rx, ck, rts, cts;

    // ---- what the manual leaves open ------------------------------------------------

    /// A pad still handed to a block whose enable is down is held low. "When
    /// the transmitter is disabled, the output pin returns to its I/O port
    /// configuration" (25.4), which for an alternate function says nothing of
    /// a level: a test runs with both.
    bool rests_low = false;
    /// Measured on an STM32F446: the read of DR that clears IDLE clears the
    /// arming of the next one too, which the RXNE before it had set, so a burst
    /// of one frame after an idle that was read raises no IDLE of its own.
    bool idle_forgotten = true;
    /// Measured on the same chip: LBD rises with LINEN clear as well.
    bool breaks_without_lin = true;
    /// ES0298 2.13.2: in full duplex a write of DR can clear PE before the
    /// receiver has read it. Set, the flag never comes and the character does,
    /// which is what the program is left with each time that happens.
    bool parity_unflagged = false;
    /// Which TC a write of DR clears. "A read from the USART_SR register
    /// followed by a write to the USART_DR register" (25.6.1) says nothing of a
    /// TC that rose between the two. False: it goes with the others. True: it
    /// survives, as PE, FE, NF, ORE and IDLE do before a read of DR (measured
    /// on an STM32F446). A test runs with both.
    bool tc_as_seen = false;
    /// How long after its last stop bit a character is told - its flags, its
    /// place in DR, its request - in bits. The manual says "at the end of the
    /// first stop bit" and no more, and on the block's version 4 RXNE was
    /// measured on both sides of that instant. So a sender's TC and its
    /// receiver's RXNE come in no fixed order, and a test runs at both ends:
    /// 0 and latest_told.
    double told_late = 0.0;
    static constexpr double latest_told = 1.0 / 16;

    // ---- what a test may ask ---------------------------------------------------

    struct Counts {
        uint32_t sent = 0;          ///< data frames sent whole
        uint32_t breaks = 0;
        uint32_t preambles = 0;     ///< idle frames a rise of TE sent
        uint32_t unseen = 0;        ///< of them, with no pad to go out on
        uint32_t received = 0;      ///< characters put in DR
        uint32_t lost = 0;          ///< characters an overrun threw away
        uint32_t written_over = 0;  ///< characters another took the place of, RXNE cleared by a written 0
        uint32_t nacks = 0;         ///< NACKs given
        uint32_t false_starts = 0;
        uint32_t empty_reads = 0;   ///< reads of DR by the core with RXNE down
        uint32_t cut = 0;           ///< frames whose bit time changed as they came in
    };
    const Counts& counts() const { return counts_; }
    /// One bit time, in cycles of the core.
    double bit_cycles() const { return bit_; }
    uint32_t resets() const { return resets_; }

    // ---- the RCC's side ----------------------------------------------------------

    void bus_clock(bool on) {
        gate_ = on;
        if (!on && enabled()) {
            regs_.breach("its clock gate closed with UE set");
        }
        outputs();
    }
    bool bus_clock() const { return gate_; }
    /// The bus clock's period, in cycles of the core. A frame on the wire takes
    /// the new one from here on, which a program avoids.
    void bus_period(double cycles) {
        if (sending()) {
            regs_.breach("its bus clock changed under a frame going out");
        }
        tick_ = cycles;
        rate_moved();
    }
    /// Out of nothing: the clock gate closed, the counts at zero, every switch
    /// at its default.
    void power_on(double period) {
        gate_ = false;
        tick_ = period;
        rests_low = false;
        idle_forgotten = true;
        breaks_without_lin = true;
        parity_unflagged = false;
        tc_as_seen = false;
        told_late = 0.0;
        reset();
        counts_ = {};
        resets_ = 0;
    }
    /// The peripheral's reset line pulsed.
    void reset() {
        regs_.reset();
        ++resets_;
        stop_all();
        sticky_ = Sr::tc;
        full_ = false;
        data_ = 0;
        seen_ = 0;
        looked_ = false;
        tc_seen_ = false;
        asked_ = false;
        ck_level_ = false;
        outputs();
    }

    // ---- the lines out ------------------------------------------------------------

    /// The interrupt output (25.5, table 163 and figure 302).
    bool raised() const {
        const uint32_t cr1 = regs_.get(Cr1::reg);
        const uint32_t cr3 = regs_.get(Cr3::reg);
        const uint32_t s = status();
        const auto both = [](uint32_t enables, uint32_t enable, uint32_t flags, uint32_t flag) {
            return (enables & enable) != 0u && (flags & flag) != 0u;
        };
        return both(cr1, Cr1::rxneie, s, Sr::rxne | Sr::ore) || both(cr1, Cr1::txeie, s, Sr::txe) ||
               both(cr1, Cr1::tcie, s, Sr::tc) || both(cr1, Cr1::idleie, s, Sr::idle) ||
               both(cr1, Cr1::peie, s, Sr::pe) || both(regs_.get(Cr2::reg), Cr2::lbdie, s, Sr::lbd) ||
               both(cr3, Cr3::ctsie, s, Sr::cts) ||
               ((cr3 & Cr3::dmar) != 0u && both(cr3, Cr3::eie, s, Sr::fe | Sr::nf | Sr::ore));
    }
    /// A request once raised stands until the channel answers it or DMAT falls:
    /// a write of DR by the core does not take it back. Measured on an STM32F446
    /// for the receive side, whose request outlives a character the core read
    /// with DMAR set, and taken here to hold for this one: a channel started on
    /// it writes over the character that waits.
    bool dma_tx() const { return sends() && regs_.has(Cr3::reg, Cr3::dmat) && asked_; }
    bool dma_rx() const { return on() && regs_.has(Cr3::reg, Cr3::dmar) && full_; }

    // ---- the bus's side -------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("read with its clock gate closed");
            return 0;
        }
        if (!SimBus::from_dma() && bytes != 4u) {
            regs_.breach("read by the core and not as a word (25.6)");
        }
        if (offset == Sr::reg.offset) {
            const uint32_t s = status();
            seen_ = s & by_reading;           // what the next access of DR clears
            looked_ = true;
            tc_seen_ = (s & Sr::tc) != 0u;
            return s;
        }
        if (offset == Regs::Dr::reg.offset) {
            return read_data();
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("written with its clock gate closed");
            return;
        }
        if (offset == Regs::Dr::reg.offset) {
            write_data(value);
            return;
        }
        if (offset == Sr::reg.offset) {
            regs_.software_write(offset, value, bytes);   // for its rules; the flags live here
            sticky_ &= value | ~(static_cast<uint32_t>(Sr::tc) | Sr::lbd | Sr::cts);
            full_ = full_ && (value & Sr::rxne) != 0u;
            outputs();
            return;
        }
        const uint32_t cr1 = regs_.get(Cr1::reg);
        const uint32_t frame = framing();
        value &= ~absent(offset, value);
        if (offset == Cr1::reg.offset && regs_.has(Cr1::reg, Cr1::wake) && full_ &&
            ((value ^ cr1) & Cr1::rwu) != 0u) {
            regs_.breach("RWU written under the address mark with RXNE set: the write is ignored (25.4.6)");
            value ^= Cr1::rwu;
        }
        regs_.software_write(offset, value, bytes);
        if (regs_.has(Cr3::reg, Cr3::scen) || infrared() || lin()) {
            regs_.set(Cr1::reg, Cr1::over8, 0);   // "forced to 0 by hardware" (25.6.4)
        }
        if (frame != framing()) {
            if (sending()) {
                regs_.breach("the word, the stop bits or the divisor changed under a frame going out "
                             "(25.4.4, 25.6.4)");
            }
            rate_moved();
        }
        if (offset == Cr1::reg.offset) {
            control_moved(cr1);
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
        if (release_ <= t) {                    // the decoder's bit is over (25.4.12)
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
    /// The flags a read of SR and an access of DR clear (25.6.1).
    static constexpr uint32_t by_reading = Sr::pe | Sr::fe | Sr::nf | Sr::ore | Sr::idle;

    /// One stretch of what goes out.
    enum class Part : uint8_t { idle, start, bit, stop, stop_check, break_low, break_stop, guard, turn };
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

    // ---- the configuration, read as the engines need it --------------------------------

    bool enabled() const { return regs_.has(Cr1::reg, Cr1::ue); }
    bool on() const { return gate_ && enabled(); }
    bool sends() const { return on() && regs_.has(Cr1::reg, Cr1::te); }
    bool listens() const { return on() && regs_.has(Cr1::reg, Cr1::re); }
    bool card() const { return regs_.has(Cr3::reg, Cr3::scen); }
    bool infrared() const { return regs_.has(Cr3::reg, Cr3::iren); }
    bool lin() const { return regs_.has(Cr2::reg, Cr2::linen); }
    bool one_wire() const { return regs_.has(Cr3::reg, Cr3::hdsel) || card(); }
    bool synchronous() const { return regs_.has(Cr2::reg, Cr2::clken) && !card(); }
    bool eight() const { return regs_.has(Cr1::reg, Cr1::over8); }
    bool parity() const { return regs_.has(Cr1::reg, Cr1::pce); }
    bool muted() const { return regs_.has(Cr1::reg, Cr1::rwu); }
    void mute(bool on) { regs_.set(Cr1::reg, Cr1::rwu, on ? 1 : 0); }

    /// The word's length, the parity bit included (table 162).
    uint32_t word_bits() const { return regs_.has(Cr1::reg, Cr1::m) ? 9u : 8u; }
    double stop_bits() const {
        constexpr double lengths[] = {1.0, 0.5, 2.0, 1.5};
        return lengths[regs_.get(Cr2::reg, Cr2::stop)];
    }
    double frame_bits() const { return 1.0 + word_bits() + stop_bits(); }
    /// What may not change under a frame, in one word.
    uint32_t framing() const {
        return regs_.get(Regs::Brr::reg) | (regs_.get(Cr2::reg, Cr2::stop) << 16) |
               (regs_.get(Cr1::reg) & (Cr1::m | Cr1::over8)) << 6;
    }

    /// The divisor in bus periods a bit (25.4.4).
    double ticks_a_bit() const {
        const uint32_t brr = regs_.get(Regs::Brr::reg);
        return eight() ? (brr >> 4) * 8u + (brr & 7u) : brr;
    }
    void rate_moved() {
        if (busy_) {
            ++counts_.cut;
        }
        bit_ = std::max(1.0, ticks_a_bit() * tick_);
    }
    /// Half a period of the smartcard's clock (25.6.7).
    double card_half() const { return std::max(1.0, tick_ * (regs_.get(Gtpr::reg, Gtpr::psc) & 31u)); }

    static uint64_t cycle(double at) { return static_cast<uint64_t>(std::llround(at)); }
    static double now() { return static_cast<double>(SimBus::now()); }

    // ---- a control register written -------------------------------------------------------

    /// The bits of a write this instance has not got: each a breach, and none
    /// sticks.
    uint32_t absent(uint32_t offset, uint32_t value) const {
        uint32_t missing = 0;
        const auto lacks = [&](bool there, uint32_t mask, const char* what) {
            if (!there && (value & mask) != 0u) {
                regs_.breach(std::string("this instance has no ") + what);
                missing |= value & mask;
            }
        };
        if (offset == Cr1::reg.offset) {
            lacks(has.over8, Cr1::over8, "oversampling by 8");
        } else if (offset == Cr2::reg.offset) {
            lacks(has.synchronous || has.smartcard, Cr2::clken | Cr2::cpol | Cr2::cpha | Cr2::lbcl, "clock output");
            lacks(has.half_stops, value & Cr2::stop.of(1), "half stop bit");
        } else if (offset == Cr3::reg.offset) {
            lacks(has.one_bit, Cr3::onebit, "one-sample method");
            lacks(has.smartcard, Cr3::scen | Cr3::nack, "smartcard mode");
            lacks(has.flow_control, Cr3::rtse | Cr3::ctse | Cr3::ctsie, "flow control");
        } else if (offset == Gtpr::reg.offset) {
            lacks(has.smartcard, Gtpr::gt, "guard time");
        }
        return missing;
    }

    void control_moved(uint32_t before) {
        const uint32_t rose = regs_.get(Cr1::reg) & ~before;
        const uint32_t gone = before & ~regs_.get(Cr1::reg);
        if ((gone & Cr1::ue) != 0u) {
            if (sending() || waits_) {
                regs_.breach("UE cleared before the last frame was out (25.4.2)");
            }
            stop_all();                       // the flags and DR are left: the manual names neither
            return;
        }
        if (!enabled()) {
            return;
        }
        const bool started = (rose & Cr1::ue) != 0u;
        if (started) {
            rate_moved();
            if (synchronous()) {
                ck_level_ = regs_.has(Cr2::reg, Cr2::cpol);
            }
            decoded_ = true;
        }
        if ((gone & Cr1::te) != 0u) {
            if (sending()) {
                regs_.breach("TE cleared under a frame (25.4.2)");
            }
            segments_.clear();
            tx_due_ = SimBus::never;
            free_at_ = 0.0;
            tx_level_ = !infrared();
        }
        if (regs_.has(Cr1::reg, Cr1::te) && (started || (rose & Cr1::te) != 0u)) {
            preamble_ = true;
        }
        if ((gone & Cr1::re) != 0u) {
            listen_no_more();
        }
        if (regs_.has(Cr1::reg, Cr1::re) && (started || (rose & Cr1::re) != 0u)) {
            outputs();            // a wire of its own is let go or driven first
            hears_ = heard();
            idle_wanted_ = true;
            high_since_ = now();
        }
    }

    /// What the manual keeps apart, judged at each write with the enable up;
    /// each finding is told once until it is gone.
    void agree() {
        const uint32_t cr2 = regs_.get(Cr2::reg);
        const uint32_t cr3 = regs_.get(Cr3::reg);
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
        const bool clken = (cr2 & Cr2::clken) != 0u;
        const bool hdsel = (cr3 & Cr3::hdsel) != 0u;
        const uint32_t stop = Cr2::stop.in(cr2);
        const uint32_t psc = regs_.get(Gtpr::reg, Gtpr::psc);
        const uint32_t brr = regs_.get(Regs::Brr::reg);
        never(lin() && (stop != 0u || clken || card() || hdsel || infrared()), "LIN beside another mode (25.4.8)");
        never(lin() && word_bits() != 8u, "LIN and a word of nine bits (25.4.8)");
        never(clken && !card() && (hdsel || infrared()), "a synchronous clock beside another mode (25.4.9)");
        never(clken && !card() && !has.synchronous, "a synchronous clock it has not");
        never(hdsel && (card() || infrared()), "the single wire beside another mode (25.4.10)");
        never(card() && infrared(), "smartcard beside IrDA (25.4.11)");
        never(card() && !(word_bits() == 9u && parity()), "smartcard without eight bits and parity (25.4.11)");
        never(card() && clken && (psc & 31u) == 0u, "a smartcard clock prescaler of 0 (25.6.7)");
        never(infrared() && stop != 0u, "IrDA and more than one stop bit (25.4.12)");
        never(infrared() && psc == 0u, "IrDA and PSC = 0 (25.4.12)");
        never(infrared() && (cr3 & Cr3::irlp) == 0u && psc != 1u, "IrDA's normal mode and PSC not 1 (25.6.7)");
        never(!card() && (stop & 1u) != 0u, "a smartcard's stop bits (25.4.3)");
        never(ticks_a_bit() < (eight() ? 8.0 : 16.0), "USARTDIV below 1");
        never(eight() && (brr & 8u) != 0u, "BRR[3] set under OVER8 (25.6.3)");
        broken_ = found;
        if (card() && clken && ck_due_ == SimBus::never) {
            ck_at_ = now() + card_half();
            ck_due_ = cycle(ck_at_);
        } else if (!(card() && clken)) {
            ck_due_ = SimBus::never;
        }
    }

    /// UE = 0: the outputs stop. What it was in the middle of is lost.
    void stop_all() {
        waits_ = false;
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
        s |= full_ ? static_cast<uint32_t>(Sr::rxne) : 0u;
        s |= waits_ ? 0u : static_cast<uint32_t>(Sr::txe);
        return s;
    }

    // ---- the pads ---------------------------------------------------------------------------------

    void outputs() {
        asked_ = regs_.has(Cr3::reg, Cr3::dmat) && sends() && (asked_ || !waits_);
        // The single wire is let go between frames (25.4.10); a card's is held
        // high through an open drain, and pulled low by a NACK (25.4.11).
        const bool held = sends() && (!regs_.has(Cr3::reg, Cr3::hdsel) || sending());
        if (nacking_ || (!on() && rests_low)) {
            SimPads::update(tx, true, false);
        } else {
            SimPads::update(tx, held, held && tx_level_);
        }
        SimPads::update(rx, false, false);
        // RTS is low from RTSE on, the receiver running or not (ES0298 2.13.9),
        // and high while DR is full (25.4.14).
        const bool rtse = gate_ && regs_.has(Cr3::reg, Cr3::rtse);
        SimPads::update(rts, rtse, rtse && full_);
        const bool lies = rtse && !full_ && !listens() && !rts.pads.empty();
        if (lies && !lied_) {
            regs_.breach("RTS low on a pad with the receiver off (ES0298 2.13.9)");
        }
        lied_ = lies;
        const bool clock = on() && regs_.has(Cr2::reg, Cr2::clken);
        SimPads::update(ck, clock, clock && ck_level_);
    }

    void cts_moved() {
        if (on() && regs_.has(Cr3::reg, Cr3::ctse)) {
            sticky_ |= Sr::cts;
            kick();
        }
    }

    // ---- the transmitter -------------------------------------------------------------------------------

    void write_data(uint32_t value) {
        // "a read from the USART_SR register followed by a write": TC, and PE
        // with it (25.6.1).
        if (SimBus::from_dma()) {
            asked_ = false;
        }
        if (looked_) {
            if (!tc_as_seen || tc_seen_) {
                sticky_ &= ~static_cast<uint32_t>(Sr::tc);
            }
            sticky_ &= ~(seen_ & Sr::pe);
            seen_ &= ~static_cast<uint32_t>(Sr::pe);
            looked_ = false;
        }
        if (!sends()) {
            regs_.breach("DR written with the transmitter off (25.4.2)");
            return;
        }
        if (waits_) {
            regs_.breach("DR written with TXE clear: the character that waited is lost");
        }
        waits_ = true;
        waiting_word_ = static_cast<uint16_t>(value & 0x1FFu);
        kick();
        outputs();
    }

    /// Something other than an idle frame or a pause is on the wire.
    bool sending() const {
        return !segments_.empty() && segments_.front().part != Part::idle && segments_.front().part != Part::guard &&
               segments_.front().part != Part::turn;
    }

    /// Begin what there is to send, if the wire is free. The guard time holds
    /// TC alone: a character written before it is over goes out (25.4.11,
    /// ES0298 2.13.8).
    void kick() {
        if (!sends() || (!segments_.empty() && segments_.front().part != Part::guard)) {
            return;
        }
        begin(std::max(now(), free_at_));
    }
    /// `at`: the instant the frame before ended, or this one.
    void begin(double at) {
        const bool cts_stops = regs_.has(Cr3::reg, Cr3::ctse) && cts.seen;
        const bool data = waits_ && !cts_stops;
        const bool breaks = regs_.has(Cr1::reg, Cr1::sbk);   // CTS or not (25.4.14)
        if (preamble_) {
            preamble_ = false;
            // One bit of delay (25.6.4, TE's second note), then the idle frame,
            // which a card is not sent (25.4.11).
            double idle = 1.0;
            if (!card()) {
                ++counts_.preambles;
                counts_.unseen += tx.pads.empty();
                idle += frame_bits();
            }
            segments_.push_back({idle, true, Part::idle});
        } else if (breaks) {
            segments_.clear();
            push_low(lin() ? 13u : word_bits() + 2u);
            segments_.push_back({lin() ? 1.0 : stop_bits(), true, Part::break_stop});
        } else if (data) {
            segments_.clear();
            if (card()) {
                segments_.push_back({0.5, true, Part::turn});   // half a baud clock more (25.4.11)
            }
            word_ = waiting_word_;
            waits_ = false;
            push_frame();
        } else {
            return;
        }
        run_from(at);
    }
    void push_low(uint32_t bits) {
        for (uint32_t i = 0; i < bits; ++i) {
            push_bit(false, Part::break_low, false);
        }
    }
    /// One bit of the frame: as levels, as pulses under IrDA (25.4.12), with
    /// its clock under CLKEN (25.4.9).
    void push_bit(bool value, Part part, bool clocked) {
        if (infrared()) {
            const double pulse =
                regs_.has(Cr3::reg, Cr3::irlp) ? 3.0 * regs_.get(Gtpr::reg, Gtpr::psc) * tick_ / bit_ : 3.0 / 16;
            segments_.push_back({7.0 / 16, false, part});
            segments_.push_back({pulse, !value && !busy_, part});   // nothing encoded while it receives
            segments_.push_back({9.0 / 16 - pulse, false, part});
        } else if (synchronous() && part == Part::bit) {
            const bool second = regs_.has(Cr2::reg, Cr2::cpha);
            segments_.push_back({0.5, value, part, clocked && second});
            segments_.push_back({0.5, value, part, clocked && !second});
        } else {
            segments_.push_back({1.0, value, part});
        }
    }
    void push_frame() {
        const uint32_t n = word_bits();
        const uint32_t data = parity() ? n - 1u : n;
        const bool last_clock = regs_.has(Cr2::reg, Cr2::lbcl);
        push_bit(false, Part::start, false);
        for (uint32_t i = 0; i < data; ++i) {
            push_bit(((word_ >> i) & 1u) != 0u, Part::bit, i + 1u < n || last_clock);
        }
        if (parity()) {                       // it takes the place of the word's top bit (25.4.7)
            const uint32_t ones = static_cast<uint32_t>(std::popcount(word_ & ((1u << data) - 1u)));
            push_bit(((ones & 1u) != 0u) != regs_.has(Cr1::reg, Cr1::ps), Part::bit, last_clock);
        }
        segments_.push_back({stop_bits(), !infrared(), Part::stop});   // the encoder's output is low at rest
    }
    void run_from(double at) {
        tx_at_ = at;
        enter();
    }
    void enter() {
        const Segment& s = segments_.front();
        const bool rest = !infrared();
        tx_level_ = s.part == Part::idle || s.part == Part::turn || s.part == Part::guard || s.part == Part::break_stop
                        ? rest : s.level;
        if (s.part == Part::break_stop) {     // "reset by hardware during the stop bit of break" (25.6.4)
            regs_.set(Cr1::reg, Cr1::sbk, 0);
        }
        if (synchronous()) {
            // The receiver of a master samples on the capture edge, half way
            // through the bit, with no oversampling (25.4.9).
            if (s.part == Part::bit && segments_.size() % 2u == 0u && listens()) {
                shifted_.push_back(heard());
            }
            ck_level_ = s.clock != regs_.has(Cr2::reg, Cr2::cpol);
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
            const uint32_t guard = card() ? regs_.get(Gtpr::reg, Gtpr::gt) : 0u;
            if (!waits_ && guard != 0u) {     // TC after the guard time (25.4.11)
                segments_.push_back({static_cast<double>(guard), true, Part::guard});
                run_from(tx_at_);
                return;
            }
        } else if (done == Part::break_stop) {
            ++counts_.breaks;
        }
        // TC: a data frame over, and nothing behind it (25.4.2).
        if ((done == Part::stop || done == Part::guard) && !waits_) {
            sticky_ |= Sr::tc;
        }
        begin(tx_at_);
        outputs();
    }

    // ---- the receiver's line -----------------------------------------------------------------------------

    /// The pad this end listens to; its own on a single wire.
    bool heard() const { return one_wire() ? tx.seen : rx.seen; }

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
        // The decoder: a low pulse is a zero for one bit time, if it lasted two
        // PSC periods and this end is not sending (25.4.12).
        if (!level) {
            pulse_from_ = now();
        } else if (now() - pulse_from_ >= 2.0 * regs_.get(Gtpr::reg, Gtpr::psc) * tick_ && !sending()) {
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
            rx_part_ = Rx::start;
            rx_due_ = cycle(started_ + start_sampled() * bit_);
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

    // ---- the receiver's frame ------------------------------------------------------------------------------

    enum class Rx : uint8_t { start, word };

    /// When a bit's last sample is taken, in bits: the tenth of sixteen, the
    /// sixth of eight (figures 283 and 284).
    double start_sampled() const { return eight() ? 5.5 / 8 : 9.5 / 16; }
    double sample_time() const { return eight() ? 1.0 / 8 : 1.0 / 16; }

    /// One bit of the frame, by its samples: the majority of three, or the one
    /// in the middle.
    bool sampled(double bits, bool& noise) const {
        const double from = started_ + bits * bit_;
        if (regs_.has(Cr3::reg, Cr3::onebit)) {
            return level_at(from + bit_ / 2);
        }
        const double first = eight() ? 3.5 / 8 : 7.5 / 16;
        uint32_t ones = 0;
        for (uint32_t i = 0; i < 3u; ++i) {
            ones += level_at(from + (first + i * sample_time()) * bit_);
        }
        noise = noise || ones == 1u || ones == 2u;
        return ones >= 2u;
    }
    /// The start bit's two triples: 3, 5, 7 and 8, 9, 10 of sixteen (25.4.3).
    bool start_valid(bool& noise) const {
        constexpr double sixteen[] = {2.5, 4.5, 6.5, 7.5, 8.5, 9.5};
        constexpr double eighths[] = {1.5, 2.5, 3.5, 3.5, 4.5, 5.5};
        uint32_t ones[2] = {0, 0};
        for (uint32_t i = 0; i < 6u; ++i) {
            ones[i / 3u] += level_at(started_ + (eight() ? eighths[i] / 8 : sixteen[i] / 16) * bit_);
        }
        noise = ones[0] + ones[1] != 0u;
        return ones[0] <= 1u && ones[1] <= 1u;
    }
    /// When the frame is judged, in bits from its start: the stop bit's last
    /// sample, a bit into the one and a half (25.4.3).
    double frame_judged() const {
        const double word = 1.0 + word_bits();
        switch (regs_.get(Cr2::reg, Cr2::stop)) {
            case 1: return word + 0.5;                           // not sampled
            case 3: return word + 0.5 + start_sampled();         // the 16th, 17th and 18th
            default: return word + start_sampled();              // of two, the first alone
        }
    }
    /// When it is told: at the end of its stop bit, the first of two.
    double frame_told() const {
        const uint32_t stop = regs_.get(Cr2::reg, Cr2::stop);
        return 1.0 + word_bits() + (stop == 1u ? 0.5 : stop == 3u ? 1.5 : 1.0) + told_late;
    }

    void rx_step() {
        if (rx_part_ == Rx::start) {
            start_noise_ = false;
            if (!start_valid(start_noise_)) {
                ++counts_.false_starts;
                wait_for_start();
                return;
            }
            busy_ = true;
            rx_part_ = Rx::word;
            rx_due_ = cycle(started_ + frame_judged() * bit_);
            if (card()) {
                nack_due_ = cycle(started_ + (1.5 + word_bits()) * bit_);
            }
            return;
        }
        bool noise = start_noise_;
        const uint16_t word = word_so_far(noise);
        const uint32_t stop = regs_.get(Cr2::reg, Cr2::stop);
        const bool framed = stop == 1u || sampled(1.0 + word_bits() + (stop == 3u ? 0.5 : 0.0), noise);
        const double end = started_ + frame_bits() * bit_;
        const bool silent = regs_.has(Cr3::reg, Cr3::onebit) || infrared();
        coming_ = word;
        coming_errors_ = (framed ? 0u : static_cast<uint32_t>(Sr::fe)) |
                         (noise && !silent ? static_cast<uint32_t>(Sr::nf) : 0u);
        told_due_ = cycle(started_ + frame_told() * bit_);
        wait_for_start();
        high_since_ = std::max(high_since_, end);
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

    /// A line still low is no start: 25.4.3's sequence begins with ones.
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

    bool parity_bad(uint16_t word) const {
        return parity() && ((std::popcount(static_cast<uint32_t>(word)) & 1) != 0) != regs_.has(Cr1::reg, Cr1::ps);
    }

    /// A character whole, with the errors of its frame.
    void store(uint16_t word, uint32_t errors) {
        const uint32_t top = word_bits() - (parity() ? 2u : 1u);   // "the MSB bit of the data ... not the parity bit"
        const bool address = regs_.has(Cr1::reg, Cr1::wake) && ((word >> top) & 1u) != 0u;
        if (address) {
            mute((word & 0xFu) != regs_.get(Cr2::reg, Cr2::add));
        } else if (parity_bad(word) && !parity_unflagged) {   // an address's is not checked (25.4.7)
            errors |= Sr::pe;
        }
        if (muted()) {                        // "None of the reception status bits can be set" (25.4.6)
            return;
        }
        idle_wanted_ = true;                  // "not set again until the RXNE bit has been set itself" (25.6.1)
        if (full_) {
            sticky_ |= Sr::ore;               // ORE alone, and DR kept (25.6.1)
            ++counts_.lost;
            return;
        }
        counts_.written_over += unread_;
        full_ = unread_ = true;
        data_ = word;
        sticky_ |= errors;
        ++counts_.received;
    }

    uint32_t read_data() {
        if (!SimBus::from_dma()) {
            if (!full_) {
                ++counts_.empty_reads;
            } else if (regs_.has(Cr3::reg, Cr3::dmar)) {
                regs_.breach("the core read a character the DMA is owed (DMAR set)");
            }
        }
        // What the last read of SR saw is cleared, whoever reads DR: a flag
        // raised since stands (measured on an STM32F446, with a DMA as the
        // reader).
        if ((seen_ & Sr::idle) != 0u && idle_forgotten) {
            idle_wanted_ = false;
        }
        sticky_ &= ~seen_;
        seen_ = 0;
        full_ = unread_ = false;
        outputs();
        return data_;
    }

    /// A card's character with a bad parity: the line low for one bit, half a
    /// bit after the parity, so that the sender's 16th to 18th samples of the
    /// stop bit see it (figure 294).
    void nack_step() {
        nack_due_ = SimBus::never;
        if (nacking_) {
            nacking_ = false;
            outputs();
            return;
        }
        bool noise = false;
        if (sending() || !regs_.has(Cr3::reg, Cr3::nack) || !parity_bad(word_so_far(noise))) {
            return;
        }
        ++counts_.nacks;
        nacking_ = true;
        nack_due_ = cycle(started_ + (2.5 + word_bits()) * bit_);
        // Its own samples of the stop bit find the line low, and FE joins PE:
        // the manual says nothing of it, and no test rests on it.
        outputs();
    }

    // ---- silence ------------------------------------------------------------------------------------------------

    /// A whole idle frame, told once until another character (25.6.1). A mute
    /// receiver counts it whether one was told or not: RWU set on a line idle
    /// for a frame reads back clear (measured on an STM32F446).
    uint64_t idle_due() const {
        if (!listens() || !waiting_ || !decoded_ || synchronous() || told_due_ != SimBus::never) {
            return SimBus::never;
        }
        if (!idle_wanted_ && !(muted() && !regs_.has(Cr1::reg, Cr1::wake))) {
            return SimBus::never;
        }
        return cycle(high_since_ + frame_bits() * bit_);
    }
    void idle_line() {
        idle_wanted_ = false;
        if (muted()) {
            if (!regs_.has(Cr1::reg, Cr1::wake)) {
                mute(false);                  // out of mute mode, and IDLE stays down (25.4.6)
            }
            return;
        }
        sticky_ |= Sr::idle;
    }

    // ---- LIN's break (25.4.8) --------------------------------------------------------------------------------------

    /// The line back up: as many zeros as bits were sampled low.
    void delimiter() {
        if (!lin() && !breaks_without_lin) {
            return;
        }
        const double zeros = std::floor((now() - low_since_) / bit_ + 0.5 - sample_time());
        if (zeros >= (regs_.has(Cr2::reg, Cr2::lbdl) ? 11.0 : 10.0)) {
            sticky_ |= Sr::lbd;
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
    uint32_t resets_ = 0;
    uint32_t sticky_ = Sr::tc;        ///< the flags but RXNE and TXE, which are the two registers' state
    uint32_t seen_ = 0;               ///< of them, what the last read of SR saw
    bool looked_ = false;             ///< SR read since the last write of DR
    bool tc_seen_ = false;            ///< TC up in that read
    uint32_t broken_ = 0;             ///< the rules of agree() found broken and told
    bool lied_ = false;               ///< RTS's

    // The transmitter.
    bool waits_ = false;              ///< a character in DR, TXE down
    bool asked_ = false;              ///< the transmit request, raised and not answered
    uint16_t waiting_word_ = 0;
    std::deque<Segment> segments_{};
    uint16_t word_ = 0;
    bool preamble_ = false;
    bool tx_level_ = true;
    double tx_at_ = 0.0;              ///< the end of the segment going out
    double free_at_ = 0.0;            ///< the end of the last frame
    uint64_t tx_due_ = SimBus::never;

    // The receiver.
    bool full_ = false;               ///< RXNE
    bool unread_ = false;             ///< the character in DR never read, whatever RXNE says
    uint16_t data_ = 0;
    std::vector<Edge> edges_{};       ///< of the frame coming in
    std::vector<bool> shifted_{};     ///< a synchronous master's
    bool hears_ = true;               ///< the pad
    bool decoded_ = true;             ///< the line after the IrDA decoder
    bool waiting_ = true;             ///< no start bit seen
    bool busy_ = false;
    bool start_noise_ = false;
    Rx rx_part_ = Rx::start;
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

// ---- the simulated chip's table ----------------------------------------------------

/**
 * The simulated chip's USARTs (UsartV2Chip): 1 and 2 with every feature, 3 a
 * UART as an STM32F4's UART4 is (no clock, no smartcard, no half stop bits, no
 * flow control), 4 a USART with every mode and neither OVER8 nor ONEBIT, as the
 * STM32F1's are. Instance 1 sits on a bus at the core's rate and the others on
 * one the clock's rule keeps at 32 MHz or below. Every signal is on alternate
 * function 7 of the pads reset() names.
 */
struct SimUsart2 : SimChip {
    using PinPull = SimPull;
    using Options = UsartV2Options<SimChip>;

    static constexpr uint32_t core_hz = 64'000'000;
    static constexpr uint32_t slow_bus_most = 32'000'000;
    static constexpr uint8_t instances = 4;

    /// No core is measured here: the value only decides which of the two copies
    /// a run takes.
    static constexpr uint32_t copy_crossover = 16;
    static constexpr uint32_t dma_most_items = 0xFFFF;

    template <uint8_t n>
    static constexpr bool present() { return n >= 1u && n <= instances; }
    template <uint8_t n>
    static SimUsartV2& model() {
        static_assert(present<n>());
        return models_[n - 1u];
    }
    template <uint8_t n>
    static UsartV2Regs::Block<SimWord>& regs() { return blocks_[n - 1u]; }
    template <uint8_t n>
    static constexpr uint8_t irq() { return static_cast<uint8_t>(30u + n); }
    template <uint8_t n>
    static constexpr UsartV2Features features() { return n == 3u ? uart : n == 4u ? older : full; }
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

    /// The clock's rule for the slow bus: the smallest divider, a power of two,
    /// that keeps it in range.
    static constexpr uint32_t divider_for(uint8_t n, uint32_t hz) {
        uint32_t by = 1;
        while (n != 1u && hz / by > slow_bus_most) {
            by *= 2u;
        }
        return by;
    }
    template <uint8_t n, typename Clock>
    static constexpr uint32_t bus_hz() { return Clock::hz / divider_for(n, Clock::hz); }
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hz) { return hz / divider_for(n, hz); }
    /// By the divider in force, whatever the rule says.
    template <uint8_t n>
    static uint32_t bus_hz_now(uint32_t hz) { return hz / divider_[n - 1u]; }
    /// A test's hand on the clock tree: this bus divider from here on.
    template <uint8_t n>
    static void bus_divider(uint32_t by) {
        divider_[n - 1u] = by;
        model<n>().bus_period(by);
    }

    template <uint32_t mask>
    static void assign_bit(SimWord& word, bool on) {
        SimGuard guard;
        word = on ? word | mask : word & ~mask;
    }

    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() { return static_cast<uint8_t>(48u + 2u * n); }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() { return static_cast<uint8_t>(49u + 2u * n); }
    /// Any channel carries any request, but the last, which carries none: what
    /// a wrong placement is refused on.
    template <typename E, uint8_t n, bool transmit>
    static consteval bool engine_placed() { return E::channel != SimDma::channels - 1u; }
    template <typename Tx, typename Rx>
    static consteval bool engines_distinct() { return Tx::channel != Rx::channel; }
    template <typename E>
    static bool launch(std::span<const uint8_t> run) { return E::launch(run); }
    template <typename E, size_t size>
    static bool arm_ring(volatile void* data, uint8_t request, uint8_t (&storage)[size], DmaPriority level) {
        E::arm(data, request, storage, level);
        return E::start();
    }
    template <typename E>
    static uint8_t service_ring() {
        const uint8_t f = E::service();
        E::count_marks(f);
        return f;
    }

    /// The machine at time zero, the four instances on its bus, its pads, its
    /// interrupt lines and its DMA.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace, dma);
        route<1>({'A', 9}, {'A', 10}, {'A', 8}, {'A', 11}, {'A', 12});
        route<2>({'A', 2}, {'A', 3}, {'A', 4}, {'A', 0}, {'A', 1});
        route<3>({'B', 10}, {'B', 11}, {'B', 12}, {'B', 13}, {'B', 14});
        route<4>({'C', 6}, {'C', 7}, {'C', 8}, {'C', 9}, {'C', 10});
    }

private:
    static constexpr UsartV2Features full{.full = true, .over8 = true, .one_bit = true, .half_stops = true,
                                          .synchronous = true, .smartcard = true, .flow_control = true};
    static constexpr UsartV2Features uart{.over8 = true, .one_bit = true};
    static constexpr UsartV2Features older{.full = true, .half_stops = true, .synchronous = true, .smartcard = true,
                                           .flow_control = true};

    template <uint8_t n>
    static void route(SimPadName tx, SimPadName rx, SimPadName ck, SimPadName cts, SimPadName rts) {
        SimUsartV2& m = model<n>();
        SimPads::route(tx, 7, m.tx);
        SimPads::route(rx, 7, m.rx);
        SimPads::route(ck, 7, m.ck);
        SimPads::route(cts, 7, m.cts);
        SimPads::route(rts, 7, m.rts);
        divider_[n - 1u] = divider_for(n, core_hz);
        m.power_on(divider_[n - 1u]);
        SimBus::attach(m, &blocks_[n - 1u], sizeof blocks_[n - 1u]);
        SimBus::wire(irq<n>(), [](const void* self) { return static_cast<const SimUsartV2*>(self)->raised(); }, &m);
        SimDma::request(dma_rx_request<n>(),
                        [](const void* self) { return static_cast<const SimUsartV2*>(self)->dma_rx(); }, &m);
        SimDma::request(dma_tx_request<n>(),
                        [](const void* self) { return static_cast<const SimUsartV2*>(self)->dma_tx(); }, &m);
    }

    static inline std::array<uint32_t, instances> divider_{1, 2, 2, 2};
    static inline std::array<UsartV2Regs::Block<SimWord>, instances> blocks_{};
    static inline std::array<SimUsartV2, instances> models_{
        {{"USART1", full}, {"USART2", full}, {"UART3", uart}, {"USART4", older}}};
};

static_assert(UsartV2Chip<SimUsart2>);

} // namespace brio
