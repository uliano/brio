/*
 * sim_usart_v4.hpp
 *
 * ST's USART, version 4, and the low-power UART beside it, made of RAM: a
 * model of the block written from its manual, on the simulated bus and on
 * simulated wires (brio/host/sim_bus.hpp, sim_pads.hpp). SimUsartV4 is one
 * instance; SimUsart and SimLpuart are the chip's tables over four of the
 * one and one of the other, what brio/st/usart_v4.hpp and
 * brio/st/lpuart_v4.hpp ask of a family, so the drivers run on it as they
 * stand:
 *
 *     using A = brio::UsartV4<brio::SimUsart, 1>;    // any verb of the resource
 *     brio::SimUsart::reset();                       // the machine at time zero
 *     brio::SimPads::join({'A', 9}, {'C', 7});       // a wire from TX to an RX
 *     brio::SimBus::handler(A::irq(), [] { Port::isr(); });
 *
 * RM0444 ch. 33 is the source for the USART and ch. 34 for the LPUART;
 * RM0440 and RM0481 describe the two blocks in the same words. A sentence
 * the model takes from a measurement and not from the manual says so.
 *
 * TIME is the core's cycle (SimBus). A bit lasts USARTDIV periods of the
 * prescaled kernel clock (33.5.7; for the LPUART, BRR / 256 of them, 34.4.7)
 * and need not be a whole number of cycles, so each edge of a frame is
 * counted from the frame's start and not from the edge before. What goes out
 * is levels on a pad; what comes in is the edges the pad saw, and a frame's
 * samples are read out of them at the instants 33.5.6 gives. So two
 * instances at two rates disagree as two chips would, and a test that moves
 * the wire by hand is a sender like any other.
 *
 * What it does: the frames of 7, 8 and 9 bits with their parity, 0.5, 1, 1.5
 * and 2 stop bits, least or most significant bit first, each polarity, the
 * pads swapped; both FIFOs with their thresholds and the one-register mode;
 * the errors, each beside its character; break and idle frames; overrun and
 * its disable; mute mode; character match; the receiver time-out and the
 * block length; auto-baud, its four modes; LIN; the synchronous master and
 * its clock; the single wire; smartcard, NACK and retries included; IrDA;
 * RTS, CTS and the driver enable; the DMA requests; the wake-up flag.
 *
 * What it refuses, as a breach: a field written that the enable locks or
 * that the instance does not have; a mode set beside one the manual keeps
 * from it; a divisor below the smallest; a word written into a full
 * register or with the transmitter off; the block, its transmitter or its
 * clock taken away under a frame; any access with the clock gate closed.
 *
 * What it does not model: the synchronous slave (SLVEN is a breach), Stop
 * mode - WUF rises as it does with the core awake - and the analogue side
 * of a wire.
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
#include "st/lpuart_v4.hpp"
#include "st/regs/lpuart_v4.hpp"
#include "st/regs/usart_v4.hpp"
#include "st/usart_v4.hpp"

namespace brio {

class SimUsartV4 {
public:
    /// One set of names serves both blocks: every field the LPUART has is the
    /// USART's of the same name, at its place (st/lpuart_v4.hpp proves it);
    /// BRR's width and the bits it lacks are its own description's to judge.
    using Regs = UsartV4Regs;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Cr3 = Regs::Cr3;
    using Isr = Regs::Isr;
    using Icr = Regs::Icr;
    using Rqr = Regs::Rqr;

    SimUsartV4(const char* name, const UsartV4Features& features, bool low_power = false)
        : has(features), lpuart(low_power),
          regs_(low_power ? LpuartV4Regs::block : UsartV4Regs::block, name) {
        tx.name = "TX";
        rx.name = "RX";
        ck.name = "CK";
        rts.name = "RTS";
        cts.name = "CTS";
        tx.self = rx.self = cts.self = this;
        tx.moved = rx.moved = [](void* self) { static_cast<SimUsartV4*>(self)->pad_moved(); };
        cts.moved = [](void* self) { static_cast<SimUsartV4*>(self)->cts_moved(); };
    }
    SimUsartV4(const SimUsartV4&) = delete;
    SimUsartV4& operator=(const SimUsartV4&) = delete;

    /// What the instance has; a test may take a feature away.
    UsartV4Features has;
    const bool lpuart;

    /// The pads' ends. RTS carries the driver enable too (33.5.2).
    SimSignal tx, rx, ck, rts, cts;

    /// Measured on an STM32G0B1 and in no manual: a pad already handed to
    /// a block whose enable is down is held low.
    bool rests_low = false;
    /// Measured on the same chip and in no manual either: a receive request
    /// left unserved while two characters wait and a third comes is not seen
    /// again until DMAR has been down.
    bool wedges = false;
    /// How long after its last stop bit a character is told - its flags, its
    /// place in the FIFO, its request - in bits. The manual gives no figure
    /// for one stop bit; RXNE was measured from 2/64 of a bit before the end
    /// of the stop bit to 5/64 after it, one turn of the measuring loop
    /// included, on an STM32G0B1 and an STM32H523. So a sender's TC and its
    /// receiver's RXNE come in no fixed order, and a test runs at both ends:
    /// 0 and latest_told.
    double told_late = 0.0;
    static constexpr double latest_told = 1.0 / 16;

    // ---- what a test may ask ---------------------------------------------------

    struct Counts {
        uint32_t sent = 0;          ///< data frames sent whole
        uint32_t resent = 0;        ///< of them, after a NACK
        uint32_t breaks = 0;
        uint32_t preambles = 0;     ///< idle frames a rise of TE sent
        uint32_t unseen = 0;        ///< of them, with no pad to go out on
        uint32_t received = 0;      ///< frames stored
        uint32_t lost = 0;          ///< frames an overrun threw away
        uint32_t dropped = 0;       ///< frames kept from a DMA for an error (33.8.4, DDRE)
        uint32_t nacks = 0;         ///< NACKs given
        uint32_t false_starts = 0;
        uint32_t empty_reads = 0;   ///< reads of RDR with nothing in it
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
    /// The kernel clock's multiplexer: cycles of the core in one period of it,
    /// 0 for a source that does not run.
    void kernel_clock(uint8_t code, double cycles) {
        if (enabled() && code != kernel_code_) {
            regs_.breach("its kernel clock changed with UE set (33.5.6)");
        }
        kernel_code_ = code;
        kernel_ = cycles;
    }
    uint8_t kernel_clock() const { return kernel_code_; }
    /// Out of nothing: the clock gate closed, the kernel clock the bus's, the
    /// counts at zero.
    void power_on() {
        gate_ = false;
        kernel_code_ = 0;
        kernel_ = 1.0;
        rests_low = false;
        wedges = false;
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
        ck_level_ = false;
        outputs();
    }

    // ---- the lines out ------------------------------------------------------------

    /// The interrupt output (33.7, table 192).
    bool raised() const {
        const uint32_t cr1 = regs_.get(Cr1::reg);
        const uint32_t cr3 = regs_.get(Cr3::reg);
        const uint32_t s = status();
        const auto both = [](uint32_t enables, uint32_t enable, uint32_t flags, uint32_t flag) {
            return (enables & enable) != 0u && (flags & flag) != 0u;
        };
        return both(cr1, Cr1::rxneie, s, Isr::rxne | Isr::ore) || both(cr1, Cr1::txeie, s, Isr::txe) ||
               both(cr1, Cr1::tcie, s, Isr::tc) || both(cr1, Cr1::idleie, s, Isr::idle) ||
               both(cr1, Cr1::peie, s, Isr::pe) || both(cr1, Cr1::rtoie, s, Isr::rtof) ||
               both(cr1, Cr1::eobie, s, Isr::eobf) || both(cr1, Cr1::cmie, s, Isr::cmf) ||
               both(cr1, Cr1::txfeie, s, Isr::txfe) || both(cr1, Cr1::rxffie, s, Isr::rxff) ||
               both(regs_.get(Cr2::reg), Cr2::lbdie, s, Isr::lbdf) ||
               both(cr3, Cr3::eie, s, Isr::fe | Isr::ne | Isr::ore) || both(cr3, Cr3::ctsie, s, Isr::ctsif) ||
               both(cr3, Cr3::wufie, s, Isr::wuf) || both(cr3, Cr3::rxftie, s, Isr::rxft) ||
               both(cr3, Cr3::txftie, s, Isr::txft) || both(cr3, Cr3::tcbgtie, s, Isr::tcbgt);
    }
    bool dma_tx() const { return sends() && regs_.has(Cr3::reg, Cr3::dmat) && tx_.size() < depth(); }
    /// 33.8.4, DDRE set: the request is masked while an error flag stands.
    bool dma_rx() const {
        return on() && regs_.has(Cr3::reg, Cr3::dmar) && !rx_.empty() && !wedged_ &&
               !(regs_.has(Cr3::reg, Cr3::ddre) && (sticky_ & character_errors) != 0u);
    }

    // ---- the bus's side -------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (!gate_) {
            regs_.breach("read with its clock gate closed");
            return 0;
        }
        if (offset == Isr::reg.offset) {
            return status();
        }
        if (offset == Regs::Rdr::reg.offset) {
            return read_data();
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("written with its clock gate closed");
            return;
        }
        if (offset == Regs::Tdr::reg.offset) {
            write_data(value);
            return;
        }
        if (offset == Cr3::reg.offset && enabled() && Cr3::scarcnt.in(value) == 0u) {
            regs_.set(Cr3::reg, Cr3::scarcnt, 0);   // 33.8.4: the one value it takes with UE set
        }
        const uint32_t cr1 = regs_.get(Cr1::reg);
        const uint32_t rtor = regs_.get(Regs::Rtor::reg);
        const bool was_card = card();
        regs_.software_write(offset, value & ~absent(offset, value), bytes);
        wedged_ = wedged_ && regs_.has(Cr3::reg, Cr3::dmar);
        if (offset == Cr1::reg.offset) {
            control_moved(cr1);
        } else if (offset == Regs::Rtor::reg.offset && regs_.get(Regs::Rtor::reg) != rtor) {
            count_block();
        } else if (offset == Rqr::reg.offset) {
            request(value);
        } else if (offset == Icr::reg.offset) {
            clear(value);
        }
        // 33.8.3, CLKEN's steps for a smartcard: UE = 0, SCEN = 1, GTPR, CLKEN = 1, UE = 1.
        if (!enabled() && card() && regs_.has(Cr2::reg, Cr2::clken) &&
            (!was_card || offset == Regs::Gtpr::reg.offset)) {
            regs_.breach("CLKEN set before SCEN and GTPR in smartcard mode (33.8.3)");
        }
        outputs();
        kick();
    }

    uint64_t next() const { return std::min({told_due_, tx_due_, rx_due_, nack_due_, release_, idle_due(), timeout_due(), ck_due_}); }
    void run() {
        const uint64_t t = SimBus::now();
        if (release_ <= t) {                    // the decoder's bit is over (33.5.18)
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
        } else if (timeout_due() <= t) {
            timeout_ = false;
            sticky_ |= Isr::rtof;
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
    static constexpr uint32_t character_errors = Isr::pe | Isr::fe | Isr::ne;

    /// One stretch of a frame going out.
    enum class Part : uint8_t { idle, start, bit, stop, stop_check, break_low, break_stop, guard, turn };
    struct Segment {
        double bits;
        bool level;       ///< before TXINV
        Part part;
        bool clock = false;
    };
    struct Entry {
        uint16_t word;
        uint32_t errors;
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
    bool fifo() const { return regs_.has(Cr1::reg, Cr1::fifoen); }
    bool card() const { return regs_.has(Cr3::reg, Cr3::scen); }
    bool infrared() const { return regs_.has(Cr3::reg, Cr3::iren); }
    bool lin() const { return regs_.has(Cr2::reg, Cr2::linen); }
    bool one_wire() const { return regs_.has(Cr3::reg, Cr3::hdsel) || card(); }
    bool synchronous() const { return regs_.has(Cr2::reg, Cr2::clken) && !card(); }
    bool eight() const { return regs_.has(Cr1::reg, Cr1::over8); }
    bool parity() const { return regs_.has(Cr1::reg, Cr1::pce); }
    bool swapped() const { return regs_.has(Cr2::reg, Cr2::swap); }

    /// The word's length, the parity bit included (table 190).
    uint32_t word_bits() const {
        return regs_.has(Cr1::reg, Cr1::m1) ? 7u : regs_.has(Cr1::reg, Cr1::m0) ? 9u : 8u;
    }
    double stop_bits() const {
        constexpr double lengths[] = {1.0, 0.5, 2.0, 1.5};
        return lengths[regs_.get(Cr2::reg, Cr2::stop)];
    }
    double frame_bits() const { return 1.0 + word_bits() + stop_bits(); }
    size_t depth() const { return fifo() ? 8u : 1u; }
    /// The receive FIFO's places and RDR, which 33.8.9 counts beside them:
    /// RXFF rises at "RXFIFO size + 1". Nine were measured on an STM32G0B1.
    size_t rx_depth() const { return fifo() ? 9u : 1u; }

    /// CR3's threshold codes in characters (33.8.4).
    static size_t level(uint32_t code) {
        constexpr size_t of[] = {1, 2, 4, 6, 7, 8};
        return of[std::min<uint32_t>(code, 5u)];
    }

    /// One period of usart_ker_ck_pres, in cycles (33.8.14).
    double tick() const {
        constexpr double by[] = {1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256};
        return kernel_ * by[std::min<uint32_t>(regs_.get(Regs::Presc::reg), 11u)];
    }
    /// The divisor in ticks a bit (33.5.7, 34.4.7).
    double ticks_a_bit() const {
        const uint32_t brr = regs_.get(Regs::Brr::reg);
        if (lpuart) {
            return brr / 256.0;
        }
        return eight() ? ((brr & 0xFFF0u) | ((brr & 7u) << 1)) / 2.0 : brr;
    }
    /// Half a period of the smartcard's clock.
    double card_half() const { return std::max(1.0, tick() * (regs_.get(Regs::Gtpr::reg, Regs::Gtpr::psc) & 31u)); }
    /// One sample time in bits: what DEAT, DEDT and the time-out's margin count in.
    double sample_time() const { return eight() ? 1.0 / 8 : 1.0 / 16; }

    static uint64_t cycle(double at) { return static_cast<uint64_t>(std::llround(at)); }
    static double now() { return static_cast<double>(SimBus::now()); }

    // ---- a control register written -------------------------------------------------------

    /// The bits of a write this instance has not got (33.4): each a breach, and
    /// none sticks.
    uint32_t absent(uint32_t offset, uint32_t value) const {
        uint32_t missing = 0;
        const auto lacks = [&](bool there, uint32_t mask, const char* what) {
            if (!there && (value & mask) != 0u) {
                regs_.breach(std::string("this instance has no ") + what);
                missing |= value & mask;
            }
        };
        if (offset == Cr1::reg.offset) {
            lacks(has.fifo, Cr1::fifoen | Cr1::txfeie | Cr1::rxffie, "FIFO");
            lacks(has.exti_line != 0xFFu, Cr1::uesm, "wake-up from Stop");
            lacks(has.receiver_timeout, Cr1::rtoie, "receiver time-out");
        } else if (offset == Cr2::reg.offset) {
            lacks(has.lin, Cr2::linen | Cr2::lbdl | Cr2::lbdie, "LIN mode");
            lacks(has.synchronous || has.smartcard, Cr2::clken, "clock output");
            lacks(has.auto_baud, Cr2::abren | Cr2::abrmod, "auto-baud");
            lacks(has.receiver_timeout, Cr2::rtoen, "receiver time-out");
            lacks(false, Cr2::slven, "synchronous slave in this model");
        } else if (offset == Cr3::reg.offset) {
            lacks(has.fifo, Cr3::rxftcfg | Cr3::txftcfg | Cr3::rxftie | Cr3::txftie, "FIFO");
            lacks(has.exti_line != 0xFFu, Cr3::wus | Cr3::wufie, "wake-up from Stop");
            lacks(has.smartcard, Cr3::scen | Cr3::nack | Cr3::scarcnt | Cr3::tcbgtie, "smartcard mode");
            lacks(has.irda, Cr3::iren | Cr3::irlp, "IrDA mode");
        } else if (offset == Regs::Rtor::reg.offset && !lpuart) {
            lacks(has.receiver_timeout, ~0u, "receiver time-out");
        } else if (offset == Regs::Presc::reg.offset) {
            lacks(has.prescaler, ~0u, "prescaler");
        }
        return missing;
    }

    void control_moved(uint32_t before) {
        const uint32_t now_set = regs_.get(Cr1::reg) & ~before;
        const uint32_t gone = before & ~regs_.get(Cr1::reg);
        if ((gone & Cr1::ue) != 0u) {
            if (sending() || !tx_.empty()) {
                regs_.breach("UE cleared before the last frame was out (33.5.5)");
            }
            stop_all();
            return;
        }
        if (!enabled()) {
            return;
        }
        const bool rose = (now_set & Cr1::ue) != 0u;
        if (rose) {
            agree();
            bit_ = ticks_a_bit() * tick();
            sticky_ = Isr::tc | (card() ? static_cast<uint32_t>(Isr::tcbgt) : 0u);
            abr_wanted_ = regs_.has(Cr2::reg, Cr2::abren);
            if (synchronous()) {
                ck_level_ = regs_.has(Cr2::reg, Cr2::cpol);
            } else if (card() && regs_.has(Cr2::reg, Cr2::clken)) {
                ck_at_ = now() + card_half();
                ck_due_ = cycle(ck_at_);
            }
            decoded_ = true;
        }
        if ((gone & Cr1::te) != 0u) {
            if (sending()) {
                regs_.breach("TE cleared under a frame (33.5.5)");
            }
            segments_.clear();
            tx_due_ = SimBus::never;
            driver_on_ = tc_waits_ = false;
            sticky_ |= Isr::tc;
        }
        if (regs_.has(Cr1::reg, Cr1::te) && (rose || (now_set & Cr1::te) != 0u) && !card()) {
            preamble_ = true;     // no idle frame in smartcard mode (33.5.17)
        }
        if ((gone & Cr1::re) != 0u) {
            listen_no_more();
            block_ = 0;
        }
        if (regs_.has(Cr1::reg, Cr1::re) && (rose || (now_set & Cr1::re) != 0u)) {
            outputs();            // a wire of its own is let go or driven first
            hears_ = heard();
            idle_wanted_ = true;
            high_since_ = now();
        }
        if ((gone & Cr1::mme) != 0u) {
            muted_ = false;
        }
        if ((gone & Cr1::uesm) != 0u) {
            sticky_ &= ~Isr::wuf;
        }
    }

    /// What the manual keeps apart, judged as the enable rises.
    void agree() {
        const uint32_t cr1 = regs_.get(Cr1::reg);
        const uint32_t cr2 = regs_.get(Cr2::reg);
        const uint32_t cr3 = regs_.get(Cr3::reg);
        const auto never = [&](bool mode, bool with, const char* what) {
            if (mode && with) {
                regs_.breach(std::string("UE set with ") + what);
            }
        };
        const bool clken = (cr2 & Cr2::clken) != 0u;
        const bool hdsel = (cr3 & Cr3::hdsel) != 0u;
        const uint32_t psc = regs_.get(Regs::Gtpr::reg, Regs::Gtpr::psc);
        never(true, kernel_ == 0.0, "its kernel clock not running");
        never(true, (cr1 & Cr1::m0) != 0u && (cr1 & Cr1::m1) != 0u, "a reserved word length");
        never(lin(), (cr2 & Cr2::stop) != 0u || clken || card() || hdsel || infrared(), "LIN beside another mode (33.5.13)");
        never(lin(), word_bits() != 8u || eight() || fifo(), "LIN and a frame it has not (33.5.13, 33.8.1)");
        never(hdsel, lin() || clken || card() || infrared(), "the single wire beside another mode (33.5.15)");
        never(infrared(), lin() || clken || card() || hdsel || (cr2 & Cr2::stop) != 0u, "IrDA beside another mode (33.5.18)");
        never(infrared(), eight() || fifo(), "IrDA and OVER8 or the FIFO (33.8.1)");
        never(infrared(), psc == 0u, "IrDA and PSC = 0 (33.5.18)");
        never(card(), lin() || hdsel || infrared(), "smartcard beside another mode (33.5.17)");
        never(card(), eight() || (cr1 & Cr1::m1) != 0u, "smartcard and a frame it has not (33.8.1)");
        never(card(), psc > 31u || (clken && psc == 0u), "a smartcard clock prescaler it has not (33.8.6)");
        never(!card(), (cr2 & Cr2::stop) == Cr2::stop.of(3) || (cr2 & Cr2::stop) == Cr2::stop.of(1), "a smartcard's stop bits");
        never(synchronous(), !has.synchronous, "a synchronous clock it has not");
        never(true, Cr3::rxftcfg.in(cr3) > 5u || Cr3::txftcfg.in(cr3) > 5u, "a reserved FIFO threshold");
        never(true, Cr3::wus.in(cr3) == 1u, "a reserved wake-up event");
        never(true, regs_.get(Regs::Presc::reg) > 11u, "a reserved prescaler");
        const uint32_t brr = regs_.get(Regs::Brr::reg);
        never(lpuart, brr < 0x300u, "a divisor below 0x300 (34.4.7)");
        never(!lpuart, eight() ? ((brr & 0xFFF0u) | ((brr & 7u) << 1)) < 16u : brr < 16u, "USARTDIV below 16 (33.5.7)");
        never(!lpuart && eight(), (brr & 8u) != 0u, "BRR[3] set under OVER8 (33.5.7)");
    }

    /// UE = 0: "all current operations are discarded ... all the USART_ISR
    /// status flags are reset" (33.8.1).
    void stop_all() {
        tx_.clear();
        rx_.clear();
        segments_.clear();
        preamble_ = break_ = driver_on_ = tc_waits_ = halted_ = nacked_ = false;
        tries_ = 0;
        free_at_ = 0.0;
        tx_level_ = !regs_.has(Cr3::reg, Cr3::iren);
        tx_due_ = SimBus::never;
        sticky_ = Isr::tc;
        muted_ = false;
        wedged_ = false;
        block_ = 0;
        ck_due_ = SimBus::never;
        release_ = SimBus::never;
        timeout_ = false;
        listen_no_more();
    }

    void request(uint32_t strobes) {
        if (lpuart && (strobes & Rqr::abrrq) != 0u) {
            return;
        }
        if ((strobes & Rqr::rxfrq) != 0u) {
            rx_.clear();
        }
        if ((strobes & Rqr::txfrq) != 0u) {
            if (!fifo() && !card()) {
                regs_.breach("TXFRQ without the FIFO and outside smartcard mode (33.8.8)");
            }
            tx_.clear();
            halted_ = false;
        }
        if ((strobes & Rqr::mmrq) != 0u && listens() && regs_.has(Cr1::reg, Cr1::mme)) {
            // Not entered once the idle frame has gone by (33.5.10).
            const bool by_mark = regs_.has(Cr1::reg, Cr1::wake);
            muted_ = by_mark || waiting_ == false || !idle_gone();
        }
        if ((strobes & Rqr::sbkrq) != 0u && sends()) {
            break_ = true;
        }
        if ((strobes & Rqr::abrrq) != 0u) {
            sticky_ &= ~(Isr::abrf | Isr::abre);
            abr_wanted_ = regs_.has(Cr2::reg, Cr2::abren);
        }
    }

    void clear(uint32_t mask) {
        sticky_ &= ~(mask & (Icr::pecf | Icr::fecf | Icr::necf | Icr::orecf | Icr::idlecf | Icr::tccf | Icr::lbdcf |
                             Icr::ctscf | Icr::rtocf | Icr::eobcf | Icr::udrcf | Icr::cmcf | Icr::wucf));
        if ((mask & Icr::tcbgtcf) != 0u) {
            sticky_ &= ~Isr::tcbgt;
        }
        if ((mask & Icr::fecf) != 0u) {
            halted_ = false;
        }
        if ((mask & Icr::eobcf) != 0u) {
            block_ = 0;
        }
    }

    // ---- the status register ----------------------------------------------------------------

    uint32_t status() const {
        if (!on()) {
            return Isr::reg.reset | (fifo() ? static_cast<uint32_t>(Isr::txfe) : 0u);
        }
        uint32_t s = sticky_;
        const auto say = [&s](const Field& f, bool up) { s |= up ? f.mask : 0u; };
        say(Isr::rxne, !rx_.empty());
        say(Isr::txe, tx_.size() < depth());
        say(Isr::teack, sends());
        say(Isr::reack, listens());
        say(Isr::busy, busy_);
        say(Isr::rwu, muted_);
        say(Isr::sbkf, break_ || breaking());
        say(Isr::cts, regs_.has(Cr3::reg, Cr3::ctse) && !cts.seen);
        if (fifo()) {
            say(Isr::txfe, tx_.empty());
            say(Isr::rxff, rx_.size() == rx_depth());
            say(Isr::rxft, rx_.size() >= level(regs_.get(Cr3::reg, Cr3::rxftcfg)));
            say(Isr::txft, 8u - tx_.size() >= level(regs_.get(Cr3::reg, Cr3::txftcfg)));
        }
        return s;
    }

    // ---- the pads ---------------------------------------------------------------------------------

    void outputs() {
        SimSignal& out = swapped() ? rx : tx;
        SimSignal& in = swapped() ? tx : rx;
        const bool line = tx_level_ != regs_.has(Cr2::reg, Cr2::txinv);
        // The single wire is let go between frames (33.5.15); a card's is held
        // high through an open drain, and pulled low by a NACK.
        const bool held = sends() && (!regs_.has(Cr3::reg, Cr3::hdsel) || sending());
        if (nacking_) {
            SimPads::update(out, true, false);
        } else if (!on() && rests_low) {
            SimPads::update(out, true, false);
        } else {
            SimPads::update(out, held, held && line);
        }
        SimPads::update(in, false, false);
        const bool de = regs_.has(Cr3::reg, Cr3::dem);
        const bool rtse = regs_.has(Cr3::reg, Cr3::rtse);
        const bool full = rx_.size() == rx_depth();   // "RTS is asserted only when RXFIFO is full"
        SimPads::update(rts, on() && (de || rtse), on() && (de ? driver_on_ != regs_.has(Cr3::reg, Cr3::dep) : full));
        // A card's clock runs whatever UE says (33.8.1); here from the enable on.
        const bool clock = on() && regs_.has(Cr2::reg, Cr2::clken);
        SimPads::update(ck, clock, clock && ck_level_);
    }

    void cts_moved() {
        if (on() && regs_.has(Cr3::reg, Cr3::ctse)) {
            sticky_ |= Isr::ctsif;
            kick();
        }
    }

    // ---- the transmitter -------------------------------------------------------------------------------

    void write_data(uint32_t value) {
        if (!sends()) {
            regs_.breach("TDR written with the transmitter off (33.5.5)");
            return;
        }
        if (tx_.size() >= depth()) {
            regs_.breach("TDR written with no room in it: the word is lost");
            return;
        }
        tx_.push_back(static_cast<uint16_t>(value & 0x1FFu));
        sticky_ &= ~(Isr::tc | Isr::tcbgt);
        if (card()) {
            block_ = 0;           // "reset when TXE = 0" (33.8.7)
        }
        kick();
    }

    /// Something other than an idle frame or a pause is on the wire.
    bool sending() const {
        return !segments_.empty() && segments_.front().part != Part::idle && segments_.front().part != Part::guard &&
               segments_.front().part != Part::turn;
    }
    bool breaking() const { return !segments_.empty() && segments_.front().part == Part::break_low; }

    /// Begin what there is to send, if the wire is free.
    void kick() {
        if (!segments_.empty() || !sends()) {
            return;
        }
        begin(std::max(now(), free_at_));
    }
    /// `at`: the instant the frame before ended, or this one.
    void begin(double at) {
        const bool cts_stops = regs_.has(Cr3::reg, Cr3::ctse) && cts.seen;
        const bool data = !tx_.empty() && !cts_stops && !halted_;
        const bool follows = at == free_at_;
        if (preamble_) {
            preamble_ = false;
            ++counts_.preambles;
            counts_.unseen += (swapped() ? rx : tx).pads.empty();
            segments_.push_back({frame_bits(), true, Part::idle});
        } else if (!break_ && !data) {
            if (driver_on_) {                 // 33.8.1, DEDT: nothing starts before it is over
                segments_.push_back({driver_time(Cr1::dedt), true, Part::turn});
                driver_ends_ = true;
                run_from(at);
            }
            return;
        } else {
            if (regs_.has(Cr3::reg, Cr3::dem) && !driver_on_) {
                driver_on_ = true;
                segments_.push_back({driver_time(Cr1::deat), true, Part::turn});
            } else if (card() && !follows) {
                segments_.push_back({0.5, true, Part::turn});   // half a baud clock more (33.5.17)
            }
            if (break_) {                     // before the FIFO, however full (33.5.5)
                break_ = false;
                push_low(lin() ? 13u : word_bits() + 2u, Part::break_low);
                segments_.push_back({2.0, true, Part::break_stop});
            } else {
                word_ = tx_.front();
                tx_.pop_front();
                tries_ = 0;
                push_frame();
            }
        }
        run_from(at);
    }
    double driver_time(const Field& f) const {
        const double n = regs_.get(Cr1::reg, f);
        if (!lpuart) {
            return n * sample_time();
        }
        // 34.4.15: 1 + DEAT x P periods of the prescaled clock, P BRR[20:11], or
        // 1 + DEAT of them where P is 0.
        const uint32_t p = regs_.get(Regs::Brr::reg) >> 11;
        return (1.0 + n * (p != 0u ? p : 1u)) * tick() / bit_;
    }
    void push_low(uint32_t bits, Part part) {
        for (uint32_t i = 0; i < bits; ++i) {
            push_bit(false, part, false);
        }
    }
    /// One bit of the frame: as levels, as pulses under IrDA (33.5.18), with
    /// its clock under CLKEN (33.5.14).
    void push_bit(bool value, Part part, bool clocked) {
        if (infrared()) {
            const double pulse = regs_.has(Cr3::reg, Cr3::irlp)
                                     ? 3.0 * regs_.get(Regs::Gtpr::reg, Regs::Gtpr::psc) * tick() / bit_
                                     : 3.0 / 16;
            segments_.push_back({7.0 / 16, false, part});
            segments_.push_back({pulse, !value && waiting_, part});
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
        const bool inverted = regs_.has(Cr2::reg, Cr2::datainv);
        const bool last_clock = regs_.has(Cr2::reg, Cr2::lbcl);
        push_bit(false, Part::start, false);
        for (uint32_t i = 0; i < data; ++i) {
            const uint32_t at = regs_.has(Cr2::reg, Cr2::msbfirst) ? data - 1u - i : i;
            push_bit((((word_ >> at) & 1u) != 0u) != inverted, Part::bit, i + 1u < n || last_clock);
        }
        if (parity()) {                       // it takes the place of the word's top bit (33.5.12)
            const uint32_t ones = static_cast<uint32_t>(std::popcount(word_ & ((1u << data) - 1u)));
            push_bit((((ones & 1u) != 0u) != regs_.has(Cr1::reg, Cr1::ps)) != inverted, Part::bit, last_clock);
        }
        const bool rest = !infrared();        // the encoder's output is low at rest
        if (card()) {
            segments_.push_back({1.0, true, Part::stop});
            segments_.push_back({std::max(stop_bits() - 1.0, 0.5), true, Part::stop_check});
        } else {
            segments_.push_back({stop_bits(), rest, Part::stop});
        }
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
        if (synchronous()) {
            const bool clocked = s.clock;
            // The receiver of a master samples on the capture edge, half way
            // through the bit, with no oversampling (33.5.14).
            if (s.part == Part::bit && segments_.size() % 2u == 0u && listens()) {
                shifted_.push_back(input());
            }
            ck_level_ = clocked != regs_.has(Cr2::reg, Cr2::cpol);
        }
        if (s.part == Part::stop_check && !heard()) {
            nacked_ = true;                   // the line low, and not by this end (33.5.17)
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
        if (done == Part::stop || done == Part::stop_check) {
            if (nacked_) {
                again();
                return;
            }
            ++counts_.sent;
            if (card()) {
                sticky_ |= Isr::tcbgt;
                const uint32_t guard = regs_.get(Regs::Gtpr::reg, Regs::Gtpr::gt);
                if (guard != 0u) {
                    segments_.push_back({static_cast<double>(guard), true, Part::guard});
                    run_from(tx_at_);
                    return;
                }
            }
            all_sent();
        } else if (done == Part::guard) {
            all_sent();
        } else if (done == Part::break_stop) {
            ++counts_.breaks;
        } else if (done == Part::turn && driver_ends_) {
            driver_ends_ = driver_on_ = false;
            free_at_ = 0.0;
            if (tc_waits_ && tx_.empty()) {
                sticky_ |= Isr::tc;
            }
            tc_waits_ = false;
        }
        begin(tx_at_);
        outputs();
    }
    /// TC: a data frame over, and nothing behind it (33.5.5). Under DEM it
    /// waits for the end of DEDT and rises as DE falls, which the manual does
    /// not say: measured on an STM32H562's USART2 and LPUART1. A word written
    /// during DEDT keeps DE up and TC down (the same USART2).
    void all_sent() {
        tc_waits_ = tx_.empty() && driver_on_;
        if (tx_.empty() && !driver_on_) {
            sticky_ |= Isr::tc;
        }
    }
    /// The same character once more, 2.5 bits after its NACK was seen, or the
    /// end of the tries (33.5.17).
    void again() {
        nacked_ = false;
        if (tries_ < regs_.get(Cr3::reg, Cr3::scarcnt)) {
            ++tries_;
            ++counts_.resent;
            segments_.push_back({2.0, true, Part::turn});   // the check was half a bit ago
            push_frame();
            run_from(tx_at_);
            return;
        }
        sticky_ |= Isr::fe | Isr::tc;
        halted_ = true;
        outputs();
    }

    // ---- the receiver's line -----------------------------------------------------------------------------

    /// The pad this end listens to, after RXINV; its own on a single wire.
    bool heard() const {
        const SimSignal& pad = one_wire() != swapped() ? tx : rx;
        return pad.seen != regs_.has(Cr2::reg, Cr2::rxinv);
    }
    bool input() const { return heard() != regs_.has(Cr2::reg, Cr2::datainv); }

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
        // PSC periods and this end is not sending (33.5.18).
        if (!level) {
            pulse_from_ = now();
        } else if (now() - pulse_from_ >= 2.0 * regs_.get(Regs::Gtpr::reg, Regs::Gtpr::psc) * tick() && !sending()) {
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
            if (lin()) {
                delimiter();
            }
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
            falls_ = 0;
            rx_part_ = Rx::start;
            rx_due_ = cycle(started_ + start_sampled() * bit_);
        }
        edges_.push_back({SimBus::now(), level});
        if (measuring_) {
            measure(level);
        } else if (abr_wanted_ && !level && edges_.size() == 1u) {
            abr_wanted_ = false;
            measuring_ = true;
            measured_ = 0.0;
            rx_due_ = SimBus::never;
        }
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

    /// When the start bit's last sample is taken, in bits: the tenth of
    /// sixteen, the sixth of eight; the middle for the LPUART (34.4.6).
    double start_sampled() const { return lpuart ? 0.5 : eight() ? 5.5 / 8 : 9.5 / 16; }

    /// One bit of the frame, by its samples (figures 320 and 321, table 187).
    bool sampled(double bits, bool& noise) const {
        const double from = started_ + bits * bit_;
        if (lpuart || regs_.has(Cr3::reg, Cr3::onebit)) {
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
    /// The start bit's two triples: 3, 5, 7 and 8, 9, 10 of sixteen (33.5.6).
    bool start_valid(bool& noise) const {
        if (lpuart) {
            return !level_at(started_ + bit_ / 2);
        }
        constexpr double sixteen[] = {2.5, 4.5, 6.5, 7.5, 8.5, 9.5};
        constexpr double eighths[] = {1.5, 2.5, 3.5, 3.5, 4.5, 5.5};
        uint32_t ones[2] = {0, 0};
        for (uint32_t i = 0; i < 6u; ++i) {
            ones[i / 3u] += level_at(started_ + (eight() ? eighths[i] / 8 : sixteen[i] / 16) * bit_);
        }
        noise = ones[0] + ones[1] != 0u;
        return ones[0] <= 1u && ones[1] <= 1u;
    }
    /// When the frame is judged, in bits from its start.
    double frame_judged() const {
        const double word = 1.0 + word_bits();
        switch (regs_.get(Cr2::reg, Cr2::stop)) {
            case 1: return word + 0.5;
            case 2: return word + (lpuart ? 1.5 : 1.0);
            case 3: return word + 1.5;
            default: return word + (lpuart ? 10.0 / 16 : start_sampled());
        }
    }

    /// When it is told: at the end of its stop bit - the first of two, "the
    /// RXNE flag is set at the end of the first stop bit" (33.5.6) - and
    /// `told_late` after.
    double frame_told() const {
        const uint32_t stop = regs_.get(Cr2::reg, Cr2::stop);
        return std::max(frame_judged(), 1.0 + word_bits() + (stop == 1u ? 0.5 : 1.0)) + told_late;
    }

    void rx_step() {
        if (rx_part_ == Rx::start) {
            start_noise_ = false;
            if (!start_valid(start_noise_)) {
                ++counts_.false_starts;
                if (lpuart) {
                    sticky_ |= Isr::ne;       // 34.4.6
                }
                wait_for_start();
                return;
            }
            busy_ = true;
            timeout_ = false;
            if (regs_.has(Cr1::reg, Cr1::uesm) && regs_.get(Cr3::reg, Cr3::wus) == 2u) {
                sticky_ |= Isr::wuf;
            }
            rx_part_ = Rx::word;
            rx_due_ = cycle(started_ + frame_judged() * bit_);
            if (card()) {
                nack_due_ = cycle(started_ + (1.5 + word_bits()) * bit_);
            }
            return;
        }
        bool noise = start_noise_;
        std::vector<bool> bits(word_bits());
        for (uint32_t i = 0; i < bits.size(); ++i) {
            bits[i] = sampled(1.0 + i, noise);
        }
        const uint32_t stop = regs_.get(Cr2::reg, Cr2::stop);
        const double stop_at = 1.0 + word_bits() + (stop == 3u || (stop == 2u && lpuart) ? (lpuart ? 1.0 : 0.5) : 0.0);
        const bool framed = stop == 1u || sampled(stop_at, noise);
        const double end = started_ + frame_bits() * bit_;
        const bool echo_of_nack = card() && !framed && sending();
        busy_ = false;
        timeout_ = true;                      // counted from here (33.5.16)
        timeout_from_ = stop == 1u ? started_ + (1.0 + word_bits()) * bit_ : end;
        const bool quiet = nacking_ || nack_given_;
        nack_given_ = false;
        wait_for_start();
        high_since_ = std::max(high_since_, end);
        idle_wanted_ = true;
        const bool silent = lpuart || regs_.has(Cr3::reg, Cr3::onebit) || infrared();
        if (!quiet && !echo_of_nack) {
            coming_ = bits;
            coming_errors_ = (framed || (card() && sending()) ? 0u : static_cast<uint32_t>(Isr::fe)) |
                             (noise && !silent ? static_cast<uint32_t>(Isr::ne) : 0u) |
                             (abr_failed(bits) ? static_cast<uint32_t>(Isr::fe) : 0u);
            told_due_ = cycle(started_ + frame_told() * bit_);
        }
        outputs();
    }
    /// The character that was judged, told.
    void tell() {
        told_due_ = SimBus::never;
        store(coming_, coming_errors_);
        outputs();
    }

    void wait_for_start() {
        waiting_ = true;
        busy_ = false;
        measuring_ = false;
        rx_due_ = SimBus::never;
        // A line still low is no start: 33.5.6's sequence begins with ones.
    }
    void listen_no_more() {
        wait_for_start();
        told_due_ = SimBus::never;
        idle_wanted_ = false;
        nack_due_ = SimBus::never;
        nacking_ = nack_given_ = false;
        bad_ = 0;
        shifted_.clear();
        measuring_ = false;
    }

    /// The bits as they came, first to last, into a word (33.5.12, 33.8.3).
    static uint16_t assemble(const std::vector<bool>& bits, uint32_t data, bool msb_first, bool inverted) {
        uint32_t word = 0;
        for (uint32_t i = 0; i < bits.size(); ++i) {
            const uint32_t at = i < data && msb_first ? data - 1u - i : i;
            word |= static_cast<uint32_t>(bits[i] != inverted) << at;
        }
        return static_cast<uint16_t>(word);
    }
    uint16_t word_of(const std::vector<bool>& bits) const {
        const uint32_t data = word_bits() - (parity() ? 1u : 0u);
        return assemble(bits, data, regs_.has(Cr2::reg, Cr2::msbfirst), regs_.has(Cr2::reg, Cr2::datainv));
    }
    bool parity_bad(uint16_t word) const {
        return parity() && ((std::popcount(static_cast<uint32_t>(word)) & 1) != 0) != regs_.has(Cr1::reg, Cr1::ps);
    }

    /// A character whole, with the errors of its frame.
    void store(const std::vector<bool>& bits, uint32_t errors) {
        const uint16_t word = word_of(bits);
        errors |= parity_bad(word) ? static_cast<uint32_t>(Isr::pe) : 0u;
        const uint32_t top = parity() ? word_bits() - 2u : word_bits() - 1u;
        const bool addressed = ((word >> top) & 1u) != 0u && address_matches(word, top);
        if (regs_.has(Cr1::reg, Cr1::mme) && regs_.has(Cr1::reg, Cr1::wake) && ((word >> top) & 1u) != 0u) {
            muted_ = !addressed;              // an address, this end's or another's (33.5.10)
        }
        if (muted_) {
            return;
        }
        ++block_;
        count_block();
        if ((word & ((2u << top) - 1u) & 0xFFu) == regs_.get(Cr2::reg, Cr2::add)) {
            sticky_ |= Isr::cmf;
        }
        const uint32_t wake = regs_.get(Cr3::reg, Cr3::wus);
        if (regs_.has(Cr1::reg, Cr1::uesm) &&
            (wake == 3u || (wake == 0u && addressed && (!fifo() || regs_.has(Cr1::reg, Cr1::mme))))) {
            sticky_ |= Isr::wuf;              // 33.5.21
        }
        push(word, errors);
    }
    bool address_matches(uint16_t word, uint32_t top) const {
        const uint32_t bits = regs_.has(Cr2::reg, Cr2::addm7) ? std::min(top, 8u) : 4u;
        const uint32_t mask = (1u << bits) - 1u;
        return ((word ^ regs_.get(Cr2::reg, Cr2::add)) & mask) == 0u;
    }
    void push(uint16_t word, uint32_t errors) {
        if (errors != 0u && regs_.has(Cr3::reg, Cr3::dmar) && !regs_.has(Cr3::reg, Cr3::ddre)) {
            sticky_ |= errors;                // the flag, and the character kept from the channel
            ++counts_.dropped;
            return;
        }
        if (regs_.has(Cr3::reg, Cr3::ovrdis)) {
            rx_.clear();                      // RDR written over, the FIFO bypassed (33.8.4)
        } else if (rx_.size() == rx_depth()) {
            sticky_ |= Isr::ore;
            ++counts_.lost;
            return;
        }
        wedged_ = wedged_ || (wedges && regs_.has(Cr3::reg, Cr3::dmar) && rx_.size() >= 2u);
        rx_.push_back({word, errors});
        ++counts_.received;
        if (rx_.size() == 1u) {
            sticky_ |= errors;
        }
    }
    uint32_t read_data() {
        if (rx_.empty()) {
            ++counts_.empty_reads;
            return last_read_;
        }
        last_read_ = rx_.front().word;
        rx_.pop_front();
        if (!rx_.empty()) {
            sticky_ |= rx_.front().errors;    // the flags of the entry now at the head (33.5.4)
        }
        outputs();
        return last_read_;
    }

    void count_block() {
        if (has.receiver_timeout && block_ >= regs_.get(Regs::Rtor::reg, Regs::Rtor::blen) + 4u) {
            sticky_ |= Isr::eobf;
        }
    }

    /// A card's character with a bad parity: the line low for one bit, half a
    /// bit after the parity, until the tries are used up (33.5.17).
    void nack_step() {
        nack_due_ = SimBus::never;
        if (nacking_) {
            nacking_ = false;
            outputs();
            return;
        }
        bool noise = false;
        std::vector<bool> bits(word_bits());
        for (uint32_t i = 0; i < bits.size(); ++i) {
            bits[i] = sampled(1.0 + i, noise);
        }
        if (sending() || !parity_bad(word_of(bits))) {
            bad_ = 0;
            return;
        }
        const uint32_t tries = regs_.get(Cr3::reg, Cr3::scarcnt);
        if (!regs_.has(Cr3::reg, Cr3::nack) || (tries != 0u && bad_ == tries)) {
            bad_ = 0;
            return;
        }
        ++counts_.nacks;
        nacking_ = true;
        if (tries != 0u) {
            ++bad_;
            nack_given_ = true;               // not told: the card sends it again
        }
        nack_due_ = cycle(started_ + (2.5 + word_bits()) * bit_);
        outputs();
    }

    // ---- silence ------------------------------------------------------------------------------------------------

    /// A whole idle frame, told once until another character (33.8.9).
    uint64_t idle_due() const {
        if (!listens() || !waiting_ || !decoded_ || synchronous()) {
            return SimBus::never;
        }
        if (!idle_wanted_ && !(muted_ && !regs_.has(Cr1::reg, Cr1::wake))) {
            return SimBus::never;
        }
        return cycle(high_since_ + frame_bits() * bit_);
    }
    bool idle_gone() const { return decoded_ && now() >= high_since_ + frame_bits() * bit_; }
    void idle_line() {
        idle_wanted_ = false;
        if (muted_) {
            muted_ = regs_.has(Cr1::reg, Cr1::wake);   // out of mute mode, and IDLE stays down
            return;
        }
        sticky_ |= Isr::idle;
    }
    /// More than RTO bits and two sample times with no start bit (33.8.9).
    uint64_t timeout_due() const {
        if (!timeout_ || !waiting_ || !listens() || !regs_.has(Cr2::reg, Cr2::rtoen)) {
            return SimBus::never;
        }
        const double bits = regs_.get(Regs::Rtor::reg, Regs::Rtor::rto) + 2.0 * sample_time();
        return cycle(timeout_from_ + bits * bit_);
    }

    // ---- LIN's break (33.5.13) --------------------------------------------------------------------------------------

    /// The line back up: as many zeros as bits were sampled low.
    void delimiter() {
        const double zeros = std::floor((now() - low_since_) / bit_ + 0.5 - sample_time());
        if (zeros >= (regs_.has(Cr2::reg, Cr2::lbdl) ? 11.0 : 10.0)) {
            sticky_ |= Isr::lbdf;
        }
    }

    // ---- auto-baud (33.5.9) --------------------------------------------------------------------------------------------

    void measure(bool level) {
        const uint32_t mode = regs_.get(Cr2::reg, Cr2::abrmod);
        const double since = now() - started_;
        if (level) {
            if (measured_ == 0.0 && mode != 1u) {
                measured_ = since;            // the start bit, rise after fall
                if (mode == 0u) {
                    learn(since);
                }
            }
            return;
        }
        ++falls_;
        if (mode == 1u) {
            learn(since / 2);
        } else if (mode == 2u) {              // 0x7F: seven ones, then the eighth bit falls
            compare(since / 8, true);
        } else if (mode == 3u) {              // 0x55: a fall every second bit
            compare(since / (2.0 * falls_), falls_ == 4u);
        }
    }
    void compare(double bit, bool last) {
        if (std::abs(bit - measured_) > measured_ / 8) {
            fail_measure();
        } else if (last) {
            learn(bit);
        }
    }
    void learn(double bit) {
        const double ticks = bit / tick();
        if (ticks < (eight() ? 8.0 : 16.0) || ticks > 65535.0) {
            fail_measure();
            return;
        }
        uint32_t div = static_cast<uint32_t>(std::llround(eight() ? 2 * ticks : ticks));
        if (eight()) {
            div = (div & 0xFFF0u) | ((div & 0xFu) >> 1);
        }
        regs_.put(Regs::Brr::reg, div);
        bit_ = ticks_a_bit() * tick();
        measuring_ = false;
        learned_ = true;
        busy_ = true;
        timeout_ = false;
        start_noise_ = false;
        rx_part_ = Rx::word;
        rx_due_ = cycle(started_ + frame_judged() * bit_);
    }
    /// ABRE, with ABRF, FE and a character that means nothing.
    void fail_measure() {
        sticky_ |= Isr::abrf | Isr::abre;
        wait_for_start();
        push(0, Isr::fe);
    }
    /// The first character after a measure: ABRF comes with it, and ABRE when
    /// it is not the one its mode asks for.
    bool abr_failed(const std::vector<bool>& bits) {
        if (!learned_) {
            return false;
        }
        learned_ = false;
        sticky_ |= Isr::abrf;
        const uint32_t mode = regs_.get(Cr2::reg, Cr2::abrmod);
        const uint16_t wire = assemble(bits, static_cast<uint32_t>(bits.size()), false, false);
        const bool wrong = (mode == 2u && (wire & 0xFFu) != 0x7Fu) || (mode == 3u && (wire & 0xFFu) != 0x55u) ||
                           (wire & 1u) == 0u;
        sticky_ |= wrong ? static_cast<uint32_t>(Isr::abre) : 0u;
        return wrong;
    }

    /// A word a synchronous master clocked in while its own went out.
    void clocked_in() {
        if (shifted_.size() == word_bits()) {
            // input() took DATAINV off; put it back for word_of().
            for (size_t i = 0; i < shifted_.size(); ++i) {
                shifted_[i] = shifted_[i] != regs_.has(Cr2::reg, Cr2::datainv);
            }
            store(shifted_, 0);
        }
        shifted_.clear();
    }

    SimRegisters regs_;
    bool gate_ = false;
    uint8_t kernel_code_ = 0;
    double kernel_ = 1.0;
    double bit_ = 16.0;
    uint32_t resets_ = 0;
    uint32_t sticky_ = Isr::tc;       ///< the flags that stand until something clears them

    // The transmitter.
    std::deque<uint16_t> tx_{};
    std::deque<Segment> segments_{};
    uint16_t word_ = 0;
    uint32_t tries_ = 0;
    bool preamble_ = false;
    bool break_ = false;
    bool driver_on_ = false;
    bool driver_ends_ = false;
    bool tc_waits_ = false;           ///< TC owed at the end of DEDT
    bool halted_ = false;             ///< a card refused the character for good
    bool nacked_ = false;
    bool tx_level_ = true;
    double tx_at_ = 0.0;              ///< the end of the segment going out
    double free_at_ = 0.0;            ///< the end of the last frame
    uint64_t tx_due_ = SimBus::never;

    // The receiver.
    std::deque<Entry> rx_{};
    std::vector<Edge> edges_{};       ///< of the frame coming in
    std::vector<bool> shifted_{};     ///< a synchronous master's
    bool hears_ = true;               ///< the pad after RXINV
    bool decoded_ = true;             ///< the line after the IrDA decoder
    bool waiting_ = true;             ///< no start bit seen
    bool busy_ = false;
    bool start_noise_ = false;
    Rx rx_part_ = Rx::start;
    double started_ = 0.0;
    double high_since_ = 0.0;
    double low_since_ = 0.0;
    double pulse_from_ = 0.0;
    uint16_t last_read_ = 0;
    uint64_t rx_due_ = SimBus::never;
    std::vector<bool> coming_{};      ///< judged and not yet told
    uint32_t coming_errors_ = 0;
    uint64_t told_due_ = SimBus::never;
    uint64_t release_ = SimBus::never;

    bool muted_ = false;
    bool wedged_ = false;        ///< see wedges
    bool idle_wanted_ = false;
    bool timeout_ = false;
    double timeout_from_ = 0.0;
    uint32_t block_ = 0;

    // A card's NACK.
    uint64_t nack_due_ = SimBus::never;
    bool nacking_ = false;
    bool nack_given_ = false;
    uint32_t bad_ = 0;

    // Auto-baud.
    bool abr_wanted_ = false;
    bool measuring_ = false;
    bool learned_ = false;
    double measured_ = 0.0;
    uint32_t falls_ = 0;

    // The clock output.
    bool ck_level_ = false;
    double ck_at_ = 0.0;
    uint64_t ck_due_ = SimBus::never;

    Counts counts_{};
};

// ---- the simulated chip's tables ----------------------------------------------------

/// The kernel clocks of the simulated chip: the bus clock and the core's own,
/// which are one here, a 16 MHz oscillator and a 32768 Hz one.
enum class SimUsartClock : uint8_t { pclk = 0, sysclk = 1, hsi = 2, lse = 3 };

/// What the two tables share: the clocks, the wake lines and the engine's
/// facts.
struct SimUsartClocks : SimChip {
    using PinPull = SimPull;
    using KernelClock = SimUsartClock;

    static constexpr uint32_t core_hz = 64'000'000;

    /// No core is measured here: the value only decides which of the two
    /// copies a run takes.
    static constexpr uint32_t copy_crossover = 16;
    static constexpr bool rx_request_restart = true;

    static constexpr bool follows_core(SimUsartClock c) { return c == SimUsartClock::pclk || c == SimUsartClock::sysclk; }
    static constexpr uint32_t fixed_kernel_hz(SimUsartClock c) { return c == SimUsartClock::hsi ? 16'000'000u : 32'768u; }
    static constexpr bool survives_stop(SimUsartClock c) { return !follows_core(c); }
    /// Every source but the bus clock stops when a test says so.
    static inline bool sources_off = false;
    static bool kernel_clock_running(SimUsartClock c) { return c == SimUsartClock::pclk || !sources_off; }
    template <typename Clock>
    static constexpr uint32_t kernel_clock_hz(SimUsartClock c) {
        return follows_core(c) ? Clock::hz : fixed_kernel_hz(c);
    }

    static inline uint64_t wake_mask = 0;
    static bool wake_line(uint8_t line, bool on) {
        wake_mask = on ? wake_mask | (uint64_t{1} << line) : wake_mask & ~(uint64_t{1} << line);
        return true;
    }
    static bool wake_line(uint8_t line) { return (wake_mask & (uint64_t{1} << line)) != 0u; }

protected:
    static double cycles_of(SimUsartClock c) {
        if (!kernel_clock_running(c)) {
            return 0.0;
        }
        return follows_core(c) ? 1.0 : static_cast<double>(core_hz) / fixed_kernel_hz(c);
    }
    static void power_on() {
        sources_off = false;
        wake_mask = 0;
    }
    template <typename Block>
    static void join(SimUsartV4& m, Block& block, uint8_t line, uint8_t rx_request, uint8_t tx_request) {
        m.power_on();
        SimBus::attach(m, &block, sizeof block);
        SimBus::wire(line, [](const void* self) { return static_cast<const SimUsartV4*>(self)->raised(); }, &m);
        SimDma::request(rx_request, [](const void* self) { return static_cast<const SimUsartV4*>(self)->dma_rx(); }, &m);
        SimDma::request(tx_request, [](const void* self) { return static_cast<const SimUsartV4*>(self)->dma_tx(); }, &m);
    }
};

/**
 * The simulated chip's low-power UART (UsartV4Chip): one instance, LPUART1,
 * its signals on alternate function 6.
 */
struct SimLpuart : SimUsartClocks {
    using Options = UsartV4Options<SimUsartClocks>;

    template <uint8_t n>
    static constexpr bool present() { return n == 1u; }
    static SimUsartV4& model() { return model_; }
    template <uint8_t n>
    static LpuartV4Regs::Block<SimWord>& regs() { return block_; }
    template <uint8_t n>
    static constexpr uint8_t irq() { return 40; }
    template <uint8_t n>
    static constexpr UsartV4Features features() { return row; }
    template <uint8_t n>
    static void bus_clock(bool on) {
        SimBus::idle();
        model_.bus_clock(on);
    }
    template <uint8_t n>
    static void reset() {
        SimBus::idle();
        model_.reset();
    }
    template <uint8_t n>
    static bool select_kernel_clock(SimUsartClock c) {
        SimBus::idle();
        model_.kernel_clock(static_cast<uint8_t>(c), cycles_of(c));
        return true;
    }
    template <uint8_t n>
    static SimUsartClock kernel_clock() { return static_cast<SimUsartClock>(model_.kernel_clock()); }
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() { return 60; }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() { return 61; }

private:
    friend struct SimUsart;
    static constexpr UsartV4Features row{.fifo = true, .prescaler = true, .clock_select = true, .exti_line = 42};
    static void attach() {
        SimPads::route({'B', 6}, 6, model_.tx);
        SimPads::route({'B', 7}, 6, model_.rx);
        SimPads::route({'B', 3}, 6, model_.cts);
        SimPads::route({'B', 4}, 6, model_.rts);
        SimPads::route({'B', 5}, 6, model_.ck);     // no such pad: the block has no clock output
        join(model_, block_, irq<1>(), dma_rx_request<1>(), dma_tx_request<1>());
    }
    static inline LpuartV4Regs::Block<SimWord> block_{};
    static inline SimUsartV4 model_{"LPUART1", row, true};
};

/**
 * The simulated chip's USARTs (UsartV4Chip): instances 1 and 4 with every
 * feature, 2 as an STM32G0's basic one (synchronous mode alone, no FIFO), 3
 * as a basic one of the STM32G4 or the STM32H5 (all but the synchronous and
 * the smartcard mode). Every signal is on alternate function 7 of the pads
 * reset() names.
 */
struct SimUsart : SimUsartClocks {
    using Options = UsartV4Options<SimUsartClocks>;

    static constexpr uint8_t instances = 4;

    template <uint8_t n>
    static constexpr bool present() { return n >= 1u && n <= instances; }
    template <uint8_t n>
    static SimUsartV4& model() {
        static_assert(present<n>());
        return models_[n - 1u];
    }
    template <uint8_t n>
    static UsartV4Regs::Block<SimWord>& regs() { return blocks_[n - 1u]; }
    template <uint8_t n>
    static constexpr uint8_t irq() { return static_cast<uint8_t>(30u + n); }
    template <uint8_t n>
    static constexpr UsartV4Features features() { return n == 2u ? basic_g0 : n == 3u ? basic : full; }
    template <uint8_t n>
    static void bus_clock(bool on) {
        SimBus::idle();
        model<n>().bus_clock(on);
    }
    template <uint8_t n>
    static void reset() {
        SimBus::idle();
        model<n>().reset();
    }
    template <uint8_t n>
    static bool select_kernel_clock(SimUsartClock c) {
        SimBus::idle();
        model<n>().kernel_clock(static_cast<uint8_t>(c), cycles_of(c));
        return true;
    }
    template <uint8_t n>
    static SimUsartClock kernel_clock() { return static_cast<SimUsartClock>(model<n>().kernel_clock()); }
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() { return static_cast<uint8_t>(48u + 2u * n); }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() { return static_cast<uint8_t>(49u + 2u * n); }

    /// The machine at time zero, the four instances and the LPUART on its bus,
    /// its pads, its interrupt lines and its DMA.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace, dma);
        power_on();
        route<1>({'A', 9}, {'A', 10}, {'A', 8}, {'A', 11}, {'A', 12});
        route<2>({'A', 2}, {'A', 3}, {'A', 4}, {'A', 0}, {'A', 1});
        route<3>({'B', 10}, {'B', 11}, {'B', 12}, {'B', 13}, {'B', 14});
        route<4>({'C', 6}, {'C', 7}, {'C', 8}, {'C', 9}, {'C', 10});
        SimLpuart::attach();
    }

private:
    static constexpr UsartV4Features full{.full = true, .fifo = true, .prescaler = true, .clock_select = true,
                                          .synchronous = true, .smartcard = true, .irda = true, .lin = true,
                                          .receiver_timeout = true, .auto_baud = true, .exti_line = 41};
    static constexpr UsartV4Features basic_g0{.synchronous = true};
    static constexpr UsartV4Features basic{.fifo = true, .prescaler = true, .clock_select = true, .irda = true,
                                           .lin = true, .receiver_timeout = true, .auto_baud = true, .exti_line = 43};

    template <uint8_t n>
    static void route(SimPadName tx, SimPadName rx, SimPadName ck, SimPadName cts, SimPadName rts) {
        SimUsartV4& m = model<n>();
        SimPads::route(tx, 7, m.tx);
        SimPads::route(rx, 7, m.rx);
        SimPads::route(ck, 7, m.ck);
        SimPads::route(cts, 7, m.cts);
        SimPads::route(rts, 7, m.rts);
        join(m, blocks_[n - 1u], irq<n>(), dma_rx_request<n>(), dma_tx_request<n>());
    }

    static inline std::array<UsartV4Regs::Block<SimWord>, instances> blocks_{};
    static inline std::array<SimUsartV4, instances> models_{
        {{"USART1", full}, {"USART2", basic_g0}, {"USART3", basic}, {"USART4", full}}};
};

static_assert(UsartV4Chip<SimUsart>);
static_assert(UsartV4Chip<SimLpuart>);

} // namespace brio
