/*
 * sim_bxcan.hpp
 *
 * ST's bxCAN made of RAM: the peripheral that brio/st/bxcan.hpp drives, a
 * classic CAN node that puts real frames on a wire bit by bit, stuffed and
 * with their checksum, and reads them back from it. Two nodes whose pads are
 * one net of the simulated pads (brio/host/sim_pads.hpp) are a bus: they
 * arbitrate, acknowledge and destroy each other's frames as nodes do. Beside
 * the node SimBxcan, two chips' tables that put the driver on it: SimCan, a
 * pair that shares 28 filter banks, and SimCanSingle, one instance with 14
 * of its own.
 *
 *     using Can = brio::Bxcan<brio::SimCan, 1>;
 *     brio::SimCan::reset({.access = 2});               // the machine at time zero
 *     Can::clock(true);
 *     Can::init_mode(true);                             // the driver, unchanged
 *
 * The model is written from the manual (RM0090 Rev 22 chapter 32) over the
 * register description the driver uses, from ISO 11898-1's frame and error
 * rules for what the manual leaves to the standard, and from what was
 * measured on silicon where both are silent (docs/st/bxcan.md).
 *
 * TIME. The bus clock is half the core's. A bit has two events: its start,
 * where the node puts its level on the wire, and its sample point, where it
 * reads the wire and decides. An idle node takes a falling edge as the start
 * of a bit (the hard synchronization); nodes on one simulated clock do not
 * drift, so there is no resynchronization.
 *
 * WHAT THE MANUAL DOES NOT ORDER is set apart here, so that a program that
 * reads one thing on the strength of another is caught: a few bus clocks lie
 * between a mode's request and its acknowledge, between FMP and the FULL
 * that goes with it, between a state of ESR and the ERRI it raises. A frame
 * received is in its FIFO at the last bit but one of the end of frame
 * (32.7.3) and its sender's RQCP comes a bit later.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access with the clock gate
 * closed, or by less than a word (32.9); a transmit mailbox written while it
 * is not empty (32.7.1); a bank's values written while the bank is active
 * and FINIT clear (32.9.1); INRQ and SLEEP both set (32.4.3); LEC written
 * with anything but 7 (32.9.2); the filter registers reached through the
 * instance that has none, a bank or a split that is not there; a frame
 * received by the second of a pair while the first one's clock is closed;
 * the time-triggered mode where the table says it does not work.
 *
 * WHAT A TEST CAN DO TO IT: `spoil`, a node that sends one frame wrong on
 * purpose; `rotate`, a CODE that goes round the free mailboxes and does not
 * name the lowest: the manual says "the next transmit mailbox free" and no
 * more; `rx_stands`, an MSR.RX that stands still while the block sleeps: the
 * manual has it monitor the pin, has the block's clock stopped in sleep, and
 * does not say which of the two wins.
 *
 * A LINE THAT IS NOT RECESSIVE UNDER A SLEEPING BLOCK is taken the worse way,
 * so that a program that leaves its receive pad to nobody is caught: a reset
 * then leaves WKUI set (measured after a master reset), and a block given
 * AWUM wakes at once, as if the start of frame came with it.
 *
 * WHAT IT DOES NOT DO: clock tolerance and resynchronization; the time stamp
 * sent in the last two bytes (TGT), which the driver never asks for; debug
 * freeze. Where the manual is silent and nothing was measured, the model
 * keeps: ALST and TERR of an attempt that failed when a later one succeeds;
 * FULL clear, once cleared, until a third frame is stored again; the error
 * counters over a master reset.
 *
 * The static state of a table is one machine; reset() first in every test.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <bit>
#include <string>
#include <utility>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/bxcan.hpp"

namespace brio {

namespace sim_detail {

/// One step of a frame's checksum, x^15 + x^14 + x^10 + x^8 + x^7 + x^4 +
/// x^3 + 1.
constexpr uint32_t bxcan_crc_step(uint32_t crc, bool bit) {
    const bool top = ((crc >> 14) & 1u) != 0u;
    crc = (crc << 1) & 0x7FFFu;
    return top != bit ? crc ^ 0x4599u : crc;
}
/// The catalogue's check: the checksum of the nine characters "123456789".
constexpr uint32_t bxcan_crc_check() {
    uint32_t crc = 0;
    for (const char ch : {'1', '2', '3', '4', '5', '6', '7', '8', '9'}) {
        for (int b = 7; b >= 0; --b) {
            crc = bxcan_crc_step(crc, ((static_cast<uint8_t>(ch) >> b) & 1u) != 0u);
        }
    }
    return crc;
}
static_assert(bxcan_crc_check() == 0x059Eu);

} // namespace sim_detail

/// What a node is told to get wrong in the next frame it starts.
enum class SimBxcanSpoil : uint8_t {
    nothing,
    checksum,    ///< the last bit of the checksum's sequence, inverted
    stuff,       ///< the first stuff bit after the identifier, inverted
    delimiter,   ///< the checksum's delimiter, dominant
};

/// One bxCAN: its registers (`block`), its two signals.
class SimBxcan {
    using R = BxcanRegs;
    using Mcr = R::Mcr;
    using Msr = R::Msr;
    using Tsr = R::Tsr;
    using Rfr = R::Rfr;
    using Ier = R::Ier;
    using Btr = R::Btr;

public:
    R::Block<SimWord> block{};
    SimSignal rx{"RX"};
    SimSignal tx{"TX"};

    // ---- the test's hands ---------------------------------------------------

    SimBxcanSpoil spoil = SimBxcanSpoil::nothing;
    bool rotate = false;
    bool rx_stands = false;

    /// `owner` holds the filter banks, `banks` of them, and shares them with
    /// a second instance or not; the owner names itself.
    SimBxcan(const char* name, SimBxcan* owner, uint8_t banks, bool shared, bool triggered)
        : owner_(owner), banks_(banks), shared_(shared), triggered_(triggered), regs_(R::block, name) {}
    SimBxcan(const SimBxcan&) = delete;
    SimBxcan& operator=(const SimBxcan&) = delete;

    void power_on() {
        rx.moved = [](void* self) { static_cast<SimBxcan*>(self)->edge(); };
        rx.self = this;
        spoil = SimBxcanSpoil::nothing;
        rotate = false;
        rx_stands = false;
        gate_ = false;
        noise_ = 0x2545'F491u;
        reset();
    }
    /// The reset line of the RCC: every register at its reset value, and
    /// what the manual calls undefined undefined.
    void reset() {
        regs_.reset();
        note_dominant();
        for (uint8_t mb = 0; mb < R::mailboxes; ++mb) {
            regs_.put(R::Tir::reg, noise() & ~R::Tir::txrq, mb);
            regs_.put(R::Tdtr::reg, noise() & R::Tdtr::reg.defined(), mb);
            regs_.put(R::Tdlr::reg, noise(), mb);
            regs_.put(R::Tdhr::reg, noise(), mb);
        }
        for (uint8_t b = 0; b < R::banks_most; ++b) {
            regs_.put(R::Fr1::reg, b < banks_ ? noise() : 0u, b);
            regs_.put(R::Fr2::reg, b < banks_ ? noise() : 0u, b);
        }
        later_.clear();
        pending_ = aborting_ = 0;
        asked_ = 0;
        after_ = 0;
        fifo_ = {};
        tec_ = rec_ = 0;
        bus_off_ = passive_ = warning_ = false;
        stamp_ = 0;
        sampled_ = true;
        asleep_ = true;    // "bxCAN starts in Sleep mode"
        halt();
    }
    void gate(bool on) {
        if (on && !gate_) {
            for (Later& l : later_) {
                l.at = std::max(l.at, SimBus::now() + 1u);
            }
            if (state_ != State::halted) {
                begin_bit(SimBus::now());
            }
        }
        gate_ = on;
    }
    bool gate() const { return gate_; }

    // ---- the bus's side -----------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        open("read");
        if (bytes != 4u) {
            regs_.breach("a register read " + std::to_string(bytes) + " bytes wide");
        }
        if (offset >= R::Fmr::reg.offset && owner_ != this) {
            regs_.breach("a filter register read, which only the first instance has");
            return 0;
        }
        refresh();
        return gate_ ? regs_.software_read(offset) : 0u;
    }
    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!open("written")) {
            return;   // measured: a store through the closed gate lands nowhere
        }
        refresh();
        if (offset >= R::Fmr::reg.offset) {
            write_filter(offset, value, bytes);
        } else if (offset >= R::Tir::reg.offset && offset < R::Rir::reg.offset) {
            write_mailbox(offset, value, bytes);
        } else if (offset == Tsr::reg.offset) {
            write_status(value, bytes);
        } else if (offset == Rfr::reg.offset || offset == Rfr::reg.offset + 4u) {
            const uint8_t f = offset == Rfr::reg.offset ? 0u : 1u;
            regs_.software_write(offset, value, bytes);
            if ((value & Rfr::rfom) != 0u) {
                regs_.set(Rfr::reg, Rfr::rfom, 0, f);
                if (!fifo_[f].empty()) {
                    fifo_[f].erase(fifo_[f].begin());
                }
            }
        } else if (offset == Mcr::reg.offset) {
            write_control(value, bytes);
        } else if (offset == R::Esr::reg.offset) {
            // "The LEC[2:0] bits can be set to value 0b111 by software."
            if (R::Esr::lec.in(value) != 7u) {
                regs_.breach("ESR.LEC written with another value than 7");
            }
            regs_.software_write(offset, value, bytes);
        } else {
            regs_.software_write(offset, value, bytes);
        }
    }
    uint64_t next() const {
        uint64_t at = due_;
        for (const Later& l : later_) {
            at = std::min(at, l.at);
        }
        return gate_ ? at : SimBus::never;
    }
    void run() {
        const uint64_t at = next();
        for (size_t i = 0; i < later_.size(); ++i) {
            if (later_[i].at == at) {
                const Later l = later_[i];
                later_.erase(later_.begin() + static_cast<std::ptrdiff_t>(i));
                come(l);
                return;
            }
        }
        if (sampling_) {
            sample();
        } else {
            begin_bit(due_);
        }
    }

    /// Figure 348's four outputs.
    bool tx_raised() const {
        return regs_.has(Ier::reg, Ier::tmeie) &&
               (regs_.get(Tsr::reg) & (Tsr::rqcp0 | Tsr::rqcp1 | Tsr::rqcp2)) != 0u;
    }
    bool rx_raised(uint8_t f) const {
        const uint32_t enabled = regs_.get(Ier::reg) >> (f == 0u ? 0u : Ier::fmpie1.pos - Ier::fmpie0.pos);
        return ((enabled & Ier::fmpie0) != 0u && !fifo_[f].empty()) ||
               ((enabled & Ier::ffie0) != 0u && regs_.has(Rfr::reg, Rfr::full, f)) ||
               ((enabled & Ier::fovie0) != 0u && regs_.has(Rfr::reg, Rfr::fovr, f));
    }
    bool sce_raised() const {
        return (regs_.has(Ier::reg, Ier::errie) && regs_.has(Msr::reg, Msr::erri)) ||
               (regs_.has(Ier::reg, Ier::wkuie) && regs_.has(Msr::reg, Msr::wkui)) ||
               (regs_.has(Ier::reg, Ier::slkie) && regs_.has(Msr::reg, Msr::slaki));
    }

private:
    enum class State : uint8_t {
        halted,         ///< initialization or sleep: the wire is not watched
        integrating,    ///< leaving one of them: waiting for eleven recessive bits
        off,            ///< off the bus, and nobody asked for the way back
        recovering,     ///< off the bus, counting 128 times eleven
        idle,
        frame,
        flag,           ///< the six bits of an error or overload flag
        flag_echo,      ///< the others' flags, until the wire is recessive
        delimiter,      ///< its eight recessive bits
        intermission,
    };
    enum class Stage : uint8_t {
        sof, base_id, rtr, ide, extension, extended_rtr, reserved, dlc, data, checksum, crc_delimiter, ack,
        ack_delimiter, eof,
    };
    /// A frame as the wire carries it.
    struct Frame {
        uint32_t id = 0;
        bool extended = false;
        bool remote = false;
        uint8_t dlc = 0;
        std::array<uint8_t, 8> data{};
        /// A DLC past eight stands for eight.
        uint8_t length() const { return remote ? uint8_t{0} : std::min<uint8_t>(dlc, 8); }
    };
    struct Stored {
        uint32_t rir = 0;
        uint32_t rdtr = 0;
        uint32_t rdlr = 0;
        uint32_t rdhr = 0;
    };
    /// What comes a few bus clocks after its cause.
    enum class What : uint8_t { mode, full, overrun, error };
    struct Later {
        uint64_t at;
        What what;
        uint8_t fifo;
    };

    static constexpr uint8_t bus_divider = 2;

    uint32_t noise() {
        noise_ ^= noise_ << 13;
        noise_ ^= noise_ >> 17;
        noise_ ^= noise_ << 5;
        return noise_;
    }
    bool open(const char* what) {
        if (!gate_) {
            regs_.breach(std::string("a register ") + what + " with the clock gate closed");
        }
        return gate_;
    }
    bool has(const Field& f) const { return regs_.has(Mcr::reg, f); }
    bool looped() const { return regs_.has(Btr::reg, Btr::lbkm); }
    bool quiet() const { return regs_.has(Btr::reg, Btr::silm); }
    bool initialized() const { return regs_.has(Msr::reg, Msr::inak); }
    void after_a_few(What what, uint8_t fifo = 0) {
        later_.push_back({SimBus::now() + bus_divider * (1u + SimBus::draw(3)), what, fifo});
    }
    void come(const Later& l) {
        switch (l.what) {
            case What::mode: acknowledge(); break;
            case What::full: regs_.set(Rfr::reg, Rfr::full, 1, l.fifo); break;
            case What::overrun: regs_.set(Rfr::reg, Rfr::fovr, 1, l.fifo); break;
            case What::error: regs_.set(Msr::reg, Msr::erri, 1); break;
        }
    }

    // ---- MCR and the modes (32.4) -------------------------------------------

    /// WKUI, for a block asleep whose receive line is dominant.
    void note_dominant() {
        if (!rx.seen) {
            regs_.set(Msr::reg, Msr::wkui, 1);
        }
    }

    void write_control(uint32_t value, uint8_t bytes) {
        regs_.software_write(Mcr::reg.offset, value, bytes);
        if ((value & Mcr::reset) != 0u) {
            // "Sleep mode activated after reset (FMP bits and CAN_MCR register are
            // initialized to the reset values)." The rest stays: measured, RQCP does.
            regs_.put(Mcr::reg, Mcr::reg.reset);
            note_dominant();
            fifo_ = {};
            sending_ = false;
            aborting_ = 0;
            halt();
            steer();
            return;
        }
        if (has(Mcr::inrq) && has(Mcr::sleep)) {
            regs_.breach("INRQ set and SLEEP not cleared");
        }
        if (has(Mcr::ttcm) && !triggered_) {
            regs_.breach("the time-triggered mode set, which does not work on this chip");
        }
        if (state_ == State::halted && regs_.has(Msr::reg, Msr::slak) && has(Mcr::sleep) && has(Mcr::awum) &&
            !rx.seen) {
            note_dominant();
            regs_.set(Mcr::reg, Mcr::sleep, 0);
        }
        // Off the bus and told to come back by itself.
        if (state_ == State::off && has(Mcr::abom)) {
            start_recovery();
        }
        if (state_ == State::halted || state_ == State::integrating || state_ == State::off ||
            state_ == State::recovering || state_ == State::idle) {
            steer();   // anything else ends first: "waits until the current CAN activity is completed"
        }
    }
    /// Follow INRQ and SLEEP. True when the node left the bus for one of the
    /// two modes, or is in it.
    bool steer() {
        const bool initialize = has(Mcr::inrq);
        const bool sleep = has(Mcr::sleep) && !initialize;
        if (!initialize && !sleep) {
            if (state_ == State::halted) {
                state_ = State::integrating;
                recessive_ = 0;
                begin_bit(SimBus::now());
            }
            return false;
        }
        if (state_ != State::halted) {
            halt();
        }
        asleep_ = sleep;
        std::erase_if(later_, [](const Later& l) { return l.what == What::mode; });
        after_a_few(What::mode);
        return true;
    }
    /// The mode asked for has been entered.
    void acknowledge() {
        if (state_ != State::halted) {
            return;
        }
        const bool slept = regs_.has(Msr::reg, Msr::slak);
        regs_.set(Msr::reg, Msr::inak, !asleep_);
        sleeping(asleep_);
        // "When SLKIE=1, this bit is set by hardware to signal that the bxCAN has
        // entered Sleep Mode."
        if (asleep_ && !slept && regs_.has(Ier::reg, Ier::slkie)) {
            regs_.set(Msr::reg, Msr::slaki, 1);
        }
    }
    void sleeping(bool on) {
        regs_.set(Msr::reg, Msr::slak, on);
        if (!on) {
            regs_.set(Msr::reg, Msr::slaki, 0);   // "or by hardware, when SLAK is cleared"
        }
    }
    void halt() {
        state_ = State::halted;
        sending_ = false;
        due_ = SimBus::never;
        sampling_ = false;
        level_ = true;
        show();
    }

    // ---- what the registers show --------------------------------------------

    void refresh() {
        const bool talking = state_ == State::frame ? sending_ : was_sending_;
        const bool busy = state_ == State::frame || state_ == State::flag || state_ == State::flag_echo ||
                          state_ == State::delimiter;
        regs_.set(Msr::reg, Msr::txm, busy && talking);
        regs_.set(Msr::reg, Msr::rxm, busy && !talking);
        regs_.set(Msr::reg, Msr::samp, sampled_);
        if (!rx_stands || !regs_.has(Msr::reg, Msr::slak)) {
            regs_.set(Msr::reg, Msr::rx, rx.seen);
        }

        uint32_t tsr = regs_.get(Tsr::reg) & ~(Tsr::code | Tsr::tme0 | Tsr::tme1 | Tsr::tme2 | Tsr::low0 | Tsr::low1 |
                                               Tsr::low2 | Tsr::abrq0 | Tsr::abrq1 | Tsr::abrq2);
        const uint8_t last = last_to_go();
        uint8_t code = last;
        for (uint8_t i = 0; i < R::mailboxes; ++i) {
            const uint8_t mb = static_cast<uint8_t>(((rotate ? after_ : 0u) + R::mailboxes - 1u - i) % R::mailboxes);
            if (!waits(mb)) {
                tsr |= Tsr::tme0 << mb;
                code = mb;
            }
            tsr |= waits(mb) && ((aborting_ >> mb) & 1u) != 0u ? Tsr::abrq0 << (R::mailbox_flags_each * mb) : 0u;
        }
        // "The LOW[2:0] bits are set to zero when only one mailbox is pending."
        tsr |= std::popcount(pending_) > 1 ? Tsr::low0 << last : 0u;
        regs_.put(Tsr::reg, tsr | Tsr::code.of(code));

        for (uint8_t f = 0; f < R::fifos; ++f) {
            regs_.set(Rfr::reg, Rfr::fmp, static_cast<uint32_t>(fifo_[f].size()), f);
            const Stored s = fifo_[f].empty() ? Stored{noise() & R::Rir::reg.defined(), noise() & R::Rdtr::reg.defined(),
                                                       noise(), noise()}
                                              : fifo_[f].front();
            regs_.put(R::Rir::reg, s.rir, f);
            regs_.put(R::Rdtr::reg, s.rdtr, f);
            regs_.put(R::Rdlr::reg, s.rdlr, f);
            regs_.put(R::Rdhr::reg, s.rdhr, f);
        }

        regs_.set(R::Esr::reg, R::Esr::ewgf, warning_);
        regs_.set(R::Esr::reg, R::Esr::epvf, passive_);
        regs_.set(R::Esr::reg, R::Esr::boff, bus_off_);
        regs_.set(R::Esr::reg, R::Esr::tec, tec_);
        regs_.set(R::Esr::reg, R::Esr::rec, rec_);
    }

    // ---- the transmit mailboxes (32.7.1) --------------------------------------

    bool waits(uint8_t mb) const { return ((pending_ >> mb) & 1u) != 0u; }

    void write_mailbox(uint32_t offset, uint32_t value, uint8_t bytes) {
        const uint8_t mb = static_cast<uint8_t>((offset - R::Tir::reg.offset) / R::per_mailbox.stride);
        if (waits(mb)) {
            // "Once the mailbox has left empty state, the software no longer has
            // write access to the mailbox registers."
            regs_.breach("transmit mailbox " + std::to_string(mb) + " written while it is not empty");
            return;
        }
        regs_.software_write(offset, value, bytes);
        if ((offset - R::Tir::reg.offset) % R::per_mailbox.stride != 0u || (value & R::Tir::txrq) == 0u) {
            return;
        }
        pending_ |= 1u << mb;
        aborting_ &= ~(1u << mb);
        order_[mb] = asked_++;
        after_ = static_cast<uint8_t>((mb + 1u) % R::mailboxes);
        // RQCP "cleared by software writing a 1 or by hardware on transmission
        // request", and clearing it "clears all the status bits".
        status(mb, 0);
    }
    /// A mailbox's four outcome bits.
    void status(uint8_t mb, uint32_t to) {
        const uint32_t shift = R::mailbox_flags_each * mb;
        const uint32_t group = Tsr::rqcp0 | Tsr::txok0 | Tsr::alst0 | Tsr::terr0;
        regs_.put(Tsr::reg, (regs_.get(Tsr::reg) & ~(group << shift)) | to << shift);
    }
    uint32_t status(uint8_t mb) const {
        return (regs_.get(Tsr::reg) >> (R::mailbox_flags_each * mb)) &
               (Tsr::rqcp0 | Tsr::txok0 | Tsr::alst0 | Tsr::terr0);
    }
    void write_status(uint32_t value, uint8_t bytes) {
        regs_.software_write(Tsr::reg.offset, value, bytes);
        for (uint8_t mb = 0; mb < R::mailboxes; ++mb) {
            const uint32_t v = value >> (R::mailbox_flags_each * mb);
            if ((v & Tsr::rqcp0) != 0u) {
                status(mb, 0);
            }
            if ((v & Tsr::abrq0) != 0u && waits(mb)) {   // "no effect when the mailbox is not pending"
                if (sending_ && mb == box_) {
                    aborting_ |= 1u << mb;   // it ends with the transmission
                } else {
                    emptied(mb, Tsr::rqcp0);
                }
            }
        }
    }
    /// The request is over: TME, RQCP and what goes with it.
    void emptied(uint8_t mb, uint32_t with) {
        pending_ &= ~(1u << mb);
        aborting_ &= ~(1u << mb);
        regs_.set(R::Tir::reg, R::Tir::txrq, 0, mb);
        status(mb, (status(mb) & ~Tsr::txok0) | with);
    }
    /// Whether mailbox `a` goes before `b`. "If the identifier values are
    /// equal, the lower mailbox number is scheduled first"; what is compared
    /// is what the wire would arbitrate on.
    bool before(uint8_t a, uint8_t b) const {
        if (has(Mcr::txfp)) {
            return order_[a] < order_[b];
        }
        const uint32_t x = rank(a);
        const uint32_t y = rank(b);
        return x != y ? x < y : a < b;
    }
    uint32_t rank(uint8_t mb) const {
        const uint32_t tir = regs_.get(R::Tir::reg, mb);
        const uint32_t base = R::Tir::stid.in(tir) << 21;
        const bool remote = (tir & R::Tir::rtr) != 0u;
        return (tir & R::Tir::ide) != 0u
                   ? base | 1u << 20 | 1u << 19 | R::Tir::exid.in(tir) << 1 | (remote ? 1u : 0u)
                   : base | (remote ? 1u << 20 : 0u);
    }
    uint8_t first_to_go() const {
        uint8_t best = R::mailboxes;
        for (uint8_t mb = 0; mb < R::mailboxes; ++mb) {
            if (waits(mb) && (best == R::mailboxes || before(mb, best))) {
                best = mb;
            }
        }
        return best;
    }
    uint8_t last_to_go() const {
        uint8_t worst = 0;
        for (uint8_t mb = 1; mb < R::mailboxes; ++mb) {
            if (waits(mb) && (!waits(worst) || before(worst, mb))) {
                worst = mb;
            }
        }
        return worst;
    }
    /// Whether a frame may start at the next bit, and if so its bits made.
    bool take() {
        // "it cannot start a transmission": silent mode alone.
        if (pending_ == 0u || hold_ != 0u || (quiet() && !looped())) {
            return false;
        }
        box_ = first_to_go();
        const uint32_t tir = regs_.get(R::Tir::reg, box_);
        Frame f{};
        f.extended = (tir & R::Tir::ide) != 0u;
        f.id = f.extended ? tir >> 3 : tir >> 21;
        f.remote = (tir & R::Tir::rtr) != 0u;
        f.dlc = static_cast<uint8_t>(regs_.get(R::Tdtr::reg, R::Tdtr::dlc, box_));
        for (uint8_t i = 0; i < 8u; ++i) {
            const uint32_t word = regs_.get(i < 4u ? R::Tdlr::reg : R::Tdhr::reg, box_);
            f.data[i] = static_cast<uint8_t>(word >> (8u * (i % 4u)));
        }
        encode(f);
        sending_ = true;
        return true;
    }
    /// The frame's bits, stuffed, from the start of frame to its end.
    void encode(const Frame& f) {
        out_.clear();
        const SimBxcanSpoil wrong = std::exchange(spoil, SimBxcanSpoil::nothing);
        bool wrong_stuff = wrong == SimBxcanSpoil::stuff;
        uint32_t crc = 0;
        bool last = true;
        uint8_t run = 0;
        const auto stuffed = [&] {
            const bool lie = wrong_stuff && out_.size() > 13u;
            wrong_stuff = wrong_stuff && !lie;
            out_.push_back(lie ? last : !last);
            last = !last;
            run = 1;
        };
        const auto put = [&](uint32_t value, uint8_t bits) {
            for (int i = bits - 1; i >= 0; --i) {
                const bool bit = ((value >> i) & 1u) != 0u;
                if (run == 5u) {
                    stuffed();
                }
                out_.push_back(bit);
                crc = sim_detail::bxcan_crc_step(crc, bit);
                run = bit == last ? static_cast<uint8_t>(run + 1u) : uint8_t{1};
                last = bit;
            }
        };
        put(0, 1);
        if (f.extended) {
            put(f.id >> 18, 11);
            put(3, 2);   // SRR and IDE
            put(f.id & 0x3'FFFFu, 18);
            put(f.remote ? 1 : 0, 1);
            put(0, 2);   // r1 and r0
        } else {
            put(f.id, 11);
            put(f.remote ? 1 : 0, 1);
            put(0, 2);   // IDE and r0
        }
        put(f.dlc, 4);
        for (uint8_t i = 0; i < f.length(); ++i) {
            put(f.data[i], 8);
        }
        put(crc ^ (wrong == SimBxcanSpoil::checksum ? 1u : 0u), 15);
        if (run == 5u) {
            stuffed();
        }
        out_.push_back(wrong != SimBxcanSpoil::delimiter);
        out_.insert(out_.end(), 1u + 1u + 7u, true);
    }
    /// The attempt failed: again, unless told not to.
    void unsent(uint32_t why) {
        status(box_, (status(box_) & ~(Tsr::txok0 | Tsr::alst0 | Tsr::terr0)) | why);
        if (has(Mcr::nart) || ((aborting_ >> box_) & 1u) != 0u) {
            emptied(box_, Tsr::rqcp0);
        }
    }

    // ---- the filters (32.7.4) -------------------------------------------------

    void write_filter(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (owner_ != this) {
            regs_.breach("a filter register written, which only the first instance has");
            return;
        }
        if (offset == R::Fmr::reg.offset) {
            const uint32_t split = regs_.get(R::Fmr::reg, R::Fmr::can2sb);
            const bool shaping = regs_.has(R::Fmr::reg, R::Fmr::finit);
            regs_.software_write(offset, value, bytes);
            const uint32_t given = regs_.get(R::Fmr::reg, R::Fmr::can2sb);
            if (given != split && (!shared_ || !shaping || given > banks_)) {
                regs_.breach(!shared_    ? "CAN2SB moved, where no second instance is"
                             : !shaping ? "CAN2SB moved with FINIT clear"
                                        : "CAN2SB past the last bank");
                regs_.set(R::Fmr::reg, R::Fmr::can2sb, split);   // measured: the old split stays
            }
            return;
        }
        if (offset < R::Fr1::reg.offset) {
            if ((value & ~((1uL << banks_) - 1u)) != 0u) {
                regs_.breach("a bit written of a filter bank that is not there");
                return;
            }
            regs_.software_write(offset, value, bytes);
            return;
        }
        const uint32_t bank = (offset - R::Fr1::reg.offset) / R::per_bank.stride;
        if (bank >= banks_) {
            regs_.breach("filter bank " + std::to_string(bank) + " written, which is not there");
            return;
        }
        // "The filter values can be modified either deactivating the associated
        // filter banks or by setting the FINIT bit."
        if (((regs_.get(R::Fa1r::reg) >> bank) & 1u) != 0u && !regs_.has(R::Fmr::reg, R::Fmr::finit)) {
            regs_.breach("filter bank " + std::to_string(bank) + " written while it is active");
            return;
        }
        regs_.software_write(offset, value, bytes);
    }
    /// The banks for a frame valid on the wire, and where it goes.
    void accept() {
        const SimBxcan& o = *owner_;
        if (!o.gate_) {
            regs_.breach("a frame received while the clock of the instance with the filters is closed");
            return;
        }
        if (o.regs_.has(R::Fmr::reg, R::Fmr::finit)) {
            return;   // "When FINIT=1, CAN reception is deactivated."
        }
        const uint32_t split = o.shared_ ? o.regs_.get(R::Fmr::reg, R::Fmr::can2sb) : o.banks_;
        const uint32_t from = owner_ == this ? 0u : split;
        const uint32_t to = owner_ == this ? split : o.banks_;
        const uint32_t word = in_.extended ? in_.id << 3 | 4u | (in_.remote ? 2u : 0u)
                                           : in_.id << 21 | (in_.remote ? 2u : 0u);
        const uint32_t half = (word >> 21) << 5 | (in_.remote ? 1u << 4 : 0u) | (in_.extended ? 1u << 3 : 0u) |
                              (in_.extended ? (in_.id >> 15) & 7u : 0u);
        // "two independent numbering schemes are used, one for each FIFO", and the
        // number "does not take into account the activation state": the filters of
        // an inactive bank count, none of them matches.
        std::array<uint32_t, R::fifos> number{};
        int best = -1;
        uint8_t fifo = 0;
        uint8_t index = 0;
        for (uint32_t b = from; b < to; ++b) {
            const uint32_t bit = 1uL << b;
            const bool wide = (o.regs_.get(R::Fs1r::reg) & bit) != 0u;
            const bool list = (o.regs_.get(R::Fm1r::reg) & bit) != 0u;
            const uint8_t where = (o.regs_.get(R::Ffa1r::reg) & bit) != 0u ? 1u : 0u;
            const bool active = (o.regs_.get(R::Fa1r::reg) & bit) != 0u;
            const uint32_t r1 = o.regs_.get(R::Fr1::reg, static_cast<uint8_t>(b));
            const uint32_t r2 = o.regs_.get(R::Fr2::reg, static_cast<uint8_t>(b));
            std::vector<bool> match;
            if (wide && list) {
                match = {((r1 ^ word) & ~1u) == 0u, ((r2 ^ word) & ~1u) == 0u};
            } else if (wide) {
                match = {((r1 ^ word) & r2 & ~1u) == 0u};
            } else if (list) {
                match = {(r1 & 0xFFFFu) == half, r1 >> 16 == half, (r2 & 0xFFFFu) == half, r2 >> 16 == half};
            } else {
                match = {((r1 ^ half) & (r1 >> 16)) == 0u, ((r2 ^ half) & (r2 >> 16)) == 0u};
            }
            // "A 32-bit filter takes priority over a 16-bit filter", then the list
            // over the mask, then the lower number.
            const int priority = (wide ? 2 : 0) + (list ? 1 : 0);
            for (const bool m : match) {
                if (active && m && priority > best) {
                    best = priority;
                    fifo = where;
                    index = static_cast<uint8_t>(number[where]);
                }
                ++number[where];
            }
        }
        if (best >= 0) {
            store(fifo, index);
        }
    }

    // ---- the receive FIFOs (32.7.3) --------------------------------------------

    void store(uint8_t f, uint8_t index) {
        Stored s{};
        s.rir = in_.extended ? in_.id << 3 | R::Rir::ide : in_.id << 21;
        s.rir |= in_.remote ? R::Rir::rtr : 0u;
        // Without the time-triggered mode the stamp says nothing.
        s.rdtr = R::Rdtr::dlc.of(in_.dlc) | R::Rdtr::fmi.of(index) |
                 R::Rdtr::time.of(has(Mcr::ttcm) ? started_ : noise());
        // Bytes the frame did not have are whatever the mailbox had.
        s.rdlr = noise();
        s.rdhr = noise();
        for (uint8_t i = 0; i < in_.length(); ++i) {
            uint32_t& word = i < 4u ? s.rdlr : s.rdhr;
            const uint32_t shift = 8u * (i % 4u);
            word = (word & ~(0xFFuL << shift)) | static_cast<uint32_t>(in_.data[i]) << shift;
        }
        if (fifo_[f].size() == R::fifo_depth) {
            if (!has(Mcr::rflm)) {
                fifo_[f].back() = s;   // "the last message stored in the FIFO is overwritten"
            }
            after_a_few(What::overrun, f);
            return;
        }
        fifo_[f].push_back(s);
        if (fifo_[f].size() == R::fifo_depth) {
            after_a_few(What::full, f);
        }
    }

    // ---- the bit clock (32.7.7) -------------------------------------------------

    uint64_t quantum() const { return static_cast<uint64_t>(bus_divider) * (1u + regs_.get(Btr::reg, Btr::brp)); }
    uint64_t before_sample() const { return quantum() * (2u + regs_.get(Btr::reg, Btr::ts1)); }
    uint64_t after_sample() const { return quantum() * (1u + regs_.get(Btr::reg, Btr::ts2)); }

    void begin_bit(uint64_t at) {
        level_ = own_level();
        show();
        due_ = at + before_sample();
        sampling_ = true;
    }
    bool own_level() const {
        switch (state_) {
            case State::frame: return sending_ ? out_[at_] : !(stage_ == Stage::ack && good_);
            case State::flag: return !dominant_flag_;
            default: return true;
        }
    }
    /// "it sends only recessive bits on the CAN bus" in silent mode, combined
    /// with loop-back or not; in initialization mode "CANTX is recessive".
    void show() { SimPads::update(tx, true, level_ || quiet() || state_ == State::halted); }
    /// The level at the sample point. In loop-back "the actual value of the
    /// CANRX input pin is disregarded"; in silent mode a dominant bit "is
    /// rerouted internally".
    bool wire() const {
        if (looped()) {
            return level_;
        }
        return rx.seen && (level_ || !quiet());
    }
    void edge() {
        if (rx.seen || !gate_) {
            return;
        }
        if (state_ == State::halted) {
            if (regs_.has(Msr::reg, Msr::slak) && has(Mcr::sleep)) {
                // "SOF monitored on the CAN Rx signal"; with AWUM the hardware clears
                // SLEEP, and the way out is software's own.
                regs_.set(Msr::reg, Msr::wkui, 1);
                if (has(Mcr::awum)) {
                    regs_.set(Mcr::reg, Mcr::sleep, 0);
                    steer();
                }
            }
            return;
        }
        if (looped() && state_ != State::integrating) {
            return;
        }
        if (state_ == State::frame && sending_ && at_ == 0u && !sampling_) {
            begin_bit(SimBus::now());   // both were about to start: one bit for the two
            return;
        }
        const bool waiting = state_ == State::idle || state_ == State::integrating || state_ == State::recovering ||
                             (state_ == State::intermission && between_ > 0u);
        if (waiting) {
            level_ = true;
            due_ = SimBus::now() + before_sample();
            sampling_ = true;
        }
    }

    void sample() {
        // Leaving a mode the block watches the pad, in loop-back too (measured).
        const bool level = state_ == State::integrating || state_ == State::recovering ? rx.seen : wire();
        sampled_ = level;
        ++stamp_;
        switch (state_) {
            case State::halted: break;
            case State::integrating:
                recessive_ = level ? recessive_ + 1u : 0u;
                if (recessive_ == 11u) {
                    regs_.set(Msr::reg, Msr::inak, 0);
                    sleeping(false);
                    hold_ = 0;
                    if (bus_off_) {
                        start_recovery();   // "the software has first set and cleared the INRQ bit"
                    } else {
                        state_ = State::idle;
                        idle();
                    }
                }
                break;
            case State::off: break;
            case State::recovering: recover(level); break;
            case State::idle:
                if (!level) {
                    receive_start();
                } else {
                    hold_ -= hold_ != 0u ? 1u : 0u;
                    idle();
                }
                break;
            case State::frame: frame_bit(level); break;
            case State::flag: flag_bit(level); break;
            case State::flag_echo:
                if (level) {
                    state_ = State::delimiter;
                    between_ = 1;
                } else if (++echo_ == 1u && !was_sending_ && !overload_) {
                    count_receive(8);
                }
                break;
            case State::delimiter:
                if (!level) {
                    fail(CanError::form);
                } else if (++between_ == 8u) {
                    state_ = State::intermission;
                    between_ = 0;
                }
                break;
            case State::intermission:
                if (!level) {
                    if (between_ == 2u) {
                        receive_start();
                    } else {
                        overload();
                    }
                } else if (++between_ == 3u) {
                    state_ = State::idle;
                    idle();
                }
                break;
        }
        if (state_ == State::halted) {
            return;
        }
        due_ = SimBus::now() + after_sample();
        sampling_ = false;
    }

    void start_recovery() {
        state_ = State::recovering;
        recessive_ = 0;
        sequences_ = 0;
        if (due_ == SimBus::never) {
            begin_bit(SimBus::now());
        }
    }
    /// "128 occurrences of 11 consecutive recessive bits monitored on CANRX".
    void recover(bool level) {
        recessive_ = level ? recessive_ + 1u : 0u;
        if (recessive_ < 11u) {
            return;
        }
        recessive_ = 0;
        if (++sequences_ == 128u) {
            tec_ = rec_ = 0;
            bus_off_ = false;
            judge_counters();
            state_ = State::idle;
            hold_ = 0;
            idle();
        }
    }
    /// The bus is free after this bit: a mode asked for meanwhile first, then
    /// a request.
    void idle() {
        if (steer()) {
            return;
        }
        if (take()) {
            state_ = State::frame;
            begin_frame();
        }
    }
    void begin_frame() {
        at_ = 0;
        stage_ = Stage::sof;
        crc_ = 0;
        run_ = 0;
        last_ = true;
        in_ = Frame{};
        value_ = 0;
        left_ = 0;
        good_ = false;
    }
    /// A start of frame that another node sent. With a request pending the
    /// node joins it: its own start of frame would have been the same bit.
    void receive_start() {
        if (hold_ != 0u || !take()) {
            sending_ = false;
        }
        hold_ = 0;
        state_ = State::frame;
        begin_frame();
        frame_bit(false);
    }

    // ---- one bit of a frame ----------------------------------------------------

    void frame_bit(bool level) {
        if (sending_) {
            const bool mine = out_[at_];
            if (stage_ == Stage::ack) {
                // "the CAN Core ignores acknowledge errors ... in Loop Back Mode"
                if (level && !looped()) {
                    fail(CanError::acknowledge);
                    return;
                }
            } else if (mine != level) {
                const bool arbitrating = stage_ >= Stage::base_id && stage_ <= Stage::extended_rtr;
                if (mine && arbitrating) {
                    sending_ = false;   // a lower identifier has the bus
                    unsent(Tsr::alst0);
                } else {
                    fail(mine ? CanError::bit_recessive : CanError::bit_dominant);
                    return;
                }
            }
            ++at_;
        }
        const CanError wrong = parse(level);
        if (wrong != CanError::none) {
            fail(wrong);
        }
    }
    /// The receiver: the error the bit shows, or none.
    CanError parse(bool level) {
        if (stage_ <= Stage::crc_delimiter && run_ == 5u) {
            if (level == last_) {
                return CanError::stuff;
            }
            last_ = level;
            run_ = 1;
            return CanError::none;
        }
        if (stage_ <= Stage::checksum) {
            run_ = level == last_ ? static_cast<uint8_t>(run_ + 1u) : uint8_t{1};
            last_ = level;
        }
        if (stage_ < Stage::checksum) {
            crc_ = sim_detail::bxcan_crc_step(crc_, level);
        }
        switch (stage_) {
            case Stage::sof:
                started_ = stamp_;   // "captured on the sample point of the Start Of Frame bit"
                expect(Stage::base_id, 11);
                break;
            case Stage::base_id:
                if (gather(level)) {
                    in_.id = value_;
                    expect(Stage::rtr, 1);
                }
                break;
            case Stage::rtr:
                in_.remote = level;
                expect(Stage::ide, 1);
                break;
            case Stage::ide:
                in_.extended = level;
                expect(level ? Stage::extension : Stage::reserved, level ? 18 : 1);
                break;
            case Stage::extension:
                if (gather(level)) {
                    in_.id = (in_.id << 18) | value_;
                    expect(Stage::extended_rtr, 1);
                }
                break;
            case Stage::extended_rtr:
                in_.remote = level;
                expect(Stage::reserved, 2);
                break;
            case Stage::reserved:
                if (gather(level)) {
                    expect(Stage::dlc, 4);
                }
                break;
            case Stage::dlc:
                if (gather(level)) {
                    in_.dlc = static_cast<uint8_t>(value_);
                    byte_ = 0;
                    expect(in_.length() != 0u ? Stage::data : Stage::checksum, in_.length() != 0u ? 8 : 15);
                }
                break;
            case Stage::data:
                if (gather(level)) {
                    in_.data[byte_] = static_cast<uint8_t>(value_);
                    ++byte_;
                    expect(byte_ < in_.length() ? Stage::data : Stage::checksum, byte_ < in_.length() ? 8 : 15);
                }
                break;
            case Stage::checksum:
                if (gather(level)) {
                    good_ = value_ == crc_;
                    stage_ = Stage::crc_delimiter;
                }
                break;
            case Stage::crc_delimiter:
                if (!level) {
                    return CanError::form;
                }
                stage_ = Stage::ack;
                break;
            case Stage::ack: stage_ = Stage::ack_delimiter; break;
            case Stage::ack_delimiter:
                if (!good_) {
                    return CanError::crc;   // known since the checksum, whatever this bit says
                }
                if (!level) {
                    return CanError::form;
                }
                expect(Stage::eof, 7);
                break;
            case Stage::eof:
                --left_;
                if (!level) {
                    if (left_ == 0u && !sending_) {
                        overload();   // a receiver takes the last bit's error for a call for time
                        return CanError::none;
                    }
                    return CanError::form;
                }
                if (left_ == 1u) {
                    received();   // "no error until the last but one bit of the EOF field"
                } else if (left_ == 0u) {
                    finished();
                }
                break;
        }
        return CanError::none;
    }
    void expect(Stage stage, uint8_t bits) {
        stage_ = stage;
        left_ = bits;
        value_ = 0;
    }
    bool gather(bool level) {
        value_ = (value_ << 1) | (level ? 1u : 0u);
        return --left_ == 0u;
    }
    /// Valid for a receiver. A node hears its own frames in loop-back alone.
    void received() {
        if (sending_ && !looped()) {
            return;
        }
        if (!sending_) {
            set_code(CanError::none);
            if (rec_ > 0u) {
                rec_ = rec_ > 128u ? 120u : rec_ - 1u;   // "decremented by 1 or reset to 120"
                judge_counters();
            }
        }
        accept();
    }
    void finished() {
        const bool mine = sending_;
        if (mine) {
            set_code(CanError::none);
            emptied(box_, Tsr::rqcp0 | Tsr::txok0);
            tec_ -= tec_ > 0u ? 1u : 0u;
            judge_counters();
        }
        sending_ = false;
        was_sending_ = mine;
        hold_ = mine && passive_ ? 8u : 0u;
        state_ = State::intermission;
        between_ = 0;
    }

    // ---- errors (32.7.6) ---------------------------------------------------------

    void set_code(CanError code) { regs_.set(R::Esr::reg, R::Esr::lec, static_cast<uint32_t>(code)); }
    /// ERRI is "set by hardware when a bit of the CAN_ESR has been set on
    /// error detection and the corresponding interrupt in the CAN_IER is
    /// enabled".
    void raise(const Field& enable) {
        if (regs_.has(Ier::reg, enable)) {
            after_a_few(What::error);
        }
    }

    void fail(CanError code) {
        const bool was_passive = passive_;
        const bool sender = state_ == State::frame ? sending_ : was_sending_;
        set_code(code);
        raise(Ier::lecie);
        if (state_ == State::frame && sending_) {
            unsent(Tsr::terr0);
        }
        was_sending_ = sender;
        sending_ = false;
        overload_ = false;
        if (sender) {
            // A passive node alone on its bus is not counted out for it.
            if (!(code == CanError::acknowledge && was_passive)) {
                if (tec_ + 8u > 255u) {
                    bus_off_ = true;   // measured: the register keeps the 248 it had
                    raise(Ier::bofie);
                } else {
                    tec_ += 8;
                }
            }
        } else {
            count_receive(state_ == State::flag ? 8 : 1);
        }
        judge_counters();
        if (bus_off_) {
            level_ = true;
            show();
            state_ = State::off;
            if (has(Mcr::inrq) || has(Mcr::sleep)) {
                steer();
            } else if (has(Mcr::abom)) {
                start_recovery();
            }
            return;
        }
        // The state the error met decides the flag's kind, not the one it led to.
        begin_flag(!was_passive);
    }
    /// A dominant bit where the bus should rest: another node asks for time,
    /// and the answer is the same flag. It counts as no error.
    void overload() {
        was_sending_ = false;
        sending_ = false;
        overload_ = true;
        begin_flag(true);
    }
    void begin_flag(bool dominant) {
        state_ = State::flag;
        dominant_flag_ = dominant;
        left_ = 6;
        echo_ = 0;
        hold_ = was_sending_ && passive_ ? 8u : 0u;
    }
    void flag_bit(bool level) {
        if (dominant_flag_ && level) {
            fail(CanError::bit_dominant);
            return;
        }
        if (--left_ == 0u) {
            state_ = State::flag_echo;
        }
    }
    void count_receive(uint32_t by) {
        rec_ = std::min<uint32_t>(rec_ + by, 255u);
        judge_counters();
    }
    void judge_counters() {
        const auto change = [this](bool& held, bool is, const Field& enable) {
            if (is && !held) {
                raise(enable);
            }
            held = is;
        };
        change(warning_, bus_off_ || tec_ >= 96u || rec_ >= 96u, Ier::ewgie);
        change(passive_, bus_off_ || tec_ > 127u || rec_ > 127u, Ier::epvie);
    }

    SimBxcan* owner_;
    uint8_t banks_;
    bool shared_;
    bool triggered_;
    SimRegisters regs_;
    bool gate_ = false;
    uint32_t noise_ = 1;
    std::vector<Later> later_{};

    // The mailboxes and the FIFOs.
    uint32_t pending_ = 0;
    uint32_t aborting_ = 0;    ///< aborted while on the wire
    uint32_t asked_ = 0;
    std::array<uint32_t, R::mailboxes> order_{};
    uint8_t after_ = 0;        ///< the mailbox after the one requested last
    std::array<std::vector<Stored>, R::fifos> fifo_{};

    // The bit.
    uint64_t due_ = SimBus::never;
    bool sampling_ = false;
    bool level_ = true;        ///< what the node says, wherever it is let out
    bool sampled_ = true;
    bool asleep_ = true;       ///< which of the two modes a halted node is in or on its way to
    State state_ = State::halted;
    uint32_t recessive_ = 0;
    uint32_t sequences_ = 0;
    uint32_t hold_ = 0;        ///< bits this node still leaves the idle bus to others
    uint8_t between_ = 0;
    uint8_t echo_ = 0;
    bool dominant_flag_ = false;
    bool overload_ = false;

    // The frame, sent and heard.
    bool sending_ = false;
    bool was_sending_ = false;
    uint8_t box_ = 0;
    std::vector<bool> out_{};
    size_t at_ = 0;
    Frame in_{};
    Stage stage_ = Stage::sof;
    uint32_t crc_ = 0;
    uint32_t value_ = 0;
    uint8_t left_ = 0;
    uint8_t byte_ = 0;
    uint8_t run_ = 0;
    bool last_ = true;
    bool good_ = false;        ///< the checksum was right
    uint16_t started_ = 0;
    uint16_t stamp_ = 0;       ///< "incremented each CAN bit time"

    // Errors.
    uint32_t tec_ = 0;
    uint32_t rec_ = 0;
    bool warning_ = false;
    bool passive_ = false;
    bool bus_off_ = false;
};

/**
 * A simulated chip's table for the block (BxcanChip): `count` instances over
 * one table of `banks` filter banks, the first one's. Their signals are on
 * alternate function 7 of the pads route() names.
 */
template <uint8_t count, uint8_t banks, bool triggered>
struct SimCanTable : SimChip {
    static_assert(count == 1u || count == 2u);
    using PinPull = SimPull;
    static constexpr uint8_t instances = count;

    template <uint8_t n>
    static SimBxcan& model() {
        static_assert(n >= 1u && n <= count);
        return models_[n - 1u];
    }

    template <uint8_t n>
    static constexpr bool present() {
        return n >= 1u && n <= count;
    }
    template <uint8_t n>
    static BxcanRegs::Block<SimWord>& regs() {
        return model<n>().block;
    }
    template <uint8_t n>
    static constexpr uint8_t tx_irq() {
        return line(n, 0);
    }
    template <uint8_t n>
    static constexpr uint8_t rx_irq(uint8_t fifo) {
        return line(n, static_cast<uint8_t>(1u + fifo));
    }
    template <uint8_t n>
    static constexpr uint8_t sce_irq() {
        return line(n, 3);
    }
    template <uint8_t n>
    static void can_clock(bool on) {
        SimBus::idle();
        model<n>().gate(on);
    }
    template <uint8_t n>
    static bool can_clock() {
        SimBus::idle();
        return model<n>().gate();
    }
    template <uint8_t n>
    static void can_reset() {
        SimBus::idle();
        model<n>().reset();
    }
    template <uint8_t n>
    static constexpr BxcanFilterBlock filters() {
        return {1, banks, count == 2u};
    }
    static constexpr bool time_triggered_works = triggered;
    static constexpr auto can_tx_speed = SimChip::PinSpeed::high;

    /// The machine at time zero, the instances on its bus, its pads and its
    /// interrupt lines, the clock gates closed.
    static void reset(const SimPace& pace = {}) {
        SimChip::reset(pace);
        join<1>({'A', 11}, {'A', 12});
        if constexpr (count == 2u) {
            join<2>({'B', 5}, {'B', 6});
        }
    }

private:
    static constexpr uint8_t line(uint8_t n, uint8_t which) { return static_cast<uint8_t>(30u + 4u * n + which); }

    template <uint8_t n>
    static void join(SimPadName rx, SimPadName tx) {
        SimBxcan& m = model<n>();
        SimPads::route(rx, 7, m.rx);
        SimPads::route(tx, 7, m.tx);
        m.power_on();
        SimBus::attach(m, &m.block, sizeof m.block);
        SimBus::wire(tx_irq<n>(), [](const void* self) { return static_cast<const SimBxcan*>(self)->tx_raised(); }, &m);
        SimBus::wire(rx_irq<n>(0), [](const void* self) { return static_cast<const SimBxcan*>(self)->rx_raised(0); }, &m);
        SimBus::wire(rx_irq<n>(1), [](const void* self) { return static_cast<const SimBxcan*>(self)->rx_raised(1); }, &m);
        SimBus::wire(sce_irq<n>(), [](const void* self) { return static_cast<const SimBxcan*>(self)->sce_raised(); }, &m);
    }

    // The second of the two is on no bus of a single table.
    static inline std::array<SimBxcan, 2> models_{{{"CAN1", &models_[0], banks, count == 2u, triggered},
                                                   {"CAN2", &models_[0], banks, count == 2u, triggered}}};
};

/// A pair over 28 banks, the time-triggered mode under erratum: an STM32F446.
using SimCan = SimCanTable<2, BxcanRegs::banks_most, false>;
/// One instance with the 14 banks of 32.3.4, and the mode as the manual has it.
using SimCanSingle = SimCanTable<1, 14, true>;

static_assert(BxcanChip<SimCan> && BxcanChip<SimCanSingle>);

} // namespace brio
