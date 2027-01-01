/*
 * sim_fdcan_v1.hpp
 *
 * ST's FDCAN, version 1, made of RAM: the peripheral that
 * brio/st/fdcan_v1.hpp drives, a CAN and CAN FD node that puts real frames
 * on a wire bit by bit, stuffed and with their checksums, and reads them
 * back from it. Several nodes whose pads are one net of the simulated pads
 * (brio/host/sim_pads.hpp) are a bus: they arbitrate, acknowledge and
 * destroy each other's frames as nodes do. Beside the node SimFdcan, the
 * chip's table that puts the driver on three of them.
 *
 *     using Can = brio::FdcanV1<brio::SimFdcan, 1>;
 *     brio::SimFdcan::reset({.access = 2});             // the machine at time zero
 *     Can::bus_clock(true);
 *     Can::enter(cfg);                                  // the driver, unchanged
 *
 * The model is written from the manual (RM0440 Rev 9 chapter 44, whose text
 * is RM0444's chapter 36 and RM0481's chapter 60) over the register
 * description the driver uses, from ISO 11898-1's frame for what the manual
 * leaves to it, and from what was measured on silicon where both are silent
 * (docs/st/fdcan_v1.md).
 *
 * TIME. The kernel clock is the core's, or half of it, as the table's
 * selector says; CKDIV divides it into the smallest time quantum. A bit
 * has two events: its start, where the node puts its level on the wire, and
 * its sample point, where it reads the wire and decides. From the sample
 * point of a recessive BRS bit to that of the CRC delimiter the data timing
 * applies. An idle node takes a falling edge as the start of a bit (the
 * hard synchronization); nodes on one simulated clock do not drift, so
 * there is no resynchronization.
 *
 * INIT crosses into the kernel clock's domain: a write is read back some
 * kernel clocks later, and only then does it act. TDCV falls up to three
 * kernel clocks after that.
 *
 * A frame sent shows first in TXBTO. Its event is in the message RAM a few
 * kernel clocks later, and TXEFS and the event's flags tell of it a few
 * after that. The manual orders none of the three, so a program that reads
 * one of them on the strength of another is caught here.
 *
 * WITH THE DELAY COMPENSATED the sender of an FD frame judges its data phase
 * at the secondary sample point, TDCV of the smallest quanta after a bit's
 * start, against the bit that arrives there; what it finds acts at the next
 * regular sample point (44.3.4). The way round takes a little more than the
 * two quanta that are counted: a point moved by a whole data bit was measured
 * to meet its own bit still. So the bit sent is there from the third quantum
 * to the last of its length after those two, and a point outside is a bit
 * error wherever two neighbours differ.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access with the clock gate
 * closed; INIT written before the value written last was read back
 * (44.4.6); CCE moved while INIT is clear; TEST, MON or ASM set outside the
 * configuration state; TXBAR or TXBCR written inside it (44.3.4); a request
 * for a buffer already pending, or out of the FIFO's turn; a transmit
 * buffer overwritten while its request is pending; an acknowledge index
 * that names no element held (44.3.7); restricted operation combined with
 * loop-back; the message RAM accessed by less than a word.
 *
 * WHAT A TEST CAN DO TO IT: `spoil`, a node that sends one frame wrong on
 * purpose; `ram_stalls`, a message RAM that does not answer; `kernel_dead`,
 * a kernel clock that does not run; `tim3`, the external timestamp source;
 * `tx_scan`, the length of a Tx scan (44.3.6), during which requests and
 * cancellations wait. The manual gives no length, so it is zero unless a
 * test says otherwise.
 *
 * WHAT IT DOES NOT DO: clock tolerance and resynchronization; the delay of
 * a transceiver, so the way round is the chip's own even through the pads;
 * the silicon's errata. Where the manual says both that the timeout counter
 * of the continuous mode starts again at zero (44.3.4) and that it stops
 * (44.4.11), the model starts it again.
 *
 * The static state of SimFdcan is one machine; reset() first in every test.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <utility>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/fdcan_v1.hpp"

namespace brio {

namespace sim_detail {

/// One step of a checksum of `bits` bits, most significant bit first.
constexpr uint32_t can_crc_step(uint32_t crc, bool bit, uint32_t polynomial, uint8_t bits) {
    const bool top = ((crc >> (bits - 1u)) & 1u) != 0u;
    crc = (crc << 1) & ((1u << bits) - 1u);
    return top != bit ? crc ^ polynomial : crc;
}

/// The three checksums of ISO 11898-1, run side by side until the frame
/// says which of them counts.
struct CanCrc {
    uint32_t c15 = 0;
    uint32_t c17 = 0;
    uint32_t c21 = 0;

    /// ISO frames start the two long ones from a leading one; the Bosch
    /// V1.0 format from zero.
    constexpr explicit CanCrc(bool iso) : c17(iso ? 1u << 16 : 0u), c21(iso ? 1u << 20 : 0u) {}
    constexpr void classic(bool bit) { c15 = can_crc_step(c15, bit, 0x4599u, 15); }
    constexpr void fd(bool bit) {
        c17 = can_crc_step(c17, bit, 0x1685Bu, 17);
        c21 = can_crc_step(c21, bit, 0x102899u, 21);
    }
};

/// The catalogue's check: the checksum of the nine characters "123456789".
constexpr CanCrc can_crc_check() {
    CanCrc c{false};
    for (const char ch : {'1', '2', '3', '4', '5', '6', '7', '8', '9'}) {
        for (int b = 7; b >= 0; --b) {
            const bool bit = ((static_cast<uint8_t>(ch) >> b) & 1u) != 0u;
            c.classic(bit);
            c.fd(bit);
        }
    }
    return c;
}
static_assert(can_crc_check().c15 == 0x059Eu && can_crc_check().c17 == 0x04F03u && can_crc_check().c21 == 0x0ED841u);

/// The stuff count field of an ISO FD frame: the count modulo eight in a
/// Gray code, and a bit that makes the ones even.
constexpr uint32_t can_stuff_count_field(uint32_t count) {
    const uint32_t n = count & 7u;
    const uint32_t gray = n ^ (n >> 1);
    const uint32_t odd = (gray ^ (gray >> 1) ^ (gray >> 2)) & 1u;
    return (gray << 1) | odd;
}

/// A frame as the wire carries it.
struct CanWireFrame {
    uint32_t id = 0;
    bool extended = false;
    bool remote = false;   ///< in an FD frame the bit in RTR's place, which is no request
    bool fd = false;
    bool brs = false;
    bool esi = false;
    uint8_t dlc = 0;
    std::array<uint8_t, 64> data{};

    constexpr uint8_t length() const { return remote && !fd ? uint8_t{0} : fdcan_dlc_to_length(dlc, fd); }
};

} // namespace sim_detail

/// What a node is told to get wrong in the next frame it starts.
enum class SimCanSpoil : uint8_t {
    nothing,
    checksum,       ///< the last bit of the checksum's sequence, inverted
    stuff,          ///< the first stuff bit after the identifier, inverted
    reserved_bit,   ///< the res bit of an FD frame, recessive: a format of the future
    delimiter,      ///< the CRC delimiter, dominant
};

/// One FDCAN: its registers (`block`), its slice of the message RAM (`ram`),
/// its two signals.
class SimFdcanV1 {
    using Regs = FdcanV1Regs;
    using Ram = FdcanV1Ram;
    using Cccr = Regs::Cccr;
    using Test = Regs::Test;
    using Ir = Regs::Ir;
    using Frame = sim_detail::CanWireFrame;

public:
    Regs::Block<SimWord> block{};
    std::array<SimWord, Ram::words> ram{};
    SimSignal rx{"RX"};
    SimSignal tx{"TX"};

    // ---- the test's hands ---------------------------------------------------

    SimCanSpoil spoil = SimCanSpoil::nothing;
    /// The message RAM does not answer the transmit handler from here on.
    bool ram_stalls = false;
    /// The kernel clock does not run: what has to cross into its domain does
    /// not.
    bool kernel_dead = false;
    /// tim3_cnt[15:0], the external timestamp.
    uint16_t tim3 = 0;
    /// Kernel clocks a Tx scan takes. One starts when TXBRP is updated and
    /// when a transmission starts; TXBAR and TXBCR written meanwhile keep
    /// their bits and act when it ends (44.4.27, 44.4.29).
    uint32_t tx_scan = 0;

    /// The message RAM as a device of its own on the bus.
    struct RamPort {
        SimFdcanV1* of;
        uint32_t read(uint32_t offset, uint8_t bytes) { return of->ram_read(offset, bytes); }
        void write(uint32_t offset, uint32_t value, uint8_t bytes) { of->ram_write(offset, value, bytes); }
        uint64_t next() const { return SimBus::never; }
        void run() {}
    };
    RamPort port{this};

    /// `first` is the instance with the divider; the first names itself.
    SimFdcanV1(const char* name, SimFdcanV1* first) : first_(first), regs_(Regs::block, name) {}
    SimFdcanV1(const SimFdcanV1&) = delete;
    SimFdcanV1& operator=(const SimFdcanV1&) = delete;

    /// Power applied: the registers at their reset values, the message RAM
    /// full of whatever it is full of.
    void power_on() {
        rx.moved = [](void* self) { static_cast<SimFdcanV1*>(self)->edge(); };
        rx.self = this;
        spoil = SimCanSpoil::nothing;
        ram_stalls = false;
        kernel_dead = false;
        tim3 = 0;
        tx_scan = 0;
        uint32_t x = 0x2545'F491u;
        for (uint32_t& w : store_) {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            w = x;
        }
        gate_ = false;
        kernel_ = 1;
        reset();
    }
    /// The reset line of the RCC. The message RAM keeps what it has.
    void reset() {
        regs_.reset();
        init_due_ = due_ = SimBus::never;
        tec_ = rec_ = 0;
        cel_ = 0;
        bus_off_ = passive_ = warning_ = false;
        lec_ = dlec_ = 7;
        tdcv_ = 0;
        tdcv_due_ = SimBus::never;
        resi_ = rbrs_ = redl_ = pxe_ = false;
        acknowledged_ = false;
        stamp_ = 0;
        stamp_phase_ = 0;
        clear_handlers();
        timeout_ = static_cast<uint16_t>(regs_.get(Regs::Tocc::reg, Regs::Tocc::top));
        halt();
    }
    void gate(bool on) {
        gate_ = on;
        if (on && !in_init() && due_ == SimBus::never) {
            begin_bit(SimBus::now());
        }
    }
    bool gate() const { return gate_; }
    /// Core cycles to one kernel clock.
    void kernel(uint8_t cycles) { kernel_ = cycles; }

    // ---- the bus's side -----------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        open("read");
        if (bytes != 4u) {
            regs_.breach("a register read " + std::to_string(bytes) + " bytes wide");
        }
        refresh();
        const uint32_t value = regs_.software_read(offset);
        if (offset == Regs::Psr::reg.offset) {
            lec_ = dlec_ = 7;
            resi_ = rbrs_ = redl_ = pxe_ = false;
        } else if (offset == Regs::Ecr::reg.offset) {
            cel_ = 0;
        }
        return value;
    }
    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!open("written")) {
            return;   // measured: a store through the closed gate lands nowhere
        }
        if (offset == Cccr::reg.offset) {
            write_control(value, bytes);
            return;
        }
        if (offset == Regs::Ckdiv::reg.offset && first_ != this) {
            regs_.breach("CKDIV written, which only the first instance has");
            return;
        }
        const bool requests = offset == Regs::Txbar::reg.offset || offset == Regs::Txbcr::reg.offset;
        if (requests && regs_.has(Cccr::reg, Cccr::cce)) {
            regs_.breach("a transmit request or cancellation written with CCE set");
            return;
        }
        regs_.software_write(offset, value, bytes);
        if (offset == Regs::Txbar::reg.offset) {
            ask(value & Regs::Txbar::ar.mask, 0);
        } else if (offset == Regs::Txbcr::reg.offset) {
            ask(0, value & Regs::Txbcr::cr.mask);
        } else if (offset == Regs::Rxf0a::reg.offset) {
            acknowledge(rx_fifo_[0], value, "receive FIFO 0");
        } else if (offset == Regs::Rxf1a::reg.offset) {
            acknowledge(rx_fifo_[1], value, "receive FIFO 1");
        } else if (offset == Regs::Txefa::reg.offset) {
            acknowledge(events_, value, "the transmit event FIFO");
        } else if (offset == Regs::Rxgfc::reg.offset) {
            // Measured: what is past the maximum reads back as the maximum.
            regs_.set(Regs::Rxgfc::reg, Regs::Rxgfc::lss,
                      std::min<uint32_t>(regs_.get(Regs::Rxgfc::reg, Regs::Rxgfc::lss), Ram::standard_filters));
            regs_.set(Regs::Rxgfc::reg, Regs::Rxgfc::lse,
                      std::min<uint32_t>(regs_.get(Regs::Rxgfc::reg, Regs::Rxgfc::lse), Ram::extended_filters));
        } else if (offset == Test::reg.offset) {
            show();
        } else if (offset == Regs::Tscv::reg.offset) {
            stamp_ = 0;
            stamp_phase_ = 0;
        } else if (offset == Regs::Tocv::reg.offset && timeout_source() == 0u) {
            timeout_ = timeout_top();
        }
    }
    uint64_t next() const {
        return gate_ && !kernel_dead ? std::min({due_, init_due_, event_due_, scan_due_, tdcv_due_}) : SimBus::never;
    }
    void run() {
        const uint64_t at = next();
        if (init_due_ == at) {
            init_due_ = SimBus::never;
            cross();
        } else if (tdcv_due_ == at) {
            tdcv_due_ = SimBus::never;
            tdcv_ = 0;
        } else if (event_due_ == at) {
            tell_event();
        } else if (scan_due_ == at) {
            scanned();
        } else if (sampling_) {
            sample();
        } else {
            begin_bit(due_);
        }
    }
    bool raised(uint8_t line) const {
        const uint32_t up = regs_.get(Ir::reg) & regs_.get(Regs::Ie::reg);
        const uint32_t to_one = groups_to_flags(regs_.get(Regs::Ils::reg));
        const Field& enable = line == 0u ? Regs::Ile::eint0 : Regs::Ile::eint1;
        return regs_.has(Regs::Ile::reg, enable) && (up & (line == 0u ? ~to_one : to_one)) != 0u;
    }

private:
    /// A FIFO of three elements by its indices.
    struct Fifo {
        uint8_t get = 0;
        uint8_t put = 0;
        uint8_t fill = 0;
        bool full() const { return fill == Ram::depth; }
    };
    enum class State : uint8_t {
        halted,         ///< INIT set
        integrating,    ///< waiting for eleven recessive bits
        recovering,     ///< bus off, waiting for 129 times eleven
        idle,
        frame,
        flag,           ///< the six bits of an error or overload flag
        flag_echo,      ///< the others' flags, until the wire is recessive
        delimiter,      ///< its eight recessive bits
        intermission,
    };
    enum class Stage : uint8_t {
        sof, base_id, rtr, ide, extension, extended_rtr, fdf, reserved, brs, esi, dlc, data, checksum,
        crc_delimiter, ack, ack_delimiter, eof,
    };

    static constexpr uint8_t next_of(uint8_t index) { return static_cast<uint8_t>((index + 1u) % Ram::depth); }

    bool open(const char* what) {
        if (!gate_) {
            regs_.breach(std::string("a register ") + what + " with the clock gate closed");
        }
        return gate_;
    }
    bool has(const Field& f) const { return regs_.has(Cccr::reg, f); }
    bool in_init() const { return has(Cccr::init); }
    bool looped() const { return regs_.has(Test::reg, Test::lbck); }
    void flag(const Field& f) { regs_.set(Ir::reg, f, 1); }

    /// 44.4.17's groups.
    static uint32_t groups_to_flags(uint32_t groups) {
        using I = Ir;
        using L = Regs::Ils;
        uint32_t f = 0;
        f |= (groups & L::rxfifo0) != 0u ? (I::rf0n | I::rf0f | I::rf0l) : 0u;
        f |= (groups & L::rxfifo1) != 0u ? (I::rf1n | I::rf1f | I::rf1l) : 0u;
        f |= (groups & L::smsg) != 0u ? (I::hpm | I::tc | I::tcf) : 0u;
        f |= (groups & L::tferr) != 0u ? (I::tfe | I::tefn | I::teff | I::tefl) : 0u;
        f |= (groups & L::misc) != 0u ? (I::tsw | I::mraf | I::too) : 0u;
        f |= (groups & L::berr) != 0u ? (I::elo | I::ep) : 0u;
        f |= (groups & L::perr) != 0u ? (I::ew | I::bo | I::wdi | I::pea | I::ped | I::ara) : 0u;
        return f;
    }

    // ---- CCCR ---------------------------------------------------------------

    void write_control(uint32_t value, uint8_t bytes) {
        const uint32_t before = regs_.get(Cccr::reg);
        const bool init = (before & Cccr::init) != 0u;
        const bool configuring = init && (before & Cccr::cce) != 0u;
        regs_.software_write(Cccr::reg.offset, value, bytes);
        const uint32_t after = regs_.get(Cccr::reg);

        // INIT: the word keeps the old value until the new one has crossed.
        regs_.set(Cccr::reg, Cccr::init, init);
        const bool wanted = (after & Cccr::init) != 0u;
        if (!acknowledged_ && wanted != init) {
            if (init_due_ != SimBus::never && wanted != init_to_) {
                regs_.breach("INIT written before the value written last was read back");
            }
            init_to_ = wanted;
            init_due_ = SimBus::now() + kernel_ * (3u + SimBus::draw(4));
        } else if (init_due_ != SimBus::never && wanted != init_to_) {
            regs_.breach("INIT written before the value written last was read back");
        }

        if (((before ^ after) & Cccr::cce) != 0u) {
            if (!init) {
                regs_.breach("CCE changed with INIT clear");
                regs_.set(Cccr::reg, Cccr::cce, (before & Cccr::cce) != 0u);
            } else if ((after & Cccr::cce) != 0u) {
                clear_handlers();
                timeout_ = timeout_top();
            }
        }
        for (const Field& f : {Field{Cccr::test}, Field{Cccr::mon}, Field{Cccr::asm_}}) {
            if ((after & ~before & f.mask) != 0u && !configuring) {
                regs_.breach(std::string("CCCR.") + f.name + " set outside the configuration state");
                regs_.set(Cccr::reg, f, 0);
            }
        }
        if (!has(Cccr::test)) {
            regs_.put(Test::reg, 0);
        }
        if (!has(Cccr::csr)) {
            acknowledged_ = false;
        }
        rest();
        show();
    }
    /// INIT has crossed.
    void cross() {
        regs_.set(Cccr::reg, Cccr::init, init_to_);
        if (init_to_) {
            halt();
            return;
        }
        regs_.set(Cccr::reg, Cccr::cce, 0);
        if (has(Cccr::asm_) && looped()) {
            regs_.breach("restricted operation combined with loop-back");
        }
        state_ = bus_off_ ? State::recovering : State::integrating;
        recessive_ = 0;
        sequences_ = 0;
        begin_bit(SimBus::now());
    }
    /// INIT set, by software or by the block: the wire left recessive.
    void halt() {
        state_ = State::halted;
        sending_ = false;
        fast_ = false;
        due_ = SimBus::never;
        sampling_ = false;
        if (tdcv_ != 0u) {
            tdcv_due_ = SimBus::now() + kernel_ * (1u + SimBus::draw(3));
        }
        level_ = true;
        rest();
        show();
    }
    /// The clock stop, granted once nothing is pending and the bus is idle.
    void rest() {
        if (!has(Cccr::csr) || acknowledged_) {
            return;
        }
        if (state_ == State::halted || (state_ == State::idle && pending_ == 0u)) {
            acknowledged_ = true;
            regs_.set(Cccr::reg, Cccr::init, 1);
            init_due_ = SimBus::never;
            if (state_ != State::halted) {
                halt();
            }
        }
    }
    /// What setting CCE resets.
    void clear_handlers() {
        rx_fifo_[0] = rx_fifo_[1] = events_ = Fifo{};
        tx_get_ = tx_put_ = 0;
        tx_used_ = 0;
        pending_ = cancelling_ = occurred_ = cancelled_ = 0;
        asked_ = unasked_ = 0;
        event_due_ = scan_due_ = SimBus::never;
        priority_ = 0;
    }

    // ---- what the registers show --------------------------------------------

    void refresh() {
        regs_.set(Cccr::reg, Cccr::csa, acknowledged_);
        regs_.set(Test::reg, Test::rx, rx.seen);
        regs_.put(Regs::Ecr::reg, Regs::Ecr::tec.of(std::min<uint32_t>(tec_, 255u)) |
                                      Regs::Ecr::rec.of(std::min<uint32_t>(rec_, 127u)) |
                                      (rec_ >= 128u ? Regs::Ecr::rp : 0u) | Regs::Ecr::cel.of(cel_));
        regs_.put(Regs::Psr::reg, Regs::Psr::lec.of(lec_) | Regs::Psr::act.of(activity()) |
                                      (passive_ ? Regs::Psr::ep : 0u) | (warning_ ? Regs::Psr::ew : 0u) |
                                      (bus_off_ ? Regs::Psr::bo : 0u) | Regs::Psr::dlec.of(dlec_) |
                                      (resi_ ? Regs::Psr::resi : 0u) | (rbrs_ ? Regs::Psr::rbrs : 0u) |
                                      (redl_ ? Regs::Psr::redl : 0u) | (pxe_ ? Regs::Psr::pxe : 0u) |
                                      Regs::Psr::tdcv.of(tdcv_));
        regs_.put(Regs::Hpms::reg, priority_);
        regs_.put(Regs::Rxf0s::reg, fifo_word(rx_fifo_[0], regs_.has(Ir::reg, Ir::rf0l)));
        regs_.put(Regs::Rxf1s::reg, fifo_word(rx_fifo_[1], regs_.has(Ir::reg, Ir::rf1l)));
        regs_.put(Regs::Txefs::reg, fifo_word(events_, regs_.has(Ir::reg, Ir::tefl)));
        const bool full = tx_full();
        regs_.put(Regs::Txfqs::reg,
                  (queue() ? 0u : Regs::Txfqs::tffl.of(Ram::depth - tx_used_) | Regs::Txfqs::tfgi.of(tx_get_)) |
                      Regs::Txfqs::tfqpi.of(tx_put_) | (full ? Regs::Txfqs::tfqf : 0u));
        regs_.put(Regs::Txbrp::reg, pending_);
        regs_.put(Regs::Txbcr::reg, cancelling_ | unasked_);
        regs_.put(Regs::Txbar::reg, asked_);
        regs_.put(Regs::Txbto::reg, occurred_);
        regs_.put(Regs::Txbcf::reg, cancelled_);
        regs_.put(Regs::Tscv::reg, stamp());
        regs_.put(Regs::Tocv::reg, timeout_);
        // Reloaded at every access the RAM answers, run down where it does not.
        regs_.set(Regs::Rwd::reg, Regs::Rwd::wdv, ram_stalls ? 0u : regs_.get(Regs::Rwd::reg, Regs::Rwd::wdc));
    }
    /// The three FIFO status registers have one shape.
    static uint32_t fifo_word(const Fifo& f, bool lost) {
        using S = Regs::Rxf0s;
        return S::f0fl.of(f.fill) | S::f0gi.of(f.get) | S::f0pi.of(f.put) | (f.full() ? S::f0f : 0u) |
               (lost ? S::rf0l : 0u);
    }
    uint32_t activity() const {
        switch (state_) {
            case State::halted:
            case State::integrating:
            case State::recovering: return 0;
            case State::frame: return sending_ ? 3u : 2u;
            case State::flag:
            case State::flag_echo:
            case State::delimiter: return was_sending_ ? 3u : 2u;
            case State::idle:
            case State::intermission: break;
        }
        return 1;
    }

    // ---- the message RAM ----------------------------------------------------

    uint32_t ram_read(uint32_t offset, uint8_t bytes) {
        ram_open(bytes, "read");
        return store_[offset / 4u];
    }
    void ram_write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!ram_open(bytes, "written")) {
            return;
        }
        const uint32_t word = offset / 4u;
        if (word >= Ram::tbsa) {
            const uint32_t buffer = (word - Ram::tbsa) / Ram::element_words;
            if ((((pending_ | asked_) >> buffer) & 1u) != 0u) {
                regs_.breach("transmit buffer " + std::to_string(buffer) + " written while its request is pending");
            }
        }
        store_[word] = value;
    }
    bool ram_open(uint8_t bytes, const char* what) {
        if (bytes != 4u) {
            regs_.breach(std::string("the message RAM ") + what + " by less than a word");
        }
        if (!gate_) {
            regs_.breach(std::string("the message RAM ") + what + " with the clock gate closed");
        }
        return gate_;
    }

    // ---- the transmit handler -----------------------------------------------

    bool queue() const { return regs_.has(Regs::Txbc::reg, Regs::Txbc::tfqm); }
    bool tx_full() const { return queue() ? pending_ == 7u : tx_used_ == Ram::depth; }

    /// Requests and cancellations written: at once, or when the scan ends.
    void ask(uint32_t requests, uint32_t cancellations) {
        asked_ |= requests;
        unasked_ |= cancellations;
        if (scan_due_ == SimBus::never) {
            scanned();
        }
    }
    /// No scan runs any more: what was asked meanwhile goes into TXBRP, which
    /// starts the next one.
    void scanned() {
        scan_due_ = SimBus::never;
        const uint32_t requests = std::exchange(asked_, 0u);
        const uint32_t cancellations = std::exchange(unasked_, 0u);
        if (requests != 0u) {
            request(requests);
        }
        if (cancellations != 0u) {
            cancel(cancellations);
        }
        if ((requests | cancellations) != 0u) {
            scan();
        }
    }
    void scan() {
        if (tx_scan != 0u && scan_due_ == SimBus::never) {
            scan_due_ = SimBus::now() + static_cast<uint64_t>(tx_scan) * kernel_;
        }
    }
    void request(uint32_t mask) {
        if (has(Cccr::mon) && !looped()) {
            return;   // bus monitoring holds TXBRP in reset
        }
        const uint8_t from = queue() ? uint8_t{0} : tx_put_;   // a FIFO's requests are its next elements
        for (uint8_t i = 0; i < Ram::depth; ++i) {
            const uint8_t b = static_cast<uint8_t>((from + i) % Ram::depth);
            const uint32_t bit = 1u << b;
            if ((mask & bit) == 0u) {
                continue;
            }
            if ((pending_ & bit) != 0u) {
                regs_.breach("a request for transmit buffer " + std::to_string(b) + ", already pending");
                continue;
            }
            if (!queue()) {
                if (tx_full() || b != tx_put_) {
                    regs_.breach("a request for transmit buffer " + std::to_string(b) + " out of the FIFO's turn");
                }
                tx_put_ = next_of(b);
                tx_used_ = static_cast<uint8_t>(std::min<uint32_t>(tx_used_ + 1u, Ram::depth));
            }
            pending_ |= bit;
            occurred_ &= ~bit;
            cancelled_ &= ~bit;
            cancelling_ &= ~bit;
        }
        settle_queue();
    }
    /// A queue's put index names a free buffer whenever there is one.
    void settle_queue() {
        if (queue()) {
            for (uint8_t i = 0; i < Ram::depth && ((pending_ >> tx_put_) & 1u) != 0u; ++i) {
                tx_put_ = next_of(tx_put_);
            }
        }
    }
    void cancel(uint32_t mask) {
        for (uint8_t b = 0; b < Ram::depth; ++b) {
            const uint32_t bit = 1u << b;
            if ((mask & bit) == 0u) {
                continue;
            }
            if (sending_ && b == buffer_ && (pending_ & bit) != 0u) {
                cancelling_ |= bit;   // it ends with the transmission
                continue;
            }
            const bool was_pending = (pending_ & bit) != 0u;
            drop(b);
            cancelled_ |= bit;
            if (was_pending) {
                raise_cancelled(bit);
            }
        }
    }
    void raise_cancelled(uint32_t bit) {
        if ((regs_.get(Regs::Txbcie::reg) & bit) != 0u) {
            flag(Ir::tcf);
        }
    }
    /// A buffer's request gone, whatever the reason; the FIFO moves to its
    /// next pending one.
    void drop(uint8_t b) {
        const uint32_t bit = 1u << b;
        const bool some = pending_ != 0u;
        pending_ &= ~bit;
        cancelling_ &= ~bit;
        if (!queue()) {
            while (tx_used_ > 0u && ((pending_ >> tx_get_) & 1u) == 0u) {
                tx_get_ = next_of(tx_get_);
                --tx_used_;
            }
            if (some && tx_used_ == 0u) {
                flag(Ir::tfe);
            }
        } else {
            settle_queue();
        }
    }
    /// The buffer the next transmission takes: the FIFO's oldest, or the
    /// lowest identifier, a standard one held against bits 28 to 18 of an
    /// extended one.
    uint8_t choose() const {
        if (!queue()) {
            return tx_get_;
        }
        uint8_t best = 0;
        uint32_t lowest = ~0u;
        for (uint8_t b = 0; b < Ram::depth; ++b) {
            if (((pending_ >> b) & 1u) == 0u) {
                continue;
            }
            const uint32_t head = store_[Ram::tbsa + b * Ram::element_words];
            const uint32_t id = (head & Ram::Head::xtd) != 0u ? Ram::Head::id.in(head)
                                                              : Ram::Head::standard_id.in(head) << 18;
            if (id < lowest) {
                lowest = id;
                best = b;
            }
        }
        return best;
    }
    /// Whether a frame may start at the next bit, and if so its bits made.
    bool take() {
        if (pending_ == 0u || has(Cccr::asm_) || hold_ != 0u) {
            return false;
        }
        if (ram_stalls) {
            flag(Ir::mraf);
            if (regs_.get(Regs::Rwd::reg, Regs::Rwd::wdc) != 0u) {
                flag(Ir::wdi);
            }
            regs_.set(Cccr::reg, Cccr::asm_, 1);
            return false;
        }
        buffer_ = choose();
        const uint32_t* e = &store_[Ram::tbsa + buffer_ * Ram::element_words];
        Frame f{};
        f.extended = (e[0] & Ram::Head::xtd) != 0u;
        f.id = f.extended ? Ram::Head::id.in(e[0]) : Ram::Head::standard_id.in(e[0]);
        f.remote = (e[0] & Ram::Head::rtr) != 0u;
        f.fd = has(Cccr::fdoe) && (e[1] & Ram::Format::fdf) != 0u;
        f.brs = f.fd && has(Cccr::brse) && (e[1] & Ram::Format::brs) != 0u;
        f.esi = f.fd && !f.remote && (passive_ || (e[0] & Ram::Head::esi) != 0u);
        f.dlc = f.fd && f.remote ? uint8_t{0} : static_cast<uint8_t>(Ram::Format::dlc.in(e[1]));
        for (uint8_t i = 0; i < f.length(); ++i) {
            f.data[i] = static_cast<uint8_t>(e[2u + i / 4u] >> (8u * (i % 4u)));
        }
        encode(f);
        sending_ = true;
        scan();
        return true;
    }
    /// The frame's bits, stuffed, from the start of frame to its end.
    void encode(const Frame& f) {
        out_.clear();
        sim_detail::CanCrc crc{!has(Cccr::niso)};
        const SimCanSpoil wrong = std::exchange(spoil, SimCanSpoil::nothing);
        bool wrong_stuff = wrong == SimCanSpoil::stuff;
        spoiled_ = wrong != SimCanSpoil::nothing;
        bool last = true;
        uint8_t run = 0;
        uint32_t stuffed = 0;
        // One bit of the part where five equal bits call for a sixth.
        const auto put = [&](bool bit, bool counted = true) {
            if (run == 5u) {
                const bool stuff = !last;
                bool sent = stuff;
                if (wrong_stuff && out_.size() > 13u) {
                    sent = !stuff;
                    wrong_stuff = false;
                }
                out_.push_back(sent);
                crc.fd(stuff);
                ++stuffed;
                last = stuff;
                run = 1;
            }
            out_.push_back(bit);
            if (counted) {
                crc.classic(bit);
            }
            crc.fd(bit);
            run = bit == last ? static_cast<uint8_t>(run + 1u) : uint8_t{1};
            last = bit;
        };
        const auto put_many = [&](uint32_t value, uint8_t bits, bool counted = true) {
            for (int i = bits - 1; i >= 0; --i) {
                put(((value >> i) & 1u) != 0u, counted);
            }
        };
        put(false);
        if (f.extended) {
            put_many(f.id >> 18, 11);
            put(true);    // SRR
            put(true);    // IDE
            put_many(f.id & 0x3'FFFFu, 18);
            put(f.remote);
        } else {
            put_many(f.id, 11);
            put(f.remote);
            put(false);   // IDE
        }
        put(f.fd);
        if (f.fd) {
            put(wrong == SimCanSpoil::reserved_bit);
            put(f.brs);
            put(f.esi);
        } else if (f.extended) {
            put(false);   // r0
        }
        put_many(f.dlc, 4);
        for (uint8_t i = 0; i < f.length(); ++i) {
            put_many(f.data[i], 8);
        }
        if (!f.fd) {
            put_many(crc.c15 ^ (wrong == SimCanSpoil::checksum ? 1u : 0u), 15, false);
            if (run == 5u) {
                out_.push_back(!last);
            }
        } else {
            // From here a stuff bit has a fixed place: before the first bit
            // and after every fourth.
            uint8_t place = 0;
            const auto fixed = [&](uint32_t value, uint8_t bits, bool counted) {
                for (int i = bits - 1; i >= 0; --i) {
                    if (place++ % 4u == 0u) {
                        out_.push_back(!out_.back());
                    }
                    const bool bit = ((value >> i) & 1u) != 0u;
                    out_.push_back(bit);
                    if (counted) {
                        crc.fd(bit);
                    }
                }
            };
            if (!has(Cccr::niso)) {
                fixed(sim_detail::can_stuff_count_field(stuffed), 4, true);
            }
            const bool longer = f.length() > 16u;
            const uint32_t sum = longer ? crc.c21 : crc.c17;
            fixed(sum ^ (wrong == SimCanSpoil::checksum ? 1u : 0u), longer ? 21 : 17, false);
        }
        out_.push_back(wrong != SimCanSpoil::delimiter);
        out_.insert(out_.end(), (long_acknowledge(f) ? 2u : 1u) + 1u + 7u, true);
    }
    /// An FD frame's acknowledge slot may be two bits long (ISO 11898-1). In
    /// either loop-back, where no dominant bit comes to end it, an
    /// STM32H562RG spends both (measured). What it does where another node
    /// answers has not been measured: one bit here.
    bool long_acknowledge(const Frame& f) const { return f.fd && looped(); }
    /// The transmission is over and valid.
    void sent() {
        const uint32_t bit = 1u << buffer_;
        const bool in_spite = (cancelling_ & bit) != 0u || has(Cccr::dar);
        const uint32_t* e = &store_[Ram::tbsa + buffer_ * Ram::element_words];
        occurred_ |= bit;
        if ((cancelling_ & bit) != 0u) {
            cancelled_ |= bit;
            raise_cancelled(bit);
        }
        if ((regs_.get(Regs::Txbtie::reg) & bit) != 0u) {
            flag(Ir::tc);
        }
        if ((e[1] & Ram::ToSend::efc) != 0u) {
            const uint32_t esi = in_.esi ? Ram::Head::esi.mask : 0u;
            event_ = {(e[0] & ~Ram::Head::esi) | esi,
                      (e[1] & (Ram::ToSend::mm | Ram::Format::dlc)) | (in_.fd ? Ram::Format::fdf : 0u) |
                          (in_.brs ? Ram::Format::brs : 0u) | Ram::Event::et.of(in_spite ? 2u : 1u) |
                          Ram::Event::txts.of(started_)};
            event_stored_ = false;
            event_due_ = SimBus::now() + a_few();
        }
        drop(buffer_);
        scan();
        if (!frozen() && tec_ > 0u) {
            --tec_;
        }
    }
    /// What the block does next about the same thing, in core cycles.
    uint64_t a_few() const { return static_cast<uint64_t>(kernel_) * (2u + SimBus::draw(2)); }
    /// The event of the frame sent: into the message RAM, and a little later
    /// into TXEFS and the flags.
    void tell_event() {
        event_due_ = SimBus::never;
        if (events_.full()) {
            flag(Ir::tefl);
            return;
        }
        if (!event_stored_) {
            std::copy(event_.begin(), event_.end(), &store_[Ram::efsa + events_.put * Ram::event_words]);
            event_stored_ = true;
            event_due_ = SimBus::now() + a_few();
            return;
        }
        push(events_);
        flag(Ir::tefn);
        if (events_.full()) {
            flag(Ir::teff);
        }
    }
    /// The transmission failed or lost its turn: again, unless told not to.
    /// TCF is a cancellation's that software asked for: where DAR alone ends
    /// the request TXBCF says so and TCF stays down (measured).
    void unsent() {
        const uint32_t bit = 1u << buffer_;
        const bool asked = (cancelling_ & bit) != 0u;
        if (asked || has(Cccr::dar)) {
            drop(buffer_);
            cancelled_ |= bit;
            if (asked) {
                raise_cancelled(bit);
            }
        }
    }

    // ---- the receive handler ------------------------------------------------

    static void push(Fifo& f) {
        f.put = next_of(f.put);
        ++f.fill;
    }
    void acknowledge(Fifo& f, uint32_t index, const char* name) {
        const uint32_t ahead = (index + Ram::depth - f.get) % Ram::depth;
        if (index >= Ram::depth || ahead >= f.fill) {
            regs_.breach("element " + std::to_string(index) + " of " + name + " acknowledged, which it does not hold");
            return;
        }
        f.get = next_of(static_cast<uint8_t>(index));
        f.fill = static_cast<uint8_t>(f.fill - ahead - 1u);
    }
    /// The filters, in order, for a frame valid on the wire.
    void accept() {
        const uint32_t config = regs_.get(Regs::Rxgfc::reg);
        const bool request = in_.remote && !in_.fd;
        const bool standard = !in_.extended;
        if (request && (config & (standard ? Regs::Rxgfc::rrfs.mask : Regs::Rxgfc::rrfe.mask)) != 0u) {
            return;
        }
        const uint32_t count = standard ? Regs::Rxgfc::lss.in(config) : Regs::Rxgfc::lse.in(config);
        for (uint8_t i = 0; i < count; ++i) {
            const uint32_t action = standard ? match_standard(store_[Ram::flssa + i])
                                             : match_extended(&store_[Ram::flesa + 2u * i]);
            switch (action) {
                case 1:
                case 2: store(static_cast<uint8_t>(action - 1u), i, false); return;
                case 3: return;
                case 4: note_priority(i, 0, 0); return;
                case 5:
                case 6: {
                    const uint8_t fifo = static_cast<uint8_t>(action - 5u);
                    const uint8_t at = rx_fifo_[fifo].put;
                    const bool kept = store(fifo, i, false);
                    note_priority(i, kept ? 2u + fifo : 1u, at);
                    return;
                }
                default: break;   // no match, or an element switched off
            }
        }
        const uint32_t rest = standard ? Regs::Rxgfc::anfs.in(config) : Regs::Rxgfc::anfe.in(config);
        if (rest < 2u) {
            store(static_cast<uint8_t>(rest), 0, true);
        }
    }
    /// The element's action when it matches, 0 when it does not.
    uint32_t match_standard(uint32_t e) const {
        using S = Ram::Standard;
        const uint32_t a = S::sfid1.in(e);
        const uint32_t b = S::sfid2.in(e);
        return matches(S::sft.in(e), in_.id, in_.id, a, b, true) ? S::sfec.in(e) : 0u;
    }
    uint32_t match_extended(const uint32_t* e) const {
        using X = Ram::Extended;
        const uint32_t masked = in_.id & regs_.get(Regs::Xidam::reg);
        return matches(X::eft.in(e[1]), masked, in_.id, X::efid1.in(e[0]), X::efid2.in(e[1]), false)
                   ? X::efec.in(e[0])
                   : 0u;
    }
    static bool matches(uint32_t type, uint32_t id, uint32_t raw, uint32_t a, uint32_t b, bool standard) {
        switch (type) {
            case 0: return id >= a && id <= b;
            case 1: return id == a || id == b;
            case 2: return (id & b) == (a & b);
            default: return !standard && raw >= a && raw <= b;
        }
    }
    void note_priority(uint8_t filter, uint32_t where, uint8_t index) {
        using H = Regs::Hpms;
        priority_ = H::fidx.of(filter) | H::msi.of(where) | H::bidx.of(where >= 2u ? index : 0u) |
                    (in_.extended ? H::flst : 0u);
        flag(Ir::hpm);
    }
    bool store(uint8_t which, uint8_t filter, bool unmatched) {
        Fifo& f = rx_fifo_[which];
        const bool overwrite = regs_.has(Regs::Rxgfc::reg, which == 0u ? Regs::Rxgfc::f0om : Regs::Rxgfc::f1om);
        if (f.full()) {
            if (!overwrite) {
                flag(which == 0u ? Ir::rf0l : Ir::rf1l);
                return false;
            }
            f.get = next_of(f.get);   // the oldest goes, and no flag says so (measured)
            --f.fill;
        }
        uint32_t* e = &store_[(which == 0u ? Ram::f0sa : Ram::f1sa) + f.put * Ram::element_words];
        // Under a standard identifier the eighteen low bits keep what the
        // receiver shifted in: 0x586 was measured under 0x2C3, the identifier
        // and the bit after it.
        e[0] = (in_.extended ? Ram::Head::id.of(in_.id) | Ram::Head::xtd
                             : Ram::Head::standard_id.of(in_.id) | in_.id << 1 | (in_.remote ? 1u : 0u)) |
               (in_.remote ? Ram::Head::rtr : 0u) | (in_.esi ? Ram::Head::esi : 0u);
        e[1] = Ram::Received::rxts.of(started_) | Ram::Format::dlc.of(in_.dlc) | (in_.brs ? Ram::Format::brs : 0u) |
               (in_.fd ? Ram::Format::fdf : 0u) | Ram::Received::fidx.of(unmatched ? 0x3Fu : filter) |
               (unmatched ? Ram::Received::anmf : 0u);
        const uint8_t length = in_.length();
        for (uint8_t i = 0; i < length; i = static_cast<uint8_t>(i + 4u)) {
            e[2u + i / 4u] = static_cast<uint32_t>(in_.data[i]) | static_cast<uint32_t>(in_.data[i + 1u]) << 8 |
                             static_cast<uint32_t>(in_.data[i + 2u]) << 16 |
                             static_cast<uint32_t>(in_.data[i + 3u]) << 24;
        }
        push(f);
        flag(which == 0u ? Ir::rf0n : Ir::rf1n);
        if (f.full()) {
            flag(which == 0u ? Ir::rf0f : Ir::rf1f);
        }
        return true;
    }

    // ---- the bit clock ------------------------------------------------------

    /// The smallest quantum and a phase's quantum, in core cycles.
    uint64_t mtq() const {
        const uint32_t code = first_->regs_.get(Regs::Ckdiv::reg, Regs::Ckdiv::pdiv);
        return static_cast<uint64_t>(kernel_) * (code == 0u ? 1u : 2u * code);
    }
    uint64_t quantum() const {
        return mtq() * (1u + (fast_ ? regs_.get(Regs::Dbtp::reg, Regs::Dbtp::dbrp)
                                    : regs_.get(Regs::Nbtp::reg, Regs::Nbtp::nbrp)));
    }
    uint64_t before_sample() const {
        return quantum() * (2u + (fast_ ? regs_.get(Regs::Dbtp::reg, Regs::Dbtp::dtseg1)
                                        : regs_.get(Regs::Nbtp::reg, Regs::Nbtp::ntseg1)));
    }
    uint64_t after_sample() const {
        return quantum() * (1u + (fast_ ? regs_.get(Regs::Dbtp::reg, Regs::Dbtp::dtseg2)
                                        : regs_.get(Regs::Nbtp::reg, Regs::Nbtp::ntseg2)));
    }

    void begin_bit(uint64_t at) {
        level_ = own_level();
        show();
        due_ = at + before_sample();
        sampling_ = true;
    }
    /// What this node says during the bit that begins.
    bool own_level() const {
        switch (state_) {
            case State::frame:
                if (sending_) {
                    return out_[at_];
                }
                return !(stage_ == Stage::ack && good_);
            case State::flag: return !dominant_flag_;
            default: return true;
        }
    }
    /// The pad: the test register's choice, or the node's bit when nothing
    /// holds it back.
    void show() {
        bool level = level_ || (has(Cccr::mon) || state_ == State::halted);
        switch (regs_.get(Test::reg, Test::tx)) {
            case 1: level = false; break;   // the sample point, a strobe too short to matter here
            case 2: level = false; break;
            case 3: level = true; break;
            default: break;
        }
        SimPads::update(tx, true, level);
    }
    /// The level at the sample point: the node's own in loop-back, where the
    /// pad is not looked at; in bus monitoring what it would have sent is
    /// added inside.
    bool wire() const {
        if (looped()) {
            return level_;
        }
        return rx.seen && (level_ || !has(Cccr::mon));
    }
    /// The receive pad moved: a falling edge starts a bit where the node
    /// waits for one.
    void edge() {
        if (rx.seen || looped() || !gate_) {
            return;
        }
        if (state_ == State::frame && sending_ && at_ == 0u && !sampling_) {
            begin_bit(SimBus::now());   // both were about to start: one bit for the two
            return;
        }
        const bool waiting = state_ == State::idle || state_ == State::integrating ||
                             (state_ == State::intermission && between_ > 0u);
        if (waiting && !sending_) {
            level_ = true;
            due_ = SimBus::now() + before_sample();
            sampling_ = true;
        }
    }

    void sample() {
        const bool level = wire();
        count_time();
        switch (state_) {
            case State::halted: break;
            case State::integrating: integrate(level); break;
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

    void integrate(bool level) {
        recessive_ = level ? recessive_ + 1u : 0u;
        if (recessive_ == 11u) {
            state_ = State::idle;
            hold_ = 0;
            idle();
        }
    }
    /// 129 times eleven recessive bits, the times counted in REC.
    void recover(bool level) {
        recessive_ = level ? recessive_ + 1u : 0u;
        if (recessive_ < 11u) {
            return;
        }
        recessive_ = 0;
        lec_ = static_cast<uint8_t>(CanError::bit_dominant);
        ++sequences_;
        rec_ = std::min<uint32_t>(sequences_, 127u);
        if (sequences_ == 129u) {
            tec_ = rec_ = 0;
            judge_counters();
            state_ = State::idle;
            hold_ = 0;
            idle();
        }
    }
    /// The bus is free after this bit.
    void idle() {
        if (take()) {
            state_ = State::frame;
            begin_frame();
            return;
        }
        rest();
    }
    void begin_frame() {
        at_ = 0;
        stage_ = Stage::sof;
        crc_ = sim_detail::CanCrc{!has(Cccr::niso)};
        run_ = 0;
        last_ = true;
        stuffed_ = 0;
        in_ = Frame{};
        value_ = 0;
        left_ = 0;
        good_ = false;
        switched_ = false;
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

    // ---- one bit of a frame -------------------------------------------------

    void frame_bit(bool level) {
        if (sending_) {
            const bool mine = out_[at_];
            if (stage_ == Stage::ack) {
                if (level && !looped()) {
                    fail(CanError::acknowledge);
                    return;
                }
            } else if (mine != level) {
                const bool arbitrating = stage_ >= Stage::base_id && stage_ <= Stage::extended_rtr;
                if (mine && arbitrating) {
                    sending_ = false;   // a lower identifier has the bus
                    unsent();
                } else {
                    fail(mine ? CanError::bit_recessive : CanError::bit_dominant);
                    return;
                }
            }
            if (late_bit_wrong()) {
                return;
            }
            ++at_;
        }
        const CanError wrong = parse(level);
        if (wrong != CanError::none) {
            fail(wrong);
        }
    }
    /// The secondary sample point passed since the last regular one, if any:
    /// the bit sent there against the bit that arrives there.
    bool late_bit_wrong() {
        if (!fast_ || !regs_.has(Regs::Dbtp::reg, Regs::Dbtp::tdc)) {
            return false;
        }
        const uint32_t to_sample = static_cast<uint32_t>(before_sample() / mtq());
        const uint32_t bit = to_sample + static_cast<uint32_t>(after_sample() / mtq());
        const uint32_t behind = tdcv_ <= to_sample ? 0u : (tdcv_ - to_sample + bit - 1u) / bit;
        if (at_ < fast_from_ + behind) {
            return false;   // the first bit of the data phase has not come to its point
        }
        const size_t sent = at_ - behind;
        const size_t arrived = tdcv_ <= way_round ? sent - 1u : sent + (tdcv_ - way_round - 1u) / bit;
        if (out_[sent] == out_[arrived]) {
            return false;
        }
        fail(out_[sent] ? CanError::bit_recessive : CanError::bit_dominant);
        return true;
    }
    /// The receiver: the error the bit shows, or none.
    CanError parse(bool level) {
        const bool classic_tail = stage_ == Stage::crc_delimiter && !in_.fd;
        if ((stage_ < Stage::checksum || (stage_ == Stage::checksum && !in_.fd) || classic_tail) && run_ == 5u) {
            if (level == last_) {
                return CanError::stuff;
            }
            last_ = level;
            run_ = 1;
            ++stuffed_;
            crc_.fd(level);
            return CanError::none;
        }
        const bool previous = last_;
        if (stage_ <= Stage::checksum) {
            run_ = level == last_ ? static_cast<uint8_t>(run_ + 1u) : uint8_t{1};
            last_ = level;
        }
        if (stage_ < Stage::checksum) {
            crc_.classic(level);
            crc_.fd(level);
        }
        switch (stage_) {
            case Stage::sof:
                started_ = stamp();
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
                expect(level ? Stage::extension : Stage::fdf, level ? 18 : 1);
                break;
            case Stage::extension:
                if (gather(level)) {
                    in_.id = (in_.id << 18) | value_;
                    expect(Stage::extended_rtr, 1);
                }
                break;
            case Stage::extended_rtr:
                in_.remote = level;
                expect(Stage::fdf, 1);
                break;
            case Stage::fdf:
                in_.fd = level;
                if (level && !has(Cccr::fdoe)) {
                    return CanError::form;
                }
                expect(level || in_.extended ? Stage::reserved : Stage::dlc, level || in_.extended ? 1 : 4);
                break;
            case Stage::reserved:
                if (in_.fd && level && !(sending_ && spoiled_)) {   // who spoiled it knows better
                    if (has(Cccr::pxhd)) {
                        return CanError::form;
                    }
                    pxe_ = true;
                    state_ = State::integrating;
                    recessive_ = 0;
                    return CanError::none;
                }
                if (in_.fd && sending_ && regs_.has(Regs::Dbtp::reg, Regs::Dbtp::tdc)) {
                    measure_delay();
                }
                expect(in_.fd ? Stage::brs : Stage::dlc, in_.fd ? 1 : 4);
                break;
            case Stage::brs:
                in_.brs = level;
                fast_ = switched_ = level;
                fast_from_ = at_;
                expect(Stage::esi, 1);
                break;
            case Stage::esi:
                in_.esi = level;
                expect(Stage::dlc, 4);
                break;
            case Stage::dlc:
                if (gather(level)) {
                    in_.dlc = static_cast<uint8_t>(value_);
                    byte_ = 0;
                    if (in_.length() != 0u) {
                        expect(Stage::data, 8);
                    } else {
                        begin_checksum();
                    }
                }
                break;
            case Stage::data:
                if (gather(level)) {
                    in_.data[byte_] = static_cast<uint8_t>(value_);
                    if (++byte_ == in_.length()) {
                        begin_checksum();
                    } else {
                        expect(Stage::data, 8);
                    }
                }
                break;
            case Stage::checksum: return checksum_bit(level, previous);
            case Stage::crc_delimiter:
                fast_ = false;
                if (!level) {
                    return CanError::form;
                }
                stage_ = Stage::ack;
                second_ack_ = false;
                break;
            case Stage::ack:
                if (long_acknowledge(in_) && !second_ack_) {
                    second_ack_ = true;
                    break;
                }
                stage_ = Stage::ack_delimiter;
                break;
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
                    received();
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
    bool long_sum() const { return in_.length() > 16u; }
    void begin_checksum() {
        place_ = 0;
        const uint8_t count = has(Cccr::niso) ? 0 : 4;
        expect(Stage::checksum, in_.fd ? static_cast<uint8_t>(count + (long_sum() ? 21u : 17u)) : uint8_t{15});
    }
    CanError checksum_bit(bool level, bool previous) {
        if (!in_.fd) {
            if (gather(level)) {
                good_ = value_ == crc_.c15;
                stage_ = Stage::crc_delimiter;
            }
            return CanError::none;
        }
        if (place_++ % 5u == 0u) {
            return level != previous ? CanError::none : CanError::form;   // a fixed stuff bit
        }
        const uint8_t sum_bits = long_sum() ? 21 : 17;
        if (left_ > sum_bits) {
            crc_.fd(level);
        }
        const bool end = gather(level);
        if (left_ == sum_bits) {
            counted_right_ = value_ == sim_detail::can_stuff_count_field(stuffed_);
            value_ = 0;
        }
        if (end) {
            const uint32_t sum = long_sum() ? crc_.c21 : crc_.c17;
            good_ = value_ == sum && (has(Cccr::niso) || counted_right_);
            stage_ = Stage::crc_delimiter;
        }
        return CanError::none;
    }
    /// The delay from the transmit output to the receive input, two of the
    /// smallest quanta inside the chip (measured).
    static constexpr uint32_t way_round = 2;
    /// That delay and the offset; not before the filter's window has passed.
    void measure_delay() {
        const uint32_t at = way_round + regs_.get(Regs::Tdcr::reg, Regs::Tdcr::tdco);
        tdcv_ = std::min<uint32_t>(std::max(at, regs_.get(Regs::Tdcr::reg, Regs::Tdcr::tdcf)), 127u);
    }

    /// Valid for a receiver: at the last bit but one of the end of frame. A
    /// node hears its own frames in loop-back alone.
    void received() {
        note_success();
        if (sending_ && !looped()) {
            return;
        }
        if (in_.fd) {
            redl_ = true;
            rbrs_ = in_.brs;
            resi_ = in_.esi;
        }
        if (!sending_ && !frozen() && rec_ > 0u) {
            rec_ = rec_ > 127u ? 127u : rec_ - 1u;
            judge_counters();
        }
        accept();
    }
    void note_success() { (switched_ ? dlec_ : lec_) = 0; }
    void finished() {
        const bool mine = sending_;
        if (mine) {
            sent();
            judge_counters();
        }
        sending_ = false;
        hold_ = mine ? (has(Cccr::txp) ? 2u : 0u) + (passive_ ? 8u : 0u) : 0u;
        state_ = State::intermission;
        between_ = 0;
    }

    // ---- errors -------------------------------------------------------------

    bool frozen() const { return has(Cccr::asm_); }

    void fail(CanError code) {
        const bool was_passive = passive_;
        const bool fast = switched_;
        const bool sender = state_ == State::frame ? sending_ : was_sending_;
        (fast ? dlec_ : lec_) = static_cast<uint8_t>(code);
        flag(fast ? Ir::ped : Ir::pea);
        switched_ = false;
        fast_ = false;
        if (cel_ == 0xFFu) {
            flag(Ir::elo);
        } else {
            ++cel_;
        }
        if (state_ == State::frame && sending_) {
            unsent();
        }
        was_sending_ = sender;
        sending_ = false;
        overload_ = false;
        if (sender) {
            // A passive node alone on its bus is not counted out for it.
            if (!frozen() && !(code == CanError::acknowledge && was_passive)) {
                tec_ += 8;
            }
        } else {
            count_receive(state_ == State::flag ? 8 : 1);
        }
        judge_counters();
        if (bus_off_) {
            regs_.set(Cccr::reg, Cccr::init, 1);
            halt();
            return;
        }
        if (frozen()) {
            state_ = State::integrating;   // no flag: it waits for the bus to be idle
            recessive_ = 0;
            return;
        }
        // The state the error met decides the flag's kind, not the one it led to.
        begin_flag(!was_passive);
    }
    /// A dominant bit where the bus should rest: another node asks for time,
    /// and the answer is the same flag. It counts as no error.
    void overload() {
        if (frozen()) {
            state_ = State::integrating;
            recessive_ = 0;
            return;
        }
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
        if (!frozen()) {
            rec_ = std::min<uint32_t>(rec_ + by, 135u);
            judge_counters();
        }
    }
    void judge_counters() {
        const auto change = [this](bool& held, bool is, const Field& f) {
            if (held != is) {
                held = is;
                flag(f);
            }
        };
        change(warning_, tec_ >= 96u || rec_ >= 96u, Ir::ew);
        change(passive_, tec_ >= 128u || rec_ >= 128u, Ir::ep);
        change(bus_off_, tec_ > 255u, Ir::bo);
    }

    // ---- the two counters of time -------------------------------------------

    uint16_t stamp() const {
        switch (regs_.get(Regs::Tscc::reg, Regs::Tscc::tss)) {
            case 1: return stamp_;
            case 2: return tim3;
            default: return 0;
        }
    }
    uint32_t timeout_source() const { return regs_.get(Regs::Tocc::reg, Regs::Tocc::tos); }
    uint16_t timeout_top() const { return static_cast<uint16_t>(regs_.get(Regs::Tocc::reg, Regs::Tocc::top)); }
    void count_time() {
        if (++stamp_phase_ <= regs_.get(Regs::Tscc::reg, Regs::Tscc::tcp)) {
            return;
        }
        stamp_phase_ = 0;
        if (regs_.get(Regs::Tscc::reg, Regs::Tscc::tss) == 1u && ++stamp_ == 0u) {
            flag(Ir::tsw);
        }
        if (!regs_.has(Regs::Tocc::reg, Regs::Tocc::etoc)) {
            return;
        }
        const uint32_t source = timeout_source();
        const Fifo* watched = source == 1u ? &events_ : source == 2u ? &rx_fifo_[0] : source == 3u ? &rx_fifo_[1] : nullptr;
        if (watched != nullptr && watched->fill == 0u) {
            timeout_ = timeout_top();
            return;
        }
        if (timeout_ != 0u && --timeout_ == 0u) {
            flag(Ir::too);
            if (watched == nullptr) {
                timeout_ = timeout_top();
            }
        }
    }

    SimFdcanV1* first_;
    SimRegisters regs_;
    std::array<uint32_t, Ram::words> store_{};
    bool gate_ = false;
    uint8_t kernel_ = 1;

    // INIT on its way, and the clock stop.
    uint64_t init_due_ = SimBus::never;
    bool init_to_ = true;
    bool acknowledged_ = false;

    // The handlers.
    std::array<Fifo, 2> rx_fifo_{};
    Fifo events_{};
    uint8_t tx_get_ = 0;
    uint8_t tx_put_ = 0;
    uint8_t tx_used_ = 0;       ///< a FIFO's elements between get and put
    uint32_t pending_ = 0;
    uint32_t cancelling_ = 0;   ///< cancelled while on the wire
    uint32_t occurred_ = 0;
    uint32_t cancelled_ = 0;
    uint32_t asked_ = 0;        ///< requests that wait for the end of a scan
    uint32_t unasked_ = 0;      ///< cancellations that do
    uint64_t scan_due_ = SimBus::never;
    std::array<uint32_t, Ram::event_words> event_{};   ///< on its way to the message RAM
    bool event_stored_ = false;                        ///< there, and TXEFS does not say so yet
    uint64_t event_due_ = SimBus::never;
    uint32_t priority_ = 0;     ///< HPMS

    // The bit.
    uint64_t due_ = SimBus::never;
    bool sampling_ = false;
    bool fast_ = false;         ///< the data timing applies
    bool level_ = true;         ///< what the node says, wherever it is let out
    State state_ = State::halted;
    uint32_t recessive_ = 0;
    uint32_t sequences_ = 0;
    uint32_t hold_ = 0;         ///< bits this node still leaves the idle bus to others
    uint8_t between_ = 0;
    uint8_t echo_ = 0;
    bool dominant_flag_ = false;
    bool overload_ = false;

    // The frame, sent and heard.
    bool sending_ = false;
    bool was_sending_ = false;
    bool spoiled_ = false;
    uint8_t buffer_ = 0;
    std::vector<bool> out_{};
    size_t at_ = 0;
    size_t fast_from_ = 0;      ///< the first bit of the data phase
    Frame in_{};
    Stage stage_ = Stage::sof;
    sim_detail::CanCrc crc_{true};
    uint32_t value_ = 0;
    uint8_t left_ = 0;
    uint8_t byte_ = 0;
    uint8_t run_ = 0;
    bool last_ = true;
    uint32_t stuffed_ = 0;
    uint8_t place_ = 0;
    bool counted_right_ = false;
    bool good_ = false;         ///< the checksum was right
    bool second_ack_ = false;   ///< the acknowledge slot's first bit is past
    bool switched_ = false;     ///< the frame passed a recessive BRS
    uint16_t started_ = 0;      ///< the timestamp at the start of frame

    // Errors and status.
    uint32_t tec_ = 0;
    uint32_t rec_ = 0;
    uint32_t cel_ = 0;
    bool warning_ = false;
    bool passive_ = false;
    bool bus_off_ = false;
    uint8_t lec_ = 7;
    uint8_t dlec_ = 7;
    uint32_t tdcv_ = 0;
    uint64_t tdcv_due_ = SimBus::never;   ///< INIT has crossed, and TDCV does not say so yet
    bool resi_ = false;
    bool rbrs_ = false;
    bool redl_ = false;
    bool pxe_ = false;

    // Time.
    uint16_t stamp_ = 0;
    uint32_t stamp_phase_ = 0;
    uint16_t timeout_ = 0xFFFF;
};

/// The kernel clock's sources on the simulated chip: the core's clock, half
/// of it, and one that never runs.
enum class SimFdcanClock : uint8_t { core = 0, half = 1, stopped = 2 };

/**
 * The simulated chip's table for the block (FdcanV1Chip): three instances,
 * as the largest STM32G4 has them, each with two interrupt lines. The
 * signals are on alternate function 3 of the pads route() names.
 */
struct SimFdcan : SimChip {
    using FdcanClock = SimFdcanClock;
    using PinPull = SimPull;

    /// SimChip's pad, and the verb a receive pad needs beside it.
    template <SimPinSel sel>
    struct Pad : SimPin<sel> {
        static void pull(SimPull p) { SimPin<sel>::function(sel.function, {.pull = p}); }
    };

    static constexpr uint8_t instances = 3;

    template <uint8_t n>
    static SimFdcanV1& model() {
        static_assert(n >= 1u && n <= instances);
        return models_[n - 1u];
    }

    template <uint8_t n>
    static constexpr bool present() {
        return n >= 1u && n <= instances;
    }
    template <uint8_t n>
    static FdcanV1Regs::Block<SimWord>& regs() {
        return model<n>().block;
    }
    template <uint8_t n>
    static SimWord* ram() {
        return model<n>().ram.data();
    }
    template <uint8_t n>
    static constexpr uint8_t irq(uint8_t line) {
        return static_cast<uint8_t>(40u + 2u * n + line);
    }

    static void fdcan_clock(bool on) {
        SimBus::idle();
        for (SimFdcanV1& m : models_) {
            m.gate(on);
        }
    }
    static bool fdcan_clock() {
        SimBus::idle();
        return models_[0].gate();
    }
    static void fdcan_reset() {
        SimBus::idle();
        for (SimFdcanV1& m : models_) {
            m.reset();
        }
    }
    static bool kernel_clock(SimFdcanClock c) {
        SimBus::idle();
        if (c == SimFdcanClock::stopped) {
            return false;
        }
        selected_ = c;
        for (SimFdcanV1& m : models_) {
            m.kernel(c == SimFdcanClock::half ? 2 : 1);
        }
        return true;
    }
    static uint8_t kernel_clock() {
        SimBus::idle();
        return static_cast<uint8_t>(selected_);
    }

    /// The machine at time zero, the three instances on its bus, its pads
    /// and its interrupt lines, the clock gate closed.
    static void reset(const SimPace& pace = {}) {
        SimChip::reset(pace);
        selected_ = SimFdcanClock::core;
        join<1>({'A', 11}, {'A', 12});
        join<2>({'B', 0}, {'B', 1});
        join<3>({'C', 2}, {'C', 3});
    }

private:
    template <uint8_t n>
    static void join(SimPadName rx, SimPadName tx) {
        SimFdcanV1& m = model<n>();
        SimPads::route(rx, 3, m.rx);
        SimPads::route(tx, 3, m.tx);
        m.power_on();
        SimBus::attach(m, &m.block, sizeof m.block);
        SimBus::attach(m.port, m.ram.data(), sizeof m.ram);
        SimBus::wire(irq<n>(0), [](const void* self) { return static_cast<const SimFdcanV1*>(self)->raised(0); }, &m);
        SimBus::wire(irq<n>(1), [](const void* self) { return static_cast<const SimFdcanV1*>(self)->raised(1); }, &m);
    }

    static inline std::array<SimFdcanV1, instances> models_{
        {{"FDCAN1", &models_[0]}, {"FDCAN2", &models_[0]}, {"FDCAN3", &models_[0]}}};
    static inline SimFdcanClock selected_ = SimFdcanClock::core;
};

static_assert(FdcanV1Chip<SimFdcan>);

} // namespace brio
