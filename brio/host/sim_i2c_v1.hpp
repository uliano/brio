/*
 * sim_i2c_v1.hpp
 *
 * ST's I2C, version 1, made of RAM: the peripheral that brio/st/i2c_v1.hpp
 * drives, clocking real bytes bit by bit over the simulated pads
 * (brio/host/sim_pads.hpp), so that two instances on two wires talk to each
 * other on a PC as two do on a bench. Beside it SimI2cV1Chip, the chip's
 * table that puts the driver on three such instances and on the streams of
 * brio/host/sim_dma_v2.hpp.
 *
 *     using Clock = brio::SimClock<64'000'000>;
 *     using Chip = brio::SimI2cV1Chip<>;
 *     using Host = brio::I2cV1Host<Chip, 1, host_pins>;
 *     Chip::reset({.access = 2});                        // the machine at time zero
 *     brio::SimPads::join({'B', 6}, {'B', 10});          // SCL, and so on
 *
 * The model is written from the manual, RM0090 Rev 22 chapter 27, over the
 * register description the driver uses. It is meant to be no kinder than the
 * silicon.
 *
 * THE SEQUENCES are the block. Each event flag rises where figures 241 to 244
 * put it and falls by its own sequence alone: SB and ADD10 by SR1 read and
 * then DR written, ADDR by SR1 read and then SR2 read (an ADDR that rose
 * between the two included, 27.6.7), STOPF by SR1 read with it up and then
 * CR1 written. SB, ADDR, ADD10 and the first empty data register hold SCL
 * low until served; TXE and RXNE do when the byte after them is over (BTF),
 * and so does a refusal a controller has not answered with a STOP or a START.
 *
 * THE WIRES. Both lines are open drain: an instance pulls a line low or lets
 * it go. What it sees of a line comes through its filters - the analog one, a
 * fixed delay, and DNF bus clocks - which drop a pulse shorter than
 * themselves, and then two bus clocks of synchronization.
 *
 * TIME is counted in bus clocks, `tick` cycles of the core each. A
 * controller's high and low phases are CCR's (27.6.8), each from the edge it
 * makes; the high one stops at TRISE until SCL is seen high (27.3.3). SDA
 * moves a hold time after the falling edge is seen, and SCL is let go a set-up
 * time later at the earliest; the manual says only that FREQ makes both
 * (27.6.2), so their length here, FREQ / 4 + 1 bus clocks, is the model's.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access with the clock gate
 * closed; CR1 written while START, STOP or PEC stands (27.6.1), SWRST apart;
 * PE cleared in controller mode (27.6.1); START with PE clear, with FREQ
 * outside 2 to 50 or with CCR under its floor; STOP asked with no transfer of
 * this end's; ITBUFEN with DMAEN, and DMAEN raised after ADDR is cleared
 * (27.3.8); OAR1 without its bit 14 (27.6.3); SR2 read with STOPF up and no
 * ADDR seen (27.6.7); DR written with SB up and SR1 not read, with TXE down, or
 * in a reception.
 *
 * WHERE THE MANUAL IS SILENT, or says one thing and the silicon another, the
 * model has a switch, and the suite passes both ways:
 *
 *   moves_late           a byte takes a few bus clocks from DR into the
 *                        shifter, or out of it into DR, and TXE or RXNE is
 *                        down meanwhile (measured), against the notes of
 *                        27.6.6, which keep the flag up;
 *   header_stands        ADD10 outlives the STOP (measured);
 *   empty_stands         a target's TXE outlives the tenure (measured),
 *                        against 27.6.6's "cleared by hardware after a stop";
 *   deaf_matches         with ACK clear an address that matches raises ADDR
 *                        all the same, as the list of 27.3.2 may be read;
 *   stop_after_refusal   STOPF rises after a byte this target refused;
 *   stray_bus_error      BERR rises once in a controller's transfer with
 *                        nothing wrong on the wire (ES0206 2.10.1);
 *   start_deaf           a START does not come out until SWRST (2.10.3).
 *
 * WHAT IT CHOOSES, each time against the driver: a byte given to a target
 * outside a read tenure wedges the next one, SCL low and no flag (measured);
 * PE cleared and set again with fewer than two accesses between is not seen
 * (measured); with DR empty BTF rises at the end of a byte sent and stands
 * until a STOP or a repeated START asked for in that byte is out (measured);
 * PE cleared inside a target's tenure cuts it at once (measured),
 * where 27.6.1 would have it wait; the controller's own SMBus extension limit
 * counts one stretch, not their sum.
 *
 * WHAT IT DOES NOT DO: the PEC a DMA block's end sends by itself (27.3.9),
 * the violated times of ES0206 2.10.4 and 2.10.5, and how slowly a line rises,
 * which is the wires' affair (SimPads::slow()).
 *
 * The static state of SimI2cV1Chip is one machine; reset() first in every
 * test.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <span>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dma.hpp"
#include "host/sim_dma_v2.hpp"
#include "host/sim_i2c_input.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/i2c_v1.hpp"
#include "st/regs/i2c_v1.hpp"

namespace brio {

class SimI2cV1 {
public:
    using R = I2cV1Regs;
    using Cr1 = R::Cr1;
    using Cr2 = R::Cr2;
    using Oar1 = R::Oar1;
    using Oar2 = R::Oar2;
    using Dr = R::Dr;
    using Sr1 = R::Sr1;
    using Sr2 = R::Sr2;
    using Ccr = R::Ccr;
    using Trise = R::Trise;
    using Fltr = R::Fltr;

    /// `analog` is the analog filter's delay in cycles of the core.
    SimI2cV1(const char* name, uint32_t analog) : regs_(R::block, name), analog_(analog) {
        scl.name = "SCL";
        sda.name = "SDA";
        smba.name = "SMBA";
        scl.self = sda.self = smba.self = this;
        scl.moved = [](void* self) { static_cast<SimI2cV1*>(self)->wire_moved(); };
        sda.moved = scl.moved;
        smba.moved = [](void* self) { static_cast<SimI2cV1*>(self)->alert_moved(); };
    }
    SimI2cV1(const SimI2cV1&) = delete;
    SimI2cV1& operator=(const SimI2cV1&) = delete;

    /// The registers as the driver sees them.
    R::Block<SimWord> block{};
    /// The pads' ends.
    SimSignal scl, sda, smba;

    /// The switches of the opening comment.
    struct Choices {
        bool moves_late = true;
        bool header_stands = true;
        bool empty_stands = true;
        bool deaf_matches = false;
        bool stop_after_refusal = false;
        bool stray_bus_error = false;
        bool start_deaf = false;
    };
    Choices choices{};

    // ---- what a test may ask -------------------------------------------------

    struct Counts {
        uint32_t starts = 0;        ///< START conditions this end made
        uint32_t stops = 0;         ///< STOP conditions this end made
        uint32_t sent = 0;          ///< data bytes this end put on the wire
        uint32_t received = 0;      ///< data bytes this end took off it, one refused included
        uint32_t empty_reads = 0;   ///< reads of DR with RXNE clear
        uint32_t resets = 0;        ///< SWRST set
    };
    const Counts& counts() const { return counts_; }
    bool controls() const { return master_; }
    /// A register's word, without the access.
    uint32_t peek(const Register& r) const { return regs_.get(r); }

    // ---- the RCC's side --------------------------------------------------------

    void bus_clock(bool on) {
        if (gate_ && !on && cut_at_ != SimBus::never) {
            cut();
        }
        const bool opens = on && !gate_;
        gate_ = on;
        if (opens) {
            resync();
        }
        outputs();
    }
    bool bus_clock() const { return gate_; }
    /// Core cycles in one cycle of the bus clock, and whether FLTR is there.
    void power_on(uint32_t tick, bool with_filter) {
        gate_ = false;
        tick_ = tick;
        has_filter_ = with_filter;
        choices = {};
        reset();
        counts_ = {};
    }
    /// RCC's reset bit, and what SWRST does.
    void reset() {
        regs_.reset();
        cut_at_ = SimBus::never;
        low_accesses_ = 0;
        machines_off();
        dr_full_ = wedged_ = false;
        resync();
        smba_out();
    }

    // ---- the lines out ----------------------------------------------------------

    /// The two interrupt outputs (27.4).
    bool events() const {
        const uint32_t en = cr2();
        const uint32_t f = sr1();
        return (en & Cr2::itevten) != 0u &&
               ((f & (Sr1::sb | Sr1::addr | Sr1::add10 | Sr1::stopf | Sr1::btf)) != 0u ||
                ((en & Cr2::itbufen) != 0u && (f & (Sr1::txe | Sr1::rxne)) != 0u));
    }
    bool errors() const { return (cr2() & Cr2::iterren) != 0u && (sr1() & error_flags) != 0u; }
    bool dma_tx() const { return gate_ && (cr2() & Cr2::dmaen) != 0u && transmits() && flag(Sr1::txe); }
    bool dma_rx() const { return gate_ && (cr2() & Cr2::dmaen) != 0u && !transmits() && flag(Sr1::rxne); }
    /// The receive stream took a byte and has `left` to come: one left is
    /// EOT_1 (27.3.8).
    void dma_took(uint16_t left) {
        if (left == 1u && (cr2() & Cr2::last) != 0u) {
            refuse_next_ = true;
        }
    }

    // ---- the bus's side -----------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (!touched("read")) {
            return 0u;
        }
        if (offset == Fltr::reg.offset && !has_filter_) {
            regs_.breach("FLTR read where the chip has none");
            return 0u;
        }
        const uint32_t value = regs_.software_read(offset);
        if (offset == Sr1::reg.offset) {
            seen_ = value;
            sr1_read_ = true;
        } else if (offset == Sr2::reg.offset) {
            read_sr2();
        } else if (offset == Dr::reg.offset) {
            read_dr();
        }
        return value;
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!touched("written")) {
            return;
        }
        if (on(Cr1::swrst) && offset != Cr1::reg.offset) {
            regs_.breach("a register written under SWRST");
            return;
        }
        if (offset == Cr1::reg.offset) {
            write_cr1(value, bytes);
        } else if (offset == Cr2::reg.offset) {
            if ((value & Cr2::dmaen) != 0u && (value & Cr2::itbufen) != 0u) {
                regs_.breach("CR2.ITBUFEN with DMAEN");
            }
            if ((value & ~cr2() & Cr2::dmaen) != 0u && involved() && phase_ == Phase::data && !flag(Sr1::addr)) {
                regs_.breach("CR2.DMAEN raised behind the clear of ADDR");
            }
            regs_.software_write(offset, value, bytes);
        } else if (offset == Oar1::reg.offset) {
            if ((value & Oar1::bit14) == 0u) {
                regs_.breach("OAR1 written without its bit 14");
            }
            regs_.software_write(offset, value, bytes);
        } else if (offset == Dr::reg.offset) {
            write_dr(static_cast<uint8_t>(value));
        } else if (offset == Fltr::reg.offset && !has_filter_) {
            regs_.breach("FLTR written where the chip has none");
        } else {
            regs_.software_write(offset, value, bytes);
        }
    }

    uint64_t next() const {
        return std::min({in_scl_.next(), in_sda_.next(), put_at_, timer_, setup_, move_at_, cut_at_, timeout_at()});
    }

    /// One event, the earliest; of two at one instant SCL's edge first.
    void run() {
        const uint64_t now = SimBus::now();
        if (in_scl_.next() <= now) {
            input(in_scl_, true);
        } else if (in_sda_.next() <= now) {
            input(in_sda_, false);
        } else if (cut_at_ <= now) {
            cut();
        } else if (move_at_ <= now) {
            move_at_ = SimBus::never;
            moved();
        } else if (put_at_ <= now) {
            put_at_ = SimBus::never;
            sda_low_ = !put_level_;
            setup_ = now + setup_time();
            outputs();
        } else if (setup_ <= now) {
            setup_ = SimBus::never;
            let_scl_go();
        } else if (timer_ <= now) {
            timer_ = SimBus::never;
            clock_step();
        } else if (timeout_at() <= now) {
            timed_out();
        }
    }

private:
    /// Where a frame stands.
    enum class Phase : uint8_t { none, address, second, data };
    /// Why SCL is held low: SB, ADD10 or ADDR not served; `byte`, a sender with
    /// nothing to send; `full`, a receiver with nowhere to put a byte;
    /// `ended`, a controller whose last byte was refused, by the other end or
    /// by itself under LAST, and who has not said STOP or START; `wedged`, for
    /// ever.
    enum class Wait : uint8_t { none, sb, header, addr, byte, full, ended, wedged };
    /// What the controller does once SCL is up again.
    enum class Plan : uint8_t { bit, stop, restart };
    /// The controller's clock.
    enum class Step : uint8_t { none, wait_free, start_hold, falling, low, released, rising, high, ending };

    static constexpr uint32_t error_flags =
        Sr1::berr | Sr1::arlo | Sr1::af | Sr1::ovr | Sr1::pecerr | Sr1::timeout | Sr1::smbalert;
    /// What falls with PE (27.6.1), and the requests CR1 may not be written
    /// under.
    static constexpr uint32_t with_pe = Cr1::ack | Cr1::pos | Cr1::start | Cr1::pec | Cr1::alert;
    static constexpr uint32_t requests = Cr1::start | Cr1::stop | Cr1::pec;
    static constexpr uint32_t tenure_facts =
        Sr2::tra | Sr2::gencall | Sr2::smbdefault | Sr2::smbhost | Sr2::dualf;
    /// How long a byte is on its way between DR and the shifter, in bus clocks.
    static constexpr uint32_t moving = 4;

    // ---- the registers' words ---------------------------------------------------

    uint32_t cr1() const { return regs_.get(Cr1::reg); }
    uint32_t cr2() const { return regs_.get(Cr2::reg); }
    uint32_t sr1() const { return regs_.get(Sr1::reg); }
    bool on(const Field& f) const { return regs_.has(Cr1::reg, f); }
    void done(const Field& f) { regs_.set(Cr1::reg, f, 0u); }
    bool flag(const Field& f) const { return regs_.has(Sr1::reg, f); }
    void set(const Field& f, bool up) { regs_.set(Sr1::reg, f, up ? 1u : 0u); }
    bool state(const Field& f) const { return regs_.has(Sr2::reg, f); }
    void tell(const Field& f, bool up) { regs_.set(Sr2::reg, f, up ? 1u : 0u); }
    bool transmits() const { return state(Sr2::tra); }
    bool stretches() const { return master_ || !on(Cr1::nostretch); }
    bool involved() const { return master_ || target_; }

    /// PE as the state machines have it.
    bool enabled() const { return running_; }

    uint32_t freq() const { return regs_.get(Cr2::reg, Cr2::freq); }
    uint32_t ccr() const { return std::max(1u, regs_.get(Ccr::reg, Ccr::ccr)); }
    bool fast() const { return regs_.has(Ccr::reg, Ccr::fs); }
    bool sixteen_nine() const { return fast() && regs_.has(Ccr::reg, Ccr::duty); }
    uint64_t high_time() const { return uint64_t{ccr()} * (sixteen_nine() ? 9u : 1u) * tick_; }
    uint64_t low_time() const { return uint64_t{ccr()} * (sixteen_nine() ? 16u : fast() ? 2u : 1u) * tick_; }
    uint64_t rise_time() const { return uint64_t{regs_.get(Trise::reg, Trise::trise)} * tick_; }
    uint32_t dnf() const { return regs_.get(Fltr::reg, Fltr::dnf); }
    uint32_t filter() const { return (regs_.has(Fltr::reg, Fltr::anoff) ? 0u : analog_) + dnf() * tick_; }
    uint64_t setup_time() const { return uint64_t{freq() / 4u + 1u} * tick_; }
    /// 27.3.5: the digital filter adds DNF + 1.
    uint64_t hold_time() const { return setup_time() + (dnf() != 0u ? uint64_t{dnf() + 1u} * tick_ : 0u); }

    // ---- software's accesses ------------------------------------------------------

    bool touched(const char* how) {
        if (!gate_) {
            regs_.breach(std::string(how) + " with its clock gate closed");
            return false;
        }
        if (cut_at_ != SimBus::never && ++low_accesses_ > 2u) {
            cut();
        }
        return true;
    }

    void write_cr1(uint32_t value, uint8_t bytes) {
        const uint32_t before = cr1();
        if ((value & Cr1::swrst) != 0u) {
            regs_.software_write(Cr1::reg.offset, value, bytes);
            if ((before & Cr1::swrst) == 0u) {
                ++counts_.resets;
            }
            const uint32_t kept = cr1();
            reset();
            choices.start_deaf = false;
            regs_.put(Cr1::reg, kept & Cr1::swrst);
            return;
        }
        if ((before & Cr1::swrst) == 0u && (before & requests) != 0u) {
            regs_.breach("CR1 written while START, STOP or PEC stands");
        }
        if ((seen_ & Sr1::stopf) != 0u && flag(Sr1::stopf)) {
            set(Sr1::stopf, false);
        }
        seen_ &= ~uint32_t{Sr1::stopf};
        regs_.software_write(Cr1::reg.offset, value, bytes);
        if ((before & Cr1::swrst) != 0u) {
            resync();
        }
        const bool pe = (value & Cr1::pe) != 0u;
        if (!pe) {
            if ((value & Cr1::start) != 0u) {
                regs_.breach("START with PE clear");
            }
            if (running_ && cut_at_ == SimBus::never) {
                if (master_) {
                    regs_.breach("PE cleared in controller mode");
                }
                // A level the block has to see: two accesses, or as long.
                cut_at_ = SimBus::now() + moving * tick_;
                low_accesses_ = 0;
            } else if (!running_) {
                regs_.put(Cr1::reg, cr1() & ~with_pe);
            }
        } else if (cut_at_ != SimBus::never) {
            cut_at_ = SimBus::never;   // too short a level: the block never saw PE low
        } else if (!running_) {
            // The bits PE = 0 clears are not taken by the store that sets it.
            regs_.put(Cr1::reg, cr1() & ~with_pe);
            running_ = true;
            outputs();
        }
        smba_out();
        if (!running_) {
            return;
        }
        const uint32_t asked = cr1() & ~before;
        if ((asked & Cr1::start) != 0u) {
            const uint32_t mhz = freq();
            if (mhz < 2u || mhz > 50u) {
                regs_.breach("START with CR2.FREQ outside 2 to 50");
            }
            if (regs_.get(Ccr::reg, Ccr::ccr) < (sixteen_nine() ? 1u : 4u)) {
                regs_.breach("START with CCR under its floor");
            }
        }
        if ((asked & Cr1::stop) != 0u && !involved() && step_ == Step::none) {
            regs_.breach("STOP asked with no transfer of this end's");
        }
        if ((asked & requests) != 0u) {
            serve();
        }
    }

    /// PE seen low: the lines released, the state machines and the flags at
    /// their reset, BUSY and the configuration kept (27.6.6, 27.6.7).
    void cut() {
        cut_at_ = SimBus::never;
        regs_.put(Cr1::reg, cr1() & ~with_pe);
        regs_.put(Sr1::reg, 0u);
        regs_.put(Sr2::reg, regs_.get(Sr2::reg) & Sr2::busy);
        dr_full_ = wedged_ = false;
        machines_off();
        smba_out();
    }
    void machines_off() {
        running_ = false;
        phase_ = Phase::none;
        wait_ = Wait::none;
        plan_ = Plan::bit;
        step_ = Step::none;
        master_ = target_ = sends_ = low_done_ = false;
        bit_ = 0;
        ten_matched_ = half_ = late_ = refuse_next_ = last_refused_ = false;
        ack_latch_ = pec_latch_ = acked_last_ = false;
        checksum_ = 0;
        scl_low_ = sda_low_ = false;
        put_at_ = timer_ = setup_ = move_at_ = SimBus::never;
        free_at_ = 0;
        outputs();
    }
    /// The inputs taken from the wires as they stand: a line low is BUSY.
    void resync() {
        in_scl_.settle(scl.seen);
        in_sda_.settle(sda.seen);
        low_since_ = SimBus::now();
        watch();
    }
    /// 27.6.7: "set by hardware on detection of SDA or SCL low".
    void watch() {
        if (gate_ && !on(Cr1::swrst) && (!in_scl_.level || !in_sda_.level)) {
            tell(Sr2::busy, true);
        }
    }

    /// START, STOP or PEC asked for: at once where the wire stands waiting for
    /// software, otherwise when the byte under way is over.
    void serve() {
        if (!running_) {
            return;
        }
        if (!master_) {
            if (on(Cr1::start) && !state(Sr2::busy) && step_ == Step::none && !choices.start_deaf) {
                step_ = Step::wait_free;
                timer_ = std::max(SimBus::now() + tick_, free_at_);
            }
            if (on(Cr1::stop) && target_ && (wait_ == Wait::byte || wait_ == Wait::full)) {
                leave();
            }
            return;
        }
        if (wait_ != Wait::sb && wait_ != Wait::header && wait_ != Wait::byte && wait_ != Wait::ended) {
            return;
        }
        if (on(Cr1::stop)) {
            turn(Plan::stop);
        } else if (on(Cr1::start)) {
            turn(Plan::restart);
        } else if (on(Cr1::pec) && wait_ == Wait::byte) {
            next_byte();
        }
    }

    void read_sr2() {
        if (!sr1_read_) {
            return;
        }
        if (flag(Sr1::stopf) && (seen_ & Sr1::addr) == 0u) {
            regs_.breach("SR2 read with STOPF set and no ADDR seen");
        }
        sr1_read_ = false;
        if (!flag(Sr1::addr)) {
            return;
        }
        set(Sr1::addr, false);
        if (wait_ == Wait::addr) {
            wait_ = Wait::none;
        }
        master_ ? address_served() : target_begins();
    }

    void read_dr() {
        if (wait_ == Wait::full && flag(Sr1::btf)) {
            set(Sr1::btf, false);
            if (choices.moves_late) {
                set(Sr1::rxne, false);
                move_at_ = SimBus::now() + moving * tick_;
            } else {
                moved();
            }
            return;
        }
        if (!flag(Sr1::rxne)) {
            ++counts_.empty_reads;
        }
        set(Sr1::rxne, false);
    }

    void write_dr(uint8_t value) {
        if (flag(Sr1::sb)) {
            if ((seen_ & Sr1::sb) == 0u) {
                regs_.breach("DR written with SB set and SR1 not read");
                return;
            }
            set(Sr1::sb, false);
            set(Sr1::rxne, false);
            if (wait_ == Wait::sb) {
                wait_ = Wait::none;
                phase_ = Phase::address;
                send_address(value);
            }
            return;
        }
        if (flag(Sr1::add10)) {
            if ((seen_ & Sr1::add10) != 0u) {
                set(Sr1::add10, false);
                if (wait_ == Wait::header) {
                    wait_ = Wait::none;
                    phase_ = Phase::second;
                    send_address(value);
                }
            }
            return;
        }
        if (!enabled()) {
            return;
        }
        if (!transmits()) {
            if (involved()) {
                regs_.breach("DR written in a reception");
                set(Sr1::rxne, false);
                return;
            }
            // Outside a read tenure: the next one of this target hangs.
            dr_full_ = wedged_ = true;
            regs_.put(Dr::reg, value);
            set(Sr1::txe, false);
            return;
        }
        if (!flag(Sr1::txe)) {
            regs_.breach("DR written with TXE clear");
        }
        regs_.put(Dr::reg, value);
        if (wait_ == Wait::byte) {
            // Both registers empty: straight into the shifter.
            set(Sr1::btf, false);
            wait_ = Wait::none;
            out_ = value;
            add_checksum(out_);
            empties();
            put_bit();
            return;
        }
        if (late_) {
            late_ = false;   // in time for its first bit after all
            out_ = value;
            put_bit();
            return;
        }
        set(Sr1::btf, false);
        set(Sr1::txe, false);
        dr_full_ = true;
    }
    void send_address(uint8_t value) {
        out_ = value;
        sends_ = true;
        bit_ = 0;
        put_bit();
    }

    /// DR's byte on its way into the shifter: TXE up, at once or behind it.
    void empties() {
        if (choices.moves_late) {
            set(Sr1::txe, false);
            move_at_ = SimBus::now() + moving * tick_;
        } else {
            set(Sr1::txe, true);
        }
    }
    /// The move between DR and the shifter is over.
    void moved() {
        if (wait_ == Wait::full) {
            wait_ = Wait::none;
            store(shift_);
            byte_over();
        } else if (transmits() && !dr_full_) {
            set(Sr1::txe, true);
        }
    }

    // ---- the pads ---------------------------------------------------------------

    void outputs() {
        const bool drives = gate_ && running_;
        SimPads::update(scl, drives, !(drives && scl_low_));
        SimPads::update(sda, drives, !(drives && sda_low_));
    }
    void smba_out() {
        const bool device = gate_ && running_ && on(Cr1::alert) && on(Cr1::smbus) && !on(Cr1::smbtype);
        SimPads::update(smba, device, !device);
    }
    void alert_moved() {
        if (enabled() && on(Cr1::smbus) && on(Cr1::smbtype) && !smba.seen) {
            set(Sr1::smbalert, true);
        }
    }
    /// BUSY follows the lines with PE clear too (27.6.7).
    void wire_moved() {
        if (!gate_ || on(Cr1::swrst)) {
            in_scl_.settle(scl.seen);
            in_sda_.settle(sda.seen);
            return;
        }
        if (scl.seen != in_scl_.raw) {
            in_scl_.wire(scl.seen, filter());
        }
        if (sda.seen != in_sda_.raw) {
            in_sda_.wire(sda.seen, filter());
        }
    }
    void input(SimI2cInput& in, bool clock) {
        const uint64_t now = SimBus::now();
        if (!in.coming.empty() && in.coming.front().at <= now) {
            const bool level = in.coming.front().level;
            in.coming.pop_front();
            in.level = level;
            if (clock) {
                if (!level) {
                    low_since_ = now;
                }
                level ? scl_rose() : scl_fell();
            } else if (in_scl_.level) {
                level ? stop_seen() : start_seen();
            }
            watch();
            return;
        }
        in.settles = SimBus::never;
        in.filtered = in.raw;
        in.coming.push_back({(now / tick_ + 2u) * tick_ + (now % tick_ != 0u ? tick_ : 0u), in.filtered});
    }

    // ---- the controller's clock ---------------------------------------------------

    void clock_step() {
        const uint64_t now = SimBus::now();
        switch (step_) {
            case Step::wait_free:
                if (!in_scl_.level || !in_sda_.level) {
                    step_ = Step::none;   // BUSY by now: the START waits for a STOP
                    return;
                }
                master_ = true;
                start_condition();
                break;
            case Step::start_hold:
                fall();
                break;
            case Step::low:
                low_done_ = true;
                let_scl_go();
                break;
            case Step::released:
                // The end of TRISE: the high counter goes on, or stops until
                // SCL is seen high (27.3.3).
                if (in_scl_.level) {
                    step_ = Step::high;
                    timer_ = std::max(now + 1u, let_go_at_ + high_time());
                } else {
                    step_ = Step::rising;
                }
                break;
            case Step::high:
                if (plan_ == Plan::bit) {
                    fall();
                } else if (plan_ == Plan::stop) {
                    step_ = Step::ending;
                    sda_low_ = false;
                    outputs();
                } else if (!in_sda_.level) {
                    arbitration_lost();
                } else {
                    start_condition();
                }
                break;
            default:
                break;
        }
    }
    void start_condition() {
        ++counts_.starts;
        plan_ = Plan::bit;
        sda_low_ = true;
        step_ = Step::start_hold;
        timer_ = SimBus::now() + high_time();
        outputs();
    }
    /// The falling edge this controller makes, from which the low phase counts.
    void fall() {
        scl_low_ = true;
        low_from_ = SimBus::now();
        step_ = Step::falling;
        outputs();
    }

    /// SCL released, when nothing holds it any more.
    void let_scl_go() {
        if (!scl_low_ || wait_ != Wait::none || put_at_ != SimBus::never || setup_ != SimBus::never ||
            (master_ && (!low_done_ || step_ != Step::low))) {
            return;
        }
        scl_low_ = false;
        if (master_) {
            step_ = Step::released;
            let_go_at_ = SimBus::now();
            timer_ = let_go_at_ + rise_time();
        }
        outputs();
    }

    /// The controller's next move is a STOP or a repeated START.
    void turn(Plan plan) {
        wait_ = Wait::none;
        plan_ = plan;
        sends_ = false;
        put(plan == Plan::restart);
    }

    /// SDA to `level` after the hold time.
    void put(bool level) {
        put_level_ = level;
        put_at_ = SimBus::now() + hold_time();
        if (stretches()) {
            scl_low_ = true;   // SCL stays down until the bit is set up
            outputs();
        }
    }
    void put_bit() { put(((out_ >> (7u - bit_)) & 1u) != 0u); }
    void release_sda() {
        if (sda_low_) {
            put(true);
        } else {
            let_scl_go();
        }
    }
    void hold(Wait why) {
        wait_ = why;
        held_since_ = SimBus::now();
        scl_low_ = true;
        outputs();
    }

    // ---- the edges ------------------------------------------------------------------

    void scl_rose() {
        const bool data = in_sda_.level;
        if (master_ && step_ == Step::rising) {
            step_ = Step::high;
            const uint64_t spent = rise_time();
            timer_ = SimBus::now() + (high_time() > spent ? high_time() - spent : 1u);
        }
        if ((master_ && plan_ != Plan::bit) || phase_ == Phase::none) {
            return;
        }
        if (late_) {   // NOSTRETCH, and the byte not in DR by its first clock
            late_ = false;
            set(Sr1::ovr, true);
        }
        if (bit_ < 8u) {
            in_ = static_cast<uint8_t>((in_ << 1) | (data ? 1u : 0u));
            const bool mine = ((out_ >> (7u - bit_)) & 1u) != 0u;
            ++bit_;
            if (sends_ && mine && !data) {
                arbitration_lost();
            }
        } else if (bit_ == 8u) {
            bit_ = 9;
            acked_ = !data;
            if (!sends_ && involved() && phase_ == Phase::data && !gives_ack_ && !data) {
                arbitration_lost();
            }
        }
    }

    void scl_fell() {
        if (master_) {
            // Another's falling edge is this controller's too: the clocks agree.
            const uint64_t from = step_ == Step::falling ? low_from_ : SimBus::now();
            step_ = Step::low;
            low_done_ = false;
            scl_low_ = true;
            timer_ = std::max(SimBus::now() + 1u, from + low_time());
            outputs();
            if (choices.stray_bus_error && phase_ == Phase::data) {
                choices.stray_bus_error = false;
                set(Sr1::berr, true);
            }
        }
        if (phase_ == Phase::none) {
            return;
        }
        if (bit_ == 0u) {
            if (master_) {
                start_sent();
            } else {
                release_sda();
            }
        } else if (bit_ < 8u) {
            if (sends_) {
                put_bit();
            }
        } else if (bit_ == 8u) {
            eighth();
        } else {
            bit_ = 0;
            ninth();
        }
    }
    /// EV5: the START is on the wire and SCL is low.
    void start_sent() {
        done(Cr1::start);
        done(Cr1::pec);
        tell(Sr2::msl, true);
        set(Sr1::sb, true);
        hold(Wait::sb);
        serve();
    }

    void start_seen() {
        const bool mine = master_ && step_ == Step::start_hold;
        if (master_ && !mine) {
            set(Sr1::berr, true);   // the transfer goes on (27.3.4)
            return;
        }
        if (target_ && bit_ > 1u) {
            set(Sr1::berr, true);
        }
        if (!state(Sr2::busy)) {
            checksum_ = 0;
            tell_checksum();
            ten_matched_ = false;
        }
        if (step_ == Step::wait_free) {
            step_ = Step::none;   // another controller was first: START waits for the bus
            timer_ = SimBus::never;
        }
        condition(mine);
        target_ = sends_ = late_ = last_refused_ = refuse_next_ = false;
        wait_ = Wait::none;
        bit_ = 0;
        in_ = 0;
        phase_ = enabled() ? Phase::address : Phase::none;
        if (!master_) {
            sda_low_ = scl_low_ = false;
            put_at_ = setup_ = SimBus::never;
            outputs();
        }
    }
    /// What a START and a STOP on the wire clear by themselves.
    void condition(bool mine) {
        if (transmits() && (mine || !choices.empty_stands)) {
            set(Sr1::txe, false);
            dr_full_ = false;
        }
        if (transmits()) {
            set(Sr1::btf, false);
            move_at_ = SimBus::never;
        }
        regs_.put(Sr2::reg, regs_.get(Sr2::reg) & ~tenure_facts);
    }

    void stop_seen() {
        const bool mine = master_ && step_ == Step::ending;
        if (involved() && !mine && bit_ > 1u) {
            set(Sr1::berr, true);
        }
        tell(Sr2::busy, false);
        if (master_ && !mine) {
            return;
        }
        free_at_ = SimBus::now() + low_time();
        if (mine) {
            ++counts_.stops;
            if (!choices.header_stands) {
                set(Sr1::add10, false);
            }
        }
        if (target_ && (acked_last_ || choices.stop_after_refusal)) {
            set(Sr1::stopf, true);
        }
        condition(mine);
        tell(Sr2::msl, false);
        done(Cr1::stop);
        done(Cr1::pec);
        master_ = target_ = sends_ = late_ = last_refused_ = refuse_next_ = false;
        phase_ = Phase::none;
        step_ = Step::none;
        plan_ = Plan::bit;
        wait_ = Wait::none;
        scl_low_ = sda_low_ = false;
        put_at_ = timer_ = setup_ = SimBus::never;
        outputs();
        serve();
    }

    /// Back to target mode and off the lines, deaf to the rest of this
    /// transfer (27.3.4). A START that stands goes on standing: it falls when
    /// it is sent or with PE (27.6.1).
    void arbitration_lost() {
        if (master_) {
            set(Sr1::arlo, true);
        }
        condition(master_);
        tell(Sr2::msl, false);
        master_ = target_ = sends_ = false;
        step_ = Step::none;
        plan_ = Plan::bit;
        phase_ = Phase::none;
        wait_ = Wait::none;
        scl_low_ = sda_low_ = false;
        put_at_ = timer_ = setup_ = move_at_ = SimBus::never;
        outputs();
    }

    // ---- the bytes -------------------------------------------------------------------

    /// SCL low after the eighth bit: the receiver's turn on SDA.
    void eighth() {
        if (sends_) {
            put(true);
            return;
        }
        if (phase_ != Phase::data) {
            const bool match = phase_ == Phase::address ? first_byte_mine() : second_byte_mine();
            matches_ = match && (on(Cr1::ack) || choices.deaf_matches);
            gives_ack_ = match && on(Cr1::ack);
            if (gives_ack_) {
                put(false);
            }
            return;
        }
        if (!involved()) {
            return;
        }
        // POS: ACK and PEC speak of the byte after the one they were set in.
        bool ack = on(Cr1::pos) ? ack_latch_ : on(Cr1::ack);
        checks_ = on(Cr1::pec) && (!on(Cr1::pos) || pec_latch_);
        if (refuse_next_) {   // LAST, after EOT_1
            refuse_next_ = false;
            last_refused_ = true;
            ack = false;
        }
        if (checks_) {
            if (in_ != checksum_) {
                set(Sr1::pecerr, true);
                ack = false;
            }
            ack = ack && !master_;
            done(Cr1::pec);
        }
        add_checksum(in_);
        gives_ack_ = ack;
        put(!ack);
    }

    /// SCL low after the ninth: what comes next.
    void ninth() {
        ack_latch_ = on(Cr1::ack);
        pec_latch_ = on(Cr1::pec);
        acked_last_ = sends_ ? acked_ : gives_ack_;
        switch (phase_) {
            case Phase::address:
            case Phase::second: master_ ? address_sent() : address_heard(); break;
            case Phase::data: data_done(); break;
            default: break;
        }
    }

    void data_done() {
        if (!involved()) {
            phase_ = Phase::none;
            return;
        }
        if (sends_) {
            ++counts_.sent;
            if (!acked_) {
                set(Sr1::af, true);
                if (master_) {
                    hold(Wait::ended);
                    serve();
                } else {
                    leave();
                }
                return;
            }
            if (master_ && (on(Cr1::stop) || on(Cr1::start))) {
                if (!dr_full_) {
                    set(Sr1::btf, true);   // up until the condition is out
                }
                turn(on(Cr1::stop) ? Plan::stop : Plan::restart);
            } else if (!master_ && on(Cr1::stop)) {
                leave();
            } else {
                next_byte();
            }
            return;
        }
        ++counts_.received;
        if (!flag(Sr1::rxne)) {
            store(in_);
            byte_over();
        } else if (stretches()) {
            shift_ = in_;
            set(Sr1::btf, true);
            hold(Wait::full);
        } else {
            set(Sr1::ovr, true);   // the byte just received is lost
            byte_over();
        }
    }
    void store(uint8_t byte) {
        regs_.put(Dr::reg, byte);
        set(Sr1::rxne, true);
    }
    /// A byte received and stored: the wire goes on, or turns.
    void byte_over() {
        if (master_ && (on(Cr1::stop) || on(Cr1::start))) {
            turn(on(Cr1::stop) ? Plan::stop : Plan::restart);
        } else if (master_ && last_refused_) {
            hold(Wait::ended);
        } else if (!master_ && on(Cr1::stop)) {
            leave();
        } else {
            release_sda();
        }
    }
    /// A target whose part in the transfer is over: it waits for the STOP.
    void leave() {
        sends_ = false;
        phase_ = Phase::none;
        wait_ = Wait::none;
        sda_low_ = false;
        outputs();
        let_scl_go();
    }

    /// The sender's next byte into the shifter, or SCL held for it.
    void next_byte() {
        if (dr_full_) {
            dr_full_ = false;
            out_ = static_cast<uint8_t>(regs_.get(Dr::reg));
            add_checksum(out_);
            if (!on(Cr1::pec)) {
                empties();
            }
        } else if (on(Cr1::pec)) {
            wait_ = Wait::none;
            set(Sr1::btf, false);
            out_ = checksum_;
            add_checksum(out_);
            done(Cr1::pec);
            empties();
        } else if (stretches()) {
            set(Sr1::txe, true);
            set(Sr1::btf, true);
            hold(Wait::byte);
            return;
        } else {
            late_ = true;   // the same byte again, unless DR is written by its first clock
            out_ = static_cast<uint8_t>(regs_.get(Dr::reg));
        }
        put_bit();
    }

    void add_checksum(uint8_t byte) {
        if (!on(Cr1::enpec)) {
            return;
        }
        checksum_ ^= byte;
        for (int i = 0; i < 8; ++i) {
            checksum_ = static_cast<uint8_t>((checksum_ << 1) ^ ((checksum_ & 0x80u) != 0u ? 0x07u : 0u));
        }
        tell_checksum();
    }
    void tell_checksum() { regs_.set(Sr2::reg, Sr2::pec, checksum_); }

    // ---- the controller's address phase -----------------------------------------------

    /// 1111 0xx0, a 10-bit address's first byte (27.3.3); its read form is an
    /// address like any other.
    static constexpr bool is_header(uint8_t byte) { return (byte & 0xF9u) == 0xF0u; }

    void address_sent() {
        add_checksum(out_);
        if (!acked_) {
            set(Sr1::af, true);
            hold(Wait::ended);
        } else if (phase_ == Phase::address && is_header(out_)) {
            set(Sr1::add10, true);
            hold(Wait::header);
        } else {
            const bool reads = phase_ == Phase::address && (out_ & 1u) != 0u;
            tell(Sr2::tra, !reads);
            sends_ = !reads;
            phase_ = Phase::data;
            set(Sr1::addr, true);
            hold(Wait::addr);
        }
        serve();
    }
    /// EV6 served: EV8_1 for a sender, the first byte for a receiver.
    void address_served() {
        if (on(Cr1::stop) || on(Cr1::start)) {
            turn(on(Cr1::stop) ? Plan::stop : Plan::restart);
        } else if (sends_) {
            dr_full_ = false;
            move_at_ = SimBus::now() + (choices.moves_late ? moving : 1u) * tick_;
            hold(Wait::byte);
        } else {
            release_sda();
        }
    }

    // ---- the target's -------------------------------------------------------------------

    /// OAR1 has no enable: a block that never wrote it holds address 0.
    bool first_byte_mine() {
        const uint8_t seven = in_ >> 1;
        const bool reads = (in_ & 1u) != 0u;
        const uint32_t oar1 = regs_.get(Oar1::reg);
        const uint32_t oar2 = regs_.get(Oar2::reg);
        facts_ = 0;
        half_ = false;
        if ((oar1 & Oar1::addmode) == 0u) {
            if (seven == ((Oar1::add.in(oar1) >> 1) & 0x7Fu)) {
                return true;
            }
        } else if ((in_ & 0xFEu) == (0xF0u | ((Oar1::add.in(oar1) >> 7) & 0x6u))) {
            half_ = !reads;
            return !reads || ten_matched_;   // the read form follows a match only
        }
        if ((oar2 & Oar2::endual) != 0u && seven == Oar2::add2.in(oar2)) {
            facts_ = Sr2::dualf;
            return true;
        }
        if (on(Cr1::engc) && in_ == 0u) {
            facts_ = Sr2::gencall;
            return true;
        }
        if (!on(Cr1::smbus)) {
            return false;
        }
        if (on(Cr1::enarp) && seven == (on(Cr1::smbtype) ? 0x08u : 0x61u)) {
            facts_ = on(Cr1::smbtype) ? uint32_t{Sr2::smbhost} : uint32_t{Sr2::smbdefault};
            return true;
        }
        if (on(Cr1::alert) && !on(Cr1::smbtype) && seven == 0x0Cu) {
            set(Sr1::smbalert, true);
            return true;
        }
        return false;
    }
    bool second_byte_mine() const { return in_ == static_cast<uint8_t>(regs_.get(Oar1::reg, Oar1::add) & 0xFFu); }

    void address_heard() {
        if (!matches_) {
            phase_ = Phase::none;
            return;
        }
        add_checksum(in_);
        if (phase_ == Phase::address && half_) {
            phase_ = Phase::second;
            release_sda();
            return;
        }
        const bool reads = phase_ == Phase::address && (in_ & 1u) != 0u;
        ten_matched_ = ten_matched_ || phase_ == Phase::second;
        phase_ = Phase::data;
        target_ = true;
        sends_ = reads;
        tell(Sr2::tra, reads);
        regs_.put(Sr2::reg, regs_.get(Sr2::reg) | facts_);
        set(Sr1::addr, true);
        if (stretches()) {
            hold(Wait::addr);
        } else if (sends_) {
            next_byte();
        } else {
            release_sda();
        }
    }
    /// EV1 served.
    void target_begins() {
        if (phase_ != Phase::data || !target_) {
            return;
        }
        if (!sends_) {
            release_sda();
            return;
        }
        if (!stretches()) {
            if (!dr_full_) {
                move_at_ = SimBus::now() + tick_;   // EV3_1, the bus not waiting for it
            }
            return;
        }
        if (wedged_) {
            hold(Wait::wedged);
        } else if (dr_full_) {
            next_byte();   // what an earlier read left inside
        } else {
            set(Sr1::txe, false);
            move_at_ = SimBus::now() + (choices.moves_late ? moving : 1u) * tick_;
            hold(Wait::byte);
        }
    }

    // ---- the SMBus time-outs (27.6.6, TIMEOUT) ------------------------------------------

    uint64_t milliseconds(uint32_t ms) const { return uint64_t{ms} * 1000u * std::max(1u, freq()) * tick_; }
    uint64_t timeout_at() const {
        if (!running_ || !on(Cr1::smbus) || in_scl_.level) {
            return SimBus::never;
        }
        const uint64_t low = low_since_ + milliseconds(25);
        return master_ && wait_ != Wait::none ? std::min(low, held_since_ + milliseconds(10)) : low;
    }
    void timed_out() {
        set(Sr1::timeout, true);
        low_since_ = held_since_ = SimBus::now();
        if (master_) {
            regs_.set(Cr1::reg, Cr1::stop, 1u);
            if (plan_ == Plan::bit && wait_ != Wait::none) {
                turn(Plan::stop);
            }
        } else if (target_) {
            put_at_ = setup_ = SimBus::never;
            target_ = false;
            leave();
        }
    }

    SimRegisters regs_;
    uint32_t analog_;
    uint32_t tick_ = 1;
    bool has_filter_ = true;
    bool gate_ = false;
    bool running_ = false;              ///< PE, as the state machines see it
    uint64_t cut_at_ = SimBus::never;   ///< PE written 0 and not seen yet
    uint8_t low_accesses_ = 0;

    // The sequences: what the last read of SR1 gave, and that SR2 is armed.
    uint32_t seen_ = 0;
    bool sr1_read_ = false;

    SimI2cInput in_scl_{};
    SimI2cInput in_sda_{};
    bool scl_low_ = false;    ///< this end pulls SCL
    bool sda_low_ = false;    ///< and SDA

    // The frame, one engine for both roles.
    Phase phase_ = Phase::none;
    Wait wait_ = Wait::none;
    uint8_t bit_ = 0;         ///< rises seen in this byte, 0 to 9
    uint8_t in_ = 0;
    uint8_t out_ = 0;
    uint8_t shift_ = 0;       ///< a byte received and not yet in DR
    bool dr_full_ = false;    ///< a byte to transmit sits in DR
    bool sends_ = false;
    bool acked_ = false;      ///< the ninth bit as read
    bool gives_ack_ = false;  ///< and as given
    bool ack_latch_ = false;  ///< ACK and PEC as the last byte left them (POS)
    bool pec_latch_ = false;
    bool checks_ = false;
    bool refuse_next_ = false;    ///< LAST, and EOT_1 come
    bool last_refused_ = false;   ///< the byte LAST has refused
    uint8_t checksum_ = 0;
    bool put_level_ = true;
    uint64_t put_at_ = SimBus::never;
    uint64_t setup_ = SimBus::never;
    uint64_t move_at_ = SimBus::never;

    // The controller's.
    bool master_ = false;
    bool low_done_ = false;
    Step step_ = Step::none;
    Plan plan_ = Plan::bit;
    uint64_t timer_ = SimBus::never;
    uint64_t low_from_ = 0;
    uint64_t let_go_at_ = 0;
    uint64_t free_at_ = 0;

    // The target's.
    bool target_ = false;       ///< addressed since the last START
    bool matches_ = false;
    bool half_ = false;         ///< a 10-bit header matched, its second byte to come
    bool ten_matched_ = false;
    bool acked_last_ = false;   ///< the last ninth bit was an acknowledge
    bool late_ = false;         ///< NOSTRETCH: the byte going out is not in DR yet
    bool wedged_ = false;
    uint32_t facts_ = 0;

    // The time-outs'.
    uint64_t low_since_ = 0;
    uint64_t held_since_ = 0;

    Counts counts_{};
};

/**
 * The simulated chip's table for the block (I2cV1Chip): three instances on a
 * bus clock `divider` times slower than the core, an event line and an error
 * line each, the noise filters there or not. Every signal is on alternate
 * function 4 of the pads route() names; the DMA requests are wired to the
 * cells of cell(), as a controller of version 2 has them.
 */
template <uint32_t divider = 4, bool with_filter = true>
struct SimI2cV1Chip : SimDmaV2Chip {
    using Regs = I2cV1Regs;
    using PinPull = SimPull;

    static constexpr uint8_t instances = 3;
    static constexpr bool has_filter = with_filter;

    template <uint8_t n>
    static SimI2cV1& model() {
        static_assert(n >= 1u && n <= instances);
        return models_[n - 1u];
    }
    template <uint8_t n>
    static constexpr bool present() {
        return n >= 1u && n <= instances;
    }
    template <uint8_t n>
    static Regs::Block<SimWord>& regs() {
        return model<n>().block;
    }
    template <uint8_t n>
    static constexpr uint8_t event_irq() {
        return n == 3u ? uint8_t{72} : static_cast<uint8_t>(29u + 2u * n);
    }
    template <uint8_t n>
    static constexpr uint8_t error_irq() {
        return static_cast<uint8_t>(event_irq<n>() + 1u);
    }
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
    static constexpr uint32_t bus_hz(uint32_t hz) { return hz / divider; }

    static constexpr bool pad_carries(uint8_t, I2cV1Signal, const SimPinSel& p) { return p.valid(); }

    // ---- the DMA: a request is a wire to one stream and channel ------------------

    struct Cell {
        uint8_t stream;
        uint8_t channel;
    };
    /// On controller 1, one cell a direction.
    static constexpr Cell cell(uint8_t n, bool transmit) {
        constexpr Cell tx[]{{6, 1}, {7, 7}, {4, 3}};
        constexpr Cell rx[]{{0, 1}, {2, 7}, {1, 1}};
        return transmit ? tx[n - 1u] : rx[n - 1u];
    }
    template <uint8_t>
    static constexpr uint8_t dma_rx_request() {
        return 0;
    }
    template <uint8_t>
    static constexpr uint8_t dma_tx_request() {
        return 0;
    }
    template <uint8_t n, typename Engine, bool transmit>
    static constexpr bool engine_carries() {
        constexpr Cell at = cell(n, transmit);
        return sizeof(typename Engine::element) == 1u && Engine::controller == 1u && Engine::stream == at.stream &&
               Engine::channel == at.channel;
    }
    template <typename Tx>
    static void engine_start(std::span<const uint8_t> run) {
        Tx::mark_busy();
        (void)Tx::start_claimed(run);
    }

    /// The machine at time zero, the three instances on its bus, its pads,
    /// its interrupt lines and its DMA.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimDmaV2Chip::reset(pace, dma);
        join<1>({'B', 6}, {'B', 7}, {'B', 5});
        join<2>({'B', 10}, {'B', 12}, {'B', 11});
        join<3>({'A', 8}, {'C', 9}, {'A', 9});
    }

private:
    template <uint8_t n>
    static void join(SimPadName scl, SimPadName sda, SimPadName smba) {
        SimI2cV1& m = model<n>();
        SimPads::route(scl, 4, m.scl);
        SimPads::route(sda, 4, m.sda);
        SimPads::route(smba, 4, m.smba);
        m.power_on(divider, with_filter);
        SimBus::attach(m, &m.block, sizeof m.block);
        SimBus::wire(event_irq<n>(), [](const void* self) { return static_cast<const SimI2cV1*>(self)->events(); }, &m);
        SimBus::wire(error_irq<n>(), [](const void* self) { return static_cast<const SimI2cV1*>(self)->errors(); }, &m);
        constexpr Cell tx = cell(n, true);
        constexpr Cell rx = cell(n, false);
        SimDmaV2Chip::model<1>().request(
            tx.stream, tx.channel, {[](const void* self) { return static_cast<const SimI2cV1*>(self)->dma_tx(); }, nullptr, &m});
        SimDmaV2Chip::model<1>().request(
            rx.stream, rx.channel,
            {[](const void* self) { return static_cast<const SimI2cV1*>(self)->dma_rx(); },
             [](void* self) {
                 static_cast<SimI2cV1*>(self)->dma_took(SimDmaV2Chip::model<1>().left(cell(n, false).stream));
             },
             &m});
    }

    static inline std::array<SimI2cV1, instances> models_{{{"I2C1", 5}, {"I2C2", 13}, {"I2C3", 9}}};
};

static_assert(I2cV1Chip<SimI2cV1Chip<>> && I2cV1Chip<SimI2cV1Chip<1, false>>);

} // namespace brio
