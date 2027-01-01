/*
 * sim_i2c_v2.hpp
 *
 * ST's I2C, versions 2 and 3, made of RAM: the peripheral that
 * brio/st/i2c_v2.hpp drives, clocking real bytes bit by bit over the
 * simulated pads (brio/host/sim_pads.hpp), so that two instances on two
 * wires talk to each other on a PC as two do on a bench. Beside it SimI2c,
 * the chip's table that puts the driver on three such instances.
 *
 *     using Clock = brio::SimClock<64'000'000>;
 *     using Chip = brio::SimI2c<brio::I2cV2Regs>;        // or I2cV3Regs
 *     using Host = brio::I2cV2Host<Chip, 1, host_pins>;
 *     Chip::reset({.access = 2});                        // the machine at time zero
 *     brio::SimPads::join({'B', 6}, {'B', 10});          // SCL, and so on
 *
 * The model is written from the manual (RM0444 Rev 6 chapter 32, whose text
 * is RM0440's chapter 39, RM0390's chapter 23 and, with the three bits of
 * version 3, RM0481's chapter 53) over the register description the driver
 * uses. It is meant to be no kinder than the silicon.
 *
 * THE WIRES. Both lines are open drain and need a pull-up: an instance only
 * ever pulls a line low or lets it go, and an instance whose pad is not open
 * drain fights the others (a breach). What an instance sees of a line comes
 * through its filters - the analog one, a fixed delay, and DNF kernel
 * clocks - which drop a pulse shorter than themselves, and then two kernel
 * clocks of synchronization, on the kernel clock's grid.
 *
 * TIME. The kernel clock is the core's, or a fourth of it (SimI2cClock). A
 * controller holds SCL low for SCLL + 1 prescaled clocks from the moment it
 * SEES it low and high for SCLH + 1 from the moment it sees it high
 * (32.4.9), so the period carries both synchronizations, and two controllers
 * agree on a clock. A bit is put on SDA SDADEL prescaled clocks and one
 * kernel clock after SCL is seen low, and SCL is let go SCLDEL + 1 later at
 * the earliest (32.4.5).
 *
 * WHAT AN STM32H562 WAS MEASURED TO DO where the manual says nothing or can be
 * read two ways, and this does too:
 *  - a block just enabled counts tBUF, SCLL + 1 prescaled clocks, before its
 *    first START; BUSY rises as the START is launched, SDA falls SDADEL later,
 *    and the START's hold is counted from that fall as the block sees it;
 *  - an own address is told at its last bit: ADDR up and SCL held before the
 *    ninth, the acknowledge given once ADDR is cleared, or by a TIMEOUT that
 *    lets SCL go;
 *  - PECR does not take in the checksum's own byte, sent or received;
 *  - a DMA request stands from its flag until a channel's beat answers it: its
 *    enable going down does not take it back, nor does PE, nor the core's store
 *    in TXDR. The RCC's reset does, and for a receive request RXDR read with
 *    RXDMAEN already down; on an STM32G0B1 PE does too, for a receive request;
 *  - version 3's FMP keeps its value while PE is set;
 *  - a START that meets SCL held low makes version 3 take the bus: BUSY, and
 *    both lines low until PE is cleared. Version 2 here leaves the bus free and
 *    START standing, 32.4.9's caution read by itself: no chip was asked.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access with the clock gate
 * closed; TXDR written with TXE clear (32.9.11); PE set again less than
 * three bus clocks after it was cleared (32.4.6); PECEN changed with PE set
 * (32.4.12); SBC with NOSTRETCH (32.4.8); WUPEN with a digital filter
 * (32.9.1); a START with NOSTRETCH, or with PE clear; TXIS written without
 * NOSTRETCH (32.9.7); a bit of the SMBus half or WUPEN written in an instance
 * without it.
 *
 * WHAT IT CHOOSES where the manual is silent, each time against the driver:
 * TXIS is a latch that only a store in TXDR and PE clear; a STOP asked of a
 * controller receiver whose byte counter has not run out leaves both lines
 * low (measured on an STM32H5); a NBYTES changed in the middle of a transfer
 * counts from the byte under way, or from the next once the acknowledge of
 * that one has begun.
 *
 * WHAT IT DOES NOT DO: Stop mode and its wake; the silicon's errata, but for
 * the bus error with no cause (`stray_bus_error`) and the START a write of
 * ADDRCF leaves standing (`start_stands`). How slowly a line rises is the
 * wires' affair (SimPads::slow()): this model sees the level the pads give it.
 *
 * The static state of SimI2c is one machine; reset() first in every test.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dma.hpp"
#include "host/sim_i2c_input.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/i2c_v2.hpp"
#include "st/regs/i2c_v2.hpp"
#include "st/regs/i2c_v3.hpp"
#include "util/clock.hpp"

namespace brio {

template <typename R>
class SimI2cV2 {
public:
    using Regs = R;
    using Cr1 = typename R::Cr1;
    using Cr2 = typename R::Cr2;
    using Oar1 = typename R::Oar1;
    using Oar2 = typename R::Oar2;
    using Timingr = typename R::Timingr;
    using Timeoutr = typename R::Timeoutr;
    using Isr = typename R::Isr;
    using Icr = typename R::Icr;
    using Pecr = typename R::Pecr;
    using Rxdr = typename R::Rxdr;
    using Txdr = typename R::Txdr;

    /// `analog` is the analog filter's delay in cycles of the core.
    SimI2cV2(const char* name, bool with_smbus, bool with_wake, uint32_t analog)
        : has_smbus(with_smbus), has_wake(with_wake), regs_(R::block, name), analog_(analog) {
        scl.name = "SCL";
        sda.name = "SDA";
        smba.name = "SMBA";
        scl.self = sda.self = smba.self = this;
        scl.moved = [](void* self) { static_cast<SimI2cV2*>(self)->wire_moved(); };
        sda.moved = scl.moved;
        smba.moved = [](void* self) { static_cast<SimI2cV2*>(self)->alert_moved(); };
    }
    SimI2cV2(const SimI2cV2&) = delete;
    SimI2cV2& operator=(const SimI2cV2&) = delete;

    const bool has_smbus;
    const bool has_wake;

    /// The registers as the driver sees them.
    typename R::template Block<SimWord> block{};
    /// The pads' ends.
    SimSignal scl, sda, smba;

    /// ES0548 2.10.2, ES0298 2.12.3: BERR rises in a controller's transfer
    /// with nothing wrong on the wire, once.
    bool stray_bus_error = false;
    /// ADDRCF does not take a START that waits, as measured on an STM32G0B1.
    bool start_stands = false;
    /// A START that meets SCL held low takes the bus and both lines with it,
    /// as measured on an STM32H562. Not measured under version 2, which leaves
    /// the bus free here.
    static constexpr bool seizes = StI2cAutoClears<R>;
    /// PE leaves a receive request standing, as measured on an STM32H562; on an
    /// STM32G0B1 it goes, where RXDMAEN went down first.
    static constexpr bool keeps_receive_request = StI2cAutoClears<R>;

    // ---- what a test may ask -------------------------------------------------

    struct Counts {
        uint32_t starts = 0;        ///< START conditions this end made
        uint32_t stops = 0;         ///< STOP conditions this end made
        uint32_t sent = 0;          ///< data bytes this end put on the wire
        uint32_t received = 0;      ///< data bytes this end copied into RXDR
        uint32_t empty_reads = 0;   ///< reads of RXDR with RXNE clear
    };
    const Counts& counts() const { return counts_; }
    bool controls() const { return master_; }

    // ---- the RCC's side --------------------------------------------------------

    void bus_clock(bool on) { gate_ = on; }
    bool bus_clock() const { return gate_; }
    /// Core cycles in one cycle of the kernel clock.
    void kernel_tick(uint32_t cycles) { tick_ = cycles; }
    void power_on() {
        gate_ = false;
        tick_ = 1;
        stray_bus_error = start_stands = false;
        reset();
        counts_ = {};
        disabled_at_ = low_since_ = quiet_since_ = quiet_a_ = held_since_ = 0;
        was_disabled_ = false;
    }
    void reset() {
        regs_.reset();
        was_disabled_ = false;
        stop_machines();
        tx_asks_ = rx_asks_ = false;
        smba_out();
    }

    // ---- the lines out ----------------------------------------------------------

    /// The two interrupt outputs (32.6).
    bool events() const {
        const uint32_t en = cr1();
        const uint32_t f = isr();
        return ((en & Cr1::txie) != 0u && (f & Isr::txis) != 0u) || ((en & Cr1::rxie) != 0u && (f & Isr::rxne) != 0u) ||
               ((en & Cr1::addrie) != 0u && (f & Isr::addr) != 0u) ||
               ((en & Cr1::nackie) != 0u && (f & Isr::nackf) != 0u) ||
               ((en & Cr1::stopie) != 0u && (f & Isr::stopf) != 0u) ||
               ((en & Cr1::tcie) != 0u && (f & (Isr::tc | Isr::tcr)) != 0u);
    }
    bool errors() const {
        return (cr1() & Cr1::errie) != 0u &&
               (isr() & (Isr::berr | Isr::arlo | Isr::ovr | Isr::pecerr | Isr::timeout | Isr::alert)) != 0u;
    }
    /// The two DMA requests, each standing from its flag until it is answered.
    bool dma_tx() const { return gate_ && tx_asks_; }
    bool dma_rx() const { return gate_ && rx_asks_; }

    // ---- the bus's side -----------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (!gate_) {
            regs_.breach("read with its clock gate closed");
            return 0u;
        }
        const uint32_t value = regs_.software_read(offset);
        if (offset == Rxdr::reg.offset) {
            if (!flag(Isr::rxne)) {
                ++counts_.empty_reads;
            }
            set(Isr::rxne, false);
            if (by_dma() || !on(Cr1::rxdmaen)) {
                rx_asks_ = false;
            }
            if (wait_ == Wait::rxdr) {
                wait_ = Wait::none;
                byte_in();
                ask_dma();
            }
        }
        return value;
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("written with its clock gate closed");
            return;
        }
        if (offset == Cr1::reg.offset) {
            write_cr1(value, bytes);
        } else if (offset == Cr2::reg.offset) {
            write_cr2(value, bytes);
        } else if (offset == Isr::reg.offset) {
            write_isr(value);
        } else if (offset == Icr::reg.offset) {
            write_icr(value);
        } else if (offset == Txdr::reg.offset) {
            // A DMA's byte reaches the register as a word (RM0444 10.4.6).
            write_txdr(value & 0xFFu, 4u);
        } else if (offset == Timeoutr::reg.offset) {
            if (!has_smbus && value != 0u) {
                regs_.breach("TIMEOUTR written in an instance without SMBus");
                value = 0u;
            }
            regs_.software_write(offset, value, bytes);
            quiet_since_ = SimBus::now();
        } else {
            regs_.software_write(offset, value, bytes);
        }
        ask_dma();
    }

    uint64_t next() const {
        return std::min({in_scl_.next(), in_sda_.next(), put_at_, timer_, setup_, timeout_a_at(), timeout_b_at()});
    }

    /// One event, the earliest; of two at one instant SCL's edge first.
    void run() {
        const uint64_t now = SimBus::now();
        if (in_scl_.next() <= now) {
            input(in_scl_, true);
        } else if (in_sda_.next() <= now) {
            input(in_sda_, false);
        } else if (put_at_ <= now) {
            put_at_ = SimBus::never;
            sda_low_ = !put_level_;
            // The setup delay before SCL may rise: a sender's, and an
            // acknowledge's.
            setup_ = now + (get(Timingr::scldel) + 1u) * prescaled();
            outputs();
        } else if (setup_ <= now) {
            setup_ = SimBus::never;
            let_scl_go();
        } else if (timer_ <= now) {
            timer_ = SimBus::never;
            clock_step();
        } else if (timeout_a_at() <= now || timeout_b_at() <= now) {
            timed_out();
        }
        ask_dma();
    }

private:
    /// Where a frame stands.
    enum class Phase : uint8_t { none, address, second, data };
    /// Why SCL is held low.
    enum class Wait : uint8_t { none, addr, txdr, rxdr, tcr, tc };
    /// What the controller does once SCL is up again.
    enum class Plan : uint8_t { bit, stop, restart };
    /// The controller's clock.
    enum class Step : uint8_t { none, wait_free, start_setup, start_hold, falling, low, rising, high, last_high, ending };

    // ---- the registers' words ---------------------------------------------------

    uint32_t cr1() const { return regs_.get(Cr1::reg); }
    uint32_t cr2() const { return regs_.get(Cr2::reg); }
    uint32_t isr() const { return regs_.get(Isr::reg); }
    uint32_t get(const Field& f) const { return regs_.get(Timingr::reg, f); }
    bool flag(const Field& f) const { return regs_.has(Isr::reg, f); }
    void set(const Field& f, bool on) { regs_.set(Isr::reg, f, on ? 1u : 0u); }
    bool asked(const Field& f) const { return regs_.has(Cr2::reg, f); }
    void done(const Field& f) { regs_.set(Cr2::reg, f, 0u); }
    bool on(const Field& f) const { return regs_.has(Cr1::reg, f); }
    bool enabled() const { return on(Cr1::pe); }
    bool stretches() const { return master_ || !on(Cr1::nostretch); }
    /// Whether this end counts its bytes (32.4.7).
    bool counts_bytes() const { return master_ || on(Cr1::sbc); }

    uint32_t prescaled() const { return (get(Timingr::presc) + 1u) * tick_; }
    uint32_t low_time() const { return (get(Timingr::scll) + 1u) * prescaled(); }
    uint32_t high_time() const { return (get(Timingr::sclh) + 1u) * prescaled(); }
    uint32_t filter() const {
        return (on(Cr1::anfoff) ? 0u : analog_) + regs_.get(Cr1::reg, Cr1::dnf) * tick_;
    }

    // ---- the DMA's requests (32.7) ------------------------------------------------

    /// A flag up with its enable raises its request, which then no longer
    /// follows either.
    void ask_dma() {
        tx_asks_ = tx_asks_ || (on(Cr1::txdmaen) && flag(Isr::txis));
        rx_asks_ = rx_asks_ || (on(Cr1::rxdmaen) && flag(Isr::rxne));
    }
    /// The access under way is a channel's beat, which answers a request.
    static bool by_dma() { return SimDma::serving() != SimDma::nobody; }

    // ---- software's writes ------------------------------------------------------

    void write_cr1(uint32_t value, uint8_t bytes) {
        const uint32_t before = cr1();
        const uint32_t missing = (has_smbus ? 0u : Cr1::smbhen | Cr1::smbden | Cr1::alerten | Cr1::pecen) |
                                 (has_wake ? 0u : uint32_t{Cr1::wupen});
        if ((value & missing) != 0u) {
            regs_.breach("CR1 written with a bit this instance has not");
            value &= ~missing;
        }
        const bool was = (before & Cr1::pe) != 0u;
        const bool is = (value & Cr1::pe) != 0u;
        if (was && ((before ^ value) & Cr1::pecen) != 0u) {
            regs_.breach("CR1.PECEN changed with PE set");
        }
        if ((value & Cr1::sbc) != 0u && (value & Cr1::nostretch) != 0u) {
            regs_.breach("CR1.SBC with NOSTRETCH");
        }
        if ((value & Cr1::wupen) != 0u && (value & Cr1::dnf) != 0u) {
            regs_.breach("CR1.WUPEN with a digital filter");
        }
        if (is && !was && was_disabled_ && SimBus::now() - disabled_at_ < 3u) {
            regs_.breach("PE set again before three bus clocks");
        }
        regs_.software_write(Cr1::reg.offset, value, bytes);
        if constexpr (StI2cOwnFmPlus<R>) {
            if (was) {   // the block takes no such write
                regs_.set(Cr1::reg, Cr1::fmp, Cr1::fmp.in(before));
            }
        }
        ask_dma();
        if (was && !is) {
            was_disabled_ = true;
            disabled_at_ = SimBus::now();
            stop_machines();
        } else if (is && !was) {
            in_scl_.settle(scl.seen);
            in_sda_.settle(sda.seen);
            low_since_ = quiet_since_ = SimBus::now();
            free_at_ = SimBus::now() + low_time();
            outputs();
        }
        smba_out();
    }

    /// 32.4.6: the lines released, the state machines and the flags at their
    /// reset, the configuration kept.
    void stop_machines() {
        if (!keeps_receive_request && !on(Cr1::rxdmaen)) {
            rx_asks_ = false;
        }
        regs_.put(Isr::reg, Isr::reg.reset);
        regs_.put(Pecr::reg, 0u);
        for (const Field* f : {&Cr2::start, &Cr2::stop, &Cr2::nack, &Cr2::pecbyte}) {
            done(*f);
        }
        phase_ = Phase::none;
        wait_ = Wait::none;
        plan_ = Plan::bit;
        step_ = Step::none;
        master_ = target_ = addressed_ = sends_ = low_done_ = false;
        bit_ = 0;
        count_ = 0;
        header_read_ = ten_matched_ = answered_ = false;
        scl_low_ = sda_low_ = false;
        put_at_ = timer_ = setup_ = SimBus::never;
        free_at_ = 0;
        in_scl_.settle(scl.seen);
        in_sda_.settle(sda.seen);
        outputs();
    }

    void write_cr2(uint32_t value, uint8_t bytes) {
        const uint32_t before = cr2();
        if (!has_smbus && (value & Cr2::pecbyte) != 0u) {
            regs_.breach("CR2.PECBYTE in an instance without SMBus");
            value &= ~Cr2::pecbyte.mask;
        }
        regs_.software_write(Cr2::reg.offset, value, bytes);
        if (!enabled()) {
            if ((value & (Cr2::start | Cr2::stop | Cr2::nack)) != 0u) {
                regs_.breach("CR2 asked for a condition with PE clear");
            }
            for (const Field* f : {&Cr2::start, &Cr2::stop, &Cr2::nack, &Cr2::pecbyte}) {
                done(*f);
            }
            return;
        }
        const uint32_t bytes_asked = Cr2::nbytes.in(value);
        const bool start_now = (value & Cr2::start) != 0u && (before & Cr2::start) == 0u;
        if (start_now) {
            if (on(Cr1::nostretch)) {
                regs_.breach("START with NOSTRETCH set");
            }
            if (master_) {
                if (wait_ == Wait::tc) {
                    set(Isr::tc, false);
                    wait_ = Wait::none;
                    header_read_ = header_alone();
                    turn(Plan::restart);
                }
            } else if (!flag(Isr::busy)) {
                ask_start();
            }
            return;
        }
        if (flag(Isr::tcr) && bytes_asked != 0u) {
            set(Isr::tcr, false);
            count_ = bytes_asked;
            wait_ = Wait::none;
            if (sends_) {
                next_byte();
            } else if (master_) {
                release_sda();
            } else {
                acknowledge(!asked(Cr2::nack));
            }
        } else if ((value ^ before) & Cr2::nbytes) {
            // A byte whose acknowledge has begun is not one of the new count.
            count_ = bytes_asked + (master_ && answered_ ? 1u : 0u);
        }
        if (asked(Cr2::stop) && master_) {
            if (wait_ == Wait::tc || wait_ == Wait::txdr || wait_ == Wait::tcr) {
                set(Isr::tc, false);
                set(Isr::tcr, false);
                wait_ = Wait::none;
                turn(Plan::stop);
            }
        }
    }

    void write_isr(uint32_t value) {
        if ((value & Isr::txis) != 0u) {
            if (on(Cr1::nostretch)) {
                set(Isr::txis, true);
            } else {
                regs_.breach("ISR.TXIS written without NOSTRETCH");
            }
        }
        if ((value & Isr::txe) != 0u) {
            set(Isr::txe, true);
        }
    }

    void write_icr(uint32_t value) {
        regs_.software_write(Icr::reg.offset, value, 4u);
        regs_.put(Icr::reg, 0u);
        const auto clear = [&](uint32_t order, const Field& f) {
            if ((value & order) != 0u) {
                set(f, false);
            }
        };
        clear(Icr::nackcf, Isr::nackf);
        clear(Icr::stopcf, Isr::stopf);
        clear(Icr::berrcf, Isr::berr);
        clear(Icr::arlocf, Isr::arlo);
        clear(Icr::ovrcf, Isr::ovr);
        clear(Icr::peccf, Isr::pecerr);
        clear(Icr::timoutcf, Isr::timeout);
        clear(Icr::alertcf, Isr::alert);
        if ((value & Icr::addrcf) != 0u) {
            set(Isr::addr, false);
            if (!start_stands) {
                done(Cr2::start);
                if (step_ == Step::wait_free) {
                    step_ = Step::none;
                    timer_ = SimBus::never;
                }
            }
            if (wait_ == Wait::addr) {
                wait_ = Wait::none;
                put(false);   // and now the acknowledge
            }
        }
    }

    void write_txdr(uint32_t value, uint8_t bytes) {
        if (!flag(Isr::txe)) {
            regs_.breach("TXDR written with TXE clear");
        }
        regs_.software_write(Txdr::reg.offset, value, bytes);
        if (by_dma()) {
            tx_asks_ = false;
        }
        if (!enabled()) {
            return;
        }
        set(Isr::txe, false);
        set(Isr::txis, false);
        if (wait_ == Wait::txdr) {
            wait_ = Wait::none;
            next_byte();
        }
    }

    // ---- the pads ---------------------------------------------------------------

    void outputs() {
        const bool drives = gate_ && enabled();
        SimPads::update(scl, drives, !(drives && scl_low_));
        SimPads::update(sda, drives, !(drives && sda_low_));
    }
    void smba_out() {
        const bool device = enabled() && on(Cr1::alerten) && !on(Cr1::smbhen);
        SimPads::update(smba, device, !device);
    }
    void alert_moved() {
        if (enabled() && on(Cr1::alerten) && on(Cr1::smbhen) && !smba.seen) {
            set(Isr::alert, true);
        }
    }
    void wire_moved() {
        if (!enabled()) {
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
            quiet_since_ = now;
            if (clock) {
                if (!level) {
                    low_since_ = now;
                }
                level ? scl_rose() : scl_fell();
            } else if (in_scl_.level) {
                level ? stop_seen() : start_seen();
            }
            return;
        }
        in.settles = SimBus::never;
        in.filtered = in.raw;
        in.coming.push_back({(now / tick_ + 2u) * tick_ + (now % tick_ != 0u ? tick_ : 0u), in.filtered});
    }

    // ---- the controller's clock ---------------------------------------------------

    /// A START asked for on a bus this end sees free: at once, or tBUF after
    /// the last STOP (32.4.9).
    void ask_start() {
        step_ = Step::wait_free;
        timer_ = std::max(SimBus::now() + tick_, free_at_);
    }

    void clock_step() {
        switch (step_) {
            case Step::wait_free:
                if (!in_scl_.level || !in_sda_.level) {
                    step_ = Step::none;   // 32.4.9: a START that meets a low is never made
                    if (seizes && !in_scl_.level) {
                        set(Isr::busy, true);
                        scl_low_ = sda_low_ = true;
                        outputs();
                    }
                    return;
                }
                master_ = true;
                plan_ = Plan::bit;
                header_read_ = header_alone();
                start_condition();
                break;
            case Step::start_setup: start_falls(); break;
            case Step::start_hold:
                scl_low_ = true;
                step_ = Step::falling;
                outputs();
                break;
            case Step::low:
                low_done_ = true;
                let_scl_go();
                break;
            case Step::high:
                scl_low_ = true;
                step_ = Step::falling;
                outputs();
                break;
            case Step::last_high:
                if (plan_ == Plan::stop) {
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
        if (!flag(Isr::busy)) {
            new_tenure();
            set(Isr::busy, true);
        }
        step_ = Step::start_setup;
        timer_ = SimBus::now() + get(Timingr::sdadel) * prescaled();
        if (timer_ == SimBus::now()) {
            timer_ = SimBus::never;
            start_falls();
        }
    }
    /// SDA's fall, whose hold is counted from the fall as this end sees it.
    void start_falls() {
        sda_low_ = true;
        step_ = Step::start_hold;
        timer_ = SimBus::never;
        outputs();
    }
    /// What a START on a free bus begins anew.
    void new_tenure() {
        checksum_ = 0;
        regs_.put(Pecr::reg, 0u);
        ten_matched_ = false;
    }

    /// SCL released, when nothing holds it any more.
    void let_scl_go() {
        if (!scl_low_ || wait_ != Wait::none || put_at_ != SimBus::never || setup_ != SimBus::never ||
            (master_ && (!low_done_ || step_ != Step::low))) {
            return;
        }
        scl_low_ = false;
        if (master_) {
            step_ = Step::rising;
        }
        outputs();
    }

    /// The controller's next move is a STOP or a repeated START.
    void turn(Plan plan) {
        plan_ = plan;
        sends_ = false;
        put(plan == Plan::restart);
    }

    /// SDA to `level` after the hold delay.
    void put(bool level) {
        put_level_ = level;
        put_at_ = SimBus::now() + get(Timingr::sdadel) * prescaled() + tick_;
        if (stretches()) {
            scl_low_ = true;   // the setup delay is a stretch too (32.4.8)
            outputs();
        }
    }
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
        if (master_) {
            timer_ = SimBus::now() + (plan_ == Plan::restart ? low_time() : high_time());
            step_ = plan_ == Plan::bit ? Step::high : Step::last_high;
            if (plan_ != Plan::bit) {
                return;
            }
        }
        if (phase_ == Phase::none) {
            return;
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
            step_ = Step::low;
            low_done_ = false;
            scl_low_ = true;
            timer_ = SimBus::now() + low_time();
            outputs();
            if (stray_bus_error) {
                stray_bus_error = false;
                set(Isr::berr, true);
            }
        }
        if (phase_ == Phase::none) {
            return;
        }
        if (bit_ == 0u) {
            if (master_) {
                out_ = address_byte();
                sends_ = true;
                put_bit();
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
    void put_bit() { put(((out_ >> (7u - bit_)) & 1u) != 0u); }

    /// Whether this end takes part in the transfer (32.4.17).
    bool involved() const { return master_ || target_; }

    void start_seen() {
        const bool mine = master_ && (step_ == Step::start_setup || step_ == Step::start_hold);
        if (master_ && !mine) {
            set(Isr::berr, true);
            return;
        }
        if (target_ && bit_ > 1u) {
            set(Isr::berr, true);
        }
        if (mine) {
            start_falls();   // another's fall counts as well as its own
            timer_ = SimBus::now() + high_time();
        }
        if (!flag(Isr::busy)) {
            new_tenure();
        }
        if (step_ == Step::wait_free) {
            step_ = Step::none;   // another controller was first: START waits for the bus
            timer_ = SimBus::never;
        }
        set(Isr::busy, true);
        phase_ = Phase::address;
        bit_ = 0;
        in_ = 0;
        target_ = sends_ = answered_ = false;
        wait_ = Wait::none;
        if (!master_) {
            sda_low_ = scl_low_ = false;
            put_at_ = setup_ = SimBus::never;
            outputs();
        }
    }

    void stop_seen() {
        const bool mine = master_ && step_ == Step::ending;
        if (involved() && !mine && bit_ > 1u) {
            set(Isr::berr, true);
        }
        if (master_ && !mine) {
            return;
        }
        set(Isr::busy, false);
        free_at_ = SimBus::now() + low_time();
        if (mine) {
            ++counts_.stops;
        }
        if (mine || addressed_) {
            if (!auto_clear_stop()) {
                set(Isr::stopf, true);
            }
            done(Cr2::nack);
            done(Cr2::pecbyte);
        }
        if (mine) {
            done(Cr2::stop);
        }
        master_ = target_ = addressed_ = sends_ = false;
        phase_ = Phase::none;
        step_ = Step::none;
        plan_ = Plan::bit;
        wait_ = Wait::none;
        scl_low_ = sda_low_ = false;
        put_at_ = timer_ = setup_ = SimBus::never;
        outputs();
        if (asked(Cr2::start)) {
            ask_start();
        }
    }

    void arbitration_lost() {
        set(Isr::arlo, true);
        if (master_) {
            master_ = false;
            step_ = Step::none;
            plan_ = Plan::bit;
            timer_ = SimBus::never;
            done(Cr2::start);
            if (phase_ == Phase::data) {
                phase_ = Phase::none;   // in the address it goes on listening
            }
        } else {
            target_ = false;
            phase_ = Phase::none;
        }
        sends_ = false;
        wait_ = Wait::none;
        scl_low_ = sda_low_ = false;
        put_at_ = setup_ = SimBus::never;
        outputs();
    }

    // ---- the bytes -------------------------------------------------------------------

    static constexpr uint8_t header = 0xF0;   ///< 11110xx0, a 10-bit address's first byte

    bool header_alone() const { return asked(Cr2::rd_wrn) && asked(Cr2::add10) && asked(Cr2::head10r); }
    uint8_t address_byte() {
        const uint32_t to = regs_.get(Cr2::reg, Cr2::sadd);
        const bool reads = asked(Cr2::rd_wrn);
        if (!asked(Cr2::add10)) {
            return static_cast<uint8_t>((to & 0xFEu) | (reads ? 1u : 0u));
        }
        return static_cast<uint8_t>(header | ((to >> 7) & 0x6u) | (header_read_ ? 1u : 0u));
    }

    /// SCL low after the eighth bit: the receiver's turn on SDA.
    void eighth() {
        if (sends_) {
            put(true);
            return;
        }
        if (phase_ != Phase::data) {
            gives_ack_ = phase_ == Phase::address ? first_byte_mine() : second_byte_mine();
            if (gives_ack_ && phase_ == Phase::address && half_) {
                put(false);
            } else if (gives_ack_) {
                matched(phase_ == Phase::address && (in_ & 1u) != 0u);
            }
            return;
        }
        byte_in();
    }

    /// A data byte received whole: into RXDR if it is free, and then the
    /// answer. Entered again when RXDR is read under a stretch.
    void byte_in() {
        if (!involved()) {
            return;
        }
        if (flag(Isr::rxne)) {
            if (stretches()) {
                hold(Wait::rxdr);
                return;
            }
            set(Isr::ovr, true);
            acknowledge(false);
            return;
        }
        regs_.set(Rxdr::reg, Rxdr::rxdata, in_);
        set(Isr::rxne, true);
        ++counts_.received;
        const bool is_checksum = checksum_due();
        const bool matches = in_ == checksum_;
        if (!is_checksum) {
            add_checksum(in_);
        } else {
            done(Cr2::pecbyte);
            if (!matches) {
                set(Isr::pecerr, true);
            }
        }
        if (master_) {
            if (asked(Cr2::stop) && count_ > 1u) {
                sda_low_ = true;   // measured: both lines stay low
                hold(Wait::tcr);
                return;
            }
            answered_ = true;
            acknowledge(count_ > 1u || asked(Cr2::reload));
            return;
        }
        if (is_checksum) {
            count_ = 0;
            acknowledge(matches);
            return;
        }
        if (on(Cr1::sbc)) {
            if (count_ == 0u) {
                acknowledge(false);
                return;
            }
            // A client's count moves here, before the ninth bit it decides.
            if (--count_ == 0u && asked(Cr2::reload)) {
                set(Isr::tcr, true);
                hold(Wait::tcr);
                return;
            }
        }
        acknowledge(!asked(Cr2::nack));
    }
    void acknowledge(bool yes) {
        gives_ack_ = yes;
        if (!master_ && !yes) {
            done(Cr2::nack);
        }
        put(!yes);
    }

    /// SCL low after the ninth: what comes next.
    void ninth() {
        answered_ = false;
        switch (phase_) {
            case Phase::address: master_ ? address_sent() : address_heard(); break;
            case Phase::second: master_ ? second_sent() : second_heard(); break;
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
                set(Isr::nackf, true);
                if (master_) {
                    turn(Plan::stop);
                } else {
                    leave();
                }
                return;
            }
        } else if (!master_ && !gives_ack_) {
            leave();
            return;
        }
        if ((master_ || sends_) && counts_bytes() && count_ != 0u) {
            --count_;
        }
        if (master_ && asked(Cr2::stop) && (sends_ || !gives_ack_)) {
            turn(Plan::stop);
        } else if (counts_bytes() && count_ == 0u && (master_ || (sends_ && asked(Cr2::reload)))) {
            block_done();
        } else if (sends_) {
            next_byte();
        } else {
            release_sda();
        }
    }
    /// A target whose part in the transfer is over: it waits for the STOP.
    void leave() {
        target_ = sends_ = false;
        phase_ = Phase::none;
        sda_low_ = false;
        outputs();
        let_scl_go();
    }

    /// NBYTES transferred (table 170).
    void block_done() {
        if (asked(Cr2::reload)) {
            set(Isr::tcr, true);
            hold(Wait::tcr);
        } else if (asked(Cr2::autoend)) {
            turn(Plan::stop);
        } else if (asked(Cr2::start)) {
            header_read_ = header_alone();
            turn(Plan::restart);
        } else {
            set(Isr::tc, true);
            hold(Wait::tc);
        }
    }

    bool checksum_due() const {
        return asked(Cr2::pecbyte) && !asked(Cr2::reload) && counts_bytes() && count_ == 1u && on(Cr1::pecen);
    }
    void add_checksum(uint8_t byte) {
        if (!on(Cr1::pecen)) {
            return;
        }
        checksum_ ^= byte;
        for (int i = 0; i < 8; ++i) {
            checksum_ = static_cast<uint8_t>((checksum_ << 1) ^ ((checksum_ & 0x80u) != 0u ? 0x07u : 0u));
        }
        regs_.set(Pecr::reg, Pecr::pec, checksum_);
    }

    /// The sender's next byte into the shifter, or SCL held for it.
    void next_byte() {
        if (checksum_due()) {
            out_ = checksum_;
            done(Cr2::pecbyte);
        } else {
            const bool late = flag(Isr::txe);
            if (late && stretches()) {
                set(Isr::txis, true);
                hold(Wait::txdr);
                return;
            }
            if (late || (!stretches() && first_ && flag(Isr::stopf))) {
                set(Isr::ovr, true);
            }
            out_ = late ? uint8_t{0xFF} : static_cast<uint8_t>(regs_.get(Txdr::reg));
            add_checksum(out_);
            set(Isr::txe, true);
            const uint32_t own = asked(Cr2::pecbyte) && !asked(Cr2::reload) && on(Cr1::pecen) ? 1u : 0u;
            if (!counts_bytes() || count_ > 1u + own) {
                set(Isr::txis, true);
            }
        }
        first_ = false;
        bit_ = 0;
        put_bit();
    }

    // ---- the controller's address phase -----------------------------------------------

    void address_sent() {
        add_checksum(out_);
        if (!acked_) {
            set(Isr::nackf, true);
            if (!asked(Cr2::add10)) {
                done(Cr2::start);   // a 10-bit one is sent again, until ADDRCF
            }
            turn(Plan::stop);
        } else if (asked(Cr2::add10) && !header_read_) {
            phase_ = Phase::second;
            out_ = static_cast<uint8_t>(regs_.get(Cr2::reg, Cr2::sadd) & 0xFFu);
            put_bit();
        } else {
            address_over();
        }
    }
    void second_sent() {
        add_checksum(out_);
        if (!acked_) {
            set(Isr::nackf, true);
            done(Cr2::start);
            turn(Plan::stop);
        } else if (asked(Cr2::rd_wrn)) {
            header_read_ = true;
            turn(Plan::restart);
        } else {
            address_over();
        }
    }
    void address_over() {
        done(Cr2::start);
        phase_ = Phase::data;
        header_read_ = false;
        count_ = regs_.get(Cr2::reg, Cr2::nbytes);
        sends_ = !asked(Cr2::rd_wrn);
        first_ = true;
        if (count_ == 0u) {
            block_done();
        } else if (sends_) {
            next_byte();
        } else {
            release_sda();
        }
    }

    // ---- the target's -------------------------------------------------------------------

    bool first_byte_mine() {
        const uint8_t seven = in_ >> 1;
        const bool reads = (in_ & 1u) != 0u;
        const uint32_t oar1 = regs_.get(Oar1::reg);
        const uint32_t oar2 = regs_.get(Oar2::reg);
        code_ = seven;
        half_ = false;
        if ((oar1 & Oar1::oa1en) != 0u) {
            const uint32_t oa1 = Oar1::oa1.in(oar1);
            if ((oar1 & Oar1::oa1mode) == 0u) {
                if (seven == ((oa1 >> 1) & 0x7Fu)) {
                    return true;
                }
            } else if ((in_ & 0xFEu) == (header | ((oa1 >> 7) & 0x6u))) {
                half_ = !reads;
                return !reads || ten_matched_;   // the read form follows a match only
            }
        }
        if ((oar2 & Oar2::oa2en) != 0u) {
            const uint32_t masked = Oar2::oa2msk.in(oar2);
            const uint32_t oa2 = Oar2::oa2.in(oar2);
            const bool reserved = (seven & 0x78u) == 0u || (seven & 0x78u) == 0x78u;
            if ((uint32_t{seven} >> masked) == (oa2 >> masked) && (masked == 0u || !reserved)) {
                return true;
            }
        }
        return (on(Cr1::gcen) && in_ == 0u) || (on(Cr1::smbhen) && seven == 0x08u) ||
               (on(Cr1::smbden) && seven == 0x61u) || (on(Cr1::alerten) && !on(Cr1::smbhen) && seven == 0x0Cu);
    }
    bool second_byte_mine() const { return in_ == static_cast<uint8_t>(regs_.get(Oar1::reg, Oar1::oa1) & 0xFFu); }

    void address_heard() {
        if (!gives_ack_) {
            phase_ = Phase::none;
            return;
        }
        add_checksum(in_);
        if (half_) {
            phase_ = Phase::second;
            release_sda();
            return;
        }
        target_begins();
    }
    void second_heard() {
        if (!gives_ack_) {
            phase_ = Phase::none;
            return;
        }
        add_checksum(in_);
        ten_matched_ = true;
        target_begins();
    }
    /// An own address known by its last bit: ADDR rises before the
    /// acknowledge, which SCL is held for.
    void matched(bool reads) {
        target_ = addressed_ = true;
        first_ = true;
        set(Isr::dir, reads);
        regs_.set(Isr::reg, Isr::addcode, code_);
        done(Cr2::nack);
        done(Cr2::pecbyte);
        if (auto_clear_address()) {
            put(false);
            return;
        }
        set(Isr::addr, true);
        if (stretches()) {
            hold(Wait::addr);
        } else {
            put(false);
        }
    }
    void target_begins() {
        phase_ = Phase::data;
        sends_ = flag(Isr::dir);
        count_ = regs_.get(Cr2::reg, Cr2::nbytes);
        if (sends_) {
            next_byte();
        } else {
            release_sda();
        }
    }

    bool auto_clear_address() const {
        if constexpr (StI2cAutoClears<R>) {
            return on(Cr1::addraclr);
        } else {
            return false;
        }
    }
    bool auto_clear_stop() const {
        if constexpr (StI2cAutoClears<R>) {
            return on(Cr1::stopfaclr) && !master_;
        } else {
            return false;
        }
    }

    // ---- the time-outs (32.4.12) ----------------------------------------------------------

    uint64_t timeout_a_at() const {
        const uint32_t t = regs_.get(Timeoutr::reg);
        if (!enabled() || (t & Timeoutr::timouten) == 0u) {
            return SimBus::never;
        }
        const uint64_t units = Timeoutr::timeouta.in(t) + 1u;
        if ((t & Timeoutr::tidle) != 0u) {
            return in_scl_.level && in_sda_.level ? quiet_since_ + units * 4u * tick_ : SimBus::never;
        }
        return in_scl_.level ? SimBus::never : std::max(low_since_, quiet_a_) + units * 2048u * tick_;
    }
    /// What this end itself has stretched: a target since the START, a
    /// controller within a byte.
    uint64_t timeout_b_at() const {
        const uint32_t t = regs_.get(Timeoutr::reg);
        if (!enabled() || (t & Timeoutr::texten) == 0u || wait_ == Wait::none || !involved()) {
            return SimBus::never;
        }
        return held_since_ + (Timeoutr::timeoutb.in(t) + 1u) * uint64_t{2048u} * tick_;
    }
    void timed_out() {
        set(Isr::timeout, true);
        done(Cr2::start);
        quiet_since_ = quiet_a_ = held_since_ = SimBus::now();
        if (master_) {
            set(Isr::tc, false);
            set(Isr::tcr, false);
            wait_ = Wait::none;
            plan_ = Plan::stop;
            sends_ = false;
            put(false);
            if (step_ != Step::low) {   // SCL is held by another: the STOP waits for it
                scl_low_ = false;
                outputs();
            }
        } else if (target_ && wait_ == Wait::addr) {
            wait_ = Wait::none;
            put(false);   // measured on an STM32H562: the acknowledge goes out with SCL
        } else if (target_) {
            wait_ = Wait::none;
            put_at_ = setup_ = SimBus::never;
            scl_low_ = false;
            leave();
        }
    }

    SimRegisters regs_;
    uint32_t analog_;
    uint32_t tick_ = 1;
    bool gate_ = false;
    bool was_disabled_ = false;
    uint64_t disabled_at_ = 0;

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
    uint8_t code_ = 0;        ///< the address byte's upper seven bits
    bool sends_ = false;
    bool acked_ = false;      ///< the ninth bit as read
    bool gives_ack_ = false;  ///< and as given
    bool half_ = false;       ///< a 10-bit header matched, its second byte to come
    bool ten_matched_ = false;
    bool first_ = false;      ///< the next byte sent is the transfer's first
    uint32_t count_ = 0;      ///< bytes of NBYTES still to go
    bool answered_ = false;   ///< the byte this controller receives has its acknowledge decided
    uint8_t checksum_ = 0;
    bool tx_asks_ = false;    ///< a DMA request raised and not yet answered
    bool rx_asks_ = false;
    bool put_level_ = true;
    uint64_t put_at_ = SimBus::never;
    uint64_t setup_ = SimBus::never;

    // The controller's.
    bool master_ = false;
    bool low_done_ = false;
    bool header_read_ = false;
    Step step_ = Step::none;
    Plan plan_ = Plan::bit;
    uint64_t timer_ = SimBus::never;
    uint64_t free_at_ = 0;

    // The target's.
    bool target_ = false;     ///< addressed, and still taking part
    bool addressed_ = false;  ///< addressed since the last STOP

    // The time-outs'.
    uint64_t low_since_ = 0;
    uint64_t quiet_since_ = 0;
    uint64_t quiet_a_ = 0;
    uint64_t held_since_ = 0;

    Counts counts_{};
};

/// The simulated chip's two kernel clocks: the core's, which moves with it,
/// and one that stands at a fourth of `SimI2c::core_hz`.
enum class SimI2cClock : uint8_t { core = 0, fixed = 1 };

/**
 * The simulated chip's table for the block (I2cV2Chip), `R` the version's
 * registers: three instances, the third without SMBus nor wake, as an
 * STM32G0B1 has them. Under version 2 an instance has one interrupt line and
 * the last two share it; under version 3 it has two. Every signal is on
 * alternate function 4 of the pads route() names.
 */
template <typename R>
struct SimI2c : SimChip {
    using Regs = R;
    using KernelClock = SimI2cClock;
    using PinPull = SimPull;
    using Model = SimI2cV2<R>;

    static constexpr uint32_t core_hz = 64'000'000;
    static constexpr uint32_t fixed_hz = core_hz / 4u;
    static constexpr uint8_t instances = 3;
    static constexpr bool two_lines = StI2cAutoClears<R>;
    static constexpr StI2cAnalogFilter analog_filter{50, 260};

    template <uint8_t n>
    static Model& model() {
        static_assert(n >= 1u && n <= instances);
        return models_[n - 1u];
    }

    template <uint8_t n>
    static constexpr bool present() {
        return n >= 1u && n <= instances;
    }
    template <uint8_t n>
    static typename R::template Block<SimWord>& regs() {
        return model<n>().block;
    }
    template <uint8_t n>
    static constexpr uint8_t event_irq() {
        return two_lines ? static_cast<uint8_t>(31u + 2u * n) : n == 1u ? uint8_t{23} : uint8_t{24};
    }
    template <uint8_t n>
    static constexpr uint8_t error_irq() {
        return two_lines ? static_cast<uint8_t>(32u + 2u * n) : event_irq<n>();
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
    static constexpr uint32_t bus_hz(uint32_t hz) { return hz; }

    static constexpr SimI2cClock kernel_default = SimI2cClock::core;
    template <uint8_t n>
    static bool kernel_clock(SimI2cClock k) {
        if (k != SimI2cClock::core && k != SimI2cClock::fixed) {
            return false;
        }
        SimBus::idle();
        selected_[n - 1u] = k;
        model<n>().kernel_tick(k == SimI2cClock::core ? 1u : core_hz / fixed_hz);
        return true;
    }
    template <uint8_t n>
    static SimI2cClock kernel_clock() {
        SimBus::idle();
        return selected_[n - 1u];
    }
    static constexpr bool kernel_moves(SimI2cClock k) { return k == SimI2cClock::core; }
    static constexpr uint32_t kernel_hz_at(SimI2cClock k, uint32_t hz) { return kernel_moves(k) ? hz : 0u; }
    static constexpr bool kernel_wakes(SimI2cClock k) { return k == SimI2cClock::fixed; }
    template <uint8_t n, typename Clock>
    static uint32_t kernel_begin(Clock clock, SimI2cClock k) {
        if (kernel_absent) {
            return 0u;
        }
        return k == SimI2cClock::core ? clock_hz(clock) : k == SimI2cClock::fixed ? fixed_hz : 0u;
    }
    /// A kernel clock that does not start.
    static inline bool kernel_absent = false;

    template <uint8_t n>
    static constexpr bool smbus() {
        return n <= 2u;
    }
    template <uint8_t n>
    static constexpr bool wakes() {
        return n <= 2u;
    }
    template <uint8_t n>
    static constexpr uint8_t exti_line() {
        return wakes<n>() ? static_cast<uint8_t>(24u - n) : uint8_t{0xFF};
    }
    template <uint8_t n>
    static void wake_line(bool on) {
        wake_[n - 1u] = on;
    }
    template <uint8_t n>
    static bool wake_line() {
        return wake_[n - 1u];
    }

    static constexpr bool pad_carries(uint8_t, StI2cSignal, const SimPinSel& p) { return p.valid(); }
    static constexpr bool pad_fast_plus(uint8_t, const SimPinSel&) { return true; }
    /// The 20 mA drive outside the block, as version 2 has it.
    template <uint8_t n, SimPinSel, SimPinSel>
    static void fast_plus(bool on) {
        SimBus::idle();
        fast_plus_[n - 1u] = on;
    }
    template <uint8_t n, SimPinSel, SimPinSel>
    static bool fast_plus() {
        SimBus::idle();
        return fast_plus_[n - 1u];
    }

    static constexpr DmaPeriph dma_periph = DmaPeriph::i2c;
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        return static_cast<uint8_t>(8u + 2u * n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        return static_cast<uint8_t>(9u + 2u * n);
    }
    template <typename Engine, bool>
    static constexpr bool engine_carries() {
        return sizeof(typename Engine::element) == 1u;
    }
    template <typename Tx>
    static void engine_start(std::span<const uint8_t> run) {
        (void)Tx::start(run);
    }
    template <typename Tx>
    static uint16_t engine_unsent() {
        return SimDma::left(Tx::channel);
    }
    template <typename Rx>
    static bool engine_done() {
        return SimDma::left(Rx::channel) == 0u;
    }
    template <typename Rx>
    static uint16_t engine_unread() {
        return SimDma::left(Rx::channel);
    }
    template <typename Rx>
    static bool engine_drained(uint16_t, uint32_t) {
        return true;
    }

    /// The machine at time zero, the three instances on its bus, its pads,
    /// its interrupt lines and its DMA.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace, dma);
        selected_ = {};
        wake_ = {};
        fast_plus_ = {};
        kernel_absent = false;
        join<1>({'B', 6}, {'B', 7}, {'B', 5});
        join<2>({'B', 10}, {'B', 12}, {'B', 11});
        join<3>({'A', 8}, {'C', 9}, {'A', 9});
    }

private:
    template <uint8_t n>
    static void join(SimPadName scl, SimPadName sda, SimPadName smba) {
        Model& m = model<n>();
        SimPads::route(scl, 4, m.scl);
        SimPads::route(sda, 4, m.sda);
        SimPads::route(smba, 4, m.smba);
        m.power_on();
        SimBus::attach(m, &m.block, sizeof m.block);
        SimBus::wire(event_irq<n>(), [](const void* self) { return static_cast<const Model*>(self)->events(); }, &m);
        SimBus::wire(error_irq<n>(), [](const void* self) { return static_cast<const Model*>(self)->errors(); }, &m);
        SimDma::request(dma_rx_request<n>(), [](const void* self) { return static_cast<const Model*>(self)->dma_rx(); }, &m);
        SimDma::request(dma_tx_request<n>(), [](const void* self) { return static_cast<const Model*>(self)->dma_tx(); }, &m);
    }

    static inline std::array<Model, instances> models_{
        {{"I2C1", true, true, 5}, {"I2C2", true, true, 13}, {"I2C3", false, false, 9}}};
    static inline std::array<SimI2cClock, instances> selected_{};
    static inline std::array<bool, instances> wake_{};
    static inline std::array<bool, instances> fast_plus_{};
};

static_assert(I2cV2Chip<SimI2c<I2cV2Regs>> && I2cV2Chip<SimI2c<I2cV3Regs>>);

} // namespace brio
