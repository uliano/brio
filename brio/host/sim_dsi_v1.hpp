/*
 * sim_dsi_v1.hpp
 *
 * ST's DSI Host, version 1, made of RAM: the block that brio/st/dsi_v1.hpp
 * drives, with a panel at the other end of its link. Beside it SimDsi, the
 * chip's table that puts the driver on it.
 *
 *     using Dsi = brio::DsiV1<brio::SimDsi>;
 *     brio::SimDsi::power({.access = 8}, {.core_hz = 64'000'000});
 *     Dsi::init(8'000'000u, cfg);
 *     ...                                       // the LTDC interface, the mode
 *     Dsi::enable();
 *     Dsi::dcs_write(0x11);
 *     CHECK(brio::SimDsi::block.panel.awake);
 *     CHECK(brio::SimDsi::block.packets().back().type == 0x05);
 *
 * The model is written from the manual, RM0386 Rev 6 chapter 18, over the
 * register description the driver uses. What it does: the regulator and the
 * PLL with the ranges of 18.12.5; the lane states and the ultra-low-power
 * requests of 18.14.9; the generic interface of 18.7, its three FIFOs and the
 * five errors table 135 gives them; the two counters of 18.8.1 and the five
 * of 18.8.2; a refresh of the adapted command mode (18.6) from its launch to
 * its flag, manual or by the tearing effect; the shadow registers of 18.5.2;
 * the error registers a read clears (18.13.2), and one interrupt line.
 *
 * THE LINK'S CLOCK comes from the PLL as programmed: a lane byte clock is
 * eight bits of its output, counted in cycles of a core at `core_hz`. A byte
 * takes one of them on one lane in high speed, and in low power sixteen
 * periods of the escape clock, CCR.TXECKDIV each, for a bit there is a mark
 * and a space. What the lines do, the analog half, is not here.
 *
 * THE PANEL answers the DCS commands every panel with a frame memory has:
 * its identity, its power and pixel modes, the window, a pixel read back. It
 * keeps what it was sent, and packets() gives every packet with its type, its
 * channel and the signalling it went out in.
 *
 * WHAT THE MANUAL LEAVES OPEN is a number or a choice of SimDsiPace: the
 * FIFOs' depths, when a read shows as under way, how long after a store a forced error shows, how far apart
 * two bits that tell one event rise, whether a PLL stopped by software flags
 * an unlock, what DSI_PSR reads with the D-PHY off, what the registers in
 * force read with the shadow feature off.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access through the closed clock
 * gate; the PLL started out of its ranges or before the regulator is ready;
 * the host enabled out of 18.14.1's order, with no lock, with UIX4 at 0 or
 * the escape clock stopped; a wrapper field changed with DSIEN set; a packet
 * given to a disabled host; a refresh launched with the two colour codings
 * apart or no pixels in a command; a high-speed packet with the clock lane in
 * low power; the clock lane sent to ultra-low power while it makes the
 * host's clock, and an exit asked with the request already taken back
 * (18.14.9).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <deque>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/dsi_v1.hpp"

namespace brio {

/// How fast things go, and what the manual leaves open. Times are the core's
/// cycles.
struct SimDsiPace {
    uint32_t core_hz = 64'000'000;
    uint32_t clkin_hz = 8'000'000;
    uint32_t regulator = 2'000;      ///< REGEN to RRS
    uint32_t lock = 4'000;           ///< PLLEN to PLLLS
    uint32_t regulator_fall = 0;     ///< REGEN cleared, or the reset, to RRS down
    uint32_t lock_fall = 0;          ///< PLLEN cleared, or the reset, to PLLLS down
    uint32_t apart = 0;              ///< between a status bit and the flag of the same event
    bool flag_first = false;         ///< which of the two comes first at a refresh's end
    bool stop_is_unlock = false;     ///< PLLEN cleared raises PLLUIF
    uint32_t forced = 12;            ///< a store into FIR to its bit in ISR
    uint8_t command_depth = 16;      ///< headers
    uint16_t payload_depth = 64;     ///< words
    uint16_t read_depth = 64;        ///< words
    uint32_t answer = 300;           ///< the panel's silence before it answers
    uint32_t ulps = 400;             ///< a request to the lanes' new state
    uint32_t frame = 40'000;         ///< a refresh, or a video frame
    uint32_t scan = 60'000;          ///< the panel's own frame, one tearing effect pulse each
    uint32_t pulse = 3'000;          ///< that pulse's width
    bool auxiliary_follows = false;  ///< with VSCR.EN clear, the "current" registers read the configuration
    uint8_t updates_lost = 0;        ///< immediate updates that miss (ES0321 2.8.3)
    bool idle_lanes_high = false;    ///< UANx read 1 with the D-PHY off
    uint32_t busy_late = 0;          ///< a read's header stored to RCB
    uint32_t first_report = 0;       ///< the panel's report at the first turn-around after an enable
};

struct SimDsiPacket {
    uint8_t type = 0;
    uint8_t channel = 0;
    bool low_power = false;
    uint8_t data0 = 0;
    uint8_t data1 = 0;
    std::vector<uint8_t> payload{};
    uint32_t padding = 0;   ///< of the last payload word, the bytes past the count
};

/// One of a refresh's memory writes.
struct SimDsiMemoryWrite {
    uint8_t command = 0;   ///< 0x2C to start, 0x3C to go on
    uint32_t pixels = 0;
    bool low_power = false;
};

/// A panel with a frame memory, by its DCS set.
struct SimDsiPanel {
    static constexpr uint16_t width = 64;
    static constexpr uint16_t height = 48;

    std::array<uint8_t, 3> id{0x00, 0x80, 0x00};
    bool awake = false;
    bool on = false;
    bool tearing = false;
    uint8_t pixel_format = 0x77;
    uint8_t address_mode = 0;
    uint16_t x0 = 0, x1 = width - 1, y0 = 0, y1 = height - 1;
    uint16_t largest_answer = 1;    ///< set by data type 0x37
    uint32_t report = 0;            ///< of ISR0's bits, given at the next turn-around
    bool mute = false;
    std::array<uint32_t, static_cast<size_t>(width) * height> memory{};

    void take(const SimDsiPacket& p) {
        const bool lengthy = p.type == 0x39;
        const uint8_t command = lengthy ? (p.payload.empty() ? 0u : p.payload[0]) : p.data0;
        if (p.type == 0x37) {
            largest_answer = static_cast<uint16_t>(p.data0 | (p.data1 << 8));
        }
        if (p.type != 0x05 && p.type != 0x15 && !lengthy) {
            return;
        }
        const auto word = [&p](size_t i) { return static_cast<uint16_t>((p.payload[i] << 8) | p.payload[i + 1]); };
        switch (command) {
            case 0x10: awake = false; break;
            case 0x11: awake = true; break;
            case 0x28: on = false; break;
            case 0x29: on = true; break;
            case 0x34: tearing = false; break;
            case 0x35: tearing = p.type == 0x15; break;
            case 0x36: address_mode = p.data1; break;
            case 0x3A: pixel_format = p.data1; break;
            case 0x2A:
            case 0x2B:
                if (p.payload.size() == 5u) {
                    (command == 0x2A ? x0 : y0) = word(1);
                    (command == 0x2A ? x1 : y1) = word(3);
                }
                break;
            default: break;
        }
    }
    std::vector<uint8_t> answer(uint8_t command) const {
        std::vector<uint8_t> a;
        switch (command) {
            case 0x0A: a = {static_cast<uint8_t>(0x88u | (awake ? 0x10u : 0u) | (on ? 0x04u : 0u))}; break;
            case 0x0B: a = {address_mode}; break;
            case 0x0C: a = {pixel_format}; break;
            case 0x0E: a = {static_cast<uint8_t>(tearing ? 0x80u : 0u)}; break;
            case 0xDA: a = {id[0]}; break;
            case 0xDB: a = {id[1]}; break;
            case 0xDC: a = {id[2]}; break;
            case 0x2E:
                for (uint32_t y = y0; y <= y1 && y < height; ++y) {
                    for (uint32_t x = x0; x <= x1 && x < width; ++x) {
                        const uint32_t pixel = memory[y * width + x];
                        a.push_back(static_cast<uint8_t>(pixel >> 16));
                        a.push_back(static_cast<uint8_t>(pixel >> 8));
                        a.push_back(static_cast<uint8_t>(pixel));
                    }
                }
                break;
            default: a = {0}; break;
        }
        a.resize(std::min<size_t>(a.size(), largest_answer));
        return a;
    }
};

class SimDsiV1 {
    using Regs = DsiV1Regs;
    using Wisr = Regs::Wisr;
    using Wcr = Regs::Wcr;
    using Isr1 = Regs::Isr1;

public:
    Regs::Block<SimWord> block{};
    SimDsiPanel panel{};

    void power(const SimDsiPace& pace) {
        pace_ = pace;
        lost_ = pace.updates_lost;
        gate_ = fed_ = false;
        panel = {};
        packets_.clear();
        writes_.clear();
        refreshes_ = 0;
        pulses_ = 0;
        scan_at_ = pace.scan;
        te_ = false;
        regs_.reset();
        reset();
    }
    /// The reset line. RRS and PLLLS tell what the regulator and the PLL do,
    /// and those take their time to stop as after a cleared enable.
    void reset() {
        const bool was_powered = regs_.has(Wisr::reg, Wisr::rrs);
        const bool was_locked = regs_.has(Wisr::reg, Wisr::pllls);
        regs_.reset();
        regs_.put(Regs::Psr::reg, 0);
        ready_fall_at_ = lock_fall_at_ = SimBus::never;
        flag(Wisr::rrs, was_powered);
        flag(Wisr::pllls, was_locked);
        regulator_stops();
        pll_stops();
        ready_at_ = lock_at_ = forced_at_ = ulps_at_ = frame_at_ = tail_at_ = shadow_at_ = SimBus::never;
        ulps_ = false;
        stuck_ = false;
        halt();
    }
    void gate(bool on) { gate_ = on; }
    bool gate() const { return gate_; }

    /// The LTDC running or stopped behind the wrapper, and what it shows.
    void feed(bool on, uint32_t (*pixel)(uint32_t x, uint32_t y) = nullptr) {
        fed_ = on;
        pixel_ = pixel;
        streaming_changed();
        launch();
    }
    /// The PLL out of lock by itself.
    void lose_lock() {
        lock_at_ = lock_fall_at_ = SimBus::never;
        flag(Wisr::pllls, false);
        flag(Wisr::plluif, true);
    }

    const std::vector<SimDsiPacket>& packets() const { return packets_; }
    const std::vector<SimDsiMemoryWrite>& memory_writes() const { return writes_; }
    uint32_t refreshes() const { return refreshes_; }
    /// The tearing effect pulses on the panel's pin so far.
    uint32_t pulses() const { return pulses_; }
    void forget() {
        packets_.clear();
        writes_.clear();
    }

    /// The one line (18.13): the wrapper's five flags and the two error
    /// registers, each under its enable.
    bool raised() const {
        return (regs_.get(Wisr::reg) & regs_.get(Regs::Wier::reg) & Wisr::flags) != 0u ||
               (regs_.get(Regs::Isr0::reg) & regs_.get(Regs::Ier0::reg)) != 0u ||
               (regs_.get(Isr1::reg) & regs_.get(Regs::Ier1::reg)) != 0u;
    }

    // ---- SimDevice ------------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (closed()) {
            return 0;
        }
        if (offset == Regs::Psr::reg.offset) {
            return lanes();
        }
        if (offset == Regs::Gpsr::reg.offset) {
            return status();
        }
        if (offset == Regs::Gpdr::reg.offset) {
            if (answer_.empty()) {
                error(Isr1::gprde);   // table 135: asked for before it is there
                return 0;
            }
            const uint32_t word = answer_.front();
            answer_.pop_front();
            return word;
        }
        const uint32_t value = regs_.software_read(offset);
        // 18.13.2: "always cleared after a read operation".
        if (offset == Regs::Isr0::reg.offset) {
            regs_.put(Regs::Isr0::reg, 0);
        } else if (offset == Isr1::reg.offset) {
            regs_.put(Isr1::reg, 0);
        }
        return value;
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (closed()) {
            return;
        }
        const bool was_on = on();
        const bool was_locked = regs_.has(Regs::Wrpcr::reg, Regs::Wrpcr::pllen);
        const bool was_powered = regs_.has(Regs::Wrpcr::reg, Regs::Wrpcr::regen);
        const uint32_t before = offset < Regs::block.size ? word(offset) : 0u;
        if (offset == Regs::Gpdr::reg.offset) {
            payload(value);
            return;
        }
        wrapper_locks(offset, value, before);
        const bool shadowing = regs_.has(Regs::Vscr::reg, Regs::Vscr::en);
        regs_.software_write(offset, value, bytes);

        if (offset == Regs::Ghcr::reg.offset) {
            header(value);
        } else if (offset == Regs::Fir0::reg.offset || offset == Regs::Fir1::reg.offset) {
            (offset == Regs::Fir0::reg.offset ? force0_ : force1_) |= value;
            regs_.put(Regs::Fir0::reg, 0);
            regs_.put(Regs::Fir1::reg, 0);
            forced_at_ = SimBus::now() + pace_.forced;
        } else if (offset == Regs::Wifcr::reg.offset) {
            regs_.put(Regs::Wifcr::reg, 0);
            regs_.put(Wisr::reg, regs_.get(Wisr::reg) & ~(value & Wisr::flags));
        } else if (offset == Regs::Wrpcr::reg.offset) {
            supply(was_powered, was_locked);
        } else if (offset == Regs::Cr::reg.offset) {
            if (on() && !was_on) {
                started();
            } else if (!on()) {
                halt();   // 18.15.2: under reset
            }
        } else if (offset == Regs::Pctlr::reg.offset) {
            if (!regs_.has(Regs::Pctlr::reg, Regs::Pctlr::den)) {
                stuck_ = false;   // 18.8.1: DEN taken away and given again
            }
        } else if (offset == Wcr::reg.offset) {
            if ((value & Wcr::dsien) != 0u && !on()) {
                regs_.breach("DSIEN set before CR.EN (18.14.1 steps 14 and 15)");
            }
            if (!regs_.has(Wcr::reg, Wcr::dsien)) {
                abandon_refresh();
            }
            launch();
        } else if (offset == Regs::Pucr::reg.offset) {
            request(value, before);
        } else if (offset == Regs::Vscr::reg.offset) {
            if ((value & Regs::Vscr::ur) != 0u && !on()) {
                regs_.breach("an update of the registers in force asked of a disabled host (18.15.2, 18.5.2)");
            }
            shadow(value, shadowing);
        }
        if (pace_.auxiliary_follows && !regs_.has(Regs::Vscr::reg, Regs::Vscr::en)) {
            copy_shadow();
        }
        streaming_changed();
        next_packet();
    }

    uint64_t next() const {
        return std::min({ready_at_, lock_at_, ready_fall_at_, lock_fall_at_, forced_at_, ulps_at_, frame_at_, tail_at_,
                         shadow_at_, scan_at_, link_at_});
    }

    void run() {
        const uint64_t now = SimBus::now();
        if (ready_fall_at_ <= now) {
            ready_fall_at_ = SimBus::never;
            flag(Wisr::rrs, false);
        } else if (lock_fall_at_ <= now) {
            lock_fall_at_ = SimBus::never;
            unlocked();
        } else if (ready_at_ <= now) {
            ready_at_ = ready_fall_at_ = SimBus::never;
            event(Wisr::rrs, Wisr::rrif);
        } else if (lock_at_ <= now) {
            lock_at_ = lock_fall_at_ = SimBus::never;
            event(Wisr::pllls, Wisr::plllif);
        } else if (tail_at_ <= now) {
            tail_at_ = SimBus::never;
            regs_.put(Wisr::reg, (regs_.get(Wisr::reg) | tail_set_) & ~tail_clear_);
            if (tail_ltdcen_) {
                regs_.set(Wcr::reg, Wcr::ltdcen, 0);
                tail_ltdcen_ = false;
            }
        } else if (forced_at_ <= now) {
            forced_at_ = SimBus::never;
            regs_.put(Regs::Isr0::reg, regs_.get(Regs::Isr0::reg) | force0_);
            regs_.put(Isr1::reg, regs_.get(Isr1::reg) | force1_);
            force0_ = force1_ = 0;
        } else if (ulps_at_ <= now) {
            ulps_at_ = SimBus::never;
            ulps_ = ulps_wanted_;
        } else if (shadow_at_ <= now) {
            shadow_at_ = SimBus::never;
            grant();
        } else if (frame_at_ <= now) {
            frame_ends();
        } else if (scan_at_ <= now) {
            tearing_effect();
        } else if (link_at_ <= now) {
            link_at_ = SimBus::never;
            step();
        }
        next_packet();
    }

private:
    // ---- small words -----------------------------------------------------------------

    bool closed() const {
        if (!gate_) {
            regs_.breach("a register reached through the closed clock gate");
        }
        return !gate_;
    }
    uint32_t word(uint32_t offset) const {
        for (const Register& r : Regs::registers) {
            if (r.offset == offset) {
                return regs_.get(r);
            }
        }
        return 0;
    }
    void flag(const Field& f, bool up) { regs_.set(Wisr::reg, f, up ? 1u : 0u); }
    /// A status bit and its flag, `apart` between them: the manual gives
    /// them one event and no order.
    void event(const Field& status_bit, const Field& flag_bit) {
        flag(status_bit, true);
        settle_tail();
        tail_set_ = flag_bit.mask;
        tail_clear_ = 0;
        tail_at_ = SimBus::now() + pace_.apart;
    }
    void settle_tail() {
        if (tail_at_ != SimBus::never) {
            regs_.put(Wisr::reg, (regs_.get(Wisr::reg) | tail_set_) & ~tail_clear_);
            if (tail_ltdcen_) {
                regs_.set(Wcr::reg, Wcr::ltdcen, 0);
                tail_ltdcen_ = false;
            }
            tail_at_ = SimBus::never;
        }
    }
    void error(const Field& f) { regs_.put(Isr1::reg, regs_.get(Isr1::reg) | f.mask); }

    bool on() const { return regs_.has(Regs::Cr::reg, Regs::Cr::en); }
    bool wrapper_on() const { return regs_.has(Wcr::reg, Wcr::dsien); }
    /// What the PLL and the regulator are, and not what a status bit that
    /// has yet to fall still says.
    bool locked() const { return regs_.has(Wisr::reg, Wisr::pllls) && lock_fall_at_ == SimBus::never; }
    bool powered() const { return regs_.has(Wisr::reg, Wisr::rrs) && ready_fall_at_ == SimBus::never; }
    bool commands() const { return regs_.has(Regs::Mcr::reg, Regs::Mcr::cmdm); }
    bool streaming() const {
        return on() && !commands() && (fed_ || regs_.has(Regs::Vmcr::reg, Regs::Vmcr::pge));
    }
    uint8_t lane_count() const { return regs_.has(Regs::Pconfr::reg, Regs::Pconfr::nl) ? 2 : 1; }

    /// 18.12.5: PHI = CLKIN / IDF * 2 * NDIV / (2 * ODF), and an eighth of
    /// it is the lane byte clock. IDF's codes 0 and 1 are both one.
    uint64_t vco_hz() const {
        const uint32_t idf = std::max<uint32_t>(regs_.get(Regs::Wrpcr::reg, Regs::Wrpcr::idf), 1u);
        return static_cast<uint64_t>(pace_.clkin_hz) * 2u * regs_.get(Regs::Wrpcr::reg, Regs::Wrpcr::ndiv) / idf;
    }
    uint64_t lane_bytes(uint64_t n) const {
        const uint64_t bit_hz = vco_hz() >> (1u + regs_.get(Regs::Wrpcr::reg, Regs::Wrpcr::odf));
        return bit_hz == 0u ? 0u : (n * 8u * pace_.core_hz + bit_hz - 1u) / bit_hz;
    }

    // ---- the regulator, the PLL, the enable ----------------------------------------------

    void supply(bool was_powered, bool was_running) {
        const uint64_t now = SimBus::now();
        const bool regen = regs_.has(Regs::Wrpcr::reg, Regs::Wrpcr::regen);
        const bool pllen = regs_.has(Regs::Wrpcr::reg, Regs::Wrpcr::pllen);
        if (regen && !was_powered) {
            ready_at_ = now + pace_.regulator;
        } else if (!regen) {
            ready_at_ = SimBus::never;
            regulator_stops();
        }
        if (pllen && !was_running) {
            const uint32_t idf = regs_.get(Regs::Wrpcr::reg, Regs::Wrpcr::idf);
            const uint32_t ndiv = regs_.get(Regs::Wrpcr::reg, Regs::Wrpcr::ndiv);
            const uint64_t input = pace_.clkin_hz / std::max<uint32_t>(idf, 1u);
            const uint64_t phi = vco_hz() >> (1u + regs_.get(Regs::Wrpcr::reg, Regs::Wrpcr::odf));
            if (idf > 7u || ndiv < 10u || ndiv > 125u || input < 8'000'000u || input > 50'000'000u ||
                vco_hz() < 500'000'000u || vco_hz() > 1'000'000'000u || phi < 31'250'000u || phi > 500'000'000u) {
                regs_.breach("the PLL started outside 18.12.5's ranges");
            }
            if (!powered()) {
                regs_.breach("the PLL started before the regulator is ready (18.14.1 steps 5 and 6)");
            }
            lock_at_ = now + pace_.lock;
        } else if (!pllen) {
            lock_at_ = SimBus::never;
            pll_stops();
        }
    }
    void regulator_stops() {
        if (!powered()) {
            return;
        }
        if (pace_.regulator_fall == 0u) {
            flag(Wisr::rrs, false);
        } else {
            ready_fall_at_ = SimBus::now() + pace_.regulator_fall;
        }
    }
    void pll_stops() {
        if (!locked()) {
            return;
        }
        if (pace_.lock_fall == 0u) {
            unlocked();
        } else {
            lock_fall_at_ = SimBus::now() + pace_.lock_fall;
        }
    }
    void unlocked() {
        flag(Wisr::pllls, false);
        if (pace_.stop_is_unlock) {
            flag(Wisr::plluif, true);
        }
    }
    void started() {
        if (!regs_.has(Regs::Pctlr::reg, Regs::Pctlr::den) || !regs_.has(Regs::Pctlr::reg, Regs::Pctlr::cke)) {
            regs_.breach("the host enabled before the D-PHY and its clock lane (18.14.1 steps 12 to 14)");
        }
        if (!locked()) {
            regs_.breach("the host enabled with the PLL not locked (18.14.1 step 6)");
        }
        if (regs_.get(Regs::Wpcr0::reg, Regs::Wpcr0::uix4) == 0u) {
            regs_.breach("the host enabled with no unit interval (18.14.2)");
        }
        if (regs_.get(Regs::Ccr::reg, Regs::Ccr::txeckdiv) < 2u) {
            regs_.breach("the host enabled with the escape clock stopped (18.15.3)");
        }
        panel.report |= pace_.first_report;
    }
    void wrapper_locks(uint32_t offset, uint32_t value, uint32_t before) {
        const bool frozen = offset == Regs::Wcfgr::reg.offset ||
                            (offset > Regs::Wpcr0::reg.offset && offset <= Regs::Wpcr4::reg.offset);
        if (frozen && value != before && wrapper_on()) {
            regs_.breach("a wrapper configuration changed with DSIEN set (18.16.1, 18.16.7)");
        }
    }
    /// The host under reset: the FIFOs empty, nothing in flight.
    void halt() {
        commands_.clear();
        words_.clear();
        answer_.clear();
        incoming_.clear();
        phase_ = Phase::idle;
        link_at_ = SimBus::never;
        waiting_answers_ = 0;
        abandon_refresh();
    }

    // ---- the lanes (18.15.40, 18.14.9) ----------------------------------------------------

    bool phy_up() const { return powered() && locked() && regs_.has(Regs::Pctlr::reg, Regs::Pctlr::den); }
    uint32_t lanes() const {
        using Psr = Regs::Psr;
        if (!phy_up()) {
            return pace_.idle_lanes_high ? Psr::reg.reset : 0x1400u;
        }
        const bool still = !ulps_ && phase_ != Phase::sending && phase_ != Phase::receiving && !streaming() &&
                           frame_at_ == SimBus::never;
        const bool clock = regs_.has(Regs::Clcr::reg, Regs::Clcr::dpcc) && on();
        uint32_t v = Psr::uanc;
        v |= clock ? 0u : Psr::pssc.mask;
        v |= still ? Psr::pss0 | Psr::pss1 : 0u;
        v |= ulps_ ? 0u : Psr::uan0 | Psr::uan1;
        v |= phase_ == Phase::receiving ? Psr::pd.mask : 0u;
        return v;
    }
    void request(uint32_t value, uint32_t before) {
        using Pucr = Regs::Pucr;
        if ((value & Pucr::urcl) != 0u) {
            regs_.breach("the clock lane sent to ultra-low power while it makes the lane byte clock (18.14.9)");
        }
        if ((value & Pucr::uedl) != 0u && ulps_ && (value & Pucr::urdl) == 0u && (before & Pucr::urdl) != 0u) {
            regs_.breach("the ultra-low-power request taken back before the exit is done (18.14.9 step 4)");
        }
        const bool enter = (value & Pucr::urdl) != 0u && (value & Pucr::uedl) == 0u;
        const bool leave = (value & Pucr::uedl) != 0u;
        if (enter != ulps_ && (enter || leave)) {
            ulps_wanted_ = enter;
            ulps_at_ = SimBus::now() + pace_.ulps;
        }
    }

    // ---- the generic interface (18.7) -----------------------------------------------------

    enum class Phase : uint8_t {
        idle,
        stalled,     // a packet taken in video mode, with no stream to carry it
        sending,
        turning,     // the bus given to the panel, or the wait before it
        receiving,
        holding,     // a peripheral response counter runs (18.8.2)
    };

    static bool is_long(uint8_t type) { return type == 0x29 || type == 0x39; }
    static bool is_read(uint8_t type) { return type == 0x04 || type == 0x14 || type == 0x24 || type == 0x06; }

    uint32_t status() const {
        using Gpsr = Regs::Gpsr;
        uint32_t v = commands_.empty() ? Gpsr::cmdfe.mask : 0u;
        v |= commands_.size() >= pace_.command_depth ? Gpsr::cmdff.mask : 0u;
        v |= words_.empty() ? Gpsr::pwrfe.mask : 0u;
        v |= words_.size() >= pace_.payload_depth ? Gpsr::pwrff.mask : 0u;
        v |= answer_.empty() ? Gpsr::prdfe.mask : 0u;
        v |= answer_.size() >= pace_.read_depth ? Gpsr::prdff.mask : 0u;
        v |= waiting_answers_ != 0u && SimBus::now() >= busy_at_ ? Gpsr::rcb.mask : 0u;
        return v;
    }
    void payload(uint32_t value) {
        if (!on()) {
            regs_.breach("a payload given to a disabled host (18.15.2)");
        } else if (words_.size() >= pace_.payload_depth) {
            error(Isr1::gpwre);
        } else {
            words_.push_back(value);
        }
    }
    void header(uint32_t value) {
        if (!on()) {
            regs_.breach("a packet given to a disabled host (18.15.2)");
        } else if (commands_.size() >= pace_.command_depth) {
            error(Isr1::gcwre);
        } else {
            commands_.push_back(value);
            // 18.15.26: RCB from the read command's issue to its whole answer.
            if (is_read(static_cast<uint8_t>(Regs::Ghcr::dt.in(value)))) {
                ++waiting_answers_;
                busy_at_ = SimBus::now() + pace_.busy_late;
            }
        }
    }

    bool in_low_power(uint8_t type) const {
        using Cmcr = Regs::Cmcr;
        if (!commands()) {
            return regs_.has(Regs::Vmcr::reg, Regs::Vmcr::lpce);
        }
        const uint32_t c = regs_.get(Cmcr::reg);
        switch (type) {
            case 0x03: return (c & Cmcr::gsw0tx) != 0u;
            case 0x13: return (c & Cmcr::gsw1tx) != 0u;
            case 0x23: return (c & Cmcr::gsw2tx) != 0u;
            case 0x04: return (c & Cmcr::gsr0tx) != 0u;
            case 0x14: return (c & Cmcr::gsr1tx) != 0u;
            case 0x24: return (c & Cmcr::gsr2tx) != 0u;
            case 0x29: return (c & Cmcr::glwtx) != 0u;
            case 0x05: return (c & Cmcr::dsw0tx) != 0u;
            case 0x15: return (c & Cmcr::dsw1tx) != 0u;
            case 0x06: return (c & Cmcr::dsr0tx) != 0u;
            case 0x39: return (c & Cmcr::dlwtx) != 0u;
            case 0x37: return (c & Cmcr::mrdps) != 0u;
            default: return false;
        }
    }
    /// The time `bytes` take, in lane byte clocks.
    uint64_t duration(uint32_t bytes, bool low_power) const {
        if (low_power) {
            return static_cast<uint64_t>(bytes) * 16u * std::max<uint32_t>(regs_.get(Regs::Ccr::reg, Regs::Ccr::txeckdiv), 1u);
        }
        return (bytes + lane_count() - 1u) / lane_count();
    }
    void after(uint64_t lane_byte_clocks) { link_at_ = SimBus::now() + lane_bytes(lane_byte_clocks); }

    void next_packet() {
        if (phase_ != Phase::idle || commands_.empty() || !phy_up() || !on() || ulps_ || stuck_) {
            return;
        }
        const uint32_t h = commands_.front();
        commands_.pop_front();
        using Ghcr = Regs::Ghcr;
        now_ = {};
        now_.type = static_cast<uint8_t>(Ghcr::dt.in(h));
        now_.channel = static_cast<uint8_t>(Ghcr::vcid.in(h));
        now_.data0 = static_cast<uint8_t>(Ghcr::wclsb.in(h));
        now_.data1 = static_cast<uint8_t>(Ghcr::wcmsb.in(h));
        now_.low_power = in_low_power(now_.type);
        owed_ = is_long(now_.type) ? static_cast<uint32_t>(now_.data0 | (now_.data1 << 8)) : 0u;
        if (!now_.low_power && !regs_.has(Regs::Clcr::reg, Regs::Clcr::dpcc)) {
            regs_.breach("a high-speed packet with the clock lane in low power (18.15.33)");
        }
        phase_ = Phase::stalled;
        spent_ = 0;
        if (commands() || streaming()) {
            send();
        }
    }
    void send() {
        phase_ = Phase::sending;
        const uint64_t first = duration(4, now_.low_power);
        spent_ = first;
        after(first);
    }
    void streaming_changed() {
        if (streaming()) {
            if (frame_at_ == SimBus::never) {
                frame_at_ = SimBus::now() + pace_.frame;
            }
            if (phase_ == Phase::stalled) {
                send();
            }
        } else if (!commands() || !on()) {
            frame_at_ = SimBus::never;
        }
    }
    uint32_t counter(const Register& r, const Field& f) const { return regs_.get(r, f); }

    void step() {
        switch (phase_) {
            case Phase::sending: sent(); break;
            case Phase::turning: turned(); break;
            case Phase::receiving: received(); break;
            case Phase::holding: phase_ = Phase::idle; break;
            default: break;
        }
    }
    void sent() {
        // 18.8.1: the time high speed is active, in units of TOCKDIV.
        const uint64_t limit = static_cast<uint64_t>(counter(Regs::Tccr0::reg, Regs::Tccr0::hstx_tocnt)) *
                               regs_.get(Regs::Ccr::reg, Regs::Ccr::tockdiv);
        if (!now_.low_power && limit != 0u && spent_ > limit) {
            soft_reset(Isr1::tohstx);
            return;
        }
        if (owed_ != 0u) {
            if (words_.empty()) {
                error(Isr1::gptxe);   // table 135: the header before its payload
                phase_ = Phase::idle;
                return;
            }
            const uint32_t w = words_.front();
            words_.pop_front();
            const uint32_t n = std::min<uint32_t>(owed_, 4u);
            for (uint32_t i = 0; i < n; ++i) {
                now_.payload.push_back(static_cast<uint8_t>(w >> (8u * i)));
            }
            now_.padding = n < 4u ? w >> (8u * n) : 0u;
            owed_ -= n;
            const uint64_t more = duration(n, now_.low_power);
            spent_ += more;
            after(more);
            return;
        }
        packets_.push_back(now_);
        panel.take(now_);
        if (is_read(now_.type)) {
            const uint32_t still = commands() ? (now_.low_power ? counter(Regs::Tccr2::reg, Regs::Tccr2::lprd_tocnt)
                                                                : counter(Regs::Tccr1::reg, Regs::Tccr1::hsrd_tocnt))
                                              : 0u;
            phase_ = Phase::turning;
            if (regs_.has(Regs::Pcr::reg, Regs::Pcr::btae) && !panel.mute) {
                link_at_ = SimBus::now() + lane_bytes(still) + pace_.answer;
            }
            return;
        }
        hold(now_.low_power ? counter(Regs::Tccr4::reg, Regs::Tccr4::lpwr_tocnt)
                            : counter(Regs::Tccr3::reg, Regs::Tccr3::hswr_tocnt));
    }
    /// 18.8.2: the link still for a counter's time, in command mode alone.
    void hold(uint32_t lane_byte_clocks) {
        phase_ = Phase::holding;
        after(commands() ? lane_byte_clocks : 0u);
    }
    void turned() {
        regs_.put(Regs::Isr0::reg, regs_.get(Regs::Isr0::reg) | panel.report);
        panel.report = 0;
        if (!regs_.has(Regs::Wcfgr::reg, Regs::Wcfgr::tesrc)) {
            flag(Wisr::teif, true);   // ES0321 2.8.1: every acknowledge taken for a tearing effect
        }
        const std::vector<uint8_t> bytes = panel.answer(now_.data0);
        incoming_.clear();
        for (size_t i = 0; i < bytes.size(); i += 4u) {
            uint32_t w = 0;
            for (size_t b = 0; b < 4u && i + b < bytes.size(); ++b) {
                w |= static_cast<uint32_t>(bytes[i + b]) << (8u * b);
            }
            incoming_.push_back(w);
        }
        phase_ = Phase::receiving;
        spent_ = duration(4, true);
        after(spent_);
    }
    void received() {
        const uint64_t limit = static_cast<uint64_t>(counter(Regs::Tccr0::reg, Regs::Tccr0::lprx_tocnt)) *
                               regs_.get(Regs::Ccr::reg, Regs::Ccr::tockdiv);
        if (limit != 0u && spent_ > limit) {
            soft_reset(Isr1::tolprx);
            stuck_ = true;
            return;
        }
        if (!incoming_.empty()) {
            if (answer_.size() >= pace_.read_depth) {
                error(Isr1::gprxe);
            } else {
                answer_.push_back(incoming_.front());
            }
            incoming_.pop_front();
            const uint64_t more = duration(4, true);
            spent_ += more;
            after(more);
            return;
        }
        --waiting_answers_;   // the entire response is in the FIFO
        hold(counter(Regs::Tccr5::reg, Regs::Tccr5::bta_tocnt));
    }
    /// 18.8.1: "an internal soft reset is generated to the DSI Host".
    void soft_reset(const Field& f) {
        halt();
        error(f);
    }

    // ---- a refresh, a video frame, the tearing effect (18.6) ---------------------------------

    void launch() {
        if (!regs_.has(Wcr::reg, Wcr::ltdcen) || !regs_.has(Regs::Wcfgr::reg, Regs::Wcfgr::dsim) || !wrapper_on() ||
            !on() || !fed_ || tail_ltdcen_) {
            return;
        }
        if (!commands()) {
            regs_.breach("a refresh with MCR.CMDM clear (18.6)");
        }
        if (frame_at_ != SimBus::never) {
            return;
        }
        if (regs_.get(Regs::Lcolcr::reg, Regs::Lcolcr::colc) != regs_.get(Regs::Wcfgr::reg, Regs::Wcfgr::colmux)) {
            regs_.breach("a refresh with COLC and COLMUX apart (18.14.5)");
        }
        if (regs_.get(Regs::Lccr::reg) == 0u) {
            regs_.breach("a refresh with no pixels in a command (18.6)");
        }
        flag(Wisr::busy, true);
        frame_at_ = SimBus::now() + pace_.frame;
    }
    void frame_ends() {
        frame_at_ = SimBus::never;
        if (!commands()) {
            if (regs_.has(Regs::Vscr::reg, Regs::Vscr::ur)) {
                grant();   // 18.5.2: at the end of the frame
            }
            streaming_changed();
            return;
        }
        ++refreshes_;
        // 18.6: a memory_write_start of CMDSIZE pixels, then
        // memory_write_continue until the last.
        const bool low = in_low_power(0x39);
        uint32_t left = static_cast<uint32_t>(SimDsiPanel::width) * SimDsiPanel::height;
        for (uint8_t command = 0x2C; left != 0u; command = 0x3C) {
            const uint32_t n = std::min(left, std::max(regs_.get(Regs::Lccr::reg), 1u));
            writes_.push_back({command, n, low});
            left -= n;
        }
        if (pixel_ != nullptr) {
            for (uint32_t y = 0; y < SimDsiPanel::height; ++y) {
                for (uint32_t x = 0; x < SimDsiPanel::width; ++x) {
                    panel.memory[y * SimDsiPanel::width + x] = pixel_(x, y);
                }
            }
        }
        settle_tail();
        if (pace_.flag_first) {
            flag(Wisr::erif, true);
            tail_set_ = 0;
            tail_clear_ = Wisr::busy.mask;
            tail_ltdcen_ = true;
        } else {
            regs_.set(Wcr::reg, Wcr::ltdcen, 0);
            flag(Wisr::busy, false);
            tail_set_ = Wisr::erif.mask;
            tail_clear_ = 0;
        }
        tail_at_ = SimBus::now() + pace_.apart;
    }
    void abandon_refresh() {
        settle_tail();
        if (commands()) {
            frame_at_ = SimBus::never;
        }
        flag(Wisr::busy, false);
        regs_.set(Wcr::reg, Wcr::ltdcen, 0);
    }
    /// The panel's own scan: a pulse a frame with TEON sent, on the pin.
    void tearing_effect() {
        te_ = !te_;
        scan_at_ = SimBus::now() + (te_ ? pace_.pulse : pace_.scan - pace_.pulse);
        pulses_ += te_ && panel.tearing ? 1u : 0u;
        const bool falling = regs_.has(Regs::Wcfgr::reg, Regs::Wcfgr::tepol);
        if (!panel.tearing || !regs_.has(Regs::Wcfgr::reg, Regs::Wcfgr::tesrc) || !wrapper_on() || te_ == falling) {
            return;
        }
        flag(Wisr::teif, true);
        if (regs_.has(Regs::Wcfgr::reg, Regs::Wcfgr::ar)) {
            regs_.set(Wcr::reg, Wcr::ltdcen, 1);
            launch();
        }
    }

    // ---- the shadow registers (18.5.2) -----------------------------------------------------

    void shadow(uint32_t value, bool shadowing) {
        shadow_at_ = SimBus::never;
        if ((value & Regs::Vscr::ur) == 0u) {
            return;
        }
        if (!shadowing) {
            if (lost_ != 0u) {
                --lost_;   // ES0321 2.8.3: it waits for the next frame's end
            } else {
                shadow_at_ = SimBus::now() + pace_.forced;
            }
        }
    }
    void grant() {
        copy_shadow();
        regs_.set(Regs::Vscr::reg, Regs::Vscr::ur, 0);
    }
    void copy_shadow() {
        const auto same = [this](const Register& to, const Register& from) { regs_.put(to, regs_.get(from)); };
        same(Regs::Lcvcidr::reg, Regs::Lvcidr::reg);
        same(Regs::Lcccr::reg, Regs::Lcolcr::reg);
        same(Regs::Lpmccr::reg, Regs::Lpmcr::reg);
        same(Regs::Vpccr::reg, Regs::Vpcr::reg);
        same(Regs::Vcccr::reg, Regs::Vccr::reg);
        same(Regs::Vnpccr::reg, Regs::Vnpcr::reg);
        same(Regs::Vhsaccr::reg, Regs::Vhsacr::reg);
        same(Regs::Vhbpccr::reg, Regs::Vhbpcr::reg);
        same(Regs::Vlccr::reg, Regs::Vlcr::reg);
        same(Regs::Vvsaccr::reg, Regs::Vvsacr::reg);
        same(Regs::Vvbpccr::reg, Regs::Vvbpcr::reg);
        same(Regs::Vvfpccr::reg, Regs::Vvfpcr::reg);
        same(Regs::Vvaccr::reg, Regs::Vvacr::reg);
        // 18.15.51: VMCR's enables, six places lower.
        const uint32_t m = regs_.get(Regs::Vmcr::reg);
        regs_.put(Regs::Vmccr::reg, (m & 3u) | ((m >> 6) & 0x3FCu));
    }

    SimRegisters regs_{Regs::block, "DSI"};
    SimDsiPace pace_{};
    bool gate_ = false;
    bool fed_ = false;
    uint32_t (*pixel_)(uint32_t, uint32_t) = nullptr;

    uint64_t ready_at_ = SimBus::never;
    uint64_t lock_at_ = SimBus::never;
    uint64_t ready_fall_at_ = SimBus::never;
    uint64_t lock_fall_at_ = SimBus::never;
    uint64_t forced_at_ = SimBus::never;
    uint64_t ulps_at_ = SimBus::never;
    uint64_t frame_at_ = SimBus::never;
    uint64_t tail_at_ = SimBus::never;
    uint64_t shadow_at_ = SimBus::never;
    uint64_t scan_at_ = SimBus::never;
    uint64_t link_at_ = SimBus::never;

    uint32_t tail_set_ = 0;
    uint32_t tail_clear_ = 0;
    bool tail_ltdcen_ = false;
    uint32_t force0_ = 0;
    uint32_t force1_ = 0;
    bool ulps_ = false;
    bool ulps_wanted_ = false;
    bool stuck_ = false;
    bool te_ = false;
    uint8_t lost_ = 0;

    Phase phase_ = Phase::idle;
    std::deque<uint32_t> commands_{};
    std::deque<uint32_t> words_{};
    std::deque<uint32_t> answer_{};
    std::deque<uint32_t> incoming_{};
    SimDsiPacket now_{};
    uint32_t owed_ = 0;
    uint64_t spent_ = 0;
    uint32_t waiting_answers_ = 0;
    uint64_t busy_at_ = 0;

    std::vector<SimDsiPacket> packets_{};
    std::vector<SimDsiMemoryWrite> writes_{};
    uint32_t refreshes_ = 0;
    uint32_t pulses_ = 0;
};

/// The chip's table: one DSI Host, on a line of its own.
struct SimDsi : SimChip {
    static constexpr bool present = true;
    static inline SimDsiV1 block{};

    static auto& regs() { return block.block; }
    static constexpr uint8_t irq() { return 7; }

    static void clock(bool on) {
        SimBus::idle();
        block.gate(on);
    }
    static bool clock() {
        SimBus::idle();
        return block.gate();
    }
    static void reset() {
        clock(true);
        SimBus::idle();
        block.reset();
    }

    /// The machine at time zero, the panel asleep and the LTDC stopped.
    static void power(const SimPace& pace = {}, const SimDsiPace& link = {}) {
        SimChip::reset(pace);
        block.power(link);
        SimBus::attach(block, &block.block, sizeof block.block);
        SimBus::wire(irq(), [](const void* m) { return static_cast<const SimDsiV1*>(m)->raised(); }, &block);
    }
};

static_assert(SimDevice<SimDsiV1>);
static_assert(DsiV1Chip<SimDsi>);

} // namespace brio
