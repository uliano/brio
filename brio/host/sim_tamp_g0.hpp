/*
 * sim_tamp_g0.hpp
 *
 * ST's tamper and backup block, TAMP, made of RAM (RM0444 chapter 31,
 * RM0481 chapter 52), a template over its description as the clock's model
 * is; and the tables that put brio/st/rtc_v2.hpp and brio/st/tamp_g0.hpp on
 * a chip made of RAM, one shape for each way the families wire the two
 * blocks:
 *
 *   SimRtcF4   version 2, three EXTI lines that latch, as the STM32F4
 *   SimRtcG0   version 3 and TAMP, direct lines on one vector, the STM32G0's
 *   SimRtcG4   the same blocks, three lines that latch, the STM32G4's
 *   SimRtcH5   the STM32H5's pair, two direct lines on two vectors
 *
 *     using Rtc = brio::RtcV2<brio::SimRtcG0>;
 *     using Tamp = brio::TampG0<brio::SimRtcG0>;
 *     brio::SimRtcG0::power({.access = 8}, 8'000'000);    // time zero, the gate shut
 *     brio::SimRtcG0::gate(true);
 *
 * What the TAMP model does: an armed input runs the detector of
 * brio/host/sim_rtc_v2.hpp; an internal tamper is the calendar's overflow
 * (ITAMP5) or a test's internal_event(). Its flag stands at once for an edge
 * or an internal source, three ck_apre later with the filter or with a
 * timestamp asked (31.3.4). An event erases the backup registers but where
 * its no-erase or its mask says otherwise; on the STM32H5 one in the
 * potential mode blocks them. While a flag stands, or BKBLOCK, they read 0
 * and take nothing. On the STM32H5 an erase takes SRAM2 too, one AHB clock a
 * word (RM0481 6.3.4), and "the device secrets access is blocked when erase
 * is ongoing" (table 569): the backup registers read 0 and take nothing for
 * those 16384 clocks. That they stay blocked for the whole of SRAM2's erase is
 * the manual's reading, not a measurement. No key: DBP alone guards the
 * block.
 *
 * It reports as a breach, beside what the description forbids, an input
 * masked with its interrupt on or without the filter (31.3.4).
 *
 * What it does not do: the active tampers and the secure and privileged
 * configuration, whose registers hold what is written and no more; SRAM2
 * and the other secrets themselves, of whose erase there is the time alone.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <utility>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "host/sim_rtc_v2.hpp"
#include "st/regs/tamp_g0.hpp"
#include "st/regs/tamp_h5.hpp"
#include "st/rtc_v2.hpp"
#include "st/tamp_g0.hpp"

namespace brio {

template <typename R, typename Clock>
class SimTampG0 : public SimRtcPeer {
public:
    using Regs = R;
    static constexpr bool h5 = requires { typename R::Cr3; };
    static constexpr uint8_t inputs = h5 ? 8 : 3;
    static constexpr uint32_t input_bits = (1u << inputs) - 1u;

    SimTampG0(const char* name, Clock& clock) : clock_(&clock), regs_(R::block, name) {}
    SimTampG0(const SimTampG0&) = delete;
    SimTampG0& operator=(const SimTampG0&) = delete;

    typename R::template Block<SimWord> block{};
    std::array<SimTamperInput, inputs> input{};

    void domain_reset() {
        regs_.reset();
        falling_ = 0;
        falling_at_ = SimBus::never;
        due_ = {};
        waiting_ = 0;
        erased_at_ = 0;
        for (SimTamperInput& i : input) {
            i.disable();
        }
    }

    uint32_t flags() const { return regs_.get(R::Sr::reg); }
    uint32_t raised() const { return flags() & regs_.get(R::Ier::reg); }

    /// Whether an erase runs: SRAMBUSY of the STM32H5's RAMCFG, for SRAM2.
    bool erasing() const { return SimBus::now() < erased_at_; }

    /// Internal tamper `y` happens.
    void internal_event(uint8_t y) {
        const uint32_t bit = 1u << (15u + y);
        if ((regs_.get(R::Cr1::reg) & bit) == 0u || ((flags() | waiting_) & bit) != 0u) {
            return;
        }
        clock_->tamper_event();
        happen(bit, clock_->tampts() ? 3u : 0u);
    }

    void calendar_overflow() override { internal_event(5); }
    void rtcclk_edge() override {
        const uint32_t on = regs_.get(R::Cr1::reg) & input_bits;
        for (uint8_t i = 0; i < inputs; ++i) {
            const uint32_t bit = 1u << i;
            if ((on & bit) == 0u) {
                input[i].disable();
                continue;
            }
            using F = typename R::Fltcr;
            const uint32_t f = regs_.get(F::reg);
            const uint32_t filter = F::tampflt.in(f);
            const uint32_t cr2 = regs_.get(R::Cr2::reg);
            const bool active = input[i].edge(filter, F::tampfreq.in(f), (f & F::tamppudis) == 0u,
                                              (cr2 & (bit << 24)) != 0u, clock_->edges());
            if (!active || ((flags() | waiting_) & bit) != 0u) {
                continue;
            }
            if (i < 3u && (cr2 & (bit << 16)) != 0u) {
                continue;   // masked: a trigger for a timer, no flag and no erase
            }
            clock_->tamper_event();
            happen(bit, filter != 0u || clock_->tampts() ? 3u : 0u);
        }
    }
    void ck_apre_tick() override {
        for (uint8_t i = 0; i < 32u; ++i) {
            if (due_[i] != 0u && --due_[i] == 0u) {
                waiting_ &= ~(1u << i);
                raise(1u << i);
            }
        }
    }

    // ---- the bus's ends -----------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (offset == R::Misr::reg.offset) {
            return raised();
        }
        if (offset >= R::Bkpr::reg.offset && shut()) {
            return 0;
        }
        return regs_.software_read(offset);
    }
    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!clock_->gate()) {
            return;
        }
        if (offset >= R::Bkpr::reg.offset) {
            if (!shut()) {
                regs_.software_write(offset, value, bytes);
            }
            return;
        }
        if constexpr (h5) {
            if (offset == R::Count1r::reg.offset) {
                const uint32_t n = regs_.get(R::Count1r::reg);
                regs_.put(R::Count1r::reg, n == 0xFFFF'FFFFu ? n : n + 1u);
                return;
            }
        }
        regs_.software_write(offset, value, bytes);
        if (offset == R::Scr::reg.offset) {
            const uint32_t bits = value & flags();
            if (bits != 0u) {
                falling_ |= bits;
                falling_at_ = SimBus::now() + 4u;
            }
        }
        if constexpr (h5) {
            if (offset == R::Cr2::reg.offset && (value & R::Cr2::bkerase) != 0u) {
                erase();
                regs_.set(R::Cr2::reg, R::Cr2::bkerase, 0);
            }
        }
        const uint32_t masked = (regs_.get(R::Cr2::reg) >> 16) & 7u;
        const uint32_t on = regs_.get(R::Cr1::reg) & 7u;
        if ((masked & on & regs_.get(R::Ier::reg)) != 0u) {
            regs_.breach("a masked tamper with its interrupt enabled");
        }
        if ((masked & on) != 0u && regs_.get(R::Fltcr::reg, R::Fltcr::tampflt) == 0u) {
            regs_.breach("a tamper masked without the filter");
        }
    }
    uint64_t next() const { return falling_at_; }
    void run() {
        falling_at_ = SimBus::never;
        regs_.put(R::Sr::reg, flags() & ~std::exchange(falling_, 0u));
    }

private:
    bool shut() const {
        if constexpr (h5) {
            if (regs_.has(R::Cr2::reg, R::Cr2::bkblock)) {
                return true;
            }
        }
        return flags() != 0u || erasing();
    }
    void happen(uint32_t bit, uint8_t delay) {
        if (delay == 0u) {
            raise(bit);
        } else {
            waiting_ |= bit;
            due_[static_cast<size_t>(__builtin_ctz(bit))] = delay;
        }
    }
    void raise(uint32_t bit) {
        falling_ &= ~bit;
        regs_.put(R::Sr::reg, flags() | bit);
        bool kept = false;
        if (bit <= input_bits) {
            kept = (regs_.get(R::Cr2::reg) & bit) != 0u;   // TAMPxNOER, or TAMPxPOM
        } else if constexpr (h5) {
            kept = (regs_.get(R::Cr3::reg) & (bit >> 16)) != 0u;
        }
        if (!kept) {
            erase();
        }
    }
    void erase() {
        for (uint8_t n = 0; n < R::Bkpr::reg.repeat.count; ++n) {
            regs_.put(R::Bkpr::reg, 0, n);
        }
        if constexpr (h5) {
            erased_at_ = SimBus::now() + sram2_words;
        }
    }

    static constexpr uint32_t sram2_words = 0x1'0000u / 4u;   ///< the STM32H562's 64 Kbytes

    Clock* clock_;
    SimRegisters regs_;
    std::array<uint8_t, 32> due_{};
    uint32_t waiting_ = 0;
    uint64_t erased_at_ = 0;
    uint32_t falling_ = 0;
    uint64_t falling_at_ = SimBus::never;
};

// =============================================================================
// The machines
// =============================================================================

/// The EXTI between the two blocks and the interrupt controller: a line
/// that latches takes the rise of its sources and keeps it until software
/// clears it, a direct one passes their level.
struct SimRtcExti {
    struct Line {
        bool open = false;
        bool pending = false;
        bool level = false;
        bool (*source)() = nullptr;
    };
    std::array<Line, 3> line{};

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return SimBus::never; }
    void run() {}

    void sample() {
        for (Line& l : line) {
            const bool up = l.source != nullptr && l.source();
            l.pending = l.pending || (up && !l.level);
            l.level = up;
        }
    }
};

/// What the four tables have in common. `Shape` states the descriptions, the
/// lines and whether they latch.
template <typename Shape>
struct SimRtcTable : SimChip {
    using RtcRegs = typename Shape::Rtc;
    using Model = SimRtcV2<RtcRegs>;
    static inline Model rtc{"RTC"};
    static inline SimRtcExti exti{};

    static typename RtcRegs::template Block<SimWord>& rtc_regs() { return rtc.block; }
    static constexpr uint8_t rtc_alarm_irq = Shape::alarm_irq;
    static constexpr uint8_t rtc_wakeup_irq = Shape::wakeup_irq;
    static constexpr uint8_t rtc_stamp_irq = Shape::stamp_irq;
    static constexpr uint8_t rtc_alarm_line = 0;
    static constexpr uint8_t rtc_wakeup_line = Shape::latched ? 1 : 0;
    static constexpr uint8_t rtc_stamp_line = Shape::latched ? 2 : 0;
    static constexpr bool rtc_line_latched = Shape::latched;
    static void rtc_line_open(uint8_t line) {
        SimBus::idle();
        exti.line[line].open = true;
    }
    static bool rtc_line_is_open(uint8_t line) {
        SimBus::idle();
        return exti.line[line].open;
    }
    static void rtc_line_clear(uint8_t line) {
        SimBus::idle();
        exti.sample();
        exti.line[line].pending = false;
    }
    static constexpr bool rtc_shadow_sound = Shape::shadow_sound;
    static constexpr bool rtc_stamp_off_raises = Shape::h5;
    static bool rtc_debug_freeze() { return frozen; }
    static void rtc_debug_freeze(bool on) { frozen = on; }
    static inline bool frozen = false;
    /// Version 2's.
    static constexpr uint8_t rtc_tamper_inputs = 2;
    static constexpr bool rtc_has_second_pad = false;
    static constexpr uint8_t rtc_backup_count = 20;
    /// The STM32H5's.
    static constexpr bool rtc_out2_on_pb2 = true;
    static constexpr bool rtc_out2_first_pad = false;

    /// The power control's gate, as a program opens and shuts it.
    static void gate(bool on) {
        SimBus::idle();
        rtc.gate(on);
    }

protected:
    /// One of the block's lines through the EXTI to its vector.
    template <uint8_t line, uint32_t flags>
    static void wire(uint8_t irq) {
        exti.line[line].source = [] { return raised(line, flags); };
        SimBus::wire(irq, [](const void*) {
            exti.sample();
            const SimRtcExti::Line& l = exti.line[line];
            return l.open && (Shape::latched ? l.pending : l.level);
        }, &exti);
    }
    static bool raised(uint8_t line, uint32_t flags) {
        if constexpr (requires { typename Shape::Tamp; }) {
            if (line == Shape::tamp_line && Shape::Machine::tamp.raised() != 0u) {
                return true;
            }
        }
        return (rtc.raised() & flags) != 0u;
    }
    static void power_clock(const SimPace& pace, uint32_t core_hz) {
        SimChip::reset(pace);
        exti = {};
        frozen = false;
        rtc.power_on(core_hz);
        SimBus::attach(rtc, &rtc.block, sizeof rtc.block);
        if constexpr (Shape::latched) {
            wire<0, 0x03>(Shape::alarm_irq);
            wire<1, 0x04>(Shape::wakeup_irq);
            wire<2, 0x78>(Shape::stamp_irq);
        } else {
            wire<0, 0x7F>(Shape::alarm_irq);
        }
    }
};

struct SimRtcF4Shape {
    using Rtc = RtcV2Regs;
    static constexpr uint8_t alarm_irq = 41, wakeup_irq = 3, stamp_irq = 2;
    static constexpr bool latched = true, shadow_sound = false, h5 = false;
};
struct SimRtcF4 : SimRtcTable<SimRtcF4Shape> {
    static void power(const SimPace& pace, uint32_t core_hz) {
        power_clock(pace, core_hz);
        rtc.stamp_pad = {'C', 13};
        rtc.tamper[0].pad = {'C', 13};
        rtc.tamper[1].pad = {'A', 0};
    }
};

/// The three machines with a TAMP.
template <typename Shape>
struct SimRtcTampTable : SimRtcTable<Shape> {
    using Base = SimRtcTable<Shape>;
    using TampRegs = typename Shape::Tamp;
    using TampModel = SimTampG0<TampRegs, typename Base::Model>;
    static inline TampModel tamp{"TAMP", Base::rtc};

    static typename TampRegs::template Block<SimWord>& tamp_regs() { return tamp.block; }
    static constexpr uint8_t tamp_irq = Shape::tamp_irq;
    static constexpr uint8_t tamp_line = Shape::tamp_line;
    static constexpr uint8_t tamp_inputs = Shape::h5 ? 0 : 3;
    static constexpr uint32_t tamp_internal = TampRegs::Cr1::reg.defined() & 0xFFFF'0000u;
    static constexpr uint8_t tamp_backup_count = Shape::backups;

    static void power(const SimPace& pace, uint32_t core_hz) {
        Base::power_clock(pace, core_hz);
        tamp.domain_reset();
        Base::rtc.peer = &tamp;
        Base::rtc.stamp_pad = {'C', 13};
        tamp.input[0].pad = {'C', 13};
        tamp.input[1].pad = {'A', 0};
        tamp.input[2].pad = {'B', 3};
        SimBus::attach(tamp, &tamp.block, sizeof tamp.block);
        if constexpr (!Shape::latched) {
            Base::template wire<Shape::tamp_line, 0>(Shape::tamp_irq);
        }
    }
};

struct SimRtcG0;
struct SimRtcG0Shape {
    using Rtc = RtcV3Regs;
    using Tamp = TampG0Regs;
    using Machine = SimRtcG0;
    static constexpr uint8_t alarm_irq = 2, wakeup_irq = 2, stamp_irq = 2, tamp_irq = 2, tamp_line = 1, backups = 5;
    static constexpr bool latched = false, shadow_sound = true, h5 = false;
};
struct SimRtcG0 : SimRtcTampTable<SimRtcG0Shape> {};

struct SimRtcG4;
struct SimRtcG4Shape {
    using Rtc = RtcV3Regs;
    using Tamp = TampG0Regs;
    using Machine = SimRtcG4;
    static constexpr uint8_t alarm_irq = 41, wakeup_irq = 3, stamp_irq = 2, tamp_irq = 2, tamp_line = 2, backups = 32;
    static constexpr bool latched = true, shadow_sound = true, h5 = false;
};
struct SimRtcG4 : SimRtcTampTable<SimRtcG4Shape> {};

struct SimRtcH5;
struct SimRtcH5Shape {
    using Rtc = RtcV3H5Regs;
    using Tamp = TampH5Regs;
    using Machine = SimRtcH5;
    static constexpr uint8_t alarm_irq = 2, wakeup_irq = 2, stamp_irq = 2, tamp_irq = 4, tamp_line = 1, backups = 32;
    static constexpr bool latched = false, shadow_sound = true, h5 = true;
};
struct SimRtcH5 : SimRtcTampTable<SimRtcH5Shape> {};

static_assert(RtcV2Chip<SimRtcF4>);
static_assert(TampG0Chip<SimRtcG0> && TampG0Chip<SimRtcG4> && TampG0Chip<SimRtcH5>);

} // namespace brio
