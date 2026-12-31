/*
 * sim_crs_v1.hpp
 *
 * ST's clock recovery system, version 1, made of RAM: the peripheral that
 * brio/st/crs_v1.hpp drives, with the oscillator it trims and the references it
 * trims against. Beside it SimCrs, the chip's table that puts the driver on
 * it.
 *
 *     using Crs = brio::CrsV1<brio::SimCrs>;
 *     brio::SimCrs::power({.access = 2});               // the machine at time zero
 *     brio::SimCrs::model().oscillator(true);           // the HSI48 runs
 *     brio::SimCrs::model().error_ppm(-12'000);         // 1.2 % slow at the middle trim
 *     brio::SimCrs::model().reference(brio::CrsSync::usb_sof, 1000);
 *     Crs::start({});                                   // the driver, unchanged
 *
 * The model is written from RM0481 chapter 12: the counter of 12.4.4 and
 * figure 63, the four limits and the trimming of 12.4.5, the divider and the
 * polarity of 12.4.3, the flags of 12.7.3. Time is HCLK's; the oscillator's
 * ticks are counted as fractions of it, so what FECAP reads does not depend on
 * HCLK. RELOAD + 1 ticks after a SYNC the counter stands at zero, as 12.4.6
 * asks ("to reach the expected synchronization on the zero value").
 *
 * What the manual leaves open, and the choice made: the counter starts at
 * RELOAD when CEN is set, so the first SYNC, which comes at no particular
 * moment, measures nothing meaningful and may even move the trim; a trim moved
 * in the middle of a period counts from there on.
 *
 * WHAT A TEST CAN BREAK. error_ppm() moves the oscillator, step_ppm() is what
 * one step of TRIM moves it by, wobble(n) moves every SYNC by up to n ticks
 * either way, reference(source, 0) stops a reference, oscillator(false) the
 * HSI48: the counter then stands and no SYNC passes the filter.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description forbids
 * (CFGR written under CEN among it): any access with the clock gate closed; the
 * counter enabled on the reserved source, or with RELOAD not above 128 x FELIM,
 * or with FELIM 0 (12.4.6); a TRIM written under AUTOTRIMEN that is not the one
 * the last read of CR gave, because the write is ignored.
 *
 * Not modelled: the interrupt line, which the driver does not use, and the
 * Stop mode.
 */

#pragma once

#include <math.h>
#include <stdint.h>

#include <algorithm>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/crs_v1.hpp"
#include "st/regs/crs_v1.hpp"

namespace brio {

template <typename R>
class SimCrsV1 {
public:
    using Regs = R;
    using Cr = typename Regs::Cr;
    using Cfgr = typename Regs::Cfgr;
    using Isr = typename Regs::Isr;
    using Icr = typename Regs::Icr;

    SimCrsV1(const char* name, uint32_t hclk_hz) : hclk_hz_(hclk_hz), regs_(Regs::block, name) { power_on(); }
    SimCrsV1(const SimCrsV1&) = delete;
    SimCrsV1& operator=(const SimCrsV1&) = delete;

    /// The registers as the driver sees them.
    typename Regs::template Block<SimWord> block{};

    // ---- the RCC's side --------------------------------------------------------

    void bus_clock(bool on) { gate_ = on; }
    bool bus_clock() const { return gate_; }
    void reset() {
        fold();
        regs_.reset();
        read_trim_ = trim();
        sync_ = software_ = never;
        zero_seen_ = stopped_ = false;
    }
    void oscillator(bool on) {
        fold();
        oscillator_ = on;
    }
    bool oscillator() const { return oscillator_; }
    void power_on() {
        gate_ = oscillator_ = false;
        error_ = 0;
        step_ = 1100e-6;
        wobble_ = 0;
        draw_ = first_draw;
        for (double& hz : reference_) {
            hz = 0;
        }
        ticks_ = mark_ = 0;
        reset();
    }

    // ---- what a test sets ----------------------------------------------------------

    void error_ppm(double ppm) {
        fold();
        error_ = ppm * 1e-6;
    }
    void step_ppm(double ppm) {
        fold();
        step_ = ppm * 1e-6;
    }
    void wobble(uint32_t ticks) { wobble_ = ticks; }
    void reference(CrsSync source, double hz) {
        reference_[static_cast<uint8_t>(source) & 3u] = hz;
        plan();
    }
    /// The oscillator's rate, in Hz.
    double hz() const {
        return oscillator_ ? 48e6 * (1.0 + error_ + (static_cast<double>(trim()) - middle) * step_) : 0.0;
    }
    uint32_t trim() const { return regs_.get(Cr::reg, Cr::trim); }

    // ---- the bus's side ------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (!open("read")) {
            return 0;
        }
        if (offset == Cr::reg.offset) {
            read_trim_ = trim();
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!open("written")) {
            return;
        }
        if (offset == Cr::reg.offset) {
            control(value, bytes);
            return;
        }
        regs_.software_write(offset, value, bytes);
        if (offset == Icr::reg.offset) {
            uint32_t isr = regs_.get(Isr::reg);
            isr &= ~((value & Icr::syncokc) != 0u ? Isr::syncokf.mask : 0u);
            isr &= ~((value & Icr::syncwarnc) != 0u ? Isr::syncwarnf.mask : 0u);
            isr &= ~((value & Icr::errc) != 0u ? Isr::errf | Isr::syncerr | Isr::syncmiss | Isr::trimovf : 0u);
            isr &= ~((value & Icr::esyncc) != 0u ? Isr::esyncf.mask : 0u);
            regs_.put(Isr::reg, isr);
            regs_.put(Icr::reg, 0);
        }
    }

    uint64_t next() const {
        const double t = std::min({sync_at(), zero_at(), miss_at()});
        return t >= never ? SimBus::never : static_cast<uint64_t>(ceil(t));
    }
    void run() {
        const double now = static_cast<double>(SimBus::now());
        for (;;) {
            const double s = sync_at();
            const double z = zero_at();
            const double m = miss_at();
            const double t = std::min({s, z, m});
            if (t > now) {
                return;
            }
            fold(t);
            if (t == z) {
                zero_seen_ = true;
                regs_.set(Isr::reg, Isr::esyncf, 1);
            } else if (t == m) {
                stopped_ = true;
                regs_.set(Isr::reg, Isr::syncmiss, 1);
                regs_.set(Isr::reg, Isr::errf, 1);
            } else {
                if (t == software_) {
                    software_ = never;
                    regs_.set(Cr::reg, Cr::swsync, 0);
                } else {
                    plan();
                }
                sync();
            }
        }
    }

private:
    static constexpr double never = 1e30;
    static constexpr double middle = static_cast<double>(Cr::trim.in(Cr::reg.reset));

    bool counting() const { return regs_.has(Cr::reg, Cr::cen); }
    uint32_t outrange() const { return 128u * regs_.get(Cfgr::reg, Cfgr::felim); }
    double expected() const { return regs_.get(Cfgr::reg, Cfgr::reload) + 1.0; }

    /// The ticks counted up to `t`, at the rate that held until then.
    void fold(double t) {
        if (counting() && t > mark_) {
            ticks_ += (t - mark_) * hz() / hclk_hz_;
        }
        mark_ = t;
    }
    void fold() { fold(std::max(static_cast<double>(SimBus::now()), mark_)); }
    double when(double ticks) const {
        const double rate = hz();
        return rate > 0.0 ? std::max(mark_, mark_ + (ticks - ticks_) * hclk_hz_ / rate) : never;
    }
    double zero_at() const { return counting() && !zero_seen_ ? when(expected()) : never; }
    double miss_at() const { return counting() && zero_seen_ && !stopped_ ? when(expected() + outrange()) : never; }
    double sync_at() const { return counting() && oscillator_ ? std::min(sync_, software_) : never; }

    /// The next SYNC of the selected reference, after its divider, whose count
    /// starts where the counter was enabled.
    void plan() {
        const double hz = reference_[regs_.get(Cfgr::reg, Cfgr::syncsrc)];
        if (!counting() || hz <= 0.0) {
            sync_ = never;
            return;
        }
        const double edge = hclk_hz_ / hz;
        const double phase = regs_.has(Cfgr::reg, Cfgr::syncpol) ? 0.5 : 0.0;
        if (edge_ < 0.0) {
            edge_ = ceil(static_cast<double>(SimBus::now()) / edge - phase);
        }
        edge_ += static_cast<double>(1u << regs_.get(Cfgr::reg, Cfgr::syncdiv));
        sync_ = (edge_ + phase) * edge;
        if (wobble_ != 0u) {
            draw_ ^= draw_ << 13;
            draw_ ^= draw_ >> 17;
            draw_ ^= draw_ << 5;
            sync_ += (static_cast<double>(draw_ % (2u * wobble_ + 1u)) - wobble_) * hclk_hz_ / 48e6;
        }
    }

    void sync() {
        const double off = floor(ticks_) - expected();
        const bool below = off < 0.0;
        const uint32_t error = stopped_ ? outrange() : static_cast<uint32_t>(below ? -off : off);
        const uint32_t limit = regs_.get(Cfgr::reg, Cfgr::felim);
        regs_.set(Isr::reg, Isr::fecap, error);
        regs_.set(Isr::reg, Isr::fedir, below ? 1 : 0);
        uint32_t steps = 0;
        if (error < 3u * limit) {
            regs_.set(Isr::reg, Isr::syncokf, 1);
            steps = error < limit ? 0u : 1u;
        } else if (error < outrange()) {
            regs_.set(Isr::reg, Isr::syncwarnf, 1);
            steps = 2;
        } else if (below) {
            regs_.set(Isr::reg, Isr::syncerr, 1);
            regs_.set(Isr::reg, Isr::errf, 1);
        }
        if (regs_.has(Cr::reg, Cr::autotrimen) && steps != 0u) {
            const uint32_t held = trim();
            const uint32_t top = Cr::trim.in(Cr::trim.mask);
            const bool over = below ? held + steps > top : held < steps;
            regs_.set(Cr::reg, Cr::trim, over ? (below ? top : 0u) : (below ? held + steps : held - steps));
            if (over) {
                regs_.set(Isr::reg, Isr::trimovf, 1);
                regs_.set(Isr::reg, Isr::errf, 1);
            }
        }
        ticks_ = 0;
        zero_seen_ = stopped_ = false;
    }

    void control(uint32_t value, uint8_t bytes) {
        fold();
        const bool was = counting();
        if (regs_.has(Cr::reg, Cr::autotrimen)) {
            if (Cr::trim.in(value) != read_trim_) {
                regs_.breach("TRIM written under AUTOTRIMEN, which ignores it (12.7.1)");
            }
            value = (value & ~Cr::trim.mask) | Cr::trim.of(trim());
        }
        regs_.software_write(Cr::reg.offset, value, bytes);
        if ((value & Cr::swsync) != 0u) {
            if (counting()) {
                software_ = static_cast<double>(SimBus::now()) + 3.0 * hclk_hz_ / 48e6;   // the filter's three samples
            } else {
                regs_.set(Cr::reg, Cr::swsync, 0);
            }
        }
        if (!was && counting()) {
            const uint32_t limit = regs_.get(Cfgr::reg, Cfgr::felim);
            if (limit == 0u || regs_.get(Cfgr::reg, Cfgr::reload) <= outrange()) {
                regs_.breach("the counter enabled with RELOAD not above 128 x FELIM, or FELIM 0 (12.4.6)");
            }
            if (regs_.get(Cfgr::reg, Cfgr::syncsrc) == 3u) {
                regs_.breach("the counter enabled on the reserved SYNC source (table 127)");
            }
            ticks_ = 0;
            zero_seen_ = stopped_ = false;
            edge_ = -1.0;
            plan();
        } else if (!counting()) {
            sync_ = software_ = never;
        }
    }

    bool open(const char* how) {
        if (!gate_) {
            regs_.breach(std::string(how) + " with the bus clock closed");
        }
        return gate_;
    }

    const double hclk_hz_;
    SimRegisters regs_;
    bool gate_ = false;
    bool oscillator_ = false;
    double error_ = 0;
    double step_ = 1100e-6;
    uint32_t wobble_ = 0;
    double reference_[4]{};
    double ticks_ = 0;         // the oscillator's, since the counter's last reload
    double mark_ = 0;          // when ticks_ was counted
    double sync_ = never;      // the reference's next SYNC, and the software's
    double software_ = never;
    double edge_ = -1.0;       // the reference's edge the next SYNC is, from time zero
    bool zero_seen_ = false;
    bool stopped_ = false;
    uint32_t read_trim_ = 0;   // the TRIM the last read of CR gave
    static constexpr uint32_t first_draw = 0x2545'F491u;
    uint32_t draw_ = first_draw;
};

/// A chip with one such block (CrsV1Chip): TRIM as wide as `R` says, and a step
/// of it at most `step_max` ppm.
template <typename R, uint32_t step_max>
struct SimCrsOf : SimChip {
    using Regs = R;
    using Model = SimCrsV1<R>;

    static constexpr uint32_t hclk_hz = 64'000'000;
    static constexpr uint32_t trim_step_max_ppm = step_max;

    static Model& model() { return model_; }

    static typename Regs::template Block<SimWord>& regs() { return model_.block; }
    static void bus_clock(bool on) {
        SimBus::idle();
        model_.bus_clock(on);
    }
    static bool bus_clock() {
        SimBus::idle();
        return model_.bus_clock();
    }
    static void reset() {
        SimBus::idle();
        model_.reset();
    }
    static bool oscillator_ready() {
        SimBus::idle();
        return model_.oscillator();
    }

    /// The machine at time zero, the block on its bus.
    static void power(const SimPace& pace = {}) {
        SimChip::reset(pace);
        model_.power_on();
        SimBus::attach(model_, &model_.block, sizeof model_.block);
    }

private:
    static inline Model model_{"CRS", hclk_hz};
};

using SimCrs = SimCrsOf<CrsV1Regs, 1800>;

static_assert(CrsV1Chip<SimCrs>);

} // namespace brio
