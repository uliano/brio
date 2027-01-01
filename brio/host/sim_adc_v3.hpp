/*
 * sim_adc_v3.hpp
 *
 * ST's ADC, version 3, made of RAM: a model of one converter on the
 * simulated bus (brio/host/sim_bus.hpp), written from the manual (RM0481
 * chapter 28, section numbers below), a model of the registers a block
 * shares, and SimAdc, the simulated chip's table for the driver (AdcV3Chip,
 * brio/st/adc_v3.hpp).
 *
 *     using Adc1 = brio::AdcV3<brio::SimAdc, 1>;
 *     brio::SimAdc::reset({.access = 8});                 // time zero: pads, DMA, three converters
 *     brio::SimAnalog::drive({'A', 4}, 1'650'000);        // PA4 at 1.65 V
 *     ...                                                 // the driver's verbs
 *
 * WHAT IT HAS. The power procedure (Deep-power-down, the regulator and its
 * start-up, the two calibrations, the enable and disable handshakes); the
 * regular group with its sixteen ranks, single, continuous and
 * discontinuous, started by software or by an edge, in normal, bulb and
 * trigger-controlled sampling; the injected group of four, by itself, over
 * a regular conversion or after the regular sequence; the queue of
 * regular data, the overrun and the DMA requests, one-shot and circular; the
 * automatic delay; the oversampler; the offsets, the alignment, the four
 * resolutions; the three watchdogs; differential inputs; the internal
 * sources with their switches and start-ups; every dual mode.
 *
 * TIME is the converter's: half cycles of the ADC clock, which is HCLK
 * divided by CKMODE or the kernel clock divided by PRESC. A conversion
 * starts two ADC cycles after the clock's next edge, three when it stops a
 * regular one (the data sheets give 2 to 3 and 3 to 4), and conversions
 * that follow each other do so with nothing in between (28.4.16).
 *
 * A VOLTAGE is SimAnalog's (brio/host/sim_analog.hpp), in microvolts. A
 * conversion reads it at the END of its sampling, into a capacitor that keeps
 * the last channel's charge:
 * a source of high impedance sampled for too short reads in between. The
 * datum has the converter's own error on it: an offset that the
 * calibration factor removes, exactly when it is the one the calibration
 * found, and a count of noise either way.
 *
 * What is a breach, beside the rules the description carries: a command of
 * ADC_CR given in a state 28.4.6 to 28.4.17 do not allow; a calibration or
 * an enable before the regulator is up, or on a clock outside the limits;
 * a software start with EOC still high; a factor written to a disabled
 * converter; the common block's clock, mode and delay written with a
 * converter enabled; a combination the chapter forbids; a pad converted
 * that is not in analog mode, or that is the negative input of a channel in
 * use (28.4.7's caution); an access with the clock gate closed.
 *
 * TWO CHIPS IN ONE. The STM32H5 and the STM32G4 carry the same registers
 * and differ in two behaviours (RM0481 28.4.26, RM0440 21.4.26), so the
 * model has both ways: three regular data wait to be read on the first and
 * one on the second; the watchdogs compare a datum before its offset on the
 * first and after it on the second. SimAdc is the first, SimAdcSingle the
 * second.
 *
 * MEASURED, where the manual is silent or says otherwise, on an STM32H562RG:
 *  - what a datum tells, it tells when it reaches the register. EOS comes
 *    with the sequence's last datum and not with its conversion, and so does
 *    the fall of ADSTART where that datum ends what a software start began:
 *    a sequence nobody reads keeps ADSTART up;
 *  - the next datum takes up to twelve bus cycles to get there (`advance`),
 *    whatever the converter's clock: EOC falls at a read that leaves one
 *    behind and comes back with it, and a read in between returns that next
 *    datum and leaves it there;
 *  - an overrun (OVRMOD = 0) leaves the first of the three that waited and no
 *    other, EOC falling at its first read; while OVR is up each later
 *    conversion raises EOC over that same datum, and is lost;
 *  - triggered oversampling started by software makes one conversion: ADSTART
 *    stays up, for it falls with EOS, and a second write of it does nothing;
 *  - watchdog 1's filter counts on across a new configuration: only a
 *    conversion inside the window puts the count back to zero;
 *  - interleaved, the master's datum and its flags wait for the slave's, and
 *    the two come up together.
 *
 * What is still open, and what is assumed, the harder case for the driver
 * each time: neither a stop nor a write of EOC empties the queue, and where
 * one datum waits a conversion lost to a standing OVR raises no EOC.
 * What is not modelled is a breach when it is used: the queue of injected
 * contexts (JQDIS = 0), SWTRIG, the gain compensation.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <array>
#include <deque>
#include <string>
#include <utility>

#include "host/sim_analog.hpp"
#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dma.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/adc_v3.hpp"
#include "st/regs/adc_common_v3.hpp"
#include "st/regs/adc_v3.hpp"
#include "util/ring.hpp"

namespace brio {

/// The internal sources of the simulated chip: the reference, and the
/// sensor's line, 760 mV at 30 C and 2.5 mV a degree.
struct SimAdcV3Sources {
    static constexpr uint32_t vrefint_uv = 1'212'000;
    static constexpr uint32_t sensor_uv(int32_t c) { return static_cast<uint32_t>(760'000 + 2'500 * (c - 30)); }
};

/// What a channel of a converter is joined to.
struct SimAdcSource {
    enum class Kind : uint8_t { none, pad, vrefint, temperature, battery, core };
    Kind kind = Kind::none;
    SimPadName pad{};
    SimPadName negative{};   ///< its negative input's pad, where it can be differential
};

/// What a converter of the model is made with.
struct SimAdcFit {
    uint8_t offset_single = 0;         ///< the factor the calibration must find
    uint8_t offset_differential = 0;
    uint32_t regulator = 576;          ///< its start-up, core cycles
    uint8_t stages = 3;                ///< the regular data that wait
    uint8_t advance = 12;              ///< a waiting datum's way to ADC_DR, core cycles
    bool watch_after_offset = false;
    std::array<SimAdcSource, 20> channels{};
};

class SimAdcV3;

/**
 * The registers the converters of one block share, and the clock. A block
 * has one converter or two; the first of two is the master.
 */
class SimAdcCommonV3 {
public:
    using Regs = AdcCommonV3Regs;

    Regs::Block<SimWord> block{};

    explicit SimAdcCommonV3(std::string name) : regs_(Regs::block, std::move(name)) {}

    /// A new block of `count` converters behind a closed gate.
    void power_on(SimAdcV3* first, uint8_t count) {
        converters_ = {first, count};
        gate_ = false;
        kernel_period_ = 1;
        reset();
    }
    void reset() {
        regs_.reset();
        slave_next_ = false;
    }
    void gate(bool on) { gate_ = on; }
    bool gate() const { return gate_; }
    /// The kernel clock's period in core cycles; 0 for a source that stands.
    void kernel(uint32_t period) { kernel_period_ = period; }

    /// The ADC clock's period in core cycles.
    uint32_t period() const {
        constexpr uint8_t sync[4] = {0, 1, 2, 4};
        const uint32_t mode = regs_.get(Regs::Ccr::reg, Regs::Ccr::ckmode);
        return mode != 0u ? sync[mode]
                          : kernel_period_ * adc_presc_divisor(static_cast<AdcPresc>(
                                                 regs_.get(Regs::Ccr::reg, Regs::Ccr::presc)));
    }
    bool awake(const Field& f) const { return regs_.has(Regs::Ccr::reg, f); }
    uint64_t awake_since(const Field& f) const { return since_[f.pos - Regs::Ccr::vrefen.pos]; }

    uint32_t dual() const { return converters_.count < 2u ? 0u : regs_.get(Regs::Ccr::reg, Regs::Ccr::dual); }
    bool regular_simultaneous() const { return dual() == 1u || dual() == 2u || dual() == 6u; }
    bool injected_simultaneous() const { return dual() == 1u || dual() == 3u || dual() == 5u; }
    bool interleaved() const { return dual() == 3u || dual() == 7u; }
    bool alternate() const { return dual() == 2u || dual() == 9u; }
    /// The regular groups, or the injected ones, run as one.
    bool regular_pair() const { return regular_simultaneous() || interleaved(); }
    bool injected_pair() const { return injected_simultaneous() || alternate(); }
    uint32_t delay_half_cycles() const { return 1u + 2u * (regs_.get(Regs::Ccr::reg, Regs::Ccr::delay) + 1u); }
    uint32_t mdma() const { return converters_.count < 2u ? 0u : regs_.get(Regs::Ccr::reg, Regs::Ccr::mdma); }
    bool circular() const { return regs_.has(Regs::Ccr::reg, Regs::Ccr::dmacfg); }

    inline SimAdcV3& master() const;
    inline SimAdcV3& slave() const;
    /// Alternate trigger: whose turn it is, the master's first.
    bool take_turn() {
        slave_next_ = !slave_next_;
        return !slave_next_;
    }
    void first_turn() { slave_next_ = false; }

    /// One request for both data.
    inline bool dma() const;

    // ---- the bus's side -------------------------------------------------------
    inline uint32_t read(uint32_t offset, uint8_t bytes);
    inline void write(uint32_t offset, uint32_t value, uint8_t bytes);
    uint64_t next() const { return SimBus::never; }
    void run() {}

private:
    struct Converters {
        SimAdcV3* first = nullptr;
        uint8_t count = 0;
    };
    SimRegisters regs_;
    Converters converters_{};
    bool gate_ = false;
    bool slave_next_ = false;
    uint32_t kernel_period_ = 1;
    std::array<uint64_t, 3> since_{};
};

/// One converter.
class SimAdcV3 {
public:
    using Regs = AdcV3Regs;
    using Isr = Regs::Isr;
    using Cr = Regs::Cr;
    using Cfgr = Regs::Cfgr;
    using Cfgr2 = Regs::Cfgr2;

    Regs::Block<SimWord> block{};

    /// The clock limits of the simulated data sheet, on a core at `core_hz`.
    static constexpr uint32_t core_hz = 64'000'000;
    static constexpr uint32_t min_hz = 1'000'000;
    static constexpr uint32_t max_hz = 40'000'000;

    explicit SimAdcV3(std::string name) : regs_(Regs::block, std::move(name)) {}

    void power_on(SimAdcCommonV3& common, bool slave, const SimAdcFit& fit) {
        common_ = &common;
        slave_ = slave;
        fit_ = fit;
        reset();
    }
    void reset() {
        regs_.reset();
        regulator_at_ = never;
        calibrated_ = enabled_ = disabled_ = stopped_ = injected_stopped_ = phase_end_ = queued_ = never;
        no_enable_before_ = 0;
        phase_ = Phase::rest;
        on_ = injected_on_ = false;
        rank_ = injected_rank_ = 0;
        group_ = Sum{};
        injected_ = Sum{};
        empty();
        last_ = 0;
        held_ = Held{};
        frozen_ = false;
        outside_ = 0;
        held_uv_ = 0;
        conversions_ = 0;
    }

    /// The interrupt output.
    bool raised() const { return (isr() & regs_.get(Regs::Ier::reg)) != 0u; }
    /// The DMA request: a datum waits, and no overrun blocks it (28.4.26).
    bool dma() const {
        if (common_->mdma() != 0u) {
            return !slave_ && common_->dma();
        }
        return regs_.has(Cfgr::reg, Cfgr::dmaen) && waiting();
    }
    bool waiting() const { return !queue_.empty() && !advancing() && !frozen_ && !regs_.has(Isr::reg, Isr::ovr); }
    uint32_t isr() const { return regs_.get(Isr::reg); }
    bool enabled() const { return regs_.has(Cr::reg, Cr::aden); }
    /// Not even a command standing: the state the common block is written in.
    bool off() const { return (regs_.get(Cr::reg) & Cr::commands) == 0u; }
    /// Conversions made since the reset, aborted ones left out.
    uint32_t conversions() const { return conversions_; }

    /// An edge on the regular trigger input of code `code`, and on the
    /// injected one's.
    void edge(uint8_t code, bool rising) {
        if (!regs_.has(Cfgr::reg, Cfgr::exten) || regs_.get(Cfgr::reg, Cfgr::extsel) != code ||
            (slave_ && common_->regular_pair())) {
            return;
        }
        if (regs_.has(Cfgr2::reg, Cfgr2::smptrig)) {
            if (rising) {
                start(half());
            } else if (phase_ == Phase::sampling && !now_injected_) {
                phase_end_ = std::max(half(), phase_from_);
            }
            return;
        }
        if (selected(regs_.get(Cfgr::reg, Cfgr::exten), rising)) {
            trigger(half());
        }
    }
    void injected_edge(uint8_t code, bool rising) {
        if (!regs_.has(Regs::Jsqr::reg, Regs::Jsqr::jexten) ||
            regs_.get(Regs::Jsqr::reg, Regs::Jsqr::jextsel) != code || (slave_ && common_->injected_pair()) ||
            !selected(regs_.get(Regs::Jsqr::reg, Regs::Jsqr::jexten), rising)) {
            return;
        }
        injected_trigger(half());
    }

    // ---- the bus's side -------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!common_->gate()) {
            regs_.breach("read with its clock gate closed");
            return 0;
        }
        if (offset == Regs::Dr::reg.offset) {
            return take();
        }
        if (bytes != 4u) {
            regs_.breach("read " + std::to_string(bytes) + " bytes wide");
        }
        const uint32_t value = regs_.software_read(offset);
        if (offset == Cr::reg.offset) {
            looked_ = value;
        }
        if (offset >= Regs::Jdr::reg.offset && offset < Regs::Jdr::reg.offset + 16u) {
            regs_.set(Isr::reg, Isr::jeoc, 0);
        }
        return value;
    }
    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!common_->gate()) {
            regs_.breach("written with its clock gate closed");
            return;
        }
        if (offset == Cr::reg.offset) {
            command(value, bytes);
            return;
        }
        if (offset == Regs::Calfact::reg.offset && (!enabled() || running())) {
            regs_.breach("CALFACT written with the converter not enabled and idle");
            return;
        }
        regs_.software_write(offset, value, bytes);
        judge(offset);
        if (offset == Isr::reg.offset) {
            resume();
        }
    }
    uint64_t next() const {
        const uint64_t h =
            std::min({calibrated_, enabled_, disabled_, stopped_, injected_stopped_, phase_end_, queued_});
        // With no clock nothing ends; the queue moves by the bus's.
        return std::min(advance_at_, h == never || common_->period() == 0u ? never : (h + 1u) / 2u);
    }
    void run() {
        if (advance_at_ <= SimBus::now()) {
            advance_at_ = never;
            regs_.set(Isr::reg, Isr::eoc, 1);
            tell(queue_.front());
        }
        if (common_->period() == 0u) {
            return;
        }
        const uint64_t h = half();
        if (calibrated_ <= h) {
            calibrated_ = never;
            const bool d = regs_.has(Cr::reg, Cr::adcaldif);
            regs_.set(Cr::reg, Cr::adcal, 0);
            regs_.set(Regs::Calfact::reg, d ? Regs::Calfact::calfact_d : Regs::Calfact::calfact_s,
                      d ? fit_.offset_differential : fit_.offset_single);
            no_enable_before_ = h + cycles(4);
        }
        if (enabled_ <= h) {
            enabled_ = never;
            regs_.set(Isr::reg, Isr::adrdy, 1);
        }
        if (disabled_ <= h) {
            disabled_ = never;
            regs_.set(Cr::reg, Cr::aden, 0);
            regs_.set(Cr::reg, Cr::addis, 0);
        }
        if (stopped_ <= h) {
            stopped_ = never;
            stop();
        }
        if (injected_stopped_ <= h) {
            injected_stopped_ = never;
            injected_stop();
        }
        if (phase_end_ <= h) {
            const uint64_t t = phase_end_;
            phase_end_ = never;
            phase_over(t);
        }
        if (queued_ <= h && phase_ == Phase::rest) {
            const uint64_t t = queued_;
            queued_ = never;
            on_ = true;
            begin(false, t);
        }
    }

    // ---- what the common block asks -------------------------------------------

    uint16_t take_for_pair() { return take(); }
    /// The interleaved slave's datum is there: the master's comes up with it.
    void release_held() {
        if (!held_.full) {
            return;
        }
        store(std::exchange(held_, Held{}).datum);
    }
    void breach(const std::string& what) const { regs_.breach(what); }

private:
    enum class Phase : uint8_t { rest, sampling, converting };
    /// An oversampler's accumulation (28.4.29).
    struct Sum {
        uint32_t sum = 0;
        uint16_t count = 0;
    };
    /// A regular datum and what travels with it: whether it is its sequence's
    /// last (EOS), and whether what a software start began ends with it
    /// (ADSTART).
    struct Datum {
        uint16_t value = 0;
        bool last = false;
        bool ends = false;
    };
    /// The interleaved master's, until the slave's is converted.
    struct Held {
        Datum datum{};
        bool full = false;
    };
    static constexpr uint64_t never = SimBus::never;

    // ---- time: half cycles of the core, so that half an ADC cycle is whole ------

    static uint64_t half() { return 2u * SimBus::now(); }
    /// ADC cycles, and half cycles, in that unit.
    uint64_t cycles(uint32_t n) const { return uint64_t{2} * n * common_->period(); }
    uint64_t half_cycles(uint32_t n) const { return uint64_t{n} * common_->period(); }
    uint64_t on_edge(uint64_t h) const {
        const uint64_t p = cycles(1);
        return p == 0u ? h : (h + p - 1u) / p * p;
    }

    // ---- the configuration as it counts --------------------------------------------

    /// A slave's sequencing follows its master's (28.4.30).
    bool sequencing(const Field& f) const {
        return (slave_ && common_->dual() != 0u ? common_->master() : *this).regs_.has(Cfgr::reg, f);
    }
    uint32_t group_length() const {
        const SimAdcV3& of = slave_ && common_->dual() != 0u ? common_->master() : *this;
        return of.regs_.get(Cfgr::reg, Cfgr::discnum) + 1u;
    }
    bool software() const {
        return !(slave_ && common_->regular_pair() ? common_->master() : *this).regs_.has(Cfgr::reg, Cfgr::exten);
    }
    bool injected_software() const {
        return !(slave_ && common_->injected_pair() ? common_->master() : *this)
                    .regs_.has(Regs::Jsqr::reg, Regs::Jsqr::jexten);
    }
    bool oversampling(bool injected) const {
        return regs_.has(Cfgr2::reg, injected ? Cfgr2::jovse : Cfgr2::rovse);
    }
    uint32_t ratio() const { return 2u << regs_.get(Cfgr2::reg, Cfgr2::ovsr); }
    static bool selected(uint32_t edges, bool rising) { return (edges & (rising ? 1u : 2u)) != 0u; }
    bool running() const { return (regs_.get(Cr::reg) & (Cr::adstart | Cr::jadstart)) != 0u; }

    uint8_t channel(bool injected) const {
        if (injected) {
            return static_cast<uint8_t>((regs_.get(Regs::Jsqr::reg) >> (Regs::Jsqr::jsq1.pos + 6u * injected_rank_)) &
                                        0x1Fu);
        }
        const uint32_t place = rank_ + 1u;
        const Register* const sqr[4] = {&Regs::Sqr1::reg, &Regs::Sqr2::reg, &Regs::Sqr3::reg, &Regs::Sqr4::reg};
        return static_cast<uint8_t>((regs_.get(*sqr[place / 5u]) >> (6u * (place % 5u))) & 0x1Fu);
    }
    uint32_t sampling(uint8_t ch) const {
        const uint32_t smpr = regs_.get(ch < 10u ? Regs::Smpr1::reg : Regs::Smpr2::reg);
        const uint32_t code = (smpr >> (3u * (ch % 10u))) & 7u;
        return adc_sample_half_cycles(static_cast<AdcSampleTime>(code), regs_.has(Regs::Smpr1::reg, Regs::Smpr1::smpplus));
    }
    AdcRes resolution() const { return static_cast<AdcRes>(regs_.get(Cfgr::reg, Cfgr::res)); }

    // ---- ADC_CR -----------------------------------------------------------------------

    void command(uint32_t value, uint8_t bytes) {
        const uint32_t before = regs_.get(Cr::reg);
        regs_.software_write(Cr::reg.offset, value & ~Cr::commands, bytes);
        const uint32_t power = regs_.get(Cr::reg);
        if ((power & Cr::deeppwd) != 0u) {
            if ((value & Cr::advregen) != 0u) {
                regs_.breach("ADVREGEN written with DEEPPWD (28.4.6)");
            }
            if ((before & Cr::deeppwd) == 0u) {   // the regulator off, the calibration lost
                regs_.put(Regs::Calfact::reg, 0);
            }
            regs_.set(Cr::reg, Cr::advregen, 0);
        } else if ((before & Cr::deeppwd) != 0u && (value & Cr::advregen) != 0u) {
            regs_.breach("ADVREGEN set in the store that leaves Deep-power-down (28.4.6: first the one, then the other)");
        }
        if (!regs_.has(Cr::reg, Cr::advregen)) {
            regulator_at_ = never;
        } else if (regulator_at_ == never) {
            regulator_at_ = SimBus::now() + fit_.regulator;
        }

        const uint32_t asked = value & Cr::commands & ~before;
        if ((asked & Cr::adcal) != 0u) {
            if (!off() || !powered()) {
                regs_.breach("ADCAL set with the converter enabled, or its regulator not up");
            } else {
                (void)clocked();
                regs_.set(Cr::reg, Cr::adcal, 1);
                calibrated_ = on_edge(half()) + cycles(calibration_cycles);
            }
        }
        if ((asked & Cr::aden) != 0u && !regs_.has(Cr::reg, Cr::adcal) && half() >= no_enable_before_) {
            if (!powered()) {
                regs_.breach("ADEN set with the regulator not up");
            } else {
                (void)clocked();
                regs_.set(Cr::reg, Cr::aden, 1);
                enabled_ = on_edge(half()) + cycles(startup_cycles);
            }
        }
        if ((asked & Cr::addis) != 0u) {
            if (!enabled() || running()) {
                regs_.breach("ADDIS set with the converter disabled, or a group running (28.4.10)");
            } else {
                regs_.set(Cr::reg, Cr::addis, 1);
                enabled_ = never;
                disabled_ = on_edge(half()) + cycles(2);
            }
        }
        if ((asked & Cr::adstart) != 0u && startable("ADSTART", slave_ && common_->regular_pair())) {
            if (software() && regs_.has(Isr::reg, Isr::eoc)) {
                regs_.breach("ADSTART set with EOC still high (28.4.15)");
            }
            arm();
            if (common_->regular_pair()) {
                common_->slave().arm();
            }
            if (software()) {
                trigger(half());
            }
        }
        if ((asked & Cr::jadstart) != 0u && startable("JADSTART", slave_ && common_->injected_pair())) {
            if (sequencing(Cfgr::jauto)) {
                regs_.breach("JADSTART set with JAUTO (28.4.15)");
            }
            regs_.set(Cr::reg, Cr::jadstart, 1);
            if (common_->injected_pair()) {
                common_->slave().regs_.set(Cr::reg, Cr::jadstart, 1);
                common_->first_turn();
            }
            if (injected_software()) {
                injected_trigger(half());
            }
        }
        if ((asked & Cr::adstp) != 0u) {
            if (just_ended()) {
            } else if (!regs_.has(Cr::reg, Cr::adstart) || regs_.has(Cr::reg, Cr::addis)) {
                regs_.breach("ADSTP set with no regular group running");
            } else {
                regs_.set(Cr::reg, Cr::adstp, 1);
                stopped_ = on_edge(half()) + cycles(2);
            }
        }
        if ((asked & Cr::jadstp) != 0u) {
            if (!regs_.has(Cr::reg, Cr::jadstart) || sequencing(Cfgr::jauto)) {
                regs_.breach("JADSTP set with no injected group running, or with JAUTO");
            } else {
                regs_.set(Cr::reg, Cr::jadstp, 1);
                injected_stopped_ = on_edge(half()) + cycles(2);
            }
        }
    }
    /// Whether the regular group ended after the software's last look at
    /// ADC_CR, which showed it running: a stop that comes then is late, and no
    /// software can help it. It does nothing. The injected group has no such
    /// excuse: JADSTP with JADSTART down is a breach (28.6.3).
    bool just_ended() const { return !regs_.has(Cr::reg, Cr::adstart) && (looked_ & Cr::adstart.mask) != 0u; }
    bool powered() const { return regulator_at_ <= SimBus::now(); }
    bool clocked() const {
        const uint32_t p = common_->period();
        if (p == 0u) {
            regs_.breach("commanded with no clock");
            return false;
        }
        if (core_hz / p < min_hz || core_hz / p > max_hz) {
            regs_.breach("used at a clock outside its limits");
        }
        return true;
    }
    bool startable(const char* name, bool followed) const {
        if (followed) {
            regs_.breach(std::string(name) + " set on a slave: only the master's counts (28.4.30)");
            return false;
        }
        if (!enabled() || enabled_ != never || regs_.has(Cr::reg, Cr::addis)) {
            regs_.breach(std::string(name) + " set with the converter not ready (28.4.9, 28.4.10)");
            return false;
        }
        return true;
    }

    /// What no lock says: combinations the chapter forbids, bits not modelled.
    void judge(uint32_t offset) {
        if (offset == Cfgr::reg.offset) {
            const bool disc = regs_.has(Cfgr::reg, Cfgr::discen);
            if (!regs_.has(Cfgr::reg, Cfgr::jqdis)) {
                regs_.breach("JQDIS cleared: the queue of contexts is not modelled");
            }
            if (disc && regs_.has(Cfgr::reg, Cfgr::cont)) {
                regs_.breach("DISCEN and CONT both set (28.6.4)");
            }
            if (regs_.has(Cfgr::reg, Cfgr::jauto) && (disc || regs_.has(Cfgr::reg, Cfgr::jdiscen))) {
                regs_.breach("JAUTO with a discontinuous group (28.4.20)");
            }
        } else if (offset == Cfgr2::reg.offset) {
            const auto has = [this](const Field& f) { return regs_.has(Cfgr2::reg, f); };
            if (has(Cfgr2::swtrig) || has(Cfgr2::gcomp)) {
                regs_.breach("SWTRIG or GCOMP set: not modelled");
            }
            if (has(Cfgr2::bulb) && has(Cfgr2::smptrig)) {
                regs_.breach("BULB and SMPTRIG both set (28.4.12)");
            }
            if ((has(Cfgr2::rovse) && !has(Cfgr2::jovse) && !has(Cfgr2::rovsm) && has(Cfgr2::trovs)) ||
                (has(Cfgr2::rovse) && has(Cfgr2::jovse) && (!has(Cfgr2::rovsm) || has(Cfgr2::trovs)))) {
                regs_.breach("an oversampler's combination table 291 does not support");
            }
            if (regs_.get(Cfgr2::reg, Cfgr2::ovss) > 8u) {
                regs_.breach("OVSS past 8");
            }
        } else if (offset == Regs::Difsel::reg.offset) {
            const uint32_t d = regs_.get(Regs::Difsel::reg);
            for (uint8_t ch = 0; ch < 20u; ++ch) {
                if ((d & (1u << ch)) != 0u && !fit_.channels[ch].negative.valid()) {
                    regs_.breach("DIFSEL set for channel " + std::to_string(ch) + ", which has no negative input");
                }
            }
            regs_.put(Regs::Difsel::reg, d & ~1u);
        }
    }

    // ---- the sequencers ---------------------------------------------------------------

    void arm() {
        regs_.set(Cr::reg, Cr::adstart, 1);
        frozen_ = false;
    }
    /// A regular trigger, software's or an edge, on the converter and on
    /// the slave it leads.
    void trigger(uint64_t h) {
        start(h);
        if (!slave_ && common_->regular_simultaneous()) {
            common_->slave().start(h);
        }
    }
    void start(uint64_t h) {
        if (!regs_.has(Cr::reg, Cr::adstart) || frozen_ || on_ || regs_.has(Cr::reg, Cr::adstp)) {
            return;   // ignored: no group armed, or a sequence under way (28.4.18)
        }
        if (delayed() && !software()) {
            return;   // 28.4.27
        }
        on_ = true;
        left_ = sequencing(Cfgr::discen) ? group_length() : 16u;
        const uint64_t at = on_edge(h) + cycles(2);
        if (phase_ == Phase::sampling && bulb_) {   // it samples already: the programmed time more
            bulb_ = false;
            phase_end_ = at + half_cycles(sampling(now_));
        } else if (phase_ == Phase::rest) {
            begin(false, at);
        }
    }
    void injected_trigger(uint64_t h) {
        if (common_->alternate() && !slave_) {
            (common_->take_turn() ? common_->slave() : *this).injected_start(h);
            return;
        }
        injected_start(h);
        if (!slave_ && common_->injected_simultaneous()) {
            common_->slave().injected_start(h);
        }
    }
    void injected_start(uint64_t h) {
        if (!regs_.has(Cr::reg, Cr::jadstart) || injected_on_ || regs_.has(Cr::reg, Cr::jadstp)) {
            return;
        }
        if (sequencing(Cfgr::autdly) && regs_.has(Isr::reg, Isr::jeos) && !injected_software()) {
            return;
        }
        if (common_->interleaved()) {
            if (common_->dual() == 7u) {
                regs_.breach("an injected group beside the interleaved mode alone: not modelled");
            }
            if (held_.full) {
                regs_.breach("an injected trigger between the two conversions of an interleaved pair: not modelled");
            }
            if (slave_) {   // the regular conversions begin again with the master's (28.4.30)
                on_ = false;
                queued_ = never;
            }
        }
        injected_on_ = true;
        const bool over = phase_ != Phase::rest;
        if (over) {   // the regular conversion in flight is given up and made again (28.4.19)
            if (regs_.has(Cfgr2::reg, Cfgr2::rovsm) || oversampling(true)) {
                group_ = Sum{};
            }
            bulb_ = false;
        }
        begin(true, on_edge(h) + cycles(over ? 3 : 2));
    }

    /// Whether the regular group waits for its data to be read (28.4.27).
    bool delayed() const {
        return sequencing(Cfgr::autdly) &&
               (regs_.has(Isr::reg, Isr::eoc) || held_.full || (sequencing(Cfgr::jauto) && regs_.has(Isr::reg, Isr::jeos)));
    }
    /// The next conversion, when one is due at `t` and the converter rests.
    void proceed(uint64_t t) {
        phase_ = Phase::rest;
        if (injected_on_) {
            begin(true, t);
        } else if (on_) {
            if (!delayed()) {
                begin(false, t);
            }
        } else if (regs_.has(Cfgr2::reg, Cfgr2::bulb) && regs_.has(Cr::reg, Cr::adstart) && !frozen_) {
            begin(false, t);
            bulb_ = true;
            phase_end_ = never;
        }
    }
    void resume() {
        if (phase_ == Phase::rest && on_ && !delayed() && queued_ == never) {
            begin(false, on_edge(half()));
        }
    }

    void begin(bool injected, uint64_t at) {
        now_injected_ = injected;
        now_ = channel(injected);
        phase_ = Phase::sampling;
        phase_from_ = at;
        const bool held_open = !injected && regs_.has(Cfgr2::reg, Cfgr2::smptrig);
        phase_end_ = held_open ? never : at + half_cycles(sampling(now_));
        if (now_ >= 20u || fit_.channels[now_].kind == SimAdcSource::Kind::none) {
            regs_.breach("channel " + std::to_string(now_) + " converted, which is joined to nothing");
            return;
        }
        const SimAdcSource& s = fit_.channels[now_];
        if (s.kind == SimAdcSource::Kind::pad) {
            analog(s.pad);
            if (differential(now_)) {
                analog(s.negative);
            }
            shared(s.pad);
            if (!slave_ && common_->dual() != 0u) {
                common_->slave().shared(s.pad);
            } else if (slave_) {
                common_->master().shared(s.pad);
            }
        }
    }
    void analog(SimPadName pad) const {
        if (SimPads::mode(pad) != SimPadMode::analog) {
            regs_.breach("a pad converted that is not in analog mode");
        }
    }
    /// 28.4.7's caution.
    void shared(SimPadName pad) const {
        for (uint8_t ch = 1; ch < 20u; ++ch) {
            if (enabled() && differential(ch) && fit_.channels[ch].negative.port == pad.port &&
                fit_.channels[ch].negative.pin == pad.pin) {
                regs_.breach("a pad converted that is a differential channel's negative input");
            }
        }
    }
    bool differential(uint8_t ch) const { return (regs_.get(Regs::Difsel::reg) & (1u << ch)) != 0u; }

    void phase_over(uint64_t t) {
        if (phase_ == Phase::sampling) {
            sample(t);
            if (!now_injected_) {
                regs_.set(Isr::reg, Isr::eosmp, 1);
                if (!slave_ && common_->interleaved()) {
                    common_->slave().queue(t + common_->delay_half_cycles() * common_->period());
                }
            }
            phase_ = Phase::converting;
            phase_end_ = t + half_cycles(adc_sar_half_cycles(resolution()));
            return;
        }
        ++conversions_;
        const uint32_t raw = quantize();
        now_injected_ ? injected_over(raw) : over(raw);
        proceed(t);
    }
    /// The interleaved slave's next conversion.
    void queue(uint64_t at) {
        if (regs_.has(Cr::reg, Cr::adstart)) {
            queued_ = at;
        }
    }

    void over(uint32_t raw) {
        uint32_t value = raw;
        if (oversampling(false)) {
            if (!accumulate(group_, raw, value)) {
                if (regs_.has(Cfgr2::reg, Cfgr2::trovs)) {
                    on_ = false;   // and ADSTART up, even when software set it: it falls with EOS
                }
                return;
            }
            watch(value >> 4, false);
        } else {
            value = formed(raw, false);
        }
        Datum datum{.value = static_cast<uint16_t>(value), .last = rank_ == regs_.get(Regs::Sqr1::reg, Regs::Sqr1::l)};
        if (sequencing(Cfgr::discen)) {
            --left_;
        }
        const bool follower = slave_ && common_->interleaved();
        bool over = false;   // what one trigger started
        if (datum.last) {
            rank_ = 0;
            if (sequencing(Cfgr::jauto)) {
                injected_on_ = true;
            }
            over = !sequencing(Cfgr::cont) || follower;
        } else {
            ++rank_;
            over = left_ == 0u || regs_.has(Cfgr2::reg, Cfgr2::trovs) || follower;
        }
        if (over) {
            on_ = false;
            datum.ends = software() && !(follower && sequencing(Cfgr::cont));
        }
        if (!slave_ && common_->interleaved()) {
            held_ = Held{.datum = datum, .full = true};
            return;
        }
        if (follower) {
            common_->master().release_held();
        }
        store(datum);
    }
    void injected_over(uint32_t raw) {
        uint32_t value = raw;
        if (oversampling(true)) {
            if (!accumulate(injected_, raw, value)) {
                return;
            }
            watch(value >> 4, true);
        } else {
            value = formed(raw, true);
        }
        regs_.put(Regs::Jdr::reg, value, injected_rank_);
        regs_.set(Isr::reg, Isr::jeoc, 1);
        const bool last = injected_rank_ == regs_.get(Regs::Jsqr::reg, Regs::Jsqr::jl);
        injected_rank_ = last ? uint8_t{0} : static_cast<uint8_t>(injected_rank_ + 1u);
        if (last) {
            regs_.set(Isr::reg, Isr::jeos, 1);
        }
        if (last || sequencing(Cfgr::jdiscen)) {
            injected_on_ = false;
            if (injected_software()) {
                regs_.set(Cr::reg, Cr::jadstart, 0);
            }
        }
    }

    void stop() {
        regs_.set(Cr::reg, Cr::adstp, 0);
        regs_.set(Cr::reg, Cr::adstart, 0);
        abandon();
        if (sequencing(Cfgr::jauto)) {
            injected_abandon();
        }
        if (!slave_ && common_->regular_pair()) {
            common_->slave().stop();
        }
    }
    void abandon() {
        on_ = false;
        bulb_ = false;
        queued_ = never;
        rank_ = 0;
        group_ = Sum{};
        held_ = Held{};
        for (Datum& d : queue_) {
            d.ends = false;   // a stop ended it
        }
        if (phase_ != Phase::rest && !now_injected_) {
            phase_ = Phase::rest;
            phase_end_ = never;
        }
    }
    void injected_stop() {
        regs_.set(Cr::reg, Cr::jadstp, 0);
        regs_.set(Cr::reg, Cr::jadstart, 0);
        injected_abandon();
        if (!slave_ && common_->injected_pair()) {
            common_->slave().injected_stop();
        }
    }
    void injected_abandon() {
        injected_on_ = false;
        injected_rank_ = 0;
        injected_ = Sum{};
        if (phase_ != Phase::rest && now_injected_) {
            phase_end_ = never;
            proceed(on_edge(half()));
        }
    }

    // ---- the data ---------------------------------------------------------------------

    /// The end of a sampling: the capacitor takes the source's voltage, or as
    /// much of the way to it as the time allowed.
    void sample(uint64_t t) {
        const SimAdcSource& s = fit_.channels[now_ < 20u ? now_ : 0u];
        const uint64_t spent = (t - phase_from_) / 2u;
        uint64_t needed = 0;   // cycles
        int64_t uv = 0;
        const auto internal = [&](const Field& f, uint32_t level, uint32_t start_us, uint32_t sample_us) {
            needed = uint64_t{sample_us} * (core_hz / 1'000'000u);
            const bool up = common_->awake(f) &&
                            SimBus::now() - common_->awake_since(f) >= uint64_t{start_us} * (core_hz / 1'000'000u);
            return up ? static_cast<int64_t>(level) : int64_t{0};
        };
        switch (s.kind) {
            case SimAdcSource::Kind::pad:
                uv = SimAnalog::pad_uv(s.pad);
                if (differential(now_)) {
                    uv -= SimAnalog::pad_uv(s.negative);
                } else if (now_ == 0u && !regs_.has(Regs::Or::reg, Regs::Or::op0)) {
                    uv = 0;   // the switch of channel 0 is open
                }
                break;
            case SimAdcSource::Kind::vrefint:
                uv = internal(AdcCommonV3Regs::Ccr::vrefen, SimAdcV3Sources::vrefint_uv, 5, 4);
                break;
            case SimAdcSource::Kind::temperature:
                uv = internal(AdcCommonV3Regs::Ccr::tsen, SimAdcV3Sources::sensor_uv(SimAnalog::celsius), 26, 5);
                break;
            case SimAdcSource::Kind::battery:
                uv = internal(AdcCommonV3Regs::Ccr::vbaten, SimAnalog::battery_uv / 4u, 1, 9);
                break;
            case SimAdcSource::Kind::core:
                uv = regs_.has(Regs::Or::reg, Regs::Or::op0) ? SimAnalog::core_uv : 0;
                needed = core_hz / 1'000'000u;
                break;
            case SimAdcSource::Kind::none: break;
        }
        held_uv_ = spent >= needed ? uv
                                   : held_uv_ + (uv - held_uv_) * static_cast<int64_t>(spent) /
                                                    static_cast<int64_t>(needed);
    }
    /// The conversion: twelve bits, the low ones zero at a lower resolution.
    uint32_t quantize() const {
        const int64_t vref = SimAnalog::vref_uv;
        const bool d = differential(now_);
        const int64_t scaled = held_uv_ * (d ? 2048 : 4096);
        int64_t code = (scaled + (scaled < 0 ? -vref / 2 : vref / 2)) / vref + (d ? 2048 : 0);
        const uint32_t factor = regs_.get(Regs::Calfact::reg, d ? Regs::Calfact::calfact_d : Regs::Calfact::calfact_s);
        code += static_cast<int64_t>(factor) - (d ? fit_.offset_differential : fit_.offset_single);
        code += static_cast<int64_t>(SimBus::draw(2u * SimAnalog::noise)) - SimAnalog::noise;
        code = std::clamp<int64_t>(code, 0, 4095);
        const uint32_t low = (1u << (2u * static_cast<uint32_t>(resolution()))) - 1u;
        return static_cast<uint32_t>(code) & ~low;
    }
    /// Offset, saturation and alignment (28.4.26, figures 267 to 270), and
    /// the watchdogs on their side of the offset.
    uint32_t formed(uint32_t raw, bool injected) {
        int32_t v = static_cast<int32_t>(raw);
        bool is_signed = false;
        using Ofr = Regs::Ofr;
        for (uint8_t y = 0; y < 4u && !(oversampling(false) || oversampling(true)); ++y) {
            if (regs_.has(Ofr::reg, Ofr::offset_en, y) && regs_.get(Ofr::reg, Ofr::offset_ch, y) == now_) {
                const int32_t o = static_cast<int32_t>(regs_.get(Ofr::reg, Ofr::offset, y));
                v = regs_.has(Ofr::reg, Ofr::offsetpos, y) ? v + o : v - o;
                is_signed = !regs_.has(Ofr::reg, Ofr::saten, y);
                if (!is_signed) {
                    v = std::clamp(v, 0, 4095);
                }
                break;   // the lowest offset of a channel wins (28.6.17)
            }
        }
        watch(fit_.watch_after_offset ? static_cast<uint32_t>(v) & 0xFFFu : raw, injected);
        const uint32_t res = static_cast<uint32_t>(resolution());
        v >>= 2u * res;
        if (regs_.has(Cfgr::reg, Cfgr::align) && !oversampling(false) && !oversampling(true)) {
            const uint32_t left = res == 3u ? 2u : 4u + 2u * res;
            v *= 1 << (is_signed ? left - 1u : left);
        }
        return static_cast<uint32_t>(v) & 0xFFFFu;
    }
    /// One conversion into a sum; true with the result in `value` when it is
    /// the last.
    bool accumulate(Sum& s, uint32_t raw, uint32_t& value) const {
        s.sum += raw >> (2u * static_cast<uint32_t>(resolution()));
        if (++s.count < ratio()) {
            return false;
        }
        const uint32_t shift = regs_.get(Cfgr2::reg, Cfgr2::ovss);
        const uint32_t round = shift == 0u ? 0u : (1u << shift) >> 1u;
        value = ((s.sum + round) >> shift) & 0xFFFFu;
        s = Sum{};
        return true;
    }
    /// The three watchdogs on twelve bits (28.4.28).
    void watch(uint32_t v, bool injected) {
        using Tr1 = Regs::Tr1;
        if (regs_.has(Cfgr::reg, injected ? Cfgr::jawd1en : Cfgr::awd1en) &&
            (!regs_.has(Cfgr::reg, Cfgr::awd1sgl) || regs_.get(Cfgr::reg, Cfgr::awd1ch) == now_)) {
            const bool out = v < regs_.get(Tr1::reg, Tr1::lt1) || v > regs_.get(Tr1::reg, Tr1::ht1);
            outside_ = out ? outside_ + 1u : 0u;
            if (outside_ > regs_.get(Tr1::reg, Tr1::awdfilt)) {
                regs_.set(Isr::reg, Isr::awd1, 1);
            }
        }
        const uint32_t top = v >> 4;
        if ((regs_.get(Regs::Awd2cr::reg) & (1u << now_)) != 0u &&
            (top < regs_.get(Regs::Tr2::reg, Regs::Tr2::lt2) || top > regs_.get(Regs::Tr2::reg, Regs::Tr2::ht2))) {
            regs_.set(Isr::reg, Isr::awd2, 1);
        }
        if ((regs_.get(Regs::Awd3cr::reg) & (1u << now_)) != 0u &&
            (top < regs_.get(Regs::Tr3::reg, Regs::Tr3::lt3) || top > regs_.get(Regs::Tr3::reg, Regs::Tr3::ht3))) {
            regs_.set(Isr::reg, Isr::awd3, 1);
        }
    }

    /// ADC_DR takes a datum: a queue, a place that is free once EOC is down
    /// and OVR with it (RM0440 21.4.26: "if OVR remains at 1, any further
    /// conversions occur but the result data is also discarded"), or one kept
    /// over the last. What a datum tells comes with it; what one that is lost
    /// would have told comes at once.
    void store(Datum d) {
        const bool overran = regs_.has(Isr::reg, Isr::ovr);
        if (regs_.has(Cfgr::reg, Cfgr::ovrmod)) {
            if (!queue_.empty()) {
                regs_.set(Isr::reg, Isr::ovr, 1);
                empty();
            }
        } else if (fit_.stages == 1u) {
            if (regs_.has(Isr::reg, Isr::eoc) || overran) {
                regs_.set(Isr::reg, Isr::ovr, 1);
                tell(d);
                return;
            }
            empty();
        } else if (overran) {
            regs_.set(Isr::reg, Isr::eoc, 1);   // over the datum that stands
            tell(d);
            return;
        } else if (queue_.size() == fit_.stages) {
            regs_.set(Isr::reg, Isr::ovr, 1);
            tell(d);
            while (queue_.size() > 1u) {   // the first stays, the others are gone
                tell(queue_.back());
                queue_.pop_back();
            }
            return;
        }
        queue_.push_back(d);
        if (!advancing()) {
            regs_.set(Isr::reg, Isr::eoc, 1);
        }
        if (queue_.size() == 1u) {
            tell(d);
        }
    }
    void tell(const Datum& d) {
        if (d.last) {
            regs_.set(Isr::reg, Isr::eos, 1);
        }
        if (d.ends) {
            regs_.set(Cr::reg, Cr::adstart, 0);
        }
    }
    /// A datum is on its way to the register, and EOC down until it is there.
    bool advancing() const { return advance_at_ != never; }
    void empty() {
        queue_.clear();
        advance_at_ = never;
    }
    uint16_t take() {
        if (advancing()) {
            return last_ = queue_.front().value;   // seen and not taken
        }
        if (!queue_.empty()) {
            last_ = queue_.front().value;
            queue_.pop_front();
        }
        regs_.set(Isr::reg, Isr::eoc, 0);
        if (!queue_.empty()) {
            advance_at_ = SimBus::now() + fit_.advance;
        }
        const bool circular = common_->mdma() != 0u ? common_->circular() : regs_.has(Cfgr::reg, Cfgr::dmacfg);
        if (SimBus::last_beat() && !circular) {   // the one-shot block is over (28.4.26)
            abandon();
            empty();
            frozen_ = true;
        } else {
            resume();
        }
        return last_;
    }

    static constexpr uint32_t calibration_cycles = 130;
    static constexpr uint32_t startup_cycles = 16;

    SimRegisters regs_;
    SimAdcCommonV3* common_ = nullptr;
    SimAdcFit fit_{};
    bool slave_ = false;

    // Instants: of the regulator in core cycles, the others in half cycles.
    uint64_t regulator_at_ = never;
    uint64_t calibrated_ = never;
    uint64_t no_enable_before_ = 0;
    uint64_t enabled_ = never;
    uint64_t disabled_ = never;
    uint64_t stopped_ = never;
    uint64_t injected_stopped_ = never;
    uint64_t queued_ = never;

    // The conversion in hand.
    Phase phase_ = Phase::rest;
    uint64_t phase_from_ = 0;
    uint64_t phase_end_ = never;
    bool now_injected_ = false;
    bool bulb_ = false;       ///< it samples, waiting for its trigger
    uint8_t now_ = 0;         ///< its channel
    int64_t held_uv_ = 0;

    // The two sequences.
    bool on_ = false;         ///< a trigger was taken and its conversions are not over
    bool injected_on_ = false;
    uint32_t looked_ = 0;     ///< ADC_CR as the software last read it
    uint8_t rank_ = 0;
    uint8_t injected_rank_ = 0;
    uint32_t left_ = 0;       ///< of a discontinuous subgroup
    Sum group_{};
    Sum injected_{};

    std::deque<Datum> queue_{};
    uint64_t advance_at_ = never;   ///< core cycles: its front is in ADC_DR then
    uint16_t last_ = 0;
    Held held_{};
    bool frozen_ = false;     ///< a one-shot DMA block is over
    uint32_t outside_ = 0;    ///< conversions in a row outside watchdog 1's window
    uint32_t conversions_ = 0;
};

inline SimAdcV3& SimAdcCommonV3::master() const { return converters_.first[0]; }
inline SimAdcV3& SimAdcCommonV3::slave() const { return converters_.first[1]; }
inline bool SimAdcCommonV3::dma() const { return master().waiting() && slave().waiting(); }

inline uint32_t SimAdcCommonV3::read(uint32_t offset, uint8_t) {
    if (!gate_) {
        regs_.breach("read with its clock gate closed");
        return 0;
    }
    if (offset == Regs::Csr::reg.offset) {
        return master().isr() | (converters_.count > 1u ? slave().isr() << 16 : 0u);
    }
    if (offset == Regs::Cdr::reg.offset) {   // both data, and both EOC cleared (28.4.30)
        if (converters_.count < 2u) {
            return 0;
        }
        const uint32_t low = master().take_for_pair();
        const uint32_t high = slave().take_for_pair();
        return mdma() == 3u ? (low & 0xFFu) | (high & 0xFFu) << 8 : low | high << 16;
    }
    return regs_.software_read(offset);
}

inline void SimAdcCommonV3::write(uint32_t offset, uint32_t value, uint8_t bytes) {
    using Ccr = Regs::Ccr;
    if (!gate_) {
        regs_.breach("written with its clock gate closed");
        return;
    }
    const uint32_t before = regs_.get(Ccr::reg);
    regs_.software_write(offset, value, bytes);
    if (offset != Ccr::reg.offset) {
        return;
    }
    const uint32_t moved = before ^ regs_.get(Ccr::reg);
    bool off = true;
    for (uint8_t i = 0; i < converters_.count; ++i) {
        off = off && converters_.first[i].off();
    }
    if (!off && (moved & (Ccr::ckmode | Ccr::presc | Ccr::dual | Ccr::delay)) != 0u) {
        regs_.breach("the clock, the dual mode or the delay changed with a converter enabled (28.7.2)");
    }
    const uint32_t d = regs_.get(Ccr::reg, Ccr::dual);
    if (d == 4u || d == 8u || d > 9u || regs_.get(Ccr::reg, Ccr::mdma) == 1u || regs_.get(Ccr::reg, Ccr::presc) > 11u) {
        regs_.breach("a reserved value of DUAL, MDMA or PRESC (28.7.2)");
    }
    for (uint8_t i = 0; i < 3u; ++i) {
        if ((moved & (1u << (Ccr::vrefen.pos + i))) != 0u) {
            since_[i] = SimBus::now();
        }
    }
}

// =============================================================================
// The chip's table
// =============================================================================

/// The kernel clock's choices: the core's clock, half of it (an oscillator
/// that a test may stop), and one that never runs.
enum class SimAdcClock : uint8_t { core = 0, half = 1, stopped = 2 };
enum class SimAdcTrigger : uint8_t { pacer = 5, other = 6, first_pair = 7 };
enum class SimAdcInjectedTrigger : uint8_t { pacer = 2, other = 8 };
enum class SimAdcInput : uint8_t { temperature, vrefint, vbat, vddcore };

/**
 * The simulated chip's table for the block (AdcV3Chip): converters 1 and 2 a
 * pair behind one common block, converter 3 alone behind another, where it
 * numbers its pads and its triggers in its own way.
 *
 *     channel   converters 1 and 2           converter 3
 *     0         PA0, behind OR.OP0
 *     1         PA1, negative input PA0      PA1
 *     2, 3      PA2 (negative PA3), PA3
 *     5                                      PA4
 *     9, 12     PB0 on 9                     PB0 on 12
 *     16        the sensor; VBAT / 4         the sensor
 *     17        VREFINT; the core's supply   VREFINT
 *     18, 19    PA4 (negative PA5), PA5
 */
struct SimAdc : SimChip {
    using KernelClock = SimAdcClock;
    using Trigger = SimAdcTrigger;
    using InjectedTrigger = SimAdcInjectedTrigger;
    using Input = SimAdcInput;

    static constexpr uint8_t converters = 3;
    static constexpr uint8_t channels = 20;

    static SimAdcV3& model(uint8_t n) { return models_[n - 1u]; }
    static SimAdcCommonV3& common(uint8_t n) { return commons_[n == 3u ? 1u : 0u]; }

    static constexpr bool present(uint8_t n) { return n >= 1u && n <= converters; }
    static AdcV3Regs::Block<SimWord>& regs(uint8_t n) { return model(n).block; }
    static constexpr uint8_t irq(uint8_t n) { return n == 1u ? 18u : n == 2u ? 37u : 40u; }
    static constexpr uint8_t dma_request(uint8_t n) { return static_cast<uint8_t>(40u + n); }

    static constexpr uint8_t block_first(uint8_t n) { return n == 3u ? 3u : 1u; }
    static constexpr uint8_t block_last(uint8_t n) { return n == 3u ? 3u : 2u; }
    static AdcCommonV3Regs::Block<SimWord>& common_regs(uint8_t n) { return common(n).block; }
    static void bus_clock(uint8_t n, bool on) {
        SimBus::idle();
        common(n).gate(on);
    }
    static bool bus_clock(uint8_t n) {
        SimBus::idle();
        return common(n).gate();
    }
    static void reset(uint8_t n) {
        SimBus::idle();
        common(n).reset();
        for (uint8_t i = block_first(n); i <= block_last(n); ++i) {
            model(i).reset();
        }
    }
    static constexpr uint8_t data_stages = 3;
    static constexpr bool watchdog_after_offset = false;
    static constexpr uint8_t pair_master(uint8_t n) { return n == 3u ? 0u : 1u; }

    static constexpr Trigger trigger_default = Trigger::pacer;
    static constexpr InjectedTrigger injected_trigger_default = InjectedTrigger::pacer;
    static constexpr bool trigger_known(Trigger t) {
        return t == Trigger::pacer || t == Trigger::other || t == Trigger::first_pair;
    }
    static constexpr uint8_t trigger_code(uint8_t n, Trigger t) {
        if (n == 3u) {
            return t == Trigger::pacer ? 9u : t == Trigger::other ? 10u : 0xFFu;
        }
        return trigger_known(t) ? static_cast<uint8_t>(t) : uint8_t{0xFF};
    }
    static constexpr uint8_t injected_trigger_code(uint8_t, InjectedTrigger t) {
        return t == InjectedTrigger::pacer || t == InjectedTrigger::other ? static_cast<uint8_t>(t) : uint8_t{0xFF};
    }

    static constexpr KernelClock kernel_default = KernelClock::core;
    static constexpr bool kernel_known(KernelClock k) { return static_cast<uint8_t>(k) <= 2u; }
    static bool kernel_allowed(KernelClock k) { return k == KernelClock::core || (k == KernelClock::half && half_runs && !source_runs); }
    static void kernel_select(uint8_t n, KernelClock k) {
        SimBus::idle();
        common(n).kernel(k == KernelClock::core ? 1u : k == KernelClock::half ? 2u : 0u);
    }
    static inline bool half_runs = true;
    /// The desk's source of voltages runs, and the `half` clock is refused
    /// meanwhile: a chip whose DAC shares the converters' selector.
    static inline bool source_runs = false;
    template <typename Clock>
    static constexpr uint32_t hclk_hz = Clock::hz;
    /// The third source has a rate like the others; it does not run.
    template <typename Clock>
    static constexpr uint32_t kernel_hz(KernelClock k) {
        return k == KernelClock::core ? Clock::hz : Clock::hz / 2u;
    }
    template <typename Clock>
    static constexpr bool rate_valid(uint32_t hz) {
        return hz >= SimAdcV3::min_hz && hz <= SimAdcV3::max_hz;
    }
    static constexpr uint32_t regulator_us = 10;

    // ---- the pads -------------------------------------------------------------------

    static constexpr bool pad_map_read(uint8_t) { return true; }
    static constexpr SimAdcSource source(uint8_t n, uint8_t ch) {
        using K = SimAdcSource::Kind;
        if (n == 3u) {
            switch (ch) {
                case 1: return {K::pad, {'A', 1}, {}};
                case 5: return {K::pad, {'A', 4}, {}};
                case 12: return {K::pad, {'B', 0}, {}};
                case 16: return {K::temperature, {}, {}};
                case 17: return {K::vrefint, {}, {}};
                default: return {};
            }
        }
        switch (ch) {
            case 0: return {K::pad, {'A', 0}, {}};
            case 1: return {K::pad, {'A', 1}, {'A', 0}};
            case 2: return {K::pad, {'A', 2}, {'A', 3}};
            case 3: return {K::pad, {'A', 3}, {}};
            case 9: return {K::pad, {'B', 0}, {}};
            case 16: return {n == 1u ? K::temperature : K::battery, {}, {}};
            case 17: return {n == 1u ? K::vrefint : K::core, {}, {}};
            case 18: return {K::pad, {'A', 4}, {'A', 5}};
            case 19: return {K::pad, {'A', 5}, {}};
            default: return {};
        }
    }
    static constexpr uint8_t pad_channel(uint8_t n, char port, uint8_t pin) {
        for (uint8_t ch = 0; ch < channels; ++ch) {
            const SimAdcSource s = source(n, ch);
            if (s.kind == SimAdcSource::Kind::pad && s.pad.port == port && s.pad.pin == pin) {
                return ch;
            }
        }
        return 0xFF;
    }
    static constexpr uint8_t pad_negative_of(uint8_t n, char port, uint8_t pin) {
        for (uint8_t ch = 0; ch < channels; ++ch) {
            const SimAdcSource s = source(n, ch);
            if (s.negative.port == port && s.negative.pin == pin) {
                return ch;
            }
        }
        return 0xFF;
    }
    static constexpr uint8_t pad_default_channel(char port, uint8_t pin) {
        const uint8_t ch = pad_channel(1, port, pin);
        return ch != 0xFFu ? ch : pad_channel(3, port, pin);
    }
    static constexpr bool pad_takes(char port, uint8_t pin, uint8_t ch) {
        return pad_channel(1, port, pin) == ch || pad_channel(3, port, pin) == ch;
    }
    static constexpr bool pad_pairs(char port, uint8_t pin, uint8_t ch) { return pad_negative_of(1, port, pin) == ch; }
    static constexpr bool channel_external(uint8_t ch) { return ch < 16u || ch == 18u || ch == 19u; }
    /// What the register holds on some converter: channels 3 and 9 have no
    /// negative input on these.
    static constexpr uint32_t differential_channels = (1u << 1) | (1u << 2) | (1u << 3) | (1u << 9) | (1u << 18);
    static constexpr bool channel_differential(uint8_t n, uint8_t ch) { return source(n, ch).negative.valid(); }
    static constexpr uint32_t shadowed(uint8_t owner, uint8_t seer, uint32_t differential) {
        uint32_t m = 0;
        for (uint8_t ch = 0; ch < channels; ++ch) {
            const SimPadName pad = source(owner, ch).negative;
            if ((differential & (1u << ch)) != 0u && pad.valid()) {
                const uint8_t there = pad_channel(seer, pad.port, pad.pin);
                m |= there != 0xFFu ? 1u << there : 0u;
            }
        }
        return m;
    }
    static constexpr uint8_t channel0_switch(uint8_t n) { return n == 3u ? 0u : n; }

    static constexpr uint8_t input_channel(uint8_t n, Input in) {
        switch (in) {
            case Input::temperature: return n != 2u ? 16u : 0xFFu;
            case Input::vrefint: return n != 2u ? 17u : 0xFFu;
            case Input::vbat: return n == 2u ? 16u : 0xFFu;
            case Input::vddcore: return n == 2u ? 17u : 0xFFu;
        }
        return 0xFF;
    }
    static constexpr AdcWakeBy input_wake(Input in) {
        switch (in) {
            case Input::temperature: return {AdcWake::temperature, 0};
            case Input::vrefint: return {AdcWake::vrefint, 0};
            case Input::vbat: return {AdcWake::battery, 0};
            case Input::vddcore: return {AdcWake::option, 2};
        }
        return {};
    }

    /// The factory's measurements, at 3.3 V, 30 and 130 degrees.
    struct Factory {
        static constexpr uint16_t characterization_mv = 3300;
        static constexpr int16_t ts_cal1_celsius = 30;
        static constexpr int16_t ts_cal2_celsius = 130;
        static constexpr uint16_t code(uint32_t uv) {
            return static_cast<uint16_t>((uint64_t{uv} * 4096u + 1'650'000u) / 3'300'000u);
        }
        static constexpr uint16_t vrefint_cal() { return code(SimAdcV3Sources::vrefint_uv); }
        static constexpr uint16_t ts_cal1() { return code(SimAdcV3Sources::sensor_uv(30)); }
        static constexpr uint16_t ts_cal2() { return code(SimAdcV3Sources::sensor_uv(130)); }
    };

    template <typename Engine, typename T, size_t N>
    static void arm_ring(volatile void* data, uint8_t request, T (&ring)[N], DmaPriority level) {
        Engine::arm(data, request, ring, level);
    }

    // ---- the machine ----------------------------------------------------------------

    /// An edge of a trigger's signal, at every converter that selects it.
    static void edge(Trigger t, bool rising) {
        for (uint8_t n = 1; n <= converters; ++n) {
            model(n).edge(trigger_code(n, t), rising);
        }
    }
    static void edge(InjectedTrigger t, bool rising) {
        for (uint8_t n = 1; n <= converters; ++n) {
            model(n).injected_edge(injected_trigger_code(n, t), rising);
        }
    }

    /// Time zero: three converters behind closed gates, on the bus, on
    /// their interrupt lines and on the DMA's requests.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        power_on(pace, dma, data_stages, watchdog_after_offset);
    }
    static bool asks(const void* self) { return static_cast<const SimAdcV3*>(self)->dma(); }

protected:
    /// The twelve cycles of a datum's way to ADC_DR were measured on a core
    /// whose reads of the block cost five each: a core that reads faster has
    /// a bus as much faster, so that it sees EOC back at the third read too.
    static constexpr uint8_t advance(const SimPace& pace) {
        return static_cast<uint8_t>(std::min<uint32_t>(12u, (12u * pace.access + 4u) / 5u));
    }
    static void power_on(const SimPace& pace, const SimDmaPace& dma, uint8_t stages, bool watch_after_offset) {
        SimChip::reset(pace, dma);
        SimAnalog::reset();
        half_runs = true;
        source_runs = false;
        commons_[0].power_on(&models_[0], 2);
        commons_[1].power_on(&models_[2], 1);
        for (uint8_t n = 1; n <= converters; ++n) {
            SimAdcFit fit{.offset_single = static_cast<uint8_t>(0x2Bu + 7u * n),
                          .offset_differential = static_cast<uint8_t>(0x35u + 5u * n),
                          .stages = stages,
                          .advance = advance(pace),
                          .watch_after_offset = watch_after_offset};
            for (uint8_t ch = 0; ch < channels; ++ch) {
                fit.channels[ch] = source(n, ch);
            }
            SimAdcV3& m = model(n);
            m.power_on(common(n), n == 2u, fit);
            SimBus::attach(m, &m.block, sizeof m.block);
            SimBus::wire(irq(n), [](const void* self) { return static_cast<const SimAdcV3*>(self)->raised(); }, &m);
            SimDma::request(dma_request(n), &asks, &m);
        }
        for (SimAdcCommonV3& c : commons_) {
            SimBus::attach(c, &c.block, sizeof c.block);
        }
    }

private:
    static inline std::array<SimAdcCommonV3, 2> commons_{SimAdcCommonV3{"ADC12_COMMON"}, SimAdcCommonV3{"ADC3_COMMON"}};
    static inline std::array<SimAdcV3, converters> models_{SimAdcV3{"ADC1"}, SimAdcV3{"ADC2"}, SimAdcV3{"ADC3"}};
};

static_assert(AdcV3Chip<SimAdc>);

/// The same three converters behaving as an STM32G4's.
struct SimAdcSingle : SimAdc {
    static constexpr uint8_t data_stages = 1;
    static constexpr bool watchdog_after_offset = true;
    using SimAdc::reset;
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimAdc::power_on(pace, dma, data_stages, watchdog_after_offset);
    }
};
static_assert(AdcV3Chip<SimAdcSingle>);

// =============================================================================
// A timer and a circular channel, as a converter's stream needs them
// =============================================================================

/// A timer's output joined to the triggers called `pacer`: a rising edge
/// every `period` cycles, a falling one `high` after it. A device of the
/// bus with no registers; attach() it after SimAdc::reset().
class SimAdcPacer {
public:
    void attach() {
        next_ = SimBus::never;
        SimBus::attach(*this);
    }
    void start(uint32_t period, uint32_t high) {
        period_ = period;
        high_ = high;
        level_ = false;
        next_ = SimBus::now() + period;
        edges_ = 0;
    }
    void stop() { next_ = SimBus::never; }
    uint32_t edges() const { return edges_; }

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return next_; }
    void run() {
        level_ = !level_;
        next_ += level_ ? high_ : period_ - high_;
        edges_ += level_ ? 1u : 0u;
        SimAdc::edge(SimAdcTrigger::pacer, level_);
        SimAdc::edge(SimAdcInjectedTrigger::pacer, level_);
    }

private:
    uint32_t period_ = 0;
    uint32_t high_ = 0;
    uint32_t edges_ = 0;
    uint64_t next_ = SimBus::never;
    bool level_ = false;
};

namespace sim_detail {
/// One circular channel: its binding, its place in the ring, its flags.
template <typename Elem>
struct RingChannel {
    static constexpr uint8_t flag_complete = 1u << 1;
    static constexpr uint8_t flag_half = 1u << 2;

    volatile void* data = nullptr;
    Elem* ring = nullptr;
    uint32_t size = 0;
    uint32_t left = 0;
    uint32_t laps = 0;
    uint32_t beat = 4;
    uint8_t converter = 1;
    uint8_t flags = 0;
    bool on = false;
    bool held = false;
    mutable uint64_t due = SimBus::never;

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const {
        if (!on || held || !SimAdc::model(converter).dma()) {
            due = SimBus::never;
        } else if (due == SimBus::never) {
            due = SimBus::now() + beat;
        }
        return due;
    }
    void run() {
        due = SimBus::never;
        if (!on || held) {
            return;
        }
        ring[size - left] = static_cast<Elem>(SimBus::dma_read(data, sizeof(Elem), left == 1u));
        --left;
        if (left == size / 2u) {
            flags |= flag_half;
        } else if (left == 0u) {
            flags |= flag_complete;
            left = size;
        }
    }
};
} // namespace sim_detail

/// A DMA channel in circular mode over a ring, with the verbs a family's
/// receive engine gives its transports: what AdcV3::claim_stream() binds
/// and util/ring.hpp's HardwareRing reads. A test may hold it.
template <uint8_t id, typename Elem = uint16_t>
class SimAdcRing {
public:
    SimAdcRing() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = 2;
    static constexpr uint8_t channel = id;
    using element = Elem;
    static constexpr uint8_t flag_complete = 1u << 1;
    static constexpr uint8_t flag_half = 1u << 2;
    static constexpr uint8_t flag_error = 1u << 3;

    /// On the bus, on an interrupt line, idle.
    static void attach(uint8_t line, uint32_t beat = 4) {
        self_ = Channel{};
        self_.beat = beat;
        SimBus::attach(self_);
        SimBus::wire(line, [](const void*) { return self_.flags != 0u; }, &self_);
        SimBus::enable(line);
    }
    /// How long a request waits for its beat from here on.
    static void late(uint32_t beat) { self_.beat = beat; }
    /// The channel starved, as a busier one starves it, or let go.
    static void hold(bool on) { self_.held = on; }

    template <size_t N>
    static void arm(volatile void* data, uint8_t request, Elem (&ring)[N], SimDmaPriority) {
        SimBus::idle();
        self_.data = data;
        self_.converter = static_cast<uint8_t>(request - SimAdc::dma_request(0));
        self_.ring = ring;
        self_.size = N;
        self_.on = false;
    }
    static bool start() {
        SimBus::idle();
        self_.left = self_.size;
        self_.laps = 0;
        self_.flags = 0;
        self_.due = SimBus::never;
        self_.on = self_.size != 0u;
        return self_.on;
    }
    static void stop() {
        SimBus::idle();
        self_.on = false;
        self_.flags = 0;
    }
    static uint8_t service() {
        SimBus::idle();
        return std::exchange(self_.flags, uint8_t{0});
    }
    /// The marks service() handed back, counted as laps.
    static void count_marks(uint8_t f) {
        self_.laps += ring_laps_of_marks((f & flag_half) != 0u, (f & flag_complete) != 0u);
    }
    static uint32_t laps() { return self_.laps; }
    static uint32_t remaining() {
        SimBus::idle();
        return self_.left;
    }
    static uint32_t faults() { return 0; }

private:
    using Channel = sim_detail::RingChannel<Elem>;
    static inline Channel self_{};
};

} // namespace brio
