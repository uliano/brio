/*
 * sim_adc_v2.hpp
 *
 * ST's ADC, version 2, made of RAM: a model of the converter on the simulated
 * bus (brio/host/sim_bus.hpp), written from the manual (RM0444 chapter 15,
 * section numbers below), and SimAdc, the simulated chip's table for the
 * driver (AdcV2Chip, brio/st/adc_v2.hpp), a chip whose DMA is the model of
 * brio/host/sim_dmamux_v1.hpp.
 *
 *     using Adc = brio::AdcV2<brio::SimAdc>;
 *     brio::SimAdc::reset({.access = 8});                 // time zero: pads, DMA, the converter
 *     brio::SimAnalog::drive({'A', 4}, 1'650'000);        // PA4 at 1.65 V
 *     ...                                                 // the driver's verbs
 *
 * WHAT IT HAS. The regulator and its start-up, the calibration, the enable
 * and disable handshakes; the two sequencers and CCRDY; single, continuous and
 * discontinuous sequences, started by software or by an edge; wait mode and
 * auto-off; the data register, the overrun both ways, the DMA requests, one
 * shot and circular; the oversampler, triggered or not; the alignment and the
 * four resolutions; the three watchdogs; the internal sources with their
 * switches and start-ups.
 *
 * TIME is the converter's: half cycles of the ADC clock, which is PCLK
 * divided by CKMODE, or the asynchronous clock divided by PRESC. Conversions
 * that follow each other do so with nothing in between (figure 35).
 *
 * A VOLTAGE is SimAnalog's (sim_analog.hpp). A conversion reads it at the END
 * of its sampling, into a capacitor that keeps the last channel's charge: an
 * internal source sampled for too short reads in between. The datum has an
 * offset that the right calibration factor removes, and a count of noise
 * either way.
 *
 * What is a breach, beside the rules the description carries: a bit of ADC_CR
 * set in a state 15.12.3 does not allow; a calibration or an enable before the
 * regulator is up, a calibration with AUTOFF or DMAEN (15.3.3), a clock outside
 * the limits; a disable within ten ADC cycles of the enable (15.3.4's note); a
 * start before CCRDY, which the block ignores (15.3.12), or with no channel
 * selected; DISCEN with CONT (15.4.1); a reserved code of PRESC or OVSS; a pad
 * converted that is not in analog mode; a conversion begun after a rest longer
 * than the data sheet's tIDLE that nothing rearmed the converter for (15.4.6):
 * LFTRIG does at a trigger, auto-off needs no rearming; an access with the
 * clock gate closed.
 *
 * What the manual leaves open, and what is assumed, the harder case for the
 * driver each time:
 *  - EOCAL is said to come with ADCAL's fall, and CALFACT with both; how long
 *    ADEN is refused after it is not said: here a store in the first four ADC
 *    cycles is lost.
 *  - What a triggered sum does to ADSTART under the software trigger:
 *    15.3.12 clears it at an EOC, 15.8.3 raises EOC with the last of the sum
 *    alone. Here it falls at the end of each conversion.
 *  - A selection written again as it was: CCRDY rises all the same.
 *  - A sequence stopped between two discontinuous starts begins again at its
 *    first channel, and so does one selected anew.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <utility>

#include "host/sim_analog.hpp"
#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dmamux_v1.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/adc_v2.hpp"
#include "st/regs/adc_v2.hpp"

namespace brio {

/// What a channel of the converter is joined to.
struct SimAdcSource {
    enum class Kind : uint8_t { none, pad, vrefint, temperature, battery };
    Kind kind = Kind::none;
    SimPadName pad{};
};

/// The internal sources of the simulated chip: the reference, and the
/// sensor's line, 760 mV at 30 C and 2.5 mV a degree.
struct SimAdcV2Sources {
    static constexpr uint32_t vrefint_uv = 1'212'000;
    static constexpr uint32_t sensor_uv(int32_t c) { return static_cast<uint32_t>(760'000 + 2'500 * (c - 30)); }
};

/// What the converter of the model is made with.
struct SimAdcFit {
    uint8_t factor = 0x37;             ///< the calibration factor that leaves no offset
    uint32_t regulator = 1'250;        ///< its start-up, core cycles
    std::array<SimAdcSource, 19> channels{};
};

class SimAdcV2 {
public:
    using Regs = AdcV2Regs;
    using Isr = Regs::Isr;
    using Cr = Regs::Cr;
    using Cfgr1 = Regs::Cfgr1;
    using Cfgr2 = Regs::Cfgr2;
    using Ccr = Regs::Ccr;

    Regs::Block<SimWord> block{};

    /// The clock limits of DS13560 table 62, on a core at `core_hz`.
    static constexpr uint32_t core_hz = 64'000'000;
    static constexpr uint32_t min_hz = 140'000;
    static constexpr uint32_t max_hz = 35'000'000;

    explicit SimAdcV2(std::string name) : regs_(Regs::block, std::move(name)) {}

    void power_on(const SimAdcFit& fit) {
        fit_ = fit;
        gate_ = false;
        async_period_ = 1;
        conversions_ = 0;
        wakes_ = 0;
        held_uv_ = 0;
        reset();
    }
    void reset() {
        regs_.reset();
        regulator_at_ = calibrated_ = ready_ = disabled_ = stopped_ = selected_ = phase_end_ = never;
        no_enable_before_ = no_disable_before_ = rested_ = 0;
        phase_ = Phase::rest;
        on_ = frozen_ = false;
        rank_ = 0;
        sum_ = count_ = 0;
        asleep_ = true;
        looked_ = 0;
        applied_ = 0;
        since_ = {};
    }
    void gate(bool on) { gate_ = on; }
    bool gate() const { return gate_; }
    /// The asynchronous clock's period in core cycles, 0 for a source that
    /// stands.
    void async(uint32_t period) { async_period_ = period; }

    /// The ADC clock's period in core cycles.
    uint32_t period() const {
        constexpr uint8_t sync[4] = {0, 2, 4, 1};
        const uint32_t mode = regs_.get(Cfgr2::reg, Cfgr2::ckmode);
        return mode != 0u ? sync[mode]
                          : async_period_ * adc_presc_divisor(static_cast<AdcPresc>(regs_.get(Ccr::reg, Ccr::presc)));
    }

    /// The interrupt output.
    bool raised() const { return (regs_.get(Isr::reg) & regs_.get(Regs::Ier::reg)) != 0u; }
    /// The DMA request: a datum waits, and no overrun blocks it (15.5.5).
    bool dma() const {
        return regs_.has(Cfgr1::reg, Cfgr1::dmaen) && regs_.has(Isr::reg, Isr::eoc) && !regs_.has(Isr::reg, Isr::ovr) &&
               !frozen_;
    }
    /// Conversions ended since time zero, and how many times auto-off woke the
    /// converter for one.
    uint32_t conversions() const { return conversions_; }
    uint32_t wakes() const { return wakes_; }

    /// An edge on the trigger input of code `code`.
    void edge(uint8_t code, bool rising) {
        const uint32_t edges = regs_.get(Cfgr1::reg, Cfgr1::exten);
        if (regs_.get(Cfgr1::reg, Cfgr1::extsel) == code && (edges & (rising ? 1u : 2u)) != 0u) {
            trigger(half());
        }
    }

    // ---- the bus's side -------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!gate_) {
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
        return value;
    }
    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("written with its clock gate closed");
            return;
        }
        if (offset == Cr::reg.offset) {
            command(value, bytes);
            return;
        }
        // 15.12.3: "the software is allowed to update the calibration factor by
        // writing ADC_CALFACT only when ADEN = 1 and ADSTART = 0".
        if (offset == Regs::Calfact::reg.offset && (!enabled() || starting() || running())) {
            regs_.breach("CALFACT written with the converter not enabled and idle");
            return;
        }
        const uint32_t before = regs_.get(Cfgr1::reg);
        const uint32_t ccr = regs_.get(Ccr::reg);
        // 15.12.4, 15.12.9: "if CCRDY is not yet asserted after channel
        // configuration (...), the value written to this bit is ignored".
        constexpr uint32_t reading = Cfgr1::chselrmod | Cfgr1::scandir;
        if (selected_ != never && (offset == Regs::Chselr::reg.offset ||
                                   (offset == Cfgr1::reg.offset && ((before ^ value) & reading) != 0u))) {
            regs_.breach("the channels written again before CCRDY (15.12.9)");
            if (offset == Regs::Chselr::reg.offset) {
                return;
            }
            value = (value & ~reading) | (before & reading);
        }
        if (offset == Regs::Chselr::reg.offset && regs_.has(Cfgr1::reg, Cfgr1::chselrmod)) {
            regs_.put(Regs::Chselr::reg, value);   // the other face, all of its bits defined (15.12.10)
        } else {
            regs_.software_write(offset, value, bytes);
        }
        if (offset == Isr::reg.offset) {
            resume();
        } else if (offset == Regs::Chselr::reg.offset) {
            choose();
        } else if (offset == Cfgr1::reg.offset) {
            if (((before ^ regs_.get(Cfgr1::reg)) & reading) != 0u) {
                choose();
            }
            // 15.4.1: "it is forbidden to set both bits DISCEN = 1 and CONT = 1".
            if (discontinuous() && regs_.has(Cfgr1::reg, Cfgr1::cont)) {
                regs_.breach("DISCEN and CONT both set (15.4.1)");
            }
        } else if (offset == Cfgr2::reg.offset) {
            if (regs_.get(Cfgr2::reg, Cfgr2::ovss) > 8u) {
                regs_.breach("OVSS past 8 (15.12.5)");
            }
        } else if (offset == Ccr::reg.offset) {
            if (regs_.get(Ccr::reg, Ccr::presc) > 11u) {
                regs_.breach("a reserved code of PRESC (15.12.16)");
            }
            for (uint8_t i = 0; i < 3u; ++i) {
                if (((ccr ^ regs_.get(Ccr::reg)) & (1u << (Ccr::vrefen.pos + i))) != 0u) {
                    since_[i] = SimBus::now();
                }
            }
        }
    }
    uint64_t next() const {
        const uint64_t h = std::min({calibrated_, ready_, disabled_, stopped_, selected_, phase_end_});
        // With no clock nothing ends.
        return h == never || period() == 0u ? SimBus::never : (h + 1u) / 2u;
    }
    void run() {
        if (period() == 0u) {
            return;
        }
        const uint64_t h = half();
        if (calibrated_ <= h) {
            calibrated_ = never;
            // 15.3.3: ADCAL "is then cleared by hardware as soon the calibration
            // completes"; "the calibration factor minus one can then be read
            // from bits 6:0 of the ADC_DR or ADC_CALFACT registers".
            regs_.set(Cr::reg, Cr::adcal, 0);
            regs_.set(Isr::reg, Isr::eocal, 1);
            applied_ = static_cast<uint8_t>(fit_.factor - 1u);
            regs_.put(Regs::Calfact::reg, applied_);
            regs_.put(Regs::Dr::reg, applied_);
            no_enable_before_ = h + cycles(4);
        }
        if (selected_ <= h) {
            selected_ = never;
            regs_.set(Isr::reg, Isr::ccrdy, 1);
        }
        if (ready_ <= h) {
            ready_ = never;
            regs_.set(Isr::reg, Isr::adrdy, 1);
            asleep_ = false;
            rested_ = h;
        }
        if (disabled_ <= h) {
            disabled_ = never;
            regs_.set(Cr::reg, Cr::aden, 0);
            regs_.set(Cr::reg, Cr::addis, 0);
            asleep_ = true;
        }
        if (stopped_ <= h) {
            stopped_ = never;
            regs_.set(Cr::reg, Cr::adstp, 0);
            regs_.set(Cr::reg, Cr::adstart, 0);
            abandon();
        }
        if (phase_end_ <= h) {
            const uint64_t t = phase_end_;
            phase_end_ = never;
            phase_over(t);
        }
    }

private:
    enum class Phase : uint8_t { rest, sampling, converting };
    static constexpr uint64_t never = SimBus::never;

    // ---- time: half cycles of the core, so that half an ADC cycle is whole ------

    static uint64_t half() { return 2u * SimBus::now(); }
    uint64_t cycles(uint32_t n) const { return uint64_t{2} * n * period(); }
    uint64_t half_cycles(uint32_t n) const { return uint64_t{n} * period(); }
    uint64_t on_edge(uint64_t h) const {
        const uint64_t p = cycles(1);
        return p == 0u ? h : (h + p - 1u) / p * p;
    }
    /// From a trigger to the sampling: 6.5, 12.5 or 3.5 PCLK cycles in the
    /// synchronous modes, 2 to 3 ADC cycles in the asynchronous one (DS13560
    /// table 62, tLATR); a cycle more with LFTRIG (15.4.6).
    uint64_t latency(uint64_t h) const {
        constexpr uint8_t sync[4] = {0, 13, 25, 7};
        const uint32_t mode = regs_.get(Cfgr2::reg, Cfgr2::ckmode);
        const uint64_t at = mode != 0u ? h + sync[mode] : on_edge(h) + cycles(2);
        return regs_.has(Cfgr2::reg, Cfgr2::lftrig) ? at + cycles(1) : at;
    }

    // ---- the state and the configuration as they count ----------------------------------

    bool enabled() const { return regs_.has(Cr::reg, Cr::aden); }
    bool starting() const { return ready_ != never; }
    bool running() const { return regs_.has(Cr::reg, Cr::adstart); }
    bool off() const { return (regs_.get(Cr::reg) & Cr::commands) == 0u; }
    bool powered() const { return regulator_at_ <= SimBus::now(); }
    bool software() const { return !regs_.has(Cfgr1::reg, Cfgr1::exten); }
    bool oversampling() const { return regs_.has(Cfgr2::reg, Cfgr2::ovse); }
    bool triggered_sum() const { return oversampling() && regs_.has(Cfgr2::reg, Cfgr2::tovs); }
    /// 15.8.3: "If the TOVS bit is set, the content of the DISCEN bit is ignored
    /// and considered as 1".
    bool discontinuous() const { return regs_.has(Cfgr1::reg, Cfgr1::discen) || triggered_sum(); }
    AdcRes resolution() const { return static_cast<AdcRes>(regs_.get(Cfgr1::reg, Cfgr1::res)); }

    /// The sequence, in the order it is converted (15.3.8); its length.
    uint8_t sequence(std::array<uint8_t, 19>& order) const {
        const uint32_t word = regs_.get(Regs::Chselr::reg);
        uint8_t n = 0;
        if (regs_.has(Cfgr1::reg, Cfgr1::chselrmod)) {
            for (uint8_t i = 0; i < 8u && ((word >> (4u * i)) & 0xFu) != 0xFu; ++i) {
                order[n++] = static_cast<uint8_t>((word >> (4u * i)) & 0xFu);
            }
            return n;
        }
        const bool backward = regs_.has(Cfgr1::reg, Cfgr1::scandir);
        for (uint8_t i = 0; i < 19u; ++i) {
            const uint8_t ch = backward ? static_cast<uint8_t>(18u - i) : i;
            if ((word & (1u << ch)) != 0u) {
                order[n++] = ch;
            }
        }
        return n;
    }
    AdcSampleTime sample_code(uint8_t ch) const {
        const uint32_t smpr = regs_.get(Regs::Smpr::reg);
        return static_cast<AdcSampleTime>(((Regs::Smpr::smpsel.in(smpr) >> ch) & 1u) != 0u ? Regs::Smpr::smp2.in(smpr)
                                                                                           : Regs::Smpr::smp1.in(smpr));
    }

    // ---- ADC_CR -----------------------------------------------------------------------

    void command(uint32_t value, uint8_t bytes) {
        const uint32_t before = regs_.get(Cr::reg);
        if (((value ^ before) & Cr::advregen) != 0u && (before & Cr::commands) != 0u) {
            regs_.breach("ADVREGEN changed with the converter not disabled (15.12.3)");
        }
        // A command bit written 0 does nothing (15.12.3, `rs`).
        regs_.software_write(Cr::reg.offset, value & ~Cr::commands, bytes);
        if (!regs_.has(Cr::reg, Cr::advregen)) {
            regulator_at_ = never;
        } else if (regulator_at_ == never) {
            regulator_at_ = SimBus::now() + fit_.regulator;
        }

        const uint32_t asked = value & Cr::commands & ~before;
        if ((asked & Cr::adcal) != 0u) {
            if (!off() || !powered() || regs_.has(Cfgr1::reg, Cfgr1::autoff) || regs_.has(Cfgr1::reg, Cfgr1::dmaen)) {
                regs_.breach("ADCAL set outside the four conditions of 15.3.3");
            } else {
                clocked();
                regs_.set(Cr::reg, Cr::adcal, 1);
                calibrated_ = on_edge(half()) + cycles(calibration_cycles);
            }
        }
        if ((asked & Cr::aden) != 0u && !regs_.has(Cr::reg, Cr::adcal) && half() >= no_enable_before_) {
            if (!off() || !powered()) {
                regs_.breach("ADEN set with a command standing or the regulator not up (15.12.3)");
            } else {
                clocked();
                regs_.set(Cr::reg, Cr::aden, 1);
                // 15.3.4's note: in auto-off "the power-on/off phases are performed
                // automatically, by hardware and the ADRDY flag is not set".
                ready_ = regs_.has(Cfgr1::reg, Cfgr1::autoff) ? never : on_edge(half()) + cycles(startup_cycles);
                no_disable_before_ = half() + cycles(10);
            }
        }
        if ((asked & Cr::addis) != 0u) {
            if (!enabled() || running()) {
                regs_.breach("ADDIS set with the converter disabled, or converting (15.12.3)");
            } else {
                if (half() < no_disable_before_) {
                    regs_.breach("ADDIS set within ten ADC cycles of ADEN (15.3.4)");
                }
                regs_.set(Cr::reg, Cr::addis, 1);
                ready_ = never;
                disabled_ = on_edge(half()) + cycles(2);
            }
        }
        if ((asked & Cr::adstart) != 0u) {
            begin_sequence();
        }
        if ((asked & Cr::adstp) != 0u) {
            if (!running() && (looked_ & Cr::adstart.mask) != 0u) {
                // The sequence ended after the software's last look at ADC_CR: a stop that
                // comes then is late, and no software can help it.
            } else if (!running() || regs_.has(Cr::reg, Cr::addis)) {
                regs_.breach("ADSTP set with no conversion under way (15.12.3)");
            } else {
                regs_.set(Cr::reg, Cr::adstp, 1);
                stopped_ = on_edge(half()) + cycles(2);
            }
        }
    }
    void begin_sequence() {
        // 15.12.3: "software is allowed to set ADSTART only when ADEN = 1 and
        // ADDIS = 0 (ADC is enabled and there is no pending request to disable
        // the ADC)"; 15.3.4 has ADRDY waited for in between.
        if (!enabled() || starting() || regs_.has(Cr::reg, Cr::addis)) {
            regs_.breach("ADSTART set with the converter not ready (15.12.3)");
            return;
        }
        // 15.3.12: "otherwise the value written to ADSTART is ignored".
        if (selected_ != never) {
            regs_.breach("ADSTART set before CCRDY (15.3.12)");
            return;
        }
        std::array<uint8_t, 19> order{};
        if (sequence(order) == 0u) {
            regs_.breach("ADSTART set with no channel selected");
            return;
        }
        regs_.set(Cr::reg, Cr::adstart, 1);
        frozen_ = false;
        applied_ = static_cast<uint8_t>(regs_.get(Regs::Calfact::reg));   // "injected" at the next start (15.3.3)
        if (software()) {
            trigger(half());
        }
    }
    void clocked() const {
        const uint32_t p = period();
        if (p == 0u) {
            regs_.breach("commanded with no clock");
        } else if (core_hz / p < min_hz || core_hz / p > max_hz) {
            regs_.breach("used at a clock outside its limits");
        }
    }

    // ---- the sequencer ----------------------------------------------------------------

    /// CHSELR, CHSELRMOD or SCANDIR written: in force, and CCRDY up, some
    /// cycles later (15.3.8).
    void choose() {
        // 15.12.1: "it must clear the CCRDY flag before proceeding with a new
        // configuration".
        if (regs_.has(Isr::reg, Isr::ccrdy)) {
            regs_.breach("the channels written with CCRDY still up (15.12.1)");
        }
        rank_ = 0;
        selected_ = on_edge(half()) + cycles(selection_cycles);
    }
    void trigger(uint64_t h) {
        // 15.4: "any hardware triggers which occur while a conversion is ongoing
        // are ignored", and so are those in wait mode's delay (15.6.1).
        if (!running() || frozen_ || on_ || regs_.has(Cr::reg, Cr::adstp) || waiting()) {
            return;
        }
        on_ = true;
        first_ = true;
        begin(latency(h));
    }
    /// Wait mode: "a new conversion can start only if the previous data has been
    /// treated, once the ADC_DR register has been read or if the EOC bit has
    /// been cleared" (15.6.1).
    bool waiting() const { return regs_.has(Cfgr1::reg, Cfgr1::wait) && regs_.has(Isr::reg, Isr::eoc); }
    void resume() {
        if (phase_ == Phase::rest && on_ && !waiting()) {
            begin(on_edge(half()));
        }
    }

    void begin(uint64_t at) {
        std::array<uint8_t, 19> order{};
        const uint8_t length = sequence(order);
        now_ = order[rank_ < length ? rank_ : 0u];
        last_ = rank_ + 1u >= length;
        // 15.4.6: LFTRIG has "any trigger" rearm the converter, and "for Wait
        // mode, only the first trigger"; "it is not necessary (...) when AUTOFF
        // bit is set".
        if (half() - rested_ > 2u * uint64_t{idle_us} * (core_hz / 1'000'000u) && !regs_.has(Cfgr1::reg, Cfgr1::autoff) &&
            !(first_ && regs_.has(Cfgr2::reg, Cfgr2::lftrig))) {
            regs_.breach("a conversion begun after a rest longer than tIDLE (15.4.6)");
        }
        if (asleep_) {
            ++wakes_;
            asleep_ = false;
            at += cycles(wake_cycles);
        }
        phase_ = Phase::sampling;
        phase_from_ = at;
        const AdcSampleTime s = sample_code(now_);
        // ES0548 2.6.4: one cycle more at the two shortest, in a single
        // conversion and in the first of a sequence.
        const bool longer = first_ && s <= AdcSampleTime::cycles3_5;
        first_ = false;
        phase_end_ = at + half_cycles(adc_sample_half_cycles(s) + (longer ? 2u : 0u));
        if (now_ >= fit_.channels.size() || fit_.channels[now_].kind == SimAdcSource::Kind::none) {
            regs_.breach("channel " + std::to_string(now_) + " converted, which is joined to nothing");
        } else if (fit_.channels[now_].kind == SimAdcSource::Kind::pad &&
                   SimPads::mode(fit_.channels[now_].pad) != SimPadMode::analog) {
            regs_.breach("a pad converted that is not in analog mode");
        }
    }

    void phase_over(uint64_t t) {
        if (phase_ == Phase::sampling) {
            sample(t);
            regs_.set(Isr::reg, Isr::eosmp, 1);
            phase_ = Phase::converting;
            phase_end_ = t + half_cycles(adc_sar_half_cycles(resolution()));
            return;
        }
        ++conversions_;
        phase_ = Phase::rest;
        rested_ = t;
        const uint32_t raw = quantize();
        if (oversampling()) {
            sum_ += raw >> (2u * static_cast<uint32_t>(resolution()));
            if (++count_ < (2u << regs_.get(Cfgr2::reg, Cfgr2::ovsr))) {
                if (triggered_sum()) {
                    trigger_over();
                } else {
                    begin(t);
                }
                return;
            }
            // 15.8: shifted right by OVSS, "rounded to the nearest value", then
            // truncated to 16 bits; the watchdogs see DR[15:4] (15.8.2).
            const uint32_t shift = regs_.get(Cfgr2::reg, Cfgr2::ovss);
            const uint32_t value = ((sum_ + (shift == 0u ? 0u : (1u << shift) >> 1u)) >> shift) & 0xFFFFu;
            sum_ = count_ = 0;
            watch(value >> 4);
            store(value);
        } else {
            watch(raw);   // on the raw datum, before the alignment (15.7.1)
            store(formed(raw));
        }
        if (last_) {
            rank_ = 0;
            regs_.set(Isr::reg, Isr::eos, 1);
            if (!regs_.has(Cfgr1::reg, Cfgr1::cont)) {
                trigger_over();
                return;
            }
        } else {
            ++rank_;
            if (discontinuous()) {
                trigger_over();
                return;
            }
        }
        if (waiting()) {   // until resume(); auto-off sleeps meanwhile (15.6.2)
            asleep_ = regs_.has(Cfgr1::reg, Cfgr1::autoff);
        } else {
            begin(t);
        }
    }
    /// What one trigger started is over.
    void trigger_over() {
        on_ = false;
        asleep_ = regs_.has(Cfgr1::reg, Cfgr1::autoff);
        if (software()) {
            regs_.set(Cr::reg, Cr::adstart, 0);
        }
    }
    void abandon() {
        on_ = false;
        rank_ = 0;
        sum_ = count_ = 0;
        if (phase_ != Phase::rest) {
            rested_ = half();
        }
        phase_ = Phase::rest;
        phase_end_ = never;
        asleep_ = asleep_ || regs_.has(Cfgr1::reg, Cfgr1::autoff);
    }

    // ---- the data ---------------------------------------------------------------------

    /// The end of a sampling: the capacitor takes the source's voltage, or as
    /// much of the way to it as the time allowed. The start-up and sampling
    /// times are DS13560's tables 27, 69 and 70.
    void sample(uint64_t t) {
        const SimAdcSource& s = fit_.channels[now_ < fit_.channels.size() ? now_ : 0u];
        const uint64_t spent = (t - phase_from_) / 2u;
        uint64_t needed = 0;   // cycles
        int64_t uv = 0;
        const auto internal = [&](const Field& f, uint32_t level, uint32_t start_us, uint32_t sample_us) {
            needed = uint64_t{sample_us} * (core_hz / 1'000'000u);
            const bool up = regs_.has(Ccr::reg, f) && SimBus::now() - since_[f.pos - Ccr::vrefen.pos] >=
                                                          uint64_t{start_us} * (core_hz / 1'000'000u);
            return up ? static_cast<int64_t>(level) : int64_t{0};
        };
        switch (s.kind) {
            case SimAdcSource::Kind::pad: uv = SimAnalog::pad_uv(s.pad); break;
            case SimAdcSource::Kind::vrefint: uv = internal(Ccr::vrefen, SimAdcV2Sources::vrefint_uv, 12, 4); break;
            case SimAdcSource::Kind::temperature:
                uv = internal(Ccr::tsen, SimAdcV2Sources::sensor_uv(SimAnalog::celsius), 120, 5);
                break;
            case SimAdcSource::Kind::battery: uv = internal(Ccr::vbaten, SimAnalog::battery_uv / 3u, 0, 12); break;
            case SimAdcSource::Kind::none: break;
        }
        held_uv_ = spent >= needed
                       ? uv
                       : held_uv_ + (uv - held_uv_) * static_cast<int64_t>(spent) / static_cast<int64_t>(needed);
    }
    /// The conversion: twelve bits, the low ones zero at a lower resolution.
    uint32_t quantize() const {
        const int64_t vref = SimAnalog::vref_uv;
        int64_t code = (held_uv_ * 4096 + vref / 2) / vref;
        code += static_cast<int64_t>(applied_) - fit_.factor;
        code += static_cast<int64_t>(SimBus::draw(2u * SimAnalog::noise)) - SimAnalog::noise;
        code = std::clamp<int64_t>(code, 0, 4095);
        const uint32_t low = (1u << (2u * static_cast<uint32_t>(resolution()))) - 1u;
        return static_cast<uint32_t>(code) & ~low;
    }
    /// Figure 44: left-aligned, the datum's top at bit 15, six bits at bit 7.
    uint32_t formed(uint32_t raw) const {
        const uint32_t res = static_cast<uint32_t>(resolution());
        if (!regs_.has(Cfgr1::reg, Cfgr1::align)) {
            return raw >> (2u * res);
        }
        return res == 3u ? raw >> 4 : raw << 4;
    }
    void watch(uint32_t v) {
        const auto outside = [&](const Register& tr) {
            return v < Regs::Awd1tr::lt.in(regs_.get(tr)) || v > Regs::Awd1tr::ht.in(regs_.get(tr));
        };
        // ES0548 2.6.3: on a single channel, only when it is the first of the
        // sequence.
        const bool single = regs_.has(Cfgr1::reg, Cfgr1::awd1sgl);
        if (regs_.has(Cfgr1::reg, Cfgr1::awd1en) &&
            (!single || (regs_.get(Cfgr1::reg, Cfgr1::awd1ch) == now_ && rank_ == 0u)) && outside(Regs::Awd1tr::reg)) {
            regs_.set(Isr::reg, Isr::awd1, 1);
        }
        if ((regs_.get(Regs::Awd2cr::reg) & (1u << now_)) != 0u && outside(Regs::Awd2tr::reg)) {
            regs_.set(Isr::reg, Isr::awd2, 1);
        }
        if ((regs_.get(Regs::Awd3cr::reg) & (1u << now_)) != 0u && outside(Regs::Awd3tr::reg)) {
            regs_.set(Isr::reg, Isr::awd3, 1);
        }
    }
    /// 15.5.2: OVR "if the EOC flag is still at 1 at the time when a new
    /// conversion completes"; with OVRMOD = 0 the old datum stays and, "if OVR
    /// remains at 1, further conversions can be performed but the resulting
    /// data is discarded".
    void store(uint32_t value) {
        if (regs_.has(Isr::reg, Isr::eoc)) {
            regs_.set(Isr::reg, Isr::ovr, 1);
        }
        if (regs_.has(Isr::reg, Isr::ovr) && !regs_.has(Cfgr1::reg, Cfgr1::ovrmod)) {
            return;
        }
        regs_.put(Regs::Dr::reg, value);
        regs_.set(Isr::reg, Isr::eoc, 1);
    }
    uint32_t take() {
        const uint32_t value = regs_.get(Regs::Dr::reg);
        regs_.set(Isr::reg, Isr::eoc, 0);
        if (SimBus::last_beat() && regs_.has(Cfgr1::reg, Cfgr1::dmaen) && !regs_.has(Cfgr1::reg, Cfgr1::dmacfg)) {
            // The one-shot block is over (15.5.5): the conversion aborted, the
            // sequence reset, no request more; ADSTART falls (15.3.12's note).
            abandon();
            frozen_ = true;
            regs_.set(Cr::reg, Cr::adstart, 0);
        } else {
            resume();
        }
        return value;
    }

    static constexpr uint32_t calibration_cycles = 82;   // DS13560 table 62
    static constexpr uint32_t startup_cycles = 28;       // the same, tSTAB: two conversions
    static constexpr uint32_t wake_cycles = 28;
    static constexpr uint32_t selection_cycles = 3;
    static constexpr uint32_t idle_us = 100;             // DS13560 table 62, tIDLE at most

    SimRegisters regs_;
    SimAdcFit fit_{};
    bool gate_ = false;
    uint32_t async_period_ = 1;

    // Instants: the regulator's in core cycles, the others in half cycles.
    uint64_t regulator_at_ = never;
    uint64_t calibrated_ = never;
    uint64_t no_enable_before_ = 0;
    uint64_t no_disable_before_ = 0;
    uint64_t ready_ = never;
    uint64_t disabled_ = never;
    uint64_t stopped_ = never;
    uint64_t selected_ = never;   ///< when the channels written are in force
    uint64_t rested_ = 0;         ///< since when no conversion runs: the last one's end, or ADRDY
    std::array<uint64_t, 3> since_{};

    // The conversion in hand.
    Phase phase_ = Phase::rest;
    uint64_t phase_from_ = 0;
    uint64_t phase_end_ = never;
    uint8_t now_ = 0;        ///< its channel
    bool last_ = false;      ///< the sequence's last
    bool first_ = false;     ///< the first since the trigger
    int64_t held_uv_ = 0;
    uint8_t applied_ = 0;    ///< the calibration factor in the analog part

    bool on_ = false;        ///< a trigger was taken and its conversions are not over
    bool asleep_ = true;     ///< auto-off has the analog part down
    bool frozen_ = false;    ///< a one-shot DMA block is over
    uint32_t looked_ = 0;    ///< ADC_CR as the software last read it
    uint8_t rank_ = 0;
    uint32_t sum_ = 0;
    uint32_t count_ = 0;
    uint32_t conversions_ = 0;
    uint32_t wakes_ = 0;
};

// =============================================================================
// The chip's table
// =============================================================================

/// The asynchronous clock's choices: the core's clock, a quarter of it (an
/// oscillator that a test may stop), and one whose rate the table does not
/// know.
enum class SimAdcClock : uint8_t { core = 0, quarter = 1, stated = 2 };
/// `absent` comes from a timer the chip lacks.
enum class SimAdcTrigger : uint8_t { pacer = 3, other = 6, absent = 1 };
enum class SimAdcInput : uint8_t { temperature = 12, vrefint = 13, vbat = 14 };

/// The simulated chip's table for the block (AdcV2Chip): PA0 to PA7 on
/// channels 0 to 7, PB0 to PB2 on 8 to 10, PB7 on 11, the internal sources on 12
/// to 14, PA11 and PA12 on 15 and 16, PC4 and PC5 on 17 and 18.
struct SimAdc : SimDmaChip {
    using Trigger = SimAdcTrigger;
    using AsyncSource = SimAdcClock;
    using Input = SimAdcInput;

    static constexpr uint8_t channels = 19;
    static constexpr uint8_t dma_request = 5;

    static SimAdcV2& model() { return model_; }

    static constexpr bool present() { return true; }
    static AdcV2Regs::Block<SimWord>& regs() { return model_.block; }
    static constexpr uint8_t irq() { return 12; }
    static constexpr bool channel_external(uint8_t ch) { return ch < channels && (ch < 12u || ch > 14u); }

    static void bus_clock(bool on) {
        SimBus::idle();
        model_.gate(on);
    }
    static bool bus_clock() {
        SimBus::idle();
        return model_.gate();
    }
    static void reset() {
        SimBus::idle();
        model_.reset();
    }

    static constexpr Trigger trigger_default = Trigger::pacer;
    static constexpr uint8_t trigger_code(Trigger t) {
        return t == Trigger::pacer || t == Trigger::other ? static_cast<uint8_t>(t) : uint8_t{0xFF};
    }

    static constexpr AsyncSource async_default = AsyncSource::quarter;
    static constexpr bool async_known(AsyncSource s) { return static_cast<uint8_t>(s) <= 2u; }
    static bool async_running(AsyncSource s) {
        SimBus::idle();
        return s == AsyncSource::core || (s == AsyncSource::quarter ? quarter_runs : stated_runs);
    }
    static constexpr bool async_is_core(AsyncSource s) { return s == AsyncSource::core; }
    static constexpr uint32_t async_hz(AsyncSource s, uint32_t core_hz, uint32_t stated) {
        return s == AsyncSource::core ? core_hz : s == AsyncSource::quarter ? 16'000'000u : stated;
    }
    static void async_select(AsyncSource s) {
        SimBus::idle();
        async_ = s;
        model_.async(s == AsyncSource::core ? 1u : s == AsyncSource::quarter ? 4u : 8u);
    }
    static AsyncSource async_selected() {
        SimBus::idle();
        return async_;
    }
    static bool pclk_duty_ok() { return duty_ok; }
    static inline bool quarter_runs = true;
    static inline bool stated_runs = false;   ///< an eighth of the core's rate
    static inline bool duty_ok = true;
    /// The factor the next power_on()'s converter must end at.
    static inline uint8_t factor = 0x37;

    static constexpr uint32_t min_hz = SimAdcV2::min_hz;
    static constexpr uint32_t max_hz = SimAdcV2::max_hz;
    static constexpr uint32_t regulator_us = 20;

    static constexpr uint8_t input_channel(Input in) {
        const uint8_t ch = static_cast<uint8_t>(in);
        return ch >= 12u && ch <= 14u ? ch : uint8_t{0xFF};
    }

    /// The factory's measurements, at 3.0 V, 30 and 130 degrees.
    struct Factory {
        static constexpr uint16_t characterization_mv = 3000;
        static constexpr int16_t ts_cal1_celsius = 30;
        static constexpr int16_t ts_cal2_celsius = 130;
        static constexpr uint16_t code(uint32_t uv) {
            return static_cast<uint16_t>((uint64_t{uv} * 4096u + 1'500'000u) / 3'000'000u);
        }
        static uint16_t vrefint_cal() { return vrefint_blank ? uint16_t{0} : code(SimAdcV2Sources::vrefint_uv); }
        static uint16_t ts_cal1() { return code(SimAdcV2Sources::sensor_uv(30)); }
        /// Blank on the parts whose data sheet does not give it.
        static uint16_t ts_cal2() { return ts_cal2_blank ? uint16_t{0} : code(SimAdcV2Sources::sensor_uv(130)); }
        static inline bool vrefint_blank = false;
        static inline bool ts_cal2_blank = false;
    };

    static constexpr SimAdcSource source(uint8_t ch) {
        using K = SimAdcSource::Kind;
        if (ch < 8u) return {K::pad, {'A', ch}};
        if (ch < 11u) return {K::pad, {'B', static_cast<uint8_t>(ch - 8u)}};
        switch (ch) {
            case 11: return {K::pad, {'B', 7}};
            case 12: return {K::temperature, {}};
            case 13: return {K::vrefint, {}};
            case 14: return {K::battery, {}};
            case 15: return {K::pad, {'A', 11}};
            case 16: return {K::pad, {'A', 12}};
            case 17: return {K::pad, {'C', 4}};
            case 18: return {K::pad, {'C', 5}};
            default: return {};
        }
    }

    // ---- the machine ----------------------------------------------------------------

    static void edge(Trigger t, bool rising) { model_.edge(trigger_code(t), rising); }

    /// Time zero: the converter behind its closed gate, on the bus, on its
    /// interrupt line and on the multiplexer's request 5. The RCC's selector
    /// starts at the core's clock (5.4.21).
    static void power_on(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimDmaChip::reset(pace, dma);
        SimAnalog::reset();
        quarter_runs = duty_ok = true;
        stated_runs = false;
        Factory::vrefint_blank = Factory::ts_cal2_blank = false;
        SimAdcFit fit{.factor = factor};
        for (uint8_t ch = 0; ch < channels; ++ch) {
            fit.channels[ch] = source(ch);
        }
        model_.power_on(fit);
        async_ = AsyncSource::core;
        SimBus::attach(model_, &model_.block, sizeof model_.block);
        SimBus::wire(irq(), [](const void* self) { return static_cast<const SimAdcV2*>(self)->raised(); }, &model_);
        mux().source(dma_request, [](const void* self) { return static_cast<const SimAdcV2*>(self)->dma(); }, nullptr,
                     &model_);
    }

private:
    static inline SimAdcV2 model_{"ADC"};
    static inline AsyncSource async_ = AsyncSource::core;
};

static_assert(AdcV2Chip<SimAdc>);

/// A timer's output joined to the trigger called `pacer`: a rising edge every
/// `period` cycles, a falling one `high` after it. A device of the bus with no
/// registers; attach() it after SimAdc::power_on().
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
    }
    void stop() { next_ = SimBus::never; }

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return next_; }
    void run() {
        level_ = !level_;
        next_ += level_ ? high_ : period_ - high_;
        SimAdc::edge(SimAdcTrigger::pacer, level_);
    }

private:
    uint32_t period_ = 0;
    uint32_t high_ = 0;
    uint64_t next_ = SimBus::never;
    bool level_ = false;
};

} // namespace brio
