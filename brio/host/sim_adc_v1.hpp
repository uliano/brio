/*
 * sim_adc_v1.hpp
 *
 * ST's ADC, version 1, made of RAM: a model of one converter on the
 * simulated bus (brio/host/sim_bus.hpp), written from the manual (RM0090
 * chapter 13, section numbers below), a model of the three registers the
 * converters share, and SimAdc and SimAdcAlone, two simulated chips' tables
 * for the driver (AdcV1Chip, brio/st/adc_v1.hpp): three converters behind a
 * bus at half the core's clock, and one at the core's own.
 *
 *     using Adc1 = brio::AdcV1<brio::SimAdc, 1>;
 *     brio::SimAdc::reset({.access = 8});                 // time zero: pads, DMA, three converters
 *     brio::SimAnalog::drive({'A', 4}, 1'650'000);        // PA4 at 1.65 V
 *     ...                                                 // the driver's verbs
 *
 * WHAT IT HAS. The regular group with its sixteen ranks, single,
 * continuous and discontinuous, started by software or by an edge; the
 * injected group of four, by itself, over a regular conversion or after the
 * regular sequence; the overrun and what it blocks; the DMA requests,
 * one-shot and for ever; the watchdog; the offsets, the alignment, the four
 * resolutions; the internal inputs with their switches and start-ups; the
 * dual and triple modes with their three transfer modes.
 *
 * TIME is the converter's: cycles of ADCCLK, which is PCLK2 divided by
 * ADCPRE. A regular group starts two of them and one of PCLK2 after the
 * clock's next edge, an injected one three and one (the most the data
 * sheets give: DS10693 table 74), and conversions that follow each other do
 * so with nothing in between.
 *
 * A VOLTAGE is SimAnalog's. A conversion reads it at the END of its
 * sampling, into a capacitor that keeps the last channel's charge: an
 * internal source sampled for less than the data sheet asks reads in
 * between. The datum has a count of noise either way.
 *
 * What is a breach, beside the rules the description carries: a start on a
 * converter that is off or not yet stabilized; a software start of a group
 * that runs; ADON back up before the converter's clock saw it down; the
 * modes, a resolution, an alignment, a divider, a sampling time changed
 * under a conversion they shape; an injected trigger inside an injected
 * group; both groups discontinuous, or auto-injection with a trigger of its
 * own; a slave's own trigger in a dual or triple mode, a reserved mode, one
 * pad sampled by two joined converters at once; a clock outside the limits;
 * a pad converted that is not in analog mode; an access with the clock gate
 * closed.
 *
 * TWO ASSUMPTIONS HAVE A SWITCH, for the chapter can be read both ways and
 * the driver has to be right in both (SimAdcV1::rank_kept, ::window_late).
 * Clearing ADON puts both groups back to their first rank, which no sentence
 * of 13.3.1 says; with the switch the rank stays, and only a sequence
 * register modified with ADON clear brings its group back to the first, which
 * is 13.3.3's "reset" and an assumption too. The watchdog's new thresholds
 * judge the first conversion after a write made at rest; with the switch
 * they are "effective when the next conversion is complete" to the letter
 * (13.13.7), and that conversion is still judged by the old ones.
 *
 * WHERE THE MANUAL IS SILENT the model takes the case that is harder for the
 * driver: an overrun is judged on whether the datum was READ, whatever
 * software did to EOC; the datum that found the register full is lost and
 * the old one stays; a sequence cut short by an overrun goes on from the rank
 * it lost, unless ADON went down; a DMA request falls when the DMA
 * reads the datum or the DMA bit is written 0, and at the core's read or not,
 * at random; a thresholds' write inside a conversion counts for it or
 * not, at random (13.13.7 gives it a delay); a DMA bit set with an unread
 * datum in the register asks for it; a 0 written over a software start that
 * has not begun withdraws it. Writing a sequence register under a
 * conversion ends the group, and nothing but a new trigger starts it again,
 * which is the errata's sentence for a software start and the bench's for a
 * hardware one: no breach, for the suite stages it.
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
#include "host/sim_dma.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/adc_v1.hpp"
#include "st/regs/adc_common_v1.hpp"
#include "st/regs/adc_v1.hpp"

namespace brio {

/// The internal sources of the simulated chips: the reference, and the
/// sensor's line, 760 mV at 25 C and 2.5 mV a degree.
struct SimAdcV1Sources {
    static constexpr uint32_t vrefint_uv = 1'210'000;
    static constexpr uint32_t sensor_uv(int32_t c) { return static_cast<uint32_t>(760'000 + 2'500 * (c - 25)); }
};

/// What a channel of a converter is joined to. `shared` is one line with two
/// sources behind it, the sensor and the battery.
struct SimAdcSource {
    enum class Kind : uint8_t { none, pad, vrefint, temperature, battery, shared };
    Kind kind = Kind::none;
    SimPadName pad{};
};

/// What a converter of the model is made with.
struct SimAdcFit {
    uint32_t core_hz = 0;
    uint32_t ratio = 1;                ///< core cycles in one of PCLK2
    uint32_t divider = 4;              ///< of the battery
    std::array<SimAdcSource, 19> channels{};
};

class SimAdcV1;

/// The registers the converters share, and their clock.
class SimAdcCommonV1 {
public:
    using Regs = AdcCommonV1Regs;
    using Ccr = Regs::Ccr;

    Regs::Block<SimWord> block{};

    SimAdcCommonV1() : regs_(Regs::block, "ADC_COMMON") {}

    void power_on(SimAdcV1* first, uint8_t count, const SimAdcFit& fit) {
        first_ = first;
        count_ = count;
        fit_ = fit;
        reset();
    }
    void reset() {
        regs_.reset();
        since_ = {};
        turn_ = 0;
        restart_data();
    }

    /// ADCCLK's period in core cycles.
    uint32_t period() const { return fit_.ratio * 2u * (regs_.get(Ccr::reg, Ccr::adcpre) + 1u); }
    bool awake(const Field& f) const { return regs_.has(Ccr::reg, f); }
    uint64_t awake_since(const Field& f) const { return since_[f.pos - Ccr::vbate.pos]; }

    uint32_t mode() const { return regs_.get(Ccr::reg, Ccr::multi) & 0x0Fu; }
    /// Whether converter `n` is one of those the mode joins.
    bool joined(uint8_t n) const {
        const uint32_t multi = regs_.get(Ccr::reg, Ccr::multi);
        return multi != 0u && n <= ((multi & 0x10u) != 0u ? 3u : 2u);
    }
    bool regular_simultaneous() const { return mode() == 1u || mode() == 2u || mode() == 6u; }
    bool interleaved() const { return mode() == 7u; }
    bool injected_simultaneous() const { return mode() == 1u || mode() == 5u; }
    bool alternate() const { return mode() == 2u || mode() == 9u; }
    uint32_t delay() const { return regs_.get(Ccr::reg, Ccr::delay) + 5u; }

    /// A regular trigger, and an injected one, of converter `n`: to whom the
    /// mode sends it.
    inline void regular(uint8_t n, bool by_software);
    inline void injected(uint8_t n);
    /// The instant the last of the other joined converters stops sampling.
    inline uint64_t others_sample_until(uint8_t n) const;
    inline bool others_sample(uint8_t n, SimPadName pad) const;

    // ---- the common data (13.9) -------------------------------------------------

    bool carries(uint8_t n) const { return joined(n) && regs_.get(Ccr::reg, Ccr::dma) != 0u; }
    /// Converter `n`'s datum: false when its last one was not taken.
    bool take(uint8_t n, uint16_t data) {
        if (waits_[n - 1u]) {
            return false;
        }
        data_[n - 1u] = data;
        waits_[n - 1u] = true;
        return true;
    }
    void drop(uint8_t n) { waits_[n - 1u] = false; }
    /// One request: the next word of the storage order is there.
    bool dma() const { return open_ && regs_.get(Ccr::reg, Ccr::dma) != 0u && ready(); }

    // ---- the bus's side ---------------------------------------------------------

    inline uint32_t read(uint32_t offset, uint8_t bytes);
    inline void write(uint32_t offset, uint32_t value, uint8_t bytes);
    uint64_t next() const { return SimBus::never; }
    void run() {}

private:
    uint8_t members() const { return joined(3) ? 3u : 2u; }
    uint8_t after(uint8_t n) const { return static_cast<uint8_t>(n % members() + 1u); }
    /// "2&1 then 1&3 then 3&2" by pairs, "1 then 2 then 3" one by one.
    bool ready() const {
        return waits_[next_ - 1u] && (regs_.get(Ccr::reg, Ccr::dma) == 1u || waits_[after(next_) - 1u]);
    }
    void restart_data() {
        waits_ = {};
        next_ = 1;
        word_ = 0;
        open_ = true;
    }
    inline bool gated() const;
    inline void taken(uint8_t n);

    SimRegisters regs_;
    SimAdcV1* first_ = nullptr;
    uint8_t count_ = 0;
    SimAdcFit fit_{};
    std::array<uint64_t, 2> since_{};
    std::array<uint16_t, 3> data_{};
    std::array<bool, 3> waits_{};
    uint32_t word_ = 0;
    uint8_t next_ = 1;
    uint8_t turn_ = 0;
    bool open_ = true;
};

/// One converter.
class SimAdcV1 {
public:
    using Regs = AdcV1Regs;
    using Sr = Regs::Sr;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;

    Regs::Block<SimWord> block{};

    /// tSTAB's most, and the clock's limits (DS10693 table 74).
    static constexpr uint32_t stabilization_us = 3;
    static constexpr uint32_t min_hz = 600'000;
    static constexpr uint32_t max_hz = 36'000'000;

    /// The two switches (above); a test's, and no reset moves them.
    static inline bool rank_kept = false;
    static inline bool window_late = false;

    explicit SimAdcV1(uint8_t n) : regs_(Regs::block, "ADC" + std::to_string(n)), n_(n) {}

    void power_on(SimAdcCommonV1& common, const SimAdcFit& fit) {
        common_ = &common;
        fit_ = fit;
        gate_ = false;
        reset();
    }
    void reset() {
        regs_.reset();
        stop_all();
        rank_ = injected_rank_ = 0;
        unread_ = asks_ = false;
        open_ = true;
        stable_at_ = never;
        fell_at_ = 0;
        held_uv_ = 0;
        conversions_ = 0;
        latch_thresholds();
        written_at_ = never;
    }
    void gate(bool on) { gate_ = on; }
    bool gate() const { return gate_; }

    // ---- what the machine looks at -------------------------------------------------

    /// The interrupt output (13.12).
    bool raised() const {
        return on(Sr::eoc, Cr1::eocie) || on(Sr::awd, Cr1::awdie) || on(Sr::jeoc, Cr1::jeocie) || on(Sr::ovr, Cr1::ovrie);
    }
    bool dma() const { return asks_; }
    uint32_t sr() const { return regs_.get(Sr::reg); }
    bool powered() const { return regs_.has(Cr2::reg, Cr2::adon); }
    /// Conversions ended since the reset, aborted ones left out.
    uint32_t conversions() const { return conversions_; }
    /// Something runs, or is about to.
    bool busy() const { return phase_ != Phase::rest || regular_at_ != never || injected_at_ != never || regular_on_; }
    uint64_t samples_until() const { return phase_ == Phase::sampling ? phase_end_ : 0u; }
    bool samples(SimPadName pad) const {
        const SimAdcSource s = fit_.channels[now_];
        return phase_ == Phase::sampling && s.kind == SimAdcSource::Kind::pad && s.pad.port == pad.port && s.pad.pin == pad.pin;
    }

    /// An edge on the signal of code `code` of EXTSEL, and of JEXTSEL.
    void edge(uint8_t code, bool rising) {
        if (powered() && regs_.get(Cr2::reg, Cr2::extsel) == code && selects(Cr2::exten, rising)) {
            common_->regular(n_, false);
        }
    }
    void injected_edge(uint8_t code, bool rising) {
        if (powered() && regs_.get(Cr2::reg, Cr2::jextsel) == code && selects(Cr2::jexten, rising)) {
            common_->injected(n_);
        }
    }

    /// A regular trigger taken, `later` ADC cycles after the first converter.
    void trigger(bool by_software, uint32_t later = 0) {
        started_check();
        if (regs_.has(Sr::reg, Sr::ovr)) {
            return;   // 13.8.1: "further regular triggers are ignored"
        }
        if (regular_on_ || regular_at_ != never || regular_waits_) {
            if (by_software) {
                breach("a software start of a regular group that runs (the chapter gives it no meaning)");
            }
            return;
        }
        if (injected_on_) {
            regular_waits_ = true;   // 13.3.9: executed at the end of the injected sequence
            return;
        }
        regular_at_ = soc(2) + static_cast<uint64_t>(later) * period();
    }
    void trigger_injected() {
        started_check();
        if (injected_on_ || injected_at_ != never) {
            breach("an injected trigger inside an injected group (13.3.9's note)");
            return;
        }
        if (regs_.has(Cr1::reg, Cr1::jauto)) {
            breach("an injected trigger with JAUTO set (13.3.9)");
        }
        injected_at_ = soc(3);
    }
    void breach(const std::string& what) const { regs_.breach(what); }
    /// The common data took this converter's datum.
    void common_taken() {
        regs_.set(Sr::reg, Sr::eoc, 0);
        unread_ = false;
    }

    // ---- the bus's side ---------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (!gate_) {
            breach("read with its clock gate closed");
            return 0;
        }
        const uint32_t v = regs_.software_read(offset);
        if (offset == Regs::Dr::reg.offset) {   // 13.13.1: EOC falls to the read
            regs_.set(Sr::reg, Sr::eoc, 0);
            unread_ = false;
            // The core's read takes the request back, or not: 13.8.1 names the DMA's alone.
            asks_ = asks_ && !SimBus::from_dma() && SimBus::draw(1) != 0u;
            if (SimBus::last_beat() && !regs_.has(Cr2::reg, Cr2::dds)) {
                open_ = false;   // 13.8.1: "no new DMA request is issued"
            }
        }
        return v;
    }
    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            breach("written with its clock gate closed");
            return;
        }
        const uint32_t sqr[3] = {regs_.get(Regs::Sqr1::reg), regs_.get(Regs::Sqr2::reg), regs_.get(Regs::Sqr3::reg)};
        const uint32_t jsqr = regs_.get(Regs::Jsqr::reg);
        const Before was{regs_.get(Cr1::reg), regs_.get(Cr2::reg), regs_.get(Regs::Smpr1::reg), regs_.get(Regs::Smpr2::reg)};
        regs_.software_write(offset, value, bytes);
        if (offset == Cr1::reg.offset) {
            const uint32_t moved = was.cr1 ^ regs_.get(Cr1::reg);
            if (busy() && (moved & (Cr1::res | Cr1::scan | Cr1::discen | Cr1::jdiscen | Cr1::discnum | Cr1::jauto)) != 0u) {
                breach("CR1 changed under a conversion it shapes");
            }
            combination();
        } else if (offset == Cr2::reg.offset) {
            control(was.cr2);
        } else if (offset == Regs::Smpr1::reg.offset || offset == Regs::Smpr2::reg.offset) {
            const uint32_t moved = now_ < 10u ? was.smpr2 ^ regs_.get(Regs::Smpr2::reg) : was.smpr1 ^ regs_.get(Regs::Smpr1::reg);
            if (phase_ == Phase::sampling && ((moved >> (3u * (now_ % 10u))) & 7u) != 0u) {
                breach("a sampling time changed while its channel is sampled (13.13.4)");
            }
        } else if (offset == Regs::Htr::reg.offset || offset == Regs::Ltr::reg.offset) {
            // 13.13.7: "effective when the next conversion is complete", after
            // a delay: one inside a conversion counts for it or not.
            if (window_late) {
                written_at_ = SimBus::now();
            } else if (phase_ == Phase::rest || SimBus::draw(1) != 0u) {
                latch_thresholds();
            }
        } else if (offset >= Regs::Sqr1::reg.offset && offset <= Regs::Jsqr::reg.offset) {
            if (busy()) {
                // 13.3.3: "the current conversion is reset"; the errata: after a
                // software start nothing starts it again.
                stop_all();
                rank_ = injected_rank_ = 0;
            } else if (!powered()) {
                if (sqr[0] != regs_.get(Regs::Sqr1::reg) || sqr[1] != regs_.get(Regs::Sqr2::reg) ||
                    sqr[2] != regs_.get(Regs::Sqr3::reg)) {
                    rank_ = 0;
                }
                if (jsqr != regs_.get(Regs::Jsqr::reg)) {
                    injected_rank_ = 0;
                }
            }
        }
    }
    uint64_t next() const { return std::min({phase_end_, regular_at_, injected_at_}); }
    void run() {
        const uint64_t now = SimBus::now();
        if (injected_at_ <= now) {
            begin_injected();
        } else if (regular_at_ <= now) {
            begin_regular();
        } else if (phase_ == Phase::sampling) {
            sample();
            phase_ = Phase::converting;
            phase_end_ = now + uint64_t{adc_sar_cycles(resolution())} * period();
        } else {
            finish();
        }
    }

private:
    static constexpr uint64_t never = SimBus::never;
    enum class Phase : uint8_t { rest, sampling, converting };
    struct Before {
        uint32_t cr1, cr2, smpr1, smpr2;
    };

    bool on(const Field& flag, const Field& enable) const { return regs_.has(Sr::reg, flag) && regs_.has(Cr1::reg, enable); }
    uint32_t period() const { return common_->period(); }
    AdcRes resolution() const { return static_cast<AdcRes>(regs_.get(Cr1::reg, Cr1::res)); }
    bool selects(const Field& en, bool rising) const {
        const uint32_t e = regs_.get(Cr2::reg, en);
        return e == 3u || e == (rising ? 1u : 2u);
    }
    /// The start of a conversion triggered now: one cycle of PCLK2, the next
    /// edge of ADCCLK, and `cycles` of it.
    uint64_t soc(uint32_t cycles) const {
        const uint64_t p = period();
        return (SimBus::now() + fit_.ratio + p - 1u) / p * p + cycles * p;
    }
    void started_check() const {
        if (!powered() || SimBus::now() < stable_at_) {
            breach("a conversion started before the converter is on and stabilized (13.3.1, 13.3.6)");
        }
        const uint32_t hz = fit_.core_hz / period();
        if (hz < min_hz || hz > max_hz) {
            breach("a conversion on a clock of " + std::to_string(hz) + " Hz");
        }
    }
    void combination() const {
        const uint32_t c = regs_.get(Cr1::reg);
        const uint32_t d = regs_.get(Cr2::reg);
        if ((c & (Cr1::discen | Cr1::jdiscen)) == (Cr1::discen | Cr1::jdiscen)) {
            breach("both groups discontinuous (13.3.10)");
        }
        if ((c & Cr1::jauto) != 0u && ((c & (Cr1::discen | Cr1::jdiscen)) != 0u || (d & Cr2::jexten) != 0u)) {
            breach("auto-injection with a discontinuous group or an injected trigger (13.3.9, 13.3.10)");
        }
        if (n_ != 1u && common_->joined(n_) && (d & (Cr2::exten | Cr2::jexten)) != 0u) {
            breach("a slave's own trigger enabled in a dual or triple mode (13.9)");
        }
    }

    void control(uint32_t was) {
        const uint32_t c = regs_.get(Cr2::reg);
        const uint32_t moved = was ^ c;
        const uint64_t now = SimBus::now();
        if ((moved & Cr2::adon) != 0u) {
            if ((c & Cr2::adon) != 0u) {
                if (now < fell_at_ + 2u * period() && fell_at_ != 0u) {
                    breach("ADON set again before the converter's clock saw it clear");
                }
                stable_at_ = now + uint64_t{stabilization_us} * (fit_.core_hz / 1'000'000u);
                if (!window_late) {
                    latch_thresholds();
                }
            } else {   // 13.3.1: conversions stop, the converter is in power-down
                stop_all();
                if (!rank_kept) {
                    rank_ = injected_rank_ = 0;
                }
                fell_at_ = now;
            }
        } else if (busy() && (moved & (Cr2::align | Cr2::eocs)) != 0u) {
            breach("CR2 changed under a conversion it shapes");
        }
        if ((moved & Cr2::dma) != 0u) {   // 13.8.1: "written to 0, then to 1"
            open_ = true;
            asks_ = (c & Cr2::dma) != 0u && unread_;
        }
        combination();
        if ((c & (Cr2::swstart | Cr2::jswstart)) != 0u && !powered()) {
            breach("a software start with ADON clear (13.13.3)");
            return;
        }
        if ((moved & ~c & Cr2::swstart) != 0u) {   // a 0 over a start not yet begun
            regular_at_ = never;
            regular_waits_ = false;
        }
        if ((moved & ~c & Cr2::jswstart) != 0u) {
            injected_at_ = never;
        }
        if ((moved & c & Cr2::swstart) != 0u) {
            slave_check();
            common_->regular(n_, true);
        }
        if ((moved & c & Cr2::jswstart) != 0u) {
            slave_check();
            common_->injected(n_);
        }
    }
    void slave_check() const {
        if (n_ != 1u && common_->joined(n_)) {
            breach("a slave started by itself in a dual or triple mode (13.9)");
        }
    }

    /// Everything forgotten but the data, the flags and the ranks.
    void stop_all() {
        phase_ = Phase::rest;
        phase_end_ = regular_at_ = injected_at_ = never;
        regular_on_ = injected_on_ = regular_waits_ = false;
        interrupted_ = false;
    }

    // ---- the two groups ----------------------------------------------------------------

    uint8_t length() const {   // 13.3.8: without SCAN the first rank alone
        return regs_.has(Cr1::reg, Cr1::scan) ? static_cast<uint8_t>(regs_.get(Regs::Sqr1::reg, Regs::Sqr1::l) + 1u) : uint8_t{1};
    }
    uint8_t injected_length() const {
        return regs_.has(Cr1::reg, Cr1::scan) || regs_.has(Cr1::reg, Cr1::jdiscen)
                   ? static_cast<uint8_t>(regs_.get(Regs::Jsqr::reg, Regs::Jsqr::jl) + 1u)
                   : uint8_t{1};
    }
    uint8_t channel(uint8_t rank) const {
        const Register& r = rank < 6u ? Regs::Sqr3::reg : rank < 12u ? Regs::Sqr2::reg : Regs::Sqr1::reg;
        return static_cast<uint8_t>((regs_.get(r) >> (5u * (rank % 6u))) & 0x1Fu);
    }
    /// 13.13.12's note: with JL = n the sequence is the last n + 1 fields.
    uint8_t injected_channel(uint8_t rank) const {
        const uint32_t first = 3u - regs_.get(Regs::Jsqr::reg, Regs::Jsqr::jl);
        return static_cast<uint8_t>((regs_.get(Regs::Jsqr::reg) >> (5u * (first + rank))) & 0x1Fu);
    }

    void begin_regular() {
        regular_at_ = never;
        regs_.set(Cr2::reg, Cr2::swstart, 0);
        regs_.set(Sr::reg, Sr::strt, 1);
        regular_on_ = true;
        subgroup_ = static_cast<uint8_t>(regs_.get(Cr1::reg, Cr1::discnum) + 1u);
        convert(channel(rank_), false);
    }
    void begin_injected() {
        if (common_->joined(n_) && common_->mode() >= 6u && common_->mode() <= 7u) {
            breach("an injected group in a mode of the regular ones alone (13.9.2)");
        }
        injected_at_ = never;
        regs_.set(Cr2::reg, Cr2::jswstart, 0);
        regs_.set(Sr::reg, Sr::jstrt, 1);
        injected_on_ = true;
        if (regular_at_ != never) {   // a regular start not yet begun waits
            regular_at_ = never;
            regular_waits_ = true;
        }
        interrupted_ = phase_ != Phase::rest;   // 13.3.9: "the current conversion is reset"
        convert(injected_channel(injected_rank_), true);
    }
    void convert(uint8_t ch, bool injected) {
        now_ = ch;
        now_injected_ = injected;
        phase_ = Phase::sampling;
        uint64_t from = SimBus::now();
        if (common_->interleaved() && common_->joined(n_)) {   // 13.9.3: one samples at a time
            const uint64_t until = common_->others_sample_until(n_);
            from = until == 0u ? from : std::max(from, until + 2u * period());
        }
        const SimPadName pad = fit_.channels[ch].pad;
        if (fit_.channels[ch].kind == SimAdcSource::Kind::pad) {
            if (SimPads::mode(pad) != SimPadMode::analog) {
                breach(std::string("P") + pad.port + std::to_string(pad.pin) + " converted and not in analog mode");
            }
            if (common_->joined(n_) && common_->others_sample(n_, pad)) {
                breach("one pad sampled by two joined converters at once (13.9.1, 13.9.2)");
            }
        }
        const uint32_t code = ch < 10u ? regs_.get(Regs::Smpr2::reg) >> (3u * ch) : regs_.get(Regs::Smpr1::reg) >> (3u * (ch - 10u));
        spent_ = adc_sample_cycles(static_cast<AdcSampleTime>(code & 7u)) * period();
        begun_at_ = SimBus::now();
        phase_end_ = from + spent_;
    }

    void finish() {
        phase_ = Phase::rest;
        phase_end_ = never;
        ++conversions_;
        const uint32_t raw = quantize();
        watch(raw);
        if (now_injected_) {
            const uint32_t offset = regs_.get(Regs::Jofr::reg, Regs::Jofr::joffset, injected_rank_);
            const int32_t v = static_cast<int32_t>(raw >> (2u * static_cast<uint32_t>(resolution()))) - static_cast<int32_t>(offset);
            regs_.put(Regs::Jdr::reg, aligned(v, true), injected_rank_);
            end_injected();
        } else {
            const uint32_t v = raw >> (2u * static_cast<uint32_t>(resolution()));
            const bool last = rank_ + 1u >= length();
            if (deliver(static_cast<uint16_t>(aligned(static_cast<int32_t>(v), false)), last)) {
                end_regular(last);
            }
        }
    }
    void end_regular(bool last) {
        ++rank_;
        if (!last) {
            if (!regs_.has(Cr1::reg, Cr1::discen) || --subgroup_ != 0u) {
                convert(channel(rank_), false);
            } else {
                regular_on_ = false;   // 13.3.10: the next trigger goes on from here
            }
            return;
        }
        rank_ = 0;
        const bool again = regs_.has(Cr2::reg, Cr2::cont);
        if (regs_.has(Cr1::reg, Cr1::jauto)) {   // 13.3.9: the injected group follows by itself
            regular_on_ = false;
            regular_waits_ = again;
            regs_.set(Sr::reg, Sr::jstrt, 1);
            injected_on_ = true;
            convert(injected_channel(0), true);
        } else if (again) {
            convert(channel(0), false);
        } else {
            regular_on_ = false;
        }
    }
    void end_injected() {
        ++injected_rank_;
        const bool last = injected_rank_ >= injected_length();
        if (!last && !regs_.has(Cr1::reg, Cr1::jdiscen)) {
            convert(injected_channel(injected_rank_), true);
            return;
        }
        injected_on_ = false;
        if (last) {
            injected_rank_ = 0;
            regs_.set(Sr::reg, Sr::jeoc, 1);
        }
        if (std::exchange(interrupted_, false)) {
            convert(channel(rank_), false);   // "resumed from the last interrupted regular conversion"
        } else if (std::exchange(regular_waits_, false)) {
            begin_regular();
        }
    }

    /// The datum into DR, or into the common register's care: false on an
    /// overrun, which ends the group.
    bool deliver(uint16_t data, bool last) {
        const bool each = regs_.has(Cr2::reg, Cr2::eocs);
        const bool dma = regs_.has(Cr2::reg, Cr2::dma);
        const bool common = common_->carries(n_);
        const bool detects = each || common || (dma && open_);
        if (detects && (unread_ || (common && !common_->take(n_, data)))) {
            regs_.set(Sr::reg, Sr::ovr, 1);
            regular_on_ = false;
            return false;
        }
        regs_.put(Regs::Dr::reg, data);
        unread_ = true;
        if (each || last) {
            regs_.set(Sr::reg, Sr::eoc, 1);
        }
        asks_ = dma && open_;
        return true;
    }

    // ---- the analog side ---------------------------------------------------------------

    static constexpr uint32_t settling_us = 10;   ///< the start-up of the internal sources
    /// An internal source behind its switch, `us` its least sampling.
    int64_t internal(const Field& gate, uint32_t uv, uint32_t us, uint64_t& needed) const {
        const uint64_t each = fit_.core_hz / 1'000'000u;
        needed = us * each;
        return common_->awake(gate) && SimBus::now() - common_->awake_since(gate) >= settling_us * each ? uv : 0;
    }
    void sample() {
        using Ccr = SimAdcCommonV1::Ccr;
        const SimAdcSource& s = fit_.channels[now_];
        int64_t uv = 0;
        uint64_t needed = 0;
        const auto sensor = [&] { return internal(Ccr::tsvrefe, SimAdcV1Sources::sensor_uv(SimAnalog::celsius), 10, needed); };
        const auto battery = [&] { return internal(Ccr::vbate, SimAnalog::battery_uv / fit_.divider, 5, needed); };
        switch (s.kind) {
            case SimAdcSource::Kind::pad: uv = SimAnalog::pad_uv(s.pad); break;
            case SimAdcSource::Kind::vrefint: uv = internal(Ccr::tsvrefe, SimAdcV1Sources::vrefint_uv, 10, needed); break;
            case SimAdcSource::Kind::temperature: uv = sensor(); break;
            case SimAdcSource::Kind::battery: uv = battery(); break;
            // 13.13.16: "If both bits are set, only the VBAT conversion is performed."
            case SimAdcSource::Kind::shared: uv = common_->awake(Ccr::vbate) ? battery() : sensor(); break;
            case SimAdcSource::Kind::none: break;
        }
        held_uv_ = spent_ >= needed ? uv
                                    : held_uv_ + (uv - held_uv_) * static_cast<int64_t>(spent_) / static_cast<int64_t>(needed);
    }
    /// Twelve bits, the low ones zero at a lower resolution.
    uint32_t quantize() const {
        const int64_t vref = SimAnalog::vref_uv;
        int64_t code = (held_uv_ * 4096 + vref / 2) / vref;
        code += static_cast<int64_t>(SimBus::draw(2u * SimAnalog::noise)) - SimAnalog::noise;
        code = std::clamp<int64_t>(code, 0, 4095);
        return static_cast<uint32_t>(code) & ~((1u << (2u * static_cast<uint32_t>(resolution()))) - 1u);
    }
    /// Figures 48 to 50: left by the half-word, six bits by the byte, a
    /// signed datum one place lower.
    uint32_t aligned(int32_t v, bool injected) const {
        if (regs_.has(Cr2::reg, Cr2::align)) {
            const uint32_t res = static_cast<uint32_t>(resolution());
            const uint32_t left = res == 3u ? 2u : 4u + 2u * res;
            v *= 1 << (injected ? left - 1u : left);
        }
        return static_cast<uint32_t>(v) & 0xFFFFu;
    }
    void latch_thresholds() {
        high_ = regs_.get(Regs::Htr::reg);
        low_ = regs_.get(Regs::Ltr::reg);
    }
    /// Table 66, on the datum before its alignment (13.3.7).
    void watch(uint32_t raw) {
        const bool group = regs_.has(Cr1::reg, now_injected_ ? Cr1::jawden : Cr1::awden);
        const bool all = !regs_.has(Cr1::reg, Cr1::awdsgl);
        if (group && (all || regs_.get(Cr1::reg, Cr1::awdch) == now_) && (raw < low_ || raw > high_)) {
            regs_.set(Sr::reg, Sr::awd, 1);
        }
        if (!window_late) {
            latch_thresholds();
        } else if (written_at_ != never && begun_at_ >= written_at_) {   // the first one begun after the write
            latch_thresholds();
            written_at_ = never;
        }
    }

    friend class SimAdcCommonV1;

    SimRegisters regs_;
    uint8_t n_;
    SimAdcCommonV1* common_ = nullptr;
    SimAdcFit fit_{};
    bool gate_ = false;

    Phase phase_ = Phase::rest;
    uint64_t phase_end_ = never;
    uint64_t regular_at_ = never;    ///< a regular group triggered and not begun
    uint64_t injected_at_ = never;
    uint64_t stable_at_ = never;
    uint64_t fell_at_ = 0;
    uint64_t spent_ = 0;             ///< the sampling in hand, core cycles
    int64_t held_uv_ = 0;
    uint64_t begun_at_ = 0;          ///< the conversion in hand
    uint64_t written_at_ = never;    ///< new thresholds not yet taken, with window_late
    uint32_t high_ = 0xFFFu;
    uint32_t low_ = 0;
    uint32_t conversions_ = 0;
    uint8_t now_ = 0;
    uint8_t rank_ = 0;
    uint8_t injected_rank_ = 0;
    uint8_t subgroup_ = 0;
    bool now_injected_ = false;
    bool regular_on_ = false;
    bool injected_on_ = false;
    bool regular_waits_ = false;     ///< a regular group to start after the injected one
    bool interrupted_ = false;       ///< a regular conversion to make again
    bool unread_ = false;
    bool asks_ = false;
    bool open_ = true;               ///< requests are given: no one-shot block is over
};

// ---- the common block, over the converters ----------------------------------------------

inline void SimAdcCommonV1::regular(uint8_t n, bool by_software) {
    if (!joined(n) || (!regular_simultaneous() && !interleaved())) {
        first_[n - 1u].trigger(by_software);
        return;
    }
    uint32_t later = 0;
    for (uint8_t i = 1; i <= members(); ++i) {   // 13.9.2 together, 13.9.3 one DELAY after the other
        first_[i - 1u].trigger(by_software, later);
        later += interleaved() ? delay() : 0u;
    }
}
inline void SimAdcCommonV1::injected(uint8_t n) {
    if (!joined(n) || (!injected_simultaneous() && !alternate())) {
        first_[n - 1u].trigger_injected();
        return;
    }
    if (alternate()) {   // 13.9.4: a trigger is one converter's, the master's first
        if (regular_simultaneous() && first_[0].busy()) {
            regs_.breach("not modelled: an alternate injected group over a simultaneous regular one (13.9.6)");
        }
        first_[turn_].trigger_injected();
        turn_ = static_cast<uint8_t>((turn_ + 1u) % members());
        return;
    }
    for (uint8_t i = 0; i < members(); ++i) {
        first_[i].trigger_injected();
    }
}
inline uint64_t SimAdcCommonV1::others_sample_until(uint8_t n) const {
    uint64_t until = 0;
    for (uint8_t i = 1; i <= members(); ++i) {
        until = i == n ? until : std::max(until, first_[i - 1u].samples_until());
    }
    return until;
}
inline bool SimAdcCommonV1::others_sample(uint8_t n, SimPadName pad) const {
    for (uint8_t i = 1; i <= members(); ++i) {
        if (i != n && first_[i - 1u].samples(pad)) {
            return true;
        }
    }
    return false;
}
inline bool SimAdcCommonV1::gated() const {
    for (uint8_t i = 0; i < count_; ++i) {
        if (first_[i].gate()) {
            return true;
        }
    }
    return false;
}
inline void SimAdcCommonV1::taken(uint8_t n) {
    waits_[n - 1u] = false;
    first_[n - 1u].common_taken();
}

inline uint32_t SimAdcCommonV1::read(uint32_t offset, uint8_t) {
    if (!gated()) {
        regs_.breach("read with every clock gate closed");
        return 0;
    }
    if (offset == Regs::Csr::reg.offset) {
        uint32_t all = 0;
        for (uint8_t i = 0; i < count_; ++i) {
            all |= first_[i].sr() << (8u * i);
        }
        return all;
    }
    if (offset == Regs::Cdr::reg.offset) {
        const uint32_t mode = regs_.get(Ccr::reg, Ccr::dma);
        if (mode != 0u && ready()) {
            const uint8_t second = after(next_);
            const uint32_t low = data_[next_ - 1u];
            const uint32_t high = data_[second - 1u];
            word_ = mode == 1u ? low : mode == 2u ? low | high << 16 : (low & 0xFFu) | (high & 0xFFu) << 8;
            taken(next_);
            if (mode != 1u) {
                taken(second);
                next_ = second;
            }
            next_ = after(next_);
            if (SimBus::last_beat() && !regs_.has(Ccr::reg, Ccr::dds)) {
                open_ = false;
            }
        }
        return word_;   // 0 until a transfer mode fills it: the bench's reading on an STM32F446
    }
    return regs_.software_read(offset);
}

inline void SimAdcCommonV1::write(uint32_t offset, uint32_t value, uint8_t bytes) {
    if (!gated()) {
        regs_.breach("written with every clock gate closed");
        return;
    }
    const uint32_t before = regs_.get(Ccr::reg);
    regs_.software_write(offset, value, bytes);
    if (offset != Ccr::reg.offset) {
        return;
    }
    const uint32_t now = regs_.get(Ccr::reg);
    const uint32_t moved = before ^ now;
    bool busy = false;
    for (uint8_t i = 0; i < count_; ++i) {
        busy = busy || first_[i].busy();
    }
    if (busy && (moved & (Ccr::adcpre | Ccr::multi | Ccr::delay)) != 0u) {
        regs_.breach("the divider, the mode or the delay changed under a conversion (13.13.16)");
    }
    const uint32_t m = mode();
    const bool named = m == 1u || m == 2u || m == 5u || m == 6u || m == 7u || m == 9u;
    const uint32_t multi = regs_.get(Ccr::reg, Ccr::multi);
    if (multi != 0u && (!named || (multi & 0x08u & ~m) != 0u || (joined(3) && count_ < 3u) || count_ < 2u)) {
        regs_.breach("a reserved mode, or one with more converters than the chip has (13.13.16)");
    }
    if ((moved & Ccr::multi) != 0u) {
        turn_ = 0;
        for (uint8_t i = 1; multi != 0u && i < members() && i < count_; ++i) {
            first_[i].combination();
        }
    }
    if ((moved & (Ccr::multi | Ccr::dma)) != 0u) {   // 13.9.3's note: `independent` resets the sequencer
        restart_data();
    }
    for (const Field& f : {Ccr::vbate, Ccr::tsvrefe}) {
        if ((moved & f.mask) != 0u) {
            since_[f.pos - Ccr::vbate.pos] = SimBus::now();
        }
    }
}

// =============================================================================
// The chips' tables
// =============================================================================

/// The triggers of the simulated chips, by their code: a timer's output that
/// a test paces (SimAdcPacer), one more, and one no chip here has.
enum class SimAdcTrigger : uint8_t { pacer = 6, other = 11, absent = 13 };
enum class SimAdcInjectedTrigger : uint8_t { pacer = 3, other = 9, absent = 12 };
enum class SimAdcInput : uint8_t { temperature, vrefint, vbat };

/// The two chips.
struct SimAdcThree {
    static constexpr uint32_t core_hz = 96'000'000;
    static constexpr uint32_t ratio = 2;               ///< PCLK2 at half the core's clock
    static constexpr uint8_t converters = 3;
    static constexpr bool shares = true;               ///< the sensor and the battery on channel 18
    static constexpr uint8_t divider = 4;
};
struct SimAdcOne {
    static constexpr uint32_t core_hz = 64'000'000;
    static constexpr uint32_t ratio = 1;
    static constexpr uint8_t converters = 1;
    static constexpr bool shares = false;              ///< the sensor on 16, the battery on 18
    static constexpr uint8_t divider = 2;
};

/**
 * A simulated chip's table for the block (AdcV1Chip).
 *
 *     channel   converters 1 and 2   converter 3
 *     0 to 3    PA0 to PA3           the same
 *     4, 5      PA4, PA5             PF6, PF7
 *     8         PB0                  none
 *     16 to 18  the internal inputs, converter 1's alone
 */
template <typename Facts>
struct SimAdcTable : SimChip {
    using Trigger = SimAdcTrigger;
    using InjectedTrigger = SimAdcInjectedTrigger;
    using Input = SimAdcInput;
    using Clock = SimClock<Facts::core_hz>;

    static constexpr uint8_t converters = Facts::converters;

    static SimAdcV1& model(uint8_t n) { return models_[n - 1u]; }
    static SimAdcCommonV1& common() { return common_; }

    static constexpr bool present(uint8_t n) { return n >= 1u && n <= converters; }
    static AdcV1Regs::Block<SimWord>& regs(uint8_t n) { return model(n).block; }
    static AdcCommonV1Regs::Block<SimWord>& common_regs() { return common_.block; }
    static constexpr uint8_t adc_line = 18;
    static constexpr uint8_t dma_request(uint8_t n) { return static_cast<uint8_t>(40u + n); }

    static void bus_clock(uint8_t n, bool on) {
        SimBus::idle();
        model(n).gate(on);
    }
    static bool bus_clock(uint8_t n) {
        SimBus::idle();
        return model(n).gate();
    }
    static void reset_all() {
        SimBus::idle();
        common_.reset();
        for (SimAdcV1& m : models_) {
            m.reset();
        }
    }

    static constexpr uint32_t max_hz = SimAdcV1::max_hz;
    static constexpr uint32_t min_hz = SimAdcV1::min_hz;
    static constexpr uint32_t stabilization_us = 4;

    static constexpr bool trigger_valid(Trigger t) { return t == Trigger::pacer || t == Trigger::other; }
    static constexpr bool trigger_valid(InjectedTrigger t) { return t == InjectedTrigger::pacer || t == InjectedTrigger::other; }

    static constexpr SimAdcSource source(uint8_t n, uint8_t ch) {
        using K = SimAdcSource::Kind;
        if (ch < 4u) {
            return {K::pad, {'A', ch}};
        }
        if (ch == 4u || ch == 5u) {
            return n == 3u ? SimAdcSource{K::pad, {'F', static_cast<uint8_t>(ch + 2u)}} : SimAdcSource{K::pad, {'A', ch}};
        }
        if (ch == 8u && n != 3u) {
            return {K::pad, {'B', 0}};
        }
        if (n == 1u) {
            switch (ch) {
                case 16: return {Facts::shares ? K::none : K::temperature, {}};
                case 17: return {K::vrefint, {}};
                case 18: return {Facts::shares ? K::shared : K::battery, {}};
                default: break;
            }
        }
        return {};
    }
    static constexpr uint8_t pad_channel(uint8_t n, char port, uint8_t pin) {
        for (uint8_t ch = 0; ch < 16u; ++ch) {
            const SimAdcSource s = source(n, ch);
            if (s.kind == SimAdcSource::Kind::pad && s.pad.port == port && s.pad.pin == pin) {
                return ch;
            }
        }
        return 0xFF;
    }
    static constexpr uint8_t pad_default_channel(char port, uint8_t pin) { return pad_channel(1, port, pin); }
    static constexpr uint8_t input_channel(Input in) {
        switch (in) {
            case Input::temperature: return Facts::shares ? 18u : 16u;
            case Input::vrefint: return 17u;
            case Input::vbat: return 18u;
        }
        return 0xFF;
    }
    static constexpr uint8_t vbat_divider = Facts::divider;
    static constexpr bool sensor_shares_vbat = Facts::shares;

    /// The factory's measurements, at 3.3 V, 30 and 110 degrees.
    struct Factory {
        static constexpr uint16_t characterization_mv = 3300;
        static constexpr int16_t ts_cal1_celsius = 30;
        static constexpr int16_t ts_cal2_celsius = 110;
        static constexpr uint16_t typical_v25_mv = 760;
        static constexpr uint16_t typical_slope_uv_per_c = 2500;
        static inline bool missing = false;            ///< a part whose words nobody wrote
        static constexpr uint16_t code(uint32_t uv) {
            return static_cast<uint16_t>((uint64_t{uv} * 4096u + 1'650'000u) / 3'300'000u);
        }
        static bool plausible() { return !missing; }
        static uint16_t vrefint_cal() { return missing ? 0xFFFFu : code(SimAdcV1Sources::vrefint_uv); }
        static uint16_t ts_cal1() { return missing ? 0xFFFFu : code(SimAdcV1Sources::sensor_uv(30)); }
        static uint16_t ts_cal2() { return missing ? 0xFFFFu : code(SimAdcV1Sources::sensor_uv(110)); }
    };

    template <typename C>
    static constexpr uint32_t bus_hz = C::hz / Facts::ratio;

    template <typename Engine>
    static constexpr bool engine_placed(uint8_t) { return Engine::channel < 8u; }
    /// A ring the engine will not take, for the refusal's path.
    static inline bool refuse_rings = false;
    template <typename Engine, typename T, size_t N>
    static bool arm_ring(volatile void* data, uint8_t request, T (&ring)[N], DmaPriority level) {
        if (refuse_rings) {
            return false;
        }
        Engine::arm(data, request, ring, level);
        return Engine::start();
    }

    // ---- the machine --------------------------------------------------------------------

    static void edge(Trigger t, bool rising) {
        for (SimAdcV1& m : models_) {
            m.edge(static_cast<uint8_t>(t), rising);
        }
    }
    static void edge(InjectedTrigger t, bool rising) {
        for (SimAdcV1& m : models_) {
            m.injected_edge(static_cast<uint8_t>(t), rising);
        }
    }

    /// Time zero: the converters behind closed gates, on the bus, on their
    /// one interrupt line and on the DMA's requests. Converter 1's carries the
    /// common data's too.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace, dma);
        SimAnalog::reset();
        Factory::missing = false;
        refuse_rings = false;
        SimAdcFit fit{.core_hz = Facts::core_hz, .ratio = Facts::ratio, .divider = Facts::divider};
        common_.power_on(models_.data(), converters, fit);
        SimBus::attach(common_, &common_.block, sizeof common_.block);
        for (uint8_t n = 1; n <= converters; ++n) {
            for (uint8_t ch = 0; ch < fit.channels.size(); ++ch) {
                fit.channels[ch] = source(n, ch);
            }
            SimAdcV1& m = model(n);
            m.power_on(common_, fit);
            SimBus::attach(m, &m.block, sizeof m.block);
            SimBus::wire(adc_line, [](const void* self) { return static_cast<const SimAdcV1*>(self)->raised(); }, &m);
            SimDma::request(dma_request(n), n == 1u ? &first_asks : &asks, &m);
        }
    }

private:
    static bool asks(const void* self) { return static_cast<const SimAdcV1*>(self)->dma(); }
    static bool first_asks(const void* self) { return asks(self) || common_.dma(); }

    template <uint8_t... n>
    static std::array<SimAdcV1, sizeof...(n)> made(std::integer_sequence<uint8_t, n...>) {
        return {SimAdcV1{static_cast<uint8_t>(n + 1u)}...};
    }
    static inline SimAdcCommonV1 common_{};
    static inline std::array<SimAdcV1, converters> models_ = made(std::make_integer_sequence<uint8_t, converters>{});
};

using SimAdc = SimAdcTable<SimAdcThree>;
using SimAdcAlone = SimAdcTable<SimAdcOne>;
static_assert(AdcV1Chip<SimAdc> && AdcV1Chip<SimAdcAlone>);

/// A timer's output joined to the triggers called `pacer`: a rising edge
/// every `period` cycles, a falling one `high` after it. A device of the bus
/// with no registers; attach() it after the table's reset().
template <typename Table>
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
        Table::edge(SimAdcTrigger::pacer, level_);
        Table::edge(SimAdcInjectedTrigger::pacer, level_);
    }

private:
    uint32_t period_ = 0;
    uint32_t high_ = 0;
    uint32_t edges_ = 0;
    uint64_t next_ = SimBus::never;
    bool level_ = false;
};

} // namespace brio
