/*
 * timer_v1_features.hpp
 *
 * What one instance of ST's timer has, as a row of facts, and what those
 * facts say of its registers.
 *
 * The timers of a chip are one design in several sizes, from the
 * advanced-control timer with its break inputs to the basic one that only
 * counts. The description of a version (brio/st/regs/timer_v1.hpp,
 * timer_v2.hpp, timer_v3.hpp) holds the largest; TimerV1Features says how
 * much of it an instance is. A chip's table answers with one row per
 * instance (`features(n)`), and three readers use it:
 *
 *   - the driver (brio/st/timer_v1.hpp), which refuses a verb the instance
 *     has nothing for;
 *   - the host's model (brio/host/sim_timer_v1.hpp), whose registers have
 *     the bits timer_v1_bits() gives and no other;
 *   - the suite, whose first letter writes and reads every register of
 *     every instance of the chip against the same function, so that a wrong
 *     row is found on silicon.
 *
 * Everything here is a constant expression: nothing reaches a register.
 */

#pragma once

#include <stdint.h>

namespace brio {

/// One instance. The names are the features' and the comments the
/// registers' that carry them. A row left at its defaults is no timer.
struct TimerV1Features {
    uint8_t counter_bits = 16;            ///< 16 or 32: CNT, ARR and CCRx
    uint8_t channels = 0;                 ///< capture/compare channels, 0 to 6
    uint8_t capture_channels = 0;         ///< those that can be an input: 5 and 6 cannot
    uint8_t complementary_channels = 0;   ///< those with a complementary output
    uint8_t repetition_bits = 0;          ///< RCR's width; 0 without it
    uint8_t dma_channels = 0;             ///< channels with a DMA request (DIER.CCxDE)
    uint8_t break_comparators = 0;        ///< comparator inputs of each break (AF1, AF2)
    bool slave = false;                   ///< the slave controller: SMCR's SMS, TS, MSM; TIF
    bool master = false;                  ///< CR2.MMS, the trigger output TRGO
    bool trgo2 = false;                   ///< CR2.MMS2, the second trigger output
    bool break_unit = false;              ///< BDTR: break, dead time, main output enable
    bool break2 = false;                  ///< the second break input
    bool falling_dead_time = false;       ///< DTR2: a dead time of its own for the falling edge
    bool direction = false;               ///< CR1.DIR and CMS: counts down and centre-aligned
    bool encoder = false;                 ///< SMS's encoder modes
    bool external_trigger = false;        ///< the ETR input: SMCR's upper byte
    bool input_select = false;            ///< TISEL: an input from elsewhere than its pad
    bool input_xor = false;               ///< CR2.TI1S
    bool clock_division = false;          ///< CR1.CKD
    bool dma = false;                     ///< any DMA request at all (DIER.UDE)
    bool dma_burst = false;               ///< DCR and DMAR
    bool burst_source = false;            ///< DCR.DBSS, on an instance with a burst: the request that starts it
    bool index_blanking = false;          ///< ECR.IBLK
    bool ocref_clear = false;             ///< CCMRx.OCxCE: an output cleared by OCREF_CLR
    bool ocref_select = false;            ///< AF2.OCRSEL or OR1.OCREF_CLR: OCREF_CLR's source
    bool one_edge_captures = false;       ///< CCER.CCxNP is a complementary output's alone: no capture at both edges

    constexpr bool present() const { return counter_bits != 0u; }
    /// SMCR.SMSPE, the slave mode preloaded, on a version that has it: the
    /// encoder timers' and TIM15's (47.7.3), not TIM12's (46.7.3).
    constexpr bool mode_preload() const { return encoder || (slave && break_unit); }
};

/// The row of an instance a chip has not got.
inline constexpr TimerV1Features timer_v1_absent{.counter_bits = 0};

/**
 * The bits instance `f` has in the register at `offset` of the description
 * `Regs`: the register's own fields less those of the features the row
 * denies. 0 for a register the instance lacks whole. A capture/compare
 * mode register answers for both its readings.
 */
template <typename Regs>
constexpr uint32_t timer_v1_bits(const TimerV1Features& f, uint32_t offset) {
    uint32_t m = 0;
    const auto add = [&m](bool has, uint32_t bits) { m |= has ? bits : 0u; };
    const auto channel = [&f](uint8_t ch) { return ch < f.channels; };
    const auto paired = [&f](uint8_t ch) { return ch < f.complementary_channels; };

    if (offset == Regs::Cr1::reg.offset) {
        using R = typename Regs::Cr1;
        add(true, R::cen | R::udis | R::urs | R::opm | R::arpe);
        add(f.direction, R::dir | R::cms);
        add(f.clock_division, R::ckd);
        if constexpr (requires { R::uifremap; }) add(true, R::uifremap);
        if constexpr (requires { R::dithen; }) add(true, R::dithen);
    } else if (offset == Regs::Cr2::reg.offset) {
        using R = typename Regs::Cr2;
        add(f.break_unit, R::ccpc | R::ccus);
        add(f.dma_channels != 0u, R::ccds);
        add(f.master, R::mms);
        add(f.input_xor, R::ti1s);
        if (f.break_unit) {
            // OISx and OISxN alternate from bit 8 to OIS4N; OIS5 is bit 16
            // and OIS6 bit 18.
            for (uint8_t ch = 0; ch < 4u; ++ch) {
                add(channel(ch), R::ois1 << (2u * ch));
                add(paired(ch), R::ois1n << (2u * ch));
            }
            if constexpr (requires { R::ois5; }) {
                add(channel(4), R::ois5);
                add(channel(5), R::ois6);
            }
        }
        if constexpr (requires { R::mms2; }) add(f.trgo2, R::mms2);
        if constexpr (requires { R::mms_3; }) add(f.encoder, R::mms_3);
    } else if (offset == Regs::Smcr::reg.offset) {
        using R = typename Regs::Smcr;
        add(f.slave, R::sms | R::ts | R::msm);
        add(f.external_trigger, R::etf | R::etps | R::ece | R::etp);
        if constexpr (requires { R::sms_3; }) {
            add(f.slave, R::sms_3 | R::ts_3);
            add(f.external_trigger, R::occs);
        }
        if constexpr (requires { R::smspe; }) {
            add(f.mode_preload(), R::smspe);
            add(f.encoder, R::smsps);
        }
    } else if (offset == Regs::Dier::reg.offset) {
        using R = typename Regs::Dier;
        add(true, R::uie);
        for (uint8_t ch = 0; ch < 4u; ++ch) {
            add(channel(ch), R::cc1ie << ch);
            add(ch < f.dma_channels, R::cc1de << ch);
        }
        add(f.break_unit, R::comie | R::bie);
        add(f.slave, R::tie);
        add(f.dma, R::ude);
        add(f.dma && f.slave, R::tde);
        add(f.dma && f.slave && f.break_unit, R::comde);
        if constexpr (requires { R::idxie; }) {
            add(f.encoder, R::idxie | R::dirie | R::ierrie | R::terrie);
        }
    } else if (offset == Regs::Sr::reg.offset) {
        using R = typename Regs::Sr;
        add(true, R::uif);
        for (uint8_t ch = 0; ch < 4u; ++ch) {
            add(channel(ch), (R::cc1if | R::cc1of) << ch);
        }
        add(f.break_unit, R::comif | R::bif);
        add(f.slave, R::tif);
        if constexpr (requires { R::b2if; }) {
            add(f.break2, R::b2if | R::sbif);
            add(channel(4), R::cc5if);
            add(channel(5), R::cc6if);
        }
        if constexpr (requires { R::idxf; }) add(f.encoder, R::idxf | R::dirf | R::ierrf | R::terrf);
    } else if (offset == Regs::Egr::reg.offset) {
        using R = typename Regs::Egr;
        add(true, R::ug);
        for (uint8_t ch = 0; ch < 4u; ++ch) {
            add(channel(ch), R::cc1g << ch);
        }
        add(f.break_unit, R::comg | R::bg);
        add(f.slave, R::tg);
        if constexpr (requires { R::b2g; }) add(f.break2, R::b2g);
    } else if (offset == Regs::Ccmr1::reg.offset || offset == Regs::Ccmr2::reg.offset) {
        // A channel's half is its low byte, whole in the input reading, and
        // the output mode's bit 3.
        using R = typename Regs::Ccmr1;
        const uint8_t first = offset == Regs::Ccmr1::reg.offset ? 0u : 2u;
        for (uint8_t k = 0; k < 2u; ++k) {
            add(channel(static_cast<uint8_t>(first + k)), 0xFFu << (8u * k));
            if constexpr (requires { R::oc1m_3; }) {
                add(channel(static_cast<uint8_t>(first + k)), R::oc1m_3 << (8u * k));
            }
        }
    } else if (offset == Regs::Ccer::reg.offset) {
        using R = typename Regs::Ccer;
        for (uint8_t ch = 0; ch < 4u; ++ch) {
            add(channel(ch), (R::cc1e | R::cc1p) << (4u * ch));
            add(channel(ch) && (paired(ch) || !f.one_edge_captures), R::cc1np << (4u * ch));
            add(paired(ch), R::cc1ne << (4u * ch));
        }
        if constexpr (requires { R::cc5e; }) {
            add(channel(4), R::cc5e | R::cc5p);
            add(channel(5), R::cc6e | R::cc6p);
        }
    } else if (offset == Regs::Cnt::reg.offset || offset == Regs::Arr::reg.offset ||
               (offset >= Regs::Ccr::reg.offset && offset < Regs::Ccr::reg.offset + 16u)) {
        const bool counts = offset == Regs::Cnt::reg.offset;
        const bool compares = offset >= Regs::Ccr::reg.offset && offset < Regs::Ccr::reg.offset + 16u;
        if (!compares || channel(static_cast<uint8_t>((offset - Regs::Ccr::reg.offset) / 4u))) {
            m = f.counter_bits == 32u ? 0xFFFF'FFFFu : 0xFFFFu;
            // The dithering's four bits lengthen the reload and the compare
            // values of a 16-bit counter to twenty.
            if constexpr (requires { Regs::Cr1::dithen; }) add(!counts, 0x000F'FFFFu);
        }
    } else if (offset == Regs::Psc::reg.offset) {
        m = Regs::Psc::reg.defined();
    } else if (offset == Regs::Rcr::reg.offset) {
        m = (1u << f.repetition_bits) - 1u;
    } else if (offset == Regs::Bdtr::reg.offset) {
        using R = typename Regs::Bdtr;
        add(f.break_unit, R::dtg | R::lock | R::ossi | R::ossr | R::bke | R::bkp | R::aoe | R::moe);
        if constexpr (requires { R::bkf; }) {
            add(f.break_unit, R::bkf | R::bkdsrm | R::bkbid);
            add(f.break2, R::bk2f | R::bk2e | R::bk2p | R::bk2dsrm | R::bk2bid);
        }
    } else if (offset == Regs::Dcr::reg.offset) {
        using R = typename Regs::Dcr;
        add(f.dma_burst, R::dba | R::dbl);
        if constexpr (requires { R::dbss; }) add(f.dma_burst && f.burst_source, R::dbss);
    } else if (offset == Regs::Dmar::reg.offset) {
        add(f.dma_burst, Regs::Dmar::dmab);
    } else {
        if constexpr (requires { typename Regs::Ccmr3; }) {
            if (offset == Regs::Ccmr3::reg.offset) {
                // Channels 5 and 6 are outputs only: no CCxS below the byte.
                using R = typename Regs::Ccmr3;
                add(channel(4), R::oc5fe | R::oc5pe | R::oc5m | R::oc5ce | R::oc5m_3);
                add(channel(5), R::oc6fe | R::oc6pe | R::oc6m | R::oc6ce | R::oc6m_3);
            } else if (offset == Regs::Ccr5::reg.offset) {
                add(channel(4), Regs::Ccr5::reg.defined());
            } else if (offset == Regs::Ccr6::reg.offset) {
                add(channel(5), Regs::Ccr6::reg.defined());
            } else if (offset == Regs::Tisel::reg.offset) {
                for (uint8_t ch = 0; ch < 4u; ++ch) {
                    add(f.input_select && ch < f.capture_channels, Regs::Tisel::ti1sel << (8u * ch));
                }
            } else if (offset == Regs::Af1::reg.offset) {
                using R = typename Regs::Af1;
                add(f.break_unit, R::bkine | R::bkinp);
                add(f.break_unit, ((1u << f.break_comparators) - 1u) * R::bkcmp1e);
                add(f.break_unit, ((1u << (f.break_comparators < 4u ? f.break_comparators : 4u)) - 1u) * R::bkcmp1p);
                add(f.external_trigger, R::etrsel);
            } else if (offset == Regs::Af2::reg.offset) {
                using R = typename Regs::Af2;
                add(f.break2, R::bk2ine | R::bk2inp);
                add(f.break2, ((1u << f.break_comparators) - 1u) * R::bk2cmp1e);
                add(f.break2, ((1u << (f.break_comparators < 4u ? f.break_comparators : 4u)) - 1u) * R::bk2cmp1p);
                if constexpr (requires { R::ocrsel; }) add(f.ocref_select, R::ocrsel);
            }
        }
        if constexpr (requires { typename Regs::Dtr2; }) {
            if (offset == Regs::Dtr2::reg.offset) {
                add(f.falling_dead_time, Regs::Dtr2::reg.defined());
            } else if (offset == Regs::Ecr::reg.offset) {
                using R = typename Regs::Ecr;
                add(f.encoder, R::ie | R::idir | R::fidx | R::ipos | R::pw | R::pwprsc);
                add(f.encoder && f.index_blanking, R::iblk);
            }
        }
    }
    return m;
}

} // namespace brio
