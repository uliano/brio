/*
 * lptim_v2a.hpp
 *
 * ST's low-power timer, version 2a: what a program uses for a timer that
 * keeps working while the chip sleeps - a periodic wake from Stop, a PWM off
 * the 32.768 kHz crystal, a capture of a slow clock, a pulse counter that
 * needs no oscillator, a timeout a hardware trigger keeps feeding, a
 * quadrature input.
 *
 * The STM32H5 carries this version (RM0481 ch. 48, whose section numbers are
 * the ones below). It is a 16-bit counter with an autoreload, a repetition
 * counter and up to two channels, each a compare output or an input capture;
 * version 1b, on the STM32G0 and the STM32G4, has one compare value and
 * opposite rules for its interrupt enables, and is another driver
 * (brio/st/lptim_v1b.hpp). What the block is - its registers
 * (brio/st/regs/lptim_v2a.hpp), its handshakes, its sequences - is here.
 * What a chip decides around it - which instances there are and what each
 * lacks, their clocks, triggers, interrupt lines and wake lines - comes from
 * the chip's table, the parameter `C`, and LptimV2aChip says what a table
 * states. A program names neither: it includes its family's lptim.hpp
 * (brio/stm32h5/lptim.hpp), which gives the types here the names every brio
 * target uses:
 *
 *   Lptim<n>      the resource (LptimV2a): one instance, a verb per register
 *                 fact of the chapter. Its half that version 1b shares is
 *                 StLptim (brio/st/lptim_common.hpp);
 *   LptimPad<sel> a pad handed to IN1, IN2, ETR, CH1, CH2 or OUT;
 *   the tasks     LptimPwm (util/pwm_channel.hpp's PwmChannel),
 *                 LptimPeriodicTick, LptimCounter, LptimCapture and
 *                 LptimEncoder.
 *
 * The smallest use, a periodic interrupt on the crystal that keeps running
 * in Stop (the vector's name is the STM32H5's):
 *
 *     using Beat = brio::LptimPeriodicTick<brio::Lptim<1>>;
 *     brio::Lptim<1>::init();
 *     brio::Lptim<1>::kernel_clock(brio::LptimClock::lse);   // the LSE already running
 *     if (!Beat::setup(brio::LptimPrescaler::div32, 1023)) { ... }   // 1 Hz: 32768 / 32 / 1024
 *     brio::Nvic::enable(brio::Lptim<1>::irq());
 *
 *     extern "C" void LPTIM1_IRQHandler() { (void)brio::Lptim<1>::isr(); }
 *
 * Who calls what. Bringing a timer up - init(), kernel_clock(),
 * configure(), channel(), enable(), interrupts(), the register stores and
 * the start verbs, every task's setup() - is setup's, in main() or an
 * active object's handler (an active object is a brio task the kernel
 * serves one event at a time); none of it is an interrupt handler's. The
 * verbs that wait are named for it and bounded: wait_arr_ok(),
 * wait_cmp_ok(), wait_rep_ok() and wait_dier_ok() poll for a write to
 * land (write_spins), count() retries a double read (read_spins), and the
 * tasks' setup() and LptimPwm::duty() spend those waits for the caller;
 * the stores themselves return at once. Nothing here masks interrupts.
 * isr() is the body the program binds to the instance's vector (a task's
 * own isr() where the task keeps state); clear_flags() is a single store,
 * legal from any context. disable() and reset() are one RCC reset pulse
 * and forget the configuration.
 *
 * Five facts shape this file.
 *
 * 1. Nothing here ever clears ENABLE: disable() is an RCC reset pulse
 *    (StLptim::disable() says why), and every task's setup() configures from
 *    scratch.
 *
 * 2. Three sides with three rules. CFGR and CFGR2 are written only while
 *    disabled (48.7.10, 48.7.15); DIER, CCR1, CCR2, ARR and RCR only while
 *    ENABLED (48.7.9, 48.7.12, 48.7.18, 48.7.13, 48.7.16); CCMR1's channel
 *    fields only while that channel's CCxE is clear (48.7.17). Every verb
 *    checks its side and refuses rather than store into a register the
 *    silicon ignores.
 *
 * 3. Five writes are not done when the store returns. The APB interface
 *    and the kernel logic run on different clocks (48.4.11), and a second
 *    write to ARR, RCR, CCR1, CCR2 or DIER before the previous one's
 *    ARROK, REPOK, CMP1OK, CMP2OK or DIEROK "leads to unpredictable
 *    results". The store (set_arr, set_compare, set_repetition,
 *    interrupts) is apart from the observation (the *_ok() reads and the
 *    bounded waits), and every task spends the handshake, but for a counter
 *    clocked by Input1 (lptim_bring_up() says why). CCMR1 has a timed rule instead: a second write no sooner than PRESC x 3 kernel
 *    clocks after the first (48.7.17's caution) - which is why channel()
 *    writes a channel's every field, its enable included, in one store,
 *    and why the tasks write CCMR1 once, before the counter starts.
 *
 * 4. Writing an enable bit clears its flag. On the STM32H562, ES0565 2.11.3
 *    (revision X, no workaround): "When any interrupt bit of the LPTIM_DIER
 *    register is modified, the corresponding flag of the LPTIM_ISR register
 *    is cleared by hardware"; ES0621 2.10.3 says the same of the STM32H523.
 *    And 48.6's note adds that an enable set after its flag asserts no
 *    interrupt. So interrupts() is meant for setup, before the events it
 *    arms can happen, and a program that changes an enable on a running timer
 *    reads the flag first if it matters.
 *
 * 5. An instance may lack a part. One without channels (LPTIM4 of the
 *    STM32H562) keeps one compare value and one output, whose polarity is
 *    WAVPOL's, and has no capture and no encoder (table 527). The registers
 *    do not say so - every instance has the same map - so the table does,
 *    every verb naming a missing feature refuses, and the tasks assert.
 *
 * Which kernel clocks survive a Stop, the wake line's number and the errata
 * of a chip around the block are its family's facts (brio/stm32h5/lptim.hpp).
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <optional>

#include "st/lptim_common.hpp"
#include "st/regs/lptim_v2a.hpp"
#include "util/pwm_channel.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// Vocabulary and arithmetic
// =============================================================================

/// ISR's flags; DIER's enables and ICR's clears sit at the same bits.
struct LptimV2aFlag {
    using Isr = LptimV2aRegs::Isr;
    static constexpr uint32_t cc1 = Isr::cc1if;        ///< compare match or capture, channel 1
    static constexpr uint32_t arrm = Isr::arrm;        ///< autoreload match
    static constexpr uint32_t exttrig = Isr::exttrig;  ///< external trigger edge
    static constexpr uint32_t cmp1ok = Isr::cmp1ok;    ///< CCR1 write landed
    static constexpr uint32_t arrok = Isr::arrok;      ///< ARR write landed
    static constexpr uint32_t up = Isr::up;            ///< encoder: down to up
    static constexpr uint32_t down = Isr::down;        ///< encoder: up to down
    static constexpr uint32_t ue = Isr::ue;            ///< update event (repetition underflow)
    static constexpr uint32_t repok = Isr::repok;      ///< RCR write landed
    static constexpr uint32_t cc2 = Isr::cc2if;
    static constexpr uint32_t cc1of = Isr::cc1of;      ///< overcapture, channel 1
    static constexpr uint32_t cc2of = Isr::cc2of;
    static constexpr uint32_t cmp2ok = Isr::cmp2ok;    ///< CCR2 write landed
    static constexpr uint32_t dierok = Isr::dierok;    ///< DIER write landed (no enable of its own)
    /// Every flag an interrupt can serve (DIEROK has no enable).
    static constexpr uint32_t interruptible =
        cc1 | arrm | exttrig | cmp1ok | arrok | up | down | ue | repok | cc2 | cc1of | cc2of | cmp2ok;
    static constexpr uint32_t all = interruptible | dierok;
    static constexpr uint32_t channel_flags = cc1 | cc2 | cc1of | cc2of | cmp1ok | cmp2ok;
    static constexpr uint32_t encoder_flags = up | down;

    using Dier = LptimV2aRegs::Dier;
    using Icr = LptimV2aRegs::Icr;
    static_assert((Dier::reg.defined() & ~(Dier::cc1de | Dier::cc2de | Dier::uede)) == interruptible &&
                      Icr::reg.defined() == all && Dier::cc1ie == cc1 && Dier::arrmie == arrm && Dier::cc2ie == cc2 &&
                      Dier::ueie == ue && Icr::cc1cf == cc1 && Icr::cc2cf == cc2 && Icr::dierokcf == dierok,
                  "ISR, ICR and DIER share their bit positions: isr() ANDs them");
};

/// CFGR and CFGR2 in one configuration, written while disabled.
template <typename C>
struct LptimV2aConfig {
    LptimClockSource clock = LptimClockSource::internal;   ///< CKSEL
    bool count_external = false;                           ///< COUNTMODE: count IN1's edges, sampled
    LptimPrescaler prescaler = LptimPrescaler::div1;       ///< PRESC
    LptimClockPolarity clock_polarity = LptimClockPolarity::rising;   ///< CKPOL
    LptimFilter clock_filter = LptimFilter::none;          ///< CKFLT
    LptimFilter trigger_filter = LptimFilter::none;        ///< TRGFLT
    typename C::Trigger trigger = C::Trigger::etr_pad;     ///< TRIGSEL
    LptimTriggerEdge trigger_edge = LptimTriggerEdge::software;   ///< TRIGEN
    bool timeout = false;                                  ///< TIMOUT
    LptimWaveform waveform = LptimWaveform::pwm_or_pulse;  ///< WAVE
    bool output_inverted = false;                          ///< WAVPOL (an instance without channels only)
    bool preload = false;                                  ///< PRELOAD: ARR/RCR/CCRx at the update
    bool encoder = false;                                  ///< ENC
    typename C::Capture2Source capture2 = C::Capture2Source::pad;   ///< CFGR2.IC2SEL
};

/// One channel of CCMR1 (48.7.17): an output (PWM / one pulse) or a
/// capture input.
struct LptimChannelConfig {
    bool capture = false;                     ///< CCxSEL
    bool enable = true;                       ///< CCxE
    bool active_low = false;                  ///< output: CCxP[0]
    LptimClockPolarity edge = LptimClockPolarity::rising;   ///< capture: CCxP (00, 01, 11)
    uint8_t divider = 0;                      ///< capture: ICxPSC, one capture per 1, 2, 4, 8 edges
    LptimFilter filter = LptimFilter::none;   ///< capture: ICxF
};

/// The systematic capture offset of table 541, in counter steps: the
/// captured value is the event's count plus this (it cancels in a
/// difference of two captures).
constexpr uint8_t lptim_capture_offset(LptimPrescaler p, LptimFilter f) {
    constexpr uint8_t t[4][4] = {{2, 7, 9, 13}, {3, 5, 6, 8}, {2, 3, 4, 5}, {2, 2, 3, 3}};
    const uint8_t pi = static_cast<uint8_t>(p);
    return pi < 4u ? t[pi][static_cast<uint8_t>(f)] : uint8_t{2u};
}

/// ES0565 2.11.2 (STM32H562): in one-shot mode with an ODD repetition value
/// and an APB clock slower than the kernel clock, ARRM and CMPM may not be
/// set at the end of the cycle unless ARR and CMP are at least KER / (2 x
/// APB). True where the configuration is out of the erratum's reach.
constexpr bool lptim_one_shot_safe(uint16_t arr, uint16_t cmp, uint8_t rep, uint32_t kernel_hz, uint32_t apb_hz) {
    if ((rep & 1u) == 0u || apb_hz >= kernel_hz) {
        return true;
    }
    const uint32_t floor = kernel_hz / (2u * apb_hz);
    return arr >= floor && cmp >= floor;
}

/// LptimPwm's compare for a duty of `duty` counts out of a period of
/// `top` + 1 (48.4.19: the output high while CNT > CCRx, low from the ARR
/// match), so CCRx = top - duty. 48.4.10 and 48.7.13 want ARR strictly
/// above CCRx, which a duty of 0 (CCRx = top) would break: a duty of 0 is
/// served as the smallest the rule allows, CCRx = top - 1, one count high
/// a period.
constexpr uint16_t lptim_pwm_compare(uint16_t top, uint16_t duty) {
    if (duty >= top) {
        return 0u;
    }
    if (duty == 0u) {
        return static_cast<uint16_t>(top - 1u);
    }
    return static_cast<uint16_t>(top - duty);
}

// =============================================================================
// The chip's table
// =============================================================================

/**
 * What this driver asks beside StLptimChip:
 *
 *   channels(n)          2, or 0 for an instance with one compare value, one
 *                        output and no capture
 *   capture2_valid(n, s), capture2_code(s)    channel 2's internal capture
 *                        inputs, IC2SEL
 *   output_enabled<n>(ch)    called before channel `ch` is enabled as an
 *                        output: a chip's erratum around the pin acts here
 *   kernel_clock<n, k>(clock)    the selection checked against the program's
 *                        Clock type, the counter's rate returned (0 when the
 *                        type does not know it)
 */
template <typename C>
concept LptimV2aChip = StLptimChip<C> && std::same_as<typename C::Regs, LptimV2aRegs> &&
                       requires(uint8_t n, typename C::Capture2Source s) {
                           { C::channels(n) } -> std::same_as<uint8_t>;
                           { C::capture2_valid(n, s) } -> std::same_as<bool>;
                           { C::capture2_code(s) } -> std::same_as<uint8_t>;
                           C::template output_enabled<1>(n);
                       };

/// Whether instance n of the chip can be put into configuration `c`.
template <LptimV2aChip C>
constexpr bool lptim_v2a_config_valid(uint8_t n, const LptimV2aConfig<C>& c) {
    if (!C::present(n) || !st_lptim_rules_hold(c, C::has_encoder(n))) {
        return false;
    }
    if (c.trigger_edge != LptimTriggerEdge::software && !C::trigger_valid(n, c.trigger)) {
        return false;
    }
    if (!C::capture2_valid(n, c.capture2) ||
        (c.capture2 != C::Capture2Source::pad && C::channels(n) < 2u)) {
        return false;
    }
    return !c.output_inverted || C::channels(n) == 0u;   // WAVPOL is reserved with channels (48.7.10)
}

// =============================================================================
// The resource
// =============================================================================

template <LptimV2aChip C, uint8_t n>
class LptimV2a : public StLptim<C, n> {
    using Base = StLptim<C, n>;
    using Regs = LptimV2aRegs;
    using Ccmr1 = Regs::Ccmr1;

public:
    LptimV2a() = delete;

    using Base::enabled;
    using Base::kernel_clock;
    using Base::regs;
    using Base::write_spins;
    using Flag = LptimV2aFlag;
    using Config = LptimV2aConfig<C>;

    static constexpr uint8_t channels = C::channels(n);

    /// The kernel clock, checked at compile time against the program's clock
    /// type: a PLL output only where the type runs it. Returns the rate the
    /// counter's kernel runs at, 0 for the oscillators, whose rate is the
    /// board's (the caller's to know). The bus clock under a DynamicClock is
    /// refused at compile time: the counter's rate would move under a program
    /// that keeps no user of it in the clock's list.
    template <typename C::Clock k, typename Program>
    static uint32_t kernel_clock(Program clock) {
        return C::template kernel_clock<n, k>(clock);
    }
    /// The selector's code as the RCC holds it.
    static uint8_t kernel_clock_code() { return static_cast<uint8_t>(Base::kernel_clock()); }

    // ---- configuration (disabled side) -----------------------------------------

    static constexpr bool config_valid(const Config& c) { return lptim_v2a_config_valid<C>(n, c); }

    /// CFGR and CFGR2 in two stores, the timer disabled. False, nothing
    /// written, when enabled or refused - or when a filter is asked with
    /// no kernel clock running (48.4.5).
    static bool configure(const Config& c) {
        if (enabled() || !config_valid(c)) {
            return false;
        }
        if ((c.clock_filter != LptimFilter::none || c.trigger_filter != LptimFilter::none) &&
            !Base::kernel_clock_running()) {
            return false;
        }
        auto& r = regs();
        r.CFGR = st_lptim_cfgr<Regs::Cfgr>(c, C::trigger_bits(c.trigger));
        r.CFGR2 = Regs::Cfgr2::ic2sel.of(C::capture2_code(c.capture2));
        return true;
    }

    /// One channel of CCMR1, every field and its enable in ONE store
    /// (fact 3): the channel must be disabled before (48.7.17), so a
    /// channel already enabled is refused.
    static bool channel(uint8_t ch, const LptimChannelConfig& c) {
        if (ch >= channels || c.divider > 3u || c.edge == static_cast<LptimClockPolarity>(3)) {
            return false;
        }
        auto& r = regs();
        const uint32_t shift = channel_shift * ch;
        const uint32_t held = r.CCMR1;
        if ((held & (Ccmr1::cc1e << shift)) != 0u) {
            return false;
        }
        uint32_t f = 0;
        if (c.capture) {
            const uint32_t edge = c.edge == LptimClockPolarity::both ? 3u : static_cast<uint32_t>(c.edge);
            f = Ccmr1::cc1sel | Ccmr1::cc1p.of(edge) | Ccmr1::ic1psc.of(c.divider) |
                Ccmr1::ic1f.of(static_cast<uint32_t>(c.filter));
        } else if (c.active_low) {
            f = Ccmr1::cc1p.of(1);
        }
        if (c.enable) {
            f |= Ccmr1::cc1e;
            if (!c.capture) {
                C::template output_enabled<n>(ch);
            }
        }
        r.CCMR1 = (held & ~(0xFFFFu << shift)) | (f << shift);
        return true;
    }

    /// DIER, the timer ENABLED (fact 2), then DIEROK before the next write
    /// (fact 3). Every enable bit this store changes may clear its flag
    /// (fact 4). Refused when disabled or for an enable this instance has not
    /// got.
    static bool interrupts(uint32_t mask, bool on) {
        if (!enabled() || (mask & ~offered) != 0u) {
            return false;
        }
        auto& r = regs();
        r.ICR = Flag::dierok;
        r.DIER = on ? (r.DIER | mask) : (r.DIER & ~mask);
        return true;
    }
    static uint32_t interrupts() { return regs().DIER; }

    // ---- the registers with a handshake (enabled side) --------------------------

    /// CCR1 or CCR2, by the channel counted from 0. An instance without
    /// channels keeps its one compare value in CCR1.
    static bool set_compare(uint8_t ch, uint16_t v) {
        if (!enabled() || ch >= (channels == 0u ? 1u : channels)) {
            return false;
        }
        (ch == 0u ? regs().CCR1 : regs().CCR2) = v;
        return true;
    }
    static uint16_t compare(uint8_t ch) {
        return static_cast<uint16_t>(ch == 0u ? regs().CCR1 : regs().CCR2);
    }
    /// An update event every `v` + 1 periods (48.4.16).
    static bool set_repetition(uint8_t v) {
        if (!enabled()) {
            return false;
        }
        regs().RCR = v;
        return true;
    }

    static bool cmp_ok(uint8_t ch = 0) { return (regs().ISR & cmp_flag(ch)) != 0u; }
    static bool rep_ok() { return (regs().ISR & Flag::repok) != 0u; }
    static bool dier_ok() { return (regs().ISR & Flag::dierok) != 0u; }

    static bool wait_cmp_ok(uint8_t ch = 0, uint32_t spins = write_spins) { return Base::wait(cmp_flag(ch), spins); }
    static bool wait_rep_ok(uint32_t spins = write_spins) { return Base::wait(Flag::repok, spins); }
    static bool wait_dier_ok(uint32_t spins = write_spins) { return Base::wait(Flag::dierok, spins); }

    // ---- flags and the interrupt body ---------------------------------------------

    /// ICR: write-one-to-clear, one store, any context (ES0565 and ES0621
    /// restrict no flag clear on this version).
    [[gnu::always_inline]] static void clear_flags(uint32_t mask) { regs().ICR = mask & Flag::all; }

    /// The body of this instance's vector: the flags both set and enabled,
    /// cleared and returned; two loads and at most one store.
    [[gnu::always_inline]] static uint32_t isr() {
        auto& r = regs();
        const uint32_t hit = r.ISR & r.DIER & Flag::interruptible;
        if (hit != 0u) {
            r.ICR = hit;
        }
        return hit;
    }

private:
    /// Channel 2's fields in CCMR1 are channel 1's, this many bits up.
    static constexpr uint32_t channel_shift = 16;
    static_assert(Ccmr1::cc2sel == Ccmr1::cc1sel << channel_shift && Ccmr1::cc2e == Ccmr1::cc1e << channel_shift &&
                  Ccmr1::cc2p == Ccmr1::cc1p << channel_shift && Ccmr1::ic2psc == Ccmr1::ic1psc << channel_shift &&
                  Ccmr1::ic2f == Ccmr1::ic1f << channel_shift);

    static constexpr uint32_t cmp_flag(uint8_t ch) { return ch == 0u ? Flag::cmp1ok : Flag::cmp2ok; }

    /// The interrupt enables this instance has.
    static constexpr uint32_t offered =
        Flag::interruptible & ~(channels < 2u ? Flag::cc2 | Flag::cc1of | Flag::cc2of | Flag::cmp2ok : 0u) &
        ~(Base::has_encoder ? 0u : Flag::encoder_flags);
};

// =============================================================================
// Tasks
// =============================================================================

/// The common bring-up: configured disabled, CCMR1 once, enabled, DIER
/// with its handshake, ARR with its handshake. False at the first refusal.
///
/// With Input1 as the clock nothing is waited for and no flag is cleared: the
/// input clocks the kernel logic too (48.4.12), so DIEROK and ARROK rise only
/// once its edges come, and the program's first edge may be hours away. Each
/// register is written once here; a second write to either waits for its flag.
template <class L>
bool lptim_bring_up(const typename L::Config& c, uint32_t irq_mask, uint16_t arr,
                    std::optional<LptimChannelConfig> ch1 = std::nullopt,
                    std::optional<LptimChannelConfig> ch2 = std::nullopt) {
    if (!L::configure(c)) {
        return false;
    }
    if (ch1 && !L::channel(0, *ch1)) {
        return false;
    }
    if (ch2 && !L::channel(1, *ch2)) {
        return false;
    }
    L::enable();
    if (c.clock == LptimClockSource::external_input1) {
        return (irq_mask == 0u || L::interrupts(irq_mask, true)) && L::set_arr(arr);
    }
    if (irq_mask != 0u && (!L::interrupts(irq_mask, true) || !L::wait_dier_ok())) {
        return false;
    }
    if (!L::set_arr(arr) || !L::wait_arr_ok()) {
        return false;
    }
    L::clear_flags(LptimV2aFlag::arrok | LptimV2aFlag::dierok);
    return true;
}

/**
 * LptimV2aPwm<L, ch, top>: a PwmChannel on channel `ch`, counted from 0 (0
 * is CH1, 1 is CH2; an instance without channels has its one output at 0).
 * The output is high while CNT > CCRx and falls at the ARR match (48.4.19),
 * so a duty of v counts in a period of top + 1 is CCRx = top - v; ARR = top.
 * CCRx must stay strictly below ARR (48.4.10, 48.7.13): a duty of 0 gives
 * one count high a period (lptim_pwm_compare()), and the full period is out
 * of reach too, `max` giving top counts of top + 1. A duty change waits for
 * the previous write's CMPxOK (fact 3).
 */
template <class L, uint8_t ch = 0, uint16_t top = 0xFFFF>
struct LptimV2aPwm {
    LptimV2aPwm() = delete;
    static_assert(top > 1, "a PWM period of one count has no duty to set");
    static_assert(ch < (L::channels == 0 ? 1 : L::channels), "brio LptimPwm: no such channel");

    using Flag = LptimV2aFlag;
    static constexpr uint16_t max = top;

    static bool setup(LptimPrescaler prescaler = LptimPrescaler::div1, bool active_low = false) {
        std::optional<LptimChannelConfig> c1, c2;
        const LptimChannelConfig out{.capture = false, .enable = true, .active_low = active_low};
        if constexpr (L::channels != 0) {
            (ch == 0 ? c1 : c2) = out;
        }
        if (!lptim_bring_up<L>({.prescaler = prescaler, .output_inverted = L::channels == 0 && active_low,
                                .preload = true},
                               0u, top, c1, c2)) {
            return false;
        }
        if (!L::set_compare(ch, lptim_pwm_compare(top, 0u)) || !L::wait_cmp_ok(ch)) {   // duty 0
            return false;
        }
        // This channel's CMPxOK is left standing: it says no write is in
        // flight, which the first duty() waits for. The other's is cleared.
        L::clear_flags(ch == 0 ? Flag::cmp2ok : Flag::cmp1ok);
        return L::start_continuous();
    }
    /// The duty, in counts out of `max`: waits, bounded, for the previous
    /// write's CMPxOK before it stores (a second write before it is the
    /// one the chapter forbids). False, with nothing stored, when that
    /// write did not complete inside the bound (a kernel clock that
    /// stopped) or the block refuses the store. A setup's or an active
    /// object's verb, not a handler's.
    static bool duty(uint16_t v) {
        if (!L::wait_cmp_ok(ch)) {
            return false;
        }
        L::clear_flags(ch == 0 ? Flag::cmp1ok : Flag::cmp2ok);
        return L::set_compare(ch, lptim_pwm_compare(top, v));
    }
    static uint16_t duty() {
        const uint16_t c = L::compare(ch);
        return c >= max ? uint16_t{0} : static_cast<uint16_t>(max - c);
    }
};

/// LptimV2aPeriodicTick<L>: an ARRM every `period + 1` counts and an
/// interrupt on it.
template <class L>
struct LptimV2aPeriodicTick {
    LptimV2aPeriodicTick() = delete;
    static constexpr uint32_t flag = LptimV2aFlag::arrm;
    static bool setup(LptimPrescaler prescaler, uint16_t period, bool interrupt = true) {
        return lptim_bring_up<L>({.prescaler = prescaler}, interrupt ? flag : 0u, period) && L::start_continuous();
    }
    static void stop() { L::disable(); }
};

/// LptimV2aCounter<L>: a free-running 16-bit counter carried to 32 bits by
/// its ARRM interrupt; the program binds the vector to isr(). `base` may
/// ask for an external clock or a sampled input.
template <class L>
struct LptimV2aCounter {
    LptimV2aCounter() = delete;
    using Laps = StLptimLaps<L, LptimV2aFlag::arrm>;

    static bool setup(LptimPrescaler prescaler = LptimPrescaler::div1, const typename L::Config& base = {}) {
        Laps::reset_laps();
        typename L::Config c = base;
        c.prescaler = prescaler;
        return lptim_bring_up<L>(c, LptimV2aFlag::arrm, 0xFFFFu) && L::start_continuous();
    }
    /// The count, 32 bits wide, right in any context (StLptimLaps::count32()).
    static std::optional<uint32_t> count32() { return Laps::count32(); }
    static uint32_t laps() { return Laps::laps(); }
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t served = L::isr();
        Laps::carry(served);
        return served;
    }
};

/**
 * LptimV2aCapture<L, ch>: a free-running counter and a capture channel;
 * interval() is the distance between consecutive captures in the
 * counter's modulus (table 541's offset cancels). Channel 2 can capture a
 * clock inside the chip, with no pad (the configuration's `capture2`).
 * interval() belongs to one context alone.
 */
template <class L, uint8_t ch = 0>
struct LptimV2aCapture {
    LptimV2aCapture() = delete;
    static_assert(ch < L::channels, "brio LptimCapture: this instance has no such capture channel");
    using Capture2Source = typename L::Chip::Capture2Source;
    static constexpr uint32_t flag = ch == 0 ? LptimV2aFlag::cc1 : LptimV2aFlag::cc2;
    static constexpr uint32_t overcapture_flag = ch == 0 ? LptimV2aFlag::cc1of : LptimV2aFlag::cc2of;

    static bool setup(LptimPrescaler prescaler, Capture2Source source = Capture2Source::pad, uint8_t divider = 0,
                      LptimClockPolarity edge = LptimClockPolarity::rising, LptimFilter filter = LptimFilter::none) {
        have_last_ = false;
        const LptimChannelConfig c{.capture = true, .enable = true, .edge = edge, .divider = divider, .filter = filter};
        std::optional<LptimChannelConfig> c1, c2;
        (ch == 0 ? c1 : c2) = c;
        return lptim_bring_up<L>({.prescaler = prescaler, .capture2 = source}, 0u, 0xFFFFu, c1, c2) &&
               L::start_continuous();
    }
    /// Read the capture (which clears its flag, 48.4.18) and return the
    /// distance from the previous one - nothing on the first.
    static std::optional<uint16_t> interval() {
        const uint16_t now = L::compare(ch);
        const bool had = have_last_;
        const uint16_t last = last_;
        last_ = now;
        have_last_ = true;
        if (!had) {
            return std::nullopt;
        }
        return static_cast<uint16_t>(now - last);
    }
    static void restart() { have_last_ = false; }

private:
    static inline uint16_t last_ = 0;
    static inline bool have_last_ = false;
};

/// LptimV2aEncoder<L>: encoder mode on IN1/IN2 (48.4.15): internal clock,
/// PRESC /1, continuous, the counter between 0 and `period`; the sub-mode
/// of table 540 is the clock polarity. Inputs no faster than a quarter of
/// the kernel clock.
template <class L>
struct LptimV2aEncoder {
    LptimV2aEncoder() = delete;
    static_assert(L::has_encoder, "brio LptimEncoder: this instance has no encoder mode");
    using Flag = LptimV2aFlag;
    static bool setup(uint16_t period, LptimClockPolarity sub_mode = LptimClockPolarity::both,
                      LptimFilter filter = LptimFilter::none, bool direction_interrupt = false) {
        return lptim_bring_up<L>({.clock_polarity = sub_mode, .clock_filter = filter, .encoder = true},
                                 direction_interrupt ? Flag::encoder_flags : 0u, period) &&
               L::start_continuous();
    }
    static std::optional<uint16_t> position() { return L::count(); }
    static bool went_up() { return (L::status() & Flag::up) != 0u; }
    static bool went_down() { return (L::status() & Flag::down) != 0u; }
    static void stop() { L::disable(); }
};

} // namespace brio
