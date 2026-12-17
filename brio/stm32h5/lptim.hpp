/*
 * lptim.hpp
 *
 * The STM32H5's low-power timers (RM0481 ch. 48): what a program uses for
 * a timer that keeps working while the chip sleeps - a periodic wake from
 * Stop, a PWM off the 32.768 kHz crystal, a capture of a slow clock, a
 * pulse counter that needs no oscillator, a timeout a hardware trigger
 * keeps feeding, a quadrature input. (The kernel timebase built on one is
 * stm32h5/lptim_ticker.hpp.) The two strata every brio target uses
 * (docs/design/overview.md, "Target strata"):
 *
 *  Lptim<n>        the resource - one LPTIMx block: the kernel-clock
 *                  multiplexer, the prescaler, the counter with its two
 *                  reset mechanisms, the auto-reload, the repetition
 *                  counter and the two capture/compare channels with their
 *                  write handshakes, the interrupt-enable register and its
 *                  own handshake, the trigger and input multiplexers, the
 *                  glitch filters, encoder mode, the flags, the ISR body
 *                  and the wake line.
 *
 *  LptimPad<sel>   a pad handed to IN1, IN2, ETR, CH1, CH2 (or LPTIM4's
 *                  OUT); the AF number is the data sheet's.
 *
 *  the tasks       LptimPwm (util/pwm_channel.hpp's PwmChannel),
 *                  LptimPeriodicTick, LptimCounter, LptimCapture,
 *                  LptimEncoder.
 *
 * The smallest use, a periodic interrupt on the crystal that keeps
 * running in Stop:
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
 * Seven facts shape this file.
 *
 * 1. Nothing here ever clears ENABLE. ES0565 2.11.1 (revision X):
 *    clearing CR.ENABLE "within a small time window around one LPTIM
 *    interrupt occurrence" can freeze the wake-up signal active, after
 *    which the device cannot enter Stop; the workaround is a substitution:
 *    "do not clear its ENABLE bit... reset the whole LPTIMx peripheral via
 *    the RCC". So disable() is an RCC reset pulse and no verb stores a
 *    zero into ENABLE; every task's setup() configures from scratch.
 *
 * 2. Three sides with three rules. CFGR (and CFGR2 with it) is written
 *    only while disabled (48.7.10); DIER, CCR1, CCR2, ARR and RCR only
 *    while ENABLED (48.7.9, 48.7.12, 48.7.13, 48.7.16, 48.7.18); CCMR1's
 *    channel fields only while that channel's CCxE is clear (48.7.17).
 *    Every verb checks its side and refuses rather than store into a
 *    register the silicon ignores.
 *
 * 3. Five writes are not done when the store returns. The APB interface
 *    and the kernel logic run on different clocks (48.4.11), and a second
 *    write to ARR, RCR, CCR1, CCR2 or DIER before the previous one's
 *    ARROK, REPOK, CMP1OK, CMP2OK or DIEROK "leads to unpredictable
 *    results". The store (set_arr, set_compare, set_repetition,
 *    interrupts) is apart from the observation (the *_ok() reads and the
 *    bounded waits), and every task spends the handshake. CCMR1 has a
 *    timed rule instead: a second write no sooner than PRESC x 3 kernel
 *    clocks after the first (48.7.17's caution) - which is why channel()
 *    writes a channel's every field, its enable included, in one store,
 *    and why the tasks write CCMR1 once, before the counter starts.
 *
 * 4. Writing an enable bit clears its flag. ES0565 2.11.3 (revision X, no
 *    workaround): "When any interrupt bit of the LPTIM_DIER register is
 *    modified, the corresponding flag of the LPTIM_ISR register is
 *    cleared by hardware" - and 48.6's note adds that an enable set after
 *    its flag asserts no interrupt. So interrupts() is meant for setup,
 *    before the events it arms can happen, and a program that changes an
 *    enable on a running timer reads the flag first if it matters.
 *
 * 5. A counter read is two reads. 48.4.14: with an asynchronous kernel
 *    clock a single read may be unreliable and two consecutive reads must
 *    agree; count() does that and returns std::optional. count_raw() is
 *    the single read, which RSTARE makes the only one possible.
 *
 * 6. Six instances, one LPTIM_TypeDef, and a table. Table 527 gives every
 *    instance two channels, capture and the encoder - but LPTIM4, which
 *    has no capture, no encoder and no second channel: one compare and
 *    one output (it keeps its inputs and triggers); LPTIM3..6 exist on
 *    the H56x/H57x only. The header declares every register for every
 *    instance, so what an instance is comes from the reserve
 *    (stm32h5/device_tables.hpp, the RM0481 classes only), every verb
 *    naming a missing feature refuses, and the tasks static_assert.
 *
 * 7. The kernel clock decides what survives a Stop. RCC_CCIPR2's
 *    LPTIMnSEL (11.8.41) offers PCLK (PCLK1 for LPTIM2, PCLK3 for the
 *    others), PLL2P, PLL3R, the LSE, the LSI and per_ck. Only the LSE and
 *    the LSI run through Stop with no condition (RM0481 11.4.9: every
 *    other oscillator and every PLL stops, the HSI and the CSI only on a
 *    kernel-clock request or with HSIKERON/CSIKERON); PCLK stops with the
 *    system. PLL2P is refused: ES0565 2.11.5, the LPTIM receives no kernel
 *    clock from it. PLL3R is offered where the program's Clock type runs
 *    it (PllOutputs, stm32h5/clock.hpp): kernel_clock<LptimClock::pll3_r>
 *    (clock) checks the type at compile time, and the plain kernel_clock()
 *    verb, which cannot know the type, writes the code as it writes every
 *    other. PLL3R stops in Stop, so a timer on it does not run through one.
 *    The H543/H553 have no PLL3 and call LPTIM1's and LPTIM2's code 010
 *    reserved (11.8.41): the checked form refuses it there through the
 *    Clock type, which cannot run PLL3.
 *
 * The wake path. Table 157 gives LPTIM1 EXTI line 38, LPTIM2 line 39 and
 * LPTIM3..6 lines 54..57, direct lines: the peripheral's own flag is the
 * pending state, and the line's IMR bit - set out of reset (18.7.29) -
 * lets the interrupt bring the system out of Stop. `wake_line()` is that
 * bit. And ES0565 2.2.32: with LPTIM2's channel 1 enabled as an output,
 * EXTI line 49 - unmasked at reset - can hold a wake request that keeps
 * the system out of low power; channel() masks line 49 whenever it
 * enables LPTIM2's channel-1 output, the sheet's workaround.
 *
 * Errata, ES0565 Rev 9, revision X: 2.11.1 (fact 1), 2.11.2 (a check the
 * caller makes with lptim_one_shot_safe() before start_single(), which
 * does not call it: the verb knows neither clock's rate), 2.11.3 (fact
 * 4), 2.11.5 (fact 7) and 2.2.32
 * (the wake path) apply and are acted on; 2.11.4 (overcapture stops when
 * CCxOF is cleared at a capture) is marked for revision A only and does
 * not apply to these chips. ES0621 Rev 3, the STM32H523's (revision A),
 * carries the same items word for word as 2.10.1, 2.10.2, 2.10.3, 2.10.4
 * (PLL2P, fact 7) and 2.2.17, met the same way, and has no overcapture
 * item.
 *
 * The pad map is the data sheet's (DS14258 tables 15, 16) and nothing
 * checks it: LptimPad<sel> is the caller's claim, the bench the check.
 * The DMA requests (the update and the two captures) are born with the
 * GPDMA chapter, which this stratum has not got.
 */

#pragma once

#include <stdint.h>

#include <optional>

#include "stm32h5xx.h"

#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/exti.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "util/pwm_channel.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// RCC_CCIPR2.LPTIMnSEL (11.8.41): which clock the kernel logic counts.
/// The codes are the register's; PLL2P (1, ES0565 2.11.5) is not spelled.
enum class LptimClock : uint8_t {
    pclk = 0,     ///< PCLK3 (LPTIM2: PCLK1) - stops in Stop
    pll3_r = 2,   ///< PLL3's R output, where the Clock type runs it - stops in Stop
    lse = 3,      ///< runs in Stop
    lsi = 4,      ///< runs in Stop
    per_ck = 5,   ///< RCC's per_ck (CKPERSEL: HSI at reset) - a kernel-clock request in Stop
};

/// Does this kernel clock run through a Stop with no further condition?
constexpr bool lptim_clock_runs_in_stop(LptimClock c) { return c == LptimClock::lse || c == LptimClock::lsi; }

/// CFGR.CKSEL: the kernel clock, or IN1 itself as the counter's clock.
enum class LptimClockSource : uint8_t { internal = 0, external_input1 = 1 };

/// CFGR.PRESC (table 539).
enum class LptimPrescaler : uint8_t { div1 = 0, div2, div4, div8, div16, div32, div64, div128 };

constexpr uint32_t lptim_prescaler_divider(LptimPrescaler p) { return 1UL << static_cast<uint8_t>(p); }
constexpr uint32_t lptim_counter_hz(uint32_t kernel_hz, LptimPrescaler p) {
    return kernel_hz / lptim_prescaler_divider(p);
}

/// CFGR.CKPOL: with an external clock the counting edges; in encoder mode
/// the sub-mode of table 540. Code 11 is "not allowed".
enum class LptimClockPolarity : uint8_t { rising = 0, falling = 1, both = 2 };

/// CFGR.CKFLT, CFGR.TRGFLT and CCMR1.ICxF: consecutive equal samples to
/// make a transition (48.4.5: three groups, one sensitivity each).
enum class LptimFilter : uint8_t { none = 0, samples2 = 1, samples4 = 2, samples8 = 3 };

/**
 * CFGR.TRIGSEL (table 532). Rows 0..3 are the same signal on every
 * instance; rows 4 and 5 differ between LPTIM1 and LPTIM2 and are
 * reserved on LPTIM3..6. The LPTIM2 spellings carry a marker bit that
 * lptim_trigger_code() strips and lptim_trigger_valid() reads, so each
 * row is named honestly and refused on the wrong instance.
 */
enum class LptimTrigger : uint8_t {
    etr_pad = 0,            ///< lptim_ext_trig0: the LPTIMx_ETR alternate function
    rtc_alarm_a = 1,
    rtc_alarm_b = 2,
    tamp_trg1 = 3,
    tamp_trg2 = 4,                  ///< LPTIM1 only
    gpdma1_ch1_tc = 5,              ///< LPTIM1 only
    gpdma1_ch0_tc = 4 | 0x80,       ///< LPTIM2 only
    gpdma1_ch4_tc = 5 | 0x80,       ///< LPTIM2 only
};

constexpr uint8_t lptim_trigger_code(LptimTrigger t) {
    return static_cast<uint8_t>(static_cast<uint8_t>(t) & 0x07u);
}
constexpr bool lptim_trigger_valid(uint8_t n, LptimTrigger t) {
    const uint8_t raw = static_cast<uint8_t>(t);
    if (raw <= 3u) return true;
    if (raw == 4u || raw == 5u) return n == 1u;
    return n == 2u;
}

/// CFGR.TRIGEN: a software start, or the trigger's active edge(s).
enum class LptimTriggerEdge : uint8_t { software = 0, rising = 1, falling = 2, both = 3 };

/// CFGR.WAVE: PWM/one-pulse, or set-once.
enum class LptimWaveform : uint8_t { pwm_or_pulse = 0, set_once = 1 };

/// CFGR2.IC2SEL (tables 536..538): what feeds input capture 2. The LPTIM1
/// and LPTIM2 rows differ; LPTIM3/5/6 have the pad only. LPTIM2's internal
/// sources need RCC_CCIPR1.TIMICSEL (stm32h5/tim.hpp's
/// tim_internal_capture_clocks()).
enum class LptimCapture2Source : uint8_t {
    pad = 0,
    lptim1_lsi = 1, lptim1_lse = 2,
    lptim2_hsi_div1024 = 1 | 0x80, lptim2_csi_div128 = 2 | 0x80, lptim2_hsi_div8 = 3 | 0x80,
};
constexpr bool lptim_capture2_valid(uint8_t n, LptimCapture2Source s) {
    const uint8_t raw = static_cast<uint8_t>(s);
    if (raw == 0u) return true;
    if (raw <= 3u) return n == 1u;
    return n == 2u;
}

/// The systematic capture offset of table 541, in counter steps: the
/// captured value is the event's count plus this (it cancels in a
/// difference of two captures).
constexpr uint8_t lptim_capture_offset(LptimPrescaler p, LptimFilter f) {
    constexpr uint8_t t[4][4] = {{2, 7, 9, 13}, {3, 5, 6, 8}, {2, 3, 4, 5}, {2, 2, 3, 3}};
    const uint8_t pi = static_cast<uint8_t>(p);
    return pi < 4u ? t[pi][static_cast<uint8_t>(f)] : uint8_t{2u};
}

/// ES0565 2.11.2: in one-shot mode with an ODD repetition value and an APB
/// clock slower than the kernel clock, ARRM and CMPM may not be set at the
/// end of the cycle unless ARR and CMP are at least KER / (2 x APB). True
/// where the configuration is out of the erratum's reach.
constexpr bool lptim_one_shot_safe(uint16_t arr, uint16_t cmp, uint8_t rep, uint32_t kernel_hz, uint32_t apb_hz) {
    if ((rep & 1u) == 0u || apb_hz >= kernel_hz) return true;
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
    if (duty >= top) return 0u;
    if (duty == 0u) return static_cast<uint16_t>(top - 1u);
    return static_cast<uint16_t>(top - duty);
}

#if defined(LPTIM1_BASE)

/// LPTIM_ISR flags; DIER's enables and ICR's clears sit at the same bits.
struct LptimFlag {
    static constexpr uint32_t cc1 = LPTIM_ISR_CC1IF;        ///< compare match or capture, channel 1
    static constexpr uint32_t arrm = LPTIM_ISR_ARRM;        ///< auto-reload match
    static constexpr uint32_t exttrig = LPTIM_ISR_EXTTRIG;  ///< external trigger edge
    static constexpr uint32_t cmp1ok = LPTIM_ISR_CMP1OK;    ///< CCR1 write landed
    static constexpr uint32_t arrok = LPTIM_ISR_ARROK;      ///< ARR write landed
    static constexpr uint32_t up = LPTIM_ISR_UP;            ///< encoder: down to up
    static constexpr uint32_t down = LPTIM_ISR_DOWN;        ///< encoder: up to down
    static constexpr uint32_t ue = LPTIM_ISR_UE;            ///< update event (repetition underflow)
    static constexpr uint32_t repok = LPTIM_ISR_REPOK;      ///< RCR write landed
    static constexpr uint32_t cc2 = LPTIM_ISR_CC2IF;
    static constexpr uint32_t cc1of = LPTIM_ISR_CC1OF;      ///< overcapture, channel 1
    static constexpr uint32_t cc2of = LPTIM_ISR_CC2OF;
    static constexpr uint32_t cmp2ok = LPTIM_ISR_CMP2OK;    ///< CCR2 write landed
    static constexpr uint32_t dierok = LPTIM_ISR_DIEROK;    ///< DIER write landed (no enable of its own)
    /// Every flag an interrupt can serve (DIEROK has no enable).
    static constexpr uint32_t interruptible =
        cc1 | arrm | exttrig | cmp1ok | arrok | up | down | ue | repok | cc2 | cc1of | cc2of | cmp2ok;
    static constexpr uint32_t all = interruptible | dierok;
    static constexpr uint32_t channel_flags = cc1 | cc2 | cc1of | cc2of | cmp1ok | cmp2ok;
    static constexpr uint32_t encoder_flags = up | down;
};

static_assert(LPTIM_ISR_CC1IF == LPTIM_DIER_CC1IE && LPTIM_ISR_ARRM == LPTIM_DIER_ARRMIE &&
                  LPTIM_ISR_CMP1OK == LPTIM_DIER_CMP1OKIE && LPTIM_ISR_UE == LPTIM_DIER_UEIE &&
                  LPTIM_ISR_CC2IF == LPTIM_DIER_CC2IE && LPTIM_ISR_CMP2OK == LPTIM_DIER_CMP2OKIE &&
                  LPTIM_ISR_CC1IF == LPTIM_ICR_CC1CF && LPTIM_ISR_DIEROK == LPTIM_ICR_DIEROKCF &&
                  LPTIM_ISR_CMP2OK == LPTIM_ICR_CMP2OKCF,
              "brio lptim: LPTIM_ISR, LPTIM_ICR and LPTIM_DIER share their bit positions (RM0481 48.7.2 .. "
              "48.7.9) - isr() ANDs them");

/// CFGR and CFGR2 in one configuration, written while disabled.
struct LptimConfig {
    LptimClockSource clock = LptimClockSource::internal;   ///< CKSEL
    bool count_external = false;                           ///< COUNTMODE: count IN1's edges, sampled
    LptimPrescaler prescaler = LptimPrescaler::div1;       ///< PRESC
    LptimClockPolarity clock_polarity = LptimClockPolarity::rising;   ///< CKPOL
    LptimFilter clock_filter = LptimFilter::none;          ///< CKFLT
    LptimFilter trigger_filter = LptimFilter::none;        ///< TRGFLT
    LptimTrigger trigger = LptimTrigger::etr_pad;          ///< TRIGSEL
    LptimTriggerEdge trigger_edge = LptimTriggerEdge::software;   ///< TRIGEN
    bool timeout = false;                                  ///< TIMOUT
    LptimWaveform waveform = LptimWaveform::pwm_or_pulse;  ///< WAVE
    bool output_inverted = false;                          ///< WAVPOL (LPTIM4's OUT only)
    bool preload = false;                                  ///< PRELOAD: ARR/RCR/CCRx at the update
    bool encoder = false;                                  ///< ENC
    LptimCapture2Source capture2 = LptimCapture2Source::pad;   ///< CFGR2.IC2SEL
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

constexpr bool lptim_config_valid(uint8_t n, const LptimConfig& c) {
    if (!lptim_present(n) || !lptim_known) return false;
    if (static_cast<uint8_t>(c.clock_polarity) > 2u) return false;
    const bool external = c.clock == LptimClockSource::external_input1;
    if (external && c.clock_polarity == LptimClockPolarity::both) return false;   // 48.4.12
    if (c.count_external && c.prescaler != LptimPrescaler::div1) return false;    // 48.4.12
    if (c.encoder && (!lptim_has_encoder(n) || external || c.prescaler != LptimPrescaler::div1)) {
        return false;   // 48.4.15's caution
    }
    if (c.trigger_edge != LptimTriggerEdge::software && !lptim_trigger_valid(n, c.trigger)) return false;
    if (!lptim_capture2_valid(n, c.capture2)) return false;
    if (c.capture2 != LptimCapture2Source::pad && lptim_channels(n) < 2u) return false;
    if (c.output_inverted && lptim_channels(n) != 0u) return false;   // WAVPOL is reserved with channels
    return true;
}

/// A pad handed to an LPTIM signal.
template <PinSel sel>
struct LptimPad {
    LptimPad() = delete;
    static_assert(sel.valid(), "brio LptimPad: this device or its package has no such pad");
    using pin = Pin<sel.port, sel.pin>;
    static constexpr PinSel selection = sel;
    static void claim(PinSpeed speed = PinSpeed::low) { pin::function(sel.function, {.speed = speed}); }
    static void claim_input(PinPull pull = PinPull::none) { pin::function(sel.function, {.pull = pull}); }
    static void release() { pin::release(); }
};

// =============================================================================
// The resource
// =============================================================================

template <uint8_t n>
class Lptim {
public:
    Lptim() = delete;

    static_assert(lptim_known,
                  "brio Lptim: the low-power timer chapter of this part's manual was not read (the H503's "
                  "RM0492, the H5Ex/H5Fx's)");
    static_assert(lptim_present(n),
                  "brio Lptim: this device has no such low-power timer (LPTIM1 and LPTIM2 on every class, "
                  "LPTIM3..6 on the H56x/H57x)");

    static constexpr uint8_t instance = n;
    static constexpr uint8_t channels = lptim_channels(n);
    static constexpr bool has_encoder = lptim_has_encoder(n);
    static constexpr uint8_t exti_line = lptim_exti_line(n);

    static constexpr IRQn_Type irq() { return lptim_irq(n); }
    static LPTIM_TypeDef& regs() { return *reinterpret_cast<LPTIM_TypeDef*>(lptim_base(n)); }

    // ---- clocks and reset ------------------------------------------------------

    static void bus_clock(bool on) {
        constexpr UsartBusClock bc = lptim_bus_clock(n);
        if constexpr (bc.bus == UsartBus::apb1h) {
            Rcc::apb1h_clock(bc.mask, on);
        } else {
            Rcc::apb3_clock(bc.mask, on);
        }
    }
    static bool bus_clock() {
        constexpr UsartBusClock bc = lptim_bus_clock(n);
        if constexpr (bc.bus == UsartBus::apb1h) {
            return Rcc::apb1h_clock(bc.mask);
        } else {
            return Rcc::apb3_clock(bc.mask);
        }
    }
    /// RCC_CCIPR2.LPTIMnSEL. Setup's: the field's register is shared.
    static void kernel_clock(LptimClock c) {
        (void)Rcc::kernel_clock(2, lptim_clock_select_pos(n), 3, static_cast<uint32_t>(c));
    }
    /// The same, with the kernel checked at compile time against the
    /// program's clock type: PLL3's R output only where the type runs it
    /// (fact 7). Returns the rate the counter's kernel runs at - the type's
    /// for PLL3R and the bus clock, 0 for the oscillators, whose rate is
    /// the board's or the LSI's (the caller's to know). The bus clock under
    /// a DynamicClock is refused at compile time: the counter's rate would
    /// move under a program that keeps no user of it in the clock's list;
    /// PLL3's R is a constant of the pack (stm32h5/clock.hpp).
    // clock-lint: refuses the bus clock under a DynamicClock by the static_assert
    // below; PLL3's R and the oscillators do not move with a DynamicClock's rate
    template <LptimClock k, typename C>
    static uint32_t kernel_clock(C) {
        static_assert(k != LptimClock::pll3_r || C::pll3_r_hz != 0u,
                      "brio Lptim: the Clock type does not run PLL3's R output - name its rate in the Clock's "
                      "PllOutputs (stm32h5/clock.hpp)");
        static_assert(k != LptimClock::pclk || C::is_static,
                      "brio Lptim: the bus clock moves with a DynamicClock's rate, and an Lptim follows no "
                      "rate - clock the counter from the LSE, the LSI, per_ck or PLL3's R");
        kernel_clock(k);
        if constexpr (k == LptimClock::pll3_r) {
            return C::pll3_r_hz;
        } else if constexpr (k == LptimClock::pclk) {
            return C::hz;
        } else {
            return 0u;
        }
    }
    static uint8_t kernel_clock_code() {
        return static_cast<uint8_t>(Rcc::kernel_clock(2, lptim_clock_select_pos(n), 3));
    }
    /// Whether the selected kernel clock is running now (the filters need
    /// one, 48.4.5).
    static bool kernel_clock_running() {
        switch (kernel_clock_code()) {
            case 0: return true;
            case 2: return Rcc::pll_ready(3);
            case 3: return Rcc::lse_ready();
            case 4: return (RCC->BDCR & RCC_BDCR_LSIRDY) != 0u;
            case 5: return Rcc::hsi_ready();
            default: return false;
        }
    }

    /// The block's reset pulse; the configuration is forgotten. Also the
    /// only disable (fact 1).
    static void reset() {
        constexpr UsartBusClock bc = lptim_bus_clock(n);
        if constexpr (bc.bus == UsartBus::apb1h) {
            Rcc::apb1h_reset(bc.mask);
        } else {
            Rcc::apb3_reset(bc.mask);
        }
    }
    static void disable() { reset(); }
    static void init() {
        bus_clock(true);
        reset();
    }
    static void release() {
        reset();
        bus_clock(false);
    }

    // ---- configuration (disabled side) -----------------------------------------

    static constexpr bool config_valid(const LptimConfig& c) { return lptim_config_valid(n, c); }

    /// CFGR and CFGR2 in two stores, the timer disabled. False, nothing
    /// written, when enabled or refused - or when a filter is asked with
    /// no kernel clock running (48.4.5).
    static bool configure(const LptimConfig& c) {
        if (enabled() || !config_valid(c)) {
            return false;
        }
        if ((c.clock_filter != LptimFilter::none || c.trigger_filter != LptimFilter::none) && !kernel_clock_running()) {
            return false;
        }
        LPTIM_TypeDef& r = regs();
        uint32_t cfgr = (c.clock == LptimClockSource::external_input1 ? LPTIM_CFGR_CKSEL : 0u) |
                        (static_cast<uint32_t>(c.clock_polarity) << LPTIM_CFGR_CKPOL_Pos) |
                        (static_cast<uint32_t>(c.clock_filter) << LPTIM_CFGR_CKFLT_Pos) |
                        (static_cast<uint32_t>(c.trigger_filter) << LPTIM_CFGR_TRGFLT_Pos) |
                        (static_cast<uint32_t>(c.prescaler) << LPTIM_CFGR_PRESC_Pos) |
                        (static_cast<uint32_t>(lptim_trigger_code(c.trigger)) << LPTIM_CFGR_TRIGSEL_Pos) |
                        (static_cast<uint32_t>(c.trigger_edge) << LPTIM_CFGR_TRIGEN_Pos) |
                        (c.timeout ? LPTIM_CFGR_TIMOUT : 0u) |
                        (static_cast<uint32_t>(c.waveform) << LPTIM_CFGR_WAVE_Pos) |
                        (c.output_inverted ? LPTIM_CFGR_WAVPOL : 0u) | (c.preload ? LPTIM_CFGR_PRELOAD : 0u) |
                        (c.count_external ? LPTIM_CFGR_COUNTMODE : 0u) | (c.encoder ? LPTIM_CFGR_ENC : 0u);
        r.CFGR = cfgr;
        r.CFGR2 = static_cast<uint32_t>(static_cast<uint8_t>(c.capture2) & 0x3u) << LPTIM_CFGR2_IC2SEL_Pos;
        return true;
    }

    /// One channel of CCMR1, every field and its enable in ONE store
    /// (fact 3): the channel must be disabled before (48.7.17), so a
    /// channel already enabled is refused. ES0565 2.2.32: enabling
    /// LPTIM2's channel 1 as an output masks EXTI line 49.
    static bool channel(uint8_t ch, const LptimChannelConfig& c) {
        if (ch >= channels || c.divider > 3u || c.edge == static_cast<LptimClockPolarity>(3)) {
            return false;
        }
        LPTIM_TypeDef& r = regs();
        const uint32_t shift = 16u * ch;
        if ((r.CCMR1 & (LPTIM_CCMR1_CC1E << shift)) != 0u) {
            return false;
        }
        uint32_t f = 0;
        if (c.capture) {
            const uint32_t pol = c.edge == LptimClockPolarity::both ? 3u : static_cast<uint32_t>(c.edge);
            f = LPTIM_CCMR1_CC1SEL | (pol << LPTIM_CCMR1_CC1P_Pos) |
                (static_cast<uint32_t>(c.divider) << LPTIM_CCMR1_IC1PSC_Pos) |
                (static_cast<uint32_t>(c.filter) << LPTIM_CCMR1_IC1F_Pos);
        } else if (c.active_low) {
            f = 1u << LPTIM_CCMR1_CC1P_Pos;
        }
        if (c.enable) {
            f |= LPTIM_CCMR1_CC1E;
        }
        if constexpr (n == 2u) {
            if (ch == 0u && !c.capture && c.enable) {
                (void)Exti::interrupt(49, false);   // ES0565 2.2.32
            }
        }
        r.CCMR1 = (r.CCMR1 & ~(0xFFFFu << shift)) | (f << shift);
        return true;
    }

    /// DIER, the timer ENABLED (fact 2), then DIEROK before the next write
    /// (fact 3) - and ES0565 2.11.3: every enable bit this store changes
    /// clears its flag (fact 4). Refused when disabled or for an enable this
    /// instance has not got.
    static bool interrupts(uint32_t mask, bool on) {
        if (!enabled() || (mask & ~(LptimFlag::interruptible)) != 0u) {
            return false;
        }
        if (channels < 2u && (mask & (LptimFlag::cc2 | LptimFlag::cc2of | LptimFlag::cmp2ok)) != 0u) return false;
        if (channels == 0u && (mask & (LptimFlag::cc1of)) != 0u) return false;
        if (!has_encoder && (mask & LptimFlag::encoder_flags) != 0u) return false;
        LPTIM_TypeDef& r = regs();
        r.ICR = LptimFlag::dierok;
        r.DIER = on ? (r.DIER | mask) : (r.DIER & ~mask);
        return true;
    }
    static uint32_t interrupts() { return regs().DIER; }

    // ---- running -------------------------------------------------------------

    static void enable() { regs().CR = regs().CR | LPTIM_CR_ENABLE; }
    static bool enabled() { return (regs().CR & LPTIM_CR_ENABLE) != 0u; }

    /// CNTSTRT / SNGSTRT: discarded while disabled (48.4.7), refused here.
    /// The counter starts three kernel clocks later (48.4.7's note).
    static bool start_continuous() {
        if (!enabled()) return false;
        regs().CR = regs().CR | LPTIM_CR_CNTSTRT;
        return true;
    }
    /// One-shot start; with an odd repetition value and a kernel clock
    /// faster than the APB clock, lptim_one_shot_safe() is the caller's
    /// check (ES0565 2.11.2).
    static bool start_single() {
        if (!enabled()) return false;
        regs().CR = regs().CR | LPTIM_CR_SNGSTRT;
        return true;
    }

    // ---- the registers with a handshake (enabled side) --------------------------

    /// ARR: must stay strictly above every CCRx (48.7.13).
    static bool set_arr(uint16_t v) {
        if (!enabled()) return false;
        regs().ARR = v;
        return true;
    }
    static uint16_t arr() { return static_cast<uint16_t>(regs().ARR); }
    static bool set_compare(uint8_t ch, uint16_t v) {
        if (!enabled() || ch >= (channels == 0u ? 1u : channels)) return false;
        (ch == 0u ? regs().CCR1 : regs().CCR2) = v;
        return true;
    }
    static uint16_t compare(uint8_t ch) {
        return static_cast<uint16_t>(ch == 0u ? regs().CCR1 : regs().CCR2);
    }
    static bool set_repetition(uint8_t v) {
        if (!enabled()) return false;
        regs().RCR = v;
        return true;
    }

    static bool arr_ok() { return (regs().ISR & LptimFlag::arrok) != 0u; }
    static bool cmp_ok(uint8_t ch = 0) { return (regs().ISR & (ch == 0u ? LptimFlag::cmp1ok : LptimFlag::cmp2ok)) != 0u; }
    static bool rep_ok() { return (regs().ISR & LptimFlag::repok) != 0u; }
    static bool dier_ok() { return (regs().ISR & LptimFlag::dierok) != 0u; }

    static bool wait_arr_ok(uint32_t spins = write_spins) { return wait(LptimFlag::arrok, spins); }
    static bool wait_cmp_ok(uint8_t ch = 0, uint32_t spins = write_spins) {
        return wait(ch == 0u ? LptimFlag::cmp1ok : LptimFlag::cmp2ok, spins);
    }
    static bool wait_rep_ok(uint32_t spins = write_spins) { return wait(LptimFlag::repok, spins); }
    static bool wait_dier_ok(uint32_t spins = write_spins) { return wait(LptimFlag::dierok, spins); }

    // ---- the counter ---------------------------------------------------------

    /// Two agreeing reads (fact 5); nothing when they never agreed.
    static std::optional<uint16_t> count(uint32_t spins = read_spins) {
        uint16_t a = static_cast<uint16_t>(regs().CNT);
        for (uint32_t i = 0; i < spins; ++i) {
            const uint16_t b = static_cast<uint16_t>(regs().CNT);
            if (a == b) {
                return a;
            }
            a = b;
        }
        return std::nullopt;
    }
    static uint16_t count_raw() { return static_cast<uint16_t>(regs().CNT); }

    /// COUNTRST: a synchronous reset three kernel clocks later (48.7.11),
    /// refused while the previous one is still pending (its caution) and
    /// while RSTARE is set (48.4.14: "no mechanism inside the LPTIM"
    /// keeps the two apart, so this verb does).
    static bool reset_count() {
        const uint32_t cr = regs().CR;
        if (!enabled() || (cr & (LPTIM_CR_COUNTRST | LPTIM_CR_RSTARE)) != 0u) return false;
        regs().CR = cr | LPTIM_CR_COUNTRST;
        return true;
    }
    /// RSTARE: every CNT read resets the counter (48.4.14). Setting it is
    /// refused while a COUNTRST is pending (the same warning); clearing it
    /// is always taken.
    static bool reset_on_read(bool on) {
        const uint32_t cr = regs().CR;
        if (!enabled() || (on && (cr & LPTIM_CR_COUNTRST) != 0u)) return false;
        regs().CR = on ? (cr | LPTIM_CR_RSTARE) : (cr & ~LPTIM_CR_RSTARE);
        return true;
    }
    static bool reset_on_read() { return (regs().CR & LPTIM_CR_RSTARE) != 0u; }
    /// COUNTRST still set: the reset has not landed yet.
    static bool count_reset_pending() { return (regs().CR & LPTIM_CR_COUNTRST) != 0u; }

    // ---- flags and the interrupt body ---------------------------------------------

    static uint32_t status() { return regs().ISR; }
    /// ICR: write-one-to-clear, one store, any context (this chip carries no
    /// erratum on clearing a flag).
    [[gnu::always_inline]] static void clear_flags(uint32_t mask) { regs().ICR = mask & LptimFlag::all; }

    /// The body of this instance's vector: the flags both set and enabled,
    /// cleared and returned; two loads and at most one store.
    [[gnu::always_inline]] static uint32_t isr() {
        LPTIM_TypeDef& r = regs();
        const uint32_t hit = r.ISR & r.DIER & LptimFlag::interruptible;
        if (hit != 0u) {
            r.ICR = hit;
        }
        return hit;
    }

    /// The EXTI line that carries this instance's wake (direct; unmasked
    /// at reset).
    static bool wake_line(bool on) { return Exti::interrupt(exti_line, on); }
    static bool wake_line() { return Exti::interrupt(exti_line); }

    /// The handshake waits' bound: 2,000,000 polls, each a peripheral load,
    /// a test, the count and a branch - at least four cycles, so at least
    /// 32 ms at 250 MHz. The slowest handshake measured, DIEROK on the LSE,
    /// is seven and a half kernel clocks (0.23 ms; docs/stm32h5/lptim.md).
    static constexpr uint32_t write_spins = 2'000'000;
    static constexpr uint32_t read_spins = 64;

private:
    static bool wait(uint32_t flag, uint32_t spins) {
        for (uint32_t i = 0; i < spins; ++i) {
            if ((regs().ISR & flag) != 0u) {
                return true;
            }
        }
        return (regs().ISR & flag) != 0u;
    }
};

// =============================================================================
// Tasks
// =============================================================================

/// The common bring-up: configured disabled, CCMR1 once, enabled, DIER
/// with its handshake, ARR with its handshake. False at the first refusal.
template <class L>
bool lptim_bring_up(const LptimConfig& c, uint32_t irq_mask, uint16_t arr,
                    std::optional<LptimChannelConfig> ch1 = std::nullopt,
                    std::optional<LptimChannelConfig> ch2 = std::nullopt) {
    if (!L::configure(c)) return false;
    if (ch1 && !L::channel(0, *ch1)) return false;
    if (ch2 && !L::channel(1, *ch2)) return false;
    L::enable();
    if (irq_mask != 0u && (!L::interrupts(irq_mask, true) || !L::wait_dier_ok())) return false;
    if (!L::set_arr(arr) || !L::wait_arr_ok()) return false;
    L::clear_flags(LptimFlag::arrok | LptimFlag::dierok);
    return true;
}

/**
 * LptimPwm<L, ch, top>: a PwmChannel on channel `ch`, counted from 0 (0 is
 * CH1, 1 is CH2; LPTIM4: its one output, 0). The output is high while CNT
 * > CCRx and falls at the ARR match (48.4.19), so a duty of v counts in a
 * period of top + 1 is CCRx = top - v; ARR = top. CCRx must stay strictly
 * below ARR (48.4.10, 48.7.13): a duty of 0 gives one count high a period
 * (lptim_pwm_compare()), and the full period is out of reach too, `max`
 * giving top counts of top + 1. A duty change waits for the previous
 * write's CMPxOK (fact 3), at most three kernel clocks.
 */
template <class L, uint8_t ch = 0, uint16_t top = 0xFFFF>
struct LptimPwm {
    LptimPwm() = delete;
    static_assert(top > 1, "a PWM period of one count has no duty to set");
    static_assert(ch < (L::channels == 0 ? 1 : L::channels), "brio LptimPwm: no such channel");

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
        L::clear_flags(ch == 0 ? LptimFlag::cmp2ok : LptimFlag::cmp1ok);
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
        L::clear_flags(ch == 0 ? LptimFlag::cmp1ok : LptimFlag::cmp2ok);
        return L::set_compare(ch, lptim_pwm_compare(top, v));
    }
    static uint16_t duty() {
        const uint16_t c = L::compare(ch);
        return c >= max ? uint16_t{0} : static_cast<uint16_t>(max - c);
    }
};

/// LptimPeriodicTick<L>: an ARRM every `period + 1` counts and an
/// interrupt on it.
template <class L>
struct LptimPeriodicTick {
    LptimPeriodicTick() = delete;
    static constexpr uint32_t flag = LptimFlag::arrm;
    static bool setup(LptimPrescaler prescaler, uint16_t period, bool interrupt = true) {
        return lptim_bring_up<L>({.prescaler = prescaler}, interrupt ? LptimFlag::arrm : 0u, period) &&
               L::start_continuous();
    }
    static void stop() { L::disable(); }
};

/// LptimCounter<L>: a free-running 16-bit counter carried to 32 bits by
/// its ARRM interrupt; the program binds the vector to isr().
template <class L>
struct LptimCounter {
    LptimCounter() = delete;
    static bool setup(LptimPrescaler prescaler = LptimPrescaler::div1, const LptimConfig& base = {}) {
        high_ = 0;
        LptimConfig c = base;
        c.prescaler = prescaler;
        return lptim_bring_up<L>(c, LptimFlag::arrm, 0xFFFFu) && L::start_continuous();
    }
    /// The high word and CNT as one count: laps, ARRM, CNT, ARRM, laps,
    /// taken again unless both pairs agree, and a wrap whose interrupt has
    /// not run yet - ARRM standing with CNT in its low half - counted into
    /// the high word. So the count is right where the ARRM vector cannot run
    /// between the reads, in another handler or under a mask shorter than
    /// half a lap, as well as in the program: the ticker's read_pair()
    /// (stm32h5/lptim_ticker.hpp) reads its pair the same way. nullopt when
    /// CNT does not read alike twice, or three brackets disagree.
    static std::optional<uint32_t> count32() {
        for (uint8_t attempt = 0; attempt < 3u; ++attempt) {
            const uint32_t hi0 = high_;
            const bool wrapped0 = (L::status() & LptimFlag::arrm) != 0u;
            const std::optional<uint16_t> lo = L::count();
            const bool wrapped1 = (L::status() & LptimFlag::arrm) != 0u;
            const uint32_t hi1 = high_;
            if (!lo) return std::nullopt;
            if (hi0 == hi1 && wrapped0 == wrapped1) {
                const uint32_t hi = (wrapped0 && *lo < 0x8000u) ? hi0 + 1u : hi0;
                return (hi << 16) | *lo;
            }
        }
        return std::nullopt;
    }
    static uint32_t laps() { return high_; }
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t served = L::isr();
        if ((served & LptimFlag::arrm) != 0u) high_ = high_ + 1u;
        return served;
    }

private:
    static inline volatile uint32_t high_ = 0;
};

/**
 * LptimCapture<L, ch>: a free-running counter and a capture channel;
 * interval() is the distance between consecutive captures in the
 * counter's modulus (table 541's offset cancels). On LPTIM1's channel 2
 * the LSE or the LSI, on LPTIM2's the HSI/1024, HSI/8 or CSI/128, with no
 * pad (LptimConfig::capture2). interval() belongs to one context alone.
 */
template <class L, uint8_t ch = 0>
struct LptimCapture {
    LptimCapture() = delete;
    static_assert(ch < L::channels, "brio LptimCapture: this instance has no such capture channel");
    static constexpr uint32_t flag = ch == 0 ? LptimFlag::cc1 : LptimFlag::cc2;
    static constexpr uint32_t overcapture_flag = ch == 0 ? LptimFlag::cc1of : LptimFlag::cc2of;

    static bool setup(LptimPrescaler prescaler, LptimCapture2Source source = LptimCapture2Source::pad,
                      uint8_t divider = 0, LptimClockPolarity edge = LptimClockPolarity::rising,
                      LptimFilter filter = LptimFilter::none) {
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
        if (!had) return std::nullopt;
        return static_cast<uint16_t>(now - last);
    }
    static void restart() { have_last_ = false; }

private:
    static inline uint16_t last_ = 0;
    static inline bool have_last_ = false;
};

/// LptimEncoder<L>: encoder mode on IN1/IN2 (48.4.15): internal clock,
/// PRESC /1, continuous, the counter between 0 and `period`; the sub-mode
/// of table 540 is the clock polarity. Inputs no faster than a quarter of
/// the kernel clock.
template <class L>
struct LptimEncoder {
    LptimEncoder() = delete;
    static_assert(L::has_encoder, "brio LptimEncoder: table 527 gives LPTIM4 no encoder mode");
    static bool setup(uint16_t period, LptimClockPolarity sub_mode = LptimClockPolarity::both,
                      LptimFilter filter = LptimFilter::none, bool direction_interrupt = false) {
        return lptim_bring_up<L>({.clock_polarity = sub_mode, .clock_filter = filter, .encoder = true},
                                 direction_interrupt ? LptimFlag::encoder_flags : 0u, period) &&
               L::start_continuous();
    }
    static std::optional<uint16_t> position() { return L::count(); }
    static bool went_up() { return (L::status() & LptimFlag::up) != 0u; }
    static bool went_down() { return (L::status() & LptimFlag::down) != 0u; }
    static void stop() { L::disable(); }
};

#endif // LPTIM1_BASE

} // namespace brio
