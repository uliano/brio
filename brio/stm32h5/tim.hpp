/*
 * tim.hpp
 *
 * The STM32H5's timers (RM0481 ch. 43 to 47): what a program uses for a
 * PWM output, a complementary pair with dead time, a measured period or
 * interval, an event counter, a periodic interrupt, a one-shot pulse or a
 * quadrature encoder with its index. (The kernel's own time runs on the
 * platform's timebase, stm32h5/ticker.hpp or stm32h5/lptim_ticker.hpp;
 * the low-power timers are stm32h5/lptim.hpp's.) The header has the two
 * strata every brio target's peripheral header has
 * (docs/design/overview.md, "Target strata"):
 *
 *  Tim<n>          the resource - one TIMx block: the time base
 *                  (prescaler, counter, auto-reload with its preload,
 *                  dithering), the counting modes, the capture/compare
 *                  channels in both their faces, the slave controller and
 *                  the master outputs, the encoder's index, the break and
 *                  dead-time unit with its break inputs, the input and
 *                  trigger multiplexers, the DMA burst engine's
 *                  registers, the flags and the interrupt body isr().
 *
 *  TimPad<sel>     a pad handed to a timer channel (the AF number is the
 *                  data sheet's - fact 6 below).
 *
 *  the tasks       TimPwm / TimPairPwm (util/pwm_channel.hpp's
 *                  PwmChannel, one output and a complementary pair),
 *                  TimPeriodMeter / TimIntervalMeter (what
 *                  util/meter_sampler.hpp's MeterLatch is fed from),
 *                  TimEventCounter / TimGatedCounter (one timer measuring
 *                  another with no wire and no CPU), TimPeriodicTick,
 *                  TimOnePulse, TimEncoder.
 *
 * The smallest use, a 10 kHz PWM on PA0 at the board's 250 MHz (`clock`
 * the board's clock type, board::Clock). Channels are counted from 0 in
 * every verb and task: 0 is the chapter's CH1.
 *
 *   constexpr brio::PinSel wave{'A', 0, brio::PinFunction::af1};   // TIM2_CH1
 *   using Wave = brio::Tim<2>;
 *   using Lamp = brio::TimPwm<Wave, 0, 999>;                       // CH1, 1000 steps
 *   Wave::init();                                                  // clock on, reset
 *   brio::TimPad<wave>::claim();
 *   // false only for a setting the timer refuses, which this one is not
 *   (void)Lamp::setup(Wave::clock_hz(clock) / 1000u / 10'000u - 1u);   // prescaler 24
 *   Lamp::duty(250);                                               // a quarter
 *
 * Who calls what, and from where. init(), release(), configure(), the
 * channel, slave, master, index, break, multiplexer and burst verbs, and
 * every task's setup(), are setup verbs: main(), or an active object's
 * handler (an active object is a brio task the kernel serves one event at
 * a time), never an interrupt handler. They are read-modify-writes of the
 * block's registers, and init()/release() of the RCC's shared enable and
 * reset registers, with no guard of their own; nothing in this file masks
 * interrupts and nothing waits. isr(mask) is the interrupt body: the
 * program's handler for a timer vector calls it, with vector_flags() of
 * that vector on a timer that has four, and it reads and clears in three
 * accesses (DIER and SR loaded, SR stored). set_compare() - and so a
 * task's duty() - is a load of CR1 (whether dithering is on) and one
 * store of CCRy, legal from any context, except on TIM1/TIM8's channel 4
 * (CH5), where it is a read-modify-write of CCR5 that keeps the group
 * bits and so must not race group_with_channel5(). set_count(), flags()
 * and clear_flags() are single loads or stores, legal from any context;
 * interrupts(mask, on) is a read-modify-write of DIER, so a handler and
 * the loop that both change enables race on it.
 *
 * Seven facts that shape this file.
 *
 * 1. One TIM_TypeDef, fourteen timers of five kinds. The device header
 *    declares every register for every instance, so `TIM13->SMCR`
 *    compiles and writes a hole: TIM13/14 have no slave controller
 *    (46.8), TIM6/7 no channel (45.4), TIM12 no DMA (46.2). What a timer
 *    is - counter width, channels, complementary outputs, slave and
 *    master, break inputs, repetition width, centre-aligned counting,
 *    encoder and index, ETR, DMA, the asymmetric dead time - comes from
 *    stm32h5/device_tables.hpp (the reserve, the table of what each part
 *    has), where those facts are the reference manual's, one chapter per
 *    kind, keyed by instance and reached only for an instance the header
 *    declares. They are RM0481's: on the H503 and the H5Ex/H5Fx, whose
 *    manuals were not read, no Tim<n> compiles. Every verb that names a
 *    feature an instance lacks refuses - false, nothing written - and the
 *    tasks static_assert on what they need.
 *
 * 2. The status register is rc_w0: a flag of TIMx_SR is cleared by
 *    writing zero to it, a one has no effect (43.6.5), so clearing is
 *    `SR = ~flags` - one store, and a flag that arrives between a read
 *    and the store survives. The EXTI beside it is write-one-to-clear
 *    (stm32h5/exti.hpp), so the reflex learned there is wrong here.
 *
 * 3. The prescaler and the auto-reload are shadowed. PSC is copied into
 *    the working register at the next update event (43.3.3); ARR is too
 *    with CR1.ARPE set, and at once with it clear. A configuration is in
 *    force after an update, which is why configure() ends with EGR.UG and
 *    then clears the UIF that update raised.
 *
 * 4. A compare register is preloaded by default here, a choice: CCyPE is
 *    clear out of reset (a write to CCRy acts at once and can cut a pulse
 *    short); every output channel this driver configures sets it, since a
 *    PwmChannel::duty() that can glitch is not one an actuator can use
 *    (43.3.13's PWM recipe asks for it). TimChannelConfig::preload = false
 *    reaches the unbuffered behaviour.
 *
 * 5. The counter's clock is HCLK under this stratum's clock task. RM0481
 *    11.8.5 (RCC_CFGR1.TIMPRE): with TIMPRE clear a timer counts rcc_hclk1
 *    while its APB prescaler divides by 1 or 2, twice the APB clock beyond;
 *    stm32h5/clock.hpp's Clock keeps every prescaler at 1 and TIMPRE at
 *    its reset value, so `clock_hz(clock)` is the core's rate, and
 *    `clock_ok()` asks the silicon whether that still holds.
 *
 * 6. The pad map is the data sheet's and nothing checks it. Which AF
 *    carries TIM2_CH1 on PA0 is DS14258 table 15 and DS14540 table 14
 *    (AF1); the device header
 *    has no symbol for it. A timer pad is a PinSel the caller writes,
 *    TimPad<sel> the claim, the bench the only check.
 *
 * 7. Measuring with no wire. The chapter gives a timer three internal
 *    eyes, which the reference suite uses instead of jumpers:
 *     - the internal triggers ITR0..ITR15 (tables 456, 480, 502, 514): a
 *       master's TRGO - its update, its OC1REF - reaches a slave's
 *       trigger input, so a slave in external clock or gated mode counts
 *       another timer exactly (`tim_internal_trigger()` names the links);
 *     - the input multiplexer TISEL (tables 452..455, 476..479, 500, 501,
 *       512, 513): TIM16's TI1 reaches the LSI, the LSE and the RTC
 *       wake-up, TIM15's the LSE, the CSI/128, MCO2 and the CHANNEL-1
 *       PADS of TIM2/3/4, TIM12's the HSI/1024 and the CSI/128 - so a
 *       capture weighs an oscillator against the core clock, or reads a
 *       pad another timer drives, with nothing attached;
 *     - the ETR multiplexer (tables 457, 481): TIM2's ETR code 3 is the
 *       LSE, a clock reference; codes 8..11 are the other general timers'
 *       ETR pads, so one timer's index or trigger can come off a pad
 *       another timer's AF owns.
 *
 * What the H5's timer adds over the STM32G0/F4 generations, each used:
 * DITHERING (CR1.DITHEN: the compare and auto-reload carry four fraction
 * bits spread over sixteen periods, 43.3.13 "Dithering mode"), the
 * ENCODER INDEX and the pulse generator (TIMx_ECR, 43.6.25), the encoder
 * clock-plus-direction modes (SMS 1010..1111), the ASYMMETRIC DEAD TIME
 * (TIMx_DTR2), the bidirectional break with its disarm (BDTR.BKBID,
 * BKDSRM), the break inputs' enables and polarities (AF1, AF2), the
 * five-bit trigger selection (ITR4..ITR15), the DMA burst's source
 * selection (DCR.DBSS) and the SMS preload (SMCR.SMSPE/SMSPS).
 *
 * Errata, ES0565 Rev 9, revision X - both TIM items apply:
 *  - 2.10.1 bidirectional break with short pulses: a break pulse shorter
 *    than two kernel clock periods, a software break among them, is not
 *    reflected on the bidirectional pad. No workaround; the sheet's
 *    mitigation is the break interrupt, the CPU forcing the pad. The
 *    driver offers BKBID and states it on the field; the suite's
 *    software break checks MOE, never the pad.
 *  - 2.10.2 the USB start of frame on TIM2's and TIM5's ITR12 "might not
 *    be properly synchronized": slave() refuses ITR12 on those two
 *    timers. The workaround is a wire from PA8 (USB SOF) to the ETR pad,
 *    and ETR is offered.
 * ES0621 Rev 3, the STM32H523's (revision A): 2.9.1 and 2.9.3 are the two
 * items above, word for word (2.9.3 lists the SOF item although RM0481
 * table 480's footnote gives ITR12 the SOF on the H562/H563/H573 alone;
 * slave() refuses ITR12 on TIM2/5 everywhere, so either reading is met).
 * 2.9.2 is new: in the combined PWM mode 1 and the asymmetric PWM modes,
 * ocref_clr may re-enable or disable the output unexpectedly, no
 * workaround - output_channel() refuses clear_on_ocref_clr with those
 * three modes on that class, and output_mode() refuses the three modes
 * while the channel's OCyCE is set (device_tables.hpp's
 * tim_ocref_clr_in_combined_modes).
 */

#pragma once

#include <stdint.h>

#include <optional>

#include "stm32h5xx.h"

#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "util/clock.hpp"
#include "util/pwm_channel.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// CR1.DIR - which way an edge-aligned counter runs (43.6.1). Only the
/// advanced timers and TIM2..5 have it; the rest count up.
enum class TimDirection : uint8_t { up = 0, down = 1 };

/// CR1.CMS - edge-aligned, or centre-aligned with the compare flag set
/// counting down, up or both (43.6.1).
enum class TimAlignment : uint8_t { edge = 0, center_down = 1, center_up = 2, center_both = 3 };

/// CR1.CKD - tDTS, the filters' sampling clock and the dead-time unit,
/// as the timer clock divided by 1, 2 or 4 (code 3 reserved).
enum class TimClockDivision : uint8_t { div1 = 0, div2 = 1, div4 = 2 };

/**
 * SMCR.TS - what the slave controller listens to: the five-bit code of
 * 43.6.3. ITR0..ITR3 keep codes 0..3, ITR4..ITR15 are codes 8..19;
 * `tim_itr(k)` spells the k-th, and `tim_internal_trigger(slave, k)`
 * (stm32h5/device_tables.hpp) says which timer is behind it.
 */
enum class TimTrigger : uint8_t {
    itr0 = 0, itr1 = 1, itr2 = 2, itr3 = 3,
    ti1_edge = 4,    ///< tim_ti1f_ed: one pulse per transition of TI1 (never gate on it)
    ti1 = 5,         ///< tim_ti1fp1
    ti2 = 6,         ///< tim_ti2fp2
    etr = 7,         ///< tim_etrf
    itr4 = 8, itr5 = 9, itr6 = 10, itr7 = 11, itr8 = 12, itr9 = 13, itr10 = 14, itr11 = 15,
    itr12 = 16, itr13 = 17, itr14 = 18, itr15 = 19,
};

/// The trigger code of internal trigger k (0..15).
constexpr TimTrigger tim_itr(uint8_t k) {
    return static_cast<TimTrigger>(k < 4u ? k : static_cast<uint8_t>(k + 4u));
}
/// Which ITR a trigger code is, or 0xFF for one that is not internal.
constexpr uint8_t tim_itr_index(TimTrigger t) {
    const uint8_t c = static_cast<uint8_t>(t);
    return c < 4u ? c : (c >= 8u && c <= 19u) ? static_cast<uint8_t>(c - 4u) : uint8_t{0xFFu};
}
/// The ITR by which slave `n` reaches master `m`, as a trigger code; the
/// direction a caller thinks in. 0xFF (no code) when there is no link.
constexpr uint8_t tim_trigger_index_for(uint8_t n, uint8_t master) {
    for (uint8_t k = 0; k < 16u; ++k) {
        if (tim_internal_trigger(n, k) == master) {
            return static_cast<uint8_t>(tim_itr(k));
        }
    }
    return 0xFFu;
}
/// Whether the link is the master's OC1 rather than its TRGO: TIM13, 14,
/// 16 and 17 have no master mode, and what reaches a slave is their
/// channel-1 waveform (tables 456, 480: "tim13_oc1" and friends).
constexpr bool tim_internal_trigger_is_oc1(uint8_t n, uint8_t itr) {
    const uint8_t s = tim_internal_trigger(n, itr);
    return s == 13u || s == 14u || s == 16u || s == 17u;
}

/// SMCR.SMS - what the trigger does to the counter (43.6.3): codes
/// 0001..0011 and 1010..1111 are the encoder's (the advanced timers and
/// TIM2..5), 1000 and 1001 the combined modes.
enum class TimSlaveMode : uint8_t {
    disabled = 0,
    encoder1 = 1,                 ///< x2: count on TI1FP1 edges, direction from TI2FP2's level
    encoder2 = 2,                 ///< x2: count on TI2FP2 edges, direction from TI1FP1's level
    encoder3 = 3,                 ///< x4: both edges of both inputs
    reset = 4,
    gated = 5,
    trigger = 6,
    external_clock1 = 7,
    combined_reset_trigger = 8,
    combined_gated_reset = 9,
    clock_direction_x2 = 10,      ///< clock plus direction, x2
    clock_direction_x1 = 11,      ///< clock plus direction, x1, TI2FP2's edge by CC2P
    directional_clock_x2 = 12,
    directional_clock_x1 = 13,
    quadrature_x1_ti1 = 14,       ///< x1, TI1FP1's edges only, edge by CC1P
    quadrature_x1_ti2 = 15,       ///< x1, TI2FP2's edges only, edge by CC2P
};

constexpr bool tim_slave_mode_is_encoder(TimSlaveMode m) {
    const uint8_t c = static_cast<uint8_t>(m);
    return (c >= 1u && c <= 3u) || c >= 10u;
}
/// The quadrature modes, the ones whose index position is an AB state
/// (43.6.25's IPOS; the clock modes read IPOS[0] as a clock level).
constexpr bool tim_slave_mode_is_quadrature(TimSlaveMode m) {
    const uint8_t c = static_cast<uint8_t>(m);
    return (c >= 1u && c <= 3u) || c == 14u || c == 15u;
}

/// CR2.MMS - what this timer publishes on TRGO (43.6.2): code 1000 is the
/// encoder clock (the encoder timers only).
enum class TimMasterMode : uint8_t {
    reset = 0, enable = 1, update = 2, compare_pulse = 3,
    oc1ref = 4, oc2ref = 5, oc3ref = 6, oc4ref = 7,
    encoder_clock = 8,
};

/// CR2.MMS2 - what TIM1 and TIM8 publish on TRGO2, the ADC's trigger
/// (43.6.2): the sixteen codes of the table.
enum class TimMasterMode2 : uint8_t {
    reset = 0, enable = 1, update = 2, compare_pulse = 3,
    oc1ref = 4, oc2ref = 5, oc3ref = 6, oc4ref = 7, oc5ref = 8, oc6ref = 9,
    oc4ref_edges = 10, oc6ref_edges = 11, oc4ref_or_oc6ref_rising = 12,
    oc4ref_rising_oc6ref_falling = 13, oc5ref_or_oc6ref_rising = 14,
    oc5ref_rising_oc6ref_falling = 15,
};

/// CCMRx.OCyM - what a compare match does to the output (43.6.8, 43.6.10):
/// four bits split by the silicon across bit 16 (24) and bits 6:4 (14:12).
/// Codes 1010 and 1011 exist on channels 3 and 4 of the encoder timers
/// only (43.3.24, 43.3.26).
enum class TimOutputMode : uint8_t {
    frozen = 0,
    active_on_match = 1,
    inactive_on_match = 2,
    toggle = 3,
    force_inactive = 4,
    force_active = 5,
    pwm1 = 6,                 ///< active while CNT < CCRy (counting up)
    pwm2 = 7,                 ///< the complement of pwm1
    retriggerable_opm1 = 8,
    retriggerable_opm2 = 9,
    pulse_on_compare = 10,    ///< a pulse of ECR.PW at each match - channels 3, 4
    direction_output = 11,    ///< OCyREF = CR1.DIR - channels 3, 4
    combined_pwm1 = 12,
    combined_pwm2 = 13,
    asymmetric_pwm1 = 14,
    asymmetric_pwm2 = 15,
};

/// CCMRx.CCyS - an output, or an input on one of three sources (43.6.7).
enum class TimChannelSelect : uint8_t { output = 0, direct = 1, indirect = 2, trc = 3 };

/// CCER.CCyP/CCyNP for an input channel: 00 rising, 01 falling, 11 both.
enum class TimCapturePolarity : uint8_t { rising = 0, falling = 1, both = 3 };

/// CCMRx.ICyPSC - capture one edge in 1, 2, 4 or 8.
enum class TimCapturePrescaler : uint8_t { every = 0, every2 = 1, every4 = 2, every8 = 3 };

/// DCR.DBA - the burst engine's base as a word offset from TIMx_CR1, named
/// (43.6.29's list follows the register map, 43.6.31).
enum class TimBurstBase : uint8_t {
    cr1 = 0, cr2 = 1, smcr = 2, dier = 3, sr = 4, egr = 5,
    ccmr1 = 6, ccmr2 = 7, ccer = 8, cnt = 9, psc = 10, arr = 11,
    rcr = 12, ccr1 = 13, ccr2 = 14, ccr3 = 15, ccr4 = 16, bdtr = 17,
    ccr5 = 18, ccr6 = 19, ccmr3 = 20, dtr2 = 21, ecr = 22, tisel = 23,
    af1 = 24, af2 = 25,
};

/// DCR.DBSS - which request triggers a burst (43.6.29); code 0 reserved.
enum class TimBurstSource : uint8_t { update = 1, cc1 = 2, cc2 = 3, cc3 = 4, cc4 = 5, com = 6, trigger = 7 };

/// The time base. `period` is ARR and is refused at zero (a null
/// auto-reload blocks the counter, 43.6.14). With `dithering` the period
/// and every compare carry four fraction bits (43.3.13): the integer part
/// in bits 19:4 (31:4 on TIM2/5), the sixteenths below - so `period` is
/// then sixteen times the period in counts.
struct TimConfig {
    uint16_t prescaler = 0;                ///< PSC: the counter clock is the timer clock / (PSC + 1)
    uint32_t period = 0xFFFF;              ///< ARR
    TimDirection direction = TimDirection::up;
    TimAlignment alignment = TimAlignment::edge;
    TimClockDivision clock_division = TimClockDivision::div1;
    bool auto_reload_preload = false;      ///< CR1.ARPE
    bool one_pulse = false;                ///< CR1.OPM
    bool update_disable = false;           ///< CR1.UDIS
    bool update_on_overflow_only = false;  ///< CR1.URS
    bool uif_remap = false;                ///< CR1.UIFREMAP: UIF copied into CNT bit 31
    bool dithering = false;                ///< CR1.DITHEN
    uint16_t repetition = 0;               ///< RCR: 16 bits on TIM1/8, 8 on TIM15/16/17
};

/// One capture/compare channel as an output.
struct TimChannelConfig {
    TimOutputMode mode = TimOutputMode::frozen;
    uint32_t compare = 0;                  ///< CCRy (with dithering, in sixteenths)
    bool preload = true;                   ///< CCMRx.OCyPE - fact 4
    bool fast = false;                     ///< CCMRx.OCyFE
    bool clear_on_ocref_clr = false;       ///< CCMRx.OCyCE
    bool active_low = false;               ///< CCER.CCyP
    bool complementary_active_low = false; ///< CCER.CCyNP
    bool enable = true;                    ///< CCER.CCyE
    bool complementary_enable = false;     ///< CCER.CCyNE
    bool idle_high = false;                ///< CR2.OISy  (break-capable timers)
    bool complementary_idle_high = false;  ///< CR2.OISyN
};

/// One capture/compare channel as an input.
struct TimCaptureConfig {
    TimChannelSelect select = TimChannelSelect::direct;
    TimCapturePolarity polarity = TimCapturePolarity::rising;
    TimCapturePrescaler prescaler = TimCapturePrescaler::every;
    uint8_t filter = 0;                    ///< ICyF 0..15
    bool enable = true;                    ///< CCER.CCyE
};

/// The slave controller, one configuration because SMS and TS belong
/// together (43.6.3: TS changed only while unused).
struct TimSlaveConfig {
    TimSlaveMode mode = TimSlaveMode::disabled;
    TimTrigger trigger = TimTrigger::itr0;
    bool master_slave = false;             ///< SMCR.MSM
    bool mode_preload = false;             ///< SMCR.SMSPE: SMS taken at the next update or index
    bool preload_on_index = false;         ///< SMCR.SMSPS: that transfer on the index, not the update
};

/// SMCR's external-trigger half and the ETR's input selection (43.6.3).
struct TimEtrConfig {
    bool inverted = false;     ///< ETP
    uint8_t prescaler = 0;     ///< ETPS: 0 off, 1 /2, 2 /4, 3 /8 (ETRP at most a quarter of the timer clock)
    uint8_t filter = 0;        ///< ETF 0..15
    bool clock_mode2 = false;  ///< ECE: the counter clocks on ETRF's edges
};

constexpr bool tim_etr_config_valid(const TimEtrConfig& c) { return c.prescaler <= 3u && c.filter <= 15u; }

/// BDTR and DTR2, the break and dead-time unit (43.6.20, 43.6.24). LOCK
/// is written once and freezes its level's fields until the next reset -
/// DTR2's among them, which is why DTR2 is written first.
struct TimBreakDeadTime {
    uint8_t dead_time = 0;              ///< DTG, raw (tim_dead_time_code() searches one)
    bool asymmetric = false;            ///< DTR2.DTAE: the falling edge gets its own dead time
    uint8_t dead_time_falling = 0;      ///< DTR2.DTGF, the same coding
    bool dead_time_preload = false;     ///< DTR2.DTPE
    bool main_output_enable = true;     ///< MOE
    bool automatic_output_enable = false;  ///< AOE
    bool break_enable = false;          ///< BKE
    bool break_active_high = false;     ///< BKP
    uint8_t break_filter = 0;           ///< BKF 0..15
    bool break_bidirectional = false;   ///< BKBID - ES0565 2.10.1: a pulse under two kernel clocks never reaches the pad
    bool break2_enable = false;         ///< BK2E (TIM1/8) - 43.6.20: only with OSSR = OSSI = 1
    bool break2_active_high = false;    ///< BK2P
    uint8_t break2_filter = 0;          ///< BK2F 0..15
    bool break2_bidirectional = false;  ///< BK2BID - the same erratum
    bool off_state_run = false;         ///< OSSR
    bool off_state_idle = false;        ///< OSSI
    uint8_t lock = 0;                   ///< LOCK 0..3, one-way
};

/// TIMx_AF1/AF2's break-input half (43.6.27, 43.6.28): the BKIN pad's
/// enable and polarity, and the comparator inputs (none on the H562).
struct TimBreakInputs {
    bool pad = true;                    ///< BKINE (the reset value)
    bool pad_inverted = false;          ///< BKINP, read with BKP
    uint8_t comparators = 0;            ///< BKCMP1E..BKCMP8E as a mask
    uint8_t comparators_inverted = 0;   ///< BKCMP1P..BKCMP4P as a mask
};

/// TIMx_ECR's index half (43.6.25): which edge of the index input (ETR)
/// resets the counter, in which direction, at which encoder state.
enum class TimIndexDirection : uint8_t { any = 0, up = 1, down = 2 };
enum class TimIndexBlank : uint8_t { none = 0, ti3 = 1, ti4 = 2 };
struct TimIndexConfig {
    bool enable = true;                       ///< IE
    TimIndexDirection direction = TimIndexDirection::any;   ///< IDIR
    TimIndexBlank blank = TimIndexBlank::none;               ///< IBLK
    bool first_only = false;                  ///< FIDX
    uint8_t position = 0;                     ///< IPOS: the AB state (quadrature) or clock level
};

/// The quadrature interface: which mode, and each track's inversion -
/// what "polarity" means in encoder mode (43.6.11's note forbids both
/// edges on an encoder input).
struct TimEncoderConfig {
    TimSlaveMode mode = TimSlaveMode::encoder3;
    uint8_t filter = 0;
    bool invert_a = false;
    bool invert_b = false;
};

/// The dead time a DTG code produces, in tDTS ticks (43.6.20's ranges).
constexpr uint16_t tim_dead_time_ticks(uint8_t dtg) {
    if ((dtg & 0x80u) == 0u) {
        return dtg;
    }
    if ((dtg & 0xC0u) == 0x80u) {
        return static_cast<uint16_t>((64u + (dtg & 0x3Fu)) * 2u);
    }
    if ((dtg & 0xE0u) == 0xC0u) {
        return static_cast<uint16_t>((32u + (dtg & 0x1Fu)) * 8u);
    }
    return static_cast<uint16_t>((32u + (dtg & 0x1Fu)) * 16u);
}

/// The smallest DTG code whose dead time reaches `ticks`, 0xFF where the
/// ranges cannot (above 1008): "at least", never less.
constexpr uint8_t tim_dead_time_code(uint16_t ticks) {
    for (uint16_t c = 0; c < 256u; ++c) {
        if (tim_dead_time_ticks(static_cast<uint8_t>(c)) >= ticks) {
            return static_cast<uint8_t>(c);
        }
    }
    return 0xFFu;
}

/// Named TISEL codes for the sources the reference suite uses, each the
/// row of its table; a code is valid on its own timer and channel only.
struct TimInput {
    static constexpr uint8_t pad = 0;
    /// TIM15 TI1 (table 512).
    static constexpr uint8_t tim15_tim2_ch1 = 1, tim15_tim3_ch1 = 2, tim15_tim4_ch1 = 3,
                             tim15_lse = 4, tim15_csi_div128 = 5, tim15_mco2 = 6;
    /// TIM15 TI2 (table 513).
    static constexpr uint8_t tim15_tim2_ch2 = 1, tim15_tim3_ch2 = 2, tim15_tim4_ch2 = 3;
    /// TIM16 TI1 (table 512).
    static constexpr uint8_t tim16_lsi = 1, tim16_lse = 2, tim16_rtc_wakeup = 3;
    /// TIM17 TI1 (table 512): the HSE divided to 1 MHz - present only
    /// with TIM17_OR1's RTCPRE set (the table's footnote; OR1 is not
    /// written by this driver) - and MCO1.
    static constexpr uint8_t tim17_hse_1mhz = 2, tim17_mco1 = 3;
    /// TIM12 TI1 (table 500): the two internal clocks behind TIMICSEL.
    static constexpr uint8_t tim12_hsi_div1024 = 4, tim12_csi_div128 = 5;
};

/// Named ETRSEL codes (tables 457, 481) the suite uses.
struct TimEtrSource {
    static constexpr uint8_t pad = 0;
    static constexpr uint8_t tim2_lse = 3;
    static constexpr uint8_t tim2_tim5_etr = 11;   ///< the TIM5_ETR pad (PA4 AF2 on the H562), read by TIM2
};

/// RCC_CCIPR1.TIMICSEL (11.8.40): hsi_ker_ck/1024, hsi_ker_ck/8 and
/// csi_ker_ck/128 offered to the captures of TIM12, TIM15 and LPTIM2 -
/// off at reset, and the TISEL codes behind them read nothing until it is
/// set. One bit for all three consumers: setup's.
inline void tim_internal_capture_clocks(bool on) {
    (void)Rcc::kernel_clock(1, RCC_CCIPR1_TIMICSEL_Pos, 1, on ? 1u : 0u);
}

/// The timer clock: HCLK under this stratum's Clock (fact 5).
template <typename Clock>
constexpr uint32_t tim_clock_hz(Clock) {
    static_assert(Clock::is_static,
                  "brio Tim: every period, prescaler and capture of a timer is in timer-clock "
                  "cycles, and a clock that moves would move all of them; the timers take a "
                  "static clock");
    return Clock::hz;
}

/// A pad handed to a timer channel.
///
///   constexpr brio::PinSel wave{'A', 0, brio::PinFunction::af1};   // TIM2_CH1
///   brio::TimPad<wave>::claim();
///
/// The AF number is the data sheet's (DS14258 tables 15, 16) and nothing
/// can check it (fact 6). Both claims configure the pad through
/// stm32h5/pin.hpp, a read-modify-write of the port: setup's. The pad's
/// input buffer stays live in alternate mode, so a driven waveform reads
/// on IDR and an EXTI line can watch it.
template <PinSel sel>
struct TimPad {
    TimPad() = delete;

    static_assert(sel.valid(),
                  "brio TimPad: this device or its package has no such pad (port absent, pin "
                  "unbonded, or a pin number past 15)");

    using pin = Pin<sel.port, sel.pin>;
    static constexpr PinSel selection = sel;

    static void claim(PinSpeed speed = PinSpeed::low, bool open_drain = false) {
        pin::function(sel.function, {.open_drain = open_drain, .speed = speed});
    }
    static void claim_input(PinPull pull = PinPull::none) { pin::function(sel.function, {.pull = pull}); }
    static void release() { pin::release(); }
};

// =============================================================================
// The resource
// =============================================================================

/**
 * Tim<n>: one TIMx block.
 *
 *   using Pwm = brio::Tim<3>;
 *   Pwm::init();                                   // clock on, reset
 *   // 250 MHz / 250 = 1 MHz counts, 1000 a period: 1 kHz, half duty on CH1
 *   if (Pwm::configure({.prescaler = 249, .period = 999}) &&
 *       Pwm::output_channel(0, {.mode = brio::TimOutputMode::pwm1, .compare = 500})) {
 *       Pwm::enable(true);
 *   }
 *
 * Channels are numbered from 0 in every verb (channel 0 is the chapter's
 * CH1; on TIM1/TIM8 channels 4 and 5 are CH5 and CH6, output only). Every
 * verb that names a feature or channel this instance has not got returns
 * false and writes nothing (fact 1).
 */
template <uint8_t n>
class Tim {
public:
    Tim() = delete;

    static_assert(tim_known,
                  "brio Tim: the timer chapters of this part's reference manual were not read "
                  "(the H503's RM0492, the H5Ex/H5Fx's) - what each instance is comes from "
                  "RM0481, which covers the H523/533, H543/553, H562 and H563/573");
    static_assert(tim_present(n),
                  "brio Tim: this device has no such timer (the device header declares no "
                  "TIMn_BASE; the H56x/H57x have TIM1..8 and 12..17, the H523..H553 classes "
                  "TIM1..8, 12 and 15)");

    static constexpr uint8_t instance = n;

    // ---- what this instance IS (stm32h5/device_tables.hpp) ------------------
    static constexpr uint8_t counter_bits = tim_counter_bits(n);
    static constexpr uint32_t max_period = tim_max_period(n);
    /// The largest period and compare with dithering on (43.3.13's notes:
    /// 0xFFFEF on a 16-bit counter, 0xFFFFFFEF on TIM2/5).
    static constexpr uint32_t max_dithered = counter_bits == 32u ? 0xFFFFFFEFu : 0xFFFEFu;
    static constexpr uint8_t channels = tim_channels(n);
    static constexpr uint8_t capture_channels = tim_capture_channels(n);
    static constexpr uint8_t complementary_channels = tim_complementary_channels(n);
    static constexpr bool has_slave_mode = tim_has_slave_mode(n);
    static constexpr bool has_master_mode = tim_has_master_mode(n);
    static constexpr bool has_trgo2 = tim_has_trgo2(n);
    static constexpr bool has_break = tim_has_break(n);
    static constexpr bool has_break2 = tim_has_break2(n);
    /// The comparator (and PLAY) sources of the break inputs, tim_brk_cmp1..:
    /// three on TIM1/TIM8 (table 458: comp1, comp2, play_out1), two on
    /// TIM15 (table 515), on the H543/H553 only (the reserve's count).
    static constexpr uint8_t break_comparator_inputs =
        (n == 15u && tim_break_comparator_inputs > 2u) ? uint8_t{2u} : tim_break_comparator_inputs;
    static constexpr bool has_dtr2 = tim_has_dtr2(n);
    static constexpr uint8_t repetition_bits = tim_repetition_bits(n);
    static constexpr bool has_repetition = repetition_bits != 0u;
    static constexpr bool has_direction = tim_has_direction(n);
    static constexpr bool has_center_aligned = tim_has_direction(n);
    static constexpr bool has_encoder = tim_has_encoder(n);
    static constexpr bool has_external_trigger = tim_has_external_trigger(n);
    static constexpr bool has_tisel = tim_has_tisel(n);
    static constexpr bool has_dma = tim_has_dma(n);
    static constexpr bool has_dma_burst = tim_has_dma_burst(n);
    static constexpr bool has_split_vectors = tim_is_advanced(n);

    /// The timer's vector (the update vector on TIM1/8), and each of the
    /// four on TIM1/8 - one and the same line on every other timer.
    static constexpr IRQn_Type irq() { return tim_irq(n); }
    static constexpr IRQn_Type irq(TimVector v) { return tim_vector_irq(n, v); }

    static TIM_TypeDef& regs() { return *reinterpret_cast<TIM_TypeDef*>(tim_base(n)); }

    // ---- the bus clock, the reset and the rate --------------------------------

    static void bus_clock(bool on) {
        constexpr TimBusClock bc = tim_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_clock(bc.enable_mask, on);
        } else {
            Rcc::apb1l_clock(bc.enable_mask, on);
        }
    }
    static bool bus_clock() {
        constexpr TimBusClock bc = tim_bus_clock(n);
        if constexpr (bc.apb2) {
            return Rcc::apb2_clock(bc.enable_mask);
        } else {
            return Rcc::apb1l_clock(bc.enable_mask);
        }
    }
    /// The block's reset pulse: every register back to the register map's
    /// value.
    static void reset() {
        constexpr TimBusClock bc = tim_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_reset(bc.reset_mask);
        } else {
            Rcc::apb1l_reset(bc.reset_mask);
        }
    }
    /// Clock on, then reset: the first call on an instance, from setup.
    static void init() {
        bus_clock(true);
        reset();
    }
    /// Counter stopped, interrupts and DMA requests disarmed, outputs off,
    /// the clock closed - no reset pulse, init() starts from one
    /// (docs/design/dma.md, the release contract). Pads not touched. The
    /// outputs go off through CCER and, with a break unit, BDTR.MOE, which
    /// no LOCK level protects (43.6.20).
    static void release() {
        enable(false);
        TIM_TypeDef& t = regs();
        t.DIER = 0u;
        t.CCER = 0u;
        if constexpr (has_break) {
            t.BDTR = t.BDTR & ~TIM_BDTR_MOE;
        }
        bus_clock(false);
    }

    /// The counting rate under a static clock (fact 5).
    template <typename Clock>
    static constexpr uint32_t clock_hz(Clock c) { return tim_clock_hz(c); }
    /// Does fact 5 still hold - every bus prescaler at 1, TIMPRE clear?
    static bool clock_ok() {
        return Rcc::prescalers_are_undivided() && (RCC->CFGR1 & RCC_CFGR1_TIMPRE) == 0u;
    }

    // ---- the time base (43.6.1, 43.6.13 .. 43.6.15) ----------------------------

    static constexpr bool config_valid(const TimConfig& c) {
        const uint32_t top = c.dithering ? max_dithered : max_period;
        if (c.period == 0u || c.period > top) return false;
        if (c.direction != TimDirection::up && !has_direction) return false;
        if (c.alignment != TimAlignment::edge && !has_center_aligned) return false;
        if (static_cast<uint8_t>(c.clock_division) > 2u) return false;
        if (repetition_bits == 0u && c.repetition != 0u) return false;
        if (repetition_bits == 8u && c.repetition > 0xFFu) return false;
        return true;
    }

    /**
     * Write the time base and leave the counter stopped; false, nothing
     * written, when config_valid() refuses. The counter is stopped first
     * (DITHEN and the switch to centre-aligned counting are writable only
     * with CEN clear, 43.6.1), PSC, ARR and RCR written, CR1 assembled in
     * one store, CNT zeroed, then EGR.UG loads the shadows and its UIF is
     * cleared (fact 3).
     */
    static bool configure(const TimConfig& c) {
        if (!config_valid(c)) {
            return false;
        }
        TIM_TypeDef& t = regs();
        t.CR1 &= ~TIM_CR1_CEN;
        t.PSC = c.prescaler;
        t.ARR = c.period;
        if constexpr (has_repetition) {
            t.RCR = c.repetition;
        }
        uint32_t cr1 = 0;
        if constexpr (has_direction) {
            if (c.direction == TimDirection::down) cr1 |= TIM_CR1_DIR;
            cr1 |= (static_cast<uint32_t>(c.alignment) << TIM_CR1_CMS_Pos) & TIM_CR1_CMS_Msk;
        }
        cr1 |= (static_cast<uint32_t>(c.clock_division) << TIM_CR1_CKD_Pos) & TIM_CR1_CKD_Msk;
        if (c.auto_reload_preload) cr1 |= TIM_CR1_ARPE;
        if (c.one_pulse) cr1 |= TIM_CR1_OPM;
        if (c.update_disable) cr1 |= TIM_CR1_UDIS;
        if (c.update_on_overflow_only) cr1 |= TIM_CR1_URS;
        if (c.uif_remap) cr1 |= TIM_CR1_UIFREMAP;
        if (c.dithering) cr1 |= TIM_CR1_DITHEN;
        t.CR1 = cr1;
        t.CNT = 0;
        t.EGR = TIM_EGR_UG;
        clear_flags(TIM_SR_UIF);
        return true;
    }

    /// CR1.CEN. Starting a timer is one bit.
    static void enable(bool on) {
        TIM_TypeDef& t = regs();
        t.CR1 = on ? (t.CR1 | TIM_CR1_CEN) : (t.CR1 & ~TIM_CR1_CEN);
    }
    static bool enabled() { return (regs().CR1 & TIM_CR1_CEN) != 0u; }
    static bool dithering() { return (regs().CR1 & TIM_CR1_DITHEN) != 0u; }

    /// The counter, masked so a UIFREMAP copy in bit 31 never reads as count.
    static uint32_t count() {
        const uint32_t v = regs().CNT;
        return counter_bits == 32u ? v : (v & 0xFFFFu);
    }
    static void set_count(uint32_t v) { regs().CNT = v & max_period; }
    /// CNT bit 31 with UIFREMAP set: the update flag in the same access as
    /// the count, a 16-bit counter read without a race against its wrap.
    static bool count_update_flag() { return counter_bits == 16u && (regs().CNT & 0x80000000UL) != 0u; }

    /// CR1.DIR as the silicon keeps it - read only in centre-aligned and
    /// encoder modes, where it says which way the counter last moved.
    static TimDirection direction() {
        return (regs().CR1 & TIM_CR1_DIR) != 0u ? TimDirection::down : TimDirection::up;
    }

    static uint16_t prescaler() { return static_cast<uint16_t>(regs().PSC); }
    /// PSC takes effect at the next update event.
    static void set_prescaler(uint16_t p) { regs().PSC = p; }

    static uint32_t period() { return regs().ARR; }
    /// ARR: at once with ARPE clear, at the next update with it set. In
    /// sixteenths with dithering on. Refuses zero and a value past the
    /// width.
    static bool set_period(uint32_t v) {
        const uint32_t top = dithering() ? max_dithered : max_period;
        if (v == 0u || v > top) {
            return false;
        }
        regs().ARR = v;
        return true;
    }

    static uint16_t repetition() { return has_repetition ? static_cast<uint16_t>(regs().RCR) : uint16_t{0}; }
    static bool set_repetition(uint16_t v) {
        if constexpr (!has_repetition) {
            (void)v;
            return false;
        } else {
            if (repetition_bits == 8u && v > 0xFFu) {
                return false;
            }
            regs().RCR = v;
            return true;
        }
    }

    /// EGR: an event by software (43.6.6).
    static void update() { regs().EGR = TIM_EGR_UG; }
    static bool capture_compare_event(uint8_t ch) {
        if (ch >= capture_channels) {
            return false;
        }
        regs().EGR = TIM_EGR_CC1G << ch;
        return true;
    }
    static bool trigger_event() {
        if constexpr (!has_slave_mode) {
            return false;
        } else {
            regs().EGR = TIM_EGR_TG;
            return true;
        }
    }
    /// EGR.COMG: a commutation event, for the preloaded control bits.
    static bool commutation_event() {
        if constexpr (!has_break) {
            return false;
        } else {
            regs().EGR = TIM_EGR_COMG;
            return true;
        }
    }
    /// EGR.BG / B2G: a break by software. It clears MOE as a pad would; on
    /// a bidirectional break input it is NOT reflected on the pad (ES0565
    /// 2.10.1).
    static bool break_event(bool second = false) {
        if constexpr (!has_break) {
            (void)second;
            return false;
        } else {
            if (second && !has_break2) {
                return false;
            }
            regs().EGR = second ? TIM_EGR_B2G : TIM_EGR_BG;
            return true;
        }
    }

    // ---- flags (43.6.5) -----------------------------------------------------
    //
    // rc_w0, fact 2: `SR = ~mask` clears exactly the named flags.

    static constexpr uint32_t update_flag = TIM_SR_UIF;
    static constexpr uint32_t trigger_flag = TIM_SR_TIF;
    static constexpr uint32_t commutation_flag = TIM_SR_COMIF;
    static constexpr uint32_t break_flag = TIM_SR_BIF;
    static constexpr uint32_t break2_flag = TIM_SR_B2IF;
    static constexpr uint32_t system_break_flag = TIM_SR_SBIF;
    static constexpr uint32_t index_flag = TIM_SR_IDXF;
    static constexpr uint32_t direction_flag = TIM_SR_DIRF;
    static constexpr uint32_t index_error_flag = TIM_SR_IERRF;
    static constexpr uint32_t transition_error_flag = TIM_SR_TERRF;
    /// CCyIF; channels 4 and 5 (CH5, CH6) are CC5IF and CC6IF at bits 16, 17.
    static constexpr uint32_t compare_flag(uint8_t ch) {
        return ch < 4u ? (TIM_SR_CC1IF << ch) : (TIM_SR_CC5IF << (ch - 4u));
    }
    /// CCyOF: a capture arrived while the previous one was unread - the
    /// NEW value is lost.
    static constexpr uint32_t overcapture_flag(uint8_t ch) { return TIM_SR_CC1OF << ch; }

    static uint32_t flags() { return regs().SR; }
    static bool flag(uint32_t mask) { return (regs().SR & mask) != 0u; }
    static void clear_flags(uint32_t mask) { regs().SR = ~mask; }

    // ---- interrupts and DMA requests (43.6.4) -------------------------------
    //
    // DIER's interrupt enables sit at the bit positions of the SR flags
    // they gate - bits 0..7 and 20..23 - which lets isr() AND them;
    // B2IF and SBIF have no enable of their own and ride on BIE.
    static_assert(TIM_DIER_UIE == TIM_SR_UIF && TIM_DIER_CC1IE == TIM_SR_CC1IF &&
                      TIM_DIER_CC4IE == TIM_SR_CC4IF && TIM_DIER_COMIE == TIM_SR_COMIF &&
                      TIM_DIER_TIE == TIM_SR_TIF && TIM_DIER_BIE == TIM_SR_BIF &&
                      TIM_DIER_IDXIE == TIM_SR_IDXF && TIM_DIER_DIRIE == TIM_SR_DIRF &&
                      TIM_DIER_IERRIE == TIM_SR_IERRF && TIM_DIER_TERRIE == TIM_SR_TERRF,
                  "TIMx_DIER's interrupt enables and TIMx_SR's flags must share their bit "
                  "positions (RM0481 43.6.4, 43.6.5) - isr() ANDs them");

    static constexpr uint32_t update_interrupt = TIM_DIER_UIE;
    static constexpr uint32_t trigger_interrupt = TIM_DIER_TIE;
    static constexpr uint32_t commutation_interrupt = TIM_DIER_COMIE;
    static constexpr uint32_t break_interrupt = TIM_DIER_BIE;
    static constexpr uint32_t index_interrupt = TIM_DIER_IDXIE;
    static constexpr uint32_t direction_interrupt = TIM_DIER_DIRIE;
    static constexpr uint32_t index_error_interrupt = TIM_DIER_IERRIE;
    static constexpr uint32_t transition_error_interrupt = TIM_DIER_TERRIE;
    static constexpr uint32_t compare_interrupt(uint8_t ch) { return TIM_DIER_CC1IE << ch; }
    static constexpr uint32_t update_dma = TIM_DIER_UDE;
    static constexpr uint32_t trigger_dma = TIM_DIER_TDE;
    static constexpr uint32_t commutation_dma = TIM_DIER_COMDE;
    static constexpr uint32_t compare_dma(uint8_t ch) { return TIM_DIER_CC1DE << ch; }

    /// Every flag an interrupt can serve.
    static constexpr uint32_t interrupt_flags = 0x00F0'01FFu | TIM_SR_SBIF;

    /// The flags a vector answers for: on TIM1/8 table 470's split - update;
    /// capture/compare 1..4; trigger, commutation, index and direction;
    /// break, break 2, system break, index error and transition error -
    /// and everything on every other timer's one vector.
    static constexpr uint32_t vector_flags(IRQn_Type v) {
        if constexpr (!has_split_vectors) {
            return v == tim_irq(n) ? interrupt_flags : 0u;
        } else {
            if (v == tim_vector_irq(n, TimVector::up)) return TIM_SR_UIF;
            if (v == tim_vector_irq(n, TimVector::cc)) {
                return TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC3IF | TIM_SR_CC4IF;
            }
            if (v == tim_vector_irq(n, TimVector::trg_com)) {
                return TIM_SR_TIF | TIM_SR_COMIF | TIM_SR_IDXF | TIM_SR_DIRF;
            }
            if (v == tim_vector_irq(n, TimVector::brk)) {
                return TIM_SR_BIF | TIM_SR_B2IF | TIM_SR_SBIF | TIM_SR_IERRF | TIM_SR_TERRF;
            }
            return 0u;
        }
    }

    /// DIER: enable or disable the interrupts and DMA requests in `mask`.
    /// A read-modify-write: one context at a time per instance.
    static void interrupts(uint32_t mask, bool on) {
        TIM_TypeDef& t = regs();
        t.DIER = on ? (t.DIER | mask) : (t.DIER & ~mask);
    }
    static uint32_t interrupts() { return regs().DIER; }

    /**
     * The body of this timer's vector, from the handler the program binds;
     * `mask` is vector_flags() of that vector on TIM1/8 and every flag
     * elsewhere. Loads DIER and SR, stores SR once (rc_w0, so only the
     * flags returned are cleared); returns the flags both set and enabled.
     * A flag whose interrupt is off stays for a poller.
     */
    [[gnu::always_inline]] static uint32_t isr(uint32_t mask = interrupt_flags) {
        TIM_TypeDef& t = regs();
        const uint32_t dier = t.DIER;
        uint32_t enabled_flags = dier & 0x00F0'00FFu;
        if ((dier & TIM_DIER_BIE) != 0u) {
            enabled_flags |= TIM_SR_B2IF | TIM_SR_SBIF;
        }
        const uint32_t hit = t.SR & enabled_flags & mask;
        if (hit != 0u) {
            t.SR = ~hit;
        }
        return hit;
    }

    // ---- the DMA burst engine (43.6.29, 43.6.30) ------------------------------
    //
    // One request, several registers: each request walks `length`
    // registers from `base` through the one address TIMx_DMAR. The
    // channel that serves it is the GPDMA's (a later chapter of this
    // stratum); these verbs only point the timer's half.

    static bool dma_burst(TimBurstBase base, uint8_t length, TimBurstSource source) {
        if (!has_dma_burst || length < 1u || length > 26u) {
            return false;
        }
        const uint8_t dba = static_cast<uint8_t>(base);
        const uint8_t src = static_cast<uint8_t>(source);
        if (dba > 25u || src < 1u || src > 7u) {
            return false;
        }
        regs().DCR = (static_cast<uint32_t>(dba) << TIM_DCR_DBA_Pos) |
                     (static_cast<uint32_t>(length - 1u) << TIM_DCR_DBL_Pos) |
                     (static_cast<uint32_t>(src) << TIM_DCR_DBSS_Pos);
        return true;
    }
    static void dma_burst_off() {
        if constexpr (has_dma_burst) {
            regs().DCR = 0u;
        }
    }
    static volatile void* dmar_address() {
        return has_dma_burst ? static_cast<volatile void*>(&regs().DMAR) : nullptr;
    }
    /// Where a DMA channel writes a duty into or reads a capture from.
    static volatile void* ccr_address(uint8_t ch) { return ch < channels ? &ccr_ref(ch) : nullptr; }

    // ---- capture/compare channels (43.6.7 .. 43.6.11, 43.6.21 .. 43.6.23) -----

    /// CCRy. Reading a capture channel's register clears its CCyIF
    /// (43.6.5): this verb is the acknowledgement as well as the reading.
    static uint32_t compare(uint8_t ch) {
        if (ch >= channels) {
            return 0;
        }
        const uint32_t v = ccr_ref(ch);
        if (ch == 4u) {
            return v & 0x000F'FFFFu;   // CCR5's GC5C bits are not the value
        }
        return counter_bits == 32u ? v : (v & 0x000F'FFFFu);
    }
    /// CCRy: one store (taken at once, or at the next update when the
    /// channel is preloaded). In sixteenths with dithering on. False for a
    /// channel this timer has not, or a value past the width.
    static bool set_compare(uint8_t ch, uint32_t v) {
        const uint32_t top = dithering() ? max_dithered : max_period;
        if (ch >= channels || v > top) {
            return false;
        }
        set_ccr(ch, v);
        return true;
    }

    /// Configure channel `ch` as an output: the channel disabled, then
    /// CCMR, CCR, CR2's idle levels and CCER in that order, so the enable
    /// is the last store.
    static bool output_channel(uint8_t ch, const TimChannelConfig& c) {
        if (ch >= channels) return false;
        if (c.compare > (dithering() ? max_dithered : max_period)) return false;
        if (!output_mode_valid(ch, c.mode)) return false;
        if (c.complementary_enable && ch >= complementary_channels) return false;
        if constexpr (!tim_ocref_clr_in_combined_modes) {
            // ES0621 2.9.2 (device_tables.hpp's tim_ocref_clr_in_combined_modes).
            if (c.clear_on_ocref_clr &&
                (c.mode == TimOutputMode::combined_pwm1 || c.mode == TimOutputMode::asymmetric_pwm1 ||
                 c.mode == TimOutputMode::asymmetric_pwm2)) {
                return false;
            }
        }
        TIM_TypeDef& t = regs();
        // CCyS is writable only with CCyE clear (43.6.7's note): a channel
        // that was an input - an encoder's, a capture's - stays one if its
        // mode is written enabled.
        write_ccer(ch, false, false, false, false);
        const uint8_t shift = static_cast<uint8_t>(8u * (ch & 1u));
        const uint32_t mode = static_cast<uint32_t>(c.mode);
        uint32_t v = 0;
        v |= (mode & 0x7u) << (shift + 4u);
        v |= ((mode >> 3u) & 0x1u) << (16u + shift);
        if (c.fast) v |= 1u << (shift + 2u);
        if (c.preload) v |= 1u << (shift + 3u);
        if (c.clear_on_ocref_clr) v |= 1u << (shift + 7u);
        write_ccmr(ch, v);
        set_ccr(ch, c.compare);
        if constexpr (has_break) {
            // OISy/OISyN in CR2, frozen by LOCK level 1 and up (43.6.2).
            const uint32_t ois_shift = 8u + 2u * ch;
            uint32_t cr2 = t.CR2 & ~(0x3u << ois_shift);
            if (c.idle_high) cr2 |= 1u << ois_shift;
            if (c.complementary_idle_high && ch < complementary_channels) cr2 |= 2u << ois_shift;
            t.CR2 = cr2;
        }
        write_ccer(ch, c.enable, c.active_low, c.complementary_enable && ch < complementary_channels,
                   c.complementary_active_low && ch < complementary_channels);
        return true;
    }

    /// CCMRx.OCyM alone, for a channel already an output - the forced
    /// levels put OCyREF under the CPU, through the timer's own output
    /// stage. Frozen by LOCK level 3 (43.6.20).
    static bool output_mode(uint8_t ch, TimOutputMode m) {
        if (ch >= channels || !output_mode_valid(ch, m)) {
            return false;
        }
        const uint8_t shift = static_cast<uint8_t>(8u * (ch & 1u));
        const uint32_t mode = static_cast<uint32_t>(m);
        volatile uint32_t& r = ccmr(ch);
        if constexpr (!tim_ocref_clr_in_combined_modes) {
            // ES0621 2.9.2, as output_channel(): not one of the three modes
            // while the channel's OCyCE is set.
            if ((m == TimOutputMode::combined_pwm1 || m == TimOutputMode::asymmetric_pwm1 ||
                 m == TimOutputMode::asymmetric_pwm2) &&
                (r & (1u << (shift + 7u))) != 0u) {
                return false;
            }
        }
        const uint32_t clear = (0x7u << (shift + 4u)) | (1u << (16u + shift));
        r = (r & ~clear) | ((mode & 0x7u) << (shift + 4u)) | (((mode >> 3u) & 0x1u) << (16u + shift));
        return true;
    }
    static TimOutputMode output_mode(uint8_t ch) {
        if (ch >= channels) {
            return TimOutputMode::frozen;
        }
        const uint32_t v = ccmr(ch);
        const uint8_t shift = static_cast<uint8_t>(8u * (ch & 1u));
        return static_cast<TimOutputMode>(((v >> (shift + 4u)) & 0x7u) | (((v >> (16u + shift)) & 0x1u) << 3u));
    }

    /// Configure channel `ch` as an input. The channel is disabled first:
    /// CCyS is writable only with CCyE clear (43.6.7's note).
    static bool capture_channel(uint8_t ch, const TimCaptureConfig& c) {
        if (ch >= capture_channels || c.select == TimChannelSelect::output || c.filter > 15u) {
            return false;
        }
        if (c.select == TimChannelSelect::trc && !has_slave_mode) {
            return false;   // TRC is the slave controller's signal
        }
        write_ccer(ch, false, false, false, false);
        const uint8_t shift = static_cast<uint8_t>(8u * (ch & 1u));
        uint32_t v = static_cast<uint32_t>(c.select) << shift;
        v |= static_cast<uint32_t>(c.prescaler) << (shift + 2u);
        v |= static_cast<uint32_t>(c.filter) << (shift + 4u);
        write_ccmr(ch, v);
        const uint8_t pol = static_cast<uint8_t>(c.polarity);
        write_ccer(ch, c.enable, (pol & 1u) != 0u, false, (pol & 2u) != 0u);
        return true;
    }

    /// CCER.CCyE / CCyNE alone, for a channel already configured.
    static bool channel_enable(uint8_t ch, bool on) {
        if (ch >= channels) return false;
        TIM_TypeDef& t = regs();
        const uint32_t bit = TIM_CCER_CC1E << (4u * ch);
        t.CCER = on ? (t.CCER | bit) : (t.CCER & ~bit);
        return true;
    }
    static bool channel_enabled(uint8_t ch) {
        return ch < channels && (regs().CCER & (TIM_CCER_CC1E << (4u * ch))) != 0u;
    }
    static bool complementary_enable(uint8_t ch, bool on) {
        if (ch >= complementary_channels) return false;
        TIM_TypeDef& t = regs();
        const uint32_t bit = TIM_CCER_CC1NE << (4u * ch);
        t.CCER = on ? (t.CCER | bit) : (t.CCER & ~bit);
        return true;
    }

    /// CCR5.GC5C1..3: channel 5's reference ANDed into channels 1..3's
    /// (43.3.16, combined three-phase PWM). TIM1/8 only; bit k of `mask`
    /// is channel k.
    static bool group_with_channel5(uint8_t mask) {
        if constexpr (!tim_is_advanced(n)) {
            (void)mask;
            return false;
        } else {
            if (mask > 7u) return false;
            TIM_TypeDef& t = regs();
            t.CCR5 = (t.CCR5 & 0x000F'FFFFu) | (static_cast<uint32_t>(mask) << TIM_CCR5_GC5C1_Pos);
            return true;
        }
    }

    // ---- the slave controller and the master outputs (43.6.2, 43.6.3) ---------

    /// SMCR's SMS, TS, MSM and the SMS preload in one store. False, nothing
    /// written: no slave controller; an encoder mode on a timer without
    /// the encoder; ETR on a timer without one; an ITR with nothing behind
    /// it on this part; ITR12 on TIM2/5 (the USB SOF, ES0565 2.10.2); gated
    /// on TI1F_ED (43.6.3's note).
    static bool slave(const TimSlaveConfig& c) {
        if constexpr (!has_slave_mode) {
            (void)c;
            return false;
        } else {
            const uint8_t sms = static_cast<uint8_t>(c.mode);
            const uint8_t ts = static_cast<uint8_t>(c.trigger);
            if (sms > 15u || ts > 19u) return false;
            if (tim_slave_mode_is_encoder(c.mode) && !has_encoder) return false;
            if (c.trigger == TimTrigger::etr && !has_external_trigger) return false;
            const uint8_t itr = tim_itr_index(c.trigger);
            if (itr != 0xFFu && c.mode != TimSlaveMode::disabled && !tim_slave_mode_is_encoder(c.mode)) {
                const uint8_t src = tim_internal_trigger(n, itr);
                if (src == 0u || src == tim_usb_sof_source) return false;
            }
            if ((c.mode == TimSlaveMode::gated || c.mode == TimSlaveMode::combined_gated_reset) &&
                c.trigger == TimTrigger::ti1_edge) {
                return false;
            }
            if (c.preload_on_index && !has_encoder) return false;
            TIM_TypeDef& t = regs();
            uint32_t v = t.SMCR & ~(TIM_SMCR_SMS_Msk | TIM_SMCR_TS_Msk | TIM_SMCR_MSM | TIM_SMCR_SMSPE |
                                    TIM_SMCR_SMSPS);
            v |= (static_cast<uint32_t>(sms) & 0x7u) | ((static_cast<uint32_t>(sms) >> 3u) << 16u);
            v |= ((static_cast<uint32_t>(ts) & 0x7u) << 4u) | ((static_cast<uint32_t>(ts) >> 3u) << 20u);
            if (c.master_slave) v |= TIM_SMCR_MSM;
            if (c.mode_preload) v |= TIM_SMCR_SMSPE;
            if (c.preload_on_index) v |= TIM_SMCR_SMSPS;
            t.SMCR = v;
            return true;
        }
    }
    static TimSlaveMode slave_mode() {
        if constexpr (!has_slave_mode) {
            return TimSlaveMode::disabled;
        } else {
            const uint32_t v = regs().SMCR;
            return static_cast<TimSlaveMode>((v & 0x7u) | (((v >> 16u) & 0x1u) << 3u));
        }
    }
    static TimTrigger slave_trigger() {
        if constexpr (!has_slave_mode) {
            return TimTrigger::itr0;
        } else {
            const uint32_t v = regs().SMCR;
            return static_cast<TimTrigger>(((v >> 4u) & 0x7u) | (((v >> 20u) & 0x3u) << 3u));
        }
    }

    /// CR2.MMS - what goes out on TRGO. 43.6.2's note: the slave's clock
    /// is enabled before the master sends, and not changed while it does.
    static bool master(TimMasterMode m) {
        if constexpr (!has_master_mode) {
            (void)m;
            return false;
        } else {
            const uint8_t code = static_cast<uint8_t>(m);
            if (code > 8u) return false;
            if (code >= 3u && channels == 0u) return false;   // a basic timer: reset, enable, update
            if (code >= 4u && code <= 7u && code - 4u >= channels) return false;
            if (code == 8u && !has_encoder) return false;
            TIM_TypeDef& t = regs();
            const uint32_t field = ((static_cast<uint32_t>(code) & 0x7u) << TIM_CR2_MMS_Pos) |
                                   ((static_cast<uint32_t>(code) >> 3u) << 25u);
            t.CR2 = (t.CR2 & ~(TIM_CR2_MMS_Msk | (1u << 25u))) | field;
            return true;
        }
    }
    static TimMasterMode master() {
        const uint32_t v = regs().CR2;
        return static_cast<TimMasterMode>(((v & TIM_CR2_MMS_Msk) >> TIM_CR2_MMS_Pos) | (((v >> 25u) & 1u) << 3u));
    }
    /// CR2.MMS2 - TRGO2, TIM1/8's ADC trigger.
    static bool master2(TimMasterMode2 m) {
        if constexpr (!has_trgo2) {
            (void)m;
            return false;
        } else {
            TIM_TypeDef& t = regs();
            t.CR2 = (t.CR2 & ~TIM_CR2_MMS2_Msk) | (static_cast<uint32_t>(m) << TIM_CR2_MMS2_Pos);
            return true;
        }
    }

    // ---- the encoder's index and the pulse generator (43.6.25) -----------------

    /// TIMx_ECR's index half: the index input is ETR (ETRF), and an index
    /// event resets the counter in the direction, at the encoder state and
    /// under the blanking given. The index flag (IDXF) and, for an index
    /// that comes where it should not, IERRF follow (43.3.25).
    static bool index(const TimIndexConfig& c) {
        if constexpr (!has_encoder) {
            (void)c;
            return false;
        } else {
            if (c.position > 3u || static_cast<uint8_t>(c.direction) > 2u || static_cast<uint8_t>(c.blank) > 2u) {
                return false;
            }
            TIM_TypeDef& t = regs();
            uint32_t v = t.ECR & (TIM_ECR_PW_Msk | TIM_ECR_PWPRSC_Msk);
            if (c.enable) v |= TIM_ECR_IE;
            v |= static_cast<uint32_t>(c.direction) << TIM_ECR_IDIR_Pos;
            v |= static_cast<uint32_t>(c.blank) << TIM_ECR_IBLK_Pos;
            if (c.first_only) v |= TIM_ECR_FIDX;
            v |= static_cast<uint32_t>(c.position) << TIM_ECR_IPOS_Pos;
            t.ECR = v;
            return true;
        }
    }
    /// TIMx_ECR's pulse half: the width of the pulse_on_compare output,
    /// `width` periods of 2^prescaler timer clocks.
    static bool pulse_generator(uint8_t prescaler, uint8_t width) {
        if constexpr (!has_encoder) {
            (void)prescaler;
            (void)width;
            return false;
        } else {
            if (prescaler > 7u) return false;
            TIM_TypeDef& t = regs();
            t.ECR = (t.ECR & ~(TIM_ECR_PW_Msk | TIM_ECR_PWPRSC_Msk)) |
                    (static_cast<uint32_t>(width) << TIM_ECR_PW_Pos) |
                    (static_cast<uint32_t>(prescaler) << TIM_ECR_PWPRSC_Pos);
            return true;
        }
    }

    // ---- break and dead time (43.6.20, 43.6.24, 43.6.27, 43.6.28) --------------

    /// DTR2 then BDTR, each in one store. False, nothing written: no break
    /// unit; break 2 on a timer with one break input; a filter or lock
    /// code past its field; break 2 enabled without OSSR and OSSI (43.6.20:
    /// "The BRKIN2 must only be used with OSSR = OSSI = 1").
    static bool break_dead_time(const TimBreakDeadTime& c) {
        if constexpr (!has_break) {
            (void)c;
            return false;
        } else {
            if (c.break_filter > 15u || c.break2_filter > 15u || c.lock > 3u) return false;
            if (!has_break2 && (c.break2_enable || c.break2_bidirectional || c.break2_filter != 0u ||
                                c.break2_active_high)) {
                return false;
            }
            if (c.break2_enable && !(c.off_state_run && c.off_state_idle)) return false;
            TIM_TypeDef& t = regs();
            uint32_t d2 = c.dead_time_falling;
            if (c.asymmetric) d2 |= TIM_DTR2_DTAE;
            if (c.dead_time_preload) d2 |= TIM_DTR2_DTPE;
            t.DTR2 = d2;
            uint32_t v = c.dead_time;
            v |= (static_cast<uint32_t>(c.lock) << TIM_BDTR_LOCK_Pos) & TIM_BDTR_LOCK_Msk;
            if (c.off_state_idle) v |= TIM_BDTR_OSSI;
            if (c.off_state_run) v |= TIM_BDTR_OSSR;
            if (c.break_enable) v |= TIM_BDTR_BKE;
            if (c.break_active_high) v |= TIM_BDTR_BKP;
            if (c.automatic_output_enable) v |= TIM_BDTR_AOE;
            if (c.main_output_enable) v |= TIM_BDTR_MOE;
            if (c.break_bidirectional) v |= TIM_BDTR_BKBID;
            v |= static_cast<uint32_t>(c.break_filter) << TIM_BDTR_BKF_Pos;
            if constexpr (has_break2) {
                if (c.break2_enable) v |= TIM_BDTR_BK2E;
                if (c.break2_active_high) v |= TIM_BDTR_BK2P;
                if (c.break2_bidirectional) v |= TIM_BDTR_BK2BID;
                v |= static_cast<uint32_t>(c.break2_filter) << TIM_BDTR_BK2F_Pos;
            }
            t.BDTR = v;
            return true;
        }
    }

    /// AF1 (break) or AF2 (break 2): the BKIN pad's enable and polarity and
    /// the comparator inputs - refused on a part whose table 458 has none
    /// (every class but the H543/H553) and past TIM15's two (table 515).
    /// Frozen by LOCK level 1.
    static bool break_inputs(const TimBreakInputs& c, bool second = false) {
        if constexpr (!has_break) {
            (void)c;
            (void)second;
            return false;
        } else {
            if (second && !has_break2) return false;
            const uint8_t allowed = static_cast<uint8_t>((1u << break_comparator_inputs) - 1u);
            if ((c.comparators & ~allowed) != 0u || (c.comparators_inverted & ~allowed & 0x0Fu) != 0u) return false;
            volatile uint32_t& r = second ? regs().AF2 : regs().AF1;
            uint32_t v = r & ~0x3FFFu;   // bits 13:0: BKINE, BKCMPxE, BKINP, BKCMPxP
            if (c.pad) v |= 1u;
            v |= static_cast<uint32_t>(c.comparators) << 1u;
            if (c.pad_inverted) v |= 1u << 9u;
            v |= static_cast<uint32_t>(c.comparators_inverted & 0x0Fu) << 10u;
            r = v;
            return true;
        }
    }

    /// BDTR.BKDSRM / BK2DSRM: release a bidirectional break input's
    /// open-drain hold once the fault has gone; the bit falls by itself
    /// when no break source is active (43.6.20), which disarmed() polls.
    static bool disarm_break(bool second = false) {
        if constexpr (!has_break) {
            (void)second;
            return false;
        } else {
            if (second && !has_break2) return false;
            TIM_TypeDef& t = regs();
            t.BDTR = t.BDTR | (second ? TIM_BDTR_BK2DSRM : TIM_BDTR_BKDSRM);
            return true;
        }
    }
    static bool disarmed(bool second = false) {
        return has_break && (regs().BDTR & (second ? TIM_BDTR_BK2DSRM : TIM_BDTR_BKDSRM)) != 0u;
    }

    /// BDTR.MOE on its own: the master switch of every output of a
    /// break-capable timer; a break clears it in hardware.
    static bool main_output(bool on) {
        if constexpr (!has_break) {
            (void)on;
            return false;
        } else {
            TIM_TypeDef& t = regs();
            t.BDTR = on ? (t.BDTR | TIM_BDTR_MOE) : (t.BDTR & ~TIM_BDTR_MOE);
            return true;
        }
    }
    static bool main_output() { return has_break && (regs().BDTR & TIM_BDTR_MOE) != 0u; }
    static uint8_t lock_level() {
        return has_break ? static_cast<uint8_t>((regs().BDTR & TIM_BDTR_LOCK_Msk) >> TIM_BDTR_LOCK_Pos) : uint8_t{0};
    }
    static uint8_t dead_time_code() { return has_break ? static_cast<uint8_t>(regs().BDTR & TIM_BDTR_DTG_Msk) : uint8_t{0}; }
    static uint8_t dead_time_falling_code() {
        return has_dtr2 ? static_cast<uint8_t>(regs().DTR2 & TIM_DTR2_DTGF_Msk) : uint8_t{0};
    }

    // ---- the external trigger and the OCREF clear (43.6.3, 43.6.27, 43.6.28) ----

    /// ETP, ETPS, ETF, ECE - the half of SMCR slave() leaves alone.
    static bool external_trigger(const TimEtrConfig& c) {
        if constexpr (!has_external_trigger) {
            (void)c;
            return false;
        } else {
            if (!tim_etr_config_valid(c)) return false;
            TIM_TypeDef& t = regs();
            uint32_t v = t.SMCR & ~(TIM_SMCR_ETP | TIM_SMCR_ETPS_Msk | TIM_SMCR_ETF_Msk | TIM_SMCR_ECE);
            if (c.inverted) v |= TIM_SMCR_ETP;
            v |= static_cast<uint32_t>(c.prescaler) << TIM_SMCR_ETPS_Pos;
            v |= static_cast<uint32_t>(c.filter) << TIM_SMCR_ETF_Pos;
            if (c.clock_mode2) v |= TIM_SMCR_ECE;
            t.SMCR = v;
            return true;
        }
    }
    /// AF1.ETRSEL: which source feeds ETR, the raw code of tables 457 and
    /// 481 (code 0 the pad; TimEtrSource names the suite's). Frozen by
    /// LOCK level 1 on the advanced timers.
    static bool external_trigger_select(uint8_t code) {
        if constexpr (!has_external_trigger) {
            (void)code;
            return false;
        } else {
            if (code > 15u) return false;
            TIM_TypeDef& t = regs();
            t.AF1 = (t.AF1 & ~TIM1_AF1_ETRSEL_Msk) | (static_cast<uint32_t>(code) << TIM1_AF1_ETRSEL_Pos);
            return true;
        }
    }
    static uint8_t external_trigger_select() {
        if constexpr (!has_external_trigger) {
            return 0;
        } else {
            return static_cast<uint8_t>((regs().AF1 & TIM1_AF1_ETRSEL_Msk) >> TIM1_AF1_ETRSEL_Pos);
        }
    }
    /// SMCR.OCCS: the OCREF clear input from ETRF (true) or from AF2.OCRSEL's
    /// multiplexer, whose sources (table 461) are comparators the H562 has
    /// not got. A channel listens with TimChannelConfig::clear_on_ocref_clr.
    static bool ocref_clear_from_etr(bool on) {
        if constexpr (!has_external_trigger) {
            (void)on;
            return false;
        } else {
            TIM_TypeDef& t = regs();
            t.SMCR = on ? (t.SMCR | TIM_SMCR_OCCS) : (t.SMCR & ~TIM_SMCR_OCCS);
            return true;
        }
    }

    // ---- the input multiplexer (43.6.26 and its twins) ------------------------

    /// TIMx_TISEL: which source feeds TIy - code 0 the channel's pad, the
    /// rest the chapter's table for that timer and channel (fact 7;
    /// TimInput names the suite's). The raw code: the vocabulary of what a
    /// code means belongs to the signal's owner.
    static bool input_select(uint8_t ch, uint8_t code) {
        if constexpr (!has_tisel) {
            (void)ch;
            (void)code;
            return false;
        } else {
            if (ch >= capture_channels || code > 15u) return false;
            const uint32_t shift = 8u * ch;
            TIM_TypeDef& t = regs();
            t.TISEL = (t.TISEL & ~(0xFu << shift)) | (static_cast<uint32_t>(code) << shift);
            return true;
        }
    }
    static uint8_t input_select(uint8_t ch) {
        if constexpr (!has_tisel) {
            (void)ch;
            return 0;
        } else {
            return ch >= capture_channels ? uint8_t{0} : static_cast<uint8_t>((regs().TISEL >> (8u * ch)) & 0xFu);
        }
    }

    /// CR2.TI1S: TI1 fed by the XOR of the TI1, TI2 and TI3 inputs - the
    /// Hall sensor interface (43.3.29). The timers with a slave
    /// controller and three channels or more.
    static bool input_xor(bool on) {
        if constexpr (!(has_slave_mode && channels >= 3u)) {
            (void)on;
            return false;
        } else {
            TIM_TypeDef& t = regs();
            t.CR2 = on ? (t.CR2 | TIM_CR2_TI1S) : (t.CR2 & ~TIM_CR2_TI1S);
            return true;
        }
    }

    /// CR2.CCPC/CCUS: the complementary channels' control bits preloaded
    /// and taken at a commutation event (COMG, or TRGI's edge with
    /// `on_trigger`) - six-step PWM (43.3.21).
    static bool preload_control(bool on, bool on_trigger = false) {
        if constexpr (!has_break) {
            (void)on;
            (void)on_trigger;
            return false;
        } else {
            TIM_TypeDef& t = regs();
            uint32_t v = t.CR2 & ~(TIM_CR2_CCPC | TIM_CR2_CCUS);
            if (on) v |= TIM_CR2_CCPC;
            if (on_trigger) v |= TIM_CR2_CCUS;
            t.CR2 = v;
            return true;
        }
    }

private:
    static constexpr bool output_mode_valid(uint8_t ch, TimOutputMode m) {
        const uint8_t c = static_cast<uint8_t>(m);
        if (c == 10u || c == 11u) {
            return has_encoder && (ch == 2u || ch == 3u);
        }
        return true;
    }

    static volatile uint32_t& ccr_ref(uint8_t ch) {
        // CCR1..CCR4 are consecutive at 0x34; CCR5 at 0x48 and CCR6 at 0x4C
        // sit past BDTR (43.6.31).
        TIM_TypeDef& t = regs();
        if (ch < 4u) {
            return *(&t.CCR1 + ch);
        }
        return ch == 4u ? t.CCR5 : t.CCR6;
    }
    static void set_ccr(uint8_t ch, uint32_t v) {
        if (ch == 4u) {
            TIM_TypeDef& t = regs();
            t.CCR5 = (t.CCR5 & ~0x000F'FFFFu) | v;   // keep GC5C1..3
        } else {
            ccr_ref(ch) = v;
        }
    }
    static volatile uint32_t& ccmr(uint8_t ch) {
        TIM_TypeDef& t = regs();
        return ch < 2u ? t.CCMR1 : ch < 4u ? t.CCMR2 : t.CCMR3;
    }
    /// One channel's half of CCMRx: its low byte and its OCyM[3] bit.
    static void write_ccmr(uint8_t ch, uint32_t value) {
        const uint32_t mask = 0x000100FFu << (8u * (ch & 1u));
        volatile uint32_t& r = ccmr(ch);
        r = (r & ~mask) | value;
    }
    /// CCER's four bits of one channel - E, P, NE, NP at 4 x ch, which
    /// also places CC5E/CC5P at 16/17 and CC6E/CC6P at 20/21 (43.6.11).
    static void write_ccer(uint8_t ch, bool e, bool p, bool ne, bool np) {
        TIM_TypeDef& t = regs();
        const uint32_t shift = 4u * ch;
        uint32_t v = t.CCER & ~(0xFu << shift);
        if (e) v |= 1u << shift;
        if (p) v |= 2u << shift;
        if (ne) v |= 4u << shift;
        if (np) v |= 8u << shift;
        t.CCER = v;
    }
};

// =============================================================================
// Tasks
// =============================================================================

/**
 * TimPwm<T, ch, top>: one PWM output, a PwmChannel whose `max` is the
 * period. `top` is a template parameter because PwmChannel wants `max` a
 * compile-time constant. The frequency is the timer's (setup's prescaler)
 * and the duty the channel's.
 */
template <class T, uint8_t ch, uint16_t top = 0xFFFF>
struct TimPwm {
    TimPwm() = delete;
    static_assert(ch < T::channels, "brio TimPwm: this timer has no such capture/compare channel");
    static_assert(top > 0, "a PWM period of zero has no duty to set");

    static constexpr uint16_t max = top;

    /// The timer up as an edge-aligned PWM on this channel, MOE raised on
    /// a break-capable timer (without it nothing reaches the pad). From
    /// setup, after Tim<n>::init(); false when the timer refuses.
    static bool setup(uint16_t prescaler = 0, TimOutputMode mode = TimOutputMode::pwm1, bool active_low = false) {
        if (!T::configure({.prescaler = prescaler, .period = top, .auto_reload_preload = true})) {
            return false;
        }
        if (!T::output_channel(ch, {.mode = mode, .compare = 0, .active_low = active_low})) {
            return false;
        }
        if constexpr (T::has_break) {
            (void)T::main_output(true);
        }
        T::enable(true);
        return true;
    }

    /// The duty in counts out of `max`, clipped: one store into a preloaded
    /// compare register, any context, taken at the next update.
    static void duty(uint16_t v) { (void)T::set_compare(ch, v > max ? max : v); }
    static uint16_t duty() { return static_cast<uint16_t>(T::compare(ch)); }
};

/**
 * TimPairPwm<T, ch, top>: a channel and its complement with the dead time
 * the silicon inserts - TIM1/TIM8's channels 1..4, TIM15/16/17's channel
 * 1. The asymmetric form gives the falling edge a dead time of its own
 * (DTR2).
 */
template <class T, uint8_t ch, uint16_t top = 0xFFFF>
struct TimPairPwm {
    TimPairPwm() = delete;
    static_assert(T::has_break,
                  "brio TimPairPwm: this timer has no break/dead-time unit and no complementary "
                  "output (TIM1, TIM8, TIM15, TIM16 and TIM17 have one)");
    static_assert(ch < T::complementary_channels, "brio TimPairPwm: this channel has no complementary output");
    static_assert(top > 0, "a PWM period of zero has no duty to set");

    static constexpr uint16_t max = top;

    /// The pair up, MOE raised. `rising` is the DTG code of both edges, or
    /// of the rising edge alone when `falling` is given (tim_dead_time_code
    /// turns ticks into a code, rounding up). False when the timer refuses.
    static bool setup(uint16_t prescaler = 0, uint8_t rising = 0, std::optional<uint8_t> falling = std::nullopt,
                      TimClockDivision division = TimClockDivision::div1) {
        if (!T::configure({.prescaler = prescaler, .period = top, .clock_division = division,
                           .auto_reload_preload = true})) {
            return false;
        }
        if (!T::output_channel(ch, {.mode = TimOutputMode::pwm1, .compare = 0, .complementary_enable = true})) {
            return false;
        }
        if (!T::break_dead_time({.dead_time = rising,
                                 .asymmetric = falling.has_value(),
                                 .dead_time_falling = falling.value_or(0),
                                 .main_output_enable = true})) {
            return false;
        }
        T::enable(true);
        return true;
    }

    static void duty(uint16_t v) { (void)T::set_compare(ch, v > max ? max : v); }
    static uint16_t duty() { return static_cast<uint16_t>(T::compare(ch)); }
    static uint16_t dead_time_ticks() { return tim_dead_time_ticks(T::dead_time_code()); }
};

/**
 * TimPeriodMeter<T>: the period and the high time of a signal on TI1, the
 * chapter's PWM input mode (43.3.10): channel 1 direct on the rising
 * edge, channel 2 indirect on the falling one, the counter reset at every
 * rising edge. TI1 is the pad, or what input_select() routes to it - on
 * TIM15 another timer's channel-1 pad (fact 7).
 */
template <class T>
struct TimPeriodMeter {
    TimPeriodMeter() = delete;
    static_assert(T::capture_channels >= 2, "brio TimPeriodMeter: PWM input mode watches one input with two channels");
    static_assert(T::has_slave_mode, "brio TimPeriodMeter: the reset on every edge is the slave controller's");

    static bool setup(uint16_t prescaler = 0, uint8_t filter = 0, bool invert = false) {
        if (!T::configure({.prescaler = prescaler, .period = T::max_period})) {
            return false;
        }
        const TimCapturePolarity direct = invert ? TimCapturePolarity::falling : TimCapturePolarity::rising;
        const TimCapturePolarity indirect = invert ? TimCapturePolarity::rising : TimCapturePolarity::falling;
        if (!T::capture_channel(0, {.select = TimChannelSelect::direct, .polarity = direct, .filter = filter})) {
            return false;
        }
        if (!T::capture_channel(1, {.select = TimChannelSelect::indirect, .polarity = indirect, .filter = filter})) {
            return false;
        }
        if (!T::slave({.mode = TimSlaveMode::reset, .trigger = TimTrigger::ti1})) {
            return false;
        }
        T::enable(true);
        return true;
    }

    /// The counter resets on the edge the capture is taken at, so a period
    /// reads as its own tick count.
    static uint32_t period_ticks() { return T::compare(0); }
    static uint32_t width_ticks() { return T::compare(1); }

    static constexpr uint32_t period_flag = T::compare_flag(0);
    static constexpr uint32_t width_flag = T::compare_flag(1);
    static constexpr uint32_t overrun_flag = T::overcapture_flag(0);
    static constexpr uint32_t period_interrupt = T::compare_interrupt(0);
};

/**
 * TimIntervalMeter<T, ch>: the interval between consecutive captures of
 * one input on a free-running counter - what a one-channel timer can
 * measure, and what a capture handler hands to a MeterLatch. With the
 * capture prescaler at every8, one interval spans eight input edges.
 * interval() keeps one value of state and belongs to the capture handler
 * (or to one polling loop) alone.
 */
template <class T, uint8_t ch = 0>
struct TimIntervalMeter {
    TimIntervalMeter() = delete;
    static_assert(ch < T::capture_channels, "brio TimIntervalMeter: this timer has no such capture channel");

    static bool setup(uint16_t prescaler = 0, uint8_t filter = 0,
                      TimCapturePolarity polarity = TimCapturePolarity::rising,
                      TimCapturePrescaler divider = TimCapturePrescaler::every) {
        have_last_ = false;
        if (!T::configure({.prescaler = prescaler, .period = T::max_period})) {
            return false;
        }
        if (!T::capture_channel(ch, {.select = TimChannelSelect::direct, .polarity = polarity,
                                     .prescaler = divider, .filter = filter})) {
            return false;
        }
        T::enable(true);
        return true;
    }

    /// Read the capture (which acknowledges it) and return the distance
    /// from the previous one, in the counter's modulus - nothing on the
    /// first.
    static std::optional<uint32_t> interval() {
        const uint32_t now = T::compare(ch);
        const uint32_t last = last_;
        const bool had = have_last_;
        last_ = now;
        have_last_ = true;
        if (!had) {
            return std::nullopt;
        }
        return (now - last) & T::max_period;
    }
    static void restart() { have_last_ = false; }

    static constexpr uint32_t capture_flag = T::compare_flag(ch);
    static constexpr uint32_t overrun_flag = T::overcapture_flag(ch);
    static constexpr uint32_t capture_interrupt = T::compare_interrupt(ch);

private:
    static inline uint32_t last_ = 0;
    static inline bool have_last_ = false;
};

/**
 * TimEventCounter<T>: a timer whose clock is another timer's trigger -
 * external clock mode 1 on an ITR link (43.3.7). With the master's update
 * on TRGO, the count is the master's periods.
 *
 *   if (!TimEventCounter<Tim<3>>::setup(TimTrigger::itr1)) { ... }   // TIM3 counts TIM2's updates
 */
template <class T>
struct TimEventCounter {
    TimEventCounter() = delete;
    static_assert(T::has_slave_mode, "brio TimEventCounter: counting a trigger is the slave controller's");

    static bool setup(TimTrigger trigger, uint32_t period = T::max_period) {
        if (!T::configure({.prescaler = 0, .period = period})) {
            return false;
        }
        if (!T::slave({.mode = TimSlaveMode::external_clock1, .trigger = trigger})) {
            return false;
        }
        T::enable(true);
        return true;
    }
    static uint32_t count() { return T::count(); }
    static void restart() { T::set_count(0); }
};

/**
 * TimGatedCounter<T>: a timer that counts its own clock only while the
 * trigger is high (gated mode, 43.3.30). Pointed at a master whose TRGO
 * is OC1REF, the count over a window is the high time - a duty measured
 * with no pad. Gated mode on TI1F_ED is refused (43.6.3's note).
 */
template <class T>
struct TimGatedCounter {
    TimGatedCounter() = delete;
    static_assert(T::has_slave_mode, "brio TimGatedCounter: gating is the slave controller's");

    static bool setup(TimTrigger trigger, uint16_t prescaler = 0, uint32_t period = T::max_period) {
        if (!T::configure({.prescaler = prescaler, .period = period})) {
            return false;
        }
        if (!T::slave({.mode = TimSlaveMode::gated, .trigger = trigger})) {
            return false;
        }
        T::enable(true);   // CEN is the software half of an AND with the trigger
        return true;
    }
    static uint32_t count() { return T::count(); }
    static void restart() { T::set_count(0); }
};

/**
 * TimPeriodicTick<T>: an update every `period + 1` ticks and an
 * interrupt on it - what the basic timers are for.
 */
template <class T>
struct TimPeriodicTick {
    TimPeriodicTick() = delete;

    static bool setup(uint16_t prescaler, uint32_t period, bool interrupt = true) {
        if (!T::configure({.prescaler = prescaler, .period = period})) {
            return false;
        }
        T::interrupts(T::update_interrupt, interrupt);
        T::enable(true);
        return true;
    }
    static void stop() { T::enable(false); }
    static constexpr uint32_t flag = T::update_flag;
};

/**
 * TimOnePulse<T, ch>: one pulse of a chosen width after a chosen delay,
 * CR1.OPM plus a channel in PWM mode 2 (43.3.22): the output rises at the
 * compare and falls at the update that stops the counter, so ARR = delay
 * + width - 1 makes the pulse `width` counts wide. The compare is not
 * preloaded here: configure()'s EGR.UG comes before the channel is
 * written, and a preloaded compare would run its first pulse on a shadow
 * of 0. A one-pulse compare is written once, counter stopped, so the
 * runt pulse fact 4 guards against cannot happen.
 */
template <class T, uint8_t ch = 0>
struct TimOnePulse {
    TimOnePulse() = delete;
    static_assert(ch < T::channels, "brio TimOnePulse: this timer has no such capture/compare channel");

    static bool setup(uint16_t prescaler, uint32_t delay, uint32_t width, bool active_low = false) {
        if (width == 0u) {
            return false;
        }
        if (!T::configure({.prescaler = prescaler, .period = delay + width - 1u, .one_pulse = true})) {
            return false;
        }
        if (!T::output_channel(ch, {.mode = TimOutputMode::pwm2, .compare = delay, .preload = false,
                                    .active_low = active_low})) {
            return false;
        }
        if constexpr (T::has_break) {
            (void)T::main_output(true);
        }
        return true;
    }
    /// Arm for a trigger that starts the counter (slave trigger mode), or
    /// fire now: the counter zeroed and started (a read-modify-write of
    /// CR1). busy() until the pulse has ended.
    static bool arm(TimTrigger trigger) { return T::slave({.mode = TimSlaveMode::trigger, .trigger = trigger}); }
    static void fire() {
        T::set_count(0);
        T::enable(true);
    }
    static bool busy() { return T::enabled(); }
};

/**
 * TimEncoder<T>: the quadrature interface (43.3.25) on TI1/TI2, the
 * advanced timers' and TIM2..5's, with the index on ETR optional.
 *
 * TI1FP1 and TI2FP2 come off the inputs BEFORE the CCyS multiplexer, so a
 * channel can drive its own pad and be counted on it: setup() leaves both
 * channels as inputs, and a caller that wants the timer to make its own
 * quadrature puts them back into forced output mode afterwards
 * (output_channel, then output_mode) - what the reference suite does with
 * no wire.
 */
template <class T>
struct TimEncoder {
    TimEncoder() = delete;
    static_assert(T::has_encoder,
                  "brio TimEncoder: SMS codes 0001..0011 are reserved on this timer - the encoder is "
                  "TIM1, TIM8 and TIM2..TIM5's");

    static bool setup(const TimEncoderConfig& c = {}, uint32_t period = T::max_period) {
        if (!tim_slave_mode_is_encoder(c.mode) || c.filter > 15u) {
            return false;
        }
        if (!T::configure({.prescaler = 0, .period = period})) {
            return false;
        }
        if (!T::capture_channel(0, {.select = TimChannelSelect::direct,
                                    .polarity = c.invert_a ? TimCapturePolarity::falling : TimCapturePolarity::rising,
                                    .filter = c.filter})) {
            return false;
        }
        if (!T::capture_channel(1, {.select = TimChannelSelect::direct,
                                    .polarity = c.invert_b ? TimCapturePolarity::falling : TimCapturePolarity::rising,
                                    .filter = c.filter})) {
            return false;
        }
        if (!T::slave({.mode = c.mode})) {
            return false;
        }
        T::enable(true);
        return true;
    }

    static uint32_t count() { return T::count(); }
    static void set_count(uint32_t v) { T::set_count(v); }
    /// CR1.DIR as the silicon keeps it: which way the last edge moved.
    static bool reversing() { return T::direction() == TimDirection::down; }
    /// The index on ETR (ETRSEL and its conditioning are external_trigger
    /// and external_trigger_select's).
    static bool index(const TimIndexConfig& c) { return T::index(c); }
};

} // namespace brio
