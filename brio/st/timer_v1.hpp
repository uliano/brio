/*
 * timer_v1.hpp
 *
 * ST's general timer, versions 1, 2 and 3: what a program uses for a PWM
 * output, a complementary pair with dead time, a measured period or
 * interval, an event counter, a periodic interrupt, a one-shot pulse or a
 * quadrature encoder. (The kernel's own time runs on each family's
 * timebase; the low-power timers are another block.)
 *
 * ONE DRIVER FOR THE LINE. The three versions are one design that grew,
 * and each has its description:
 *
 *   version 1  STM32F4            brio/st/regs/timer_v1.hpp; the timers of
 *                                 WCH's CH32 too, but for the ones of WCH's
 *                                 own design (docs/st/timer_v1.md, "On a CH32")
 *   version 3  STM32G0            brio/st/regs/timer_v3.hpp: four-bit output
 *                                 and slave modes, channels 5 and 6, a
 *                                 second break, TISEL, AF1 and AF2
 *   version 2  STM32G4, STM32H5   brio/st/regs/timer_v2.hpp: dithering, the
 *                                 encoder's further modes and its index, the
 *                                 pulse on compare, a dead time for each edge
 *
 * What a version lacks is refused at run time by the same verb that serves
 * it elsewhere - false, nothing written - or is not there to call. What an
 * INSTANCE lacks is refused the same way: a timer is one of several sizes,
 * and the chip's table gives each instance a row of facts
 * (brio/st/timer_v1_features.hpp). The tasks static_assert on what they
 * need.
 *
 * The section numbers below are RM0481's (STM32H5, version 2: ch. 43 the
 * advanced timers, 44 TIM2 to TIM5, 46 TIM12 to TIM14, 47 TIM15 to TIM17),
 * whose chapter has the whole line; the older manuals describe what they
 * have in the same words (RM0090 ch. 17 to 20, RM0444 ch. 21 to 25,
 * RM0440 ch. 29 to 32).
 *
 * A program names none of this. It includes its family's tim.hpp, which
 * binds the chip's table and gives the types the names every brio target
 * uses:
 *
 *  Tim<n>          the resource (TimerV1 below) - one TIMx block: the time
 *                  base (prescaler, counter, auto-reload with its preload,
 *                  dithering), the counting modes, the capture/compare
 *                  channels in both their faces, the slave controller and
 *                  the master outputs, the encoder's index, the break and
 *                  dead-time unit with its break inputs, the input and
 *                  trigger multiplexers, the DMA burst's registers, the
 *                  flags and the interrupt body isr().
 *
 *  TimPad<sel>     a pad handed to a timer channel (the AF number is the
 *                  data sheet's, and nothing here checks it).
 *
 *  the tasks       TimPwm / TimPairPwm (util/pwm_channel.hpp's
 *                  PwmChannel, one output and a complementary pair),
 *                  TimPeriodMeter / TimIntervalMeter (what
 *                  util/meter_sampler.hpp's MeterLatch is fed from),
 *                  TimEventCounter / TimGatedCounter (one timer measuring
 *                  another with no wire and no CPU), TimPeriodicTick,
 *                  TimOnePulse, TimEncoder.
 *
 * The smallest use, a 10 kHz PWM on PA0 of an STM32H5 at 250 MHz (`clock`
 * the board's clock type). Channels are counted from 0 in every verb and
 * task: 0 is the chapter's CH1.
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
 * that vector on a timer that has several, and it reads and clears in three
 * accesses (DIER and SR loaded, SR stored). set_compare() - and so a
 * task's duty() - is one store of CCRy, after a load of CR1 where the
 * version has dithering (the width it checks against depends on it), legal
 * from any context, except on channel 4 (CH5) of a timer with six, where
 * it is a read-modify-write of CCR5 that keeps the group bits and so must
 * not race group_with_channel5(). set_count(), flags() and clear_flags()
 * are single loads or stores, legal from any context; interrupts(mask, on)
 * is a read-modify-write of DIER, so a handler and the loop that both
 * change enables race on it.
 *
 * The facts of the block that shape the code:
 *
 * 1. The status register is rc_w0: a flag of TIMx_SR is cleared by
 *    writing zero to it, a one has no effect (43.6.5), so clearing is
 *    `SR = ~flags` - one store, and a flag that arrives between a read
 *    and the store survives. The EXTI beside it is write-one-to-clear, so
 *    the reflex learned there is wrong here.
 *
 * 2. The prescaler and the auto-reload are shadowed. PSC is copied into
 *    the working register at the next update event (43.3.3); ARR is too
 *    with CR1.ARPE set, and at once with it clear. A configuration is in
 *    force after an update, which is why configure() ends with EGR.UG and
 *    then clears the UIF that update raised.
 *
 *    An event by software comes after its store, not with it: on an
 *    STM32H562, whose core, bus and timers run at one clock, a store of SR
 *    right behind UG's comes before UIF, which then stands, a store of CNT
 *    there is lost under the update's 0, and a load right behind CCxG or
 *    COMG finds neither the capture nor the flag (docs/st/timer_v1.md,
 *    "Bench findings"). One load of a register of the timer lasts longer
 *    than that, so the verbs that make these events end with one
 *    (software_event() below): when they return the event is done.
 *
 * 3. A compare register is preloaded by default here, a choice: CCyPE is
 *    clear out of reset (a write to CCRy acts at once and can cut a pulse
 *    short); every output channel this driver configures sets it, since a
 *    PwmChannel::duty() that can glitch is not one an actuator can use
 *    (43.3.13's PWM recipe asks for it). TimChannelConfig::preload = false
 *    reaches the unbuffered behaviour.
 *
 * 4. Two fields are frozen by others. A channel's direction (CCyS) is
 *    writable only with the channel off (43.6.7's note), so both channel
 *    verbs switch it off first. The trigger selection (TS) must be changed
 *    only while the slave mode is 0 (43.6.3), so slave() goes through mode
 *    0 when the trigger changes.
 *
 * 5. Measuring with no wire. A timer has two internal eyes: the internal
 *    triggers - a master's TRGO reaches a slave's trigger input, so a slave
 *    in external clock or gated mode counts another timer exactly - and,
 *    from version 3 on, the input multiplexer TISEL, which feeds a capture
 *    from an oscillator or another timer's pad. Which source sits behind
 *    which code is the chip's (its tim.hpp).
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <optional>

#include "st/chip.hpp"
#include "st/regs/timer_v1.hpp"
#include "st/regs/timer_v2.hpp"
#include "st/regs/timer_v3.hpp"
#include "st/timer_v1_features.hpp"
#include "util/pwm_channel.hpp"

namespace brio {

// =============================================================================
// What the driver asks of a chip
// =============================================================================

/// What a vector of a timer answers for. The advanced timers split these
/// over several lines, each family its own way; the others have one line
/// for all four.
enum class TimerV1Line : uint8_t { update, compare, trigger, break_ };

/**
 * A chip's table of timers: the first layer (StChip) and, for each
 * instance n, where it is and what it has. The template questions are asked
 * here of instance 1, which every chip of the line has.
 */
template <typename C>
concept TimerV1Chip = StChip<C> && requires(uint8_t n, uint8_t k, bool on) {
    /// The version: TimerV1Regs, TimerV2Regs or TimerV3Regs.
    typename C::Regs;
    typename C::PinPull;
    /// The row of instance n, timer_v1_absent where the chip has none.
    { C::features(n) } -> std::same_as<TimerV1Features>;
    { C::template regs<1>() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
    { C::template irq<1>(TimerV1Line::update) } -> std::same_as<typename C::Irq>;
    /// Its bus clock gate, written and read, and its reset pulse.
    C::template bus_clock<1>(on);
    { C::template bus_clock<1>() } -> std::same_as<bool>;
    C::template reset<1>();
    /// Whether internal trigger k of instance n leads anywhere a program
    /// may use.
    { C::internal_trigger(n, k) } -> std::same_as<bool>;
    /// Whether an output cleared by OCREF_CLR may run the combined PWM
    /// mode 1 or an asymmetric PWM mode: false where the errata sheet says
    /// the clear then misfires.
    { C::ocref_clear_in_combined_modes } -> std::convertible_to<bool>;
};

// =============================================================================
// Vocabulary
// =============================================================================

/// CR1.DIR - which way an edge-aligned counter runs (43.6.1). Only the
/// timers of four channels and more have it; the rest count up.
enum class TimDirection : uint8_t { up = 0, down = 1 };

/// CR1.CMS - edge-aligned, or centre-aligned with the compare flag set
/// counting down, up or both (43.6.1).
enum class TimAlignment : uint8_t { edge = 0, center_down = 1, center_up = 2, center_both = 3 };

/// CR1.CKD - tDTS, the filters' sampling clock and the dead-time unit,
/// as the timer clock divided by 1, 2 or 4 (code 3 reserved).
enum class TimClockDivision : uint8_t { div1 = 0, div2 = 1, div4 = 2 };

/**
 * SMCR.TS - what the slave controller listens to: the five-bit code of
 * 43.6.3. ITR0..ITR3 keep codes 0..3, ITR4..ITR15 are codes 8..19, which
 * version 1 has not got. `tim_itr(k)` spells the k-th, and the family's
 * `tim_internal_trigger(slave, k)` says which timer is behind it.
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
/// SMCR.SMS - what the trigger does to the counter (43.6.3): codes
/// 0001..0011 and 1010..1111 are the encoder's (the timers of four channels
/// and more), 1000 and 1001 the combined modes. Version 1 ends at 0111,
/// version 3 at 1000.
enum class TimSlaveMode : uint8_t {
    disabled = 0,
    encoder1 = 1,                 ///< x2: count on TI1FP1 edges, direction from TI2FP2's level
    encoder2 = 2,                 ///< x2: count on TI2FP2 edges, direction from TI1FP1's level
    encoder3 = 3,                 ///< x4: both edges of both inputs
    reset = 4,
    gated = 5,
    trigger = 6,
    external_clock1 = 7,
    combined_reset_trigger = 8,   ///< a rise of the trigger: back to 0, and started
    combined_gated_reset = 9,     ///< counts while the trigger is high; stopped and reset when it falls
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
/// encoder clock (version 2, the encoder timers only).
enum class TimMasterMode : uint8_t {
    reset = 0, enable = 1, update = 2, compare_pulse = 3,
    oc1ref = 4, oc2ref = 5, oc3ref = 6, oc4ref = 7,
    encoder_clock = 8,
};

/// CR2.MMS2 - what an advanced timer publishes on TRGO2, the ADC's trigger
/// (43.6.2): the sixteen codes of the table. Not on version 1.
enum class TimMasterMode2 : uint8_t {
    reset = 0, enable = 1, update = 2, compare_pulse = 3,
    oc1ref = 4, oc2ref = 5, oc3ref = 6, oc4ref = 7, oc5ref = 8, oc6ref = 9,
    oc4ref_edges = 10, oc6ref_edges = 11, oc4ref_or_oc6ref_rising = 12,
    oc4ref_rising_oc6ref_falling = 13, oc5ref_or_oc6ref_rising = 14,
    oc5ref_rising_oc6ref_falling = 15,
};

/// CCMRx.OCyM - what a compare match does to the output (43.6.8, 43.6.10):
/// four bits split by the silicon across bit 16 (24) and bits 6:4 (14:12).
/// Version 1 has the first eight. Codes 1010 and 1011 exist on channels 3
/// and 4 of version 2's encoder timers only (43.3.24, 43.3.26).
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
/// (43.6.29's list follows the register map, 43.6.31). Versions 1 and 3
/// are served up to bdtr, the last register the versions have in one place.
enum class TimBurstBase : uint8_t {
    cr1 = 0, cr2 = 1, smcr = 2, dier = 3, sr = 4, egr = 5,
    ccmr1 = 6, ccmr2 = 7, ccer = 8, cnt = 9, psc = 10, arr = 11,
    rcr = 12, ccr1 = 13, ccr2 = 14, ccr3 = 15, ccr4 = 16, bdtr = 17,
    ccr5 = 18, ccr6 = 19, ccmr3 = 20, dtr2 = 21, ecr = 22, tisel = 23,
    af1 = 24, af2 = 25,
};

/// DCR.DBSS - which request triggers a burst (43.6.29); code 0 reserved.
/// Where the field is missing, every enabled request starts one.
enum class TimBurstSource : uint8_t { update = 1, cc1 = 2, cc2 = 3, cc3 = 4, cc4 = 5, com = 6, trigger = 7 };

/// The time base. `period` is ARR and is refused at zero (a null
/// auto-reload blocks the counter, 43.6.14). With `dithering` the period
/// and every compare carry four fraction bits (43.3.13): the integer part
/// in bits 19:4 (31:4 on a 32-bit counter), the sixteenths below - so
/// `period` is then sixteen times the period in counts.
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
    bool uif_remap = false;                ///< CR1.UIFREMAP: UIF copied into CNT bit 31 (16-bit counters, not on version 1)
    bool dithering = false;                ///< CR1.DITHEN (version 2)
    uint16_t repetition = 0;               ///< RCR: as wide as the instance's row says
};

/// One capture/compare channel as an output.
struct TimChannelConfig {
    TimOutputMode mode = TimOutputMode::frozen;
    uint32_t compare = 0;                  ///< CCRy (with dithering, in sixteenths)
    bool preload = true;                   ///< CCMRx.OCyPE - fact 3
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
/// together (fact 4).
struct TimSlaveConfig {
    TimSlaveMode mode = TimSlaveMode::disabled;
    TimTrigger trigger = TimTrigger::itr0;
    bool master_slave = false;             ///< SMCR.MSM
    bool mode_preload = false;             ///< SMCR.SMSPE: SMS taken at the next update or index (version 2, not TIM12)
    bool preload_on_index = false;         ///< SMCR.SMSPS: that transfer on the index, not the update (encoder timers)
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
/// DTR2's among them, which is why DTR2 is written first. Version 1 has
/// neither the filters, nor the bidirectional inputs, nor break 2.
struct TimBreakDeadTime {
    uint8_t dead_time = 0;              ///< DTG, raw (tim_dead_time_code() searches one)
    bool asymmetric = false;            ///< DTR2.DTAE: the falling edge gets its own dead time (version 2)
    uint8_t dead_time_falling = 0;      ///< DTR2.DTGF, the same coding
    bool dead_time_preload = false;     ///< DTR2.DTPE
    bool main_output_enable = true;     ///< MOE
    bool automatic_output_enable = false;  ///< AOE
    bool break_enable = false;          ///< BKE
    bool break_active_high = false;     ///< BKP
    uint8_t break_filter = 0;           ///< BKF 0..15
    bool break_bidirectional = false;   ///< BKBID: the input also drives its pad low
    bool break2_enable = false;         ///< BK2E - 43.6.20: only with OSSR = OSSI = 1
    bool break2_active_high = false;    ///< BK2P
    uint8_t break2_filter = 0;          ///< BK2F 0..15
    bool break2_bidirectional = false;  ///< BK2BID
    bool off_state_run = false;         ///< OSSR
    bool off_state_idle = false;        ///< OSSI
    uint8_t lock = 0;                   ///< LOCK 0..3, one-way
};

/// TIMx_AF1/AF2's break-input half (43.6.27, 43.6.28): the BKIN pad's
/// enable and polarity, and the comparator inputs, on a chip that has some.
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
    TimIndexBlank blank = TimIndexBlank::none;               ///< IBLK, on a chip that has it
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

/// A pad handed to a timer channel.
///
///   constexpr brio::PinSel wave{'A', 0, brio::PinFunction::af1};   // TIM2_CH1
///   brio::TimPad<wave>::claim();
///
/// The AF number is the data sheet's and nothing can check it. Both claims
/// are a read-modify-write of the port: setup's. The pad's input buffer
/// stays live in alternate mode, so a driven waveform reads on the port and
/// an EXTI line can watch it.
template <typename C, typename C::PinSel sel>
struct TimerV1Pad {
    TimerV1Pad() = delete;

    static_assert(sel.valid(),
                  "brio TimPad: this device or its package has no such pad (port absent, pin "
                  "unbonded, or a pin number past 15)");

    using pin = typename C::template Pad<sel>;
    static constexpr typename C::PinSel selection = sel;

    static void claim(typename C::PinSpeed speed = C::PinSpeed::low, bool open_drain = false) {
        pin::function(sel.function, {.open_drain = open_drain, .speed = speed});
    }
    static void claim_input(typename C::PinPull pull = C::PinPull::none) {
        pin::function(sel.function, {.pull = pull});
    }
    static void release() { pin::release(); }
};

// =============================================================================
// The resource
// =============================================================================

/**
 * TimerV1<C, n>: one TIMx block of the chip whose table is C, a family's
 * Tim<n>.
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
 * CH1; on a timer of six, channels 4 and 5 are CH5 and CH6, output only and
 * with no pad). Every verb that names a feature or channel this instance
 * has not got returns false and writes nothing; on a timer with no channel
 * at all the verbs of a channel do not compile.
 */
template <typename C, uint8_t n>
    requires TimerV1Chip<C>
class TimerV1 {
    using Regs = typename C::Regs;
    using Word = typename C::Word;
    using Cr1 = typename Regs::Cr1;
    using Cr2 = typename Regs::Cr2;
    using Smcr = typename Regs::Smcr;
    using Dier = typename Regs::Dier;
    using Sr = typename Regs::Sr;
    using Egr = typename Regs::Egr;
    using Ccer = typename Regs::Ccer;
    using Bdtr = typename Regs::Bdtr;
    using Dcr = typename Regs::Dcr;

    // What the version has, read off its description.
    static constexpr bool version_has_bit4_modes = requires { Smcr::sms_3; };
    static constexpr bool version_has_ccmr3 = requires { typename Regs::Ccmr3; };
    static constexpr bool version_has_uif_remap = requires { Cr1::uifremap; };
    static constexpr bool version_has_dithering = requires { Cr1::dithen; };
    static constexpr bool version_has_encoder_register = requires { typename Regs::Ecr; };
    static constexpr bool version_has_break_filter = requires { Bdtr::bkf; };

public:
    TimerV1() = delete;

    using Chip = C;

    static_assert(C::features(n).present(),
                  "brio Tim: this device has no such timer (the device header declares no TIMn_BASE)");

    static constexpr uint8_t instance = n;

    // ---- what this instance IS (the chip's row) -----------------------------
    static constexpr TimerV1Features features = C::features(n);
    static constexpr uint8_t counter_bits = features.counter_bits;
    static constexpr uint32_t max_period = counter_bits == 32u ? 0xFFFF'FFFFu : 0xFFFFu;
    /// The largest period and compare with dithering on (43.3.13's notes:
    /// 0xFFFEF on a 16-bit counter, 0xFFFFFFEF on a 32-bit one).
    static constexpr uint32_t max_dithered = counter_bits == 32u ? 0xFFFF'FFEFu : 0xF'FFEFu;
    static constexpr uint8_t channels = features.channels;
    static constexpr uint8_t capture_channels = features.capture_channels;
    static constexpr uint8_t complementary_channels = features.complementary_channels;
    static constexpr bool has_slave_mode = features.slave;
    static constexpr bool has_master_mode = features.master;
    static constexpr bool has_trgo2 = features.trgo2;
    static constexpr bool has_break = features.break_unit;
    static constexpr bool has_break2 = features.break2;
    static constexpr uint8_t break_comparator_inputs = features.break_comparators;
    static constexpr bool has_dtr2 = features.falling_dead_time;
    static constexpr uint8_t repetition_bits = features.repetition_bits;
    static constexpr bool has_repetition = repetition_bits != 0u;
    static constexpr bool has_direction = features.direction;
    static constexpr bool has_center_aligned = features.direction;
    static constexpr bool has_clock_division = features.clock_division;
    static constexpr bool has_encoder = features.encoder;
    static constexpr bool has_external_trigger = features.external_trigger;
    static constexpr bool has_tisel = features.input_select;
    static constexpr bool has_ti1_xor = features.input_xor;
    static constexpr bool has_dma = features.dma;
    static constexpr bool has_dma_request = features.dma;
    static constexpr bool has_dma_burst = features.dma_burst;

    /// The timer's vector, the one its update takes; and the three others,
    /// one and the same line but on an advanced timer.
    static constexpr typename C::Irq irq() { return C::template irq<n>(TimerV1Line::update); }
    static constexpr typename C::Irq cc_irq() { return C::template irq<n>(TimerV1Line::compare); }
    static constexpr typename C::Irq trigger_irq() { return C::template irq<n>(TimerV1Line::trigger); }
    static constexpr typename C::Irq break_irq() { return C::template irq<n>(TimerV1Line::break_); }
    static constexpr bool has_split_vectors = irq() != cc_irq();

    [[gnu::always_inline]] static typename Regs::template Block<Word>& regs() { return C::template regs<n>(); }

    // ---- the bus clock and the reset ------------------------------------------

    static void bus_clock(bool on) { C::template bus_clock<n>(on); }
    static bool bus_clock() { return C::template bus_clock<n>(); }
    /// The block's reset pulse: every register back to the register map's
    /// value.
    static void reset() { C::template reset<n>(); }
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
        auto& t = regs();
        t.DIER = 0u;
        t.CCER = 0u;
        if constexpr (has_break) {
            t.BDTR = t.BDTR & ~Bdtr::moe;
        }
        bus_clock(false);
    }

    // ---- the time base (43.6.1, 43.6.13 .. 43.6.15) ----------------------------

    static constexpr bool config_valid(const TimConfig& c) {
        // A 32-bit counter would lose its bit 31 to the copy (44.5.13).
        if (c.uif_remap && (!version_has_uif_remap || counter_bits == 32u)) return false;
        if (c.dithering && !version_has_dithering) return false;
        const uint32_t top = c.dithering ? max_dithered : max_period;
        if (c.period == 0u || c.period > top) return false;
        if (c.direction != TimDirection::up && !has_direction) return false;
        if (c.alignment != TimAlignment::edge && !has_center_aligned) return false;
        if (static_cast<uint8_t>(c.clock_division) > 2u) return false;
        if (c.clock_division != TimClockDivision::div1 && !has_clock_division) return false;
        return repetition_fits(c.repetition);
    }

    /**
     * Write the time base and leave the counter stopped; false, nothing
     * written, when config_valid() refuses. The counter is stopped first
     * (DITHEN and the switch to centre-aligned counting are writable only
     * with CEN clear, 43.6.1), CR1 assembled in one store, PSC, ARR and RCR
     * written after it (the STM32G4 shifts ARR by itself when DITHEN moves,
     * RM0440 29.3.13), CNT set where the count starts (the period, its whole
     * counts alone under dithering, for an edge-aligned down counter, 0 for
     * the others), then EGR.UG loads the shadows and, that done,
     * its UIF is cleared (fact 2). UDIS goes in after that: with it set an
     * update event loads no shadow (43.6.1), and the prescaler asked for
     * here would wait. A timer that dithered and is not to any more is taken
     * out of it first, in the order of 43.3.13: ARPE and ARR's fraction
     * cleared, then DITHEN, and the compare flags with UIF at the end. The
     * compare values are for the caller to write again after a change of
     * dithering. The bits of CR1 the description has not got keep their
     * value, whether a chip gives them a meaning or none.
     */
    static bool configure(const TimConfig& c) {
        if (!config_valid(c)) {
            return false;
        }
        auto& t = regs();
        const uint32_t was = t.CR1;
        t.CR1 = was & ~(Cr1::cen | Cr1::arpe);
        uint32_t stale = update_flag;
        if constexpr (version_has_dithering) {
            if (!c.dithering && (was & Cr1::dithen) != 0u) {
                t.ARR = t.ARR & ~0xFu;
                t.CR1 = was & ~(Cr1::cen | Cr1::arpe | Cr1::dithen);
                stale |= line_flags(TimerV1Line::compare) | compare_flag(4) | compare_flag(5);
            }
        }
        uint32_t cr1 = 0;
        if constexpr (has_direction) {
            if (c.direction == TimDirection::down) cr1 |= Cr1::dir;
            cr1 |= Cr1::cms.of(static_cast<uint32_t>(c.alignment));
        }
        if constexpr (has_clock_division) {
            cr1 |= Cr1::ckd.of(static_cast<uint32_t>(c.clock_division));
        }
        if (c.auto_reload_preload) cr1 |= Cr1::arpe;
        if (c.one_pulse) cr1 |= Cr1::opm;
        if (c.update_on_overflow_only) cr1 |= Cr1::urs;
        if constexpr (version_has_uif_remap) {
            if (c.uif_remap) cr1 |= Cr1::uifremap;
        }
        if constexpr (version_has_dithering) {
            if (c.dithering) cr1 |= Cr1::dithen;
        }
        cr1 |= was & ~Cr1::reg.defined();
        t.CR1 = cr1;
        t.PSC = c.prescaler;
        t.ARR = c.period;
        if constexpr (has_repetition) {
            t.RCR = c.repetition;
        }
        const bool from_top = c.direction == TimDirection::down && c.alignment == TimAlignment::edge;
        // The period's whole counts: CNT has no sixteenths.
        t.CNT = from_top ? c.period >> (c.dithering ? 4u : 0u) : 0u;
        software_event(Egr::ug);
        clear_flags(stale);
        if (c.update_disable) {
            t.CR1 = cr1 | Cr1::udis;
        }
        return true;
    }

    /// CR1.CEN. Starting a timer is one bit.
    static void enable(bool on) {
        auto& t = regs();
        t.CR1 = on ? (t.CR1 | Cr1::cen) : (t.CR1 & ~Cr1::cen);
    }
    static bool enabled() { return (regs().CR1 & Cr1::cen) != 0u; }
    static bool dithering() {
        if constexpr (version_has_dithering) {
            return (regs().CR1 & Cr1::dithen) != 0u;
        } else {
            return false;
        }
    }
    static bool auto_reload_preload() { return (regs().CR1 & Cr1::arpe) != 0u; }

    /// The counter, masked so a UIFREMAP copy in bit 31 never reads as count
    /// (configure() refuses the copy to a 32-bit counter).
    static uint32_t count() {
        const uint32_t v = regs().CNT;
        return counter_bits == 32u ? v : (v & 0xFFFFu);
    }
    static void set_count(uint32_t v) { regs().CNT = v & max_period; }
    /// CNT bit 31 with UIFREMAP set: the update flag in the same access as
    /// the count, a 16-bit counter read without a race against its wrap.
    /// Never on version 1, which has no such copy.
    static bool count_update_flag() {
        return version_has_uif_remap && counter_bits == 16u && (regs().CNT & 0x8000'0000u) != 0u;
    }

    /// CR1.DIR as the silicon keeps it - read only in centre-aligned and
    /// encoder modes, where it says which way the counter last moved.
    static TimDirection direction() {
        return has_direction && (regs().CR1 & Cr1::dir) != 0u ? TimDirection::down : TimDirection::up;
    }

    static uint16_t prescaler() { return static_cast<uint16_t>(regs().PSC); }
    /// PSC takes effect at the next update event.
    static void set_prescaler(uint16_t p) { regs().PSC = p; }

    static uint32_t period() { return regs().ARR; }
    /// ARR: at once with ARPE clear, at the next update with it set. In
    /// sixteenths with dithering on. Refuses zero and a value past the
    /// width.
    static bool set_period(uint32_t v) {
        if (v == 0u || v > top_value()) {
            return false;
        }
        regs().ARR = v;
        return true;
    }

    /// RCR: how many overflows go by between two update events, less one.
    /// Taken at the next update event (43.3.5).
    static uint16_t repetition() { return has_repetition ? static_cast<uint16_t>(regs().RCR) : uint16_t{0}; }
    static bool set_repetition(uint16_t v) {
        if (!has_repetition || !repetition_fits(v)) {
            return false;
        }
        regs().RCR = v;
        return true;
    }

    /// EGR: an event by software (43.6.6), done when the verb returns: what
    /// it raises reads as raised, and a count set next stays (fact 2).
    static void update() { software_event(Egr::ug); }
    static bool capture_compare_event(uint8_t ch) {
        static_assert(channels > 0u, "brio Tim: a basic timer has no capture/compare channel");
        if (ch >= capture_channels) {
            return false;
        }
        software_event(Egr::cc1g << ch);
        return true;
    }
    static bool trigger_event() {
        if constexpr (!has_slave_mode) {
            return false;
        } else {
            regs().EGR = Egr::tg;
            return true;
        }
    }
    /// EGR.COMG: a commutation event, for the preloaded control bits.
    static bool commutation_event() {
        if constexpr (!has_break) {
            return false;
        } else {
            software_event(Egr::comg);
            return true;
        }
    }
    /// EGR.BG / B2G: a break by software. It clears MOE as a pad would.
    static bool break_event(bool second = false) {
        if constexpr (has_break) {
            if (!second) {
                regs().EGR = Egr::bg;
                return true;
            }
            if constexpr (has_break2) {
                regs().EGR = Egr::b2g;
                return true;
            }
        }
        return false;
    }

    // ---- flags (43.6.5) -----------------------------------------------------
    //
    // rc_w0, fact 1: `SR = ~mask` clears exactly the named flags. The flags a
    // version has not got are 0, so a mask that names one costs nothing.

    static constexpr uint32_t update_flag = Sr::uif;
    static constexpr uint32_t trigger_flag = Sr::tif;
    static constexpr uint32_t commutation_flag = Sr::comif;
    static constexpr uint32_t break_flag = Sr::bif;
    static constexpr uint32_t break2_flag = [] {
        if constexpr (requires { Sr::b2if; }) return uint32_t{Sr::b2if}; else return uint32_t{0};
    }();
    static constexpr uint32_t system_break_flag = [] {
        if constexpr (requires { Sr::sbif; }) return uint32_t{Sr::sbif}; else return uint32_t{0};
    }();
    static constexpr uint32_t index_flag = [] {
        if constexpr (requires { Sr::idxf; }) return uint32_t{Sr::idxf}; else return uint32_t{0};
    }();
    static constexpr uint32_t direction_flag = [] {
        if constexpr (requires { Sr::dirf; }) return uint32_t{Sr::dirf}; else return uint32_t{0};
    }();
    static constexpr uint32_t index_error_flag = [] {
        if constexpr (requires { Sr::ierrf; }) return uint32_t{Sr::ierrf}; else return uint32_t{0};
    }();
    static constexpr uint32_t transition_error_flag = [] {
        if constexpr (requires { Sr::terrf; }) return uint32_t{Sr::terrf}; else return uint32_t{0};
    }();
    /// CCyIF; channels 4 and 5 (CH5, CH6) are CC5IF and CC6IF at bits 16, 17.
    static constexpr uint32_t compare_flag(uint8_t ch) {
        return ch < 4u ? (Sr::cc1if << ch) : (0x1'0000u << (ch - 4u));
    }
    /// CCyOF: a capture arrived while the previous one was unread. 0 for
    /// channels 4 and 5, which do not capture.
    static constexpr uint32_t overcapture_flag(uint8_t ch) { return ch < 4u ? Sr::cc1of << ch : 0u; }

    static uint32_t flags() { return regs().SR; }
    static bool flag(uint32_t mask) { return (regs().SR & mask) != 0u; }
    static void clear_flags(uint32_t mask) { regs().SR = ~mask; }

    // ---- interrupts and DMA requests (43.6.4) -------------------------------
    //
    // DIER's interrupt enables sit at the bit positions of the SR flags
    // they gate - bits 0..7 and 20..23 - which lets isr() AND them;
    // B2IF and SBIF have no enable of their own and ride on BIE.
    static_assert(Dier::uie.mask == Sr::uif.mask && Dier::cc1ie.mask == Sr::cc1if.mask &&
                      Dier::cc4ie.mask == Sr::cc4if.mask && Dier::comie.mask == Sr::comif.mask &&
                      Dier::tie.mask == Sr::tif.mask && Dier::bie.mask == Sr::bif.mask,
                  "TIMx_DIER's interrupt enables and TIMx_SR's flags must share their bit "
                  "positions (43.6.4, 43.6.5) - isr() ANDs them");

    static constexpr uint32_t update_interrupt = Dier::uie;
    static constexpr uint32_t trigger_interrupt = Dier::tie;
    static constexpr uint32_t commutation_interrupt = Dier::comie;
    static constexpr uint32_t break_interrupt = Dier::bie;
    static constexpr uint32_t index_interrupt = index_flag;
    static constexpr uint32_t direction_interrupt = direction_flag;
    static constexpr uint32_t index_error_interrupt = index_error_flag;
    static constexpr uint32_t transition_error_interrupt = transition_error_flag;
    /// CCyIE; 0 for channels 4 and 5 (CH5, CH6), whose flags have no enable:
    /// poll compare_flag().
    static constexpr uint32_t compare_interrupt(uint8_t ch) { return ch < 4u ? Dier::cc1ie << ch : 0u; }
    static constexpr uint32_t update_dma = Dier::ude;
    static constexpr uint32_t trigger_dma = Dier::tde;
    static constexpr uint32_t commutation_dma = Dier::comde;
    /// CCyDE; 0 for channels 4 and 5, which have no request.
    static constexpr uint32_t compare_dma(uint8_t ch) { return ch < 4u ? Dier::cc1de << ch : 0u; }

private:
    /// The flags with an enable at their own position.
    static constexpr uint32_t own_enable_flags = Sr::uif | Sr::cc1if | Sr::cc2if | Sr::cc3if | Sr::cc4if |
                                                 Sr::comif | Sr::tif | Sr::bif | index_flag | direction_flag |
                                                 index_error_flag | transition_error_flag;
    static constexpr uint32_t break_extra_flags = break2_flag | system_break_flag;

    static constexpr uint32_t line_flags(TimerV1Line line) {
        switch (line) {
            case TimerV1Line::update: return Sr::uif;
            case TimerV1Line::compare: return Sr::cc1if | Sr::cc2if | Sr::cc3if | Sr::cc4if;
            case TimerV1Line::trigger: return Sr::tif | Sr::comif | index_flag | direction_flag;
            default: return Sr::bif | break_extra_flags | index_error_flag | transition_error_flag;
        }
    }

public:
    /// Every flag an interrupt can serve, and with the overcaptures every
    /// flag there is but those of channels 4 and 5.
    static constexpr uint32_t interrupt_flags = own_enable_flags | break_extra_flags;
    static constexpr uint32_t all_flags =
        interrupt_flags | Sr::cc1of | Sr::cc2of | Sr::cc3of | Sr::cc4of;

    /// The flags a vector answers for: of the four groups - update;
    /// capture/compare 1..4; trigger, commutation, index and direction;
    /// break, break 2, system break, index error and transition error -
    /// those whose line it is. Every flag on a timer with one vector, 0 for
    /// a line that is not this timer's.
    static constexpr uint32_t vector_flags(typename C::Irq v) {
        uint32_t m = 0;
        for (const TimerV1Line line :
             {TimerV1Line::update, TimerV1Line::compare, TimerV1Line::trigger, TimerV1Line::break_}) {
            if (C::template irq<n>(line) == v) {
                m |= line_flags(line);
            }
        }
        return m;
    }

    /// DIER: enable or disable the interrupts and DMA requests in `mask`.
    /// A read-modify-write: one context at a time per instance.
    static void interrupts(uint32_t mask, bool on) {
        auto& t = regs();
        t.DIER = on ? (t.DIER | mask) : (t.DIER & ~mask);
    }
    static uint32_t interrupts() { return regs().DIER; }

    /**
     * The body of this timer's vector, from the handler the program binds;
     * `mask` is vector_flags() of that vector on a timer that has several
     * and every flag elsewhere. Loads DIER and SR, stores SR once (rc_w0,
     * so only the flags returned are cleared); returns the flags both set
     * and enabled. A flag whose interrupt is off stays for a poller.
     */
    [[gnu::always_inline]] static uint32_t isr(uint32_t mask = interrupt_flags) {
        auto& t = regs();
        const uint32_t dier = t.DIER;
        uint32_t enabled_flags = dier & own_enable_flags;
        if constexpr (has_break && break_extra_flags != 0u) {
            if ((dier & Dier::bie) != 0u) {
                enabled_flags |= break_extra_flags;
            }
        }
        const uint32_t hit = t.SR & enabled_flags & mask;
        if (hit != 0u) {
            t.SR = ~hit;
        }
        return hit;
    }

    // ---- the DMA burst (43.6.29, 43.6.30) -------------------------------------
    //
    // One request, several registers: each request walks `length`
    // registers from `base` through the one address TIMx_DMAR. These verbs
    // point the timer's half; the DMA channel that serves the request is the
    // program's.

    /// How many registers one burst may walk (DBL): 26 on version 2's timers
    /// with an encoder (43.6.29, 44.5.29), 18 on its others (47.7.21, 47.8.20) and on
    /// versions 1 and 3.
    static constexpr uint8_t max_burst = version_has_encoder_register && has_encoder ? 26u : 18u;

    static bool dma_burst(TimBurstBase base, uint8_t length)
        requires(!features.burst_source)
    {
        return write_dcr(base, length, 0u);
    }
    /// With the request that starts it, on a chip that lets one choose.
    static bool dma_burst(TimBurstBase base, uint8_t length, TimBurstSource source)
        requires(features.burst_source)
    {
        const uint8_t src = static_cast<uint8_t>(source);
        return src >= 1u && src <= 7u && write_dcr(base, length, Dcr::dbss.of(src));
    }
    static void dma_burst_off() {
        if constexpr (has_dma_burst) {
            regs().DCR = 0u;
        }
    }
    static TimBurstBase burst_base() { return static_cast<TimBurstBase>(Dcr::dba.in(regs().DCR)); }
    static uint8_t burst_length() { return static_cast<uint8_t>(Dcr::dbl.in(regs().DCR) + 1u); }
    static volatile void* dmar_address() {
        if constexpr (has_dma_burst) {
            return &regs().DMAR;
        } else {
            return nullptr;
        }
    }
    /// Where a DMA channel writes a duty into or reads a capture from.
    static volatile void* ccr_address(uint8_t ch) {
        static_assert(channels > 0u, "brio Tim: a basic timer has no capture/compare channel");
        return ch < channels ? &ccr_ref(ch) : nullptr;
    }
    /// CR2.CCDS: the channels' DMA requests go out at the update event
    /// (true) or at their own match or capture.
    static bool compare_dma_on_update(bool on) {
        if constexpr (features.dma_channels == 0u) {
            (void)on;
            return false;
        } else {
            auto& t = regs();
            t.CR2 = on ? (t.CR2 | Cr2::ccds) : (t.CR2 & ~Cr2::ccds);
            return true;
        }
    }

    // ---- capture/compare channels (43.6.7 .. 43.6.11, 43.6.21 .. 43.6.23) -----

    /// CCRy. Reading a capture channel's register clears its CCyIF
    /// (43.6.5): this verb is the acknowledgement as well as the reading.
    static uint32_t compare(uint8_t ch) {
        static_assert(channels > 0u, "brio Tim: a basic timer has no capture/compare channel");
        if (ch >= channels) {
            return 0;
        }
        const uint32_t v = ccr_ref(ch);
        if constexpr (counter_bits == 32u) {
            return v;
        } else {
            return v & (version_has_dithering ? 0xF'FFFFu : 0xFFFFu);   // CCR5's GC5C bits are not the value
        }
    }
    /// CCRy: one store (taken at once, or at the next update when the
    /// channel is preloaded). In sixteenths with dithering on. False for a
    /// channel this timer has not, or a value past the width.
    static bool set_compare(uint8_t ch, uint32_t v) {
        static_assert(channels > 0u, "brio Tim: a basic timer has no capture/compare channel");
        if (ch >= channels || v > top_value()) {
            return false;
        }
        set_ccr(ch, v);
        return true;
    }

    /// Configure channel `ch` as an output: the channel disabled, then
    /// CCMR, CCR, CR2's idle levels and CCER in that order, so the enable
    /// is the last store.
    static bool output_channel(uint8_t ch, const TimChannelConfig& c) {
        static_assert(channels > 0u, "brio Tim: a basic timer has no capture/compare channel");
        if (ch >= channels || c.compare > top_value()) return false;
        if (!output_mode_valid(ch, c.mode)) return false;
        if (c.complementary_enable && ch >= complementary_channels) return false;
        if (c.clear_on_ocref_clr && (!features.ocref_clear || !clearable(c.mode))) return false;
        auto& t = regs();
        // CCyS is writable only with CCyE clear (43.6.7's note): a channel
        // that was an input - an encoder's, a capture's - stays one if its
        // mode is written enabled.
        write_ccer(ch, false, false, false, false);
        const uint8_t shift = static_cast<uint8_t>(8u * (ch & 1u));
        uint32_t v = mode_bits(c.mode);
        if (c.fast) v |= Ccmr::oc1fe;
        if (c.preload) v |= Ccmr::oc1pe;
        if (c.clear_on_ocref_clr) v |= Ccmr::oc1ce;
        write_ccmr(ch, v << shift);
        set_ccr(ch, c.compare);
        if constexpr (has_break) {
            // OISy/OISyN in CR2, frozen by LOCK level 1 and up (43.6.2).
            const uint32_t ois_shift = 2u * ch;
            uint32_t cr2 = t.CR2 & ~((Cr2::ois1 | Cr2::ois1n) << ois_shift);
            if (c.idle_high) cr2 |= Cr2::ois1 << ois_shift;
            if (c.complementary_idle_high && ch < complementary_channels) cr2 |= Cr2::ois1n << ois_shift;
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
        static_assert(channels > 0u, "brio Tim: a basic timer has no capture/compare channel");
        if (ch >= channels || !output_mode_valid(ch, m)) {
            return false;
        }
        const uint8_t shift = static_cast<uint8_t>(8u * (ch & 1u));
        Word& r = ccmr(ch);
        const uint32_t was = r;
        if (!clearable(m) && (was & (Ccmr::oc1ce << shift)) != 0u) {
            return false;
        }
        r = (was & ~(mode_mask << shift)) | (mode_bits(m) << shift);
        return true;
    }
    static TimOutputMode output_mode(uint8_t ch) {
        static_assert(channels > 0u, "brio Tim: a basic timer has no capture/compare channel");
        if (ch >= channels) {
            return TimOutputMode::frozen;
        }
        const uint32_t v = static_cast<uint32_t>(ccmr(ch)) >> (8u * (ch & 1u));
        uint32_t code = Ccmr::oc1m.in(v);
        if constexpr (version_has_bit4_modes) {
            code |= Ccmr::oc1m_3.in(v) << 3u;
        }
        return static_cast<TimOutputMode>(code);
    }

    /// Configure channel `ch` as an input. The channel is disabled first:
    /// CCyS is writable only with CCyE clear (43.6.7's note). Both edges are
    /// refused where CCyNP is not an input's (the row's one_edge_captures).
    static bool capture_channel(uint8_t ch, const TimCaptureConfig& c) {
        static_assert(channels > 0u, "brio Tim: a basic timer has no capture/compare channel");
        if (ch >= capture_channels || c.select == TimChannelSelect::output || c.filter > 15u) {
            return false;
        }
        if (c.select == TimChannelSelect::trc && !has_slave_mode) {
            return false;   // TRC is the slave controller's signal
        }
        if (features.one_edge_captures && c.polarity == TimCapturePolarity::both) {
            return false;
        }
        using In = typename Regs::Ccmr1Input;
        write_ccer(ch, false, false, false, false);
        const uint32_t v = In::cc1s.of(static_cast<uint32_t>(c.select)) |
                           In::ic1psc.of(static_cast<uint32_t>(c.prescaler)) | In::ic1f.of(c.filter);
        write_ccmr(ch, v << (8u * (ch & 1u)));
        const uint8_t pol = static_cast<uint8_t>(c.polarity);
        write_ccer(ch, c.enable, (pol & 1u) != 0u, false, (pol & 2u) != 0u);
        return true;
    }

    /// CCER.CCyE / CCyNE alone, for a channel already configured.
    static bool channel_enable(uint8_t ch, bool on) {
        static_assert(channels > 0u, "brio Tim: a basic timer has no capture/compare channel");
        if (ch >= channels) return false;
        auto& t = regs();
        const uint32_t bit = Ccer::cc1e << (4u * ch);
        t.CCER = on ? (t.CCER | bit) : (t.CCER & ~bit);
        return true;
    }
    static bool channel_enabled(uint8_t ch) {
        static_assert(channels > 0u, "brio Tim: a basic timer has no capture/compare channel");
        return ch < channels && (regs().CCER & (Ccer::cc1e << (4u * ch))) != 0u;
    }
    static bool complementary_enable(uint8_t ch, bool on) {
        if (ch >= complementary_channels) return false;
        auto& t = regs();
        const uint32_t bit = Ccer::cc1ne << (4u * ch);
        t.CCER = on ? (t.CCER | bit) : (t.CCER & ~bit);
        return true;
    }
    static bool complementary_enabled(uint8_t ch) {
        return ch < complementary_channels && (regs().CCER & (Ccer::cc1ne << (4u * ch))) != 0u;
    }

    /// CCR5.GC5C1..3: channel 5's reference ANDed into channels 1..3's
    /// (43.3.16, combined three-phase PWM), on a timer that has a channel
    /// 5; bit k of `mask` is channel k.
    static bool group_with_channel5(uint8_t mask) {
        if constexpr (channels < 5u) {
            (void)mask;
            return false;
        } else {
            if (mask > 7u) return false;
            auto& t = regs();
            t.CCR5 = (t.CCR5 & Regs::Ccr5::ccr5) | (static_cast<uint32_t>(mask) << Regs::Ccr5::gc5c1.pos);
            return true;
        }
    }

    // ---- the slave controller and the master outputs (43.6.2, 43.6.3) ---------

    /// SMCR's SMS, TS, MSM and the SMS preload. False, nothing written: no
    /// slave controller; a mode or a trigger the version has not got; an
    /// encoder mode on a timer without the encoder; ETR on a timer without
    /// one; an internal trigger the chip's table does not offer; gated on
    /// TI1F_ED (43.6.3's note). When the trigger changes the mode goes
    /// through 0 first, for TS must be changed only then (fact 4).
    static bool slave(const TimSlaveConfig& c) {
        if constexpr (!has_slave_mode) {
            (void)c;
            return false;
        } else {
            const uint32_t sms = static_cast<uint8_t>(c.mode);
            const uint32_t ts = static_cast<uint8_t>(c.trigger);
            if (sms > max_slave_mode || ts > max_trigger) return false;
            const bool encoding = tim_slave_mode_is_encoder(c.mode);
            if (encoding && !has_encoder) return false;
            if (c.trigger == TimTrigger::etr && !has_external_trigger) return false;
            const uint8_t itr = tim_itr_index(c.trigger);
            if (itr != 0xFFu && c.mode != TimSlaveMode::disabled && !encoding && !C::internal_trigger(n, itr)) {
                return false;
            }
            if ((c.mode == TimSlaveMode::gated || c.mode == TimSlaveMode::combined_gated_reset) &&
                c.trigger == TimTrigger::ti1_edge) {
                return false;
            }
            if (c.mode_preload && !(version_has_encoder_register && features.mode_preload())) return false;
            if (c.preload_on_index && !(version_has_encoder_register && has_encoder)) return false;
            auto& t = regs();
            const uint32_t was = t.SMCR;
            uint32_t v = (was & ~(sms_mask | ts_mask | Smcr::msm)) | Smcr::sms.of(sms) | Smcr::ts.of(ts);
            if constexpr (version_has_bit4_modes) {
                v |= Smcr::sms_3.of(sms >> 3u) | Smcr::ts_3.of(ts >> 3u);
            }
            if (c.master_slave) v |= Smcr::msm;
            uint32_t still = was & ~sms_mask;
            if constexpr (version_has_encoder_register) {
                v &= ~(Smcr::smspe | Smcr::smsps);
                still &= ~uint32_t{Smcr::smspe};   // or the 0 would wait for an update
                if (c.mode_preload) v |= Smcr::smspe;
                if (c.preload_on_index) v |= Smcr::smsps;
            }
            if (((was ^ v) & ts_mask) != 0u && (was & sms_mask) != 0u) {
                t.SMCR = still;
            }
            t.SMCR = v;
            return true;
        }
    }
    static TimSlaveMode slave_mode() {
        if constexpr (!has_slave_mode) {
            return TimSlaveMode::disabled;
        } else {
            const uint32_t v = regs().SMCR;
            uint32_t code = Smcr::sms.in(v);
            if constexpr (version_has_bit4_modes) {
                code |= Smcr::sms_3.in(v) << 3u;
            }
            return static_cast<TimSlaveMode>(code);
        }
    }
    static TimTrigger slave_trigger() {
        if constexpr (!has_slave_mode) {
            return TimTrigger::itr0;
        } else {
            const uint32_t v = regs().SMCR;
            uint32_t code = Smcr::ts.in(v);
            if constexpr (version_has_bit4_modes) {
                code |= Smcr::ts_3.in(v) << 3u;
            }
            return static_cast<TimTrigger>(code);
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
            if (code == 8u && !(version_has_encoder_register && has_encoder)) return false;
            auto& t = regs();
            uint32_t mask = Cr2::mms;
            uint32_t field = Cr2::mms.of(code);
            if constexpr (version_has_encoder_register && has_encoder) {
                mask |= Cr2::mms_3;
                field |= Cr2::mms_3.of(code >> 3u);
            }
            t.CR2 = (t.CR2 & ~mask) | field;
            return true;
        }
    }
    static TimMasterMode master() {
        if constexpr (!has_master_mode) {
            return TimMasterMode::reset;
        } else {
            const uint32_t v = regs().CR2;
            uint32_t code = Cr2::mms.in(v);
            if constexpr (version_has_encoder_register) {
                code |= Cr2::mms_3.in(v) << 3u;
            }
            return static_cast<TimMasterMode>(code);
        }
    }
    /// CR2.MMS2 - TRGO2, an advanced timer's ADC trigger.
    static bool master2(TimMasterMode2 m) {
        if constexpr (!has_trgo2) {
            (void)m;
            return false;
        } else {
            auto& t = regs();
            t.CR2 = (t.CR2 & ~Cr2::mms2) | Cr2::mms2.of(static_cast<uint32_t>(m));
            return true;
        }
    }

    // ---- the encoder's index and the pulse generator (43.6.25) -----------------

    /// TIMx_ECR's index half: the index input is ETR (ETRF), and an index
    /// event resets the counter in the direction, at the encoder state and
    /// under the blanking given: counting up to 0, on the step into that
    /// state; counting down to the period, on the step out of it, so that
    /// both fall at one position of the shaft. An index that comes while the
    /// encoder stands still in that state counts too: at once if it was
    /// reached counting up, at the step out if counting down. The index
    /// flag (IDXF) and, for an index that comes where it should not, IERRF
    /// follow (43.3.25). With `first_only` a second call arms the circuit for
    /// another first index. Version 2.
    static bool index(const TimIndexConfig& c) {
        if constexpr (!(version_has_encoder_register && has_encoder)) {
            (void)c;
            return false;
        } else {
            using Ecr = typename Regs::Ecr;
            if (c.position > 3u || static_cast<uint8_t>(c.direction) > 2u || static_cast<uint8_t>(c.blank) > 2u) {
                return false;
            }
            if (c.blank != TimIndexBlank::none && !features.index_blanking) return false;
            auto& t = regs();
            uint32_t v = t.ECR & (Ecr::pw | Ecr::pwprsc);
            if (c.enable) v |= Ecr::ie;
            v |= Ecr::idir.of(static_cast<uint32_t>(c.direction)) | Ecr::iblk.of(static_cast<uint32_t>(c.blank)) |
                 Ecr::ipos.of(c.position);
            t.ECR = v;
            if (c.first_only) {
                t.ECR = v | Ecr::fidx;   // armed by going from 0 to 1 (43.3.25)
            }
            return true;
        }
    }
    /// TIMx_ECR's pulse half: the width of the pulse_on_compare output,
    /// `width` periods of 2^prescaler timer clocks.
    static bool pulse_generator(uint8_t prescaler, uint8_t width) {
        if constexpr (!(version_has_encoder_register && has_encoder)) {
            (void)prescaler;
            (void)width;
            return false;
        } else {
            using Ecr = typename Regs::Ecr;
            if (prescaler > 7u) return false;
            auto& t = regs();
            t.ECR = (t.ECR & ~(Ecr::pw | Ecr::pwprsc)) | Ecr::pw.of(width) | Ecr::pwprsc.of(prescaler);
            return true;
        }
    }

    // ---- break and dead time (43.6.20, 43.6.24, 43.6.27, 43.6.28) --------------

    /// DTR2 where there is one, then BDTR, each in one store. False, nothing
    /// written: no break unit; a filter, a bidirectional input, a second
    /// break or a falling dead time the timer has not got; a filter or lock
    /// code past its field; break 2 enabled without OSSR and OSSI (43.6.20:
    /// "The BRKIN2 must only be used with OSSR = OSSI = 1").
    static bool break_dead_time(const TimBreakDeadTime& c) {
        if constexpr (!has_break) {
            (void)c;
            return false;
        } else {
            if (c.break_filter > 15u || c.break2_filter > 15u || c.lock > 3u) return false;
            if (!version_has_break_filter && (c.break_filter != 0u || c.break_bidirectional)) return false;
            if (!has_break2 && (c.break2_enable || c.break2_bidirectional || c.break2_filter != 0u ||
                                c.break2_active_high)) {
                return false;
            }
            if (c.break2_enable && !(c.off_state_run && c.off_state_idle)) return false;
            if (!has_dtr2 && (c.asymmetric || c.dead_time_falling != 0u || c.dead_time_preload)) return false;
            auto& t = regs();
            if constexpr (has_dtr2) {
                using Dtr2 = typename Regs::Dtr2;
                uint32_t d2 = Dtr2::dtgf.of(c.dead_time_falling);
                if (c.asymmetric) d2 |= Dtr2::dtae;
                if (c.dead_time_preload) d2 |= Dtr2::dtpe;
                t.DTR2 = d2;
            }
            uint32_t v = Bdtr::dtg.of(c.dead_time) | Bdtr::lock.of(c.lock);
            if (c.off_state_idle) v |= Bdtr::ossi;
            if (c.off_state_run) v |= Bdtr::ossr;
            if (c.break_enable) v |= Bdtr::bke;
            if (c.break_active_high) v |= Bdtr::bkp;
            if (c.automatic_output_enable) v |= Bdtr::aoe;
            if (c.main_output_enable) v |= Bdtr::moe;
            if constexpr (version_has_break_filter) {
                if (c.break_bidirectional) v |= Bdtr::bkbid;
                v |= Bdtr::bkf.of(c.break_filter);
            }
            if constexpr (has_break2) {
                if (c.break2_enable) v |= Bdtr::bk2e;
                if (c.break2_active_high) v |= Bdtr::bk2p;
                if (c.break2_bidirectional) v |= Bdtr::bk2bid;
                v |= Bdtr::bk2f.of(c.break2_filter);
            }
            t.BDTR = v;
            return true;
        }
    }

    /// AF1 (break) or AF2 (break 2): the BKIN pad's enable and polarity and
    /// the comparator inputs - refused past those the chip has. Frozen by
    /// LOCK level 1. Not on version 1, whose break is its pad.
    static bool break_inputs(const TimBreakInputs& c, bool second = false) {
        if constexpr (!(has_break && version_has_ccmr3)) {
            (void)c;
            (void)second;
            return false;
        } else {
            using Af1 = typename Regs::Af1;
            if (second && !has_break2) return false;
            const uint32_t allowed = (1u << break_comparator_inputs) - 1u;
            if ((c.comparators & ~allowed) != 0u || (c.comparators_inverted & ~allowed & 0x0Fu) != 0u) return false;
            Word& r = second ? regs().AF2 : regs().AF1;
            uint32_t v = r & ~0x3FFFu;   // bits 13:0: BKINE, BKCMPxE, BKINP, BKCMPxP
            if (c.pad) v |= Af1::bkine;
            v |= static_cast<uint32_t>(c.comparators) << Af1::bkcmp1e.pos;
            if (c.pad_inverted) v |= Af1::bkinp;
            v |= static_cast<uint32_t>(c.comparators_inverted & 0x0Fu) << Af1::bkcmp1p.pos;
            r = v;
            return true;
        }
    }

    /// BDTR.BKDSRM / BK2DSRM: release a bidirectional break input's
    /// open-drain hold once the fault has gone; the bit falls by itself
    /// when no break source is active (43.6.20), which disarmed() polls.
    static bool disarm_break(bool second = false) {
        if constexpr (!(has_break && version_has_break_filter)) {
            (void)second;
            return false;
        } else {
            if (second && !has_break2) return false;
            auto& t = regs();
            t.BDTR = t.BDTR | (second ? Bdtr::bk2dsrm.mask : Bdtr::bkdsrm.mask);
            return true;
        }
    }
    static bool disarmed(bool second = false) {
        if constexpr (!(has_break && version_has_break_filter)) {
            (void)second;
            return false;
        } else {
            return (regs().BDTR & (second ? Bdtr::bk2dsrm.mask : Bdtr::bkdsrm.mask)) != 0u;
        }
    }

    /// BDTR.MOE on its own: the master switch of every output of a
    /// break-capable timer; a break clears it in hardware. The outputs obey
    /// at once, but software reads BDTR through a resynchronization: MOE,
    /// and the breaks' enables and polarities, still read as they were for a
    /// clock of the bus after a store or a break (43.3.18). So main_output()
    /// asked right after main_output(true) may answer false; and this verb,
    /// which stores back what it reads, comes no sooner than that clock
    /// after a break_dead_time() that set a break up.
    static bool main_output(bool on) {
        if constexpr (!has_break) {
            (void)on;
            return false;
        } else {
            auto& t = regs();
            t.BDTR = on ? (t.BDTR | Bdtr::moe) : (t.BDTR & ~Bdtr::moe);
            return true;
        }
    }
    static bool main_output() { return has_break && (regs().BDTR & Bdtr::moe) != 0u; }
    static uint8_t lock_level() { return has_break ? static_cast<uint8_t>(Bdtr::lock.in(regs().BDTR)) : uint8_t{0}; }
    static uint8_t dead_time_code() {
        return has_break ? static_cast<uint8_t>(Bdtr::dtg.in(regs().BDTR)) : uint8_t{0};
    }
    static uint8_t dead_time_falling_code() {
        if constexpr (has_dtr2) {
            return static_cast<uint8_t>(Regs::Dtr2::dtgf.in(regs().DTR2));
        } else {
            return 0;
        }
    }
    /// The rising edge's dead time in tDTS ticks.
    static uint16_t dead_time_ticks() { return tim_dead_time_ticks(dead_time_code()); }
    static bool off_state_idle() { return has_break && (regs().BDTR & Bdtr::ossi) != 0u; }
    static bool off_state_run() { return has_break && (regs().BDTR & Bdtr::ossr) != 0u; }

    // ---- the external trigger and the OCREF clear (43.6.3, 43.6.27, 43.6.28) ----

    /// ETP, ETPS, ETF, ECE - the half of SMCR slave() leaves alone.
    static bool external_trigger(const TimEtrConfig& c) {
        if constexpr (!has_external_trigger) {
            (void)c;
            return false;
        } else {
            if (!tim_etr_config_valid(c)) return false;
            auto& t = regs();
            uint32_t v = t.SMCR & ~(Smcr::etp | Smcr::etps | Smcr::etf | Smcr::ece);
            if (c.inverted) v |= Smcr::etp;
            v |= Smcr::etps.of(c.prescaler) | Smcr::etf.of(c.filter);
            if (c.clock_mode2) v |= Smcr::ece;
            t.SMCR = v;
            return true;
        }
    }
    /// SMCR.ECE as it stands: the counter clocked by ETRF.
    static bool external_clock_mode2() { return has_external_trigger && (regs().SMCR & Smcr::ece) != 0u; }

    /// AF1.ETRSEL: which source feeds ETR, the raw code of the chip's
    /// table (0 the pad). Frozen by LOCK level 1 on the advanced timers.
    /// Not on version 1.
    static bool external_trigger_select(uint8_t code) {
        if constexpr (!(has_external_trigger && version_has_ccmr3)) {
            (void)code;
            return false;
        } else {
            using Af1 = typename Regs::Af1;
            if (code > 15u) return false;
            auto& t = regs();
            t.AF1 = (t.AF1 & ~Af1::etrsel) | Af1::etrsel.of(code);
            return true;
        }
    }
    static uint8_t external_trigger_select() {
        if constexpr (!(has_external_trigger && version_has_ccmr3)) {
            return 0;
        } else {
            return static_cast<uint8_t>(Regs::Af1::etrsel.in(regs().AF1));
        }
    }
    /// SMCR.OCCS: the OCREF clear input from ETRF (true) or from the
    /// chip's comparators. A channel listens with
    /// TimChannelConfig::clear_on_ocref_clr. On version 1 it is always ETRF.
    static bool ocref_clear_from_etr(bool on) {
        if constexpr (!(has_external_trigger && version_has_bit4_modes)) {
            (void)on;
            return false;
        } else {
            auto& t = regs();
            t.SMCR = on ? (t.SMCR | Smcr::occs) : (t.SMCR & ~Smcr::occs);
            return true;
        }
    }

    // ---- the inputs' multiplexers (43.6.26, 43.6.2) ----------------------------

    /// TIMx_TISEL: which source feeds TIy - code 0 the channel's pad, the
    /// rest the chip's table for that timer and channel. The raw code: the
    /// vocabulary of what a code means belongs to the signal's owner.
    static bool input_select(uint8_t ch, uint8_t code) {
        if constexpr (!has_tisel) {
            (void)ch;
            (void)code;
            return false;
        } else {
            using Tisel = typename Regs::Tisel;
            if (ch >= capture_channels || code > 15u) return false;
            const uint32_t shift = 8u * ch;
            auto& t = regs();
            t.TISEL = (t.TISEL & ~(Tisel::ti1sel << shift)) | (Tisel::ti1sel.of(code) << shift);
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

    /// CR2.TI1S: TI1 fed by the XOR of the timer's inputs - three of them
    /// on a timer of four channels, the Hall sensor interface (43.3.29), two
    /// on one of two.
    static bool input_xor(bool on) {
        if constexpr (!has_ti1_xor) {
            (void)on;
            return false;
        } else {
            auto& t = regs();
            t.CR2 = on ? (t.CR2 | Cr2::ti1s) : (t.CR2 & ~Cr2::ti1s);
            return true;
        }
    }
    static bool input_xor() { return has_ti1_xor && (regs().CR2 & Cr2::ti1s) != 0u; }
    static bool ti1_xor(bool on) { return input_xor(on); }
    static bool ti1_xor() { return input_xor(); }

    /// CR2.CCPC/CCUS: the complementary channels' control bits preloaded
    /// and taken at a commutation event (COMG, or TRGI's edge with
    /// `on_trigger`) - six-step PWM (43.3.21).
    static bool preload_control(bool on, bool on_trigger = false) {
        if constexpr (!has_break) {
            (void)on;
            (void)on_trigger;
            return false;
        } else {
            auto& t = regs();
            uint32_t v = t.CR2 & ~(Cr2::ccpc | Cr2::ccus);
            if (on) v |= Cr2::ccpc;
            if (on_trigger) v |= Cr2::ccus;
            t.CR2 = v;
            return true;
        }
    }
    static bool preload_channels(bool on, bool on_trigger = false) { return preload_control(on, on_trigger); }

private:
    using Ccmr = typename Regs::Ccmr1;   // channel 1's fields; the others' are the same, shifted

    /// UG, CCxG or COMG, and the load that outlasts the clocks it takes to
    /// act (fact 2). TG, BG and B2G need none: the next access finds them done.
    [[gnu::always_inline]] static void software_event(uint32_t events) {
        auto& t = regs();
        t.EGR = events;
        (void)static_cast<uint32_t>(t.SR);
    }

    static constexpr uint8_t max_slave_mode = version_has_encoder_register ? 15u : version_has_bit4_modes ? 8u : 7u;
    static constexpr uint8_t max_trigger = version_has_bit4_modes ? 19u : 7u;

    static constexpr uint32_t sms_mask = [] {
        if constexpr (version_has_bit4_modes) return Smcr::sms | Smcr::sms_3; else return uint32_t{Smcr::sms};
    }();
    static constexpr uint32_t ts_mask = [] {
        if constexpr (version_has_bit4_modes) return Smcr::ts | Smcr::ts_3; else return uint32_t{Smcr::ts};
    }();
    /// Channel 1's OCxM, both pieces where it has two.
    static constexpr uint32_t mode_mask = [] {
        if constexpr (version_has_bit4_modes) return Ccmr::oc1m | Ccmr::oc1m_3; else return uint32_t{Ccmr::oc1m};
    }();
    [[gnu::always_inline]] static constexpr uint32_t mode_bits(TimOutputMode m) {
        const uint32_t code = static_cast<uint32_t>(m);
        if constexpr (version_has_bit4_modes) {
            return Ccmr::oc1m.of(code) | Ccmr::oc1m_3.of(code >> 3u);
        } else {
            return Ccmr::oc1m.of(code);
        }
    }

    static constexpr bool output_mode_valid(uint8_t ch, TimOutputMode m) {
        const uint8_t c = static_cast<uint8_t>(m);
        if (c > (version_has_bit4_modes ? 15u : 7u)) {
            return false;
        }
        if (c == 10u || c == 11u) {
            return version_has_encoder_register && has_encoder && (ch == 2u || ch == 3u);
        }
        return true;
    }
    /// Whether an output in mode `m` may be cleared by OCREF_CLR.
    static constexpr bool clearable(TimOutputMode m) {
        return C::ocref_clear_in_combined_modes ||
               !(m == TimOutputMode::combined_pwm1 || m == TimOutputMode::asymmetric_pwm1 ||
                 m == TimOutputMode::asymmetric_pwm2);
    }
    static constexpr bool repetition_fits(uint16_t v) { return (static_cast<uint32_t>(v) >> repetition_bits) == 0u; }

    /// The largest ARR or CCRx as the timer stands.
    [[gnu::always_inline]] static uint32_t top_value() { return dithering() ? max_dithered : max_period; }

    /// The bases of TimBurstBase the version has where the enumeration says.
    static constexpr uint8_t burst_bases = version_has_encoder_register ? 26u : 18u;

    static bool write_dcr(TimBurstBase base, uint8_t length, uint32_t source) {
        const uint8_t dba = static_cast<uint8_t>(base);
        if (!has_dma_burst || length < 1u || length > max_burst || dba >= burst_bases) {
            return false;
        }
        regs().DCR = Dcr::dba.of(dba) | Dcr::dbl.of(length - 1u) | source;
        return true;
    }

    [[gnu::always_inline]] static Word& ccr_ref(uint8_t ch) {
        auto& t = regs();
        if constexpr (channels > 4u) {
            if (ch >= 4u) {
                return ch == 4u ? t.CCR5 : t.CCR6;
            }
        }
        return t.CCR[ch];
    }
    [[gnu::always_inline]] static void set_ccr(uint8_t ch, uint32_t v) {
        if constexpr (channels > 4u) {
            if (ch == 4u) {
                auto& t = regs();
                t.CCR5 = (t.CCR5 & ~Regs::Ccr5::ccr5) | v;   // keep GC5C1..3
                return;
            }
        }
        ccr_ref(ch) = v;
    }
    [[gnu::always_inline]] static Word& ccmr(uint8_t ch) {
        auto& t = regs();
        if constexpr (channels > 4u) {
            if (ch >= 4u) {
                return t.CCMR3;
            }
        }
        return ch < 2u ? t.CCMR1 : t.CCMR2;
    }
    /// One channel's half of CCMRx: its low byte and its OCyM[3] bit.
    static void write_ccmr(uint8_t ch, uint32_t value) {
        const uint32_t mask = (0xFFu | mode_mask) << (8u * (ch & 1u));
        Word& r = ccmr(ch);
        r = (r & ~mask) | value;
    }
    /// CCER's four bits of one channel - E, P, NE, NP at 4 x ch, which
    /// also places CC5E/CC5P at 16/17 and CC6E/CC6P at 20/21 (43.6.11).
    static void write_ccer(uint8_t ch, bool e, bool p, bool ne, bool np) {
        auto& t = regs();
        const uint32_t shift = 4u * ch;
        uint32_t v = t.CCER & ~((Ccer::cc1e | Ccer::cc1p | Ccer::cc1ne | Ccer::cc1np) << shift);
        if (e) v |= Ccer::cc1e << shift;
        if (p) v |= Ccer::cc1p << shift;
        if (ne) v |= Ccer::cc1ne << shift;
        if (np) v |= Ccer::cc1np << shift;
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
 * the silicon inserts. The asymmetric form, version 2's, gives the falling
 * edge a dead time of its own (DTR2).
 */
template <class T, uint8_t ch, uint16_t top = 0xFFFF>
struct TimPairPwm {
    TimPairPwm() = delete;
    static_assert(T::has_break,
                  "brio TimPairPwm: this timer has no break/dead-time unit and no complementary "
                  "output (the advanced timers have one, and TIM15, TIM16 and TIM17 where there "
                  "are any)");
    static_assert(ch < T::complementary_channels, "brio TimPairPwm: this channel has no complementary output");
    static_assert(top > 0, "a PWM period of zero has no duty to set");

    static constexpr uint16_t max = top;

    /// The pair up, MOE raised. `rising` is the DTG code of both edges, or
    /// of the rising edge alone when `falling` is given (tim_dead_time_code
    /// turns ticks into a code, rounding up). False when the timer refuses,
    /// as one without DTR2 refuses `falling`, and for a code past the eight
    /// bits of DTG, nothing written then. The second form is the first with
    /// one dead time and a clock division.
    static bool setup(uint16_t prescaler, uint16_t dead_time, TimClockDivision division) {
        return setup(prescaler, dead_time, std::nullopt, division);
    }
    static bool setup(uint16_t prescaler = 0, uint16_t rising = 0, std::optional<uint16_t> falling = std::nullopt,
                      TimClockDivision division = TimClockDivision::div1) {
        if (rising > 0xFFu || falling.value_or(0) > 0xFFu) {
            return false;
        }
        if (!T::configure({.prescaler = prescaler, .period = top, .clock_division = division,
                           .auto_reload_preload = true})) {
            return false;
        }
        if (!T::output_channel(ch, {.mode = TimOutputMode::pwm1, .compare = 0, .complementary_enable = true})) {
            return false;
        }
        if (!T::break_dead_time({.dead_time = static_cast<uint8_t>(rising),
                                 .asymmetric = falling.has_value(),
                                 .dead_time_falling = static_cast<uint8_t>(falling.value_or(0)),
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
 * rising edge. TI1 is the pad, or what input_select() routes to it.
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
 *
 * The count is taken from the trigger as the slave controller sees it, a
 * few timer clocks after the master's edge.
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
 * runt pulse fact 3 guards against cannot happen. A delay of 0 is refused:
 * PWM mode 2 is active from the compare value on (43.6.8), so the output
 * would be active at rest, before the pulse and after it.
 */
template <class T, uint8_t ch = 0>
struct TimOnePulse {
    TimOnePulse() = delete;
    static_assert(ch < T::channels, "brio TimOnePulse: this timer has no such capture/compare channel");

    static bool setup(uint16_t prescaler, uint32_t delay, uint32_t width, bool active_low = false) {
        if (delay == 0u || width == 0u) {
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
 * timers' of four channels and more, with version 2's index on ETR
 * optional.
 *
 * TI1FP1 and TI2FP2 come off the inputs BEFORE the CCyS multiplexer, so a
 * channel can drive its own pad and be counted on it: setup() leaves both
 * channels as inputs, and a caller that wants the timer to make its own
 * quadrature puts them back into forced output mode afterwards
 * (output_channel, then output_mode), with no wire.
 */
template <class T>
struct TimEncoder {
    TimEncoder() = delete;
    static_assert(T::has_encoder,
                  "brio TimEncoder: SMS codes 0001..0011 are reserved on this timer - the encoder is "
                  "the advanced timers' and TIM2..TIM5's");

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
