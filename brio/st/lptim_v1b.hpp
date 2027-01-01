/*
 * lptim_v1b.hpp
 *
 * ST's low-power timer, version 1b: what a program uses for a timer that
 * keeps working while the chip sleeps - a periodic wake from Stop, a PWM off
 * the 32.768 kHz crystal, a pulse counter that needs no oscillator, a
 * timeout a hardware trigger keeps feeding, a quadrature input.
 *
 * The STM32G0 (RM0444 ch. 26, whose section numbers are the ones below) and
 * the STM32G4 (RM0440 ch. 33) carry this version: a 16-bit counter, one
 * autoreload, one compare value, one output. The two differ in one register,
 * where the inputs' source is chosen (CFGR2 on the first, OR on the second),
 * and in a fourth bit of the trigger's selection; the chip's table says which.
 * Version 2a, on the STM32H5, has channels, captures and opposite rules for
 * its interrupt enables, and is another driver (brio/st/lptim_v2a.hpp). What
 * a chip decides around the block - its instances, their clocks, triggers,
 * inputs, interrupt lines and wake lines - comes from the chip's table, the
 * parameter `C`, and LptimV1bChip says what a table states. A program names
 * neither: it includes its family's lptim.hpp (brio/stm32g0/lptim.hpp,
 * brio/stm32g4/lptim.hpp), which gives the types here the names every brio
 * target uses:
 *
 *   Lptim<n>      the resource (LptimV1b): one instance, a verb per register
 *                 fact of the chapter. Its half that version 2a shares is
 *                 StLptim (brio/st/lptim_common.hpp);
 *   LptimPad<sel> a pad handed to IN1, IN2, ETR or OUT;
 *   the tasks     LptimPwm (util/pwm_channel.hpp's PwmChannel),
 *                 LptimPeriodicTick, LptimCounter, LptimPulseCounter,
 *                 LptimTimeout and LptimEncoder.
 *
 * The smallest use, a periodic interrupt on the crystal that keeps running
 * in Stop (the vector's name is the STM32G0B1's):
 *
 *     using Beat = brio::LptimPeriodicTick<brio::Lptim<1>>;
 *     brio::Lptim<1>::init();
 *     brio::Lptim<1>::kernel_clock(brio::LptimClock::lse);   // the LSE already running
 *     if (!Beat::setup(brio::LptimPrescaler::div32, 1023)) { ... }   // 1 Hz: 32768 / 32 / 1024
 *     (void)brio::Lptim<1>::wake_line(true);                 // or no wake from Stop
 *     brio::Nvic::enable(brio::Lptim<1>::irq());
 *
 *     extern "C" void TIM6_DAC_LPTIM1_IRQHandler() { (void)brio::Lptim<1>::isr(); }
 *
 * Who calls what. Bringing a timer up - init(), kernel_clock(),
 * configure(), enable(), the register stores and the start verbs, every
 * task's setup() - is setup's, in main() or an active object's handler (an
 * active object is a brio task the kernel serves one event at a time); none
 * of it is an interrupt handler's. The verbs that wait are named for it and
 * bounded: wait_arr_ok() and wait_cmp_ok() poll for a write to land
 * (write_spins), count() retries a double read (read_spins), and the tasks'
 * setup() and LptimPwm::duty() spend those waits for the caller; the stores
 * themselves return at once. Nothing here masks interrupts. isr() is the body
 * the program binds to the instance's vector. Where the vector is shared it
 * returns 0 when nothing of this timer's was pending and enabled, so each
 * owner's body answers for itself.
 *
 * Four facts shape this file.
 *
 * 1. Nothing here ever clears ENABLE: disable() is an RCC reset pulse
 *    (StLptim::disable() says why), and every task's setup() configures from
 *    scratch.
 *
 * 2. A flag is cleared in the handler. ES0548 2.8.2 (STM32G0B1; ES0418
 *    2.9.2 on the STM32G071): with an interrupt enabled, clearing a flag
 *    whose interrupt is not enabled at the instant of a new event leaves the
 *    interrupt line "permanently stuck high"; the workaround is to clear
 *    flags in the interrupt routine alone, those whose interrupt is not
 *    enabled first. So isr() clears in that order, and clear_flags() refuses
 *    outside a handler while any interrupt is enabled. With none enabled the
 *    erratum has no ground and a flag is cleared anywhere, which is what the
 *    polled tasks do. clear_flags_raw() is the store without the question.
 *
 * 3. Two sides with opposite rules. CFGR, the inputs' selection and IER are
 *    written only while disabled (26.7.4, 26.7.9, 26.7.3), so the interrupts a
 *    timer uses are part of its configuration; CMP and ARR only while enabled
 *    (26.7.6, 26.7.7). Every verb checks its side and refuses rather than
 *    store into a register at the wrong moment.
 *
 * 4. A write to CMP or ARR is not done when the store returns: the value
 *    crosses into the kernel clock's domain, and a second store before CMPOK
 *    or ARROK "leads to unpredictable results" (26.4.11). The store (set_cmp,
 *    set_arr) is apart from the observation (cmp_ok, arr_ok, the bounded
 *    waits), and every task spends the handshake, but for a pulse counter
 *    clocked by its input: lptim_v1b_bring_up() says why.
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <optional>

#include "st/lptim_common.hpp"
#include "st/regs/lptim_v1b.hpp"
#include "st/regs/lptim_v1b_g4.hpp"
#include "util/pwm_channel.hpp"
#include "util/register.hpp"

namespace brio {

/// ISR's flags; IER's enables and ICR's clears sit at the same bits.
struct LptimV1bFlag {
    using Isr = LptimV1bRegs::Isr;
    static constexpr uint32_t cmpm = Isr::cmpm;        ///< compare match
    static constexpr uint32_t arrm = Isr::arrm;        ///< autoreload match
    static constexpr uint32_t exttrig = Isr::exttrig;  ///< external trigger edge
    static constexpr uint32_t cmpok = Isr::cmpok;      ///< CMP write landed
    static constexpr uint32_t arrok = Isr::arrok;      ///< ARR write landed
    static constexpr uint32_t up = Isr::up;            ///< encoder: down to up
    static constexpr uint32_t down = Isr::down;        ///< encoder: up to down
    static constexpr uint32_t all = cmpm | arrm | exttrig | cmpok | arrok | up | down;
    /// The two that only an instance with encoder mode has (26.7.1).
    static constexpr uint32_t encoder_only = up | down;

    static_assert(LptimV1bRegs::Ier::reg.defined() == all && LptimV1bRegs::Icr::reg.defined() == all &&
                      LptimV1bRegs::Ier::cmpmie == cmpm && LptimV1bRegs::Ier::arrmie == arrm &&
                      LptimV1bRegs::Icr::cmpmcf == cmpm && LptimV1bRegs::Icr::arrmcf == arrm,
                  "ISR, ICR and IER share their bit positions: isr() ANDs them");
};

/// CFGR, the inputs' selection and IER in one configuration, written while
/// disabled.
template <typename C>
struct LptimV1bConfig {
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
    bool output_inverted = false;                          ///< WAVPOL
    bool preload = false;                                  ///< PRELOAD: ARR and CMP at the period's end
    bool encoder = false;                                  ///< ENC
    typename C::Input1 input1 = C::Input1::pad;            ///< what IN1 is connected to
    typename C::Input2 input2 = C::Input2::pad;            ///< what IN2 is connected to
    uint32_t interrupts = 0;                               ///< IER, of the flags
};

/**
 * What this driver asks of a chip's table beside StLptimChip:
 *
 *   Input1, Input2         the names of the inputs' sources, `pad` among them
 *   input1_valid(n, s), input2_valid(n, s)
 *   has_input2(n)          whether the instance has a second input
 *   input_bits(a, b)       the word of CFGR2, or of OR, for the two sources
 *   in_handler()           whether the core is running an interrupt handler
 */
template <typename C>
concept LptimV1bChip =
    StLptimChip<C> &&
    (std::same_as<typename C::Regs, LptimV1bRegs> || std::same_as<typename C::Regs, LptimV1bG4Regs>) &&
    requires(uint8_t n, typename C::Input1 a, typename C::Input2 b) {
        { C::input1_valid(n, a) } -> std::same_as<bool>;
        { C::input2_valid(n, b) } -> std::same_as<bool>;
        { C::has_input2(n) } -> std::same_as<bool>;
        { C::input_bits(a, b) } -> std::same_as<uint32_t>;
        { C::in_handler() } -> std::same_as<bool>;
    };

/// Whether instance n of the chip can be put into configuration `c`. Whether
/// a filter has the running clock it needs (26.4.5) is not known here:
/// configure() asks.
template <typename C>
constexpr bool lptim_v1b_config_valid(uint8_t n, const LptimV1bConfig<C>& c) {
    if (!C::present(n) || !st_lptim_rules_hold(c, C::has_encoder(n))) {
        return false;
    }
    if (c.trigger_edge != LptimTriggerEdge::software && !C::trigger_valid(n, c.trigger)) {
        return false;
    }
    if (!C::input1_valid(n, c.input1) || !C::input2_valid(n, c.input2)) {
        return false;
    }
    const uint32_t offered = C::has_encoder(n) ? LptimV1bFlag::all : LptimV1bFlag::all & ~LptimV1bFlag::encoder_only;
    return (c.interrupts & ~offered) == 0u;
}

// =============================================================================
// The resource
// =============================================================================

template <typename C, uint8_t n>
class LptimV1b : public StLptim<C, n> {
    using Base = StLptim<C, n>;
    static_assert(LptimV1bChip<C>);

public:
    LptimV1b() = delete;

    using Base::enabled;
    using Base::regs;
    using Base::status;
    using Base::write_spins;
    using Flag = LptimV1bFlag;
    using Config = LptimV1bConfig<C>;

    static constexpr bool has_input2 = C::has_input2(n);

    // ---- configuration (disabled side) -----------------------------------------

    static constexpr bool config_valid(const Config& c) { return lptim_v1b_config_valid<C>(n, c); }

    /// CFGR, the inputs and IER in three stores, the timer disabled. False,
    /// nothing written, when enabled or refused - or when a filter is asked
    /// with no kernel clock running (26.4.5).
    static bool configure(const Config& c) {
        if (enabled() || !config_valid(c)) {
            return false;
        }
        if ((c.clock_filter != LptimFilter::none || c.trigger_filter != LptimFilter::none) &&
            !Base::kernel_clock_running()) {
            return false;
        }
        auto& r = regs();
        r.CFGR = st_lptim_cfgr<typename C::Regs::Cfgr>(c, C::trigger_bits(c.trigger));
        const uint32_t inputs = C::input_bits(c.input1, c.input2);
        if constexpr (requires { typename C::Regs::Or; }) {
            r.OR = inputs;
        } else {
            r.CFGR2 = inputs;
        }
        r.IER = c.interrupts;
        return true;
    }
    /// The same, the configuration a constant: a wrong one does not compile.
    template <Config c>
    static bool configure() {
        static_assert(config_valid(c),
                      "brio Lptim::configure: this instance cannot be put into this configuration - see "
                      "lptim_v1b_config_valid()");
        return configure(c);
    }

    /// IER alone, the timer disabled. Refused while enabled (26.7.3) and for an
    /// enable this instance has not got.
    static bool interrupts(uint32_t mask, bool on) {
        if (enabled() || !config_valid({.interrupts = mask})) {
            return false;
        }
        auto& r = regs();
        r.IER = on ? (r.IER | mask) : (r.IER & ~mask);
        return true;
    }
    static uint32_t interrupts() { return regs().IER; }

    // ---- the compare (enabled side) -----------------------------------------------

    /// Store CMP, with set_arr()'s rules: refused while disabled, and not to
    /// be repeated before cmp_ok(). CMPM is raised one count after the counter
    /// equals it (26.4.10), and a compare equal to ARR still raises it.
    static bool set_cmp(uint16_t v) {
        if (!enabled()) {
            return false;
        }
        regs().CMP = v;
        return true;
    }
    static uint16_t cmp() { return static_cast<uint16_t>(regs().CMP); }
    static bool cmp_ok() { return (status() & Flag::cmpok) != 0u; }
    static bool wait_cmp_ok(uint32_t spins = write_spins) { return Base::wait(Flag::cmpok, spins); }

    // ---- flags and the interrupt body ---------------------------------------------

    /// Clear flags. Refused, nothing written, outside a handler while any
    /// interrupt of this timer is enabled (fact 2).
    static bool clear_flags(uint32_t mask) {
        if (regs().IER != 0u && !C::in_handler()) {
            return false;
        }
        clear_flags_raw(mask);
        return true;
    }
    /// The store alone: for a handler that keeps fact 2's order itself.
    [[gnu::always_inline]] static void clear_flags_raw(uint32_t mask) { regs().ICR = mask & Flag::all; }

    /// The body of this instance's vector: the flags both set and enabled,
    /// cleared and returned, after those that are set and not enabled
    /// (fact 2); two loads and at most two stores.
    [[gnu::always_inline]] static uint32_t isr() {
        auto& r = regs();
        const uint32_t ier = r.IER;
        const uint32_t pending = r.ISR & Flag::all;
        const uint32_t unarmed = pending & ~ier;
        const uint32_t armed = pending & ier;
        if (unarmed != 0u) {
            r.ICR = unarmed;
        }
        if (armed != 0u) {
            r.ICR = armed;
        }
        return armed;
    }

    /// The flags set whose interrupt is enabled: what would keep the chip from
    /// a Stop now.
    static uint32_t pending_wake() { return status() & regs().IER; }

    // ---- debug --------------------------------------------------------------------------

    /// Whether the counter stands still while a debugger holds the core
    /// (26.4.16), where the chip's table offers it.
    static void debug_freeze(bool on)
        requires requires { C::template debug_freeze<n>(on); }
    {
        C::template debug_freeze<n>(on);
    }
    static bool debug_freeze()
        requires requires { C::template debug_freeze<n>(); }
    {
        return C::template debug_freeze<n>();
    }
};

// =============================================================================
// Tasks
// =============================================================================

/// The common bring-up: configured disabled, enabled, ARR with its handshake,
/// then CMP with its own when one is given. ARROK and CMPOK are left standing:
/// with an interrupt enabled only the handler may clear them (fact 2).
///
/// With Input1 as the clock nothing is waited for: the input clocks the
/// kernel logic too (26.4.12), so the flags rise only once its edges come, and
/// the program's first edge may be hours away. Each register is written once
/// here; a second write to either waits for its flag.
template <class L>
bool lptim_v1b_bring_up(const typename L::Config& c, uint16_t arr, std::optional<uint16_t> cmp = std::nullopt) {
    if (!L::configure(c)) {
        return false;
    }
    L::enable();
    if (c.clock == LptimClockSource::external_input1) {
        return L::set_arr(arr) && (!cmp || L::set_cmp(*cmp));
    }
    if (!L::set_arr(arr) || !L::wait_arr_ok()) {
        return false;
    }
    return !cmp || (L::set_cmp(*cmp) && L::wait_cmp_ok());
}

/**
 * LptimV1bPwm<L, top>: a PwmChannel on the timer's one output, ARR = top.
 * The output is high while CNT > CMP and falls at the ARR match (26.4.10):
 * ARR - CMP counts, so a duty of v counts in a period of top + 1 is
 * CMP = top - v. The chapter gives no count, but a signal of half the clock,
 * which it promises, is ARR = 1 and CMP = 0, high for one count of two, and an
 * STM32G0B1 made it. The chapter wants CMP below ARR; a duty of 0 is CMP = top, where the output was measured
 * to stay low on an STM32G0. `max` gives CMP = 0, `max` counts of
 * `max` + 1. The preload is on, so a new
 * duty starts with a period; no interrupt is enabled, so the handshake's flag
 * is cleared from the program (fact 2).
 */
template <class L, uint16_t top = 0xFFFF>
struct LptimV1bPwm {
    LptimV1bPwm() = delete;
    static_assert(top > 0, "a PWM period of zero has no duty to set");

    using Flag = LptimV1bFlag;
    static constexpr uint16_t max = top;

    static bool setup(LptimPrescaler prescaler = LptimPrescaler::div1, bool inverted = false) {
        return lptim_v1b_bring_up<L>({.prescaler = prescaler, .output_inverted = inverted, .preload = true}, top,
                                     top) &&   // duty 0
               L::start_continuous();
    }
    /// The duty, in counts out of `max`: waits, bounded, for the previous
    /// write's CMPOK before it stores. False, with nothing stored, when that
    /// write did not complete inside the bound (a kernel clock that stopped).
    /// A setup's or an active object's verb, not a handler's.
    static bool duty(uint16_t v) {
        if (!L::wait_cmp_ok()) {
            return false;
        }
        (void)L::clear_flags(Flag::cmpok);
        return L::set_cmp(v >= max ? uint16_t{0} : static_cast<uint16_t>(max - v));
    }
    static uint16_t duty() {
        const uint16_t c = L::cmp();
        return c >= max ? uint16_t{0} : static_cast<uint16_t>(max - c);
    }
};

/// LptimV1bPeriodicTick<L>: an ARRM every `period + 1` counts and an
/// interrupt on it.
template <class L>
struct LptimV1bPeriodicTick {
    LptimV1bPeriodicTick() = delete;
    static constexpr uint32_t flag = LptimV1bFlag::arrm;

    static bool setup(LptimPrescaler prescaler, uint16_t period, bool interrupt = true) {
        return lptim_v1b_bring_up<L>({.prescaler = prescaler, .interrupts = interrupt ? flag : 0u}, period) &&
               L::start_continuous();
    }
    /// Another period, under way: the store alone, to be repeated only once
    /// this one has landed (26.4.11), within four counts of the tick's clock.
    /// With the tick's interrupt on ARROK does not say when: it stands from the
    /// write before until isr() sweeps it, and isr() sweeps this write's too
    /// (fact 2). Two ticks served since the store do, a whole period lying
    /// between them, where both periods are of 3 or more. With the interrupt
    /// off: L::clear_flags(L::Flag::arrok) before the store, L::wait_arr_ok()
    /// after it.
    static bool set_period(uint16_t period) { return L::set_arr(period); }
    static void stop() { L::disable(); }
};

/// LptimV1bCounter<L>: a free-running 16-bit counter carried to 32 bits by
/// its ARRM interrupt; the program binds the vector to isr().
template <class L>
struct LptimV1bCounter {
    LptimV1bCounter() = delete;
    using Laps = StLptimLaps<L, LptimV1bFlag::arrm>;

    static bool setup(LptimPrescaler prescaler = LptimPrescaler::div1, const typename L::Config& base = {}) {
        Laps::reset_laps();
        typename L::Config c = base;
        c.prescaler = prescaler;
        c.interrupts = c.interrupts | LptimV1bFlag::arrm;
        return lptim_v1b_bring_up<L>(c, 0xFFFFu) && L::start_continuous();
    }
    /// The count, 32 bits wide, right in any context (StLptimLaps::count32()).
    static std::optional<uint32_t> count32() { return Laps::count32(); }
    static std::optional<uint16_t> count() { return L::count(); }
    static uint32_t laps() { return Laps::laps(); }
    static void reset_laps() { Laps::reset_laps(); }
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t served = L::isr();
        Laps::carry(served);
        return served;
    }
};

/**
 * LptimV1bPulseCounter<L>: the edges of an input counted, in the chapter's
 * two arrangements (26.4.12). With the input as the clock no oscillator has to
 * run, but the first edges after the enable are lost and only one of the two
 * edges can count; sampled by the kernel clock nothing is lost, the input
 * slower than that clock. setup_external() returns before the first edge and
 * ARROK rises only with the edges. A filter needs an internal clock running,
 * with the input as the clock too (26.4.5, 26.4.12): without one it is refused.
 */
template <class L>
struct LptimV1bPulseCounter {
    LptimV1bPulseCounter() = delete;
    using Counter = LptimV1bCounter<L>;
    using Input1 = typename L::Chip::Input1;

    static bool setup_external(LptimClockPolarity polarity = LptimClockPolarity::rising, Input1 input = Input1::pad,
                               LptimFilter filter = LptimFilter::none) {
        return Counter::setup(LptimPrescaler::div1, {.clock = LptimClockSource::external_input1,
                                                     .clock_polarity = polarity,
                                                     .clock_filter = filter,
                                                     .input1 = input});
    }
    static bool setup_sampled(LptimClockPolarity polarity = LptimClockPolarity::rising, Input1 input = Input1::pad,
                              LptimFilter filter = LptimFilter::none) {
        return Counter::setup(LptimPrescaler::div1, {.count_external = true,
                                                     .clock_polarity = polarity,
                                                     .clock_filter = filter,
                                                     .input1 = input});
    }
    static std::optional<uint32_t> count32() { return Counter::count32(); }
    static std::optional<uint16_t> count() { return Counter::count(); }
    [[gnu::always_inline]] static uint32_t isr() { return Counter::isr(); }

    /// "The first five active edges [...] are lost" with the input as the clock
    /// (26.4.12), for a program to add.
    static constexpr uint8_t documented_lost_edges = 5;
};

/**
 * LptimV1bTimeout<L>: the timeout function (26.4.9). The first trigger starts
 * the counter, every later one starts it again from zero, so a compare match
 * says that no trigger came within `counts`. The trigger alone feeds it: a
 * software start cannot, and setup() refuses one.
 */
template <class L>
struct LptimV1bTimeout {
    LptimV1bTimeout() = delete;
    static constexpr uint32_t flag = LptimV1bFlag::cmpm;

    /// False also for a count of 0xFFFF, which leaves ARR no room above it
    /// (26.4.10).
    static bool setup(typename L::Chip::Trigger trigger, LptimTriggerEdge edge, uint16_t counts,
                      LptimPrescaler prescaler = LptimPrescaler::div1, LptimFilter trigger_filter = LptimFilter::none) {
        if (edge == LptimTriggerEdge::software || counts == 0xFFFFu) {
            return false;
        }
        return lptim_v1b_bring_up<L>({.prescaler = prescaler,
                                      .trigger_filter = trigger_filter,
                                      .trigger = trigger,
                                      .trigger_edge = edge,
                                      .timeout = true,
                                      .interrupts = flag},
                                     0xFFFFu, counts) &&
               L::start_continuous();
    }
    /// Whether the time ran out and the interrupt has not served it yet; the
    /// flag is isr()'s to clear (fact 2).
    static bool expired() { return (L::status() & flag) != 0u; }
    [[gnu::always_inline]] static uint32_t isr() { return L::isr(); }
    static void stop() { L::disable(); }
};

/// LptimV1bEncoder<L>: encoder mode on IN1/IN2 (26.4.15): internal clock,
/// PRESC /1, continuous, the counter between 0 and `period` the position; the
/// sub-mode of table 144 is the clock polarity. UP and DOWN mark a change of
/// direction, not a direction. Inputs no faster than a quarter of the kernel
/// clock.
template <class L>
struct LptimV1bEncoder {
    LptimV1bEncoder() = delete;
    static_assert(L::has_encoder, "brio LptimEncoder: this instance has no encoder mode");
    using Flag = LptimV1bFlag;
    using Input1 = typename L::Chip::Input1;
    using Input2 = typename L::Chip::Input2;

    static bool setup(uint16_t period, LptimClockPolarity sub_mode = LptimClockPolarity::rising,
                      Input1 input1 = Input1::pad, Input2 input2 = Input2::pad, bool direction_interrupt = false) {
        return lptim_v1b_bring_up<L>({.clock_polarity = sub_mode,
                                      .encoder = true,
                                      .input1 = input1,
                                      .input2 = input2,
                                      .interrupts = direction_interrupt ? Flag::encoder_only : 0u},
                                     period) &&
               L::start_continuous();
    }
    static std::optional<uint16_t> position() { return L::count(); }
    static bool went_up() { return (L::status() & Flag::up) != 0u; }
    static bool went_down() { return (L::status() & Flag::down) != 0u; }
    [[gnu::always_inline]] static uint32_t isr() { return L::isr(); }
    static void stop() { L::disable(); }
};

} // namespace brio
