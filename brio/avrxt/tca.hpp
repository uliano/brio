/*
 * tca.hpp
 *
 * The 16-bit timer/counter type A (TCA) of the AVR DA/DB (DS40002247B
 * ch. 23) and of the AVR EA (DS40002443A ch. 22, the same IP word for
 * word; its route table differs): what a program uses for PWM on up to
 * six pins, a square wave of a chosen frequency, a period with pulses at
 * fixed points inside it, or a 16-bit count of events. The header has
 * the two strata of every brio peripheral header, as docs/avrxt/tca.md
 * describes:
 *
 *  the resource - Tca<n>: the typed view of one instance in normal mode
 *  (16-bit counter, PER, three buffered compare channels, the waveform
 *  modes, the two event inputs, the commands) - a config struct owns
 *  the configuration, init<cfg>() folds it, init(cfg) computes it; the
 *  verbs: count/period/compare (direct and buffered), the flags, the
 *  interrupt enables, the interrupt bodies (one vector per flag: ovf(),
 *  cmp<ch>()), restart/update/reset, direction, the event hooks
 *  event_a_on / event_b_on over evsys.hpp. The split view (two 8-bit
 *  timers) is reached through split(): the TcaPwm task lives there.
 *
 *  the tasks - what an application names (a task is a driver layer with
 *  state of its own over the resource; the tasks, like the resource, are
 *  monostates: classes whose state is static, with no instances):
 *    TcaPwm<n, port>              split mode: six 8-bit PWM channels
 *    TcaPwm16<n, port, steps>     single-slope: three 16-bit PWM channels
 *                                 (buffered, clean endpoints), one period
 *    TcaPwmCentered<n, port, steps>
 *                                 dual-slope: three 16-bit centre-aligned
 *                                 PWM channels of one period, the OVF
 *                                 event at a chosen instant of it
 *    FrequencyGenerator<n, port>  FRQ: a square wave of a frequency on WO0
 *                                 (ClockUser)
 *    Heartbeat<n, port>           a period at a rate: OVF interrupt/event
 *                                 plus up to three pulses of chosen widths
 *                                 at the start of each period on WO0..2
 *                                 (ClockUser)
 *    EventCounter<n>              count events on input A (16 bits), with
 *                                 direction from input B if wanted
 *  A task owns its instance: nothing checks that two tasks are not
 *  started on one Tca<n>, and the second init() resets the instance
 *  under the first. The two clock users follow a round only while the
 *  TCA still holds what they wrote, and their release() (over
 *  Tca<n>::release()) hands the instance back.
 *
 * The smallest use, six LED channels on PC0..PC5:
 *
 *   using SysClock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;
 *   using Bar = brio::TcaPwm<0, 'C'>;      // TCA0 -> PC0..PC5
 *
 *   int main() {
 *       SysClock::init();                  // CLK_PER = 24 MHz
 *       Bar::init();                       // split mode, div16: 5859 Hz, all six dark
 *       Bar::duty<2>(64);                  // PC2 high for 64 counts of every 256
 *       ...
 *   }
 *
 * TcaPwm::init() takes no clock: its frequency is CLK_PER / 16 / 256 at
 * whatever rate CLK_PER runs, so the clock task comes first, and it
 * enables no interrupt. The tasks that take the clock tag (`constexpr
 * SysClock clock;`) - FrequencyGenerator and Heartbeat - compute their
 * divisors from the rate the clock type claims, and a DynamicClock that
 * does not list them is a compile error at their init(). A task that
 * enables an interrupt (Heartbeat, by default) needs its vector bound by
 * the program: `ISR(TCA0_OVF_vect) { Beat::beat(); }` for a
 * `using Beat = brio::Heartbeat<0, 'D'>;`.
 *
 * Which context may call what. Nothing here waits or holds a caller's
 * buffer; one test masks interrupts, below.
 *  - The configuring verbs - init(), init<cfg>(), the tasks' init(),
 *    reset(), route(), clock(), enable()/disable(), output<ch>(),
 *    output_value<ch>(), the interrupt enables, event_a_on/event_b_on,
 *    EventCounter::direction_on() - are setup verbs: main(), after the
 *    clock task and before sei(), or an active object's handler (an
 *    active object is a component of a brio program with its own event
 *    queue, served one event at a time by the kernel, so its handlers
 *    never overlap). Most of them read-modify-write a register with no
 *    set/clear twin (CTRLA, CTRLB, CTRLC, INTCTRL, EVCTRL, and
 *    PORTMUX.TCAROUTEA, which holds both instances' fields), so two
 *    contexts racing on one of them can lose a field: never call them
 *    from an interrupt handler that may interrupt another such call.
 *  - The interrupt bodies - ovf(), cmp<ch>(), lunf(), hunf(), lcmp<ch>(),
 *    Heartbeat::beat(), EventCounter::ovf() - are called from the
 *    program's ISR() for that vector and nowhere else; each is one store
 *    that clears its flag.
 *  - The flag verbs, the commands through CTRLESET/CTRLECLR (restart(),
 *    update(), direction_down(), lock_update()) and the 8-bit reads are
 *    single loads or stores, legal from any context. The 16-bit accesses
 *    - count(), period(), compare<ch>(), their buffered writes, and
 *    through them TcaPwm16::duty(), TcaPwmCentered::duty(),
 *    FrequencyGenerator::set_hz(), Heartbeat::pulse_us() - pass through
 *    the instance's one TEMP register (23.5.13): a main-context access
 *    racing an interrupt handler's 16-bit access of the same instance
 *    corrupts both, so such an access belongs in a critical section
 *    (AvrPlatform::CriticalSection, avrxt/platform.hpp) or in the
 *    handler alone. TcaPwm::duty() and TcaPwmCentered::duty() also
 *    read-modify-write CTRLB, and FrequencyGenerator::set_hz() CTRLA:
 *    one context per instance.
 *  - prepare() and commit() are called by the DynamicClock that lists
 *    the task, from its set(). Heartbeat's first ask whether the timer is
 *    still the task's, which reads PER with interrupts masked for its two
 *    loads - seven cycles, the one masked section of this header.
 *  - release(), the tasks' and the resource's, is a setup verb.
 *
 * Facts that shape the code (23.3, 23.5, errata DS80000915F 2.12.1 and,
 * for the DA parts, DS80000882C 2.11.1/2.11.2):
 *  - CLK_PER / N, N in 1/2/4/8/16/64/256/1024 (the same CLKSEL codes in
 *    both modes); the prescaled clock is exported to the TCBs;
 *  - PER and CMPn are double-buffered: write PERBUF/CMPnBUF and the
 *    value lands at the UPDATE condition (TOP in NORMAL/FRQ, BOTTOM in
 *    the PWM modes) - the glitch-free way to change a running waveform;
 *    unbuffered writes are immediate (a PER below CNT makes the counter
 *    wrap to MAX first). ALUPD locks the update until every used buffer
 *    is written - a multi-register change lands in one period;
 *  - single-slope: WOn set at BOTTOM, cleared at the match; CMP = 0 is a
 *    static low, CMP > PER a static high (clean endpoints in NORMAL mode
 *    - in split mode CMP > TOP is low, hence TcaPwm's PORT endpoints);
 *    dual-slope: up then down, OVF at TOP / both / BOTTOM by mode;
 *    FRQ: WOn toggles at each CMPn match, period in CMP0: f = CLK_PER
 *    / (2 N (CMP0 + 1)), at most CLK_PER / 2;
 *  - RESTART (command or event) zeroes CNT and all WO; it also resets
 *    DIR to up in NORMAL/FRQ on the DB's A4/A5 (2.12.1) and on every DA
 *    revision (2.11.2), and keeps it on the AVR EA (22.3.3.5 names only
 *    the counter and the outputs, no erratum; measured on rev B1,
 *    docs/avrxt/tca.md); RESET only when disabled;
 *    switching normal <-> split wants disable + RESET;
 *  - event input A: count on positive/any edge, count the clock while
 *    high, or direction from the level (up when low); input B: restart
 *    on positive/any edge or while high, or direction (ORed with A);
 *    level actions need the event slower than the timer clock;
 *  - routes (PORTMUX.TCAROUTEA, the whole group moves): TCA0 -> PORTA/
 *    B/C/D/E/F (and PORTG on 64-pin) pins 0..5 (PORTE only PE0..3 on
 *    48 pins); TCA1 -> PORTB or PORTG (64-pin) pins 0..5, or the
 *    three-channel PORTC/PORTE (64-pin) with WO0..2 on pins 4..6; on
 *    the AVR EA (DS40002443A 17.3.7) TCA1 is on every package, with
 *    PORTB (48-pin), and three-channel PORTC (48-pin), PORTA and PORTD
 *    (every package), WO0..2 on pins 4..6. The device header defines
 *    exactly this package's codes and tca_route() mirrors it - less
 *    TCA1's PORTE and PORTG on a DA, whose header defines them but whose
 *    silicon does not route them on any revision (DS80000882C 2.11.1,
 *    no workaround: refused here), and less TCA1's PORTB on the 28/32-pin
 *    AVR EA, whose header keeps that code as "not connected to any pins".
 *    WOn drives the pin only if CMPnEN and the pin is an output (PORT
 *    INVEN inverts it).
 */

#pragma once

#include <stdint.h>
#include <avr/interrupt.h>
#include <avr/io.h>

#include "avrxt/device_tables.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/pin.hpp"
#include "util/clock.hpp"
#include "util/pwm_channel.hpp"

namespace brio {

// ---- the knobs (23.5) -------------------------------------------------------------

/// CLKSEL: CLK_PER / N (the codes are shared by normal and split mode).
enum class TcaClock : uint8_t {
    div1 = TCA_SINGLE_CLKSEL_DIV1_gc,
    div2 = TCA_SINGLE_CLKSEL_DIV2_gc,
    div4 = TCA_SINGLE_CLKSEL_DIV4_gc,
    div8 = TCA_SINGLE_CLKSEL_DIV8_gc,
    div16 = TCA_SINGLE_CLKSEL_DIV16_gc,
    div64 = TCA_SINGLE_CLKSEL_DIV64_gc,
    div256 = TCA_SINGLE_CLKSEL_DIV256_gc,
    div1024 = TCA_SINGLE_CLKSEL_DIV1024_gc,
};

constexpr uint16_t tca_divisor(TcaClock c) {
    switch (c) {
        case TcaClock::div1: return 1;
        case TcaClock::div2: return 2;
        case TcaClock::div4: return 4;
        case TcaClock::div8: return 8;
        case TcaClock::div16: return 16;
        case TcaClock::div64: return 64;
        case TcaClock::div256: return 256;
        case TcaClock::div1024: return 1024;
    }
    return 1;
}

/// WGMODE (normal mode).
enum class TcaMode : uint8_t {
    normal = TCA_SINGLE_WGMODE_NORMAL_gc,             ///< count to PER, no waveform
    frequency = TCA_SINGLE_WGMODE_FRQ_gc,             ///< toggle WOn at CMPn match, period CMP0
    single_slope = TCA_SINGLE_WGMODE_SINGLESLOPE_gc,  ///< PWM: set at BOTTOM, clear at match
    dual_slope_top = TCA_SINGLE_WGMODE_DSTOP_gc,      ///< PWM up/down, OVF at TOP
    dual_slope_both = TCA_SINGLE_WGMODE_DSBOTH_gc,    ///< OVF at TOP and BOTTOM
    dual_slope_bottom = TCA_SINGLE_WGMODE_DSBOTTOM_gc,///< OVF at BOTTOM
};

/// EVACTA: what event input A does.
enum class TcaEventA : uint8_t {
    none = 0xFF,
    count_posedge = TCA_SINGLE_EVACTA_CNT_POSEDGE_gc,
    count_anyedge = TCA_SINGLE_EVACTA_CNT_ANYEDGE_gc,
    count_while_high = TCA_SINGLE_EVACTA_CNT_HIGHLVL_gc,
    direction = TCA_SINGLE_EVACTA_UPDOWN_gc,          ///< up while low, down while high
};

/// EVACTB: what event input B does.
enum class TcaEventB : uint8_t {
    none = 0xFF,
    direction = TCA_SINGLE_EVACTB_UPDOWN_gc,
    restart_posedge = TCA_SINGLE_EVACTB_RESTART_POSEDGE_gc,
    restart_anyedge = TCA_SINGLE_EVACTB_RESTART_ANYEDGE_gc,
    restart_while_high = TCA_SINGLE_EVACTB_RESTART_HIGHLVL_gc,
};

struct TcaConfig {
    TcaMode mode = TcaMode::normal;
    TcaClock clock = TcaClock::div1;
    uint16_t period = 0xFFFF;        ///< PER (TOP in every mode but FRQ, where CMP0 is)
    uint16_t compare0 = 0;
    uint16_t compare1 = 0;
    uint16_t compare2 = 0;
    uint8_t outputs = 0;             ///< CMPnEN bits 0..2: WOn on the pin (driven as output by init)
    char route = 0;                  ///< 'A'..'G': PORTMUX group; 0 = leave the route alone
    TcaEventA event_a = TcaEventA::none;
    TcaEventB event_b = TcaEventB::none;
    bool auto_lock_update = false;   ///< ALUPD: buffers land together once all are written
    bool count_down = false;         ///< DIR at start
    bool run_standby = false;
    bool debug_run = false;
};

/// PORTMUX code for "TCA n to port p", or route_absent (0xFF) when that
/// route does not exist on this package - the device header is the
/// authority (it defines exactly the codes each package routes: TCA0 ->
/// PORTG and TCA1 -> PORTE/PORTG on 64-pin parts only, no PORTB/PORTE
/// codes at all on 28/32-pin parts, TCA1 -> PORTA/PORTD on the AVR EA
/// alone). Two exceptions to the header: a DA (the die, device_tables.
/// hpp's erratum_da_tca1_alt23) gets no route for TCA1's PORTE and
/// PORTG, the ALT2/ALT3 that DS80000882C 2.11.1 says do not work; and
/// the 28/32-pin AVR EA gets none for TCA1's PORTB, whose code its header
/// keeps as "not connected to any pins" (the reset value: TCA1 there
/// drives no pin until routed). This and tca_wo_pin() are the route
/// table; tca_route() reads it whole.
constexpr uint8_t tca_route_code(uint8_t n, char p) {
    // The gates are the PORT instance macros (the route codes are
    // enumerators, not macros): a package routes a TCA to exactly the
    // ports it bonds, and PORTG doubles as the 64-pin marker (the
    // three-channel TCA1 -> PORTE exists on 64-pin parts only).
    if (n == 0) {
        switch (p) {
            case 'A': return PORTMUX_TCA0_PORTA_gc;
#ifdef PORTB
            case 'B': return PORTMUX_TCA0_PORTB_gc;
#endif
            case 'C': return PORTMUX_TCA0_PORTC_gc;
            case 'D': return PORTMUX_TCA0_PORTD_gc;
#ifdef PORTE
            case 'E': return PORTMUX_TCA0_PORTE_gc;
#endif
            case 'F': return PORTMUX_TCA0_PORTF_gc;
#ifdef PORTG
            case 'G': return PORTMUX_TCA0_PORTG_gc;
#endif
            default: return 0xFF;
        }
    }
#ifdef TCA1
    // The AVR EA's PORTA and PORTD routes (DS40002443A 17.3.7), on every
    // package of it; the device tables' codes, absent on the AVR DA/DB.
    if constexpr (tca1_route_porta != route_absent) {
        if (p == 'A') return tca1_route_porta;
    }
    if constexpr (tca1_route_portd != route_absent) {
        if (p == 'D') return tca1_route_portd;
    }
    // TCA1's PORTB and PORTC routes exist where PORTB does (the 48/64-pin
    // parts; on the 28/32-pin AVR EA, TCA1's PORTB code is "not
    // connected" and PORTC's is absent).
    switch (p) {
#ifdef PORTB
        case 'B': return PORTMUX_TCA1_PORTB_gc;
        case 'C': return PORTMUX_TCA1_PORTC_gc;
#endif
#ifdef PORTG
        case 'E': return erratum_da_tca1_alt23 ? 0xFF : static_cast<uint8_t>(PORTMUX_TCA1_PORTE_gc);
        case 'G': return erratum_da_tca1_alt23 ? 0xFF : static_cast<uint8_t>(PORTMUX_TCA1_PORTG_gc);
#endif
        default: return 0xFF;
    }
#else
    (void)p;
    return 0xFF;
#endif
}

/// The pin number of WO wo on TCA n's route to port p: pin wo, except
/// on TCA1's three-channel routes, WO0..2 on pins 4..6 - PORTC and PORTE
/// on the AVR DA/DB, PORTA, PORTC and PORTD on the AVR EA (DS40002443A
/// 17.3.7). Every other route carries six channels on pins 0..5. The
/// route's shape is this one expression (written out here rather than
/// through a helper: it sits on Tca::init's run-time path, where a call
/// layer changes what the compiler inlines); meaningful for a route that
/// exists (tca_route_code).
constexpr uint8_t tca_wo_pin(uint8_t n, char p, uint8_t wo) {
    return (n == 1 && (p == 'C' || p == 'E' ||
                       (tca1_route_porta != route_absent && (p == 'A' || p == 'D'))))
               ? static_cast<uint8_t>(4 + wo) : wo;
}

/// One TCA route on this package, read whole from the table above
/// (tca_route_code, tca_wo_pin): its code (route_absent where the package
/// has not got it), the pin WO0 sits on, and how many waveform outputs it
/// carries (0 for an absent route) - what the tasks' compile-time checks
/// ask.
struct TcaRoute {
    uint8_t code = route_absent;
    uint8_t first_pin = 0;
    uint8_t channels = 0;
};
constexpr TcaRoute tca_route(uint8_t n, char p) {
    const uint8_t code = tca_route_code(n, p);
    if (code == route_absent) return {};
    const uint8_t first = tca_wo_pin(n, p, 0);
    return {code, first, static_cast<uint8_t>(first == 0 ? 6 : 3)};
}

/// The port pin mask of a WO mask (bits 0..5) on that route.
constexpr uint8_t tca_pin_mask(uint8_t n, char p, uint8_t wo_mask) {
    uint8_t pins = 0;
    for (uint8_t wo = 0; wo < 6; ++wo) {
        if (wo_mask & (1u << wo)) pins |= static_cast<uint8_t>(1u << tca_wo_pin(n, p, wo));
    }
    return pins;
}

constexpr bool tca_config_valid(uint8_t n, const TcaConfig& c) {
    if (c.outputs > 7) return false;
    if (c.route != 0 && tca_route_code(n, c.route) == 0xFF) return false;
    return true;
}

/// The waveform-generator flags of one instance, as take_flags() returns them.
struct TcaFlags {
    bool ovf;
    bool cmp0;
    bool cmp1;
    bool cmp2;
};

// ---- the resource ---------------------------------------------------------------

template <uint8_t n>
class Tca {
    static_assert(n < tca_count, "no such TCA on this package (AVR DA/DB: TCA1 on 48/64-pin "
                                 "parts only; every AVR EA has it)");

public:
    Tca() = delete;

    static constexpr uint8_t index = n;

    /// The event vocabulary of this instance (evsys.hpp).
    using OvfEvent = EvTcaOvf<n>;                    ///< generator: overflow (normal) / LUNF (split)
    using HunfEvent = EvTcaHunf<n>;                  ///< generator: high-half underflow (split)
    template <uint8_t ch> using CmpEvent = EvTcaCmp<n, ch>;
    using EventA = EvTcaCntA<n>;                     ///< user: count / direction
    using EventB = EvTcaCntB<n>;                     ///< user: restart / direction

    // ---- configuration ----------------------------------------------------

    /// Compile-time form: the configuration checked and folded.
    template <TcaConfig cfg>
    static void init() {
        static_assert(tca_config_valid(n, cfg),
                      "TcaConfig: outputs is a 3-bit mask; the route must be one this "
                      "package's PORTMUX has (the device header lists its TCAROUTEA codes)");
        init(cfg);
    }

    /// Run-time form: disables, hard-resets (known state, normal mode),
    /// routes, drives the enabled outputs' pins, writes every knob,
    /// clears the flags, enables. Interrupts stay off. False, touching
    /// nothing, for an invalid configuration.
    static bool init(const TcaConfig& cfg) {
        if (!tca_config_valid(n, cfg)) return false;
        auto& t = single();
        reset();                                        // works from split mode too (CMDEN)
        if (cfg.route) route(cfg.route);
        if (cfg.outputs && cfg.route) {
            drive_outputs(cfg.route, cfg.outputs);
        }
        t.CTRLB = static_cast<uint8_t>(
            static_cast<uint8_t>(cfg.mode) |
            (cfg.auto_lock_update ? TCA_SINGLE_ALUPD_bm : 0) |
            static_cast<uint8_t>(cfg.outputs << 4));    // CMP0EN..CMP2EN = bits 4..6
        t.EVCTRL = static_cast<uint8_t>(
            (cfg.event_a != TcaEventA::none ? (static_cast<uint8_t>(cfg.event_a) | TCA_SINGLE_CNTAEI_bm) : 0) |
            (cfg.event_b != TcaEventB::none ? (static_cast<uint8_t>(cfg.event_b) | TCA_SINGLE_CNTBEI_bm) : 0));
        t.PER = cfg.period;
        t.CMP0 = cfg.compare0;
        t.CMP1 = cfg.compare1;
        t.CMP2 = cfg.compare2;
        t.CNT = 0;
        if (cfg.count_down) t.CTRLESET = TCA_SINGLE_DIR_bm;
        t.DBGCTRL = cfg.debug_run ? TCA_SINGLE_DBGRUN_bm : 0;
        t.INTFLAGS = TCA_SINGLE_OVF_bm | TCA_SINGLE_CMP0_bm | TCA_SINGLE_CMP1_bm | TCA_SINGLE_CMP2_bm;
        t.CTRLA = static_cast<uint8_t>(
            static_cast<uint8_t>(cfg.clock) |
            (cfg.run_standby ? TCA_SINGLE_RUNSTDBY_bm : 0) |
            TCA_SINGLE_ENABLE_bm);
        return true;
    }

    static void enable() { single().CTRLA |= TCA_SINGLE_ENABLE_bm; }
    static void disable() { single().CTRLA &= static_cast<uint8_t>(~TCA_SINGLE_ENABLE_bm); }

    /// Change the prescaler under a running timer (the count goes on).
    static void clock(TcaClock c) {
        auto& t = single();
        t.CTRLA = static_cast<uint8_t>((t.CTRLA & ~TCA_SINGLE_CLKSEL_gm) | static_cast<uint8_t>(c));
    }

    /// Split view's INTCTRL: set or clear the interrupt-enable bits in
    /// `bit` (a read-modify-write; the enable_lunf/hunf/lcmp verbs below).
    static void split_irq(uint8_t bit, bool on) {
        if (on) split().INTCTRL |= bit; else split().INTCTRL &= static_cast<uint8_t>(~bit);
    }

    /// PORTMUX: move the WO group to port p (no check: init() checks).
    static void route(char p) {
        constexpr uint8_t mask = tca_route_gm(n);
        PORTMUX.TCAROUTEA = static_cast<uint8_t>(
            (PORTMUX.TCAROUTEA & ~mask) | tca_route_code(n, p));
    }

    /// Disable + hard reset: the way into split mode (TcaPwm) or back.
    /// The command goes through the split view with CMDEN = both: in
    /// split mode a RESET without CMDEN is silently ignored (23.7.6),
    /// and the CMDEN bits are don't-care in normal mode - one write
    /// works from either side.
    static void reset() {
        split().CTRLA = 0;
        split().CTRLESET = static_cast<uint8_t>(static_cast<uint8_t>(TCA_SPLIT_CMD_RESET_gc) |
                                                static_cast<uint8_t>(TCA_SPLIT_CMDEN_BOTH_gc));
    }

    /// Hand the instance back: disabled and hard-reset (reset(): the
    /// RESET command sets every register of the instance to its initial
    /// value, 23.3.3.5 - normal mode, no waveform output, the interrupts
    /// off), the WO pins back to PORT inputs, and this instance's PORTMUX
    /// field at its reset value. The pins are read from the instance before
    /// the RESET, on the port its PORTMUX field routes it to: every WO whose
    /// compare output is enabled (CMPnEN in the normal view, LCMPnEN and
    /// HCMPnEN in the split view), and beside them the WOs in `wo_mask`
    /// (bits 0..5) - a task names those it drove as outputs whatever their
    /// enable now says (a WO the program muted with output<ch>(false) is
    /// still a PORT output). Setup context; a read-modify-write of
    /// PORTMUX.TCAROUTEA, as route() is.
    static void release(uint8_t wo_mask = 0) {
        const uint8_t field = static_cast<uint8_t>(PORTMUX.TCAROUTEA & tca_route_gm(n));
        const uint8_t ctrlb = single().CTRLB;
        const bool split_mode = (single().CTRLD & TCA_SINGLE_SPLITM_bm) != 0;
        const uint8_t enabled = split_mode
                                    ? static_cast<uint8_t>((ctrlb & 0x07u) | ((ctrlb >> 1) & 0x38u))
                                    : static_cast<uint8_t>((ctrlb >> 4) & 0x07u);
        reset();
        constexpr char ports[] = {'A', 'B', 'C', 'D', 'E', 'F', 'G'};
        for (const char p : ports) {
            const uint8_t code = tca_route_code(n, p);
            if (code != 0xFF && code == field) {
                port_of(p).DIRCLR = tca_pin_mask(n, p, static_cast<uint8_t>(enabled | wo_mask));
                break;
            }
        }
        PORTMUX.TCAROUTEA = static_cast<uint8_t>(PORTMUX.TCAROUTEA & ~tca_route_gm(n));
    }

    // ---- the counter ------------------------------------------------------

    static uint16_t count() { return single().CNT; }
    static void count(uint16_t v) { single().CNT = v; }
    static uint16_t period() { return single().PER; }
    /// Immediate (unbuffered) writes.
    static void period(uint16_t v) { single().PER = v; }
    template <uint8_t ch>
    static void compare(uint16_t v) { cmp_reg<ch>() = v; }
    template <uint8_t ch>
    static uint16_t compare() { return cmp_reg<ch>(); }
    /// Buffered writes: land at the UPDATE condition (glitch-free).
    static void period_buffered(uint16_t v) { single().PERBUF = v; }
    template <uint8_t ch>
    static void compare_buffered(uint16_t v) { cmpbuf<ch>() = v; }
    /// CTRLF buffer-valid flags: a buffered write still pending.
    static bool update_pending() { return (single().CTRLFCLR & (TCA_SINGLE_PERBV_bm | TCA_SINGLE_CMP0BV_bm | TCA_SINGLE_CMP1BV_bm | TCA_SINGLE_CMP2BV_bm)) != 0; }

    /// Enable/disable WOn on its pin at run time (CMPnEN).
    template <uint8_t ch>
    static void output(bool on) {
        static_assert(ch <= 2, "TCA compare channels: 0..2");
        constexpr uint8_t bit = static_cast<uint8_t>(TCA_SINGLE_CMP0EN_bm << ch);
        if (on) single().CTRLB |= bit; else single().CTRLB &= static_cast<uint8_t>(~bit);
    }

    /// CTRLC: WOn's output value - readable any time, writable only
    /// while the timer is disabled (23.5.3): the one handle to park a
    /// waveform pin high or low between runs. Toward the CCL the
    /// output bypasses CMPnEN: a parked value feeds a LUT too. The
    /// split-mode twins (LCMPnOV/HCMPnOV) are reachable via split().
    template <uint8_t ch>
    static void output_value(bool high) {
        static_assert(ch <= 2, "TCA compare channels: 0..2");
        constexpr uint8_t bit = static_cast<uint8_t>(TCA_SINGLE_CMP0OV_bm << ch);
        if (high) single().CTRLC |= bit; else single().CTRLC &= static_cast<uint8_t>(~bit);
    }
    template <uint8_t ch>
    static bool output_value() {
        static_assert(ch <= 2, "TCA compare channels: 0..2");
        return (single().CTRLC & static_cast<uint8_t>(TCA_SINGLE_CMP0OV_bm << ch)) != 0;
    }

    // ---- commands, direction ----------------------------------------------

    /// CNT = 0, all WO low, the period restarts (DIR back to up on the
    /// DB's A4/A5, DS80000915F 2.12.1, and on every DA, DS80000882C
    /// 2.11.2; kept on the AVR EA).
    static void restart() { single().CTRLESET = TCA_SINGLE_CMD_RESTART_gc; }
    /// Force the buffer copy now (ignores LUPD).
    static void update() { single().CTRLESET = TCA_SINGLE_CMD_UPDATE_gc; }
    static void direction_down(bool down) {
        if (down) single().CTRLESET = TCA_SINGLE_DIR_bm; else single().CTRLECLR = TCA_SINGLE_DIR_bm;
    }
    static bool counting_down() { return (single().CTRLECLR & TCA_SINGLE_DIR_bm) != 0; }
    /// LUPD: hold the buffered values back until released.
    static void lock_update(bool lock) {
        if (lock) single().CTRLESET = TCA_SINGLE_LUPD_bm; else single().CTRLECLR = TCA_SINGLE_LUPD_bm;
    }

    // ---- flags and interrupts ---------------------------------------------

    static bool ovf_flag() { return (single().INTFLAGS & TCA_SINGLE_OVF_bm) != 0; }
    template <uint8_t ch>
    static bool cmp_flag() { return (single().INTFLAGS & cmp_bit<ch>()) != 0; }
    static void clear_ovf() { single().INTFLAGS = TCA_SINGLE_OVF_bm; }
    template <uint8_t ch>
    static void clear_cmp() { single().INTFLAGS = cmp_bit<ch>(); }

    static void enable_ovf_interrupt(bool on) { irq(TCA_SINGLE_OVF_bm, on); }
    template <uint8_t ch>
    static void enable_cmp_interrupt(bool on) { irq(cmp_bit<ch>(), on); }

    /// ISR bodies: one vector per flag (TCAn_OVF_vect, TCAn_CMPm_vect).
    [[gnu::always_inline]] static void ovf() { clear_ovf(); }
    template <uint8_t ch>
    [[gnu::always_inline]] static void cmp() { clear_cmp<ch>(); }
    /// All four at once, cleared (for a handler that polls).
    static TcaFlags take_flags() {
        const uint8_t f = single().INTFLAGS;
        single().INTFLAGS = f;
        return {(f & TCA_SINGLE_OVF_bm) != 0, (f & TCA_SINGLE_CMP0_bm) != 0,
                (f & TCA_SINGLE_CMP1_bm) != 0, (f & TCA_SINGLE_CMP2_bm) != 0};
    }

    // ---- split-mode flags and interrupts (23.7.7 / 23.7.8) ----------------
    // The low half underflow shares the OVF vector (TCAn_OVF_vect =
    // LUNF), the high half has its own (TCAn_HUNF_vect); the LCMPn
    // flags share the CMPn vectors. Only the low half has compare
    // interrupts in split mode.

    static bool lunf_flag() { return (split().INTFLAGS & TCA_SPLIT_LUNF_bm) != 0; }
    static bool hunf_flag() { return (split().INTFLAGS & TCA_SPLIT_HUNF_bm) != 0; }
    template <uint8_t ch>
    static bool lcmp_flag() {
        static_assert(ch <= 2, "split low-half compare channels: 0..2");
        return (split().INTFLAGS & static_cast<uint8_t>(TCA_SPLIT_LCMP0_bm << ch)) != 0;
    }
    static void clear_lunf() { split().INTFLAGS = TCA_SPLIT_LUNF_bm; }
    static void clear_hunf() { split().INTFLAGS = TCA_SPLIT_HUNF_bm; }
    template <uint8_t ch>
    static void clear_lcmp() { split().INTFLAGS = static_cast<uint8_t>(TCA_SPLIT_LCMP0_bm << ch); }

    static void enable_lunf_interrupt(bool on) { split_irq(TCA_SPLIT_LUNF_bm, on); }
    static void enable_hunf_interrupt(bool on) { split_irq(TCA_SPLIT_HUNF_bm, on); }
    template <uint8_t ch>
    static void enable_lcmp_interrupt(bool on) {
        static_assert(ch <= 2, "split low-half compare channels: 0..2");
        split_irq(static_cast<uint8_t>(TCA_SPLIT_LCMP0_bm << ch), on);
    }

    /// Split-mode ISR bodies (vectors as above).
    [[gnu::always_inline]] static void lunf() { clear_lunf(); }
    [[gnu::always_inline]] static void hunf() { clear_hunf(); }
    template <uint8_t ch>
    [[gnu::always_inline]] static void lcmp() { clear_lcmp<ch>(); }

    // ---- events -----------------------------------------------------------

    /// Event input A / B from channel ch; the action is in the config.
    template <uint8_t ch>
    static void event_a_on(EventChannel<ch> c) { EventA::listen(c); }
    template <uint8_t ch>
    static void event_b_on(EventChannel<ch> c) { EventB::listen(c); }

    // ---- the register views -----------------------------------------------

    static constexpr TCA_SINGLE_t& single() {
        if constexpr (n == 0) return TCA0.SINGLE;
#ifdef TCA1
        else return TCA1.SINGLE;
#endif
    }
    static constexpr TCA_SPLIT_t& split() {
        if constexpr (n == 0) return TCA0.SPLIT;
#ifdef TCA1
        else return TCA1.SPLIT;
#endif
    }

    /// Drive the pins of the WO channels in `mask` (bits 0..5) on port p
    /// as outputs, low (the route's pin numbering applied).
    static void drive_outputs(char p, uint8_t mask) {
        const uint8_t pins = tca_pin_mask(n, p, mask);
        volatile PORT_t& port = port_of(p);
        port.OUTCLR = pins;
        port.DIRSET = pins;
    }

    static constexpr volatile PORT_t& port_of(char p) { return port_by_letter(p); }

private:
    template <uint8_t ch>
    static constexpr uint8_t cmp_bit() {
        static_assert(ch <= 2, "TCA compare channels: 0..2");
        return static_cast<uint8_t>(TCA_SINGLE_CMP0_bm << ch);
    }
    template <uint8_t ch>
    static volatile uint16_t& cmp_reg() {
        static_assert(ch <= 2, "TCA compare channels: 0..2");
        return (&single().CMP0)[ch];
    }
    template <uint8_t ch>
    static volatile uint16_t& cmpbuf() {
        static_assert(ch <= 2, "TCA compare channels: 0..2");
        return (&single().CMP0BUF)[ch];
    }
    static void irq(uint8_t bit, bool on) {
        if (on) single().INTCTRL |= bit; else single().INTCTRL &= static_cast<uint8_t>(~bit);
    }
};

// ---- tasks ----------------------------------------------------------------------

/// The smallest prescaler at which `ticks_at_div1` fits in 16 bits (as
/// a TOP, i.e. ticks <= 65536), and the count at that prescaler.
struct TcaTiming {
    TcaClock clock;
    uint32_t ticks;        ///< 0 when it fits at no prescaler
};
constexpr TcaTiming tca_timing(uint64_t ticks_at_div1) {
    constexpr TcaClock divs[] = {TcaClock::div1, TcaClock::div2, TcaClock::div4, TcaClock::div8,
                                 TcaClock::div16, TcaClock::div64, TcaClock::div256, TcaClock::div1024};
    for (TcaClock d : divs) {
        const uint64_t t = (ticks_at_div1 + tca_divisor(d) - 1) / tca_divisor(d);
        if (t >= 1 && t <= 0x10000u) return {d, static_cast<uint32_t>(t)};
    }
    return {TcaClock::div1, 0};
}
/// Period of `hz` in ticks at CLK_PER, rounded to nearest.
constexpr uint64_t tca_period_ticks(uint32_t clk_per_hz, uint32_t hz) {
    return hz ? (static_cast<uint64_t>(clk_per_hz) + hz / 2) / hz : 0;
}

/// TcaPwm<n, port>: TCA n in split mode as six independent 8-bit PWM
/// channels, WO0..WO5 on pins 0..5 of one port. Both halves in single-
/// slope PWM with PER = 255, one shared prescaler: f = CLK_PER / N / 256
/// (24 MHz, div16 -> ~5.9 kHz: no flicker, no whine). The compare
/// hardware has no clean 0 % / 100 % in split mode (CMP = 0 still gives
/// one clock of output, CMP = PER leaves one clock off), so duty 0 and
/// 255 disable the channel's waveform and drive the pin from PORT.OUT -
/// DxCore's policy. Active-high (common-cathode LED); Pin::invert(true)
/// for active-low loads. Six channels or nothing: the partial routes
/// (TCA1's three-channel ones, on PORTC among others) are not offered.
/// Not a ClockUser: the frequency follows CLK_PER and a LED does not
/// care - an app that does can call clock() itself. Channel<ch> is the
/// PwmChannel type (max 255) that generic actuators (RgbLamp) take.
///
///   using Bar = brio::TcaPwm<0, 'C'>;   // TCA0 -> PC0..PC5
///   Bar::init();                       // split mode, div16, all six dark
///   Bar::duty<2>(64);                  // PC2 at 25 %
template <uint8_t n, char PortLetter>
class TcaPwm {
    using R = Tca<n>;
    static_assert(tca_route(n, PortLetter).channels == 6,
                  "TcaPwm needs a six-channel route: any route of this package except "
                  "TCA1's three-channel ones (PORTC/PORTE on the AVR DA/DB, PORTA/PORTC/"
                  "PORTD on the AVR EA: WO0..2 on pins 4..6). Caveat: TCA0 -> PORTE on "
                  "48-pin parts has only PE0..PE3 bonded (WO4/5 land nowhere)");

public:
    TcaPwm() = delete;

    static constexpr uint8_t channels = 6;

    /// Route the timer to the port, enter split mode with PER = 255 on
    /// both halves, all six channels at duty 0 (compare outputs off,
    /// CTRLB = 0, so PORT drives the pins), pins as outputs driven low,
    /// counter running from the chosen prescaler. Setup context; no
    /// interrupt enabled.
    static void init(TcaClock clock = TcaClock::div16) {
        R::reset();                                     // known state (also clears CTRLD)
        R::route(PortLetter);
        auto& t = R::split();
        t.CTRLD = TCA_SPLIT_SPLITM_bm;
        t.LPER = 255;
        t.HPER = 255;
        t.LCMP0 = 0; t.LCMP1 = 0; t.LCMP2 = 0;
        t.HCMP0 = 0; t.HCMP1 = 0; t.HCMP2 = 0;
        R::drive_outputs(PortLetter, 0x3F);            // duty 0 = pins low, outputs
        t.CTRLB = 0;                                   // endpoints policy: all off = PORT.OUT
        t.CTRLA = static_cast<uint8_t>(static_cast<uint8_t>(clock) | TCA_SPLIT_ENABLE_bm);
    }

    /// Change the shared prescaler (all six frequencies move).
    static void clock(TcaClock c) {
        auto& t = R::split();
        t.CTRLA = static_cast<uint8_t>((t.CTRLA & ~TCA_SPLIT_CLKSEL_gm) | static_cast<uint8_t>(c));
    }

    /// Set channel ch (WO0..WO5 = pin 0..5) to value/256 duty.
    /// 0 and 255 leave the waveform and drive the pin from PORT.OUT.
    /// A read-modify-write of CTRLB and one store: one context per
    /// instance.
    template <uint8_t ch>
    static void duty(uint8_t value) {
        static_assert(ch < channels, "TCA split mode has six channels, WO0..WO5");
        auto& t = R::split();
        volatile PORT_t& port = R::port_of(PortLetter);
        if (value == 0) {
            t.CTRLB &= static_cast<uint8_t>(~cmp_enable_bit<ch>());
            port.OUTCLR = static_cast<uint8_t>(1u << ch);
        } else if (value == 255) {
            t.CTRLB &= static_cast<uint8_t>(~cmp_enable_bit<ch>());
            port.OUTSET = static_cast<uint8_t>(1u << ch);
        } else {
            cmp<ch>() = value;
            t.CTRLB |= cmp_enable_bit<ch>();
        }
    }

    /// Channel ch as a PwmChannel type (max 255).
    template <uint8_t ch>
    struct Channel {
        static_assert(ch < channels, "TCA split mode has six channels, WO0..WO5");
        static constexpr uint16_t max = 255;
        static void duty(uint16_t v) { TcaPwm::duty<ch>(static_cast<uint8_t>(v)); }
    };
    static_assert(PwmChannel<Channel<0>>);

private:
    // Split-mode compare registers interleave: LCMP0, HCMP0, LCMP1, HCMP1,
    // LCMP2, HCMP2. WO0-2 -> LCMPn, WO3-5 -> HCMPn.
    template <uint8_t ch>
    static volatile uint8_t& cmp() {
        if constexpr (ch < 3) return (&R::split().LCMP0)[2 * ch];
        else return (&R::split().HCMP0)[2 * (ch - 3)];
    }
    // CTRLB: LCMP0EN..LCMP2EN = bits 0-2, HCMP0EN..HCMP2EN = bits 4-6.
    template <uint8_t ch>
    static constexpr uint8_t cmp_enable_bit() {
        return ch < 3 ? static_cast<uint8_t>(1u << ch) : static_cast<uint8_t>(1u << (ch + 1));
    }
};

/// TcaPwm16<n, port, steps>: three 16-bit PWM channels (WO0..2) of a
/// shared period of `steps` ticks (PER = steps - 1, f = CLK_PER / N /
/// steps, resolution log2(steps) bits) in single-slope mode, duty
/// written buffered (lands at BOTTOM: glitch-free) with the hardware's
/// clean endpoints: 0 = static low, steps = static high (CMP > TOP).
/// Channel<ch> is a PwmChannel with max = steps. Not a ClockUser (as
/// TcaPwm). A servo at 50 Hz: steps 60000 at div8 from 24 MHz.
template <uint8_t n, char PortLetter, uint16_t steps = 0xFFFF>
class TcaPwm16 {
    using R = Tca<n>;
    static_assert(steps >= 4, "TcaPwm16: at least two bits of resolution (steps >= 4)");
    static_assert(tca_route_code(n, PortLetter) != 0xFF, "TcaPwm16: no such TCA route");

public:
    TcaPwm16() = delete;

    static constexpr uint16_t max = steps;

    /// outputs: WO0..2 mask; all start at duty 0 (static low).
    static void init(TcaClock clock = TcaClock::div1, uint8_t outputs = 0x07) {
        R::init({.mode = TcaMode::single_slope, .clock = clock,
                 .period = static_cast<uint16_t>(steps - 1),
                 .outputs = static_cast<uint8_t>(outputs & 0x07), .route = PortLetter});
    }
    static void clock(TcaClock c) { R::clock(c); }

    template <uint8_t ch>
    static void duty(uint16_t v) {
        static_assert(ch <= 2, "TcaPwm16: WO0..WO2");
        R::template compare_buffered<ch>(v >= steps ? static_cast<uint16_t>(steps) : v);
    }

    template <uint8_t ch>
    struct Channel {
        static constexpr uint16_t max = steps;
        static void duty(uint16_t v) { TcaPwm16::duty<ch>(v); }
    };
    static_assert(PwmChannel<Channel<0>>);
};

/// TcaPwmCentered<n, port, steps>: three 16-bit center-aligned PWM
/// channels (WO0..2) in dual-slope mode. The counter runs 0 -> steps
/// -> 0; WOn is set at the match while counting down and cleared at
/// the match while counting up, so the pulse is symmetric around
/// BOTTOM: changing the duty moves both edges and the pulse centre
/// stands still (f = CLK_PER / N / (2 steps), duty = v / steps, width
/// = 2 v ticks of the timer clock). The OVF event is this task's
/// point: `EventAt` places it at the centre of the pulse (bottom),
/// the centre of the low time (top), or both - the electrically
/// quiet instants, made to pace an ADC with no CPU (EvTcaOvf ->
/// EvAdc0Start: the AnalogSampler's hardware pace measuring a
/// PWM-driven load away from its switching edges). Duty writes are
/// buffered (land at BOTTOM, glitch-free); the endpoints leave the
/// waveform and drive the pin from PORT, like TcaPwm. Only channels
/// in init's `outputs` mask have their pins driven. Ratiometric -
/// not a ClockUser: the duty survives a clock change, the frequency
/// follows CLK_PER. Works on TCA1's three-channel routes too (WO0..2
/// on pins 4..6).
template <uint8_t n, char PortLetter, uint16_t steps = 0xFFFF>
class TcaPwmCentered {
    using R = Tca<n>;
    static_assert(steps >= 4, "TcaPwmCentered: at least two bits of resolution (steps >= 4)");
    static_assert(tca_route_code(n, PortLetter) != 0xFF,
                  "TcaPwmCentered: no such TCA route on this package");

public:
    TcaPwmCentered() = delete;

    static constexpr uint16_t max = steps;

    /// Where the OVF interrupt/event falls in the period.
    enum class EventAt : uint8_t { top, both, bottom };

    static bool init(TcaClock clock = TcaClock::div1, uint8_t outputs = 0x01,
                     EventAt event_at = EventAt::bottom) {
        const TcaMode m = event_at == EventAt::top    ? TcaMode::dual_slope_top
                        : event_at == EventAt::both   ? TcaMode::dual_slope_both
                                                      : TcaMode::dual_slope_bottom;
        return R::init({.mode = m, .clock = clock, .period = steps,
                        .outputs = static_cast<uint8_t>(outputs & 0x7),
                        .route = PortLetter});
    }

    /// Change the shared prescaler (all frequencies move, duties hold).
    static void clock(TcaClock c) { R::clock(c); }

    /// Duty v/steps on WOn, buffered; 0 and max leave the waveform and
    /// drive the pin from PORT (clean rails).
    template <uint8_t ch>
    static void duty(uint16_t v) {
        static_assert(ch <= 2, "TCA compare channels: 0..2");
        volatile PORT_t& port = R::port_of(PortLetter);
        constexpr uint8_t pin = static_cast<uint8_t>(1u << tca_wo_pin(n, PortLetter, ch));
        if (v == 0) {
            R::template output<ch>(false);
            port.OUTCLR = pin;
        } else if (v >= max) {
            R::template output<ch>(false);
            port.OUTSET = pin;
        } else {
            R::template compare_buffered<ch>(v);
            R::template output<ch>(true);
        }
    }

    /// Channel ch as a PwmChannel type (max = steps).
    template <uint8_t ch>
    struct Channel {
        static constexpr uint16_t max = steps;
        static void duty(uint16_t v) { TcaPwmCentered::duty<ch>(v); }
    };
    static_assert(PwmChannel<Channel<0>>);
};

namespace detail {
/// A 16-bit register of a TCA stored with interrupts masked for its two
/// byte stores: they go through the instance's one TEMP register (23.5.13),
/// and the header's rule lets ANY interrupt handler make a 16-bit access of
/// the instance, so holding off the instance's own vectors (INTCTRL) would
/// not protect TEMP. Masked from the CLI to the end of the OUT that puts
/// SREG back: two STS of two cycles (DS40002198B 6.117, table 6-117,
/// AVRxt) and the OUT, five cycles; the value is computed before.
[[gnu::always_inline]] inline void tca_store16(volatile uint16_t& r, uint16_t v) {
    const uint8_t sreg = SREG;
    cli();
    r = v;
    SREG = sreg;
}

/// The compare output enables of the normal view's CTRLB (CMP0EN..CMP2EN):
/// a run-time switch (Tca::output<ch>()), as ENABLE is.
inline constexpr uint8_t tca_cmpen_gm =
    static_cast<uint8_t>(TCA_SINGLE_CMP0EN_bm | TCA_SINGLE_CMP1EN_bm | TCA_SINGLE_CMP2EN_bm);

/// Whether TCA n, in its normal (16-bit) view, still holds the words a
/// clocked task's init() and commit() write: CTRLB's waveform mode and
/// ALUPD, the prescaler (CTRLA's CLKSEL), and the split mode off (CTRLD).
/// What the program pauses a task with is not asked, so a task paused is
/// still the task's and follows the round: ENABLE, the compare output
/// enables (output<ch>(), which mutes a WO and leaves the count running),
/// the interrupt enables; nor are CTRLC's parked levels, the flags and the
/// count. 8-bit reads only. Main context.
template <uint8_t n>
bool tca_holds(uint8_t ctrlb, TcaClock clock) {
    auto& t = Tca<n>::single();
    return (t.CTRLD & TCA_SINGLE_SPLITM_bm) == 0 &&
           (t.CTRLB & static_cast<uint8_t>(~tca_cmpen_gm)) == static_cast<uint8_t>(ctrlb & ~tca_cmpen_gm) &&
           (t.CTRLA & TCA_SINGLE_CLKSEL_gm) == static_cast<uint8_t>(clock);
}
} // namespace detail

/// FrequencyGenerator<n, port>: a square wave of a frequency on WO0
/// (pin 0 of the route), FRQ mode: f = CLK_PER / (2 N (CMP0 + 1)) - the
/// prescaler is the smallest that fits, the frequency is rounded to the
/// nearest achievable (actual_hz() tells). A ClockUser: commit() keeps
/// the frequency on a clock change, and prepare() refuses a clock at
/// which no prescaler makes it. set_hz() under a running output is
/// buffered (lands at the next toggle).
template <uint8_t n, char PortLetter>
class FrequencyGenerator {
    using R = Tca<n>;
    static_assert(tca_route_code(n, PortLetter) != 0xFF, "FrequencyGenerator: no such TCA route");

public:
    FrequencyGenerator() = delete;

    template <typename Clock>
    static bool init(Clock clock, uint32_t hz) {
        static_assert(clock_follows<Clock, FrequencyGenerator>(),
                      "FrequencyGenerator on a DynamicClock that does not list it: the frequency would drift");
        clk_per_ = clock_hz(clock);
        const TcaTiming w = timing(clk_per_, hz);
        if (w.ticks == 0) return false;
        hz_ = hz;
        div_ = w.clock;
        ticks_ = w.ticks;
        R::init({.mode = TcaMode::frequency, .clock = w.clock,
                 .compare0 = static_cast<uint16_t>(w.ticks - 1), .outputs = 0x01, .route = PortLetter});
        return true;
    }
    /// A new frequency under a running output: the prescaler may change
    /// (immediate) and CMP0 is buffered.
    static bool set_hz(uint32_t hz) {
        const TcaTiming w = timing(clk_per_, hz);
        if (w.ticks == 0) return false;
        hz_ = hz;
        div_ = w.clock;
        ticks_ = w.ticks;
        R::clock(w.clock);
        R::template compare_buffered<0>(static_cast<uint16_t>(w.ticks - 1));
        return true;
    }
    /// ClockUser (util/clock.hpp). serves() is true for every rate (the
    /// frequency is a run-time figure). Only a generator that owns its timer
    /// has anything to follow: one started, not released, whose TCA still
    /// holds the frequency mode at the prescaler the generator last chose
    /// (detail::tca_holds) - a timer the program has handed to another
    /// driver, or reprogrammed through the resource, is the program's: a
    /// round neither asks the generator nor writes the timer, and the commit
    /// that finds it so drops the frequency (a new init() takes it back). A
    /// wave the program muted with output<0>(false), or stopped, is still the
    /// generator's and follows. Another driver running the same TCA in the
    /// frequency mode at the same prescaler is taken for the generator: CMP0,
    /// the one register left to tell them apart, reads back its old value
    /// after a buffered change the wave already follows (actual_hz()), so it
    /// is not asked. prepare() answers `ready` for a generator that owns
    /// nothing, `cannot` when no prescaler and compare make the frequency at
    /// `clk_per_hz` - above CLK_PER, the half period rounds to no tick
    /// (init()'s refusal) - and `ready` otherwise, nothing being in flight in
    /// a free-running wave. commit() keeps the frequency on the new CLK_PER
    /// (the prescaler and the buffered compare: a stopped generator stays
    /// stopped); at a rate prepare() would refuse it writes no register, and
    /// the rate kept for actual_hz() is the new CLK_PER's all the same, so
    /// actual_hz() tells what the kept registers now make; fail_over()
    /// answers false there. Main context; none waits.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t clk_per_hz) {
        if (!owns()) return ClockReady::ready;
        return timing(clk_per_hz, hz_).ticks != 0 ? ClockReady::ready : ClockReady::cannot;
    }
    static void commit(uint32_t clk_per_hz) {
        if (!owns()) {
            hz_ = 0;                         // not the generator's: the figure dropped, no register touched
            return;
        }
        clk_per_ = clk_per_hz;               // what the wave is counted from, whatever follows
        const TcaTiming w = timing(clk_per_hz, hz_);
        if (w.ticks == 0) return;
        // set_hz()'s stores, the figures computed first: the prescaler, then
        // CMP0BUF - a 16-bit store through the instance's TEMP register
        // (23.5.13) that ANY handler may use (the header's rule), so masked
        // (detail::tca_store16(): five cycles), as Heartbeat::reload().
        div_ = w.clock;
        ticks_ = w.ticks;
        R::clock(w.clock);
        detail::tca_store16(R::single().CMP0BUF, static_cast<uint16_t>(w.ticks - 1));
    }
    static bool fail_over(uint32_t clk_per_hz) {
        const bool follows = prepare(clk_per_hz) != ClockReady::cannot;
        commit(clk_per_hz);
        return follows;
    }
    /// The frequency really produced (prescaler and rounding applied) -
    /// from the values set, not read back: in FRQ mode CMP0 keeps
    /// reading the old value after a buffered change the output already
    /// follows (bench).
    static uint32_t actual_hz() {
        return clk_per_ / (2u * tca_divisor(div_) * (ticks_));
    }
    static void stop() { R::disable(); }
    static void start() { R::enable(); }
    /// Stop the wave and hand the timer back (Tca::release(): WO0's pin a
    /// PORT input again, the route at its reset value), the frequency
    /// forgotten: a round neither asks the generator nor writes the timer
    /// until the next init(). Setup context.
    static void release() {
        hz_ = 0;
        R::release(0x01);
    }

private:
    /// The timer is the generator's: a frequency kept, and the TCA holding
    /// the frequency mode at the prescaler last chosen (CMP0EN not asked).
    static bool owns() {
        return hz_ != 0 &&
               detail::tca_holds<n>(static_cast<uint8_t>(static_cast<uint8_t>(TcaMode::frequency) |
                                                         TCA_SINGLE_CMP0EN_bm),
                                    div_);
    }
    /// Half periods in CLK_PER ticks: CLK_PER / (2 hz).
    static constexpr TcaTiming timing(uint32_t clk_per_hz, uint32_t hz) {
        if (hz == 0) return {TcaClock::div1, 0};
        return tca_timing((static_cast<uint64_t>(clk_per_hz) + hz) / (2ull * hz));
    }
    static inline uint32_t clk_per_ = 0;
    static inline uint32_t hz_ = 0;
    static inline TcaClock div_ = TcaClock::div1;
    static inline uint32_t ticks_ = 1;
};

/// Heartbeat<n, port>: a period at a rate with an OVF interrupt/event at
/// each start, plus up to three pulses (WO0..2, single-slope: high
/// from BOTTOM for the width pulse_us<ch>(us) sets) that mark moments
/// inside the period - the shape of a synchronized sequence (fire a one-shot
/// here, sample there, the OVF event clocks the rest). A ClockUser:
/// commit() keeps the rate; the pulses are re-derived from their
/// microseconds; prepare() refuses a clock at which no prescaler makes
/// the period. ISR body: beat() clears OVF.
template <uint8_t n, char PortLetter>
class Heartbeat {
    using R = Tca<n>;
    static_assert(tca_route_code(n, PortLetter) != 0xFF, "Heartbeat: no such TCA route");

public:
    Heartbeat() = delete;

    /// `hz` beats per second; outputs: WO mask for the pulses (their
    /// widths start at 0 = static low, whatever an earlier init() and
    /// pulse_us() left: an init() is a configuration whole, and a width
    /// kept from another use of the timer would be state the call does not
    /// show). False if the period fits no prescaler (below 0.36 Hz at 24
    /// MHz).
    template <typename Clock>
    static bool init(Clock clock, uint32_t hz, uint8_t outputs = 0, bool interrupt = true) {
        static_assert(clock_follows<Clock, Heartbeat>(),
                      "Heartbeat on a DynamicClock that does not list it: the rate would drift");
        if constexpr (!Clock::is_static) {
            // A refused rate leaves the task following what still runs
            // (or nothing): the figures are put back as they were.
            const uint32_t was_clk = clk_per_;
            const uint32_t was_hz = hz_;
            const uint8_t was_outputs = outputs_;
            const uint32_t was_pulse[3] = {pulse_us_[0], pulse_us_[1], pulse_us_[2]};
            clk_per_ = clock_hz(clock);
            hz_ = hz;
            outputs_ = outputs & 0x07;
            clear_pulses();
            if (!set()) {
                clk_per_ = was_clk;
                hz_ = was_hz;
                outputs_ = was_outputs;
                pulse_us_[0] = was_pulse[0];
                pulse_us_[1] = was_pulse[1];
                pulse_us_[2] = was_pulse[2];
                return false;
            }
            per_ = top_at(clk_per_);
            R::enable_ovf_interrupt(interrupt);
            return true;
        }
        clk_per_ = clock_hz(clock);
        hz_ = hz;
        outputs_ = outputs & 0x07;
        clear_pulses();
        if (!set()) return false;
        R::enable_ovf_interrupt(interrupt);
        return true;
    }
    /// Pulse on WOch for `us` microseconds from the start of each period
    /// (buffered: from the next period; clipped to the period).
    template <uint8_t ch>
    static void pulse_us(uint32_t us) {
        pulse_us_[ch] = us;
        R::template compare_buffered<ch>(ticks_for(us, R::period()));
    }
    /// ClockUser (util/clock.hpp). serves() is true for every rate (the rate
    /// is a run-time figure). Only a task that owns its timer has anything to
    /// follow: one started under this clock, not released, whose TCA still
    /// holds the single-slope mode, the prescaler and the period (PER) the
    /// task last wrote (detail::tca_holds and PER) - a timer the program has
    /// handed to another driver, or reprogrammed through the resource, is the
    /// program's: a round neither asks the task nor writes the timer, and the
    /// commit that finds it so drops the rate (a new init() takes it back). A
    /// pulse the program muted with output<ch>(false), or a timer it stopped,
    /// is still the task's: the beat follows, and the pulse stays muted.
    /// prepare() answers `ready` for a task that owns nothing, `cannot` when
    /// no prescaler makes the period at `clk_per_hz` (init()'s refusal),
    /// `ready` otherwise. commit() re-derives the period and the pulses and
    /// writes them in place, running or stopped (reload()): CNT at 0, CLKSEL,
    /// PER and CMP0..2 with their buffers, and nothing else - a stopped timer
    /// stays stopped, and the compare output enables, CTRLC (the parked WO
    /// levels, 23.5.3), INTCTRL, the flags and the pins stay as found. At a
    /// rate prepare() would refuse it writes no register, and the rate kept
    /// for tick_hz() and pulse_us() is the new CLK_PER's all the same, so
    /// both tell what the kept registers now make; fail_over() answers false
    /// there. Main context; none waits, and the ownership test masks
    /// interrupts for seven cycles (owns()).
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t clk_per_hz) {
        if (!owns()) return ClockReady::ready;
        return fits(clk_per_hz) ? ClockReady::ready : ClockReady::cannot;
    }
    static void commit(uint32_t clk_per_hz) {
        if (!owns()) {
            hz_ = 0;                         // not the task's: the figure dropped, no register touched
            return;
        }
        clk_per_ = clk_per_hz;               // what the period is counted from, whatever follows
        if (!fits(clk_per_hz)) return;
        reload();                            // running or stopped: in place, nothing else written
        per_ = top_at(clk_per_);
    }
    static bool fail_over(uint32_t clk_per_hz) {
        const bool follows = prepare(clk_per_hz) != ClockReady::cannot;
        commit(clk_per_hz);
        return follows;
    }
    [[gnu::always_inline]] static void beat() { R::clear_ovf(); }
    static uint32_t tick_hz() { return clk_per_ / tca_divisor(div_); }
    /// Stop the period and hand the timer back (Tca::release(): the pulse
    /// outputs' pins PORT inputs again, the route at its reset value, the
    /// OVF interrupt off), the rate and the pulse widths forgotten: a round
    /// neither asks the task nor writes the timer until the next init().
    /// Setup context.
    static void release() {
        const uint8_t o = outputs_;
        hz_ = 0;
        outputs_ = 0;
        clear_pulses();
        R::release(o);
    }

private:
    static void clear_pulses() {
        pulse_us_[0] = 0;
        pulse_us_[1] = 0;
        pulse_us_[2] = 0;
    }
    /// The timer is the task's: a rate kept, and the TCA holding the
    /// single-slope mode, at the prescaler and the period last written (the
    /// compare output enables are the program's run-time switch: not
    /// asked). PER goes through the instance's TEMP register (8.10.3), so
    /// its two loads run with interrupts masked - seven cycles from the CLI
    /// to the end of the OUT that puts SREG back: two LDS of three cycles on
    /// the AVRxt core and the OUT (DS40002198B 6.70) - against an interrupt
    /// handler of a new owner reading a 16-bit register of the instance.
    static bool owns() {
        if (hz_ == 0 ||
            !detail::tca_holds<n>(static_cast<uint8_t>(static_cast<uint8_t>(TcaMode::single_slope) |
                                                       static_cast<uint8_t>(outputs_ << 4)),
                                  div_)) {
            return false;
        }
        const uint8_t sreg = SREG;
        cli();
        const uint16_t per = R::single().PER;
        SREG = sreg;
        return per == per_;
    }
    /// The TOP set() and reload() write at `clk_per_hz` (the period
    /// fits there: fits()).
    static uint16_t top_at(uint32_t clk_per_hz) {
        return static_cast<uint16_t>(tca_timing(tca_period_ticks(clk_per_hz, hz_)).ticks - 1u);
    }
    /// set()'s test alone (tca_timing, init()'s solver) at `clk_per_hz`:
    /// does the period fit a prescaler there?
    static bool fits(uint32_t clk_per_hz) {
        return tca_timing(tca_period_ticks(clk_per_hz, hz_)).ticks != 0;
    }
    /// commit()'s write: set()'s rate-dependent values written in place,
    /// with no RESET, no ENABLE and nothing else - CLKSEL (CTRLA's
    /// prescaler alone, ENABLE as found: the prescaler changes under a
    /// running timer, 23.5.1), PER and CMP0..2 each with its buffer, the
    /// buffer first (an UPDATE between the two then loads the new value, not
    /// an older one a pulse_us() left valid), then CNT at 0 last: the phase
    /// restarts as init() leaves it, and a count that stood above the new
    /// PER when PER was written (it would run on to MAX, 23.3.3.3) is cut by
    /// that store some thirty cycles later. None of these is locked while
    /// the TCA runs or is disabled (23.5.1, 23.5.14 to 23.5.18), so the
    /// mode, the compare output enables, CTRLC's parked levels, the event
    /// actions, the direction, INTCTRL, the flags and the pins stay as the
    /// program left them. Every figure is computed first; the nine 16-bit
    /// stores then go through the instance's one TEMP register (23.5.13),
    /// which the header's rule lets ANY interrupt handler use, so each is
    /// made with interrupts masked (detail::tca_store16(): five cycles a
    /// store). Restarting the phase cuts the beat in progress: a pulse high
    /// at the commit runs up to its width again from the new BOTTOM, and a
    /// pulse already over in the old period gets no second one in the
    /// restarted period - whether the CNT store itself moves a single-slope
    /// WO is the silicon's, not measured.
    static void reload() {
        const TcaTiming w = tca_timing(tca_period_ticks(clk_per_, hz_));
        div_ = w.clock;
        const uint16_t top = static_cast<uint16_t>(w.ticks - 1);
        const uint16_t c0 = ticks_for(pulse_us_[0], top);
        const uint16_t c1 = ticks_for(pulse_us_[1], top);
        const uint16_t c2 = ticks_for(pulse_us_[2], top);
        auto& t = R::single();
        R::clock(w.clock);
        detail::tca_store16(t.PERBUF, top);
        detail::tca_store16(t.PER, top);
        detail::tca_store16(t.CMP0BUF, c0);
        detail::tca_store16(t.CMP0, c0);
        detail::tca_store16(t.CMP1BUF, c1);
        detail::tca_store16(t.CMP1, c1);
        detail::tca_store16(t.CMP2BUF, c2);
        detail::tca_store16(t.CMP2, c2);
        detail::tca_store16(t.CNT, 0);
    }
    static bool set() {
        const TcaTiming w = tca_timing(tca_period_ticks(clk_per_, hz_));
        if (w.ticks == 0) return false;
        div_ = w.clock;
        const uint16_t top = static_cast<uint16_t>(w.ticks - 1);
        R::init({.mode = TcaMode::single_slope, .clock = w.clock, .period = top,
                 .compare0 = ticks_for(pulse_us_[0], top), .compare1 = ticks_for(pulse_us_[1], top),
                 .compare2 = ticks_for(pulse_us_[2], top),
                 .outputs = outputs_, .route = PortLetter});
        return true;
    }
    /// A pulse width in ticks of the current prescaler, clipped to TOP + 1
    /// (> TOP = static high for the whole period).
    static uint16_t ticks_for(uint32_t us, uint16_t top) {
        const uint64_t t = (static_cast<uint64_t>(tick_hz()) * us + 999'999u) / 1'000'000u;
        return t > top ? static_cast<uint16_t>(top + 1) : static_cast<uint16_t>(t);
    }
    static inline uint32_t clk_per_ = 0;
    static inline uint32_t hz_ = 0;
    static inline uint8_t outputs_ = 0;
    static inline TcaClock div_ = TcaClock::div1;
    static inline uint32_t pulse_us_[3] = {0, 0, 0};
    static inline uint16_t per_ = 0;     ///< the PER last written, under a dynamic clock
};

/// EventCounter<n>: the TCA counting events on input A - positive
/// edges by default (any edge, or the clock while high, as options) -
/// 16 bits, 0..65535 then OVF (overflowed() reads and clears it). With
/// direction_on(channel) input B's level sets the direction (down while

/// high): an up/down counter, the shape of a quadrature decode with a
/// CCL deriving direction (AN2434). ISR body: ovf() on wrap.
template <uint8_t n>
class EventCounter {
    using R = Tca<n>;

public:
    EventCounter() = delete;

    template <uint8_t ch>
    static void init(EventChannel<ch> source, TcaEventA action = TcaEventA::count_posedge) {
        R::init({.mode = TcaMode::normal, .clock = TcaClock::div1, .period = 0xFFFF,
                 .event_a = action});
        R::event_a_on(source);
    }
    /// Input B level = direction (down while high).
    template <uint8_t ch>
    static void direction_on(EventChannel<ch> c) {
        R::single().EVCTRL |= static_cast<uint8_t>(TCA_SINGLE_EVACTB_UPDOWN_gc | TCA_SINGLE_CNTBEI_bm);
        R::event_b_on(c);
    }
    static uint16_t count() { return R::count(); }
    static void reset() { R::count(0); R::clear_ovf(); }
    static bool overflowed() {
        const bool o = R::ovf_flag();
        if (o) R::clear_ovf();
        return o;
    }
    [[gnu::always_inline]] static void ovf() { R::clear_ovf(); }
};

static_assert(ClockUser<FrequencyGenerator<0, 'A'>>);
static_assert(ClockUser<Heartbeat<0, 'A'>>);

} // namespace brio
