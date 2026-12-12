/*
 * tcb.hpp
 *
 * The 16-bit timer/counter type B (TCB) of the AVR DA/DB (DS40002247B
 * ch. 24) and of the AVR EA (DS40002443A ch. 23, the same IP): what a
 * program uses to measure, count or time one signal - the period, the
 * width or the duty of a pulse train, a count of edges (16 bits on one
 * TCB, 32 on two), a single pulse of a set width started by an event,
 * an interrupt at a rate of its own, a watch that fires when the next
 * edge comes too late, or one 8-bit PWM channel. The signals arrive
 * through the event system (evsys.hpp): a pin's level is an event. The
 * header has the two strata of every brio peripheral header, as
 * docs/avrxt/tcb.md describes:
 *
 *  the resource - Tcb<n>: the typed view of one instance. A config
 *  struct owns the whole configuration (mode, clock, compare, event
 *  input and its edge, filter, async, cascade, sync-update, output pin
 *  and its route, run-standby); init<cfg>() folds it, init(cfg)
 *  computes it at run time. Then the verbs the modes share:
 *  count/compare/capture, running, the two flags, the two interrupt
 *  enables, the interrupt body (take_flags: one vector per instance,
 *  CAPT and OVF share it), the event hooks capture_on / count_on over
 *  evsys.hpp.
 *
 *  the tasks - what an application names (a task is a driver layer with
 *  state of its own over the resource), each a mode with its knobs
 *  expressed in the application's units (a clock and microseconds or
 *  hertz; the resource speaks ticks):
 *    PeriodicTick<Tcb>     INT: a CAPT interrupt at a rate (ClockUser)
 *    Timeout<Tcb>          TIMEOUT: "the next edge came too late"
 *    OneShotPulse<Tcb>     SINGLE: a pulse of a width on WO at an event
 *    PulseCounter<Tcb>     CAPT mode, clock = event: count edges
 *    CascadedCounter<L, M> two TCBs, 32-bit count with a coherent capture
 *    FrequencyMeter<Tcb>   FRQ: period between equal edges
 *    PulseWidthMeter<Tcb>  PW: time between opposite edges
 *    DutyMeter<Tcb>        FRQPW: period and width in one sequence
 *    Pwm8<Tcb, period>     PWM8: an 8-bit PwmChannel on WO
 *  The resource and the tasks are monostates (classes whose state is
 *  static, with no instances). A task owns its instance; two tasks on
 *  one Tcb<n> at once is the app's bug, and nothing checks it. Handing
 *  the instance on is not: the clock users that write the timer
 *  (PeriodicTick, Timeout, OneShotPulse) follow a round only while the
 *  TCB still holds what they wrote, and release() - theirs, the meters'
 *  and the resource's - hands it back.
 *
 * The smallest use, a frequency meter on the pin PD0, its period posted
 * to an active object (a component of a brio program with its own event
 * queue, served one event at a time by the kernel; `Display` and
 * `Period` stand for the program's own active object and event type):
 *
 *   using SysClock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;
 *   constexpr SysClock clock;
 *   using P = brio::AvrPlatform;
 *   using Meter = brio::FrequencyMeter<brio::Tcb<0>>;
 *   using In = brio::EventChannel<2>;      // PORTC/PORTD pins: channels 2-3 on the DA/DB
 *
 *   ISR(TCB0_INT_vect) { brio::post<Display>(Period{Meter::period_ticks()}); }
 *
 *   int main() {
 *       SysClock::init();
 *       In::source(brio::EvPin<brio::Pin<'D', 0>>{});
 *       Meter::init(clock, In{});          // FRQ mode, CLK_PER, CAPT interrupt on
 *       sei();
 *       brio::Tenuto<P, Display>::run();   // Display converts with Meter::hz(ticks)
 *   }
 *
 * The meter's init() takes the clock tag and keeps its rate for hz(),
 * us() and tick_hz(), so it comes after SysClock::init(); a DynamicClock
 * that does not list the meter is a compile error there. It enables the
 * CAPT interrupt, so the program binds TCBn_INT_vect, and the handler
 * reads the capture: that read is what clears CAPT. A channel a pin's
 * event cannot reach is refused at compile time by source().
 *
 * Which context may call what. Nothing here holds a caller's buffer; one
 * verb waits, and one test masks interrupts, below.
 *  - The configuring verbs - init(), init<cfg>(), the tasks' init(),
 *    init_us() and init_ticks(), snapshot_on(), capture_on(),
 *    capture_on_events(), count_on(), rearm(), the interrupt enables,
 *    enable()/disable(), PeriodicTick::start()/stop(),
 *    CascadedCounter::reset() - are setup verbs: main(), after the clock
 *    task and before sei(), or an active object's handler. Several are
 *    read-modify-writes of a register with no set/clear twin (CTRLA,
 *    EVCTRL, INTCTRL, and PORTMUX.TCBROUTEA, which holds every
 *    instance's bit), so two contexts racing on one of them can lose a
 *    bit: never call them from an interrupt handler that may interrupt
 *    another such call.
 *  - The interrupt bodies - take_flags(), PeriodicTick::tick(),
 *    Timeout::expired(), OneShotPulse::pulse_done(),
 *    PulseCounter::captured(), CascadedCounter::captured() (Lsb's
 *    vector), FrequencyMeter::period_ticks(),
 *    PulseWidthMeter::width_ticks(), DutyMeter::reading() - are called
 *    from the program's ISR(TCBn_INT_vect) and nowhere else.
 *  - The flag verbs, running(), busy(), pending() and
 *    OneShotPulse::fire() (one store to the software-event register) are
 *    single loads or stores, legal from any context; the meters' hz(),
 *    us(), duty_permille() and tick_hz() are arithmetic over the rate
 *    kept at init() (and moved by commit()). The 16-bit accesses - count(), compare(),
 *    capture() and the reads above built on them, Pwm8::duty() on the
 *    DA/DB - pass through the instance's one TEMP register: a
 *    main-context access racing an interrupt handler's 16-bit access of
 *    the same TCB corrupts both, so such an access belongs in a critical
 *    section (AvrPlatform::CriticalSection, avrxt/platform.hpp) or in the
 *    handler alone. Pwm8::duty() also read-modify-writes CTRLB: one
 *    context per instance.
 *  - CascadedCounter::read() pulses the snapshot channel and polls both
 *    CAPT flags at most 16 times: a miswired pair returns stale values
 *    instead of hanging. Main context or an active object's handler.
 *  - prepare() and commit() are called by the DynamicClock that lists
 *    the task, from its set(). In PeriodicTick, Timeout and OneShotPulse
 *    they first ask whether the timer is still the task's
 *    (detail::tcb_holds), which reads CCMP with interrupts masked for its
 *    two loads - seven cycles, the one masked section of this header.
 *  - release(), the tasks' and the resource's, is a setup verb.
 *
 * Facts that shape the code (24.3, 24.5, errata DS80000915F 2.13.x and,
 * for the DA, DS80000882C 2.12.1):
 *  - the counter clock is CLK_PER, CLK_PER/2, the prescaled clock of a
 *    TCA (CLK_TCA: in step with that TCA, SYNCUPD restarts with it) or
 *    the positive edges of an event channel (the COUNT user); the
 *    capture/start/stop edges come from the CAPT user, enabled by
 *    CAPTEI, and EDGE says which edge does what - per mode (24.5.3);
 *  - reading CCMP clears CAPT (on the low byte): capture() in the ISR
 *    is the acknowledge; in FRQPW read CNT (period) before CCMP
 *    (width), the read of CCMP re-arms the sequence; clocked by CLK_PER
 *    the captured value is the interval minus one tick in FRQ/PW/FRQPW
 *    (bench, A5: the restart cycle is not counted; exact on CLK_TCA) -
 *    the meters add one at div1;
 *  - SYNCUPD restarts the TCB at the clocking TCA's TOP: a capture
 *    aligned with that TCA's own edge (its FRQ output) reads 0 (bench);
 *    it is for captures of other signals in phase with the TCA period.
 *    The 16-bit accesses go through the instance's one TEMP register:
 *    reads of CNT/CCMP from the main context while the ISR reads them
 *    too want a critical section (the task bodies below run in the ISR);
 *  - modes must not change while enabled: init() starts from CTRLA =
 *    0 and clears the flags after configuring (a flag may set during
 *    configuration);
 *  - single-shot: WO low when idle, high while counting; enabling
 *    starts a spurious pulse unless CNT holds TOP - init() writes it;
 *    a new event during the pulse is ignored; after TOP, WO stays low
 *    at least one CLK_TCB and a new event is honoured two CLK_PER
 *    later; ASYNC drives WO high on the event itself (the counter
 *    starts 2-3 CLK_TCB later) and accepts events shorter than CLK_PER;
 *  - 32-bit cascade: the LSB counts the source (CASCADE = 0), the MSB
 *    counts the LSB's OVF event (CLKSEL = EVENT, CASCADE = 1: its CAPT
 *    input is delayed one CLK_PER to absorb the carry), both in the
 *    same capture mode, one CAPT event to both;
 *  - errata DB 2.13.1 (A4/A5) / DA 2.12.1 (every revision): in PWM8
 *    CCMP and CNT are 16-bit only - Pwm8 writes CCMP as one word
 *    (period and duty together); on the AVR EA (DS40002443A ch. 23, the
 *    same IP, no TCB erratum) the two bytes are independent as the
 *    chapter says, and Pwm8 writes CCMPH alone;
 *  - routes (PORTMUX.TCBROUTEA, one bit per instance): TCB0 PA2 /
 *    PF4, TCB1 PA3 / PF5, TCB2 PC0 / PB4, TCB3 PB5 / PC1, TCB4 PG3 /
 *    PC6 (64-pin parts).
 */

#pragma once

#include <stdint.h>
#include <avr/interrupt.h>
#include <avr/io.h>
#include <type_traits>

#include "avrxt/device_tables.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/pin.hpp"
#include "util/clock.hpp"
#include "util/pwm_channel.hpp"

namespace brio {

// ---- the knobs (24.5.1 - 24.5.3) ---------------------------------------------------

/// CNTMODE, in the datasheet's order (the values are the codes).
enum class TcbMode : uint8_t {
    periodic = TCB_CNTMODE_INT_gc,               ///< count 0..TOP, CAPT at TOP, restart
    timeout = TCB_CNTMODE_TIMEOUT_gc,            ///< start on one edge, stop on the next, CAPT if TOP first
    capture = TCB_CNTMODE_CAPT_gc,               ///< free-running 0..MAX, CNT -> CCMP on the edge
    frequency = TCB_CNTMODE_FRQ_gc,              ///< capture and restart on the edge: period
    pulse_width = TCB_CNTMODE_PW_gc,             ///< restart on one edge, capture on the other: width
    frequency_pulse_width = TCB_CNTMODE_FRQPW_gc,///< start, capture (width), stop (period in CNT)
    single_shot = TCB_CNTMODE_SINGLE_gc,         ///< a pulse of CCMP ticks on WO at the edge
    pwm8 = TCB_CNTMODE_PWM8_gc,                  ///< period CCMPL + 1, high CCMPH
};

/// CLKSEL: the counter clock.
enum class TcbClock : uint8_t {
    div1 = TCB_CLKSEL_DIV1_gc,     ///< CLK_PER
    div2 = TCB_CLKSEL_DIV2_gc,     ///< CLK_PER / 2
    tca0 = TCB_CLKSEL_TCA0_gc,     ///< CLK_TCA of TCA0 (its prescaled clock)
#ifdef TCA1
    tca1 = TCB_CLKSEL_TCA1_gc,     ///< CLK_TCA of TCA1 (48/64-pin parts)
#endif
    event = TCB_CLKSEL_EVENT_gc,   ///< positive edges of the COUNT event input
};

struct TcbConfig {
    TcbMode mode = TcbMode::periodic;
    TcbClock clock = TcbClock::div1;
    uint16_t compare = 0xFFFF;     ///< CCMP: TOP / pulse width / (PWM8) duty << 8 | period - 1
    bool event_input = false;      ///< CAPTEI: the CAPT event acts (mode-dependent)
    bool edge = false;             ///< EDGE: which edge does what, per mode (24.5.3)
    bool filter = false;           ///< noise canceler on the event input (4 CLK_PER samples)
    bool async = false;            ///< single-shot: WO high on the event itself
    bool cascade = false;          ///< the MSB half of a 32-bit pair (CAPT input delayed 1 CLK_PER)
    bool sync_update = false;      ///< restart when the clocking TCA (or TCA0) restarts
    bool output = false;           ///< CCMPEN: WO overrides the pin (driven as output by init)
    bool output_init_high = false; ///< CCMPINIT: WO idle level in the modes without one of their own
    bool alt_pin = false;          ///< PORTMUX: WO on the ALT1 position
    bool run_standby = false;
    bool debug_run = false;        ///< keep counting while the CPU is halted by the debugger
};

/// The two flags of one instance, as take_flags() returns them.
struct TcbFlags {
    bool capt;
    bool ovf;
};

/// Ticks per second of the counter for a peripheral clock, for the two
/// CLK_PER choices; 0 when the rate is not the TCB's to know (a TCA's
/// prescaled clock, an event).
constexpr uint32_t tcb_tick_hz(uint32_t clk_per_hz, TcbClock c) {
    return c == TcbClock::div1 ? clk_per_hz : c == TcbClock::div2 ? clk_per_hz / 2 : 0;
}

/// Ticks for a duration in microseconds at a tick rate ("at least":
/// rounds up); 65536 ticks is the most a TCB counts (TOP = 0xFFFF),
/// anything longer saturates at 65537 so callers can refuse.
constexpr uint32_t tcb_ticks_for_us(uint32_t tick_hz, uint32_t us) {
    const uint64_t t = (static_cast<uint64_t>(tick_hz) * us + 999'999u) / 1'000'000u;
    return t > 0x10000u ? 0x10001u : static_cast<uint32_t>(t);
}

// ---- the resource ---------------------------------------------------------------

template <uint8_t n>
class Tcb {
    static_assert(n < tcb_count, "no such TCB on this package (AVR DA/DB: TCB0..TCB2 on "
                                 "28/32 pins, TCB3 from 48 pins, TCB4 on 64 pins only)");

public:
    Tcb() = delete;

    static constexpr uint8_t index = n;

    /// The waveform output pin in the two PORTMUX positions (family
    /// table, 17.3.8; whether this package bonds a position is
    /// `has_default_pin`/`has_alt_pin` below).
    using OutDefault =
        std::conditional_t<n == 0, Pin<'A', 2>,
        std::conditional_t<n == 1, Pin<'A', 3>,
        std::conditional_t<n == 2, Pin<'C', 0>,
        std::conditional_t<n == 3, Pin<'B', 5>, Pin<'G', 3>>>>>;
    using OutAlt =
        std::conditional_t<n == 0, Pin<'F', 4>,
        std::conditional_t<n == 1, Pin<'F', 5>,
        std::conditional_t<n == 2, Pin<'B', 4>,
        std::conditional_t<n == 3, Pin<'C', 1>, Pin<'C', 6>>>>>;

    /// Port-level bonding facts of this package (e.g. TCB2's ALT1 is
    /// PB4 and 28/32-pin parts have no PORTB: the instance stays fully
    /// usable, only `alt_pin` is refused). Pin-level absence within an
    /// existing port (PF4/PF5 on 28-pin) awaits the device tables.
    /// Note: TCB4's ALT1 (PC6) is dead on every silicon revision,
    /// errata 2.13.2 - bonded is not working.
    static constexpr bool has_default_pin = port_exists(OutDefault::port_letter);
    static constexpr bool has_alt_pin = port_exists(OutAlt::port_letter);

    /// The event vocabulary of this instance (evsys.hpp).
    using CaptEvent = EvTcbCapt<n>;      ///< generator: CAPT flag set
    using OvfEvent = EvTcbOvf<n>;        ///< generator: overflow (the carry)
    using CaptIn = EvTcbCaptIn<n>;       ///< user: the capture/start/stop edge
    using CountIn = EvTcbCountIn<n>;     ///< user: the counter clock (CLKSEL = event)

    // ---- configuration ----------------------------------------------------

    /// Compile-time form: every register value folded, the pin
    /// positions this package lacks refused here.
    template <TcbConfig cfg>
    static void init() {
        static_assert(!cfg.alt_pin || has_alt_pin,
                      "this package does not bond this TCB's ALT1 position");
        static_assert(!cfg.output || cfg.alt_pin || has_default_pin,
                      "this package does not bond this TCB's default position");
        init(cfg);
    }

    /// Run-time form. Disables, routes and drives the output pin if asked,
    /// writes mode/event/compare, parks CNT (at TOP for single-shot: no
    /// spurious pulse on enable), clears the flags, enables with the
    /// clock. Interrupts stay off: the task or the app enables them.
    /// False (and nothing programmed) when the config asks for a pin
    /// position this package does not bond.
    static bool init(const TcbConfig& cfg) {
        if constexpr (!has_alt_pin) { if (cfg.alt_pin) return false; }
        if constexpr (!has_default_pin) { if (cfg.output && !cfg.alt_pin) return false; }
        auto& t = regs();
        t.CTRLA = 0;                                   // never change mode while enabled
        t.INTCTRL = 0;
        route(cfg.alt_pin);
        if (cfg.output) {
            drive_output(cfg.alt_pin);
        }
        t.CTRLB = static_cast<uint8_t>(
            static_cast<uint8_t>(cfg.mode) |
            (cfg.output ? TCB_CCMPEN_bm : 0) |
            (cfg.output_init_high ? TCB_CCMPINIT_bm : 0) |
            (cfg.async ? TCB_ASYNC_bm : 0));
        t.EVCTRL = static_cast<uint8_t>(
            (cfg.event_input ? TCB_CAPTEI_bm : 0) |
            (cfg.edge ? TCB_EDGE_bm : 0) |
            (cfg.filter ? TCB_FILTER_bm : 0));
        t.CCMP = cfg.compare;
        t.CNT = cfg.mode == TcbMode::single_shot ? cfg.compare : 0;
        t.DBGCTRL = cfg.debug_run ? TCB_DBGRUN_bm : 0;
        t.INTFLAGS = TCB_CAPT_bm | TCB_OVF_bm;
        t.CTRLA = static_cast<uint8_t>(
            static_cast<uint8_t>(cfg.clock) |
            (cfg.cascade ? TCB_CASCADE_bm : 0) |
            (cfg.sync_update ? TCB_SYNCUPD_bm : 0) |
            (cfg.run_standby ? TCB_RUNSTDBY_bm : 0) |
            TCB_ENABLE_bm);
        // FRQPW (DS40002247B 24.3.3.1.6): once a sequence ends, the event
        // input is ignored until the CPU reads CCMP's low byte. A sequence
        // a previous owner left unread - its flag cleared by a write, or
        // the TCB disabled before its vector ran - survives the writes
        // above and would block every capture of this one: the read re-arms
        // it (the interrupt is still off, INTCTRL = 0 above).
        if (cfg.mode == TcbMode::frequency_pulse_width) {
            (void)t.CCMP;
        }
        return true;
    }

    static void enable() { regs().CTRLA |= TCB_ENABLE_bm; }
    static void disable() { regs().CTRLA &= static_cast<uint8_t>(~TCB_ENABLE_bm); }
    static bool enabled() { return (regs().CTRLA & TCB_ENABLE_bm) != 0; }

    /// Hand the instance back: disabled (CTRLA at its reset value), its
    /// interrupts off and its flags cleared, the mode, the waveform output
    /// and the event input at their reset values (CTRLB, EVCTRL), the WO
    /// pin the waveform drove - CCMPEN read before, at the position the
    /// instance's PORTMUX bit names - back to a PORT input, and that bit
    /// back to the default position. An event channel capture_on() or
    /// count_on() routed is the event system's and stays routed; with
    /// CAPTEI clear and CLKSEL not EVENT the instance ignores it. Setup
    /// context; a read-modify-write of PORTMUX.TCBROUTEA, as init() is.
    static void release() {
        auto& t = regs();
        const bool drove = (t.CTRLB & TCB_CCMPEN_bm) != 0;
        const bool alt = (PORTMUX.TCBROUTEA & static_cast<uint8_t>(1u << n)) != 0;
        t.CTRLA = 0;
        t.INTCTRL = 0;
        t.CTRLB = 0;
        t.EVCTRL = 0;
        t.INTFLAGS = TCB_CAPT_bm | TCB_OVF_bm;
        if (drove) {
            release_output(alt);
        }
        route(false);
    }

    // ---- the counter ------------------------------------------------------

    static uint16_t count() { return regs().CNT; }
    static void count(uint16_t v) { regs().CNT = v; }
    /// CCMP as a compare value (TOP, pulse width, PWM word).
    static uint16_t compare() { return regs().CCMP; }
    static void compare(uint16_t v) { regs().CCMP = v; }
    /// CCMP as a capture: the read clears CAPT (24.5.5).
    [[gnu::always_inline]] static uint16_t capture() { return regs().CCMP; }
    /// Re-arm the capture: CCMP read and dropped, CAPT cleared. In FRQPW
    /// a sequence that ended is followed by an event input ignored until
    /// CCMP's low byte is read (24.3.3.1.6), so a measurement completed by
    /// an edge before the caller's window - the event routed to its source
    /// after init(), or the switch from another source - would block every
    /// capture after it; this read lets the next sequence start. A 16-bit
    /// read through TEMP: setup context, this TCB's interrupt off (the
    /// meters call it from their init(), after the event is routed).
    static void rearm() {
        (void)regs().CCMP;
        regs().INTFLAGS = TCB_CAPT_bm;
    }
    /// STATUS.RUN: counting (single-shot: the pulse is in progress).
    static bool running() { return (regs().STATUS & TCB_RUN_bm) != 0; }

    // ---- flags and interrupts ---------------------------------------------

    static bool capt_flag() { return (regs().INTFLAGS & TCB_CAPT_bm) != 0; }
    static bool ovf_flag() { return (regs().INTFLAGS & TCB_OVF_bm) != 0; }
    static void clear_capt() { regs().INTFLAGS = TCB_CAPT_bm; }
    static void clear_ovf() { regs().INTFLAGS = TCB_OVF_bm; }

    static void enable_capt_interrupt(bool on) { irq(TCB_CAPT_bm, on); }
    static void enable_ovf_interrupt(bool on) { irq(TCB_OVF_bm, on); }

    /// ISR body for TCBn_INT_vect: which flags were up, both cleared.
    /// (In the capture modes a capture() before this clears CAPT by
    /// itself; clearing again is harmless.)
    [[gnu::always_inline]] static TcbFlags take_flags() {
        const uint8_t f = regs().INTFLAGS;
        regs().INTFLAGS = f;
        return {(f & TCB_CAPT_bm) != 0, (f & TCB_OVF_bm) != 0};
    }

    // ---- events -----------------------------------------------------------

    /// The CAPT event (capture / start / stop / trigger per the mode)
    /// comes from channel ch; enables CAPTEI.
    template <uint8_t ch>
    static void capture_on(EventChannel<ch> c) {
        CaptIn::listen(c);
        regs().EVCTRL |= TCB_CAPTEI_bm;
    }
    static void capture_on_events(bool on) {
        if (on) regs().EVCTRL |= TCB_CAPTEI_bm;
        else regs().EVCTRL &= static_cast<uint8_t>(~TCB_CAPTEI_bm);
    }
    /// The counter clock is the positive edge of channel ch's event:
    /// only meaningful with `clock = TcbClock::event`.
    template <uint8_t ch>
    static void count_on(EventChannel<ch> c) { CountIn::listen(c); }

    static constexpr TCB_t& regs() {
        if constexpr (n == 0) return TCB0;
        else if constexpr (n == 1) return TCB1;
        else if constexpr (n == 2) return TCB2;
#ifdef TCB3
        else if constexpr (n == 3) return TCB3;
#endif
#ifdef TCB4
        else return TCB4;
#endif
    }

    /// Drive the selected WO position as an output. The branch for a
    /// position this package lacks is compiled out (a runtime `if`
    /// would instantiate the missing Pin and kill the whole instance);
    /// init() has already refused such a config.
    static void drive_output(bool alt) {
        if constexpr (has_alt_pin && has_default_pin) {
            if (alt) OutAlt::output(); else OutDefault::output();
        } else if constexpr (has_default_pin) {
            (void)alt; OutDefault::output();
        } else if constexpr (has_alt_pin) {
            (void)alt; OutAlt::output();
        }
    }

private:
    /// drive_output()'s inverse: the WO position back to a PORT input,
    /// the branch for a position this package lacks compiled out.
    static void release_output(bool alt) {
        if constexpr (has_alt_pin && has_default_pin) {
            if (alt) OutAlt::input(); else OutDefault::input();
        } else if constexpr (has_default_pin) {
            (void)alt; OutDefault::input();
        } else if constexpr (has_alt_pin) {
            (void)alt; OutAlt::input();
        }
    }
    static void irq(uint8_t bit, bool on) {
        if (on) regs().INTCTRL |= bit; else regs().INTCTRL &= static_cast<uint8_t>(~bit);
    }
    static void route(bool alt) {
        constexpr uint8_t bit = static_cast<uint8_t>(1u << n);
        if (alt) PORTMUX.TCBROUTEA |= bit; else PORTMUX.TCBROUTEA &= static_cast<uint8_t>(~bit);
    }
};

// ---- tasks ----------------------------------------------------------------------

/// Picks div1 when the duration fits 16 bits at CLK_PER, div2 when it
/// fits at CLK_PER/2; returns {clock, ticks} with ticks == 0 when it
/// fits neither (the caller refuses).
struct TcbTiming {
    TcbClock clock;
    uint32_t ticks;
};
constexpr TcbTiming tcb_timing_for_us(uint32_t clk_per_hz, uint32_t us) {
    const uint32_t t1 = tcb_ticks_for_us(clk_per_hz, us);
    if (t1 >= 1 && t1 <= 0x10000u) return {TcbClock::div1, t1};
    const uint32_t t2 = tcb_ticks_for_us(clk_per_hz / 2, us);
    if (t2 >= 1 && t2 <= 0x10000u) return {TcbClock::div2, t2};
    return {TcbClock::div1, 0};
}
/// The count of a mode whose TOP is the ticks themselves (time-out,
/// single-shot): tcb_timing_for_us(), ticks 0 also where the count is
/// 65536, which a 16-bit TOP cannot hold. The test Timeout's and
/// OneShotPulse's init() make, for their clock verbs.
constexpr TcbTiming tcb_count_for_us(uint32_t clk_per_hz, uint32_t us) {
    const TcbTiming w = tcb_timing_for_us(clk_per_hz, us);
    return w.ticks <= 0xFFFFu ? w : TcbTiming{TcbClock::div1, 0};
}
namespace detail {
/// A 16-bit register of a TCB stored with interrupts masked for its two
/// byte stores: they go through the instance's one TEMP register (8.10.3),
/// and the header's rule lets ANY interrupt handler make a 16-bit access
/// of the instance, so holding off the instance's own vectors (INTCTRL)
/// would not protect TEMP. Masked from the CLI to the end of the OUT that
/// puts SREG back: two STS of two cycles (DS40002198B 6.117, table
/// 6-117, AVRxt) and the OUT, five cycles; the value is computed before.
[[gnu::always_inline]] inline void tcb_store16(volatile uint16_t& r, uint16_t v) {
    const uint8_t sreg = SREG;
    cli();
    r = v;
    SREG = sreg;
}

/// A TCB's rate-dependent registers reloaded in place, for a clock verb,
/// running or stopped: the count held for the length of it (ENABLE
/// cleared in the same store that writes CTRLA's CLKSEL - "never change
/// mode while enabled" asks the same of CTRLB, 24.5.1), CCMP, and CNT where
/// init() parks it - TOP for single-shot, so the enable starts no pulse,
/// 0 otherwise - then ENABLE put back as it was found. Neither register is
/// locked while the TCB is disabled (24.5.1, 24.5.10), so nothing else is
/// written: the mode, the event control (CAPTEI, the gate the program may
/// have closed, with it), the output, INTCTRL and the flags stay as they
/// are. CCMP and CNT through tcb_store16(). Main context.
template <typename T>
void tcb_reload(TcbClock clock, uint16_t compare, uint16_t count) {
    auto& t = T::regs();
    const uint8_t ctrla = t.CTRLA;
    t.CTRLA = static_cast<uint8_t>((ctrla & static_cast<uint8_t>(~(TCB_CLKSEL_gm | TCB_ENABLE_bm))) |
                                   static_cast<uint8_t>(clock));
    tcb_store16(t.CCMP, compare);
    tcb_store16(t.CNT, count);
    if ((ctrla & TCB_ENABLE_bm) != 0) {
        t.CTRLA = static_cast<uint8_t>(t.CTRLA | TCB_ENABLE_bm);
    }
}

/// What a clocked TCB task last wrote that makes the instance its own: the
/// counter clock and CCMP (the rate-dependent pair init() and commit()
/// choose), beside the mode word and the event control the task derives
/// from its kept options.
struct TcbMark {
    /// EVENT until a first record: no clocked task counts events, so a
    /// task that never recorded one (started with a static clock's tag)
    /// owns nothing a round could follow.
    TcbClock clock = TcbClock::event;
    uint16_t compare = 0;
};

/// Whether a clocked task's instance still holds the configuration the
/// task last wrote: CTRLB (the mode, the waveform output and its options),
/// EVCTRL's edge and filter, CTRLA's CLKSEL and CCMP, each as given.
/// What the program pauses a task with is not asked, so a task paused is
/// still the task's and follows the round: ENABLE (stop(), disable()),
/// EVCTRL's CAPTEI (capture_on_events(), the gate of a time-out or a
/// one-shot's trigger), the interrupt enables; nor are the flags and the
/// count. A program that hands the instance to another driver, or
/// rewrites one of the words asked through the resource, makes it the
/// program's, and the task then neither vetoes a round nor writes at one
/// (docs/design/clock.md, "A rate the driver cannot make is refused before
/// the switch"). Another configuration equal in all four - the same mode,
/// options, clock and compare - is taken for the task's. The 8-bit words
/// are read first, so CCMP is read only in the mode the task wrote
/// (periodic, time-out or single-shot), where the read clears no flag (its
/// read clears CAPT in the capture modes alone, 24.5.5); it goes through
/// the instance's TEMP register (8.10.3), so its two loads run with
/// interrupts masked - seven cycles from the CLI to the end of the OUT that
/// puts SREG back: two LDS of three cycles on the AVRxt core and the OUT
/// (DS40002198B 6.70) - against an interrupt handler of the instance's new
/// owner that reads CNT or CCMP. Main context.
template <typename T>
bool tcb_holds(uint8_t ctrlb, uint8_t evctrl, const TcbMark& m) {
    auto& t = T::regs();
    constexpr uint8_t gate = TCB_CAPTEI_bm;
    if (t.CTRLB != ctrlb || (t.EVCTRL & static_cast<uint8_t>(~gate)) != static_cast<uint8_t>(evctrl & ~gate) ||
        (t.CTRLA & TCB_CLKSEL_gm) != static_cast<uint8_t>(m.clock)) {
        return false;
    }
    const uint8_t sreg = SREG;
    cli();
    const uint16_t c = t.CCMP;
    SREG = sreg;
    return c == m.compare;
}
} // namespace detail

constexpr TcbTiming tcb_timing_for_hz(uint32_t clk_per_hz, uint32_t hz) {
    if (hz == 0) return {TcbClock::div1, 0};
    const uint32_t t1 = (clk_per_hz + hz / 2) / hz;
    if (t1 >= 1 && t1 <= 0x10000u) return {TcbClock::div1, t1};
    const uint32_t t2 = (clk_per_hz / 2 + hz / 2) / hz;
    if (t2 >= 1 && t2 <= 0x10000u) return {TcbClock::div2, t2};
    return {TcbClock::div1, 0};
}

/// PeriodicTick<Tcb>: a CAPT interrupt (and event) at a rate - the TCB
/// as the timebase of something that is not the kernel's Ticker (a
/// sampling pace, a heartbeat). Periodic mode, TOP = ticks - 1. A
/// ClockUser: prepare() answers `cannot` for a clock at which the rate
/// fits no TCB count, commit() keeps the rate on a clock change (the
/// phase restarts). ISR body: tick() clears the flag.
template <typename T>
struct PeriodicTick {
    PeriodicTick() = delete;

    /// At `hz` interrupts per second (rounded to the nearest tick count);
    /// false if it does not fit 16 bits at CLK_PER/2 (then use the RTC).
    template <typename Clock>
    static bool init(Clock clock, uint32_t hz, bool interrupt = true) {
        static_assert(clock_follows<Clock, PeriodicTick>(),
                      "PeriodicTick on a DynamicClock that does not list it: the rate would drift");
        if constexpr (!Clock::is_static) {
            return restart(clock_hz(clock), hz, us_, interrupt);
        }
        hz_ = hz;
        return set(clock_hz(clock), interrupt);
    }
    /// Every `us` microseconds (rounded up: "at least").
    template <typename Clock>
    static bool init_us(Clock clock, uint32_t us, bool interrupt = true) {
        static_assert(clock_follows<Clock, PeriodicTick>(),
                      "PeriodicTick on a DynamicClock that does not list it: the rate would drift");
        if constexpr (!Clock::is_static) {
            return restart(clock_hz(clock), 0, us, interrupt);
        }
        us_ = us;
        hz_ = 0;
        return set(clock_hz(clock), interrupt);
    }

    /// ClockUser (util/clock.hpp). serves() is true for every rate: the rate
    /// is a run-time figure, so whether a clock makes it is prepare()'s
    /// question. Only a task that owns its timer has anything to follow: one
    /// started under this clock (init() or init_us()), not released, whose
    /// TCB still holds the periodic mode, the counter clock and the TOP the
    /// task last wrote (detail::tcb_holds) - so a timer the program has
    /// handed to another driver, or reprogrammed through the resource, is the
    /// program's, and a round neither asks the task nor writes the timer; the
    /// commit that finds it so drops the task's figure, so the timer is never
    /// the task's again with a count of the old rate (a new init() takes it
    /// back). A task the program paused - stop(), the interrupt off, CAPTEI
    /// cleared - is still the task's and follows. prepare() answers `ready`
    /// for a task that owns nothing, `cannot` when the period fits neither
    /// CLK_PER nor CLK_PER/2 in 16 bits at `clk_per_hz` (the refusal init()
    /// makes), `ready` otherwise - nothing is in flight in a free-running
    /// period. commit() loads the count for `clk_per_hz` (the phase restarts)
    /// in place, running or stopped (detail::tcb_reload(): CLKSEL, CCMP and
    /// CNT under a held count, ENABLE as found, nothing else written - the
    /// interrupt enables and CAPTEI stay as the program left them). At a rate
    /// prepare() would refuse it writes nothing. fail_over() is the forced
    /// commit: false, nothing written, at such a rate. Main context; none
    /// waits, and the ownership test masks interrupts for seven cycles
    /// (detail::tcb_holds).
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t clk_per_hz) {
        if (!owns()) return ClockReady::ready;
        return timing_at(clk_per_hz).ticks != 0 ? ClockReady::ready : ClockReady::cannot;
    }
    static void commit(uint32_t clk_per_hz) {
        if (!owns()) {
            forget();
            return;
        }
        const TcbTiming w = timing_at(clk_per_hz);
        if (w.ticks == 0) return;
        detail::tcb_reload<T>(w.clock, static_cast<uint16_t>(w.ticks - 1), 0);
        mark(w);
    }
    static bool fail_over(uint32_t clk_per_hz) {
        const bool follows = prepare(clk_per_hz) != ClockReady::cannot;
        commit(clk_per_hz);
        return follows;
    }

    /// ISR body for TCBn_INT_vect.
    [[gnu::always_inline]] static void tick() { T::clear_capt(); }

    static void stop() { T::disable(); }
    static void start() { T::count(0); T::enable(); }
    /// Stop the tick and hand the timer back (Tcb::release()), the rate
    /// forgotten: a round neither asks the task nor writes the timer until
    /// the next init(). Setup context.
    static void release() {
        forget();
        T::release();
    }

private:
    static bool set(uint32_t clk_per_hz, bool interrupt) {
        const TcbTiming w = hz_ ? tcb_timing_for_hz(clk_per_hz, hz_) : tcb_timing_for_us(clk_per_hz, us_);
        if (w.ticks == 0) return false;
        T::init({.mode = TcbMode::periodic, .clock = w.clock,
                 .compare = static_cast<uint16_t>(w.ticks - 1)});
        T::enable_capt_interrupt(interrupt);
        return true;
    }
    /// The figure kept, through init()'s own solver (tcb_timing_for_hz or
    /// tcb_timing_for_us): the clock and the count that make it at
    /// `clk_per_hz`, ticks 0 when none does.
    static TcbTiming timing_at(uint32_t clk_per_hz) {
        return hz_ ? tcb_timing_for_hz(clk_per_hz, hz_) : tcb_timing_for_us(clk_per_hz, us_);
    }
    /// A figure is kept (init() or init_us() succeeded, release() not
    /// called since).
    static bool running() { return hz_ != 0 || us_ != 0; }
    /// The timer is the task's: a figure kept, and the TCB holding the
    /// periodic mode with no output and no event input, the clock and the
    /// TOP the task last wrote.
    static bool owns() {
        return running() && detail::tcb_holds<T>(static_cast<uint8_t>(TcbMode::periodic), 0, mark_);
    }
    /// Record what init() or commit() wrote: the clock and TOP = ticks - 1.
    static void mark(const TcbTiming& w) { mark_ = {w.clock, static_cast<uint16_t>(w.ticks - 1)}; }
    /// The figure dropped: what release() forgets, and what a commit
    /// forgets when it finds the timer not the task's, so that a timer
    /// put back as it was later is never owned again with a count of the
    /// old rate. No register is touched.
    static void forget() {
        hz_ = 0;
        us_ = 0;
    }
    /// init() under a dynamic clock: the new figure kept only when it
    /// fits - the one refusal init() has, set() refusing before any
    /// register is written - so a refused init() leaves the task following
    /// what still runs, or nothing, never a figure it does not run.
    static bool restart(uint32_t clk_per_hz, uint32_t hz, uint32_t us, bool interrupt) {
        const uint32_t was_hz = hz_;
        const uint32_t was_us = us_;
        hz_ = hz;
        us_ = us;
        if (set(clk_per_hz, interrupt)) {
            mark(timing_at(clk_per_hz));
            return true;
        }
        hz_ = was_hz;
        us_ = was_us;
        return false;
    }
    static inline uint32_t hz_ = 0;
    static inline uint32_t us_ = 0;
    static inline detail::TcbMark mark_{};
};

/// Timeout<Tcb>: watches an event - the counter starts on one edge and
/// stops on the next; if `us` elapse first, CAPT fires (interrupt and
/// event). A watchdog on a signal's activity, a "button held longer
/// than" detector (edge = false: start on the rising edge, stop on the
/// falling - CAPT = held longer than us; edge = true: the reverse).
/// After the stop edge the counter freezes until the next start edge.
/// TOP = ticks: CAPT fires when CNT reaches TOP, i.e. `ticks` periods
/// after the (synchronized) start edge - never before `us` ("at
/// least"; same comparison as single-shot, bench-measured exact).
/// A ClockUser: commit() keeps the microseconds on a clock change, and
/// prepare() answers `cannot` for a clock at which they fit no TCB count
/// and busy while a time-out is pending (counted in the old rate's
/// ticks). ISR body: expired() clears CAPT.
template <typename T>
struct Timeout {
    Timeout() = delete;

    template <typename Clock, uint8_t ch>
    static bool init(Clock clock, uint32_t us, EventChannel<ch> c,
                     bool edge = false, bool filter = false) {
        static_assert(clock_follows<Clock, Timeout>(),
                      "Timeout on a DynamicClock that does not list it: its microseconds would go stale");
        if constexpr (!Clock::is_static) {
            const uint32_t was_us = us_;
            const bool was_edge = edge_;
            const bool was_filter = filter_;
            us_ = us; edge_ = edge; filter_ = filter;
            if (!set(clock_hz(clock))) {
                // Refused: the task keeps following what still runs (or nothing).
                us_ = was_us; edge_ = was_edge; filter_ = was_filter;
                return false;
            }
            mark(tcb_count_for_us(clock_hz(clock), us_));
            T::capture_on(c);
            return true;
        }
        us_ = us; edge_ = edge; filter_ = filter;
        if (!set(clock_hz(clock))) return false;
        T::capture_on(c);
        return true;
    }

    /// ClockUser (util/clock.hpp). serves() is true for every rate (the
    /// microseconds are a run-time figure). Only a task that owns its timer
    /// has anything to follow: one started under this clock, not released,
    /// whose TCB still holds the time-out mode, the event edge and filter it
    /// was given, the counter clock and the TOP the task last wrote
    /// (detail::tcb_holds) - a timer the program has handed to another
    /// driver, or reprogrammed through the resource, is the program's: a
    /// round neither asks the task nor writes the timer, and the commit that
    /// finds it so drops the microseconds (a new init() takes it back). The
    /// watch the program silenced with capture_on_events(false) is still the
    /// task's, follows, and stays silenced. prepare() answers `ready` for a
    /// task that owns nothing, `cannot` when the microseconds fit no 16-bit
    /// count of CLK_PER or CLK_PER/2 at `clk_per_hz` (init()'s refusal),
    /// `busy` while a time-out is pending, `ready` otherwise; a timer the
    /// program disabled is never busy. commit() loads the count in place,
    /// running or stopped (detail::tcb_reload(): CLKSEL, CCMP, CNT at 0
    /// under a held count, ENABLE as found, nothing else written - the
    /// interrupt enables and the gate CAPTEI stay as the program left them,
    /// so a muted watch is never opened). At a rate prepare() would refuse it
    /// writes nothing, and fail_over() answers false. A start edge that lands
    /// between a `ready` and the commit is cut: the commit's CNT store resets
    /// the count, and the watch begins again at the next start edge. Main context; none waits, and the
    /// ownership test masks interrupts for seven cycles (detail::tcb_holds).
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t clk_per_hz) {
        if (!owns()) return ClockReady::ready;
        if (!fits(clk_per_hz)) return ClockReady::cannot;
        return T::enabled() && pending() ? ClockReady::busy : ClockReady::ready;
    }
    static void commit(uint32_t clk_per_hz) {
        if (!owns()) {
            us_ = 0;                                 // not the task's: the figure dropped, no register touched
            return;
        }
        const TcbTiming w = tcb_count_for_us(clk_per_hz, us_);
        if (w.ticks == 0) return;
        detail::tcb_reload<T>(w.clock, static_cast<uint16_t>(w.ticks), 0);
        mark(w);
    }
    static bool fail_over(uint32_t clk_per_hz) {
        const bool follows = !owns() || fits(clk_per_hz);
        commit(clk_per_hz);
        return follows;
    }
    [[gnu::always_inline]] static void expired() { T::clear_capt(); }
    /// Still between the start edge and the stop edge.
    static bool pending() { return T::running(); }
    /// Stop the watch and hand the timer back (Tcb::release()), the
    /// microseconds forgotten: a round neither asks the task nor writes the
    /// timer until the next init(). Setup context.
    static void release() {
        us_ = 0;
        T::release();
    }

private:
    static bool set(uint32_t clk_per_hz) {
        const TcbTiming w = tcb_timing_for_us(clk_per_hz, us_);
        if (w.ticks == 0 || w.ticks > 0xFFFFu) return false;   // TOP is the ticks themselves here
        T::init({.mode = TcbMode::timeout, .clock = w.clock,
                 .compare = static_cast<uint16_t>(w.ticks),
                 .event_input = true, .edge = edge_, .filter = filter_});
        T::enable_capt_interrupt(true);
        return true;
    }

    /// set()'s test at `clk_per_hz`, through tcb_count_for_us(): does the
    /// time-out fit a count there?
    static bool fits(uint32_t clk_per_hz) { return tcb_count_for_us(clk_per_hz, us_).ticks != 0; }
    /// The timer is the task's: microseconds kept, and the TCB holding what
    /// set() writes - the time-out mode, CAPTEI with the edge and the
    /// filter kept - at the clock and the TOP the task last wrote.
    static bool owns() {
        const uint8_t ev = static_cast<uint8_t>(TCB_CAPTEI_bm | (edge_ ? TCB_EDGE_bm : 0) |
                                                (filter_ ? TCB_FILTER_bm : 0));
        return us_ != 0 && detail::tcb_holds<T>(static_cast<uint8_t>(TcbMode::timeout), ev, mark_);
    }
    /// Record what init() or commit() wrote: the clock and TOP = ticks.
    static void mark(const TcbTiming& w) { mark_ = {w.clock, static_cast<uint16_t>(w.ticks)}; }
    static inline uint32_t us_ = 0;
    static inline bool edge_ = false;
    static inline bool filter_ = false;
    static inline detail::TcbMark mark_{};
};

/// OneShotPulse<Tcb>: a pulse of a width on WO, started by an event
/// (any source: a pin, a comparator, another timer, a software pulse
/// on the channel - fire()). Single-shot mode. `any_edge` = both
/// edges trigger (else the positive); `async` = WO rises on the event
/// itself, not on the next CLK_TCB. The retrigger rule (a new event
/// during the pulse is ignored) is the hardware's. CAPT fires at the
/// end of the pulse: pulse_done() is the ISR body if the app wants it.
template <typename T>
struct OneShotPulse {
    OneShotPulse() = delete;

    struct Options {
        bool any_edge = false;
        bool async = false;
        bool alt_pin = false;
        bool filter = false;
    };

    /// Width in microseconds ("at least"); false if it does not fit
    /// or the package does not bond the requested pin position.
    /// This form makes the task a ClockUser: commit() keeps the width, and
    /// prepare() answers busy while a pulse is out (busy()).
    template <typename Clock, uint8_t ch>
    static bool init(Clock clock, uint32_t width_us, EventChannel<ch> trigger, Options o = {}) {
        static_assert(clock_follows<Clock, OneShotPulse>(),
                      "OneShotPulse on a DynamicClock that does not list it: its width would go stale");
        const TcbTiming w = tcb_timing_for_us(clock_hz(clock), width_us);
        if (w.ticks == 0 || w.ticks > 0xFFFFu) return false;
        if (!init_ticks(w.clock, static_cast<uint16_t>(w.ticks), trigger, o)) return false;
        width_us_ = width_us; options_ = o;
        if constexpr (!Clock::is_static) {
            mark(w);
        }
        return true;
    }
    /// Width in ticks of the chosen clock (div1/div2/a TCA's clock) -
    /// the tick domain is the caller's, so commit() leaves it alone.
    /// False when this package does not bond the requested pin position.
    template <uint8_t ch>
    static bool init_ticks(TcbClock clock, uint16_t width_ticks, EventChannel<ch> trigger, Options o = {}) {
        width_us_ = 0;
        channel_ = ch;
        if (!T::init({.mode = TcbMode::single_shot, .clock = clock, .compare = width_ticks,
                      .event_input = true, .edge = o.any_edge, .filter = o.filter,
                      .async = o.async, .output = true, .alt_pin = o.alt_pin})) return false;
        T::capture_on(trigger);
        return true;
    }
    /// ClockUser (util/clock.hpp), for the microsecond form; a task started
    /// by init_ticks(), never started or released follows nothing and answers
    /// ready, and so does one whose timer is no longer its own: the TCB no
    /// longer holding the single-shot mode with the output and options, the
    /// trigger's edge and filter, the counter clock and the width the task
    /// last wrote (detail::tcb_holds) - handed to another driver,
    /// reprogrammed through the resource, or given a width in ticks by
    /// width_ticks(), which makes the width the program's; the commit that
    /// finds it so drops the microseconds (a new init() takes it back). A
    /// trigger the program gated with capture_on_events(false) is still the
    /// task's, follows, and stays gated. serves() is true for every rate (the
    /// width is a run-time figure). prepare() answers `cannot` when the width
    /// fits no 16-bit count of CLK_PER or CLK_PER/2 at `clk_per_hz` (init()'s
    /// refusal), `busy` while a pulse is out, `ready` otherwise. commit()
    /// recomputes the count on the new CLK_PER and loads it in place, running
    /// or stopped (detail::tcb_reload(): CLKSEL, CCMP, CNT parked at CCMP so
    /// the enable starts no pulse, under a held count, ENABLE as found,
    /// nothing else written - the interrupt enables, pulse_done()'s CAPT,
    /// the trigger's gate CAPTEI, the output and the flags stay as found). A
    /// disabled one-shot is never busy. At a rate prepare() would refuse it
    /// writes nothing: the old pulse stays, and fail_over() answers false. A
    /// trigger that lands between a `ready` and the commit starts a pulse the
    /// commit's CNT store cuts short. Main context; none waits, and the ownership
    /// test masks interrupts for seven cycles (detail::tcb_holds).
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t clk_per_hz) {
        if (!owns()) return ClockReady::ready;
        if (tcb_count_for_us(clk_per_hz, width_us_).ticks == 0) return ClockReady::cannot;
        return T::enabled() && busy() ? ClockReady::busy : ClockReady::ready;
    }
    static void commit(uint32_t clk_per_hz) {
        if (!owns()) {
            width_us_ = 0;                           // the tick form, or the timer not the task's: nothing kept
            return;
        }
        const TcbTiming w = tcb_count_for_us(clk_per_hz, width_us_);
        if (w.ticks == 0) return;
        detail::tcb_reload<T>(w.clock, static_cast<uint16_t>(w.ticks), static_cast<uint16_t>(w.ticks));
        mark(w);
    }
    static bool fail_over(uint32_t clk_per_hz) {
        const bool follows = !owns() || tcb_count_for_us(clk_per_hz, width_us_).ticks != 0;
        commit(clk_per_hz);
        return follows;
    }
    /// Change the width for the next pulse, in ticks of the clock in force
    /// (takes effect at once: do it while idle). The width is the
    /// program's from then on: CCMP no longer holds what a round would
    /// write, so a round leaves it alone (prepare()).
    static void width_ticks(uint16_t t) { T::compare(t); }

    /// Software trigger: a pulse on the trigger channel (ORed with the
    /// channel's generator, so it works on a pin-sourced channel too).
    static void fire() { evsys_pulse(channel_); }
    static bool busy() { return T::running(); }
    [[gnu::always_inline]] static void pulse_done() { T::clear_capt(); }
    /// Stop the one-shot and hand the timer back (Tcb::release(): the WO
    /// pin a PORT input again), the width forgotten: a round neither asks
    /// the task nor writes the timer until the next init(). Setup context.
    static void release() {
        width_us_ = 0;
        T::release();
    }

private:
    /// The timer is the task's: a width in microseconds kept, and the TCB
    /// holding what the microsecond form writes - single-shot with the
    /// output (and ASYNC as asked), CAPTEI with the edge and the filter -
    /// at the clock and the width in ticks the task last wrote.
    static bool owns() {
        const uint8_t ctrlb = static_cast<uint8_t>(static_cast<uint8_t>(TcbMode::single_shot) | TCB_CCMPEN_bm |
                                                   (options_.async ? TCB_ASYNC_bm : 0));
        const uint8_t ev = static_cast<uint8_t>(TCB_CAPTEI_bm | (options_.any_edge ? TCB_EDGE_bm : 0) |
                                                (options_.filter ? TCB_FILTER_bm : 0));
        return width_us_ != 0 && detail::tcb_holds<T>(ctrlb, ev, mark_);
    }
    /// Record what init() or commit() wrote: the clock and the width in
    /// ticks (TOP is the ticks themselves in single-shot).
    static void mark(const TcbTiming& w) { mark_ = {w.clock, static_cast<uint16_t>(w.ticks)}; }
    static inline uint8_t channel_ = 0;
    static inline uint32_t width_us_ = 0;
    static inline Options options_{};
    static inline detail::TcbMark mark_{};
};

/// PulseCounter<Tcb>: counts the positive edges of an event (a pin, a
/// comparator, a timer output, the PIT) - the TCB clocked by the COUNT
/// event, free-running 0..MAX in capture mode. count() reads the live
/// value; OVF tells it wrapped (overflowed() reads and clears it);
/// snapshot_on(ch) makes another event latch CNT into CCMP (a gated
/// count: the latched value is captured(), CAPT fires - ISR body
/// captured() too). A 32-bit count is CascadedCounter.
template <typename T>
struct PulseCounter {
    PulseCounter() = delete;

    template <uint8_t ch>
    static void init(EventChannel<ch> source) {
        T::init({.mode = TcbMode::capture, .clock = TcbClock::event, .compare = 0});
        T::count_on(source);
    }
    /// Another event latches CNT into CCMP; `falling`/`filter` shape
    /// the snapshot edge (EVCTRL rewritten, a flag set by the change is
    /// cleared).
    template <uint8_t ch>
    static void snapshot_on(EventChannel<ch> c, bool falling = false, bool filter = false) {
        T::capture_on(c);
        T::regs().EVCTRL = static_cast<uint8_t>(TCB_CAPTEI_bm |
            (falling ? TCB_EDGE_bm : 0) | (filter ? TCB_FILTER_bm : 0));
        T::clear_capt();
    }

    static uint16_t count() { return T::count(); }
    static void reset() { T::count(0); T::clear_ovf(); }
    static bool overflowed() {
        const bool o = T::ovf_flag();
        if (o) T::clear_ovf();
        return o;
    }
    /// The value latched by the last snapshot event (clears CAPT).
    [[gnu::always_inline]] static uint16_t captured() { return T::capture(); }
};

/// CascadedCounter<Lsb, Msb>: two TCBs as one 32-bit counter with a
/// coherent capture. Lsb counts the source (CLK_PER, CLK_PER/2, a TCA's
/// clock, or an event via count_on); Msb counts Lsb's OVF event, routed
/// on `carry`; both capture on `snapshot` (Msb with CASCADE: its input
/// is delayed one CLK_PER to absorb the carry). read() pulses the
/// snapshot channel and returns the latched 32 bits; captured() returns
/// them after an external snapshot event (ISR body: CAPT fires on both,
/// bind Lsb's vector). Costs two event channels.
template <typename Lsb, typename Msb>
struct CascadedCounter {
    CascadedCounter() = delete;
    static_assert(Lsb::index != Msb::index, "CascadedCounter: two different TCBs");

    template <uint8_t carry, uint8_t snapshot>
    static void init(TcbClock source, EventChannel<carry> c, EventChannel<snapshot> s) {
        snapshot_ = snapshot;
        Msb::init({.mode = TcbMode::capture, .clock = TcbClock::event, .compare = 0,
                   .event_input = true, .cascade = true});
        Lsb::init({.mode = TcbMode::capture, .clock = source, .compare = 0, .event_input = true});
        c.source(typename Lsb::OvfEvent{});
        Msb::count_on(c);
        Msb::capture_on(s);
        Lsb::capture_on(s);
    }
    /// Lsb counts the positive edges of channel ch's event (source = event).
    template <uint8_t ch>
    static void count_on(EventChannel<ch> c) { Lsb::count_on(c); }

    static void reset() {
        Lsb::disable();
        Lsb::count(0);
        Msb::count(0);
        Lsb::enable();
    }
    /// Latch and read: a software event on the snapshot channel, wait
    /// for both CAPT flags (the MSB's input is one CLK_PER behind), then
    /// the two captures. Bounded wait: a miswired pair returns stale
    /// values instead of hanging.
    static uint32_t read() {
        evsys_pulse(snapshot_);
        for (uint8_t i = 0; i < 16 && !(Lsb::capt_flag() && Msb::capt_flag()); ++i) {
        }
        return captured();
    }
    /// The latched 32 bits (clears CAPT on both).
    [[gnu::always_inline]] static uint32_t captured() {
        const uint16_t lo = Lsb::capture();
        const uint16_t hi = Msb::capture();
        return (static_cast<uint32_t>(hi) << 16) | lo;
    }

private:
    static inline uint8_t snapshot_ = 0;
};

/// The common part of the three capture meters: the clock and the
/// tick rate (for the conversions), the event wiring, the overflow.
template <typename T>
struct CaptureMeterBase {
    CaptureMeterBase() = delete;

    /// Ticks per second of the measurement (0 when clocked by a TCA).
    static uint32_t tick_hz() { return tick_hz_; }
    /// A period in ticks -> Hz (0 for 0 ticks).
    static uint32_t hz(uint16_t period_ticks) {
        return period_ticks ? tick_hz_ / period_ticks : 0;
    }
    /// A duration in ticks -> microseconds (rounded to nearest).
    static uint32_t us(uint16_t ticks) {
        return tick_hz_ ? static_cast<uint32_t>((static_cast<uint64_t>(ticks) * 1'000'000u + tick_hz_ / 2) / tick_hz_) : 0;
    }
    /// The counter wrapped since the last call: the signal is slower
    /// than 65536 ticks (reads and clears OVF).
    static bool overflowed() {
        const bool o = T::ovf_flag();
        if (o) T::clear_ovf();
        return o;
    }

    /// ClockUser: on a CLK_PER change only the conversion arithmetic
    /// moves (hz()/us()/tick_hz()); the counter keeps its divisor and
    /// a capture in flight across the switch is the caller's garbage. No
    /// register is written, so a meter whose timer another driver holds
    /// costs that driver nothing; one never started, released, or clocked
    /// by a TCA (tick_hz() 0) keeps its figure at 0.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void commit(uint32_t clk_per_hz) {
        if (tick_hz_ != 0) tick_hz_ = tcb_tick_hz(clk_per_hz, tclk_);
    }
    /// Stop the meter and hand the timer back (Tcb::release(): its CAPT
    /// interrupt off), the rate forgotten: hz(), us() and tick_hz()
    /// answer 0 until the next init(). Setup context.
    static void release() {
        tick_hz_ = 0;
        T::release();
    }

protected:
    // clock-lint: a helper of the three meters' init(), each of which asserts clock_follows
    template <typename Clock, uint8_t ch>
    static void setup(Clock clock, TcbMode mode, TcbClock tclk, EventChannel<ch> c, bool edge, bool filter) {
        tclk_ = tclk;
        tick_hz_ = tcb_tick_hz(clock_hz(clock), tclk);
        adjust_ = tclk == TcbClock::div1 ? 1 : 0;       // the restart cycle lost at CLK_PER (bench)
        T::init({.mode = mode, .clock = tclk, .compare = 0,
                 .event_input = true, .edge = edge, .filter = filter});
        T::capture_on(c);
        // The event now reaches the counter: a sequence the routing let
        // complete before this line is dropped, and the first one to start
        // after it is the handler's (rearm(), 24.3.3.1.6), the interrupt
        // still off.
        T::rearm();
        T::enable_capt_interrupt(true);
    }
    static inline uint32_t tick_hz_ = 0;
    static inline uint8_t adjust_ = 1;
    static inline TcbClock tclk_ = TcbClock::div1;
};

/// FrequencyMeter<Tcb>: the period of a signal, captured between two
/// equal edges (rising by default, falling with `falling`), the
/// counter restarting at each: CAPT fires per period with the period
/// in ticks. ISR body: period_ticks() (the read clears CAPT); hz()
/// converts. Bench (A5): clocked by CLK_PER, the captured value is the
/// interval minus one (the restart cycle is not counted: 24000 ticks
/// read 23999) in FRQ, PW and FRQPW alike; clocked by a TCA's prescaled
/// clock it is exact (the lost CLK_PER cycle is a fraction of a tick).
/// The meters add one tick at div1 and nothing otherwise (div2: the
/// half tick lost rounds either way - measure with div1 or a TCA).
/// Range: 65535 ticks of the chosen clock (div2 doubles it;
/// OVF says "too slow"). The TCB-on-TCA clock (TcbClock::tca0/1)
/// extends the range to the TCA's prescaler - then hz()/us() do not
/// know the rate: convert with the TCA's.
template <typename T>
struct FrequencyMeter : CaptureMeterBase<T> {
    /// Setup: FRQ mode on `source`'s event, the counter on `tclk`, the
    /// clock tag's rate kept for hz()/us()/tick_hz(), the CAPT
    /// interrupt enabled - the program binds TCBn_INT_vect. Main, after
    /// the clock task, or an active object's handler.
    template <typename Clock, uint8_t ch>
    static void init(Clock clock, EventChannel<ch> source, TcbClock tclk = TcbClock::div1,
                     bool falling = false, bool filter = false) {
        static_assert(clock_follows<Clock, FrequencyMeter>(),
                      "FrequencyMeter on a DynamicClock that does not list it: hz()/us() would go stale");
        CaptureMeterBase<T>::setup(clock, TcbMode::frequency, tclk, source, falling, filter);
    }
    /// Interrupt body: the period in ticks of the counter clock, one
    /// added at div1 (the restart cycle); the read clears CAPT.
    [[gnu::always_inline]] static uint16_t period_ticks() { return static_cast<uint16_t>(T::capture() + CaptureMeterBase<T>::adjust_); }
};

/// PulseWidthMeter<Tcb>: the time a signal stays high (restart on the
/// rising edge, capture on the falling; `low` measures the low time).
/// ISR body: width_ticks().
template <typename T>
struct PulseWidthMeter : CaptureMeterBase<T> {
    template <typename Clock, uint8_t ch>
    static void init(Clock clock, EventChannel<ch> source, TcbClock tclk = TcbClock::div1,
                     bool low = false, bool filter = false) {
        static_assert(clock_follows<Clock, PulseWidthMeter>(),
                      "PulseWidthMeter on a DynamicClock that does not list it: hz()/us() would go stale");
        CaptureMeterBase<T>::setup(clock, TcbMode::pulse_width, tclk, source, low, filter);
    }
    [[gnu::always_inline]] static uint16_t width_ticks() { return static_cast<uint16_t>(T::capture() + CaptureMeterBase<T>::adjust_); }
};

/// DutyMeter<Tcb>: period and high time in one sequence (start on a
/// rising edge, capture the width at the falling, stop at the next
/// rising: CAPT with CNT = period, CCMP = width, frozen until CCMP is
/// read). `inverted` = the sequence starts on a falling edge (then
/// width is the low time). ISR body: reading() - CNT first, then CCMP,
/// the read of CCMP re-arms. duty_permille() is pure arithmetic.
template <typename T>
struct DutyMeter : CaptureMeterBase<T> {
    struct Reading {
        uint16_t period_ticks;
        uint16_t width_ticks;
    };
    template <typename Clock, uint8_t ch>
    static void init(Clock clock, EventChannel<ch> source, TcbClock tclk = TcbClock::div1,
                     bool inverted = false, bool filter = false) {
        static_assert(clock_follows<Clock, DutyMeter>(),
                      "DutyMeter on a DynamicClock that does not list it: hz()/us() would go stale");
        CaptureMeterBase<T>::setup(clock, TcbMode::frequency_pulse_width, tclk, source, inverted, filter);
    }
    [[gnu::always_inline]] static Reading reading() {
        const uint16_t period = T::count();      // BEFORE CCMP: its read re-arms the sequence
        const uint16_t width = T::capture();
        return {static_cast<uint16_t>(period + CaptureMeterBase<T>::adjust_),
                static_cast<uint16_t>(width + CaptureMeterBase<T>::adjust_)};   // bench: interval - 1 at CLK_PER
    }
    static uint16_t duty_permille(Reading r) {
        return r.period_ticks ? static_cast<uint16_t>((static_cast<uint32_t>(r.width_ticks) * 1000u + r.period_ticks / 2) / r.period_ticks) : 0;
    }
};

/// Pwm8<Tcb, period>: the TCB as one 8-bit PWM channel on WO - a
/// PwmChannel with max = period (CCMPL = period, frequency = CLK_TCB /
/// (period + 1)). duty(v): high for v ticks of period + 1; v = 0 is a
/// clean low, v = max overrides the pin high from PORT (the hardware's
/// best is period / (period + 1)), the same endpoint policy as TcaPwm.
/// Ratiometric on purpose - not a ClockUser: the duty survives a clock

/// change, only the PWM frequency moves with CLK_PER (a LED does not
/// care; an app that does re-inits).
/// The duty is CCMPH alone where the two bytes are independent (the AVR
/// EA, device_tables.hpp's tcb_pwm8_bytes: one store, and no pass
/// through the instance's TEMP register, which an ISR reading CNT or CCMP
/// of the same TCB would otherwise share); one 16-bit word, period and
/// duty together, where errata DB 2.13.1 / DA 2.12.1 make CCMP 16-bit
/// only.
template <typename T, uint8_t period = 255>
struct Pwm8 {
    Pwm8() = delete;
    static_assert(period >= 3, "Pwm8: period (CCMPL) >= 3");

    static constexpr uint16_t max = period;

    /// False when this package does not bond the requested pin position.
    static bool init(TcbClock clock = TcbClock::div1, bool alt_pin = false) {
        alt_ = alt_pin;
        return T::init({.mode = TcbMode::pwm8, .clock = clock,
                        .compare = static_cast<uint16_t>(period), .output = true, .alt_pin = alt_pin});
    }
    static void duty(uint16_t v) {
        if (v >= max) {
            T::regs().CTRLB &= static_cast<uint8_t>(~TCB_CCMPEN_bm);
            set_pin();
            return;
        }
        if constexpr (tcb_pwm8_bytes) {
            T::regs().CCMPH = static_cast<uint8_t>(v);           // one byte: CCMPL keeps the period
        } else {
            T::compare(static_cast<uint16_t>((v << 8) | period));   // one word: errata 2.13.1
        }
        T::regs().CTRLB |= TCB_CCMPEN_bm;
    }

private:
    /// Pin high from PORT; the position this package lacks is compiled
    /// out (init() has already refused it, alt_ cannot select it).
    static void set_pin() {
        if constexpr (T::has_alt_pin && T::has_default_pin) {
            if (alt_) T::OutAlt::set(); else T::OutDefault::set();
        } else if constexpr (T::has_default_pin) {
            T::OutDefault::set();
        } else if constexpr (T::has_alt_pin) {
            T::OutAlt::set();
        }
    }

    static inline bool alt_ = false;
};

static_assert(PwmChannel<Pwm8<Tcb<0>>>);
static_assert(ClockUser<PeriodicTick<Tcb<0>>>);

} // namespace brio
