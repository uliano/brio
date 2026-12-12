/*
 * tcd.hpp
 *
 * The AVR DA/DB 12-bit timer/counter type D (TCD, DS40002247B ch. 25):
 * what a program uses to drive a power stage - a complementary pair of
 * outputs with a dead time between them, fault inputs that act on the
 * pins with no CPU in the path - or to run a counter from the PLL, above
 * CLK_MAIN's 24 MHz. The AVR EA has no TCD: the whole header is gated on
 * the device header's TCD0 (below), so it is includable on every part
 * and names nothing there. It has the two strata of every brio
 * peripheral header, as docs/avrxt/tcd.md describes:
 *
 *  the resource - Tcd<0>: the typed view of the one instance. A config
 *  struct owns the whole configuration (route, clock and the two
 *  prescalers, waveform mode, the four compare values, the output
 *  override, the two event inputs with their modes, the fault outputs,
 *  the delay block, the dither); init<cfg>() folds it and refuses at
 *  compile time what this package or the errata cannot do, init(cfg)
 *  computes it at run time and returns false instead. Then the verbs:
 *  the three synchronization disciplines of this peripheral (below),
 *  the double-buffered compares, the two 12-bit captures with their
 *  read-L-then-H rule, the strobes, the flags, the two interrupt bodies
 *  and release() - every claimed pin handed back to PORT.
 *
 *  the task - TcdPwm<route>: the complementary output pair with dead
 *  time, the reason this peripheral exists (a task is a driver layer
 *  with state of its own over the resource). One ramp mode, WOA and WOB
 *  (and optionally WOC/WOD mirroring either), a symmetric dead time on
 *  both edges, duty updates through the double buffers. The other usage
 *  types this timer can serve (the four-ramp bridge drive, the dual
 *  slope resonant converter, the capture instruments) are deliberately
 *  not built: they belong with their first real user.
 *
 *  Both are monostates (classes whose state is static, with no
 *  instances).
 *
 * The smallest use, the pair on the default route at 20 kHz:
 *
 *   using SysClock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;
 *   constexpr SysClock clock;
 *   using Pwm = brio::TcdPwm<brio::TcdRoute::def>;   // WOA on PA4, WOB on PA5
 *
 *   int main() {
 *       SysClock::init();
 *       const bool ok = Pwm::init(clock, {.clock = brio::TcdClock::clkper,
 *                                         .hz = 20'000, .dead_time_ticks = 60,
 *                                         .auto_update = true});
 *       if (ok) Pwm::duty(Pwm::max() / 4);   // lands at the end of the cycle
 *       ...
 *   }
 *
 * With TcdClock::clkper the counter rate comes from the clock tag, so
 * the clock task runs first, and a DynamicClock that does not list
 * TcdPwm is a compile error at init(); with another source the program
 * states the rate in source_hz and nothing checks it (the PLL is started
 * first, avrxt/clock.hpp). TcdPwm::init() claims PA4 and PA5 as outputs
 * and enables no interrupt; a program that enables TCD0_OVF or TCD0_TRIG
 * on the resource binds the vector with ISR() to ovf() or
 * take_triggers().
 *
 * Which context may call what. Nothing here masks interrupts and
 * nothing holds a caller's buffer.
 *  - The configuring verbs - init(), init<cfg>(), release(), the
 *    discipline-3 setters, fault_control(), the interrupt enables,
 *    input_a_on/input_b_on and their _off twins, and TcdPwm's init(),
 *    start(), stop(), stop_at_end() and release() - are setup verbs:
 *    main(), after the clock task and before sei(), or an active
 *    object's handler (an active object is a component of a brio
 *    program with its own event queue, served one event at a time by
 *    the kernel). INTCTRL, CTRLA and PORTMUX.TCDROUTEA are
 *    read-modify-written with no guard: never from an interrupt handler
 *    that may interrupt another such call.
 *  - The verbs of disciplines 1 and 2 wait: each polls STATUS.ENRDY or
 *    STATUS.CMDRDY at most `spins` times (tcd_sync_spins, 65535, by
 *    default) and returns false when the window never opened, a CLK_TCD
 *    source that is not running being the usual cause. On CLK_PER the
 *    window reopens within one further read after an ENABLE write and
 *    after a SYNC strobe (measured, docs/avrxt/tcd.md); after an
 *    end-of-cycle request (SYNCEOC) it stays shut for most of the cycle -
 *    about 83 % of a 43.7 ms cycle strobed at its start (measured, the
 *    same page) - and reopens before the cycle ends, once the request has
 *    been taken with the buffers' values: a write made then waits for
 *    the next update. So a duty() under AUPDATE called twice in one cycle
 *    waits most of that cycle. The bounded wait covers the longest cycle
 *    on CLK_PER (65535
 *    polls of about 21 cycles, 1.38 million, against 4096 x 256); on a
 *    CLK_TCD slower than CLK_PER it may not, and the verb answers false.
 *    The compare and dither setters, TcdPwm::duty(), sync() and
 *    sync_at_end() are among them; a sequence of them (TcdPwm::duty()
 *    writes two or three compares) is not atomic against another caller,
 *    so one context drives an instance's compares - main context under a
 *    dynamic clock, whose round writes them too (TcdPwm::commit()).
 *  - The interrupt bodies - ovf() for TCD0_OVF_vect, take_triggers() for
 *    TCD0_TRIG_vect - are called from the program's ISR() for that
 *    vector and nowhere else; each clears its flags with one store.
 *  - The flag verbs and the 8-bit read-backs are single loads or
 *    stores, take_pwm_activity() a load and a store, all legal from any
 *    context. The 12-bit read-backs read a low byte then a high byte,
 *    and capture_a() and capture_b() do the same with the high read
 *    releasing the buffer, so each capture register has one reader.
 *
 * The three synchronization disciplines (25.3.3.1) - the whole shape of
 * this driver follows from them, because the TCD core runs on a clock
 * asynchronous to CLK_PER:
 *  1. ENABLE (CTRLA bit 0) may only be written while STATUS.ENRDY is
 *     '1'. Every verb that touches it waits, bounded, and returns false
 *     rather than write into a closed window.
 *  2. The CTRLE strobes (SYNC, SYNCEOC, RESTART, SCAPTUREA/B, DISEOC)
 *     and the AUPDATE path may only be issued while STATUS.CMDRDY is
 *     '1'; the same bounded wait guards them, and the double-buffered
 *     registers (CMPxSET/CLR, DLYCTRL/DLYVAL, DITCTRL/DITVAL, DBGCTRL)
 *     are written under it too - the compares while the TCD runs; a
 *     disabled TCD takes them with no wait, as the initialization does
 *     (25.3.2), and loads them at its enable.
 *  3. The static registers (CTRLB, CTRLC, CTRLD, EVCTRLA/B, INPUTCTRLA/
 *     B, FAULTCTRL and every CTRLA bit except ENABLE) cannot be written
 *     while the TCD is enabled. The setters enforce it: they return
 *     false and write nothing when ENABLE reads '1'.
 * FAULTCTRL is also under Configuration Change Protection (IOREG key):
 *  it goes out through _PROTECTED_WRITE.
 *
 * Facts that shape the code (25.3, 25.5, errata DS80000915F 2.14.x and
 * DS80000882C 2.13.x, plus the CLKCTRL PLL items 2.5.3/2.5.4 and 2.4.1):
 *  - the counter is 12 bits: every compare and capture is masked to
 *    0x0FFF. CAPTUREA/B are read low byte first, and the read of the
 *    high byte is what releases the buffer for the next capture - the
 *    resource performs the pair, so no caller can leak the discipline;
 *  - CLK_TCD comes from OSCHF, the PLL, EXTCLK or CLK_PER, then through
 *    SYNCPRES (1/2/4/8) and CNTPRES (1/4/32): the counter runs at
 *    src / (SYNCPRES * CNTPRES), the synchronizer at src / SYNCPRES;
 *  - the PLL is the only consumer-visible reason the PLL exists on this
 *    silicon: 16-24 MHz in, 32-48 MHz out, and it runs only while a
 *    peripheral requests it - the TCD is that peripheral;
 *  - input mode validity (table 25-5) is a real constraint, not advice:
 *    modes 2/3/5/6 need two- or four-ramp; dual slope takes only 0 and
 *    4 once errata 2.14.3 has taken mode 7 away. tcd_input_mode_valid()
 *    is the table, checked at compile time by init<cfg>() and at run
 *    time by init(cfg);
 *  - dithering is not supported in dual slope (25.3.3.5): refused;
 *  - input blanking and the programmable output event share DLYCTRL, so
 *    they are one field here (TcdDelaySelect) - asking for both is not
 *    expressible;
 *  - errata 2.14.1 / 2.13.1 (DB A4/A5, DA every revision): asynchronous
 *    input events (CFG = ASYNC) miss events when CNTPRES is not DIV1.
 *    It is fixed in DB rev. B0, so it is not refused here - it is
 *    stated, and the workaround is to divide with SYNCPRES instead;
 *  - errata 2.14.2 / 2.13.2 (DB A4/A5, DA every revision): on any
 *    alternate route, CMPAEN in FAULTCTRL gates all four outputs - a
 *    WOB-only configuration on ALT1/2/3 drives nothing. No workaround
 *    but "also set CMPAEN". Rev-dependent again, so it is stated here
 *    and in docs/avrxt/tcd.md and not refused (TcdPwm always enables
 *    WOA);
 *  - errata 2.14.3 / 2.13.3 (every revision of both families): input
 *    mode 7 (WAITSW, halt and wait for a software RESTART) does not
 *    work with CMPASET = 0 or in dual slope. Both are refused here, at
 *    compile time and at run time - no silicon revision escapes it;
 *  - routes (PORTMUX.TCDROUTEA), exactly the device headers' own enums,
 *    with the pin-level bonding facts they carry in their comments:
 *      DEFAULT  PA4 PA5 PA6 PA7   every package
 *      ALT1     PB4 PB5 -   -     48-pin (WOC/WOD pinless)
 *               PB4 PB5 PB6 PB7   64-pin
 *      ALT2     PF0 PF1 -   -     28-pin (WOC/WOD pinless)
 *               PF0 PF1 PF2 PF3   32/48/64-pin
 *      ALT3     PG4 PG5 PG6 PG7   64-pin only
 *    A pinless position keeps the route usable: the missing branch is
 *    compiled out (port_exists + if constexpr), a config that enables
 *    an output with no pin is refused;
 *  - the TCD has two interrupt vectors, TCD0_OVF and TCD0_TRIG, and
 *    four event generators (CMPBCLR, CMPASET, CMPBSET, PROGEV) plus two
 *    event users (input A and input B) - all in evsys.hpp;
 *  - STATUS.PWMACTA/B are toggle detectors: hardware sets them on every
 *    edge of WOA/WOB and software clears them by writing a one. They
 *    are the only way to ask "is this output still moving?" without a
 *    pin - and what they watch is the waveform generator behind the
 *    fault override, not the pad (measured, take_pwm_activity() below).
 */

#pragma once

#include <stdint.h>
#include <avr/io.h>
#include <type_traits>

#include "avrxt/device_tables.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/pin.hpp"
#include "util/clock.hpp"

// The whole driver exists only where the part has the TCD (device
// tables' has_tcd): the header stays includable everywhere and names
// nothing elsewhere.
#ifdef TCD0

namespace brio {

// ---- routes and pins (17.5.x, 25.2.2) ---------------------------------------

/// TCD pin routing (PORTMUX.TCDROUTEA). The values are the device
/// header's own group values. There is no pinless code here: unlike the
/// serial peripherals, the TCD's route field has no NONE - an instance
/// with no output enabled in FAULTCTRL is the pinless configuration.
enum class TcdRoute : uint8_t {
    def = 0,
    alt1 = 1,
    alt2 = 2,
    alt3 = 3,
};
static_assert(static_cast<uint8_t>(TcdRoute::def) == PORTMUX_TCD0_DEFAULT_gv &&
              static_cast<uint8_t>(TcdRoute::alt2) == PORTMUX_TCD0_ALT2_gv,
              "the route codes must be the device header's group values");

// The pin count of this package is device_tables.hpp's package_pins:
// every step matters to a TCD route table.

/// The four waveform outputs (25.2.2), in pin order. WOA and WOB are
/// generated by the two compare units; WOC and WOD are copies of one of
/// them, selected by CTRLC.CMPCSEL/CMPDSEL.
enum class TcdOutput : uint8_t { woa = 0, wob = 1, woc = 2, wod = 3 };

/// Where one output of one route sits, and whether this package bonds
/// it out. `bonded == false` means the silicon has the function but no
/// pin for it here (48-pin ALT1 WOC/WOD, 28-pin ALT2 WOC/WOD).
struct TcdPin {
    char port = '?';
    uint8_t pin = 0;
    bool bonded = false;
    constexpr explicit operator bool() const { return bonded; }
};

/// The port of a route, straight from the device headers.
constexpr char tcd_port_letter(TcdRoute r) {
    switch (r) {
        case TcdRoute::def: return 'A';
        case TcdRoute::alt1: return 'B';
        case TcdRoute::alt2: return 'F';
        case TcdRoute::alt3: return 'G';
    }
    return '?';
}

/// The pin number WOA sits on; the other three follow it.
constexpr uint8_t tcd_first_pin(TcdRoute r) {
    return r == TcdRoute::alt2 ? 0 : 4;
}

/// Whether this package offers a route at all (the device header's
/// route enum, package by package).
constexpr bool tcd_route_exists(TcdRoute r) {
    switch (r) {
        case TcdRoute::def: return true;                       // PA4-PA7 everywhere
        case TcdRoute::alt1: return package_pins >= 48;     // PORTB
        case TcdRoute::alt2: return true;                       // PORTF, every package
        case TcdRoute::alt3: return package_pins >= 64;     // PORTG
    }
    return false;
}

/// The position of one output of one route on this package, with the
/// pin-level bonding facts the headers' comments carry: 48-pin ALT1
/// stops at PB5 and 28-pin ALT2 stops at PF1, in both families.
constexpr TcdPin tcd_pin(TcdRoute r, TcdOutput o) {
    if (!tcd_route_exists(r)) return {};
    const char port = tcd_port_letter(r);
    if (port == '?' || !port_exists(port)) return {};
    const uint8_t pin = static_cast<uint8_t>(tcd_first_pin(r) + static_cast<uint8_t>(o));
    const bool high_half = static_cast<uint8_t>(o) >= 2;        // WOC / WOD
    if (high_half && r == TcdRoute::alt1 && package_pins < 64) return {port, pin, false};
    if (high_half && r == TcdRoute::alt2 && package_pins < 32) return {port, pin, false};
    return {port, pin, true};
}

// ---- the knobs (25.5.1 - 25.5.18) -------------------------------------------

/// CTRLA.CLKSEL: what CLK_TCD is. The values are the header's codes.
enum class TcdClock : uint8_t {
    oschf = TCD_CLKSEL_OSCHF_gc,     ///< the internal high-frequency oscillator
    pll = TCD_CLKSEL_PLL_gc,         ///< the PLL (its only consumer on this silicon)
    extclk = TCD_CLKSEL_EXTCLK_gc,   ///< the external clock / crystal oscillator
    clkper = TCD_CLKSEL_CLKPER_gc,   ///< the main clock after its prescaler
};

/// CTRLA.SYNCPRES: divides CLK_TCD into the synchronizer clock, which
/// the delay block and the input processing logic run on.
enum class TcdSyncPrescaler : uint8_t {
    div1 = TCD_SYNCPRES_DIV1_gc,
    div2 = TCD_SYNCPRES_DIV2_gc,
    div4 = TCD_SYNCPRES_DIV4_gc,
    div8 = TCD_SYNCPRES_DIV8_gc,
};

/// CTRLA.CNTPRES: divides the synchronizer clock into the counter
/// clock. Errata DB 2.14.1 / DA 2.13.1: anything but DIV1 loses
/// asynchronous input events on the affected revisions (DB A4/A5, every
/// DA) - divide with SYNCPRES instead.
enum class TcdCountPrescaler : uint8_t {
    div1 = TCD_CNTPRES_DIV1_gc,
    div4 = TCD_CNTPRES_DIV4_gc,
    div32 = TCD_CNTPRES_DIV32_gc,
};

constexpr uint8_t tcd_sync_divisor(TcdSyncPrescaler p) {
    switch (p) {
        case TcdSyncPrescaler::div1: return 1;
        case TcdSyncPrescaler::div2: return 2;
        case TcdSyncPrescaler::div4: return 4;
        case TcdSyncPrescaler::div8: return 8;
    }
    return 1;
}
constexpr uint8_t tcd_count_divisor(TcdCountPrescaler p) {
    switch (p) {
        case TcdCountPrescaler::div1: return 1;
        case TcdCountPrescaler::div4: return 4;
        case TcdCountPrescaler::div32: return 32;
    }
    return 1;
}

/// CLK_TCD_SYNC and CLK_TCD_CNT for a source rate (25.2.1).
constexpr uint32_t tcd_sync_hz(uint32_t src_hz, TcdSyncPrescaler s) {
    return src_hz / tcd_sync_divisor(s);
}
constexpr uint32_t tcd_counter_hz(uint32_t src_hz, TcdSyncPrescaler s, TcdCountPrescaler c) {
    return src_hz / (static_cast<uint32_t>(tcd_sync_divisor(s)) * tcd_count_divisor(c));
}

/// CTRLB.WGMODE: how the counter walks a TCD cycle (25.3.3.2).
enum class TcdWaveform : uint8_t {
    one_ramp = TCD_WGMODE_ONERAMP_gc,     ///< 0..CMPBCLR, one reset per cycle
    two_ramp = TCD_WGMODE_TWORAMP_gc,     ///< 0..CMPACLR, 0..CMPBCLR
    four_ramp = TCD_WGMODE_FOURRAMP_gc,   ///< 0..each of the four compares in turn
    dual_slope = TCD_WGMODE_DS_gc,        ///< CMPBCLR down to 0 and up again
};

/// INPUTCTRLA/B.INPUTMODE: what an input event does (25.3.3.4.5). The
/// values are the header's codes.
enum class TcdInputMode : uint8_t {
    none = TCD_INPUTMODE_NONE_gc,                  ///< 0: no action (captures still work)
    jump_wait = TCD_INPUTMODE_JMPWAIT_gc,          ///< 1: stop, jump to the opposite cycle, wait
    exec_wait = TCD_INPUTMODE_EXECWAIT_gc,         ///< 2: stop, execute the opposite cycle, wait
    exec_fault = TCD_INPUTMODE_EXECFAULT_gc,       ///< 3: execute the opposite cycle while faulted
    freq = TCD_INPUTMODE_FREQ_gc,                  ///< 4: stop all outputs, keep the frequency
    exec_dead_time = TCD_INPUTMODE_EXECDT_gc,      ///< 5: dead-times only while faulted
    wait = TCD_INPUTMODE_WAIT_gc,                  ///< 6: stop all, jump to the next cycle, wait
    wait_sw = TCD_INPUTMODE_WAITSW_gc,             ///< 7: stop all, wait for a RESTART command
    edge_trig = TCD_INPUTMODE_EDGETRIG_gc,         ///< 8: on the edge, end the on-time and jump
    edge_trig_freq = TCD_INPUTMODE_EDGETRIGFREQ_gc,///< 9: on the edge, block the rest of the on-time
    level_trig_freq = TCD_INPUTMODE_LVLTRIGFREQ_gc,///< 10: blocked while the level lasts
};

/// EVCTRLx.CFG: how the input event is qualified. FILTER and ASYNC are
/// mutually exclusive by construction - the register field says so.
enum class TcdEventConfig : uint8_t {
    neither = TCD_CFG_NEITHER_gc,   ///< plain synchronous detection
    filter = TCD_CFG_FILTER_gc,     ///< four equal samples of CLK_TCD_CNT required
    async = TCD_CFG_ASYNC_gc,       ///< the event overrides the output instantly
};

/// EVCTRLx.ACTION: a fault only, or a fault and a counter capture.
enum class TcdEventAction : uint8_t {
    fault = TCD_ACTION_FAULT_gc,
    capture = TCD_ACTION_CAPTURE_gc,
};

/// DLYCTRL.DLYSEL: the one function the delay block serves. Input
/// blanking and the programmable output event share the trigger, the
/// prescaler and the value (25.3.4.1), so asking for both is not
/// expressible - which is the refusal.
enum class TcdDelaySelect : uint8_t {
    off = TCD_DLYSEL_OFF_gc,
    input_blanking = TCD_DLYSEL_INBLANK_gc,
    output_event = TCD_DLYSEL_EVENT_gc,
};

/// DLYCTRL.DLYTRIG: which compare match starts the delay counter.
enum class TcdDelayTrigger : uint8_t {
    cmpaset = TCD_DLYTRIG_CMPASET_gc,
    cmpaclr = TCD_DLYTRIG_CMPACLR_gc,
    cmpbset = TCD_DLYTRIG_CMPBSET_gc,
    cmpbclr = TCD_DLYTRIG_CMPBCLR_gc,   ///< end of cycle
};

/// DLYCTRL.DLYPRESC: the delay clock is CLK_TCD_SYNC divided by this.
enum class TcdDelayPrescaler : uint8_t {
    div1 = TCD_DLYPRESC_DIV1_gc,
    div2 = TCD_DLYPRESC_DIV2_gc,
    div4 = TCD_DLYPRESC_DIV4_gc,
    div8 = TCD_DLYPRESC_DIV8_gc,
};

constexpr uint8_t tcd_delay_divisor(TcdDelayPrescaler p) {
    switch (p) {
        case TcdDelayPrescaler::div1: return 1;
        case TcdDelayPrescaler::div2: return 2;
        case TcdDelayPrescaler::div4: return 4;
        case TcdDelayPrescaler::div8: return 8;
    }
    return 1;
}

/// DITCTRL.DITHERSEL: which part of the cycle absorbs the extra tick
/// when the dither accumulator overflows (25.3.3.5, table 25-7).
enum class TcdDitherSelect : uint8_t {
    on_time_b = TCD_DITHERSEL_ONTIMEB_gc,
    on_time_ab = TCD_DITHERSEL_ONTIMEAB_gc,
    dead_time_b = TCD_DITHERSEL_DEADTIMEB_gc,
    dead_time_ab = TCD_DITHERSEL_DEADTIMEAB_gc,
};

/// CTRLC.CMPCSEL / CMPDSEL: which generated waveform WOC and WOD copy.
enum class TcdWaveformSelect : uint8_t { pwm_a = 0, pwm_b = 1 };

/// The counter, the compares and the captures are 12 bits wide.
inline constexpr uint16_t tcd_compare_max = 0x0FFF;

/// Extra TCD clock cycles added to the cycle when the dither
/// accumulator overflows (table 25-7). Where this is 0 the compensation
/// is taken out of the following output state instead, so the cycle
/// length does not move - only the duty does.
constexpr uint8_t tcd_dither_cycle_cost(TcdWaveform w, TcdDitherSelect d) {
    const bool on_time = d == TcdDitherSelect::on_time_b || d == TcdDitherSelect::on_time_ab;
    const bool both = d == TcdDitherSelect::on_time_ab || d == TcdDitherSelect::dead_time_ab;
    switch (w) {
        case TcdWaveform::one_ramp: return on_time ? 1 : 0;
        case TcdWaveform::two_ramp: return on_time ? (both ? 2 : 1) : 0;
        case TcdWaveform::four_ramp: return both ? 2 : 1;
        case TcdWaveform::dual_slope: return 0;                 // not supported at all
    }
    return 0;
}

/// The length of one TCD cycle in counter ticks, per the chapter's own
/// formulas (25.3.3.2): one ramp counts to CMPBCLR, two ramp adds the
/// CMPACLR ramp, four ramp walks all four, and dual slope goes down and
/// up again.
///
/// The dual-slope line is the one place where the measurement corrects
/// the chapter. 25.3.3.2.4 prints T = (2 x CMPBCLR + 1) / f; the silicon
/// measures 2 x (CMPBCLR + 1) counter ticks exactly, at more than one
/// geometry - the ramp down and the ramp up are each CMPBCLR + 1 ticks
/// long, like every other mode's ramp. The measured number is what this
/// function returns.
constexpr uint32_t tcd_cycle_ticks(TcdWaveform w, uint16_t a_set, uint16_t a_clr,
                                   uint16_t b_set, uint16_t b_clr) {
    switch (w) {
        case TcdWaveform::one_ramp: return static_cast<uint32_t>(b_clr) + 1u;
        case TcdWaveform::two_ramp:
            return static_cast<uint32_t>(a_clr) + 1u + static_cast<uint32_t>(b_clr) + 1u;
        case TcdWaveform::four_ramp:
            return static_cast<uint32_t>(a_set) + 1u + static_cast<uint32_t>(a_clr) + 1u +
                   static_cast<uint32_t>(b_set) + 1u + static_cast<uint32_t>(b_clr) + 1u;
        case TcdWaveform::dual_slope: return 2u * (static_cast<uint32_t>(b_clr) + 1u);
    }
    return 0;
}

/// Table 25-5, with errata 2.14.3 folded in: the input modes that need
/// a counter which resets more than once per cycle are refused in one
/// ramp, dual slope takes almost nothing, and mode 7 is refused in dual
/// slope on every silicon revision of both families.
constexpr bool tcd_input_mode_valid(TcdWaveform w, TcdInputMode m) {
    const uint8_t code = static_cast<uint8_t>(m);
    if (code > 10) return false;
    switch (w) {
        case TcdWaveform::one_ramp:
            // 2, 3, 5 and 6 execute "the opposite compare cycle": there
            // is only one ramp to execute.
            return code != 2 && code != 3 && code != 5 && code != 6;
        case TcdWaveform::two_ramp:
        case TcdWaveform::four_ramp:
            return true;
        case TcdWaveform::dual_slope:
            // The table leaves 0, 4 and 7; errata 2.14.3 / 2.13.3 takes
            // 7 away on every revision.
            return code == 0 || code == 4;
    }
    return false;
}

/// One event input's whole configuration (EVCTRLx + INPUTCTRLx).
struct TcdEventInput {
    bool enable = false;                                  ///< TRIGEI
    TcdEventAction action = TcdEventAction::fault;        ///< also capture the counter
    bool rising = true;                                   ///< EDGE: rising edge / high level
    TcdEventConfig config = TcdEventConfig::neither;
    TcdInputMode mode = TcdInputMode::none;
};

/// Everything the instance is configured with. The compares are the
/// values the registers take (12 bits); the chapter's formulas above
/// turn them into a cycle length.
struct TcdConfig {
    TcdRoute route = TcdRoute::def;

    // CTRLA
    TcdClock clock = TcdClock::oschf;
    TcdSyncPrescaler sync_prescaler = TcdSyncPrescaler::div1;
    TcdCountPrescaler count_prescaler = TcdCountPrescaler::div1;

    // CTRLB
    TcdWaveform waveform = TcdWaveform::one_ramp;

    // the four double-buffered compares
    uint16_t compare_a_set = 0;
    uint16_t compare_a_clear = 0;    ///< ignored in dual slope (25.3.3.2.4)
    uint16_t compare_b_set = 0;
    uint16_t compare_b_clear = 0;

    // CTRLC
    bool compare_override = false;   ///< CMPOVR: CTRLD drives the outputs per state
    bool auto_update = false;        ///< AUPDATE: a write to CMPBCLRH requests an end-of-cycle sync
    bool fifty_percent = false;      ///< FIFTY: a write to one SET (or CLR) lands in both
    TcdWaveformSelect wo_c = TcdWaveformSelect::pwm_a;
    TcdWaveformSelect wo_d = TcdWaveformSelect::pwm_a;

    // CTRLD (only in force with compare_override)
    uint8_t compare_a_value = 0;     ///< CMPAVAL[3:0], per table 25-12 / 25-13
    uint8_t compare_b_value = 0;     ///< CMPBVAL[3:0]

    // the two inputs
    TcdEventInput input_a{};
    TcdEventInput input_b{};

    // FAULTCTRL (CCP): which outputs exist, and the level each takes
    // while a fault is active
    bool enable_woa = false;
    bool enable_wob = false;
    bool enable_woc = false;
    bool enable_wod = false;
    bool fault_woa = false;
    bool fault_wob = false;
    bool fault_woc = false;
    bool fault_wod = false;

    // the delay block: input blanking OR the programmable output event
    TcdDelaySelect delay = TcdDelaySelect::off;
    TcdDelayTrigger delay_trigger = TcdDelayTrigger::cmpaset;
    TcdDelayPrescaler delay_prescaler = TcdDelayPrescaler::div1;
    uint8_t delay_value = 0;

    // the dither accumulator
    TcdDitherSelect dither_select = TcdDitherSelect::on_time_b;
    uint8_t dither = 0;              ///< DITHER[3:0]: 0 disables it

    bool debug_run = false;          ///< keep running while the CPU is halted
    bool fault_on_debug = false;     ///< FAULTDET: a break raises both triggers
    bool enable = true;              ///< leave the instance enabled when init() returns
};

/// Is this configuration legal on this package and this silicon?
///  - the route must exist here;
///  - every enabled output must have a bonded pin on that route;
///  - both input modes must be valid for the waveform mode (table 25-5
///    with errata 2.14.3 folded in);
///  - input mode 7 needs CMPASET != 0 (errata 2.14.3, every revision);
///  - dithering is not supported in dual slope (25.3.3.5);
///  - no compare may exceed 12 bits.
/// Deliberately not refused: errata 2.14.1 (async events with a counter
/// prescaler) and 2.14.2 (CMPAEN gating every output on an alternate
/// route) are fixed in DB rev. B0, so refusing them would make the
/// driver useless on the silicon that works. They are documented in
/// docs/avrxt/tcd.md instead.
constexpr bool tcd_config_valid(const TcdConfig& c) {
    if (!tcd_route_exists(c.route)) return false;
    if (c.compare_a_set > tcd_compare_max || c.compare_a_clear > tcd_compare_max ||
        c.compare_b_set > tcd_compare_max || c.compare_b_clear > tcd_compare_max) return false;
    if (c.enable_woa && !tcd_pin(c.route, TcdOutput::woa).bonded) return false;
    if (c.enable_wob && !tcd_pin(c.route, TcdOutput::wob).bonded) return false;
    if (c.enable_woc && !tcd_pin(c.route, TcdOutput::woc).bonded) return false;
    if (c.enable_wod && !tcd_pin(c.route, TcdOutput::wod).bonded) return false;
    if (!tcd_input_mode_valid(c.waveform, c.input_a.mode)) return false;
    if (!tcd_input_mode_valid(c.waveform, c.input_b.mode)) return false;
    if ((c.input_a.mode == TcdInputMode::wait_sw || c.input_b.mode == TcdInputMode::wait_sw) &&
        c.compare_a_set == 0) return false;
    if (c.dither != 0 && c.waveform == TcdWaveform::dual_slope) return false;
    if (c.dither > 0x0F) return false;
    if (c.compare_a_value > 0x0F || c.compare_b_value > 0x0F) return false;
    return true;
}

/// The two trigger flags, as take_triggers() returns them.
struct TcdTriggers {
    bool a;
    bool b;
};

/// The two PWM activity detectors, as take_pwm_activity() returns them.
struct TcdActivity {
    bool a;
    bool b;
};

// ---- the resource -----------------------------------------------------------

/// How many spins the bounded ENRDY/CMDRDY waits take before giving up.
/// A window closed by an ENABLE write or a SYNC strobe costs a handful of
/// CLK_TCD cycles; one closed by an end-of-cycle request (SYNCEOC, or
/// AUPDATE's CMPBCLR high-byte write) stays shut for most of the cycle,
/// until the request is taken (the header's opening); a source that is not
/// running never opens it,
/// and the verb returns false instead of hanging the program.
inline constexpr uint16_t tcd_sync_spins = 0xFFFFu;

template <uint8_t n>
class Tcd {
    static_assert(n == 0, "this family provides one TCD instance, TCD0");

public:
    Tcd() = delete;

    static constexpr uint8_t index = n;

    /// The event vocabulary of this instance (evsys.hpp).
    using CmpBClrEvent = EvTcdCmpBClr;   ///< generator: counter == CMPBCLR (end of cycle)
    using CmpASetEvent = EvTcdCmpASet;   ///< generator: counter == CMPASET
    using CmpBSetEvent = EvTcdCmpBSet;   ///< generator: counter == CMPBSET
    using ProgEvent = EvTcdProgEv;       ///< generator: the programmable output event
    using InputA = EvTcdInputA;          ///< user: event input A
    using InputB = EvTcdInputB;          ///< user: event input B

    static constexpr TCD_t& regs() { return TCD0; }

    // ---- configuration ----------------------------------------------------

    /// Compile-time form: every register value folded, and everything
    /// tcd_config_valid() refuses turned into a diagnostic here.
    template <TcdConfig cfg>
    static bool init() {
        static_assert(tcd_route_exists(cfg.route),
                      "this package does not offer this TCD route");
        static_assert(!cfg.enable_woa || tcd_pin(cfg.route, TcdOutput::woa).bonded,
                      "this package does not bond WOA on this route");
        static_assert(!cfg.enable_wob || tcd_pin(cfg.route, TcdOutput::wob).bonded,
                      "this package does not bond WOB on this route");
        static_assert(!cfg.enable_woc || tcd_pin(cfg.route, TcdOutput::woc).bonded,
                      "this package does not bond WOC on this route (48-pin ALT1 and "
                      "28-pin ALT2 stop at the second output)");
        static_assert(!cfg.enable_wod || tcd_pin(cfg.route, TcdOutput::wod).bonded,
                      "this package does not bond WOD on this route (48-pin ALT1 and "
                      "28-pin ALT2 stop at the second output)");
        static_assert(tcd_input_mode_valid(cfg.waveform, cfg.input_a.mode) &&
                      tcd_input_mode_valid(cfg.waveform, cfg.input_b.mode),
                      "this input mode is not valid in this waveform generation mode "
                      "(table 25-5: modes 2/3/5/6 need two- or four-ramp; dual slope "
                      "takes only 0 and 4, mode 7 being refused there by errata 2.14.3)");
        static_assert((cfg.input_a.mode != TcdInputMode::wait_sw &&
                       cfg.input_b.mode != TcdInputMode::wait_sw) || cfg.compare_a_set != 0,
                      "input mode 7 (WAITSW) does not work with CMPASET = 0 - errata "
                      "2.14.3 / 2.13.3, every silicon revision of both families");
        static_assert(cfg.dither == 0 || cfg.waveform != TcdWaveform::dual_slope,
                      "dithering is not supported in Dual Slope mode (25.3.3.5)");
        static_assert(tcd_config_valid(cfg), "invalid TCD configuration");
        return init(cfg);
    }

    /// Run-time form. Refuses (writing nothing) what tcd_config_valid()
    /// rejects; then disables under ENRDY, writes every static register
    /// with the peripheral down, loads the double buffers, claims the
    /// enabled output pins and enables under ENRDY again. Interrupts
    /// stay off: the task or the app enables them. False also when the
    /// disable's ENRDY window never opens (nothing written) and when the
    /// final enable's does not (everything written, the TCD left off);
    /// with cfg.enable false, true once written. Setup context.
    static bool init(const TcdConfig& cfg) {
        if (!tcd_config_valid(cfg)) return false;
        if (!disable()) return false;

        route(cfg.route);
        regs().CTRLA = static_cast<uint8_t>(               // ENABLE = 0: the protected bits land
            static_cast<uint8_t>(cfg.clock) |
            static_cast<uint8_t>(cfg.sync_prescaler) |
            static_cast<uint8_t>(cfg.count_prescaler));
        regs().CTRLB = static_cast<uint8_t>(cfg.waveform);
        regs().CTRLC = static_cast<uint8_t>(
            (cfg.compare_override ? TCD_CMPOVR_bm : 0) |
            (cfg.auto_update ? TCD_AUPDATE_bm : 0) |
            (cfg.fifty_percent ? TCD_FIFTY_bm : 0) |
            (cfg.wo_c == TcdWaveformSelect::pwm_b ? TCD_CMPCSEL_bm : 0) |
            (cfg.wo_d == TcdWaveformSelect::pwm_b ? TCD_CMPDSEL_bm : 0));
        regs().CTRLD = static_cast<uint8_t>(
            (cfg.compare_a_value & 0x0Fu) |
            static_cast<uint8_t>((cfg.compare_b_value & 0x0Fu) << 4));
        regs().EVCTRLA = event_bits(cfg.input_a);
        regs().EVCTRLB = event_bits(cfg.input_b);
        regs().INPUTCTRLA = static_cast<uint8_t>(cfg.input_a.mode);
        regs().INPUTCTRLB = static_cast<uint8_t>(cfg.input_b.mode);
        regs().INTCTRL = 0;
        regs().DBGCTRL = static_cast<uint8_t>(
            (cfg.debug_run ? TCD_DBGRUN_bm : 0) | (cfg.fault_on_debug ? TCD_FAULTDET_bm : 0));
        regs().DLYCTRL = static_cast<uint8_t>(
            static_cast<uint8_t>(cfg.delay) |
            static_cast<uint8_t>(cfg.delay_trigger) |
            static_cast<uint8_t>(cfg.delay_prescaler));
        regs().DLYVAL = cfg.delay_value;
        regs().DITCTRL = static_cast<uint8_t>(cfg.dither_select);
        regs().DITVAL = static_cast<uint8_t>(cfg.dither & 0x0Fu);

        // The compares, low byte first (the high byte of CMPBCLR is the
        // AUPDATE trigger, so it goes last of all).
        write12(regs().CMPASETL, regs().CMPASETH, cfg.compare_a_set);
        write12(regs().CMPACLRL, regs().CMPACLRH, cfg.compare_a_clear);
        write12(regs().CMPBSETL, regs().CMPBSETH, cfg.compare_b_set);
        write12(regs().CMPBCLRL, regs().CMPBCLRH, cfg.compare_b_clear);

        // FAULTCTRL is CCP-protected (IOREG key) and claims the pins.
        fault_control(cfg.enable_woa, cfg.enable_wob, cfg.enable_woc, cfg.enable_wod,
                      cfg.fault_woa, cfg.fault_wob, cfg.fault_woc, cfg.fault_wod);
        claim_pins(cfg);

        regs().INTFLAGS = static_cast<uint8_t>(TCD_OVF_bm | TCD_TRIGA_bm | TCD_TRIGB_bm);
        regs().STATUS = static_cast<uint8_t>(TCD_PWMACTA_bm | TCD_PWMACTB_bm);
        route_ = cfg.route;
        outputs_ = static_cast<uint8_t>((cfg.enable_woa ? 1u : 0u) | (cfg.enable_wob ? 2u : 0u) |
                                        (cfg.enable_woc ? 4u : 0u) | (cfg.enable_wod ? 8u : 0u));
        return cfg.enable ? enable() : true;
    }

    /// Hand everything back: the peripheral disabled, every output
    /// released in FAULTCTRL, the claimed pins back to PORT inputs, the
    /// route back to DEFAULT, so nothing init() set up is left behind.
    /// Setup context; false when disable() did not complete (one of its
    /// ENRDY waits ran out), the rest done anyway.
    static bool release() {
        const bool down = disable();
        fault_control(false, false, false, false, false, false, false, false);
        release_pins();
        regs().INTCTRL = 0;
        regs().INTFLAGS = static_cast<uint8_t>(TCD_OVF_bm | TCD_TRIGA_bm | TCD_TRIGB_bm);
        PORTMUX.TCDROUTEA = static_cast<uint8_t>(PORTMUX.TCDROUTEA & ~PORTMUX_TCD0_gm);
        outputs_ = 0;
        route_ = TcdRoute::def;
        return down;
    }

    // ---- discipline 1: ENABLE under ENRDY ---------------------------------

    /// STATUS.ENRDY: the ENABLE bit is synchronized and writable again.
    static bool enable_ready() { return (regs().STATUS & TCD_ENRDY_bm) != 0; }
    static bool wait_enable_ready(uint16_t spins = tcd_sync_spins) {
        while (spins--) {
            if (enable_ready()) return true;
        }
        return false;
    }
    /// Enable under the discipline; false when the window never opened
    /// (a CLK_TCD source that is not running is the usual cause).
    static bool enable(uint16_t spins = tcd_sync_spins) {
        if (!wait_enable_ready(spins)) return false;
        regs().CTRLA |= TCD_ENABLE_bm;
        return true;
    }
    /// Disable immediately (the counter stops as soon as the write is
    /// synchronized). For "at the end of the cycle" use disable_at_end().
    static bool disable(uint16_t spins = tcd_sync_spins) {
        if (!wait_enable_ready(spins)) return false;
        regs().CTRLA &= static_cast<uint8_t>(~TCD_ENABLE_bm);
        return wait_enable_ready(spins);
    }
    static bool enabled() { return (regs().CTRLA & TCD_ENABLE_bm) != 0; }

    // ---- discipline 2: the CTRLE strobes under CMDRDY ----------------------

    /// STATUS.CMDRDY: the previous command reached the TCD domain.
    static bool command_ready() { return (regs().STATUS & TCD_CMDRDY_bm) != 0; }
    static bool wait_command_ready(uint16_t spins = tcd_sync_spins) {
        while (spins--) {
            if (command_ready()) return true;
        }
        return false;
    }

    /// Load the double-buffered registers now (CTRLE.SYNC).
    static bool sync(uint16_t spins = tcd_sync_spins) { return strobe(TCD_SYNC_bm, spins); }
    /// Load them at the end of the next TCD cycle (CTRLE.SYNCEOC).
    static bool sync_at_end(uint16_t spins = tcd_sync_spins) { return strobe(TCD_SYNCEOC_bm, spins); }
    /// Restart the counter (CTRLE.RESTART) - the escape from input mode 7.
    static bool restart(uint16_t spins = tcd_sync_spins) { return strobe(TCD_RESTART_bm, spins); }
    /// Capture the counter into CAPTUREA / CAPTUREB by software.
    static bool software_capture_a(uint16_t spins = tcd_sync_spins) {
        return strobe(TCD_SCAPTUREA_bm, spins) && wait_command_ready(spins);
    }
    static bool software_capture_b(uint16_t spins = tcd_sync_spins) {
        return strobe(TCD_SCAPTUREB_bm, spins) && wait_command_ready(spins);
    }
    /// Disable at the end of the TCD cycle (CTRLE.DISEOC). ENRDY stays
    /// low until the TCD has actually gone down (25.5.5).
    static bool disable_at_end(uint16_t spins = tcd_sync_spins) { return strobe(TCD_DISEOC_bm, spins); }

    // ---- the double-buffered compares -------------------------------------
    //
    // Written low byte first. With CTRLC.AUPDATE set, the write of
    // CMPBCLR's high byte is itself the end-of-cycle synchronization
    // request (25.5.3), which is why compare_b_clear() is the verb an
    // auto-updating application calls last.

    static bool compare_a_set(uint16_t v, uint16_t spins = tcd_sync_spins) {
        if (!buffer_ready(spins)) return false;
        write12(regs().CMPASETL, regs().CMPASETH, v);
        return true;
    }
    static bool compare_a_clear(uint16_t v, uint16_t spins = tcd_sync_spins) {
        if (!buffer_ready(spins)) return false;
        write12(regs().CMPACLRL, regs().CMPACLRH, v);
        return true;
    }
    static bool compare_b_set(uint16_t v, uint16_t spins = tcd_sync_spins) {
        if (!buffer_ready(spins)) return false;
        write12(regs().CMPBSETL, regs().CMPBSETH, v);
        return true;
    }
    static bool compare_b_clear(uint16_t v, uint16_t spins = tcd_sync_spins) {
        if (!buffer_ready(spins)) return false;
        write12(regs().CMPBCLRL, regs().CMPBCLRH, v);
        return true;
    }
    /// The double-buffer discipline for one compare or dither write: CMDRDY
    /// while the TCD runs (25.3.3.1); none while it is disabled, where the
    /// initialization sequence writes the compares before the enable with
    /// no check (25.3.2, as init() does) and the enable loads them - so a
    /// request a write made while disabled (AUPDATE's CMPBCLR high byte)
    /// never holds a later write back. ENABLE is asked at every poll: a TCD
    /// going down under a stop_at_end() ends the wait. The CMDRDY wait is
    /// also what keeps a write from riding an update already requested: the
    /// window reopens once the request has been taken with the buffers'
    /// values - before the end of the cycle, about 83 % into a 43.7 ms one
    /// after a SYNCEOC at its start - and a write made then is loaded by
    /// the next update alone (test_avr_tcd o legs 8 and 9, measured). False
    /// when a running TCD's window never opened.
    static bool buffer_ready(uint16_t spins) {
        while (spins--) {
            if (!enabled() || command_ready()) return true;
        }
        return !enabled() || command_ready();
    }
    static uint16_t compare_a_set() { return read12(regs().CMPASETL, regs().CMPASETH); }
    static uint16_t compare_a_clear() { return read12(regs().CMPACLRL, regs().CMPACLRH); }
    static uint16_t compare_b_set() { return read12(regs().CMPBSETL, regs().CMPBSETH); }
    static uint16_t compare_b_clear() { return read12(regs().CMPBCLRL, regs().CMPBCLRH); }

    /// DITVAL is double-buffered too (25.5.17): the new fraction is
    /// adopted at the next update condition.
    static bool dither(uint8_t v, uint16_t spins = tcd_sync_spins) {
        if (v > 0x0F) return false;
        if (!buffer_ready(spins)) return false;
        regs().DITVAL = v;
        return true;
    }
    static uint8_t dither() { return static_cast<uint8_t>(regs().DITVAL & TCD_DITHER_gm); }

    // ---- the captures (25.5.19, 25.5.20) ----------------------------------
    //
    // Read low byte then high byte: the read of the high byte is what
    // releases the capture buffer for the next capture. The pair is
    // performed here, so no caller can half-read one.

    static uint16_t capture_a() { return read12(regs().CAPTUREAL, regs().CAPTUREAH); }
    static uint16_t capture_b() { return read12(regs().CAPTUREBL, regs().CAPTUREBH); }

    // ---- discipline 3: the static registers, only while disabled -----------
    //
    // Each of these returns false and writes nothing while the TCD is
    // enabled (25.3.3.1: "Static registers cannot be updated while the
    // TCD is enabled").

    static bool waveform(TcdWaveform w) {
        if (enabled()) return false;
        regs().CTRLB = static_cast<uint8_t>(w);
        return true;
    }
    static TcdWaveform waveform() {
        return static_cast<TcdWaveform>(regs().CTRLB & TCD_WGMODE_gm);
    }
    static bool clock(TcdClock c, TcdSyncPrescaler s, TcdCountPrescaler p) {
        if (enabled()) return false;
        regs().CTRLA = static_cast<uint8_t>(static_cast<uint8_t>(c) | static_cast<uint8_t>(s) |
                                            static_cast<uint8_t>(p));
        return true;
    }
    static TcdClock clock() { return static_cast<TcdClock>(regs().CTRLA & TCD_CLKSEL_gm); }
    static bool input_mode_a(TcdInputMode m) {
        if (enabled()) return false;
        regs().INPUTCTRLA = static_cast<uint8_t>(m);
        return true;
    }
    static bool input_mode_b(TcdInputMode m) {
        if (enabled()) return false;
        regs().INPUTCTRLB = static_cast<uint8_t>(m);
        return true;
    }
    static bool event_input_a(const TcdEventInput& e) {
        if (enabled()) return false;
        regs().EVCTRLA = event_bits(e);
        regs().INPUTCTRLA = static_cast<uint8_t>(e.mode);
        return true;
    }
    static bool event_input_b(const TcdEventInput& e) {
        if (enabled()) return false;
        regs().EVCTRLB = event_bits(e);
        regs().INPUTCTRLB = static_cast<uint8_t>(e.mode);
        return true;
    }
    /// CTRLC's output plumbing: the override switch, the auto-update
    /// path, the fifty-percent mirror, and which waveform WOC/WOD copy.
    static bool output_control(bool override_values, bool auto_update, bool fifty,
                               TcdWaveformSelect c, TcdWaveformSelect d) {
        if (enabled()) return false;
        regs().CTRLC = static_cast<uint8_t>(
            (override_values ? TCD_CMPOVR_bm : 0) | (auto_update ? TCD_AUPDATE_bm : 0) |
            (fifty ? TCD_FIFTY_bm : 0) |
            (c == TcdWaveformSelect::pwm_b ? TCD_CMPCSEL_bm : 0) |
            (d == TcdWaveformSelect::pwm_b ? TCD_CMPDSEL_bm : 0));
        return true;
    }
    /// CTRLD: the level each waveform takes in each of the four states
    /// (tables 25-12 and 25-13), in force only with the override on.
    static bool output_values(uint8_t a_values, uint8_t b_values) {
        if (enabled()) return false;
        if (a_values > 0x0F || b_values > 0x0F) return false;
        regs().CTRLD = static_cast<uint8_t>(a_values | static_cast<uint8_t>(b_values << 4));
        return true;
    }
    /// FAULTCTRL, under CCP: which outputs are enabled on their pins and
    /// what level each takes while a fault is active. Enabled outputs
    /// are also driven as PORT outputs by claim_pins()/init().
    static void fault_control(bool en_a, bool en_b, bool en_c, bool en_d,
                              bool val_a, bool val_b, bool val_c, bool val_d) {
        const uint8_t v = static_cast<uint8_t>(
            (en_a ? TCD_CMPAEN_bm : 0) | (en_b ? TCD_CMPBEN_bm : 0) |
            (en_c ? TCD_CMPCEN_bm : 0) | (en_d ? TCD_CMPDEN_bm : 0) |
            (val_a ? TCD_CMPA_bm : 0) | (val_b ? TCD_CMPB_bm : 0) |
            (val_c ? TCD_CMPC_bm : 0) | (val_d ? TCD_CMPD_bm : 0));
        _PROTECTED_WRITE(TCD0.FAULTCTRL, v);
    }
    static uint8_t fault_control() { return regs().FAULTCTRL; }

    /// The delay block (25.3.3.4.1, 25.3.4.1): input blanking OR the
    /// programmable output event - never both, the register field says
    /// so. Static: the TCD must be down.
    static bool delay(TcdDelaySelect sel, TcdDelayTrigger trig, TcdDelayPrescaler pre,
                      uint8_t value) {
        if (enabled()) return false;
        regs().DLYCTRL = static_cast<uint8_t>(static_cast<uint8_t>(sel) |
                                              static_cast<uint8_t>(trig) |
                                              static_cast<uint8_t>(pre));
        regs().DLYVAL = value;
        return true;
    }
    static bool input_blanking_enabled() {
        return (regs().DLYCTRL & TCD_DLYSEL_gm) == static_cast<uint8_t>(TCD_DLYSEL_INBLANK_gc);
    }
    static bool output_event_enabled() {
        return (regs().DLYCTRL & TCD_DLYSEL_gm) == static_cast<uint8_t>(TCD_DLYSEL_EVENT_gc);
    }
    /// The blanking window / event delay in CLK_TCD_SYNC cycles:
    /// DLYPRESC x (DLYVAL + 1). 25.3.4.1 writes DLYPRESC x DLYVAL; the
    /// silicon counts one prescaled tick more - measured on PROGEV, from
    /// its CMPASET trigger, at DIV1 x 200, DIV2 x 200, DIV4 x 100 and
    /// DIV8 x 50 (test_avr_tcd l), and input blanking runs on the same
    /// delay counter (25.3.4.1: "the same logic").
    static uint16_t delay_cycles() {
        const TcdDelayPrescaler p =
            static_cast<TcdDelayPrescaler>(regs().DLYCTRL & TCD_DLYPRESC_gm);
        return static_cast<uint16_t>(tcd_delay_divisor(p) *
                                     (static_cast<uint16_t>(regs().DLYVAL) + 1u));
    }

    // ---- status, flags, interrupts ----------------------------------------

    /// STATUS.PWMACTA/B: toggle detectors, cleared by writing a one.
    /// Read and clear in one verb, so "did this waveform move since I
    /// last asked?" is one call. A plain store of the two bits: an RMW
    /// would write back CMDRDY/ENRDY too.
    ///
    /// Measured: the chapter says "each time the WOx output toggles",
    /// and the pad is not what it watches. With an input mode holding
    /// the outputs off (mode 4, mode 10) the pins provably stand still
    /// and PWMACT keeps setting - it follows the waveform generator
    /// behind the fault override. The W1C clear itself is sound (with
    /// the TCD disabled the bits stay down). To ask about the pad, read
    /// the pin.
    static TcdActivity take_pwm_activity() {
        const uint8_t s = regs().STATUS;
        regs().STATUS = static_cast<uint8_t>(TCD_PWMACTA_bm | TCD_PWMACTB_bm);
        return {(s & TCD_PWMACTA_bm) != 0, (s & TCD_PWMACTB_bm) != 0};
    }
    static void clear_pwm_activity() {
        regs().STATUS = static_cast<uint8_t>(TCD_PWMACTA_bm | TCD_PWMACTB_bm);
    }

    static bool ovf_flag() { return (regs().INTFLAGS & TCD_OVF_bm) != 0; }
    static bool trig_a_flag() { return (regs().INTFLAGS & TCD_TRIGA_bm) != 0; }
    static bool trig_b_flag() { return (regs().INTFLAGS & TCD_TRIGB_bm) != 0; }
    static void clear_ovf() { regs().INTFLAGS = TCD_OVF_bm; }
    static void clear_trig_a() { regs().INTFLAGS = TCD_TRIGA_bm; }
    static void clear_trig_b() { regs().INTFLAGS = TCD_TRIGB_bm; }
    static void clear_flags() {
        regs().INTFLAGS = static_cast<uint8_t>(TCD_OVF_bm | TCD_TRIGA_bm | TCD_TRIGB_bm);
    }

    static void enable_ovf_interrupt(bool on) { irq(TCD_OVF_bm, on); }
    static void enable_trig_a_interrupt(bool on) { irq(TCD_TRIGA_bm, on); }
    static void enable_trig_b_interrupt(bool on) { irq(TCD_TRIGB_bm, on); }

    /// ISR body for TCD0_OVF_vect: one TCD cycle finished, flag cleared.
    [[gnu::always_inline]] static void ovf() { regs().INTFLAGS = TCD_OVF_bm; }
    /// ISR body for TCD0_TRIG_vect: which input triggered, both cleared.
    /// With EVCTRLx.ACTION = capture, the matching capture_a()/b() is
    /// then ready to be read.
    [[gnu::always_inline]] static TcdTriggers take_triggers() {
        const uint8_t f = regs().INTFLAGS;
        regs().INTFLAGS = static_cast<uint8_t>(f & (TCD_TRIGA_bm | TCD_TRIGB_bm));
        return {(f & TCD_TRIGA_bm) != 0, (f & TCD_TRIGB_bm) != 0};
    }

    // ---- events -------------------------------------------------------------

    /// Input A takes its event from channel ch (TRIGEI stays as the
    /// configuration left it: listening alone arms nothing).
    template <uint8_t ch>
    static void input_a_on(EventChannel<ch> c) { InputA::listen(c); }
    template <uint8_t ch>
    static void input_b_on(EventChannel<ch> c) { InputB::listen(c); }
    static void input_a_off() { InputA::unlisten(); }
    static void input_b_off() { InputB::unlisten(); }

    /// The route in force and the outputs init() claimed (bit 0 = WOA).
    static TcdRoute route() { return route_; }
    static uint8_t claimed_outputs() { return outputs_; }

    /// Drive the pins of the enabled outputs. The branch for a position
    /// this package lacks is compiled out (a runtime `if` would
    /// instantiate a Pin on a missing port and kill the whole instance);
    /// tcd_config_valid() has already refused such a configuration.
    static void claim_pins(const TcdConfig& cfg) {
        pin_dir<TcdOutput::woa>(cfg.route, cfg.enable_woa, true);
        pin_dir<TcdOutput::wob>(cfg.route, cfg.enable_wob, true);
        pin_dir<TcdOutput::woc>(cfg.route, cfg.enable_woc, true);
        pin_dir<TcdOutput::wod>(cfg.route, cfg.enable_wod, true);
    }

private:
    static void irq(uint8_t bit, bool on) {
        if (on) regs().INTCTRL |= bit;
        else regs().INTCTRL &= static_cast<uint8_t>(~bit);
    }

    static bool strobe(uint8_t bit, uint16_t spins) {
        if (!wait_command_ready(spins)) return false;
        regs().CTRLE = bit;
        return true;
    }

    static uint8_t event_bits(const TcdEventInput& e) {
        return static_cast<uint8_t>(
            (e.enable ? TCD_TRIGEI_bm : 0) |
            (e.action == TcdEventAction::capture ? TCD_ACTION_bm : 0) |
            (e.rising ? TCD_EDGE_bm : 0) |
            static_cast<uint8_t>(e.config));
    }

    static void route(TcdRoute r) {
        PORTMUX.TCDROUTEA = static_cast<uint8_t>((PORTMUX.TCDROUTEA & ~PORTMUX_TCD0_gm) |
                                                 static_cast<uint8_t>(r));
    }

    static void release_pins() {
        const uint8_t claimed = outputs_;
        pin_dir<TcdOutput::woa>(route_, (claimed & 1u) != 0, false);
        pin_dir<TcdOutput::wob>(route_, (claimed & 2u) != 0, false);
        pin_dir<TcdOutput::woc>(route_, (claimed & 4u) != 0, false);
        pin_dir<TcdOutput::wod>(route_, (claimed & 8u) != 0, false);
    }

    /// Drive (or release) the pin one output takes on `r`, if this
    /// package has it. Every route/output pair whose port is absent here
    /// compiles to nothing.
    template <TcdOutput o>
    static void pin_dir(TcdRoute r, bool active, bool as_output) {
        if (!active) return;
        apply_dir<TcdRoute::def, o>(r, as_output);
        apply_dir<TcdRoute::alt1, o>(r, as_output);
        apply_dir<TcdRoute::alt2, o>(r, as_output);
        apply_dir<TcdRoute::alt3, o>(r, as_output);
    }
    template <TcdRoute r, TcdOutput o>
    static void apply_dir(TcdRoute want, bool as_output) {
        if constexpr (tcd_pin(r, o).bonded) {
            using P = Pin<tcd_pin(r, o).port, tcd_pin(r, o).pin>;
            if (want == r) {
                if (as_output) P::output(); else P::input();
            }
        } else {
            (void)want;
            (void)as_output;
        }
    }

    static void write12(volatile uint8_t& lo, volatile uint8_t& hi, uint16_t v) {
        const uint16_t m = static_cast<uint16_t>(v & tcd_compare_max);
        lo = static_cast<uint8_t>(m);
        hi = static_cast<uint8_t>(m >> 8);
    }
    static uint16_t read12(volatile uint8_t& lo, volatile uint8_t& hi) {
        const uint8_t l = lo;                 // LOW first
        const uint8_t h = hi;                 // the HIGH read releases the buffer
        return static_cast<uint16_t>((static_cast<uint16_t>(h) << 8) | l);
    }

    static inline TcdRoute route_ = TcdRoute::def;
    static inline uint8_t outputs_ = 0;
};

// ---- the task ---------------------------------------------------------------

/// What a TcdPwm is asked for.
struct TcdPwmConfig {
    TcdClock clock = TcdClock::clkper;
    TcdSyncPrescaler sync_prescaler = TcdSyncPrescaler::div1;
    TcdCountPrescaler count_prescaler = TcdCountPrescaler::div1;

    /// The rate of the selected clock source, before the prescalers.
    /// Ignored (and taken from the clock object) when clock == clkper.
    uint32_t source_hz = 0;

    /// The cycle rate wanted, in hertz. 0 means "use period_ticks".
    uint32_t hz = 0;
    /// The cycle length in counter ticks, when hz is 0.
    uint16_t period_ticks = 0;

    /// The dead time inserted on both edges, in counter ticks.
    uint16_t dead_time_ticks = 0;

    /// The initial on-time of WOA, in counter ticks (0 = half of what
    /// is left after the two dead times).
    uint16_t duty_ticks = 0;

    bool woc = false;                                   ///< also drive WOC
    bool wod = false;                                   ///< also drive WOD
    TcdWaveformSelect wo_c = TcdWaveformSelect::pwm_a;
    TcdWaveformSelect wo_d = TcdWaveformSelect::pwm_b;

    /// Which level each output takes while an input event faults it.
    bool fault_high_a = false;
    bool fault_high_b = false;

    /// Update the double buffers at the end of the cycle automatically,
    /// the moment CMPBCLR's high byte is written (CTRLC.AUPDATE). With
    /// this off, duty() is followed by sync_at_end() when the caller
    /// wants the change on a cycle boundary.
    bool auto_update = false;
};

/// The cycle a TcdPwmConfig asks for, in counter ticks at `cnt_hz`: the
/// rate in hertz rounded to the nearest period, or `period_ticks` when
/// the rate is 0; 0 when the period is outside 4..4096 ticks (12 bits),
/// leaves no room for the two dead times, or a rate in hertz meets a
/// stopped counter. The test TcdPwm's init() makes, for its clock verbs.
constexpr uint32_t tcd_pwm_period(uint32_t cnt_hz, uint32_t hz, uint16_t period_ticks, uint16_t dead) {
    uint32_t period = period_ticks;
    if (hz != 0) {
        if (cnt_hz == 0) return 0;
        period = (cnt_hz + hz / 2u) / hz;
    }
    if (period < 4 || period > static_cast<uint32_t>(tcd_compare_max) + 1u) return 0;
    if (static_cast<uint32_t>(dead) * 2u + 2u > period) return 0;
    return period;
}

/**
 * TcdPwm<route>: the complementary pair with dead time - what this
 * timer is for. One ramp mode, the TCD cycle laid out as
 *
 *     0 .. CMPASET        dead time A   (both outputs low)
 *     CMPASET .. CMPACLR  on-time A     (WOA high)
 *     CMPACLR .. CMPBSET  dead time B   (both outputs low)
 *     CMPBSET .. CMPBCLR  on-time B     (WOB high)
 *
 * so CMPASET = dead - 1, CMPACLR = CMPASET + duty, CMPBSET = CMPACLR +
 * dead and CMPBCLR = period - 1. duty(v) moves the pair CMPACLR /
 * CMPBSET through the double buffers, which is why the two dead times
 * stay exactly what they were asked to be at every duty.
 *
 * Not a PwmChannel: `max` here is a run-time value (period minus the two
 * dead times), and the concept wants a compile-time one. A half-bridge
 * driver is not a dimmable LED.
 *
 * A ClockUser: commit() re-derives the period from the new CLK_PER when
 * the TCD is clocked from CLK_PER and the caller asked for a frequency,
 * keeps the dead times never shorter in time than configured and the
 * duty the program asked as the same fraction of the period, and writes
 * the four compares alone; prepare() refuses a clock at which that
 * geometry does not fit. With a period in ticks only the counter's rate
 * moves (counter_hz(), cycle_hz()) unless a faster counter makes the dead
 * times grow. A TCD on OSCHF, the PLL or EXTCLK does not move with the
 * main clock at all, and a released task, or one whose TCD the program
 * has reconfigured through the resource, owns no timer: commit() then
 * leaves it alone.
 *
 *   using Pwm = brio::TcdPwm<brio::TcdRoute::def>;
 *   Pwm::init(clock, {.clock = brio::TcdClock::pll, .source_hz = 48'000'000,
 *                     .hz = 100'000, .dead_time_ticks = 12});
 *   Pwm::duty(Pwm::max() / 4);
 */
template <TcdRoute route>
struct TcdPwm {
    TcdPwm() = delete;
    static_assert(tcd_route_exists(route), "this package does not offer this TCD route");
    static_assert(tcd_pin(route, TcdOutput::woa).bonded &&
                  tcd_pin(route, TcdOutput::wob).bonded,
                  "a complementary pair needs both WOA and WOB bonded on this route");

    using T = Tcd<0>;

    /// Configure and start. False when the geometry does not fit 12
    /// bits, when the requested rate is not reachable, or when the
    /// resource refuses the configuration - Tcd<0>::init(), whose false
    /// includes an ENRDY window that never opened. Setup context, after
    /// the clock task; it claims WOA, WOB and the asked WOC/WOD pins.
    template <typename Clock>
    static bool init(Clock clock_obj, const TcdPwmConfig& cfg) {
        static_assert(clock_follows<Clock, TcdPwm>(),
                      "TcdPwm on a DynamicClock that does not list it: a TCD clocked "
                      "from CLK_PER would silently change frequency");
        if constexpr (!Clock::is_static) {
            const uint32_t src_hz = source_rate(clock_hz(clock_obj), cfg);
            // Refused for its rate: nothing written, every kept figure as
            // it was (apply() would refuse here before writing anything).
            if (tcd_pwm_period(tcd_counter_hz(src_hz, cfg.sync_prescaler, cfg.count_prescaler),
                               cfg.hz, cfg.period_ticks, cfg.dead_time_ticks) == 0) {
                return false;
            }
            const Kept was = kept();
            cfg_ = cfg;
            if (apply(src_hz)) {
                dead_hz_ = counter_hz_;              // the rate the dead times were asked at
                return true;
            }
            // Refused by the resource, after apply() wrote the figures: the
            // timer still running runs what was kept, and a timer left off
            // (the final ENRDY window, or one stopped before) runs nothing
            // the task follows.
            restore(was);
            if (!T::enabled()) {
                period_ = 0;
                max_ = 0;
            }
            return false;
        }
        cfg_ = cfg;
        return apply(source_rate(clock_hz(clock_obj), cfg));
    }

    /// ClockUser (util/clock.hpp): only a running task on a TCD clocked
    /// from CLK_PER has anything to follow - one released, or never
    /// started, owns no timer, one on OSCHF, the PLL or EXTCLK does not
    /// move, and one whose TCD no longer holds what the task wrote (the
    /// clock and prescalers, one ramp, CTRLC's output plumbing, FAULTCTRL,
    /// CMPBCLR: holds()) has been given to another driver or reconfigured
    /// through the resource; those answer ready and commit nothing.
    /// serves() is true for every rate (the configuration is a run-time
    /// figure). The dead times are kept in TIME, never shorter than
    /// configured (dead_at(): rounded up to whole ticks at the new
    /// counter rate; with a period in ticks they only grow). prepare()
    /// answers `cannot` when, at `clk_per_hz`, a rate asked in hertz gives a
    /// period outside 4..4096 ticks, or the period leaves no room for the
    /// two dead times so kept (init()'s refusals at that rate), `ready`
    /// otherwise: the counter runs free, nothing is in flight. commit()
    /// re-derives the geometry - the period, the dead times as kept, the
    /// duty kept as the fraction of the period it was asked at
    /// (kept_duty()) - and writes the four compares alone (reapply()): no
    /// static register, no enable, no pin, no interrupt enable, so what the
    /// program set beside the task (an event input, a fault, the delay
    /// block, the dither) stays, and a TCD the program stopped stays off.
    /// For a period in ticks whose dead times stand as they are, no
    /// register depends on the rate. Either way counter_hz() and cycle_hz()
    /// then tell the counter's rate at `clk_per_hz` - also at a rate
    /// prepare() would refuse, where commit() writes no register and
    /// fail_over() answers false. Where a CMDRDY window never opens, every
    /// figure stays as it was and fail_over() answers false. prepare()
    /// never waits; a commit() and a fail_over() that re-derive wait in
    /// bounded polls (tcd_sync_spins reads each) - for ENRDY once, out to
    /// the end of a cycle a stop_at_end() left in flight, then for CMDRDY
    /// before each compare and the strobe. Under a dynamic clock the commit
    /// is a second driver of the compares: duty() is then called from main
    /// context alone, as the commit is. Main context.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t clk_per_hz) {
        if (!on_clk_per() || !holds()) return ClockReady::ready;
        return period_at(clk_per_hz) != 0 ? ClockReady::ready : ClockReady::cannot;
    }
    static void commit(uint32_t clk_per_hz) { (void)follow(clk_per_hz); }
    static bool fail_over(uint32_t clk_per_hz) { return follow(clk_per_hz); }

    /// The largest on-time WOA can be asked for: the cycle minus the two
    /// dead times. 0 before a successful init().
    static uint16_t max() { return max_; }
    /// The cycle length in counter ticks, and the counter's rate.
    static uint16_t period_ticks() { return period_; }
    static uint16_t dead_ticks() { return dead_; }
    static uint32_t counter_hz() { return counter_hz_; }
    /// The TCD cycle rate this geometry produces.
    static uint32_t cycle_hz() { return period_ ? counter_hz_ / period_ : 0; }

    /// WOA on-time in counter ticks; WOB takes the rest of the cycle
    /// minus the two dead times. Goes through the double buffers, so it
    /// lands at the next synchronization: at the end of the cycle by
    /// itself with auto_update, otherwise at the caller's sync() /
    /// sync_at_end(). False when v exceeds max() or when a CMDRDY wait
    /// (tcd_sync_spins polls before each of the two or three compare
    /// writes) runs out. The writes are not atomic against another
    /// caller: one context drives the duty.

    static bool duty(uint16_t v) {
        if (period_ == 0 || v > max_) return false;
        const uint16_t a_clr = static_cast<uint16_t>(a_set_ + v);
        const uint16_t b_set = static_cast<uint16_t>(a_clr + dead_);
        if (b_set > period_ - 1u) return false;
        if (!T::compare_a_clear(a_clr)) return false;
        if (!T::compare_b_set(b_set)) return false;
        duty_ = v;
        requested_ = true;                   // the program's request: a round scales from it
        // With AUPDATE the write of CMPBCLR's high byte is the request,
        // so rewriting the (unchanged) period is what schedules the
        // update - and it costs nothing else.
        if (cfg_.auto_update) return T::compare_b_clear(static_cast<uint16_t>(period_ - 1u));
        return true;
    }
    static uint16_t duty() { return duty_; }

    /// Adopt the pending duty now, or at the end of the cycle.
    static bool sync() { return T::sync(); }
    static bool sync_at_end() { return T::sync_at_end(); }

    /// Stop at the end of the cycle (both outputs low first), or now.
    static bool stop_at_end() { return T::disable_at_end(); }
    static bool stop() { return T::disable(); }
    static bool start() { return T::enable(); }
    static bool release() { period_ = 0; max_ = 0; return T::release(); }

private:
    /// Running (period_ is 0 before init() and after release()) and
    /// counting CLK_PER.
    static bool on_clk_per() { return period_ != 0 && cfg_.clock == TcdClock::clkper; }

    /// The TCD still holds the configuration the task wrote: CTRLA's clock
    /// and the two prescalers (ENABLE aside: a task the program stopped is
    /// still the task's), one ramp in CTRLB, CTRLC's output plumbing
    /// (AUPDATE as asked, CMPCSEL/CMPDSEL, no override, no FIFTY),
    /// FAULTCTRL's outputs and fault levels, and CMPBCLR = period - 1. Any
    /// other driver's configuration, or the program's own through the
    /// resource, differs in one of them unless it is this geometry's
    /// complementary pair by another name. Six 8-bit loads (CTRLA, CTRLB,
    /// CTRLC, FAULTCTRL, and CMPBCLR's two: the TCD reads its compares a
    /// byte at a time, no TEMP register among them, 25.4); main context.
    static bool holds() {
        auto& r = T::regs();
        const TcdConfig c = config();
        const uint8_t ctrla = static_cast<uint8_t>(static_cast<uint8_t>(c.clock) |
                                                   static_cast<uint8_t>(c.sync_prescaler) |
                                                   static_cast<uint8_t>(c.count_prescaler));
        const uint8_t ctrlc = static_cast<uint8_t>(
            (c.auto_update ? TCD_AUPDATE_bm : 0) |
            (c.wo_c == TcdWaveformSelect::pwm_b ? TCD_CMPCSEL_bm : 0) |
            (c.wo_d == TcdWaveformSelect::pwm_b ? TCD_CMPDSEL_bm : 0));
        const uint8_t fault = static_cast<uint8_t>(
            TCD_CMPAEN_bm | TCD_CMPBEN_bm |
            (c.enable_woc ? TCD_CMPCEN_bm : 0) | (c.enable_wod ? TCD_CMPDEN_bm : 0) |
            (c.fault_woa ? TCD_CMPA_bm : 0) | (c.fault_wob ? TCD_CMPB_bm : 0) |
            (c.fault_woc ? TCD_CMPC_bm : 0) | (c.fault_wod ? TCD_CMPD_bm : 0));
        return (r.CTRLA & static_cast<uint8_t>(~TCD_ENABLE_bm)) == ctrla &&
               r.CTRLB == static_cast<uint8_t>(TcdWaveform::one_ramp) && r.CTRLC == ctrlc &&
               r.FAULTCTRL == fault && T::compare_b_clear() == c.compare_b_clear;
    }

    /// The duty a round keeps (25.3.3.2.1: in one ramp the on-time of WOA is
    /// CMPACLR - CMPASET ticks of a cycle CMPBCLR + 1 ticks long, so the
    /// fraction of the cycle WOA drives is duty / period): `duty` ticks of
    /// a `from`-tick period scaled to a `to`-tick one, rounded to the
    /// nearest tick (a half tick up), and clipped to `max`, the on-time the
    /// new period leaves after the two dead times (dead_at()). A
    /// rate asked in hertz keeps the cycle's length in time, so the scaled
    /// duty keeps WOA's on-time in time too, to the tick. Widths: duty <=
    /// 4095 and to <= 4096, so the product stays under 2^24; 32 bits.
    static constexpr uint16_t kept_duty(uint16_t duty, uint16_t from, uint16_t to, uint16_t max) {
        const uint32_t scaled = (static_cast<uint32_t>(duty) * to + from / 2u) / from;
        return scaled > max ? max : static_cast<uint16_t>(scaled);
    }

    /// apply()'s geometry test at `clk_per_hz`, through tcd_pwm_period(),
    /// with the dead times dead_at() keeps there: the period in counter
    /// ticks, 0 when it does not fit 12 bits or leaves no room for the two
    /// dead times.
    static uint32_t period_at(uint32_t clk_per_hz) {
        const uint32_t cnt_hz = tcd_counter_hz(clk_per_hz, cfg_.sync_prescaler, cfg_.count_prescaler);
        return tcd_pwm_period(cnt_hz, cfg_.hz, cfg_.period_ticks, dead_at(cnt_hz));
    }

    /// The dead time a round keeps at a counter rate of `cnt_hz`, in ticks:
    /// never shorter in TIME than the one configured, which init() asked
    /// at dead_hz_ - so ceil(dead x cnt_hz / dead_hz_), the time the
    /// configuration gave rounded up to the next whole tick. With a rate in
    /// hertz the dead times follow the counter as the cycle does (fewer
    /// ticks at a slower counter, the same time or a fraction of a tick
    /// more); with a period in ticks the geometry is the program's in
    /// ticks, so they only ever grow, where a faster counter would make
    /// them shorter in time than asked. The configured figure where no
    /// rate was recorded (an init() with a static clock's tag). Widths:
    /// dead <= 4095 and a counter under 2^26 (48 MHz): 64 bits; the
    /// division runs in prepare() and commit() only, never in an image
    /// with a static clock. Saturated at 0xFFFF, which no period holds:
    /// tcd_pwm_period() then refuses.
    static uint16_t dead_at(uint32_t cnt_hz) {
        const uint16_t dead = cfg_.dead_time_ticks;
        if (dead_hz_ == 0 || cnt_hz == dead_hz_ || dead == 0) return dead;
        const uint64_t need = (static_cast<uint64_t>(dead) * cnt_hz + dead_hz_ - 1u) / dead_hz_;
        const uint16_t kept = need > 0xFFFFu ? static_cast<uint16_t>(0xFFFFu) : static_cast<uint16_t>(need);
        return cfg_.hz == 0 && kept < dead ? dead : kept;
    }

    /// commit()'s work, and whether the task follows `clk_per_hz`: true
    /// with nothing to follow (not running, not on CLK_PER, the TCD not the
    /// task's any more) or a period in ticks whose dead times stand as they
    /// are; false, no register written and the counter's rate moved
    /// alone, at a rate the configuration cannot make (the period, or the
    /// dead times dead_at() keeps, do not fit); reapply()'s answer
    /// otherwise.
    static bool follow(uint32_t clk_per_hz) {
        if (!on_clk_per()) return true;
        if (!holds()) {
            // Not the task's any more: the figures dropped, no register
            // touched, so the TCD is never the task's again with a geometry
            // of the old rate (a new init() takes it back).
            period_ = 0;
            max_ = 0;
            return true;
        }
        const uint32_t cnt_hz = tcd_counter_hz(clk_per_hz, cfg_.sync_prescaler, cfg_.count_prescaler);
        const uint16_t dead = dead_at(cnt_hz);
        if (tcd_pwm_period(cnt_hz, cfg_.hz, cfg_.period_ticks, dead) == 0) {
            // A rate the configuration cannot make: no register written,
            // the counter's rate alone follows.
            counter_hz_ = cnt_hz;
            return false;
        }
        if (cfg_.hz == 0 && dead == dead_) {
            // A period in ticks and the dead times as they are: no register
            // depends on the rate.
            counter_hz_ = cnt_hz;
            return true;
        }
        return reapply(clk_per_hz);
    }

    /// Every figure the task keeps, for a refusal to put back.
    struct Kept {
        TcdPwmConfig cfg;
        uint32_t counter_hz;
        uint16_t period, dead, a_set, max, duty, ref_duty, ref_period;
        bool requested;
    };
    static Kept kept() {
        return {cfg_, counter_hz_, period_, dead_, a_set_, max_, duty_, ref_duty_, ref_period_, requested_};
    }
    static void restore(const Kept& k) {
        cfg_ = k.cfg;
        counter_hz_ = k.counter_hz;
        period_ = k.period;
        dead_ = k.dead;
        a_set_ = k.a_set;
        max_ = k.max;
        duty_ = k.duty;
        ref_duty_ = k.ref_duty;
        ref_period_ = k.ref_period;
        requested_ = k.requested;
    }

    /// commit()'s work where the geometry moves: the period (a rate in
    /// hertz), the dead times dead_at() keeps, and the duty the program
    /// asked kept as the same fraction of the period - the four compares
    /// and nothing else. A round changes the counter's rate and nothing
    /// else the TCD holds (its clock source and prescalers stay), so no
    /// static register is written, the TCD is never disabled, and what the
    /// program set beside the task through the resource - the event inputs
    /// and their modes (a fault input), the delay block, the dither, the
    /// interrupt enables - stays as it is. The four compares are written
    /// through the double buffer (25.3.3.1) - under CMDRDY (tcd_sync_spins
    /// polls) where the TCD runs, with no wait where it is off (25.3.2) -
    /// and the update this commit requests loads them at the end of the
    /// cycle in progress (AUPDATE's CMPBCLR high-byte write, or a SYNCEOC
    /// strobe), or the next enable loads them where the TCD is off, read
    /// once ENRDY says a disable in flight has landed (25.5.5: after a
    /// DISEOC strobe ENRDY stays low until the TCD is down). An update requested
    /// before (a duty() under AUPDATE, the program's sync_at_end()) is
    /// pending in the cycle the commit runs in; the CMDRDY wait before the
    /// first compare holds the commit until the request has been taken
    /// with the old values (CMDRDY reopens then, before the cycle ends:
    /// test_avr_tcd o leg 8), and a compare written after it does not ride
    /// that request (letter o leg 9: SYNCEOC and AUPDATE's request, at /1
    /// and at /256, every run), so no update loads a mix of old and new
    /// compares, nor a compare between its two byte stores (no TEMP among
    /// them: no order of whole registers could cover that).
    /// Until they land the old geometry runs at the new rate, as it has
    /// since the switch.
    /// The duty is the program's request - the last duty(v), or init()'s
    /// where duty() was never called - with the period it was asked at
    /// (ref_duty_, ref_period_, taken when requested_ marks a new one),
    /// scaled at every round from that request and clipped to the new
    /// max(): a round trip back to the period it was asked at gives it back
    /// exactly, whatever a round between clipped.
    /// False when a CMDRDY window never opened, and then every figure as it
    /// was before the call (the compares written so far are the TCD's: the
    /// geometry on the wire is then not the task's figures).
    static bool reapply(uint32_t clk_per_hz) {
        const uint32_t cnt_hz = tcd_counter_hz(clk_per_hz, cfg_.sync_prescaler, cfg_.count_prescaler);
        const uint16_t dead = dead_at(cnt_hz);
        const uint32_t period = tcd_pwm_period(cnt_hz, cfg_.hz, cfg_.period_ticks, dead);
        if (period == 0) return false;
        (void)T::wait_enable_ready();        // a stop_at_end() in flight has landed: ENABLE now tells
        const Kept was = kept();
        if (requested_) {                    // a duty() or an init() since the last round: the new request
            ref_duty_ = duty_;
            ref_period_ = period_;
            requested_ = false;
        }
        counter_hz_ = cnt_hz;
        period_ = static_cast<uint16_t>(period);
        dead_ = dead;
        a_set_ = dead == 0 ? 0u : static_cast<uint16_t>(dead - 1u);
        max_ = static_cast<uint16_t>(period_ - 1u - a_set_ - dead_);
        duty_ = kept_duty(ref_duty_, ref_period_, period_, max_);
        const uint16_t a_clr = static_cast<uint16_t>(a_set_ + duty_);
        const uint16_t b_set = static_cast<uint16_t>(a_clr + dead_);
        bool ok = T::compare_a_set(a_set_) && T::compare_a_clear(a_clr) && T::compare_b_set(b_set) &&
                  T::compare_b_clear(static_cast<uint16_t>(period_ - 1u));   // last: with AUPDATE, the request
        if (ok && !cfg_.auto_update && T::enabled()) ok = T::sync_at_end();
        if (!ok) restore(was);
        return ok;
    }

    /// The resource configuration of the geometry kept (apply()'s, field
    /// for field).
    static TcdConfig config() {
        const uint16_t a_clr = static_cast<uint16_t>(a_set_ + duty_);
        const uint16_t b_set = static_cast<uint16_t>(a_clr + dead_);
        TcdConfig c{};
        c.route = route;
        c.clock = cfg_.clock;
        c.sync_prescaler = cfg_.sync_prescaler;
        c.count_prescaler = cfg_.count_prescaler;
        c.waveform = TcdWaveform::one_ramp;
        c.compare_a_set = a_set_;
        c.compare_a_clear = a_clr;
        c.compare_b_set = b_set;
        c.compare_b_clear = static_cast<uint16_t>(period_ - 1u);
        c.auto_update = cfg_.auto_update;
        c.wo_c = cfg_.wo_c;
        c.wo_d = cfg_.wo_d;
        c.enable_woa = true;
        c.enable_wob = true;
        c.enable_woc = cfg_.woc;
        c.enable_wod = cfg_.wod;
        c.fault_woa = cfg_.fault_high_a;
        c.fault_wob = cfg_.fault_high_b;
        c.fault_woc = cfg_.wo_c == TcdWaveformSelect::pwm_a ? cfg_.fault_high_a : cfg_.fault_high_b;
        c.fault_wod = cfg_.wo_d == TcdWaveformSelect::pwm_a ? cfg_.fault_high_a : cfg_.fault_high_b;
        return c;
    }

    static uint32_t source_rate(uint32_t clk_per_hz, const TcdPwmConfig& cfg) {
        return cfg.clock == TcdClock::clkper ? clk_per_hz : cfg.source_hz;
    }

    static bool apply(uint32_t src_hz) {
        const uint32_t cnt_hz = tcd_counter_hz(src_hz, cfg_.sync_prescaler, cfg_.count_prescaler);
        uint32_t period = cfg_.period_ticks;
        if (cfg_.hz != 0) {
            if (cnt_hz == 0) return false;
            period = (cnt_hz + cfg_.hz / 2u) / cfg_.hz;
        }
        if (period < 4 || period > static_cast<uint32_t>(tcd_compare_max) + 1u) return false;
        const uint16_t dead = cfg_.dead_time_ticks;
        if (static_cast<uint32_t>(dead) * 2u + 2u > period) return false;

        counter_hz_ = cnt_hz;
        period_ = static_cast<uint16_t>(period);
        dead_ = dead;
        a_set_ = dead == 0 ? 0u : static_cast<uint16_t>(dead - 1u);
        max_ = static_cast<uint16_t>(period_ - 1u - a_set_ - dead_);
        uint16_t duty = cfg_.duty_ticks;
        if (duty == 0 || duty > max_) duty = static_cast<uint16_t>(max_ / 2u);
        duty_ = duty;
        requested_ = true;                   // the configured duty is the request until duty()

        const uint16_t a_clr = static_cast<uint16_t>(a_set_ + duty_);
        const uint16_t b_set = static_cast<uint16_t>(a_clr + dead_);
        TcdConfig c{};
        c.route = route;
        c.clock = cfg_.clock;
        c.sync_prescaler = cfg_.sync_prescaler;
        c.count_prescaler = cfg_.count_prescaler;
        c.waveform = TcdWaveform::one_ramp;
        c.compare_a_set = a_set_;
        c.compare_a_clear = a_clr;
        c.compare_b_set = b_set;
        c.compare_b_clear = static_cast<uint16_t>(period_ - 1u);
        c.auto_update = cfg_.auto_update;
        c.wo_c = cfg_.wo_c;
        c.wo_d = cfg_.wo_d;
        c.enable_woa = true;
        c.enable_wob = true;
        c.enable_woc = cfg_.woc;
        c.enable_wod = cfg_.wod;
        c.fault_woa = cfg_.fault_high_a;
        c.fault_wob = cfg_.fault_high_b;
        c.fault_woc = cfg_.wo_c == TcdWaveformSelect::pwm_a ? cfg_.fault_high_a : cfg_.fault_high_b;
        c.fault_wod = cfg_.wo_d == TcdWaveformSelect::pwm_a ? cfg_.fault_high_a : cfg_.fault_high_b;
        return T::init(c);
    }

    static inline TcdPwmConfig cfg_{};
    static inline uint32_t counter_hz_ = 0;
    static inline uint16_t period_ = 0;
    static inline uint16_t dead_ = 0;
    static inline uint16_t a_set_ = 0;
    static inline uint16_t max_ = 0;
    static inline uint16_t duty_ = 0;
    /// The duty the program asked - the last duty(v), or init()'s - and the
    /// period it was asked at: what a round scales the duty from
    /// (reapply()). duty() and init() mark a new request alone (one byte,
    /// the one store the control-loop verb pays for it, a fixed clock's
    /// image included); reapply() takes duty_ and period_ as the request
    /// when it finds the mark - neither moves between a duty() and the
    /// next round.
    static inline uint16_t ref_duty_ = 0;
    static inline uint16_t ref_period_ = 0;
    static inline bool requested_ = false;
    /// The counter rate the dead times were configured at (init() under a
    /// dynamic clock); 0 where none was recorded.
    static inline uint32_t dead_hz_ = 0;
};

static_assert(ClockUser<TcdPwm<TcdRoute::def>>);

} // namespace brio

#endif // TCD0
