/*
 * clock.hpp
 *
 * The clock of a program on an AVR DA, DB or EA: what sets the rate the
 * CPU and the peripherals run at (CLK_PER, the same rate as CLK_CPU on
 * these parts), and the one number every clocked driver of this stratum
 * computes its divisors from. A program names its clock once, as a type;
 * calls that type's init() as the first line of main(); and hands the
 * type's empty tag object to every driver's init, which reads the rate
 * from the type - never from the hardware, never from F_CPU:
 *
 *     using SysClock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;
 *     constexpr SysClock clock;          // the tag a driver's init(clock) takes
 *
 *     int main() {
 *         SysClock::init();              // first: CLK_PER = 24 MHz, the PA0/PA1 crystal
 *         ...                            // each driver's init(clock), then sei()
 *     }
 *
 * SysClock::hz is the constant 24'000'000 whether or not init() has run;
 * init() is what makes it true. It returns true when the requested
 * source runs, and false when that source did not start and the
 * fallback runs instead: OSCHF at the same CLK_PER for a high-frequency
 * source, so hz stays true to OSCHF's accuracy; OSC32K for the 32 kHz
 * crystal. For ClockSource::osc32k, false means the switch to OSC32K did
 * not complete in its bounded wait. On the AVR EA a false can also mean that the OSCCFG fuse does
 * not run OSCHF at the rate the type claims; then init() writes nothing,
 * the part stays at its reset clock and hz is not true (Clock::init
 * below).
 *
 * The chapter is the clock controller, CLKCTRL, of the AVR DB
 * (DS40002247B ch. 12), the AVR DA (DS40002183A ch. 11) and the AVR EA
 * (DS40002443A ch. 12), in two strata (docs/avrxt/clkctrl.md is the
 * document, docs/design/clock.md the model of one rate truth):
 *
 *  the resources - one monostate (a class whose state is static, with no
 *  instances) per block of the controller, each a thin typed view of its
 *  registers (the control registers written through CCP, the status
 *  bits read):
 *    Oschf        internal HF oscillator: on the DA/DB 1/2/3/4/8/12/16/
 *                 20/24 MHz by FRQSEL, on the EA one rate the OSCCFG fuse
 *                 chose (16 or 20 MHz, no register field); RUNSTDBY,
 *                 manual tune (-32..+31 steps of ~0.4 % on the DB, 0.2 %
 *                 typical on the EA), auto-tune against a 32.768 kHz crystal
 *    Osc32k       internal 32.768 kHz ULP oscillator (+-10 %): RUNSTDBY
 *    Xosc32k      32.768 kHz crystal on PF0/PF1 or external clock on PF0:
 *                 enable, source, start-up time, low-power mode, RUNSTDBY
 *    Xoschf       HF crystal on PA0/PA1 or external clock on PA0: DB 4-24
 *                 MHz crystal, 32 MHz clock, with a frequency range; EA
 *                 4-20 MHz crystal, 20 MHz clock, no range field. Enable,
 *                 source, start-up time, RUNSTDBY (DB and EA)
 *    Pll          x2 / x3 from OSCHF or XOSCHF, 16-24 MHz in, 32-48 MHz
 *                 out - it clocks the TCD only, never the main clock
 *                 (DA/DB; the EA has none)
 *    MainClock    CLKSEL (OSCHF / OSC32K / XOSC32K / EXTCLK), the 1..64
 *                 prescaler, CLKOUT on PA7, the "switching" status
 *    ClockTimebase  MCLKTIMEBASE, CLK_PER cycles per microsecond rounded
 *                 up (EA): the time base the ADC and the TWI's bus
 *                 time-out count in, owned by the clock and written by
 *                 every Clock init that passes the fuse check and every
 *                 DynamicClock switch
 *    ClockFailure the clock failure detector: source, interrupt (normal
 *                 or NMI), test bit, flag, ISR body (DB and EA)
 *
 *  the tasks - what an application names:
 *    Clock<source, source_hz, div, oschf_hz>   the static main clock: one
 *                 constexpr truth `hz` every driver derives from; init()
 *                 composes the resources and reports whether the
 *                 requested source runs
 *    DynamicClock<Boot, Users...>    the runtime regime: set<hz>()/set(hz)
 *                 ask the listed users, move the prescaler, then tell
 *                 them (docs/design/clock.md)
 *
 * Who calls what, and from where.
 *  - Clock::init() (and DynamicClock::init(), which runs Boot's) is
 *    setup: the first line of main(), before every driver's init(clock)
 *    and before sei(). Nothing checks that order: a driver initialized
 *    first computes its divisors for hz while the part still runs at its
 *    reset clock (OSCHF at 4 MHz on the DA/DB, the fuse's rate over 6 on
 *    the EA), so it runs at the ratio of the two rates until init()
 *    brings CLK_PER to hz, and at the right rate from then on (its
 *    divisor was computed for hz). init() masks nothing itself; each protected write holds
 *    interrupts off for the four instructions after the CCP key, which
 *    the hardware does (DS40002247B 7.4.6, DS40002443A 7.4.6). Its waits
 *    are bounded polls: OSCHF's status and each source switch (0xFFFF
 *    polls), XOSCHF's start-up for a crystal or a clock (0xFFFF polls at
 *    least), on the DA the external clock asked of TCD0 (extclk_seen()
 *    below), and for the 32 kHz crystal xosc32k_start_polls on OSC32K,
 *    selected first: 4 s at least and 6.2 s at most whatever rate the part
 *    was left at. The waits for a source serve a running watchdog
 *    (SourceWait): a CTRLA write still synchronizing waited out first
 *    (three watchdog cycles at the most), then kicked at every poll in
 *    Normal mode, cut to half its open period in Window mode, where a
 *    source slower than that is refused. None hangs; an external
 *    source's wait that runs out is the false above, while the answer of
 *    the wait for OSCHF itself is not looked at.
 *  - DynamicClock's prepare(), commit(), abandon(), set<hz>(), set(hz),
 *    run_begins() and follow_failure() belong to the main context -
 *    main(), or the handler of an active object (a component of a brio
 *    program with its own event queue, served one event at a time by the
 *    kernel) - never to an interrupt handler; none of them waits: a user
 *    with work in flight answers busy and nothing moves.
 *    DynamicClock::failure_isr() and Clock::failure_isr() are interrupt
 *    bodies, the clock failure detector's.
 *  - hz, rate_index() and matches_fuse() read a constant, a byte or a
 *    fuse: any context. DynamicClock::hz() reads a four-byte word that
 *    main context writes: main context, or a handler with no start, round
 *    or follow_failure() under it (its comment).
 *  - The resources' verbs are setup verbs with no guard of their own;
 *    several read, modify and write a register (Oschf::run_standby(),
 *    autotune(), Xosc32k::force_on(), MainClock::select(), clkout(),
 *    ClockFailure::test()), so they belong to one context at a time.
 *    ClockFailure::cfd() is an interrupt body: the program's
 *    ISR(CLKCTRL_CFD_vect) (or its NMI handler) calls it and nothing else
 *    does. Nothing here owns a buffer.
 *
 * Facts that shape the code on the DA/DB (12.3, 39.10, errata
 * DS80000915F 2.5.x):
 *  - after any reset the device runs from OSCHF at 4 MHz (or OSC32K,
 *    per the OSCCFG fuse); every CTRL register is CCP-protected
 *    (_PROTECTED_WRITE); CLK_MAIN max 24 MHz at any VDD (1.8-5.5 V);
 *  - internal sources start when requested; crystals must be enabled
 *    and take their start-up time (XOSCHF 256/1k/4k cycles, XOSC32K 1k..
 *    64k cycles = 300 ms typ., 1 s in low-power mode); an external
 *    source that never toggles leaves a pending switch that only a
 *    reset clears - so the source is started and its status waited for
 *    before it is selected;
 *  - RUNSTDBY keeps an oscillator running in standby (and removes its
 *    start-up time from a later request); on rev A4 it does not work
 *    for external sources (2.5.2) and EXTS is not set for EXTCLK +
 *    RUNSTDBY without a requester (2.5.1);
 *  - the PLL runs only when a peripheral (TCD) requests it; PLLS never
 *    sets with RUNSTDBY and no requester (2.5.3, A4/A5); it does not
 *    run from an XOSCHF crystal, only from an external clock (2.5.4);
 *  - OSCHF accuracy: calibrated +-2..5 % at >= 4 MHz over VDD and
 *    temperature, 1-3 MHz +-6..10 %; OSC32K +-10 %. The manual tune is
 *    not 0.4 %/step across its range (bench, A5, at 16 MHz: -32 steps =
 *    -8.8 %, +31 steps = +12.4 %: ~0.28 %/step down, 0.4 %/step up);
 *  - MCLKSTATUS follows the request: OSCHFS reads 0 while OSCHF is not
 *    the main clock and nobody asks for it, RUNSTDBY notwithstanding
 *    (bench); a CFD fallback really resets OSCHF to 4 MHz (FRQSEL 0x3)
 *    and its interrupt re-fires every 10 OSC32K cycles (305 us, bench).
 *
 * And on the EA (DS40002443A 12.3, 8.8.2.3, 35.10; DS80001048D has no
 * CLKCTRL item):
 *  - after any reset CLK_MAIN is OSCHF at the fuse's rate behind the
 *    prescaler at /6 (12.3.3; MCLKCTRLB resets to 0x11): 3.33 MHz from a
 *    20 MHz fuse. The CPU reads FUSE.OSCCFG and cannot write it; the
 *    Clock type names the rate as a claim and init() checks it against
 *    the fuse with one read (matches_fuse());
 *  - CLK_MAIN max 20 MHz, and only from VDD 4.5 V (35.10.5): the type
 *    asserts the 20 MHz, the supply rows are the reader's (clkctrl.md);
 *  - OSCHFCTRLA resets to 0x0C with bits 3:2 undocumented (12.5.8; the
 *    bench AVR64EA48 reads 0x00 at reset, docs/avrxt/clkctrl.md): it is
 *    only ever read-modify-written here, never written whole;
 *  - MCLKTIMEBASE (12.3.6, 12.5.7, not under CCP) must cover at least one
 *    microsecond of CLK_PER - too small makes the ADC's and the TWI's
 *    internal delays short - so it is written with every rate change, on
 *    the side of the switch that keeps it covering 1 us throughout.
 *
 * The RTC's own clock (CLK_RTC: OSC32K or XOSC32K) is selected by the
 * RTC driver (Ticker); CLKCTRL only provides the oscillators - start
 * Xosc32k here before Ticker::init() when a 32k crystal is fitted,
 * forced on (start_crystal()'s run_standby true) and past
 * Xosc32k::wait_stable(): a crystal nothing requests reads as not
 * running otherwise, and Ticker::init() takes OSC32K in its place.
 */

#pragma once

#include <stdint.h>
#include <avr/io.h>

#include <atomic>

#include "avrxt/device_tables.hpp"
#include "util/clock.hpp"

namespace brio {

// =============================================================================
// Resources
// =============================================================================

/// Poll one MCLKSTATUS bit with a bounded spin. Internal helper of this
/// file; the resources expose named status() functions.
inline bool clkctrl_wait(uint8_t mask, uint32_t spins) {
    while (spins--) {
        if (CLKCTRL.MCLKSTATUS & mask) {
            return true;
        }
    }
    return false;
}

/// THE WATCHDOG DURING A WAIT FOR A CLOCK SOURCE. A crystal or an external
/// clock that never starts makes its wait long, and a watchdog running
/// meanwhile - the WDTCFG fuse loads WDT.CTRLA at the end of the start-up
/// sequence (8.8.2.1, 22.3.1; the AVR EA's 21.3.1), a program's
/// Watchdog::arm() writes it - resets the part inside the wait, before the
/// caller's fallback. Every such wait here is a SourceWait. Its
/// constructor first waits out a CTRLA write still synchronizing
/// (STATUS.SYNCBUSY, 22.3.6: until it clears, CTRLA reads the configuration
/// asked for and not the one in force), then reads CTRLA once and decides:
///  - off: the polls the wait asked for;
///  - Normal mode (WINDOW off): a WDR at construction and one after every
///    poll. A WDR restarts the period whenever it comes in Normal mode
///    (22.3.3.1), so it needs no timing: the period restarts at most every
///    two to three watchdog cycles, the WDR's own synchronization (22.3.6),
///    once the polls run; what bounds the shortest period it serves is the
///    stretch from the constructor's WDR to the first poll's, which the
///    caller counts (Clock<xosc32k>'s below, with a kick() between);
///  - Window mode: no WDR at all - one inside the closed window resets the
///    part as a missing one does (22.3.3.2), and nothing tells where the
///    window stands: the first WDR after the window is enabled opens it
///    unjudged, and a program may have made it before. A wait that knows
///    how many CPU cycles a watchdog cycle lasts at the fewest (the boot
///    steps of Clock::init()) spends at most half the open period: the
///    caller names the cycles it spends at that rate outside the polls, the
///    rest of the half is cut into polls counted at their most cycles, and
///    a half not above the caller's cycles asks once. A wait that does not
///    know the rate (a program's own Xosc32k::wait_stable() or
///    Xoschf::wait_stable()) asks once and answers false. Either way the
///    source is refused when it takes longer, and the caller's fallback
///    runs;
///  - a synchronization that never ends (the wait below ran out: OSC32K,
///    the watchdog's clock, stopped): the configuration in force is not
///    known, so the wait asks once and answers false.
/// The polls are clkctrl_poll_run()'s and tcd0_ready_run()'s, a few
/// instructions of assembly so that their cost is the instructions' and not
/// an inliner's: LDS (two or three cycles, DS40002198B's AVRxt column), AND,
/// BRNE falling through, the WDR where there is one, SBIW, BRNE taken - 8 to
/// 9 cycles a poll, 9 to 10 with the WDR.
inline constexpr uint8_t source_poll_cycles_least = 8;
inline constexpr uint8_t source_poll_cycles_most = 9;            ///< without the WDR (Window mode, off)
inline constexpr uint8_t source_poll_cycles_most_kicked = 10;    ///< with it (Normal mode)

/// One run of at most `n` polls (1..65535) of MCLKSTATUS & `mask`, a WDR
/// after each when `kick`: the polls left when a bit of the mask was seen
/// (at least 1), 0 when the run ran out.
[[gnu::always_inline]] inline uint16_t clkctrl_poll_run(uint8_t mask, uint16_t n, bool kick) {
    uint8_t t;
    if (kick) {
        __asm__ __volatile__("1: lds %[t], %[a]\n\t"
                             "and %[t], %[m]\n\t"
                             "brne 2f\n\t"
                             "wdr\n\t"
                             "sbiw %[n], 1\n\t"
                             "brne 1b\n"
                             "2:"
                             : [t] "=&r"(t), [n] "+w"(n)
                             : [a] "i"(&CLKCTRL.MCLKSTATUS), [m] "r"(mask));
    } else {
        __asm__ __volatile__("1: lds %[t], %[a]\n\t"
                             "and %[t], %[m]\n\t"
                             "brne 2f\n\t"
                             "sbiw %[n], 1\n\t"
                             "brne 1b\n"
                             "2:"
                             : [t] "=&r"(t), [n] "+w"(n)
                             : [a] "i"(&CLKCTRL.MCLKSTATUS), [m] "r"(mask));
    }
    return n;
}

/// The bound of the constructor's wait for WDT.STATUS.SYNCBUSY, in polls of
/// wdt_sync_run()'s loop: LDS (two or three cycles), SBRS skipping the RJMP
/// (two), SBIW (two), BRNE taken (two) - 8 to 9 cycles a poll. The chapter
/// gives a WDR's synchronization as two to three cycles of the watchdog's
/// 1.024 kHz clock (22.3.6) and no figure for a CTRLA write's, which crosses
/// the same two domains. Three cycles at that clock 10 % slow (921.6 Hz,
/// 22.1, 26.2) are 3.26 ms; at the fastest CLK_PER of the three series, the
/// DB's 32 MHz external clock, that is 104 167 cycles, 13 021 polls at their
/// fewest. 0xFFFF polls, 524 280 cycles at the fewest, are five times that
/// (16.4 ms at 32 MHz, 21.8 ms at 24 MHz), and only a synchronization that
/// never ends spends them all: 65535 x 9 cycles, 147 ms at the reset 4 MHz.
/// What the wait costs when it is needed is what the synchronization lasts,
/// two to three watchdog cycles at most after the write; when it is not, one
/// poll.
inline constexpr uint16_t wdt_sync_polls = 0xFFFFu;
static_assert(static_cast<uint32_t>(wdt_sync_polls) * 8u > 5ul * 104'167ul,
              "five times three watchdog cycles at their slowest, at 32 MHz");

/// One run of at most `n` polls (1..65535) of WDT.STATUS.SYNCBUSY: the
/// polls left when it was seen clear (at least 1), 0 when the run ran out.
/// No WDR: until the write lands, the configuration in force is not known.
[[gnu::always_inline]] inline uint16_t wdt_sync_run(uint16_t n) {
    uint8_t t;
    __asm__ __volatile__("1: lds %[t], %[a]\n\t"
                         "sbrs %[t], %[b]\n\t"
                         "rjmp 2f\n\t"
                         "sbiw %[n], 1\n\t"
                         "brne 1b\n"
                         "2:"
                         : [t] "=&r"(t), [n] "+w"(n)
                         : [a] "i"(&WDT.STATUS), [b] "I"(WDT_SYNCBUSY_bp));
    return n;
}

/// A wait for a clock source with the watchdog served (above). `polls` is
/// the wait's bound; `cpu_cycles_per_wdt` the fewest CPU cycles a watchdog
/// cycle lasts during it (0 when the caller cannot say), and
/// `outside_cycles` the CPU cycles at that rate the caller spends outside
/// the polls inside the half - both read in Window mode only. One
/// SourceWait is one budget: a boot step that waits twice (the DA's
/// external clock) spends one budget across both waits.
class SourceWait {
public:
    SourceWait(uint32_t polls, uint16_t cpu_cycles_per_wdt, uint16_t outside_cycles = 0) {
        const uint32_t once = polls != 0u ? 1u : 0u;
        if (wdt_sync_run(wdt_sync_polls) == 0u) {
            left_ = once;                        // the configuration in force not known: asked once
            return;
        }
        const uint8_t ctrla = WDT.CTRLA;
        uint8_t code = static_cast<uint8_t>(ctrla & WDT_PERIOD_gm);
        const bool windowed = (ctrla & WDT_WINDOW_gm) != 0u;
        left_ = polls;
        if (code != 0u && windowed) {
            if (code > 0xBu) {
                code = 1u;                       // reserved: taken for the shortest
            }
            // Half the open period, 2^(PERIOD+1) watchdog cycles (8 << (PERIOD - 1),
            // halved), in CPU cycles: 32 bits, the product reaching 4096 x 65535.
            const uint32_t half_cycles = static_cast<uint32_t>(cpu_cycles_per_wdt) * (4ul << (code - 1u));
            if (half_cycles <= outside_cycles) {
                left_ = once;
            } else {
                // What the caller does not spend, in polls of the most cycles.
                const uint32_t cut = (half_cycles - outside_cycles) / source_poll_cycles_most;
                left_ = cut == 0u ? once : (cut < polls ? cut : polls);
            }
        } else if (code != 0u) {
            kick_ = true;
            __asm__ __volatile__("wdr");         // Normal mode: the period restarts from here
        }
    }

    /// Wait for a bit of MCLKSTATUS & `mask`, spending the budget: true
    /// once one is seen, false when the budget ran out (and for good).
    bool clkctrl(uint8_t mask) {
        while (left_ != 0u) {
            const uint16_t n = left_ > 0xFFFFu ? static_cast<uint16_t>(0xFFFFu) : static_cast<uint16_t>(left_);
            const uint16_t rest = clkctrl_poll_run(mask, n, kick_);
            left_ -= static_cast<uint32_t>(n - (rest != 0u ? rest - 1u : 0u));
            if (rest != 0u) {
                return true;
            }
        }
        return false;
    }

#if !defined(CLKCTRL_XOSCHFCTRLA)
    /// The DA's TCD0 enable synchronization (TCD0.STATUS.ENRDY), the same
    /// way, from the same budget.
    bool tcd0_enable_ready() {
        while (left_ != 0u) {
            const uint16_t n = left_ > 0xFFFFu ? static_cast<uint16_t>(0xFFFFu) : static_cast<uint16_t>(left_);
            uint8_t t;
            uint16_t rest = n;
            const uint8_t mask = TCD_ENRDY_bm;
            if (kick_) {
                __asm__ __volatile__("1: lds %[t], %[a]\n\t"
                                     "and %[t], %[m]\n\t"
                                     "brne 2f\n\t"
                                     "wdr\n\t"
                                     "sbiw %[n], 1\n\t"
                                     "brne 1b\n"
                                     "2:"
                                     : [t] "=&r"(t), [n] "+w"(rest)
                                     : [a] "i"(&TCD0.STATUS), [m] "r"(mask));
            } else {
                __asm__ __volatile__("1: lds %[t], %[a]\n\t"
                                     "and %[t], %[m]\n\t"
                                     "brne 2f\n\t"
                                     "sbiw %[n], 1\n\t"
                                     "brne 1b\n"
                                     "2:"
                                     : [t] "=&r"(t), [n] "+w"(rest)
                                     : [a] "i"(&TCD0.STATUS), [m] "r"(mask));
            }
            left_ -= static_cast<uint32_t>(n - (rest != 0u ? rest - 1u : 0u));
            if (rest != 0u) {
                return true;
            }
        }
        return false;
    }
#endif

    /// A WDR in Normal mode, nothing otherwise: for a caller whose own step
    /// between two polls is long (Clock<xosc32k>'s switch to OSC32K).
    [[gnu::always_inline]] void kick() const {
        if (kick_) {
            __asm__ __volatile__("wdr");
        }
    }
    /// Whether the watchdog is kicked at every poll (Normal mode).
    bool kicks() const { return kick_; }
    /// The polls the budget has left.
    uint32_t left() const { return left_; }

private:
    uint32_t left_ = 0;
    bool kick_ = false;
};

/// The CPU cycles a high-frequency boot step of Clock::init() spends on its
/// SourceWait outside the polls, all at the one rate the step runs at:
/// the constructor (906 at the most, Window mode's path: the division of
/// the cut, __udivmodsi4, 665 of them), each wait's entry and exit (82),
/// and on the DA the TCD0 steps between its waits and the extra runs of a
/// budget above 0xFFFF polls. Counted in the release listing of avr-gcc
/// 16.2 at -Os (LDS three cycles, PUSH one, POP two, CALL three, RET four, a
/// branch taken two): 1007 on the DB and the EA (one wait), 1351 on the DA
/// (four). The source
/// switch after the wait is not counted; at 24 MHz 1400 cycles are 0.07
/// watchdog cycles.
inline constexpr uint16_t source_wait_own_cycles = 1400u;

/// The fewest CPU cycles a watchdog cycle lasts with CLK_PER at
/// `clk_per_hz` from OSCHF: OSCHF 10 % slow (the widest of its calibrated
/// bands, 1 to 3 MHz; 2 to 5 % at 4 MHz and above) against the watchdog's
/// 1.024 kHz - OSC32K divided by 32 (22.1, 26.2) - 10 % fast, 1126.4 Hz:
/// clk_per_hz x 0.9 / 1126.4 = clk_per_hz x 9 / 11264, in 32 bits (24 MHz
/// x 9 is 216 000 000), 19176 at 24 MHz.
constexpr uint16_t oschf_cycles_per_wdt(uint32_t clk_per_hz) {
    return static_cast<uint16_t>(clk_per_hz * 9ul / 11264ul);
}
static_assert(oschf_cycles_per_wdt(24'000'000ul) == 19176u && oschf_cycles_per_wdt(1'000'000ul) == 799u,
              "the arithmetic in 32 bits on every compiler");

#if !defined(CLKCTRL_XOSCHFCTRLA)
/// DA: whether a clock arrives on PA0 (EXTCLK), asked without committing
/// the main clock. EXTS is set only while EXTCLK is requested (DS40002183A
/// 11.3.3.2.2: the pin becomes EXTCLK "if any peripheral requests this
/// clock"; measured on an AVR128DA48: unrequested, EXTS stays clear with a
/// clock on the pin; requested, it is set within three spins). The main
/// clock cannot be the requester of a question: a switch asked of a
/// source that never toggles stays pending until a reset (11.3.1). TCD0,
/// on EXTCLK and enabled, is a requester that commits nothing - it is
/// disabled again at once, CTRLA back to its reset value. With no clock
/// on the pin its enable never synchronizes and TCD0 is left waiting for
/// one; the caller - a Clock init, first thing in main() - uses no TCD
/// yet.
/// Its waits spend one SourceWait, the boot step's single budget: the
/// enable's synchronization before, EXTS, and the enable's after - and none
/// after EXTS did not come, the enable then never synchronizing (above):
/// TCD0 is left enabled on EXTCLK, waiting for a clock that is not there.
inline bool extclk_seen(SourceWait& w) {
    if (!w.tcd0_enable_ready()) {
        return false;
    }
    TCD0.CTRLA = TCD_CLKSEL_EXTCLK_gc;
    TCD0.CTRLA = TCD_CLKSEL_EXTCLK_gc | TCD_ENABLE_bm;
    if (!w.clkctrl(CLKCTRL_EXTS_bm)) {
        return false;
    }
    if (w.tcd0_enable_ready()) {
        TCD0.CTRLA = TCD_CLKSEL_EXTCLK_gc;
        if (w.tcd0_enable_ready()) {
            TCD0.CTRLA = 0;
        }
    }
    return true;
}
#endif

// ---- OSCHF ------------------------------------------------------------------

#if defined(CLKCTRL_FRQSEL_gm)
/// OSCHF FRQSEL code for a rate it can produce, 0xFF otherwise. Only
/// where OSCHF's rate is a register field (device tables'
/// has_oschf_frqsel); where a fuse chooses it there is no such table.
constexpr uint8_t oschf_frqsel(uint32_t hz) {
    switch (hz) {
    case 1'000'000: return CLKCTRL_FRQSEL_1M_gc;
    case 2'000'000: return CLKCTRL_FRQSEL_2M_gc;
    case 3'000'000: return CLKCTRL_FRQSEL_3M_gc;
    case 4'000'000: return CLKCTRL_FRQSEL_4M_gc;
    case 8'000'000: return CLKCTRL_FRQSEL_8M_gc;
    case 12'000'000: return CLKCTRL_FRQSEL_12M_gc;
    case 16'000'000: return CLKCTRL_FRQSEL_16M_gc;
    case 20'000'000: return CLKCTRL_FRQSEL_20M_gc;
    case 24'000'000: return CLKCTRL_FRQSEL_24M_gc;
    default: return 0xFF;
    }
}
#endif // CLKCTRL_FRQSEL_gm

/// The internal high-frequency oscillator.
struct Oschf {
    Oschf() = delete;

#if defined(CLKCTRL_FRQSEL_gm)
    /// Set the output frequency (one oschf_frqsel() can produce); keeps
    /// the RUNSTDBY and AUTOTUNE bits. Takes effect immediately, also
    /// while OSCHF is the main clock. False, touching nothing, for a
    /// rate OSCHF does not produce (a runtime verb must not write a
    /// reserved FRQSEL).
    static bool set_hz(uint32_t hz) {
        const uint8_t sel = oschf_frqsel(hz);
        if (sel == 0xFF) return false;
        const uint8_t keep = static_cast<uint8_t>(CLKCTRL.OSCHFCTRLA &
                                                  (CLKCTRL_RUNSTDBY_bm | CLKCTRL_AUTOTUNE_bm));
        _PROTECTED_WRITE(CLKCTRL.OSCHFCTRLA, static_cast<uint8_t>(sel | keep));
        return true;
    }
    /// The same for a rate fixed at compile time: a load, a mask and the
    /// protected store, for the clock failure's interrupt body.
    template <uint32_t hz>
    [[gnu::always_inline]] static void set_hz() {
        constexpr uint8_t sel = oschf_frqsel(hz);
        static_assert(sel != 0xFF, "brio Oschf: not a rate OSCHF produces");
        const uint8_t keep = static_cast<uint8_t>(CLKCTRL.OSCHFCTRLA &
                                                  (CLKCTRL_RUNSTDBY_bm | CLKCTRL_AUTOTUNE_bm));
        _PROTECTED_WRITE(CLKCTRL.OSCHFCTRLA, static_cast<uint8_t>(sel | keep));
    }
#endif
    static void run_standby(bool on) { flag(CLKCTRL_RUNSTDBY_bm, on); }

    /// The rate OSCHF runs at now, read back: OSCHFCTRLA's FRQSEL where
    /// the rate is a register field, FUSE.OSCCFG where a fuse chooses it.
    /// 0 for a FRQSEL code the chapter reserves. Any context; it writes
    /// nothing.
    static uint32_t running_hz() {
#if defined(CLKCTRL_FRQSEL_gm)
        const uint8_t sel = static_cast<uint8_t>(CLKCTRL.OSCHFCTRLA & CLKCTRL_FRQSEL_gm);
        constexpr uint32_t rates[] = {1'000'000u,  2'000'000u,  3'000'000u,  4'000'000u, 8'000'000u,
                                      12'000'000u, 16'000'000u, 20'000'000u, 24'000'000u};
        for (const uint32_t r : rates) {
            if (oschf_frqsel(r) == sel) {
                return r;
            }
        }
        return 0u;
#else
        return (FUSE.OSCCFG & FUSE_OSCHFFRQ_bm) ? oschf_fuse_hz_set : oschf_fuse_hz_clear;
#endif
    }

    /// Auto-tune the frequency against a running 32.768 kHz crystal
    /// (Xosc32k must be started and stable). Locks the manual tune.
    ///
    /// Clearing it copies the auto-tune's last value into TUNE (11.5.6),
    /// and the copy lands after the protected write: measured on an
    /// AVR128DA48, a read in the next instructions still returns the old
    /// TUNE and one 3 us later the new one - a tune() written in between
    /// was overwritten. The auto-tune runs on OSCHF's internal 1 MHz
    /// clock (11.3.5) and the copy crosses from it, so the clear waits
    /// 120 CPU cycles - 5 us at the fastest CLK_PER, longer at any slower
    /// one - before it returns.
    ///
    /// On the EA the copy lands within 0.75 us and three CLK_MAIN cycles
    /// (DS40002443A 12.5.9): the same 120 cycles cover it at every CLK_PER
    /// the part reaches (6 us at 20 MHz). The field is the device tables'
    /// (one bit on the DA/DB, a two-bit field with code XOSC32K on the EA).
    static void autotune(bool on) {
        const uint8_t a = CLKCTRL.OSCHFCTRLA;
        _PROTECTED_WRITE(CLKCTRL.OSCHFCTRLA, static_cast<uint8_t>(
            on ? (a | oschf_autotune_on) : (a & ~oschf_autotune_field)));
        if (!on) {
            __builtin_avr_delay_cycles(120);
        }
    }

    /// Manual tune: -32 .. +31 steps (~0.4 % on the DB, 0.2 % typical on
    /// the EA, 35.10.1); a 6-bit two's complement in OSCHFTUNE, ignored
    /// while AUTOTUNE is on. The EA mirrors bit 5 into bits 7:6 (12.5.9).
    static void tune(int8_t steps) {
        if (steps < -32) steps = -32;
        if (steps > 31) steps = 31;
        CLKCTRL.OSCHFTUNE = static_cast<uint8_t>(steps & 0x3F);
    }
    static int8_t tune() {
        const uint8_t v = CLKCTRL.OSCHFTUNE & 0x3F;
        return static_cast<int8_t>(v & 0x20 ? static_cast<int8_t>(v) - 64 : v);
    }

    static bool stable() { return (CLKCTRL.MCLKSTATUS & CLKCTRL_OSCHFS_bm) != 0; }

private:
    static void flag(uint8_t bit, bool on) {
        const uint8_t v = static_cast<uint8_t>(on ? (CLKCTRL.OSCHFCTRLA | bit)
                                                  : (CLKCTRL.OSCHFCTRLA & ~bit));
        _PROTECTED_WRITE(CLKCTRL.OSCHFCTRLA, v);
    }
};

// ---- OSC32K -----------------------------------------------------------------

/// The internal 32.768 kHz ULP oscillator (29.5 .. 36 kHz: +-10 %).
struct Osc32k {
    Osc32k() = delete;
    static void run_standby(bool on) {
        _PROTECTED_WRITE(CLKCTRL.OSC32KCTRLA, static_cast<uint8_t>(on ? CLKCTRL_RUNSTDBY_bm : 0));
    }
    static bool forced_on() { return (CLKCTRL.OSC32KCTRLA & CLKCTRL_RUNSTDBY_bm) != 0; }
    static bool stable() { return (CLKCTRL.MCLKSTATUS & CLKCTRL_OSC32KS_bm) != 0; }
};

// ---- XOSC32K ----------------------------------------------------------------

enum class Xosc32kStartup : uint8_t { cycles1k = 0, cycles16k = 1, cycles32k = 2, cycles64k = 3 };

/// The 32.768 kHz crystal oscillator on PF0/PF1, or an external 32 kHz
/// clock on PF0. Start-up ~300 ms typ. (1 s in low-power mode).
///
/// Enable alone does not run it. With RUNSTDBY clear the oscillator runs
/// only while something requests it - the RTC, the main clock, the PLL -
/// and XOSC32KS stays clear until then (measured on an AVR128DA48: a
/// fitted crystal, enabled, never stable; forced on, stable within about
/// a second). So a program that wants to know the crystal runs before
/// anything uses it starts it with run_standby = true - the bit forces
/// the oscillator on in Active and every sleep mode - and may clear the
/// force with force_on(false) once a user requests it.
struct Xosc32k {
    Xosc32k() = delete;

    /// Crystal on PF0/PF1. CSUT/SEL are read-only while ENABLE (or the
    /// oscillator is in use): a start on an enabled oscillator stops it
    /// first, so the new configuration always lands (the restart pays
    /// the start-up time again).
    static void start_crystal(Xosc32kStartup sut = Xosc32kStartup::cycles64k,
                              bool low_power = false, bool run_standby = false) {
        if (enabled()) stop();
        _PROTECTED_WRITE(CLKCTRL.XOSC32KCTRLA, static_cast<uint8_t>(
            CLKCTRL_ENABLE_bm |
            (static_cast<uint8_t>(sut) << CLKCTRL_CSUT_gp) |
            (low_power ? CLKCTRL_LPMODE_bm : 0) |
            (run_standby ? CLKCTRL_RUNSTDBY_bm : 0)));
    }
    /// External 32.768 kHz clock on PF0 (start-up two cycles).
    static void start_external(bool run_standby = false) {
        if (enabled()) stop();                     // SEL is latched while enabled
        _PROTECTED_WRITE(CLKCTRL.XOSC32KCTRLA, static_cast<uint8_t>(
            CLKCTRL_ENABLE_bm | CLKCTRL_SEL_bm | (run_standby ? CLKCTRL_RUNSTDBY_bm : 0)));
    }
    /// Off; PF0/PF1 return to the PORT.
    static void stop() { _PROTECTED_WRITE(CLKCTRL.XOSC32KCTRLA, 0); }
    /// RUNSTDBY on a running oscillator (the one field of the register
    /// that is not write-protected while ENABLE is set): forced on, or
    /// running only while requested.
    static void force_on(bool on) {
        const uint8_t a = CLKCTRL.XOSC32KCTRLA;
        _PROTECTED_WRITE(CLKCTRL.XOSC32KCTRLA, static_cast<uint8_t>(
            on ? (a | CLKCTRL_RUNSTDBY_bm) : (a & ~CLKCTRL_RUNSTDBY_bm)));
    }
    static bool forced_on() { return (CLKCTRL.XOSC32KCTRLA & CLKCTRL_RUNSTDBY_bm) != 0; }
    static bool enabled() { return (CLKCTRL.XOSC32KCTRLA & CLKCTRL_ENABLE_bm) != 0; }
    static bool stable() { return (CLKCTRL.MCLKSTATUS & CLKCTRL_XOSC32KS_bm) != 0; }
    /// Wait for stable() with a bound of `spins` polls, which is a time only
    /// at a known CPU rate (a poll is 8 to 10 cycles: a 1 s crystal start-up
    /// at 24 MHz needs millions). Meaningful only while the oscillator is
    /// forced on or requested (above). A running watchdog is served through
    /// it (SourceWait, above): a CTRLA write still synchronizing waited out
    /// first, then kicked at every poll in Normal mode; in Window mode the
    /// crystal is asked once and the answer is false at once - this verb
    /// does not know the CPU's rate, so it cannot time half a window.
    /// Clock<xosc32k>::init() waits on OSC32K with a budget of its own, a
    /// bound in time (xosc32k_start_polls below).
    static bool wait_stable(uint32_t spins = 0x00FFFFFFu) {
        SourceWait w(spins, 0u);
        return w.clkctrl(CLKCTRL_XOSC32KS_bm);
    }
};

/// Clock<xosc32k>::init()'s wait for the crystal: the bound and the
/// watchdog's arithmetic.
///
/// THE WAIT IS A TIME, counted in cycles of OSC32K: init() selects OSC32K,
/// the fallback, with the prescaler off before it waits, and writes the
/// type's prescaler after, so every poll counts cycles of a clock whose
/// rate the chapter bounds (29491 to 36045 Hz, +-10 % on 32.768 kHz)
/// instead of whatever the part was left at. The polls are SourceWait's,
/// 8 to 9 cycles without the WDR and 9 to 10 with it (above).
/// xosc32k_start_polls of them last at least xosc32k_start_ms at OSC32K's
/// fastest and the fewest cycles - 4000 x 36.045 / 8 = 18023 polls - so a
/// crystal that starts inside that time is never refused, and at most
/// 18023 x 10 / 29491 = 6.2 s at its slowest with the WDR. The time asked
/// for: CSUT's 64K cycles, 2 s of the crystal once it oscillates (the start
/// the driver writes), the oscillation's own start - about 300 ms typical,
/// 1 s in low-power mode (above) - and a second over.
///
/// THE WATCHDOG. During the polls the watchdog's clock and the CPU's are
/// the same oscillator - the watchdog's 1.024 kHz is OSC32K divided by 32
/// (22.1, 26.2) - so a watchdog cycle is exactly 32 CPU cycles. init()
/// builds the SourceWait BEFORE the switch, at the rate the part was left
/// at, so its constructor (the division of Window mode's cut, about 900
/// cycles) never runs at 32 kHz. What does run there, counted in the release
/// listing of avr-gcc 16.2 at -Os (LDS at three cycles, PUSH one, POP two,
/// CALL three, RET four, a branch taken two):
///  - between the switch and the first poll, select()'s return from its
///    SOSC loop (23 cycles at the most), the test of its answer and of the
///    WDR (14), and the store of the prescaler: 37 cycles at OSC32K over
///    the prescaler the part was left at; then the call into
///    SourceWait::clkctrl() and its entry (40) at OSC32K undivided;
///  - between the last poll and the store of the type's prescaler,
///    clkctrl()'s accounting and return (46) and the store (6), 52 cycles.
/// Window mode deducts them from the half before cutting it into polls:
/// 92 + 37 = 129 cycles with no prescaler before, 92 + 37 x 64 = 2460 with
/// one (64, the largest, taken for any). The 1 s window's half, 512
/// watchdog cycles, is 16384 cycles: (16384 - 129) / 9 = 1806 polls. The
/// switch itself, which the chapter does not time (12.3.2), is not
/// deducted; test_avr_clock's letter 9 counts it inside its Window bound.
/// Normal mode gives a WDR at the constructor, one right after the switch
/// (SourceWait::kick()) and one at every poll. With no prescaler before
/// (the bench's) the longest stretch between two of them is the one from
/// the switch's WDR to the first poll's: 5 cycles of the prescaler's store
/// and 44 to the WDR, 49 cycles, 1.53 watchdog cycles; the one before it is
/// 55 cycles at the rate the part was left at (2.3 us at 24 MHz), the
/// switch, and 31 cycles of OSC32K (0.97 watchdog cycles). A period
/// restarts two to three watchdog cycles after its WDR (22.3.6), so two
/// restarts are at most the stretch plus one apart: under the shortest
/// period, 8 cycles, 8 - 1 - 1.53 = 5.47 cycles are left, the switch's own
/// length included while it stays under 0.56 cycles (6.03 - the switch
/// when longer). With a prescaler P before, the 31 cycles take P times as
/// long: at the AVR EA's reset /6 they are 5.8 watchdog cycles, and an
/// 8 ms period keeps 1.2 cycles less the switch.
inline constexpr uint32_t xosc32k_start_ms = 4000;
inline constexpr uint16_t xosc32k_start_polls = static_cast<uint16_t>(
    (xosc32k_start_ms * 36045ul / 1000ul + source_poll_cycles_least - 1u) / source_poll_cycles_least);
static_assert(xosc32k_start_polls == 18023u, "4 s at OSC32K's fastest and the fewest cycles a poll");
static_assert(static_cast<uint64_t>(xosc32k_start_polls) * source_poll_cycles_most_kicked * 1000u / 29491u <= 6200u,
              "the wait's longest is 6.2 s at OSC32K's slowest");

/// The cycles of the above outside the polls: at OSC32K undivided, and at
/// OSC32K over the prescaler the part was left at.
inline constexpr uint16_t xosc32k_outside_undivided = 40u + 52u;
inline constexpr uint16_t xosc32k_outside_before_prescale = 37u;
inline constexpr uint16_t xosc32k_outside_cycles = xosc32k_outside_undivided + xosc32k_outside_before_prescale;
inline constexpr uint16_t xosc32k_outside_cycles_prescaled =
    xosc32k_outside_undivided + xosc32k_outside_before_prescale * 64u;
static_assert(xosc32k_outside_cycles == 129u && xosc32k_outside_cycles_prescaled == 2460u,
              "the counts above");

// ---- XOSCHF -----------------------------------------------------------------

// Whether this part has the crystal oscillator is device_tables.hpp's
// has_xoschf: a program choosing its HF source asks that value.

#if defined(CLKCTRL_XOSCHFCTRLA)
enum class XoschfStartup : uint8_t { cycles256 = 0, cycles1k = 1, cycles4k = 2 };

/// The high-frequency crystal oscillator on PA0/PA1, or an external clock
/// on PA0: DB 4-24 MHz crystal and 32 MHz clock, with a frequency range
/// (the oscillator's drive) to choose; EA 4-20 MHz crystal (8-20 MHz from
/// 2.5 V) and 20 MHz clock, and no range field (DS40002443A 12.5.12,
/// 35.10.3-4). SELHF is bit 1 on both (crystal 0, clock 1).
struct Xoschf {
    Xoschf() = delete;

#if defined(CLKCTRL_FRQRANGE_gm)
    /// Frequency range code for a crystal rate (the oscillator's drive).
    static constexpr uint8_t range_for(uint32_t hz) {
        return hz <= 8'000'000 ? CLKCTRL_FRQRANGE_8M_gc
             : hz <= 16'000'000 ? CLKCTRL_FRQRANGE_16M_gc
             : hz <= 24'000'000 ? CLKCTRL_FRQRANGE_24M_gc
                                : CLKCTRL_FRQRANGE_32M_gc;
    }
#else
    /// No range field on this part: nothing to choose for a rate.
    static constexpr uint8_t range_for(uint32_t) { return 0; }
#endif

    /// Crystal on PA0/PA1 at `hz`; start-up 4k cycles by default.
    /// SELHF/FRQRANGE/CSUTHF are read-only while ENABLE (or EXTS): a
    /// start on an enabled oscillator stops it first, so a
    /// crystal-to-external (or range) change always lands.
    static void start_crystal(uint32_t hz, XoschfStartup sut = XoschfStartup::cycles4k,
                              bool run_standby = true) {
        if (enabled()) stop();
        _PROTECTED_WRITE(CLKCTRL.XOSCHFCTRLA, static_cast<uint8_t>(
            CLKCTRL_ENABLE_bm | range_for(hz) |
            (static_cast<uint8_t>(sut) << CLKCTRL_CSUTHF_gp) |
            (run_standby ? CLKCTRL_RUNSTDBY_bm : 0)));
    }
    /// External clock on PA0 (start-up two cycles).
    static void start_external(uint32_t hz, bool run_standby = true) {
        if (enabled()) stop();                     // the config is latched while enabled
        _PROTECTED_WRITE(CLKCTRL.XOSCHFCTRLA, static_cast<uint8_t>(
            CLKCTRL_ENABLE_bm | CLKCTRL_SELHF_bm | range_for(hz) |
            (run_standby ? CLKCTRL_RUNSTDBY_bm : 0)));
    }
    /// Off; PA0/PA1 return to the PORT. Not while it is the main clock: the
    /// core stops with it until a reset, and the failure detector, enabled
    /// and watching, does not move it (measured on the DB).
    static void stop() { _PROTECTED_WRITE(CLKCTRL.XOSCHFCTRLA, 0); }
    static bool enabled() { return (CLKCTRL.XOSCHFCTRLA & CLKCTRL_ENABLE_bm) != 0; }
    /// Crystal stable / external clock running (EXTS). DB errata 2.5.1
    /// (A4): not set for EXTCLK + RUNSTDBY without a requester.
    static bool stable() { return (CLKCTRL.MCLKSTATUS & CLKCTRL_EXTS_bm) != 0; }
    /// Wait for stable() with a bound of `spins` polls, a running watchdog
    /// served as Xosc32k::wait_stable() serves it (SourceWait): kicked at
    /// every poll in Normal mode, the source asked once in Window mode.
    /// Clock::init() waits with its own budget, which knows the CPU's rate.
    static bool wait_stable(uint32_t spins = 0xFFFFu) {
        SourceWait w(spins, 0u);
        return w.clkctrl(CLKCTRL_EXTS_bm);
    }
};
#endif

// ---- PLL --------------------------------------------------------------------
// Only where the part has one (its status bit is the block, device
// tables' has_pll); without it, Pll and its vocabulary do not exist.
#if defined(CLKCTRL_PLLS_bm)

enum class PllSource : uint8_t { oschf = 0, xoschf = 1 };
enum class PllMultiplier : uint8_t {
    off = CLKCTRL_MULFAC_DISABLE_gc, x2 = CLKCTRL_MULFAC_2x_gc, x3 = CLKCTRL_MULFAC_3x_gc
};

/// The PLL: 16-24 MHz in, 32-48 MHz out, lock ~10 us. It clocks the TCD
/// only (CLK_TCD); it cannot be the main clock. It runs only when the
/// TCD requests it: PLLS is not observable without a requester (and
/// never sets with RUNSTDBY and no requester: errata 2.5.3 A4/A5, DA
/// 2.4.1 every revision).
///
/// Errata 2.5.4 as code (DB A4/A5): with SOURCE = XOSCHF the PLL runs
/// only if XOSCHF is configured for an external clock (SELHF = 1) - it
/// does not work with a crystal, and there is no workaround. start()
/// therefore refuses that combination and writes nothing: a bench
/// crystal on PA0/PA1 cannot feed the PLL, and a driver that pretended
/// otherwise would leave the TCD without a clock and its ENRDY closed
/// forever. The DA errata has no twin item and needs none: the DA has
/// no XOSCHF crystal oscillator at all (no CLKCTRL.XOSCHFCTRLA in its
/// header), so SOURCE = 1 there is the external clock and the check
/// compiles out.
struct Pll {
    Pll() = delete;

    /// False (writing nothing) when the source cannot drive the PLL on
    /// this silicon: see errata 2.5.4 above.
    static bool start(PllSource src, PllMultiplier mul, bool run_standby = false) {
        if (!source_ok(src)) return false;
        _PROTECTED_WRITE(CLKCTRL.PLLCTRLA, static_cast<uint8_t>(
            static_cast<uint8_t>(mul) |
            (src == PllSource::xoschf ? CLKCTRL_SOURCE_bm : 0) |
            (run_standby ? CLKCTRL_RUNSTDBY_bm : 0)));
        return true;
    }
    /// Can this source drive the PLL as the block stands right now?
    static bool source_ok(PllSource src) {
#if defined(CLKCTRL_XOSCHFCTRLA)
        if (src == PllSource::xoschf) {
            return (CLKCTRL.XOSCHFCTRLA & CLKCTRL_SELHF_bm) != 0;   // external clock only
        }
#else
        (void)src;
#endif
        return true;
    }
    static void stop() { _PROTECTED_WRITE(CLKCTRL.PLLCTRLA, 0); }
    static bool locked() { return (CLKCTRL.MCLKSTATUS & CLKCTRL_PLLS_bm) != 0; }
    /// The multiplier in force (off when the PLL is disabled).
    static PllMultiplier multiplier() {
        return static_cast<PllMultiplier>(CLKCTRL.PLLCTRLA & CLKCTRL_MULFAC_gm);
    }
    static PllSource source() {
        return (CLKCTRL.PLLCTRLA & CLKCTRL_SOURCE_bm) ? PllSource::xoschf : PllSource::oschf;
    }
};

/// What the PLL makes of an input rate (39.10.5: 16-24 MHz in, 32-48
/// MHz out); 0 when the combination is out of specification.
constexpr uint32_t pll_output_hz(uint32_t in_hz, PllMultiplier mul) {
    if (in_hz < 16'000'000u || in_hz > 24'000'000u) return 0;
    const uint32_t out = mul == PllMultiplier::x2 ? in_hz * 2u
                       : mul == PllMultiplier::x3 ? in_hz * 3u : 0u;
    return out > 48'000'000u ? 0u : out;
}
#endif // CLKCTRL_PLLS_bm

// ---- main clock -------------------------------------------------------------

/// One MCLKCTRLB value: PDIV's code in place, the prescaler enabled.
constexpr uint8_t clock_pdiv(uint8_t code) {
    return static_cast<uint8_t>((code << CLKCTRL_PDIV_gp) | CLKCTRL_PEN_bm);
}

/// Main prescaler (CLKCTRL.MCLKCTRLB). div1 = prescaler disabled. The PDIV
/// codes are the same on every part (DS40002247B 12.5.2, DS40002443A
/// 12.5.2: DIV2 0x0 .. DIV64 0x5, DIV6 0x8 .. DIV48 0xC) under two sets of
/// enumerator names (CLKCTRL_PDIV_2X_gc against CLKCTRL_PDIV_DIV2_gc), so
/// they are written here as the chapter's numbers and test/family_avrxt/clock.cpp
/// holds them against each header's names.
enum class ClockDiv : uint8_t {
    div1 = 0,
    div2 = clock_pdiv(0x0),
    div4 = clock_pdiv(0x1),
    div6 = clock_pdiv(0x8),
    div8 = clock_pdiv(0x2),
    div10 = clock_pdiv(0x9),
    div12 = clock_pdiv(0xA),
    div16 = clock_pdiv(0x3),
    div24 = clock_pdiv(0xB),
    div32 = clock_pdiv(0x4),
    div48 = clock_pdiv(0xC),
    div64 = clock_pdiv(0x5),
};

constexpr uint32_t clock_divisor(ClockDiv d) {
    switch (d) {
    case ClockDiv::div1: return 1;
    case ClockDiv::div2: return 2;
    case ClockDiv::div4: return 4;
    case ClockDiv::div6: return 6;
    case ClockDiv::div8: return 8;
    case ClockDiv::div10: return 10;
    case ClockDiv::div12: return 12;
    case ClockDiv::div16: return 16;
    case ClockDiv::div24: return 24;
    case ClockDiv::div32: return 32;
    case ClockDiv::div48: return 48;
    case ClockDiv::div64: return 64;
    }
    return 0;
}

/// Every main prescaler, in one canonical order. This array is the
/// discrete set behind the runtime regime: a DynamicClock can only ever
/// run at source_hz divided by one of these, so its current rate is an
/// index into this list - which is what lets avrxt/delay.hpp expand
/// per-rate arithmetic at compile time and dispatch on the index
/// (division-free delays at every reachable rate).
inline constexpr ClockDiv clock_divs[] = {
    ClockDiv::div1,  ClockDiv::div2,  ClockDiv::div4,  ClockDiv::div6,
    ClockDiv::div8,  ClockDiv::div10, ClockDiv::div12, ClockDiv::div16,
    ClockDiv::div24, ClockDiv::div32, ClockDiv::div48, ClockDiv::div64};
inline constexpr uint8_t clock_div_count = sizeof(clock_divs) / sizeof(clock_divs[0]);

/// Position of a prescaler in clock_divs (the index delay dispatch uses).
constexpr uint8_t clock_div_index(ClockDiv d) {
    for (uint8_t i = 0; i < clock_div_count; ++i) {
        if (clock_divs[i] == d) return i;
    }
    return 0;
}

/// The main prescaler that turns source_hz into hz exactly, or div1
/// with `ok` false when no prescaler does.
struct DivFor { ClockDiv div; bool ok; };
constexpr DivFor div_for(uint32_t source_hz, uint32_t hz) {
    for (ClockDiv d : clock_divs) {
        if (hz != 0 && source_hz / clock_divisor(d) == hz && source_hz % clock_divisor(d) == 0) {
            return {d, true};
        }
    }
    return {ClockDiv::div1, false};
}

/// What CLK_MAIN can come from (MCLKCTRLA.CLKSEL).
enum class MainSource : uint8_t {
    oschf = CLKCTRL_CLKSEL_OSCHF_gc,
    osc32k = CLKCTRL_CLKSEL_OSC32K_gc,
    xosc32k = CLKCTRL_CLKSEL_XOSC32K_gc,
    extclk = CLKCTRL_CLKSEL_EXTCLK_gc,   ///< XOSCHF: crystal or external clock per SELHF
};

/// The main clock mux, prescaler, CLKOUT and switching status. The
/// source must be running (and an external one stable) before it is
/// selected: a selected source that never toggles is a pending switch
/// only a reset clears (12.3.2).
struct MainClock {
    MainClock() = delete;

    static void prescale(ClockDiv d) { _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, static_cast<uint8_t>(d)); }
    /// The prescaler in force, read back (PEN and PDIV, MCLKCTRLB).
    static ClockDiv prescaler() {
        return static_cast<ClockDiv>(CLKCTRL.MCLKCTRLB & (CLKCTRL_PDIV_gm | CLKCTRL_PEN_bm));
    }

    /// Select the source; keeps CLKOUT as it is. Returns false when the
    /// switch did not complete within the spin bound (SOSC still set).
    static bool select(MainSource s, uint32_t spins = 0xFFFFu) {
        const uint8_t out = static_cast<uint8_t>(CLKCTRL.MCLKCTRLA & CLKCTRL_CLKOUT_bm);
        _PROTECTED_WRITE(CLKCTRL.MCLKCTRLA, static_cast<uint8_t>(static_cast<uint8_t>(s) | out));
        while (spins--) {
            if (!switching()) return true;
        }
        return false;
    }
    /// Select the source and wait for nothing, CLKOUT off: for the clock
    /// failure's body, where the silicon has put CLKOUT off already and a
    /// poll of SOSC would hold the handler. switching() tells the rest.
    static void request(MainSource s) {
        _PROTECTED_WRITE(CLKCTRL.MCLKCTRLA, static_cast<uint8_t>(s));
    }
    static MainSource source() {
        return static_cast<MainSource>(CLKCTRL.MCLKCTRLA & CLKCTRL_CLKSEL_gm);
    }
    /// SOSC: a source switch is in progress.
    static bool switching() { return (CLKCTRL.MCLKSTATUS & CLKCTRL_SOSC_bm) != 0; }

    /// CLK_PER on the CLKOUT pin (PA7): the test instrument of this
    /// peripheral (an oscilloscope reads every rate directly). Cleared
    /// by hardware when a clock failure switches the main clock.
    ///
    /// The register holds CLKSEL too, which a clock failure overwrites: a
    /// store of a value read before the failure would select the dead source
    /// again. So the read, the change and the store are the three
    /// instructions behind the CCP key, within its four (7.4.6.1), where no
    /// interrupt is taken, the NMI included: the failure's body cannot run
    /// between the read and the store. The silicon's own move still can,
    /// in the cycles between the two; its flag then stands, and the body,
    /// right behind, selects OSCHF again and records the failure (over a
    /// crystal that gives no more edges the selection is not taken, the core
    /// on OSCHF all the same: DynamicClock::failure_isr()).
    static void clkout(bool on) {
        uint8_t v;
        if (on) {
            asm volatile("out %[ccp], %[key]" "\n\t"
                         "lds %[v], %[reg]" "\n\t"
                         "ori %[v], %[bit]" "\n\t"
                         "sts %[reg], %[v]"
                         : [v] "=&d"(v)
                         : [ccp] "I"(_SFR_IO_ADDR(CCP)), [key] "r"(static_cast<uint8_t>(CCP_IOREG_gc)),
                           [reg] "n"(_SFR_MEM_ADDR(CLKCTRL.MCLKCTRLA)), [bit] "M"(CLKCTRL_CLKOUT_bm));
            PORTA.DIRSET = PIN7_bm;
        } else {
            asm volatile("out %[ccp], %[key]" "\n\t"
                         "lds %[v], %[reg]" "\n\t"
                         "andi %[v], %[keep]" "\n\t"
                         "sts %[reg], %[v]"
                         : [v] "=&d"(v)
                         : [ccp] "I"(_SFR_IO_ADDR(CCP)), [key] "r"(static_cast<uint8_t>(CCP_IOREG_gc)),
                           [reg] "n"(_SFR_MEM_ADDR(CLKCTRL.MCLKCTRLA)),
                           [keep] "M"(static_cast<uint8_t>(~CLKCTRL_CLKOUT_bm)));
        }
    }
};

// ---- the time base (EA) --------------------------------------------------------

/// MCLKTIMEBASE for a CLK_PER rate: the count of CLK_PER cycles that is
/// one microsecond or more, rounded up (DS40002443A 12.3.6, 12.5.7: a
/// value too small makes the delays timed in it short - the unsafe side;
/// the data sheet's own example, 20 MHz / 6 = 3333333 Hz, gives 4). Five
/// bits: 31 covers 31 MHz, above any CLK_PER the part reaches.
constexpr uint8_t clock_timebase_for(uint32_t hz) {
    const uint32_t t = (hz + 999'999u) / 1'000'000u;
    return static_cast<uint8_t>(t > 31u ? 31u : t);
}

#if defined(CLKCTRL_TIMEBASE_gm)
/// CLKCTRL.MCLKTIMEBASE: the time base the ADC's and the PGA's internal
/// timings and the TWI's bus time-out count in (DS40002443A 31.3.2,
/// 31.3.3.4, 27.3.3.1). It is a CLKCTRL register and a pure function of
/// CLK_PER, so the clock owns it: every Clock init writes it, every
/// DynamicClock switch rewrites it, and no driver writes it. Not under
/// CCP: one STS.
struct ClockTimebase {
    ClockTimebase() = delete;
    static void write(uint8_t cycles) { CLKCTRL.MCLKTIMEBASE = cycles; }
    static uint8_t read() { return static_cast<uint8_t>(CLKCTRL.MCLKTIMEBASE & CLKCTRL_TIMEBASE_gm); }
};
#endif

// ---- clock failure detection ----------------------------------------------------
// The CFD exists on the DB and the EA; on the DA the whole block is
// compiled out (the device header is the authority: no CLKCTRL_CFDEN_bm
// there).
#ifdef CLKCTRL_CFDEN_bm

enum class CfdSource : uint8_t {
    main = CLKCTRL_CFDSRC_CLKMAIN_gc,
    xoschf = CLKCTRL_CFDSRC_XOSCHF_gc,
    xosc32k = CLKCTRL_CFDSRC_XOSC32K_gc,
};

/// The clock failure detector (DS40002247B 12.3.7, DS40002443A 12.3.5):
/// watches one source for edges; on silence it raises the CFD flag,
/// optionally an interrupt (regular or NMI), and - when the main clock is
/// watched - forces CLKSEL back to the start-up source "at its reset
/// frequency" (OSCHF at 4 MHz on the DB; on the EA OSCHF at the fuse's
/// rate); CLKOUT disabled. Once enabled with the NMI interrupt, its registers are
/// read-only until a reset (the safety lock-in). A test bit forces a
/// failure. The flag re-triggers every ten OSC32K cycles while the
/// condition holds; clear it (or fix the clock) to stop.
///
/// ISR body: `cfd()` clears the flag and returns the source in effect
/// - the app binds CLKCTRL_CFD_vect (or NMI_vect) and decides what to
/// do. The clock types' own bodies are the usual answer: a fixed
/// Clock's failure_isr() answers with a clock fault (a panic by
/// default), a DynamicClock's records the fall for follow_failure() to
/// tell every user.
struct ClockFailure {
    ClockFailure() = delete;

    /// Enable the detector on `src`. `forced` writes the test bit with the
    /// enable, in the one store 12.3.7.3.1 prescribes for a run-time test
    /// of a source other than the main clock (CFDEN cleared first, the
    /// source chosen, the flag cleared, then CFDTST and CFDEN together):
    /// the flag rises, the main clock stays. The caller has stopped the
    /// detector and cleared the flag before.
    static void watch(CfdSource src, bool forced = false) {
        _PROTECTED_WRITE(CLKCTRL.MCLKCTRLC,
                         static_cast<uint8_t>(static_cast<uint8_t>(src) | CLKCTRL_CFDEN_bm |
                                              (forced ? CLKCTRL_CFDTST_bm : 0)));
    }
    static void stop() { _PROTECTED_WRITE(CLKCTRL.MCLKCTRLC, 0); }
    /// Interrupt on failure: regular (CLKCTRL_CFD_vect) or non-maskable
    /// (NMI_vect). NMI + enabled + watching locks the CFD configuration
    /// until reset. A standing flag asks for the interrupt only while the
    /// detector is enabled (measured on the DB): stop() holds it back, and
    /// the next watch() lets it in.
    static void interrupt(bool on, bool nmi = false) {
        _PROTECTED_WRITE(CLKCTRL.MCLKINTCTRL, static_cast<uint8_t>(
            (on ? CLKCTRL_CFD_bm : 0) |
            static_cast<uint8_t>(nmi ? CLKCTRL_INTTYPE_NMI_gc : CLKCTRL_INTTYPE_INT_gc)));
    }
    /// Force a failure condition (CFDTST). With the main clock watched
    /// this switches it to the start-up source. Clear with test(false).
    static void test(bool force) {
        const uint8_t keep = static_cast<uint8_t>(CLKCTRL.MCLKCTRLC & (CLKCTRL_CFDSRC_gm | CLKCTRL_CFDEN_bm));
        _PROTECTED_WRITE(CLKCTRL.MCLKCTRLC, static_cast<uint8_t>(keep | (force ? CLKCTRL_CFDTST_bm : 0)));
    }
    static bool failed() { return (CLKCTRL.MCLKINTFLAGS & CLKCTRL_CFD_bm) != 0; }
    static void clear() { CLKCTRL.MCLKINTFLAGS = CLKCTRL_CFD_bm; }

    /// ISR body: acknowledge, report which main source is now in effect.
    [[gnu::always_inline]] static MainSource cfd() {
        clear();
        return MainClock::source();
    }
};

#endif // CLKCTRL_CFDEN_bm

// =============================================================================
// Tasks
// =============================================================================

enum class ClockSource : uint8_t {
    internal,   ///< OSCHF at a rate it can produce (the EA: the fuse's)
    crystal,    ///< XOSCHF crystal on PA0/PA1 (DB and EA)
    external,   ///< external clock on PA0 (the DB and EA through XOSCHF in
                ///< its external-clock mode, the DA directly: its only HF input)
    osc32k,     ///< the internal 32.768 kHz oscillator as main clock
    xosc32k,    ///< the 32.768 kHz crystal (or clock on PF0) as main clock
};

/// The static main clock. `src_hz` is the source's rate and `div` the main
/// prescaler: hz = src_hz / div is CLK_PER, the one truth every driver
/// derives from. `oschf_hz` is the rate OSCHF runs at - the fallback that
/// keeps hz true when an external source fails to start:
///  - on a part whose OSCHF rate is a register field (FRQSEL, the DA/DB)
///    it is src_hz and nothing else: init() sets OSCHF to it;
///  - on a part whose OSCHF rate the OSCCFG fuse chooses (the EA) it is a
///    claim about the fuse - 16 or 20 MHz - which the type cannot check
///    and init() does (matches_fuse(), one read of FUSE.OSCCFG). For an
///    internal source it is the rate itself; for a crystal or an external
///    clock it defaults to src_hz, and a source at another rate names the
///    fuse's explicitly. The fallback is then OSCHF over the prescaler
///    that gives the same CLK_PER, resolved here at compile time.
template <ClockSource src, uint32_t src_hz, ClockDiv div = ClockDiv::div1,
          uint32_t oschf_hz = src_hz>
struct Clock {
    static constexpr ClockSource source = src;
    static constexpr uint32_t source_hz = src_hz;
    static constexpr uint32_t divisor = clock_divisor(div);
    static constexpr uint32_t hz = src_hz / divisor;   ///< CLK_PER = CLK_CPU
    /// The fewest CPU cycles a watchdog cycle lasts during init()'s wait
    /// for an external source, CLK_PER at hz from OSCHF meanwhile
    /// (oschf_cycles_per_wdt()): what Window mode's cut is counted with.
    static constexpr uint16_t wdt_cycles = oschf_cycles_per_wdt(hz);
    static constexpr bool is_static = true;

    static constexpr bool hf = src == ClockSource::internal || src == ClockSource::crystal ||
                               src == ClockSource::external;
    /// The source the clock failure detector falls back to when it watches
    /// the main clock and the external source fails (12.3.7.1): OSCHF "at
    /// its reset frequency", which is 4 MHz where OSCHF's rate is a
    /// register field (the DB) and the fuse's rate where the fuse chooses
    /// it (the EA). The start-up source is the fuse's choice on the DB
    /// (FUSE.OSCCFG's CLKSEL: OSCHF from the factory, or OSC32K): where it
    /// is OSC32K, DynamicClock's failure body brings OSCHF to this rate and
    /// selects it, as it does whatever it finds.
    /// The chapter says nothing of the main prescaler, which returns to its
    /// reset value: no division on the DB, /6 on the EA (both measured).
#if defined(CLKCTRL_FRQSEL_gm)
    static constexpr uint32_t cfd_source_hz = 4'000'000;
#else
    static constexpr uint32_t cfd_source_hz = oschf_hz;
#endif
    static_assert(divisor > 0, "invalid main prescaler");
#if defined(CLKCTRL_FRQSEL_gm)
    static_assert(!hf || oschf_frqsel(src_hz) != 0xFF,
                  "brio Clock: a high-frequency source rate must be one OSCHF can "
                  "produce (1/2/3/4/8/12/16/20/24 MHz) - it is the fallback that keeps "
                  "Clock::hz true when an external source fails to start");
    static_assert(!hf || oschf_hz == src_hz,
                  "brio Clock: on this part OSCHF's rate is set by the driver, and the "
                  "fallback is OSCHF at the source's own rate - leave oschf_hz alone");
#else
    static_assert(!hf || oschf_hz == oschf_fuse_hz_clear || oschf_hz == oschf_fuse_hz_set,
                  "brio Clock: on this part the OSCCFG fuse chooses OSCHF's rate - 16 or "
                  "20 MHz (DS40002443A 8.8.2.3); name that rate as the claim (the internal "
                  "source's own rate, or the fourth argument beside a crystal or a clock)");
    static_assert(src != ClockSource::internal || oschf_hz == src_hz,
                  "brio Clock: an internal source runs at the fuse's rate - src_hz is that claim");
    static_assert(!hf || div_for(oschf_hz, hz).ok,
                  "brio Clock: no main prescaler brings OSCHF at the fuse's rate to "
                  "Clock::hz - the fallback that keeps hz true when the external source "
                  "fails to start would run at another rate");
#endif
    static_assert(hf || src_hz == 32'768, "brio Clock: the 32 kHz sources are 32768 Hz");
    static_assert(src_hz % divisor == 0, "source rate not divisible by the prescaler");
    static_assert(hz <= clk_main_max_hz && (!hf || src_hz <= clk_main_max_hz),
                  "brio Clock: CLK_MAIN must not exceed the part's maximum (24 MHz on "
                  "the AVR DA/DB, 20 MHz on the AVR EA - the latter from VDD 4.5 V)");
#if defined(F_CPU)
    static_assert(hz == F_CPU,
                  "brio Clock: this build defines F_CPU with a value different "
                  "from Clock::hz. Either unflag -DF_CPU (this project does) or "
                  "make it equal: never two truths");
#endif
#if !defined(CLKCTRL_XOSCHFCTRLA)
    static_assert(src != ClockSource::crystal,
                  "brio Clock: the HF crystal (XOSCHF) exists on the DB and the EA; the "
                  "DA takes an external CLOCK on PA0 directly (ClockSource::external)");
#endif

#if defined(CLKCTRL_CFDEN_bm)
    /// The clock failure detector's interrupt body under a fixed clock,
    /// for a program whose detector watches the main clock: the program's
    /// ISR(CLKCTRL_CFD_vect) or ISR(NMI_vect) calls it. False when the
    /// detector was not the reason (its flag down: the caller's to
    /// handle). Otherwise the flag is cleared and OnFault::fault() runs:
    /// the silicon has moved CLK_MAIN to OSCHF at cfd_source_hz, nothing
    /// in a program with a fixed clock can follow the new rate, so the
    /// default (util/clock.hpp's CrystalFaultPanic) stops the program on
    /// platform P; a program that would rather carry on names a type of
    /// its own with a static fault(). True if fault() returns.
    template <Platform P, class OnFault = CrystalFaultPanic<P>>
    [[gnu::always_inline]] static bool failure_isr() {
        if (!ClockFailure::failed()) {
            return false;
        }
        ClockFailure::clear();
        OnFault::fault();
        return true;
    }
#endif

    /// Whether the part runs OSCHF at the rate this type claims. Where the
    /// rate is a register field the driver sets, always; where the OSCCFG
    /// fuse chooses it, one read of FUSE.OSCCFG (the CPU reads the fuses
    /// at their data-space addresses, DS40002443A 8.8).
    static bool matches_fuse() {
#if defined(CLKCTRL_FRQSEL_gm)
        return true;
#else
        if constexpr (!hf) {
            return true;
        } else {
            const uint32_t fused = (FUSE.OSCCFG & FUSE_OSCHFFRQ_bm) ? oschf_fuse_hz_set
                                                                     : oschf_fuse_hz_clear;
            return fused == oschf_hz;
        }
#endif
    }

    /// Bring CLK_PER to `hz`. Returns true when running from the
    /// requested source - for OSCHF itself, once the switch has completed
    /// and OSCHFS reads stable within their bounded waits, false when
    /// either runs out - false when an external source failed to start
    /// and the fallback is running instead: OSCHF at the same CLK_PER for
    /// the high-frequency sources, OSC32K for xosc32k. On a part whose
    /// OSCHF rate is a fuse's, false too when the fuse does not match the
    /// claim - and then nothing is written: the part keeps its reset clock
    /// (the fuse's rate over /6) and Clock::hz is not true. Call first in
    /// main(), before any driver's init(clock) and before sei(): a setup
    /// verb that masks nothing and waits in bounded polls only (the
    /// opening comment lists them).
    static bool init() {
#if defined(CLKCTRL_FRQSEL_gm)
        if constexpr (hf) {
            // Baseline and fallback: OSCHF at the target rate, prescaled.
            (void)Oschf::set_hz(src_hz);          // rate static_asserted above
            Oschf::run_standby(true);
            MainClock::prescale(div);
            const bool on_oschf = MainClock::select(MainSource::oschf);
            const bool stable = clkctrl_wait(CLKCTRL_OSCHFS_bm, 0xFFFFu);
            if constexpr (src == ClockSource::internal) {
                return on_oschf && stable;   // a bounded wait that ran out is no clock
            } else {
                (void)on_oschf;   // the fallback's: the external source decides the answer
                (void)stable;
#if defined(CLKCTRL_XOSCHFCTRLA)
                if constexpr (src == ClockSource::crystal) {
                    Xoschf::start_crystal(src_hz);
                } else {
                    Xoschf::start_external(src_hz);
                }
                SourceWait w(0xFFFFu, wdt_cycles, source_wait_own_cycles);   // the boot step's one budget
                if (!w.clkctrl(CLKCTRL_EXTS_bm)) {
                    Xoschf::stop();                         // release PA0/PA1, stay on OSCHF
                    return false;
                }
                // Out of time only where the source died between its status
                // and here: OSCHF is written back, but the switch waits for
                // an edge and only a reset withdraws it (12.3.2).
                if (!MainClock::select(MainSource::extclk)) {
                    (void)MainClock::select(MainSource::oschf);
                    return false;
                }
                return true;
#else
                // DA: EXTCLK is a direct input on PA0 - nothing to
                // enable, and EXTS only answers while the clock is
                // requested: ask through extclk_seen() BEFORE selecting,
                // because a selected source that never toggles leaves a
                // switch pending that only a reset clears.
                // Three waits of 0xFFFF polls each at the most, one budget.
                SourceWait w(3ul * 0xFFFFu, wdt_cycles, source_wait_own_cycles);
                if (!extclk_seen(w)) {
                    return false;                   // stay on the OSCHF fallback
                }
                if (!MainClock::select(MainSource::extclk)) {
                    (void)MainClock::select(MainSource::oschf);
                    return false;
                }
                return true;
#endif
            }
        } else {
            return init_32k();
        }
#else
        // The EA: OSCHF's rate is the fuse's. Every write below is to a
        // register the fuse leaves alone, and the order keeps CLK_PER at
        // or below its final value at every step (CLK_MAIN never exceeds
        // the 20 MHz any source here is bounded by).
        if constexpr (hf) {
            if (!matches_fuse()) {
                return false;                       // reset clock kept: fuse/6
            }
            constexpr ClockDiv fb = div_for(oschf_hz, hz).div;   // the fallback's prescaler
            Oschf::run_standby(true);               // RMW: bits 3:2 untouched (12.5.8)
            MainClock::prescale(fb);
            const bool on_oschf = MainClock::select(MainSource::oschf);
            const bool stable = clkctrl_wait(CLKCTRL_OSCHFS_bm, 0xFFFFu);
            ClockTimebase::write(clock_timebase_for(hz));
            if constexpr (src == ClockSource::internal) {
                return on_oschf && stable;   // a bounded wait that ran out is no clock
            } else {
                (void)on_oschf;   // the fallback's: the external source decides the answer
                (void)stable;
                if constexpr (src == ClockSource::crystal) {
                    Xoschf::start_crystal(src_hz);
                } else {
                    Xoschf::start_external(src_hz);
                }
                SourceWait w(0xFFFFu, wdt_cycles, source_wait_own_cycles);   // the boot step's one budget
                if (!w.clkctrl(CLKCTRL_EXTS_bm)) {
                    Xoschf::stop();                 // release PA0/PA1, stay on OSCHF
                    return false;
                }
                // CLK_PER is hz on both sides of the switch; where the two
                // prescalers differ, the one that lowers CLK_PER in between
                // goes first.
                if constexpr (fb == div) {
                    if (MainClock::select(MainSource::extclk)) return true;
                } else if constexpr (src_hz > oschf_hz) {
                    MainClock::prescale(div);
                    if (MainClock::select(MainSource::extclk)) return true;
                } else {
                    if (MainClock::select(MainSource::extclk)) {
                        MainClock::prescale(div);
                        return true;
                    }
                }
                MainClock::prescale(fb);
                (void)MainClock::select(MainSource::oschf);
                return false;
            }
        } else {
            const bool ok = init_32k();
            ClockTimebase::write(clock_timebase_for(hz));
            return ok;
        }
#endif
    }

private:
    /// The 32 kHz sources as the main clock (inlined: one body, the init
    /// of every part).
    [[gnu::always_inline]] static bool init_32k() {
        if constexpr (src == ClockSource::osc32k) {
            MainClock::prescale(div);
            Osc32k::run_standby(true);
            (void)clkctrl_wait(CLKCTRL_OSC32KS_bm, 0xFFFFu);
            return MainClock::select(MainSource::osc32k);
        } else {
            // Forced on while it is waited for (nothing requests it
            // yet, so XOSC32KS would never be set), then selected -
            // the main clock is a requester - and the force dropped
            // unless whoever started it had asked for it.
            //
            // THE WAIT IS A TIME: it runs on OSC32K, the fallback, selected
            // first and with the prescaler off, so its polls count a clock
            // whose rate the chapter bounds instead of whatever the part was
            // left at (the DA/DB's reset 4 MHz, the EA's fuse rate), and
            // the watchdog's cycles with them - the arithmetic beside
            // xosc32k_start_polls. The prescaler goes off only once the switch to
            // OSC32K has completed, so CLK_PER never exceeds the rate it
            // had; a switch that did not complete leaves the prescaler and
            // makes the wait one whose rate is not known (Window mode then
            // asks the crystal once). The type's prescaler is written after
            // the wait, on either outcome.
            const bool was_forced = Xosc32k::enabled() && Xosc32k::forced_on();
            const bool osc32k_was_forced = Osc32k::forced_on();
            if (!Xosc32k::enabled()) {
                Xosc32k::start_crystal(Xosc32kStartup::cycles64k, false, true);
            } else {
                Xosc32k::force_on(true);
            }
            Osc32k::run_standby(true);
            (void)clkctrl_wait(CLKCTRL_OSC32KS_bm, 0xFFFFu);
            // The wait's budget is built here, at the rate the part was left
            // at, so that none of its own work runs at 32 kHz: a WDR in
            // Normal mode, the cut in Window mode, the cycles outside the
            // polls deducted (the arithmetic beside xosc32k_start_polls).
            const bool prescaled = (static_cast<uint8_t>(MainClock::prescaler()) & CLKCTRL_PEN_bm) != 0u;
            SourceWait w(xosc32k_start_polls, 32u,
                         prescaled ? xosc32k_outside_cycles_prescaled : xosc32k_outside_cycles);
            const bool on_osc32k = MainClock::select(MainSource::osc32k);
            bool up;
            if (on_osc32k) {
                w.kick();                           // Normal mode: the switch behind, a period restarts
                MainClock::prescale(ClockDiv::div1);
                up = w.clkctrl(CLKCTRL_XOSC32KS_bm);
            } else {
                up = Xosc32k::wait_stable(xosc32k_start_polls);
            }
            MainClock::prescale(div);
            if (!up) {
                Xosc32k::stop();
                return false;                       // the fallback runs: OSC32K, forced as the osc32k source leaves it
            }
            const bool ok = MainClock::select(MainSource::xosc32k);
            if (!was_forced) {
                Xosc32k::force_on(false);
            }
            if (!osc32k_was_forced) {
                Osc32k::run_standby(false);         // the wait's own force, given back
            }
            return ok;
        }
    }
};

/**
 * The runtime regime. Boot is a static Clock<...> naming the source and
 * its rate; the dynamic set is that rate over the twelve main prescalers
 * (the app speaks Hz - the prescaler that produces it is this silicon's
 * detail, resolved by div_for). Users are the drivers whose divisors
 * follow CLK_PER, each a ClockUser (util/clock.hpp: serves, prepare,
 * commit), checked by the concept where the list is written. Their
 * serves() is checked for the rate a set<hz>() names, at compile time,
 * and for any other at prepare(): the set is implied by the prescaler
 * ladder rather than chosen, so a user that cannot serve its slowest
 * rungs (a converter's minimum clock) refuses those rungs, not the type.
 *
 * A switch asks, then tells (docs/design/clock.md): prepare(hz) asks
 * every user whether it may move now and answers ready, busy or cannot,
 * waiting for nothing; commit() reprograms the main prescaler and then
 * tells every user the rate reached, in list order; abandon() drops a
 * prepared switch. set(hz) is the three in one call and answers
 * RateChange: done, busy (a user had work in flight - a byte in a
 * transmitter, a transaction, a conversion - and nothing moved: ask again
 * later), refused (not a rate of the set, a user cannot follow it, or
 * the clock is running and the switch is not the caller's), or failed
 * (the crystal's failure landed inside the switch; the prescaler itself
 * always takes). Main context
 * only: main(), or an active object's handler.
 *
 * The three situations (util/clock.hpp's ClockState): `boot`, the reset value, where
 * the clock starts at init() or init(hz) and no program code switches it
 * (the unkeyed switch is private: the library's own, refused from
 * `running` on); `running`, from run_begins() on - the call the kernel
 * makes as run() begins where the program declares this clock in its
 * platform type - where the keyed set(RateKey, hz), the power manager's
 * clock round (util/power.hpp), is the one switch; `failed`, after the clock failure detector moved
 * CLK_MAIN to OSCHF (failure_isr(), below), until follow_failure() has
 * told every user. F_CPU must not be defined for this type: no rate is
 * fixed any more.
 *
 *   using Boot = brio::Clock<brio::ClockSource::crystal, 24'000'000>;
 *   using SysClock = brio::DynamicClock<Boot, Serial, Twi0>;
 *   constexpr SysClock clock;
 *   ...
 *   SysClock::init();                 // Boot's init: 24 MHz
 *   // or SysClock::init<4'000'000>(): start at another rate of the set
 *   ...
 *   // during run(), the one switch: a clock round, through the power
 *   // manager the platform type declares the clock for (util/power.hpp)
 *   brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::reply_to<Me, brio::RateOutcome>()});
 */
template <typename Boot, ClockUser... Users>
struct DynamicClock {
    /// A rate is its hertz figure here: the ladder's rungs that share one
    /// are one divider (util/power.hpp's RateRequested names the rate).
    static constexpr bool hz_names_rate = true;
    static constexpr ClockSource source = Boot::source;
    static constexpr uint32_t source_hz = Boot::source_hz;
    static constexpr bool is_static = false;
    /// Whether a failure can be told of this clock's root: a detector in
    /// the part and a source from outside, the two failure_isr() asks for.
    /// Where it is false the questions below do not exist in the code.
#if defined(CLKCTRL_CFDEN_bm)
    static constexpr bool can_fall = source == ClockSource::crystal || source == ClockSource::external;
#else
    static constexpr bool can_fall = false;
#endif
    static_assert(Boot::divisor == 1, "DynamicClock: give Boot the source rate with div1; "
                                      "the prescaler is what set() changes");
#if defined(F_CPU)
    static_assert(false, "brio DynamicClock: F_CPU must not be defined with a "
                         "runtime clock - the rate has one truth, Clock::hz");
#endif

    /// The rate in force. Main context, whatever the failure body does
    /// meanwhile: after a failure, until follow_failure(), it is the
    /// fallback's rate at the index the body recorded - two byte loads, so
    /// a reading the body lands beside is never half of one rate and half
    /// of another (hz_ is a 32-bit word main context alone writes; the body
    /// writes bytes). A handler that calls it while main context stores
    /// that word - inside a start, a round or follow_failure() - may read a
    /// mix: take rate_index(), one byte, there.
    static uint32_t hz() {
#if defined(CLKCTRL_CFDEN_bm)
        if (failed_) {
            return fallback_hz_[idx_];
        }
#endif
        return hz_;
    }

    /// The discrete-rate surface (what avrxt/delay.hpp dispatches on).
    /// A dynamic clock only ever runs at source_hz / clock_divs[i]: the
    /// whole set is known from the type, so per-rate arithmetic can be
    /// expanded and folded per index at compile time, and the one
    /// runtime fact is which index is current - a byte, not a division.
    static constexpr uint8_t rate_count = clock_div_count;
    static constexpr uint32_t rate_hz(uint8_t i) {
        return source_hz / clock_divisor(clock_divs[i]);
    }
    static uint8_t rate_index() { return idx_; }

    /// Is U one of the users this clock lists? Drivers assert this in
    /// init(clock) (clock_follows): a clocked driver forgotten in the list
    /// would keep running at the old rate in silence - a compile error
    /// instead.
    template <typename U>
    static constexpr bool lists = (std::same_as<U, Users> || ...);

    /// Boot configuration, then Boot::hz, telling nobody; after a failure
    /// that follow_failure() has followed it brings the crystal back and
    /// lifts fallen() - only when the root truly came back. The users then
    /// still hold the fallback's divisors: the next clock round tells them
    /// the rate, or the program gives each driver its own init(clock) or
    /// commit(hz()) again. A false answer there
    /// keeps fallen(), so no set() can follow: Boot::init() has moved OSCHF
    /// and the prescaler to its fallback under the users, and the rate the
    /// silicon then runs, read back, is recorded and told to every user
    /// here, by the forced commit's verbs. See Clock::init for the return.
    ///
    /// A CRYSTAL'S FAILURE AND THIS CALL. Over a failure nobody has
    /// followed the answer is false and nothing is done: the users are
    /// owed the fallback's rate first. A flag that stands with no body run
    /// (interrupts masked, or the program polls) is taken down here: the
    /// root it tells of is asked anew. A failure that lands inside the call
    /// ends it on the fallback: false, the core on OSCHF at its reset rate,
    /// hz() and rate_index() that rate's, state() `failed`,
    /// follow_failure() owed. The sequence goes on after the body has
    /// returned, so the question is the call's last act but one store: a
    /// failure behind it finds the start made, and is one that came a
    /// moment after. The question is the detector's flag, not the main
    /// clock's selection, which this call itself writes.
    static bool init() {
        const bool was_fallen = fell_;
        if constexpr (can_fall) {
            if (failed_) {
                return false;
            }
#if defined(CLKCTRL_CFDEN_bm)
            ClockFailure::clear();
#endif
        } else {
            failed_ = false;   // nothing sets it: no failure body serves this source
        }
        const bool ok = Boot::init();
#if defined(CLKCTRL_CFDEN_bm)
        bool dead = was_fallen && !ok;
        if constexpr (can_fall) {
            dead = dead && !fell_inside();   // a failure inside the call ends it below
        }
        if (dead) {
            record_running();
            (void)users_fail_over<false, Users...>(hz_);   // init()'s false already says the root is dead
            return ok;
        }
        if constexpr (!can_fall) {
            if (failed_) {
                return false;   // never: the store above stands
            }
        }
#else
        (void)was_fallen;   // no detector on this part: nothing ever falls
#endif
        hz_ = Boot::hz;
        idx_ = 0;   // the prescaler Boot::init() wrote
        if constexpr (can_fall) {
            // After the two stores above, never before: idx_ is the body's
            // too, and the silicon moves the prescaler with the fall.
            record_stored();
            if (fell_inside()) {
                end_on_fallback();
                return false;
            }
        }
        fell_ = false;
        return ok;
    }

    /// Start at `hz`, a rate of the set, instead of the boot rate: the
    /// boot's own act - starting at a rate is not a change, so nobody is
    /// asked or told (call it before any user's init(), as init()). False
    /// when `hz` is not a rate of the set, or as init()'s false, and false
    /// with nothing done once the kernel runs (the clock's `running`
    /// state) or over a crystal's failure nobody has followed. A crystal
    /// that never started leaves `hz` in force all the same, from OSCHF at
    /// the source's rate; one that failed inside the call ends it on the
    /// fallback, and one still dead after a failure leaves it at the rate
    /// init() has just told the users: in both the prescaler is not moved
    /// to `hz`. The
    /// template form refuses a rate the set has not got at compile time.
    /// After this, a rate changes only through the power manager's clock
    /// round (util/power.hpp's RateRequested): this clock has no other
    /// public switch.
    static bool init(uint32_t hz) {
        if (state() != ClockState::boot) {
            return false;   // not a boot any more: the rate changes through the manager's round
        }
        const DivFor d = div_for(source_hz, hz);
        if (!d.ok) {
            return false;
        }
        const bool ok = init();
        if constexpr (can_fall) {
            if (failed_ || fell_) {
                return false;
            }
        }
        apply(clock_div_index(d.div));
        if constexpr (can_fall) {
            record_stored();
            if (fell_inside()) {
                end_on_fallback();
                return false;
            }
        }
        return ok;
    }
    template <uint32_t hz>
    static bool init() {
        static_assert(can_run_at(hz),
                      "DynamicClock: this rate is not source_hz divided by an available main prescaler");
        return init(hz);
    }

    /// Can this clock run at `hz` (source_hz / an existing prescaler)?
    static constexpr bool can_run_at(uint32_t hz) { return div_for(source_hz, hz).ok; }

    // ---- the three situations ----------------------------------------------

    /// The situation a switch is in (util/clock.hpp's ClockState).
    static ClockState state() {
        if (failed_) {
            return ClockState::failed;
        }
        return running_ ? ClockState::running : ClockState::boot;
    }
    /// The program's kernel runs from now on: the one switch is the keyed
    /// one, the power manager's. One store; main context,
    /// called once as run() begins.
    static void run_begins() { running_ = true; }
    /// After a failure the clock runs on OSCHF over the prescaler, and
    /// the rates of its set - the crystal's over the prescalers - are not
    /// the silicon's any more: follow_failure() leaves this true, every
    /// switch refused, until init() brings the crystal back.
    static bool fallen() { return fell_; }

    // ---- the switch: ask, then tell -----------------------------------------

private:   // the switch is the power manager's: its key below, nothing else (util/clock.hpp)
    /// Ask every user whether the clock may move to `hz` now, waiting for
    /// nothing: `ready` (the switch is prepared: commit() makes it),
    /// `busy` (a user has work in flight: nothing prepared, ask again),
    /// `cannot` (no prescaler reaches `hz`, a user cannot follow it, or the
    /// clock is not in `boot` - see run_begins() - or has fallen, so the
    /// switch is not this caller's). Main context.
    static ClockReady prepare(uint32_t hz) {
        if (running_ || failed_ || fell_) {
            return ClockReady::cannot;
        }
        return prepare_rate(hz);
    }
    /// The keyed form, the power manager's (util/clock.hpp's RateKey): the
    /// same question in `boot` or `running`; `cannot` only after a failure
    /// that follow_failure() has not followed yet.
    static ClockReady prepare(RateKey, uint32_t hz) {
        if (failed_ || fell_) {
            return ClockReady::cannot;
        }
        return prepare_rate(hz);
    }

    /// Make the prepared switch: the main prescaler, then every user told
    /// the rate reached, in list order. `done`; `refused` when nothing is
    /// prepared (no ready prepare() since the last commit or abandon);
    /// `failed` when the clock failure detector's body ran while the
    /// prescaler moved - its record (OSCHF over the prescaler in force,
    /// read back) wins, and no user is told - or while the users were being
    /// told: those hold the dividers of a rate that is gone. Either way the
    /// users are follow_failure()'s to tell. Call
    /// it right after the prepare() that answered ready, in the same
    /// handler: the users' readiness is a fact of that moment. Main
    /// context; never waits.
    static RateChange commit() {
        if (pending_ >= rate_count) {
            return RateChange::refused;
        }
        const uint8_t i = pending_;
        pending_ = no_rate;
        users_hold_tick<Users...>();
        apply(i);
        record_stored();
#if defined(CLKCTRL_CFDEN_bm)
        if constexpr (can_fall) {
            if (failed_) {
                settle_fall();
                return RateChange::failed;
            }
        } else if (failed_) {   // never: no failure body serves this source
            record_fall();
            return RateChange::failed;
        }
#endif
        users_commit<false, Users...>(hz_);
        if constexpr (can_fall) {
            // Nothing above has written the record since the last question:
            // the body's stands.
            if (failed_) {
                return RateChange::failed;
            }
        }
        return RateChange::done;
    }
    /// Drop a prepared switch: nothing moves.
    static void abandon() { pending_ = no_rate; }

    /// Switch to a rate known at compile time (checked: unreachable rates
    /// do not compile): prepare, then commit. The answers of set(hz).
    template <uint32_t hz>
    static RateChange set() {
        static_assert(can_run_at(hz),
                      "DynamicClock: this rate is not source_hz divided by an "
                      "available main prescaler");
        static_assert(users_serve<Users...>(hz),
                      "brio DynamicClock: a listed user cannot serve this rate (its "
                      "serves() says no)");
        return set(hz);
    }
    /// Switch to a rate chosen at run time: prepare, then commit, in one
    /// call. `done`; `busy` (a user had work in flight, nothing moved);
    /// `refused` (not a rate of the set, a user cannot follow it, or the
    /// clock is not in `boot`). Main context; never waits.
    static RateChange set(uint32_t hz) {
        return finish(prepare(hz));
    }
public:
    /// The keyed switch, the power manager's (util/clock.hpp's RateKey).
    static RateChange set(RateKey key, uint32_t hz) {
        return finish(prepare(key, hz));
    }
    /// The keyed switch to the rate at index `i` of the ladder (each rung
    /// at a hertz figure of its own) - the power manager's.
    static RateChange set_index(RateKey key, uint8_t i) {
        return i < rate_count ? set(key, rate_hz(i)) : RateChange::refused;
    }

    // ---- the failure of the crystal -----------------------------------------

#if defined(CLKCTRL_CFDEN_bm)
    /**
     * The clock failure detector's interrupt body, for a program whose
     * detector watches the main clock (ClockFailure::watch(CfdSource::
     * main) and ClockFailure::interrupt(true), regular or NMI): the
     * program's ISR(CLKCTRL_CFD_vect) or ISR(NMI_vect) calls it. True when
     * the detector was the reason - its flag stood and is cleared - and
     * false otherwise, the caller's to handle.
     *
     * By the time it runs the silicon has already moved CLK_MAIN to OSCHF
     * at its reset frequency (Boot::cfd_source_hz, 12.3.7.1). The chapter
     * says nothing of the main prescaler. The body makes two things of
     * the silicon agree with that rate and records the rest: the state
     * `failed` and the rate in force, cfd_source_hz over the prescaler READ
     * BACK.
     *  - The main clock to OSCHF, OSCHF to its reset rate where that is a
     *    register field: both already so after most falls. Not where a fuse
     *    made OSC32K the start-up source (the DB's FUSE.OSCCFG), nor where
     *    main context stored an older CLKSEL behind the silicon's move (a
     *    start's selection, MainClock::clkout()). The body does not wait
     *    for the switch. From OSC32K it takes some of its cycles, the core
     *    slower than the record until then, so a delay is longer. An older
     *    CLKSEL stored over a crystal that is really dead leaves a switch
     *    that waits for its edge and takes no other selection (12.3.2, and
     *    so measured): the core stays on OSCHF at its reset rate, which is
     *    what the record says, and the next start that brings the crystal
     *    up completes it. A crystal that came back by itself before that
     *    would take the core with it, unrecorded. MainClock::clkout() leaves
     *    that only the silicon's move inside its three instructions.
     *  - The fall returns the prescaler to its reset value - no division on
     *    the DB, /6 on the EA, both measured - which from a lower rung
     *    RAISES the rate: a core at 24 MHz over 64 finds itself at 4 MHz.
     *    The body writes the rung on record back, so that a delay_us() in
     *    progress is short by no more than what ran between the fall and
     *    this body (a few instructions; the whole of a masked section the
     *    vector had to wait for), and MCLKTIMEBASE, where the clock owns
     *    it, covers its microsecond again.
     * A start or a switch it lands inside goes on after it returns, sees the
     * state, and reads the record again as its last act. Nothing of this
     * family's kernel tick rides CLK_PER (the RTC's PIT is the timebase), so
     * there is no tick to reload here, and the rest - every user told the
     * new rate - is follow_failure()'s, in main context. Until then
     * delay_us() keeps the rate index of the rate that failed, whose rate is
     * never below the fallback's (checked here), so every delay stays "at
     * least".
     *
     * EVERY FLAG IS A FAILURE HERE, whatever CLKSEL reads: a store of main
     * context's can have covered the silicon's, so a crystal selected is no
     * proof that the flag is old. A flag is old only under the regular
     * vector, when it waits, interrupts masked, while the failure is dealt
     * with without it; it is taken down there, by follow_failure() and by
     * the beginning of a start. A failure right behind the clear raises it
     * again, and the vector with it. The detector is the main clock's: its
     * run-time test of another source (12.3.7.3.1) is polled, with this
     * vector off, or it is taken for the main clock's failure.
     */
    [[gnu::always_inline]] static bool failure_isr() {
        static_assert(can_fall,
                      "brio DynamicClock: the failure body is for a clock whose source is "
                      "external - an internal one has nothing to fail");
        static_assert(Boot::cfd_source_hz <= source_hz,
                      "brio DynamicClock: the detector's fallback runs faster than the "
                      "source, and every delay_us() before follow_failure() would be short");
        if (!ClockFailure::failed()) {
            return false;
        }
        ClockFailure::clear();
        select_fallback();
        MainClock::prescale(clock_divs[idx_]);
        record_fall();
        failed_ = true;
        return true;
    }

    /// The forced commit after a failure, in main context: the clock's own
    /// MCLKTIMEBASE (where it owns one), then every user moved to the rate
    /// in force with no prepare() (util/clock.hpp's users_fail_over(): a
    /// user's fail_over() where it has one, which ends what it had in
    /// flight - a host's transfer owed clock_lost_status - its commit()
    /// otherwise), the state back to `boot` or `running` and fallen() set,
    /// so every switch is refused until init() brings the crystal back.
    /// `done` when every user follows the fallback; `failed` when one
    /// cannot (a port whose baud the fallback cannot make, left as it
    /// was); `refused`, nothing done, when there was no failure to follow.
    /// A program calls it from the active object its failure body posted
    /// to; a declaring program's power manager calls it from its next
    /// dispatch (util/power.hpp).
    static RateChange follow_failure() {
        if (!failed_) {
            return RateChange::refused;
        }
        // Said again in main context: a read-modify-write of CLKSEL's or
        // OSCHF's register that the body landed inside (Oschf::run_standby(),
        // autotune()) has stored what it read before the failure, and has
        // ended by now. Until here nothing ran short for it: every delay and
        // divisor was still the lost rate's.
        select_fallback();
        hz_ = fallback_hz_[idx_];   // the failure body's record, main context's word from here
#if defined(CLKCTRL_TIMEBASE_gm)
        ClockTimebase::write(clock_timebase_for(hz_));
#endif
        pending_ = no_rate;
        const bool all = users_fail_over<false, Users...>(hz_);
        fell_ = true;
        ClockFailure::clear();   // a flag still waiting for its vector is of the failure just followed
        failed_ = false;
        return all ? RateChange::done : RateChange::failed;
    }
#endif

private:
    static constexpr uint8_t no_rate = 0xFFu;

    /// The fall's record: the index of the prescaler the silicon holds
    /// (the delay's dispatch: a rate of the crystal's never below the
    /// fallback's, checked where failure_isr() is bound), whose rate over
    /// OSCHF's reset frequency hz() answers until follow_failure() makes it
    /// hz_. One byte store: the failure body may be the NMI, which no mask
    /// keeps out, so it writes no word wider than the core's single access.
    [[gnu::always_inline]] static void record_fall() {
        idx_ = clock_div_index(MainClock::prescaler());
    }

    /// OSCHF at its reset rate and the main clock on it, waiting for nothing.
    [[gnu::always_inline]] static void select_fallback() {
#if defined(CLKCTRL_FRQSEL_gm)
        Oschf::set_hz<Boot::cfd_source_hz>();
#endif
        MainClock::request(MainSource::oschf);
    }

    /// Whether the root was lost inside a start about to answer: the
    /// detector's flag stands, because interrupts are masked (a start comes
    /// before sei()) or the program polls it, or the body has taken it and
    /// left its mark. The flag first: the body, landing between the two
    /// reads, moves the one into the other.
    [[gnu::always_inline]] static bool fell_inside() {
#if defined(CLKCTRL_CFDEN_bm)
        const bool waiting = ClockFailure::failed();
        return waiting || failed_;
#else
        return false;
#endif
    }

    /// The record read again behind a fall, main context's, at the end of a
    /// start or a switch it landed inside; MCLKTIMEBASE, where the clock owns
    /// it, with it: the step the failure landed beside may have written it
    /// for a rate below the record's.
    static void settle_fall() {
        record_fall();
#if defined(CLKCTRL_TIMEBASE_gm)
        ClockTimebase::write(clock_timebase_for(fallback_hz_[idx_]));
#endif
    }

    /// Between a start's or a switch's stores of the record and the
    /// question whether the body has run: the compiler is held to that
    /// order. idx_ is no volatile, and a store of it moved past the question
    /// would cover what the body wrote in between. No instruction.
    [[gnu::always_inline]] static void record_stored() {
        if constexpr (can_fall) {
            std::atomic_signal_fence(std::memory_order_seq_cst);
        }
    }

    /// The last act of a start a failure landed inside, whatever step it
    /// landed in: one ahead of the crystal's selection has been undone by
    /// the steps after it, which set OSCHF to the source's rate and
    /// selected the crystal. The main clock to OSCHF, OSCHF to its reset
    /// rate where that is a register field, the record read back, the
    /// state. XOSCHF stays enabled, the section naming what a failure
    /// changes and that not among it (12.3.7.1): the next init() starts it
    /// again. A body still waiting for its vector finds the same silicon and
    /// records the same; follow_failure() takes its flag down.
    static void end_on_fallback() {
        select_fallback();
        (void)MainClock::select(MainSource::oschf);   // waited for, within its bound
        settle_fall();
        failed_ = true;
    }

#if defined(CLKCTRL_CFDEN_bm)
    /// The record of what the silicon runs, every term read back: the
    /// main clock's selection (OSCHF at the rate Oschf::running_hz()
    /// reads, the high-frequency source at source_hz, either 32 kHz
    /// source at 32768 Hz) over the prescaler in force, whose index is
    /// the delay's dispatch as in record_fall().
    static void record_running() {
        const ClockDiv div = MainClock::prescaler();
        uint32_t root = 32'768u;
        switch (MainClock::source()) {
        case MainSource::oschf: root = Oschf::running_hz(); break;
        case MainSource::extclk: root = source_hz; break;
        default: break;
        }
        idx_ = clock_div_index(div);
        hz_ = root / clock_divisor(div);
    }
#endif

    static ClockReady prepare_rate(uint32_t hz) {
        pending_ = no_rate;
        const DivFor d = div_for(source_hz, hz);
        if (!d.ok || !users_serve<Users...>(hz)) {
            return ClockReady::cannot;
        }
        const ClockReady r = users_prepare<Users...>(hz);
        if (r == ClockReady::ready) {
            pending_ = clock_div_index(d.div);
        }
        return r;
    }

    static RateChange finish(ClockReady r) {
        if (r == ClockReady::ready) {
            return commit();
        }
        return r == ClockReady::busy ? RateChange::busy : RateChange::refused;
    }

    /// Switch the prescaler to rate i. Where the clock owns MCLKTIMEBASE
    /// it moves on the side of the switch that keeps it covering a
    /// microsecond throughout: before the prescaler when the rate rises,
    /// after it when the rate falls. One STS of a value per rate index, a
    /// table built from the type.
    static void apply(uint8_t i) {
        const ClockDiv d = clock_divs[i];
        const uint32_t next = rate_hz(i);
#if defined(CLKCTRL_TIMEBASE_gm)
        if (next > hz_) {
            ClockTimebase::write(timebase_.v[i]);
            MainClock::prescale(d);
        } else {
            MainClock::prescale(d);
            ClockTimebase::write(timebase_.v[i]);
        }
#else
        MainClock::prescale(d);
#endif
        hz_ = next;
        idx_ = i;
    }

#if defined(CLKCTRL_TIMEBASE_gm)
    struct TimebaseTable { uint8_t v[clock_div_count]; };
    static constexpr TimebaseTable timebase_table() {
        TimebaseTable t{};
        for (uint8_t i = 0; i < clock_div_count; ++i) {
            t.v[i] = clock_timebase_for(rate_hz(i));
        }
        return t;
    }
    static constexpr TimebaseTable timebase_ = timebase_table();
#endif

#if defined(CLKCTRL_CFDEN_bm)
    /// The rate after a fall, per prescaler: the fallback source over it.
    static constexpr uint32_t fallback_hz_[clock_div_count] = {
        Boot::cfd_source_hz / clock_divisor(clock_divs[0]),
        Boot::cfd_source_hz / clock_divisor(clock_divs[1]),
        Boot::cfd_source_hz / clock_divisor(clock_divs[2]),
        Boot::cfd_source_hz / clock_divisor(clock_divs[3]),
        Boot::cfd_source_hz / clock_divisor(clock_divs[4]),
        Boot::cfd_source_hz / clock_divisor(clock_divs[5]),
        Boot::cfd_source_hz / clock_divisor(clock_divs[6]),
        Boot::cfd_source_hz / clock_divisor(clock_divs[7]),
        Boot::cfd_source_hz / clock_divisor(clock_divs[8]),
        Boot::cfd_source_hz / clock_divisor(clock_divs[9]),
        Boot::cfd_source_hz / clock_divisor(clock_divs[10]),
        Boot::cfd_source_hz / clock_divisor(clock_divs[11]),
    };
    static_assert(clock_div_count == 12, "brio DynamicClock: the fallback table names twelve prescalers");
#endif

    static inline uint32_t hz_ = Boot::hz;
    /// The state, one byte per fact, because the failure body may run as
    /// the NMI (ClockFailure::interrupt(true, true)), which no critical
    /// section keeps out: a read-modify-write in main context of a byte
    /// the body writes would lose the body's store landing inside it, so
    /// neither side read-modify-writes a byte the other writes, and main
    /// context stores over a byte the body writes only where a store the
    /// body makes meanwhile is no news. running_ and fell_ are main
    /// context's alone. failed_ is set by the body; main context clears it
    /// in follow_failure() alone, after the fall has been followed: a
    /// second entry of the body there records the same fallback the users
    /// were just told. idx_ is the body's
    /// record_fall() and main context's apply(), init() and
    /// record_running(): init(), init(hz) and commit() ask for the body
    /// AFTER their store of it and read the record again when it has run,
    /// and record_running() runs on a root that is dead.
    static inline uint8_t idx_ = 0;
    static inline uint8_t pending_ = no_rate;
    static inline volatile bool running_ = false;
    static inline volatile bool failed_ = false;
    static inline volatile bool fell_ = false;
};

} // namespace brio
