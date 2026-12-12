// test_vx03_watchdog - the reference bench suite for the two WATCHDOGS
// of the CH32V203 and the CH32V303: ch32vx03/watchdog.hpp over RM ch. 7
// (the independent one) and ch. 8 (the window one), both chapters every
// device class's.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// WHAT A WATCHDOG COSTS TO TEST. Starting either one is a one-way door:
// the independent watchdog cannot be stopped by anything but a reset,
// and the window one only by closing its clock gate or resetting the
// block. So `z` holds every letter that costs the board NOTHING - the
// registers, the key protection, the free-running counter, the window
// predicate, the early-wake-up flag and both time-out arithmetics, all
// measured with neither watchdog armed - and THE RESETS ARE TWO LETTERS
// BY NAME, w and v, which reboot the board once per leg and resume from
// a .noinit token - with p, by name as well; each ends on its own tally
// line, which the judge's "fail" marker waits for (a letter by name
// prints no ALL: line):
//     brio run <board> w --app test_vx03_watchdog --expect=fail --timeout 60
//     brio run <board> v --app test_vx03_watchdog --expect=fail --timeout 60
//     brio run <board> p --app test_vx03_watchdog --expect=fail --timeout 60
//     brio run <board> k --app test_vx03_watchdog --expect=fail --timeout 60
// Their legs are the ones only a reset can prove: the independent
// watchdog's time-out MEASURED against the tick and IWDGRSTF at the next
// boot, the window one's time-out and WWDGRSTF, a refresh BEFORE the
// window opening resetting the board on the spot, and the early wake-up
// interrupt running one tick before the reset it did not prevent.
//
// NOTHING IS WIRED AND NOTHING IS PRESSED. Both blocks are internal:
// the independent one counts the LSI, whose rate is a part fact with a
// spread of better than two to one (device::lsi_min_hz..lsi_max_hz), so
// what this suite MEASURES is that rate, by timing the watchdog against
// the core's own tick - and every nominal time-out is printed beside
// the measured one.
//
// What is exercised, letter by letter:
//   a  THE WINDOW WATCHDOG'S BLOCK, with nothing armed: what its clock
//      gate does and does not silence, the reset values, the
//      configuration read back, and the counter that does NOT run
//      while WDGA is clear - against 8.2.1's own sentence
//   b  ITS COUNTER ARMED and kept alive by hand: the tick rate at
//      all four prescalers timed against the STK, the window predicate
//      over the moving counter, the early-wake-up flag caught and
//      answered, and the block's reset line as the way back
//   c  THE INDEPENDENT WATCHDOG'S REGISTERS, with the watchdog NOT
//      started: they need their own oscillator running before a keyed
//      write arrives at all, the key protection, the update flags, and
//      running() false while the program still owns the LSI
//   d  THE ARITHMETIC of both blocks against what the part states: the
//      LSI's three corners, the twelve-bit reload, the seven-bit
//      counter and the four PCLK1 prescalers
//   w  (by name) THE INDEPENDENT WATCHDOG'S RESET: armed for a fifth of
//      a second, refreshed for a while, then left - the time-out
//      measured against the tick and IWDGRSTF read at the next boot
//   v  (by name) THE WINDOW WATCHDOG'S THREE RESETS: the time-out from
//      a refresh, a refresh BEFORE the window opens, and the early
//      wake-up interrupt taken one tick before the reset
//   k  (by name) A DEAD CLOCK SOURCE UNDER EACH WATCHDOG: the LSE's wait
//      with no clock on its pin under the armed independent watchdog,
//      then under a windowed window watchdog - the wait must return,
//      served or cut, and the reset come after it (two resets)
//   p  (by name) THE INDEPENDENT WATCHDOG AT EVERY PRESCALER, AND THE
//      TWO force_reset()s: seven resets, one per prescaler, each ~400 ms
//      at the typical LSI, the seven implied LSI rates judged against
//      one another; then Iwdg::force_reset() and Wwdg::force_reset(),
//      each timed by the tick's vector and named by its flag
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/reset.hpp"
#include "ch32vx03/rtc.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/usart.hpp"
#include "ch32vx03/watchdog.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using P = brio::Ch32vx03Platform<>;
using SysClock = brio::Clock<brio::ClockSource::pll, 144'000'000>;
constexpr SysClock clock;

// ---------------------------------------------------------------------------
// The token the two by-name letters live in: .noinit, so the crt
// neither loads nor zeroes it, and inline because the platform's own
// breadcrumb is a static inline member in the same section. Its magic
// word is not decoration - nothing promises SRAM across a reset.
// ---------------------------------------------------------------------------
inline constexpr uint16_t token_magic = 0x5A57;

struct Token {
    uint16_t magic;
    char letter;      ///< which by-name letter is running ('\0' = none)
    uint8_t leg;      ///< which reset we are waiting for
    uint16_t pass;    ///< the letter's tally so far
    uint16_t fail;
    /// What the legs measure: the last mark written before the reset.
    /// VOLATILE, and that is not decoration - the loop that writes them
    /// never exits, so a compiler free to sink the stores past its end
    /// would leave both at zero and the measurement would be a zero
    /// (measured, exactly that way).
    volatile uint32_t elapsed_ms;
    volatile uint32_t marks;        ///< how many marks the loop managed
    volatile uint32_t handler_calls;   ///< what the early-wake-up vector counted
    /// Letter w: the refreshes the armed watchdog survived before it
    /// was left to run out.
    volatile uint8_t refreshes;
    /// Letter p: the LSI each prescaler's time-out implies, leg by leg.
    volatile uint32_t lsi_hz[7];
    /// Letter p's two force_reset() legs, which never return to a loop
    /// that could write a mark: the tick's vector writes elapsed_ms
    /// from tick_start while tick_marks is set.
    volatile uint32_t tick_start;
    volatile uint8_t tick_marks;
    /// Letter k: what the LSE's wait did under the watchdog before the
    /// reset - returned, its answer, the stage, and for the window one the
    /// counter on entry, on return, and the program's own refresh after it.
    volatile uint8_t wait_done;
    volatile uint8_t wait_answer;
    volatile uint8_t stage_ok;
    volatile uint8_t t0;
    volatile uint8_t t_after;
    volatile uint8_t served;
    /// Letter k, leg 1: the kernel ticks (1 ms) the LSE's wait lasted.
    volatile uint32_t wait_ms;
};
[[gnu::section(".noinit")]] inline volatile Token token;

namespace {

using namespace brio;

using Serial = Uart<1, P>;
constexpr Serial serial;

TestBench<Serial> bench;

/// The reset flags as this boot found them, read and cleared once.
uint32_t boot_flags = 0;

/// What the window watchdog's vector counted (letter v's third leg).
volatile uint32_t ewi_calls = 0;

/// PCLK1 as the clock task computed it - the window watchdog's own
/// clock, and the one number its arithmetic needs.
constexpr uint32_t pclk1 = SysClock::pclk1_hz;
constexpr uint32_t ticks_per_us = SysClock::hz / 1'000'000u;

/// The ruler both blocks are weighed against: the core's cycle count
/// through the ticker (util/test_wait.hpp). Every span below runs with
/// interrupts enabled, so the tick's handler keeps it whole.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

void console_drain() {
    (void)brio::console_drain<Ruler, Serial>();   // a wedged console shows as missing lines
}

/// Poll the window watchdog's counter until `done`, for at most 200 ms:
/// the microseconds it took, or 200 ms when it never came.
template <typename F>
uint32_t poll_us(F done) {
    constexpr uint32_t budget_us = 200u * 1000u;
    const auto took = brio::cycles_until<Ruler>(done, budget_us);
    return took ? *took / ticks_per_us : budget_us;
}

/// The window watchdog back to the state a cold boot leaves, without
/// resetting the board: the block's own reset line, which 8.2.1 names
/// as the way to stop it.
void wwdg_off() {
    Wwdg::init();
    Wwdg::clear_flag();
    ewi_calls = 0;
    Pfic::disable(Irq::wwdg);
    Pfic::clear_pending(Irq::wwdg);
}

void print_flags(uint32_t f) {
    print(serial, "  reset flags:", (f & ResetFlag::power) != 0u ? " POR" : "",
          (f & ResetFlag::pin) != 0u ? " PIN" : "",
          (f & ResetFlag::software) != 0u ? " SFT" : "",
          (f & ResetFlag::independent_watchdog) != 0u ? " IWDG" : "",
          (f & ResetFlag::window_watchdog) != 0u ? " WWDG" : "",
          (f & ResetFlag::low_power) != 0u ? " LPWR" : "", crlf);
}

// ===========================================================================
// a - the window watchdog's block, with nothing armed
// ===========================================================================
void ta_wwdg_block() {
    // THE CLOCK GATE IS HALF A SILENCE on this family: with WWDGEN
    // clear the registers still READ (their reset values come back,
    // where another family's answer nothing) and a write is DROPPED.
    // What the gate really holds is the block's clock, which is what
    // 8.2.1 offers it for - a way to suspend a watchdog whose enable
    // bit is one-way.
    wwdg_off();
    Wwdg::bus_clock(false);
    const bool closed = !Wwdg::bus_clock();
    const uint16_t ctlr_closed = Wwdg::ctlr();
    const uint16_t cfgr_closed = Wwdg::cfgr();
    Wwdg::regs().CFGR = 0x006Au;
    const uint16_t written_closed = Wwdg::cfgr();
    Wwdg::bus_clock(true);
    const uint16_t after_open = Wwdg::cfgr();
    Wwdg::reset();
    const uint16_t ctlr_reset = Wwdg::ctlr();
    const uint16_t cfgr_reset = Wwdg::cfgr();
    print(serial, "  gate closed: CTLR=", hex(ctlr_closed), " CFGR=", hex(cfgr_closed),
          ", a write reads back ", hex(written_closed), "; gate open: ", hex(after_open),
          "; after the block's reset: CTLR=", hex(ctlr_reset), " CFGR=", hex(cfgr_reset),
          crlf);
    bench.verdict("with the clock gate CLOSED the registers still READ their reset value "
                  "0x007F and a write is dropped - the gate is on the block's clock, so "
                  "what answers is the read path alone",
                  closed && ctlr_closed == 0x7Fu && cfgr_closed == 0x7Fu &&
                      written_closed == 0x7Fu && after_open == 0x7Fu);
    bench.verdict("and the block's own reset line puts both back to 0x007F - the way to "
                  "disarm a watchdog whose WDGA is one-way (8.2.1)",
                  ctlr_reset == 0x7Fu && cfgr_reset == 0x7Fu);

    // The configuration, read back field by field.
    const bool wrote = Wwdg::configure({.prescaler = WwdgPrescaler::div4,
                                        .window = 0x5A,
                                        .early_wakeup = false});
    const bool fields = Wwdg::prescaler() == WwdgPrescaler::div4 && Wwdg::window() == 0x5Au &&
                        !Wwdg::early_wakeup_enabled() && !Wwdg::enabled();
    const bool refused = !Wwdg::configure({.window = 0x20});
    print(serial, "  CFGR written /4 window 0x5A: reads ", hex(Wwdg::cfgr()),
          ", WDGA still clear", crlf);
    bench.verdict("the prescaler, the window and the early-wake-up enable read back as "
                  "written, and a window at or below 0x3F is REFUSED - no counter value "
                  "is ever inside one",
                  wrote && fields && refused);

    // THE COUNTER DOES NOT FREE-RUN, against 8.2.1's own sentence and
    // exactly like the sister family's block: with WDGA clear it holds
    // what the last write put in it.
    wwdg_off();
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div1, .window = 0x7F});
    Wwdg::refresh(0x7F);
    const uint8_t first = Wwdg::counter();
    brio::spin_us<Ruler>(20000);
    const uint8_t later = Wwdg::counter();
    print(serial, "  with WDGA CLEAR: the counter read ", first, " then ", later,
          " twenty milliseconds later - ", 20000u / (4096u * 1000000u / pclk1),
          " ticks of its own clock", crlf);
    bench.verdict("the seven-bit counter does NOT count with the watchdog disarmed - the "
                  "chapter says it free-runs and this silicon holds it, as the sister "
                  "family's does",
                  first == 0x7Fu && later == 0x7Fu);
    wwdg_off();
}

// ===========================================================================
// b - the armed counter: its rate, its window, its early wake-up
// ===========================================================================

/// Time the armed counter's fall from 0x7F to `down_to`, refreshing it
/// the moment it arrives - so the watchdog never reaches 0x3F and the
/// board is never reset. Microseconds, zero if it fell too far.
uint32_t fall_us(WwdgPrescaler p, uint8_t down_to) {
    (void)Wwdg::configure({.prescaler = p, .window = 0x7F});
    Wwdg::refresh(0x7F);
    const uint32_t seen = poll_us([down_to] { return Wwdg::counter() <= down_to; });
    const bool safe = Wwdg::counter() > 0x40u;
    Wwdg::refresh(0x7F);
    return safe ? seen : 0u;
}

/// THE BOUND ON A TIMED FALL of `ticks` counts of the armed counter, in
/// microseconds, DERIVED: the block counts PCLK1 and the ruler HCLK, both
/// of this PLL, so no clock error enters; the refresh lands at any phase
/// of the 4096 x 2^WDGTB prescaler (nothing in chapter 8 says it restarts
/// it), so the fall is more than ticks - 1 and at most `ticks` whole ticks;
/// the poll that sees it adds one turn (a register read and a ruler read,
/// tens of cycles) and, if the kernel tick lands in it, that vector's
/// service - under a microsecond together at 144 MHz - and the figure is
/// truncated to whole microseconds: (ticks - 1) x tick to ticks x tick + 2.
bool fall_in_bound(uint32_t seen_us, uint32_t ticks, WwdgPrescaler p) {
    const uint32_t per_us = pclk1 / 1'000'000u;
    const uint32_t lo = (ticks - 1u) * wwdg_cycles_per_tick(p) / per_us;
    const uint32_t hi = ticks * wwdg_cycles_per_tick(p) / per_us + 2u;
    return seen_us >= lo && seen_us <= hi;
}

void tb_wwdg_armed() {
    wwdg_off();
    // ARMED, AND NOT ONE CONSOLE LINE WHILE IT IS. WDGA is one-way in
    // software, the block's whole time-out at its fastest prescaler is
    // under four milliseconds, and a line of this console at 115200 is
    // seven - so every measurement below is taken first and printed
    // afterwards, with the block's reset line disarming the watchdog in
    // between. (Printing between two measurements is how this letter
    // rebooted the board the first time.)
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div1, .window = 0x7F});
    Wwdg::start(0x7F);
    const bool armed = Wwdg::enabled();
    const uint8_t at_start = Wwdg::counter();
    brio::spin_us<Ruler>(500);
    const uint8_t after = Wwdg::counter();
    Wwdg::refresh(0x7F);

    // ITS RATE, at all four prescalers: 0x7F down to 0x50 is 47 ticks
    // of PCLK1 / 4096 / 2^WDGTB.
    constexpr WwdgPrescaler rates[] = {WwdgPrescaler::div1, WwdgPrescaler::div2,
                                       WwdgPrescaler::div4, WwdgPrescaler::div8};
    constexpr uint8_t rate_count = 4;
    uint32_t seen[rate_count] = {0, 0, 0, 0};
    uint32_t want[rate_count] = {0, 0, 0, 0};
    for (uint8_t i = 0; i < rate_count; ++i) {
        seen[i] = fall_us(rates[i], 0x50);
        want[i] = 47u * wwdg_cycles_per_tick(rates[i]) / (pclk1 / 1000000u);
    }

    // THE WINDOW PREDICATE over the moving counter. THE ORDER IS THE
    // POINT: the counter is refreshed while the window is still wide
    // open, and the window is narrowed AFTERWARDS - narrowing it first
    // and then refreshing is a refresh outside the window, which is
    // this watchdog's other way of resetting the board.
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x7F});
    Wwdg::refresh(0x7F);
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x60});
    const bool too_early = !Wwdg::in_window();
    (void)poll_us([] { return Wwdg::counter() <= 0x60u; });   // judged below through in_window()
    const bool inside = Wwdg::in_window();
    const uint8_t at_window = Wwdg::counter();
    Wwdg::refresh(0x7F);

    // THE EARLY WAKE-UP FLAG, caught and answered: EWIF is raised at
    // 0x40 whether or not its interrupt is enabled (8.3.3), and what
    // follows it is ONE TICK - at /8 that is nearly half a millisecond,
    // which a polling loop has no trouble with.
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x7F});
    Wwdg::clear_flag();
    Wwdg::refresh(0x7F);
    const uint32_t to_flag = poll_us([] { return Wwdg::flag(); });
    const bool raised = Wwdg::flag();
    Wwdg::refresh(0x7F);              // the answer, well inside its one tick
    Wwdg::clear_flag();
    const bool cleared = !Wwdg::flag();
    const uint32_t flag_want = 63u * wwdg_cycles_per_tick(WwdgPrescaler::div8) /
                               (pclk1 / 1000000u);

    // The way back, which is what let this letter arm it at all.
    Wwdg::reset();
    const bool disarmed = !Wwdg::enabled();
    brio::spin_us<Ruler>(20000);
    const bool still_here = !Wwdg::enabled();

    // Now the console.
    print(serial, "  WDGA set: the counter left ", at_start, " and was at ", after,
          " half a millisecond later", crlf);
    bench.verdict("the counter starts falling when the watchdog is armed, and that is the "
                  "only time it moves", armed && after < at_start);
    // THE BOUND: fall_in_bound(), 46 to 47 whole ticks and the poll.
    uint8_t rates_ok = 0;
    for (uint8_t i = 0; i < rate_count; ++i) {
        if (fall_in_bound(seen[i], 47u, rates[i])) {
            ++rates_ok;
        }
        print(serial, "  WDGTB /", 1u << static_cast<uint8_t>(rates[i]),
              ": 0x7F to 0x50 in ", seen[i], " us, ", want[i], " us from PCLK1 = ",
              pclk1 / 1000000u, " MHz", crlf);
    }
    bench.verdict("the counter's tick is the peripheral clock over 4096 and over WDGTB on the "
                  "core's own counter at all four prescalers: 46 to 47 ticks and the poll "
                  "(fall_in_bound())",
                  rates_ok == rate_count);
    print(serial, "  a window at 0x60: refused at 0x7F, allowed at ", at_window, crlf);
    bench.verdict("in_window() refuses while the counter is above the window and allows it "
                  "between the window and 0x3F", too_early && inside && at_window <= 0x60u);
    print(serial, "  EWIF with its interrupt DISABLED: raised ", to_flag,
          " us after the refresh (", flag_want, " us nominal), then cleared by writing zero",
          crlf);
    bench.verdict("the early-wake-up flag is raised when the counter reaches 0x40 whether "
                  "or not the interrupt is enabled, sixty-three ticks after a refresh, and "
                  "a zero clears it",
                  raised && cleared && fall_in_bound(to_flag, 63u, WwdgPrescaler::div8));
    bench.verdict("the block's reset line clears WDGA and the board is still here - the "
                  "only software way out of an armed window watchdog",
                  disarmed && still_here);
    wwdg_off();
}

// ===========================================================================
// c - the independent watchdog's registers, unarmed
// ===========================================================================
void tc_iwdg_registers() {
    // ITS REGISTERS NEED THEIR OSCILLATOR. The update the unlock key
    // opens is a crossing into the LSI's domain, so with the LSI
    // stopped nothing arrives and both update flags stand for ever -
    // which the chapter never says.
    Rcc::lsi_stop();
    const bool lsi_off = !Rcc::lsi_ready();
    const uint16_t reload_before = static_cast<uint16_t>(Iwdg::regs().RLDR & 0x0FFFu);
    (void)Iwdg::configure({.prescaler = IwdgPrescaler::div16, .reload = 0x0123});
    const uint16_t status_stopped = Iwdg::status();
    const bool never_settles = !Iwdg::wait_idle(iwdg_pvu | iwdg_rvu, 20000);
    const uint16_t reload_stopped = static_cast<uint16_t>(Iwdg::regs().RLDR & 0x0FFFu);
    print(serial, "  with the LSI stopped: RLDR was ", reload_before,
          ", a keyed write of 0x123 leaves ", reload_stopped, " and STATR=",
          hex(status_stopped), " standing", crlf);
    bench.verdict("with the LSI stopped a keyed write NEVER ARRIVES and PVU/RVU stand set - "
                  "the registers live in the oscillator's domain, and the chapter does not "
                  "say so",
                  lsi_off && never_settles && reload_stopped == reload_before);

    // With the oscillator running, the same write lands and the flags
    // go. This is what a program does when it wants the setting ready
    // before it commits - and what arm() does by starting the watchdog,
    // which forces the LSI on by itself. The LSI's start is the LSE's
    // business too: 0.2 ms with the LSE running, 3 to 5 ms with it stopped
    // (docs/ch32vx03/clock.md), and a letter that leaves the LSE stopped
    // (k) hands this one the slow case - lsi_start()'s own bound covers
    // both (ch32vx03/clock.hpp's lsi_start_turns).
    const bool lse_running = RtcDomain::lse_ready();
    const bool lsi_up = Rcc::lsi_start();
    const bool settled = Iwdg::wait_idle();
    (void)Iwdg::configure({.prescaler = IwdgPrescaler::div16, .reload = 0x0123});
    const bool settled_again = Iwdg::wait_idle();
    const auto reload_running = Iwdg::reload();
    const auto p = Iwdg::prescaler();
    print(serial, "  with the LSI running: RLDR reads ", reload_running ? *reload_running : 0xFFFFu,
          " and PSCR /", p ? iwdg_prescaler_divider(*p) : 0u, " (0xFFFF and /0: the update flag stood), STATR=",
          hex(Iwdg::status()), "; lsi_start() ", lsi_up ? "ready" : "TIMED OUT", ", the flags ",
          settled ? "cleared" : "STANDING", " and ", settled_again ? "cleared" : "STANDING", " (the LSE ",
          lse_running ? "running" : "stopped", ")", crlf);
    bench.verdict("with the oscillator running the same write arrives, both flags clear "
                  "within their bounded wait, and the prescaler and reload read back whole",
                  lsi_up && settled && settled_again && reload_running == 0x0123u &&
                      p == IwdgPrescaler::div16);

    // THE KEY IS THE ONLY WAY IN, AND THE UNLOCK STANDS UNTIL ANOTHER
    // KEY CLOSES IT: after configure() the window is still open, so a
    // naked store lands; the refresh key re-locks it (7.3.1's "a write
    // access to this register with a different value breaks the
    // sequence"), and the same store then changes nothing. Both halves
    // are measured with the oscillator running, so what refuses is the
    // LOCK and not the clock.
    Iwdg::regs().RLDR = 0x0456;
    (void)Iwdg::wait_idle();
    const auto while_open = Iwdg::reload();
    Iwdg::refresh();                       // the key that closes the window
    Iwdg::regs().RLDR = 0x0789;
    (void)Iwdg::wait_idle();
    const auto after_relock = Iwdg::reload();
    print(serial, "  with the window still open a naked write of 0x456 lands (RLDR reads ",
          while_open ? *while_open : 0xFFFFu, "); after a refresh, a naked write of 0x789 leaves ",
          after_relock ? *after_relock : 0xFFFFu,
          crlf);
    bench.verdict("the unlock key opens the two registers until ANOTHER key is written - a "
                  "refresh closes them again, and a store with no key before it then "
                  "changes nothing",
                  while_open == 0x0456u && after_relock == 0x0456u);

    // AND IT IS NOT RUNNING. There is no bit that says so; what says it
    // is the LSI, which the silicon forces on when the watchdog starts
    // (3.3.5.4) and which the PROGRAM is holding on here.
    const bool running = Iwdg::running();
    print(serial, "  the LSI: LSION ", Rcc::lsi_enabled() ? "set by this program" : "clear",
          ", LSIRDY ", Rcc::lsi_ready() ? "set" : "clear", " - the watchdog reads as ",
          running ? "RUNNING" : "not running", crlf);
    bench.verdict("writing the prescaler and the reload does NOT start the watchdog, and "
                  "running() says so: the oscillator is on because this program asked, not "
                  "because the watchdog forced it",
                  !running);

    // The board back as it was found: the reset values, the LSI off.
    (void)Iwdg::configure({.prescaler = IwdgPrescaler::div4, .reload = 0x0FFF});
    (void)Iwdg::wait_idle();
    Rcc::lsi_stop();
}

// ===========================================================================
// d - the arithmetic of both blocks
// ===========================================================================
void td_arithmetic() {
    // The independent watchdog's, at the part's three LSI corners: the
    // same setting is a different time-out at each, which is why the
    // helpers take the rate and no driver of this stratum pretends to
    // know it.
    constexpr IwdgPrescaler p = IwdgPrescaler::div32;
    constexpr uint16_t reload = 249;
    const uint32_t at_min = iwdg_timeout_ms(p, reload, device::lsi_min_hz);
    const uint32_t at_typ = iwdg_timeout_ms(p, reload, device::lsi_typ_hz);
    const uint32_t at_max = iwdg_timeout_ms(p, reload, device::lsi_max_hz);
    print(serial, "  /32 with a reload of 249: ", at_max, " ms at the LSI's fast corner (",
          device::lsi_max_hz / 1000u, " kHz), ", at_typ, " ms typical, ", at_min,
          " ms at the slow one (", device::lsi_min_hz / 1000u, " kHz)", crlf);
    bench.verdict("the independent watchdog's time-out is the LSI's to within the part's "
                  "own rated spread - better than two to one here, and the reason a "
                  "program refreshes against the FAST corner",
                  at_max < at_typ && at_typ < at_min && at_min > at_max * 2u);

    // The reload that reaches a time asked for, never early.
    const uint16_t need = iwdg_reload_for(p, 200'000u, device::lsi_max_hz);
    const uint32_t reached = iwdg_timeout_us(p, need, device::lsi_max_hz);
    const uint16_t too_long = iwdg_reload_for(IwdgPrescaler::div4, 60'000'000u,
                                              device::lsi_typ_hz);
    print(serial, "  200 ms at the fast corner wants a reload of ", need, " (", reached,
          " us), and a minute at /4 is refused: ", hex(too_long), crlf);
    bench.verdict("a reload is the SMALLEST whose time-out reaches what was asked, and a "
                  "request past the twelve-bit field is refused rather than truncated",
                  reached >= 200'000u && need <= 0x0FFFu && too_long == 0xFFFFu);

    // The window watchdog's, against the clock task's own PCLK1.
    const uint32_t full = wwdg_timeout_us(pclk1, WwdgPrescaler::div8, 0x7F);
    const uint32_t wait_for_window = wwdg_window_wait_us(pclk1, WwdgPrescaler::div8, 0x7F,
                                                         0x60);
    print(serial, "  the window watchdog at /8 from 0x7F: ", full,
          " us to the reset, and ", wait_for_window, " us before a window at 0x60 opens",
          crlf);
    bench.verdict("its time-out is (T[5:0] + 1) ticks of PCLK1 / 4096 / 2^WDGTB and the "
                  "window is the wait before a refresh is legal - both computed from the "
                  "clock task's own PCLK1",
                  full == 64u * wwdg_cycles_per_tick(WwdgPrescaler::div8) * 1000u /
                              (pclk1 / 1000u) &&
                      wait_for_window == 31u * wwdg_cycles_per_tick(WwdgPrescaler::div8) *
                                             1000u / (pclk1 / 1000u));
}

// ===========================================================================
// w - the independent watchdog's reset, by name
// ===========================================================================
/// Bank a leg of `letter`: what the next boot resumes it with.
void bank_leg(char letter, uint8_t leg) {
    token.magic = token_magic;
    token.letter = letter;
    token.leg = leg;
    token.elapsed_ms = 0;
    token.marks = 0;
    token.handler_calls = 0;
    token.refreshes = 0;
}

/// Declare the leg's reset (TestBench::deliberate_leg()) and drain the
/// console - a byte still in the transmit register is a byte lost - as
/// the last act before the reset is triggered, so that nothing the leg
/// does before it is covered by the declaration and a hang there is
/// reported as one. The next boot resumes the leg only after this
/// declaration (TestBench::resumes()); a flash ends it
/// (cmake/end_legs.tcl).
void declare() {
    bench.deliberate_leg("the leg's reset");
    console_drain();
}

/// Bank a leg of `letter` and declare its reset, right before the
/// trigger.
void mark_leg(char letter, uint8_t leg) {
    bank_leg(letter, leg);
    declare();
}

void judge(const char* what, bool ok) {
    bench.verdict(what, ok);
    if (ok) {
        token.pass = static_cast<uint16_t>(token.pass + 1u);
    } else {
        token.fail = static_cast<uint16_t>(token.fail + 1u);
    }
}

/// Spin until the watchdog resets the board, writing how long it has
/// been into the token as it goes: what survives in there is the
/// TIME-OUT, measured against the kernel's own tick.
[[noreturn]] void spin_until_reset() {
    const uint32_t start = Ticker::ticks();
    for (;;) {
        token.elapsed_ms = Ticker::ticks() - start;
        token.marks = token.marks + 1u;
    }
}

// ===========================================================================
// p - the independent watchdog at every prescaler, and both force_reset()s
// ===========================================================================

/// The seven prescalers, the one letter w measures FIRST: its leg is the
/// reference every other leg's LSI is compared with.
constexpr IwdgPrescaler p_order[7] = {IwdgPrescaler::div32, IwdgPrescaler::div4,
                                      IwdgPrescaler::div8,  IwdgPrescaler::div16,
                                      IwdgPrescaler::div64, IwdgPrescaler::div128,
                                      IwdgPrescaler::div256};
/// Each leg's setting: the smallest reload reaching 400 ms at the LSI's
/// typical rate - long enough that the tick's millisecond and one
/// prescaled tick are small against it, and inside the twelve-bit field
/// at every prescaler (4096 x 4 / 39 kHz = 420 ms).
constexpr uint32_t p_target_us = 400'000u;
uint16_t p_reload(uint8_t leg) {
    return iwdg_reload_for(p_order[leg], p_target_us, device::lsi_typ_hz);
}

/// Start leg `leg` (0..6): armed, the update let across into the LSI's
/// domain so the refresh that starts the measured span loads THIS reload
/// and not the reset one, then left.
[[noreturn]] void tp_start_leg(uint8_t leg) {
    Reset::clear_flags();
    (void)Iwdg::arm({.prescaler = p_order[leg], .reload = p_reload(leg)});
    (void)Iwdg::wait_idle();
    mark_leg('p', static_cast<uint8_t>(leg + 1u));
    Iwdg::refresh();
    spin_until_reset();
}

void tp_iwdg_prescalers() {
    token.pass = 0;
    token.fail = 0;
    print(serial, "  seven legs, one per prescaler, each armed for ~400 ms and left; then "
                  "the two force_reset()s", crlf);
    tp_start_leg(0);
}

/// The quantization window of a leg's implied LSI against the reference
/// leg's, in parts per million: each leg's span is the tick's
/// millisecond (the last mark is written at most one tick before the
/// reset) plus one prescaled LSI tick (the refresh reloads the counter,
/// and nothing in chapter 7 says it restarts the prescaler, so the first
/// tick may be short by up to one), both over the leg's own span; the
/// reference leg carries the same two terms. PRINTED beside each leg's
/// offset, not judged: the LSI's own wander over the seconds between the
/// legs has no figure in the data sheets, only the part's rated range
/// (device::lsi_min_hz..lsi_max_hz), which is what the verdict judges.
uint32_t p_window_ppm(uint8_t leg, uint32_t lsi_hz, uint32_t ms, uint32_t ref_ms) {
    const uint64_t tick_i_us = 1'000'000ULL * iwdg_prescaler_divider(p_order[leg]) / lsi_hz;
    const uint64_t tick_r_us = 1'000'000ULL * iwdg_prescaler_divider(p_order[0]) / lsi_hz;
    const uint64_t a = (1000ULL + tick_i_us) * 1'000'000ULL / (ms * 1000ULL);
    const uint64_t b = (1000ULL + tick_r_us) * 1'000'000ULL / (ref_ms * 1000ULL);
    return static_cast<uint32_t>(a + b);
}

void tp_resume() {
    const uint32_t ms = token.elapsed_ms;
    const uint8_t leg = token.leg;
    if (leg >= 1u && leg <= 7u) {
        const uint8_t i = static_cast<uint8_t>(leg - 1u);
        const uint16_t reload = p_reload(i);
        const uint32_t div = iwdg_prescaler_divider(p_order[i]);
        const uint32_t hz = ms == 0u ? 0u
                                     : static_cast<uint32_t>((reload + 1ULL) * div * 1000ULL / ms);
        token.lsi_hz[i] = hz;
        print(serial, crlf, "-> leg ", leg, ": /", div, " reload ", reload, ", back after ", ms,
              " ms - an LSI of ", hz, " Hz", crlf);
        print_flags(boot_flags);
        judge("the independent watchdog reset the board at this prescaler, IWDGRSTF alone",
              (boot_flags & ResetFlag::independent_watchdog) != 0u &&
                  (boot_flags & (ResetFlag::window_watchdog | ResetFlag::software)) == 0u);
        if (leg < 7u) {
            tp_start_leg(leg);
        }
        // Every leg back: each implied LSI against the reference leg's,
        // printed, and each against the part's rated range, judged.
        uint8_t in_range = 0;
        const uint32_t ref = token.lsi_hz[0];
        const uint32_t ref_ms = static_cast<uint32_t>(
            (p_reload(0) + 1ULL) * iwdg_prescaler_divider(p_order[0]) * 1000ULL /
            (ref == 0u ? 1u : ref));
        for (uint8_t k = 0; k < 7u; ++k) {
            const uint32_t got = token.lsi_hz[k];
            const uint32_t k_ms = static_cast<uint32_t>(
                (p_reload(k) + 1ULL) * iwdg_prescaler_divider(p_order[k]) * 1000ULL /
                (got == 0u ? 1u : got));
            const uint32_t window = p_window_ppm(k, ref == 0u ? 1u : ref, k_ms == 0u ? 1u : k_ms,
                                                 ref_ms == 0u ? 1u : ref_ms);
            const int64_t off_ppm = ref == 0u ? 1'000'000LL
                                              : (static_cast<int64_t>(got) - ref) * 1'000'000LL /
                                                    static_cast<int64_t>(ref);
            const bool ok = got >= device::lsi_min_hz && got <= device::lsi_max_hz;
            in_range = static_cast<uint8_t>(in_range + (ok ? 1u : 0u));
            print(serial, "  /", iwdg_prescaler_divider(p_order[k]), ": ", got, " Hz, ",
                  static_cast<int32_t>(off_ppm), " ppm from /32's (quantization ", window,
                  " ppm, the LSI's wander between legs beside it)", crlf);
        }
        judge("every prescaler divides by 4 << code: the LSI each of the seven implies lies in "
              "the part's rated range (device::lsi_min_hz to lsi_max_hz) - their agreement "
              "printed above",
              in_range == 7u);
        print(serial, "  leg 8: Iwdg::force_reset(), the tick's vector timing it", crlf);
        Reset::clear_flags();
        mark_leg('p', 8);
        token.tick_start = Ticker::ticks();
        token.tick_marks = 1;
        Iwdg::force_reset();
    }
    if (leg == 8u) {
        print(serial, crlf, "-> leg 8: back from Iwdg::force_reset() after ", ms, " ms", crlf);
        print_flags(boot_flags);
        judge("Iwdg::force_reset() resets the board through the independent watchdog",
              (boot_flags & ResetFlag::independent_watchdog) != 0u &&
                  (boot_flags & (ResetFlag::window_watchdog | ResetFlag::software)) == 0u);
        // THE BOUND: the LSI's start (CH32V203 DS table 4-14, CH32V303 DS
        // table 4-15: 230 us typical with the LSE running, 5 ms with it
        // off, no maximum stated - taken twice over), the crossing of the two writes (five prescaled periods,
        // the manual's own worst case, at /4 and the slow corner: 800
        // us), one prescaled tick at /4 (160 us at 25 kHz) and the tick's
        // millisecond: 12 ms; the setting it replaces - the reset one -
        // is 273 ms even at the fast corner, so the two cannot be
        // confused.
        judge("and at once: within 12 ms (the LSI's start, the crossing, one /4 tick and the "
              "tick's millisecond), not the reset setting's 273 ms or more",
              ms <= 12u);
        print(serial, "  leg 9: Wwdg::force_reset()", crlf);
        Reset::clear_flags();
        wwdg_off();
        mark_leg('p', 9);
        token.tick_start = Ticker::ticks();
        token.tick_marks = 1;
        Wwdg::force_reset();
    }
    if (leg == 9u) {
        print(serial, crlf, "-> leg 9: back from Wwdg::force_reset() after ", ms, " ms", crlf);
        print_flags(boot_flags);
        judge("Wwdg::force_reset() resets the board through the window watchdog",
              (boot_flags & ResetFlag::window_watchdog) != 0u &&
                  (boot_flags & (ResetFlag::independent_watchdog | ResetFlag::software)) == 0u);
        // T6 clear in the same store as WDGA is the reset condition
        // itself (8.2.1): nothing to count down, so the span is the
        // tick's millisecond at most.
        judge("and at once: within the tick's millisecond - WDGA with T6 clear is the reset "
              "condition itself", ms <= 1u);
        bench.end_letter();
    }
}

// ===========================================================================
// k - a dead clock source waited for under a running watchdog, by name
// ===========================================================================
//
// THE STAGE: the LSE in bypass with no clock on OSC32_IN - the board's
// crystal sits there and drives no digital clock, so LSERDY never rises -
// and RtcDomain::lse_wait_ready() at its default bound, 40 000 000 polls:
// over a second at 144 MHz even at four cycles a poll. Leg 1: the
// independent watchdog at /32, reload 249 - 133 to 320 ms over the part's
// LSI (device::lsi_max_hz, lsi_min_hz) - armed before the wait. Leg 2: the
// window watchdog at /8 with W = 0x50, started at 0x7F: a tick is 4096 x 8
// PCLK1 cycles, 455 us at 72 MHz, 64 of them to the reset, 29 ms. Without
// ch32vx03/watchdog_wait.hpp the watchdog resets the board inside the wait,
// every run. With it: the independent one is refreshed at every poll, the
// wait answers false and the watchdog - which only a reset stops - resets
// the board after it, the leg's declared reset; the window one is not
// refreshed, the wait ends once the counter has fallen half the way to 0x40
// (0x5F from 0x7F), and the program then refreshes inside its window before
// leaving it to bite. The token carries what the wait did across the reset.
//     brio run <board> k --app test_vx03_watchdog --expect=fail --timeout 60
// Each leg puts the LSE back (off, bypass off) at the next boot.

/// The LSE taken out of whatever ran it and put in bypass with nothing on
/// the pin. False when the backup domain would not let it (the stage).
bool lse_bypassed_dead() {
    if (!RtcDomain::unlock(true)) {
        return false;
    }
    RtcDomain::lse_enable(false);
    const bool fell = brio::wait_until<Ruler>([] { return !RtcDomain::lse_ready(); }, 10'000);
    const bool bypass = fell && RtcDomain::lse_bypass(true);
    RtcDomain::lse_enable(true);
    return bypass;
}

void lse_restore() {
    (void)RtcDomain::unlock(true);
    RtcDomain::lse_enable(false);
    (void)brio::wait_until<Ruler>([] { return !RtcDomain::lse_ready(); }, 10'000);
    (void)RtcDomain::lse_bypass(false);
}

void tk_sources() {
    token.pass = 0;
    token.fail = 0;
    print(serial, "  leg 1: the independent watchdog at /32, reload 249 (133..320 ms), then "
                  "the LSE's wait with no clock on OSC32_IN", crlf);
    Reset::clear_flags();
    mark_leg('k', 1);
    token.wait_done = 0;
    token.wait_answer = 0;
    const bool dead = lse_bypassed_dead();
    const bool armed = Iwdg::arm({.prescaler = IwdgPrescaler::div32, .reload = 249});
    token.stage_ok = dead && armed ? 1u : 0u;
    token.wait_ms = 0;
    const uint32_t t0 = Ticker::ticks();
    const bool ready = RtcDomain::lse_wait_ready();
    token.wait_ms = Ticker::ticks() - t0;
    token.wait_answer = ready ? 1u : 0u;
    token.wait_done = 1u;
    for (;;) {
        // nothing refreshes it from here: its reset is the leg's
    }
}

[[noreturn]] void tk_leg2() {
    print(serial, "  leg 2: the window watchdog at /8, W = 0x50, from 0x7F (29 ms), then the "
                  "LSE's wait with no clock on OSC32_IN", crlf);
    Reset::clear_flags();
    mark_leg('k', 2);
    token.wait_done = 0;
    token.wait_answer = 0;
    token.served = 0;
    const bool dead = lse_bypassed_dead();
    wwdg_off();
    const bool configured = Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x50});
    Wwdg::start(0x7F);
    token.stage_ok = dead && configured ? 1u : 0u;
    token.t0 = Wwdg::counter();
    const bool ready = RtcDomain::lse_wait_ready();
    token.t_after = Wwdg::counter();
    token.wait_answer = ready ? 1u : 0u;
    token.wait_done = 1u;
    // The program's own refresh, inside its window: the counter at or
    // below 0x50.
    if (brio::wait_until<Ruler>([] { return Wwdg::counter() <= 0x50u; }, 50'000)) {
        Wwdg::refresh(0x7F);
        token.served = Wwdg::counter() > 0x70u ? 1u : 0u;
    }
    for (;;) {
        // nothing refreshes it from here: its reset is the leg's
    }
}

void tk_resume() {
    print(serial, crlf, "-> back from letter k's leg ", token.leg, crlf);
    print_flags(boot_flags);
    lse_restore();
    judge("the stage: the watchdog armed and the LSE put in bypass", token.stage_ok != 0u);
    if (token.leg == 1u) {
        print(serial, "  the wait ", token.wait_done != 0u ? "returned" : "DID NOT RETURN",
              ", answering ", token.wait_answer != 0u ? "ready" : "not ready", ", after ",
              token.wait_ms, " ms", crlf);
        // The wait outlasted the watchdog's longest period, 320 ms (/32,
        // reload 249, at the part's slowest LSI), so it was served: the polls
        // alone are over a second at their fewest cycles, and the tick is the
        // core's (1 ms, no error to speak of against the LSI's).
        judge("THE LSE'S WAIT RETURNED UNDER A RUNNING INDEPENDENT WATCHDOG: served through "
              "a wait longer than its longest period (over 320 ms), the reset came after",
              token.wait_done != 0u && token.wait_ms > 320u &&
                  (boot_flags & ResetFlag::independent_watchdog) != 0u);
        judge("and the wait answered not ready: the fallback is the caller's",
              token.wait_done != 0u && token.wait_answer == 0u);
        tk_leg2();
    }
    // Leg 2. The mark the wait ends at is computed from the counter it
    // read on entry - token.t0 or the tick after it (a tick is 32768 PCLK1
    // cycles, the two reads cycles apart) - and the return is seen at the
    // mark or one tick under it (a poll is tens of cycles).
    const auto mark_of = [](uint8_t t) { return static_cast<uint8_t>(0x40u + (t - 0x40u) / 2u); };
    const uint8_t hi = mark_of(token.t0);
    const uint8_t lo = static_cast<uint8_t>(mark_of(static_cast<uint8_t>(token.t0 - 1u)) - 1u);
    print(serial, "  the wait ", token.wait_done != 0u ? "returned" : "DID NOT RETURN",
          " at T = ", hex(token.t_after), " (entered at ", hex(token.t0), ", the mark ", hex(hi),
          "), the program's refresh ", token.served != 0u ? "made" : "NOT made", crlf);
    judge("THE LSE'S WAIT RETURNED UNDER A WINDOWED WINDOW WATCHDOG, refreshing nothing: it "
          "ended at half the counter's way to 0x40",
          token.wait_done != 0u && token.wait_answer == 0u && token.t_after <= hi &&
              token.t_after >= lo);
    judge("and the program served its own window after it; the reset came when it stopped",
          token.served != 0u && (boot_flags & ResetFlag::window_watchdog) != 0u);
    bench.end_letter();
}

void tw_iwdg_reset() {
    token.pass = 0;
    token.fail = 0;
    print(serial, "  leg 1: the independent watchdog armed for a fifth of a second, "
                  "refreshed ten times, then left", crlf);
    Reset::clear_flags();
    // The token first, so a reset during the refreshes comes back to the
    // resume with the count it reached.
    bank_leg('w', 1);
    (void)Iwdg::arm({.prescaler = IwdgPrescaler::div32, .reload = 249});
    // Ten refreshes at a tenth of the nominal time-out, to prove the
    // refresh is what keeps the board alive; each one survived is
    // counted in the token.
    for (uint8_t i = 0; i < 10u; ++i) {
        brio::spin_us<Ruler>(20000);
        Iwdg::refresh();
        token.refreshes = static_cast<uint8_t>(token.refreshes + 1u);
    }
    print(serial, "  it survived ten refreshes; now nothing refreshes it", crlf);
    // THE LAST REFRESH GOES AFTER THE CONSOLE IS DRAINED: a line at
    // 115200 is seven milliseconds, and what is being measured is the
    // span from a refresh to the reset.
    declare();
    Iwdg::refresh();
    spin_until_reset();
}

void tw_resume() {
    const uint32_t ms = token.elapsed_ms;
    print(serial, crlf, "-> back from the independent watchdog's reset after ", ms,
          " ms (", token.marks, " marks, ", token.refreshes, " refreshes survived)", crlf);
    print_flags(boot_flags);
    judge("the independent watchdog reset the board, and IWDGRSTF says so at the next boot",
          (boot_flags & ResetFlag::independent_watchdog) != 0u);
    judge("and no other source claims it - not the window watchdog, not a software reset",
          (boot_flags & (ResetFlag::window_watchdog | ResetFlag::software)) == 0u);
    const uint32_t fast = iwdg_timeout_ms(IwdgPrescaler::div32, 249, device::lsi_max_hz);
    const uint32_t slow = iwdg_timeout_ms(IwdgPrescaler::div32, 249, device::lsi_min_hz);
    print(serial, "  the part's rated corners for that setting: ", fast, " to ", slow,
          " ms; the LSI it implies is ", 250u * 32u * 1000u / (ms == 0u ? 1u : ms),
          " Hz", crlf);
    judge("the measured time-out falls inside the part's own rated LSI spread - which is "
          "what the arithmetic promises and all it promises",
          ms >= fast && ms <= slow);
    judge("the board ran for ten refreshes before that, so a refreshed watchdog does not "
          "reset anything", token.refreshes == 10u);
    bench.end_letter();
}

// ===========================================================================
// v - the window watchdog's three resets, by name
// ===========================================================================

/// THE WINDOW OF A MEASURED WINDOW-WATCHDOG TIME-OUT, in whole ticks of
/// the kernel, DERIVED: the block counts PCLK1 and the tick counts HCLK,
/// both of this PLL, so no clock error enters. The time-out is figure
/// 8-2's (wwdg_timeout_us(): 64 ticks of the block's own from a refresh
/// with 0x7F), less up to one of those ticks (455 us at /8 of 72 MHz),
/// since nothing in chapter 8 says a refresh restarts the prescaler. The
/// measurement is a difference of two tick counts, which reads a span of
/// T ms as floor(T) or ceil(T) (the loop's last mark is a few cycles
/// before the reset). So: floor((time-out - one block tick) / 1 ms) to
/// ceil(time-out / 1 ms) - 28 to 30 ms at /8.
struct WwdgWindow {
    uint32_t lo_ms;
    uint32_t hi_ms;
};
constexpr WwdgWindow wwdg_window_ms(WwdgPrescaler p, uint8_t counter) {
    const uint32_t timeout_us = wwdg_timeout_us(pclk1, p, counter);
    const uint32_t tick_us = static_cast<uint32_t>(
        (static_cast<uint64_t>(wwdg_cycles_per_tick(p)) * 1'000'000ULL + pclk1 - 1u) / pclk1);
    return {(timeout_us - tick_us) / 1000u, (timeout_us + 999u) / 1000u};
}

void tv_wwdg_reset() {
    token.pass = 0;
    token.fail = 0;
    print(serial, "  leg 1: the window watchdog armed at /8 with no window, refreshed "
                  "ten times, then left", crlf);
    Reset::clear_flags();
    wwdg_off();
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x7F});
    Wwdg::start(0x7F);
    for (uint8_t i = 0; i < 10u; ++i) {
        brio::spin_us<Ruler>(10000);
        Wwdg::refresh(0x7F);
    }
    print(serial, "  it survived ten refreshes; now nothing refreshes it", crlf);
    mark_leg('v', 1);
    Wwdg::refresh(0x7F);        // the mark and the refresh, in that order
    spin_until_reset();
}

void tv_resume() {
    const uint32_t ms = token.elapsed_ms;
    switch (token.leg) {
        case 1: {
            print(serial, crlf, "-> back from the window watchdog's time-out after ", ms,
                  " ms", crlf);
            print_flags(boot_flags);
            judge("the window watchdog reset the board and WWDGRSTF says so at the next boot",
                  (boot_flags & ResetFlag::window_watchdog) != 0u);
            judge("and the independent one had nothing to do with it",
                  (boot_flags & ResetFlag::independent_watchdog) == 0u);
            const uint32_t want = wwdg_timeout_us(pclk1, WwdgPrescaler::div8, 0x7F) / 1000u;
            print(serial, "  its own arithmetic says ", want, " ms from the last refresh",
                  crlf);
            constexpr WwdgWindow win = wwdg_window_ms(WwdgPrescaler::div8, 0x7F);
            judge("the measured time-out is the one PCLK1 and WDGTB compute, within the "
                  "prescaler's first tick and the tick count's millisecond (wwdg_window_ms())",
                  ms >= win.lo_ms && ms <= win.hi_ms);
            print(serial, "  leg 2: a refresh BEFORE the window opens - the other way to "
                          "fail this watchdog", crlf);
            Reset::clear_flags();
            wwdg_off();
            (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x50});
            Wwdg::start(0x7F);
            mark_leg('v', 2);
            // The counter is at 0x7F and the window opens at 0x50: this
            // refresh is early, and an early refresh IS the reset.
            Wwdg::refresh(0x7F);
            spin_until_reset();
        }
        case 2: {
            print(serial, crlf, "-> back from the early refresh after ", ms, " ms", crlf);
            print_flags(boot_flags);
            judge("a refresh outside the window resets the board at once - the window's "
                  "whole point, and the half a plain watchdog has not got",
                  (boot_flags & ResetFlag::window_watchdog) != 0u);
            // The early refresh IS the reset (8.2), microseconds after the
            // mark, and a span of microseconds reads as 0 or 1 whole tick.
            judge("and it did so IMMEDIATELY, within one tick, not after the counter's "
                  "own fall",
                  ms <= 1u);
            print(serial, "  leg 3: the early wake-up interrupt, one tick before the reset "
                          "it does not prevent", crlf);
            Reset::clear_flags();
            wwdg_off();
            (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8,
                                   .window = 0x7F,
                                   .early_wakeup = true});
            Pfic::enable(Irq::wwdg);
            Wwdg::start(0x7F);
            mark_leg('v', 3);
            Wwdg::refresh(0x7F);
            spin_until_reset();
        }
        case 3: {
            print(serial, crlf, "-> back from the early wake-up after ", ms,
                  " ms, the handler having run ", token.handler_calls,
                  " time(s) before the reset", crlf);
            print_flags(boot_flags);
            judge("the early-wake-up interrupt ran before the reset - its vector is this "
                  "block's own, and its body cleared the flag",
                  token.handler_calls >= 1u);
            judge("and the reset came anyway, the handler not having refreshed",
                  (boot_flags & ResetFlag::window_watchdog) != 0u);
            constexpr WwdgWindow win = wwdg_window_ms(WwdgPrescaler::div8, 0x7F);
            judge("at the same time-out as the first leg, within the same derived window, the "
                  "interrupt costing nothing",
                  ms >= win.lo_ms && ms <= win.hi_ms);
            bench.end_letter();
            break;
        }
        default:
            print(serial, "  unknown leg ", token.leg, crlf);
            break;
    }
}

void banner() {
    print(serial, crlf, "test_vx03_watchdog on ", device::part_name,
          " - the two watchdogs (RM ch. 7 and 8)", crlf,
          "  z costs the board nothing: neither watchdog is armed in it", crlf,
          "  w and v REBOOT the board once per leg - run them by name", crlf, crlf);
    bench.menu();
    print(serial, crlf);
}

}  // namespace

BRIO_CH32_LEAF_VECTOR(systick_handler) {
    brio::Ticker::tick();
    if (token.tick_marks != 0u) {
        token.elapsed_ms = brio::Ticker::ticks() - token.tick_start;
    }
}

BRIO_CH32_LEAF_VECTOR(usart1_handler) { (void)Serial::isr(); }

/// The window watchdog's one vector: the early wake-up, one counter
/// tick before the reset. This body does NOT refresh - the leg that
/// arms it is about the interrupt arriving, not about surviving.
BRIO_CH32_LEAF_VECTOR(wwdg_handler) {
    if (brio::Wwdg::isr()) {
        ewi_calls = ewi_calls + 1u;
        // The counter in .bss is this boot's; the one in the token is
        // what crosses the reset that follows.
        token.handler_calls = token.handler_calls + 1u;
    }
}

int main() {
    // Letter p's tick marks belong to the boot that set them: cleared
    // before the tick starts, so the vector cannot overwrite the span
    // the last boot left in the token.
    token.tick_marks = 0;
    const bool clock_ok = SysClock::init();
    boot_flags = brio::Reset::take_flags();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the window watchdog's block: the gate, the reset values, the "
                      "counter that does not run", ta_wwdg_block);
    bench.letter('b', "the armed counter: its rate, its window, its early wake-up",
                 tb_wwdg_armed);
    bench.letter('c', "the independent watchdog's registers, with nothing armed",
                 tc_iwdg_registers);
    bench.letter('d', "the arithmetic of both blocks against the part's own numbers",
                 td_arithmetic);
    bench.letter('w', "THE INDEPENDENT WATCHDOG'S RESET (reboots the board)", tw_iwdg_reset,
                 false);
    bench.letter('v', "THE WINDOW WATCHDOG'S THREE RESETS (reboots the board)", tv_wwdg_reset,
                 false);
    bench.letter('k', "A DEAD LSE WAITED FOR UNDER EACH WATCHDOG (reboots the board twice)",
                 tk_sources, false);
    bench.letter('p', "THE INDEPENDENT WATCHDOG AT EVERY PRESCALER, AND BOTH force_reset()s "
                      "(reboots the board nine times)", tp_iwdg_prescalers, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL144" : "FAILED",
                    " tick=", tick_ok ? "STK" : "FAILED", brio::crlf);
        print_flags(boot_flags);
        // A leg resumes only after the reset it declared: a token found
        // after a hang and a reflash that kept the RAM is dropped, and the
        // first letter run reports the hang.
        if (token.magic == token_magic && token.letter != '\0' &&
            !bench.resumes(token.letter)) {
            token.letter = '\0';
        }
        if (token.magic == token_magic && token.letter != '\0') {
            const char letter = token.letter;
            token.letter = '\0';
            bench.resume_letter(letter, token.pass, token.fail);
            if (letter == 'w') {
                tw_resume();
            } else if (letter == 'k') {
                tk_resume();
            } else if (letter == 'p') {
                tp_resume();
            } else {
                tv_resume();
            }
        } else {
            banner();
        }
        bench.prompt();
    }

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        brio::print(serial, "  stack: ", brio::stack_untouched(), " B never touched",
                    brio::crlf);
        bench.prompt();
    }
}
