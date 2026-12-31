// test_vx03_watchdog - what the CH32V203 and the CH32V303 do around their two
// watchdogs: a dead crystal waited for under each while it runs
// (ch32vx03/watchdog_wait.hpp inside RtcDomain::lse_wait_ready()), and what
// the window watchdog's registers answer with its clock gate closed, which
// that header reads. The two watchdogs themselves are ST's blocks and are
// judged by the suites of their versions (test_st_iwdg_v1, test_st_wwdg_v1).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// NOTHING TO WIRE.
//
//   a  THE WINDOW WATCHDOG'S CLOCK GATE CLOSED: CTLR and CFGR read their
//      reset values, and a write is dropped
//   k  (by name) A DEAD CLOCK SOURCE UNDER EACH WATCHDOG: the LSE's wait
//      with no clock on its pin under the armed independent watchdog,
//      then under a windowed window watchdog - the wait must return,
//      served or cut, and the reset come after it (two resets)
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
// The token letter k lives in: .noinit, so the crt neither loads nor zeroes
// it, and inline because the platform's own breadcrumb is a static inline
// member in the same section. Its magic word is not decoration - nothing
// promises SRAM across a reset.
// ---------------------------------------------------------------------------
inline constexpr uint16_t token_magic = 0x5A57;

struct Token {
    uint16_t magic;
    char letter;      ///< which by-name letter is running ('\0' = none)
    uint8_t leg;      ///< which reset we are waiting for
    uint16_t pass;    ///< the letter's tally so far
    uint16_t fail;
    /// What the LSE's wait did under the watchdog before the reset -
    /// returned, its answer, the stage, and for the window one the counter
    /// on entry, on return, and the program's own refresh after it.
    /// VOLATILE: the loop that follows never exits, and a compiler may sink
    /// a plain store past its end.
    volatile uint8_t wait_done;
    volatile uint8_t wait_answer;
    volatile uint8_t stage_ok;
    volatile uint8_t t0;
    volatile uint8_t t_after;
    volatile uint8_t served;
    /// Leg 1: the kernel ticks (1 ms) the LSE's wait lasted.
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

/// The core's cycle count through the ticker (util/test_wait.hpp).
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

void console_drain() {
    (void)brio::console_drain<Ruler, Serial>();   // a wedged console shows as missing lines
}

/// The window watchdog back to the state a cold boot leaves, its gate open,
/// without resetting the board: the block's own reset line, which 8.2.1
/// names as the way to stop it.
void wwdg_off() {
    Wwdg::bus_clock(true);
    Wwdg::reset_block();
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
// a - the window watchdog's registers behind a closed clock gate
// ===========================================================================
void ta_closed_gate() {
    wwdg_off();
    Wwdg::bus_clock(false);
    const bool closed = !Wwdg::bus_clock();
    const uint32_t cr_closed = Wwdg::cr();
    const uint32_t cfr_closed = Wwdg::cfr();
    Wwdg::Chip::regs().CFR = 0x006Au;
    const uint32_t written_closed = Wwdg::cfr();
    Wwdg::bus_clock(true);
    const uint32_t after_open = Wwdg::cfr();
    wwdg_off();
    print(serial, "  gate closed: CTLR=", hex(cr_closed), " CFGR=", hex(cfr_closed), ", a write reads back ",
          hex(written_closed), "; gate open: ", hex(after_open), crlf);
    bench.verdict("with the clock gate CLOSED the registers still READ their reset value 0x7F and a write "
                  "is dropped - the gate is on the block's clock, so what answers is the read path alone",
                  closed && cr_closed == 0x7Fu && cfr_closed == 0x7Fu && written_closed == 0x7Fu &&
                      after_open == 0x7Fu);
}

void judge(const char* what, bool ok) {
    bench.verdict(what, ok);
    if (ok) {
        token.pass = static_cast<uint16_t>(token.pass + 1u);
    } else {
        token.fail = static_cast<uint16_t>(token.fail + 1u);
    }
}

/// Bank a leg of letter k, declare its reset (TestBench::deliberate_leg())
/// and drain the console, right before the leg arms its watchdog. The next
/// boot resumes the leg only after this declaration (TestBench::resumes());
/// a flash ends it (cmake/end_legs.tcl).
void mark_leg(uint8_t leg) {
    token.magic = token_magic;
    token.letter = 'k';
    token.leg = leg;
    bench.deliberate_leg("the leg's reset");
    console_drain();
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
    mark_leg(1);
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
    mark_leg(2);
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

void banner() {
    print(serial, crlf, "test_vx03_watchdog on ", device::part_name, " - what the family does around its watchdogs", crlf,
          "  k REBOOTS the board twice - run it by name", crlf, crlf);
    bench.menu();
    print(serial, crlf);
}

}  // namespace

BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_LEAF_VECTOR(usart1_handler) { (void)Serial::isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    boot_flags = brio::Reset::take_flags();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the window watchdog's registers behind a closed clock gate", ta_closed_gate);
    bench.letter('k', "A DEAD LSE WAITED FOR UNDER EACH WATCHDOG (reboots the board twice)",
                 tk_sources, false);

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
            token.letter = '\0';
            bench.resume_letter('k', token.pass, token.fail);
            tk_resume();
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
