// test_ch32_watchdog - the reference bench suite for the CH32V00x's two
// watchdogs: ch32v00x/reset.hpp's Iwdg and Wwdg over RM ch. 4 and 5,
// the counters timed, both dogs kept alive, and the resets they cause
// judged at the boot that follows.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// NOTHING TO WIRE. And two things this suite lives with: NEITHER
// WATCHDOG CAN BE STOPPED BY SOFTWARE once started - the WWDG's RCC
// reset pulse puts it back (5.2.1's own note), the IWDG only a reset
// does - so letter j leaves the IWDG running and the console loop
// feeds it from then on; and a letter that ends in a reset judges
// itself at the NEXT BOOT through a .noinit token that records what
// it armed and the last millisecond the loop was seen alive.
//
// What is exercised, letter by letter:
//   a  the WWDG WIRELESS: the block off its bus clock, what the counter
//      does with WDGA clear (5.2.1 says it runs; measured), the step
//      timed on the STK against wwdg_timeout_us once armed, EWIF's
//      write rules, the refusals, the RCC reset pulse putting the
//      block back
//   b  the WWDG ARMED and kept alive from its early-warning interrupt
//      for 300 ms - the warnings counted, no reset - then put back
//      through the RCC pulse
//   j  the IWDG started, configured (the update flags timed), and kept
//      alive for a second at a quarter of its period; from here on the
//      loop feeds it
//   i  THE IWDG RESET (reboots the board): the feeding stops, the token
//      keeps the last millisecond seen, the next boot judges the flag
//      and the elapsed time against iwdg_timeout_ms at the LSI the
//      letter measured on the AWU before letting the dog go
//   w  THE WWDG RESET (reboots the board), two legs: the counter
//      running down to 0x3F with no refresh (timed), then a refresh
//      made ABOVE the window
//   k  A DEAD HSE WAITED FOR UNDER EACH WATCHDOG, on a board with no
//      crystal: Clock::init()'s wait for HSERDY under the independent
//      watchdog at a period shorter than the wait (served: the wait
//      returns false and nothing bites), then under a window watchdog
//      with a window (cut: the wait ends at half the counter's way to
//      0x40 and the program serves its window after it)
//
// build: boards = v006k8,v006f8,v003f4
// build: monitor_speed = 115200

#include <stdint.h>

#include "ch32v00x/clock.hpp"
#include "ch32v00x/delay.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "ch32v00x/platform.hpp"
#include "ch32v00x/reset.hpp"
#include "ch32v00x/sleep.hpp"
#include "ch32v00x/ticker.hpp"
#include "ch32v00x/usart.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"
#include "util/test_wait.hpp"

#include "board.hpp"

using P = brio::Ch32v00xPlatform<>;
using SysClock = brio::Clock<brio::ClockSource::pll, 48'000'000>;
constexpr SysClock clock;

// ---------------------------------------------------------------------------
// The token the reset letters leave for the next boot: .noinit, inline
// (the platform's breadcrumb shares the section; see test_ch32_platform).
// ---------------------------------------------------------------------------
inline constexpr uint16_t token_magic = 0x5A07;

struct Token {
    uint16_t magic;
    uint8_t letter;      ///< 'i' or 'w', 0 = nothing pending
    uint8_t leg;
    uint32_t armed_at;   ///< Ticker::millis() when the feeding stopped
    uint32_t last_seen;  ///< the last millisecond the loop wrote
    uint32_t expected_ms;
    uint16_t pass;
    uint16_t fail;
};
/// VOLATILE, and not for the ISR's sake: the stores of last_seen happen
/// in a loop that ends with a reset the compiler cannot see, and a
/// plain object's stores may legally be sunk to the loop's exit - which
/// the reset never reaches (measured: "elapsed 0 ms" until this
/// qualifier).
[[gnu::section(".noinit")]] inline volatile Token token;

namespace {

using namespace brio;

using Serial = Uart<1, P>;
constexpr Serial serial;

TestBench<Serial> bench;

uint32_t boot_flags = 0;
bool iwdg_running = false;   ///< letter j's legacy: the loop feeds it
volatile uint32_t early_warnings = 0;
volatile bool feed_on_warning = false;

/// Feed whichever dog is running. Called from every wait and from the
/// console loop.
void feed() {
    if (iwdg_running) {
        Iwdg::refresh();
    }
}

/// The suite's ruler (util/test_wait.hpp): the kernel ticker's own
/// cycles(), the tick count and the counter's position composed right
/// across the reload (util/cycle_count.hpp); it wraps at 2^32, so only
/// differences are used.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

/// A fixed span with the running dog fed through it: a wait whose
/// condition never holds, so it lasts the whole budget - its answer is
/// always false, and dropped.
void settle_ms(uint32_t ms) {
    (void)brio::wait_until<Ruler>([] { feed(); return false; }, ms * 1000u);
}

/// Every console byte off the wire, bounded (util/test_wait.hpp), the
/// dog fed on either side: the drain's 200 ms budget is under the
/// shortest IWDG period this suite arms (213 ms at the datasheet's
/// fastest LSI). False when the console did not go idle.
bool console_drain() {
    feed();
    const bool idle = brio::console_drain<Ruler, Serial>();
    feed();
    return idle;
}

/// The datasheets' LSI span (CH32V006 DS V2.0 table 3-12: 90 to 172 kHz;
/// CH32V003 DS V1.6 table 3-12: 100 to 150 kHz) and HSI accuracy over
/// -40..85 C (table 3-11: +-2.0 % and +-2.2 %), in per mille.
constexpr uint32_t lsi_min_hz = device::part == Ch32Part::v003 ? 100'000u : 90'000u;
constexpr uint32_t lsi_max_hz = device::part == Ch32Part::v003 ? 150'000u : 172'000u;
constexpr uint32_t hsi_fast_permille = device::part == Ch32Part::v003 ? 1022u : 1020u;

/// The LSI's rate on THIS die, measured where it is used: one die's figure
/// is no other's (the datasheet allows 100 to 150 kHz, 90 to 172 on the CH32V006, and the bench's
/// parts measure from about 106 to 126 kHz). The AWU (ch32v00x/sleep.hpp)
/// counts 8 periods of its /128 prescaler - 1024 LSI cycles, about 10 ms -
/// timed on the ruler, the dog fed through the wait. Letter i reads its
/// elapsed time on the tick, which counts the same HCLK, so the HSI's own
/// error cancels between the two. 0 when the window never closed within
/// 50 ms (1024 cycles at the datasheet's slowest 100 kHz are 10.2 ms).
uint32_t measure_lsi_hz() {
    if (!Awu::init()) {
        return 0u;
    }
    Awu::arm(8, 7);
    const std::optional<uint32_t> took = brio::cycles_until<Ruler>([] {
        feed();
        return Awu::fired();
    }, 50'000);
    Awu::disarm();
    const uint32_t cycles = took.value_or(0u);
    if (cycles == 0u) {
        return 0u;
    }
    return static_cast<uint32_t>((static_cast<uint64_t>(SysClock::hz) * 1024u) / cycles);
}

/// The WWDG back to reset through the RCC pulse: WDGA cleared, the
/// counter at 0x7F, the block's clock left on.
void wwdg_put_back() {
    rcc()->PB1PRSTR |= rcc_pb1_wwdg;
    rcc()->PB1PRSTR &= ~rcc_pb1_wwdg;
}

// ===========================================================================
// a - the WWDG, wireless
// ===========================================================================

void ta_wwdg() {
    Pfic::disable(Wwdg::irq());
    Wwdg::bus_clock(false);
    const uint16_t dark = wwdg()->CTLR;
    Wwdg::bus_clock(true);
    wwdg_put_back();
    print(serial, "  off its clock CTLR reads ", hex(dark), "; on it: CTLR=", hex(wwdg()->CTLR),
          " CFGR=", hex(wwdg()->CFGR), " STATR=", hex(wwdg()->STATR), crlf);
    bench.verdict("with the clock on the reset values are table 5-1's (0x7F, 0x7F, 0)",
                  wwdg()->CTLR == 0x7Fu && wwdg()->CFGR == 0x7Fu && wwdg()->STATR == 0u);
    bench.verdict("the refusals: a window below 0x40 leaves no legal refresh",
                  !wwdg_config_valid({.window = 0x3F}) && wwdg_config_valid({.window = 0x40}));

    // 5.2.1 SAYS THE COUNTER RUNS "regardless of whether the watchdog
    // function is turned on or not". Refresh to 0x7F with WDGA off and
    // watch for 100 ms - two full periods at /8.
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x7F});
    Wwdg::clear_flag();
    Wwdg::refresh(0x7F);
    const uint8_t c0 = Wwdg::counter();
    settle_ms(100);
    const uint8_t c1 = Wwdg::counter();
    const bool ewif_unarmed = Wwdg::flag();
    print(serial, "  unarmed at /8 for 100 ms: counter ", hex(c0), " -> ", hex(c1), ", EWIF ",
          ewif_unarmed ? "up" : "down", crlf);
    print(serial, "  -> ", (c1 == c0 && !ewif_unarmed)
                               ? "THE COUNTER DOES NOT RUN WITH WDGA CLEAR on this silicon, against "
                                 "5.2.1's 'free operation regardless'"
                               : "the counter runs unarmed, as 5.2.1 says",
          crlf);

    // THE STEP TIMED, ARMED: WDGA up with EWI, the handler feeding at
    // every warning, the first fall from 0x7F to 0x40 timed on the STK.
    early_warnings = 0;
    feed_on_warning = true;
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x7F, .early_wakeup = true});
    Wwdg::clear_flag();
    Pfic::enable(Wwdg::irq());
    const uint32_t t0 = Ruler::now();
    Wwdg::start(0x7F);
    // 100 ms: the fall is 63 steps of 32768 cycles, 43 ms. A time-out
    // reads as zero cycles, which the verdict refuses.
    const bool warned = brio::wait_until<Ruler>([] { return early_warnings != 0u; }, 100'000);
    const uint32_t cycles = warned ? Ruler::now() - t0 : 0u;
    const uint32_t expected = wwdg_step_cycles(WwdgPrescaler::div8) * (0x7Fu - 0x40u);
    print(serial, "  armed at /8: the first early warning after ", cycles, " cycles (63 steps of 32768 = ",
          expected, ")", crlf);
    bench.verdict("the fall from 0x7F to 0x40 takes 63 steps of 4096 x 8 HCLK cycles within 2%",
                  early_warnings != 0u && cycles >= expected - expected / 50u &&
                      cycles <= expected + expected / 50u);
    feed_on_warning = false;
    Pfic::disable(Wwdg::irq());
    wwdg_put_back();
    Wwdg::bus_clock(true);
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x7F});
    wwdg()->STATR = wwdg_ewif;   // a set attempt: 5.3.3 says it is invalid
    bench.verdict("EWIF cannot be set by software (5.3.3)", !Wwdg::flag());

    // The configuration reads back, the prescaler's four codes.
    bool codes = true;
    for (uint8_t p = 0; p < 4u; ++p) {
        (void)Wwdg::configure({.prescaler = static_cast<WwdgPrescaler>(p), .window = static_cast<uint8_t>(0x50u + p)});
        codes = codes && Wwdg::prescaler() == static_cast<WwdgPrescaler>(p) && Wwdg::window() == 0x50u + p;
    }
    bench.verdict("the four WDGTB codes and the window read back as written", codes);
    wwdg_put_back();
    bench.verdict("the RCC pulse puts the block back to its reset values",
                  wwdg()->CTLR == 0x7Fu && wwdg()->CFGR == 0x7Fu && !Wwdg::enabled());
}

// ===========================================================================
// b - the WWDG armed and fed from its early warning
// ===========================================================================

void tb_wwdg_armed() {
    wwdg_put_back();
    early_warnings = 0;
    feed_on_warning = true;
    // /8: a step is 683 us at 48 MHz, 0x7F -> 0x40 is 43 ms; the early
    // warning comes one step before the reset and the handler feeds.
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x7F, .early_wakeup = true});
    Wwdg::clear_flag();
    Pfic::enable(Wwdg::irq());
    Wwdg::start(0x7F);
    const bool armed = Wwdg::enabled();
    settle_ms(300);
    const uint32_t warnings = early_warnings;
    print(serial, "  armed at /8 with EWI: ", warnings, " early warnings in 300 ms (one every ~43 ms), "
          "counter now ", hex(Wwdg::counter()), crlf);
    bench.verdict("WDGA is set and stays set", armed && Wwdg::enabled());
    bench.verdict("the early warning fires once per period and the handler's refresh keeps the "
                  "board alive (six or seven in 300 ms)",
                  warnings >= 6u && warnings <= 7u);
    feed_on_warning = false;
    Pfic::disable(Wwdg::irq());
    wwdg_put_back();
    bench.verdict("the RCC pulse disarms it (WDGA clear, EWI clear)",
                  !Wwdg::enabled() && !Wwdg::early_wakeup_enabled());
}

// ===========================================================================
// j - the IWDG started and kept alive
// ===========================================================================

void tj_iwdg_alive() {
    if (iwdg_running) {
        print(serial, "  the IWDG is already running (a previous j): re-configured only", crlf);
    }
    print(serial, "  before the start: STATR=", hex(Iwdg::status()), " PSCR=", hex(iwdg()->PSCR), " RLDR=",
          hex(iwdg()->RLDR), crlf);
    if (!iwdg_running) {
        bench.verdict("the reset values are table 4-1's (RLDR 0x0FFF)", iwdg()->RLDR == 0x0FFFu);
    }

    // /32 and 999: (999 + 1) x 32 / LSI - 258 ms at 124 kHz, 213 to 320 ms
    // over the CH32V003's 100 to 150 kHz, 186 to 356 ms over the
    // CH32V006's 90 to 172.
    const IwdgConfig cfg{.prescaler = IwdgPrescaler::div32, .reload = 999};
    Iwdg::start();
    Iwdg::unlock();
    iwdg()->PSCR = static_cast<uint16_t>(cfg.prescaler);
    const uint32_t t0 = Ruler::now();
    const bool pvu_up = Iwdg::busy(iwdg_pvu);
    const bool synced = Iwdg::sync(iwdg_pvu);
    const uint32_t pvu_cycles = Ruler::now() - t0;
    const uint32_t r0 = Ruler::now();
    const uint32_t read_cycles = Ruler::now() - r0;
    Iwdg::unlock();
    iwdg()->RLDR = cfg.reload;
    const bool rvu_up = Iwdg::busy(iwdg_rvu);
    const bool synced2 = Iwdg::sync(iwdg_rvu);
    Iwdg::refresh();
    iwdg_running = true;
    print(serial, "  started: PVU ", pvu_up ? "rose" : "never rose", " and fell after ", pvu_cycles,
          " cycles (", pvu_cycles / 48u, " us); RVU ", rvu_up ? "rose" : "never rose", "; PSCR=",
          hex(iwdg()->PSCR), " RLDR=", hex(iwdg()->RLDR), crlf);
    // THE BOUND: PVU falls within 5 LSI cycles (RM 4.3.4, IWDG_STATR) -
    // 55.6 us at the CH32V006's slowest 90 kHz, 50 us at the CH32V003's
    // 100 kHz - read on a ruler up to 2.0 / 2.2 per cent fast (the HSI),
    // plus the window's own reads: one ruler read measured just above
    // (read_cycles) at each end, sync()'s last turn inside it.
    constexpr uint32_t pvu_most = static_cast<uint32_t>(
        5ULL * SysClock::hz * hsi_fast_permille / (1000ULL * lsi_min_hz) + 1u);
    print(serial, "  (bound ", pvu_most, " + 2 x ", read_cycles, " cycles)", crlf);
    bench.verdict("the prescaler update crosses into the LSI domain (PVU seen, then down within "
                  "five LSI cycles at the slowest LSI)",
                  synced && pvu_cycles <= pvu_most + 2u * read_cycles);
    bench.verdict("the reload update likewise", synced2);
    bench.verdict("both fields read back as written once their flags are down",
                  Iwdg::prescaler() == IwdgPrescaler::div32 && Iwdg::reload() == 999u);
    const uint32_t lsi_hz = measure_lsi_hz();
    if (lsi_hz != 0u) {
        print(serial, "  time-out: ", iwdg_timeout_ms(cfg.prescaler, cfg.reload, lsi_hz), " ms at the LSI measured now (",
              lsi_hz, " Hz; ", iwdg_timeout_ms(cfg.prescaler, cfg.reload), " nominal)", crlf);
    } else {
        print(serial, "  the LSI's window never closed: time-out ", iwdg_timeout_ms(cfg.prescaler, cfg.reload),
              " ms nominal", crlf);
    }

    // A second alive at a quarter of the period.
    const uint32_t t1 = Ticker::millis();
    while (Ticker::millis() - t1 < 1000u) {
        Iwdg::refresh();
        (void)delay_us(clock, 900);
        brio::spin_us<Ruler>(60'000);
    }
    // 60.9 ms a turn against the shortest period the datasheet's LSI
    // allows: 32000 / lsi_max_hz (186 ms on the CH32V006, 213 on the
    // CH32V003), a third of it at most.
    static_assert(61u * 3u <= 32'000'000u / lsi_max_hz);
    bench.verdict("fed every 61 ms, under a third of the shortest period the datasheet's LSI allows, "
                  "the board is still here after a second",
                  true);
    print(serial, "  the IWDG stays running: the loop feeds it from now on (letter i stops that)",
          crlf);
}

// ===========================================================================
// i and w - the resets, judged at the next boot
// ===========================================================================

/// The console drained FIRST, so the stopwatch starts at the return and
/// not under a line still leaving the ring - after the reset is declared
/// (TestBench::deliberate_leg()): the next boot resumes the leg only after
/// this declaration (TestBench::resumes()), never after a hang and a
/// reflash.
void arm_token(uint8_t letter, uint8_t leg, uint32_t expected_ms) {
    bench.deliberate_leg("the leg's reset");
    console_drain();
    token.magic = token_magic;
    token.letter = letter;
    token.leg = leg;
    token.expected_ms = expected_ms;
    token.armed_at = Ticker::millis();
    token.last_seen = token.armed_at;
}

/// Spin, writing the millisecond into the token, until the reset takes
/// the board. Bounded by a generous limit so a dog that never bites
/// fails the letter rather than hanging it: reached only when the reset
/// never came, the leg's one claim, so it is a verdict that fails, and
/// the token is dropped so that no later boot resumes the leg.
void wait_for_the_bite(uint32_t limit_ms) {
    for (;;) {
        token.last_seen = Ticker::millis();
        if (token.last_seen - token.armed_at > limit_ms) {
            token.leg = 0;
            token.magic = 0;
            bench.verdict("the dog bit before the generous limit", false);
            return;
        }
    }
}

void ti_iwdg_reset() {
    token.pass = 0;
    token.fail = 0;
    Reset::clear_flags();
    if (!iwdg_running) {
        (void)Iwdg::arm({.prescaler = IwdgPrescaler::div32, .reload = 999});
        iwdg_running = true;
    }
    // The LSI measured in the letter, a few milliseconds before the bite's
    // stopwatch starts: what the expected time-out is computed at.
    const uint32_t lsi_hz = measure_lsi_hz();
    if (lsi_hz == 0u) {
        bench.verdict("the LSI's rate measured on the AWU before the dog is let go", false);
        return;
    }
    const uint32_t expected = iwdg_timeout_ms(IwdgPrescaler::div32, 999, lsi_hz);
    print(serial, "  the LSI measured at ", lsi_hz, " Hz; the feeding stops now; expected bite in ", expected,
          " ms", crlf);
    arm_token('i', 1, expected);
    Iwdg::refresh();        // the last one: the stopwatch starts here
    iwdg_running = false;   // the loop must not feed it any more
    wait_for_the_bite(2000);
}

void tw_wwdg_reset() {
    token.pass = 0;
    token.fail = 0;
    Reset::clear_flags();
    wwdg_put_back();
    // Leg 1: armed at /8 with the whole window, never refreshed: 43 ms.
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x7F});
    print(serial, "  leg 1: armed at /8, never refreshed; expected bite in ",
          wwdg_timeout_us(SysClock::hz, WwdgPrescaler::div8, 0x7F) / 1000u, " ms", crlf);
    arm_token('w', 1, wwdg_timeout_us(SysClock::hz, WwdgPrescaler::div8, 0x7F) / 1000u);
    Wwdg::start(0x7F);
    wait_for_the_bite(500);
}

// ===========================================================================
// k - a dead HSE waited for under each watchdog
// ===========================================================================
//
// THE STAGE: Clock::init() with the HSE as the PLL's source on a board
// that fits no crystal (board::has_crystal false: PA1 and PA2 go to the
// header alone), so HSERDY never rises and the wait runs its whole bound,
// clock_timeout_turns (100 000) polls. The clock type names the rate in
// force (48 MHz, HPRE 1), so the flash latency and the divider init()
// writes before the HSE are the ones the program already runs on, and the
// PLL it never reaches is left as it is; the HSE is turned off and PA1/PA2
// handed back after. A poll is seven instructions in the release listing
// with no window watchdog running (HSERDY's load, shift and branch, the
// refresh store, the window watchdog's test, the count and its branch),
// at least a cycle each on the QingKe V2: the wait lasts at least
// 700 000 cycles, 14.6 ms at 48 MHz.
//   Leg 1: the independent watchdog at /4, reload 63 - 256 LSI periods,
//   2.84 ms at the datasheet's slowest 90 kHz (1.49 ms at its fastest 172
//   kHz) - under the wait's shortest. Without ch32v00x/watchdog_wait.hpp
//   it bites inside the wait, every run, and the letter never reports.
//   With it the wait is served, returns false, and lasts longer than the
//   dog's longest period.
//   Leg 2: the window watchdog at /1 (a step 4096 HCLK cycles, 85.3 us),
//   W = 0x50, started at 0x7F: 64 steps, 5.46 ms, to the reset - again
//   under the wait's shortest. With the header the wait refreshes nothing
//   and ends once the counter has fallen half the way to 0x40 (0x5F from
//   0x7F, 2.73 ms), and the program then refreshes inside its window.

using DeadHse = Clock<ClockSource::pll, 48'000'000, 24'000'000>;
static_assert(DeadHse::uses_hse && DeadHse::hz == SysClock::hz && DeadHse::hpre_code == SysClock::hpre_code,
              "letter k: the dead HSE's clock names the rate in force, so its init() moves nothing the program runs on");

/// The independent watchdog's period at /4, reload 63, at the datasheet's
/// slowest LSI: (63 + 1) x 4 / 90 kHz = 2844 us on the CH32V006 (2560 us
/// at the CH32V003's 100 kHz, a part whose boards fit a crystal and skip
/// the letter).
constexpr uint32_t k_iwdg_longest_us = 64u * 4u * 1'000'000u / lsi_min_hz;
static_assert(k_iwdg_longest_us == (device::part == Ch32Part::v003 ? 2560u : 2844u));

/// Clock::init() over the dead HSE, the HSE turned off and PA1/PA2 handed
/// back after: its answer, and its span in cycles of the ruler.
struct DeadWait {
    bool ready;
    uint32_t cycles;
};
DeadWait dead_hse_wait() {
    const bool gpio = Afio::pa1_pa2_are_gpio();
    const uint32_t t0 = Ruler::now();
    const bool ready = DeadHse::init();
    const uint32_t span = Ruler::now() - t0;
    Rcc::hse(false);
    Rcc::hse_bypass(false);
    Afio::pa1_pa2_gpio(gpio);
    return {ready, span};
}

void tk_dead_hse() {
    if constexpr (board::has_crystal) {
        bench.skip("this board fits a crystal: an HSE that never starts cannot be staged");
        return;
    }
    // Leg 1: the independent watchdog, shorter than the wait.
    if (!iwdg_running) {
        Iwdg::start();
    }
    const bool short_dog = Iwdg::configure({.prescaler = IwdgPrescaler::div4, .reload = 63});
    Iwdg::refresh();
    const DeadWait served = dead_hse_wait();
    Iwdg::refresh();
    const bool long_dog = Iwdg::configure({.prescaler = IwdgPrescaler::div32, .reload = 999});
    Iwdg::refresh();
    iwdg_running = true;   // it cannot be stopped: the loop feeds it from here
    const uint32_t served_us = served.cycles / (SysClock::hz / 1'000'000u);
    print(serial, "  leg 1: the wait under the independent watchdog at /4, reload 63 (at most ", k_iwdg_longest_us,
          " us): returned after ", served_us, " us, answering ", served.ready ? "READY" : "not ready", crlf);
    bench.verdict("the stage: the independent watchdog set to /4, reload 63, and back to /32, reload 999",
                  short_dog && long_dog);
    bench.verdict("THE HSE'S WAIT RETURNED UNDER A RUNNING INDEPENDENT WATCHDOG: served through a wait longer "
                  "than its longest period, answering not ready, nothing bit",
                  !served.ready && served_us > k_iwdg_longest_us);

    // Leg 2: the window watchdog with a window, shorter than the wait.
    wwdg_put_back();
    const bool configured = Wwdg::configure({.prescaler = WwdgPrescaler::div1, .window = 0x50});
    Wwdg::start(0x7F);
    const uint8_t t0 = Wwdg::counter();
    const DeadWait cut = dead_hse_wait();
    const uint8_t t_after = Wwdg::counter();
    // The program's own refresh, inside its window: the counter at or below
    // 0x50 - 15 steps after the mark at most, 1.3 ms; bounded at 5 ms.
    const bool in_window = brio::wait_until<Ruler>([] { return Wwdg::counter() <= 0x50u; }, 5'000);
    if (in_window) {
        Wwdg::refresh(0x7F);
    }
    const bool refreshed = in_window && Wwdg::counter() > 0x70u;
    wwdg_put_back();
    // The mark the wait ends at is computed from the counter it read on
    // entry - t0 or the step after it (a step is 4096 cycles, the two reads
    // tens of cycles apart) - and the return is seen at the mark or one step
    // under it (a poll is a few cycles, the read after it fewer).
    const auto mark_of = [](uint8_t t) { return static_cast<uint8_t>(0x40u + (t - 0x40u) / 2u); };
    const uint8_t hi = mark_of(t0);
    const uint8_t lo = static_cast<uint8_t>(mark_of(static_cast<uint8_t>(t0 - 1u)) - 1u);
    print(serial, "  leg 2: the wait under the window watchdog at /1, W = 0x50: returned at T = ", hex(t_after),
          " (entered at ", hex(t0), ", the mark ", hex(hi), "), answering ", cut.ready ? "READY" : "not ready",
          ", the program's refresh ", refreshed ? "made" : "NOT made", crlf);
    bench.verdict("THE HSE'S WAIT RETURNED UNDER A WINDOWED WINDOW WATCHDOG, refreshing nothing: it ended at "
                  "half the counter's way to 0x40, answering not ready",
                  configured && !cut.ready && t_after <= hi && t_after >= lo);
    bench.verdict("and the program served its own window after it; the RCC pulse put the block back",
                  refreshed && !Wwdg::enabled());
}

void judge(const char* what, bool ok) {
    bench.verdict(what, ok);
    if (ok) { token.pass = token.pass + 1u; } else { token.fail = token.fail + 1u; }
}

void resume_after_reset() {
    const uint8_t letter = token.letter;
    const uint8_t leg = token.leg;
    token.leg = 0;
    bench.resume_letter(static_cast<char>(letter), token.pass, token.fail);
    const uint32_t elapsed = token.last_seen - token.armed_at;
    print(serial, crlf, "-> back from letter ", static_cast<char>(letter), " leg ", leg, ": flags=",
          hex(boot_flags), " elapsed ", elapsed, " ms (expected ", token.expected_ms, ")", crlf);
    if (letter == 'i') {
        judge("the IWDG reset the board: IWDGRSTF stands, WWDGRSTF and SFTRSTF do not",
              (boot_flags & ResetFlag::independent_watchdog) != 0u &&
                  (boot_flags & (ResetFlag::window_watchdog | ResetFlag::software)) == 0u);
        // THE BOUND. expected_ms is the time-out at the LSI measured in the
        // letter, and elapsed is read on the tick, the same HCLK, so the
        // HSI's error cancels. What is left: the LSI's wander between the
        // window and the bite (the sleep suite's same window repeats to 0.2
        // per cent run to run; 1 per cent allowed), the two millisecond
        // reads' quantum (1 ms at each end), the time-out's rounding down to
        // a whole millisecond (1 ms), and the refresh crossing into the LSI
        // domain with the /32 prescaler's phase (one count, 0.32 ms at the
        // slowest 100 kHz: 1 ms) - expected +- (expected / 100 + 4 ms).
        const uint32_t slack = token.expected_ms / 100u + 4u;
        judge("it bit when the arithmetic said at the LSI measured in the letter, within 1% and 4 ms",
              elapsed + slack >= token.expected_ms && elapsed <= token.expected_ms + slack);
        judge("and a fresh boot finds the watchdog OFF again (the one thing that stops it)",
              !Iwdg::busy() && iwdg()->RLDR == 0x0FFFu);
        bench.end_letter();
        return;
    }
    if (letter == 'w' && leg == 1) {
        judge("leg 1: the WWDG reset the board: WWDGRSTF stands, IWDGRSTF does not",
              (boot_flags & ResetFlag::window_watchdog) != 0u &&
                  (boot_flags & ResetFlag::independent_watchdog) == 0u);
        judge("leg 1: it bit when the counter reached 0x3F, within 3 ms of 43",
              elapsed + 3u >= token.expected_ms && elapsed <= token.expected_ms + 3u);
        judge("leg 1: WDGA is clear at the boot", !Wwdg::enabled());
        // Leg 2: a refresh ABOVE the window is a reset at once.
        print(serial, "  leg 2: armed with window 0x50, refreshed at once with the counter at 0x7F", crlf);
        Reset::clear_flags();
        Wwdg::bus_clock(true);
        wwdg_put_back();
        (void)Wwdg::configure({.prescaler = WwdgPrescaler::div8, .window = 0x50});
        arm_token('w', 2, 0);
        Wwdg::start(0x7F);
        Wwdg::refresh(0x7F);   // above 0x50: the second reset condition
        wait_for_the_bite(500);
        bench.end_letter();    // reached only when leg 2's reset never came
        return;
    }
    if (letter == 'w' && leg == 2) {
        judge("leg 2: a refresh above the window reset the board at once (WWDGRSTF, no time "
              "elapsed)",
              (boot_flags & ResetFlag::window_watchdog) != 0u && elapsed <= 2u);
        bench.end_letter();
        return;
    }
    print(serial, "  unknown token ", static_cast<char>(letter), "/", leg, crlf);
}

void banner() {
    print(serial, crlf, "test_ch32_watchdog - ", device::part_name, " IWDG and WWDG (RM ch. 4 and 5)", crlf);
    print(serial, "  boot flags ", hex(boot_flags), "; the IWDG is ", iwdg_running ? "RUNNING (fed by the loop)"
                                                                                 : "off", crlf);
    bench.menu();
}

} // namespace

BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }
BRIO_CH32_VECTOR(wwdg_handler) {
    if (brio::Wwdg::isr()) {
        early_warnings = early_warnings + 1u;
        if (feed_on_warning) {
            brio::Wwdg::refresh(0x7F);
        }
    }
}

int main() {
    boot_flags = brio::Reset::take_flags();
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the WWDG wireless: the free-running counter timed, EWIF unarmed, the "
                      "RCC pulse", ta_wwdg);
    bench.letter('b', "the WWDG armed and fed from its early warning for 300 ms", tb_wwdg_armed);
    bench.letter('j', "the IWDG started, its update flags timed, kept alive a second", tj_iwdg_alive);
    bench.letter('i', "THE IWDG RESET (reboots the board)", ti_iwdg_reset, false);
    bench.letter('w', "THE WWDG RESET, two legs (reboots the board twice)", tw_wwdg_reset, false);
    bench.letter('k', "A DEAD HSE WAITED FOR UNDER EACH WATCHDOG (leaves the IWDG running)", tk_dead_hse, false);

    // A leg resumes only after the reset it declared: a token found after
    // a hang and a reflash that kept the RAM is dropped, and the first
    // letter run reports the hang.
    if (token.magic == token_magic && !bench.resumes(static_cast<char>(token.letter))) {
        token.magic = 0;
    }
    if (serial_ok && token.magic == token_magic && token.leg != 0) {
        resume_after_reset();
        bench.prompt();
    } else if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL48" : "FAILED",
                    " tick=", tick_ok ? "STK" : "FAILED", " flags=", brio::hex(boot_flags), brio::crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        feed();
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
        brio::print(serial, "  stack: ", brio::stack_untouched(), " B never touched", brio::crlf);
        bench.prompt();
    }
}
