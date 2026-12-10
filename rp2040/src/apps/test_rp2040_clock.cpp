// test_rp2040_clock - the reference bench suite for the RP2040's CLOCK
// TREE (rp2040/clock.hpp, datasheet 2.15 to 2.18): the crystal, the
// system PLL, the glitchless generators, clk_peri's independence, the
// ring oscillator, the frequency counter, the GPIO clock pins, and the
// drivers that live on clk_sys (the SysTick ticker, delay_us, a UART)
// through every switch of it.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test.
//
// NOTHING TO WIRE for `z`. The console is the Debug Probe's UART bridge
// on GP0 (TX) / GP1 (RX) = UART0. The two letters outside `z` use the
// clock link between two boards: GPOUT0 (GP21) of one into GPIN0 (GP20)
// of the other, one wire and a common ground.
//
// TWO RULERS. The FREQUENCY COUNTER (2.15.4) counts any root or
// generator against clk_ref, which is the crystal after init(): every
// rate below is "so many crystal periods", the chip's own ratio check.
// The SYSTEM TIMER (rp2040/timer.hpp) is the crystal's microseconds:
// it times the switches and judges delay_us and the ticker at each
// rate. Neither judges the crystal itself: that is what the two-board
// letters are for (one board's crystal counted by the other's).
//
// THE SWITCH DISCIPLINE, the same in every letter that moves clk_sys:
// the console is drained and its divisor set for the rate to come
// (Serial::commit, BEFORE the switch - on PeriSource::sys clk_peri
// follows clk_sys), then Clock::init() of the new rate, then the
// ticker committed; a failure of the switch is followed by a return to
// the boot rate before anything is printed. `z` always ends where it
// started: 125 MHz on the PLL, clk_peri on clk_sys.
//
// What is exercised, letter by letter:
//   a  the boot rate: the crystal STABLE at the delay init() wrote,
//      the PLL LOCKED at the ratio pll_config_for chose, the two
//      glitchless muxes where init() left them, clk_peri on clk_sys;
//      then the COUNTER on every root and generator - xosc, clk_ref,
//      pll_sys, clk_sys, clk_peri, rosc - each within 0.05 % of what
//      the tree claims (the ring oscillator only printed)
//   b  the crystal alone: Clock<crystal, 12 MHz> and back to the PLL,
//      the clk_sys count at each end, the switch durations on the timer
//   c  the other PLL rates: 48, 100 and 133 MHz, each locked at its
//      own ratio (the registers read back against pll_config_for),
//      counted on clk_sys and on pll_sys, then back to 125
//   d  clk_peri ON THE CRYSTAL while clk_sys moves: PeriSource::crystal
//      at 125 MHz (the console re-divided for 12 MHz once), then
//      clk_sys to 48 MHz and back with NO further touch of the UART -
//      every line of this letter after the first switch is the proof
//      that the UART kept its rate; clk_peri counted at 12 MHz
//      throughout
//   e  delay_us at every rate: 12, 48, 100, 125, 133 MHz, a 900 us
//      and a 100 us delay bracketed by the timer (at least, never
//      early, the bracket's own overhead - some 500 CPU cycles of
//      calls and timer reads - allowed at each rate's price), the
//      cold first call spent before the measure; a whole tick, 1000 us,
//      refused at every rate (the cap)
//   f  the SysTick ticker committed across rates: 100 ticks against the
//      timer at 12, 48 and 133 MHz, within 0.1 %
//   g  the ring oscillator: counted, stopped (the counter reports it
//      DEAD), restarted, counted again within 20 % of before
//   h  the divider under a crystal-fed console: clk_sys / 2 with
//      clk_peri on the crystal, the console alive through it; and the
//      PLL asked for a VCO below its range, with clk_sys parked on
//      clk_ref meanwhile (what LOCK does then is printed, not judged);
//      the boot clock restored and counted
//
//   o  (by name only) THE CLOCK OUTPUT: GPOUT0 on GP21 carries the
//      crystal divided by 12 - 1 MHz - and stays on when the letter
//      returns, for the other board's `p`
//   p  (by name only) THE CLOCK INPUT: GPIN0 on GP20 counted against
//      this board's crystal; with the other board's `o` on the wire the
//      count is the RATIO OF THE TWO CRYSTALS, judged within 0.1 %
//      (two consumer crystals are each within 50 ppm); with nothing
//      on the wire the counter reports the source dead
//   r  (by name only) THE PARTNER'S CLOCK OUTPUT MEASURED: GP20 carrying
//      the RP2350B's GPOUT0 through its clock suite's `s` - six settings,
//      a fractional divisor among them, odd divisors with and without
//      duty correction - each heard at its frequency on the counter and
//      its duty sampled by a PIO machine
//
// build: boards = pico,weact2040
// build: monitor_speed = 115200

#include <stdint.h>

#include <bit>
#include <optional>

#include "rp2040/clock.hpp"
#include "rp2040/delay.hpp"
#include "rp2040/nvic.hpp"
#include "rp2040/pin.hpp"
#include "rp2040/pio.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/ticker.hpp"
#include "rp2040/timer.hpp"
#include "rp2040/uart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using Boot = Clock<ClockSource::pll, 125'000'000>;
using R12 = Clock<ClockSource::crystal, 12'000'000>;
using R48 = Clock<ClockSource::pll, 48'000'000>;
using R100 = Clock<ClockSource::pll, 100'000'000>;
using R133 = Clock<ClockSource::pll, 133'000'000>;
using X125 = Clock<ClockSource::pll, 125'000'000, 12'000'000, PeriSource::crystal>;
using X48 = Clock<ClockSource::pll, 48'000'000, 12'000'000, PeriSource::crystal>;
constexpr Boot clock;
using P = Rp2040Platform<>;

constexpr UartPins console_pins{
    .tx = {0, PinFunction::uart},
    .rx = {1, PinFunction::uart},
};
using Serial = Uart<0, console_pins>;
constexpr Serial serial;


TestBench<Serial> bench;

/// The ruler every wait and span here is read on (util/test_wait.hpp):
/// the system timer's microsecond count (rp2040/timer.hpp): one bus read,
/// legal in any context, which a clk_sys change does not move.
struct Ruler {
    static uint32_t now() { return Timer::now_low(); }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
static_assert(brio::CycleRuler<Ruler>);

/// Let the console's last byte leave the wire (util/test_wait.hpp), within
/// 200 ms; false when it did not - a wedged console.
[[nodiscard]] bool console_drain() { return brio::console_drain<Ruler, Serial>(); }

/// Within `permille` per mille of `expected`.
bool near(uint32_t value, uint32_t expected, uint32_t permille) {
    const uint32_t tolerance = static_cast<uint32_t>(
        (static_cast<uint64_t>(expected) * permille) / 1000u);
    return value + tolerance >= expected && value <= expected + tolerance;
}

const char* source_name(CountSource s) {
    switch (s) {
        case CountSource::xosc: return "xosc";
        case CountSource::clk_ref: return "clk_ref";
        case CountSource::pll_sys: return "pll_sys";
        case CountSource::clk_sys: return "clk_sys";
        case CountSource::clk_peri: return "clk_peri";
        case CountSource::rosc: return "rosc";
        case CountSource::gpin0: return "gpin0";
        default: return "?";
    }
}

/// Count `what`, print it, and say whether it sits within `permille` of
/// `expected` (0 expected = print only, no verdict).
bool count(const char* label, CountSource what, uint32_t expected, uint32_t permille = 1) {
    const std::optional<uint32_t> hz = Boot::count_hz(what);
    if (!hz) {
        print(serial, "  ", label, " ", source_name(what), ": DEAD (STATUS.DIED)", crlf);
        if (expected != 0u) {
            bench.verdict(label, " counts", false);
        }
        return false;
    }
    print(serial, "  ", label, " ", source_name(what), " = ", *hz, " Hz");
    if (expected == 0u) {
        print(serial, crlf);
        return true;
    }
    print(serial, " (", expected, " claimed)", crlf);
    const bool ok = near(*hz, expected, permille);
    bench.verdict(label, " counts within tolerance of the claim", ok);
    return ok;
}

/// The console re-divided for a rate the letter is about to set by hand:
/// what it queued drained first - it was meant for the old rate - then the
/// divisor for the next (commit(), which waits for nothing).
void retune(uint32_t pclk_hz) {
    (void)brio::console_drain<Ruler, Serial>();
    Serial::commit(pclk_hz);
}

/// The switch discipline (the file header): the console re-divided for
/// the rate to come, the switch timed, the ticker committed. False, and
/// the board back at the boot rate, when init() failed.
template <typename C>
bool switch_to(C, const char* name, uint32_t* took_us = nullptr) {
    retune(C::pclk_hz);
    const uint32_t t0 = Ruler::now();
    const bool ok = C::init();
    const uint32_t took = Ruler::now() - t0;
    if (!ok) {
        retune(Boot::pclk_hz);
        (void)Boot::init();
        Ticker::commit(Boot::hz);
        print(serial, "  switch to ", name, " FAILED after ", took, " us: back at the boot rate",
              crlf);
        return false;
    }
    Ticker::commit(C::hz);
    if (took_us != nullptr) {
        *took_us = took;
    }
    return true;
}

// -----------------------------------------------------------------------------
void ta_boot() {
    print(serial, "  XOSC: ", Xosc::enabled() ? "ENABLED " : "off ", Xosc::stable() ? "STABLE" : "unstable",
          " delay=", Xosc::startup_delay(), " (", Boot::startup_delay, " written)", crlf);
    bench.verdict("the crystal is enabled and stable at the startup delay init() wrote",
                  Xosc::enabled() && Xosc::stable() && Xosc::startup_delay() == Boot::startup_delay);
    const PllConfig cfg = PllSys::config();
    print(serial, "  PLL_SYS: ", PllSys::locked() ? "LOCKED" : "unlocked", " refdiv=", cfg.refdiv,
          " fbdiv=", cfg.fbdiv, " postdiv=", cfg.postdiv1, "x", cfg.postdiv2, " (", Boot::pll.fbdiv,
          " / ", Boot::pll.postdiv1, " x ", Boot::pll.postdiv2, " chosen)", crlf);
    bench.verdict("the PLL is locked at the ratio pll_config_for chose",
                  PllSys::locked() && cfg == Boot::pll);
    print(serial, "  clk_sys mux: ", Clocks::sys_source() == 1u ? "aux" : "clk_ref", " div=",
          Clocks::sys_divider(), "; clk_peri: ", Clocks::peri_enabled() ? "enabled" : "OFF",
          " on ", Clocks::peri_source() == PeriAux::clk_sys ? "clk_sys" : "another source", crlf);
    bench.verdict("clk_sys is on its aux (the PLL) undivided and clk_peri is enabled on clk_sys",
                  Clocks::sys_source() == 1u && Clocks::sys_divider() == 1u &&
                      Clocks::peri_enabled() && Clocks::peri_source() == PeriAux::clk_sys);
    bench.verdict("the ring oscillator is still running (the resus circuit's and the "
                  "bootrom's clock)",
                  Rosc::running());

    count("the crystal", CountSource::xosc, Boot::xtal_hz);
    count("clk_ref", CountSource::clk_ref, Boot::xtal_hz);
    count("the PLL", CountSource::pll_sys, Boot::hz);
    count("clk_sys", CountSource::clk_sys, Boot::hz);
    count("clk_peri", CountSource::clk_peri, Boot::pclk_hz);
    count("the ring oscillator", CountSource::rosc, 0);
}

// -----------------------------------------------------------------------------
void tb_crystal() {
    uint32_t down = 0;
    uint32_t up = 0;
    if (!switch_to(R12{}, "the crystal alone", &down)) {
        bench.verdict("Clock<crystal, 12 MHz>::init()", false);
        return;
    }
    print(serial, "  at 12 MHz on the crystal: the switch took ", down, " us", crlf);
    bench.verdict("Clock<crystal>::init() leaves clk_sys on clk_ref (the glitchless mux, "
                  "no aux)",
                  Clocks::sys_source() == 0u);
    count("clk_sys on the crystal", CountSource::clk_sys, R12::hz);
    count("clk_peri following it", CountSource::clk_peri, R12::pclk_hz);
    bench.verdict("the PLL is no longer what clk_sys runs on, and stays locked (nothing "
                  "stopped it)",
                  PllSys::locked());

    if (!switch_to(Boot{}, "the PLL at 125 MHz", &up)) {
        bench.verdict("back to the PLL", false);
        return;
    }
    print(serial, "  back at 125 MHz: the switch took ", up, " us", crlf);
    count("clk_sys back on the PLL", CountSource::clk_sys, Boot::hz);
    bench.verdict("both switches took under a millisecond (the crystal was kept, "
                  "not restarted)",
                  down < 1000u && up < 1000u);
}

// -----------------------------------------------------------------------------
template <typename C>
void pll_rate(C c, const char* name) {
    uint32_t took = 0;
    if (!switch_to(c, name, &took)) {
        bench.verdict(name, false);
        return;
    }
    const PllConfig cfg = PllSys::config();
    print(serial, "  ", name, ": fbdiv=", cfg.fbdiv, " postdiv=", cfg.postdiv1, "x", cfg.postdiv2,
          " (VCO ", static_cast<uint32_t>(C::xtal_hz / 1'000'000u) * C::pll.fbdiv, " MHz), the switch took ",
          took, " us", crlf);
    bench.verdict(name, ": locked at pll_config_for's ratio", PllSys::locked() && cfg == C::pll);
    count(name, CountSource::pll_sys, C::hz);
    count(name, CountSource::clk_sys, C::hz);
}

void tc_rates() {
    pll_rate(R48{}, "48 MHz");
    pll_rate(R100{}, "100 MHz");
    pll_rate(R133{}, "133 MHz (the ceiling)");
    if (!switch_to(Boot{}, "125 MHz")) {
        bench.verdict("back to 125 MHz", false);
        return;
    }
    count("back at 125 MHz", CountSource::clk_sys, Boot::hz);
}

// -----------------------------------------------------------------------------
void td_peri() {
    if (!switch_to(X125{}, "125 MHz with clk_peri on the crystal")) {
        bench.verdict("PeriSource::crystal", false);
        return;
    }
    print(serial, "  the console now divides 12 MHz (", X125::pclk_hz, " Hz claimed for clk_peri)",
          crlf);
    bench.verdict("clk_peri is on the crystal", Clocks::peri_source() == PeriAux::xosc);
    count("clk_peri on the crystal", CountSource::clk_peri, X125::pclk_hz);
    count("clk_sys meanwhile", CountSource::clk_sys, X125::hz);

    // clk_sys moves; the UART is NOT touched (pclk_hz is the same). The
    // drain keeps a line whole across the switch; its answer is dropped,
    // since a wedged console costs only its own lines and the switch's
    // time is printed, not judged.
    (void)console_drain();
    const uint32_t t0 = Ruler::now();
    const bool ok = X48::init();
    const uint32_t took = Ruler::now() - t0;
    Ticker::commit(X48::hz);
    print(serial, "  clk_sys moved to 48 MHz in ", took, " us with the UART untouched - this "
          "line is the proof", crlf);
    bench.verdict("Clock<pll, 48 MHz, crystal-fed clk_peri>::init() switched", ok);
    count("clk_peri, unchanged", CountSource::clk_peri, X48::pclk_hz);
    count("clk_sys at 48", CountSource::clk_sys, X48::hz);

    (void)console_drain();   // as above
    const bool back = X125::init();
    Ticker::commit(X125::hz);
    print(serial, "  and back to 125 MHz, the UART still untouched", crlf);
    bench.verdict("back at 125 MHz on the crystal-fed clk_peri", back);
    count("clk_sys at 125", CountSource::clk_sys, X125::hz);

    if (!switch_to(Boot{}, "the boot clock")) {
        bench.verdict("back to clk_peri on clk_sys", false);
        return;
    }
    bench.verdict("clk_peri back on clk_sys", Clocks::peri_source() == PeriAux::clk_sys);
}

// -----------------------------------------------------------------------------
template <typename C>
void delay_at(C c, const char* name) {
    if (!switch_to(c, name)) {
        bench.verdict(name, false);
        return;
    }
    (void)delay_us(c, 5);   // the cold call, spent
    const uint32_t t0 = Ruler::now();
    const bool long_ok = delay_us(c, 900);
    const uint32_t took = Ruler::now() - t0;
    const uint32_t s0 = Ruler::now();
    const bool short_ok = delay_us(c, 100);
    const uint32_t short_took = Ruler::now() - s0;
    // The bracket's overhead: two timer reads and the calls, about 500
    // CPU cycles, at this rate's price plus the timer's 1 us grain.
    const uint32_t overhead_us = 500'000'000u / C::hz + 1u;
    print(serial, "  at ", name, ": delay_us(900) took ", took, " us, delay_us(100) took ",
          short_took, " us (", overhead_us, " us of bracket allowed)", crlf);
    bench.verdict(name, ": 900 us at least, and the bracket's overhead at most over",
                  long_ok && took >= 900u && took <= 900u + overhead_us);
    bench.verdict(name, ": 100 us at least, the same bracket",
                  short_ok && short_took >= 100u && short_took <= 100u + overhead_us);
    bench.verdict(name, ": a whole tick (1000 us) is refused", !delay_us(c, 1000));
}

void te_delay() {
    delay_at(R12{}, "12 MHz");
    delay_at(R48{}, "48 MHz");
    delay_at(R100{}, "100 MHz");
    delay_at(Boot{}, "125 MHz");
    delay_at(R133{}, "133 MHz");
    if (!switch_to(Boot{}, "125 MHz")) {
        bench.verdict("back to 125 MHz", false);
    }
}

// -----------------------------------------------------------------------------
template <typename C>
void ticker_at(C c, const char* name) {
    if (!switch_to(c, name)) {
        bench.verdict(name, false);
        return;
    }
    // The window opens on a quiet console: a transmit interrupt inside it
    // would move the tick handler's entry at either edge.
    if (!console_drain()) {
        bench.verdict(name, ": the console fell quiet before the window", false);
        return;
    }
    // Both edges are waited on the timer, which this rate does not move: a
    // tick within 2 ms (a period is 1 ms), the hundredth within 200 ms. A
    // ticker that stopped is a time-out and a failed verdict, not a hang.
    const uint32_t t0 = Ticker::ticks();
    const bool edge = brio::wait_until<Ruler>([t0] { return Ticker::ticks() != t0; }, 2'000u);
    const uint32_t u0 = Ruler::now();
    const uint32_t t1 = Ticker::ticks();
    const bool hundred = brio::wait_until<Ruler>([t1] { return Ticker::ticks() - t1 >= 100u; }, 200'000u);
    const uint32_t span = Ruler::now() - u0;
    print(serial, "  at ", name, ": 100 ticks spanned ", span, " us", edge && hundred ? "" : " (the ticker STOPPED)",
          crlf);
    bench.verdict(name, ": the rebased ticker keeps 1 ms per tick within 0.1 %",
                  edge && hundred && near(span, 100'000u, 1));
}

void tf_ticker() {
    ticker_at(R12{}, "12 MHz");
    ticker_at(R48{}, "48 MHz");
    ticker_at(R133{}, "133 MHz");
    if (!switch_to(Boot{}, "125 MHz")) {
        bench.verdict("back to 125 MHz", false);
        return;
    }
    ticker_at(Boot{}, "125 MHz");
}

// -----------------------------------------------------------------------------
void tg_rosc() {
    const std::optional<uint32_t> before = Boot::count_hz(CountSource::rosc);
    print(serial, "  the ring oscillator: ", before ? *before : 0u, " Hz", crlf);
    bench.verdict("the ring oscillator counts somewhere in its range (1..12 MHz at the "
                  "reset settings)",
                  before && *before >= 1'000'000u && *before <= 12'000'000u);
    Rosc::stop();
    print(serial, "  stopped: ", Rosc::running() ? "still ENABLED" : "ENABLED clear", crlf);
    bench.verdict("Rosc::stop() clears ENABLED", !Rosc::running());
    const std::optional<uint32_t> dead = Boot::count_hz(CountSource::rosc, 10);
    print(serial, "  the counter on the stopped oscillator: ",
          dead ? "a count of " : "DEAD (STATUS.DIED)", dead ? *dead : 0u, dead ? " Hz" : "", crlf);
    bench.verdict("the counter reports a stopped source dead or under 1 kHz",
                  !dead || *dead < 1000u);
    const bool restarted = Rosc::start();
    const std::optional<uint32_t> after = Boot::count_hz(CountSource::rosc);
    print(serial, "  restarted: ", restarted ? "STABLE" : "not stable", ", ", after ? *after : 0u,
          " Hz", crlf);
    bench.verdict("Rosc::start() brings it back stable", restarted && Rosc::running());
    bench.verdict("and it counts within 20 % of before", before && after &&
                                                          near(*after, *before, 200));
}

// -----------------------------------------------------------------------------
void th_divider_and_refusal() {
    if (!switch_to(X125{}, "125 MHz with clk_peri on the crystal")) {
        bench.verdict("PeriSource::crystal", false);
        return;
    }
    (void)console_drain();   // a wedged console costs only its own lines
    Clocks::sys_divider(2);
    Ticker::commit(X125::hz / 2u);
    print(serial, "  clk_sys divided by 2 under a crystal-fed console: this line is the proof",
          crlf);
    count("clk_sys / 2", CountSource::clk_sys, X125::hz / 2u);
    count("clk_peri meanwhile", CountSource::clk_peri, X125::pclk_hz);
    Clocks::sys_divider(1);
    Ticker::commit(X125::hz);
    count("clk_sys undivided again", CountSource::clk_sys, X125::hz);

    // The PLL asked for the impossible, with clk_sys parked on clk_ref
    // (the crystal, 12 MHz) so nothing runs on the PLL meanwhile.
    (void)console_drain();   // as above
    const bool parked = Clocks::sys_from_ref();
    Ticker::commit(X125::xtal_hz);
    bench.verdict("clk_sys parks on clk_ref", parked);
    const PllConfig low_vco{.refdiv = 1, .fbdiv = 16, .postdiv1 = 7, .postdiv2 = 7};   // 192 MHz VCO
    const uint32_t t0 = Ruler::now();
    const bool locked = PllSys::init(low_vco);
    const uint32_t took = Ruler::now() - t0;
    print(serial, "  the PLL at a 192 MHz VCO (below the 750 MHz floor): LOCK ",
          locked ? "ROSE" : "did not rise", " in ", took, " us (printed, not judged: the "
          "datasheet promises nothing outside the range)", crlf);

    const bool restored = switch_to(Boot{}, "the boot clock");
    bench.verdict("the boot clock restored after the parking and the refusal", restored);
    count("clk_sys restored", CountSource::clk_sys, Boot::hz);
    bench.verdict("clk_peri back on clk_sys", Clocks::peri_source() == PeriAux::clk_sys);
}

// -----------------------------------------------------------------------------
void to_output() {
    const bool ok = ClockOut<0>::init(GpoutSource::xosc, 12);
    print(serial, "  GPOUT0 on GP", ClockOut<0>::pin, ": the crystal / 12 = 1 MHz, ",
          ClockOut<0>::enabled() ? "ENABLED" : "off", " - left running for the other board's p",
          crlf);
    bench.verdict("ClockOut<0>::init(xosc, 12) enabled the generator", ok && ClockOut<0>::enabled());
    bench.verdict("GP21 is on the clock function",
                  Pin<ClockOut<0>::pin>::function() == PinFunction::clock);
    bench.verdict("a zero divider is refused", !ClockOut<1>::init(GpoutSource::xosc, 0));
}

/// This board's own GPOUT0 off before GP20 is counted. Letter o leaves it
/// running on GP21, the pad beside GP20, and its wire runs beside this
/// one: with both boards' outputs on, 7 counts of 16 on the WeAct pair
/// read about 1 % high (1008000 to 1010875 Hz), and 16 of 16 were exact
/// with one output alone. Every count of the far output has one driver
/// on the two wires.
void quiet_own_output() {
    if (ClockOut<0>::enabled()) {
        ClockOut<0>::stop();
        print(serial, "  GPOUT0 stopped first: the output beside GP20 is quiet while it counts", crlf);
    }
}

void tp_input() {
    quiet_own_output();
    ClockIn<0>::init();
    const std::optional<uint32_t> hz = Boot::count_hz(ClockIn<0>::count_source);
    if (!hz) {
        print(serial, "  GPIN0 on GP", ClockIn<0>::pin, ": DEAD - nothing on the wire (the other "
              "board's o not run, or the link not wired)", crlf);
        bench.verdict("the other board's crystal arrives on GP20", false);
        ClockIn<0>::release();
        return;
    }
    // The count is other_crystal / 12 in this crystal's units: the ratio.
    print(serial, "  GPIN0 on GP", ClockIn<0>::pin, " = ", *hz, " Hz = the other board's crystal "
          "/ 12, counted against this board's crystal", crlf);
    bench.verdict("the other board's crystal arrives on GP20 within 0.1 % of 1 MHz (the "
                  "ratio of the two crystals)",
                  near(*hz, 1'000'000u, 1));
    ClockIn<0>::release();
}

// -----------------------------------------------------------------------------
// r - the partner's clock output measured: its frequency and its duty
// -----------------------------------------------------------------------------

/// THE DUTY METER: PIO0's machine 0 samples GP20 - a PIO reads any pad
/// whoever owns it (2.19.2), here the clock input's - with one IN a cycle
/// at clk_sys / 2 (62.5 MHz), autopushed 32 at a time into the joined
/// receive FIFO; the core counts the ones. Sampled asynchronously against
/// a signal off another crystal, the phases cover the period evenly: at
/// the slowest signal here (960 kHz, 65 samples a period) the mean of
/// 2048 words resolves the duty to well under one per cent.
constexpr PioProgram<1> sample_program = [] {
    PioProgram<1> p{};
    p.code = {pio_in(PioIn::pins, 1)};
    return p;
}();
using Sampler = PioSm<0, 0>;
uint32_t sample_words[2048];

/// The duty in tenths of a per cent over 2048 words of samples.
uint32_t measure_duty() {
    Sampler::enable(false);
    while (!Sampler::rx_empty()) {
        (void)Sampler::pop();
    }
    Sampler::restart();
    Sampler::enable(true);
    uint32_t n = 0;
    const uint32_t t0 = Ruler::now();
    while (n < 2048u && Ruler::now() - t0 < 20'000u) {
        if (!Sampler::rx_empty()) {
            sample_words[n++] = Sampler::pop();
        }
    }
    Sampler::enable(false);
    uint64_t ones = 0;
    for (uint32_t i = 0; i < n; ++i) {
        ones += static_cast<uint32_t>(std::popcount(sample_words[i]));
    }
    return n == 0u ? 0u : static_cast<uint32_t>(ones * 1000u / (static_cast<uint64_t>(n) * 32u));
}

/// THE PARTNER'S CLOCK OUTPUT MEASURED (by name, the RP2350B running its
/// clock suite's `s` within the window): GP20 carries its GPOUT0, which
/// steps through six settings of two seconds each - the crystal / 12, a
/// FRACTIONAL / 12.5, and the odd divisors 3 and 7 without duty
/// correction, 5 and 9 with it. For sixteen seconds this end counts the
/// frequency (the counter against this board's crystal, 32 ms an interval)
/// and samples the duty; each reading is filed under the setting whose
/// frequency it matches. THE BOUNDS: a frequency within 100 ppm (two
/// crystals of 50 ppm each) and the counter's 31.25 Hz step of the
/// partner's crystal / divisor; a duty within 3 points of the expected:
/// the sampling's resolution under 1, a few nanoseconds of rise-against-
/// fall asymmetry on the wire under 1 at 4 MHz, and the rest margin. The
/// expected duty: half for the even divisor and under correction; a third
/// at 3 (8.1.3.4's example) and (n - 1) / 2n at 7 without it.
void tr_partner_output() {
    struct Setting {
        const char* name;
        uint32_t hz;          // the partner's 12 MHz over the divisor
        uint16_t duty;        // permille; 0 = printed, not judged
        uint16_t seen = 0;
        uint32_t duty_sum = 0;
        uint16_t duty_min = 1000;
        uint16_t duty_max = 0;
        uint32_t hz_min = 0xFFFFFFFFu;
        uint32_t hz_max = 0;
    };
    Setting set[6] = {
        {"/12", 1'000'000u, 500},
        {"/12.5 (fractional)", 960'000u, 0},
        {"/3, no correction", 4'000'000u, 333},
        {"/5, duty corrected", 2'400'000u, 500},
        {"/7, no correction", 1'714'286u, 429},
        {"/9, duty corrected", 1'333'333u, 500},
    };
    quiet_own_output();
    ClockIn<0>::init();
    (void)Pio<0>::reset();
    const bool loaded = Pio<0>::load(sample_program, 0);
    PioSmConfig c{};
    c.clock = {2, 0};
    c.in_base = ClockIn<0>::pin;
    c.autopush = true;
    c.push_threshold = 32;
    c.fifo_join = PioFifoJoin::rx;
    const bool sm_ok = loaded && Sampler::init(sample_program, 0, c);
    print(serial, "  sixteen seconds of GP20 (start the partner's s now)", crlf);
    uint16_t unknown = 0;
    uint16_t dead = 0;
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < 16'000'000u) {
        // The duty sampled on both sides of the count: a reading is filed
        // only when the two agree within a point - a setting changed (or
        // the output stopped) inside the 32 ms of the count otherwise
        // files one setting's frequency with the next one's duty.
        const uint32_t before = measure_duty();
        const std::optional<uint32_t> hz = Boot::count_hz(ClockIn<0>::count_source);
        const uint32_t duty = measure_duty();
        if (!hz || *hz == 0u) {
            ++dead;
            continue;
        }
        if (before + 10u < duty || duty + 10u < before) {
            ++unknown;
            continue;
        }
        bool filed = false;
        for (Setting& st : set) {
            const uint32_t tol = st.hz / 10'000u + 32u;
            if (*hz + tol >= st.hz && *hz <= st.hz + tol) {
                ++st.seen;
                st.duty_sum += duty;
                st.duty_min = duty < st.duty_min ? static_cast<uint16_t>(duty) : st.duty_min;
                st.duty_max = duty > st.duty_max ? static_cast<uint16_t>(duty) : st.duty_max;
                st.hz_min = *hz < st.hz_min ? *hz : st.hz_min;
                st.hz_max = *hz > st.hz_max ? *hz : st.hz_max;
                filed = true;
            }
        }
        unknown = static_cast<uint16_t>(unknown + (filed ? 0u : 1u));
    }
    (void)Pio<0>::reset();
    ClockIn<0>::release();
    uint8_t heard = 0;
    uint8_t duty_ok = 0;
    uint8_t judged = 0;
    for (const Setting& st : set) {
        const uint32_t mean = st.seen != 0u ? st.duty_sum / st.seen : 0u;
        print(serial, "  ", st.name, ": ", st.seen, " readings, ", st.hz_min == 0xFFFFFFFFu ? 0u : st.hz_min, " to ",
              st.hz_max, " Hz (", st.hz, "), duty ", mean, " permille (", st.duty_min, " to ", st.duty_max, ")",
              st.duty != 0u ? "" : " - printed", crlf);
        heard = static_cast<uint8_t>(heard + (st.seen >= 5u ? 1u : 0u));
        if (st.duty != 0u) {
            ++judged;
            const bool ok = st.seen >= 5u && st.duty_min + 30u >= st.duty && st.duty_max <= st.duty + 30u;
            duty_ok = static_cast<uint8_t>(duty_ok + (ok ? 1u : 0u));
        }
    }
    print(serial, "  readings matching no setting or straddling a change: ", unknown, ", with nothing on the wire: ",
          dead, crlf);
    bench.verdict("the duty meter is up: PIO0's machine sampling GP20", sm_ok);
    bench.verdict("THE PARTNER'S CLOCK OUTPUT, ITS FRACTION COUNTED: every one of the six settings heard at its "
                  "frequency - the crystal over 12, 12.5, 3, 5, 7 and 9 - within 100 ppm and the counter's step",
                  heard == 6u);
    bench.verdict("AND ITS DUTY: half at the even divisor and wherever the correction is on (5 and 9), a third at 3 "
                  "and three sevenths at 7 without it, each within three points",
                  judged == 5u && duty_ok == 5u);
}

void banner() {
    print(serial, crlf, "test_rp2040_clock - the RP2040 clock tree (datasheet 2.15-2.18), boot clk=",
          Boot::hz, " Hz on the PLL, crystal ", Boot::xtal_hz, " Hz", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void isr_uart0() { (void)Serial::isr(); }
extern "C" void isr_systick() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = Boot::init();
    const bool timer_ok = brio::Timer::init(clock);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the boot rate, the tree as init() left it, every clock counted", ta_boot);
    bench.letter('b', "the crystal alone and back", tb_crystal);
    bench.letter('c', "the other PLL rates: 48, 100, 133 MHz", tc_rates);
    bench.letter('d', "clk_peri on the crystal while clk_sys moves", td_peri);
    bench.letter('e', "delay_us at every rate", te_delay);
    bench.letter('f', "the ticker rebased across rates", tf_ticker);
    bench.letter('g', "the ring oscillator stopped and restarted", tg_rosc);
    bench.letter('h', "the divider under a crystal-fed console; the PLL refused", th_divider_and_refusal);
    bench.letter('o', "GPOUT0 on GP21 = the crystal / 12, left running", to_output, false);
    bench.letter('p', "GPIN0 on GP20 counted: the other board's crystal", tp_input, false);
    bench.letter('r', "the partner's clock output measured: frequency and duty", tr_partner_output, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL125" : "FAILED",
                    " timer=", timer_ok ? "1us" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", brio::crlf);
        banner();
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
        bench.prompt();
    }
}
