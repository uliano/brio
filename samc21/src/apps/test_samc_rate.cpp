// test_samc_rate - the main clock at rates other than 48 MHz, and a
// SysTick ticker at a rate other than 1000 Hz (samc21/clock.hpp's Clock,
// cortexm/ticker.hpp's BasicTicker, cortexm/delay.hpp's delay_us).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The board's 24 MHz crystal on PA14/PA15 is the scale
// (docs/boards/samc21j.md); every other clock is inside the chip.
//
// WHAT IS IN DOUBT. `Clock<internal, hz>` makes any rate of 48 MHz
// divided by 1..16 with the OSC48M output divider alone, and orders the
// flash wait states around the change (27.5.2: before a rise, after a
// fall); `BasicTicker<tps>` programs SysTick's reload to hz / tps - 1;
// `delay_us` counts that period's cycles and refuses a wait of a whole
// period. Only 48 MHz and 1000 Hz had run. Each letter moves the main
// clock from 48 MHz to the rate under test AT RUN TIME and back - the
// clock task's init() at the other rate, every driver of this image
// (the console, the ticker) brought up again on the new clock type, as a
// program built for that rate would - so the wait states are crossed in
// both directions:
//   a  8 MHz (OSC48M / 6, no wait state)
//   b  16 MHz (OSC48M / 3, no wait state)
// At each rate: the divider and the wait states read back; the CPU's
// clock measured against the crystal by the frequency meter, as a ratio
// to the same measurement at 48 MHz before and after (the divider is
// exact, so the ratio is the verdict and the oscillator's own error
// cancels); the 1000 Hz ticker's period and the 125 Hz ticker's counted
// in CPU cycles by a TC on the CPU's own generator (exact by
// construction: a reload off by one is N cycles over N ticks); the
// 125 Hz ticker's millis() moving 8 a tick; delay_us served at least
// its cycles, and refused at one period of the 1000 Hz ticker and served
// under the 125 Hz one. The console runs at 115200 at every rate: a
// wrong baud at the rate loses the letter's lines, which the judge sees.
//
// THE INSTRUMENTS. The crystal through generator 2 drives TC2+TC3 as a
// 32-bit counter, the ruler of every wait here (24 MHz whatever the CPU
// runs at); the crystal / 250 through generator 5 is the frequency
// meter's reference (96 kHz: a 48 MHz measurand counts 127500 at REFNUM
// 255, 8 ppm a step; 8 MHz counts 21250). TC0+TC1 count generator 0, the
// CPU's clock, at every rate.
//
// build: boards = c21j
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "samc21/clock.hpp"
#include "samc21/freqm.hpp"
#include "samc21/nvm.hpp"
#include "samc21/pin.hpp"
#include "samc21/sercom.hpp"
#include "samc21/tc.hpp"
#include "samc21/ticker.hpp"
#include "cortexm/delay.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPads console_pads{
    .tx = SercomPad::pad0,
    .rx = SercomPad::pad1,
    .tx_pin = {'B', 30, PinFunction::d},
    .rx_pin = {'B', 31, PinFunction::d},
};
using Serial = Uart<5, console_pads>;
constexpr Serial serial;

TestBench<Serial> bench;

using Slow = BasicTicker<125>;

// The arithmetic the letters put on silicon, checked here once.
static_assert(Clock<ClockSource::internal, 8'000'000>::divider == 6);
static_assert(Clock<ClockSource::internal, 16'000'000>::divider == 3);
static_assert(FlashWaitStates::for_hz(8'000'000) == 0 && FlashWaitStates::for_hz(16'000'000) == 0 &&
              FlashWaitStates::for_hz(48'000'000) == 2);
// The 125 Hz ticker's reload fits SysTick's 24 bits at every rate here:
// 48 MHz / 125 = 384000 cycles a period, under 2^24.
static_assert(48'000'000UL / 125u <= SysTick_LOAD_RELOAD_Msk + 1u);

// ---------------------------------------------------------------------------
// The instruments
// ---------------------------------------------------------------------------

constexpr uint32_t crystal_hz = 24'000'000UL;
constexpr uint8_t gen_ruler = 2;   ///< the crystal, undivided
constexpr uint8_t gen_xtal = 5;    ///< the crystal / 250, the meter's reference
constexpr uint32_t xtal_div = 250;
constexpr uint8_t refnum_full = 255;

using CrystalTc = Tc<2>;   ///< TC2+TC3: the ruler, on the crystal
using CycleTc = Tc<0>;     ///< TC0+TC1: generator 0's cycles, the CPU's clock

/// The ruler of this suite's waits (util/test_wait.hpp): the crystal's
/// counter, whose rate does not move with the CPU's.
struct Ruler {
    static uint32_t now() { return CrystalTc::count32(); }
    static constexpr uint32_t hz() { return crystal_hz; }
};

bool instruments_ok = false;

bool instruments_up() {
    if (!Xosc::init(XoscConfig{.hz = crystal_hz, .startup = 4, .on_demand = false})) return false;
    if (!Gclk<gen_ruler>::configure(GclkConfig{.source = GclkSource::xosc})) return false;
    if (!Gclk<gen_xtal>::configure(GclkConfig{.source = GclkSource::xosc, .div = xtal_div})) return false;
    (void)CrystalTc::enable(false);
    if (!CrystalTc::init(gen_ruler)) return false;
    if (!CrystalTc::configure(TcConfig{.mode = TcMode::count32, .prescaler = TcPrescaler::div1})) return false;
    if (!CrystalTc::enable(true)) return false;
    (void)CycleTc::enable(false);
    if (!CycleTc::init(0)) return false;
    if (!CycleTc::configure(TcConfig{.mode = TcMode::count32, .prescaler = TcPrescaler::div1})) return false;
    return CycleTc::enable(true);
}

/// Generator 0 against the crystal's 96 kHz: the RAW COUNT, measured
/// periods per 255 reference periods (test_samc_clock's instrument).
std::optional<uint32_t> measure_cpu() {
    const FreqmConfig cfg{
        .measured_generator = 0,
        .reference_generator = gen_xtal,
        .refnum = refnum_full,
    };
    if (!Freqm::init(cfg)) {
        return std::nullopt;
    }
    const auto count = Freqm::measure();
    Freqm::release();
    if (!count || *count == 0u) {
        return std::nullopt;
    }
    return count;
}

/// The count's distance from nominal, in ppm, for the print.
uint32_t ppm_off(uint32_t got, uint32_t want) {
    const uint64_t d = got > want ? got - want : want - got;
    return static_cast<uint32_t>((d * 1'000'000ULL) / want);
}

constexpr uint32_t expect_count(uint32_t hz) {
    return static_cast<uint32_t>((static_cast<uint64_t>(hz) * refnum_full) / (crystal_hz / xtal_div));
}

/// Which ticker the SysTick vector serves.
volatile bool slow_live = false;

/**
 * A SNAPSHOT of ticker T against generator 0's cycles, interrupts masked:
 * SysTick's VAL, its pending flag and T's tick count, then TC0+TC1's count.
 * A reload SysTick took whose interrupt the mask holds off is counted here
 * (the flag up with VAL past half the period: the reload came before the
 * read; up with VAL low: the read came first). The position is computed
 * with the period the rate OWES, hz / tps, so a span of snapshots is
 * compared with what the ticker must be, not with what LOAD says. The masked
 * window is one synchronized TC read, some 300 cycles (tc.md), under every
 * period here (8000 cycles and more).
 */
struct Snap {
    uint32_t ticks;
    uint32_t pos;
    uint32_t cyc;
    uint32_t millis;
};
template <typename T>
Snap snap(uint32_t period) {
    __disable_irq();
    const uint32_t v = SysTick->VAL;
    const bool pend = (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u;
    uint32_t t = T::ticks();
    const uint32_t m = T::millis();
    if (pend && v > period / 2u) {
        ++t;
    }
    const uint32_t c = CycleTc::count32();
    __enable_irq();
    return Snap{t, period - 1u - v, c, m};
}

/// Two snapshots `ms` apart on the crystal ruler: the ticks between them,
/// what SysTick says they cost at the owed period, and what TC0+TC1 counted.
struct Span {
    uint32_t ticks = 0;
    uint32_t systick = 0;
    uint32_t counted = 0;
    uint32_t millis = 0;
};
template <typename T>
Span span_over(uint32_t ms, uint32_t period) {
    const Snap a = snap<T>(period);
    brio::spin_us<Ruler>(ms * 1000u);
    const Snap b = snap<T>(period);
    Span r{};
    r.ticks = b.ticks - a.ticks;
    r.systick = r.ticks * period + b.pos - a.pos;
    r.counted = b.cyc - a.cyc;
    r.millis = b.millis - a.millis;
    return r;
}

/// One delay_us call timed in generator 0's cycles.
struct Delay {
    bool served = false;
    uint32_t cycles = 0;
};
template <typename C>
Delay timed_delay(C c, uint32_t us) {
    Delay d{};
    const uint32_t c0 = CycleTc::count32();
    d.served = delay_us(c, us);
    d.cycles = CycleTc::count32() - c0;
    return d;
}

/// The console drained before a clock move (its interrupts would land in
/// the spans, and a byte in flight would change rate mid-frame).
bool console_drain() { return brio::console_drain<Ruler, Serial>(); }

/**
 * THE BOUNDS, derived.
 *
 * TICKER SPANS: SysTick and TC0+TC1 count the same clock, generator 0, so a
 * span's cycles by SysTick at the owed period, hz / tps, and by the TC are
 * the same number when the reload is hz / tps - 1 and every period raised
 * its tick. The two snapshots run the same instructions, so their fixed
 * offsets cancel; what is left is where inside its read a synchronized TC
 * count lands, 290 to 304 cycles a read at 48 MHz (tc.md), 14 cycles of
 * spread, and VAL's read beside it: 40 allowed. A lost or an extra tick
 * moves the span by a whole period (8000 cycles at the least), a reload off
 * by one by one cycle a tick - 1000 or more over the second each span takes.
 *
 * THE RATIO: the frequency meter's count is floor(f x 255 / 96 kHz), within
 * one count of its value, and OSC48M wanders between the readings a few
 * seconds apart - its spread across fourteen runs of test_samc_clock was
 * 1500 to 4000 ppm. So the count at 48 MHz / d, times d, is judged within
 * 4000 ppm of the 48 MHz counts read before and after (510 counts at
 * 127500): the whole run-to-run spread, and still 35 times under what a
 * divider off by one moves it (1 / 7 or more, 14 %).
 *
 * DELAYS: delay_us serves AT LEAST us x ceil(hz / 1 MHz) cycles; the
 * upper side is the call's own overhead and is printed, not judged.
 */
constexpr uint32_t span_slack = 40;
constexpr uint32_t ratio_ppm = 4000;

bool span_near(const Span& s) { return s.systick + span_slack >= s.counted && s.counted + span_slack >= s.systick; }

/**
 * One rate's round trip: 48 MHz, the rate, 48 MHz.
 */
template <uint32_t rate_hz>
void round_trip() {
    using RateClock = Clock<ClockSource::internal, rate_hz>;
    constexpr RateClock rate{};
    constexpr uint32_t d = RateClock::divider;
    constexpr uint32_t p1000 = rate_hz / 1000u;
    constexpr uint32_t p125 = rate_hz / 125u;

    if (!instruments_ok) {
        bench.verdict("the crystal and the two counters came up at boot", false);
        return;
    }
    const auto before = measure_cpu();
    // The letter's title still on the wire would put its interrupts in the span.
    (void)console_drain();
    const Span base1000 = span_over<Ticker>(1000, SysClock::hz / 1000u);

    // ---- to the rate ----
    const bool drained = console_drain();
    const bool rate_up = RateClock::init();
    const bool console_up = Serial::init(rate, 115200);
    const bool ticker_up = Ticker::init(rate);
    print(serial, "  now at ", rate_hz, " Hz: OSC48M / ", Osc48m::divider(), ", flash wait states ",
          FlashWaitStates::get(), ", SysTick LOAD ", SysTick->LOAD, crlf);
    const bool div_ok = Osc48m::divider() == d;
    const bool rws_ok = FlashWaitStates::get() == FlashWaitStates::for_hz(rate_hz);
    const bool load_ok = SysTick->LOAD == p1000 - 1u;
    const auto at_rate = measure_cpu();
    (void)console_drain();
    const Span t1000 = span_over<Ticker>(1000, p1000);
    // A wait of half a period, and one of a whole period, which the cap refuses.
    const Delay half = timed_delay(rate, 500);
    const Delay whole = timed_delay(rate, 1000);

    // ---- the 125 Hz ticker at the rate ----
    slow_live = true;
    const bool slow_up = Slow::init(rate);
    const bool slow_load_ok = SysTick->LOAD == p125 - 1u;
    const Span s125 = span_over<Slow>(1000, p125);
    const Delay under_slow = timed_delay(rate, 1000);
    slow_live = false;
    const bool ticker_again = Ticker::init(rate);
    print(serial, "  the 125 Hz ticker: LOAD ", p125 - 1u, " ", slow_load_ok ? "read back" : "NOT READ BACK",
          ", ", s125.ticks, " ticks in a second of the crystal, ", s125.systick, " cycles by SysTick at the owed "
          "period against ", s125.counted, " counted, millis() moved ", s125.millis, crlf);
    print(serial, "  the 1000 Hz ticker: ", t1000.ticks, " ticks, ", t1000.systick, " cycles by SysTick against ",
          t1000.counted, " counted; delay_us(500) ", half.served ? "served" : "REFUSED", " in ", half.cycles, " cycles (at least ",
          500u * delay_rate(rate_hz).cycles_per_us, "), delay_us(1000) ", whole.served ? "SERVED" : "refused",
          " in ", whole.cycles, "; under the 125 Hz ticker delay_us(1000) ",
          under_slow.served ? "served" : "REFUSED", " in ", under_slow.cycles, crlf);

    // ---- back to 48 MHz ----
    const bool drained_back = console_drain();
    const bool back_up = SysClock::init();
    const bool console_back = Serial::init(clock, 115200);
    const bool ticker_back = Ticker::init(clock);
    const bool div_back = Osc48m::divider() == 1u;
    const bool rws_back = FlashWaitStates::get() == FlashWaitStates::for_hz(SysClock::hz);
    const auto after = measure_cpu();

    const uint32_t least48 = before && after ? (*before < *after ? *before : *after) : 0u;
    const uint32_t most48 = before && after ? (*before > *after ? *before : *after) : 0u;
    const uint32_t band = most48 * ratio_ppm / 1'000'000u + d + 1u;
    const uint32_t lo = least48 > band ? least48 - band : 0u;
    const uint32_t hi = most48 + band;
    if (before && after && at_rate) {
        print(serial, "  CPU clock against the crystal: 48 MHz counts ", *before, " and ", *after, ", at ", rate_hz,
              " Hz ", *at_rate, " (x ", d, " = ", *at_rate * d, ", band ", lo, " to ", hi, "; ",
              ppm_off(*at_rate, expect_count(rate_hz)), " ppm from nominal, OSC48M's own error)", crlf);
    }
    print(serial, "  at 48 MHz before the move: ", base1000.ticks, " ticks, ", base1000.systick,
          " cycles by SysTick against ", base1000.counted, " counted", crlf);

    bench.verdict("the move: console drained, the clock task's init() at the rate, the console and the "
                  "ticker brought up on it",
                  drained && rate_up && console_up && ticker_up);
    bench.verdict("the divider and the wait states read back for the rate, SysTick's reload hz / 1000 - 1",
                  div_ok && rws_ok && load_ok);
    bench.verdict("THE CPU RUNS AT 48 MHz / divider: the meter's count at the rate, times the divider, within "
                  "4000 ppm of the 48 MHz counts",
                  before && after && at_rate && *at_rate * d >= lo && *at_rate * d <= hi);
    // A second of the crystal is 1000 ticks within OSC48M's error (under 1 %,
    // the ratio above) and one for the snapshots' phase.
    bench.verdict("the 1000 Hz ticker at the rate: a tick each owed period, SysTick and the TC within 40 "
                  "cycles over the second",
                  t1000.ticks >= 989u && t1000.ticks <= 1011u && span_near(t1000));
    bench.verdict("delay_us at the rate: half a period served in at least its cycles, a whole period refused",
                  half.served && half.cycles >= 500u * delay_rate(rate_hz).cycles_per_us && !whole.served);
    bench.verdict("THE 125 Hz TICKER at the rate: its reload hz / 125 - 1, a tick each owed period within 40 "
                  "cycles over the second, millis() moving 8 a tick",
                  slow_up && slow_load_ok && s125.ticks >= 123u && s125.ticks <= 127u && span_near(s125) &&
                      s125.millis == 8u * s125.ticks);
    bench.verdict("under the 125 Hz ticker a wait of 1000 us is served, in at least its cycles",
                  under_slow.served && under_slow.cycles >= 1000u * delay_rate(rate_hz).cycles_per_us);
    bench.verdict("and back at 48 MHz: the console and the ticker on it, OSC48M undivided, two wait states",
                  ticker_again && drained_back && back_up && console_back && ticker_back && div_back && rws_back);
    bench.verdict("the 1000 Hz ticker at 48 MHz, the control: SysTick and the TC within 40 cycles over the "
                  "second",
                  base1000.ticks >= 989u && base1000.ticks <= 1011u && span_near(base1000));
}

void ta_8mhz() { round_trip<8'000'000>(); }
void tb_16mhz() { round_trip<16'000'000>(); }

}  // namespace

extern "C" void SysTick_Handler() {
    if (slow_live) {
        Slow::tick();
    } else {
        Ticker::tick();
    }
}

extern "C" void SERCOM5_Handler() { (void)Serial::isr(); }

int main() {
    SysClock::init();
    Serial::init(clock, 115200);
    Ticker::init(clock);
    brio::enable_interrupts();
    instruments_ok = instruments_up();

    print(serial, crlf, crlf, "test_samc_rate - the main clock at 8 and 16 MHz, a 125 Hz ticker", crlf);
    print(serial, "  the crystal on PA14/PA15 the scale: ruler TC2+TC3, meter reference 96 kHz, TC0+TC1 on "
                  "the CPU's generator - ", instruments_ok ? "up" : "DOWN", crlf);

    bench.letter('a', "the main clock at 8 MHz and back: divider, wait states, tickers, delay_us", ta_8mhz);
    bench.letter('b', "the main clock at 16 MHz and back: divider, wait states, tickers, delay_us", tb_16mhz);

    bench.menu();
    bench.prompt();
    for (;;) {
        uint8_t c;
        if (!Serial::read_byte(c)) continue;
        if (c == '\r' || c == '\n') continue;
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            bench.menu();
        } else {
            bench.handle(static_cast<char>(c));
        }
        bench.prompt();
    }
}
