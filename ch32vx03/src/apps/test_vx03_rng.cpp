// test_vx03_rng - which clock runs the CH32V303's random number generator:
// the one question about the block that is the chip's and not the
// generator's. The generator itself is ST's, judged by the suite of its
// version (test_st_rng_v1).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test.
//
// THE QUESTION. Chapter 29 names PLL48CLK - the 48 MHz the PLL makes
// through USBPRE - and the class's own tree (figure 3-3) and the
// datasheet's draw SYSCLK to the TRNG. The two readings predict
// different numbers, and letter c measures them: the time from one word
// to the next in core cycles at three PLL rates (constant if SYSCLK runs
// the block, three to two to one if the 48 MHz does), the same with the
// USB prescaler moved under a running generator, and the generator on
// the bare HSI with no PLL at all. The family's table asks nothing of the
// clock tree (ch32vx03/rng.hpp) because of what this letter measures.
//
// NOTHING IS WIRED AND NOTHING WEARS. The letter moves the clock tree and
// puts it back.
//
//   c  THE CLOCK: the word time at 144, 96 and 48 MHz; the USB prescaler
//      moved under a running generator; the bare HSI; the monitor across
//      every switch; the way back
//
// build: boards = v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/rng.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/usart.hpp"
#include "util/test_rate.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using P = Ch32vx03Platform<>;
using Serial = Uart<1, P>;
constexpr Serial serial;

// ---------------------------------------------------------------------------
// The rates: three PLL rates whose USB prescaler makes 48 MHz (by 3, 2
// and 1), and the bare HSI, which has no PLL and so no USB clock at all.
// SYSCLK is HCLK at every one of them, which is what lets a word time in
// core cycles be read as a word time in SYSCLK cycles.
// ---------------------------------------------------------------------------
using Top = Clock<ClockSource::pll, 144'000'000>;
using Mid = Clock<ClockSource::pll, 96'000'000>;
using Low = Clock<ClockSource::pll, 48'000'000>;
using Bare = Clock<ClockSource::internal, 8'000'000>;
using SysClock = DynamicClock<Rates<Top, Mid, Low, Bare>, Ticker, Serial>;
using SysClockRounds = brio::RateRound<brio::Managed<brio::Ch32vx03Platform<>, SysClock>>;   // its one switch: a clock round
constexpr SysClock clock;

constexpr uint8_t top_rate = 0;
constexpr uint8_t mid_rate = 1;
constexpr uint8_t low_rate = 2;
constexpr uint8_t bare_rate = 3;

TestBench<Serial> bench;

/// The STK's period, for folding a span across one reload. The word times
/// below are read on STK itself, not on a ruler over Ticker::cycles():
/// they are taken with interrupts masked and at four clock rates, where a
/// constant-rate ruler (util/test_wait.hpp) does not hold, and each is far
/// shorter than one period (8000 cycles at the slowest rate). For the same
/// reasons the waits for DRDY inside a masked section stay bounded by a
/// count of status reads: the tick cannot advance there.
uint32_t stk_period() { return stk()->CMPLR + 1u; }

uint32_t stk_span(uint32_t from, uint32_t to) {
    return to >= from ? to - from : to + stk_period() - from;
}

/// THE WORD TIME: RNG_DR read (which puts DRDY down), then DRDY polled
/// until the next word stands, in core cycles, with interrupts masked so
/// that a tick cannot land inside a sample. `lost` counts samples in
/// which no word came within the bound.
struct WordTime {
    uint32_t min = 0xFFFFFFFFu;
    uint32_t max = 0;
    uint32_t sum = 0;
    uint32_t taken = 0;
    uint32_t lost = 0;

    uint32_t avg() const { return taken == 0u ? 0u : sum / taken; }
};

WordTime word_time(uint32_t samples) {
    WordTime w;
    InterruptGuard guard;
    for (uint32_t i = 0; i < samples; ++i) {
        (void)Rng::value();
        const uint32_t t0 = stk()->CNTL;
        uint32_t polls = 0;
        bool came = true;
        while (!Rng::ready()) {
            if (++polls > 5'000u) {
                came = false;
                break;
            }
        }
        const uint32_t t1 = stk()->CNTL;
        if (!came) {
            ++w.lost;
            continue;
        }
        const uint32_t dt = stk_span(t0, t1);
        w.min = dt < w.min ? dt : w.min;
        w.max = dt > w.max ? dt : w.max;
        w.sum += dt;
        ++w.taken;
    }
    return w;
}

void print_word_time(const char* label, const WordTime& w) {
    print(serial, "  ", label, ": ", w.taken, " words, ", w.taken == 0u ? 0u : w.min, "/",
          w.avg(), "/", w.max, " cycles min/avg/max");
    if (w.lost != 0u) {
        print(serial, ", ", w.lost, " LOST");
    }
    print(serial, crlf);
}

/// Two word times agree when their averages are within half again of
/// each other - the SYSCLK reading's "the same number of core cycles".
/// The averages wander between 19 and 25 cycles from run to run with
/// where the polls fall, and the other reading predicts three times as
/// many at 144 MHz as at 48, which this bound cannot mistake.
bool same_cycles(const WordTime& a, const WordTime& b) {
    const uint32_t x = a.avg();
    const uint32_t y = b.avg();
    return x != 0u && y != 0u && x * 2u <= y * 3u && y * 2u <= x * 3u;
}

// ===========================================================================
// c - the clock
// ===========================================================================
/// After a clock switch: what the monitor latched across it (cleared),
/// and whether the generator came back BY ITSELF - where it did not,
/// the restart 29.2.2 does not ask for, so that the next measurement has
/// words to time. Both answers are printed.
struct Across {
    bool latched;
    bool resumed;
};

Across across_switch() {
    const bool latched = Rng::clock_error_flag();
    Rng::clear_clock_error();
    const bool resumed = Rng::read_blocking().has_value();
    if (!resumed) {
        (void)Rng::recover();
    }
    return Across{latched, resumed};
}

void print_across(const char* label, const Across& a) {
    print(serial, "  ", label, ": CEIS ", a.latched ? "LATCHED" : "clear", ", the generator ",
          a.resumed ? "went on by itself" : "had to be RESTARTED", crlf);
}

bool quiet(const Across& a) { return !a.latched && a.resumed; }

/// A switch with the console - one of the clock's users, kept busy by the
/// letter's own prints - drained first (200 ticks at most), then the switch
/// once, its answer judged.
bool switched_to(uint8_t i) {
    (void)wait_ticks<P>([] { return Serial::tx_idle(); }, 200u);
    return SysClockRounds::set_index(i) == RateChange::done;
}

void tc_clock() {
    if (!Rng::init(clock)) {
        bench.verdict("the generator runs", false);
        return;
    }
    // Three PLL rates, the generator left running across the switches:
    // every switch parks on the HSI and stops the PLL (clock.hpp), which
    // under chapter 29's reading would take the 48 MHz away for a moment.
    const WordTime w144 = word_time(128);
    const bool mid = switched_to(mid_rate);
    const Across to_96 = across_switch();
    const WordTime w96 = word_time(128);
    const bool low = switched_to(low_rate);
    const Across to_48 = across_switch();
    const WordTime w48 = word_time(128);
    const bool top = switched_to(top_rate);
    const Across to_144 = across_switch();
    print_word_time("at 144 MHz", w144);
    print_word_time("at  96 MHz", w96);
    print_word_time("at  48 MHz", w48);
    print_across("the switch to 96 MHz", to_96);
    print_across("the switch to 48 MHz", to_48);
    print_across("the switch back to 144 MHz", to_144);

    // THE READING: a word time constant in core cycles is SYSCLK's; one
    // that runs three to two to one is the 48 MHz domain's.
    const uint32_t ratio = w48.avg() == 0u ? 0u : (w144.avg() * 100u) / w48.avg();
    print(serial, "  the word time at 144 over the word time at 48, in core cycles: ",
          ratio / 100u, ".", (ratio % 100u) / 10u, (ratio % 10u), crlf);
    bench.verdict("a word came at every one of the three PLL rates",
                  mid && low && top && w144.taken != 0u && w96.taken != 0u && w48.taken != 0u);
    bench.verdict("the word time is the same number of core cycles at 144, 96 and 48 MHz - "
                  "SYSCLK runs the generator (figure 3-3), not chapter 29's PLL48CLK",
                  same_cycles(w144, w96) && same_cycles(w144, w48));

    // THE USB PRESCALER MOVED under the running generator at 144 MHz:
    // 72 MHz and then 144 on its output, where the 48 MHz reading has
    // the generator speed up and the SYSCLK one does not notice.
    // Each write read back: a field the PLL's running state locked would
    // make the two timings below a measurement of nothing.
    const bool div2 = Rcc::usb_prescaler(2) && Rcc::usb_prescaler() == usbpre_code_for(2);
    const WordTime w_72 = word_time(128);
    const Across at_72 = across_switch();
    const bool div1 = Rcc::usb_prescaler(1) && Rcc::usb_prescaler() == usbpre_code_for(1);
    const WordTime w_144 = word_time(128);
    const Across at_144 = across_switch();
    const bool div3 = Rcc::usb_prescaler(3) && Rcc::usb_prescaler() == usbpre_code_for(3);
    print(serial, "  USBPRE written /2, /1 and back to /3 under the running PLL: ",
          div2 ? "taken" : "NOT TAKEN", ", ", div1 ? "taken" : "NOT TAKEN", ", ",
          div3 ? "taken" : "NOT TAKEN", crlf);
    print_word_time("USBPRE /2 (72 MHz out)", w_72);
    print_word_time("USBPRE /1 (144 MHz out)", w_144);
    print_across("USBPRE /2", at_72);
    print_across("USBPRE /1", at_144);
    bench.verdict("the USB prescaler takes /2 and /1 under a running generator and goes back "
                  "to /3, and the word time does not move with it",
                  div2 && div1 && div3 && same_cycles(w144, w_72) && same_cycles(w144, w_144));

    // THE BARE HSI: no PLL, so no USB clock. init() asks nothing of the
    // clock tree, and the block is started there from off.
    const bool bare = switched_to(bare_rate);
    Rng::release();
    const bool started = Rng::init(clock);
    uint32_t words = 0;
    uint32_t cecs_seen = 0;
    const uint32_t start = Ticker::millis();
    while (Ticker::millis() - start < 5u) {
        const uint32_t sr = Rng::regs().SR;
        if ((sr & RngV1Regs::Sr::cecs) != 0u) {
            ++cecs_seen;
        }
        if ((sr & RngV1Regs::Sr::drdy) != 0u) {
            (void)Rng::value();
            ++words;
        }
    }
    const bool ceis_bare = Rng::clock_error_flag();
    // Sampled only where words came: a sample that waits for a word that
    // never comes waits with interrupts masked.
    const WordTime w8 = words != 0u ? word_time(32) : WordTime{};
    const bool back = switched_to(top_rate);
    const Across from_bare = across_switch();
    const bool cecs_after = Rng::clock_error();
    const bool again = Rng::read_blocking().has_value();
    print(serial, "  on the bare HSI at 8 MHz: init() ", started ? "started the generator"
          : "FAILED", crlf);
    print(serial, "  over 5 ms there: ", words, " words, CECS seen in ", cecs_seen,
          " status reads, CEIS ", ceis_bare ? "LATCHED" : "clear", crlf);
    print_word_time("at 8 MHz on the HSI", w8);
    print_across("back to 144 MHz from the HSI", from_bare);
    print(serial, "  and then: CECS ", cecs_after ? 1 : 0, ", a word through read() ",
          again ? "came" : "did NOT come", crlf);
    bench.verdict("on the bare HSI - no PLL and so no USB clock - init() starts the generator "
                  "and words come with the clock monitor quiet, current and latched",
                  bare && started && words > 100u && cecs_seen == 0u && !ceis_bare);
    bench.verdict("across every switch of the clock task and every move of the prescaler the "
                  "monitor latched nothing and the generator went on by itself",
                  quiet(to_96) && quiet(to_48) && quiet(to_144) && quiet(at_72) &&
                      quiet(at_144) && quiet(from_bare));
    bench.verdict("back at 144 MHz read() hands out words", back && !cecs_after && again);
}

void banner() {
    print(serial, crlf, "test_vx03_rng on ", device::part_name,
          " - the random number generator's clock (RM ch. 29)", crlf,
          "  c moves the clock tree and puts it back", crlf, crlf);
    bench.menu();
    print(serial, crlf);
}

}  // namespace

BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }

BRIO_CH32_LEAF_VECTOR(usart1_handler) { (void)Serial::isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('c', "the clock: three rates, the USB prescaler, the bare HSI", tc_clock);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL144" : "FAILED", " tick=",
                    tick_ok ? "STK" : "FAILED", brio::crlf);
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
        brio::print(serial, "  stack: ", brio::stack_untouched(), " B never touched",
                    brio::crlf);
        bench.prompt();
    }
}
