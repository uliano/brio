// test_stm32h5_rng - the reference bench suite for the STM32H5's true
// random number generator (stm32h5/rng.hpp, RM0481 ch. 36).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The console is USART1 on PA9/PA10. Every clock the
// suite measures is inside the chip: the DWT counts HCLK (250 MHz from the
// 8 MHz crystal), the generator samples the HSI48.
//
// What is exercised, letter by letter:
//   a  the bring-up: init() with the NIST configuration, the registers it
//      left (CR, NSCR, HTCR against the device header's values, RNGSEL on
//      the HSI48), and the time from the conditioning reset to the first
//      words against table 359's arithmetic
//   b  THE RATE of every configuration (NIST, AIS-31, fast, reset): 4096
//      words through fill_blocking(), cycles per four words against 36.5's
//      figure, and the cost of fill() per word with the buffer standing
//   c  THE CLOCK ERROR provoked: the noise source moved to the LSI (32 kHz,
//      far below HCLK / 32) with the check on - CECS and CEIS rise, fill()
//      refuses with clock_error; back on the HSI48, CECS falls by itself,
//      CEIS is cleared, the words come again
//   d  THE SEED ERROR provoked: the configuration loaded with every noise
//      oscillator disabled (RNG_NSCR = 0, written raw - no verb offers it),
//      so the repetition test must fail - SECS and SEIS, fill() refuses with
//      seed_error, recover() alone cannot bring it back (the noise is still
//      off); the NIST configuration reloaded and recover() run, the words
//      come again
//   e  A STATISTICAL SMOKE, not a proof: 20000 bits through FIPS 140-2's
//      monobit, poker, runs and long-run tests, 1024 words without a
//      duplicate or a zero
//   f  THE INTERRUPT: IE on, the handler taking four words per entry with
//      fill(); interrupts per word and cycles per entry over 1024 words
//   g  CONFIGLOCK: set, configure() refused and the configuration kept;
//      release() and init() (an RCC reset) clear it
//   h  table 360's health-test word for configuration B: the printed
//      0x0000 against the 0xAAC7 the driver takes
//
// build: boards = h562rg,h562vg
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/rng.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

uint32_t words[4096];

// The interrupt's tally, letter f.
volatile uint32_t isr_entries = 0;
volatile uint32_t isr_cycles = 0;
volatile uint32_t isr_taken = 0;
volatile bool isr_armed = false;

const char* config_name(RngConfig c) {
    switch (c) {
        case RngConfig::nist: return "NIST (A)";
        case RngConfig::fast: return "fast (B)";
        case RngConfig::ais31: return "AIS-31 (C)";
        case RngConfig::reset: return "reset";
    }
    return "?";
}

// =============================================================================
// a - the bring-up
// =============================================================================
void ta_bringup() {
    Rng::release();
    const uint32_t t0 = CycleCounter::now();
    const bool ok = Rng::init(clock);
    const uint32_t t_init = CycleCounter::now() - t0;
    print(serial, "  init ", ok ? "ok" : "FAILED", " in ", t_init, " cycles; CR=", hex(Rng::regs().CR), " NSCR=",
          hex(Rng::regs().NSCR), " HTCR=", hex(*reinterpret_cast<volatile uint32_t*>(RNG_BASE + 0x10u)),
          " SR=", hex(Rng::status()), crlf);
    bench.verdict("init() brings the generator up with the NIST configuration", ok);
    bench.verdict("RNGSEL names the HSI48 and the HSI48 runs",
                  Rng::kernel_clock() == RngClock::hsi48 && Rcc::hsi48_ready());
    bench.verdict("CR holds the device header's NIST value with RNGEN (CONDRST fallen)",
                  Rng::regs().CR == (rng_nist_cr | RNG_CR_RNGEN));
    bench.verdict("NSCR and HTCR hold the device header's values",
                  Rng::regs().NSCR == rng_nist_nscr &&
                      *reinterpret_cast<volatile uint32_t*>(RNG_BASE + 0x10u) == rng_nist_htcr);

    // Table 359, configuration A or C: max((16 + 11 + 1024 x CLKDIV) RNG
    // cycles, 13 x 203 AHB cycles) + max((1 + 2N) x 128 x CLKDIV RNG
    // cycles + 203 AHB, 128 x CLKDIV RNG + (2N + 2) x 203 AHB). The
    // table's rows use CLKDIV as the divider's ratio, 1 for CLKDIV = 0
    // (36.7.1: "0x0: internal RNG clock after divider is similar to
    // incoming RNG clock"), which the device header's NIST value sets;
    // wait_noise is 16 cycles at the reset value and 192 under A or C
    // (footnote 1). With N = 2, the AHB at 250 MHz and the RNG clock at
    // 48 MHz (an RNG cycle is 5.21 AHB cycles):
    //   step 1 = max(192 + 11 + 1024 = 1227 RNG = 6391 AHB, 13 x 203 = 2639 AHB) = 6391
    //   step 2 = max(640 RNG + 203 = 3537 AHB, 128 RNG + 6 x 203 = 1885 AHB) = 3537
    // 9928 cycles, 39.7 us - the chapter's own "around 40 us" for
    // configuration C (36.5). Both steps are counted in RNG cycles, so the
    // HSI48's tolerance moves them: 47.5..48.5 MHz calibrated at 30 C and
    // -4.5/+4 % over temperature (DS14258 table 44), at most 5.6 % either
    // way - 9372 to 10484 cycles - and the poll's own latency (a load of
    // RNG_SR and the DWT read, under 100 cycles) on top: the verdict is
    // 9370..10600.
    Rng::enable(false);
    (void)Rng::configure(RngConfig::nist);
    const uint32_t t1 = CycleCounter::now();
    const auto first = cycles_until<Ruler>([] { return Rng::ready(); }, 1000);
    const uint32_t t_first = first.value_or(0xFFFFFFFFu);
    (void)t1;
    print(serial, "  conditioning reset to DRDY: ", t_first, " cycles (", t_first / 250u, " us)", crlf);
    bench.verdict("the first words come 9928 cycles after the conditioning reset (table 359), within the "
                  "HSI48's 5.6 % and the poll",
                  first.has_value() && t_first >= 9'370u && t_first <= 10'600u);
}

// =============================================================================
// b - the rate of every configuration
// =============================================================================
void tb_rate() {
    const RngConfig configs[4] = {RngConfig::nist, RngConfig::ais31, RngConfig::fast, RngConfig::reset};
    for (RngConfig c : configs) {
        const bool loaded = Rng::configure(c);
        if (!loaded || !Rng::wait_ready()) {
            print(serial, "  ", config_name(c), ": configure ", loaded ? "ok" : "FAILED", ", no words; CR=",
                  hex(Rng::regs().CR), " SR=", hex(Rng::status()), crlf);
            bench.verdict(config_name(c), false);
            continue;
        }
        // Drain what is buffered, then time 4096 words from an empty
        // pipeline's first DRDY.
        (void)Rng::fill_blocking(std::span<uint32_t>(words, 8));
        uint32_t t0 = 0;
        size_t got = 0;
        {
            InterruptGuard g;
            (void)Rng::wait_ready();
            t0 = CycleCounter::now();
            got = Rng::fill_blocking(std::span<uint32_t>(words, 4096));
        }
        const uint32_t cycles = CycleCounter::now() - t0;
        // The first set stands in the buffer at t0 (wait_ready()), so the
        // span holds 1023 periods of the generator, 4092 words, not 1024.
        const uint32_t per_four = cycles / 1023u;
        const uint32_t figure = rng_cycles_per_four(c, SysClock::hz, rng_hsi48_hz);
        const uint32_t kwps = static_cast<uint32_t>((4092ULL * SysClock::hz / cycles) / 1000u);
        print(serial, "  ", config_name(c), ": ", got, " words in ", cycles, " cycles, ", per_four,
              " per four (36.5: ", figure, "), ", kwps, " kwords/s", crlf);
        // The bound: the generator's period is the chapter's figure; for
        // the noise-limited configurations it scales with the HSI48, whose
        // calibrated 47.5..48.5 MHz at 30 C and -4.5/+4 % over temperature
        // (DS14258 table 44) give at most 5.6 % either way; the reading of
        // four words overlaps the next conditioning round (36.3.3: the
        // output FIFO is refilled from the conditioning register), so the
        // loop adds no more than one poll turn per four. Bounds: within
        // 6 % of the figure, plus 32 cycles.
        bench.verdict(config_name(c),
                      got == 4096u && per_four * 100u <= figure * 106u + 3200u &&
                          per_four * 106u + 3200u >= figure * 100u);
    }
    // fill()'s own cost per word, the buffer standing: four words after DRDY.
    (void)Rng::configure(RngConfig::nist);
    (void)Rng::wait_ready();
    uint32_t c4_fresh = 0;
    {
        InterruptGuard g;
        const uint32_t t0 = CycleCounter::now();
        (void)Rng::fill(std::span<uint32_t>(words, 4));
        c4_fresh = CycleCounter::now() - t0;
    }
    (void)Rng::wait_ready();
    spin_us<Ruler>(20);   // both sets made: nothing conditioning while the words are read
    uint32_t c4 = 0;
    {
        InterruptGuard g;
        const uint32_t t0 = CycleCounter::now();
        (void)Rng::fill(std::span<uint32_t>(words, 4));
        c4 = CycleCounter::now() - t0;
    }
    // The two loads apart: four status reads, then four data reads of a
    // standing set.
    (void)Rng::fill(std::span<uint32_t>(words, 4));
    (void)Rng::wait_ready();
    spin_us<Ruler>(20);   // the next set conditioned too
    uint32_t c_sr = 0;
    uint32_t c_dr = 0;
    {
        InterruptGuard g;
        volatile uint32_t sink = 0;
        uint32_t t0 = CycleCounter::now();
        sink = Rng::regs().SR; sink = Rng::regs().SR; sink = Rng::regs().SR; sink = Rng::regs().SR;
        c_sr = CycleCounter::now() - t0;
        t0 = CycleCounter::now();
        sink = Rng::regs().DR; sink = Rng::regs().DR; sink = Rng::regs().DR; sink = Rng::regs().DR;
        c_dr = CycleCounter::now() - t0;
        (void)sink;
    }
    print(serial, "  fill() of four words: ", c4_fresh, " cycles at DRDY's rise, ", c4,
          " with the pipeline full (", c4 / 4u, " a word); four SR loads ", c_sr,
          ", four DR loads ", c_dr, crlf);
    // A REGRESSION GUARD, not a derived bound: the five loads cost about
    // 20 cycles (the four-load figures above) and the loop's instructions
    // about 50 more, yet fill() measures near 115 - a gap stated in
    // docs/stm32h5/rng.md as not explained. The guard is that figure plus
    // two fifths.
    bench.verdict("fill() takes a set of four standing words in at most 160 cycles", c4 <= 160u);
}

// =============================================================================
// c - the clock error
// =============================================================================
void tc_clock_error() {
    (void)Rng::configure(RngConfig::nist);
    (void)Rng::wait_ready();
    Rcc::lsi_enable(true);
    (void)wait_until<Ruler>([] { return Rcc::lsi_ready(); }, 2000);
    (void)Rng::kernel_clock(RngClock::lsi);
    // The output buffer and the conditioning register hold eight words;
    // the noise source samples (and the clock check looks) only while a
    // set is being made, so the words standing are taken first.
    const auto seen = cycles_until<Ruler>([] {
        uint32_t sink[4];
        (void)Rng::fill(sink);
        return Rng::clock_error();
    }, 100'000);
    const uint32_t sr = Rng::status();
    (void)Rng::fill(std::span<uint32_t>(words, 8));
    const RngError e = Rng::last_error();
    print(serial, "  on the LSI: CECS after ", seen.value_or(0xFFFFFFFFu), " cycles, SR=", hex(sr), crlf);
    bench.verdict("the LSI as the RNG clock raises CECS and CEIS (36.3.7)",
                  seen.has_value() && (sr & RNG_SR_CEIS) != 0u);
    bench.verdict("fill() refuses with clock_error", e == RngError::clock_error);
    const RngEvent ev = Rng::isr();
    bench.verdict("the ISR body reports the clock error and clears CEIS",
                  ev.clock_error && !Rng::clock_error_flag());
    (void)Rng::kernel_clock(RngClock::hsi48);
    const bool gone = wait_until<Ruler>([] { return !Rng::clock_error(); }, 100'000);
    Rng::clear_clock_error();
    const bool words_back = Rng::wait_ready() && Rng::fill(std::span<uint32_t>(words, 4)) == 4u;
    print(serial, "  back on the HSI48: CECS ", gone ? "fell" : "STANDS", ", SR=", hex(Rng::status()), crlf);
    bench.verdict("back on the HSI48 CECS falls by itself and the words come again", gone && words_back);
    Rcc::lsi_enable(false);
}

// =============================================================================
// d - the seed error
// =============================================================================
void td_seed_error() {
    // The NIST configuration with every noise oscillator disabled: written
    // raw through the driver's register handle (no verb offers a crippled
    // configuration), the 36.7.1 sequence - CONDRST with the configuration,
    // NSCR, HTCR, CONDRST down, RNGEN.
    RNG_TypeDef& r = Rng::regs();
    r.CR = rng_nist_cr | RNG_CR_CONDRST;
    r.NSCR = 0u;
    *reinterpret_cast<volatile uint32_t*>(RNG_BASE + 0x10u) = rng_nist_htcr;
    r.CR = rng_nist_cr;
    (void)wait_until<Ruler>([&] { return (r.CR & RNG_CR_CONDRST) == 0u; }, 1000);
    r.CR = rng_nist_cr | RNG_CR_RNGEN;
    const auto seen = cycles_until<Ruler>([] { return Rng::seed_error(); }, 100'000);
    const uint32_t sr = Rng::status();
    (void)Rng::fill(std::span<uint32_t>(words, 8));
    const RngError e = Rng::last_error();
    print(serial, "  noise off: SECS after ", seen.value_or(0xFFFFFFFFu), " cycles, SR=", hex(sr), " DR=",
          hex(r.DR), crlf);
    bench.verdict("every noise oscillator off raises SECS and SEIS (the health tests, 36.3.3)",
                  seen.has_value() && (sr & RNG_SR_SEIS) != 0u);
    bench.verdict("fill() refuses with seed_error", e == RngError::seed_error);
    const bool alone = Rng::recover(20'000);
    bench.verdict("recover() alone cannot bring it back while the noise stays off", !alone);
    const bool reloaded = Rng::configure(RngConfig::nist);
    const bool back = reloaded && Rng::recover();
    const bool words_back = Rng::fill(std::span<uint32_t>(words, 4)) == 4u;
    print(serial, "  NIST reloaded: recover() ", back ? "ok" : "FAILED", ", SR=", hex(Rng::status()), crlf);
    bench.verdict("the configuration reloaded and recover() run, the words come again", back && words_back);
}

// =============================================================================
// e - a statistical smoke
// =============================================================================
void te_statistics() {
    (void)Rng::configure(RngConfig::nist);
    const size_t got = Rng::fill_blocking(std::span<uint32_t>(words, 1024));
    // FIPS 140-2 4.9.1 on the first 20000 bits (625 words). The bounds are
    // the standard's own, set for a failure rate near 1e-4 per test on a
    // true source.
    uint32_t ones = 0;
    uint32_t poker[16] = {};
    uint32_t runs[2][7] = {};
    uint32_t longest = 0;
    uint32_t run = 0;
    int prev = -1;
    for (uint32_t i = 0; i < 625u; ++i) {
        const uint32_t w = words[i];
        ones += static_cast<uint32_t>(__builtin_popcount(w));
        for (uint8_t k = 0; k < 8u; ++k) {
            poker[(w >> (4u * k)) & 0xFu]++;
        }
        for (int b = 31; b >= 0; --b) {
            const int bit = static_cast<int>((w >> b) & 1u);
            if (bit == prev) {
                ++run;
            } else {
                if (prev >= 0) {
                    runs[prev][run >= 6u ? 6u : run]++;
                    longest = run > longest ? run : longest;
                }
                prev = bit;
                run = 1;
            }
        }
    }
    runs[prev][run >= 6u ? 6u : run]++;
    longest = run > longest ? run : longest;
    // Poker: X = 16/5000 x sum(f^2) - 5000, bound 2.16 < X < 46.17, kept in
    // integers as 16 x sum(f^2) - 25e6 over 5000 x {2.16, 46.17}.
    uint64_t sumsq = 0;
    for (uint32_t f : poker) {
        sumsq += static_cast<uint64_t>(f) * f;
    }
    const int64_t x5000 = static_cast<int64_t>(16u * sumsq) - 25'000'000;
    bool runs_ok = true;
    constexpr uint32_t lo[7] = {0, 2315, 1114, 527, 240, 103, 103};
    constexpr uint32_t hi[7] = {0, 2685, 1386, 723, 384, 209, 209};
    for (uint8_t b = 0; b < 2u; ++b) {
        for (uint8_t k = 1; k <= 6u; ++k) {
            runs_ok = runs_ok && runs[b][k] >= lo[k] && runs[b][k] <= hi[k];
        }
    }
    uint32_t dup = 0;
    uint32_t zeros = 0;
    for (uint32_t i = 0; i < 1024u; ++i) {
        zeros += words[i] == 0u ? 1u : 0u;
        for (uint32_t j = i + 1u; j < 1024u; ++j) {
            dup += words[i] == words[j] ? 1u : 0u;
        }
    }
    print(serial, "  ", got, " words: ones ", ones, "/20000, poker 5000X=", static_cast<int32_t>(x5000), ", longest run ",
          longest, ", runs of 1..6+ (zeros) ", runs[0][1], " ", runs[0][2], " ", runs[0][3], " ", runs[0][4], " ",
          runs[0][5], " ", runs[0][6], ", duplicates ", dup, ", zero words ", zeros, crlf);
    bench.verdict("monobit: 9725 < ones < 10275", got == 1024u && ones > 9725u && ones < 10275u);
    bench.verdict("poker: 2.16 < X < 46.17", x5000 > 10'800 && x5000 < 230'850);
    bench.verdict("runs of each length within FIPS 140-2's intervals", runs_ok);
    bench.verdict("no run of 26 or more", longest < 26u);
    // 1024 words: the chance of a duplicate among true 32-bit words is
    // 1024 x 1023 / 2 / 2^32 = 1.2e-4.
    bench.verdict("1024 words, no duplicate and no zero", dup == 0u && zeros == 0u);
}

// =============================================================================
// f - the interrupt
// =============================================================================
void tf_interrupt() {
    (void)Rng::configure(RngConfig::nist, true);
    isr_entries = 0;
    isr_cycles = 0;
    isr_taken = 0;
    isr_armed = true;
    Nvic::enable(Rng::irq());
    const bool done = wait_until<Ruler>([] { return isr_taken >= 1024u; }, 200'000);
    Nvic::disable(Rng::irq());
    isr_armed = false;
    Rng::interrupt(false);
    const uint32_t n = isr_entries;
    print(serial, "  1024 words: ", isr_taken, " taken in ", n, " interrupts, ", isr_cycles / (n == 0u ? 1u : n),
          " cycles an entry", crlf);
    // DRDY rises once per set of four (36.3.3) and the handler empties the
    // set, so the count is one entry per four words, plus at most two:
    // the handler that finds the second set already waiting takes it in
    // the same entry or the next.
    bench.verdict("the words arrive by interrupt", done);
    bench.verdict("one interrupt per four words (at most 258 for 1024)", n >= 128u && n <= 258u);
}

// =============================================================================
// g - CONFIGLOCK
// =============================================================================
void tg_lock() {
    (void)Rng::configure(RngConfig::nist);
    Rng::lock();
    const uint32_t cr = Rng::regs().CR;
    const bool refused = !Rng::configure(RngConfig::fast);
    bench.verdict("with CONFIGLOCK set configure() is refused and CR is kept",
                  Rng::locked() && refused && Rng::regs().CR == cr);
    Rng::release();
    const bool up = Rng::init(clock);
    bench.verdict("release() and init() (an RCC reset) clear CONFIGLOCK", up && !Rng::locked());
}

// =============================================================================
// h - table 360's HTCR for configuration B
// =============================================================================
void th_htcr() {
    // Configuration B's CR (NISTC, CONFIG1 0x18) loaded raw with two health
    // test words: table 360's printed 0x0000, and the 0xAAC7 the driver's B
    // takes. The 36.7.1 sequence as in letter d.
    RNG_TypeDef& r = Rng::regs();
    const uint32_t cr = rng_registers(RngConfig::fast).cr;
    const auto load = [&](uint32_t htcr) {
        r.CR = 0u;
        r.CR = cr | RNG_CR_CONDRST;
        r.NSCR = 0x0003FFFFu;
        *reinterpret_cast<volatile uint32_t*>(RNG_BASE + 0x10u) = htcr;
        r.CR = cr;
        (void)wait_until<Ruler>([&] { return (r.CR & RNG_CR_CONDRST) == 0u; }, 1000);
        r.CR = cr | RNG_CR_RNGEN;
        return cycles_until<Ruler>([] { return Rng::ready() || Rng::seed_error(); }, 2000);
    };
    const auto t0 = load(0u);
    const bool seed0 = Rng::seed_error();
    print(serial, "  B with HTCR 0x0000: ", seed0 ? "seed error" : "words", " after ", t0.value_or(0u), " cycles", crlf);
    const auto t1 = load(0xAAC7u);
    const bool words1 = Rng::ready() && !Rng::seed_error();
    print(serial, "  B with HTCR 0xAAC7: ", words1 ? "words" : "no words", " after ", t1.value_or(0u), " cycles", crlf);
    bench.verdict("table 360's HTCR 0x0000 for configuration B is a seed error on this part", seed0);
    bench.verdict("configuration B with HTCR 0xAAC7 (the driver's) delivers words", words1);
    (void)Rng::configure(RngConfig::nist);
    (void)Rng::recover();
}

void banner() {
    print(serial, crlf, "test_stm32h5_rng - the RNG: bring-up, the rate, the clock and seed errors, a "
          "statistical smoke, the interrupt, the lock", crlf);
    bench.menu();
}

} // namespace

extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

extern "C" void RNG_IRQHandler() {
    const uint32_t t0 = brio::CycleCounter::now();
    const brio::RngEvent e = brio::Rng::isr();
    if (e.data_ready && isr_armed && isr_taken < 4096u) {
        const uint32_t room = 4096u - isr_taken;
        const size_t n = brio::Rng::fill(std::span<uint32_t>(words + isr_taken, room < 4u ? room : 4u));
        isr_taken = isr_taken + static_cast<uint32_t>(n);
    }
    isr_cycles = isr_cycles + (brio::CycleCounter::now() - t0);
    isr_entries = isr_entries + 1u;
}

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();
    const bool rng_ok = brio::Rng::init(clock);

    bench.letter('a', "the bring-up and the first words", ta_bringup);
    bench.letter('b', "the rate of every configuration", tb_rate);
    bench.letter('c', "the clock error provoked and recovered", tc_clock_error);
    bench.letter('d', "the seed error provoked and recovered", td_seed_error);
    bench.letter('e', "a statistical smoke (FIPS 140-2's four tests)", te_statistics);
    bench.letter('f', "the interrupt: four words an entry", tf_interrupt);
    bench.letter('g', "CONFIGLOCK", tg_lock);
    bench.letter('h', "table 360's HTCR for configuration B", th_htcr);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", " rng=",
                    rng_ok ? "up" : "FAILED", brio::crlf);
        banner();
        bench.prompt();
    }
    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else if (!bench.handle(static_cast<char>(c))) {
            brio::print(serial, "unknown letter (? for the menu)", brio::crlf);
        }
        bench.prompt();
    }
}
