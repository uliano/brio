// test_stm32h5_clock - the bench suite for the STM32H5's DynamicClock
// (stm32h5/clock.hpp): the rate moved at run time through the power
// manager's clock round, the switch's own sequence, PLL2 and PLL3 running
// through every switch, the drivers that follow the rate, a refused round,
// a Stop at every rate and the way back, and what a switch costs.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The console is the board file's USART. The SPI letters
// run SPI1 and SPI6 on PB3/PB4/PB5 (the JTAG pads the SWD probe does not
// use) and the I2C host sits on PB10/PB12: pads no wire of a pair reaches.
// The STM32H523 has no SPI6, and its SPI4 reaches no free pad of the
// LQFP48 (SCK on PA0 the key, MISO on PB7 and MOSI on PA8, two wires of the
// pair: DS14540 table 14), so there the second host is SPI3 on the same
// three pads (AF6, AF6, AF7) and PLL2's P - the SPI1..3 group's PLL2
// output - where the text below says SPI6 and PLL2's Q.
// The rulers are the board's 32.768 kHz LSE crystal - counted by SysTick
// (stm32h5/clock.hpp's LseRuler) or by LPTIM2 - and the core's cycle
// counter.
//
// THE CLOCK: four rates, 250 and 100 MHz from the 8 MHz crystal through
// PLL1, the HSI's 32 MHz and the bare crystal's 8 MHz; on every rate PLL2's
// Q at 50 MHz (SPI6's kernel) and PLL3's R at 2 MHz (LPTIM1's), both on the
// crystal (the pack's rule b names their root), running through every
// switch. Every round is the power manager's (util/test_rate.hpp's
// RateRound): a dynamic clock has no other switch.
//
// What is exercised, letter by letter:
//   a  the ladder, down and up: each round done, then SWS, the regulator's
//      scale, the flash's wait states, HSIDIV, PLL1SRC, the kernel PLLs
//      locked, the HSE on and the CSI off, read back; the rate measured
//      against the LSE
//   b  PLL2 and PLL3 through 80 switches: the silicon's own count of
//      their locks (PLLxRDYF with PLLxRDYIE set and the RCC's line off in
//      the NVIC) clear after them all, LPTIM1 on PLL3's R counted against
//      LPTIM2 on the LSE across them, both ready flags read after each,
//      their registers the pack's at the end
//   c  the users at each rate with no new init(): the tick against the
//      LSE, delay_us(clock, 500) on the cycle counter, a console line, the
//      I2C host's TIMINGR on the PCLK, SPI1 on the HSI and SPI6 on PLL2's Q
//      - each brought up once at the top rate, then at every rate the core
//      rate its commit() recorded and its frame time in kernel periods
//   d  a refused round: a user that cannot follow, then one that stays busy
//      past the deadline - nothing moved either time - then the round done
//   e  a Stop at each rate and the way back: restore() puts the rate in
//      force and both kernel PLLs back
//   f  the cost: each of the twelve switches between two rates, in
//      microseconds, and the masked part, the regulator's scale change
//   g  a kernel PLL found stopped: PLL2 and PLL3 turned off by Rcc's verbs
//      under the HSI rate, a round to the crystal's 250 MHz brings both
//      back - their lock flags SET (letter b's positive control), locked,
//      the pack's registers, PLL3's R against the LSE
//   h  restore() alone: at the HSI rate, PLL2 and PLL3 turned off by Rcc's
//      verbs with nothing known lost, restore() starts them again; and the
//      sleep site's disarm() at every rate, nothing stopped, leaves RCC_CR,
//      CFGR1 and the three PLLs' registers as they were
//   i  a crystal's fall inside a delay_us() in progress, staged by hand
//      from the tick's interrupt - SYSCLK to the HSI, PLL1, PLL2, PLL3 and
//      the crystal off, the failure body run through its flag's seam - from
//      250 MHz (a fall to a slower clock) and from the bare crystal's
//      8 MHz (to a faster one), the wait timed on the LSE by LPTIM2
//   j  a wait asked from a handler inside a switch is refused, and served
//      outside one: the handler (TIM7's vector, made pending by a clock
//      user listed after the tick) calls delay_us(20) inside commit() and
//      from main context with no switch (util/test_rate.hpp's
//      switch_refusal_letter)
//   k  a wait asked from the handler that wakes the chip from a Stop the
//      sleep site armed at 250 MHz is refused; served once that handler's
//      restore() has put the rate back, the Stop still armed; refused again
//      in the wake of a second Stop under the same arm; and served once
//      disarm() has put the rate back (util/test_rate.hpp's
//      stop_refusal_verdicts)
//   u  a baud change never waits: the console under its own line, then idle
//      (util/test_rate.hpp's console_baud_letter)
//   v  a round under the console's line waits for it (util/test_rate.hpp's
//      busy_switch_letter)
//
// NOT BENCH-VERIFIABLE HERE: the crystal's own failure - no letter stops
// the crystal, so letter i stages what the clock security system does
// (RM0481 11.4.10) and raises no HSECSSF.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include <type_traits>

#include "board.hpp"
#include "kernel/time.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/i2c.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/sleep.hpp"
#include "stm32h5/spi.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/tim.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_rate.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

// ---- the users the clock lists -----------------------------------------------------

constexpr SpiPins solo1{.sck = {'B', 3, PinFunction::af5}, .miso = {'B', 4, PinFunction::af5},
                        .mosi = {'B', 5, PinFunction::af5}};
/// The second host's instance: SPI6, or SPI3 on a part without SPI6 (the
/// file header).
constexpr bool spi3_for_spi6 = !spi_present(6);
constexpr SpiPins solo6 = spi3_for_spi6 ? SpiPins{.sck = {'B', 3, PinFunction::af6},
                                                  .miso = {'B', 4, PinFunction::af6},
                                                  .mosi = {'B', 5, PinFunction::af7}}
                                        : SpiPins{.sck = {'B', 3, PinFunction::af8},
                                                  .miso = {'B', 4, PinFunction::af8},
                                                  .mosi = {'B', 5, PinFunction::af8}};
using SpiHsi = SpiHost<1, solo1>;
using SpiPll = std::conditional_t<spi3_for_spi6, SpiHost<3, solo6, NoDmaEngine, NoDmaEngine, SpiKernel::pll2_p>,
                                  SpiHost<6, solo6, NoDmaEngine, NoDmaEngine, SpiKernel::pll2_q>>;
constexpr I2cPins twi_pins{.scl = {'B', 10, PinFunction::af4}, .sda = {'B', 12, PinFunction::af4}};
using Wire = I2cHost<2, twi_pins>;

/// A user the letters steer: its prepare() answers what `answer` says
/// (letter d), and it stamps the cycle counter at its prepare() and at its
/// commit() (letter f). Listed last, its prepare() is the last before the
/// switch's sequence and its commit() the last after it: the span holds
/// the sequence and the other users' commit()s.
struct Gate {
    static inline ClockReady answer = ClockReady::ready;
    static inline uint32_t prepared = 0;
    static inline uint32_t committed = 0;
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) {
        prepared = CycleCounter::now();
        return answer;
    }
    static void commit(uint32_t) { committed = CycleCounter::now(); }
};

/// Letters j and k's handler pended: TIM7's vector, no timer behind it
/// (nothing here starts TIM7), pending until the core takes it - which,
/// with interrupts enabled, is before set_pending_now() returns.
struct PendTim7 {
    static void pend() { Nvic::set_pending_now(Tim<7>::irq()); }
};
/// Letter j's probe, listed after the tick: its handler runs inside
/// commit() once the tick has restarted at the new rate.
using WaitCheck = WaitProbe<PendTim7>;

// ---- the clock ------------------------------------------------------------------------

constexpr PllOutputs kernels = spi3_for_spi6 ? PllOutputs{.pll2_p = 50'000'000,
                                                          .pll3_r = 2'000'000,
                                                          .pll2_root = PllRoot::hse,
                                                          .pll3_root = PllRoot::hse}
                                            : PllOutputs{.pll2_q = 50'000'000,
                                                         .pll3_r = 2'000'000,
                                                         .pll2_root = PllRoot::hse,
                                                         .pll3_root = PllRoot::hse};
/// The second host's kernel rate: PLL2's Q, or its P for SPI3.
constexpr uint32_t spi_pll_kernel_hz = spi3_for_spi6 ? kernels.pll2_p : kernels.pll2_q;
using Top = Clock<ClockSource::pll_hse, 250'000'000, board::hse_hz, HseMode::crystal, kernels>;
using Mid = Clock<ClockSource::pll_hse, 100'000'000, board::hse_hz, HseMode::crystal, kernels>;
using Low = Clock<ClockSource::hsi, 32'000'000, board::hse_hz, HseMode::crystal, kernels>;
using Bare = Clock<ClockSource::hse, board::hse_hz, board::hse_hz, HseMode::crystal, kernels>;
using SysClock = DynamicClock<Rates<Top, Mid, Low, Bare>, Ticker, Serial, Wire, SpiHsi, SpiPll, Gate, WaitCheck>;
constexpr SysClock clock;
constexpr uint8_t top_index = SysClock::index_of<Top>();
constexpr uint8_t low_index = SysClock::index_of<Low>();
static_assert(SysClock::pll1_idle_src == 3u && SysClock::pll3_r_hz == 2'000'000);
static_assert((spi3_for_spi6 ? SysClock::pll2_p_hz : SysClock::pll2_q_hz) == 50'000'000);

using P = Managed<Stm32h5Platform<>, SysClock>;
using Round = RateRound<P>;

TestBench<Serial> bench;

/// The ruler of the suite's time-outs: the cycle counter at the TOP rate.
/// At a lower rate a budget lasts longer in wall time - harmless for a
/// time-out; no span is measured on it.
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return Top::hz; }
};
static_assert(CycleRuler<Ruler>);

bool lse_started = false;
bool lse_up = false;

/// The LSE crystal ready, waited for once and bounded: DS14258's tSU(LSE)
/// is 2 s typical, the bound 3 s. Every letter that counts against the LSE
/// asks first, and the first to ask pays the wait; false is a failed
/// verdict, and the letter stops there.
bool need_lse() {
    if (!lse_up && lse_started) {
        lse_up = wait_until<Ruler>([] { return Rcc::lse_ready(); }, 3'000'000u);
    }
    if (!lse_up) {
        bench.verdict("the LSE crystal ready within 3 s of boot (tSU(LSE) 2 s typical)", false);
    }
    return lse_up;
}

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

uint32_t udiff(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }
/// Parts per million of `got` from `want`, unsigned.
uint32_t ppm_off(uint64_t got, uint64_t want) {
    const uint64_t d = got > want ? got - want : want - got;
    return static_cast<uint32_t>(d * 1'000'000u / want);
}

// =============================================================================
// a - the ladder
// =============================================================================
//
// THE BOUNDS, DERIVED. The rate is LseRuler's count over 8192 LSE periods
// (250 ms): rate = cycles x 32768 / 8192 = cycles x 4. A rate on the crystal
// - 250, 100 and 8 MHz - reads within the two crystals' tolerances, 50 ppm
// each (the widest a commodity crystal's data sheet states; the WeAct
// schematic names neither part), and the ruler's two polled ends, under 20
// cycles each (LseRuler's loop) in the 2 million cycles of the slowest
// rate's window, 20 ppm: 120 ppm. The HSI's rate reads within DS14258
// table 45's 0.47 % at 30 C, 1 % of drift over -20..105 C and 0.12 % over
// the supply, 1.6 %, plus the 20: 16020 ppm.
constexpr uint32_t ladder_periods = 8192u;
constexpr uint32_t crystal_ppm = 120u;
constexpr uint32_t hsi_ppm = 16'020u;

struct RateCheck {
    bool done = false;
    bool registers = false;
    uint32_t hz = 0;
    uint32_t ppm = 0;
};

/// What a rate of the pack leaves in the silicon, read back against the
/// pack's own figures.
bool registers_of(uint8_t i) {
    const RateRegime r = SysClock::rate_regime(i);
    return Rcc::sysclk_status() == SysClock::rate_source(i) && Pwr::active_scale() == r.scale &&
           Pwr::active_ready() && FlashLatency::wait_states() == SysClock::rate_wait_states(i) &&
           Rcc::hsi_divider_code() == SysClock::hsidiv && Rcc::pll1_source() == SysClock::pll1_idle_src &&
           SysClock::kernel_plls_running() && Rcc::hse_ready() && !Rcc::csi_ready();
}

RateCheck visit(uint8_t i) {
    RateCheck c{};
    console_drain();
    c.done = Round::set_index(i) == RateChange::done && SysClock::rate_index() == i &&
             SysClock::hz() == SysClock::rate_hz(i);
    c.registers = registers_of(i);
    const uint32_t cycles = LseRuler::cycles_over(ladder_periods);
    Ticker::advance(ladder_periods * 1000u / board::lse_hz);
    c.hz = static_cast<uint32_t>(static_cast<uint64_t>(cycles) * board::lse_hz / ladder_periods);
    c.ppm = ppm_off(c.hz, SysClock::rate_hz(i));
    return c;
}

void ta_ladder() {
    if (!need_lse()) {
        return;
    }
    constexpr uint8_t order[] = {0, 1, 2, 3, 2, 1, 0};
    bool all_done = true;
    bool all_registers = true;
    bool all_rates = true;
    for (uint8_t i : order) {
        const RateCheck c = visit(i);
        const bool crystal = SysClock::rate_from_crystal(i);
        const uint32_t bound = crystal ? crystal_ppm : hsi_ppm;
        print(serial, "  rate ", static_cast<uint32_t>(i), ": ", c.done ? "done" : "NOT DONE", ", SWS ",
              static_cast<uint32_t>(Rcc::sysclk_status()), " VOS ", static_cast<uint32_t>(Pwr::active_scale()), " WS ",
              static_cast<uint32_t>(FlashLatency::wait_states()), " PLL1SRC ", static_cast<uint32_t>(Rcc::pll1_source()),
              " RCC_CR ", hex(static_cast<uint32_t>(RCC->CR)), "; measured ", c.hz, " Hz, ", c.ppm, " ppm (bound ",
              bound, ")", crlf);
        all_done = all_done && c.done;
        all_registers = all_registers && c.registers;
        all_rates = all_rates && c.hz != 0u && c.ppm <= bound;
    }
    bench.verdict("every round of the ladder done, at the rate asked", all_done);
    bench.verdict("at every rate: SWS, the scale (settled), the wait states (table 48's, the HSI's floor of 1 kept), "
                  "HSIDIV /2, PLL1SRC on the HSE, PLL2 and PLL3 locked, the HSE on and the CSI off",
                  all_registers);
    bench.verdict("every rate measured against the LSE inside its derived bound (120 ppm crystal, 16020 HSI)",
                  all_rates);
}

// =============================================================================
// b - PLL2 and PLL3 through the switches
// =============================================================================
using L1 = Lptim<1>;
using L2 = Lptim<2>;

/// LPTIM1 on PLL3's R through /128 (2 MHz / 128 = 15625 Hz, a wrap every
/// 4.2 s) and LPTIM2 on the LSE through /2 (16384 Hz, a wrap every 4 s),
/// both free-running to 0xFFFF. False when either does not come up.
bool counters_up() {
    L1::init();
    (void)L1::kernel_clock<LptimClock::pll3_r>(clock);
    L2::init();
    L2::kernel_clock(LptimClock::lse);
    return lptim_bring_up<L1>({.prescaler = LptimPrescaler::div128}, 0u, 0xFFFFu) && L1::start_continuous() &&
           lptim_bring_up<L2>({.prescaler = LptimPrescaler::div2}, 0u, 0xFFFFu) && L2::start_continuous();
}
void counters_down() {
    L1::release();
    L2::release();
}

/// The two counts summed across their wraps: polled far more often than
/// either wraps (4 s), each poll adds the 16-bit difference since the last.
struct Tally {
    uint16_t last1 = 0;
    uint16_t last2 = 0;
    uint32_t pll = 0;
    uint32_t lse = 0;
    bool ok = true;

    /// Start at an LSE edge: LPTIM2 seen to move, LPTIM1 read right after.
    void start() {
        const std::optional<uint16_t> e = edge();
        const std::optional<uint16_t> a = L1::count();
        ok = e.has_value() && a.has_value();
        last2 = e.value_or(0);
        last1 = a.value_or(0);
        pll = 0;
        lse = 0;
    }
    void poll() {
        const std::optional<uint16_t> b = L2::count();
        const std::optional<uint16_t> a = L1::count();
        add(a, b);
    }
    /// End at an LSE edge, as start().
    void finish() {
        const std::optional<uint16_t> e = edge();
        const std::optional<uint16_t> a = L1::count();
        add(a, e);
    }

private:
    void add(std::optional<uint16_t> a, std::optional<uint16_t> b) {
        if (!a || !b) {
            ok = false;
            return;
        }
        pll += static_cast<uint16_t>(*a - last1);
        lse += static_cast<uint16_t>(*b - last2);
        last1 = *a;
        last2 = *b;
    }
    /// LPTIM2's next count change, bounded by two of its periods at the
    /// top rate's ruler (122 us each).
    static std::optional<uint16_t> edge() {
        const std::optional<uint16_t> v0 = L2::count();
        if (!v0) {
            return std::nullopt;
        }
        std::optional<uint16_t> v = v0;
        const bool moved = wait_until<Ruler>([&] {
            v = L2::count();
            return v && *v != *v0;
        }, 250u);
        return moved ? v : std::nullopt;
    }
};

/// PLL3's R rate from a tally, in Hz: pll x 128 counts over lse x 2 LSE
/// periods.
uint32_t pll3r_hz(const Tally& t) {
    return t.lse == 0u ? 0u
                       : static_cast<uint32_t>(static_cast<uint64_t>(t.pll) * 128u * board::lse_hz / (2u * t.lse));
}

// THE BOUND, DERIVED. PLL3's R is the 8 MHz crystal times the exact ratio
// the pack wrote; LPTIM2 counts the LSE crystal: 50 ppm each. The window
// is at least 3 s of LSE (49152 counts of LPTIM2), so LPTIM1 counts at
// least 46875: one count lost or gained at each end, 43 ppm; LPTIM2's ends
// are its own edges, each read within a poll's turn (two double reads, a
// microsecond: under 1 ppm of 3 s). 50 + 50 + 43 + 1 = 144: 150 ppm. What
// it catches: 150 ppm of 3 s is 450 us - PLL3 stopped by the 80 switches
// for 5.7 us each on average, far under a lock time (DS14258 table 48),
// would fail it.
constexpr uint32_t window_lse_counts = 49'152u;
constexpr uint32_t count_ppm = 150u;   // 50 + 50 + 43 + 1 = 144 ppm, rounded up
constexpr uint8_t switches = 80u;

/// PLL2's and PLL3's lock flags.
constexpr uint32_t kernel_flags = Rcc::pll_lock_flag(2) | Rcc::pll_lock_flag(3);

/// The silicon's own count of locks (11.8.16 to 11.8.18): PLLxRDYF is set
/// at a lock while PLLxRDYIE is set. The RCC's line is kept off in the
/// NVIC, so the enable bits raise no interrupt and the flags stand as a
/// record; constructed with the flags cleared, the enables as they were
/// put back and the flags cleared again at the end.
struct LockWatch {
    uint32_t saved = 0;
    uint32_t at_start = 0;
    LockWatch() {
        Nvic::disable(Rcc::irq());
        saved = Rcc::lock_flags_watched();
        Rcc::lock_flags_watch(saved | kernel_flags);
        Rcc::clear_lock_flags(kernel_flags);
        at_start = Rcc::lock_flags() & kernel_flags;
    }
    ~LockWatch() {
        Rcc::lock_flags_watch(saved);
        Rcc::clear_lock_flags(kernel_flags);
        Nvic::clear_pending(Rcc::irq());
    }
    static uint32_t now() { return Rcc::lock_flags() & kernel_flags; }
};

bool config_matches(uint8_t i, const PllConfig& want, PllRoot root) {
    const PllConfig got = Rcc::pll_config(i);
    print(serial, "  PLL", i, ": root ", Rcc::pll_source(i), " M ", got.m, " N ", got.n, " P ", got.p, " Q ", got.q,
          " R ", got.r, "; the pack's: root ", static_cast<uint8_t>(root), " M ", want.m, " N ", want.n, " P ", want.p,
          " Q ", want.q, " R ", want.r, "; ready ", Rcc::pll_ready(i) ? 1 : 0, crlf);
    return got.m == want.m && got.n == want.n && got.p == want.p && got.q == want.q && got.r == want.r &&
           got.rge == want.rge && got.medium == want.medium && Rcc::pll_source(i) == static_cast<uint8_t>(root) &&
           Rcc::pll_ready(i);
}

void tb_kernels_through() {
    if (!need_lse()) {
        return;
    }
    console_drain();
    const bool up = counters_up();
    uint32_t start_flags = 0;
    uint32_t end_flags = 0;
    Tally t;
    uint8_t done = 0;
    bool always_locked = true;
    {
        LockWatch w;
        start_flags = w.at_start;
        t.start();
        for (uint8_t k = 0; k < switches; ++k) {
            const uint8_t to = static_cast<uint8_t>((k + 1u) % SysClock::rate_count);
            done = static_cast<uint8_t>(done + (Round::set_index(to) == RateChange::done ? 1u : 0u));
            always_locked =
                always_locked && (RCC->CR & SysClock::kernel_pll_ready_bits) == SysClock::kernel_pll_ready_bits;
            t.poll();
        }
        end_flags = LockWatch::now();
    }
    const bool long_enough = wait_until<Ruler>([&] {
        t.poll();
        return t.lse >= window_lse_counts;
    }, 5'000'000u);
    t.finish();
    counters_down();
    (void)Round::set_index(top_index);
    const uint32_t hz = pll3r_hz(t);
    const uint32_t ppm = ppm_off(hz, SysClock::pll3_r_hz);
    print(serial, "  ", done, " of ", switches, " switches done; LPTIM1 ", t.pll, " counts on PLL3's R over ", t.lse,
          " LPTIM2 counts of the LSE / 2: PLL3's R ", hz, " Hz, ", ppm, " ppm (bound ", count_ppm, "); lock flags ",
          hex(start_flags), " at the start, ", hex(end_flags), " after the switches", crlf);
    bench.verdict("both counters up, every read agreed, a window of 3 s at least", up && t.ok && long_enough);
    bench.verdict("every switch done", done == switches);
    bench.verdict("PLL2RDYF and PLL3RDYF clear once cleared, and still clear after the 80 switches: neither PLL locked "
                  "again, so neither stopped",
                  start_flags == 0u && end_flags == 0u);
    bench.verdict("PLL2RDY and PLL3RDY read high after every switch", always_locked);
    bench.verdict("PLL3's R counted across the 80 switches inside 150 ppm of 2 MHz: it never stopped", ppm <= count_ppm);
    bench.verdict("PLL2's and PLL3's registers the pack's, PLL1SRC the HSE's code",
                  config_matches(2, SysClock::pll2_config, SysClock::pll2_root) &&
                      config_matches(3, SysClock::pll3_config, SysClock::pll3_root) &&
                      Rcc::pll1_source() == SysClock::pll1_idle_src);
}

// =============================================================================
// c - the users at each rate
// =============================================================================
//
// THE BOUNDS, DERIVED.
//  - The tick: Ticker::ticks() across 32768 LSE periods, LPTIM2 on the LSE
//    undivided (1 s): 1000 ticks, one more or less for the two ends' phase;
//    on the crystal 100 ppm more (0.1 tick), on the HSI table 45's 1.6 %
//    (16 ticks): 1 and 17.
//  - delay_us(clock, 500), masked, on the cycle counter at the rate, its
//    answer true (500 us is under one SysTick period at every rate, 4000
//    of the 8 MHz rate's 8000 cycles): at least 500 x hz / 1 MHz cycles
//    (cortexm/delay.hpp: every conversion error lands late, and the rates
//    are whole megahertz), at most that and its overshoot. The code is
//    warmed by one call first, so the timed one fetches from the cache.
//    The overshoot, from the release listing: between the two cycle-counter
//    reads and outside the SysTick deltas the loop sums, the call and 32
//    instructions of the wait before its first VAL read (the entry's push,
//    the refusal tests, the snapshot of the count, the two flags
//    rate_settled() reads with no Stop's mark standing, the index, LOAD
//    and the count again, the table's lookup, the cap), one turn of the
//    loop past the deadline (14) and the 11 of the exit, the pop with the
//    pc among them: 58 instructions. Each costs at most 4 cycles on the
//    Cortex-M33 from a warm cache but the push of seven words, 8, and the
//    pop of seven with the pc, 12 (1 + N and the pipeline's refill):
//    56 x 4 + 8 + 12 = 244: 250.
//  - The I2C host on the PCLK: TIMINGR reads the word i2c_timing_for()
//    solves for Sm at the rate, the kernel rate the host holds the rate. The
//    bus is stated (twi_bus): with the standard's 1000 ns of rise Sm wants
//    1250 ns of tSCLDEL, and the field holds 256 kernel periods, 1024 ns at
//    250 MHz - the PCLK makes Sm only up to 204.8 MHz there.
//  - SPI1 on the HSI and SPI6 on PLL2's Q: 256 frames at kernel / 128 take
//    256 x 1024 kernel periods, in core cycles at the rate - the difference
//    of a 320-frame run and a 64-frame one, so the fixed parts fall out.
//    The divider keeps a frame at 164 core cycles or more at the slowest
//    pair (8 MHz core, 50 MHz kernel: 1024 x 8 / 50), several turns of the
//    polled loop, so the FIFO never runs dry and frames go back to back.
//    The reach is test_stm32h5_pll's letter d's: two kernel periods and two
//    turns of the polled loop (a register read and 12 cycles), and one
//    cycle of truncation. Where the core and the kernel run from two
//    oscillators, one of them the HSI, its tolerance is added: 1.6 % of the
//    span (DS14258 table 45, -20 to 105 C and the supply). Both on the
//    crystal, or both on the HSI, nothing is.
constexpr uint32_t tick_window = 32'768u;
constexpr uint32_t delay_us_asked = 500u;
constexpr uint32_t delay_overshoot_cycles = 250u;   // 56 x 4 + 8 + 12 = 244, rounded up
constexpr uint32_t loop_cycles = 12u;
constexpr uint32_t hsi_tolerance_permille = 16u;
/// The bus the I2C host is told of: Fm's edges, Sm's set-up time. Nothing is
/// on the pads: what is judged is the word the rate solves for.
constexpr I2cBusTiming twi_bus{.rise_ns = 300, .fall_ns = 300, .setup_ns = 250, .sync_ns = 0};

uint8_t spi_rx[320];

template <typename H>
uint32_t spi_run(uint16_t n, bool& ok) {
    typename H::Request r{};
    r.rx = lend<Lease::reply>(spi_rx);
    r.len = n;
    r.clock = SpiClock::div128;
    InterruptGuard g;
    const uint32_t t0 = CycleCounter::now();
    ok = H::start(r) && H::status() == spi_ok;
    return CycleCounter::now() - t0;
}

template <typename H>
uint32_t sr_read_cycles() {
    InterruptGuard g;
    const uint32_t t0 = CycleCounter::now();
    for (uint8_t i = 0; i < 64u; ++i) {
        (void)H::Resource::regs().SR;
    }
    return (CycleCounter::now() - t0 + 63u) / 64u;
}

/// One host, brought up at the rate in force, timed: the frames' cycles
/// against 256 x 1024 kernel periods at the rate.
template <typename H>
bool spi_line(const char* name, uint32_t ker, bool kernel_on_hsi) {
    const uint32_t hz = SysClock::hz();
    bool o1 = false;
    bool o2 = false;
    (void)spi_run<H>(64, o1);   // the setting written once, the code warm
    const uint32_t c1 = spi_run<H>(64, o1);
    const uint32_t c2 = spi_run<H>(320, o2);
    const uint32_t rd = sr_read_cycles<H>();
    const uint64_t want = 256ULL * 1024u * hz / ker;
    const uint32_t diff = c2 - c1;
    const bool core_on_hsi = !SysClock::rate_from_crystal(SysClock::rate_index());
    const uint32_t drift =
        kernel_on_hsi != core_on_hsi ? static_cast<uint32_t>(want * hsi_tolerance_permille / 1000u) : 0u;
    const uint32_t bound = 2u * ((hz + ker - 1u) / ker) + 2u * (rd + loop_cycles) + 1u + drift;
    print(serial, "  ", name, " at ", hz, " Hz: core rate committed ", H::core_hz(), ", kernel ", H::reference_hz(),
          " Hz; 256 frames ", diff, " cycles against ", static_cast<uint32_t>(want), " (bound ", bound, ")", crlf);
    return o1 && o2 && H::reference_hz() == ker && udiff(diff, static_cast<uint32_t>(want)) <= bound;
}

/// One host brought up ONCE, at the top rate, then carried through every
/// rate by the rounds alone: at each, the core rate its commit() recorded
/// - what its polled bounds and the select's delays count in - must be the
/// rate's, and its frames must take their kernel periods.
template <typename H>
bool spi_through(const char* name, uint32_t ker, bool kernel_on_hsi, bool& committed) {
    console_drain();
    const bool at_top = Round::set_index(top_index) == RateChange::done;
    const bool up = at_top && H::init(clock);
    bool all = up;
    for (uint8_t i = 0; up && i < SysClock::rate_count; ++i) {
        console_drain();
        const bool done = Round::set_index(i) == RateChange::done;
        committed = committed && H::core_hz() == SysClock::rate_hz(i);
        const bool line = spi_line<H>(name, ker, kernel_on_hsi);   // every rate printed, whatever the one before
        all = all && done && line;
    }
    H::release();
    return all;
}

struct UsersAt {
    uint32_t ticks = 0;
    uint32_t delay_cycles = 0;
    bool delay_served = false;
    bool twi = false;
};

UsersAt users_at(uint8_t i) {
    UsersAt u{};
    console_drain();
    (void)Round::set_index(i);
    const uint32_t hz = SysClock::hz();
    // The tick against the LSE.
    L2::init();
    L2::kernel_clock(LptimClock::lse);
    if (lptim_bring_up<L2>({.prescaler = LptimPrescaler::div1}, 0u, 0xFFFFu) && L2::start_continuous()) {
        const std::optional<uint16_t> a = L2::count();
        if (a) {
            std::optional<uint16_t> v = a;
            (void)wait_until<Ruler>([&] { v = L2::count(); return v && *v != *a; }, 250u);
            const uint32_t t0 = Ticker::ticks();
            const uint16_t s = v.value_or(*a);
            (void)wait_until<Ruler>([&] {
                v = L2::count();
                return v && static_cast<uint16_t>(*v - s) >= tick_window;
            }, 2'000'000u);
            u.ticks = Ticker::ticks() - t0;
        }
    }
    L2::release();
    // delay_us(), masked, warmed by one call.
    {
        InterruptGuard g;
        const bool warm = delay_us(clock, delay_us_asked);
        const uint32_t t0 = CycleCounter::now();
        const bool served = delay_us(clock, delay_us_asked);
        u.delay_cycles = CycleCounter::now() - t0;
        u.delay_served = warm && served;
    }
    // The I2C host on the PCLK: the word for Sm at this rate.
    const std::optional<I2cTiming> sm = i2c_timing_for(hz, I2cSpeed::standard_100k, {}, twi_bus);
    u.twi = Wire::kernel_hz() == SysClock::pclk1_hz() && SysClock::pclk1_hz() == hz && sm.has_value() && Wire::speed_ok(I2cSpeed::standard_100k) &&
            I2c<2>::timing_reg() == i2c_timingr(*sm);
    const uint32_t floor = delay_us_asked * (hz / 1'000'000u);
    print(serial, "  at ", hz, " Hz: ", u.ticks, " ticks in 1 s of LSE, delay_us(500) ",
          u.delay_served ? "served, " : "REFUSED, ", u.delay_cycles, " cycles (", floor, " to ",
          floor + delay_overshoot_cycles, "), TIMINGR ", hex(I2c<2>::timing_reg()), crlf);
    return u;
}

void tc_users() {
    if (!need_lse()) {
        return;
    }
    const bool wire_up = Wire::init(clock, I2cClock::pclk, {}, twi_bus);
    bool ticks_ok = true;
    bool delay_ok = true;
    bool twi_ok = true;
    for (uint8_t i = 0; i < SysClock::rate_count; ++i) {
        const UsersAt u = users_at(i);
        const uint32_t floor = delay_us_asked * (SysClock::rate_hz(i) / 1'000'000u);
        const uint32_t tick_bound = SysClock::rate_from_crystal(i) ? 1u : 17u;
        ticks_ok = ticks_ok && udiff(u.ticks, 1000u) <= tick_bound;
        delay_ok = delay_ok && u.delay_served && u.delay_cycles >= floor &&
                   u.delay_cycles <= floor + delay_overshoot_cycles;
        twi_ok = twi_ok && u.twi;
    }
    Wire::release();
    // The SPI hosts, one on the pads at a time.
    bool committed = true;
    const bool spi_hsi = spi_through<SpiHsi>("SPI1 on the HSI", hsi_undivided_hz >> SysClock::hsidiv, true, committed);
    bool spi_pll = false;
    if constexpr (spi3_for_spi6) {
        spi_pll = spi_through<SpiPll>("SPI3 on PLL2's P", spi_pll_kernel_hz, false, committed);
    } else {
        spi_pll = spi_through<SpiPll>("SPI6 on PLL2's Q", SysClock::pll2_q_hz, false, committed);
    }
    (void)Round::set_index(top_index);
    bench.verdict("the I2C host up on the PCLK", wire_up);
    // The tick: 1000 ticks in 1 s, +- 1 for the ends' phase (the crystals'
    // 100 ppm of 1000 = 0.1 tick); on the HSI 1.6 % of 1000 = 16, + 1 = 17.
    bench.verdict("the tick at every rate: 1000 in 1 s of LSE, within 1 (crystal) or 17 (HSI)", ticks_ok);
    // delay_us(500): served, 500 x MHz cycles at least, + 150 at most (36 x 4 = 144, above).
    bench.verdict("delay_us(clock, 500) at every rate: served, at least 500 us, at most 150 cycles more", delay_ok);
    bench.verdict("the I2C host's TIMINGR at every rate the Sm word solved for it, its kernel rate the rate", twi_ok);
    if constexpr (spi3_for_spi6) {
        bench.verdict("SPI1 and SPI3, each brought up once at 250 MHz: at every rate the core rate commit() recorded "
                      "is the rate",
                      committed);
        bench.verdict("SPI1 on the HSI and SPI3 on PLL2's P at every rate: 256 frames in 256 x 1024 kernel periods, "
                      "the HSI's 1.6 % apart where the two clocks are two oscillators",
                      spi_hsi && spi_pll);
    } else {
        bench.verdict("SPI1 and SPI6, each brought up once at 250 MHz: at every rate the core rate commit() recorded is "
                      "the rate",
                      committed);
        bench.verdict("SPI1 on the HSI and SPI6 on PLL2's Q at every rate: 256 frames in 256 x 1024 kernel periods, "
                      "the HSI's 1.6 % apart where the two clocks are two oscillators",
                      spi_hsi && spi_pll);
    }
}

// =============================================================================
// d - a refused round
// =============================================================================

/// The registers a switch writes, as they stand.
struct Snapshot {
    uint32_t cr;
    uint32_t cfgr1;
    uint32_t pll1cfgr;
    uint32_t pll1divr;
    uint32_t acr;
    uint32_t voscr;
    uint8_t index;
    static Snapshot now() {
        return {RCC->CR, RCC->CFGR1, RCC->PLL1CFGR, RCC->PLL1DIVR, FLASH->ACR, PWR->VOSCR, SysClock::rate_index()};
    }
    bool operator==(const Snapshot&) const = default;
};

void td_refused() {
    console_drain();
    (void)Round::set_index(top_index);
    const uint8_t to = low_index;
    Gate::answer = ClockReady::cannot;
    const Snapshot s0 = Snapshot::now();
    const RateChange r1 = Round::set_index(to);
    const Snapshot s1 = Snapshot::now();
    Gate::answer = ClockReady::busy;
    const RateChange r2 = Round::set_index(to);
    const Snapshot s2 = Snapshot::now();
    Gate::answer = ClockReady::ready;
    const RateChange r3 = Round::set_index(to);
    const bool moved = SysClock::rate_index() == to;
    (void)Round::set_index(top_index);
    bench.verdict("a user that cannot follow: the round refused, RCC_CR, CFGR1, PLL1's registers, the flash's ACR and "
                  "VOSCR untouched",
                  r1 == RateChange::refused && s1 == s0);
    bench.verdict("a user busy past the deadline: the round busy, nothing moved", r2 == RateChange::busy && s2 == s0);
    bench.verdict("the user ready: the round done, at the rate asked", r3 == RateChange::done && moved);
}

// =============================================================================
// e - a Stop at each rate and the way back
// =============================================================================
using Site = Stm32h5SleepSite<SysClock>;

/// One Stop at SVOS3, 5 ms long, ended by LPTIM2 on the LSE, and the
/// site's resume_clock() - the clock's restore() - masked from before the
/// WFI to after it.
struct StopTrip {
    bool armed = false;
    bool stopped = false;
    bool restored = false;
    uint32_t woke = 0;
    uint32_t after = 0;
};

StopTrip stop_trip() {
    constexpr uint16_t periods = 164u;   // 5 ms of LSE
    StopTrip t;
    console_drain();
    L2::init();
    L2::kernel_clock(LptimClock::lse);
    t.armed = lptim_bring_up<L2>({.prescaler = LptimPrescaler::div1}, LptimFlag::arrm, periods) && L2::wake_line(true);
    if (!t.armed) {
        L2::release();   // no wake armed: no Stop, the letter's verdict fails
        return t;
    }
    Nvic::clear_pending(L2::irq());
    Nvic::enable(L2::irq());
    Ticker::pause();
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    Pwr::clear_mode_flags();
    __disable_irq();
    (void)L2::start_continuous();
    (void)Pwr::arm(PwrMode::stop, StopConfig{});
    __DSB();
    __WFI();
    t.woke = RCC->CR;
    (void)Pwr::arm(PwrMode::sleep);
    t.restored = Site::resume_clock();
    t.after = RCC->CR;
    __enable_irq();
    Ticker::resume();
    Ticker::advance(periods * 1000u / board::lse_hz);
    Nvic::disable(L2::irq());
    L2::release();
    t.stopped = Pwr::stop_flag();
    return t;
}

void te_stop() {
    if (!need_lse()) {
        return;
    }
    constexpr uint32_t pll_on = RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON;
    bool all_stopped = true;
    bool all_cleared = true;
    bool all_back = true;
    for (uint8_t i = 0; i < SysClock::rate_count; ++i) {
        console_drain();
        const bool done = Round::set_index(i) == RateChange::done;
        const StopTrip t = stop_trip();
        const bool back = done && t.restored && registers_of(i) && SysClock::rate_index() == i;
        print(serial, "  rate ", static_cast<uint32_t>(i), ": RCC_CR at the wake ", hex(t.woke), ", after restore() ",
              hex(t.after), back ? "" : " NOT BACK", crlf);
        all_stopped = all_stopped && t.armed && t.stopped;
        all_cleared = all_cleared && (t.woke & pll_on) == 0u;
        all_back = all_back && back;
    }
    (void)Round::set_index(top_index);
    bench.verdict("a Stop at every rate, its wake armed first (STOPF read)", all_stopped);
    bench.verdict("every PLL off at the wake (RM0481 11.4.9)", all_cleared);
    bench.verdict("restore() puts each rate back: SWS, the scale, the wait states, PLL1SRC, PLL2 and PLL3 locked",
                  all_back);
}

// =============================================================================
// f - the cost of a switch
// =============================================================================
//
// Printed, not judged against a figure: the switch's span is the Gate's two
// stamps, its prepare() (the last before the sequence) to its commit() (the
// last after it, so the users' commit()s are in), in core cycles that ran
// at two rates - so a bracket of
// microseconds, its cycles at the faster rate and at the slower. The
// masked part is Pwr::set_scale() timed alone at the HSI rate, both ways.
// Each switch is judged done.
uint32_t us_down(uint32_t cycles, uint32_t hz) { return cycles / (hz / 1'000'000u); }
uint32_t us_up(uint32_t cycles, uint32_t hz) { return (cycles + hz / 1'000'000u - 1u) / (hz / 1'000'000u); }

void tf_cost() {
    struct Span {
        uint8_t from;
        uint8_t to;
        uint32_t cycles;
        bool done;
    };
    Span spans[12];
    uint8_t n = 0;
    for (uint8_t a = 0; a < SysClock::rate_count; ++a) {
        for (uint8_t b = 0; b < SysClock::rate_count; ++b) {
            if (a == b) {
                continue;
            }
            console_drain();
            const bool there = Round::set_index(a) == RateChange::done;
            console_drain();
            const bool done = Round::set_index(b) == RateChange::done;
            spans[n++] = {a, b, Gate::committed - Gate::prepared, there && done};
        }
    }
    // The masked part, at the HSI rate: VOS3 to VOS0 and back.
    console_drain();
    (void)Round::set_index(low_index);
    uint32_t up = 0;
    uint32_t down = 0;
    bool scale_ok = false;
    {
        InterruptGuard g;   // nothing else runs between the two changes
        const uint32_t t0 = CycleCounter::now();
        const bool u = Pwr::set_scale(VoltageScale::vos0);
        const uint32_t t1 = CycleCounter::now();
        const bool d = Pwr::set_scale(VoltageScale::vos3);
        const uint32_t t2 = CycleCounter::now();
        up = t1 - t0;
        down = t2 - t1;
        scale_ok = u && d && Pwr::active_scale() == VoltageScale::vos3;
    }
    (void)Round::set_index(top_index);
    bool all = true;
    for (uint8_t k = 0; k < n; ++k) {
        const uint32_t f0 = SysClock::rate_hz(spans[k].from);
        const uint32_t f1 = SysClock::rate_hz(spans[k].to);
        const uint32_t lo = f0 < f1 ? f0 : f1;
        const uint32_t hi = f0 < f1 ? f1 : f0;
        print(serial, "  ", f0 / 1'000'000u, " -> ", f1 / 1'000'000u, " MHz: ", spans[k].cycles, " cycles, ",
              us_down(spans[k].cycles, hi), " to ", us_up(spans[k].cycles, lo), " us", spans[k].done ? "" : " NOT DONE",
              crlf);
        all = all && spans[k].done;
    }
    print(serial, "  the masked part at 32 MHz: VOS3 to VOS0 ", up, " cycles (", us_up(up, Low::hz), " us), back ",
          down, " cycles (", us_up(down, Low::hz), " us)", crlf);
    bench.verdict("all twelve switches done", all && n == 12u);
    bench.verdict("the scale change alone, both ways, settled", scale_ok);
}

// =============================================================================
// g - a kernel PLL found stopped
// =============================================================================
//
// THE BOUND, DERIVED: letter b's, over a window of at least 2 s (32768
// counts of LPTIM2): LPTIM1 counts at least 31250, one count at each end
// 64 ppm, the crystals 100, the poll 1: 165 - 170 ppm.
constexpr uint32_t short_window = 32'768u;
constexpr uint32_t short_ppm = 170u;   // 50 + 50 + 64 + 1 = 165 ppm, rounded up

void tg_revive() {
    if (!need_lse()) {
        return;
    }
    console_drain();
    const bool at_low = Round::set_index(low_index) == RateChange::done;
    uint32_t start_flags = 0;
    uint32_t end_flags = 0;
    bool off = false;
    RateChange r = RateChange::refused;
    {
        LockWatch w;
        start_flags = w.at_start;
        Rcc::pll_enable(2, false);
        Rcc::pll_enable(3, false);
        off = Rcc::pll_wait(2, false) && Rcc::pll_wait(3, false);
        r = Round::set_index(top_index);
        end_flags = LockWatch::now();
    }
    const bool locked = Rcc::pll_ready(2) && Rcc::pll_ready(3);
    const bool regs = config_matches(2, SysClock::pll2_config, SysClock::pll2_root) &&
                      config_matches(3, SysClock::pll3_config, SysClock::pll3_root);
    const bool up = counters_up();
    Tally t;
    t.start();
    const bool long_enough = wait_until<Ruler>([&] {
        t.poll();
        return t.lse >= short_window;
    }, 4'000'000u);
    t.finish();
    counters_down();
    const uint32_t hz = pll3r_hz(t);
    const uint32_t ppm = ppm_off(hz, SysClock::pll3_r_hz);
    print(serial, "  PLL3's R ", hz, " Hz after the round, ", ppm, " ppm (bound ", short_ppm, ")", crlf);
    bench.verdict("at the HSI rate, PLL2 and PLL3 turned off by Rcc::pll_enable(), their ready flags low",
                  at_low && off);
    bench.verdict("a round to 250 MHz done, PLL2 and PLL3 locked again", r == RateChange::done && locked);
    print(serial, "  lock flags ", hex(start_flags), " at the start, ", hex(end_flags), " after the round", crlf);
    bench.verdict("PLL2RDYF and PLL3RDYF clear at the start and SET by the revive: letter b's instrument sees a lock",
                  start_flags == 0u && end_flags == kernel_flags);
    bench.verdict("their registers the pack's", regs);
    bench.verdict("PLL3's R measured against the LSE inside 170 ppm of 2 MHz",
                  up && t.ok && long_enough && ppm <= short_ppm);
}

// =============================================================================
// h - restore() alone
// =============================================================================

/// The clock's registers a restore() would write: RCC_CR, CFGR1 and the
/// three PLLs' configuration and dividers.
struct ClockRegs {
    uint32_t cr;
    uint32_t cfgr1;
    uint32_t pll[6];
    static ClockRegs now() {
        return {RCC->CR,
                RCC->CFGR1,
                {RCC->PLL1CFGR, RCC->PLL1DIVR, RCC->PLL2CFGR, RCC->PLL2DIVR, RCC->PLL3CFGR, RCC->PLL3DIVR}};
    }
    bool operator==(const ClockRegs&) const = default;
};

void th_restore() {
    console_drain();
    const bool at_low = Round::set_index(low_index) == RateChange::done;
    Rcc::pll_enable(2, false);
    Rcc::pll_enable(3, false);
    const bool off = Rcc::pll_wait(2, false) && Rcc::pll_wait(3, false);
    const bool not_lost = !SysClock::kernel_lost();
    const bool restored = SysClock::restore();
    const bool back = restored && SysClock::rate_index() == low_index && registers_of(low_index) &&
                      config_matches(2, SysClock::pll2_config, SysClock::pll2_root) &&
                      config_matches(3, SysClock::pll3_config, SysClock::pll3_root);
    bool quiet = true;
    for (uint8_t i = 0; i < SysClock::rate_count; ++i) {
        console_drain();
        const bool done = Round::set_index(i) == RateChange::done;
        const ClockRegs r0 = ClockRegs::now();
        Site::disarm();
        const ClockRegs r1 = ClockRegs::now();
        print(serial, "  rate ", static_cast<uint32_t>(i), ": RCC_CR ", hex(r0.cr), " before disarm(), ", hex(r1.cr),
              " after", crlf);
        quiet = quiet && done && r0 == r1;
    }
    (void)Round::set_index(top_index);
    bench.verdict("at the HSI rate, PLL2 and PLL3 turned off by Rcc::pll_enable(), nothing known lost",
                  at_low && off && not_lost);
    bench.verdict("restore() starts both again: locked, the pack's registers, the rate's registers", back);
    bench.verdict("the sleep site's disarm() at every rate, nothing stopped: RCC_CR, CFGR1 and the PLLs' registers "
                  "as they were",
                  quiet);
}

// =============================================================================
// i - a crystal's fall inside a delay_us() in progress
// =============================================================================
//
// No letter can stop the crystal, so the fall is staged by hand from an
// interrupt that lands inside a delay_us(clock, 500) of main context: the
// tick's own, at the first SysTick wrap after the wait began. Its handler
// does to the chip what the clock security system does (RM0481 11.4.10:
// SYSCLK to the HSI at the HSIDIV it holds, the HSE off and every PLL it
// fed off - PLL1, and PLL2 and PLL3, which this pack runs on the crystal;
// the scale, the prescalers and the latency kept) and runs the failure
// body whole through its flag's seam (SysClock::failure_isr<StagedCss>(),
// a flag that stands and a clear that clears nothing). The body records
// the fall - the HSI's 32 MHz, the pack's `Low` - and restarts the tick
// there: a new SysTick LOAD and VAL cleared, under the wait. The wait must
// see it (cortexm/delay.hpp: the clock's rate_changes() moved) and start
// again in full at 32 cycles a microsecond.
//
// Two falls: from 250 MHz (to a clock some eight times slower) and from
// the bare crystal's 8 MHz (to one four times FASTER). The wait starts
// when SysTick's VAL is 100 to 200 us before the wrap, so the handler
// lands that far in.
//
// THE RULER is LPTIM2 on the LSE through /1, in periods of P = 1 / 32768
// s = 30.518 us, which no change of HCLK moves: four reads - t0 before the
// call, h0 and h1 at the handler's entry and exit, t1 after the return. A
// span of n periods between two reads is a time T with (n - 1) P < T <
// (n + 1) P; the crystal's own tens of ppm are under a thousandth of a
// period over these spans.
//
// THE BOUNDS, DERIVED.
//  - The whole wait, t0 to t1, AT LEAST the 500 us asked: T >= 500 us
//    reads n > 500 / 30.518 - 1 = 15.4, so n >= 16. The repaired wait
//    lasts the 100 to 200 us before the fall, the handler, and 16000 HSI
//    cycles after it, at least 16000 / (32 MHz x 1.01602) = 492.1 us at
//    the HSI's fastest (letter a's 16020 ppm): T > 592 us. The wait of the
//    tree before the repair read the cleared VAL as a period gone by and
//    answered at its next poll: T = 100 to 200 us and the handler (some
//    tens of us), under 300 us: n < 300 / 30.518 + 1 = 10.8, at most 10
//    - the verdict fails it.
//  - The wait after the fall alone, h1 to t1, started again IN FULL: the
//    16000 cycles, 492.1 us at the HSI's fastest and 508.1 us at its
//    slowest, and around them what the release listing runs outside the
//    counted cycles, counted there: the handler's tail after h1 (3), the
//    interrupted turn's rest (at most 17 instructions, landing just after
//    the turn's count read: the turn's tail, the next turn's VAL and count
//    reads and the branch out), the restart (7), the last turn past the
//    deadline (14), the loop's exit and the return (11, the ldmia among
//    them) and the caller's 14 up to t1's read of LPTIM2's counter (the
//    call to count() and its first two reads): 66 instructions. Each
//    costs at most 4 cycles but the ldmia, 12; the exception's return,
//    30 at most (an extended frame's 26 words unstacked); and every cache
//    line on the path filled anew, 6 lines at 20 cycles, 120. That is
//    65 x 4 + 12 + 30 + 120 = 422 cycles, 13.4 us at the slowest HSI's
//    31.49 MHz: 492.1 .. 521.5 us. So n > 492.1 / 30.518 - 1 = 15.1 and
//    n < 521.5 / 30.518 + 1 = 18.1: 16 to 18 periods. One that ended at
//    once reads 0 or 1; one that started again twice, 32 or more.
//  - After the body: the record the HSI's rate (its index, 32 MHz, the
//    state `failed`) and SysTick's reload 31999; then follow_failure()
//    answers `failed` - PLL2 and PLL3 fed by the dead crystal stay stopped
//    (stm32h5/clock.hpp) - and the round back to 250 MHz is done, the
//    kernel PLLs running again (registers_of()).
// The span before the fall (t0 to h0) and the handler's own (h0 to h1)
// are printed, not judged.
struct StagedCss {
    static bool css_failed() { return true; }
    static void clear_css() {}
};

constexpr uint32_t fall_asked_us = 500u;
constexpr uint32_t fall_lead_us = 200u;   // the wait begins 100 to 200 us before the wrap
constexpr uint16_t fall_whole_min = 16u;   // 500 / 30.518 - 1 = 15.4
constexpr uint16_t fall_after_min = 16u;   // 492.1 / 30.518 - 1 = 15.1
constexpr uint16_t fall_after_max = 18u;   // 521.5 / 30.518 + 1 = 18.1

volatile bool fall_armed = false;
volatile bool fall_staged = false;
volatile bool fall_body = false;
volatile bool fall_in_wait = false;   // main is between its ruler's read and the call's return
volatile bool fall_inside = false;    // the handler found main there
volatile uint16_t fall_h0 = 0;
volatile uint16_t fall_h1 = 0;
volatile bool fall_h_read = false;   // both of the handler's ruler reads answered

/// What 11.4.10 leaves: SYSCLK on the HSI, PLL1, PLL2, PLL3 and the HSE
/// off. False when a bounded wait ran out.
bool stage_fall() {
    Rcc::hsi_enable(true);
    bool ok = Rcc::hsi_wait_ready();
    Rcc::sysclk_select(SysclkSource::hsi);
    ok = Rcc::sysclk_wait(SysclkSource::hsi) && ok;
    Rcc::pll1_enable(false);
    Rcc::pll_enable(2u, false);
    Rcc::pll_enable(3u, false);
    ok = Rcc::pll1_wait(false) && ok;
    Rcc::hse_disable();
    return ok && Rcc::sysclk_status() == SysclkSource::hsi;
}

/// The tick's handler, and the staged fall when a letter armed it.
void on_tick() {
    Ticker::tick();
    if (fall_armed) {
        fall_armed = false;
        fall_inside = fall_in_wait;
        const std::optional<uint16_t> h0 = L2::count();
        fall_staged = stage_fall();
        fall_body = SysClock::failure_isr<StagedCss>();
        const std::optional<uint16_t> h1 = L2::count();
        fall_h0 = h0.value_or(0);
        fall_h1 = h1.value_or(0);
        fall_h_read = h0.has_value() && h1.has_value();
    }
}

struct FallRun {
    bool from_done = false;
    bool phased = false;
    bool inside = false;
    bool read = false;
    bool served = false;
    bool staged = false;
    bool body = false;
    bool record = false;
    bool followed = false;
    bool back = false;
    uint16_t before = 0;
    uint16_t handler = 0;
    uint16_t after = 0;
    uint16_t whole = 0;
};

FallRun fall_from(uint8_t from) {
    FallRun f{};
    console_drain();
    f.from_done = Round::set_index(from) == RateChange::done;
    const uint32_t lead = fall_lead_us * (SysClock::rate_hz(from) / 1'000'000u);
    fall_staged = false;
    fall_body = false;
    fall_inside = false;
    fall_h_read = false;
    // The wait begins inside the window: VAL from 200 us to 100 us before
    // the wrap (a poll is far shorter than the window's 100 us, and the
    // ruler's read before the call far shorter than the 100 us left).
    f.phased = wait_until<Ruler>(
        [&] {
            const uint32_t v = SysTick->VAL;
            return v <= lead && v >= lead / 2u;
        },
        10'000u);
    fall_armed = true;
    const std::optional<uint16_t> r0 = L2::count();
    fall_in_wait = true;
    f.served = delay_us(clock, fall_asked_us);
    fall_in_wait = false;
    const std::optional<uint16_t> r1 = L2::count();
    // A ruler read that never settled is a failed verdict below, never a
    // zero that a span could pass on.
    f.read = r0.has_value() && r1.has_value() && fall_h_read;
    const uint16_t t0 = r0.value_or(0);
    const uint16_t t1 = r1.value_or(0);
    fall_armed = false;
    f.inside = fall_inside;
    f.staged = fall_staged;
    f.body = fall_body;
    // The record the handler wrote is volatile words of the clock's, so
    // each read below is a load of the word as it stands, whatever the
    // wait before it did.
    f.record = SysClock::state() == ClockState::failed && SysClock::rate_index() == low_index &&
               SysClock::hz() == Low::hz && SysTick->LOAD == Low::hz / 1000u - 1u;
    f.before = static_cast<uint16_t>(fall_h0 - t0);
    f.handler = static_cast<uint16_t>(fall_h1 - fall_h0);
    f.after = static_cast<uint16_t>(t1 - fall_h1);
    f.whole = static_cast<uint16_t>(t1 - t0);
    f.followed = SysClock::follow_failure() == RateChange::failed;
    console_drain();
    f.back = Round::set_index(top_index) == RateChange::done && registers_of(top_index);
    print(serial, "  from ", SysClock::rate_hz(from), " Hz: delay_us(", fall_asked_us, ") ",
          f.served ? "served" : "REFUSED", " in ", f.whole, " LSE periods (at least ", fall_whole_min, "): ", f.before,
          " before the fall, ", f.handler, " in the handler, ", f.after, " after it (", fall_after_min, " .. ",
          fall_after_max, ")", f.staged ? "" : ", STAGING FAILED", f.body ? "" : ", THE BODY ANSWERED FALSE",
          f.record ? "" : ", THE RECORD WRONG", f.phased ? "" : ", NOT PHASED", f.inside ? "" : ", THE FALL OUTSIDE THE WAIT", f.read ? "" : ", A RULER READ FAILED", crlf);
    return f;
}

void ti_fall_in_delay() {
    if (!need_lse()) {
        return;
    }
    L2::init();
    L2::kernel_clock(LptimClock::lse);
    const bool ruler = lptim_bring_up<L2>({.prescaler = LptimPrescaler::div1}, 0u, 0xFFFFu) && L2::start_continuous();
    const FallRun slower = fall_from(top_index);
    const FallRun faster = fall_from(SysClock::index_of<Bare>());
    L2::release();
    auto setup = [](const FallRun& f) {
        return f.from_done && f.phased && f.inside && f.read && f.staged && f.body && f.record && f.followed && f.back;
    };
    auto whole = [](const FallRun& f) { return f.read && f.served && f.whole >= fall_whole_min; };
    auto after = [](const FallRun& f) {
        return f.read && f.after >= fall_after_min && f.after <= fall_after_max;
    };
    bench.verdict("LPTIM2 counting the LSE", ruler);
    bench.verdict("each fall staged inside the wait: the rate left reached, the wait phased, the fall inside it, every LPTIM2 read answered, SYSCLK on the HSI with "
                  "the PLLs and the crystal off, the body true, the record the HSI's 32 MHz with SysTick's reload "
                  "31999, follow_failure() failed (the kernel PLLs on the dead crystal), the round back to 250 MHz "
                  "done with both kernel PLLs running",
                  setup(slower) && setup(faster));
    bench.verdict("a fall to a slower clock (250 -> 32 MHz): the wait served, at least 500 us (16 LSE periods)",
                  whole(slower));
    bench.verdict("a fall to a FASTER clock (8 -> 32 MHz): the wait served, at least 500 us (16 LSE periods)",
                  whole(faster));
    bench.verdict("both falls: the wait after the fall alone started again in full, 492 .. 522 us (16 .. 18 LSE "
                  "periods)",
                  after(slower) && after(faster));
}

// =============================================================================
// j - a wait inside a switch
// =============================================================================
// From 250 MHz on PLL1 to 32 MHz on the HSI: the handler lands inside
// commit() after the tick's restart at 32 MHz.
void tj_switch_refusal() { switch_refusal_letter<Round, WaitCheck, Serial>(bench, top_index, low_index); }

// =============================================================================
// k - a wait in a Stop's wake window
// =============================================================================
// A Stop armed through the site's arm(deep) at 250 MHz - which tells the
// clock (stop_armed()) and pauses the tick's interrupt, SysTick still
// counting - and ended by LPTIM2 on the LSE, periodic at 5 ms, interrupts
// enabled throughout: the wake's handler runs before anything puts the
// rate back, with SYSCLK on the HSI (RM0481 11.4.9) and SysTick's reload
// the 250 MHz rate's. Its delay_us(20) must be refused; then it calls the
// clock's restore(), as a program that wants its rate before the first AO
// runs does, with the Stop still armed. TIM7's handler, pended from main
// there, must be served; a second WFI enters the same armed Stop, and the
// second wake's handler, SYSCLK off the record again, must be refused.
// Then disarm() restores the rate and the pended handler must be served.
volatile uint8_t wake_stage = 0;   ///< 1: the first wake probes, then restores; 2: the second wake probes
volatile uint32_t l2_wakes = 0;

void tk_stop_refusal() {
    if (!need_lse()) {
        return;
    }
    constexpr uint16_t periods = 164u;   // 5 ms of LSE
    const bool at_top = Round::set_index(top_index) == RateChange::done;
    console_drain();
    L2::init();
    L2::kernel_clock(LptimClock::lse);
    const bool wake_armed =
        lptim_bring_up<L2>({.prescaler = LptimPrescaler::div1}, LptimFlag::arrm, periods) && L2::wake_line(true);
    bool armed = false;
    bool stopped = false;
    bool two = false;
    StopWakes w{};
    if (wake_armed) {
        Nvic::clear_pending(L2::irq());
        Nvic::enable(L2::irq());
        Pwr::clear_mode_flags();
        WaitCheck::reset();
        l2_wakes = 0u;
        wake_stage = 1u;
        armed = Site::arm(SleepDepth::deep);
        SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;   // a tick already pending would end the WFI at once
        (void)L2::start_continuous();
        if (armed) {
            __DSB();
            __WFI();
            stopped = Pwr::stop_flag();
            w.first = probe_reading<WaitCheck>();
            WaitCheck::reset();
            w.put_back = brio::Rcc::sysclk_status() == SysClock::rate_source(SysClock::rate_index());
            w.between = probe_outside<WaitCheck>();
            const uint32_t wakes = l2_wakes;
            Pwr::clear_mode_flags();
            wake_stage = 2u;
            SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
            __DSB();
            __WFI();   // the same arm: SLEEPDEEP still set
            stopped = stopped && Pwr::stop_flag();
            w.second = probe_reading<WaitCheck>();
            two = wakes >= 1u && l2_wakes > wakes;
        }
        wake_stage = 0u;
        Nvic::disable(L2::irq());
    }
    WaitCheck::reset();
    Site::disarm();
    const bool restored = registers_of(top_index) && SysClock::rate_index() == top_index;
    L2::release();
    w.staged = at_top && wake_armed && armed && stopped && two;
    stop_refusal_verdicts<WaitCheck, Serial>(bench, w, restored);
}

// =============================================================================
// u, v - the shared letters
// =============================================================================
void tu_baud_change() { console_baud_letter<Ruler, Serial>(bench, SysClock::hz(), 115'200u); }
void tv_busy_switch() { busy_switch_letter<Ruler, Round, Serial>(bench, top_index, low_index); }

void banner() {
    print(serial, crlf, "test_stm32h5_clock - the dynamic clock: the ladder, the kernel PLLs, the users", crlf);
    bench.menu();
}

}   // namespace

extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { on_tick(); }
/// LPTIM2's wake, and letter k's probe first while the letter stages it:
/// the window is SYSCLK off the source the clock's record names.
extern "C" void LPTIM2_IRQHandler() {
    if (const uint8_t stage = wake_stage; stage != 0u) {
        wake_stage = 0u;
        WaitCheck::answer<SysClock>(brio::Rcc::sysclk_status() != SysClock::rate_source(SysClock::rate_index()),
                                [] { return brio::delay_us(clock, WaitCheck::wait_us); });
        if (stage == 1u) {
            (void)SysClock::restore();
        }
    }
    l2_wakes = l2_wakes + 1u;
    (void)brio::Lptim<2>::isr();
}
extern "C" void TIM7_IRQHandler() {
    WaitCheck::answer<SysClock>(WaitCheck::in_commit, [] { return brio::delay_us(clock, WaitCheck::wait_us); });
}
extern "C" void I2C2_EV_IRQHandler() { (void)Wire::isr(); }
extern "C" void I2C2_ER_IRQHandler() { (void)Wire::error_isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    lse_started = brio::Rcc::lse_enable(brio::LseDrive::medium_high);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::Nvic::enable(brio::Tim<7>::irq());
    brio::enable_interrupts();

    bench.letter('a', "the ladder: each rate's registers and its rate against the LSE", ta_ladder);
    bench.letter('b', "PLL2 and PLL3 through 80 switches, PLL3's R counted against the LSE", tb_kernels_through);
    bench.letter('c', "the users at each rate: tick, delay_us(), I2C on the PCLK, SPI on the HSI and on PLL2",
                 tc_users);
    bench.letter('d', "a refused round: a user that cannot, one that stays busy, nothing moved", td_refused);
    bench.letter('e', "a Stop at each rate and restore()", te_stop);
    bench.letter('f', "the cost: twelve switches and the scale change", tf_cost);
    bench.letter('g', "PLL2 and PLL3 found stopped, brought back by the next round", tg_revive);
    bench.letter('h', "restore() alone: kernel PLLs revived; a disarm() with nothing stopped writes nothing",
                 th_restore);
    bench.letter('i', "a crystal's fall staged inside a delay_us(): from 250 and from 8 MHz, timed on the LSE",
                 ti_fall_in_delay);
    bench.letter('j', "a handler's delay_us() inside a switch refused, outside one served", tj_switch_refusal);
    bench.letter('k', "a handler's delay_us() in two Stops' wake windows under one arm refused, outside them served",
                 tk_stop_refusal);
    bench.letter('u', "a baud change never waits: the console under a line, then idle", tu_baud_change);
    bench.letter('v', "a round waits for the console's line", tv_busy_switch);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "250 MHz, PLL2 and PLL3" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", " lse=", lse_started ? "starting" : "REFUSED", brio::crlf);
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
            bench.handle(static_cast<char>(c));
        }
        bench.prompt();
    }
}
