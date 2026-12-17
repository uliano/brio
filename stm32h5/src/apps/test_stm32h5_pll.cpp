// test_stm32h5_pll - the reference bench suite for the STM32H5's kernel
// PLLs (stm32h5/clock.hpp's PllOutputs, RM0481 11.4.5): PLL1's Q and R,
// PLL2 and PLL3 as the clock task runs them, each output's rate measured
// through a peripheral that takes it as its kernel clock, the PLLs' roots,
// a Stop and the way back, and the cost of starting them.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test.
//
// NOTHING TO WIRE. The console is USART1 on PA9/PA10, the WeAct
// MiniDebug's virtual COM port. The serial letter runs USART3 in
// single-wire half duplex on PB10 (AF7), the SPI letter SPI1 and SPI6 on
// PB3/PB4/PB5 (the JTAG pads the SWD probe does not use), the Stop letter
// USART3 on PC10 and I2C2 on PB10/PB12 with their own pull-ups: pads no wire
// of the pair reaches, so the other board may run anything.
//
// THE STM32H523 (its LQFP48 and its peripheral set, DS14540) changes three
// things: SPI6 is not there, and its SPI4 reaches no free pad, so letter d's
// two SPI6 lines are compiled out with a printed line; the LQFP48 bonds no
// PC10, so letter g's serial user is UART5 on PB13 (AF14, single wire, the
// same kernel, PLL2's Q); and there is no LPTIM3, so the way back is timed
// on LPTIM1 where it is free (letter g's sixty-six Stops) and not where
// LPTIM1 counts across the Stop (letter g's users, printed 0).
//
// THE CLOCK: the suite's type runs SYSCLK at 250 MHz from the 8 MHz
// crystal (PLL1's P) and every other output at once - PLL1's Q at 25 MHz
// and R at 100 MHz, PLL2's P, Q and R at 80, 60 and 48 MHz, PLL3's P, Q
// and R at 120, 40 and 30 MHz - all from the crystal. Two rulers:
//  - THE INDEPENDENT ONE is the board's 32.768 kHz LSE crystal: LPTIM1
//    counts PLL3's R output (its one PLL kernel, ES0565 2.11.5 keeping it
//    off PLL2's P) across a window SysTick times on the LSE (letter b), or
//    captures the LSE's edges in hardware (letter i);
//  - THE CORE'S CYCLE COUNTER, PLL1's P from the same 8 MHz crystal, times
//    every other output but PLL1's R through the peripheral it clocks
//    (letters c to f).
//    A ratio of two outputs of one crystal is exact, so these verdicts are
//    tight: they check the ratio the search wrote into the registers, and
//    letter b checks the crystal behind both against the LSE.
// PLL1's R output has no consumer in this stratum (11.8.40 .. 11.8.44 give
// it to the H543/H553's Ethernet PTP alone): letter a reads its divider and
// enable bit, no letter measures its rate.
//
// What is exercised, letter by letter:
//   a  the registers: each PLL's M, N, P, Q, R, range bits and root
//      against the type's searched configuration, the ready flags, the HSE
//      on and the CSI off; a PLL number the part has not got refused
//   b  PLL3's R output against the LSE through LPTIM1, beside the system
//      clock against the same LSE; then PLL3 alone on the HSE under a
//      system clock on the HSI, on the CSI and on the HSI under a system
//      clock on the crystal - each root's rate inside its derived bound
//   c  USART3 on PLL2's Q and on PLL3's Q at 1 Mbaud: every byte heard back
//      on its own pad, and the byte time on the cycle counter - the divisor
//      derived from the type's rate makes the wire's rate only if the
//      kernel runs at that rate
//   d  SPI1 on PLL1's Q, PLL2's P and PLL3's P, SPI6 on PLL2's Q and PLL3's
//      Q: polled runs of 64 and 1088 frames at kernel / 16, the frame's
//      time from their difference against 8 x 16 kernel periods
//   e  ADC1 on PLL2's R: VREFINT converted on the synchronous road (HCLK /
//      4) and on the kernel road, the conversion time against 653 ADC
//      cycles, VREFINT's code the same on both
//   f  the RNG on PLL1's Q: words, no clock error, the time per four words
//      against RM0481 36.5's figure at 25 MHz
//   g  a Stop clears PLL1ON, PLL2ON, PLL3ON (11.4.9) and the sleep site's
//      resume_clock() puts every PLL of the type back; PLL3's R measured
//      against the LSE again. Then the users of a kernel clock across a Stop
//      with no new init() of their own - USART3 on PLL2's Q, SPI1 on PLL3's
//      P, LPTIM1 on PLL3's R, I2C2 on the CSI it started itself, the RNG on
//      PLL1's Q - and the RNG on the HSI48, which the Stop turns off; and
//      resume_clock() timed after Stops of 5 ms to 1 s
//   h  the cost: Clock::init() with and without the kernel PLLs, and each
//      PLL's lock time against DS14258 table 48's tLOCK (wide VCO) and
//      table 49's (medium VCO); the registers of a PLL the type does not run
//   i  the first milliseconds of a PLL's output: the counter's own start
//      told from the output's, and the output counted from its ready flag at
//      every LSE edge, on a running crystal and on one just started
//   k  USART3 on the HSI, the CSI and the LSE, each turned off and then on:
//      init() refuses the port and starts nothing while the oscillator is
//      off, and with it running eight bytes come back exact
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include <type_traits>

#include "board.hpp"
#include "stm32h5/adc.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/crs.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/i2c.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/rng.hpp"
#include "stm32h5/sleep.hpp"
#include "stm32h5/spi.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

/// The suite's clock: SYSCLK from PLL1's P and every kernel output the
/// letters measure, all from the 8 MHz crystal.
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, board::hse_hz, brio::HseMode::crystal,
                             brio::PllOutputs{.pll1_q = 25'000'000,
                                              .pll1_r = 100'000'000,
                                              .pll2_p = 80'000'000,
                                              .pll2_q = 60'000'000,
                                              .pll2_r = 48'000'000,
                                              .pll3_p = 120'000'000,
                                              .pll3_q = 40'000'000,
                                              .pll3_r = 30'000'000}>;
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
/// The same counter under another clock type's rate.
template <typename C>
struct RulerOf {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return C::hz; }
};

bool lse_started = false;

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

uint32_t udiff(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }

/// Parts per million of `got` from `want`, signed.
int32_t sppm(uint32_t got, uint32_t want) {
    return static_cast<int32_t>((static_cast<int64_t>(got) - static_cast<int64_t>(want)) * 1'000'000 /
                                static_cast<int64_t>(want));
}
uint32_t iabs(int32_t v) { return static_cast<uint32_t>(v < 0 ? -v : v); }


// =============================================================================
// a - the registers
// =============================================================================
bool config_matches(uint8_t i, const PllConfig& want, PllRoot root) {
    const PllConfig got = Rcc::pll_config(i);
    print(serial, "  PLL", i, ": root ", Rcc::pll_source(i), " M ", got.m, " N ", got.n, " P ", got.p, " Q ", got.q,
          " R ", got.r, " RGE ", got.rge, " VCO ", got.medium ? "medium" : "wide", "; the type's: root ",
          static_cast<uint8_t>(root), " M ", want.m, " N ", want.n, " P ", want.p, " Q ", want.q, " R ", want.r,
          "; ready ", Rcc::pll_ready(i) ? 1 : 0, crlf);
    return got.m == want.m && got.n == want.n && got.p == want.p && got.q == want.q && got.r == want.r &&
           got.rge == want.rge && got.medium == want.medium && Rcc::pll_source(i) == static_cast<uint8_t>(root) &&
           Rcc::pll_ready(i);
}

void ta_registers() {
    print(serial, "  RCC_CR ", hex(static_cast<uint32_t>(RCC->CR)), " PLL1CFGR ", hex(static_cast<uint32_t>(RCC->PLL1CFGR)),
          " PLL1DIVR ", hex(static_cast<uint32_t>(RCC->PLL1DIVR)), " PLL2CFGR ", hex(static_cast<uint32_t>(RCC->PLL2CFGR)),
          " PLL2DIVR ", hex(static_cast<uint32_t>(RCC->PLL2DIVR)), " PLL3CFGR ", hex(static_cast<uint32_t>(RCC->PLL3CFGR)),
          " PLL3DIVR ", hex(static_cast<uint32_t>(RCC->PLL3DIVR)), crlf);
    bench.verdict("PLL1: M, N, P, Q, R, the ranges and the root are the type's searched configuration, locked",
                  config_matches(1, SysClock::pll1_config, SysClock::pll1_root));
    bench.verdict("PLL2: the same", config_matches(2, SysClock::pll2_config, SysClock::pll2_root));
    bench.verdict("PLL3: the same", config_matches(3, SysClock::pll3_config, SysClock::pll3_root));
    bench.verdict("integer mode on all three: FRACEN clear, FRACN 0",
                  (RCC->PLL1CFGR & RCC_PLL1CFGR_PLL1FRACEN) == 0u && (RCC->PLL2CFGR & RCC_PLL2CFGR_PLL2FRACEN) == 0u &&
                      (RCC->PLL3CFGR & RCC_PLL3CFGR_PLL3FRACEN) == 0u && RCC->PLL1FRACR == 0u &&
                      RCC->PLL2FRACR == 0u && RCC->PLL3FRACR == 0u);
    // A PLL the part has not got: every numbered verb refuses it and stores
    // nothing (the numbers 0 and 4 are nobody's; 3 is refused at run time
    // where the part has no PLL3, a build this board is not).
    const uint32_t cr = RCC->CR;
    const uint32_t regs[6] = {RCC->PLL1CFGR, RCC->PLL2CFGR, RCC->PLL3CFGR, RCC->PLL1DIVR, RCC->PLL2DIVR, RCC->PLL3DIVR};
    bool refused = true;
    for (volatile uint8_t i : {uint8_t{0}, uint8_t{4}, uint8_t{255}}) {
        const uint8_t n = i;
        refused = refused && !Rcc::pll_configure(n, PllConfig{1, 30, 0, 5, 0, 3, false}, 3) && !Rcc::pll_ready(n) &&
                  !Rcc::pll_wait(n, true) && !Rcc::pll_wait(n, false) && Rcc::pll_config(n).m == 0u &&
                  Rcc::pll_source(n) == 0u;
        Rcc::pll_enable(n, true);
        Rcc::pll_unconfigure(n);
    }
    bench.verdict("the PLL numbers 0, 4 and 255 are refused, RCC_CR and the six registers untouched",
                  refused && RCC->CR == cr && RCC->PLL1CFGR == regs[0] && RCC->PLL2CFGR == regs[1] &&
                      RCC->PLL3CFGR == regs[2] && RCC->PLL1DIVR == regs[3] && RCC->PLL2DIVR == regs[4] &&
                      RCC->PLL3DIVR == regs[5]);
    bench.verdict("SYSCLK is PLL1's P, the HSE on, the CSI (unused) off",
                  Rcc::sysclk_status() == SysclkSource::pll1 && Rcc::hse_ready() && !Rcc::csi_ready());
}

// =============================================================================
// b - PLL3's R output against the LSE
// =============================================================================
using L1 = Lptim<1>;

/// LPTIM1's counter on PLL3's R output through its /128 prescaler, read
/// across `periods` LSE periods that SysTick counts on its external clock
/// (stm32h5/clock.hpp's LseRuler, the same borrowing): interrupts masked,
/// SysTick put back. The window's two ends each wait for an LSE edge, and
/// LPTIM1's count is read twice to agree (48.4.14), so each end is known to
/// one count. 0 when the LSE does not tick or LPTIM1 does not count.
uint32_t pll3r_counts_over_lse(uint32_t periods) {
    InterruptGuard guard;
    const uint32_t ctrl = SysTick->CTRL;
    const uint32_t load = SysTick->LOAD;
    SysTick->CTRL = 0u;
    Rcc::systick_clock(SysTickClock::lse);
    SysTick->LOAD = 0x00FFFFFFu;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_ENABLE_Msk;
    constexpr uint32_t give_up = 0x80000000u;
    uint32_t result = 0u;
    const uint32_t armed = DWT->CYCCNT;
    const uint32_t v0 = SysTick->VAL;
    uint32_t start_val = v0;
    bool ok = false;
    while (DWT->CYCCNT - armed < give_up) {
        start_val = SysTick->VAL;
        if (start_val != v0) {
            ok = true;
            break;
        }
    }
    const std::optional<uint16_t> c0 = L1::count();
    if (ok && c0) {
        ok = false;
        const uint32_t t0 = DWT->CYCCNT;
        while (DWT->CYCCNT - t0 < give_up) {
            if (((start_val - SysTick->VAL) & 0x00FFFFFFu) >= periods) {
                ok = true;
                break;
            }
        }
        const std::optional<uint16_t> c1 = L1::count();
        if (ok && c1) {
            result = static_cast<uint16_t>(*c1 - *c0);
        }
    }
    SysTick->CTRL = 0u;
    Rcc::systick_clock(SysTickClock::hclk_div8);
    SysTick->LOAD = load;
    SysTick->VAL = 0u;
    SysTick->CTRL = ctrl;
    return result;
}

/// LPTIM1 brought up on PLL3's R output as clock type C runs it: free-running
/// to 0xFFFF through the /128 prescaler. The rate it counts at.
template <typename C>
uint32_t lptim_on_pll3r() {
    L1::init();
    const uint32_t ker = L1::kernel_clock<LptimClock::pll3_r>(C{});
    if (!lptim_bring_up<L1>({.prescaler = LptimPrescaler::div128}, 0u, 0xFFFFu) || !L1::start_continuous()) {
        return 0u;
    }
    return ker;
}

/// The window: 8192 LSE periods, 250 ms by the crystal; 30 MHz / 128 counts
/// 58594 times in it, inside LPTIM1's 16 bits.
constexpr uint32_t lse_periods = 8192u;

/// One root of PLL3 measured: clock type C set (from the suite's), LPTIM1 on
/// its R output counted across the LSE window, the system clock counted
/// across another (LseRuler), the suite's clock set back and the kernel's
/// time advanced by the masked spans. The rates in Hz.
struct RootReading {
    bool init_ok = false;
    uint32_t pll3r_hz = 0;
    uint32_t sys_hz = 0;
};

template <typename C>
RootReading read_root() {
    RootReading r{};
    console_drain();
    r.init_ok = C::init();
    if (r.init_ok) {
        (void)lptim_on_pll3r<C>();
        // The counter itself starts late: two counter clocks from ENABLE
        // (48.4.13) and three kernel clocks from CNTSTRT, some 9 us at
        // 30 MHz / 128. A millisecond puts the window after it (letter i
        // reads what a window without this wait loses).
        brio::spin_us<RulerOf<C>>(1000u);
        const uint32_t counts = pll3r_counts_over_lse(lse_periods);
        // rate = counts x 128 x 32768 / 8192 = counts x 512.
        r.pll3r_hz = static_cast<uint32_t>(static_cast<uint64_t>(counts) * 128u * board::lse_hz / lse_periods);
        const uint32_t cycles = LseRuler::cycles_over(lse_periods);
        r.sys_hz = static_cast<uint32_t>(static_cast<uint64_t>(cycles) * board::lse_hz / lse_periods);
    }
    L1::release();
    if (!SysClock::init()) {
        r.init_ok = false;
    }
    Ticker::advance(2u * lse_periods * 1000u / board::lse_hz);
    return r;
}

/// The bounds, in parts per million against the LSE, derived as the
/// platform suite's letter f derives them, with this count's resolution:
///  - a crystal root: the two crystals' 50 ppm each (the widest a
///    commodity crystal's data sheet states; the WeAct schematic names
///    neither part), plus one count at each end of 58594, 34 ppm: 134;
///  - the HSI: DS14258 table 45's 0.47 % at 30 C, 1 % of drift over
///    -20..105 C and 0.12 % over the supply, 1.6 %, plus the 34: 16034;
///  - the CSI: table 46's 1 %, 4.5 % over 0..85 C and 0.06 %, 5.6 %, plus
///    the 34: 56034.
/// And for a crystal root under a system clock on the same crystal, the
/// two readings agree within the counts' resolution: 34 ppm, plus the
/// LseRuler's two polled ends (under 20 cycles in 62.5 million, 0.3 ppm)
/// and the LSE's own wander between the two windows (250 ms apart; the
/// platform suite's figures move by about 2 ppm run to run) - 40 ppm.
constexpr uint32_t crystal_ppm = 134u;
constexpr uint32_t hsi_ppm = 16'034u;
constexpr uint32_t csi_ppm = 56'034u;
constexpr uint32_t agree_ppm = 40u;

template <typename C>
void root_line(const char* name, uint32_t bound_ppm, bool same_crystal) {
    const RootReading r = read_root<C>();
    const uint32_t want = C::pll3_r_hz;
    const int32_t a = r.pll3r_hz != 0u ? sppm(r.pll3r_hz, want) : 0;
    const int32_t b = r.sys_hz != 0u ? sppm(r.sys_hz, C::hz) : 0;
    const uint32_t ppm = iabs(a);
    const uint32_t apart = iabs(a - b);
    print(serial, "  ", name, ": init ", r.init_ok ? "true" : "FALSE", "; PLL3 R ", r.pll3r_hz, " Hz against ", want, ", ",
          a < 0 ? "-" : "+", ppm, " ppm (bound ", bound_ppm, "); the system clock ", r.sys_hz, " Hz against ", C::hz,
          ", ", b < 0 ? "-" : "+", iabs(b), " ppm", crlf);
    if (same_crystal) {
        print(serial, "    the two readings ", apart, " ppm apart (bound ", agree_ppm, ")", crlf);
    }
    bench.verdict(name, r.init_ok && r.pll3r_hz != 0u && ppm <= bound_ppm && (!same_crystal || apart <= agree_ppm));
}

/// PLL3 alone at 30 MHz on R, from each root, beside the system clock.
using Pll3OnHseSysHsi = Clock<ClockSource::hsi, 64'000'000, board::hse_hz, HseMode::crystal,
                              PllOutputs{.pll3_r = 30'000'000, .pll3_root = PllRoot::hse}>;
using Pll3OnCsi = Clock<ClockSource::pll_hse, 250'000'000, board::hse_hz, HseMode::crystal,
                        PllOutputs{.pll3_r = 30'000'000, .pll3_root = PllRoot::csi}>;
using Pll3OnHsi = Clock<ClockSource::pll_hse, 250'000'000, board::hse_hz, HseMode::crystal,
                        PllOutputs{.pll3_r = 30'000'000, .pll3_root = PllRoot::hsi}>;

void tb_lse() {
    if (!lse_started || !brio::wait_until<Ruler>([] { return Rcc::lse_ready(); }, 3'000'000)) {
        bench.verdict("the LSE crystal is running (letter b needs it)", false);
        return;
    }
    root_line<SysClock>("the suite's clock: PLL3 R from the crystal, against the LSE and beside SYSCLK", crystal_ppm,
                        true);
    root_line<Pll3OnHseSysHsi>("PLL3 R on the HSE, SYSCLK on the HSI at 64 MHz (the HSE kept on for PLL3 alone)",
                               crystal_ppm, false);
    root_line<Pll3OnCsi>("PLL3 R on the CSI, SYSCLK on the crystal (the CSI kept on for PLL3 alone)", csi_ppm, false);
    root_line<Pll3OnHsi>("PLL3 R on the HSI at 32 MHz, SYSCLK on the crystal", hsi_ppm, false);
    bench.verdict("and the suite's clock is back: every PLL locked, SYSCLK PLL1, the CSI off",
                  Rcc::sysclk_status() == SysclkSource::pll1 && SysClock::kernel_plls_running() && !Rcc::csi_ready());
}

// =============================================================================
// c - USART3 on PLL2's Q and PLL3's Q
// =============================================================================
constexpr UartPins loop_pins{.tx = {'B', 10, PinFunction::af7}, .rx = {'B', 10, PinFunction::af7}};
constexpr UartOptions loop_q2{.kernel_clock = UsartClock::pll2_q,
                              .half_duplex = true,
                              .tx_speed = PinSpeed::medium,
                              .single_wire_push_pull = true};
constexpr UartOptions loop_q3{.kernel_clock = UsartClock::pll3_q,
                              .half_duplex = true,
                              .tx_speed = PinSpeed::medium,
                              .single_wire_push_pull = true};
using LoopQ2 = Uart<3, loop_pins, 2048, 2048, NoDmaEngine, NoDmaEngine, loop_q2>;
using LoopQ3 = Uart<3, loop_pins, 2048, 2048, NoDmaEngine, NoDmaEngine, loop_q3>;
/// The same port on PC10 for letter g, whose I2C has PB10 - or, on the
/// STM32H523, whose LQFP48 has no PC10, UART5 on PB13 (DS14540 table 14).
constexpr bool stop_on_uart5 = board::is("h523ce");
constexpr UartPins stop_pins = stop_on_uart5
                                   ? UartPins{.tx = {'B', 13, PinFunction::af14}, .rx = {'B', 13, PinFunction::af14}}
                                   : UartPins{.tx = {'C', 10, PinFunction::af7}, .rx = {'C', 10, PinFunction::af7}};
using LoopStop = std::conditional_t<stop_on_uart5, Uart<5, stop_pins, 2048, 2048, NoDmaEngine, NoDmaEngine, loop_q2>,
                                    Uart<3, stop_pins, 2048, 2048, NoDmaEngine, NoDmaEngine, loop_q2>>;
/// The same port on the oscillators the program keeps running (letter k).
constexpr UartOptions osc_opts(UsartClock k) {
    return {.kernel_clock = k, .half_duplex = true, .tx_speed = PinSpeed::medium, .single_wire_push_pull = true};
}
constexpr UartOptions loop_hsi = osc_opts(UsartClock::hsi);
constexpr UartOptions loop_csi = osc_opts(UsartClock::csi);
constexpr UartOptions loop_lse = osc_opts(UsartClock::lse);
using LoopHsi = Uart<3, loop_pins, 64, 64, NoDmaEngine, NoDmaEngine, loop_hsi>;
using LoopCsi = Uart<3, loop_pins, 64, 64, NoDmaEngine, NoDmaEngine, loop_csi>;
using LoopLse = Uart<3, loop_pins, 64, 64, NoDmaEngine, NoDmaEngine, loop_lse>;
/// Which task USART3's vector serves: 0 none, 2 LoopQ2, 3 LoopQ3, 4 LoopStop,
/// 5 LoopHsi, 6 LoopCsi, 7 LoopLse.
volatile uint8_t loop_mode = 0;

constexpr uint32_t loop_baud = 1'000'000u;
uint8_t loop_out[1152];

/// 1152 bytes out of USART3 and back on its own pad (the receiver hears its
/// own transmitter), and the cycles between the moment the received count
/// first reads 64 and the moment it first reads 1088: 1024 frames, timed
/// by two events of one kind (the receive interrupt that lands bytes in the
/// ring, every four bytes at the FIFO's threshold), so whatever fixed delay
/// that path has falls out of the difference. `longest` is the longest turn
/// of the polling loop up to the second stamp, every interrupt that landed
/// in one included: what a stamp can be late by. `exact` is whether every
/// byte came back.
template <typename L>
uint32_t loop_run(bool& exact, uint32_t& longest) {
    uint8_t drop = 0;
    while (L::read_byte(drop)) {
    }
    for (uint32_t i = 0; i < sizeof loop_out; ++i) {
        loop_out[i] = static_cast<uint8_t>(i * 7u + 3u);
    }
    const uint32_t sent = L::write_bulk(std::span<const uint8_t>(loop_out, sizeof loop_out));
    uint32_t t64 = 0;
    uint32_t t1088 = 0;
    const uint32_t start = CycleCounter::now();
    uint32_t last = start;
    longest = 0;
    constexpr uint32_t budget = SysClock::hz / 50u;   // 20 ms: twice the 11.5 ms the bytes take
    while (CycleCounter::now() - start < budget) {
        const uint32_t n = L::rx_pending();
        const uint32_t t = CycleCounter::now();
        if (t - last > longest) {
            longest = t - last;
        }
        last = t;
        if (t64 == 0u && n >= 64u) {
            t64 = t;
        }
        if (n >= 1088u) {
            t1088 = t;
            break;
        }
    }
    (void)brio::wait_until<Ruler>([] { return L::tx_idle() && L::rx_pending() >= sizeof loop_out; }, 20'000u);
    exact = sent == sizeof loop_out && L::rx_pending() == sizeof loop_out;
    for (uint32_t i = 0; exact && i < sizeof loop_out; ++i) {
        uint8_t b = 0;
        exact = L::read_byte(b) && b == loop_out[i];
    }
    return t1088 != 0u && t64 != 0u ? t1088 - t64 : 0u;
}

template <typename L>
bool loop_line(const char* name, uint8_t mode) {
    console_drain();
    loop_mode = mode;
    const bool up = L::init(clock, loop_baud);
    bool e1 = false;
    bool e2 = false;
    uint32_t w1 = 0;
    uint32_t w2 = 0;
    const uint32_t c1 = up ? loop_run<L>(e1, w1) : 0u;
    const uint32_t c2 = up ? loop_run<L>(e2, w2) : 0u;
    L::release();
    loop_mode = 0;
    // A frame is ten bits of BRR kernel periods; at 1 Mbaud from 60 or
    // 40 MHz BRR divides exactly (60, 40), so a byte is 10 us, 2500 cycles at
    // 250 MHz, whichever the kernel - and only if the kernel runs at the
    // rate the divisor was derived from.
    const uint32_t ker = L::template kernel_hz<SysClock>();
    const uint32_t brr = (ker + loop_baud / 2u) / loop_baud;
    const uint32_t want = static_cast<uint32_t>(1024ULL * 10u * brr * SysClock::hz / ker);
    // The bound, from the instrument's own reading. One crystal's clocks, so
    // a continuous transmitter makes exactly 2500 cycles a byte. Each stamp
    // is late by the time from the interrupt's event to the loop's next
    // reading: the receive handler held off by another one in service (a
    // tick's, the transmitter's) and the turn in progress, each inside a
    // turn, so between 0 and twice the longest turn seen; the difference of
    // two such stamps is within twice the longest turn either way. What the
    // verdict must tell apart is a kernel at another rate, whose nearest
    // divisor (BRR one off) is want / BRR cycles away, 42667 at BRR 60: a
    // turn so long that the bound reaches a quarter of that fails the letter.
    const uint32_t b1 = 2u * w1;
    const uint32_t b2 = 2u * w2;
    const uint32_t tell = want / brr / 4u;
    print(serial, "  ", name, ": kernel ", ker, " Hz, BRR ", brr, ", init ", up ? "true" : "FALSE",
          "; 1024 bytes landed in ", c1, " and ", c2, " cycles against ", want, " (bounds ", b1, " and ", b2,
          ": twice the longest polling turn); bytes back ", e1 && e2 ? "exact" : "WRONG", crlf);
    return up && e1 && e2 && c1 != 0u && c2 != 0u && b1 < tell && b2 < tell && udiff(c1, want) <= b1 &&
           udiff(c2, want) <= b2;
}

void tc_usart() {
    bench.verdict("USART3 on PLL2's Q (60 MHz): every byte back, 1024 of them at 10 us within the instrument's reach",
                  loop_line<LoopQ2>("PLL2 Q", 2));
    bench.verdict("USART3 on PLL3's Q (40 MHz): the same", loop_line<LoopQ3>("PLL3 Q", 3));
}

// =============================================================================
// k - USART3 on the HSI, the CSI and the LSE, each off and on
// =============================================================================
/// Eight bytes out of the port and back on its own pad: -1 when init() refused,
/// else how many landed within `us`.
template <typename L>
int32_t osc_try(uint8_t mode, uint32_t baud, uint32_t us) {
    loop_mode = mode;
    int32_t landed = -1;
    if (L::init(clock, baud)) {
        const uint8_t out[8] = {0x55, 1, 2, 3, 0xAA, 5, 6, 7};
        // Whole: eight bytes into a ring empty after init(); `landed` counts them.
        (void)L::write_bulk(std::span<const uint8_t>(out, sizeof out));
        (void)brio::wait_until<Ruler>([] { return L::rx_pending() >= sizeof out; }, us);
        landed = static_cast<int32_t>(L::rx_pending());
        uint8_t b = 0;
        for (uint8_t i = 0; i < sizeof out && L::read_byte(b); ++i) {
            if (b != out[i]) {
                landed = -2;
            }
        }
    }
    L::release();
    loop_mode = 0;
    return landed;
}

void tk_oscillators() {
    console_drain();
    Rcc::hsi_enable(false);
    (void)brio::wait_until<Ruler>([] { return !Rcc::hsi_ready(); }, 10'000u);
    const bool hsi_off = !Rcc::hsi_ready();
    const int32_t h0 = osc_try<LoopHsi>(5, 115'200u, 20'000u);
    const bool hsi_woke = Rcc::hsi_ready();
    Rcc::hsi_enable(true);
    (void)brio::wait_until<Ruler>([] { return Rcc::hsi_ready(); }, 10'000u);
    const int32_t h1 = osc_try<LoopHsi>(5, 115'200u, 20'000u);
    Rcc::csi_enable(false);
    (void)brio::wait_until<Ruler>([] { return !Rcc::csi_ready(); }, 10'000u);
    const bool csi_off = !Rcc::csi_ready();
    const int32_t c0 = osc_try<LoopCsi>(6, 115'200u, 20'000u);
    const bool csi_woke = Rcc::csi_ready();
    Rcc::csi_enable(true);
    const bool csi_on = Rcc::csi_wait_ready();
    const int32_t c1 = osc_try<LoopCsi>(6, 115'200u, 20'000u);
    Rcc::csi_enable(false);
    Rcc::lse_disable();
    (void)brio::wait_until<Ruler>([] { return !Rcc::lse_ready(); }, 100'000u);
    const bool lse_off = !Rcc::lse_ready();
    const int32_t l0 = osc_try<LoopLse>(7, 1200u, 300'000u);
    const bool lse_woke = Rcc::lse_ready();
    (void)Rcc::lse_enable(LseDrive::medium_high);
    (void)brio::wait_until<Ruler>([] { return Rcc::lse_ready(); }, 5'000'000u);
    const int32_t l1 = osc_try<LoopLse>(7, 1200u, 300'000u);
    print(serial, "  bytes back of 8 (-1: init() refused, -2: wrong): HSI off ", h0, " (ready then ", hsi_woke, "), on ", h1,
          "; CSI off ", c0, " (ready then ", csi_woke, "), on ", c1, "; LSE off ", l0, " (ready then ", lse_woke, "), on ",
          l1, crlf);
    bench.verdict("each oscillator was off when the port was asked for", hsi_off && csi_off && lse_off);
    bench.verdict("init() refuses a port whose oscillator is off, and starts none", h0 == -1 && c0 == -1 && l0 == -1 &&
                                                                                     !hsi_woke && !csi_woke && !lse_woke);
    bench.verdict("with the oscillator running the eight bytes come back on each, exact",
                  csi_on && h1 == 8 && c1 == 8 && l1 == 8);
}

// =============================================================================
// d - SPI1 and SPI6 on the PLL outputs
// =============================================================================
constexpr SpiPins solo1{.sck = {'B', 3, PinFunction::af5}, .miso = {'B', 4, PinFunction::af5},
                        .mosi = {'B', 5, PinFunction::af5}};
constexpr SpiPins solo6{.sck = {'B', 3, PinFunction::af8}, .miso = {'B', 4, PinFunction::af8},
                        .mosi = {'B', 5, PinFunction::af8}};
using Spi1Q1 = SpiHost<1, solo1, NoDmaEngine, NoDmaEngine, SpiKernel::pll1_q>;
using Spi1P2 = SpiHost<1, solo1, NoDmaEngine, NoDmaEngine, SpiKernel::pll2_p>;
using Spi1P3 = SpiHost<1, solo1, NoDmaEngine, NoDmaEngine, SpiKernel::pll3_p>;
#if defined(SPI6_BASE)
using Spi6Q2 = SpiHost<6, solo6, NoDmaEngine, NoDmaEngine, SpiKernel::pll2_q>;
using Spi6Q3 = SpiHost<6, solo6, NoDmaEngine, NoDmaEngine, SpiKernel::pll3_q>;
#endif

uint8_t spi_rx[1088];

/// One polled run of `n` 8-bit frames at kernel / 16, MOSI all ones, MISO
/// discarded into the buffer, the select left to nobody; masked, so the
/// cycles are the run's.
template <typename H>
uint32_t spi_run(uint16_t n, bool& ok) {
    typename H::Request r{};
    r.rx = lend<Lease::reply>(spi_rx);
    r.len = n;
    r.clock = SpiClock::div16;
    InterruptGuard g;
    const uint32_t t0 = CycleCounter::now();
    ok = H::start(r) && H::status() == spi_ok;
    return CycleCounter::now() - t0;
}

/// The read of one SPI register over its bus, in cycles: 64 of them timed,
/// rounded up.
template <typename H>
uint32_t sr_read_cycles() {
    InterruptGuard g;
    const uint32_t t0 = CycleCounter::now();
    for (uint8_t i = 0; i < 64u; ++i) {
        (void)H::Resource::regs().SR;
    }
    return (CycleCounter::now() - t0 + 63u) / 64u;
}

/// How far apart two masked polled runs of one length on a `ker` kernel may
/// read, or two runs' difference from its exact count: what depends on the
/// two clocks' phase. At the start, CSTART crosses into the kernel's domain:
/// up to one kernel period. At the end, EOT crosses back (one kernel period
/// more) and the wait for it and the wait for SCK's idle level (the pad
/// read) each see their event up to a turn late. A turn is one register read
/// (`rd`, timed by the letter) and the loop's instructions around it: at
/// most four of one cycle and two taken branches in the release
/// disassembly, a taken branch four cycles at worst (the Cortex-M33's 1 + P,
/// P up to 3), so 12. Two kernel periods and two turns, and one cycle of
/// truncation.
constexpr uint32_t loop_cycles = 12u;
constexpr uint32_t spi_reach(uint32_t ker, uint32_t rd) {
    return 2u * ((SysClock::hz + ker - 1u) / ker) + 2u * (rd + loop_cycles) + 1u;
}

template <typename H>
bool spi_line(const char* name) {
    const bool up = H::init(clock);
    bool o1 = false;
    bool o2 = false;
    (void)spi_run<H>(64, o1);   // the setting written once, the code warm
    const uint32_t c1 = up ? spi_run<H>(64, o1) : 0u;
    const uint32_t c2 = up ? spi_run<H>(1088, o2) : 0u;
    const uint32_t rd = up ? sr_read_cycles<H>() : 0u;
    H::release();
    const uint32_t ker = H::reference_hz();
    // 1024 frames of 8 bits at kernel / 16: 1024 x 128 kernel periods.
    const uint64_t want = 1024ULL * 128u * SysClock::hz / ker;
    const uint32_t diff = c2 - c1;
    // The bound. One crystal's clocks, so frames back to back (MIDI 0, the
    // polled loop keeps the FIFO fed) take exactly 128 kernel periods each,
    // and the two runs' fixed parts are the same code, masked and warm in
    // the instruction cache: they fall out of the difference but for
    // spi_reach().
    const uint32_t bound = spi_reach(ker, rd);
    print(serial, "  ", name, ": kernel ", ker, " Hz, SCK ", ker / 16u, " Hz; 64 frames in ", c1, " cycles, 1088 in ",
          c2, "; 1024 frames ", diff, " cycles against ", static_cast<uint32_t>(want), " (bound ", bound,
          ": a register read ", rd, " cycles)", crlf);
    return up && o1 && o2 && udiff(diff, static_cast<uint32_t>(want)) <= bound;
}

void td_spi() {
    bench.verdict("SPI1 on PLL1's Q (25 MHz): 1024 frames take 1024 x 128 kernel periods",
                  spi_line<Spi1Q1>("SPI1 on PLL1 Q"));
    bench.verdict("SPI1 on PLL2's P (80 MHz): the same", spi_line<Spi1P2>("SPI1 on PLL2 P"));
    bench.verdict("SPI1 on PLL3's P (120 MHz): the same", spi_line<Spi1P3>("SPI1 on PLL3 P"));
#if defined(SPI6_BASE)
    bench.verdict("SPI6 on PLL2's Q (60 MHz): the same", spi_line<Spi6Q2>("SPI6 on PLL2 Q"));
    bench.verdict("SPI6 on PLL3's Q (40 MHz): the same", spi_line<Spi6Q3>("SPI6 on PLL3 Q"));
    bench.verdict("SPI1's and SPI6's kernel fields read the PLL codes they were given (11.8.42)",
                  Spi<1>::kernel_clock() == spi_kernel_code(1, SpiKernel::pll3_p) &&
                      Spi<6>::kernel_clock() == spi_kernel_code(6, SpiKernel::pll3_q));
#else
    print(serial, "  SPI6 on PLL2's Q and PLL3's Q: compiled out, no SPI6 on this part", crlf);
    bench.verdict("SPI1's kernel field reads the PLL code it was given (11.8.42)",
                  Spi<1>::kernel_clock() == spi_kernel_code(1, SpiKernel::pll3_p));
#endif
}

// =============================================================================
// e - ADC1 on PLL2's R
// =============================================================================
using A1 = Adc<1>;
using C12 = AdcCommon<1>;

struct AdcReading {
    bool up = false;
    uint32_t per = 0;      ///< core cycles a conversion, the fewest of four rounds
    uint16_t vref = 0;
    uint16_t vdda = 0;
    uint32_t adc_hz = 0;
    uint32_t isr_read = 0;   ///< core cycles a read of ADC_ISR takes, rounded up
};

AdcReading adc_round(const AdcClockConfig& ck) {
    AdcReading r{};
    (void)A1::disable();
    r.up = A1::init(clock, AdcConfig{.sample = AdcSampleTime::c640_5}, ck);
    if (!r.up) {
        return r;
    }
    r.adc_hz = C12::adc_hz();
    (void)C12::internal(AdcInput::vrefint, true);
    (void)delay_us(clock, 30);   // VREFINT's start-up (DS14258 table 100)
    A1::select(AdcInput::vrefint);
    r.vref = A1::read_settled(4);
    r.vdda = A1::vdda_mv(r.vref);
    r.per = 0xFFFF'FFFFu;
    for (uint8_t round = 0; round < 4; ++round) {
        InterruptGuard g;
        const uint32_t t0 = CycleCounter::now();
        for (uint8_t i = 0; i < 16; ++i) {
            (void)A1::read();
        }
        const uint32_t per = (CycleCounter::now() - t0) / 16u;
        if (per < r.per) {
            r.per = per;
        }
    }
    {
        InterruptGuard g;
        const uint32_t t0 = CycleCounter::now();
        for (uint8_t i = 0; i < 64u; ++i) {
            (void)A1::ready();
        }
        r.isr_read = (CycleCounter::now() - t0 + 63u) / 64u;
    }
    A1::release();
    return r;
}

void te_adc() {
    // A conversion at 640.5 sampling cycles and 12 bits: 640.5 + 12.5 = 653
    // ADC cycles (28.4.12).
    const AdcReading sync = adc_round(AdcClockConfig{});   // HCLK / 4, 62.5 MHz
    const AdcReading kern = adc_round(
        AdcClockConfig{.mode = AdcClockMode::kernel, .source = AdcKernelClock::pll2_r, .prescaler = AdcPresc::div1});
    const uint32_t sync_floor = 653u * 4u;
    const uint32_t overhead = sync.per > sync_floor ? sync.per - sync_floor : 0u;
    const uint32_t kern_conv = kern.per > overhead ? kern.per - overhead : 0u;
    // The converter's rate on the kernel road, from the conversion time with
    // the synchronous road's software overhead taken off.
    const uint32_t kern_hz = kern_conv != 0u ? static_cast<uint32_t>(653ULL * SysClock::hz / kern_conv) : 0u;
    print(serial, "  HCLK / 4: init ", sync.up ? "true" : "FALSE", ", fadc ", sync.adc_hz, " Hz, ", sync.per,
          " cycles a conversion (653 ADC cycles are ", sync_floor, ": ", overhead, " of software), VREFINT ", sync.vref,
          " -> VDDA ", sync.vdda, " mV", crlf);
    print(serial, "  PLL2 R: init ", kern.up ? "true" : "FALSE", ", fadc ", kern.adc_hz, " Hz by the type, ", kern.per,
          " cycles a conversion, ", kern_hz, " Hz measured; VREFINT ", kern.vref, " -> VDDA ", kern.vdda, " mV", crlf);
    bench.verdict("both roads up, the kernel road at PLL2's R by the type (48 MHz)",
                  sync.up && kern.up && kern.adc_hz == SysClock::pll2_r_hz);
    // The bound on the rate. 653 cycles of 48 MHz are 3401 core cycles; the
    // software overhead moved over from the synchronous road is the same
    // code under the mask, and holds that road's latency from the start to
    // the sampling. DS14258 table 95's tLATR: 1.5 to 2.5 ADC clocks on the
    // kernel road (CKMODE 00), 7.8 to 13.1 core cycles at 48 MHz, against at
    // most 2.25 on HCLK / 4 (CKMODE 11), 0 to 9 core cycles: the kernel road
    // is 1.2 cycles shorter to 13.1 longer. The EOC poll sees its event up to
    // a turn late on either road - one read of ADC_ISR, timed here, and the
    // loop's instructions around it, as letter d counts them (one taken
    // branch fewer) - and each per-conversion figure is truncated by under a
    // cycle.
    const uint32_t conv = static_cast<uint32_t>(653ULL * SysClock::hz / SysClock::pll2_r_hz);
    const uint32_t turn = kern.isr_read + loop_cycles;
    const uint32_t low = 2u + turn + 1u;
    const uint32_t high = 14u + turn + 1u;
    print(serial, "  the conversion on PLL2 R: ", kern_conv, " cycles against ", conv, ", -", low, "..+", high,
          " allowed (a read of ADC_ISR ", kern.isr_read, " cycles)", crlf);
    bench.verdict("the kernel road's conversion takes 653 periods of 48 MHz, within the latency's and the poll's reach",
                  kern_conv + low >= conv && kern_conv <= conv + high);
    // VREFINT's code: one channel of one converter read on two clocks, each
    // reading within DS14258 table 97's total unadjusted error, 12 LSB
    // single-ended at most: the two at most 24 apart, 1.6 % of the code. The
    // supply's own movement between them is on top, and not charged.
    bench.verdict("VREFINT reads the same code on both roads within twice the converter's total error (24 LSB)",
                  sync.vref != 0u && udiff(sync.vref, kern.vref) <= 24u);
}

// =============================================================================
// f - the RNG on PLL1's Q
// =============================================================================
uint32_t words[4096];

void tf_rng() {
    const bool up = Rng::init<RngClock::pll1_q>(clock);
    const bool sel = Rng::kernel_clock() == RngClock::pll1_q;
    bool rate_ok = true;
    const RngConfig configs[2] = {RngConfig::nist, RngConfig::ais31};
    for (RngConfig c : configs) {
        const bool loaded = Rng::configure(c) && Rng::wait_ready();
        (void)Rng::fill_blocking(std::span<uint32_t>(words, 8));
        uint32_t t0 = 0;
        size_t got = 0;
        {
            InterruptGuard g;
            (void)Rng::wait_ready();
            t0 = CycleCounter::now();
            got = Rng::fill_blocking(std::span<uint32_t>(words, 4096));
        }
        // The first four words stand in the buffer at t0 (wait_ready()), so
        // the span holds 1023 periods of the generator, not 1024.
        const uint32_t cycles = CycleCounter::now() - t0;
        const uint32_t per_four = cycles / 1023u;
        const uint32_t figure = rng_cycles_per_four(c, SysClock::hz, SysClock::pll1_q_hz);
        print(serial, "  ", c == RngConfig::nist ? "configuration A" : "configuration C", ": ", got, " words in ",
              cycles, " cycles, ", per_four, " per four (36.5 at 25 MHz: ", figure, "); clock error ",
              Rng::clock_error() ? 1 : 0, ", seed error ", Rng::seed_error() ? 1 : 0, crlf);
        // The bound: PLL1's Q and HCLK are one crystal's, so the period is the
        // chapter's figure exactly; the reading of four words overlaps the
        // next round and the loop adds at most one poll turn per four (the
        // rng suite's letter b): the figure, minus the truncation's one
        // cycle, plus 32.
        rate_ok = rate_ok && loaded && got == 4096u && per_four + 1u >= figure && per_four <= figure + 32u &&
                  !Rng::clock_error() && !Rng::seed_error();
    }
    Rng::release();
    bench.verdict("the RNG up on PLL1's Q, RNGSEL reading it", up && sel);
    bench.verdict("configurations A and C: 4096 words, no clock or seed error, the time per four the chapter's figure "
                  "at 25 MHz",
                  rate_ok);
}

// =============================================================================
// g - a Stop and the way back
// =============================================================================
using Site = Stm32h5SleepSite<SysClock>;
using L2 = Lptim<2>;
volatile uint32_t wake_entries = 0;

/// An I2C host on the CSI, which its init() starts for itself (the suite's
/// type does not use the CSI), on pads no wire reaches: PB10 and PB12 with
/// their own pull-ups. A tenure to an address nobody holds is answered with
/// a NACK, which the host reads off the SDA it samples on the CSI.
constexpr I2cPins twi_pins{.scl = {'B', 10, PinFunction::af4}, .sda = {'B', 12, PinFunction::af4}};
using TwiCsi = I2cHost<2, twi_pins>;
volatile bool twi_done = false;

/// One empty write to address 0x29: its status, or 0xFF when no end came in
/// 5 ms (nine bits at 100 kHz are 0.1 ms).
uint8_t twi_probe() {
    TwiCsi::Request r{};
    r.addr = 0x29;
    twi_done = false;
    if (TwiCsi::start(r)) {
        return TwiCsi::status();
    }
    return brio::wait_until<Ruler>([] { return twi_done; }, 5'000u) ? TwiCsi::status() : uint8_t{0xFF};
}

/// One Stop at SVOS3, 5 ms long unless told otherwise, ended by LPTIM2 on the
/// LSE, and the site's resume_clock(), masked from before the WFI to after it.
struct StopTrip {
    bool armed = false;
    bool stopped = false;
    bool restored = false;
    uint32_t before = 0;
    uint32_t woke = 0;
    uint32_t after = 0;
    SysclkSource sws = SysclkSource::hsi;
    bool hsi48_after = false;
    uint32_t back_us = 0;   ///< resume_clock(), by LPTIM3 (LPTIM1 where there is none) on the HSI at 32 MHz / 32
};

template <typename S>
StopTrip stop_trip(uint16_t periods = 164u) {
    StopTrip t;
    t.before = RCC->CR;
    console_drain();
    // LPTIM2 on the LSE, its ARR match `periods` counts away (164: 5 ms):
    // the wake.
    L2::init();
    L2::kernel_clock(LptimClock::lse);
    t.armed = lptim_bring_up<L2>({.prescaler = LptimPrescaler::div1}, LptimFlag::arrm, periods) && L2::wake_line(true);
    Nvic::clear_pending(L2::irq());
    Nvic::enable(L2::irq());
    wake_entries = 0;
    Ticker::pause();
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    Pwr::clear_mode_flags();
    __disable_irq();
    (void)L2::start_continuous();
    (void)Pwr::arm(PwrMode::stop, StopConfig{});
    __DSB();
    __WFI();
    t.woke = RCC->CR;
    t.sws = Rcc::sysclk_status();
    (void)Pwr::arm(PwrMode::sleep);
    // The way back timed on the HSI, which every step of it leaves running
    // at 32 MHz: LPTIM3 on per_ck / 32, brought up after the wake so that no
    // kernel-clock request is there during the Stop.
#if defined(LPTIM3_BASE)
    using L3 = Lptim<3>;
    L3::init();
    L3::kernel_clock(LptimClock::per_ck);
    const bool timed = lptim_bring_up<L3>({.prescaler = LptimPrescaler::div32}, 0u, 0xFFFFu) && L3::start_continuous();
    brio::spin_us<RulerOf<Clock<ClockSource::hsi, 32'000'000>>>(5u);   // the counter's own start
    const std::optional<uint16_t> c0 = L3::count();
    t.restored = S::resume_clock();
    const std::optional<uint16_t> c1 = L3::count();
    t.back_us = timed && c0 && c1 ? static_cast<uint16_t>(*c1 - *c0) : 0u;
    L3::release();
#else
    // No LPTIM3 on this part: LPTIM1, which has per_ck too, times the way
    // back the same way when it is free: the way-back series of letter g,
    // not its users' trips, across which LPTIM1 counts PLL3's R (those
    // print 0 and judge no way back).
    if (!L1::bus_clock()) {
        L1::init();
        L1::kernel_clock(LptimClock::per_ck);
        const bool timed =
            lptim_bring_up<L1>({.prescaler = LptimPrescaler::div32}, 0u, 0xFFFFu) && L1::start_continuous();
        brio::spin_us<RulerOf<Clock<ClockSource::hsi, 32'000'000>>>(5u);   // the counter's own start
        const std::optional<uint16_t> c0 = L1::count();
        t.restored = S::resume_clock();
        const std::optional<uint16_t> c1 = L1::count();
        t.back_us = timed && c0 && c1 ? static_cast<uint16_t>(*c1 - *c0) : 0u;
        L1::release();
    } else {
        t.restored = S::resume_clock();
    }
#endif
    t.after = RCC->CR;
    t.hsi48_after = Rcc::hsi48_ready();
    __enable_irq();
    Ticker::resume();
    Ticker::advance(periods * 1000u / board::lse_hz);
    Nvic::disable(L2::irq());
    L2::release();
    t.stopped = Pwr::stop_flag();
    return t;
}

/// What a user of a kernel clock does, before a Stop and after it with no
/// new init(): each run's own measure.
struct Users {
    bool serial_exact = false;
    uint32_t serial_cycles = 0;
    uint32_t spi_cycles = 0;
    uint32_t sr_read = 0;
    uint8_t twi = 0xFF;
};
Users use_them() {
    Users u;
    uint32_t w = 0;
    u.serial_cycles = loop_run<LoopStop>(u.serial_exact, w);
    bool ok = false;
    (void)spi_run<Spi1P3>(64, ok);   // the code warm in the cache, as letter d does
    u.spi_cycles = spi_run<Spi1P3>(1088, ok);
    u.spi_cycles = ok ? u.spi_cycles : 0u;
    u.sr_read = sr_read_cycles<Spi1P3>();
    u.twi = twi_probe();
    return u;
}
void print_users(const char* when, const Users& u) {
    if constexpr (stop_on_uart5) {
        print(serial, "  ", when, ": UART5 on PLL2 Q, 1024 bytes in ", u.serial_cycles, " cycles, bytes ",
              u.serial_exact ? "exact" : "WRONG", "; SPI1 on PLL3 P, 1088 frames in ", u.spi_cycles,
              " cycles; I2C2 on the CSI, a probe of 0x29 answered ", u.twi, " (", i2c_nack_addr, " is the NACK)", crlf);
    } else {
        print(serial, "  ", when, ": USART3 on PLL2 Q, 1024 bytes in ", u.serial_cycles, " cycles, bytes ",
              u.serial_exact ? "exact" : "WRONG", "; SPI1 on PLL3 P, 1088 frames in ", u.spi_cycles,
              " cycles; I2C2 on the CSI, a probe of 0x29 answered ", u.twi, " (", i2c_nack_addr, " is the NACK)", crlf);
    }
}

/// The RNG's words over a millisecond, at most 64, with no init(): how many
/// came, the reason of the last short count, and the two status bits.
uint32_t rng_words_in_a_millisecond() {
    uint32_t got = 0;
    const uint32_t t0 = CycleCounter::now();
    while (got < 64u && CycleCounter::now() - t0 < SysClock::hz / 1000u) {
        got += static_cast<uint32_t>(Rng::fill(std::span<uint32_t>(words, 4)));
    }
    print(serial, got, " words of 64 in 1 ms, last error ", static_cast<uint8_t>(Rng::last_error()), ", RNG_SR ",
          hex(Rng::status()));
    return got;
}

void tg_users() {
    // The users set up once: USART3 on PLL2's Q, SPI1 on PLL3's P, I2C2 on
    // the CSI, the RNG on the HSI48, the CRS trimming the HSI48 to the LSE,
    // LPTIM1 counting PLL3's R.
    loop_mode = 4;
    const bool serial_up = LoopStop::init(clock, loop_baud);
    const bool spi_up = Spi1P3::init(clock);
    const bool twi_up = TwiCsi::init(clock, I2cClock::csi);
    Pin<'B', 10>::pull(PinPull::up);
    Pin<'B', 12>::pull(PinPull::up);
    const bool rng_up = Rng::init(clock);
    const bool crs_up = Crs::start({.sync = CrsSync::lse,
                                    .reload = crs_reload_for(board::lse_hz),
                                    .felim = crs_felim_for(crs_reload_for(board::lse_hz) + 1u, hsi48_trim_step_ppm)});
    const bool pll3r_up = lptim_on_pll3r<SysClock>() != 0u;
    const Users a = use_them();
    const uint8_t trim_before = Crs::trim();
    const std::optional<uint16_t> n0 = L1::count();
    const StopTrip t = stop_trip<Site>();
    const std::optional<uint16_t> n1 = L1::count();
    const Users b = use_them();
    const std::optional<uint16_t> n2 = L1::count();
    print_users("before the Stop", a);
    print_users("after it, no new init()", b);
    print(serial, "  RCC_CR before ", hex(t.before), ", at the wake ", hex(t.woke), ", after resume_clock() ",
          hex(t.after), "; the way back ", t.back_us, " us", crlf);
    const bool all_up = serial_up && spi_up && twi_up && rng_up && crs_up && pll3r_up && a.serial_exact &&
                        a.spi_cycles != 0u && a.twi == i2c_nack_addr;
    if constexpr (stop_on_uart5) {
        bench.verdict("every user up: UART5, SPI1, I2C2 on the CSI, the RNG, the CRS, LPTIM1", all_up);
    } else {
        bench.verdict("every user up: USART3, SPI1, I2C2 on the CSI, the RNG, the CRS, LPTIM1", all_up);
    }
    // Letter d's bound on the difference of two such runs: the same code on
    // the same kernel, before and after.
    const bool kept = t.restored && b.serial_exact && b.spi_cycles != 0u &&
                      udiff(a.spi_cycles, b.spi_cycles) <= spi_reach(SysClock::pll3_p_hz, b.sr_read);
    if constexpr (stop_on_uart5) {
        bench.verdict("UART5 and SPI1 on PLL outputs work after the Stop with no new init(): the bytes exact, the rates "
                      "the same",
                      kept);
    } else {
        bench.verdict("USART3 and SPI1 on PLL outputs work after the Stop with no new init(): the bytes exact, the rates "
                      "the same",
                      kept);
    }
    // The Stop clears CSION (measured: 11.4.9 does not say so); restore()
    // puts back what Rcc::csi_enable() was asked.
    bench.verdict("the Stop cleared CSION, resume_clock() brought the CSI back, and I2C2 on it answers with no new init()",
                  (t.before & RCC_CR_CSION) != 0u && (t.woke & RCC_CR_CSION) == 0u &&
                      (t.after & (RCC_CR_CSION | RCC_CR_CSIRDY)) == (RCC_CR_CSION | RCC_CR_CSIRDY) &&
                      b.twi == i2c_nack_addr);
    bench.verdict("LPTIM1 on PLL3's R counts on after the way back", n0 && n1 && n2 && *n1 != *n2);
    // CSION across a Stop again, under CSIKERON and under STOPKERWUCK (the
    // hardware sets it at the wake, 11.8.1), and the I2C on the CSI with
    // CSION clear in Run.
    constexpr uint32_t csi_bits = RCC_CR_CSION | RCC_CR_CSIRDY;
    Rcc::csi_on_in_stop(true);
    const StopTrip keron = stop_trip<Site>();
    Rcc::csi_on_in_stop(false);
    Rcc::csi_enable(false);
    const uint8_t probe_off = twi_probe();
    Rcc::stop_kernel_wake_on_csi(true);
    const StopTrip kerwuck = stop_trip<Site>();
    Rcc::stop_kernel_wake_on_csi(false);
    print(serial, "  RCC_CR's CSION and CSIRDY (0x300) before, at the wake, after: CSI on and CSIKERON ",
          hex(keron.before & csi_bits), " ", hex(keron.woke & csi_bits), " ", hex(keron.after & csi_bits),
          "; CSI off and STOPKERWUCK ", hex(kerwuck.before & csi_bits), " ", hex(kerwuck.woke & csi_bits), " ",
          hex(kerwuck.after & csi_bits), "; I2C2 on the CSI with CSION clear in Run: probe ", probe_off, crlf);
    bench.verdict("under CSIKERON the CSI comes back the same; under STOPKERWUCK the wake itself sets it and it stays",
                  (keron.after & csi_bits) == csi_bits && (kerwuck.woke & csi_bits) == csi_bits &&
                      (kerwuck.after & csi_bits) == csi_bits);
    // Under an `hsi` type with no kernel PLL the Stop leaves SYSCLK and the
    // scale as they were, and resume_clock() has nothing else to put back.
    console_drain();
    using Hsi64 = Clock<ClockSource::hsi, 64'000'000>;
    const bool hsi_up = Hsi64::init();
    Rcc::csi_enable(true);
    const bool csi_on = Rcc::csi_wait_ready();
    const StopTrip bare = stop_trip<Stm32h5SleepSite<Hsi64>>();
    const bool suite_back = SysClock::init();
    print(serial, "  under the HSI at 64 MHz alone: CSION and CSIRDY before, at the wake, after: ", hex(bare.before & csi_bits),
          " ", hex(bare.woke & csi_bits), " ", hex(bare.after & csi_bits), crlf);
    bench.verdict("under an hsi type with no kernel PLL resume_clock() brings the CSI back too",
                  hsi_up && csi_on && bare.stopped && bare.restored && suite_back && (bare.woke & csi_bits) == 0u &&
                      (bare.after & csi_bits) == csi_bits);
    Rcc::csi_enable(false);
    // The HSI48 is nobody's but its users': off after the way back.
    print(serial, "  the HSI48 ", t.hsi48_after ? "ON" : "off", " after resume_clock(); the CRS ",
          Crs::running() ? "running" : "stopped", ", TRIM ", trim_before, " before and ", Crs::trim(),
          " after; the RNG with the HSI48 off: ");
    const uint32_t off = rng_words_in_a_millisecond();
    Rcc::hsi48_enable(true);
    const bool hsi48_back = Rcc::hsi48_wait_ready();
    print(serial, crlf, "  the HSI48 started again, nothing else: ");
    const uint32_t latched = rng_words_in_a_millisecond();
    Rng::clear_clock_error();
    print(serial, crlf, "  then Rng::clear_clock_error(): ");
    const uint32_t cleared = rng_words_in_a_millisecond();
    print(serial, crlf);
    // 36.3.3: four words stand in the output buffer and a second set may wait
    // in the conditioning register, so eight at most without a clock.
    bench.verdict("the Stop left the HSI48 off, CRS_CR as it was, and the RNG on it made no more than its standing words",
                  !t.hsi48_after && Crs::running() && off <= 8u && hsi48_back);
    bench.verdict("the HSI48 started again and the clock error cleared, the RNG makes words (the flag alone holds it)",
                  latched == 0u && cleared == 64u);
    const StopTrip t1 = stop_trip<Site>();
    const bool again = Rng::init(clock);
    print(serial, "  after another Stop, Rng::init(clock) alone: ");
    const uint32_t after_init = rng_words_in_a_millisecond();
    print(serial, crlf);
    bench.verdict("Rng::init() alone brings the RNG back after a Stop", t1.restored && again && after_init == 64u);
    // The RNG on PLL1's Q across a Stop of its own.
    const bool on_pll = Rng::init<RngClock::pll1_q>(clock);
    const StopTrip t2 = stop_trip<Site>();
    print(serial, "  the RNG on PLL1 Q after a Stop, no new init(): ");
    const uint32_t pll_words = rng_words_in_a_millisecond();
    print(serial, crlf);
    bench.verdict("the RNG on PLL1's Q makes words after a Stop with no new init()",
                  on_pll && t2.restored && pll_words == 64u);
    Rng::release();
    Crs::stop();
    Rcc::hsi48_enable(false);
    TwiCsi::release();
    Rcc::csi_enable(false);
    Spi1P3::release();
    LoopStop::release();
    loop_mode = 0;
    L1::release();
}

/// The way back timed after Stops of four lengths: the crystal's start grows
/// with the time it was off.
struct Nap {
    uint16_t periods;   ///< of the LSE
    uint16_t ms;
    uint8_t rounds;
};
constexpr Nap naps[4] = {{164, 5, 10}, {655, 20, 10}, {1638, 50, 10}, {32767, 1000, 3}};

template <typename S>
bool way_back(const char* name) {
    bool ok = true;
    print(serial, "  resume_clock(), ", name, ":");
    for (const Nap& n : naps) {
        uint32_t lo = 0xFFFF'FFFFu;
        uint32_t hi = 0;
        for (uint8_t i = 0; i < n.rounds; ++i) {
            const StopTrip t = stop_trip<S>(n.periods);
            ok = ok && t.stopped && t.restored && t.back_us != 0u;
            lo = t.back_us < lo ? t.back_us : lo;
            hi = t.back_us > hi ? t.back_us : hi;
        }
        print(serial, " ", n.rounds, " Stops of ", n.ms, " ms ", lo, "..", hi, " us;");
    }
    print(serial, crlf);
    return ok;
}

void tg_cost() {
    bool ok = way_back<Site>("the suite's type (three PLLs)");
    console_drain();
    ok = board::Clock::init() && ok;
    ok = way_back<Stm32h5SleepSite<board::Clock>>("the board's (PLL1 alone)") && ok;
    console_drain();
    ok = SysClock::init() && ok;
    bench.verdict("sixty-six Stops, the clock put back after each", ok);
}

void tg_stop() {
    if (!Rcc::lse_ready()) {
        bench.verdict("the LSE runs (the wake's clock)", false);
        return;
    }
    const StopTrip t = stop_trip<Site>();
    const uint32_t plls_on = Rcc::pll_on_bit(1) | Rcc::pll_on_bit(2) | Rcc::pll_on_bit(3);
    print(serial, "  RCC_CR before ", hex(t.before), ", at the wake ", hex(t.woke), " (SYSCLK ",
          static_cast<uint8_t>(t.sws), "), after resume_clock() ", hex(t.after), "; STOPF ", t.stopped ? 1 : 0,
          ", wakes ", wake_entries, crlf);
    bench.verdict("the wake armed and taken, a Stop (STOPF)", t.armed && t.stopped && wake_entries >= 1u);
    bench.verdict("the Stop cleared PLL1ON, PLL2ON and PLL3ON and woke on the HSI (11.4.9)",
                  (t.before & plls_on) == plls_on && (t.woke & plls_on) == 0u && t.sws == SysclkSource::hsi);
    bench.verdict("resume_clock() answered true with every PLL locked and SYSCLK on PLL1 again",
                  t.restored && SysClock::kernel_plls_running() && Rcc::sysclk_status() == SysclkSource::pll1);
    bench.verdict("each PLL's configuration is the type's after the way back",
                  config_matches(1, SysClock::pll1_config, SysClock::pll1_root) &&
                      config_matches(2, SysClock::pll2_config, SysClock::pll2_root) &&
                      config_matches(3, SysClock::pll3_config, SysClock::pll3_root));
    root_line<SysClock>("PLL3 R against the LSE after the way back", crystal_ppm, true);
    tg_users();
    tg_cost();
}

// =============================================================================
// h - the cost
// =============================================================================
/// LPTIM2 on the LSE, free-running: the wall the init() figures are read on,
/// a count every 30.5 us; sixteen inits a figure make it 1.9 us.
uint16_t wall() {
    const std::optional<uint16_t> c = L2::count();
    return c ? *c : uint16_t{0};
}

using Plain = board::Clock;
/// The HSE kept on (for PLL3 on it), SYSCLK on the HSI at 64 MHz: the
/// state the lock times are taken from, every PLL free.
using HsiWithHse = Pll3OnHseSysHsi;

/// PLL i from off to locked, in core cycles at 64 MHz: configured (every
/// PLL off, as PLLxSRC wants), started, its ready flag polled.
uint32_t lock_cycles(uint8_t i, const PllConfig& c) {
    for (uint8_t k = 1; k <= 3; ++k) {
        Rcc::pll_enable(k, false);
        (void)Rcc::pll_wait(k, false);
    }
    if (!Rcc::pll_configure(i, c, static_cast<uint8_t>(PllRoot::hse))) {
        return 0u;
    }
    const uint32_t t0 = CycleCounter::now();
    Rcc::pll_enable(i, true);
    const bool ok = Rcc::pll_wait(i, true);
    const uint32_t t = CycleCounter::now() - t0;
    Rcc::pll_enable(i, false);
    (void)Rcc::pll_wait(i, false);
    return ok ? t : 0u;
}

void th_cost() {
    if (!Rcc::lse_ready()) {
        bench.verdict("the LSE runs (the wall's clock)", false);
        return;
    }
    console_drain();
    L2::init();
    L2::kernel_clock(LptimClock::lse);
    const bool wall_up = lptim_bring_up<L2>({.prescaler = LptimPrescaler::div1}, 0u, 0xFFFFu) && L2::start_continuous();
    uint32_t sum_kern = 0;
    uint32_t sum_plain = 0;
    bool all_ok = wall_up;
    // From the plain clock to the suite's (three PLLs configured, started
    // together, waited for), and back; sixteen of each, masked.
    {
        InterruptGuard g;
        all_ok = Plain::init() && all_ok;
        for (uint8_t i = 0; i < 16; ++i) {
            const uint16_t t0 = wall();
            all_ok = SysClock::init() && all_ok;
            const uint16_t t1 = wall();
            all_ok = Plain::init() && all_ok;
            const uint16_t t2 = wall();
            sum_kern += static_cast<uint16_t>(t1 - t0);
            sum_plain += static_cast<uint16_t>(t2 - t1);
        }
        all_ok = SysClock::init() && all_ok;
    }
    Ticker::advance((sum_kern + sum_plain) * 1000u / board::lse_hz + 1u);
    // The lock times, ten each, from the HSI at 64 MHz with the HSE on.
    struct Lock {
        const char* name;
        uint8_t pll;
        PllConfig cfg;
        uint32_t limit_us;
    };
    const Lock locks[4] = {
        {"PLL1, the suite's (wide VCO)", 1, SysClock::pll1_config, 100u},
        {"PLL2, the suite's (wide VCO)", 2, SysClock::pll2_config, 100u},
        {"PLL3, the suite's (wide VCO)", 3, SysClock::pll3_config, 100u},
        {"PLL2, medium VCO (a 1 MHz reference)", 2, PllConfig{8, 192, 0, 4, 0, 0, true}, 80u},
    };
    uint32_t lo[4] = {0xFFFF'FFFFu, 0xFFFF'FFFFu, 0xFFFF'FFFFu, 0xFFFF'FFFFu};
    uint32_t hi[4] = {};
    bool locked = true;
    bool cleared = false;
    bool plain_r = false;
    {
        InterruptGuard g;
        // What a type leaves in the PLLs it does not run (11.8.7 .. 11.8.9):
        // no root, M 0, R's divider 0 - PLL1 too, under an `hsi` type.
        plain_r = Plain::init() && (RCC->PLL1DIVR & RCC_PLL1DIVR_PLL1R_Msk) == 0u && RCC->PLL2CFGR == 0u &&
                  RCC->PLL3CFGR == 0u;
        locked = HsiWithHse::init();
        cleared = RCC->PLL1CFGR == 0u && RCC->PLL2CFGR == 0u && (RCC->PLL1DIVR & RCC_PLL1DIVR_PLL1R_Msk) == 0u &&
                  (RCC->PLL2DIVR & RCC_PLL1DIVR_PLL1R_Msk) == 0u && RCC->PLL3CFGR != 0u;
        for (uint8_t k = 0; k < 4; ++k) {
            for (uint8_t n = 0; n < 10; ++n) {
                const uint32_t c = lock_cycles(locks[k].pll, locks[k].cfg);
                locked = locked && c != 0u;
                lo[k] = c < lo[k] ? c : lo[k];
                hi[k] = c > hi[k] ? c : hi[k];
            }
        }
        locked = SysClock::init() && locked;
    }
    Ticker::advance(2u);
    L2::release();
    // 16 inits, a count 1e6 / 32768 us: us = counts x 1e6 / (16 x 32768).
    const uint32_t kern_us = static_cast<uint32_t>(static_cast<uint64_t>(sum_kern) * 1'000'000u / (16u * board::lse_hz));
    const uint32_t plain_us = static_cast<uint32_t>(static_cast<uint64_t>(sum_plain) * 1'000'000u / (16u * board::lse_hz));
    print(serial, "  Clock::init(): the suite's (PLL1 P, Q, R, PLL2 and PLL3) from the plain clock ", kern_us,
          " us; the plain clock (PLL1 P alone) from the suite's ", plain_us, " us (sixteen each, on the LSE)", crlf);
    bool under = locked;
    for (uint8_t k = 0; k < 4; ++k) {
        const uint32_t lo_us = lo[k] / 64u;
        const uint32_t hi_us = (hi[k] + 63u) / 64u;
        const PllConfig& c = locks[k].cfg;
        print(serial, "  lock ", locks[k].name, ": M ", c.m, " N ", c.n, ", reference ", board::hse_hz / c.m,
              " Hz, VCO ", board::hse_hz / c.m * c.n, " Hz: ", lo[k], "..", hi[k], " cycles at 64 MHz, ", lo_us, "..",
              hi_us, " us (tLOCK at most ", locks[k].limit_us, " us)", crlf);
        under = under && hi_us <= locks[k].limit_us;
    }
    bench.verdict("every init() answered true, the wall ran", all_ok);
    bench.verdict("a PLL the type does not run is cleared (no root, M 0, R's divider 0), PLL1 too; an unused R of a "
                  "PLL that runs has its divider at 0",
                  cleared && plain_r);
    bench.verdict("each lock inside DS14258's tLOCK (table 48: 100 us wide; table 49: 80 us medium), ten times each",
                  under);
    bench.verdict("and the suite's clock is back", Rcc::sysclk_status() == SysclkSource::pll1 &&
                                                       SysClock::kernel_plls_running());
}

// =============================================================================
// i - the first milliseconds of a PLL's output
// =============================================================================
// Two instruments. The first is a 31 ms window of LPTIM1 at kernel / 128,
// opened as letter b's is but straight after the counter's start: it loses
// counts, and its three rows ask whose they are - after an init() at once,
// with the counter stopped and started again and no init() in between, and
// after an init() with a millisecond between the counter's start and the
// window. The second does not use the counter's start at all: LPTIM1 runs
// on PLL3's R undivided (33 ns a count), already started, its channel 2
// capturing the LSE's edges in hardware (table 536), when PLL3 is stopped
// and started again; the counter stands while its clock does. Each capture
// is a count of the PLL's periods at an LSE edge, 915.5 a period of 30.5 us,
// and SYSCLK is the HSE itself, no PLL1, with the DWT counting it.

constexpr uint32_t edges = 1024u;   // 31 ms
uint16_t cap_[edges];
uint32_t stamp_[edges];

struct Span {
    int32_t lo = 0x7FFF'FFFF;
    int32_t hi = -0x7FFF'FFFF;
    void take(int32_t v) {
        lo = v < lo ? v : lo;
        hi = v > hi ? v : hi;
    }
};
void print_signed(int32_t v) { print(serial, v < 0 ? "-" : "+", iabs(v)); }
void print_span(const Span& s) {
    print_signed(s.lo);
    print(serial, "..");
    print_signed(s.hi);
}

/// The /128 window's missing counts in ppm of its 31 ms, against 30 MHz.
int32_t early_ppm() {
    const uint32_t n = pll3r_counts_over_lse(1024u);
    return sppm(static_cast<uint32_t>(static_cast<uint64_t>(n) * 128u * board::lse_hz / 1024u), SysClock::pll3_r_hz);
}

bool ti_windows() {
    Span row[3];
    bool ok = true;
    for (uint8_t k = 0; k < 8u; ++k) {
        console_drain();
        ok = board::Clock::init() && SysClock::init() && lptim_on_pll3r<SysClock>() != 0u && ok;
        row[0].take(early_ppm());                       // an init(), then at once
        // The same window ends on an LSE edge, so what follows it is locked
        // to the LSE: eight delays of 4 us walk the counter's start across
        // the LSE's period, as the init()'s length does for the first row.
        brio::spin_us<Ruler>(1u + 4u * k);
        L1::reset();
        ok = lptim_on_pll3r<SysClock>() != 0u && ok;
        row[1].take(early_ppm());                       // the counter started again, no init()
        ok = board::Clock::init() && SysClock::init() && lptim_on_pll3r<SysClock>() != 0u && ok;
        brio::spin_us<Ruler>(1000u + 4u * k);
        row[2].take(early_ppm());                       // an init(), a millisecond, then
        Ticker::advance(3u * 1024u * 1000u / board::lse_hz + 1u);
    }
    L1::release();
    print(serial, "  31 ms of PLL3 R / 128 from the window's opening, eight each, ppm from 30 MHz (a count is 136): "
                  "after an init(), at once ");
    print_span(row[0]);
    print(serial, "; the counter started again, no init() ");
    print_span(row[1]);
    print(serial, "; after an init(), 1 ms after the counter's start ");
    print_span(row[2]);
    print(serial, crlf);
    return ok;
}

/// One start of PLL3 under the captures: what its output is short of its
/// settled rate, by the LSE.
struct FirstEdges {
    bool ok = false;
    uint32_t lock_ns = 0;        ///< PLL3ON to PLL3RDY
    int32_t first_us = 0;        ///< the ready flag to the first captured edge
    int32_t ahead_ns = 0;        ///< the counts standing at that edge, less the time since the ready flag
    int32_t deficit_ns[8] = {};  ///< at edges 0, 1, 2, 4, 8, 16, 32, 128: the output's lag on its settled rate
    bool false_edge = false;     ///< the first capture was no edge of the LSE (below)
    int32_t worst = 0;           ///< the first 33 periods' counts: the farthest from the settled one, in 1/8 count
    int32_t worst_ppm = 0;
};
constexpr uint32_t deficit_at[8] = {0, 1, 2, 4, 8, 16, 32, 128};

/// SYSCLK on the HSE, PLL3 on it, no PLL1.
using OnHse = Clock<ClockSource::hse, board::hse_hz, board::hse_hz, HseMode::crystal, PllOutputs{.pll3_r = 30'000'000}>;

/// PLL3 stopped and started again under clock type C (already running, LPTIM1
/// capturing); with `restart_hse` the crystal too, off for 50 ms before - the
/// tree of a reset or a Stop. Masked by the caller.
template <typename C>
FirstEdges first_edges(bool restart_hse) {
    FirstEdges r{};
    Rcc::pll_enable(3, false);
    if (!Rcc::pll_wait(3, false)) {
        return r;
    }
    if (restart_hse) {
        Rcc::hse_disable();
        brio::spin_us<RulerOf<C>>(50'000u);
        if (!Rcc::hse_enable(HseMode::crystal) || !Rcc::hse_wait_ready()) {
            return r;
        }
    }
    const std::optional<uint16_t> frozen = L1::count();   // the clock is off: it stands
    (void)L1::compare(1);
    L1::clear_flags(LptimFlag::cc2 | LptimFlag::cc2of);
    const uint32_t t_on = CycleCounter::now();
    Rcc::pll_enable(3, true);
    if (!Rcc::pll_wait(3, true) || !frozen) {
        return r;
    }
    const uint32_t t_rdy = CycleCounter::now();
    for (uint32_t i = 0; i < edges; ++i) {
        const uint32_t from = CycleCounter::now();
        while ((L1::status() & LptimFlag::cc2) == 0u) {
            if (CycleCounter::now() - from > C::hz / 1000u) {
                return r;   // a millisecond with no LSE edge
            }
        }
        stamp_[i] = CycleCounter::now();
        cap_[i] = L1::compare(1);
        if (i == 1u) {
            L1::clear_flags(LptimFlag::cc2of);   // a false first capture and an edge close behind it
        }
    }
    r.ok = (L1::status() & LptimFlag::cc2of) == 0u;   // none missed
    // The capture's edge detector runs on the kernel clock too: where the
    // LSE changed while it stood, the clock's return reads as an edge, and
    // the first capture is then that return. It comes at the ready flag, so
    // a first capture within 5 us of the flag is dropped, and the edges are
    // numbered from the next (a real edge that came so early goes with it).
    const uint32_t mhz = C::hz / 1'000'000u;
    r.false_edge = stamp_[0] - t_rdy < 5u * mhz;
    const uint32_t e0 = r.false_edge ? 1u : 0u;
    // The settled rate: the last 512 periods' counts, `settled` per 512.
    uint32_t settled = 0;
    for (uint32_t i = edges / 2u; i < edges; ++i) {
        settled += static_cast<uint16_t>(cap_[i] - cap_[i - 1u]);
    }
    // The lag at edge k: the counts from k to the last edge the settled rate
    // makes, less those captured - positive where the output was behind.
    const auto lag_ns = [&](uint32_t edge) {
        const uint32_t k = e0 + edge;
        uint32_t got = 0;
        for (uint32_t i = k + 1u; i < edges; ++i) {
            got += static_cast<uint16_t>(cap_[i] - cap_[i - 1u]);
        }
        const int64_t want = static_cast<int64_t>(settled) * (edges - 1u - k);   // in 1/512 count
        return static_cast<int32_t>((want - static_cast<int64_t>(got) * 512) * 1000 / (512 * 30));
    };
    for (uint8_t i = 0; i < 8u; ++i) {
        r.deficit_ns[i] = lag_ns(deficit_at[i]);
    }
    for (uint32_t i = e0 + 1u; i <= e0 + 33u; ++i) {
        const int32_t d = static_cast<int32_t>(static_cast<uint16_t>(cap_[i] - cap_[i - 1u])) * 8 -
                          static_cast<int32_t>(settled / 64u);
        if (iabs(d) > iabs(r.worst)) {
            r.worst = d;
        }
    }
    r.worst_ppm = static_cast<int32_t>(static_cast<int64_t>(r.worst) * 1'000'000 / (settled / 64u));
    r.lock_ns = (t_rdy - t_on) * 1000u / mhz;
    const int32_t since = static_cast<int32_t>((stamp_[e0] - t_rdy) * 1000u / mhz);
    r.first_us = since / 1000;
    // Table 541: a capture is the event's count plus two at this prescaler.
    const uint16_t ran = static_cast<uint16_t>(cap_[e0] - 2u - *frozen);
    r.ahead_ns = static_cast<int32_t>(ran) * 1000 / 30 - since;
    return r;
}

/// Eight starts of PLL3 under C, the rows printed as spans.
template <typename C>
bool ti_edges(const char* name, bool restart_hse) {
    console_drain();
    bool ok = C::init();
    L1::init();
    ok = ok && L1::template kernel_clock<LptimClock::pll3_r>(C{}) != 0u;
    ok = ok && LptimCapture<L1, 1>::setup(LptimPrescaler::div1, LptimCapture2Source::lptim1_lse);
    Span lock, first, ahead, worst;
    Span lag[8];
    uint8_t dropped = 0;
    if (ok) {
        InterruptGuard g;
        brio::spin_us<RulerOf<C>>(2000u);
        for (uint8_t k = 0; k < 8u; ++k) {
            const FirstEdges e = first_edges<C>(restart_hse);
            ok = ok && e.ok;
            lock.take(static_cast<int32_t>(e.lock_ns));
            first.take(e.first_us);
            ahead.take(e.ahead_ns);
            worst.take(e.worst_ppm);
            dropped = static_cast<uint8_t>(dropped + (e.false_edge ? 1u : 0u));
            for (uint8_t i = 0; i < 8u; ++i) {
                lag[i].take(e.deficit_ns[i]);
            }
            brio::spin_us<RulerOf<C>>(1000u + 4u * k);   // another phase against the LSE
        }
    }
    L1::release();
    ok = SysClock::init() && ok;
    Ticker::advance(8u * (restart_hse ? 83u : 33u));
    print(serial, "  ", name, ", eight starts: the lock ", lock.lo, "..", lock.hi, " ns; the first LSE edge ", first.lo, "..",
          first.hi, " us after the ready flag, the counts standing there less that time ");
    print_span(ahead);
    print(serial, " ns (", dropped, " first captures dropped)", crlf, "    the output's lag on its settled rate in ns (a count is 33) at edge");
    for (uint8_t i = 0; i < 8u; ++i) {
        print(serial, " ", deficit_at[i], ": ");
        print_span(lag[i]);
    }
    print(serial, crlf, "    each of the first 33 periods of 30.5 us against the settled one: ");
    print_span(worst);
    print(serial, " ppm at the farthest (a count is 1092)", crlf);
    // 11.4.5 promises the output within 2 % of its rate once PLLxRDY is up;
    // a period's count is known to one at each end, 2 of 915.5, 0.22 %.
    return ok && worst.lo >= -22'200 && worst.hi <= 22'200;
}

void ti_first() {
    if (!Rcc::lse_ready()) {
        bench.verdict("the LSE runs (the edges captured)", false);
        return;
    }
    bench.verdict("the 31 ms windows ran (printed: whose the missing counts are)", ti_windows());
    bench.verdict("PLL3 started on a running crystal, SYSCLK on the HSE: every period of the first millisecond within 2 %",
                  ti_edges<OnHse>("PLL3 on a running HSE, SYSCLK the HSE, no PLL1", false));
    bench.verdict("PLL3 started on a crystal just started, SYSCLK on the HSI: the same",
                  ti_edges<Pll3OnHseSysHsi>("PLL3 on an HSE off for 50 ms and ready again, SYSCLK the HSI at 64 MHz", true));
    bench.verdict("and the suite's clock is back", Rcc::sysclk_status() == SysclkSource::pll1 &&
                                                       SysClock::kernel_plls_running());
}

void banner() {
    print(serial, crlf, "test_stm32h5_pll - the kernel PLLs: PLL1 Q/R, PLL2, PLL3, their roots, a Stop, the cost", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void USART3_IRQHandler() {
    if (loop_mode == 2u) {
        (void)LoopQ2::isr();
    } else if (loop_mode == 3u) {
        (void)LoopQ3::isr();
    } else if (!stop_on_uart5 && loop_mode == 4u) {
        (void)LoopStop::isr();
    } else if (loop_mode == 5u) {
        (void)LoopHsi::isr();
    } else if (loop_mode == 6u) {
        (void)LoopCsi::isr();
    } else if (loop_mode == 7u) {
        (void)LoopLse::isr();
    }
}
#if defined(STM32H523xx)
extern "C" void UART5_IRQHandler() {
    if (loop_mode == 4u) {
        (void)LoopStop::isr();
    }
}
#endif
extern "C" void I2C2_EV_IRQHandler() {
    if (TwiCsi::isr()) {
        twi_done = true;
    }
}
extern "C" void I2C2_ER_IRQHandler() {
    if (TwiCsi::error_isr()) {
        twi_done = true;
    }
}
extern "C" void LPTIM2_IRQHandler() {
    (void)L2::isr();
    wake_entries = wake_entries + 1u;
}
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    lse_started = brio::Rcc::lse_enable(brio::LseDrive::medium_high);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the registers against the type's searched configurations", ta_registers);
    bench.letter('b', "PLL3's R against the LSE through LPTIM1, from each root", tb_lse);
    bench.letter('c', "USART3 on PLL2's Q and PLL3's Q: the bytes and the byte time", tc_usart);
    bench.letter('d', "SPI1 and SPI6 on five PLL outputs: the frame time", td_spi);
    bench.letter('e', "ADC1 on PLL2's R: the conversion time and VDDA", te_adc);
    bench.letter('f', "the RNG on PLL1's Q: words and their rate", tf_rng);
    bench.letter('g', "a Stop and resume_clock(): every PLL back", tg_stop);
    bench.letter('h', "the cost: init() with and without the PLLs, the lock times", th_cost);
    bench.letter('i', "the first milliseconds of a PLL's output", ti_first);
    bench.letter('k', "USART3 on the HSI, the CSI and the LSE, each off and on", tk_oscillators);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1+PLL2+PLL3" : "FAILED", " tick=",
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
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
