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
// PB3/PB4/PB5 (the JTAG pads the SWD probe does not use): pads no wire of
// the pair reaches, so the other board may run anything.
//
// THE CLOCK: the suite's type runs SYSCLK at 250 MHz from the 8 MHz
// crystal (PLL1's P) and every other output at once - PLL1's Q at 25 MHz
// and R at 100 MHz, PLL2's P, Q and R at 80, 60 and 48 MHz, PLL3's P, Q
// and R at 120, 40 and 30 MHz - all from the crystal. Two rulers:
//  - THE INDEPENDENT ONE is the board's 32.768 kHz LSE crystal: LPTIM1
//    counts PLL3's R output (its one PLL kernel, ES0565 2.11.5 keeping it
//    off PLL2's P) across a window SysTick times on the LSE (letter b);
//  - THE CORE'S CYCLE COUNTER, PLL1's P from the same 8 MHz crystal, times
//    every other output through the peripheral it clocks (letters c to f).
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
//      on and the CSI off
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
//      cycles, VDDA the same on both
//   f  the RNG on PLL1's Q: words, no clock error, the time per four words
//      against RM0481 36.5's figure at 25 MHz
//   g  a Stop clears PLL1ON, PLL2ON, PLL3ON (11.4.9) and the sleep site's
//      resume_clock() puts every PLL of the type back; PLL3's R measured
//      against the LSE again
//   h  the cost: Clock::init() with and without the kernel PLLs, and each
//      PLL's lock time against DS14258 table 48's tLOCK (wide VCO) and
//      table 49's (medium VCO)
//
// build: boards = h562rg,h562vg
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "board.hpp"
#include "stm32h5/adc.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/flash.hpp"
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
    uint32_t early_hz = 0;   ///< PLL3's R over the first 1024 LSE periods after the lock (31 ms)
};

template <typename C>
RootReading read_root() {
    RootReading r{};
    console_drain();
    r.init_ok = C::init();
    if (r.init_ok) {
        (void)lptim_on_pll3r<C>();
        // The first 31 ms after PLL3RDY counted apart: 11.4.5 promises the
        // output within 2 % of its rate at the ready flag, not at it; the
        // window that is judged starts after this one.
        const uint32_t early = pll3r_counts_over_lse(1024u);
        r.early_hz = static_cast<uint32_t>(static_cast<uint64_t>(early) * 128u * board::lse_hz / 1024u);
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
    Ticker::advance((2u * lse_periods + 1024u) * 1000u / board::lse_hz);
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
          ", ", b < 0 ? "-" : "+", iabs(b), " ppm; PLL3 R over the first 31 ms after its lock ", r.early_hz,
          " Hz (", sppm(r.early_hz, want) < 0 ? "-" : "+", r.early_hz != 0u ? iabs(sppm(r.early_hz, want)) : 0u,
          " ppm, a count 136 ppm, printed)", crlf);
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
/// Which task USART3's vector serves: 0 none, 2 LoopQ2, 3 LoopQ3.
volatile uint8_t loop_mode = 0;

constexpr uint32_t loop_baud = 1'000'000u;
uint8_t loop_out[1152];

/// 1152 bytes out of USART3 and back on its own pad (the receiver hears its
/// own transmitter), and the cycles between the moment the received count
/// first reads 64 and the moment it first reads 1088: 1024 frames, timed
/// by two events of one kind (the receive interrupt that lands bytes in the
/// ring, every four bytes at the FIFO's threshold), so whatever fixed delay
/// that path has falls out of the difference. Whether every byte came back.
template <typename L>
uint32_t loop_run(bool& exact) {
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
    constexpr uint32_t budget = SysClock::hz / 50u;   // 20 ms: twice the 11.5 ms the bytes take
    while (CycleCounter::now() - start < budget) {
        const uint32_t n = L::rx_pending();
        const uint32_t t = CycleCounter::now();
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
    const uint32_t c1 = up ? loop_run<L>(e1) : 0u;
    const uint32_t c2 = up ? loop_run<L>(e2) : 0u;
    L::release();
    loop_mode = 0;
    // A frame is ten bits of BRR kernel periods; at 1 Mbaud from 60 or
    // 40 MHz BRR divides exactly (60, 40), so a byte is 10 us, 2500 cycles at
    // 250 MHz, whichever the kernel - and only if the kernel runs at the
    // rate the divisor was derived from.
    const uint32_t ker = L::template kernel_hz<SysClock>();
    const uint32_t brr = (ker + loop_baud / 2u) / loop_baud;
    const uint32_t want = static_cast<uint32_t>(1024ULL * 10u * brr * SysClock::hz / ker);
    print(serial, "  ", name, ": kernel ", ker, " Hz, BRR ", brr, ", init ", up ? "true" : "FALSE",
          "; 1024 bytes landed in ", c1, " and ", c2, " cycles against ", want, "; bytes back ",
          e1 && e2 ? "exact" : "WRONG", crlf);
    // The bound: one crystal's clocks, so a continuous transmitter makes
    // exactly 2500 cycles a byte; each stamp is late by the receive
    // interrupt's latency and the polling loop's turn, a tick's handler
    // landing in either at worst - some 300 cycles: within 300 cycles in the
    // 1024 bytes, 0.3 of a cycle a byte.
    return up && e1 && e2 && c1 != 0u && c2 != 0u && udiff(c1, want) <= 300u && udiff(c2, want) <= 300u;
}

void tc_usart() {
    bench.verdict("USART3 on PLL2's Q (60 MHz): every byte back, the byte time 10 us within 0.3 of a cycle",
                  loop_line<LoopQ2>("PLL2 Q", 2));
    bench.verdict("USART3 on PLL3's Q (40 MHz): the same", loop_line<LoopQ3>("PLL3 Q", 3));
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
using Spi6Q2 = SpiHost<6, solo6, NoDmaEngine, NoDmaEngine, SpiKernel::pll2_q>;
using Spi6Q3 = SpiHost<6, solo6, NoDmaEngine, NoDmaEngine, SpiKernel::pll3_q>;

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

template <typename H>
bool spi_line(const char* name) {
    const bool up = H::init(clock);
    bool o1 = false;
    bool o2 = false;
    (void)spi_run<H>(64, o1);   // the setting written once, the code warm
    const uint32_t c1 = up ? spi_run<H>(64, o1) : 0u;
    const uint32_t c2 = up ? spi_run<H>(1088, o2) : 0u;
    H::release();
    const uint32_t ker = H::reference_hz();
    // 1024 frames of 8 bits at kernel / 16: 1024 x 128 kernel periods.
    const uint64_t want = 1024ULL * 128u * SysClock::hz / ker;
    const uint32_t diff = c2 - c1;
    print(serial, "  ", name, ": kernel ", ker, " Hz, SCK ", ker / 16u, " Hz; 64 frames in ", c1, " cycles, 1088 in ",
          c2, "; 1024 frames ", diff, " cycles against ", static_cast<uint32_t>(want), crlf);
    // The bound: one crystal's clocks, so frames back to back (MIDI 0, the
    // polled loop keeps the FIFO fed) take exactly 128 kernel periods each;
    // the two runs' fixed parts are the same code under the mask and differ
    // by a flash line or a cache miss at most (tens of cycles): 64 cycles in
    // the 1024 frames.
    return up && o1 && o2 && udiff(diff, static_cast<uint32_t>(want)) <= 64u;
}

void td_spi() {
    bench.verdict("SPI1 on PLL1's Q (25 MHz): 1024 frames take 1024 x 128 kernel periods",
                  spi_line<Spi1Q1>("SPI1 on PLL1 Q"));
    bench.verdict("SPI1 on PLL2's P (80 MHz): the same", spi_line<Spi1P2>("SPI1 on PLL2 P"));
    bench.verdict("SPI1 on PLL3's P (120 MHz): the same", spi_line<Spi1P3>("SPI1 on PLL3 P"));
    bench.verdict("SPI6 on PLL2's Q (60 MHz): the same", spi_line<Spi6Q2>("SPI6 on PLL2 Q"));
    bench.verdict("SPI6 on PLL3's Q (40 MHz): the same", spi_line<Spi6Q3>("SPI6 on PLL3 Q"));
    bench.verdict("SPI1's and SPI6's kernel fields read the PLL codes they were given (11.8.42)",
                  Spi<1>::kernel_clock() == spi_kernel_code(1, SpiKernel::pll3_p) &&
                      Spi<6>::kernel_clock() == spi_kernel_code(6, SpiKernel::pll3_q));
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
    // The bound on the rate: the overhead moved over from the synchronous
    // road is the same code under the mask; the kernel road adds the
    // resynchronization of an asynchronous clock, a few ADC cycles (28.4.3
    // gives the trigger-to-start latency of the asynchronous mode as
    // uncertain to within one ADC cycle; four is charged): 4 of 653, 0.6 %,
    // and the per-conversion figure's truncation, one cycle of 3400: 1 %.
    bench.verdict("the kernel road's conversion time says 48 MHz within 1 %",
                  kern_hz != 0u && udiff(kern_hz, SysClock::pll2_r_hz) * 100u <= SysClock::pll2_r_hz);
    // VDDA: the same supply measured twice, VREFINT's code within its
    // repeatability (a few LSB of some 1500): 1 %.
    bench.verdict("VDDA through VREFINT is the same on both roads within 1 %",
                  sync.vdda != 0u && udiff(sync.vdda, kern.vdda) * 100u <= sync.vdda);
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

void tg_stop() {
    if (!Rcc::lse_ready()) {
        bench.verdict("the LSE runs (the wake's clock)", false);
        return;
    }
    const uint32_t before = RCC->CR;
    console_drain();
    // LPTIM2 on the LSE, its ARR match 164 counts away (5 ms): the wake.
    L2::init();
    L2::kernel_clock(LptimClock::lse);
    const bool armed = lptim_bring_up<L2>({.prescaler = LptimPrescaler::div1}, LptimFlag::arrm, 164u) &&
                       L2::wake_line(true);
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
    const uint32_t woke = RCC->CR;
    const SysclkSource sws = Rcc::sysclk_status();
    (void)Pwr::arm(PwrMode::sleep);
    const bool restored = Site::resume_clock();
    const uint32_t after = RCC->CR;
    __enable_irq();
    Ticker::resume();
    Ticker::advance(5u);
    Nvic::disable(L2::irq());
    L2::release();
    const bool stopped = Pwr::stop_flag();
    const uint32_t plls_on = Rcc::pll_on_bit(1) | Rcc::pll_on_bit(2) | Rcc::pll_on_bit(3);
    print(serial, "  RCC_CR before ", hex(before), ", at the wake ", hex(woke), " (SYSCLK ",
          static_cast<uint8_t>(sws), "), after resume_clock() ", hex(after), "; STOPF ", stopped ? 1 : 0, ", wakes ",
          wake_entries, crlf);
    bench.verdict("the wake armed and taken, a Stop (STOPF)", armed && stopped && wake_entries >= 1u);
    bench.verdict("the Stop cleared PLL1ON, PLL2ON and PLL3ON and woke on the HSI (11.4.9)",
                  (before & plls_on) == plls_on && (woke & plls_on) == 0u && sws == SysclkSource::hsi);
    bench.verdict("resume_clock() answered true with every PLL locked and SYSCLK on PLL1 again",
                  restored && SysClock::kernel_plls_running() && Rcc::sysclk_status() == SysclkSource::pll1);
    bench.verdict("each PLL's configuration is the type's after the way back",
                  config_matches(1, SysClock::pll1_config, SysClock::pll1_root) &&
                      config_matches(2, SysClock::pll2_config, SysClock::pll2_root) &&
                      config_matches(3, SysClock::pll3_config, SysClock::pll3_root));
    root_line<SysClock>("PLL3 R against the LSE after the way back", crystal_ppm, true);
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
    {
        InterruptGuard g;
        locked = HsiWithHse::init();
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
    bench.verdict("each lock inside DS14258's tLOCK (table 48: 100 us wide; table 49: 80 us medium), ten times each",
                  under);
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
        } else if (!bench.handle(static_cast<char>(c))) {
            brio::print(serial, "unknown letter (? for the menu)", brio::crlf);
        }
        bench.prompt();
    }
}
