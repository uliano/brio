// test_stm32g4_platform - the reference bench suite for the STM32G4's
// PLATFORM: the running half (the PRIMASK critical section, the idle hook,
// the SysTick timebase), stm32g4/delay.hpp (the microsecond busy-wait), the
// cycle counter, the clock tree as the registers hold it against what the
// Clock task's constants say, the clock's RATE at every rung (every rate
// letter f sets) against an independent ruler, the flash's
// fetch aids, the console transport's cost, the platform's own costs, and
// the panic breadcrumb without a reset.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The console is USART2 on PA2/PA3, wired to the WeAct
// MiniDebug's virtual COM port. THE INDEPENDENT RULER is the board's
// 32.768 kHz LSE crystal: TIM16 captures it (stm32g4/clock.hpp's LseRuler)
// while counting HCLK - so a rate the clock task claims is checked against
// a crystal it does not come from. No letter drives PC13 or asks for the
// key: on this package a toggling PC13 disturbs the LSE (ES0430 2.2.8), so
// the key is not touched while letter f runs.
//
// What is exercised, letter by letter:
//   a  the boot story: the device id and revision, the unique id, the
//      flash size, the package register against the package the build
//      names, the option bytes the image depends on, no breadcrumb pending
//   b  the critical section: PRIMASK saved and restored, nesting, and the
//      idle hook returning on the tick
//   c  the SysTick timebase: the reload, ticks/millis/secs/now coherence,
//      the VAL-delta accumulation delay.hpp is built on, and the DWT's
//      cycle counter against the same span
//   d  delay_us: never early on SysTick's counter, a thousand 100 us waits
//      against the kernel tick, the cap
//   e  the clock tree: SWS, the PLL's ratio and root, the HSE's mode, the
//      core voltage range, the flash latency, the fetch aids, the
//      prescalers - each register against the task's constant
//   f  THE RATE OF EVERY RUNG against the LSE: the suite's 170 MHz (range
//      1 boost), 150 MHz (range 1 normal), 96 MHz and 72 MHz (each side of
//      80 MHz), the PLL in range 2 at 26 MHz, the crystal undivided in
//      range 1 and in range 2, the HSI16 in both ranges, the PLL from the
//      HSI16 at 160 MHz - each set by Clock::apply() from the suite's own
//      rate - and 64 MHz in range 1 boost entered from range 1 normal and
//      left to it, with the registers it leaves; each counted over 8192
//      LSE periods and judged within the derived bounds of its root; the
//      suite's clock is set again after each. The AHB /2 transient of the
//      switches is not seen: the decision is proven at compile time
//      (test/family_stm32g4/clock.cpp)
//   i  THE FETCH: a fixed loop of 64 single-cycle 32-bit instructions from
//      flash at 170 MHz with the instruction cache and the prefetch off and
//      on, and a loop of 64 loads from a flash table with the data cache off
//      and on, in cycles per pass beside what the flash's line and wait
//      states predict
//   s  THE CONSOLE TRANSPORT'S COST: 256 bytes written through the task,
//      the interrupt body's entries and cycles counted in the vector
//   m  THE PLATFORM'S OWN COSTS: a critical section's open and close, one
//      kernel tick's handler, an idle() a pending line returns at once,
//      each judged against the instruction counts of the release image
//   g  the panic breadcrumb WITHOUT a reset: written, taken once, gone
//   t  the runtime's six testable functions (rt/rt.cpp; abort is the
//      seventh) over every alignment, length and overlap: rt/selftest.hpp's
//      cases, against the symbols this image links
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>
#include <string.h>

#include <optional>
#include <type_traits>

#include "board.hpp"
#include "kernel/panic.hpp"
#include "kernel/time.hpp"
#include "rt/selftest.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/delay.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/dwt.hpp"
#include "stm32g4/flash.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/platform.hpp"
#include "stm32g4/pwr.hpp"
#include "stm32g4/ticker.hpp"
#include "stm32g4/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

using P = Stm32g4Platform<>;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

std::optional<PanicRecord> boot_record;

/// The ruler of the suite's time-outs: the DWT's cycle counter, started in
/// main(). It counts while interrupts are masked (stm32g4/dwt.hpp).
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// Let the console's own transmitter fall silent: its interrupt would
/// otherwise wake every idle() below, and letter f must not switch the
/// clock under a byte on the wire.
void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

// The vector's counters, for letter s: entries and the cycles spent in
// the interrupt body, stamped around it.
volatile uint32_t uart_isr_entries = 0;
volatile uint32_t uart_isr_cycles = 0;
volatile uint32_t tick_cycles_last = 0;

// =============================================================================
// a - the boot story
// =============================================================================
void ta_boot() {
    const DeviceIdcode id = DeviceIdcode::read();
    const DeviceUid uid = DeviceUid::read();
    const uint8_t pkg = package_register();
    const uint32_t optr = option_register();
    print(serial, "  DEV_ID ", hex(id.dev_id), " REV_ID ", hex(id.rev_id), " flash ", flash_size_kbytes(),
          " KB package ", pkg, " OPTR ", hex(optr), " uid ", hex(uid.word[0]), "-", hex(uid.word[1]), "-",
          hex(uid.word[2]), crlf);
    print(serial, "  DBANK ", (optr & FLASH_OPTR_DBANK) != 0u ? 1 : 0, " SRAM_PE ",
          (optr & FLASH_OPTR_SRAM_PE) != 0u ? 1 : 0, " CCMSRAM_RST ", (optr & FLASH_OPTR_CCMSRAM_RST) != 0u ? 1 : 0,
          " nSWBOOT0 ", (optr & FLASH_OPTR_nSWBOOT0) != 0u ? 1 : 0, " nBOOT0 ", (optr & FLASH_OPTR_nBOOT0) != 0u ? 1 : 0,
          crlf);
    bench.verdict("DEV_ID 0x469: a category 3 STM32G4", id.dev_id == expected_dev_id);
    bench.verdict("the flash size register says the part number's, 512 KB (the E size)",
                  flash_size_kbytes() == part_flash_kbytes);
    bench.verdict("the package register names the package the build is for", pkg == package_code(package));
    bench.verdict("the unique id is not blank", (uid.word[0] | uid.word[1] | uid.word[2]) != 0u);
    bench.verdict("no breadcrumb is pending on a clean start", !boot_record);
}

// =============================================================================
// b - the critical section and the idle hook
// =============================================================================
void tb_critical() {
    bench.verdict("interrupts are enabled when a letter runs", P::interrupts_enabled());

    bool inside = true, nested = true, after_inner = false, after_outer = false;
    {
        P::CriticalSection cs;
        inside = P::interrupts_enabled();
        {
            P::CriticalSection inner;
            nested = P::interrupts_enabled();
        }
        after_inner = P::interrupts_enabled();
    }
    after_outer = P::interrupts_enabled();
    bench.verdict("a critical section masks", !inside);
    bench.verdict("a nested one is still masked", !nested);
    bench.verdict("leaving the INNER scope does not unmask (PRIMASK is saved and restored, not cleared)",
                  !after_inner);
    bench.verdict("leaving the outer scope unmasks", after_outer);

    // A masked window loses ticks: SysTick's interrupt is a pending bit,
    // so five periods under the mask deliver one tick when it lifts.
    const uint32_t period = SysTick->LOAD + 1u;
    const uint32_t t0 = Ticker::ticks();
    uint32_t cycles = 0;
    {
        // Five periods (5 ms) counted from VAL under the mask; the wait
        // helper bounds it on the cycle counter, which runs masked:
        // 10 ms, twice the span.
        P::CriticalSection cs;
        uint32_t last = SysTick->VAL;
        (void)brio::wait_until<Ruler>(
            [&] {
                const uint32_t now = SysTick->VAL;
                cycles += (last >= now) ? (last - now) : (last + period - now);
                last = now;
                return cycles >= 5u * period;
            },
            10'000);
    }
    // The pending interrupt is taken after the mask lifts: an ISB before
    // reading what the handler delivered.
    __ISB();
    const uint32_t through_mask = Ticker::ticks() - t0;
    print(serial, "  five SysTick periods under the mask advanced the tick by ", through_mask, " ms", crlf);
    // Bound: one tick from the pended interrupt, and one more when the
    // window began just before a wrap whose interrupt was then taken:
    // 1 + 1 = 2 at most, 1 at least.
    bench.verdict("a masked window LOSES ticks (one delivered, the rest coalesce)",
                  through_mask >= 1u && through_mask <= 2u);

    console_drain();
    const uint32_t t1 = Ticker::ticks();
    uint32_t calls = 0;
    const bool ticked = brio::wait_until<Ruler>(
        [&] {
            if (Ticker::ticks() != t1) {
                return true;
            }
            P::idle();
            ++calls;
            return false;
        },
        5'000);
    print(serial, "  with the console silent, ", calls, " idle() call(s) reached the next tick", crlf);
    // Bound: with the console drained, what wakes idle() within one tick
    // is the tick and, at most, a byte arriving on RX: 115200 / 10 / 1000
    // = 11.52 bytes a millisecond, so 1 + 12 = 13 calls at most.
    bench.verdict("idle() sleeps and the tick is what brings it back (1..13 calls in a tick)",
                  ticked && calls >= 1u && calls <= 13u);
    bench.verdict("and it comes back with interrupts enabled", P::interrupts_enabled());
}

// =============================================================================
// c - the SysTick timebase and the cycle counter
// =============================================================================
void tc_ticker() {
    const uint32_t reload = SysTick->LOAD;
    print(serial, "  SysTick CTRL=", hex(SysTick->CTRL), " LOAD=", reload, " (",
          SysClock::hz / Ticker::ticks_per_second - 1u, " expected)", crlf);
    bench.verdict("the reload is Clock::hz / tps - 1", reload == SysClock::hz / Ticker::ticks_per_second - 1u);
    bench.verdict("the counter runs on the processor clock with its interrupt armed",
                  (SysTick->CTRL & (SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk)) ==
                      (SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk));

    const uint32_t ticks = Ticker::ticks();
    const uint32_t ms = Ticker::millis();
    const uint32_t secs = Ticker::secs();
    TimeStamp stamp{};
    Ticker::now(stamp);
    print(serial, "  ticks=", ticks, " millis=", ms, " secs=", secs, " now=", stamp, crlf);
    // Bound: the reads follow one another, and a tick may land between
    // ticks() and millis() and once more before secs(): 1 + 1 = 2.
    bench.verdict("millis() is ticks() at 1000 Hz (no correction, no drift)", ms >= ticks && ms - ticks <= 2u);
    bench.verdict("secs() is the whole-second part of the same counter",
                  secs == ticks / 1000u || secs == (ticks + 2u) / 1000u);
    bench.verdict("now() agrees with both counters", stamp.seconds == secs || stamp.seconds == secs + 1u);

    // The VAL-delta accumulation delay.hpp is built on, against the
    // interrupt count over 200 wraps.
    const uint32_t target = 200;
    const uint32_t period = reload + 1u;
    uint32_t t1 = Ticker::ticks();
    if (!brio::wait_until<Ruler>([&] { return Ticker::ticks() != t1; }, 5'000)) {
        bench.verdict("the tick advanced within 5 ms", false);
        return;
    }
    t1 = Ticker::ticks();
    uint32_t last = SysTick->VAL;
    uint32_t accumulated = 0;
    // 200 ticks are 200 ms; the helper's budget is 300 ms.
    (void)brio::wait_until<Ruler>(
        [&] {
            const uint32_t now = SysTick->VAL;
            accumulated += (last >= now) ? (last - now) : (last + period - now);
            last = now;
            return Ticker::ticks() - t1 >= target;
        },
        300'000);
    const uint32_t expected = target * period;
    const uint32_t cerr = accumulated > expected ? accumulated - expected : expected - accumulated;
    print(serial, "  200 ticks = ", accumulated, " cycles by VAL deltas, ", expected, " expected, error ", cerr,
          " cycles", crlf);
    // Bound: the two ends are each one read of VAL, apart from the tick
    // they key on by the polling loop's turn and the handler's run - well
    // under one period.
    bench.verdict("the VAL-delta accumulation tracks the interrupt count over 200 wraps to under a period's "
                  "worth of error",
                  cerr < period);

    // The cycle counter against the same span: SysTick and CYCCNT both
    // count HCLK, so 200 periods are 200 x (LOAD + 1) cycles.
    const uint32_t s0 = Ticker::ticks();
    if (!brio::wait_until<Ruler>([&] { return Ticker::ticks() != s0; }, 5'000)) {
        bench.verdict("the tick advanced within 5 ms", false);
        return;
    }
    const uint32_t c0 = CycleCounter::now();
    const uint32_t s1 = Ticker::ticks();
    (void)brio::wait_until<Ruler>([&] { return Ticker::ticks() - s1 >= target; }, 300'000);
    const uint32_t c1 = CycleCounter::now();
    const uint32_t dwt = c1 - c0;
    const uint32_t derr = dwt > expected ? dwt - expected : expected - dwt;
    print(serial, "  200 ticks = ", dwt, " cycles by the DWT, error ", derr, crlf);
    // Bound: each end is seen by the wait helper's polling turn (a load,
    // a compare and the ruler's read: under 40 cycles) at
    // a phase after the tick's handler returns that differs by at most one
    // turn and the handler's own run (letter m: under 64 cycles):
    // 2 x (40 + 64) = 208 < 256.
    bench.verdict("the DWT's cycle counter counts HCLK: 200 ticks to within 256 cycles", derr < 256u);
}

// =============================================================================
// d - delay_us on the SysTick counter
// =============================================================================
void td_delay() {
    const uint32_t period = SysTick->LOAD + 1u;
    const uint32_t cycles_per_us = delay_rate(SysClock::hz).cycles_per_us;

    static const uint32_t spans[] = {5, 30, 100, 500, 900};
    bool all_at_least = true;
    for (uint8_t i = 0; i < sizeof(spans) / sizeof(spans[0]); ++i) {
        const uint32_t v0 = SysTick->VAL;
        const bool ok = delay_us(clock, spans[i]);
        const uint32_t v1 = SysTick->VAL;
        const uint32_t took = (v0 >= v1) ? (v0 - v1) : (v0 + period - v1);
        print(serial, "  delay_us(", spans[i], ") -> ", took / cycles_per_us, " us (", took, " cycles)", crlf);
        if (!ok || took < spans[i] * cycles_per_us) {
            all_at_least = false;
        }
    }
    bench.verdict("delay_us serves 5..900 us AT LEAST on its own counter", all_at_least);

    const uint32_t t0 = Ticker::ticks();
    for (uint16_t k = 0; k < 1000; ++k) {
        (void)delay_us(clock, 100u);
    }
    const uint32_t bulk_ms = Ticker::ticks() - t0;
    print(serial, "  1000 x delay_us(100) = ", bulk_ms, " ms of kernel tick (100 due)", crlf);
    // Bound: 100 ms of waits, never less; the tick's phase at either end
    // is worth one tick, and the per-call overhead (the call and the rate
    // fold, a few tens of cycles against 17000) is under 1 %: 1000 x 100 us
    // = 100 ms, so 100 - 1 = 99 at least and 100 + 1 + 1 = 102 at most.
    bench.verdict("a thousand 100 us waits are 100 ms of kernel time (99..102: one tick of phase at each end, "
                  "the call's overhead under 1 %)",
                  bulk_ms >= 99u && bulk_ms <= 102u);

    bool refused = true;
    for (uint8_t k = 0; k < 4; ++k) {
        refused = refused && !delay_us(clock, 1000u);
    }
    bench.verdict("a wait of one SysTick period or more is REFUSED (TimeEvent territory)", refused);
    bench.verdict("a wait of 65536 us is refused too", !delay_us(clock, 65536u));
}

// =============================================================================
// e - the clock tree as the registers hold it
// =============================================================================
void te_clock() {
    const uint32_t pllcfgr = RCC->PLLCFGR;
    const uint32_t m = ((pllcfgr & RCC_PLLCFGR_PLLM) >> RCC_PLLCFGR_PLLM_Pos) + 1u;
    const uint32_t n = (pllcfgr & RCC_PLLCFGR_PLLN) >> RCC_PLLCFGR_PLLN_Pos;
    const uint32_t r = (((pllcfgr & RCC_PLLCFGR_PLLR) >> RCC_PLLCFGR_PLLR_Pos) + 1u) * 2u;
    const uint32_t src = pllcfgr & RCC_PLLCFGR_PLLSRC;
    const FlashFetch f = FlashAccel::fetch();
    print(serial, "  SWS=", static_cast<uint8_t>(Rcc::sysclk_status()), " PLL M", m, " N", n, " R", r, " src",
          src >> RCC_PLLCFGR_PLLSRC_Pos, " REN ", (pllcfgr & RCC_PLLCFGR_PLLREN) != 0u ? 1 : 0, " HSE ",
          Rcc::hse_ready() ? ((RCC->CR & RCC_CR_HSEBYP) != 0u ? "bypass" : "crystal") : "OFF", " VOS ",
          (PWR->CR1 & PWR_CR1_VOS) >> PWR_CR1_VOS_Pos, " R1MODE ", (PWR->CR5 & PWR_CR5_R1MODE) != 0u ? 1 : 0, " WS ",
          FlashWaitStates::get(), " PRFTEN ", f.prefetch ? 1 : 0, " ICEN ", f.icache ? 1 : 0, " DCEN ",
          f.dcache ? 1 : 0, " CFGR ", hex(RCC->CFGR), crlf);
    bench.verdict("SYSCLK is the PLL (SWS reads 11)", Rcc::sysclk_status() == SysclkSource::pll);
    bench.verdict("the PLL is locked", Rcc::pll_ready());
    bench.verdict("the PLL holds the ratio the task searched (M 2, N 85, R 2), R enabled",
                  m == SysClock::pll.m && n == SysClock::pll.n && r == SysClock::pll.r &&
                      (pllcfgr & RCC_PLLCFGR_PLLREN) != 0u);
    bench.verdict("the PLL's source is the HSE", src == (3u << RCC_PLLCFGR_PLLSRC_Pos));
    bench.verdict("the HSE runs as a crystal (the board file's)",
                  Rcc::hse_ready() && (RCC->CR & RCC_CR_HSEBYP) == 0u);
    bench.verdict("range 1 boost: VOS 01, R1MODE 0", Pwr::regime() == PowerRegime::range1_boost);
    bench.verdict("the flash latency is the task's: 4 wait states", FlashWaitStates::get() == SysClock::wait_states);
    bench.verdict("the prefetch and both caches are on (init()'s defaults)", f.prefetch && f.icache && f.dcache);
    bench.verdict("HPRE, PPRE1 and PPRE2 divide by 1",
                  (RCC->CFGR & (RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2)) == 0u);
}

// =============================================================================
// f - the rate of every rung against the LSE
// =============================================================================
/// The count: 8192 LSE periods, 250 ms by the crystal, 42.5 million cycles
/// at 170 MHz - inside the 32-bit sum the ruler keeps.
constexpr uint32_t lse_periods = 8192u;

/// One rung's rate, measured: the rate applied, the count taken, the
/// suite's clock set again (the console and the tick are its), the
/// kernel's lost time put back. Returns the measured HCLK in Hz, 0 when
/// the root did not come up or the LSE did not tick.
template <typename Rate, typename Before = void, typename After = void>
uint32_t measure_rate(bool& init_ok) {
    console_drain();
    init_ok = true;
    if constexpr (!std::is_void_v<Before>) {
        init_ok = Before::apply();
    }
    init_ok = init_ok && Rate::apply();
    uint32_t cycles = 0;
    if (init_ok) {
        cycles = LseRuler::cycles_over<lse_periods>();
    }
    bool back = true;
    if constexpr (!std::is_void_v<After>) {
        back = After::apply();
    }
    back = SysClock::apply() && back;
    // The count masked interrupts for 250 ms; the switches took less than
    // one tick each. The kernel's time is put back by the span the LSE
    // measured.
    Ticker::advance(lse_periods * 1000u / board::lse_hz);
    if (!back) {
        init_ok = false;
    }
    return static_cast<uint32_t>(static_cast<uint64_t>(cycles) * board::lse_hz / lse_periods);
}

/// The bounds, in parts per million, of each kind of root against the
/// LSE, derived for the bench's conditions: the die and the crystals
/// between 15 and 35 degrees C, VDD 3.3 V from the board's regulator. The
/// measured ratio's error is the root's error less the LSE's.
///  - THE LSE (NDK NX3215SA, the schematic's part, no variant suffix;
///    NDK's catalog page 2003D_NX3215SA_e): +-20 ppm at 25 +- 3 degrees,
///    a turnover at 25 +- 5 degrees and at most -0.04 ppm per degree
///    squared, so from 15 to 35 degrees at most -0.04 x (35 - 20)^2 = -9
///    ppm more; the load the board gives it (C3 = C4 = 12 pF: 6 pF in
///    series, plus the pads' and traces' stray capacitance, not on the
///    schematic) against the variant's CL (6, 9 or 12.5 pF) pulls it by an
///    amount the catalog does not let us compute (no motional
///    capacitance): ASSUMED within 21 ppm. The LSE: -20 - 9 - 21 = -50
///    ppm .. +20 + 21 = +41 ppm.
///  - THE HSE (the schematic's XTAL3225, 8 MHz, +-10 ppm, CL 10 pF, on
///    C5 = C6 = 10 pF): 10 ppm, its stability over 15..35 degrees not
///    given, taken inside the same assumed 21 ppm.
///  - THE COUNT's two ends: each a hardware capture whose input
///    resynchronisation is worth one timer clock, two counts against the
///    2 million of the slowest rate measured here (8 MHz over 250 ms): 1
///    ppm.
///    So a crystal root reads within 10 + 50 + 1 = 61 ppm (the lower side,
///    10 + 41 + 1 = 52, is inside it): 61, of which 21 are the assumed
///    pulling and HSE stability.
///  - THE HSI16: DS12288 table 43 guarantees 15.88..16.08 MHz at 3.0 V and
///    30 degrees (-0.75 % .. +0.5 %); its drift over 1.62..3.6 V is
///    -0.1 % .. +0.05 %; figure 23's characterised envelope widens from
///    30 degrees to 15 degrees (the bench's coolest) by 0.045 MHz below
///    (-0.28 %) and 0.034 MHz above (+0.21 %). So -0.75 - 0.1 - 0.28 =
///    -1.13 % and +0.5 + 0.05 + 0.21 = +0.76 %, and the LSE's -50 .. +41
///    ppm moves the reading the other way: -11300 - 41 = -11341 ppm ..
///    +7600 + 50 = +7650 ppm. A PLL ratio off by one step of N (at least
///    1 / 127 = 0.79 %, 7874 ppm) is outside it above; the trim's coarse
///    step (4 %) either way.
constexpr uint32_t crystal_ppm = 61u;
constexpr uint32_t hsi_below_ppm = 11'341u;
constexpr uint32_t hsi_above_ppm = 7'650u;

template <typename Rate, typename Before = void, typename After = void>
void rate_line(const char* name, uint32_t below_ppm, uint32_t above_ppm) {
    bool ok = false;
    const uint32_t hz = measure_rate<Rate, Before, After>(ok);
    const uint32_t want = Rate::hz;
    const bool fast = hz >= want;
    const uint32_t err = fast ? hz - want : want - hz;
    const uint32_t ppm = static_cast<uint32_t>(static_cast<uint64_t>(err) * 1'000'000u / want);
    print(serial, "  ", name, ": apply ", ok ? "true" : "FALSE", ", ", hz, " Hz against ", want, ", ",
          fast ? "+" : "-", ppm, " ppm (bounds -", below_ppm, " .. +", above_ppm, ")", crlf);
    bench.verdict(name, ok && hz != 0u && ppm <= (fast ? above_ppm : below_ppm));
}

void tf_rates() {
    if (!brio::wait_until<Ruler>([] { return Rcc::lse_ready(); }, 3'000'000)) {
        bench.verdict("the LSE crystal is ready within 3 s of boot (tSU(LSE) is 2 s typical, DS12288 table 42)",
                      false);
        return;
    }
    constexpr uint32_t hse = board::hse_hz;
    using Pll170 = SysClock;
    using Pll150 = Clock<ClockSource::pll_hse, 150'000'000, PowerRegime::range1, hse>;
    using Pll96 = Clock<ClockSource::pll_hse, 96'000'000, PowerRegime::range1, hse>;
    using Pll72 = Clock<ClockSource::pll_hse, 72'000'000, PowerRegime::range1, hse>;
    using Pll26 = Clock<ClockSource::pll_hse, 26'000'000, PowerRegime::range2, hse>;
    using Hse1 = Clock<ClockSource::hse, hse, PowerRegime::range1, hse>;
    using Hse2 = Clock<ClockSource::hse, hse, PowerRegime::range2, hse>;
    using Hsi1 = Clock<ClockSource::hsi, 16'000'000, PowerRegime::range1>;
    using Hsi2 = Clock<ClockSource::hsi, 16'000'000, PowerRegime::range2>;
    using PllHsi = Clock<ClockSource::pll_hsi, 160'000'000>;
    using Pll64Boost = Clock<ClockSource::pll_hse, 64'000'000, PowerRegime::range1_boost, hse>;
    static_assert(Pll26::pll.m == 1u && Pll26::pll.n == 13u && Pll26::pll.r == 4u,
                  "the range 2 PLL: a 104 MHz VCO, inside range 2's 96..128 (DS12288 table 46)");
    static_assert(Pll170::wait_states == 4u && Pll150::wait_states == 4u && Pll96::wait_states == 3u &&
                  Pll72::wait_states == 2u && Pll26::wait_states == 2u && Hsi2::wait_states == 1u &&
                  Hse1::wait_states == 0u && Hse2::wait_states == 0u && Pll64Boost::wait_states == 1u);
    constexpr uint32_t x = crystal_ppm;
    rate_line<Pll170>("the PLL from the crystal, 170 MHz (range 1 boost, 4 WS), the suite's own", x, x);
    rate_line<Pll150>("the PLL from the crystal, 150 MHz (range 1 normal, 4 WS)", x, x);
    rate_line<Pll96>("the PLL from the crystal, 96 MHz (range 1 normal, 3 WS)", x, x);
    rate_line<Pll72>("the PLL from the crystal, 72 MHz (range 1 normal, 2 WS)", x, x);
    rate_line<Pll26>("the PLL from the crystal, 26 MHz (range 2, 2 WS, VCO 104 MHz)", x, x);
    rate_line<Hse1>("the 8 MHz crystal undivided (range 1 normal, 0 WS)", x, x);
    rate_line<Hse2>("the 8 MHz crystal undivided (range 2, 0 WS)", x, x);
    rate_line<Hsi1>("the HSI16 (range 1 normal, 0 WS)", hsi_below_ppm, hsi_above_ppm);
    rate_line<Hsi2>("the HSI16 (range 2, 1 WS)", hsi_below_ppm, hsi_above_ppm);
    rate_line<PllHsi>("the PLL from the HSI16, 160 MHz (range 1 boost, 4 WS)", hsi_below_ppm, hsi_above_ppm);
    // A boost rate at or below 80 MHz, entered from range 1 normal (the
    // HSI16 in it) and left to it: the step into boost then takes 6.1.5's
    // sequence on its own condition, not 7.2.7's (ahb_transition(), proven
    // at compile time by the family fixture; the transient is not seen
    // here). What this rung judges: the rate, and the registers where
    // apply() left them, read below.
    rate_line<Pll64Boost, Hsi1, Hsi1>("the PLL from the crystal, 64 MHz in range 1 boost (1 WS), entered from "
                                      "range 1 normal and left to it",
                                      x, x);
    {
        console_drain();
        const bool in = Hsi1::apply() && Pll64Boost::apply();
        const bool boost_in = Pwr::regime() == PowerRegime::range1_boost && FlashWaitStates::get() == 1u &&
                              (RCC->CFGR & RCC_CFGR_HPRE) == 0u && Rcc::sysclk_status() == SysclkSource::pll;
        const bool out = Hsi1::apply();
        const bool normal_out = Pwr::regime() == PowerRegime::range1 && FlashWaitStates::get() == 0u &&
                                (RCC->CFGR & RCC_CFGR_HPRE) == 0u && Rcc::sysclk_status() == SysclkSource::hsi;
        const bool back = SysClock::apply();
        bench.verdict("64 MHz in boost: R1MODE clear, 1 WS, HCLK undivided, SYSCLK the PLL; then range 1 normal, "
                      "0 WS, the HSI16",
                      in && boost_in && out && normal_out && back);
    }
    const FlashFetch f = FlashAccel::fetch();
    bench.verdict("and the suite's clock is back: SYSCLK the PLL, range 1 boost, 4 WS, HCLK undivided, the fetch "
                  "aids as init() left them",
                  Rcc::sysclk_status() == SysclkSource::pll && Pwr::regime() == PowerRegime::range1_boost &&
                      FlashWaitStates::get() == SysClock::wait_states && (RCC->CFGR & RCC_CFGR_HPRE) == 0u &&
                      f.prefetch && f.icache && f.dcache);
}

// =============================================================================
// i - the fetch: prefetch, instruction cache, data cache
// =============================================================================
/// The loop: `passes` turns of 64 `add.w` (single-cycle 32-bit data
/// processing), 256 bytes plus the loop's own two instructions. In its own
/// aligned function in flash, never inlined, so what is timed is a fetch
/// from the flash.
[[gnu::noinline, gnu::aligned(32)]] uint32_t fixed_loop(uint32_t passes) {
    uint32_t acc = 0;
    asm volatile(
        "1:\n\t"
        ".rept 64\n\t"
        "add.w %0, %0, #1\n\t"
        ".endr\n\t"
        "subs %1, %1, #1\n\t"
        "bne 1b\n\t"
        : "+r"(acc), "+r"(passes)
        :
        : "cc");
    return acc;
}

/// The data loop: 64 word loads from a 256-byte table in flash, read over
/// the D-bus, each into the same register (no dependency between loads).
alignas(32) const uint32_t flash_table[64] = {
    1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22,
    23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44,
    45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64,
};

[[gnu::noinline, gnu::aligned(32)]] uint32_t data_loop(uint32_t passes) {
    uint32_t v = 0;
    const uint32_t* t = flash_table;
    asm volatile(
        "1:\n\t"
        ".irp k,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,"
        "35,36,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63\n\t"
        "ldr.w %0, [%2, #(\\k * 4)]\n\t"
        ".endr\n\t"
        "subs %1, %1, #1\n\t"
        "bne 1b\n\t"
        : "=&r"(v), "+r"(passes)
        : "r"(t)
        : "cc", "memory");
    return v;
}

/// Cycles per pass of `loop`, timed by the DWT over 1000 passes,
/// interrupts masked so that no handler shares the cache or the fetch.
template <uint32_t (*loop)(uint32_t)>
uint32_t cycles_per_pass() {
    constexpr uint32_t passes = 1000u;
    (void)loop(4);   // warm whatever state is to be warmed
    P::CriticalSection cs;
    const uint32_t t0 = CycleCounter::now();
    (void)loop(passes);
    const uint32_t t1 = CycleCounter::now();
    return (t1 - t0) / passes;
}

void ti_fetch() {
    const bool dual = (option_register() & FLASH_OPTR_DBANK) != 0u;
    const uint32_t line_bytes = dual ? 8u : 16u;
    const uint32_t read_cycles = FlashWaitStates::get() + 1u;
    const uint32_t lines = 256u / line_bytes;
    print(serial, "  at ", SysClock::hz / 1'000'000u, " MHz with ", FlashWaitStates::get(), " wait states, ",
          dual ? "dual" : "single", " bank: a ", line_bytes * 8u, "-bit line every ", read_cycles, " cycles", crlf);
    console_drain();
    FlashAccel::fetch({.prefetch = false, .icache = false, .dcache = true});
    const uint32_t off_nopf = cycles_per_pass<fixed_loop>();
    FlashAccel::fetch({.prefetch = true, .icache = false, .dcache = true});
    const uint32_t off_pf = cycles_per_pass<fixed_loop>();
    FlashAccel::fetch({.prefetch = false, .icache = true, .dcache = true});
    const uint32_t on_nopf = cycles_per_pass<fixed_loop>();
    FlashAccel::fetch({.prefetch = true, .icache = true, .dcache = true});
    const uint32_t on_pf = cycles_per_pass<fixed_loop>();
    FlashAccel::fetch({.prefetch = true, .icache = true, .dcache = false});
    const uint32_t d_off = cycles_per_pass<data_loop>();
    FlashAccel::fetch({.prefetch = true, .icache = true, .dcache = true});
    const uint32_t d_on = cycles_per_pass<data_loop>();
    FlashAccel::fetch(FlashFetch{});
    print(serial, "  64 add.w a pass: I-cache off ", off_nopf, " cycles (prefetch off) ", off_pf,
          " (on); I-cache on ", on_nopf, " (prefetch off) ", on_pf, " (on)", crlf);
    print(serial, "  64 flash loads a pass: D-cache off ", d_off, " cycles, on ", d_on, crlf);
    // Bounds, derived. With the I-cache on the 256 bytes stay resident
    // after the first pass (RM0440 3.3.4: 32 lines of 64 bits, 2 Kbytes, the
    // loop a quarter of it): every fetch a hit, so a pass is the 64
    // single-cycle adds, the one-cycle subs and the taken bne.w, 1 + P
    // cycles with P the pipeline refill of 1 to 3 (the Cortex-M4 r0p1 TRM, Arm
    // 100166, 3.3.1): 64 + 1 + (1 + 3) = 69 at most.
    bench.verdict("I-cache on: a pass is the 64 adds plus the loop (<= 69 cycles)", on_pf <= 69u && on_nopf <= 69u);
    // With it off, no faster than the flash delivers: 256 bytes are
    // `lines` reads of (wait states + 1) cycles each (3.3.3), however the
    // prefetch overlaps them.
    bench.verdict("I-cache off: no faster than the flash's reads (>= lines x (WS + 1) cycles)",
                  off_pf >= lines * read_cycles && off_nopf >= lines * read_cycles);
    bench.verdict("the prefetch does not slow the uncached loop", off_pf <= off_nopf);
    // The data loop with the D-cache on: a hit is a zero-wait load, and a
    // load is 2 cycles, pipelined loads 1 each (the Cortex-M4 TRM, Arm 100166, 3.3.1): at most
    // 2 x 64 + 4 = 132 a pass. Off, each line is a flash read again, so
    // the D-cache must not be slower.
    bench.verdict("D-cache on: 64 loads a pass in at most 132 cycles", d_on <= 132u);
    bench.verdict("the D-cache does not slow the loads", d_on <= d_off);
    const FlashFetch back = FlashAccel::fetch();
    bench.verdict("and the fetch aids are back on", back.prefetch && back.icache && back.dcache);
}

// =============================================================================
// s - the console transport's cost
// =============================================================================
void ts_console() {
    constexpr uint32_t n = 256u;
    static uint8_t block[n];
    for (uint32_t i = 0; i < n; ++i) {
        block[i] = static_cast<uint8_t>('0' + (i % 64u));
    }
    console_drain();
    uart_isr_entries = 0;
    uart_isr_cycles = 0;
    const uint32_t t0 = CycleCounter::now();
    uint32_t sent = 0;
    while (sent < n) {
        sent += Serial::write_bulk(std::span<const uint8_t>(block + sent, n - sent));
    }
    const bool drained = brio::console_drain<Ruler, Serial>();
    const uint32_t t1 = CycleCounter::now();
    const uint32_t entries = uart_isr_entries;
    const uint32_t isr = uart_isr_cycles;
    print(serial, crlf, "  ", n, " bytes: ", entries, " interrupts, ", isr, " cycles in the interrupt body (",
          isr / n, " a byte, ", entries != 0u ? isr / entries : 0u, " an entry), ",
          (t1 - t0) / (SysClock::hz / 1'000'000u), " us on the wire", crlf);
    // The wire, derived from the divisor really in BRR: 10 bits a byte at
    // BRR cycles a bit (OVER8 = 0, the kernel clock PCLK1 = HCLK, no
    // prescaler), so 256 frames are 256 x 10 x BRR cycles; the DWT counts
    // the same HCLK the divisor divides, so no clock error enters. The span
    // runs from the first write to the drain's answer: no shorter than the
    // frames less one bit, no longer than one frame more, a frame being
    // 10 x BRR cycles: frames - 1 x BRR .. frames + 10 x BRR.
    const uint32_t baud = Serial::actual_baud(SysClock::pclk1_hz);
    const uint32_t bit_cycles = Serial::Resource::brr();
    const uint32_t frames_cycles = n * 10u * bit_cycles;
    const uint32_t span = t1 - t0;
    print(serial, "  actual baud ", baud, ": the frames are ", frames_cycles, " cycles, the span ", span, crlf);
    bench.verdict("the block drained", drained);
    // A frame is 10 x BRR cycles (at 115200 from 170 MHz, 10 x 1476 = 14760):
    // the span within frames - 1 x BRR .. frames + 10 x BRR.
    bench.verdict("the span is the frames' time at the actual baud (within -1 bit .. +1 frame)",
                  span + bit_cycles >= frames_cycles && span <= frames_cycles + 10u * bit_cycles);
    // The 8-deep transmit FIFO refilled at its threshold (the transport's
    // default, st_usart/usart.hpp): every entry while the block streams
    // finds eight places free, so n / 8 entries refill; one more where the
    // threshold's interrupt is armed with the FIFO already empty, and one
    // at the end that finds the ring empty and disarms it: n / 8 + 2.
    bench.verdict("the FIFO batches: at most one interrupt per eight bytes, and two (n / 8 + 2)",
                  entries <= n / 8u + 2u);
}

// =============================================================================
// m - the platform's own costs
// =============================================================================
void tm_costs() {
    uint32_t empty = 0xFFFFFFFFu, guarded = 0xFFFFFFFFu;
    for (uint8_t k = 0; k < 16; ++k) {
        const uint32_t a0 = CycleCounter::now();
        const uint32_t a1 = CycleCounter::now();
        const uint32_t b0 = CycleCounter::now();
        {
            P::CriticalSection cs;
        }
        const uint32_t b1 = CycleCounter::now();
        if (a1 - a0 < empty) {
            empty = a1 - a0;
        }
        if (b1 - b0 < guarded) {
            guarded = b1 - b0;
        }
    }
    const uint32_t t = Ticker::ticks();
    (void)brio::wait_until<Ruler>([&] { return Ticker::ticks() != t; }, 5'000);
    const uint32_t tick = tick_cycles_last;
    // idle() with SysTick pended under the mask: the least of eight, so
    // that the caches hold the path. Each pends one tick more (8 ms).
    uint32_t idle_cost = 0xFFFFFFFFu;
    for (uint8_t k = 0; k < 8; ++k) {
        __disable_irq();
        SCB->ICSR = SCB_ICSR_PENDSTSET_Msk;
        const uint32_t i0 = CycleCounter::now();
        P::idle();
        const uint32_t i1 = CycleCounter::now();
        if (i1 - i0 < idle_cost) {
            idle_cost = i1 - i0;
        }
    }
    print(serial, "  critical section open+close ", guarded - empty, " cycles; tick handler body ", tick,
          " cycles; idle() with SysTick pending ", idle_cost,
          " cycles (the call, DSB, a WFI that does not sleep, ISB, CPSIE, and the pended SysTick taken at the "
          "CPSIE: its entry, its whole handler and its return)",
          crlf);
    // Bounds, each from the Cortex-M4 r0p1 TRM (Arm 100166, 3.3.1 table
    // 3-1, P a pipeline refill of 1 to 3) and the release disassembly:
    //  - the guard is mrs, cpsid and msr, 1 or 2 cycles each: 3 x 2 = 6,
    //    and 8 with the stamps' spacing not quite removed;
    //  - the tick's body, BasicTicker::tick() (cortexm/ticker.hpp: one
    //    32-bit increment, a 16-bit fraction counted to 1000 and the
    //    second carried), is 16 instructions between the stamps: four
    //    loads at 2 cycles and 2 more for the two literal loads' contention
    //    with the fetch (8 + 2), six data-processing and two IT at 1 (8),
    //    four stores at 1 (4) - 22 - and the closing stamp's load, 2: 24
    //    from the caches; with both of its I-cache lines and its literals'
    //    D-cache line missed, each a 256-bit fill of four 64-bit flash
    //    reads at 4 wait states (4 x 5 = 20, RM0440 3.3.3): 24 + 3 x 20
    //    = 84 at most;
    //  - idle() with SysTick pending and masked, called (it is outlined in
    //    this image): bl 1 + P (4), dsb 1 + B (one store to the SCB
    //    drained, 1: 2), wfi 1 + W with W = 0 (PM0214 2.5.1 and 2.5.2: the
    //    wake-up condition already true, no sleep), isb 1 + P (4), cpsie
    //    2; the pended SysTick is taken there: entry 12 (the TRM's 3.9.2,
    //    zero wait states; lazy stacking leaves the FP registers unpushed),
    //    the vector read from flash at 4 wait states 5, SysTick_Handler's
    //    22 instructions - ten loads at 2 and the five literal loads' 1
    //    more (25), seven data-processing, five stores and two IT at 1
    //    (14): 39 - its return 27 (3.9.2's figure with a floating-point
    //    frame, the larger), idle()'s bx lr 1 + P (4) and the closing stamp
    //    2. From the caches: 4 + 2 + 1 + 4 + 2 + 12 + 5 + 39 + 27 + 4 + 2 =
    //    102 at most.
    bench.verdict("a critical section is a few instructions (<= 8 cycles: mrs, cpsid, msr)", guarded - empty <= 8u);
    // The tick's body: 24 + 3 x 20 = 84 cycles at most (above).
    bench.verdict("the tick's body is BasicTicker::tick()'s 16 instructions (<= 84 cycles)", tick != 0u && tick <= 84u);
    // idle() and the tick it lets in: 4 + 2 + 1 + 4 + 2 + 12 + 5 + 39 + 27 + 4 + 2 = 102 cycles at most.
    bench.verdict("idle() with SysTick pending: no sleep, the tick taken at its CPSIE (<= 102 cycles)",
                  idle_cost != 0u && idle_cost <= 102u);
}

// =============================================================================
// g - the panic breadcrumb, no reset
// =============================================================================
void tg_breadcrumb() {
    print(serial, "  panic record at ", hex(reinterpret_cast<uintptr_t>(&P::panic_record())), crlf);
    bench.verdict("the .noinit record sits in the top 256 bytes of SRAM2 (the linker script's place)",
                  reinterpret_cast<uintptr_t>(&P::panic_record()) >= 0x20017F00u &&
                      reinterpret_cast<uintptr_t>(&P::panic_record()) < 0x20018000u);
    bench.verdict("nothing is pending", !take_panic_record<P>());
    record_panic<P>(PanicCode::assert_failed, 0x42);
    const auto taken = take_panic_record<P>();
    bench.verdict("a written record is taken with its code and context",
                  taken && taken->code == static_cast<uint8_t>(PanicCode::assert_failed) && taken->context == 0x42);
    bench.verdict("and taken only once", !take_panic_record<P>());
}

/// t: the runtime's six testable functions (rt/rt.cpp; abort is the
/// seventh) over every alignment, length and overlap - rt/selftest.hpp's
/// cases against the symbols this image really links.
void tt_runtime() {
    brio::rt_selftest_all(brio::rt_linked_functions(), [](const char* name, const brio::RtSelftestResult& r) {
        print(serial, "  ", r.cases, " cases", crlf);
        if (r.failures != 0u) {
            print(serial, "  ", r.failures, " failed, the first: ", r.first_what, " ", r.first_a, " ", r.first_b, crlf);
        }
        bench.verdict(name, r.failures == 0u);
    });
}

void banner() {
    print(serial, crlf,
          "test_stm32g4_platform - the STM32G4 platform, SysTick, delay_us, the clock tree and its rates, "
          "the fetch, the console's cost, the breadcrumb",
          crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
/// The console's vector, its body timed: letter s's count.
extern "C" void USART2_IRQHandler() {
    const uint32_t t0 = brio::CycleCounter::now();
    (void)Serial::isr();
    uart_isr_cycles = uart_isr_cycles + (brio::CycleCounter::now() - t0);
    uart_isr_entries = uart_isr_entries + 1u;
}

/// The tick, its body timed: letter m's figure.
extern "C" void SysTick_Handler() {
    const uint32_t t0 = brio::CycleCounter::now();
    brio::Ticker::tick();
    tick_cycles_last = brio::CycleCounter::now() - t0;
}

int main() {
    boot_record = brio::take_panic_record<P>();

    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // the M4 implements CYCCNT (stm32g4/dwt.hpp)
    brio::Rcc::lse_enable(brio::LseDrive::medium_high);   // started here, awaited by letter f
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the boot story", ta_boot);
    bench.letter('b', "the critical section and the idle hook", tb_critical);
    bench.letter('c', "the SysTick timebase, its VAL arithmetic and the cycle counter", tc_ticker);
    bench.letter('d', "delay_us on the SysTick counter", td_delay);
    bench.letter('e', "the clock tree against the task's constants", te_clock);
    bench.letter('f', "the rate of every rung against the LSE crystal", tf_rates);
    bench.letter('i', "the fetch: a fixed loop from flash, prefetch and caches off and on", ti_fetch);
    bench.letter('s', "the console transport's cost: interrupts and cycles per byte", ts_console);
    bench.letter('m', "the platform's own costs: the critical section, the tick, idle()", tm_costs);
    bench.letter('g', "the panic breadcrumb, no reset", tg_breadcrumb);
    bench.letter('t', "the runtime's six testable functions at every alignment (rt/rt.cpp)", tt_runtime);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL" : "FAILED", " tick=",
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
