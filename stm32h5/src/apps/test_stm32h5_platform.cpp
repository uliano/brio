// test_stm32h5_platform - the reference bench suite for the STM32H5's
// PLATFORM: the running half (the PRIMASK critical section, the idle hook,
// the SysTick timebase), stm32h5/delay.hpp (the microsecond busy-wait),
// the clock tree as the registers hold it against what the Clock task's
// constants say, the clock's RATE at every root against an independent
// ruler, the instruction cache's effect, the console transport's cost, and
// the panic breadcrumb without a reset.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The console is USART1 on PA9/PA10, the WeAct
// MiniDebug's own virtual COM port. THE INDEPENDENT RULER is the board's
// 32.768 kHz LSE crystal: SysTick borrowed on its external clock, the LSE
// (stm32h5/clock.hpp's LseRuler), while the DWT counts HCLK - so a rate
// the clock task claims is checked against a crystal it does not come
// from. Do not touch the user key during letter f: on these packages a
// toggling PC13 disturbs the LSE (ES0565 2.2.1).
//
// What is exercised, letter by letter:
//   a  the boot story: the device id and revision, the unique id, the
//      flash size, the package register against the package the build
//      names, the read-only area's MPU region, no breadcrumb pending
//   b  the critical section: PRIMASK saved and restored, nesting, and the
//      idle hook returning on the tick
//   c  the SysTick timebase: the reload, ticks/millis/secs/now coherence,
//      and the VAL-delta accumulation delay.hpp is built on
//   d  delay_us: never early on SysTick's counter, a thousand 100 us waits
//      against the kernel tick, the cap
//   e  the clock tree: SWS, PLL1's ratio, the HSE's mode, the regulator's
//      scale and its settling, the flash latency, the programming delay
//      and the prefetch, the prescalers, the instruction cache - each
//      register against the task's constant
//   f  THE RATE OF EVERY ROOT against the LSE: the suite's 250 MHz (PLL1
//      from the 8 MHz crystal), PLL1 from the crystal at 100 MHz (VOS3),
//      the crystal undivided, PLL1 from the HSI at 200 MHz and from the CSI
//      at 100 MHz, the HSI at 64, 32, 16 and 8 MHz, the CSI at 4 MHz,
//      PLL1 from the crystal on the MEDIUM VCO at 30.1 and 209.6 MHz
//      (rates the wide VCO cannot make, so the ratio search takes it) - each
//      set by Clock::init() from the suite's own rate (so from a PLL at
//      VOS0), counted over 8192 LSE periods and judged within the derived
//      bound of its root; the suite's clock is set again after each
//   v  THE REGULATOR'S FOUR RUN SCALES (RunScales::four): 150, 200, 102 and
//      152 MHz from the crystal, set one from the other so that the scale
//      moves between VOS2 and VOS1 both ways and from and to VOS0 - at each
//      the scale and the wait states, the rate against the LSE, 256 KB of
//      flash read with the cache off against the sum the suite's own clock
//      gave, and no ECC error; on a silicon revision ES0565 2.2.18 bars, the
//      refusal
//   i  THE INSTRUCTION CACHE: a fixed loop of 64 single-cycle 32-bit
//      instructions (256 bytes) from flash at 250 MHz, with the cache off
//      and on and the prefetch off and on, in cycles per pass beside what
//      table 48's six-cycle flash read predicts, and the hit and miss
//      monitors over the cached runs; then the same with the cache
//      direct-mapped (WAYSEL clear) and two-way again
//   s  THE CONSOLE TRANSPORT'S COST: 256 bytes written through the task,
//      the interrupt body's entries and cycles counted in the vector - the
//      cycles per byte in the interrupt, the interrupts per byte, the wire
//      time against 115200 baud
//   m  THE PLATFORM'S OWN COSTS: a critical section's open and close, one
//      kernel tick's handler, an idle() a pending line returns at once
//   g  the panic breadcrumb WITHOUT a reset: written, taken once, gone
//   t  the runtime's six testable functions (rt/rt.cpp; abort is the seventh) over every alignment,
//      length and overlap: rt/selftest.hpp's cases, against the symbols
//      this image links
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>
#include <string.h>

#include <optional>

#include "board.hpp"
#include "kernel/panic.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/icache.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "kernel/time.hpp"
#include "util/print.hpp"
#include "util/test_rate.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "rt/selftest.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

using P = Stm32h5Platform<>;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

std::optional<PanicRecord> boot_record;
bool lse_started = false;

/// The ruler of the suite's time-outs: the DWT's cycle counter, started in
/// main(). It counts while interrupts are masked (stm32h5/dwt.hpp).
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// Let the console's own transmitter fall silent: its interrupt would
/// otherwise wake every idle() below, and letter f must not switch the
/// clock under a byte on the wire.
void console_drain() {
    (void)brio::console_drain<Ruler, Serial>();
}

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
    print(serial, "  DEV_ID ", hex(id.dev_id), " REV_ID ", hex(id.rev_id), " flash ",
          flash_size_kbytes(), " KB package ", pkg, " uid ", hex(uid.word[0]), "-", hex(uid.word[1]),
          "-", hex(uid.word[2]), crlf);
    bench.verdict(board::is("h523ce") ? "DEV_ID 0x478: an STM32H523/H533" : "DEV_ID 0x484: an STM32H562/H563/H573",
                  id.dev_id == expected_dev_id);
    bench.verdict(board::is("h523ce") ? "the flash size register says the part number's, 512 KB (the E size)"
                                      : "the flash size register says 1024 KB (the G size)",
                  flash_size_kbytes() == part_flash_kbytes);
    bench.verdict("the package register names the package the build is for",
                  pkg == package_code(package));
    bench.verdict("the unique id is not blank", (uid.word[0] | uid.word[1] | uid.word[2]) != 0u);
    bench.verdict("the read-only area has its MPU region (the cache is on, and the reads above "
                  "did not fault)",
                  Icache::read_only_area_protected());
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
    bench.verdict("leaving the INNER scope does not unmask (PRIMASK is saved and restored, not "
                  "cleared)",
                  !after_inner);
    bench.verdict("leaving the outer scope unmasks", after_outer);

    // A masked window loses ticks: SysTick's interrupt is a pending bit,
    // so five periods under the mask deliver one tick when it lifts.
    const uint32_t period = SysTick->LOAD + 1u;
    const uint32_t t0 = Ticker::ticks();
    uint32_t cycles = 0;
    {
        P::CriticalSection cs;
        uint32_t last = SysTick->VAL;
        while (cycles < 5u * period) {
            const uint32_t now = SysTick->VAL;
            cycles += (last >= now) ? (last - now) : (last + period - now);
            last = now;
        }
    }
    // The pending interrupt is taken after the mask lifts: an ISB before
    // reading what the handler delivered.
    __ISB();
    const uint32_t through_mask = Ticker::ticks() - t0;
    print(serial, "  five SysTick periods under the mask advanced the tick by ", through_mask,
          " ms", crlf);
    bench.verdict("a masked window LOSES ticks (one delivered, the rest coalesce)",
                  through_mask >= 1u && through_mask <= 2u);

    console_drain();
    const uint32_t t1 = Ticker::ticks();
    uint8_t calls = 0;
    while (Ticker::ticks() == t1 && calls < 20u) {
        P::idle();
        ++calls;
    }
    print(serial, "  with the console silent, ", calls, " idle() call(s) reached the next tick",
          crlf);
    bench.verdict("idle() sleeps and the tick is what brings it back", calls >= 1u && calls < 20u);
    bench.verdict("and it comes back with interrupts enabled", P::interrupts_enabled());
}

// =============================================================================
// c - the SysTick timebase
// =============================================================================
void tc_ticker() {
    const uint32_t reload = SysTick->LOAD;
    print(serial, "  SysTick CTRL=", hex(SysTick->CTRL), " LOAD=", reload, " (",
          SysClock::hz / Ticker::ticks_per_second - 1u, " expected)", crlf);
    bench.verdict("the reload is Clock::hz / tps - 1",
                  reload == SysClock::hz / Ticker::ticks_per_second - 1u);
    bench.verdict("the counter runs on the processor clock with its interrupt armed",
                  (SysTick->CTRL & (SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                                    SysTick_CTRL_ENABLE_Msk)) ==
                      (SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk));

    const uint32_t ticks = Ticker::ticks();
    const uint32_t ms = Ticker::millis();
    const uint32_t secs = Ticker::secs();
    TimeStamp stamp{};
    Ticker::now(stamp);
    print(serial, "  ticks=", ticks, " millis=", ms, " secs=", secs, " now=", stamp, crlf);
    bench.verdict("millis() is ticks() at 1000 Hz (no correction, no drift)",
                  ms >= ticks && ms - ticks <= 2u);
    bench.verdict("secs() is the whole-second part of the same counter",
                  secs == ticks / 1000u || secs == (ticks + 2u) / 1000u);
    bench.verdict("now() agrees with both counters",
                  stamp.seconds == secs || stamp.seconds == secs + 1u);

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
    while (Ticker::ticks() - t1 < target) {
        const uint32_t now = SysTick->VAL;
        accumulated += (last >= now) ? (last - now) : (last + period - now);
        last = now;
    }
    const uint32_t expected = target * period;
    const uint32_t cerr = accumulated > expected ? accumulated - expected : expected - accumulated;
    print(serial, "  200 ticks = ", accumulated, " cycles by VAL deltas, ", expected,
          " expected, error ", cerr, " cycles", crlf);
    bench.verdict("the VAL-delta accumulation tracks the interrupt count over 200 wraps to under a "
                  "period's worth of error",
                  cerr < period);
}

// =============================================================================
// d - delay_us on the SysTick counter
// =============================================================================
void td_delay() {
    const uint32_t period = SysTick->LOAD + 1u;
    const uint32_t cycles_per_us = delay_rate(SysClock::hz).cycles_per_us;

    // Each wait measured on SysTick's own counter (the same ruler the wait
    // reads, so this judges the ARITHMETIC: at least, never early).
    static const uint32_t spans[] = {5, 30, 100, 500, 900};
    bool all_at_least = true;
    for (uint8_t i = 0; i < sizeof(spans) / sizeof(spans[0]); ++i) {
        const uint32_t v0 = SysTick->VAL;
        const bool ok = delay_us(clock, spans[i]);
        const uint32_t v1 = SysTick->VAL;
        const uint32_t took = (v0 >= v1) ? (v0 - v1) : (v0 + period - v1);
        print(serial, "  delay_us(", spans[i], ") -> ", took / cycles_per_us, " us (", took, " cycles)",
              crlf);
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
    // fold, a few tens of cycles against 25000) is under 1 %: 99..102.
    bench.verdict("a thousand 100 us waits are 100 ms of kernel time (99..102: one tick of phase "
                  "at each end, the call's overhead under 1 %)",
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
    const Pll1Config pll = Rcc::pll1_config();
    print(serial, "  SWS=", static_cast<uint8_t>(Rcc::sysclk_status()), " PLL1 M", pll.m, " N", pll.n,
          " P", pll.p, " RGE", pll.rge, pll.medium ? " medium" : " wide", " src", Rcc::pll1_source(),
          " HSE ", Rcc::hse_ready() ? (Rcc::hse_bypassed() ? "bypass" : "crystal") : "OFF", " VOS",
          3 - static_cast<uint8_t>(Pwr::scale()), " ACTVOS", 3 - static_cast<uint8_t>(Pwr::active_scale()),
          " WS ", FlashLatency::wait_states(), " WRHIGHFREQ ", FlashLatency::wrhighfreq(),
          " PRFTEN ", FlashLatency::prefetch() ? 1 : 0, " ICACHE ", Icache::enabled() ? "on" : "off",
          crlf);
    bench.verdict("SYSCLK is PLL1 (SWS reads 11)", Rcc::sysclk_status() == SysclkSource::pll1);
    bench.verdict("PLL1 is locked", Rcc::pll1_ready());
    bench.verdict("PLL1 holds the ratio the task searched (M, N, P, RGE, the VCO range)",
                  pll.m == SysClock::pll.m && pll.n == SysClock::pll.n && pll.p == SysClock::pll.p &&
                      pll.rge == SysClock::pll.rge && pll.medium == SysClock::pll.medium);
    bench.verdict("PLL1's source is the HSE", Rcc::pll1_source() == 3u);
    bench.verdict("the HSE runs as a crystal (the board file's)", Rcc::hse_ready() && !Rcc::hse_bypassed());
    bench.verdict("the regulator is at the scale the task picked, and settled there",
                  Pwr::scale() == SysClock::regime.scale && Pwr::active_scale() == SysClock::regime.scale &&
                      Pwr::active_ready());
    bench.verdict("the flash latency is the task's wait states",
                  FlashLatency::wait_states() == SysClock::regime.wait_states);
    bench.verdict("the programming delay is table 48's for that latency",
                  FlashLatency::wrhighfreq() == FlashLatency::wrhighfreq_for(SysClock::regime.wait_states));
    bench.verdict("the prefetch is on (one wait state or more)", FlashLatency::prefetch());
    bench.verdict("HPRE and the three PPREs divide by 1", Rcc::prescalers_are_undivided());
    bench.verdict("the instruction cache is on", Icache::enabled());
    bench.verdict("the CSI, unused, is off", !Rcc::csi_ready());
}

// =============================================================================
// f - the rate of every root against the LSE
// =============================================================================
/// The count: 8192 LSE periods, 250 ms by the crystal, 62.5 million cycles
/// at 250 MHz - under the 2^31 the ruler takes.
constexpr uint32_t lse_periods = 8192u;

/// One root's rate, measured: the clock set, the count taken, the suite's
/// clock set again (the console and the tick are its), the kernel's lost
/// time put back. Returns the measured HCLK in Hz, 0 when the root did not
/// come up or the LSE did not tick.
/// RCC_PLL1CFGR as the last measured rate left it, read while it ran.
uint32_t last_pll1cfgr = 0;

template <typename Rate>
uint32_t measure_rate(bool& init_ok) {
    console_drain();
    init_ok = Rate::init();
    last_pll1cfgr = RCC->PLL1CFGR;
    uint32_t cycles = 0;
    if (init_ok) {
        cycles = LseRuler::cycles_over(lse_periods);
    }
    const bool back = SysClock::init();
    // The count masked interrupts for 250 ms; the switches took less than
    // one tick each. The kernel's time is put back by the span the LSE
    // measured.
    Ticker::advance(lse_periods * 1000u / board::lse_hz);
    if (!back) {
        init_ok = false;
    }
    // hz = cycles * 32768 / 8192 = cycles * 4.
    return static_cast<uint32_t>(static_cast<uint64_t>(cycles) * board::lse_hz / lse_periods);
}

/// The bound, in parts per million, of each kind of root against the LSE,
/// derived:
///  - a CRYSTAL root (the HSE, and PLL1 from it, whose integer ratio adds
///    nothing): the two crystals' tolerances add. The WeAct V1.1 schematic
///    gives neither crystal's; 50 ppm each is the widest a commodity
///    crystal's data sheet states over its temperature range, so 100 ppm,
///    plus the count's two ends - each found by a polling loop of a few
///    cycles, under 20 cycles together against 62.5 million at the slowest
///    rate measured here (8 MHz: 2 million cycles, 10 ppm) - 110 ppm;
///  - the HSI (and PLL1 from it): DS14258 table 45, 63.7..64.3 MHz at 30
///    degrees (0.47 %), plus 1 % of drift over -20..105 degrees and 0.12 %
///    over the supply: 1.6 %, 16000 ppm;
///  - the CSI (and PLL1 from it): table 46, 3.96..4.04 MHz at 30 degrees
///    (1 %), plus 4.5 % of drift over 0..85 degrees and 0.06 % over the
///    supply: 5.6 %, 56000 ppm.
constexpr uint32_t crystal_ppm = 110u;
constexpr uint32_t hsi_ppm = 16'000u;
constexpr uint32_t csi_ppm = 56'000u;

template <typename Rate>
void rate_line(const char* name, uint32_t bound_ppm) {
    bool ok = false;
    const uint32_t hz = measure_rate<Rate>(ok);
    const uint32_t want = Rate::hz;
    const uint32_t err = hz > want ? hz - want : want - hz;
    const uint32_t ppm = static_cast<uint32_t>(static_cast<uint64_t>(err) * 1'000'000u / want);
    print(serial, "  ", name, ": init ", ok ? "true" : "FALSE", ", ", hz, " Hz against ", want, ", ",
          hz >= want ? "+" : "-", ppm, " ppm (bound ", bound_ppm, ")", crlf);
    bench.verdict(name, ok && hz != 0u && ppm <= bound_ppm);
}

void tf_rates() {
    if (!lse_started) {
        bench.skip("the LSE did not start at boot (letter f needs its crystal)");
        return;
    }
    if (!brio::wait_until<Ruler>([] { return Rcc::lse_ready(); }, 3'000'000)) {
        bench.verdict("the LSE crystal is ready within 3 s of boot (tSU(LSE) is 2 s typical)", false);
        return;
    }
    using Pll250 = SysClock;
    using Pll100 = Clock<ClockSource::pll_hse, 100'000'000, board::hse_hz>;
    using Hse = Clock<ClockSource::hse, board::hse_hz, board::hse_hz>;
    using PllHsi = Clock<ClockSource::pll_hsi, 200'000'000>;
    using PllCsi = Clock<ClockSource::pll_csi, 100'000'000>;
    using Hsi64 = Clock<ClockSource::hsi, 64'000'000>;
    using Hsi32 = Clock<ClockSource::hsi, 32'000'000>;
    using Hsi8 = Clock<ClockSource::hsi, 8'000'000>;
    using Hsi16 = Clock<ClockSource::hsi, 16'000'000>;
    using Csi = Clock<ClockSource::csi, 4'000'000>;
    // Two rates the wide VCO cannot make from the 8 MHz crystal (its
    // references, 8, 4 and 2 MHz, give VCOs on a 2 MHz grid, and no even
    // multiple of either rate inside 128..560 MHz falls on it), so the
    // search takes the medium VCO (clock.hpp, pll_config_for()): 30.1 MHz
    // from a 1 MHz reference (M 8, N 301, P 10, a 301 MHz VCO, VOS3) and
    // 209.6 MHz from 1.6 MHz (M 5, N 262, P 2, 419.2 MHz, VOS0) - table
    // 49's output ceilings, 88 and 210 MHz, the two scales'.
    using PllMedium30 = Clock<ClockSource::pll_hse, 30'100'000, board::hse_hz>;
    using PllMedium209 = Clock<ClockSource::pll_hse, 209'600'000, board::hse_hz>;
    static_assert(PllMedium30::pll.medium && PllMedium30::pll.m == 8u && PllMedium30::pll.n == 301u &&
                  PllMedium30::pll.p == 10u);
    static_assert(PllMedium209::pll.medium && PllMedium209::pll.m == 5u && PllMedium209::pll.n == 262u &&
                  PllMedium209::pll.p == 2u);
    rate_line<Pll250>("PLL1 from the crystal, 250 MHz (VOS0, 5 WS), the suite's own", crystal_ppm);
    rate_line<Pll100>("PLL1 from the crystal, 100 MHz (VOS3, 4 WS)", crystal_ppm);
    rate_line<Hse>("the 8 MHz crystal undivided (VOS3, 1 WS: the HSI's floor)", crystal_ppm);
    rate_line<PllHsi>("PLL1 from the HSI at 32 MHz, 200 MHz (VOS0, 4 WS)", hsi_ppm);
    rate_line<PllCsi>("PLL1 from the CSI, 100 MHz (VOS3, 4 WS)", csi_ppm);
    rate_line<Hsi64>("the HSI undivided, 64 MHz (VOS3, 3 WS)", hsi_ppm);
    rate_line<Hsi32>("the HSI at 32 MHz, the reset rate (VOS3, 1 WS)", hsi_ppm);
    rate_line<Hsi8>("the HSI at 8 MHz (VOS3, 0 WS)", hsi_ppm);
    rate_line<Hsi16>("the HSI at 16 MHz (VOS3)", hsi_ppm);
    rate_line<Csi>("the CSI, 4 MHz (VOS3, 1 WS: the HSI's floor)", csi_ppm);
    rate_line<PllMedium30>("PLL1 from the crystal on the MEDIUM VCO, 30.1 MHz (M 8, N 301, P 10; VOS3)", crystal_ppm);
    const bool medium30 = (last_pll1cfgr & RCC_PLL1CFGR_PLL1VCOSEL) != 0u;
    rate_line<PllMedium209>("PLL1 from the crystal on the MEDIUM VCO, 209.6 MHz (M 5, N 262, P 2; VOS0)",
                            crystal_ppm);
    const bool medium209 = (last_pll1cfgr & RCC_PLL1CFGR_PLL1VCOSEL) != 0u;
    bench.verdict("PLL1VCOSEL read the medium VCO while each of the two ran, and the wide one with the suite's "
                  "clock back",
                  medium30 && medium209 && (RCC->PLL1CFGR & RCC_PLL1CFGR_PLL1VCOSEL) == 0u);
    bench.verdict("and the suite's clock is back: SYSCLK PLL1, the tree as letter e reads it",
                  Rcc::sysclk_status() == SysclkSource::pll1 && Pwr::active_scale() == VoltageScale::vos0 &&
                      FlashLatency::wait_states() == SysClock::regime.wait_states && Icache::enabled());
}

// =============================================================================
// v - the regulator's four Run scales
// =============================================================================
/// 256 KB from the flash's base, summed with the instruction cache off, so
/// that every word is the flash array's answer at the scale in force.
uint32_t flash_sum() {
    const bool cached = Icache::enabled();
    (void)Icache::disable();
    uint32_t sum = 0;
    const volatile uint32_t* p = reinterpret_cast<const volatile uint32_t*>(FLASH_BASE_NS);
    for (uint32_t i = 0; i < 65'536u; ++i) {
        sum = (sum << 1 | sum >> 31) + p[i];
    }
    if (cached) {
        (void)Icache::enable();
    }
    return sum;
}

struct AtScale {
    bool up = false;
    VoltageScale scale = VoltageScale::vos0;
    bool settled = false;
    uint8_t wait_states = 0;
    uint32_t cycles = 0;
    uint32_t sum = 0;
};

/// Set the rate from whatever clock is in force and leave it running.
template <typename Rate>
AtScale at_scale() {
    AtScale r;
    r.up = Rate::init();
    r.scale = Pwr::active_scale();
    r.settled = Pwr::active_ready();
    if (r.up) {
        r.wait_states = FlashLatency::wait_states();
        r.cycles = LseRuler::cycles_over(lse_periods);
        r.sum = flash_sum();
        Ticker::advance(lse_periods * 1000u / board::lse_hz);
    }
    return r;
}

template <typename Rate>
void scale_line(const char* name, const AtScale& r, uint32_t sum) {
    const uint32_t hz = static_cast<uint32_t>(static_cast<uint64_t>(r.cycles) * board::lse_hz / lse_periods);
    const uint32_t err = hz > Rate::hz ? hz - Rate::hz : Rate::hz - hz;
    const uint32_t ppm = static_cast<uint32_t>(static_cast<uint64_t>(err) * 1'000'000u / Rate::hz);
    print(serial, "  ", name, ": init ", r.up ? "true" : "FALSE", ", VOS", 3u - static_cast<uint32_t>(r.scale), ", ",
          r.wait_states, " WS, ", hz, " Hz, ", ppm, " ppm off, flash sum ", hex(r.sum), crlf);
    bench.verdict(name, ": the scale reached and settled, table 48's wait states",
                  r.up && r.scale == Rate::regime.scale && r.settled && r.wait_states == Rate::regime.wait_states);
    bench.verdict(name, ": the rate within the two crystals' 110 ppm (letter f's bound)",
                  r.up && ppm <= crystal_ppm);
    bench.verdict(name, ": 256 KB of flash read as at 250 MHz", r.up && r.sum == sum);
}

void tv_scales() {
    if (!lse_started || !brio::wait_until<Ruler>([] { return Rcc::lse_ready(); }, 3'000'000)) {
        bench.verdict("the LSE crystal is ready within 3 s of boot", false);
        return;
    }
    using C150 = FourScaleClock<ClockSource::pll_hse, 150'000'000, board::hse_hz>;
    using C200 = FourScaleClock<ClockSource::pll_hse, 200'000'000, board::hse_hz>;
    using C102 = FourScaleClock<ClockSource::pll_hse, 102'000'000, board::hse_hz>;
    using C152 = FourScaleClock<ClockSource::pll_hse, 152'000'000, board::hse_hz>;
    static_assert(C150::regime.scale == VoltageScale::vos2 && C200::regime.scale == VoltageScale::vos1 &&
                  C102::regime.scale == VoltageScale::vos2 && C152::regime.scale == VoltageScale::vos1);
    console_drain();
    if (!Pwr::middle_scales_allowed()) {
        const bool refused = !C200::init();
        const bool untouched = Pwr::scale() == SysClock::regime.scale;
        const bool back = SysClock::init();
        print(serial, "  this silicon revision may not run at VOS1 or VOS2 (ES0565 2.2.18)", crlf);
        bench.verdict("200 MHz at VOS1 is refused, the scale left as it was, and the suite's clock comes back",
                      refused && untouched && back);
        return;
    }
    const uint32_t ecc_before = FLASH->ECCCORR | FLASH->ECCDETR;
    const uint32_t sum = flash_sum();
    const AtScale a150 = at_scale<C150>();   // VOS0 to VOS2
    const AtScale a200 = at_scale<C200>();   // VOS2 to VOS1
    const AtScale a102 = at_scale<C102>();   // VOS1 to VOS2
    const AtScale a152 = at_scale<C152>();   // VOS2 to VOS1
    const bool back = SysClock::init();      // VOS1 to VOS0
    const uint32_t ecc_after = FLASH->ECCCORR | FLASH->ECCDETR;
    scale_line<C150>("150 MHz", a150, sum);
    scale_line<C200>("200 MHz", a200, sum);
    scale_line<C102>("102 MHz", a102, sum);
    scale_line<C152>("152 MHz", a152, sum);
    bench.verdict("no ECC error, corrected or detected, was recorded",
                  ((ecc_before | ecc_after) & (FLASH_ECCR_ECCC | FLASH_ECCR_ECCD)) == 0u);
    bench.verdict("the suite's clock is back, 250 MHz at VOS0",
                  back && Pwr::active_scale() == VoltageScale::vos0 && Pwr::active_ready());
}

// =============================================================================
// i - the instruction cache
// =============================================================================
/// The loop: `passes` turns of 64 `add.w` (single-cycle 32-bit data
/// processing on the M33), 256 bytes - sixteen 128-bit flash words, far
/// inside the 8-Kbyte cache - plus the loop's own two instructions. In its
/// own aligned function in flash, never inlined, so what is timed is a
/// fetch from the flash.
[[gnu::noinline, gnu::aligned(16)]] uint32_t fixed_loop(uint32_t passes) {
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

/// Cycles per pass, the loop timed by the DWT over 1000 passes, interrupts
/// masked so that no handler shares the cache or the fetch.
uint32_t cycles_per_pass() {
    constexpr uint32_t passes = 1000u;
    (void)fixed_loop(4);   // warm whatever state is to be warmed
    P::CriticalSection cs;
    const uint32_t t0 = CycleCounter::now();
    const uint32_t acc = fixed_loop(passes);
    const uint32_t t1 = CycleCounter::now();
    (void)acc;
    return (t1 - t0) / passes;
}

void ti_icache() {
    print(serial, "  the loop: 64 add.w + subs + bne, 256 + 6 bytes, at ", SysClock::hz / 1'000'000u,
          " MHz with ", FlashLatency::wait_states(), " wait states (6 flash clock cycles a 128-bit read)",
          crlf);
    console_drain();
    const bool off_ok = Icache::disable();
    (void)FlashLatency::prefetch(false);
    const uint32_t off_nopf = cycles_per_pass();
    (void)FlashLatency::prefetch(true);
    const uint32_t off_pf = cycles_per_pass();
    const bool on_ok = Icache::enable();
    (void)FlashLatency::prefetch(false);
    Icache::monitors_start();
    const uint32_t on_nopf = cycles_per_pass();
    Icache::monitors_stop();
    const uint32_t hits = Icache::hits();
    const uint16_t misses = Icache::misses();
    (void)FlashLatency::prefetch(true);
    const uint32_t on_pf = cycles_per_pass();
    print(serial, "  cycles per pass: cache off ", off_nopf, " (prefetch off) ", off_pf, " (on); cache on ",
          on_nopf, " (prefetch off) ", on_pf, " (on)", crlf);
    print(serial, "  over a cached run of 1004 passes: ", hits, " hits, ", misses, " misses", crlf);
    bench.verdict("the cache switches off and back on", off_ok && on_ok && Icache::enabled());
    // Bounds, derived. With the cache on the 256 bytes stay resident after
    // the first pass: every fetch a zero-wait hit (8.2), so a pass is the
    // 64 single-cycle adds plus the subs and the taken branch, whose
    // refill of the pipeline the TRM gives as up to 3 cycles: <= 68.
    bench.verdict("cache on: a pass is the 64 adds plus the loop (<= 68 cycles)", on_pf <= 68u && on_nopf <= 68u);
    // With the cache off, no faster than the flash can deliver: sixteen
    // 128-bit words a pass, each a six-cycle read at 5 wait states (table
    // 48), are 96 cycles even with every read overlapped by the prefetch.
    bench.verdict("cache off: no faster than sixteen six-cycle flash reads (>= 96 cycles)",
                  off_pf >= 96u && off_nopf >= 96u);
    bench.verdict("the prefetch does not slow the uncached loop", off_pf <= off_nopf);
    // The miss monitor: the first pass misses its sixteen lines (the warm-
    // up above ran with the cache off), the rest hit: a handful of misses.
    bench.verdict("the monitors: the loop's lines missed once, then hit (misses <= 32)",
                  misses <= 32u && hits > 1000u);
    // The DIRECT-MAPPED cache (WAYSEL clear, written only with the cache
    // off, 8.7.1): the loop's sixteen lines are contiguous, so no two map
    // to one line of the 8 Kbytes and the same bounds hold - a pass at
    // most 68 cycles, a handful of misses.
    console_drain();
    const bool dm_off = Icache::disable();
    const bool dm_set = Icache::two_way(false);
    const bool dm_on = Icache::enable();
    const bool dm_read = !Icache::two_way();
    Icache::monitors_start();
    const uint32_t dm_pass = cycles_per_pass();
    Icache::monitors_stop();
    const uint32_t dm_hits = Icache::hits();
    const uint16_t dm_misses = Icache::misses();
    const bool refused_on = !Icache::two_way(true);   // the cache is on: WAYSEL refused
    (void)Icache::disable();
    const bool back = Icache::two_way(true) && Icache::enable() && Icache::two_way();
    print(serial, "  direct-mapped: ", dm_pass, " cycles per pass, ", dm_hits, " hits, ", dm_misses,
          " misses; two-way again ", back ? 1 : 0, crlf);
    bench.verdict("WAYSEL cleared with the cache off, refused with it on, set again after",
                  dm_off && dm_set && dm_on && dm_read && refused_on && back);
    bench.verdict("direct-mapped: a pass at most 68 cycles, the lines missed once then hit (misses <= 32)",
                  dm_pass <= 68u && dm_misses <= 32u && dm_hits > 1000u);
}

/// Letter s's second figure: the run length from which the runtime's
/// memcpy copies faster than a byte loop - what the transport's
/// copy_crossover encodes (stm32h5/usart.hpp). Both copy into a ring-sized
/// buffer at an offset that changes with the length, masked, best of 8.
[[gnu::noinline, gnu::optimize("no-tree-loop-distribute-patterns")]]
void byte_copy(uint8_t* d, const uint8_t* s, uint32_t n) {
    for (uint32_t i = 0; i < n; ++i) {   // the attribute keeps gcc from making it a memcpy call
        d[i] = s[i];
    }
}

uint32_t crossover_bytes() {
    static uint8_t src[128];
    static uint8_t dst[256];
    constexpr uint32_t lengths[] = {4, 8, 12, 16, 20, 24, 28, 32, 40, 48, 64};
    uint32_t found = 0;
    for (uint32_t len : lengths) {
        uint32_t best_loop = 0xFFFFFFFFu, best_mem = 0xFFFFFFFFu;
        for (uint8_t k = 0; k < 8; ++k) {
            P::CriticalSection cs;
            uint8_t* d = dst + (len + k) % 32u;
            const uint32_t a0 = CycleCounter::now();
            byte_copy(d, src + 1, len);
            const uint32_t a1 = CycleCounter::now();
            memcpy(d, src + 1, len);
            const uint32_t a2 = CycleCounter::now();
            if (a1 - a0 < best_loop) best_loop = a1 - a0;
            if (a2 - a1 < best_mem) best_mem = a2 - a1;
        }
        print(serial, "  ", len, " bytes: byte loop ", best_loop, " cycles, memcpy ", best_mem, crlf);
        if (found == 0u && best_mem <= best_loop) {
            found = len;
        }
    }
    return found;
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
          isr / n, " a byte, ", entries != 0u ? isr / entries : 0u, " an entry), ", (t1 - t0) / (SysClock::hz / 1'000'000u),
          " us on the wire", crlf);
    // The wire, derived from the divisor really in BRR: 10 bits a byte at
    // the actual baud rate (250 MHz / 2170 = 115207, not 115200), so 256
    // frames are 256 x 10 x BRR cycles - 22220.8 us; the DWT counts the
    // same HCLK the divisor divides, so no clock error enters. The span
    // runs from the first write to the drain's answer: no shorter than the
    // frames less one bit (the first start bit may begin a bit after the
    // first stamp), no longer than one frame more (the drain's own poll
    // and the stop bit's last sample).
    // BRR is the cycles a bit takes: OVER8 = 0, the kernel clock PCLK2 =
    // HCLK, no prescaler - the integer baud rate would truncate it.
    const uint32_t baud = Serial::actual_baud(SysClock::pclk2_hz);
    const uint32_t bit_cycles = Serial::Resource::brr();
    const uint32_t frames_cycles = n * 10u * bit_cycles;
    const uint32_t span = t1 - t0;
    print(serial, "  actual baud ", baud, ": the frames are ", frames_cycles, " cycles, the span ", span, crlf);
    bench.verdict("the block drained", drained);
    bench.verdict("the span is the frames' time at the actual baud (within -1 bit .. +1 frame)",
                  span + bit_cycles >= frames_cycles && span <= frames_cycles + 10u * bit_cycles);
    // The 8-deep transmit FIFO refilled at its threshold, the transport's
    // default "TXFIFO empty" (st_usart/usart.hpp, tx_on_threshold): every
    // entry while the block streams finds eight places free and the ring,
    // filled far faster than the wire drains it, holding more than eight, so
    // n / 8 = 32 entries refill; one more where the threshold's interrupt is
    // armed with the FIFO already empty, and one at the end that finds the
    // ring empty and disarms it: n / 8 + 2 = 34 at most.
    bench.verdict("the FIFO batches: at most one interrupt per eight bytes, and two (n / 8 + 2)",
                  entries <= n / 8u + 2u);
    console_drain();
    const uint32_t cross = crossover_bytes();
    print(serial, "  memcpy wins from ", cross, " bytes; the transport's copy_crossover is ",
          Stm32h5Usart::copy_crossover, crlf);
    bench.verdict("memcpy overtakes the byte loop within the lengths tried", cross != 0u);
}

// =============================================================================
// m - the platform's own costs
// =============================================================================
void tm_costs() {
    // A critical section's open and close, against an empty span.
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
    // One kernel tick: the handler stamps its own body's cycles.
    const uint32_t t = Ticker::ticks();
    (void)brio::wait_until<Ruler>([&] { return Ticker::ticks() != t; }, 5'000);
    const uint32_t tick = tick_cycles_last;
    // An idle() that a pending line returns at once: the tick pended by
    // hand under the mask, then idle(), whose WFI does not sleep.
    uint32_t idle_cost = 0;
    {
        __disable_irq();
        SCB->ICSR = SCB_ICSR_PENDSTSET_Msk;
        const uint32_t i0 = CycleCounter::now();
        P::idle();
        const uint32_t i1 = CycleCounter::now();
        idle_cost = i1 - i0;
    }
    // The change of voltage scale, the one window the clock masks: VOS3 to
    // VOS0 and back at 64 MHz on the HSI (a rate both scales allow), each
    // change timed by the DWT around Pwr::set_scale(), which masks
    // interrupts for all of it.
    console_drain();
    using Hsi64 = Clock<ClockSource::hsi, 64'000'000>;
    const bool at64 = Hsi64::init();
    const uint32_t r0 = CycleCounter::now();
    const bool up = Pwr::set_scale(VoltageScale::vos0);
    const uint32_t r1 = CycleCounter::now();
    const bool down = Pwr::set_scale(VoltageScale::vos3);
    const uint32_t r2 = CycleCounter::now();
    const bool back = SysClock::init();
    const uint32_t rise_us = (r1 - r0) / 64u;
    const uint32_t fall_us = (r2 - r1) / 64u;
    print(serial, "  critical section open+close ", guarded - empty, " cycles; tick handler body ", tick,
          " cycles; idle() with a line pending ", idle_cost, " cycles (the tick's handler included)", crlf);
    print(serial, "  voltage scale VOS3 -> VOS0 ", r1 - r0, " cycles at 64 MHz (", rise_us, " us), VOS0 -> VOS3 ",
          r2 - r1, " cycles (", fall_us, " us), interrupts masked throughout", crlf);
    bench.verdict("the scale changes both ways and the clock comes back", at64 && up && down && back);
    bench.verdict("a critical section is a few instructions (<= 8 cycles: mrs, cpsid, msr)",
                  guarded - empty <= 8u);
    bench.verdict("the tick's body is short (<= 64 cycles)", tick != 0u && tick <= 64u);
}

// =============================================================================
// g - the panic breadcrumb, no reset
// =============================================================================
void tg_breadcrumb() {
    print(serial, "  panic record at ", hex(reinterpret_cast<uintptr_t>(&P::panic_record())), crlf);
    bench.verdict("the .noinit record sits at the bottom of SRAM1 (the linker script's place)",
                  reinterpret_cast<uintptr_t>(&P::panic_record()) >= 0x20000000u &&
                      reinterpret_cast<uintptr_t>(&P::panic_record()) < 0x20000100u);
    bench.verdict("nothing is pending", !take_panic_record<P>());
    record_panic<P>(PanicCode::assert_failed, 0x42);
    const auto taken = take_panic_record<P>();
    bench.verdict("a written record is taken with its code and context",
                  taken && taken->code == static_cast<uint8_t>(PanicCode::assert_failed) && taken->context == 0x42);
    bench.verdict("and taken only once", !take_panic_record<P>());
}

/// t: the runtime's six testable functions (rt/rt.cpp; abort is the seventh) over every alignment,
/// length and overlap - rt/selftest.hpp's cases against the symbols this
/// image really links.
void tt_runtime() {
    brio::rt_selftest_all(brio::rt_linked_functions(), [](const char* name, const brio::RtSelftestResult& r) {
        print(serial, "  ", r.cases, " cases", crlf);
        if (r.failures != 0u) {
            print(serial, "  ", r.failures, " failed, the first: ", r.first_what, " ", r.first_a, " ", r.first_b,
                  crlf);
        }
        bench.verdict(name, r.failures == 0u);
    });
}

void banner() {
    print(serial, crlf, "test_stm32h5_platform - the STM32H5 platform, SysTick, delay_us, the clock tree "
          "and its rates, the instruction cache, the console's cost, the breadcrumb", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
/// The console's vector, its body timed: letter s's count.
extern "C" void USART1_IRQHandler() {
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

/// u: the console's baud change, judged by the reader at the far end
/// (util/test_rate.hpp's console_baud_letter): busy under a 64-byte line,
/// done on the idle wire, the console on PCLK at HCLK.
static void tu_baud_change() {
    brio::print(serial, "u set_baud() under the console's own line, then on the idle wire", brio::crlf);
    brio::console_baud_letter<Ruler, Serial>(bench, SysClock::hz, 115'200u);
}

int main() {
    boot_record = brio::take_panic_record<P>();

    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // the M33 implements CYCCNT (stm32h5/dwt.hpp)
    lse_started = brio::Rcc::lse_enable(brio::LseDrive::medium_high);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the boot story", ta_boot);
    bench.letter('b', "the critical section and the idle hook", tb_critical);
    bench.letter('c', "the SysTick timebase and its VAL arithmetic", tc_ticker);
    bench.letter('d', "delay_us on the SysTick counter", td_delay);
    bench.letter('e', "the clock tree against the task's constants", te_clock);
    bench.letter('f', "the rate of every root against the LSE crystal", tf_rates);
    bench.letter('v', "the regulator's four Run scales: 102 to 200 MHz at VOS2 and VOS1", tv_scales);
    bench.letter('i', "the instruction cache: a fixed loop from flash, cache and prefetch off and on", ti_icache);
    bench.letter('s', "the console transport's cost: interrupts and cycles per byte", ts_console);
    bench.letter('m', "the platform's own costs: the critical section, the tick, idle()", tm_costs);
    bench.letter('g', "the panic breadcrumb, no reset", tg_breadcrumb);
    bench.letter('t', "the runtime's six testable functions at every alignment (rt/rt.cpp)", tt_runtime);
    bench.letter('u', "a baud change never waits: the console under a line, then idle", tu_baud_change);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", " tick=",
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
