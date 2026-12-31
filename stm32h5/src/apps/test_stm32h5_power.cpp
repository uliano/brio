// test_stm32h5_power - THE STOPPING HALF of the STM32H5: stm32h5/pwr.hpp
// (RM0481 ch. 10, the low-power modes, the wake-up pins, the monitors) and
// stm32h5/sleep.hpp (util/power.hpp's ladder on this silicon, and the
// RTC-backed site that keeps SysTick's kernel time honest across a Stop).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE for every letter but w. The wake sources are the RTC
// (wake-up timer, binary alarm), LPTIM1 (its compare, and its PWM on PB4
// read back by EXTI line 4 through the pad's own input path) and the
// wake-up pin WKUP1 (PA0), whose edge its own pull makes - no peripheral
// can drive a wake-up pin (RM0481 table 558). A wake BY a pin's edge in
// Standby takes the pair's wires: letter w, by name, with the other board
// on `twi_peer` across PB6/PB7 and their pull-ups
// (stm32h5_pair.hpp; the pair of docs/stm32h5/README.md), PB7
// being WKUP5. No flash is written and no option byte touched.
//
// THE WALL CLOCK IS THE RTC'S BINARY COUNTER, and it has to be: SysTick
// and the DWT cycle counter stop with the core's clock in Stop, the RTC
// does not. The timed site's init() runs RTC_SSR as a 32-bit down-counter
// of the LSE undivided - a 30.5 us stopwatch through every mode - and
// every letter reads it as the wall. Kernel time is a SUBJECT here, never
// the judge.
//
// THE PRECONDITION is a board no debug session has touched since its last
// flash: DBGMCU_CR.DBG_STOP and DBG_STANDBY keep the core clocked through
// a deep sleep (stm32h5/pwr.hpp, fact 8), and bin/brio clears them after
// every flash. Letter a checks it first.
//
// THE WAY BACK from a Stop or a Standby nothing wakes is `brio flash`: the
// flash path connects with NRST held (docs/stm32h5/README.md). Letter x
// proves it; every other letter that leaves Run arms its wake source and,
// where the source is the subject, the RTC's wake-up timer behind it.
//
//   a  the block: the debug bits clear, PWR_PMCR's reset value, the mode as
//      a read of SLEEPDEEP and LPMS, the Stop price and its refusals (SRAM1
//      and SRAM3 hold the program, SRAM2 does not), the supply monitors at
//      the board's 3.3 V, the backup domain's monitors
//   b  Sleep: an RTC wake, the DWT counting through it, STOPF clear
//   c  STOP woken by the RTC's wake-up timer at SVOS3, SVOS4 and SVOS5: the
//      core's clock stood still, STOPF set, the chip back on the HSI at
//      VOS3 with PLL1 and the HSE off - and the site's resume_clock()
//      putting the board's 250 MHz back, timed
//   d  THE WAKE LATENCY of each Stop price, the HSI and the CSI as the wake
//      clock and the HSI kept running, against DS14258 table 39 - timed on
//      the RTC's binary alarm, calibrated by the same measurement in Sleep
//   e  LPTIM1's compare as the wake at SVOS3, SVOS4 and SVOS5 (table 108:
//      a wake column at SVOS3 only), the RTC's wake-up timer behind it
//   f  AN EXTI PAD: LPTIM1's PWM on PB4 read by EXTI line 4 through the
//      pad's input path, at SVOS3, SVOS4 and SVOS5, the RTC behind it
//   g  SRAM2 shut off in a Stop: a pattern lost with the bit, kept without
//   h  THE WAKE-UP PINS WITH NO WIRE: WKUP1 (PA0) made to see an edge by its
//      own pull switched while enabled - an edge, not a level - and a Stop
//      with the pin armed
//   k  a Stop through a REAL KERNEL with the plain site: the vote, a lock,
//      the deadline guard, the first event after the wake, the clock put
//      back by the manager's disarm - and the plain site's restriction
//   m  the memories' clocks stopped in Sleep (Rcc::sleep_gate()): a DMA copy
//      from the flash and one between two halves of SRAM2 started just
//      before a Sleep, exact where the memories it touches keep their
//      clock, and where one does not the hazard the verb warns of: over at
//      the wake, no error flag, the words wrong; the wake's cost on
//      SysTick; the tick, the console and the idle hook with every memory
//      gated
//   t  THE TIMED SITE: deadlines met on the wall through a Stop at SVOS5,
//      never early, the frozen span handed back to SysTick
//
//   s  (by name only) STANDBY, five legs, each a reset - so the letter
//      resumes from the TAMP backup registers (SRAM does not survive):
//      the binary alarm with the backup SRAM retained and the wake time to
//      main(), the wake-up timer with the retention off, WKUP1 held at its
//      active level, the I/O retention on PB0, and the IWDG (its early
//      interrupt in a Stop, ES0565 2.12.1, then its reset ending a Stop).
//      It starts the IWDG, which only a reset stops. Run it with
//          brio run <board> s --app test_stm32h5_power --expect="fail" --timeout 90
//   w  (by name only, the pair) STANDBY ENDED BY A WAKE-UP PIN'S EDGE: the
//      far board's twi_peer holds SDA (PB7, WKUP5) low and lets it go
//      300 ms after the command; WKUP5 armed for the rising edge, alarm B
//      at 1 s behind; resumed from the backup registers like s: the wake
//      WUF5's, main() at the release plus tWUSTBY, the peer's report. Run
//      it with the other board on twi_peer:
//          brio run <board> w --app test_stm32h5_power --expect="fail" --timeout 30
//   x  (by name only) A STOP WITH NO WAKE SOURCE: the board stays stopped
//      until `brio flash` reprograms it - the recovery path proven.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "board.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/exti.hpp"
#include "stm32h5/i2c.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/reset.hpp"
#include "stm32h5/rtc.hpp"
#include "stm32h5/sleep.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "twi_link_h5.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

using P = brio::Managed<brio::Stm32h5Platform<>>;   // managed: a power manager runs here, every vote commits
using Site = brio::Stm32h5SleepSite<SysClock>;
using TimedSite = brio::Stm32h5TimedSleepSite<P, SysClock>;

// ---------------------------------------------------------------------------
// Letter s's token lives in the TAMP backup registers: Standby powers every
// SRAM off (RM0481 table 108), and the 32 backup registers survive it.
// ---------------------------------------------------------------------------
namespace token {
constexpr uint8_t magic = 0, leg = 1, pass = 2, fail = 3, armed_at = 4, alarm_at = 5, extra = 6, extra2 = 7,
                  iwdg_state = 8, stop2_at = 9;
constexpr uint32_t magic_word = 0x48355342u;   // "H5SB"
} // namespace token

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

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

using L1 = Lptim<1>;
using PadB4 = Pin<'B', 4>;
using Line4 = ExtInt<PadB4>;
using PadB0 = Pin<'B', 0>;

constexpr double lse_us = 1e6 / 32768.0;   // one wall count

// What the handlers saw.
volatile uint32_t rtc_entries = 0;
volatile uint32_t rtc_flags = 0;
volatile uint32_t rtc_first_flags = 0;   ///< the flags of the first entry since cleared
volatile uint32_t lptim_entries = 0;
volatile uint32_t exti4_entries = 0;
volatile uint32_t iwdg_entries = 0;
volatile uint8_t first_source = 0;       ///< 1 RTC, 2 LPTIM, 3 EXTI4, 4 IWDG
bool site_owns_rtc = false;
bool kernel_running = false;
bool wall_ok = false;

/// The boot's view, taken before the clock task ran (letter s's legs).
uint32_t boot_ssr = 0, boot_edge_cycles = 0, boot_ssr_next = 0, boot_hsi_hz = 0;
uint32_t boot_flags = 0;
bool boot_sbf = false, boot_stopf = false;
uint32_t boot_wusr = 0, boot_pb0_retained = 0, boot_pb0_released = 0, boot_pmcr = 0;

void clear_sources() {
    rtc_entries = 0;
    rtc_flags = 0;
    rtc_first_flags = 0;
    lptim_entries = 0;
    exti4_entries = 0;
    iwdg_entries = 0;
    first_source = 0;
}

uint32_t wall() { return TimedSite::witness(); }
/// Elapsed wall counts from an earlier reading (a down-counter).
uint32_t wall_since(uint32_t earlier) { return earlier - wall(); }
uint32_t counts_us(uint32_t counts) { return static_cast<uint32_t>((static_cast<uint64_t>(counts) * 1'000'000u) >> 15); }

bool within(uint32_t v, uint32_t lo, uint32_t hi) { return v >= lo && v <= hi; }

/// The rate the core runs at NOW: the wake clock right after a Stop.
uint32_t core_hz_now() {
    switch (Rcc::sysclk_status()) {
        case SysclkSource::hsi: return Rcc::hsi_hz();
        case SysclkSource::csi: return 4'000'000u;
        default: return SysClock::hz;
    }
}

// =============================================================================
// One trip out of Run and back
// =============================================================================
struct Trip {
    bool armed = false;         ///< the caller's wake source set up
    uint32_t wall_counts = 0;   ///< WFI to wake, on the wall
    uint32_t cycles = 0;        ///< the DWT across the same window
    SysclkSource sws = SysclkSource::pll1;
    uint32_t wake_hz = 0;
    VoltageScale vos = VoltageScale::vos0;
    bool pll_on = true;
    bool hse_on = true;
    bool stopf = false;
    bool restored = false;
    uint32_t restore_counts = 0;
};

/// Sleep or Stop once, masked from before the WFI to after the readings.
/// `arm` sets the wake source up with its interrupt enabled, after the
/// console has drained, so that its time starts with the trip (a pending
/// line ends a WFI under PRIMASK, PM0264 2.7.2.1, and its handler runs when
/// the mask lifts). The tick is paused for the trip and the clock put back
/// before the mask lifts, so the handler and the console run at the
/// board's rate.
template <typename F>
Trip trip(PwrMode mode, const StopConfig& cfg, F arm) {
    Trip r;
    console_drain();
    clear_sources();
    r.armed = arm();
    Ticker::pause();
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    Pwr::clear_mode_flags();
    __disable_irq();
    (void)Pwr::arm(mode, cfg);
    const uint32_t s0 = wall();
    const uint32_t d0 = DWT->CYCCNT;
    __DSB();
    __WFI();
    const uint32_t d1 = DWT->CYCCNT;
    const uint32_t s1 = wall();
    r.sws = Rcc::sysclk_status();
    r.wake_hz = core_hz_now();
    r.vos = Pwr::active_scale();
    r.pll_on = (RCC->CR & RCC_CR_PLL1ON) != 0u;
    r.hse_on = (RCC->CR & RCC_CR_HSEON) != 0u;
    (void)Pwr::arm(PwrMode::sleep);
    const uint32_t s2 = wall();
    r.restored = Site::resume_clock();
    r.restore_counts = s2 - wall();
    __enable_irq();
    Ticker::resume();
    r.wall_counts = s0 - s1;
    r.cycles = d1 - d0;
    r.stopf = Pwr::stop_flag();
    return r;
}

/// The RTC's wake-up timer `counts16` periods of RTCCLK/16 (488 us) away,
/// interrupt on: the flag comes WUT to WUT + 2 periods after the enable
/// (51.6.6).
bool rtc_wake_in(uint32_t counts16) {
    Nvic::enable(Rtc::irq());
    return Rtc::set_wakeup(RtcWakeupClock::div16, counts16, true);
}

void print_trip(const char* what, const Trip& t) {
    print(serial, "  ", what, ": ", counts_us(t.wall_counts), " us on the wall, ", t.cycles,
          " DWT cycles across it; woke on ", t.sws == SysclkSource::hsi ? "the HSI" : (t.sws == SysclkSource::csi ? "the CSI" : "PLL1"),
          " at ", t.wake_hz / 1000u, " kHz, VOS", 3u - static_cast<uint32_t>(t.vos), ", PLL1 ", t.pll_on ? "on" : "off",
          ", HSE ", t.hse_on ? "on" : "off", "; STOPF ", t.stopf, "; restored ", t.restored, " in ",
          counts_us(t.restore_counts), " us", crlf);
}

// =============================================================================
// a - the block
// =============================================================================
void ta_block() {
    const bool dbg = Pwr::debug_in_stop() || Pwr::debug_in_standby();
    print(serial, "  DBGMCU_CR ", hex(static_cast<uint32_t>(DBGMCU->CR)), ", PWR_PMCR ", hex(Pwr::pmcr()), ", PMSR ",
          hex(Pwr::pmsr()), ", SCCR ", hex(Pwr::sccr()), ", VOSCR ", hex(static_cast<uint32_t>(PWR->VOSCR)), crlf);
    bench.verdict("THE PRECONDITION: DBG_STOP and DBG_STANDBY clear (bin/brio clears them after a flash)", !dbg);
    bench.verdict("the wall clock (the RTC's binary counter on the LSE) is up", wall_ok);
    // PWR_PMCR resets to 0x0000000C (10.11.1): SVOS3, LPMS 0 - read at
    // boot, before any letter wrote a Stop price.
    bench.verdict("PWR_PMCR read 0x0C at boot: SVOS3, no flash low-power, no shut-off, LPMS 0 (its reset value)",
                  boot_pmcr == 0x0000000Cu);
    bench.verdict("mode() reads Sleep with SLEEPDEEP clear", Pwr::mode() == PwrMode::sleep && !Pwr::deep_sleep());
    // The mode is the pair, read back.
    (void)Pwr::arm(PwrMode::standby);
    const PwrMode m_sb = Pwr::mode();
    (void)Pwr::arm(PwrMode::stop, StopConfig{StopScale::svos4, true, 0u});
    const PwrMode m_st = Pwr::mode();
    const StopConfig rb = Pwr::stop_config();
    (void)Pwr::arm(PwrMode::sleep);
    (void)Pwr::stop_config(StopConfig{});
    const StopConfig back = Pwr::stop_config();
    bench.verdict("stop_config(StopConfig{}) writes the reset price back (SVOS3, nothing shut off)",
                  back.scale == StopScale::svos3 && !back.flash_low_power && back.sram_off == 0u);
    bench.verdict("arm(standby) reads back Standby, arm(stop, SVOS4 + FLPS) Stop with that price",
                  m_sb == PwrMode::standby && m_st == PwrMode::stop && rb.scale == StopScale::svos4 &&
                      rb.flash_low_power && rb.sram_off == 0u);
    bench.verdict("SVOS5 without the flash's forced low-power mode is refused, nothing written",
                  !Pwr::stop_config(StopConfig{StopScale::svos5, false, 0u}) &&
                      Pwr::stop_config().scale == StopScale::svos3);
    print(serial, "  __bss_end ", hex(reinterpret_cast<uint32_t>(pwr_detail::image_bss_end)), ", __stack_top ",
          hex(reinterpret_cast<uint32_t>(pwr_detail::image_stack_top)), crlf);
    bench.verdict("a shut-off of SRAM1 (the static data) or SRAM3 (the stack's top) is refused",
                  !Pwr::shut_off_allowed(PwrSram::sram1) && !Pwr::shut_off_allowed(PwrSram::sram3) &&
                      !Pwr::stop_config(StopConfig{StopScale::svos3, false, PwrSram::sram3}));
    bench.verdict("SRAM2, which nothing of this image reaches, may be shut off",
                  Pwr::shut_off_allowed(PwrSram::sram2));
    // The supply monitors at 3.3 V: VDD above every PVD threshold (the
    // highest, 2.85 V), VDDA above every AVD threshold (2.8 V).
    bool pvd_ok = true;
    for (uint8_t l = 0; l <= 6u; ++l) {
        pvd_ok = pvd_ok && Pwr::pvd(true, static_cast<PvdLevel>(l));
        spin_us<Ruler>(100);   // the detector's settling, well under 100 us
        pvd_ok = pvd_ok && !Pwr::pvd_below();
    }
    (void)Pwr::pvd(false);
    bool avd_ok = true;
    for (uint8_t l = 0; l <= 3u; ++l) {
        Pwr::avd(true, static_cast<AvdLevel>(l));
        spin_us<Ruler>(100);
        avd_ok = avd_ok && !Pwr::avd_below();
    }
    Pwr::avd(false);
    bench.verdict("the PVD: VDD above all seven thresholds, each write landed (PVDO 0)", pvd_ok);
    bench.verdict("the AVD: VDDA above all four thresholds (AVDO 0)", avd_ok);
    // The backup domain's monitors (behind DBP, which the timed site's
    // init() left set): VBAT is VDD with VDD present (10.6.6's note).
    const bool mon = Pwr::backup_monitors(true);
    spin_us<Ruler>(1'000);
    const bool vl = Pwr::vbat_low(), vh = Pwr::vbat_high(), tl = Pwr::temperature_low(), th = Pwr::temperature_high();
    (void)Pwr::backup_monitors(false);
    print(serial, "  backup monitors: VBATL ", vl, " VBATH ", vh, " TEMPL ", tl, " TEMPH ", th, crlf);
    bench.verdict("the backup monitors on: VBAT (= VDD) inside its band, the die inside its band",
                  mon && !vl && !vh && !tl && !th);
}

// =============================================================================
// b - Sleep
// =============================================================================
void tb_sleep() {
    const Trip t = trip(PwrMode::sleep, StopConfig{}, [] { return rtc_wake_in(20u); });
    Rtc::clear_wakeup();
    print_trip("Sleep for 20 periods of RTCCLK/16", t);
    bench.verdict("the wake-up timer armed and its interrupt ended the Sleep", t.armed && rtc_entries >= 1u &&
                                                                                 (rtc_flags & RtcFlag::wakeup) != 0u);
    // 51.6.6 puts the first flag WUT .. WUT + 2 periods after the enable;
    // measured, it comes up to a third of a period later than that (21.6 ..
    // 22.3 periods for WUT = 20, docs/stm32h5/pwr.md): 20 .. 23 periods of
    // 16/32768 s, 9766 .. 11230 us.
    bench.verdict("it lasted 20 to 23 periods (9766 .. 11230 us on the wall)",
                  within(counts_us(t.wall_counts), 9'766u, 11'230u));
    // The DWT counts HCLK through a Sleep: against the wall within the two
    // crystals (110 ppm, 1.2 us here) and the wall's two counts (61 us).
    const uint32_t dwt_us = t.cycles / (SysClock::hz / 1'000'000u);
    const uint32_t wall_us = counts_us(t.wall_counts);
    bench.verdict("the core's clock ran through it: the DWT agrees with the wall within 63 us",
                  dwt_us + 63u >= wall_us && dwt_us <= wall_us + 63u);
    bench.verdict("STOPF stayed clear and PLL1 stayed the system clock", !t.stopf && t.sws == SysclkSource::pll1);
}

// =============================================================================
// c - Stop, woken by the RTC
// =============================================================================
void tc_stop() {
    struct Case {
        const char* name;
        StopConfig cfg;
    };
    const Case cases[3] = {{"Stop SVOS3", StopConfig{}},
                           {"Stop SVOS4", StopConfig{StopScale::svos4, false, 0u}},
                           {"Stop SVOS5", StopConfig{StopScale::svos5, true, 0u}}};
    for (const Case& c : cases) {
        const Trip t = trip(PwrMode::stop, c.cfg, [] { return rtc_wake_in(40u); });
        Rtc::clear_wakeup();
        print_trip(c.name, t);
        bench.verdict(c.name, ": the RTC's wake-up timer ended it, STOPF set",
                      t.armed && t.stopf && rtc_entries >= 1u && (rtc_flags & RtcFlag::wakeup) != 0u);
        // 40 .. 43 periods (letter b's band), 19531 .. 20996 us, plus the
        // wake (table 39's worst, 58.9 us at SVOS5 on the CSI): 19531 ..
        // 21055 us.
        bench.verdict(c.name, ": it lasted 40 to 43 periods (19531 .. 21055 us)",
                      within(counts_us(t.wall_counts), 19'531u, 21'055u));
        // The core's clock stood still: across 20 ms the DWT counted only
        // the instructions around the WFI at the wake clock - under 2000
        // cycles - where a Sleep counts five million.
        bench.verdict(c.name, ": the core's clock stood still (under 2000 DWT cycles for 20 ms)", t.cycles < 2'000u);
        bench.verdict(c.name, ": back on the HSI at 32 MHz, VOS3, PLL1 and the HSE off (RM0481 10.8.5, 11.4.9)",
                      t.sws == SysclkSource::hsi && t.wake_hz == 32'000'000u && t.vos == VoltageScale::vos3 &&
                          !t.pll_on && !t.hse_on);
        bench.verdict(c.name, ": resume_clock() put PLL1 back at VOS0",
                      t.restored && Rcc::sysclk_status() == SysclkSource::pll1 &&
                          Pwr::active_scale() == VoltageScale::vos0);
    }
}

// =============================================================================
// d - the wake latency
// =============================================================================
/// One latency, the X of the header's method: (A - s1 + 1) wall counts less
/// the cycles from the first reading to the next counter edge, in ns. The
/// binary alarm on SSR = A raises its flag on a known edge; the wake reads
/// the counter s1 and spins to its next edge; X = the wake's latency plus a
/// constant the same in Sleep, where the latency is 15 cycles at 250 MHz
/// (DS14258 table 39) - so a Stop's latency is X(Stop) - X(Sleep).
int32_t latency_x_ns(PwrMode mode, const StopConfig& cfg, uint32_t* wake_hz = nullptr, bool uncached = false) {
    console_drain();
    if (uncached) {
        (void)Icache::disable();   // the wake's first fetches go to the flash
    }
    clear_sources();
    Ticker::pause();
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    Nvic::enable(Rtc::irq());
    const uint32_t a = wall() - 200u;   // 6.1 ms ahead
    RtcAlarm al{};
    al.subsecond_mask = 32u;            // every bit of the 32-bit counter compared
    al.subsecond = a;
    if (!Rtc::set_alarm(RtcAlarmId::a, al, true)) {
        Ticker::resume();
        return INT32_MIN;
    }
    Pwr::clear_mode_flags();
    __disable_irq();
    (void)Pwr::arm(mode, cfg);
    __DSB();
    __WFI();
    const uint32_t s1 = RTC->SSR;
    const uint32_t c0 = DWT->CYCCNT;
    uint32_t s = s1;
    while (s == s1) {
        s = RTC->SSR;
    }
    const uint32_t c1 = DWT->CYCCNT;
    const uint32_t hz = core_hz_now();
    (void)Pwr::arm(PwrMode::sleep);
    (void)Site::resume_clock();
    __enable_irq();
    Ticker::resume();
    Rtc::clear_alarm(RtcAlarmId::a);
    if (uncached) {
        (void)Icache::enable();
    }
    if (wake_hz != nullptr) {
        *wake_hz = hz;
    }
    const int64_t counts_ns = static_cast<int64_t>(static_cast<int32_t>(a - s1) + 1) * 1'000'000'000ll / 32768;
    const int64_t spin_ns = static_cast<int64_t>(c1 - c0) * 1'000'000'000ll / hz;
    return static_cast<int32_t>(counts_ns - spin_ns);
}

/// The median of five.
int32_t median5(int32_t* v) {
    for (int i = 0; i < 5; ++i) {
        for (int j = i + 1; j < 5; ++j) {
            if (v[j] < v[i]) {
                const int32_t t = v[i];
                v[i] = v[j];
                v[j] = t;
            }
        }
    }
    return v[2];
}

void td_latency() {
    int32_t sx[5];
    for (int i = 0; i < 5; ++i) {
        sx[i] = latency_x_ns(PwrMode::sleep, StopConfig{});
    }
    const int32_t sleep_x = median5(sx);
    print(serial, "  Sleep calibration: X = ", sleep_x, " ns (five runs, median)", crlf);
    bench.verdict("the calibration ran (the binary alarm armed and woke a Sleep)", sleep_x != INT32_MIN);

    struct Case {
        const char* name;
        StopConfig cfg;
        bool csi;
        bool hsi_kept;
        bool hsi64;              ///< HSIDIV /1 before the Stop: table 39's own HSI rate
        bool uncached;           ///< the ICACHE off: the wake's fetches from the flash
        uint32_t table_max_ns;   ///< DS14258 table 39's maximum (0: no row for the case)
    };
    const Case cases[] = {
        {"SVOS3, flash normal, HSI 32", StopConfig{}, false, false, false, false, 0u},
        {"SVOS3, flash normal, HSI 64", StopConfig{}, false, false, true, false, 4'800u},
        {"SVOS3, flash normal, HSI 64, no cache", StopConfig{}, false, false, true, true, 4'800u},
        {"SVOS3, flash low-power, HSI 64", StopConfig{StopScale::svos3, true, 0u}, false, false, true, false, 11'500u},
        {"SVOS3, flash low-power, HSI 64, no cache", StopConfig{StopScale::svos3, true, 0u}, false, false, true, true, 11'500u},
        {"SVOS4, flash normal, HSI 64", StopConfig{StopScale::svos4, false, 0u}, false, false, true, false, 16'000u},
        {"SVOS4, flash low-power, HSI 64, no cache", StopConfig{StopScale::svos4, true, 0u}, false, false, true, true, 21'900u},
        {"SVOS5, flash low-power, HSI 32", StopConfig{StopScale::svos5, true, 0u}, false, false, false, false, 0u},
        {"SVOS5, flash low-power, HSI 64", StopConfig{StopScale::svos5, true, 0u}, false, false, true, false, 36'800u},
        {"SVOS5, flash low-power, HSI 64, no cache", StopConfig{StopScale::svos5, true, 0u}, false, false, true, true, 36'800u},
        {"SVOS3, flash normal, CSI", StopConfig{}, true, false, false, false, 31'000u},
        {"SVOS3, flash low-power, CSI, no cache", StopConfig{StopScale::svos3, true, 0u}, true, false, false, true, 34'200u},
        {"SVOS4, flash normal, CSI", StopConfig{StopScale::svos4, false, 0u}, true, false, false, false, 40'800u},
        {"SVOS4, flash low-power, CSI, no cache", StopConfig{StopScale::svos4, true, 0u}, true, false, false, true, 44'000u},
        {"SVOS5, flash low-power, CSI, no cache", StopConfig{StopScale::svos5, true, 0u}, true, false, false, true, 58'900u},
        {"SVOS3, flash normal, HSI 32 kept running (HSIKERON)", StopConfig{}, false, true, false, false, 0u},
    };
    bool all_ran = true, under_table = true, csi_ok = true;
    for (const Case& c : cases) {
        Rcc::stop_wake_on_csi(c.csi);
        Rcc::hsi_on_in_stop(c.hsi_kept);
        int32_t v[5];
        uint32_t hz = 0;
        for (int i = 0; i < 5; ++i) {
            if (c.hsi64) {
                (void)Rcc::hsi_divider(0);   // the HSI feeds no PLL here: HSIDIV may change (11.8.1)
            }
            v[i] = latency_x_ns(PwrMode::stop, c.cfg, &hz, c.uncached);   // resume_clock() puts /2 back
        }
        Rcc::stop_wake_on_csi(false);
        Rcc::csi_enable(false);   // a wake on the CSI sets CSION (11.8.1), and resume_clock() leaves it
        Rcc::hsi_on_in_stop(false);
        const int32_t med = median5(v);
        const int32_t lat = med - sleep_x;
        print(serial, "  ", c.name, ": ", lat, " ns (", v[0] - sleep_x, " .. ", v[4] - sleep_x, "), woke at ",
              hz / 1000u, " kHz; table 39 max ", c.table_max_ns, " ns", crlf);
        all_ran = all_ran && v[0] != INT32_MIN;
        csi_ok = csi_ok && (hz == (c.csi ? 4'000'000u : (c.hsi64 ? 64'000'000u : 32'000'000u)));
        // The bound, where table 39 has the case's row (it is characterized
        // at the HSI's 64 MHz, so the 32 MHz cases are reported, not judged):
        // the table's maximum plus the method's resolution - one turn of the
        // spin, a peripheral read at the wake clock: 8 cycles, 0.125 us at
        // 64 MHz, 2 us at the CSI's 4 MHz - and the HSI's or CSI's own
        // tolerance on a span under one count (1 %, 0.3 us).
        if (c.table_max_ns != 0u) {
            const int32_t res = c.csi ? 2'300 : 300;
            under_table = under_table && lat <= static_cast<int32_t>(c.table_max_ns) + res;
        }
    }
    bench.verdict("every price measured five times", all_ran);
    bench.verdict("the wake clock is the HSI at the rate HSIDIV gave it, or the CSI with STOPWUCK (11.4.9, table 119)",
                  csi_ok);
    bench.verdict("every latency inside DS14258 table 39's maximum and the method's resolution", under_table);
}

// =============================================================================
// e - LPTIM1's compare as the wake
// =============================================================================
bool lptim_compare_in(uint16_t counts) {
    L1::init();
    L1::kernel_clock(LptimClock::lse);
    if (!lptim_bring_up<L1>({.prescaler = LptimPrescaler::div1}, LptimFlag::cc1, 0xFFFFu,
                            LptimChannelConfig{.capture = false, .enable = false})) {
        return false;
    }
    if (!L1::set_compare(0, counts) || !L1::wait_cmp_ok(0)) {
        return false;
    }
    L1::clear_flags(LptimFlag::all);
    (void)L1::wake_line(true);
    Nvic::clear_pending(L1::irq());
    Nvic::enable(L1::irq());
    return L1::start_continuous();
}

void te_lptim() {
    struct Case {
        const char* name;
        StopConfig cfg;
    };
    const Case cases[3] = {{"SVOS3", StopConfig{}},
                           {"SVOS4", StopConfig{StopScale::svos4, false, 0u}},
                           {"SVOS5", StopConfig{StopScale::svos5, true, 0u}}};
    for (const Case& c : cases) {
        // The compare 164 counts after the start (5 ms), the RTC's wake-up
        // timer behind it at 60 periods (29.3 ms).
        const Trip t = trip(PwrMode::stop, c.cfg, [] { return lptim_compare_in(164u) && rtc_wake_in(60u); });
        const bool armed = t.armed;
        Rtc::clear_wakeup();
        Nvic::disable(L1::irq());
        (void)L1::wake_line(false);
        L1::release();
        const char* by = first_source == 2 ? "LPTIM1" : (first_source == 1 ? "the RTC" : "nothing seen");
        print(serial, "  LPTIM1 compare, ", c.name, ": woke after ", counts_us(t.wall_counts), " us by ", by,
              "; STOPF ", t.stopf, crlf);
        bench.verdict(c.name, ": the Stop happened and ended", armed && t.stopf && first_source != 0u);
        // The compare is 164 counts past the start, and the counter's first
        // count comes 4 LSE periods after CNTSTRT (measured,
        // docs/st/lptim_v2a.md): 168 counts, 5127 us, from an arm a few microseconds
        // before the WFI; plus the wake (59 us at worst) and two wall counts
        // (61 us): 5000 .. 5247 us. At SVOS4 and SVOS5 table 108 gives the
        // LPTIMs no wake column - measured, LPTIM1 on the LSE wakes the Stop
        // at all three scales (docs/stm32h5/pwr.md); this verdict pins it.
        bench.verdict(c.name, ": LPTIM1's compare ended it at its count (5000 .. 5247 us)",
                      first_source == 2u && within(counts_us(t.wall_counts), 5'000u, 5'247u));
    }
}

// =============================================================================
// f - an EXTI pad: LPTIM1's PWM on PB4, read by line 4
// =============================================================================
void tf_exti_pad() {
    constexpr PinSel ch2{'B', 4, PinFunction::af4};   // LPTIM1_CH2 (DS14258 table 15)
    struct Case {
        const char* name;
        StopConfig cfg;
    };
    const Case cases[3] = {{"SVOS3", StopConfig{}},
                           {"SVOS4", StopConfig{StopScale::svos4, false, 0u}},
                           {"SVOS5", StopConfig{StopScale::svos5, true, 0u}}};
    for (const Case& c : cases) {
        clear_sources();
        L1::init();
        L1::kernel_clock(LptimClock::lse);
        LptimPad<ch2>::claim();
        // ARR 99, duty 25: a rising edge every 100 LSE counts (3.05 ms); the
        // LPTIM raises no interrupt of its own, so line 4 is the only path.
        using Pwm = LptimPwm<L1, 1, 99>;
        bool armed = Pwm::setup();
        Pwm::duty(25);
        (void)Line4::select();
        (void)Line4::configure(ExtiSense::rising);
        (void)Line4::clear();
        (void)Line4::arm(true);
        Nvic::clear_pending(Line4::irq());
        Nvic::enable(Line4::irq());
        spin_us<Ruler>(10'000);   // the duty in force (10 ms)
        const Trip t = trip(PwrMode::stop, c.cfg, [] {
            (void)Line4::clear();
            Nvic::clear_pending(Line4::irq());
            return rtc_wake_in(40u);   // 19.5 ms behind
        });
        armed = armed && t.armed;
        Rtc::clear_wakeup();
        Nvic::disable(Line4::irq());
        Line4::release();
        L1::release();
        LptimPad<ch2>::release();
        const char* by = first_source == 3 ? "EXTI line 4" : (first_source == 1 ? "the RTC" : "nothing seen");
        print(serial, "  PB4 edge on line 4, ", c.name, ": woke after ", counts_us(t.wall_counts), " us by ", by,
              "; STOPF ", t.stopf, crlf);
        bench.verdict(c.name, ": the Stop happened and ended", armed && t.stopf && first_source != 0u);
        // The next rising edge is at most one period away: 3052 us, plus the
        // wake (59 us at worst) and two wall counts.
        bench.verdict(c.name, ": the pad's edge on line 4 ended it within one PWM period (3172 us)",
                      first_source == 3u && counts_us(t.wall_counts) <= 3'172u);
    }
}

// =============================================================================
// g - SRAM2 shut off in a Stop
// =============================================================================
volatile uint32_t* const sram2 = reinterpret_cast<volatile uint32_t*>(sram2_base);

void fill_sram2(uint32_t seed) {
    for (uint32_t i = 0; i < 1024u; ++i) {
        sram2[i] = seed ^ (i * 0x9E3779B9u);
    }
}
uint32_t sram2_mismatches(uint32_t seed) {
    uint32_t bad = 0;
    for (uint32_t i = 0; i < 1024u; ++i) {
        bad += sram2[i] != (seed ^ (i * 0x9E3779B9u)) ? 1u : 0u;
    }
    return bad;
}

void tg_sram2() {
    if (!Pwr::shut_off_allowed(PwrSram::sram2)) {
        bench.verdict("SRAM2 free in this image", false);
        return;
    }
    fill_sram2(0xA5A5F00Du);
    const Trip t = trip(PwrMode::stop, StopConfig{StopScale::svos3, false, 0u}, [] { return rtc_wake_in(10u); });
    Rtc::clear_wakeup();
    const uint32_t kept_bad = sram2_mismatches(0xA5A5F00Du);
    fill_sram2(0x5A5A0FF0u);
    const Trip t2 =
        trip(PwrMode::stop, StopConfig{StopScale::svos3, false, PwrSram::sram2}, [] { return rtc_wake_in(10u); });
    const bool armed = t.armed && t2.armed;
    Rtc::clear_wakeup();
    const uint32_t lost_bad = sram2_mismatches(0x5A5A0FF0u);
    (void)Pwr::stop_config(StopConfig{});
    print(serial, "  4 KB of SRAM2 through a Stop: ", kept_bad, " words changed with SRAM2 kept, ", lost_bad,
          " with SRAM2_48SO and SRAM2_16SO set", crlf);
    bench.verdict("both Stops happened", armed && t.stopf && t2.stopf);
    bench.verdict("SRAM2 kept: every word intact", kept_bad == 0u);
    bench.verdict("SRAM2 shut off: the content lost (more than half the words changed)", lost_bad > 512u);
}

// =============================================================================
// m - the memories' clocks stopped in Sleep
// =============================================================================
using CopyCh = DmaChannel<1, 0>;
constexpr uint32_t copy_bytes = 16'384;
static_assert(sram2_bytes == 0u || sram2_bytes >= 2u * copy_bytes);

struct SleptCopy {
    bool loaded = false;
    uint32_t left_at_wake = 0;   ///< BNDT, the first thing read after the WFI
    bool ended = false;          ///< the block over within 1 ms of the wake
    uint32_t flags = 0;
    bool tick_woke = false;      ///< the tick pending after the WFI: nothing else ended it
    uint32_t wrong = 0;          ///< destination words that are not the source's
    uint32_t first_wrong = 0;    ///< the first one's index, and what it holds
    uint32_t held = 0;
};

/// Wait, masked, for the tick's next period to begin: the pending bit
/// dropped, so that the next WFI lasts the whole period. One kernel tick is
/// lost each time; this letter reads kernel time only where it does not.
void tick_edge() {
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    while ((SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) == 0u) {
    }
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
}

/// 16 KB copied by words into SRAM2's second 16 KB, started at the top of a
/// tick's period with a Sleep right behind it, the tick its wake.
SleptCopy slept_copy(uint32_t source) {
    SleptCopy r;
    const uint32_t destination = sram2_base + copy_bytes;
    for (uint32_t i = 0; i < copy_bytes / 4u; ++i) {
        reinterpret_cast<volatile uint32_t*>(destination)[i] = 0xDEADBEEFu;
    }
    r.loaded = CopyCh::load(DmaBlock{.source = source, .destination = destination, .bytes = copy_bytes,
                                     .source_width = DmaWidth::word, .destination_width = DmaWidth::word});
    console_drain();   // the console's own interrupts would end the Sleep
    __disable_irq();
    tick_edge();
    CopyCh::enable();
    __DSB();
    __WFI();
    r.left_at_wake = CopyCh::remaining_bytes();
    r.tick_woke = (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u;
    const uint32_t c0 = CycleCounter::now();
    while (CopyCh::enabled() && CycleCounter::now() - c0 < SysClock::hz / 1000u) {
    }
    __enable_irq();
    r.ended = !CopyCh::enabled();
    r.flags = CopyCh::flags();
    for (uint32_t i = 0; i < copy_bytes / 4u; ++i) {
        const uint32_t got = reinterpret_cast<volatile uint32_t*>(destination)[i];
        if (got != reinterpret_cast<volatile uint32_t*>(source)[i]) {
            if (r.wrong == 0u) {
                r.first_wrong = i;
                r.held = got;
            }
            ++r.wrong;
        }
    }
    (void)CopyCh::reset();
    return r;
}

struct WakeCost {
    uint32_t lo = UINT32_MAX;
    uint32_t hi = 0;
    bool tick_woke = true;
};
/// Cycles from SysTick's wrap to the first load after the WFI, 64 sleeps.
WakeCost wake_cost() {
    WakeCost w;
    console_drain();
    for (uint32_t i = 0; i < 64u; ++i) {
        __disable_irq();
        tick_edge();
        __DSB();
        __WFI();
        const uint32_t v = SysTick->LOAD - SysTick->VAL;
        w.tick_woke = w.tick_woke && (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u;
        __enable_irq();
        w.lo = v < w.lo ? v : w.lo;
        w.hi = v > w.hi ? v : w.hi;
    }
    return w;
}

void tm_sleep_gate() {
    const bool reset_none = Rcc::sleep_gate() == SleepGate::none;
    Dma<1>::init();
    for (uint32_t i = 0; i < copy_bytes / 4u; ++i) {
        reinterpret_cast<volatile uint32_t*>(sram2_base)[i] = 0xC3A50F1Eu ^ (i * 0x9E3779B9u);
    }
    constexpr struct {
        SleepGate gate;
        const char* name;
        bool flash_clocked, sram_clocked;
    } cases[] = {{SleepGate::none, "none", true, true},
                 {SleepGate::flash, "flash", false, true},
                 {SleepGate::memories, "memories", false, false}};
    bool read_back = true;
    WakeCost costs[3];
    uint8_t n = 0;
    for (const auto& c : cases) {
        Rcc::sleep_gate(c.gate);
        read_back = read_back && Rcc::sleep_gate() == c.gate;
        const SleptCopy from_flash = slept_copy(FLASH_BASE_NS);
        const SleptCopy from_sram = slept_copy(sram2_base);
        costs[n] = wake_cost();
        Rcc::sleep_gate(SleepGate::none);
        print(serial, "  gate ", c.name, ": left at the wake, of ", copy_bytes, ": flash to SRAM2 ",
              from_flash.left_at_wake, " (flags ", hex(from_flash.flags), "), SRAM2 to SRAM2 ", from_sram.left_at_wake,
              " (flags ", hex(from_sram.flags), "); the wake ", costs[n].lo, " .. ", costs[n].hi, " cycles", crlf);
        print(serial, "    wrong words: flash ", from_flash.wrong, " (first at ", from_flash.first_wrong, ", holding ",
              hex(from_flash.held), "), SRAM2 ", from_sram.wrong, " (first at ", from_sram.first_wrong, ", holding ",
              hex(from_sram.held), ")", crlf);
        bench.verdict(c.name, ": the tick alone ended every Sleep",
                      from_flash.tick_woke && from_sram.tick_woke && costs[n].tick_woke);
        // Exact, or the silent corruption: complete at the wake either way
        // (16 KB at 2 bytes a cycle are 8200 of the period's 250000), no error flag either
        // way, and more than half the words wrong where a clock was stopped
        // (a stale word may equal the right one, as an erased flash's do).
        const auto as_told = [](const SleptCopy& s, bool clocked) {
            const bool over = s.loaded && s.left_at_wake == 0u && s.ended && (s.flags & DmaFlag::complete) != 0u &&
                              (s.flags & ~(DmaFlag::complete | DmaFlag::half)) == 0u;
            return over && (clocked ? s.wrong == 0u : s.wrong > copy_bytes / 8u);
        };
        bench.verdict(c.name, c.flash_clocked ? ": the copy from the flash over at the wake, every word right"
                                              : ": THE HAZARD, the copy from the flash over, no error, its words wrong",
                      as_told(from_flash, c.flash_clocked));
        bench.verdict(c.name, c.sram_clocked ? ": the copy inside SRAM2 over at the wake, every word right"
                                             : ": THE HAZARD, the copy inside SRAM2 over, no error, its words wrong",
                      as_told(from_sram, c.sram_clocked));
        ++n;
    }
    bench.verdict("none out of reset, and each choice read back", reset_none && read_back);
    // Between two sleeps of one instruction path the clock tree is all that
    // differs, and the count is exact to the cycle: the gates cost nothing
    // or they show.
    bench.verdict("the wake costs the same cycles whatever the choice",
                  costs[1].hi == costs[0].hi && costs[2].hi == costs[0].hi);

    // The kernel's own idle for 100 ticks with every memory gated, a line
    // on its way out by the interrupt transmitter meanwhile.
    console_drain();
    Rcc::sleep_gate(SleepGate::memories);
    for (const uint32_t t = Ticker::ticks(); Ticker::ticks() == t;) {
    }
    const uint32_t t0 = Ticker::ticks();
    const uint32_t w0 = wall();
    print(serial, "  0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz", crlf);
    uint32_t sleeps = 0;
    while (Ticker::ticks() - t0 < 100u) {
        __disable_irq();
        P::idle();
        ++sleeps;
    }
    const uint32_t span = wall_since(w0);
    const bool line_out = Serial::tx_idle();
    Rcc::sleep_gate(SleepGate::none);
    print(serial, "  100 ticks in ", span, " wall counts, ", sleeps, " sleeps", crlf);
    // 100 ms are 3276.8 counts: the wall's own count at each end, and the
    // two crystals' 110 ppm (0.4).
    bench.verdict("memories: 100 ticks of the kernel's idle last 100 ms on the wall (3275 .. 3279 counts)",
                  within(span, 3'275u, 3'279u));
    bench.verdict("memories: the core slept (100 sleeps or more) and the line left whole meanwhile",
                  sleeps >= 100u && line_out);
}

// =============================================================================
// h - the wake-up pins, with no wire
// =============================================================================
/// PWR_WUCR's pull field of pin 1 rewritten while the pin stays enabled,
/// with no flag clear after it: the suite's instrument for an edge the pad's
/// own pull makes (Pwr::wakeup_pin() clears the flag after every enable, by
/// 10.11.17's note).
void wkup1_pull(WakeupPull p) {
    PWR->WUCR = (PWR->WUCR & ~(3u << 16)) | (static_cast<uint32_t>(p) << 16);
}

void th_wakeup_pins() {
    // RM0481 table 558: PC13 is the wake-up pin only while the RTC and TAMP
    // drive nothing on it, and the other wake-up pads are inputs once
    // enabled - no peripheral of this board can drive a wake-up pin, so the
    // pad's edge here is made by the pin's own pull (WUPPUPD), switched from
    // down to up while the pin is enabled. WKUP1 is PA0.
    Pwr::clear_wakeup_flags();
    const bool en = Pwr::wakeup_pin<1>(true, false, WakeupPull::down);
    spin_us<Ruler>(100);
    const bool f_low = Pwr::wakeup_flag(1);
    wkup1_pull(WakeupPull::up);
    spin_us<Ruler>(100);   // 40 kOhm against a few pF: microseconds
    const bool f_edge = Pwr::wakeup_flag(1);
    Pwr::clear_wakeup_flags();
    spin_us<Ruler>(100);
    const bool f_level = Pwr::wakeup_flag(1);
    print(serial, "  WKUP1 (PA0) in Run: pulled down ", f_low, ", pulled up ", f_edge, ", cleared with the pad held high ",
          f_level, crlf);
    bench.verdict("WKUP1 enabled with its pull-down: no flag (the pad low)", en && !f_low);
    bench.verdict("the pull switched to up while enabled: WUF1 set (the pin's edge detector runs in Run)", f_edge);
    bench.verdict("cleared with the pad held high: WUF1 stays clear (an edge, not a level)", !f_level);
    // In a Stop: the pin armed at its idle level (pull-down), the RTC's
    // wake-up timer behind - a wake-up pin has no EXTI line (table 157) and
    // nothing can make its edge during the Stop, so the RTC must end it, and
    // the pin must not hold the Stop off.
    wkup1_pull(WakeupPull::down);
    spin_us<Ruler>(100);
    Pwr::clear_wakeup_flags();
    const Trip t = trip(PwrMode::stop, StopConfig{}, [] { return rtc_wake_in(20u); });
    Rtc::clear_wakeup();
    (void)Pwr::wakeup_pin<1>(false);
    Pwr::clear_wakeup_flags();
    print(serial, "  a Stop with WKUP1 armed: ", counts_us(t.wall_counts), " us, ended by ",
          first_source == 1 ? "the RTC" : "?", crlf);
    bench.verdict("a Stop with a wake-up pin armed is entered and ended by the RTC at its time (9766 .. 11289 us)",
                  t.armed && t.stopf && first_source == 1u && within(counts_us(t.wall_counts), 9'766u, 11'289u));
}

// =============================================================================
// k and t - a Stop through a real kernel
// =============================================================================
struct Blip {};
struct Woke {};

bool timed_round = false;

struct Probe : Fsm<Probe, SleepVote, PrepareSleep, Resume, Blip, Woke> {
    static inline EventQueue<Event, 8, P> queue;
    static inline TimeEvent<P, Probe, Blip> deadline{Blip{}};

    static inline uint16_t blips = 0;
    static inline uint16_t woke = 0;
    static inline uint16_t wakes = 0;
    static inline uint16_t votes = 0;
    static inline uint16_t asked = 0;
    static inline bool last_ok = false;
    static inline bool refuse = false;
    static inline uint32_t blip_wall = 0;
    static inline SleepDepth last_report = SleepDepth::none;
    static inline SleepDepth last_asked = SleepDepth::none;

    static void clear() {
        blips = woke = wakes = votes = asked = 0;
        last_ok = false;
        refuse = false;
        blip_wall = 0;
        last_report = SleepDepth::none;
        last_asked = SleepDepth::none;
    }
    static void init() { start(&only); }
    static Status only(const Event& e);
};

using PlainManager = PowerManager<P, Site, PowerConfig{}, Probe>;
using TimedManager = PowerManager<P, TimedSite, PowerConfig{}, Probe>;
using PlainKernel = Tenuto<P, Probe, PlainManager>;
using TimedKernel = Tenuto<P, Probe, TimedManager>;

void answer_manager() {
    if (timed_round) {
        post<TimedManager>(SleepRequested{SleepDepth::none, reply_to<Probe, SleepVote>()});
    } else {
        post<PlainManager>(SleepRequested{SleepDepth::none, reply_to<Probe, SleepVote>()});
    }
}

Probe::Status Probe::only(const Event& e) {
    return match(e,
        [](Entry) { return handled(); },
        [](Exit) { return handled(); },
        [](SleepVote v) {
            ++votes;
            last_ok = v.ok;
            return handled();
        },
        [](const PrepareSleep& p) {
            ++asked;
            last_asked = p.depth;
            p.reply.send(SleepVote{!refuse});
            return handled();
        },
        [](Resume w) {
            ++wakes;
            last_report = w.was;
            return handled();
        },
        [](Woke) {
            // The model's convention, load-bearing with a Stop: a wake path
            // with nothing to say says it with SleepRequested{none}, or the
            // manager never disarms and the clock and the tick stay down.
            ++woke;
            answer_manager();
            return handled();
        },
        [](Blip) {
            ++blips;
            blip_wall = wall();
            answer_manager();
            return handled();
        });
}

template <class K>
void pump_until_blip(uint32_t guard_ms) {
    const uint32_t w0 = wall();
    while (Probe::blips == 0u && counts_us(wall_since(w0)) / 1000u < guard_ms) {
        TimeEvents<P>::process();
        if (!K::step()) {
            K::idle_if_empty();
        }
    }
    while (K::step()) {
    }
}

/// Wait for a fresh tick edge, so a deadline armed now is whole ticks away.
void at_tick_edge() {
    const uint32_t t = Ticker::ticks();
    while (Ticker::ticks() == t) {
    }
}

void tk_kernel_plain() {
    site_owns_rtc = false;
    timed_round = false;
    PlainKernel::init_all();
    Probe::clear();
    // The vote, refused.
    Probe::refuse = true;
    post<PlainManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    for (uint8_t i = 0; i < 8u && PlainKernel::step(); ++i) {
    }
    bench.verdict("ONE not-ok ends the round: nothing armed, the requester told",
                  Probe::asked == 1u && Probe::votes == 1u && !Probe::last_ok && Site::armed() == SleepDepth::none);
    // A standing lock clamps the depth.
    Probe::clear();
    {
        PowerLock lock = PlainManager::restrict(SleepDepth::light);
        post<PlainManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
        for (uint8_t i = 0; i < 8u && PlainKernel::step(); ++i) {
        }
        bench.verdict("a lock at light clamps a deep request; light is Sleep, armed with no vote, armed() reads none",
                      Probe::asked == 0u && Probe::last_ok && Site::armed() == SleepDepth::none);
    }
    post<PlainManager>(SleepRequested{SleepDepth::none, reply_to<Probe, SleepVote>()});
    while (PlainKernel::step()) {
    }
    // armed() for each rung, as a read of the silicon.
    (void)Site::arm(SleepDepth::standby);
    const SleepDepth a_st = Site::armed();
    const StopConfig p_st = Pwr::stop_config();
    (void)Site::arm(SleepDepth::deep);
    const SleepDepth a_dp = Site::armed();
    const StopConfig p_dp = Pwr::stop_config();
    (void)Pwr::arm(PwrMode::standby);
    const SleepDepth a_sb = Site::armed();
    Site::disarm();
    bench.verdict("armed() reads standby for SVOS3, deep for SVOS5 + flash low-power, deep for a hand-armed Standby",
                  a_st == SleepDepth::standby && p_st.scale == StopScale::svos3 && a_dp == SleepDepth::deep &&
                      p_dp.scale == StopScale::svos5 && p_dp.flash_low_power && a_sb == SleepDepth::deep);
    bench.verdict("and disarm() takes LPMS and SLEEPDEEP down (Standby enforced off the ladder)",
                  Pwr::mode() == PwrMode::sleep);
    // The deadline guard.
    Probe::clear();
    PlainKernel::init_all();
    Probe::deadline.arm(1u);
    post<PlainManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    for (uint8_t i = 0; i < 8u && PlainKernel::step(); ++i) {
    }
    const bool guarded = Probe::asked == 0u && !Probe::last_ok;
    Probe::deadline.disarm();
    bench.verdict("a deadline nearer than min_deep_ticks refuses a deep round before anyone is asked", guarded);
    // The round through a real Stop: the RTC's wake-up timer 250 ms out (the
    // application's own wake), a 500 ms event the plain site cannot see.
    PlainKernel::init_all();
    Probe::clear();
    kernel_running = true;
    (void)rtc_wake_in(512u);   // 250 ms
    console_drain();
    at_tick_edge();
    const uint32_t w0 = wall();
    const uint32_t k0 = Ticker::millis();
    Probe::deadline.arm(500u);
    post<PlainManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    pump_until_blip<PlainKernel>(3000u);
    kernel_running = false;
    Rtc::clear_wakeup();
    const uint32_t to_blip = counts_us(w0 - Probe::blip_wall) / 1000u;
    const uint32_t kernel_ms = Ticker::millis() - k0;
    print(serial, "  the round: ", Probe::votes, " vote(s), ", Probe::wakes, " Resume(s) at depth ",
          static_cast<uint32_t>(Probe::last_report), "; a 500 ms event matured after ", to_blip, " ms of wall and ",
          kernel_ms, " ms of kernel tick", crlf);
    bench.verdict("the round armed the deep rung and the Resume carried it",
                  Probe::votes >= 1u && Probe::last_ok && Probe::last_report == SleepDepth::deep);
    bench.verdict("the first event after the wake ended the round; the manager disarmed",
                  Probe::woke >= 1u && Probe::wakes >= 1u && Site::armed() == SleepDepth::none);
    bench.verdict("the disarm put the clock back (PLL1 at VOS0) and the tick runs",
                  Rcc::sysclk_status() == SysclkSource::pll1 && Pwr::active_scale() == VoltageScale::vos0 &&
                      (SysTick->CTRL & SysTick_CTRL_TICKINT_Msk) != 0u);
    bench.verdict("the deadline was met in KERNEL time", Probe::blips == 1u && kernel_ms >= 500u);
    // The Stop is 250 ms of wall the tick never counted: the event matures
    // about 250 ms late (the plain site's honest restriction).
    bench.verdict("BUT LATE ON THE WALL by about the Stop (over 700 ms)", to_blip > 700u);
}

void tt_timed_site() {
    site_owns_rtc = true;
    timed_round = true;
    kernel_running = true;
    bench.verdict("the timed site is up (init() at boot)", TimedSite::ready());
    if (!TimedSite::ready()) {
        kernel_running = false;
        site_owns_rtc = false;
        timed_round = false;
        return;
    }
    // The alarm's arithmetic before any sleep: 500 ticks = 16384 counts =
    // 1024 periods of RTCCLK/16.
    TimedKernel::init_all();
    Probe::clear();
    Probe::deadline.arm(500u);
    const bool armed = TimedSite::arm(SleepDepth::deep);
    const uint32_t reload = TimedSite::last_reload();
    const bool fast = TimedSite::last_alarm_was_fast();
    TimedSite::disarm();
    Probe::deadline.disarm();
    bench.verdict("a 500-tick deadline places the wake-up timer at 1024 periods of RTCCLK/16",
                  armed && fast && reload == 1024u);
    Probe::deadline.arm(40'000u);   // 40 s: past the fast clock's 32 s
    (void)TimedSite::arm(SleepDepth::deep);
    const uint32_t reload_slow = TimedSite::last_reload();
    const bool fast_slow = TimedSite::last_alarm_was_fast();
    TimedSite::disarm();
    Probe::deadline.disarm();
    bench.verdict("a 40 s deadline goes to the one-second clock, rounded up (40)", !fast_slow && reload_slow == 40u);
    const bool napless = TimedSite::arm(SleepDepth::deep);
    const bool no_alarm = !TimedSite::alarm_armed();
    TimedSite::disarm();
    bench.verdict("a deadline-less round places no alarm, and never slept advances nothing",
                  napless && no_alarm && TimedSite::last_advance() <= 1u);

    // The round trip: 500 ms through a Stop at SVOS5.
    TimedKernel::init_all();
    Probe::clear();
    console_drain();
    at_tick_edge();
    const uint32_t w0 = wall();
    const uint32_t k0 = Ticker::millis();
    Probe::deadline.arm(500u);
    post<TimedManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
    pump_until_blip<TimedKernel>(3000u);
    const uint32_t to_blip_us = counts_us(w0 - Probe::blip_wall);
    const uint32_t kernel_ms = Ticker::millis() - k0;
    print(serial, "  a 500 ms event through a Stop at SVOS5 matured after ", to_blip_us, " us of wall (", kernel_ms,
          " ms of kernel tick); the resync put back ", TimedSite::last_advance(), " ticks", crlf);
    // The band: the deadline is armed on a tick edge, so 500 ticks are
    // 500 ms of the 250 MHz crystal's tick (110 ppm against the LSE: 55 us);
    // the alarm asks ceil(500 x 32768 / 1000 / 16) = 1024 periods and comes
    // up to 2.3 periods after them (letter b's band: 1.12 ms), its enable
    // after the arm; the resync converts one count less, so the event
    // matures up to one tick after the alarm on SysTick; and the clock's
    // restore comes first (DS14258 gives the HSE 2 ms typical, letter c
    // measures 0.4): 500 ms less the tick's 55 us .. 500 + 1.12 + 1 + 2 +
    // a margin of 0.88: 499.95 .. 505 ms.
    bench.verdict("THE EVENT MATURED THROUGH THE STOP ON THE WALL (499 950 .. 505 000 us)",
                  Probe::blips == 1u && within(to_blip_us, 499'950u, 505'000u));
    // The tick stood still from the arm to the resync: the Stop (1024 to
    // 1026.3 periods of RTCCLK/16, letter b's band: 500 .. 501.1 ms), the
    // wake and the clock's restore (0.4 ms, letter c), the microseconds
    // between the arm and the WFI - under 502 ms, converted down: 400 ..
    // 502 ticks (and more than 400: a Stop happened).
    bench.verdict("the sleep was real: the resync handed back the Stop's ticks (400 .. 502)",
                  TimedSite::last_advance() > 400u && TimedSite::last_advance() <= 502u);
    bench.verdict("and the round closed by the convention, the clock back",
                  Probe::wakes >= 1u && TimedSite::armed() == SleepDepth::none &&
                      Rcc::sysclk_status() == SysclkSource::pll1);
    // Never early, repeated: kernel time against the wall over ten rounds.
    constexpr uint16_t repeats = 10;
    constexpr uint32_t nominal = 150;
    uint16_t on_time = 0;
    uint32_t lo = 0xFFFFFFFFu, hi = 0;
    const uint32_t wall_start = wall();
    const uint32_t kernel_start = Ticker::millis();
    for (uint16_t i = 0; i < repeats; ++i) {
        TimedKernel::init_all();
        Probe::clear();
        console_drain();
        at_tick_edge();
        const uint32_t a = wall();
        Probe::deadline.arm(nominal);
        post<TimedManager>(SleepRequested{SleepDepth::deep, reply_to<Probe, SleepVote>()});
        pump_until_blip<TimedKernel>(1000u);
        if (Probe::blips != 1u) {
            continue;
        }
        const uint32_t us = counts_us(a - Probe::blip_wall);
        lo = us < lo ? us : lo;
        hi = us > hi ? us : hi;
        // The same band at 150 ms: 149.983 .. 155 ms.
        on_time += within(us, 149'983u, 155'000u) ? 1u : 0u;
    }
    const uint32_t wall_ms_total = counts_us(wall_since(wall_start)) / 1000u;
    const uint32_t kernel_ms_total = Ticker::millis() - kernel_start;
    print(serial, "  ", repeats, " rounds of ", nominal, " ms through a Stop: ", lo, " .. ", hi,
          " us of wall; over the rounds kernel time ", kernel_ms_total, " ms against ", wall_ms_total,
          " ms of wall", crlf);
    bench.verdict("every one of ten rounds matured inside the band, none early", on_time == repeats && lo >= 149'983u);
    // Across the rounds kernel time trails the wall by at most a tick a
    // round (the resync's one count less, its floor) and the console's
    // drains count on both: kernel <= wall + 1, kernel >= wall - 11.
    bench.verdict("kernel time kept the wall across ten Stops (within a tick a round, never ahead)",
                  kernel_ms_total <= wall_ms_total + 1u && kernel_ms_total + 11u >= wall_ms_total);
    kernel_running = false;
    site_owns_rtc = false;
    timed_round = false;
    (void)Site::arm(SleepDepth::none);
    Ticker::resume();
}

// =============================================================================
// s - Standby, by name: five legs, each a reset
// =============================================================================
void save(uint8_t i, uint32_t v) { (void)Tamp::backup(i, v); }
uint32_t load(uint8_t i) { return Tamp::backup(i); }

void bkpsram_fill(uint32_t seed) {
    for (uint32_t i = 0; i < 256u; ++i) {
        (void)BackupSram::word(i, seed ^ (i * 0x01000193u));
    }
}
uint32_t bkpsram_mismatches(uint32_t seed) {
    uint32_t bad = 0;
    for (uint32_t i = 0; i < 256u; ++i) {
        bad += BackupSram::word(i) != (seed ^ (i * 0x01000193u)) ? 1u : 0u;
    }
    return bad;
}

/// Save the tally and the leg, drain, and enter Standby. Never returns: a
/// Standby that does not happen (its entry refused) falls into a spin, and
/// the letter's next boot never comes - the run times out.
[[noreturn]] void standby_leg(uint8_t leg) {
    save(token::pass, bench.passed());
    save(token::fail, bench.failed());
    save(token::leg, leg);
    save(token::magic, token::magic_word);
    save(token::armed_at, wall());
    print(serial, "  -> Standby (leg ", leg, ")", crlf);
    bench.deliberate_leg("a Standby whose wake is a boot");
    console_drain();
    Ticker::pause();
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    __disable_irq();
    Pwr::enter(PwrMode::standby);
    for (;;) {
    }
}

void leg1() {
    // The binary alarm 100 ms out, the backup SRAM retained.
    BackupSram::clock(true);
    const bool ret = BackupSram::retention(true);
    bkpsram_fill(0x0BADF00Du);
    save(token::extra, ret ? 1u : 0u);
    RtcAlarm al{};
    al.subsecond_mask = 32u;
    al.subsecond = wall() - 3277u;   // 100 ms
    save(token::alarm_at, al.subsecond);
    (void)Rtc::set_alarm(RtcAlarmId::a, al, true);
    standby_leg(1);
}

void leg2() {
    // The wake-up timer 100 ms out, the retention OFF.
    BackupSram::clock(true);
    const bool off = BackupSram::retention(false);
    bkpsram_fill(0x600DCAFEu);
    save(token::extra, off ? 1u : 0u);
    (void)Rtc::set_wakeup(RtcWakeupClock::div16, 205u, true);   // 100 ms
    standby_leg(2);
}

void leg3() {
    // WKUP1 (PA0) armed for a rising edge with its pull-UP holding the pad
    // high, its flag cleared after the enable (10.11.17's note): Standby is
    // entered with the pin already at its active level - whether that wakes
    // it (a level) or not (an edge) is the question; alarm B at 1 s behind.
    (void)Pwr::wakeup_pin<1>(true, false, WakeupPull::up);
    RtcAlarm b{};
    b.subsecond_mask = 32u;
    b.subsecond = wall() - 32768u;   // 1 s
    (void)Rtc::set_alarm(RtcAlarmId::b, b, true);
    standby_leg(3);
}

void leg4() {
    // PB0 driven high into a Standby with IORETEN; the wake-up timer 50 ms.
    PadB0::output();
    PadB0::set();
    Pwr::io_retention(true);
    (void)Rtc::set_wakeup(RtcWakeupClock::div16, 103u, true);
    standby_leg(4);
}

void leg5() {
    // The IWDG on the LSI at /8 (about 4 kHz): reload 1200 (about 300 ms),
    // the early interrupt at counter 599 (EWIT 600: about 150 ms). Three
    // steps, the last of them ended by the IWDG's reset:
    //  1. awake: the early flag timed from the arm - the configuration in
    //     force before anything is concluded from a Stop;
    //  2. a refresh, 1 ms awake for it to cross (49.4: a refresh crosses in
    //     at most 2 LSI periods plus a prescaled one), then a Stop with the
    //     RTC's wake-up timer at 220 ms - ES0565 2.12.1 says the early
    //     interrupt at 150 ms does not end it; EWIF standing at the wake says
    //     the counter ran through the Stop;
    //  3. a refresh and AT ONCE a Stop with the RTC 1 to 3 s away: the reset
    //     ends the Stop 300 ms after that refresh if the refresh crossed with
    //     the bus clock stopping under it, 79 ms after it if it was lost (the
    //     counter then still at step 2's remainder).
    save(token::extra2, FLASH->OPTSR_CUR);
    const bool armed = Iwdg::arm(IwdgConfig{.prescaler = IwdgPrescaler::div8, .reload = 1200, .window = 0x0FFF,
                                            .early_wakeup = 600});
    const uint32_t a0 = wall();
    while (!Iwdg::flag() && counts_us(a0 - wall()) < 1'200'000u) {
    }
    const uint32_t ewi_run_us = counts_us(a0 - wall());
    Iwdg::acknowledge();
    save(token::iwdg_state, (armed ? 0x80000000u : 0u) | (ewi_run_us & 0xFFFFFFu));
    // Step 2.
    Iwdg::refresh();
    spin_us<Ruler>(1'000);
    uint32_t r2 = 0;
    const Trip t = trip(PwrMode::stop, StopConfig{}, [&r2] {
        r2 = wall();
        return rtc_wake_in(451u);   // 220 ms
    });
    const bool ewif = Iwdg::flag();
    Rtc::clear_wakeup();
    save(token::extra, (ewif ? 0x80000000u : 0u) | (static_cast<uint32_t>(first_source) << 24) |
                           (counts_us(t.wall_counts) & 0xFFFFFFu));
    // Step 3.
    save(token::pass, bench.passed());
    save(token::fail, bench.failed());
    save(token::leg, 5);
    save(token::magic, token::magic_word);
    (void)Rtc::set_wakeup(RtcWakeupClock::ck_spre, 1u, true);   // 1 .. 3 s
    bench.deliberate_leg("an IWDG reset in a Stop");
    console_drain();
    Ticker::pause();
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    __disable_irq();
    (void)Pwr::arm(PwrMode::stop, StopConfig{});
    const uint32_t r3 = wall();
    save(token::armed_at, r3);
    Iwdg::refresh();
    __DSB();
    __WFI();
    // The RTC woke it: the reset did not come in the Stop. Mark and wait.
    save(token::stop2_at, 0xFFFFFFFFu);
    for (;;) {
    }
}

void ts_standby() {
    bench.verdict("the wall clock is up", wall_ok);
    Pwr::clear_mode_flags();
    Pwr::clear_wakeup_flags();
    leg1();
}

/// Whether this boot may resume leg `leg` of letter s. Legs 1 to 4 bank
/// in the TAMP backup registers a Standby keeps, and resume on that token
/// and on the wake the manual documents: PWR_PMSR.SBF, "set by hardware
/// and cleared only by a POR or by setting the CSSF bit" (RM0481
/// 10.11.4), cleared before every leg - so it stands only after a Standby
/// entered since, which no programmer's reset is. That gate is why the
/// resumed half of those legs gives no verdict on SBF: it could not fail,
/// and the judge's rule on a leg no boot resumed - the run fails - is that
/// check. Leg 5 keeps the SRAM (an IWDG reset), and resumes on the letter
/// record alone (TestBench::resumes(); a flash ends a declared leg,
/// cmake/end_legs.tcl), so its verdict on IWDGRSTF can fail.
bool resumable(uint8_t leg) {
    if (leg == 5u) {
        return bench.resumes('s');
    }
    return boot_sbf;
}

void ts_resume() {
    const uint8_t leg = static_cast<uint8_t>(load(token::leg));
    bench.resume_letter('s', static_cast<uint16_t>(load(token::pass)), static_cast<uint16_t>(load(token::fail)));
    save(token::magic, 0u);
    print(serial, crlf, "s (continued after the wake from leg ", leg, "): SBF ", boot_sbf, ", STOPF ", boot_stopf,
          ", RCC_RSR ", hex(boot_flags), ", WUSR ", hex(boot_wusr), ", HSI at boot ", boot_hsi_hz / 1000u, " kHz", crlf);
    const uint32_t armed_at = load(token::armed_at);
    const uint32_t since_arm_us = counts_us(armed_at - boot_ssr);
    if (leg == 1) {
        // The latency from the alarm's edge to main(): (A - s + 1) counts
        // less the boot's spin to the next edge (at the HSI's 32 MHz).
        const uint32_t a = load(token::alarm_at);
        const int64_t ns = static_cast<int64_t>(static_cast<int32_t>(a - boot_ssr) + 1) * 1'000'000'000ll / 32768 -
                           static_cast<int64_t>(boot_edge_cycles) * 1'000'000'000ll / 32'000'000;
        const uint32_t bad = bkpsram_mismatches(0x0BADF00Du);
        print(serial, "  the binary alarm to main(): ", static_cast<int32_t>(ns / 1000), " us (DS14258 table 39: tWUSTBY ",
              "506 us typical, 653.6 max, then the boot); backup SRAM retained: ", bad, " of 256 words changed", crlf);
        bench.verdict("leg 1: the wake from Standby was a reset (STOPF clear: any reset clears it, 10.11.4)",
                      !boot_stopf);
        bench.verdict("leg 1: the retention regulator came up (BRRDY) and the backup SRAM survived intact",
                      load(token::extra) == 1u && bad == 0u);
        // That the backup registers survived is no verdict: this boot
        // resumed on the token they hold (resumable()).
        // tWUSTBY max 653.6 us, plus the crt (a few thousand cycles at
        // 32 MHz: copying .data, zeroing .bss - under 300 us here) and the
        // method's resolution: 0 .. 1000 us.
        bench.verdict("leg 1: the alarm reached main() within tWUSTBY's maximum and the crt (0 .. 1000 us)",
                      ns > 0 && ns < 1'000'000);
        Pwr::clear_mode_flags();
        leg2();
    }
    if (leg == 2) {
        const uint32_t bad = bkpsram_mismatches(0x600DCAFEu);
        print(serial, "  the wake-up timer after ", since_arm_us, " us; backup SRAM without retention: ", bad,
              " of 256 words changed", crlf);
        bench.verdict("leg 2: Standby again, woken by the wake-up timer (100 .. 102 ms after the arm)",
                      within(since_arm_us, 99'000u, 103'000u));
        bench.verdict("leg 2: the backup SRAM with BREN clear lost its content (10.11.7)",
                      load(token::extra) == 1u && bad > 128u);
        Pwr::clear_mode_flags();
        leg3();
    }
    if (leg == 3) {
        print(serial, "  woke ", since_arm_us, " us after the arm; WUF1 ", boot_wusr & 1u, crlf);
        bench.verdict("leg 3: a wake-up pin held at its active level does not wake a Standby - an edge does, and alarm B "
                      "at 1 s ended it (995 .. 1005 ms)",
                      (boot_wusr & 1u) == 0u && within(since_arm_us, 995'000u, 1'005'000u));
        Rtc::clear_alarm(RtcAlarmId::b);
        (void)Pwr::wakeup_pin<1>(false);
        Pwr::clear_wakeup_flags();
        Pwr::clear_mode_flags();
        leg4();
    }
    if (leg == 4) {
        print(serial, "  PB0 after the wake: ", boot_pb0_retained, " with IORETEN held, ", boot_pb0_released,
              " once released with a pull-down", crlf);
        bench.verdict("leg 4: PB0's high level held through Standby by the retention (reads 1)", boot_pb0_retained == 1u);
        bench.verdict("leg 4: IORETEN released, the pad follows its own pull-down (reads 0)", boot_pb0_released == 0u);
        Pwr::clear_mode_flags();
        leg5();
    }
    if (leg == 5) {
        const uint32_t st = load(token::iwdg_state);
        const uint32_t e = load(token::extra);
        const uint32_t optsr = load(token::extra2);
        const bool ewif = (e & 0x80000000u) != 0u;
        const uint8_t src = static_cast<uint8_t>((e >> 24) & 0x7Fu);
        const uint32_t stop1_us = e & 0xFFFFFFu;
        const bool rtc_woke = load(token::stop2_at) == 0xFFFFFFFFu;
        print(serial, "  armed ", st >> 31, "; the early flag awake after ", st & 0xFFFFFFu, " us; the Stop after a refresh ",
              "ended at ", stop1_us, " us by ", src == 1 ? "the RTC" : (src == 4 ? "the IWDG" : "?"), ", EWIF standing ",
              ewif, "; the reset ", since_arm_us, " us after the last refresh", rtc_woke ? " (the RTC woke that Stop)" : "",
              "; FLASH_OPTSR_CUR ", hex(optsr), " (IWDG_STOP ", (optsr >> 20) & 1u, ")", crlf);
        // The early flag: (RL - EWIT + 1) = 601 periods of 8/LSI, the LSI
        // 29.76 .. 33.6 kHz (DS14258 table 47): 143 .. 162 ms, and a
        // period of the poll.
        bench.verdict("leg 5: the IWDG armed, its early flag awake at RL - EWIT + 1 periods (143 .. 162 ms)",
                      (st >> 31) != 0u && within(st & 0xFFFFFFu, 143'000u, 162'000u));
        bench.verdict("leg 5: ES0565 2.12.1 - the early interrupt did NOT end the Stop; the RTC did, at 220 ms "
                      "(215 .. 225 ms)",
                      src == 1u && within(stop1_us, 215'000u, 225'000u));
        bench.verdict("leg 5: and the counter ran through the Stop (EWIF standing at the wake; IWDG_STOP 1)", ewif);
        bench.verdict("leg 5: an IWDG reset (IWDGRSTF)", (boot_flags & ResetFlag::independent_watchdog) != 0u);
        // RL + 1 = 1201 periods of 8/LSI: 286 .. 323 ms.
        bench.verdict("leg 5: the reset ended a Stop entered right after a refresh, 286 .. 323 ms after it (the "
                      "refresh crossed with the bus clock stopping)",
                      !rtc_woke && within(since_arm_us, 286'000u, 323'000u));
        bench.end_letter();
        print(serial, "  (letter s closed)", crlf);
    }
}

// =============================================================================
// w - Standby ended by WKUP5's edge, given by the peer (by name, the pair)
// =============================================================================
// The pair's I2C wires: PB6 (SCL) and PB7 (SDA), each to the other board's
// same pad with the pair's pull-ups (stm32h5_pair.hpp,
// docs/stm32h5/README.md). PB7 is WKUP5 on
// both packages (DS14258's pinout: LQFP64 pin 59, LQFP100 pin 93), so the
// far board's `twi_peer` holding SDA low and letting it go at a deadline is
// an edge on a wake-up pin this board does not drive. The peer is driven in
// band (twi_link.hpp): its command frames written to the command address
// on I2C1, the answers read back - the exchange test_stm32h5_i2c uses, kept
// to what this letter needs.
constexpr I2cPins twi_pins{.scl = {'B', 6, PinFunction::af4}, .sda = {'B', 7, PinFunction::af4}};
using Twi = I2cHost<1, twi_pins>;
using SdaPad = Pin<'B', 7>;

volatile bool twi_done = false;
volatile uint8_t twi_status = 0;
constexpr uint8_t twi_timed_out = 0xEE;
bool twi_live = false;

/// The peer's hold, from the action's start to the release, in ms.
constexpr uint16_t hold_ms = 300;

/// One tenure on I2C1 at 400 kHz to the peer's command address, waited
/// for (200 ms at most; recover() and twi_timed_out past it).
uint8_t twi_tenure(const uint8_t* tx, uint8_t txn, uint8_t* rx, uint8_t rxn) {
    if (!twi_live) {
        twi_live = Twi::init(clock, I2cClock::hsi);
        if (!twi_live) {
            return twi_timed_out;
        }
    }
    Twi::Request r{};
    r.addr = twilink::command_addr;
    r.tx = lend<Lease::reply>(tx);
    r.tx_len = txn;
    r.rx = lend<Lease::reply>(rx);
    r.rx_len = rxn;
    r.speed = I2cSpeed::fast_400k;
    twi_done = false;
    if (Twi::start(r)) {
        return Twi::status();
    }
    if (!wait_until<Ruler>([] { return twi_done; }, 200'000u)) {
        (void)Twi::recover();
        return twi_timed_out;
    }
    return twi_status;
}

void twi_off() {
    Twi::release();
    twi_live = false;
}

/// A response frame read back and decoded; false when none came whole.
bool twi_read_frame(twilink::Frame& out) {
    uint8_t resp[twilink::response_bytes] = {};
    if (twi_tenure(nullptr, 0, resp, twilink::response_bytes) != i2c_ok) {
        return false;
    }
    twilink::Decoder dec;
    for (uint8_t b : resp) {
        if (dec.feed(b) == twilink::Decoder::Result::frame) {
            out = dec.frame();
            return true;
        }
    }
    return false;
}

/// One command: the frame written, 1 ms for the peer to decode it, its ack
/// read back. True when the ack names the op; the peer enters an action
/// the moment that read completes (twi_link.hpp's arm_ms).
bool twi_command_once(twilink::Op op, const uint8_t* p, uint8_t len) {
    uint8_t frame[40];
    uint8_t n = 0;
    twilink::write_frame(
        [&](uint8_t b) {
            if (n < sizeof frame) {
                frame[n++] = b;
            }
        },
        op, p, len);
    if (twi_tenure(frame, n, nullptr, 0) != i2c_ok) {
        return false;
    }
    spin_us<Ruler>(1'000);
    twilink::Frame f;
    return twi_read_frame(f) && f.op == twilink::Op::ack && f.len == 2 && f.data[0] == twilink::byte_of(op);
}

/// The peer's report of its last action: the report command, the peer's
/// arm_ms and 1 ms more (test_stm32h5_i2c's spacing), its data frame read
/// back. Three tries, 50 ms apart.
bool twi_report(twilink::Report& out) {
    for (uint8_t k = 0; k < 3; ++k) {
        if (twi_command_once(twilink::Op::report, nullptr, 0)) {
            spin_us<Ruler>((twilink::arm_ms + 1u) * 1000u);
            twilink::Frame f;
            if (twi_read_frame(f) && f.op == twilink::Op::report_data && f.len == twilink::report_size) {
                out = twilink::get_report(f.data);
                return true;
            }
        }
        spin_us<Ruler>(50'000);
    }
    return false;
}

/// The peer proof (util/testbench.hpp, "The peer proved first"): a ping on
/// the command address, which twi_peer alone answers with an ack frame -
/// what no pulled-up bus and no dark board produces. Three tries.
bool twi_peer_answers() {
    for (uint8_t k = 0; k < 3; ++k) {
        if (twi_command_once(twilink::Op::ping, nullptr, 0)) {
            spin_us<Ruler>(twilink::arm_ms * 1000u);
            return true;
        }
        spin_us<Ruler>(300'000);
    }
    return false;
}
constexpr char twi_wire[] = "the I2C link on PB6/PB7 (twi_peer's ping on the command address)";

void tw_wakeup_pin_peer() {
    if (!bench.peer(twi_peer_answers, twi_wire)) {
        twi_off();
        return;
    }
    bench.verdict("the wall clock is up", wall_ok);
    Pwr::clear_mode_flags();
    (void)Pwr::wakeup_pin<5>(false);
    Pwr::clear_wakeup_flags();
    // The peer holds SDA from 40 us of quiet after the ack's read until
    // hold_ms after the action began (aux8 0: no SCL edge lets it go).
    twilink::Params h{};
    h.ms = hold_ms;
    h.aux8 = 0;
    uint8_t p[twilink::params_size];
    twilink::put_params(p, h);
    const bool armed = twi_command_once(twilink::Op::hold_sda, p, twilink::params_size);
    const uint32_t ack_at = wall();
    twi_off();
    SdaPad::input(PinPull::none);
    // 20 ms for the fall, which comes 40 us of quiet after the ack.
    const bool low = armed && wait_until<Ruler>([] { return !SdaPad::read(); }, 20'000u);
    // Armed for the RISING edge with SDA low (10.11.17's note: a pin armed
    // at its idle level), no pull of its own - the pair's pull-ups take
    // the line back at the release. Alarm B 1 s out is the way back if no
    // edge wakes the chip.
    const bool pin_ok = low && Pwr::wakeup_pin<5>(true, false, WakeupPull::none);
    Pwr::clear_wakeup_flags();
    const bool no_flag = (Pwr::wakeup_flags() & (1u << 4)) == 0u;
    print(serial, "  the peer's hold: ack ", armed ? 1 : 0, ", SDA low on PB7 ", low ? 1 : 0, ", WKUP5 armed ",
          pin_ok ? 1 : 0, crlf);
    const bool staged = armed && low && pin_ok && no_flag;
    bench.verdict("the stage: the peer holds SDA low, WKUP5 (PB7) armed for a rising edge, no flag standing", staged);
    if (!staged) {
        (void)Pwr::wakeup_pin<5>(false);
        return;
    }
    RtcAlarm b{};
    b.subsecond_mask = 32u;
    b.subsecond = wall() - 32768u;   // 1 s
    (void)Rtc::set_alarm(RtcAlarmId::b, b, true);
    save(token::pass, bench.passed());
    save(token::fail, bench.failed());
    save(token::leg, 6);
    save(token::magic, token::magic_word);
    save(token::armed_at, ack_at);
    print(serial, "  -> Standby (letter w)", crlf);
    bench.deliberate_leg("a Standby whose wake is a boot");
    console_drain();
    Ticker::pause();
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    __disable_irq();
    Pwr::enter(PwrMode::standby);
    for (;;) {
    }
}

/// Letter w's half after the wake.
void tw_resume() {
    bench.resume_letter('w', static_cast<uint16_t>(load(token::pass)), static_cast<uint16_t>(load(token::fail)));
    save(token::magic, 0u);
    const uint32_t since_ack_us = counts_us(load(token::armed_at) - boot_ssr);
    Rtc::clear_alarm(RtcAlarmId::b);
    (void)Pwr::wakeup_pin<5>(false);
    Pwr::clear_wakeup_flags();
    Pwr::clear_mode_flags();
    twilink::Report rep{};
    const bool got = twi_report(rep);
    twi_off();
    print(serial, crlf, "w (continued after the wake): WUSR ", hex(boot_wusr), ", RCC_RSR ", hex(boot_flags),
          "; main() ", since_ack_us, " us after the hold's ack; the peer: report ", got ? 1 : 0, ", flags ",
          hex(rep.flags), ", SCL falls ", rep.aux0, ", SDA after the release ", rep.aux1, crlf);
    bench.verdict("the wake was WKUP5's (WUF5 set), not alarm B's", (boot_wusr & (1u << 4)) != 0u);
    // Reset::boot_cause()'s map (stm32h5/reset.hpp): a Standby's exit
    // (SBF, no reset flag of its own) is `other`, warm.
    bench.verdict("boot_cause() reads a Standby's exit: other, warm", Reset::boot_cause() == BootCause::other);
    // The edge's time: the peer releases SDA when its millis() count, read
    // at the action's start (the ack read's STOP, which `ack_at` follows
    // by this board's vector latency), has moved hold_ms - between
    // hold_ms - 1 and hold_ms ms of real time, the count's phase unknown -
    // plus its loop's turn and the action's 40 us of quiet (well under
    // 0.5 ms). Then tWUSTBY (DS14258 table 39, 653.6 us max), the crt
    // (under 300 us at 32 MHz, leg 1's figure) and a wall count (30.5 us)
    // each way; the two crystals' 100 ppm are 30 us of 300 ms. So
    // hold_ms - 1.1 ms .. hold_ms + 0.5 + 0.66 + 0.3 + 0.06 ms, the top
    // rounded up: 298 900 .. 302 000 us.
    bench.verdict("main() came the release's edge plus tWUSTBY and the crt after the hold began "
                  "(298 900 .. 302 000 us)",
                  within(since_ack_us, hold_ms * 1000u - 1'100u, hold_ms * 1000u + 2'000u));
    bench.verdict("the peer's hold ended at its deadline, no SCL edge under it, SDA high after the release",
                  got && (rep.flags & twilink::report_timed_out) != 0u && rep.aux0 == 0u && rep.aux1 == 1u);
    bench.end_letter();
    print(serial, "  (letter w closed)", crlf);
}

// =============================================================================
// x - a Stop nothing wakes
// =============================================================================
void tx_forever() {
    bench.deliberate_end("a Stop with no wake source: the board stays here until brio flash reprograms it");
    console_drain();
    Ticker::pause();
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    Nvic::disable(Rtc::irq());
    Rtc::clear_wakeup();
    __disable_irq();
    (void)Pwr::arm(PwrMode::stop, StopConfig{StopScale::svos5, true, 0u});
    for (;;) {
        __DSB();
        __WFI();
    }
}

void banner() {
    print(serial, crlf, "test_stm32h5_power - Sleep, Stop at three scales, Standby; the wake sources and their "
          "latency; the sleep sites", crlf);
    bench.menu();
}

/// What main() reads before the clock task, for letter s's legs: the wall
/// at the first instructions and the edge after it, the reset and wake
/// flags, PB0 under IORETEN.
void boot_capture() {
    RCC->APB3ENR = RCC->APB3ENR | RCC_APB3ENR_RTCAPBEN;
    (void)RCC->APB3ENR;
    CoreDebug->DEMCR = CoreDebug->DEMCR | CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL = DWT->CTRL | DWT_CTRL_CYCCNTENA_Msk;
    boot_ssr = RTC->SSR;
    const uint32_t c0 = DWT->CYCCNT;
    uint32_t s = boot_ssr;
    for (uint32_t i = 0; i < 100'000u && s == boot_ssr; ++i) {
        s = RTC->SSR;
    }
    boot_edge_cycles = DWT->CYCCNT - c0;
    boot_ssr_next = s;
    boot_hsi_hz = Rcc::hsi_hz();
    boot_sbf = Pwr::standby_flag();
    boot_pmcr = Pwr::pmcr();
    boot_stopf = Pwr::stop_flag();
    boot_wusr = Pwr::wakeup_flags();
    if (Pwr::io_retention()) {
        Rcc::ahb2_clock(gpio_port_enable_bit('B'), true);
        PadB0::input(PinPull::none);
        for (const uint32_t c = DWT->CYCCNT; DWT->CYCCNT - c < 320u;) {   // 10 us at the HSI's 32 MHz
        }
        boot_pb0_retained = PadB0::read() ? 1u : 0u;
        Pwr::io_retention(false);
        PadB0::input(PinPull::down);
        for (const uint32_t c = DWT->CYCCNT; DWT->CYCCNT - c < 3'200u;) {   // 100 us: the pull charges the pad
        }
        boot_pb0_released = PadB0::read() ? 1u : 0u;
        PadB0::release();
    }
}

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void RTC_IRQHandler() {
    if (site_owns_rtc) {
        TimedSite::isr();
    } else {
        const uint32_t f = Rtc::isr();
        if (rtc_entries == 0u) {
            rtc_first_flags = f;
        }
        rtc_flags = rtc_flags | f;
    }
    rtc_entries = rtc_entries + 1u;
    if (first_source == 0u) {
        first_source = 1;
    }
    if (kernel_running) {
        brio::post<Probe>(Woke{});
    }
}
extern "C" void LPTIM1_IRQHandler() {
    (void)L1::isr();
    lptim_entries = lptim_entries + 1u;
    if (first_source == 0u) {
        first_source = 2;
    }
}
extern "C" void EXTI4_IRQHandler() {
    (void)brio::Exti::isr(Line4::mask);
    exti4_entries = exti4_entries + 1u;
    if (first_source == 0u) {
        first_source = 3;
    }
}
extern "C" void IWDG_IRQHandler() {
    brio::Iwdg::acknowledge();
    iwdg_entries = iwdg_entries + 1u;
    if (first_source == 0u) {
        first_source = 4;
    }
}
extern "C" void I2C1_EV_IRQHandler() {
    if (Twi::isr()) {
        twi_status = Twi::status();
        twi_done = true;
    }
}
extern "C" void I2C1_ER_IRQHandler() {
    if (Twi::error_isr()) {
        twi_status = Twi::status();
        twi_done = true;
    }
}
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    boot_capture();
    boot_flags = brio::Reset::take_flags();

    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    (void)brio::Ticker::init(clock);
    wall_ok = TimedSite::init();
    brio::Nvic::enable(brio::Rtc::irq());
    brio::enable_interrupts();

    bench.letter('a', "the block: debug bits, PMCR, the mode, the price, the monitors", ta_block);
    bench.letter('b', "Sleep: an RTC wake, the core clocked through", tb_sleep);
    bench.letter('c', "Stop at SVOS3/4/5 woken by the RTC, the clock put back", tc_stop);
    bench.letter('d', "the wake latency of every Stop price, against table 39", td_latency);
    bench.letter('e', "LPTIM1's compare as the wake at SVOS3/4/5", te_lptim);
    bench.letter('f', "an EXTI pad: LPTIM1's PWM on PB4, line 4, at SVOS3/4/5", tf_exti_pad);
    bench.letter('g', "SRAM2 shut off in a Stop", tg_sram2);
    bench.letter('h', "the wake-up pins with no wire: WKUP1 by its own pull", th_wakeup_pins);
    bench.letter('k', "a Stop through a real kernel, the plain site", tk_kernel_plain);
    bench.letter('m', "the memories' clocks stopped in Sleep: DMA, the wake, the tick", tm_sleep_gate);
    bench.letter('t', "the timed site: deadlines through a Stop on the wall", tt_timed_site);
    bench.letter('s', "STANDBY, five legs, each a reset (by name only)", ts_standby, false);
    bench.letter('w', "STANDBY ended by WKUP5 (PB7), the peer's edge (by name only, the pair)", tw_wakeup_pin_peer,
                 false);
    bench.letter('x', "a Stop with no wake source: recover with brio flash (by name only)", tx_forever, false);

    // Letter s resumes only after the reset its leg asked for
    // (resumable() says how each leg knows it). A token found after any
    // other reset - a wake that never came, then a programmer's reset - is
    // dropped.
    if (brio::Tamp::backup(token::magic) == token::magic_word &&
        !resumable(static_cast<uint8_t>(brio::Tamp::backup(token::leg)))) {
        (void)brio::Tamp::backup(token::magic, 0u);
        if (serial_ok) {
            brio::print(serial, brio::crlf, "boot: letter s's token after a reset its leg did not ask for (RCC_RSR ",
                        brio::hex(boot_flags), ", SBF ", boot_sbf, "): dropped", brio::crlf);
        }
    }
    if (serial_ok && wall_ok && brio::Tamp::backup(token::magic) == token::magic_word) {
        if (brio::Tamp::backup(token::leg) == 6u) {
            tw_resume();
        } else {
            ts_resume();
        }
        bench.prompt();
    } else if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", " wall=", wall_ok ? "RTC binary on the LSE" : "FAILED",
                    " flags=", brio::hex(boot_flags), " SBF=", boot_sbf, brio::crlf);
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
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
