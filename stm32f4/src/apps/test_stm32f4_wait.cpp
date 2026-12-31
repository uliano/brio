// test_stm32f4_wait - the bench suite for the waits the STM32F4's bus
// drivers time on the clock init() bound them to: the SPI host's select
// setup time (a Request's cs_setup_us, stm32f4/spi.hpp) and the I2C
// hosts' unstick() half bit (stm32f4/i2c.hpp, and stm32f4/fmpi2c.hpp on
// the STM32F446). Each is a delay_us() on the clock itself
// (cortexm/delay.hpp's delay_bound()): a crystal's fall under the wait
// restarts it in full at the rate the fall left, and a wait the clock
// refuses - SysTick not running - is answered as a refusal, never taken
// for a wait served. And the clock's own sequences - init(), init(hz), a
// clock round, restore() - with a crystal's failure landing inside them.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The console is the board's own (USART1 on PA9/PA10 on
// the STM32F411CE black pill, the ST-LINK's USART2 on PA2/PA3 on the
// Nucleo-F446RE). The SPI host is SPI1 on PB3 (SCK), PB4 (MISO, its
// pull-up kept) and PB5 (MOSI), its select a GPIO on PB1; the I2C host is
// I2C1 on PB6 and PB7, and on the STM32F446 the FMPI2C host is FMPI2C1 on
// PC6 and PC7, each pad pulled up and wired to nothing. The pads are their
// own witnesses: EXTI line 1 sees the select's falls, EXTI line 3 SCK's
// rises (the EXTI watches a pad in alternate mode too). The ruler is the
// core's cycle counter, each span converted at the rate the core ran it
// at (letter a).
//
// THE CLOCK: the board's top rate from the crystal through the PLL, the
// crystal undivided, and the HSI's 16 MHz, the rate a crystal's fall lands
// on (RM0383 6.2.7, RM0390 6.2.7); and 84 MHz twice, from the crystal and
// from the HSI through the PLL, letter e's. Every round is the power
// manager's (util/test_rate.hpp's RateRound).
//
// What is exercised, letter by letter:
//   a  THE SELECT'S SETUP UNDER A CRYSTAL'S FALL: a polled request with a
//      setup of 250 us, the fall staged from the tick inside the setup,
//      from the top rate and from the crystal undivided (25 MHz on the
//      STM32F411, above the HSI's 16: both its falls are to a slower clock;
//      8 MHz on the STM32F446, a fall to a clock twice faster): the setup on
//      the wire, select's fall to SCK's first rise, at least 250 us, and the
//      wait after the fall started again in full in core cycles
//   b  THE SETUP REFUSED WITH SYSTICK STOPPED: start() answers spi_rejected
//      within the call, the select never fell, no SCK edge, the receive
//      buffer untouched; the same request with SysTick running, spi_ok,
//      one fall and eight rises
//   c  UNSTICK REFUSED WITH SYSTICK STOPPED, the I2C host: i2c_unstick_untimed,
//      both pads still the peripheral's; with SysTick running, 0 on a
//      healthy wire
//   d  (the STM32F446) the same for the FMPI2C host
//   e  A START, A ROUND AND A RESTORE() UNDER A CRYSTAL'S FAILURE: the
//      failure staged at 60 delays along each of init(), init(hz), a round
//      from the HSI to the top rate, and restore() after a Stop's state
//      (util/test_fall_walk.hpp): false, false, failed, true, and each time
//      the HSI, the crystal and the PLL off, the record and the tick at
//      16 MHz. Then init(), and restore() after a Stop, over a failure
//      nobody has followed. init(hz) is served only before the first round,
//      so its 60 are staged once, as the program starts, and every run of
//      the letter judges those. The boot line waits for them: each lies
//      behind a crystal's start, a PLL's lock and 2 ms at rest
// and `z` runs them all.
//
// build: boards = f411ce,f446re
// build: monitor_speed = 115200

#include <stdint.h>

#include "stm32f4/clock.hpp"
#include "stm32f4/delay.hpp"
#include "stm32f4/dwt.hpp"
#include "stm32f4/exti.hpp"
#if defined(STM32F446xx)
#include "stm32f4/fmpi2c.hpp"
#endif
#include "stm32f4/i2c.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/spi.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/tim.hpp"
#include "stm32f4/usart.hpp"
#include "util/i2c_bus.hpp"
#include "util/print.hpp"
#include "util/spi_bus.hpp"
#include "util/test_fall_walk.hpp"
#include "util/test_rate.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#if !defined(STM32F411xE) && !defined(STM32F446xx)
#error "test_stm32f4_wait: written for the STM32F411CE and the STM32F446RE"
#endif

namespace {

using namespace brio;

#if defined(STM32F411xE)
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr uint8_t console_instance = 1;
#else
constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
constexpr uint8_t console_instance = 2;
#endif
using Serial = Uart<console_instance, console_pins>;
constexpr Serial serial;

// ---- the users the clock lists -----------------------------------------------------

constexpr SpiPins spi_pins{.sck = {'B', 3, PinFunction::af5}, .miso = {'B', 4, PinFunction::af5},
                           .mosi = {'B', 5, PinFunction::af5}};
using Host = SpiHost<1, spi_pins>;
using CsPin = Pin<'B', 1>;
using SckPad = Pin<'B', 3>;
using MisoPad = Pin<'B', 4>;
using SelWatch = ExtInt<CsPin>;
using SckWatch = ExtInt<SckPad>;

constexpr I2cPins twi_pins{.scl = {'B', 6, PinFunction::af4}, .sda = {'B', 7, PinFunction::af4}};
using Wire = I2cHost<1, twi_pins>;
using SclPad = Pin<'B', 6>;
using SdaPad = Pin<'B', 7>;

#if defined(STM32F446xx)
constexpr FmpI2cPins fmp_pins{.scl = {'C', 6, PinFunction::af4}, .sda = {'C', 7, PinFunction::af4}};
using Fmp = FmpI2cHost<1, fmp_pins>;
using FmpSclPad = Pin<'C', 6>;
using FmpSdaPad = Pin<'C', 7>;
#endif

/// Letter e's timer: TIM2, 32 bits, undivided. It counts the timer clock of
/// APB1, which is HCLK, or half of it where PCLK1 is a quarter of HCLK (RM0090
/// 7.2: "Otherwise, they are set to twice (x2) the frequency of the APB
/// domain"): the leads are counts of it, and so is the length they span.
struct FallTimer {
    using T = Tim<2>;
    static void init() {
        T::init();
        (void)T::configure(TimConfig{.prescaler = 0, .period = 0xFFFF'FFFFu});
        T::update();
        T::enable(true);
        Nvic::enable(T::irq());
    }
    static uint32_t count() { return T::count(); }
    /// Counts from the timer's read to the compare in force, from this
    /// function's release listing: the read's own last PCLK1 cycle (2 of
    /// HCLK where PCLK1 is half of it), the add and the store (2), then the
    /// store over the bridge (1 PCLK1 cycle to align, 2 for the access: 6):
    /// 10, and the bridge's own cycle or two. 16, the first lead 10 above it.
    /// On a PCLK1 at a quarter of HCLK the same accesses take twice the
    /// cycles and the timer counts one in two.
    static constexpr uint32_t arming = 16u;
    static void arm_after(uint32_t counts) {
        InterruptGuard g;
        T::clear_flags(T::compare_flag(0));
        (void)T::set_compare(0, T::count() + counts);
        T::interrupts(T::compare_interrupt(0), true);
    }
    static void disarm() {
        T::interrupts(T::compare_interrupt(0), false);
        T::clear_flags(T::compare_flag(0));
    }
};
using Stamp = PrepareStamp<FallTimer>;

// ---- the clock ------------------------------------------------------------------------

#if defined(STM32F411xE)
// The black pill's 25 MHz crystal: 100 MHz through the PLL, and undivided.
using Top = Clock<ClockSource::pll_hse, 100'000'000, 25'000'000>;
using Bare = Clock<ClockSource::hse, 25'000'000, 25'000'000>;
using Mid = Clock<ClockSource::pll_hse, 84'000'000, 25'000'000>;
constexpr bool hse_bypassed = false;
#else
// The ST-LINK's 8 MHz, a bypass: 180 MHz through the PLL, and undivided.
using Top = Clock<ClockSource::pll_hse, 180'000'000, 8'000'000, HseMode::bypass>;
using Bare = Clock<ClockSource::hse, 8'000'000, 8'000'000, HseMode::bypass>;
using Mid = Clock<ClockSource::pll_hse, 84'000'000, 8'000'000, HseMode::bypass>;
constexpr bool hse_bypassed = true;
#endif
using Hsi = Clock<ClockSource::hsi, 16'000'000>;
using Inner = Clock<ClockSource::pll_hsi, 84'000'000>;   // Mid's figure, off the crystal
#if defined(STM32F446xx)
using SysClock = DynamicClock<Rates<Top, Bare, Hsi, Mid, Inner>, Ticker, Serial, Host, Wire, Fmp, Stamp>;
#else
using SysClock = DynamicClock<Rates<Top, Bare, Hsi, Mid, Inner>, Ticker, Serial, Host, Wire, Stamp>;
#endif
constexpr SysClock clock;
constexpr uint8_t top_index = SysClock::index_of<Top>();
constexpr uint8_t hsi_index = SysClock::index_of<Hsi>();
static_assert(SysClock::fallback_index() == hsi_index, "the fall lands on the pack's HSI rate");

using P = Managed<Stm32f4Platform<>, SysClock>;
using Round = RateRound<P>;

TestBench<Serial> bench;

/// The ruler of the suite's time-outs: the kernel tick's cycles
/// (Ticker::cycles(), SysTick's count and position), converted at the TOP
/// rate. At a lower rate a budget lasts longer in wall time - harmless for
/// a time-out. It is the tick and not the DWT's counter so that no wait
/// here depends on a counter a probe can stop: letter a measures on the
/// DWT and asks first that it runs (cycle_counter_up()), and letters b and
/// c stop SysTick only around one call, with no wait inside.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return Top::hz; }
};
static_assert(CycleRuler<Ruler>);

/// Letter a's ruler, the DWT's cycle counter, enabled again (a probe may
/// have stopped it since main() did) and asked whether it runs: a counter
/// that does not is a failed verdict that names it, never a span of zero
/// judged as the driver's.
bool cycle_counter_up() {
    const bool up = CycleCounter::init() && CycleCounter::running();
    if (!up) {
        bench.verdict("the core's cycle counter (the DWT's CYCCNT, letter a's ruler) enabled and running", false);
    }
    return up;
}

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

// ---- the pads' witnesses ------------------------------------------------------------------

volatile uint16_t sel_falls = 0;
volatile uint16_t sck_rises = 0;
/// Letter a's stamps on the cycle counter: the select's first fall and
/// SCK's first rise.
volatile bool stamp_pads = false;
volatile uint32_t sel_cycles = 0;
volatile uint32_t sck_cycles = 0;

void watch_pads(bool on) {
    if (on) {
        sel_falls = 0;
        sck_rises = 0;
        (void)SelWatch::select();
        (void)SelWatch::configure(ExtiSense::falling);
        (void)SckWatch::select();
        (void)SckWatch::configure(ExtiSense::rising);
        (void)SelWatch::clear();
        (void)SckWatch::clear();
        (void)SelWatch::arm(true);
        (void)SckWatch::arm(true);
        Nvic::enable(SelWatch::irq());
        Nvic::enable(SckWatch::irq());
    } else {
        (void)SelWatch::arm(false);
        (void)SckWatch::arm(false);
        Nvic::disable(SelWatch::irq());
        Nvic::disable(SckWatch::irq());
        (void)SelWatch::clear();
        (void)SckWatch::clear();
    }
}

/// The host up at the clock's rate with its select a GPIO held high and its
/// MISO pad pulled up (SpiHost::init()), so that every frame it receives
/// with nothing on the pad reads 0xFF.
bool host_up() {
    CsPin::output(true);
    const bool up = Host::init(clock, 2'000'000u);
    MisoPad::pull(PinPull::up);
    return up;
}

/// One frame, polled, behind a select setup of `setup_us`.
Host::Request frame_request(const uint8_t* tx, uint8_t* rx, uint8_t setup_us) {
    Host::Request r{};
    r.cs = CsPin::ref();
    r.tx = lend<Lease::reply>(tx);
    r.rx = lend<Lease::reply>(rx);
    r.len = 1;
    r.clock = SpiClock::div16;
    r.mode = SpiMode::mode0;
    r.engine = SpiEngine::polled;
    r.cs_setup_us = setup_us;
    return r;
}

// =============================================================================
// a - a crystal's fall inside the select's setup
// =============================================================================
//
// No letter can stop the crystal, so the fall is staged by hand from the
// tick's own interrupt, at the first SysTick wrap after the request began:
// its handler does to the chip what the clock security system does
// (RM0383 6.2.7, RM0390 6.2.7: SYSCLK to the HSI, the HSE off and the PLL
// it fed off; the scale, the prescalers and the latency kept) and runs the
// failure body whole through its flag's seam (SysClock::failure_isr<
// StagedCss>(), a flag that stands and a clear that clears nothing). The
// body records the fall - the HSI's 16 MHz - and restarts the tick there:
// a new SysTick LOAD and VAL cleared, under the host's setup wait. The
// wait must see it (the clock's rate_changes() moved) and start again in
// full at 16 cycles a microsecond.
//
// The request: one frame, polled, the select PB1, a setup of 250 us, a
// ceiling of 2 MHz on SCK. It starts when SysTick's VAL is 70 to 110 us
// before the wrap; start()'s path up to the select's fall is some 150
// instructions (the judge of the setup, cortexm/delay.hpp's
// delay_admits(), and the select), under 30 us at 8 MHz, the slowest rate
// a select falls at, so the fall lands 40 to 110 us into the setup -
// inside it; the tick's handler checks that it did (the select low, no SCK
// rise yet, main inside the call).
//
// THE RULER. The RTC's wall, the one clock here no change of HCLK moves,
// steps by 30.5 us and is read up to two steps stale: three steps of
// margin, 92 us, against a setup that cannot exceed 255 us (cs_setup_us is
// a byte) - it cannot tell the setup asked from one that ended at the
// fall. The ruler is therefore the core's cycle counter, each span at the
// rate the core ran it at: s, the select's fall (EXTI line 1's handler), to
// h0, the tick handler's entry, at the rate the fall left from, a crystal's
// (tens of ppm); h1, the handler's exit, to e, SCK's first rise (EXTI line
// 3's handler), at the HSI's, taken at its FASTEST, 16 MHz x 1.045 =
// 16.72 MHz (DS10314 and DS10693's +4.5 % over -40 to 105 C), so that the
// span in microseconds is never overstated. The handler's own span, h0 to
// h1 (the switch inside it), is left out: the setup's lower bound only
// shrinks by it.
//
// THE BOUNDS, DERIVED.
//  - The setup on the wire, select's fall to SCK's first rise, AT LEAST
//    the 250 us asked: s is stamped after the fall (only shortening s..h0),
//    e after the rise, late by at most Le = the EXTI entry (12 cycles), the
//    handler up to its counter read (under 8 instructions) and one tick's
//    handler run that the rise may wait behind (Ticker::tick(), under 100
//    cycles): under 200 cycles, taken off the span h1..e. So
//    T >= (h0 - s) / f_from + (e - h1 - 200) / 16.72 MHz, and the verdict
//    asks that floor to be 250 us. The repaired setup: 40 to 110 us before
//    the fall and 4000 HSI cycles after it, (4000 - 200) / 16.72 = 227.3
//    us: over 267 us. The wait of the tree before the binding read the
//    cleared VAL as a period gone by and answered at its next poll: the
//    floor reads the 40 to 110 us before the fall and a few after it,
//    under 130 us - the verdict fails it.
//  - The wait after the fall alone, h1 to e in core cycles: the restart
//    counts 4000 cycles (250 us at the record's 16 MHz) from a VAL read
//    after h1, and e is stamped after SCK's rise, so e - h1 >= 4000
//    whatever the HSI's own error. Above them: the handler's tail after h1,
//    the interrupted turn's rest and the restart (under 40 instructions),
//    the wait's last turn, its exit and the host's path from the setup to
//    SCK's first rise (SPE set, the frame written to DR, half a bit at the
//    PCLK2 / 64 the 2 MHz ceiling chose at the top rate, 32 PCLK2 cycles:
//    under 150 instructions), one tick's handler at most (a period of 1 ms
//    against a setup of 250 us) and EXTI line 3's entry and stamp: under
//    1000 cycles, so e - h1 < 8000, twice the count, holds with room. A wait
//    that ended at once reads under 1000.
//  - After the body: the record the HSI's rate (its index, 16 MHz, the
//    state `failed`) and SysTick's reload 15999; the request ended within
//    the call, spi_ok; follow_failure() done; the round back to the top
//    rate done.
// The spans before the fall (s to h0) and in the handler (h0 to h1) are
// printed, not judged.
struct StagedCss {
    static bool css_failed() { return true; }
    static void clear_css() {}
};

constexpr uint8_t fall_setup_us = 250u;   // T >= 250 us: (h0 - s) / f + (e - h1 - 200) / 16.72 MHz >= 250
constexpr uint32_t fall_lead_lo_us = 70u;
constexpr uint32_t fall_lead_hi_us = 110u;
constexpr uint32_t hsi_fastest_khz = 16'720u;    // 16 MHz x 1.045
constexpr uint32_t late_cycles = 200u;           // Le, above
constexpr uint32_t fall_after_min = 250u * 16u;  // 4000 cycles at the record's 16 MHz
constexpr uint32_t fall_after_max = 2u * fall_after_min;   // 4000 + under 1000 of overhead < 2 x 4000 = 8000

volatile bool fall_armed = false;
volatile bool fall_in_call = false;   // main is inside start()
volatile bool fall_inside = false;    // the handler found the setup running
volatile bool fall_staged = false;
volatile bool fall_body = false;
volatile uint32_t fall_h0 = 0;
volatile uint32_t fall_h1 = 0;

/// What the clock security system leaves: SYSCLK on the HSI, the PLL and
/// the HSE off. False when a bounded wait ran out.
bool stage_fall() {
    Rcc::hsi_enable(true);
    bool ok = Rcc::hsi_wait_ready();
    Rcc::sysclk_select(SysclkSource::hsi);
    ok = Rcc::sysclk_wait(SysclkSource::hsi) && ok;
    Rcc::pll_enable(false);
    ok = Rcc::pll_wait(false) && ok;
    Rcc::hse_enable(false, false);
    return ok && Rcc::sysclk_status() == SysclkSource::hsi;
}

/// The tick's handler, and the staged fall when letter a armed it.
void on_tick() {
    Ticker::tick();
    if (fall_armed) {
        fall_armed = false;
        fall_h0 = CycleCounter::now();
        fall_inside = fall_in_call && sel_falls == 1u && sck_rises == 0u && !CsPin::read();
        fall_staged = stage_fall();
        fall_body = SysClock::failure_isr<StagedCss>();
        fall_h1 = CycleCounter::now();
    }
}

struct FallRun {
    bool from_done = false;
    bool host = false;
    bool phased = false;
    bool inside = false;
    bool served = false;
    bool staged = false;
    bool body = false;
    bool record = false;
    bool followed = false;
    bool back = false;
    uint32_t before_cycles = 0;   // s to h0, at the rate left
    uint32_t handler_cycles = 0;  // h0 to h1
    uint32_t after = 0;           // h1 to e, at the HSI
    uint32_t floor_us = 0;        // the setup's lower bound (above)
};

alignas(4) const uint8_t fall_tx[1] = {0x5A};
alignas(4) uint8_t fall_rx[1] = {0};

FallRun fall_from(uint8_t from) {
    FallRun f{};
    console_drain();
    f.from_done = Round::set_index(from) == RateChange::done;
    f.host = host_up();
    const Host::Request r = frame_request(fall_tx, fall_rx, fall_setup_us);
    const uint32_t mhz = SysClock::rate_hz(from) / 1'000'000u;
    const uint32_t lo = fall_lead_lo_us * mhz;
    const uint32_t hi = fall_lead_hi_us * mhz;
    fall_staged = false;
    fall_body = false;
    fall_inside = false;
    watch_pads(true);
    stamp_pads = true;
    f.phased = wait_until<Ruler>(
        [&] {
            const uint32_t v = SysTick->VAL;
            return v <= hi && v >= lo;
        },
        10'000u);
    fall_armed = true;
    fall_in_call = true;
    const SpiStart a = Host::start(r);
    fall_in_call = false;
    fall_armed = false;
    stamp_pads = false;
    watch_pads(false);
    f.served = a.ended && a.status == spi_ok;
    f.inside = fall_inside;
    f.staged = fall_staged;
    f.body = fall_body;
    // The record the handler wrote is volatile words of the clock's.
    f.record = SysClock::state() == ClockState::failed && SysClock::rate_index() == hsi_index &&
               SysClock::hz() == Hsi::hz && SysTick->LOAD == Hsi::hz / 1000u - 1u;
    f.before_cycles = fall_h0 - sel_cycles;
    f.handler_cycles = fall_h1 - fall_h0;
    f.after = sck_cycles - fall_h1;
    const uint64_t before_ns = static_cast<uint64_t>(f.before_cycles) * 1000u / mhz;
    const uint64_t after_ns =
        f.after > late_cycles ? static_cast<uint64_t>(f.after - late_cycles) * 1'000'000u / hsi_fastest_khz : 0u;
    f.floor_us = static_cast<uint32_t>((before_ns + after_ns) / 1000u);
    f.followed = SysClock::follow_failure() == RateChange::done;
    console_drain();
    f.back = Round::set_index(top_index) == RateChange::done;
    Host::release();
    print(serial, "  from ", SysClock::rate_hz(from), " Hz: the setup ", f.served ? "served" : "NOT SERVED",
          ", at least ", f.floor_us, " us (250 asked): ", f.before_cycles, " cycles before the fall, ",
          f.handler_cycles, " in the handler, ", f.after, " after it (", fall_after_min, " .. ", fall_after_max, ")",
          f.staged ? "" : ", STAGING FAILED", f.body ? "" : ", THE BODY ANSWERED FALSE",
          f.record ? "" : ", THE RECORD WRONG", f.phased ? "" : ", NOT PHASED",
          f.inside ? "" : ", THE FALL OUTSIDE THE SETUP", crlf);
    return f;
}

void ta_fall_in_setup() {
    if (!cycle_counter_up()) {
        return;
    }
    const FallRun slower = fall_from(top_index);
    const FallRun bare = fall_from(SysClock::index_of<Bare>());
    auto setup = [](const FallRun& f) {
        return f.from_done && f.host && f.phased && f.inside && f.staged && f.body && f.record && f.served &&
               f.followed && f.back;
    };
    auto whole = [](const FallRun& f) { return f.floor_us >= fall_setup_us; };
    auto after = [](const FallRun& f) { return f.after >= fall_after_min && f.after < fall_after_max; };
    bench.verdict("each fall staged inside the setup: the rate left reached, the host up, the request phased, the "
                  "fall after the select and before SCK, SYSCLK on the HSI with the PLL and the crystal off, the "
                  "body true, the record the HSI's 16 MHz with SysTick's reload 15999, the request ended spi_ok in "
                  "the call, follow_failure() done, the round back to the top rate done",
                  setup(slower) && setup(bare));
    bench.verdict("a fall from the top rate to a slower clock: select to SCK at least 250 us", whole(slower));
    bench.verdict(Bare::hz < Hsi::hz ? "a fall from the crystal's 8 MHz to a FASTER clock: select to SCK at least 250 us"
                                     : "a fall from the crystal's 25 MHz undivided: select to SCK at least 250 us",
                  whole(bare));
    bench.verdict("both falls: the setup after the fall started again in full, 4000 .. 7999 core cycles to SCK",
                  after(slower) && after(bare));
}

// =============================================================================
// b - the select's setup refused with SysTick stopped
// =============================================================================
//
// SysTick's ENABLE cleared by hand - what a program that runs a request
// before its ticker starts has, the reachable case (stm32f4/spi.hpp, "THE
// PER-REQUEST CHIP-SELECT DELAY") - then a request with a setup of 100
// us: start() must end within the call with spi_rejected and move nothing
// - the select never falls (EXTI line 1 counts no fall, its output latch
// high), SCK never rises (line 3 counts none), the receive byte keeps its
// fill 0xEE. SysTick back, the same request must run: spi_ok, one fall,
// eight rises (a frame of eight bits in mode 0), the byte the pulled-up
// MISO's 0xFF. Every count is exact: nothing else drives these pads.

alignas(4) const uint8_t refuse_tx[1] = {0x5A};
alignas(4) uint8_t refuse_rx[1] = {0};

struct RefuseRun {
    bool ended = false;
    uint8_t status = 0;
    uint16_t falls = 0;
    uint16_t rises = 0;
    bool latch_high = false;
    uint8_t rx = 0;
};

RefuseRun refuse_once(bool tick_on) {
    RefuseRun run{};
    refuse_rx[0] = 0xEE;
    watch_pads(true);
    const Host::Request r = frame_request(refuse_tx, refuse_rx, 100u);
    const uint32_t ctrl = SysTick->CTRL;
    if (!tick_on) {
        SysTick->CTRL = ctrl & ~SysTick_CTRL_ENABLE_Msk;
    }
    const SpiStart a = Host::start(r);
    SysTick->CTRL = ctrl;
    // Ten microseconds at the top rate for the last edge's handler, SysTick
    // running again.
    spin_us<Ruler>(10u);
    watch_pads(false);
    run.ended = a.ended;
    run.status = a.status;
    run.falls = sel_falls;
    run.rises = sck_rises;
    run.latch_high = CsPin::read_out();
    run.rx = refuse_rx[0];
    return run;
}

void tb_setup_refused() {
    console_drain();
    const bool up = Round::set_index(top_index) == RateChange::done && host_up();
    const RefuseRun off = refuse_once(false);
    const RefuseRun on = refuse_once(true);
    Host::release();
    print(serial, "  SysTick stopped: ended ", off.ended ? 1u : 0u, ", status ", off.status, ", select falls ",
          off.falls, ", SCK rises ", off.rises, ", rx ", hex(off.rx), crlf);
    print(serial, "  SysTick running: ended ", on.ended ? 1u : 0u, ", status ", on.status, ", select falls ",
          on.falls, ", SCK rises ", on.rises, ", rx ", hex(on.rx), crlf);
    bench.verdict("the host up at the top rate", up);
    bench.verdict("SysTick stopped: start() ends in the call with spi_rejected, the select never fell (no fall, "
                  "latch high), no SCK rise, the receive byte untouched",
                  off.ended && off.status == spi_rejected && off.falls == 0u && off.latch_high && off.rises == 0u &&
                      off.rx == 0xEEu);
    bench.verdict("SysTick running: the same request ends spi_ok, one select fall, eight SCK rises, 0xFF received",
                  on.ended && on.status == spi_ok && on.falls == 1u && on.latch_high && on.rises == 8u &&
                      on.rx == 0xFFu);
}

// =============================================================================
// c and d - unstick() refused with SysTick stopped
// =============================================================================
//
// The host up on a healthy wire (both pads pulled up, nothing else on
// them), SysTick's ENABLE cleared by hand: unstick() must answer
// i2c_unstick_untimed and leave both pads with the peripheral (alternate
// mode, has_function()); SysTick back, it must answer 0 - SDA high, nothing
// stuck, nothing pulsed - with both pads handed back to the peripheral.

template <typename H, typename Scl, typename Sda>
void unstick_letter(const char* host) {
    console_drain();
    const bool up = Round::set_index(top_index) == RateChange::done && H::init(clock);
    Scl::pull(PinPull::up);
    Sda::pull(PinPull::up);
    const uint32_t ctrl = SysTick->CTRL;
    SysTick->CTRL = ctrl & ~SysTick_CTRL_ENABLE_Msk;
    const uint8_t off = H::unstick();
    SysTick->CTRL = ctrl;
    const bool pads_off = Scl::has_function() && Sda::has_function();
    const uint8_t on = H::unstick();
    const bool pads_on = Scl::has_function() && Sda::has_function();
    H::release();
    print(serial, "  ", host, ": SysTick stopped: unstick() ", off, ", pads ",
          pads_off ? "the peripheral's" : "MOVED", "; SysTick running: ", on, ", pads ",
          pads_on ? "the peripheral's" : "MOVED", crlf);
    bench.verdict("the host up at the top rate", up);
    bench.verdict("SysTick stopped: unstick() answers i2c_unstick_untimed, both pads still the peripheral's",
                  off == i2c_unstick_untimed && pads_off);
    bench.verdict("SysTick running: unstick() answers 0 on the healthy wire, both pads the peripheral's",
                  on == 0u && pads_on);
}

void tc_unstick_refused() { unstick_letter<Wire, SclPad, SdaPad>("I2C1"); }
#if defined(STM32F446xx)
void td_fmp_unstick_refused() { unstick_letter<Fmp, FmpSclPad, FmpSdaPad>("FMPI2C1"); }
#endif

// =============================================================================
// e - a start, a round and a restore() under a crystal's failure
// =============================================================================
//
// THE FAILURE is what RM0383 and RM0390 6.2.7 say it is, step by step: the
// HSE off always; SYSCLK to the HSI and the PLL off only where the HSE, bare
// or through the PLL, was the system clock. So one that lands while the PLL
// locks leaves PLLON set and the PLL without its input. The walk, its leads
// and how many must land inside: util/test_fall_walk.hpp.
//
// THE CRYSTAL AS EACH CALL BEGINS: running for init() and init(hz), called
// from the top rate; stopped for a round and for restore(), which start it.
// There eight leads are counted from RCC_CIR's HSERDYF, "set by hardware when
// External high-speed clock becomes stable and HSERDYDIE is set", and its
// interrupt, so that some land in the PLL's lock whatever the start took.
//
// HOW MANY AHEAD OF THE CRYSTAL'S START (ahead_least). From the sequence's
// first store (switching_ raised, in enter()) to the store that sets HSEON the
// release listing for the STM32F411 runs 86 instructions, each a cycle of HCLK
// at the least. The first lead lands 26 counts after the timer is read
// (FallTimer::arming and 10), the sequence opens 17 instructions after that
// read at the least. The timer counts HCLK, or half of it where the rate left
// has PCLK1 at a quarter of HCLK (the STM32F446's 180 MHz): there the leads
// are 20 cycles apart, the first 52 - 17 = 35 cycles into the stretch, the
// third 75, the fourth past it. One of the three the kernel tick's handler may
// hold past the store: 2.
//
//
// restore() is walked from the state a Stop leaves (RM0383 5.3, RM0390 5.3:
// SYSCLK on the HSI, the PLL, the HSE and over-drive off), staged with Rcc's
// verbs: no letter here arms a Stop.
//
// A FAILURE NOBODY HAS FOLLOWED, under restore(): at 84 MHz from the HSI,
// the crystal still on, as a switch away from it leaves it, a failure moves
// nothing (6.2.7) and the record is 84 MHz, whose first rate in the pack is
// the crystal's. After a Stop SYSCLK is on the HSI, and the rate the record
// names is the dead one: restore() must enter nothing and record the HSI.

/// What a Stop leaves, over-drive with it.
bool stage_stop_exit() { return stage_fall() && Pwr::over_drive_exit(); }

struct Stage {
    using Clock = SysClock;
    using Ruler = ::Ruler;
    using Timer = FallTimer;
    static bool on_crystal() {
        const SysclkSource s = Rcc::sysclk_status();
        return s == SysclkSource::hse || (s != SysclkSource::hsi && (RCC->PLLCFGR & RCC_PLLCFGR_PLLSRC) != 0u);
    }
    static bool fall() {
        if (on_crystal()) {
            return stage_fall();
        }
        Rcc::hse_enable(false, false);
        return true;
    }
    static bool parked() {
        return Rcc::sysclk_status() == SysclkSource::hsi && (RCC->CFGR & RCC_CFGR_HPRE) == 0u &&
               (RCC->CR & (RCC_CR_HSEON | RCC_CR_PLLON)) == 0u;
    }
    static uint32_t tick_hz() { return (SysTick->LOAD + 1u) * 1000u; }
    static bool crystal_on() { return (RCC->CR & RCC_CR_HSEON) != 0u; }
    static bool pll_on() { return (RCC->CR & RCC_CR_PLLON) != 0u; }
    static bool locking() {
        return (RCC->CR & (RCC_CR_HSERDY | RCC_CR_PLLON | RCC_CR_PLLRDY)) == (RCC_CR_HSERDY | RCC_CR_PLLON);
    }
    /// From the ready interrupt to PLLON the release listing has the ratio's
    /// write alone, under 160 counts with the interrupt's own tail, and the
    /// lock then lasts 75 us at the least (the STM32F411's data sheet, its
    /// main PLL table), 1,200 counts at 16 MHz: of 8 leads out to 336, 40
    /// apart, five land in it.
    static constexpr uint32_t ready_step = 40u;
    static void ready_line(bool on) {
        Nvic::disable(RCC_IRQn);
        RCC->CIR = on ? RCC_CIR_HSERDYIE | RCC_CIR_HSERDYC : RCC_CIR_HSERDYC;
        if (on) {
            (void)RCC->CIR;   // the clear has reached the RCC before the line's pending bit is dropped
            Nvic::clear_pending(RCC_IRQn);
            Nvic::enable(RCC_IRQn);
        }
    }
};
using Falls = FallWalk<Stage>;
constexpr uint8_t ahead_least = 2u;

/// The failures inside init(hz), in main() before the first clock round:
/// from run_begins() on init(hz) is refused, and a round begins the run.
FallWalk<Stage>::Walk at_rate{};

void walk_init_at_rate() {
    at_rate = Falls::along(false, false, false, [] { return SysClock::init(); },
                           [] { return SysClock::init<Top::hz>(); });
    // init() tells no user the rate: the console and the tick, left where
    // the last failure's follow_failure() put them, are bound again.
    at_rate.sound = SysClock::init() && Serial::init(clock, 115200) && Ticker::init(clock) && at_rate.sound;
}

/// What the PLL does with its crystal stopped, the HSI the system clock
/// throughout: locked first and then left without its input, and started
/// without one. Read for the page, judged by nothing.
void pll_without_crystal() {
    (void)Round::set_index(hsi_index);
    Rcc::pll_enable(false);
    (void)Rcc::pll_wait(false);
    Rcc::hse_enable(true, hse_bypassed);
    const bool ready = Rcc::hse_wait_ready() && Rcc::pll_configure(Top::pll);
    Rcc::pll_enable(true);
    const bool locked = Rcc::pll_wait(true);
    Rcc::hse_enable(false, false);
    spin_us<Ruler>(2'000u);
    const bool kept = Rcc::pll_ready();
    Rcc::pll_enable(false);
    (void)Rcc::pll_wait(false);
    Rcc::pll_enable(true);
    spin_us<Ruler>(2'000u);
    const bool started = Rcc::pll_ready();
    Rcc::pll_enable(false);
    (void)Rcc::pll_wait(false);
    print(serial, "  the PLL, its crystal stopped after the lock (", ready && locked ? "locked" : "NOT LOCKED",
          "): ready ", kept ? "stands" : "falls", "; started without one: ", started ? "ready" : "never ready", crlf);
}

void te_failure_inside() {
    console_drain();
    const auto to_top = [] { return Round::set_index(top_index) == RateChange::done; };
    const auto to_hsi = [] { return Round::set_index(hsi_index) == RateChange::done; };
    // Where every round begins: the HSI, the crystal stopped as restore()
    // and a boot find it, where a switch away from it leaves it running.
    const auto to_rest = [&] {
        const bool there = to_hsi();
        Rcc::hse_enable(false, false);
        return there;
    };
    const Falls::Walk whole = Falls::along(false, false, false, to_top, [] { return SysClock::init(); });
    const Falls::Walk round = Falls::along(false, true, true, to_rest, to_top);
    const Falls::Walk restored = Falls::along(true, true, false, [&] { return to_top() && stage_stop_exit(); },
                                              [] { return SysClock::restore(); });
    bool sound = to_top() && Falls::fall_now();
    const Falls::End again = Falls::standing(SysClock::init());
    sound = SysClock::follow_failure() == RateChange::done && to_top() && sound;
    sound = Round::set_index(SysClock::index_of<Inner>()) == RateChange::done && sound;
    Rcc::hse_enable(true, hse_bypassed);   // it is on, left so by the switch; the letter does not rest on that
    sound = Rcc::hse_wait_ready() && sound;
    sound = Falls::fall_now() && SysClock::hz() == Inner::hz && stage_stop_exit() && sound;
    const Falls::End owed = Falls::standing(SysClock::restore());
    sound = SysClock::follow_failure() == RateChange::done && to_top() && sound;
    pll_without_crystal();
    sound = to_top() && sound;

    Falls::print_walk<Serial>("init()", whole);
    console_drain();
    Falls::print_walk<Serial>("init(hz)", at_rate);
    console_drain();
    Falls::print_walk<Serial>("a round's switch", round);
    console_drain();
    Falls::print_walk<Serial>("restore()", restored);
    console_drain();
    print(serial, "  a failure nobody followed, then init(): ");
    Falls::print_end<Serial>(again);
    print(serial, crlf, "  one at 84 MHz from the HSI, a Stop, then restore(): ");
    Falls::print_end<Serial>(owed);
    print(serial, crlf);
    bench.verdict("the failures staged along the whole of each sequence, ahead of the store that starts the crystal and "
                  "behind it, each followed and the top rate taken back",
                  Falls::spanned(whole, ahead_least) && Falls::spanned(at_rate, ahead_least) &&
                      Falls::spanned(round, ahead_least) && Falls::spanned(restored, ahead_least) && sound);
    bench.verdict("a failure inside init(): false, on the HSI, the crystal off, the record and the tick at its rate, "
                  "the state failed",
                  Falls::as_stated(whole));
    bench.verdict("the same inside init(hz)", Falls::as_stated(at_rate));
    bench.verdict("the same inside a round's switch, which answers failed", Falls::as_stated(round));
    bench.verdict("the same inside restore(), which answers true", Falls::as_stated(restored));
    bench.verdict("init() over a failure nobody has followed: false, and the same end", !again.answer && Falls::on_record(again));
    bench.verdict("restore() after a Stop, over a failure that had left the HSI's PLL running: true, and the same end",
                  owed.answer && Falls::on_record(owed));
}

void banner() {
    print(serial, crlf, "test_stm32f4_wait - the bus drivers' waits and the clock's sequences under a crystal's failure",
          crlf);
    bench.menu();
}

}   // namespace

#if defined(STM32F411xE)
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
#else
extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }
#endif
extern "C" void SysTick_Handler() { on_tick(); }
/// Each I2C host enables both of its lines at init().
extern "C" void I2C1_EV_IRQHandler() { (void)Wire::isr(); }
extern "C" void I2C1_ER_IRQHandler() { (void)Wire::error_isr(); }
#if defined(STM32F446xx)
extern "C" void FMPI2C1_EV_IRQHandler() { (void)Fmp::isr(); }
extern "C" void FMPI2C1_ER_IRQHandler() { (void)Fmp::error_isr(); }
#endif
/// TIM2's compare: letter e's failures.
extern "C" void TIM2_IRQHandler() { Falls::isr(); }
/// The crystal's ready flag: the leads counted from it.
extern "C" void RCC_IRQHandler() { Falls::ready_isr(); }
/// The select's falls on PB1, letter a's first one stamped.
extern "C" void EXTI1_IRQHandler() {
    const uint32_t now = brio::CycleCounter::now();
    if (SelWatch::pending()) {
        (void)SelWatch::clear();
        if (stamp_pads && sel_falls == 0u) {
            sel_cycles = now;
        }
        sel_falls = static_cast<uint16_t>(sel_falls + 1u);
    }
}
/// SCK's rises on PB3, letter a's first one stamped.
extern "C" void EXTI3_IRQHandler() {
    const uint32_t now = brio::CycleCounter::now();
    if (SckWatch::pending()) {
        (void)SckWatch::clear();
        if (stamp_pads && sck_rises == 0u) {
            sck_cycles = now;
        }
        sck_rises = static_cast<uint16_t>(sck_rises + 1u);
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    FallTimer::init();
    brio::enable_interrupts();
    walk_init_at_rate();

    bench.letter('a', "a crystal's fall inside the select's 250 us setup: from the top rate and the crystal undivided",
                 ta_fall_in_setup);
    bench.letter('b', "the select's setup refused with SysTick stopped, served with it running", tb_setup_refused);
    bench.letter('c', "I2C1's unstick() refused with SysTick stopped, served with it running", tc_unstick_refused);
#if defined(STM32F446xx)
    bench.letter('d', "FMPI2C1's unstick() refused with SysTick stopped, served with it running",
                 td_fmp_unstick_refused);
#endif
    bench.letter('e', "init(), init(hz), a round and restore() with a crystal's failure landing inside them",
                 te_failure_inside);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "the top rate" : "FAILED", " tick=",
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
            bench.handle(static_cast<char>(c));
        }
        bench.prompt();
    }
}
