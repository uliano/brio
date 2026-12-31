// test_stm32h5_wait - the bench suite for the waits the STM32H5's bus
// drivers time on the clock init() bound them to: the SPI host's select
// setup time (a Request's cs_setup_us, stm32h5/spi.hpp) and the I2C
// host's unstick() half bit (stm32h5/i2c.hpp). Each is a delay_us() on
// the clock itself (cortexm/delay.hpp's delay_bound()): a crystal's fall
// under the wait restarts it in full at the rate the fall left, and a wait
// the clock refuses - SysTick not running - is answered as a refusal,
// never taken for a wait served. And the clock's own sequences - init(),
// init(hz), a clock round, restore() - with a crystal's failure landing
// inside them.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The console is the board file's USART. The SPI host is
// SPI1 on PB3 (SCK), PB4 (MISO, its pull-up kept) and PB5 (MOSI), the JTAG
// pads the SWD probe does not use, its select a GPIO on PB1; the I2C host
// is I2C2 on PB10 and PB12 with the pads' own pull-ups: pads no wire of a
// pair reaches. The pads are their own witnesses: EXTI line 1 sees the
// select's falls, EXTI line 3 SCK's rises (the EXTI watches a pad in
// alternate mode too, stm32h5/exti.hpp). The rulers are LPTIM2 counting the
// board's 32.768 kHz LSE crystal and the core's cycle counter.
//
// THE CLOCK: three rates, 250 MHz from the 8 MHz crystal through PLL1, the
// HSI's 32 MHz and the bare crystal's 8 MHz, and in each PLL3 on the HSI at
// 48 MHz, a kernel clock no switch may stop (letter d). Every round is the power
// manager's (util/test_rate.hpp's RateRound).
//
// What is exercised, letter by letter:
//   a  THE SELECT'S SETUP UNDER A CRYSTAL'S FALL: a polled request with a
//      setup of 250 us, the fall staged from the tick inside the setup,
//      from 250 MHz (to a clock some eight times slower) and from the bare
//      8 MHz (to one four times faster): the setup on the wire, select's
//      fall to SCK's first rise, at least 250 us on the LSE, and the wait
//      after the fall started again in full in core cycles
//   b  THE SETUP REFUSED WITH SYSTICK STOPPED: start() answers spi_rejected
//      within the call, the select never fell, no SCK edge, the receive
//      buffer untouched; the same request with SysTick running, spi_ok,
//      one fall and eight rises
//   c  UNSTICK REFUSED WITH SYSTICK STOPPED: i2c_unstick_untimed, both pads
//      still the peripheral's; with SysTick running, 0 on a healthy wire
//   d  A START, A ROUND AND A RESTORE() UNDER A CRYSTAL'S FAILURE: the
//      failure staged at 60 delays along each of init(), init(hz), a round
//      from the HSI to 250 MHz, and restore() after a Stop's state
//      (util/test_fall_walk.hpp): false, false, failed, true, and each time
//      the HSI, the crystal and PLL1 off, the record and the tick at
//      32 MHz; through the round PLL3 keeps its lock. Then init(), and
//      restore() after a failure that left SYSCLK on the CSI, over one
//      nobody has followed. init(hz) is served only before the first round,
//      so its 60 are staged once, as the program starts, and every run of
//      the letter judges those. The boot line waits for them: each lies
//      behind a crystal's start, a PLL's lock and 2 ms at rest
// and `z` runs them all.
//
// build: boards = h523ce,h562rg,h562vg
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "board.hpp"
#include "kernel/time.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/exti.hpp"
#include "stm32h5/i2c.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/spi.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/tim.hpp"
#include "stm32h5/usart.hpp"
#include "util/i2c_bus.hpp"
#include "util/print.hpp"
#include "util/spi_bus.hpp"
#include "util/test_fall_walk.hpp"
#include "util/test_rate.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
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
static_assert(exti_lines_distinct<SelWatch, SckWatch>());

constexpr I2cPins twi_pins{.scl = {'B', 10, PinFunction::af4}, .sda = {'B', 12, PinFunction::af4}};
using Wire = I2cHost<2, twi_pins>;
using SclPad = Pin<'B', 10>;
using SdaPad = Pin<'B', 12>;

/// Letter d's timer: TIM2, 32 bits, undivided, on HCLK at every rate of
/// this stratum (the APBs at 1).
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
    /// function's release listing, PCLK1 being HCLK: the read's last cycle,
    /// the add, the load of TIM2_CR1 that tells set_compare() the range (1,
    /// 2 on the bus, the bridge's 1 or 2), its test and branches (6), the
    /// store (1) and its way over the bridge (4): 18. 24, the first lead 10
    /// above it.
    static constexpr uint32_t arming = 24u;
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

constexpr PllOutputs kernels{.pll3_q = 48'000'000, .pll3_root = PllRoot::hsi};
using Top = Clock<ClockSource::pll_hse, 250'000'000, board::hse_hz, HseMode::crystal, kernels>;
using Low = Clock<ClockSource::hsi, 32'000'000, board::hse_hz, HseMode::crystal, kernels>;
using Bare = Clock<ClockSource::hse, board::hse_hz, board::hse_hz, HseMode::crystal, kernels>;
using SysClock = DynamicClock<Rates<Top, Low, Bare>, Ticker, Serial, Host, Wire, Stamp>;
constexpr SysClock clock;
constexpr uint8_t top_index = SysClock::index_of<Top>();
constexpr uint8_t low_index = SysClock::index_of<Low>();
static_assert(SysClock::fallback_index() == low_index, "the fall lands on the pack's HSI rate");

using P = Managed<Stm32h5Platform<>, SysClock>;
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

bool lse_started = false;
bool lse_up = false;

/// The LSE crystal ready, waited for once and bounded: DS14258's tSU(LSE)
/// is 2 s typical, the bound 3 s; false is a failed verdict.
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

using L2 = Lptim<2>;

// ---- the pads' witnesses ------------------------------------------------------------------

volatile uint16_t sel_falls = 0;
volatile uint16_t sck_rises = 0;
/// Letter a's stamps: the select's first fall and SCK's first rise, each on
/// the cycle counter first and on LPTIM2 after it.
volatile bool stamp_pads = false;
volatile uint32_t sel_cycles = 0;
volatile uint32_t sck_cycles = 0;
volatile uint16_t sel_lse = 0;
volatile uint16_t sck_lse = 0;
volatile bool sel_lse_read = false;
volatile bool sck_lse_read = false;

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
/// MISO pad pulled up, so that every frame it receives with nothing on the
/// pad reads 0xFF.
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
// (RM0481 11.4.10: SYSCLK to the HSI at the HSIDIV it holds, the HSE and
// PLL1 off; the scale, the prescalers and the latency kept) and runs the
// failure body whole through its flag's seam (SysClock::failure_isr<
// StagedCss>(), a flag that stands and a clear that clears nothing). The
// body records the fall - the HSI's 32 MHz, the pack's `Low` - and
// restarts the tick there: a new SysTick LOAD and VAL cleared, under the
// host's setup wait. The wait must see it (the clock's rate_changes()
// moved) and start again in full at 32 cycles a microsecond.
//
// The request: one frame, polled, the select PB1, a setup of 250 us, SCK
// at the kernel's /16 (SPI1's kernel is the HSI's 32 MHz in either rate,
// so the fall does not move SCK: 2 MHz, a half bit of 0.25 us). It starts
// when SysTick's VAL is 60 to 100 us before the wrap; start()'s path up to
// the select's fall is some 150 instructions (the judge of the setup,
// cortexm/delay.hpp's delay_admits(), and the select), under 30 us at the
// bare 8 MHz, so the fall lands 30 to 100 us into the setup - inside it;
// the tick's handler checks that it did (the select low, no SCK rise yet,
// main inside the call).
//
// THE RULERS. LPTIM2 on the LSE through /1, in periods of P = 1 / 32768 s
// = 30.518 us, which no change of HCLK moves; and the cycle counter, which
// counts the core's cycles at whatever rate the core runs. Four stamps,
// each on both: s at the select's fall (EXTI line 1's handler), h0 and h1
// at the tick handler's entry and exit, e at SCK's first rise (EXTI line
// 3's handler).
//
// THE BOUNDS, DERIVED.
//  - The setup on the wire, select's fall to SCK's first rise, AT LEAST
//    the 250 us asked, read on LPTIM2: the span s..e is T + Le - Ls, Ls
//    and Le the stamps' lateness after their edges. Ls is the EXTI
//    entry (12 cycles) and the handler up to its LPTIM2 read (under 52
//    instructions, the cycle counter's read and the count's two reads
//    among them): under 64 cycles, 8 us at the bare 8 MHz, the slowest
//    rate a select falls at. Le only lengthens the span. A span read as n
//    periods is a time with (n - 1) P < span < (n + 1) P, so T >= 250 us
//    reads n > (250 - 8) / 30.518 - 1 = 6.93: n >= 7. The repaired setup
//    lasts the 30 to 100 us before the fall, the handler, and 8000 HSI
//    cycles after it - at least 8000 / (32 MHz x 1.016) = 246.1 us at the
//    HSI's fastest (DS14258's 1.6 % over voltage and temperature) - so
//    over 276 us: n >= 8. The wait of the tree before the binding read the
//    cleared VAL as a period gone by and answered at its next poll: T is
//    the 30 to 100 us before the fall and the handler (some tens of us),
//    under 150 us, read as n < 150 / 30.518 + 1 = 5.9 with Le's few us:
//    at most 6 - the verdict fails it.
//  - The wait after the fall alone, h1 to e in core cycles: the restart
//    counts 8000 cycles (250 us at the record's 32 MHz) from a VAL read
//    after h1, and e is stamped after SCK's rise, so e - h1 >= 8000
//    whatever the HSI's own error (the counter counts the HSI's cycles).
//    Above them: the handler's tail after h1, the interrupted turn's rest
//    and the restart (under 40 instructions), the wait's last turn, its
//    exit and the host's path from the setup to SCK's first rise (the
//    block enabled, CSTART, the frame written, half a bit of 4 kernel
//    cycles: under 150 instructions), one tick's handler at most (the
//    tick's period is 1 ms, the setup 250 us; Ticker::tick() under 100
//    cycles) and EXTI line 3's entry and stamp (under 30): under 1000
//    cycles, so e - h1 < 16000, twice the count, holds with room. A wait
//    that counted at the stale rate reads 250 x 250 = 62500 from 250 MHz
//    and 2000 from 8 MHz; one that ended at once, under 1000.
//  - After the body: the record the HSI's rate (its index, 32 MHz, the
//    state `failed`) and SysTick's reload 31999; the request ended within
//    the call, spi_ok; follow_failure() done (no kernel PLL in this pack);
//    the round back to 250 MHz done.
// The span before the fall (s to h0) and the handler's own (h0 to h1) are
// printed, not judged.
struct StagedCss {
    static bool css_failed() { return true; }
    static void clear_css() {}
};

constexpr uint8_t fall_setup_us = 250u;
constexpr uint32_t fall_lead_lo_us = 60u;
constexpr uint32_t fall_lead_hi_us = 100u;
constexpr uint16_t fall_whole_min = 7u;          // (250 - 8) / 30.518 - 1 = 6.93
constexpr uint32_t fall_after_min = 250u * 32u;  // 8000 cycles at the record's 32 MHz
constexpr uint32_t fall_after_max = 2u * fall_after_min;   // 8000 + under 1000 of overhead < 2 x 8000 = 16000

volatile bool fall_armed = false;
volatile bool fall_in_call = false;   // main is inside start()
volatile bool fall_inside = false;    // the handler found the setup running
volatile bool fall_staged = false;
volatile bool fall_body = false;
volatile uint32_t fall_h0 = 0;
volatile uint32_t fall_h1 = 0;
volatile uint16_t fall_h0_lse = 0;
volatile uint16_t fall_h1_lse = 0;
volatile bool fall_h_read = false;

/// What 11.4.10 leaves: SYSCLK on the HSI, PLL1 and the HSE off. False
/// when a bounded wait ran out.
bool stage_fall() {
    Rcc::hsi_enable(true);
    bool ok = Rcc::hsi_wait_ready();
    Rcc::sysclk_select(SysclkSource::hsi);
    ok = Rcc::sysclk_wait(SysclkSource::hsi) && ok;
    Rcc::pll1_enable(false);
    ok = Rcc::pll1_wait(false) && ok;
    Rcc::hse_disable();
    return ok && Rcc::sysclk_status() == SysclkSource::hsi;
}

/// The tick's handler, and the staged fall when letter a armed it.
void on_tick() {
    Ticker::tick();
    if (fall_armed) {
        fall_armed = false;
        fall_h0 = CycleCounter::now();
        const std::optional<uint16_t> h0 = L2::count();
        fall_inside = fall_in_call && sel_falls == 1u && sck_rises == 0u && !CsPin::read();
        fall_staged = stage_fall();
        fall_body = SysClock::failure_isr<StagedCss>();
        const std::optional<uint16_t> h1 = L2::count();
        fall_h0_lse = h0.value_or(0);
        fall_h1_lse = h1.value_or(0);
        fall_h_read = h0.has_value() && h1.has_value();
        fall_h1 = CycleCounter::now();
    }
}

struct FallRun {
    bool from_done = false;
    bool host = false;
    bool phased = false;
    bool inside = false;
    bool read = false;
    bool served = false;
    bool staged = false;
    bool body = false;
    bool record = false;
    bool followed = false;
    bool back = false;
    uint16_t whole = 0;    // LSE periods, s to e
    uint16_t before = 0;   // LSE periods, s to h0
    uint16_t handler = 0;  // LSE periods, h0 to h1
    uint32_t after = 0;    // core cycles, h1 to e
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
    fall_h_read = false;
    sel_lse_read = false;
    sck_lse_read = false;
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
    f.record = SysClock::state() == ClockState::failed && SysClock::rate_index() == low_index &&
               SysClock::hz() == Low::hz && SysTick->LOAD == Low::hz / 1000u - 1u;
    f.read = fall_h_read && sel_lse_read && sck_lse_read;
    f.whole = static_cast<uint16_t>(sck_lse - sel_lse);
    f.before = static_cast<uint16_t>(fall_h0_lse - sel_lse);
    f.handler = static_cast<uint16_t>(fall_h1_lse - fall_h0_lse);
    f.after = sck_cycles - fall_h1;
    f.followed = SysClock::follow_failure() == RateChange::done;
    console_drain();
    f.back = Round::set_index(top_index) == RateChange::done;
    Host::release();
    print(serial, "  from ", SysClock::rate_hz(from), " Hz: the setup ", f.served ? "served" : "NOT SERVED", " in ",
          f.whole, " LSE periods (at least ", fall_whole_min, "): ", f.before, " before the fall, ", f.handler,
          " in the handler; after the fall ", f.after, " core cycles (", fall_after_min, " .. ", fall_after_max, ")",
          f.staged ? "" : ", STAGING FAILED", f.body ? "" : ", THE BODY ANSWERED FALSE",
          f.record ? "" : ", THE RECORD WRONG", f.phased ? "" : ", NOT PHASED",
          f.inside ? "" : ", THE FALL OUTSIDE THE SETUP", f.read ? "" : ", A RULER READ FAILED", crlf);
    return f;
}

void ta_fall_in_setup() {
    if (!cycle_counter_up() || !need_lse()) {
        return;
    }
    L2::init();
    L2::kernel_clock(LptimClock::lse);
    const bool ruler = lptim_bring_up<L2>({.prescaler = LptimPrescaler::div1}, 0u, 0xFFFFu) && L2::start_continuous();
    const FallRun slower = fall_from(top_index);
    const FallRun faster = fall_from(SysClock::index_of<Bare>());
    L2::release();
    auto setup = [](const FallRun& f) {
        return f.from_done && f.host && f.phased && f.inside && f.read && f.staged && f.body && f.record &&
               f.served && f.followed && f.back;
    };
    auto whole = [](const FallRun& f) { return f.read && f.whole >= fall_whole_min; };
    auto after = [](const FallRun& f) { return f.after >= fall_after_min && f.after < fall_after_max; };
    bench.verdict("LPTIM2 counting the LSE", ruler);
    bench.verdict("each fall staged inside the setup: the rate left reached, the host up, the request phased, the "
                  "fall after the select and before SCK, every ruler read answered, SYSCLK on the HSI with PLL1 and "
                  "the crystal off, the body true, the record the HSI's 32 MHz with SysTick's reload 31999, the "
                  "request ended spi_ok in the call, follow_failure() done, the round back to 250 MHz done",
                  setup(slower) && setup(faster));
    bench.verdict("a fall to a slower clock (250 -> 32 MHz): select to SCK at least 250 us (7 LSE periods)",
                  whole(slower));
    bench.verdict("a fall to a FASTER clock (8 -> 32 MHz): select to SCK at least 250 us (7 LSE periods)",
                  whole(faster));
    bench.verdict("both falls: the setup after the fall started again in full, 8000 .. 15999 core cycles to SCK",
                  after(slower) && after(faster));
}

// =============================================================================
// b - the select's setup refused with SysTick stopped
// =============================================================================
//
// SysTick's ENABLE cleared by hand - what a program that runs a request
// before its ticker starts has, the reachable case (stm32h5/spi.hpp, "THE
// SELECT'S SETUP TIME") - then a request with a setup of 100 us: start()
// must end within the call with spi_rejected and move nothing - the select
// never falls (EXTI line 1 counts no fall, its output latch high), SCK
// never rises (line 3 counts none), the receive byte keeps its fill 0xEE.
// SysTick back, the same request must run: spi_ok, one fall, eight rises
// (a frame of eight bits in mode 0), the byte the pulled-up MISO's 0xFF.
// Every count is exact: nothing else drives these pads.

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
    bench.verdict("the host up at 250 MHz", up);
    bench.verdict("SysTick stopped: start() ends in the call with spi_rejected, the select never fell (no fall, "
                  "latch high), no SCK rise, the receive byte untouched",
                  off.ended && off.status == spi_rejected && off.falls == 0u && off.latch_high && off.rises == 0u &&
                      off.rx == 0xEEu);
    bench.verdict("SysTick running: the same request ends spi_ok, one select fall, eight SCK rises, 0xFF received",
                  on.ended && on.status == spi_ok && on.falls == 1u && on.latch_high && on.rises == 8u &&
                      on.rx == 0xFFu);
}

// =============================================================================
// c - unstick() refused with SysTick stopped
// =============================================================================
//
// The I2C host up on a healthy wire (both pads pulled up, nothing else on
// them), SysTick's ENABLE cleared by hand: unstick() must answer
// i2c_unstick_untimed and leave both pads with the peripheral (alternate
// mode, has_function()); SysTick back, it must answer 0 - SDA high, nothing
// stuck, nothing pulsed - with both pads handed back to the peripheral.

void tc_unstick_refused() {
    console_drain();
    const bool up = Round::set_index(top_index) == RateChange::done && Wire::init(clock);
    SclPad::pull(PinPull::up);
    SdaPad::pull(PinPull::up);
    const uint32_t ctrl = SysTick->CTRL;
    SysTick->CTRL = ctrl & ~SysTick_CTRL_ENABLE_Msk;
    const uint8_t off = Wire::unstick();
    SysTick->CTRL = ctrl;
    const bool pads_off = SclPad::has_function() && SdaPad::has_function();
    const uint8_t on = Wire::unstick();
    const bool pads_on = SclPad::has_function() && SdaPad::has_function();
    Wire::release();
    print(serial, "  SysTick stopped: unstick() ", off, ", pads ", pads_off ? "the peripheral's" : "MOVED",
          "; SysTick running: ", on, ", pads ", pads_on ? "the peripheral's" : "MOVED", crlf);
    bench.verdict("the I2C host up at 250 MHz", up);
    bench.verdict("SysTick stopped: unstick() answers i2c_unstick_untimed, both pads still the peripheral's",
                  off == i2c_unstick_untimed && pads_off);
    bench.verdict("SysTick running: unstick() answers 0 on the healthy wire, both pads the peripheral's",
                  on == 0u && pads_on);
}

// =============================================================================
// d - a start, a round and a restore() under a crystal's failure
// =============================================================================
//
// THE FAILURE is what RM0481 11.4.10 says it is: SYSCLK to the HSI whatever
// fed it (STOPWUCK clear), the HSE off, and every PLL on it off - PLL1 here,
// PLL3 running on from the HSI. One that lands while PLL1 locks therefore
// finds its wait run out, and not a PLL with no input. The walk, its leads
// and how many must land inside: util/test_fall_walk.hpp.
//
// THE CRYSTAL AS EACH CALL BEGINS: running for init() and init(hz), called
// from the top rate; stopped for a round and for restore(), which start it.
// There eight leads are counted from RCC_CIFR's HSERDYF, set when the HSE
// becomes stable with HSERDYIE set (11.8.17), and its interrupt, so that some
// land in PLL1's lock whatever the start took.
//
// HOW MANY AHEAD OF THE CRYSTAL'S START (ahead_least). From the sequence's
// first store (switching_ raised) to the store that sets HSEON the release
// listing runs more than 140 instructions (the latency written and read back,
// the HSI asked for and awaited, SW, PLL1's stop, the voltage scale read). The
// Cortex-M33 issues two a cycle at the most, so 70 cycles of HCLK, which the
// timer counts, at the least. The first lead lands 34 counts after the timer is
// read (FallTimer::arming and 10) and the sequence opens 19 instructions, 9
// cycles, after that read at the least, so it lands at most 25 into the
// stretch and the fifth at most 65. One of them the kernel tick's handler may
// hold past the store: 4.
//
//
// restore() is walked from the state a Stop leaves (11.4.9, 10.5.2: every
// PLL and the HSE off, SYSCLK on the HSI), staged with Rcc's verbs: no letter
// here arms a Stop. The voltage scale stays where it was, where a Stop
// leaves VOS3.
//
// A FAILURE NOBODY HAS FOLLOWED, under restore(), as STOPWUCK leaves it:
// SYSCLK on the CSI at 4 MHz, the HSI off. The pack's smallest rate at or
// above 4 MHz is the bare crystal's 8, so the record names the dead root:
// restore() must enter the HSI instead.

/// What a Stop leaves: stage_fall()'s state, PLL3 off with the rest.
bool stage_stop_exit() {
    const bool ok = stage_fall();
    Rcc::pll_enable(3, false);
    return Rcc::pll_wait(3, false) && ok;
}

/// What 11.4.10 leaves after a Stop under STOPWUCK: that state on the CSI,
/// the HSI off.
bool stage_fall_to_csi() {
    Rcc::csi_start();
    bool ok = Rcc::csi_wait_ready() && stage_stop_exit();
    Rcc::sysclk_select(SysclkSource::csi);
    ok = Rcc::sysclk_wait(SysclkSource::csi) && ok;
    Rcc::hsi_enable(false);
    return ok && Rcc::sysclk_status() == SysclkSource::csi;
}

struct Stage {
    using Clock = SysClock;
    using Ruler = ::Ruler;
    using Timer = FallTimer;
    static bool on_crystal() {
        const SysclkSource s = Rcc::sysclk_status();
        return s == SysclkSource::hse || (s == SysclkSource::pll1 && Rcc::pll1_source() == 3u);
    }
    static bool fall() { return stage_fall(); }
    static bool parked() {
        return Rcc::sysclk_status() == SysclkSource::hsi && (RCC->CFGR2 & RCC_CFGR2_HPRE) == 0u &&
               (RCC->CR & (RCC_CR_HSEON | RCC_CR_PLL1ON)) == 0u;
    }
    static uint32_t tick_hz() { return (SysTick->LOAD + 1u) * 1000u; }
    static bool crystal_on() { return (RCC->CR & RCC_CR_HSEON) != 0u; }
    static bool pll_on() { return (RCC->CR & RCC_CR_PLL1ON) != 0u; }
    static bool locking() {
        return (RCC->CR & (RCC_CR_HSERDY | RCC_CR_PLL1ON | RCC_CR_PLL1RDY)) == (RCC_CR_HSERDY | RCC_CR_PLL1ON);
    }
    /// From the count that arms a lead, in the ready interrupt, to PLL1ON:
    /// in a round 271 to 322 counts on the STM32H523 (24 calls), the
    /// interrupt's tail and PLL1's ratio, some 64 instructions in the release
    /// listing; in restore(), which finds PLL3 stopped, 400 to 428, because
    /// revive() waits for its flag and writes its ratio too, some 110
    /// instructions more. PLL1's lock lasts 1,313 to 1,340 counts (41 us at
    /// 32 MHz). So for both entries the lock runs from count 428 at the
    /// latest to 271 + 1,313 = 1,584 at the earliest. The leads lie at
    /// arming + n x 160, 184 to 1,304: the third, 504, and the five behind it
    /// land in the lock, 76 counts past its latest start and 280 ahead of its
    /// earliest end; of a stretch twice as long, 856, three still would.
    static constexpr uint32_t ready_step = 160u;
    static void ready_line(bool on) {
        Nvic::disable(RCC_IRQn);
        RCC->CIER = on ? RCC->CIER | RCC_CIER_HSERDYIE : RCC->CIER & ~RCC_CIER_HSERDYIE;
        RCC->CICR = RCC_CICR_HSERDYC;
        if (on) {
            (void)RCC->CIFR;   // the clear has reached the RCC before the line's pending bit is dropped
            Nvic::clear_pending(RCC_IRQn);
            Nvic::enable(RCC_IRQn);
        }
    }
};
using Falls = FallWalk<Stage>;
constexpr uint8_t ahead_least = 4u;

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

void td_failure_inside() {
    console_drain();
    const auto to_top = [] { return Round::set_index(top_index) == RateChange::done; };
    const auto to_hsi = [] { return Round::set_index(low_index) == RateChange::done; };
    // Where every round begins: the HSI, the crystal stopped as restore()
    // and a boot find it.
    const auto to_rest = [&] {
        const bool there = to_hsi();
        Rcc::hse_disable();
        return there;
    };
    const Falls::Walk whole = Falls::along(false, false, false, to_top, [] { return SysClock::init(); });
    const Falls::Walk round =
        Falls::along(false, true, true, to_rest, to_top, [] { return Rcc::pll_ready(3); });
    const Falls::Walk restored = Falls::along(true, true, false, [&] { return to_top() && stage_stop_exit(); },
                                              [] { return SysClock::restore(); });
    bool sound = to_top() && Falls::fall_now();
    const Falls::End again = Falls::standing(SysClock::init());
    sound = SysClock::follow_failure() == RateChange::done && to_top() && sound;
    sound = stage_fall_to_csi() && SysClock::failure_isr<StagedCss>() && SysClock::hz() == csi_hz && sound;
    const Falls::End owed = Falls::standing(SysClock::restore());
    sound = SysClock::follow_failure() == RateChange::done && to_top() && sound;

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
    print(serial, crlf, "  one that left SYSCLK on the CSI, then restore(): ");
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
    bench.verdict("the same inside a round's switch, which answers failed, PLL3 on the HSI still locked", Falls::as_stated(round));
    bench.verdict("the same inside restore(), which answers true", Falls::as_stated(restored));
    bench.verdict("init() over a failure nobody has followed: false, and the same end", !again.answer && Falls::on_record(again));
    bench.verdict("restore() over a failure that had left SYSCLK on the CSI: true, and the same end",
                  owed.answer && Falls::on_record(owed));
}

void banner() {
    print(serial, crlf, "test_stm32h5_wait - the bus drivers' waits and the clock's sequences under a crystal's failure",
          crlf);
    bench.menu();
}

}   // namespace

extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
/// The I2C host enables both of its instance's lines at init().
extern "C" void I2C2_EV_IRQHandler() { (void)Wire::isr(); }
extern "C" void I2C2_ER_IRQHandler() { (void)Wire::error_isr(); }
extern "C" void SysTick_Handler() { on_tick(); }
/// TIM2's compare: letter d's failures.
extern "C" void TIM2_IRQHandler() { Falls::isr(); }
/// The crystal's ready flag: the leads counted from it.
extern "C" void RCC_IRQHandler() { Falls::ready_isr(); }
/// The select's falls on PB1, letter a's first one stamped.
extern "C" void EXTI1_IRQHandler() {
    const uint32_t now = brio::CycleCounter::now();
    if (SelWatch::falling_pending()) {
        (void)SelWatch::clear();
        if (stamp_pads && sel_falls == 0u) {
            sel_cycles = now;
            const std::optional<uint16_t> c = L2::count();
            sel_lse = c.value_or(0);
            sel_lse_read = c.has_value();
        }
        sel_falls = static_cast<uint16_t>(sel_falls + 1u);
    }
}
/// SCK's rises on PB3, letter a's first one stamped.
extern "C" void EXTI3_IRQHandler() {
    const uint32_t now = brio::CycleCounter::now();
    if (SckWatch::rising_pending()) {
        (void)SckWatch::clear();
        if (stamp_pads && sck_rises == 0u) {
            sck_cycles = now;
            const std::optional<uint16_t> c = L2::count();
            sck_lse = c.value_or(0);
            sck_lse_read = c.has_value();
        }
        sck_rises = static_cast<uint16_t>(sck_rises + 1u);
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    lse_started = brio::Rcc::lse_enable(brio::LseDrive::medium_high);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    FallTimer::init();
    brio::enable_interrupts();
    walk_init_at_rate();

    bench.letter('a', "a crystal's fall inside the select's 250 us setup: from 250 and from 8 MHz, timed on the LSE",
                 ta_fall_in_setup);
    bench.letter('b', "the select's setup refused with SysTick stopped, served with it running", tb_setup_refused);
    bench.letter('c', "unstick() refused with SysTick stopped, served with it running", tc_unstick_refused);
    bench.letter('d', "init(), init(hz), a round and restore() with a crystal's failure landing inside them",
                 td_failure_inside);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "250 MHz" : "FAILED", " tick=",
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
