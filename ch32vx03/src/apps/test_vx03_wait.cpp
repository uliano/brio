// test_vx03_wait - the bench suite for a busy-wait whose core changes rate
// under it, and for the waits the bus drivers make on the clock init()
// bound them to: qingke/delay.hpp's delay_us() over ch32vx03/clock.hpp's
// DynamicClock, the SPI host's select setup (a Request's cs_setup_us,
// ch32vx03/spi.hpp) and the I2C host's unstick() half bit
// (ch32vx03/i2c.hpp). A crystal's fall under a wait restarts it in full at
// the rate the fall left, and a wait asked where no rate can be promised is
// refused, never served short.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The console is USART1 on PA9/PA10. The SPI host is SPI1
// on its first column (SCK PA5, MISO PA6, MOSI PA7), its select a GPIO on
// PB9, a pad with no wire; the I2C host is I2C1 on PB6 and PB7, whose
// wire no letter needs pulled up: letter d asks for a refusal and tells it
// from every other answer.
//
// THE CLOCK: 96 MHz from the board's 8 MHz crystal through the PLL (the I2C
// host takes a PCLK1 of 60 MHz at the most, RM 19.12.2's FREQ, so not 144), the
// crystal undivided, and the bare HSI at 8 MHz, the rate a crystal's fall
// lands on (RM 3.3.6). No rate of this family on this crystal falls to a
// FASTER one: the fall keeps HPRE (3.3.6 moves SYSCLK alone), so it goes to
// 8 MHz over the divider the failed rate had, the crystal's own figure or
// less. A faster landing takes a crystal below 8 MHz, which these boards do
// not fit; a wait whose rate moves UP under it is test_vx03_rubato_clock's,
// staged by a clock round, and the arithmetic of both directions is the
// host's (test/test_qingke_delay).
//
// TWO RULERS.
//  - TIM2, on HCLK over 8, read at the move's entry and at its end: two
//    spans, each at the rate the core ran it at (util/test_cut_wait.hpp).
//    The fall moves its pace, and that is why it is read in two.
//  - THE WALL, which the fall does not move: the RTC on the board's
//    32.768 kHz crystal over 2, 61 us a count. No switch of SYSCLK touches
//    the LSE (3.3.2.3, 3.3.4). Coarse, so it only tells the wait asked from
//    one that ended at the fall. Letter a proves it runs before judging on
//    it and fails naming it when it does not.
//
// What is exercised, letter by letter:
//   a  A CRYSTAL'S FALL INSIDE delay_us(), 96 MHz to 8 MHz and from the
//      bare crystal to the HSI at the same 8 MHz: never early on either
//      ruler, and started again in full after the fall
//   b  THE SAME FALL INSIDE AN SPI SELECT'S SETUP: the request served, its
//      setup never short
//   c  THE SETUP REFUSED WITH THE COUNTER STOPPED: start() answers
//      spi_rejected, the select never fell, nothing received; the same
//      request with the counter running, spi_ok
//   d  UNSTICK REFUSED WITH THE COUNTER STOPPED: i2c_unstick_untimed, and
//      another answer with it running
//   e  A HANDLER'S delay_us() INSIDE A SWITCH refused, outside one served
//      (util/test_rate.hpp's switch_refusal_letter)
//   f  A HANDLER'S delay_us() IN A STOP'S WAKE WINDOW refused, over two
//      Stops under one arm (util/test_rate.hpp's stop_refusal_verdicts).
//      THE NET: the letter arms the independent watchdog, about 3 s, fed by
//      the tick, which a Stop stops: a Stop its alarm does not end ends in
//      a reset, and the boot line says so. It runs on to the next reset.
//   g  RESTORE() AND A CRYSTAL'S FALL: a fall nobody has followed, and one
//      landing inside restore() - while the crystal starts and while the
//      PLL locks: true each time, SYSCLK on the HSI, the crystal off, the
//      record the silicon's
//   h  A START AND A CRYSTAL'S FALL: falls at fixed delays along init() and
//      init(hz) called again over the running tree, and along a clock round
//      from the HSI: false (the round: failed), SYSCLK on the HSI, the
//      crystal off, the record the silicon's, state() failed. Here
//      the fall does what RM 3.3.6 says to the letter: the PLL stopped only
//      where it is the system clock. init(hz) is served only until the first
//      clock round, so its falls are staged as the program starts and the
//      letter judges that reading. Then init() over a fall nobody has
//      followed: the same end, the kernel tick at the rate the core runs.
//      And after a fall that was followed, read as the program starts too:
//      init(hz) refused with nothing done, init() the crystal's 96 MHz back and
//      the tick at its rate
//   i  A FALL WHILE THE RATE IS TOLD: a clock user listed ahead of the tick
//      makes the fall in its commit(), so the tick is told the root's 96 MHz
//      behind the failure body: in a clock round to 96 MHz, every user told,
//      and in a round to a root that never starts, gone back to 96 MHz, the
//      tick alone. The round `failed`, SYSCLK on the HSI, the record the
//      silicon's, state() failed, the tick at the rate the core runs. Then
//      init() after a fall followed with a root that never starts: false, the
//      HSI's own rate kept
// and `z` runs them all.
//
// build: boards = v203c8,v303cb
// build: monitor_speed = 115200

#include <stdint.h>
#include <type_traits>

#include "board.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/delay.hpp"
#include "ch32vx03/exti.hpp"
#include "ch32vx03/i2c.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/reset.hpp"
#include "ch32vx03/rtc.hpp"
#include "ch32vx03/sleep.hpp"
#include "ch32vx03/spi.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/tim.hpp"
#include "ch32vx03/usart.hpp"
#include "ch32vx03/watchdog.hpp"
#include "util/i2c_bus.hpp"
#include "util/print.hpp"
#include "util/spi_bus.hpp"
#include "util/test_cut_wait.hpp"
#include "util/test_fall_walk.hpp"
#include "util/test_rate.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using Base = Ch32vx03Platform<>;
using Serial = Uart<1, Base>;
constexpr Serial serial;

// ---- the users the clock lists -----------------------------------------------------

constexpr SpiPins spi_pins = spi_pins_for(1, 0);
using Host = SpiHost<1, spi_pins>;
using CsPin = Pin<'B', 9>;
using SelWatch = ExtInt<CsPin>;
using Wire = I2cHost<1>;

/// The handler letters e and f ask their wait from: TIM3's vector, its
/// block never clocked, made pending by software (RM 9.5.2.3's PFIC_IPSR).
struct PendTim3 {
    static void pend() {
        Pfic::set_pending(Irq::tim3);
        __asm__ volatile("fence\n nop\n nop");
    }
};
using WaitCheck = WaitProbe<PendTim3>;

// ---- the clock ------------------------------------------------------------------------

using Top = Clock<ClockSource::pll, 96'000'000, board::xtal_hz>;
using Bare = Clock<ClockSource::crystal, board::xtal_hz, board::xtal_hz>;
using Hsi = Clock<ClockSource::internal, 8'000'000>;
/// Letter i's fall, ahead of the tick in the order the users are told.
void told_fall();
using ToldFall = NamedFallWhileTold<told_fall>;
using SysClock = DynamicClock<Rates<Top, Bare, Hsi>, ToldFall, Ticker, Serial, Host, Wire, WaitCheck>;
constexpr SysClock clock;
constexpr uint8_t top_index = SysClock::index_of<Top>();
constexpr uint8_t bare_index = SysClock::index_of<Bare>();
constexpr uint8_t hsi_index = SysClock::index_of<Hsi>();
static_assert(SysClock::fallback_index() == hsi_index, "the fall lands on the pack's bare HSI rate");

using P = Managed<Base, SysClock>;
using Round = RateRound<P>;
using Site = Ch32vx03SleepSite<SysClock>;

TestBench<Serial> bench;

/// The ruler of the suite's time-outs: the kernel tick's cycles, converted
/// at the TOP rate. At a lower one a budget lasts longer in wall time,
/// harmless for a time-out; no span is judged on it.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return Top::hz; }
};
static_assert(CycleRuler<Ruler>);

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

// ---- the two rulers of a cut wait ----------------------------------------------------------

using Watch = Tim<2>;
constexpr uint32_t watch_divider = 8u;
/// TIM2's clock is HCLK at every rate here: PCLK1 is HCLK / 2 at 96 MHz
/// and the timer doubles a divided bus (RM 3.3.2), PCLK1 is HCLK at 8 MHz,
/// and the fall leaves PPRE1 at /2 over 8 MHz, doubled the same way.
static_assert(Watch::clock_hz(Top{}) == Top::hz && Watch::clock_hz(Bare{}) == Bare::hz);
uint16_t watch() { return static_cast<uint16_t>(Watch::count()); }

constexpr uint32_t wall_hz = 16'384u;
constexpr uint32_t wall_reload = rtc_prescaler_for(board::lse_hz, wall_hz);
static_assert(rtc_prescaler_valid(wall_reload) && wall_reload == 1u);

/// The wall up: the LSE started and waited for (bounded, rtc.hpp's
/// lse_ready_spins), the RTC on it at wall_hz, and its count seen to move -
/// 2 ms on the tick, thirty counts of the wall.
bool wall_up() {
    if (!RtcDomain::unlock(true)) {
        return false;
    }
    RtcDomain::lse_enable(true);
    if (!RtcDomain::lse_wait_ready() || !RtcDomain::open(RtcClockSource::lse)) {
        return false;
    }
    if (!Rtc::configure(RtcConfig{.prescaler = wall_reload})) {
        return false;
    }
    (void)Rtc::synchronize();
    const uint32_t c0 = Rtc::count();
    return wait_until<Ruler>([c0] { return Rtc::count() - c0 >= 4u; }, 2'000u);
}

/// The wall's count, read fresh: synchronize() waits for the register's
/// next copy, at most two counts of the RTC's clock, bounded.
uint32_t wall() {
    (void)Rtc::synchronize();
    return Rtc::count();
}

// ---- the staged fall -------------------------------------------------------------------------

/// The security system's flag as a staged fall finds it: standing, with
/// nothing to clear (ch32vx03/clock.hpp, failure_isr()).
struct StagedCss {
    static bool css_isr() { return true; }
};

volatile bool fall_armed = false;
volatile bool in_wait = false;        // the letter is inside the wait it timed
volatile bool select_asked = false;   // letter b: the select must be down as the fall lands
volatile bool fall_inside = false;
volatile bool fall_made = false;
volatile bool fall_in_restore = false;   // letter g: the clock's sequence was under way as the fall landed
volatile bool fall_on_root = false;         // letter h: SYSCLK was off the HSI as the fall landed
volatile bool fall_to_the_letter = false;   // letter h: the PLL stopped only where it was the system clock
volatile uint16_t fall_entry = 0;
volatile uint16_t fall_exit = 0;

/// What the security system leaves (RM 3.3.6): SYSCLK on the HSI, the HSE
/// and the PLL it fed off, the prescalers as they were. The HSI is on in
/// every rate (clock.hpp). A PLL that is not the system clock goes on, in
/// letter h; elsewhere it is stopped with the rest. False when SWS did not
/// follow.
bool stage_fall() {
    const bool keep_pll = fall_to_the_letter && Rcc::sysclk_status() != SysclkSource::pll;
    const bool moved = Rcc::sysclk_select(SysclkSource::hsi);
    if (!keep_pll) {
        Rcc::pll_stop();
    }
    Rcc::hse_stop();
    return moved && Rcc::sysclk_status() == SysclkSource::hsi;
}

// THE BOUNDS, DERIVED (util/test_cut_wait.hpp holds their shape).
//  - The tick's count is found between 20 and 200 us into its millisecond,
//    the wall's reading then takes at most two of the RTC's clocks, 61 us,
//    and the fall lands `lead` after the call: 100 us for the 600 us of
//    letter a, 60 for the 250 of letter b. So the count the fall zeroes
//    stands at 361 us or less and a few, and the wait of a driver that read
//    the zeroed count as a restart at the compare would credit itself the
//    600 us and more left of the period - above the 500 (letter b: 190) it
//    still owed - and end at its next poll: `after` would read under
//    extra_cycles / 8 counts against at least 600.
//  - After the fall: asked x 8 cycles whole, the HSI's 8 cycles a
//    microsecond.
//  - extra_cycles, what runs between the fall's exit stamp and the return's
//    besides them: cut_extra and request_extra below. No tick is in it: the
//    fall zeroes the tick's count, and what is left is under a millisecond.
//  - The HSI's rate at its fastest: 8 MHz + 1.8 % (the CH32V303's datasheet
//    table 4-14 at 0..70 C, the wider of the two parts').
//  - The wall: the wait's true span is at least 600 us, 9.8 counts of 61.04
//    us; two readings of a span of T counts differ by at least floor(T), so
//    9, and the wall's own readings are taken outside the wait, which only
//    lengthens what they see. A wait that ended at the fall lasted 100 us
//    and the fall's handler (the PLL's and the crystal's stop, a few register
//    writes: under 100 us at 8 MHz), and each reading adds at most two
//    RTC clocks of synchronize(), 61 us: 322 us, 5.3 counts, 6 at the most.
constexpr uint32_t phase_lo_us = 20u;
constexpr uint32_t phase_hi_us = 200u;
constexpr uint32_t asked_us = 600u;
constexpr uint32_t lead_us = 100u;
constexpr uint8_t setup_us = 250u;
constexpr uint32_t setup_lead_us = 60u;
constexpr uint32_t hsi_fast_permille = 1018u;
/// In the release listing: the handler's way out 4 instructions on the V4B
/// and 6 on the V4F, the rest of the interrupted turn 9, the restart 10, the
/// last turn over the count's end 9, the return 14 and the stamp 6 - 52 and
/// 54. At ten cycles each, more than any of them costs at 8 MHz, where the
/// flash has no wait state, under 600.
constexpr uint32_t cut_extra = 600u;
/// The same 54, the frame after the setup - eight bits at PCLK2 / 4, 32
/// cycles of an undivided PB2 - and the rest of start(), 250 instructions at
/// the most: at four cycles each 1248, rounded up. A setup asked twice over
/// would be 2000 cycles more.
constexpr uint32_t request_extra = 1'400u;
constexpr uint32_t wall_min = 9u;

constexpr CutWaitBounds bounds(uint8_t from, uint32_t us, uint32_t extra) {
    return {.asked_us = us, .from_hz = SysClock::rate_hz(from), .to_hz = Hsi::hz, .factor = 8u,
            .divider = watch_divider, .extra_cycles = extra, .fast_permille = hsi_fast_permille};
}

/// The rate reached and the tick's count in its window: the last step but
/// launch_fall(), which the letter calls as its wait begins.
bool phase_fall(uint8_t from) {
    console_drain();
    const bool at = Round::set_index(from) == RateChange::done && SysClock::rate_index() == from;
    const uint32_t mhz = SysClock::rate_hz(from) / 1'000'000u;
    const uint32_t period = mhz * 1'000u;
    fall_inside = false;
    fall_made = false;
    return wait_until<Ruler>(
        [period, mhz] {
            // The count itself, its compare less what is left to it: cycles()
            // wraps at 2^32, no multiple of a period, so its remainder drifts.
            const uint32_t at_count = period - 1u - Ticker::cycles_to_tick();
            return at_count >= phase_lo_us * mhz && at_count <= phase_hi_us * mhz;
        },
        10'000u) && at;
}

/// The fall placed `counts` of TIM2 after now, on its first compare: the
/// count it is placed from.
uint16_t place_fall(uint32_t counts) {
    fall_armed = true;
    in_wait = true;
    const uint16_t t0 = watch();
    (void)Watch::set_compare(0, static_cast<uint16_t>(t0 + counts));
    Watch::clear_flags(Watch::compare_flag(0));
    Watch::interrupts(Watch::compare_interrupt(0), true);
    return t0;
}

/// The fall placed `lead` microseconds after now at the rate in force: the
/// letter's first stamp.
uint16_t launch_fall(uint32_t lead) {
    return place_fall(lead * (SysClock::hz() / 1'000'000u) / watch_divider);
}

/// The users told the rate the fall left and the pack's top rate taken
/// back: the follow-up a program makes.
bool recover() {
    const bool recorded = SysClock::state() == ClockState::failed && SysClock::hz() == Hsi::hz;
    const bool followed = SysClock::follow_failure() == RateChange::done && SysClock::rate_index() == hsi_index;
    const bool back = Round::set_index(top_index) == RateChange::done && SysClock::rate_index() == top_index;
    return recorded && followed && back;
}

void disarm_fall() {
    fall_armed = false;
    Watch::interrupts(Watch::compare_interrupt(0), false);
}

// =============================================================================
// a - a crystal's fall inside delay_us()
// =============================================================================

struct WalledWait {
    CutWait cut{};
    uint32_t counts = 0;   ///< the wall, over the wait
};

WalledWait fall_in_delay(uint8_t from) {
    WalledWait w{};
    const bool phased = phase_fall(from);
    const uint32_t wall_before = wall();
    const uint16_t t0 = launch_fall(lead_us);
    w.cut.served = delay_us(clock, asked_us);
    const uint16_t t1 = watch();
    in_wait = false;
    w.counts = wall() - wall_before;
    disarm_fall();
    w.cut.inside = fall_inside;
    w.cut.before = static_cast<uint16_t>(fall_entry - t0);
    w.cut.after = static_cast<uint16_t>(t1 - fall_exit);
    w.cut.staged = phased && fall_made && recover();
    return w;
}

void ta_fall_in_delay() {
    if (!wall_up()) {
        bench.verdict("the wall: the RTC on the 32.768 kHz crystal, counting at 16384 Hz", false);
        return;
    }
    const WalledWait slower = fall_in_delay(top_index);
    const WalledWait level = fall_in_delay(bare_index);
    console_drain();
    constexpr CutWaitBounds from_top = bounds(top_index, asked_us, cut_extra);
    constexpr CutWaitBounds from_bare = bounds(bare_index, asked_us, cut_extra);
    print_cut_wait<Serial>("a fall", slower.cut, from_top);
    print_cut_wait<Serial>("a fall", level.cut, from_bare);
    print(serial, "  on the wall: ", slower.counts, " and ", level.counts, " counts of 61 us (at least ", wall_min, ")",
          crlf);
    bench.verdict("each fall staged inside its wait: SYSCLK on the HSI, the crystal and the PLL off, the failure "
                  "body's record 8 MHz, the users moved and 96 MHz taken back",
                  cut_staged(slower.cut) && cut_staged(level.cut));
    bench.verdict("a fall from 96 MHz to 8: delay_us(600) lasted at least 600 us",
                  cut_never_early(slower.cut, from_top));
    bench.verdict("a fall from the bare crystal to the HSI, 8 MHz both, the tick's count zeroed under the wait: "
                  "at least 600 us",
                  cut_never_early(level.cut, from_bare));
    // 600 us / 61.04 us = 9.8 counts: two readings that far apart differ by 9
    // at the least, and a wait ended at its fall by 6 at the most (the bounds
    // above).
    bench.verdict("on the wall, which no fall moves: both waits at least 9 counts of 61 us",
                  slower.counts >= wall_min && level.counts >= wall_min);
    bench.verdict("after each fall the wait started again in full, 600 us of the HSI's cycles, once",
                  cut_started_again(slower.cut, from_top) && cut_started_again(level.cut, from_bare));
}

// =============================================================================
// b, c - the SPI select's setup
// =============================================================================

alignas(4) const uint8_t one_tx[1] = {0x5A};
alignas(4) uint8_t one_rx[1] = {0};

/// One frame, polled, behind a setup of `us`, at PCLK2 / 4.
Host::Request frame_request(uint8_t us) {
    Host::Request r{};
    r.cs = CsPin::ref();
    r.tx = lend<Lease::reply>(one_tx);
    r.rx = lend<Lease::reply>(one_rx);
    r.len = 1;
    r.clock = SpiClock::div4;
    r.mode = SpiMode::mode0;
    r.engine = SpiEngine::polled;
    r.cs_setup_us = us;
    return r;
}

bool host_up() {
    CsPin::output(true);
    return Host::init(clock);
}

CutWait fall_in_setup(uint8_t from) {
    CutWait w{};
    // The host before the round: the clock's own commit carries it to the
    // rate the fall is staged from.
    const bool up = host_up();
    const Host::Request r = frame_request(setup_us);
    const bool phased = phase_fall(from);
    select_asked = true;
    const uint16_t t0 = launch_fall(setup_lead_us);
    const SpiStart a = Host::start(r);
    const uint16_t t1 = watch();
    in_wait = false;
    select_asked = false;
    disarm_fall();
    w.served = a.ended && a.status == spi_ok;
    w.inside = fall_inside;
    w.before = static_cast<uint16_t>(fall_entry - t0);
    w.after = static_cast<uint16_t>(t1 - fall_exit);
    const bool idle = CsPin::read();
    w.staged = up && phased && fall_made && idle && recover();
    return w;
}

void tb_fall_in_setup() {
    const CutWait slower = fall_in_setup(top_index);
    const CutWait level = fall_in_setup(bare_index);
    console_drain();
    constexpr CutWaitBounds from_top = bounds(top_index, setup_us, request_extra);
    constexpr CutWaitBounds from_bare = bounds(bare_index, setup_us, request_extra);
    print_cut_wait<Serial>("a select's setup", slower, from_top);
    print_cut_wait<Serial>("a select's setup", level, from_bare);
    Host::release();
    CsPin::release();
    bench.verdict("each fall staged inside a select's setup, the select down as it landed, high after the request",
                  cut_staged(slower) && cut_staged(level));
    // `before` runs from start()'s call, a few microseconds ahead of the
    // select's fall: so the whole is judged on the span after the fall of the
    // rate alone, which is the setup asked over again.
    bench.verdict("the requests spi_ok, and after each fall of the clock the setup started again in full: 250 us of "
                  "the HSI's cycles ahead of the frame",
                  slower.served && level.served && cut_started_again(slower, from_top) &&
                      cut_started_again(level, from_bare));
}

void tc_setup_refused() {
    const bool up = host_up();
    const Host::Request r = frame_request(setup_us);
    console_drain();
    one_rx[0] = 0xC3;
    // The witness of a fall that a high pad afterwards would hide: EXTI line
    // 9's flag, sensed on the falling edge, its vector left disabled.
    (void)SelWatch::select();
    (void)SelWatch::configure(ExtiSense::falling);
    (void)SelWatch::arm(true);
    (void)SelWatch::clear();
    // The tick's hold(): STK's count stopped, as a clock's switch stops it.
    Ticker::hold();
    const SpiStart refused = Host::start(r);
    const bool never_fell = !SelWatch::pending() && CsPin::read();
    const uint8_t kept = one_rx[0];
    const bool idle = !Host::busy();
    Ticker::commit(SysClock::hz());   // the count from zero at the rate in force
    const SpiStart served = Host::start(r);
    const bool fell = SelWatch::pending() && CsPin::read();
    SelWatch::release();
    Host::release();
    CsPin::release();
    print(serial, "  the counter stopped: start() status ", refused.status, " (spi_rejected ", spi_rejected,
          "), the select ", never_fell ? "never fell" : "FELL", "; running again: status ", served.status, crlf);
    bench.verdict("the counter stopped, a request with a select setup is answered spi_rejected: the select never "
                  "fell, nothing received, the host idle",
                  up && refused.ended && refused.status == spi_rejected && never_fell && kept == 0xC3 && idle);
    bench.verdict("the counter running again, the same request is spi_ok, the select down and up again",
                  served.ended && served.status == spi_ok && fell);
}

// =============================================================================
// d - the I2C host's unstick
// =============================================================================

void td_unstick_refused() {
    const bool up = Wire::init(clock);
    console_drain();
    Ticker::hold();
    const uint8_t refused = Wire::unstick();
    Ticker::commit(SysClock::hz());
    const uint8_t served = Wire::unstick();
    Wire::release();
    print(serial, "  the counter stopped: unstick() ", refused, " (i2c_unstick_untimed ", i2c_unstick_untimed,
          "); running: ", served, " (0 a healthy wire, ", i2c_unstick_clock_held, " SCL held low)", crlf);
    bench.verdict("the counter stopped, unstick() answers i2c_unstick_untimed",
                  up && refused == i2c_unstick_untimed);
    bench.verdict("the counter running again, unstick() reads the wire and answers for it", served != i2c_unstick_untimed);
}

// =============================================================================
// e, f - the refusals in a handler
// =============================================================================

void te_switch_refusal() { switch_refusal_letter<Round, WaitCheck, Serial>(bench, top_index, bare_index); }

/// Letter f's net: the independent watchdog, fed by the tick. LSI / 32
/// over 4096 counts is 2.2 to 5.2 s at the datasheets' 60 to 25 kHz, far
/// over the 20 ms of a Stop and the longest a letter but i has the tick held or
/// slow (letter g: 1.2 ms at a twelfth of its rate, 12 ms a tick). Letter i holds
/// it through the whole time-out of a crystal that never starts; that wait feeds
/// the watchdog at every poll (ch32vx03/watchdog_wait.hpp).
volatile bool net_armed = false;
bool arm_net() {
    if (!net_armed) {
        net_armed = Iwdg::arm(IwdgConfig{.prescaler = IwdgPrescaler::div32, .reload = 4095u});
    }
    return net_armed;
}

volatile uint8_t wake_stage = 0;      ///< letter f: which Stop's alarm comes next
volatile uint16_t alarm_hits = 0;

/// Idle until the alarm's handler has run, through the kernel's own idle,
/// forty turns at the most: each ends on an event, and the alarm is one.
bool sleep_to_alarm() {
    const uint16_t before = alarm_hits;
    for (uint8_t turn = 0; turn < 40u && alarm_hits == before; ++turn) {
        Base::CriticalSection cs;
        Base::idle();
    }
    return alarm_hits != before;
}

/// The alarm 20 ms ahead on the wall (328 counts).
bool place_alarm() {
    (void)Rtc::synchronize();
    Rtc::clear(rtc_alrf);
    (void)Exti::clear(Rtc::wake_line);
    Pfic::clear_pending(Irq::rtc_alarm);
    return Rtc::alarm(Rtc::count() + wall_hz / 50u);
}

void tf_stop_refusal() {
    if (!wall_up()) {
        bench.verdict("the wall: the RTC on the 32.768 kHz crystal, whose alarm ends the Stops", false);
        return;
    }
    if (!arm_net()) {
        bench.verdict("the watchdog that ends a Stop its alarm does not, armed", false);
        return;
    }
    const bool at_top = Round::set_index(top_index) == RateChange::done;
    (void)Rtc::arm_wake(true);
    Pfic::enable(Irq::rtc_alarm);
    console_drain();
    WaitCheck::reset();
    StopWakes w{};
    bool two = false;
    bool placed = place_alarm();
    wake_stage = 1u;
    const bool armed = Site::arm(SleepDepth::deep);
    if (placed && armed) {
        const bool first = sleep_to_alarm();
        w.first = probe_reading<WaitCheck>();
        WaitCheck::reset();
        w.put_back = Rcc::sysclk_status() == SysClock::rate_source(SysClock::rate_index());
        w.between = probe_outside<WaitCheck>();
        placed = place_alarm();
        wake_stage = 2u;
        two = first && placed && sleep_to_alarm();   // the same arm: SLEEPDEEP still set
        w.second = probe_reading<WaitCheck>();
    }
    wake_stage = 0u;
    WaitCheck::reset();
    Site::disarm();
    const bool restored = SysClock::rate_index() == top_index &&
                          Rcc::sysclk_status() == SysClock::rate_source(top_index);
    Pfic::disable(Irq::rtc_alarm);
    (void)Rtc::arm_wake(false);
    w.staged = at_top && armed && two;
    stop_refusal_verdicts<WaitCheck, Serial>(bench, w, restored);
}

// =============================================================================
// g - restore() and a crystal's fall
// =============================================================================

struct Restored {
    bool staged = false;     ///< the fall made, and (a landing inside) inside restore()
    bool answer = false;
    bool on_hsi = false;     ///< SWS the HSI and the crystal off, HSERDY down
    uint32_t hz = 0;         ///< the record
    uint32_t tree_hz = 0;    ///< the HSI over HPRE as the register holds it
    bool back = false;       ///< followed, and 96 MHz taken again
};

Restored restore_reading(bool staged) {
    Restored r{};
    r.staged = staged;
    r.answer = SysClock::restore();
    r.on_hsi = Rcc::sysclk_status() == SysclkSource::hsi && !Rcc::hse_ready();
    r.hz = SysClock::hz();
    r.tree_hz = hsi_hz / hpre_divider(Rcc::hpre_code());
    return r;
}

/// A fall nobody has followed: from the bare crystal, so that the record's
/// index - the pack's first rate at 8 MHz - is the DEAD crystal's rate.
Restored restore_after_fall() {
    const bool at = Round::set_index(bare_index) == RateChange::done;
    console_drain();
    const bool moved = stage_fall();
    const bool fell = SysClock::failure_isr<StagedCss>();
    Restored r = restore_reading(at && moved && fell && SysClock::rate_index() == bare_index);
    r.back = recover();
    return r;
}

/// The tree as a Stop's wake leaves it under the 96 MHz record - SYSCLK on
/// the HSI, the PLL and the crystal off (RM 3.3.1's note) - then restore(),
/// and the fall `lead` microseconds into it: at the HSI's 8 MHz TIM2 counts
/// microseconds.
Restored restore_under_fall(uint32_t lead) {
    const bool at = Round::set_index(top_index) == RateChange::done;
    console_drain();
    fall_made = false;
    fall_in_restore = false;
    const bool woke = Rcc::sysclk_select(SysclkSource::hsi);
    Rcc::pll_stop();
    Rcc::hse_stop();
    (void)place_fall(lead);
    Restored r = restore_reading(at && woke);
    in_wait = false;
    disarm_fall();
    r.staged = r.staged && fall_made && fall_in_restore;
    r.back = recover();
    return r;
}

static_assert(Hsi::hz / 1'000'000u == watch_divider, "letter g's leads are counts of a microsecond");
static_assert(bare_index < hsi_index, "letter g's first fall leaves the index on the crystal's 8 MHz rate");
// THE TWO LANDINGS. The crystal is ready 1024 or 1025 us after HSEON on both
// boards (docs/ch32vx03/clock.md) and the PLL starts behind it: 400 us lands
// while the crystal starts, 1150 us while the PLL locks (the whole sequence
// takes 1344 us at the least, docs/ch32vx03/sleep.md), the stretch the
// security system watches.
constexpr uint32_t in_crystal_us = 400u;
constexpr uint32_t in_pll_us = 1'150u;

void print_restored(const char* where, const Restored& r) {
    print(serial, "  ", where, ": restore() ", r.answer ? "true" : "FALSE", ", SYSCLK ", r.on_hsi ? "on the HSI" : "NOT ON THE HSI",
          ", the record ", r.hz, " Hz, the tree ", r.tree_hz, " Hz", r.staged ? "" : ", NOT STAGED",
          r.back ? "" : ", 96 MHz NOT TAKEN BACK", crlf);
}

void tg_restore_and_fall() {
    const Restored after = restore_after_fall();
    const Restored crystal = restore_under_fall(in_crystal_us);
    const Restored pll = restore_under_fall(in_pll_us);
    console_drain();
    print_restored("a fall not followed yet", after);
    print_restored("a fall while the crystal starts", crystal);
    print_restored("a fall while the PLL locks", pll);
    const auto good = [](const Restored& r) { return r.answer && r.on_hsi && r.hz == Hsi::hz && r.tree_hz == Hsi::hz; };
    bench.verdict("the three falls staged, followed, and 96 MHz taken back after each",
                  after.staged && crystal.staged && pll.staged && after.back && crystal.back && pll.back);
    bench.verdict("after a fall nobody has followed restore() enters no root: true, SYSCLK on the HSI, the crystal off, "
                  "the record the silicon's 8 MHz",
                  good(after));
    bench.verdict("a fall landing inside restore() ends it the same way: true, on the HSI, the record the silicon's",
                  good(crystal) && good(pll));
}

// =============================================================================
// h - a start and a crystal's fall
// =============================================================================

// THE WALK. init() over a running tree parks on the HSI, stops the PLL, writes
// the prescalers, then takes HSEON down and up: a fall ahead of that store is
// undone by it, the crystal starting again, and so is the one place where the
// root comes up behind a failure already recorded. The fine leads walk it, 6
// HCLK cycles apart from 16 on, past 250; what follows is the crystal's start
// and the PLL's lock, some 1350 us at the HSI's 8 MHz, and the coarse leads
// divide the rest evenly, the last one beyond the length measured with no fall,
// so that it lands outside (checked). A coarse fall costs a wait run out,
// clock_timeout_turns polls, which is why they are few.
// TIM2 undivided: 65536 cycles, 8 ms at the HSI, hold the longest of it.
constexpr uint8_t fine_tries = 40u;
constexpr uint8_t coarse_tries = 8u;
constexpr uint32_t fine_first = 16u;
constexpr uint32_t fine_step = 6u;
// A round's sequence starts behind the manager's way to commit(), under 100 us:
// 800 cycles at the HSI. Its fine leads, 32 cycles apart, end at 1264, so 14 of
// them land inside, three or more of those ahead of HSEON, which is some 100
// cycles into the sequence.
constexpr uint32_t round_step = 32u;
constexpr uint32_t round_way = 800u;
constexpr uint8_t round_fine = (fine_first + (fine_tries - 1u) * round_step - round_way) / round_step;
static_assert(round_fine == 14u);
// The last lead stands a quarter of the length past the end, for the spread of
// the crystal's start: a round's 18000 cycles leave it 4500, 560 us at the HSI.
// The length is timed as each fall of the walk finds the tree, the crystal at
// rest since the fall before: one stopped a moment ago starts sooner.
constexpr uint32_t rest_us = 10'000u;

struct Started {
    uint16_t length = 0;      ///< cycles of one call with no fall in it
    uint8_t fine = 0;         ///< falls that landed inside the sequence, of the fine leads
    uint8_t coarse = 0;       ///< and of the coarse ones
    uint8_t on_root = 0;      ///< left on a root, the crystal's or the PLL's
    uint8_t wrong = 0;        ///< left any way but the one the letter asks
    Restored last_wrong{};
    bool back = true;         ///< every fall made and followed, the top rate taken back
    bool bracketed = false;   ///< the last fall outside the sequence
};

/// The silicon and the record as they stand: after a call with a fall in it.
Restored standing(bool answer) {
    Restored r{};
    r.answer = answer;
    r.on_hsi = Rcc::sysclk_status() == SysclkSource::hsi && !Rcc::hse_ready();
    r.hz = SysClock::hz();
    r.tree_hz = hsi_hz / hpre_divider(Rcc::hpre_code());
    return r;
}
/// `late`: a fall behind the switch may be past the call's last question, which
/// leaves the answer true (clock.hpp, init() and commit()). The walk cannot tell
/// it from one ahead of that question, so either answer is taken here; that a
/// round asks behind its users' telling is letter i's.
bool fell_as_asked(const Restored& r, bool late = false) {
    return (late || !r.answer) && r.on_hsi && r.hz == r.tree_hz && SysClock::state() == ClockState::failed;
}

void start_watch(uint32_t divider) {
    (void)Watch::configure(TimConfig{.prescaler = static_cast<uint16_t>(divider - 1u), .period = 0xFFFFu});
    Watch::update();   // the prescaler is loaded by an update event
    Watch::enable(true);
}

/// The falls along `call`, each from the rate `ready` brings back, the fine
/// leads `step` apart.
template <typename Ready, typename Call>
Started start_walk(uint32_t step, Ready ready, Call call) {
    Started s{};
    start_watch(1u);
    fall_to_the_letter = true;
    s.back = stage_fall() && SysClock::failure_isr<StagedCss>() && SysClock::follow_failure() == RateChange::done;
    spin_us<Ruler>(rest_us);
    s.back = ready() && s.back;
    console_drain();
    const uint16_t t0 = watch();
    s.back = call() && s.back;
    s.length = static_cast<uint16_t>(watch() - t0);
    const uint32_t fine_end = fine_first + (fine_tries - 1u) * step;
    const uint32_t coarse_step = (s.length + s.length / 4u - fine_end) / coarse_tries;
    for (uint8_t i = 0; i < fine_tries + coarse_tries; ++i) {
        const bool fine = i < fine_tries;
        const uint32_t lead = fine ? fine_first + i * step : fine_end + (i - fine_tries + 1u) * coarse_step;
        s.back = ready() && s.back;
        console_drain();
        fall_made = false;
        fall_in_restore = false;
        (void)place_fall(lead);
        const bool answer = call();
        const Restored r = standing(answer);
        const bool in_call = fall_made && fall_in_restore;
        const bool asked = fell_as_asked(r, !fine && fall_on_root);
        // A lead past the return lands here: one turn of the counter at the most.
        (void)wait_until<Ruler>([] { return !fall_armed; }, 20'000u);
        disarm_fall();
        in_wait = false;
        s.bracketed = !in_call;
        if (in_call) {
            uint8_t& zone = fine ? s.fine : s.coarse;
            zone = static_cast<uint8_t>(zone + 1u);
            if (!asked) {
                s.wrong = static_cast<uint8_t>(s.wrong + 1u);
                s.last_wrong = r;
            }
            if (Rcc::sysclk_status() != SysclkSource::hsi) {
                s.on_root = static_cast<uint8_t>(s.on_root + 1u);
            }
        }
        // A fall ahead of a round's switch is followed by the manager itself, in its next dispatch.
        const bool by_manager = !in_call && SysClock::state() != ClockState::failed;
        s.back = fall_made && s.back &&
                 (by_manager || (SysClock::follow_failure() == RateChange::done && SysClock::rate_index() == hsi_index));
    }
    s.back = ready() && s.back;
    fall_to_the_letter = false;
    start_watch(watch_divider);
    return s;
}

/// Inside the sequence: 16 of the 40 fine leads at the least - a run of them
/// 90 cycles long, less than the park, the PLL's stop and the prescalers take -
/// and 5 of the 8 coarse ones, the fifth at 5/8 x 5/4 = 0.78 of the length.
bool walked(const Started& s, uint8_t fine = 16u) { return s.back && s.bracketed && s.fine >= fine && s.coarse >= 5u; }

void print_started(const char* name, const Started& s) {
    print(serial, "  ", name, " takes ", s.length, " cycles; falls inside: ", s.fine, " before the crystal's start or at it, ",
          s.coarse, " behind; ", s.wrong, " left wrong, ", s.on_root, " of them on a root");
    if (s.wrong != 0u) {
        print(serial, " (the last: answered ", s.last_wrong.answer, ", on the HSI ", s.last_wrong.on_hsi, ", the record ",
              s.last_wrong.hz, ", the HSI over HPRE ", s.last_wrong.tree_hz, ")");
    }
    print(serial, s.bracketed ? "" : ", NOT BRACKETED", s.back ? "" : ", A STEP FAILED", crlf);
}

// THE TICK'S BOUND. Four ticks' worth of the HCLK the core runs on, whichever
// root that is, on TIM2 over 8: 48000 counts at 96 MHz, inside its 16 bits. The
// count begins and ends anywhere in a tick, so 3 to 5 ticks are read; a tick
// left at the HSI's reload under the PLL would make 48. Both count HCLK: no
// oscillator enters.
constexpr uint32_t tick_span = 4u;

uint32_t ticks_in_span() {
    const uint32_t hclk = Rcc::sysclk_status() == SysclkSource::hsi ? Hsi::hz : Top::hz;
    start_watch(watch_divider);
    const uint32_t t0 = Ticker::ticks();
    while (watch() < tick_span * (hclk / 1'000u) / watch_divider) {}
    return Ticker::ticks() - t0;
}
bool tick_right(uint32_t ticks) { return ticks >= tick_span - 1u && ticks <= tick_span + 1u; }

Started at_rate{};

/// A start after a fall that was followed: init(hz), then init().
struct AfterFollowed {
    bool staged = false;      ///< the fall made and followed
    Restored refused{};       ///< after init(hz)
    uint32_t refused_ticks = 0;
    bool back = false;        ///< after init(): true, the PLL, 96 MHz in the record
    uint32_t back_ticks = 0;
    bool served = false;      ///< init(hz) served again behind it
} followed;

/// The falls inside init(hz), in main() before anything moves the rate. The
/// rate is the crystal's own 8 MHz, the one of the pack that the figure names.
void walk_init_at_rate() {
    static_assert(SysClock::index_of(Bare::hz) == bare_index);
    at_rate = start_walk(fine_step, [] { return SysClock::init(); }, [] { return SysClock::init<Bare::hz>(); });
    followed.staged = stage_fall() && SysClock::failure_isr<StagedCss>() && SysClock::follow_failure() == RateChange::done;
    followed.refused = standing(SysClock::init<Bare::hz>());
    followed.refused_ticks = ticks_in_span();
    followed.back = SysClock::init() && Rcc::sysclk_status() == SysclkSource::pll && SysClock::hz() == Top::hz;
    followed.back_ticks = ticks_in_span();
    followed.served = SysClock::init<Bare::hz>() && SysClock::rate_index() == bare_index;
    // init() tells no user but the tick: the console is bound again, and the
    // tick with it.
    at_rate.back = SysClock::init() && Serial::init(clock, 115200) && Ticker::init(clock) && at_rate.back;
}

/// What the PLL does with its crystal stopped, the HSI the system clock
/// throughout: locked first and then left without its input, and started
/// without one. Read for the page, judged by nothing.
void pll_without_crystal() {
    (void)Round::set_index(hsi_index);
    console_drain();
    const bool locked = Rcc::hse_start(false) && Rcc::pll_start(true, false, Top::hz / board::xtal_hz);
    Rcc::hse_stop();
    spin_us<Ruler>(2'000u);
    const bool kept = Rcc::pll_ready();
    Rcc::pll_stop();
    const bool started = Rcc::pll_start(true, false, Top::hz / board::xtal_hz);
    Rcc::pll_stop();
    print(serial, "  the PLL, its crystal stopped after the lock (", locked, "): ready ", kept, "; started without one: ready ",
          started, crlf);
}

void th_start_and_fall() {
    const auto to_top = [] { return Round::set_index(top_index) == RateChange::done; };
    const Started whole = start_walk(fine_step, to_top, [] { return SysClock::init(); });
    const Started round = start_walk(round_step, [] { return Round::set_index(hsi_index) == RateChange::done; }, to_top);
    const bool topped = to_top();

    // A fall nobody has followed, then init().
    console_drain();
    const bool fell = stage_fall() && SysClock::failure_isr<StagedCss>();
    const Restored again = standing(SysClock::init());
    const bool as_asked = fell_as_asked(again);
    const uint32_t ticks = ticks_in_span();
    const bool back = SysClock::follow_failure() == RateChange::done && to_top();

    print_started("init()", whole);
    print_started("init<8 MHz>(), the crystal's", at_rate);
    print_started("a round from the HSI to 96 MHz", round);
    print(serial, "  a fall nobody followed, init(): answered ", again.answer, ", ", again.on_hsi ? "on the HSI" : "NOT ON THE HSI",
          ", the record ", again.hz, "; ", ticks, " ticks in ", tick_span, " ms of the core's clock", crlf);
    pll_without_crystal();
    const bool top = to_top();
    bench.verdict("the falls staged along the whole of each start and followed, 96 MHz taken back after each",
                  walked(whole) && walked(at_rate) && walked(round, round_fine) && topped && top && back && fell);
    bench.verdict("a fall inside init() ends it false, on the HSI, the crystal off, the record the silicon's, state() failed",
                  whole.wrong == 0u);
    bench.verdict("the same inside init<8 MHz>()", at_rate.wrong == 0u);
    bench.verdict("the same inside a clock round's switch, which answers failed", round.wrong == 0u);
    // 4 ms of the core's clock hold 4 +- 1 of its ticks: tick_span, above.
    bench.verdict("init() over a fall nobody has followed ends the same way, the tick at the core's rate",
                  as_asked && tick_right(ticks));
    print(serial, "  a fall followed, init<8 MHz>(): ", followed.refused.answer ? "ANSWERED TRUE" : "refused", ", ",
          followed.refused.on_hsi ? "on the HSI" : "NOT ON THE HSI", ", the record ", followed.refused.hz, ", ",
          followed.refused_ticks, " ticks in ", tick_span, " ms of the core's clock; init(): ", followed.back ? "96 MHz" : "NOT 96 MHz",
          ", ", followed.back_ticks, " ticks", crlf);
    // 4 +- 1 ticks in both readings: tick_span, above.
    bench.verdict("after a fall followed init<8 MHz>() is refused, nothing done: on the HSI, the crystal off, the record and "
                  "the tick the core's; served again behind an init()",
                  followed.staged && !followed.refused.answer && followed.refused.on_hsi && followed.refused.hz == Hsi::hz &&
                      followed.refused.tree_hz == Hsi::hz && tick_right(followed.refused_ticks) && followed.served);
    bench.verdict("and init() brings the crystal's 96 MHz back, the tick at its rate",
                  followed.back && tick_right(followed.back_ticks));
}

// =============================================================================
// i - a fall while the rate is told
// =============================================================================
//
// A fall cannot be aimed at the few instructions between two users' commits by
// a timer, so it is made there: ToldFall's commit() does it, once, and the tick
// behind it is told the rate the clock loaded before it. What each round must
// leave is read before anything follows the fall, and the console, whose
// divisor is one of those told, speaks after the follow-up.
//
// THE WAY BACK is commit()'s second telling, of the tick alone: the rate asked
// did not start and the one left did. Its pack is the letter's own, beside the
// suite's: 96 MHz from the crystal to leave, and an external clock into OSC_IN
// to ask for, which nothing drives - the oscillator's inverter is off in bypass
// (RM 3.4.1's HSEBYP). The crystal rings on for a while after its stop, so it
// is put at rest first, SYSCLK on the HSI, in the hold that opens the switch.

struct RestedFall : ToldFall {
    static void hold() {
        if (armed()) {
            (void)Rcc::sysclk_select(SysclkSource::hsi);
            Rcc::pll_stop();
            Rcc::hse_stop();
            spin_us<Ruler>(rest_us);
        }
    }
};
using NoRoot = Clock<ClockSource::external, 4'000'000, board::xtal_hz>;
using BackClock = DynamicClock<Rates<Top, NoRoot, Hsi>, RestedFall, Ticker>;
using BackRound = RateRound<Managed<Base, BackClock>>;
/// The root that never starts as the boot rate, for init() after a fall.
using DeadClock = DynamicClock<Rates<NoRoot, Hsi>, Ticker>;
constexpr uint8_t back_top = BackClock::index_of<Top>();
constexpr uint8_t back_none = BackClock::index_of<NoRoot>();

struct Told {
    bool made = false;    ///< the fall made, and by the telling
    Restored left{};      ///< the silicon and the record; `answer`: the round `failed`
    bool failed = false;
    uint32_t ticks = 0;
    bool back = false;    ///< followed, and 96 MHz taken back
};

template <typename C>
void fall_now() {
    const bool staged = stage_fall();
    fall_made = C::template failure_isr<StagedCss>() && staged;
}

/// Which clock's failure body the armed fall runs: the letter's own pack, or
/// the suite's.
volatile bool fall_of_back = false;
void told_fall() {
    if (fall_of_back) {
        fall_now<BackClock>();
    } else {
        fall_now<SysClock>();
    }
}

/// The fall armed, `round` made - true when it answered `failed` - and the
/// clock C read as it was left, then followed.
template <typename C, typename Round_>
Told told_reading(Round_ round) {
    Told t{};
    console_drain();
    fall_made = false;
    fall_of_back = std::is_same_v<C, BackClock>;
    ToldFall::arm();
    const bool answer = round();
    t.made = fall_made && !ToldFall::armed();
    ToldFall::disarm();
    t.left = standing(answer);
    t.left.hz = C::hz();
    t.failed = C::state() == ClockState::failed;
    t.ticks = ticks_in_span();
    t.back = C::follow_failure() == RateChange::done;
    t.back = Round::set_index(top_index) == RateChange::done && t.back;
    return t;
}

void print_told(const char* what, const Told& t) {
    print(serial, "  ", what, ": ", t.left.answer ? "failed" : "NOT ANSWERED failed", ", state() ", t.failed ? "failed" : "NOT FAILED",
          ", ", t.left.on_hsi ? "on the HSI" : "NOT ON THE HSI", ", the record ", t.left.hz, ", the HSI over HPRE ", t.left.tree_hz,
          "; ", t.ticks, " ticks in ", tick_span, " ms of the core's clock", crlf);
}

bool told_end(const Told& t) { return t.left.answer && t.failed && t.left.on_hsi && t.left.hz == t.left.tree_hz; }

void ti_fall_while_told() {
    const bool parked = Round::set_index(hsi_index) == RateChange::done;
    const Told there = told_reading<SysClock>([] { return Round::set_index(top_index) == RateChange::failed; });
    print_told("a round from the HSI to 96 MHz", there);

    // The root that never starts, asked alone first: one that starts would carry
    // the core, and the round would not go back.
    const bool at_hsi = Round::set_index(hsi_index) == RateChange::done;
    Rcc::hse_stop();
    spin_us<Ruler>(rest_us);
    const bool started = Rcc::hse_start(true);
    Rcc::hse_stop();
    if (started) {
        (void)Round::set_index(top_index);
        bench.verdict("an external clock named over the board's crystal never starts: the way back can be staged", false);
        return;
    }
    console_drain();
    const bool at_back = BackRound::set_index(back_top) == RateChange::done;
    const Told back = told_reading<BackClock>([] { return BackRound::set_index(back_none) == RateChange::failed; });
    print_told("a round to a root that never starts, back to 96 MHz", back);

    console_drain();
    const bool dead_fell = stage_fall() && DeadClock::failure_isr<StagedCss>() && DeadClock::follow_failure() == RateChange::done;
    spin_us<Ruler>(rest_us);
    Restored dead = standing(DeadClock::init());
    dead.hz = DeadClock::hz();
    const uint32_t dead_ticks = ticks_in_span();
    Rcc::hse_stop();
    // SysClock's users are told its top rate again, the tick among them.
    const bool alive = Round::set_index(top_index) == RateChange::done;
    print(serial, "  init() after a fall followed, its root dead: ", dead.answer ? "TRUE" : "false", ", ",
          dead.on_hsi ? "on the HSI" : "NOT ON THE HSI", ", the record ", dead.hz, ", the HSI over HPRE ", dead.tree_hz, "; ",
          dead_ticks, " ticks in ", tick_span, " ms of it", crlf);
    bench.verdict("each fall made while the rate was told, and followed, 96 MHz taken back",
                  parked && at_hsi && at_back && there.made && there.back && back.made && back.back);
    bench.verdict("a round to 96 MHz answers failed: on the HSI, the crystal off, the record the silicon's, state() failed",
                  told_end(there));
    // 4 ms of the core's clock hold 4 +- 1 of its ticks: tick_span, above.
    bench.verdict("and the tick behind it runs at the rate the core runs", tick_right(there.ticks));
    bench.verdict("a round gone back to 96 MHz ends the same way", told_end(back));
    // 4 +- 1 again.
    bench.verdict("and the tick behind that one runs at the rate the core runs", tick_right(back.ticks));
    // 4 +- 1 once more.
    bench.verdict("init() after a fall followed whose root stays dead answers false and keeps the HSI's 8 MHz, record and tick",
                  dead_fell && alive && !dead.answer && dead.on_hsi && dead.hz == Hsi::hz && dead.tree_hz == Hsi::hz &&
                      tick_right(dead_ticks));
}

void banner() {
    print(serial, crlf, "test_vx03_wait on ", device::part_name, " - a wait whose core changes rate under it", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
BRIO_CH32_LEAF_VECTOR(systick_handler) {
    brio::Ticker::tick();
    if (net_armed) {
        brio::Iwdg::refresh();
    }
}
BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }
BRIO_CH32_VECTOR(i2c1_ev_handler) { (void)Wire::isr(); }
BRIO_CH32_VECTOR(i2c1_er_handler) { (void)Wire::error_isr(); }

/// TIM2's compare: the staged fall, between the two stamps.
BRIO_CH32_VECTOR(tim2_handler) {
    fall_entry = watch();
    Watch::interrupts(Watch::compare_interrupt(0), false);
    Watch::clear_flags(Watch::compare_flag(0));
    if (fall_armed) {
        fall_armed = false;
        fall_inside = in_wait && (!select_asked || !CsPin::read());
        fall_in_restore = SysClock::switching();
        fall_on_root = Rcc::sysclk_status() != SysclkSource::hsi;
        const bool staged = stage_fall();
        fall_made = SysClock::failure_isr<StagedCss>() && staged;
    }
    fall_exit = watch();
}

/// The handler letters e and f ask their wait from.
BRIO_CH32_VECTOR(tim3_handler) {
    WaitCheck::answer<SysClock>(WaitCheck::in_commit, [] { return brio::delay_us(clock, WaitCheck::wait_us); });
}

/// The wake of letter f's Stops: the probe first, SYSCLK still where the
/// wake left it; the first one then puts the rate back, the Stop still
/// armed.
BRIO_CH32_VECTOR(rtc_alarm_handler) {
    if (const uint8_t stage = wake_stage; stage != 0u) {
        wake_stage = 0u;
        WaitCheck::answer<SysClock>(brio::Rcc::sysclk_status() != SysClock::rate_source(SysClock::rate_index()),
                                    [] { return brio::delay_us(clock, WaitCheck::wait_us); });
        if (stage == 1u) {
            (void)SysClock::restore();
        }
    }
    (void)brio::Rtc::alarm_isr();
    alarm_hits = static_cast<uint16_t>(alarm_hits + 1u);
}

int main() {
    const bool by_watchdog = (brio::Reset::take_flags() & brio::ResetFlag::independent_watchdog) != 0u;
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    Watch::init();
    const bool watch_ok = Watch::configure(brio::TimConfig{.prescaler = watch_divider - 1u, .period = 0xFFFFu});
    start_watch(watch_divider);
    brio::Pfic::enable(Watch::irq());
    brio::Pfic::enable(brio::Irq::tim3);
    brio::enable_interrupts();
    walk_init_at_rate();

    bench.letter('a', "a crystal's fall inside delay_us(): from 96 MHz and from the crystal undivided", ta_fall_in_delay);
    bench.letter('b', "the same fall inside an SPI select's setup", tb_fall_in_setup);
    bench.letter('c', "a select's setup with the counter stopped: refused", tc_setup_refused);
    bench.letter('d', "unstick() with the counter stopped: refused", td_unstick_refused);
    bench.letter('e', "a handler's delay_us() inside a switch refused, outside one served", te_switch_refusal);
    bench.letter('f', "a handler's delay_us() in two Stops' wake windows under one arm refused", tf_stop_refusal);
    bench.letter('g', "restore() after a crystal's fall, and with one landing inside it", tg_restore_and_fall);
    bench.letter('h', "init(), init(hz) and a clock round with a crystal's fall landing inside them", th_start_and_fall);
    bench.letter('i', "a clock round with a crystal's fall landing while the rate is told", ti_fall_while_told);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL on the crystal" : "FAILED", " ", SysClock::hz(),
                    " Hz tick=", tick_ok ? "STK" : "FAILED", " watch=", watch_ok ? "TIM2" : "FAILED", brio::crlf);
        if (by_watchdog) {
            brio::print(serial, "THE WATCHDOG ENDED THE LAST RUN: a Stop of letter f was not ended by its alarm", brio::crlf);
        }
    }
    banner();
    bench.prompt();
    for (;;) {
        uint8_t c = 0;
        if (Serial::read_byte(c)) {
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
}
