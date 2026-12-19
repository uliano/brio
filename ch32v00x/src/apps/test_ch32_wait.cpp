// test_ch32_wait - the bench suite for a busy-wait whose core changes rate
// under it, and for the waits the bus drivers make on the clock init()
// bound them to, on the CH32V006 and the CH32V003: qingke/delay.hpp's
// delay_us() over ch32v00x/clock.hpp's DynamicClock, the SPI host's select
// setup (a Request's cs_setup_us, ch32v00x/spi.hpp) and the I2C host's
// unstick() half bit (ch32v00x/i2c.hpp). A fall of the rate under a wait
// restarts it in full, and a wait asked where no rate can be promised is
// refused, never served short.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// THE FALL IS STAGED, NOT SUFFERED. The clock is 48 MHz, the PLL on the HSI,
// a root with no crystal in it on any board: the letter does by hand what
// RM 3.3.6 says the silicon does when a crystal fails - SYSCLK to the HSI,
// the PLL off, HPRE as it was - and runs the failure body behind it
// (DynamicClock::failure_isr() over a security flag of the suite's). What
// that leaves unproven on the CH32V006 without a crystal: the security
// system's own flag and its non-maskable interrupt, and a root on the HSE.
// The fall is 48 MHz to 24, never to a faster rate: this family's root is
// never slower than the HSI (checked where the body is bound).
//
// NOTHING TO WIRE. The console is USART1 on PD5/PD6. The SPI host is SPI1
// on the pair's column (ch32_pair.hpp) with its select on PC3 and its D/C on
// PC4, or on PD0 where the board wires PC4; the I2C host is I2C1 on the
// pair's column, whose wire no letter needs pulled up: letter d asks for a
// refusal and tells it from every other answer.
//
// THE RULER: TIM2 on HCLK over 8, read at the move's entry and at its end:
// two spans, each at the rate the core ran it at (util/test_cut_wait.hpp).
// Both rates are the HSI's own (the PLL doubles it exactly), so the timer and
// the wait's counter count one oscillator and no tolerance enters.
//
// What is exercised, letter by letter:
//   a  A FALL INSIDE delay_us(): never early, started again in full
//   b  THE SAME FALL INSIDE AN SPI SELECT'S SETUP: the request served, its
//      setup never short
//   c  THE SETUP REFUSED WITH THE COUNTER STOPPED: start() answers
//      spi_rejected before the D/C or the select moves; the same request
//      with the counter running, spi_ok
//   d  UNSTICK REFUSED WITH THE COUNTER STOPPED: i2c_unstick_untimed, and
//      another answer with it running
//   e  A HANDLER'S delay_us() INSIDE A SWITCH refused, outside one served
//      (util/test_rate.hpp's switch_refusal_letter)
//   f  A HANDLER'S delay_us() IN A STANDBY'S WAKE WINDOW refused, over two
//      Standbys under one arm (util/test_rate.hpp's stop_refusal_verdicts).
//      THE NET: the letter arms the independent watchdog, about 2 s, fed by
//      the tick, which a Standby stops: a Standby its alarm does not end ends
//      in a reset, and the boot line says so. It runs on to the next reset.
//   g  RESTORE() AND A FALL: a fall nobody has followed, then falls landing
//      inside restore(), one early and a sweep over its last stores: true
//      each time, SYSCLK on the HSI, the record the divider in force
//   h  INIT() AND A FALL: falls landing all along init() and init(hz) called
//      again over the running tree: SYSCLK on the HSI, the record the divider
//      in force, state() failed. init(hz) is served only until the first
//      clock round, so its falls are staged as the program starts and the
//      letter judges that reading. Then init() after a fall nobody followed:
//      the kernel tick back at its 1000 a second; and init(hz) after a fall
//      followed, read as the program starts too: refused with nothing done,
//      served again behind an init()
//   i  A FALL WHILE THE RATE IS TOLD: a clock user listed ahead of the tick
//      makes the fall in its commit(), so the tick is told the root's rate
//      behind the failure body: in a clock round from 48 MHz to 24, every user
//      told, and in init() after a fall followed, the tick alone. The round
//      `failed`, init() false; SYSCLK on the HSI, the record the divider in
//      force, state() failed, the tick at the rate the core runs
// and `z` runs them all.
//
// build: boards = v006k8,v006f8,v003f4
// build: groups = a,bc,d,ef,g,h,i
// build: monitor_speed = 115200

#include <stdint.h>

#include <type_traits>

#include "board.hpp"
#include "ch32_pair.hpp"
#include "ch32v00x/clock.hpp"
#include "ch32v00x/delay.hpp"
#include "ch32v00x/i2c.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "ch32v00x/platform.hpp"
#include "ch32v00x/reset.hpp"
#include "ch32v00x/sleep.hpp"
#include "ch32v00x/spi.hpp"
#include "ch32v00x/ticker.hpp"
#include "ch32v00x/tim.hpp"
#include "ch32v00x/usart.hpp"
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

using Base = Ch32v00xPlatform<>;
using Serial = Uart<1, Base>;
constexpr Serial serial;

// ---- the users the clock lists -----------------------------------------------------

constexpr bool spi_letters = selection_carries(test_letters, 'b') || selection_carries(test_letters, 'c');
constexpr bool i2c_letters = selection_carries(test_letters, 'd');

using Host = SpiHost<1, ch32pair::spi_pins>;
using CsPin = Pin<'C', 3>;
using DcPin = std::conditional_t<board::pc4_free, Pin<'C', 4>, Pin<'D', 0>>;
using Wire = I2cHost<1, ch32pair::i2c_pins>;

/// The handler letters e and f ask their wait from: the software vector's,
/// which no other line of the part raises.
struct PendSoftware {
    static void pend() {
        Pfic::set_pending(Irq::software);
        __asm__ volatile("fence\n nop\n nop");
    }
};
using WaitCheck = WaitProbe<PendSoftware>;

// ---- the clock ------------------------------------------------------------------------

using Boot = Clock<ClockSource::pll, 48'000'000>;
/// Letter i's fall, ahead of the tick in the order the users are told.
using ToldFall = FallWhileTold<selection_carries(test_letters, 'i')>;
using SysClock = DynamicClock<Boot, ToldFall, Ticker, Serial, Host, Wire, WaitCheck>;
constexpr SysClock clock;
/// The ladder's rungs by index: HPRE 1 and 2, 48 and 24 MHz.
constexpr uint8_t top_index = 0;
constexpr uint8_t half_index = 1;
static_assert(SysClock::rate_hz(top_index) == 48'000'000u && SysClock::rate_hz(half_index) == 24'000'000u);

using P = Managed<Base, SysClock>;
using Round = RateRound<P>;
using Site = Ch32SleepSite<SysClock>;

TestBench<Serial> bench;

/// The ruler of the suite's time-outs: the kernel tick's cycles, converted
/// at the root's rate. At a lower one a budget lasts longer in wall time,
/// harmless for a time-out; no span is judged on it.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return Boot::hz; }
};
static_assert(CycleRuler<Ruler>);

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

// ---- the ruler of a cut wait, and the staged fall ----------------------------------------

using Watch = Tim<2>;   // on HCLK: no peripheral bus of this family has a prescaler
constexpr uint32_t watch_divider = 8u;
uint16_t watch() { return static_cast<uint16_t>(Watch::count()); }
/// The ruler running from zero at HCLK over `divider`: configure() stops the
/// counter, the prescaler is loaded by an update event, and the counter is
/// started again.
bool start_watch(uint16_t divider) {
    const bool ok = Watch::configure(TimConfig{.prescaler = static_cast<uint16_t>(divider - 1u), .period = 0xFFFFu});
    Watch::update();
    Watch::enable(true);
    return ok;
}

/// The security system's flag as a staged fall finds it: standing, with
/// nothing to clear (ch32v00x/clock.hpp, failure_isr()).
struct StagedCss {
    static bool css_failed() { return true; }
    static void clear_css_failed() {}
};

volatile bool fall_armed = false;
volatile bool in_wait = false;        // the letter is inside the wait it timed
volatile bool select_asked = false;   // letter b: the select must be down as the fall lands
volatile bool fall_inside = false;
volatile bool fall_made = false;
volatile bool fall_in_restore = false;   // letter g: the clock's sequence was under way as the fall landed
volatile uint16_t fall_entry = 0;
volatile uint16_t fall_exit = 0;

/// What the security system leaves (RM 3.3.6): SYSCLK on the HSI and the PLL
/// off, HPRE as it was. False when SWS did not follow.
bool stage_fall() {
    const bool moved = Rcc::sysclk_to_hsi();
    Rcc::pll_stop();
    return moved;
}

// THE BOUNDS, DERIVED (util/test_cut_wait.hpp holds their shape).
//  - After a fall the rate index stays the failed root's (clock.hpp), so the
//    wait counts 48 cycles a microsecond at 24 MHz: twice the time asked,
//    late and never early. The tick's period is 24000 cycles there, so a
//    request of 500 us or more would be REFUSED after the fall; letter a asks
//    400.
//  - The wait is begun with the tick's count between 20 and 300 us into its
//    millisecond, and the fall lands `lead` after the call: 100 us for the
//    400 of letter a, 60 for the 250 of letter b. So the count the fall
//    zeroes stands at 400 us or less and a few, and a wait that read the
//    zeroed count as a restart at the compare would credit itself the 600 us
//    and more left of the period - above the 300 (letter b: 190) it still
//    owed - and end at its next poll: `after` under extra_cycles / 8 counts
//    against at least 2400 (1500).
//  - extra_cycles, what runs between the fall's exit stamp and the return's
//    besides the cycles counted: cut_extra and request_extra below. No tick
//    is in it: the fall zeroes the tick's count and what is left is 800 us.
constexpr uint32_t phase_lo_us = 20u;
constexpr uint32_t phase_hi_us = 300u;
constexpr uint32_t asked_us = 400u;
constexpr uint32_t lead_us = 100u;
constexpr uint32_t setup_lead_us = 60u;
/// In the release listing: the handler's way out 4 instructions, the rest of
/// the interrupted turn 9, the restart 13, the last turn 9 and the stamp 4 -
/// 39 with the CH32V006's multiplier or the request folded to shifts; the
/// CH32V003's multiply routine, where a request calls it, under 200 more. At
/// four cycles each, 956.
constexpr uint32_t cut_extra = 1'000u;
/// And the frame after the setup, 32 cycles at HCLK / 4, and the rest of
/// start(), 250 instructions at the most: 1988.
constexpr uint32_t request_extra = 2'000u;

constexpr CutWaitBounds bounds(uint32_t us, uint32_t extra) {
    return {.asked_us = us, .from_hz = Boot::hz, .to_hz = hsi_hz, .factor = Boot::hz / 1'000'000u,
            .divider = watch_divider, .extra_cycles = extra, .fast_permille = 1'000u};
}

/// The top rate reached and the tick's count in its window: the last step
/// but launch_fall(), which the letter calls as its wait begins.
bool phase_fall() {
    console_drain();
    const bool at = Round::set_index(top_index) == RateChange::done && SysClock::rate_index() == top_index;
    constexpr uint32_t mhz = Boot::hz / 1'000'000u;
    fall_inside = false;
    fall_made = false;
    return wait_until<Ruler>(
        [] {
            // The count itself, its compare less what is left to it: cycles()
            // wraps at 2^32, no multiple of a period, so its remainder drifts.
            const uint32_t at_count = mhz * 1'000u - 1u - Ticker::cycles_to_tick();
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

/// The fall placed `lead` microseconds after now at the top rate: the
/// letter's first stamp.
uint16_t launch_fall(uint32_t lead) { return place_fall(lead * (Boot::hz / 1'000'000u) / watch_divider); }

void disarm_fall() {
    in_wait = false;
    fall_armed = false;
    Watch::interrupts(Watch::compare_interrupt(0), false);
}

/// The users told the rate the fall left, the root brought back and a round
/// to the top rate: the follow-up a program makes.
bool recover() {
    const bool recorded = SysClock::state() == ClockState::failed && SysClock::hz() == hsi_hz;
    const bool followed = SysClock::follow_failure() == RateChange::done;
    const bool back = SysClock::init() && Round::set_index(top_index) == RateChange::done &&
                      SysClock::hz() == Boot::hz && Rcc::sysclk_source() == rcc_sws_pll;
    return recorded && followed && back;
}

/// The stamps of a cut wait begun at t0 and ended at t1, and the clock back.
CutWait cut_result(uint16_t t0, uint16_t t1, bool served, bool staged) {
    CutWait w{};
    w.served = served;
    w.inside = fall_inside;
    w.before = static_cast<uint16_t>(fall_entry - t0);
    w.after = static_cast<uint16_t>(t1 - fall_exit);
    w.staged = staged && fall_made && recover();
    return w;
}

// =============================================================================
// a - a fall inside delay_us()
// =============================================================================

void ta_fall_in_delay() {
    const bool phased = phase_fall();
    const uint16_t t0 = launch_fall(lead_us);
    const bool served = delay_us(clock, asked_us);
    const uint16_t t1 = watch();
    disarm_fall();
    const CutWait w = cut_result(t0, t1, served, phased);
    console_drain();
    constexpr CutWaitBounds b = bounds(asked_us, cut_extra);
    print_cut_wait<Serial>("a fall", w, b);
    bench.verdict("the fall staged inside the wait, recorded, followed, 48 MHz taken back", cut_staged(w));
    bench.verdict("delay_us(400) lasted at least 400 us", cut_never_early(w, b));
    bench.verdict("after the fall the wait started again in full, 400 us at 48 cycles each, once", cut_started_again(w, b));
}

// =============================================================================
// b - the same fall inside an SPI select's setup
// =============================================================================

alignas(4) const uint8_t one_tx[1] = {0x5A};
alignas(4) uint8_t one_rx[1] = {0};
constexpr uint8_t setup_us = 250u;

/// One frame, polled, behind a setup of `us`, at HCLK / 4.
Host::Request frame_request(uint8_t us) {
    Host::Request r{};
    r.cs = CsPin::ref();
    r.dc = DcPin::ref();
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
    DcPin::output(false);
    return Host::init(clock);
}

void host_down() {
    Host::release();
    CsPin::release();
    DcPin::release();
}

void tb_fall_in_setup() {
    const bool up = host_up();
    const Host::Request r = frame_request(setup_us);
    const bool phased = phase_fall();
    select_asked = true;
    const uint16_t t0 = launch_fall(setup_lead_us);
    const SpiStart s = Host::start(r);
    const uint16_t t1 = watch();
    disarm_fall();
    select_asked = false;
    const bool idle = CsPin::read();
    const CutWait w = cut_result(t0, t1, s.ended && s.status == spi_ok, up && phased && idle);
    host_down();
    console_drain();
    constexpr CutWaitBounds b = bounds(setup_us, request_extra);
    print_cut_wait<Serial>("a select's setup", w, b);
    bench.verdict("the fall staged with the select down, the select high after the request", cut_staged(w));
    // Judged on the span after the fall alone, the setup asked over again:
    // `before` runs from start()'s call, ahead of the select's edge.
    bench.verdict("spi_ok, and the setup started again in full ahead of the frame, 250 us at 48 cycles each",
                  w.served && cut_started_again(w, b));
}

// =============================================================================
// c - the SPI select's setup with the counter stopped
// =============================================================================
//
// THE WITNESS. A refusal made before anything moves and one made after the
// select fell answer the same status and leave the select high alike. The
// D/C tells them apart: the host sets it as a data phase opens and, on every
// way out of a request it began, sets it again - so a D/C the letter leaves
// LOW is still low only if the request was refused before it moved.

void tc_setup_refused() {
    const bool up = host_up();
    const Host::Request r = frame_request(setup_us);
    console_drain();
    one_rx[0] = 0xC3;
    Ticker::hold();   // STK's count stopped, as a clock's switch stops it
    const SpiStart refused = Host::start(r);
    const bool unmoved = !DcPin::read() && CsPin::read();
    const uint8_t kept = one_rx[0];
    Ticker::commit(SysClock::hz());   // the count from zero at the rate in force
    const SpiStart served = Host::start(r);
    const bool moved = DcPin::read() && CsPin::read();
    host_down();
    print(serial, "  the counter stopped: start() status ", refused.status, " (spi_rejected ", spi_rejected,
          "), the D/C ", unmoved ? "never moved" : "MOVED", "; running again: status ", served.status, crlf);
    bench.verdict("the counter stopped, a request with a select setup is answered spi_rejected before the D/C or the "
                  "select moves, nothing received",
                  up && refused.ended && refused.status == spi_rejected && unmoved && kept == 0xC3);
    bench.verdict("the counter running again, the same request is spi_ok",
                  served.ended && served.status == spi_ok && moved);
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

void te_switch_refusal() { switch_refusal_letter<Round, WaitCheck, Serial>(bench, top_index, half_index); }

volatile uint8_t wake_stage = 0;   ///< letter f: which Standby's alarm comes next
volatile uint8_t alarm_hits = 0;

/// Idle until the alarm's handler has run, through the kernel's own idle,
/// forty turns at the most: each ends on an event, and the alarm is one.
bool sleep_to_alarm() {
    const uint8_t before = alarm_hits;
    for (uint8_t turn = 0; turn < 40u && alarm_hits == before; ++turn) {
        Base::CriticalSection cs;
        Base::idle();
    }
    return alarm_hits != before;
}

/// One AWU window: 32 counts of the LSI over 128, its nominal 128 kHz,
/// 32 ms.
void place_alarm() { Awu::arm(8, 31); }

/// Letter f's net: the independent watchdog, fed by the tick. The LSI / 64
/// over 4000 counts is 2 s at its nominal 128 kHz, sixty times the 32 ms of
/// a Standby.
volatile bool net_armed = false;
bool arm_net() {
    if (!net_armed) {
        net_armed = Iwdg::arm(IwdgConfig{.prescaler = IwdgPrescaler::div64, .reload = 3'999u});
    }
    return net_armed;
}

void tf_standby_refusal() {
    if (!Awu::init(true)) {
        bench.verdict("the LSI, which clocks the alarm that ends the Standbys, ready", false);
        return;
    }
    if (!arm_net()) {
        bench.verdict("the watchdog that ends a Standby its alarm does not, armed", false);
        return;
    }
    const bool at_top = Round::set_index(top_index) == RateChange::done;
    console_drain();
    WaitCheck::reset();
    StopWakes w{};
    place_alarm();
    wake_stage = 1u;
    const bool armed = Site::arm(SleepDepth::deep);
    const bool first = sleep_to_alarm();
    w.first = probe_reading<WaitCheck>();
    WaitCheck::reset();
    w.put_back = Rcc::sysclk_source() == rcc_sws_pll;
    w.between = probe_outside<WaitCheck>();
    place_alarm();
    wake_stage = 2u;
    const bool two = first && sleep_to_alarm();   // the same arm: SLEEPDEEP still set
    w.second = probe_reading<WaitCheck>();
    wake_stage = 0u;
    WaitCheck::reset();
    Awu::disarm();
    Site::disarm();
    const bool restored = SysClock::rate_index() == top_index && Rcc::sysclk_source() == rcc_sws_pll;
    w.staged = at_top && armed && two;
    stop_refusal_verdicts<WaitCheck, Serial>(bench, w, restored);
}

// =============================================================================
// g - restore() and a fall
// =============================================================================

struct Restored {
    bool answer = false;
    bool on_hsi = false;
    uint32_t hz = 0;        ///< the record
    uint32_t tree_hz = 0;   ///< the HSI over HPRE as the register holds it
};

Restored restore_reading() {
    Restored r{};
    r.answer = SysClock::restore();
    r.on_hsi = Rcc::sysclk_source() == rcc_sws_hsi;
    r.hz = SysClock::hz();
    r.tree_hz = hsi_hz / hpre_divider(Rcc::hpre_code());
    return r;
}
bool true_to_the_silicon(const Restored& r) { return r.answer && r.on_hsi && r.hz == r.tree_hz; }

bool at_half() { return Round::set_index(half_index) == RateChange::done && SysClock::rate_index() == half_index; }

/// The fall followed, the root brought back. A fall a defect left on the root
/// is put on the HSI first: followed as it stands, the wait states would be
/// lowered under the root and the program lost, not judged.
bool follow() {
    if (Rcc::sysclk_source() != rcc_sws_hsi) {
        (void)Rcc::sysclk_to_hsi();
    }
    return SysClock::follow_failure() == RateChange::done && SysClock::init() && Rcc::sysclk_source() == rcc_sws_pll;
}

/// The tree as a Standby's wake leaves it under the 24 MHz record: the HSI
/// over the standing HPRE / 2, the PLL off (RM 2.3.3).
bool as_woken() {
    const bool moved = Rcc::sysclk_to_hsi();
    Rcc::pll_stop();
    return moved;
}

// THE SWEEP. The divider's store is restore()'s last but a few, behind the
// PLL's lock: a fall between the load of the rate's index and that store -
// some eight instructions in the release listing - leaves the failure body's
// record older than HPRE. No compare can be aimed at eight instructions
// behind a lock whose length is the silicon's, so the letter times one
// restore() on TIM2 undivided and places sweep_tries falls, sweep_step cycles
// apart, up to that length. A fall that lands after the return is none of the
// letter's: not counted. What the lock's own spread leaves of the 240 cycles
// is printed as the number that landed inside; every one of those is judged.
// A landing before the switch to the PLL costs restore() one wait run out
// (clock_timeout_turns), tens of milliseconds at 24 MHz.
constexpr uint8_t sweep_tries = 60u;
constexpr uint32_t sweep_step = 4u;
constexpr uint32_t early_lead = 200u;   ///< cycles: past the entry, inside the PLL's start

void tg_restore_and_fall() {
    const bool at = at_half();
    console_drain();
    const bool moved = stage_fall();
    const bool fell = SysClock::failure_isr<StagedCss>();
    const Restored after = restore_reading();
    bool back = follow();

    (void)start_watch(1u);
    back = at_half() && back;
    back = as_woken() && back;
    const uint16_t t0 = watch();
    const bool whole = SysClock::restore();
    const uint16_t length = static_cast<uint16_t>(watch() - t0);

    Restored early{};
    bool early_inside = false;
    uint8_t inside = 0;
    uint8_t wrong = 0;
    Restored last_wrong{};
    for (uint8_t i = 0; i <= sweep_tries; ++i) {
        const uint32_t lead = i == 0u ? early_lead : length - (sweep_tries - i) * sweep_step;
        back = at_half() && back;
        console_drain();
        fall_made = false;
        fall_in_restore = false;
        back = as_woken() && back;
        (void)place_fall(lead);
        const Restored r = restore_reading();
        disarm_fall();
        if (fall_made) {
            back = follow() && back;
        }
        if (!fall_made || !fall_in_restore) {
            continue;
        }
        if (i == 0u) {
            early = r;
            early_inside = true;
            continue;
        }
        inside = static_cast<uint8_t>(inside + 1u);
        if (!true_to_the_silicon(r)) {
            wrong = static_cast<uint8_t>(wrong + 1u);
            last_wrong = r;
        }
    }
    (void)start_watch(watch_divider);
    back = Round::set_index(top_index) == RateChange::done && back;
    console_drain();
    print(serial, "  a fall not followed: restore() ", after.answer, ", on the HSI ", after.on_hsi, ", the record ",
          after.hz, " Hz, the tree ", after.tree_hz, crlf);
    print(serial, "  a fall as the PLL starts: ", early.answer, ", ", early.on_hsi, ", ", early.hz, ", ", early.tree_hz, crlf);
    print(serial, "  restore() takes ", length, " cycles; of ", sweep_tries, " falls over its last ",
          sweep_tries * sweep_step, ", ", inside, " landed inside, ", wrong, " left wrong");
    if (wrong != 0u) {
        print(serial, " (the last: ", last_wrong.answer, ", ", last_wrong.on_hsi, ", ", last_wrong.hz, ", ",
              last_wrong.tree_hz, ")");
    }
    print(serial, crlf);
    bench.verdict("the falls staged and followed, the PLL back after each",
                  at && moved && fell && whole && early_inside && inside != 0u && back);
    bench.verdict("after a fall nobody has followed restore() enters no root: true, on the HSI, the record its 12 MHz",
                  true_to_the_silicon(after) && after.hz == hsi_hz / 2u);
    bench.verdict("every fall landing inside restore() ends it true, on the HSI, the record the divider in force",
                  true_to_the_silicon(early) && wrong == 0u);
}

// =============================================================================
// h - init() and a fall
// =============================================================================

// init() called again over a tree that runs is where a fall can land ahead of
// the stores that start the root, and the root come up behind it: the PLL,
// stopped by the fall, is started again a few stores later. The falls walk the
// clock's own sequence from before its first store to past its return, `step`
// cycles apart: the last lead is init_past cycles beyond the length measured
// with no fall, the first init_first or as far back as init_tries falls reach.
// That the walk holds the whole sequence is checked, not assumed: the first
// and the last fall must land outside it. A fall between the PLL's start and
// its lock costs a wait run out. init(hz) finds its divider and its rate by
// software divisions, some 2700 of its 2900 cycles: those before the sequence
// opens are not walked, those inside it ask for the wider step.
constexpr uint8_t init_tries = 120u;
constexpr uint32_t init_first = 16u;
constexpr uint32_t init_past = 100u;
constexpr uint32_t init_step = 4u;        ///< init(): 480 cycles walked
constexpr uint32_t init_rate_step = 12u;  ///< init(hz): 1440

struct InitSweep {
    uint16_t length = 0;      ///< cycles of one call with no fall in it
    bool bracketed = false;   ///< the first fall and the last outside the sequence
    uint8_t inside = 0;
    uint8_t ahead = 0;        ///< of those, ahead of init()'s own clearing: a fall before the call
    uint8_t answered = 0;     ///< the rest, answered true: past init()'s last test for a fall
    uint8_t wrong = 0;
    Restored last_wrong{};
    bool back = true;
};

/// The falls along `call`, each from the tree `ready` leaves. A fall that the
/// call itself undoes - landed before it, or inside and ahead of the store that
/// clears the failure - must end with the root back: true, the PLL, the record
/// `rate`.
template <typename Ready, typename Call>
InitSweep init_sweep(uint32_t rate, uint32_t step, Ready ready, Call call) {
    InitSweep s{};
    s.back = ready();
    console_drain();
    const uint16_t t0 = watch();
    s.back = call() && s.back;
    s.length = static_cast<uint16_t>(watch() - t0);
    const uint32_t walk = (init_tries - 1u) * step;
    const uint32_t end = s.length + init_past;
    const uint32_t first = end > walk + init_first ? end - walk : init_first;
    for (uint8_t i = 0; i < init_tries; ++i) {
        s.back = ready() && s.back;
        console_drain();
        fall_made = false;
        fall_in_restore = false;
        (void)place_fall(first + i * step);
        Restored r{};
        r.answer = call();
        r.on_hsi = Rcc::sysclk_source() == rcc_sws_hsi;
        r.hz = SysClock::hz();
        r.tree_hz = hsi_hz / hpre_divider(Rcc::hpre_code());
        const bool failed = SysClock::state() == ClockState::failed;
        const bool in_call = fall_made && fall_in_restore;
        while (!fall_made && fall_armed) {}   // a lead past the return: the fall lands here
        disarm_fall();
        s.back = fall_made && s.back;
        if (i == 0u) {
            s.bracketed = !in_call;
        } else if (i == init_tries - 1u) {
            s.bracketed = !in_call && s.bracketed;
        }
        s.inside = static_cast<uint8_t>(s.inside + (in_call ? 1u : 0u));
        if (SysClock::state() != ClockState::failed) {
            // The call undid the fall, so there is nothing to follow.
            const bool whole = r.answer && !r.on_hsi && r.hz == rate;
            s.ahead = static_cast<uint8_t>(s.ahead + (in_call && whole ? 1u : 0u));
            s.back = whole && s.back;
            continue;
        }
        if (in_call) {
            s.answered = static_cast<uint8_t>(s.answered + (r.answer ? 1u : 0u));
            if (!failed || !r.on_hsi || r.hz != r.tree_hz) {
                s.wrong = static_cast<uint8_t>(s.wrong + 1u);
                s.last_wrong = r;
            }
        }
        s.back = follow() && s.back;
    }
    return s;
}

void init_report(const char* name, const InitSweep& s) {
    print(serial, "  ", name, " takes ", s.length, " cycles; ", s.inside, " falls landed inside, ", s.ahead,
          " ahead of its clearing, ", s.answered, " answered true, ", s.wrong, " left wrong; bracketed ", s.bracketed,
          ", every fall staged and followed ", s.back);
    if (s.wrong != 0u) {
        print(serial, " (the last: on the HSI ", s.last_wrong.on_hsi, ", the record ", s.last_wrong.hz, ", the HSI over HPRE ",
              s.last_wrong.tree_hz, ")");
    }
    print(serial, crlf);
}

bool init_staged(const InitSweep& s) { return s.back && s.inside != 0u && s.bracketed; }

// THE TICK'S BOUND. Ten ticks' worth of HCLK on TIM2 over 8, at 48 MHz 60000
// counts, inside its 16 bits. The count begins anywhere in a tick and ends
// anywhere in one, so 10 +- 1 ticks are read; a tick left at the HSI's reload
// under the PLL would make 20, and one left at the root's under the HSI 5. Both
// count HCLK: no oscillator enters.
constexpr uint32_t tick_span = 10u;

/// Ticks counted in ten milliseconds of a core that runs at `hclk`.
uint32_t ticks_in_span(uint32_t hclk) {
    (void)start_watch(watch_divider);
    const uint32_t t0 = Ticker::ticks();
    while (watch() < tick_span * (hclk / 1'000u) / watch_divider) {}
    return Ticker::ticks() - t0;
}
bool tick_right(uint32_t ticks) { return ticks >= tick_span - 1u && ticks <= tick_span + 1u; }

constexpr uint32_t init_half_hz = Boot::hz / 2u;
InitSweep half_sweep{};

/// init(hz) over a fall that has been followed: refused, nothing done, until an
/// init() has brought the root back.
struct Refused {
    bool staged = false;    ///< the fall made and followed, and the root back behind the refusal
    Restored left{};        ///< the silicon and the record after the call
    uint32_t ticks = 0;     ///< in tick_span of the rate the core runs
    bool served = false;    ///< the same call served again behind init()
} refused;

void init_at_rate_after_followed() {
    const bool fell = stage_fall() && SysClock::failure_isr<StagedCss>() && SysClock::follow_failure() == RateChange::done;
    refused.left.answer = SysClock::init<init_half_hz>();
    refused.left.on_hsi = Rcc::sysclk_source() == rcc_sws_hsi;
    refused.left.hz = SysClock::hz();
    const uint32_t root = refused.left.on_hsi ? hsi_hz : Boot::hz;
    refused.left.tree_hz = root / hpre_divider(Rcc::hpre_code());
    refused.ticks = ticks_in_span(refused.left.tree_hz);
    refused.staged = SysClock::init() && Rcc::sysclk_source() == rcc_sws_pll && fell;
    refused.served = SysClock::init<init_half_hz>() && SysClock::hz() == init_half_hz;
}

/// The falls inside init(hz), in main() before anything moves the rate.
void sweep_init_at_rate() {
    if constexpr (selection_carries(test_letters, 'h')) {
        (void)start_watch(1u);
        const auto at_rate = [] { return SysClock::init<init_half_hz>(); };
        half_sweep = init_sweep(init_half_hz, init_rate_step, [] { return SysClock::init() && SysClock::init<init_half_hz>(); },
                                at_rate);
        init_at_rate_after_followed();
        // init() tells no user the rate: the console and the tick, left at the
        // last fall's, are bound again.
        half_sweep.back = SysClock::init() && Serial::init(clock, 115200) && Ticker::init(clock) && half_sweep.back;
        (void)start_watch(watch_divider);
    }
}

void th_init_and_fall() {
    (void)start_watch(1u);
    const InitSweep whole = init_sweep(Boot::hz, init_step, at_half, [] { return SysClock::init(); });
    (void)start_watch(watch_divider);
    const bool top = Round::set_index(top_index) == RateChange::done;
    console_drain();
    const bool fell = stage_fall() && SysClock::failure_isr<StagedCss>();
    const bool up = SysClock::init() && Rcc::sysclk_source() == rcc_sws_pll && !SysClock::fallen();
    const uint32_t ticks = ticks_in_span(Boot::hz);
    const bool back = Round::set_index(top_index) == RateChange::done;
    init_report("init()", whole);
    init_report("init<24 MHz>()", half_sweep);
    print(serial, "  a fall nobody followed, init(): ", ticks, " ticks in ", tick_span, " ms", crlf);
    bench.verdict("the falls staged along the whole of each call and followed, the PLL back after each",
                  top && back && init_staged(whole) && init_staged(half_sweep));
    bench.verdict("a fall inside init() ends it on the HSI, the record the divider in force, state() failed",
                  whole.wrong == 0u);
    bench.verdict("the same inside init<24 MHz>()", half_sweep.wrong == 0u);
    bench.verdict("init() after a fall nobody followed: the PLL, and the tick at its rate",
                  fell && up && tick_right(ticks));
    print(serial, "  a fall followed, init<24 MHz>(): ", refused.left.answer ? "ANSWERED TRUE" : "refused", ", ",
          refused.left.on_hsi ? "on the HSI" : "ON THE PLL", ", the record ", refused.left.hz, ", the core at ",
          refused.left.tree_hz, "; ", refused.ticks, " ticks in ", tick_span, " ms of the core's clock", crlf);
    // 10 ms of the core's clock hold 10 +- 1 of its ticks: tick_span, above.
    bench.verdict("after a fall followed init<24 MHz>() is refused, nothing done: on the HSI, the record and the tick the "
                  "core's; served again behind an init()",
                  refused.staged && !refused.left.answer && refused.left.on_hsi && refused.left.hz == refused.left.tree_hz &&
                      tick_right(refused.ticks) && refused.served);
}

// =============================================================================
// i - a fall while the rate is told
// =============================================================================
//
// A fall cannot be aimed at the few instructions between two users' commits by
// a timer, so it is made there: ToldFall's commit() does it, once, and the
// users behind it, the tick first, are told the rate the clock loaded before
// it. What each call must leave is read before anything follows the fall, and
// the console, whose divisor is one of those told, speaks after the follow-up.

struct Told {
    bool made = false;    ///< the fall made, and by the telling
    bool answer = false;  ///< the answer the clock owes: the round failed, init() false
    bool on_hsi = false;
    bool failed = false;
    uint32_t hz = 0;
    uint32_t tree_hz = 0;
    uint32_t ticks = 0;
    bool back = false;    ///< followed, the PLL and 48 MHz taken back
};

void fall_now() {
    const bool staged = stage_fall();
    fall_made = SysClock::failure_isr<StagedCss>() && staged;
}

/// The fall armed, `call` made - true when it answered what it owes - and the
/// clock read as it was left, then followed.
template <typename Call>
Told told_reading(Call call) {
    Told t{};
    console_drain();
    fall_made = false;
    ToldFall::arm(fall_now);
    t.answer = call();
    t.made = fall_made && !ToldFall::armed();
    ToldFall::disarm();
    t.on_hsi = Rcc::sysclk_source() == rcc_sws_hsi;
    t.failed = SysClock::state() == ClockState::failed;
    t.hz = SysClock::hz();
    t.tree_hz = hsi_hz / hpre_divider(Rcc::hpre_code());
    t.ticks = ticks_in_span(t.tree_hz);
    t.back = follow() && Round::set_index(top_index) == RateChange::done && SysClock::hz() == Boot::hz;
    return t;
}

void print_told(const char* what, const Told& t) {
    print(serial, "  ", what, ": ", t.answer ? "answered as owed" : "ANSWERED AS IF NOTHING FELL", ", state() ",
          t.failed ? "failed" : "NOT FAILED", ", ", t.on_hsi ? "on the HSI" : "NOT ON THE HSI", ", the record ", t.hz,
          ", the HSI over HPRE ", t.tree_hz, "; ", t.ticks, " ticks in ", tick_span, " ms of the core's clock", crlf);
}

bool told_end(const Told& t) { return t.answer && t.failed && t.on_hsi && t.hz == t.tree_hz; }

void ti_fall_while_told() {
    const bool top = Round::set_index(top_index) == RateChange::done;
    const Told round = told_reading([] { return Round::set_index(half_index) == RateChange::failed; });
    // init() tells the tick only where a fall came before: one made, and followed.
    const bool fell = stage_fall() && SysClock::failure_isr<StagedCss>() && SysClock::follow_failure() == RateChange::done;
    const Told start = told_reading([] { return !SysClock::init(); });
    print_told("a round to 24 MHz", round);
    print_told("init()", start);
    bench.verdict("each fall made while the rate was told, and followed, 48 MHz taken back",
                  top && fell && round.made && round.back && start.made && start.back);
    bench.verdict("a round answers failed: on the HSI, the record the divider in force, state() failed", told_end(round));
    // 10 ms of the core's clock hold 10 +- 1 of its ticks: tick_span, above.
    bench.verdict("and the tick runs at the rate the core runs", tick_right(round.ticks));
    bench.verdict("init() answers false and ends the same way", told_end(start));
    // 10 +- 1 again.
    bench.verdict("and the tick runs at the rate the core runs", tick_right(start.ticks));
}

void banner() {
    print(serial, crlf, "test_ch32_wait on ", device::part_name, " - a wait whose core changes rate under it", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
BRIO_CH32_VECTOR(systick_handler) {
    brio::Ticker::tick();
    if constexpr (brio::selection_carries(brio::test_letters, 'f')) {
        if (net_armed) {
            brio::Iwdg::refresh();
        }
    }
}
BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }
BRIO_CH32_VECTOR(i2c1_ev_handler) {
    if constexpr (i2c_letters) {
        (void)Wire::isr();
    }
}
BRIO_CH32_VECTOR(i2c1_er_handler) {
    if constexpr (i2c_letters) {
        (void)Wire::error_isr();
    }
}

/// TIM2's compare: the staged fall, between the two stamps.
BRIO_CH32_VECTOR(tim2_handler) {
    if constexpr (brio::selection_carries(brio::test_letters, 'a') || spi_letters ||
                  brio::selection_carries(brio::test_letters, 'g') || brio::selection_carries(brio::test_letters, 'h')) {
        fall_entry = watch();
        Watch::interrupts(Watch::compare_interrupt(0), false);
        Watch::clear_flags(Watch::compare_flag(0));
        if (fall_armed) {
            fall_armed = false;
            bool down = true;
            if constexpr (spi_letters) {
                down = !select_asked || !CsPin::read();
            }
            fall_inside = in_wait && down;
            fall_in_restore = SysClock::switching();
            const bool staged = stage_fall();
            fall_made = SysClock::failure_isr<StagedCss>() && staged;
        }
        fall_exit = watch();
    }
}

/// The handler letters e and f ask their wait from.
BRIO_CH32_VECTOR(software_handler) {
    if constexpr (brio::selection_carries(brio::test_letters, 'e') || brio::selection_carries(brio::test_letters, 'f')) {
        WaitCheck::answer<SysClock>(WaitCheck::in_commit, [] { return brio::delay_us(clock, WaitCheck::wait_us); });
    }
}

/// The wake of letter f's Standbys: the probe first, SYSCLK still where the
/// wake left it; the first one then puts the rate back, the Standby still
/// armed. The alarm is one window: the unit counts on and would fire again.
BRIO_CH32_VECTOR(awu_handler) {
    if constexpr (brio::selection_carries(brio::test_letters, 'f')) {
        if (const uint8_t stage = wake_stage; stage != 0u) {
            wake_stage = 0u;
            WaitCheck::answer<SysClock>(brio::Rcc::sysclk_source() != brio::rcc_sws_pll,
                                        [] { return brio::delay_us(clock, WaitCheck::wait_us); });
            if (stage == 1u) {
                (void)SysClock::restore();
            }
        }
        brio::Awu::disarm();
        alarm_hits = static_cast<uint8_t>(alarm_hits + 1u);
    }
}

int main() {
    const bool by_watchdog = (brio::Reset::take_flags() & brio::ResetFlag::independent_watchdog) != 0u;
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    Watch::init();
    const bool watch_ok = start_watch(watch_divider);
    brio::Pfic::enable(brio::Irq::tim2);
    brio::Pfic::enable(brio::Irq::software);
    brio::enable_interrupts();
    sweep_init_at_rate();

    bench.letter('a', "a staged fall, 48 MHz to 24, inside delay_us()", ta_fall_in_delay);
    if constexpr (spi_letters) {
        bench.letter('b', "the same fall inside an SPI select's setup", tb_fall_in_setup);
        bench.letter('c', "a select's setup, the counter stopped: refused", tc_setup_refused);
    }
    if constexpr (i2c_letters) {
        bench.letter('d', "unstick(), the counter stopped: refused", td_unstick_refused);
    }
    bench.letter('e', "a handler's delay_us() inside a switch refused", te_switch_refusal);
    bench.letter('f', "a handler's delay_us() in two Standbys' wake windows refused", tf_standby_refusal);
    bench.letter('g', "restore() after a fall, and with falls landing inside it", tg_restore_and_fall);
    bench.letter('h', "init() and init(hz) with falls landing inside them", th_init_and_fall);
    bench.letter('i', "a round and init() with a fall landing while the rate is told", ti_fall_while_told);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL48" : "FAILED", " tick=", tick_ok ? "STK" : "FAILED",
                    " watch=", watch_ok ? "TIM2" : "FAILED", brio::crlf);
        if (by_watchdog) {
            brio::print(serial, "THE WATCHDOG ENDED THE LAST RUN: a Standby was not ended by its alarm", brio::crlf);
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
