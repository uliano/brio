// test_stm32f4_round - the bench suite for the COMMITMENT on the STM32F4:
// a program whose platform type is managed and names its dynamic clock
// (util/power.hpp's Managed), so that every switch during
// run() is its power manager's clock round and every vote - the bus
// object's, a probe's - is a commitment held until the manager's Resume
// (docs/design/power.md, "A vote is a commitment"). The letters are
// util/test_round.hpp's, over this chip's clock, console, tick and Stop
// site; the bus object under them runs on that header's scripted engine,
// so what is judged is the arbitration, with nothing to wire.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The console is the board's virtual COM port (the
// ST-LINK's on the Nucleo, a USB-serial adapter on PA9/PA10 on the black
// pill). Letter d sleeps for real: a Stop that the timed site ends at the
// time event the letter arms (the RTC's wake-up timer on the LSE). Letter
// a's console bytes across its two switches are judged at the far end, by
// content: `brio run` reads its numbered stream of marked lines whole.
//
// THE CLOCK RUNS FROM THE FIRST LETTER ON. The kernel pack's init_all()
// tells the declared clock that run() has begun; a dynamic clock has no
// public switch, so every switch here is the power manager's round.
//
// What is exercised, letter by letter:
//   a  a clock round with the console's line on its way out: the voters
//      hold, the switch waits for the ring and the tail, then one Resume
//   b  a bus request arriving in a clock round: held by the bus, then
//      started after the switch, released by its Resume
//   c  the clock round's deadline: a voter that withholds its answer, the
//      round ended at the deadline, the late answer closing the accounts
//   d  a sleep round with new work arriving: while the votes are counted
//      (the round refused) and once the site is armed (the wake, the site
//      disarmed before the transfer starts)
//   e  THE ROUND'S COSTS: the users' prepare() fold in cycles, a round each
//      way split at the switch (dispatches before it, the switch, dispatches
//      after it), and the latency a round adds to a bus request it holds
//
// build: boards = f411ce,f446re
// build: monitor_speed = 115200

#include <stdint.h>

#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/dwt.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pwr.hpp"
#include "stm32f4/rtc.hpp"
#include "stm32f4/sleep.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/usart.hpp"
#include "util/bus_master.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_round.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

#if defined(STM32F411xE)
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr uint8_t console_instance = 1;
using Top = Clock<ClockSource::pll_hse, 100'000'000, 25'000'000>;
#else
constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
constexpr uint8_t console_instance = 2;
using Top = Clock<ClockSource::pll_hse, 180'000'000, 8'000'000, HseMode::bypass>;
#endif
using Low = Clock<ClockSource::hsi, 16'000'000>;

using Serial = Uart<console_instance, console_pins>;
constexpr Serial serial;

// =============================================================================
// e - THE ROUND'S COSTS: the users' prepare(), the switch, the dispatches, the
// latency a held request pays
// =============================================================================
//
// The rows of the clock round's cost table (cycles and latency) measured on
// this chip, every figure printed. The ruler is the DWT's cycle counter, which
// counts core cycles at whatever rate the core runs, so each span is read at
// the rate it ran at: the dispatches before the switch at the rate left, those
// after it at the rate reached, and the switch itself - which parks on the
// HSI before it rises - between the two, printed as a bracket of microseconds
// (its cycles at the faster rate and at the slower). CostStamp, the last user
// the clock lists, stamps the counter at its prepare() - the last before the
// switch's sequence - and at its commit() - the last after it.
//
//   1. the users' prepare() fold, users_prepare<Ticker, Serial, Witness,
//      CostStamp>(), with interrupts masked: the fewest cycles of 16 warm
//      calls, against the bound counted in this image's listing (below);
//   2. a round each way between the two rates, the voter answering at once and
//      the console drained: from the post to the clock's switch (the manager's
//      PrepareRate, the votes, the switch's own users' prepare()), the switch,
//      and from it to the requester's RateOutcome;
//   3. a bus request posted in the same turn as a round, against the same
//      request posted with no round: the latency the hold adds.
//
// THE BOUNDS, DERIVED. 1: users_prepare() over these four users is, in the
// release listing of this image, the tick's and the witness's answers folded
// away, CostStamp's counter store, and Uart::prepare(): CR1's UE, the divisor
// the new rate would need (apb_hz_at()'s prescaler search, at most five turns
// of a UDIV, the one after its last turn, and usart_brr()'s UDIV) and the
// ring's and TC's idle check - 106 instructions and seven UDIVs on the
// longest path, counted in the STM32F411CE's image (the letter builds for the
// STM32F446RE too, whose listing was not counted: there the figure is printed
// against the same bound). At most three cycles an instruction warm from the
// ART (a taken branch's refill), at most twelve a UDIV (Cortex-M4 TRM, 2 to
// 12), four more for each of the three loads over APB2: 106 x 3 + 7 x 12 +
// 3 x 4 = 414 cycles; 420 bounds it. 2: both rounds answer `done` at the rate
// asked; their spans are printed, not judged - no figure of the manual or of
// the design bounds a dispatch chain at two rates. 3: the held request, posted
// to a bus already holding for an open round (letter b's staging, hold_leg()),
// starts after the switch - judged by the ORDER, as letter b judges it: the
// witness's commit took a new stamp of RoundTrace in this leg and the engine's
// start a later one (util/test_round.hpp) - and its round answered done at
// the rate asked; the request with no round is answered; the latencies are
// printed: the held one is the switch and the Resume's dispatch as a request
// that arrived while the bus held sees them.

struct CostStamp {
    static inline uint32_t prepared = 0;
    static inline uint32_t committed = 0;
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) {
        prepared = CycleCounter::now();
        return ClockReady::ready;
    }
    static void commit(uint32_t) { committed = CycleCounter::now(); }
};

using Witness = RoundWitness<Serial>;
using SysClock = DynamicClock<Rates<Top, Low>, Ticker, Serial, Witness, CostStamp>;
constexpr SysClock clock;
constexpr uint8_t low_index = 1;

using P = Managed<Stm32f4Platform<>, SysClock>;
/// The timed site: a Stop whose wake the RTC's wake-up timer places on
/// the kernel's next deadline (stm32f4/sleep.hpp), the LSE crystal both
/// bench boards carry as its clock.
constexpr TimedSleepConfig timed_cfg{.rtcclk_hz = 32'768,
                                     .source = RtcClockSource::lse,
                                     .wipe_domain = true,
                                     .fast_clock = RtcWakeupClock::div16};
using Site = Stm32f4TimedSleepSite<P, SysClock, timed_cfg>;

/// The round's deadline: a console line of 54 bytes takes 4.7 ms at
/// 115200 baud and the switch to the PLL under 1 ms; 100 ms is margin
/// enough for every letter's wait and short enough to judge.
constexpr uint32_t deadline = ticks_from_ms<P>(100);

using Engine = RoundEngine<P, Site>;
using Bus = BusMaster<Engine, P>;
using Req = RoundRequester<P, Bus, Engine>;
using Probe = RoundProbe<P>;
using Pm = PowerManager<P, Site, PowerConfig{.rate_deadline_ticks = deadline}, Bus, Probe>;
using K = Tenuto<P, Req, Probe, Bus, Pm>;
using L = RoundLetters<P, K, Pm, Bus, Engine, SysClock, Site, Serial, deadline>;

TestBench<Serial> bench;

void ta_clock_busy() { L::clock_busy_console(bench, low_index); }
void tb_bus_in_round() { L::bus_in_round(bench, low_index); }
void tc_deadline() { L::deadline_ends(bench, low_index); }
void td_sleep_new_work() { L::sleep_new_work(bench); }

/// One round's spans, in core cycles (the file's letter e).
struct RoundLeg {
    bool ok = false;
    uint32_t f0 = 0;     ///< the rate left
    uint32_t f1 = 0;     ///< the rate reached
    uint32_t pre = 0;    ///< the post to the last prepare(), at f0
    uint32_t sw = 0;     ///< the last prepare() to the last commit(), across the switch
    uint32_t post = 0;   ///< the last commit() to the RateOutcome seen, at f1
};

RoundLeg round_leg(uint8_t to) {
    RoundLeg g{};
    g.f0 = SysClock::hz();
    const uint8_t before = Req::rates;
    uint32_t seen = 0;
    const uint32_t t0 = CycleCounter::now();
    if (!post<Pm>(RateRequested{SysClock::rate_hz(to), reply_to<Req, RateOutcome>()})) {
        return g;
    }
    const bool answered = L::drive_until([&] {
        if (Req::rates != before) {
            seen = CycleCounter::now();
            return true;
        }
        return false;
    }, L::round_budget);
    g.f1 = SysClock::hz();
    g.pre = CostStamp::prepared - t0;
    g.sw = CostStamp::committed - CostStamp::prepared;
    g.post = seen - CostStamp::committed;
    g.ok = answered && Req::rate == RateResult::done && SysClock::hz() == SysClock::rate_hz(to);
    return g;
}

/// A bus request posted with no round, or HELD by one to `to`, staged as
/// util/test_round.hpp's bus_in_round() stages it: the probe withholds its
/// vote, the round is posted and driven until the probe is asked - the round
/// open, the bus idle and holding - and only then is the request posted, the
/// counter read, and the probe let answer. The cycles from that post to the
/// engine's start, the request then let finish. (Posted in the same turn as
/// the round, the request would reach the bus first: the pack lists the bus
/// above the manager, and an idle bus with no round open starts it at once.)
struct HoldLeg {
    bool ok = false;
    bool round_done = false;     ///< the leg's own round answered done at the rate asked
    bool after_switch = false;   ///< the witness stamped in this leg, the engine after it
    uint32_t cycles = 0;
    uint32_t f_lo = 0;
    uint32_t f_hi = 0;
};

HoldLeg hold_leg(bool with_round, uint8_t to) {
    HoldLeg h{};
    const uint32_t f0 = SysClock::hz();
    const uint8_t starts = Engine::starts;
    const uint8_t dones = Req::dones;
    const uint8_t rates = Req::rates;
    const uint8_t witness_before = Witness::stamp;
    bool opened = true;
    if (with_round) {
        Probe::withhold = true;
        const uint8_t asked = Probe::asked;
        opened = post<Pm>(RateRequested{SysClock::rate_hz(to), reply_to<Req, RateOutcome>()}) &&
                 L::drive_until([asked] { return Probe::asked != asked; }, 2u);
    }
    uint32_t started = 0;
    const uint32_t t0 = CycleCounter::now();
    const bool posted = post<Bus>(typename Engine::Request{4, reply_to<Req, BusDone>()});
    if (with_round) {
        Probe::answer_now();
    }
    const bool went = L::drive_until([&] {
        if (Engine::starts != starts) {
            started = CycleCounter::now();
            return true;
        }
        return false;
    }, L::round_budget);
    h.cycles = started - t0;
    const uint32_t f1 = SysClock::hz();
    h.f_lo = f0 < f1 ? f0 : f1;
    h.f_hi = f0 < f1 ? f1 : f0;
    const bool done = L::drive_until([dones] { return Req::dones != dones; }, Engine::engine_ticks + 2u);
    const bool answered = !with_round || L::drive_until([rates] { return Req::rates != rates; }, L::round_budget);
    h.ok = opened && posted && went && done && answered && Req::done == bus_ok;
    h.round_done = with_round && answered && Req::rate == RateResult::done && SysClock::hz() == SysClock::rate_hz(to);
    h.after_switch = Witness::stamp != witness_before && Engine::stamp > Witness::stamp;
    return h;
}

/// Cycles to microseconds at `hz`, rounded down / up.
uint32_t us_down(uint32_t cycles, uint32_t hz) { return cycles / (hz / 1'000'000u); }
uint32_t us_up(uint32_t cycles, uint32_t hz) { return (cycles + hz / 1'000'000u - 1u) / (hz / 1'000'000u); }

void print_leg(const char* what, const RoundLeg& g) {
    const uint32_t lo = g.f0 < g.f1 ? g.f0 : g.f1;
    const uint32_t hi = g.f0 < g.f1 ? g.f1 : g.f0;
    print(serial, "  ", what, ": ", g.ok ? "done" : "NOT DONE", "; to the switch ", g.pre, " cycles (",
          us_up(g.pre, g.f0), " us at ", g.f0 / 1'000'000u, " MHz), the switch ", g.sw, " cycles (",
          us_down(g.sw, hi), " to ", us_up(g.sw, lo), " us), from it to the answer ", g.post, " cycles (",
          us_up(g.post, g.f1), " us at ", g.f1 / 1'000'000u, " MHz)", crlf);
}

void te_costs() {
    const uint8_t from = SysClock::rate_index();
    const uint8_t to = from == 0u ? low_index : 0u;
    L::fresh();
    (void)wait_ticks<P>([] { return Serial::tx_idle(); }, ticks_from_ms<P>(200));

    // 1. The users' prepare() fold, masked, the fewest of 16 warm calls.
    uint32_t fold = 0xFFFF'FFFFu;
    for (uint8_t k = 0; k < 16u; ++k) {
        InterruptGuard guard;
        const uint32_t t0 = CycleCounter::now();
        const ClockReady r = users_prepare<Ticker, Serial, Witness, CostStamp>(SysClock::hz());
        const uint32_t d = CycleCounter::now() - t0;
        if (r == ClockReady::ready && d < fold) {
            fold = d;
        }
    }

    // 2. A round each way; 3. the hold, each way too. Nothing prints until
    // the core is back at the rate it left: the black pill's HSI runs
    // several percent slow (docs/stm32f4/clock.md), enough to garble a line.
    const RoundLeg away = round_leg(to);
    const RoundLeg back = round_leg(from);
    const HoldLeg alone = hold_leg(false, to);
    const HoldLeg held_away = hold_leg(true, to);
    const HoldLeg held_back = hold_leg(true, from);
    const bool home = SysClock::rate_index() == from;

    print(serial, "  the users' prepare() fold: ", fold, " cycles (bound 420)", crlf);
    print_leg("a round away", away);
    print_leg("a round back", back);
    print(serial, "  a bus request with no round: ", alone.cycles, " cycles to its start (", us_up(alone.cycles,
          alone.f_lo), " us); in a round away: ", held_away.cycles, " cycles (", us_down(held_away.cycles,
          held_away.f_hi), " to ", us_up(held_away.cycles, held_away.f_lo), " us); in a round back: ",
          held_back.cycles, " cycles (", us_down(held_back.cycles, held_back.f_hi), " to ",
          us_up(held_back.cycles, held_back.f_lo), " us)", crlf);
    bench.verdict("the users' prepare() fold answers ready within the listing's 420 cycles", fold <= 420u);
    bench.verdict("both rounds done, each at the rate asked", away.ok && back.ok);
    bench.verdict("a request with no round is started and answered", alone.ok);
    bench.verdict("a request held by a round starts only after the switch (the witness's commit stamped in the leg, "
                  "the engine's start after it), both ways, its round done at the rate asked, and is answered",
                  held_away.ok && held_back.ok && held_away.round_done && held_back.round_done &&
                      held_away.after_switch && held_back.after_switch);
    bench.verdict("and back at the rate it left", home);
}

void banner() {
    print(serial, crlf, "test_stm32f4_round - the commitment: clock rounds and sleep rounds", crlf);
    bench.menu();
}

}   // namespace

// ---- target glue ------------------------------------------------------------
#if defined(STM32F411xE)
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
#else
extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void RTC_WKUP_IRQHandler() { Site::isr(); }
/// The crystal's failure: the clock's body and the manager's count, nothing
/// posted (a non-maskable handler lands inside any masked section); the
/// kernel's next turn rings the manager.
extern "C" void NMI_Handler() { (void)Pm::failure_isr(); }

int main() {
    brio::Pwr::bus_clock(true);
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    const bool site_ok = Site::init();
    (void)brio::CycleCounter::init();   // every Cortex-M4F here implements CYCCNT (DWT_CTRL.NOCYCCNT reads 0)
    brio::Nvic::enable(brio::Rtc::wakeup_irq());
    brio::enable_interrupts();

    bench.letter('a', "a clock round with the console's line on its way out", ta_clock_busy);
    bench.letter('b', "a bus request arriving in a clock round", tb_bus_in_round);
    bench.letter('c', "the clock round's deadline", tc_deadline);
    bench.letter('d', "a sleep round with new work arriving", td_sleep_new_work);
    bench.letter('e', "the round's costs: the users' prepare(), the switch, the dispatches, a held request",
                 te_costs);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL" : "FAILED", " ",
                    SysClock::hz(), " Hz tick=", tick_ok ? "SysTick" : "FAILED", " site=",
                    site_ok ? "RTC" : "FAILED", brio::crlf);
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
