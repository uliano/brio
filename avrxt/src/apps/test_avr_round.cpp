// test_avr_round - the bench suite for the COMMITMENT on the AVR DA, DB
// and EA: a program whose platform type is managed and names its dynamic clock
// (util/power.hpp's Managed), so that every switch
// during run() is its power manager's clock round and every vote - the bus
// object's, a probe's - is a commitment held until the manager's Resume
// (docs/design/power.md, "A vote is a commitment"). The letters are
// util/test_round.hpp's, over this chip's clock (the main prescaler over
// the board's source), console, RTC tick and standby/power-down site; the
// bus object under them runs on that header's scripted engine, so what is
// judged is the arbitration, with nothing to wire.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The console is USART2 on PF4/PF5. The tick is the RTC's
// PIT, which no switch of the main clock moves and which keeps counting in
// standby: letter d sleeps for real, in standby, the PIT's interrupt ending
// each tick's sleep until the time event the letter arms. Letter a's
// console bytes across its two switches are judged at the far end, by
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
//
// build: boards = db48,db64,da48,ea48
// build: monitor_speed = 460800

#include <avr/interrupt.h>
#include <stdint.h>

#include "avrxt/clock.hpp"
#include "avrxt/platform.hpp"
#include "avrxt/sleep.hpp"
#include "avrxt/ticker.hpp"
#include "avrxt/usart.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "util/bus_master.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_round.hpp"
#include "util/testbench.hpp"

#include "board.hpp"

namespace {

using namespace brio;

using Serial = Uart<2, Route::alt1>;
constexpr Serial serial;

using Witness = RoundWitness<Serial>;
using SysClock = DynamicClock<board::Clock, Serial, Witness>;
constexpr SysClock clock;
constexpr uint8_t half_index = 1;   // the main prescaler at 2 (avrxt/clock.hpp's clock_divs)

using P = Managed<AvrPlatform, SysClock>;

/// The round's deadline: a console line of 54 bytes takes 1.2 ms at
/// 460800 baud and the prescaler's switch is one protected write; 100 ms
/// is margin enough for every letter's wait and short enough to judge.
constexpr uint32_t deadline = ticks_from_ms<P>(100);

using Engine = RoundEngine<P, AvrSleepSite>;
using Bus = BusMaster<Engine, P>;
using Req = RoundRequester<P, Bus, Engine>;
using Probe = RoundProbe<P>;
using Pm = PowerManager<P, AvrSleepSite, PowerConfig{.rate_deadline_ticks = deadline}, Bus, Probe>;
using K = Tenuto<P, Req, Probe, Bus, Pm>;
using L = RoundLetters<P, K, Pm, Bus, Engine, SysClock, AvrSleepSite, Serial, deadline>;

TestBench<Serial> bench;

void ta_clock_busy() { L::clock_busy_console(bench, half_index); }
void tb_bus_in_round() { L::bus_in_round(bench, half_index); }
void tc_deadline() { L::deadline_ends(bench, half_index); }
void td_sleep_new_work() { L::sleep_new_work(bench); }

void banner() {
    print(serial, crlf, "test_avr_round - the commitment: clock rounds and sleep rounds", crlf);
    bench.menu();
}

}   // namespace

ISR(USART2_RXC_vect) { (void)Serial::rxc(); }
ISR(USART2_DRE_vect) { Serial::dre(); }
ISR(RTC_PIT_vect) { brio::Ticker::pit(); }

int main() {
    const bool clock_ok = SysClock::init();
    Serial::init(clock, 460800);
    Ticker::init();
    sei();

    bench.letter('a', "a clock round with the console's line on its way out", ta_clock_busy);
    bench.letter('b', "a bus request arriving in a clock round", tb_bus_in_round);
    bench.letter('c', "the clock round's deadline", tc_deadline);
    bench.letter('d', "a sleep round with new work arriving", td_sleep_new_work);

    print(serial, crlf, "boot: clk=", clock_ok ? "up" : "FAILED", " ", SysClock::hz(), " Hz", crlf);
    banner();
    bench.prompt();
    for (;;) {
        uint8_t c;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));
        }
        bench.prompt();
    }
}
