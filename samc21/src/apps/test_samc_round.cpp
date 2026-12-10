// test_samc_round - the bench suite for the COMMITMENT's sleep round on the
// SAM C21: a program whose platform type is managed
// (util/power.hpp's Managed; the clock is fixed here, so no clock
// round exists), so that every vote - the bus object's, a probe's - is a
// commitment held until the power manager's Resume (docs/design/power.md,
// "A vote is a commitment"). The letter is util/test_round.hpp's, over
// this chip's console, SysTick and standby site; the bus object under it runs on that header's
// scripted engine, so what is judged is the arbitration, with nothing to
// wire.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The console is SERCOM5 on PB30/PB31. The letter sleeps for real: a
// deep rung that the timed site ends at the time event the letter arms
// (the RTC's compare).
//
// What is exercised:
//   d  a sleep round with new work arriving: while the votes are counted
//      (the round refused) and once the site is armed (the wake, the site
//      disarmed before the transfer starts)
//
// build: boards = c21j
// build: monitor_speed = 115200

#include <stdint.h>

#include "samc21/clock.hpp"
#include "samc21/pin.hpp"
#include "samc21/platform.hpp"
#include "samc21/sercom.hpp"
#include "samc21/sleep.hpp"
#include "samc21/ticker.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "util/bus_master.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_round.hpp"
#include "util/testbench.hpp"


namespace {

using namespace brio;

using SysClock = Clock<ClockSource::internal, 48'000'000>;
constexpr SysClock clock;
constexpr UartPads console_pads{
    .tx = SercomPad::pad0,
    .rx = SercomPad::pad1,
    .tx_pin = {'B', 30, PinFunction::d},
    .rx_pin = {'B', 31, PinFunction::d},
};
using Serial = Uart<5, console_pads>;
constexpr Serial serial;
using P = Managed<SamPlatform, SysClock>;
using Site = SamTimedSleepSite<P>;

/// The round letters' clock-round deadline, unused here (no clock round
/// exists under a fixed clock), named for the letters' type.
constexpr uint32_t deadline = ticks_from_ms<P>(100);

using Engine = RoundEngine<P, Site>;
using Bus = BusMaster<Engine, P>;
using Req = RoundRequester<P, Bus, Engine>;
using Probe = RoundProbe<P>;
using Pm = PowerManager<P, Site, PowerConfig{}, Bus, Probe>;
using K = Tenuto<P, Req, Probe, Bus, Pm>;
using L = RoundLetters<P, K, Pm, Bus, Engine, SysClock, Site, Serial, deadline>;

TestBench<Serial> bench;

void td_sleep_new_work() { L::sleep_new_work(bench); }

void banner() {
    print(serial, crlf, "test_samc_round - the commitment: sleep rounds", crlf);
    bench.menu();
}

}   // namespace

extern "C" void SERCOM5_Handler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void RTC_Handler() { Site::isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    const bool site_ok = Site::init();
    brio::enable_interrupts();

    bench.letter('d', "a sleep round with new work arriving", td_sleep_new_work);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "up" : "FAILED", " tick=",
                    tick_ok ? "up" : "FAILED", " site=", site_ok ? "up" : "FAILED", brio::crlf);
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
