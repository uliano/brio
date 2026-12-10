// test_stm32h5_round - the bench suite for the COMMITMENT's sleep round on the
// STM32H5: a program whose platform type is managed
// (util/power.hpp's Managed; the clock is fixed here, so no clock
// round exists), so that every vote - the bus object's, a probe's - is a
// commitment held until the power manager's Resume (docs/design/power.md,
// "A vote is a commitment"). The letter is util/test_round.hpp's, over
// this chip's console, SysTick and Stop site; the bus object under it runs on that header's
// scripted engine, so what is judged is the arbitration, with nothing to
// wire.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The console is the board file's USART. The letter sleeps for real: a
// deep rung that the timed site ends at the time event the letter arms
// (the RTC's wake-up timer).
//
// What is exercised:
//   d  a sleep round with new work arriving: while the votes are counted
//      (the round refused) and once the site is armed (the wake, the site
//      disarmed before the transfer starts)
//
// build: boards = h562rg,h562vg
// build: monitor_speed = 115200

#include <stdint.h>

#include "stm32h5/clock.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/rtc.hpp"
#include "stm32h5/sleep.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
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

using SysClock = board::Clock;
constexpr SysClock clock;
constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;
using P = Managed<Stm32h5Platform<>, SysClock>;
using Site = Stm32h5TimedSleepSite<P, SysClock>;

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
    print(serial, crlf, "test_stm32h5_round - the commitment: sleep rounds", crlf);
    bench.menu();
}

}   // namespace

extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void RTC_IRQHandler() { Site::isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    const bool site_ok = Site::init();
    brio::Nvic::enable(brio::Rtc::irq());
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
