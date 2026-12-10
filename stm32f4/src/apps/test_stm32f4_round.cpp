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
//
// build: boards = f411ce,f446re
// build: monitor_speed = 115200

#include <stdint.h>

#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "stm32f4/clock.hpp"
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

using Witness = RoundWitness<Serial>;
using SysClock = DynamicClock<Rates<Top, Low>, Ticker, Serial, Witness>;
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
    brio::Nvic::enable(brio::Rtc::wakeup_irq());
    brio::enable_interrupts();

    bench.letter('a', "a clock round with the console's line on its way out", ta_clock_busy);
    bench.letter('b', "a bus request arriving in a clock round", tb_bus_in_round);
    bench.letter('c', "the clock round's deadline", tc_deadline);
    bench.letter('d', "a sleep round with new work arriving", td_sleep_new_work);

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
