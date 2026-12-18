// test_stm32g4_port - the reference bench suite for the STM32G4's GPIO
// PORTS (RM0440 ch. 9, stm32g4/pin.hpp): what the pin verbs do to a pad
// beyond the port's own registers.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// THE PADS. The console is USART2 on PA2/PA3, wired to the WeAct
// MiniDebug's virtual COM port. Letter t drives:
//   PA9        UCPD1_DBCC1, driven HIGH so that PB6's dead-battery
//              pull-down is armed while it is staged (DS12288 table 12,
//              note 6). ON THE PAIR PA9 is the wire to the STM32F411's PA3,
//              its USART2_RX: this board is that wire's driver, and the
//              letter runs with the far board dark (held in reset, its pads
//              analog) or running an image that leaves PA3 an input.
//   PB6        UCPD1_CC1, configured and read: nothing else on the board
//              reaches it (docs/boards/weact-g474ce.md)
//   PB4        UCPD1_CC2 (and NJTRST, unused under SWD): configured, its
//              level not judged - its arming pad PA10 is the far board's
//              TX wire, which this board does not drive
//   PB5        a free pad of the same port, the one that must NOT release
//
// What is exercised, letter by letter:
//   t  THE TYPE-C DEAD-BATTERY PULL-DOWNS released by the pin verbs:
//      PB6 falls low each time the pull-downs are given back with PA9
//      high, and comes back high when a verb configures it; every
//      configuring verb on PB4 or PB6 - and none on another pad - sets
//      PWR_CR3.UCPD1_DBDIS
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/delay.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/dwt.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/pin.hpp"
#include "stm32g4/platform.hpp"
#include "stm32g4/ticker.hpp"
#include "stm32g4/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

/// The ruler of the suite's waits: the DWT's cycle counter, started in
/// main(). It counts while interrupts are masked (stm32g4/dwt.hpp).
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// A pad under its own pull settles in a few time constants of the pull
/// against the pad: RPU 55 kOhm at most (DS12288 table 54) against the
/// pad's 5 pF and the board's, under 20 pF together, is 1.1 us; 20 us is
/// eighteen of them.
void settle() { spin_us<Ruler>(20u); }

// =============================================================================
// t - the Type-C dead-battery pull-downs, released by the pin verbs
// =============================================================================
// stm32g4/pin.hpp: PB6 (UCPD1_CC1) and PB4 (UCPD1_CC2) carry a 5.1 kOhm
// pull-down out of every reset while their arming pad - PA9 for PB6, PA10
// for PB4 - is high (DS12288 table 12, note 6), until PWR_CR3.UCPD1_DBDIS
// is set (RM0440 6.4.3), and every verb that configures PB4 or PB6 sets it
// first. The bit is read-write: ucpd_dead_battery(true) clears it and
// gives the pull-downs back, which is what lets this letter stage the
// pull-down as often as it likes. Two questions:
//
// 1. THE PAD, STAGED. PA9 driven high and PB6 configured as an input with
//    its pull-up, the pull-downs are given back: PB6 must fall LOW - the
//    pull-down standing - and the verb that configures it again must bring
//    it back HIGH. Eight rounds a run. The bounds (DS12288 table 54: RPU
//    25..55 kOhm; an FT_c pad's VIL 0.25 x VDD and VIH 0.7 x VDD, its
//    leakage 2000 nA): with the pull-down standing the pad sits at VDD x
//    Rd / (Rd + RPU), under VIL for any Rd up to 0.25 x 25 / 0.75 = 8.3
//    kOhm, the nominal 5.1 kOhm with 63 % to spare; released, at least at
//    VDD - 2 uA x 55 kOhm = 3.3 - 0.11 = 3.19 V against VIH = 2.31 V. How
//    long the pull-down takes to switch in is not documented, so the fall
//    is waited for with a budget of 1000 us - nine hundred time constants
//    of 1.1 us - and its time printed. On the tree before the pin verbs
//    released, PB6 stays low after the verb: that is this verdict failing.
// 2. WHICH VERBS RELEASE. The pull-downs given back, ONE verb run, and the
//    bit read: set after every configuring verb on PB6 or PB4, still clear
//    after a verb on PB5 and after the mask form naming neither.
using Arm = Pin<'A', 9>;
using Cc1 = Pin<'B', 6>;
using Cc2 = Pin<'B', 4>;
using Other = Pin<'B', 5>;

bool dbdis() { return (PWR->CR3 & PWR_CR3_UCPD_DBDIS) != 0u; }

/// The pull-downs given back through the stratum's own verb, `verb` run,
/// the bit asked: true when the verb set it.
template <class Verb>
bool sets_dbdis(Verb verb) {
    (void)ucpd_dead_battery(true);
    verb();
    return dbdis();
}

constexpr uint8_t rounds = 8;

void tt_dead_battery() {
    static_assert(ucpd_dead_battery_bit != 0u, "the STM32G474 has PWR_CR3.UCPD1_DBDIS");
    Arm::output(true);
    settle();

    // 1 - the pad, staged.
    uint8_t staged = 0;
    uint8_t high_after = 0;
    uint32_t fall_worst = 0;
    Cc1::input(PinPull::up);
    settle();
    const bool high_first = Cc1::read();
    for (uint8_t i = 0; i < rounds; ++i) {
        (void)ucpd_dead_battery(true);
        const auto fall = cycles_until<Ruler>([] { return !Cc1::read(); }, 1'000u);
        if (fall) {
            ++staged;
            fall_worst = *fall > fall_worst ? *fall : fall_worst;
        }
        Cc1::input(PinPull::up);
        settle();
        high_after += Cc1::read() ? 1u : 0u;
    }
    Cc1::analog();
    print(serial, "  PB6 under its own pull-up, PA9 high: ", high_first ? "high" : "LOW", " once configured; ",
          staged, " of ", rounds, " rounds fell low once the pull-downs were given back (the slowest in ",
          fall_worst / (SysClock::hz / 1'000'000u), " us), ", high_after, " high again once configured", crlf);
    bench.verdict("PB6 reads high once a verb has configured it (3.19 V against VIH 2.31 V)", high_first);
    bench.equals("rounds in which PB6 fell low within 1000 us of the pull-downs given back, PA9 high", staged,
                 rounds);
    bench.equals("rounds in which the verb that configured PB6 again brought it back high", high_after, rounds);

    // 2 - the bit, verb by verb.
    uint8_t missed = 0;
    missed += sets_dbdis([] { Cc1::output(); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::output(false); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::input(PinPull::none); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::analog(); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::function(PinFunction::af0); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::release(); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc1::pull(PinPull::none); }) ? 0u : 1u;
    missed += sets_dbdis([] { Port<'B'>::configure_mask(Cc1::mask, PinMode::analog, {}); }) ? 0u : 1u;
    missed += sets_dbdis([] { PinSet<Cc1>::configure(PinMode::analog); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc2::input(PinPull::up); }) ? 0u : 1u;
    missed += sets_dbdis([] { Cc2::analog(); }) ? 0u : 1u;
    missed += sets_dbdis([] { Port<'B'>::configure_mask(Cc2::mask | Other::mask, PinMode::analog, {}); })
                  ? 0u
                  : 1u;
    uint8_t stray = 0;
    stray += sets_dbdis([] { Other::input(PinPull::none); }) ? 1u : 0u;
    stray += sets_dbdis([] { Other::pull(PinPull::none); }) ? 1u : 0u;
    stray += sets_dbdis([] { Other::analog(); }) ? 1u : 0u;
    stray += sets_dbdis([] { Arm::output(true); }) ? 1u : 0u;
    stray += sets_dbdis([] { Port<'B'>::configure_mask(Other::mask, PinMode::analog, {}); }) ? 1u : 0u;
    const bool released = ucpd_dead_battery(false);   // left set, as a release leaves it
    print(serial, "  verbs on PB4/PB6 that left UCPD1_DBDIS clear: ", missed, "; verbs on PB5 or PA9 that set it: ",
          stray, crlf);
    bench.equals("verbs on a CC pad that did not set UCPD1_DBDIS (output, output(level), input, analog, "
                 "function, release, pull, the mask form, PinSet on PB6; input and analog on PB4; the mask "
                 "form naming PB4 and PB5)",
                 missed, uint8_t{0});
    bench.equals("verbs on PB5 or PA9, and the mask form naming PB5 alone, that set UCPD1_DBDIS", stray,
                 uint8_t{0});
    bench.verdict("and the explicit verb sets it", released && dbdis());

    Arm::analog();
}

void banner() {
    print(serial, crlf, "test_stm32g4_port - the STM32G4's GPIO ports: the dead-battery pull-downs", crlf);
    bench.menu();
}

} // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // the M4 implements CYCCNT (stm32g4/dwt.hpp)
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('t', "the Type-C dead-battery pull-downs, released by the pin verbs", tt_dead_battery);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL" : "FAILED", " tick=",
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
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
