# Clock - RCC, the PLL, the core voltage range, the flash latency and the fetch aids (STM32G4)

This document is for a programmer who needs an STM32G4 program to run
at a rate of its choosing, or at several in turn: what the clock task
builds, what it refuses at compile time, what the flash's fetch aids
cost and buy, how a program moves its rate while it runs, and what has
been measured on the bench. The clock task is a TYPE: `Clock<source,
rate, regime, hse_hz, hse_mode>` names the root, the rate SYSCLK runs
at, the core voltage range that rate needs and, for a crystal or an
external clock on the HSE pads, its rate and its kind. Every fact the
hardware needs - the PLL's dividers, the flash's wait states, the range
and the order the registers are written in - is folded from those
arguments when the program compiles, and a rate the chip cannot make is
a compile error, never a fallback.

```cpp
#include "stm32g4/clock.hpp"

// The bench board's clock: the PLL from the 8 MHz crystal to 170 MHz,
// range 1 boost (boards/g474ce/board.hpp says the same).
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 170'000'000,
                             brio::PowerRegime::range1_boost, 8'000'000>;
constexpr SysClock clock;   // the tag drivers take to read the rate

int main() {
    if (!SysClock::init()) { for (;;) {} }   // false: a root that did not start
    // ...
}
```

`init()` runs once at boot: it brings the root up, sets the range, the
latency and the PLL, switches SYSCLK and turns the fetch aids on (the
prefetch, the instruction cache and the data cache; "The fetch aids"
below).
It answers false when an oscillator does not become ready or the PLL
does not lock within its bounded wait, and the chip is then left on the
HSI16 it started from. A static `Clock` has no switch of its own: a
program that changes rate while it runs names several rates in a
`DynamicClock`, and the drivers whose figures depend on the rate follow
each change ("A dynamic clock", below).

## Documents of record

- RM0440 Rev 9 (the STM32G4 reference manual): 3.3.3 and 3.3.4 (the
  flash's read access latency, its table 9, and the prefetch and the
  two caches), 6.1.5 (the core voltage ranges and the sequences between
  them), 6.3.2 (low-power run), 6.3.6 and 6.3.7 (what a Stop does to
  the clocks), 6.4.1 and 6.4.22 (PWR_CR1.VOS, PWR_CR5.R1MODE), 7.2 (the
  clock tree, the 80 MHz rule of 7.2.7, the clock security system of
  7.2.9), 7.4.1 (RCC_CR: CSSON, HSIKERON), 7.4.3 and 7.4.4 (RCC_CFGR,
  RCC_PLLCFGR), 7.4.5 to 7.4.7 (RCC_CIER, RCC_CIFR, RCC_CICR), 7.4.27
  (RCC_BDCR, the LSE).
- DS12288 Rev 6 (the STM32G474 data sheet): table 37 (the regulator's
  range transitions), table 39 (the HSE as an external clock), table 41
  (the HSE crystal and its start-up), table 42 (the LSE), table 43 (the
  HSI16, its current), table 46 (the PLL's windows, its lock time and
  current).
- ES0430 Rev 10 (the STM32G47x/G48x errata): 2.2.5 (a missed reset of
  the backup domain), 2.2.7 (a wrong fetch after WFI), 2.2.8 (PC13
  activity disturbs the LSE), 2.2.9 (no Standby on the HSE in bypass),
  2.12.1 to 2.12.5 (the timers, none on the ruler's path: below).
- The Arm Cortex-M4 r0p1 Technical Reference Manual (Arm 100166), 3.3.1
  and its table 3-1: the instruction timings the fetch bounds are derived
  from (PM0214, ST's programming manual, gives none).
- NDK's crystal catalog, the NX3215SA page (2003D_NX3215SA_e): the
  LSE crystal's tolerance, turnover and temperature coefficient, which
  the suite's crystal bound is derived from.
- ST's STM32G4 HAL V1.2.2 (`stm32g4xx_hal_rcc.c`,
  `stm32g4xx_hal_pwr_ex.c`), read as an oracle of the switch's order
  and cost, not as a source ("A dynamic clock", below).

## What the silicon does

The inventory of what bears on the clock's cost, each item used or
declined:

- **Three roots for SYSCLK** (7.2): the HSI16 (16 MHz, on at reset), the
  HSE (a crystal of 4 to 48 MHz or an external clock up to 48 MHz, 26 in
  range 2), and the PLL's R output from either. All three are offered
  (`ClockSource::hsi`, `hse`, `pll_hsi`, `pll_hse`) on the STM32G474,
  whose data sheet (DS12288) holds the HSE's and the PLL's limits; on the
  other parts, whose data sheets were not read, the HSI16 alone runs, in
  every range RM0440 gives it, and an HSE root or the PLL is refused by
  name. The HSI16 is offered undivided only: the AHB prescaler is not a
  rate this task builds.
- **The PLL** (7.2.4, 7.4.4; DS12288 table 46): input / M in 2.66..16 MHz,
  VCO = input x N with N 8..127 in 96..344 MHz (96..128 in range 2), R in
  {2, 4, 6, 8}, the R output 8..170 MHz. M is 1..16 by the register
  (7.4.4); 7.2.4's prose says 1..8, and the register is the one followed
  (170 MHz from a 48 MHz crystal needs M 12). `pll_config_for()` takes the
  smallest M with an exact ratio, then the smallest R. The P and Q outputs
  are not enabled: no driver of the stratum takes them yet.
- **The core voltage ranges** (6.1.5): range 1 boost (up to 170 MHz),
  range 1 normal (150), range 2 (26). The third argument of `Clock`
  names the range; its default, `regime_for(hz)`, is boost above 150 MHz
  and range 1 normal at or below - never range 2, which the program asks
  for by name.
- **The sequences** (6.1.5, 3.3.3, 7.2.7). A rate's sequence - `init()`'s
  first part, and a dynamic clock's switch - goes back to the HSI16
  first, then up. Two rules divide the AHB by 2 around the switch
  and undivide it at least 1 us later, each on its own condition
  (`ahb_transition()`): 7.2.7's, a switch to or from the PLL with HCLK
  above 80 MHz, in any range; and 6.1.5's, a step into range 1 boost from
  range 1 normal or from range 2, at any rate - its sequence divides by
  2, clears R1MODE, raises the latency, switches, waits 1 us and
  undivides. The step out of boost (6.1.5: R1MODE set, the latency, the
  switch) needs no /2. Out of range 2, R1MODE is set and VOSF waited on
  before anything speeds up. The latency is raised before a faster rate
  and lowered after a slower one, each write read back (3.3.3).
- **The flash latency** (3.3.3, table 9): 0 to 4 wait states, the bands
  34/68/102/136/170 MHz in boost, 30/60/90/120/150 in range 1 normal,
  12/24/26 in range 2. `flash_wait_states_for()` holds the table; a rate
  above the range's last band does not compile. One floor is added: a
  rate never runs fewer wait states than the HSI16 needs in its range (1
  in range 2, 0 in range 1), because a Stop's wake (6.3.6: "the HSI16
  oscillator is selected as system clock") and the clock security system
  (7.2.9) move the core to the HSI16 with FLASH_ACR as the rate left it.
  Only a rate of 12 MHz or less in range 2 sits under that floor - the
  bare crystal of 12 MHz or less, or the PLL at 12 MHz - and it pays one
  wait state it would not need (`Clock::table_wait_states` is the
  table's figure, `wait_states` the one written).
- **The fetch aids** (3.3, 3.3.4): a prefetch buffer, an instruction
  cache of 32 lines and a data cache of 8 lines, each line 256 bits -
  four 64-bit flash words in the dual-bank layout the bench chip has
  (FLASH_OPTR.DBANK = 1), two 128-bit ones in the single-bank layout.
  ICEN and DCEN are on at reset, PRFTEN off. `init()` turns all
  three on (`FlashFetch{}`); `FlashAccel::fetch(FlashFetch)` sets each,
  and resets a cache it turns off (ICRST/DCRST are written only with the
  cache disabled, 3.3.4).
- **SysTick's clock** (7.2): HCLK or HCLK / 8, nothing independent of
  the core's own clock, so the bench's ruler is not SysTick: TIM16's
  input capture takes the LSE (TISEL = 5, RM0440 table 305) while
  counting HCLK (`LseRuler`), and TIM15 counts the LSE's edges in
  external clock mode 1 (TISEL = 1, the same table; SMCR's SMS 0111 on
  TI1FP1, 31.7.3), a stopwatch no change of HCLK moves (`LseCounter`).
  ES0430's timer items (2.12.1 one-pulse triggers, 2.12.2 and 2.12.3
  compare events, 2.12.4 output-compare clear, 2.12.5 bidirectional
  break) concern none of what the two use, channel 1's input.
- **The trims and the prescalers**: the HSI16's trim (RCC_ICSCR), the
  AHB prescaler as a rate and the APB prescalers are not offered (below,
  "Not covered yet"); the LSE in bypass is not either.
- **The clock security system** (7.2.9, 7.4.1): CSSON is set by software
  and cleared only by a reset; the detector runs while the HSE is ready
  and stops with it ("the clock detector is enabled after the HSE
  oscillator startup delay, and disabled when this oscillator is
  stopped"), so a switch that turns the HSE off raises no false failure
  and one that starts it again arms it again. On a failure the silicon
  turns the HSE off, moves SYSCLK to the HSI16 if the HSE drove it
  directly or through the PLL, stops that PLL, and raises the NMI until
  CSSC is written in RCC_CICR. USED: `Rcc::css_arm()`, and each clock's
  `failure_isr()` for the NMI's handler ("A dynamic clock", below).
- **The HSI16 for the peripherals** (7.4.1): HSIKERON forces the HSI16
  on, even in Stop, for the USARTs and the I2Cs that take it as their
  kernel clock, with "no effect on HSION". DECLINED: no switch turns the
  HSI16 off (every switch passes through it), so a peripheral on it never
  loses it while the core runs; HSIKERON would add the HSI16's current to
  every Stop, which a program pays only when it asks; and the USART's
  `init()` reads HSIRDY, which "is set only when HSI16 is enabled by
  software by setting HSION", so HSIKERON alone would not satisfy it. The
  cost of the HSI16 kept running at a rate that does not use it is
  DS12288 table 43's IDD(HSI16), 155 uA typical, 190 maximum.
- **Where a switch parks**: the HSI16, never the HSE. Every switch must
  stop the PLL, and the PLL may not stop while it is SYSCLK (7.4.1), so a
  switch parks somewhere; the HSI16 is always running, its switch costs
  what the HSE's would, it is the root a Stop's wake and the crystal's
  failure land on, and it exists on a board with no crystal. Parking on
  the HSE would save nothing and need the crystal running.
- **Range 2 for a low rate** (6.1.5, table 9): USED, by name - a rate
  of 26 MHz or less may name `PowerRegime::range2`, and the default
  range never does. Its price: in range 2 the flash's "write and erase
  operations are not possible" (6.1.5), a fact for the flash driver
  this stratum does not have yet; the way out of it waits for VOSF, 20 to 40 us (DS12288 table
  37).
- **Boost** (6.1.5): entering costs the AHB at /2 held 1 us; leaving
  costs nothing beyond the switch. A rate above 150 MHz needs it, and a
  rate at or below it names it only on purpose (the default range is
  range 1 normal there).
- **The PLL's ready interrupt** (PLLRDYIE, 7.4.5): DECLINED. The lock is
  15 to 40 us (DS12288 table 46), under one tick, and a round runs to
  its end in one dispatch; an interrupt would buy at most 40 us of idle
  core per switch. The HSE's 2 ms start is the wait worth one ("Not
  covered yet").
- **ES0430 on the clock, the regulator and the flash latency**: no entry
  of Rev 10 touches the HSE's security system, the PLL, the range
  transitions or the latency. Its system entries bear on the clock
  elsewhere: 2.2.4 (the LSI under the RTC or the LSE's security system:
  neither used), 2.2.5 (the backup domain, "Not covered yet"), 2.2.7 (a
  wrong fetch after a wake under debug: the sleep site's ISB,
  [platform.md](platform.md)), 2.2.8 (PC13 and the LSE), 2.2.9 (no
  Standby on the HSE in bypass: no Standby here).
- **The LSE** (7.4.27, DS12288 table 42): its drive is written while it
  is off; `Rcc::lse_enable()` sets the backup domain's access (DBP) and
  starts it without waiting (tSU is 2 s typical). ES0430 2.2.8: on the
  LQFP and UFQFPN packages, activity on PC13 disturbs it.

## Types and verbs

| name | what it is |
|---|---|
| `Clock<src, hz, regime, hse_hz, hse_mode>` | the clock task: `init()`, `hz`, `regime`, `pll`, `wait_states` (the table's `table_wait_states` and the HSI16's floor), `sysclk_source`, `pclk1_hz`, `pclk2_hz`, `hse_clock_hz`, `hse_pins`, `failure_isr<P, OnFault>()` |
| `DynamicClock<Rates<R0, ...>, Users...>` | the rates a program moves between, R0 the boot rate: `init()`, `init(hz)`, `init<hz>()`, `hz()`, `rate_count`, `rate_hz(i)`, `rate_index()`, `index_of<R>()`, `index_of(hz)`, `rate_source(i)`, `rate_regime(i)`, `rate_wait_states(i)`, `rate_from_crystal(i)`, `regime()`, `state()`, `restore()`, `rate_changes()`, `rate_settled()`, `stop_armed()`, `failure_isr()`, `follow_failure()`, `fallback_index()`; the switch is the power manager's (`util/power.hpp`) |
| `clock_every_rate<C>(f)`, `clock_fastest_hz<C>()` | constexpr: whether a check holds at every rate of a clock, static or dynamic, and the fastest of them - the one line a driver asks either kind |
| `PowerRegime` | `range1_boost`, `range1`, `range2` |
| `ClockSource`, `HseMode` | the root; `crystal` or `bypass` |
| `pll_config_for(root, out, regime)` | the PLL search, constexpr; `m == 0` when no exact ratio exists |
| `flash_wait_states_for(hz, regime)` | table 9; 0xFF above the range |
| `Pwr` | `range()`, `boost()`, `regime()`, `backup_access()` |
| `FlashWaitStates` | `set()` with its read-back, `get()` |
| `FlashAccel`, `FlashFetch` | the prefetch and the two caches, set and read |
| `Rcc` | the oscillators, the PLL, the switch, the bus gates and resets, the kernel-clock selections, the LSE, the clock security system (`css_arm()`, `css_failed()`, `clear_css()`) |
| `ahb_transition(hz, to, from)` | constexpr: whether a rate's sequence divides the AHB around the switch, 7.2.7's rule or 6.1.5's |
| `LseRuler::cycles_over<periods>()` | HCLK cycles over a number of LSE periods, by TIM16's capture: a multiple of 8 up to 2^19 (16 s; the 32-bit sum at 170 MHz), each refused at compile time |
| `LseCounter` | `start()`, `now()`, `stop()`: the LSE's periods counted by TIM15, free over 16 bits (a wrap every 2 s), for a span that crosses a change of HCLK; it borrows TIM15 and gives its gate back |

What is refused at compile time, each with a negative under
`test/family_stm32g4/neg/`: a rate above the range's ceiling (170 in
boost, 150 in range 1 normal, 26 in range 2), a rate the PLL cannot make
exactly (in range 2 among them, where the VCO stops at 128 MHz), an HSE
root with no rate, an HSE crystal outside 4..48 MHz, an external HSE
clock above 48 MHz, an HSE above 26 MHz in range 2, the hse root at a
rate other than the HSE's, the HSI16 at any rate but 16 MHz, an HSE root
or the PLL on a part whose data sheet is not DS12288, any clock but the
reset state on a part whose manual is not RM0440 (the G411, G414 and
GBK1CB headers), an LSE ruler count that is not a multiple of 8 or is
past 2^19, a fixed clock's `failure_isr()` on a rate without the HSE,
and a fixed clock's sequence called from outside (`neg/clock_apply_not_public.cpp`).
A dynamic clock's own refusals are listed in "A dynamic clock", below.

## How to use it

Name the rate in the board file and let the default range follow it; a
board that must save power at a low rate names range 2. A program that
measures something per fetch setting writes `FlashAccel::fetch()` and
puts `FlashFetch{}` back after. A program whose image runs code from RAM
is not one this stratum builds yet. A program that moves its rate while
it runs names its rates in a `DynamicClock` (next section); a second
`Clock` type cannot be switched to by hand.

## A dynamic clock

A program whose core changes rate while it runs - fast while there is
work, slow while it waits - names a pack of static `Clock` types, its
*rates*, in a `DynamicClock`, and lists its *users*: the drivers whose
figures are computed from the core's rate (the SysTick reload, a USART's
divisor). The first rate is the boot rate; each rate carries its
*regime*, the core voltage range and the flash's wait states its own
frequency needs. A change of rate is a *clock round* of the power
manager, the active object of `util/power.hpp` that also runs the sleep
rounds ([../design/power.md](../design/power.md)): a program posts it a
`RateRequested`; the manager asks every user whether it can follow
(`prepare()`, answered `ready`, `busy` while a byte is on its way, or
`cannot` where the new rate is out of the driver's reach), and when all
are ready runs the *switch* - the register sequence below - then gives
each user the new rate (`commit()`) and answers the requester with a
`RateOutcome`. The round is the one way the rate moves while the program
runs, and a driver whose figures follow the rate does not compile when
the list leaves it out.

A complete program, compiled as
`test/family_stm32g4/clock_dynamic_program.cpp` on the STM32G474's
header: three rates - 170 MHz in range 1 boost and 26 MHz in range 2,
both from the 8 MHz crystal through the PLL, and the HSI16; an active
object that asks every 10 seconds for the other end of the ladder; and
the crystal's failure taken by the NMI.

```cpp
#include <stdint.h>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/panic.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/platform.hpp"
#include "stm32g4/ticker.hpp"
#include "stm32g4/usart.hpp"
#include "util/power.hpp"

// The console: USART2 on PA2/PA3.
constexpr brio::UartPins console_pins{.tx = {'A', 2, brio::PinFunction::af7},
                                      .rx = {'A', 3, brio::PinFunction::af7}};
using Serial = brio::Uart<2, console_pins>;

// The pack: 170 MHz in range 1 boost and 26 MHz in range 2, both from the
// 8 MHz crystal through the PLL, and the HSI16 - the rate the clock
// security system falls to.
using Top = brio::Clock<brio::ClockSource::pll_hse, 170'000'000, brio::PowerRegime::range1_boost, 8'000'000>;
using Low = brio::Clock<brio::ClockSource::pll_hse, 26'000'000, brio::PowerRegime::range2, 8'000'000>;
using Hsi = brio::Clock<brio::ClockSource::hsi, 16'000'000>;

// The users: every driver whose figures follow the core's rate.
using SysClock = brio::DynamicClock<brio::Rates<Top, Low, Hsi>, brio::Ticker, Serial>;
constexpr SysClock clock;

// The platform declares the clock; the power manager runs its rounds.
using P = brio::Managed<brio::Stm32g4Platform<>, SysClock>;
using Pm = brio::RateManager<P>;

struct Turn {};

// Every 10 s, a round to the other end of the ladder: 170 MHz or 26. With
// the crystal dead (after its failure) each turn's round waits for it for
// the bound of its start - 20 to 31 ms, the dispatch and the tick held
// that long - answers failed, and leaves the clock on the HSI16.
struct Pacer : brio::Fsm<Pacer, Turn, brio::RateOutcome> {
    static inline brio::EventQueue<Event, 2, P> queue;
    static inline brio::TimeEvent<P, Pacer, Turn> every{Turn{}};
    static inline bool at_low = false;

    static void init() { start(&running); }

    static Status running(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                every.arm_every(brio::ticks_from_secs<P>(10));
                return handled();
            },
            [](Turn) {
                const uint32_t hz = at_low ? Top::hz : Low::hz;
                (void)brio::post<Pm>(brio::RateRequested{hz, brio::reply_to<Pacer, brio::RateOutcome>()});
                return handled();
            },
            [](brio::RateOutcome o) {
                // done: at the rate asked. busy, refused, deadline: nothing
                // moved, asked again at the next turn. failed: the clock is
                // at the rate SysClock::hz() names, every user with it.
                if (o.result == brio::RateResult::done) {
                    at_low = !at_low;
                }
                return handled();
            },
            [](auto) { return unhandled(); });
    }
};

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }
// The NMI: the crystal's failure, or what else raises it - an SRAM parity
// error (RM0440 2.4.1), a flash ECC double error (3.3.2). failure_isr()
// answers false for those: nothing clears them here, so the handler stops
// the program rather than return into the same NMI for ever.
extern "C" void NMI_Handler() {
    if (!Pm::failure_isr()) {
        brio::panic<P>(brio::PanicCode::kernel_fault);
    }
}

int main() {
    if (!SysClock::init()) {   // Top: the crystal, the PLL, range 1 boost, the fetch aids
        for (;;) {}
    }
    brio::Rcc::css_arm();   // a dead crystal raises the NMI and SYSCLK falls to the HSI16
    if (!brio::Ticker::init(clock) || !Serial::init(clock, 115200)) {
        for (;;) {}
    }
    brio::enable_interrupts();
    brio::Tenuto<P, Pacer, Pm>::run();   // never returns
}
```

`init()` is the boot rate's own `init()`: the whole tree from any state,
then the fetch aids, telling nobody (nothing is set up yet).
`init(hz)` and `init<hz>()` start at another rate of the pack, the
second refused at compile time when no rate has that figure. After
`run()` begins, `SysClock::hz()` is the rate in force, and the drivers
read it.

**The users.**

| driver | under a dynamic clock |
|---|---|
| `Ticker` | follows: SysTick stopped while the switch runs, restarted with the new rate's reload; the tick in progress and the switch's own time lost to kernel time, late, never early ([platform.md](platform.md)) |
| `Uart`, `Rs485`, `LpUart` | follow on PCLK or SYSCLK: the divisor computed again for the new rate and written at the commit on an idle line; on the HSI16 or the LSE nothing moves, since no switch turns either off ([usart.md](usart.md)) |
| `SyncHost`, `IrdaLink`, `Smartcard` | refuse at compile time: no `commit()` |
| `AutoBaud` | follows nothing: its caller passes the kernel clock's rate |
| `delay_us(clock, us)` | not a user: reads the rate in force through a table of the pack's rates built at compile time, no division at wait time |
| `LseRuler` | not a user: counts the HCLK in force, and a switch never falls inside a count |

**The switch is the rate's own sequence**, the one its `init()` runs
before the fetch aids ("The sequences", above); a static `Clock` keeps
it private, and the `DynamicClock` alone reaches it. In order, each
step's reason in the chapter:

1. the HSI16 on and SW written to it, every time - a switch an earlier
   sequence left pending (SW at the PLL, SWS at the HSI16, after a wait
   that ran out) would otherwise take effect by itself the moment the PLL
   next locks (7.2.7: "the switch occurs when the clock source becomes
   ready"); where SWS read another source, through AHB /2 held at least
   1 us whatever the rate left (7.2.7's rule, for a rate above 80 MHz, and
   the sequence does not know the rate) and SWS read back; the PLL off and
   its ready flag low, or left standing where the PLL has lost its crystal
   (below) - PLLON "cannot be reset if the PLL clock is used as
   the system clock" (7.4.1), and M, N and R change only with the PLL off
   (7.2.4);
2. the HSE turned off where the new rate does not use it, BEFORE the
   range moves: range 2 takes an HSE of 26 MHz at most (DS12288 table 39),
   and a pack may run a faster crystal in range 1
   (`test/family_stm32g4/clock_dynamic.cpp`'s 48 MHz pack; a range-2 rate
   on such a crystal is refused, `clock_hse_range2_past_26_mhz.cpp`);
3. the core voltage range of the new rate (6.1.5): into range 2 with the
   latency first raised to the HSI16's own there, no wait for VOSF (the
   regulator only falls, and 16 MHz serves both ranges); out of range 2
   into range 1 normal with VOSF awaited, DS12288 table 37's 20 us
   typical, 40 at most;
4. the HSE started and awaited where the rate uses it; the HSI16 is
   never turned off;
5. the PLL configured and locked where the rate runs it (DS12288 table
   46: 15 us typical, 40 at most);
6. AHB /2 on either rule (7.2.7 above 80 MHz, 6.1.5 into boost), R1MODE,
   the latency raised, HSERDY read again where the rate runs the crystal
   (below, "After a crystal's failure"), SYSCLK switched and SWS read
   back, the 1 us hold and the AHB undivided;
7. the latency lowered to the rate's own (3.3.3).

Nothing is masked. Every wait is bounded, each bound a count of polls
derived from the data sheet's time for the flag and the HCLK the poll
runs at (`ready_polls()` in `stm32g4/pwr.hpp`), so that it lasts at
least that time; the fewest cycles a poll takes are read in the release
listing (13 for `Rcc::wait()` and `Rcc::sysclk_wait()`, 7 for VOSF's
loop), the most are the same instructions with every branch's refill
and the bus's wait states (20, 22 and 10):

| wait | the time | runs at | polls | at most |
|---|---|---|---|---|
| HSERDY, the crystal's start | 20 ms: tSU(HSE), 2 ms typical and no maximum (DS12288 table 41), ten times over | 16 MHz | 24,616 | 30.8 ms |
| PLLRDY, the lock and the stop | 80 us: tLOCK, 40 us at most (table 46), doubled | 16 MHz | 99 | 124 us |
| PLLRDY low before a PLL on the HSI16 is configured, in a pack with a crystal | 13 ms: the stop of a PLL whose crystal died, 6.3 ms the longest measured (below), doubled | 16 MHz | 16,001 | 20.0 ms |
| VOSF | 80 us: tVOST, 40 us at most (table 37), doubled | 16 MHz | 183 | 114 us |
| SWS at the rate, after the switch | 10 us (RM0440 does not time it) | 8 MHz (AHB /2) | 13 | 36 us |
| HSIRDY, SWS at the HSI16, in the return | 1.2 us at most (table 43), and 10 us | the rate left, counted at 170 MHz | 131 | 327 and 720 us leaving the 8 MHz rate (4 MHz under /2) |
| a register read back | 16 polls | - | 16 | 40 cycles |

Every wait of a rate's sequence after its return to the HSI16 runs at
16 MHz, or at 8 under the AHB's /2, where it lasts longer than counted;
the return's own two waits run at the rate left and are counted at
170 MHz, so they last their time at any rate. Letter g of
`test_stm32g4_clock` runs three of them out against a flag that never
comes and times them: the crystal's 21.5 ms, the PLL's 89 us, the
switch's 14 us, each inside its bound, 14 cycles a poll for the first
two and 17 for the switch's.

**The longest a round holds the core**, its dispatch and the tick with
it, is a round whose crystal does not start: its sequence waits out the
crystal's bound (30.8 ms at most), fails, and enters the rate it left;
where that rate runs the crystal too, its sequence waits it out again,
and where that fails the clock parks on the HSI16. The 20 ms of a PLL that
lost its crystal are waited out only ahead of a rate whose PLL runs from
the HSI16, which waits for no crystal. Every other wait of
those three sequences runs out in under 1.5 ms each, at the slowest rate
a sequence can leave (8 MHz). So: at most 35 ms for a round from a rate
without the crystal (the HSI16's, after a failure; 21.5 ms measured by
letter g), at most 66 ms when the rate left runs it - a crystal that
died with the security system not armed. A wait that runs out makes the round `failed`: the clock enters the rate it left
by the same sequence and tells only the tick; when that fails as well, it
parks on the HSI16 (step 1 alone) and tells every user. ST's HAL
(`HAL_RCC_ClockConfig()`, `HAL_PWREx_ControlVoltageScaling()`) takes the
same order - the latency first when it rises and last when it falls,
each write read back; AHB /2 around a switch to or from a PLL above
80 MHz; VOSF awaited out of range 2 and not into it - and never stops a
PLL that is the system clock. Where it differs: the HAL undivides the
AHB at its next store, with no wait of its own, where 7.2.7 asks for 1
us and the sequence holds it.

**What the switch holds still decides the pack.** A pack is checked when
the program is compiled, each rule a compile error naming its remedy:
at least one rate and at most sixteen, each a static `Clock`, no
`F_CPU`; one HSE across the pack - one rate and one mode of its pins
(`clock_dynamic_two_crystals.cpp`, `clock_dynamic_hse_mode_differs.cpp`);
every user serving every rate (`clock_dynamic_user_does_not_serve.cpp`);
the HSI16's rate in every pack, where a crystal's failure and a switch
that can go neither forward nor back land, so that the clock always
knows the rate it is at (`clock_dynamic_without_hsi_rate.cpp`); a pack
whose failure body is bound holds an HSE rate
(`clock_failure_without_hse.cpp`).
A rate named by its frequency (`init<hz>()`, `RateRequested{hz}`) must
be a rate of the pack (`clock_dynamic_rate_not_in_pack.cpp`). Where two
rates share a figure and one of them runs the crystal, the figure names
that one; where neither does, a round asked by frequency is refused
(`clock_round_hz_on_twin_rates.cpp`), and `RateIndexRequested` with
`index_of<Rate>()` names either exactly. The STM32H5's further rules have no meaning here:
the HSI16 has no divider, and the one PLL feeds SYSCLK alone, so no
peripheral loses a kernel clock when it stops and its source field is
only ever written with it off. The PLL's P and Q outputs are not
offered; when a driver takes one, its rule is the one the switch already
imposes - the PLL stops in every switch - so a P or Q under a dynamic
clock is refused, or it runs a PLL of its own design.

**After a Stop**, `restore()`: a Stop 0 or 1 turns the PLL and the HSE
off and wakes on the HSI16 (6.3.6, 6.3.7), the range and the AHB
prescaler kept. When SWS reads the rate's source nothing is written;
otherwise the rate in force is put back by its own sequence, no user
told, because the users hold the figures of exactly that rate. This
stratum has no Stop site yet: `restore()` is the call that site's wake
will make.

**After a crystal's failure**, under the armed security system
(`Rcc::css_arm()`) with the NMI's handler calling the manager's
`failure_isr()`, as in the program above: the silicon turns the HSE off
and raises the NMI; where the HSE drives SYSCLK, directly or through the
PLL, it also moves SYSCLK to the HSI16 and turns that PLL off (7.2.9,
which makes both conditional). The body clears CSSC, records the rate
the silicon left (SWS, the PLL, HPRE), counts that write of the record
(`rate_changes()`), and restarts the tick at that rate. A `delay_us()`
the failure cut sees the count move and starts again in full at the
HSI16's rate, so it ends late, never early ([the Cortex-M stratum
page](../cortexm/README.md), "A wait when the rate moves under it").
A `delay_us()` asked while a switch is in progress (a handler inside the
power manager's round) is refused, false at once: from the switch's
first store to its return the clock's record names the new rate before
SYSCLK runs it (`rate_settled()` false). The STM32G4 has no sleep site,
so no Stop's wake window arises here: the clock keeps the simpler Stop
mark - set by `stop_armed()`, cleared by the next `restore()`, no read of
SWS - and nothing calls `stop_armed()` ("Not covered yet"). The
core runs on at the HSI16 with the flash latency it had, never
under the HSI16's floor. `failure_isr()` answers false when CSSF is
down: the NMI came from elsewhere (an SRAM parity error, RM0440 2.4.1;
a flash ECC double error, 3.3.2), which the program above stops on
rather than return into the same NMI for ever. The manager
runs `follow_failure()` in its next dispatch: the pack's HSI16 rate
entered without waiting for the dead crystal, every user told; it
answers `failed` when a bounded wait of that entry ran out (the clock
then parks on the HSI16) or a user cannot follow, `done` otherwise. A
later round to a crystal's rate tries the crystal again, for its bound:
20 to 31 ms of the dispatch and the tick, then `failed`.

A failure inside a sequence that is bringing a rate up - `init()`,
`init(hz)`, a round's switch, `restore()` - is the one 7.2.9 does not
settle. SYSCLK is still on the HSI16, so the silicon turns the HSE off and
switches nothing, and the sequence goes on after the NMI returns. Ahead of
the store of HSEON, that store starts the crystal again and the sequence
would enter the rate the record has given up. While the PLL locks, the PLL
keeps running without a reference; the sequence reads HSERDY again right
before it writes SW, so a crystal stopped during the lock or the latency's
writes fails it. What that read leaves open is the window from it to the
store of SW, ten instructions in the release listing (about 2.5 us at the
8 MHz the AHB's /2 leaves), and HSERDY's own lag, 6 HSE cycles after the
HSE stops (7.4.1): 0.75 us at 8 MHz. A failure inside it lets the sequence
name a PLL with no reference. None of the sequence's waits asks whether the
failure has landed, because each has a bound of its own in microseconds ("THE
BOUNDS OF THE WAITS", `brio/stm32g4/clock.hpp`): a PLL that will not lock holds
the call for 80 to 124 us, and a crystal that dies with its ready wait still to
come for 20 to 31 ms.

A PLL THAT LOST ITS CRYSTAL STOPS LATE. Clear PLLON within a tenth of a
millisecond of the crystal's end, as the silicon does when the PLL was
SYSCLK, and PLLRDY stands on: 0.2 to 6.3 ms on the STM32G474, in 1,500
stagings over four ratios, where over a running root it falls in 3.6 us.
Cleared a millisecond or more after the crystal, the flag falls at once
(499 of 500). RM0440 does not say so; it asks for the flag low before
PLLCFGR is written (7.2.4), and while the flag stands a write to PLLCFGR
changes nothing (read back, unchanged). So in a pack with a crystal the
return to the HSI16 clears PLLON and goes on over a standing flag: the
HSI16's rate, the one `follow_failure()` enters, needs no PLL. A PLL rate
waits for the flag where it needs it, right before it configures the PLL
(`Rcc::pll_wait_stopped()`): after HSERDY where the PLL runs from the
crystal, since the flag falls within 11 us of a crystal ready again, and
for the 13 ms of the table where it runs from the HSI16.

Each of the four entries asks, last of all, whether the failure's body
ran inside it, and ends with the same act if it did: SYSCLK on the HSI16
undivided with the PLL stopped, the HSE stopped, the rate on record read
again from the registers, the kernel tick told. The range, the boost bit
and the flash latency stay as the sequence had them, all enough for the
HSI16, until `follow_failure()` enters the HSI16's rate whole. What the
program reads:

| entry | answer | after it |
|---|---|---|
| `init()`, `init(hz)` | false | the HSI16, `hz()` the rate the core runs at, `state()` `failed`, `follow_failure()` owed |
| the clock round's switch | `failed` | the same |
| `restore()` | true | the same: the program goes on at the HSI16 until `follow_failure()` |

`init()` called over a failure nobody has followed ends there too;
`init(hz)` answers false with nothing done in that state, as it does once
the kernel runs. `restore()` called over one enters no root, and writes the
record again where a Stop has changed what the core runs on since; it
answers false only for a wait that ran out with no failure raised, a
crystal that never reports ready. A failure after a start's last test, a
few instructions before its return, leaves the answer true, and `state()`
names it as it names any later one. A clock round takes the crystal's rate
back after `follow_failure()`; a second `init()` does not. A pack with no
rate on the HSE compiles none of this, and a fixed `Clock`, whose
`failure_isr<P>()` is a clock fault, has no record to repair.

**What a switch costs.** The round: the users' `prepare()` folds, the
switch, the users' `commit()`s. The prepare fold of the program's
`Ticker` and console is about 55 instructions and one division (2 to 12
cycles) in the release listing of `test_stm32g4_clock`: the ticker's
folds to nothing, and the console's computes its divisor (`usart_brr()`,
25 instructions) and reads whether a byte is on its way. Its commit
computes the divisor again.

Derived from the listing, a switch is its instructions and the
silicon's own times. The instructions, from the last user's `prepare()`
to the last user's `commit()`, function by function: about 570 for a
switch to the HSI16's rate (the round's own code, the return to the
HSI16, the range, the latency, the users' commits), 630 to the bare
crystal's, 730 to a PLL rate (the crystal's and the PLL's verbs and the
AHB's /2 on top). They cost one cycle each at best and about 2.2 at
worst: every 8-byte fetch the I-cache misses pays the flash's wait
states, and the wait states in force through the sequence are the rate
left's, up to 4, lowered only at its end (5 cycles a 64-bit read, about
1.7 an instruction), and each register access of the RCC, the PWR and
the flash adds its bus's cycles. The silicon's times, DS12288's typical
to maximum and as letter g measures them on the bench board at 16 MHz:
the PLL's lock, 15 to 40 us (22 to 23 measured), in every switch to a PLL
rate; VOSF, 20 to 40 us (25 measured), in a switch out of range 2; the
1 us hold under each AHB /2; the PLL's stop, which RM0440 does not time
(3.6 measured); and the crystal's start in a switch to a crystal's rate
from one that does not run it - 2 ms typical, no maximum, 528 to 565 us
measured from cold.

NOTHING OF A SWITCH IS MASKED: the sequence holds no `cpsid` and no
PRIMASK write in the release listing, and letter f samples PRIMASK at
both ends of each switch, clear every time. The round's only masked
sections are the manager's claims around it, eleven instructions at most
(`PowerManager::look()`, `settle()`).

Letter f measures each switch between two of six rates (170 MHz range 1
boost, 150 range 1, 64 boost, 26 range 2, the bare 8 MHz crystal in
range 2, the HSI16) as core cycles between two stamps; every wait of a
sequence runs at 16 MHz (8 under the AHB's /2), so the cycles are read
at 16 MHz, within about 20 us of the time. The derived column is the
instructions at one to 2.2 cycles each plus the data sheet's typical to
maximum times; "start" is the crystal's, apart:

| from -> to (MHz) | measured, cycles | at 16 MHz, us | derived, us | its terms (twenty runs) |
|---|---|---|---|---|
| 170 -> 150 | 1994..2008 | 125..126 | 63..142 | 730 instructions, lock, 2 us held |
| 170 -> 64 | 1490 | 93 | 63..142 | 730 instructions, lock, 2 us held |
| 170 -> 26 | 1631 | 102 | 62..141 | 730 instructions, lock, 1 us held |
| 170 -> 8 | 1338 | 84 | 40..88 | 630 instructions, 1 us held |
| 170 -> 16 | 995 | 62 | 37..79 | 570 instructions, 1 us held |
| 150 -> 170 | 2051..2079 | 128..130 | 63..142 | 730 instructions, lock, 2 us held |
| 150 -> 64 | 1753 | 110 | 63..142 | 730 instructions, lock, 2 us held |
| 150 -> 26 | 1631 | 102 | 62..141 | 730 instructions, lock, 1 us held |
| 150 -> 8 | 1338 | 84 | 40..88 | 630 instructions, 1 us held |
| 150 -> 16 | 995 | 62 | 37..79 | 570 instructions, 1 us held |
| 64 -> 170 | 1855..1883 | 116..118 | 63..142 | 730 instructions, lock, 2 us held |
| 64 -> 150 | 1806 | 113 | 63..142 | 730 instructions, lock, 2 us held |
| 64 -> 26 | 1361..1375 | 85..86 | 62..141 | 730 instructions, lock, 1 us held |
| 64 -> 8 | 1048 | 66 | 40..88 | 630 instructions, 1 us held |
| 64 -> 16 | 794 | 50 | 37..79 | 570 instructions, 1 us held |
| 26 -> 170 | 2367..2395 | 148..150 | 83..182 | 730 instructions, lock, VOSF, 2 us held |
| 26 -> 150 | 2307..2321 | 144..145 | 83..182 | 730 instructions, lock, VOSF, 2 us held |
| 26 -> 64 | 1989..2003 | 124..125 | 83..182 | 730 instructions, lock, VOSF, 2 us held |
| 26 -> 8 | 995 | 62 | 40..88 | 630 instructions, 1 us held |
| 26 -> 16 | 1298 | 81 | 57..119 | 570 instructions, VOSF, 1 us held |
| 8 -> 170 | 2296..2324 | 144..145 | 83..182 | 730 instructions, lock, VOSF, 2 us held |
| 8 -> 150 | 2235..2249 | 140..141 | 83..182 | 730 instructions, lock, VOSF, 2 us held |
| 8 -> 64 | 1894 | 118 | 83..182 | 730 instructions, lock, VOSF, 2 us held |
| 8 -> 26 | 1236..1250 | 77..78 | 62..141 | 730 instructions, lock, 1 us held |
| 8 -> 16 | 1244 | 78 | 57..119 | 570 instructions, VOSF, 1 us held |
| 16 -> 170 | 2714..2742 | 170..171 | 62..141 + start | 730 instructions, lock, 1 us held, the crystal's start |
| 16 -> 150 | 2651..2665 | 166..167 | 62..141 + start | 730 instructions, lock, 1 us held, the crystal's start |
| 16 -> 64 | 2320..2334 | 145..146 | 62..141 + start | 730 instructions, lock, 1 us held, the crystal's start |
| 16 -> 26 | 2223..2251 | 139..141 | 61..140 + start | 730 instructions, lock, the crystal's start |
| 16 -> 8 | 1916..1930 | 120..121 | 39..87 + start | 630 instructions, the crystal's start |

Every switch's measured time falls inside its derived bracket, and the
spread inside it follows the wait states the rate left keeps through the
sequence: a switch to the HSI16 measures 995 cycles from 170 or 150 MHz
(4 wait states) and 794 from 64 MHz (1). Run to run a switch moves by
at most 28 cycles, two polls of a ready flag. The one term far from the
data sheet is the crystal's start: a switch from the HSI16 to a
crystal's rate spends about 60 us on it (16 -> 170 MHz measures 2714 to
2742 cycles against 8 -> 170's 2296 to 2324, which finds the crystal
running but pays VOSF, about 400 cycles, and its return from the
crystal, about 100), where letter g measures 528 to 565 us from cold and
DS12288 gives 2 ms typical. In letter f the crystal was stopped by the
previous switch a few milliseconds before, and a crystal that has not
yet stopped ringing restarts at once; a program that stays at the HSI16
for longer pays the cold start. That is the most likely reading and not
measured apart: a letter timing the start against the time the crystal
was off would.

## Bench findings

Measured by `test_stm32g4_platform` - the platform's bench suite, a
menu of single-letter tests over the console, each a LETTER - with its
letters e, f and i, and by `test_stm32g4_clock`, the dynamic clock's, on
the STM32G474CEU6 of the WeAct board (revision X, FLASH_OPTR
0xFFEFF8AA), twenty runs of `z` (every letter) of each suite, every one
green. The bounds hold for the bench's conditions: the die and the
crystals between 15 and 35 degrees C, VDD 3.3 V.

- **The rates against the LSE** (letter f of the platform's suite, a
  round of a dynamic clock per rung, and letter a of the clock's, the
  ladder down and up; 8192 LSE periods, 250 ms): the PLL from the
  crystal at 170, 150, 96, 72, 64 and 26 MHz and the crystal undivided in
  range 1 and range 2 read +13 to +33 ppm, against a derived bound of 61
  ppm either way. Its terms: the 8 MHz crystal's 10 ppm (the board's
  schematic); the LSE crystal's, from NDK's NX3215SA page - +-20 ppm at
  25 degrees and, with its turnover at 25 +- 5 degrees and at most -0.04
  ppm per degree squared, 9 ppm more below over 15..35 degrees; 1 ppm for
  the capture's two ends; and 21 ppm ASSUMED, three unknowns the
  documents do not let us compute: the LSE's pulling by the load the
  board gives it (12 ppm), the HSE's (6), and the HSE's stability over
  temperature, which the schematic does not give (3) - each with what
  would close it under "Not covered yet". The pulling's direction is
  computable and agrees with the sign of the reading: the LSE's
  capacitors (C3 = C4 = 12 pF, 6 pF in series plus the pads' stray
  capacitance) over-load a 6 pF part, slowing it, and the HSE's (C5 = C6
  = 10 pF, 5 pF plus stray) load its 10 pF crystal lightly, speeding it -
  both make a crystal rung read fast. The reading lies within the two
  tolerances' 30 ppm but for 3, so it does not single the pullings out;
  telling the two crystals' errors apart needs a third reference. The
  HSI16 and the PLL from it at 160 MHz read -43 to +924 ppm, against
  -11332 .. +7641 ppm: DS12288 table 43's 15.88..16.08 MHz at
  30 degrees and 3.0 V, its supply drift, figure 23's envelope widened to
  15 degrees, and the LSE's own error the other way - a PLL ratio off by
  one step of N reads outside it. The 96 MHz rung is a switch to the PLL
  above 80 MHz (7.2.7's rule) and the 26 MHz one the PLL in range 2 on a
  104 MHz VCO.
- **Into boost below 80 MHz and out of it** (letter f): 64 MHz from the
  crystal in range 1 boost, entered from the HSI16 in range 1 normal and
  left to it, reads +27 to +31 ppm; after the entry R1MODE is clear, the
  latency 1 wait state, HCLK undivided and SYSCLK the PLL, after the exit
  range 1 normal, 0 wait states and the HSI16. The AHB /2 step and its
  1 us hold around the switch are not seen by a letter (a transient
  inside the sequence): the decision the sequence takes,
  `ahb_transition()`, is proven case by case at compile time by
  `test/family_stm32g4/clock.cpp` ("Not covered yet").
- **The fetch at 170 MHz, 4 wait states, the dual-bank layout** (letter
  i; cycles per pass of a 256-byte loop of 64 `add.w`, and of 64 word
  loads from a 256-byte table in flash):

  | setting | cycles per pass |
  |---|---|
  | I-cache off, prefetch off | 203 |
  | I-cache off, prefetch on | 170 |
  | I-cache on (prefetch either way) | 68 |
  | 64 loads, D-cache off | 197 |
  | 64 loads, D-cache on | 100 |

  The flash's own limit for the uncached loop is 32 reads of 64 bits at
  5 cycles each, 160 cycles; the prefetch brings the loop within 10
  cycles of it, and without it every read waits whole. The 10 cycles
  left are most likely the loop's taken branch restarting the stream
  once a pass; that is not measured apart. With the cache on the loop
  runs at the core's own rate (64 adds, the `subs` and the taken branch's
  refill, 67 to 69 cycles by the Cortex-M4 r0p1 TRM, Arm 100166, 3.3.1).
  A single-bank chip reads 128 bits at a time, half as many reads for the
  same code; the bench chip's option bytes choose the dual-bank layout,
  and the uncached figures are that layout's.
- The registers after `init()` (letter e): SWS the PLL, M 2, N 85, R 2,
  the HSE a crystal, VOS 1 with R1MODE 0, 4 wait states, PRFTEN, ICEN and
  DCEN set, HCLK and both APBs undivided.
- **A crystal's failure inside `init()`, `init(hz)`, a clock round and
  `restore()`** (letter j, twenty runs of twenty; the walk of `init(hz)` is
  made once, as the program starts, and every run judges it): the fall made
  by stopping the HSE and running the body through its flag's seam, at 60
  instants along each call and past it. In every run 54 landed inside
  `init()`, 54 inside `init(hz)`, 56 or 57 inside a round's switch and 47 or 48
  inside `restore()`, 3 to 7 of each in the PLL's lock, and every one ended
  as the table above says and was followed (`follow_failure()` `done`, the
  170 MHz rate taken back). Against the clock without the repair the same
  letter fails at all four entries. A PLL that lost its crystal kept PLLRDY
  for 1.7 to 6.3 ms, and a round to 170 MHz over the standing flag was
  `done`.
- **The dynamic clock** (`test_stm32g4_clock`, nothing to wire, no
  letter drives PC13, ES0430 2.2.8): the ladder down and up, every move
  between two of its six rates both ways, each with the registers of the
  rate reached (letters a and b); at each rate the tick's 100 periods
  within 256 cycles of their figure, `delay_us(clock, 500)` 60 to 72
  cycles over its 500 us against the 200 allowed, the console's divisor
  (letter c); a refused round, nothing moved (d); `restore()` at each
  rate writing nothing, and after a Stop's state staged by hand putting
  the rate back (e); the cost of each switch, above (f); the waits' bounds
  and the silicon's own times (g); the shared letters u and v of
  `util/test_rate.hpp`, the console's tail from the dry ring 693 us
  against 1016.
- **A `delay_us()` the failure cuts** (letter h of `test_stm32g4_clock`):
  the fall staged from the tick's interrupt inside a
  `delay_us(clock, 500)` - SYSCLK to the HSI16, the PLL and the crystal
  off, the failure body run whole through its flag's seam - from 170 MHz
  (a fall to a slower clock) and from the bare crystal's 8 MHz (to a
  faster one), timed on `LseCounter`: at least 500 us, and the part after
  the fall 16 or 17 LSE periods against the letter's 16 to 18, twenty
  runs of twenty. The same letter against a wait that does not start
  again reads 7 to 9 periods where 16 are due. The fall staged is the
  security system's effect, not its detection: a real crystal's failure
  stays under "Implemented but not bench-verified".
- **A wait asked inside a switch** (letter i): a handler made pending by
  a clock user inside `commit()` asks `delay_us(clock, 20)` and is
  refused, false at once; the same wait from main context with no switch
  is served. Twenty runs of twenty.

## Not covered yet

Driver gaps:

- **Low-power run** (6.3.2: the regulator in low-power mode, the CPU at
  2 MHz at most, entered and left by LPR and REGLPF): the ladder stops at
  range 2; a rate below 2 MHz needs the AHB prescaler as a rate as well
  (below), and both are born with the first program that runs that slow.
- **The HSE's start by its ready interrupt** (HSERDYIE, 7.4.5): a switch
  to a crystal's rate from one that does not run the crystal spins for
  the crystal's start inside the round's dispatch - tSU(HSE), 2 ms
  typical; 528 to 565 us measured from cold on the bench board (letter g), far
  less when the crystal stopped moments before (letter f) - and for its
  bound, 20 to 31 ms, when it does not start; a round split at that wait,
  the core idle until the interrupt, is born with the first program that
  minds the milliseconds. The PLL's 15 to 40 us lock is under a tick and
  stays a bounded spin.
- **A pack that keeps the HSE running at a rate that does not use it**:
  a switch to such a rate turns the crystal off, so the way back pays its
  start; a pack-wide choice to keep the crystal running, for a program
  that would rather pay its current, is born with the first program that
  asks for it.
- **The HSI16 turned off where nothing uses it** (an asked memory, with
  HSIKERON as the peripherals' ask): the HSI16 is never turned off by a
  switch today, 155 uA typical (DS12288 table 43) spent at every rate
  that does not run it.
- **`test_stm32g4_round`**, the sleep-and-rate interplay suite of
  `util/test_round.hpp`: it needs a timed sleep site, and this stratum
  has no Stop; its fixture (`test/family_stm32g4/power_round.cpp`)
  compiles.
- **The HSI16's trim** (RCC_ICSCR.HSITRIM): the factory trim reads within
  -0.75 % .. +0.5 % (DS12288 table 43) and every driver of the stratum
  works on it; a trim verb is born with the first program that
  calibrates the HSI16 against a reference (the LSE through `LseRuler`).
- **The AHB prescaler as a rate, and the APB prescalers**: every bus runs
  at HCLK, so every driver's divisor follows `Clock::hz` alone, and each
  rate of a dynamic clock is a root and a PLL ratio; a divided HCLK is a
  rate the ladder could hold without a PLL lock (a cheaper switch), born
  with the first low-power program.
- **The LSE in bypass** (an external 32.768 kHz clock on OSC32_IN,
  LSEBYP): `Rcc::lse_enable()` clears LSEBYP; no board here carries such
  a clock, and the verb would have nothing to run it on.
- **ES0430 2.2.5, a missed reset of the backup domain**: a power-off
  whose supply stops in a window between 100 and 700 mV leaves RCC_BDCR
  unpredictable, LSCOEN among it - the LSE or LSI then driven out on PA2,
  this board's console TX (RM0440 7.2.15: the LSCO pin should be left in
  its reset state). The erratum's workaround erases the backup domain at
  a power-on boot (BORRSTF set); applied by `Clock::init()` it would also
  erase a running LSE on every later reset, since no reset driver here
  clears the flags. So no init applies it: the erase is the program's call,
  `RtcDomain::reset()` ([rtc.md](rtc.md)), and the erratum's other remedy is
  to leave the board unpowered for 200 ms before powering it again.
- **The PLL's P and Q outputs, the HSI48 and the CRS, the MCO outputs,
  the LSI as a root**: no driver of the stratum takes them; each born
  with its first user (a P or Q output under a dynamic clock: "A dynamic
  clock", above).
- **The HSE's and the PLL's limits on every part but the STM32G474**:
  their data sheets were not read, so the clock runs the HSI16 alone
  there (refused by name, `neg/clock_datasheet_unread.cpp`,
  `neg/clock_hse_datasheet_unread.cpp`); each part's data sheet read
  widens it.
- **Low-power run, Stop, Standby and Shutdown**: no sleep site on this
  stratum yet; ES0430 2.2.9 (no Standby with the HSE in bypass as SYSCLK)
  is that site's. The day a Stop site is written it gives this clock the
  other three families' Stop mark: kept from the site's `arm()` to its
  `disarm()`, unsettled whenever SWS does not report the source of the
  recorded rate. Today's mark, set by `stop_armed()` and cleared by the
  next `restore()`, would read settled at the wake of a second Stop under
  one arm; nothing calls it.
- **Code in RAM** (the CCM SRAM as a home for a fast path) and **the
  flash's write and erase** (ES0430 2.2.2 and 2.2.3 are that driver's):
  born with their first users.

Implemented but not bench-verified:

- **The order of a switch's steps** (6.1.5's: the range before the
  rate going up and after it going down, the latency raised before the
  switch and lowered after, R1MODE under AHB /2): `test_stm32g4_clock`
  judges the END STATE of every move between two rates (letter b) and
  the registers at each rate, not the order the sequence took; the order
  is the code's, read in the release listing, and its one decision,
  `ahb_transition()`, is proven case by case at compile time by
  `test/family_stm32g4/clock.cpp`.
- **The HSE turned off before range 2 is entered**: the pack that needs
  it, a crystal above 26 MHz beside a range-2 rate, compiles
  (`test/family_stm32g4/clock_dynamic.cpp`); the bench board's crystal is
  8 MHz.
- **`restore()` after a Stop**: written from 6.3.6 and 6.3.7; the
  stratum has no Stop, and letter e of `test_stm32g4_clock` stages the
  state a Stop leaves by hand - a real Stop's wake is not run.
- **A crystal's real failure** (`failure_isr()` from the NMI,
  `follow_failure()` in a manager's dispatch, the
  fixed clock's panic): no letter makes the security system fire - letters h
  and j stop the HSE themselves and run the body through its flag's seam; a board whose crystal can be shorted or removed
  under a running program would run it. What letter g runs is the
  crystal's wait running out, its bound timed.
- **The AHB /2 step and its 1 us hold inside a rate's sequence**, on
  either rule: a transient no letter sees, and no pin shows (the MCO outputs
  SYSCLK and the oscillators, not HCLK, RM0440 7.2.15); the decision is
  proven at compile time, and the hold is a loop count read in the
  release disassembly (at least one cycle a turn).
- **The fetch figures in the single-bank layout**: the bench chip's
  DBANK is set and option bytes are not written on the bench; a chip
  with DBANK clear would measure them with letter i as it stands.
- **A rate whose PLL runs from the HSI16, entered over a PLL that lost
  its crystal**: the suite's pack has none; letter j runs the wait that rate
  makes first (`Rcc::pll_wait_stopped(false)`) by itself.
- **An HSE in bypass, an HSE other than 8 MHz, the PLL from the HSI16
  in range 2**: compiled and folded, not run; a board with such a clock
  would run letter f with the rung added.
- **The three unknowns of the crystal bound** (21 of its 61 ppm,
  assumed; `stm32g4/src/apps/rate_bounds.hpp`): the LSE's pulling by its
  load, 12 ppm - closed by NDK's full data sheet for the variant fitted
  (its CL and motional capacitance) or by the LSE on LSCO against a
  disciplined counter; the HSE's pulling, 6 ppm - closed by the HSE's
  maker and part (the schematic names a package only) or by the HSE on
  MCO against the same reference; the HSE's stability from 15 to 35
  degrees, 3 ppm - closed by the part's temperature curve. The reading,
  fast by +13 to +33 ppm, lies within the two tolerances' 30 ppm but for
  3; the pullings push the same way and may hold part of it: the count
  compares two crystals and cannot tell which; a third reference
  would.
