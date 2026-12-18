# Clock - RCC, PWR (STM32G0)

This document is for a programmer who needs the STM32G0 running at a
chosen rate, and for one whose program changes rate while it runs. The
clock task brings the chip from its reset state (HSI16, the 16 MHz
internal oscillator, undivided) to the rate the program names, in the
order the silicon requires (flash wait states raised before a rise and
lowered after a fall, the regulator range, the PLL configured only
while stopped), and it is the one place the rate is stated: every
driver takes the clock as an argument and derives its divisors from
`Clock::hz` ([design/clock.md](../design/clock.md) is the model). A
static clock is a type; a dynamic one, `DynamicClock`, is a pack of
such types the program switches between, with every driver on the bus
clock listed so that it is told of each change.

The smallest use is the 64 MHz rate every kernel app runs, first thing
in `main()`:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;
const bool ok = SysClock::init();   // first thing in main(); the prefetch on
```

What decides correctness even there: `init()` runs before any driver's
own `init(clock, ...)`, because a driver's divisor is computed from the
rate the clock claims, and a baud rate set at 16 MHz is wrong at 64; and
the answer is read, since `false` means a root did not report ready or
a switch did not take, and the program is then not at the rate its type
says. On a dynamic clock the prerequisite is the list of users: a driver
on the bus clock that is not listed does not compile, the timers refuse
a dynamic clock altogether, and a console that must keep talking across
a switch runs on HSI16 or LSE, kernel clocks that do not move with the
system clock.

The page continues with the documents of record, what the silicon does,
the types and verbs, how to use it (the static rates and the dynamic
ladder), the bench findings, what the two smaller parts change,
`LseTracker` (the core measured against the crystal) and what is not
covered.

## Documents of record

RM0444 Rev 6 - RCC ch. 5 (the tree 5.2, the
registers 5.4, the clock output 5.2.16), FLASH 3.3.4 (the latency table
13 and the ordering rule), PWR 4.1.4 (voltage scaling) and 4.3.2
(low-power run) - and errata ES0548 Rev 3 item 2.2.4, a stated caveat.
Drivers: `stm32g0/clock.hpp` (`Rcc`, the `Clock<source, hz, regime>`
task and `DynamicClock<Rates<...>, Users...>`), `stm32g0/flash.hpp`
(`FlashWaitStates`, `FlashAccel`), and `stm32g0/pwr.hpp` for what this
chapter borrows from chapter 4 - `Pwr::range()`, because the latency
table is indexed by the voltage range, and the range and low-power-run
setters a rate's own `apply()` sequences - and `stm32g0/lse_tracker.hpp`
(`LseTracker<dma, channel, entries>`), 5.2's frequency measurement with
TIM16 turned into a running one ("The core against the LSE, tracked"
below). One chapter, one owner: chapter
4 lives in [pwr.md](pwr.md) and RCC_BDCR - LSE, RTCSEL, RTCEN, BDRST -
lives in [rtc.md](rtc.md), because that register is unreachable without
the RTC domain's own write gate and its choices are one-way. The family
fixture is `test/family_stm32g0/clock.cpp` plus eight negatives under
`brio check stm32g0`, and `test/family_stm32g0/lse_tracker.cpp` with one
(a timer clock under 8 MHz); the bench suite is `test_stm32_clock`, and
the tracker's measurements are `test_stm32_serial`'s two-board letters and
`usart_peer`'s ([usart.md](usart.md)).

## What the silicon does

**A clock tree shaped like neither of the other families'.** The AVR
has one prescaler on one main clock; the SAM has a generic-clock
generator per peripheral; this family has ONE SYSCLK selected from five
roots (HSISYS, HSE, PLLRCLK, LSI, LSE), two SHARED PRESCALERS below it
(HPRE for HCLK = the AHB and the core, PPRE for PCLK = the APB), an
ENABLE BIT per peripheral that gates its bus clock
(RCC_IOPENR/AHBENR/APBENR1/APBENR2), and a KERNEL-CLOCK multiplexer for
the few peripherals that may run off something other than their bus
(USART1..3, LPUARTs, I2C1, ADC, LPTIMs, RTC - RCC_CCIPR; the I2S, USB
and FDCAN - RCC_CCIPR2, a SECOND register the smaller headers do not
even declare as a struct member).
Three of those multiplexers are DRIVEN: the USART's, by
`stm32g0/usart.hpp` (its traits type, which `st_usart/usart.hpp` asks), BOTH LPTIMs', by `stm32g0/lptim.hpp`, and the
FDCAN's, by `stm32g0/fdcan.hpp` - which is where a peripheral's own
multiplexer belongs, since the block that counts the clock is the one
that knows what it is worth. The LPTIM's four codes (PCLK, LSI, HSI16, LSE) are
the same for both instances on every part of this pack, and which of
them survives a Stop is the low-power timer's own chapter
([lptim.md](lptim.md)). What crosses the util clock contract is
unchanged: `clock_hz(clock)` is SYSCLK = HCLK, and this first task
pins HPRE and PPRE at 1 so PCLK == HCLK == `hz`; `Clock::pclk_hz` is
stated beside `hz` so a driver on APB asks for the rate that is its
own, and the day the prescalers move nothing above the driver changes.

**Out of reset the part runs HSI16 undivided** - 16 MHz on HSISYS,
Range 1, zero wait states - and the PLL, HSE, LSI, LSE and HSI48 are
off. A debugger session or a bootloader can leave anything behind, so
`Clock::init()` re-states every step it depends on.

**A clockless peripheral does not answer** (5.2.17): with its enable
bit clear, reads of a peripheral's registers are "not effective" and
writes are dropped, silently. GPIO ports are such peripherals (the AVR
and the SAM have no such gate on PORT), and so is PWR - which is why
every configuring pin verb opens its port's clock first, and why
`Clock::init()` opens PWR's before reading the voltage range (the
bench read the correct reset value through the closed gate once; that
is luck, not a contract). The enable takes two clock cycles to act;
every enable verb reads its register back, which is the stall that
covers it.

**The flash latency must lead a rise and follow a fall** (3.3.4, table
13): at Range 1 HCLK <= 24 MHz wants 0 wait states, <= 48 wants 1,
<= 64 wants 2; the new LATENCY is in force only when it READS BACK,
and the sequence is latency, then SW, then (optionally) HPRE, with
SWS as the witness that the switch took. Range 2 caps SYSCLK at 16 MHz
and wants ONE wait state above 8 MHz where Range 1 wants none - the
table's second column, which a Range 2 rate takes inside its own
`init()`. A Range 1 rate REFUSES a core it finds in Range 2 rather than
raising it (a range change is the orderer's sequence, `DynamicClock`'s
or the program's); a Range 2 rate lowers the range LAST, after the root
and the wait states (4.1.4's falling order), and a low-power-run rate
sets LPR last of all, at the 2 MHz 4.3.2 wants - having first LEFT
low-power run if a previous life was in it, because every step of that
sequence is priced for the main regulator.

**The flash prefetch is on by default** (RM0444 3.3.5: the next 64-bit
line read while the current one executes, useful once there is a wait
state). `Clock::init()` and `DynamicClock::init()` set FLASH_ACR.PRFTEN
once the rate is in place - one store, after the wait states whichever
order they took. ES0548 2.2.10 (no workaround) says a prefetch may fail
on a branch or a call across the two banks of a dual-bank part, and the
link keeps the code in one: `stm32g0/ld/stm32g0b1re.ld` gives `rom` bank
1 alone, bank 2 being the storage read as data ([nvm.md](nvm.md)), and
the G071's and G031's scripts describe single-bank parts. A rate's
sequence after the boot - every switch, every restore after a Stop - is
`apply()`, which is `init()` without that store and writes FLASH_ACR
only through `FlashWaitStates::set()`, a read-modify-write of LATENCY
alone, so a program that turns the prefetch off with
`FlashAccel::prefetch(false)` (one linked across both banks) keeps it
off. What it buys is measured below.

**A rate is a tuple and the dynamic clock is a pack.** On the AVR a
dynamic clock's rate is the boot rate over one prescaler; here it is
(the root and its rate, the VCORE range, the regulator) - 64 MHz on the
PLL in Range 1, 16 MHz on HSISYS in Range 2, 2 MHz on HSISYS/8 on the
low-power regulator - and the reachable rates come from two disjoint
families with no single prescaler to index. So `DynamicClock<Rates<R0,
R1, ...>, Users...>` names its discrete set as an explicit pack of static
`Clock` tasks (R0 the boot rate), and a switch is DIRECTION-AWARE around
the regulator: rising, low-power run is left (REGLPF clear) and the
range raised (VOSF clear) BEFORE the rate's `apply()` (wait states up,
then the root); falling, the rate's `apply()` goes first (the root, then
wait states down) and the range and LPR follow inside it. In both
directions the users are asked first (`prepare()`, a switch with a user
busy moving nothing) and told after (`commit()`), and the switch answers
`done`, `busy`, `refused` or `failed` ([../design/clock.md](../design/clock.md),
"A rate change asks, then tells"); the HSE's clock security system has
nothing to watch here, every rate running on HSI16 or the PLL fed by
it. A Stop drops SYSCLK to HSISYS with the PLL off and
HSIDIV and LPR kept (pwr.md fact 4); `restore()` re-runs the CURRENT
rate's `apply()` with no switch, or finds it in force and does nothing.
The design and its reasons: [../design/clock.md](../design/clock.md).

**HSISYS is not left divided behind a PLL rate.** A PLL rate takes
HSI16 undivided and has no reason to touch HSIDIV, so a program climbing
from HSISYS/8 to the PLL would keep the divider - harmless to the rate
(measured: the CPU at 64 MHz on the crystal's scale with HSIDIV still
3) and NOT harmless to what a Stop lands on: HSISYS at 2 MHz instead of
16, and ES0548 2.2.4's wake hazard with it. The dynamic clock writes
HSIDIV back to 0 after every switch onto the PLL.

**The PLL is configured only while stopped** (5.2.4): PLLON clear,
PLLRDY clear, then PLLCFGR, then PLLON, then PLLRDY - and PLLRCLK
cannot be selected as SYSCLK until it is ready (5.2.7). The ratio
limits (5.4.4): input after /M in 2.66..16 MHz, VCO in 96..344 MHz, N
in 8..86, R in 2..8, PLLRCLK <= 64 MHz. The exact ratio for a rate is
searched at COMPILE TIME (`pll_config_for`), deterministically: the
smallest M first, then R, then N - 64 MHz is M 1 / N 8 / R 2, VCO
128 MHz; a rate no exact ratio reaches is a compile error naming the
rule, never an approximation.

**HSIDIV is not free of consequences** (ES0548 2.2.4, no workaround):
with the divider at anything but 1 the part cannot enter Stop when
SYSCLK is HSE, and clock-request-capable peripherals cannot wake it
from Stop. A divided `internal` rate is legal here and stated as a
caveat for the sleep site. This half of the erratum is measured and it
is real: a USART on HSI16 with its wake armed does NOT come out of
Stop 0 at HSIDIV = /4, where the RTC does (usart.md, pwr.md).

**The KERNEL clocks are the other half of RCC_CCIPR and they are what a
serial port really divides.** USARTnSEL picks PCLK / SYSCLK / HSI16 /
LSE for USART1..3 and for both LPUARTs (5.4.21), and a port on HSI16 or
LSE does not move when SYSCLK does - which is what makes `commit()` a
no-op for it, on purpose. `kernel_clock(pos, code)` is the one verb, and
each peripheral publishes its own field position from the reserve
(`stm32g0/device_tables.hpp`, the table of what each part has, read off
the device header).

**Who follows a SYSCLK change, and who refuses one** - the inventory
the build enforces through `clock_follows` (a driver initialized with a
dynamic clock must be among its users, or it does not compile): the
`Uart` FOLLOWS (a `ClockUser` that is busy while a byte is on its way
out and reloads BRR at the commit, folded to ready and nothing for a
port on HSI16 or LSE - which is how a console
survives every switch untouched); the SysTick `BasicTicker` and
`SysTickCounter` FOLLOW (a new reload; the ticker restarts its period
and loses the phase of the tick in progress - under a tick, late, never
early - one more reason a rescaling program is a tickless one, whose
timebase on the crystal never asks); the `Adc` FOLLOWS in a PCLK mode
(the next larger division when the config's own would put fADC over
35 MHz, a pure function of config and rate; a no-op in the asynchronous
mode); the timers REFUSE (`tim_clock_hz` asserts a static clock: a
timer's periods, prescalers and captures are all in PCLK cycles and no
`commit` can keep them - a rescaling program keeps its timers on what
does not move, the LPTIM on LSE and the RTC); `SyncHost`, `IrdaLink`
and `Smartcard` REFUSE (no `commit`); the FDCAN and the window watchdog
take the bus rate as a number and keep it; the LPTIM, the RTC and the
IWDG never see SYSCLK at all. `delay_us` dispatches on the rate index
into a per-rate table built at compile time - no division at wait time
([../cortexm/README.md](../cortexm/README.md)).

**The clock output reaches the timers with no pad.** RCC_CFGR.MCOSEL /
MCOPRE put one of the tree's clocks, prescaled by a power of two, on a
SIGNAL that TIM2's ETRSEL (TIM2's alone: TIM3/TIM4's name the
comparators only, 22.4.26..27) and TIM14/16/17's TISEL name among their
sources - so a timer can count an internal clock it is not on: HSI16/64
into TIM2's ETR is a 4 us wall that does not move with SYSCLK, and it
is what the dynamic clock's own suite measures every switch on; HSI16/8
into the same ETR is a clock that runs ONLY WHILE THE PART IS AWAKE,
which is how a Stop is told from a Sleep and how the tickless timebase
priced its lap wakes ([tim.md](tim.md) for the timer half,
[platform.md](platform.md) for the lap).

**RCC_CCIPR2 is a second register and it needed a second verb.** The
I2S, USB and FDCAN selects live there (5.4.22) and not in the CCIPR, and
the register is a STRUCT MEMBER only the G0B1/G0C1 header declares - so
the reserve hands back a pointer to it (`rcc_ccipr2()`, null elsewhere,
the shape `flash_ecc2r()` has) and `kernel_clock2(pos, code)` returns
false with nothing written on a part that has none. That is what lets
this file compile unchanged on every header of the pack while the
FDCAN's own select is driven from `fdcan.hpp` ([fdcan.md](fdcan.md)).
Its other two codes - PLLQCLK and HSE - are refused by that driver,
because nothing here builds either.

**RCC_CR.HSIKERON is not the same mechanism as a peripheral's clock
request**, and the difference matters wherever Stop does. 33.5.21: a
USART whose kernel clock is gated in Stop asks for it back on the
falling edge of its RX line and releases it again if the wake-up event
is not verified - the oscillator starts ON DEMAND and only for as long
as the frame lasts. HSIKERON instead keeps HSI16 running
unconditionally, which costs current and buys the start-up time back. A
wake from Stop works with the request alone; the bit is the escape for a
consumer that cannot afford the start-up, and the way to MEASURE the
difference. (It is also NOT a way round 2.2.4 - measured, usart.md.)

## Types and verbs

- `ClockSource` - `internal` (HSISYS), `pll` (HSI16 x PLL, R output);
  `crystal`, `external`, `lsi`, `lse` declared and refused.
- `PowerRegime` - `range1` (the reset state, every rate to 64 MHz),
  `range2` (SYSCLK <= 16 MHz, one more wait state at the top of its
  column), `low_power_run` (Range 2 and PWR_CR1.LPR, SYSCLK <= 2 MHz);
  `flash_wait_states_for(regime, hz)` is table 13 by column.
- `Clock<source, hz, regime = range1>` - `hz` (SYSCLK = HCLK),
  `pclk_hz` (= hz), `is_static`, `power_regime`, `sysclk_source` (the
  SWS value the root reports), `wait_states`, the `hsidiv` / `pll`
  setting the rate needs, `apply()` (the rate's sequence; false when a
  root did not report ready, the switch did not take, the latency did
  not land, a regulator wait ran out, or - for a Range 1 rate - the
  part is not in Range 1) and `init()` (the boot verb: `apply()` and
  then the prefetch on, PRFTEN left as found when `apply()` is false).
  A Range 2 rate above 16 MHz and a low-power-run rate above 2 MHz are
  compile errors.
- `Rates<R0, R1, ...>` - the pack, `R0` the boot rate.
- `DynamicClock<Rates<...>, Users...>` - `is_static` false, `hz()`,
  `pclk_hz()`, the discrete-rate surface `rate_count` / `rate_hz(i)` /
  `rate_index()` / `rate_regime(i)` / `rate_source(i)` /
  `power_regime()`, `lists<U>`, `rate_from_crystal(i)`, `index_of(hz)` /
  `can_run_at(hz)` / `rates_named_by_hz()` - the rate a frequency names
  by [the design's rule](../design/clock.md#a-rate-named-by-its-frequency):
  the crystal's of a crystal rate and its RC twin, and none where two
  rates fed alike share it, which on this stratum, every rate on HSI16,
  is every pair at one frequency (16 MHz in Range 1 and in Range 2):
  such a pack takes a clock round by index alone -
  `init()` (the boot rate, no switch, then the prefetch on as
  `Clock::init()` sets it) and `init<hz>()` (a frequency that names no
  rate of the pack does not compile) / `init(hz)` (false there) to start
  at another; `state()` and `run_begins()` (the three situations,
  `failed` never arising here); the keyed `set(RateKey, hz)`, the power
  manager's clock round and the one switch, answering `RateChange`
  (`done`, `busy` with nothing moved, `refused`, `failed` with the rate
  it left back): it asks the users, runs the rate's `apply()` inside
  the direction-aware ladder, then tells the users in list order;
  `restore()` (the current rate after a Stop, no switch; nothing done
  when SWS already reports its root, or while a switch is in progress
  - legal from an ISR); `switching()`. A failed switch whose way back
  fails too lands on HSI16 undivided at 16 MHz, the pack's Range 2 entry
  of it when it names one (a pack naming the Range 1 entry alone may
  leave `power_regime()` at Range 1 over a part left in Range 2), and
  the pack MUST name that rate - a
  `Clock<ClockSource::internal, 16'000'000>` in either range - wherever
  the switch is compiled (`commit()`'s static_assert), so that the
  record names the rate the silicon is left at. The record's words are
  volatile, and the clock counts its writes for
  [`cortexm/delay.hpp`](../cortexm/README.md):
  `rate_changes()` (moved on every record write, so a wait that a
  preempting dispatch's round cuts under Rubato starts again in full)
  and `rate_settled()` (false through the whole of a switch, and, from a
  Stop 0 or Stop 1 that `Stm32g0SleepSite::arm()` arms at a rate not on
  HSISYS - `stop_armed()`, the site's call - to the site's `disarm()`,
  whenever SWS does not report the source of the recorded rate: every
  wake under the
  arm, a handler's `restore()` between two of them notwithstanding; a
  `delay_us()` asked meanwhile is refused).
- `Rcc` - `hsi_enable`/`hsi_ready`/`hsi_wait_ready`, `hsi_div` (code
  0..7 = divide by 2^code), `pll_enable`/`pll_ready`/`pll_wait`,
  `pll_configure(PllConfig)` (refused while the PLL runs or outside
  the limits), `sysclk_select`/`sysclk_status`/`sysclk_wait`
  (`SysclkSource`), `bus_prescalers_unity`, the enables `io_clock(port,
  on)`, `ahb_clock`/`apb1_clock`/`apb2_clock(mask, on)` with an
  `apb1_clock(mask)` readback, the multiplexer `kernel_clock(pos,
  code)`, `hsi_kernel_request(on)` (RCC_CR.HSIKERON), the clock output
  `mco(source_code, log2_div)` (the `mco_*_code` constants for the
  codes every header shares; a code past the header's field is refused)
  / `mco_off()`, and the LSI root - `lsi_enable(on)`, `lsi_enabled()`,
  `lsi_ready()`, `lsi_wait_ready()`.
- **LSI lives in RCC_CSR, a register with two owners.** Bits 1..0 are
  the oscillator's and belong here; bits 31..23 are the reset flags and
  RMVF, and belong to [reset.md](reset.md). Each side
  read-modify-writes and neither touches the other's bits. LSI is not
  offered as a SYSCLK root (`ClockSource::lsi` is refused); it exists
  because the IWDG and the RTC are clocked from it. Two facts worth
  carrying: 5.2.14 says STARTING THE IWDG forces LSI on whatever LSION
  says, and 5.4.24 says LSIRDY may stand with LSION clear whenever the
  IWDG, the RTC or the CSS on LSE asks - on the bench board the RTC
  does exactly that (RCC_BDCR reads 0x8200: RTCEN set, RTCSEL = LSI,
  and the RTC domain is not reset by a system reset), so LSIRDY is no
  witness for a running watchdog. LSI itself measures **32586 Hz** on
  this die, weighed by a TIM16 capture against the core ([rtc.md](rtc.md))
  and agreeing with the 32536 Hz that [reset.md](reset.md) derived from
  an IWDG time-out by a wholly different route.
- `PllConfig {m, n, r}`, `pll_config_valid`, `pll_output_hz`,
  `pll_config_for(hz)`, `hsidiv_for(hz)` - constexpr, fixture-pinned.
- `FlashWaitStates` - `get`, `set(ws)` (a read-modify-write of LATENCY
  alone, waits for the readback, refuses > 2), `for_hz(hz)` (Range 1),
  `for_hz_range2(hz)` (declared); `FlashAccel` -
  `prefetch`/`instruction_cache` readback and setters (the prefetch on
  from the clock task's boot, the cache on from reset);
  `flash_size_kb()`.

## How to use it

The 64 MHz road, the default of every kernel app:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;
const bool ok = SysClock::init();   // first thing in main(); the prefetch on
```

A program linked by a script of its own whose code spans both banks of
a dual-bank part, where ES0548 2.2.10 forbids the prefetch - no switch
and no Stop turns it back on:

```cpp
SysClock::init();
brio::FlashAccel::prefetch(false);
```

The boot rate re-stated (nothing moves, everything is checked):

```cpp
using SysClock = brio::Clock<brio::ClockSource::internal, 16'000'000>;
```

A slow internal rate (2 MHz, HSIDIV = 3 - mind ES0548 2.2.4):

```cpp
using SysClock = brio::Clock<brio::ClockSource::internal, 2'000'000>;
```

The same rate on the low-power regulator, as a static boot clock (the
whole of 4.3.2's entry, and its exit first if a previous life was there):

```cpp
using SysClock = brio::Clock<brio::ClockSource::internal, 2'000'000,
                             brio::PowerRegime::low_power_run>;
```

A program that moves between the three - the console on HSI16 so its
divisor never moves, the kernel timebase on the crystal so kernel time
never moves, everything on PCLK listed as a user:

```cpp
using Fast = brio::Clock<brio::ClockSource::pll, 64'000'000>;
using Mid  = brio::Clock<brio::ClockSource::internal, 16'000'000, brio::PowerRegime::range2>;
using Slow = brio::Clock<brio::ClockSource::internal, 2'000'000, brio::PowerRegime::low_power_run>;
using SysClock = brio::DynamicClock<brio::Rates<Fast, Mid, Slow>,
                                    brio::SysTickCounter, Serial, Link, brio::Adc>;
constexpr SysClock clock;
using P = brio::Stm32g0Platform<brio::LptimTicker<>>;
using Site = brio::Stm32g0SleepSite<SysClock, brio::LptimTicker<>>;

SysClock::init();                    // Fast, the pack's first
Serial::init(clock, 115200);         // every user asks the same tag
...
(void)SysClock::set<2'000'000>();    // the users asked, then Slow: LPR last, then the users told
(void)SysClock::set_index<0>();      // LPR left, Range 1, then the PLL
```

After a Stop the plain site's `disarm()` calls `SysClock::restore()` -
at the wake convention, which is AFTER the AO the deadline was for has
run, on HSISYS at 16 MHz with the PLL off. A program that wants its rate
back before any AO runs calls `restore()` from the wake's own ISR (the
suite binds it beside the timebase's `isr()`); with no Stop in the way
that is one register read.

## Bench findings

On the Nucleo-G0B1RE (silicon revision Z), read over SWD with the
core halted after `Clock<pll, 64 MHz>::init()`: RCC_CR 0x03000500
(PLLON + PLLRDY, HSION + HSIRDY), RCC_CFGR 0x12 (SW and SWS both
PLLRCLK), RCC_PLLCFGR 0x30000802 (R 2, REN, N 8, M 1, source HSI16),
FLASH_ACR latency 2, PWR_CR1 0x208 (Range 1); SysTick's reload
63999 and the console's baud 115107 = 64e6/556 are the same 64 MHz
seen from two other registers, and the kernel tick is +0.24 % against
the PC's clock over ten seconds (inside DS13560 table 44's band for HSI16). A raw-register sequence
with no brio code in the loop reaches the same state in the same order.
FLASH_ACR reads 0x00040702 (LATENCY 2, PRFTEN, ICEN, DBG_SWEN) over SWD
after a whole `test_stm32_clock` run and after a whole
`test_stm32_tickless` run - every switch of the ladder and every Stop's
restore behind it, and the prefetch the boot set still standing.

**The flash prefetch, measured as a column** (`bench_stm32` letter `f`,
one image run with PRFTEN off and then on, at 64 MHz and two wait
states; the grammar is [../design/benchmark.md](../design/benchmark.md)'s):

| line | off | on | off / on |
|---|---|---|---|
| a ruler read | 75 | 62 | 1.21 |
| an empty stamp pair, wall / isr | 152 / 56 | 118 / 42 | 1.29 / 1.33 |
| USART2 per interrupt, stamps in / body alone (print of 4096) | 131.0 / 75.0 | 109.0 / 67.0 | 1.20 / 1.12 |
| SysTick per tick | 42 | 36 | 1.17 |
| busy cycles in an idle second | 249 383 | 209 314 | 1.19 |
| `memcpy` 1 / 16 / 256 / 4096 | 146 / 208 / 703 / 8623 | 123 / 166 / 601 / 7561 | 1.19 / 1.25 / 1.17 / 1.14 |
| `memset` 1 / 16 / 256 / 4096 | 103 / 152 / 347 / 3467 | 86 / 117 / 312 / 3432 | 1.20 / 1.30 / 1.11 / 1.01 |
| print of 4096 bytes, wall | 22 774 118 | 22 774 059 | 1.00 (the wire) |

A fill of 4096 bytes does not move because its loop sits in the current
line and the two cache lines (3.3.5); USART2's body moves least because
three of its accesses are APB reads and writes the prefetch does not
touch. That is the default `Clock::init()` sets, and the plain letters
of the same app, run on it, equal the `on` column - every per-unit cost
and the idle second's busy to the cycle, the walls within a tick's
phase.
`test_stm32_nvm` (85 verdicts) and `test_stm32_journal` (52), which read
and write bank 2 while the code runs from bank 1, are green on it.

**The dynamic clock on silicon** (`test_stm32_clock`, ten letters, 41
verdicts - a letter is one command key of the suite's console and the
group of verdicts it runs - on the tickless platform with the console on HSI16 and USART1
as a single-wire loop on PCLK as the committed user; TIM2 on MCO =
HSI16/64 as the wall, weighed at 250 kHz against the crystal inside
DS13560 table 44's band for HSI16, -1.85..+1.56 %; it reads +0.23..0.28 %):

- Every rung reads back as its type claims - SWS, HSIDIV, PLLON, VOS,
  LPR, REGLPF, LATENCY - and the CPU is at the rate the type claims on
  the crystal's scale: 500 waits of `delay_us(999)` take 498..501 ms at
  64 and 16 MHz and 515 at 2 MHz, the excess being the calls' own
  cycles, 32 times dearer there - inside bands derived from table 44 and
  the 83 cycles a call costs in the release listing besides its spin
  (490..511 ms at 64 MHz, 490..514 at 16, 490..531 at 2). The loop-back is byte-exact at every
  rung (64 of 64; BRR 0x8B at 16 MHz, 0x11 at 2), and 72 switches round the
  ladder with 16 bytes exchanged at each landed with no refusal, no
  wrong state and no bad byte.
- **The four delicate steps of a rate change, each measured**: HSIDIV
  written under a running HSISYS core (0 -> 3 at 16 MHz, the program
  going on at 2), a wait-state DECREASE (2 -> 1 after the fall to 16,
  1 -> 0 after the fall to 2, read back), Range 2 with its own column
  (LATENCY 1 at 16 MHz where Range 1 wants 0), and the PLL's refusal
  while running (`pll_configure` false with PLLON, PLLCFGR untouched).
- **What a switch costs**, on the wall, the console drained first (the
  wall's 4 us quantum on top): 64 -> 16 MHz Range 2 in 48..52 us;
  16 -> 2 MHz low-power run 88..92 us; 2 MHz LPR -> 64 MHz 380..384 us
  (REGLPF, VOSF, the PLL lock, in that order); 64 -> 2 MHz 132 us;
  2 -> 16 MHz 260 us (leaving LPR at 2 MHz, where every polled wait is
  slow); 16 -> 64 MHz 76..80 us.
- **The ADC follows**: a converter on PCLK/1 brought up at 16 MHz reads
  VREFINT at 16, 64 (its division moved to /2 by the commit, disabled
  and re-enabled - fADC 32 MHz where /1 would be 64), 2 MHz in low-power
  run (/1 again, fADC 2 MHz) and 16 again, VDDA 3310..3316 mV across the
  four; the asynchronous mode at 2 MHz LPR (HSI16/2) reads 3316 with its
  CKMODE untouched by a rise to 64 - the calibration factor holds across
  the clock changes.
- **Kernel time does not move**: a 50-tick periodic through ten switches
  in three seconds fired 61 times at exactly 50 ticks, none early, at
  all three rates.
- **A Stop at each end of the ladder**, with THE WALL AS THE WITNESS
  THAT THE STOP HAPPENED (TIM2 counts HSI16 only while HSI16 runs and
  its bus is clocked, i.e. only awake: a WFI that fell through as a
  Sleep - table 31's own escape - would count 75000 in 300 ms): a
  300-tick deadline through a Stop 1 at 64 MHz matures at 292 ms of RTC
  wall with 436 us awake in all, the PLL re-locked by `restore()` from
  the wake's ISR before the deadline's AO ran (one interrupt, one
  restore); at 2 MHz in low-power run THE PART WAKES IN LOW-POWER RUN
  WITH HSIDIV KEPT (4.3.6's own sentence) - LPR and REGLPF standing
  after the wake, SYSCLK on HSISYS/8, 7.8 ms awake (the round's own
  turns at 2 MHz) - and `restore()` finds nothing to do. And A STOP 0
  ARMED FROM LOW-POWER RUN STOPS THE CLOCKS LIKE ANY STOP (7.8 ms awake
  of 294, the deadline met, the part back in low-power run with HSIDIV
  kept) - 4.3.6 speaks of the main regulator and only warns about
  HSIDIV, 4.3.7 admits Stop 1 from LPR in so many words; whether the
  main regulator was on during it (a Stop 0) or the low-power one
  stayed (a Stop 1 in all but name) is not observable from any
  register, and only a meter would tell.
- **The SysTick ticker as a user**: SysTick handed from the
  interrupt-less counter to `BasicTicker` for one letter, its
  `commit()` reloading it at every switch - 501..502 ticks per 500 ms
  of crystal at 16 MHz Range 2, 2 MHz low-power run, 16 MHz on the PLL
  and 64 MHz, inside table 44's band for HSI16 (489..509) - then handed
  back with the handler silent again. (The suite lists BOTH SysTick writers as users for that
  letter, which no program would do; the two `commit()` write the same
  reload and neither touches CTRL - a commit that reprogrammed CTRL
  would turn the other writer's interrupt off.)
- **A PLL rate in Range 2**: 16 MHz as PLLRCLK from a VCO at 128 MHz
  (M 1 / N 8 / R 8, exactly table 47's Range 2 ceiling, the driver's
  own static_assert), VOS 2, one wait state; reached from 64 MHz on the
  PLL by a reconfiguration through HSISYS in 72..76 us, from 2 MHz in
  low-power run in 304..312 us, left for it in 92..96 us and for 64 MHz
  in 88..92, the loop exact at every landing, the CPU at 16 MHz on the
  crystal's scale.
- **HSIDIV left behind a PLL rate**: with no HSIDIV write in the PLL
  rate's `apply()`, a rise from 2 MHz reaches 64 MHz on the crystal's
  scale with HSIDIV still 3 - which is what the dynamic clock's write
  after every switch onto the PLL prevents (above).
- **`delay_us` at every rung**, on the wall: 20/100/500/900 us served
  with +0..4 us at 64 MHz, +8..12 at 16 MHz and +56..64 at 2 MHz, the
  same at every span - never early, the millisecond cap refused at
  every rate. The excess is a fixed cycle count: the release listing
  puts at most 114 cycles between the wall's two reads besides the spin
  (the call, the wait's 73-cycle entry with its snapshot of the rate
  record, its exit, the second read), and the spin ends under one poll
  turn (15 cycles, 20 when it folds a SysTick reload) after its count
  is met - 133 cycles at most, 66.5 us at 2 MHz and under one 4 us wall
  count at 64. The MCO wall counts HSI16/64 and the
  spin counts SYSCLK from the same oscillator, so HSI16's error cancels
  and the bound is that cycle count plus the flash's wait states and one
  wall count: span + 10 us at 64 MHz, + 19 at 16, + 71 at 2.

## On the STM32G071RB

`test_stm32_clock` runs on the Nucleo-G071RB (DEV_ID 0x460, REV_ID
0x2000): the four rungs of the pack, the regimes, the wait states, the
PLL's refusals, the committed users and the Stop rounds all behave as the
type claims.

**THE ONE THING THAT MOVES IS THE WALL.** This suite weighs every rung
against a clock that does NOT move with SYSCLK: TIM2's own ETR, with no
pad anywhere. WHICH clock is a per-part table cell - RM0444 22.4.25
footnotes ETRSEL codes 0100 (MCO), 0101 (MCO2) and 0110 (COMP3)
"available on STM32G0B1xx and STM32G0C1xx sales types only", while 0011
(LSE) is every part's - and nothing in any TIM register says so, one
`TIM_TypeDef` serving every instance on every header. So
`tim_etrsel_has_mco()` states it (probed through `RCC_CFGR_MCO2SEL_Pos`,
the second clock output that same class has) and the wall is HSI16/64
through MCO at 250 kHz where the code exists and the LSE crystal at
32.768 kHz where it does not - 4 us a count against 30.5. The Stop
letters need only a clock that stops with the part and both serve; letter
h, which judges a 20 us `delay_us`, needs the 4 us quantum and SKIPS BY
NAME rather than measure its own tick.

The G071's RCC_CFGR MCOSEL and MCOPRE are **three bits** where the
G0B1's are four (the headers' own masks): one clock output, not two.

## On the STM32G031K8

`test_stm32_clock` claims 39 of its 41 verdicts on the Nucleo-G031K8
(DEV_ID 0x466, REV_ID 0x1003): the whole ladder, all four rates, the ADC
across them, the kernel, both Stops and the PLL rate in Range 2. The two
verdicts not claimed are letter `h`'s (`delay_us` at 20 us), for the
same reason as on the G071RB: RM0444 22.4.25's ETRSEL list gives code
0100 (MCO) to the G0B1/G0C1 sales types alone, so
`tim_etrsel_has_mco(2)` is false here, and the 4 us wall a 20 us delay
is judged on does not exist.

**THE WALL IS THE LSE CRYSTAL ON TIM2'S ETR** (code 0011, the one every
part has, 30.5 us a count), which this board runs. The suite PROBES the
ETR at boot - a counter with nothing on its ETR stands still in silence,
and every bounded wait that rode it would be unbounded - and finds it
alive; so letter `g`'s Stop witness is the crystal (TIM2 counted 14
counts = 427 us awake of a 292 ms Stop 1 at 64 MHz, and 258 = 7.9 ms of
the 293 ms Stop 1 and the 294 ms Stop 0 entered from low-power run),
and the RTC's sub-second counter is the scale every rate claim is judged
on, as on every board.

**THE CONSOLE IS LPUART1.** This part's USART2 is a BASIC instance with
no kernel-clock multiplexer (`usart_has_clock_select(2)` is false), so a
console on it would run on PCLK and its divisor would follow every switch
under test. LPUART1 has a multiplexer on every G0 (34.4.6) and reaches
the SAME two pads at AF6, so the console moves there and rides HSI16 as
it does elsewhere - 115200 baud carried the whole suite, the letter `v`
shape of `test_stm32_serial` in production use.

Switch durations: 64 -> 16 MHz 30 us, 16 -> 2 MHz in low-power run 122,
2 -> 64 MHz 427, 64 -> 2 MHz 213 (worst of 24 rounds); 72 switches round
the ladder with none refused, no wrong state and 0 bad bytes of 1152 on
the USART1 loop. **AND THE CRYSTAL SETTLES A READING AN RC WALL COULD
NOT**: at the 2 MHz low-power-run rung the SysTick ticker counts 502
ticks per 500 ms of the crystal wall where the other three rungs count
500 - the same rung read 508 against an LSI wall, so six of those eight
ticks were the LSI moving with the voltage regime and the remaining two
per 500 are the core's own (HSI16 under the low-power regulator), inside
the band the letter judges in.

## The core against the LSE, tracked (`LseTracker`)

**WHY.** On these boards the core is the HSI16 through the PLL (a
Nucleo-64's HSE is not fitted), and the HSI16 does not just sit off
nominal by its factory trim - IT WANDERS: measured against a far board's
crystal and this board's LSE over the same windows, +2600..+3300 ppm off
64 MHz, some 400 ppm between a second after boot and a minute later,
150 ppm between gapless runs a second apart, and +-150..300 ppm between
4 ms windows around the 250 ms mean ([usart.md](usart.md), "Against a
far board"). A rate measured once is no time base a minute later.

**WHAT THE CHAPTER OFFERS, USED OR DECLINED.** 5.2 draws the frequency
measurement with a timer's capture on an internal clock (figures 12 to
14):

| the offer | in `LseTracker` |
|---|---|
| TIM16's TI1 = LSE (TIM16_TISEL code 2, `RtcDomain::lse_tim16_ti1_code`) | USED: the crystal itself, whatever RTCSEL says |
| TIM14's TI1 = RTCCLK | DECLINED: the LSE only while RTCSEL says so, and RTCSEL is one-way ([rtc.md](rtc.md)) |
| TIM17 (HSI48 / 256, HSE / 32, MCO) | DECLINED: no LSE input |
| the capture prescaler ICPSC | USED at /8, its largest: 4096 captures a second instead of 32768, a 16-bit interval of 8 x TIMPCLK / 32768 counts (15625 at 64 MHz) under the counter's wrap |
| the input filter ICF | USED at 8 (six samples at fDTS / 8): an unfiltered capture of an internal clock line over-captures ([rtc.md](rtc.md)); refused at compile time under an 8 MHz timer clock, where the six samples outlast half an LSE period |
| the capture's DMA request (TIM16_CH1, DMAMUX table 55) | USED: a channel the program names copies every capture, CIRCULAR, into a ring of `entries` half-words - no CPU and no interrupt per capture, ever |
| an interrupt per capture | DECLINED: 4096 entries a second for what one request does |

The channel arms at `very_high` (design/dma.md's rule: a capture
register the channel does not empty in time is overwritten by the next,
CC1OF - it overruns like a receive ring), one request every 244 us.

**THE READ IS A WALK, AND IT RACES THE CHANNEL.** `hz(k)` walks back
from the channel's write position over k capture intervals, one 16-bit
subtraction and one add an entry, no division inside the loop, stopping
eight entries short of the head; the result is the timer clock over the
k x 244 us that ended when the walk began, believed only within five
per cent of the nominal clock `start()` was given. `hz_over(counts)` is
the rate over a stretch of timer counts that ended NOW (the intervals
covering it and two more, sixteen at least), `ppm_over(counts)` the same
against nominal. A walk with a modulo a step (a library division on this
core) was measured costing several capture periods and reading a torn
ring, 450..950 ppm out. The walk is thirteen Thumb instructions an entry
in the release listing (the 16-bit load, the subtraction, the add, the
wrap test, the count), the one 64-bit division after the loop, the
belief window computed once at `start()`: a walk of a whole 4096 ring
is some 1.3 ms at 64 MHz, of the 250 ms an action's divisors are taken
over a third of that.
`filled()` says how many intervals a walk can use: the captures so far
on the first lap, the whole ring less the guard once the channel's
completion flag has risen (nothing else clears it). `start()` refuses
until `RtcDomain::lse_ready()` - the crystal is the RTC domain's, behind
its own write gate - and owns Tim<16> and the channel until `stop()`.

**ITS ERROR, MEASURED.** Every capture difference is a multiple of 8
counts: the filter samples at fDTS / 8, so a capture lands on an 8-count
grid, a reading's grain at each end of its window. `hz_over(counts)` is
exact for its window's mean, and the window is whole intervals: it
starts 0.5 to 0.8 ms ahead of the stretch (the two intervals more, and
the interval in progress) and stops up to an interval short of it, and
the HSI16 wanders hundreds of ppm over such slivers - the 4 ms pieces of
one 40 ms window span 128 to 480 ppm. So a stretch converted at its
`hz_over` carries a fixed TIME of error whatever its length, measured
within 0.47 us over 90 stretches of 40 ms (every frame of each stamped
and fitted against the ring, a scratch build of `usart_peer`): -11.6 to
+8.0 ppm at 40 ms, and at 0.4 s the same 0.47 us is 1.2 ppm (25
stretches there left -1.0..+1.8 ppm once the stamps were taken out, the
report's whole-ppm truncation in it). The two-board letters'
agreement bounds are derived from that time ([usart.md](usart.md) and
docs/stm32f4/usart.md, "The rendezvous's bound").

**MEASURED** (the two users: `usart_peer` on DMA1 channel 2, ring 4096;
`test_stm32_serial`'s two-board set on DMA1 channel 4, ring 4096 - 256
on the STM32G031K8): this board's LSE and a far board's crystal (the
STM32F446RE's, through the ST-LINK's 8 MHz) time the same HSI16 window
alike to the two crystals' offset - three 0.4 s windows read +2830/+2956/
+2946 ppm by the far crystal and +2823/+2947/+2939 by the tracker, the
offset +6..+10 over 20 runs - and a far 1 Mbaud blast on this board's
ruler reads -2831 ppm against the tracker's +2832 over its window: 1 ppm
apart. A peer whose every divisor and edge comes from the tracked rate
reads -6..-9 ppm against the far crystal in 75 windows of 0.4 s (-16..+1
in 90 of 40 ms, the tracker's and the stamps' fixed time spread over a
tenth of the span), where one boot measurement read +164, +8 and +76 a
second apart.

## Not covered yet

Driver gaps:
- The other roots as SYSCLK: HSE (crystal, or the ST-LINK's MCO in
  bypass through the Nucleo's solder bridges), LSI, LSE, and HSI48
  (the G0B1/G0C1's USB clock, with its CRS); the PLL's P and Q
  outputs and its HSE input. LSE RUNS on this board and is measured
  (32703 Hz against the core - [rtc.md](rtc.md)); what is missing is
  only the path that would make it SYSCLK, and the day it is built the
  task must ASK `RtcDomain` for a running crystal rather than start one
  behind the RTC's back. The WeAct STM32G0B1CB board has an 8 MHz
  crystal fitted on PF0/PF1 ([../boards/weact-g0b1cb.md](../boards/weact-g0b1cb.md),
  `board::hse_hz`), and its applications run on the HSI16 like every
  other board's until the HSE root is built; that board is where the
  crystal's path would be measured.
- HPRE and PPRE other than 1 (a bus-dividing task, and `pclk_hz`
  becoming a real second rate); MCO2 and MCO on a pad; the CSS and
  LSECSS; the RCC interrupts; the AHB and IOP reset registers as verbs
  (the APB pair `apb1_reset`/`apb2_reset` exists and the drivers that
  need a reset pulse it - the timers, the LPTIM, the SPI, the I2C, the
  ADC, the DAC, the FDCAN - while the CRC pulses AHBRSTR itself and
  nothing resets a GPIO port); the sleep-mode clock enables (IOPSMENR
  and friends), which come out of reset all set and nothing here
  clears.
- The dynamic clock's switch for the timers (a `commit` that keeps
  periods across a PSC change is not promisable at the prescaler's
  granularity - refused, stated) and for the USART personalities
  without one (`SyncHost`, `IrdaLink`, `Smartcard` - refused); a
  power-manager AO that asks the bus AOs before a switch
  ([../design/clock.md](../design/clock.md), the caller picks the
  moment); what a rate COSTS in current (the meter question, the energy
  experiment's), the prefetch's share of it among them - at a rate with
  no wait state, where 3.3.5 gives it nothing to buy, the default is a
  current cost unmeasured.
- HSI16 trimming (RCC_ICSCR.HSITRIM). The scale to trim against is
  there - `LseTracker` above, and TIM16's capture of LSI or LSE through
  TISEL, no pad anywhere (5.2.16, [tim.md](tim.md)), with which the timer
  and RTC suites weigh the 32 kHz roots - but nothing writes the trim;
  born with its first user. A util concept for the tracker (an RC core
  and a 32 kHz crystal on another family) waits for that family's
  first user.
- A stretch's ends interpolated inside their capture intervals, in
  place of `hz_over`'s whole intervals: replayed over the 90 recorded
  40 ms stretches it took the error's spread from 3.6 to 2.5 ppm - the
  end still extrapolated across the interval in progress - where the
  0.4 s runs that need the precision already have it; born with a user
  whose stretches are short and must be exact.
- Low-power run that will not end. A switch out of low-power run waits
  for PWR_SR2.REGLPF to clear, bounded; when it never does, the way back
  and the landing (16 MHz in Range 2) are taken from where the part
  stands, the regulator still in low-power mode. RM0444 gives no
  sequence for a regulator that stays there, and no bench has seen it.
- A Stop entered other than through the sleep site's `arm()` (a
  program's own `Pwr::arm()` and WFI) is not seen by `rate_settled()`:
  the record reads settled through its wake, and a wait asked in the
  wake's handlers counts at the record's rate.

Implemented, not bench-verified: `FlashAccel`'s instruction-cache
setter and its flush (the cache is on from reset, and no suite turns it
or flushes it); the prefetch default on the STM32G071RB and the
STM32G031K8, whose suites have not run with it on (one run of each
board's suites, and of `bench_stm32`'s letter `f` for its gain, would
measure it); a `BasicTicker` program (the SysTick
platform) rescaling under a kernel - the ticker's `commit` is measured
as a user, the tick's lateness across a switch (under one tick, by
construction) is not; and, on the STM32G071RB and the STM32G031K8,
**`delay_us` at every rung** (letter `h`): judging a 20 us wait needs
the 4 us MCO wall, and those parts' ETRSEL has no MCO code, so the LSE
wall they fall back to carries every other letter and not that one.

The kernel-clock multiplexer is bench-driven for all four codes on
USART2 and on both LPUARTs ([usart.md](usart.md), [lpuart.md](lpuart.md)),
and CCIPR2's FDCAN field for its one reachable code
- including a console that keeps talking at 115200 while its own clock
moves under it. HSIKERON is written, read back and slept on; what it
COSTS in current is the meter question this stratum keeps deferring.
