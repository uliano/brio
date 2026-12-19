# Core stratum: Cortex-M (`cortexm/`)

`brio/cortexm/` is one of the directories under `brio/` that is neither
target-independent nor a target: what ARM designed into every Cortex-M
and every vendor ships unchanged, written once and included by each
Cortex-M family after its own device header. This page is for a reader
of a family's headers who meets an include from `cortexm/` and wants to
know what it holds, what stays per family, which cores it has been
proven on and the one rule for including it. The stratum has four
files; nothing in them knows a vendor, and a program never includes them
directly.

The cores it covers are the M0/M0+ of three families (the SAM C21, the
STM32G0 and the RP2040), the M4 of the STM32F4, the M33 of the STM32H5
and the M33 half of the RP2350: one programmer's model over the
ARMv6-M, ARMv7-M and ARMv8-M architectures.

## The five files

- **`cortexm/nvic.hpp`**: the NVIC and PRIMASK. `InterruptGuard` (the
  critical section every brio platform on these cores rides on), the
  global enable, disable and readback verbs, `in_handler()` (IPSR's
  exception number, zero in thread mode: the platforms' answer to the
  kernel's optional question), `Nvic` and `irq_priority_levels`.
  `Nvic::disable()` is off from the next instruction,
  `Nvic::enable_now()` lets a vector pending on the line run before the
  next instruction, and `Nvic::set_pending_now()` lets the vector it pends
  on an enabled line run before the next one, each by the DSB and ISB
  behind its NVIC store that Arm's memory-barrier guide for M-profile
  (DAI 0321A, 3.3, 4.5 and 4.6) gives as the architecture's requirement;
  `Nvic::enable()` and `Nvic::set_pending()` are the bare stores, for code
  that relies on nothing after them. The RP2350's Hazard3 half has no twin
  of the two barrier verbs (`Irq` in brio/rp2350/core_hazard3.hpp).
- **`cortexm/ticker.hpp`**: the SysTick timebase. `BasicTicker`, the
  kernel's ticker, whose `cycles()` composes a cycle count from five
  reads in `util/cycle_count.hpp`'s order (the tick count, the
  exception's pending bit, VAL, the pending bit and the tick count
  again), judged by its `ticker_consistent()` and composed by its
  `ticker_compose()`, the pending bit covering the window between the
  reload and the handler; with LOAD read for the period, some thirty
  Thumb instructions on an M0+ and no call. And `SysTickCounter`,
  SysTick as a bare cycle counter with no interrupt, for a program whose
  kernel timebase is elsewhere, such as the STM32G0's tickless LPTIM
  one. Both are `ClockUser`s whose `commit(hz)` reprograms the reload
  for a dynamic clock, a new LOAD and a restarted period with CTRL
  untouched by either, so the ticker loses the phase of the tick in
  progress: under a tick, late and never early. Both were measured at
  every rung of the STM32G0's ladder, the ticker holding 1000 Hz against
  the crystal at 64, 16 and 2 MHz.
- **`cortexm/delay.hpp`**: the microsecond busy-wait on SysTick's own
  counter. `delay_us`, `delay_rate` and `DelayRate` wait "at least" and
  never early, are capped below one SysTick period of one millisecond,
  and divide nothing at wait time: the arithmetic is folded for a
  static clock, and for a dynamic one selected by its rate index out of
  `delay_rates`, a per-rate table built at compile time over the clock's
  discrete-rate surface. It needs the counter running, never the
  interrupt, so it serves both writers of SysTick alike. A wait under a
  clock whose rate can move beneath it - a crystal's failure, or a clock
  round of a preempting dispatch - starts again at the new rate when the
  rate moves, and one asked while that clock's rate is not settled (a
  switch in progress, a Stop's wake before the rate is back) is refused
  (the next section). The SPI and I2C hosts of the STM32F4, the STM32G0
  and the STM32H5 bind their own waits - the select's setup, `unstick()`'s
  half bit - to the clock in `init(clock)`, through `delay_bound<Clock>`,
  a pointer to one function (`DelayBound`). Called to wait, it waits as
  above; called to judge (`delay_admits()`), it spends no time and answers
  whether a wait of that length would be served now, which is how a host
  refuses a request before it moves a pad. Those hosts' time-outs are
  another thing, counts of core cycles: a count made for a slow rate runs
  out early if the core speeds up under it, as it does when a crystal
  slower than the internal oscillator fails. `delay_fall_per_us<Clock>()`
  is the internal oscillator's cycles per microsecond, where the clock can
  fall to it, and a time-out counted at the larger of that and the rate in
  force lasts at least its time either way. What names no core of all this -
  `DelayRate`, `delay_rates`, `DelayBound`, `delay_fall_per_us()` - is in
  `util/delay_rate.hpp`, shared with the QingKe stratum's wait. The form
  that takes a `DelayRate` a caller stored is not
  watched (the same section, "What the stratum leaves alone").
- **`cortexm/dwt.hpp`**, for the cores that have it: the DWT's cycle
  counter, `CycleCounter`. CYCCNT is the free-running count of processor
  cycles that ARMv7-M and ARMv8-M main define and ARMv6-M has not; it is
  enabled by TRCENA and then CYCCNTENA, and only where each reads clear,
  because a probe may have set them and nothing promises it leaves
  them; the count is never written; `now()` is one load; the file is
  refused by `static_assert` below the M3. On the STM32F4, measured, it
  counts through a WFI whatever DBG_SLEEP holds (`stm32f4/dwt.hpp`).
- **`cortexm/schedule.hpp`**: the scheduling request of the preemptive
  kernel, Rubato ([design/kernel.md](../design/kernel.md), "Rubato"),
  and the place its scheduler runs. `request_scheduler()` pends PendSV
  (PENDSVSET, then DSB and ISB, so a request from thread mode is taken
  before the next instruction and one from a handler at the handler's
  exit); `scheduler_init()` puts PendSV at the lowest priority the core
  implements, below every peripheral line; `scheduler_exception<K>()`,
  the naked body a program binds to `PendSV_Handler`, builds a second
  exception frame and returns through it into `scheduler_thread<K>()`,
  which runs the kernel's `activate()` in thread mode with PendSV no
  longer active, so an interrupt's post preempts a dispatch at any
  depth; `scheduler_return()`, the body bound to `SVC_Handler`
  (`SVCall_Handler` on the SAM C21, whose crt names the core exceptions
  as its device header does), steps over the SVC's frame and returns
  into the real one. The two keep the kernel's entry and exit
  (`kernel/platform.hpp`): the thread-mode entry, still under PendSV's
  PRIMASK, reads the kernel's ceiling into the filler word PendSV
  pushed and stores 0 in its place, then unmasks and calls
  `activate(base)`, and passes the count of quiet posts it returns and
  the addresses of the ceiling and of the count to SVC in r0 to r2;
  SVC's handler, at priority 0 beside every peripheral line so that no
  handler enters it, puts `base` back, compares the count and, when it
  moved, pends PendSV again with a DSB behind the write, so that the
  return tail-chains into PendSV over the interrupted frame instead of
  nesting. By the release listings: PendSV's body thirteen
  instructions, fourteen on the Cortex-M4; the entry twelve, sixteen
  with the FPU's four, four of them still masked; SVC's eleven on the
  path that finds the count still, twelve on the Cortex-M4, and five
  more, two of them branches, on the path that pends.
  Because the addresses come in SVC's frame, which the core's own entry
  wrote, one SVC body serves every kernel, the two of a pair of cores
  included. The frames, the FPU's lazy context and EXC_RETURN's bits
  are the header's account.
  The assembly is the ARMv6-M subset, so one source serves the M0+, the
  M4 and the M33, and five platforms have run it: the STM32F4's
  Cortex-M4 (`stm32f4/platform.hpp`'s `Stm32f4RubatoPlatform`, measured
  on the Nucleo-F446RE, [../stm32f4/platform.md](../stm32f4/platform.md)),
  the STM32G0's Cortex-M0+ (`stm32g0/platform.hpp`'s
  `Stm32g0RubatoPlatform`, measured on the Nucleo-G0B1RE - PendSV at
  0xC0, the frames basic, a request under PRIMASK served at the unmask,
  [../stm32g0/platform.md](../stm32g0/platform.md)), the SAM C21's
  Cortex-M0+ (`samc21/platform.hpp`'s `SamRubatoPlatform`, measured on
  the SAMC21J18A: road 1 from an interrupt's last statement to the
  preempting dispatch's first in 251 cycles, the SVC vector bound by
  that crt's name `SVCall_Handler`, a PendSV pending at the idle's WFI
  ending it, [../samc21/platform.md](../samc21/platform.md)), the
  RP2040's (`rp2040/platform.hpp`'s `Rp2040RubatoPlatform`, one per
  core, each core pending and taking its own PendSV, the one vector
  table's entry bound to `rp2040/schedule.hpp`'s pair body when both
  cores run the kernel, measured on the WeAct RP2040: road 1 in 213
  cycles, a Rubato on each core preempting at once through that entry,
  [../rp2040/platform.md](../rp2040/platform.md)) and the RP2350's
  Cortex-M33 (`rp2350/platform.hpp`'s `Rp2350RubatoPlatform`, measured
  on the WeAct RP2350B: road 1 in 122 cycles with the pair body bound,
  a Rubato on each core through the one PendSV entry,
  [../rp2350/platform.md](../rp2350/platform.md)); the M33's cycle
  figures are its own, measured by `test_rp2350_platform`'s letter i
  ("The cost models" on that page), the Cortex-M4's table being no model
  for it (a load 1 cycle, BL and BX 2 each, PUSH and POP of N registers
  N and a POP into the PC N + 3, a not-taken branch folded after a 16-bit
  instruction). The ARMv8-M facts the
  M33 rests on are checked against the documents there: EXC_RETURN's
  security bits (ES, DCRS and S, all 1 in the Secure state the image
  runs in) are carried unchanged from the value PendSV entered with,
  MSPLIM is zeroed by that family's crt, and PRI_14's write lands on
  the core's four bits as 0xF0. The header's lazy FP context save
  assumes FPCCR.ASPEN and LSPEN at 1, the architecture's reset value;
  the RP2350's own register table gives both a reset value of 0, and the
  register read after the bootrom is 0xC000001C, both bits 1, the FP
  registers bit-exact across a preemption there - the measurement
  contradicts the table. One barrier in the PendSV and SVC bodies is
  the Cortex-M4's alone: erratum 838869 (the STM32F4's r0p1) wants a DSB
  before an exception return that follows a store, and both bodies
  carry it on that core and on no other (the device header's
  `__CORTEX_M`), the rule being no barrier where no erratum asks for
  one; the DSB behind the exit's PENDSVSET is the architecture's (an SCS
  write takes effect when it completes), on every core, on that path
  alone.

## A wait when the rate moves under it

A wait in progress can see the CPU's rate change under it; the clock
tells it, and it starts again. `delay_us(clock, us)` promises AT LEAST
`us` microseconds. It counts CPU cycles on SysTick's VAL at the clock's
rate, against the period SysTick's LOAD holds. On a clock fixed at
compile time nothing can move either under a wait. Under a dynamic
clock (docs/design/clock.md: a clock that moves between the rates of a
pack, each move a ROUND the program's power manager runs) two contexts
can:

- A crystal's failure. On the STM32F4, STM32G4 and STM32H5 the clock
  security system moves SYSCLK to the internal oscillator and raises the
  non-maskable interrupt. The clock's failure body records the rate the
  chip fell to and restarts the kernel tick there. The tick's commit
  (`cortexm/ticker.hpp`) writes a new LOAD and clears VAL. The
  non-maskable interrupt lands inside any wait: one in main context, one
  in a handler, one with interrupts masked.
- A clock round run by a higher-priority dispatch (one event handled by
  an active object, docs/design/kernel.md) over a wait in a lower one,
  under the preemptive kernel, Rubato. The STM32F4 and the STM32G0 have
  a Rubato platform; on the STM32G4 and the STM32H5 the failure is the
  one move under a wait, and the STM32G0, whose clock builds no HSE
  rate, has no failure to watch.

Either move would make the wait end EARLY, for two reasons. VAL cleared
under the wait reads as a whole period gone by. And on a fall to a
faster clock, such as a bare 8 MHz crystal falling to a 16 MHz RC
oscillator, the cycles still owed were counted at the slower rate.

So each of these four clocks counts every write of its RATE RECORD -
the rate it believes the core runs, which `hz()` and `rate_index()`
answer. It answers the count with `rate_changes()`. The wait reads this count at
each poll, and when it has moved the wait STARTS AGAIN in full: at the
rate then recorded and against the period LOAD then holds. That serves
at least the time asked after the move, whichever way the rate went.
The wait's entry reads the rate and LOAD between two reads of the count
and reads again while the count moved, so it always judges the request
on the rate and the period of one moment.

The count catches a move UNDER a wait. It cannot catch a wait that
BEGINS while the record names a rate the core is not running, because
nothing moves after the wait has read it. Two windows hold such a
record:

- A switch. It writes the record first, then parks SYSCLK on the
  internal oscillator and runs the new rate's sequence. A handler that
  waits during a switch in main context, or a dispatch that preempts a
  round, would count cycles at the new rate on a core still at another.
- A Stop's wake. A SLEEP SITE is the family's sleep driver
  (`stm32f4/sleep.hpp`, `stm32g0/sleep.hpp`, `stm32h5/sleep.hpp`;
  docs/design/power.md): its `arm()` prepares a sleep, the kernel's idle
  enters it, and its `disarm()` ends it. The chip wakes from a Stop on
  the internal oscillator (the STM32F4's 16 MHz HSI, the STM32H5's HSI
  or CSI, the STM32G0's HSISYS at the divider the rate left) with the
  record unchanged, and handlers - the one that woke the chip among them
  - run before the sleep site's `disarm()` calls the clock's
  `restore()`. A record at a
  bare 8 MHz crystal's rate on a core at 16 MHz would serve half the
  time asked. On the STM32G0 the wake keeps HSIDIV, the range and
  low-power run (RM0444 4.3.6), so a rate on HSISYS is the silicon's
  again at the wake; a rate not on HSISYS (the PLL's, and the HSE's,
  LSI's and LSE's were they built) is not, and its record alone is
  marked.

So each of the four clocks also answers `rate_settled()`: false from a
switch's first store to its return (the whole of `commit()`, and the
entries of `restore()` and `follow_failure()`; on the STM32F4, STM32G4 and
STM32H5 the whole of `init()` too, where the pack names a crystal's
rate). On the STM32F4, STM32G0
and STM32H5 it is false too, from the moment a sleep site's `arm()`
arms a Stop (it calls the clock's `stop_armed()`, which sets the clock's
STOP MARK) to the site's `disarm()` (which drops it), whenever SWS - the
system clock switch's status in RCC_CFGR - does not report the record's
source (the oscillator or PLL the recorded rate runs on). That covers
every wake under one arm: a handler that calls `restore()` after a
first wake puts the rate back, but the kernel may idle into the same
armed Stop again, and its wake leaves SYSCLK off the record once more.
The STM32G4 has no sleep site; its `stop_armed()` keeps a simpler mark,
unsettled until the next `restore()` and no SWS read, which a site born
on it must bring to the other three's form
([docs/stm32g4/clock.md](../stm32g4/clock.md), "Not covered yet"). The wait's entry reads it
inside the same consistent reading, and while it is false the wait
REFUSES: it answers false and spends no time, as for a request past the
cap. "Late, never early" holds for every wait the function serves; these
refusals are the waits it does not serve.

The cost and the bounds:

- The poll is 13 instructions a turn against the plain form's 11 in the
  Cortex-M4's release listing, and 15 cycles against 12 on the
  Cortex-M0+: a load, a compare and a branch more. The wait keeps the
  cycles still owed, not the cycles counted, so on the Cortex-M0+'s
  eight low registers the turn holds in registers. The entry's reading
  (the count, the two flags, the index, LOAD, the count again) costs 73
  to 80 cycles from the entry to the first VAL read, that read included,
  on the Cortex-M0+ (46 to 52 instructions, as the image's caller lets
  gcc drop the cap's test or keeps it), and 32 instructions before that
  read on the STM32F4 and the STM32H5 (30 on the STM32G4, whose
  `rate_settled()` reads two flags and no SWS). While a Stop's mark
  stands the reading adds a read of SWS - a call to
  `Rcc::sysclk_status()` where gcc keeps it out of line - and the
  compare with the recorded rate's source. The restart adds 7
  instructions, once per move.
- A wait the move cuts lasts at least the time asked and at most about
  twice it - the part served before the move, then the whole request
  again - plus each part's rounding up of the cycles per microsecond and
  the moving context's own time; a second move inside the same wait adds
  another request.
- The cap below one SysTick period is judged at the entry alone. A
  restart at a rate whose period the request no longer fits under is
  still served, and the 32-bit product still cannot wrap (65535 x 250).

What the stratum leaves alone:

- A clock fixed at compile time does not watch: its crystal's failure
  is a panic, and nothing else moves its rate.
- A dynamic clock that answers no `rate_changes()` does not watch
  either: its waits take the plain form. No dynamic clock of a Cortex-M
  family is one: the STM32F4's, STM32G0's, STM32G4's and STM32H5's
  count.
- A Stop entered other than through a sleep site's `arm()` is not seen:
  the record reads settled through its wake.
- A wait on a `DelayRate` (`delay_us(DelayRate, us)`, the form a caller
  uses with a rate it stored) is not watched: a crystal's failure or a
  preempting clock round inside it can end it early. It is the form for
  a caller whose rate cannot move under the wait - its users are the
  SAM C21's and the PL022's chip-select setup and the RP2040's I2C
  spin, each on a clock fixed at compile time - and the engine of the
  clock's own form. Any other caller calls the clock's form, and a
  driver under a dynamic clock binds it (`delay_bound()`, above): the
  STM32F4's, STM32G0's and STM32H5's SPI and I2C hosts.

What no software closes: the silicon moves SYSCLK before the handler's
first instruction. A poll the core completes between the two counts its
few cycles at the rate it left. That is one poll at most, against a
crystal's detection time that the wait does not count at all.

The core's offer, each piece used or declined:

- **SysTick's LOAD** (24 bits; PM0214 4.5.2, PM0264 4.4):
  used. It is read once at the entry and once at each restart, as the
  period the wrap is folded with. It is never written here, because
  SysTick's writer is its ticker.
- **SysTick's VAL** (PM0214 4.5.3): used, read only. A read has no side
  effect. A WRITE of any value clears the counter and COUNTFLAG, and the
  ticker's commit writes it, which is the move the wait must see.
- **SysTick's COUNTFLAG** (CTRL bit 16, PM0214 4.5.1): declined. A read of CTRL clears
  it, and it says only that the counter reached zero since the last
  read. It cannot tell a wrap from a VAL cleared by a commit, and the
  wait's single CTRL read, for ENABLE, already clears it.
- **SysTick's CALIB** (PM0214 4.5.4): declined. It holds a value fixed
  for the part's maximum HCLK, not the rate in force.
- **Leaving VAL alone in the failure's commit** (the period taken from
  LOAD at each wrap): declined. The kernel tick would run early after a
  fall to a faster clock, the wrap races the LOAD write, and the cycles
  owed at the old rate stay wrong.
- **The DWT's cycle counter, CYCCNT**: declined. It counts cycles, not
  time, so a fall to a faster clock still ends the wait early. It also
  needs DEMCR's TRCENA, which belongs to the debugger. It is absent on
  the M0 and the M0+, and optional in ARMv7-M (DWT_CTRL's NOCYCCNT
  says whether it is there).
- **The rate index alone as the watched value**: declined. A fall
  between two rates of the same index - twin 16 MHz entries, or the
  STM32F4's PLL fed by the HSI with its HSE still running - restarts
  the tick and clears VAL with the index unchanged.
- **Carrying the progress across the move**, scaling the cycles served
  to the new rate: declined. It saves at most one request's time once
  in a failure's life, and it needs a division at wait time.

The test of the loop under a staged move, and of the two refusals, is
`test/test_cortexm_delay` on the host. The tests of the silicon are
each clock's staged-fall letter (`test_stm32g4_clock`'s h,
`test_stm32h5_clock`'s i and `test_stm32f4_power`'s j); the STM32G0's
preempting round staged inside a wait under Rubato
(`test_stm32_rubato_clock`'s a); the refusal inside a switch, a
handler made pending from `commit()` (`test_stm32_clock`'s k,
`test_stm32g4_clock`'s i, `test_stm32h5_clock`'s j and
`test_stm32f4_power`'s k); and the refusal in a Stop's wake window, the
waking handler asking before the rate is back (`test_stm32_clock`'s l,
`test_stm32h5_clock`'s k and `test_stm32f4_power`'s l).

## Why the stratum exists

brio's naming rule factors a core stratum at the second ARM family,
never earlier. `samc21/` and `stm32g0/` carried these files as twins,
line for line: the first two until the STM32G0's bring-up, the third
until the STM32G0's fillers were done. Every extraction was gated by the
images: every SAM C21 and STM32G0 release image was byte-identical
before and after.

## What lives here, and what does not

Here: code that reads only CMSIS-Core symbols (`__get_PRIMASK`,
`NVIC_*`, `SysTick`, `IRQn_Type`, `__NVIC_PRIO_BITS`) and nothing of any
vendor header. Each family's `delay.hpp` keeps what was measured on its
silicon (the division's cost, the counter's resolution, which sleep
stops it) beside the include.

Not here, by design: the platform type (`SamPlatform`, `Stm32g0Platform`
and the others stay per family, because their idle hooks differ where
the families' sleep controllers differ, and the STM32G0's takes its
timebase as a template parameter), the clock, the pins, every
peripheral, the crt (vector names are the vendor's), the errata (SAM
erratum 1.8.13's `SysTickInterruptGuard` stays in `samc21/ticker.hpp`),
and the project-wide `Ticker` alias (each family's `ticker.hpp` states
its rate).

## Three architectures, one stratum

The STM32F4 stratum (Cortex-M4, ARMv7-M) includes the first three files
unchanged: SysTick, the NVIC's enable, pend and priority registers and
PRIMASK have the same programmer's model on ARMv7-M, and the files read
nothing else, which is why the stratum is named for the core family and
not for an architecture. What ARMv7-M adds (BASEPRI, the sixteen
priority levels, the FPU, the configurable faults) stays in `stm32f4/`,
unused by the cooperative kernel, until another ARMv7-M family proves
what is shared, by the rule this stratum was born under at the second
Cortex-M0+ family: an `armv7m/` would sit beside this one, holding what
ARMv7-M adds, as an `armv8m/` would for the M33s. The fourth file is the
one exception, and it is here on the same rule read the other way: the
DWT's cycle counter is what the M3, the M4, the M7 and the M33 share,
one unit and one programmer's model in ARMv7-M and ARMv8-M main alike,
so it is a file of the core family that two of its profiles carry and
the third refuses at compile time, not a thing one architecture adds.
The STM32F4 takes it through `stm32f4/dwt.hpp` and the STM32H5 through
`stm32h5/dwt.hpp`, each stating its family's facts (the counter runs on
HCLK, a Stop stops it).

The RP2350's Arm half (Cortex-M33, ARMv8-M) reaches two of the files
under a condition worth stating, because that chip is the one target
here with two processor architectures over one set of peripherals.
`brio/rp2350/core_m33.hpp`, the Arm branch of that stratum's single
architecture question, is the device header plus `cortexm/nvic.hpp`,
exactly as `samc21/nvic.hpp` and `stm32f4/nvic.hpp` are, and
`brio/rp2350/ticker.hpp` takes `cortexm/ticker.hpp`'s `BasicTicker` on
that half alone, writing the same surface over a different counter on
the other. What that family does not take is `cortexm/delay.hpp`: its
microsecond wait must be one implementation for both instruction sets,
so its ruler is a timer neither core owns. The M33's own extensions (the
MPU, the SAU and TrustZone, MSPLIM, the coprocessor ports, BASEPRI) are
untouched there for the reason BASEPRI is untouched on the M4.

The STM32H5 stratum (Cortex-M33, ARMv8-M Mainline) includes four of the
five files unchanged, through `stm32h5/nvic.hpp`, `ticker.hpp`, `delay.hpp`
and `dwt.hpp`, the ARMv8-M core reading the same SysTick, NVIC and
PRIMASK as the others (PM0264 4.2, 4.4). Of the M33's extensions it uses
one: an MPU region its instruction cache needs, programmed in
`stm32h5/icache.hpp` because the requirement is ST's flash's, not the
core's; TrustZone is disabled on its parts and untouched.

The guards of `nvic.hpp`, `ticker.hpp`, `delay.hpp` and `schedule.hpp` accept the M0,
M0+, M4 and M33 core headers; `dwt.hpp`'s accepts them too and refuses
the M0 and the M0+ by `static_assert`, the counter being absent there.

## The include-order contract

A cortexm header does not include a device header, since it cannot know
which, and it refuses to be included before one (`#error`): the CMSIS
core header it is written against is brought in by the device header,
after the device has declared its IRQn enumerators and priority width.
Each family's `nvic.hpp` and `ticker.hpp` is exactly that: the device
include, then the core file, then what is the family's own. Apps and
family drivers keep including the family's headers, never these
directly.

## Editor

`brio/cortexm/.clangd` parses these files against the SAM project's
database (the oldest of the users), so the CMSIS symbols resolve; every
other project that includes them compiles them with its own flags at
build time.
