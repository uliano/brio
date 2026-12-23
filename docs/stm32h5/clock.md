# Clock - RCC, the PLLs, the regulator scale, the flash latency and the instruction cache (STM32H5)

This document is for a programmer who needs an STM32H5 running at a
chosen rate, and peripherals clocked from the PLLs at rates of their own.
The clock task (a task, in brio, is a driver layer with state of its own
that a program names; this one is the type that states the rates) brings
the chip from whatever state it is in to the rates the program names, in
the order the manual requires: the flash's wait states raised, the system
parked on the HSI (the 64 MHz internal oscillator), every PLL stopped, the
regulator's voltage scale, the roots (a root is the oscillator that feeds
the system clock or a PLL: the HSI, the CSI - the 4 MHz internal one - or
the HSE, the crystal's), the PLLs, the switch, the wait states lowered,
the instruction cache. It is the one place the rates are stated: every
driver takes the clock as an argument and derives its divisors from
`Clock::hz`, or from the rate of the PLL output it runs on
([../design/clock.md](../design/clock.md) is the model). A static clock is
a type; a dynamic one, `DynamicClock`, is a pack of such types the program
switches between while it runs, with the drivers that depend on the rate
listed so that each is told of a change ("A dynamic clock", below).

The smallest use - the WeAct boards' line, which is their board file's
`board::Clock`, then the tag and `init()` first thing in `main()`:

```cpp
// PLL1 from the boards' 8 MHz crystal to 250 MHz.
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;

constexpr SysClock clock;
const bool clock_ok = SysClock::init();   // false: a root did not come up
```

`SysClock` names the rate as a type - PLL1 fed by the HSE (`pll_hse`),
250 MHz out of it, the HSE an 8 MHz root, a crystal by default
(`HseMode::bypass` and `bypass_digital` for a clock driven into
OSC_IN); PLL1's ratio, the voltage scale and the wait states are
computed from those arguments when the program is compiled. `clock` is
an empty tag object of that type, the argument every driver's
`init(clock, ...)` takes to read the rate. `init()` performs the
sequence and answers whether it took.

A **kernel clock** is the clock a peripheral's own logic runs on (the
rate an SPI's SCK or a USART's baud divides), chosen by a multiplexer in
the RCC and distinct from the bus clock its registers are read on. The
three PLLs have nine outputs: PLL1's P is the system clock, and the other
eight are kernel clocks some peripheral may select, with one exception -
PLL1's R, which nothing but the H543/H553's Ethernet takes. A **kernel
PLL**, on this page, is a PLL the type runs for the peripherals and not
for the system clock: PLL2 and PLL3 where the type asks for one of their
outputs, and PLL1 where the type asks for its Q or R and takes the system
clock from somewhere else.

Most programs need none of this. The SPIs and the I2Cs run on the HSI by
default, the USARTs and the timers on the bus clock, the USB on the HSI48.
A PLL output is worth asking for when a peripheral wants the crystal's
accuracy with the bus clock too fast for it (the USB without the CRS, an
I2C whose rate must not move with the temperature), when the HSI cannot
divide to the rate (an SCK above 32 MHz, an ADC at its 75 MHz ceiling), or
when a peripheral's rate must stay put while the system runs from the HSI.
A program that wants one names its rate in the type's fifth argument,
`PllOutputs`, and the driver that selects it is checked against that rate
when the program is compiled. Here PLL3's, because PLL1 cannot make 48 MHz
beside a 250 MHz system clock:

```cpp
// The board's line, and PLL3's Q output at 48 MHz from the same crystal
// for the USB device (an excerpt: the type alone).
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000,
                             brio::HseMode::crystal, brio::PllOutputs{.pll3_q = 48'000'000}>;
```

What decides correctness even there:

- **`init()` runs before any driver's own initialization.** A driver's
  divisor is computed from the rate the clock type claims, not read from
  the hardware, so a driver initialized while the chip still runs at its
  32 MHz reset rate is wrong by the ratio of the two rates, and nothing
  refuses it. A second `init()` later, of this type or another, asks for
  every driver to be set up again; it also turns off an oscillator the type
  does not use, the CSI an I2C had started for itself among them.
- **Its answer is read.** `false` means a root did not report ready or a
  readback did not agree: the tree is left where it stopped, and the
  program is not at the rate its type says.
- **The arguments say what the board has.** The HSE's rate and whether it
  is a crystal are board facts the compiler cannot check. Compile errors
  are: a rate outside the HSE's window, a PLL ratio with no exact solution,
  a rate above the 250 MHz ceiling, a PLL output outside its window at the
  system clock's voltage scale, a PLL3 output on a part without PLL3, and
  any rate but the reset state's on a part whose manual was not read.
- **A PLL output exists only where the type asks for it.** A driver that
  selects one the type does not run is refused: a compile error where the
  choice is a template argument, a false `init()` where it is a run-time
  argument (the I2C's and the ADC's). The plain `kernel_clock()` verbs of
  the LPTIM, the USART and the RNG are register accessors and check
  nothing: the peripheral then has no kernel clock, does nothing, and a
  bounded wait on it runs to its bound. The LPTIM's checked form is
  `kernel_clock<code>(clock)`, the RNG's `init<RngClock::pll1_q>(clock)`.
- **A Stop turns every PLL off.** A peripheral on a PLL output cannot wake
  the chip from a Stop, and has no kernel clock after one until the tree is
  put back ("A Stop", below).
- Every bus runs at the core's rate under this task, and the instruction
  cache is on after `init()` unless the program passes
  `brio::IcacheMode::off`.

## Documents of record

RM0481 Rev 6 ch. 11 (RCC: 11.4.2 the HSI and its divider, 11.4.5 the
PLLs, 11.4.8 the SYSCLK switch, 11.4.9 the clocks in Stop, 11.4.10 the
clock security system, 11.4.16 the enable delay, 11.8.1 to 11.8.15 the registers, PLL2's and PLL3's among
them, 11.8.40 to 11.8.44 the kernel-clock multiplexers), 10.7.1 and
10.11.5/10.11.6 (the regulator's Run
voltage scales), 7.3.4 and 7.11.1 (the flash's read latency, table 48,
and the prefetch), 7.3.3 and 7.3.9 (the read-only and OTP areas, which
must not be cached), ch. 8 (the instruction cache); DS14258 Rev 6
tables 20 (the four scales' ceilings), 21 (each peripheral's kernel-clock
ceiling by scale), 42 (the HSE), 45 and 46 (the HSI and the CSI), 48 and
49 (the PLLs' windows and lock times); ES0565 Rev 9 2.2.1, 2.2.3, 2.2.9,
2.2.17, 2.2.18, 2.2.25, 2.2.27 and 2.11.5 (below); for the STM32H523,
DS14540 Rev 3 (tables 19, 20, 40, 43, 44, 46 and 47, the same figures as
DS14258's) and ES0621 Rev 3 (below); PM0264 Rev 8 4.5.9 to 4.5.19
(the MPU the cache's region needs). Drivers: `stm32h5/clock.hpp` (`Rcc`,
`Clock<source, hz, hse_hz, hse_mode, plls>`, `PllOutputs`, `apb_hz`,
`pll_output_hz`, `Rates`, `DynamicClock`, `LseRuler`),
`stm32h5/pwr.hpp` (`Pwr`, `VoltageScale`), `stm32h5/flash.hpp`
(`FlashLatency` and the device signature: `DeviceUid`,
`flash_size_kbytes`, `package_register`, `DeviceIdcode`),
`stm32h5/icache.hpp` (`Icache`, `IcacheMode`). The family fixtures are
`test/family_stm32h5/clock.cpp` (compiled for every H5 device header,
no hardware) with the negatives - files that must fail to compile - that
refuse a rate above the ceiling, a rate on a class whose manual was not
read, an unreachable PLL1 ratio, an HSE root without its rate or outside
its window, an HSI rate the divider cannot make, PLL outputs with no
exact ratio together, a PLL output outside its window, a PLL3 output on
the H543/H553, a PLL on the HSE without the HSE's rate, another root for
PLL1 while it runs the system clock and a PLL output on a class whose
manual was not read (`neg/clock_*.cpp`); `test/family_stm32h5/clock_dynamic.cpp`
compiles a `DynamicClock`'s verbs and its users' on every header whose
manual was read (all but the H503 and the H5Ex/H5Fx, which refuse every
rate above the reset state), `clock_dynamic_program.cpp` the complete
program below on the same headers, and `power_round.cpp` a one-rate pack
under the power manager on every header, beside the negatives that refuse
an empty pack, one of seventeen rates, `F_CPU` defined, each pack rule
below, a free switch, a forged key, a rate or a position the pack does not
hold, a user the clock does not list and each driver that refuses a
dynamic clock (`neg/clock_dynamic_*.cpp`,
`neg/*_not_listed_by_the_dynamic_clock.cpp`, `neg/*_on_a_dynamic_clock.cpp`).
The reference suites are
`test_stm32h5_platform`, letters e (the tree as the registers hold it),
f (every root's rate against the LSE crystal), i (the cache) and m (the
cost of a change of voltage scale), and `test_stm32h5_pll`, letters a to
i (the PLLs' outputs: their registers, each output's rate but PLL1's R's
through a peripheral, their roots, a Stop and the way back, the cost, the
first milliseconds), and for the dynamic clock `test_stm32h5_clock` (the
ladder, PLL2 and PLL3 through the switches, the users at every rate, a
refused round, a Stop at every rate, the cost, a kernel PLL brought back
by a round and by `restore()`)
and `test_stm32h5_round` (the clock round's cost and its races). A suite
is a test program driven over the console, a letter one of its tests ([README.md](README.md), "Build").

## What the silicon does

**One SYSCLK, every bus at its rate.** SYSCLK is the HSI through its
divider, the CSI (4 MHz), the HSE (a crystal or an external clock of
4..50 MHz) or PLL1's P output; below it the AHB prescaler and three APB
prescalers, and an enable bit per peripheral that gates its bus clock.
"The maximum frequency of the AHB and APB domains is 250 MHz" (11.4),
the core's own ceiling, so the task keeps every prescaler at 1 and
`Clock::hz` is HCLK and every PCLK at once; `apb_hz(clock, bus)` exists
for the drivers' surface and answers `hz`.

**The reset state is 32 MHz, not 64.** Out of reset RCC_CR reads
0x0000002B on both STM32H562 bench chips: the HSI on and ready, HSIDIV = /2, so
SYSCLK is 32 MHz, as 11.4 says ("configured at 32 MHz"); FLASH_ACR
reads 0x13 (three wait states, WRHIGHFREQ 01) and the regulator is at
VOS3. RM0481 7.3.4's prose says the flash is clocked after power-on "by
the 64 MHz high-speed internal oscillator" with three wait states; the
register, and the rate letter f measures at that setting (32 MHz within
the HSI's tolerance), say 32 - the prose describes the undivided
oscillator, not the clock the system runs on.

**The way to a rate**, which `init()` follows from any state, not only
from reset (the steps and their reasons are `stm32h5/clock.hpp`'s
header comment): the flash latency raised to five wait states, enough
for every rate at every scale; the HSI on and SYSCLK switched to it,
because PLL1 cannot be stopped while it is SYSCLK and HSIDIV is ignored
while the HSI feeds a running PLL; every PLL off, PLL2 and PLL3 too,
whatever the type asks for (a PLL's root is written only while all three
are off), and the configuration of each PLL the type does not run
cleared; HSIDIV; the voltage scale; the roots the type uses, the HSE or
the CSI; each PLL the type runs configured while off, then all started
together; the prescalers at 1 and the switch, SWS read back; the latency
lowered to the target's band; the unused oscillators off; the instruction
cache. Parked on the HSI, at 64 MHz at most and with the wait states at
their maximum, the system is in a state both voltage scales and every
latency allow, so the scale may move either way there. The rest follows
the order a rising rate needs: the scale, then the roots, the PLLs and the
switch, and the wait states lowered last.

**Two voltage scales by default, four on request.** The regulator has four Run scales, VOS3
(reset, up to 100 MHz), VOS2 (150 MHz), VOS1 (200 MHz) and VOS0 (250
MHz), DS14258 table 20. ES0565 2.2.18: on
silicon revisions A and Z a flash read at VOS1 or VOS2 may fail with an
ECC double error and an NMI, and the change from VOS3 to VOS0 is to run
from SRAM. The bench chips are revision X, which the erratum does not
concern, but the stratum compiles for every revision and cannot know at
compile time which it will meet, so by default it takes the workaround on
every part: **VOS3 up to 100 MHz, VOS0 above, never VOS1 or VOS2**, and the
change of scale runs from SRAM (`.ram_text`, copied with `.data`) with
interrupts masked, since the vector table and every handler are in
flash. The price: a rate between 100 and 200 MHz runs at VOS0's higher
core voltage, and the change masks interrupts while the supply settles
(measured below). ES0621, the STM32H523/H533's errata, has no such
item; the default is the same there.

A program that wants the lower voltage asks for it in the clock's type:

```cpp
using SysClock = brio::FourScaleClock<brio::ClockSource::pll_hse, 200'000'000, 8'000'000>;   // VOS1
```

`FourScaleClock` is `Clock` with `RunScales::four`: VOS3 to 100 MHz, VOS2
to 150, VOS1 to 200, VOS0 to 250, each with its own column of table 48. It
stands wherever a `Clock` does, a `DynamicClock`'s pack included, beside
rates of the default kind. The chip's revision is read when the scale is
asked for (`Pwr::middle_scales_allowed()`): on revision A or Z of the
STM32H562, H563 or H573 `init()` answers false, and a switch `failed` with
the clock back at the rate it left, before anything is written to the
regulator. On the H543/H553, whose errata sheet was not read, it does not
compile. No scale lies below VOS3: a rate under 100 MHz has no lower
voltage to win.

**The wait states follow table 48** in its VOS3 and VOS0 columns: at
VOS3 one wait state per 20 MHz (0 up to 20 MHz, 4 up to 100), at VOS0
0 up to 42, 1 up to 84, 2 up to 126, 3 up to 168, 4 up to 210 and 5 up
to 250 - six flash clock cycles a read at the ceiling. WRHIGHFREQ, the
programming delay, follows the latency in the same table (00 for 0 and
1 wait state, 01 for 2 and 3, 10 for 4 and 5) and is written with it.
The prefetch is on wherever there is a wait state, the one condition
7.3.4 sets on it. One floor sits over the table: a rate whose source is
not the HSI keeps at least the wait states the HSI after the type's
HSIDIV needs at VOS3 - 1 for 32 MHz - because a Stop's wake (11.4.9; the
regulator back at VOS3, 10.5.2) and the clock security system (11.4.10)
put the core on the HSI with FLASH_ACR as it was. So the 8 MHz crystal,
the CSI's 4 MHz and any PLL rate of 20 MHz or less run with 1 wait state,
not 0 (`Clock::wait_states`; `regime` keeps the table's figure). A wake on
the CSI (STOPWUCK) needs less.

**The three PLLs are one design** (11.4.5): the same windows, the same
register layout (RCC_PLLxCFGR for the root, M, the ranges and the three
output enables; RCC_PLLxDIVR for N and the three dividers), each with a
root of its own - the HSI after its divider (so 32 MHz under every type but
an `hsi` one, and 64, 32, 16 or 8 MHz under that), the CSI or the HSE. Four
rules of the register description shape the code:

- A PLL's M, ranges, N and dividers take a write only while that PLL is off
  and unlocked.
- A PLL's root (PLLxSRC) takes one only while **all three** are off (11.8.7
  to 11.8.9). So `init()` stops every PLL before it configures any.
- A PLL nobody uses is to have M = 0, no root and its R divider at 0, "to
  save power". `init()` clears each PLL the type does not run, PLL1 as well
  as PLL2 and PLL3 and whatever an earlier type left there, and writes 0 in
  the R divider of a PLL that runs without its R.
- PLL1's P output divides by even factors only (the register's "odd values"
  are even divisions, 11.8.10); every other output by 1 to 128.

Every output lies in 1 to 250 MHz at VOS0 and 1 to 100 MHz at VOS3 on the
wide VCO, 1.17 to 210 and 1.17 to 88 MHz on the medium one (DS14258 tables
48 and 49; the figures are the STM32H562's and H563's, and the type
enforces them on every RM0481 class - "Not covered yet"). PLL3 does not
exist on the H543/H553 (11.4.5's note a), whose kernel fields name a PLL2
output at PLL3's code where they have one (USBSEL's PLL2 Q,
I2C1SEL..I2C3SEL's and I3C1SEL/I3C2SEL's PLL2 R).

**The ratios are searched, never written.** A program names rates, and the
task finds each PLL's M, N and dividers when the program is compiled: one
VCO that is a multiple of every output the PLL runs, reached from its root
by integers. For PLL1 under a `pll_*` source the system clock is one of
those outputs.

- The reference (the root over M, 1..63) is in 2..16 MHz for the wide VCO
  (128..560 MHz), which is tried first, the smallest M first; DIVN 4..512.
- For that M the lowest VCO that serves every output is taken; if none does,
  the next M is tried.
- Only where the wide range has no ratio, the medium VCO is tried (a
  reference of 1..2 MHz, 150..420 MHz), its lower output ceilings checked at
  the scale the system clock runs at.
- Integer mode only, an exact ratio or a compile error with the rule in its
  message.

250 MHz from 8 MHz is M = 2, N = 125, P = 2: a 4 MHz reference, a 500 MHz
VCO; from the HSI at 32 MHz, M = 8 and the same N. 250 MHz of system clock
and 48 MHz on PLL1's Q share no VCO in 128..560 MHz (their least common
multiple is 6 GHz), so the USB's 48 MHz is PLL3's, or PLL1's beside a
system clock of 240 MHz (a 480 MHz VCO, P / 2, Q / 10). From an 8 MHz
crystal 48 MHz alone is a 144 MHz VCO.

11.4.5 recommends the smaller VCO range "to reduce the power consumption",
and the search does not follow it. The medium VCO takes a reference of
1..2 MHz alone and its outputs stop at 210 MHz, and the data sheet gives it
little advantage at one frequency: typically 325 uA in all (VDD and VCORE)
at 150 MHz and 725 at 420 (table 49), against the wide VCO's 325 at 128 and
960 at 560 (table 48). What both tables show the current follow is the
VCO's frequency, and the lowest VCO of the chosen reference is what the
search takes.

**Each PLL's root** is the system clock's by default and may be named,
with one exception: PLL1's may not while PLL1 runs the system clock, whose
source names it already. PLL3 on the crystal while the system runs on the
HSI keeps the HSE on for PLL3 alone (`hse_runs`), and PLL2 on the CSI keeps
the CSI on (`csi_runs`).

**Where the outputs go.** RCC_CCIPR1 to RCC_CCIPR5 (11.8.40 to 11.8.44),
the fields that name a PLL output, read against the register description
field by field; each driver of this stratum offers every PLL code of its
field but the ones an erratum forbids (the table says which), and the
drivers' pages say how a program selects it:

| field | PLL codes | driver here | kernel ceiling (DS14258 table 21, VOS0 / VOS3) |
|---|---|---|---|
| USART1SEL..USART10SEL, USART11SEL, UART12SEL, LPUART1SEL (CCIPR1..3) | 001 PLL2 Q, 010 PLL3 Q (11.8.40 calls it reserved on the H543/H553 for USART1, 2, 3, 6 and UART4, 5, 7, 8 and says nothing for the others; it cannot run there, the part having no PLL3) | `Uart`, `LpUart` ([usart.md](usart.md)) | 250 / 100 MHz |
| LPTIM1SEL..LPTIM6SEL (CCIPR2) | 001 PLL2 P, 010 PLL3 R (LPTIM1, LPTIM2: reserved on the H543/H553) | `Lptim<n>` ([lptim.md](lptim.md)); PLL2 P refused (ES0565 2.11.5) | 250 / 100 MHz |
| SPI1SEL..SPI3SEL (CCIPR3) | 000 PLL1 Q (the reset value), 001 PLL2 P, 010 PLL3 P (reserved on the H543/H553) | `SpiHost`, `SpiClient` ([spi.md](spi.md)) | 125 / 50 MHz |
| SPI4SEL..SPI6SEL (CCIPR3) | 001 PLL2 Q, 010 PLL3 Q (SPI4: reserved on the H543/H553) | `SpiHost`, `SpiClient` | 125 / 50 MHz |
| I2C1SEL..I2C4SEL (CCIPR4) | 01 PLL3 R (I2C1..I2C3: PLL2 R on the H543/H553, which have no I2C4) | `I2cHost`, `I2cClient` ([i2c.md](i2c.md)) | 250 / 100 MHz |
| USBSEL (CCIPR4) | 01 PLL1 Q, 10 PLL3 Q (PLL2 Q on the H543/H553) | `Usb` ([usb.md](usb.md)) | 50 MHz at every scale |
| ADCDACSEL (CCIPR5) | 010 PLL2 R | `AdcCommon`, `Adc<n>` ([adc.md](adc.md)); the DAC refuses it (ES0565 2.2.31, [dac.md](dac.md)) | 125 / 50 MHz (the converter's clock, 75 MHz by table 95) |
| RNGSEL (CCIPR5) | 01 PLL1 Q | `Rng` ([rng.md](rng.md)) | 50 MHz; the driver takes 48 MHz or less (table 360's note 3, its CLKDIV 0), and 48 MHz alone is the rate 36.6.2 validates |

The H543/H553 have no SPI5, SPI6 and LPTIM3 to LPTIM6, and their fields are
absent there.

The fields with no driver here keep their PLL codes unoffered: OCTOSPI1SEL
(PLL1 Q, PLL2 R), SDMMC1SEL/SDMMC2SEL (PLL1 Q, PLL2 R), I3C1SEL/I3C2SEL
(PLL3 R, PLL2 R on the H543/H553), SAI1SEL/SAI2SEL (PLL1 Q, PLL2 P,
PLL3 P), FDCANSEL (PLL1 Q, PLL2 Q), PLAY1SEL (PLL2 P), and on the
H543/H553 alone ETHCLKSEL (PLL1 Q) and ETHPTPCLKSEL (PLL1 R, PLL1 Q,
PLL2 P). ETHPTPCLKSEL is the one field that takes PLL1's R: on every other
part the task runs that output on request and nothing can select it, which
is accepted and buys nothing.

Who checks the ceilings: the Clock type holds every output to the PLL's
own window at the scale, which is at or below most ceilings of the table.
Four are lower than that window. The SPI's 125 MHz (50 at VOS3), the USB's
(exactly 48 MHz) and the RNG's 48 MHz are checked by their drivers at
compile time; the ADC's is checked by its clock configuration
([adc.md](adc.md)).

**The instruction cache is part of the offer**, and it carries a
requirement of its own. The 8-Kbyte, two-way cache sits on the code bus
and caches every cacheable read of the code region, the flash included
(8.4.6); with the MPU off the whole region is cacheable. RM0481 7.3.3
asks for the OTP and read-only areas (0x08FFF000..0x08FFFFFF, where the
unique ID, the flash size and the package code are) to be made
non-cacheable through the MPU, and the bench shows why: with the cache
on and no MPU region, a CPU load of the unique ID is a precise bus
fault (CFSR 0x8200), escalated to a HardFault. So `Icache::enable()`
first gives that 4-Kbyte window an MPU region of its own (Normal,
non-cacheable, never executed; the MPU's last region and attribute
index 7) and switches the MPU on with the default memory map behind it,
then enables the cache once BUSYF reads 0. A program that programs the
MPU itself keeps region 7 and attribute index 7 as `Icache::enable()`
left them, or the next cached read of the window faults. The chapter's other step,
"invalidate before enabling", is unnecessary and in fact inert: the
cache invalidates itself at reset and whenever EN is cleared, so a
disabled cache is empty, and CACHEINV written while EN is 0 starts
nothing - measured, neither BUSYF nor BSYENDF rises.

The silicon's offer, each item used or declined:

| feature | | why |
|---|---|---|
| the HSI with its divider (8, 16, 32, 64 MHz) | used | the `hsi` source, and the root of any PLL: at 32 MHz, or at the `hsi` source's own rate beside one |
| the CSI | used | the `csi` and `pll_csi` sources, and the root of any PLL |
| the HSE, crystal and both bypass kinds | used | `HseMode`; the boards' 8 MHz crystal |
| PLL1, integer mode, P output | used | the `pll_*` roots |
| PLL1's Q and R outputs, PLL2 and PLL3 (P, Q, R), integer mode | used | `PllOutputs`: the kernel clocks of the SPI, I2C, USART/LPUART, LPTIM, ADC, RNG and USB drivers (the table above); each PLL on the system's root or one named |
| the PLLs' fractional mode | not built | a gap with its reason, below ("Not covered yet") |
| the medium VCO range | used where the wide range has no ratio | the search tries the wide range first (why, above); table 49's lower output ceilings judged |
| the HSI48 and the CRS | used by the drivers that need them | `Rcc::hsi48_enable()`, started by the RNG and the USB device and stopped by neither's `release()` (a program that wants it off calls `Rcc::hsi48_enable(false)` with both released); the CRS trims it to the USB host's frames ([crs.md](crs.md), [usb.md](usb.md)); not the clock task's, since no SYSCLK root is the HSI48 |
| the AHB and APB prescalers | declined (kept at 1) | every bus is rated for 250 MHz; a divided bus would only slow a peripheral |
| the TIMPRE timer-clock doubling | declined (left at its reset value, 0) | with TIMPRE clear and every APB prescaler at 1 the timers' kernel clock is HCLK (RCC_CFGR1, 11.8.5); a timer clock above the bus clock is a timer driver's question, not the system clock's |
| the four voltage scales | VOS3 and VOS0 by default, VOS1 and VOS2 on request | ES0565 2.2.18 on revisions A and Z, above |
| the flash prefetch | used | on from one wait state, 7.3.4's rule; its effect is measured below |
| the instruction cache | used, on by default | measured below; `IcacheMode::off` leaves it off |
| the cache's direct-mapped mode | offered (`Icache::two_way(false)`), not used | lower power, lower hit rate (8.5); a program's choice |
| the cache's hit and miss monitors | used by the suite | `Icache::monitors_start()`, `hits()`, `misses()` |
| the cache's address remapping | declined | it serves external memories (OCTOSPI, FMC), out of this stratum |
| the clock security system on the HSE | offered | `Rcc::css_arm()` (HSECSSON clears only by a reset or a Standby, 11.4.10); `Clock::failure_isr<P>()`, the NMI handler's body, answers the fall to the HSI (or the CSI, by STOPWUCK) with a clock fault, `CrystalFaultPanic<P>` by default - a fixed clock cannot follow a new rate; `DynamicClock::failure_isr()` records the fall and `follow_failure()` moves every user to the pack's HSI rate ("A dynamic clock", below) |
| the AHB prescaler as a ladder of rates | declined | every bus and timer would move with HCLK - a switch with all its users anyway - while the scale and the latency stayed SYSCLK's; each rate of a pack runs at its own |
| parking on the HSE instead of the HSI | declined | the HSE may be the root that is dead or still starting; the HSI is on at every wake and at reset, and a park on it waits for nothing that can fail |
| PLL1's P changed with the VCO running | declined | 11.4.5 forbids it: PLLxP is among the parameters that "cannot be changed once the PLL is enabled" |
| FRACN changed on the fly | declined | the PLLs run in integer mode (the fractional mode is a gap, "Not covered yet"); a FRACN step moves a rate by parts per thousand at most, no ladder of rates |
| the CSI as a low rate | offered | a `csi` or `pll_csi` rate may stand in a pack (compiled, `clock_dynamic.cpp`; no suite runs one); the switch starts and stops the CSI as it does the HSE |
| the PLL-ready interrupt | declined | the switch runs whole in one dispatch of the power manager, and PLL1's lock takes 43 to 45 us (letter h of the PLL suite); an interrupt would split the switch over two dispatches for no core time saved worth the state, so the wait is polled and bounded. Its flags, set at each lock while the enable bits are set, are a suite's count of locks (`Rcc::lock_flags_watch()`, the RCC's line left off) |
| MCO1/MCO2 | declined | an output for a scope; the suite measures against the LSE instead |
| the LSE | used by `LseRuler` (the core clock counted against it, a suite's instrument) | `Rcc::lse_enable(LseDrive)`, never the lowest drive (ES0565 2.2.17); the RTC's clock is the RTC chapter's |
| SysTick's external clock (HCLK/8, LSI, LSE) | used by `LseRuler` only | the instrument borrows SysTick; the kernel's SysTick counts HCLK |
| the DCACHE | declined | it caches the external memory interfaces alone (FMC, OCTOSPI) |
| the clocks of a Stop: STOPWUCK, STOPKERWUCK, HSIKERON, CSIKERON (11.4.9, tables 119 and 120) | offered | `Rcc::stop_wake_on_csi()`, `stop_kernel_wake_on_csi()`, `hsi_on_in_stop()`, `csi_on_in_stop()`; what a Stop turns off and what comes back is [pwr.md](pwr.md)'s table |

Errata, each with what the code does about it: 2.2.3 (the HSE does not
oscillate with a crystal, revision A only: `init()` answers false at the
HSE's ready wait); 2.2.17 (the lowest LSE drive is not functional:
`LseDrive` has no such member); 2.2.18 (above); 2.2.25 (the LSE's
analog bypass may not work: no verb offers it); 2.2.27 (PLL1PEN is not
protected while PLL1 is SYSCLK: PLL1's configuration is written only
while PLL1 is off, and with PLL1PEN set whenever PLL1 is to run the
system clock; the switch writes it with SYSCLK parked on the HSI);
2.2.9 (in VOS0 or VOS1 the flash's zero-wait-state ceiling falls to 32
MHz during a read-while-write: no switch writes the flash, and the
clock raises no wait state for a write a program makes to one bank while
it runs from the other); 2.11.5 (an
LPTIM on PLL2's P output receives no kernel clock: `LptimClock` has no
such member); 2.2.1 (the LSE may be
disturbed while PC13 toggles on the LQFP packages: the suite's rate
letter is run with the boards' key untouched). On the STM32H523 the same
items are ES0621's 2.2.1, 2.2.8 (the LSE drive), 2.2.11 (the LSE bypass),
2.2.13 (PLL1PEN) and 2.10.4 (the LPTIM on PLL2's P); ES0621 has no
counterpart of ES0565 2.2.3 (a revision-A HSE that does not oscillate),
nor of 2.2.9 or 2.2.18.

## Types and verbs

- `Clock<source, hz, hse_hz = 0, hse_mode = crystal, plls = PllOutputs{}>`
  - `hz`, `hclk_hz`, `pclk1_hz`, `pclk2_hz`, `pclk3_hz` (all `hz`),
  `is_static`, `source`, `uses_hse`, `uses_csi`, `uses_pll`, `hsidiv`,
  `root_hz`, `pll` (PLL1's searched ratio), `pll_source`, `regime` (scale
  and wait states, table 48's), `wait_states` (the ones written: the
  regime's, never under the HSI's floor), `sysclk_source`, `init(IcacheMode = on)`, `restore()`
  (the same tree put back after a Stop: what `init()` does, with the
  instruction cache left alone and the CSI a program had started brought
  back instead of turned off); for the
  PLLs' outputs `plls`, `pll1_p_hz` .. `pll3_r_hz` (each output's rate, 0
  where the type does not run it), `pll1_config`, `pll2_config`,
  `pll3_config` (the searched configurations; `pll1_config` only where
  PLL1 also runs Q or R, its P-only ratio being `pll`), `pll1_root` ..
  `pll3_root`, `pll_root(i)`, `pll1_runs` .. `pll3_runs`,
  `requests_plls`, `hse_runs` and `csi_runs` (the oscillators the task
  keeps on), `hse_clock_hz`, `kernel_pll_ready_bits` and
  `kernel_plls_running()` (every kernel PLL of the type - PLL1 only where
  it is not the system clock's - locked now: one load of RCC_CR).
  `ClockSource::hsi | csi | hse | pll_hsi | pll_csi | pll_hse`,
  `HseMode::crystal | bypass | bypass_digital`.
- `Rates<R0, R1, ...>` - the pack of rates a `DynamicClock` may run at,
  each a static `Clock`, R0 the boot rate.
- `DynamicClock<Rates<...>, Users...>` - `is_static == false`.
  - The pack's constants (rules a and b, "What the switch holds still
    decides the pack", above): `hsidiv`, `hse_runs`, `csi_runs`,
    `hse_clock_hz`, `pll2_runs`, `pll3_runs`, `pll1_p_hz` .. `pll1_r_hz`
    (0: PLL1's outputs move or do not run), `pll2_p_hz` .. `pll3_r_hz`,
    `pll2_config`, `pll3_config`, `pll1_root` .. `pll3_root`,
    `pll_root(i)`, `pll1_idle_src` (the code PLL1SRC keeps),
    `kernel_pll_ready_bits`, `kernel_plls_running()`, `lists<U>`.
  - The rate in force: `hz()`, `hclk_hz()`, `pclk1_hz()` .. `pclk3_hz()`,
    `regime()`, `rate_index()`.
  - The rates by position, in the pack's order: `rate_count`,
    `rate_hz(i)`, `rate_source(i)`, `rate_regime(i)`, `rate_wait_states(i)`,
    `rate_from_crystal(i)`, `index_of(hz)` (of a crystal's rate and its HSI
    twin, the crystal's: [the design's
    rule](../design/clock.md#a-rate-named-by-its-frequency)),
    `index_of<Rate>()`, `can_run_at(hz)`, `rates_named_by_hz()`.
  - The boot: `init(IcacheMode)` (the boot rate, its own `init()`),
    `init(hz)` and `init<hz>()` (another rate to start at).
  - The switch: `state()`, `run_begins()`, the keyed `set(RateKey, hz)` and
    `set_index(RateKey, i)` that the power manager's round calls (a
    `RateChange`: `done`, `busy` with nothing moved, `refused`, `failed`
    with the rate it left back, or, if the way back fails too, landed on
    the pack's HSI rate - which the pack must name wherever the switch is
    compiled, `commit()`'s static_assert), `switching()`. A crystal's
    failure inside a start, a switch or a `restore()` ends on the HSI
    ("After a crystal's failure", below).
  - The failure: `fallback_index()` (the pack's first `hsi` rate),
    `failure_isr()` (the NMI's body: the fall recorded, the tick reloaded)
    and `follow_failure()` (the forced commit, main context);
    `rate_changes()`, the count of the rate record's writes, by which a
    `delay_us()` that a move cuts starts again at the new rate, and
    `rate_settled()`, false while a switch runs and, from a Stop the
    sleep site arms (`stop_armed()`, its call) to the site's `disarm()`,
    whenever SYSCLK is off the source of the recorded rate - every wake
    under the arm - while which a `delay_us()` is refused ([the Cortex-M
    stratum page](../cortexm/README.md), "A wait when the rate moves
    under it").
  - The sleep: `restore()` (nothing written after a Sleep, the rate in
    force again after a Stop, no user told; true at once while a switch is
    in progress) and `kernel_lost()` (a kernel PLL left stopped by a
    crystal's failure, which `restore()` does not wait for).
  - Refused at compile time: an empty pack or one of more than sixteen
    rates, a rate that is not a static `Clock`, each rule of the pack, a
    user whose `serves()` refuses a rate, a rate or a position the pack
    does not name, `F_CPU` defined, and a `failure_isr()` bound where no
    rate runs the HSE or no `hsi` rate is in the pack.
- `clock_every_rate<C>(check)` - a compile-time check asked of every rate
  of clock type C: the one rate of a static clock, each rate of a
  `DynamicClock`'s pack (the drivers' ceilings use it);
  `clock_fastest_hz<C>()` - `hz`, or the pack's fastest rate, what a wait
  counted in core cycles takes when it must last at least a time at any
  rate.
- `PllOutputs{pll1_q, pll1_r, pll2_p, pll2_q, pll2_r, pll3_p, pll3_q,
  pll3_r, pll1_root, pll2_root, pll3_root}` - the rates in Hz (0: not
  run) and the roots, `PllRoot::system | hsi | csi | hse` (`system`: the
  source's oscillator).
- `pll_output_hz<C>(PllOutput)` and `pll_output_root<C>(PllOutput)` - the
  rate and the root of one output under clock type C, what the drivers
  check a kernel choice against; `PllOutput::pll1_p .. pll3_r`.
- `pll_config_for(in_hz, p_hz, q_hz, r_hz, scale, p_even)` and
  `PllConfig{m, n, p, q, r, rge, medium}` (the dividers as factors, 0 for
  an output that does not run); `pll_out_in_window(hz, scale)`.
- `apb_hz(clock, ApbBus::apb1 | apb2 | apb3)` - the bus rate a
  peripheral's divisor divides: `hz` on every bus.
- `pll1_config_for(in_hz, out_hz)` and `Pll1Config{m, n, p, rge,
  medium}`; `regime_for(hz)` and `RateRegime{known, scale,
  wait_states}`; `hsidiv_code_for(hz)`; the window constants.
- `Rcc` (a monostate: an all-static type with no instances) - the HSI
  (`hsi_enable`, `hsi_ready`, `hsi_divider(code)`, `hsi_divider_code`,
  `hsi_hz`), the HSE
  (`hse_enable(HseMode)`, `hse_disable`, `hse_ready`, `hse_bypassed`),
  the CSI (`csi_enable`, the request remembered across a Stop,
  `csi_asked`, `csi_ready`, `csi_restore`; `csi_start` and `csi_stop`,
  CSION alone, the clock's own, remembering nothing), PLL1 (`pll1_configure`, refused while it
  runs; `pll1_config`, `pll1_source`, `pll1_enable`, `pll1_wait`), the
  three PLLs by number, every verb refusing one the part has not got
  (`pll_exists(i)`; `pll_configure(i, PllConfig, src)`, refused while PLL
  i runs;
  `pll_unconfigure(i)` and `pll_unconfigure(i, src)` (PLLxSRC left at
  `src`), `pll_config(i)`, `pll_source(i)`,
  `pll_enable(i, on)`, `pll_ready(i)`, `pll_wait(i, ready)`,
  `pll_on_bit(i)`, `pll_ready_bit(i)`, `plls_start(bits)`,
  `plls_wait(bits)`, `kernel_plls_off()`), the PLLs' lock flags as a
  count of locks (`pll_lock_flag(i)`, `lock_flags_watch(bits)` and its
  readback `lock_flags_watched()`, `lock_flags()`, `clear_lock_flags(bits)`,
  `irq()`: RCC_CIER, RCC_CIFR, RCC_CICR, 11.8.16 to 11.8.18), SYSCLK (`sysclk_select`,
  `sysclk_status`, `sysclk_wait`), `prescalers_undivided` and its
  readback, the bus enables (`ahb1_clock` .. `apb3_clock`, each with its
  readback) and resets (`apb1l_reset` .. `apb3_reset`), the kernel-clock
  selector fields (`kernel_clock(reg, pos, width, code)`), the LSE
  (`lse_enable(LseDrive)`, `lse_ready`), SysTick's external clock
  (`systick_clock`). `ready_spins` bounds every wait.
- `LseRuler::cycles_over(periods)` - HCLK cycles across that many LSE
  periods, SysTick borrowed and interrupts masked for the span; an
  instrument for a suite.
- `Pwr` - `scale()`, `active_scale()`, `active_ready()`,
  `set_scale(VoltageScale)` (VOS3 or VOS0, from SRAM, masked).
- `FlashLatency` - `wait_states()`, `set(ws)` (latency, WRHIGHFREQ and
  the prefetch, read back), `prefetch(on)`, `wrhighfreq()`,
  `wrhighfreq_for(ws)`.
- `Icache` - `enable()` (the MPU region, then EN), `disable()`,
  `enabled()`, `busy()`, `two_way(on)`, `monitors_start()`,
  `monitors_stop()`, `hits()`, `misses()`,
  `read_only_area_protected()`.

## How to use it

The board file's line, then `init()` first thing in `main()`. One of
three alternatives, each a line of its own (a program names one):

```cpp
// PLL1 from the WeAct boards' 8 MHz crystal, the ceiling.
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
```

```cpp
// No crystal: PLL1 from the HSI (its tolerance is the table below's).
using SysClock = brio::Clock<brio::ClockSource::pll_hsi, 200'000'000>;
```

```cpp
// The internal oscillator undivided, nothing else running.
using SysClock = brio::Clock<brio::ClockSource::hsi, 64'000'000>;
```

then the tag at file scope (every driver's `init()` takes it) and, first
thing in `main()`, the two lines after it:

```cpp
constexpr SysClock clock;

void clock_up() {
    if (!SysClock::init()) { for (;;) {} }                          // the cache on
    // if (!SysClock::init(brio::IcacheMode::off)) { for (;;) {} }  // the cache left off
}
```

**What the internal oscillators promise** (DS14258 tables 45 and 46; every
other page quotes these figures):

| | at 30 C, 3.3 V | drift with temperature | drift with VDD, 1.71 to 3.6 V | together |
|---|---|---|---|---|
| the HSI | 63.7 to 64.3 MHz, 0.47 % | -1..+1 % over -20..105 C; -2..+1 % over -40..130 C | -0.12..+0.03 % | within 1.6 % over -20..105 C; -2.6..+1.5 % over -40..130 C |
| the CSI | 3.96 to 4.04 MHz, 1 % | -3.7..+4.5 % over 0..85 C; -11..+7.5 % over -40..130 C | -0.06..+0.06 % | within 5.6 % over 0..85 C; -12.1..+8.6 % over -40..130 C |

Either is good for a bus that brings its own clock and for most timeouts;
a USART wants the crystal, or the HSI over the narrower range and at a
moderate rate; neither is good enough for the USB (0.25 %), which trims
the HSI48 or takes a PLL on the crystal.

A second `Clock` type's `init()` later moves the chip to that rate from
whatever state it is in, but nothing commits the drivers set up for the
first one; that is a dynamic clock's job (below).

**A kernel clock from a PLL.** The output's rate goes in the type, and
the driver names the output; the driver's divisors follow from the rate.
A complete program: an SPI host on PLL2's P output at 80 MHz beside the
system clock. A request divides it (`.clock = brio::SpiClock::div16` is
5 MHz on SCK), and `init()`'s ceiling is what keeps a request that asks for
more off wires that cannot carry it ([spi.md](spi.md)):

```cpp
#include "stm32h5/clock.hpp"
#include "stm32h5/spi.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000,
                             brio::HseMode::crystal, brio::PllOutputs{.pll2_p = 80'000'000}>;
constexpr SysClock clock;

constexpr brio::SpiPins pins{.sck = {'A', 5, brio::PinFunction::af5},
                             .miso = {'A', 6, brio::PinFunction::af5},
                             .mosi = {'A', 7, brio::PinFunction::af5}};
// SPI1 on PLL2's P output: a kernel the type does not run would not compile.
using Bus = brio::SpiHost<1, pins, brio::NoDmaEngine, brio::NoDmaEngine, brio::SpiKernel::pll2_p>;

int main() {
    if (!SysClock::init()) {     // PLL2 started and locked here, before any driver
        for (;;) {}
    }
    if (!Bus::init(clock, 5'000'000)) {   // SCK at 5 MHz at most
        for (;;) {}
    }
    for (;;) {}                  // Bus::sck_hz(brio::SpiClock::div16) is 5'000'000
}
```

**The USB's 48 MHz from the crystal.** An excerpt: the type, which takes
`board::Clock`'s place in [usb.md](usb.md)'s program, and the one call that
names the output. PLL1 cannot make 48 MHz beside 250 MHz of system clock
(no common VCO), so PLL3 does; on that path the CRS is not started:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000,
                             brio::HseMode::crystal, brio::PllOutputs{.pll3_q = 48'000'000}>;
// in main(), after SysClock::init():
//     brio::Usb::init<Descriptors, brio::UsbKernel::pll3_q>(clock)
```

**A PLL on a root of its own.** An excerpt: the system clock on the HSI at
64 MHz, PLL3 on the crystal for a timer counting PLL3's R output. The HSE
stays on for PLL3 alone. Under this type the SPI's default kernel, the HSI
at 64 MHz at VOS3, is above its 50 MHz ceiling and does not compile; a PLL
output is the way there ([spi.md](spi.md)).

```cpp
using SysClock = brio::Clock<brio::ClockSource::hsi, 64'000'000, 8'000'000, brio::HseMode::crystal,
                             brio::PllOutputs{.pll3_r = 30'000'000, .pll3_root = brio::PllRoot::hse}>;
constexpr SysClock clock;

// After SysClock::init(): LPTIM1 on PLL3's R, checked against the type; the
// rate it counts at, 30 MHz.
uint32_t lptim1_on_pll3() {
    brio::Lptim<1>::init();
    return brio::Lptim<1>::kernel_clock<brio::LptimClock::pll3_r>(clock);
}
```

**A Stop.** A Stop turns off every PLL, the HSE, the HSI48 and - measured,
though 11.4.9 does not list it - the CSI. Until the tree is put back a
peripheral on a PLL output has no kernel clock at all, the wake's own
handler included. The sleep site's `resume_clock()` puts it back
(`disarm()` calls it, and a wake handler may call it first): it runs the
type's `restore()` when SYSCLK or the voltage scale is not the type's, or
when a kernel PLL the type runs does not read locked - the lock flags, not
the dividers, which a Stop keeps. After it, a peripheral that was set up on
a PLL output before the Stop works on with no new `init()` of its own: its
registers and its selector field survive, and only its clock was missing.
Measured with no new `init()` (`test_stm32h5_pll` letter g): USART3 on
PLL2's Q, SPI1 on PLL3's P, LPTIM1 on PLL3's R, the RNG on PLL1's Q and an
I2C on the CSI it had started. The HSI48 does not come back by itself; what
its users do is [pwr.md](pwr.md)'s table, with the time the way back takes.
Not run: a transfer in flight at the Stop (a frame on the wire when the
clocks stop), the ADC on PLL2's R.

**A dynamic clock.** A program whose core changes rate while it runs -
fast while there is work, slow while it waits - names a pack of static
`Clock` types, its *rates*, in a `DynamicClock`, and lists its *users*: the
drivers whose figures are computed from the core's rate (a SysTick reload,
a baud divisor, an I2C timing word, an SPI division on the bus clock). The
first rate is the boot rate, and each rate carries its *regime*, the
voltage scale and the flash's wait states its own frequency needs. A
change of rate is a *clock round* of the power manager, the active object
of `util/power.hpp` that also runs the sleep rounds
([../design/power.md](../design/power.md)): a program posts it a
`RateRequested`; the manager asks every user whether it can follow
(`prepare()`, answered `ready`, `busy` while a byte or a frame is on its
way, or `cannot` where the new rate is out of the driver's reach), and
when all are ready runs the *switch* - the register sequence below - then
gives each user the new rate (`commit()`) and answers the requester with a
`RateOutcome`. The round is the one way the rate moves while the program
runs, and a driver whose figures follow the rate does not compile when the
list leaves it out.

A complete program, compiled as `test/family_stm32h5/clock_dynamic_program.cpp`
on every header whose manual was read: four rates - the crystal's 250 and
100 MHz through PLL1, the HSI's 32 MHz and the bare crystal's 8 MHz - each
with PLL2's P at 50 MHz on the crystal, the kernel clock of an SPI host
whose SCK does not move with the core (a *kernel PLL*, defined at the top
of this page); an active object that asks every 10 seconds for the other
end of the ladder; and the crystal's failure taken by the NMI.

```cpp
#include <stdint.h>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/spi.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/power.hpp"

// The console, and an SPI host on PLL2's P output, whose SCK keeps its rate
// through every switch.
constexpr brio::UartPins console_pins{.tx = {'A', 9, brio::PinFunction::af7},
                                      .rx = {'A', 10, brio::PinFunction::af7}};
using Serial = brio::Uart<1, console_pins>;
constexpr brio::SpiPins spi_pins{.sck = {'A', 5, brio::PinFunction::af5},
                                 .miso = {'A', 6, brio::PinFunction::af5},
                                 .mosi = {'A', 7, brio::PinFunction::af5}};
using Bus = brio::SpiHost<1, spi_pins, brio::NoDmaEngine, brio::NoDmaEngine, brio::SpiKernel::pll2_p>;

// The pack: four rates, PLL2's P at 50 MHz from the 8 MHz crystal in each.
constexpr brio::PllOutputs kernels{.pll2_p = 50'000'000, .pll2_root = brio::PllRoot::hse};
using Top = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal, kernels>;
using Mid = brio::Clock<brio::ClockSource::pll_hse, 100'000'000, 8'000'000, brio::HseMode::crystal, kernels>;
using Low = brio::Clock<brio::ClockSource::hsi, 32'000'000, 8'000'000, brio::HseMode::crystal, kernels>;
using Bare = brio::Clock<brio::ClockSource::hse, 8'000'000, 8'000'000, brio::HseMode::crystal, kernels>;

// The users: every driver whose figures follow the core's rate.
using SysClock = brio::DynamicClock<brio::Rates<Top, Mid, Low, Bare>, brio::Ticker, Serial, Bus>;
constexpr SysClock clock;

// The platform declares the clock; the power manager runs its rounds.
using P = brio::Managed<brio::Stm32h5Platform<>, SysClock>;
using Pm = brio::RateManager<P>;

struct Turn {};

// Every 10 s, a round to the other end of the ladder: 250 MHz or 32.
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
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void NMI_Handler() { (void)Pm::failure_isr(); }   // the crystal's failure

int main() {
    if (!SysClock::init()) {   // Top: the whole tree, PLL1 and PLL2, the cache
        for (;;) {}
    }
    brio::Rcc::css_arm();   // a dead crystal raises the NMI and SYSCLK falls to the HSI
    if (!brio::Ticker::init(clock) || !Serial::init(clock, 115200) || !Bus::init(clock, 5'000'000)) {
        for (;;) {}
    }
    brio::enable_interrupts();
    brio::Tenuto<P, Pacer, Pm>::run();   // never returns
}
```

`RateRequested` names a rate by its frequency (`Low::hz`, 32 MHz). A pack
that holds two rates at one frequency takes `RateIndexRequested` instead,
with `SysClock::index_of<Low>()`, which names the rate by its type
([../design/clock.md](../design/clock.md#a-rate-named-by-its-frequency)). The
answer is `done` at the rate asked; `busy`, `refused` and `deadline` with
nothing moved (a round already running; a user that cannot follow or a rate
the pack does not hold; a user still busy when the round's deadline, 100 ms
by default, ran out), so the program may ask again; or `failed`, the
hardware did not reach the rate and the clock is at the one
`SysClock::hz()` names, every user with it.

What the users do at a switch:

| driver | under a `DynamicClock` |
|---|---|
| `Ticker`, `SysTickCounter` | follow: a new reload, the tick in progress late, never early |
| `Uart`, `LpUart` on the bus clock | follow: busy while a byte is on its way out, BRR reloaded at the commit; on the HSI, the CSI, the LSE or a kernel PLL nothing moves ([usart.md](usart.md)) |
| `SyncHost`, `IrdaLink`, `Smartcard` | refuse at compile time |
| `SpiHost` | follows: on the bus clock a rate whose slowest division still exceeds the host's ceiling is refused, `cannot`; on the HSI, the CSI or a kernel PLL SCK does not move ([spi.md](spi.md)) |
| `I2cHost`, `I2cClient` | follow: on the bus clock TIMINGR is solved again at the commit, a PE cycle on an idle bus; on the HSI, the CSI or PLL3's R nothing moves and no PE cycle runs ([i2c.md](i2c.md)) |
| `SpiClient`, `Rng`, `LptimTicker`, the sleep sites | not users: their rate checks are asked of every rate, their waits counted at the fastest |
| `Lptim` | follows nothing: on the bus clock it is refused, on the LSE, the LSI, `per_ck` or PLL3's R its rate does not move ([lptim.md](lptim.md)) |
| `Wwdg` | follows nothing and refuses nothing: it counts PCLK1, so a program that switches rate re-arms it ([reset.md](reset.md)) |
| `Tim`, `Adc`, `Dac`, `Usb` | refuse at compile time ([usb.md](usb.md)) |

**The switch is a sequence of its own.** A rate's `init()` stops every PLL,
and under a running program PLL2 and PLL3 feed peripherals that must not
lose their clock because the core changes rate. So `DynamicClock` boots
through its first rate's `init()` - the whole tree, nothing set up yet -
and switches by another sequence, which never writes PLL2 or PLL3 while
they run, nor HSIDIV, the bus prescalers or the cache. In order, numbered
as the header numbers them, each step's reason in the chapter:

0. the flash latency raised to five wait states, enough for every rate
   at every scale (7.3.4: the latency rises before the rate does);
1. the HSI on and SYSCLK switched to it, SWS read back: "the hardware
   prevents writing PLL1ON to 0 if the PLL1 is currently used to deliver
   the system clock" (11.4.5), and the scale falls only after the rate
   has (10.11.5); parked on the pack's HSI, 64 MHz at most, every scale
   and every latency allow the machine;
2. PLL1 off and its ready flag low: "the following PLL parameters cannot
   be changed once the PLL is enabled: DIVNx, PLLxRGE, PLLxVCOSEL, PLLxP,
   PLLxQ, PLLxR" (11.4.5) - even P alone moves with the VCO stopped;
3. the voltage scale of the new rate, nothing done when it is the one in
   force - the one part of a switch with interrupts masked
   ([pwr.md](pwr.md));
4. the roots the new rate needs, the HSE or the CSI, each waited for;
5. PLL1 configured for the new rate (or cleared, M = 0, where the rate
   does not run it), any kernel PLL of the pack found stopped configured
   again, then started with one store and waited for together (11.4.5's
   initialization flow);
6. SYSCLK switched to the rate's source, SWS read back ("the switch from
   one clock source to another occurs only if the target clock source is
   ready", 11.4.8);
7. the flash latency of the rate (7.3.4: it falls after the rate does),
   never under the HSI's floor ("The wait states follow table 48", above);
8. the oscillators the rate does not run turned off - never the CSI a
   driver started for itself, nor the HSE where a kernel PLL runs on it.

Every wait is bounded (`Rcc::ready_spins`). A wait that runs out makes the
round `failed`: the clock enters the rate it left by the same sequence,
waiting for no root that may be dead, and tells only the tick; when that
fails as well, it lands on the pack's HSI rate and tells every user. ST's
HAL (`HAL_RCC_ClockConfig()`, `HAL_RCC_OscConfig()`) takes the same order -
the latency first when it rises, the PLL stopped and its ready flag
awaited before any field is written, SWS awaited after the switch, the
latency last when it falls - and refuses outright to reconfigure PLL1 while
it is SYSCLK, where the switch above parks.

**What the switch holds still decides the pack.** A pack is checked when
the program is compiled, each rule a compile error naming its remedy:

- (a) every rate runs the HSI through the same HSIDIV, because the HSI
  after its divider is the SPIs' and the I2Cs' default kernel clock:
  beside any other root an `hsi` rate runs at 32 MHz, the divider every
  other source leaves (a pack of `hsi` rates alone may hold 8, 16 or
  64 MHz);
- (b) every rate runs PLL2 and PLL3 alike - outputs, rates and root. A
  root left at `system` resolves to each rate's own source, so a pack
  that mixes an `hsi` rate with crystal rates names it
  (`.pll2_root = brio::PllRoot::hse`);
- (c) no rate runs PLL1's Q or R: PLL1 stops in every switch;
- (d) where PLL2 or PLL3 runs, every rate that runs PLL1 takes it from one
  root. PLL1SRC "can be written only when all PLLs are disabled"
  (11.8.7), and the kernel PLLs never are. Each PLL has a SRC field of
  its own (11.8.7 to 11.8.9), so PLL1's root need not be theirs - it
  must only never change: the switch writes the field with the code it
  already holds, and a rate that does not run PLL1 leaves that code
  beside M = 0. That a write of the same code while PLL2 or PLL3 runs is
  inert is an assumption the chapter does not state ("Not covered yet");
- (e) one HSE: one rate and one mode of its pins across the pack.

Rules (a) and (b) let the pack state as constants what the drivers check a
kernel choice against - `hsidiv`, `pll2_p_hz` .. `pll3_r_hz`,
`pll_root(i)`, `hse_runs` and `csi_runs` (true where every rate runs the
oscillator), `hse_clock_hz` - so a peripheral on the HSI or a kernel PLL
is checked as under a static clock, and its kernel clock does not move.
The checks that depend on the rate or the scale - an SPI kernel's ceiling,
the RNG's ratio - are asked of every rate of the pack, through
`clock_every_rate()`, by the same line that asks a static clock's one
rate.

**A kernel PLL found stopped is started again.** A crystal's failure stops
the PLLs it fed (11.4.10), a Stop stops every PLL, and a program may stop
one with `Rcc::pll_enable(i, false)`. A switch leaves a kernel PLL whose
ready flag is up untouched; one found down is configured again once its
root runs, started with PLL1 and waited for with the same bound, and a
lock that does not come makes the round `failed`. A round to a rate whose
root is the crystal, after the crystal has failed, waits for the crystal
for its bound: when it starts, PLL1, PLL2 and PLL3 run and the answer is
`done`; when it does not, the clock goes back to the HSI rate and the
answer is `failed`. The way back, the landing and `follow_failure()` wait
for nothing on a dead root.

**After a Sleep and after a Stop**, `restore()`: the sleep site's
`disarm()` calls it at the end of every sleep round ([pwr.md](pwr.md)).
When SWS reads the rate's source, the regulator is at the rate's scale and
every kernel PLL reads locked, nothing happened and nothing is written but
the CSI a driver had started and a Stop took. Otherwise - a Stop turns
every PLL and the HSE off and wakes on the HSI at VOS3 - it runs the
switch's own sequence for the rate in force, no user told, because the
users hold the figures of exactly that rate: a kernel PLL that runs is left
alone, one the Stop stopped is started again. After a crystal's failure the
PLLs it fed are known lost (`kernel_lost()`, also while a failure waits for
`follow_failure()`): `restore()` then waits for no dead root and puts a
Stop's wake back with them still stopped, and the next round to a crystal's
rate tries the crystal again. A kernel PLL the program stopped is not known
lost, and the next `restore()` starts it.

**After a crystal's failure**, under the armed security system
(`Rcc::css_arm()`) with the NMI's handler calling the manager's
`failure_isr()`, as in the program above: the silicon moves SYSCLK to the
HSI, 32 MHz, and stops the HSE and every PLL the crystal fed (11.4.10). The
body records that rate, counts the write (`rate_changes()`) and restarts
the tick there; a `delay_us()` the failure cut starts again in full at the
HSI's rate, late and never early. One asked while the rate is not
settled is refused instead, false at once: during a switch (the record
names the new rate before SYSCLK runs it) and, while a Stop the sleep
site armed stands, whenever SYSCLK is off the record's root (every wake
runs on the HSI or the CSI with the record unchanged, until the site's
`disarm()`). The
core runs on at the pack's `hsi` rate, the fallback a pack with a crystal
rate must hold, its flash latency already enough (the HSI's floor). The
manager runs `follow_failure()` in its next dispatch: the `hsi` rate
entered without waiting for the dead crystal, every user told. The drivers
on the HSI and on the bus clock follow; those on a PLL the crystal fed have
no kernel clock. `follow_failure()` answers `failed` when a kernel PLL of
the pack is left stopped (the crystal fed it) or a user cannot follow,
`done` otherwise.

A failure can also land inside a sequence that is bringing a rate up:
`init()`, `init(hz)`, a round's switch, `restore()`. The sequence goes on
after the NMI returns, and what the silicon did is then not the last word.
Ahead of the store of HSEON, that store starts the crystal again and the
sequence would enter the rate the record has given up. While PLL1 locks, the
silicon has stopped the PLL (11.4.10: every PLL the HSE feeds), so its ready
flag never rises, and the sequence leaves the core on the HSI, with
the record and the tick still to be settled. The sequence's waits for HSERDY,
for the PLLs' ready flags and for SWS ask at every turn whether the failure has
landed, and end within a few instructions of the NMI's return instead of
running their million polls out, a quarter of a second and more at 32 MHz with
no watchdog served in the last two. Its other waits - on the HSI and the CSI,
on a stopped PLL's flag falling, on the voltage scale - need no crystal. Every one of the four ends
such a call with the same act: the HSI started and awaited, SYSCLK on it,
PLL1 stopped, PLL2 and PLL3 stopped only where the pack feeds them from
the HSE, the HSE stopped, the rate on record read again from the
registers, the kernel tick told. A kernel PLL on the HSI or the CSI runs
on. The voltage scale and the flash latency stay as the sequence had them,
both enough for the HSI, until `follow_failure()` enters the HSI's rate
whole. What the program reads:

| entry | answer | after it |
|---|---|---|
| `init()`, `init(hz)` | false | the HSI, `hz()` the rate the core runs at, `state()` `failed`, `follow_failure()` owed |
| the clock round's switch | `failed` | the same |
| `restore()` | true | the same: the program goes on at the HSI's rate until `follow_failure()` |

`init()` called over a failure nobody has followed ends there too;
`init(hz)` answers false with nothing done in that state, as it does once
the kernel runs. `restore()` called over one puts back the HSI's rate and
not the record's: where STOPWUCK wakes the chip on the CSI the failure
leaves the core at 4 MHz, and the smallest rate of the pack at or above it
may be the dead crystal's. `restore()` answers false only for a wait that
ran out with no failure raised, a crystal that never reports ready: the
sleep site then calls its `OnClockFault`. A failure after a start's last
test, a few instructions before its return, leaves the answer true, and
`state()` names it as it names any later one. A clock round takes the
crystal's rate back after `follow_failure()`; a second `init()` does not.
A pack that never runs the HSE compiles none of this, and a fixed `Clock`,
whose `failure_isr<P>()` is a clock fault, has no record to repair.

**What a switch costs.** The round: the users' `prepare()` folds, the
switch, the users' `commit()`s. Three parts weigh: a PLL1 lock, 43 to 45 us
from the HSE (letter h of the PLL suite); the change of voltage scale where
the two rates' scales differ, 35 to 36 us at 64 MHz (letter m of the
platform suite), the one masked window of a switch; and the HSE's start
where the pack does not keep it on, up to 1.3 ms. The rest is register
stores and the ready-flag polls. The prepare fold of a clock listing the
`Ticker` and the console is 57 instructions, one division and three loads
in the release listing of `test_stm32h5_round` - at most 217 cycles, a
bound derived from the listing (the suite's header comment counts it) that
the suite's letter e judges against 240 cycles; 103 measured. The span of
each switch between two rates of the program above is under "Bench
findings".

## Bench findings

`test_stm32h5_clock` and `test_stm32h5_round`, on both STM32H562 boards,
each suite run twenty times on each board, every run green. The pack: 250
and 100 MHz from the crystal through PLL1, the HSI's 32 MHz, the bare
crystal's 8 MHz, with PLL2's Q at 50 MHz and PLL3's R at 2 MHz on the
crystal.

- **PLL2 and PLL3 run through every switch** (letter b): over 80 switches,
  their lock flags (PLL2RDYF and PLL3RDYF, set by the hardware at each
  lock) stay clear, and PLL3's R, counted against the LSE across them all,
  is 64 ppm from 2 MHz, the two crystals' difference. So a write of
  PLL1SRC's own code while they run is inert. Turned off by hand, both come
  back with the next round and both flags read set (letter g).
- **The drivers follow with no new `init()`** (letter c), at each of the
  four rates: 1000 ticks in a second of the LSE on the crystal's rates,
  1002 or 1003 on one board's HSI and 1001 on the other's, the RC
  oscillators' own error; `delay_us(clock, 500)` 48 to 56 cycles over the
  500 us; the I2C host's TIMINGR on the PCLK the word its
  solver gives; SPI1 on the HSI and SPI6 on PLL2's Q with their frame times
  unmoved.
- **A Stop at each rate** (letter e) ends with the rate in force and both
  PLLs back, and a `disarm()` with nothing stopped writes no clock register
  (letter h).
- **A crystal's failure inside `init()`, `init(hz)`, a clock round and
  `restore()`** (`test_stm32h5_wait` letter d, on the STM32H523CE, twenty
  runs of twenty; the walk of `init(hz)` is made once, as the program starts,
  and every run judges it): the fall made by hand - SYSCLK to the HSI, the
  HSE and PLL1 off, the failure body run through its flag's seam - at 60
  instants along each call and past it. In every run 54 or 55 landed inside
  `init()`, 54 inside `init(hz)`, 57 or 58 inside a round's switch and 50
  inside `restore()`, 12 of each start's, 7 or 8 of the round's and 6 of
  `restore()`'s in PLL1's lock, and every one ended as the table above says
  and was followed (`follow_failure()` `done`, the 250 MHz rate taken back),
  PLL3 on the HSI still locked after those inside a round. Against the clock
  without the repair the same letter fails at all four entries. PLL1's lock
  itself: 41 to 42 us, 24 calls each of a round and of `restore()`.
- **What a switch takes** (letter f), from the last user's `prepare()` to
  its `commit()`, the users' work included. The cycle counter runs at the
  old rate, the HSI's and the new one in turn, so a span is a bracket: its
  cycles at the faster of the two rates and at the slower. Core cycles,
  both STM32H562 boards:

  | from \ to | 250 MHz | 100 MHz | 32 MHz | 8 MHz |
  |---|---|---|---|---|
  | 250 MHz | - | 3441 to 3623 | 2103 to 2142 | 2052 to 2091 |
  | 100 MHz | 3577 to 3605 | - | 974 | 942 |
  | 32 MHz | 3602 to 3636 | 2270 to 2494 | - | 942 |
  | 8 MHz | 3594 to 3622 | 2250 to 2458 | 973 | - |

  In time, at most 37 us between 250 and 100 MHz, and at most 0.46 ms in
  any pair, the slowest being the climb from 8 to 250 MHz. The masked
  part, the change of scale alone, is 36 to 38 us at 32 MHz.
- **A round through the power manager** (the round suite's letter e), from
  250 to 32 MHz and back: 8 us from the post to the switch and 30 us from
  it to the answer on the way down, 46 and 4 us on the way up.

`test_stm32h5_platform` letters e, f, i and m, on both STM32H562 boards (the
STM32H562RGT6 and the STM32H562VGT6, revision X), the whole suite run
fifteen times on each board, every run green:

- **250 MHz, as the registers hold it** (letter e): RCC_CR 0x0303002B (the
  HSI, the HSE and PLL1 on and ready), RCC_CFGR1 0x1B (SW and SWS PLL1),
  RCC_PLL1CFGR 0x0001020B (PLL1PEN, M 2, RGE 10, the HSE), RCC_PLL1DIVR
  0x0001027C (N 125, P 2, Q at its reset /2 and R at 0, both disabled),
  FLASH_ACR 0x125 (5 wait states, WRHIGHFREQ 10, the prefetch on),
  PWR_VOSCR 0x30 and PWR_VOSSR 0xE008 (VOS0 requested, applied and
  settled), ICACHE_CR 0x5 (on, two ways); read over SWD on both STM32H562
  boards and verdict by verdict by the suite.
- **Every root against the LSE crystal** (letter f), each rate set by
  `Clock::init()` from the suite's own 250 MHz, counted over 8192 LSE
  periods (250 ms, 62.5 million cycles at 250 MHz) and the suite's rate
  set again after each, in parts per million from the nominal rate:

  | root and rate | scale, wait states | STM32H562RGT6 | STM32H562VGT6 | bound |
  |---|---|---|---|---|
  | PLL1 from the 8 MHz crystal, 250 MHz | VOS0, 5 | +65..+66 | +63..+64 | 110 |
  | PLL1 from the crystal, 100 MHz | VOS3, 4 | +65 | +63..+64 | 110 |
  | the 8 MHz crystal | VOS3, 0 | +66 | +60..+66 | 110 |
  | PLL1 from the HSI at 32 MHz, 200 MHz | VOS0, 4 | +2396..+2784 | +298..+793 | 16000 |
  | PLL1 from the CSI, 100 MHz | VOS3, 4 | +1191..+2064 | +2198..+3503 | 56000 |
  | the HSI, 64 MHz | VOS3, 3 | +2353..+2745 | +301..+744 | 16000 |
  | the HSI, 32 MHz (the reset rate) | VOS3, 1 | +2409..+2775 | +134..+756 | 16000 |
  | the HSI, 8 MHz | VOS3, 0 | +2409..+2904 | +170..+687 | 16000 |
  | the HSI, 16 MHz | VOS3 | +3008..+3419 | +422..+719 | 16000 |
  | the CSI, 4 MHz | VOS3, 0 | +1453..+2036 | +2157..+3620 | 56000 |
  | PLL1 from the crystal on the medium VCO, 30.1 MHz (M 8, N 301, P 10) | VOS3 | +65..+66 | +63..+65 | 110 |
  | PLL1 from the crystal on the medium VCO, 209.6 MHz (M 5, N 262, P 2) | VOS0 | +65 | +63 | 110 |

  The two medium-VCO rows are rates with no wide-range ratio, so the
  search chose the medium VCO for them (the suite's `static_assert`s pin
  the dividers), PLL1VCOSEL reading it while each ran; the HSI at 16 MHz
  and the two medium rows come from the suite as it stands, ten runs on
  each board.

  The bounds are derived in the suite: the crystal roots by two
  commodity crystals' 50 ppm each plus the count's two polled ends, the
  HSI and the CSI by the sums of "What the internal oscillators promise"
  (1.6 % over -20..105 C, 5.6 % over 0..85 C). On each board the three
  crystal roots agree
  within about 6 ppm (the STM32H562VGT6's undivided crystal spreads
  +60..+66, the rest within 2 ppm): the HSE and the LSE crystals differ
  by about 65 ppm, which of the two is off no instrument here can say.
  The HSI and the CSI sit within a few tenths of a percent, the HSI at
  32 MHz where the reset state leaves it.
- **A drift not explained**: one sequence, the first the suite ran after
  a board's factory image, read the crystal roots at -3.5, -16 and -190
  ppm in turn within two seconds, and none of the thirty runs whose
  figures are above showed anything like it. A third crystal as an
  independent reference, or the sequence repeated from a freshly
  restored factory image, would tell the board's crystals from the
  instrument.
- **The change of voltage scale** (letter m), VOS3 to VOS0 and back at
  64 MHz on the HSI: 2228 to 2300 cycles each way, 35 to 36 us, with
  interrupts masked throughout - the one window the clock masks.
- **The instruction cache** (letter i), a loop of 64 single-cycle 32-bit
  adds (256 bytes, sixteen 128-bit flash words) from flash at 250 MHz,
  in cycles per pass, identical on all thirty runs:

  | cache | prefetch off | prefetch on |
  |---|---|---|
  | off | 153 | 108 |
  | on | 68 | 68 |

  Table 48's six flash clock cycles a read put a floor of 96 cycles under
  the uncached loop (sixteen reads); with the prefetch it runs at 108,
  6.75 cycles a flash word, without it at 153, 9.6 cycles a word - each
  read waited for in full. With the cache on, the pass is the 64 adds,
  the decrement and the taken branch: 68, the instructions' own time, the
  prefetch then irrelevant. Over a cached run of 1004 passes the
  monitors count 67271 hits and 21 misses: the loop's lines missed once,
  then stayed. At this rate the cache makes a loop 1.6 times faster than
  the prefetched flash and 2.25 times faster than the bare flash. The
  direct-mapped mode (WAYSEL cleared with the cache off; the write is
  refused with it on) ran the same loop at 68 cycles a pass with 67272
  hits and 21 misses, the same as the two-way cache for a loop this
  small, and two-way was set again after it - ten runs on each board.
- **The read-only area with the cache on**: a CPU load of the unique ID
  (0x08FFF800) faulted (a precise bus fault, CFSR 0x8200, escalated to a
  HardFault) before the MPU region existed, and reads the ID, the flash
  size and the package code since, on both STM32H562 boards.

- **The PLLs' outputs** (`test_stm32h5_pll`, the whole suite, 48 verdicts,
  twenty times on each board, every run green; nothing to wire). The suite's
  type runs
  SYSCLK at 250 MHz from PLL1's P and every other output at once from the
  8 MHz crystal - PLL1's Q at 25 and R at 100 MHz, PLL2's P, Q and R at
  80, 60 and 48 MHz, PLL3's at 120, 40 and 30 MHz - and the search wrote
  PLL1 M 2, N 125 (P / 2, Q / 20, R / 5), PLL2 and PLL3 M 1, N 30, a
  240 MHz VCO (P / 3, Q / 4, R / 5 and P / 2, Q / 6, R / 8), read back
  register by register (letter a). Each output's rate but PLL1's R's,
  measured through a peripheral that takes it as its kernel clock, by the
  board's LSE crystal in the first four rows:

  | output, and the instrument | STM32H562RGT6 | STM32H562VGT6 | the bound and its terms |
  |---|---|---|---|
  | PLL3 R, 30 MHz: LPTIM1 / 128 counted across 8192 LSE periods (letter b), in ppm of 30 MHz | +55..+72 | +55..+72 | 134: two crystals' 50 each and a count, 17 ppm, at each end |
  | the same, less the system clock's reading by the same LSE | 6..11 | 8..9 | 40: the counts' resolution and the LSE's wander between two windows |
  | PLL3 R on the HSE, the system on the HSI at 64 MHz, in ppm | +72 | +55..+72 | 134 |
  | PLL3 R on the CSI, in ppm | +2222..+3502 | +3537..+4714 | 56034 (5.6 %, and the counts) |
  | PLL3 R on the HSI at 32 MHz, in ppm | +2905..+3605 | +174..+755 | 16034 (1.6 %, and the counts) |
  | PLL2 Q 60 MHz and PLL3 Q 40 MHz: USART3 at 1 Mbaud on its own pad, 1024 bytes between two receive interrupts, 2560000 core cycles (letter c), the difference in cycles | -34..+28 | -31..+29 | 606..684: twice the longest turn of the polling loop, read in the run |
  | PLL1 Q 25, PLL2 P 80, PLL3 P 120, PLL2 Q 60, PLL3 Q 40 MHz: SPI1 and SPI6 polled at kernel / 16, 1024 frames from the difference of two runs, 1024 x 128 kernel periods (letter d), the difference in cycles | -13..+9 | -13..+9 | 47..61: two kernel periods of synchronization and two polling turns |
  | PLL2 R 48 MHz: ADC1's conversion of 653 ADC cycles, the synchronous road's software taken off, 3401 core cycles (letter e) | 3405 | 3405..3406 | -21..+33: table 95's trigger latency on each road and a polling turn |
  | PLL1 Q 25 MHz: the RNG's set of four words, 36.5's 2560 core cycles (letter f) | 2560 | 2560 | -1..+32: the truncation and a polling turn |

  The LSE is the one independent ruler. The core's cycle counter, PLL1's P
  from the same crystal, times the last four rows, so they check the ratios
  the search wrote, and the first row checks the crystal behind them all.
  The ADC's four or five cycles over 3401 are the kernel road's trigger latency,
  1.5 to 2.5 ADC clocks (table 95) against the synchronous road's 2.25 at
  most. The roots are independent: PLL3 on the HSE while the system runs on
  the HSI reads the crystal's rate, and PLL3 on the CSI or on the HSI reads
  that oscillator's own offset, which moves between sessions, under a
  system clock that stays on the crystal.
- **The first milliseconds** (letter i, twenty runs on each board, eight
  starts of each kind a run): the output was seen at its rate from its ready
  flag, and the counts missing from a window opened at once are the
  counter's. Three windows of 31 ms, LPTIM1 at PLL3's R / 128, in ppm of
  30 MHz (a count is 136, the crystal reads +55..+72): opened straight after
  an `init()` and the counter's start -439..+106; opened straight after the
  counter alone was stopped and started, no `init()` between, the same
  -439..+106; opened a millisecond after the counter's start, whatever came
  before, -29..+106, one count either way. The missing counts are LPTIM1's
  own start (two counter clocks after ENABLE, 48.4.13, and the kernel clocks
  after CNTSTRT, 48.4.7) and the phase it falls in.

  The output itself is counted with no start of the counter in the view:
  LPTIM1 on PLL3's R undivided (33 ns a count), already running, capturing
  every edge of the LSE in hardware, while PLL3 is stopped and started again;
  the counter stands while its clock does. On a running crystal with SYSCLK
  the HSE itself (no PLL1), and on an HSE off for 50 ms and just ready with
  SYSCLK the HSI:

  | | STM32H562RGT6 | STM32H562VGT6 |
  |---|---|---|
  | PLL3ON to the ready flag, HSE running / just started | 50.9..52.4 / 44.3..46.7 us | 55.9..58.6 / 49.5..52.0 us |
  | the counts at the first LSE edge 0 to 35 us after the flag, less the time since it by the polled cycle counter at 64 MHz, just-started crystal | -0.13..+0.27 us | -0.09..+0.30 us |
  | the lag on the settled rate at edges 0, 1, 2, 4, 8, 16, 32 and 128 (30 us to 4 ms), both starts | -0.21..+0.17 us | -0.16..+0.15 us |
  | each of the first 33 periods of 30.5 us against the settled one, both starts | within 2730 ppm | within 3823 ppm |

  A period's count is 915.5 and known to one at each end, 1092 ppm a count,
  so the last row's farthest readings are 2.5 and 3.5 counts, the LSE's own
  edge jitter in them, and the lag has at edge 128 the spread it has at edge
  0: no row shows a settling. What that supports: from the first LSE edge
  after the flag on, at most 35 us, the output is within 0.2 us of the
  crystal's count at any time, which is 0.2 % over 100 us and 0.02 % over a
  millisecond, and every 30.5 us of it within 0.4 % at the instrument's
  reach. From the flag to
  that edge it is known to 0.3 us in up to 35, about 1 %; 11.4.5 promises
  2 %. A USART, an SPI or a USB device started at once on it is inside
  those figures, and the USB's tightest window cannot arrive that soon
  anyway: a host debounces the pull-up for 100 ms (USB 2.0 7.1.7.3, not on
  the desk), and the bench's had the device configured 0.3 s after it at the
  soonest. What stays
  unknown is the rate inside the first 30 us at better than 1 % and the
  other roots (the same PLL on the CSI or the HSI).
- **A Stop and the way back** (letter g, twenty times on each board):
  RCC_CR 0x3F03002B before (the HSI, the HSE and the three PLLs on and
  locked), 0x0000002B at the wake (the HSI alone, SYSCLK on it), and
  0x3F03002B again after `Stm32h5SleepSite::resume_clock()`, every PLL's
  configuration the type's and PLL3's R on the crystal's rate. Then the
  users of a kernel clock, set up once and used again with no new `init()`:
  USART3 at 1 Mbaud on PLL2's Q (its 1024 bytes back exact, 2559982 to
  2560020 cycles after the Stop), SPI1 polled on PLL3's P (1088 frames in
  290640 to 290650 cycles after it, 290640 before), LPTIM1 on PLL3's R
  counting on, I2C2 on the CSI it had started (its probe of a vacant address
  answered by the NACK), the RNG on PLL1's Q making words. CSION, not in
  11.4.9's list of what a Stop clears, is clear at every wake of every run,
  with CSIKERON set or not; `resume_clock()` brings it back, under an `hsi`
  type with nothing else to put back too, and under STOPKERWUCK the wake
  itself sets it. The
  RNG on the HSI48 gives eight words after the Stop and no more, then a
  latched clock error; the HSI48 started again and the flag cleared, it
  makes words, and `Rng::init()` alone does too. An I2C on the CSI also runs
  with CSION clear in Run mode (its kernel-clock request), a fact of this
  silicon no program should lean on.
- **The cost** (letter h): `Clock::init()` to the suite's type from the
  board's 250 MHz takes 61 to 68 us, and back 57 to 61 us (PLL1 alone
  relocked), sixteen calls of each timed as one span on the LSE. That is the
  time from a tree whose crystal is running and whose scale is already VOS0:
  after a reset or a Stop it is the crystal's start that counts, up to
  1.3 ms ([pwr.md](pwr.md), "The clock a Stop gives back"). Each PLL's lock
  from PLLxON to PLLxRDY, ten times from the HSI at 64 MHz with the HSE on:
  PLL1 (a 4 MHz reference, a 500 MHz VCO) 42.8 to 44.5 us; PLL2 (8 MHz,
  240 MHz) 47.8 to 50.3 us; PLL3 (8 MHz, 240 MHz) 44.0 to 51.9 us; PLL2 on
  the medium VCO (1 MHz, 192 MHz) 34.8 to 37.0 us - against DS14258's tLOCK
  of 100 us (table 48, wide) and 80 us (table 49, medium).
- **A `delay_us()` a crystal's failure cuts** (letter i of
  `test_stm32h5_clock`, on the STM32H523CE): what the security system does
  staged from the tick's interrupt inside a `delay_us(clock, 500)` -
  SYSCLK to the HSI, PLL1, PLL2, PLL3 and the crystal off, the failure
  body run through its flag's seam - from 250 MHz (a fall to a slower
  clock) and from the bare crystal's 8 MHz (to a faster one), timed on
  LPTIM2 counting the LSE: the part after the fall 16 or 17 LSE periods
  against the letter's 16 to 17, ten runs of ten and twenty of twenty in
  the suite's `z`. The same letter against a wait that does not start
  again reads 7 to 9 periods where 16 are due.
- **The two refusals** (letters j and k, on the STM32H523CE, twenty runs
  of twenty each): a wait asked from a handler inside a switch is
  refused, and served outside one; a wait asked from the handler that
  wakes the chip from a Stop the sleep site armed at 250 MHz is refused,
  served once that handler's `restore()` has put the rate back, refused
  again in the wake of a second Stop under the same arm, and served once
  `disarm()` has put the rate back.

**The four Run scales** (`test_stm32h5_platform` letter v, on the
STM32H562RG alone, 15 runs): 150, 200, 102 and 152 MHz, each set from the
one before, so that the scale went from VOS0 to VOS2, to VOS1, to VOS2, to
VOS1 and back to VOS0. At each the scale was reached and settled, the rate
stood 65 to 66 ppm over the LSE's (the suite's 250 MHz's own offset), 256
KB of flash read with the instruction cache off summed as at 250 MHz, and
the flash recorded no ECC error.

## Not covered yet

Driver gaps:

- **The PLLs' fractional mode**: not built, and some boards would want it.
  The one rate a driver here demands exactly, the USB's 48 MHz, has an
  integer ratio from every crystal of a whole number of megahertz
  (`test/family_stm32h5/clock.cpp` walks 4 to 50) and none from a UART
  crystal - 7.3728, 11.0592, 14.7456, 22.1184 MHz - from which the
  fractional mode would come within parts per million. Born with a board
  that carries such a crystal, or with an audio peripheral (SAI).
- **A search for the least current**: the ratios are not chosen for power
  (the VCO range is the wide one first, whatever its current; "The ratios
  are searched", above). Born with a meter on the desk and a program that
  counts microamperes.
- **A kernel PLL's output that changes while it runs**: a PLL's dividers
  take a write only while it is off, and a `DynamicClock`'s pack holds
  PLL2 and PLL3 still (rule b), so a new kernel rate is a new `init()`
  with its users set up again; born with a program whose peripheral must
  change its kernel rate under a running core.
- **MCO1 and MCO2**: declined, the LSE ruler measures what a scope on
  MCO would.

Implemented but not bench-verified:

- **A `csi` or `pll_csi` rate in a pack**: compiled (`clock_dynamic.cpp`'s
  two CSI packs), in no suite's pack.
- **A crystal's failure under a `DynamicClock`** (`failure_isr()`,
  `follow_failure()`, `restore()` with a kernel PLL lost, a kernel PLL
  brought back after it): compiled; staging it wants the crystal stopped,
  as below. What the security system does to a wait in progress is
  staged by hand and measured ("Bench findings", letter i); a real
  crystal stopped under the program is what remains unrun.
- **A crystal's failure inside a start, a switch or a `restore()` on a pack
  whose kernel PLLs run on the HSE**, which the act that ends such a call
  stops too: compiled (`test/family_stm32h5/clock_dynamic.cpp`), and in no
  letter's pack. Letter d of `test_stm32h5_wait` has PLL3 on the HSI.

- **The clock security system's fault** (`Rcc::css_arm()`,
  `Clock::failure_isr<P>()`): compiled on every header; firing it wants
  the crystal stopped on a running board, a wire cut or a shorted pad
  that no suite stages.

- **The HSE bypasses** (`HseMode::bypass`, `bypass_digital`): both
  boards carry a crystal; a board with a clock driven into OSC_IN, its
  rate counted by letter f, would measure them.
- **An HSE at another rate than 8 MHz**: the window and the ratio search
  are compiled for 4..50 MHz, run at 8 alone.
- **PLL1's R output's rate**: no driver of this stratum selects it (the
  table above), so no letter counts it; letter a reads its divider and
  its enable bit. Neither MCO can output it (11.8.5's MCO1SEL and
  MCO2SEL), and the one field that takes it is the H543/H553's Ethernet
  PTP clock: a board with one of those parts and that block would
  measure it.
- **The PLLs' outputs on every RM0481 part but the H562 and the H523**
  (the H533, H543/H553, H563 and H573): compiled for every header (PLL3's
  absence on the H543/H553 and the PLL2 outputs its fields name instead
  included), run on the STM32H562 and the STM32H523. The STM32H523's data
  sheet (DS14540) and errata (ES0621) are read, its PLL windows and kernel
  ceilings are DS14258's figure for figure, and the clock and PLL suites
  run on its board. The H543/H553's errata and data sheet are not on the
  desk, and neither is the H573's data sheet: the windows (DS14258 tables
  48 and 49) and the ceilings (table 21) the type and the drivers enforce
  there are the H562's and H563's. The board and the part's own data
  sheet would settle both.
- **What VOS1 and VOS2 save**: no current was measured at either scale; an
  ammeter in the chip's supply would. They were run on one STM32H562 of
  revision X, not on the STM32H523, and the refusal on revisions A and Z
  is compiled and was met by no chip.
- **The first 30 us of a PLL's output at better than 1 %**: letter i counts
  from the first LSE edge after the ready flag ("The first milliseconds",
  above); a capture of the output on a pad by another board's timer would
  see closer.
- **A transfer in flight at a Stop** (a USART frame, an SPI run or an I2C
  tenure on the wire when the clocks stop) and the ADC on PLL2's R across
  one: letter g's users are idle at the Stop; a letter with the peer board
  would measure the first, letter e across a Stop the second.
- **The LSE drives `medium_low` and `high`**: the ruler starts the LSE at
  `medium_high` alone; a letter starting it at each drive would measure
  them.
