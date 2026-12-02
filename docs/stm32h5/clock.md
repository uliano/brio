# Clock - RCC, the PLLs, the regulator scale, the flash latency and the instruction cache (STM32H5)

This document is for a programmer who needs an STM32H5 running at a
chosen rate, and peripherals clocked from the PLLs at rates of their own.
The clock task (a task, in brio, is a driver layer with state of its own
that a program names; this one is the type that states the rates) brings
the chip from whatever state it is in to the rates the program names, in
the order the manual requires: the flash's wait states raised, the system
parked on the internal oscillator, every PLL stopped, the regulator's
voltage scale, the roots, the PLLs, the switch, the wait states lowered,
the instruction cache. It is the one place the rates are stated: every
driver takes the clock as an argument and derives its divisors from
`Clock::hz`, or from the rate of the PLL output it runs on
([../design/clock.md](../design/clock.md) is the model).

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
three PLLs have nine outputs - PLL1's P, Q and R, PLL2's and PLL3's P, Q
and R - and every output but PLL1's P (the system clock) is a kernel
clock some peripheral may select. A program that wants one names its rate
in the type's fifth argument, `PllOutputs`, and the driver that selects it
is checked against that rate when the program is compiled:

```cpp
// The board's line, and PLL3's Q output at 48 MHz from the same crystal
// for the USB device (an excerpt: the type alone).
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000,
                             brio::HseMode::crystal, brio::PllOutputs{.pll3_q = 48'000'000}>;
```

What decides correctness even there. `init()` runs before any driver's
own initialization: a driver's divisor is computed from the rate the
clock type claims, not read from the hardware, so a driver initialized
while the chip still runs at its 32 MHz reset rate is wrong by the ratio
of the two rates, and nothing refuses it. The answer is read: `false`
means a root did not report ready or a readback did not agree, the tree
is left where it stopped, and the program is not at the rate its type
says. The arguments must say what the board has: the HSE's rate and
whether it is a crystal are board facts the compiler cannot check, while
a rate outside the HSE's window, a PLL ratio with no exact solution, a
rate above the 250 MHz ceiling, a PLL output outside its window at the
system clock's voltage scale, a PLL3 output on a part without PLL3 and
any rate but the reset state's on a part whose manual was not read are
compile errors. A PLL output is a kernel clock only where the type asks
for it: a driver task that selects one the type does not run is refused
(a compile error where the choice is a template argument, a false
`init()` where it is a run-time argument, the I2C's and the ADC's); the
resources' plain `kernel_clock()` verbs (an LPTIM's, a USART's) are
register accessors that check nothing, and the LPTIM's checked form is
`kernel_clock<code>(clock)`. And every PLL
stops in a Stop, so a peripheral on a PLL output cannot wake the chip
from one. Every bus runs at the core's rate under this task, and the
instruction cache is on after `init()` unless the program passes
`brio::IcacheMode::off`.

## Documents of record

RM0481 Rev 6 ch. 11 (RCC: 11.4.2 the HSI and its divider, 11.4.5 the
PLLs, 11.4.8 the SYSCLK switch, 11.4.9 the clocks in Stop, 11.4.16 the
enable delay, 11.8.1 to 11.8.15 the registers, PLL2's and PLL3's among
them, 11.8.40 to 11.8.44 the kernel-clock multiplexers), 10.7.1 and
10.11.5/10.11.6 (the regulator's Run
voltage scales), 7.3.4 and 7.11.1 (the flash's read latency, table 48,
and the prefetch), 7.3.3 and 7.3.9 (the read-only and OTP areas, which
must not be cached), ch. 8 (the instruction cache); DS14258 Rev 6
tables 20 (the four scales' ceilings), 21 (each peripheral's kernel-clock
ceiling by scale), 42 (the HSE), 45 and 46 (the HSI and the CSI), 48 and
49 (the PLLs' windows and lock times); ES0565 Rev 9 2.2.1, 2.2.3, 2.2.17,
2.2.18, 2.2.25, 2.2.27 and 2.11.5 (below); PM0264 Rev 8 4.5.9 to 4.5.19
(the MPU the cache's region needs). Drivers: `stm32h5/clock.hpp` (`Rcc`,
`Clock<source, hz, hse_hz, hse_mode, plls>`, `PllOutputs`, `apb_hz`,
`pll_output_hz`, `LseRuler`),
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
manual was not read (`neg/clock_*.cpp`). The reference suites are
`test_stm32h5_platform`, letters e (the tree as the registers hold it),
f (every root's rate against the LSE crystal), i (the cache) and m (the
cost of a change of voltage scale), and `test_stm32h5_pll`, letters a to
h (the kernel PLLs: their registers, each output's rate through a
peripheral, their roots, a Stop, the cost).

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
0x0000002B on both bench chips: the HSI on and ready, HSIDIV = /2, so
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
are off), and a kernel PLL the type does not run left unconfigured;
HSIDIV; the voltage scale; the roots the type uses, the HSE or the CSI;
each PLL the type runs configured while off, then all started together;
the prescalers at 1 and the switch, SWS read back; the latency lowered to
the target's band; the unused roots off; the instruction cache. Every
change parks the system on the HSI first, at 64 MHz at most and with the
wait states at their maximum, a state both scales and every latency
allow: so the scale may move either way there, and the one order the
rest needs is the rising rate's - the roots, the PLLs and the switch
after the scale, the wait states lowered last.

**Two voltage scales of four.** The regulator has four Run scales, VOS3
(reset, up to 100 MHz), VOS2 (150 MHz), VOS1 (200 MHz) and VOS0 (250
MHz), DS14258 table 20. ES0565 2.2.18: on
silicon revisions A and Z a flash read at VOS1 or VOS2 may fail with an
ECC double error and an NMI, and the change from VOS3 to VOS0 is to run
from SRAM. The bench chips are revision X, which the erratum does not
concern, but the stratum compiles for every revision and cannot know at
compile time which it will meet, so it takes the workaround on every
part: **VOS3 up to 100 MHz, VOS0 above, never VOS1 or VOS2**, and the
change of scale runs from SRAM (`.ram_text`, copied with `.data`) with
interrupts masked, since the vector table and every handler are in
flash. The price: a rate between 100 and 200 MHz runs at VOS0's higher
core voltage, and the change masks interrupts while the supply settles
(measured below).

**The wait states follow table 48** in its VOS3 and VOS0 columns: at
VOS3 one wait state per 20 MHz (0 up to 20 MHz, 4 up to 100), at VOS0
0 up to 42, 1 up to 84, 2 up to 126, 3 up to 168, 4 up to 210 and 5 up
to 250 - six flash clock cycles a read at the ceiling. WRHIGHFREQ, the
programming delay, follows the latency in the same table (00 for 0 and
1 wait state, 01 for 2 and 3, 10 for 4 and 5) and is written with it.
The prefetch is on wherever there is a wait state, the one condition
7.3.4 sets on it.

**PLL1's ratio** is searched at compile time: the reference (the root
over M, 1..63) in 2..16 MHz for the wide VCO (128..560 MHz), tried
first with the smallest M, or, only where the wide range has no ratio,
in 1..2 MHz for the medium VCO (150..420 MHz, an output of 210 MHz at
most at VOS0 and 88 MHz at VOS3, table 49 - the search checks the
ceiling of the scale the rate will run at); DIVN 4..512; DIVP even, 2..128 (the
register's "odd values" are even divisions); PLL1RGE from the
reference. 250 MHz from 8 MHz is M = 2, N = 125, P = 2 - a 4 MHz
reference, a 500 MHz VCO; from the HSI at 32 MHz, M = 8 and the same N.
Integer mode only. Where the type asks nothing of PLL1 but its P output,
Q and R are disabled, their dividers at the reset value.

**The kernel PLLs.** PLL1, PLL2 and PLL3 are one design three times
(11.4.5): the same windows, the same register layout (RCC_PLLxCFGR for the
root, M, the ranges and the three output enables; RCC_PLLxDIVR for N and
the three dividers), each with a root of its own - the HSI after its
divider, the CSI or the HSE. Four rules of the register description shape
the code. A PLL's M, ranges, N and dividers take a write only while that
PLL is off and unlocked; a PLL's root (PLLxSRC) takes one only while
**all three** are off (11.8.7 to 11.8.9), so `init()` stops every PLL
before it configures any, and a PLL2 or PLL3 an earlier type started and
this one does not want is stopped too, its configuration cleared (M = 0,
no root, the manual's "to save power"); PLL1, when the type does not run
it, is stopped and its configuration left as it was. PLL1's P output divides by even factors
only; every other output by 1 to 128. Every output, P, Q or R, lies in 1
to 250 MHz at VOS0 and 1 to 100 MHz at VOS3 on the wide VCO, 1.17 to 210
and 1.17 to 88 MHz on the medium one (DS14258 tables 48 and 49). And
every PLL stops in a Stop or a Standby (11.4.5, 11.4.9: PLL1ON, PLL2ON
and PLL3ON read 0 at the wake). PLL3 does not exist on the H543/H553
(11.4.5's note a), whose kernel fields name a PLL2 output at PLL3's code
where they have one (USBSEL's PLL2 Q, I2C1SEL..I2C3SEL's and
I3C1SEL/I3C2SEL's PLL2 R).

A program names the outputs it wants as rates (`PllOutputs`), and the
task searches each PLL's ratio when the program is compiled: one VCO that
is a multiple of every output the PLL runs, reached from the PLL's root
by an integer M and N - the same search as PLL1's above, over two or
three outputs instead of one, the lowest such VCO for the largest
reference. The program never names a divider. Where no ratio serves the
outputs together the type does not compile, with the rule in the
message: 250 MHz of system clock and 48 MHz on PLL1's Q share no VCO in
128..560 MHz (their least common multiple is 6 GHz), so the USB's 48 MHz
is PLL3's, or PLL1's beside a system clock of 240 MHz (a 480 MHz VCO,
P / 2, Q / 10). A PLL's root is the system clock's by default and may be
named: PLL3 on the crystal while the system runs on the HSI keeps the HSE
on for PLL3 alone (`hse_runs`), and PLL2 on the CSI keeps the CSI on
(`csi_runs`). Integer mode only: the fractional mode reaches rates no
integer ratio makes, and no driver of this stratum wants one (SAI, the
audio block that does, is not here).

**Where the outputs go.** RCC_CCIPR1 to RCC_CCIPR5 (11.8.40 to 11.8.44),
the fields that name a PLL output, read against the register description
field by field; each driver of this stratum offers every PLL code of its
field but the ones an erratum forbids (the table says which), and the
drivers' pages say how a program selects it:

| field | PLL codes | driver here | kernel ceiling (DS14258 table 21, VOS0 / VOS3) |
|---|---|---|---|
| USART1SEL..USART10SEL, USART11SEL, UART12SEL, LPUART1SEL (CCIPR1..3) | 001 PLL2 Q, 010 PLL3 Q (reserved on the H543/H553) | `Uart`, `LpUart` ([usart.md](usart.md)) | 250 / 100 MHz |
| LPTIM1SEL..LPTIM6SEL (CCIPR2) | 001 PLL2 P, 010 PLL3 R (LPTIM1, LPTIM2: reserved on the H543/H553) | `Lptim<n>` ([lptim.md](lptim.md)); PLL2 P refused (ES0565 2.11.5) | 250 / 100 MHz |
| SPI1SEL..SPI3SEL (CCIPR3) | 000 PLL1 Q (the reset value), 001 PLL2 P, 010 PLL3 P (reserved on the H543/H553) | `SpiHost`, `SpiClient` ([spi.md](spi.md)) | 125 / 50 MHz |
| SPI4SEL..SPI6SEL (CCIPR3) | 001 PLL2 Q, 010 PLL3 Q (SPI4: reserved on the H543/H553) | `SpiHost`, `SpiClient` | 125 / 50 MHz |
| I2C1SEL..I2C4SEL (CCIPR4) | 01 PLL3 R (I2C1..I2C3: PLL2 R on the H543/H553, which have no I2C4) | `I2cHost`, `I2cClient` ([i2c.md](i2c.md)) | 250 / 100 MHz |
| USBSEL (CCIPR4) | 01 PLL1 Q, 10 PLL3 Q (PLL2 Q on the H543/H553) | `Usb` ([usb.md](usb.md)) | 50 MHz at every scale |
| ADCDACSEL (CCIPR5) | 010 PLL2 R | `AdcCommon`, `Adc<n>` ([adc.md](adc.md)); the DAC refuses it (ES0565 2.2.31, [dac.md](dac.md)) | 125 / 50 MHz (the converter's clock, 75 MHz by table 95) |
| RNGSEL (CCIPR5) | 01 PLL1 Q | `Rng` ([rng.md](rng.md)) | 50 MHz (48 MHz or less by RM0481 36.6.2 and table 360's note 3) |

The fields with no driver here keep their PLL codes unoffered: OCTOSPI1SEL
(PLL1 Q, PLL2 R), SDMMC1SEL/SDMMC2SEL (PLL1 Q, PLL2 R), I3C1SEL/I3C2SEL
(PLL3 R, PLL2 R on the H543/H553), SAI1SEL/SAI2SEL (PLL1 Q, PLL2 P, PLL3 P), FDCANSEL (PLL1 Q,
PLL2 Q), PLAY1SEL (PLL2 P), and on the H543/H553 alone ETHCLKSEL and
ETHPTPCLKSEL (PLL1 Q, PLL1 R, PLL2 P). PLL1's R output feeds nothing
but the last: the task runs it on request and no driver of this stratum
selects it. Every ceiling in the table is at or above the PLL's own
window at the scale (the Clock type's check) except the SPI's 125 MHz,
the USB's 50 MHz (its 48 exactly) and the RNG's 48 MHz, which their
drivers check at compile time, and the ADC's, which its clock
configuration's check covers ([adc.md](adc.md)).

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
| the HSI with its divider (8, 16, 32, 64 MHz) | used | the `hsi` root, and PLL1's at 32 MHz |
| the CSI | used | the `csi` and `pll_csi` roots |
| the HSE, crystal and both bypass kinds | used | `HseMode`; the boards' 8 MHz crystal |
| PLL1, integer mode, P output | used | the `pll_*` roots |
| PLL1's Q and R outputs, PLL2 and PLL3 (P, Q, R), integer mode | used | `PllOutputs`: the kernel clocks of the SPI, I2C, USART/LPUART, LPTIM, ADC, RNG and USB drivers (the table above); each PLL on the system's root or one named |
| the PLLs' fractional mode | declined | an integer ratio reaches every rate a driver of this stratum takes; the fractional mode is the audio block's (SAI), which is not here |
| the medium VCO range | used where the wide range has no ratio | the search tries the wide range first; table 49's lower output ceilings judged |
| the HSI48 and the CRS | used by the drivers that need them | `Rcc::hsi48_enable()`, started by the RNG and the USB device and stopped by neither's `release()` (a program that wants it off calls `Rcc::hsi48_enable(false)` with both released); the CRS trims it to the USB host's frames ([crs.md](crs.md), [usb.md](usb.md)); not the clock task's, since no SYSCLK root is the HSI48 |
| the AHB and APB prescalers | declined (kept at 1) | every bus is rated for 250 MHz; a divided bus would only slow a peripheral |
| the TIMPRE timer-clock doubling | declined (left at its reset value, 0) | with TIMPRE clear and every APB prescaler at 1 the timers' kernel clock is HCLK (RCC_CFGR1, 11.8.5); a timer clock above the bus clock is a timer driver's question, not the system clock's |
| the four voltage scales | VOS3 and VOS0 used, VOS1 and VOS2 declined | ES0565 2.2.18 on revisions A and Z, above |
| the flash prefetch | used | on from one wait state, 7.3.4's rule; its effect is measured below |
| the instruction cache | used, on by default | measured below; `IcacheMode::off` leaves it off |
| the cache's direct-mapped mode | offered (`Icache::two_way(false)`), not used | lower power, lower hit rate (8.5); a program's choice |
| the cache's hit and miss monitors | used by the suite | `Icache::monitors_start()`, `hits()`, `misses()` |
| the cache's address remapping | declined | it serves external memories (OCTOSPI, FMC), out of this stratum |
| the clock security system on the HSE | declined | its NMI and its fall back to the HSI are a fault policy no program here has yet; born with its first user |
| MCO1/MCO2 | declined | an output for a scope; the suite measures against the LSE instead |
| the LSE | used by the suite's ruler | `Rcc::lse_enable(LseDrive)`, never the lowest drive (ES0565 2.2.17); the RTC's clock is the RTC chapter's |
| SysTick's external clock (HCLK/8, LSI, LSE) | used by the suite's ruler only | `LseRuler`; the kernel's SysTick counts HCLK |
| the DCACHE | declined | it caches the external memory interfaces alone (FMC, OCTOSPI) |
| the clocks of a Stop: STOPWUCK, STOPKERWUCK, HSIKERON, CSIKERON (11.4.9, tables 119 and 120) | offered | `Rcc::stop_wake_on_csi()`, `stop_kernel_wake_on_csi()`, `hsi_on_in_stop()`, `csi_on_in_stop()`; a Stop clears PLL1ON and HSEON and wakes on the HSI at VOS3, and the sleep sites put the board clock back by re-running `init()` from that state, 0.4 ms on the boards; the wake latencies on each are [pwr.md](pwr.md)'s |

Errata, each with what the code does about it: 2.2.3 (the HSE does not
oscillate with a crystal, revision A only: `init()` answers false at the
HSE's ready wait); 2.2.17 (the lowest LSE drive is not functional:
`LseDrive` has no such member); 2.2.18 (above); 2.2.25 (the LSE's
analog bypass may not work: no verb offers it); 2.2.27 (PLL1PEN is not
protected while PLL1 is SYSCLK: PLL1's configuration is written only
while PLL1 is off, and with PLL1PEN set whenever PLL1 is to run the
system clock); 2.11.5 (an LPTIM on PLL2's P output receives no kernel
clock: `LptimClock` has no such member); 2.2.1 (the LSE may be
disturbed while PC13 toggles on the LQFP packages: the suite's rate
letter is run with the boards' key untouched).

## Types and verbs

- `Clock<source, hz, hse_hz = 0, hse_mode = crystal, plls = PllOutputs{}>`
  - `hz`, `hclk_hz`, `pclk1_hz`, `pclk2_hz`, `pclk3_hz` (all `hz`),
  `is_static`, `source`, `uses_hse`, `uses_csi`, `uses_pll`, `hsidiv`,
  `root_hz`, `pll` (PLL1's searched ratio), `pll_source`, `regime` (scale
  and wait states), `sysclk_source`, `init(IcacheMode = on)`; for the
  kernel PLLs `plls`, `pll1_p_hz` .. `pll3_r_hz` (each output's rate, 0
  where the type does not run it), `pll1_config`, `pll2_config`,
  `pll3_config` (the searched configurations; `pll1_config` only where
  PLL1 also runs Q or R, its P-only ratio being `pll`), `pll1_root` ..
  `pll3_root`, `pll_root(i)`, `pll1_runs` .. `pll3_runs`,
  `requests_plls`, `hse_runs` and `csi_runs` (the oscillators the task
  keeps on), `hse_clock_hz`, `kernel_pll_ready_bits` and
  `kernel_plls_running()` (every kernel PLL locked now: one load of
  RCC_CR). `ClockSource::hsi | csi | hse | pll_hsi | pll_csi | pll_hse`,
  `HseMode::crystal | bypass | bypass_digital`.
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
- `Rcc` (a monostate: an all-static type with no instances) - the HSI (`hsi_enable`, `hsi_ready`,
  `hsi_divider(code)`, `hsi_divider_code`, `hsi_hz`), the CSI, the HSE
  (`hse_enable(HseMode)`, `hse_disable`, `hse_ready`, `hse_bypassed`),
  PLL1 (`pll1_configure`, refused while it runs; `pll1_config`,
  `pll1_source`, `pll1_enable`, `pll1_wait`), the three PLLs by number
  (`pll_configure(i, PllConfig, src)`, refused while PLL i runs;
  `pll_unconfigure(i)`, `pll_config(i)`, `pll_source(i)`,
  `pll_enable(i, on)`, `pll_ready(i)`, `pll_wait(i, ready)`,
  `pll_on_bit(i)`, `pll_ready_bit(i)`, `plls_start(bits)`,
  `plls_wait(bits)`, `kernel_plls_off()`), SYSCLK (`sysclk_select`,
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
// No crystal: PLL1 from the HSI (the HSI's tolerance, about 1.6 %).
using SysClock = brio::Clock<brio::ClockSource::pll_hsi, 200'000'000>;
```

```cpp
// The internal oscillator undivided, nothing else running.
using SysClock = brio::Clock<brio::ClockSource::hsi, 64'000'000>;
```

then, in `main()`:

```cpp
constexpr SysClock clock;
if (!SysClock::init()) { for (;;) {} }                          // the cache on
// if (!SysClock::init(brio::IcacheMode::off)) { for (;;) {} }  // the cache left off
```

A second `Clock` type's `init()` later moves the chip to that rate from
whatever state it is in, but nothing rebases the drivers set up for the
first one; that is a dynamic clock's job ("Not covered yet").

**A kernel clock from a PLL.** The output's rate goes in the type, and
the driver names the output; the driver's divisors follow from the rate.
A complete program: an SPI host on PLL2's P output at 80 MHz beside the
system clock, its SCK at 80 MHz / 16 = 5 MHz:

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
    if (!Bus::init(clock)) {
        for (;;) {}
    }
    for (;;) {}                  // Bus::sck_hz(brio::SpiClock::div16) is 5'000'000
}
```

**The USB's 48 MHz from the crystal.** An excerpt: the type, and the
USB's init naming the output (the rest is [usb.md](usb.md)'s program).
PLL1 cannot make 48 MHz beside 250 MHz of system clock (no common VCO),
so PLL3 does; on that path the CRS is not started:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000,
                             brio::HseMode::crystal, brio::PllOutputs{.pll3_q = 48'000'000}>;
// in main(), after SysClock::init():
//     brio::Usb::init<Descriptors, brio::UsbKernel::pll3_q>(clock)
```

**A PLL on a root of its own.** An excerpt: the system clock on the HSI at
64 MHz, PLL3 on the crystal for a timer counting PLL3's R output; the HSE
stays on for PLL3 alone, and a timer on it needs no other root:

```cpp
using SysClock = brio::Clock<brio::ClockSource::hsi, 64'000'000, 8'000'000, brio::HseMode::crystal,
                             brio::PllOutputs{.pll3_r = 30'000'000, .pll3_root = brio::PllRoot::hse}>;
// LPTIM1 on PLL3's R, checked against the type; the rate it counts at.
//     const uint32_t ker = brio::Lptim<1>::kernel_clock<brio::LptimClock::pll3_r>(clock);
```

A program that sleeps through a Stop gets its PLLs back from the sleep
site: `resume_clock()` re-runs `init()` when SYSCLK, the scale or any
kernel PLL the type runs is not as the type states ([pwr.md](pwr.md)).

## Bench findings

`test_stm32h5_platform` letters e, f, i and m (a suite is a test program
driven over the console, each of its tests named by a letter,
[README.md](README.md), "Build"), on both boards (the
STM32H562RGT6 and the STM32H562VGT6, revision X), the whole suite run
fifteen times on each board, every run green:

- **250 MHz, as the registers hold it** (letter e): RCC_CR 0x0303002B
  (the HSI, the HSE and PLL1 on and ready), RCC_CFGR1 0x1B (SW and SWS
  PLL1), RCC_PLL1CFGR 0x0001020B (PLL1PEN, M 2, RGE 10, the HSE),
  RCC_PLL1DIVR 0x0101027C (N 125, P 2, Q and R at their reset /2),
  FLASH_ACR 0x125 (5 wait states, WRHIGHFREQ 10, the prefetch on),
  PWR_VOSCR 0x30 and PWR_VOSSR 0xE008 (VOS0 requested, applied and
  settled), ICACHE_CR 0x5 (on, two ways); read over SWD on both boards
  and verdict by verdict by the suite.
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
  | the CSI, 4 MHz | VOS3, 0 | +1453..+2036 | +2157..+3620 | 56000 |

  The bounds are derived in the suite: the crystal roots by two
  commodity crystals' 50 ppm each plus the count's two polled ends, the
  HSI and the CSI by DS14258 tables 45 and 46 (1.6 % and 5.6 % over
  temperature and supply). On each board the three crystal roots agree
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
  the prefetched flash and 2.25 times faster than the bare flash.
- **The read-only area with the cache on**: a CPU load of the unique ID
  (0x08FFF800) faulted (a precise bus fault, CFSR 0x8200, escalated to a
  HardFault) before the MPU region existed, and reads the ID, the flash
  size and the package code since, on both boards.

- **The kernel PLLs** (`test_stm32h5_pll`, the whole suite ten times on
  each board, every run green; nothing to wire). The suite's type runs
  SYSCLK at 250 MHz from PLL1's P and every other output at once from the
  8 MHz crystal - PLL1's Q at 25 and R at 100 MHz, PLL2's P, Q and R at
  80, 60 and 48 MHz, PLL3's at 120, 40 and 30 MHz - and the search wrote
  PLL1 M 2, N 125 (P / 2, Q / 20, R / 5), PLL2 and PLL3 M 1, N 30, a
  240 MHz VCO (P / 3, Q / 4, R / 5 and P / 2, Q / 6, R / 8), read back
  register by register (letter a). Each output's rate, measured through
  a peripheral that takes it as its kernel clock:

  | output | how | STM32H562RGT6 | STM32H562VGT6 | bound |
  |---|---|---|---|---|
  | PLL3 R, 30 MHz | LPTIM1 / 128 counted across 8192 LSE periods (letter b) | +55..+72 ppm, the system clock +65..+66 | +55..+72 ppm, the system clock +64 | 134 ppm; the two within 40 ppm of each other: 6..11 apart |
  | PLL3 R on the HSE, the system on the HSI at 64 MHz | the same | +72 ppm | +55..+72 ppm | 134 ppm |
  | PLL3 R on the CSI | the same | +1301..+2188 ppm | +3008..+3707 ppm | 5.6 % |
  | PLL3 R on the HSI at 32 MHz | the same | +3008..+3264 ppm | +106..+328 ppm | 1.6 % |
  | PLL2 Q 60 MHz, PLL3 Q 40 MHz | USART3 at 1 Mbaud (BRR 60, 40) on its own pad, 1024 bytes timed between two receive interrupts (letter c) | 2560000 cycles -20..+21 | -23..+8 | 2500 cycles a byte; 300 in the 1024 bytes |
  | PLL1 Q 25, PLL2 P 80, PLL3 P 120, PLL2 Q 60, PLL3 Q 40 MHz | SPI1 and SPI6 polled at kernel / 16, 1024 frames from the difference of two runs (letter d) | 1024 x 128 kernel periods -13..+9 cycles | -14..+9 | 64 cycles |
  | PLL2 R 48 MHz | ADC1's conversion of 653 cycles, the synchronous road's 60 cycles of software taken off (letter e) | 47.93..47.94 MHz | 47.94 MHz | 1 % |
  | PLL1 Q 25 MHz | the RNG's set of four words, 36.5's 2560 core cycles (letter f) | 2560 | 2560 | -1..+32 |

  The LSE is the one independent ruler; the core's cycle counter, PLL1's
  P from the same crystal, times the others, so those rows check the
  ratios the search wrote and the first row checks the crystal behind
  them all (a reading every 512 Hz: one count of LPTIM1). The roots are
  independent: PLL3 on the HSE while the system runs on the HSI keeps
  the HSE on and reads the crystal's +55..+72 ppm, and PLL3 on the CSI or
  on the HSI reads that oscillator's own offset, of the order of the
  platform letter f figures above (the HSI moves between sessions: the
  same suite read the HSI itself at +2804..+3335 ppm on the
  STM32H562RGT6), under a system clock that stays on the crystal.
- **The output is not at its rate at the ready flag.** Counted over the
  first 31 ms after `init()` returns, PLL3's R output read from -302 to
  +106 ppm against +55..+72 settled in the twenty runs of the suite (a count
  is 136 ppm in that window; one of five runs before them on the same
  image, not logged, read -439): up to about two counts of 128 kernel
  periods missing, some 9 us of the 30 MHz output. RM0481 11.4.5 promises the output within 2 % at
  PLLxRDY and nothing after; the judged window of letter b starts after
  this one. A peripheral started at once on a PLL output therefore runs
  slow by a few hundredths of a percent over its first milliseconds - inside a
  UART's tolerance and an SPI's, not inside a frequency measurement's.
- **A Stop and the way back** (letter g, ten times on each board): RCC_CR
  0x3F03002B before (the HSI, the HSE and the three PLLs on and locked),
  0x0000002B at the wake (the HSI alone, SYSCLK on it), and 0x3F03002B
  again after `Stm32h5SleepSite::resume_clock()`, every PLL's
  configuration the type's and PLL3's R on the crystal's rate.
- **The cost** (letter h): `Clock::init()` to the suite's type from the
  board's plain 250 MHz takes 59 to 68 us - the three PLLs configured,
  started with one store and locked together - and back to the plain
  type 51 to 59 us (PLL1 alone relocked), sixteen of each read on the
  LSE. Each PLL's lock from PLLxON to PLLxRDY, ten times from the HSI at
  64 MHz with the HSE on: PLL1 (a 4 MHz reference, a 500 MHz VCO) 42.7
  to 44.6 us; PLL2 (8 MHz, 240 MHz) 48.3 to 50.3 us; PLL3 (8 MHz,
  240 MHz) 44.6 to 52.1 us; PLL2 on the medium VCO (1 MHz, 192 MHz)
  30.7 to 36.8 us - against DS14258's tLOCK of 100 us (table 48, wide)
  and 80 us (table 49, medium).

## Not covered yet

Driver gaps:

- **A dynamic clock** (`DynamicClock`, rates switched at run time with
  the drivers that depend on the rate rebased): the platform suite
  switches rates with `Clock::init()` alone, re-initializing nothing
  but what it measures. Born with the first program that changes rate
  while it runs.
- **The PLLs' fractional mode**: declined - every rate a driver of this
  stratum takes is an integer ratio's; the audio block (SAI) that wants a
  fractional one is not here.
- **A kernel PLL's output that changes while it runs** (a dynamic clock
  for the kernel clocks): a PLL's dividers take a write only while it is
  off, so a new rate is a new `init()` with its users set up again; born
  with a dynamic clock.
- **The clock security system on the HSE**: a fault policy (an NMI, a
  fall back to the HSI) no program here has needed.
- **MCO1 and MCO2**: declined, the LSE ruler measures what a scope on
  MCO would.

Implemented but not bench-verified:

- **The HSE bypasses** (`HseMode::bypass`, `bypass_digital`): both
  boards carry a crystal; a board with a clock driven into OSC_IN, its
  rate counted by letter f, would measure them.
- **An HSE at another rate than 8 MHz**: the window and the ratio search
  are compiled for 4..50 MHz, run at 8 alone.
- **The medium VCO chosen by the search**: no rate either suite sets
  selects it (the wide range answers first for every one); the medium
  range's lock time is measured by `test_stm32h5_pll` letter h on a
  configuration written by hand, and a rate with no wide-range ratio, set
  and counted by letter f, would run the search's choice.
- **PLL1's R output's rate**: no driver of this stratum selects it (the
  table above), so no letter counts it; letter a reads its divider and
  its enable bit. Neither MCO can output it (11.8.5's MCO1SEL and
  MCO2SEL), and the one field that takes it is the H543/H553's Ethernet
  PTP clock: a board with one of those parts and that block would
  measure it.
- **The kernel PLLs on the H523/H533 and the H543/H553**: compiled for
  every header (PLL3's absence on the H543/H553 and the PLL2 outputs its
  fields name instead included), run on the H562 alone; their errata
  sheets (ES0621 for the H523/H533) are not on the desk.
- **The `hsi` root at 16 MHz**: letter f runs 64, 32 and 8 MHz; a fourth
  row would measure it.
- **The direct-mapped cache** (`Icache::two_way(false)`): letter i
  switches the two-way cache off and on (`Icache::disable()`,
  `enable()`) and never clears WAYSEL; a row with it clear would measure
  the mode's hit rate.
- **The LSE drives `medium_low` and `high`**: the ruler starts the LSE at
  `medium_high` alone; a letter starting it at each drive would measure
  them.
