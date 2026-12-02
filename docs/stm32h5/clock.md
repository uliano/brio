# Clock - RCC, the regulator scale, the flash latency and the instruction cache (STM32H5)

This document is for a programmer who needs an STM32H5 running at a
chosen rate. The clock task (a task, in brio, is a driver layer with
state of its own that a program names; this one is the type that states
the rate) brings the chip from whatever state it is in to the rate the
program names, in the order the manual requires: the flash's wait states
raised, the system parked on the internal oscillator, the regulator's
voltage scale, the root, PLL1, the switch, the wait states lowered, the
instruction cache. It is the one place the rate is stated: every driver
takes the clock as an argument and derives its divisors from `Clock::hz`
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

What decides correctness even there. `init()` runs before any driver's
own initialization: a driver's divisor is computed from the rate the
clock type claims, not read from the hardware, so a driver initialized
while the chip still runs at its 32 MHz reset rate is wrong by the ratio
of the two rates, and nothing refuses it. The answer is read: `false`
means a root did not report ready or a readback did not agree, the tree
is left where it stopped, and the program is not at the rate its type
says. The arguments must say what the board has: the HSE's rate and
whether it is a crystal are board facts the compiler cannot check, while
a rate outside the HSE's window, a PLL1 ratio with no exact solution, a
rate above the 250 MHz ceiling and any rate but the reset state's on a
part whose manual was not read are compile errors. Every bus runs at the
core's rate under this task, and the instruction cache is on after
`init()` unless the program passes `brio::IcacheMode::off`.

## Documents of record

RM0481 Rev 6 ch. 11 (RCC: 11.4.2 the HSI and its divider, 11.4.5 the
PLLs, 11.4.8 the SYSCLK switch, 11.4.16 the enable delay, 11.8.1 to
11.8.10 the registers), 10.7.1 and 10.11.5/10.11.6 (the regulator's Run
voltage scales), 7.3.4 and 7.11.1 (the flash's read latency, table 48,
and the prefetch), 7.3.3 and 7.3.9 (the read-only and OTP areas, which
must not be cached), ch. 8 (the instruction cache); DS14258 Rev 6
tables 20 (the four scales' ceilings), 42 (the HSE), 45 and 46 (the HSI
and the CSI), 48 and 49 (PLL1's windows); ES0565 Rev 9 2.2.1, 2.2.3,
2.2.17, 2.2.18, 2.2.25 and 2.2.27 (below); PM0264 Rev 8 4.5.9 to 4.5.19 (the MPU
the cache's region needs). Drivers: `stm32h5/clock.hpp` (`Rcc`,
`Clock<source, hz, hse_hz, hse_mode>`, `apb_hz`, `LseRuler`),
`stm32h5/pwr.hpp` (`Pwr`, `VoltageScale`), `stm32h5/flash.hpp`
(`FlashLatency` and the device signature: `DeviceUid`,
`flash_size_kbytes`, `package_register`, `DeviceIdcode`),
`stm32h5/icache.hpp` (`Icache`, `IcacheMode`). The family fixtures are
`test/family_stm32h5/clock.cpp` (compiled for every H5 device header,
no hardware) with the negatives - files that must fail to compile - that
refuse a rate
above the ceiling, a rate on a class whose manual was not read, an
unreachable PLL1 ratio, an HSE root without its rate or outside its
window and an HSI rate the divider cannot make. The reference suite is
`test_stm32h5_platform`, letters e (the tree as the registers hold it),
f (every root's rate against the LSE crystal), i (the cache) and m (the
cost of a change of voltage scale).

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
while the HSI feeds a running PLL; PLL1 off; HSIDIV; the voltage scale;
the HSE or the CSI; PLL1 configured while off and started; the
prescalers at 1 and the switch, SWS read back; the latency lowered to
the target's band; the unused roots off; the instruction cache. Every
change parks the system on the HSI first, at 64 MHz at most and with the
wait states at their maximum, a state both scales and every latency
allow: so the scale may move either way there, and the one order the
rest needs is the rising rate's - the root, PLL1 and the switch after
the scale, the wait states lowered last.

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
Integer mode only; PLL1's Q and R outputs are disabled, their dividers
at the reset value.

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
| PLL1's fractional mode | declined | an integer ratio reaches every rate the boards need; the fractional one is a later question of a kernel clock (audio), not of SYSCLK |
| PLL1's Q and R outputs, PLL2, PLL3 | declined | kernel clocks of peripherals not in this stratum yet (SDMMC, OCTOSPI, SAI); the USB takes the HSI48 instead; born with their first user |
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
while PLL1 is off, and always with PLL1PEN set); 2.2.1 (the LSE may be
disturbed while PC13 toggles on the LQFP packages: the suite's rate
letter is run with the boards' key untouched).

## Types and verbs

- `Clock<source, hz, hse_hz = 0, hse_mode = crystal>` - `hz`,
  `hclk_hz`, `pclk1_hz`, `pclk2_hz`, `pclk3_hz` (all `hz`),
  `is_static`, `source`, `uses_hse`, `uses_csi`, `uses_pll`, `hsidiv`,
  `root_hz`, `pll` (the searched ratio), `pll_source`, `regime` (scale
  and wait states), `sysclk_source`, `init(IcacheMode = on)`.
  `ClockSource::hsi | csi | hse | pll_hsi | pll_csi | pll_hse`,
  `HseMode::crystal | bypass | bypass_digital`.
- `apb_hz(clock, ApbBus::apb1 | apb2 | apb3)` - the bus rate a
  peripheral's divisor divides: `hz` on every bus.
- `pll1_config_for(in_hz, out_hz)` and `Pll1Config{m, n, p, rge,
  medium}`; `regime_for(hz)` and `RateRegime{known, scale,
  wait_states}`; `hsidiv_code_for(hz)`; the window constants.
- `Rcc` (a monostate: an all-static type with no instances) - the HSI (`hsi_enable`, `hsi_ready`,
  `hsi_divider(code)`, `hsi_divider_code`, `hsi_hz`), the CSI, the HSE
  (`hse_enable(HseMode)`, `hse_disable`, `hse_ready`, `hse_bypassed`),
  PLL1 (`pll1_configure`, refused while it runs; `pll1_config`,
  `pll1_source`, `pll1_enable`, `pll1_wait`), SYSCLK (`sysclk_select`,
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

## Not covered yet

Driver gaps:

- **A dynamic clock** (`DynamicClock`, rates switched at run time with
  the drivers that depend on the rate rebased): the platform suite
  switches rates with `Clock::init()` alone, re-initializing nothing
  but what it measures. Born with the first program that changes rate
  while it runs.
- **PLL2, PLL3, PLL1's Q and R outputs, the fractional mode**: kernel
  clocks of peripherals this stratum has not got yet (the USB runs on the
  HSI48 trimmed by the CRS); born with their first user.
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
- **The medium VCO**: no rate the suite sets selects it (the wide range
  answers first for every one); a rate with no wide-range ratio, set
  and counted by letter f, would run it.
- **The `hsi` root at 16 MHz**: letter f runs 64, 32 and 8 MHz; a fourth
  row would measure it.
- **The direct-mapped cache** (`Icache::two_way(false)`): letter i
  switches the two-way cache off and on (`Icache::disable()`,
  `enable()`) and never clears WAYSEL; a row with it clear would measure
  the mode's hit rate.
- **The LSE drives `medium_low` and `high`**: the ruler starts the LSE at
  `medium_high` alone; a letter starting it at each drive would measure
  them.
- **`Rcc::kernel_clock()` against a running peripheral**: written and
  read back by the USART's `init()`, no kernel clock but the bus clock
  run on a wire ([usart.md](usart.md)).
