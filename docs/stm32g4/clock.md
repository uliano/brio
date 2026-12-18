# Clock - RCC, the PLL, the core voltage range, the flash latency and the fetch aids (STM32G4)

This document is for a programmer who needs an STM32G4 program to run
at a rate of its choosing: what the clock task builds, what it refuses
at compile time, what the flash's fetch aids cost and buy, and what has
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
HSI16 it started from. `apply()` is the same sequence without the fetch
aids, from whatever rate the chip runs at; the bench suite uses it to
measure every rung (each rate the suite sets in turn). `apply()` changes
the hardware alone: no driver follows a rate it sets - the SysTick reload
and every divisor a driver programmed stay the program's - and the
dynamic clock, when it comes, replaces it ("Not covered yet").

## Documents of record

- RM0440 Rev 9 (the STM32G4 reference manual): 3.3.3 and 3.3.4 (the
  flash's read access latency, its table 9, and the prefetch and the
  two caches), 6.1.5 (the core voltage ranges and the sequences between
  them), 6.4.1 and 6.4.22 (PWR_CR1.VOS, PWR_CR5.R1MODE), 7.2 (the clock
  tree, the 80 MHz rule of 7.2.7), 7.4.3 and 7.4.4 (RCC_CFGR,
  RCC_PLLCFGR), 7.4.27 (RCC_BDCR, the LSE).
- DS12288 Rev 6 (the STM32G474 data sheet): table 39 (the HSE as an
  external clock), table 41 (the HSE crystal), table 42 (the LSE), table
  43 (the HSI16), table 46 (the PLL's windows).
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
- **The sequences** (6.1.5, 3.3.3, 7.2.7). `apply()` goes back to the
  HSI16 first, then up. Two rules divide the AHB by 2 around the switch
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
  above the range's last band does not compile.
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
  counting HCLK (`LseRuler`). ES0430's timer items (2.12.1 one-pulse
  triggers, 2.12.2 and 2.12.3 compare events, 2.12.4 output-compare
  clear, 2.12.5 bidirectional break) concern none of what the ruler uses,
  an input capture on channel 1.
- **The trims and the prescalers**: the HSI16's trim (RCC_ICSCR), the
  AHB prescaler as a rate and the APB prescalers are not offered (below,
  "Not covered yet"); the LSE in bypass is not either.
- **The LSE** (7.4.27, DS12288 table 42): its drive is written while it
  is off; `Rcc::lse_enable()` sets the backup domain's access (DBP) and
  starts it without waiting (tSU is 2 s typical). ES0430 2.2.8: on the
  LQFP and UFQFPN packages, activity on PC13 disturbs it.

## Types and verbs

| name | what it is |
|---|---|
| `Clock<src, hz, regime, hse_hz, hse_mode>` | the clock task: `init()`, `apply()`, `hz`, `regime`, `pll`, `wait_states`, `sysclk_source`, `pclk1_hz`, `pclk2_hz` |
| `PowerRegime` | `range1_boost`, `range1`, `range2` |
| `ClockSource`, `HseMode` | the root; `crystal` or `bypass` |
| `pll_config_for(root, out, regime)` | the PLL search, constexpr; `m == 0` when no exact ratio exists |
| `flash_wait_states_for(hz, regime)` | table 9; 0xFF above the range |
| `Pwr` | `range()`, `boost()`, `regime()`, `backup_access()` |
| `FlashWaitStates` | `set()` with its read-back, `get()` |
| `FlashAccel`, `FlashFetch` | the prefetch and the two caches, set and read |
| `Rcc` | the oscillators, the PLL, the switch, the bus gates and resets, the kernel-clock selections, the LSE |
| `ahb_transition(hz, to, from)` | constexpr: whether `apply()` divides the AHB around the switch, 7.2.7's rule or 6.1.5's |
| `LseRuler::cycles_over<periods>()` | HCLK cycles over a number of LSE periods, by TIM16's capture: a multiple of 8 up to 2^19 (16 s; the 32-bit sum at 170 MHz), each refused at compile time |

What is refused at compile time, each with a negative under
`test/family_stm32g4/neg/`: a rate above the range's ceiling (170 in
boost, 150 in range 1 normal, 26 in range 2), a rate the PLL cannot make
exactly (in range 2 among them, where the VCO stops at 128 MHz), an HSE
root with no rate, an HSE crystal outside 4..48 MHz, an external HSE
clock above 48 MHz, an HSE above 26 MHz in range 2, the hse root at a
rate other than the HSE's, the HSI16 at any rate but 16 MHz, an HSE root
or the PLL on a part whose data sheet is not DS12288, any clock but the
reset state on a part whose manual is not RM0440 (the G411, G414 and
GBK1CB headers), and an LSE ruler count that is not a multiple of 8 or
is past 2^19.

## How to use it

Name the rate in the board file and let the default range follow it; a
board that must save power at a low rate names range 2. A program that
measures something per fetch setting writes `FlashAccel::fetch()` and
puts `FlashFetch{}` back after. A program whose image runs code from RAM
is not one this stratum builds yet.

## Bench findings

Measured by `test_stm32g4_platform` - the platform's bench suite, a
menu of single-letter tests over the console, each a LETTER - with its
letters e, f and i, on the STM32G474CEU6 of the WeAct board (revision X,
FLASH_OPTR 0xFFEFF8AA), twenty runs of `z` (every letter), every one
green. The bounds hold for the bench's conditions: the die and the
crystals between 15 and 35 degrees C, VDD 3.3 V.

- **The rates against the LSE** (letter f; 8192 LSE periods, 250 ms,
  each rung set by `apply()` from the suite's 170 MHz): the PLL from
  the crystal at 170, 150, 96, 72 and 26 MHz and the crystal undivided in
  range 1 and range 2 read +23 to +34 ppm, against a derived bound of 61
  ppm either way. Its terms: the 8 MHz crystal's 10 ppm (the board's
  schematic); the LSE crystal's, from NDK's NX3215SA page - +-20 ppm at
  25 degrees and, with its turnover at 25 +- 5 degrees and at most -0.04
  ppm per degree squared, 9 ppm more below over 15..35 degrees; 1 ppm for
  the capture's two ends; and 21 ppm ASSUMED for what the catalog does
  not let us compute - each crystal pulled by the load the board gives it,
  and the 8 MHz crystal's stability over temperature, which the schematic
  does not give. The pulling's direction is computable and agrees with
  the sign of the reading: the LSE's capacitors (C3 = C4 = 12 pF, 6 pF in
  series plus the pads' stray capacitance) over-load a 6 pF part, slowing
  it, and the HSE's (C5 = C6 = 10 pF, 5 pF plus stray) load its 10 pF
  crystal lightly, speeding it - both make a crystal rung read fast. The
  schematic names the LSE part with no variant (6, 9 or 12.5 pF), and
  the catalog gives no motional capacitance, so the size of the pulling
  is not computed; telling the two crystals' errors apart needs a third
  reference. The HSI16 and the PLL from it at 160 MHz read +321 to +1234
  ppm, against -11341 .. +7650 ppm: DS12288 table 43's 15.88..16.08 MHz at
  30 degrees and 3.0 V, its supply drift, figure 23's envelope widened to
  15 degrees, and the LSE's own error the other way - a PLL ratio off by
  one step of N reads outside it. The 96 MHz rung is a switch to the PLL
  above 80 MHz (7.2.7's rule) and the 26 MHz one the PLL in range 2 on a
  104 MHz VCO.
- **Into boost below 80 MHz and out of it** (letter f): 64 MHz from the
  crystal in range 1 boost, entered from the HSI16 in range 1 normal and
  left to it, reads +29 to +30 ppm; after the entry R1MODE is clear, the
  latency 1 wait state, HCLK undivided and SYSCLK the PLL, after the exit
  range 1 normal, 0 wait states and the HSI16. The AHB /2 step and its
  1 us hold around the switch are not seen by a letter (a transient
  inside `apply()`): the decision `apply()` takes, `ahb_transition()`, is
  proven case by case at compile time by `test/family_stm32g4/clock.cpp`
  ("Not covered yet").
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

## Not covered yet

Driver gaps:

- **A dynamic clock** (a rate chosen at run time, its drivers following
  it): `apply()` changes the hardware alone and is what the dynamic clock
  replaces; born with the first program that switches rates while it
  runs.
- **The HSI16's trim** (RCC_ICSCR.HSITRIM): the factory trim reads within
  -0.75 % .. +0.5 % (DS12288 table 43) and every driver of the stratum
  works on it; a trim verb is born with the first program that
  calibrates the HSI16 against a reference (the LSE through `LseRuler`).
- **The AHB prescaler as a rate, and the APB prescalers**: every bus runs
  at HCLK, so every driver's divisor folds from `Clock::hz` alone; a
  divided bus is a power choice, born with the first low-power program
  and the dynamic clock.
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
  clears the flags, so it is born with the driver that owns the backup
  domain (the RTC). Until then the remedy is the erratum's first one:
  leave the board unpowered for 200 ms before powering it again.
- **The PLL's P and Q outputs, the HSI48 and the CRS, the MCO outputs,
  the clock security system, the LSI as a root**: no driver of the
  stratum takes them; each born with its first user.
- **The HSE's and the PLL's limits on every part but the STM32G474**:
  their data sheets were not read, so the clock runs the HSI16 alone
  there (refused by name, `neg/clock_datasheet_unread.cpp`,
  `neg/clock_hse_datasheet_unread.cpp`); each part's data sheet read
  widens it.
- **Low-power run, Stop, Standby and Shutdown**: no sleep site on this
  stratum yet; ES0430 2.2.9 (no Standby with the HSE in bypass as SYSCLK)
  is that site's.
- **Code in RAM** (the CCM SRAM as a home for a fast path) and **the
  flash's write and erase** (ES0430 2.2.2 and 2.2.3 are that driver's):
  born with their first users.

Implemented but not bench-verified:

- **The AHB /2 step and its 1 us hold inside `apply()`**, on either
  rule: a transient no letter sees, and no pin shows (the MCO outputs
  SYSCLK and the oscillators, not HCLK, RM0440 7.2.15); the decision is
  proven at compile time, and the hold is a loop count read in the
  release disassembly (at least one cycle a turn).
- **The fetch figures in the single-bank layout**: the bench chip's
  DBANK is set and option bytes are not written on the bench; a chip
  with DBANK clear would measure them with letter i as it stands.
- **An HSE in bypass, an HSE other than 8 MHz, the PLL from the HSI16
  in range 2**: compiled and folded, not run; a board with such a clock
  would run letter f with the rung added.
- **The size of each crystal's pulling** (the 21 ppm assumed in the
  crystal bound): the LSE part's variant and the crystals' motional
  capacitance are not on the schematic or in the catalog; a third
  reference (a disciplined frequency counter on MCO, which outputs the
  HSE and the LSE) would split the two crystals' errors.
