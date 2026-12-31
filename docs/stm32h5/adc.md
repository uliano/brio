# ADC (STM32H5)

The STM32H5's analog-to-digital converters are version 3 of ST's block,
and their driver and their document are the version's: **read
[../st/adc_v3.md](../st/adc_v3.md) first**, for the smallest use, what the
silicon does, the types and verbs, the examples, the costs and the suite.
This page holds what the STM32H5 decides around the block: which converters
a part has, the clocks they may run on, which pad is which channel, the
internal sources with their times, the triggers, and what was measured on
the bench boards.

A program includes `stm32h5/adc.hpp` and writes `Adc<n>`, `AdcCommon<n>`,
`AnalogIn<Pin, channel>` and `AnalogDiff<Pos, Neg, channel>`. Two facts of
this page decide whether it works: the converter's clock, which the board's
clock type settles and `init()` checks, and the kernel clock's selector,
which the DAC shares.

## Documents of record

RM0481: chapter 28, with table 279 (which converter has what) and table 282
(the internal channels and the triggers); 11.8.20 and 11.8.27 (the gates
and resets), 11.8.44 (RCC_CCIPR5.ADCDACSEL); table 142 of chapter 16 (the
DMA requests). DS14258 Rev 6 (the STM32H562 and H563): the pinout table's
"additional functions" column (the pads), table 20 (VCORE per voltage
scale), table 21 (the converter's clock ceiling per voltage scale), tables
26 and 27 (VREFINT, VREFINT_CAL's address), table 95 (the converter's clock,
the regulator, the trigger's latency), table 96 (the minimum sampling
times), table 97 (the accuracy), tables 100 and 101 (the temperature sensor
and its two factory words), tables 103 and 104 (VDDCORE and VBAT), table 98
(the DAC's draw on VREF+). DS14540 table 13: the STM32H523's pads. Errata:
ES0565 Rev 9, 2.7.1 to 2.7.6 (the block's, answered on the version's page)
and the system's 2.2.31; ES0621 Rev 3's 2.6.1 to 2.6.6 and 2.2.16, the same
items, on the STM32H523.

Code: `stm32h5/adc.hpp`, the family's table of facts and the names, over
`stm32h5/device_tables.hpp`, which reads what each part has off its device
header; the reference vocabulary is `stm32h5/vref.hpp`'s
([vref.md](vref.md)). Family fixture: `test/family_stm32h5/adc.cpp` and the
units that must not compile, under `brio check stm32h5`. Test suites: the
version's, `test_st_adc_v3`, which no STM32H5 has run
([../st/adc_v3.md](../st/adc_v3.md), "The suite"); `test_stm32h5_analog`,
shared with the DAC and VREFBUF, for the clock the two share and the stream
under a loaded DMA. A letter below is that one's: one command key of its
console and the group of verdicts it runs.

## The converters

| | ADC1 | ADC2 | ADC3 |
|---|---|---|---|
| on which parts | every part here | every part here | STM32H543, STM32H553 |
| base address | 0x4202 8000 | 0x4202 8100 | 0x4202 D800 |
| common block | 0x4202 8300, shared | the same | 0x4202 DB00, its own |
| clock gate and reset | AHB2ENR and AHB2RSTR, ADC | the same bit | ADC3 |
| interrupt line | 37 | 69 | 149 |
| GPDMA request (table 142) | 0 | 1 | 142 |
| in a dual mode | the master | the slave | no |

Every type refuses, by name, the parts whose manual was not read: the H503
and the H5Ex and H5Fx (`neg/adc_manual_unread.cpp`).

## The clock

The converter runs at 1.5 to 75 MHz (DS14258 table 95) and, below that, at
most 125, 100, 75 or 50 MHz at the voltage scales VOS0 to VOS3 (table 21).
`init()` checks all three against the clock type's rate and scale. At 250
MHz HCLK (VOS0) the default, the synchronous HCLK / 4, gives 62.5 MHz. A
clock type at 100 MHz or less runs at VOS3, where the converter may not
exceed 50 MHz.

The kernel road takes what RCC_CCIPR5.ADCDACSEL selects: HCLK, SYSCLK,
PLL2's R output, the HSE, the HSI or the CSI. `AdcCommon::clock()` and
`init()` refuse a source that does not run. PLL2's R output is a source
where the program's `Clock` type runs it (`PllOutputs`,
[clock.md](clock.md)): its rate is the type's.

**The selector is the DAC's as well**, and the DAC's output is wrong on a
kernel clock other than HCLK or SYSCLK (ES0565 2.2.31). Both sides refuse:
`AdcCommon::clock()` answers false for PLL2's R, the HSE, the HSI and the
CSI while a DAC channel is enabled (letter `a`), and `stm32h5/dac.hpp`'s
`init()` while the field names one of them ([dac.md](dac.md)).

The regulator starts in 10 us at most (table 95), which `init()` waits.

**The fastest rate.** 15 ADC cycles a conversion: 4.17 Msps at 62.5 MHz;
5.00 Msps at table 95's 75 MHz, which PLL2's R gives through PRESC / 1.
Neither was measured. The table's note 4 scopes its rates to BGA packages,
and the bench chips are all LQFP.

## The pads

DS14258's map for the STM32H562 and H563, and DS14540 table 13's for the
STM32H523, the same. Both converters see every pad on the same channel.

| Channel | Pad | Its negative input (INN) |
|---|---|---|
| 0 | PA0 | - |
| 1 | PA1 | PA0 |
| 2 | PF11 on ADC1, PF13 on ADC2 | PF12 on ADC1, PF14 on ADC2 |
| 3 | PA6 | PA7 |
| 4 | PC4 | PC5 |
| 5 | PB1 | PB0 |
| 6 | PF12 on ADC1, PF14 on ADC2 | - |
| 7 | PA7 | - |
| 8 | PC5 | - |
| 9 | PB0 | - |
| 10 | PC0 | PC1 |
| 11 | PC1 | PC2 |
| 12 | PC2 | PC3 |
| 13 | PC3 | - |
| 14 | PA2 | - |
| 15 | PA3 | - |
| 18 | PA4 | PA5 |
| 19 | PA5 | - |

- Neither the LQFP64 nor the LQFP100 bonds the pads of channels 2 and 6. The
  STM32H523's LQFP48 bonds PA0 to PA7, PB0 and PB1.
- A channel number that is not the pad's is a compile error where the map
  was read (`adc_pads`). On the other parts `AnalogIn` takes the number from
  the caller.
- **The negative input is not the next channel's pad**, as it is on other
  STM32s: PA0 is channel 1's, PA7 channel 3's.
- **Channel 0's pad has a switch**, ADC1_OR.OP0, for ADC1 and ADC2 both
  (28.6.23). The driver closes it whenever channel 0, or channel 1
  differential, is named.
- PA4 and PA5 are also the DAC's outputs: channel 18 differential is one
  output against the other.

## The internal sources

| Source | Channel | Start-up | Minimum sampling | Where from |
|---|---|---|---|---|
| `temperature` | 16 on ADC1 | 25.2 us | 9 us | table 100 |
| `vrefint` | 17 on ADC1 | 4.4 us | 4.3 us | table 26 |
| `vbat`, a quarter of VBAT | 16 on ADC2 | - | 9 us | table 104 |
| `vddcore` | 17 on ADC2 | - | 1 us | table 103 |

ADC3 has all of them and the DAC's two outputs, on channels 14 to 19.
VDDCORE is woken by ADC2's own ADC_OR.OP0, which `internal()` sets. **The
battery's divider loads the battery** through 4 x 26 kOhm while it is on:
enable it, convert, disable it.

The factory's words are raw conversions at VDDA = VREF+ = 3.3 V: VREFINT_CAL
at 30 C (0x08FF F810), TS_CAL1 at 30 C and TS_CAL2 at 130 C (0x08FF F814,
0x08FF F818), in the flash's read-only area. **A load from that area faults
while the instruction cache caches it.** The board clock's default enables
the cache together with an MPU region that excludes the area
([clock.md](clock.md)); with the cache off the words are readable as well.
`AdcFactory::readable()` answers which holds, and `vdda_mv()` answers 0 where
they are not.

## The triggers

`AdcTrigger` and `AdcInjectedTrigger` are table 282's codes by name; a
reserved code is refused. PLAY's exist on the STM32H543 and H553 alone.

## Bench findings

Measured on an STM32H562RGT6 and an STM32H562VGT6 at 250 MHz, the RGT6's
figure first where the two differ. What was measured of the block itself is
on the version's page.

- **The regulator.** The calibration and the enable succeeded after the 10
  us on every run; the vendor's library waits 20.
- **The factors of the calibration**: 0x3C in both modes on the RGT6, 0x48
  to 0x49 on the VGT6.
- **The internal channels**: VDDA through VREFINT 3298 to 3302 mV and 3307
  mV; the junction 28.0 to 28.8 C and 26.7 to 27.1 C; VDDCORE at VOS0 1358
  to 1362 and 1356 to 1364 mV (table 20's 1.30 to 1.40 V); VBAT 3244 to 3248
  and 3296 to 3300 mV.
- **PLL2's R output at 48 MHz through PRESC / 1**: a VREFINT conversion of
  653 cycles takes the time 48 MHz gives it to within 0.2 %, and VDDA reads
  the same as on the synchronous road (`test_stm32h5_pll` letter `e`,
  [clock.md](clock.md)).
- **The DAC moves the reference, on the 100-pin board alone.** VREFINT read
  1506 to 1507 with the DAC off and 1515 to 1517 with its two channels on:
  VREF+ 3307 to 3309 mV against 3287 to 3289 mV. On the RGT6 both states read
  the same (1507 to 1510, 3298 to 3304 mV). The 100-pin board feeds VREF+
  from VDDA through 47 Ohm, and each enabled DAC channel draws about 170 uA
  from VREF+ (DS14258 table 98's IDDV(DAC), typical): 2 x 170 uA x 47 Ohm is
  16 mV, beside the 20 mV measured. The LQFP64 bonds VREF+ to VDDA inside the
  package. A VREF+ measured with the DAC off is therefore 0.6 % high for
  conversions taken with it on, on that board: measure the reference with the
  DAC in the state the conversions will see.
- **The loop through the pads is a few counts, not the bound's 46** (letter
  `c`): the DAC's code read back through PA4 and PA5, buffered over codes 300
  to 3800, at most 3 counts off on both boards; unbuffered, codes 64 to 4032
  sampled 640.5 cycles, at most 5 and 4. The bound - 46 buffered, 32
  unbuffered - is DS14258 table 99's DAC worst case plus table 97's ADC worst
  case plus five standard deviations of the ADC's noise (and, unbuffered, the
  pad's leakage through the DAC's output impedance); table 97's figures are
  characterized on BGA packages.
- **The stream** (letter `i`): 16384 samples at 500 ksps, every one the
  ramp's next level, none off a level, no overrun; 32 ring laps, 64 ring
  interrupts; the same in the DAC's double-data mode. The pace is the
  test's: each 2 us period gives the DAC 1.5 us after its update before the
  conversion starts.
- **What the stream costs.** The ring's channel interrupts at the half and at
  the end of the ring, two interrupts a lap of 512 samples, and its vector is
  a load of the engine's armed flags, a load of GPDMA_CxSR, a store into
  CxFCR and the lap count's increment, no call on the normal path: 23.5 to
  23.6 cycles an interrupt with the suite's own tally around it (two DWT
  loads and two counters), 0.09 cycles a sample. Under fourteen copy engines
  30.8 to 32.3 cycles an interrupt, the same two a lap.
- **Under contention** (letter `j`): the same stream with fourteen copy
  engines - every other channel of both GPDMA controllers, 2-Kbyte blocks
  back to back at `low_weight_low`, 7402 to 7407 blocks (some 15 Mbytes)
  during the 32.8 ms - whole on all 40 runs, two ring interrupts a lap; each
  engine's last block was exact and no transfer error was counted. With the
  priorities reversed - the ring and the DAC's player at `low_weight_low`,
  the copies at `high` (printed, not judged) - the ring received no sample in
  39 of the 40 runs and one sample in the other, before the run's time limit
  of 26 ms, and OVR was set. The stream set up again after it was whole every
  time. The priority is chosen per peripheral, at `claim_stream()`
  ([dma.md](dma.md), "The priority rule here").

## Not covered yet

- **The H503 and the H5Ex/H5Fx**: their manuals were not read; every type
  here is refused there by name.
- **The pad map of the H533, H543/H553 and H573**: their data sheets were not
  read; `AnalogIn` takes the channel from the caller there, and 28.4.7's
  caution is not judged.
- **The driver in its present form has not run on this family's silicon.**
  `test_st_adc_v3` needs no wire on any of the three bench boards.
- **ADC3 (the H543/H553)**: compiled on both headers; a board with one.
- **Channel 0 and ADC1_OR.OP0**: PA0 is free on both STM32H562 boards; a
  level on it (a wire from a driven pad, or a jumper from PA4).
- **The stream at the driver's ceiling**: a source that changes faster than
  the DAC's 1 Msps.
- **The ring vector's cost under contention moving with the image's layout**:
  30.8 to 32.3 cycles an interrupt in one image, 30.1 to 31.4 in one that
  differed in unrelated code; unexplained, as is the player's larger move
  ([dac.md](dac.md)). Letter `j` reads the instruction cache's monitors
  across its window: 227 to 230 misses against some 4.8 million hits on both
  boards, the ring's vector at 34 to 36 cycles an entry by the suite's tally;
  the same reading in an image whose figure moves would test whether the
  vector's lines are evicted between laps.
