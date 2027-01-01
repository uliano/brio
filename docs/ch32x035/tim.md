# TIM1 and TIM2 (CH32X035)

TIM1 and TIM2 of the CH32X035 and the CH32X033 are version 1 of ST's block, and
their driver and their document are the version's: **read
[../st/timer_v1.md](../st/timer_v1.md) first**, for what the silicon does, the
functions, the tasks, the examples and what a CH32 does otherwise ("On a CH32").
This page holds what the series decides around the block: what the two timers
have, their pads, vectors and DMA requests, the bits that are WCH's own, and what
was measured. TIM3 (chapter 13's general-purpose block) is another block and has
no driver here.

A program includes `ch32x035/tim.hpp` and writes `Tim<1>`, `Tim<2>`,
`TimPad<pad>` and the tasks. The smallest use, a forced level on a complementary
output's pad, the opening of the edge list under "How to use it":

```cpp
using T1 = brio::Tim<1>;
T1::init();
(void)T1::remap(1);                                    // C2N on PB0, C3N on PB1
(void)T1::output_channel(1, {.mode = brio::TimOutputMode::force_active, .preload = false,
                             .enable = false, .complementary_enable = true});
(void)T1::main_output(true);
T1::enable(true);                                      // the counter runs: the level reaches the pad
(void)brio::TimPad<brio::afio_tim1_pads(1).ch2n>::claim();
```

Three facts decide whether it works. The order of the last two lines: a timer
that has never run holds its outputs low whatever mode is written, so a pad
claimed before the first `enable(true)` is driven low until the counter runs. The
counter counts HCLK, with no bus prescaler in between, so every period and
compare value is in cycles of the clock type's rate, which must be a static one
(`tim_clock_hz(clock)`). And a pad of the debug port (PC18, PC19, which some
columns of both timers reach) is refused by `claim()` and `claim_input()` while
the probe owns the port.

## Documents of record

The CH32X035 reference manual V1.8 (12.1 for what the block has, 12.3 for its
modes, 12.4 for the registers, table 12-2 for the internal triggers, tables 12-3
and 12-4 for the maps; 8.3.2.1 for TIM1_RM and TIM2_RM; 9.2.3's figure 9-1 for
the requests; table 7-1 for the vectors).

Code: [brio/ch32x035/tim.hpp](../../brio/ch32x035/tim.hpp), the columns in
[brio/ch32x035/afio.hpp](../../brio/ch32x035/afio.hpp). Family fixture:
`test/family_ch32x035/tim.cpp`, under `brio check ch32x035`. Test suite:
`test_x035_tim`, with no wire, which judges what is this chip's: the reset
values, the levels at its pads, the links between the two timers, the vectors and
the DMA requests. The version's suite has no program here.

## What the series decides

- **Two timers alike**: TIM1 on the PB2 bus, TIM2 on the PB1 bus, both
  advanced-control: four channels, three complements, the break, the repetition
  counter, the slave controller, the encoder.
- **The internal triggers** (table 12-2): TIM1's ITR1 is TIM2's trigger output
  and TIM2's ITR0 is TIM1's.
- **The manuals disagree on the encoder's modes 1 and 2**: this one's 12.4.3 gives
  mode 1 the edges of TI2, while the driver's names give it TI1's, and no CH32 has
  been measured ([../st/timer_v1.md](../st/timer_v1.md), "On a CH32"). Mode 3
  counts both.
- **The pads are columns**: `remap(code)` writes TIM1_RM or TIM2_RM, and
  `afio_tim1_pads(code)` and `afio_tim2_pads(code)` name the pads. A code is
  refused beyond its field or where its column bonds no pad here. On the QFN20
  TIM1's C2N and C3N under code 1 are the only timer outputs that reach PB0 and
  PB1.
- **Four vectors a timer** (table 7-1): TIM1 at 34..37 (break, update,
  trigger/commutation, capture/compare), TIM2 at 38 (update) and 51..53
  (capture/compare, trigger/commutation, break).
- **The DMA requests are figure 9-1's** (measured, every row): TIM1's CC1..CC4 on
  channels 2, 3, 6 and 4 and its update on 5; TIM2's CC1..CC4 on 5, 7, 1 and 7
  and its update on 2. `compare_dma_channel(ch)` and `update_dma_channel` say
  them.
- **CTLR1 resets to 0x2000** (measured, both timers): bit 13, "Reserved" with a
  reset value of zero in 12.4.1, reads one, and is writable both ways. It is the
  CH32V00x's OE_MODE position, and it does here what that bit's name says for the
  state MOE leaves an output in: set, an output MOE disables floats; clear, it is
  driven at its idle level. `configure()` keeps it, and no verb moves it.
- **DMAADR reads CTLR1** out of reset: it is the burst's window onto the register
  DBA names, and DBA resets to zero.
- **The complementary output alone is OCxREF** (measured): CCxNE with CCxE clear
  puts OCxREF itself, through CCxNP, on OCxN with no dead time. CCxE and CCxNE
  together make OCxN the complement of OCx.

What the block has that no verb reaches, each with its reason, is under "Not
covered yet".

## How to use it

An edge list on C2N (PB0), streamed by DMA on CH2's own request - the
waveform a serial peer draws a frame with:

```cpp
using T1 = brio::Tim<1>;
using Edges = brio::DmaTxEngine<T1::compare_dma_channel(1), uint32_t>;   // channel 3
T1::init();
(void)T1::remap(1);                                    // C2N on PB0, C3N on PB1
(void)T1::output_channel(1, {.mode = brio::TimOutputMode::force_active, .preload = false,
                             .enable = false, .complementary_enable = true});
(void)T1::main_output(true);
T1::enable(true);                                      // the counter runs: the level reaches the pad
(void)brio::TimPad<brio::afio_tim1_pads(1).ch2n>::claim();
Edges::arm(T1::ccr_address(1), 0u, brio::DmaPriority::very_high);
// then, a list of absolute compare values: the counter stopped, the first
// value stored, the rest started on the engine, toggle mode, CC2DE, CEN
```

One pulse of `w` counts after `d`: `configure({.prescaler = 0, .period = d
+ w - 1, .one_pulse = true})`, `set_compare(ch, d)`, `output_mode(ch,
pwm1)`, `enable(true)` - the pad high, then low for `w` counts, then high
again with the counter stopped by the update.

## Bench findings

Taken with the family's own driver, which the version's has replaced, on the
CH32X035F8U6: CH3 on PB11, C2N and C3N on PB0 and PB1, TIM2's C2N on PB12, each
pad's level read off INDR, each edge placed by a sampler reading port B into a
buffer with interrupts masked, a sample every 9.01 HCLK cycles; the intervals
between flags stamped on the STK's cycle count.

- **The reset values** are tables 12-3 and 12-4's but for CTLR1, 0x2000
  on both timers, and DMAADR, which reads CTLR1 (above).
- **The shadow**: 47.87 to 48.10 HCLK cycles a count at PSC 47 over the
  runs (a 100 us window and its own reads), the same after PSC 0 was
  written with no update, 1.00 after UG.
- **The levels**: a never-run timer's C2N read low with the pad
  pre-charged high; on a running counter, forced active high and forced
  inactive low; stopped high, still high 500 us later and after a forced
  inactive written; CC2NP inverting; CH3 and C3N complementary at both
  forced levels.
- **MOE**: cleared, C2N kept a charge of either level; bit 13 cleared,
  the idle level OIS2N won against a charge of the other, both ways.
- **The toggle**: a free-running toggle at a period of 1000 counts put an
  edge every 1000 to 1001 cycles on the pad (twelve edges).
- **The edge list**: ten absolute compare values at PSC 2 (three cycles a
  count), the first stored and nine streamed by channel 3 on CH2's
  request, the intervals 600 to 6000 cycles - each on the pad within 6
  to 14 cycles of the counts asked over the runs, the sampler's grain 19;
  the same on C3N through channel 6.
- **The engine's edge**: lists of eight values at PSC 0 with every
  interval the same - every value taken down to intervals of 10 HCLK
  cycles, one value of eight at 8, 6 and 4. A DMA item costs six cycles
  on this controller ([dma.md](dma.md)) and the request rides the match:
  ten cycles is the shortest interval an edge list keeps.
- **One pulse**: 2398 cycles low for 2400 counts at PSC 0, to the
  sampler's grain; CEN clear after it and the pad back high.
- **The match modes**: active on match low then high, inactive on match
  high then low, frozen holding both levels, toggle low then high, PWM
  mode 2 low under the compare and high from it.
- **The requests**: every row of figure 9-1 for both timers moved three
  items for three matches (or updates), none before the enable; three UGs
  under UDE moved three items on each timer's update channel; CC2G on an
  output channel raised no CC2IF, counter stopped or running.
- **The repetition counter** (thirty-two runs): on both
  timers one update in RPTCR + 1 periods - edge-aligned at RPTCR 0, 1, 4
  and 255 (100 us to 25.6 ms), centre-aligned at 0, 1 and 3, where an
  overflow and an underflow count one each - every interval within -208
  to +248 cycles of the counts over 616 intervals. Centre-aligned at an
  even RPTCR the updates alternate between overflow and underflow; at an
  odd one every update falls on the underflow, the counter counting up
  after it.
- **Centre-aligned counting's flag policies**: with ATRLR 500 and a
  compare of 200 at 1 MHz, CC1IF 1000 us apart and only counting down
  under CMS 01, only counting up under 10; under 11 on both, the gaps
  alternating 600 and 400 us.
- **The down counter**: an underflow and a compare's CC1IF once a
  period of ATRLR + 1 counts, DIR reading down; `configure()` starts it
  at ATRLR and the first underflow comes 48160 to 48244 cycles after
  `enable()`, a whole period of 48000. Left to
  `configure()`'s UG on the stopped counter it stood at 0 and the first
  underflow came after one count.
- **UDIS and URS**: `configure()` asked for UDIS counts at the
  prescaler asked (48.0 cycles a count at PSC 47) - with UDIS stored
  before its UG the counter ran at the reset's PSC 0; under UDIS no UIF
  over three overflows and a PSC written meanwhile not taken; UDIS cleared, UIF at the next overflow and the
  new PSC (24.0 cycles a count). URS set: a UG raised no UIF and its new
  PSC was taken; overflows still raised UIF a period apart.
- **TIM2's outputs on a pad**: C2N reaches PB12 under
  TIM2_RM 101 and under 110 - forced active high, forced inactive low,
  CC2NP inverting, a toggle at a period of 1000 putting an edge every
  1001 cycles on the pad. Both codes put channel 1's CH1 and C1N on the
  debug port's PC19 and PC18: the suite never enables channel 1 nor
  claims those pads, and the probe attached as before after every run.

## Not covered yet

Driver gaps, each with its reason:

- **CMP_BK** (CTLR1 bit 12, TIM1), a comparator as the break input: the
  comparators (RM ch. 17) have no driver here, and the bit chooses between two of
  them.
- **CAPLVL and CAPOV** (CTLR1 bits 15 and 14), the captured level and the
  overflow's mark: they serve a capture of both edges, which this driver refuses,
  and no program of this stratum asks for the level of one edge.
- **SPEC's alternate enable** (PWM_EN, PWM_OCx, TOGGLE at 0x50): the register's
  two sentences do not say what it alternates; born with a user that needs it and
  a measurement of it.
- **TIM3** (chapter 13): another block, born with its first user.

Implemented but not bench-verified:

- **Everything, in this form**: no CH32 has run the version's driver, and the
  figures above are the family's earlier one's.
- **What the version's driver brought here**: the captures and the meters, the
  slave controller and the trigger output, the external trigger, the encoder, the
  break and the dead time, the commutation event, the DMA burst, the tasks. They
  are judged on the block's model, with a CH32's habits. A second timer and a
  jumper would measure them on this chip.
- **Every package but the QFN20**: the columns are data for all seven parts and
  the family check compiles every pad each package bonds; the bench has a
  CH32X035F8U6 alone.
