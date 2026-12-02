# DAC (STM32H5)

This document is for a programmer who needs an analog output on the
STM32H5: a voltage on PA4 or PA5, a waveform played from a table at a
timer's pace with no CPU per sample, a triangle or a noise the converter
makes itself, a level held on a capacitor through Stop.
`brio/stm32h5/dac.hpp` holds `Dac`, the converter, a monostate (a class
with static state and no instances: DAC1 is the one DAC on every part the
stratum knows), with two channels, 0 on PA4 and 1 on PA5. A waveform is
played by `DmaLoopEngine` ([dma.md](dma.md)), the GPDMA's player.

The smallest use, a voltage on PA4 (a complete function; `clock` is the
board's clock task, initialized, and SysTick is not needed):

```cpp
#include "board.hpp"
#include "stm32h5/dac.hpp"
#include "util/analog.hpp"

constexpr board::Clock clock;

bool set_level(uint16_t mv, uint16_t vdda_mv) {
    if (!brio::Dac::init(clock)) {                    // the gate and HFSEL; false: ES0565 2.2.31's clock
        return false;
    }
    brio::Dac::claim_pad(0);                          // PA4 to analog mode
    // the pad, buffered: a few kOhm of load, 0.2 V .. VDDA - 0.2 V
    if (!brio::Dac::configure(0, {}) || !brio::Dac::enable(0, true)) {
        return false;                                 // enable() waits DAC1RDY, bounded
    }
    return brio::Dac::write(0, brio::dac_code(mv, brio::Dac::steps, vdda_mv));
}
```

What decides correctness even there. The output is VREF+ x code / 4096
(RM0481 30.4.7), and on both bench boards VREF+ is VDDA - so the code
for a voltage needs VDDA, which stm32h5/adc.hpp's `vdda_mv()` measures
([adc.md](adc.md)). A channel's mode, trigger and wave are written with
the channel disabled, and `configure()` refuses otherwise. A buffered
output cannot reach the rails (0.2 V to VDDA - 0.2 V, DS14258 table 98);
an unbuffered one can, through 13 kOhm. And on this part the DAC reaches
nothing inside the chip but through its pad: the on-chip connections
other STM32 DACs have are reserved codes here.

## Documents of record

RM0481 Rev 6 ch. 30 (30.4 the functional description, 30.7 the
registers), with table 306 (the triggers), table 308 (HFSEL), 11.8.44
(RCC_CCIPR5: ADCDACSEL and DACSEL) and table 142 of ch. 16 (the DMA
requests). DS14258 Rev 6 table 98 (the buffer's swing and impedance,
tSETTLING, tWAKEUP, tTRIM, the sample-and-hold figures) and table 99 (the
accuracy). Errata: ES0565 Rev 9's system item 2.2.31. The vendor's DAC
library (STM32CubeH5's `stm32h5xx_hal_dac.c`) is not on the desk: the
examples that carry the ADC's do not carry it - a stated gap of the
method, below. Driver: `stm32h5/dac.hpp`; the player
`stm32h5/dma.hpp`'s `DmaLoopEngine`. Bench suite: `test_stm32h5_analog`
(letters `c`, `i`, `j`, `k`), shared with the ADCs and VREFBUF. Family
fixture `test/family_stm32h5/dac.cpp` and three negatives under
`brio check stm32h5`.

## What the silicon does

**Two channels, one pad each, and no way in but the pad.** DAC1_OUT1 is
PA4 and DAC1_OUT2 is PA5 (table 303), shared with the ADCs' channels 18
and 19. DAC_MCR.MODEx's codes 001, 011, 101 and 111 - "connected to on
chip peripherals" on other STM32 DACs - are reserved on this part
(30.7.16), and the ADC's interconnection (table 282) gives the DAC's
outputs to ADC3 alone, the H543/H553's. So the four modes are the pad
with or without the buffer, in normal or in sample-and-hold operation.
Channels count from 0 in brio and from 1 in the manual.

**The holding register and the output register.** A write lands in
DAC_DHRx (12 bits right- or left-aligned, 8 bits, both channels at once
in DHR12RD) and reaches DAC_DORx one bus cycle later with no trigger,
three cycles after a hardware trigger, one after a software trigger
(30.4.6, 30.4.8). The interface limits how often DOR may change: at an
AHB clock above 160 MHz DAC_MCR.HFSEL must be 10, and DOR then changes
at most once in 7 cycles (table 308) - `init()` writes HFSEL from the
clock. The settling of the output itself is tSETTLING, 2 to 3 us full
scale buffered (table 98); the converter is specified to 1 Msps (table
303).

**The triggers and the DMA (30.4.8, 30.4.9).** TSELx's fifteen hardware
codes carry thirteen triggers (table 306: TIM1, 2, 4, 5, 6, 7, 8 and 15's
TRGO, LPTIM1 and LPTIM2, EXTI9, and two PLAY outputs; codes 9 and 10
carry nothing), beside the software's SWTRIGx. Table 306's note gives
PLAY to the H533/H543 and the ADC's table 282 to the H543/H553; the
driver offers PLAY's codes where the device header declares the block,
the H543/H553. With DMAENx set, each hardware
trigger moves DHR to DOR and THEN requests the next sample - so "the very
first data has to be written to the DAC_DHRx before the first trigger".
The request is not queued: a trigger before the DMA has answered the last
one sets DMAUDRx, and the channel keeps converting old data until both
the DMA channel and the converter are set up again (the underrun). In the
double-data mode (DMADOUBLEx) one 32-bit write carries two samples, DHR
and DHRB, and a request is raised every second trigger.

**The waves (30.4.10, 30.4.11).** A triangle counter or a 12-bit LFSR
(preloaded 0xAAA) is added to DHR at each trigger; both need TENx and
their amplitude (MAMPx) is written before the enable.

**Sample and hold (30.4.12).** The converter samples onto a capacitor,
then turns off and leaves the pad high-impedance, refreshing at
intervals timed in periods of the LSE or the LSI (RCC_CCIPR5.DACSEL):
the mode that runs in Stop.

**The buffer's offset (30.4.13).** Factory-trimmed (DAC_CCR.OTRIMx loaded
at reset); a user trimming makes the buffer a comparator against VREF+/2
and sweeps OTRIM until CAL_FLAG rises, tTRIM (50 us) between a code and
its reading.

**ES0565 2.2.31**: "the DAC output voltage might be incorrect when the DAC
kernel clock is different from rcc_hclk or sys_ck". ADCDACSEL is the ADCs'
field too ([adc.md](adc.md)); `init()` refuses while it names another
source.

## The silicon's offer, and what this driver takes

| Offer | Taken? | Why |
|---|---|---|
| Two channels, buffered or unbuffered on the pad | yes | `DacMode`'s four codes |
| An on-chip connection | not on this part | MODEx's internal codes are reserved here (30.7.16) |
| Sample and hold on the LSE or LSI | yes | `sample_hold()`, `hold_clock()` |
| The thirteen hardware triggers, the software trigger | yes | `DacTrigger`; PLAY's only where the device header declares PLAY |
| DMA a trigger, the underrun flag | yes | `claim_stream<ch, Engine>()` over `DmaLoopEngine`: no CPU between laps, one interrupt a lap |
| The double-data mode | yes | two samples a request: the requests a sample halved (letter `i`) |
| The triangle and the noise | yes | `DacWave` |
| The signed format | yes | `signed_format` |
| HFSEL | yes, always | written by `init()` from the clock, never left to the caller |
| The user trimming | yes | `calibrate()` |
| 12-bit left, 8-bit and dual writes | yes | `write_left()`, `write8()`, `write_dual()` |
| The underrun interrupt | yes | `underrun_interrupt`, `isr()` |

## The cost

A level is one store (`write()`), a software trigger one store. A
waveform played by the loop engine costs no CPU between laps: the
player's vector runs once a lap of the table - a load of its armed
flags, a load of GPDMA_CxSR, a store into CxFCR and the lap count's
increment, no call on the normal path - 24 cycles an entry with the
suite's tally around it, one entry for 26 samples, 0.9 cycles a sample at
500 ksps (letter `i`); 35.5 to 36.0 cycles an entry under fourteen copy
engines (letter `j`) - and 42.6 to 43.1 in an image that differs from the
final one only in a print of letter `b`, the vector's cost under
contention moving with where the image's code lies. The DMA moves one word a sample, or one word two
samples in the double-data mode.

## Types and verbs

### Vocabulary

`DacTrigger` with `dac_trigger_valid()`, `DacMode` with
`dac_mode_valid()`, `dac_mode_buffered()`, `dac_mode_sample_hold()`,
`DacWave` and `dac_wave_amplitude()`, `DacHoldClock`,
`DacChannelConfig` and `dac_channel_config_valid()`, `DacFlag`,
`dac_hfsel()` and `dac_update_cycles()`; the reserve's `dac_present()`
and `gpdma_dac_request(ch)` (2 and 3).

### The converter: `Dac`

- **Setup** (main context or one active object's handler; read-modify-
  writes): `init(clock)`, `release()`, `reset()`, `claim_pad(ch)`,
  `configure(ch, cfg)`, `enable(ch, on)` (waits DACxRDY, bounded),
  `hold_clock()`, `sample_hold(ch, sample, hold, refresh)`,
  `set_trim()`, `calibrate(clock, ch)` (up to 32 x 50 us),
  `claim_stream<ch, Engine>(table, priority)`.
- **Data** (one store, any context): `write()`, `write_left()`,
  `write8()`, `write_dual()`, `write_double()`, `trigger()`,
  `trigger_both()`.
- **Readbacks** (one load): `code()` (DHR), `output()` (DOR),
  `enabled()`, `ready()`, `calibrating()`, `trim()`, `flags()`,
  `underrun()`, `output_is_b()`.
- **The vector**: `isr()` returns the armed underrun flags, cleared.

`claim_stream<ch, Engine>()` claims the engine's channel for dac<ch+1>'s
request for the whole image (util/dma_owner.hpp), binds it to DHR12Rx
and writes the table's LAST sample into DHR: the first trigger plays it,
and the channel's first write is the table's first sample, so the output
is the table's cycle with no sample twice.

## How to use it

### A waveform played for ever

TIM2's update paces DAC channel 0 at 500 ksps, a table of 26 levels
played by GPDMA1's channel 0 (an excerpt: `clock` the board's clock task;
the table is filled before; letter `i` of the suite has it whole):

```cpp
using Player = brio::DmaLoopEngine<1, 0, uint32_t>;  // GPDMA1 channel 0, word beats
alignas(4) uint32_t ramp[26];                         // one 12-bit code a word

bool play() {
    using T2 = brio::Tim<2>;
    T2::init();
    if (!T2::configure({.prescaler = 0, .period = 499}) || !T2::master(brio::TimMasterMode::update)) {
        return false;
    }
    brio::Dac::release();
    if (!brio::Dac::init(clock)) {
        return false;
    }
    brio::Dac::claim_pad(0);
    if (!brio::Dac::configure(0, {.trigger_enable = true, .trigger = brio::DacTrigger::tim2_trgo, .dma = true}) ||
        !brio::Dac::claim_stream<0, Player>(ramp) || !brio::Dac::enable(0, true) || !Player::start(ramp)) {
        return false;
    }
    T2::enable(true);                                 // each update: DHR to DOR, then the next word
    return true;
}
// the channel's vector: on Player::service()'s flag_complete, Player::complete() counts a lap
```

The table is lent to the channel for as long as it plays. To stop:
`Dac::release()` (the DMA request off first), then `Player::stop()`.

## Bench findings

Run on both boards (the STM32H562RGT6 and the STM32H562VGT6) with the
final image: `z` ten times on each and letter `j` ten more on each.

- **The loop through the pad** (letter `c`): a code read back by the ADC
  through PA4 and PA5 was within 4 LSB buffered (codes 300..3800) and
  within 5 unbuffered (64..4032), where the two data sheets' worst cases
  add to 50 and 40. With no trigger DOR read the written code at once.
- **The stream** (letter `i`): the ramp played at 500 ksps by the loop
  engine was read back by the ADC sample by sample, every one of 16384 in
  order, in the normal and in the double-data mode; 630 player laps, one
  interrupt each, no underrun.
- **Under contention** (letter `j`): the same with fourteen copy engines
  on the other GPDMA channels, whole on all 40 runs, no underrun, with the
  player at its default `low_weight_high` and the copies at
  `low_weight_low`. With the player at `low_weight_low` and the copies at
  `high` it underran on all 40 runs (DMAUDR1 set, nothing played); set up
  again after it, the stream was whole.
- **The waves and the format** (letter `k`): the triangle stepped 0..31
  over DHR by single steps, both ways; the noise read 0xAAA then 0xD55
  after DHR = 0 (figure 319's values); the signed format turned 0x7FF
  into 0xFFF and 0x800 into 0x000 (table 307).
- **The user trimming** (letter `k`): it kept code 14 against the
  factory's 14 on the RGT6, and 11 against 10 on the VGT6.
- **Sample and hold** (letter `k`, printed): buffered on the LSE, sample
  20 periods, hold 50, refresh 5, with nothing on the pad but its own few
  picofarads: 2500 read back as 1819..1822 (RGT6) and 1851..1862 (VGT6) -
  the pad cannot hold a level between refreshes without a capacitor
  (table 98's CSH is 0.1 to 1 uF).

## Not covered yet

Driver gaps, each with its reason:

- **The H503 and the H5Ex/H5Fx**: their manuals were not read; `Dac` is
  refused there by name (`neg/dac_manual_unread.cpp`).
- **The underrun's automatic recovery**: an underrun stops the stream
  until both the channel and the converter are set up again (30.4.9), and
  the driver leaves that to the program (`release()`, `claim_stream()`,
  `enable()`, the engine's `start()`), as letter `j` does after its
  starved run.
- **The vendor's DAC library as an oracle**: not on the desk; the
  sequences were written from the chapter alone.

Implemented, not bench-verified - each with what would measure it:

- **The dual write (DHR12RD), the 12-bit left and the 8-bit writes**: a
  letter reading DOR after each.
- **The underrun interrupt**: the starved run of letter `j` with
  DMAUDRIE set and the vector counted.
- **Sample and hold holding a level**: a capacitor of 0.1 uF or more on
  PA4 (a wire on the bench), then the level read across Stop.
- **The update-rate limit of HFSEL** (7 AHB cycles at 250 MHz): a
  trigger faster than that, judged by DOR.
- **The other triggers**: a letter each, with its timer.
