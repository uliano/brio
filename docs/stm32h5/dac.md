# DAC (STM32H5)

This document is for a programmer who needs an analog output on the
STM32H5: a voltage on PA4 or PA5, a waveform played from a table at a
timer's pace with no CPU per sample, a triangle or a noise the converter
makes itself, a level held on a capacitor through Stop.
`brio/stm32h5/dac.hpp` holds `Dac`, the converter, a monostate (a class
with static state and no instances: DAC1 is the one DAC on every part the
stratum knows), with two channels, 0 on PA4 and 1 on PA5. A waveform is
played by `DmaLoopEngine` ([dma.md](dma.md)), the GPDMA's player.

The smallest use, a voltage on PA4: the setup once, then a level per
call (complete functions; `clock` is the tag object of the board file's
clock type, `board::Clock`, [clock.md](clock.md), initialized; SysTick
is not needed):

```cpp
#include "board.hpp"
#include "stm32h5/dac.hpp"
#include "util/analog.hpp"

constexpr board::Clock clock;

bool dac_setup() {
    if (!brio::Dac::init(clock)) {                    // the gate and HFSEL; false: ES0565 2.2.31's clock
        return false;
    }
    brio::Dac::claim_pad(0);                          // PA4 to analog mode
    // the pad, buffered: a load of 5 kOhm or more, 0.2 V .. VDDA - 0.2 V
    return brio::Dac::configure(0, {}) && brio::Dac::enable(0, true);   // enable() waits DAC1RDY, bounded
}

bool set_level(uint16_t mv, uint16_t vdda_mv) {
    return brio::Dac::write(0, brio::dac_code(mv, brio::Dac::steps, vdda_mv));   // one store
}
```

What decides correctness even there. The output is VREF+ x code / 4096
(RM0481 30.4.7), and on every bench board VREF+ is VDDA - so the code
for a voltage needs VDDA, which stm32h5/adc.hpp's `vdda_mv()` measures
([adc.md](adc.md)). A channel's mode, trigger and wave are written with
the channel disabled, and `configure()` refuses an enabled channel: the
setup runs once, and `write()` alone changes the level (letter `c` calls
`set_level()` twice). A buffered output cannot reach the rails (0.2 V to
VDDA - 0.2 V, DS14258 table 98); an unbuffered output reaches them but
has 10.3 to 16 kOhm of output impedance (table 98's RO), so it wants a
high-impedance load. And on the H562 and H563 the DAC reaches nothing
inside the chip: the on-chip connections other STM32 DACs have are
reserved codes in RM0481, and the one internal route the manual draws,
to ADC3, exists only on the H543/H553.

## Documents of record

RM0481 Rev 6 ch. 30 (30.4 the functional description, 30.7 the
registers), with table 306 (the triggers), table 308 (HFSEL), 11.8.44
(RCC_CCIPR5: ADCDACSEL and DACSEL), table 282 of ch. 28 (the DAC's
outputs on ADC3) and table 142 of ch. 16 (the DMA requests). DS14258
Rev 6 table 98 (the buffer's swing and impedance, tSETTLING, tWAKEUP,
tTRIM, the sample-and-hold figures, the draw on VREF+) and table 99 (the
accuracy). Errata: ES0565 Rev 9's system item 2.2.31, ES0621 Rev 3's
2.2.16 on the STM32H523. The vendor's DAC
library (STM32CubeH5's `stm32h5xx_hal_dac.c`) is not on the desk: the
examples that carry the ADC's do not carry it - a stated gap of the
method, below. Driver: `stm32h5/dac.hpp`; the player
`stm32h5/dma.hpp`'s `DmaLoopEngine`. Bench suite: `test_stm32h5_analog`
(letters `a`, `c`, `i`, `j`, `k`, `u`), shared with the ADCs and
VREFBUF. Family fixture `test/family_stm32h5/dac.cpp` and three
negatives under `brio check stm32h5`.

## What the silicon does

**Two channels, one pad each, and no way out but the pad on the
H562/H563.** DAC1_OUT1 is PA4 and DAC1_OUT2 is PA5 (table 303), shared
with the ADCs' channels 18 and 19. DAC_MCR.MODEx's codes 001, 011, 101
and 111 - "connected to on chip peripherals" on other STM32 DACs - are
reserved in RM0481 (30.7.16), and the ADC's interconnection (table 282)
wires the DAC's outputs only to ADC3, which the H562/H563 lack; on the
H543/H553 ADC3 reads them on its channels 18 and 19. Two other documents
disagree: DS14258 3.26 lists a "DAC output connection to on chip
peripherals", and table 98 a code 111 "(internal connection only)". The
driver follows the reference manual: the four modes are the pad with or
without the buffer, in normal or in sample-and-hold operation.
Channels count from 0 in brio and from 1 in the manual.

**The holding register and the output register.** A write lands in
DAC_DHRx (12 bits right- or left-aligned, 8 bits, both channels at once
in DHR12RD) and reaches DAC_DORx one bus cycle later with no trigger,
three cycles after a hardware trigger, one after a software trigger
(30.4.6, 30.4.8). The interface limits how often DOR may change: at an
AHB clock of 160 MHz or more DAC_MCR.HFSEL must be 0b10, and DOR then
changes at most once in 7 cycles (table 308) - `init()` writes HFSEL
from the clock. The settling of the output itself is tSETTLING, 2 to
3 us full scale buffered (table 98); the converter is specified to
1 Msps (table 303).

**The triggers and the DMA (30.4.8, 30.4.9).** TSELx's fifteen hardware
codes carry thirteen triggers (table 306: TIM1, 2, 4, 5, 6, 7, 8 and 15's
TRGO, LPTIM1 and LPTIM2, EXTI9, and two PLAY outputs; codes 9 and 10
carry nothing), beside the software's SWTRIGx. RM0481's two tables
disagree on PLAY (table 306's note says H533/H543, table 282 says
H543/H553); the device headers declare PLAY on the H543/H553, and the
driver follows the header. With DMAENx set, each hardware trigger moves
DHR to DOR and then requests the next sample - so "the very first data
has to be written to the DAC_DHRx before the first trigger". The request
is not queued: a trigger before the DMA has answered the last one sets
DMAUDRx, and the chapter has the channel keep converting old data until
both the DMA channel and the converter are set up again (the underrun);
on this silicon a request left standing is answered once the channel
serves it again, and the walk goes on ("Bench findings", letter `u`). In
the double-data mode (DMADOUBLEx) one 32-bit write carries two samples,
DHR and DHRB, and a request is raised every second trigger.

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

**The draw on VREF+.** Each enabled channel takes about 170 uA from
VREF+ buffered and 160 uA unbuffered (table 98's IDDV(DAC), typical). Where a board
feeds VREF+ through a resistor, enabling the DAC moves the reference the
ADC measures against ([adc.md](adc.md), "Bench findings": 20 mV on the
100-pin bench board).

**ES0565 2.2.31**: "the DAC output voltage might be incorrect when the DAC
kernel clock is different from rcc_hclk or sys_ck". ADCDACSEL is the ADCs'
field too ([adc.md](adc.md)); `init()` refuses while it names another
source, and the ADC's `AdcCommon::clock()` refuses another source while a
channel is enabled.

## The silicon's offer, and what this driver takes

| Offer | Taken? | Why |
|---|---|---|
| Two channels, buffered or unbuffered on the pad | yes | `DacMode`'s four codes |
| An on-chip connection | not on the H562/H563 | MODEx's internal codes are reserved in RM0481 (30.7.16); the ADC3 route of the H543/H553 needs no code the manual names |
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
increment, no call on the normal path (read in the release disassembly,
`GPDMA1_Channel0_IRQHandler`) - 24.1 cycles an interrupt with the
suite's tally around it, one interrupt a lap (a lap is the table: 26
samples in letter `i`), 0.9 cycles a sample. Under fourteen copy engines
(letter `j`) the same vector took 36.9 to 37.7 cycles an interrupt in
this image; two other builds, differing only in unrelated code, measured
35.5 to 36.0 and 42.7 to 43.1. Where the code lies moves the vector's
cost under contention, and why is not established ("Not covered yet").
The DMA moves one word a sample, or one word two samples in the
double-data mode.

## Types and verbs

### Vocabulary

`DacTrigger` with `dac_trigger_valid()`; `DacMode` - `pad_buffered`,
`pad_unbuffered`, `sample_hold_buffered`, `sample_hold_unbuffered` - with
`dac_mode_valid()`, `dac_mode_buffered()`, `dac_mode_sample_hold()`;
`DacWave` (`none`, `noise`, `triangle`) and `dac_wave_amplitude()`;
`DacHoldClock` (`lse`, `lsi`); `DacChannelConfig`, every field with its
default - `mode` (`pad_buffered`), `trigger_enable` (false: DOR follows
the write), `trigger` (`software`), `wave` (`none`), `amplitude` (0),
`dma` (false), `dma_double` (false), `signed_format` (false),
`underrun_interrupt` (false) - and `dac_channel_config_valid()`;
`DacFlag`, `dac_hfsel()` and `dac_update_cycles()`; the reserve's
`dac_present()` and `gpdma_dac_request(ch)` (2 and 3).

### The converter: `Dac`

- **Setup** (main context or one active object's handler - an active
  object is a brio task the kernel serves one event at a time;
  read-modify-writes): `init(clock)`, `release()`, `reset()`,
  `claim_pad(ch)`, `configure(ch, cfg)`, `enable(ch, on)` (waits DACxRDY,
  bounded), `hold_clock()`, `sample_hold(ch, sample, hold, refresh)`,
  `set_trim()`, `calibrate(clock, ch)` (up to 32 x 50 us, through
  `delay_us`: SysTick must be counting),
  `claim_stream<ch, Engine>(table, priority)`.
- **Data** (one store, any context): `write()`, `write_left()`,
  `write8()`, `write_dual()`, `write_double()`, `trigger()`,
  `trigger_both()`.
- **Readbacks** (one load): `code()` (DHR), `output()` (DOR),
  `enabled()`, `ready()`, `calibrating()`, `trim()`, `flags()`,
  `underrun()`, `output_is_b()`.
- **The vector**: `isr()` returns the armed underrun flags, cleared.

`claim_stream<ch, Engine>()` claims the engine's channel for dac<ch+1>'s
request for the whole image (util/dma_owner.hpp), binds it to DHR12Rx,
enables the channel's interrupt line, and writes the table's last sample
into DHR: the first trigger plays it, and the channel's first write is
the table's first sample, so the output runs last, first, second, ... -
a rotation of the table, no sample repeated.

## How to use it

### A waveform played for ever

TIM2's update paces DAC channel 0 at 500 ksps, a table of 26 levels
played by GPDMA1's channel 0 (an excerpt: `clock` the board's clock tag;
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
    brio::Dac::release();                             // a channel left enabled would make configure() refuse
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

// The channel's vector: claim_stream() enabled its interrupt line, so it
// must be bound.
extern "C" void GPDMA1_Channel0_IRQHandler() {
    const uint8_t f = Player::service();
    if ((f & Player::flag_error) != 0u) {
        (void)Player::abandon();                      // a transfer error: counted, the channel reset
    } else if ((f & Player::flag_complete) != 0u) {
        (void)Player::complete();                     // a lap counted
    }
}
```

The table is lent to the channel for as long as it plays. To stop:
first `Dac::release()`, which turns the DMA request off, then
`Player::stop()`, so no request is left standing behind the channel's
reset.

## Bench findings

Run on both boards (the STM32H562RGT6 and the STM32H562VGT6) with the
image as it stands: `z` ten times on each and letter `j` ten more on
each; where the boards differ both are given, the RGT6's first.

- **The loop through the pad** (letter `c`): a code read back by the ADC
  through PA4 and PA5 was within 3 LSB buffered (codes 300..3800) and
  within 5 unbuffered (64..4032), where the suite's derived bounds are 46
  and 32 (DS14258 table 99's DAC worst case, table 97's ADC worst case and
  the ADC's noise; [adc.md](adc.md)). With no trigger DOR read the
  written code at once. The smallest use's `dac_setup()` once and
  `set_level()` twice set the codes `dac_code()` gives for 1000 and
  2000 mV at the VDDA measured then (1239 to 1242 and 2477 to
  2484), and a second `configure()` on the enabled channel was refused.
- **The stream** (letter `i`): the ramp played at 500 ksps by the loop
  engine was read back by the ADC sample by sample, every one of 16384 in
  order, in the normal and in the double-data mode; 630 player laps, one
  interrupt each, no underrun.
- **Under contention** (letter `j`): the same with fourteen copy engines
  on the other GPDMA channels, whole on all 40 runs, no underrun, with the
  player at its default `low_weight_high` and the copies at
  `low_weight_low`. With the player at `low_weight_low` and the copies at
  `high` (printed, not judged) it completed no lap - fewer than the
  table's 26 beats reached the DAC - and DMAUDR1 was set, on all 40 runs;
  set up again after it, the stream was whole.
- **The waves and the format** (letter `k`): the triangle stepped 0..31
  over DHR by single steps, both ways; the noise read 0xAAA then 0xD55
  after DHR = 0 (figure 319's values); the signed format turned 0x7FF
  into 0xFFF and 0x800 into 0x000 (table 307). The other data formats,
  read back on DOR: DHR12L takes bits 15:4 and ignores the low four
  (0xABC0 to 0xABC), DHR8 the byte as DOR's top eight bits on both
  channels (0xA5 to 0xA50), and one DHR12RD store sets both channels
  (0x321 and 0xCDE), a code past 4095 refused - ten runs on each board.
- **The underrun interrupt** (letter `u`, ten runs of it and ten of `z`
  on each board): the player's channel held 100 us, DMAUDRIE1 set. The
  DAC's request is not queued (30.4.9): every trigger across the hold but
  the first, which issues the unanswered request, sets DMAUDR1, and the
  vector was entered 49 times across it (the bound 47 to 50 from the 50
  triggers), none before; `isr()` handed back DMAUDR1 and cleared it; DOR
  held the level the channel loaded last and then old data, at most two
  levels. After the hold the standing request is answered and the walk
  goes on, 26 levels in 1 ms with no underrun; with the vector closed
  DMAUDR1 stands at the hold's end. The program's recovery - `release()`,
  `claim_stream()`, `enable()`, the engine's `start()` - then walks the
  ramp with no underrun.
- **The user trimming** (letter `k`): it kept code 14 against the
  factory's 14 on the RGT6, and 10 or 11 against 10 on the VGT6.
- **Sample and hold** (letter `k`, printed): buffered on the LSE, sample
  20 periods, hold 50, refresh 5, with nothing on the pad but its own few
  picofarads: 2500 read back as 1820..1822 and 1853..1864 - the pad cannot
  hold a level between refreshes without a capacitor (table 98's CSH is
  0.1 to 1 uF).
- **The draw on VREF+** ([adc.md](adc.md), "Bench findings"): the two channels
  enabled lowered VREF+ by 20 mV on the 100-pin board, whose VREF+ comes
  from VDDA through 47 Ohm, and by nothing measurable on the LQFP64,
  which bonds VREF+ to VDDA.

## Not covered yet

Driver gaps, each with its reason:

- **The H503 and the H5Ex/H5Fx**: their manuals were not read; `Dac` is
  refused there by name (`neg/dac_manual_unread.cpp`).
- **The underrun's automatic recovery**: 30.4.9 asks for the channel and
  the converter to be set up again after an underrun, and the driver
  leaves that to the program (`release()`, `claim_stream()`,
  `enable()`, the engine's `start()`), as letter `u` does after its
  staged underrun.
- **The vendor's DAC library as an oracle**: not on the desk; the
  sequences were written from the chapter alone.

Implemented, not bench-verified - each with what would measure it:

- **Sample and hold holding a level**: a capacitor of 0.1 uF or more on
  PA4 (a wire on the bench), then the level read across Stop.
- **The update-rate limit of HFSEL** (7 AHB cycles at 250 MHz): a
  trigger faster than that, judged by DOR.
- **The other triggers**: a letter each, with its timer.
- **The player vector's cost under contention moving with the image's
  layout** (35.5 to 43.1 cycles across three builds, 24.0 to 24.1 in all
  of them without the load): unexplained; the instruction cache's miss monitor
  read across letter `j`'s window, image against image, would test
  whether the vector's lines are evicted between laps.
