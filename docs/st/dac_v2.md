# ST's DAC, versions 2, 4, 6 and 7

This document is for a programmer who needs an analog output on an STM32: a
voltage on a pad, a waveform played from a table at a timer's pace with no
CPU a sample, a triangle, a noise or a ramp the converter makes itself, a
threshold for a comparator. It is the document of the driver
`brio/st/dac_v2.hpp`, one source for four versions of the block:

| | version 2 | version 4 | version 6 | version 7 |
|---|---|---|---|---|
| carried by | STM32F4 | STM32G0 | STM32H5 | STM32G4 |
| bits of a trigger's code | 3 | 4 | 4 | 4 |
| output kept off the pad, led to blocks inside | no | yes | reserved codes | yes |
| sample-and-hold | no | yes | yes | yes |
| trimming of the buffer's offset | no | yes | yes | yes |
| flag "the output is ready" | no | no | yes | yes |
| signed samples, two samples a request | no | no | yes | yes |
| sawtooth, with a trigger of its own | no | no | no | yes |

A program never names a version. It includes its family's `dac.hpp` and
writes `Dac`, or `Dac<n>` where a part has several converters. What a version
lacks is not there: asking for it does not compile. What a family decides
around the block, its pads, triggers, clocks and DMA places, is on the
family's page:
[STM32F4](../stm32f4/dac.md), [STM32G0](../stm32g0/dac.md),
[STM32G4](../stm32g4/dac.md), [STM32H5](../stm32h5/dac.md).

The smallest use, a voltage on PA4 (an excerpt: `clock` is the board's clock
object, initialized; on the STM32G4 `Dac` is `brio::Dac<1>`):

```cpp
bool dac_setup() {
    if (!brio::Dac::init(clock)) {
        return false;
    }
    brio::Dac::claim_pad(0);                                            // PA4 to analog mode
    (void)brio::Dac::write(0, 0);                                       // a code before the mode
    return brio::Dac::configure(0, {}) && brio::Dac::enable(0, true);   // the pad, buffered
}

bool set_level(uint16_t mv, uint16_t vref_mv) {
    return brio::Dac::write(0, brio::dac_code(mv, brio::Dac::steps, vref_mv));   // one store
}
```

What decides correctness even there:

- **A code is written before the mode is.** On the STM32G071 and STM32G081 a
  channel whose mode is set to another than the first before any code was
  written has an invalid output (ES0418 2.7.1), and the smallest use's own mode
  is such a one there. The holding register takes a code with the channel off,
  so `write()` goes before `configure()`; on the other parts the order costs
  nothing.
- **Channels count from 0**, and from 1 in the manuals: `ch = 0` is channel 1
  and its output DAC1_OUT1.
- **The voltage is VREF+ x code / 4096**, so a code for a voltage needs VREF+.
  A board that ties it to the supply has a VREF+ that is what the supply is;
  the family's ADC measures it.
- **A buffered output does not reach the rails.** The data sheets specify it
  from 0.2 V to 0.2 V below VREF+. An unbuffered one reaches both and has an
  output resistance of some 15 kOhm, so it drives an input and nothing more.
- **The output wakes up in microseconds** (tWAKEUP). On versions 6 and 7
  `enable()` waits for the block's flag; versions 2 and 4 have none, and the
  first microseconds of the level are not yet the level.

## Documents of record

| Manual | What was read |
|---|---|
| RM0090 Rev 22, chapter 14 (STM32F4) | version 2 |
| RM0390 Rev 6, chapter 14, and RM0386 Rev 6, chapter 15 (STM32F446, STM32F469) | the same chapter |
| RM0444 Rev 6, chapter 16 (STM32G0) | version 4 |
| RM0481 Rev 5, chapter 30 (STM32H5) | version 6 |
| RM0440 Rev 9, chapter 22 (STM32G4) | version 7 |

The electrical figures come from DS10693 Rev 11 table 85 (STM32F446), DS13560
Rev 5 tables 64 to 66 (STM32G0B1), DS14258 Rev 6 tables 98 and 99
(STM32H562), DS12288 Rev 6 tables 74 and
75 (STM32G474). The errata that touch the
block are on the family's page: two items about the DMA on version 2, one
about the order of the first writes on the STM32G071, one about the kernel
clock on the STM32H5.

Code: the registers `brio/st/regs/dac_v2.hpp`, `dac_v4.hpp`, `dac_v6.hpp` and
`dac_v7.hpp`, held against ST's headers and SVD files by `test/st_registers`;
the driver `brio/st/dac_v2.hpp`; the voltage arithmetic `util/analog.hpp`
([../design/analog.md](../design/analog.md)).

## What the silicon does

Sections are given in the order of versions 2, 4, 6 and 7.

**Two registers a channel.** A write lands in the HOLDING register (DHR), in
one of three formats: twelve bits to the right, twelve to the left, eight.
What is converted is the OUTPUT register (DOR), which no write reaches.
Without a trigger the first reaches the second one bus cycle later. With one
(TENx) it waits, and lands three cycles after a hardware trigger and one after
the software's (14.3.4, 16.4.5, 30.4.6, 22.4.5). Both work with the channel
disabled, so a value may be in place before the output is on.

**A trigger is an edge.** TSELx chooses one of a list the family decides, and
is locked while the channel is enabled; so are the mode, the amplitude and
the calibration mode. A write to a locked field is ignored without a word,
which is why `configure()` stops the channel first. The trim itself is not
locked: it may be written while the channel runs.

**A wave needs a trigger.** At each one the block adds to the holding register
the bits of a twelve-bit shift register, preloaded with 0xAAA (a noise, its
amplitude a mask), or a counter that goes from 0 to the amplitude and back by
one (a triangle, a period of twice the amplitude). The amplitude is
2^(code+1) - 1, 4095 from code 11 on. Without a trigger the generators do
nothing.

**Keep the level plus the amplitude at or under 4095.** The manuals say that
the sum is made "without overflow" (22.4.9, 30.4.10). On an STM32H562RG the
noise's sum wraps: it keeps its twelve low bits, so a level of 4000 under the
full noise gives codes from 42 up. The driver does not check it, for the level
changes at every `write()` and the amplitude with the configuration. The
triangle's sum has the same sentence in the manuals and has not been measured
past the top.

**The sawtooth of version 7** takes the holding register's place (22.4.11).
One trigger puts the output at a start value, a second one, chosen from a list
of its own, moves it by a slope in sixteenths of a code, up or down, until it
stops at an end of the scale.

**The DMA request comes from a hardware trigger and from nothing else**
(14.3.7, 16.4.8, 30.4.9, 22.4.8). The trigger converts what the holding
register has and THEN asks for the next sample, so the first sample is
written before the first trigger. The request is not queued: a trigger that
finds the last one unanswered raises the UNDERRUN flag (DMAUDRx) and the
channel goes on converting the old sample. With two samples a request
(versions 6 and 7) one word carries both and a request is made at every
second trigger.

**Sample-and-hold** (16.4.11, 30.4.12, 22.4.12) converts onto a capacitor on
the pad, then turns the converter off until the next refresh, on a slow clock
of the RCC, so it goes on in a Stop. Three times rule it: sampling, holding,
refreshing. The sampling time crosses to the slow clock, and a second write
of it waits for the first (BWSTx). The same flag also comes up by itself "just
after sample and hold mode enable" and stands for about three periods of the
slow clock, some 100 us (16.7.14, 30.7.14, 22.7.14).

**The offset of the buffer** is trimmed at the factory. In the calibration
mode the buffer leaves the pad and compares mid scale with half of VREF+; the
trim is swept up from 0, 50 us a code, until CAL_FLAGx rises (16.4.12, 30.4.13,
22.4.13).

**The interface has a rate** on versions 6 and 7 (HFSEL): the output register
may change once in 3 bus cycles, in 5 from 80 MHz, in 7 from 160 MHz. A write
or a trigger sooner than that has a result the manuals call unpredictable.

## Types and verbs

The setting of a channel is a plain structure, `DacChannelConfig`, each field
with a default: the smallest use's `{}` is a buffered level that follows
`write()`.

| Field | version 2 | 4 | 6 | 7 |
|---|---|---|---|---|
| the output: `buffered`, or a `DacMode` in `mode` | `buffered` | `mode` | `mode` | `mode` |
| wait for `trigger` | `triggered` | `triggered` | `trigger_enable` | `triggered` |
| `trigger`, `wave`, `amplitude`, `dma`, `underrun_interrupt` | yes | yes | yes | yes |
| `dma_double`, `signed_format` | - | - | yes | yes |

`dac_channel_config_valid()` is the rules as arithmetic, for a
`static_assert`: a trigger the part has; a wave and a DMA request only with a
trigger, the request not with the software's; pairs only with the DMA; a mode
the version and the converter have; no sawtooth in sample-and-hold.

**Setup**, from `main()` or from one active object's handler (an active object
is a brio task, which the kernel serves one event at a time):

| Verb | What it does |
|---|---|
| `init(clock)` | opens the clock gate and resets the block; versions 2 and 4 take no argument as well. On 6 and 7 it sets the interface for the bus, and answers false, nothing touched, when the RCC feeds the converter a clock it may not run on |
| `release()` | both channels off, the gate closed |
| `claim_pad(ch)`, `claim_pad<Pin>()`, `release_pad` | the channel's pad in analog mode; the form with a type refuses another pad when it compiles |
| `configure(ch, c)`, `config(ch)` | the setting, written with the channel stopped and left DISABLED; false, nothing written, for one the rules refuse |
| `enable(ch, on)` | on or off; on versions 6 and 7 it waits for the ready flag, a bounded number of reads, and on a channel just stopped for the fall of the old one first |
| `wave(ch, w)` | the wave alone, on a running channel; taking it away and giving it back starts it again |
| `sawtooth(ch, s)` | version 7: `DacSawtooth`, the ramp and its two triggers |
| `sample_hold(ch, sample, hold, refresh)`, `busy(ch)` | the three times, in periods of the slow clock, on a disabled channel whose mode is set; false while `busy()` |
| `hold_clock(c)` | the slow clock, on the family whose RCC has a selector for it |
| `calibrate(clock, ch)` | the trimming whole, up to 32 waits of 50 us; nothing when the program's time base is stopped |
| `calibration_mode()`, `calibration_flag()` | the same by hand; the mode on a disabled channel alone |
| `trim()`, `set_trim()` | the trim read, and one found before written back: at any time, and on a running channel the buffered output moves with it |
| `claim_stream<ch, Engine>(table)` | gives the channel to a DMA engine that plays a table for ever |
| `stop_dma(ch)` | the channel and its requests off, its underrun flag taken back |
| `interrupts(ch, on)` | the underrun's interrupt alone |

These read registers the two channels share, change them and write them back.
Nothing guards that, so two contexts must not call them at once.

**Data**, one store each, from any context: `write()`, `write_left()`,
`write8()`, the three `write_dual*()` for both channels in one store,
`write_double()` for a pair, `trigger()`, `trigger_both()`, `step()` for the
sawtooth. Each is false for a channel the part has not or a code past 4095.

**Readbacks**, one load each: `code()` what was asked, `output()` what is
converted, wave included; `enabled()`, `ready()`, `underrun()`, `flags()`.

`isr()` is the body of the converter's interrupt: it takes back and returns the
underruns whose interrupt is on (`DacFlag::underrun(ch)`), and 0 when the
interrupt was not the converter's, for the line is a timer's too on three of
the four families.

## How to use it

### A value held until a trigger

```cpp
brio::DacChannelConfig cfg{};
cfg.triggered = true;                          // trigger_enable on the STM32H5
cfg.trigger = brio::DacTrigger::software;
(void)brio::Dac::write(0, 0);                  // before the mode: ES0418 2.7.1
(void)brio::Dac::configure(0, cfg);
(void)brio::Dac::enable(0, true);
(void)brio::Dac::write(0, 0x777);              // the output does not move
(void)brio::Dac::trigger(0);                   // now it does
```

### Both channels at one instant

```cpp
(void)brio::Dac::write_dual(0x111, 0x222);     // both set as above
brio::Dac::trigger_both();
```

### A triangle on a level

```cpp
brio::DacChannelConfig cfg{};
cfg.triggered = true;
cfg.trigger = brio::DacTrigger::tim6_trgo;     // a step at every update of TIM6
cfg.wave = brio::DacWave::triangle;
cfg.amplitude = 9;                             // up to 1023 codes above the level
(void)brio::Dac::write(0, 1000);               // the level, and before the mode: ES0418 2.7.1
(void)brio::Dac::configure(0, cfg);
(void)brio::Dac::enable(0, true);
```

### A level held with the converter mostly off

Sample-and-hold, on versions 4, 6 and 7, with a capacitor on the pad and the
slow clock already running (`sample_hold_buffered` is the STM32H5's name of the
mode, `sample_hold_pin_buffered` the STM32G0's and the STM32G4's):

```cpp
bool hold_level(uint16_t code) {
    (void)brio::Dac::write(0, code);
    if (!brio::Dac::configure(0, {.mode = brio::DacMode::sample_hold_buffered})) {
        return false;
    }
    for (uint32_t i = 0; brio::Dac::busy(0) && i < 100'000u; ++i) {   // some 100 us, bounded
    }
    return brio::Dac::sample_hold(0, 10, 200, 5) &&                   // false while busy() stands
           brio::Dac::enable(0, true);
}
```

The wait is there because the manuals do not say when BWSTx first comes up: at
`enable()`, or already at the write of the mode, which `configure()` makes.
While it stands no sampling time may be written, and `sample_hold()` refuses.
Nor do they say that times written before the mode are kept (30.7.17: the
field is "only valid in sample and hold mode"), so the mode comes first.

### A table played for ever

Where the family's DMA has a loop engine (the STM32G0, STM32G4 and STM32H5),
`claim_stream()` binds it: the family's page has the listing. The order is
`configure()` with `.dma`, `claim_stream()`, `enable()`, the engine's
`start(table)`, then the trigger's timer. `claim_stream()` puts the table's
LAST sample in the holding register, for the first trigger converts what is
there before the DMA has moved anything: the output runs last, first, second,
and on, no sample lost and none twice. After an underrun it may begin at the
first ("After an underrun", below).

The table is of `uint32_t`, for the holding registers take whole words, and
stays in place while it plays. On the STM32F4, whose engines play a block and
end, the program arms its engine on `data_address_12r(ch)` and writes the
first sample itself.

### After an underrun

The channel converts its old sample from there on, and the request the DMA
did not answer may be standing still.

**On version 2** it is: clearing DMAEN does not take it back, and an engine
armed anew would answer it before the first trigger. The way back is the
errata's (ES0206 2.6.1, ES0298 2.7.1, ES0321 2.7.1), one sequence:

1. `stop_dma(ch)`, and the engine's stream stopped;
2. `release()`, which closes the converter's clock gate, then `init()`;
3. the channel, the engine and the trigger set up as the first time.

The other channel stops with it.

**On versions 4, 6 and 7** it is `stop_dma(ch)`, the engine stopped, then the
channel and the stream set up as the first time. Their manuals do not say
whether clearing DMAEN withdraws the request. If it does not, the stream is one
sample early: the output runs first, second, and on, the last sample that
`claim_stream()` wrote never seen, and all in order from there. A program that
cannot have that goes through `release()` and `init()` here too.

## What it costs

Counted in the release build (`-Os`), the return left out:

| | Cortex-M0+ | Cortex-M4, Cortex-M33 |
|---|---|---|
| `write()` of a constant channel | 5 instructions, one store | 4, one store |
| `trigger()` of a constant channel | 3, one store | 3, one store |
| `isr()` with an underrun | 10: two register reads, one store | 7: the same |

A table played by a loop engine costs the core one interrupt a lap and
nothing a sample. The DMA moves one word a sample, or one word two samples
with `dma_double`. The interrupt's body is some 24 cycles on an STM32H562, whose
page has the figures ([../stm32h5/dac.md](../stm32h5/dac.md)).

`enable()` on versions 6 and 7 lasts the output's wake-up. `calibrate()` lasts
50 us for each code tried, 1.6 ms at most.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/dac_v2_suite.hpp`. A letter is one group of verdicts, and on a board
one command key of the console. It is written against the block's description
and asks nothing of the core that runs it: what a verdict reads is the output
register. **It passes on the block's model and, for version 6, on an
STM32H562.**

| Letter | What it judges |
|---|---|
| `a` | the clock gate; the registers after `init()`; `init()` as a reset that brings the factory's trim back |
| `b` | a full setting written, read back, replaced, and set on a running channel; a wave changed under the other channel's; what the rules refuse, nothing written |
| `c` | every data format into the output register, one channel and both; the ends of the scale; a code too large |
| `d` | the software trigger: a write held, then converted; each channel alone, both at once |
| `e` | 200 steps of the noise against the manual's shift register, its restart, its mask; the sum past the top of the scale, modulo 4096 |
| `f` | the triangle step by step at three amplitudes, its restart, the level moved under it |
| `g` | every hardware trigger the desk can make, one edge each, the other channel still |
| `h` | a table played by the DMA one edge at a time, in order; the streams refused |
| `i` | the underrun: at the second unanswered edge and not at the first, its flag, its interrupt, `stop_dma()`; the way back, every sample in its turn, the last or the first of the table at the head; both channels at once, each flag taken back alone |
| `j` | a table at 100 kHz for 20 ms: no code off the table, every sample seen, no underrun |
| `k` | versions 6 and 7: two samples a request, their order, one request for the two, the underrun when it is not answered |
| `l` | versions 6 and 7: signed samples on the scale |
| `m` | versions 4, 6 and 7: the trimming, whole and by hand, each code given its time, the trim found inside the range and at neither end; what it refuses |
| `n` | versions 4, 6 and 7: BWST down within four periods of the slow clock from the write of the mode; the times of sample-and-hold, their crossing in four periods more, what is refused |
| `o` | a value converted with the channel off; on and off, one channel alone; the ready flag up, and up to stay when a stopped channel is started at once |
| `p` | version 7: the sawtooth, its slope, its two ends, its restart, its triggers |
| `v` | the voltage on the pads read by an ADC: the whole scale buffered and unbuffered, each channel on its own pad |

On an STM32G4 the letters `A` to `D`, `G`, `H` and `P` are the same for DAC3,
the converter with no pad.

Printed and not judged, for no manual decides them:

- in `i`, on versions 4, 6 and 7, whether the request stood through
  `stop_dma()` or was withdrawn;
- in `k`, which of the two old samples an unanswered request leaves at the
  output;
- in `m`, the factory's trims beside those found;
- in `n`, whether BWST stood after the write of the mode;
- in `o`, how long the ready flag takes to fall when a running channel is set
  again;
- in `p`, where the sawtooth begins, for RM0440 fills the counter from the
  start value in one sentence as its upper bits and in another as its lower
  ones;
- in `e`, what the triangle gives after 4095.

**No wire is needed.** The converters drive PA4 and PA5, which nothing else may
drive meanwhile. Where a board has a net on one of them, the net's other pads are
released. Only letter `v` reads the pads.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_dac_v2)
build-cmake/host/test_st_dac_v2
```

On a PC every letter runs on the models of the four versions
(`brio/host/sim_dac_v2.hpp`), with one channel and with two, with and without
a pad, at several bus speeds, twice over and in the reverse order; once more
with a console that takes the time of a serial line at 115200 baud; and where
the manuals leave two behaviours open, with the model behaving the one way and
the other. The model reports each rule of the manual the driver breaks: one is
a failure.
Beside the letters the program stages what no board can: a trigger at every
register access of the verbs that stop a stream, an output that never wakes, a
slow clock that never runs, a time base stopped, a request that outlives
DMAEN, a comparison of the trimming that never turns and one that is up from
the start.

The suite's own strength was measured by breaking the driver on purpose: of 150
changes, each in a place a person gets wrong, it tells 148. The other two make
no difference: refusing a buffered mode on a converter without the buffer, for
such a converter has no pad either and the rule about the pad refuses the same
modes; and taking the output register's twelve bits out of a word whose next
four are always zero, before the answer is cut to sixteen.

On a board the suite is the application `test_st_dac_v2` of the family's
project:

```bash
brio flash h562r test_st_dac_v2
brio run h562r z --app test_st_dac_v2
```

## Bench findings

Measured on the chips named, by each family's own suite over the same
sequences.

- **The output register follows an untriggered write before the core can read
  it** (STM32F446RE at 180 MHz: 29 core cycles for a write and a
  read-and-compare, one APB1 cycle being 4; STM32H562RG and VG the same at
  250 MHz). With a trigger enabled it does not move until the trigger, and the
  software's bit clears itself.
- **The noise begins as the manual's figure says**: 0xAAA, then 0xD55
  (STM32F446RE, STM32H562RG and VG), and again 0xAAA after the wave is taken
  away and given back.
- **The noise wraps at the top of the scale** (STM32H562RG, both channels):
  on a level of 4000, 40 steps of the whole shift register are each the sum
  modulo 4096, the least 42 and the greatest 3978.
- **The triangle turns at its peak**: 63 steps up at amplitude code 5 and the
  first fall at the 64th (STM32G0B1RE); 0 to 255 and 0 to 1023 at codes 7 and
  9 (STM32F446RE); 0 to 31 by single steps, both ways (STM32H562).
- **An underrun leaves the requests enabled on version 2**: each unanswered
  trigger after the first raises the flag again, 23 or 24 interrupts of 24 or
  25 triggers (STM32F446RE, TIM6 at 10 kHz).
- **On version 6 a request left standing is answered when the DMA comes back**
  and the table goes on (STM32H562RG and VG): the engine's channel held for
  100 us, 49 interrupts of 50 triggers, the old level at the output meanwhile,
  26 samples in the next millisecond with no underrun. RM0481 30.4.9 asks for
  the stream to be set up again, which the same bench did too.
- **Buffered and unbuffered at the ends of the scale**, read by the chip's own
  ADC through the pad: codes 0 and 4095 at 46 mV and 3276 mV buffered, 3 mV
  and 3308 mV unbuffered, of a 3312 mV supply (STM32G0B1RE); 35 to 40 and
  4070 to 4073 codes buffered, 0 to 7 and 4080 to 4093 unbuffered
  (STM32F446RE).
- **The line between them is straight**: at most 3 codes from it on the
  STM32G0B1RE; within 3 codes of the code itself buffered and 5 unbuffered on
  both STM32H562; within 45 on the STM32F446RE, the worst near the top.
- **A load is the buffer's work.** The LED of a NUCLEO-F446RE on PA5 pulls an
  unbuffered full scale down by about 1800 codes and a buffered one by 145.
  The LED of a NUCLEO-G0B1RE on the same pad moves the buffered output by at
  most 5 mV.
- **A full step settles in 5 us** to within one per cent, and by 10 us to the
  reading's own noise (STM32F446RE, buffered, 0 to code 4000).
- **The trimming finds a code near the factory's and seldom the same**: 14
  against the factory's 7 (STM32G0B1RE); 14 against 14 and 10 or 11 against 10
  (STM32H562RG and VG).
- **Sample-and-hold without its slow clock says nothing** (STM32G0B1RE, the
  LSI stopped): the pad has the plain buffered level, the times are taken and
  BWST never stands. So no bit tells the mode from its absence: only the RCC
  knows whether the clock runs. Without a capacitor on the pad the level does
  not hold (STM32H562, code 2500 read back between 1820 and 1864).

- **Clearing DMAEN withdraws a request already raised** (STM32H562RG, both
  channels): with the engine bound again, the first sample was taken at the
  first edge and not before. The manuals do not say.
- **The ready flag falls late** (STM32H562RG, 250 MHz): `configure()` on a
  running channel took 118 cycles, and the flag was seen down 19 to 26 cycles
  after it returned. So `enable()` lets the old flag fall before it turns a
  stopped channel on; the output is ready 66 cycles after an enable.

## Not covered yet

Driver gaps, each with its reason:

- **An underrun's recovery made by the driver.** It takes the engine, the
  trigger and the table, which are the program's.
- **The channel count of the STM32F410, STM32F413 and STM32F423**: their
  manuals are not on the desk, so they have one channel here.

Implemented, not bench-verified:

- **Versions 2, 4 and 7, in this form**: they have run on the models alone. On a
  chip the suite's own letters judge them.
- **Version 7 whole**: no figure on this page is an STM32G4's. The sawtooth
  has run on no chip.
- **Versions 4 and 7: whether clearing DMAEN withdraws a request already
  raised.** The manuals do not say. Letter `i` prints which of the two a chip
  does; the way back is judged right in both.
- **`enable()` straight after a stop**, versions 6 and 7: it waits for the old
  ready flag to fall, which the manuals give no time. Letter `o` prints how long
  it takes and judges that the flag `enable()` returned at stays up; version 6's
  fall is among the findings.
- **The interface's rate** (HFSEL): a trigger every 7 cycles at 250 MHz, read
  at the output register, would show it.
- **Sample-and-hold holding a level**: a capacitor of 100 nF on the pad and
  the level read across a Stop. What the mode saves is a current, which no
  letter measures.
- **A buffered output under its rated load**, 5 kOhm: a resistor on the pad.
- **Both channels fed by one stream**: `data_address_dual_12r()` has carried no
  engine.
