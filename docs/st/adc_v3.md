# ADC, version 3 of ST's block

This page is for a programmer who needs to measure a voltage: a pad, a
pair of pads as one differential input, the supply itself through the
internal reference, the die's temperature, the backup battery - one
conversion at a time, a sequence, or a stream into a ring in RAM that the
DMA fills while the program does something else. The block is version 3 of
ST's analog-to-digital converter: 12 bits, a regular group of sixteen
ranks and an injected group of four, three watchdogs, four offsets, an
oversampler, and pairs of converters that work together. The STM32G4 and
the STM32H5 carry it, and one driver, `brio/st/adc_v3.hpp`, serves both
([README.md](README.md) says what a version is and how its description is
proven).

Section numbers 28.n on this page are RM0481's, the STM32H5's manual.
RM0440, the STM32G4's, has the same chapter as its chapter 21: 28.4.n is
its 21.4.n, 28.6.n (the converter's registers) its 21.7.n, 28.7.n (the
common ones) its 21.8.n. Where the two chips differ this page says so.

What a chip decides around the block - which converters it has, their
clock, interrupt lines, triggers and DMA requests, which pad is which
channel, which internal sources there are - is on the family's page:
[the STM32H5's](../stm32h5/adc.md) and [the STM32G4's](../stm32g4/adc.md).

A program includes its family's `adc.hpp` and writes the names that
header gives. `Adc<n>` is converter n. `AdcCommon<n>` is what the
converters of one block share: their clock, the switches of the internal
sources, the dual mode. `AnalogIn<Pin, channel>` is a pad on a channel and
`AnalogDiff<Pos, Neg, channel>` two pads as one differential channel. A
program may also hand `Adc<n>` to the sampler of
[design/analog.md](../design/analog.md), an optional service that walks a
list of inputs and publishes each result as an event; nothing here needs
it.

The smallest use is a pad read in millivolts. The converter compares the
pad with its reference, VREF+, so the program measures VREF+ first,
through VREFINT, an internal voltage ST measured in production. This is a
complete function. It assumes the board's clock is initialized (`clock`
is an object of the board file's clock type) and SysTick counting
(`Ticker::init(clock)`):

```cpp
#include "board.hpp"
#include "stm32h5/adc.hpp"      // on an STM32G4, stm32g4/adc.hpp
#include "util/analog.hpp"

constexpr board::Clock clock;
using Sense = brio::AnalogIn<brio::Pin<'A', 1>>;       // its channel comes from the data sheet's map

bool measure(uint16_t& mv) {
    using Adc = brio::Adc<1>;
    // VREFINT's buffer on; false only for a source no converter of the block sees
    (void)brio::AdcCommon<1>::internal(brio::AdcInput::vrefint, true);
    // 640.5 cycles of sampling: 10.2 us at 62.5 MHz, past the 4.3 us VREFINT wants
    if (!Adc::init(clock, {.sample = brio::AdcSampleTime::c640_5})) {
        return false;                                  // a refused configuration, or a step that failed
    }
    Sense::claim();                                    // the pad to analog mode
    Adc::select(brio::AdcInput::vrefint);
    const uint16_t vdda = Adc::vdda_mv(Adc::read());   // VREF+ in millivolts
    Adc::select(Sense{});
    mv = brio::adc_mv(Adc::read(), Adc::result_steps(), vdda);
    return vdda != 0u;                                 // 0: no conversion, or no factory word
}
```

What decides correctness even there:

- **`init()` can fail, and says so.** Out of reset the converter is
  powered down. `init()` wakes it, waits for its regulator (through
  `delay_us()`, which is why SysTick must be counting), calibrates it,
  enables it and writes the configuration. Each wait is bounded. False
  means a configuration or a clock it refuses, or a step that did not end.
- **An internal source needs time after `internal(.., true)`** before its
  first conversion, and a minimum sampling time in every one: the figures
  are the chip's. The listing relies on the order of its calls:
  `internal()` comes before `init()`, whose wait for the regulator is
  longer than VREFINT's start-up on both chips. The temperature sensor
  needs more.
- **A reading is in volts only once the reference is known**, as it is at
  that moment. Where VREF+ reaches the chip through a resistor, every load
  on it moves it: measure it in the state the conversions will see.
- **Every register has a state it may be written in, and the silicon does
  not protect itself** (28.4.10). The verbs check the state and answer
  false, having written nothing.

**Neither chip has run this driver.** It is proven on a model of the block
written from the manual ("The suite" below). The measurements under "Bench
findings" were taken on STM32H562 boards with that family's previous driver,
which commanded the block with the same sequences but for what is said there.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0481, chapter 28 (STM32H5) | the block; the section numbers of this page |
| RM0440 Rev 9, chapter 21 (STM32G4) | the same chapter, and where the two differ |
| ES0565 Rev 9, 2.7.1 to 2.7.6 (STM32H562/H563/H573) | the errata of the block |

The STM32G4's errata sheet, ES0430, was not read for this block. The data
sheets, whose figures are the chip's, are on the families' pages.

Driver: `brio/st/adc_v3.hpp`, over the register descriptions
`brio/st/regs/adc_v3.hpp` and `brio/st/regs/adc_common_v3.hpp`; the
family's table and names in `stm32h5/adc.hpp` and in the STM32G4's
`adc.hpp`. Test suite: `test/st/adc_v3_suite.hpp`.

## What the silicon does

**Power is a procedure (28.4.6 to 28.4.9).** Deep-power-down at reset, then
the regulator (ADVREGEN) and its start-up, then a self-calibration per
input mode - one factor for single-ended inputs, another for differential
ones, seven bits each in ADC_CALFACT - then the enable handshake (ADEN,
ADRDY). The calibration is lost in Deep-power-down and in Standby. A saved
factor can be written back, but only with the converter enabled and idle
(`set_calibration()`).

**Two groups.** The regular group converts up to sixteen ranks in the
order of ADC_SQR1 to SQR4 into one data register, and raises the DMA
request. The injected group converts up to four ranks into four registers
of its own; it interrupts a regular conversion, which resumes after
(28.4.19). In dual mode a master starts its slave: two converters sample
together, or one after the other (28.4.30).

**The clock is two roads (28.4.3).** HCLK divided by 1, 2 or 4 is
synchronous with the bus: no jitter between a timer's trigger and the
conversion's start. The other road is a kernel clock the RCC selects,
divided by the common prescaler, 1 to 256. The converters of a block share
one clock. `init()` checks the rate against the data sheet's range.

**A conversion is sampling plus 12.5 cycles** at 12 bits (28.4.16; 10.5,
8.5 and 6.5 at 10, 8 and 6 bits). The sampling time is chosen per channel,
2.5 to 640.5 cycles: the higher the resistance of what drives the pad, the
longer it must be, and the data sheet has the table. SMPPLUS makes 2.5 into
3.5. Channels 0 to 5 are fast, the rest slow.

**Two other ways to sample, under a hardware trigger (28.4.12).** In bulb
mode the sampling starts when the previous conversion ends and lasts until
the trigger. In the trigger-controlled mode it lasts as long as the trigger
is high.

**The data (28.4.26 to 28.4.29).** A result is right- or left-aligned. Four
offsets are each subtracted from, or added to, one channel's result, signed
or saturated. The oversampler sums 2 to 256 conversions and shifts the sum
right by 0 to 8; a sum past 16 bits is truncated, without saturation.
Watchdog 1 has 12-bit thresholds over one channel or all and a filter of up
to eight detections in a row, whose count only a conversion inside the window
puts back to zero, never a new configuration (measured on an STM32H562RG);
watchdogs 2 and 3 have 8-bit thresholds over a mask of channels.

**A pad can be two things.** A differential channel i converts the voltage
between its positive input INPi and its negative input INNi:
2048 x (1 + (VINP - VINN) / VREF+) at 12 bits, both inputs near VREF+/2.
INNi is some other channel's pad, and that channel must then not be
converted at all, by this converter or by another one that reaches the pad
(28.4.7's caution).

**Results left unread.** On the STM32H5 three regular results may wait for
their reader with OVRMOD = 0 (28.4.26), on the STM32G4 one. What the manual
leaves out was measured on an STM32H562RG, and no STM32G4 was asked:

- **A sequence ends when its last result reaches ADC_DR**, not when that
  result is converted. EOS comes up then, and after a software start ADSTART
  falls then. Three ranks left unread show EOC alone, with `converting()` still
  true; two reads later EOS is up and `converting()` false. So a wait for
  either, in a sequence of two or three ranks that nobody reads, never ends,
  EOS's interrupt does not come, and the verbs that want the group at rest,
  `configure()` among them, refuse. A program that gives such results up calls
  `discard()` or `stop()`; `select()` and `sequence()` throw them away
  themselves.
- **The next result takes up to twelve HCLK cycles to reach ADC_DR**, whatever
  the ADC's clock. EOC falls at every read and comes back with the next
  result: at 250 MHz the third look in a row found it. A read before that
  returns the next result and does not take it, so six reads in a row of
  three results gave the first once, the second three times and the third
  twice. A program therefore sees `ready()` true before each `result()`, and
  counts the results by the sequence's ranks: a loop that reads while
  `ready()` is true stops after the first.
- **An overrun leaves the first result and no other.** The manual keeps all
  three (28.4.26); the chip gives the first at every read, and EOC falls at
  the first of them. While OVR stays up each later result is lost, and EOC
  comes up over the old one: what RM0440 21.4.26 says of the STM32G4's data. A
  program that reads a running group by hand therefore clears OVR, by
  `clear_flags(AdcFlag::overrun)` or by a new `start()`, or reads one old
  result for ever.

### Where the two chips differ

| | STM32H5 | STM32G4 | what the driver does |
|---|---|---|---|
| Regular results that may wait unread (OVRMOD = 0) | three (RM0481 28.4.26) | one (RM0440 21.4.26) | `data_stages`; `start()` empties them all, and clears OVR on both |
| The watchdogs compare | the datum before its offset (28.4.28) | the datum after it (21.4.26) | `watchdog_after_offset` says which |
| Gain compensation | reserved | ADC_GCOMP | described, no verb |
| A switch for channel 0's pad | ADC_OR.OP0 (28.6.23) | none | closed when channel 0, or 1 differential, is named |

**A watchdog on a channel with an offset** therefore needs different
thresholds on the two chips. Where the datum is compared after the offset,
the offset must saturate (RM0440 21.4.26); the driver does not check it.

### The errata, and how they are answered (ES0565 Rev 9)

The sheet is the STM32H562's. The driver's answers apply on every chip.

- **2.7.1 and 2.7.2**, the injected queue of contexts (JQDIS = 0): the
  queue is not offered. JQDIS stays at its reset value 1, and a write of
  ADC_JSQR is the whole context.
- **2.7.3**, an unexpected regular conversion after two injected ones in a
  dual interleaved mode: stated on `AdcCommon::dual()`. The workaround,
  injected triggers further apart than an injected conversion, is the
  program's.
- **2.7.4**, ADC_AWDy_OUT (the watchdog's signal to the timers) reset by an
  unguarded channel's conversion: stated on the watchdog verbs; the driver
  routes no AWD_OUT.
- **2.7.5**, JADSTP at the end of an injected sequence puts the data in
  JDR1 when HCLK runs above ten times the ADC clock: `stop()` then waits for
  the sequence's end, no longer than one can last, before JADSTP.
- **2.7.6**, the slave's data shifted in the dual regular simultaneous mode
  with one DMA channel and OVRMOD = 0: `dual()` refuses one DMA request for
  both converters in a regular simultaneous mode unless both overwrite on
  an overrun (OVRMOD = 1).

## The silicon's offer, and what this driver takes

| Offer | Taken? | Why |
|---|---|---|
| The synchronous clock (HCLK / 1, 2, 4) | yes, the default (/4) | no jitter on a timer trigger |
| The kernel clock through PRESC | yes | a rate the bus does not give |
| Deep-power-down and the regulator | yes | `init()` leaves it, `release()` returns to it, the calibration then lost |
| Both calibrations and the factor written back | yes | single-ended always, differential where a channel is; `set_calibration()` for a program that saves the factors across a Standby |
| Per-channel sampling time, SMPPLUS | yes | the time is a question of the source's resistance, so a channel each |
| Bulb and trigger-controlled sampling on a hardware trigger | yes | `AdcConfig.sampling` |
| Trigger-controlled sampling on the software trigger (CFGR2.SWTRIG) | no | its window is SWTRIG set then cleared, a verb no program here needs; the combination is refused rather than accepted by a converter that would never convert |
| The regular group's sixteen ranks | yes | `sequence()`; `select()` is its one-rank case |
| The injected group | yes | `injected_sequence()`, by software, by a hardware trigger, or after every regular sequence (JAUTO) |
| The injected queue of contexts | no | ES0565 2.7.1 and 2.7.2, and no user |
| Single, continuous, discontinuous | yes | the configuration's |
| The hardware triggers | yes | the family's `AdcTrigger` and `AdcInjectedTrigger`; one a converter does not reach is refused |
| The queue of unread data, OVRMOD | yes | the queue by default, oldest datum first; OVRMOD for a reader that wants the last, and for 2.7.6 |
| AUTDLY | yes | a slow reader paces the converter, with no overrun |
| The DMA request, one-shot and circular | yes | circular into a ring (`claim_stream()`) |
| Four offsets, signed or saturated | yes | `offset()` |
| Three watchdogs, watchdog 1's filter | yes | `watchdog1()`, `watchdog2()`, `watchdog3()`, thresholds that move while it converts |
| AWDx_OUT to the timers | no | the timer's side of it (ETR) is born with its first user |
| The oversampler | yes | a ratio and shift whose sum could be truncated are refused; `result_steps()` is the full scale |
| The dual modes, one DMA request for a pair | yes | `AdcCommon::dual()` |
| Gain compensation | no | the STM32G4's alone; no program wants it |

## Types and verbs

### Vocabulary

`AdcRes`, `AdcSampleTime`, `AdcClockMode`, `AdcPresc`, `AdcEdge`, `AdcDma`,
`AdcSampling`, `AdcOversampling`, `AdcFlag`, `AdcDual`, `AdcDualDma` are the
block's. `AdcKernelClock`, `AdcTrigger`, `AdcInjectedTrigger` and
`AdcInput` are the family's. Two structures configure a converter, every
field with its default:

- `AdcClockConfig`: `mode` (`hclk_div4`), and on the kernel road `source`
  and `prescaler` (`div4`).
- `AdcConfig`: `resolution` (12 bits), `left_aligned` (false),
  `continuous` (false), `discontinuous` (0, off; 1 to 8 ranks a trigger),
  `auto_delay` (false), `overrun_overwrite` (false: the oldest data stay),
  `trigger` and `edge` (`none`: the software trigger), `dma` (`off`),
  `sample` (24.5 cycles on every channel), `sample_plus` (false),
  `sampling` (`normal`), `oversample` and `oversample_injected` (false),
  `ratio` (x2), `shift` (0), `triggered_oversampling` (false; on a hardware
  trigger alone) and `resumed_oversampling` (false), `injected_auto` and
  `injected_discontinuous` (false), `differential` (0: a bit per channel in
  differential mode).

`adc_config_valid()` is the manual's rules on the combinations, as
arithmetic, and `Adc<n>::config_valid()` adds the triggers converter n
reaches: both can be asked at compile time. So can `adc_clock_hz<Clock>()`,
`adc_clock_valid<Clock>()`, `adc_result_steps()`, `adc_result_max()` and
`adc_conversion_half_cycles()`. `AdcFactory` is the chip's three factory
words.

### The common block: `AdcCommon<n>`

`clock(clock, cfg)` is refused while a converter of the block is enabled
and for a kernel source that does not run. `adc_hz()` and `runs(cfg)` tell
what it last set, `internal(input, on)` and `internal(input)` drive and
read the switch of an internal source, `dual(mode, dma, circular, delay)`
sets a pair up. `status()`, `data()` and `data_address()` read the
pair's flags and data together, `all_disabled()` says whether `clock()` and
`dual()` would be let through. They are setup verbs: called from `main()`
or from one active object's handler (an active object is a brio task the
kernel serves one event at a time, so two of its handlers never overlap).

### The converter: `Adc<n>`

- **Setup** (its waits are bounded, and mask nothing):
  `init(clock, cfg, clock_cfg)`, `release()`, `regulator_on(clock)`,
  `power_down()`, `calibrate(differential)`, `enable()`, `disable()`,
  `configure(cfg)`, `set_calibration(single, differential)`,
  `sample_time(ch, s)`, the watchdogs, `offset()` and `offset_off()`,
  `injected_sequence()`, `claim_stream<Engine>(ring, priority)`,
  `restart_stream<Engine>()`.
- **Selection**: `select(input)` answers nothing, the form the sampler
  calls; `select_sync(input)` is the same and says whether it took;
  `select_channel(ch)` takes a number, `sequence(order, count)` a list. A
  running regular group is stopped and restarted around the write.
- **Per conversion** (no wait, from any context): `start()`,
  `start_injected()`, `result()`, `injected_result(k)`, `ready()`,
  `sequence_done()`, `injected_done()`, `overrun()`, `flags()`,
  `clear_flags()`, `selected()`, and `isr()`, the body of the converter's
  vector: it clears the armed flags it finds and returns them, and leaves
  ADC_DR to the handler, whose read clears EOC. An overrun where the DMA
  takes the data is its one exception, and its one wait ("A stream into a
  ring" below).
  `watchdog_thresholds()` is one store for watchdogs 2 and 3 and a
  read-modify-write for watchdog 1, whose filter it keeps: from a handler
  too, while `watchdog1()` does not run in another context.
- **Polled**: `read()` (one conversion, 0 on a time-out),
  `read_settled(count)` (`count` conversions, the last returned: the
  earlier ones let a source that a change of channel disturbed settle),
  `stop()`.
- **Arithmetic**: `result_steps()`, `sample_steps()`,
  `conversion_half_cycles(ch)`, `vdda_mv(vrefint_data)`,
  `temperature_centi_c(ts_data, vdda_mv)`.
- **Inputs**: `input_code()` (an internal source the converter does not see
  fails at compile time in a constant use, the sampler's list included),
  `claim()`.

Some of them carry a rule of their own:

- **`start()` throws away what nobody read.** "ADSTART bit should not be set
  if the EOC flag is still high" (28.4.15), and a datum left behind would be
  handed out as the new sequence's. So `start()` empties ADC_DR, then sets
  ADSTART. Where three results can wait that is a read and a wait for EOC,
  until EOC stays down for six looks: ADSTART has fallen too by then, and a
  write of it while it is up starts nothing. `read()`, and `select()` and
  `sequence()` on a running group, start through it: the first result after
  them is always the new one. A program that wants an old result reads it
  before it starts. `start()` clears OVR as well, on every chip, for an overrun
  left standing loses every later result ("Results left unread" above): a
  program that counts overruns asks `overrun()` before it starts again.
  `discard()` is the same without the start.
- **`sequence_done()` is the last result's, not the last conversion's**, where
  more than one waits. Read the results as they come, and it is up with the
  last. Leave them unread, and it comes up when they are thrown away, by
  `start()` too: a program that clears EOS and then starts over unread results
  may find the old sequence's end told as the new one's. There the order is
  `discard()`, `clear_flags(AdcFlag::sequence_done)`, `start()`. With
  `overrun_overwrite` nothing waits and EOS comes with the conversion.
- **Triggered oversampling wants a hardware trigger**: a configuration that
  asks for it with the software one is refused. ADSTART falls with the end of
  the sequence, which here is the sum's last conversion, so after the first it
  stays up, and a second write of it starts nothing: the sum would never end
  (measured on an STM32H562RG).
- **Watchdog 1's filter keeps its count.** After conversions outside a window
  the next `watchdog1()` may raise its flag at the first conversion outside the
  new one, whatever `filter` says (measured on an STM32H562RG). A program to
  which that matters makes one conversion inside the window first.
- **With the DMA on, `start()` throws nothing away**: the reader is the DMA,
  and a datum taken from under it would shift the ring for good. A program
  that starts each sequence by software then waits, before the next, until
  the DMA has taken the last datum: `converting()` false, then `ready()`
  false. A pair's one request
  (`AdcDualDma`) `start()` does not see: the same wait there keeps the
  master's datum.
- **`configure()` does not calibrate.** Single-ended and differential
  conversions have a calibration each (28.4.8), and `init()` does the second
  only when its configuration names a differential channel. A converter that
  gets its first one later, through `disable()`, `configure()` and
  `enable()`, needs `calibrate(true)` between `disable()` and `enable()`;
  without it its differential results carry an offset, and nothing says so.
- **`read()` converts the sequence's first rank, and stops what runs.** The
  ranks behind it go on after it returns. A sequence still under way at the call,
  or ended with results nobody read, is stopped or emptied, its results lost, and
  begins again: so two calls in a row give the first rank twice, whatever time
  lies between them. In continuous mode a running group is not stopped, and the
  answer is the next result to come, whichever rank's. In discontinuous mode each
  call converts the next rank; with more than one rank a start, use `start()` and
  read as many results. With the DMA on `read()` is not the verb: it would take
  the engine's datum.
- **`read()`'s bound is the program's at slow clocks.** The default, a
  million looks of some 8 cycles, is 33 ms at 250 MHz and 50 ms at 170 MHz.
  The slowest conversion the driver accepts, 256 of 653 ADC cycles summed,
  takes 111 ms at the STM32H5's 1.5 MHz and 1.2 s at the STM32G4's 0.14:
  `read(out, spins)` with more.
- **`release()` can answer false**, and then it has written nothing: a group
  did not stop within the bound. The converter is still up and holds its
  pads. It happens when the converters' clock stands: give it back and call
  `release()` again. It happens too to the slave of a pair whose master
  still runs, for the slave's own ADSTP does nothing then (28.4.30): stop or
  release the master first.
- **`stop()` of an injected sequence, where HCLK runs above ten times the ADC
  clock, lets it end** (ES0565 2.7.5), so the four registers hold the whole
  sequence and `injected_done()` is true after it. At a faster ADC clock it is
  cut short. A group that waits for an edge raises no end, so the wait is no
  longer than one sequence can last: `stop()` counts the ranks, their sampling
  times and the oversampler's repetitions, and allows a look for every two
  HCLK cycles of them, the least two loads from the bus can take. What a look
  does take is the core's and the compiler's: 21 cycles on an STM32H562RG at
  `-Os`, so there the wait for an edge that does not come lasts ten sequences
  and a half. Four ranks at 640.5 cycles on a 15.6 MHz ADC clock are 168 us,
  and `stop()` of them took 1.8 ms. `spins` bounds it further. `stop()` clears
  JEOS before it waits.
- **`enable()` waits for the ready flag**, so it is called with the ready
  interrupt off: the handler would take the flag. On a converter already
  enabled it answers true at once.

## How to use it

### A sequence, by hand

An excerpt (ADC1 initialized as in the smallest use): three channels
converted in the order given, one start. A pad keeps its reset state,
analog, until a program changes it; the claims say so for the reader. The
channels are the STM32H5's.

```cpp
brio::AnalogIn<brio::Pin<'A', 1>>::claim();
brio::AnalogIn<brio::Pin<'A', 4>>::claim();
const uint8_t order[3] = {1, 18, 17};                  // PA1, PA4, VREFINT
if (brio::Adc<1>::sequence(order, 3)) {
    brio::Adc<1>::start();
    for (uint16_t& v : values) {                       // uint16_t values[3]
        while (!brio::Adc<1>::ready()) { }
        v = brio::Adc<1>::result();                    // EOC cleared by the read
    }
}
```

The loop must keep up: a result that finds no room is lost, and so is every
later one while OVR stands ("Results left unread" above). On an STM32H5 three
ranks always find room and a fourth may not; on an STM32G4 the second may not,
and the loop above would then wait for ever. `overrun()` tells. A program that
may be late sets `.auto_delay = true` in the configuration, and the
converter waits for each read before it converts the next rank.

### The die's temperature

An excerpt (ADC1 initialized as in the smallest use, at 640.5 cycles of
sampling, longer than the sensor wants on both chips):

```cpp
bool die_temperature(int32_t& centi_c) {
    using Adc = brio::Adc<1>;
    using Common = brio::AdcCommon<1>;
    // false only for a source no converter of the block sees
    (void)Common::internal(brio::AdcInput::temperature, true);
    if (!brio::delay_us(clock, 120)) {                 // the sensor's start-up, the longer of the two chips'
        return false;
    }
    Adc::select(brio::AdcInput::vrefint);
    const uint16_t vdda = Adc::vdda_mv(Adc::read());
    Adc::select(brio::AdcInput::temperature);
    centi_c = Adc::temperature_centi_c(Adc::read(), vdda);   // hundredths of a degree
    (void)Common::internal(brio::AdcInput::temperature, false);
    return centi_c != INT32_MIN;                       // INT32_MIN: no factory words
}
```

### A differential pair

An excerpt, on an STM32H5: channel 18 as PA4 against PA5. The channel goes
in `AdcConfig.differential` (ADC_DIFSEL, written while the converter is
disabled, so through `init()`), and `init()` then runs the differential
calibration too. Both pads must sit near VREF+/2.

```cpp
using Pair = brio::AnalogDiff<brio::Pin<'A', 4>, brio::Pin<'A', 5>>;   // INP18, INN18

bool read_pair(int32_t& diff_counts) {
    using Adc = brio::Adc<1>;
    if (!Adc::init(clock, {.sample = brio::AdcSampleTime::c47_5, .differential = 1u << Pair::channel})) {
        return false;
    }
    Pair::claim();
    Adc::select(Pair{});
    diff_counts = static_cast<int32_t>(Adc::read()) - 2048;   // (VINP - VINN) x 2048 / VREF+
    return true;
}
```

**The pad of the negative input is then nobody else's.** Where the data
sheet's pad map was read, the driver keeps 28.4.7's caution in both orders:

- While channel 18 is differential on either converter, channel 19 (PA5,
  its negative input) is refused by `sequence()`, `select()` and
  `injected_sequence()` on both.
- `init()` and `configure()` refuse to make channel 18 differential while a
  sequence verb has left channel 19 in either converter's regular or
  injected group. A converter that holds it is moved off PA5 first, with
  `Adc<2>::select_channel(18)` for instance: PA4 is nobody's negative input.

A channel stays differential from the `init()` or `configure()` that made it
so to the next one or to `release()`, which also clears both sequences. A
converter merely disabled still takes PA5 from its neighbour.

Three limits. The caution is judged among the converters of one common
block; where converters of two blocks reach the same pad, as on the
STM32G4, the program keeps it. What the verbs never wrote is not judged:
out of reset and after `release()` each group's rank 1 names channel 0, so
a group started before a verb named its channels converts channel 0. And
the caution's one exception, the interleaved mode, where master and slave
convert the same differential channel, is allowed as any other.

### A stream into a ring, paced by a timer

The converter's regular data into a circular DMA ring, one conversion a
falling edge of TIM2's OC2. A ring here is a buffer the channel fills for
ever, lap after lap, and `HardwareRing` the consumer's view of it. An
excerpt, on an STM32H5 ([its DMA page](../stm32h5/dma.md) names the engines,
[the controller's](gpdma_v1.md) has their `service()` and their flags); TIM2
is configured to run. On an STM32G4 the engine is `DmaRxEngine<1, 1, uint16_t>`
too, its vector `DMA1_Channel1_IRQHandler`, and a pad and channel of that
chip:

```cpp
using Ring = brio::DmaRxEngine<1, 1, uint16_t>;       // GPDMA1 channel 1, half-word beats
alignas(4) uint16_t samples[512];                      // a power of two for HardwareRing
using View = brio::HardwareRing<samples, Ring>;

bool start_stream() {
    using Adc = brio::Adc<1>;
    if (!Adc::init(clock, {.trigger = brio::AdcTrigger::tim2_oc2, .edge = brio::AdcEdge::falling,
                           .sample = brio::AdcSampleTime::c24_5})) {
        return false;
    }
    brio::AnalogIn<brio::Pin<'A', 4>>::claim();
    if (!Adc::select_channel(18) || !Adc::claim_stream<Ring>(samples) || !Ring::start()) {
        return false;
    }
    Adc::start();                                      // conversions wait for the timer's edges
    return true;
}

// The channel's vector: claim_stream() enabled its interrupt line, so
// it must be bound.
extern "C" void GPDMA1_Channel1_IRQHandler() {
    const uint8_t f = Ring::service();
    if ((f & Ring::flag_error) != 0u) {
        (void)Ring::abandon();                         // a transfer error: counted, the channel reset
    } else {
        Ring::count_marks(f);                          // the laps the half and full marks show
    }
}
// the consumer: View::read_span(), then View::consume(n)
```

`claim_stream()` claims the engine's channel for this converter for the
whole image (`util/dma_owner.hpp`), binds the ring and sets the converter's
requests in circular mode.

**An overrun stops the requests** (28.4.26): the DMA did not serve one
before the converter had no room left. The program notices it by polling
`overrun()`, or by an interrupt: `interrupts(AdcFlag::overrun, true)`, the
converter's line enabled with `brio::Nvic::enable(Adc::irq())`, and its
vector bound to `isr()`. It then calls `restart_stream<Ring>()`, which stops
the group, throws the unread data away, restarts the ring at its first
element and starts the group again, and clears its view with
`View::clear()`. The restarted ring begins with a sample taken after the
restart.

Clearing OVR alone would be wrong: the requests go on from there with a datum
missing, and every sample after it stands under another rank. So where the DMA
takes the data `isr()` hands the flag back and does not clear it. It stops the
regular group, waiting for a few cycles of the converter's clock, and turns the
overrun's interrupt off, so that it is entered once. `overrun()` stays true for
the main loop, and `restart_stream()` turns the interrupt on again. In a pair's
regular modes it is both converters that stop, whichever was told, and a pair
whose data one request carries has no `restart_stream()`: the program stops the
master and its engine, throws away what each converter holds and its overrun
(`discard()` on both), turns the interrupt on, and starts the engine and the
master.

### Two converters together

An excerpt, on either chip: one start on the master, ADC1, converts a
channel on each at the same time. `dual()` wants the converters of the block
disabled, so it comes between the two `init()`s, which bring the clock up,
and the `enable()`s:

```cpp
bool together(uint8_t on_master, uint8_t on_slave, uint16_t& a, uint16_t& b) {
    using M = brio::Adc<1>;
    using S = brio::Adc<2>;
    if (!M::init(clock, {}) || !S::init(clock, {}) || !M::disable() || !S::disable() ||
        !brio::AdcCommon<1>::dual(brio::AdcDual::regular_simultaneous) || !M::enable() || !S::enable() ||
        !M::select_channel(on_master) || !S::select_channel(on_slave)) {
        return false;
    }
    M::start();                                        // the slave starts with it
    while (!M::ready() || !S::ready()) { }
    const uint32_t both = brio::AdcCommon<1>::data();  // the master's datum low, the slave's high
    a = static_cast<uint16_t>(both);
    b = static_cast<uint16_t>(both >> 16);
    return true;
}
```

In the interleaved modes the slave samples when the master has, `delay` + 1
cycles after, and the master's result waits for the slave's: both EOC come up
together, at the end of the slave's conversion (measured on an STM32H562RG, two
channels at 640.5 cycles). The master's EOC tells nothing earlier there; its
`AdcFlag::sampled` does.

The master's `start()` empties the master's data register alone. A slave
whose datum nobody took keeps it: read both through `data()`, or the slave's
own `result()`, before the next start.

## The cost

Instructions of the driver's own bodies in a release build (`-Os`) for the
STM32H562, a Cortex-M33, each compiled alone:

| Verb | Instructions | Bus accesses |
|---|---|---|
| `result()` | 4 | one load |
| `start()` | 9, and `discard()`'s | nothing waiting: two stores, a load of ADC_DR and six of ADC_ISR; a load of ADC_DR and up to six of ADC_ISR more for each result thrown away after the first. On an STM32G4, 11, with two stores and one load |
| `discard()` | 17, six of them in a loop | the start's, without its last store |
| `start_injected()` | 4 | one store |
| `isr()` and the read of a result | 15 | three loads, one store |
| `read()`, its poll outside | 23, and `discard()`'s | the start's, a load before it, a poll of ADC_ISR for as long as the conversion lasts, one load. A sequence under way to stop is one `discard()` more, a load, a store and the wait for ADSTART to fall |

**A polled conversion is the conversion.** One of 653 ADC cycles, timed on
an STM32H562 at 250 MHz with the converters at 62.5 MHz, took 2633 to 2647
core cycles; 2612 are the conversion, the rest the trigger's latency and the
poll. That `start()` did not empty the data register. This one adds a store
and seven loads to each start, where more than one result can wait, even when
none does: 35 cycles at the 5 a load takes there, and the loop around the
loads about as many again, by count and not measured. Six of the loads are the
looks that tell an empty register from one whose next result is on its way. An
STM32G4, where one result waits, pays a store and a load. A program that
starts often and cannot spend that lets the hardware pace the group, or runs
it continuously, and starts it once.

**A stream costs the CPU nothing a sample**: the ring's channel interrupts
at the half and at the end of a lap, and its vector is the DMA driver's. The
figures are on [the STM32H5's page](../stm32h5/adc.md).

The fastest conversion at 12 bits is 2.5 + 12.5 = 15 ADC cycles on a fast
channel, so the fastest rate is the ADC clock's over 15. The clock's ceiling
is the chip's.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/adc_v3_suite.hpp`. It is written against the block's description,
the manual's and the registers', and it asks nothing of the core that runs
it: a sequence that must be read datum by datum runs with the automatic
delay, so the converter waits for the core, and a time is the difference of
two runs that differ in the conversions alone, judged in ADC clock cycles.
**It passes on the block's model and on an STM32H562.**

It converts the internal reference and the temperature sensor, which every
chip has, and two pads where the board has a source of known voltages on
them. A letter is one group of verdicts, and on a board one command key of
the console:

| Letter | What it judges |
|---|---|
| `a` | the reset values, every writable field at one and at zero, on both converters; the bits `configure()` writes, and the combinations the chapter forbids refused |
| `b` | the way up and down: the regulator, both calibrations, a factor written back, the enable and the disable; each verb refused in the wrong state; `init()` and `release()` of a converter at work |
| `c` | the eight sampling times and the four resolutions, timed; the other clock roads; a kernel source that stands, refused; two converters on one clock |
| `d` | the internal sources against their limits; the two pads against the source; an input the converter does not see |
| `e` | alignment at each resolution; the four offsets, signed and saturated |
| `f` | sixteen ranks in order; continuous and discontinuous; a new sequence on a running group; what a running group refuses |
| `g` | results left unread: the overrun, the one result it leaves; EOS and the fall of ADSTART with the last; each result once, in order, EOC waited for; `start()`, `discard()`, `stop()` and a new channel over what nobody read, and the next result the new one; overwriting; what `start()` clears and what it leaves |
| `h` | the injected group: over a running regular group, by itself after it, a rank at a time, by a trigger; `stop()` of a sequence under way, of one that follows another, and of a group whose edge does not come |
| `i` | the three watchdogs: below, inside and above; the filter and what its count outlives; the group they guard; the side of the offset they compare on |
| `j` | the oversampler: ratios and shifts, a conversion an edge, the injected group alone |
| `k` | a hardware pace: an edge, the other, both; edges that come too early; bulb and trigger-controlled sampling |
| `l` | each interrupt alone, one entry, and what `isr()` hands back |
| `m` | a differential pair; the negative input's pad refused, on both converters, both groups and in both orders |
| `n` | the dual modes: what is refused, the pair's data, the interleaved delay between the two samplings and the results told together, the injected and the alternate modes |
| `o` | a stream into a ring, lap after lap; the ring starved, and `restart_stream()` with the timer stopped and with it running |
| `p` | a one-shot DMA block, and nothing past it |

A letter whose needs the board does not meet says so and skips: `m` and
parts of `d` and `n` want the source of voltages, `k` and parts of `h`, `j`
and `n` a timer, `o` and `p` a timer and two DMA channels.

**On a PC** the model of the block (`brio/host/sim_adc_v3.hpp`) samples,
converts and raises its flags in half cycles of its own clock, with the
pads' voltages, the timer's edges, the DMA and the interrupts beside it. It
is written from the manual, and where the manual is silent or the silicon does
otherwise, from what was measured on an STM32H562RG: its header lists those
points. The suite runs on two machines, a pair of converters that behave as an
STM32H5's and one alone that behaves as an STM32G4's, and on a third with
nothing but the internal sources, at six core speeds from a register access a
cycle to one every two hundred. The model
lists each rule of the manual the driver breaks on the way, and one is a
failure. Beside the letters the program stages what no board can: a clock
that stands, a stop and a change of channel at every instant of a
conversion, both data of a pair in one beat of the DMA, a DMA late for the
last datum of a sequence, a DMA late in a stream with a handler that only
calls `isr()`, on one converter and on a pair, and the arithmetic of the factory's words at
supplies no board has. What this proves is the driver against the
description, not the silicon.

Of 188 changes to the driver, each in a place a person gets wrong, the suite
and those cases tell 186. The last two make no difference: `stop()` would set
JADSTP in automatic injection too, were JADSTART up, and there the manual keeps
JADSTART clear (28.4.15); and the HCLK cycles of an ADC cycle, rounded down
instead of up, shorten `stop()`'s wait by less than a look's real cost
lengthens it, while on the model every such ratio is whole. Nor can the model
tell the order of `discard()`'s two steps: with the group at rest both leave
the register empty.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_adc_v3)
build-cmake/host/test_st_adc_v3
```

**On a board** the suite is the application `test_st_adc_v3` of the family's
project, and its source names the pads and what drives them. On an STM32H5
nothing is wired: the DAC's two outputs are on pads of the converters. On an
STM32G4 two jumpers bring them to pads both converters have, PA4 to PA0 and
PA5 to PA1. They would join two of the nets the other suites use, so they are
put in for this suite and taken out after it (`first output` and `second
output` in `test/st/nets_stm32g4.hpp`).
`brio flash` writes it, and `brio run <board> z` runs every letter and counts
the verdicts.

**What it leaves out**: the costs; the accuracy of a converter, which is the
silicon's; the errata; a transfer error of the DMA; the sampler of
`util/analog_sampler.hpp`; the load of a busy DMA controller, which
`test_stm32h5_analog` keeps on the STM32H5.

## Bench findings

Measured on two STM32H562 boards at 250 MHz with the converters at 62.5
MHz, a DAC channel on each pad as the source. No figure here comes from the
suite above, but for the interleaved pair's and the filter's last, and none is
an STM32G4's.

- **The calibration takes some 130 ADC cycles.** A calibration, of either
  mode, took 125 to 128 ADC cycles at 62.5 MHz, and a single-ended one 119
  to 120 at 32 MHz on the HSI: the same count at both rates within a tenth,
  so it is timed by the ADC clock. DS14258 table 95 prints tOFF_CAL as 1335
  with no unit and no limits; read as ADC cycles, that is ten times what was
  measured. `calibrate()`'s bound is sized for the data sheet's figure.
- **The two clock roads, timed.** One conversion of 653 ADC cycles took 2633
  to 2647 core cycles at HCLK / 4 and 5135 to 5152 on the HSI through PRESC
  / 1: 4 and 7.8 core cycles an ADC cycle, plus the trigger's latency and
  the poll.
- **An injected sequence over a running regular group**, continuous at 640.5
  cycles of sampling, put VREFINT and a pad in their own registers, and the
  regular group resumed. VREFINT converted by both groups agreed within 2
  counts.
- **The differential input**: one pad at 2048 + d and the other at 2048 - d
  read 2048 + d within 2 counts from d = -1000 to +1000.
- **The oversampler**: 64 plain conversions of a still level spread over 1
  or 2 counts; sixteen summed read 0 to 4 counts under sixteen times the
  plain mean, spread 9 to 18 counts of 65536; x16 shifted by 4 and x256 by 8
  gave the plain mean within 1, spread 0 or 1.
- **The interleaved pair**, two channels at 640.5 cycles of sampling and a
  delay of 8, on the STM32H562RG: the master sampled 2618 core cycles after
  the start and the slave at 5193, 2575 later, where 649 ADC cycles are 2596
  and the loop that looked took some 25 a turn; both EOC at 5252.
- **The offsets and the watchdogs**: a negative offset of 2048 reads 1000 as
  -1048 to -1050 and 3000 as 949 to 951; saturated reads 0, positive and
  saturated 4095; watchdog 1's filter of 4 raised its flag on the fourth
  conversion out of the window, counted from one inside, on every run; counted
  from conversions already outside another window, on the first.
- **The overrun's recovery**: with a 500 ksps stream, its ring's channel
  suspended for 100 us raised OVR every time. After `restart_stream()` and
  `View::clear()` OVR was clear, the ring held nothing before the first
  trigger, and the 4096 samples from the restart's first were in order -
  with the timer stopped and with it running, the channel running again at
  the recovery or still suspended.
- **A one-shot DMA block**: 1000 samples filled the block once in 1000
  trigger periods, one interrupt, the channel stopped by itself; for 500
  triggers after it no request and no overrun (28.4.26), and nothing written
  past the block.
- **The dual regular simultaneous mode**: one start on the master converted
  both, ADC_CDR holding 1099 to 1102 low and 2897 to 2899 high for 1100 and
  2900.
- **The vendor's library** sets ADEN again while ADRDY is clear, as
  `enable()` does (28.4.9's four cycles); its calibration is the same
  procedure.

## Not covered yet

Driver gaps, each with its reason:

- **The injected queue of contexts**: declined (ES0565 2.7.1, 2.7.2, no
  user).
- **Trigger-controlled sampling on the software trigger (SWTRIG)** and **the
  gain compensation**: born with their first user.
- **AWDx_OUT to a timer's ETR**: born with its first user, on the timer's
  side.
- **The reset sequence under 28.4.7's caution**: a group started before a
  sequence verb named its channels converts channel 0, unjudged. Judging the
  registers instead of what the verbs wrote would refuse a differential
  channel beside every converter `init()` has just brought up.
- **28.4.7's caution between two common blocks**: a pad that converters of
  two blocks reach is the program's to keep.
- **An offset that must saturate under a watchdog**, on a chip that compares
  after the offset: stated above, checked by nothing.
- **A threshold watcher and a multi-consumer arbiter in util/**: the design
  page's "What is deliberately not here".

Proven on the model, not on silicon:

- **Everything, on an STM32G4**: the suite has passed on an STM32H562 alone. An
  STM32G474 has one place for a result where that chip has three, so the rules
  of "Results left unread" that come from the three are not its own.
- **The sampler over this converter** (`util/analog_sampler.hpp`, one
  interrupt a result), with `select()`'s stop and restart under a hardware
  pace.
