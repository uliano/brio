# ADC, version 2 of ST's block

This page is for a programmer who needs to measure a voltage: a pad, the
supply itself through the internal reference, the die's temperature, the
backup battery - one conversion at a time, a sequence, or a stream that the
DMA writes into RAM while the program does something else. The block is
version 2 of ST's analog-to-digital converter: 12 bits, one sequence, three
watchdogs, an oversampler. The STM32G0 carries it, and its driver is
`brio/st/adc_v2.hpp` ([README.md](README.md) says what a version is and how
its description is proven). It is a different block from
[version 3](adc_v3.md), the STM32G4's and the STM32H5's: one converter and
not several, no injected group, no offsets, no differential inputs, and a
sampling time chosen from two and not a channel each.

Section numbers on this page are RM0444's, the STM32G0's manual.

What a chip decides around the block - the limits of its clock, the
interrupt line, the triggers, which pad is which channel, what its internal
sources need - is on the family's page, [the STM32G0's](../stm32g0/adc.md).

A program includes its family's `adc.hpp` and writes the names that header
gives. `Adc` is the converter: a chip has one, so it is a type with static
members and nothing to instantiate. `AnalogIn<Pin, channel>` is a pad on a
channel. A program may also hand `Adc` to the sampler of
[design/analog.md](../design/analog.md), an optional service that walks a
list of inputs and publishes each result as an event; nothing here needs it.

The smallest use is a pad read in millivolts. The converter compares the pad
with its reference, VREF+, so the program measures VREF+ first, through
VREFINT, an internal voltage ST measured in production. This is a complete
function. It assumes the board's clock is initialized (`clock` is an object
of the board file's clock type) and SysTick counting (`Ticker::init(clock)`):

```cpp
#include "board.hpp"
#include "stm32g0/adc.hpp"
#include "util/analog.hpp"

constexpr board::Clock clock;
using Sense = brio::AnalogIn<brio::Pin<'A', 4>, 4>;    // the channel is the data sheet's

bool measure(uint16_t& mv) {
    using Adc = brio::Adc;
    // 160.5 cycles of sampling: 5 us at 32 MHz, past the 4 us VREFINT wants
    if (!Adc::init(clock, {.sample1 = brio::AdcSampleTime::cycles160_5})) {
        return false;                                  // a refused configuration, or a step that failed
    }
    (void)Adc::vrefint(true);                          // its buffer on: false only while converting
    if (!brio::delay_us(clock, 12)) {                  // its start-up
        return false;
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

- **`init()` can fail, and says so.** Out of reset the converter is powered
  down. `init()` raises its regulator and waits for it (through
  `delay_us()`, which is why SysTick must be counting), calibrates it,
  writes the configuration and enables it. Each wait is bounded. False means
  a configuration or a clock it refuses, or a step that did not end.
- **An internal source comes after `init()`**, whose reset pulse takes the
  sources' switches with it. It then needs its start-up time before its first
  conversion, and a minimum sampling time in every one: the figures are the
  chip's.
- **A reading is in volts only once the reference is known**, as it is at
  that moment. Where VREF+ reaches the chip through a resistor, every load on
  it moves it: measure it in the state the conversions will see.
- **The number beside the pad is the caller's.** No device header lists which
  pad is which channel, so nothing checks it: a wrong number reads another
  pad.
- **Every register has a state it may be written in, and the silicon does not
  protect itself** (15.3.7). The verbs check the state and answer false,
  having written nothing.

**No chip has run this driver.** It is proven on a model of the block written
from the manual ("The suite" below). The measurements under "Bench findings"
were taken on the STM32G0 with that family's previous driver.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0444 Rev 6, chapter 15 | the block; the section numbers of this page |
| ES0548 Rev 3, 2.6.1 to 2.6.5 (STM32G0B1/G0C1) | the errata of the block |
| ES0418 Rev 5, 2.6.1 to 2.6.7 (STM32G071/G081) | the same, and two more |
| ES0487, 2.5.1 to 2.5.6 (STM32G031/G041) | the same, numbered otherwise |

The data sheets, whose figures are the chip's, are on the family's page.

Driver: `brio/st/adc_v2.hpp`, over the register description
`brio/st/regs/adc_v2.hpp`; the family's table and names in
`stm32g0/adc.hpp`. Test suite: `test/st/adc_v2_suite.hpp`.

## What the silicon does

**Power is a procedure (15.3.2 to 15.3.4).** The regulator (ADVREGEN) and its
start-up, then a self-calibration of 82 ADC cycles, then the enable handshake
(ADEN, ADRDY). The calibration's factor, seven bits in ADC_CALFACT, "may vary
from chip to chip", and what the hardware leaves there is the factor less
one: 15.3.3's procedure adds the one and writes it back, which only an
enabled converter takes. `init()` does all of it. The procedure's last step,
the average of eight calibrations, is optional and is left to a program that
wants it (`calibrate()`, `calibration()`, `set_calibration()`).

**The sequencer has two faces and a handshake (15.3.8).** ADC_CHSELR is a bit
a channel, scanned in numeric order, upward or downward; or, with CHSELRMOD
set, a list of up to eight channels among 0 to 14, in the order written.
Either way what is written holds from the moment CCRDY rises, and a start
before it "is ignored" (15.3.12). Every verb that writes the channels waits
for CCRDY.

**No register says which channel a result came from.** `selected()` is the
driver's memory of the last selection. With one channel selected it is exact.
In a longer sequence it is the first channel, and the program labels its
results by their order.

**The clock is two roads (15.3.5).** PCLK divided by 1, 2 or 4 is synchronous
with the bus: no jitter between a timer's trigger and the conversion's start.
Undivided, it wants the AHB's and the APB's prescalers in bypass, for the duty
cycle. The other road is a clock the RCC selects, divided by 1 to 256.

**A conversion is sampling plus 12.5 cycles** at 12 bits (15.3.13; 10.5, 8.5
and 6.5 at 10, 8 and 6 bits). Two sampling times are set for the converter,
each one of eight between 1.5 and 160.5 cycles, and a bit a channel says which
of the two it takes (15.3.9). The higher the resistance of what drives the
pad, the longer it must be: the data sheet has the table.

**The data (15.5, 15.8).** A result is right- or left-aligned. One result
waits to be read; a second one raises OVR, and OVRMOD says which of the two
is lost. The oversampler sums 2 to 256 conversions and shifts the sum right by
0 to 8. The shift changes the full scale, and `result_steps()` is that full
scale, what `util/analog.hpp`'s arithmetic asks for.

**The watchdogs (15.7).** Each compares the datum with a window of two 12-bit
thresholds: the first over one channel or all, the other two over a mask of
channels, which is also their enable. The thresholds may move while the
converter runs, the channels may not.

### The errata, and how they are answered

Numbers are ES0548's; the other two sheets have the same items.

- **2.6.1**, the overrun flag may stay low when EOC is cleared in the bus
  cycle in which a new result lands: an obligation of the reader, stated on
  `result()`: read well inside one conversion's time.
- **2.6.2**, a write of ADC_CFGR1 with ADEN set resets the resolution, and
  **ES0418's 2.6.4**, a write of ADC_CFGR2 with ADEN set resets CKMODE: every
  verb that writes one of the two first sees the converter disabled, or
  answers false.
- **2.6.3**, watchdog 1 on a single channel misses a channel that is not the
  first of its sequence: stated on `watchdog1()`. Make the channel the first,
  or use watchdog 2 or 3.
- **2.6.4**, a sampling time of 1.5 or 3.5 cycles lasts one more in a single
  conversion or in the first of a sequence. `conversion_half_cycles()` gives
  the manual's figure, without it.
- **2.6.5**, the calibration may not cover the offset with VREF+ under 3.0 V,
  on the first revision of each part: the factor is then 0x00 or 0x7F before
  the one is added. `init()` leaves it in `calibration()` as 1 or 0x7F, for a
  program that must know.

## The silicon's offer, and what this driver takes

| Offer | Taken? | Why |
|---|---|---|
| PCLK / 1, 2, 4 | yes, / 2 the default | no jitter on a timer's trigger |
| The RCC's clock through PRESC | yes | a rate the bus does not give, and one a change of the bus does not move |
| The regulator and the calibration | yes | `init()`; `set_calibration()` for a program that keeps a factor |
| The average of eight calibrations | no | optional in 15.3.3; the verbs let a program do it |
| Two sampling times, a bit a channel | yes | `sample1`, `sample2`, `sample2_channels` |
| The bit-a-channel sequence, both directions | yes | `sequence()`; `select()` is its one-channel case |
| The list of eight in any order | yes | `sequence_ordered()`, with `.ordered_sequence` |
| Single, continuous, discontinuous | yes | the configuration's |
| The hardware triggers, each edge or both | yes | the family's `AdcTrigger`; one whose timer the part lacks is refused |
| The low-frequency trigger mode (LFTRIG) | yes | `.low_frequency_trigger`, for conversions more than 100 us apart |
| Wait mode | yes | a slow reader paces the converter, with no overrun |
| Auto-off | yes | the converter powered down between conversions |
| OVRMOD | yes | the oldest result by default; the newest for a reader that wants the last |
| The DMA request, one-shot and circular | yes | `dma_request` and `data_address()` for an engine of the family's DMA driver |
| Three watchdogs, thresholds that move while it runs | yes | `watchdog1()` to `watchdog3()`, `watchdog_thresholds()` |
| The watchdogs' outputs to the timers (AWDx_OUT) | no | the timer's side of it is born with its first user |
| The oversampler, a trigger a sum or a conversion | yes | a ratio and shift whose sum passes 16 bits are refused |

## Types and verbs

### Vocabulary

`AdcRes`, `AdcSampleTime`, `AdcClockMode`, `AdcPresc`, `AdcEdge`,
`AdcScanDir`, `AdcOversampling` and `AdcFlag` are the block's.
`AdcAsyncSource`, `AdcTrigger`, `AdcInput` and `AdcFactory`, the chip's three
factory words, are the family's. One structure, `AdcConfig`, configures the
converter, every field with its default:

- the clock: `clock_mode` (`pclk_div2`), and on the asynchronous road
  `async_source` and `prescaler` (`div1`);
- the conversion: `resolution` (12 bits), `left_aligned` (false), `sample1`
  (1.5 cycles), `sample2` (160.5) and `sample2_channels` (0: every channel
  takes `sample1`);
- the sequence: `ordered_sequence` (false), `scan` (`forward`),
  `continuous`, `discontinuous`, `wait`, `auto_off` (false);
- the data: `overrun_overwrite`, `dma`, `dma_circular` (false);
- the trigger: `trigger`, `trigger_edge` (`none`: the software trigger),
  `low_frequency_trigger` (false);
- the oversampler: `oversampling` (false), `oversampling_ratio` (x2),
  `oversampling_shift` (0), `triggered_oversampling` (false).

`adc_config_valid()` is the manual's rules on the combinations, as arithmetic
that can be asked at compile time: a reserved code, a channel the converter
does not number, a trigger whose timer the part lacks, CONT with DISCEN
(15.4.1) or with a triggered sum, left alignment with the oversampler (15.8.1),
a sum past 16 bits, circular DMA without DMA. `adc_clock_hz()`,
`adc_result_steps()`, `adc_result_max()`, `adc_sample_time_of()` and
`adc_conversion_half_cycles()` are the arithmetic a program sizes a pace with.

### The converter: `Adc`

- **Setup** (its waits are bounded, and mask nothing): `init(clock, cfg,
  async_hz)`, `release()`, `regulator_on(clock)`, `regulator_off()`,
  `calibrate()`, `set_calibration(factor)`, `enable()`, `disable()`,
  `configure(cfg)`, `async_source(s)`, the internal sources' `vrefint(on)`,
  `temperature(on)` and `vbat(on)`, and the watchdogs.
- **Selection**: `select(input)` answers nothing, the form the sampler calls;
  `select_sync(input)` is the same and says whether it took;
  `select_channel(ch)` takes a number, `sequence(mask)` a bit a channel,
  `sequence_ordered(order, count)` a list. A running sequence is stopped and
  restarted around the write.
- **Per conversion** (no wait, from any context): `start()`, `discard()`,
  `result()`, `ready()`, `sequence_done()`, `overrun()`, `flags()`,
  `clear_flags()`, `selected()`, `watchdog_thresholds()`, and `isr()`, the
  body of the converter's vector: it clears the armed flags it finds and
  returns them, and leaves EOC to the handler's `result()`, whose read clears
  it. An overrun with the DMA on is its one exception, and its one wait ("A
  stream into a ring" below).
- **Polled**: `read()` (one conversion, 0 on a time-out), `read(out, spins)`
  (the same with an answer), `read_settled(count)` (`count` conversions, the
  last returned: the earlier ones let a source that a change of channel
  disturbed settle), `stop()`.
- **Arithmetic**: `result_steps()`, `sample_steps()`,
  `conversion_half_cycles(ch)`, `adc_hz(pclk_hz)`, `vdda_mv(vrefint_data)`,
  `temperature_centi_c(ts_data, vdda_mv)`.
- **Under a clock that changes**: `prepare()` and `commit()`, which a
  `DynamicClock` with `Adc` among its users calls.

Some of them carry a rule of their own:

- **`start()` throws away what nobody read.** A datum left behind would be
  handed out as the new sequence's, or become its overrun. So `start()` reads
  ADC_DR, clears OVR, then sets ADSTART. `read()`, and a selection on a running
  sequence, start through it: the first result after them is always the new
  one. A program that counts overruns asks `overrun()` before it starts again.
- **With the DMA on, `start()` throws nothing away**: the reader is the DMA,
  and a datum taken from under it would shift the buffer for good. A program
  that starts each sequence by software then waits, before the next, until the
  DMA has taken the last datum, `ready()` false.
- **`configure()` is for a disabled converter.** It keeps watchdog 1's
  channel and enable, and it writes the RCC's selector where the clock is the
  asynchronous one. Where it changes the sequencer's face or direction, what
  ADC_CHSELR held is read the new way: select the channels again.
- **Conversions more than 100 us apart want `low_frequency_trigger`, or
  `auto_off`.** Left enabled and idle for longer than the data sheet's tIDLE
  (100 us at most on the STM32G0, DS13560 table 62), the converter leaks, and
  the next result "might be corrupted" (15.4.6). With LFTRIG every start and
  every trigger rearms it, for one ADC cycle more. The rest counts from the end
  of the last conversion or from the enable, so a pad read now and then, the
  sampler at a pace of milliseconds, and a stream whose first edge is far off
  are all such cases. In wait mode only the first trigger rearms it: read each
  result within the same time. No verb checks it.
- **`read()` converts the sequence's first channel, and stops what runs.** The
  others of a longer sequence go on after it returns. A sequence still under way
  at the call is stopped, its results lost, and begins again: so two calls in a
  row give the first channel twice, whatever time lies between them. In
  discontinuous mode each call converts the next of the sequence. In continuous
  mode a running converter is not stopped, and the answer is the next result to
  come, whichever channel's. With the DMA on it is not the verb: it would take
  the engine's datum.
- **A clock that changes stays inside the converter's two limits.** Over the
  ceiling `commit()` divides PCLK further. Under the floor nothing can, nor
  over the ceiling where the asynchronous source is the core's own clock behind
  its fixed divider: there `prepare()` answers `cannot` and the clock does not
  switch. PCLK over 4 reaches the STM32G0's floor of 0.14 MHz at 560 kHz. A
  program that wants such a rate calls `release()` before the switch and
  `init()` after it.
- **`read()` refuses what it could wait for ever on**: a disabled converter, a
  hardware trigger, a trigger a conversion of the sum. Its default bound, a
  million looks, is longer than any conversion but the slowest ones: 256 of
  173 cycles at 0.14 MHz are 316 ms, and there the program passes its own
  `spins`.
- **`enable()` waits for the ready flag**, so it is called with the ready
  interrupt off: the handler would take the flag. In auto-off the flag does
  not rise and only ADEN is waited for: there the program lets ten ADC cycles
  pass before a `disable()` (15.3.4's note).
- **A watchdog's thresholds are 12-bit numbers at every resolution.** Below
  12 bits their low bits must be zero (table 77), and the verbs refuse others.
- **`release()` can answer false**, and then it has written nothing more: a
  conversion did not stop within the bound. It happens when the converter's
  clock stands: give it back and call `release()` again.

## How to use it

### A sequence, by hand

An excerpt (the converter's channels claimed, VREFINT on): three channels
converted in the order given, one start.

```cpp
if (!brio::Adc::init(clock, {.sample1 = brio::AdcSampleTime::cycles160_5,
                             .ordered_sequence = true, .wait = true})) {
    return false;
}
(void)brio::Adc::vrefint(true);                        // and its start-up, as above
const uint8_t order[3] = {5, 13, 4};                   // PA5, VREFINT, PA4 on an STM32G0
if (!brio::Adc::sequence_ordered(order, 3)) {
    return false;
}
brio::Adc::start();
for (uint16_t& v : values) {                           // uint16_t values[3]
    while (!brio::Adc::ready()) { }
    v = brio::Adc::result();                           // EOC cleared by the read
}
```

`.wait = true` makes the converter wait for each read before it converts the
next channel. Without it the loop must keep up: a result that finds the last
one unread is lost and raises OVR.

### The die's temperature

An excerpt (`clock` as in the smallest use). The sampling is longer than the
sensor wants, 5 us. `.low_frequency_trigger` is there because the converter
rests for more than 100 us before its first conversion:

```cpp
bool die_temperature(int32_t& centi_c) {
    using Adc = brio::Adc;
    if (!Adc::init(clock, {.sample1 = brio::AdcSampleTime::cycles160_5, .low_frequency_trigger = true})) {
        return false;
    }
    (void)Adc::vrefint(true);
    if (!Adc::temperature(true) || !brio::delay_us(clock, 120)) {   // the sensor's start-up, the longer
        return false;
    }
    Adc::select(brio::AdcInput::vrefint);
    const uint16_t vdda = Adc::vdda_mv(Adc::read());
    Adc::select(brio::AdcInput::temperature);
    centi_c = Adc::temperature_centi_c(Adc::read(), vdda);   // hundredths of a degree
    (void)Adc::temperature(false);
    return centi_c != INT32_MIN;                       // INT32_MIN: no factory words
}
```

The factory took its two readings at its own supply, so the driver brings the
datum to that supply first: the step 15.9's formula leaves to the reader.

### A stream into a ring, paced by a timer

One conversion a rising edge of a timer's trigger output, into a circular DMA
ring: a buffer the channel fills for ever, lap after lap. An excerpt, on an
STM32G0 ([its DMA page](../stm32g0/dma.md) names the engines); TIM3 is
configured to run, its trigger output its update event:

```cpp
using Ring = brio::DmaRxEngine<1, 1, uint16_t>;       // DMA1 channel 1, half-words
alignas(4) static uint16_t samples[512];                // a power of two for HardwareRing

bool start_stream() {
    using Adc = brio::Adc;
    if (!Adc::init(clock, {.sample1 = brio::AdcSampleTime::cycles39_5,
                           .dma = true, .dma_circular = true,
                           .trigger = brio::AdcTrigger::tim3_trgo,
                           .trigger_edge = brio::AdcEdge::rising,
                           .low_frequency_trigger = true})) {   // the first edge may come late
        return false;
    }
    brio::AnalogIn<brio::Pin<'A', 4>, 4>::claim();
    brio::Dma<1>::bus_clock(true);
    Ring::arm(Adc::data_address(), Adc::dma_request, samples);
    if (!Adc::select_channel(4) || !Ring::start()) {
        return false;
    }
    Adc::start();                                      // conversions wait for the timer's edges
    return true;
}
```

`HardwareRing<samples, Ring>` (`util/ring.hpp`) is the program's view of what
the ring holds, and the channel's vector is the engine's
([bdma_v1.md](bdma_v1.md)).

**An overrun stops the requests** (15.5.5): the DMA did not serve one before
the next result landed. What the ring holds is good, and nothing more comes. The
program notices it by polling `overrun()`, or by an interrupt:
`interrupts(AdcFlag::overrun, true)` before the start, the converter's line
enabled, and its vector bound to `isr()`.

Clearing OVR alone would be wrong: the requests go on from there with a datum
missing, and every sample after it stands under another channel. So with the
DMA on `isr()` hands the flag back and does not clear it. It stops the
converter, waiting for a few cycles of the converter's clock, and turns the
overrun's interrupt off, so that it is entered once. `overrun()` stays true for
the main loop. The way back is the same however the program noticed, in this
order:

1. `Adc::stop()`: no conversion under way, so no request either.
2. `Ring::stop()`: the channel off.
3. `Adc::discard()`: the unread datum and OVR gone. With the DMA on `start()`
   does not do this.
4. `Adc::interrupts(AdcFlag::overrun, true)`, in a program that wants the next
   overrun told too.
5. `Ring::start()`: the ring from its first element.
6. The view's `clear()`, then `Adc::start()`.

The restarted ring begins with a sample taken after the restart.

## The cost

Instructions of the driver's own bodies in a release build (`-Os`) for the
STM32G0B1, a Cortex-M0+, each compiled alone, its return included:

| Verb | Instructions | Accesses to the converter |
|---|---|---|
| `result()` | 4 | one load |
| `start()` | 12 | a load of ADC_DR and two stores; with the DMA on, one store |
| `isr()` | 15 | two loads, one store |
| `isr()` and the read of a result | 20 | three loads, one store |
| `read()` | 35 | the start's, a load before it, a poll of ADC_ISR for as long as the conversion lasts, one load. A sequence under way to stop is a load of ADC_DR, a load and two stores more, and the wait for ADSTART to fall |

The fastest conversion at 12 bits is 1.5 + 12.5 = 14 ADC cycles, so the fastest
rate is the ADC clock's over 14. The clock's ceiling is the chip's. A stream
through the DMA costs the CPU nothing a sample.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/adc_v2_suite.hpp`. It is written against the block's description, the
manual's and the registers', and it asks nothing of the core that runs it: a
sequence that must be read datum by datum runs in wait mode, so the converter
waits for the core, and a time is the difference of two runs that differ in the
conversions alone, judged in ADC clock cycles. **No board has run it: it has
run on the block's model only.**

It converts the internal reference and the temperature sensor, which every
chip has, and two pads where the board has a source of known voltages on them.
A letter is one group of verdicts, and on a board one command key of the
console:

| Letter | What it judges |
|---|---|
| `a` | the reset values, every writable field at one and at zero; the bits `configure()` writes, and the combinations the chapter forbids refused |
| `b` | the way up and down: the regulator, the calibration, a factor written back, the enable and the disable; each verb refused in the wrong state; `init()` and `release()` of a converter at work |
| `c` | the eight sampling times and the four resolutions, timed; the other clock roads, and the way from one to the other; a source that stands, a rate out of the limits, refused; `prepare()` and `commit()` |
| `d` | the internal sources against their limits; the two pads against the source |
| `e` | alignment at each resolution |
| `f` | the bit-a-channel sequence both ways and the list; continuous and discontinuous; a new selection on a running sequence |
| `g` | results left unread: the overrun, what is kept, overwriting; what `start()` clears and what it leaves |
| `h` | the three watchdogs: below, inside and above; the channels they guard; thresholds moved while it converts |
| `i` | the oversampler: ratios and shifts, a sum at full width |
| `j` | a hardware pace: an edge, the other, both; edges that come too early; a conversion a trigger of a sequence and of a sum |
| `k` | each interrupt alone, one entry, and what `isr()` hands back |
| `l` | a stream into a ring, lap after lap; the ring starved, and the recovery above, the overrun polled for and told by its interrupt |
| `m` | a one-shot DMA block, and nothing past it |
| `n` | wait mode: no overrun, the reader is the pace; auto-off: powered down between conversions |

A letter whose needs the board does not meet says so and skips: the pads of `d`
want the source of voltages, `j` and `l` a timer, `l` and `m` a DMA channel.

**On a PC** the model of the block (`brio/host/sim_adc_v2.hpp`) samples,
converts and raises its flags in half cycles of its own clock, with the pads'
voltages, the timer's edges, the DMA and the interrupts beside it. It is
written from the manual, and its opening comment lists what the manual leaves
open and what is assumed there. The suite runs on three machines - one with
everything, one with the least a part has and no factory word for the
temperature, one with neither timer nor DMA - at six core speeds, and with its
letters forwards, backwards and in pairs. The model lists each rule of the
manual the driver breaks on the way, and one is a failure. Beside the letters
the program stages what no board can: a clock that stands, a stop, a change of
channel and a disable at every instant of a conversion, a DMA late for the
last datum of a sequence, a channel selection never acknowledged, and the
arithmetic of the factory's words at supplies no board has; a DMA late once in a
stream, with a handler that only calls `isr()`; and the sampler of
`util/analog_sampler.hpp` over this converter at both its paces. What this proves
is the driver against the description, not the silicon.

Of 136 changes to the driver, each in a place a person gets wrong, the suite and
those cases tell 135. The last makes no difference: `enable()` would not clear
ADRDY before it sets ADEN, and `disable()` has already cleared it.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_adc_v2)
build-cmake/host/test_st_adc_v2
```

**On a board** the suite is the application `test_st_adc_v2` of the family's
project, and its source names the pads and what drives them. On an STM32G0
with a DAC nothing is wired: the DAC's two outputs are on pads of the
converter. `brio flash` writes it, and `brio run <board> z` runs every letter
and counts the verdicts.

**What it leaves out**: the costs; the accuracy of a converter, which is the
silicon's; the errata; the pad map; the triggers but one; a transfer error of
the DMA; on a board, the sampler of `util/analog_sampler.hpp`.

## Bench findings

Measured on STM32G0 boards at 64 MHz with that family's previous driver. No
figure here comes from the suite above. That driver calibrated the converter
at 64 MHz, above its clock's ceiling, and left the factor as the hardware
gives it, less one.

- **A conversion's time is the manual's to the cycle.** 256 conversions
  counted by a DMA channel at PCLK / 2, on an STM32G0B1RE, over what is paid
  once (the trigger's latency, the start's call, the poll), 116 to 243 core
  cycles:

  | sampling + conversion, ADC cycles | predicted | measured |
  |---|---|---|
  | 1.5 + 12.5 (12 bits) | 14.0 | 14.0 to 14.5 |
  | 3.5 + 12.5 | 16.0 | 16.0 to 16.5 |
  | 7.5 + 12.5 | 20.0 | 20.0 to 20.5 |
  | 39.5 + 12.5 | 52.0 | 52.0 to 52.5 |
  | 7.5 + 6.5 (6 bits) | 14.0 | 14.0 to 14.5 |
  | 160.5 + 12.5 | 173.0 | 173.0 to 173.5 |

- **ES0548 2.6.4 is one ADC cycle.** Single conversions timed by the core's
  wake from WFI, not by a poll, whose turn is as long as what it would
  measure: from 1.5 to 7.5 cycles of sampling the step was 10 core cycles
  where the manual gives 12; from 7.5 to 39.5, where the erratum is not, 64
  as the manual gives.
- **A forbidden write is not one thing here.** With the converter enabled,
  ADC_CFGR1 took a watchdog's bit, and lost the resolution by it (ES0548
  2.6.2); ADC_AWD2CR ignored the same forbidden write in silence.
- **ES0548 2.6.3 reproduces.** Watchdog 1 on the second channel of a sequence
  raised nothing for a reading out of its window; on the first channel, as far
  out, it flagged.
- **The oversampler**: a pad's spread over 64 conversions fell from 4 to 7
  counts to 2 with x16 shifted by 4, the mean unmoved; unshifted, the sum of 16
  read 32616 of 65536 for 2038 of 4096.
- **Wait mode**: a continuous converter nobody reads overran within a
  millisecond; in wait mode it never did.
- **Auto-off costs its start-up**: a conversion took 2390 ns with the
  converter awake and 3046 to 3261 ns with auto-off.
- **The asynchronous sources**: a conversion took 2883 core cycles from
  HSI16 / 4 and from SYSCLK / 16, and 753 from SYSCLK / 4.
- **A precharged pad is no source of voltage.** The converter's sampling
  capacitor is of the order of a pad's own, so the first conversion shares the
  charge and reads well short of the rail.
- **A floating pad read continuously settles at a level that the conversions
  themselves hold**: about 1.22 V on an STM32G0B1RE board, repeatable to a
  count, and five hundred counts away after ten milliseconds without
  conversions.

## Not covered yet

Driver gaps, each with its reason:

- **The watchdogs' outputs to a timer (AWDx_OUT)**: born with their first
  user, on the timer's side.
- **A verb that joins the converter and a ring**, as version 3's
  `claim_stream()`: the program writes the lines above.
- **The data sheet's maximum time between conversions without
  `low_frequency_trigger`**: the program's to keep; the model reports it, the
  driver does not look.

Proven on the model, not on silicon:

- **Everything, in the driver's present form.** What the measurements above
  cover of it: the power procedure but its order of the clock and the
  factor's one, single conversions, sequences both ways, the timing, the
  watchdogs, the oversampler, wait mode and auto-off. **What no measurement
  covers**: the factor plus one written back, a selection on a running
  sequence, the low-frequency trigger mode, the recovery of a stream.
- **The sampler over this converter** (`util/analog_sampler.hpp`), with
  `select()`'s stop and restart; the previous driver ran it on a board.
- **What the manual leaves open**, assumed the harder way in the model: for how
  long ADEN is refused after a calibration (`enable()` gives it again until it
  holds), whether CCRDY rises on a selection written again as it was, and what
  a triggered sum does to ADSTART under the software trigger.
