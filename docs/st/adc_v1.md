# ADC, version 1 of ST's block

This page is for a programmer who needs to measure a voltage: a pad, the
supply itself through the internal reference, the die's temperature, the
backup battery - one conversion at a time, a sequence, or a stream into a
ring in RAM that the DMA fills while the program does something else. The
block is version 1 of ST's analog-to-digital converter: 12 bits, a regular
group of up to sixteen ranks and an injected group of up to four, one
watchdog, four offsets, and up to three converters that work together. The
STM32F4 carries it, and its driver is `brio/st/adc_v1.hpp`
([README.md](README.md) says what a version is and how its description is
proven).

Section numbers on this page are RM0090's, the manual of the STM32F405 to
F439: 13.3 the functions, 13.8 the data, 13.9 the converters together, 13.13
the registers. RM0390 (STM32F446) has the same numbers, RM0386 (STM32F469) the
same chapter as its 14 and RM0383 (STM32F411) as its 11.

What a chip decides around the block - how many converters it has, their
clock, vector, triggers and DMA requests, which pad is which channel, the
internal sources' channels and the factory's words - is on the family's page,
[../stm32f4/adc.md](../stm32f4/adc.md).

A program includes `stm32f4/adc.hpp` and writes the names that header gives.
`Adc<n>` is converter n. `AdcCommon` is what the converters share: the
clock's divider, the switches of the internal sources, the dual and triple
modes, the one reset line. `AnalogIn<Pin, channel>` is a pad on a channel. A
program may also hand `Adc<n>` to the sampler of
[design/analog.md](../design/analog.md), an optional service that walks a
list of inputs and publishes each result as an event; nothing here needs it.

The smallest use is a pad read in millivolts. The converter compares the pad
with its reference, VREF+, so the program measures VREF+ first, through
VREFINT, an internal voltage ST measured in production. This is a complete
function. It assumes the board's clock is initialized (`clock` is an object
of the board's clock type, a static one) and SysTick counting
(`Ticker::init(clock)`):

```cpp
#include "stm32f4/adc.hpp"
#include "stm32f4/delay.hpp"
#include "util/analog.hpp"

using Sense = brio::AnalogIn<brio::Pin<'A', 4>>;       // channel 4, from the data sheet's map

bool measure(uint16_t& mv) {
    using Adc = brio::Adc<1>;
    if (!Adc::init(clock, {})) {                       // 12 bits, one conversion each time
        return false;                                  // no legal divider, or no time base
    }
    // 480 cycles of sampling: 21 us at 22.5 MHz, past the 10 us VREFINT wants
    Adc::sample_time_all(brio::AdcSampleTime::cycles480);
    brio::AdcCommon::internal_sources(true);           // VREFINT and the sensor, on
    if (!brio::delay_us(clock, 10)) {                  // their start-up time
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

- **`init()` can fail, and says so.** The converter's clock is the APB2 bus
  clock divided by 2, 4, 6 or 8. `init()` takes the smallest divider that
  keeps it at or below its third argument, by default the data sheet's most,
  and refuses where none does or where the least is missed. It refuses a
  configuration the chapter forbids. False comes too when `delay_us()` refuses
  the wait for the converter to stabilize, because SysTick is not counting.
- **A channel is sampled for 3 cycles until the program says otherwise.** That
  suits a source of a few hundred ohms. `sample_time()` is per channel, and
  the data sheet has the formula for the source's resistance.
- **A pad is not analog out of reset on this family**: `claim()` is not a
  formality.
- **An internal source needs its start-up time** after
  `internal_sources(true)`, and a minimum sampling time in every conversion.
- **A sequence is not written while a group converts**, the regular one or the
  injected one. The write would reset the conversion and nothing would start
  it again, which is an erratum too. `select()` and its siblings refuse, and
  `select()` alone has no answer to give: a program that is not sure uses
  `select_sync()`.

**No chip has run this driver in its present form.** It is proven on a model
of the block written from the manual ("The suite" below). The measurements
under "Bench findings" were taken on STM32F4 boards with the family's
previous driver, which commanded the block with the same register sequences
but for what is said there.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0090 Rev 22, chapter 13 | the block; the section numbers of this page |
| RM0390 Rev 6, chapter 13; RM0386, chapter 14; RM0383 Rev 4, chapter 11 | the same chapter for the STM32F446, the F469 and the F411 |
| ES0206 2.5.1, ES0298 2.6.1, ES0287 2.4.1, ES0321 2.6.1, ES0299 2.4.1 | the block's one erratum, on the STM32F42x/F43x, F446, F411, F469 and F401 |

The data sheets, whose figures are the chip's, are on the family's page.

Driver: `brio/st/adc_v1.hpp`, over the register descriptions
`brio/st/regs/adc_v1.hpp` and `brio/st/regs/adc_common_v1.hpp`; the family's
table and names in `stm32f4/adc.hpp`. Test suite:
`test/st/adc_v1_suite.hpp`.

## What the silicon does

**Power is one bit (13.3.1).** ADON switches the converter on, and it
converts accurately some microseconds later. There is no regulator, no
calibration and no handshake. Clearing ADON is also the only stop the chapter
gives.

**There is no busy bit.** STRT says that a regular group has started, and
falls when software writes it 0 and not before. EOC says that a datum waits,
and falls when the datum is read. Neither says whether a conversion runs.

**Two groups.** The regular group converts up to sixteen ranks, in the order
of ADC_SQR3, SQR2 and SQR1, into one data register, and raises the DMA
request. The injected group converts up to four ranks into four registers of
its own, each less an offset, so an injected result can be negative. It
interrupts a regular conversion, which then starts again (13.3.9). Its
sequence register is filled from the end: a group of one converts JSQ4.

**A conversion is the sampling plus a cycle a bit** (13.5, 13.7): 12 cycles
at 12 bits, 10, 8 and 6 at the lower resolutions. The sampling is 3 to 480
cycles, chosen per channel.

**The overrun blocks (13.8.1, 13.8.2).** A datum that finds the last one
unread raises OVR, and with OVR up further regular triggers are ignored and
the DMA is not asked. It is detected only with the DMA on or with EOC at
every conversion (EOCS). With EOC at the sequence's end and no DMA nothing is
detected and the last datum wins: the mode of a converter that runs for its
watchdog alone.

**The DMA asks for one block, or for ever (13.8.1).** With DDS clear the
converter makes no request after the DMA's last transfer until the DMA bit is
written 0 and then 1. With DDS set it goes on asking, which is what a circular
channel wants. A request once raised stands until the DMA serves it or the DMA
bit is written 0 ([measured](../stm32f4/dma.md) on an STM32F446).

**The watchdog (13.3.7)** compares a conversion with two 12-bit thresholds,
before the alignment, for the regular group, the injected group or both, on
one channel or on all. New thresholds are "effective when the next conversion
is complete" (13.13.7): the first conversion after the write may still be
judged by the old ones.

**Converters together (13.9).** ADC1 is the master. In a dual or a triple mode
its trigger starts the others: at the same time, one after another
(interleaved), or in turn at each injected trigger (alternate). The common
data register carries two results a word for the DMA in one of three transfer
modes, each for the conversion modes it names.

### The errata, and how they are answered

- **"ADC sequencer modification during conversion"**: with a software start,
  a write to a sequence register during a conversion resets it, and the
  converter does not restart. The sequence verbs refuse while either group
  converts. `regular_sequence_unchecked()` writes anyway: it is how the suite
  stages the item, and a program has no use for it.
- **"Internal noise impacting the ADC accuracy"** is the chip's, not the
  block's: the family's page.

## The silicon's offer, and what this driver takes

| Offer | Taken? | Why |
|---|---|---|
| The common divider, 2, 4, 6 or 8 | yes | `init()` picks it from the clock and the ceiling |
| Four resolutions, left alignment | yes | the configuration's |
| Per-channel sampling time | yes | the time is a question of the source's resistance, so a channel each |
| The regular group's sixteen ranks | yes | `regular_sequence()`; `select()` is its one-rank case |
| The injected group, its offsets, automatic injection | yes | by software, by a hardware trigger, or after every regular sequence |
| Single, continuous, both discontinuous modes | yes | the configuration's |
| The hardware triggers, on either edge or both | yes | a trigger whose timer the chip lacks is refused |
| EOC at every conversion or at the sequence's end | yes | every conversion by default: a lost datum is then seen |
| The watchdog | yes | thresholds that move while it converts |
| The interrupts | yes | one body, `isr()` |
| The DMA request, one-shot and circular | yes | `request_block()` a block at a time; `claim_stream()` for a ring |
| The dual and triple modes, the three common transfer modes | yes | `AdcCommon::multi()` and `multi_dma()`; the engine on the common data is the program's to arm |
| The interleaved delay | yes | 5 to 20 cycles |
| The internal sources and the battery's divider | yes | two switches, as the silicon has them |
| Clearing CONT to end a continuous run | no | no flag tells when the last conversion is over; `stop()` uses ADON |

## Types and verbs

### Vocabulary

`AdcRes`, `AdcSampleTime`, `AdcPrescaler`, `AdcEdge`, `AdcFlag`, `AdcMulti`
and `AdcMultiDma` are the block's. `AdcTrigger`, `AdcInjectedTrigger` and
`AdcInput` are the family's. `AdcConfig` configures a converter, every field
with its default:

- `resolution` (12 bits), `left_aligned` (false);
- `scan` (false: a sequence has one rank; longer lists are refused without
  it), `continuous` (false), `eoc_per_conversion` (true);
- `discontinuous` (false) and `discontinuous_count` (1 to 8 ranks a trigger),
  `injected_discontinuous` (false), `auto_injected` (false);
- `dma` (false), `dma_continuous_requests` (false: one block);
- `trigger` with `trigger_edge`, `injected_trigger` with
  `injected_trigger_edge` (`none`: software alone).

`adc_config_valid()` is the manual's rules on the combinations, as
arithmetic, and can be asked at compile time. So can `adc_prescaler_for()`,
`adc_clock_hz()`, `adc_conversion_cycles()`, `adc_sample_steps()`,
`adc_result_steps()`, `adc_multi_valid()` and `adc_multi_dma_valid()`.

### The common block: `AdcCommon`

- `reset()` pulses the one reset line: every converter and this block, whatever
  they are doing. Each converter then wants its `init()` again. No `init()`
  calls it, for it would take the siblings down.
- `internal_sources(on)` wakes VREFINT and the temperature sensor together;
  `vbat(on)` the battery's divider, which loads the battery while it is on.
  Where the battery and the sensor are one channel
  (`sensor_shares_vbat()`), the sensor is not converted until the battery's
  switch is off again.
- `multi(mode)`, `multi_dma(mode, continuous_requests)` and
  `interleave_delay(cycles)` set the converters to work together; each answers
  false, having written nothing, for what the chip or the chapter does not
  allow. `status()`, `status(n)`, `data()`, `data_low()`, `data_high()` and
  `data_address()` read what they share.
- `prescaler()`, `adc_hz(pclk2)`, `release()`.

All but the reads are setup verbs: called from `main()` or from one active
object's handler (an active object is a brio task the kernel serves one event
at a time, so two of its handlers never overlap).

### The converter: `Adc<n>`

- **Setup**: `init(clock, cfg, ceiling)`, `release()`, `power_on(clock)`,
  `power_off()`, `configure(cfg)`, `sample_time(ch, t)`,
  `sample_time_all(t)`, `injected_offset(k, offset)`, `watchdog(low, high,
  regular, injected, single, ch)`, `watchdog_off()`,
  `watchdog_thresholds(low, high)`, `interrupts(flags, on)`.
- **Sequences**: `select(input)`, `select_sync(input)`,
  `select_channel(ch)`, `regular_sequence(order, count)`,
  `injected_sequence(order, count)`.
- **Conversions**: `start()`, `start_injected()`, `ready()`, `result()`,
  `injected_ready()`, `injected_result(k)`, `converting()`,
  `converting_injected()`, `started()`, `overrun()`, `flags()`, `flag(mask)`,
  `clear_flags(mask)`, `selected()`, and `isr()`, the body of the vector: it
  clears the armed flags it finds and returns them, and leaves the datum to
  the handler. The interrupt line is every converter's, so the handler runs
  each converter's `isr()`.
- **Polled**: `read(out)` (one conversion; false on a time-out), `read()`
  (the same, 0 on a time-out), `read_settled(count)` (the last of `count`),
  `read_injected(out)`, `stop()`.
- **The DMA**: `claim_stream<Engine>(ring)`, `restart_stream<Engine>(ring)`,
  `request_block()`, `data_address()`, `engine_placed<Engine>()`.
- **Arithmetic**: `result_steps()`, `conversion_cycles(ch)`,
  `vdda_mv(vrefint_data)`, `temperature_centi_c(ts_data, vdda_mv)`,
  `temperature_centi_c_typical(ts_mv)`.

Who may call what, from which context, and what waits, is the opening comment
of `brio/st/adc_v1.hpp`. Some verbs carry a rule of their own:

- **`converting()` counts.** The block does not say whether a group runs, so
  `start()` notes how many results the group will deliver and `result()`
  counts them down. It is true until the last datum waits, for ever in
  continuous mode, and false from an overrun on, which ends the group, also
  once `isr()` or `clear_flags()` has taken the flag. The regular sequence's
  verbs refuse while it or `converting_injected()` is true. Two cases want a
  word from the program. With the DMA on nobody calls `result()`: once the
  engine has its block, `clear_flags(AdcFlag::started)` says that the group is
  over. And a discontinuous group whose last piece is shorter than the others
  leaves `converting()` true until the next `start()` or a `stop()`.
- **`start()` throws away what nobody read**, and clears an overrun: the first
  result after it is always the new one. A program that wants an old result
  reads it before, and one that counts overruns asks `overrun()` before. With
  the DMA on it touches neither, for the reader is the DMA. With
  `auto_injected` it also clears the injected group's flags, which are the
  round before's.
- **With `auto_injected` a round ends with `injected_ready()`**, not with the
  regular group's last datum: a program waits for it before a new sequence,
  which is refused while the injected group runs.
- **After an overrun of a sequence of several ranks, `stop()` comes before
  `start()`.** The chapter does not say which rank the converter goes on from;
  after `stop()` it is taken to be the first ("Not covered yet").
- **A window of the watchdog is trusted from the second conversion** after
  `watchdog()` or `watchdog_thresholds()`: clear `AdcFlag::watchdog` after the
  first.
- **`stop()` switches the converter off and on again**, and waits twice the
  stabilization time, 8 us and more on an STM32F4. Everything it ran is over,
  both groups and their pending starts; the hardware triggers stay off until
  `configure(config())`. That call is the way to arm them again, and also the
  way to give a new sequence to a converter that a timer paces: `stop()`, the
  sequence, `configure(config())`.
- **`start()` and `start_injected()` come from one context.** Both rewrite
  CR2, and one of them interrupting the other could start a group twice.
  Called one right after the other, the second waits the few cycles until the
  first is taken.
- **`configure()` leaves the watchdog and the interrupts alone**, and ADON:
  they have verbs of their own. `init()` clears them.
- **`init()` arms the hardware triggers last**, once the converter is stable.
  With a timer that already runs a group may start at once, and a sequence is
  then refused. So the order is `init()` without the trigger, the sequence,
  `configure()` with the trigger, as in the stream below.

## How to use it

### A sequence, by hand

An excerpt (ADC1 initialized as in the smallest use). `configure()` turns the
scan on, without which a list of more than one rank is refused:

```cpp
bool three(uint16_t (&values)[3]) {
    using Adc = brio::Adc<1>;
    const uint8_t order[3] = {4, 5, 17};               // PA4, PA5, VREFINT
    if (!Adc::configure({.scan = true}) || !Adc::regular_sequence(order, 3)) {
        return false;
    }
    Adc::start();
    for (uint16_t& v : values) {
        while (!Adc::ready()) { }
        v = Adc::result();                             // EOC cleared by the read
    }
    return !Adc::overrun();
}
```

The loop must keep up: at 480 cycles and 22.5 MHz a datum comes every 22 us,
at 3 cycles every 0.7. One that finds the last unread is lost, the group stops
there, and the loop would wait for ever for the rest. A program that may be
late uses the DMA.

### The die's temperature, the battery

An excerpt, ADC1 and the internal sources as in the smallest use, `vdda` its
measurement of the supply. The sensor wants 10 us of sampling, the battery 5
(DS10693 tables 80 and 82):

```cpp
using Adc = brio::Adc<1>;
Adc::select(brio::AdcInput::temperature);
const int32_t centi_c = Adc::temperature_centi_c(Adc::read(), vdda);   // hundredths of a degree

brio::AdcCommon::vbat(true);                           // on for the measurement alone
Adc::select(brio::AdcInput::vbat);
const uint32_t vbat_mv = brio::AdcCommon::vbat_divider() *
                         uint32_t{brio::adc_mv(Adc::read(), Adc::result_steps(), vdda)};
brio::AdcCommon::vbat(false);
```

`temperature_centi_c()` answers 0 where a factory word is missing, which is a
temperature too: `AdcFactory::plausible()` tells the two apart.

### An injected group over a running one

An excerpt: ADC1 converts one channel for ever, and an injected conversion of
another breaks in when the program asks. With `eoc_per_conversion` off an
unread regular datum is replaced, not an overrun:

```cpp
using Adc = brio::Adc<1>;
const uint8_t urgent[1] = {5};
if (!Adc::configure({.continuous = true, .eoc_per_conversion = false}) ||
    !Adc::select_channel(4) || !Adc::injected_sequence(urgent, 1)) {
    return false;
}
Adc::start();
// ... and at any moment, from the context that called start():
int16_t v = 0;
const bool ok = Adc::read_injected(v);                 // the regular group resumes by itself
```

The injected sequence is written while neither group converts, so before
`start()`.

### A stream into a ring, paced by a timer

The regular data into a circular DMA ring, one conversion a rising edge of
TIM2's TRGO. A ring here is a buffer the DMA fills for ever, lap after lap,
and `HardwareRing` the consumer's view of it. An excerpt; TIM2 is configured
to run and `Dma<2>::init()` has been called
([../stm32f4/dma.md](../stm32f4/dma.md)):

```cpp
using Ring = brio::DmaRxEngine<2, 0, 0, uint16_t>;     // ADC1's request: DMA2 stream 0, channel 0
alignas(4) uint16_t samples[512];                      // a power of two for HardwareRing
using View = brio::HardwareRing<samples, Ring>;

bool start_stream() {
    using Adc = brio::Adc<1>;
    return Adc::init(clock, {}) && Adc::select_channel(4) &&
           Adc::configure({.trigger = brio::AdcTrigger::tim2_trgo, .trigger_edge = brio::AdcEdge::rising}) &&
           Adc::claim_stream<Ring>(samples);
}

// The stream's vector: the engine enabled its line, so it must be bound.
extern "C" void DMA2_Stream0_IRQHandler() { (void)Ring::service_ring(); }
// the consumer: View::read_span(), then View::consume(n)
```

`claim_stream()` claims the engine for this converter in the whole image
(`util/dma_owner.hpp`), binds the ring and turns the requests on, past every
lap; an engine whose channel does not carry the converter's request does not
compile. It arms the configuration's trigger last, so the first sample stands
at the ring's first element. With no hardware trigger, `start()` follows.

**An overrun ends the requests**: the DMA did not take a datum before the
next. The program sees it by polling `overrun()` or by the interrupt
(`interrupts(AdcFlag::overrun, true)`). It then calls
`restart_stream<Ring>(samples)`, which stops the converter, starts the ring
at its first element and arms the trigger again, or starts the group where
there is none, and clears its view with `View::clear()`.

### A block at a time

An excerpt: one start converts four channels into four half-words. `Block` is
an engine on the converter's request, `order` the four channels:

```cpp
using Block = brio::DmaRxEngine<2, 4, 0, uint16_t>;    // the request's other stream
static_assert(brio::Adc<1>::engine_placed<Block>());
uint16_t block[4];

// once
Adc::configure({.scan = true, .dma = true});
Adc::regular_sequence(order, 4);
Block::arm(Adc::data_address());
// for each block, the last one over
Block::start(std::span<uint16_t>(block));
Adc::request_block();
Adc::start();
// ... the engine's completion: the block is whole
```

`request_block()` is what makes the converter ask again. Without it the
second block gets nothing.

**After a block that did not complete**, because the program stopped its
engine or the converter overran, `Adc::stop()` comes first, then
`Block::stop()` if the engine still runs, and then the three lines of every
block. The request of the datum nobody took still stands, and an engine
started before `stop()` would put that datum at the head of the new block,
with every other one a place late and no flag to tell.

### Two converters together

An excerpt, on a chip with three: one start on ADC1 converts a pad on each at
the same moment. The slave is configured like the master and has no trigger
of its own:

```cpp
bool together(uint16_t& a, uint16_t& b) {
    using M = brio::Adc<1>;
    using S = brio::Adc<2>;
    if (!M::init(clock, {}) || !S::init(clock, {}) || !M::select_channel(4) || !S::select_channel(5) ||
        !brio::AdcCommon::multi(brio::AdcMulti::dual_regular)) {
        return false;
    }
    M::start();                                        // the slave starts with it
    while (!M::ready() || !S::ready()) { }
    a = M::result();
    b = S::result();
    return true;
}
```

A channel, a sequence or a configuration changes in `independent` mode alone,
with the converters idle: "a change of channel configuration generates an
abort" (13.13.16). Two converters must not sample one pad at the same time
(13.9). The master's `start()` empties the master's data register and not the
slave's: read both before the next.

## The cost

Instructions of the driver's own bodies in a release build (`-Os`) for the
STM32F446, a Cortex-M4, each compiled alone, on the path an ordinary call
takes:

| Verb | Instructions | Bus accesses |
|---|---|---|
| `start()` | 21 | CR2 read, DR read, SR and CR2 written |
| `start_injected()` | 12 | CR2 read, SR and CR2 written |
| `ready()` | 5 | SR read |
| `result()` | 13 | DR read, SR written |
| `isr()` with a flag up, no overrun | 24 | SR and CR1 read, SR written |

`start()` and `result()` cost more than the one store and the one load the
silicon asks for. The rest buys two facts the silicon does not give: whether a
group runs, a count in RAM, and that the first datum after a start is new. A
program that needs neither at its rate uses the DMA, and then the CPU does
nothing per sample: the ring's stream interrupts at the half and at the end
of a lap.

**A polled conversion is the conversion.** Measured on an STM32F446 at 180
MHz with the converter at 22.5, 477 cycles more of sampling cost 3806 to 3828
core cycles where 3816 are the arithmetic's. The fastest conversion at 12
bits is 15 ADC cycles, 120 core cycles there, and the polling loop round it as
much again.

## The suite

One suite judges the driver: `test/st/adc_v1_suite.hpp`. It is written against
the block's description, the manual's and the registers', and it asks nothing
of the core that runs it: every letter but the one on times runs the converter
at its slowest, PCLK2 / 8, with 480 cycles of sampling, so a slow reader is in
time; a time is the difference of two runs that differ in the conversions
alone. **No board has run it: it has run on the block's model only.**

It converts the internal reference and the temperature sensor, which every
chip has, and two pads where the board has a source of known voltages on
them. A letter is one group of verdicts, and on a board one command key of
the console:

| Letter | What it judges |
|---|---|
| `a` | the reset values, every writable field at one and at zero, on every converter; the bits `configure()`, the watchdog and the sequences write, and the combinations the chapter forbids refused |
| `b` | `init()`, `power_on()`, `power_off()` and `release()`; the divider for each ceiling; what each refuses; a converter at work initialized again |
| `c` | the eight sampling times, the four resolutions and every divider the supply allows, timed |
| `d` | the supply, the temperature and the battery against their limits; the two switches; the two pads against the source; what a slave refuses |
| `e` | alignment at each resolution, the injected offsets and their sign |
| `f` | sixteen ranks in order; continuous; discontinuous; EOC at the sequence's end; a list refused without the scan |
| `g` | results left unread: the overrun, the mode without one, and the first result after a start, which is the new one |
| `h` | a sequence written under a conversion: refused; written anyway, the conversion that never ends, and the way out |
| `i` | the injected group: by itself, over a running regular one, after it round upon round, a rank at a time; a new regular sequence refused under it |
| `j` | the watchdog: below, inside and above, from the second conversion after new thresholds, the first one's answer printed; the group and the channel it guards; its thresholds under a left-aligned datum |
| `k` | a hardware pace: an edge, the other, both; a sequence an edge; `stop()` under a running timer and the trigger armed again; the injected group's own trigger |
| `l` | each interrupt alone, one entry, and what `isr()` hands back; an overrun's group over once its flag is taken |
| `m` | two converters: simultaneous, interleaved with its delay timed, injected, alternate, the common data; on a chip with one converter, the refusals |
| `n` | three converters: simultaneous, regular and injected |
| `o` | a stream into a ring, lap after lap; the ring starved, and `restart_stream()` with the timer stopped and with it running |
| `p` | one block of the DMA after another, with `request_block()` and without; a block given up and the next one whole; nothing past a block |
| `q` | the common data by the DMA, in the three transfer modes |

A letter whose needs the board does not meet says so and skips: the pads of
`d`, `m`, `n` and `q` want the source of voltages, `k` a timer, `o`, `p` and
`q` DMA engines.

**On a PC** the model of the block (`brio/host/sim_adc_v1.hpp`) samples,
converts and raises its flags in cycles of its own clock, with the pads'
voltages, the timer's edges, the DMA and the interrupts beside it. It is
written from the manual. The suite runs on two machines, three converters on a
bus at half the core's clock and one converter at the core's own, and on both
again with nothing but the internal sources, at six core speeds from a
register access a cycle to one every two hundred; and its letters run
forwards, backwards and in pairs with no power-on between them. Where the
chapter can be read two ways the model has a switch and the suite passes both:
whether a group's rank outlives ADON, and whether the first conversion after
new thresholds is judged by the old ones. The model lists each rule of the
manual the driver breaks on the way, and one is a failure. Beside the letters
the program stages what no board can: a stop, an injected start and a stream's
restart at every instant of a conversion, data taken by the interrupt while
the main program starts them, a software start of a converter that a timer
triggers, three hundred results of a continuous group, an overrun whose flag
is cleared before anything restarts, `init()` under a running timer at many
phases, a block given up at every instant, a wait the kernel refuses, a bus
too slow for the converter, an engine that refuses its ring, a DMA late for
the last datum, and the arithmetic of the factory's words. What this proves is
the driver against the description, not the silicon.

Of 163 changes to the driver, each in a place a person gets wrong, the suite
and those cases tell 160, ten of them by not compiling. The last three make no
difference: the common status of a converter past the third, for the bits of
ADC_CSR above the third converter's read 0; the other group's start bit
written back as it was read once the driver has waited for it to fall, for it
is 0 by then; and the count under a hardware trigger that `isr()` puts back
after an overrun, for the read of the datum that caused it does the same.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_adc_v1)
build-cmake/host/test_st_adc_v1
```

**On a board** the suite is the application `test_st_adc_v1` of the `stm32f4`
project, and its source names the pads and what drives them: the DAC's two
outputs, which are pads of the converters, on the boards whose chip has a DAC.
On the STM32F446 one jumper, `first output` in the board's table of wires
(`test/st/nets_stm32f4.hpp`), gives the third converter the first one's
voltage.
`brio flash` writes it, and `brio run <board> z` runs every letter and counts
the verdicts.

**What it leaves out**: the costs; the accuracy of a converter, which is the
silicon's; which trigger code is which timer's, which is the family's table; a
transfer error of the DMA.

## Bench findings

Measured on STM32F4 boards at 180 MHz with the converters at 22.5 MHz (an
STM32F411 at 100 and 25) with the family's previous driver. No figure here
comes from the suite above. What belongs to a chip and not to the block, the
supply, the sensor, the battery and the noise, is on
[the family's page](../stm32f4/adc.md).

- **The conversion's time is the chapter's** to a cycle of ADCCLK and a turn
  of the poll: 477 cycles more of sampling cost 3812 to 3813, 3827 to 3828,
  3813 to 3814 and 3806 core cycles at 12, 10, 8 and 6 bits, against 3816; six
  bits less cost 44 against 48.
- **The erratum, both halves.** A sequence written 22 us conversions deep:
  EOC did not come in 2 ms, and one more software start converted the new
  sequence. Under a hardware trigger the conversion the write fell in was
  lost the same way, and the next edge converted the new sequence.
- **The common data register stays 0 until a transfer mode is chosen**,
  however many pairs convert. With `mode2` chosen it holds the pair, with no
  DMA armed. 13.13.17 does not say so, and the model does as the silicon did.
- **A slave's EOC did not stand after a dual regular round** read through the
  common data: its status register showed STRT alone.
- **A block after a block.** With DDS clear and nothing rewritten a second
  block got no datum, as 13.8.1 says. **Writing the DMA bit 0 and then 1 did not
  bring the requests back in that driver's hands**, nor did a second
  `init()`. `request_block()` clears ADON between the two as well, and drops
  the datum and the flags; that this is enough is the model's word and not
  yet a chip's: letter `p` is what to run first.
- **The injected group over a continuous regular one** left it reading the
  same pad after as before, and its own result in its own register. An offset
  of 500 took 500 off a raw 3137; one of 4000 made it -863.
- **The watchdog compares before the alignment**, as 13.3.7 says: with a
  left-aligned datum the 12-bit window held and fired as with a right-aligned
  one.
- **The overrun**: continuous conversions left unread for 200 us raised OVR
  with EOC at every conversion and did not with EOC at the sequence's end.
- **Two converters on one pad at once**, which 13.9 warns against, read within
  1 count of each other on a stiff source, a buffered DAC output.
- **A trigger from a pad's EXTI line needs no mask**: the edge converted with
  the line's interrupt enabled, with its event enabled and with neither. The
  EXTI's software trigger did not reach the converter.
- **The edge of a timer's trigger is chosen**: a 10 kHz square wave on TIM2's
  TRGO gave 100 conversions in 10 ms on its rising edge, 100 on its falling
  one and 199 on both.

## Not covered yet

Driver gaps, each with its reason:

- **The converters under a clock that changes rate** (`DynamicClock`): the
  divider is chosen once, for one bus clock, so `init()` refuses the type at
  compile time. Born with the first program that needs it.
- **A stream of the common data**: `AdcCommon` gives the address and the
  transfer modes, and the program arms its engine; `claim_stream()` is one
  converter's. Born with its first user.
- **Which rank a sequence goes on from after an overrun**: the chapter is
  silent and nothing measured it, hence the `stop()` asked for above.

Proven on the model, not on silicon:

- **After `stop()` a sequence begins at its first rank.** 13.3.1 says that
  clearing ADON stops the conversions and not where the sequence goes on. So
  `stop()`, `init()` and the stream's verbs also modify the sequence registers
  while ADON is clear, which 13.3.3 says resets a conversion. One of the two
  must bring the rank back; on a board letters `f` and `g` tell.
- **Everything, in the driver's present form.** What the measurements above
  cover of it: single conversions, the injected group by software, automatic
  injection, the watchdog, one block of the DMA, the dual regular
  simultaneous mode by polling, the hardware triggers. **What no measurement
  covers**: `stop()` through ADON, a second block, a stream into a ring and
  its restart, the discontinuous modes as sequences, the 6-bit left-aligned
  datum, the interleaved, injected and alternate modes, the triple modes, the
  common data by the DMA. The suite judges each of them on a board.
