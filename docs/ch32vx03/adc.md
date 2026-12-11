# ADC (CH32V203, CH32V303)

This document is for a programmer who wants an analog level read on a
CH32V203 or a CH32V303: a pad's voltage polled once, the supply or the
die's temperature from the two internal sources, a sequence of channels
streamed into memory by the DMA, conversions paced by a timer or by a
pad's edge, or the two converters run in lockstep. `Adc<n>` is one
converter, `Adc<1>` or `Adc<2>` (the second on every part but the
CH32V203RB), a monostate (a class with only static members, never
instantiated: one converter, one set of state) whose verbs are the
chapter's registers - the power-up and the calibration, the sampling
times, the regular and the injected group, the triggers, the analog
watchdog, the dual modes, the flags and the interrupt body - and which
offers the surface
[util/analog_sampler.hpp](../../brio/util/analog_sampler.hpp) drives.
`AnalogIn<Pin>` names a pad as a converter input, refused at compile
time for a pad that carries none, and `AdcInput` names the two internal
sources, the temperature sensor and VREFINT.

The smallest use, the first block of "How to use it" below:

```cpp
using Vin = brio::AnalogIn<brio::Pin<'A', 1>>;        // channel 1
using SysClock = brio::Clock<brio::ClockSource::pll, 96'000'000>;   // ADCCLK 12 MHz
constexpr SysClock clock;

Vin::claim();
(void)brio::Adc<1>::init(clock, {.internal_sources = true});
brio::Adc<1>::sample_time_all(brio::adc_sample_longest);
brio::Adc<1>::select(Vin{});
const uint16_t counts = brio::Adc<1>::read();
```

Line by line: `Vin` names PA1 as a converter input - a type, not an
object - whose channel, 1, the driver derives from the pad; `SysClock`
is the clock task's type, the PLL on the HSI at 96 MHz
([clock.md](clock.md)), and `clock` its tag object, an empty object
whose one use is to carry that type into `init()`. `Vin::claim()` puts
the pad in analog mode, the input driver off and the pull with it (RM
10.2.7), and opens the port's clock itself. `init()` brings the
converter up in the order "The power-up and the calibration" gives
below, the internal sources last (`.internal_sources = true` sets
TSVREFE, which is ADC1's alone), and answers false for a configuration
the chapter forbids, a request this converter cannot serve or a
calibration that never completed - an answer this line discards.
`sample_time_all()` gives every channel the longest sampling time,
239.5 ADCCLK cycles, which makes a conversion 252 cycles: 21 us at the
12 MHz the comment states, 96 MHz of PCLK2 over the divider of 8 the
clock task picks (derived from the clock task's arithmetic). `select()`
makes the regular group a sequence of one conversion on the pad's
channel, and `read()` clears EOC, starts the conversion (SWSTART) and
polls EOC, returning the twelve-bit result. The lines run in `main()`,
after the clock task's `SysClock::init()` and before the kernel's
`run()`; `select()` and `read()` may also run later from an active
object's handler (an active object is a component of a brio program
with its own event queue, served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)), where the poll
holds that handler for the length of the conversion.

What decides correctness even there:

- **The clock task first, and a tree that keeps the converter in
  specification.** ADCCLK is PCLK2 divided by ADCPRE, and ADCPRE is the
  clock task's to program (`SysClock::init()`), not this driver's: the
  converter runs at the `Clock::adc_hz` the type states only once the
  clock task has run. The driver computes nothing from the rate, so an
  `init()` before the clock task calibrates and converts at the ADCCLK
  the reset tree gives, and a time a program derives from
  `Clock::adc_hz` meanwhile (`adc_conversion_ns()`, a sequence sized
  against a trigger rate) is wrong by the ratio of the two clocks
  (derived from the arithmetic, not measured). What the compiler
  refuses is the tree: `init()` static_asserts `Clock::adc_in_spec`, so
  a clock type above 112 MHz of HCLK - the family's ceiling of 144 MHz
  among them - fails to compile on the line that hands the clock over,
  and a `DynamicClock` fails too (`Clock::is_static`), because every
  time this driver states is in ADCCLK cycles.
- **The source against the sampling time.** A pad its own port drives
  reads true at every sampling time; a source of tens of kilohms - the
  pads' own pull, 30 to 50 kOhm (datasheet table 4-19) - settles only at
  the longest ("The sampling time, and the source it can settle"
  below), which is why the smallest use takes the longest. The bench
  parts differ there (measured): on the CH32V203C8T6 a channel the
  multiplexer stays on tracks between conversions and reads within a few
  per cent of the pull's rail at every sampling time, on the
  CH32V303VCT6 every conversion pays its sampling time, and the
  CH32V303CBT6 lies between the two. A pad whose level is its own pull
  is converted as a pulled input and not claimed, since analog mode
  takes the pull away.
- **`read()`'s bound.** The poll gives up after 0x100000 reads of
  STATR, and this form then returns 0, which reads as a conversion of
  zero counts; `read(out)` answers false instead, and `read_settled()`
  discards each answer, so a time-out after an earlier conversion of
  its run returns that conversion's value (0 when none landed).
- **The internal sources leave the input buffer on for good.** TSVREFE
  forces BUFEN on and it cannot be cleared again (CTLR1.BUFEN's note),
  which is why `init()` calibrates first; a later `gain()` that asks for
  no buffer does not take it off, and `input_buffer()` reads back what
  the silicon kept.

Beyond the smallest use: `init()` pulses the converter's reset first and
`release()` powers it down and closes its gate with no pulse, so a DMA
request a stream left standing is the next `init()`'s to withdraw
([dma.md](dma.md)). The two converters share one vector, entry 34
of the table (`Adc<n>::irq()`), and every `release()` of either
converter disables that line in the PFIC, and so does every `init()`
past its first checks (an `init()` refused for its configuration, a DMA
or internal sources the converter cannot serve returns before it), so a
program that serves the vector enables the line after the last
`init()`, as the timer-paced block below does with
`Pfic::enable(brio::Adc<1>::irq())`,
and binds it with `BRIO_CH32_VECTOR(adc1_2_handler) { ... }` or one of
that macro's two forms ([pfic.hpp](../../brio/ch32vx03/pfic.hpp)), the
one spelling of a binding on this target. A line enabled with no binding
runs the crt's weak `default_handler` (the crt is the startup code that
runs before `main()`), a spin loop, with no fault and no message. On the
CH32V303, whose images are built with the F extension, the macro under
the project's `CH32VX03_HPE` option (a CMake option of the `ch32vx03/`
project, chosen at configure, on by default: the core's hardware
prologue on) makes a naked trampoline whose body must do no
floating-point work, and none of the bodies on this page does any
([platform.md](platform.md)). A stream's DMA engine (an engine is a DMA
channel held for one shape of transfer, armed once and then started
block by block, [dma.md](dma.md)) enables its own channel's vector when
it is armed, so `dma1_channel1_handler` is bound before the first block
completes; the two blocks are the caller's and outlive the stream, and
the relay lends each filled one to its subscribers for one dispatch
([design/block-stream.md](../design/block-stream.md)). No stream
sleeps: in a sleep of any depth on this family no bus master but the
core gets a cycle, so the platform's `idle()` returns at once while a
DMA channel is enabled (the bus-master count, [sleep.md](sleep.md)).
And the CH32V303's three lot-keyed additions - the short sampling
times, ADC2's DMA request and the 75 % ADC clock - are verbs that ask
the die and answer false where its lot has not got them, as the
CH32V303VCT6 of the bench answers for all three.

The rest of this page, in order: the documents of record; what the
silicon does (how many converters and channels, the clock, the
power-up and the calibration, the two groups, the sampling time, the
analog watchdog, the triggers, the dual modes, what WCH added, one
vector for two converters, the stream); the types and verbs (the
vocabulary, the resource, the inputs, the reference and the arithmetic
over it, the sampler's surface); how to use it, one block per use; the
bench findings, on both parts; and what is not covered.

Two 12-bit successive-approximation converters over sixteen pads and two
internal sources, a regular group of up to sixteen conversions and an
injected group of four that preempts it, scan, continuous and
discontinuous modes, an analog watchdog, external triggers from the
timers and from an EXTI line, a DMA request, a calibration the chapter
asks for at every power-up, and the dual modes in which one converter
leads and the other follows - the STM32F1's ADC under WCH's register
names, with an input buffer and a programmable gain of WCH's own in
front of it, and on the CH32V303 a trigger code that can be handed to
TIM8 - and, on the dies of some lots, four sampling times shorter than
the F1 ever had and a DMA request for the second converter too.

## Documents of record

The CH32F/V20x_V30x_V31x reference manual V2.3
(12.2.2 for the power-up, the calibration, the sampling times and the
alignments, 12.2.3 with tables 12-1 and 12-2 for the triggers, 12.2.4
with table 12-3 for the conversion modes, 12.2.5 with table 12-4 for the
watchdog, 12.2.6 for the temperature sensor, 12.2.7 for the dual modes,
12.3 for the registers with 12.3.15 for the short sampling times, 3.4.2
for ADCPRE and the clock's two duty bits, 10.2.11.8 for the trigger
remaps, 11.2.3's tables 11-5 and 11-2 for ADC1's DMA request and 11-3
for ADC2's, and 31 for the electronic signature that carries no
calibration word), the CH32V203 datasheet V2.8 (table 2-1 for how many
converters and how many channels a part has, 3.2 for the pad map, table
4-19 for the weak pull, table 4-26 for VREFINT, table 4-27 for the
converter's own ratings, table 4-28 for the source impedance each
sampling time settles, table 4-30 for the temperature sensor) and the
CH32V303 datasheet V3.5 (table 2-1-1, the pin tables of 3.1, table 4-5
for VREFINT, tables 4-41 to 4-44 for the converter, the sampling times,
its errors and the sensor). Three device classes read the chapter: the
CH32V20x_D6 for every CH32V203 up to the CH32V203C8, the CH32V20x_D8 for
the CH32V203RB, and the CH32V30x_D8 for the four CH32V303 parts. Driver:
[brio/ch32vx03/adc.hpp](../../brio/ch32vx03/adc.hpp), with the two block
engines of [brio/ch32vx03/dma.hpp](../../brio/ch32vx03/dma.hpp) behind
its stream. Reference suite: `test_vx03_adc` (a suite's letter is one
command key of its console and the group of verdicts it runs; `z` is
the key that runs every letter its image registers, fourteen on the
CH32V203C8T6 and nineteen on the CH32V303VCT6).

## What the silicon does

### How many converters, and how many channels

The CH32V203's table 2-1 counts them together - "9@2", "10@2", "16@1" -
and the two numbers are not independent: every part up to the
CH32V203C8 has two converters with nine or ten of the sixteen channels
bonded, and the 128 KB part has one with all sixteen. So `Adc<2>` does
not exist there, and neither does a dual mode. Every CH32V303 has two
(table 2-1-1), with ten channels bonded on the LQFP48 of the CH32V303CB
and all sixteen on the other three.

The channel map is the family's and the same on every part: ADC_IN0 to
ADC_IN7 are PA0 to PA7, 8 and 9 are PB0 and PB1, 10 to 15 are PC0 to
PC5. What a package decides is which of those pads it brings out, and
that is `Pin`'s own refusal - a pad this part does not bond does not
compile - so the driver states the map once and never repeats the part
table (`brio/ch32vx03/parts/`, the per-part facts `device::` exposes).
Channels 16 and 17 are internal and reach no pad at all.

### The clock: the one place a legal tree leaves a peripheral out of specification

ADCCLK is PCLK2 divided by 2, 4, 6 or 8 (RCC_CFGR0's ADCPRE) and nothing
else, the converter is rated at 14 MHz, and this family's PCLK2 is HCLK
undivided. Above 112 MHz of HCLK there is therefore no code that keeps
the converter in range: at the 144 MHz the part is rated for, the
slowest divider still gives 18 MHz.

The clock task programs ADCPRE and publishes both `Clock::adc_hz` and
`Clock::adc_in_spec` ([clock.md](clock.md)); the converter's `init()`
static_asserts the second. A program that wants the ADC therefore picks
a tree that keeps it - the PLL on the HSI at 96 MHz gives 12 MHz, which
is what the suite runs at - and one that does not is refused on the line
that handed over the clock, not at run time and not in silence.

A conversion is the sampling time plus 12.5 ADCCLK cycles. 12.2.2's
arithmetic says 11; the datasheets' tables 4-27 (CH32V203) and 4-41
(CH32V303) give the two ends as 14 and 252 ADCCLK, which is 12.5 behind
every sampling time - and the silicon sides with the datasheets:
sixty-four back-to-back conversions at each of the four long codes took
12.5 cycles beyond their sampling time on both parts (the findings
below). The driver's arithmetic is the datasheets'.

### The power-up and the calibration

ADON written once wakes the converter (tSTAB, a microsecond by the
datasheet); ADON written again with nothing else changing is a START.
Every verb of the driver therefore writes CTLR2 as a read-modify-write,
and a software start is SWSTART under EXTSEL = 111 with EXTTRIG set,
which `init()` arms - so `start()` is one spelling whatever the group.

12.2.2 asks for a calibration at every power-up: RSTCAL until the
hardware clears it, then CAL until the hardware clears it, the converter
powered for at least two ADCCLK cycles first, and the code left behind
in the regular data register. The CH32V203's datasheet rates it at 100
ADCCLK and the CH32V303's at 40 (tables 4-27 and 4-41).

The order is not obvious, and CTLR1.BUFEN's own note is where it hides:
setting TSVREFE (or the TKEY enable) turns the input buffer on and it
cannot be turned off again, so the calibration must happen before them,
with the buffer off. `init()` runs exactly that order - gate, reset, the
control words with the buffer and the gain still clear, the power-up,
tSTAB, the calibration, and only then the buffer, the gain and the
internal sources.

### The two groups

The regular group is up to sixteen conversions named in RSQR1 to RSQR3
with their count in L; its result lands in one register, RDATAR, which
is why a sequence of more than one channel wants the DMA or a reader
fast enough to take each datum before the next. The injected group is up
to four, named in ISQR, and it preempts the regular one: a trigger for
it resets the regular conversion in flight, runs the injected sequence
and gives the regular one back.

Two asymmetries follow from that. The injected group's four slots fill
from the end - a length of two uses JSQ3 and JSQ4 - while its results
and its offsets count from the start, in conversion order. And its
result is signed: IDATARx holds the raw datum less the per-conversion
offset of IOFRx, with a sign bit above it, so `injected_result()`
returns an `int16_t` where the regular one returns unsigned counts.

The injected group takes no DMA on either converter (12.2.2's note).

### The sampling time, and the source it can settle

Eight codes from 1.5 to 239.5 ADCCLK cycles, one per channel, in two
registers (SAMPTR2 holds channels 0 to 9, SAMPTR1 the rest). What a
sampling time buys is stated in the datasheets' tables 4-28 and 4-42 as
a source impedance: 0.4 kOhm at 1.5 cycles, 5.9 at 7.5, 11.4 at 13.5,
25.2 at 28.5, 37.2 at 41.5, 50 at 55.5, and "invalid" above that - the
number the formula gives is past the 50 kOhm the converter is rated for
at all.
`adc_max_source_ohms()` is that table, and it is the one piece of the
analog chapter a digital program can act on: the pads' own weak pull is
30 to 50 kOhm (table 4-19), so a pad held by its own pull is a source
only the longest times settle.

Measured, and different on the three bench parts. On the CH32V203C8T6
the sample-and-hold tracks the selected channel between conversions:
with the multiplexer parked on a pulled pad for the microseconds a
polled read costs, every sampling time - the shortest included - reads
within a few per cent of the pull's own rail, and the sampling time only bites when the multiplexer
moves at the start of the conversion, which is what a scanned sequence
does. The CH32V303VCT6 does not: the same polled read at 1.5 cycles
reads a quarter of the scale, and parking the multiplexer on the pad for
200 us before the start changes nothing. There the sampling time is what
every conversion pays. The CH32V303CBT6 tracks part of the way: parked,
its 1.5-cycle read climbs from three quarters of the scale to within a
few per cent of the rail and no further (the findings below).

The CH32V303 has four more - on some dies. ADCx_AUX at offset 0x54
holds one bit a channel, ADC_SMP_SELx for channels 0 to 17 (12.3.15),
and with a channel's bit set its SMP codes 100 to 111 mean 2.5, 3.5, 4.5
and 5.5 cycles instead of 41.5 to 239.5 (12.3.4, 12.3.5). The register's
note gives it to the CH32V30x_D8 and the classes beside it and to no
CH32V20x - and only on lots whose sixth digit from the end is not zero,
which a program cannot read. So the die is asked: `sample_time(ch,
AdcShortSampleTime)` sets the channel's bit and reads it back before it
writes the code, and a die that kept nothing answers false with the
channel's time as it was - because the code alone, on such a die, means
41.5 to 239.5 cycles in silence. The CH32V303VCT6 of the bench is such a
die: ADCx_AUX kept no bit written into it, on either converter. The long
codes clear the bit again, and `conversion_half_cycles(ch)` reads both.

### The analog watchdog

One window, two thresholds twelve bits wide, and four bits of scope:
AWDEN and JAWDEN say which groups are guarded, AWDSGL narrows that to
the single channel in AWDCH. A conversion outside the band - above the
high threshold or below the low one - raises AWD and, with AWDIE, the
interrupt. The thresholds may be changed during a conversion and take
effect at the next one (12.3.7). In scan mode the interrupt aborts the
scan (12.3.2's note on AWDIE).

### The triggers

Each group has its own list of eight sources, and they are different
lists: the regular group takes TIM1's first three captures, TIM2's
second, TIM3's TRGO, TIM4's fourth capture, an EXTI line and SWSTART;
the injected one takes TIM1's TRGO and fourth capture, TIM2's TRGO and
first capture, TIM3's fourth, TIM4's TRGO, an EXTI line and JSWSTART.
Only the rising edge of a trigger starts a conversion (12.2.3's note).

Code 110 is an EXTI line - line 11 for the regular group, line 15 for
the injected one - unless AFIO hands it to TIM8. The manual writes it
"EXTI line11/TIM8_TRGO", and four bits of AFIO_PCFR1 (ADC1_ETRGINJ_RM,
ADC1_ETRGREG_RM, ADC2_ETRGINJ_RM, ADC2_ETRGREG_RM at 17 to 20) select
the timer instead: TIM8's TRGO for a regular group, its fourth capture
for an injected one. Their note names the CH32V30x among the classes and
no CH32V20x, and 10.2.11.8 adds that the remap exists only where the
part has a TIM8 - the CH32V303RC and VC. So `AdcTrigger::tim8_trgo` and
`AdcInjectedTrigger::tim8_cc4` are code 110 with a flag above it:
`trigger()` writes the converter's own AFIO field with it, `exti11`
clears the field again, and on every other part the remapped codes are
refused - by a static_assert where the trigger is a constant, by false
where it is not. Measured on the CH32V303VCT6: with the field set EXTI
line 11 started nothing and TIM8's TRGO paced the group; cleared, every
edge of the line was a conversion again.

What makes an EXTI line reach the converter is its event enable -
measured, and stated nowhere in either chapter. Whether its interrupt
enable reaches it too is not the same on every die measured (the bench
findings), so a program that triggers the converter from a line arms
the line's event.

### The dual modes

With two converters, ADC1 leads and ADC2 follows: CTLR1's DUALMOD on the
master names one of ten arrangements (regular simultaneous, injected
simultaneous, fast and slow interleaved, alternate trigger, and four
combinations), and the field is reserved in ADC2. The follower's datum
arrives in the upper half of the master's data register. 12.2.7's note
asks for the external trigger to be set on the master and a software
trigger on the slave, so that no spurious edge starts the follower
alone, and for the two groups to take the same time.

The interleaved modes are the regular group's on one channel: one
trigger starts ADC2 at once and ADC1 7 ADCCLK later (fast) or 14 later
(slow), and in the slow one a new ADC2 start follows every 28 ADCCLK
with no CONT bit (the notes under figures 12-8 and 12-9, measured
below). Alternate trigger is the injected groups': the first trigger
converts ADC1's, the second ADC2's, and so on. And its turn outlives the
mode - measured, and in no note: after an odd count of alternate
triggers the next trigger is still ADC2's through DUALMOD = 0 and into
any other mode, so the master's next JSWSTART converts ADC2's injected
group alone and stands, set, in ADC1's CTLR2, wedging ADC1's injected
start until ADC1's own `init()` (power down, up, calibration); ADC2's
`init()` does not clear it, and an even count leaves nothing behind. A
program that leaves alternate trigger either ends on an even count or
re-initializes ADC1.

`Adc<1>::dual()` is the verb; on the second converter, and on a part
with one converter, it does not compile - the master's field is not a
spelling both instances share. There is no util shape for this: two
converters in lockstep are a capability no other stratum in this tree
has, and one family does not make a contract.

### What WCH added, and what belongs to another class

CTLR1 carries an input buffer (BUFEN) for sources above the impedance
the sampling switch tolerates, and in front of it a programmable gain
(PGA) of 1, 4, 16 or 64; the buffer must be on for the gain to mean
anything, which the configuration refuses without. The same register's
TKEY bits (TKENABLE, TKITUNE) belong to RM ch. 13 and nothing here
writes them.

The short sampling times of ADCx_AUX, the TIM8 remaps and ADC2's DMA
request are the CH32V303's (the sections above and below). One more bit
is the same class's and the same lots': ADC_DUTY_SEL in RCC_CFGR0
(3.4.2), which gives ADCCLK a 75 % duty instead of 50, beside the older
ADCDUTY that holds the clock low for longer. Both are the clock tree's
and not a converter's - ADCCLK is one clock for both units - so the
verbs are `Rcc::adc_duty_75()` and `Rcc::adc_duty_extended()`
([clock.md](clock.md)); how the two combine, the chapter does not say.
`adc_duty_75(on)` reads its bit back and answers what the die kept: the
CH32V303VCT6 keeps nothing there. ADCDUTY takes its write on that die,
and changes neither a reading nor a conversion's length.

### One vector, two converters

Both converters report on entry 34 of the vector table. A program that
uses both calls the ISR body of each and unions the answers, and the
body returns zero for the converter that had nothing - which is what
makes that safe. The flags are write-zero-to-clear (STATR's RW0, the
timers' discipline), and EOC is also cleared by reading the data
register, which a handler that takes the result does anyway.

### The stream, and why its block source rides circular mode

ADC1's DMA request is DMA1's channel 1 on every part (tables 11-5, 11-6
and 11-2), and the channel is the request on this controller. On the
CH32V303 ADC2 has one too, DMA2's channel 5 (table 11-3) - a row whose
note gives it to lots whose sixth digit from the end is not zero, while
12.2.7's note 2 still says only ADC1 has a DMA request; the table is
followed and the die is asked. On a die without the request ADC2's
CTLR2.DMA keeps no bit written into it - the CH32V303VCT6's does not,
and no request reaches DMA2's channel 5 there - so `dma(on)` reads the
bit back on ADC2, and `init()` refuses a configuration that asks for the
request where the bit does not stay. `Adc<n>::dma_slot` is the table's
slot and `has_dma` whether the table gives one. `start_stream<Engine>(run)`
starts a stream whole (below) and is the one way a program does;
`claim_stream<Engine>()`, its first half, private to the converter -
a quiet claimed twice would read the trigger it had held off as never
armed and lose it, and a program's call does not compile - makes the
converter quiet, arms an engine on the data register and sets CTLR2.DMA,
refusing at compile time an engine on any other slot - an engine on the
wrong channel would wait for a datum that never comes, which is a wedge
and not an error - and answering false where the die kept no DMA bit.
The engine arms at VERY_HIGH ([../design/dma.md](../design/dma.md)):
RDATAR holds one conversion and STATR has no overrun flag (12.3.1), so
a sample a starved channel has not taken is written over in silence.

The engine behind it is `DmaPingPongEngine`, this family's realization
of [util/block_stream.hpp](../../brio/util/block_stream.hpp)'s
`BlockSource`. On a channel that never stops, "skip rather than tear"
can only be decided after the edge - by which time the controller is
already writing the buffer the caller holds; that was the STM32G0's
finding, it is measured again here (the findings below), and the
STM32G0's source stops itself at every block for it. This one cannot
afford to, for the reason that follows, so it counts the tear instead.
The player, `DmaLoopEngine`, rides circular mode exactly as on the
STM32G0: a table fed for ever, with the lap interrupt doing nothing but
count.

THE STREAM STAYS IN STEP WITH THE SEQUENCE because its channel never
stops taking conversions, which is why the source rides circular mode
after all. The converter free-runs through a stream - CONT starts the
sequence again by itself - and a conversion no channel took is gone with
nothing counted, so every block after it would begin on another channel
of the sequence: a source of plain transfers lost one whenever it stopped
for a held pair of blocks, and could whenever its re-arm between two
blocks - 57 instructions of the completion's path to the enabling store
in the release listing, against one conversion, 112 core cycles at the
shortest sampling time at 96 MHz - came late behind another handler (the
findings below). So the source is ONE circular channel over both
buffers, the half and full marks the two blocks' ends, nothing re-armed
and no deadline; a block the consumer still holds when the channel comes
round to it is written under it, counted as an overrun, and its
`release()` answers false - a consumer sizes the block so that its
dispatch fits in one block's time. Its `start()` first takes into a
discard cell any request a conversion made before the stream left
standing on the channel, so the first block begins on the stream's first
conversion. THE CONVERTER IS QUIET WHEN THE CHANNEL GOES LIVE, on every
path that starts a stream - a first one, one after a stream, one after
single reads, one after the engine's `abandon()`, a timer-triggered one -
because one verb starts it: `start_stream<Engine>(run, continuous)` drops
CONT, holds a hardware trigger of the regular group off, waits out the
longest sequence the converter can be running (sixteen regular conversions
and JAUTO's four at 252 ADCCLK cycles each, from the clock `init()` was
given: 40320 core cycles at 96 MHz with ADCCLK at 12 MHz, spun as 20160
turns of a loop three instructions long in the release listing - 60480
instructions, at least 40320 cycles at two a turn, the span not timed),
arms and starts the engine, and only
then raises CONT, the held trigger and, under the software trigger,
SWSTART. A RESTART NEVER WAITS: the engine's `start()` voids every loan of
the stream before (its `epoch()` moves), so `start_stream()` works from
anywhere, a subscriber's own dispatch included; a relay holding a loan of
the older stream releases nothing into the new one and tells its
subscribers with a `BlockTorn` marked `voided` (a void, not a tear); a
`BlockReady` still queued from the older stream reads as null through its
`read()`, the loan's own check; and the engine's `release()` pops only a
block `ready()` handed out in the current stream, so a polled consumer's
release of an older block pops nothing. Nothing is given back by hand:
under a relay the relay alone releases. The answer is an `AdcStreamStart` saying why it did not
start, if it did not; every exit, a refusal included, arms a held trigger
again, so a
retry finds the converter as the first call did. It refuses an injected
group a hardware trigger could fire into the sequence without bound, and
discontinuous mode, whose subgroup counter keeps its place in the sequence
between triggers (the findings below) where no quiet moves it. And every CTLR2 store of the driver's verbs
is made only when its word changes: with ADON set, a store that changes
nothing is ADON written again, a START (12.3.3, the ADON note), and
`dma(true)` over the bit `init()` had set would otherwise start the whole
sequence behind the program's back (letter x stages it, and a stream
behind it). One thing stays the program's: a block length that is a
whole number of sequences (eight samples for a sequence of four, as
below); the two blocks are one array, the engine's run.

And no stream sleeps. In the Sleep of RM 2.4 no bus master but the core
gets a cycle ([dma.md](dma.md)), so a DMA-fed converter stalls for the
whole sleep: a program that runs one holds itself awake.

## Types and verbs

### The vocabulary

`AdcSampleTime` (the eight codes, with `adc_sample_shortest` and
`adc_sample_longest` for a program that wants an end without naming a
count) and `AdcShortSampleTime` (the CH32V303's four, a type of their
own because they share the codes of four long ones, with
`adc_has_short_sampling` and `adc_aux_mask`), `adc_sample_half_cycles`
and `adc_conversion_half_cycles` over both (the arithmetic in halves, so
the .5 stays exact), `adc_conversion_ns` (the same against a stated
ADCCLK), `adc_max_source_ohms` (table 4-28), `AdcGain` with
`adc_gain_factor`, `AdcTrigger` and `AdcInjectedTrigger` (tables 12-1
and 12-2, with `adc_regular_exti_line` and `adc_injected_exti_line`
beside them, and the remapped codes `tim8_trgo` and `tim8_cc4` carrying
`adc_trigger_remap_flag`; `adc_trigger_code`, `adc_trigger_remapped`,
`adc_trigger_valid` and `adc_has_tim8_triggers` answer for them),
`AdcDualMode` (the ten codes),
`AdcFlag` (the five status bits by their meaning), `AdcConfig` and
`AdcWatchdogConfig` with their `*_valid()` predicates, and the constants
a program scales with: `adc_bits`, `adc_steps`, `adc_max_count`,
`adc_channels`, `adc_temperature_channel`, `adc_vrefint_channel`,
`adc_vrefint_mv`, `adc_temperature_v25_mv`,
`adc_temperature_slope_uv_per_c`.

### The resource

`Adc<1|2>`: the gate and the reset line, `init(clock, config)` (which
refuses a clock out of specification at compile time and a configuration
the chapter forbids at run time), `calibrate` and `calibration_code`,
`power`, the sampling times per channel and for all of them at once -
long or short, with `short_sample_time(ch)` and `aux()` reading the
CH32V303's bits back - the regular sequence and its read-back, the
polled `read` / `read_settled`, `result` / `result_counts` / `data` /
`follower_counts`, the injected sequence with its offsets and its signed
results, the watchdog and its thresholds, the triggers (each a run-time
verb that answers false for a remapped code the part cannot hand over,
a compile-time one whose refusal is a static_assert, and a read-back)
and their enables, `continuous`, `dma`, `internal_sources`, `gain`,
`dual`, the flags and their interrupts, the ISR body `isr()`, and
`claim_stream<Engine>()`. What an instance has is published beside
them: `dma_slot` and `has_dma`, `has_internal_sources`,
`has_dual_mode`, and the two AFIO fields its code 110 is handed over
with, `regular_trigger_remap` and `injected_trigger_remap`.

### The inputs

`AnalogIn<Pin>` is a pad handed to its channel, refused at compile time
for a pad that carries none; `claim()` puts it in analog mode.
`AdcInput` is the two internal sources as tags on their channel numbers.
Both are `input_code()`-able, which is what the sampler walks.

### The reference, and the arithmetic over it

No package of the CH32V203 brings out a VREF+ pad, so the converter's
reference is the analog supply; the CH32V303VC's LQFP100 does, VREF-
and VREF+ on pins 20 and 21 (table 3-1), and the evaluation board ties
VREF+ to VDDA through a zero-ohm link. `Ref` names both, `vdda` and
`vref_pad`, `adc_reference` says which the part has (the part table's
`has_vref_pads`), and `ref_mv()` takes the board's millivolts either
way. `Adc<1>::vdda_mv(counts)` measures the reference instead of
assuming it, from a conversion of VREFINT (1.2 V nominal on both
series, tables 4-26 and 4-5);
`millivolts()` is [util/analog.hpp](../../brio/util/analog.hpp)'s
`adc_mv` over the converter's own full scale; and
`temperature_centi_c(counts, vdda)` is 12.2.6's formula with the
datasheet's typical numbers.

There is no factory calibration to read. The electronic signature (RM
ch. 31) holds the flash capacity and a 96-bit unique identifier and
nothing else, so there is none of the STM32F4's `AdcFactory` here: the
reference is 1.17 to 1.23 V and the sensor's slope 3.8 to 4.7 mV per
degree, and both are typical values a program may not sharpen.

### The sampler's surface

`start()`, `selected()`, `select(in)` and `input_code(in)` are what
[util/analog_sampler.hpp](../../brio/util/analog_sampler.hpp) asks of a
converter, and `Adc<n>` satisfies them with those spellings.

## How to use it

One conversion of a pad, polled:

```cpp
using Vin = brio::AnalogIn<brio::Pin<'A', 1>>;        // channel 1
using SysClock = brio::Clock<brio::ClockSource::pll, 96'000'000>;   // ADCCLK 12 MHz
constexpr SysClock clock;

Vin::claim();
(void)brio::Adc<1>::init(clock, {.internal_sources = true});
brio::Adc<1>::sample_time_all(brio::adc_sample_longest);
brio::Adc<1>::select(Vin{});
const uint16_t counts = brio::Adc<1>::read();
```

The supply, and a reading in millivolts against it:

```cpp
brio::Adc<1>::select(brio::AdcInput::vrefint);
const uint16_t vdda = brio::Adc<1>::vdda_mv(brio::Adc<1>::read_settled(4));
const uint16_t mv = brio::Adc<1>::millivolts(counts, vdda);
```

A scanned sequence streamed into two caller-owned blocks - one array,
the engine's run, `volatile uint16_t blocks[16]` for two blocks of eight
- lent on by a relay:

```cpp
using Row = brio::DmaRequestOf<brio::DmaRequest::adc1>;
using Source = brio::DmaPingPongEngine<Row::controller, Row::channel, uint16_t>;
using Relay = brio::BlockRelay<P, brio::Subscribers<Consumer>, Source>;

(void)brio::Adc<1>::init(clock, {.scan = true, .dma = true});
const uint8_t order[4] = {1, 2, 17, 16};
(void)brio::Adc<1>::sequence(order, 4);
if (!brio::Adc<1>::start_stream<Source>(blocks)) {
    // refused: the run, a standing request undecided, or an injected trigger
}
```

with the channel's vector doing the two things a stream's glue does:

```cpp
BRIO_CH32_VECTOR(dma1_channel1_handler) {
    const uint8_t f = Source::service();
    if ((f & Source::flag_marks) != 0u) {   // a block's end, the half or the full mark
        (void)Source::complete(f);
        brio::post<Relay>(brio::BlockDone{});
    }
    if ((f & Source::flag_error) != 0u) { Source::fail(); }
}
```

A timer pacing the regular group, with the conversions counted in the
converter's own interrupt:

```cpp
(void)brio::Tim<3>::configure({.prescaler = 95, .period = 499});   // 2 kHz
(void)brio::Tim<3>::master(brio::TimMasterMode::update);
brio::Adc<1>::trigger(brio::AdcTrigger::tim3_trgo);
brio::Adc<1>::interrupts(brio::Adc<1>::converted_interrupt, true);
brio::Pfic::enable(brio::Adc<1>::irq());
brio::Tim<3>::enable(true);
```

On the CH32V303RC and VC, the same group paced by TIM8's TRGO - code 110
handed over by AFIO, which `trigger()` writes:

```cpp
brio::Adc<1>::trigger<brio::AdcTrigger::tim8_trgo>();   // a compile error on a part without TIM8
```

The CH32V303's shortest sampling time on one channel, and ADC2's own
stream on DMA2's channel 5 - each a question to the die, whose lot may
have neither:

```cpp
if (!brio::Adc<1>::sample_time(1, brio::AdcShortSampleTime::cycles2_5)) {
    // this die has no ADCx_AUX: channel 1 keeps the time it had
}

using Ch = brio::DmaChannel<brio::Adc<2>::dma_slot.controller, brio::Adc<2>::dma_slot.channel>;
if (brio::Adc<2>::init(clock, {.dma = true})) {   // false: this die raises no request for ADC2
    (void)Ch::load(brio::DmaTransfer{
        .peripheral = brio::Adc<2>::data_address(), .memory = samples, .count = 8,
        .config = {.peripheral_width = brio::DmaWidth::half,
                   .memory_width = brio::DmaWidth::half}});
    brio::Adc<2>::continuous(true);
    brio::Adc<2>::start();
}
```

A pad's own edge pacing it instead - the line's event enable is what
reaches the converter:

```cpp
(void)brio::Exti::select(brio::adc_regular_exti_line, 'B');   // line 11 from port B
(void)brio::Exti::sense(brio::adc_regular_exti_line, brio::ExtiSense::rising);
(void)brio::Exti::event(brio::adc_regular_exti_line, true);
brio::Adc<1>::trigger(brio::AdcTrigger::exti11);
```

The injected group preempting it, with an offset on its first
conversion:

```cpp
const uint8_t injected[2] = {1, 2};
(void)brio::Adc<1>::injected_sequence(injected, 2);
(void)brio::Adc<1>::injected_offset(0, 2000);
brio::Adc<1>::injected_start();
const int16_t first = brio::Adc<1>::injected_result(0);   // signed
```

The watchdog around a level, with its interrupt:

```cpp
(void)brio::Adc<1>::watchdog({.low = 100, .high = 3000, .channel = 1, .interrupt = true});
```

Two converters in lockstep, and both halves out of one register:

```cpp
brio::Adc<1>::select_channel(1);
brio::Adc<2>::select_channel(2);
(void)brio::Adc<1>::dual(brio::AdcDualMode::regular_simultaneous);
brio::Adc<1>::start();
const uint16_t master = brio::Adc<1>::result_counts();
const uint16_t follower = brio::Adc<1>::follower_counts();
```

And the sampler over the converter, walking a list at a software pace:

```cpp
using Sampler = brio::AnalogSampler<brio::Adc<1>, P, brio::Subscribers<Monitor>,
                                    Vin{}, brio::AdcInput::vrefint, brio::AdcInput::temperature>;

BRIO_CH32_VECTOR(adc1_2_handler) {
    const uint8_t in = brio::Adc<1>::selected();
    const uint16_t v = brio::Adc<1>::result_counts();
    brio::post<Sampler>(brio::Sampled{v, in});
}
```

## Bench findings

`test_vx03_adc` measures on both parts with the PLL on the HSI at 96
MHz and ADCCLK at 12 MHz. NOTHING OUTSIDE THE CHIP: the levels are a pad
driven or pulled by its own port, the internal reference and the
temperature sensor - and on the CH32V303 its own DAC, whose first output
is the converter's input 4 - and the core's own counter is the ruler. On
the CH32V203C8T6 the fourteen letters of that part: **85 pass, 0 fail**
in `z`, ten runs alike. On the CH32V303CBT6 the eighteen its package
gives it (no TIM8, so no letter for code 110): **95 pass, 0 fail**, ten
runs alike. On the CH32V303VCT6 all nineteen; it was not run with
today's suite, and the findings that name it were measured on it. Where
one number is given below it is the CH32V203C8T6's unless a CH32V303
part is named.

- **The calibration costs some nine microseconds and leaves a word behind.**
  ADON was acknowledged within the counter's own resolution, RSTCAL
  cleared itself in under a microsecond and CAL took 9 us - the
  datasheet's tCAL of 100 ADCCLK is 8.3 us at 12 MHz - and the data
  register went from 0 to 2049, which is the calibration code 12.2.2
  says lands there. On the CH32V303CBT6 CAL took 4 us, its datasheet's
  40 ADCCLK being 3.3 us, and left 2043 to 2044; on the CH32V303VCT6 3
  us, leaving 2044.
- **VREFINT reads 1478 to 1480 counts, which puts the supply at 3321 to
  3326 mV**; on the CH32V303CBT6 1515 to 1517 counts, 3240 to 3244 mV,
  and on the CH32V303VCT6 1489 counts, 3301 mV, through the VREF+ pad
  its evaluation board ties to VDDA. The reference is 1.2 V nominal, so
  the arithmetic is the whole measurement of a board whose rail nobody
  has metered.
- **The temperature sensor reads 1736 to 1741 counts = 1409 to 1414
  mV**, which the datasheet's typical V25 of 1.40 V and slope of 4.3 mV
  per degree make 21.8 to 22.9 degrees Celsius, at a conversion of 21.0
  us (12.2.6 asks for 17.1 us of sampling and the longest code gives
  20 us of it); on the CH32V303CBT6 1379 to 1382 mV, 29.2 to 29.9
  degrees, and on the CH32V303VCT6 1422 to 1425 mV, some 19 degrees,
  each at a conversion of 21.0 us. The spread on those two numbers is worth about twelve degrees, so
  this is a temperature CHANGE to be trusted and an absolute temperature
  to be doubted.
- **A pad driven by its own port is a hard source at either rail**: a
  push-pull output high reads 4095 counts = 3320 to 3325 mV, the same
  pad low reads 8 to 11 (4092 to 4094 and 1 to 3 on the CH32V303CBT6,
  4092 to 4093 and 0 on the CH32V303VCT6). A pad held by its
  own PULL is not: those two facts are what the whole of table 4-28 is
  about.
- **THE SAMPLING LADDER, AND WHEN IT BITES.** The pulled pad converted
  RIGHT AFTER the grounded one in a scanned sequence, so that the
  multiplexer moves at the start of the conversion: 1056 to 1068, 3960
  to 3974, 4053 to 4056, 4088 to 4090, 4092 to 4094, 4093 to 4095, 4094
  to 4095 and 4095 counts from 1.5 to 239.5 cycles. That is a 40 kOhm
  source charging an 8 pF sample-and-hold - a quarter of the step at 1.5
  cycles, within one per cent of the rail from 13.5 on, and within two
  counts of it from 55.5. Table 4-28 puts a 40 kOhm source between
  its 41.5-cycle row (37.2 kOhm) and its 55.5-cycle one (50 kOhm),
  which is where the last counts arrive: the table is about a quarter
  of an LSB and this ladder is about a reading. The CH32V303CBT6's
  ladder starts at three quarters of the scale - 3071 to 3104 at 1.5
  cycles, 3947 to 3953 at 7.5, within four counts of the rail from 41.5
  on - and the CH32V303VCT6's started lower and ended the same: 7, 3862,
  3999, 4065, 4080, 4085, 4087, 4093.
- **AND ON THE CH32V203C8T6 THE SAME SOURCE READS NEAR FULL SCALE AT
  EVERY SAMPLING TIME when the multiplexer is parked on it**: 3939 to
  3970, 4047 to 4052, 4077 to 4087, 4090 to 4093, 4092 to 4094, 4094 to
  4095, 4094 to 4095 and 4095 across the same eight codes, taken with
  the two channels selected separately so a polled read's own
  microseconds sit between the selection and the conversion. There the
  sample-and-hold TRACKS the selected channel between conversions; the
  sampling time is what a SEQUENCE pays and what a single parked channel
  does not.
- **THE CH32V303VCT6 DOES NOT TRACK.** The same polled reads there:
  1053, 3993, 4037, 4074, 4083, 4085, 4084, 4093 - a quarter of the scale
  at 1.5 cycles - and with the multiplexer parked on the pad 0, 2, 20
  and 200 us before the start, 1050, 1054, 1054 and 1057: the park buys
  nothing, and the sampling time is what every conversion pays.
- **THE CH32V303CBT6 TRACKS PART OF THE WAY.** Its polled reads at 1.5
  cycles: 3867 to 3890 against 3071 to 3104 in the sequence, and with
  the multiplexer parked 0, 2, 20 and 200 us before the start 3954 to
  3958, 3965 to 3972, 3966 to 3971 and 3966 to 3970, against the rail's
  4092 to 4093: the park helps and stops short of the rail. The three
  dies answer three ways, so the suite prints what a parked multiplexer
  buys as a finding on every part, the reads after a park of 0, 2, 20
  and 200 us beside it, and judges none of it.
- **A pad in PULLED INPUT mode is an analog source.** Analog mode takes
  the pull away with the input driver (10.2.7), so a program that wants
  a pad's own pull as its level leaves the pad a pulled input and
  converts it through that - which works, in both directions (the
  pull-down reads 7 to 12 counts).
- **The stream runs at the converter's pace and the relay keeps up.**
  Four channels scanned continuously at the longest sampling time, the
  DMA into two blocks of eight: four blocks lent to a subscriber in
  676 to 677 us - 169 us a block, 21 us a sample, which is the 21.0 us
  conversion plus the sequence's own overhead - with zero overruns. The
  first block read the rail (4095), ground (7 to 11), the reference
  (1478 to 1481) and the sensor (1737 to 1741), twice, in the
  sequence's own order. The CH32V303CBT6 lent the same four blocks in
  674 to 675 us, the CH32V303VCT6 in 679 to 680.
- **A consumer holding both blocks.** With nobody releasing, the second
  block filled and the engine held two buffers (letter d).
- **A loan outlives its stream unless the queues are served.** Letter d
  run a second time in one boot, with its relay's last loan left in the
  consumer's queue: the second run's first block read all 1754 (the
  sensor, the last channel of a stream before) where the first run read
  the sequence in order - the stale `BlockReady` served over the new
  stream's buffers. So a new stream voids every loan of the one before
  (the stream's epoch), the relay tells the holder of a voided loan with
  `BlockTorn` and releases nothing into the new stream, and the letter
  serves its kernel's queues before it leaves, starts a second stream in
  the same kernel and restarts one from inside the consumer's dispatch,
  each first block judged.
- **EVERY BLOCK IN STEP WITH THE SEQUENCE** (letter t, CH32V203C8T6): the
  rail and then ground three times as the sequence, so a block's own
  content says where its lap began, every block judged. With an engine
  that stopped its channel while both blocks were held and started it
  again at the release, 108 of 160 blocks across eight such stalls came
  out rotated - every rotation seen, nothing counted but the stalls - and
  at the shortest sampling time all 1024 blocks of a fresh stream were
  rotated by one: a conversion made before the stream, its DMA request
  enabled, stood on the channel and landed first in the first block. The
  same 1024 re-arms at that sampling time never lost a conversion on an
  otherwise idle image. Hence the circular channel and the absorbed
  request above. With them, the CTLR2 rule and the quiet below, letter t's
  holds, its 1024 blocks at the shortest sampling time and its stream
  after a stream came out in step - ten runs of ten on the CH32V203C8T6
  and on the CH32V303CBT6: across the eight holds 160 blocks handed over,
  14 released torn and no good one rotated; 1024 blocks at the shortest
  sampling time none torn, none rotated; a block rewritten while its
  handler was held never released as good in 32 trials; a stream after a
  stream, and one started while a sequence of sixteen still ran, in step
  from its first block; a timer-triggered stream started twice, every
  good block in step; and `start_stream()` refusing an injected group a
  hardware trigger could fire into the sequence, and discontinuous mode,
  with nothing started.
- **A STORE OF CTLR2 THAT CHANGES NOTHING STARTS A CONVERSION** (letter x,
  CH32V203C8T6): CTLR2 written with its own value, ADON set, raised STRT
  and EOC - the regular group started, 12.3.3's ADON note - which is what
  `dma(true)` over the bit `init()` had set did in front of the shortest-
  sampling stream above. Two reads with the request on and no channel left
  one item standing on the channel, and a stream stopped by CONT alone
  landed one item more of its running sequence. A stream started right
  behind that store came out rotated by three, and `start_stream()` behind
  the same store started in step; and a converter released with its
  request raised and its data unread, initialized again - its reset
  first - started its next stream in step (ten runs on the CH32V203C8T6
  and on the CH32V303CBT6).
- **THE TEAR A CIRCULAR SOURCE CANNOT PREVENT.** A block at the CONTROLLER's
  own speed, stopped by the handler of its own half flag - a handler
  whose whole body is read-CNTR-and-disable - found THREE of the next
  thirty-two items already written, three on the CH32V303CBT6 too, and
  two or three on the CH32V303VCT6. On a channel that never stops, "skip rather than tear"
  would be decided three items too late, so the circular source counts
  the tear and reports it at the block's release. The STM32G0 measured 0
  to 6; this is the third controller to say the same thing.
- **The injected group preempts and gives back.** With a continuous
  regular conversion running, a two-channel injected group started,
  raised JSTRT, converted both and left the regular conversion running
  afterwards - each "running" judged by EOC cleared and seen to rise
  again, before the group and after it, since STRT stays set once
  raised. Its first result was the rail LESS an offset of 2000 - 2095
  counts, 2091 to 2093 on both CH32V303 parts - and its second, with no
  offset, was ground.
- **JEOC is the GROUP's flag, not the conversion's**: it reached its
  handler exactly once for a two-conversion injected group, counted
  200 us after the first entry, long past the group's 42 us.
- **ADC2 is an instrument of its own** (letter `q`, both parts): letters
  `e`, `f` and `g` run again on the second converter's registers, the
  shared vector serving its flags - its injected group preempting its
  continuous regular conversion and reading the rail less the offset
  (2095; 2090 to 2093 on the CH32V303CBT6, 2093 on the CH32V303VCT6),
  its analog watchdog a band with the single-channel select, TIM3's TRGO
  pacing 399 of its conversions in 200 ms, and EXTI line 11 starting it
  through the EVENT enable: the same answers as ADC1's, verdict for
  verdict, its interrupt enable included (below).
- **JAUTO: twenty conversions from one start** (letter `r`, both parts).
  A scanned regular sequence of sixteen at 28.5 cycles, landed by the
  DMA, then the injected group of four with JEXTTRIG off as 12.2.4
  asks: one SWSTART, the DMA's last regular result 5284 to 5293 core
  cycles after it (sixteen conversions are 5248), JEOC 6580 to 6587
  after it (all twenty are 6560), the poll's turn 29 to 30 cycles - on
  the CH32V303CBT6 5290 to 5295 and 6585 to 6593, a turn of 25 - every
  result the level of its slot. And EOC STANDS at the end: the
  DMA's reads clear it after each regular conversion, and the injected
  group's end raises it again, as 12.2.4 says of a converted injected
  group ("the EOC and IEOC flags is set").
- **The watchdog is a band and not a ceiling.** A conversion above the
  high threshold raised the flag and its interrupt; one inside the
  window raised nothing; one below the low threshold raised it again.
  With AWDSGL and a channel number, a conversion of ANOTHER channel
  outside the window raised nothing, and with the single-channel bit
  dropped every regular channel was guarded.
- **A timer's TRGO paces the converter at its own rate**: TIM3's update
  at 2 kHz produced 399 conversions in 200 ms, one short of the 400 the
  window holds, on both parts.
- **AN EXTI LINE REACHES THE CONVERTER THROUGH ITS EVENT ENABLE AND NOT
  ITS INTERRUPT ENABLE, ON TWO DIES OF THREE.** Twenty rising edges on
  a pad of the line started 0 conversions with the line merely sensed,
  20 with EXTI_EVENR set, and 0 with EXTI_INTENR set instead - and in
  that last pass the line's own handler ran for every one of the twenty
  edges - on the CH32V203C8T6 and the CH32V303VCT6, and the CH32V303's
  DAC takes its EXTI line 9 the same way ([dac.md](dac.md)). On the
  CH32V303CBT6 the interrupt enable started 20 conversions as well, for
  both converters, ten runs of ten: there the line's interrupt enable
  is a trigger as well. Neither chapter says which enable feeds a peripheral;
  the event enable feeds it on every die measured, and the suite prints
  the interrupt enable's answer as a finding.
- **The dual mode carries both converters in one register.** Regular
  simultaneous, the master on a pad at ground and the follower on one at
  the rail - the rail, so that the follower's half cannot be its reset
  value: the master's data register read 0xFFF0007 to 0xFFF000A - 7 to
  10 in its low half, 4095 in its high one (0xFFC0001 to 0xFFE0003 on
  the CH32V303CBT6: 1 to 3 and 4092 to 4094). All ten codes were
  written and read back and an eleventh was refused.
- **The interleaved modes, timed** (letter `s`, every part). One input
  - DAC2 at mid-scale on PA5 on the CH32V303, the pad at the rail on
  the CH32V203C8T6 - at 1.5 cycles of sampling, one SWSTART, both
  converters' EOC stamped by a poll whose turn, a flag read and a read
  of the kernel's cycle count, is 37 to 39 core cycles (32 to 35 on the
  CH32V303CBT6), some 4 to 5 ADCCLK: FAST, ADC2's end at 166 core
  cycles and ADC1's 43 after it (7 ADCCLK is 56; 147 to 156 and 46 to
  48 on the CH32V303CBT6); SLOW, ADC1's 80 to 117 after ADC2's (14
  ADCCLK is 112; 83 to 131 on the CH32V303CBT6), and ADC2 converting
  again every 200 to 237 core cycles - 28 ADCCLK is 224 - from the one
  trigger, CONT clear (211 to 235 on the CH32V303CBT6, and 205 to 242
  on the CH32V303VCT6, polled with a turn of 25 to 32). Each spacing is
  its figure to within a turn; a turn is more than half the 56 cycles
  between seven ADCCLK and fourteen, so what tells the two modes apart
  is what follows the pair: the fast mode converts one pair per
  trigger, the slow one keeps converting. Both halves of the master's
  register held the source: 2045 to 2049 counts for DAC2's 2048 on the
  CH32V303CBT6, 2044 to 2045 on the CH32V303VCT6, 4095 on the
  CH32V203C8T6. On the CH32V303CBT6 the write of an interleaved mode
  started the pair by itself, before any trigger, once in two runs of
  ten; the letter enters the mode and triggers it only after 4 us in
  which neither converter ended.
- **Injected simultaneous and alternate trigger** (letter `s`): one
  JSWSTART converted both injected groups (ADC1's rail, ADC2's ground);
  in alternate trigger three JSWSTARTs went to ADC1, ADC2, ADC1. And THE
  TURN OUTLIVES THE MODE (above): back in injected simultaneous after
  those three, the next JSWSTART converted ADC2's group alone and stood
  in ADC1's CTLR2; after ADC2's `init()` the next converted nothing,
  after ADC1's both; after an even count of alternate triggers both -
  the same on all three parts, every run.
- **The follower's datum is there with the DMA bit DROPPED too.**
  12.2.7's note 1 says the DMA must be enabled "to read the slave
  converted data on the master data register"; with the bit dropped and
  the two pads swapped, the upper half moved from the rail to ground (2
  to 4 counts; 0 on the CH32V303CBT6). The note is about getting the pair into memory, not about
  the register.
- **Discontinuous mode steps by DISCNUM and stops.** A sequence of six
  with DISCNUM at two, counted by the DMA: 2 conversions after the first
  trigger, 4 after the second, 6 after the third, and the data was the
  sequence's own channels in order.
- **But its EOC is the SEQUENCE's flag.** The same three triggers with
  the DMA off raised EOC 0, 0 and 1 times: the flag comes once, when the
  last subgroup ends, exactly as 12.2.4's own example draws it - which
  is why a discontinuous group wants the DMA, whose request is per
  conversion.
- **The sampler walks the list and the attribution holds.** Three inputs -
  a pad at the rail, VREFINT, a pad at ground - at a software pace:
  indices 0, 1, 2 with 4095, 1478 to 1480 and 8 to 11 counts (4092 to
  4094, 1515 to 1517 and 1 to 3 on the CH32V303CBT6; 4093, 1490 and 0 on
  the CH32V303VCT6), no result carrying a code the list does not hold.
- **A CONVERSION IS ITS SAMPLING TIME PLUS 12.5 CYCLES** (letter `p`,
  every part). Sixty-four conversions back to back in continuous mode,
  landed by the DMA and timed by the core's counter, took 54.1 to 54.2,
  68.1 to 68.2, 84.1 to 84.2 and 252.1 to 252.2 ADCCLK cycles each at
  SMP codes 100 to 111 - 41.5, 55.5, 71.5 and 239.5 cycles of sampling
  and 12.6 or 12.7 behind every one of them, on the CH32V203C8T6 as on
  the CH32V303CBT6 (12.5 or 12.6 on the CH32V303VCT6): the datasheets'
  14..252, not 12.2.2's 11. The
  driver's `conversion_half_cycles()` predicts each to within the
  measurement's own late end, one ADCCLK cycle a conversion (the poll
  that closes the span and the handlers it can meet, spread over the
  sixty-four).
- **THE SHORT SAMPLING TIMES ARE A LOT'S, AND THIS DIE HAS NONE**
  (CH32V303VCT6). ADC1_AUX with ADC_SMP_SEL1 written read back 0x0 - and
  ADC2's the same - so the short-time verbs answered false and the
  channel kept the 41.5 cycles it had; the four codes then measured as
  the long ones above.
- **THE CH32V303CBT6'S DIE HAS THEM.** ADC1_AUX with ADC_SMP_SEL1
  written read back 0x2, and with it codes 100 to 111 took 15.1 to
  15.2, 15.9, 16.8 to 16.9 and 17.9 to 18.1 cycles a conversion - 2.5,
  3.5, 4.5 and 5.5 cycles of sampling and a tail of 12.3 to 12.7 behind
  them - and at 2.5 cycles a pad driven by its own port read 4091 to
  4093 counts at the rail and 0 at ground.
- **THE DAC AS THE SOURCE, and the two converters' linearity**
  (CH32V303VCT6). Thirty-one codes of DAC1, 128 apart, read on PA4
  through util/analog_sampler.hpp four samples a code: 124, 252, 381 ...
  2044 ... 3960, every step higher than the last. The line through them
  has a gain of 0.99842 counts a code and an offset of -1.91 counts, and
  no reading sits more than 2.54 counts off it - both converters'
  integral nonlinearity together, against 4 LSB each in tables 4-43 and
  4-45. On the CH32V303CBT6 the same thirty-one codes read 120 to 121,
  249, 377 to 378 ... 2048 ... 3975 to 3976: a gain of 1.0032 to 1.0034
  counts a code, an offset of -7.25 to -6.81 counts, and no reading more
  than 3.50 to 4.23 counts off the line.
- **The PGA multiplies** (CH32V303VCT6): the same DAC input read through
  the buffer at x1 and at each gain gave 716 and 2872 at x4 (a ratio of
  4.01), 177 and 2865 at x16 (16.18) and 43 and 2829 at x64 (65.79) - the
  reading at x1 carrying the converter's own offset, which is what the
  ratio's error is at the higher gains. On the CH32V303CBT6 the ratios
  are 4.00, 16.02 to 16.29 and 64.48 to 69.07, the x1 reading at x64
  being 42 to 45 counts.
- **Code 110 handed to TIM8** (CH32V303VCT6): with AFIO's ADC1_ETRGREG_RM
  set, twenty edges of EXTI line 11 started no conversion and TIM8's TRGO
  at 2 kHz started 200 in 100 ms; cleared, the twenty edges started
  twenty. The injected group's field and ADC2's two are four separate
  bits, each written and read back without touching the others.
- **ADC2 HAS NO REQUEST ON THIS DIE** (CH32V303VCT6): its CTLR2.DMA read
  back clear after a write, `init()` refused a configuration that asked
  for the request, and with the bit written anyway DMA2's channel 5 still
  held all eight items after 2 ms of continuous conversions of the rail.
  The CH32V303CBT6's die has it: ADC2 came up with its DMA bit, and
  DMA2's channel 5 completed its block of eight conversions of the rail
  (4090 to 4093 counts each).
- **ADC_DUTY_SEL is not there either, and ADCDUTY moves nothing**
  (CH32V303VCT6): the bit read back clear and its verb said so; under
  the 50 % clock, under ADC_DUTY_SEL written and under ADCDUTY set, the
  rail, ground and VREFINT read within 16 counts of each other and a
  conversion took 41.0 to 41.1 cycles each time. On the CH32V303CBT6
  ADC_DUTY_SEL read back set and `adc_duty_75(true)` answered true; under
  the three settings the rail, ground and VREFINT read within four
  counts of each other, and a conversion took 41.1 to 41.3 cycles each
  time. On the CH32V203C8T6, whose class has no ADC_DUTY_SEL
  (`adc_duty_75(true)` answered false and wrote nothing), ADCDUTY moved
  no reading by more than three counts and a conversion took 41.1 to
  41.2 cycles under each setting.

## Not covered yet

Driver gaps, each with its reason:

- **TKEY, WCH's capacitive touch sensing (RM ch. 13), DECLINED.** The
  block is an ADC mode - the converter's charge transfer against a pad's
  capacitance, with TKENABLE and TKITUNE in CTLR1 and the thresholds in
  the touch chapter - and what it produces is a key press, which is an
  application and not a driver. The bits are named in the register map
  and nothing writes them.
- **A real analog source on the CH32V203.** Every level this document
  reports for that series is a rail, a weak pull or an internal
  reference; it has no DAC and the board no wire. A voltage between the
  rails - a divider, an external reference, a filtered PWM pad - is what
  would measure its linearity, the offset and gain errors of its table
  4-29, and its input buffer and gain.

Implemented but not bench-verified, each with what would measure it:

- **The four combined dual modes** (regular simultaneous with injected
  simultaneous or with alternate trigger, injected simultaneous with
  fast or slow interleaved): written and read back; each is two of the
  modes measured above joined, and what is measured of their joint -
  the regular group stopped by an injected event and resumed - is not.
  What would measure it is letter `s`'s stamps with an injected trigger
  raised in the middle of a regular sequence.
- **The parts other than the CH32V203C8, the CH32V303CB and the
  CH32V303VC.** The converter count, the channel count and the pad map
  fold through each part's own table and the whole stratum compiles for
  all thirteen both ways the hardware prologue can be built (`brio check
  ch32vx03`); the CH32V203RB's six extra channels and its single
  converter are asserted at compile time and measured on no board. What
  would measure them is a board.
