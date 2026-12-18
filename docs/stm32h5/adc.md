# ADC (STM32H5)

This document is for a programmer who needs to measure a voltage on the
STM32H5: a pad, a pair of pads as one differential input, the supply
itself through the internal reference, the die's temperature, the backup
battery, the core's own supply - one conversion at a time, a sequence,
or a stream into a ring at a rate the CPU never touches per sample.
`brio/stm32h5/adc.hpp` holds four types: `Adc<n>`, converter n (ADC1
and ADC2 on every part the stratum knows, ADC3 on the H543/H553);
`AdcCommon<n>`, the registers the converters of one block share (the
clock, the internal sources, the dual mode); `AnalogIn<Pin, channel>`, a
pad on a channel; and `AnalogDiff<Pos, Neg, channel>`, two pads as one
differential channel. A program may also hand `Adc<n>` to the sampler of
[design/analog.md](../design/analog.md), an optional service that walks
a list of inputs and publishes each result as an event; nothing here
needs it.

The smallest use, a pad read in millivolts against the supply measured
through the internal reference - VREFINT, converted and compared with
VREFINT_CAL, the conversion of it ST stored at 3.3 V (a complete
function). It assumes the
board's clock is initialized (`clock` is the tag object of the board
file's clock type, `board::Clock`, [clock.md](clock.md)) and SysTick
counting (`Ticker::init(clock)`):

```cpp
#include "board.hpp"
#include "stm32h5/adc.hpp"
#include "util/analog.hpp"

constexpr board::Clock clock;
using Sense = brio::AnalogIn<brio::Pin<'A', 1>>;   // DS14258: PA1 is ADC12_INP1, channel 1

bool measure(uint16_t& mv) {
    using Adc = brio::Adc<1>;
    // VREFINT's buffer on; false only for a source no converter of the block sees
    (void)brio::AdcCommon<1>::internal(brio::AdcInput::vrefint, true);
    // 640.5 cycles of sampling (10.2 us at 62.5 MHz): past VREFINT's 4.3 us minimum
    if (!Adc::init(clock, {.sample = brio::AdcSampleTime::c640_5})) {
        return false;                                  // a refused configuration or a step that failed
    }
    Sense::claim();                                    // the pad to analog mode
    Adc::select(brio::AdcInput::vrefint);
    const uint16_t vdda = Adc::vdda_mv(Adc::read());   // millivolts, from VREFINT_CAL
    Adc::select(Sense{});
    mv = brio::adc_mv(Adc::read(), Adc::result_steps(), vdda);
    return vdda != 0u;                                 // 0: the factory word was unreadable
}
```

What decides correctness even there. Out of reset the converter is
powered down: `init()` leaves Deep-power-down, waits the regulator's
start-up (through `delay_us`, which is why SysTick must be counting),
runs the self-calibration, enables the converter and writes the
configuration, each step bounded and checked; `init()` answers false for
a configuration or a clock it refuses and for a step that fails, and the
program acts on it. Every register has a state it may be written in,
and the silicon does not protect itself (RM0481 28.4.10): the driver
checks the state and refuses. An internal source needs time after
`internal(.., true)` before its first conversion - VREFINT's buffer
4.4 us, the temperature sensor 25.2 us (DS14258 tables 26 and 100) - and
a minimum sampling time in every conversion: 4.3 us for VREFINT, 9 us for
the sensor and for VBAT, 1 us for VDDCORE (tables 26, 100, 104, 103). The
listing above relies on the order of its calls: `internal()` comes
before `init()`, whose 10 us regulator wait covers VREFINT's start-up.
The battery input loads the battery through its 4 x 26 kOhm bridge
while VBATEN is set (table 104): enable it, convert, disable it. The
pad's channel comes from the data sheet's map on the STM32H562 and H563,
and a different number is a compile error. And a reading is in volts
only once the reference is known: VREF+ is the converter's reference,
on every bench board it is VDDA, and `vdda_mv()` measures it - as it is
at that moment. On a board that feeds VREF+ through a resistor, as the
100-pin bench board does, every load on VREF+ moves it: the DAC's two
enabled channels lowered it by some 20 mV there (letter `h`, below), so the
reference is measured with the DAC in the state the conversions will
see.

## Documents of record

RM0481 Rev 6 ch. 28 (28.4 the functional description, 28.6 and 28.7 the
registers), with table 282 (the interconnection: internal channels and
triggers), 11.8.20/11.8.27 (the gates and resets) and 11.8.44
(RCC_CCIPR5.ADCDACSEL); table 142 of ch. 16 for the DMA requests. DS14258
Rev 6: the pinout table's "additional functions" column (the pad map),
table 20 (VCORE per voltage scale), table 21 (the converter's clock
ceiling per voltage scale), tables 26 and 27 (VREFINT, its start-up and
sampling time, VREFINT_CAL's address), table 95 (fADC 1.5..75 MHz, the
regulator's 10 us, tOFF_CAL, the trigger latencies, the common mode of a
differential input), table 96 (the minimum sampling times), table 97
(the accuracy the suite's bounds come from), tables 100 and 101 (the
temperature sensor and TS_CAL1/TS_CAL2), tables 103 and 104 (VDDCORE and
VBAT), table 98 (the DAC's draw on VREF+). Errata: ES0565 Rev 9, 2.7.1
to 2.7.6 and the system's 2.2.31, on the bench chips' revision X;
ES0621 Rev 3's 2.6.1 to 2.6.6 and 2.2.16, the same items, on the
STM32H523. The
vendor's library, read as the oracle of the sequences: STM32CubeH5's
`stm32h5xx_hal_adc.c`, `stm32h5xx_hal_adc_ex.c` and
`stm32h5xx_ll_adc.h`, as WeAct's examples carry them. Driver:
`stm32h5/adc.hpp`; the reference vocabulary is `stm32h5/vref.hpp`'s
([vref.md](vref.md)); the per-part facts come from
`stm32h5/device_tables.hpp` (the reserve: the table of what each part
has). Bench suite: `test_stm32h5_analog` (13 letters, 59 verdicts, no
wire; a letter is one command key of the suite's console and the group of
verdicts it runs), shared with the DAC and VREFBUF. Family fixture
`test/family_stm32h5/adc.cpp` and six negatives under
`brio check stm32h5`.

## What the silicon does

**Two converters (three on the H543/H553), one shared block.** Each ADC
is a 12-bit successive-approximation converter with twenty channels
(28.1, table 279): channels 0 to 15, 18 and 19 are pads, 16 and 17
internal. ADC1 and ADC2 share a common block (28.7: ADC_CSR, ADC_CCR,
ADC_CDR) and may run as a pair in a dual mode, ADC1 the master; ADC3 has
a block of its own and no partner. The common block is not part of
`ADC_TypeDef`: the device header puts it at its own base, hence
`AdcCommon<n>` beside `Adc<n>`, one state per block whichever number
names it.

**Power is a procedure (28.4.6..28.4.9).** Deep-power-down at reset,
then the regulator (ADVREGEN) and its start-up, then a self-calibration
per input mode - one factor for single-ended inputs, another for
differential ones, seven bits each in ADC_CALFACT - then the enable
handshake (ADEN, ADRDY). The calibration is lost in Deep-power-down and
in Standby, and a saved factor can be written back, but only with the
converter enabled and idle (`set_calibration()`).

**Two groups.** The regular group converts up to sixteen ranks in the
order of ADC_SQR1..4 into one data register with a three-stage FIFO
behind it, and raises the DMA request; the injected group converts up to
four ranks into four registers of its own, preempting a regular
conversion, which resumes after (28.4.19).

**The clock is two roads (28.4.3).** HCLK divided by 1, 2 or 4,
synchronous with the bus - no jitter between a timer's trigger and the
conversion's start - or the kernel clock RCC_CCIPR5.ADCDACSEL selects
(HCLK, SYSCLK, PLL2's R output, the HSE, the HSI or the CSI) through the
common prescaler PRESC (/1 to /256). The field is the DAC's as well.
The converter runs at 1.5 to 75 MHz (DS14258 table 95) and, below that,
at most 125, 100, 75 or 50 MHz at the voltage scales VOS0 to VOS3
(table 21); `init()` checks all three against the clock type's rate and
scale. At the bench boards' 250 MHz HCLK (VOS0) the synchronous /4 gives
62.5 MHz, the default; a clock type at 100 MHz or less runs at VOS3,
where the converter may not exceed 50 MHz. PLL2's R output is a kernel
source where the program's `Clock` type runs it (`PllOutputs`,
[clock.md](clock.md)): its rate is the type's, `AdcCommon::clock()` and
`init()` refuse it (false) where the type does not run it or PLL2 has not
locked (PLL2RDY), and, because the field is the DAC's too, while a DAC
channel runs (ES0565 2.2.31). Measured on PLL2's R at 48 MHz through
PRESC / 1: a VREFINT conversion of 640.5 + 12.5 cycles takes the time 48
MHz gives it to within 0.2 %, and VDDA reads the same as on the
synchronous road (`test_stm32h5_pll` letter e, [clock.md](clock.md)).

**A conversion is sampling plus 12.5 cycles** at 12 bits (TCONV,
28.4.16; 10.5, 8.5, 6.5 at 10, 8, 6 bits). The sampling time is per
channel, 2.5 to 640.5 cycles (SMPRx), with SMPPLUS making 2.5 into 3.5;
channels 0 to 5 are fast, the rest slow, and table 96 gives each kind's
minimum against the source's resistance (61 ns for a slow channel at
47 Ohm and 12 bits, 3.8 cycles at 62.5 MHz, so the 6.5-cycle code). Two
other sampling modes exist: bulb (the sampling starts at the previous
conversion's end) and trigger-controlled (the sampling lasts while the
trigger is high).

**Data handling.** Right or left alignment; four offsets, each
subtracted from (or added to) one channel's result, signed or saturated
(28.4.26); an oversampler that sums 2 to 256 conversions and shifts the
sum right by 0 to 8, rounding to nearest, a sum past 16 bits truncated
without saturation (28.4.29, table 290); three analog watchdogs, the
first with 12-bit thresholds over one channel or all and a filter of up
to eight consecutive detections, the second and third with 8-bit
thresholds over a channel mask (28.4.28).

**The internal sources (table 282).** On ADC1, the temperature sensor's
VSENSE on 16 and VREFINT on 17, woken by ADC_CCR's TSEN and VREFEN; on
ADC2, VBAT/4 on 16 (VBATEN) and VDDCORE on 17, woken by ADC2's own
ADC_OR.OP0; on ADC3, VBAT/4, VDDCORE, VSENSE, VREFINT and the DAC's two
outputs on 14 to 19. Each has its start-up and its minimum sampling time
("What decides correctness" above). ADC1_OR.OP0 is also the switch of
the pad INP0/INN1 (PA0), "for both ADC1 and ADC2", which must be set
whenever channel 0 - or channel 1 differential, whose negative input is
PA0 - is converted (28.6.23). The factory's measurements are raw
conversions at VDDA = VREF+ = 3.3 V: VREFINT_CAL at 30 C (0x08FFF810),
TS_CAL1 at 30 C and TS_CAL2 at 130 C (0x08FFF814, 0x08FFF818), the
"factory words", in the flash's read-only area. A load from that area
faults while the instruction cache caches it; the board clock's default
enables the cache together with an MPU region that excludes the area
([clock.md](clock.md)), with the cache off the words are readable as
well, and `AdcFactory::readable()` answers which holds.

**The pads (DS14258's map, the STM32H562 and H563; DS14540 table 13's
for the STM32H523, the same to the last cell).** PA0 channel 0
(and INN1), PA1 1, PA2 14, PA3 15, PA4 18, PA5 19 (and INN18), PA6 3,
PA7 7 (and INN3), PB0 9 (INN5), PB1 5, PC0 10, PC1 11 (INN10), PC2 12
(INN11), PC3 13 (INN12), PC4 4, PC5 8 (INN4) - on both converters, in
both packages read. Channels 2 and 6 are PF11 and PF12 on ADC1 and PF13
and PF14 on ADC2, which neither the LQFP64 nor the LQFP100 bonds: those
two channels have no pad on the bench parts. The STM32H523's LQFP48
bonds PA0 to PA7, PB0 and PB1 of the list.

**Differential inputs (28.4.7).** A differential channel i converts INPi
against INNi: 2048 x (1 + (VINP - VINN) / VREF+) at 12 bits, both inputs
"biased at VREF+/2" (table 95's common mode: VREF+/2 +- 10 %), so a
differential signal rides on a mid-scale bias, never on ground. The
channel whose INP is that INN pad must then not be converted at all, on
this converter or on the other one that reaches the pad (28.4.7's
caution): PA5 is INN18 and INP19 on ADC1 and ADC2 alike, so channel 18
differential on either converter takes channel 19 from both. The
caution's one exception is the interleaved mode, where master and slave
convert the same channel - differential on both, each converts the
shared INN pad as that channel's negative input. PA4 and PA5 are also
the DAC's outputs: channel 18 differential is PA4 against PA5.

### The errata, and how they are answered (ES0565 Rev 9)

- **2.7.1 and 2.7.2**, the injected queue of contexts (JQDIS = 0): the
  queue is not offered; JQDIS stays at its reset value 1, and a write of
  ADC_JSQR is the whole context.
- **2.7.3**, an unexpected regular conversion after two injected ones in
  a dual interleaved mode: stated on `AdcCommon::dual()`; the workaround
  (injected triggers further apart than an injected conversion) is the
  program's.
- **2.7.4**, ADC_AWDy_OUT (the watchdog's signal to the timers) reset by
  an unguarded channel's conversion: stated on the watchdog verbs; the
  driver routes no AWD_OUT.
- **2.7.5**, JADSTP at the end of an injected sequence lands the data in
  JDR1 when HCLK runs above ten times the ADC clock: `stop()` waits,
  bounded, for JEOS before JADSTP, but only when HCLK runs above ten
  times the ADC clock.
- **2.7.6**, the slave's data shifted in the dual regular simultaneous
  mode with one DMA channel and OVRMOD = 0: `dual()` refuses MDMA (one DMA
  request for both converters' data) in a regular simultaneous mode
  unless both converters overwrite on overrun (OVRMOD = 1; letter `m`
  measures the refusal and the acceptance).
- **2.2.31**, the DAC's output wrong on a kernel clock other than HCLK or
  SYSCLK: ADCDACSEL is shared, and both sides refuse -
  `AdcCommon::clock()` PLL2's R, the HSE, the HSI or the CSI while a DAC
  channel is enabled (letter `a` measures it), stm32h5/dac.hpp's `init()`
  while the field names one of them ([dac.md](dac.md)).

## The silicon's offer, and what this driver takes

| Offer | Taken? | Why |
|---|---|---|
| The synchronous clock (HCLK / 1, 2, 4) | yes, the default (/4) | no jitter on a timer trigger, and 62.5 MHz at 250 MHz HCLK is inside table 95's 75 and table 21's 125 at VOS0 |
| The kernel clock through PRESC | yes | a rate the bus does not give (letter `a` measures the HSI's 32 MHz through PRESC / 1); PLL2's R output where the `Clock` type runs it (`test_stm32h5_pll` letter e measures it at 48 MHz) |
| Deep-power-down and the regulator | yes | `init()` leaves it, `release()` returns to it, the calibration then lost |
| Both calibrations and the factor written back | yes | single-ended always, differential where a channel is; `set_calibration()` for a program that saves the factors across a Standby |
| Per-channel sampling time, SMPPLUS | yes | the sampling time is the source impedance's question (table 96), so a channel each |
| Bulb sampling, trigger-controlled sampling on a hardware trigger | in the configuration | `AdcConfig.sampling`; not bench-verified |
| Trigger-controlled sampling on the software trigger (CFGR2.SWTRIG) | no | its sampling window is SWTRIG set then cleared, a verb no program here needs; `adc_config_valid()` refuses the combination rather than accept a converter that never converts |
| The regular group's sixteen ranks | yes | `sequence()`; `select()` is its one-rank case |
| The injected group | yes | `injected_sequence()`, JADSTART or a hardware trigger; JAUTO in the configuration |
| The injected queue of contexts | no | ES0565 2.7.1 and 2.7.2, and no user |
| Single, continuous, discontinuous | yes | the configuration's |
| The hardware triggers of table 282 | yes | `AdcTrigger`, `AdcInjectedTrigger` (each group's reserved codes refused), PLAY's only where the part has PLAY |
| The three-stage data FIFO, OVRMOD | yes | the FIFO by default; OVRMOD for a reader that wants the last datum, and for 2.7.6 |
| AUTDLY | in the configuration | a slow reader pacing the converter with no overrun; not bench-verified |
| The DMA request, one-shot and circular | yes | circular into a GPDMA ring (`claim_stream()`); the ring costs two interrupts a lap, none a sample |
| Four offsets, signed or saturated | yes | `offset()` |
| Three watchdogs, AWD1's filter | yes | `watchdog1()`, `watchdog2()`, `watchdog3()`, live thresholds |
| AWDx_OUT to the timers | no | the timer's side of it (ETR) is born with its first user |
| The oversampler | yes | the arithmetic refuses a truncating ratio and shift; `result_steps()` is the full scale |
| The dual modes, MDMA | yes | `AdcCommon::dual()`; the regular simultaneous mode measured |
| Gain compensation, LFTRIG | not on this part | the device header names CFGR2.GCOMP and LFTRIG; RM0481 28.6.5 marks both reserved and table 279 says "Gain compensation -" |

## The cost

The per-conversion verbs are stores and loads: `start()` one store of
ADC_CR, `result()` one load of ADC_DR. `read()` loads ADC_CR and the
kept configuration (the converter enabled and software-triggered),
stores the start, then polls EOC - in the release build each poll is a
call to the out-of-line `ready()` - and loads the result; the poll is the
conversion: 653 ADC cycles at 640.5 cycles of sampling took 2633 to 2647
core cycles at 62.5 MHz, 2612 the conversion and the rest the trigger
latency and the poll (letter `a`).

A stream costs the CPU nothing a sample. The receive ring's channel
interrupts at the half and at the end of the ring - two interrupts a lap
of 512 samples - and its vector is a load of the engine's armed flags, a
load of GPDMA_CxSR, a store into CxFCR and the lap count's increment, no
call on the normal path (read in the release disassembly,
`GPDMA1_Channel1_IRQHandler`): 23.5 to 23.6 cycles an interrupt measured
with the suite's own tally around it (two DWT loads and two counters),
0.09 cycles a sample; under fourteen copy engines 30.8 to 32.3 cycles an
interrupt, the same two interrupts a lap (letters `i` and `j`).

The fastest conversion is 2.5 + 12.5 = 15 ADC cycles on a fast channel at
12 bits, so its rate is the ADC clock's over 15, and the clock depends on
the road. On the synchronous road, the default, HCLK / 4 gives 62.5 MHz at
250 MHz (HCLK / 2 is 125 MHz, refused): 4.17 Msps. On the kernel road the
HSI gives 64 MHz at most under an `hsi` clock type (4.27 Msps), and PLL2's R
output at 75 MHz - a `Clock` type asking for it, PRESC / 1 - gives table
95's ceiling, 5.00 Msps; neither was measured. The table's note 4 scopes
its rates to BGA packages; the bench chips are all LQFP. The
stream is measured at 500 ksps, the pace letter `i` chose: each 2 us
period gives the DAC 1.5 us after its update before the conversion
starts, and every sample was read at the level played - a choice of the
test, not a limit of the converter.

## Types and verbs

### The reserve's facts (`stm32h5/device_tables.hpp`)

`analog_known` (RM0481's classes), `adc_present(n)`, `adc_base(n)`,
`adc_common_base(n)`, `adc_clock_mask(n)`, `adc_irq(n)`,
`gpdma_adc_request(n)` (0, 1 and 142), `adc_in_pair(n)`,
`play_triggers`, `adc_pad_map_read` with `adc_pads` and its lookups
(`adc_pad_channel()`, `adc_pad_negative_of()`,
`adc_channel_differential()`), `AdcInput` (`vrefint`, `temperature`,
`vbat`, `vddcore`, and `dac1_out1`, `dac1_out2` on ADC3) with
`adc_input_channel(n, input)`, and `dac_base()`.

### Vocabulary

`AdcRes`, `AdcSampleTime`, `AdcClockMode`, `AdcPresc`,
`AdcKernelClock`, `AdcTrigger`, `AdcInjectedTrigger`, `AdcEdge`,
`AdcDma`, `AdcSampling`, `AdcOversampling`, `AdcFlag`, `AdcDual`,
`AdcDualDma`; the two configuration structures, every field with its
default:

- `AdcClockConfig`: `mode` (`hclk_div4`), and on the kernel road
  `source` (`hclk`) and `prescaler` (`div4`).
- `AdcConfig`: `resolution` (12 bits), `left_aligned` (false),
  `continuous` (false), `discontinuous` (0, off; 1..8 ranks a trigger),
  `auto_delay` (false), `overrun_overwrite` (false: the FIFO keeps the
  oldest data), `trigger` and `edge` (`none`: the software trigger),
  `dma` (`off`), `sample` (24.5 cycles on every channel), `sample_plus`
  (false), `sampling` (`normal`), `oversample` and `oversample_injected`
  (false), `ratio` (x2), `shift` (0), `triggered_oversampling` and
  `resumed_oversampling` (false), `injected_auto` and
  `injected_discontinuous` (false), `differential` (0: a bit per channel
  in differential mode).

The arithmetic: `adc_sample_steps()`, `adc_sar_half_cycles()`,
`adc_sample_half_cycles()`, `adc_clock_hz<Clock>()`,
`adc_scale_max_hz()`, `adc_clock_valid<Clock>()`,
`adc_trigger_code_valid()`, `adc_injected_trigger_code_valid()`,
`adc_config_valid()`, `adc_result_max()`, `adc_result_steps()`,
`adc_conversion_half_cycles()`; and `AdcFactory` (the three factory
words, `readable()`, `plausible()` - VREFINT_CAL inside the band table
26's VREFINT gives at 3.3 V, TS_CAL2 above TS_CAL1).

### The common block: `AdcCommon<n>`

`clock(clock, cfg)` (refused while a converter of the block is enabled,
and on PLL2's R, the HSE, the HSI or the CSI while a DAC channel is),
`adc_hz()`,
`runs(cfg)`, `dac_running()`, `internal(input, on)` and its readback,
`dual(mode, dma, circular, delay)`, `status()`, `data()`,
`data_address()`, `all_disabled()`. `clock()` and `internal()` open the
block's gate where it is closed. Setup verbs, called from main or from
one active object's handler (an active object is a brio task the kernel
serves one event at a time, so two of its handlers never overlap).

### The converter: `Adc<n>`

- **Setup** (wait bounded, mask nothing): `init(clock, cfg, clock_cfg)`,
  `release()`, `regulator_on(clock)`, `power_down()`,
  `calibrate(differential)`, `enable()`, `disable()`, `configure(cfg)`,
  `set_calibration(single, differential)`, `sample_time(ch, s)`, the
  watchdogs, `offset()`/`offset_off()`, `injected_sequence()`,
  `claim_stream<Engine>(ring, priority)`, `restart_stream<Engine>()`.
- **Selection**: `select(input)` (void, the form the sampler calls),
  `select_sync(input)` (the same, answering whether it took),
  `select_channel(ch)`, `sequence(order, count)`; a running regular group
  is stopped and restarted around the write.
- **Per conversion** (one access, any context): `start()`,
  `start_injected()`, `result()`, `injected_result(k)`, `ready()`,
  `sequence_done()`, `injected_done()`, `overrun()`, `flags()`,
  `clear_flags()`, `selected()`, and `isr()`, the body of the converter's
  vector (the armed flags cleared and returned; ADC_DR left to the
  handler, whose read clears EOC). `watchdog_thresholds()` is one store
  for watchdogs 2 and 3 and a read-modify-write of ADC_TR1 for watchdog
  1, which keeps its filter: from a handler too, while `watchdog1()` does
  not run in another context.
- **Polled**: `read()` (one conversion, 0 on a time-out),
  `read_settled(count)` (`count` conversions, the last returned: the
  earlier ones let a source that a change of channel disturbed settle),
  `stop()`.
- **Arithmetic**: `result_steps()`, `sample_steps()`,
  `conversion_half_cycles(ch)`, `vdda_mv(vrefint_data)`,
  `temperature_centi_c(ts_data, vdda_mv)`.
- **Inputs**: `input_code()` (constexpr; an internal source the converter
  does not see fails at compile time in a constant use, the sampler's
  list included), `claim()`.

## How to use it

### A sequence, by hand

An excerpt (ADC1 initialized as in the smallest use): three channels
converted in the order given, one start. A pad keeps its reset state,
analog, until a program changes it; the claims say so for the reader.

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

### The die's temperature

An excerpt (ADC1 initialized as in the smallest use, at 640.5 cycles of
sampling: 10.2 us, past the sensor's 9 us minimum):

```cpp
bool die_temperature(int32_t& centi_c) {
    using Adc = brio::Adc<1>;
    using Common = brio::AdcCommon<1>;
    // false only for a source no converter of the block sees
    (void)Common::internal(brio::AdcInput::temperature, true);
    if (!brio::delay_us(clock, 26)) {                  // the sensor's start-up, 25.2 us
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

An excerpt: channel 18 as PA4 against PA5. The channel goes in
`AdcConfig.differential` (ADC_DIFSEL, written while the converter is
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

While channel 18 is differential on either converter, channel 19 (PA5,
its INN) is refused by `sequence()`, `select()` and
`injected_sequence()` on both - the verbs read their own converter's
DIFSEL and their partner's, one load each. The other order is judged
too: `init()` and `configure()` refuse to make channel 18 differential
while a sequence verb has left channel 19 in either converter's regular
or injected group: a partner that holds it is moved off PA5 first -
`Adc<2>::select_channel(18)`, PA4, for instance, which is nobody's
negative input. A refusal writes nothing. A DIFSEL bit stays from the
`init()` or `configure()` that wrote it to the next one or to
`release()`, which clears DIFSEL and both sequences, so a converter
merely disabled still takes PA5 from its partner. What the verbs never
wrote is not judged: out of reset, and after `release()`, each group's
rank 1 names channel 0 (PA0, INN1), and judging that would refuse
channel 1 differential beside a converter whose sequences no program has
set - `init()` enables before any verb can set them. A group started before a verb
named its channels converts PA0 ("Not covered yet"). The reference
manual names no sampling time for the INN pad's channel, and the driver
writes none.

### A stream into a ring, paced by a timer

The converter's regular data into a GPDMA receive ring, one conversion
a falling edge of TIM2's OC2. A ring here is a buffer the channel fills
for ever, lap after lap, and `HardwareRing` the consumer's view of it
([dma.md](dma.md) defines the engines, their `service()` and their
flags). An excerpt: `clock` the board's clock tag, TIM2 configured to
run - letter `i` of the suite has it whole:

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

`claim_stream()` claims GPDMA1's channel 1 for adc1's request for the
whole image (util/dma_owner.hpp), binds the ring at `high` and sets the
converter's DMA in circular mode. An overrun - the GPDMA not serving a
request before the FIFO's three stages fill - stops the requests
(28.4.26): the program notices it by polling `overrun()` - or enables
`AdcFlag::overrun` with `interrupts()` and the converter's line with
`brio::Nvic::enable(Adc::irq())`, and binds the converter's vector, whose
body is `isr()` - then calls `restart_stream<Ring>()`, which restarts the
ring at its first element, and clears its view with `View::clear()`.
Nothing converted before the recovery reaches the restarted ring, and the
stream goes on from the next trigger in order (letter `n`, "Bench
findings").

## Bench findings

Run on both boards (the STM32H562RGT6 and the STM32H562VGT6): the
letters of `z` but `n` ten times on each (59 verdicts, all passing),
letter `j` ten more on each (20 runs of the contention letter a board),
letter `n` three times on the STM32H562RGT6; and `z` as it stands, with
letters `n` and `o` in it, ten times more on each board, every run green.
Figures are from these runs; where the two boards differ both are given,
the RGT6's first. Every bound a verdict uses is derived in the suite,
beside the verdict.

- **The calibration takes some 130 ADC cycles.** A calibration, of
  either mode, took 125 to 128 ADC cycles at 62.5 MHz, and a single-ended
  one 119 to 120 at 32 MHz on the HSI kernel clock - the same count at
  both rates within a tenth, so it is timed by the ADC clock. DS14258
  table 95 prints tOFF_CAL as 1335 with no unit and no limits; read as ADC
  cycles, that is ten times what was measured. The factors: 0x3C both
  modes on the RGT6, 0x48..0x49 on the VGT6; the calibration bound in the
  driver (`calibrate()`'s spins) is sized for the data sheet's figure at
  the 1.5 MHz floor.
- **The two clock roads, timed.** One conversion of 653 ADC cycles
  (640.5 of sampling) took 2633 to 2647 core cycles at HCLK / 4 and 5135
  to 5152 on the HSI through PRESC / 1: 4 and 7.8 core cycles an ADC
  cycle, plus the trigger latency and the poll (letter `a`). With ADC1
  running on HCLK / 4, ADC2's `init()` on the kernel road at the same
  62.5 MHz was refused; with a DAC channel enabled, `clock()` refused the
  HSI kernel road and ADCDACSEL stayed on HCLK.
- **The regulator.** `init()` waits 10 us, the data sheet's maximum;
  the vendor's library waits 20 (LL_ADC_DELAY_INTERNAL_REGUL_STAB_US).
  The calibration and the enable succeeded after 10 us on every run.
- **The internal channels** (letter `b`): VDDA through VREFINT 3298 to
  3302 mV and 3307 mV; the junction 28.0 to 28.8 C and 26.7 to 27.1 C;
  VDDCORE at VOS0 1358 to 1362 and 1356 to 1364 mV (table 20's
  1.30..1.40 V); VBAT 3244 to 3248 and 3296 to 3300 mV (printed, not
  judged: the batteries' sockets are the boards').
- **The injected group and the reference** (letter `h`, ADC1 converting
  continuously at 640.5 cycles of sampling): an injected sequence over the
  running regular group put VREFINT in JDR1 (1508..1509 and 1514..1515)
  and PA4 in JDR2 (998..1000 for the DAC's 1000), and the regular group
  resumed. VREFINT converted by both groups under the same conditions
  agreed within 2 counts, with the DAC off and with its two channels on.
  But the DAC moved the reference on the VGT6 alone: VREFINT read
  1506..1507 with the DAC off and 1515..1517 with it on, VREF+ through
  `vdda_mv()` 3307..3309 against 3287..3289 mV; on the RGT6 both states
  read the same (1507..1510, 3298..3304 mV). The 100-pin board feeds
  VREF+ from VDDA through 47 Ohm, and each enabled DAC channel draws
  about 170 uA from VREF+ (DS14258 table 98's IDDV(DAC), typical): 2 x
  170 uA x 47 Ohm is 16 mV, beside the 20 mV measured; the LQFP64 bonds
  VREF+ to VDDA inside the package, with no resistor between. A VREF+
  measured with the DAC off is therefore 0.6 % high for conversions taken
  with it on, on that board.
- **The loop through the pads is a few LSB, not the bound's 46**
  (letter `c`): the DAC's code read back by the ADC through PA4 and PA5,
  buffered over codes 300..3800, at most 3 LSB off on both STM32H562 boards;
  unbuffered, codes 64..4032 sampled 640.5 cycles, at most 5 and 4. The
  bound - 46 LSB buffered, 32 unbuffered - is DS14258 table 99's DAC
  worst case plus table 97's ADC worst case plus five standard
  deviations of the ADC's noise (and, unbuffered, the pad's leakage
  through the DAC's output impedance); table 97's figures are
  characterized on BGA packages, which the suite's bounds borrow for
  these LQFP parts.
- **The differential input** (letter `d`): channel 18 as PA4 against
  PA5, DAC channel 0 at 2048 + d and channel 1 at 2048 - d, read
  2048 + d within 2 LSB from d = -1000 to +1000; channel 19, whose pad is
  INN18, refused on ADC1 while 18 is differential, and on ADC2 by every
  sequence verb, ADC1 enabled or disabled, until ADC1's `release()`;
  ADC1's channel 18 refused differential by `init()` and `configure()`
  while ADC2's regular or injected group held 19, and by `configure()`
  while ADC1's own sequence held it, DIFSEL left as it was.
- **The oversampler** (letter `e`): 64 plain conversions of a still
  level spread over 1 or 2 LSB; sixteen summed read 31974..31985, 0 to 4
  counts under sixteen times the plain mean, spread 9 to 18 counts of
  65536; x16 shifted by 4 and x256 by 8 gave the plain mean within 1,
  spread 0 or 1.
- **The offsets and the watchdogs** (letters `f`, `g`): a negative offset
  of 2048 reads 1000 as -1048..-1050 and 3000 as 949..951; saturated
  reads 0, positive and saturated 4095; AWD1's filter of 4 raised its
  flag on the fourth out-of-window conversion counted from one inside,
  on every run.
- **The stream** (letter `i`): 16384 samples at 500 ksps, every one the
  ramp's next level, none off a level, no overrun; 32 ring laps, 64 ring
  interrupts; the same in the DAC's double-data mode.
- **Under contention** (letter `j`): the same stream with fourteen copy
  engines - every other channel of both GPDMA controllers, 2-Kbyte blocks
  back to back at `low_weight_low`, 7402 to 7407 blocks (some 15
  Mbytes) during the 32.8 ms - whole on all 40 runs, two ring interrupts
  a lap; each engine's last block was exact and no transfer error was
  counted, and the blocks cleared the floor of 4600 the suite derives
  from the copy engine's slowest measured rate. With the priorities
  reversed - the ring and the DAC's player at `low_weight_low`, the
  copies at `high` (printed, not judged) - the ring received no sample in
  39 of the 40 runs and one sample in the other, before the run's time
  limit of 26 ms (twice the 8.2 ms its 4096 samples take, plus 10 ms),
  and OVR was set; the player completed no lap and the DAC raised its
  underrun flag. The stream set up again after it was whole every time
  (judged). The priority is chosen per peripheral, at `claim_stream()`
  ([dma.md](dma.md), "The priority rule here").
- **The overrun's recovery** (letter `n`, three runs on the
  STM32H562RGT6): letter `i`'s stream, its ring channel suspended for
  100 us - 50 conversions against the three-stage FIFO - raised OVR every
  time; `restart_stream<Ring>()` then `View::clear()`, with TIM2 stopped
  so that no conversion could follow, answered true and left OVR clear,
  and the restarted ring held no element before the first trigger after
  it, both with the channel running again at the recovery and with it
  still suspended. So no conversion from before the recovery reaches the
  new ring - with OVRMOD = 0 the FIFO keeps its three (28.4.26), and
  ADSTP's flush of them is not stated in the chapter; the measurement is
  the evidence. The 4096 samples from the restart's first were the
  ramp's levels in order, none off a level, no overrun or transfer error.
  As a program runs it, TIM2 running across the recovery, the same in
  both cases: OVR clear after `restart_stream()` and the 4096 samples
  from the restart's first in order - ten runs of `z` on each board, all
  four cases each run.
- **A one-shot DMA block** (letter `o`, DMACFG = 0, the receive engine's
  one-shot shape): 1000 samples filled the block once in 1000 trigger
  periods, each the ramp's next level, one vector entry, the channel
  stopped by itself; for 500 triggers after it no request and no overrun
  (28.4.26), OVR clear and nothing written past the block - ten runs on
  each board.
- **The dual regular simultaneous mode** (letter `m`): one start on the
  master converted both, ADC_CDR holding PA4's 1099..1102 low and PA5's
  2897..2899 high for 1100 and 2900; `dual()` refused MDMA with ADC2 at
  OVRMOD = 0 and accepted it with both at 1 (ES0565 2.7.6).
- **The vendor's library as an oracle.** Its enable sets ADEN again
  while ADRDY is clear, as `enable()` does (28.4.9's four cycles); its
  calibration is the same procedure. Its channel configuration, for a
  differential channel, also writes the sampling time of the channel
  numbered one above - the convention of the STM32 converters where INNi
  is INP(i+1) - while on this part INN1 is PA0 (channel 0), INN3 PA7
  (channel 7), INN4 PC5 (channel 8): the driver does not follow it, and
  letter `d`'s channel 18, whose INN is channel 19's pad, is the one case
  the two agree on.

## Not covered yet

Driver gaps, each with its reason:

- **The H503 and the H5Ex/H5Fx**: their manuals were not read; every type
  here is refused there by name (`neg/adc_manual_unread.cpp`).
- **The pad map of the H533, H543/H553 and H573**: their data sheets
  were not read; `AnalogIn` takes the channel from the caller there.
- **The injected queue of contexts**: declined (ES0565 2.7.1, 2.7.2, no
  user).
- **Trigger-controlled sampling on the software trigger (SWTRIG)**:
  refused by `adc_config_valid()`; born with its first user.
- **The reset sequence under 28.4.7's caution**: a group started before
  a sequence verb named its channels converts channel 0 (PA0, INN1), the
  reset value of rank 1, unjudged - the program's to keep off while
  channel 1 is differential on either converter. Judging the registers
  instead of what the verbs wrote would refuse channel 1 differential
  beside every converter `init()` has just brought up.
- **AWDx_OUT to a timer's ETR**: born with its first user, on the
  timer's side.
- **A threshold watcher and a multi-consumer arbiter in util/**: the
  design page's "What is deliberately not here".

Implemented, not bench-verified - each with what would measure it:

- **ADC3 (the H543/H553)**: compiled on both headers; a board with one.
- **Bulb and trigger-controlled sampling, AUTDLY, discontinuous mode,
  JAUTO, triggered and resumed oversampling**: a letter each, a timer
  trigger and a count of the conversions.
- **The injected group on a hardware trigger**: a timer's TRGO on
  JEXTSEL.
- **The dual modes other than regular simultaneous, and MDMA's data**:
  a stream of ADC_CDR into a word ring.
- **Channel 0 and ADC1_OR.OP0**: PA0 is free on both STM32H562 boards; a
  level on it (a wire from a driven pad, or a jumper from PA4).
- **The sampler over this converter** (util/analog_sampler.hpp, one
  interrupt a result) and `select()`'s stop and restart under a hardware
  pace: the sampler in a kernel, as the AVR's and the G0's suites run it.
- **The stream at this driver's ceiling** (4.17 Msps at 62.5 MHz on a
  fast channel, 5.00 on PLL2's R at 75 MHz): a source that changes faster
  than the DAC's 1 Msps.
- **The ring vector's cost under contention moving with the image's
  layout**: 30.8 to 32.3 cycles an interrupt in this image, 30.1 to 31.4
  in one that differed in unrelated code; unexplained, as is the
  player's larger move ([dac.md](dac.md)). Letter `j` reads the
  instruction cache's monitors across its window: in the image these
  runs used, 227 to 230 misses against some 4.8 million hits on both
  boards, the ring's vector at 34 to 36 cycles an entry by the suite's
  tally; the same reading in an image whose figure moves would test
  whether the vector's lines are evicted between laps.
