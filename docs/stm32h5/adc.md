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
differential channel. The sampler of [design/analog.md](../design/analog.md),
which walks a list of inputs and publishes each result as an event, runs
over `Adc<n>` as over every target's converter.

The smallest use, a pad read in millivolts against the supply measured
through the internal reference (a complete function; it assumes the
board's clock is initialized with the instruction cache on - the default,
which makes the factory words readable - and SysTick counting,
`Ticker::init(clock)`):

```cpp
#include "board.hpp"
#include "stm32h5/adc.hpp"
#include "util/analog.hpp"

constexpr board::Clock clock;
using Sense = brio::AnalogIn<brio::Pin<'A', 1>>;   // DS14258: PA1 is ADC12_INP1, channel 1

bool measure(uint16_t& mv) {
    using Adc = brio::Adc<1>;
    (void)brio::AdcCommon<1>::internal(brio::AdcInput::vrefint, true);   // VREFINT's buffer on
    // 640.5 cycles of sampling (10.2 us): past VREFINT's 4.3 us minimum
    if (!Adc::init(clock, {.sample = brio::AdcSampleTime::c640_5})) {
        return false;                                  // a step of the bring-up failed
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
configuration, each step bounded and checked; `init()` answering false is
a converter not ready, and the program acts on it. Every register has a
state it may be written in, and the silicon does not protect itself
(RM0481 28.4.10): the driver checks the state and refuses. The pad's
channel comes from the data sheet's map on the STM32H562 and H563, and
a different number is a compile error. And a reading is in volts only
once the reference is known: on both bench boards VREF+ is VDDA, and
`vdda_mv()` measures it.

## Documents of record

RM0481 Rev 6 ch. 28 (28.4 the functional description, 28.6 and 28.7 the
registers), with table 282 (the interconnection: internal channels and
triggers), 11.8.20/11.8.27 (the gates and resets) and 11.8.44
(RCC_CCIPR5.ADCDACSEL); table 142 of ch. 16 for the DMA requests. DS14258
Rev 6: the pinout table's "additional functions" column (the pad map),
table 21 (the kernel clock's ceiling per voltage scale), table 26 and 27
(VREFINT and VREFINT_CAL's address), table 95 (fADC 1.5..75 MHz, the
regulator's 10 us, tOFF_CAL, the trigger latencies, RAIN), table 96 (the
minimum sampling times), table 97 (the accuracy the suite's bounds come
from), tables 100 and 101 (the temperature sensor and TS_CAL1/TS_CAL2),
table 103 and 104 (VDDCORE and VBAT). Errata: ES0565 Rev 9, 2.7.1 to
2.7.6 and the system's 2.2.31, on the bench chips' revision X. The
vendor's library, read as the oracle of the sequences:
STM32CubeH5's `stm32h5xx_hal_adc.c`, `stm32h5xx_hal_adc_ex.c` and
`stm32h5xx_ll_adc.h`, as WeAct's examples carry them. Driver:
`stm32h5/adc.hpp`; the reference vocabulary is `stm32h5/vref.hpp`'s
([vref.md](vref.md)); the per-part facts come from
`stm32h5/device_tables.hpp` (the reserve: the table of what each part
has). Bench suite: `test_stm32h5_analog` (13 letters, 54 verdicts, no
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
The converter runs at 1.5 to 75 MHz (DS14258 table 95); at this
stratum's 250 MHz HCLK the synchronous /4 gives 62.5 MHz, the default.

**A conversion is sampling plus 12.5 cycles** at 12 bits (TCONV,
28.4.16; 10.5, 8.5, 6.5 at 10, 8, 6 bits). The sampling time is per
channel, 2.5 to 640.5 cycles (SMPRx), with SMPPLUS making 2.5 into 3.5;
channels 0 to 5 are fast, the rest slow, and table 96 gives each kind's
minimum against the source's resistance (61 ns for a slow channel at
47 Ohm and 12 bits: 6.5 cycles at 62.5 MHz). Two other sampling modes
exist: bulb (the sampling starts at the previous conversion's end) and
trigger-controlled (the sampling lasts while the trigger is high).

**Data handling.** Right or left alignment; four offsets, each
subtracted from (or added to) one channel's result, signed or saturated
(28.4.26); an oversampler that sums 2 to 256 conversions and shifts the
sum right by 0 to 8, a sum past 16 bits truncated without saturation
(28.4.29, table 290); three analog watchdogs, the first with 12-bit
thresholds over one channel or all and a filter of up to eight
consecutive detections, the second and third with 8-bit thresholds over a
channel mask (28.4.28).

**The internal sources (table 282).** On ADC1, the temperature sensor's
VSENSE on 16 and VREFINT on 17, woken by ADC_CCR's TSEN and VREFEN; on
ADC2, VBAT/4 on 16 (VBATEN) and VDDCORE on 17, woken by ADC2's own
ADC_OR.OP0; on ADC3, VBAT/4, VDDCORE, VSENSE, VREFINT and the DAC's two
outputs on 14 to 19. ADC1_OR.OP0 is also the switch of the pad INP0/INN1
(PA0), "for both ADC1 and ADC2", which must be set whenever channel 0 -
or channel 1 differential, whose negative input is PA0 - is converted
(28.6.23). The factory's measurements are raw conversions at
VDDA = VREF+ = 3.3 V: VREFINT_CAL at 30 C (0x08FFF810), TS_CAL1 at 30 C
and TS_CAL2 at 130 C (0x08FFF814, 0x08FFF818), in the flash's read-only
area, which the instruction cache must not cache
([clock.md](clock.md)).

**The pads (DS14258's map, the STM32H562 and H563).** PA0 channel 0
(and INN1), PA1 1, PA2 14, PA3 15, PA4 18, PA5 19 (and INN18), PA6 3,
PA7 7 (and INN3), PB0 9 (INN5), PB1 5, PC0 10, PC1 11 (INN10), PC2 12
(INN11), PC3 13 (INN12), PC4 4, PC5 8 (INN4) - on both converters, both
packages read; PF11 and PF12 (channels 2 and 6, ADC1's) and PF13 and PF14
(the same channels, ADC2's) on neither package read. A differential
channel i converts INPi against INNi, and the channel whose INP is that
INN pad must then not be converted at all (28.4.7's caution). PA4 and
PA5 are also the DAC's outputs: channel 18 differential is PA4 against
PA5.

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
  bounded, for JEOS before JADSTP, in exactly that ratio.
- **2.7.6**, the slave's data shifted in the dual regular simultaneous
  mode with one DMA channel and OVRMOD = 0: `dual()` refuses MDMA in a
  regular simultaneous mode unless both converters overwrite on overrun
  (letter `m` measures the refusal and the acceptance).
- **2.2.31**, the DAC's output wrong on a kernel clock other than HCLK or
  SYSCLK: ADCDACSEL is shared, so a program with the DAC running keeps
  the ADC's kernel road on those two (stm32h5/dac.hpp's `init()` refuses
  otherwise, [dac.md](dac.md)).

## The silicon's offer, and what this driver takes

| Offer | Taken? | Why |
|---|---|---|
| The synchronous clock (HCLK / 1, 2, 4) | yes, the default (/4) | no jitter on a timer trigger, and 62.5 MHz at 250 MHz HCLK is inside table 95's 75 |
| The kernel clock through PRESC | yes | a rate the bus does not give (letter `a` measures the HSI's 32 MHz through PRESC / 1); PLL2's R output refused: this stratum's clock never starts PLL2 |
| Deep-power-down and the regulator | yes | `init()` leaves it, `release()` returns to it, the calibration then lost |
| Both calibrations and the factor written back | yes | single-ended always, differential where a channel is; `set_calibration()` for a program that saves the factors across a Standby |
| Per-channel sampling time, SMPPLUS | yes | the sampling time is the source impedance's question (table 96), so a channel each |
| Bulb and trigger-controlled sampling | in the configuration | `AdcConfig.sampling`; not bench-verified |
| The regular group's sixteen ranks | yes | `sequence()`; `select()` is its one-rank case |
| The injected group | yes | `injected_sequence()`, JADSTART or a hardware trigger; JAUTO in the configuration |
| The injected queue of contexts | no | ES0565 2.7.1 and 2.7.2, and no user |
| Single, continuous, discontinuous | yes | the configuration's |
| The hardware triggers of table 282 | yes | `AdcTrigger`, `AdcInjectedTrigger`, PLAY's only where the part has PLAY |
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
ADC_CR, `result()` one load of ADC_DR, `read()` a start, a poll of
ADC_ISR and a load (the poll is the conversion: 653 ADC cycles at
640.5 cycles of sampling took 2648 core cycles at 62.5 MHz, 2612 the
conversion and 36 the trigger latency and the poll, letter `a`).

A stream costs the CPU nothing a sample. The receive ring's channel
interrupts at the half and at the end of the ring - two entries a lap of
512 samples - and its vector is a load of the engine's armed flags, a
load of GPDMA_CxSR, a store into CxFCR and the lap count's increment, no
call on the normal path (read in the release disassembly,
`GPDMA1_Channel1_IRQHandler`): 23 cycles an entry measured with the
suite's own tally around it (two DWT loads and two counters), 0.09
cycles a sample at 500 ksps; under fourteen copy engines 30 to 31 cycles
an entry, the same two entries a lap (letters `i` and `j`). The
converter's ceiling is 5 Msps on a fast channel at 12 bits (table 95);
the stream is measured at 500 ksps, the rate the DAC's ramp can be
played and read back sample by sample.

## Types and verbs

### The reserve's facts (`stm32h5/device_tables.hpp`)

`analog_known` (RM0481's classes), `adc_present(n)`, `adc_base(n)`,
`adc_common_base(n)`, `adc_clock_mask(n)`, `adc_irq(n)`,
`gpdma_adc_request(n)` (0, 1 and 142), `adc_in_pair(n)`,
`play_triggers`, `adc_pad_map_read` with `adc_pads` and its lookups
(`adc_pad_channel()`, `adc_pad_negative_of()`,
`adc_channel_differential()`), and `AdcInput` with
`adc_input_channel(n, input)`.

### Vocabulary

`AdcRes`, `AdcSampleTime`, `AdcClockMode`, `AdcPresc`,
`AdcKernelClock`, `AdcClockConfig`, `AdcTrigger`, `AdcInjectedTrigger`,
`AdcEdge`, `AdcDma`, `AdcSampling`, `AdcOversampling`, `AdcFlag`,
`AdcConfig`, `AdcDual`, `AdcDualDma`; the arithmetic
`adc_sample_steps()`, `adc_sar_half_cycles()`,
`adc_sample_half_cycles()`, `adc_clock_hz<Clock>()`,
`adc_clock_valid<Clock>()`, `adc_config_valid()`, `adc_result_max()`,
`adc_result_steps()`, `adc_conversion_half_cycles()`; and
`AdcFactory` (the three factory words, `readable()`, `plausible()`).

### The common block: `AdcCommon<n>`

`clock(clock, cfg)` (refused while a converter of the block is enabled),
`adc_hz()`, `internal(input, on)` and its readback, `dual(mode, dma,
circular, delay)`, `status()`, `data()`, `data_address()`,
`all_disabled()`. `clock()` and `internal()` open the block's gate where
it is closed. Setup verbs, main context or one active object's handler.

### The converter: `Adc<n>`

- **Setup** (wait bounded, mask nothing): `init(clock, cfg, clock_cfg)`,
  `release()`, `regulator_on(clock)`, `power_down()`,
  `calibrate(differential)`, `enable()`, `disable()`, `configure(cfg)`,
  `set_calibration(single, differential)`, `sample_time(ch, s)`, the
  watchdogs, `offset()`/`offset_off()`, `injected_sequence()`,
  `claim_stream<Engine>(ring, priority)`, `restart_stream<Engine>()`.
- **Selection**: `select(input)` (the sampler's, void), `select_sync()`,
  `select_channel(ch)`, `sequence(order, count)`; a running regular group
  is stopped and restarted around the write.
- **Per conversion** (one access, any context): `start()`,
  `start_injected()`, `result()`, `injected_result(k)`, `ready()`,
  `sequence_done()`, `injected_done()`, `overrun()`, `flags()`,
  `clear_flags()`, `selected()`, `watchdog_thresholds()`, and `isr()`,
  the body of the converter's vector (the armed flags cleared and
  returned; ADC_DR left to the handler, whose read clears EOC).
- **Polled**: `read()`, `read_settled(count)`, `stop()`.
- **Arithmetic**: `result_steps()`, `sample_steps()`,
  `conversion_half_cycles(ch)`, `vdda_mv(vrefint_data)`,
  `temperature_centi_c(ts_data, vdda_mv)`.
- **Inputs**: `input_code()` (constexpr; an internal source the converter
  does not see fails at compile time in a constant use, the sampler's
  list included), `claim()`.

## How to use it

### A sequence, by hand

An excerpt (ADC1 initialized as in the smallest use): three channels
converted in the order given, one start.

```cpp
const uint8_t order[3] = {1, 18, 17};                  // PA1, PA4, VREFINT
if (brio::Adc<1>::sequence(order, 3)) {
    brio::Adc<1>::start();
    for (uint16_t& v : values) {                       // uint16_t values[3]
        while (!brio::Adc<1>::ready()) { }
        v = brio::Adc<1>::result();                    // EOC cleared by the read
    }
}
```

### A stream into a ring, paced by a timer

The converter's regular data into a GPDMA receive ring, one conversion
a falling edge of TIM2's OC2 (an excerpt: `clock` the board's clock task,
TIM2 configured to run - letter `i` of the suite has it whole):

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
    return Adc::select_channel(18) && Adc::claim_stream<Ring>(samples) && Ring::start() &&
           (Adc::start(), true);                       // waits for the timer's edges
}
// the channel's vector: on Ring::service()'s flag_complete, Ring::complete()
// the consumer: View::read_span(), then View::consume(n)
```

`claim_stream()` claims GPDMA1's channel 1 for adc1's request for the
whole image (util/dma_owner.hpp), binds the ring at `high` and sets the
converter's DMA in circular mode. An overrun - the GPDMA not serving a
request before the FIFO's three stages fill - stops the requests
(28.4.26); `restart_stream<Ring>()` is the recovery.

## Bench findings

Run on both boards (the STM32H562RGT6 and the STM32H562VGT6) with the
final image: `z` ten times on each (`ALL: 54 pass, 0 fail`), letter `j`
ten more on each (20 runs of the contention letter a board). Figures are
from these runs; where the two boards differ both are given.

- **The calibration is ten times shorter than the data sheet's
  figure.** A calibration, of either mode, took 125 to 133 ADC cycles at
  62.5 MHz, and a single-ended one 119 to 120 at 32 MHz on the HSI kernel
  clock - the same count at both rates within a tenth, so it is timed by
  the ADC clock - where DS14258
  table 95 gives tOFF_CAL as 1335 (typical, no limits, its unit cell
  blank). The factors: 0x3C both modes on the RGT6, 0x48..0x49 on the
  VGT6; the calibration bound in the driver (`calibrate()`'s spins) is
  sized for the data sheet's figure at the 1.5 MHz floor.
- **The two clock roads, timed.** One conversion of 653 ADC cycles
  (640.5 of sampling) took 2648 core cycles at HCLK / 4 and 5145 to 5162
  on the HSI through PRESC / 1: 4 and 7.8 core cycles an ADC cycle, plus
  the trigger latency and the poll (letter `a`).
- **The regulator.** `init()` waits 10 us, the data sheet's maximum;
  the vendor's library waits 20 (LL_ADC_DELAY_INTERNAL_REGUL_STAB_US).
  The calibration and the enable succeeded after 10 us on every run.
- **The internal channels** (letter `b`): VDDA through VREFINT 3300 mV
  (RGT6) and 3304..3307 mV (VGT6); the junction 30.0..30.4 C and
  27.9..28.8 C; VDDCORE at VOS0 1354..1359 and 1352..1360 mV (the
  regulator's 1.30..1.40 V); VBAT 3240..3244 and 3296..3304 mV (printed,
  not judged). A VREFINT conversion in the injected group read 1508..1509
  (RGT6) and 1514..1515 (VGT6) against 1509 and 1507..1508 predicted from
  VDDA.
- **The loop through the pads is a few LSB, not the bound's fifty**
  (letter `c`): the DAC's code read back by the ADC through PA4 and PA5,
  buffered over codes 300..3800, at most 3 LSB off on the RGT6 and 4 on
  the VGT6; unbuffered, codes 64..4032 sampled 640.5 cycles, at most 5
  and 4. The bound (50 and 40) is the two data sheets' worst cases
  added.
- **The differential input** (letter `d`): channel 18 as PA4 against
  PA5, DAC1 at 2048 + d and DAC2 at 2048 - d, read 2048 + d within 2 LSB
  from d = -1000 to +1000; channel 19, whose pad is INN18, refused while
  18 is differential.
- **The oversampler** (letter `e`): 64 plain conversions of a still
  level spread over 1 or 2 LSB; sixteen summed read 31960..31981 against
  16 x 1998..1999, spread 9 to 14 counts of 65536; x16 shifted by 4 and
  x256 by 8 gave the plain mean within 1, spread 0 or 1.
- **The offsets and the watchdogs** (letters `f`, `g`): a negative offset
  of 2048 reads 1000 as -1048..-1050 and 3000 as 949..951; saturated reads 0, positive and
  saturated 4095; AWD1's filter of 4 raised its flag on the fourth
  out-of-window conversion counted from one inside, on every run.
- **The stream** (letter `i`): 16384 samples at 500 ksps, every one the
  ramp's next level, none off a level, no overrun; 32 ring laps, 64 ring
  entries; the same in the DAC's double-data mode.
- **Under contention** (letter `j`, item 7b): the same stream with
  fourteen copy engines - every other channel of both GPDMA controllers,
  2-Kbyte blocks back to back at `low_weight_low`, 7403 to 7407 blocks
  (14.5 Mbytes) during the 32.8 ms - whole on all 40 runs, two ring
  entries a lap, every copy exact. The knob turned down - the ring and
  the DAC's player at `low_weight_low`, the copies at `high` - starved
  both completely on all 40 runs: no sample reached the ring in 26 ms,
  OVR and the DAC's underrun both set; the stream set up again after it
  was whole every time. The level is the peripheral's
  ([dma.md](dma.md), "The priority rule here").
- **The dual regular simultaneous mode** (letter `m`): one start on the
  master converted both, ADC_CDR holding PA4's 1099..1102 low and PA5's
  2898..2900 high for 1100 and 2900; `dual()` refused MDMA with ADC2 at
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
- **The pad map of the H523/H533, H543/H553 and H573**: their data sheets
  were not read; `AnalogIn` takes the channel from the caller there.
- **The injected queue of contexts**: declined (ES0565 2.7.1, 2.7.2, no
  user).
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
- **Channel 0 and ADC1_OR.OP0**: PA0 is free on both boards; a level on
  it (the S3 wires, or the DAC on a jumper).
- **A one-shot DMA block** (DMACFG = 0) on the receive engine's one-shot
  shape: a letter with a fixed count.
- **The sampler over this converter** (util/analog_sampler.hpp, one
  interrupt a result) and `select()`'s stop and restart under a hardware
  pace: the sampler in a kernel, as the AVR's and the G0's suites run it.
- **The stream at the converter's ceiling** (5 Msps on a fast channel):
  a source that changes faster than the DAC's 1 Msps.
