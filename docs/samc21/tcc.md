# TCC - Timer/Counter for Control Applications (SAM C21)

This document is for a programmer who needs more of a timer than the
TC gives ([tc.md](tc.md)): a PWM whose period is any value at any
counter width, a complementary pair of outputs with dead time between
them for a half bridge, outputs a fault input can clamp or shut down in
hardware, dithering, ramps and pattern generation. `Tcc<n>` is one of
the three instances, one function per register fact; `TccWo<Pin,
function>` is one of its waveform outputs, named by the pad and the
peripheral function that carry it; and the tasks over them (a task, in
brio, is the layer a program names, built over the register-level
resource) are `TccPwm`, a PWM channel, and `TccPairPwm`, the
complementary pair.

The smallest use, a PWM channel on a pad, the first block of "How to
use it" below:

```cpp
using OutPin  = brio::Pin<'A', 8>;
using OutWave = brio::TccWo<OutPin, brio::PinFunction::e>;   // TCC0 / WO0
using Pwm     = brio::TccPwm<brio::Tcc<0>, 0, 1999>;         // max = 1999

brio::Tcc<0>::init(/* generator */ 0);
OutWave::claim();
Pwm::setup(brio::TccPrescaler::div256);   // 48 MHz / 256 / 2000 = 93.75 Hz
Pwm::duty(500);                           // buffered, taken at the next UPDATE
```

Line by line: `OutPin` names PA08 ([port.md](port.md)); `OutWave` is
the output PA08 carries under peripheral function E, TCC0's WO0, found
in the device header's pad symbols (the same pad is TCC1's WO2 under
function F, which is why the function is part of the name, and a pair
the package does not bond does not compile); `Pwm` is channel 0 of TCC0
as a single-slope PWM whose period register holds 1999, so the counter
counts 2000 steps and `duty()` takes 0..1999; `Tcc<0>::init(0)` opens
the bus clock, connects the generic clock channel to generator 0 and
resets the timer, leaving it disabled; `claim()` hands the pad to the
timer with its input buffer on; `setup()` writes the prescaler, the
waveform mode and the period and enables the counter; `duty(500)`
writes the channel's buffer register, which the counter takes at its
next UPDATE condition, so a running output changes without a glitch.

What decides correctness even there. The timer counts its generic
clock generator, not `Clock::hz`: the 93.75 Hz of the comment holds
because generator 0 runs at the CPU's 48 MHz once the clock task's
`init()` has run ([clock.md](clock.md)), and nothing here checks it.
TCC0 and TCC1 share one generic clock channel, so a `release()` of one
disconnects the other's clock as well. **A second `duty()` inside one
period is dropped**: a buffered write's SYNCBUSY bit stands until the
update takes the value, the buffered setter refuses rather than waiting
a whole period, and `duty()` discards that refusal ("Bench findings",
the first of the two facts the chapter does not have). `init()` and
`setup()` answer false when a bounded wait (0xFFFF polls) runs out or a
configuration is refused, and the excerpt discards both. These are
setup verbs and an active object's (an active object is a component of
a brio program with its own event queue, served one event at a time by
the kernel, [docs/learn/introduction.md](../learn/introduction.md)),
with no guard of their own and no interrupt masked. `init()` leaves the
NVIC line disabled; a program that arms an interrupt and enables the
line defines `TCCn_Handler`, since an unbound vector is the crt's
silent spin. And every event channel that feeds a TCC is asynchronous
(erratum 1.21.9), which this driver states and cannot check.

The page is long because the chapter is. In order: the documents of
record; what the silicon does (three unlike instances, the pad map by
pad and function, the period register, the synchronized read, the two
kinds of protection, the waveform extension, the fault system,
dithering); the errata, row by row; the types and verbs; how to use it
(a PWM channel, a complementary pair, a recoverable fault, a
non-recoverable shutdown); the bench findings, then those of the
advanced modes; what is not covered.

## Documents of record

SAM C20/C21 data sheet DS60001479M ch. 36 - and
errata DS80000740S items 1.21.1 to 1.21.11, of which **seven are live on
this silicon**. Driver: `samc21/tcc.hpp`, with its per-instance and
per-pad data in `samc21/device_tables.hpp`. Family fixture
`test/family_samc21/tcc.cpp` plus eight negatives under
`brio check samc21`; the bench suites are `test_samc_tcc` and - for
the circular buffers and the advanced modes - `test_samc_timer_modes`
(a suite's letter, cited below, is one command key of its console and
the group of verdicts that key runs).

## What the silicon does

**Three instances, and they are not copies of each other.** That is the
first thing separating this chapter from the TC's, where five identical
timers differ only in which pads they reach.

| | counter | CC channels | outputs | GCLK channel | extension units |
|---|---|---|---|---|---|
| TCC0 | 24 bit | 4 | 8 | 28 | all five |
| TCC1 | 24 bit | 2 | 4 | 28 | pattern, dithering |
| TCC2 | 16 bit | 2 | 2 | 29 | none |

Every number in that table is a `TCCn_*` constant of the device header,
probed in the reserve (`samc21/device_tables.hpp`) and consumed by
`Tcc<n>`; none of it is spelled out in the driver. `TCCn_EXT` is the
header's own one-word summary of the five optional units, and the bench
confirms the decoding: OTMX, DTI, SWAP, PG, DITHERING from bit 0 up, so
31 / 24 / 0 for the three instances. **TCC0 and TCC1 share generic clock
channel 28** (36.5.3), so neither can run at a rate the other does not.

**The pad map is keyed by pad and peripheral function.** A TC waveform
output lives on exactly one function, so `TcWo<Pin>` needs no more than
the pad. A TCC output does not: **PA08 is TCC0/WO0 under function E and
TCC1/WO2 under function F**, PA16 is TCC2/WO0 under E and TCC0/WO6 under
F, and the two are different outputs of different instances. Hence
`TccWo<Pin, PinFunction::f>`, and the header's own
`PIN_P<pad><fn>_TCC<n>_WO<k>` as the only authority - a pair the package
does not bond does not compile.

**The period register is always there**, unlike the TC's, and PER is TOP
in every waveform mode but MFRQ, where CC0 is (table 36-2). So a TCC PWM
channel has an arbitrary period at any counter width, which is what makes
`TccPwm<T, ch, top>` a `PwmChannel` whose full scale the caller chose.
Seven waveform modes: two frequency modes, single-slope PWM, and four
dual-slope flavours differing only in where the interrupt and event land.

**Reading COUNT is a command, not a load** - CTRLBSET.CMD = READSYNC,
then wait out SYNCBUSY.CTRLB and SYNCBUSY.COUNT, then read (36.6.7),
exactly as in the TC - and issued twice, exactly as in the TC: the
COUNT shadow lands about half a counter-clock period after SYNCBUSY
clears with no bit advertising it (measured on both timers; the
mechanism and the numbers are in [tc.md](tc.md)), so a single-command
read returns the previous command's snapshot and `read_sync()` pays the
second crossing to return the count at the call's entry. `count()` does
it; `count_raw()` skips it and says so.

**Enable-protection and write-synchronization split differently here
than in the TC, and the difference is useful.** Enable-protected
(36.6.2.1): CTRLA except RUNSTDBY/ENABLE/SWRST, FCTRLA, FCTRLB, WEXCTRL,
DRVCTRL, EVCTRL - the driver refuses those while enabled. Write-
synchronized and **not** enable-protected: CTRLB, STATUS, COUNT, PATT,
**WAVE**, PER and CC/CCBUF. So the waveform mode, the polarities, the
swaps and the circular-buffer bits can all change under a running timer,
where the TC's WAVE cannot - and the bench uses exactly that to swap a
complementary pair live.

**The waveform extension is four stages between the compare unit and the
pins** (36.6.3.7), in this order: the output matrix (OTMX) distributes
compare channels across outputs; dead-time insertion splits matrix output
*x* into a low side on WO[x] and an inverted high side on WO[x + N/2]
with an OFF time between them; SWAP exchanges the two sides of a pair;
and pattern generation overrides any output with a constant level. Each
is optional per instance, and asking an instance for one it does not have
is a compile error.

**The fault system has two halves, and the fault inputs are the event
inputs.** Recoverable faults A and B are the channel event inputs MCE0
and MCE1: they clamp CC0's or CC1's output, and can additionally halt,
restart, blank, qualify, filter and timestamp. Non-recoverable faults are
the counter event inputs TCE0 and TCE1 with EVACT = FAULT: they stop the
counter and force **every** enabled output to a level DRVCTRL names. Both
must be carried on asynchronous event channels - 36.6.3.5 says so for the
fault use and erratum 1.21.9 for every use. The bench measured the
fault half; the erratum's half is printed on a clocked synchronous
channel (finding 15).

**Dithering shares the low bits of COUNT, PER and CCx.** With
CTRLA.RESOLUTION = DITH4/5/6 the low 4, 5 or 6 bits stop being part of
the value and become the number of extra clock cycles to spread over a
frame of 16, 32 or 64 PWM cycles (36.6.3.3). `tcc_dither()` packs the
pair; a value written without it while a dithering resolution is selected
is off by a factor of 16, 32 or 64, silently.

**Two facts the chapter does not carry at all**, both measured here and
both shaping the driver's API - a buffered write's SYNCBUSY bit stands
until the update consumes the buffer, and the two halves of CTRLB are not
a set/clear pair for the command fields. See "Bench findings".

## The errata: read the row, not the column

Eleven items, and the E/G/J row at revision F is what decides. **Seven
are live**.

| item | what | here |
|---|---|---|
| 1.21.1 Circular Buffer | needs an APB host awake in standby | rev B only |
| 1.21.2 RAMP2 Mode | double restart on a fault at a ramp end | rev B only |
| 1.21.3 CAPTMARK | cannot mark two faults on one channel | rev B only |
| 1.21.4 Capture Overflow | overflow with no INTFLAG.ERR within 3+3 clocks | rev B only |
| 1.21.5 Advance Capture | CAPTMIN/MAX, LOCMIN/MAX, DERIV0 need every UPPER channel in one of those modes | **live** |
| 1.21.6 SYNCBUSY | clearing STATUS.xxBUFV releases SYNCBUSY early | **live** |
| 1.21.7 Dithering Mode | dithering plus external retrigger events distorts pulses | **live** |
| 1.21.8 PERBUF | LUPD said not to protect PER while counting down | **live**, did not reproduce |
| 1.21.9 EVSYS SYNC/RESYNC | the TCC is not compatible with a synchronous channel | **live**, printed (finding 15) |
| 1.21.10 ALOCK | the auto-lock feature is not functional | **live**, measured |
| 1.21.11 Overflow DMA trigger | OVF in DMAOS mode broken for RAMP2C/RAMP2CS | **live**, unreachable |

What the driver does with each live one:

- **1.21.10 is a compile-time refusal.** `TccConfig::auto_lock` exists so
  that a caller asking for it gets a compile error naming the erratum,
  and `tcc_config_valid()` never lets the bit be written. It is the one
  item in this chapter that can be turned into a compile error, and it
  is.
- **1.21.6 is code**: `clear_buffer_valid()` clears the flag twice, which
  is the whole documented workaround and the exact twin of the TC's
  1.20.3.
- **1.21.11 is out of reach by construction, twice over**: it applies
  only to RAMP2C and RAMP2CS, which 36.8.17 marks variant-L, and
  `tcc_wave_valid()` refuses RAMP2C for that independent reason; and
  this stratum drives no DMA from a timer ([dmac.md](dmac.md)), so
  neither the DMAOS command nor CTRLA.DMAOS has a spelling here.
- **1.21.5, 1.21.7 and 1.21.9 are stated caller obligations.** 1.21.5 is
  a property of the whole channel set (basic capture on the low channels,
  advance capture on the high ones) that no single register write can
  check; 1.21.7 says not to retrigger a dithering TCC, and a retrigger
  may arrive on an event channel this driver cannot see; 1.21.9 belongs
  to EVSYS, which owns the fabric and not the vocabulary.
- **1.21.8 did not reproduce** - see the bench findings.

## Types and verbs

**Vocabulary** - `TccPrescaler` (div1..div1024, with
`tcc_prescaler_divisor()`), `TccPrescalerSync`, `TccResolution`
(none/dither16/32/64, with `tcc_dither_bits()`, `tcc_dither_frame()` and
`tcc_dither()`), `TccWaveform` (the two frequency modes, `normal_pwm`,
and four dual-slope flavours, with `tcc_waveform_is_dual_slope()`),
`TccRamp`, `TccCommand`, `TccRampIndexCommand`, `TccEvent0Action` and
`TccEvent1Action` (with `tcc_event1_is_capture()`), `TccCountEvent`,
`TccOutputMatrix`, `TccFaultSource`, `TccFaultBlank`, `TccFaultHalt`,
`TccFaultCapture` (with `tcc_capture_is_advanced()`), `TccFault` and
`tcc_fault_input_bit()`.

**The configuration structs**, one per enable-protected group plus WAVE:
`TccConfig` (CTRLA and the CTRLB mode bits), `TccWaveConfig` (waveform,
ramp, polarities, swaps, circular buffers), `TccWaveExtConfig` (output
matrix, dead-time enables and the two dead times), `TccDriveConfig`
(inversion, the non-recoverable output state, the two filters),
`TccEventConfig` (both event actions and every input and output enable),
`TccFaultConfig` (one recoverable fault, whole).

**The refusals** - `tcc_config_valid(n, cfg)` (ALOCK, dithering without
the unit, MSYNC off the client, a capture bit past the channels),
`tcc_wave_valid(n, w)` (RAMP2C, swap without the unit, masks past the
channels), `tcc_wave_ext_valid(n, w)` (the matrix and dead time per
instance, a slice that does not exist), `tcc_drive_valid(n, d)`,
`tcc_fault_valid(n, f)`, `tcc_pattern_valid(n, e, v)` and
`tcc_event_config_valid(n, cfg, ev)`, which holds the rules that live
between the structs.

**Geometry**, all from the reserve: `tcc_count()`, `tcc_cc_count`,
`tcc_wo_count`, `tcc_size`, `tcc_gclk_id`, `tcc_pair_role`, the five
`tcc_has_*` probes, `tcc_ext_code`, `tcc_slice_count`, `tcc_max_count`,
and the EVSYS codes.

**`Tcc<n>`** - `index`, `cc_count`, `wo_count`, `counter_bits`,
`max_count`, `gclk_id`, `slice_count`, `has_dead_time`,
`has_output_matrix`, `has_swap`, `has_pattern`, `has_dithering`,
`extension_code`, `is_pair_host`, `is_pair_client`, `irq()`;
`overflow_generator`, `retrigger_generator`, `count_generator`,
`match_generator(ch)`, `event_user(which)`, `match_user(ch)`,
`fault_user(f)`; `init(generator)`, `bus_clock`, `clock`, `reset`, `enable`, `release`;
`configure`, `wave`, `wave_extension`, `drive`, `fault`, `event_config`
and their readback twins; `command`, `retrigger`, `stop`, `update`,
`ramp_index_command`, `count_down`, `lock_update`, `one_shot`;
`read_sync`, `count`, `count_raw`, `set_count`; `period`, `set_period`,
`period_buffer`, `set_period_buffer`; `cc`, `set_cc`, `cc_buffer`,
`set_cc_buffer`; `pattern`, `pattern_buffer`, `pattern_reg`; `status`,
`stopped`, `ramp_index`, `is_client`, the buffer-valid readers and
`clear_buffer_valid`, `compare_output`; `fault_input`, `fault_state`,
`clear_fault_state`, `non_recoverable_input`, `non_recoverable_state`,
`clear_non_recoverable`, `debug_fault_state`, `update_fault_state` and
their clears; `sync_busy`, `cc_sync_busy`, `period_sync_busy`,
`pattern_sync_busy`; the flag constants,
`flags`/`clear_flags`/`arm`/`disarm`/`armed`/`isr`; `debug_run`,
`fault_on_debug`.

**`TccWo<Pin, function>`** - `timer`, `output`, `claim()` (the given
function with the input buffer on, so a driven level can be read back),
`release()`. `tcc_wo_code()` and `tcc_wo_exists<>` are the map itself.

**Tasks** - `TccPwm<Tcc, ch, top>`, a `PwmChannel` whose `max` is the
period the caller chose, and `TccPairPwm<Tcc, slice, top>`, the
complementary pair with dead time - one duty value, two pads, and
`low_output` / `high_output` naming which two.

## How to use it

**A PWM channel on a pad**, with the function as part of the pad's
identity:

```cpp
using OutPin  = brio::Pin<'A', 8>;
using OutWave = brio::TccWo<OutPin, brio::PinFunction::e>;   // TCC0 / WO0
using Pwm     = brio::TccPwm<brio::Tcc<0>, 0, 1999>;         // max = 1999

brio::Tcc<0>::init(/* generator */ 0);
OutWave::claim();
Pwm::setup(brio::TccPrescaler::div256);   // 48 MHz / 256 / 2000 = 93.75 Hz
Pwm::duty(500);                           // buffered, taken at the next UPDATE
```

**A complementary pair with dead time**, which is what this chapter is
for. The dead times count unprescaled GCLK_TCC cycles, so they are set in
a different unit from the period:

```cpp
using LowWave  = brio::TccWo<brio::Pin<'A',  8>, brio::PinFunction::e>;  // WO0
using HighWave = brio::TccWo<brio::Pin<'A', 22>, brio::PinFunction::f>;  // WO4
using Pair = brio::TccPairPwm<brio::Tcc<0>, 0, 1999>;

brio::Tcc<0>::init(generator);
LowWave::claim();
HighWave::claim();
Pair::setup(brio::TccPrescaler::div1, /* dead low */ 60, /* dead high */ 180);
Pair::duty(1000);
```

**A recoverable fault raised from a pin.** The fault input is the
channel's event input, so EVCTRL.MCEIx has to be set for it, and the
channel must be asynchronous:

```cpp
Eic::configure_line(line, {.sense = EicSense::high, .event_out = true});

const TccConfig cfg{};
Tcc<0>::configure(cfg);
Tcc<0>::fault(TccFault::a, TccFaultConfig{
    .source = TccFaultSource::event,
    .halt = TccFaultHalt::hardware,
});
Tcc<0>::event_config(cfg, TccEventConfig{
    .match_in = tcc_fault_input_bit(TccFault::a),   // EVCTRL.MCEI0
});
Evsys::connect(Tcc<0>::fault_user(TccFault::a), channel, EventChannelConfig{
    .generator = ExtInt<Pad>::event_generator,
    .path = EventPath::asynchronous,                // 36.6.3.5 and 1.21.9
});
```

**A non-recoverable shutdown**, which is the other half: the counter
stops and every enabled output goes to the level the application chose.

```cpp
Tcc<0>::drive(TccDriveConfig{
    .fault_output_enable = 0x11,   // WO0 and WO4 driven, the rest tri-stated
    .fault_output_value  = 0x01,   // WO0 high, WO4 low
});
Tcc<0>::event_config(cfg, TccEventConfig{
    .action0 = TccEvent0Action::fault,
    .input0_enable = true,
});
// ... and later, after the input has gone away:
Tcc<0>::clear_non_recoverable(0);
```

## Bench findings

From `test_samc_tcc` (15 letters, 178 verdicts). Nothing to wire. Four of
TCC0's eight outputs are read back off their pads - PA08 (WO0,
function E), PA09 (WO1, E), PA22 (WO4, F) and PA12 (WO6, F) - and PA16
carries EXTINT0, which is the fault stimulus. PA22 is the bench's I2C
SDA and PA16 a wire to the partner board ([i2c.md](i2c.md),
[spi.md](spi.md)): a driven pad reads back through the bus's pull-ups,
and PA16 moves under its own pull, both with the partner's end idle.
Every timer runs from OSC48M, so the expected numbers are exact
arithmetic and not a measurement of an oscillator. A second TC, free
running at 3 MHz, is the stopwatch; a third counts events.

**The two facts the chapter does not have**

1. **A buffered write's SYNCBUSY bit stands until the UPDATE consumes
   the buffer** - not merely for the clock-domain crossing. Waiting
   SYNCBUSY.CC0 out after writing CCBUF0 took **256 us and 480 us and
   1299 us** on three runs of a **1333 us** period - a fraction of a
   whole waveform period set by where in the period the write lands -
   and with CTRLB.LUPD set it never returned at all (the bounded wait
   spun out its 65535 turns, 21 ms). The suite anchors the write just
   past an update (the overflow flag seen rising) and judges a wait of
   more than half a period. **A second buffered write inside that window would
   land on a buffer the update has not taken**: with the update locked,
   the first write returns and lands, the second finds SYNCBUSY.CC0
   standing and is refused, and CCBUF0 still holds the first value. So every
   buffered setter in this driver - `set_cc_buffer()`,
   `set_period_buffer()`, `pattern_buffer()` - **refuses instead of
   waiting** and returns at once; false means "the last value has not
   been taken yet", which is the honest answer for a duty set faster than
   the waveform can accept one. Waiting would have put a whole PWM period
   inside `TccPwm::duty()`.
2. **A read of CCx or PER while a buffered write is pending returns the
   BUFFERED value, not the one the waveform generator is using.** With
   the update locked, CC0 reads 250 while the pad still shows the 750 it
   was given before - the register and the pin disagree, and the pin is
   right. This is the trap under erratum 1.21.8: PER reads back the
   buffered 555 in all three modes tried, while the counter is still
   using 1000.
3. **The two halves of CTRLB are not a set/clear pair for the command
   fields.** DIR, LUPD and ONESHOT behave as expected, but CMD and IDXCMD
   are written as a VALUE and "writing zero to this bit group has no
   effect" on *both* halves (36.8.2, 36.8.3) - so a command is issued
   through CTRLBSET and can only be CANCELLED through CTRLBCLR. A RAMP2
   index put on `HOLD` and then given a zero through the same half stays
   held for ever; `command(none)` and `ramp_index_command(off)` go
   through CTRLBCLR, and the index toggles again (499 per mille of a
   50 ms window against 1000 while held).

**The counter and the waveform**

4. **The 24-bit counter is genuinely 24 bits and TCC2's is genuinely 16**:
   0x123456 written to COUNT reads back whole on TCC0 and as 0x3456 on
   TCC2, which is 36.8.15's "the excess bits are read zero" from the
   other side. PER is TOP in every mode: with PER = 999 the highest COUNT
   seen over five counter cycles was exactly 999.
5. **The single-slope PWM frequency is GCLK / (N x (PER+1))**: 937
   overflows in one second against 937.5 predicted.
6. **The dual-slope period is 2 x PER counter ticks, exactly as
   36.6.2.5.6 prints it** - and NOT 2 x (PER+1). Measured over two
   seconds, where the two predictions are five counts apart: **942
   against a predicted 942, where 2 x (PER+1) would have given 937**.
   Worth the two seconds: the AVR DA/DB's TCD chapter prints its own
   dual-slope formula off by exactly that one, and this chapter's is
   right.
7. **Dithering buys a fractional period.** With DITH6 and PER = 99, the
   measured overflow counts over two seconds were **938 / 933 / 928** for
   DITHERCY 0, 32 and 63, against **937 / 932 / 928** predicted from
   PER + DITHERCY/64. An integer counter with a fractional average.

**The waveform extension**

8. **The dead times are exactly the two registers, in unprescaled
   GCLK_TCC cycles.** At a 200 kHz GCLK_TCC with DTLS = 60 and
   DTHS = 180, the two both-low windows measured **899 and 2701 stopwatch
   ticks** against 900 and 2700 predicted - one tick being a third of a
   microsecond. **Prescaling the counter by 4 did not move them** (900
   ticks again), which is 36.8.7's "GCLK_TCC clock cycles" confirmed
   against the obvious alternative.
9. **The pair is complementary and the two outputs are never high
   together**: 0 coincidences in 400000 paired samples. The two duties
   sum to 888 per mille rather than 1000, and the missing 112 is the dead
   time itself (DTLS + DTHS = 240 of 2000 counter ticks).
10. **The output matrix does what table 36-4 draws**: with OTMX =
    per-channel, WO0 shows CC0's 25 % and WO6 shows CC2's 75 %; with
    OTMX = 0x2 both show CC0's 25 %.
11. **SWAP exchanges the two sides of a pair, LIVE.** 150 and 644 per
    mille before, 646 and 152 after - and the write went to a RUNNING
    timer, because WAVE is the one configuration register this chapter
    does not enable-protect.
12. **Pattern generation beats everything upstream of it**: with
    PGE = 0x11 and PGV = 0x01 the two enabled outputs sit at 1000 and 0
    per mille whatever the compare unit is doing. The BUFFERED pattern is
    held while the update is locked and lands at the next update
    condition, which is what makes a commutation step atomic across the
    pins. **STATUS.PATTBUFV lags its own write** where STATUS.CCBUFVx
    does not: 0 immediately after the write with SYNCBUSY.PATT standing,
    1 twenty milliseconds later.

**The fault system**

13. **A pin level, through the EIC and an asynchronous event channel,
    clamps a compare channel's output**: duty 502 free, 0 with the fault
    held, 501 after release, with FAULTAIN, FAULTA and INTFLAG.FAULTA all
    set.
14. **EVCTRL.MCEIx is the gate on a recoverable fault's input**, and
    36.6.3.5 never says it in those words. With MCEI0 clear the same pad,
    the same generator and the same FCTRLA give FAULTA = 0 and an
    untouched waveform.
15. **Erratum 1.21.9 on a clocked channel, printed.** The same
    generator on a SYNCHRONOUS channel connects without complaint. A
    synchronous path carries nothing to any user without the channel's
    own generic clock (29.5.3), so letter h clocks the channel and proves
    it delivers - a TC counting events on the same channel must count the
    pad's two edges - and then prints what the TCC does with it: the
    erratum's claim, printed rather than judged, as an erratum's presence
    on one die is not a contract. In thirty runs the TC counted both
    edges and the TCC ignored them - FAULTA 0, the duty untouched at 503
    to 505 per mille - as 1.21.9 says.
16. **The restart action is a retrigger**: INTFLAG.TRG rises on a fault
    exactly when FCTRLA.RESTART is set, and not otherwise.
17. **The hardware halt freezes the counter while the fault is present
    and lets go the moment it is not; the software halt outlives the
    fault** and is released only by writing STATUS.FAULTA. The witness is
    the OVERFLOW FLAG, because **two READSYNC'd reads of a halted counter
    are not a witness at all** - they gave 0 and then 116 across 30 ms of
    a counter that was demonstrably stopped, READSYNC being a CTRLB
    command that has to cross into the clock domain the halt has stopped.
18. **The capture action timestamps the fault** into the channel
    FCTRLA.CHSEL names (CC2 = 153 of a 200-tick period on one run).
19. **A non-recoverable fault forces every enabled output to its own NRV
    level and stops the counter dead**: 1000 and 0 per mille under the
    fault with NRE = 0x11 and NRV = 0x01, 0 and 1000 with NRV = 0x10, no
    overflow in 30 ms of a 1 kHz counter. **The state is a latch, not a
    level**: dropping the input leaves the drivers shut down until
    STATUS.FAULT0 is written, which is what a safety shutdown should do.

**Ramps, capture and the pair**

20. **RAMP2 interleaves two cycles.** The ramp index toggles (high 504
    per mille of a 50 ms window, against 0 in RAMP1) and each output is
    live in only half of the cycles, so a 50 % compare measures 242 and
    243 per mille on the two pads.
21. **PPW capture through the EIC is exact**: a 20 ms / 50 ms wave read
    2344 ticks of period and 938 of width at 46875 Hz, against 2343 and
    937. Unread captures are dropped and raise INTFLAG.ERR while a reader
    that drains CCx keeps up with none.
22. **A TCC counts another timer's events with the prescaler bypassed**:
    18 of TCC2's overflows in two seconds against a 9 Hz source.
23. **CTRLA.MSYNC moves the CHANNELS, not COUNT** - which is exactly what
    36.6.4 says and no more, and not what a reader expecting two counters
    to track would guess. Linked, TCC1's channel-0 matches jump from
    **47 to 937 a second** (the host's cycle rate), while TCC1's own
    overflows stay at **47** throughout. STATUS.SLAVE follows MSYNC.

**The event inputs and outputs, and the fault extras** (letters n and
o, every run of twelve)

24. **TCE1 is the second non-recoverable fault**, the mirror of TCE0's:
    its own FAULT1IN, FAULT1 and INTFLAG.FAULT1, WO0 forced to its NRV
    (1000 per mille), the counter stopped - and FAULT0 untouched.
25. **EVACT1 = STOP stops the counter on the event, and the stop
    outlives everything a program would try**: after the input falls
    the counter stays stopped (no overflow in 30 ms of a 1 kHz counter)
    and STATUS.STOP stands through a RETRIGGER command, a STOP then a
    RETRIGGER, and a disable and re-enable of the TCC. Only EVCTRL
    rewritten without the action lets it run - where 36.6.2.4 says a
    RETRIGGER resumes a stopped counter, and a counter stopped by the
    STOP COMMAND does resume (letter b).
26. **EVACT1 = DIR makes the event LEVEL the direction**, and CTRLB.DIR
    reads it back: 10 ms windows at 46875 Hz advanced +435 with
    the input low, -468 with it high, +468 low again.
27. **EVACT1 = DEC takes one count per pulse**: beside EVACT0 = COUNTEV
    with nothing on TCE0 (so no clock tick moves the counter), five pin
    pulses took COUNT from 1000 to exactly 995, and 5 ms idle moved it
    by nothing.
28. **EVACT0 = STAMP marks the wrap, it does not capture.** The channel
    still captures COUNT on its OWN event input (MCE0 with MCEI0: the
    pulse raised at COUNT 10000 read 10000); what STAMP adds is MAX
    (0xFFFFFF) put into the capture channel at an overflow with MC0
    raised - without it the same overflow captures nothing. 36.8.10's
    one line ("capture overflow times (Max value)") is the whole of it.
29. **The counter event output fires once a cycle at BEGIN, END and
    BETWEEN** - 999 events in a window holding 999..1001 cycles of a
    1 kHz single slope - and **BOUNDARY gives none** on a free-running
    counter: its "first" and "last" cycle never come.
30. **TRGEO is one event per retrigger, and a RETRIGGER that resumes a
    stopped counter is not a retrigger**: ten commands to a running
    counter gave ten events and ten INTFLAG.TRG; ten STOP-then-RETRIGGER
    pairs resumed the counter ten times with no TRG flag and no event.
31. **A RETRIGGER COMMAND THAT LANDS ON THE WRAP IS LOST, and
    `command()` cannot tell** - printed by letter n, not judged: no
    chapter says what a command crossing the wrap does, so this is one
    die's timing. On a 200 kHz count clock with TOP 199,
    the command issued as the CC0 match flag rises was taken 10 of 10
    times at CC0 = 179 and 0 of 10 at CC0 = 195; with TOP = MAX, or
    TOP 1999 and the command at 1959, every one was taken. On this clock
    CTRLBSET.CMD still reads the command when the SYNCBUSY.CTRLB wait
    returns, so the command executes a few count clocks after the write
    - and one that executes on the wrap vanishes. INTFLAG.TRG is the
    witness a caller has.
32. **ALTFAULT makes fault B fault A's state at the end of the previous
    period** (36.8.6), measured on a 20 ms period: 2 ms after A rises,
    A = 1 and B = 0 with no FAULTB flag; after that period ends B = 1
    with its flag, and WO1 - fault B's own channel - is held at 0 per
    mille with no input of its own. Letting go is the same: with the
    input down A clears at once and B a period later (WO1 back at ~500).
33. **The advanced capture actions, with faults raised at chosen COUNT
    values** of a one-second cycle, the capture on CC3:
    - **CAPTMAX keeps the maximum, CAPTMIN the minimum**: 10000 and 30000
      captured and a later 20000 left out (CAPTMIN: 30000, 10000, 20000
      left out). MC3 rises ONLY on the left-out fault - the one that shows
      the previous value was the extreme - never on a new extreme
      itself, which is what 36.6.3.5's "higher or equal (for CAPTMIN)"
      sentence says read literally.
    - **LOCMAX, LOCMIN and DERIV0 capture every fault** (CC3 follows the
      counter) and **flag the capture after a TURN of direction**:
      LOCMAX a turn down (10000, 30000, 20000 flags the 20000), LOCMIN a
      turn up (30000, 10000, 20000 flags the 20000), DERIV0 every turn
      (it flags the 10000 and the 20000 of 30000, 10000, 20000). CCx's
      initial value is the start, so a first capture above it is a rise
      and never flags.
34. **Erratum 1.21.5 was staged and did not reproduce.** In the erratum's
    own shape - CAPTMAX on CC1 with CC2 and CC3 as basic capture
    channels - CC1 kept the maximum exactly as CC3 does above. The
    workaround's arrangement works too: CAPTMAX on CC2 under CAPTMIN on
    CC3, both faults on one event, kept 30000 and 10000 of 20000, 30000,
    10000. Recorded as unreproduced, not disproved; the driver's caller
    obligation at `TccFaultCapture` stands.

**Erratum 1.21.8 did not reproduce.** With the overflow rate as the
witness - a register read cannot be one, see finding 2 - CTRLB.LUPD held
the period at 748 overflows a second in **NPWM counting up, NPWM counting
down and NFRQ counting down** alike, where an unprotected PERBUF would
have given 1350. The item is recorded as unreproduced rather than
disproved: the errata document offers no workaround and names no mode
beyond "down-counting", and what the bench can say is that the register
read of finding 2 looks exactly like it.

**Erratum 1.21.10 confirmed.** CTRLA.ALOCK writes and reads back as 1,
and does nothing: CTRLB.LUPD is still 0 after nine overflows, which is
the one thing 36.8.1 says ALOCK should change.

**36.6.6, which is one sentence and one bit.** TCC0 on OSCULP32K, its
overflow published as an event and counted by a timer that runs in
standby, made 16 overflows in a 30 ms window awake, 15 in the same
window spent in STANDBY with CTRLA.RUNSTDBY set, and 0 with it clear.
See [platform.md](platform.md), "Sleep, peripheral by peripheral".
The interrupt half (letter m, every run of twelve): TCC0 on the CPU's
generator at /1024 overflowing every 50 ms, restarted with the console
drained and the core put in STANDBY - with RUNSTDBY the overflow ends
the sleep in one WFI with TCC0's line pending and the 300 ms RTC backstop
silent; with RUNSTDBY clear the counter stops with the core and the
backstop ends the sleep.

## Bench findings, the advanced modes

From `test_samc_timer_modes` (6 letters, 73 verdicts and one skip a run). Wireless:
TCC0's WO[0] reaches a TC capture channel through a combinational CCL
LUT and an asynchronous EVSYS channel, with no pad in the path at all,
and `tc.md` carries the capture side's own findings.

- **The hardware circular buffer plays two values for ever with no
  CPU** (letter a). WAVE.CICCEN0 set UNDER A RUNNING TIMER (WAVE is
  write-synchronized and not enable-protected) made sixteen consecutive
  captured widths alternate between 1200 and 3600 with **nothing
  elsewhere**; **WAVE.CIPEREN** did the same for the PERIOD, alternating
  4800 and 2400 ticks. And two values is exactly as deep as it goes: a
  register and its buffer are two places and the chapter offers no
  third, so a table of three or more needs a write at every update.
- **NFRQ toggles on the PERIOD and not on a compare** (letter d, with
  the next two): PER = 2399 gave a
  captured **4799**, and moving CC0 from 600 to 1800 changed **nothing**
  at all. **MFRQ** makes CC0 the top instead - the same move changed the
  period from 2399 to 3599, both twice CC0 + 1 to the tick, with PER
  left four times too big and ignored.
- **DUAL-SLOPE CRITICAL gives one output two independent edges**, and
  the arithmetic 36.6.2.5.7 does not print is
  **width = (PER - CC0) + (PER - CC2)**: exact to the tick at all three
  settings measured (2399 at 600/1800, 2099 at 600/2100, 1799 at
  900/2100), on a period of exactly 2 x PER.
- **RAMP2A pairs two counter cycles into one waveform cycle.** With
  every register left alone, the captured period **doubled** (2399 to
  4799) while the pulse width did not move - so WO[0] is driven in one
  ramp of the two and idle in the other, not, as the name invites, given
  two duties.
- **Recoverable fault B is the mirror of A**, on channel 1's event
  input, and a pulse on it is a valid fault (letter e, with the next
  three).
- **FCTRLn.FILTERVAL COUNTS GCLK_TCC CYCLES, NOT PRESCALED ONES** - the
  dead-time unit's story again, and not what 36.8.5's wording suggests.
  On one 93 kHz generic clock, a pulse on the bare input as short as
  20 us made a valid fault; with FILTERVAL 15, fifteen cycles of that
  clock are 160.9 us, and a 120 us pulse (three quarters of them) is
  rejected while a 240 us one (one half again) is accepted, **at /1 and
  at /64 alike**. A sweep in steps of 20, 40, 80, 160, 320 us puts one
  step on that boundary, so its first passing step reads 160 or 320
  from run to run and is printed, not judged.
  The stimulus is timed on the SysTick ruler and checked against a
  750 kHz stopwatch (a 2000 us pulse measures 2009 to 2012 us), and the
  generator's rate is measured rather than computed.
- **At /64 the first fault pulse after ENABLE is lost** unless the
  counter has counted: it was rejected at every width from 178 to 336 us
  and every later pulse accepted. With the prescaler at /64 the first
  count comes up to 64 GCLK_TCC cycles after ENABLE (683 us on this
  clock); the suite waits for COUNT to leave zero before it pulses, and
  the first pulse is then taken. Why the fault input waits on the count
  is not established.
- **A blanking window gates the input, not its edge.** With the pad held
  high for 150 ms, a fault valid with no window was still valid with
  BLANKVAL 255, because the window closes long before the 100 ms period
  does. How long that window is the chapter says two ways - 256
  prescaled clocks in the bit description (5.5 ms at /1024), a fixed /64
  in its worked examples (the BLANKPRESC bit the device header carries
  and the register table omits) - and this finding holds under either.
- **FCTRLn.QUAL ties the fault to the waveform, and to THE FAULT'S OWN
  CHANNEL.** Fault B qualifies on channel 1's output: with CC1 at zero
  the same held input raised nothing, and with CC1 at half the period it
  raised a fault. Qualifying fault B against CC0 instead gives a fault
  that never fires at any duty - correct behaviour on a wrong setup.
- **EVACT0 = INCREMENT counts events and nothing else** (letter f, with
  the erratum below): twenty pin
  pulses gave **COUNT = 20** exactly, with the counter's own clock
  slowed to about 92 Hz (93 kHz over 1024), one count every 11 ms. **EVACT0 = COUNT** turns
  the counter into a gate: 20 ms with the line low advanced it **0**
  counts and 20 ms with it high advanced it **1863** against 1864 at the
  measured generator rate.
- **ERRATUM 1.21.7 DID NOT REPRODUCE.** Dithering is a very sharp
  witness - a dithered duty of 200 + 32/64 shows as **exactly two pulse
  widths**, 199 and 200 - and in the one arrangement where the erratum
  can be told apart from a retrigger's own truncation (a periodic
  hardware RETRIGGER arriving constantly at a rate that never cuts into
  the pulse) the dithered waveform still showed **exactly those two and
  no third**, over forty captures three times over. **And the instrument
  is proved sensitive**: with the retrigger moved to a rate whose
  landing point walks through the pulse, the distinct-width count rose
  at once - from 1 to 2 undithered and from 2 to 3 dithered - which is a
  retrigger's own doing and not the erratum's. Recorded as unreproduced,
  not disproved.

**A fault arriving while the core sleeps wakes it** (`test_samc_sleepwalk`
letter l, ten runs of ten): fault A from the pad walker's wave (32 ticks
of OSCULP32K) through a LUT onto TCC0's event input raises FAULTA awake
(31 interrupts in 30 ms); with RUNSTDBY set one WFI ends on TCC0's line,
woken some 165 us after the sleep began, the RTC backstop silent; with
it clear the backstop ends the sleep.

## Not covered yet

Driver gaps (deliberate):

- **The DMA requests, the DMAOS command and CTRLA.DMAOS** (36.6.5.1):
  declined - this stratum drives no DMA from a timer ([dmac.md](dmac.md),
  erratum 1.10.4).
- **The debug fault.** `fault_on_debug()` sets DBGCTRL.FDDBD and
  `debug_fault_state()` reads STATUS.DFS, but staging a halted debugger
  is not something a console suite can do.
- **`TccPwm`'s wider periods.** `PwmChannel` scales against a 16-bit
  `max`, so a period past 65535 on a 24-bit instance has to be driven
  through the resource's own `set_cc_buffer()`.
- **A task over the circular buffers.** WAVE.CIPEREN and CICCENx are
  bench-verified (above) and no task wraps them: born with its first
  user.

Not judged, and deliberately so:

- **Erratum 1.21.7** (dithering plus external RETRIGGER events distorts
  pulses) was STAGED and DID NOT REPRODUCE - see "Bench findings" for
  the arrangement, and for the control that shows the instrument would
  have seen it. Recorded as unreproduced, not disproved.
- **Erratum 1.21.8** - see above. Recorded as unreproduced, not
  disproved.
- **Erratum 1.21.5** - see finding 34. Recorded as unreproduced, not
  disproved.

Implemented but not bench-verified:

- **CAPTMARK** (the capture with the ramp index as its MSB): the other
  five advanced actions are bench-verified (finding 33); this one wants
  a RAMP2 waveform with a fault in each of its two cycles.
- **CNTSEL = BOUNDARY on a counter that has a first and a last cycle**
  (one-shot, or a ramp): on a free-running counter it gives nothing
  (finding 29), and what it gives where it means something is
  unmeasured.
