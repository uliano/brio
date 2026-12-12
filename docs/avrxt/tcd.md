# TCD - the 12-bit timer/counter type D (AVR DA/DB)

This document is for a programmer who drives a power stage or needs a
timer faster than the main clock: a complementary pair of outputs with
a dead time between them for a half bridge, a waveform with fault
inputs that act on the pins with no CPU in the path, a counter clocked
by the PLL above CLK_MAIN's 24 MHz. The TCD is the AVR DA's and DB's
alone: the AVR EA has none (DS40002443A has no TCD chapter), and on it
the driver's header names nothing. `Tcd<0>` is the resource, the typed
view of the one instance, one function per register fact. Over it sits
one task (a task, in brio, is a driver layer with state of its own over
a resource, served from its peripheral's interrupt or called by an
active object; an active object is a component of a brio program with
its own event queue, served one event at a time by the kernel,
[learn/introduction.md](../learn/introduction.md)): `TcdPwm<route>`,
the complementary pair. Both are monostates (a class whose state is
static, with no instances): the program names the type and calls its
functions.

The smallest use, the pair on the default route, from "How to use it"
below:

```cpp
#include "avrxt/tcd.hpp"
using Pwm = brio::TcdPwm<brio::TcdRoute::def>;          // WOA on PA4, WOB on PA5
Pwm::init(clock, {.clock = brio::TcdClock::clkper,
                  .hz = 20'000, .dead_time_ticks = 60, .auto_update = true});
Pwm::duty(Pwm::max() / 4);        // with auto_update, it lands at the end of the cycle
```

Line by line: the include brings in the driver; `Pwm` names the task on
the default route, WOA on PA4 and WOB on PA5; `init()` takes the clock
task's tag (`constexpr SysClock clock;`, [clkctrl.md](clkctrl.md)) and
the request: the counter clocked from CLK_PER with both prescalers at
their default `div1`, a cycle of 20 kHz, 60 counter ticks of dead time
asked on both edges, and the end-of-cycle update path (AUPDATE) on. At
24 MHz that is a cycle of 1200 ticks, of which `max()`, the largest
on-time WOA can take, is 1080; `init()` starts the pair at half of that,
claims PA4 and PA5 as outputs and enables the TCD. `duty(Pwm::max() /
4)` asks for an on-time of 270 ticks on WOA, WOB taking the rest of the
cycle minus the two dead times; with AUPDATE the new pair of compares
lands together at the end of the cycle.

What decides correctness even there:

- **The part has a TCD.** On the AVR EA the code above does not
  compile: the whole header is gated on the device header's `TCD0`.
- **The clock task first, and the source's rate is a claim.** With
  `TcdClock::clkper` the counter rate is read from the clock tag, so
  `SysClock::init()` comes first, and a `DynamicClock` that does not list
  `TcdPwm` is a compile error at `init()`. With another source the
  program states its rate in `source_hz` and nothing checks it; the PLL
  must be started first (OSCHF at 16 to 24 MHz, then `Pll::start`), the
  second example under "How to use it".
- **`init()` and `duty()` answer with a bool, and the answer matters.**
  `init()` returns false for a geometry that does not fit (a cycle under
  4 or over 4096 counter ticks, or a dead time longer than (cycle - 2)
  / 2 ticks), for a configuration the resource refuses, and when the
  ENRDY window does not open within `tcd_sync_spins` (65535) polls of
  STATUS, which a clock source that is not running causes; that last
  case can come after the registers are written, with the TCD left off.
  `duty()` returns false for an on-time over `max()` and when a CMDRDY
  wait runs out; it waits up to 65535 polls before each of its compare
  writes, masks nothing, and belongs to one context at a time.
- **The pins.** `init()` makes PA4 and PA5 outputs; nothing checks that
  another driver uses them, and `release()` hands them back to PORT as
  inputs. On an alternate route the DB A4/A5's and every DA's erratum
  (DB 2.14.2 / DA 2.13.2: CMPAEN gates all four outputs) does not bite
  this task, which always enables WOA.

`TcdPwm` enables no interrupt and needs no vector; a program that wants
`TCD0_OVF_vect` or `TCD0_TRIG_vect` enables it on the resource and
binds it with `ISR()` ("How to use it"), since avr-libc's start-up code
sends an unbound vector to the reset address and the program restarts.

The rest of this page, in order: the documents of record; what the
silicon does (the clock, the four waveform modes, the three
synchronization disciplines, double buffering and AUPDATE, the inputs,
the delay block, dithering, the outputs, the routes, the events, and
the errata with what the driver does about each); the types and verbs;
how to use it; the bench findings on the AVR128DB48, then the
AVR128DA48; and what is not covered.

## Documents of record

AVR128DB28/32/48/64 data sheet DS40002247B (TCD
chapter 25, PORTMUX 17.5, EVSYS 16 generators 0xB0-0xB3 / users, CLKCTRL
12.3.5, electricals 39.10.5), errata DS80000915F (the DB's: 2.14.1-2.14.3,
2.5.3, 2.5.4) and DS80000882C (the DA's: 2.13.1-2.13.3, 2.4.1). Driver:
[`avrxt/tcd.hpp`](../../brio/avrxt/tcd.hpp)
(`Tcd<0>`, `TcdPwm<route>`; the whole header is gated on the device
header's `TCD0`, so on a part without the TCD it is includable and
names nothing), the TCD event vocabulary in `avrxt/evsys.hpp`, the PLL
in `avrxt/clock.hpp` (gated likewise on its status bit). Reference
test: `test_avr_tcd` (a letter is one command key of the suite's
console and the group of verdicts it runs; this suite's `z` runs its
letters `a` to `l`).

## What the silicon does

One instance, TCD0, on every package of both families, the AVR DA
and the AVR DB. A 12-bit
counter in a clock domain asynchronous to CLK_PER, two compare/capture
units each with a waveform output (WOA, WOB), two more outputs that
copy one of them (WOC, WOD), two event inputs with ten fault-handling
modes, two capture registers, a fractional-frequency (dither)
accumulator, four event generators and two interrupt vectors. It is
the only consumer of the PLL on this silicon, and therefore the only
way to run a timer above CLK_MAIN's 24 MHz ceiling.

**The clock.** CLK_TCD comes from OSCHF, the PLL, EXTCLK or CLK_PER,
then through SYNCPRES (1/2/4/8) into the synchronizer clock and
through CNTPRES (1/4/32) into the counter clock, so the counter runs
at `source / (SYNCPRES x CNTPRES)`. The synchronizer clock is what the
input processing logic and the delay block run on; a third prescaler
(DLYPRESC) divides it again for blanking and the programmable output
event, which last DLYPRESC x (DLYVAL + 1) synchronizer cycles - one
prescaled tick more than 25.3.4.1's formula (measured below;
`delay_cycles()` returns the measured one). A TCD clocked from anything
but CLK_PER does not move when the main prescaler does.

**The four waveform modes** (25.3.3.2), each a walk of the same four
states - dead-time A, on-time A, dead-time B, on-time B - with the
four compare values marking the boundaries:

| Mode | Counter | Cycle in counter ticks | WOA high | WOB high |
|------|---------|------------------------|----------|----------|
| One ramp | 0..CMPBCLR, one reset | CMPBCLR + 1 | CMPACLR - CMPASET | CMPBCLR - CMPBSET |
| Two ramp | 0..CMPACLR, 0..CMPBCLR | (CMPACLR + 1) + (CMPBCLR + 1) | CMPACLR - CMPASET | CMPBCLR - CMPBSET |
| Four ramp | 0..each compare in turn | the four compares plus four | CMPACLR + 1 | CMPBCLR + 1 |
| Dual slope | CMPBCLR down to 0 and up | 2 x (CMPBCLR + 1) | 2 x CMPASET | 2 x (CMPBCLR - CMPBSET + 1) |

Every one of those columns is measured, to the tick, by the reference
test. The dual-slope row is the one place where the bench corrects the
chapter: 25.3.3.2.4 prints `T = (2 x CMPBCLR + 1) / f`; the silicon
runs `2 x (CMPBCLR + 1)` counter ticks at every geometry tried - the
ramp down and the ramp up are each CMPBCLR + 1 ticks long, like every
other mode's ramp. `tcd_cycle_ticks()` returns the measured number.

Ordering facts of One Ramp mode: a match with CMPBCLR clears every
output, so a compare bigger than CMPBCLR never has its effect (WOA
then runs to the end of the cycle); a CMPACLR smaller than CMPASET has
no effect at all (same result); and CMPBSET below CMPASET makes the two
on-times overlap, which is exactly what the complementary pair must
avoid. In Dual Slope mode CMPACLR is unused - it can be written, it
reads back, and nothing moves.

**Three synchronization disciplines** (25.3.3.1), and they are the
whole shape of the driver:

1. **ENABLE** (CTRLA bit 0) may only be written while STATUS.ENRDY is
   1. Writing it closes ENRDY until the value has crossed into the TCD
   domain.
2. **The CTRLE strobes** (SYNC, SYNCEOC, RESTART, SCAPTUREA/B, DISEOC)
   and the AUPDATE path may only be issued while STATUS.CMDRDY is 1;
   the double-buffered registers (CMPxSET/CLR, DLYCTRL/DLYVAL,
   DITCTRL/DITVAL, DBGCTRL) are written under the same flag. CTRLE is
   a strobe register: it clears itself when the command is sent.
3. **The static registers** (CTRLB, CTRLC, CTRLD, EVCTRLA/B,
   INPUTCTRLA/B, FAULTCTRL and every CTRLA bit except ENABLE) cannot
   be written while the TCD is enabled.

FAULTCTRL is additionally under Configuration Change Protection (IOREG
key). The two CAPTURE registers are read low byte first, and the read
of the high byte is what releases the buffer for the next capture.

**Double buffering and AUPDATE.** The four compares reach the TCD
domain on a SYNC strobe, at the end of the next cycle on SYNCEOC, or -
with CTRLC.AUPDATE set - automatically at the end of the cycle the
moment CMPBCLR's high byte is written. That last one is the PWM
update path: write the new duty compares, then write CMPBCLR (even
unchanged) and the whole set lands together on a cycle boundary.
CTRLC.FIFTY mirrors a write to either SET register into both, and
either CLR register into both.

**The inputs.** Two event users, each with its own EVCTRL (enable,
capture-as-well-as-fault, edge/level polarity, and a qualifier: plain,
a four-counter-cycle digital filter, or ASYNC) and its own INPUTCTRL
(one of eleven input modes). The modes are not all legal in all
waveform modes - table 25-5 - and the driver enforces the table.
Modes 1/2/3/5/6 execute "the opposite compare cycle", which One Ramp
mode does not have; Dual Slope mode keeps only 0, 4 and 7, and errata
2.14.3 takes 7 away there as well, leaving 0 and 4.

**Input blanking and the programmable output event** share DLYCTRL -
one trigger (a compare match), one prescaler of the synchronizer
clock, one 8-bit value - so they are one choice, not two features. The
driver makes that a single enum field, which is the refusal.

**Dithering** adds DITHER/16 of a counter tick to a chosen part of the
cycle at every accumulator overflow. Where table 25-7 says the
addition to the cycle is 0 (one/two-ramp with a dead-time selection)
the compensation is taken out of the following output state instead:
the cycle length does not move, the duty does. Not supported at all in
Dual Slope mode.

**Outputs.** FAULTCTRL.CMPxEN enables an output on its pin and
FAULTCTRL.CMPx is the level that output takes while a fault is active.
CTRLC.CMPCSEL/CMPDSEL pick whether WOC and WOD copy waveform A or B.
With CTRLC.CMPOVR the four cycle states drive the two waveforms
directly from CTRLD (tables 25-12 and 25-13) - which also makes each
dead time individually visible on a pin, and is how the reference test
measures them.

**Routes** (PORTMUX.TCDROUTEA), exactly the device headers' own enums
with the pin-level bonding facts their comments carry. There is no
pinless route code: a TCD with no output enabled in FAULTCTRL is the
pinless configuration.

| Route | WOA | WOB | WOC | WOD | Packages |
|-------|-----|-----|-----|-----|----------|
| DEFAULT | PA4 | PA5 | PA6 | PA7 | all |
| ALT1 | PB4 | PB5 | - | - | 48-pin (WOC/WOD pinless) |
| ALT1 | PB4 | PB5 | PB6 | PB7 | 64-pin |
| ALT2 | PF0 | PF1 | - | - | 28-pin (WOC/WOD pinless) |
| ALT2 | PF0 | PF1 | PF2 | PF3 | 32/48/64-pin |
| ALT3 | PG4 | PG5 | PG6 | PG7 | 64-pin only |

**Events.** Generators: CMPBCLR, CMPASET and CMPBSET (a pulse one
CLK_TCD_CNT period long, at the matching compare) and PROGEV (one
CLK_TCD_SYNC period, from the delay block). Users: input A and input
B. Two interrupt vectors: TCD0_OVF (once per TCD cycle) and TCD0_TRIG
(TRIGA and TRIGB, one flag each, both write-one-to-clear).

**The errata, and what this driver does with each.**

| Item (DB / DA) | What it says | Here |
|----------------|--------------|------|
| 2.14.1 / 2.13.1 | ASYNC input events are missed when CNTPRES != DIV1 (DB A4/A5, fixed on B0; DA every revision) | not refused (it is fixed on B0): documented in the header, the workaround named - divide with SYNCPRES instead. Not reproduced on this die, see below |
| 2.14.2 / 2.13.2 | on any alternate route CMPAEN gates all four outputs, no workaround (DB A4/A5, fixed on B0; DA every revision) | not refused (rev-dependent): stated in the header's opening and here. Measured: on ALT2 a WOB-only configuration drives nothing at all |
| 2.14.3 / 2.13.3 | input mode 7 (WAITSW) does not work with CMPASET = 0 or in Dual Slope mode - every revision of both families | refused, at compile time by `init<cfg>()` and at run time by `init(cfg)`. Neither half could be provoked on this die, see below |
| CLKCTRL 2.5.3 / 2.4.1 | PLLS never sets with RUNSTDBY = 1 and no requester | measured (see [clkctrl.md](clkctrl.md)) |
| CLKCTRL 2.5.4 (DB only) | the PLL will not run from an XOSCHF crystal, only from an external clock | `Pll::start` refuses that combination and writes nothing |

## Types and verbs

| Entity | Verbs |
|--------|-------|
| `TcdConfig` | `route` (`TcdRoute`: def, alt1, alt2, alt3); `clock` (`TcdClock`: oschf, pll, extclk, clkper), `sync_prescaler` (`TcdSyncPrescaler` div1/2/4/8), `count_prescaler` (`TcdCountPrescaler` div1/4/32); `waveform` (`TcdWaveform`: one_ramp, two_ramp, four_ramp, dual_slope); the four compares `compare_a_set`/`compare_a_clear`/`compare_b_set`/`compare_b_clear`; `compare_override`, `auto_update`, `fifty_percent`, `wo_c`/`wo_d` (`TcdWaveformSelect`), `compare_a_value`/`compare_b_value` (CTRLD nibbles); `input_a`/`input_b` (`TcdEventInput`); `enable_woa..wod` and `fault_woa..wod`; `delay` (`TcdDelaySelect`: off, input_blanking, output_event), `delay_trigger`, `delay_prescaler`, `delay_value`; `dither_select`, `dither`; `debug_run`, `fault_on_debug`, `enable` |
| `TcdEventInput` | `enable` (TRIGEI), `action` (`TcdEventAction`: fault, capture), `rising` (EDGE), `config` (`TcdEventConfig`: neither, filter, async), `mode` (`TcdInputMode`: none, jump_wait, exec_wait, exec_fault, freq, exec_dead_time, wait, wait_sw, edge_trig, edge_trig_freq, level_trig_freq) |
| `Tcd<0>` configuration | `init<cfg>()` / `init(cfg)` -> bool (disables under ENRDY, writes every static register with the peripheral down, loads the double buffers, claims the enabled output pins, enables under ENRDY), `release()` (down, every output released in FAULTCTRL, the pins back to PORT inputs, the route back to DEFAULT) |
| discipline 1 | `enable()`, `disable()`, `enabled()`, `enable_ready()`, `wait_enable_ready(spins)` |
| discipline 2 | `command_ready()`, `wait_command_ready(spins)`, `sync()`, `sync_at_end()`, `restart()`, `software_capture_a()`/`_b()`, `disable_at_end()` |
| discipline 3 (static, refused while enabled) | `waveform(w)` / `waveform()`, `clock(c, s, p)` / `clock()`, `input_mode_a(m)` / `_b(m)`, `event_input_a(e)` / `_b(e)`, `output_control(override, auto_update, fifty, c, d)`, `output_values(a, b)`, `delay(sel, trig, pre, value)`; `fault_control(...)` (CCP) is writable any time but only means anything while the TCD is down |
| double buffers | `compare_a_set(v)`/`compare_a_clear(v)`/`compare_b_set(v)`/`compare_b_clear(v)` and their readbacks (values masked to 12 bits), `dither(v)` / `dither()` |
| captures | `capture_a()`, `capture_b()` (low byte then high byte, the pair performed inside) |
| status, flags, interrupts | `take_pwm_activity()` / `clear_pwm_activity()`, `ovf_flag`/`trig_a_flag`/`trig_b_flag`, `clear_ovf`/`clear_trig_a`/`clear_trig_b`/`clear_flags`, `enable_ovf_interrupt`/`enable_trig_a_interrupt`/`enable_trig_b_interrupt`, ISR bodies `ovf()` (TCD0_OVF_vect) and `take_triggers()` (TCD0_TRIG_vect) |
| events | `input_a_on(channel)` / `input_b_on(channel)` / `input_a_off()` / `input_b_off()`; the types `CmpBClrEvent`, `CmpASetEvent`, `CmpBSetEvent`, `ProgEvent`, `InputA`, `InputB` |
| readback | `route()`, `claimed_outputs()`, `input_blanking_enabled()`, `output_event_enabled()`, `delay_cycles()`, `fault_control()` |
| helpers | `tcd_route_exists`, `tcd_pin(route, output)`, `package_pins` (the device tables'), `tcd_sync_divisor`/`tcd_count_divisor`/`tcd_delay_divisor`, `tcd_sync_hz`/`tcd_counter_hz`, `tcd_cycle_ticks`, `tcd_input_mode_valid`, `tcd_dither_cycle_cost`, `tcd_config_valid`, `tcd_compare_max` |
| `TcdPwm<route>` | `init(clock, TcdPwmConfig)` -> bool, `serves`/`prepare`/`commit`/`fail_over` (a ClockUser, below), `duty(ticks)` -> bool / `duty()`, `max()`, `period_ticks()`, `dead_ticks()`, `counter_hz()`, `cycle_hz()`, `sync()`, `sync_at_end()`, `start()`, `stop()`, `stop_at_end()`, `release()` |

**`TcdPwm` under a dynamic clock.** Only a running task on a TCD
clocked from CLK_PER has anything to follow. One on OSCHF, the PLL or
EXTCLK does not move with the main prescaler, and one released (or
never started) owns no timer: those answer `ready` and their `commit()`
writes nothing - the bare resource may be driving the same TCD by then.
So does a task whose TCD no longer holds what the task wrote, which it
reads from the TCD itself: CTRLA's clock and prescalers (ENABLE aside,
so a stopped task is still the task's), one ramp in CTRLB, CTRLC's
output plumbing, FAULTCTRL's outputs and fault levels, and CMPBCLR
(the cycle minus one). A program that hands the TCD to the bare
resource, or reconfigures one of these through it, needs no
`release()` for the task to stand aside; a configuration equal in all
of them - the same complementary pair by another name - is taken for
the task's.
For the rest, `serves(hz)` is true for every rate (the configuration is
given at run time) and:

- with a rate in hertz, `prepare(hz)` answers `cannot` where `init()`
  would refuse the configuration at `hz` with the dead times a round
  keeps (below) - a period outside 4 to 4096 counter ticks, or one too
  short for the two dead times (`tcd_pwm_period`, checked at compile
  time against a transcription of `init()`'s arithmetic) - so the round
  is refused before anything moves, and `ready` otherwise (the counter
  runs free, nothing is in flight); `commit(hz)` re-derives the
  geometry (the period, the dead times and the duty kept, below) and
  writes the four compares and nothing else, through the double buffer
  (25.3.3.1): the update the commit requests loads them at the end of
  the cycle in progress (AUPDATE's CMPBCLR high-byte write, or a SYNCEOC
  strobe), or the next enable of a TCD the program stopped loads them,
  the TCD staying off (a disabled TCD takes its compares with no CMDRDY
  wait, as the initialization does, 25.3.2). An update the program
  requested before the commit (a `duty()` under AUPDATE, its own
  `sync_at_end()`) is pending in the cycle the commit runs in; the CMDRDY
  wait before each compare is what keeps it from loading a mix of old and
  new compares, or a compare between its two byte stores (no TEMP among
  the compares, 25.4, so no order of whole registers could cover that):
  an end-of-cycle request holds CMDRDY shut until the request has been
  taken with the buffers' values - before the end of the cycle - so the
  first write waits for that, and every write after it goes to a buffer
  only the commit's own update loads (both measured, letter o legs 8 and
  9, below). The compares are written CMPASET,
  CMPACLR, CMPBSET, then CMPBCLR, the request under AUPDATE. A round
  changes the counter's rate and nothing else the TCD holds, so no
  static register is written and the TCD is never disabled: what the
  program set beside the task through the resource - an event input and
  its mode (a fault input), the delay block, the dither, the interrupt
  enables - stays. It waits for ENRDY first (after `stop_at_end()` ENRDY
  stays low until the TCD is down, 25.5.5), then, where the TCD runs, for
  CMDRDY before each compare; where a CMDRDY window never opens, every
  figure stays as it
  was and `fail_over()` answers false. Between the switch and the end
  of that cycle the old geometry runs at the new rate: a round that
  raises CLK_PER shortens the dead times in time for that stretch, the
  one place a round does not keep them (the switch moves the counter
  before any user is told; stop the bridge around such a round where
  that margin matters);
- with a period in ticks, the geometry is the program's in ticks: no
  register depends on the rate while the dead times stand, and a round
  to a faster counter, where they must grow, rewrites them, or is
  refused where they no longer fit the period;
- at a rate `prepare()` would refuse - a commit with no `prepare()`
  before it - `commit()` writes no register, and `fail_over(hz)`, the
  forced commit after a crystal's failure, answers false, so the
  clock's `follow_failure()` says `failed` rather than leave a stale
  period unsaid.

**The duty across a round.** In one ramp WOA's on-time is CMPACLR -
CMPASET counter ticks of a cycle CMPBCLR + 1 ticks long (25.3.3.2.1),
so the fraction of the cycle the high side conducts - what a half
bridge's output follows - is the duty over the period. A round with a
rate in hertz keeps the cycle's length in time, and keeps that fraction
too: the new duty is the duty the program set, scaled by the new period
over the period it was set at, rounded to the nearest tick, and clipped
to the new `max()`. The duty the program set is the last `duty(v)`, or
the configured `duty_ticks` (half of `max()` when 0) where `duty()` was
never called; the task keeps it with the period it was set at and
scales every round from it, so a round trip back to the same period
gives it back exactly (20 kHz, 60 ticks of dead time: `duty(270)` at
24 MHz is 135 at 12 MHz and 270 again at 24), whatever a round between
clipped. A `duty()` the program calls between rounds replaces it - the
clipped value itself included (a period of 1000 ticks with 100 of dead
time from 12 MHz: 200 at 24 MHz and `max()` 600, `duty(700)` clipped to
600 there and 700 again at 12; `duty(600)` asked at 24 is 600 at 12).
Under a dynamic clock the commit writes the compares too, so `duty()`
is called from main context, as the commit is.

**The dead times across a round.** A dead time is a shoot-through
margin: the gate driver's turn-off, in nanoseconds. A round keeps each
one never shorter in time than configured: at a counter rate f, the
configured `dead_time_ticks` asked at the rate f0 of `init()` becomes
ceil(dead x f / f0) ticks - the same time rounded up to a whole tick.
With a rate in hertz they follow the counter as the cycle does (60
ticks at 24 MHz are 30 at 12 and 60 again at 24; 45 ticks at 12 MHz are
90 at 24); with a period in ticks they only grow (the program's ticks
stand where the counter slows). Where the dead times so kept do not fit
the period - two of them and two ticks over it, as at `init()` - the
round is refused before the switch (20 kHz with 599 ticks at 24 MHz:
300 at 12 MHz, and 2 x 300 + 2 = 602 over the 600-tick cycle). Only an
`init()` under the dynamic clock records f0; a task only ever started
with a static clock's tag follows rounds with its dead times in ticks,
and one started with a static tag after an `init()` under the dynamic
clock scales them from that `init()`'s rate.
(The TCB tasks and `Heartbeat` started so follow none,
[tcb.md](tcb.md), [tca.md](tca.md).)

In every case `counter_hz()` and `cycle_hz()` tell the counter's rate
at the rate in force with the registers in force: a commit moves the
counter's rate even where it writes no register. `prepare()` never
waits; a `commit()` and a `fail_over()` that rewrite the compares wait
in bounded polls (`tcd_sync_spins` reads each): ENRDY once, out to the
end of a cycle `stop_at_end()` left in flight, then CMDRDY before each
compare and the strobe. A task whose TCD no longer holds what it wrote
is not followed, and the commit that finds it so drops the task's
geometry (a new `init()` takes it back), so a TCD later put back as the
task had it is never the task's again with figures of the old rate.

An `init()` refused under a dynamic clock leaves the task as it was.
Refused for its rate, it writes nothing. Refused by the resource after
the figures were computed (`Tcd<0>::init()`: an output the route does
not bond, an ENRDY window that never opened), the figures kept before
it are put back where the TCD still runs; where the TCD was left off,
the task is not running any more, and a round neither asks it nor
writes it.

`tcd_config_valid()` is the one place the legality lives: the route
must exist on this package, every ENABLED output must have a bonded
pin, both input modes must be valid for the waveform mode, input mode
7 needs a non-zero CMPASET, dithering is refused in Dual Slope mode,
and no compare may exceed 12 bits. `init<cfg>()` turns each of those
into its own diagnostic; `init(cfg)` returns false and writes nothing.
The runtime compare setters MASK to 12 bits instead of refusing - they
are the hot path of a PWM loop.

## How to use it

**A complementary pair with dead time** - the task, and the reason
this timer exists:

```cpp
#include "avrxt/tcd.hpp"
using Pwm = brio::TcdPwm<brio::TcdRoute::def>;          // WOA on PA4, WOB on PA5
Pwm::init(clock, {.clock = brio::TcdClock::clkper,
                  .hz = 20'000, .dead_time_ticks = 60, .auto_update = true});
Pwm::duty(Pwm::max() / 4);        // with auto_update, it lands at the end of the cycle
```

**The same pair above CLK_MAIN**, clocked by the PLL (the PLL's only
consumer; OSCHF must be at 16-24 MHz first, and its rate is what the
task is told):

```cpp
brio::Oschf::set_hz(24'000'000);
brio::Pll::start(brio::PllSource::oschf, brio::PllMultiplier::x2);   // 48 MHz
Pwm::init(clock, {.clock = brio::TcdClock::pll, .source_hz = 48'000'000,
                  .hz = 100'000, .dead_time_ticks = 24});
```

**A fast emergency stop with no CPU in the path** - an event input in
mode 4 deactivates both outputs to their FAULTCTRL levels for as long
as the event is active, and ASYNC makes it immediate:

```cpp
brio::EventChannel<2>::source(brio::EvAcOut<0>{});      // a comparator, say
brio::Tcd<0>::init({.clock = brio::TcdClock::clkper,
                    .compare_a_set = 60, .compare_a_clear = 600,
                    .compare_b_set = 660, .compare_b_clear = 1199,
                    .input_a = {.enable = true, .config = brio::TcdEventConfig::async,
                                .mode = brio::TcdInputMode::freq},
                    .enable_woa = true, .enable_wob = true});
brio::Tcd<0>::input_a_on(brio::EventChannel<2>{});
```

**Reading the counter** - it lives in another clock domain, so it is
captured, never read:

```cpp
Tcd<0>::software_capture_a();          // strobe, then wait for CMDRDY (both inside)
const uint16_t now = Tcd<0>::capture_a();
```

**The chapter's PWM capture** (example 25-3): both event inputs on ONE
channel, opposite edges, and the two captures bracket the on-time.

```cpp
Tcd<0>::event_input_a({.enable = true, .action = brio::TcdEventAction::capture,
                       .rising = true, .mode = brio::TcdInputMode::none});
Tcd<0>::event_input_b({.enable = true, .action = brio::TcdEventAction::capture,
                       .rising = false, .mode = brio::TcdInputMode::none});
Tcd<0>::input_a_on(ch); Tcd<0>::input_b_on(ch);
const uint16_t on_time = Tcd<0>::capture_b() - Tcd<0>::capture_a();
```

**The two vectors**, bound by the app as always:

```cpp
ISR(TCD0_OVF_vect)  { brio::Tcd<0>::ovf(); ... }
ISR(TCD0_TRIG_vect) { const auto t = brio::Tcd<0>::take_triggers(); if (t.a) ... }
```

## Bench findings (`test_avr_tcd`, rev A5, no wires)

The measurement rig: WOA..WOD on the DEFAULT route are read back as
pin EVENTS into TCB meters, the TCD's own CMPBCLR event is the cycle
counter, and PD3/PD4 driven from PORT are the two input-event sources.
For every formula test the TCD is clocked from CLK_PER with both
prescalers at DIV1, so one counter tick IS one CLK_PER tick and the
chapter's equations are checked in whole ticks.

**The waveform formulas are exact, with zero spread.** Every row of
the table above measured min = max = the predicted value over eight
consecutive cycles: one ramp 1200/300/499, two ramp 1400/399/699,
four ramp 1000/200/400, dual slope 1200/400/400 and 2000/300/1400.
Same for the ordering cases: CMPACLR > CMPBCLR gives WOA = CMPBCLR -
CMPASET = 1099, CMPACLR < CMPASET gives 799, CMPBSET < CMPASET gives
WOB = 1149 overlapping WOA's 300.

**Dual slope runs one tick longer than the chapter says**, at both
geometries tried: `2 x (CMPBCLR + 1)`, not `2 x CMPBCLR + 1`. WOB's
high time carries the same +1: `2 x (CMPBCLR - CMPBSET + 1)`.

**The dead times are directly measurable** through CMPOVR + CTRLD:
CMPAVAL = 0b0001 puts WOA high in dead-time A only and CMPBVAL =
0b0100 puts WOB high in dead-time B only. Two ramp measured DTA = 101
= CMPASET + 1 and DTB = 201 = CMPBSET + 1; four ramp 100 and 300.

**The prescalers multiply exactly**: SYNCPRES x CNTPRES over 1, 2, 4,
8, 4, 8, 32 and 128 gives a 300-tick cycle measured at 300, 600, 1200,
2400, 1200, 2400, 9600 and 38400 CLK_PER ticks.

**A TCD on OSCHF is immune to a main-clock commit and a TCD on
CLK_PER is not** - both sides measured under a live 24 -> 12 -> 24 MHz
switch: on OSCHF the period stays 50 us and the tick count halves;
on CLK_PER the tick count stays 1200 and the period doubles to 100 us.
(OSCHF measured 1202 ticks against the crystal's 1200: -0.17 %.)

**The PLL on the wire.** Every leg runs from the same
oscillator, so the ratios are the multipliers themselves, free of
OSCHF's own error. A 3200-tick TCD cycle measured in CLK_PER ticks:
OSCHF 16 MHz 4808, x2 2404, x3 1603; OSCHF 24 MHz 3205, x2 1602. That
is MULFAC 2x = 2.000, 3x = 2.999 and 2.001 - and 16 MHz x3 and 24 MHz
x2 land on the same 1603/1602 ticks, the same 48 MHz. PLLS sets within
one read of the TCD being enabled on the PLL, and reads 0 whenever
nothing requests it.

**CLKCTRL errata 2.5.3 and 2.5.4 both observed.** With RUNSTDBY = 1
and the TCD down, PLLS stays 0 through 65535 polls; enabling the TCD
on the PLL sets it immediately. With this board's XOSCHF in crystal
mode, `Pll::source_ok(xoschf)` is false and `Pll::start(xoschf, ...)`
returns false leaving PLLCTRLA untouched.

**TCD errata 2.14.2 is real and route-specific.** On the DEFAULT route
a CMPBEN-only configuration drives WOB normally (423 edges in 20 ms).
The same configuration on ALT2 drives NOTHING (0 edges, the pad held
by its pull-up); adding CMPAEN brings WOB back (402 edges).

**Capture.** Software captures 2 ms apart advance by 188 counter ticks
at 93750 Hz, to the count - after the first one or two intervals,
which run twenty-odd counts long. A capture register is BLOCKED for a
new value until its high byte is read, so the first read of a fresh
sequence hands back whatever it was blocked on (the suite's priming
read returned 203, a value captured in the previous test): a capture
sequence needs one discarded read. The chapter's PWM-capture example
works exactly as printed - both inputs on one channel with opposite
edges gave CAPTUREA = 203 for CMPASET = 200 and CAPTUREB = 803 for
CMPACLR = 800, four times running: the SAME +3 counter-tick offset on
both (the pin event's trip through EVSYS and the capture
synchronizer), so their difference is the on-time to the tick, 600,
agreeing with the pulse-width meter.

**Input modes.** Mode 0 leaves the counter alone and still captures.
Mode 4 stops both pins dead while the level is held and keeps the
cycle rate (17 vs 16 cycles per 20 ms). Mode 10 stops WOA alone and
leaves WOB running. Modes 8 and 9 cut a 12000-tick on-time to 3032 on
the cycle that takes the edge; mode 9 leaves the cycle count untouched
where mode 8 does not. Mode 7 halts the counter (0 cycles per 20 ms),
STAYS halted after the input is released, and only a RESTART strobe
brings it back.

**STATUS.PWMACT follows the waveform generator, not the pad.** With
mode 4 holding both pins provably still for 12 ms, PWMACTA/B still
read 1 after a clear; with the TCD disabled the same clear holds at 0.
The W1C is sound - the detector simply watches the generated waveform
behind the fault override. To ask about the pad, read the pin.

**The asynchronous override is immediate.** With CLK_TCD_SYNC =
CLK_PER / 8, the synchronous path takes 14 CLK_PER ticks from the PORT
store that raises the level to WOA's falling edge; ASYNCON takes -3 -
the override lands before the counter read that follows the store. The
differential is 17 ticks, about two synchronizer cycles, which is the
chapter's "two/three clock cycles on the TCD synchronizer clock".

**The digital filter and input blanking work as specified.** With
CLK_TCD_CNT = 93750 Hz (four cycles = 43 us) a 5 us pulse is rejected
and a 400 us pulse passes. A blanking window of DIV8 x 150 - 1208
CLK_TCD_SYNC cycles, 403 us - triggered from CMPASET swallowed 4 out of
4 events placed inside it and honoured 4 out of 4 placed after it.

**The delay counter counts DLYVAL + 1 prescaled ticks** (`test_avr_tcd`
l). PROGEV triggered at CMPASET, measured from WOA's rising edge on a
TCB at CLK_PER = CLK_TCD_SYNC: DIV1 x 200 fires 201 ticks later, DIV2 x
200 402, DIV4 x 100 404, DIV8 x 50 408 - DLYPRESC x (DLYVAL + 1) with no
skew left between the pin path and the event path, every run of ten.
25.3.4.1 writes DLYPRESC x DLYVAL; the blanking window runs on the same
counter ("the same logic"), and `delay_cycles()` reports the measured
length.

**FIFTY with AUPDATE: one write lands the pair** (`test_avr_tcd` l).
Two ramps with both CLR registers at 599 (cycle 1200, WOA high 499):
with FIFTY a write of CMPACLR = 899 alone reads back in CMPBCLR too
(25.5.3), and with AUPDATE that write - its high byte - requests the
end-of-cycle synchronization, so the cycle becomes 1800 and both
outputs' on-time 799. FIFTY without AUPDATE mirrors the register and
moves nothing on the pins.

**Dithering is exact.** One ramp, DITHERSEL = on-time B, DITHER = 8:
32 consecutive cycles summed to 19216 ticks = 32 x 600 + 16, and the
individual cycles are 600 or 601 - the accumulator adds exactly
8/16 of a tick per cycle. DITHERSEL = dead-time B on the same
geometry: the 32 cycles sum to exactly 32 x 600 and it is on-time B
that alternates 399/398, which is table 25-7's "0 additional cycles,
compensated by shortening the following output state" measured.

**The output plumbing.** CMPOVR + CTRLD inverts WOA (900 = cycle -
on-time) while leaving WOB alone; WOC and WOD carry whichever waveform
CMPCSEL/CMPDSEL name, and swapping the two selectors swaps the two
measured on-times. A held fault drives each pin to its FAULTCTRL CMPx
level, both ways round. DISEOC takes the TCD down at the end of the
cycle with the output stopping cleanly and ENRDY open again
afterwards. AUPDATE is exactly what the register says: a new CMPACLR
alone changes nothing (WOA stays 300 ticks over 5 ms), and writing
CMPBCLR - even to the value it already had - is what makes the pair
land (800 ticks).

**The two vectors.** 100 CMPBCLR events in 100 ms at a 1 kHz cycle and
100 OVF interrupts, one per cycle; 10 edges on input A gave exactly 10
TRIGA interrupts and 6 on input B exactly 6 TRIGB; with the TCD
disabled and the flag cleared, zero interrupts in 20 ms - the flags do
not storm.

**The synchronization windows are short.** With the TCD clocked from
CLK_PER, both ENRDY (after an ENABLE write) and CMDRDY (after a SYNC
strobe) read closed on the very next instruction and open again within
one further read: the discipline is real but costs nothing at this
rate. It is at a slow CLK_TCD that the bounded waits earn their keep,
which is why every verb that touches them returns a bool.

**It stops in STANDBY and POWER-DOWN, as 25.3.6 says, whatever its
clock does** (`test_avr_sleep` o). A one-ramp TCD0 overflowing every
43.7 ms (24 MHz / 8 / 32, 4096 counts) ends an IDLE sleep with its OVF
interrupt; in STANDBY it never fires and the 125 ms PIT backstop ends
the sleep, clocked from CLK_PER and from OSCHF kept running by the
oscillator's own RUNSTDBY alike, and in POWER-DOWN the same. The TCD
has no RUNSTDBY of its own, and an oscillator's does not lend it one.

**The ALT1 and ALT3 routes carry the waveform** (letter `m` on the
AVR128DB64 board, ten runs of ten): ALT1 on PB4..PB7 and ALT3 on
PG4..PG7, each pad's waveform measured on the pad itself - the
cycle CMPBCLR + 1 (1200), WOA's on-time 300 and WOB's 499 to the tick,
WOC carrying WOA's and WOD WOB's.

**On the AVR128DA48** (REVID 0x17, rev A7, the 24 MHz external clock as
CLK_PER, 5 V; `z` 256 verdicts, letters `f` and `j` twelve runs each):

- Every formula, discipline, capture and input-mode figure repeats the
  DB's to the tick. Its errata under their DA numbers: **2.13.2** not
  taken - ALT2's PF0/PF1 carry this board's 32.768 kHz crystal, which
  letter `a` never drives (`board::xosc32k`); **2.13.1 NOT reproduced**
  either (16/16 captures and 8/8 blocked on-times at CNTPRES 4 and 32,
  down to a back-to-back set/clear); **2.13.3 NOT provoked** (mode 7
  with CMPASET = 0 halts, holds and restarts like CMPASET = 300). The
  refusals stand on the DA for the same reason as on the DB.
- **`TcdClock::extclk` and the PLL from the external clock, measured.**
  The DA's external clock is CLK_PER here: a TCD on EXTCLK counts the
  3200-tick cycle as 3200 CLK_PER ticks, and on the PLL from it
  (`PllSource::xoschf`, SOURCE = 1, the DA's EXTCLK) x2 as 1600 -
  exact, every run, PLLS set. 2.4.1 (the DA's PLLS item) as the DB's
  2.5.3.
- **OSCHF reads the external clock's own rate** in letter f (24 MHz:
  3200 ticks of 3200; 16 MHz: 4800 of 4800) where the DB's read 3205:
  OSCHF is pulled onto the external clock while that clock is CLK_PER
  (clkctrl.md). The multiplier ratios are untouched - every leg runs
  from the one oscillator.
- **Letter j's WOC and WOD on the DEFAULT route's PA6/PA7**: WOC = A
  carries 300, WOD = B 499 and swapped 499/300, every capture to the
  tick, ten runs of ten. A board that loads PA7 runs letter j without
  them (the ALT2 route below).

**After an end-of-cycle request CMDRDY reopens before the cycle ends,
and a write made then does not ride the request** (`test_avr_tcd` o on
the AVR128DB64, ten runs each):

- leg 8: on a 43.7 ms cycle (SYNCPRES 8, CNTPRES 32, 4096 ticks), one
  whole cycle counted 24280 to 24282 turns of the letter's poll loop;
  SYNCEOC strobed at the boundary that count ended on, CMDRDY then read
  low for 20076 to 20079 turns of the same loop - about 83 % of the
  cycle, some 7 ms before its end, in every run;
- leg 9: the request made (SYNCEOC, or AUPDATE's CMPBCLR high-byte
  write), then `compare_a_clear()` of a longer WOA at once - its CMDRDY
  wait inside - and nothing more: WOA kept the old width in every run,
  300 CLK_PER ticks (not 500) at /1 on a 1200-tick cycle and 7680 (not
  11520) at /256 on a 120-tick one, both requests alike.

So the request is taken, with the buffers' values, when CMDRDY reopens,
and a compare written after the wait is loaded by the next update alone.
The driver relies on that (the compares' CMDRDY wait, above).

## Not covered yet

Driver gaps:

- **Usage types beyond the complementary pair.** `TcdPwm` is the one
  task built. The four-ramp bridge drive, the dual-slope resonant
  converter and a capture instrument over the two capture units are
  deliberately NOT built: they are born with their first user (the
  Multislope application is the expected one). Everything they need is
  on the resource.
- **Pin-level bonding inside an existing port** is encoded from the
  device headers' own route comments (48-pin ALT1 and 28-pin ALT2 stop
  at WOB); anything finer than that waits for the per-family device
  tables, as everywhere else in this stratum.

Implemented but not bench-verified:

- **`TcdPwm` across a clock round:** `test_avr_tcd` n on the AVR128DB64
  would measure it: a period of 1200 ticks across 24 -> 12 MHz keeping
  1200 ticks on the wire, then 100 us, with `counter_hz()` 12 MHz and
  `cycle_hz()` 10 kHz, and back; a task stopped by `stop()`, and one by
  `stop_at_end()` with the round asked inside that cycle, off through
  the round with its period re-derived (600 ticks at 12 MHz); a released
  task neither vetoing the round nor writing the bare resource's
  1000-tick cycle.
- **The duty and the dead times kept across a round, a TCD handed over,
  a compare's read-back.** `test_avr_tcd` o on the AVR128DB64 would
  measure them: `duty(270)` and a configured `duty_ticks` 300 at 20 kHz
  read on WOA and WOB across 24 -> 12 -> 24 MHz (135 and 150 at 12 MHz,
  270 and 300 back, the dead times 60 -> 30 -> 60 read as cycle - WOA -
  WOB); 45 ticks of dead time started at 12 MHz, 90 at 24 (CMPASET read
  back 89); the bare resource's 1000-tick cycle on a TCD the task was
  started on and not released, neither vetoed (599 ticks of dead time,
  which 12 MHz cannot make) nor written (60 ticks); CMPBCLR written with
  no sync read back as written while the wire keeps the old cycle; a
  fault input (input A, mode 4) and the dither set beside the task, read
  back after a round each way and the fault still stopping WOA; a
  clipped duty coming back as the request (700 after 600 at 24 MHz) and
  a `duty()` of the clipped value taken as the new one (600).
- **A stopped task's compares landing at its enable, and a commit that
  meets a pending request:** `test_avr_tcd` n, legs 3 to 3c, would
  measure them (start() after the round at 12 MHz, a 600-tick cycle;
  with AUPDATE, two rounds while stopped, CMDRDY printed after the
  first, and start() at 24 MHz: cycle 1200, WOA 540, WOB 540, dead
  2 x 60; `duty()` twice on a stopped task, then start(): WOA the
  second; `duty()` under AUPDATE on a 1 ms cycle and the round at once:
  the new geometry on every cycle after the first).
- **A rate refused for its period, `fail_over()`'s false and `commit()`
  writing nothing:** `test_avr_tcd` n, legs 1 and 1b, on the AVR128DB64
  would measure them (5 kHz started at 12 MHz, 4800 ticks at 24: the
  round refused, then both verbs told 24 MHz directly, CMPBCLR read back
  and the cycle on the wire, `counter_hz()` at the rate told). The
  forced commit itself after a crystal's failure is not staged: the
  clock failure detector's test bit, as `test_avr_serial` E uses it,
  with this configuration, would.
- **An `init()` refused by the resource:** compile-verified only
  (`test/family_avrxt/clock_users.cpp`); an output the route does not
  bond (`.woc` on a 48-pin ALT1) over a running task would measure it.
- **`TcdClock::extclk` on the DB.** On the DB the field's EXTCLK is
  "External Clock or external crystal oscillator" (DS40002247 25.5.1),
  so a DB board's crystal clocks the TCD there (measured on the DA's
  external clock, above). `test_avr_clock` letters 8 and 9 run a TCD on
  it on the AVR128DB64 board, the DB board with the 32.768 kHz crystal
  those letters need; green there in the few whole runs of that suite's
  key `a` so far, short of the ten that would establish it.
- **The alternate-route erratum on ALT1.** On a board whose PF0/PF1
  carry a 32.768 kHz crystal (`board::xosc32k`: the AVR128DB64 and
  AVR128DA48 boards) letter `a` takes the erratum's two verdicts on
  ALT1 instead, WOB on PB5; green on the AVR128DB64 in the few whole
  runs of `z` so far, short of the ten that would establish it.
- **Letter `a`'s 64-pin route table.** ALT1's WOC/WOD on PB6/PB7 and
  ALT3 judged present, and a WOC on ALT1 accepted, from `package_pins`;
  green on the AVR128DB64 in the few whole runs of `z` so far, short of
  the ten that would establish it.
- **WOC and WOD on the ALT2 route, PF2/PF3.** No letter drives them:
  PF2/PF3 are the boards' standard I2C bus, and on the AVR128DB64 board
  they carry an EEPROM. What would measure them: letter j's WOC/WOD
  block with the route set to ALT2 and PF2/PF3 read back as pin events
  into the TCB meters (event channels 4 and 5), on a board with no
  device on the bus and its LED and button jumpers open.
- **Input modes 1, 2, 3, 5 and 6.** Exposed and validity-checked
  against table 25-5; their signatures need per-state discrimination
  that the wireless rig does not have, so none of them is measured.
- **Errata 2.14.1 could NOT be provoked on this die.** With CFG =
  ASYNC and CNTPRES at 4 and at 32, sixteen events of every length
  down to a back-to-back set/clear (~125 ns) reached BOTH the capture
  path (16/16 TRIGA) and the output-override path (8/8 on-times
  blocked in input mode 9). The erratum lists rev. A5 as affected and
  the bench chip is A5; the driver carries the item and names the
  workaround, and this page records the result as NOT REPRODUCED, not
  as absent. The suite prints what each prescaler leg loses and judges
  only the workaround (CNTPRES = DIV1, SYNCPRES for the division).
- **Errata 2.14.3 could not be provoked either.** With mode 7 and
  CMPASET forced to 0 through the raw verbs, the halt worked, it
  survived the input being released, and the RESTART strobe brought
  the counter back - the same behaviour as with CMPASET = 300. The
  refusal STANDS anyway: the item is listed for every revision of both
  families, including B0, and a driver that only works on the die in
  front of it is the failure mode this project is written against.
- **Errata 2.14.2 on B0 silicon.** It is fixed there; this bench
  cannot show the fixed behaviour, which is precisely why the driver
  does not refuse alternate routes.
- **DBGRUN and FAULTDET.** Both need a CPU halted in an OCD session;
  neither is reachable from a running suite.
