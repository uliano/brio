# TCA - the 16-bit timer/counter type A (AVR DA, DB and EA)

This document is for a programmer who needs a waveform from a timer:
PWM on up to six pins, a square wave of a chosen frequency, a period
with pulses at fixed points inside it, or a 16-bit count of events.
`Tca<n>` is the resource, the typed view of one instance (TCA0, and
TCA1 where the part has it), one function per register fact. Over it
sit the tasks (a task, in brio, is a driver layer with state of its own
over a resource, served from its peripheral's interrupt or called by an
active object; an active object is a component of a brio program with
its own event queue, served one event at a time by the kernel,
[learn/introduction.md](../learn/introduction.md)): `TcaPwm`, six 8-bit
PWM channels in split mode; `TcaPwm16` and `TcaPwmCentered`, three
16-bit channels of one period, edge- or centre-aligned;
`FrequencyGenerator`, a square wave on WO0; `Heartbeat`, a period with
an overflow interrupt and up to three pulses; and `EventCounter`, a
16-bit count of events. Each is a monostate (a class whose state is
static, with no instances): the program names the type and calls its
functions.

The smallest use, six LED channels in split mode, from "How to use it"
below:

```cpp
#include "avrxt/tca.hpp"
using PwmC = brio::TcaPwm<0, 'C'>;           // TCA0 -> PC0..PC5
PwmC::init();                                // split mode, div16 (~5.9 kHz), all dark
PwmC::duty<2>(64);                           // PC2 at 25 %
```

Line by line: the include brings in the driver; `PwmC` names the task
over TCA0 with its six waveform outputs routed to port C, pins 0 to 5;
`init()` resets the instance, writes TCA0's field of
PORTMUX.TCAROUTEA, puts the timer in split mode with both 8-bit
periods at 255 and the prescaler at its default `TcaClock::div16`,
makes PC0..PC5 outputs driven low and starts the counter, so the PWM
runs at CLK_PER / 16 / 256 (5859 Hz at 24 MHz); `duty<2>(64)` sets
channel 2, the pin PC2, high for 64 of every 256 counts. A duty of 0 or
255 turns the channel's waveform off and drives the pin low or high
from PORT, because split mode has no clean endpoints ("What the silicon
does").

What decides correctness even there:

- **The route is checked at compile time, the pins inside it are
  not.** `TcaPwm` static_asserts that TCA n has a six-channel route to
  that port on the package being compiled: TCA1's three-channel routes
  and a port the package does not have are compile errors. A port that
  exists but bonds fewer than six of the route's pins (TCA0 to PORTE on
  48-pin parts, PORTC on 28/32-pin parts, PORTF on 28-pin parts)
  compiles, and the missing channels drive nothing ("Types and verbs").
- **`init()` takes no clock.** The PWM frequency is whatever CLK_PER is
  divided by 16 and by 256, so the clock task runs first
  (`SysClock::init()`, [clkctrl.md](clkctrl.md)) for the rate in the
  comment, and every later change of CLK_PER moves the frequency:
  `TcaPwm` is not a ClockUser, a type a `DynamicClock` tells of a rate
  change through its `commit()` ([design/clock.md](../design/clock.md)).
- **`init()` takes the six pins and the instance.** It makes them
  outputs and moves TCA0's route; nothing checks that another driver
  uses those pins, or that another task already runs on TCA0 (a second
  task's `init()` resets the instance under the first).
- **`duty()` is a read-modify-write of CTRLB and a store into PORT,
  with no masking**, so one instance's channels are driven from one
  context: two contexts racing on CTRLB can lose a channel's enable
  bit.

`TcaPwm` enables no interrupt and needs no vector. The tasks that do
are the other prerequisite to know: `FrequencyGenerator` and
`Heartbeat` take the clock task's tag (`constexpr SysClock clock;`) and
compute their divisors from the rate the clock type claims, so their
`init()` comes after `SysClock::init()`; `Heartbeat::init()` enables
the overflow interrupt unless told not to, and the program must then
bind `TCAn_OVF_vect` with `ISR()` to its body `beat()` - an unbound
vector is avr-libc's `__bad_interrupt`, a `jmp 0`, and the program
restarts from its first instruction, without a hardware reset. The loads are active-high; an active-low one inverts
its pin with `Pin::invert(true)`.

The rest of this page, in order: the documents of record; what the
silicon does (the modes, the facts that matter to code, the AVR EA's
offer, what the TCA is not); the types and verbs with the route table;
how to use it, one example per task and one on the resource; the bench
findings on the AVR128DB48, the AVR128DA48 and the AVR64EA48; and what
is not covered.

## Documents of record

AVR128DB28/32/48/64 data sheet DS40002247B (TCA
chapter 23, PORTMUX 17.3.7, EVSYS 16 generators 0x80-0x8E / users
0x1A-0x1D), errata DS80000915F (2.12.1) and, for the DA parts,
DS80000882C (2.11.1, 2.11.2); for the AVR EA, AVR64EA28/32/48 data
sheet DS40002443A (TCA chapter 22, PORTMUX 17.3.7) and errata
DS80001048D (no TCA item). Complements: TB3217 "Getting
Started with TCA", AN2434 (quadrature decoding with CCL + TCA + TCB) -
see [vendor/README.md](vendor/README.md). Driver:
[`avrxt/tca.hpp`](../../brio/avrxt/tca.hpp) (the
`Tca<n>` resource and the tasks), the TCA event vocabulary in
`avrxt/evsys.hpp`. Reference test: `test_avr_timer` (a letter is one
command key of the suite's console and the group of verdicts it runs;
this suite's `a` runs every letter its image carries, and on the
AVR64EA48 the suite is two images, [README.md](README.md), "The group
axis").

## What the silicon does

Two instances, TCA0 and TCA1 (TCA1 on the 48/64-pin AVR DA/DB and on
every AVR EA package). One 16-bit counter
with a period register (`PER`), three compare channels (`CMP0..2`)
each with its waveform output (`WO0..2`), all double-buffered
(`PERBUF`, `CMPnBUF` with buffer-valid flags in `CTRLF`, copied at the
UPDATE condition unless `LUPD` locks it), direction control (`DIR`),
and a split mode that makes it two 8-bit timers with three compare
channels each (`WO0..5`).

Modes (`WGMODE`) and what defines TOP / the update point:

| Mode | TOP | WO behaviour | UPDATE at |
|------|-----|--------------|-----------|
| `NORMAL` | PER | none (compare flags/events only) | TOP |
| `FRQ` frequency | CMP0 | WOn toggles at each CMPn match: f = CLK_PER / (2 N (CMP0+1)), max CLK_PER/2; CMP1/CMP2 give phase-offset copies | TOP |
| `SINGLESLOPE` | PER | set at BOTTOM, cleared at match (CMPn = 0 -> static low, CMPn > TOP -> static high); f = CLK_PER / (N (PER+1)); up-count only | BOTTOM |
| `DSTOP` / `DSBOTH` / `DSBOTTOM` dual-slope | PER | up then down; cleared at match up, set at match down; f = CLK_PER / (2 N PER); OVF at TOP / both / BOTTOM | BOTTOM |

Split mode: two independent 8-bit down-counters (`LCNT`/`HCNT`,
`LPER`/`HPER`, `LCMPn`/`HCMPn`), single-slope only (cleared at BOTTOM,
set at match; max duty TOP/(TOP+1); CMPn = 0 or > TOP -> static low),
byte access, no buffering, no event actions; LUNF/HUNF underflow
interrupts, compare interrupts on the low half only. Switching
between normal and split needs ENABLE = 0 and a RESET command
(register meanings change, values do not).

Facts that matter to code:

- **Clock**: CLK_PER through a prescaler N = 1/2/4/8/16/64/256/1024
  (`CLKSEL`); the prescaled clock is also exported to the TCBs
  (`CLK_TCA`, [tcb.md](tcb.md)). Or events: `CNTA` user (0x1A/0x1C)
  with `EVACTA` = count on positive / any edge, count clock while the
  event is high, or direction from the event level (up when low);
  `CNTB` user (0x1B/0x1D) with `EVACTB` = restart on positive / any
  edge / while high, or direction too (both ORed: count up only when
  both low). Level actions are reliable only when the event is slower
  than the timer clock. Event inputs do nothing in split mode.
- **Double buffering is the way to change period/duty on the fly**:
  an unbuffered PER write below CNT makes the counter wrap to MAX
  first (odd waveform); buffered writes wait for UPDATE. `ALUPD`
  auto-locks the update until all used buffers are written (PER and
  the enabled CMPn), so a multi-register change lands in one period.
  The FRQ mode has no double buffering of its own period beyond CMP0BUF.
- **Commands (`CTRLESET.CMD`)**: UPDATE (forces the buffer copy,
  ignores LUPD), RESTART (CNT = 0 and all WO low - restarts the
  period), RESET (all registers to reset, only when disabled).
  Errata DB 2.12.1 (A4/A5) / DA 2.11.2 (every revision): a RESTART
  command or restart event in NORMAL/FRQ mode resets DIR to up - a
  down-counting FRQ user must rewrite DIR after every restart. The AVR
  EA keeps DIR (measured, below).
- **Output**: `CMPnEN` makes WOn override PORT.OUT in any waveform
  mode (pin must be an output; PORT `INVEN` inverts it); the endpoints
  of single-slope (0 = low, > TOP = high) are clean in normal mode -
  in split mode CMP > TOP is low, which is why the split-mode driver
  drives the endpoints from PORT. Routes (PORTMUX `TCAROUTEA`, 3 bits
  per instance, the whole group moves): TCA0 to PORTA/B/C/D/E/F/G
  pins 0..5; TCA1 to PORTB pins 0..5 (full), PORTC PC4..PC6 and PORTE
  PE4..PE6 (WO0..2 only), PORTG. On the AVR EA (DS40002443A 17.3.7)
  TCA1 routes to PORTB (code 0, 48 pins; on 28/32 pins the code stays
  in the header as "not connected to any pins" and is TCA1's reset
  value: it drives no pin until routed), PORTC PC4..PC6 (48 pins) and,
  on every package, PORTA PA4..PA6 (code 4) and PORTD PD4..PD6 (code
  5) - three-channel routes like PORTC; codes 2 and 3 are reserved
  there (PORTE and PORTG on the 64-pin DA/DB: the same number, another
  meaning, never written because the codes are taken by name).
- **CTRLC parks the waveform pins**: the CMPnOV bits (split:
  LCMPnOV/HCMPnOV) read the WO level any time and write it while the
  timer is disabled - the one handle on a parked pin between runs.
  Toward the CCL the output bypasses CMPnEN: a parked value feeds a
  LUT too.
- **The 16-bit registers of an instance share one TEMP register**
  (23.5.13): a main-context `count()`/`compare()` racing an ISR's
  16-bit access corrupts through it - such reads belong in a critical
  section or in the ISR alone.
- **Interrupts / events**: normal mode OVF (at TOP or BOTTOM
  depending on the mode) and CMP0..2 match, each a vector, each an
  event generator (`OVF_LUNF` 0x80/0x88, `CMPn_LCMPn` 0x84-86/0x8C-8E,
  one CLK_PER pulses); split mode adds HUNF (0x81/0x89) and loses the
  high-half compare flags. The event conditions are the flag
  conditions.
- `RUNSTDBY` keeps it counting in standby; `DBGRUN` under a debugger
  halt. Writing CNT has priority over count/clear/reload and is
  immediate.

**The AVR EA's offer against the DA/DB's** (DS40002443A ch. 22 is
the DB's chapter word for word; what moves is around it). Each item
used or declined:

| What the EA has | Used / declined, and why |
|---|---|
| TCA1 on every package, the 28/32-pin parts included | used: `Tca<1>`, its tasks, its event generators and the `tca1` LUT input exist wherever the header names TCA1 |
| TCA1's three-channel PORTA (PA4..PA6) and PORTD (PD4..PD6) routes on every package | used: the route table above; three channels, so `TcaPwm` refuses them and `TcaPwm16`/`TcaPwmCentered`/`FrequencyGenerator`/`Heartbeat` take them |
| TCA1's PORTB code kept as "not connected" on 28/32 pins, the reset value | used as a refusal: no route; TCA1 there feeds the CCL and the event system with no pin until a route is written |
| no RESTART-resets-DIR erratum (22.3.3.5 names the counter and the outputs) | measured: DIR survives a RESTART on rev B1; nothing to work around (no down-counting FRQ user exists on any die) |
| every event generator legal on every channel (16.5.2) | used through evsys.hpp: a TCA's OVF/CMP/HUNF event needs no channel parity there |
| CLK_PER at most 20 MHz, its supply grades the reader's (clkctrl.md) | a fact of the arithmetic: the tasks take the clock's rate, so every frequency and width is derived, not assumed |
| the rest - buffering, ALUPD, LUPD, split mode, the event actions, CLK_TCA to the TCBs, CTRLC parking, one TEMP per instance | used as on the DA/DB, the same code and the same costs: `init(cfg)` is one write per register, a buffered duty one 16-bit store, `TcaPwm::duty` one byte |

What the TCA is not: no input capture of any kind (a TCB captures,
optionally clocked by `CLK_TCA` and restarted with the TCA via
SYNCUPD, which is how a TCA period and a TCB capture stay in phase);
no fault/blanking inputs (TCD). TCA is the waveform and period
engine: PWM in 16 bits, frequency generation, a period that may be
counted in events, a heartbeat with up to three phase-related outputs
and an overflow event for the rest of the chip.

## Types and verbs

The resource, `Tca<n>` (n = 0, 1), in normal mode, and the tasks over
it; split mode is reached by the `TcaPwm` task through the resource's
`split()` view. All static (monostate); a task owns its instance.

| Entity | Verbs |
|--------|-------|
| `TcaConfig` | `mode` (`TcaMode`: normal, frequency, single_slope, dual_slope_top/both/bottom), `clock` (`TcaClock`: div1..div1024), `period` (PER), `compare0..2`, `outputs` (CMPnEN mask, pins driven as outputs), `route` (the PORTMUX group; the routes the driver knows are below), `event_a` (`TcaEventA`: none, count_posedge, count_anyedge, count_while_high, direction), `event_b` (`TcaEventB`: none, direction, restart_posedge/anyedge/while_high), `auto_lock_update`, `count_down`, `run_standby`, `debug_run` |
| `Tca<n>` | `init<cfg>()` / `init(cfg)` (disable, hard reset, route, drive outputs, configure, clear flags, enable; the compile-time form static_asserts the route), `enable`/`disable`, `clock(c)` (prescaler under run), `route(p)`, `reset` (disable + CMD RESET); `count`/`count(v)`, `period`/`period(v)`, `compare<ch>()`/`compare<ch>(v)` (immediate), `period_buffered(v)`, `compare_buffered<ch>(v)` (land at UPDATE), `update_pending`, `output<ch>(on)`; `restart`, `update`, `direction_down(b)`, `counting_down`, `lock_update(b)`; `ovf_flag`/`cmp_flag<ch>`/`clear_ovf`/`clear_cmp<ch>`, `enable_ovf_interrupt`/`enable_cmp_interrupt<ch>`, `ovf()`/`cmp<ch>()` (ISR bodies, one vector per flag), `take_flags`; `output_value<ch>(high)`/`output_value<ch>()` (CTRLC parking); split-mode `lunf_flag`/`hunf_flag`/`lcmp_flag<ch>` with their clears, `enable_lunf/hunf/lcmp_interrupt`, ISR bodies `lunf()`/`hunf()`/`lcmp<ch>()` (LUNF shares the OVF vector, HUNF has its own); `event_a_on(channel)`/`event_b_on(channel)` (the action is in the config); `single()`/`split()` register views, `drive_outputs(port, mask)`, `port_of(p)`; `release(wo_mask = 0)` (disable + RESET: every register at its initial value, 23.3.3.5; the WO pins whose compare output is enabled, and those of the mask, back to PORT inputs on the route PORTMUX names; the route field at reset); `OvfEvent`/`HunfEvent`/`CmpEvent<ch>` generators, `EventA`/`EventB` users |
| `TcaPwm<n, port>` | split mode, six 8-bit channels WO0..5 on pins 0..5: `init(TcaClock)`, `clock(c)`, `duty<ch>(uint8_t)` (0/255 from PORT), `Channel<ch>` (PwmChannel, max 255); `channels = 6` |
| `TcaPwm16<n, port, steps>` | single-slope, three 16-bit channels of one period: `init(TcaClock, outputs)`, `clock(c)`, `duty<ch>(v)` (buffered; 0 = low, steps = high), `Channel<ch>` (PwmChannel, max = steps). The clean endpoints use CMP > TOP, so PER = MAX (65536 steps) is deliberately not expressible: the last step buys glitch-free rails |
| `TcaPwmCentered<n, port, steps>` | dual-slope (center-aligned): three 16-bit PwmChannels of one period, pulse symmetric around BOTTOM, f = CLK_PER / N / (2 steps); `init(TcaClock, outputs, EventAt::top/both/bottom)` places the OVF event at the electrically quiet instants (pulse centre / low centre) - the ADC-pacing knob (EvTcaOvf -> EvAdc0Start); `duty<ch>(v)` buffered, endpoints from PORT; ratiometric, not a ClockUser; works on the three-channel TCA1 routes |
| `FrequencyGenerator<n, port>` | FRQ on WO0: `init(clock, hz)`, `set_hz(hz)` (buffered), `actual_hz`, `serves`/`prepare`/`commit`/`fail_over` (ClockUser), `start`/`stop`, `release` |
| `Heartbeat<n, port>` | a period at a rate with pulses: `init(clock, hz, outputs, interrupt)` (every pulse width back to 0, whatever an earlier init left), `pulse_us<ch>(us)` (from the start of each period, buffered), `beat` (ISR body), `serves`/`prepare`/`commit`/`fail_over` (ClockUser), `tick_hz`, `release` |
| `EventCounter<n>` | `init(source_channel, action)`, `direction_on(channel)` (input B level: down while high), `count`, `reset`, `overflowed`, `ovf` (ISR body) |
| helpers | `tca_divisor(c)`, `tca_route_code(n, p)`, `tca_wo_pin(n, p, wo)`, `tca_pin_mask`, `tca_timing(ticks_at_div1)` (the smallest prescaler that fits), `tca_period_ticks(clk_per, hz)` |

Routes are checked where the port is a template argument (the tasks)
and at run time in `init(cfg)`. The route table is two functions read
whole by `tca_route(n, p)` (code, first WO pin, channel count):
`tca_route_code` mirrors exactly the codes THIS package's device header
defines (PORTG and TCA1 -> PORTE on 64-pin parts only; no PORTB/PORTE
routes on 28/32-pin; TCA1 -> PORTA/PORTD on the AVR EA alone, the
device tables' `tca1_route_porta`/`portd`, probed from the header's
enumerators) - less TCA1's PORTE and PORTG (ALT2, ALT3) on a DA, which
DS80000882C 2.11.1 says do not work on any revision, with no
workaround: the DA's header defines the codes, the driver refuses them
there (the negative test `tca_no_tca1_alt23_on_da`), and less TCA1's
PORTB on the 28/32-pin EA (`tca_no_tca1_portb_on_ea_small`).
`tca_wo_pin` holds the route's shape: TCA1 on PORTC or PORTE (AVR
DA/DB) and on PORTA, PORTC or PORTD (AVR EA) is a three-channel route
(WO0..2 on pins 4..6), every other route six channels on pins 0..5 -
one expression, because it sits on `init(cfg)`'s run-time path where a
helper call changes what the compiler inlines. `TcaPwm` refuses a
three-channel route - six channels or nothing (`tca_pwm_three_channel_
route`, `..._ea`). One pin-level caveat survives the port-level gates:
TCA0 -> PORTE on 48-pin parts bonds only PE0..PE3 (WO4/5 land nowhere),
as TCA0 -> PORTC does on the 28/32-pin parts (PC0..PC3) and PORTF on
the 28-pin parts (PF0/PF1) - the headers' own route comments.

## How to use it

Six LED channels (split mode) and a generic actuator over them:

```cpp
#include "avrxt/tca.hpp"
using PwmC = brio::TcaPwm<0, 'C'>;           // TCA0 -> PC0..PC5
PwmC::init();                                // split mode, div16 (~5.9 kHz), all dark
PwmC::duty<2>(64);                           // PC2 at 25 %
using Lamp3 = brio::RgbLamp<PwmC::Channel<0>, PwmC::Channel<1>, PwmC::Channel<2>>;
Lamp3::show({255, 40, 0});
```

A servo (50 Hz, 1..2 ms) with 16-bit resolution, duty changes landing
at the period boundary:

```cpp
using Servo = brio::TcaPwm16<1, 'B', 60000>;    // 24 MHz / 8 / 60000 = 50 Hz
Servo::init(brio::TcaClock::div8, 0x01);        // WO0 on PB0
Servo::duty<0>(4500);                           // 1.5 ms
```

A square wave, a heartbeat with a pulse and an event counter:

```cpp
using Gen = brio::FrequencyGenerator<0, 'D'>;   // WO0 = PD0
Gen::init(clock, 1000);  Gen::set_hz(440);

using Beat = brio::Heartbeat<0, 'D'>;
Beat::init(clock, 100, 0x01);                   // 100 Hz, pulse on WO0
Beat::pulse_us<0>(500);                         // 500 us high from each period start
ISR(TCA0_OVF_vect) { Beat::beat(); post<Sequencer>(Tick{}); }

using Edges = brio::EventCounter<1>;
Edges::init(brio::EventChannel<4>{});           // counts the channel's positive edges
```

Center-aligned PWM with the ADC paced at the pulse centre (no CPU in
the loop):

```cpp
using Motor = brio::TcaPwmCentered<0, 'D', 12000>;   // 1 kHz at div1
Motor::init(brio::TcaClock::div1, 0x01, Motor::EventAt::bottom);
Motor::duty<0>(3000);                                // 25 %, centred
brio::EventChannel<4>::source(brio::Tca<0>::OvfEvent{});
brio::EvAdc0Start::listen(brio::EventChannel<4>{});  // convert at the quiet instant
```

The resource directly (a dual-slope PWM with compare interrupts - the
interrupts are what the task does not name):

```cpp
using T = brio::Tca<0>;
T::init<brio::TcaConfig{.mode = brio::TcaMode::dual_slope_both, .clock = brio::TcaClock::div4,
                        .period = 1000, .compare0 = 250, .outputs = 0x01, .route = 'A'}>();
T::compare_buffered<0>(500);                    // lands at BOTTOM
T::enable_cmp_interrupt<0>(true);
ISR(TCA0_CMP0_vect) { T::cmp<0>(); ... }
```

Clock change: `FrequencyGenerator` and `Heartbeat` are ClockUsers
(list them in the DynamicClock; `init()` refuses an unlisted one at
compile time); the PWM tasks are not - their frequency follows CLK_PER
and a LED does not care; an app that does calls `clock(c)` itself. The
two users' figure is a run-time rate, so `serves()` is true for every
rate and `prepare(hz)` answers `cannot` where `init()` would refuse the
rate at `hz` - no prescaler and 16-bit count makes the period
(`tca_timing`, the solver `init()` uses): a `FrequencyGenerator` asked
for more than the new CLK_PER, a `Heartbeat` faster than it - so the
round is refused before anything moves; nothing runs in flight in a
free-running wave, so they never answer `busy`, and a task never
started answers `ready`. `commit(hz)` re-derives the prescaler, the
compare and (for `Heartbeat`) the pulses from their hertz and
microseconds, and leaves the timer as it found it. `FrequencyGenerator`
writes only the prescaler and a buffered compare, so a stopped one
stays stopped - and, restarted after a round, runs its first half
period at the old count, the buffered compare landing at its first
toggle. A `Heartbeat`, running or stopped, is reloaded in place:
CLKSEL, PER and CMP0..2 with their buffers, then CNT at 0 last (the
phase restarts; a count that stood above the new PER when PER was
written, which would send it on to MAX, 23.3.3.3, is cut by that store
a few cycles later), none of them locked while the TCA runs or is
disabled (23.5.1, 23.5.14 to 23.5.18), and nothing else: a stopped one
stays stopped, and the compare output enables, CTRLC (the levels a
program parks its WO pins at, 23.5.3), the event actions, the
direction, INTCTRL, the flags and the pins stay as found. Each buffer
is written before its register, so an UPDATE between the two loads the
new value. Restarting the phase cuts the beat in progress: a pulse high
at the commit runs up to its width again from the new BOTTOM, and a
pulse already over in the old period gets no second one in the
restarted period (whether the CNT store itself moves a single-slope WO
is the silicon's and is not measured). Those nine sixteen-bit stores,
and the generator's buffered compare, go through the instance's one
TEMP register (23.5.13), which the header lets any interrupt handler
use, where the program cannot put a critical section around them: every
figure is computed first, then each store is made with interrupts
masked - five cycles, two STS of two cycles and the OUT that puts SREG
back (DS40002198B 6.117) - so no handler lands between two halves.
At a rate `prepare()` would refuse - a commit with no
`prepare()` before it - `commit()` writes no register, and
`fail_over(hz)`, the forced commit after a crystal's failure, answers
false. Either way the rate the two keep for their getters is the new
CLK_PER's, so `actual_hz()`, `tick_hz()` and `pulse_us()` tell what the
registers in force make at the rate in force. An `init()` refused for
its rate under a dynamic clock writes nothing and leaves the task
following what it ran before, or nothing.

A task follows only a timer that is still its own, and reads that from
the TCA itself: split mode off (CTRLD), CTRLB's waveform mode and ALUPD,
and the prescaler the task last chose, plus, for `Heartbeat`, the PER it
last wrote under the dynamic clock. What a program pauses a task with is
not asked, so a paused task is still the task's and follows: ENABLE, the
compare output enables (`Tca::output<ch>(false)` mutes a WO and leaves
the count running), INTCTRL; CTRLC's parked levels, the flags and the
count are not asked either. A muted `Heartbeat`'s beat follows the round
and its pulse stays muted (the commit writes neither compare output
enable); a muted `FrequencyGenerator` follows with its output still off.
A program that hands the TCA to another task or to the bare resource, or
rewrites one of the words asked through it, has made the timer its own:
the task answers `ready`, its `commit()` writes nothing, no call needed,
and the commit that finds it so drops the task's rate, so a timer later
put back as the task had it is never the task's again with figures of
the old rate (a new `init()` takes it back). Another configuration equal
in all of them is taken for the task's - for a `FrequencyGenerator` that
is any frequency-mode wave at the same prescaler, CMP0 being no witness
(it reads its old value after a buffered change the wave already
follows, below); for a `Heartbeat` any single slope at its prescaler and
PER, whose compares a round then writes with the task's widths, 0 where
none was asked - and `release()` removes even that: the task forgets
its rate and hands the timer back through `Tca<n>::release()`, which
reads the route and the enabled outputs from the instance itself.
`Heartbeat`'s PER goes through the instance's TEMP register (8.10.3), so
its two loads run with interrupts masked: seven cycles from the CLI to
the end of the OUT that puts SREG back, two LDS of three cycles on the
AVRxt core (DS40002198B 6.70) and the OUT, read in the release listing.
Which tag `init()` was given decides whether a task follows a round: a
`Heartbeat` only ever started with a static clock's tag records no PER
and follows none, while a `FrequencyGenerator` keeps its prescaler in
both forms and follows whichever tag it was given; the TCB tasks are as
`Heartbeat` ([tcb.md](tcb.md)), and `TcdPwm` follows but keeps its dead
times in ticks ([tcd.md](tcd.md)).

## Bench findings

- On the AVR128DA48 (rev A7, 5 V) `test_avr_timer` runs green whole (197
  verdicts), TCA1's PORTC route (ALT1, which DS80000882C 2.11.1 leaves
  working) included.
- Twelve split-mode channels on two timers drive four RGB LEDs on the
  bench; colour mixing is limited by the LEDs' dies, not by the PWM.
- The split -> normal escape works (RESET carries CMDEN through the
  split view): a `TcaPwm` at 50 % on PC0 measures 4096 ticks, a
  `FrequencyGenerator` initialized right after it runs exact (24000).
  HUNF is alive in split mode: the flag sets within a period, and its
  events counted over 20 ms timed by TCB2 on the same CLK_PER read 117 in
  ten runs of ten at 24 MHz (div16/256: 4096 cycles a period, 117.19 in
  the window, so 117 or 118 whatever the phase). `CTRLC` parks WO0 high
  and low while disabled, read back from the pin.
- `TcaPwmCentered` measured (1 kHz from 12000 steps at div1): period
  2 x steps and width 2 x CMP exact, buffered duty lands at BOTTOM;
  the OVF event sits at the pulse centre - the rising-edge-to-OVF
  distance scales exactly with CMP (delta 3000 for delta-CMP 3000),
  with a small constant skew (-3: the edge is stamped through the
  pin's input synchronizer, the OVF event is internal).
- `test_avr_timer` (A5, 24 MHz crystal), measured by the TCBs against
  the same crystal: FRQ generation at 500 Hz .. 100 kHz exact to the
  tick (48000 / 24000 / 2400 / 240); `set_hz` under a running output
  lands through CMP0BUF at the next TOP - and **CMP0 keeps reading the
  old value** afterwards even though the output already follows the
  buffer (FrequencyGenerator::actual_hz computes from what it set, not
  from the register); single-slope 16-bit PWM (24000 steps) at 25/50/
  75 % duty exact, endpoints 0 and steps static; Heartbeat at 100 Hz
  (div4, 60000 ticks) gives 100 OVF per second and a 500 us pulse of
  exactly 12000 CLK_PER ticks; count-on-event and direction-from-level
  count 200 up in 200 ms and 100 down in the next 100 ms.
- `test_avr_timer` t, the modes the other letters leave:
  - dual slope with OVF at TOP: the event sits PER + CMP - 3 after the
    rising edge (14997 for CMP 3000, 17997 for 6000: the edge at CMP
    counting down, BOTTOM, the falling edge, TOP; test d's skew of -3),
    one a period; at BOTH the first after the rising edge is BOTTOM's,
    CMP - 3 on, and two come a period (40 in 20 ms at 1 kHz);
  - the split mode's three vectors, bound on TCA1: LUNF, HUNF and LCMP0
    each fire once per 8-bit period - the interrupt counts equal (within
    one) the LUNF events TCB1 counts in hardware over the same window;
  - event input B: `restart_posedge` restarts the count on the rise and
    not on the fall, `restart_anyedge` on both, `restart_while_high`
    holds CNT at 0 for as long as the level is high; event input A:
    `count_anyedge` counts both edges of five pulses (10 against the
    rising count's 5), `count_while_high` counts the prescaled clock only
    while the level is high (46..48 in 2 ms at CLK_PER/1024);
  - FRQ: from the init's RESTART both outputs start low, so WO2 rises
    CMP0 + CMP2 + 2 ticks after WO0 (3001 for CMP2 600, 3601 for 1200).
    An unbuffered CMP2 written mid-run can toggle WO2 twice in one
    period and invert it against WO0 - which is why a phase is set from
    a fresh init, or through the buffer;
  - LUPD holds a buffered CMP0 across three TOPs and `update()` lands it
    at once; with ALUPD and CMP0/CMP2 enabled, CMP0's buffer written
    alone does not land, and both land at the next TOP once CMP2's is
    written too (23.5.2);
  - TCA1's three-channel PORTC route drives WO0..2 on PC4..PC6 (each
    parked high and low through CTRLC, read back on its pad).
- RUNSTDBY in a real STANDBY (`test_avr_sleep` o): TCA0 at CLK_PER/64
  counts 46452..46479 across a 125 ms standby against 46448..46469
  awake over the same PIT period - its request keeps CLK_PER, as a
  TCB's does ([platform.md](platform.md)) - and only the 758..759 of
  the code around the sleep without the flag, every run of twelve.

On the **AVR64EA48** (rev B1, 5 V, the board's 20 MHz quartz;
`test_avr_timer`, 208 verdicts, twenty runs of twenty), every TCA
letter of the DA/DB runs with its tick counts derived from the rate:
FRQ generation exact from 500 Hz to 100 kHz (40000 down to 200 ticks),
16-bit PWM at 20000 steps exact, the Heartbeat's 500 us pulse 10000
ticks, the split escape, HUNF (99 events in 20 ms against the 97.7 of
CLK_PER / 4096: the hold is a cycle loop, never short), the dual-slope
placements (OVF at TOP 12997 = PER + CMP - 3, the same -3 skew), the
event actions (39 counts in 2 ms of CLK_PER / 1024), the FRQ phase
(3001 / 3601 - clock-free), LUPD and ALUPD, TCA1's split vectors on
PORTB and its PORTC route. And the EA's own (letter x):

- **TCA1's PORTA and PORTD routes drive WO0..2 on PA4..PA6 and
  PD4..PD6** (each parked high and low through CTRLC, read back on its
  pad); TCA1's WO0 with no route and no output enabled reaches a LUT
  (20000 ticks a period through LUT2) - the internal signal is the
  route-free one.
- **RESTART keeps DIR on the AVR EA**: counting down, restarted, DIR
  reads down and CNT is 65492 two milliseconds later (down from the
  restart's 0 through MAX) - the DB A4/A5's and the DA's erratum has no
  twin here.
- **RUNSTDBY in a real STANDBY** (`test_avr_sleep` o, ten runs of ten):
  TCA0 at CLK_PER/64 counts 39581..39604 across a 125 ms standby against
  39581..39609 awake over the same PIT period, and only the 633 of the
  code around the sleep without the flag.
- **The 64-pin routes** (`test_avr_timer` g on the AVR128DB64, ten runs
  of ten): TCA0's and TCA1's PORTG routes carry WO0..5 on PG0..PG5
  (period 4096, widths 512 to 3072, each exact), and TCA1's PORTE route
  WO0..2 on PE4..PE6 (period 24000, widths 6000 to 18000), each read on
  the pad's own event generator, every PORTG pad first checked from PORT.


## Not covered yet

Driver gaps:

- The split halves' counters/periods/compares as verbs (LCNT/HCNT,
  LPER/HPER, LCMPn/HCMPn - today only through the raw `split()`
  view; the flags, interrupts and ISR bodies are verbs already).
- Pin-level bonding within an existing port (TCA0 -> PORTE on
  48-pin parts bonds only PE0..PE3) - deferred to the family device
  tables; the route-level legality is already the device header's.
- No guarded 16-bit read for the TEMP hazard (the constraint is
  documented above; the caller owns it).

Implemented but not bench-verified:

- A stopped `Heartbeat` left stopped by a round: `test_avr_timer` p on
  the AVR128DB64 would measure it (TCA0 disabled with WO0 parked high
  through CTRLC, through a round to 12 MHz and one back, PD0 read high
  after each).
- The two clock users' refusal of a rate (`prepare()`'s `cannot`,
  `commit()` writing nothing and `fail_over()`'s false):
  `test_avr_timer` p, leg 5, on the AVR128DB64 would measure it. A TCA
  figure is refused only where it falls to no tick at all - a
  `FrequencyGenerator` above CLK_PER, a `Heartbeat` above twice CLK_PER
  (a 16-bit count at /1024 reaches below 1 Hz on every bench rung) - so
  the leg asks for 13 MHz and 25 MHz at 24 MHz, one tick each, and a
  round to 12 MHz: `cannot`, the round refused, the registers read
  back, then `fail_over()` and `commit()` told 12 MHz directly. The
  forced commit itself after a crystal's failure is not staged.
- A timer handed over: `test_avr_timer` h on the AVR128DB64 would
  measure it (a `Heartbeat` started under the dynamic clock, TCA0 then
  a bare single-slope count through the resource with no `release()`:
  the bare PER read back after the round; then `release()` - TCA0 reset,
  CTRLA, CTRLB, CTRLC, CTRLD and INTCTRL read back 0 and PER 0xFFFF,
  PD0 a PORT input - and the bare resource given the released task's
  very configuration, left as written; a `FrequencyGenerator` handed
  over to a bare single-slope count, its CLKSEL and CMP0BUF read back; a
  `Heartbeat` and a 150 Hz generator muted with `output<0>(false)`
  across a round, PER and CLKSEL for the new rate read back and CMP0EN
  still clear; the generator's `release()`).
- A `Heartbeat` initialized again with no width asked:
  `test_avr_timer` 3 on the AVR128DB64 would measure it (CMP0 read back
  0, no pulse on WO0 in three periods).
- DBGRUN under a halt (needs a debugger session).
- The FRQ phase on CMP1 (WO1 = PD1, the pad the analog suite's DAC wire
  may share; CMP2's is measured above by the same method).
- On a DA64, the refusal of TCA1's PORTG and PORTE routes by
  DS80000882C 2.11.1 (compile-enforced, unmeasured: no DA64 on the
  bench).
- The 28/32-pin AVR EA (compile-verified on both headers, no such part
  on the bench): TCA1 with only its PORTA and PORTD routes, and its
  reset route "not connected".
- Errata DB 2.12.1 / DA 2.11.2 is documented, not worked around (no
  down-counting FRQ user; DB B0 silicon is not affected, every DA
  revision is).
