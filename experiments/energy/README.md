# energy - was deferring DynamicClock on the SAM the right call?

An energy experiment on the question brio answered differently on its
two targets: the AVR stratum has `DynamicClock` (its users asked, then told, the
app speaks Hz); the SAM stratum deliberately does not (the position: per-
peripheral GCLK channels make "one rate for everything" an AVR
assumption - the question reopens with its first real consumer). This
experiment measures, on the AVR - the target that CAN do both - whether
adapting the CPU clock to a variable compute load ever beats a fixed
clock plus sleep, in joules. The verdict feeds the SAM position and the
STM32G0's design.

This directory is SELF-CONTAINED: both firmware halves, their shared
wire contract, the run driver, the analysis, and this document.
Nothing under docs/ references it (house rule: experiments document
themselves).

## The physics prior, written before any measurement

Neither family scales voltage with frequency, so active current is
I(f) = I0 + k*f and the energy for N cycles at frequency f is
V*N*(k + I0/f): SLOWER CLOCKS COST MORE PER CYCLE - the static term
smears over more time. From the AVR128DB datasheet (DS40002247B table
39-4, typ at 3.0 V): 4.4 mA at 24 MHz, 1.0 mA at 4 MHz, hence
k = 0.17 mA/MHz, I0 = 0.32 mA, and per-cycle energy at 3.3 V:

    24 MHz: 0.605 nJ   8 MHz: 0.693 nJ   4 MHz: 0.825 nJ
     2 MHz: 1.09 nJ    1 MHz: 1.62 nJ

Clock adaptation therefore cannot win on compute; its only theoretical
asset is the avoided cost of waking from sleep. But waking from STANDBY
was measured at +10..12 cycles on this bench (test_avr_power) - free -
while the standby watch-floor is the real bill (DS40002247B 39-5:
ADC0REF alone 175 uA in standby). Pre-registered prediction: with a
stimulus a peripheral can watch, the clock-adapting strategy never wins
a single point; the map's value is the margins and the measured floors.
The experiment tests the fixed-clock philosophy ON ITS HOME TURF - a
quiet regime no peripheral can watch (e.g. parsing a byte stream) is
the adapting strategy's honest best case and a possible follow-up.

Verified along the way: the DB has NO frequency-vs-VDD derating (24 MHz
is legal over the whole 1.8-5.5 V; the "Maximum Frequency vs. VDD"
table the NVMCTRL chapter cites does not exist in section 39).

## The scaffold: an event logger

A plausible LiPo product with two genuinely different compute regimes:

- QUIET (almost always): watch an analog line for activity.
- BURST (rate lambda): capture M samples at 1 kHz, process W cycles
  (filter + CRC-16), deadline T_proc. A missed deadline DISQUALIFIES
  the run - it is not "efficient".

Three strategies, one DUT binary (`experiments/energy/avrxt/energy_logger.cpp`):

1. `sprint` - fixed 24 MHz; CPU in standby, the ADC free-running with
   its window comparator as the only wake. Peripherals watch.
2. `pace` - DynamicClock; quiet at 1-2 MHz always awake (software
   threshold), set(24M) on detection, back down after. Pays the
   switch/commit cost (measured by its own letter) and the idle floor.
3. `static_low` - the minimum fixed clock that meets T_proc (4-8 MHz),
   standby + window-compare watching like sprint. The true SAM-side
   alternative: if it beats pace everywhere, the position stands.

Map axes: lambda in 0.2..50 Hz x W in 1e4..1e6 cycles, only points
feasible for ALL strategies. Corner letters: lambda->0 (the watching
floors) and duty-100% (measures the true I0 and k of THIS die).

## The instrument: the SAM C21 is three things at once

`experiments/energy/samc21/energy_meter.cpp` on the SAM C21 board:

- THE WORLD: its DAC (PA02) plays a seeded burst schedule as a real
  analog stimulus into the DUT's ADC pin - same seed, identical event
  history for every strategy, every voltage, both supply instances. The
  DUT is deliberately BLIND to the schedule: detection is real.
- THE JUDGE: the witness pin (DUT toggles once per processed burst,
  plus small pulse-count signatures for phase marks) is received on an
  AC COMPARATOR against the internal 1.024 V bandgap, hysteresis on,
  AC event -> EVSYS -> TC counting and timestamps. NOT on the EIC: the
  C21's VIH is 0.7*VDD (DS60001479M ch. 45, I/O Pins) = 3.57 V at its
  5 V supply - out of spec for a 3.0-3.3 V witness. Both board-to-board
  signals are therefore ANALOG, specified in absolute volts on internal
  references at both ends, immune to either supply.
- THE METER: two modes, two letters each with an in-place calibration.
  - `psu` mode (the map): a ~10 ohm Kelvin-sensed shunt HIGH-SIDE in
    the DUT's supply, read differentially by the SDADC (pair 0: INP0 =
    PA07 = supply side, INN0 = PA06 = DUT side; 1.024 V ref, chopper
    on). Free-running sigma-delta has no dead time and the SINC is
    linear, so averages are unbiased whatever the burst timing; the
    DUT's own bypass capacitance plus the shunt already integrate
    (charge is conserved when windows open and close in the same
    phase). Zero-calibration at window open AND close with the DUT
    parked in power-down (0.65 uA = a perfect zero at mV-scale offset;
    the SDADC's offset is common-mode driven, so it is constant at
    fixed V and subtracted). Sleep-phase energy is reintegrated
    analytically from static characterization runs - the one
    assumption, which the cap instance exists to validate. Calibration
    letter: known resistor loads in the DUT's place (also calibrates
    R_shunt in place, better than any DMM band).
  - `cap` mode (the cross-check): the DUT runs from a charged capacitor
    4.2 -> 3.0 V (a LiPo's full-to-empty window; no shunt - the sliding
    common mode would fake current through the SDADC's finite CMRR).
    The SAR watches V(t); scoring closes when V crosses a MEASURED
    3.00 V (the DUT's BOD stays armed at 2.85 V, SAMPLED mode, as a
    flash-safety net only - its guaranteed band is +-150 mV wide,
    unusable as an endpoint). Energy = 1/2 C (V0^2 - Vf^2) with Vf
    measured. Calibration letters: discharge through a known R (fits
    tau = RC, ~1% where the electrolytic's band is +-20%) and
    self-discharge (leakage vs V, subtracted).

Wires between the boards: supply (+ shunt in psu mode), stimulus,
witness, GND. Nothing else - the UARTs are per-board consoles to the
PC, silent on the DUT during measurement windows.

### Bench wiring, psu mode at 3.3 V

Both boards on USB. On the DUT: JP13's jumper OUT and the probe in its
place - upstream to the +3.3 V post, the probe's TWO downstream taps to
the VDD post and to VDDIO2 (JP10 out); JP2/JP3 (LEDs) open; the
Atmel-ICE attached only to flash, then unplugged. Flying wires, four:

    shunt sense upstream   -> meter PA07 (INP0)   } twisted pair
    shunt sense downstream -> meter PA06 (INN0)   }
    DUT PD2 (witness)      -> meter PA04 (AC AIN0)
    DUT GND                -> meter GND (short, explicit)

Positive current into the DUT then reads positive. For the offset
letter, both sense wires sit temporarily on the SAME shunt terminal
(a true differential zero at the operating common mode), then return
to their places.

A fifth wire is permanent: the probe's downstream node -> meter PB09
(ADC0/AIN3), the SAR's V tap - VMEAS reads it against INTREF at
4.096 V, where one 12-bit count is exactly one millivolt (the letter
switches SUPC.VREF.SEL for its duration and restores the 1.024 V the
SDADC and the AC live on).

Instrument constants, measured in place on this probe:
- R_shunt = 10.18 ohm +-1% (ratio calibration against a 1% 1.5k load:
  R = 1500 x V_shunt/V_load, no DMM and no supply assumption involved)
- SDADC offset at the 3.3 V common mode: +4.39 mV (raw 35926), noise
  21-24 uV rms with shorted sense - re-zeroed per window in real runs
- the board's AliExpress ADuM1201 clone draws ~1.3-1.5 mA quiescent on
  its VDD2 side (a genuine part is far below) - constant, so zero-cal
  absorbs it in psu mode; the rev 1.2 jumper takes it out for the
  uA-sensitive runs

## The DUT board (rev 1.1) and what the meter bills

The board's supply chain: USB VBUS (or Vin via an AMS1117-5.0) -> +5 V
-> AMS1117-3.3 -> +3.3 V; JP13 "cpu voltage" selects the micro's VDD
from either rail, and THE SHUNT SITS IN JP13's place. The meter bills
the DOMAIN downstream of it; the roster, from the schematic:

BILLED: the WHOLE micro - VDD, AVDD through the R3 10-ohm filter, AND
VDDIO2: the probe's downstream side has two taps and the second feeds
VDDIO2, so the MVIO domain (PORTC) is inside the shunt too and
VDDIO2 = VDD (a legal configuration, 1.62-5.5 V independent range).
Also billed: the ADuM1201's micro side (VDD2 + C21) - a constant
pedestal, dissected by the first two IMEAS letters and calibrated out
by the zero pair; the LED networks R4/R5 + D1/D2 only when their pins
drive (JP2/JP3 stay OPEN during runs); the RESET pull only while
pressed.

NOT billed, by construction: the power LED (on +5 V, upstream), the
CH340 (VBUS only), the 74LVC crystal buffer (unpopulated on the DB
board - it exists for the crystal-less DA). No unbilled path into the
micro remains.

JP14/JP15 open the console's TX/RX between the ADuM and the micro: the
signal-level console detach is a jumper, no wires pulled. The ADuM's
quiescent stays on the rail either way; board rev 1.2 plans a
dedicated jumper for the ADuM's VDD2 (from VDD as today, or from the
upstream 3.3 V for the uA-sensitive runs - selectable, NOT fixed
upstream, because a micro at 5 V via JP13 would put a 3.3 V-fed ADuM
output below the AVR's VIH and kill the console in that configuration).

CLOCKS: the DUT runs on internal oscillators ONLY (OSCHF, and OSC32K
for the tick) - `ClockSource::internal` never touches the crystal, so
it never draws; timing precision is the meter's job, and the meter's
board has the crystal. No framework change was needed for this: the
crystal-or-not decision is already the Clock type's compile-time
source parameter, on both architectures.

## Voltages

Map at 3.3 V (the regulated-LiPo rail), brackets at 4.2 and 3.0 V on a
few points to measure the V-dependence of the RANKING (expected
invariant - V multiplies all strategies alike; measured, not assumed).
Cap instance spans 4.2 -> 3.0. Datasheet typicals are quoted at 3.0 V,
so the cap endpoint sits on the characterization curves' own reference
point.

## The wire contract: energy_link.hpp

One header, included by both firmwares (the usart_link/spi_link
precedent): the witness vocabulary (both sides) and the seeded schedule
(METER ONLY - the DUT must not know the future). The Python side
reimplements the xorshift (the uart_stress precedent) and coherence is
VERIFIED per run: the meter prints the first schedule arrivals derived
from the seed, run.py compares them against its own generator - a
golden vector in every log; divergence invalidates the run.

## Run driver and analysis

- `run.py` - drives both consoles via bin/brio + the bench
  manifest. Human-centric: live per-slice progress (mean/max current,
  bursts seen/expected, deadlines), clean Ctrl-C (current run marked
  aborted, prior runs stay valid), resumable point lists. Cap mode
  walks the operator through the manual steps (charge, detach, enter).
- `logs/` (git-ignored) - one file per run, TWO layers: the raw console
  transcripts of both ends (the full truth, never summarized away) and
  parsed JSONL (slices, witness events, zero-cals; metadata: strategy,
  seed, lambda, W, V, R_shunt or C, timestamps, firmware id).
- `analyze.py` - works ONLY on logs, never on end-of-run summaries:
  the crossover map, per-phase attribution, offset drift, and the
  map<->cap cross-check joined on (lambda, W, strategy, seed).

## The clock ladder: the question with an ammeter alone

`experiments/energy/avrxt/clock_ladder.cpp` asks the same question with no
instrument board: each console command holds one state with the console
silent while a voltmeter reads a shunt in the VDD supply, and then
prints the work done meanwhile. It builds for the AVR64EA48 (20 MHz) and
the AVR128DB64 (24 MHz); the figures below are the AVR64EA48's alone.

**The set-up.** An AVR64EA48 (silicon revision B1) on the REV 1.3 48-pin
board, fed 5.2 V through the board's external input and its series
Schottky diode, so about 5 V at the chip (estimated from the diode's
drop, not measured). A 9.90 ohm shunt on the VDD Shunt header, a
6.5-digit voltmeter across it. On this board the isolator's supply is
taken before the shunt, so the isolator is not in the figures; the
programmer is unplugged. The VDDIO2 header feeds the EA's second VDD
pin: it must be fed from the VDD side of the shunt, or its current
escapes the meter. The main clock is OSCHF, and every rate is that
oscillator over the main prescaler.

**Steady states.** The work unit is one round, the CRC-16 of 64 bytes
(about 6000 cycles); the last column is the charge one round takes.

| CLK_PER | ACTIVE | IDLE | charge per round |
|---|---|---|---|
| 20 MHz | 10.91 mA | 4.41 mA | 3.28 uC |
| 10 MHz | 6.09 mA | 2.70 mA | 3.68 uC |
| 5 MHz | 3.57 mA | 1.85 mA | 4.36 uC |
| 2.5 MHz | 2.23 mA | 1.39 mA | 5.58 uC |
| 1.25 MHz | 1.56 mA | 1.16 mA | 8.15 uC |
| 625 kHz | 1.22 mA | 1.05 mA | 14.1 uC |
| 312.5 kHz | 1.05 mA | 1.00 mA | 30.2 uC |

| deep state, one wake a second | current |
|---|---|
| STANDBY, OSCHF kept running by its RUNSTDBY bit | 0.377 mA |
| STANDBY, OSCHF left to stop | 0.032 mA |
| POWER-DOWN | 0.032 mA |

The slower the clock, the more charge the same work takes: the part of
the current that does not follow the clock is paid for longer. The
0.032 mA floor agrees with the brown-out detector, which this chip's
fuses keep on in sleep, and the bandgap it needs: 14 and 19 uA typical
(DS80001048D 3.4). `Clock::init()` sets OSCHF's RUNSTDBY, so a program
that does not clear it sleeps in STANDBY at the first figure, not the
second.

**The same work every 125 ms, paced five ways.** Mean current in mA. The
load is the share of the period the work takes at 20 MHz (0, 10, 40, 150
and 300 rounds). OSCHF stops in STANDBY; the 1024 Hz tick wakes the core
in every strategy.

| strategy | 0 % | 2.4 % | 9.6 % | 36 % | 72 % |
|---|---|---|---|---|---|
| 20 MHz, then STANDBY | 0.132 | 0.388 | 1.16 | 4.00 | 7.86 |
| 20 MHz, then IDLE | 4.41 | 4.57 | 5.03 | 6.75 | 9.08 |
| variable: 20 MHz, then IDLE at 2.5 MHz | 1.46 | 1.69 | 2.36 | 4.89 | 8.29 |
| variable: 20 MHz, then IDLE at 312.5 kHz | 1.10 | 1.34 | 2.05 | 4.66 | 8.21 |
| fixed low rate, then IDLE | - | 1.21 | 2.06 | 5.15 | - |
| fixed low rate, then STANDBY | - | 1.15 | 1.81 | 4.43 | - |

The fixed low rate is 625 kHz, 2.5 MHz and 10 MHz at the three loads;
at 72 % only 20 MHz finishes in time. No strategy was late in any
period.

- **Full rate, then STANDBY, takes the least at every load**: 3.5 times
  less than the better variable clock at 2.4 %, 4 % less at 72 %.
- **Where STANDBY cannot be used** (a peripheral needs the main clock, or
  nothing can wake the part), the variable clock beats IDLE at the full
  rate at every load; against a fixed low rate in IDLE it loses at
  2.4 %, ties at 9.6 % and wins at 36 %.
- **The two rate switches a period cost** 0.03 to 0.10 mA over what the
  steady states add up to. Without switches, the measured means agree
  with that sum within 1.3 %.

**Reading a pulsed current.** The load repeats every 125 ms, and a
voltmeter set to long integrations does not average it: at 10 and at
100 power-line cycles a reading the means scattered or were plainly
wrong. The table is taken at one power-line cycle a reading, about 280
readings a point; on one point, readings of 0.05, 1 and 10 cycles gave
3.99, 4.00 and 4.00 mA.

**What this does not say.** These are currents, not energies: VDD at the
chip was not recorded, and the diode lets it rise by a few per cent as
the current falls. One chip, one supply voltage, the internal
oscillator, a prescaled clock. The AVR DB's figures are not measured.

## The clock ladder on the STM32H5, where the voltage follows the clock

The AVR's answer does not carry over by itself: the STM32H5 lowers its core
voltage with the rate, so a slower clock can cost less per cycle and not
only less per second. `experiments/energy/stm32h5/clock_ladder.cpp` holds
the states, `experiments/energy/ladder_smu.py` sends the commands and reads
the current.

**The rule, set before measuring.** The variable clock is useful if, under
at least one realistic load, it takes at least 10 % less than the best fixed
clock that meets every deadline.

**The set-up.** An STM32H562RG on the WeAct 64-pin board, USB unplugged, fed
3.0 V on its 3.3 V pins by an SMU4201 source-measure unit with a 100 uF
capacitor beside the board. 250 MHz runs at VOS0 and every other rate at
VOS3, the two scales brio uses. The meter sees the whole board: its own
share, 0.684 mA read with the chip in Standby (a few microamperes), is
subtracted from every figure below, and it read the same to 0.1 uA before
and after the steady states.

**Steady states.** The work unit is one round, the CRC-16 of 1024 bytes
(about 100000 cycles). "Gated" is Sleep with the clocks of the flash, the
SRAMs, the buses and the unused peripherals stopped too, by the RCC's
low-power enables.

| HCLK | Run | Sleep | Sleep, gated | charge per round |
|---|---|---|---|---|
| 250 MHz, PLL, VOS0 | 34.6 mA | 15.6 mA | 10.7 mA | 14.1 uC |
| 100 MHz, PLL | 11.1 mA | 5.42 mA | 4.01 mA | 11.4 uC |
| 60 MHz, PLL | 7.43 mA | 3.99 mA | 3.13 mA | 12.6 uC |
| 32 MHz, HSI | 3.84 mA | 1.99 mA | 1.53 mA | 12.2 uC |
| 25 MHz, PLL | 4.06 mA | 2.61 mA | 2.26 mA | 16.6 uC |
| 8 MHz, HSE | 2.07 mA | 1.60 mA | 1.49 mA | 26.5 uC |
| 4 MHz, CSI | 1.21 mA | 0.98 mA | 0.92 mA | 31.2 uC |

Stop takes 0.159 mA at SVOS5 and 0.251 mA at SVOS3.

- **100 MHz takes 19 % less charge for the same work than 250 MHz**: the
  voltage scale. Below 32 MHz the charge climbs again, as on the AVR, and a
  PLL kept running for a low rate costs more than the oscillator alone:
  25 MHz takes more than 32.
- **brio's Sleep takes about twice the data sheet's** (7.3 mA at 250 MHz, 2.5
  at 100, DS14258 table 34, every peripheral clock off). The core does
  sleep: its wake-ups are the 1 ms tick's and no others. The clocks left on
  are a good part of it, the flash interface's alone 2.5 mA at 250 MHz
  (table 38 gives 10.2 uA/MHz). Gating them takes six register writes, once;
  3.4 mA over the data sheet remain unexplained at 250 MHz.

**The same work every 125 ms.** Mean current in mA; the load is the share of
the period the work takes at 250 MHz; every Sleep is gated. No strategy was
late in any period.

| strategy | 0 % | 2 % | 10 % | 35 % | 70 % |
|---|---|---|---|---|---|
| 250 MHz, then Stop | 0.253 | 0.936 | 3.73 | 12.4 | 24.6 |
| 100 MHz, then Stop | 0.228 | 0.773 | 2.98 | 9.83 | - |
| 32 MHz, then Stop | 0.157 | 0.710 | 3.01 | - | - |
| 250 MHz, then Sleep | 10.7 | 11.1 | 13.1 | 19.1 | 27.6 |
| 100 MHz, then Sleep | 4.00 | 4.34 | 5.79 | 10.3 | - |
| 32 MHz, then Sleep | 1.53 | 1.87 | 3.32 | - | - |
| 8 MHz, then Sleep | 1.49 | 1.83 | - | - | - |
| variable: 250 MHz, then Sleep at 4 MHz | 1.01 | 1.68 | 4.39 | 12.9 | 24.7 |
| variable: 100 MHz, then Sleep at 4 MHz | 0.99 | 1.49 | 3.54 | 9.89 | - |

**A load with peaks**: seven light periods, then one whose work is 70 % of a
period at 250 MHz, which 100 MHz cannot finish in time. The columns are the
light periods' load.

| strategy | 0 % | 2 % | 10 % | 35 % |
|---|---|---|---|---|
| 250 MHz, then Stop | 3.30 | 3.88 | 6.34 | 14.0 |
| variable: 100 MHz, 250 for the peak, then Stop | 3.26 | 3.74 | 5.67 | 11.7 |
| variable: 32 MHz, 250 for the peak, then Stop | 3.20 | 3.69 | 5.71 | - |
| 250 MHz, then Sleep | 12.8 | 13.2 | 14.9 | 20.2 |
| variable: 100 MHz, 250 for the peak, then Sleep at 100 | 6.69 | 6.99 | 8.25 | 12.2 |
| variable: 100 MHz, 250 for the peak, then Sleep at 4 MHz | 3.95 | 4.39 | 6.18 | 11.7 |

- **An even load and a Stop: no use.** The slowest fixed clock that meets the
  deadline without leaving the low voltage, then a Stop, takes the least at
  every load; the variable clock at best ties.
- **Peaks and a Stop: useful when the light periods have work**, by the rule
  above: 10.5 % less at 10 % and 16 % less at 35 %, but 3 and 5 % below that.
  Two rates are enough: 32 or 100 MHz for the light periods differ by 1 %.
- **Peaks and no Stop** (a peripheral needs its clock): the variable clock
  takes 42 to 69 % less than 250 MHz in Sleep. This is its real ground.
- **An even load and no Stop: it depends.** 19 % less at 2 % and 11 % less at
  70 %, 4 % less at 35 %, 7 % more at 10 %. With no work at all a fixed 4 MHz
  takes less still.
- **Each wake or rate change costs**: 0.07 to 0.10 mA at eight periods a
  second, some 10 uC a period. Those points alone depart from the sum of the
  steady states by more than 5 %, and they repeat within 0.5 %.

**Reading a pulsed current with a source-measure unit.** The source must
answer load steps of 33 mA: with 116 uF in all on the rail the SMU4201 let it
move by 0.33 V from end to end, an SMU4001 by 1.44 V, whatever its slew
setting. At 50 line cycles a reading each answer is the mean of the new
integral and the previous answer; the script undoes it. One pulsed point read
with integrals of 1 and of 50 line cycles gave 4.43 mA both times; integrals
of 5 cycles gave 4.20, unexplained, and are not used.

**What this does not say.** One chip, at room temperature, with the LDO: the
parts with an SMPS gain more from the lower voltage. The scale in between,
VOS1 (200 MHz), is not measured, because brio does not use it: by table 32's
figures a fixed 200 MHz would do the work with 14 % less charge than 250 and
still meet the peak, which by estimate brings the variable clock's advantage
with a Stop under 10 %.

## The clock ladder on the STM32G0, through the board's IDD jumper

The same question, the same rule and the same commands on a chip whose
voltage moves less: `experiments/energy/stm32g0/clock_ladder.cpp` names the
rates, `experiments/energy/clock_ladder_body.hpp` is the body, and
`experiments/energy/ladder_meter.py` sends the commands and reads the current.

**The set-up.** A NUCLEO-G0B1RE powered by its USB, an SDM3065X multimeter in
the place of the jumper JP3, which feeds the STM32G0B1 alone: nothing is
subtracted. The supply is 3.23 V by the probe's reading, the meter's range a
fixed 20 mA. From 64 to 24 MHz the PLL in the regulator's Range 1, from 16 to
4 MHz HSI16 in Range 2, the lower voltage; 2 MHz is the low-power run mode.

**The prediction, written before measuring.** With a Stop the variable clock
never reaches 10 %, peaks included; without a Stop, and with peaks, it wins
clearly. Both held.

**Steady states.** A round is the CRC-16 of 1024 bytes, about 96000 cycles;
"gated" is Sleep with the clocks of the flash, the SRAM, the ports and the
unused peripherals stopped too.

| HCLK | Run | Sleep | Sleep, gated | charge per round |
|---|---|---|---|---|
| 64 MHz, PLL, Range 1 | 7.06 mA | 4.15 mA | 2.50 mA | 10.8 uC |
| 48 MHz, PLL, Range 1 | 5.58 mA | 3.36 mA | 2.11 mA | 11.1 uC |
| 32 MHz, PLL, Range 1 | 3.95 mA | 2.46 mA | 1.63 mA | 11.7 uC |
| 24 MHz, PLL, Range 1 | 3.14 mA | 2.07 mA | 1.45 mA | 12.2 uC |
| 16 MHz, HSI16, Range 2 | 1.64 mA | 1.04 mA | 0.70 mA | 9.8 uC |
| 8 MHz, HSI16, Range 2 | 0.98 mA | 0.69 mA | 0.52 mA | 11.4 uC |
| 4 MHz, HSI16, Range 2 | 0.65 mA | 0.51 mA | 0.43 mA | 15.4 uC |
| 2 MHz, low-power run | 0.44 mA | 0.36 mA | 0.32 mA | 20.7 uC |

Stop 1 takes 7.5 uA, Stop 0 107 uA, Standby 1.6 uA.

- **16 MHz takes 9 % less charge for the same work than 64 MHz, and no other
  rate takes less than 64.** That is all a lower voltage can give here, where
  the STM32H5 had 19 %: with a Stop, whose current is nothing beside the
  work's, the rule's 10 % is out of reach by construction.
- **brio's Sleep takes more than twice the data sheet's** here as well
  (1.9 mA at 64 MHz, DS13560 table 30, every peripheral clock off).

**The same work every 125 ms.** Mean current in mA; the load is the share of
the period the work takes at 64 MHz; every Sleep is gated. No strategy was
late in any period.

| strategy | 0 % | 2 % | 10 % | 35 % | 70 % |
|---|---|---|---|---|---|
| 64 MHz, then Stop | 0.007 | 0.174 | 0.677 | 2.44 | 4.90 |
| 48 MHz, then Stop | | | | | 5.06 |
| 32 MHz, then Stop | 0.007 | 0.190 | 0.744 | 2.68 | - |
| 24 MHz, then Stop | | | | 2.79 | - |
| 16 MHz, then Stop | 0.006 | 0.159 | 0.617 | - | - |
| 64 MHz, then Sleep | 2.50 | 2.60 | 2.94 | 4.09 | 5.68 |
| 48 MHz, then Sleep | | | | | 5.26 |
| 24 MHz, then Sleep | | | | 2.95 | - |
| 16 MHz, then Sleep | 0.695 | 0.784 | 1.05 | - | - |
| 8 MHz, then Sleep | 0.516 | 0.601 | 0.856 | - | - |
| 2 MHz, then Sleep | 0.316 | 0.408 | - | - | - |
| variable: 64 MHz, then Sleep at 2 MHz | 0.323 | 0.484 | 0.968 | 2.67 | 5.03 |
| variable: 16 MHz, then Sleep at 2 MHz | 0.322 | 0.445 | 0.817 | - | - |

An empty cell was not measured; a dash cannot finish in time.

**A load with peaks**: seven light periods, then one whose work is 70 % of a
period at 64 MHz, which 48 MHz still finishes in time and 32 does not.

| strategy | 0 % | 2 % | 10 % | 35 % |
|---|---|---|---|---|
| 64 MHz, then Stop | 0.614 | 0.760 | 1.20 | 2.75 |
| 48 MHz, then Stop | 0.632 | 0.783 | 1.24 | 2.83 |
| variable: 32 MHz, 64 for the peak, then Stop | 0.618 | 0.778 | 1.26 | 2.96 |
| variable: 16 MHz, 64 for the peak, then Stop | 0.617 | 0.751 | 1.16 | - |
| 64 MHz, then Sleep | 2.89 | 2.99 | 3.28 | 4.29 |
| 48 MHz, then Sleep | 2.51 | 2.60 | 2.88 | 3.88 |
| variable: 64 MHz, then Sleep at 2 MHz | 0.905 | 1.05 | 1.47 | 2.96 |
| variable: 16 MHz, 64 for the peak, then Sleep at 2 MHz | 0.884 | 1.01 | 1.34 | - |

**The verdict**: the best variable strategy against the best fixed one, in
per cent; "as brio sleeps" leaves every clock on in Sleep.

| load | 0 % | 2 % | 10 % | 35 % | 70 % |
|---|---|---|---|---|---|
| peaks, with a Stop | +0.5 | -1.2 | -3.7 | +7.9 | |
| peaks, no Stop, gated | -64.7 | -61.1 | -53.5 | -23.8 | |
| peaks, no Stop, as brio sleeps | -73.6 | -71.2 | -64.4 | -33.5 | |
| even, no Stop, gated | +2.0 | +9.2 | -4.5 | -9.6 | -4.4 |
| even, no Stop, as brio sleeps | +3.3 | +17.1 | -5.7 | -10.5 | -6.1 |

- **With a Stop: no use**, under any load. 16 MHz then Stop where the work
  fits, 64 MHz then Stop where it does not, and the clock never moves.
- **Peaks and no Stop: useful**, by 24 to 74 %. Two rates, 64 and 2 MHz, give
  most of it: a third, 16 MHz for the light periods, takes off 9 % at most.
- **An even load and no Stop: no use beyond doubt.** The one point at the
  threshold, 35 % as brio sleeps, falls to about 9.7 % once the period's
  drift below is taken out.
- **The fixed rate must be chosen for the load.** Against 32 MHz instead of
  24, and 64 instead of 48, the variable clock seemed to gain 22 and 18 %
  under the even loads of 35 and 70 %: the fault was the fixed clock's.

**What bounds these figures.** The period comes from the RTC on the LSI, an
RC: by the meter's own pace it is up to 1.5 % longer when the chip rests on
the low-power regulator (Stop 1 or 2 MHz) than when it does not, and those
means read that much low. Every point with work lies within 4 % of the sum of
the steady states, and two points measured again came back within 0.1 %. One
chip, at room temperature.

## The clock ladder on the STM32G4

The same question on a chip with three voltages: range 1 boost for 170 MHz,
range 1 up to 150, range 2 up to 26. `experiments/energy/stm32g4/clock_ladder.cpp`
names the rates; the body, the host's script, the rule and the tables' terms
are the STM32G0's, above.

**The set-up.** A NUCLEO-G474RE powered by its USB, the SDM3065X in the place
of JP6 on its 200 mA range, JP8 on [2-3] so that VREF+ is fed through the
meter too. The period comes from the LSE crystal. In Standby, where the data
sheet gives the chip half a microampere, the meter reads 0.216 mA: the
board's share, subtracted below. The lowest rate is 16 MHz, the lowest brio
offers on this chip; its low-power run mode is not measured.

**The prediction, written before measuring**, from DS12288 tables 21 and 28:
26 MHz does the same work with 14 % less charge than 128 MHz and 19 % less
than 170, so that with a Stop the peaks gain 7 to 8 %, under the rule's 10 %;
without a Stop the variable clock wins clearly. The verdict held; the gain
with a Stop came out smaller, because the charges differ by 5 and 11 %.

| HCLK | Run | Sleep | Sleep, gated | charge per round |
|---|---|---|---|---|
| 170 MHz, PLL, range 1 boost | 32.9 mA | 11.0 mA | 9.11 mA | 19.4 uC |
| 150 MHz, PLL, range 1 | 27.4 mA | 9.19 mA | 7.64 mA | 18.5 uC |
| 128 MHz, PLL, range 1 | 23.2 mA | 7.96 mA | 6.63 mA | 18.3 uC |
| 64 MHz, PLL, range 1 | 11.9 mA | 4.30 mA | 3.64 mA | 18.8 uC |
| 26 MHz, PLL, range 2 | 4.47 mA | 1.84 mA | 1.61 mA | 17.3 uC |
| 16 MHz, HSI16, range 2 | 2.70 mA | 1.11 mA | 0.97 mA | 17.1 uC |

Stop 1 takes 64 uA, Stop 0 234 uA.

**The same work every 125 ms**, mA; the load is the share of the period the
work takes at 170 MHz; every Sleep is gated.

| strategy | 0 % | 2 % | 10 % | 35 % | 70 % |
|---|---|---|---|---|---|
| 170 MHz, then Stop | 0.069 | 0.682 | 3.28 | 11.6 | 23.0 |
| 128 MHz, then Stop | 0.068 | 0.644 | 3.11 | 10.9 | 21.8 |
| 64 MHz, then Stop | 0.068 | 0.663 | 3.18 | 11.2 | - |
| 26 MHz, then Stop | 0.069 | 0.606 | 2.89 | - | - |
| 16 MHz, then Stop | 0.067 | 0.593 | - | - | - |
| 170 MHz, then Sleep | 9.12 | 9.56 | 11.5 | 17.5 | 25.9 |
| 128 MHz, then Sleep | 6.63 | 7.05 | 8.79 | 14.4 | 22.0 |
| 64 MHz, then Sleep | 3.64 | 4.05 | 5.84 | 11.5 | - |
| 26 MHz, then Sleep | 1.61 | 1.96 | 3.44 | - | - |
| 16 MHz, then Sleep | 0.97 | 1.32 | - | - | - |
| variable: 128 MHz, then Sleep at 16 MHz | 0.98 | 1.53 | 3.89 | 11.4 | 21.8 |
| variable: 64 MHz, then Sleep at 16 MHz | 0.98 | 1.53 | 3.85 | 11.2 | - |
| variable: 26 MHz, then Sleep at 16 MHz | 0.98 | 1.40 | 3.20 | - | - |

**A load with peaks**: seven light periods, then a heavy one. A peak of 70 %
fits 128 MHz; one of 90 % fits 170 MHz alone.

| strategy | 0 % | 2 % | 10 % | 35 % |
|---|---|---|---|---|
| *peaks of 70 %* | | | | |
| 128 MHz, then Stop | 2.78 | 3.30 | 5.40 | 12.3 |
| variable: 64 MHz, 128 for the peak, then Stop | 2.76 | 3.29 | 5.48 | 12.5 |
| variable: 26 MHz, 128 for the peak, then Stop | 2.78 | 3.24 | 5.25 | - |
| 128 MHz, then Sleep | 8.59 | 8.95 | 10.4 | 15.4 |
| variable: 128 MHz, then Sleep at 16 MHz | 3.58 | 4.08 | 6.13 | 12.7 |
| variable: 64 MHz, 128 for the peak, then Sleep at 16 MHz | 3.57 | 4.05 | 6.11 | 12.6 |
| variable: 26 MHz, 128 for the peak, then Sleep at 16 MHz | 3.58 | 3.95 | 5.53 | - |
| *peaks of 90 %* | | | | |
| 170 MHz, then Stop | 3.75 | 4.33 | 6.57 | 13.8 |
| variable: 64 MHz, 170 for the peak, then Stop | 3.75 | 4.30 | 6.56 | 13.5 |
| variable: 26 MHz, 170 for the peak, then Stop | 3.77 | 4.24 | 6.23 | - |
| 170 MHz, then Sleep | 11.8 | 12.2 | 13.8 | 19.1 |
| variable: 170 MHz, then Sleep at 16 MHz | 4.56 | 5.08 | 7.32 | 14.3 |
| variable: 64 MHz, 170 for the peak, then Sleep at 16 MHz | 4.61 | 5.05 | 7.08 | 13.5 |
| variable: 26 MHz, 170 for the peak, then Sleep at 16 MHz | 4.56 | 4.92 | 6.54 | - |

**The verdict**: the best variable strategy against the best fixed one, in
per cent.

| load | 0 % | 2 % | 10 % | 35 % | 70 % |
|---|---|---|---|---|---|
| peaks of 70 %, with a Stop | -0.7 | -1.6 | -2.9 | +1.5 | |
| peaks of 90 %, with a Stop | +0.1 | -2.1 | -5.2 | -2.3 | |
| peaks of 70 %, no Stop, gated | -58.4 | -55.9 | -47.0 | -18.5 | |
| peaks of 70 %, no Stop, as brio sleeps | -62.0 | -59.8 | -51.6 | -21.9 | |
| peaks of 90 %, no Stop, gated | -61.3 | -59.6 | -52.7 | -29.2 | |
| peaks of 90 %, no Stop, as brio sleeps | -65.1 | -63.6 | -57.0 | -32.7 | |
| even, no Stop, gated | +0.6 | +6.4 | -6.9 | -2.3 | -1.2 |
| even, no Stop, as brio sleeps | +0.6 | +6.7 | -7.3 | -1.3 | -2.4 |

- **With a Stop: no use**, not even when the peak needs the boost.
- **Peaks and no Stop: useful**, by 18 to 65 %.
- **An even load and no Stop: no use**, with a fixed rate fitted to it.

Every point with work lies within 1.6 % of the sum of the steady states, and
no period was late. One chip, at room temperature.

## The clock ladder on the STM32F446

The oldest of the four STM32 and the one with the most voltages: the over-drive
for 180 MHz, scale 1 for 168, scale 2 for 144, scale 3 from 120 down.
`experiments/energy/stm32f4/clock_ladder.cpp` names the rates; the body, the
host's script, the rule and the tables' terms are the STM32G0's, above.

**The set-up.** A NUCLEO-F446RE powered by its USB, the SDM3065X in the place
of JP6 on its 200 mA range. The PLL runs from the HSI, the period comes from
the LSE crystal, and the lowest rate is the ST-LINK's 8 MHz into HSE. In
Standby the meter reads 1.6 uA: there is no board's share to subtract. Every
pad but the debug port's and the console's is parked as an analog input: left
as reset leaves them, floating digital inputs, they took 1.3 mA in every state
but Standby, fifteen times the Stop itself.

| HCLK | Run | Sleep | Sleep, gated | charge per round |
|---|---|---|---|---|
| 180 MHz, PLL, scale 1, over-drive | 37.3 mA | 11.3 mA | 9.21 mA | 20.6 uC |
| 168 MHz, PLL, scale 1 | 34.0 mA | 10.2 mA | 8.27 mA | 20.2 uC |
| 144 MHz, PLL, scale 2 | 27.9 mA | 8.41 mA | 6.85 mA | 19.4 uC |
| 120 MHz, PLL, scale 3 | 20.8 mA | 6.37 mA | 5.22 mA | 17.5 uC |
| 72 MHz, PLL, scale 3 | 13.1 mA | 4.44 mA | 3.61 mA | 18.5 uC |
| 24 MHz, PLL, scale 3 | 5.40 mA | 2.51 mA | 2.13 mA | 22.7 uC |
| 16 MHz, HSI, scale 3 | 3.30 mA | 1.38 mA | 1.12 mA | 20.9 uC |
| 8 MHz, HSE, scale 3 | 1.98 mA | 1.02 mA | 0.90 mA | 25.1 uC |

The Stop on the low-power regulator takes 87 uA, on the main one 189 uA. The
cheapest rate to work at is 120 MHz, the highest of the lowest voltage: below
it the part of the current that does not follow the clock weighs on more time.

**The same work every 125 ms**, mA; the load is the share of the period the
work takes at 180 MHz; every Sleep is gated.

| strategy | 0 % | 2 % | 10 % | 35 % | 70 % |
|---|---|---|---|---|---|
| 180 MHz, then Stop | 0.095 | 0.903 | 3.82 | 12.9 | 25.9 |
| 168 MHz, then Stop | 0.100 | 0.891 | 3.74 | 12.6 | 25.3 |
| 144 MHz, then Stop | 0.094 | 0.852 | 3.59 | 12.1 | 24.3 |
| 120 MHz, then Stop | 0.092 | 0.777 | 3.24 | 10.9 | - |
| 72 MHz, then Stop | 0.093 | 0.887 | 3.46 | 11.5 | - |
| 24 MHz, then Stop | 0.093 | 1.01 | 4.18 | - | - |
| 16 MHz, then Stop | 0.088 | 0.888 | - | - | - |
| 180 MHz, then Sleep | 9.25 | 9.87 | 12.1 | 19.0 | 28.8 |
| 168 MHz, then Sleep | 8.32 | 8.91 | 11.1 | 17.8 | 27.4 |
| 144 MHz, then Sleep | 6.90 | 7.48 | 9.54 | 16.0 | 25.3 |
| 120 MHz, then Sleep | 5.27 | 5.78 | 7.63 | 13.3 | - |
| 72 MHz, then Sleep | 3.65 | 4.18 | 6.06 | 12.0 | - |
| 24 MHz, then Sleep | 2.16 | 2.71 | 4.65 | - | - |
| 16 MHz, then Sleep | 1.16 | 1.70 | - | - | - |
| 8 MHz, then Sleep | 0.90 | 1.44 | - | - | - |
| variable: 144 MHz, then Sleep at 8 MHz | 0.91 | 1.65 | 4.31 | 12.6 | 24.4 |
| variable: 120 MHz, then Sleep at 8 MHz | 0.91 | 1.57 | 3.95 | 11.3 | - |
| variable: 16 MHz, then Sleep at 8 MHz | 0.91 | 1.54 | - | - | - |

**A load with peaks**: seven light periods, then a heavy one. A peak of 70 %
fits 144 MHz; one of 90 % fits 168.

| strategy | 0 % | 2 % | 10 % | 35 % |
|---|---|---|---|---|
| *peaks of 70 %* | | | | |
| 144 MHz, then Stop | 3.13 | 3.77 | 6.17 | 13.6 |
| variable: 120 MHz, 144 for the peak, then Stop | 3.13 | 3.71 | 5.88 | 12.6 |
| 144 MHz, then Sleep | 9.19 | 9.68 | 11.5 | 17.1 |
| variable: 144 MHz, then Sleep at 8 MHz | 3.85 | 4.50 | 6.84 | 14.1 |
| variable: 120 MHz, 144 for the peak, then Sleep at 8 MHz | 3.86 | 4.43 | 6.49 | 13.0 |
| *peaks of 90 %* | | | | |
| 180 MHz, then Stop | 4.21 | 4.93 | 7.49 | 15.4 |
| 168 MHz, then Stop | 4.15 | 4.83 | 7.24 | 15.1 |
| variable: 120 MHz, 168 for the peak, then Stop | 4.15 | 4.74 | 6.90 | 13.6 |
| 180 MHz, then Sleep | 12.4 | 12.9 | 14.9 | 20.8 |
| 168 MHz, then Sleep | 11.4 | 11.9 | 13.8 | 19.7 |
| variable: 180 MHz, then Sleep at 8 MHz | 4.95 | 5.65 | 8.15 | 15.9 |
| variable: 120 MHz, 168 for the peak, then Sleep at 8 MHz | 4.88 | 5.45 | 7.53 | 14.0 |

**The verdict**: the best variable strategy against the best fixed one, in
per cent.

| load | 0 % | 2 % | 10 % | 35 % | 70 % |
|---|---|---|---|---|---|
| peaks of 70 %, with a Stop | -0.4 | -1.8 | -4.8 | -7.6 | |
| peaks of 90 %, with a Stop | +0.0 | -1.9 | -4.6 | -9.9 | |
| peaks of 70 %, no Stop, gated | -58.1 | -54.2 | -43.5 | -24.1 | |
| peaks of 70 %, no Stop, as brio sleeps | -62.4 | -58.8 | -48.0 | -27.0 | |
| peaks of 90 %, no Stop, gated | -57.2 | -54.3 | -45.5 | -28.9 | |
| peaks of 90 %, no Stop, as brio sleeps | -61.7 | -58.8 | -50.1 | -32.4 | |
| even, no Stop, gated | +1.2 | +7.2 | -15.2 | -5.2 | -3.2 |
| even, no Stop, as brio sleeps | +1.0 | +9.1 | -14.4 | -5.3 | -3.5 |

- **With a Stop: at the rule's edge and under it.** The best case, frequent
  light work and a peak near the chip's ceiling, reads 9.9 % against a fixed
  168 MHz; against a fixed 180 MHz it would have read 11.9.
- **Peaks and no Stop: useful**, by 24 to 62 %.
- **An even load and no Stop: useful at one load in five.** At 10 % the best
  fixed rate measured is 24 MHz, busy three quarters of the time; interpolated
  between 16 and 24, a fixed 20 MHz would narrow the 15 % to about 10.

Every point with work lies within 3 % of the sum of the steady states but the
ones of 2 % at 72 MHz, which take 0.07 mA more with a Stop and 0.24 with a
Sleep at 8 MHz: repeated, the same, and not explained. 72 MHz is the best of
no comparison at that load. The Stop points without work read 2 to 13 uA over
the single Stop. No period was late. One chip, at room temperature.

## The clock ladder on the CH32V203 and the CH32V303

Two RISC-V chips with one regulator voltage: a slower clock buys nothing but a
slower clock. `experiments/energy/ch32vx03/clock_ladder.cpp` names the rates,
the body is the STM32G0's and `experiments/energy/ladder_smu.py` the host's
half; the rule and the tables' terms are those above.

**The set-up.** A CH32V203C8 and a CH32V303CB on WeAct boards wired to each
other, the wires left in place, one board at a time fed on its 3.3 V pins, its
USB unplugged, by the SMU4201 with 100 uF beside it. The supply is 3.0 V, for
the reason below. The PLL runs from the HSI, the period comes from the RTC's
alarm on the LSE crystal, and the pads are parked as analog inputs. This family
gates one clock in Sleep alone, the SRAM's: it changes no figure, so there is
no "gated" column.

The meter sees the whole board. Its share, 0.639 mA on the CH32V203's and
0.617 on the CH32V303's, is the reading in the Stop on the low-power
regulator less the data sheets' 10.5 and 30 uA for it: that Stop is taken, not
measured. Standby would not do as the zero, because the boards take 0.02 to 0.03
mA more in it than in the Stop.

**The prediction, written before measuring.** With a Stop the variable clock is
of no use under any load; under an even load without a Stop it stays between
-3 and +13 %; with peaks of 70 % over light periods of 2 % and no Stop it takes
about 60 % less. It held, but for the even load at 10 %, which reads -5 and -6.

**Steady states.** A round is the CRC-16 of 1024 bytes, some 16600 cycles.

| HCLK | V203 Run | V203 Sleep | V203 charge per round | V303 Run | V303 Sleep | V303 charge per round |
|---|---|---|---|---|---|---|
| 144 MHz, PLL | 10.2 mA | 3.01 mA | 1.17 uC | 16.8 mA | 3.87 mA | 1.94 uC |
| 112 MHz, PLL | 7.98 mA | 2.40 mA | 1.18 uC | 13.2 mA | 3.08 mA | 1.95 uC |
| 72 MHz, PLL | 5.28 mA | 1.69 mA | 1.21 uC | 8.71 mA | 2.22 mA | 2.00 uC |
| 56 MHz, PLL | 4.18 mA | 1.40 mA | 1.24 uC | 6.86 mA | 1.82 mA | 2.02 uC |
| 24 MHz, PLL | 2.01 mA | 0.816 mA | 1.39 uC | 3.18 mA | 1.02 mA | 2.20 uC |
| 20 MHz, PLL | 1.74 mA | 0.743 mA | 1.43 uC | 2.72 mA | 0.923 mA | 2.25 uC |
| 8 MHz, HSI | 0.809 mA | 0.415 mA | 1.68 uC | 1.22 mA | 0.506 mA | 2.53 uC |

The Stop on the main regulator takes 67 uA on the CH32V203 and 95 on
the CH32V303. The cheapest rate to work at is the highest. In Sleep at 144 MHz
the data sheets give 2.8 and 3.5 mA (tables 4-7-1 and 4-7, at 3.3 V, the
peripherals off), close to these; in Run 7.1 and 12.2 (tables 4-6-1 and 4-6),
about 30 % less than these, which is not explained.

**The same work every 125 ms**, mA; the load is the share of the period the
work takes at 144 MHz.

| strategy | 0 % | 2 % | 10 % | 35 % | 70 % |
|---|---|---|---|---|---|
| *CH32V203* | | | | | |
| 144 MHz, then Stop | 0.014 | 0.217 | 1.03 | 3.54 | 7.08 |
| 112 MHz, then Stop | 0.014 | 0.218 | 1.04 | 3.57 | 7.13 |
| 72 MHz, then Stop | 0.013 | 0.224 | 1.06 | 3.67 | - |
| 24 MHz, then Stop | 0.014 | 0.253 | 1.21 | - | - |
| 8 MHz, then Stop | 0.011 | 0.300 | - | - | - |
| 144 MHz, then Sleep | 3.01 | 3.15 | 3.72 | 5.50 | 7.99 |
| 112 MHz, then Sleep | 2.40 | 2.54 | 3.11 | 4.89 | 7.39 |
| 56 MHz, then Sleep | 1.40 | 1.54 | 2.11 | 3.89 | - |
| 24 MHz, then Sleep | 0.816 | 0.958 | 1.53 | - | - |
| 20 MHz, then Sleep | 0.743 | 0.886 | 1.46 | - | - |
| 8 MHz, then Sleep | 0.415 | 0.557 | - | - | - |
| variable: 144 MHz, then Sleep at 8 MHz | 0.418 | 0.613 | 1.39 | 3.81 | 7.21 |
| variable: 72 MHz, then Sleep at 8 MHz | 0.417 | 0.611 | 1.39 | 3.79 | - |
| variable: 20 MHz, then Sleep at 8 MHz | 0.417 | 0.607 | 1.37 | - | - |
| *CH32V303* | | | | | |
| 144 MHz, then Stop | 0.036 | 0.371 | 1.71 | 5.88 | 11.7 |
| 112 MHz, then Stop | 0.035 | 0.373 | 1.72 | 5.91 | 11.8 |
| 72 MHz, then Stop | 0.035 | 0.382 | 1.77 | 6.07 | - |
| 24 MHz, then Stop | 0.035 | 0.413 | 1.92 | - | - |
| 8 MHz, then Stop | 0.032 | 0.461 | - | - | - |
| 144 MHz, then Sleep | 3.87 | 4.13 | 5.16 | 8.38 | 12.9 |
| 112 MHz, then Sleep | 3.07 | 3.33 | 4.37 | 7.59 | 12.1 |
| 56 MHz, then Sleep | 1.82 | 2.08 | 3.11 | 6.32 | - |
| 24 MHz, then Sleep | 1.02 | 1.28 | 2.32 | - | - |
| 20 MHz, then Sleep | 0.922 | 1.18 | 2.22 | - | - |
| 8 MHz, then Sleep | 0.506 | 0.764 | - | - | - |
| variable: 144 MHz, then Sleep at 8 MHz | 0.510 | 0.837 | 2.14 | 6.18 | 11.9 |
| variable: 72 MHz, then Sleep at 8 MHz | 0.510 | 0.838 | 2.15 | 6.21 | - |
| variable: 20 MHz, then Sleep at 8 MHz | 0.510 | 0.829 | 2.10 | - | - |

**A load with peaks**: seven light periods, then a heavy one. A peak of 70 %
fits 112 MHz; one of 90 % fits 144 alone.

| strategy | 0 % | 2 % | 10 % | 35 % |
|---|---|---|---|---|
| *CH32V203, peaks of 70 %* | | | | |
| 144 MHz, then Stop | 0.898 | 1.07 | 1.78 | 3.99 |
| 112 MHz, then Stop | 0.904 | 1.08 | 1.80 | 4.02 |
| variable: 72 MHz, 144 for the peak, then Stop | 0.898 | 1.08 | 1.82 | 4.10 |
| variable: 8 MHz, 144 for the peak, then Stop | 0.895 | 1.15 | - | - |
| 112 MHz, then Sleep | 3.02 | 3.15 | 3.65 | 5.20 |
| variable: 112 MHz, then Sleep at 8 MHz | 1.26 | 1.43 | 2.11 | 4.22 |
| variable: 8 MHz, 144 for the peak, then Sleep at 8 MHz | 1.26 | 1.39 | - | - |
| *CH32V203, peaks of 90 %* | | | | |
| 144 MHz, then Stop | 1.15 | 1.32 | 2.04 | 4.24 |
| variable: 72 MHz, 144 for the peak, then Stop | 1.15 | 1.33 | 2.07 | 4.35 |
| variable: 8 MHz, 144 for the peak, then Stop | 1.15 | 1.40 | - | - |
| 144 MHz, then Sleep | 3.81 | 3.93 | 4.43 | 5.99 |
| variable: 144 MHz, then Sleep at 8 MHz | 1.51 | 1.68 | 2.36 | 4.47 |
| variable: 8 MHz, 144 for the peak, then Sleep at 8 MHz | 1.50 | 1.63 | - | - |
| *CH32V303, peaks of 70 %* | | | | |
| 144 MHz, then Stop | 1.50 | 1.79 | 2.97 | 6.60 |
| 112 MHz, then Stop | 1.50 | 1.80 | 2.98 | 6.64 |
| variable: 72 MHz, 144 for the peak, then Stop | 1.50 | 1.80 | 3.01 | 6.77 |
| variable: 8 MHz, 144 for the peak, then Stop | 1.49 | 1.87 | - | - |
| 112 MHz, then Sleep | 4.20 | 4.43 | 5.34 | 8.14 |
| variable: 112 MHz, then Sleep at 8 MHz | 1.93 | 2.21 | 3.35 | 6.87 |
| variable: 8 MHz, 144 for the peak, then Sleep at 8 MHz | 1.93 | 2.15 | - | - |
| *CH32V303, peaks of 90 %* | | | | |
| 144 MHz, then Stop | 1.91 | 2.21 | 3.38 | 7.02 |
| variable: 72 MHz, 144 for the peak, then Stop | 1.92 | 2.22 | 3.43 | 7.19 |
| variable: 8 MHz, 144 for the peak, then Stop | 1.91 | 2.29 | - | - |
| 144 MHz, then Sleep | 5.32 | 5.54 | 6.45 | 9.26 |
| variable: 144 MHz, then Sleep at 8 MHz | 2.34 | 2.62 | 3.76 | 7.30 |
| variable: 8 MHz, 144 for the peak, then Sleep at 8 MHz | 2.33 | 2.56 | - | - |

**The verdict**: the best variable strategy measured against the best fixed
one, in per cent.

| load | 0 % | 2 % | 10 % | 35 % | 70 % |
|---|---|---|---|---|---|
| CH32V203, peaks of 70 %, with a Stop | -0.3 | +0.6 | +1.8 | +2.8 | |
| CH32V203, peaks of 90 %, with a Stop | -0.2 | +0.5 | +1.3 | +2.7 | |
| CH32V203, peaks of 70 %, no Stop | -58.2 | -55.9 | -42.1 | -18.9 | |
| CH32V203, peaks of 90 %, no Stop | -60.5 | -58.6 | -46.9 | -25.5 | |
| CH32V203, even, no Stop | +0.5 | +9.1 | -6.2 | -2.4 | -2.4 |
| CH32V303, peaks of 70 %, with a Stop | -0.4 | +0.5 | +1.6 | +2.6 | |
| CH32V303, peaks of 90 %, with a Stop | -0.1 | +0.4 | +1.5 | +2.4 | |
| CH32V303, peaks of 70 %, no Stop | -54.2 | -51.4 | -37.3 | -15.6 | |
| CH32V303, peaks of 90 %, no Stop | -56.1 | -53.8 | -41.7 | -21.2 | |
| CH32V303, even, no Stop | +0.8 | +8.5 | -5.1 | -2.2 | -1.9 |

- **With a Stop: no use.** There is no lower voltage to work at, so every rate
  under 144 MHz takes more for the same work, and the one rate that does the
  work best also meets the peaks.
- **Peaks and no Stop: useful**, by 16 to 61 %. All of it is the rest's: one
  switch down to 8 MHz before each Sleep. A third rate for the light periods
  takes off 3 % more at most.
- **An even load and no Stop: no use**, 6 % less at best.

Every point with work lies within 2 % of the sum of the steady states. No
period was late. The CH32V203's peaks and its 20 MHz were taken in a second
session, where six points of the first, repeated, read the same within 0.001
mA. One chip of each, at room temperature.

**Why not 3.3 V.** At 3.3 V the points with work read less than the board takes
at rest. Between two pulses the source's current rang through zero for the whole
period, and over the quiet part of it the meter reported 0.2 to 0.3 mA less than
the load took, by the balance of charge on the capacitor. At 3.15 and at 3.0 V
the same balance closes within 0.005 mA. What in the instrument depends on the
level is not known: a pulsed point is worth checking against the sum of the
steady states before a series is trusted.

## The clock ladder: the seven chips together

The best variable strategy against the best fixed one, every Sleep of the
STM32 gated; a minus is current the variable clock saves.

| chip | with a Stop, peaks | no Stop, even load | no Stop, peaks |
|---|---|---|---|
| AVR64EA48 | not measured; under an even load, no use | -10 to +11 % | not measured |
| STM32H562 | -3 to -16 % | -19 to +7 % | -42 to -69 % |
| STM32G0B1 | +8 to -4 % | -10 to +9 % | -24 to -65 % |
| STM32G474 | +2 to -5 % | -7 to +6 % | -18 to -61 % |
| STM32F446 | 0 to -10 % | -15 to +7 % | -24 to -58 % |
| CH32V203 | +3 to 0 % | -6 to +9 % | -19 to -61 % |
| CH32V303 | +3 to 0 % | -5 to +8 % | -16 to -56 % |

- **The one ground common to the six 32-bit chips is a load with peaks where
  the chip may not Stop.** There the saving is the rest's, not the work's: the
  clock falls while the core sleeps. On all but the STM32H5 two rates, the
  peak's and the lowest, give most of it; a third for the light periods takes
  off 12 % more at most.
- **With a Stop the saving is the work's alone**, and it is bounded by what
  the lower voltage takes off the charge per round: 19 % on the STM32H5, 9 on
  the STM32G0, 12 on the STM32G4, 15 on the STM32F446, less the share of the
  peaks, which cannot use it. The STM32H5 alone passes the rule, against a
  fixed 250 MHz; the estimate in its section puts a fixed 200 MHz, which brio
  does not offer, within 10 % of the variable clock. The STM32F446 comes to
  9.9 % at its best. The CH32 pair has one voltage, and nothing to save.
- **A Stop, where the program can take one, beats every choice of rate**: at
  loads of 2 and 10 %, even or with peaks, the best strategy without a Stop
  takes from 1.05 to 2.6 times the current of the best with one.

## Status

This section is about the event logger and its meter.

Instrument and choreography complete and bench-validated; the first
map point is measured. The meter speaks IMEAS / VMEAS / ZERO / WIT /
WOPEN-WSTAT-WCLOSE (free-running energy windows, zero overruns) /
JARM-JLOG (signature + toggle decoding) / STIM-SSTAT (seeded DAC
bursts with the golden vector) / JVERDICT (per-burst latency or MISS).
The logger runs the full choreography with strategies 0 sprint,
1 pace, 2 static_low, 3 rehearsal, 4 sprint_duty. First point (seed
12345, 15 bursts, 50 ms, gaps 500+700 ms, 300 CRC iterations, 18.2 s
window, all deadlines met by all strategies):

    sprint (ADC free-running watch)  284.3 mJ   73 ms latency
    pace   (3 -> 24 MHz per burst)   232.4 mJ   79 ms
    static_low (6 MHz fixed)         234.0 mJ  296 ms
    sprint_duty (1 conv per tick)    168.6 mJ   74 ms

The pre-registered prediction survived one refutation and one repair:
the naive free-running watcher loses to clock adaptation (the watching
floor dominates), the frugal watcher beats it by 27% - HOW you watch
is worth a factor ~1.7, more than any clock choice. Two protocol bugs
were bench-caught and fixed on the way: a START swallowed right after
the SDADC re-enable (WOPEN now start-and-verifies) and the VMEAS
SUPC.SEL excursion gliching the DAC's shared bandgap into fake bursts
(the DAC parks at zero during V measurements).

Not built yet: run.py and the two-layer logs (a hand-driven
first_point.py stands in), the map sweep, the 4.2/3.0 V brackets, the
capacitor instance. The ADuM-on-the-domain problem gates the cap
instance only PARTLY: ranking cross-checks work with the clone
subtracted analytically (its I(V) characterized at the bracket
voltages, the correction integrated over the SAR's recorded V(t)),
but the lambda->0 corner - the sleep-assumption validation, the cap
instance's main job - needs the ADuM physically out: a ten-minute
bodge on rev 1.1 (lift VDD2, strap it upstream of the jumper), which
rev 1.2 merely turns into a jumper. Cap-mode command-and-config goes
through EEPROM anyway (configure under USB, persist, boot autonomous
from the cap): a depowered ADuM costs cap runs nothing.
