# EIC - the External Interrupt Controller (SAM C21)

This document is for a programmer who needs an interrupt or an event
from a pin: a button, an edge from another chip, a level that must wake
the device, a pad edge that starts another peripheral through the event
system. On this family the PORT has no pin interrupts at all; they live
in the EIC, a peripheral of its own with sixteen lines and a
non-maskable one. `Eic` is the block, a monostate (a class whose state
and functions are all static, with no instance to create: there is one
EIC); `ExtInt<Pin>` is one line reached through the pad that carries
it, and `ExtNmi<Pin>` the NMI pad.

The smallest use, the first example of "How to use it" below - a
button on a line, interrupt-driven:

```cpp
using Button = brio::Pin<'B', 22>;
using ButtonInt = brio::ExtInt<Button>;          // EXTINT6, from the header

Eic::init();                                     // APB clock + reset, left DISABLED
Eic::clock_select(EicClock::ulp32k);             // enable-protected: while disabled
ButtonInt::claim(brio::PinPull::up);
Eic::configure_line(ButtonInt::line,
                    {.sense = EicSense::falling, .filter = true});
Eic::enable(true);                               // check the return - see below
ButtonInt::arm(true);
Nvic::enable(Eic::irq());
```

```cpp
extern "C" void EIC_Handler() {
    const uint32_t lines = brio::Eic::isr();      // masked by INTENSET, flags cleared
    if (lines & ButtonInt::mask) { /* ... */ }
}
```

Line by line: `ButtonInt` names the line PB22 carries, its number read
from the device header (a pad the device does not bond to the EIC does
not compile); `Eic::init()` opens the block's bus clock and resets it,
leaving it disabled; `clock_select()` runs the sampled parts of the
block on CLK_ULP32K, the always-running 32 kHz oscillator, which needs
no generic clock channel; `claim()` hands the pad to the EIC
(peripheral function A) with its input buffer on and its pull-up;
`configure_line()` writes the line's sense, filter, asynchronous and
event bits together; `enable(true)` starts the block; `arm(true)` sets
the line's interrupt enable and `Nvic::enable()` the one NVIC line all
sixteen share; and the program's `EIC_Handler` calls `isr()`, which
clears and returns the flags that were both raised and armed, one bit
per line.

What decides correctness even there. Every configuring verb is
enable-protected: `clock_select()` and `configure_line()` answer false
and write nothing while the block is enabled, so the lines are written
between `init()` and `enable()`. `enable()` answers false when the
block is not running, and the usual reason is a line that asks to be
sampled (a filter, or a synchronous edge) while the clock it requests
is not there - the enable then stands pending for ever and nothing is
detected; CLK_ULP32K is the clock that is always there. A level sense
whose pad still matches raises its flag again as soon as it is cleared,
so a handler that only clears spins. `EIC_Handler` is the program's to
define: left undefined, it is the crt's silent spin, entered at the
first armed edge. The configuring verbs are setup verbs, for main or
one active object; `configure_line()` and `release_line()` mask
interrupts around their three read-modify-writes, so configures of two
lines never lose each other's bits, while disable, configure, enable
stays one owner's sequence; `isr()` and the flag verbs are single loads
and stores.

The page, in order: the documents of record; what the silicon does
(the lines and the NMI, the pad-to-line map, the one vector, when a
clock is needed); the errata, read on this silicon's row; the types and
verbs; how to use it (a line, a line as an event generator, the NMI);
the bench findings, among them the wireless stimulus every pad-driven
suite of the stratum uses; what is not covered.

## Documents of record

SAM C20/C21 data sheet DS60001479M ch. 26 - and
errata DS80000740S items 1.11.1 to 1.11.6, of which **exactly one is
this silicon** (see below). Driver: `samc21/eic.hpp`. Family fixture
`test/family_samc21/eic.cpp` plus three negatives under
`brio check samc21`; the bench suite is `test_samc_eic` (a letter is
one command key of its console and the group of verdicts that key
runs; `z`, the all-key, runs nine of them in a row, "Bench findings"
below).

## What the silicon does

**This is where this family keeps its pin interrupts.** PORT has none -
`port.md` says so and stops there - so everything the AVR spells in
`PINnCTRL.ISC` lives in a peripheral of its own, with its own clock, its
own enable, its own event outputs and its own NMI. A pad reaches it
through peripheral function **A**.

**Sixteen lines plus one NMI.** Each EXTINT line has a three-bit sense
(none / rising / falling / both / high level / low level), a
majority-of-three filter, an asynchronous-detection bit and an event
output enable. The NMI has the same vocabulary in a register of its own
and is a line apart in every way: always enabled, taken at any priority,
unmaskable, and **enabled by NMISENSE alone - "the EIC module is not
required to be enabled"** (26.6.4.1).

**The pad-to-line map is not a formula.** PA16 is line 0, PA24 is line
12, PA27 is line 15, PB30 is line 14; up to four pads share one line, and
which pads a package bonds differs (25 on the E, 37 on the G, 51 on the
J). The device header carries one `PIN_P<pad>A_EIC_EXTINT_NUM` per bonded
pad and that is the entire authority here. If two pads of the same line
are muxed to the EIC at once, **only one is active - "the first one
programmed"** (26.6.6 note 2), and which one won is not readable
anywhere.

**One NVIC vector for all sixteen lines.** 26.6.6 says "The EIC has one
interrupt request line for each external interrupt (EXTINTx)", but the
device header gives this part a single `EIC_IRQn` - the same shape the
SERCOM has here, and the same discipline: the ISR body masks INTFLAG with
INTENSET and dispatches on the result.

**The clock is optional, and knowing when is the whole trick** (26.5.3,
26.6.3). Level detection with no filter is asynchronous and needs no
clock; so is edge detection with `ASYNCH` set. Filtering and *synchronous*
edge detection need GCLK_EIC or CLK_ULP32K, selected by `CTRLA.CKSEL` -
and in those modes the pin is sampled, so "pulses with duration lower
than two EIC clock periods may not be properly detected". Table 26-2's
worst cases:

| Detection mode | Latency (worst case) |
|----------------|----------------------|
| level, no filter | 5 CLK_EIC_APB |
| level + filter | 4 EIC clocks + 5 CLK_EIC_APB |
| edge, no filter | 4 EIC clocks + 5 CLK_EIC_APB |
| edge + filter | 6 EIC clocks + 5 CLK_EIC_APB |

**A cleared level flag comes straight back** while the pin still matches
(26.6.3); a cleared edge flag waits for the next edge.

**Enable-protection is the structural rule.** CONFIGn, ASYNCH, EVCTRL
and CTRLA.CKSEL are writable only while CTRLA.ENABLE is zero (26.6.2.1),
so every verb that touches one of them **refuses** while the block is
enabled rather than storing into a register the silicon ignores.

**Every line drives an EVSYS generator.** EVCTRL.EXTINTEO is sixteen bits
wide and ch. 29's generator table lists EXTINT0..EXTINT15 at codes
0x0E..0x1D. 26.6.7's prose says "External event from pin (EXTINT0-7)"; it
is wrong, and the bench says so (below).

## The errata: read the row, not the column

Of six EIC items, **one applies to this chip** (E/G/J, silicon rev F).
This is the chapter where the standing trap bites hardest, because the
item everyone would reach for - 1.11.5 - is N-family only.

- **1.11.1 NMI Exception** (an NMI fires as soon as the config is written,
  with a pull-up and a rising-edge sense): revision **B only**.
- **1.11.2 ASYNCH is not write-protected**: revision **B only**.
- **1.11.3 Spurious Flag** (a flag appears at CTRLA.ENABLE for a
  low/rising/both line with the filter on): revisions **B..E**. Not this
  chip, so `enable()` does **not** quietly clear INTFLAG; on an affected
  part the caller clears INTFLAG after enabling and before arming, which
  is the erratum's own workaround.
- **1.11.4 False NMI Interrupt** on an on-the-fly NMISENSE change:
  revisions **B..E**. `nmi_configure()` likewise leaves NMIFLAG alone and
  says so.
- **1.11.5 Edge Detection** (SYNCBUSY.ENABLE released three EIC clocks
  before edge detection actually works): the **N family only**.
- **1.11.6 Edge Detection in Standby**: **every revision of E/G/J, so
  live here.** With ASYNCH set and the device in Standby only the *first*
  edge is detected; the rest are ignored until it wakes. Microchip's
  workaround for this family is blunt - "asynchronous edge detection
  doesn't work, instead use the synchronous edge detection" - with
  CLK_ULP32K as the cheap clock for it. The driver cannot enforce this,
  because it does not know whether the application ever sleeps:
  `EicLineConfig::asynchronous` carries the obligation in its own
  comment. At revision F the item does not reproduce - see "Bench
  findings".

## Types and verbs

**`EicSense`** - `none`, `rising`, `falling`, `both`, `high`, `low` (the
same encoding serves CONFIGn.SENSEx and NMICTRL.NMISENSE; the two
reserved codes are not spellable). **`EicClock`** - `gclk`, `ulp32k`.

**`EicLineConfig`** - `sense`, `filter`, `asynchronous`, `event_out`:
one line's SENSEx/FILTENx plus its ASYNCH and EVCTRL bits, because those
three registers describe one line between them and a caller who sets them
separately can only get them out of step.
`eic_line_config_valid()` refuses the filter with asynchronous detection
(26.8.10's own note). `eic_needs_clock()` answers the chapter's clock
question from a configuration.

**`EicNmiConfig`** - `sense`, `filter`, `asynchronous`, with the same two
helpers.

**`Eic`** - the block, monostate. `line_count` (16), `config_regs` (2),
`gclk_id`, `irq()`, `event_generator(line)`, `bus_clock`, `reset`,
`enable`/`enabled`, `clock_select` (both ways), `clock(generator)`,
`init`, `release`; `configure_line`, `line_config`, `release_line`;
`flags`/`clear_flags`/`arm`/`disarm`/`armed`/`flag`/`clear_flag`/
`line_mask`, `isr()`; `nmi_configure`, `nmi_config`, `nmi_flag`,
`clear_nmi_flag`, `take_nmi()`.

**`ExtInt<Pin>`** - one line reached through the pad that carries it:
`line`, `mask`, `event_generator`, `claim(pull)`, `release()`, and the
flag/arm/configure verbs bound to that line. A pad the device does not
bond fails to compile, which is the per-package gate with no hand-kept
table behind it. **`ExtNmi<Pin>`** is the same shape for the NMI pad
(PA08 on this family, again from the header).

`eic_extint_line(port, pin)` and `eic_nmi_pad(port, pin)` are the
constexpr map itself, returning -1 / false for a pad this device does not
bond.

## How to use it

**A button on a line, interrupt-driven:**

```cpp
using Button = brio::Pin<'B', 22>;
using ButtonInt = brio::ExtInt<Button>;          // EXTINT6, from the header

Eic::init();                                     // APB clock + reset, left DISABLED
Eic::clock_select(EicClock::ulp32k);             // enable-protected: while disabled
ButtonInt::claim(brio::PinPull::up);
Eic::configure_line(ButtonInt::line,
                    {.sense = EicSense::falling, .filter = true});
Eic::enable(true);                               // check the return - see below
ButtonInt::arm(true);
Nvic::enable(Eic::irq());
```

```cpp
extern "C" void EIC_Handler() {
    const uint32_t lines = brio::Eic::isr();      // masked by INTENSET, flags cleared
    if (lines & ButtonInt::mask) { /* ... */ }
}
```

**A line as an event generator**, with `evsys.hpp` moving the fabric and
this driver supplying the code:

```cpp
Eic::configure_line(LineA::line, {.sense = EicSense::rising,
                                  .asynchronous = true,
                                  .event_out = true});
Eic::enable(true);
Evsys::connect(user, channel, EventChannelConfig{
    .generator = LineA::event_generator,          // published here, not in evsys.hpp
    .path = EventPath::asynchronous,              // works - see "Bench findings"
});
```

**The NMI**, which needs no enable and no arming - and, on a board whose
pads are not all known, an **edge** sense and nothing else: an NMI cannot
be masked, so a level sense on a pad sitting at that level is an
unbreakable loop.

```cpp
using Nmi = brio::ExtNmi<brio::Pin<'A', 8>>;
Eic::bus_clock(true);
Nmi::claim(brio::PinPull::down);
Eic::nmi_configure({.sense = EicSense::rising, .asynchronous = true});
```

```cpp
extern "C" void NonMaskableInt_Handler() { (void)brio::Eic::take_nmi(); }
```

Note the spelling: the vector is `NonMaskableInt_Handler`, the device
header's name. See "Bench findings".

## Bench findings

From `test_samc_eic`: nine letters in `z`, plus `n` (the NMI) and `u`
(the button) outside it. **Nothing to wire.**

**The stimulus technique, which is itself a finding.** A chapter about
*external* pins on a board with no wires needs the chip to move its own
pad, and there are two candidates. Measured:

- **Driving the pad from PORT with the peripheral mux on does nothing.**
  With PMUXEN set for function A, DIR and OUT no longer reach the output
  driver: a HIGH-level line reads its flag as 0 with OUT=0 *and* with
  OUT=1. 28.6.1's "will override the connection between the PORT and that
  I/O pin" reaches the driver.
- **The internal pull does work, and is the stimulus this whole suite
  runs on.** PINCFG.PULLEN survives PMUXEN and the pull's *direction* is
  still the PORT OUT bit (28.6.3.2), so writing OUT walks a free pad
  between the rails through the pull resistor - a real edge on a real
  pin, seen by every sense, filter and event path in this chapter.

Every pad used is first proved electrically free (it follows its own
pull) through PORT, before the EIC sees it.

**THE ENABLE NEEDS THE CLOCK ITS LINES ASKED FOR - and no chapter draws
that consequence.** 26.6.3 says the EIC "automatically requests GCLK_EIC
or CLK_ULP32K to operate" when filtering or synchronous edge detection is
enabled; CTRLA.ENABLE is write-synchronized; what it synchronizes
*against* is that requested clock. So with GCLK_EIC disconnected:

| lines configured | `enable(true)` | CTRLA | SYNCBUSY.ENABLE | edge seen |
|---|---|---|---|---|
| asynchronous edge (requests no clock) | **true** | 0x2 | 0 | **yes** |
| synchronous edge (requests one) | **false** | 0x2 | **1** | no |

The write is *pending*, not lost: connecting the generic clock channel
afterwards, **without touching CTRLA**, completes that same enable and
the line starts detecting with no second write. `enable()` returning
false is the only warning there is, which is why it returns one. The
cheap escape is CLK_ULP32K, which needs no GCLK channel at all and is
always running on this family - measured: a synchronous edge is detected
with `EIC_GCLK_ID` disconnected and CKSEL = ULP32K.

**ONE PAD EDGE IS ONE COUNT, on either path.** The witness is TC4 in
COUNT16 counting events (EVACT = COUNT, TCEI) on its EVSYS user: an
EXTINT0 rising edge over a **resynchronized** channel counts exactly 1
with the channel's EVD set, and the same edge over an **asynchronous**
channel - no channel clock, no edge detector, no status - counts exactly
1 too. A hardware generator crosses the asynchronous path as a software
event does ([evsys.md](evsys.md)).

**Every line is an event generator, not just EXTINT0-7.** 26.6.7's prose
is narrower than its own EVCTRL register and than ch. 29's generator
table. EXTINT9 (generator code 0x17) counts exactly 1 at TC4 through
EVSYS; the same line with EVCTRL.EXTINTEO cleared still raises its
INTFLAG and counts nothing, so the enable bit is the gate and the line is
not.

**A cleared level flag comes straight back** while the pin still matches,
and a cleared edge flag does not - both measured, and the reason a
level-sensitive handler that only clears will spin.

**The filter is a real low-pass.** With CLK_ULP32K (~32 kHz, one period
~30 us) a both-edge filtered line ignores a pull-driven excursion of a
few hundred CPU cycles and catches a settled one, which is 26.6.3's "two
EIC clock periods" made visible.

**One vector, sixteen lines.** An *unarmed* line still raises its
INTFLAG but takes no interrupt; arming one line and moving both leaves
the handler's `isr()` mask naming only the armed one, with the unarmed
line's flag standing untouched.

**THE NMI FIRES WITH THE EIC DISABLED**, which is 26.6.4.1 measured:
NMISENSE alone enables it, no CTRLA.ENABLE and no INTENSET involved. And
sense NONE is the only way to turn one off, since there is no enable to
clear - verified across a further edge.

**THE CORE EXCEPTION VECTORS CARRY THE DEVICE HEADER'S NAMES**, not the
CMSIS-classic ones: the header declares `NonMaskableInt_Handler` and
`SVCall_Handler`, and the crt spells them that way, as all thirty-one
*peripheral* vectors already do. An app that binds `NMI_Handler` or
`SVC_Handler` compiles, links and leaves the real vector pointing at
`Default_Handler`, which on this target is a silent spin - an NMI then
wedges the board with no output at all. Vectors: `EIC_Handler`,
`NonMaskableInt_Handler`.

**One board fact**, from letter `u`: PB22 does **not** follow its own
internal pull and sits LOW with the internal pull-up enabled, so the
user button is not fitted the pull-up-to-ground way. That letter
therefore asserts only what the header and the block guarantee, prints
what the pad does, and offers a ten-second window whose result is
printed and not judged - a suite must not fail for want of a finger.


- **In standby** ([platform.md](platform.md), "Sleep, peripheral by
  peripheral", carries the measurement and the hardware stimulus that
  makes it possible): an EXTINT wakes the device from STANDBY in 7 us;
  a SAMPLED line detects every
  edge of a standby on CLK_ULP32K **and** on a GCLK_EIC whose generator
  has RUNSTDBY clear, because this block has no RUNSTDBY bit of its own
  to ask with and its clock request is honoured in there anyway; and
  **ERRATUM 1.11.6 DOES NOT REPRODUCE** at revision F - an asynchronous
  line detected 100 edges of 100 offered inside ONE standby, exactly as
  a sampled one did, and with the interrupt armed all 100 woke the
  device.

**The falling and low senses, through EVSYS and as an interrupt**
(letter g, every run of ten). A FALLING sense with its event output
crosses EVSYS on the pad's fall - one count per fall, none for the rise
between. A LOW level's event output is the condition itself: high while
the pad is low, so three low phases are three rising edges at the
witness and a parked-high pad none. LOW as an interrupt takes one entry
on the line it names (the handler disarming what it served), and its
flag is a level: cleared with the pad still low it comes back, cleared
once the pad is high it does not. Beside them, the CHANNEL's own
falling-edge detector on a HIGH level's output counts the pad's falls
and not its rises ([evsys.md](evsys.md)); arming that channel on the
already-high level counts one, every run - the increments are what the
letter judges.

**PORT's WRCONFIG verbs** (letter h, [port.md](port.md)): one
`configure_mask()` sets PA09, PA16 and PA17 - both half-words of the
mask, the two stores the verb must make - pulled up (all three read 1)
and then down (all three 0); one `function_mask()` then hands all three
to the EIC with the pull kept, and each line flags the rise its pull
makes.

## Not covered yet

Driver gaps (deliberate):

- **The debouncer** (DEBOUNCEN, DPRESCALER, PINSTATE, 26.6.4.3): SAM
  C20/C21 **N** variants only, and this family's device header does not
  declare the registers at all, so there is nothing to gate and nothing
  to write. It is also the N family's workaround for erratum 1.11.6,
  which this family answers differently.
- **A kernel event out of a pin.** `isr()` gives an app the mask; nothing
  in the framework yet turns an EIC line into a posted event the way
  `util/input_scanner.hpp` turns a polled pin into one.
- **The "first one programmed wins" rule for two pads on one line**
  (26.6.6 note 2) is documented and not policed: the driver cannot know
  which pads an application has muxed, and the silicon does not say which
  one won.

Implemented but not bench-verified:

- **The NMI's filter and its synchronous detection**: the bench NMI is
  edge-sensed and asynchronous by deliberate choice, because a level NMI
  on a board whose pads are not all known cannot be recovered from
  without a reflash.
- **CTRLA.CKSEL = GCLK with a fast generator.** Every measurement here
  runs the EIC at ~32 kHz (OSCULP32K, directly or through a generator),
  which is what makes the filter's threshold visible; a filter designed
  around a megahertz GCLK_EIC is untested.
