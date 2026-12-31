# The harness and its partner

**No board has run any of this.** The partner's program is written and
linked for its chip, and its roles, its commands and its watch are judged
on a PC, against a model of the chip's PIO and against the models of ST's
I2C. What a wire, a pad, a resistor or a supply does to them is not known
yet; the figures of this page that come from a model or from a data sheet
say so.

The harness is a fixed set of wires for testing one board at a time. At one
end sits the board under test, at the other an RP2350B that stays there, the
**partner**: told by lines of text, it becomes the UART, the SPI or the I2C
at the far end of the board's wires, or an instrument on them. It can also
do what a well-behaved peer never does: answer with a wrong parity, hold a
clock, drive a select in the middle of a frame.

This page is for whoever wires a board to it or writes a test that asks for
it. The program is `rp2350/src/apps/partner.cpp`; the roles, the text and
the watch are `test/partner/`.

## The ten nets

Each net is one wire between a pad of the board under test and a pad of the
partner. The names are what the commands use.

| net | partner's pad | what it is |
|---|---|---|
| `sck` | GP2 | the SPI's clock |
| `miso` | GP3 | the client's data to the host |
| `mosi` | GP4 | the host's data to the client |
| `nss` | GP5 | the select, low while a frame goes unless told otherwise |
| `rdy` | GP6 | a spare wire of the link: a trigger, or a "ready" |
| `scl` | GP7 | the I2C's clock, pulled up on the harness |
| `sda` | GP8 | the I2C's data, pulled up on the harness |
| `tx_rx` | GP9 | serial data; the partner's transmitter unless told otherwise |
| `rx_tx` | GP10 | serial data; the partner's receiver unless told otherwise |
| `cts_rts` | GP11 | flow control, or a timer's third wire |

The names of the serial nets are those of a link between two USARTs of one
board, which the same ten wires can be: `tx_rx` from the first's transmitter
to the second's receiver, `rx_tx` back. To the partner it is all one: a role
that has a net to choose takes any of the ten.

**`scl` and `sda` are never driven high.** Every output on them only pulls
low, and nothing stands between the board's and the partner's. What would
drive one of the two high is refused: `level=1` of `@drive` and `@fault`, and
the wave, the quadrature and the UART's transmitter, which drive both ways.

Beside the nets:

| partner's pad | goes to |
|---|---|
| GP12, GP13 | the board's console, UART0 out and in, 115200 8N1; let go of until `@console on=1` |
| GP14 | the board's reset line, driven low or let go of, never high |
| GP25 | the partner's own LED: lit while something is armed |
| GP40 | the board's 3.3 V supply through the divider below |
| USB | the PC, which sends the lines |
| GND | the board's ground, on more than one wire |

## What the harness has beside wires

**A resistor in series at each push-pull output of the board under test,
before the partner's tap.** A fault holds a net that the board is driving. On
a bare wire that is two outputs shorted against each other; with a resistor R
at the board's output the partner's level wins at the tap, and the current is
what R lets through. **The value is not chosen.** What bounds it:

- *The current of a fight* is at most 3.3 V / R: 3.3 mA at 1 kOhm, 10 mA at
  330 Ohm. The partner's pads are set to 4 mA, at which the chip promises a
  low of 0.5 V at most and a high of 2.62 V at least (RP2350 datasheet
  14.9.4). For a low that holds by that promise R is at least
  (3.3 - 0.5) V / 4 mA = 700 Ohm. The chip's strongest setting, 12 mA,
  would allow 233 Ohm; the program does not use it.
- *The edges*: the board's own output now charges the net's capacitance C
  through R. The partner reads a high from 2.0 V up and a low from 0.8 V
  down (same section), so an edge arrives late by 0.93 RC when it rises and
  by 1.42 RC when it falls. C is the pads and the wire, and nobody has
  measured it here. Were it 30 pF, 700 Ohm would cost 20 and 30 ns, and
  233 Ohm 7 and 10 ns. Half a period of a 10 MHz clock is 50 ns.

So the two pull against each other: a resistor that makes every fight safe by
the data sheet slows the fastest clocks, and one that does not slow them
relies on fights being short. The I2C's two nets need none, their outputs
only pull low; nor does a net the board does not drive.

**Pull-ups on `scl` and `sda`**, to the board's supply. The partner's own
pulls are off.

**A divider by two from the board's 3.3 V to GP40.** Without it the
converter's full scale would be the very value it is to read. A proposal:
two resistors of 2.2 kOhm. The converter's input is 100 kOhm at least
(14.9.4), which takes about one per cent off the reading of such a divider
and five off one of two 10 kOhm. The lower resistor belongs on the partner's
side of the connector, so that with no board there the pad reads zero and
nothing is driven. The partner sees a supply from 2.9 V up, and has lost it
under 2.7 V.

**Two supplies, one ground.** Each board has its own USB; the 3.3 V of the
two are never joined.

## Powering it

The partner first. Its pads out of reset are inputs, its program drives none
of them before a line asks, and it is the one that watches the other's
supply. The reverse order is kinder than it looks on the ten nets, whose pads
take 3.63 V while the chip has no supply (14.9.1 and 14.8.2), but GP40 is not
such a pad: the divider would feed the partner's supply through it.

**The partner's chip is stepping A3 or later.** On an A2 a pad that is an
input, its voltage between the two levels, feeds about 120 uA into the wire
and holds it near 2.2 V, against anything weaker than 8.2 kOhm (erratum
RP2350-E9, RP2350 datasheet appendix E; stepping A3 removes it, appendix C).
All ten nets are such inputs most of the time, and the pulls of a board's pads
are weaker than that. `@ping` tells the stepping: `revision` is 2 on an A2, 3
on an A3 and 8 on an A4 (appendix C).

**The reset line is joined last.** Out of reset each pad of the partner has a
pull-down (9.11.3, the GPIO registers), 36 to 113 kOhm (14.9.4), until its
program lets go of it: while the chip has no program, while it is being
programmed, and for the first moments after each start. On GP14 this pulls
against the pull-up inside the board's chip, 40 kOhm typically on an STM32H523
(DS14540 5.3.15) and on an STM32G0B1 (DS13560 5.3.15), and the line stands at
1.6 to 2.4 V. An STM32G0B1 takes its reset for released from 0.7 x 3.3 V =
2.31 V, and one whose line does not pass that at power-on does not leave the
reset (same section). So:

- the partner is programmed, and powered, before the reset wire is joined;
- a board without a pull-up of its own on that line gets one of 10 kOhm to its
  3.3 V. Beside the chip's 40 kOhm it is 8 kOhm, and against the strongest
  pull-down the line stands at 2.7 V: the partner may then start again, its
  watchdog's doing among other causes, without holding the board in reset.

The order:

1. The partner alone on its USB, its program in it. The LED stays dark, and
   `brio partner ping` answers. Then its USB off again.
2. Everything unpowered: ground, then the nets and the divider.
3. The partner's USB. `brio partner supply`: `mv` near 0 and `seen=0`.
4. The reset line.
5. The board's supply. `brio partner supply` again: near 3300, and `seen=1`.
6. `brio partner read`: `scl=1` and `sda=1`, or the pull-ups are not there.

To take a board off: end whatever `brio` is running, which lets go of every
net, then remove the board's supply, then the wires, the reset line first.

## Asking from the PC

The manifest entry of the board on the harness names the partner, by the name
the partner has in the manifest itself:

```python
"h523": {"board": "h523ce", ..., "partner": "r2350.u"},
```

A board that names none is run exactly as before.

```bash
brio run h523 s                           # the letter's own lines go to the partner and come back
brio partner ping                         # one line by hand, the '@' left out
brio partner "wave net=sck hz=1000000 pulses=0 for=5000000000" --hold 5
brio partner "record after=nss- every=20" --record nss.vcd
brio partner < lines.txt                  # one line after another
```

`brio run` stands between the two: a line the board prints with `@` in its
first column goes to the partner, and the partner's answer goes to the board's
console. `--record` waits for the recorder to be full, or takes what there is
after `--wait` seconds, and writes a VCD file, which any waveform viewer
opens.

**What a line armed lasts as long as the `brio` that sent it.** The partner
watches the port's DTR line, which falls when the program that opened the
port ends. A role that has to outlast its line needs `--hold`, or a run.

## Asking from a suite

`test/st/partner_link.hpp` is the board's side: a letter asks a line, waits a
second at most, and reads the answer's fields. Where nobody answers, the
letter skips. An `@no` to the first question is not that: the harness is meant
to be there and does not work, as when the PC cannot open the partner's port,
and the letter fails with the answer printed.

```cpp
using Link = PartnerLink<Desk>;
if (!Link::there(Desk::bench)) {
    return;                               // skipped, or failed: judged already
}
bool armed = Link::ask("i2c-ear") && Link::ask("i2c-target address=0x42 take=3");
// ... the transfer to judge ...
bool heard = Link::ask("report role=i2c-ear") && Link::text("story") == "S,84+,1+,P";
(void)Link::ask("release");
```

The lines may also go by a wire of their own, GP12 and GP13, for a board
whose console no PC is on: `@console on=1`, from the PC, opens it. The
partner's transmitter then drives the board's receive line, so the PC's
adapter must not be on that line too. Only the PC closes it again: `@release`
from the board lets go of everything else.

## The lines

A line begins with `@` in its first column and has at most 240 characters.
After it a verb, then `name=value` fields in any order. Times are in
nanoseconds, rates in hertz; a list is hexadecimal numbers between commas; an
edge is a net and `+` for its rise or `-` for its fall. The answer is one
line, `@ok` with fields or `@no` with a reason. The full grammar is the
opening comment of `test/partner/command.hpp`.

In the examples each line is followed by its answer. They were taken with
the partner alone on the model, no board on the nets: a role can hear another
one, which is also the first thing to try on a real harness.

### Whether it is there

```
@ping
@ok partner=1 sys-hz=150000000 supply=1 revision=8
@supply
@ok mv=3300 seen=1
@read net=scl
@ok scl=1
```

`@read` without a net reads all ten. `revision` is the partner's own chip's
("Powering it").

### What every arming command has

A command that makes the partner do something **arms** a role: the role waits
for its edge, or begins at once. Three fields are common to all of them.

- `for`: the role's longest time, 2 s unless said, 60 s at most. When it is
  over the role lets go of its nets, done or not.
- `after`, for the roles that can wait: the edge that starts them. **It must
  be the edge of a level that stays**, not of a pulse: the partner looks at
  the net at its own pace, and the edge counts only when the level before it
  and the level after it have each been seen. How long that is depends on the
  role's rate: 314 ns for an SPI host at 100 kHz, 140 ns for a UART's
  transmitter at 115200 baud. The answer says it as `stays`.
- `stays`, with `after`: how long the board promises each level to last. The
  partner answers `@no` when that is too short for the role. Without the field
  it cannot know, unless the edge comes from another of its own roles, which
  it checks.

```
@uart-tx data=55 after=rdy+ stays=100
@no stays: too short a level to be seen at this rate
@uart-tx data=55 after=rdy+ stays=1000
@ok role=uart-tx for=2000000000 stays=140
```

Arming a role again ends what it was doing; so does a line for it that is
refused, whatever was wrong with it. Nothing changes after an `@no` to a line
with a character no text has or longer than 240, which could be anybody's, to
an unknown verb, and to `@drive` and `@pull`, which add a net to those held by
hand: the nets held before stay held. A net that another role drives is not
taken from it:

```
@wave net=rdy hz=1000000 pulses=0
@ok role=wave for=2000000000 low=500 high=500 hz=1000000
@drive net=rdy level=0
@no rdy is driven by wave
```

### The recorder

It samples the ten nets every `every` nanoseconds, from an edge (`after`), a
level (`level`) or at once, `n` samples or as many as fit, 98304.

```
@record after=sck+ every=100 n=3000
@ok role=record for=2000000000 stays=100 sample-ps=100000 n=3000
@wave net=sck hz=1000000 duty=30 pulses=100
@ok role=wave for=2000000000 low=700 high=300 hz=1000000
@report role=record net=sck
@ok role=record armed=1 done=0 samples=1989 rises=99 falls=100 period-least=1000 period-most=1000 period-mean-ps=1000000 high-least=300 high-most=300 high-mean-ps=300000
@report role=record from=sck+ to=sck-
@ok role=record armed=1 done=1 samples=3000 delays=99 delay-least=300 delay-most=300 delay-mean-ps=300000
```

A mean is in picoseconds, everything else in nanoseconds, and no figure is
finer than the samples are apart. `@vcd` sends the recording itself, and is
the PC's alone; `brio partner --record` asks for it.

The recorder drives nothing and does not ask for the board's supply, so it
takes the board's own power-up, and its power going away: arm it, with an
`after` on the net that tells, or a long `every` (98304 samples of 10 us are
a second), then switch.

### Clocks and encoders

`@wave` by rate and duty in per cent, or by `low` and `high`; `pulses=0` goes
on for its longest time. With `after` it starts at an edge, with `again` it
answers every edge with one pulse. `@quadrature` drives two neighbouring nets,
`miso` and `mosi` unless `a` and `b` say others, as an encoder turning
`steps` steps, forward or `back`.

```
@wave net=cts_rts low=2000 high=500 pulses=3 after=rdy+
@ok role=wave for=2000000000 stays=7 low=2000 high=500 hz=400000
@quadrature steps=400 step=10000 back=1
@ok role=quadrature for=2000000000
```

### A fault

`@fault` counts the edges of the net it watches and, at the `count`th, holds
another net at a level for a time, or for a number of `edges` of the net it
watches. `wait` puts the hold off by a time. `@stretch` is the fault an I2C
target commits lawfully: it holds `scl` low from the fall before bit `bit` of
frame `frame`, both from 0, the address being frame 0 and bit 8 the
acknowledge.

```
@fault watch=sck+ count=4 hold=nss level=1 time=2000
@ok role=fault for=2000000000 stays=7
@wave net=sck hz=1000000 pulses=8
@ok role=wave for=2000000000 low=500 high=500 hz=1000000
@report role=fault
@ok role=fault armed=1 done=1 struck=1
@stretch frame=1 bit=4 time=1000000
@ok role=fault for=2000000000 stays=7
```

### A UART

`baud` 115200, `bits` 8, `parity` none, `stop` 1 unless said, and `inverted`;
`off` shifts the transmitter's rate by so many parts per million.
`wrong-parity=1` spoils the parity of one frame, and `break` holds the line
low for so many bits.

```
@uart-rx net=tx_rx n=3 baud=1000000 parity=even
@ok role=uart-rx for=2000000000
@uart-tx data=48,69,21 baud=1000000 parity=even
@ok role=uart-tx for=2000000000
@report role=uart-rx from=0 data=48,69,21
@ok role=uart-rx armed=1 done=1 faulty=none count=3 sum=f18ff8a5 bad=none data=48,69,21
```

In a report of what came in, `count` is how many, `sum` a hash of the values,
`bad` the first that differs from the `data` given to compare, and `from` asks
for the values themselves. `faulty` is the first frame whose parity or stop
bit was wrong. A long transfer needs no list: `pattern=<seed> n=<how many>`
stands for one, on both ends, and `partner::pattern()` is the function.

### An SPI

`mode` 0 to 3, `bits` 4 to 32, `lsb-first`, `select-high`. The client answers
with its values frame by frame; the host also takes `hz`, `gap` between frames
in half periods, and `pulsed` for a select that rises between them. That rise
is short, 100 ns at 1 MHz, and the `gap` is what lengthens it.

```
@spi-host mode=3 hz=1000000 data=11,22,33 after=rdy+
@ok role=spi-host for=2000000000 stays=34 hz=1000000 n=3
@spi-client mode=3 data=a1,b2,c3
@ok role=spi-client for=2000000000 n=3
@drive net=rdy level=1
@ok role=level for=2000000000
@report role=spi-client data=11,22,33
@ok role=spi-client armed=1 done=1 count=3 sum=60fd49f5 bad=none
@report role=spi-host from=0
@ok role=spi-host armed=1 done=1 count=3 sum=a8e6a105 data=a1,b2,c3
```

The host is armed first, and waits. **A client is armed on lines that rest.**
Before a host drives them the select and the clock float, a floating select
may well read low, and the client counts the clock's first move to its resting
level as a bit: every frame after it is one bit late. For a board under test
the same holds: its host is brought up, then the client is armed.

The clock is the board's when the partner is the client; `hz` on
`@spi-client` states it, to be refused when it is past what the client can
answer.

### An I2C

The ear writes down what goes over the two wires, whoever drives them. In its
`story` S is a START, P a STOP, a byte is hexadecimal with `+` when it was
acknowledged and `-` when not, and a number after S or P is how many bits of
a byte it cut short.

```
@i2c-ear
@ok role=i2c-ear for=2000000000
@i2c-host address=0x42 hz=400000 data=1,2
@ok role=i2c-host for=2000000000 hz=392670
@report role=i2c-host
@ok role=i2c-host armed=1 done=1 clocks=27 lost=0 refused=0 count=0 sum=811c9dc5
@report role=i2c-ear
@ok role=i2c-ear armed=1 events=5 full=0 story=S,84-,01-,02-,P
@i2c-target address=0x42 take=3 pattern=9 n=16
@no its place is taken by i2c-host
@release role=i2c-host
@ok
@i2c-target address=0x42 take=3 pattern=9 n=16
@ok role=i2c-target for=2000000000
```

The target acknowledges its address and the first `take` bytes of a write, and
answers reads with its values; `ten=1` makes the address ten bits, `second`
adds one of seven, 0 being the general call. The controller writes `data`,
then reads `read` bytes; `cut` ends the transfer after so many clocks. A
refused byte does not stop it: `refused` in its report says which one was
first. `after=sda-` makes it a second controller, which goes for the bus with
the board's own START, and `lost` says that it gave way. `alone` lets a START
and a STOP stand by themselves, so many nanoseconds apart.

**These roles have no spike filter.** The standard's fast modes suppress
spikes shorter than 50 ns, and so does ST's block (RM0481 53.4.5). The
partner's pads have a Schmitt trigger of 0.2 V (14.9.4) and two flip-flops
(11.5.6.3), so a spike of some nanoseconds on `scl` can be a clock more to the
ear and to the target, while the board's own I2C never saw it. When the
partner and the board disagree on a byte, compare the rises of `scl` in a
recording at full speed with the clocks that were sent before blaming either.

The controller keeps the standard's least times on wires that rise as slowly
as each mode allows, 1000, 300 and 120 ns (RM0481 53.4.9, the table of the
I2C's timings): up to 100 kHz its clock is half high and half low, above that
40 per cent high.

The ear and the quadrature have one place between them, and so have the target
and the controller: the second is refused until the first is released.

### Nets by hand

```
@drive net=cts_rts level=1
@ok role=level for=2000000000
@pull net=rdy up=1
@ok role=level for=2000000000
@let-go net=cts_rts
@ok
```

A pull is the pad's own, 32 to 86 kOhm up and 36 to 113 down (14.9.4).

### The reset, the serial line and the way out

```
@reset time=1000000
@ok
@console on=1
@ok
@release
@ok
```

`@release role=wave` lets go of one role. After any of them `@report` still
tells what the role had counted or recorded, and `ended` why it is over.

## The watch

The partner lets go by itself

- of every role that holds a net, and of the wire to the board's console, when
  the board's supply falls: a level driven into a chip without supply feeds it
  through its pads. No such role arms before the supply is seen. The roles that
  only listen stay: the recorder, the ear, the UART's receiver;
- of every role when the PC's program closes the port, or the USB is unplugged
  or asleep;
- of every role before it resets the board; the wire to its console stays;
- of a role whose `for` is over.

It looks between one command and the next. A command takes microseconds, but a
`@report` over a full recording of nets that never rest takes some 60 ms or
more, counted in the program's instructions and measured by nobody, and the
watch waits for it.

The lamp on GP25 says that something is armed, and darkness that nothing is.
Should the program itself stop turning, the chip's watchdog restarts it within
0.3 s, and its pads are inputs again.

What the watch cannot see is a line that was understood and wrong: a net held
against the board's output. The series resistor bounds the current of that,
and `for` its length.

## How fast

| role | up to |
|---|---|
| SPI client that answers | 12 MHz |
| SPI client that listens (`listen=1`) | 37 MHz |
| SPI host | 25 MHz, 18.75 with the clock's phase 1 |
| UART transmitter, receiver | 75 and 15 Mbaud |
| I2C controller | 2.27 MHz |

**These are the model's figures**: the programs' cycles, which are exact, and
14 ns for pads and wires, on bare nets with a board that answers at once. The
harness will carry less. The commands refuse what is past them; they stand in
one table, `Ceilings` in `test/partner/partner.hpp`, to be replaced by what is
measured on the harness. A role above its real limit gives wrong data, not a
refusal.

## Not covered yet

- Any run on hardware: the ceilings, the resistor's value, the divider, the
  capacitance of a net.
- A partner for a board whose logic is not at 3.3 V: the supply's two
  thresholds are constants.
- Two frames of different lengths in one SPI transfer, and an I2C target that
  stretches the clock by itself (`@stretch` beside it does).
- The board under test's debug port: flashing it is its probe's work.
