# I2C (STM32F4)

The STM32F4's I2C1 to I2C3 are version 1 of ST's block, and their driver and
their document are the version's: **read [../st/i2c_v1.md](../st/i2c_v1.md)
first**, for what the silicon does, the types and verbs, the examples and every
rule of calling. This page holds what the STM32F4 decides around the block -
which instances a part has, their bus clock, interrupt lines and DMA streams,
the filters' register, the pads - and what was measured on this chip.

A program includes `stm32f4/i2c.hpp` and writes `I2c<n>`,
`I2cHost<n, pins, ...>`, `I2cClient<n, pins>` and `I2cPins`. Two facts of this
page decide whether it works: the pads named with the alternate function
numbers of the part's data sheet, which nothing in the code can check, and the
DMA cells, which the build does check. The STM32F410, F412, F413/F423 and F446
also carry an I2C of another design, [fmpi2c.md](fmpi2c.md): the one to reach
for when a bus needs 1 MHz or a rate held through a change of the core's clock.

## Documents of record

RM0090 Rev 22 ch. 27, with RM0390 Rev 6 ch. 24, RM0383 Rev 4 ch. 18 and RM0386
Rev 6 ch. 29, one register description in four manuals; the data sheets'
alternate-function tables for the pads; the DMA request mapping, RM0090 table
43, RM0390 table 28, RM0383 table 27, RM0386 table 29. The errata's I2C items,
ES0206 2.10, ES0298 2.11, ES0287 2.9 and ES0321 2.12, and the driver's answers
to them are on the version's page.

Code: `stm32f4/i2c.hpp`, the family's table of facts and the names, over
`stm32f4/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32f4/i2c.cpp` with the units that must
not compile: an absent instance, one pad twice, a bus with no SDA, a pad on an
absent port, an engine off the request map or on a part class whose manual was
not read, one engine of two, an engine whose element is not a byte. Test suite:
the version's, `test_st_i2c_v1`, which no STM32F4 has run; against a second
board, `test_stm32f4_rubato_i2c` under the preemptive kernel.

## The instances

| | I2C1 | I2C2 | I2C3 |
|---|---|---|---|
| on which parts | all | all | all but the STM32F410 |
| base address | 0x4000 5400 | 0x4000 5800 | 0x4000 5C00 |
| clock gate and reset (RCC_APB1ENR, RCC_APB1RSTR) | bit 21 | bit 22 | bit 23 |
| event and error interrupt | 31, 32 | 33, 34 | 72, 73 |
| transmit cells on DMA1 (stream, channel) | 6, 1; 7, 1; on the F411 also 1, 0 | 7, 7 | 4, 3; on the F411 also 5, 6 |
| receive cells on DMA1 (stream, channel) | 0, 1; 5, 1 | 2, 7; 3, 7 | 2, 3; on the F446 and the F411 also 1, 1 |

**The bus clock is APB1's**, 45 MHz at most on the F42x, F446 and F469, 42 on
the F405 class and 50 on the F411 ([clock.md](clock.md)): FREQ, CCR and TRISE
divide it and never the core's rate. At 45 MHz standard mode is exact and fast
mode is 394736 Hz at duty 2 or 360000 Hz at 16/9; at 42 MHz, 400 kHz at duty 2
is exact.

**A line for the events and one for the errors**, shared with nothing.

**The filters' register** is on every part but the F405 class (F405, F407, F415,
F417), whose device header has none: `I2c<n>::has_filter` says so, and an
`init()` that asks a filter there answers false.

**A DMA cell is a wire**, so an engine whose stream and channel are not one of
the table's does not compile, nor one on a part class whose manual was not read
(`i2c_dma_placements()`): the F401, F410, F412 and F413.

## The pads

AF4 is the I2C's on most pads and AF9 on a few, by the part's data sheet. These
are the pads the version's suite uses, a working set to start from, from the
boards' tables of wires (`test/st/nets_stm32f4.hpp`):

| Board | the host, I2C1 | the client | SMBA, host and client |
|---|---|---|---|
| Nucleo-F446RE | PB6, PB7 (AF4) | I2C2: PB10, PC12 (AF4) | PB5, PB12 (AF4) |
| STM32F411CE | PB6, PB7 (AF4) | I2C2: PB10 (AF4), PB9 (AF9) | PB5, PB12 (AF4) |
| STM32F429I-DISC1 | PB8, PB9 (AF4) | I2C2: PB10, PB11 (AF4) | - |
| 32F469IDISCOVERY | PB8, PB9 (AF4) | I2C3: PA8, PC9 (AF4) | - |

SCL comes first, with a jumper from each host pad to the client's; SMBA's is put
in for this suite alone. On the STM32F429I-DISC1 the four pads also reach the LCD's data
inputs, whose controller stays off; its touch controller, an STMPE811, is on
I2C3, PA8 and PC9. On the 32F469IDISCOVERY PB8 and PB9 are the bus of the
display board's touch controller, at 0x38, with 1.5 kOhm pull-ups, and PC9 is
the microSD socket's data line 1, so the socket must be empty. No other board
has pull-ups on these pads.

`I2cPins::speed` is the slew of the falling edge, `medium` unless the program
says otherwise: an open drain's rising edge is the pull-up's.

## Bench findings

Measured with this family's own host and client over the same registers, not
with the shared driver, which no board has run
([../st/i2c_v1.md](../st/i2c_v1.md), "The suite"). Three wirings: the
STM32F429I-DISC1's I2C3 on PA8/PC9 against the STMPE811; the Nucleo-F446RE's
**self-link**, I2C1 on PB8/PB9 wired to the chip's own FMPI2C1 on PC6/PC7, a
2.2 kOhm pull-up on each line; the same two nodes with a second board on them,
an STM32G0B1RE that runs `twi_peer`, the suites' scriptable target. The
32F469IDISCOVERY's have a section of their own. The costs are
`bench_stm32f4`'s, letter `i`.

### The registers and the wire

- **The chapter's reset values are exact** - every register zero but
  TRISE, which is 0x0002 - and the peripheral clock is off at reset.
- **BUSY stands at reset over an idle wire.** Both pads read HIGH as
  plain inputs and SR2 reads BUSY, because the peripheral's own line
  inputs are low while the pads are not in their alternate function.
  Once `init()` has handed the pads over and pulsed SWRST behind them,
  BUSY reads the wire and is clear. This is the trap of the chapter for
  a bring-up: a peripheral configured before its pads never gets its first
  START out, and no error is raised anywhere.
- **The timing rows at 45 MHz of APB1.** Standard mode is EXACT: CCR
  225, TRISE 46 (1000 ns in whole APB periods plus one), 100000 Hz.
  Fast mode is not: 45 / 1.2 is 37.5, so CCR is 38 and the rate is
  394736 Hz - rounded up in CCR, which is down in frequency, a bus
  never running faster than asked. The 16/9 duty at CCR 5 gives
  360000 Hz. FREQ reads 45 on every row.
- **SCL on the pad, counted while a 32-byte DMA-carried read runs.**
  The tenure is 35 bytes and 315 clocks, and the pad gives 315 rising
  edges (316 when the polling loop is still watching as the STOP's own
  rise comes). The shortest gap between two edges and the mean over the
  whole tenure bracket the bit rate - the mean counts the two address
  phases, whose software sequences stretch SCL low, and the shortest is
  sampled by a polling loop that timestamps a little before the edge it
  sees, in core cycles at 180 MHz:

  | row | CCR | states | shortest gap | mean gap |
  |---|---|---|---|---|
  | Sm 100k | 225 | 100000 Hz | 1730 = 104046 Hz | 1803 = 99833 Hz |
  | Fm 400k duty 2 | 38 | 394736 Hz | 442 = 407239 Hz | 456 = 394736 Hz |
  | Fm 400k 16/9 | 5 | 360000 Hz | 470 = 382978 Hz | 501 = 359281 Hz |

  What the arithmetic states sits inside each bracket - in the fast row
  the mean is the stated rate, the address phases' stretch now under a
  core cycle a clock. The mean is stable run to run; the
  shortest gap moves with the sampling phase (366 to 442 in the duty-2
  row, 413 to 489 in the 16/9 one, across runs of one image) by more
  than the two fast rows differ, which is why the verdict is on the order
  of the three means and not on any one number.
- **The address scan.** Of the 112 addresses from 0x08 to 0x77 exactly
  one answers - 0x41, the STMPE811 the schematic names - and every
  other comes back `i2c_nack_addr`, none any other way. The scan is
  repeatable and a NACK leaves the bus fit for the next tenure.
- **The device answers.** CHIP_ID at 0x00 reads 0x0811 as two bytes MSB
  first through a write-then-read tenure, ID_VER at 0x02 reads 0x03,
  and eight tenures in a row give the same bytes.
- **The three receive procedures agree byte for byte.** The same eight
  registers read one at a time, two at a time (POS and the single BTF)
  and eight in one tenure (RxNE, then the BTF pair at the tail) give
  the same eight bytes; a sixteen-byte read is one tenure and ends
  `i2c_ok`.
- **A register written reads back exactly**, and the device's own soft
  reset goes out over the same bus and brings it back. (One pattern of
  that register the DEVICE masks - a device rule, not a bus one.)
- **The kernel's arbiter is unchanged on this architecture.** Four
  tenures through `I2cBus` give four `i2c_ok` replies; a probe of an
  address nobody answers gives `i2c_nack_addr` to the requester
  untouched; six posted into a four-deep queue are all answered, the
  overflow rejected immediately; an idle bus votes for the sleep.
- **The DMA engines carry both phases, at any length.** An eight-byte
  write-then-read through DMA1 streams 4 and 2 on channel 3 is byte-exact
  against the same read on the pump, and a two-byte write through the
  transmit engine reaches the device. On the Nucleo-F446RE's self-link
  the mechanism each Request names was read on the streams themselves: under `dma` the one-byte index, a one-byte read and a
  one-byte write each start their stream - its memory address, zeroed
  before the tenure, names the tenure's buffer after it - and enter its
  vector once; under `interrupt` the engined host starts no stream; and
  `dma` on the engineless host is answered `i2c_rejected`, CR1 and CR2
  untouched and MSL clear, the next read on that host exact.
- **SWRST puts the whole register file back**, the configuration
  included (CCR 0x00E1 -> 0, OAR1 -> 0, PE down), which is why
  `recover()` rewrites the timing behind it; the bus works immediately
  after. `unstick()` on a healthy wire returns 0 and drives nothing,
  and the pads come back to the peripheral.
- **No bus error was seen** in any of these runs, spurious or otherwise.
- **The target half, against a controller on another board.** As the
  instrument of another target's I2C suite, `I2cClient<1>` on PB8/PB9
  answered a foreign controller at its own address
  over tens of thousands of tenures in both directions - 25100
  tenures of sixteen bytes in ten seconds in fast mode with no error at
  either end - and 27.3.3's BTF stretch was shown to fall AFTER the
  ninth pulse: a twenty-byte read closes on the controller's NACK, which
  it could not if the target held the clock before it. Two things a
  program over this half must know. **A byte written into DR outside a
  read tenure wedges the next one**: the target holds SCL low for ever
  with SR1 reading zero, SR2 showing BUSY and TRA and DR full, and
  nothing short of the peripheral's RCC reset lets the line go - so a give
  pump must follow the direction of the last address match and not TxE,
  which stands between tenures too. And the byte the shifter is asked
  for one ahead survives a tenure even when TxE stands, so the PE cycle
  that drops it (27.6.1, the address and the timing surviving - measured)
  belongs at the end of every read, with PE held down for a few bus
  cycles and no longer: two adjacent stores are one bus cycle, and a
  microsecond-wide window makes the target deaf to a controller that
  opens its next tenure at once. That cycle is `flush()`'s, run whatever
  TxE says, PE held down across three reads of CR1 with interrupts masked
  across that window and the write-back of ACK and ALERT after it, so
  that no handler stretches the window or runs with PE up and ACK still
  down.
- **The flags' own timings**, at 180 MHz with 45 MHz on APB1. TXE rises 17
  cycles after ADDR's clear, and again 20 cycles after the first byte's store,
  as that byte moves into the shifter. BTF, with DR left empty behind the last
  written byte and the repeated START asked for, stands until the START is out:
  2950 cycles at 100 kHz and 700 at 400; with a byte stored in DR it never
  rises, and the address stored at SB replaces that byte (read back). BTF behind
  a write's STOP stands until the STOP is on the wire: a vector left on it was
  entered sixteen times more a tenure at 100 kHz and three at 400.

### On the self-link and against a partner

- **The scan finds 0x2C**, the FMPI2C1's address here, a register file served from the
  chip's own vectors, and 0x6B beside it when the partner runs
  `twi_peer`, every other of the 112 addresses NACKed; the three receive
  procedures agree byte for byte, the scratch register is written and
  read back and the target's reset command restores it, the kernel's
  arbiter and the DMA engines (DMA1 streams 6 and 0 on channel 1, RM0390
  table 28) carry the same tenures, and the recovery verbs behave as on
  the STM32F429I-DISC1. SCL on the pad: 1803, 458 and 503 core cycles of mean gap
  for the three rows, the stated rates within the brackets.
- **The last byte NACKed**: the FMPI2C1 target refusing the
  last of one to four written bytes of a write-then-read - its NACK bit
  set as the byte before is taken (23.7.2) - four times a count, through
  the pump and the engines, at 100 and 400 kHz, the core at 180, 48 and 16
  MHz (a DynamicClock over the three, the console, the tick and the two
  hosts its users). The driver closes from the Sr: 192 refusals of 192 answered
  `i2c_nack_data`, the controller let go (START and STOP down, MSL clear,
  2 ms on) and the next tenure `i2c_ok`, the target never late, at all
  three cores; and every count acknowledged whole, byte-exact. The alternative, a
  one-store withdrawal at the NACK, runs clean at 180 MHz and at 48 MHz and
  100 kHz, then at 48 MHz and 400 kHz through the pump hangs the program - the
  event vector re-entering without end, SR1 SB, SR2 MSL and BUSY, CR1 PE alone,
  CR2 the event and error enables, the host in its address phase of the next
  tenure - twice in two runs. The core
  switches are `commit()`'s switch - the two hosts are the DynamicClock's
  users - so these tenures at 48 and 16 MHz run on the timing it
  re-derives; how fast is the next finding.
- **`commit()` derives the APB1 rate** from
  the new SYSCLK (`apb_hz_at`, [clock.md](clock.md)), never read back
  from the RCC: a divider read back while the RCC still held the rate
  being left measured wrong. With the divider read back, a switch from 180 to 48 MHz solves FREQ, CCR
  and TRISE for 12 MHz where 24 runs, and the partner's tenures go at
  **1935 thousandths** of 100 kHz (and 1839 at 16 MHz) - byte-exact, which
  a loop of bytes cannot see. Derived, **989, 982 and 958
  thousandths** at 180, 48 and 16 MHz, in every run. FREQ and
  CCR read back state each rung's APB1, and the write is judged never faster than the rate they
  make (1000 thousandths at all three: a period counts 2 x CCR periods of PCLK1 at least,
  24.3.3) nor below a quarter under the rate asked (the framework's window for an I2C
  clock, [overview.md](../design/overview.md)); how much slower inside it - the
  request's own cost and the partner's polled target - is printed.
- **Clock stretching is flow control, against the partner**: its target holding SCL 2 ms before each byte stretches an
  8-byte write to **16 ms** (eight holds inside the controller's window;
  0 ms on the tick unstretched), and the tenure completes `i2c_ok` - the
  host simply waits.
- **`unstick()` with SysTick stopped** (`test_stm32f4_wait` letter c on the STM32F411CE,
  I2C2 and I2C1, twenty runs, no failure): `i2c_unstick_untimed`, both pads still the
  peripheral's; with SysTick running, 0 on the healthy wire.
- **`unstick()` against a client that really holds SDA**: the partner
  holding SDA from its own GPIO until four SCL falling edges (latched by
  its EXTI) is freed at the **fourth pulse**, and `unstick()` answers 4;
  held to its deadline, nine pulses and a STOP leave it low and
  `unstick()` answers **0xFF**, and on the freed wire 0.
- **The arbiter's per-bus timeout over this host**: a tenure the
  partner stretches 40 ms at its address is answered `i2c_timeout` by
  `I2cBus` at its 20 ms limit (20 ms on the tick), and the
  same host carries the command channel again after `recover()`.
- **The STOP behind a completion, counted by the partner**
  ([../stm32g0/i2c.md](../stm32g0/i2c.md), "The peer bus"). This board's I2C1
  as the controller, in a program that initializes the same instance as a
  target once a tenure completes, writes six bytes at 100 kHz to the
  STM32G0B1RE's I2C2, which logs each STOP event with the matches and the bytes
  taken when it came. With the host's `release()` between the completion and
  the target's `init()`: exactly one STOP event behind the bytes and none
  before the match or among them in 230 rounds of 230, and in the 115 of them
  where it was counted, BUSY down at both of the partner's instances 2 ms later
  every time. With the target's `init()` straight after the completion: no STOP
  event in 25 rounds of 25, the bytes whole and the tenure `i2c_ok` at this
  end; BUSY stood at the partner's I2C2 in all 25 and at its I2C1 in 17. The
  two instances watch the same wire through different filters and kernel
  clocks; why I2C1's BUSY fell in the other 8 was not established - the lines
  were not sampled.

- **`start()`'s two bounds are what they say** (ten stages a case, fifteen
  runs, of the family's own host, which read them off the DWT's counter). The far pads of the self-link, driven low from here, hold a STOP standing and
  hold BUSY up, and the wall of `start()` is read on the counter the case leaves running:

  | case | the 5000 us drain | the 100 us bus wait |
  |---|---|---|
  | the ticker running | 5001 us | 101 us |
  | SysTick stopped | 5001 us | 101 us |
  | the DWT's counter stopped, by a probe or a program | 12504 us | 251 to 252 us |

  With the counter stopped what is left is a count of polls, the time asked at 8 cycles a
  poll, each poll taking some 20 here, so the wait ends about two and a half times late, and
  it always ends. The shared driver reads no counter and has that count alone: its bounds
  are "at least", and the last row is what to expect of them.

- **A client that holds SCL past the drain, a request behind it** (ten passes
  a row, fifteen runs, on an arbiter with a 20 ms timeout and on one with none alike). The
  far SCL pad, pulled low from the completion's entry, stands for a client that stretches
  after a written byte's acknowledge, as this block's own client does (24.3.2):

  | SCL held from the first tenure's completion | the requests behind it |
  |---|---|
  | 8 ms, one behind | `i2c_timeout` 5006 us behind that completion, nothing of it on the wire |
  | 30 ms, three behind | `i2c_timeout` each, in order, 15011 us for all three in one dispatch |
  | 2 ms, let go inside the bound | `i2c_ok` 3007 us behind that completion, its byte in the register |

  Judged: each answer no earlier than the time asked (`start()` serves it at least); what it takes past that is code with no written bound, printed. In every row the
  first tenure is `i2c_ok` 285 to 287 us from the post, and with no
  `init()` and no `recover()` a read finds the register as the answered requests left it
  and a write and its read-back are exact. FMPI2C1 as the client does not reach this path:
  its hold at its address, 8 ms, delays the first tenure's own completion to 8007 us, no
  STOP stands, and the request behind it is `i2c_ok`. Judged: the completion no earlier than
  the 8000 us the hold lasts (ADDR holds SCL until its vector clears it, 23.4.8); the 7 us
  past it, two vectors and the acknowledge's clock, is printed.

### The streams under load

**A read under `dma` ends on its stream** (on the self-link, ten and fifteen runs, 180 MHz with 45 MHz on APB1). In that phase the event vector
is down, and `dma_isr()` ends the tenure when the receive stream's count reaches zero;
a run of three or more has its STOP requested there (27.3.8), a run of one at ADDR's clear. A
read of two has no stream and ends on the event vector's BTF.
Three other things can answer while the phase stands, and none says `i2c_ok`: a transfer error
(`i2c_dma_fault`), lost arbitration (`i2c_arb_lost`) and the arbiter's timeout (`i2c_timeout`).
A NACK cannot, this end sending the acknowledges. So the question the
[FMPI2C](fmpi2c.md) settles at its STOPF entry does not arise here: a transfer is the load,
the store and the count, in that order (RM0390 9.3.3), and the flag rises at the count's
zero (9.3.14), so a reply never stands ahead of its last byte. What a late stream changes is
the time of the answer.

The load is [fmpi2c.md](fmpi2c.md)'s, "A load makes a stream late by itself", on the streams
of DMA1 this host does not hold (1, 2, 3, 4, 5 and 7). Reads of one, two and eight, 1500 each
at 400 kHz and 500 each at 100 kHz, a row stopped after three reads with no answer in a run:

| load | beats in 100 us | wire over ahead of a read of one's completion, 400 kHz, 100 kHz | past the run's first bound, reads of all lengths | no answer in fifty times that |
|---|---|---|---|---|
| nothing else | 0 | 0, 0 | 0 | 0 |
| six streams every 32 | 1690, 1691 | 0, 0 | 0 | 0 |
| four every 17 | 2029 to 2118 | 0, 0 | 0 | 0 |
| three every 13 | 2070 to 2073 | 0, 0 | 0 | 0 |
| four copies | 0 | 0, 0 | 0 | 0 |
| two every 16, and the copies | 1126 | 0, 0 | 0 | 0 |
| six every 48, and the copies | 1126, 1127 | 0, 0 | 0 | 0 |
| two every 8, and the copies | 1500 | 0, 0 | 0 | 0 |
| three every 16, and the copies | 1689 to 1701 | 1499 of 1500, 491 of 500 | 796 of 6000 | 0 in ten runs of one image; 1 to 4 in eleven runs of twelve of another |

Every read answered was exact and `i2c_ok`, with the stream still once the reply stood. The last
row is AT THE EDGE: beside the copies, three streams every 16 leave the receive stream unserved
past the wait's last bound in some images and not in others (a row stops at its third
unanswered read). A stream late on a run of three or more stretches SCL until it takes the byte ("stretching
SCL low", 27.3.3); on a read of one the wire ends by itself and the answer follows when the
stream is served, the "wire over" column. The first bound is twice the wire and three ticks and
the last fifty times that; past it the run ends the read as an arbiter's timeout would, with
`recover()`, and the next read is whole. The event vector took two entries a read on a stream, SB
and ADDR, at every load, and three a read of two, BTF the third.

**A load past what the bus takes is the case that decides** (fifteen runs). Three streams every 5, asking 5400 beats in 100 us against the bus's 2250: the
stream is not served at all while the load stands. A read of one's wire ended with the byte in DR, 1500 of 1500. Nothing answered ahead of the
stream, 0 of 1500, and when the load came off the read and the read of eight behind it were exact,
1500 of 1500 each. Three every 12 and the copies, 2243 to 2247 beats: 2998 of the 3000 reads of one had the
wire over first, 3410 of 9000 reads of all lengths ran past the first bound, all answered and all exact;
on a later image, in five runs of ten, two or three reads went unanswered past the wait's last bound
(the row stops at its third), each recovered with the next read whole, every answered read exact. What
such a load can do to the core is in [dma.md](dma.md)'s "Not covered yet".

Runs of two and eight on the same three streams every 5, starved from their start or from
the third byte, 50 rows each a run: on a stream SCL is held, BTF standing but for a write starved from its
start, whose first byte never reaches the shifter; the thread runs on, the event vector
takes SB's and ADDR's entries alone, nothing answers while the load stands, and when it comes
off every byte is there, read and written. A read of two is not on a stream: it ends with the load
up, exact, the target's pointer at three, as with no load. A read of eight moves it nine, as
with no load, starved from its start or its third byte. **A read of eight starved across its last two
bytes clocks one more:** the load up from the seventh, 50 of 50, the eighth is acknowledged, since LAST
acts when the stream takes the seventh, the wire waits on BTF, and that take lets a ninth out, NACKed. The
pointer moves ten; the reply is exact and `i2c_ok`, and a client whose read has a side effect has
lost that byte. It takes a stream held off for a byte on the wire at that one place, and every read
of three or more has that place.

**Why the event vector stays down in these phases.** With it up, BTF standing under a stream the
load held re-entered the handler for as long as the load stood: a read under three streams every 8,
the rate that load took depending on the image (2027, 2108 and 2248 beats in 100 us, and at the
last of them every run), counted 1.07 billion entries when a probe looked, the thread that could lift the
load never running, the arbiter's timeout with it. And a write of eight, the load up from its third byte, took that BTF for its end:
`i2c_ok` with four bytes at the target, 50 of 50.

**A stream's store takes BTF down on this block** ("cleared by software by either a read or write in
the DR register", 24.6.6), so BTF at the end of a phase on the stream is the last byte's. Staged, the
eighth byte of a write held behind the stream by that load, BTF standing 50 of 50 rows with SCL held
until the load comes off, and the store goes in over it: with the target refusing that byte,
`i2c_nack_data` 50 of 50, a read of two behind it or none, and from the third byte, from the start and
with no load the same, over fifteen runs.

**A completion held off clocks no further byte.** The chapter asks for the STOP "in the DMA
Transfer Complete interrupt routine" and does not say what the wire does until it comes. With
the stream's vector line off, a poll dating the count's zero, then a hold of up to forty bit
periods counting SCL's rising edges, the line back on, and the wire followed for forty bits at
100 kHz: reads of three and eight at both speeds, 3600 over fifteen runs. At most one rising edge
behind the last byte, the STOP's own; RxNE down at the end; each read and the read of eight behind
it exact. So a handler that runs long, or a mask, holds the bus with no byte clocked past the
NACK: the wire is stretched for that long, and the target sees nothing but the stretch.

**The stray beat ([dma.md](dma.md)) has no path on this host.** No path reads DR with DMAEN
up over a stopped stream: the pump's reads run with DMAEN down, raised only for a phase on the
streams (`begin_receive()`), and `engines_back()` takes DMAEN down before it stops a stream. Staged by hand on this block all the same, a read of one with DMAEN let
up and EN's clear in the next store: the byte left in DR 1500 of 1500, and with DR then read
with DMAEN up the next block's count moved 0 of 1500. The FMPI2C's request does remember it, 1500 of
1500: the two blocks differ here, and the manuals say nothing of either.

### The cost

**The host above the wire on the Nucleo-F446RE: `bench_stm32f4`'s letter
`i`** on the same self-link ([benchmark.md](../design/benchmark.md)'s grammar; the letter's header
says how the wire is counted: the SCL period measured on PB8 - 1800 core
cycles at 100 kHz and 456 at 400 for I2C1, the stated rates - a START and
an Sr a period, nine a byte, the STOP left to the next tenure's line).
Each peripheral is the host in turn and the other the target at 0x3A, served
from its own vectors on the same core: its entries are counted apart, and
its stretch of SCL while its vector runs is inside the host's fixed cost,
`fixed` being the wall less that wire. `irq` and `isr` are the host's I2C
vectors alone, between the meter's stamps. At 400 kHz, I2C1 the host, on
the pump:

| tenure | brio on the Nucleo-F446RE: irq, isr, fixed | ST's HAL on the STM32F429I-DISC1: irq, isr, fixed |
|---|---|---|
| write of 1 | 3, 409, 183 | 5, 758, 387 |
| write of 2 | 3, 448, 183 | 6, 955, 426 |
| write of 3 | 4, 602, 171 | - |
| register read 1+1 | 5, 714, 568 | 9, 1996, 1171 |
| register read 1+2 | 5, 756, 597 | 10, 1837, 816 |
| register read 1+16 | 19, 2517, 645 | 23, 3843, 792 |
| probe (ACK / NACK) | 2, 241 / 242 | polled, fixed 578 |
| write of 255 on the engines | 4, 559, x 1.00 | 4, 807, x 1.00 |

The HAL's column is ST's v1.8.5 (`HAL_I2C_Master_Transmit_IT`/`_DMA`,
`HAL_I2C_Mem_Read_IT`/`_DMA`) in a scratch program with brio's crt, clock
and ruler, on the STM32F429I-DISC1's I2C3 at the same 180 MHz core and
45 MHz APB1, against the board's STMPE811, which NACKs a read no write opened, so the HAL's
plain reads are not in it. Its register read of 255 on the DMA, one transfer
behind a polled index, is not a row either (15648 core cycles busy). Its `fixed` is
that device's and is not set against brio's, whose target is served on the
same core; the interrupts and the handler's cycles compare.

- **The pump costs 97 cycles of handler a byte written and 118 a byte
  read** (the slope between the 16- and the 255-byte rows; 101 and 125
  between 2 and 16), against the HAL's 148 and 153. A 255-byte write and
  read are x 1.00 on the pump (256 interrupts) and on the engines (4 and
  3).
- **The STOP's drain is the next tenure's**: `start()` called at a
  completion waits for the STOP to leave the wire, 1848 to 1884 cycles at
  100 kHz and 323 to 376 at 400 (the tenure before a write, a read or a
  register read of two), over the 181 it reads on a quiet bus; the HAL's
  own call waits for BUSY the same way (1728 cycles at 100 kHz).
- **The engines' fixed cost per tenure** is their start inside the
  vector - the transmit stream's in the ADDR entry, the receive stream's
  at the read's SB - and their completion entries: a write of 255 is 4
  interrupts and 559 cycles of handler, a read of 255 is 3 and 477, and
  a register read under `dma`, its index on the transmit stream too, 7
  and 991 at 1+16 (the "Which engine" table below).
- **The longest single entry** of each vector over the letter: events 221
  cycles, errors 197, the streams 120.
- **The same code placed elsewhere costs differently**: the FMPI2C1
  host's rows, whose code was the same in two builds of this letter,
  moved by eight to ten cycles a byte between them - the image's layout
  under the flash accelerator. Rows are compared within one image.

**Which engine, by the cycles** (the same letter on the same self-link,
I2C1 the host, every row of one image; `irq` and `isr` the I2C vectors'
and the two streams', between the meter's stamps, the bench's two timer reads
around each entry). The column leaves out `start()`, the streams here being started
in the vectors: 163 to 193 cycles - on the pump the writes and
register reads 166 and the reads 190 to 193, on the engines 163 and 164 and 179
and 180 - so adding it takes 2 to 13 cycles off each difference, and moves no length below.
A read of two under `dma` runs the pump's own procedure, no stream in it, so its row is the
same code in another place, its -8 the image's layout.
At 400 kHz, the 100 kHz rows within a few cycles of these:

| phase | `interrupt`: irq, isr | `dma`: irq, isr | `dma` - `interrupt` |
|---|---|---|---|
| write 1 | 3, 409 | 4, 552 | +143 |
| write 2 | 3, 448 | 4, 559 | +111 |
| write 3 | 4, 602 | 4, 559 | -43 |
| write 16 | 17, 1864 | 4, 559 | -1305 |
| read 1 | 3, 420 | 3, 480 | +60 |
| read 2 | 3, 477 | 3, 469 | -8 |
| read 16 | 17, 2231 | 3, 477 | -1754 |
| register read 1+1 | 5, 714 | 7, 992 | +278 |
| register read 1+2 | 5, 756 | 7, 987 | +231 |
| register read 1+16 | 19, 2517 | 7, 991 | -1526 |

The pump's figure a byte past the second is the slope of the table's
rows from 2 to 16 bytes, 101 cycles written and 125 read, one entry each
(97 and 118 between 16 and 255 bytes, the letter's own per-byte line),
and an entry's own exception entry and
return - about 24 cycles on the Cortex-M4 (ARM DDI 0439B 3.9.1, twelve
each way at zero wait states), which no stamp sees - comes on top for
every interrupt counted. So, in core cycles:
- **a write costs the core fewer cycles on the engines from three
  bytes**: EV8_1 loads the first two in the entry that clears ADDR, so the
  pump takes no interrupt for a write of one or two and the engines add
  their stream's start and its completion entry (+143 and +111, one
  interrupt more);
- **a read from three bytes, a read of two being the same procedure either way**: the engines'
  receive run under LAST ends in one completion entry, at about the
  cost of the pump's two-byte procedure, the same three interrupts. The pump's third byte
  costs it 125 cycles and an entry;
- **a register read with a one-byte index from four read bytes**. A Request has
  one mechanism for both halves, so a short register read is cheaper on the pump:
  under `dma` the index rides the transmit stream too - its completion and the
  TxE behind it, where the repeated START is requested, are two
  interrupts the pump's ADDR entry does without - so the engines' register
  read stays at about 990 cycles and 7 interrupts whatever its length.
  The pump's grows 42 cycles and no interrupt from 1+1 to 1+2 (714 to 756,
  the two-byte procedure), then 125 cycles and one interrupt a byte: at
  1+4 the engines lead by some fifteen cycles, by the slopes (756 + 2 x 125 = 1006 against about 990, 7
  interrupts each), and from 1+5 by about 125 cycles and an entry more with every byte.
The speed moves none of these lengths: the streams and the vectors
cost within a few cycles of the same at both rows, and the wire's time between them is
the core's to spend elsewhere. The core sleeps while a stream works: the
platform's idle is a WFI that asks no stream anything, and Sleep keeps
the DMA clocked (RM0390 6.3.15: DMA1LPEN is set at reset and written by
no verb here) - so on this family `dma` costs no sleep, only its fixed
cycles.

**The target follows a clock round, never brought up again** (on the self-link,
FMPI2C1 the controller, ten runs). Brought up once under the `DynamicClock`
(OAR1 0x4074, FREQ 45, CCR 225, TRISE 46), the target told not to acknowledge
was still silent after a round to 48 MHz (`i2c_nack_addr` before and after) and
answered once told to. At 48 MHz and at 16 MHz, never brought up again, it read
FREQ back as the rung's APB1 (24, 16) with `init()`'s CCR and TRISE, and the
nine shapes of the refusal above were exact at 100 and 400 kHz. With its
error interrupt off and a read's closing NACK (AF) unread, its `prepare()` was
ready, the round back to the boot rate was done and AF still stood after it,
FREQ 45; read, the nine shapes were exact again. With both roles of this I2C1 and of FMPI2C1 in one clock, the targets up and
the hosts not, I2C1 kept acknowledging with OAR1, `init()`'s CCR and TRISE and
FREQ the rung's across a round to 16 MHz and back.

**This controller's tenure ends with its STOP requested, not sent.** A write's
completion comes at the last byte's BTF with CR1.STOP set (27.6.1), the STOP still to
go out on the wire, which is why `prepare()` answers busy while STOP stands. A target
on the same wire sees its STOP within an SCL period after that: the
FMPI2C1 target's STOPF was found not yet up right after the tenure's answer.

### Under the preemptive kernel

**Under the preemptive kernel: `test_stm32f4_rubato_i2c`** on the
Nucleo-F446RE, against the same partner's `twi_peer` on the same node:
`util/i2c_bus.hpp`'s arbiter (pending depth 4, the per-bus timeout at 20
ms) over the engined `I2cHost<1>` on PB8/PB9 (DMA1 streams 6 and 0 on
channel 1) inside Rubato, the preemptive kernel type, while TIM2 posts to the
highest of the suite's active objects (together, the pack) every 97, 193 or 389
us, and that object's dispatch spins 300 or 3000 cycles - at 97
us x 3000, 17 % of the core. Every letter runs once with TIM2 silent and
six times under it; **202 verdicts, green in three runs of `y`, and letter `x` in
three runs of its own**. The figures below are from those runs: three runs of
`y` are 21 passes of a letter, 18 of them under pressure.
The pack, the command channel through the arbiter and the letters are
the I2C suites' shared body (`avrxt/src/apps/rubato_i2c.hpp`, whose
header describes them), and [platform.md](platform.md) places the suite
among the preemptive kernel's; its twin over the FMPI2C1 is
[fmpi2c.md](fmpi2c.md)'s.

- **Where a preemption reaches this host: `start()`'s two waits and its
  register writes, all before the START.** `start()` waits for the last
  tenure's STOP to leave the wire and for BUSY, then raises the event
  vector and sets START last, so a dispatch above the arbiter landing in
  it lengthens the gap between tenures and moves nothing on the wire.
  Letter `x`, 400 writes of 16 bytes on the transmit engine: `start()`
  takes 214 cycles with TIM2 silent (at most 330), the suite's naming
  of the mechanism (below) included, in this image, in a loop of 400 (`bench`'s 161
  to 190 are another image, and placement and the flash accelerator move this
  figure, so the two are not compared). Under 97 us x 3000 the interrupt landed
  inside it 3, 2 and 4 times in three runs, and never with MSL set, against the
  4 independent ticks would give (400 x 214 / 17460, the suite's own line). The letter times no phase,
  so this says only that the landings do not sit near zero as on the STM32G0's
  host ([../stm32g0/i2c.md](../stm32g0/i2c.md)); whether this tenure cycle locks
  to the tick is not established. In letter `h`, where the preempting object's
  probes follow one another back to back, the interrupt found MSL set
  inside `start()` 11 times in 18 pressure passes (4, 4 and 3 a run): `start()`
  entered while the last probe's STOP was still on its way out, MSL standing
  until it is - the drain this peripheral cannot queue a START behind.
- **Every shape on every path, under every pressure as in the control**
  (letter `o`, at 400 kHz against one serve, the partner's commanded turn as a
  target, counted to its last byte).
  The shared body's Requests name no mechanism, so the suite names it in a
  wrapper around `start()`: `dma` when either half carries two bytes or
  more, `interrupt` otherwise. The probe; reads of 1 (the pump) and of 2,
  3, 8 and 32 (the receive engine under LAST); write-then-reads of 1+1
  (the pump both halves), 1+2 and 2+8 (both halves on the engines, the
  one-byte index too); writes of 1 (EV8_1, no interrupt for the byte) and
  of 2, 3, 8 and 32 (the transmit engine) - every one `i2c_ok`, every read byte-exact, the
  partner's count, sum and address matches exact. A shape's
  post-to-reply under pressure is the control's plus the dispatches that land
  in it and the kernel's path around each, each dispatch 16.7 us at 97 us x 3000:
  the 32-byte write 761 or 762 us silent and at most 800 under pressure, the probe
  35 and at most 40.
- **The speeds and the commanded stretch** (letter `p`): a read of 16, a
  1+4 and a write of 16 byte-exact at 100 and 400 kHz (the write of 16 in
  1543 to 1548 us and 396 to 402 against the wire's 1530 and 382). The
  partner's stretch of 1000 us a byte at 100 kHz, priced from below: a
  read of 8 in 9195 to 9212 us against its nine holds (the address's and
  one before each byte it gives); a write of 8 in 8992 to 9012 us against
  its eight (the address's and seven: the eighth falls after the
  tenure), the write following the read at once and meeting most of one
  hold more - the one the partner spends, as the read's last byte goes
  out, before the byte it is asked for beyond it (a write of 8 alone took
  8195 us in a run of its own, on a scratch build); under the 20 ms timeout.
- **The vocabulary** (letter `q`): a deaf client - the partner's client
  parked at 0x5D, the letter's own address (the reserved one below) -
  answers the probe and a four-byte write `i2c_nack_addr`, and the probe
  of 0x5D `i2c_ok`; the third byte of six refused answers
  `i2c_nack_data`, the write on the transmit engine, its untransmitted
  tail abandoned and counted (one a pass), the partner reporting the
  refusal and two address matches; the last written byte of a 2+4
  refused answers `i2c_nack_data` and no read half follows, the
  controller closing the tenure with the void write from the repeated
  START it had requested - so the partner counts three address matches
  where a host that lets go with a STOP makes two. The next tenure is
  `i2c_ok` after each.
- **The arbiter with three requesters of three priorities** (letter
  `w`): the suite's requester above the arbiter (20 write-then-reads of 1+6, both
  halves on the engines, two outstanding), a requester below it (10
  writes of two bytes, on the transmit engine), and in a pressure pass the preempting
  object itself (8 probes posted from its tick): every reply `i2c_ok`, to
  its requester, in its order - the upper requester's slot k complete and slot k+1
  untouched at reply k - nothing rejected, no timeout, the partner's
  tallies exact, in 5.3 to 5.9 ms a pass.
- **The held wire parks, and a PE cycle does not change that** (letter
  `h`, the partner holding SDA low from its GPIO for 60 ms): the tenure
  posted into it parks behind BUSY (27.3.3's START waits for BUSY to
  fall) and is answered `i2c_timeout` by the arbiter in 19994 to 20010
  us from its `start()`, 21 passes of 21; the same tenure at 400 kHz after commands
  at 100 kHz, a PE cycle before its START (the three timing registers are
  PE-gated), parks the same way, every run - where the FMPI2C beside it and
  the STM32G0's host forget the held line at a PE cycle and lose
  arbitration at once ([fmpi2c.md](fmpi2c.md)). `recover()`'s SWRST leaves
  the next START parking too while the line is held. Under the flood - a
  probe at a tick whenever the suite's console object has turned since the last, which
  on this core is most ticks: 180 to 720 a pass, 717 to 719 of the 920
  to 932 ticks at 97 us x 3000 - every request was answered exactly once: while
  held `i2c_rejected` (the four-deep queue full) or `i2c_timeout` (one a
  pass: the probe started after the held tenure's timeout, parked in its
  turn), after the release `i2c_ok`, or `i2c_nack_addr` in the moment the
  partner's client was not yet back (in every pressure pass); a request
  arrived in the arbiter's draining window - between a timeout's
  `recover()` and the marker after it, which only a requester above the
  arbiter can reach - in 5 of the 18 pressure passes.
  After the release the next tenure was `i2c_ok` and the arbiter voted
  idle with nothing waiting, every pass. That is a START written into the
  held wire; `start()` writes none: it reads the wire first and answers
  `i2c_bus_busy` or `i2c_line_held` ([../st/i2c_v1.md](../st/i2c_v1.md), "A
  wire that is not free"), which the suite accepts beside the codes above.
- **An address of 0x78 to 0x7B is a 10-bit header here, and the host
  ends it.** Measured on I2C1 with `start()`'s refusal compiled out of a
  scratch image, the STM32G0B1RE's client acknowledging 0x7A, a probe, a
  write of 4 and a 1+2 at both speeds. Without the address phase's stray
  branch (the control) each tenure stopped in the event vector - SR1
  ADD10, SR2 MSL and BUSY, the vector re-entered 200 000 times before
  the image's guard cut its line, SCL held low until the per-bus
  timeout's `recover()`. 0xF4 is 0x7A shifted, 1111 0100: this peripheral in
  controller mode sends it as a 10-bit header and sets ADD10 where a
  7-bit address sets ADDR (27.3.3, 27.6.6). With the branch, each tenure
  ended `i2c_bus_error` in two entries of the vector (SB, then ADD10),
  both lines high after, the peer counting one address match, no byte
  and one STOP, and the next tenures sound (a probe of nobody
  `i2c_nack_addr`, then the command address `i2c_ok`). The STOP alone
  does not clear ADD10: in a variant without the DR store after it the
  flag stood on, and the next tenure's START never came out (SR2 0)
  while its vector re-entered on ADD10 until the timeout; with the
  store, SR1 read 0 after every one. A READ of 0x7A is not a header:
  0xF5 went out as a plain 7-bit read and the peer served its two bytes,
  `i2c_ok` - only the write form 1111 0xx0 is one.
- **The refusal, judged.** 0x00, 0x07, 0x78, 0x7A, 0x7B,
  0x7C and 0x7F each answered true and `i2c_rejected` by `start()`, CR1
  and CR2 as they were and MSL never set. The shared letter `q` of the preemptive
  kernel's suite judges it through the arbiter with the partner
  answering the general call: `i2c_rejected` for 0x7A and 0x00 and one
  address match on the partner's count, the probe that follows.
- **The cost of the two.** The refusal is three instructions in
  `start()` (a subtraction, a compare and a branch, the address already
  loaded for the tenure). The stray branch adds nothing to a tenure's
  path in the release listing of `test_stm32f4_rubato_i2c`: every
  address phase's test of ADDR is the same two instructions (`lsls`,
  `bpl` not taken), the switch's jump table one entry longer, and the
  stray test, the STOP, the DR store and `finish()` an 18-instruction
  cold function called only from an address-phase entry that found no
  ADDR.
- **A bus error counted, and a real one.** `spurious_bus_errors()` rose by
  one in each pass of letter `p` and nowhere else, seven a run; every one was placed at the 100 kHz
  write of 16 that ends the partner's counted serve, never at the same
  write at 400 kHz nor at the stretched one. That write's last byte is
  where the partner ends its serve and re-inits its I2C, inside the
  byte's acknowledge at 100 kHz - a STOP where none belongs, which is what
  BERR flags - attributed, not seen on a scope. The tenure ran on to
  `i2c_ok` with the byte counted at the partner, as 27.3.4 and the
  driver's counting intend.
- **Dark** (letter `i`): every object idle, the arbiter's vote for the
  sleep, no time event armed, TIM2 stopped with its DMA requests off, CR2
  at ITERREN alone, no START or STOP standing, both streams idle, BUSY and
  MSL clear, PB8 and PB9 reading high on their pads.

### On the 32F469IDISCOVERY

I2C1 on PB8/PB9 under the board's 1.5 kOhm pull-ups, against the FocalTech
touch controller of its MB1166 display board, reset through the panel's shared
line PH7. Its register map is FocalTech's "Application Note for FT6x06 CTPM"
(v1.0), its pins and timings the FT6x06 data sheet's (v0.1).

- **The scan finds one address of 112, 0x38**, and the device says
  what it is in its own registers: FOCALTECH_ID (0xA8) reads 0x11 - the
  note's value, the FT6x06 family - FIRMID (0xA6) 0x13, LIB_VER
  0x05 0x01, CIPHER (0xA3) 0x64, RELEASE_CODE_ID (0xAF) 0x01, CTRL 0x01,
  PERIODACTIVE 0x0A; eight identity reads running agree, and a second
  register (TH_GROUP, 0x1C) answers differently.
- **TH_GROUP, the touch threshold, written and read back** three
  times, put back to its boot value, and read at its reset value again
  after the shared reset line's pulse - 300 ms before the device's
  first report, as both datasheets say.
- **A finger on the glass** (the letter by name): in interrupt trigger
  mode (G_MODE 0x01, read back) the touch data block polled every 10 ms
  while a human touched the panel - 771 of 1418 samples with one point,
  the coordinates x 41..474 and y 123..697 in the controller's own
  frame, which is the module's PORTRAIT one (x across the 480, y along
  the 800), the press and contact event flags seen, touch id 0; INT
  idles high with no finger and gave 805 falling edges over the reports,
  a pulse per report as the note's 1.2 draws it; G_MODE put back.

## Not covered yet

The driver's own gaps are on the version's page
([../st/i2c_v1.md](../st/i2c_v1.md), "Not covered yet"). This family's:

**Driver gaps:**

- **No check that a pad carries the I2C.** The alternate functions are the data
  sheet's tables, and no device header holds them.
- **The DMA cells of the F401, F410, F412 and F413**: their manuals have not
  been read, and an engine there does not compile.

**Implemented but not bench-verified:**

- **The version's suite, on any STM32F4.** It has run on the block's model
  alone. Two jumpers on the pads of the table above would run it on each board,
  a third for the alert on two of them.
- **I2C2**, compiled everywhere and never driven on a wire.
- **The client's second address, its 10-bit address and the general call, and
  arbitration lost**: judged on the model alone. The version's suite is the
  first that stages them on a chip.
- **A real clock change under this driver**, host or client: the version's
  suite calls the verbs with the clock standing still, and the round measured
  above was made under the family's own driver.
- **A clock round over a wire in use, both roles of one instance in one
  clock**: the target's round above is one of the two roles, on one board.
- **A byte moved in a switch's window**, with FREQ stating the old rate, and
  the set-up and hold times after a FREQ written with PE set: a capture of SDA
  against SCL would measure both.
- **`release()` under a client that holds SCL past its bound**, and behind a
  read, a refusal or a tenure on the streams: measured behind a write alone.
- **The cost of the shared driver.** The tables above are the family's own
  host's. The same letter of `bench_stm32f4` would measure it.
- **The HAL and brio on one board**: the HAL's column is the
  STM32F429I-DISC1's, brio's the Nucleo-F446RE's, so the interrupts and the
  handler's cycles compare and the fixed costs do not.
- **EV8_1's fallback**, TXE not seen within ten SR1 reads of ADDR's clear: it
  rose within twenty cycles in every tenure measured. A slower APB1 under a
  faster core would make the branch run.
- **ES0298 2.11.1's spurious BERR told apart from a real one**: the count above
  is explained by a misplaced STOP. A scope on the two lines would say.
- **The analog filter against a glitch, and the set-up time of a repeated START**
  (ES0206 2.10.4): every repeated START at 100 kHz succeeded, which proves that
  the device tolerates it and not that the time is met.
