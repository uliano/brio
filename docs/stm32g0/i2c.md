# I2C (STM32G0)

The STM32G0's I2C is version 2 of ST's block, and its driver and its document
are the version's: **read [../st/i2c_v2.md](../st/i2c_v2.md) first**, for what
the silicon does, the types and verbs, the examples and every rule of calling.
This page holds what the STM32G0 decides around the block - which instances a
part has and what each lacks, the kernel clocks, the interrupt lines, the DMA
requests, the pads and the 20 mA drive - and what was measured on this chip.

A program includes `stm32g0/i2c.hpp` and writes `I2c<n>`,
`I2cHost<n, pins, ...>`, `I2cClient<n, pins>` and `I2cPins`. Two facts of this
page decide whether it works: the pads named with the alternate function
numbers of the part's data sheet, which nothing in the code can check, and, on
an STM32G0B1 or STM32G0C1, I2C2 and I2C3 sharing one interrupt vector.

## Documents of record

- RM0444 Rev 6 chapter 32 (I2C), 5.4.21 for the kernel-clock selectors, 8.1.1
  for the drive bits, table 56 for the DMAMUX requests and table 65 for the
  wake lines.
- DS13560 Rev 5: tables 13 to 16 for the alternate functions, table 11 for the
  pad options (`_f` = Fm+ capable, `_s` = supplied from VDDIO2 only), table 74
  for the minimum kernel clock and table 75 for the analog filter's delay.
- ES0548 Rev 3 items 2.10.1 and 2.10.2, and 2.2.4 from outside the chapter (it
  bites the wake). ES0418 Rev 5 item 2.11.6, on the STM32G071's sheet and not on
  the G0B1's or the G031's. The driver's answers are on the version's page.

Code: `stm32g0/i2c.hpp`, the family's table of facts and the names, over
`stm32g0/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32g0/i2c.cpp` and the units that must
not compile, under `brio check stm32g0`. Test suite: the version's,
`test_st_i2c_v2`, which no STM32G0 has run; under the preemptive kernel and
against a second board, `test_stm32_rubato_i2c`.

## The instances

| | I2C1 | I2C2 | I2C3 |
|---|---|---|---|
| on which parts | all | all | STM32G0B1, STM32G0C1 |
| kernel clock of its own, SMBus half, wake from Stop | yes | STM32G0B1, STM32G0C1 only | no |
| clock gate and reset (APBENR1, APBRSTR1) | bit 21 | bit 22 | bit 23 |
| interrupt | line 23 | line 24 | line 24 |
| DMAMUX requests, receive and transmit | 10, 11 | 12, 13 | 62, 63 |
| EXTI line of the wake | 23 | 22 | - |

**The three rows of table 165 are one fact.** The device header cannot be asked
for them - all twelve headers declare the same `I2C_*` macros - but
`RCC_CCIPR_I2C2SEL_Pos` exists on exactly the parts whose I2C2 has the
independent clock, and `stm32g0/device_tables.hpp` derives all three from it.
On an instance without them `kernel_clock()` takes the PCLK alone, and
`timeouts()`, `pec_byte()` and `wake_from_stop()` answer false.

**The kernel clock** (RCC_CCIPR, 5.4.21) is `I2cClock::pclk`, the default,
`sysclk` or `hsi16`. The clock tasks hold every prescaler at 1, so the first two
run at the core's rate and move with it. The HSI16 stands still; `init()`
refuses it while the oscillator is not ready. At 16 MHz it makes 100 and
400 kHz and refuses 1 MHz (ES0548 2.10.1 asks 20 MHz), and it is the only one a
wake from Stop accepts (32.4.16), so on this family a bus that wakes the chip
is not a Fast-mode Plus bus.

**One line an instance**, events and errors together, so a host's `isr()` is its
one body. Line 24 is `I2C2_3_IRQn` where I2C3 exists: a program binds
`BRIO_STM32G0_I2C2_HANDLER` (`stm32g0/device_tables.hpp`), which is whichever
vector the part has, and where it uses both instances calls both bodies there.
Line 23 is also the EXTI's wake line of I2C1.

**The DMA vectors.** DMA1's channel 1 has a vector of its own on every part and
channel 2 shares one with channel 3 (RM0444 table 61), so a program that gives
channel 3 to another driver calls that driver's body there too.

## The pads

The alternate function numbers are the data sheet's, by package. These are the
pads the bench uses, a working set to start from:

| Instance | SCL | SDA | Where |
|---|---|---|---|
| I2C1 | PB8 AF6 | PB9 AF6 | the measurements below, on every board, and the version's suite |
| I2C2 | PA11 AF6 | PA12 AF6 | the self-link below |
| I2C2 | PA9 AF8 | PA10 AF8 | the version's suite on the STM32G0B1 |
| I2C2 | PB10 AF6 | PB11 AF6 | the version's suite on the STM32G071 |

The suite's are the nets `scl` and `sda` of the board's table
(`test/st/nets_stm32g0.hpp`).

The analog filter's delay is 50 to 260 ns (DS13560 table 75). The **20 mA
drive** is SYSCFG_CFGR1's (8.1.1): one bit for an instance's pads, whichever
they are, which `fast_plus_drive()` writes with the pads' own, and one for each
of PB6, PB7, PB8, PB9, PA9 and PA10. `i2c_instance_fast_plus()` and
`i2c_pad_fast_plus()` write one alone. The PB9 bit is also the infrared
output's high sink ([irtim.md](irtim.md)): one bit, two uses.

## Bench findings

Measured on the Nucleo-G0B1RE with this family's own host over the same
registers and the same interrupts, not with the shared driver, which no board
has run ([../st/i2c_v2.md](../st/i2c_v2.md), "The suite"). Two wirings: the
**self-link** (I2C1 the host on PB8/PB9, I2C2 the client on PA11/PA12, all AF6,
2.2 kOhm pull-ups), and, under "The peer bus", a second chip on the same two
nodes, an STM32F446RE running `twi_peer`. The costs are `bench_stm32`'s, on the
self-link.

**The driver refuses the four PE-gated fields with PE set; what the silicon
does with such a write is printed, not judged.** 32.9.1 and 32.9.5 make
TIMINGR, NOSTRETCH, ANFOFF and DNF the programmer's to write with PE clear and
say nothing of a write with PE set. On the bench's STM32G0B1RE a raw write
with PE set lands on none of the four, where that die's SPI was measured
taking every such write of 35.5.7 ([../st/spi_v3.md](../st/spi_v3.md)) - one
die each, recorded as a reading and not a property of the part.

**The silicon names its own column of table 165.** 32.9.6 makes
`I2C_TIMEOUTR` "reserved, and its bits are forced by hardware to 0" on an
instance without SMBus, so a write that reads back is the peripheral
saying which column it is in: I2C1 yes, I2C2 yes, I2C3 **no** - exactly
what the reserve's stated table says, on a question the device header
cannot answer.

**A held SDA is a park and not an error**, the same answer the AVR DA/DB
and the SAM C21 give. A controller whose SDA is held low by
another device raises no ARLO and no BERR: 32.4.9 makes the START wait
for a free bus, a low SDA under a high SCL is a START the monitor has
already seen, so BUSY stands (host ISR `0x8000`, BUSY alone), the
request is parked and there is no completion to report - unless a PE
cycle came first ("The two signatures", below). Which is why
`util/i2c_bus.hpp`'s per-bus timeout is the arbiter's on every target.
`start()` writes no such START: BUSY standing, it answers `i2c_bus_busy`,
and after a PE cycle over the held line `i2c_line_held`.

**ES0548 2.10.1 costs more than the datasheet's floor, and the
independent clock is the cure.** The erratum's 4 / 10 / 20 MHz beats
table 74's 2 / 9 / 18 in every mode. Measured on the ladder: at a 64 MHz
core all three speeds are reachable on PCLK; at 16 MHz Fm+ is refused; at
**2 MHz no speed is legal on PCLK at all** - and the same bus runs
byte-exact at 100 kHz with the instance's kernel moved to HSI16. That is
what the independent clock is for, on the wire.

**And the wake and Fm+ are mutually exclusive**, which no table says: a
target's SDADEL and SCLDEL are solved against the fastest bus it expects,
so a client is subject to the same 20 MHz floor - and HSI16 is 16 MHz,
while the wake from Stop accepts HSI16 and nothing else (32.4.16).

**A requested rate is a ceiling, and the rate of ST's timing utility would not
be.** This wire's own tSYNC, measured as the difference between a tenure's
average period and the register's own tSCLL + tSCLH (a 32-byte tenure, duration
/ (9 x 33), the target in NOSTRETCH so it holds the clock for nothing, at 64 MHz
on PCLK), is **451, 402 and 396 ns** at the three speeds on the bench's wire
(the self-link's two nodes shared with two more boards' taps, 2.2 kOhm pull-ups)
- against the 1000 / 750 / 500 ns the manual's tables charge, so a chooser
solved against those runs this wire fast: 105.1 kHz for 100, 464 kHz for 400,
1.12 MHz for 1 (the register halves of that budget, 9062 / 1750 / 499 ns, plus
the measured delay). The default therefore charges the floor under tSYNC - two
kernel periods, tAF(min) and DNF x tI2CCLK an edge, 10 kernel cycles (156 ns) at
64 MHz with the analog filter on - and the three rungs become 100 / 400 / 1000
kHz at most on any wire; on this one the bench measures 97.1, 364.3 and 807.1
kHz, none above its speed. Stated to `init()`, the measured delay brings the 100
kHz rung to the re-chosen register's own period on this wire - 99.6 kHz, its
halves rounded up into prescaler units - judged to the synchronizer's jitter
(32.4.9's third kernel period on either edge) and the chooser's rounding of the
stated delay, 43 ns at 64 MHz, and never above the rate asked; the arithmetic
gives 400 and 970 kHz for the other two - the last held under the rate by table
171's tLOW, which the chooser keeps with the floor's edge rather than trust a
split of the stated delay between the two edges.

**The rate asked, judged on the wire.** A self-link's target follows the
controller's clock, so it carries every byte whatever TIMINGR made of the rate,
and only the stopwatch can see a wrong one: the bench times a tenure (9 SCL
periods a byte and the address, START, STOP and the request's own cost inside
the reading) against the speed the request named and judges it never above it:
the chooser rounds both halves up and charges the least detection delay any wire
can have, and the stopwatch (SysTick on HCLK) shares the kernel's oscillator, so
what is left is the reading's own truncation - 1001 thousandths at most. How far
below the rate a wire lands is its rise and a stretching target's, which no
document of this board bounds, so the floor is the framework's window for an I2C
clock, a quarter below the rate asked (750 thousandths; docs/design/overview.md,
"A loop proves the bytes, never the rate"), a reading under it a finding to
explain. On the STM32G0B1RE, in thousandths of the rate asked:

| tenure | rate asked | reading |
|---|---|---|
| 32 bytes, the target in NOSTRETCH, 64 MHz core on PCLK | 100 k, 400 k, 1 M | 971, 910, 807 |
| 32 bytes on the 64 MHz and the 16 MHz rung, PCLK | 100 k | 973, 929 |
| 300 bytes through RELOAD | 400 k | 933 |
| 64 bytes on the transmit engine | 400 k | 921, 922 |

Each lands under its speed by this wire's tSYNC, which the default
charges at its floor - the gap a stated `sync_ns` closes (the 100 kHz
rung brought within a per cent, above); the 16 MHz rung's 929 is the
same register shape on a kernel a quarter as fast, its fixed costs a
larger share. At a 2 MHz core the stopwatch cannot time SCL: with the
kernel on HSI16 the tenure's rate reads 0.64 of the 100 kHz asked because the
controller holds SCL low until its TXIS entry refills TXDR and the
target stretches until its own entry reads RXDR (32.4.9, 32.4.17), both
served by the one 2 MHz core - and no pad is spare for SCL's edges. That
rung's rate rests on the register instead: its TIMINGR on HSI16 is
0x1091222B, the very word the 16 MHz rung timed at 929 on a 16 MHz
kernel.

**ST's own arithmetic, the reference for the choice above, errs fast.** The HAL
takes a precomputed TIMINGR; ST computes it in CubeMX and in the timing
utility its STM32Cube examples ship (`I2C_GetTiming()`, the
`i2c_timing_utility.c` of STM32CubeH7's and STM32CubeU5's I2C examples,
and the same function in their boards' BSP bus files). That method
charges each half tAF(min) (50 ns, fixed in the source for every part) +
tDNF + 2 x tI2CCLK, plus a "typical" rise and fall of 640 + 20 ns (Sm),
250 + 100 (Fm) and 60 + 100 (Fm+), and keeps the candidate closest to the
rate asked inside a band of plus or minus 20 per cent - so it lands on
either side of the rate on its own model, and on a wire with faster edges
than it assumes, above it. At 64 MHz it answers 0x60702729, 0x10A11626
and 0x00610E1A: on the fastest wire 109.6 kHz, 477.6 kHz and 1.23 MHz;
on this one (its halves plus the measured 451, 402 and 396 ns) 106.2 kHz,
427.4 kHz and 950 kHz - two rungs of three above the rate asked, the Fm+
one below it because this wire's 396 ns exceed the 322 its typical edges
make. It also answers an Fm+ word at 16 MHz, where ES0548 2.10.1 asks
20. The two methods agree on everything but that charge -
the setup and hold bounds and the 32.4.3 conditions are the same
inequalities - and `i2c_scl_hz()` prices ST's words the same way.

**At 1 MHz this core cannot serve a NOSTRETCH target.** The window is
nine microseconds - the byte before the one being missed - and an
interrupt-driven target does not always make it: 32.4.17's automatic
NACK on an overrun follows, and the controller reads `i2c_nack_data`.
With the target stretching, the same 1 MHz bus is byte-exact.

**Clock stretching is linear and free of the data.** Commanded holds of
20 / 50 / 100 us per event lengthen an 8-byte read by TEN holds a step:
the address event, the eight TXIS that load the bytes, and the TXIS the
eighth byte's handoff to the shifter raises (32.4.8: TXIS whenever TXDR
empties), whose byte is never clocked - the tenure ends at the host's
completion, a vector of the same priority as the client's, which waits
behind that tenth hold. From 20 to 50 us the tenure grew 299 to 301 us
against 300, from 50 to 100 by 498 to 500 against 500, byte-exact
throughout. Only the step from 50 to 100 us says so, where no hold
is shorter than the byte in the shifter and the STOP (25 us at
400 kHz) and so none can hide. At holds of 20, 50 and 100 us a
tenure runs 306 or 307, 606 or 607 and 1105 or 1106 us, short of the
baseline plus ten holds by the client's own turnaround, its ISR's entry
and read, which already stretch SCL in the unstretched baseline and
which the step cancels. With NOSTRETCH set, a
late target raises OVR and **0xFF goes out in the missing byte's place**,
exactly as 32.4.8 says, while the tenure itself completes - an underrun
is not a fault the controller sees.

**Whose hold does each time-out police?** With a control on each side:
the host's own unserved hold trips TIMEOUTA at a 4 ms limit (ISR
`0x1023`), and a **peer's 6 ms hold does not trip it** - nor does
TIMEOUTB, which 32.9.6 makes this controller's own cumulative stretch
(tLOW:MEXT). So at these limits, on this die, 32.4.12's "if SCL is tied low" reads
as this controller's own hold, and **no silicon time-out tripped on a wire a client
wedged**. The SAM C21's differ, a client's stretch of SCL ending there
under its armed time-outs, and neither sees a held SDA
([../design/i2c-bus.md](../design/i2c-bus.md), "The per-bus timeout"). TIDLE = 1 is
accepted and reads back, but bus idle detection did not raise TIMEOUT on
a bus idle for 2 ms against a 50 us limit - recorded, not judged. The
FMPI2C of the STM32F446RE, this register file, reads otherwise on both counts
([../stm32f4/fmpi2c.md](../stm32f4/fmpi2c.md)); what separates them is not
established, and the second list below says what would.

**The PEC is the standard's CRC-8, pinned against a bitwise reference**:
hardware `0x3D` against `0x3D` computed with C(x) = x8 + x2 + x + 1 over
the address byte and the four data bytes, with the checksum travelling as
a fifth byte the target receives.

**RELOAD past 255 works as the chapter describes**: a 300-byte write goes
out in one tenure (one address match) through exactly one TCR reload,
byte-exact. With AUTOEND clear, TC stands with no STOP on the wire and a
software STOP ends it.

**10-bit addressing**: acknowledged and byte-exact, and **ADDCODE is the
header and not the address** - `0x79` for the 10-bit address `0x155`,
which is 11110 plus the address's two MSBs (32.9.7). A client with
several addresses cannot simply compare ADDCODE with its own.

**OA2's mask is a real range**: OA2 = 0x50 with `low_2` answers 0x50,
0x51, 0x52 and 0x53 and stops at 0x54, and ADDCODE names the address
that matched.

**The digital filter is hold delay.** A deeper DNF never asks for more
SDADEL - 32.4.5 subtracts it from the bound - and at 400 kHz on a 64 MHz
kernel SDADEL falls 7, 7, 5, 3 for DNF 0, 1, 4, 8 with the SCL period
unmoved. A filter deep enough to eat the low period is refused by
32.4.3's own condition, not by an arbitrary bound.

**unstick() reads the wire before it clocks it**: 0 on a healthy bus,
`i2c_unstick_short` (0xFF) when nine clocks and a STOP leave SDA still low (a
short, not a client), and 0 again once the pad is given back. Its two other
codes (`util/i2c_bus.hpp`) are `i2c_unstick_clock_held` (0xFE), SCL held low,
and `i2c_unstick_untimed` (0xFD), the half bit not timed and nothing done: the
latter is what SysTick stopped gives, judged on the STM32G0B1CB
(`test_stm32_wait` letter b, twenty runs, no failure: both pads still the
peripheral's, and 0 with SysTick running).

**`util/i2c_bus.hpp` over this host**: four tenures queued through
`I2cBus` come back in order with the NACK delivered in its place as a
reply; what will not fit the queue is rejected on the spot and every
request is still answered exactly once; an idle bus votes for the sleep
and a busy one against it; and a tenure into a wedged wire is answered
**i2c_timeout at 20 ms, the arbiter's own limit, with SDA still low at
the reply** (judged no later than two ticks past the limit: one tick
boundary can fall between the post and the arming, one between the
maturity and the reply) - after which `recover()`'s PE cycle lets the same arbiter
carry the next tenure to `i2c_ok`.

**ES0548 2.10.2 did not fire once.** The spurious master BERR was swept 0 times
across the whole of these measurements. The driver counts it and never reports
it - the erratum's own workaround - so `i2c_bus_error` from the host is
`start()`'s answer below and never a flag this erratum can forge.

**A START still standing is not taken by the ICR on the bench's die.** 32.9.8
says writing ADDRCF "also clears the START bit", and `start()` opens with that
write. With a START parked behind a held SDA by `I2c<n>`'s own verb and ADDR not
set, the START stands through the write, where the same sequence on the
STM32F446RE's FMPI2C takes it at once
([../stm32f4/fmpi2c.md](../stm32f4/fmpi2c.md)). So the CR2 store at the end of
`start()` can refuse (32.9.2 forbids moving CR2 while START stands), and the
host answers `i2c_bus_error` with nothing on the wire and CR2 unmoved; the first
byte stays in TXDR, and under `dma` the channels stay started until `recover()`
stops them. One die of each part, and nothing written says which is right. No
request through the arbiter meets this: a parked tenure is timed out, and
`recover()`'s PE cycle takes the START.

### The host's cost (bench_stm32 letter i)

Letter `i` of `bench_stm32` runs every tenure shape on the self-link
(I2C1 the host on PB8/PB9, I2C2 the client at 0x42 on PA11/PA12 from
its own vector, both kernels on PCLK at 64 MHz, 2.2 kOhm pull-ups):
writes and reads of 1, 2, 16 and 255 bytes, the register read (one
written, a repeated START, 1, 2 and 16 read), the probe answered and
not, a write to the address nobody answers - through the pump and
through the engines (DMA1 channels 2 and 3), at the three speeds, the
data judged after every run. `wire` is the bus's own time at the SCL
period measured as the slope of two engined writes (255 and 16 bytes),
nine periods a byte with the address and one for the START and the
STOP; `the rest` = wall - wire is the fixed cost of a tenure, the
instrument's own share inside it (a stamp pair a handler, an idle turn
or two, the ruler read in the Stopwatch: about 400 cycles, the same in
every column). The vendor's column is ST's HAL v1.4.7 on the same board
and the same client (`HAL_I2C_Master_Transmit_IT`,
`_Receive_IT`, `Mem_Read_IT`, a zero-length transmit as the probe, the
DMA variants), CubeMX's G0 handler shape on the vector. A rung is one of the three
speeds. This table is the 400 kHz rung, 374.4 kHz on the bench's wire under brio's
ceiling default; the HAL's column ran on its TIMINGR words solved against the
manual's budgets:

| tenure | the rest (cycles), interrupts: brio | ST HAL |
|---|---|---|
| write 1 | 1039, 1 | 1362, 1 |
| write 2 | 1044, 2 | 1361, 2 |
| write 16 | 1052, 16 | 1374, 16 |
| read 1 | 1225, 1 | 1545, 2 |
| read 16 | 1239, 16 | 1560, 17 |
| register read 1 + 1 | 1657, 2 | 2289, 4 |
| register read 1 + 16 | 1666, 17 | 2313, 19 |
| probe answered | 1156, 1 | 1393, 1 |
| probe not answered | 832, 1 | - |
| write 255 through the engines: wall over wire, no cycles | x 1.00 | x 1.00 |

- **The interrupts are the silicon's floor.** N for a write or a read of
  N bytes, two for a one-byte register read, one for a probe either
  way: the preload, the last byte at the STOP and the NACK at the STOP
  each took one out, and the engines take every other data byte - an engined
  tenure is one interrupt (two for a register read), the STOPF (and the
  TC).
- **The pump's entry is 123 cycles a written byte and 133 a read one** on
  this engineless host: the slope from the 2- to the 16-byte rows is 165
  and 175 cycles between the meter's stamps (the bench's two reads of its
  timer around each entry), and 42 of those are the
  stamps' own (`bench_stm32` letter `r`, in another group image of the same
  source, the letter `i` image not carrying it). ST's entry is 168 by the same
  reckoning. The core's own exception entry and return, which no stamp
  sees, comes on top of both (about 35 cycles, below). At 400 kHz a byte
  is 1538 cycles of wire, so the pump costs about a tenth of the core and
  keeps the wire's pace (x 1.00 at 255 bytes). The decode is one mask
  from CR1 (the six enables sit at their flags' positions) and one test
  for the six errors.
- **`start()` is about 233 cycles for a write on the engineless host.** The letter's
  stopwatch (its ruler) reads 292, and one read of it costs 59 (`bench_stm32` letter
  `r`, the other group image again): the tenure copies the five
  fields its entries read and not the whole Request, and the CR2 word is built
  inline. The engined host's `start()`, timed the same way under "Which engine"
  below, reads 325 to 353 cycles naming `interrupt` (the writes 346 to 353, the
  reads 325 and 332) and 352 to 429 naming
  `dma`. The 61 cycles it adds under `interrupt` (353 against 292, both writes, the
  same ruler in both) are its own code: the engine
  field's compares, the two engine flags cleared, and a function about
  twice the engineless one's size (596 bytes against 316
  in this image) that keeps more of its state on the stack.
- **The engines' fixed cost** is measured whole under "Which engine, by
  the cycles" below. On the wire a 255-byte write or read through them
  runs at x 1.00 at every rung.
- **At the 1 MHz rung the pump keeps the wire too**: a byte is 674 cycles
  of it on the measured 854 kHz, and both ends of the self-link together
  spend about 300 of them in this core's handlers - a 255-byte write at
  x 1.00, as the engines.
- **Against ST's HAL**: brio ahead on every shape, by 17 to 28 per cent of
  the HAL's figure - the HAL preloads too, but its entry is the generic `I2C_Master_ISR_IT` (168
  cycles a byte, 403 for its STOPF entry against 231), it reads a
  one-byte read through an RXNE entry, and its register read takes four
  interrupts to this host's two.
- **The pump takes no placement** ([platform.md](platform.md), "Code in
  SRAM", which defines `InRam` and `.fast_text`): its entry through
util/placement.hpp's trampoline - built and
  measured in a scratch build, the same letter, a 255-byte tenure at
  100 kHz - took a written byte 167 cycles as an `InRam` instance behind
  the vector in the flash against 161 flattened inline in it, and a read
  one 176 against 178 (both of that build, whose flash figures are not the 165 and
  175 above): the veneer and the instance's own frame eat what
  the fetch saves on a body this short, so `I2cHost` has no placement
  parameter and an `InRam` given to it does not compile. The engined
  tenure's STOPF entry, once a tenure, came out 39 cycles shorter from
  SRAM. A program that wants the pump out of the flash places its
  vector in `.fast_text`, where the inline pump runs whole with no call:
  124 cycles a written byte and 137 a read one against 169 and 176 from
  the flash (`bench_stm32` with its vectors in `.fast_text`, a scratch
  build, those two flash figures its own).
- **The rungs are measured as the slope**: 98.3 kHz, 374.4 kHz and
  854.0 kHz on the bench's wire under the ceiling default; the HAL's
  column was taken at the words solved against the manual's 1000 / 750
  / 500 ns of tSYNC, 106.5 kHz, 482.8 kHz and 1.216 MHz on the same
  board. `the rest` is a handler's and a channel's cost and the wire's
  share is taken out of it, so the two columns compare across the
  rungs.
- **The 1 MHz rung is not claimed as Fm+.** Released from low, SCL
  reaches the input's threshold 8 cycles and SDA 12 cycles after the
  same steps on a line already high (125 and 190 ns at 64 MHz, to one turn of the
  polling loop) - on an RC edge about 90 and 130 ns from
  30 to 70 per cent, the second over the 120 ns Fm+ allows a rise. The
  data is byte-exact at that rung all the same, on this short link.

### Which engine, by the cycles (bench_stm32 letter i, `i2c.cost`)

The figures a program names its mechanism by: one Request on one engined
host, a write and a read of 1, 2, 3, 4, 8 and 16 bytes, its `engine` field
the only change between `interrupt` and `dma`, each side `start()` alone
(masked, one ruler read in it), the host's vector and the DMA's metered in
the same run, the run of eight with the smallest sum kept, the client's
vector outside it and the data judged every run. The figures are identical
at 100 kHz, 400 kHz and 1 MHz, to the cycle:

| half | `interrupt`: start + vector (entries) | `dma`: start + vector (entries) | `dma` - `interrupt` |
|---|---|---|---|
| write 1 | 346 + 298 (1) | 352 + 298 (1) | +6 |
| write 2 | 353 + 468 (2) | 429 + 325 (1) | -67 |
| write 3 | 353 + 638 (3) | 429 + 325 (1) | -237 |
| write 16 | 353 + 2848 (16) | 429 + 325 (1) | -2447 |
| read 1 | 325 + 338 (1) | 417 + 300 (1) | +54 |
| read 2 | 332 + 518 (2) | 423 + 300 (1) | -127 |
| read 3 | 332 + 691 (3) | 423 + 300 (1) | -300 |
| read 16 | 332 + 2940 (16) | 423 + 300 (1) | -2549 |

A write of one under `dma` is the pump's preload and the pump's STOPF, its
channel never started: it pays 6 cycles in `start()` and no more. From two bytes
the channel carries the rest.

On this peripheral the engines cost the core fewer cycles than the pump from
the smallest length N where E - F <= (N - 1) x b ([the I2C bus design
page](../design/i2c-bus.md)): E is what the engines spend on a half,
F what the pump spends on it beyond its bytes, b the pump's cost of a
byte, and N - 1 because a half's first byte takes the pump no interrupt -
the write's is preloaded, the read's taken at the STOPF.

- **E - F for a write half** is the write of two with the extra entry taken out:
  the difference of -67 has one entry fewer on the engines, 170 cycles of slope
  between the stamps, so **103** (76 at `start()`, the channel's program; 27 at
  the STOPF, closing the transmit engine's DMA block). **For a read half**, the
  one-byte row, one entry on each side so the stamps cancel: **54** (92 at `start()`;
  -38 at the STOPF, where the channel's count is read and the pump's last byte is
  not).
- **b** is the slope of this engined host's pump, 170 cycles written and 173
  read between the stamps (the engineless host's 165 and 175 above are another
  body behind the same vector: the last item of this list); less the stamps' 42
  (`bench_stm32` letter `r`, the other group image), that is 128 and 131. The
  core's own exception entry and return, which no stamp sees, comes on top:
  about 35 cycles, an estimate and not a measurement - the Cortex-M0+'s entry
  latency is 15 cycles at zero wait states (ARM's figure, which the RP2040
  datasheet 2.4.3.6 reproduces: the copy of the Cortex-M0+'s figures at hand),
  the return unstacks the same eight words, and this flash adds two wait states
  to the vector's fetch. So b is **about 165 both ways**, and 128 at the least.
- **So N = 2 in both directions, at every speed**: 103 and 54 are both under
  128 at N - 1 = 1. A read of one costs the core 54 cycles more on the engines
  and a write of one 6; any half of two bytes or more costs it fewer, and the
  saving grows by about 165 cycles with every byte past the second. A
  channel's two bus beats a byte are not in E: the core sleeps through
  them, and a running program would lose a few cycles of contention at
  most, against the slack the choice at two bytes has: 165 less 103 is 62
  cycles written, 165 less 54 is 111 read.
- **A register read names one mechanism for both halves.** The letter's own rows
  at 400 kHz, `start()` and the vector between the stamps, the pump's on the
  engineless host: at 1 + 1, 283 + 442 against 437 + 485, two entries each, so
  the pump by 197; at 1 + 2, 284 + 623 and three entries against 443 + 485 and
  two, the pump by 21 on the stamps with an entry more; at 1 + 16, 284 + 3073
  against 443 + 485, the engines by 2429. The letter has no such row naming
  `interrupt` on the engined host, whose `start()` reads about 60 cycles longer, so
  on one host these would read about 137, -39 and 2489. Either way a one-byte index
  with a read of two or more names `dma`.
- **The speed changes neither figure.** The pump does not stretch at the
  top rung: SCL stretches only when TXDR is still empty or RXDR still full
  a whole byte after TXIS or RXNE rose (32.4.7), which at 64 MHz is at
  least nine periods of 64 cycles, 576, against a byte's entry of about
  165 cycles all told (b above; x 1.00 on the wire, above) - so another
  vector may hold the core some 400 cycles before the pump stretches, and
  a program with a longer one names `dma`. A stretch costs the wire's
  time and no core cycle.
- **The core sleeps while a channel works.** `idle()` is DSB and WFI and
  asks no channel anything (`stm32g0/platform.hpp`), and in Sleep the DMA
  stays clocked (RM0444 table 27, and 5.4.18's DMA1SMEN and DMA2SMEN are set
at reset and written by no verb here). A Stop stops the DMA (table 27), and
  a busy bus votes against one (the arbiter answers the `PrepareSleep` round,
  [design/power.md](../design/power.md)).
  So on this family `dma` costs no sleep, only its fixed cycles.
- **The choice itself costs `start()` one byte load and two compares**
  (the release listing): the first refuses `dma` on an engineless host
  and a value past the enumeration, the second skips the engines' launch
  under `interrupt`; the two engine flags are cleared whichever value is
  named. The vector's byte branches hold no call. A write half's preload is
  the same flush, load and store under both values. Against a channel carrying the
  whole run it costs `dma` some fifteen instructions: the byte's load and store, the
  pump's position `pos_`, and the run's address and length moved on a byte. On the
  cycles, 27: `start()`'s difference between a write of two and a read of two, one
  image against itself, is +6, and -21 with TXDR left empty.
- **The same instructions placed elsewhere cost differently**: two
  builds whose I2C vector is the same instruction for instruction, 20
  bytes apart in the flash, ran this letter's pump about 10 cycles an
  entry apart (the two wait states' prefetch, by inference: not
  isolated). With `settle_late_read()`'s 436 bytes taken out from ahead of the vector, no
  instruction of the engineless host's body changing, its STOPF entry reads 242 where it
  reads 231 and its written byte 169 where it reads 165. The engined host's pump and the
  engineless one's, the same byte branches in two bodies at two addresses, differ by
  5 cycles a written byte and -2 a read one; whether the placement or the code
  around the branches accounts for it is not isolated. The rows above are one
  image's, and a difference between two rows of one image is what N
  rests on.

### The receive channel at STOPF

With no completion entry STOPF is a `dma` read's one edge, and it says the wire is over.
The last byte stretches nothing: RXNE rises and the controller NACKs and stops under
AUTOEND whether or not RXDR was read, while the channel still has the DMA controller's
arbitration (10.4.4) and the bus matrix's round robin (10.4.1) to win. RM0444 gives no bound
on a channel's lag. So the STOPF entry reads the receive channel's count, one register read:

- **Zero, the on-time path.** A beat is a read, a write and then the count (10.4.3); the
  count "is decremented after each single DMA 'read followed by write' transfer"
  (10.6.4). A poll of the count until it reads zero, the memory cell read in the next
  instruction: 6000 rows over fifteen runs, half of them under a copy at `very_high`, no
  stale cell.
- **Not zero: the channel is late**, or the address was refused and there is no byte. The
  version's page has what the driver does then
  ([../st/i2c_v2.md](../st/i2c_v2.md), "The receive channel at the STOP"). The count is
  read ahead of any stop, since 10.4.5 says a stopped channel's count "may not correctly
  reflect the remaining data transfers".

**The cost on the on-time path is one register read and no wait.** In the release
listing a read on a channel loads the host's flag for it, tests NACKF, loads CNDTR and compares,
and does not test RXNE: the entry reads 300 cycles between the meter's stamps, 2 more than the
same entry with RXNE's test in those places, and a write's, which loads the flag and no count,
pays 1. A pump's last byte on the engined host pays the flag's test too. The late path, on
another ruler (two reads of SysTick around the body, not comparable with the stamps), is 401
cycles, and 663 when a wait of 16 reads runs out (the same in fifteen runs).

**A load makes a channel late by itself.** A load, here, is other DMA traffic.
The host's channel is at `high`, a level no program names, and the load's
channels are at `very_high` above it on the same controller, each block a
thousand beats, a word from one cell into another, the blocks started again once
all of them have run out. The figures are over fifteen runs, reads of 1, 2 and
8, 750 each, on a 64 MHz core. Late is the count not at zero at the vector's
first read of it.

| load | late at 400 kHz, reads of 1, 2, 8 | late at 1 MHz |
|---|---|---|
| nothing else | 0, 0, 0 | 0, 0, 0 |
| a paced channel (a timer's update), a request every 64, 16 or 4 cycles | 0, 0, 0 | 0, 0, 0 |
| two paced, every 16 or every 4 | 0, 0, 0 | 0, 0, 0 |
| three paced, every 16 | 0, 0, 0 | 0, 0, 0 |
| three paced, every 8 | 750, 11, 0 | 750, 0, 0 |
| three paced, every 6 | 750, 0, 0 | 750, 0, 750 |
| three paced, every 4 | 750, 469, 0 | 750, 0, 0 |
| one copy (MEM2MEM) | 0, 0, 0 | 0, 0, 0 |
| two copies | 750, 0, 18 | 750, 0, 7 |
| three copies | 750, 16, 0 | 750, 0, 0 |
| three copies at `low`, `DmaCopyEngine`'s default | 0, 0, 0 | 0, 0, 0 |
| a paced channel every 8 and two copies | 750, 0, 0 | 750, 0, 133 |

The levels of a program's own channels are its to choose, and the row at `low` is what leaving the
copies at their default buys. Starting the three timers 1 to 3 turns of a delay loop apart takes
the 750 as low as 700 and the reads of two as high as 335, so a zero in a loaded row is what that
phase gave; why reads of one are late where reads of two are not is not established. No single
channel of either kind made one late: a copy is re-arbitrated between single transfers
(10.4.4). On a core at 16 MHz and at 2 MHz, 400 kHz on HSI16: 0 of 2250 reads with nothing else, and
under three copies 15 of 2250 each, all reads of one. Every one of the 99000 reads was exact, in
the vector, its channel stopped and no cell moved across 40 turns of a delay loop behind the
completion. No load here starves the channel outright, as the FMPI2C's does (the second list below).

**The control: the entry changed to store at the pump's position and stop
nothing.** With the DMA request taken away for the last byte (RXDMAEN held
down), 20 of the 30 reads at each speed had the last byte over the first and the
last cell stale, every one `i2c_ok`, and all 30 left the channel running. Under
the loads of the table, one run: 1013 reads of 6600 wrong under `i2c_ok`, none
on a load the table has at zero and none with the core at 16 or 2 MHz, most of
them reads of two and eight with the count at zero at the vector, behind a read
of one that was right. That reads as a stray beat (a beat the next DMA block's
start takes with nothing on the wire, "A request a stopped channel never served"
below) carried from one tenure to the next; it was not isolated row by row.

**How near, polled.** The vector's line off, the DMA request held down until
RXNE rises and then let up, a masked poll dates the count's zero and STOPF in
one tenure, 600 tenures a row, good to a turn of the poll, at most 102 cycles.
On 64 MHz STOPF came no sooner than 357 cycles after the let-up at 400 kHz and
194 at 1 MHz. The count's zero came within 36 cycles with nothing else, one
channel or one copy, within 116 under two paced channels or three every 16, and
as late as 7151 under three every 8, 5117 under two copies and 7898 under a
paced channel every 8 and two copies. RM0444 states no such bound, so these are
what was seen and not a margin.

**What the silicon does with a stop**, fifteen runs:

- **The DMA request taken down just after it rises.** RXDMAEN up, then down 0 to 23 turns
  of a delay loop later, 7200 rows: the count at zero at the first read and the cell right, every
  one. No row caught a beat under way, so `late_beat_turns` rests on the arithmetic in its
  comment in the driver and not on a beat seen (the second list below).
- **EN cleared against a beat, the DMA request up.** 7200 rows: the clear first with the byte still
  in RXDR 150, the byte in memory and the count at zero 6900, the byte in memory and the count
  still up 150, the byte lost none. The 150 with the count up are 10.4.5's warning, on the silicon.
- **A beat landing inside the entry.** The DMA request let up in the entry under
  1 to 48 beats of three channels above it, so that the beat lands across the
  body, 192 reads a run at each of 400 kHz and 1 MHz: all exact, none left
  running, a read of eight, a write of eight and a refused write whole behind
  them. Another 96 reads a run let up 0 to 23 turns ahead of the body read the
  same.
- **The DMA request taken away for the last byte.** Reads and write-then-reads of 1, 2 and 8 at
  100 kHz, 400 kHz and 1 MHz, 30 at each speed a run: every entry found the channel running and
  RXNE up, every byte was at its place, the requests behind them whole.
- **A byte nobody has.** RXDR read away in the vector ahead of the body, 20 reads a run:
  `i2c_dma_fault` every time, the channel stopped, the requests behind them whole. No correct
  program reads RXDR inside a tenure; the stage is what runs that branch.

**A DMA request a stopped channel never served is remembered, in one order: the
stray beat.** A stray beat is one the next DMA block's start takes with RXDMAEN
clear and nothing on the wire, its count one down. Over a byte in RXDR, 1500
rows of each order; the manual describes neither case:

| the channel stopped first, then RXDMAEN up, then | a stray beat at the next block's start |
|---|---|
| RXDR read with RXDMAEN still up | 1500 |
| RXDMAEN down, then RXDR read | 0 |

A channel a load is holding is the other case: RXDMAEN down does not take its DMA request back.

| the channel held by a load, the core's order | moved a beat behind the load | a stray beat |
|---|---|---|
| RXDR read, RXDMAEN up, EN up | 1499 of the 1499 the load held | 0 |
| RXDMAEN down, RXDR read, EN up | 1500 | 0 |
| RXDMAEN down, RXDR read, EN down | 18 | 0 |
| EN down, RXDMAEN down, RXDR read | 11 | 0 |
| RXDMAEN down, EN down, RXDR read | 4 | 0 |
| `recover()` over the standing request | 9 | 0 |

The count is read before the order and again behind the load, so a row in the last four says the
count moved across a window with the clear inside it and not on which side of the store the beat
landed. So the entry takes RXDMAEN down first and EN last, and a beat let through in between reads
the same RXDR into the same cell.

### Refused writes, ES0418's band and the mechanism named

**A refused write, position by position** (on the self-link, ten runs of ten).
I2C2 NACKs through its target byte control the data byte named; an address
nobody answers is not acknowledged. Nineteen rows - the address under writes of
one, two and sixteen and under a 1+4 and a 2+4; a write of one, alone and as a
1+4; the first byte of two, of a 2+4 and of sixteen; the second of the same
three; the third of three and of sixteen, the seventh and last of sixteen, the
200th and last of 255 - on PCLK and HSI16, at 100 and 400 kHz, each followed by
a write of sixteen naming either mechanism, with no `init()` and no PE cycle
between: either would flush TXDR. Each is judged on `status()`, the client's
count and bytes, and the next request byte for byte with its entries exact: 152
rows under `interrupt` and 152 under `dma`, a run.

| refused, under `dma` | rows in ten runs | right |
|---|---|---|
| the address | 400 | 400, `i2c_nack_addr` |
| a write of one | 160 | 160, `i2c_nack_data` |
| the first byte of two or more | 240 | 240 |
| the second | 240 | 240 |
| a later byte | 480 | 480 |
| a write of two, the address or either byte (counted above too) | 480 | 480 |

The 1520 rows under `interrupt` and the 380 on the engineless host are right too,
and every next request is whole. How the STOPF entry tells them apart, in three
cases:
- **The address refused.** The preload never left TXDR, so TXE is clear, and no
  TXIS rose (32.4.9), so nothing moved: on the pump `pos_`, under `dma` the
  channel's count.
- **A data byte refused, TXDR refilled.** TXE reads clear too, the channel or the
  vector having refilled TXDR behind the byte on the wire, and the count has moved.
- **A data byte refused, the channel not served yet.** The count stands, but the
  byte left: TXE is set. Eight rows beyond the 152 take TXDMAEN away just after
  `start()` to stage this one, and answer `i2c_nack_data`.

TXE alone fails the second case and the count alone the third: in a scratch build of
each, TXE alone got 0 of 24 first-byte rows right, and the count alone got all eight
starved rows wrong.

**Nothing of a failed request reaches the next one**, because `start()` flushes
TXDR ahead of every write half. A byte stays there through the NACK and the STOP:
the preload an address nobody answered, or the next byte a channel or the vector
loaded ahead of a refusal. With no flush the next write sends it first and the
NBYTES count drops that write's last: a control, a write of two by
the resource's verbs after a NACKed first byte, puts the channel's byte at the
client ahead of its own, and a scratch build with the flush left out fails the
next-request verdicts under both mechanisms. TXIS is not a second trap here, though
a refusal can leave it standing with no store to clear it (32.9.7, and the starved
rows leave it eight times of eight): `start()` stores the first byte before it arms
TXIE or TXDMAEN in one store, so a standing TXIS is gone before either can see it.

**ES0418 2.11.6's band** (ten runs of ten). The
STM32G071's sheet lists "Transmission stalled after first byte transfer": with the
first byte not in TXDR and written within two kernel cycles of its request, and
PCLK over the kernel clock between 1.5 and 3, the peripheral stalls until a PE cycle
(the STM32G071RB's section below). The G0B1's and the G031's sheets do not list it.
The bench ran HSI16 against PCLK at 44 MHz, a ratio of 2.75, where two kernel
cycles are 5.5 cycles of the clock the channel runs on (this family pins HPRE and
PPRE at 1); a tenure with no completion inside four times its wire time plus 3 ticks
is a stall, and a channel taken away after `start()` shows as one. Over
ten runs, at 100 and 400 kHz:

| writes on | tenures | stalled |
|---|---|---|
| the host's `dma`: 2, 16 and 255 bytes | 6200 | 0 |
| the host's `dma`: writes of one | 4000 | 0 |
| the host's `interrupt`: 16 bytes | 2000 | 0 |
| TXDR left empty by the resource's verbs, the channel on the whole run | 6200 | 0 |

Every byte of every row is at the client. **The last row is the erratum's own
sequence and it does not stall this die**, at this ratio: under 0.05 per cent at 95
per cent confidence (three over 6200). That says this die and this sequence, not why:
nothing here times a channel's first store against the 5.5 cycles, and on the
STM32F446RE, a core four times its APB's clock, the same sequence on a stream stalls
14 per cent of the time ([../stm32f4/fmpi2c.md](../stm32f4/fmpi2c.md)).
The host's preload makes the question moot for its own path on any part.

### The peer bus

The same two nodes carry a peer board running `twi_peer`, the suites'
scriptable target - an STM32F446RE, its I2C1 on PB8/PB9 - beside I2C2's taps.
The peer's command client answers 0x6B alone, and I2C2 is released but where a
paragraph says that it is the client the peer writes to (0x42).

**The wire format is one command protocol shared by every architecture's
peer.** Here **one command is two tenures of the host
under test** - a write carrying the frame, then a read collecting the
answer - so the command channel is itself a measurement of this driver.
Ten of ten round trips, and `ident` names the peer's unique-ID word and
its `twi_peer` sanity byte.

**Every tenure shape against a real second chip.** A write, a read whose bytes
are the peer's own pattern byte-exact, and the combined write-then-read - which
the peer counts as **four address matches for two tenures**, the repeated START
seen from the far end exactly as I2C2 sees it on the self-link - with the peer
accounting every byte, 12 received and 12 served. A write to 0x7A and one to the
general call are answered true and `i2c_rejected` by `start()`, and the peer's
client, answering the general call, takes only the write to its own address that
follows - one match, two bytes; on the self-link the client armed for the
general call matches nothing of the two.

**The vocabulary is real statuses across two architectures**: a client
parked where nobody calls answers `i2c_nack_addr` both to a write and to
the empty request an address scanner sends, and a commanded refusal of
the third data byte answers `i2c_nack_data`. Commanded stretching is
priced against its own baseline - eight 8-byte tenures unstretched in
about 6 ms, one 8-byte tenure at 2 ms a byte judged at least 15895 us
(eight holds and two byte times, below, with this end's stopwatch on an
HSI16 1.75 % slow, DS13560 table 44's two rows), completing `i2c_ok`: the
controller simply waits, which is what flow control means.

**The rate asked, between two chips**: the write's SCL at **950 and 859
thousandths** of 100 and 400 kHz in each of three runs, never above the rate;
how far under is the peer target's stretch and the request's own cost inside the
reading. All three speeds carry a write and a read byte-exact, Fm+ included - at
**722..723 thousandths of 1 MHz**, which is the far end's doing and not this
controller's: the peer's target is a 400 kHz peripheral that stretches every
byte. **And one target configuration serves all three rungs** on a target of
this family: a target's `speed` names the row its SDADEL and SCLDEL are solved
against and not a rate it generates (32.4.8), so a G0 target solved for Fm+ is
byte-exact on the Sm and Fm rungs too.

**The arbiter measured against a second chip.** `I2cBus` (= `BusMaster`) over
`I2cHost`, the peer answering: four tenures queued come back in order with the
NACK from an address nobody answers delivered in its place, the sixth of six
posted into a four-deep queue is rejected on the spot, an idle bus votes for the
sleep and a busy one against it - `util/i2c_bus.hpp` and `util/bus_master.hpp`
exactly as they are written.

**And the wedge has a second signature when a foreign chip holds the
wire.** On the self-link a client of this same die holds SDA down: the silicon sees a
park and raises nothing (BUSY alone, no ARLO, no BERR), and the
arbiter's `i2c_timeout` at 20 ms is the whole answer. With the peer told
to hold SDA from its own GPIO for 300 ms, the same tenure comes back
**`i2c_arb_lost` in 0 ms, with SDA still low at the reply** - the host
reporting a wire code of its own where the other arrangement reported
nothing at all. What separates the two is a PE cycle before the START:
this request runs at 400 kHz after commands at 100 kHz, and
the speed change cycles PE, which clears BUSY - measured under the
preemptive kernel below, where the same hold met at the speed in force
parks and times out and met after a speed change or a `recover()` loses
its address at once. Either way the requester is answered in its place, never
with silence and never with `i2c_ok`, at the arbiter's limit or sooner, and
the same arbiter carries the next tenure to `i2c_ok` once the line comes
back. That is a START written into the held wire; `start()` writes none: it
reads the wire first and answers `i2c_bus_busy` or `i2c_line_held` (the
paragraph before "Documents of record"), which the held-wire letter of the
preemptive suite accepts beside the codes above - its run is owed.

**Two controllers asked into one busy bus are both refused** (ten runs). The
third node is this board's I2C2, whose pads tap the same bus: it opens a tenure
nobody answers at about 2 kHz (4.7 ms busy), and inside it this controller is
asked for a tenure and the peer, told by `arb` to wait for BUSY and a lead-in,
asks its own host for one. Neither writes a START: this controller's `start()`
answers `i2c_bus_busy` inside the call, the request made on SCL's falling edge
so that the first look at the wire reads a line low, and the peer's host answers
`i2c_line_held` (its block re-initialized after the ack and BUSY clear there,
the line low) - in ten rendezvous of ten, at either address order, every one
ending on the third node's own STOP, no arbitration lost. A START written behind
the busy bus is held (32.4.9) and released by the STOP: with both controllers'
STARTs held that way, a sampled trace of both lines (8 core cycles a sample) put
this controller's START **5.75, 2.0 and 0.75 us** after the STOP at 100, 400 and
1000 kHz and the peer's within about 2 us, the second controller seeing the
first's START and going second, in twelve rendezvous over the three rates - a
START no host writes into a busy bus. A live arbitration is in the second list
below.

**A rate change on a busy bus sends the START into the other's tenure.** TIMINGR
is PE-gated (32.9.5), so a request at a rate other than the one in force costs
`I2cHost` a PE cycle - and PE = 0 clears BUSY (32.9.7), so this controller
forgets that another one holds the bus and the START that follows goes out at
once. Measured in the staging above, with a host that did not read the wire
first: a request at 400 kHz or 1 MHz, made while the rendezvous tenure ran with
100 or 400 kHz in force, put this controller's START into I2C2's tenure in eight
stagings of ten in one sweep and in every single run before it - I2C2 left
mid-tenure with both lines low (BUSY, no STOPF), the peer reporting a lost
arbitration. A START requested at the rate already in force waits behind the
busy bus as 32.4.9 says, every time. `start()` reads BUSY before it cycles PE,
so such a request is refused `i2c_bus_busy`; what remains is on the version's
page ("Not covered yet").

**The wake from Stop, by another chip's address**. I2C2 -
the instance whose kernel is HSI16 and whose EXTI line 22 is direct - is
the client; the peer's `arb` writes four bytes to it 50 ms after this
board's own rendezvous tenure made the bus busy, and by then this board
is asleep. In Sleep first (the wake source proven in the shallower mode)
and then in **Stop 1**, the address wakes the core: the RTC on the LSE,
which is also the one-second backstop that never fired, reads the Stop
at **46..50 ms against 50 due** over three runs (its unit 3.9 ms), and the
four bytes the address opened are taken whole, the peer's write
completing `i2c_ok` - the client stretched SCL through the wake. The
three conditions of 32.4.16 (HSI16 kernel, DNF 0, stretching on) are
the ones `wake_from_stop()` grants on, and HSIDIV is 0 at the fast rung
(ES0548 2.2.4).

**The far controller's STOP, one event behind the bytes**. The peer's `arb`
writes six bytes at 100 kHz to I2C2 behind this board's rendezvous tenure, and
its program then initializes the same instance as a target again; I2C2's vector
logs each STOP event with the address matches and the bytes taken when it came.
The rendezvous, aimed at an address nobody answers, raises none on I2C2 - a
target's STOPF wants the target addressed in the transfer (32.9.7) - and the
peer's tenure raises exactly one, behind the sixth byte, in 230 rounds of 230,
and in the 115 where it was counted BUSY was down at both instances 2 ms later
every time. This is a property of the far host: with the peer's program
initializing its target straight after the completion, no STOP event came in 25
rounds of 25, BUSY standing at I2C2 in all 25 and at I2C1 in 17
([../stm32f4/i2c.md](../stm32f4/i2c.md), "A tenure completes before its STOP is
on the wire").

**Two things a target of this family does that its tally must know**,
both measured from the peer's side and both a property of the target
rather than of the verdict counting it. First, **a target transmitter is
always asked for one byte more than the controller takes**: TXIS rises as soon
as TXDR empties, so while the controller clocks byte k the target has
already loaded k+1, and the byte standing in TXDR when the closing NACK
arrives never reaches the wire - 32.4.8's own `flush()` is what throws
it away, and an instrument that counts it reports nine bytes served
for eight clocked. Second, **the last data byte's stretch falls outside
the controller's own tenure**: a controller's write is over once its
last byte is in the shifter, so a target that holds SCL before every
data byte lengthens the tenure by N-1 holds and not N. The address match
is a stretch too (ADDR holds the clock exactly as RXNE and TXIS do), so
an instrument that spends its commanded hold at ADDR as well puts the
full N back inside the measured window - which is how 2 ms a byte
prices an 8-byte write at eight holds, 16 ms, plus the two byte times no
hold overlaps (the address and the first byte; every later byte shifts in
during the hold before the previous take, the block being one byte deep).

### The stack under the preemptive kernel (`test_stm32_rubato_i2c`)

Measured by `test_stm32_rubato_i2c`: `util/i2c_bus.hpp`'s arbiter
(pending depth 4, the per-bus timeout at 20 ms) over the engined
`I2cHost<1>` on PB8/PB9 (DMA1 channels 1 and 2, PCLK under the static
PLL at 64 MHz) inside Rubato, the preemptive kernel type, against the same
STM32F446RE `twi_peer`, while TIM14 posts to the highest of the suite's active
objects (together, the pack) every 97, 193 or 389 us
and its dispatch spins 300 or 3000 cycles - at 97 us x 3000, 48 % of
the core. Every letter runs once with TIM14 silent and six times under
it; **202 verdicts, green in three runs of `y`**. The pack, the command
channel through the arbiter and the letters are the I2C suites' shared body, whose header describes
them, and [platform.md](platform.md) places the suite among the
preemptive kernel's.

**Where a preemption can reach this host: before the START, never inside
a tenure.** `start()` writes the tenure's enables and then the one CR2
store that carries START, so a dispatch above the arbiter that lands in
it delays the START: a gap between tenures. Inside a tenure every byte
decision is the vector's, and a late vector is a held SCL (32.4.8,
32.4.9). Letter `x` counts it on 400 writes of 16 bytes on the engines:
`start()` takes 443 cycles with TIM14 silent, the suite's naming of the
mechanism (below) included; under 97 us x 3000 the interrupt landed inside
it once in one run of three and not at all in the other two, against the 28 that
independent ticks would give in each (400 x 443 / 6208). Nothing the thread does
after the START store, `start()`'s last register write with the engines armed
before it, can reach the wire: the tenure on the wire is the vector's from its
first bit.

**The tenure cycle appears to lock to the pressure's period.** Were the ticks
independent of the tenures, about 28 of each 400 would land inside
`start()`; one did in three runs. That reads as the loop of one tenure - the
write, its STOPF, the reply up the pack and the next request down -
settling at one phase of the tick's period, a phase at which a tick seldom falls
inside `start()`. The letter times no phase, so the lock is inferred and which
step of that loop would set it is not established. A program's
own periodic interrupt and its bus traffic may lock the same way, at a
phase its own path's lengths decide; the cost to the program is at most
one dispatch's length added to each tenure a tick meets, and nothing on
the wire.

**Every shape under `interrupt` and under `dma`, under every pressure as in the
control.** The shared body's Requests name no mechanism, so the suite names it
in a wrapper around `start()`: `dma` when either half carries two bytes or more,
`interrupt` otherwise. Letter `o`, at 400 kHz against one serve (the peer's
commanded turn as a target) counted to its last byte: the probe, reads of 1 (the
pump, the byte taken at STOPF) and of 2, 3, 8 and 32 (the receive engine),
write-then-reads of 1+1 (both halves the pump), 1+2 (the written byte the
preload, the read on the receive engine) and 2+8 (the preload and both engines),
writes of 1 (the preload alone) and of 2, 3, 8 and 32 (the preload and the
transmit engine) - every one `i2c_ok`, every read byte-exact, the peer's count,
sum and address matches exact (a write-then-read is two). A shape's
post-to-reply under pressure is the control's plus at most one dispatch and the
path behind it: the 32-byte write 827 or 828 us silent and at most 884 under
pressure, the probe 58 and at most 115, over three runs. Letter `p`: a read of
16, a 1+4 and a write of 16 byte-exact at 100 and 400 kHz (the write of 16 at
best in 1600 and 442 us against the wire's 1530 and 382), and the peer's
commanded stretch of 1000 us a byte priced from below - a read of 8 in 9868 to
9969 us against its nine holds, a write of 8 in 8244 to 8316 us against its
eight (the address's and one before every byte the peer takes or gives, the
write's last falling after its tenure), under the 20 ms timeout.

**The vocabulary under pressure, and a NACKed byte on the transmit engine.**
Letter `q`: a deaf client - the peer's client parked at twi_link's
`deaf_addr`, 0x5D - answers the probe and a four-byte write
`i2c_nack_addr` (TXE clear and the transmit channel's count unmoved), and the
probe of 0x5D `i2c_ok`; a write to 0x7A and one to the general call
answer `i2c_rejected`, the peer, answering the general call, matching
only the probe that follows; the third byte of six refused answers
`i2c_nack_data` - a write of six rides the transmit engine, so this is
the NACK named mid DMA block ("A refused write" above), its untransmitted
tail abandoned and counted - the peer reporting the refusal and two
address matches, the tenure's and the probe's after it; the last written
byte of a 2+4 refused answers `i2c_nack_data` with the controller let
go, the peer counting one address match for that tenure, one for the
probe after it and no byte served - no repeated START followed. The next
tenure is `i2c_ok` after each.

**The arbiter with three requesters of three priorities.** Letter `w`:
the suite's requester above the arbiter (20 write-then-reads of 1+6, the preload and the
receive engine, two outstanding), a requester below it (10 writes
of one byte, the preload), and in a pressure pass the preempting object
itself (8 probes posted from its tick): every reply `i2c_ok`, to its
requester, in its order - the upper requester's slot k complete and slot k+1
untouched at reply k, which Rubato makes exact because the requester
above the arbiter runs its reply inside the arbiter's own dispatch,
before the next waiting request starts - nothing rejected, no timeout,
the peer's tallies exact, in 6.2 to 7.8 ms a pass.

**The two signatures of the held wire are one mechanism: the PE cycle.** Letter
`h` has the peer hold SDA low for 60 ms. A tenure posted at the speed in force
parks behind the BUSY its own monitor saw and is answered `i2c_timeout` by the
arbiter at 20 ms (19946 to 20077 us from its `start()`, 18 of 21 passes). In the
other 3 a probe the preempting object had posted first parked instead and timed
out. The arbiter's `recover()`, 32.4.6's PE cycle, cleared BUSY (32.9.7), and
the arbiter then started the held tenure, so its START went out at once into the
held line and lost its address's first one bit: `i2c_arb_lost`, 59 to 113 us
from its `start()` and 20021 to 20257 us from its post. The same tenure posted
at 400 kHz after the commands at 100 kHz costs `start()` a PE cycle before the
START (`apply()`, the step that writes the speed's TIMINGR, which only PE = 0
lets through, and does nothing when the speed is the one in force), and is
answered `i2c_arb_lost` in 38 us, every run. The arbiter's measurement on the
peer bus above meets its hold the second way (its request at 400 kHz after
commands at 100): that is the second signature, and the self-link's park the
first. Under the flood - after its first probe, one at a tick only when the
suite's console object has turned since the last, which on this core is most
ticks: 180 to 722 a pass, 547 to 550 of the 972 ticks at 97 us x 3000 - every
request was answered exactly once: while held `i2c_rejected` (the FIFO full),
`i2c_timeout` or `i2c_arb_lost`, after the release `i2c_ok`, or `i2c_nack_addr`
in the moment the peer's client was not yet back (3 of 18 pressure passes, one
probe each); a request arrived in the arbiter's draining window, between a
timeout's `recover()` and the marker after it, in 4 of 18 - the interleaving
only a requester above the arbiter can make. After the release the next tenure
was `i2c_ok` and the arbiter voted idle with nothing waiting, every pass. That
is a START written into the held wire; `start()` writes none: it reads the wire
first and answers `i2c_bus_busy` or `i2c_line_held` (the paragraph before
"Documents of record"), which the held-wire letter of the preemptive suite
accepts beside the codes above - its run is owed.

**Dark, everything at rest at the end** (letter `i`): every object idle, the arbiter's vote for the
sleep, no time event armed, TIM14 stopped, the host between tenures with
ERRIE alone and both DMA request enables clear, the transmit engine
holding nothing, BUSY clear and PB8 and PB9 reading high on their pads.
ES0548 2.10.2's spurious BERR counted 0 over the runs above.

## On the STM32G0B1CB

WeAct's board ([../boards/weact-g0b1cb.md](../boards/weact-g0b1cb.md)): the die
is the G0B1RE's and the LQFP48 bonds the pads of both wirings above (DS13560
table 12). I2C2's PA11 and PA12 go on that board to the USB-C connector's data
lines and to no header pin, so the version's suite takes I2C2 on PA9 and PA10
instead. The measurements here are over I2C1's PB8/PB9, the pair's wires.

The partner is an STM32H523CE running the STM32H5's `twi_peer` on its I2C1 (PB6
SCL, PB7 SDA at AF4), 11 cm of wire and 1.5 kOhm pull-ups, twenty runs of
twenty. What this partner measures that the STM32F446RE could not:

- **Fm+ against an Fm+ target.** The H523's I2C is an Fm+ peripheral whose
  target solves its delays for the row it is told, so each rung is served on its
  own row: the write's SCL at 952 to 953, 866 and 730 to 731 thousandths of 100
  kHz, 400 kHz and 1 MHz, every byte exact both ways. Served on the Sm row, the
  same Fm+ write ran at 419 thousandths: that row's SCLDEL stretches each byte
  the target acknowledges.
- **The stretch model against a crystal.** The H523's holds are counted
  on its 8 MHz crystal, so an 8-byte tenure at 2 ms a byte took
  16245 to 16254 us against the floor of 15895 (this end's HSI16 at its
  slowest).

**This board's client under an STM32H5 host** ([../stm32h5/i2c.md](../stm32h5/i2c.md),
"The STM32H523CE against an STM32G0B1CB", twenty runs of twenty): at Sm, Fm and
Fm+ on its own rows it never stretched a 255-byte write (the period the address
phase's); a 10-bit OA1 of 0x2C5 answers writes, reads and HEAD10R reads, ADDCODE
0x7A; with every address acknowledged, the far host's sixteen reserved addresses
never reached it (one match, the legal address).

## On the STM32G071RB

The peer measurements have run on the Nucleo-G071RB (DEV_ID 0x460, REV_ID
0x2000) with the Nucleo-G0B1RE as its peer; no self-link has.

**Table 165's column moves with the part, and the silicon says so.**
There is no I2C3 (`i2c_present(3)` false, `I2c<3>` does not compile), and
- the finding that matters - **this part's I2C2 has no independent clock**: the
  header declares no `RCC_CCIPR_I2C2SEL_Pos`, so `i2c_has_independent_clock(2)`,
  `i2c_has_smbus(2)` and `i2c_wakes_from_stop(2)` are all false, and 32.9.6's
  own question, whether a TIMEOUTR write reads back, answers **I2C1 yes, I2C2
  no** where on the G0B1RE both answer yes. The wake line follows:
  `i2c_exti_line(2)` is 0xFF here and 22 there. So I2C2's `kernel_clock()`,
  `timeouts()` and `wake_from_stop()` refuse on this part, as I2C3's do on the
  G0B1.

Read on this board against the peer: the three speeds byte-exact both ways, the
tenure shapes with the repeated START counted from the far end as two address
matches, the whole vocabulary on the wire, commanded stretching at 2 ms a byte
costing eight holds and two byte times for a write of eight, and `I2cBus` with
an `i2c_timeout` recovered and the next tenure `i2c_ok`.

ES0418's I2C items: **2.11.1** (the tSU;DAT floors) is the G0B1's 2.10.1 and is
the driver's refusals, identical on both; **2.11.2** (a spurious BERR) is the
G0B1's 2.10.2 and none was counted; 2.11.3, 2.11.5 and 2.11.7 need the
multi-master, NOSTRETCH-target and SMBus-target roles, so they are not staged on
this board. **2.11.6** (a transfer stalled after its first byte, PCLK/I2CCLK
between 1.5 and 3) is in reach of any program on this part: I2C1 on HSI16 with
the core at 24 to 48 MHz is inside the band (PCLK is the core's rate on this
family). The host answers it on its one path, in the band or out of it: a write
half's first byte is in TXDR before the START, which is the sheet's first
workaround, so the first clause cannot arise. That path is measured on the
STM32G0B1RE, whose sheet does not list the item, and not on this part.

## On the STM32G031K8

The peer measurements have run on the wire on the Nucleo-G031K8 (DEV_ID 0x466,
REV_ID 0x1003) **in both roles**: this board hosting against a Nucleo-64
running `twi_peer`, and this board running the peer while the G0B1RE hosts. The
LQFP32 bonds I2C1's PB8/PB9 and I2C2's PA11/PA12, which are the Nucleo-32's own
A5 and A4.

**Table 165's column again.** This part's I2C2 has no `RCC_CCIPR_I2C2SEL`, so,
as on the G071, it has no independent clock, no SMBus and no wake, and the
silicon forces its TIMEOUTR to zero. There is no I2C3.

The console is **LPUART1** on PA2/PA3 at AF6, for [clock.md](clock.md)'s
reason.

## Not covered yet

The driver's own gaps are on the version's page
([../st/i2c_v2.md](../st/i2c_v2.md), "Not covered yet"). This family's:

- **no check of the alternate function**: a program's pads are held to being
  bonded and to being different, and the data sheet's table is not in the code.

Implemented but not bench-verified:

- **the version's suite, on any STM32G0.** It has run on the block's model
  alone. Two jumpers between the pads of the table above would run it.
- **I2C3 on the wire**, on any board.
- **The self-link's findings on the STM32G071RB and the STM32G031K8**: neither
  board had I2C2 wired to I2C1. The version's suite on two jumpers would give
  what depends on the block.
- **ES0418 2.11.6 on the part whose sheet lists it**, the STM32G071: a host
  that left TXDR empty with the HSI16 kernel and the core at 24 to 48 MHz would
  say whether it stalls.
- **A load on the second DMA controller.** The STM32G0B1RE's DMA2 shares the bus
  matrix with DMA1 and no arbitration, and the loads above are on DMA1 alone.
- **A beat under way at the STOPF entry, and a load that starves the channel
  outright.** No row above caught RXNE down with the count standing, so
  `late_beat_turns` is arithmetic. A read of two or more under a load that never
  serves the channel stays stretched until the arbiter's timeout (32.4.7).
- **The two time-outs against the FMPI2C's reading.** Here a peer's 6 ms hold
  does not trip TIMEOUTA at a 4 ms limit, and TIDLE did not raise TIMEOUT on a
  bus idle for 2 ms against 50 us; on the FMPI2C a peer's 40 ms hold trips it at
  25 ms, and TIDLE raises it at 51 us. The version's suite asks both chips the
  same question.
- **The HAL's column on the same wire as brio's.** The cost table's two columns
  were not taken in one session.
- **SCL at a 2 MHz core**, which a timer's capture on a pad of its own would
  time.
