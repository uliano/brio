# SPI and I2S (STM32F4)

The STM32F4's SPI is version 2 of ST's block, and its driver and its document
are the version's: **read [../st/spi_v2.md](../st/spi_v2.md) first**, for what
the silicon does, the types and verbs, the examples and every rule of calling.
This page holds what the STM32F4 decides around the block - which instances a
part has, their buses, clocks and DMA streams, the slew class an erratum asks
of the SCK pad - and every figure measured on one of its chips.

A program includes `stm32f4/spi.hpp` and writes `Spi<n>`, `I2s<n>`,
`I2sExt<n>`, `SpiHost<n, pins, ...>`, `SpiClient<n, pins>`, `SpiPins` and
`I2sPins`. Three facts of this page decide whether it works: the pads named
with the alternate function numbers of the part's data sheet, which nothing in
the code can check; the rate, which divides APB1's clock or APB2's and not the
core's; and, on a bus of wires at an APB clock above 75 MHz, the SCK pad's
class, where the erratum and the wires ask for opposite things ("The pads").

## Documents of record

RM0090 Rev 22 ch. 28 (RM0390 Rev 6 ch. 26 and RM0383 Rev 4 ch. 20 are its
twins, and a section cited here by number alone is RM0090's when it starts 28
and RM0390's when it starts 26: one register description, three manuals, and
the memory maps differ on which instances wear the audio face), the data
sheets' alternate-function tables for the pads, RM0090 tables 43 and 44 with
their RM0390 and RM0383 twins for the DMA request mapping, and the errata's
SPI/I2S items - ES0206 2.12, ES0287 2.11, ES0298 2.14, ES0321 2.14 - whose
answers in the driver are on the version's page.

Code: `stm32f4/spi.hpp`, the family's table of facts and the names, over
`stm32f4/device_tables.hpp`, which reads what each part has off its device
header, and off the manual where only the manual says it (the I2S, the request
mapping); the audio PLL and the I2S clock selector are on `Rcc`
([clock.md](clock.md)) and the streams are [dma.md](dma.md)'s. Family fixture:
`test/family_stm32f4/spi.cpp` with the units that must not compile, under
`brio check stm32f4`: an absent instance, one pad twice, a host with no MOSI,
a pad on an absent port, an engine off the request map, an engine on a part
class whose manual was not read, one engine of two, two engines on one stream,
engines a word wide, the audio face on an instance that has none, on a part
class that is not known, an extension block that does not exist, a client run
of 32-bit words, and a slew class named for a pad the host or client does not
drive.

Test suite: the version's, `test_st_spi_v2`, which no STM32F4 has run
([../st/spi_v2.md](../st/spi_v2.md), "The suite"); it is written for the
STM32F446RE and the STM32F411CE, and its source names the jumpers. Against a
second board, `test_stm32f4_rubato_link` for the host and the `spi_peer`
application for the client; `test_stm32f4_wait` for the select's setup and
`bench_stm32f4` for the costs.

## The instances

| | SPI1 | SPI2 | SPI3 | SPI4 | SPI5 | SPI6 |
|---|---|---|---|---|---|---|
| on which parts | all | all but the 36-pin F410Tx | all but the F410 line | F401, F411, F412, F413, F42x/F43x, F446, F469 | the F410's larger packages, F411, F412, F413, F42x/F43x, F469 | F42x/F43x, F469 |
| bus | APB2 | APB1 | APB1 | APB2 | APB2 | APB2 |
| I2S on the F405 class and the F42x/F43x class | - | yes, with I2S2ext | yes, with I2S3ext | - | - | - |
| I2S on the F411 | yes | yes, with I2S2ext | yes, with I2S3ext | yes | yes | not there |
| I2S on the F446 | yes | yes | yes | - | not there | not there |

Every instance has a vector of its own (`SPI1_IRQHandler` to
`SPI6_IRQHandler`), shared with nothing but its I2S extension. The rate
divides the instance's own bus clock - 90 against 45 MHz at 180 MHz of core
([clock.md](clock.md)). At that core PCLK2 is above ES0206 2.12.4's ceiling of
84 MHz at every pad class, so on an APB2 instance the erratum no longer
promises the last received bit: a core at 168 MHz, or an APB1 instance at 45
MHz, stays inside it, and `within_errata_ceiling()` answers for the bus as it
runs.

Which instances have the I2S is the manual's memory map and not the header:
every `SPI_TypeDef` of the pack declares I2SCFGR and I2SPR, on instances the
manual gives no I2S at all (on the F446, RM0390 table 165: SPI4 has none). On
a part class whose manual was not read `I2s<n>` does not compile.

**The I2S kernel clock is not the APB's**: the audio PLL's R output, an
external clock on the I2S_CKIN pad, and on the parts with the RCC_DCKCFGR pair
the main PLL's R or the root itself. The pair is numbered by bus and not by
instance - I2S1SRC is the APB1 instances' and I2S2SRC the APB2 ones' (RM0390
6.3.24) - a trap the names invite. On the F42x/F43x class the audio PLL has no
input divider of its own and shares the main PLL's M, so its VCO input is
whatever the system clock already fixed.

**A request reaches one, two or three cells of the fabric.** The DMA request
mapping gives each instance a short list of (controller, stream, channel)
triples and no others, and the lists differ by part - the F411's SPI1_TX,
SPI4_RX and SPI5_TX have a third cell no other manual shows, which is why this
chapter's placement list is three deep where the serial and analog ones are
two.

**A buffer the streams cannot reach is refused** (`spi_rejected`): anywhere in
0x1000 0000 to 0x1FFF FFFF, one compare of the address's top four bits. That
region opens with the CCM, 64 KB at 0x1000 0000 on the parts that have one
(RM0090 2.3.1), which no stream reaches: the core-coupled memory sits on the
CPU's D-bus alone, and on a part without it nothing answers there, a bus error
on the first beat ([dma.md](dma.md)). The same compare refuses the region's
top too - the system memory at 0x1FFF 0000, the OTP area and the option
bytes - where the reason does not hold; whether a stream reads them is not
measured, and a program sending a constant from there names the loop.

`Dma<n>::init()` puts a controller at its reset values: called after an
engine's arming it would undo it, so a program that calls it does so before
the host's `init()`.

## The pads

`PinSpeed`'s four classes are OSPEEDR's (RM0390 7.4.3), their reach in DS10693
table 58 at 2.7 V and up: `low` 4 MHz at 50 pF, `medium` 25 MHz at 50 pF,
`high` 50 MHz at 40 pF, `very_high` 100 MHz at 30 pF. The I/O compensation
cell (RM0390 8.1, `Syscfg::compensation_cell`) is not the driver's: a
chip-wide measure for the supply's switching noise, the application's to own,
and on the bench wires it changes nothing measured (Bench findings).

**The default class.** A `Config` that names no `sck_speed` leaves the choice
to the clock type `init()` is given. The last received bit is captured by an
edge that comes back from the SCK pad, and the errata sheets of the family
state the highest APB rate at which it comes back in time for each class of
that pad, at a 30 pF load: 84 MHz at `high` and `very_high`, 75 at `medium`,
25 at `low` - the same table 5 in every one of them (ES0182 2.12.4, ES0206
2.12.4, ES0287 2.11.4, ES0298 2.14.5, ES0299 2.11.4, ES0321 2.14.5, ES0372
2.14.4). So SCK goes out at `medium` where the instance's APB clock is at most
75 MHz and at `high`, the next class of the table, above it. Under a
`DynamicClock` the rate read is the fastest APB rate of the pack, so the class
holds at every rate the pack can reach and a clock round never moves it. The
choice is made when the program is compiled, from the clock type.

| the clock | SPI2, SPI3 (APB1) | SPI1, SPI4, SPI5, SPI6 (APB2) |
|---|---|---|
| STM32F411CE at 100 MHz (APB1 50, APB2 100) | `medium` | `high`, above the table |
| STM32F446RE, STM32F429ZI, STM32F469NI at 180 MHz (45, 90) | `medium` | `high`, above the table |
| an STM32F405 or STM32F42x at 168 MHz (42, 84) | `medium` | `high` |
| any part with an APB2 of 75 MHz or less | `medium` | `medium` |

Above 84 MHz no class is inside the table: `high` is as good as `very_high`
there, and `within_errata_ceiling()` answers false.

To name a class, write it in the `Config` ([../st/spi_v2.md](../st/spi_v2.md),
"How to use it"). A named class is taken as it is, slower than the erratum's
included. Two reasons to name one:

- **A bus of wires on an APB2 instance above 75 MHz.** `high` is the erratum's
  word and not the wires': the far client then may see an SCK edge twice.
  Naming `medium` trades the erratum's promise of the last received bit for a
  clean edge; an APB1 instance, or a core clock that leaves APB2 at 75 MHz or
  less, needs no trade.
- **A short bus above some 20 MHz.** `medium` reaches 25 MHz at a 50 pF load
  (DS10693 table 58), and the data sheet characterizes the SPI's own timing at
  `high` and above (table 63, 30 pF). Nothing checks a request's rate against
  the pad's class, so a program that clocks faster names `high` for the pads
  it drives.

The I2S has a row of its own in the same table (42 MHz of APB at `high` and
`very_high`, 35 at `medium`, 16 at `low`, what
`spi_errata_apb_ceiling_hz(speed, true)` answers) and no default here: the
program hands an `I2s` its pads itself, with the class it picks.

`spi_errata_apb_ceiling_hz(pad_speed, for_i2s)` is that table as a function,
`spi_default_sck_speed(pclk)` the class SCK takes by default at an APB rate
and `spi_default_sck_speed_for<Clock>(on_apb2)` the same for a clock type.

What it costs, read in the release listings: `init()` stores each class in the
driver's state (one byte store) and hands it to the pad's read-modify-write;
`drive_output()` loads the client's once; `start()`, the polled loops, the
engines and the runs contain no GPIO access but the select's BSRR store.

On jumper wires to an STM32G0B1RE the STM32F446RE's host ran SCK and MOSI at
`medium` and its client answered at `low` (Bench findings): `medium` is the
class of the first two by default, `low` is named.

## What a request costs

**The loop's setup.** `apply()`, the compare of a request's mode, rate and
width with the block's, is 13 instructions on the unchanged path and the
ceiling's clamp 4 more. The transmit-only loop runs at the wire at 22.5 MHz
and slower, and at SCK 45 MHz its turn of 38 cycles (40 in an image laid out
otherwise, Bench findings) is the bound against the wire's 32: 16 instructions
and two APB2 accesses a frame. The receive loop's one frame in flight costs at
most 72 HCLK cycles a frame at 180 MHz in the lines run, modes 0 and 1 at /4
to /256 ("The host's own loops" below). A stall lasts its budget, one poll for
each core cycle of the wire's time, and a poll takes 16 cycles or more: a
request of 2048 frames at PCLK1/256, whose wire is 93 ms, stalls for 1.49 s.
`recover()` around the block's reset measures 934 to 1091 cycles.

**When a request ends.** The vector waits for the SCK pad to come back to its
idle level, at most half a bit. By rate, with every other interrupt held off
(the vector's cycles from entry to `dma_isr()`'s answer, mode 0 against mode
1, which waits for nothing):

| the wait in the vector, core cycles at 180 MHz | /2 to /32 | /64 | /128 | /256 |
|---|---|---|---|---|
| half a bit, SPI2 (APB1, 45 MHz) | 4 to 64 | 128 | 256 | 512 |
| measured wait, SPI2 | 0 | 0 | about 30 | about 290 |
| half a bit, SPI1 (APB2, 90 MHz) | 2 to 32 | 64 | 128 | 256 |
| measured wait, SPI1 | 0 | 0 | 0 | about 80 |

The vector's own body, some 220 cycles on SPI2 and 185 on SPI1 from entry with
nothing to wait for, covers half a bit at /64 and faster on APB1 and at /128
and faster on APB2: there the wait is one IDR read. The longest the vector
holds every other interrupt off when the edge comes is the /256 row, 512
cycles from entry on SPI2.

What the measurement can see. Its control is the same requests over tails that
end on the flags alone - the last RXNE for a read, TXE then BSY for a write,
the completion for the streams - and it finds the pad still at the active
level in modes 0 and 2: polled at /64, /128 and /256 on every way (SPI1's
eight-frame read at /128 and /256), on the streams at /256 (but for SPI1's
command alone, never early), and SPI2's command loop ahead of a block at /128
and /256. At the faster rates the turn from the flag to the pad's read
outlasts the half bit, and it cannot see an early end there.

**Which engine costs the core less** - guidance for the program that names
one; the host reads none of it. On the engines a request costs the core a
fixed E - `start()`, the two streams started, the completion's vector -
whatever its length; polled, a fixed part F and each frame's time: W + the
receive loop's idle bus for a frame read, max(W, the transmit-only turn) for a
frame written, W being the frame's HCLK cycles at the code, the width and the
instance's bus (8 bits x the division x HCLK/PCLK). So the engines cost the
core less from N = (E - F) / frame frames, rounded up. `bench_stm32f4` letter
`e` measures E as the least busy of a 64-frame request at SCK 5.625 MHz on the
engined host and F as the polled wall of 16 and 64 frames through the same
call extrapolated to no frames, so the ruler's cycles cancel: **E 570 for a
read and 571 for a write, F 177 and 195, E - F 393 and 376**, at 180 MHz,
SPI1, the same in three runs. These figures move with the image's layout
behind the ART (the finding under Bench findings): an image of the same host
code laid out otherwise reads E 603 and 656, F 173 and 195, E - F 430 and 461,
so the table below gives the range the two layouts span. The frame figures are
the same letter's: the transmit-only turn at SCK 45 MHz, 38 cycles in the one
image and 40 in the other against the wire's 32 (the wire is the bound at 22.5
MHz and slower); the receive frame 72 cycles at /2 against the wire's 32, and
at /4 and slower the `spi.frame` lines of "The host's own loops" below - mode
0's, the shorter, so a cell errs toward the loop. E and F are measured on SPI1
alone. The APB1 rows use SPI1's E - F: SPI2's vector runs some 35 cycles
longer, and E - F that much larger moves none of their cells out of its range;
SPI2's own E and F are not measured. What that gives, 8-bit frames:

| the engines cost the core less from | /2 | /4 | /8 | /16 | /32 and slower |
|---|---|---|---|---|---|
| a read, APB2 (SPI1, SPI4, SPI5, SPI6) | 6 | 5 | 3 | 2 | 1 |
| a write, APB2 | 10 to 12 | 6 to 8 | 3 to 4 | 2 | 1 |
| a read, APB1 (SPI2, SPI3) | at most 8 | 3 | 2 | 1 | 1 |
| a write, APB1 | 6 to 8 | 3 to 4 | 2 | 1 | 1 |

The read on APB1 at /2 has no measured frame (SPI2's receive frame at /2, the
gap below); with no idle bus at all the frame would be the wire's 64 cycles,
which bounds the cell at 8.

In words: on APB2 a single frame already costs the core more polled than on
the engines at /32 and slower, and on APB1 at /16 and slower; at the fast
rates a short request - a display command and its few parameters, a register
read - costs the core less in the loop. Through the arbiter the engines pay
its second dispatch besides, which this arithmetic does not count. A request's
length is the program's to know; the choice is its own.

**The client run**, counted in the release listing (the stm32f4 `spi_peer`'s,
SPI2): `answer()`'s turn is the TXE poll that hits - a load, a shift, a
branch - then the answer loaded and stored, seven instructions and two
peripheral accesses a frame; `exchange()`'s is thirteen instructions and four
peripheral accesses (the two flag reads that hit, the DR store and the DR
read), no call in either loop. The vendor's own slave loop (HAL v1.8.5
`HAL_SPI_TransmitReceive`, 8-bit, -Os) alternates TXE and RXNE through its
handle's fields - some forty-five instructions a frame - and calls
`HAL_GetTick()` on every pass. The runs are always inline and the program
places their caller: here the flash, which the ART accelerator serves at zero
wait states.

Measured against the STM32G0B1RE host (eight frames back to back, the peer's
DMA serve and its polled run side by side): exact both ways at every code to
PCLK/4 = 16 MHz on both serves. The top rung, 32 MHz, is outside this client's
specification - DS10693 table 63 gives the slave 22.5 MHz on SPI1..4, and its
note 2 the reason, tv(SO) plus the host's setup inside half a clock - and
there the answer path fails on both serves (the DMA serve still receives every
frame exact, the run loses one); it is a figure, never a fault to fix. As the
client of the G0's `host_burst` (twelve frames at 2 MHz) the exchange run is
exact both ways. Against the same host the rest of the surface is exact at
every code to 16 MHz: `exchange()` over `uint16_t` frames, and `receive()`
with the answer line dark at 7 and 33 frames in both widths - which holds at
32 MHz too, printed: a client that only listens is not bound by its answer
path.

## Bench findings

In these findings x is a transaction's duration over the wire's, so larger is
slower; a *turn* is one round of a polled loop; *wall* is the whole time from
the call to its return; a *rung* is one rate of a ladder of rates; a *slip* is
a stream one bit out of place from some frame on; the *peer* is the far board,
and its *serve* the way it answers.

On the STM32F429I-DISC1, SPI5 at PCLK2 = 90 MHz with the board's gyroscope
(chip select PC1, four wires, mode 3) and its display controller (chip select
PC2, D/CX PD13) on the same three pads. These are the silicon's and the
devices' facts; the polled loop's cost and the engines on this board are in
"Not covered yet".

- **The reset values are the chapter's but one.** CR1 0x0000, CR2 0x0000, SR
  0x0002, CRCPR 0x0007, I2SCFGR 0x0000 - and I2SPR reads **0x0000**, at boot
  and again behind an RCC reset pulse, where 28.5.9 states 0x0002. Printed and
  not judged: one part, one instance.
- **A mode fault needs no pad and no second master**: SSI driven low under
  software management raises MODF, and the silicon has cleared SPE and MSTR
  with it - the host is a client until the sequence is run. **The flag is not
  up on the bus access that follows the store**: it appeared **60 core
  cycles** later, and the clearing sequence's effect landed **46 core cycles**
  after its CR1 write. A peripheral on a half-rate APB answers a beat late,
  and a handler must read the flag rather than assume it from what it just
  wrote.
- **The overrun's sequence is two reads and both are needed**: three frames
  clocked with nothing reading DR leaves SR at 0x43 (OVR, TXE, RXNE); a DR
  read alone leaves OVR standing; the DR read followed by an SR read clears
  it.
- **The device answers.** WHO_AM_I reads **0xD3** at 5625 kHz in mode 3, eight
  times running, where a register the part does not implement reads 0x7E - so
  the byte is the device's and not the line's.
- **The rate ladder against a real device**: exact at 22500 kHz and below; at
  45000 kHz exact in three runs of four and 0xFB, 0xDB in the fourth (the
  device's own datasheet stops at 10 MHz, and what an over-clocked device
  returns is its business).
- **Two of the four modes read it**: mode 3 (the datasheet's) and mode 0, the
  pair with CPOL and CPHA both flipped. What modes 1 and 2 return is printed
  and not judged - 0xD3 and 0xFF here, a timing accident of one specimen.
- **Auto-increment is byte-exact**: five control registers read one at a time
  and the same five in one transaction agree; a register written and read back
  agrees for every pattern; a two-register auto-incremented WRITE lands in
  both.

On the Nucleo-F446RE's SPI1 at 180 MHz with MISO floating, the host's costs:

- **An engined request costs some 3.1 us more than its wire, and ONE
  interrupt.** Measured (`bench_stm32f4` letter d, the data phase alone, no
  command frame, the request on the streams): wall minus the wire's time is
  568 cycles at SCK 22.5 MHz and 556 at 5.625 MHz in 8-bit frames, 572 and 560
  in 16-bit ones, for 16 frames and for 256, the same in three runs, and the
  core is busy 574 to 579 cycles of it - `start()` (the engine's test, the
  refusals' tests, the settings compared, the two pads kept, the two block
  starts and the requests raised in one CR2 store), then one completion
  handler of 138 cycles with the bench's stamps (the receive block's; the
  transmit stream is armed for its errors alone, because every frame the
  receive stream took was clocked out first). A 256-frame request runs at x
  1.03 at 22.5 MHz and 1.00 at 5.625. The guard around the two stores of CR2,
  the requests up and down, is seven instructions a request, counted in the
  release listing and not in these figures; interrupts are masked over five
  each time, one load and one store of the register among them. THE FIGURE
  MOVES WITH THE IMAGE'S LAYOUT, not with the code: the same host code in an
  image laid out otherwise reads 560 to 648 above the wire, its 16-frame
  requests and its 16-bit ones the dearer, and its letter `e` the E of "Which
  engine costs the core less"; the fetch behind the ART is the candidate (not
  traced).
- **The host's own loops against the wire** (letter e, the same SPI1, the
  engineless host, 256 frames, the best of five runs with the console's and
  the tick's handlers live, the worst run printed beside it; three runs of the
  letter). The transmit-only shape: x = 1.21 at SCK 45 MHz (38 cycles a turn
  against a 32-cycle frame; 1.27 and 40 cycles in the image laid out
  otherwise), 1.01 at 22.5, 1.00 at 11.25 and 5.625, and 1.00 to 1.01 in
  16-bit frames at every rate. The receive shape in mode 0: x = 2.26 at 45
  MHz, 1.50 at 22.5, 1.22 at 11.25 and 1.08 at 5.625 in 8-bit frames, 1.50,
  1.22, 1.12 and 1.03 in 16-bit ones; the same loop in the image's other host,
  the engined one, reads 1.95 and 1.63 at 45 and 22.5 MHz, and which of an
  image's two hosts gets which moves with its layout, the loop's instructions
  unchanged (design/benchmark.md's gap on placement). What the receive loop's
  one frame in flight costs at every rate, the letter's `spi.frame` lines, the
  receive frame's HCLK cycles over the wire's from 256 less 16 frames, each
  run with interrupts masked, the same figures to a tenth of a cycle in three
  runs of the letter:

  | over the wire, 180 MHz | /4 | /8 | /16 | /32 | /64 and slower |
  |---|---|---|---|---|---|
  | SPI1 (APB2), mode 0, 8-bit | 32 | 28 | 20 | 4 | 0 |
  | SPI1, mode 0, 16-bit | 28 | 32 | 16 | 8 | 0 |
  | SPI1, mode 1, 8-bit | 32 | 40 | 32 | 40 | 32 to 40 |
  | SPI1, mode 1, 16-bit | 40 | 32 | 40 | 32 | 32 to 40 |
  | SPI2 (APB1), mode 0, 8-bit | 52 | 44 | 28 | 0 | 0 |
  | SPI2, mode 0, 16-bit | 64 | 48 | 36 | 0 | 0 |
  | SPI2, mode 1, 8-bit | 72 | 64 | 68 | 56 | 64 to 72 |
  | SPI2, mode 1, 16-bit | 64 | 68 | 56 | 72 | 56 to 68 |

  The image laid out otherwise reads the same table to a hundredth of a cycle:
  what moved between the two layouts is E and the transmit-only turn, not this
  loop.

  The wire's frame is 8 bits x the division x HCLK/PCLK: 64 cycles at /4 on
  SPI1 in 8-bit frames, four times that on SPI2 in 16-bit ones. In mode 0 RXNE
  rises half a bit before the frame's end (26.3.9), and the turn hides in that
  half bit at the slow rates; in mode 1 the last sampling edge is the frame's
  end, and the turn shows at every rate. At /2, 8-bit frames read at 72 cycles
  on SPI1 against the wire's 32 and 16-bit frames at 96 against 64. The
  figures' alternation by 4 cycles from code to code in mode 1 was not looked
  into: on SPI1 it is two cycles of its APB clock.
- **A short polled request's fixed cost: 199, 256 and 266 cycles** for a
  command byte and 0, 2 and 15 data bytes at 5.625 MHz (wall minus the wire's
  time; D/C and the select on two pads, the data phase in the transmit-only
  shape, each phase's tail waiting for the SCK pad's idle level), and 216, 273
  and 283 over the engined host, the same loops (210, 267 and 278 in the image
  laid out otherwise). 256 frames polled at 45 and 22.5 MHz over the engined
  host run the loop too, with no completion (irq 0), a read and a write alike.
- **The vendor's loop on the same board.** ST's HAL v1.8.5
  `HAL_SPI_TransmitReceive`, its two-lines branch, compiled at -Os with brio's
  crt, clock and console around it on the same pads and BR codes: 256 frames
  at x = 3.02 at 22.5 MHz and 1.32 at 5.625 in 8-bit frames, 1.81 and 1.19 in
  16-bit ones, and 530 and 748 cycles over the wire for a request of one and
  three frames - its loop tests TXE and RXNE independently as figure 311 does,
  and calls `HAL_GetTick()` on every turn for its timeout. brio's receive
  shape at the same rates is x = 1.50 at 22.5 MHz (1.63 in the instance over
  the engined host), under a third of the HAL's distance from the wire, and
  1.08 at 5.625, a quarter of it; a short request costs brio under half the
  HAL's. The HAL's tail waits for BSY alone (`SPI_EndRxTxTransaction`), so in
  modes 0 and 2 its request ends half a bit before the wire does.
- **The listing.** `start()` is 724 bytes over the engined host on SPI1, 732
  over the one on SPI2, and over the engineless host 676 on SPI1 and 684 on
  SPI2, both shapes inlined. The engineless host's has five calls, none in a
  loop and none met by a request that repeats the last one's rate, asks no
  setup and does not stall: the setup's judgement, the rate's change, the
  setup's wait, the release of a refused wait and the stall. The engined
  host's has those five and two more, the owed reset and the engines' path.
  With `SpiEngine::polled` it reaches the loop past one byte test of `engine`;
  no call in either loop or in the tails' wait for the SCK pad (an IDR load, a
  compare, a counter), every field of the Request in a register. The width and
  the null out buffer are tested a frame, in registers, and in the receive
  loop inside the wire's time: the turn runs from the RXNE poll's load to the
  DR store, the DR load between them. The engines' path keeps the two pads
  with inline stores.
- **16-bit frames ride the engines**, a half-word a beat out of the Request's
  bytes low-first, when the engines' element is `uint16_t`: 256 frames at x
  1.02 at 22.5 MHz with one interrupt. A 16-bit request on the engines whose
  buffer is not half-word aligned is refused.
- **The SCK pad's slew class does not decide the answer here.** PCLK2 at 90
  MHz is above ES0206 2.12.4's ceiling at every class, and the driver says so;
  the device nevertheless reads exactly at all four classes, `low` included,
  at SCK 5625 kHz on this board's short traces. One board, one load: printed.
- **THE BIDIRECTIONAL LINE NEEDS THE PAD TURNED ROUND BY HAND.** Measured
  three ways against the gyroscope moved to its own three-wire interface: with
  the MOSI pad left an alternate-function PUSH-PULL output the read comes back
  all ones whatever the device drives - BIDIOE stops the shifter, not the
  pad's output stage; with the pad moved to a plain INPUT it comes back all
  ZEROES, because the peripheral's input is not taken from there; with the pad
  kept in its alternate function but made OPEN DRAIN with a pull-up the
  device's answer arrives exactly (0xD3 then 0x7E, the same two bytes the
  four-wire path reads). The same one-line write moves the device back, and
  the full-duplex bus is intact after it.
- **The display controller's read path is not reachable on this board.** The
  identity command answers 0xFF on every frame - the pull-up on a line nobody
  drove, through the same transaction that had just read the gyroscope, so it
  is the device and not the driver: the board straps the controller's
  interface mode so that its replies leave on a pad the MCU is not wired to.
- **The audio PLL and the word select.** PLLI2S from the same 8 MHz crystal,
  its input divider the MAIN PLL's M (4, so a 2 MHz VCO input), N = 192 over R
  = 5: 76.8 MHz, locked; PLLI2SCFGR refused while it runs. I2SDIV 25 with ODD
  clear puts the arithmetic's 48000 Hz on the word select, and the pad's own
  rising edges counted over 200 ms give **47805 to 47950 Hz** - within a per
  cent, the window's resolution. CHSIDE alternates as the frame does.
- **The master clock output** moves the divisor to 256 x (2 x I2SDIV + ODD):
  I2SDIV 3 gives 50000 Hz by the arithmetic and **49835 to 49840 Hz** measured
  on the word select, with MCK at 256 x that - 12.8 MHz, too fast for a
  polling loop to count, and its pad read high on 1974 to 1977 of 4000
  samples, which is what says it is a clock and not a level.

- **On the STM32F411CE's SPI1 at PCLK2 = 96 MHz, against an ILI9481 panel on a
  breadboard: AT PCLK2/8 THE MOSI PAD'S EDGE IS THE WIRE'S FAULT.** Measured
  with a probe that wrote each frame of a request, the command byte included,
  from the instance's interrupt, not this host's way of running one (the
  second list says what remains to run). At 6 MHz every slew class is
  byte-exact. At 12 MHz with SCK and MOSI at `high` or `very_high` the device
  takes neither the command nor the data (a block written reads back as what
  was there before, a read comes back all ones), and with the pads at `medium`
  or `low` every byte lands. It is the wire and not the driver: slowing the
  MOSI pad alone to `medium`, SCK left at `very_high`, lands every byte too,
  the data pattern makes no difference, and with a logic analyser's probes on
  the lines every case passes at every class, their capacitance slowing the
  edges as the pad setting does. The analyser then said which wire: with its
  probe on SCK alone the case still fails and the clock at the connector is
  clean (eight rising edges a byte, 82 to 84 ns periods, no pulse under 40 ns,
  no extra edge); with its probe on MOSI alone the case passes. MOSI's fast
  edge is the actor and the damage is beyond the connector, in the module's
  traces or the controller's input, where an analyser cannot look. ES0287
  2.11.4 is not involved (it asks for the faster pad at a high APB). The rule
  for a breadboard: at PCLK2/8 keep SCK or MOSI at `medium`, and
  `mosi_speed()` is the lever to pull first: no erratum names the data pad, so
  slowing it costs the errata's table nothing, where `sck_speed()` at `medium`
  lowers the APB ceiling 2.12.4 allows. Measured through the verb: with MOSI
  at `medium` and SCK at `very_high`, every 12 MHz case of the same probe
  passes.

**On the Nucleo-F446RE**, SPI2 at PCLK1 = 45 MHz against an STM32G0B1RE (the
stm32g0 `spi_peer`, firmware 0x0302, on its SPI1). Reads of 16-bit frames and
of the CRC are exact to PCLK1/4 = 11.25 MHz and not at PCLK1/2 = 22.5 MHz on
this cable ("Findings left open" under "Not covered yet"); what the peer
hears, and the 8-bit windows, are exact at PCLK1/2 too:

- **The block**: four instances (SPI1 and SPI4 on APB2, SPI2 and SPI3 on
  APB1), one vector each; the I2S face on SPI1, SPI2 and SPI3 and no extension
  block (table 165, 26.1.3); SPI2's requests on DMA1 stream 4 and stream 3
  channel 0 and on no DMA2 cell. The reset values are the chapter's, I2SPR
  included: 0x0002 as 26.7.9 states, at boot and behind an RCC reset pulse,
  where the F429's SPI5 reads 0x0000. The refusals are the F429's, the even
  polynomial ES0298 2.14.4's.
- **The rates, with the select high**: the eight codes 22500 down to 175 kHz,
  timed with a one-frame loop on the resource, not `SpiHost`'s: a constant
  turn after RXNE of 466 to 468 ns (83 to 84 core cycles: the poll's last
  turn, the DR read, the next write, the restart), visible where it outlasts
  the half bit RXNE leaves (the last sampling edge, 26.3.9), at /2 to /16, and
  hidden by it at /32 and slower, where the frame time is eight bits: 74 ns
  off them at /256. `SpiHost`'s own loop is the `spi.frame` table above.
- **THE MODE FAULT'S CLEARING SEQUENCE, FROM A FRESH FAULT** (ten runs): under
  a mask, the SR read followed by the CR1 write of the value kept clears MODF,
  the first SR read after the write already finds it down, and a write raising
  MSTR, SSI and SPE takes after it; with a CR1 read, a CR2 read or a second SR
  read between the two steps the flag comes down all the same, on the same
  first read. `clear_mode_fault()` clears a fresh fault and answers true.
- **THE MODE FAULT BY A SECOND CHIP**: SSI driven low raises MODF 74 to 76
  core cycles after the store, SPE and MSTR cleared; then with NSS a HARDWARE
  INPUT (SSM clear, PB12 handed to SPI2) the peer pulls the shared select low
  from its own pad (`ss_pulse`) and MODF rises on this host, SPE and MSTR
  cleared by the silicon - 26.3.4's multi-master demotion, measured. The
  overrun's DR-then-SR sequence as on the F429.
- **The peer link**: the command channel at PCLK1/256 = 175.8 kHz, ten of ten;
  the four modes and both bit orders byte-exact both ways, a DORD mismatch an
  exact two-way reversal.
- **THE LADDER TO PCLK1/2 = 22.5 MHz**: eight frames byte-exact both ways at
  every code on the polled host against the peer's DMA serve, thirty-two on
  the ENGINED host (DMA1 streams 4 and 3, one interrupt a transaction), and
  the peer's polled client run to 22.5 MHz too (informational) - with the MOSI
  pad at medium (the pads, below); at high the engined climb slipped at 11.25
  MHz in about one run in six.
- **THE ARBITER OVER A SECOND CHIP**: four transactions queued from one
  dispatch at the command rate - two on the streams, one polled inside
  `start()` and answered in the arbiter's own dispatch, one with a three-frame
  command in the loop before its data block - come back in order, spi_ok, the
  24 bytes read back exact by the peer; six into a three-deep queue answer two
  `spi_rejected`; an idle bus votes for a sleep and a busy one against it; a
  completion swallowed is answered `spi_timeout` at the per-bus limit, the
  arbiter calling `recover()` itself - the next four run to spi_ok on the same
  bus AO. AND A REQUEST NAMING THE ENGINES ON THE ENGINELESS HOST IS REFUSED:
  `start()` answers at once with `spi_rejected`, and the select's own pad
  (PB12, its falling edges counted on EXTI line 12) never falls - once for the
  same request polled.
- **THE ENGINE A REQUEST NAMES** (against the peer, ten runs): one frame read
  and one written on the streams at PCLK1/4 and PCLK1/8, where the loop costs
  the core less - `start()` false, one block, one completion, exact at both
  ends; the refusals of the version's page ("The engines"), the select never
  falling, D/C and CR1 untouched, no edge on SCK; the one busy check, two
  requests under a block in flight refused with their select never falling and
  D/C and CR1 untouched, the block ending `spi_ok` with its one completion;
  the next request exact; a four-frame command before eight data frames at
  PCLK1/256 and a one-frame command before 32 at PCLK1/128, each one block and
  one completion with D/C rising at exactly the command's last edge (64 and 16
  of SCK's edges counted); a three-frame command alone on the streams, D/C
  high at its end.
- **WHEN A REQUEST ENDS THE WIRE HAS ENDED** (no wire but SCK's own pad, SPI2
  and SPI1, ten runs): 1344 requests on each instance - seven ways (polled
  reads of one and eight frames, a polled write, the engines' read, write,
  command alone and command then data), four modes, eight rates, six times
  each, through a select and a null one - every one with the SCK pad at its
  idle level when it ended; the vector's wait as in the table of "When a
  request ends", mode 0's longest vector at every rung at most 8 cycles past
  mode 1's least plus half a bit; a wait staged to run out ends `spi_stalled`,
  the select up, and the next request `spi_ok`.
- **THE COUNT PAST SIXTEEN BITS**: `cmd_len` is a byte and `len` sixteen bits,
  and their sum is taken in thirty-two. One command frame and 65535 data
  frames at PCLK1/8, 65536 frames, end `spi_ok` in 16 777 731 to 16 777 743
  core cycles against the wire's 16 777 216 (93.2 ms), 515 to 527 above it:
  the fixed cost, the ticks landing on it absorbed by the transmit buffer.
  Thirteen runs.
- **THE ROLES INVERT**: `SpiClient::exchange()` on SPI2 as the client of the
  peer's `host_burst`, twelve frames at 2 MHz under a GPIO-held select,
  byte-exact both ways, the run ending complete.
- **ES0298 2.14.5 does not reproduce on this wire**: the host's SCK pad at
  medium (75 MHz of APB ceiling in table 5) reads the peer's stream exact at
  22.5 MHz; at low (25 MHz of ceiling against APB1's 45) it is exact at 2.8
  MHz too - the load is lighter than the table's 30 pF - and at 22.5 MHz the
  low class fails for another reason (DS10693 table 58: 4 MHz of fmax at 50
  pF), its errors not in the last bit.
- **THE PADS ARE CORRECTNESS PARAMETERS ON THESE WIRES**, walked with ten
  bursts a mode at the command rate and with the ladder above: SCK at
  very-high or high is seen twice at the G0's input - 15 bursts of 40 slip in
  every mode at high and the ladder breaks at 351 kHz and faster - and is
  exact at medium and at low (the peer's `host_burst` hosts at SCK medium for
  the same doubled edge: "`SpiClient` against the STM32G0B1RE host" below).
  MOSI's edge slips the far client where the frames run back to back: thirty
  bursts of 32 frames on the DMA host at PCLK1/4 = 11.25 MHz slip in 6 to 13
  of 30 at high and 16 to 23 of 30 at very-high, the same signature (both ends
  wrong from one frame on), and in none of 270 at medium (PCLK1/2, /4 and /8,
  polled and engined host, the peer's DMA serve and its run) nor of 60 at low;
  with MOSI at medium SCK at high holds that rung too (0 of 30). The I/O
  compensation cell (RM0390 8.1) changes nothing: 10 of 30 at high with it on,
  16 of 30 at very-high. With MOSI at high the engined climb slips at that
  rung in 2 runs of 12; at medium it is exact in 12 runs of 12. The far
  client's MISO is the aggressor in modes 1 and 2 (the falling-edge samplers):
  11 of 40 at very-high, 8 and 11 at high, 0 at medium and low - while medium
  costs the ladder's 22.5 MHz rung - which is why the stm32g0 peer answers at
  high in modes 0 and 3 and at medium in 1 and 2: none of 40 slips then, three
  runs.

- **16-BIT FRAMES ON BOTH OF THE HOST'S WAYS** (spi_link's extended exchange):
  thirty-two frames a window, the G0 serving them in half-word beats, a frame
  on the streams one half-word beat. Byte-exact both ways at every code to
  PCLK1/4 from the polled loop, from the half-word streams and against the
  G0's own 16-bit client run; at PCLK1/2 every frame heard exact by the G0 and
  this end's read printed, not exact on this cable. Timed from two windows of
  16 and 48 frames at the same rung (the transaction's fixed cost cancels, a
  pair a tick landed in run again), a frame inside the window takes 999 to
  1000 permille of its sixteen SCK periods on the streams at PCLK1/8, /4 and
  /2. The polled loop's frame is the wire less the hidden half bit plus a turn
  of code whose APB1 accesses the manual gives no time for: 1085 at /8, 1234
  at /4 and 1468 at /2 ("The host's own loops"). The 22.5 MHz rung needed the
  G0's answer line at very-high (its header): at high, more 16-bit windows
  read wrong while every 8-bit one held. Why PCLK1/4 is where the read holds,
  by the answer line's budget: a bit of the G0's answer must cross the wire
  inside one SCK low phase, this end's tw(SCKL) at least division / 2 x
  TPCLK - 1.5 ns (DS10693 table 63), against the G0B1's tv(SO) up to 14 ns
  (DS13560 table 76) and this end's tsu(MI) of 4 ns, the SCK pad's edge at
  medium and the wire both ways besides. At PCLK1/2 that leaves 2.7 ns, at
  PCLK1/4 24.9.
- **THE TRANSMIT-ONLY SHAPES, WITNESSED** (`spare_receive_only`): 33 frames,
  8- and 16-bit, through the polled transmit-only loop and the streams' write
  shape (the receive side discarded), every one heard exact by the G0
  listening with its answer line dark - its receive channel, then its
  `receive()` run at 7 and 33 frames - at every code to 22.5 MHz; odd counts
  both ways, 7 and 33 byte frames, against both of the G0's serves.
- **THE CRC AGAINST A FOREIGN UNIT** (`spare_crc`), this end's unit by hand on
  the resource (`SpiHost`'s Request has no CRC phase), sixteen data frames,
  CRC-8 0x07 and CRC-16 0x1021: at every code to PCLK1/4 TXCRCR is the bitwise
  arithmetic of what went and RXCRCR of what came, the CRC frame read is the
  arithmetic of the G0's stream, CRCERR at neither end - against the G0's
  channels managing the CRC by themselves (RM0444 35.5.14) and against its CRC
  run alike. THE CHECK IS A REAL ONE: this end's unit off and the CRC frame
  sent as data, its last bit flipped, the G0 reports CRCERR (`report_crcerr`)
  in both widths, on both serves, at PCLK1/256 and PCLK1/4, every data frame
  exact; and on its channels at PCLK1/2 the G0's check and every frame it
  heard are clean, and this end's read is not.
- **ES0298 2.14.5's CRC SIGNATURE AT PCLK1/2, at every SCK class**: at 22.5
  MHz the far side holds - TXCRCR the arithmetic, the G0's check clean, every
  data frame heard exact by the G0 - but THIS END'S RECEIVE CRC does not:
  RXCRCR misses the arithmetic in 10 of 10 windows with the SCK pad at medium
  and at high and in 8 or 9 of 10 at very-high, both widths, and with the last
  data frame queued behind the one before, the 8-bit CRC frame itself is read
  wrong (0x04 for 0x4B) where the same frame sent as data reads right. The
  erratum's own words - "the CRCERR flag can be unduly asserted ... if any
  data under checksum, and/or just the CRC pattern is wrongly captured" - with
  two differences measured: the data frames are captured right, and the code
  matters (PCLK1/4 and slower are clean) where the erratum says the
  communication speed has no impact. THE VENDOR'S OWN LOOP READS IT THE SAME
  WAY (ST's HAL v1.8.5 `HAL_SPI_TransmitReceive` with its CRC, below): at
  PCLK1/2 in both widths, at every optimisation level, the call returns
  HAL_ERROR with HAL_SPI_ERROR_CRC in every window - RXCRCR off the
  arithmetic, TXCRCR on it, the G0's check clean, every data frame exact - and
  from PCLK1/4 to PCLK1/256 every level is clean.
- **THE CRCNEXT WINDOW**: one frame in flight, the CRCNEXT store walked away
  from the last data store, the same hazard as the STM32G0's
  (docs/st/spi_v3.md): a store landing from 33 to some 60 core cycles before
  the last data frame's RXNE (as a poll first sees it), a window under half a
  bit wide that widens with the bit, corrupts both calculators and the far
  check (TXCRCR 0x0D where the arithmetic is 0xDA, RXCRCR 0x00, the STM32G0's
  signature to the byte); a store before it is clean. A STORE AFTER THE FRAME
  HAS ENDED IS NOT ACTED ON IN ITS SLOT: CRCNEXT stays set, no RXNE comes for
  a CRC frame, this end's accumulators keep the data's CRC - and the G0 client
  takes one more frame only when this end gives up waiting (its run time is
  this end's wait), sums it into its RXCRCR and reports CRCERR; and at 8-bit
  PCLK1/2 no RXNE comes for it at nearly any point of the walk. That region is
  the one RM0390 26.4.2's rule ("The CRCNEXT bit must be set before the end of
  the last data frame transaction") excludes; the window before the end is
  what it does not, and ES0298 lists nothing. So a program queues the last
  data frame behind the one before it - the second-to-last into the idle
  shifter, the last on its TXE, CRCNEXT the store after - and the bit lands a
  frame before the window at every code.
- **The vendor's loop on the CRC.** ST's HAL v1.8.5 `HAL_SPI_Init` and
  `HAL_SPI_TransmitReceive` with its CRC, compiled from the pinned archive at
  every optimisation level (-O0, -O1, -O2, -O3, -Os, -Og) into a scratch
  program with brio's crt, clock and console around it, hosting on SPI2
  against the G0's client: sixteen data frames a window, six windows a cell,
  every code PCLK1/2 to PCLK1/256 in both widths. Its loop keeps one frame in
  flight and sets CRCNEXT by a read-modify-write of CR1 after the last DR
  store and the handle's bookkeeping, which at this core's speed lands before
  the window at PCLK1/4 and slower: every level is clean there. At PCLK1/2
  every level reads 2.14.5's signature (above), and the -O0 build, in 8-bit
  frames, gets no RXNE for a CRC frame the G0 receives and rejects as promptly
  as in a clean window: the call returns HAL_TIMEOUT with HAL_SPI_ERROR_CRC
  and CRCERR stands at both ends. No unmodified build lands in the window on
  this board; the same sequence with its CRCNEXT moved to the store right
  after the DR store, then walked away from it a loop turn at a time, is clean
  before the window, corrupts both calculators inside it (HAL_ERROR,
  HAL_SPI_ERROR_CRC) and times out past it, at the same distances - so the
  window is the silicon's, reproduced inside the vendor's own sequence, and
  nothing else in that sequence bears on it.

- **A CLIENT WITH NO SELECT PAD, AND THE SELECT AS THE BLOCK'S OUTPUT**:
  `SpiClient` over pads whose `nss` is empty, `SpiNss::software`, is deaf with
  SSI high - the G0's twelve-frame `host_burst` at 2 MHz clocked, nothing
  arrived, the run ended `stalled` on its budget and none of the twelve frames
  the far host read was an answer (the first 0xFF) - and, selected by
  `select(true)` once the program has seen the far select fall on PB12 (a
  plain input), byte-exact both ways from the first frame, the run `complete`
  on its count. SSOE (26.3.5): the pad reads high before SPE, LOW as soon as
  SPE rises with no frame written, low through eight frames at PCLK1/64 and
  high again once SPE is cleared - and that window frames the G0 peer's
  exchange byte-exact both ways.
- **THE STALL A SECOND CHIP MAKES** : a 2048-frame polled request at PCLK1/256
  (93.2 ms of wire) with this host's NSS a hardware INPUT - SSM and SSI
  cleared under the host's configuration - and the G0 pulling the shared
  select low some 36 ms in (`ss_pulse`): MODF clears SPE and MSTR, the RXNE
  the loop waits for never comes, and the request ends `spi_stalled` when its
  one budget (2050 frames of 8192 core cycles, 16.8 million polls) runs out,
  at 1.49 s, 16 cycles a poll, the core and every other active object held
  that long, with the peripheral reset and reconfigured (SPE, MSTR and SSM
  back). ERRIE's vector runs ONCE on that fault, SR 0x22 (MODF, TXE standing
  beside it). The request is full duplex on purpose: on a transmit-only one
  OVR would come first, since nothing reads the receive buffer.
- **The next request after a stall or a transfer error** (fifteen runs;
  `recover()` called only where named). The peer's window is commanded first,
  and the engined host is then not initialized again, so the request judged is
  the first the host has seen since the failure and a frame left behind is a
  window out of place at both ends. A stall is staged with SPE taken down
  under the host, on each path: a polled write and a polled read of nine
  frames and the command phase of a request naming the engines, one frame at
  PCLK1/8, which runs in the loop. Each ends `spi_stalled` with the select
  reading high, the next window, 32 frames at PCLK1/32 (PCLK1/8 after the
  command phase), polled or on the streams, exact at both ends. The wall in
  `start()` is the budget at 180 MHz: 11264 polls at PCLK1/32 (1024 core
  cycles a frame), 1.01 ms for the nine-frame write and for the read, 16
  cycles a poll on APB1, and 768 polls for the command phase at PCLK1/8, 75
  us, 18 cycles a poll; a poll's turn moves with the image's layout.
  `recover()` over a frame standing with SPE down measures 934 cycles in
  twelve of the fifteen runs and 1083 or 1091 in three (5 to 6 us).
- **The order is on the pad**. This block drives SCK only while SPE is set:
  with the pad's pull-down on in mode 3 it falls when SPE falls and rises on
  the enable, and with no pull it held its level through the reset and no edge
  came within 1 ms on these wires. With that pull-down in mode 3, as a bus
  with a pull on the wire would be, SCK's edges counted through EXTI by where
  the select's output latch stands are none with it low and one with it high
  in `start()`, on both stall paths. With the reset ahead of the release the
  same count finds that edge with the select low.
- **A transfer error, staged and survived**: a buffer at 0x3000 0000, in
  RM0390 2.2.2's reserved 0x2003 0000 to 0x3FFF FFFF, gives a bus error and no
  fault of the core. A transmit buffer there stops the stream on its first
  beat, no frame clocked; a receive buffer there stops the receive stream on
  the first frame back, and a frame stands in the receive buffer behind it
  every run. `dma_isr()` answers true once, in some 650 cycles on the transmit
  stream and 683 on the receive, `status()` is `spi_dma_fault` and the select
  the request named is high. The next window, polled or on the streams, is
  exact at both ends with no `recover()`; with the reset taken out, the frame
  standing is read in front of a window on the streams, all 32 frames out of
  place.
- **Queued behind a failure, through the arbiter**: two requests posted from
  one dispatch, the first bound to fail, the second holding the peer's window.
  The replies come in order, `spi_stalled` then `spi_ok` and `spi_dma_fault`
  then `spi_ok`, the second's window exact at both ends, polled and on the
  streams.
- **The clock gate closed under the host**: the reset's limit. A polled write
  stalls in 1014 us, the next in 1014 us, `recover()` answers false; the gate
  opened and `recover()` called, it answers true and the next window is exact.
  With the gate opened and no `recover()`, CR1 reads 0x0000 (the pulse reached
  the block through the closed gate), one more request stalls in 1015 us and
  its own reset is the way back, the next window exact.
- **A CLIENT ON TXEIE, AND ERRIE ON A CLIENT THAT READS NOTHING**: enabling
  TXEIE with the buffer empty and the select high runs the vector at once, and
  that first entry is the preload; then one entry per frame, twelve for twelve
  answers, read byte-exact by the G0 host from the first frame while the main
  loop reading RXNE heard every frame exact. A client that reads nothing
  raises OVR at the end of its second frame and ERRIE's vector sees it once
  (SR 0x43) - `isr()` consumes nothing, so the flag stands until its clearing
  sequence.
- **A HANDLER LONGER THAN A FRAME IS A GAP ON THE BUS** (ten windows a run,
  ten runs and every figure the same in each): a TIM7 update handler holding
  the core 350 cycles of its own (374 to 429 with its entry, its exit and the
  rest of its body) every 5 us, beside the polled receive loop at PCLK1/8 -
  256 cycles a frame, 64 frames, the console drained before the twenty
  windows. With no handler a window takes 19415 to 19463 cycles; with it,
  about 32 runs landing in each, every window is exact both ways, `spi_ok`,
  the far client's count right and OVR never standing, in 28669 to 29373
  cycles: 9206 to 9958 longer. That handler is the only interrupt the loop
  meets there but the tick: the host arms none of the block's.
- **A DISPATCH ABOVE THE ARBITER IS A GAP ON THE BUS TOO**
  (`test_stm32f4_rubato_link` under the preemptive kernel, against the
  STM32G0B1RE's `spi_peer`, eighteen runs of its letter `p`): the polled loop
  runs inside the arbiter's dispatch and an object of the highest priority
  preempts it every 97 to 389 us for 300 cycles, longer than a frame at /8 and
  faster, or for 3000, longer than one at /64 and faster. Every rung from
  PCLK1/256 to PCLK1/2, eight frames in each of the seven passes - 1008 rungs
  in all - is exact both ways: zero lost frames, against the bound of zero.
  The engines, a two-frame request on them included, hold the same way.

**`SpiClient` against the STM32G0B1RE host** (the stm32f4 `spi_peer` on this
board, firmware 0x0402): a dark client that drives MISO only inside an answer
window; every window ONE CALL of the run - `answer()` for the protocol's
answer windows, `exchange()` (or the DMA1 serve, its default) for an
exchange - the four transfer modes and both bit orders byte-exact both ways,
four arbitrated transactions in one select window read back exact. ES0298
2.14.6's BSY is never looked at - the NSS pad is the window. THE ANSWER LINE'S
SLEW CLASS IS A CORRECTNESS PARAMETER here too, walked against the host's slip
statistics: 12 of 40 slip at `very_high`, 7 at `high` and 12 at `medium` (the
falling-edge modes), 0 at `low`, the class the app keeps - and the ladder is
exact to 16 MHz at low ("The client run"). AS THE BUS HOST (`host_burst`,
twelve frames at PCLK1/32 = 1.406 MHz to the G0's client) the peer drives MOSI
at very-high and SCK at MEDIUM: at very-high the G0's client sees an SCK edge
twice and its stream slips one bit, both ends wrong from that frame on (the
bursts wrong in 5 runs of 5, the single line's in 3 of 3), at high in 1 run of
3, and at medium both are exact in 10 runs of 10 each. Medium stays inside
ES0298 2.14.5's table 5 for APB1's 45 MHz (75 MHz of APB), and DS10693 table
58's 25 MHz at 50 pF for medium is above the fastest burst this instance can
clock (PCLK1/2 = 22.5 MHz). THE SELECT WIRE RUNS APART FROM SCK AND MOSI. The
peer holds PB12 low from GPIO for the whole burst, and a select run in the
bundle beside the burst's lines picks up their edges: the G0's select pad sees
4 to 19 edges a burst where 2 are sent (an EXTI line on the pad, both edges;
its pull-up changes nothing - the line is driven, and coupled), and a client
that takes NSS from the pad is deselected mid-frame and its bit count starts
again - a frame lost or a bit slipped, both ends wrong from one frame on, in
65 to 79 bursts of 100, whatever its direction - while a client under SSM,
which reads the pad only to see the select fall, is exact through the same
glitches. With the select routed apart, SCK and MOSI moved together through
the debug port at every class and both select levels raise no edge on the G0's
pad in 19200 steps, and the bursts above count exactly 2. A larger division
keeps the same edges: the rate is not the remedy. THE EXTENDED EXCHANGE FROM
THAT SIDE (every code to 16 MHz, and 32 MHz beside them): the peer's streams
in half-word beats and its 16-bit `exchange()` run exact both ways, the
answers at 32 MHz all wrong while every frame is heard (the 8-bit signature);
its receive stream (33 frames) and its `receive()` run (7 and 33) hearing
every frame of the G0's transmit-only shapes in both widths, to 32 MHz; the
CRC through 26.4.2's "CRC transfer managed by DMA" (both streams counting the
data frames, the CRC frame read from DR) and through the peer's CRC run both
clean in both widths - and THIS UNIT CATCHES A CORRUPTED WORD: the G0's CRC
frame sent as data with its last bit flipped raises CRCERR here
(`report_crcerr`) on both serves, both widths, at PCLK/256 and PCLK/4, every
data frame exact.

On the STM32F411CE, SPI1 on PB3, PB4 and PB5 with nothing on the pads (the
MISO pad's pull-up reads every frame 0xFF, so the frames a block stored are
the 0xFF bytes from its start), 4096-frame requests on DMA2 streams 3 and 2
beside copy engines on streams 0, 1, 4 and 6, three runs:

- **A receive stream starves at PCLK2/2 beside copies, at either level.** With
  two copies at `very_high` on streams 0 and 1 - the same level as the receive
  stream on lower numbers, so they win every tie - 11 requests of 30 lost
  frames (up to 12 of 4096); with four copies at `low` - below the receive
  stream - 3 of 30 lost one frame, the arbitration's latency alone; four
  copies at `very_high`, two of them above the receive stream's number, lost
  none; at /8, one request of 30 lost a frame beside two copies at
  `very_high`. With no copy, every request stored every frame.
- **A block that lost a frame never completes unless the instance's vector
  ends it**: with the block's error interrupt unarmed, each of those requests
  stood 50 ms past its bound with OVR set and no completion, and only
  `recover()` freed the host. So the host arms ERRIE for each block on the
  engines.

**The select's setup is a wait on the clock itself** (`test_stm32f4_wait` on
the STM32F411CE, SPI1 at 100 MHz, twenty runs, no failure). Under a crystal's
fall staged inside a setup of 250 us, from 100 MHz through the PLL and from
the crystal's 25 MHz undivided, both to the HSI's 16 MHz, the select stood low
340 to 348 us before SCK's first rise, and after the fall the wait ran again
in full: 4168 to 4216 core cycles, where 250 us at 16 MHz are 4000 (letter a).
With SysTick stopped `start()` answered `spi_rejected` inside the call, the
select never fell, SCK never rose and the receive buffer kept its bytes; the
same request with SysTick running ended `spi_ok`

## Not covered yet

The driver's own gaps are on the version's page
([../st/spi_v2.md](../st/spi_v2.md), "Not covered yet"). This family's:

**Driver gaps:**

- **The waits of the resource's `disable()`** are 9 363 turns for each of an
  SPI's two (`frame_spins`) and 121 472 for each of an I2S's (`slot_spins`),
  the latter for a kernel clock no slower than a PLL's or the HSI's: an
  I2S_CKIN input, or the F446's HSE, below that is the caller's to wait out.

**Implemented but not bench-verified** (each with what would measure it):

- **The version's suite, on any STM32F4.** It has run on the block's model
  alone. Four jumpers from SPI3, the host, to SPI2 would run it on the
  STM32F446RE and on the STM32F411CE (`test_st_spi_v2.cpp` names the pads, all
  at `medium`); on the second it reaches the extension blocks too.
- **An I2S beyond a master transmitter on the STM32F429I-DISC1**: reception,
  the slave modes, the extension blocks and the DMA. The suite's letters `p`,
  `r`, `u` and `y` judge them.
- **An I2S at the family's top clocks.** The erratum's I2S row stops at 42 MHz
  of APB, below every APB of the bench boards at their full rate, so a master
  receiver's last bit is promised at none of them. The suite, whose hosts sit at
  45 and 50 MHz against 35 at `medium`, counts the half-words that have that bit
  wrong and judges the others: its runs would say how many do.
- **Contention inside DMA1.** The suite's blocks have all four streams on DMA1
  and the copies its letter `x` runs beside them are DMA2's, the one controller
  that copies memory (RM0090 10.3.6): the two share the bus matrix and the SRAM
  and not an arbiter. A second peripheral's requests on DMA1's lower streams, a
  timer's, would measure it.
- **The I2S clock sources other than the audio PLL's R output**: the I2S_CKIN
  pad has no clock on it, and the F446's four-way selector is not driven
  beyond that one.
- The default classes of the pads at a far client's end. Whether a client on
  jumper wires hears SPI1 at `high` needs a partner board with an SPI peer.
- The select's setup refused after the select fell: no letter stages it, and
  on this family nothing reaches it ("Bench findings", the setup's wait, has
  what ran).
- The setup under a crystal's fall to a FASTER clock: a board whose crystal,
  undivided, is below the HSI's 16 MHz would measure it (the STM32F446RE's 8
  MHz, letter a of `test_stm32f4_wait`); both falls of the STM32F411CE are to
  a slower one.
- `error_isr()` ending a block that lost a frame to other copies: the stage is
  the finding above, two copies at `very_high` on DMA2's streams 0 and 1
  beside SPI1 at /2, and was run with the error interrupt unarmed. The suite's
  letter `x` judges the ending with the receive stream's request held back.
- The instances other than SPI5, SPI2 and SPI1 (SPI3, SPI4, SPI6 - compiled on
  every header that has them, none driven): a wire between two of them, or a
  device on one; SPI3 is the host of the version's suite. SPI1 is driven on the STM32F411CE against a display and a
  touch controller (the finding above).
- The DCS link's commands and pixel rows over the transmit-only shape against
  a panel: the STM32F411CE's display (the breadboard finding) wants a run of
  its probe over this host.
- The ceiling across a clock round. The suite's letters `m` and `s`, and its
  program on the PC, judge the host's three verbs at rates they are told. The clock's own forced path - the clock
  security system's fall, `follow_failure()` over the pack, its `failed`
  answer - is read, not run, and it lands on the HSI's 16 MHz, where the clamp
  is reached only by a host brought up at a rate whose APB is below 16 MHz; an
  HSE that can be stopped under a running pack would measure it. A transfer
  timed against the partner at every rate of a pack would measure the rest of
  `commit()` (the wire's-end ratio at each rate) and the select's setup wait
  at each rate.
- The wait for the wire's end in modes 2 and 3 is measured; its cost in the
  vector is measured in modes 0 and 1 alone, mode 2 waiting the same half bit
  for the opposite level. A run of the vector's ruler over modes 2 and 3 would
  measure it.
- E and F on an APB1 instance: `bench_stm32f4` measures them on SPI1 alone, so
  the APB1 rows of "Which engine costs the core less" use SPI1's E - F (a
  vector some 35 cycles longer on SPI2 moves none of their cells). The same
  two requests over SPI2 would measure them.
- The receive loop's frame in modes 2 and 3, and on SPI2 at /2:
  `bench_stm32f4`'s `spi.frame` lines run modes 0 and 1 at /4 to /256, so the
  header's CPHA = 0 and CPHA = 1 figures extrapolate from one mode each; the
  same lines over the other two would measure them.
- `SpiHost` on the STM32F429I-DISC1, against the two soldered devices on SPI5:
  nothing above states the polled loop's cost there, nor the arbiter, the
  engines or 16-bit frames. A program over them would measure it.
- A request on the engines on the STM32F411CE's breadboard panel at 12 MHz as
  this host runs it - the command byte in the loop inside `start()`, the data
  block on the streams: the pad finding above was measured with every frame
  written from the instance's interrupt. A run of the probe over this host
  would measure it.

Findings left open, with what would settle them:
- This cable's read-back at PCLK1/2 = 22.5 MHz is not exact. With this end
  hosting the G0's client on SPI2, 16-bit frames read wrong at that rate from
  the polled loop and the streams alike: 5 of 64 bytes in a window of 32
  frames from the polled loop, in bit 2 of a frame (0x80 for 0x84), and 12
  from the streams, in bit 15 (0x65 for 0xE5), in every run, while the G0
  hears every frame exact. 8-bit windows hold there, though the CRC frame
  after them does not. It does not follow this host's code: the two ways are
  different loops and PCLK1/4 and slower are exact. The cause is not
  established. The answer line's budget above leaves 2.7 ns at that rate for
  the pad and the wire, and a walk of this end's SCK and MOSI classes and of
  the peer's MISO class in 16-bit frames, or a printed board's short traces,
  would say which edge it is.
