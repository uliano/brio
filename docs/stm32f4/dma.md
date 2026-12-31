# DMA (STM32F4)

The STM32F4's two DMA controllers are version 2 of ST's DMA controller. The
driver and its document are the version's: **read
[../st/dma_v2.md](../st/dma_v2.md) first**, for the engines, the examples and
the rules of calling. This page holds what the STM32F4 decides around the block
- which controller copies memory, the interrupt lines, the clock, and above all
which peripheral reaches which stream - and what was measured on its parts.

A program includes `stm32f4/dma.hpp` and writes `Dma<n>`, `DmaStream<n, s>`,
`DmaTxEngine`, `DmaRxEngine` and `DmaCopyEngine`. An engine takes the
controller, the stream and the channel its peripheral's request is wired to;
the peripheral's driver checks them against the part's table when the program
compiles.

What decides correctness on this family, beside the version's rules:

- **An address no DMA access reaches ends a block with a transfer error.** The
  core-coupled memory at 0x1000 0000 is one: it is on the CPU's own bus (RM0090
  2.3.1), and on the parts without it nothing is mapped there.
- **Three copies ranked above a receive ring on the same controller starve
  it** ("Bench findings" below). A copy arms at `low` by default; a program
  that raises it decides that.
- **On the STM32F411, a GPIO, QUADSPI or FSMC register that DMA2 writes goes on
  the memory port** ("Errata" below).

## Documents of record

RM0090 Rev 22 ch. 10, and its twins RM0390 Rev 6, RM0383 Rev 4, RM0386 Rev 6
and RM0368 Rev 5 ch. 9: one block, five manuals. What differs between them is
the request mapping: RM0090's tables 43 and 44, RM0390's 28 and 29, RM0383's 27
and 28, RM0386's 29 and 30 (F469/F479), RM0368's 28 and 29 (F401). Errata
sheets: ES0206 Rev 24, ES0298 Rev 8, ES0287 Rev 6.

Code: `stm32f4/dma.hpp`, the family's table of facts and the names;
`stm32f4/device_tables.hpp`, the presence of each part's controllers and the
request cells (read off the device header, with the facts no header carries
keyed on the device-select define); `stm32f4/dma_engine.hpp`, the words a
driver with engine parameters needs without the controller. Family fixture:
`test/family_stm32f4/dma.cpp` and `dma_owner.cpp`, and the units that must not
compile (`neg/dma*.cpp`), under `brio check stm32f4`. Test suite: the
version's, `test_st_dma_v2`, built for the four bench boards;
`test_stm32f4_serial` letter `g` for a receive ring against copies on its own
controller.

## The controllers

| | DMA1 | DMA2 |
|---|---|---|
| streams | 8 | 8 |
| memory to memory | no | yes |
| interrupt lines | `DMA1_Stream0_IRQn` to `DMA1_Stream7_IRQn` | `DMA2_Stream0_IRQn` to `DMA2_Stream7_IRQn` |

- **Every part has both**, and every stream a line of its own (RM0090 table
  61), shared with nothing.
- **Only DMA2 can move memory to memory, and no register says so.** DMA1's
  peripheral port is not connected to the bus matrix (figures 33 and 34, note 1
  under each), and that port is the source of such a block. `DmaCopyEngine` on
  DMA1 does not compile, and `DmaStream<1, s>` refuses the mode.
- **The clock.** DMA1EN and DMA2EN are in RCC_AHB1ENR. An engine's `arm()` and
  a stream's configuring verbs open the gate; `Dma<n>::bus_clock(false)` closes
  it.
- **The two controllers meet only in the bus matrix**, whose arbitration "uses
  a round-robin algorithm" (RM0090 2.1.10).

## Which peripheral reaches which stream

**The request mapping is a fixed wiring per part class, and no device header
carries it.** So it is in the reserve, keyed on the device-select define, for
the part classes whose manual was read: the F405 class with the F42x/F43x, the
F446, the F411 and the F469/F479. A part outside them has no table, and a
transport's engine on it does not compile.

**The tables really do differ.** USART1, USART2, USART3, UART4, UART5 and
USART6 sit on the same cells in RM0090 and RM0390; RM0383 adds a second
receive cell for USART2 (DMA1 stream 7, channel 6) that no other manual
shows, and RM0090's channel 5 rows for UART7 and UART8 are marked
"available on STM32F42xxx and STM32F43xxx only". An instance the part does
not bond has no cells whatever its class's table says about the number.

A stream has one owner in the whole image, whichever channel it listens to
([../st/dma_v2.md](../st/dma_v2.md), "One owner a stream"): USART1's transmit
(DMA2 stream 7, channel 4) and QUADSPI (stream 7, channel 3) are two owners of
one stream, and the second does not compile.

**What the map leaves to choose is the cell, and with it the instance**: each
request is wired to one to three (stream, cell) pairs, so two requests
whose every cell lies on one stream exclude each other, and only another
instance separates them. The choices that forces, read off RM0090 tables
43 and 44 (the F405 class without the rows of their note 1, the F42x/F43x
with them), RM0390 tables 28 and 29 (F446), RM0383 tables 27 and 28
(F411), RM0368 tables 28 and 29 (F401) and RM0386 tables 29 and 30
(F469/F479). A pair where one request has a second cell is not listed, the
cell separating them, and neither is a timer's request: a stream bound to
one timer also excludes what shares it (TIM6_UP against USART3's receive on
DMA1 S1; TIM4_UP against USART2's transmit and DAC channel 2 on DMA1 S6, in
the manuals above), and no driver here takes an engine for a timer:

| parts | stream | on DMA, this ... | ... forbids |
|---|---|---|---|
| F405 class, F42x/F43x, F446, F469/F479 | DMA1 S5 | DAC channel 1 | USART2's receive (on the F446, FMPI2C1's transmit too) |
| F405 class, F42x/F43x, F446, F469/F479 | DMA1 S6 | DAC channel 2 | USART2's transmit (F42x/F43x, F469/F479: UART8's receive too; F446: SPDIFRX's control flow) |
| F405 class, F42x/F43x, F446, F469/F479 | DMA1 S4 | SPI2's transmit | I2C3's transmit and UART4's transmit |
| every part with I2C2 and UART5 | DMA1 S7 | I2C2's transmit | UART5's transmit |
| F405 class, F42x/F43x, F469/F479 | DMA1 S2 | I2C3's receive | UART4's receive |
| F446 | DMA1 S2 | FMPI2C1's receive | UART4's receive |
| F42x/F43x, F469/F479 | DMA1 S0, S1, S3, S6 | UART8's transmit; UART7's transmit; UART7's receive; UART8's receive | UART5's receive; USART3's receive; SPI2's receive; USART2's transmit |
| F446, F469/F479 | DMA2 S7 | QUADSPI | USART1's transmit (USART6's has S6 and S7) |
| F446 | DMA1 S1 | SPDIFRX's data | USART3's receive |
| F437, F439, F479 | DMA2 S5, S6, S7 | CRYP's output; CRYP's input; HASH's input | SPI6's transmit; SPI6's receive; USART1's transmit |
| F415, F417 | DMA2 S7 | HASH's input | USART1's transmit |

The SPDIFRX, CRYP and HASH rows are silicon no driver here takes an
engine for. Counted over the uses most programs combine - a console UART
with both engines, an SPI host's two, one converter stream, one DAC
stream, one timer-paced stream, a second UART with both engines and an
I2C host's transmit - every class with a manual on the desk places them
all at once (sixteen streams and the second cells most of these requests
have leave room). The F410, F412 and F413/F423 are unread. The one pair no
choice separates is the F479's QUADSPI and HASH's input, both wired to
DMA2's stream 7 alone (RM0386 table 30).

**The level each transport arms at.** The `Uart`'s receive ring at
`UartOptions::rx_priority`, `very_high` by default, and its transmit at `high`
([usart.md](usart.md)); the SPI host's receive at `very_high` and transmit at
`high` ([spi.md](spi.md)); the I2C and FMPI2C hosts' two at `high`, their bus
stretching SCL rather than overrun, a read's last byte apart, which stretches
nothing ([i2c.md](i2c.md), [fmpi2c.md](fmpi2c.md)). A DAC stream is the one a
program ranks itself: an underrun stops the DAC's transfers until both ends are
initialized again (RM0090 14.3.7), so it does not only slow
([dac.md](dac.md)).

## Errata

**ES0287 2.2.11, the F411's alone**: DMA2 managing concurrent AHB and APB2
requests can perform a transfer over its peripheral port several times,
corrupting what a QUADSPI, an FSMC or a GPIO register receives. The
workaround is to put such a destination on the memory port instead. A program
can express that - `direction` names which side is the source and the two
ends are separate fields of `DmaTransfer` - and the driver cannot choose it:
only the program knows what its addresses are.

**ES0206 2.2.7 and ES0298 2.2.7**, the delay after a clock enable, reaches every
peripheral and is answered in `stm32f4/clock.hpp`, which reads the enable
register back. ES0206 and ES0298 have no section on the DMA; their items with
"DMA" in the title are the DAC's.

## Bench findings

Measured with the family's own driver, whose engines the version's carries; no
figure here comes from the version's suite, which no board has run. Unless a
finding names its part, the figures are the STM32F429ZI's at 180
MHz (over-drive) and the STM32F469NI's, whose console engines sit on DMA1
(USART3: stream 3 out, stream 1 in, channel 4 both - RM0386 table 29); neither
has run the receive engine's circular shape. The engines' costs are
`bench_stm32f4`'s letter d on the STM32F446RE at 180 MHz.

**A block start is one read and four stores, 37 cycles.** One
`DmaTxEngine::start()` on an idle stream, timed on the DWT with its read
included: 37 cycles - about twenty instructions inlined into the caller,
SxCR read once, then the flag clear, SxM0AR, SxNDTR and EN, and a fifth
store only when the block's beat or increment differs from the last.
Built from a validated transfer, aborted and reconfigured field by field,
the same start took 647. What that bought where it is spent, measured in
the same letter:

| | the block start rebuilt (647 cycles) | two moments (37 cycles) |
|---|---|---|
| an engined SPI request, wall minus its wire (SCK 22.5 MHz) | 2472 cycles, 2 interrupts | 652 to 664 cycles, 1 interrupt |
| a 16-byte copy, start to completion | 1040 cycles | 86 cycles |
| a transport's masked window | the whole start | the run-time `claim()`: twelve instructions |

The SPI's numbers are spi.md's, the masked window usart.md's. The copy's
row was timed with a bare poll of the completion; the letter's poll
carries a call and a ruler read a turn, and reads 135 cycles for the same
copy.

**The DMA copies memory slower than the core, and frees it.** Word beats
with sixteen-byte bursts at both ports, SRAM to SRAM: 0.87 cycles a byte
at the margin (4096 bytes in 3694 cycles) and a fixed 122 cycles a block,
start to completion, the poll's turn included (a call and a ruler read
each); a fill, its source the caller's cell read single, 1.22 cycles a
byte and 116 fixed. The runtime's memcpy moves the same 4096 bytes in 2878
and memset in 1541 (`bench_stm32f4` letter m).
Against one beat a cycle of the DMA's clock - four bytes a cycle - the
copy runs at 3.6 x: both ports serve one SRAM, so every word is a read
and a write on the same slave, two cycles at best, and the FIFO's
bursts are the rest (the throughput ladder below says the same at 2048
bytes). What the engine buys is the core's time and not the block's.

**A timer-paced stream holds its pace to the tick.** TIM1's update at 1 MHz
moving the timer's own counter (through TIMx_DMAR, the burst base on CNT)
into 256 words: every word reads 3 ticks of 180 MHz after its update - no
spread at all, one interrupt for the block, 186 busy cycles while the core
idled through its 256 us.

**The enable does not read back in the load that follows its store.** This
is the finding that shaped a verb. A store into SxNDTR is visible to the
very next load - zero stale reads, measured - but the EN bit is not: the
load right after the store reads 0 and the one after it reads 1, so a
read-back taken at once reports a running stream as one that refused to
start - and on the STM32F446 that load WEDGES the stream (below).
`DmaStream::enable()` therefore stores EN and reads nothing back.

**A memory-to-memory block is over in microseconds**: 256 bytes take about
1.4 us at 180 MHz, less than the time a print takes to reach the wire, so a
later look at `enabled()` can find the block already done.

**The throughput ladder**, on the STM32F446RE: 2048 bytes SRAM to SRAM,
both ports at the same width and the same burst, threshold full, each
rung timed from the enable to the completion the poll saw (one turn of
it included), every rung run before any is printed:

| beat | single | INCR4 | INCR8 |
|------|--------|-------|-------|
| byte | 8659..8678 cycles (0.23 B/cycle) | 6085 (0.33) | 5315 (0.38) |
| half-word | 4545 (0.45) | 3247 (0.63) | 2863..2873 (0.71) |
| word | 2499 (0.81) | 1839 (1.11) | refused by table 49 |

**The width is worth more than the burst, and both are worth having.** A
word beat moves four bytes for the two bus accesses a byte beat pays for -
3.3x - and bursting both ports on top of that buys another 1.3 to 1.6x.
The fastest legal configuration on this silicon moves 2048 bytes in 1839
core cycles, a byte and a tenth per cycle; the slowest legal one takes
4.7 times as long for the same block.

**All forty-eight cells of table 49 answer as the table says**: twelve
single-burst cells plus eleven bursting ones are accepted (seven at the
byte width, three at the half-word, one at the word), the other twenty-five
are refused before the enable, and every accepted one moves its block
byte-exact with no FIFO error.

**Priority arbitration, measured** on the STM32F446RE, every race run
before any is printed: a 512-byte memory-to-memory block takes 2235
cycles with the controller to itself (2321 at 100 MHz on the STM32F411 -
the DMA's clock is HCLK). Two of them started a few cycles apart finish
in 2367 and 4217 cycles when stream 3 is `very_high` and stream 0 `low` -
and the order follows the PRIORITY and not the stream index, because
reversing the two reverses the result (2279 against 4253; on the
STM32F411 2726 against 4312 and 4299 against 3059). So the loser pays 1.9x
for the company - what sharing two AHB ports costs - and what the winner
pays is within the measurement (2367 and 2279 against 2235 alone, the
second figure for the stream enabled first).

**A load of SxCR in the cycles after the EN store WEDGES the stream - on
the STM32F446 and the STM32F411, every other time.** A memory-to-memory block enabled and
then asked at once whether EN took (a read of SxCR in the instruction
after the store) stops sixteen bytes in on every second block: the FIFO
full, nothing drains, EN standing, no flag, and it stays so until the
controller is reset through the RCC - `abort()` cannot bring EN down.
The same block with the store left alone completes, back to back, as many
times as asked; a read of LISR at once is harmless; ST's library, which
never reads back, never sees it. It looked like a property of the second
block (twenty variants of register sequence, memory, width, stream, clock
and reset all "hung"), until a program built on that library alone ran
the blocks back to back on the same board and the one difference left
was the read-back. The STM32F429 takes the read-back without harm. On the
STM32F411 a `low` stream enabled right after a `very_high` one on the same
controller stalled the same way, FIFO full and EN standing, while its enable
read back; with `enable()` as it stands both streams of that pair finish on the
STM32F446RE. No errata sheet has an item. `enable()` therefore stores
EN and reads nothing back - the one refusal the silicon could make at
that point, 10.3.18's burst against the threshold, is `configure()`'s
before the store - and a program that wants to know whether a stream is
running asks later, as a handler or a poll would anyway. `Dma<n>::init()`
is the way back for a stream a read-back wedged.

**What a copy can starve: one or two copies nothing, three a ring armed
low, nothing a ring at very_high.** `test_stm32f4_serial` letter g on
the STM32F446RE: USART6's receive ring on DMA2's stream 1 at 5.625 and
11.25 Mbaud (a frame every 320 and 160 cycles), fed by the thread one
frame at a time, beside copies of 4 KB restarted the moment they end on
DMA2's streams 0, 4, 5 and 7, all at very_high - the ring armed at its
default level and at `rx_priority = low`; of 4096 frames, over two runs
of the letter at both rates:

| copies | ring at low | ring at very_high |
|---|---|---|
| none | 0 lost | 0 lost |
| two | 0 lost | 0 lost |
| three | all but 2 to 5 of 4096 lost | 0 lost |
| four | all but 1 to 3 of 4096 lost | 0 lost |

Word and byte beats alike. While the ring is starved the USART's vector takes its wait for a frame down
(usart.md), 4 entries a leg, and the thread that feeds the line runs at most 2700
cycles late. So on this controller the level DECIDES CORRECTNESS, and it takes a third copy
where the STM32G0's takes a second; why the third and not the second is
not measured.

**A copy on DMA2 never starves a ring on DMA1.** On the
STM32F446RE, whose console is USART2 on DMA1: four copies of 4 KB kept
busy on DMA2's streams 3 to 6 for the whole window - some 89000 blocks
a leg - at low and at very_high, the host's stream at 115200 and 921600
into the console's ring: every byte in order, no overrun, the two
controllers meeting only in the bus matrix's round robin.

**A released requester: a gated clock holds a raised request, a cleared
enable or the reset at `init()` withdraws it.** Staged with no wire. The
release contract (docs/design/dma.md): a transport's `release()` gates
its block and pulses no reset, its `init()` starts from the reset line.
Under one owner a stream, a request held across a release can reach only
that owner's stream, on its own cell, and only when the owner is initialized
again. Four requesters are brought up with their request
standing and no stream listening, released five ways, then a stream on
the requester's own cell is enabled for 12 us (2160 core cycles at 180 MHz), set up to move four items
between memory and the requester's register (and read once more after the
requester's clock reopens, no reset). A live requester moves what it asks for
in that time: one for a timer's single update or a single conversion, two for
a USART (the data register and the shifter, then the wire's pace), all four
for an SPI. Items moved, before / after the clock reopened, on the STM32F446RE:

| release | USART6_TX | SPI1_TX | TIM1_UP | ADC1 |
|---|---|---|---|---|
| A: the contract - the DMA enable left set, gated, no reset, then `init()`'s first step, the clock opened and the reset pulsed (the ADC: CR2 and CR1 cleared with the clock on), before the stream | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| ... and the owner brought up again, its block on the stream | 4 | 4 | 1 | 1 |
| B: the DMA enable cleared, gated | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| C: the control - as A with the reset at init removed: the DMA enable left SET, gated, the stream enabled under the gate, then the clock opened | 1 / 2 | 1 / 2 | 1 / 1 | 1 / 2 |
| D: the DMA enable cleared, clocked | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| E: live (the detector's control) | 2 / 2 | 4 / 4 | 1 / 1 | 1 / 1 |
| F: the ADC's own `release()` (CR2 cleared, then gated) | - | - | - | 0 / 0 |

So THIS controller is neither the CH32V203's nor the STM32G0's: a request
standing when the clock is gated reaches a stream on its cell while the
clock is still off - the stream takes the stray item from the frozen
request line, as the CH32V203's channel does - but clearing the DMA
enable withdraws it, as on the STM32G0. A transport's `release()` closes
the gate over whatever request bit stands, which is C: the `Uart`'s stands
always, and the classic I2C host's only after an abandoned tenure; the FMPI2C host
takes both down at every tenure's end. The SPI
host raises and drops its bits around each block, so one released idle has
none set. The DAC's `release()` clears its channels, which by its own erratum
does not withdraw a pending request ("DMA request not automatically cleared by
clearing DMAEN", ES0206 2.6.1, ES0298 2.7.1), and the timers' clears DIER, so
the TIM1 column, with UDE left set, is a worst case staged by hand.
Their `init()` opens the clock and pulses the reset
before it configures the block or arms a stream - A: nothing moved, and
the owner's block exact. The ADC is the one transport without a reset
line of its own: it is every converter's and the common block's (RM0090
6.3.9), so its `init()` clears CR2 and CR1 with the clock on instead, the
same as B, and its `release()` clears CR2 with the clock on before the
gate - F. QUADSPI has no verb that sets its DMAEN.

**A clear ahead of a beat can leave a stray beat for the next DMA block.** When EN's
clear reaches a stream with no transfer under way, the stream stops with the peripheral's
data unread or still to come. If that register is then read by the core with the
peripheral's DMA enable still up, the next DMA block's start takes a beat by itself, the stray
beat: its count one down with nothing sent. The manual does not describe it, and the peripherals
differ. All on the STM32F446RE, each row a count of stops of the kind the second column names:

| the requester | the clear | DR read with the enable up: stops that left a stray beat | the enable down first |
|---|---|---|---|
| FMPI2C1's receive, DMA1 stream 2 (`test_stm32f4_fmpi2c` letter `r`, its enable let up and EN cleared in the next store) | ahead of the DMA request | 1500 of 1500 | 0 of 1500 |
| the same, under a load past what APB1 takes (letter `v`, which `z` does not run) | over a DMA request not yet granted | 300 of 300, seen as the next read wrong under `i2c_ok`, the host's order changed for a control | 0 of 1500 |
| USART6's receive, DMA2 stream 1 (`test_stm32f4_serial` letter `i`) | any time before the frame's end | 98839 of 98839, a frame left in DR each | 0 of 98559 |
| I2C1's receive, DMA1 stream 0 (`test_stm32f4_i2c` letter `p`) | ahead of the DMA request | 0 of 1500 | 0 of 1500 |

A transfer under way does finish before EN falls, and a DMA request being served is one
([fmpi2c.md](fmpi2c.md)). A program that stops a stream by hand and then reads the peripheral's
data register takes the peripheral's DMA enable down first; that is the order every zero above
ran. The FMPI2C host takes its enable down at EN low; neither the USART's transport nor the classic
I2C host reads a data register over a stream it stopped ([usart.md](usart.md), [i2c.md](i2c.md)).
The SPI host takes both its enables down ahead of any stream's stop, on every end of a request
([spi.md](spi.md)), and no letter stages the stray beat on it (the second list below).

**DMA1 can take all of APB1, and what stands below it then is not served.** A stream of DMA1 pointed
at a timer's counter on APB1, a word to one cell of SRAM, moves at most 1502 beats in 100 us at
180 MHz by itself, one every 12 core cycles however fast it is paced, and two together move no more.
Three or more together reach 2250, 45 MHz at two clocks an access, and no pacing went past it (a sweep
of `test_stm32f4_fmpi2c` letter `u`'s load in a scratch build; the suite's own rows print the rate
of the pacing each one runs). Paced past that figure, three
streams every 5, asking 5400 beats in 100 us, a stream at `high` under them at `very_high` is not
served at all while they stand (letter `v`). Below it, four copies on DMA2 with three paced streams
have held a stream at `high` past twice the wire and three ticks of the tenure ([i2c.md](i2c.md)
has the rows), and made one late against a wire that does not wait for it
([fmpi2c.md](fmpi2c.md)). A timer's gate closed over its raised request, with a stream at
`very_high` left on that cell, seen once with no log kept, does the same with one stream, and
EN's clear on a stream below it ran out `abort()`'s whole bound, 200000 reads of SxCR: the
release contract above is what keeps a correct program out of that.

**The abort's wait is real and short**: EN comes down in 32 core cycles on
an idle stream and 74 on one in the middle of a memory-to-memory block -
the flush - on the STM32F446RE, each span taken masked on the DWT; and the
flush sets TCIF, so an abort looks like a completion to anything that only
reads the flags. SxNDTR then says exactly how much was left (2034 of 2048
in one run), and 10.3.14's resume from that count finishes the
block.

**Circular mode needs no CPU at all**: five laps of a sixteen-byte table
into the console's transmitter, with nothing re-arming anything, NDTR
reloaded to 16 at every wrap, and the half-transfer flag falling exactly at
NDTR = 8.

**The double buffer swaps in hardware and can be re-pointed while it
runs**: four laps, four CT flips, the first from memory 0; the idle half
replaced at the completion of the second lap appears on the third with no
transfer error - `[buffer A]`, `[buffer B]`, `[buffer A]`, `[buffer C]` on
the console.

**A transfer error is a bus error, and the address at 0x1000 0000 is one**:
the core-coupled memory is on the CPU's own D-bus and no DMA master reaches
it (and on the parts without a CCM nothing is mapped there at all). A
memory-to-memory block writing there raises TEIF alone - no FIFO error, no
direct-mode error - the hardware clears EN, and SxNDTR says where the block
died (47 of 64 items left: the FIFO had already absorbed the rest). The
enable says nothing of it: `enable()` stores EN and answers true, so a caller
judges an error by the flags; the stream takes the next block once the
flags are cleared.

**The console's own transmitter is a DMA console**: 575 bytes through the
transmit stream in 50 ms, which is the LINE's time and not the CPU's (a
byte is ten bits at 115200, so the block's own length says 49 ms), with no
block thrown away.

**Single-wire half duplex is the wire this family does not need**: with
HDSEL the receiver listens on the transmit pad, so everything the port
sends it also hears - 128 bytes out through the transmit stream and 128
back in through the receive stream, byte for byte, on one pad and no wire.

**A buffer a bus master writes needs the compiler told.** The compiler sees
an address handed to a register as an integer nothing dereferences, and
is free to keep the buffer's old bytes in a register across the
transfer: a value that printed as zero compared equal to the pattern in
the same function said so (measured in the accelerator's chapter, true
of every stream here). A `volatile` read answers it, and so does a compiler
fence between the completion and the read: `HardwareRing` reads plain storage
behind its own fences, and a block read after the kernel delivers its
completion event is behind the event queue's.

**The circular receive loses nothing between laps - and the one-shot one
did lose between runs.** The receive side of an engined `Uart` was a run
of the ring that stopped when it filled and waited for `harvest()` to
start the next; the bytes that arrived in between were lost, the first
one held in DR with ORE raised behind it. Fed
from the host (`brio stress`, its xorshift at three rates for a
second) with the consumer paced by the tick - one look a millisecond, as
a TimeEvent would look - over a ring of 256 bytes, every byte judged
against the generator and a gap resynchronised over and counted:

| rate | the run re-armed by `harvest()` | the circular stream |
|---|---|---|
| 115200 | 10302 of 10688 in, 386 lost in 73 gaps, the first at byte 257; ORE 73 | 10688 of 10688, no gap, ORE 0 |
| 460800 | 27367 of 30820 in, 3453 lost in 203 gaps; ORE 204 | 30820 of 30820, no gap |
| 921600 | 28705 of 32200 in, 3495 lost in 217 gaps; ORE 218 | 32200 of 32200, no gap |

The run engine's gaps and its ORE counts agree to within one: a gap is a
run that filled before the next look re-armed the stream, the first after
256 bytes (the 255 of the first run and the one DR held while the stream
stood still). The circular stream's received counts are the host's sent
counts to the byte. The half-duplex echo says the same with no wire: 128
bytes through a ring of 64, the run engine reading 127 (the gap at the run
boundary, no flag at all), the circular stream all 128 - two laps counted,
SxNDTR reloaded to 64 by the hardware at the second wrap, and CIRC still
set at the end: nothing re-armed it.

**A lap slept through is counted once and skipped.** 160 bytes through a
ring of 64 with nobody looking: the stream counts three laps, the
consumer's first look finds the tail more than a lap behind the head,
counts ONE overrun and skips to the head (nothing offered), and the 32
bytes sent after it read whole and in order. The run engine in the same
place offered nothing, counted nothing and raised ORE.

**A vector held past a lap loses the lap unseen when only the full mark
is counted.** The receive stream's vector was held under PRIMASK
for 1.5 laps of a 64-byte ring at 115200, from the second lap's last four
bytes, and what the ring handed out judged by content. On the STM32F411CE,
with the lap count taking the completion flag alone, every pass of ten
runs read the same: 96 bytes moved under the mask, the lap count at 2 for
3 wraps, one gap of exactly 64 bytes in what was handed out, and the skip
epoch unmoved. `service_ring()` therefore counts both marks. That count costs
the vector little, read in a release listing for the STM32F411CE (inline in the
vector, no call): an entry with the half mark alone tests and branches, two
instructions and no store; one with the full mark runs nine.

**What one `harvest()` costs** (the least of three, the ruler's own pair
taken off): 65 core cycles with nothing new and 88 with bytes waiting -
the restart flag, one look of the view (SxNDTR and the lap count) and the
gate, no call and no register of the USART: the edge is the vectors' now
([usart.md](usart.md)), and `harvest()` the same gate asked from the
consumer's side by a driver that still asks.

**The copy engine at every width and every misalignment**:
37 elements - an odd count, so no width divides into whole bursts -
copied at every source and destination offset from 0 to 15 in steps of
the element, and filled at every destination offset: bytes 272 cases of
272, half-words 72 of 72, words 20 of 20 land exact with the sixteen
guard bytes on either side untouched, the ports bursting from a
sixteen-byte boundary and beating singly off one; an element off its
own alignment is refused before anything starts. **`abandon()`** two
microseconds after the first word of a 1024-word block lands stops it
with part of the block landed - the rest could not have: the memory port
moves at most a word a cycle, and 1023 more need 5.7 us - counts it lost,
frees the engine, and the next block copies whole.

**The reset state**: both AHB1 gates closed, every flag register at zero,
every stream's SxCR at zero and SxFCR at 0x21 (the FIFO empty, threshold a
half, direct mode on).

## Not covered yet

What the block offers and the driver has not is on the version's page
([../st/dma_v2.md](../st/dma_v2.md)). Of this family:

- **The request mapping beyond the peripherals that use it.** The reserve
  carries the cells of the serial instances, the SPIs, the I2Cs, FMPI2C1,
  the ADCs, the DAC and QUADSPI - the peripherals whose drivers hold an
  engine. The timers' rows, the SDIO's, the SAIs', the DCMI's, CRYP's and
  HASH's and SPDIFRX's are born with the first driver that takes an
  engine there: a row for a peripheral no code can reach is a list
  somebody has to keep. The paced transfer of `bench_stm32f4` names
  TIM1_UP's cell (DMA2 stream 5, channel 6, the same in the three tables)
  by hand.
- **The part classes with no request table in the reserve** (F401, F410,
  F412, F413/F423) refuse an engine, exactly as a clock above the reset
  rate is refused. The F401's manual, RM0368 Rev 5, is on the desk and its
  request map read (tables 28 and 29, the forced choices above): its entry
  is not written because no board here carries the part to run it on.
  RM0401, RM0402 and RM0430 are not on the desk; each would add one
  entry.

Implemented but not bench-verified, each with what would measure it:

- **The version's driver on any STM32F4.** `test_st_dma_v2` on the STM32F446RE
  and on the STM32F411CE would judge it, with no wire: it borrows USART6 on PC6
  on the first and USART2 on PA2 on the second, a pad each that must not be
  driven from outside.
- What stands a core still under a load near all of APB1. One form is explained and closed: an
  I2C host's event vector re-entering on BTF under a starved stream ([i2c.md](i2c.md)), which leaves the
  core in Handler mode and answers a halt. The two recorded here did not, and stay open. Twice, each on a load of 2250 beats in 100 us or
  near it (four streams every 8 at 2251 in a sweep; three every 12 and the copies with a 1 MHz partner
  and a host's `init()` under it), the core stood in Thread mode with SysTick and USART2 pending until a
  reset. The probe's halt timed out, the probe read the private peripheral bus and the flash and not
  SRAM or the peripherals, and the program counter, sampled through DWT_PCSR, stood on a load from
  the RCC. These are observations with no log kept. They read as the core's System-bus access
  waiting behind a store to APB1, which nothing here establishes. Fifteen runs each of
  `test_stm32f4_fmpi2c` letter `v` and `test_stm32f4_i2c` letter `r`, some 3000 starts of such a load,
  did not repeat it, so those two letters run by their own keys and not under `z`. What load a program
  may keep under is not established beyond this: these two stands were at or near 2250 beats, and
  every row a suite runs under `z` stops at 2120. That load repeated under the independent watchdog,
  with the probe reading what stands at its reset, would measure it.
- The stray beat on the SPI hosts: the order above is read from the code. The orders of
  `test_stm32f4_serial` letter `i` on an SPI's receive stream would measure whether that peripheral
  remembers a DMA request as FMPI2C1 does.

- **FEIF and DMEIF.** Both are implemented (the flag, the enable, the ISR
  body, the accounting). Every burst/threshold pair table 49 forbids is
  refused before the enable, so the configuration's FEIF is never raised through
  the driver; letters `c` and `d` of the version's suite write the registers by
  hand to raise it, and have run on no board. The direct mode's two (RM0383 9.3.18) can
  rise under an engine: the SPI hosts' receive streams run in direct mode, and
  a request naming no receive buffer pours into one sink byte with MINC clear,
  the one shape DMEIF asks for. `test_stm32f4_spi` letter `e` on the
  STM32F411CE stages it - write-only requests at PCLK2/2 beside copies on DMA2
  at both levels, and requests into a buffer beside the same copies as the
  manual's counter-condition - and takes each stream's flags in the vectors'
  glue before the bodies run; it judges what must hold whatever the silicon
  raises (every request ends within its bound, DMEIF never with MINC set) and
  prints how often DMEIF and FEIF rose. Its runs, ten to twenty, would measure
  the rate; neither flag is enabled by an engine, so neither ends a request.
- **DMA1's streams** are exercised through the F446's console cells and the
  refusals; every measurement of the fabric above runs on DMA2, because
  memory-to-memory is the instrument and DMA1 has not got it. `test_stm32f4_spi`
  letter `d` on the STM32F411CE measures DMA1's own arbitration with two
  peripherals: SPI2's engines on streams 3 and 4 beside TIM2's update request on
  stream 1, whose engine writes a word into TIM2's CCR1 65535 times at that level,
  low, high and very_high in turn. It judges what 9.3.4 promises: beside the hog at
  low every request ends `spi_ok` whole while the hog's block still runs; and at
  every level no request ends `spi_ok` short and every lost frame ends
  `spi_dma_fault`. At high and very_high the outcome rests on whether the hog's
  request, raised again by TIM2 after each acknowledge (9.3.2), stands at every
  arbitration, which the manual does not say: the frames lost and which block ended
  first are printed. Written; its runs, ten to twenty, would measure it.
- **A ring on DMA1 under paced streams.** Every ring measured here is on DMA2. The load
  of paced streams above is measured against the I2C hosts' streams, not against a USART's
  ring on DMA1, whose receive stream would overrun where a host's stretches the bus; USART2
  or USART3 on a stream of DMA1 under that load would measure it.
- **The held request of the I2C and FMPI2C blocks** is not staged: a
  standing request wants a tenure past its address phase. Both start their
  `init()` from the reset, applied by reading from the four requesters
  measured above.
- **The contract through the transports' own verbs.** The measurement above staged each
  requester's release and `init()` at the register level, in the order the
  transports' `init()` and `release()` take them (read in their code).
  `test_stm32f4_spi` letter `t` on the STM32F411CE runs the verbs themselves on
  the SPI1 host: `release()` 300 us into a block on the engines, `init()`, then a
  block of sixteen frames judged at its receiving end (every frame the MISO pad's
  pulled-down level, where a stray item would read the old frame's) and on the wire
  (SCK's rising edges counted on the pad by its EXTI line: 128, where a stray frame
  would add eight), ten rounds. Written; its runs would measure it. Its first
  verdict, that the released block never completes, stages the order of a
  stop on every round: the abort's TCIF (10.3.14) ends a running block, and
  `DmaStream::stop()` disarms before it aborts and clears after, while the
  host drops its block before its streams stop, so no completion is reported
  for the released block. The UART and I2C transports' verbs are not run this
  way.
- **The ring bound again after a transfer error.** The transport's `harvest()`
  binds the stream again; no suite stages it. A console's half-duplex ring whose
  running stream is moved to an address no DMA access reaches, the next byte
  faulting it and 32 bytes after the restart judged by content, would measure it.
- **The held vector's lap skipped.** `service_ring()` counting both marks was
  written after the measurement above and has run on no board. The version's
  letter `m` judges the count of two marks at one entry.
- **ES0287 2.2.11** has not been provoked. TIM1's update pacing DMA2 into a GPIO's
  BSRR from a set/reset table, through the peripheral port and through the memory
  port, beside SPI1's transmit stream, the pad's edges counted on its EXTI line,
  would measure the rate.
- **The read-back wedge of the STM32F446 and the STM32F411.** It is reproduced
  at will and avoided. How many cycles after the store a load of SxCR stays
  dangerous, and why every other block, are not measured. The EN store and the
  load in one block of assembly with a growing distance between them, sixteen
  blocks at each, would measure the window in cycles; why every other block stays
  unexplained.

Measured, and repeated by no suite:

- what a released requester holds, for the four requesters of the table;
- a ring on DMA1 beside four copies on DMA2, and the console's ring fed from the
  host at three rates;
- the wedge, the throughput ladder, and the cycles an abort takes.
