# GPDMA (STM32H5)

The STM32H5's DMA controllers are version 1 of ST's GPDMA, and their driver
and its document are the version's: **read
[../st/gpdma_v1.md](../st/gpdma_v1.md) first**, for what the silicon does,
the types and verbs, the examples, the costs and the bench findings. This
page holds what the STM32H5 decides around the block: the two controllers,
their gates and interrupt lines, the channels' classes, what their ports
reach, how a USART behaves as a requester, and which channel to give to what.

A program includes `stm32h5/dma.hpp` and writes `Dma<n>`, `DmaChannel<n, ch>`,
`DmaBlock`, `DmaTxEngine<n, ch, Elem>`, `DmaRxEngine<n, ch, Elem>`,
`DmaLoopEngine<n, ch, Elem>` and `DmaCopyEngine<n, ch>`. A driver with an
optional engine includes `stm32h5/dma_engine.hpp` in its place, which holds
`NoDmaEngine`, `DmaPriority`, `DmaIrq` and the claim, and not the controller.

## Documents of record

| Document | Revision | Sections used |
|----------|----------|---------------|
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 6 | 16.3.1 and 16.3.2 (the two controllers, table 140), 16.3.4 (table 142, the requests), 16.3.6 (table 144), 16.3.7 (table 146, the triggers); 2.1.5 and 2.1.7 (the masters' buses, the bus matrix); 9.3 (what the data cache caches); 11.8.19 and 11.8.26 (the gate and reset); 56.5.20 (the USART under DMA) |
| ES0565, STM32H562/563/573 errata | Rev 9, revision X | 2.2.2 (a trigger wired to the RTC's wake-up interrupt: triggers are not used here); 2.16.2 and 2.17.1 (DMAT cleared and set again: st_usart sets it once) |
| ES0621, STM32H523/533 errata | Rev 3, revision A | 2.2.2, 2.15.2 and 2.16.1, ES0565's 2.2.2, 2.16.2 and 2.17.1 word for word |

Code: `stm32h5/dma.hpp`, the family's table of facts and the names, over
`stm32h5/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32h5/dma.cpp` and the units that must
not compile, under `brio check stm32h5`. Test suite: the version's,
`test_st_gpdma_v1`, which no STM32H5 has run
([../st/gpdma_v1.md](../st/gpdma_v1.md), "The suite"); on a board its
peripheral is USART3 in single-wire half duplex on PB10, and it needs no wire.

## The two controllers

| | GPDMA1 | GPDMA2 |
|---|---|---|
| clock gate and reset | RCC_AHB1ENR, RCC_AHB1RSTR bit 0 | bit 1 |
| interrupt lines | `GPDMA1_Channel0_IRQn` to `GPDMA1_Channel7_IRQn` | `GPDMA2_Channel0_IRQn` to `GPDMA2_Channel7_IRQn` |

Both have "the same channel-based implementation" and are connected to the
same requests (16.3.1), so any request goes to any of the sixteen channels.
The gates are closed at reset. Channels 0 to 3 have a FIFO of 8 bytes and 4
to 7 one of 32; 6 and 7 add the second dimension (table 140). The request
numbers are table 142's (USART1's receive is 21, its transmit 22, and so
on): no device header spells them, so `stm32h5/device_tables.hpp` does.

## What the ports reach

Both master ports of a controller reach every memory and peripheral
(2.1.5): the flash, SRAM1, SRAM2, SRAM3, the backup SRAM, AHB1 to AHB4 and
the APB peripherals behind them, the FMC and the OCTOSPI. They do not reach the
core's private bus. The bus matrix arbitrates round robin between its
masters - the core, the two GPDMAs and the others - at each of its
SLAVES, the targets it serves, each SRAM a slave of its own (2.1.7).

In Sleep the controllers run on and their interrupts wake the core - but with
a memory's clock stopped in Sleep (`Rcc::sleep_gate()`, off by default) a
transfer that touches it is corrupted with no error flag ([pwr.md](pwr.md),
"The memories' clocks in Sleep"); in Stop the registers are kept, and table
141 gives the GPDMA no wake-up from it; Standby powers them down (16.6). What
a channel left running across Stop does is not measured.

Which memories are one slave decides a copy's ports: `DmaCopyEngine` splits
the source and the destination over the two ports when they are on different
slaves, SRAM1, SRAM2 and SRAM3 told apart by the device header's boundaries
and anything else by its top byte. The rates of the STM32H562 for each case
are on the version's page ("Bench findings").

TrustZone is off in the configuration this stratum is built for (the TZEN
option byte clear, the program linked at the nonsecure addresses): every
channel is nonsecure. When a debugger halts the core every channel keeps
running: the debug freeze (DBGMCU_AHB1FZR) stays at its reset value.

## The priority rule here

The levels by direction (`DmaPriority`, stm32h5/dma_engine.hpp) are the
version's: a receive engine at `high`, a transmit engine at
`low_weight_high`, a copy at `low_weight_low`. The USART's traits state the
same two (`rx_dma_priority`, `tx_dma_priority`), and
`UartOptions::rx_priority` ranks the receive ring otherwise. A paced channel
asks beat by beat, so it meets the arbiter's weights whole: the ring at
`high` lost nothing at 10 Mbaud beside thirteen copies, and with the
copies at `high` above both the USART's channels, the transmit engine
never finished its first block and the ring, fed only the bytes that
reached the line, overran on most runs.

## The release contract here

The USART's `init()` pulses its reset before it arms a channel, and its
`release()` gates the clock and pulses nothing (docs/design/dma.md, "The
release contract"). A USART's transmit request behaves two ways behind a
closed gate, both measured with the request staged at register level (UE, TE
and DMAT set, a channel writing a scratch word so the request never falls):

- a request no channel has served yet is HELD: a channel enabled behind
  the closed gate takes it (four bytes moved with the USART's clock off),
  and one enabled after the gate reopens takes it again. The reset at
  `init()` withdraws it: it clears DMAT, CR3 reads 0, and a channel moves
  nothing;
- a request a channel has served is LOST when the gate closes over it, however
  briefly (closed and reopened back to back it is lost): a channel enabled
  behind the gate moves nothing, and with the gate reopened, no reset, nothing
  either - although CR1 still reads UE and TE, CR3 DMAT, and ISR TXFNF (0x0020
  00C0). UE dropped and raised brings it back, ES0565 2.16.2's workaround for
  a USART that stopped raising its transmit request after DMAT was cleared and
  set: a gate closed over a served request does to it what that erratum's DMAT
  does.

A transport's own `release()` clears UE before it closes the gate, and
behind it a channel on its request moves nothing. Whatever else left the
USART gated with UE set - a program that stopped the transport some other
way, a debugger - the next `init()` covers both cases: its reset
withdraws a held request, and it then configures the USART (which
`configure()` refuses while UE is set, so the reset is also what lets
`init()` proceed) and raises UE from clear, the rise a lost request needs.
With the transport initialized again over each state, the request
held and the request lost, the loop carried every byte both times.
The receive request is not covered ("Not covered yet").

The request is taken as a level. A transmit block started over an idle
USART, whose transmit request has stood since UE rose, moves at once, and a
channel enabled on a request no channel has served yet takes it: the
transport never kicks the first beat.

## The serial ring

The ring runs without the kick. On the STM32G0 a receive channel starved
for a little over a character time can leave the USART's receive FIFO
wedged, its request standing and taken no more, and the cure there is the
KICK: DMAR, the USART's receive DMA enable, dropped and raised under the
running ring (StUsart's `rx_request_restart()`,
[../stm32g0/usart.md](../stm32g0/usart.md), "The receive FIFO under a
starved channel"). RM0481 56.5.20 forbids it here: DMAR "must not be
cleared before the DMA end of transfer", and a ring never reaches one. So
the family's traits turn the kick off (`Stm32h5Usart::rx_request_restart`
is false), and the consequence the kick exists for was measured: a
ring starved below copies, then the same receiver with no load, whole -
no wedge in the 40 starved runs, which shows that this starvation did not
wedge it, not that no other can.

**The serial ring held past a lap.** With the receive channel's vector held
under PRIMASK for 1.5 laps of the 512-byte ring from a lap's last four
bytes, at 1 and 10 Mbaud, the two marks of the entry counted as two laps gave
3 laps for 3 wraps, one gap of 828 to 830 bytes in every pass and the skip
epoch moved once for it, no stray byte, no overrun at the USART. A count of
the full mark alone gave 2 laps for the 3 wraps, and the ring handed out the
bytes a lap ahead as the stream: 512 bytes gone and no skip. The rule skips
whenever the vector is held more than half a lap's wire time, 2.56 ms of this
ring at 1 Mbaud and 256 us at 10 Mbaud, lost bytes or not.

## Which channel for what

A transport takes the channel the program names, any of the sixteen; the
classes say which to give it. Measured here: a USART's two engines on channels
0 and 1, the transmit engine on channel 7, and a copy's rate on an 8-byte and
a 32-byte channel; and the ADC's ring on GPDMA1's channel 1 and the DAC's
player on its channel 0 at 500 ksps, whole under fourteen copies
([adc.md](adc.md)). The rest is what the next chapters are expected to take,
from table 140 and the peripheral's own rate, each to be measured by its
chapter.

- **A USART's transmit and receive**: channels 0 to 3. Single beats at
  both ends; the 8-byte FIFO holds more than one character's worth, and
  the 32-byte channels are better left to what needs them. Both engines
  of one USART may sit on one controller or two.
- **A copy**: channels 4 and 5. The sixteen-byte burst is theirs, and a
  copy on an 8-byte channel ran at two thirds of the rate of the same
  copy on a 32-byte one ([../st/gpdma_v1.md](../st/gpdma_v1.md), "Bench
  findings"); 6 and 7 add the 2D addressing a display's rectangles want.
- **An SPI's two directions** (the SPI chapter): channels 0 to 3 for
  single beats, a data frame a request; the 32-byte channels where the
  SPI's own FIFO and its threshold let one request take a burst.
- **An I2C host's two directions** (the I2C chapter): channels 0 to 3:
  about a hundred kilobytes a second at most (Fast-mode Plus, 1 MHz, nine
  clocks a byte), single beats.
- **A timer's burst** (TIMx_DMAR, the timer chapter): channels 0 to 3, a
  few registers a request.
- **The ADC's stream**: channels 0 to 3 at a sample a request - the
  converter raises one request a conversion and the ring takes half-word
  beats, so an 8-byte FIFO holds four samples, more than a request needs;
  channels 4 to 7 when a burst of conversions is collected at a time.
  Measured on channel 1.
- **The DAC's stream**: channels 0 to 3, one word a request (one sample,
  or two in the double-data mode). Measured on channel 0.
- **The display's rectangles**: channels 6 and 7, the 2D addressing.

## A serial port on the GPDMA

A `Uart` with both engine parameters filled (a complete program's
file-scope part and main; the board file supplies the clock type, and
USART3 on PB10/PC4 stands for any port):

```cpp
#include "board.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/usart.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;
constexpr brio::UartPins pins{.tx = {'B', 10, brio::PinFunction::af7}, .rx = {'C', 4, brio::PinFunction::af7}};
using Link = brio::Uart<3, pins, 512, 1024, brio::DmaTxEngine<1, 0>, brio::DmaRxEngine<1, 1>>;

extern "C" void USART3_IRQHandler() { (void)Link::isr(); }               // the line's idle and the errors
extern "C" void GPDMA1_Channel0_IRQHandler() { (void)Link::dma_isr(); }  // a transmit block's end
extern "C" void GPDMA1_Channel1_IRQHandler() { (void)Link::dma_isr(); }  // the ring's half and full marks

int main() {
    if (!SysClock::init() || !Link::init(clock, 1'000'000u)) {
        for (;;) {}
    }
    brio::enable_interrupts();
    for (;;) {
        const auto run = Link::read_span();
        if (!run.empty()) {
            (void)Link::write_bulk(run);   // an echo; a full transmit ring takes what fits
            // false: the channel wrote over the run while it was held, counted
            // in rx_overruns(); an echo has nothing to undo
            (void)Link::consume(static_cast<uint32_t>(run.size()));
        }
    }
}
```

The `Uart` arms both engines in `init()`: the receive engine as a ring
over its 512-byte storage at `high`, the transmit engine at
`low_weight_high`. `isr()` and `dma_isr()` answer true when the ring
holds bytes the consumer has not been told of - an active-object program
posts an event to its consumer on that answer (design/serial.md); this
excerpt polls instead. `consume()` answers false when the channel wrote
over the run while it was held, which `rx_overruns()` counts.

## Bench findings

What the controllers do with the STM32H5's own peripherals, on the
STM32H562RGT6 and the STM32H562VGT6 (revision X) at 250 MHz, ten runs or more
on each board; the figures are the same on both unless a range is given. What
the block does by itself, copies, errors and levels, is on the version's page.
None of these comes from the version's suite.

- **The player and a converter's ring** (measured by `test_stm32h5_analog`).
  The loop engine played a 26-word table into the DAC at 500 ksps and an ADC's
  ring of 512 half-words took the converter's data at the same pace, every one
  of 16384 samples in order: the player's vector once a lap (24.1 cycles an
  interrupt with the measurement's tally), the ring's twice a lap (23.5 to
  23.6); under fourteen copy engines at `low_weight_low` the same on all 40
  runs, the interrupts 36.9 to 37.7 and 30.8 to 32.3 cycles - figures that
  move with the image's layout ([dac.md](dac.md), "Not covered yet"). Ranked
  at `low_weight_low` below the copies at `high` (printed, not judged), the
  player completed no lap and the DAC reported an underrun, and the ring
  received no sample in 39 of the 40 runs and one in the other, before the
  run's 26 ms limit.
- **The receive ring and the transmit engine**, USART3 in half duplex on PB10,
  push-pull, 16384 bytes through a 512-byte ring and a 2048-byte transmit
  ring, at 1 and at 10 Mbaud: every byte, in order, 32 laps counted, the
  receive channel's vector 64 times (half and full mark of each lap), the
  transmit channel's 24 times for 79 writes, the USART's twice (the line's
  idle), the ring never stopped. The two DMA vectors together took 615 to 634
  cycles per 1024 bytes at 10 Mbaud and 672 to 673 at 1 Mbaud, about 0.6
  cycles a byte, the tallying wrapper included; an entry cost on average 108
  to 122 cycles on the receive channel and 121 to 124 on the transmit one, run
  to run, and under the copies of the next entries 140 to 147 and 173 to 177
  (these two move with the image's layout: 171 to 179 and 163 to 170 in
  another).
- **The console through the transmit engine**: 1024 bytes queued
  in 1113 cycles (the copy into the ring and the block's start); one
  interrupt, the channel's completion, 78 cycles; no USART entry;
  `tx_idle()` seen 22 242 325 to 22 242 359 cycles after the write, the
  wire time of 1024 frames at BRR 2170 (115 200 baud from 250 MHz,
  22 220 800 cycles) plus most of the idle frame `init()`'s TE sends ahead
  of them, and the poll that saw it.
- **Under contention**: the serial loop at 10 Mbaud while thirteen copy
  engines, on thirteen of the fourteen other channels of both controllers at
  `low_weight_low`, ran 2-Kbyte blocks back to back: every byte, 32 laps, 64
  receive interrupts, no overrun, no fault, in 20 runs on each board, while
  the copies moved 6177 to 6193 blocks (some 12 Mbytes) and every last block
  of each was exact. With the levels turned round - the ring at
  `low_weight_low`, the copies at `high` - a transmit engine at
  `low_weight_high` never completed its first block, so of the 2047 bytes its
  ring took only 42 to 61 came back in 165 ms, and the ring saw the USART's
  overrun on 17 of 40 runs only. With the interrupt transmitter in its place,
  which the copies do not starve, the overrun was counted on every run, every
  byte up to the first counted loss in order, and the 4096 bytes sent after
  the copies had stopped came back whole.
- **A transmit engine's `stop()` across its block's end** (the USART's
  FIFO on, eight deep): 1768 stops swept across a block's last beats, the
  crossing about 1750 cycles after the start (seven frames), 552 cut the
  block short and 1216 found it whole, the first at a wait of 1725
  cycles; every stop left a prefix of the block on the wire, in order,
  nothing of it kept for later; `stop()` took 64 to 197 cycles and left
  the channel disabled and the engine free; no start was refused, and
  after the sweep a block ran whole on the same channel - the same on
  every run.
- **Every serial instance's transmit request**: a raw channel on
  table 142's request number moved its four bytes, with a control that
  moved none, for each of the eleven instances of the STM32H562 that are
  neither the console's nor the loop's (USART2, UART4, UART5, USART6,
  UART7, UART8, UART9, USART10, USART11, UART12, LPUART1); no pad is
  driven.
- **The receive ring under a peer's stream** (`test_stm32h5_serial`
  letters s and g, USART2 between two STM32H562 boards, ten runs
  in each orientation): 65536 numbered frames at 10 Mbaud, every one in
  its place, 128 channel entries, alone and under thirteen copies at the
  ring's level; with a consumer that stops and with the USART's vector
  masked 300 us, every byte handed out in its place or after a move of
  the skip epoch ([usart.md](usart.md)).
- **The receive engine's `take()` and `source_left()`**: the I2C host
  calls both for a receive channel still running at the STOP, which its
  letter j reaches in every one of 48 short reads under copies above the
  channel ([i2c.md](i2c.md)). The one-shot `start(run)`,
  `start_discard()` and the transmit engine's `start_fixed()` are run by
  the SPI host's requests, the last two by a request with no receive or
  no transmit buffer ([../st/spi_v5.md](../st/spi_v5.md), "Bench
  findings"); the transmit engine's
  `source_left()` by the I2C host's address NACK under `dma`
  ([i2c.md](i2c.md), letter d).

## Not covered yet

The driver's own gaps are on the version's page
([../st/gpdma_v1.md](../st/gpdma_v1.md), "Not covered yet"). This family's:

**Driver gaps:**

- **The H503 and the H5Ex/H5Fx**: their manuals (RM0492, and the
  H5Ex/H5Fx's) were not read, so their channel classes and request maps
  are unknown; every channel is refused there by name
  (`neg/dma_manual_unread.cpp`). The vendor's library gives the H503 the
  same request numbers as table 142, which is not its manual.
- **Triggers** (table 146), whose ES0565 item 2.2.2 then applies: the
  version's gap.
- **The debug freeze of a channel** (DBGMCU_AHB1FZR): a halted core
  leaves every channel running, the register at its reset value; born
  with a debugging session that wants a channel stopped with the core.

**Implemented but not bench-verified:**

- **The version's suite, on any STM32H5**: it has run on the block's model
  alone.
- **The engines on every serial instance but USART1 (its transmit engine),
  USART2 (its receive engine, [usart.md](usart.md)) and USART3 (both)**: each
  instance's transmit request is measured on a raw channel, and the family
  fixture compiles both engines on USART6 and the basic UART4, a transmit
  engine on USART2 and both on LPUART1; a program that binds the engines on
  another instance would run them.
- **The copy's port choice on a part with other SRAM sizes**: it reads
  the SRAM boundaries off the device header; measured on the STM32H562
  alone.
- **The receive request across a gate**: the transmit request is held or
  lost across a gate as "The release contract here" says; the receive one
  needs a received character to raise it, and was not staged.

**Measured, and repeated by no test**: a transmit request across a closed
gate, every serial instance's request number on a raw channel, and the loop's
transport under copies on thirteen channels ("Bench findings"). The version's
suite judges the engines over a peripheral it programs itself, and not a
transport.
