# DMA and DMAMUX (STM32G0)

The STM32G0's DMA controllers are version 1 of ST's basic DMA, and the request
multiplexer in front of them version 1 of its DMAMUX. Their drivers and their
documents are the versions': **read [../st/bdma_v1.md](../st/bdma_v1.md)
first**, for the engines, the examples, the rules of calling, the costs and the
bench findings, and [../st/dmamux_v1.md](../st/dmamux_v1.md) for the
synchronization, the events and the request generators. This page holds what
the STM32G0 decides around the blocks: how many channels a part has, which
interrupt line each reports on, the clock and the reset, what the requests and
the inputs are wired to, and what each bench board showed.

A program includes `stm32g0/dma.hpp` and writes `Dma<n>`,
`DmaChannel<n, ch>`, the five engines, `DmaMux` and `DmaMuxGenerator<x>`. Two
facts of this page decide whether it works: **three interrupt lines serve every
channel**, so a handler calls the body of each engine it owns there; and
**resetting either controller resets the multiplexer** under every channel of
both.

## Documents of record

RM0444 Rev 6: the DMA's implementation (10.3.1, table 49), the DMAMUX's
instantiation and mapping (11.3.1, 11.3.2, tables 54 to 57), the AHB resets and
enables (5.4.10, 5.4.14), the interrupt table (12.3, table 61). Errata: ES0548
Rev 3 2.4.1 and 2.5.1 to 2.5.4 (STM32G0B1/C1); ES0418 the same items and 2.2.4
(STM32G071/081); ES0487 2.3.1, 2.4.1 to 2.4.4 and 2.2.4 (STM32G031/041). The
drivers' answers to them are on the versions' pages, bar 2.2.4, below.

Code: `stm32g0/dma.hpp`, the family's table of facts and the names, over
`stm32g0/device_tables.hpp`, which counts what each part has off its device
header; `stm32g0/dma_engine.hpp`, the words a driver with engine slots needs
without the controller. Family fixture: `test/family_stm32g0/dma.cpp` and the
units that must not compile (`dma*.cpp`), under `brio check stm32g0`. Test
suites: the versions', `test_st_bdma_v1` and `test_st_dmamux_v1`, which no
STM32G0 has run. The engines' cost is `bench_stm32`'s letter `d`.

## The controllers

| | STM32G030, G031, G041 | STM32G050, G051, G061, G070, G071, G081 | STM32G0B0, G0B1, G0C1 |
|---|---|---|---|
| DMA1 | 5 channels | 7 | 7 |
| DMA2 | - | - | 5 |
| multiplexer channels | 0 to 4 | 0 to 6 | 0 to 6 DMA1's, 7 to 11 DMA2's |
| interrupt line 9 | DMA1 channel 1 | the same | the same |
| line 10 | DMA1 channels 2 and 3 | the same | the same |
| line 11 | DMA1 channels 4 and 5, the multiplexer's overruns | DMA1 channels 4 to 7, the overruns | DMA1 channels 4 to 7, all of DMA2, the overruns |

- A controller or a channel the part has not does not compile.
- **Line 11 has three names**, one a column. A program binds
  `BRIO_STM32G0_DMA1_CH4_UP_HANDLER` (`stm32g0/device_tables.hpp`), which is
  the part's.
- **That line is shared.** A program that disables it for the multiplexer's
  overruns stops the completions of every channel on it, a console's among
  them.
- **The clock.** DMA1EN and DMA2EN are in RCC_AHBENR; the multiplexer has no
  gate of its own and is clocked while a controller is. An engine's `arm()`
  opens its controller's, `Dma<n>::bus_clock()` is the verb.
- **The reset.** DMA1RST and DMA2RST each reset the multiplexer too (5.4.10), so
  a program with two live controllers does not call `Dma<n>::reset()`. Nothing
  refuses the call.

### How many channels a program needs

What the map leaves to choose is the count alone: the DMAMUX routes any
request to any channel (11.4.4), so no instance excludes
another and no choice is forced; the only conflict is more requests than
channels (10.3.1, table 49). Counted over the uses most programs combine -
a console UART with both engines, an SPI host's two (or its transmit
alone), one converter stream, one DAC stream, one timer-paced stream, a
second UART with both engines - the groups that cannot all be on DMA at
once:

| part | channels | what does not fit at once |
|---|---|---|
| STM32G030, G031, G041 | 5 | the console's two, the SPI host's two, the converter and a paced stream: six for five (with the host's transmit alone they take all five) |
| STM32G050, G070 | 7 | the console's two, the SPI host's two, the converter, a paced stream and a second UART's two: eight for seven |
| STM32G051, G061, G071, G081 | 7 | the console's two, the SPI host's two or its transmit alone, the converter, the DAC, a paced stream and a second UART's two |
| STM32G0B0, G0B1, G0C1 | 12 | none of these: the set takes nine |

No choice of instances changes a row, the map being free: what a program
on a five-channel part gives up is a stream, never an instance.

## The requests and the inputs

Any request reaches any channel: the multiplexer routes by number (table 55, 77
of them). No device header declares the numbers, so each peripheral's driver
publishes its own, `Usart<n>::dma_tx_request()`, `Tim<n>::dma_update_request()`
and their kin.

The 23 trigger inputs and the 23 synchronization inputs are the same list
(tables 56 and 57): 0 to 15 the EXTI's lines, 16 to 19 the multiplexer's own
events, 20 and 21 the LPTIMs' outputs, 22 the output compare of TIM14, which
needs no pad.

**On some dies the EXTI's inputs do not work.** ES0418 2.2.4 (STM32G071/081,
revision B, no workaround) and ES0487 2.2.4 (STM32G031/041, revision Z alone):
the inputs are wired to the lines' pending interrupts and not to the lines. The
generator then follows the level of the pending bit. Measured on the
STM32G071RB: five software events moved five words, the program clearing the
pending bit after each, and four edges on a pad with the event mask alone moved
none ([usart.md](usart.md)). On the STM32G031K8, revision Y, four pad edges
moved four words. ES0548 lists no such item for the STM32G0B1/C1,
where five software events moved nothing
([../st/dmamux_v1.md](../st/dmamux_v1.md)).

## On the bench boards

**STM32G0B1RE.** The versions' pages are measured here unless they name another
chip. The suites' USART is USART1 on PB6, which nothing may hold: it is on the net
`rx_tx` of the board's table (`test/st/nets_stm32g0.hpp`), whose other pad the
suites release.

**STM32G071RB.** One controller of seven channels. The engines, the block
streams, the player, the receive ring and the generators gave the STM32G0B1RE's
results on it.

**STM32G031K8.** One controller of five channels, and 8 KB of SRAM. With a
console on interrupts sharing the bus, samples a channel took of a running
timer arrived up to 2 ticks late: the channel's read waits for a CPU access in
flight.

### What the ST-LINK's virtual COM port carries

The board's own USART reaches every rate in the ladder; what the
ST-LINK's virtual COM port carries is another question, and only the host
can answer it.

| baud | board -> host (host verified) | host -> board (board verified) |
|---|---|---|
| 115200 | byte-exact, 7103 bytes | byte-exact, 1792 bytes |
| 460800 | byte-exact, 12000 bytes | byte-exact, 6210 bytes |
| 921600 | byte-exact, 12000 bytes | byte-exact, 11040 bytes |
| 2000000 | **corrupt from byte 6145** | **17963 of 18059 bytes wrong** |
| 3000000 | **7 bytes of 12000 arrived** | the host could not even pump a second chunk |

So this VCP is good to 921600 in BOTH directions and not to 2 Mbaud in
either. The board's own transmitter emitted its full window at every rate
including 3 Mbaud (12000 bytes in 39.66 ms = 302600 B/s, 101 % of nominal
- the arithmetic, not the wire), so the ceiling measured here belongs to
the BRIDGE and not to the USART or its engine. `hw_overruns` and the
frame counter stayed at ZERO throughout, at the good rates and the bad
ones alike, which says the corruption happens upstream of the receiver's
own error detection - the bytes that arrive are well-formed frames
carrying the wrong data.

So a Nucleo's console is good to 921600 both ways. It is why `brio stress`
declines a leg above that rate on such a port unless told `--beyond-vcp`: the
bytes a PC pumps at a rate the bridge does not carry are delivered after the
board has gone back to its own rate, and are read as commands.

## Not covered yet

The drivers' own gaps are on the versions' pages. This family's:

Driver gaps:

- **`Dma<n>::reset()` with two live controllers** is not refused (above).
- **`RCC_AHBSMENR.DMAxSMEN`**, the clock in Sleep, has no verb
  ([clock.md](clock.md) has the gap for the whole register group). A channel
  runs in Sleep with the bits at their reset values.

Implemented but not bench-verified:

- **the drivers in their present form, and both suites, on any STM32G0.** One
  run of each on the STM32G0B1CB would measure them; both are built for the
  STM32G0B1RE and the STM32G071RB too.
- **on the STM32G031K8**, the receive engine as a ring.
- **the held request of an I2C, an ADC and a DAC** across a release
  ([../st/bdma_v1.md](../st/bdma_v1.md), "Bench findings", has a USART's, an
  SPI's and a timer's).
