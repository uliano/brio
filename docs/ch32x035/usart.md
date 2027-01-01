# USART (CH32X035)

This document is for a programmer who needs a serial port on a CH32X035 or a
CH32X033: the console a program prints to, a line of commands, a byte stream to
another chip, or one of the shapes the peripheral offers (LIN, IrDA, a
smartcard, a synchronous master, one shared wire, mute mode). `Usart<n>` is the
instance, one function per register fact. `Uart<n, P, ...>` is the task over it
(a task, in brio, is a driver layer with state of its own, served from its
peripheral's interrupt, that an active object or `print` calls; an active object
is a component of a brio program with its own event queue, served one event at a
time by the kernel, [docs/learn/introduction.md](../learn/introduction.md)): a
byte transport with a ring each way, over which `util/line_reader.hpp` and
`print()` run ([design/serial.md](../design/serial.md)).

The block is version 1 of WCH's USART, and its driver and its document are the
version's: **read [../wch/usart_v1.md](../wch/usart_v1.md) first**, for what the
silicon does, the types and verbs, how the transport is used, the receive side,
the engine slots and the suite that judges it all. This page holds what the
CH32X035 decides around the block - its four ports, which part offers which,
their pads and DMA channels - and the measurements made on it.

The smallest use, the console on USART2's default column, PA2 and PA3, wired to
the probe's own serial on the evaluation board:

```cpp
using P = brio::Ch32x035Platform<>;
using Serial = brio::Uart<2, P>;          // USART2, PA2/PA3, 8N1, rings of 64 and 64
constexpr Serial serial;

BRIO_CH32_VECTOR(usart2_handler) { (void)Serial::isr(); }

Serial::init(clock, 115200);              // in main, after SysClock::init()
brio::print(serial, "hello", brio::crlf); // interrupts enabled
```

The version's page says what each line does. What decides correctness on this
family:

- **`init()` after the clock task's** ([clock.md](clock.md)): a port brought up
  on a chip still at its 8 MHz reset rate, under a 48 MHz clock type, speaks at
  a sixth of the rate asked until the clock task runs. Nothing refuses it.
- **An instance the part offers**: `Uart<1, P>` does not compile for the 20-pin
  CH32X035 parts.
- **The debug port's pads**: a column that uses one is refused by `init()`,
  false, while the probe owns them.
- **The vector's spelling**: `BRIO_CH32_VECTOR(name) { body }` is the one way to
  write a handler here ([platform.md](platform.md)). One left unbound is the
  startup code's spin.

## Documents of record

The CH32X035 reference manual V1.8: chapter 14; 8.3.2.1 for the remap columns,
9.2.3 for the DMA requests, 3.4.6 and 3.4.7 for the gates, table 7-1 for the
vectors. The CH32X035/X033 datasheet V1.7: the model table's count of ports per
part, table 2-1 for the pads each package bonds.

Code: `ch32x035/usart.hpp`, the family's table of facts and the names, over
`wch/usart_v1.hpp`. Family fixture: `test/family_ch32x035/usart.cpp` and the
units that must not compile, under `brio check ch32x035`. Test suite: the
version's, `test_wch_usart_v1`, which no CH32X035 has run
([../wch/usart_v1.md](../wch/usart_v1.md), "The suite").

## What the CH32X035 decides

**One clock.** USART1 answers on PB2 and USART2 to USART4 on PB1 (3.4.6, 3.4.7),
and all divide HCLK (14.3): the series has no bus prescaler. The top rate at 48
MHz is 3 Mbaud. The vectors are 32, 39, 42 and 43 (table 7-1).

**Every instance is a full USART** (14.1): the synchronous clock, the smartcard
and the flow-control pair are on each, so no verb is refused on one instance and
not on another.

**Which instances a part offers is read off its pads.** A column is a port's
where its TX pad may be driven, bonded and alone on its package pin, and its RX
pad is bonded:

| Part | Offered | The model table's count |
|---|---|---|
| CH32X035R8T6, C8T6, G8U6, G8R6 | USART1 to USART4 | 4 |
| CH32X035F8U6 | USART2, USART3, USART4 | 3 |
| CH32X035F7P6 | USART2, USART3 | 3 |
| CH32X033F8P6 | USART1 to USART4 | 4 |

The CH32X035F8U6's QFN20 bonds no USART1 column with both pads. The
CH32X035F7P6's count of three is not reachable: the only USART4 columns with
both pads bonded put TX on PC16 or PC17, which share their pins with PC11 and
PC10 on that package, and table 2-1's note 4 forbids both as outputs.

**On the 20-pin parts USART3 lives on the debug port**: its only bonded column
there is code 1, TX on PC18 and RX on PC19, SWDIO and SWCLK. The instance
exists, and a port on it is refused while the probe's is alive
([pin.md](pin.md)); measured, the gate and the remap field left as they were.

**The DMA channels** (9.2.3; the channel is the request, [dma.md](dma.md)):
USART1 transmits on channel 4 and receives on 5, USART2 on 7 and 6, USART3 on 2
and 3, USART4 on 1 and 8. An engine anywhere else does not compile.

**One wire is driven push-pull**, the only alternate output this series has,
where 14.5 asks for the pad "in output mode plus pull". The instance hears
another chip on that pad while the pad is an input, floating or pulled up, and
does not hear its own characters with the pad driven (both measured on the
CH32X035F8U6). So on a bus of two each end turns its pad between the function
and an input, and whose turn it is is the program's.

## The names

`ch32x035/usart.hpp` gives the version's templates the names a program writes,
with this family's vocabulary in them:

```cpp
template <uint8_t instance, typename P, uint16_t rx_size = 64, uint16_t tx_size = 64, UartFormat format = {},
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine, uint8_t remap = 0,
          UartOptions opts = {}, typename Placement = InFlash>
using Uart = ...;
```

`UartOptions` holds `half_duplex`, `rts`, `cts` and `rx_priority`. The table's
facts have names too: `usart_remap_valid(n, code)`, `usart_column_for(n, code)`
with the five pads, `usart_pads_for()`, `usart_column_on_debug_port()`,
`usart_dma_tx_channel(n)`, `usart_dma_rx_channel(n)`, `usart_bus_for()`,
`usart_gate_for()`, `usart_irq_for()`.

USART4 with even parity, and on its two DMA engines:

```cpp
using Checked = brio::Uart<4, P, 64, 64, brio::UartFormat{brio::UartBits::eight, brio::UartParity::even}>;

using Link = brio::Uart<4, P, 512, 256, brio::UartFormat{}, brio::DmaTxEngine<1>, brio::DmaRxEngine<8>>;
BRIO_CH32_VECTOR(usart4_handler) {
    if (Link::isr()) { brio::post<LinkLines>(brio::RxActivity{}); }
}
BRIO_CH32_VECTOR(dma1_channel8_handler) {
    if (Link::dma_isr()) { brio::post<LinkLines>(brio::RxActivity{}); }
}
BRIO_CH32_VECTOR(dma1_channel1_handler) { (void)Link::dma_isr(); }
```

**The placement.** `brio::InRam` as the last parameter runs the port's hot paths
from SRAM: `isr()`, and with a transmit engine `dma_isr()`, the block boundary.
What it buys is below.

```cpp
using Fast = brio::Uart<4, P, 512, 256, brio::UartFormat{}, brio::DmaTxEngine<1>, brio::DmaRxEngine<8>, 0,
                        brio::UartOptions{}, brio::InRam>;
```

## Bench findings

Measured on a CH32X035F8U6 at 48 MHz, USART4 on PB0 and PB1 wired to a CH32V006,
with a transport whose registers were reached by accesses of 16 bits, whose
transmit engine sent the ring's last byte too, and whose vector took an errored
or unmoved entry another way; no chip has run this driver in its present form.
The figures are what the silicon did, and no program in the tree repeats them.
The ones that count entries, cycles or the instant of an edge are that
transport's: today a run ends with one more entry of the USART's vector ([the
version's page](../wch/usart_v1.md), "The engine slots").

The timed ones were taken against a CH32V006K8U6 on its 24 MHz crystal doubled.
Against a chip on its own RC oscillator a span is the ratio of two that wander:
two runs back to back that should read alike came up to 1051 ppm apart.

### The frame and the modes

- **The divisor counts HCLK**: 417 for 115200 at 48 MHz, which gives 115108
  baud, and 16 for 3 Mbaud. The console reads clean at every rung of the clock's
  ladder, down to a divisor of 26 at 3 MHz ([clock.md](clock.md)).
- **A character alone** took 4400 cycles from the write of DATAR to TC at
  115200, 10.55 bit times (10.67 to 10.83 on another board): the first bit waits
  for the transmitter's bit clock.
- **A run against its wire time**, in thousandths of the time at the rate asked:
  1001 at 115200 on the console, 1000 at 115200 and at 1 Mbaud and 1001 at 3
  Mbaud on USART4. With the receive pad floating the 3 Mbaud run took 2054, the
  receiver's invented characters taking the core: pull an unused RX up.
- **The break**: SBK took itself down 4347 cycles later at 115200, 10.4 bit
  times (10.2 to 11.1 on another board).
- **PE under a receive channel**: a character with a parity error leaves PE
  standing although the channel read DATAR; with a read of STATR behind it PE is
  down after the next, clean character, and with none it is still up.
- **IDLE under a receive channel, one character at a time**: groups of one,
  STATR read once after each, show IDLE 1 0 1 0 1; groups of two show it every
  time. The read that found IDLE down armed no clear.
- **A character that completes between the read of STATR and the read of DATAR
  is lost, its overrun cleared unseen**: two gapless runs in five at 3 Mbaud
  lost one with a time stamp taken between the two reads, and none with DATAR
  read first.
- **The HSI against a crystal**: -2480 to -2706 ppm at the factory calibration,
  over three sessions; a trim step is 116 to 118 kHz in the mean, 71 to 183 each
  ([clock.md](clock.md)).

### On a wire to a second chip

- **The rates**: sixteen bytes echoed equal at 115200, 921600, 1, 1.5, 2, 2.4
  and 3 Mbaud, and 2000 gapless characters timed within 500 ppm of the HSI over
  BRR at each.
- **The interrupt receiver's ceiling is where its vector runs**: a gapless run
  of 256 arrives whole at 2 Mbaud from the flash; at 2.4 with the port's body in
  SRAM (`InRam`, 518 bytes for a port with engines); at 3 with the vector itself
  in SRAM (`.fast_text`, [platform.md](platform.md), "A handler in SRAM"). The
  console's handler measured 145 cycles from the flash and 66 from SRAM.
- **The receive engine at 3 Mbaud**, the wire's own top at 48 MHz: 8192 gapless
  characters at every rate from 1 Mbaud on, whole and in order, two USART
  interrupts a burst and the ring's two marks a lap. An echo of 256 bytes on
  both engines at 3 Mbaud came back whole.
- **The transmit engine's block boundary**, 4096 characters through a ring of
  256 against a polled run: from SRAM gapless to 3 Mbaud, 129 to 132 cycles of
  body (154 at most), 356 bytes of SRAM, some 15 to 20 cycles to spare; from the
  flash 285 to 289 cycles (308 to 324 at most), gapless to 1.5 Mbaud, and 12 to
  20 cycles of idle line a block at 2 Mbaud, 47 to 57 at 2.4, 98 to 107 at 3.
- **The formats**: 8N1, 8E1, 8O1, 7E1, 7O1, 9N1, 8N2, 8N0.5 and 8N1.5 echoed
  equal at 115200; half a stop bit and one and a half timed as characters of 19
  and 21 half bits.
- **The receiver**: six odd characters into an even receiver raise PE six times;
  0x00 characters off by up to 5 per cent either way are clean, FE from -6, a
  fast sender's raising none up to +8. Low pulses of up to half a bit are no
  start bit, three quarters of one is, with NE. A run of eight read late leaves
  ORE with RXNE, DATAR keeping the first. A break of 20 bit times is one
  character, FE, 0x00. One cell of 0x00 stretched survives to +40 per cent of a
  bit and fails from +50.
- **The modes**: mute mode woken by an address among three groups and by an idle
  line; IrDA between two codecs at 115200, and in low-power mode at PSC 26 at
  9600 and 115200; a 13-bit break raises LBD at both lengths, a 9-bit low at
  neither, a 10-bit one not at 11.
- **Errors under the receive engine**: eight characters in a row with a low stop
  bit, all stored, FE counted four, eight entries. With a read of STATR added to
  every entry that waits for a character, none of the eight.
- **The ring's rank**: 8192 characters at 3 Mbaud into the ring at the highest
  level beside 2 KB copies back to back on a lower channel number at the lowest:
  nothing lost. With `rx_priority = low` the run broke at its second byte: a tie
  the lower number wins, and a copy's 3000 cycles against a character's 160.
- **The vector's two guards**, a copy starving the ring under the far chip's
  burst: an overrun with nothing to take, three entries (four against the
  crystal), the overrun and the gap counted once; a channel starved for 8.2 ms,
  256 or 257 entries, given up once, one fault counted, started again by the
  consumer's look. The next burst after each whole.
- **A receive request left standing across `release()`**: the ring empty after
  the next `init()`, the next burst whole; with the reset left out the channel
  moves one item with nothing on the wire ([dma.md](dma.md), "A released
  requester").

`usart_peer` on this chip is the instrument of another board's suite. Its clock
is an RC oscillator, so it is calibrated by the board it serves: a gapless run
at 1 Mbaud, timed, moves HSITRIM to the nearest step, and the rate measured
there is kept for every divisor and every edge ([clock.md](clock.md)). Its echo
is 28 instructions a character and holds 3 Mbaud. Its waveforms are TIM1's
complementary outputs on PB0 and PB1, lists of edges streamed by DMA
([tim.md](tim.md)), USART4 moved to its column 1 meanwhile.

## Not covered yet

The version's gaps are on [its page](../wch/usart_v1.md). This family's own:

- **The clock on CK and the sense of LBCL**: 14.10.5 says the opposite of what
  the CH32V203 was measured to do, and no CH32X035 was measured. The 20-pin
  packages bond no CK pad of USART4.
- **The smartcard's guard time and NACK, and the flow-control pair**: their pads
  are not on the CH32X035F8U6.
- **The run copy's crossover** (`copy_crossover`, 16 bytes, used under a
  transmit engine alone): no copy was timed on this part.
- **A seven-bit frame's byte, and a parity error in full duplex**, measured on
  the CH32V203C8T6 and the CH32V303CBT6 alone ([their
  page](../ch32vx03/usart.md)).
- **USART1 and USART3, and the other packages' columns**: a board of another
  package would measure them.

Implemented and not run on a board in this form: everything, until a board has
run the suite.
