# USART (CH32V203, CH32V303)

This document is for a programmer who needs a serial port on a CH32V203 or a
CH32V303: the console a program prints to, a line of commands, a byte stream to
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
CH32V203 and the CH32V303 decide around the block - their ports, two buses,
vectors, pads, DMA channels and the CH32V303's later lots - and the measurements
made on them.

The smallest use, the console on USART1's PA9 and PA10, which both bench boards
wire to the probe's own serial ([README.md](README.md), "Serial console"):

```cpp
using P = brio::Ch32vx03Platform<>;
using Serial = brio::Uart<1, P>;                 // USART1, PA9/PA10, 8N1
constexpr Serial serial;

BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }

Serial::init(clock, 115200);                     // in main, after SysClock::init()
brio::print(serial, "hello", brio::crlf);        // interrupts enabled
```

The version's page says what each line does. What decides correctness on this
family:

- **The clock task first** ([clock.md](clock.md)). USART1 counts PCLK2, which a
  144 MHz clock type claims at 144 MHz, and every other port PCLK1, which this
  stratum caps at 72. A port brought up while the chip still runs every bus on
  its 8 MHz reset rate speaks at the ratio of the two rates until the clock task
  has run: USART1 at an eighteenth of the rate asked, a port on the PB1 bus at a
  ninth (worked out, not measured). Nothing refuses it.
- **The slow end of the divisor.** 65535 is the most BRR holds: from a 144 MHz
  bus 1200 baud asks for 120000, and `init()` answers false.
- **The vector's spelling.** `BRIO_CH32_VECTOR(name) { body }` is the one way to
  write a handler here ([platform.md](platform.md)). In the CH32V303's images
  with the hardware prologue its body must do no floating-point work; `isr()`
  does none, and `brio check ch32vx03` fails an image whose handler reaches one.
- **An instance the part offers.** `Uart<1, P>` does not compile for a
  CH32V203F6, whose package bonds neither pad pair of USART1.
- **A sleeping program.** In a sleep of any depth no bus master but the core
  gets a cycle on this family, so an enabled DMA channel keeps the core awake
  ([sleep.md](sleep.md)): a receive engine's runs from `init()` to `release()`.

## Documents of record

The CH32FV2x_V3xRM reference manual V2.3: chapter 18, with the notes of 18.10.1,
18.10.4 and 18.10.8 for the lot's registers; 3.4.7 and 3.4.8 for the gates and
the two buses; 11.2.3's tables 11-2 to 11-6 for the DMA requests; 9.5.1 and
table 9-2 for the vectors; tables 10-23 to 10-31 for the pads' columns
([pin.md](pin.md)). Three of its classes are read here: CH32V20x_D6 for every
CH32V203 up to the CH32V203C8, CH32V20x_D8 for the CH32V203RB, CH32V30x_D8 for
the CH32V303. The CH32V203 datasheet V2.8 (table 2-1, the pin tables of 3.2) and
the CH32V303 datasheet V3.5 (table 2-1-1, 3.2 and 3.3) say which ports a part
has.

Code: `ch32vx03/usart.hpp`, the family's table of facts and the names, over
`wch/usart_v1.hpp`. Family fixture: `test/family_ch32vx03/usart.cpp` and the
units that must not compile, under `brio check ch32vx03`. Test suite: the
version's, `test_wch_usart_v1`, which no CH32V203 and no CH32V303 has run
([../wch/usart_v1.md](../wch/usart_v1.md), "The suite"). `test_vx03_dma_serial`
holds the letters that stage the DMA controller under a serial port.

## What the CH32V203 and the CH32V303 decide

**The instances** are the data sheet's table: a mask (`device::has_usart(n)`)
and not a count.

| Part | Ports |
|---|---|
| CH32V203F6 | USART2 alone |
| the other packages below the CH32V203C8 | USART1, USART2 |
| CH32V203C8, CH32V203RB | USART1 to USART3 and the fourth |
| the 128 KB CH32V303 | USART1 to USART3 |
| CH32V303RC, CH32V303VC | USART1 to USART3, UART4 to UART8 |

**The fourth port is a USART on the CH32V203C8 alone** (chapter 18's opening,
and that part's pin table, which brings out USART4_CK, CTS and RTS). On the
CH32V203RB and every CH32V303 it is a UART with TX and RX, and so are the fifth
to the eighth everywhere (`device::usart_full`). A UART has no synchronous
clock, no smartcard and no flow-control pair: the verbs and options that need
one do not compile on it. Measured on the CH32V203C8T6: the fourth port's CK pad
carries a clock.

**The registers** of UART5 follow UART4's at 0x4000 5000; UART6, UART7 and UART8
sit below USART2's, at 0x4000 1800, 0x4000 1C00 and 0x4000 2000 (tables 18-6 to
18-9), with their gates at PB1PCENR's bits 6 to 8 (3.4.8). Measured on the
CH32V303VCT6: UART5 to UART8 each opened by its gate, its divisor read back, a
byte read off its transmit pad and one made on its receive pad.

**Two buses.** USART1 is on PB2 and divides PCLK2, the others on PB1 and divide
PCLK1. At 144 and 72 MHz the tops are 9 and 4.5 Mbaud. `set_baud()`, `prepare()`
and `commit()` take the core clock and derive the bus's.

**The vectors** are 53 to 55 for USART1 to USART3 on every class; UART4 is 61 on
the CH32V20x_D6, 66 on the D8 and 68 on the CH32V303, whose UART5 is 69 and
UART6 to UART8 87 to 89. Measured on the CH32V303VCT6: a transmission complete
reaches each of 68, 69 and 87 to 89.

**The pads are AFIO's columns**, the `remap` parameter: TX, RX, CK, CTS and RTS
move together. UART4 reads another table on each class: the CH32V203C8's default
pads are PB0 and PB1 and its second column PA5, PB5, PA6, PA7 and PA15; the
column that starts at PC10 and PC11 is the CH32V20x_D8's and the CH32V303's
(table 10-26), with PB0 and PB1 the second. UART5 to UART8 default to PC12/PD2,
PC0/PC1, PC2/PC3 and PC4/PC5. USART2's second column (PD5, PD6) is refused on
the D6, and so is a column whose TX or RX the package does not bond.

**Two columns land on the debug port's pads**: USART3's code 2 (PA13, PA14) and
UART8's code 1 (PA14, PA15). `init()` refuses them while the two-wire port is
the probe's - false, nothing written; measured on the CH32V303VCT6 with the
probe on. `Afio::disable_debug_port_until_reset()` gives the port up first, and
the probe is lost until the next reset.

**The DMA channel is the request** ([dma.md](dma.md)), and an engine anywhere
else does not compile (tables 11-2 to 11-6):

| Port | Transmit | Receive |
|---|---|---|
| USART1 | DMA1 channel 4 | DMA1 channel 5 |
| USART2 | DMA1 channel 7 | DMA1 channel 6 |
| USART3 | DMA1 channel 2 | DMA1 channel 3 |
| the fourth, CH32V203 | DMA1 channel 1 | DMA1 channel 8 |
| UART4, CH32V303 | DMA2 channel 5 | DMA2 channel 3 |
| UART5, UART6, UART7, UART8 | DMA2 channels 4, 6, 8, 10 | DMA2 channels 2, 7, 9, 11 |

A receive ring on the CH32V303's DMA1, whose address counter turns at 64 KB, is
aligned to its own size.

### The lot's four features (the CH32V303's)

Four things the chapter gives the CH32V30x_D8 "with the penultimate sixth digit
of the lot number not being zero", which no register states and the part number
does not carry:

- **CTLR4 (18.10.8)**: CHECK_SEL holds the parity bit at one (MARK) or at zero
  (SPACE) instead of computing it, and MS_ERRIE is the interrupt of a received
  bit that did not hold that level.
- **CTLR1's M_EXT (18.10.4)**: a word of seven, six or five data bits.
- **STATR's MS_ERR and RX_BUSY (18.10.1)**: that error, read and cleared as PE
  is, and a receiver in the middle of a character.

The verbs that name one do not compile on a CH32V203. On a CH32V303 they ask the
die. M_EXT is a field of a register every die has: `short_word()` writes it,
reads it back, and puts it back to zero where the die did not keep it. CTLR4 is
a register of its own, and an absent one can answer as a mirror of another
([opa.md](opa.md) has a case), so `ctlr4_present()` reads the word first - the
real register holds nothing outside its three bits - and then writes it on a
disabled port alone, compares every other register of the block before and
after, and puts the block back through its reset line where one moved. The
answer is kept per instance. MS_ERR and RX_BUSY read zero on a die without them.

**The CH32V303VCT6 measured here has none of the four.** CTLR4's address read 0
on USART2 and on UART4, the written word came back 0 and moved nothing else in
either block; M_EXT kept no code; RX_BUSY read clear in 94953 polls while a
character arrived at 1200 baud. The wire agrees, which tells an absent register
from a write-only one: with CTLR4 stored raw, zero bytes reached a far even
receiver under MARK and a far odd one under SPACE with no parity error, the bit
computed as without the register; with M_EXT's five-bit code stored raw zero
words arrived as zero bytes, eight bits long. It is the lot this die's other
lot-keyed registers said it is ([README.md](README.md)).

**The CH32V303CBT6 has all four.** The probe answers present on USART2 and on
USART3 and leaves every other register of each block as it found it. M_EXT keeps
a seven-bit word on both, and seven- and five-bit words reach a far 8N1 receiver
with their top bits the stop bit's ones. RX_BUSY read set in some 50800 of 94940
polls while a far character arrived and clear after it. Far 8E1 characters under
MARK raise MS_ERR on every zero byte and never on 0x01, under SPACE on every
0x01 and never on a zero byte. Its transmitter does not hold the level where the
frame has a parity bit: a zero word's low run on USART2's pad was 10 bits in 8E1
under MARK (CHECK_SEL stored before or after UE alike), 9 in 8O1 under SPACE and
9 in 7E1 under MARK, each the run of the computed bit, and a far even receiver
flagged no error under MARK. It holds the level in a word of nine bits with no
parity (9 bits low under MARK, the ninth at one).

## The names

`ch32vx03/usart.hpp` gives the version's templates the names a program writes,
with this family's vocabulary in them:

```cpp
template <uint8_t n, typename P, uint16_t rx_size = 64, uint16_t tx_size = 64, UartFormat format = {},
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine, uint8_t remap = 0, UartOptions opts = {}>
using Uart = ...;
```

`UartOptions` holds `half_duplex`, `rts`, `cts` and `rx_priority`;
`UsartMarkSpace` and `UsartShortWord` are the lot's vocabulary. The table's
facts have names too: `usart_remap_valid(n, code)`, `usart_column_for(n, code)`
with the five pads, `usart_pads_for()`, `usart_column_on_debug_port()`,
`usart_dma_tx_slot(n)` and `usart_dma_rx_slot(n)` with the controller and the
channel, `usart_bus_for()`, `usart_gate_for()`, `usart_irq_for()`. `Usart<n>`
adds `bus`, `pads`, `dma_tx_slot`, `dma_rx_slot`, `dma_tx_channel` and
`dma_rx_channel`. No port of this family takes a placement.

Even parity with the flow-control pair, on the second column of the CH32V203C8's
fourth port:

```cpp
constexpr brio::UartOptions link_opts{.rts = true, .cts = true};
using Link = brio::Uart<4, P, 64, 64, brio::UartFormat{.parity = brio::UartParity::even},
                        brio::NoDmaEngine, brio::NoDmaEngine, 1, link_opts>;   // TX PA5, RX PB5, CTS PA7, RTS PA15
```

Both engines on UART4 of a CH32V303, on DMA2:

```cpp
using Far = brio::Uart<4, P, 256, 256, brio::UartFormat{}, brio::DmaTxEngine<2, 5>, brio::DmaRxEngine<2, 3>>;
BRIO_CH32_VECTOR(uart4_handler) { (void)Far::isr(); }
BRIO_CH32_VECTOR(dma2_channel5_handler) { (void)Far::dma_isr(); }
BRIO_CH32_VECTOR(dma2_channel3_handler) { (void)Far::dma_isr(); }
```

On a CH32V303 the vector of a port with a transmit engine is no leaf
([platform.md](platform.md)): its `isr()` starts the blocks and calls out. Bind
it with `BRIO_CH32_VECTOR` as here, not with `BRIO_CH32_LEAF_VECTOR`, which
`brio check` refuses for it. A console without engines is a leaf.

The synchronous clock, on a full USART, and the held parity bit, asked of the
die with the port disabled:

```cpp
using Clocked = brio::Usart<4>;      // a full USART on the CH32V203C8 - a compile error elsewhere
Clocked::transmitter(false);
Clocked::receiver(false);            // CPOL, CPHA and LBCL want both clear
(void)Clocked::synchronous({.clock_idle_high = false, .last_bit_clock = true});
// the CK pad is the program's to hand over: brio::usart_column_for(4, 1).ck is PA6 there

using U = brio::Usart<2>;            // on a CH32V303: the verbs of a later lot compile nowhere else
(void)U::configure({.parity = brio::UartParity::even}, brr);
if (U::mark_space(brio::UsartMarkSpace::mark)) {    // false: this die's lot has no CTLR4
    (void)U::mark_space_interrupt(true);
}
U::enable(true);
```

## Bench findings

Measured at 144 MHz on each board's crystal, PCLK2 at 144 and PCLK1 at 72, with
a transport whose registers were reached by accesses of 16 bits, whose transmit
engine sent the ring's last byte too, and whose vector took an errored or
unmoved entry another way; no chip has run this driver in its present form. The
figures are what the silicon did. The ones that count entries, cycles or the
instant of an edge are that transport's: today a run ends with one more entry of
the USART's vector ([the version's page](../wch/usart_v1.md), "The engine
slots"). `bench_vx03` and `test_vx03_dma_serial` still take the measurements a
line gives them; the others have no program in the tree.

### The frame and the modes

Both parts gave the same numbers, on USART2, unless a line names one
(CH32V203C8T6 and CH32V303VCT6).

- **The bit is the divisor**: a start bit lasts BRR bus clocks, to the timer's
  own count, at 9600, 115200, 921600 and 3 Mbaud. Every standard rate from 1200
  to 3 Mbaud comes out within one per mille of what was asked on both buses, but
  for 1200 from the 144 MHz one.
- **A run of characters against its wire time**, by the core's counter (a loop
  alone cannot tell a wrong bus rate, both ends dividing one bus), in
  thousandths of the time at the rate asked: 1006 for 16 characters at 9600,
  1000 at 115200, 998 at 921600, 1000 at 3 Mbaud; 1000 to 1001 through the
  interrupt transmitter and the transmit engine at 115200 and 1 Mbaud. 998 is
  the divisor's rounding (78 gives 923077 baud).
- **The word on the wire**: a zero word is nine bit times low for 8N1 and 7E1,
  ten for 8E1 and for nine bits. The gap between two is one bit under the stop
  codes of 1 and 0.5, two under those of 2 and 1.5.
- **TE's idle frame**: the first character after the enable waits 1146 us for
  TXE at 9600, where a frame is 1042; written to a busy transmitter TXE comes
  back 1041 us later, to an idle one 104, and TC a whole frame after that.
- **IDLE rises once** behind a character and not again until RXNE has been set.
- **Mute mode** wakes on an idle line, and on a word of nine bits with this
  node's address and not on another's; both notes of 18.10.4 are real.
- **The break** is ten bits of low, thirteen in LIN mode (150000 and 195000
  timer clocks at 9600). The detector raises LBD at ten and not at nine, with
  LBDL at eleven and not at ten.
- **After an SBK break the transmitter sends its last character again**
  (CH32V203C8T6).
- **IrDA's pulse** is 2814 timer clocks for the 2812 of 3/16 of a bit at 9600,
  and 1200 for three periods of the prescaled clock at a prescaler of 200. The
  encoder pulses high on a line that rests low, the decoder takes low pulses on
  one that rests high.
- **The synchronous clock**: eight characters give 112 transitions with LBCL
  clear and 128 with it set; CPOL is the pad's idle level; CPHA moves nothing on
  the pad. A clocked character with the receive line idle raises no RXNE.
- **The card's clock**: 9606 or 9607 transitions in a window of 800 us, 6 MHz
  for a prescaler of 6 at 72 MHz, running while nothing is sent and still with
  TE clear.
- **One wire with no resistor on it** is held by nothing between characters,
  this family's pads having no pull in an output mode (10.2.7): the pad's low
  run and the character the instance hears back wander from one run to the next.
- **The flow-control pair**: CTS high holds the next character in DATAR and a
  low level lets it out; RTS is low while the receiver can take one, high while
  one waits. Each change of CTS raises its flag.
- **A stale CTSIE spins the vector.** With it armed and the CTS pad moved by
  software the handler was entered without end although it cleared the flag
  every time; whether the source stood or the line bounced under its pull was
  not told apart. Drop the enable in the handler.

### The pair: what a second chip measures

The CH32V203C8T6's USART3 on its default column (PB10, PB11) crossed to UART4 on
the CH32V303's second column (PB0, PB1), both on PCLK1 at 72 MHz, each board on
its 8 MHz crystal. Each chip was judged by the other, which no loop can do. The
numbers came from both directions unless one is named.

- **The two crystals agree to a few ppm**: 4000 gapless characters at 1 Mbaud
  read -9 to -3 ppm one way and +1 to +6 the other, each span good to 35 ppm.
  Either die on its HSI would read 3000 ppm and more ([clock.md](clock.md)).
- **Every rate is PCLK1 over BRR on the wire, 9600 baud to 4.5 Mbaud**, the top:
  sixteen bytes echoed exact at 9600, 115200, 921600, 1, 2, 3, 3.6 and 4.5
  Mbaud, and gapless runs within 33 ppm of the divisor's figure (+1593 to +1611
  at 921600, for +1602).
- **The half stop codes are sent as whole ones**: the 0.5 code's span within 8
  ppm of the 1 code's, the 1.5 code's within 3 of the 2 code's.
- **The receiver's tolerance**: 0x00 characters at 9600 clean from -4 % to +5 %,
  broken from +6 % (NE and wrong data) and from -5 % (FE), on both receivers.
  18.3 promises 3 %.
- **The start bit's filter**: a low pulse of half a bit is none, one of three
  quarters is one, with the character it begins.
- **The sampling, and its rule left open.** One low pulse walked across a data
  bit at 9600 finds three sensitive instants a sixteenth apart, the first
  between 37 % and 44 % of the bit, the three moving together by up to a
  sixteenth from one burst to the next. A pulse over all three flips the bit
  with no NE, one over none changes nothing, one over one or two raises NE - and
  which way the bit then goes is not the three samples' majority in every case:
  on the CH32V203C8T6 a 1 % pulse over the first or the last instant alone
  flipped it and one over the middle kept it, and a 14 % pulse over the first
  one or two flipped it in seven runs of ten there and in four of ten on the
  CH32V303VCT6.
- **The errors**: a parity bit the other way raises PE on every character, the
  byte delivered; a low stop bit raises FE with the data intact; a run of eight
  read late leaves ORE with RXNE, DATAR keeping the first; a break of nine bits
  is seen at neither length, thirteen at both, ten not at eleven.
- **One wire with a second chip on it**: HDSEL on the TX pad, an
  alternate-function open drain with TE clear, hears the far chip's characters
  at 9600, 115200 and 1 Mbaud; this end's 0xF0 with 0x3C pulled into it is read
  as 0x30.
- **IrDA** between the two codecs at 115200, and **mute mode** woken by an
  address among three groups and by an idle line.
- **The receive engine at 4.5 Mbaud**: 450000 bytes a second for a second, in
  sequence, no overrun, no error, no fault, two entries a 512-byte lap.
- **Errors under the receive engine**: eight characters with a low stop bit, two
  bit times or twelve apart: all stored in order, FE counted four. A burst of
  one character told three times of three. With a read of STATR added to every
  entry that waits for a character, the same run counted one of eight.
- **UART4's engines on DMA2** (CH32V303VCT6): four kilobytes each way at 921600,
  every byte in order and nothing counted.
- **A write of DATAR leaves PE standing**: 1024 odd characters at 115200 into an
  even receiver that transmitted back to back, with a write between the error
  and the receiver's status read: PE stood on 1024 of 1024, ten runs on the
  CH32V203C8T6 and ten on the CH32V303CBT6. The transport counted 1024 and
  delivered none.
- **DATAR returns the received parity bit**: 0x15A for a 0x5B in 8E1, 0xDB in
  7E1, ten runs on each part; and a 7E1 transport delivered 32 of 32 as 0x5B.
- **The transmit room and edge**: 48 bytes written with interrupts masked leave
  the room at 15 of 63 and the capacity again after the wire; `tx_drained()`
  reads false before, then true once - through the interrupt transmitter and the
  transmit engine alike.

### The transport on one board

The CH32V203C8T6's USART2 crossed to its fourth port, unless a line names
another chip.

- **Errors under the receive engine**: 120 data bytes with 14 breaks between
  them: every byte delivered in order, the breaks stored as the 0x00 characters
  they are, FE counted 14. Two breaks back to back count 1, three count 2. The
  interrupt receiver drops each break's character and counts it: 40 of 40 bytes
  read between the breaks, FE 10 for 10, ten skips.
- **`tx_idle()` is the wire's**: its first true lands 1261 to 1344 timer clocks
  after the last stop bit starts at 115200 (a bit is 1250) and 154 to 223 at 1
  Mbaud (a bit is 144), 158 to 325 on the CH32V303CBT6, on both transmitters.
- **The burst edge**: a burst of 16 told 13497 cycles after its last stop bit at
  115200 (1.0 character), 1705 at 1 Mbaud and 497 at 4.5 Mbaud (1.5); two USART
  interrupts a burst and one of the channel a half lap, each of 165 to 190
  cycles (`bench_vx03` letter u). The interrupt receiver is one entry a byte of
  about 150. Transmit is wire-bound through either path at 115200, 1 and 4.5
  Mbaud.
- **Against the vendor**: WCH's idle-line example (`USART_Idle_Recv` of its
  CH32V20x kit) on the same bursts takes one interrupt of 324 cycles for a short
  burst and three of 2144 for 256 bytes, copying every block inside the handler,
  where the transport took three of 434, the consumer reading the channel's ring
  in place; its edge lands at the same character.
- **The run copy's crossover**: the byte loop is 7 cycles a byte on both parts,
  117 for 16 bytes and 145 for 20; `memcpy` with the two ends aligned alike 71
  and 79 on the CH32V203, 56 and 63 on the CH32V303, and with the destination a
  byte past a word 143 and 134, 119 and 119. So `write_bulk()` takes `memcpy`
  from 20 bytes on.

### The DMA controller under a serial port

`test_vx03_dma_serial`, on both parts: USART2's ring fed by the fourth port on
the CH32V203C8T6, UART4's ring on DMA2 fed by the far chip on the CH32V303VCT6.

- **A receive channel that never takes the character**, frozen by another
  peripheral's held request: 256 entries of the vector, the overrun's and 255 of
  the wait, the channel given up with one fault counted, the program running on;
  with the request let go the consumer's next look started the ring again and
  ten characters arrived whole. Given up again, released and opened with no look
  between, the next burst arrives whole.
- **An overrun at a message's tail**, a copy starving the ring under the last
  characters: ORE up and RXNE down, three entries of the vector, no channel
  given up, the overrun and the gap counted once, the bytes that landed before
  it in order, the next message whole. Without the read of DATAR that clears it:
  256 entries, a live channel given up, and the next message lost as well.
- **A character's request outlives the CPU's read of DATAR**: a character landed
  while a copy starved the ring, and the CPU read STATR and DATAR under it; the
  channel, let go, stored that character all the same.
- **A ring whose vector is held past a lap**: 512 bytes at 1 Mbaud with every
  interrupt masked for 7680 us from just before a wrap. Counting the full mark
  alone, 3584 bytes were read with one gap of 512 and no skip counted; counting
  both marks every gap was a counted skip, ten runs of ten. Half a lap at that
  rate is 2.56 ms.
- **The ring against a copy** of 2 KB back to back on a lower channel: 16 KB at
  1 Mbaud and 64 KB at 4.5 Mbaud, every byte in order, the copy at 0.92 to 1.00
  of its rate alone. With `rx_priority = low` some nine hundred overruns in 8 KB
  at 1 Mbaud and the vector entered 145 to 155 thousand times in 85 ms.

## The peer: usart_peer

`usart_peer` is this part's program for a second board's suite: it answers a
protocol over the link and measures what the other end sends. It runs on USART3
with TIM2 on its code 10 (channels 3 and 4 on PB10 and PB11, DMA1's channels 1
and 7) on the CH32V203C8, and on UART4's second column with TIM3 on its code 00
(PB0 and PB1, DMA1's channels 2 and 3) on the CH32V303RC and VC. It runs the
crystal at 144 MHz, states its rates from its divisor, and refuses what the link
or the die has not got: a one-wire transmitter, the synchronous modes, the five-
and six-bit words, twice the sampling.

What the silicon taught it, on both chips:

- **An enabled transmitter owns its pad.** With a timer's channel enabled on the
  same pad, a port with UE and TE set holds it at its own level; with TE or UE
  clear, or the port in reset, the timer drives it; with neither driving, the
  CH32V303's pad reads low and the CH32V203's high. So the waveform engine parks
  the pad as an output high, forces the timer's channel high on a running
  counter, clears TE, and only then hands the pad to the alternate function; the
  way back is the same steps reversed.
- **No low pulse as TE rises**: the pad sampled every 8 cycles for 228 us across
  a hand-over, TE set before or after the alternate function: no low sample in
  4096.
- The timer's own facts are [tim.md](tim.md)'s.

| Offer | Answer |
|---|---|
| DATAR, one level, polled | the peer's loops: no interrupt, nothing masked; 14 instructions a character received, 22 echoed, two and four accesses to the block; DATAR read ahead of the first and the last character's time stamp |
| the timer's toggle mode with CCxDE (15.4.7) | the waveform engine: a list of edges streamed by DMA into CHxCVR, one beat an edge, no CPU between; 640 edges at most, 16 cycles between two |
| one-pulse mode with PWM mode 1 (15.3.10) | the glitch: one pulse exact to a count |
| a timer's update writing BSHR | declined: a fixed sample rate is some hundred entries a bit for a 1 % pulse, where the list costs one an edge |
| SBK | declined: ten or thirteen bits only, and the character repeated behind it |
| CTLR2.STOP's four codes | served as the register takes them; the halves leave as whole stops |
| IREN, IRLP and the prescaler | served |

The echo holds at 4.5 Mbaud, a character every 320 core cycles.

## Not covered yet

The version's gaps are on [its page](../wch/usart_v1.md). This family's own:

- **The receiver's bit under partial noise**: which way it goes when a pulse
  covers one or two of the three instants is not settled by one pulse a
  character of an unknown phase.
- **The synchronous mode and the smartcard on a CH32V303**: letters `k` and `m`
  of the suite judge them on USART2, whose CK is PA4; no run has been made.
- **The smartcard's data path** with a card, and **a synchronous slave** in step
  with the clock.
- **The debug port's columns once the port is given up**: the refusal is
  measured, the other side of it is not.

Implemented and not run on a board in this form: everything, until a board has
run the suite.
