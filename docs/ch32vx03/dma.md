# DMA (CH32V203, CH32V303)

The DMA controllers of the CH32V203 and the CH32V303 are version 1 of ST's basic
DMA, under WCH's register names. Their driver and their document are the
version's: **read [../st/bdma_v1.md](../st/bdma_v1.md) first**, its section "On
a CH32" above all, for the engines, the examples, the rules of calling and what
a block costs. This page holds what this family decides around the block: how
many controllers and channels a part has, which request is wired to which
channel, the 64 KB rule of one controller, what Sleep does to a channel, and
what each bench board showed.

A program includes `ch32vx03/dma.hpp` and writes `Dma<c>`, `DmaChannel<c, ch>`
and the five engines, `DmaTxEngine<c, ch, Elem>`, `DmaRxEngine<c, ch, Elem>`,
`DmaCopyEngine<c, ch>`, `DmaLoopEngine<c, ch, Elem>` and `DmaPingPongEngine<c,
ch, Elem>`. **Every name says its controller first**: on the CH32V303 a channel
number alone names two channels. The smallest use, a fill and a copy (`saved`
the program's own array of 1024 words):

```cpp
using Copier = brio::DmaCopyEngine<1, 1>;
Copier::arm();                                   // once: the gate, the mode
BRIO_CH32_VECTOR(dma1_channel1_handler) { (void)Copier::service(); }

alignas(4) uint32_t frame[1024];
static const uint32_t black = 0;
(void)Copier::fill(frame, &black, 1024);         // 1024 word beats
while (Copier::busy()) { }
(void)Copier::copy(frame, saved, 1024);
```

Five facts of this page decide whether a program works:

- **The channel is the request.** Each peripheral's request reaches one channel
  of one controller, and a transport refuses, while the program compiles, an
  engine on any other.
- **Each channel's vector is the program's to bind**, as `BRIO_CH32_VECTOR(name)
  { body }`. An unbound one is the startup code's spin loop at the channel's
  first interrupt. On the CH32V303 the binding is by default a naked trampoline
  whose body must do no floating-point work; no body here does, and `brio check
  ch32vx03`'s vector guard fails an image whose body reaches such an instruction
  ([platform.md](platform.md)).
- **A block that crosses 64 KB is refused on the CH32V303's DMA1**: `copy()` and
  the engines' `start()` answer false and start nothing.
- **A program with a channel running does not sleep.** The engines see to it.
- **A wait on a block reads RAM, not a peripheral**, or the core starves the
  channel it waits for ("Awake, a core reading a peripheral" below).

## Documents of record

The CH32F/V20x_V30x_V31x reference manual V2.3: 11.1 for what a channel may
reach, 11.2.1 for the channel and its three outcomes, 11.2.2 and table 11-1 for
the widths, 11.2.3 for the request maps - table 11-5 for the CH32V20x_D6 class
and 11-6 for the D8, table 11-2 for the CH32V30x_D8's DMA1 and 11-3 and 11-4 for
its DMA2 - and the notes on DMA1's 64 KB boundary, 11.3 for the registers with
table 11-8 for DMA2's, 3.4.6 for the gates and 3.4.11 for the reset register,
which has no bit for either block, 9.5.1 and table 9-2 for the vectors. The
CH32V203 data sheet V2.8 and the CH32V303 data sheet V3.5, tables 2-1 and 2-1-1,
for which peripherals a part offers. The manual's classes: CH32V20x_D6 is every
CH32V203 up to the CH32V203C8, CH32V20x_D8 the CH32V203RB, CH32V30x_D8 the four
CH32V303 parts.

Code: `ch32vx03/dma.hpp`, the family's table of facts and the names, over
`st/bdma_v1.hpp`, `wch/dma_engines.hpp` and `wch/dma_circular_source.hpp`;
`ch32vx03/dma_engine.hpp`, the words a driver with engine parameters needs
without the controller, and the request table; `ch32vx03/bus_activity.hpp`, the
count of running bus masters. Family fixture: `test/family_ch32vx03/dma.cpp`,
`dma2.cpp`, `block_stream.cpp` and the units that must not compile, under `brio
check ch32vx03`. Test suites: the version's with the CH32's letters,
`test_st_bdma_v1`, which no part of the family has run and which wants one wire,
PA7 to PA6; `test_vx03_dma_paced`, the timers' requests, and
`test_vx03_dma_serial`, the USARTs', which judge the engines under a transport's
load. The engines' costs in time are `bench_vx03`'s letter `d`.

## The controllers

| | CH32V203 | CH32V303 |
|---|---|---|
| DMA1 | 8 channels | 7 |
| DMA2 | - | 11, channels 8 to 11 apart |
| interrupt lines, one a channel | DMA1's 1 to 7 at entries 27 to 33; its 8 at 62, on the CH32V203RB at 67 | DMA1's at 27 to 33; DMA2's 1 to 5 at 72 to 76, 6 to 11 at 98 to 103 |
| 64 KB boundary | none | DMA1's |
| clock | DMA1EN in RCC_HBPCENR, closed at reset | DMA1EN and DMA2EN |
| reset | none in RCC | the same |

- **DMA2's channels 8 to 11 have registers of their own**: four words each from
  offset 0x90 with no reserved word between them, and four flag bits each in
  DMA2_EXTEM_INTFR and DMA2_EXTEM_INTFCR, offsets 0xD0 and 0xD4 (table 11-8,
  11.3.11, 11.3.12). `DmaChannel<2, 9>` knows where it is; `Dma<2>::flags()` is
  the first seven channels' register alone.
- **The gate** is opened by every engine's `arm()` and every verb that programs
  a channel, and closed by nothing.
- **`Dma<c>::reset()` and `stop_all()`** write every register back, for want of
  a reset line. `enabled_channels()`, `any_enabled()` and `counted(ch)` tell
  what stands.

### The 64 KB rule of the CH32V303's DMA1

11.2.3's first note bars DMA1 of the CH32V30x_D8 from crossing a 64-kilobyte
boundary, at either end of a transfer, on lots whose sixth digit from the end is
zero; its second lifts the rule on every other lot, and its third says that DMA2
has none. A program cannot read its lot, so **the rule is kept on every lot of
the class**: a run, a ring, a table or a copy whose first and last access of
either end fall in different 64 KB pages is refused on DMA1, nothing written,
and taken on DMA2. The note's relaxation of channels 2 to 5 to 128 KB on some
lots is not used: the strict reading is the one no lot contradicts. No CH32V203
is held to it. A program aligns a ring to its own size and no placement can be
refused; `bounded_to_64k` says whether a channel is held. The verbs that write
one piece of a channel never see a transfer whole and do not ask.

**The failure is a wrap, in silence.** On the CH32V303VCT6, the refusal
bypassed, thirty-two bytes of flash across 0x0801 0000 arrived with their upper
sixteen read from 0x0800 0000, the transfer complete and no error; DMA2 moved
the same span byte for byte. On the CH32V303CBT6 DMA1 moved it too: that die's
lot is not one the note restricts.

## The requests

There is no multiplexer. The rows of a channel are an OR of the peripherals'
requests, each switched by the peripheral's own DMA bit, so a peripheral left
with its bit set drives whatever is loaded on its channel. DMA1, tables 11-2,
11-5 and 11-6:

| channel | requests on DMA1 (beside the timers') |
|---|---|
| 1 | ADC1; on the CH32V203 UART4's transmit |
| 2, 3 | SPI1's receive and transmit; USART3's transmit and receive |
| 4, 5 | SPI2's receive and transmit; USART1's transmit and receive; I2C2's transmit and receive |
| 6, 7 | USART2's receive and transmit; I2C1's transmit and receive |
| 8 | on the CH32V203, UART4's receive; on the CH32V203RB also TIM5's |

The CH32V303's DMA2, tables 11-3 and 11-4: SPI3 receiving on 1 and transmitting
on 2; UART4 transmitting on 5 and receiving on 3, UART5 on 4 and 2, UART6 on 6
and 7, UART7 on 8 and 9, UART8 on 10 and 11; the SDIO on 4; DAC1 on 3 and DAC2
on 4; TIM5 on 1, 2, 4 and 5, TIM6's update on 3, TIM7's on 4, TIM8 on 1, 2, 3
and 5, TIM9 and TIM10 on 6 to 11; and ADC2 on 5, on some lots only: the
CH32V303VCT6 measured has not got it ([adc.md](adc.md)).

`dma_engine.hpp` holds the whole of it by part: `DmaRequestOf<r>` answers a
request's `controller`, `channel` and `slot`, and does not compile for a request
the part cannot raise. A check compares the slot, controller and channel
together: UART4 transmits on DMA2's fifth channel, which is not DMA1's fifth.

A console on both engines, named by its requests - USART2 transmits on DMA1's
channel 7 and receives on its 6:

```cpp
using Tx = brio::DmaRequestOf<brio::DmaRequest::usart2_tx>;
using Rx = brio::DmaRequestOf<brio::DmaRequest::usart2_rx>;
using Serial = brio::Uart<2, P, 128, 128, brio::UartFormat{},
                          brio::DmaTxEngine<Tx::controller, Tx::channel>,
                          brio::DmaRxEngine<Rx::controller, Rx::channel>>;

// The edge from the vectors: the USART's (an idle line, a burst's first
// frame) and the receive channel's (the lap's half and full marks).
BRIO_CH32_VECTOR(usart2_handler) {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
BRIO_CH32_VECTOR(dma1_channel6_handler) {
    if (Serial::dma_isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
BRIO_CH32_VECTOR(dma1_channel7_handler) { (void)Serial::dma_isr(); }
```

## One owner a channel

A channel has one owner for the whole image
([../design/dma.md](../design/dma.md), "The ownership rule"), its slot
`DmaSlotId<c, ch>`. A transport claims its engines' slots for its own requests,
`Adc`'s and `Dac`'s stream verbs the converter's, and `DmaCopyEngine<c, ch>` its
own for `DmaCopyOwner<c, ch>`. **An engine a program arms itself, and a channel
it programs by hand, claim nothing on this family**: the program writes the
claim beside the type, and nothing checks that it did. A block a timer paces:

```cpp
using Row = brio::DmaRequestOf<brio::DmaRequest::tim4_up>;
using Paced = brio::DmaTxEngine<Row::controller, Row::channel, uint32_t>;
static_assert(brio::dma_claim<brio::DmaSlotId<Row::controller, Row::channel>,
                              brio::DmaOwner<brio::DmaPeriph::tim, 4, brio::DmaSignal::update>>);
(void)Paced::arm(&cell, brio::DmaPriority::high);
(void)Paced::start(std::span<const uint32_t>(table, 256));
brio::Tim<4>::interrupts(brio::Tim<4>::update_dma, true);   // the request, then the count
brio::Tim<4>::enable(true);
// dma1_channel7_handler: Paced::service(), and complete() on its flag
```

and a ring one timer fills with another's counter, read behind the channel:

```cpp
using Row = brio::DmaRequestOf<brio::DmaRequest::tim2_up>;
using Sampler = brio::DmaRxEngine<Row::controller, Row::channel>;
static_assert(brio::dma_claim<brio::DmaSlotId<Row::controller, Row::channel>,
                              brio::DmaOwner<brio::DmaPeriph::tim, 2, brio::DmaSignal::update>>);
alignas(4) uint16_t samples[256];                // a power of two: the view's mask
using Samples = brio::HardwareRing<samples, Sampler>;

BRIO_CH32_VECTOR(dma1_channel2_handler) {
    const uint8_t f = Sampler::service();
    if ((f & Sampler::flag_error) != 0u) { (void)Sampler::abandon(); }
    else if (f != 0u) { Sampler::count_marks(f); }   // the half and the full mark
}

(void)Sampler::arm(brio::Tim<3>::cnt_address(), samples, brio::DmaPriority::high);
Samples::clear();
(void)Sampler::start();
brio::Tim<2>::interrupts(brio::Tim<2>::update_dma, true);
brio::Tim<2>::enable(true);
// the consumer, more than once a lap:
const std::span<const uint16_t> run = Samples::read_span();
/* ... use the run ... */
if (!Samples::consume(run.size())) { /* the channel lapped it while it was held */ }
```

What the wiring forces, a peripheral on DMA and what that leaves off it:

| on DMA | forbids on DMA | the channels, and where |
|---|---|---|
| I2C1, either direction | USART2 with both engines | DMA1's 6 and 7; every part with both |
| SPI1 | USART3 | DMA1's 2 and 3; the CH32V203C8 and RB and every CH32V303 |
| SPI2 | USART1, I2C2 | DMA1's 4 and 5; the parts with SPI2 |
| ADC1 | the fourth port's transmit | DMA1's 1; the CH32V203C8 and RB |
| DAC1 | UART4's receive | DMA2's 3; the CH32V303RC and VC |
| DAC2 | UART5's transmit, the SDIO | DMA2's 4; the CH32V303RC and VC |
| SPI3 | UART5's receive | DMA2's 2; the CH32V303RC and VC |
| ADC2, on a lot that has its request | UART4's transmit | DMA2's 5; the CH32V303RC and VC |

So a console on USART1 with both engines leaves SPI1 for a display, one on
USART3 leaves SPI2, and a program that wants I2C1 on DMA keeps its console off
USART2. A free timer event is left for a pace short of the sets below; a stream
bound to one timer has that timer's channels: TIM1 DMA1's 2 to 6, TIM2 1, 2, 5
and 7, TIM3 2, 3 and 6, TIM4 1, 4, 5 and 7, and on the CH32V203RB TIM5 1, 3, 6,
7 and 8.

What cannot all be on DMA at once, of a console and a second UART each with both
engines, an SPI host, an I2C transmit, a converter's stream and a timer's pace:

| part | the uses that cannot all be on DMA | why |
|---|---|---|
| CH32V203C6, F8, G6, G8, K6, K8 | a console, a second UART and an I2C transmit; or a console, a second UART, an SPI host, a converter's stream and a pace | USART1 and USART2 are the only UARTs, and USART2's channels are I2C1's; eight requests for seven channels, the eighth serving the absent UART4 alone |
| CH32V203C8 | a console, a second UART, an SPI host, a converter's stream and a pace, or an I2C transmit in the pace's place | channel 8 serves UART4's receive and nothing else |
| CH32V203RB | a console, a second UART, an SPI host, a converter's stream and an I2C transmit | as the C8, TIM5's update on channel 8 rescuing the pace |
| CH32V303CB, RB | a console, a second UART, an SPI host and an I2C transmit; on a lot without ADC2's request also a console, a second UART, an SPI host, a converter's stream and a pace | USART1 to USART3 the only UARTs, each on an SPI's or an I2C's channels |

The CH32V203F6 offers one UART and no I2C, and the CH32V303RC and VC have room
for all of them.

## In Sleep the bus matrix serves the core alone

It is not in the manual. In the Sleep of RM 2.4, "all peripherals still
running", **no bus master but the core gets a cycle** on the CH32V203C8T6 and
the CH32V303VCT6: a block started before the sleep moves the few items in flight
and then stands until the core wakes. On the CH32V303CBT6 a channel runs through
a sleep at some forty per cent of its rate. A program cannot read which die it
runs on, so what follows holds on all.

So a running channel keeps the core awake, and the driver does it. The family's
table is told before a channel's EN rises and after it falls
([../st/bdma_v1.md](../st/bdma_v1.md), "On a CH32") and keeps one count of a
running bus master for each (`Ch32vx03DmaLedger`, `ch32vx03/bus_activity.hpp`,
[sleep.md](sleep.md)): while the count stands `idle()` returns at once and a
sleep site refuses to arm. An engine puts its channel down when its block ends,
because a channel left enabled would hold the count for ever. A transfer error
clears EN in hardware; the count stands until a verb of the channel's owner puts
it down.

The ledger's test and its change are made under one mask, because the loop and
the channel's vector both come there. With the test outside, 161 of 8192 trials
of a thread's `abandon()` against the completion's vector ended with the count
wrong, 0 for 1, each fired 9 to 0 cycles before the block's request; with both
under the mask, none of 8192, in ten runs on the CH32V203C8T6 and ten on the
CH32V303CBT6 (`test_vx03_dma_paced` letter w).

Measured, 4096 bytes that take 172 us awake (173 on the CH32V303CBT6), each
`idle()` entered with the block running and the count not asked:

| | across one `idle()` | across ten |
|---|---|---|
| CH32V203C8T6 | 17 bytes | 284 |
| CH32V303VCT6, DMA1 | 18 | 145 |
| CH32V303VCT6, DMA2 | 20 | 147 |
| CH32V303CBT6, DMA1 | 18 or 19 | the whole block |

On the CH32V203C8T6 a whole sleep, 143928 cycles, moved 11 bytes and the 72
cycles awake between two sleeps 19. On the CH32V303CBT6 the second sleep moved
4062 bytes in 60773 cycles. Every block finished, byte for byte, once the core
stayed awake.

### Awake, a core reading a peripheral back to back starves them too

A core that spins on a GPIO input register keeps a channel waiting for that bus.
On the CH32V303VCT6, SPI3 as a client on DMA2's channels 1 and 2, the receive
channel lost frames - 14 to 31 of 64 landed - behind a host clocking 8-bit
frames at 18 MHz while the core polled the select pad in a tight loop. With the
core spinning on an SRAM word and reading the pad once every 256 turns, or with
64 empty instructions between two reads, it kept every frame. So a program that
waits on a block waits on a word in SRAM or on its own instructions. `busy()` of
the copy engine loads the flags at each question while a block runs: a program
that asks it in a tight loop beside a transport on DMA waits on a word its
vector writes instead.

## On the bench boards

Measured at 144 MHz on the CH32V203C8T6, the CH32V303CBT6 and the CH32V303VCT6,
with a driver of the family's own; the version's has run on none of them.

- **Six cycles an item at every width.** 4096 bytes copied from flash to RAM:

  | | 4096 bytes | 2048 half-words | 1024 words |
  |---|---|---|---|
  | CH32V203C8T6 | 24861 to 24879 cycles | 12597 to 12623 | 6451 |
  | CH32V303CBT6, DMA1 | 24948 to 24980 | 12665 to 12707 | 6530 to 6545 |
  | CH32V303VCT6, DMA1 | 24917 | 12635 to 12641 | 6491 to 6500 |

  On the CH32V203C8T6 that is 23.7, 46.7 and 91.4 megabytes a second. A kilobyte
  on each of DMA2's eleven channels took 1747 to 1802 cycles on the CH32V303VCT6
  and 1767 to 1840 on the CH32V303CBT6.
- **The half flag rises at the half**: seen with 2049 to 2058 of 4096 moved.
- **Unequal widths move as table 11-1 draws them**, the nine pairs, every target
  byte compared.
- **EN stays set after a completed block**, CNTR at zero.
- **The arbiter is strict: the level, then the lower number.** Of two channels
  of equal work the one that started second at very_high ended first; at one
  level, the higher channel given the head start, channel 1 ended at 3081 cycles
  and channel 2 at 6105 on the CH32V203C8T6, 3097 to 3139 and 6120 to 6161 on
  the CH32V303CBT6, 3054 and 6060 to 6061 on the CH32V303VCT6.
- **All the vectors are the channels' own**: eight on the CH32V203C8T6, eighteen
  on both CH32V303, each entered once for its own flag, INTFR's top nibble clear
  while DMA2's last four channels ran.
- **A transfer error comes from the memory zones, and nothing from 0x3000 0000
  up raises one.** A read at 0x1FFF 0000, at 0x0808 0000 and at the first byte
  past the SRAM (0x2000 5000 on the CH32V203C8T6, 0x2001 0000 on the
  CH32V303VCT6), and a read or a write at 0x2FFF F000, raise TEIF and drop EN,
  the first item refused. A refused store lands nowhere: the CH32V00x's does
  ([../ch32v00x/dma.md](../ch32v00x/dma.md)).
- **A hole above them ends as a block like any other**: reads of 0x3000 0000,
  0x4000 8000, 0x4002 4000, 0x6000 0000 and 0xA000 0000 at every width, TEIF
  down, and writes into the same five. The first three read zeros; on the
  CH32V303VCT6 the last two are the FSMC's, which read 0x0FFF FFFF with its gate
  closed. No access by a channel faulted the core.
- **So does a write into the locked flash**, at either of its addresses, the
  pattern unchanged.
- **A circular channel reloads its count and its addresses by itself**: eight
  compares poured into a timer by its own update, four laps with a half and a
  full flag each, in 6400 us for thirty-two updates of 200.
- **A timer's update needs no pad and no core**: sixteen samples of a 1 MHz
  counter 500 us apart came out 503, 1003 ... 8003 on the CH32V203C8T6 and the
  CH32V303CBT6, 504 ... 8004 on the CH32V303VCT6; on DMA2, by TIM5's, TIM6's and
  TIM7's updates, 502 or 503 to 8002 or 8003.
- **A timer's burst register takes four registers a request**: four half-words
  written through TIMx_DMAADR landed in CH1CVR to CH4CVR.
- **Both block engines run on DMA2**: the player, eight laps of eight compares
  on TIM5's update in 12800 us for 12800 asked; the source, on TIM8's update,
  four blocks of eight samples 200 us apart, no overrun.
- **The transmit engine needs no listener**: twenty-six bytes at 115200,
  `tx_idle()` true 2348 to 2349 us after they were queued.
- **The streams run at the rate asked**, in thousandths of their wire time: 1000
  for 256 frames at 115200 from USART2 on both parts and from UART4's engines on
  the CH32V303VCT6, and for a 4 KB block at 1 and 4.5 Mbaud from the
  CH32V203C8T6's fourth port; 1000 at 1 Mbaud for 1024 frames in blocks of 64,
  and at 4.5 Mbaud 1001 on the CH32V203C8T6 and 1002 on the CH32V303VCT6, what
  the restarts cost.
- **UART4's engines on DMA2 answer real requests** (the CH32V303VCT6):
  fifty-eight bytes out on channel 5, echoed by another board and back in on
  channel 3, byte for byte.

### The receive ring

- **At speed** (`test_vx03_dma_paced` letter o): TIM2's update copying TIM3's
  counter into 256 half-words, read through `HardwareRing`, every element judged
  against the one before. At an update every 288 cycles and at one every 48,
  three million a second, 131072 elements across 512 laps with nothing skipped
  or torn, on all three parts, so no count ran ahead of its store. Seven stalls
  of a lap and a half were seven overruns counted; four runs held as long were
  refused at their release. The count never read above 256. At the fast pace a
  read could land on zero, between a lap's last decrement and the reload: in
  100000 reads, 96 to 107 times on the CH32V203C8T6, 7 to 16 on the
  CH32V303CBT6, one or two on the CH32V303VCT6.
- **With no wire** (`test_vx03_dma_serial` letter g, bursts driven into USART2's
  receive pad through its pull at 115200, the CH32V203C8T6 and the
  CH32V303VCT6): 100 bytes in order, 60 more across the storage's end with no
  read between them, 200 with nobody reading as one overrun counted and the next
  ten whole, a run held while 140 more landed refused at its release. With the
  channel's address pointed at 0x2FFF F000 a frame dropped EN, the vector
  counted one fault, and the consumer's next look ran the ring again from its
  first byte.

### The priority rule on the bench

`test_vx03_dma_serial` letter q, the CH32V203C8T6 and the CH32V303VCT6: 16 KB at
1 Mbaud and 64 KB at 4.5 Mbaud poured into a ring of 512 while a 2 KB copy ran
back to back on a lower channel at the copy's level. On the CH32V203C8T6 the
ring is USART2's, channel 6, beside a copy on 3; on the CH32V303VCT6 UART4's,
DMA2's 3, beside a copy on 1. **The ring at very_high, the transport's default,
took every byte in order**, no overrun of either kind, the copy at 0.96 to 1.00
of its rate alone at 1 Mbaud and 0.92 to 0.98 at 4.5. **The control, the ring
told `rx_priority = low`**, the copy's channel then winning every tie, lost
about seven bytes in eight at 1 Mbaud, with some nine hundred overruns counted.
At 115200 under 4 KB copies, on the CH32V203C8T6, it delivered 2049 of 4096 with
some 2040 wrong, one block of the copy outlasting a character.

**An overrun at a message's tail** (letter r, both parts): a copy at the ring's
own level on a lower channel, the vector held off until the channel took the
frame DATAR held - no storm, three entries, the overrun counted once - and a
frame the CPU read from under a starved channel still arrived through the ring
when the copy ended ([usart.md](usart.md)).

### The engines' costs

`bench_vx03`'s letter `d` on the CH32V203C8T6, in HCLK cycles, the instrument's
own cost included: 28 for a stopwatch, 79 for a stamp pair in a vector.

| operation | cycles |
|---|---|
| copy, 4096 bytes as 1024 words: wall | 6389 |
| copy: launch, completion's handler, fixed cost | 112, 84, 245 |
| paced, 256 words at 100 kHz into one cell: launch, handler | 82, 81 |
| SPI1 engined write, 8-bit frames at /4: launch, interrupts, handlers, fixed cost | 329, 1, 147, 517 |
| SPI1 engined write at /16: fixed cost | 509 |
| SPI1, 16-bit frames at /4: interrupts for 256 frames, fixed cost | 1, 526 |
| bus masters still counted after the SPI requests | 0 |

- **Six cycles an item exactly**, by the difference of two sizes; at 4096 bytes
  92 MB/s, half the speed of the runtime's memcpy, about 3130 cycles for the
  same bytes: the engine frees the core, it does not outrun it.
- **Of a copy's 245 fixed cycles the engine's own are 138**: the launch, its
  stores and the ledger's count, and the completion's handler.
- **The SPI rows carry the copy of the 40-byte `Request`** into the host, which
  is the bus contract's.
- **The pace holds**: 256 words at 1440 cycles arrived 1436 to 1447 apart, the
  whole block in 368973 cycles for 368640 due.
- **A one-frame SPI block can complete inside its own launch**, so the host
  programs both channels first and raises both requests in one store after them
  ([spi.md](spi.md)).

Read in the release listing of the CH32V203C8T6's images, a block's start is the
version's five stores to the controller and no load, inlined in the SPI host's
launch, with the ledger's count beside it: a byte tested, and where it changes a
call to the one body all channels share, two bytes in RAM under a mask of some
ten instructions. A block's end is the flags' load and their clear, one store to
put the channel down, and the ledger again. A copy starts with six stores.

### A released requester

**A request a USART, an I2C or a timer raised and no channel took is held until
the controller acknowledges it or the peripheral's reset line is pulsed.**
Clearing its DMA enable, its UE or PE or its counter's CEN leaves it standing,
and gating its clock freezes it on the channel's OR. 11.2.3 says only that a
channel's requests are switched by each peripheral's own DMA bit; "switched off"
measures as no new request. The channel's next enable moves one item on the held
request, from or to whatever PADDR names, and then waits for the request to
fall: a requester still clocked drops it, a gated one never does, and the
channel stalls. The channel itself is not wedged: a memory copy on it runs
whole. An SPI's request, measured on all three instances, does not outlive its
release.

Measured on both the CH32V203C8T6 and the CH32V303VCT6 with two owners staged on
one channel, which the ownership rule refuses, so that no suite repeats it:

- a USART2 initialized with DMAT and released stalled an I2C1 read on channel 7
  after one item; cleared of DMAT and DMAR, before the gate or after it, the
  same; with its reset pulsed, before or after, no;
- an I2C1 tenure abandoned with RxNE standing under DMAEN stalled a USART2
  transmit after one byte, unless the I2C's reset or its SWRST was pulsed;
- a TIM4 stopped with UDE cleared but kept clocked left one stray item;
- UART4's transmit request on DMA2's channel 5 is held, and let go by its reset;
- a UART4 receiver left enabled with DMAR set moved all sixteen items of a
  transfer meant for TIM6's update at once (the CH32V303VCT6);
- a USART's transmit request is TXE under TE: with UE and DMAT alone nothing is
  held.

So every transport's `init()` - and `Adc`'s, `Dac`'s and `Tim`'s - opens the
gate and pulses the block's reset before it writes a register or arms a channel,
and a `release()` closes its gate; the I2C host's alone
pulses the reset there too
([../design/dma.md](../design/dma.md), "The release contract").

**A request another peripheral holds is answered** (the serial half `test_vx03_dma_serial`
letter p, both halves on both parts), staged by register: an I2C1 write
or read whose channel stalled ended by the caller's bound and `recover()`, and
USART2's ring gave its channel up within its bound, one fault and no storm; with
the holder's reset pulsed the same write, read and burst landed whole.

### The same owner over its own held request

With one owner a channel, the one that can meet a held request is the same owner
initialized again, and the reset at its `init()` answers it
(the serial row `test_vx03_dma_serial` letter s; both parts, ten runs each): each released with its DMA enable set and its gate closed.

| the owner, its request held | initialized again | the control, the reset taken out of `init()` |
|---|---|---|
| USART2's receive, a frame under DMAR | nothing in the ring, then a burst of sixteen in order | the stale 0xA5, and 17 bytes after the burst |
| TIM1's update, under UDE | nothing before the pace, sixteen samples a period apart | one item before the pace |
| I2C1's receive, under DMAEN | sixteen consecutive values | the read never reaches its channel: the event vector storms |

## Not covered yet

The driver's own gaps are on [the version's page](../st/bdma_v1.md). This
family's:

Driver gaps:

- **The 128 KB reading of the 64 KB rule** for channels 2 to 5 on some lots:
  declined, above.

Implemented but not bench-verified:

- **the driver in this form and its suite, on any part.** One run of
  `test_st_bdma_v1` on the CH32V203C8T6 and one on a CH32V303, PA7 joined to
  PA6, would measure them; the two suites kept (`test_vx03_dma_paced`,
  `test_vx03_dma_serial`) have not run with it either.
- **the priority rule under paced loads**: that an SPI host's two engines at 36
  MHz or a timer's stream at 1 and 4 MHz starve no ring at any level
  ([../design/dma.md](../design/dma.md)). Letter q with them in the copy's place
  would measure it.
- **the reset at `init()` on UART4's receive request**: another board's frame,
  the port initialized again and its next block read back.
- **USART2's round trip on its own pair of pads**: a strap between PA2 and PA3
  is what `test_vx03_dma_serial`'s letter g looks for.
- **the parts other than the CH32V203C8, the CH32V303CB and the CH32V303VC**:
  their request tables compile for all thirteen (`brio check ch32vx03`), and
  none is measured.

Measured, and repeated by no test: the bytes a sleep moves on each die; the
write into the flash.

Findings left open, with what would settle them:

- **what sets the bytes a sleep moves** on the dies that starve: items in flight
  at the entry, or a trickle through the sleep. Sleeps of stated lengths, the
  bytes of each counted, would tell.
